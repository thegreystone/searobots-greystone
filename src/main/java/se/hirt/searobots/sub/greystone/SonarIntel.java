package se.hirt.searobots.sub.greystone;

import se.hirt.searobots.api.ExplosionEvent;
import se.hirt.searobots.api.MatchContext;
import se.hirt.searobots.api.SonarContact;
import se.hirt.searobots.api.SubmarineInput;
import se.hirt.searobots.api.Vec3;

import java.util.ArrayList;
import java.util.List;

/**
 * Hybrid active + passive sonar intelligence, torpedo plot, launch-transient early warning,
 * bearings-only Levenberg-Marquardt TMA, opponent profiling, and area sweep lookout.
 */
final class SonarIntel {

	private static final double DT = 0.02;

	/** Learned during the match: this opponent's torpedoes outlast the nominal 240 s. */
	boolean foeLongTorps;
	/** Own heading at the last update, to know which bearings lie in the sonar baffles. */
	double ownHeading;

	/** True if a weapon last fixed at (wx, wy) would now sit in the blind cone astern. */
	boolean inBaffles(double sx, double sy, double wx, double wy) {
		return Math.abs(Geo.angleDiff(ownHeading, Geo.bearing(sx, sy, wx, wy))) > Math.toRadians(122.0);
	}

	// ── Tracked weapon in the water ──────────────────────────────────
	static final class Weapon {
		boolean live;
		boolean own;
		boolean hostile;
		double x, y, z, vx, vy;
		double bearing;
		double se;
		double smoothedSeRate;
		double range = Double.NaN;
		double closing = Double.NaN;
		long tick, firstTick, launchTick;
		long activeFixTick = -100_000;
		int sightings;
		int misses;

		/** Extra endurance granted once the opponent has shown duty-cycle torpedoes. */
		double extra;

		double fuelLeft(long now) {
			return (own ? Geo.OWN_TORP_FUEL_SECONDS : Geo.TORP_FUEL_SECONDS) - (now - launchTick) * DT;
		}

		double hostileFuelLeft(long now) {
			// Reserve margin for enemy zero-fuel coast-turns and unpowered terminal glide
			double base = fuelLeft(now) + 12.0 + extra;
			// A weapon still seen running fast is still under power, whatever its age.
			if ((now - activeFixTick) * DT < 10.0 && Math.hypot(vx, vy) > 14.0) {
				base = Math.max(base, 90.0);
			}
			return base;
		}

		double px(long now) {
			return x + vx * (now - tick) * DT;
		}

		double py(long now) {
			return y + vy * (now - tick) * DT;
		}
	}

	// ── Active + passive enemy submarine track ───────────────────────
	static final class EnemyTrack {
		private static final int CAP = 32;
		private final double[] hx = new double[CAP];
		private final double[] hy = new double[CAP];
		private final long[] ht = new long[CAP];
		private int hCount, hHead;

		boolean valid;
		boolean hasActiveFix;
		boolean velocityKnown;
		double x, y, z = -150.0;
		double vx, vy;
		double sigma = 4000.0;
		long activeTick = -100_000;
		double lastActiveRange = 5000.0;
		double lastActiveX, lastActiveY;
		int steadyFixes;

		long passiveTick = -100_000;
		double lastBearing = Double.NaN;
		double lastPassiveSe = Double.NaN;
		long lastUpdateTick = -100_000;

		void reset() {
			hCount = hHead = steadyFixes = 0;
			valid = hasActiveFix = velocityKnown = false;
			vx = vy = 0.0;
			sigma = 4000.0;
			activeTick = passiveTick = lastUpdateTick = -100_000;
			lastBearing = Double.NaN;
			lastPassiveSe = Double.NaN;
		}

		double activeAgeSec(long now) {
			return activeTick < 0 ? 1e9 : (now - activeTick) * DT;
		}

		double updateAgeSec(long now) {
			return lastUpdateTick < 0 ? 1e9 : (now - lastUpdateTick) * DT;
		}

		double px(long now) {
			if (!valid) return 0.0;
			double dt = Math.min(Math.max(0.0, (now - lastUpdateTick) * DT), 120.0);
			return x + vx * dt;
		}

		double py(long now) {
			if (!valid) return 0.0;
			double dt = Math.min(Math.max(0.0, (now - lastUpdateTick) * DT), 120.0);
			return y + vy * dt;
		}

		double speed() {
			return Math.hypot(vx, vy);
		}

		double heading() {
			return speed() > 0.3 ? Geo.norm(Math.atan2(vx, vy)) : Double.NaN;
		}

		void addActiveFix(long tick, double fx, double fy, double fz, double range) {
			if (Double.isFinite(fz)) {
				z = hasActiveFix ? z + 0.45 * (fz - z) : fz;
			}
			// Reset history on large maneuver jump or long gap
			if (hasActiveFix && ((tick - activeTick) * DT > 45.0
					|| Geo.dist(fx, fy, px(tick), py(tick)) > 350.0 + 0.06 * range)) {
				hCount = hHead = 0;
				steadyFixes = 0;
			}
			hx[hHead] = fx;
			hy[hHead] = fy;
			ht[hHead] = tick;
			hHead = (hHead + 1) % CAP;
			hCount = Math.min(hCount + 1, CAP);
			steadyFixes++;
			activeTick = tick;
			lastUpdateTick = tick;
			lastActiveRange = range;
			lastActiveX = fx;
			lastActiveY = fy;
			hasActiveFix = true;
			valid = true;
			sigma = Math.max(25.0, range * 0.03 + 15.0);

			// Weighted least-squares straight-line fit over adaptive window
			double window = Geo.clamp(range / 110.0, 14.0, 42.0);
			int n = 0;
			double st = 0, sx = 0, sy = 0, stt = 0, stx = 0, sty = 0;
			double oldest = 0;
			for (int i = 0; i < hCount; i++) {
				int idx = (hHead - 1 - i + CAP) % CAP;
				double t = (ht[idx] - tick) * DT;
				if (-t > window) break;
				n++;
				oldest = -t;
				st += t;
				sx += hx[idx];
				sy += hy[idx];
				stt += t * t;
				stx += t * hx[idx];
				sty += t * hy[idx];
			}
			double den = n * stt - st * st;
			if (n >= 4 && den > 1e-6 && oldest >= 9.0) {
				double nvx = (n * stx - st * sx) / den;
				double nvy = (n * sty - st * sy) / den;
				double sp = Math.hypot(nvx, nvy);
				if (sp > 15.5) {
					nvx *= 15.5 / sp;
					nvy *= 15.5 / sp;
				}
				vx = nvx;
				vy = nvy;
				x = (sx - vx * st) / n;
				y = (sy - vy * st) / n;
				velocityKnown = true;
			} else {
				x = fx;
				y = fy;
			}
		}

		void addExplosionFix(long tick, double fx, double fy) {
			x = fx;
			y = fy;
			lastActiveX = fx;
			lastActiveY = fy;
			activeTick = tick;
			lastUpdateTick = tick;
			hasActiveFix = true;
			valid = true;
			sigma = 45.0;
		}

		void addPassiveBearing(long tick, double ox, double oy, SonarContact c) {
			double b = c.bearing();
			lastBearing = b;
			passiveTick = tick;
			if (c.signalExcess() < 80.0) {
				lastPassiveSe = c.signalExcess();
			}
			// If we have a very fresh active fix, keep active position & just record bearing
			if (hasActiveFix && (tick - activeTick) * DT < 7.0) {
				return;
			}
			double tmaR = c.range();
			double tmaErr = c.rangeUncertainty();
			boolean tmaGood = tmaR > 0.0 && tmaErr < Double.MAX_VALUE && c.solutionQuality() >= 0.48
					&& tmaErr < tmaR * 0.35;
			if (!valid) {
				double r = tmaGood ? tmaR : 3200.0;
				x = ox + Math.sin(b) * r;
				y = oy + Math.cos(b) * r;
				sigma = tmaGood ? Math.max(tmaErr * 1.8, 300.0) : 2800.0;
				vx = vy = 0.0;
				velocityKnown = false;
				valid = true;
				lastUpdateTick = tick;
				return;
			}
			// Project current predicted position onto fresh bearing line
			double cx = px(tick), cy = py(tick);
			double r = Math.max(200.0, Geo.dist(ox, oy, cx, cy));
			if (tmaGood) {
				r = r + 0.12 * (tmaR - r);
			}
			double predB = Geo.bearing(ox, oy, cx, cy);
			double off = Geo.angleDiff(predB, b);
			double blend = Geo.clamp(sigma / (sigma + Math.max(40.0, r * 0.04)), 0.15, 0.85);
			double nb = Geo.norm(predB + off * blend);
			x = ox + Math.sin(nb) * r;
			y = oy + Math.cos(nb) * r;
			lastUpdateTick = tick;
			if (!velocityKnown && Double.isFinite(c.estimatedHeading()) && c.estimatedSpeed() >= 0.0) {
				double sp = Math.min(c.estimatedSpeed(), 15.0);
				vx = Math.sin(c.estimatedHeading()) * sp;
				vy = Math.cos(c.estimatedHeading()) * sp;
			}
		}

		void coastDecay(long tick) {
			if (!valid) return;
			double growth = velocityKnown ? 4.5 : 7.5;
			sigma = Math.min(8000.0, sigma + growth * DT);
			// Decay dead-reckoned velocity when active LOS is lost so passive bearing updates
			// cannot integrate stale closing velocity indefinitely and collapse estimated range
			if (activeAgeSec(tick) > 20.0) {
				double decay = Math.exp(-DT / 38.0);
				vx *= decay;
				vy *= decay;
				if (activeAgeSec(tick) > 85.0 && Math.hypot(vx, vy) < 0.8) {
					velocityKnown = false;
				}
			}
		}
	}

	// ── Levenberg-Marquardt Bearings-Only TMA (used when active LOS is blocked) ──
	private static final class PassiveTma {
		private static final int CAP = 64;
		private final double[] ts = new double[CAP], xs = new double[CAP], ys = new double[CAP],
				bs = new double[CAP], sigs = new double[CAP];
		private int n, head;
		private double lastSample = -1e9;
		private double lastSolve = -1e9;
		private final double[][] a = new double[4][4];
		private final double[] g = new double[4];

		void reset() {
			n = head = 0;
			lastSample = lastSolve = -1e9;
		}

		void add(double t, double ox, double oy, double bearing, double sig) {
			if (t - lastSample < 2.5) return;
			lastSample = t;
			ts[head] = t;
			xs[head] = ox;
			ys[head] = oy;
			bs[head] = bearing;
			sigs[head] = Math.max(sig, Math.toRadians(0.5));
			head = (head + 1) % CAP;
			n = Math.min(n + 1, CAP);
		}

		void tryRefine(double now, double ox, double oy, EnemyTrack track) {
			if (now - lastSolve < 6.0 || !track.valid) return;
			lastSolve = now;
			int used = 0;
			double first = 1e9, last = -1e9;
			for (int i = 0; i < n; i++) {
				double age = now - ts[i];
				if (age >= 0 && age <= 180.0) {
					used++;
					if (ts[i] < first) first = ts[i];
					if (ts[i] > last) last = ts[i];
				}
			}
			if (used < 8 || last - first < 30.0) return;

			double[] th = {track.x, track.y, track.vx, track.vy};
			double priorR = Math.max(300.0, Geo.dist(ox, oy, th[0], th[1]));
			double priorSig = Math.max(1500.0, track.sigma);
			double lambda = 1e-3;
			double cost = evalCost(now, th, ox, oy, priorR, priorSig);

			for (int it = 0; it < 6; it++) {
				buildNormal(now, th, ox, oy, priorR, priorSig);
				double[][] d = new double[4][4];
				for (int j = 0; j < 4; j++) {
					System.arraycopy(a[j], 0, d[j], 0, 4);
					d[j][j] *= 1.0 + lambda;
				}
				double[][] inv = invert4(d);
				if (inv == null) return;
				double[] step = new double[4];
				for (int j = 0; j < 4; j++) {
					for (int k = 0; k < 4; k++) step[j] += inv[j][k] * g[k];
				}
				double[] tr = {th[0] + step[0], th[1] + step[1], th[2] + step[2], th[3] + step[3]};
				double tc = evalCost(now, tr, ox, oy, priorR, priorSig);
				if (tc < cost) {
					th = tr;
					cost = tc;
					lambda = Math.max(1e-6, lambda * 0.3);
				} else {
					lambda *= 10.0;
				}
				if (Math.abs(step[0]) + Math.abs(step[1]) < 2.0 && it > 1) break;
			}
			buildNormal(now, th, ox, oy, priorR, priorSig);
			double[][] cov = invert4(a);
			if (cov == null) return;
			double r = Geo.dist(ox, oy, th[0], th[1]);
			double brg = Geo.bearing(ox, oy, th[0], th[1]);
			double lastB = bs[(head - 1 + CAP) % CAP];
			if (!Double.isFinite(th[0]) || !Double.isFinite(th[1]) || r < 200 || r > 14000
					|| Math.abs(Geo.angleDiff(brg, lastB)) > Math.toRadians(22)) {
				return;
			}
			double ux = Math.sin(brg), uy = Math.cos(brg);
			double varR = ux * ux * cov[0][0] + 2 * ux * uy * cov[0][1] + uy * uy * cov[1][1];
			double varC = uy * uy * cov[0][0] - 2 * ux * uy * cov[0][1] + ux * ux * cov[1][1];
			double tmaSig = 2.0 * Math.sqrt(Math.max(Math.max(varR, varC), 0.0)) + 50.0;
			if (tmaSig < track.sigma * 0.9 || tmaSig < 450.0) {
				double w = Geo.clamp(track.sigma * track.sigma / (track.sigma * track.sigma + tmaSig * tmaSig), 0.25, 0.85);
				track.x += (th[0] - track.x) * w;
				track.y += (th[1] - track.y) * w;
				double nvx = track.vx + (th[2] - track.vx) * w;
				double nvy = track.vy + (th[3] - track.vy) * w;
				double sp = Math.hypot(nvx, nvy);
				if (sp > 15.0) {
					nvx *= 15.0 / sp;
					nvy *= 15.0 / sp;
				}
				track.vx = nvx;
				track.vy = nvy;
				track.velocityKnown = track.velocityKnown || tmaSig < 480.0;
				track.sigma = Math.min(track.sigma, Math.max(tmaSig, 80.0));
			}
		}

		private double evalCost(double now, double[] th, double ox, double oy, double priorR, double priorSig) {
			double c = 0.0;
			for (int i = 0; i < n; i++) {
				double age = now - ts[i];
				if (age < 0 || age > 180.0) continue;
				double tx = th[0] - th[2] * age, ty = th[1] - th[3] * age;
				double pred = Math.atan2(tx - xs[i], ty - ys[i]);
				double r = Geo.angleDiff(pred, bs[i]);
				double s = sigs[i] * 2.0;
				c += Math.exp(-age / 120.0) * (r * r) / (s * s);
			}
			c += (th[2] * th[2] + th[3] * th[3]) / 25.0;
			double dr = Geo.dist(ox, oy, th[0], th[1]) - priorR;
			c += (dr * dr) / (priorSig * priorSig);
			return c;
		}

		private void buildNormal(double now, double[] th, double ox, double oy, double priorR, double priorSig) {
			for (int j = 0; j < 4; j++) {
				g[j] = 0.0;
				for (int k = 0; k < 4; k++) a[j][k] = 0.0;
			}
			double[] h = new double[4];
			for (int i = 0; i < n; i++) {
				double age = now - ts[i];
				if (age < 0 || age > 180.0) continue;
				double tau = -age;
				double dx = th[0] + th[2] * tau - xs[i], dy = th[1] + th[3] * tau - ys[i];
				double d2 = Math.max(dx * dx + dy * dy, 100.0);
				double pred = Math.atan2(dx, dy);
				double r = Geo.angleDiff(pred, bs[i]);
				h[0] = dy / d2;
				h[1] = -dx / d2;
				h[2] = h[0] * tau;
				h[3] = h[1] * tau;
				double s = sigs[i] * 2.0;
				double w = Math.exp(-age / 120.0) / (s * s);
				for (int j = 0; j < 4; j++) {
					g[j] += w * h[j] * r;
					for (int k = 0; k < 4; k++) a[j][k] += w * h[j] * h[k];
				}
			}
			a[2][2] += 0.04;
			a[3][3] += 0.04;
			g[2] -= 0.04 * th[2];
			g[3] -= 0.04 * th[3];
			double dx = th[0] - ox, dy = th[1] - oy;
			double d = Math.max(Math.hypot(dx, dy), 1.0);
			double lr = 1.0 / (priorSig * priorSig);
			double[] hr = {dx / d, dy / d};
			double rr = priorR - d;
			for (int j = 0; j < 2; j++) {
				g[j] += lr * hr[j] * rr;
				for (int k = 0; k < 2; k++) a[j][k] += lr * hr[j] * hr[k];
			}
		}

		private static double[][] invert4(double[][] m) {
			double[][] aug = new double[4][8];
			for (int i = 0; i < 4; i++) {
				System.arraycopy(m[i], 0, aug[i], 0, 4);
				aug[i][4 + i] = 1.0;
			}
			for (int col = 0; col < 4; col++) {
				int piv = col;
				for (int row = col + 1; row < 4; row++) {
					if (Math.abs(aug[row][col]) > Math.abs(aug[piv][col])) piv = row;
				}
				if (Math.abs(aug[piv][col]) < 1e-28) return null;
				double[] tmp = aug[col];
				aug[col] = aug[piv];
				aug[piv] = tmp;
				double dd = aug[col][col];
				for (int k = 0; k < 8; k++) aug[col][k] /= dd;
				for (int row = 0; row < 4; row++) {
					if (row == col) continue;
					double f = aug[row][col];
					if (f == 0.0) continue;
					for (int k = 0; k < 8; k++) aug[row][k] -= f * aug[col][k];
				}
			}
			double[][] inv = new double[4][4];
			for (int i = 0; i < 4; i++) System.arraycopy(aug[i], 4, inv[i], 0, 4);
			return inv;
		}
	}

	// ── Area sweep lookout (for systematic search) ───────────────────
	static final class Lookout {
		private static final int STEP = 4; // 400m search cells
		private final SeaChart chart;
		private final int cols, rows;
		private final long[] lastSwept;
		boolean haveGoal;
		boolean goalRequiresBridge;
		int goalBridgeToRegion;
		double goalEntryX, goalEntryY;
		double goalX, goalY;

		Lookout(SeaChart chart) {
			this.chart = chart;
			this.cols = (chart.n + STEP - 1) / STEP;
			this.rows = (chart.n + STEP - 1) / STEP;
			this.lastSwept = new long[cols * rows];
			java.util.Arrays.fill(lastSwept, -1_000_000L);
		}

		void markSwept(long tick, double sx, double sy, double sz) {
			for (int r = 0; r < rows; r++) {
				int gr = Math.min(chart.n - 1, r * STEP + STEP / 2);
				double cy = chart.cellY(gr);
				for (int c = 0; c < cols; c++) {
					int gc = Math.min(chart.n - 1, c * STEP + STEP / 2);
					if (chart.subCost[gr * chart.n + gc] == 0f) continue;
					double cx = chart.cellX(gc);
					double dist = Geo.dist(sx, sy, cx, cy);
					if (dist > 6500.0) continue;
					double cz = Math.max(-160.0, chart.ownFloor[gr * chart.n + gc] + 60.0);
					if (Geo.terrainOcclusionDb(chart.terrain, sx, sy, sz, cx, cy, cz, 50.0) < 42.0) {
						lastSwept[r * cols + c] = tick;
					}
				}
			}
		}

		double regionSweptFraction(int reg) {
			if (reg <= 0) return 0.0;
			int total = 0, swept = 0;
			for (int r = 0; r < rows; r++) {
				int gr = Math.min(chart.n - 1, r * STEP + STEP / 2);
				for (int c = 0; c < cols; c++) {
					int gc = Math.min(chart.n - 1, c * STEP + STEP / 2);
					int idx = gr * chart.n + gc;
					if (chart.subCost[idx] == 0f || chart.region[idx] != reg) continue;
					total++;
					if (lastSwept[r * cols + c] >= 0) swept++;
				}
			}
			return total > 0 ? (double) swept / total : 1.0;
		}

		/**
		 * Actively decides whether Greystone should cross a precomputed shallow saddle into another
		 * Major Basin based on map basin topology, sweep completion, and cross-ridge passive intel.
		 */
		boolean shouldActivelyCrossBasin(long tick, double sx, double sy, boolean neverEngaged,
				boolean heardEnemyRecently, int estEnemyMajor, double enemySigma, double enemyUpdateAgeSec) {
			if (!chart.hasSeparatedBasins) return false;
			int myReg = chart.regionAt(sx, sy);
			if (myReg == 0) return true;
			if (!chart.isMajorBasin(myReg)) {
				return tick > 50L * 90 && regionSweptFraction(myReg) >= 0.75;
			}
			if (!chart.hasBridgeFrom(myReg)) return false;

			double myShare = chart.regionShare(myReg);
			double mySwept = regionSweptFraction(myReg);

			// 1) Cross-ridge passive contact converged inside another Major Basin
			if (estEnemyMajor > 0 && estEnemyMajor != myReg && chart.isMajorBasin(estEnemyMajor)
					&& enemySigma < 1800.0 && enemyUpdateAgeSec < 300.0 && mySwept >= 0.60 && tick > 50L * 420) {
				return true;
			}
			// Once we have actively engaged the enemy in our current basin, never abandon this basin on a
			// blind sweep timer when a crippled opponent goes silent — only cross if passive TMA above
			// genuinely localizes them inside another Major Basin!
			if (!neverEngaged) {
				return false;
			}
			// 2) Small isolated spawn pocket (<35% of ocean): cross early once pocket is swept!
			if (myShare < 0.35 && (!heardEnemyRecently || estEnemyMajor != myReg)
					&& mySwept >= 0.80 && tick > 50L * 210) {
				return true;
			}
			// 3) Dominant main ocean (>=72% of map): never crawl onto a side-lagoon
			//    sill while an enemy is still audible anywhere, and sweep >=86% (>=24m) first!
			if (myShare >= 0.72) {
				return !heardEnemyRecently && mySwept >= 0.86 && tick > 50L * 1440;
			}
			// 4) Balanced split-ocean map (35%..72%): cross once >=84% of our half is swept without active fix
			long minTicks = 50L * (long) (240.0 + 1000.0 * myShare);
			return (!heardEnemyRecently || estEnemyMajor != myReg)
					&& mySwept >= 0.84 && tick > minTicks;
		}

		void chooseGoal(long tick, double sx, double sy, double hintX, double hintY, boolean useHint,
				double minHintDist, double hintAgeSec, boolean enemyDry, boolean activelyCross,
				int estEnemyMajor) {
			int myReg = chart.regionAt(sx, sy);
			double bestScore = -1e18;
			double bx = 0, by = 0;
			boolean found = false;
			goalRequiresBridge = false;
			goalBridgeToRegion = 0;

			double effMinDist = 0.0;
			if (useHint && minHintDist > 0.0) {
				double fade = Geo.clamp(1.0 - Math.max(0.0, hintAgeSec - 180.0) / 420.0 * 0.12, 0.88, 1.0);
				effMinDist = minHintDist * fade;
			}
			double selfToHint = useHint ? Geo.dist(sx, sy, hintX, hintY) : 0.0;

			for (int r = 0; r < rows; r++) {
				int gr = Math.min(chart.n - 1, r * STEP + STEP / 2);
				double cy = chart.cellY(gr);
				for (int c = 0; c < cols; c++) {
					int gc = Math.min(chart.n - 1, c * STEP + STEP / 2);
					int idx = gr * chart.n + gc;
					if (chart.subCost[idx] == 0f) continue;
					if (myReg != 0 && chart.region[idx] != myReg) continue;
					double cx = chart.cellX(gc);
					double dSelf = Geo.dist(sx, sy, cx, cy);
					if (dSelf < 900.0) continue;
					double dHint = useHint ? Geo.dist(cx, cy, hintX, hintY) : 0.0;
					if (effMinDist > 0.0) {
						if (dHint < effMinDist) continue;
						if (selfToHint > effMinDist * 0.90
								&& pointToSegmentDist(hintX, hintY, sx, sy, cx, cy) < effMinDist * 0.85) {
							continue;
						}
					}

					double staleness = Math.min(350.0, (tick - lastSwept[r * cols + c]) * DT);
					double centerBonus = Math.max(0.0, 5000.0 - Math.hypot(cx, cy)) * 0.08;
					double roomBonus = Math.min(chart.room[idx], 1500f) * 0.25;
					// Slight bonus for staging near an island bastion with good sea room!
					double bastionBonus = (chart.hasHardCover && chart.coverDist[idx] >= 350f
							&& chart.coverDist[idx] <= 1100f && chart.room[idx] >= 450f) ? 180.0 : 0.0;
					double hintBonus = useHint ? -dHint * 0.14 : 0.0;
					if (useHint && hintAgeSec < 420.0 && dHint <= 5200.0) {
						if (Geo.terrainOcclusionDb(chart.terrain, cx, cy, -52.0, hintX, hintY, -140.0, 100.0) < 45.0) {
							hintBonus += 240.0;
						}
					}

					double score = staleness * 3.0 + centerBonus + roomBonus + bastionBonus + hintBonus - dSelf * 0.12;
					if (score > bestScore) {
						bestScore = score;
						bx = cx;
						by = cy;
						found = true;
					}
				}
			}
			// Active topology-driven inter-basin crossing using precomputed cover-scored BasinPortals
			if (activelyCross && chart.hasSeparatedBasins) {
				int fromReg = chart.isMajorBasin(myReg) ? myReg : chart.nearestMajorBasinAt(sx, sy);
				if (chart.isMajorBasin(fromReg)) {
					int mb = chart.majorBasinCount;
					int[] regTotal = new int[mb + 1];
					int[] regUnswept = new int[mb + 1];
					double[] regMaxAge = new double[mb + 1];
					for (int r = 0; r < rows; r++) {
						int gr = Math.min(chart.n - 1, r * STEP + STEP / 2);
						for (int c = 0; c < cols; c++) {
							int gc = Math.min(chart.n - 1, c * STEP + STEP / 2);
							int idx = gr * chart.n + gc;
							int reg = chart.region[idx];
							if (chart.subCost[idx] > 0f && reg >= 1 && reg <= mb) {
								regTotal[reg]++;
								long ls = lastSwept[r * cols + c];
								if (ls < 0) {
									regUnswept[reg]++;
									regMaxAge[reg] = 1e6;
								} else {
									double age = (tick - ls) * DT;
									if (age > regMaxAge[reg]) regMaxAge[reg] = age;
								}
							}
						}
					}

					SeaChart.BasinPortal[] cands = new SeaChart.BasinPortal[mb * SeaChart.MAX_PORTALS_PER_PAIR];
					double[] candScores = new double[cands.length];
					int nCands = 0;

					for (int toReg = 1; toReg <= mb; toReg++) {
						if (toReg == fromReg) continue;
						int pCount = chart.portalCount(fromReg, toReg);
						if (pCount <= 0 || regTotal[toReg] <= 0) continue;
						double unsweptFrac = (double) regUnswept[toReg] / regTotal[toReg];
						boolean targetHasEnemy = (toReg == estEnemyMajor);
						if (!targetHasEnemy && unsweptFrac < 0.22 && regMaxAge[toReg] < 480.0) {
							continue;
						}
						double basinValue = (targetHasEnemy ? 2400.0 : 0.0)
								+ unsweptFrac * 1800.0
								+ Math.min(1500.0, regUnswept[toReg] * 16.0)
								+ Math.min(450.0, regMaxAge[toReg]) * 0.8;

						for (int p = 0; p < pCount; p++) {
							SeaChart.BasinPortal portal = chart.portal(fromReg, toReg, p);
							double dEntry = Geo.dist(sx, sy, portal.entryX, portal.entryY);
							double score = basinValue + portal.baseScore - dEntry * 0.11;

							if (useHint) {
								double dExitEnemy = Geo.dist(portal.exitX, portal.exitY, hintX, hintY);
								if (!enemyDry && hintAgeSec < 240.0) {
									// Never emerge at shallow depth straight into an armed enemy's kill zone
									if (dExitEnemy < 1850.0) continue;
									if (dExitEnemy < 3200.0) {
										double ezCheck = Math.max(-120.0, portal.exitFloor + 35.0);
										double occ = (portal.exitCoverScore >= 95.0f)
												? Geo.terrainOcclusionDb(chart.terrain, portal.exitX, portal.exitY,
														ezCheck, hintX, hintY, -140.0, 80.0)
												: 0.0;
										if (portal.exitCoverScore >= 95.0f && occ >= 50.0) {
											score += 280.0; // solid island/ridge masks our exit plunge pool!
										} else {
											score -= (3200.0 - dExitEnemy) * 0.85;
										}
									} else {
										score -= Math.max(0.0, dExitEnemy - 3600.0) * 0.12;
									}
								} else {
									score -= dExitEnemy * 0.15;
								}
							}
							cands[nCands] = portal;
							candScores[nCands] = score;
							nCands++;
						}
					}

					boolean[] tried = new boolean[nCands];
					for (int attempt = 0; attempt < nCands; attempt++) {
						int bestIdx = -1;
						double bestPortalScore = -1e18;
						for (int i = 0; i < nCands; i++) {
							if (!tried[i] && candScores[i] > bestPortalScore) {
								bestPortalScore = candScores[i];
								bestIdx = i;
							}
						}
						if (bestIdx < 0) break;
						tried[bestIdx] = true;
						SeaChart.BasinPortal chosen = cands[bestIdx];
						if (chart.planBridgeRoute(sx, sy, chosen.exitX, chosen.exitY)) {
							haveGoal = true;
							goalRequiresBridge = true;
							goalBridgeToRegion = chosen.toRegion;
							goalEntryX = chosen.entryX;
							goalEntryY = chosen.entryY;
							goalX = chosen.exitX;
							goalY = chosen.exitY;
							return;
						}
					}
				}
			}
			// Fallback if current region has no distant unswept cells
			if (!found && myReg != 0) {
				for (int r = 0; r < rows; r++) {
					int gr = Math.min(chart.n - 1, r * STEP + STEP / 2);
					double cy = chart.cellY(gr);
					for (int c = 0; c < cols; c++) {
						int gc = Math.min(chart.n - 1, c * STEP + STEP / 2);
						int idx = gr * chart.n + gc;
						if (chart.subCost[idx] == 0f) continue;
						double cx = chart.cellX(gc);
						double dSelf = Geo.dist(sx, sy, cx, cy);
						if (dSelf < 900.0) continue;
						double staleness = Math.min(350.0, (tick - lastSwept[r * cols + c]) * DT);
						double score = staleness * 3.0 - dSelf * 0.15;
						if (score > bestScore) {
							bestScore = score;
							bx = cx;
							by = cy;
							found = true;
						}
					}
				}
			}
			haveGoal = found;
			goalX = bx;
			goalY = by;
		}

		private static double pointToSegmentDist(double px, double py, double x0, double y0, double x1, double y1) {
			double dx = x1 - x0, dy = y1 - y0;
			double len2 = dx * dx + dy * dy;
			if (len2 < 1.0) return Geo.dist(px, py, x0, y0);
			double t = Geo.clamp(((px - x0) * dx + (py - y0) * dy) / len2, 0.0, 1.0);
			return Geo.dist(px, py, x0 + t * dx, y0 + t * dy);
		}
	}

	// ── State fields ─────────────────────────────────────────────────
	private final MatchContext context;
	private final SeaChart chart;

	final EnemyTrack enemy = new EnemyTrack();
	final Lookout lookout;
	private final PassiveTma passiveTma = new PassiveTma();
	final Weapon[] weapons = new Weapon[24];

	// Own weapon bookkeeping
	private final long[] ownLaunchTicks = new long[16];
	private int ownLaunches;
	private int ownDetonations;
	private int pendingOwnEchoes;
	private long lastOwnLaunchTick = -100_000;
	private double lastOwnLaunchX, lastOwnLaunchY;
	double lastFuseUsed = 15.5;

	// Opponent profile & combat bookkeeping
	double enemyHp;
	boolean enemyDead;
	long enemyDeadTick = -100_000;
	int ownHits;
	int enemyPings;
	int rapidEnemyPings;
	long lastEnemyPingTick = -100_000;
	double lastEnemyPingBearing = Double.NaN;
	long firstContactTick = -1;
	int enemyTorpsLaunched;
	int currentSalvoPeak;
	int salvoStartDetCount;
	long salvoPeakRiseTick = -100_000;
	long lastHostileEchoTick = -100_000;
	// Engine-verified destroyed enemy torpedoes (deduplicated by ExplosionEvent.torpedoId())
	private final int[] enemyDetIds = new int[32];
	private int enemyDetCount;

	// 0 = unknown, +1 = runs when shot at, -1 = does not run
	int enemyRuns;
	boolean enemyRunsObserved;
	private int hitsAtLastSalvo;
	private boolean salvoJudged = true;

	// Launch transient detector (1.5s 120 dB tube flood/ejection spike)
	private double basePassiveSe = Double.NaN;
	private long lastSubHeardTick = -100_000;
	private double blipStart = Double.NaN;
	private double blipLast = Double.NaN;
	private double blipMaxSe;
	private double blipBearing;
	private boolean blipFromSilence;
	long launchAlertTick = -100_000;
	double launchAlertBearing = Double.NaN;

	// Passive torpedo early warning
	long passiveTorpWarningTick = -100_000;
	long passiveTorpStartTick = -100_000;
	double passiveTorpBearing = Double.NaN;
	boolean gotActiveEnemyThisTick;

	SonarIntel(MatchContext context, SeaChart chart) {
		this.context = context;
		this.chart = chart;
		this.lookout = new Lookout(chart);
		this.enemyHp = context.config().startingHp();
		for (int i = 0; i < weapons.length; i++) {
			weapons[i] = new Weapon();
		}
	}

	void noteOwnLaunch(long tick, double x, double y, double fuseRadius) {
		ownLaunchTicks[ownLaunches % ownLaunchTicks.length] = tick;
		ownLaunches++;
		pendingOwnEchoes++;
		lastOwnLaunchTick = tick;
		lastOwnLaunchX = x;
		lastOwnLaunchY = y;
		lastFuseUsed = fuseRadius;
		hitsAtLastSalvo = ownHits;
		salvoJudged = false;
	}

	int ownWeaponsRunning(long tick) {
		int recent = 0;
		for (int i = 0; i < Math.min(ownLaunches, ownLaunchTicks.length); i++) {
			// Own torpedoes run 360 s on the duty cycle and die about 10 s after that. A shorter window
			// counts their echoes as hostile and declares the enemy dry too early.
			if ((tick - ownLaunchTicks[i]) * DT < Geo.OWN_TORP_FUEL_SECONDS + 20.0) recent++;
		}
		int old = Math.max(0, ownLaunches - recent);
		return Math.max(0, recent - Math.max(0, ownDetonations - old));
	}

	int totalEnemyTorpsEstimated() {
		// Exact non-overlapping union of engine-verified detonations + silent/in-flight salvos:
		// torpedoes from the active salvo that already detonated are subtracted so we NEVER double-count!
		int detSinceSalvo = Math.max(0, enemyDetCount - salvoStartDetCount);
		int unexplodedInSalvo = Math.max(0, currentSalvoPeak - detSinceSalvo);
		return enemyDetCount + enemyTorpsLaunched + unexplodedInSalvo;
	}

	boolean isEnemyDry() {
		// Require ALL enemy torpedoes accounted for via exact detonations or fully expired (>245s) salvos!
		return (enemyDetCount + enemyTorpsLaunched) >= context.config().torpedoCount();
	}

	boolean isActivePingingEnemy(long tick) {
		if (enemyPings >= 4) return true;
		if (firstContactTick >= 0 && (tick - firstContactTick) * DT > 25.0 && enemyPings >= 3) return true;
		return false;
	}

	void update(SubmarineInput in, double ownNoiseDb, boolean wePingedLastTick) {
		long tick = in.tick();
		double now = tick * DT;
		var self = in.self();
		Vec3 pos = self.pose().position();
		double x = pos.x(), y = pos.y(), z = pos.z();
		double heading = self.pose().heading();
		ownHeading = heading;

		enemy.coastDecay(tick);
		processExplosions(in, tick, x, y);

		gotActiveEnemyThisTick = false;
		processActiveReturns(in, tick, x, y, z);
		if (wePingedLastTick && !gotActiveEnemyThisTick) {
			lookout.markSwept(tick, x, y, z);
		}
		processPassiveContacts(in, tick, now, x, y, heading, ownNoiseDb);

		expireWeapons(tick, x, y, z);
		judgeLastSalvo(tick, x, y);

		// Flush active salvo cleanly: either every weapon in it already detonated (recorded in
		// enemyDetCount!) or >245s elapsed since last hostile echo (beyond max torpedo endurance!).
		if (currentSalvoPeak > 0) {
			int detSinceSalvo = Math.max(0, enemyDetCount - salvoStartDetCount);
			if (detSinceSalvo >= currentSalvoPeak && (tick - lastHostileEchoTick) > 50L * 8) {
				currentSalvoPeak = 0;
				salvoStartDetCount = enemyDetCount;
			} else if ((tick - lastHostileEchoTick) > 50L * 245) {
				enemyTorpsLaunched += Math.max(0, currentSalvoPeak - detSinceSalvo);
				currentSalvoPeak = 0;
				salvoStartDetCount = enemyDetCount;
			}
		}
		if (firstContactTick < 0 && enemy.valid) {
			firstContactTick = tick;
		}
		// Never guess enemyRuns = 1 before observing an actual reaction to our probing shot!
	}

	private void processExplosions(SubmarineInput in, long tick, double x, double y) {
		for (ExplosionEvent e : in.explosionEvents()) {
			if (e.ownTorpedo()) {
				ownDetonations++;
				if (e.submarineHit() && e.rangeMetres() > 90.0 && !enemyDead) {
					ownHits++;
					double estDmg = 1200.0 * Geo.sq(1.0 - lastFuseUsed / context.config().blastRadius());
					enemyHp -= Math.max(220.0, estDmg);
					double ex = x + Math.sin(e.bearing()) * e.rangeMetres();
					double ey = y + Math.cos(e.bearing()) * e.rangeMetres();
					enemy.addExplosionFix(tick, ex, ey);
					if (enemyHp <= 0.0) {
						enemyDead = true;
						enemyDeadTick = tick;
					}
				}
			} else {
				// Record every unique destroyed enemy torpedo (hit, terrain crash, stall, or self-destruct!)
				int tid = e.torpedoId();
				boolean seen = false;
				for (int i = 0; i < enemyDetCount; i++) {
					if (enemyDetIds[i] == tid) {
						seen = true;
						break;
					}
				}
				if (!seen && enemyDetCount < enemyDetIds.length) {
					enemyDetIds[enemyDetCount++] = tid;
				}
			}
			// Remove matching weapon near explosion bearing
			Weapon best = null;
			double bestDiff = Math.toRadians(18.0);
			for (Weapon w : weapons) {
				if (!w.live) continue;
				double wb = Geo.bearing(x, y, w.px(tick), w.py(tick));
				double d = Math.abs(Geo.angleDiff(wb, e.bearing()));
				if (d < bestDiff) {
					bestDiff = d;
					best = w;
				}
			}
			if (best != null) best.live = false;
		}
		// NEVER permanently sleep thinking a damaged enemy is dead! If the match is still running
		// 14s after our last hit (and no own torpedoes are still flying), they survived -> finish them!
		if (enemyDead && (tick - enemyDeadTick) > 50 * 14 && ownWeaponsRunning(tick) == 0) {
			enemyDead = false;
			enemyHp = 280.0;
		}
	}

	private void processActiveReturns(SubmarineInput in, long tick, double x, double y, double z) {
		List<SonarContact> returns = in.activeSonarReturns();
		if (returns.isEmpty()) return;

		// Exact API separation: submarine active returns ALWAYS have solutionQuality > 0 (0.95)!
		SonarContact sub = null;
		for (SonarContact c : returns) {
			if (c.range() > 0.0 && c.solutionQuality() > 0.0) {
				if (sub == null || c.signalExcess() > sub.signalExcess()) {
					sub = c;
				}
			}
		}
		if (sub != null) {
			double dz = Double.isFinite(sub.estimatedDepth()) ? sub.estimatedDepth() - z : 0.0;
			double gr = Math.sqrt(Math.max(0.0, sub.range() * sub.range() - dz * dz));
			double ex = x + Math.sin(sub.bearing()) * gr;
			double ey = y + Math.cos(sub.bearing()) * gr;
			enemy.addActiveFix(tick, ex, ey, sub.estimatedDepth(), sub.range());
			gotActiveEnemyThisTick = true;
		}

		// Mark miss counter before absorbing active weapon echoes
		for (Weapon w : weapons) {
			if (w.live) w.misses++;
		}
		int activeWeaponEchoes = 0;
		for (SonarContact c : returns) {
			if (c == sub || !(c.range() > 0.0)) continue;
			// Torpedo active return (solutionQuality == 0)
			activeWeaponEchoes++;
			double dz = Double.isFinite(c.estimatedDepth()) ? c.estimatedDepth() - z : 0.0;
			double gr = Math.sqrt(Math.max(0.0, c.range() * c.range() - dz * dz));
			double wx = x + Math.sin(c.bearing()) * gr;
			double wy = y + Math.cos(c.bearing()) * gr;
			observeActiveWeapon(tick, x, y, wx, wy, c.estimatedDepth(), c.bearing(), c.range());
		}

		int hostileCount = Math.max(0, activeWeaponEchoes - ownWeaponsRunning(tick));
		if (hostileCount > 0) {
			if (currentSalvoPeak == 0) {
				salvoStartDetCount = enemyDetCount;
				salvoPeakRiseTick = tick;
			} else if (hostileCount > currentSalvoPeak) {
				salvoPeakRiseTick = tick;
			}
			currentSalvoPeak = Math.max(currentSalvoPeak, hostileCount);
			lastHostileEchoTick = tick;
		}
	}

	private void observeActiveWeapon(long tick, double selfX, double selfY, double wx, double wy, double wz,
			double brg, double slantRange) {
		double range = Math.hypot(wx - selfX, wy - selfY);
		Weapon best = null;
		double bestD = Double.MAX_VALUE;
		for (Weapon w : weapons) {
			if (!w.live || w.activeFixTick == tick) continue;
			double dt = (tick - w.tick) * DT;
			double gate = 60.0 + 28.0 * Math.min(dt, 25.0);
			double dPred = Math.hypot(wx - (w.x + w.vx * dt), wy - (w.y + w.vy * dt));
			double dPlain = Math.hypot(wx - w.x, wy - w.y);
			if (Math.min(dPred, dPlain) < gate && dPred < bestD) {
				bestD = dPred;
				best = w;
			}
		}
		if (best != null) {
			double dt = (tick - best.tick) * DT;
			if (dt > 0.4) {
				best.vx = (wx - best.x) / dt;
				best.vy = (wy - best.y) / dt;
				if (Double.isFinite(best.range)) {
					double instClosing = (best.range - range) / dt;
					best.closing = Double.isNaN(best.closing) ? instClosing
							: (0.65 * best.closing + 0.35 * instClosing);
				}
			}
			best.x = wx;
			best.y = wy;
			best.z = wz;
			best.bearing = brg;
			best.range = range;
			best.tick = tick;
			best.activeFixTick = tick;
			best.sightings++;
			best.misses = 0;
			return;
		}
		Weapon slot = allocWeapon();
		if (slot == null) return;
		slot.live = true;
		slot.x = wx;
		slot.y = wy;
		slot.z = wz;
		slot.vx = slot.vy = 0.0;
		slot.bearing = brg;
		slot.range = range;
		slot.closing = Double.NaN;
		slot.tick = slot.firstTick = slot.activeFixTick = tick;
		slot.sightings = 1;
		slot.misses = 0;

		double sinceOwn = lastOwnLaunchTick < 0 ? 1e9 : (tick - lastOwnLaunchTick) * DT;
		slot.own = pendingOwnEchoes > 0 && sinceOwn < 18.0
				&& Math.hypot(wx - lastOwnLaunchX, wy - lastOwnLaunchY) < 26.0 * sinceOwn + 150.0;
		slot.hostile = false;
		slot.launchTick = tick;
		if (slot.own) {
			pendingOwnEchoes--;
			slot.launchTick = lastOwnLaunchTick;
		} else if (enemy.valid && Math.hypot(wx - enemy.px(tick), wy - enemy.py(tick)) < 900.0) {
			slot.hostile = true;
		}
	}

	private void processPassiveContacts(SubmarineInput in, long tick, double now, double x, double y,
			double heading, double ownNoiseDb) {
		SonarContact sub = null;
		int passiveTorps = 0;
		double loudestTorpSe = -1.0;
		double loudestTorpBrg = Double.NaN;
		boolean anyUnexplainedTorp = false;

		for (SonarContact c : in.sonarContacts()) {
			// Exact API contract: passive submarine contacts use ContactTracker (solutionQuality > 0
			// or rangeUncertainty > 0), and 0.1.4+ also classifies blade-rate > 65 Hz as TORPEDO.
			boolean isTorp = (c.solutionQuality() == 0.0 && c.rangeUncertainty() == 0.0
					&& c.range() == 0.0 && Double.isNaN(c.estimatedSourceLevel()))
					|| c.classification() == SonarContact.Classification.TORPEDO;
			if (isTorp) {
				passiveTorps++;
				// Check if explained by a known own weapon bearing
				boolean matchesOwn = false;
				for (Weapon w : weapons) {
					if (w.live && w.own && !w.hostile) {
						double wb = Geo.bearing(x, y, w.px(tick), w.py(tick));
						if (Math.abs(Geo.angleDiff(wb, c.bearing())) < Math.toRadians(22.0)) {
							matchesOwn = true;
							break;
						}
					}
				}
				if (!matchesOwn) {
					double sinceOwn = (tick - lastOwnLaunchTick) * DT;
					if (sinceOwn >= 0 && sinceOwn < 20.0 && ownWeaponsRunning(tick) > 0) {
						// Very fresh own launch not yet seen on active ping
						double ownBrg = Geo.bearing(x, y, lastOwnLaunchX, lastOwnLaunchY);
						if (Math.abs(Geo.angleDiff(heading, c.bearing())) < Math.toRadians(70.0)
								|| Math.abs(Geo.angleDiff(ownBrg, c.bearing())) < Math.toRadians(50.0)) {
							matchesOwn = true;
						}
					}
				}
				if (!matchesOwn) {
					anyUnexplainedTorp = true;
					if (c.signalExcess() > loudestTorpSe) {
						loudestTorpSe = c.signalExcess();
						loudestTorpBrg = c.bearing();
					}
				}
			} else {
				if (sub == null || c.signalExcess() > sub.signalExcess()) {
					sub = c;
				}
			}
		}

		if (passiveTorps > ownWeaponsRunning(tick) || anyUnexplainedTorp) {
			if ((tick - passiveTorpWarningTick) > 50 * 12) {
				passiveTorpStartTick = tick;
			}
			passiveTorpWarningTick = tick;
			if (Double.isFinite(loudestTorpBrg)) {
				passiveTorpBearing = loudestTorpBrg;
			}
		}

		if (sub != null) {
			if (sub.signalExcess() > 82.0) {
				long gap = tick - lastEnemyPingTick;
				if (gap > 80) {
					enemyPings++;
					if (lastEnemyPingTick >= 0 && gap <= 50L * 9) {
						rapidEnemyPings++;
					}
				}
				lastEnemyPingTick = tick;
				lastEnemyPingBearing = sub.bearing();
			}

			// Launch transient detector (1.5s 120 dB spike)
			boolean nonPing = sub.signalExcess() <= 82.0;
			boolean loudTransient = false;
			if (nonPing) {
				boolean jump = Double.isFinite(basePassiveSe) && sub.signalExcess() > basePassiveSe + 11.5;
				if (Double.isNaN(blipStart) && ((tick - lastSubHeardTick) * DT > 4.0 || jump)) {
					blipStart = now;
					blipFromSilence = (tick - lastSubHeardTick) * DT > 4.0;
					blipBearing = sub.bearing();
					blipMaxSe = sub.signalExcess();
				}
				if (!Double.isNaN(blipStart) && (blipFromSilence || jump)) {
					blipLast = now;
					blipMaxSe = Math.max(blipMaxSe, sub.signalExcess());
					loudTransient = true;
				}
				lastSubHeardTick = tick;
			}
			if (!Double.isNaN(blipStart) && blipLast - blipStart > 2.4) {
				blipStart = Double.NaN;
				loudTransient = false;
			}
			if (!Double.isNaN(blipStart) && now - blipLast > 0.3) {
				double dur = blipLast - blipStart;
				if (dur >= 0.9 && dur <= 2.4 && blipMaxSe >= 8.5) {
					launchAlertTick = tick;
					launchAlertBearing = blipBearing;
				}
				blipStart = Double.NaN;
			}
			if (!loudTransient && nonPing) {
				basePassiveSe = Double.isFinite(basePassiveSe)
						? basePassiveSe * 0.9 + sub.signalExcess() * 0.1 : sub.signalExcess();
			}

			enemy.addPassiveBearing(tick, x, y, sub);
			passiveTma.add(now, x, y, sub.bearing(), sub.bearingUncertainty());
			if (enemy.activeAgeSec(tick) > 20.0) {
				passiveTma.tryRefine(now, x, y, enemy);
			}
		} else if (!Double.isNaN(blipStart) && now - blipLast > 0.3) {
			double dur = blipLast - blipStart;
			if (dur >= 0.9 && dur <= 2.4 && blipMaxSe >= 8.5) {
				launchAlertTick = tick;
				launchAlertBearing = blipBearing;
			}
			blipStart = Double.NaN;
		}
	}

	private Weapon allocWeapon() {
		for (Weapon w : weapons) {
			if (!w.live) return w;
		}
		return null;
	}

	private void expireWeapons(long tick, double sx, double sy, double sz) {
		for (Weapon w : weapons) {
			if (!w.live) continue;
			double unseen = (tick - w.tick) * DT;
			// A hostile torpedo still running fast after its nominal fuel is a duty-cycle weapon:
			// from then on assume 360 s for this opponent.
			if (w.hostile && !foeLongTorps && (tick - w.launchTick) * DT > 256.0
					&& (tick - w.activeFixTick) * DT < 6.0 && Math.hypot(w.vx, w.vy) > 16.0) {
				foeLongTorps = true;
			}
			w.extra = (!w.own && foeLongTorps) ? 120.0 : 0.0;
			double effFuel = w.own ? w.fuelLeft(tick) : w.hostileFuelLeft(tick);
			if (effFuel < -10.0) {
				w.live = false;
				continue;
			}
			if (w.hostile) {
				// NEVER drop a confirmed hostile torpedo just because a ridge briefly occluded it!
				// A torpedo chasing us from astern sits in our baffles: not seeing it proves nothing,
				// so it stays a threat until its fuel is gone.
				boolean masked = inBaffles(sx, sy, w.x, w.y);
				if (masked) {
					// keep
				} else if (unseen > 115.0) {
					w.live = false;
				} else if (w.misses >= 6 && unseen > 26.0) {
					double occ = Geo.terrainOcclusionDb(chart.terrain, sx, sy, sz, w.px(tick), w.py(tick), -45.0, 50.0);
					if (occ < 35.0) {
						w.live = false;
					}
				}
			} else if ((w.misses >= 4 && unseen > 20.0) || unseen > 65.0) {
				w.live = false;
			}
		}
		if (pendingOwnEchoes > 0 && (tick - lastOwnLaunchTick) * DT > 22.0) {
			pendingOwnEchoes = 0;
		}
	}

	private void judgeLastSalvo(long tick, double sx, double sy) {
		if (salvoJudged) return;
		double since = (tick - lastOwnLaunchTick) * DT;
		if (enemy.valid && enemy.velocityKnown && enemy.activeAgeSec(tick) < 6.0 && since > 8.0 && since < 190.0) {
			double brg = Geo.bearing(sx, sy, enemy.px(tick), enemy.py(tick));
			double opening = enemy.vx * Math.sin(brg) + enemy.vy * Math.cos(brg);
			if ((enemy.speed() > 11.3 && opening > 4.2) || (enemy.speed() > 11.7 && since > 16.0)) {
				enemyRuns = 1;
				enemyRunsObserved = true;
				salvoJudged = true;
				return;
			}
		}
		if (ownHits > hitsAtLastSalvo) {
			if (!enemyRunsObserved) {
				enemyRuns = -1;
				enemyRunsObserved = true;
			}
			salvoJudged = true;
		} else if (since > 250.0) {
			salvoJudged = true;
		}
	}

	boolean isWeaponThreat(Weapon w, long tick, double sx, double sy) {
		if (!w.live) return false;
		double fuel = w.own ? w.fuelLeft(tick) : w.hostileFuelLeft(tick);
		if (fuel <= -3.0) return false;
		double range = Math.hypot(w.px(tick) - sx, w.py(tick) - sy);
		if (range > 23.0 * Math.max(fuel, 0.0) + 320.0) return false;
		if (w.own) {
			return Double.isFinite(w.closing) && w.closing > 9.0 && range < 950.0 && (tick - w.firstTick) > 50 * 18;
		}
		if (w.hostile) {
			// Sticky threat for confirmed hostile torpedoes: never drop EVADE on a noisy ping!
			return Double.isNaN(w.closing) || w.closing > -5.5 || range < 2800.0;
		}
		boolean coming = Double.isFinite(w.closing) && w.closing > 4.0;
		if (coming && w.closing > 7.5 && range < 4900.0) {
			w.hostile = true;
		}
		return coming;
	}

	/** Closest active hostile torpedo range (m), or Double.POSITIVE_INFINITY if none. */
	Weapon closestHostileWeapon(long tick, double sx, double sy) {
		Weapon best = null;
		double bestR = Double.POSITIVE_INFINITY;
		for (Weapon w : weapons) {
			if (!isWeaponThreat(w, tick, sx, sy)) continue;
			double r = Math.hypot(w.px(tick) - sx, w.py(tick) - sy);
			if (r < bestR) {
				bestR = r;
				best = w;
			}
		}
		return best;
	}
}
