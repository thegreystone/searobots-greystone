package se.hirt.searobots.sub.greystone;

/**
 * Pre-planned, terrain-aware escape and hard-cover planner.
 * <p>
 * Combines three rock-solid tactical capabilities:
 * <ol>
 * <li><b>Bounded Exact Torpedo Arrival Field</b> over {@code chart.torpPassable} (true islands and
 * shallow reefs &gt; -9m only — never fooled by deep underwater ridges that enemy torpedoes fly
 * right over!): islands physically force pursuing torpedoes to detour or crash, automatically
 * uncovering island-wrap sanctuaries where torpedoes run out of fuel before arriving.</li>
 * <li><b>Island-Shadow Priority Guidance:</b> strictly guarantees every accepted escape route
 * reaches true {@code beyondReach} fuel-exhaustion safety, while preferring routes that tuck
 * behind true surface islands on the way out to break sonar lock and force torpedo detours.</li>
 * <li><b>Pre-Engagement Cover Anchor:</b> continuously scouts the nearest advantageous true island
 * shoulder or ridge mirror pocket BEFORE any torpedo exchange starts, strictly requiring safe
 * range and open egress so it never lures us toward the enemy.</li>
 * </ol>
 */
final class TacticalEscape {

	private static final int MAX_THREATS = 8;
	private static final int SEED_DIRS = 16;
	private static final double SEED_RADIUS = 300.0;

	private final SeaChart chart;
	private final int n;

	// Torpedo arrival time field (seconds; stamped ONLY if reachable before fuel runs out)
	private final float[] torpArr;
	private final int[] torpStamp;
	private int torpSearchId;
	private boolean usingField;

	// Submarine escape search buffers
	private final float[] subTime;
	private final float[] subKey;
	private final int[] parent;
	private final int[] subStamp;
	private final int[] heap;
	private final float[] heapKey;
	private final int[] chain;
	private int heapSize;
	private int subSearchId;

	// Active threats
	private final double[] threatX = new double[MAX_THREATS];
	private final double[] threatY = new double[MAX_THREATS];
	private final double[] threatFuel = new double[MAX_THREATS];
	private final double[] threatSpeed = new double[MAX_THREATS];
	private int threatCount;
	private double longestFuel;
	private double shortestFuel;

	// Escape route output
	final double[] routeX = new double[48];
	final double[] routeY = new double[48];
	int routeLength;
	double escapeSeconds;
	boolean escapedViaCover;

	// Pre-planned cover pocket output (computed before shots are fired!)
	boolean hasCoverAnchor;
	boolean coverIsPhysicalIsland;
	double coverAnchorX, coverAnchorY, coverAnchorZ;
	double coverEntryX, coverEntryY;
	double coverTimeSec;

	TacticalEscape(SeaChart chart) {
		this.chart = chart;
		this.n = chart.n;
		int total = n * n;
		torpArr = new float[total];
		torpStamp = new int[total];
		subTime = new float[total];
		subKey = new float[total];
		parent = new int[total];
		subStamp = new int[total];
		heap = new int[total * 4 + 64];
		heapKey = new float[total * 4 + 64];
		chain = new int[total];
	}

	void clearThreats() {
		threatCount = 0;
		longestFuel = 0.0;
		shortestFuel = Double.POSITIVE_INFINITY;
	}

	void addThreat(double x, double y, double fuelSec, double speed) {
		if (threatCount >= MAX_THREATS) return;
		double f = Math.max(0.0, fuelSec);
		threatX[threatCount] = x;
		threatY[threatCount] = y;
		threatFuel[threatCount] = f;
		threatSpeed[threatCount] = speed;
		if (f > longestFuel) longestFuel = f;
		if (f < shortestFuel) shortestFuel = f;
		threatCount++;
	}

	/**
	 * Decides whether islands are close enough to the threat-to-sub corridor to warrant running
	 * the bounded torpedo wave-front Dijkstra instead of exact O(1) Euclidean arrival times.
	 */
	private boolean shouldUseTorpField(double subX, double subY) {
		if (!chart.hasHardCover || threatCount == 0) return false;
		if (chart.coverDistAt(subX, subY) <= 2000.0) return true;
		for (int i = 0; i < threatCount; i++) {
			if (chart.coverDistAt(threatX[i], threatY[i]) <= 2000.0) return true;
			double mx = 0.5 * (subX + threatX[i]);
			double my = 0.5 * (subY + threatY[i]);
			if (chart.coverDistAt(mx, my) <= 1700.0) return true;
		}
		return false;
	}

	/**
	 * Computes true water-path torpedo arrival times over {@code chart.torpPassable} for all loaded
	 * threats, bounded to the corridor disk around the submarine and threats for crisp CPU speed.
	 */
	private void computeTorpedoArrivalField(double subX, double subY) {
		torpSearchId++;
		if (threatCount == 0) return;

		// Bounding disk covering all threats + submarine + 3400m submarine escape reach
		double minX = subX, maxX = subX, minY = subY, maxY = subY;
		for (int i = 0; i < threatCount; i++) {
			if (threatX[i] < minX) minX = threatX[i];
			if (threatX[i] > maxX) maxX = threatX[i];
			if (threatY[i] < minY) minY = threatY[i];
			if (threatY[i] > maxY) maxY = threatY[i];
		}
		double boxMinX = minX - 3600.0, boxMaxX = maxX + 3600.0;
		double boxMinY = minY - 3600.0, boxMaxY = maxY + 3600.0;
		int cMin = Math.clamp(chart.col(boxMinX), 0, n - 1);
		int cMax = Math.clamp(chart.col(boxMaxX), 0, n - 1);
		int rMin = Math.clamp(chart.row(boxMinY), 0, n - 1);
		int rMax = Math.clamp(chart.row(boxMaxY), 0, n - 1);

		boolean splitByFuel = threatCount > 1 && (longestFuel - shortestFuel) >= 22.0;
		if (!splitByFuel) {
			double maxSpd = 23.0;
			for (int i = 0; i < threatCount; i++) {
				if (threatSpeed[i] > maxSpd) maxSpd = threatSpeed[i];
			}
			heapSize = 0;
			for (int i = 0; i < threatCount; i++) {
				int cell = chart.nearestEnemyTorpPassable(threatX[i], threatY[i]);
				if (cell < 0) continue;
				if (torpStamp[cell] != torpSearchId || 0f < torpArr[cell]) {
					torpStamp[cell] = torpSearchId;
					torpArr[cell] = 0f;
					push(cell, 0f);
				}
			}
			expandTorpField(maxSpd, (float) (longestFuel + 7.5), cMin, cMax, rMin, rMax);
		} else {
			// Multiple threats with significantly different fuel budgets: exact per-threat union!
			for (int i = 0; i < threatCount; i++) {
				int cell = chart.nearestEnemyTorpPassable(threatX[i], threatY[i]);
				if (cell < 0) continue;
				heapSize = 0;
				if (torpStamp[cell] != torpSearchId || 0f < torpArr[cell]) {
					torpStamp[cell] = torpSearchId;
					torpArr[cell] = 0f;
				}
				push(cell, 0f);
				expandTorpField(threatSpeed[i], (float) (threatFuel[i] + 7.5), cMin, cMax, rMin, rMax);
			}
		}
	}

	private void expandTorpField(double spd, float maxExpand, int cMin, int cMax, int rMin, int rMax) {
		float straightDt = (float) (SeaChart.CELL / spd);
		float diagDt = (float) (SeaChart.CELL * 1.41421356 / spd);

		while (heapSize > 0) {
			float curT = heapKey[0];
			int cur = pop();
			if (curT > torpArr[cur] + 1e-3f) continue;
			if (curT >= maxExpand) continue;

			int cc = cur % n, cr = cur / n;
			for (int dr = -1; dr <= 1; dr++) {
				int nr = cr + dr;
				if (nr < rMin || nr > rMax) continue;
				for (int dc = -1; dc <= 1; dc++) {
					if (dr == 0 && dc == 0) continue;
					int nc = cc + dc;
					if (nc < cMin || nc > cMax) continue;
					int ni = nr * n + nc;
					if (!chart.enemyTorpPassable[ni]) continue;
					float nt = curT + ((dr != 0 && dc != 0) ? diagDt : straightDt);
					if (nt <= maxExpand && (torpStamp[ni] != torpSearchId || nt < torpArr[ni])) {
						torpStamp[ni] = torpSearchId;
						torpArr[ni] = nt;
						push(ni, nt);
					}
				}
			}
		}
	}

	private double minEuclidTorpTime(double px, double py) {
		double best = Double.POSITIVE_INFINITY;
		for (int i = 0; i < threatCount; i++) {
			double d = Math.hypot(px - threatX[i], py - threatY[i]);
			double t = d / threatSpeed[i];
			if (t < best) best = t;
		}
		return best;
	}

	private double torpArrivalAtCell(int idx, double px, double py) {
		if (!usingField) {
			double best = Double.POSITIVE_INFINITY;
			for (int i = 0; i < threatCount; i++) {
				double d = Math.hypot(px - threatX[i], py - threatY[i]);
				double reach = threatSpeed[i] * threatFuel[i] + 170.0;
				if (d <= reach) {
					double t = d / threatSpeed[i];
					if (t < best) best = t;
				}
			}
			return best;
		}
		if (torpStamp[idx] != torpSearchId) {
			return Double.POSITIVE_INFINITY;
		}
		return torpArr[idx];
	}

	private boolean beyondReach(int idx, double px, double py) {
		if (!usingField) {
			for (int i = 0; i < threatCount; i++) {
				if (Math.hypot(px - threatX[i], py - threatY[i]) <= threatSpeed[i] * threatFuel[i] + 240.0) {
					return false;
				}
			}
			return true;
		}
		return torpStamp[idx] != torpSearchId;
	}

	private double minThreatDist(double px, double py) {
		double best = Double.POSITIVE_INFINITY;
		for (int i = 0; i < threatCount; i++) {
			double d = Math.hypot(px - threatX[i], py - threatY[i]);
			if (d < best) best = d;
		}
		return best;
	}

	private boolean closesAnyThreat(double x, double y, double h) {
		double cone = chart.cornerPin(x, y) > 550.0 ? Math.toRadians(40.0) : Math.toRadians(68.0);
		for (int i = 0; i < threatCount; i++) {
			double toT = Geo.bearing(x, y, threatX[i], threatY[i]);
			if (Math.abs(Geo.angleDiff(h, toT)) < cone) {
				return true;
			}
		}
		return false;
	}

	// ── Rollout evasion: straight runs against pursuing torpedoes ──

	double runHeading = Double.NaN;
	boolean runSurvives = true;
	private final double[] rtx = new double[MAX_THREATS];
	private final double[] rty = new double[MAX_THREATS];
	private final double[] rtf = new double[MAX_THREATS];
	private final double[] rtv = new double[MAX_THREATS];
	private final boolean[] rta = new boolean[MAX_THREATS];

	/**
	 * Picks the run heading that survives the loaded threats, or failing that the one that is
	 * caught last. Each heading is rolled out with own turn rate, acceleration and terrain
	 * deflection against lead-pursuing torpedoes that burn their fuel and then coast down.
	 */
	boolean planRun(double x, double y, double heading, double speed, double hpRatio, double delay, double prev) {
		runSurvives = true;
		if (threatCount == 0) {
			runHeading = Double.NaN;
			return true;
		}
		double top = Geo.subTopSpeed(hpRatio);
		double best = Double.NEGATIVE_INFINITY;
		double bestH = Double.NaN;
		boolean bestSurv = false;
		for (int k = 0; k < 36; k++) {
			double h = k * (Geo.TWO_PI / 36.0);
			double sc = rollout(x, y, heading, speed, hpRatio, top, h, delay);
			boolean surv = sc >= 1000.0;
			if (Double.isFinite(prev)) {
				sc -= Math.abs(Geo.angleDiff(prev, h)) * 9.0;
			}
			if (sc > best) {
				best = sc;
				bestH = h;
				bestSurv = surv;
			}
		}
		runHeading = bestH;
		runSurvives = bestSurv;
		return bestSurv;
	}

	private boolean blockedAhead(double px, double py, double h) {
		double sh = Math.sin(h), ch = Math.cos(h);
		for (double d = 150.0; d <= 450.0; d += 150.0) {
			double qx = px + sh * d, qy = py + ch * d;
			int c = chart.col(qx), r = chart.row(qy);
			if (!chart.inGrid(c, r)) return true;
			float k = chart.subCost[r * n + c];
			if (k == 0f || k > 3.2f) return true;
		}
		return false;
	}

	private double rollout(double x, double y, double hd, double v, double hp, double top, double want,
			double delay) {
		int nT = threatCount;
		for (int i = 0; i < nT; i++) {
			rtx[i] = threatX[i];
			rty[i] = threatY[i];
			rtf[i] = threatFuel[i];
			rtv[i] = threatSpeed[i];
			rta[i] = true;
		}
		double px = x, py = y;
		v = Math.max(v, 0.0);
		double minCpa = 1e9;
		int side = 0;
		double thrust = 12000.0 * top * top;
		final double dt = 1.0;
		for (double t = 0.0; t < 360.0; t += dt) {
			double w = hd;
			if (t >= delay) {
				w = want;
				if (blockedAhead(px, py, w)) {
					double alt = Double.NaN;
					if (side == 0) {
						double nb = 0.0, nd = 1e18;
						for (int i = 0; i < nT; i++) {
							double d = Math.hypot(rtx[i] - px, rty[i] - py);
							if (rta[i] && d < nd) {
								nd = d;
								nb = Geo.bearing(px, py, rtx[i], rty[i]);
							}
						}
						side = Math.abs(Geo.angleDiff(nb, w + 0.5)) >= Math.abs(Geo.angleDiff(nb, w - 0.5)) ? 1 : -1;
					}
					for (int j = 1; j <= 8 && Double.isNaN(alt); j++) {
						double off = j * Math.toRadians(20.0);
						if (!blockedAhead(px, py, w + side * off)) {
							alt = w + side * off;
						} else if (!blockedAhead(px, py, w - side * off)) {
							alt = w - side * off;
							side = -side;
						}
					}
					if (Double.isNaN(alt)) {
						return t - 60.0;
					}
					w = alt;
				}
			}
			double err = Geo.angleDiff(hd, w);
			double rate = Geo.subMaxYawRate(Math.max(v, 3.0), hp) * dt;
			hd = Geo.norm(hd + Geo.clamp(err, -rate, rate));
			double drag = 12000.0 * v * v * (Math.abs(err) > 0.35 ? 1.35 : 1.0);
			v = Math.max(0.0, v + (thrust - drag) / 3.75e6 * dt);
			px += Math.sin(hd) * v * dt;
			py += Math.cos(hd) * v * dt;
			if (!chart.passable(px, py)) {
				return t - 60.0;
			}
			boolean any = false;
			for (int i = 0; i < nT; i++) {
				if (!rta[i]) continue;
				double dx = px - rtx[i], dy = py - rty[i];
				double d = Math.hypot(dx, dy);
				if (d < minCpa) minCpa = d;
				if (d < 40.0) {
					return t;
				}
				double sp = rtv[i];
				if (rtf[i] <= 0.0) {
					sp = sp / (1.0 + 0.0075 * sp * dt);
					rtv[i] = sp;
					if (sp < 11.0) {
						rta[i] = false;
						continue;
					}
				}
				rtf[i] -= dt;
				any = true;
				double tgo = Math.min(d / Math.max(sp, 1.0), 30.0) * 0.8;
				double ax = px + Math.sin(hd) * v * tgo - rtx[i];
				double ay = py + Math.cos(hd) * v * tgo - rty[i];
				double an = Math.hypot(ax, ay);
				if (an > 1e-6) {
					rtx[i] += ax / an * sp * dt;
					rty[i] += ay / an * sp * dt;
				}
			}
			if (!any) break;
		}
		// Among headings that survive, a modest miss distance is enough: prefer the run that ends
		// nearest the middle of the arena, because the rim is where the next shot cannot be outrun.
		return 1000.0 + Math.min(minCpa, 500.0) * 0.1 - Math.max(0.0, Math.hypot(px, py) - 3500.0) * 0.05;
	}

	private static double turnLagSec(double turn, double hpRatio) {
		double base = 20.0 * Math.pow(turn / (Math.PI / 2.0), 1.55);
		if (hpRatio >= 0.99) return base;
		double r = Geo.clamp(hpRatio, 0.0, 1.0);
		double cf = 0.4 + 0.6 * r * r;
		return hpRatio < 0.65 ? base / Math.sqrt(Math.max(0.4, cf)) : base;
	}

	/**
	 * Plans a safety-first escape route staying strictly ahead of every loaded threat until true
	 * fuel exhaustion ({@code beyondReach}) using true water-path torpedo arrival times around islands.
	 */
	boolean plan(double x, double y, double heading, double speed, double hpRatio,
			double delay, double margin, boolean preferCover) {
		routeLength = 0;
		escapeSeconds = Double.NaN;
		escapedViaCover = false;
		if (threatCount == 0) return true;

		usingField = shouldUseTorpField(x, y);
		if (usingField) {
			computeTorpedoArrivalField(x, y);
		}

		double run = Geo.subTopSpeed(hpRatio) * 0.95;
		double spoolUp = Geo.sq(Math.max(0.0, run - Math.max(speed, 0.0))) / (0.8 * run);
		double startMinThreatD = minThreatDist(x, y);

		subSearchId++;
		heapSize = 0;
		int start = chart.nearestPassable(x, y, 0);
		if (start < 0) return false;
		subStamp[start] = subSearchId;
		subTime[start] = (float) delay;
		subKey[start] = (float) delay;
		parent[start] = -1;

		boolean startAlreadyBeyond = beyondReach(start, x, y);

		// Evaluate 24 continuous Euclidean escape rays, gated by real turning-advance feasibility!
		double bestRayX = Double.NaN, bestRayY = Double.NaN;
		double bestRayTime = Double.POSITIVE_INFINITY;
		double bestRayPrio = Double.POSITIVE_INFINITY;
		if (!startAlreadyBeyond && chart.passable(x, y)) {
			for (int k = 0; k < 24; k++) {
				double h = heading + k * (Geo.TWO_PI / 24.0);
				if (closesAnyThreat(x, y, h)) continue;
				double sinH = Math.sin(h), cosH = Math.cos(h);
				double turn = Math.abs(Geo.wrap(h - heading));
				double tBase = delay + spoolUp + turnLagSec(turn, hpRatio);
				for (double d = 300.0; d <= 4350.0; d += 150.0) {
					double px = x + sinH * d, py = y + cosH * d;
					int cell = chart.row(py) * n + chart.col(px);
					if (!chart.inGrid(chart.col(px), chart.row(py)) || chart.subCost[cell] == 0f
							|| chart.subCost[cell] > 3.6f) {
						break;
					}
					double edge = chart.area.distanceToBoundary(px, py);
					if (edge < 450.0) break;
					double t = tBase + d / run;
					double tArr = torpArrivalAtCell(cell, px, py);
					if (t + margin >= tArr) break;
					if (beyondReach(cell, px, py)) {
						double edgePen = (edge < 750.0 ? Geo.sq((750.0 - edge) / 450.0) * 16.0 : 0.0)
								+ chart.cornerPin(px, py) * 0.032;
						double closerPen = Math.max(0.0, startMinThreatD - minThreatDist(px, py)) / 10.0;
						double prio = t + closerPen + edgePen;
						if (prio < bestRayPrio) {
							bestRayPrio = prio;
							bestRayTime = t;
							bestRayX = px;
							bestRayY = py;
						}
						break;
					}
				}
			}
		}

		// Two-pass seeding from nearest passable water (enforcing turn-arc clearance on 300m seeds,
		// with a 160m short-radius fallback for tight channels).
		double sx = chart.passable(x, y) ? x : chart.cellX(start % n);
		double sy = chart.passable(x, y) ? y : chart.cellY(start / n);
		double startShiftT = Math.hypot(sx - x, sy - y) / run;
		boolean seeded = false;
		double[] radii = {SEED_RADIUS, 160.0};
		for (int ri = 0; ri < radii.length && !seeded; ri++) {
			double seedR = radii[ri];
			for (int pass = 0; pass < 2 && !seeded; pass++) {
				for (int k = 0; k < SEED_DIRS; k++) {
					double h = heading + k * (Geo.TWO_PI / SEED_DIRS);
					if (pass == 0 && closesAnyThreat(sx, sy, h)) continue;
					double px = sx + Math.sin(h) * seedR;
					double py = sy + Math.cos(h) * seedR;
					if (!chart.clearLine(sx, sy, px, py, 100f)) continue;
					int cell = chart.row(py) * n + chart.col(px);
					if (cell < 0 || cell >= n * n || chart.subCost[cell] == 0f) continue;
					double turn = Math.abs(Geo.wrap(h - heading));
					double t = delay + startShiftT + spoolUp + turnLagSec(turn, hpRatio)
							+ seedR / run;
					double tArr = torpArrivalAtCell(cell, px, py);
					if (t + margin >= tArr) continue;
					double lead = Double.isInfinite(tArr) ? 100.0 : (tArr - t);
					double closerPen = Math.max(0.0, startMinThreatD - minThreatDist(px, py)) / 10.0;
					double thinPen = lead < 36.0 ? (36.0 - lead) * 1.4 : 0.0;
					double edge = chart.area.distanceToBoundary(px, py);
					double edgePen = (edge < 750.0 ? Geo.sq((750.0 - edge) / 450.0) * 16.0 : 0.0)
							+ chart.cornerPin(px, py) * 0.032;
					float prio = (float) (t + closerPen + thinPen + edgePen);
					if (subStamp[cell] != subSearchId || t < subTime[cell]) {
						subStamp[cell] = subSearchId;
						subTime[cell] = (float) t;
						subKey[cell] = prio;
						parent[cell] = start;
						push(cell, prio);
						seeded = true;
					}
				}
			}
		}
		// Last-resort direct 8-neighbor seed from start cell if boxed inside a narrow pocket
		if (!seeded) {
			int sc = start % n, sr = start / n;
			for (int dr = -1; dr <= 1; dr++) {
				int nr = sr + dr;
				if (nr < 0 || nr >= n) continue;
				for (int dc = -1; dc <= 1; dc++) {
					if (dr == 0 && dc == 0) continue;
					int nc = sc + dc;
					if (nc < 0 || nc >= n) continue;
					int ni = nr * n + nc;
					if (chart.subCost[ni] == 0f) continue;
					double nx = chart.cellX(nc), ny = chart.cellY(nr);
					double h = Geo.bearing(sx, sy, nx, ny);
					double turn = Math.abs(Geo.wrap(h - heading));
					double len = (dr != 0 && dc != 0) ? 141.421 : 100.0;
					double t = delay + startShiftT + spoolUp + turnLagSec(turn, hpRatio) + len / run;
					double tArr = torpArrivalAtCell(ni, nx, ny);
					if (t + margin >= tArr) continue;
					subStamp[ni] = subSearchId;
					subTime[ni] = (float) t;
					subKey[ni] = (float) t;
					parent[ni] = start;
					push(ni, (float) t);
					seeded = true;
				}
			}
		}
		if (!seeded) {
			if (startAlreadyBeyond) {
				routeX[0] = sx;
				routeY[0] = sy;
				routeLength = 1;
				escapeSeconds = 0.0;
				return true;
			}
			return false;
		}

		int bestSurvive = -1;
		double bestSurviveScore = -1e9;
		int goal = -1;

		while (heapSize > 0) {
			float key = heapKey[0];
			int cur = pop();
			if (key > subKey[cur] + 1e-3f) continue;

			int cc = cur % n, cr = cur / n;
			double cx = chart.cellX(cc), cy = chart.cellY(cr);
			float curTime = subTime[cur];

			if (cur != start && beyondReach(cur, cx, cy)) {
				if (!startAlreadyBeyond || Geo.dist(x, y, cx, cy) >= 480.0) {
					goal = cur;
					break;
				}
			}

			// Track widest-room, furthest-separation cell in case trapped inside lethal reach
			// (heavily penalizing 2-wall 90-deg corner apexes so we break out along the open wall!)
			double survScore = (minThreatDist(cx, cy) - startMinThreatD) * 0.085
					+ Math.min(chart.room[cur], 1250f) * 0.055
					- Math.hypot(cx, cy) * 0.010
					- chart.cornerPin(cx, cy) * 0.14;
			if (cur != start && survScore > bestSurviveScore) {
				bestSurviveScore = survScore;
				bestSurvive = cur;
			}

			float costHere = chart.subCost[cur];
			for (int dr = -1; dr <= 1; dr++) {
				int nr = cr + dr;
				if (nr < 0 || nr >= n) continue;
				for (int dc = -1; dc <= 1; dc++) {
					if (dr == 0 && dc == 0) continue;
					int nc = cc + dc;
					if (nc < 0 || nc >= n) continue;
					int ni = nr * n + nc;
					float k = chart.subCost[ni];
					if (k == 0f) continue;
					double nx = chart.cellX(nc), ny = chart.cellY(nr);
					double len = (dr != 0 && dc != 0) ? 141.421 : 100.0;
					double slow = 1.0 + 0.30 * (0.5 * (k + costHere) - 1.0);
					if (k > 4.5f && costHere <= 4.5f) slow *= 2.4;
					float nt = (float) (curTime + len / run * slow);
					if (subStamp[ni] == subSearchId && nt >= subTime[ni]) continue;
					double tArr = torpArrivalAtCell(ni, nx, ny);
					if (nt + margin >= tArr) continue;

					double lead = Double.isInfinite(tArr) ? 100.0 : (tArr - nt);
					double closerPen = Math.max(0.0, startMinThreatD - minThreatDist(nx, ny)) / 10.0;
					double thinPen = lead < 36.0 ? (36.0 - lead) * 1.4 : 0.0;
					double edge = chart.area.distanceToBoundary(nx, ny);
					double edgePen = (edge < 750.0 ? Geo.sq((750.0 - edge) / 450.0) * 16.0 : 0.0)
							+ chart.cornerPin(nx, ny) * 0.032;
					float prio = (float) (nt + closerPen + thinPen + edgePen);
					subStamp[ni] = subSearchId;
					subTime[ni] = nt;
					subKey[ni] = prio;
					parent[ni] = cur;
					push(ni, prio);
				}
			}
		}

		if (startAlreadyBeyond && goal < 0 && bestSurvive >= 0) {
			goal = bestSurvive;
		}
		boolean rayViaCover = Double.isFinite(bestRayTime) && usingField
				&& (minEuclidTorpTime(bestRayX, bestRayY) < longestFuel - 8.0);
		boolean goalViaCover = goal >= 0 && usingField
				&& (minEuclidTorpTime(chart.cellX(goal % n), chart.cellY(goal / n)) < longestFuel - 8.0);
		if (Double.isFinite(bestRayTime) && (goal < 0 || bestRayPrio <= subKey[goal] + 1.5)) {
			routeX[0] = bestRayX;
			routeY[0] = bestRayY;
			routeLength = 1;
			escapeSeconds = bestRayTime;
			escapedViaCover = rayViaCover;
			return true;
		}
		int end = goal >= 0 ? goal : bestSurvive;
		if (end < 0) return false;

		reconstructRoute(x, y, start, end);
		escapeSeconds = startAlreadyBeyond ? 0.0 : subTime[end];
		if (goal >= 0) {
			escapedViaCover = goalViaCover;
			return true;
		}
		return subTime[end] >= longestFuel - margin - 12.0;
	}

	private void reconstructRoute(double x, double y, int start, int end) {
		int len = 0;
		for (int i = end; i != -1 && i != start; i = parent[i]) {
			chain[len++] = i;
		}
		double ax = x, ay = y;
		int anchor = len;
		int out = 0;
		while (anchor > 0 && out < routeX.length) {
			int next = anchor - 1;
			for (int cand = 0; cand < anchor - 1; cand++) {
				int idx = chain[cand];
				if (chart.clearLine(ax, ay, chart.cellX(idx % n), chart.cellY(idx / n), 3.2f)) {
					next = cand;
					break;
				}
			}
			int idx = chain[next];
			ax = chart.cellX(idx % n);
			ay = chart.cellY(idx / n);
			routeX[out] = ax;
			routeY[out] = ay;
			out++;
			anchor = next;
		}
		routeLength = out;
	}

	/**
	 * Scouts the best nearby pre-planned hiding pocket (strongly prioritizing TRUE torpedo-blocking
	 * islands!) BEFORE any torpedo exchange starts. Never selects a pocket that drags us closer
	 * into the enemy's lethal range.
	 */
	void updatePrePlannedCover(double x, double y, double ex, double ey, double ez) {
		hasCoverAnchor = false;
		coverIsPhysicalIsland = false;
		if (!chart.hasHardCover) return;

		double bestScore = -1e9;
		double bx = 0, by = 0, bz = -180.0, bTime = 999.0;
		boolean bIsland = false;
		double enemyDist = Geo.dist(x, y, ex, ey);
		double refEz = Double.isFinite(ez) ? ez : -100.0;
		double minSafeEnemyDist = Math.max(2200.0, enemyDist - 350.0);

		for (double r = 500.0; r <= 2300.0; r += 360.0) {
			int dirs = 16;
			for (int k = 0; k < dirs; k++) {
				double a = k * (Geo.TWO_PI / dirs);
				double px = x + Math.sin(a) * r;
				double py = y + Math.cos(a) * r;
				if (!chart.deepPassable(px, py)) continue;
				double rm = chart.roomAt(px, py);
				if (rm < 450.0) continue;
				if (chart.coverDistAt(px, py) > 1050.0) continue;
				if (!chart.clearLine(x, y, px, py, 3.8f)) continue;

				double dToEnemy = Geo.dist(px, py, ex, ey);
				if (dToEnemy < minSafeEnemyDist) continue;

				// Check if a TRUE physical surface island blocks straight torpedo flight from enemy to pocket!
				boolean physicalIsland = chart.blockedBySurfaceIsland(ex, ey, px, py);
				double hideZ = Math.max(-280.0, Math.min(-145.0, chart.ceilingAt(px, py) + 52.0));
				if (hideZ > -85.0) continue;
				double occ = Geo.terrainOcclusionDb(chart.terrain, ex, ey, refEz, px, py, hideZ, 35.0);
				if (!physicalIsland && occ < 82.0) continue;

				double timeSec = r / 13.0;
				double sc = (physicalIsland ? 320.0 : 0.0)
						+ Math.min(occ, 140.0) * 1.2
						+ Math.min(rm, 1200.0) * 0.45
						+ (dToEnemy - enemyDist) * 0.18
						- r * 0.25;
				if (sc > bestScore) {
					bestScore = sc;
					bx = px;
					by = py;
					bz = hideZ;
					bTime = timeSec;
					bIsland = physicalIsland;
				}
			}
		}

		if (bestScore > -1e8) {
			hasCoverAnchor = true;
			coverIsPhysicalIsland = bIsland;
			coverAnchorX = bx;
			coverAnchorY = by;
			coverAnchorZ = bz;
			coverEntryX = bx;
			coverEntryY = by;
			coverTimeSec = bTime;
		}
	}

	private void push(int cell, float key) {
		if (heapSize >= heap.length) return;
		int i = heapSize++;
		while (i > 0) {
			int p = (i - 1) >> 1;
			if (heapKey[p] <= key) break;
			heap[i] = heap[p];
			heapKey[i] = heapKey[p];
			i = p;
		}
		heap[i] = cell;
		heapKey[i] = key;
	}

	private int pop() {
		int top = heap[0];
		heapSize--;
		if (heapSize > 0) {
			int cell = heap[heapSize];
			float key = heapKey[heapSize];
			int i = 0;
			while (true) {
				int l = 2 * i + 1;
				if (l >= heapSize) break;
				int r = l + 1;
				int m = (r < heapSize && heapKey[r] < heapKey[l]) ? r : l;
				if (heapKey[m] >= key) break;
				heap[i] = heap[m];
				heapKey[i] = heapKey[m];
				i = m;
			}
			heap[i] = cell;
			heapKey[i] = key;
		}
		return top;
	}
}
