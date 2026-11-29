package se.hirt.searobots.sub.greystone;

/**
 * Terrain-aware kinematic duel simulator: answers "if Greystone fires right now (including its
 * zero-fuel coast-turn out of the tube), can the enemy outrun it given its bow aspect, speed,
 * hull health, AND the surrounding islands / map boundaries?"
 */
final class EngagementSim {

	private static final double DT = 0.5;
	private final SeaChart chart;

	double hitTime;
	double closest;
	double endSeparation;
	boolean targetCornered;

	EngagementSim(SeaChart chart) {
		this.chart = chart;
	}

	/**
	 * Runs a 2D forward rollout of a single Greystone coast-turn torpedo against an enemy submarine.
	 *
	 * @param evade
	 *            if true, target turns away (steering around shoals/boundaries!) and runs flat out
	 *            after {@code reaction} seconds; if false, target holds course and speed
	 * @param fuel
	 *            effective powered fuel budget (seconds)
	 */
	boolean simulate(double sx, double sy, double sh, double sv, double tx, double ty, double th, double tv,
			double hpRatio, boolean evade, double reaction, double fuel) {
		double mx = sx, my = sy, mh = sh, mv = Math.max(sv, 5.0), mw = 0.0;
		double remFuel = fuel;

		double r = Geo.clamp(hpRatio, 0.05, 1.0);
		double dmg = r * r;
		double thrustFactor = 0.3 + 0.7 * dmg;
		double controlFactor = 0.4 + 0.6 * dmg;
		double throttle = Geo.clamp(Geo.sq(tv / 15.0) / thrustFactor, 0.0, 1.0);
		double tw = 0.0;

		double best = Double.MAX_VALUE;
		hitTime = -1.0;
		targetCornered = false;

		for (double t = 0.0; t < fuel + 35.0; t += DT) {
			double rx = tx - mx, ry = ty - my;
			double dist = Math.hypot(rx, ry);
			if (dist < best) best = dist;
			double closing = mv + tv;
			if (dist < 22.0 + closing * DT * 0.5) {
				hitTime = t;
				closest = dist;
				endSeparation = dist;
				return true;
			}
			if (remFuel <= 0.0 && mv < 15.5) {
				break;
			}

			// ── Greystone coast-turn torpedo dynamics (matches V2 runout + 360m coast-turn guard!) ──
			double tvx = tv * Math.sin(th), tvy = tv * Math.cos(th);
			double tGo = Geo.interceptTime2D(rx, ry, tvx, tvy, Math.max(mv, 19.0));
			double aim = Math.atan2(rx + tvx * tGo, ry + tvy * tGo);
			double inertia = 3200.0 * (1.0 + 0.4 * mv * mv);
			double wMaxM = 51.25 * mv * mv / inertia * Geo.TORP_CL_PEAK;
			double errM = (t < 4.5) ? 0.0 : Geo.angleDiff(mh, aim);
			double wDesM = Math.min(Geo.stopRate(Math.abs(errM), wMaxM * 0.85, Geo.TORP_YAW_TAU),
					Math.abs(errM) / 1.4) * Math.signum(errM);
			double wCmdM = Geo.clamp(mw + (Geo.TORP_YAW_TAU / 1.2) * (wDesM - mw), -wMaxM, wMaxM);
			mw += (wCmdM - mw) * (DT / Geo.TORP_YAW_TAU);
			mh += mw * DT;

			// Zero-fuel coast-turn matching GreystoneTorpedo's lateral-clear unlock!
			boolean latClear = t >= 7.5 && Math.hypot(mx - sx, my - sy) > 155.0
					&& Math.abs(Geo.angleDiff(sh, mh)) >= Math.toRadians(48.0);
			boolean farClear = t >= 11.0 && Math.hypot(mx - sx, my - sy) >= 340.0;
			boolean coastTurn = (latClear || farClear)
					&& Math.abs(errM) > Math.toRadians(46.0) && mv > 7.5 && dist > 180.0;
			double mThrust = 0.0;
			if (remFuel > 0.0 && !coastTurn) {
				mThrust = 1587.0;
				remFuel = Math.max(0.0, remFuel - DT);
			}
			mv = Math.max(3.0, mv + (mThrust - 3.0 * mv * mv) / 400.0 * DT);
			mx += mv * Math.sin(mh) * DT;
			my += mv * Math.cos(mh) * DT;

			// ── Target submarine dynamics (honest terrain & boundary aware!) ──
			if (evade && t >= reaction) {
				double away = Math.atan2(tx - mx, ty - my);
				double runDir = away;
				// Only count TRUE impassable shoals/islands/boundaries as cornering the target!
				if (chart.anyFreeRun(tx, ty, away, 650.0) < 550.0) {
					targetCornered = true;
					runDir = bestTargetEscapeHeading(tx, ty, away);
				}
				double k = 92250.0 * tv * tv * controlFactor / (5.625e7 * (1.0 + 0.05 * tv * tv));
				double wMax = k * Geo.SUB_CL_MAX;
				double err = Geo.angleDiff(th, runDir);
				double wCmd = Geo.clamp(tw + (Geo.SUB_TAU / 5.0) * (Helm.wantedRate(err, wMax) - tw), -wMax, wMax);
				tw += (wCmd - tw) * (DT / Geo.SUB_TAU);
				throttle = Math.min(1.0, throttle + 0.25 * DT);
			} else {
				tw -= tw * (DT / Geo.SUB_TAU);
			}
			th += tw * DT;
			tv += (2.7e6 * throttle * thrustFactor - 12000.0 * tv * tv) / 3.75e6 * DT;
			tx += tv * Math.sin(th) * DT;
			ty += tv * Math.cos(th) * DT;
		}
		closest = best;
		endSeparation = Math.hypot(tx - mx, ty - my);
		return false;
	}

	private double bestTargetEscapeHeading(double tx, double ty, double away) {
		double bestH = away;
		double bestScore = -1e9;
		for (int deg = -120; deg <= 120; deg += 20) {
			double h = Geo.norm(away + Math.toRadians(deg));
			double run = chart.anyFreeRun(tx, ty, h, 1200.0);
			double sc = run - Math.abs(deg) * 5.0;
			if (sc > bestScore) {
				bestScore = sc;
				bestH = h;
			}
		}
		return bestH;
	}
}
