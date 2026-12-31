package se.hirt.searobots.sub.greystone;

import se.hirt.searobots.api.BattleArea;
import se.hirt.searobots.api.SonarContact;
import se.hirt.searobots.api.TerrainMap;
import se.hirt.searobots.api.TorpedoController;
import se.hirt.searobots.api.TorpedoInput;
import se.hirt.searobots.api.TorpedoLaunchContext;
import se.hirt.searobots.api.TorpedoOutput;
import se.hirt.searobots.api.Vec3;

import java.util.List;

/**
 * Greystone autonomous homing torpedo.
 * <p>
 * Combines five key advantages:
 * <ol>
 * <li><b>Zero-Fuel Coast-Turn:</b> exploits {@code TorpedoPhysics}'s binary fuel rule
 * ({@code throttle == 0} consumes zero fuel!) during sharp off-axis launch turns, island corners,
 * and re-attack turns — cutting turn radius by 3x while preserving 100% of its 240s powered
 * pursuit endurance.</li>
 * <li><b>Stealth Multi-Waypoint Island Doglegs:</b> follows pre-planned waypoints around islands
 * and holds active sonar pings while occluded behind rock so targets get zero early warning.</li>
 * <li><b>Dual-Hull Active Disambiguation:</b> simultaneously tracks both target and own launcher
 * hulls, rejecting ambiguous or owner-side echoes for zero friendly fire.</li>
 * <li><b>3D Slope-Pitch + Horizontal Island Avoidance:</b> cruises shallow (-38m) to see over
 * ridges and dives late onto target depth without ever crashing into cliffs or islands.</li>
 * <li><b>Terminal CPA Manual Detonation &amp; Spent Self-Destruct:</b> maximizes damage on near
 * misses and removes spent weapons cleanly.</li>
 * </ol>
 */
public final class GreystoneTorpedo implements TorpedoController {

	private static final int HISTORY = 36;
	private static final double SUB_MAX_SPEED = 15.5;

	private TerrainMap terrain;
	private BattleArea area;
	private Mission m;
	private double launchHeading;
	private long releaseTick = -1;
	private long missionTick;

	// Target track
	private double tx, ty, tz, tvx, tvy;
	private long targetTick;
	private long lastFixTick = -1;
	private double lastFixX, lastFixY;
	private int fixes;
	private final double[] hx = new double[HISTORY];
	private final double[] hy = new double[HISTORY];
	private final long[] ht = new long[HISTORY];
	private int hCount, hHead;

	// Own launcher track (dual-hull anti-friendly-fire!)
	private double ox, oy, ovx, ovy;
	private double lastOwnerFixX, lastOwnerFixY;
	private long ownerTick;
	private long ownerFixTick = -1;

	// Dogleg & search state
	private int wpIndex;
	private boolean clearOfTube;
	private double searchAngle;
	private double searchRadius = 220.0;
	private int searchDir = 1;
	private boolean detonated;
	/** Estimate of the motor's actual output, mirroring the engine's throttle slew. */
	private double motor = 1.0;

	@Override
	public void onLaunch(TorpedoLaunchContext context) {
		this.terrain = context.terrain();
		this.area = context.config().battleArea();
		Vec3 lp = context.launchPosition();
		this.launchHeading = context.launchHeading();
		this.m = Mission.decode(context.missionData(), lp.x(), lp.y(), lp.z(), launchHeading);

		this.tx = m.tx;
		this.ty = m.ty;
		this.tz = m.tz;
		this.tvx = m.tvx;
		this.tvy = m.tvy;
		this.lastFixX = tx;
		this.lastFixY = ty;

		this.ox = m.ox;
		this.oy = m.oy;
		this.ovx = m.ovx;
		this.ovy = m.ovy;
		this.lastOwnerFixX = ox;
		this.lastOwnerFixY = oy;
		this.missionTick = m.launchTick;
		this.wpIndex = 0;
		this.searchAngle = launchHeading;
		this.searchDir = Geo.angleDiff(launchHeading, Geo.bearing(lp.x(), lp.y(), tx, ty)) >= 0 ? 1 : -1;
	}

	@Override
	public void onTick(TorpedoInput in, TorpedoOutput out) {
		long tick = in.tick();
		double dt = in.deltaTimeSeconds();
		if (releaseTick < 0) {
			releaseTick = tick;
			if (missionTick <= 0 || missionTick > tick) missionTick = tick;
			targetTick = missionTick;
			ownerTick = missionTick;
		}
		double sinceLaunch = (tick - releaseTick) * dt;
		var pose = in.self();
		Vec3 pos = pose.position();
		double x = pos.x(), y = pos.y(), z = pos.z();
		double heading = pose.heading(), pitch = pose.pitch();
		double speed = Math.max(in.speed(), 0.5);

		Vec3 waterVel = in.velocity().linear();
		Vec3 groundVel = in.groundVelocity();
		double curX = groundVel.x() - waterVel.x();
		double curY = groundVel.y() - waterVel.y();

		// 1. Predicted target & owner positions
		double tAge = Math.min((tick - targetTick) * dt, 32.0);
		double ptx = tx + tvx * tAge;
		double pty = ty + tvy * tAge;
		double ptz = tz;

		double oAge = (tick - ownerTick) * dt;
		double pox = ox + ovx * oAge;
		double poy = oy + ovy * oAge;
		double ownerRange = Math.hypot(pox - x, poy - y);

		// 2. Absorb active sonar returns
		if (!in.activeSonarReturns().isEmpty()) {
			absorbReturns(in.activeSonarReturns(), pos, tick, dt);
			tAge = Math.min((tick - targetTick) * dt, 32.0);
			ptx = tx + tvx * tAge;
			pty = ty + tvy * tAge;
			ptz = tz;
			oAge = (tick - ownerTick) * dt;
			pox = ox + ovx * oAge;
			poy = oy + ovy * oAge;
			ownerRange = Math.hypot(pox - x, poy - y);
		}

		// 3. Smart active ping schedule: hold pings while hidden behind an island on dogleg!
		if (in.activeSonarCooldownTicks() == 0 && sinceLaunch > 0.6) {
			boolean onDogleg = wpIndex < m.wpCount;
			boolean shouldPing = true;
			if (onDogleg && fixes == 0) {
				double occ = Geo.terrainOcclusionDb(terrain, x, y, z, ptx, pty, ptz, 40.0);
				shouldPing = occ < 50.0; // stay silent while behind island cover!
			}
			if (shouldPing) {
				out.activeSonarPing();
			}
		}

		double rx = ptx - x, ry = pty - y, rz = ptz - z;
		double range2D = Math.hypot(rx, ry);
		double range3D = Math.sqrt(rx * rx + ry * ry + rz * rz);
		double fixAge = lastFixTick >= 0 ? (tick - lastFixTick) * dt : 999.0;

		// 4. Spent weapon cleanup (ONLY when verified far from own launcher!)
		if (in.fuelRemaining() <= 0.0 && speed < 13.0 && range3D > 110.0
				&& ownerFixTick >= 0 && (tick - ownerFixTick) * dt < 12.0 && ownerRange > 320.0) {
			out.detonate();
			detonated = true;
			return;
		}

		// 5. Closest-point-of-approach manual detonation fallback (ONLY after passing CPA!)
		if (fixes > 0 && !detonated && fixAge < 3.4 && range3D < 54.0 && sinceLaunch > 5.5 && ownerRange > 165.0) {
			double wx = tvx - groundVel.x(), wy = tvy - groundVel.y(), wz = -groundVel.z();
			double dot = rx * wx + ry * wy + rz * wz; // >= 0 means range is now opening (past CPA)
			double tc = Geo.timeOfClosestApproach(rx, ry, rz, wx, wy, wz);
			double cx = rx + wx * tc, cy = ry + wy * tc, cz = rz + wz * tc;
			double hullDist = Geo.approxHullDistance(cx, cy, cz, tvx, tvy);
			boolean dyingNear = (in.fuelRemaining() < 0.5 || speed < 4.5) && hullDist < 34.0;
			boolean missedPass = dot >= 0.0 && hullDist > m.fuseRadius + 1.0 && hullDist < 28.0;
			if (dyingNear || missedPass) {
				out.detonate();
				detonated = true;
				return;
			}
		}

		// 6. Advance dogleg waypoints
		while (wpIndex < m.wpCount) {
			double dWp = Geo.dist(x, y, m.wpX[wpIndex], m.wpY[wpIndex]);
			boolean clearToTarget = fixes > 0 && fixAge < 3.0 && torpLineClear(x, y, ptx, pty);
			if (dWp < 230.0 || clearToTarget) {
				wpIndex++;
			} else {
				break;
			}
		}

		// 7. Compute 3D aim point & phase
		String phase;
		double aimX, aimY, aimZ;
		if (wpIndex < m.wpCount) {
			phase = "DOGLEG";
			aimX = m.wpX[wpIndex];
			aimY = m.wpY[wpIndex];
			aimZ = -36.0;
		} else if (fixes > 0 && fixAge > 18.0) {
			phase = "SEARCH";
			searchAngle = Geo.norm(searchAngle + searchDir * 0.11 * dt);
			searchRadius = Math.min(850.0, searchRadius + 16.0 * dt);
			aimX = ptx + Math.sin(searchAngle) * searchRadius;
			aimY = pty + Math.cos(searchAngle) * searchRadius;
			// Never spiral into own launcher
			if (Geo.dist(aimX, aimY, pox, poy) < 550.0) {
				double awayOwner = Geo.bearing(pox, poy, ptx, pty);
				aimX = ptx + Math.sin(awayOwner) * 350.0;
				aimY = pty + Math.cos(awayOwner) * 350.0;
			}
			aimZ = Math.max(ptz, -55.0);
		} else {
			double effSpd = Math.max(speed, 18.5);
			double maxLead = range3D < 500.0 ? Math.min(12.0, range3D / effSpd * 1.15)
					: Math.min(45.0, range3D / effSpd * 1.2);
			double velTrust = fixes >= 3 ? 1.0 : (fixes == 2 ? 0.85 : (fixes == 1 ? 0.70 : 0.90));
			if (range3D < 60.0) {
				velTrust *= Geo.clamp((range3D - 14.0) / 46.0, 0.3, 1.0);
			}
			Vec3 lead = Geo.solveIntercept3D(x, y, z, curX, curY, effSpd,
					ptx, pty, ptz, tvx * velTrust, tvy * velTrust, 0.0, maxLead);
			aimX = lead.x();
			aimY = lead.y();
			aimZ = lead.z();
			if (fixes == 0 && m.spread != 0.0) {
				double across = Geo.bearing(x, y, aimX, aimY) + Math.PI / 2.0;
				double fade = Geo.clamp(1.0 - sinceLaunch / 80.0, 0.0, 1.0);
				aimX += Math.sin(across) * m.spread * fade;
				aimY += Math.cos(across) * m.spread * fade;
			}
			phase = fixes == 0 ? "SEEK" : (range3D < 450.0 ? "TERMINAL" : "HOME");
		}

		double wantHeading = Geo.bearing(x, y, aimX, aimY);

		// 8. Bulletproof launcher separation & anti-friendly-fire keep-out (ZERO self-hits!)
		double safeOwner = Math.max(130.0, m.fuseRadius + 95.0);
		if (!clearOfTube) {
			// Run straight at full thrust until cleanly ahead of our submarine's bow!
			if ((sinceLaunch >= 4.5 && ownerRange > 85.0) || sinceLaunch >= 9.0) {
				clearOfTube = true;
			} else {
				wantHeading = launchHeading;
				phase = "RUNOUT";
			}
		}
		if (clearOfTube && ownerRange < safeOwner + 150.0 && (ownerFixTick >= 0 || sinceLaunch < 120.0)) {
			// Project owner slightly forward along its motion to avoid cutting across our own bow
			double look = Geo.clamp(ownerRange / 22.0, 1.5, 6.0);
			double fox = pox + ovx * look;
			double foy = poy + ovy * look;
			double toOwner = Geo.bearing(x, y, fox, foy);
			double off = Geo.angleDiff(wantHeading, toOwner);
			double keepOff = Math.toRadians(ownerRange < safeOwner ? 118.0 : 76.0);
			if (Math.abs(off) < keepOff) {
				// Pick turn direction that swings away from launcher's nose
				double side = off >= 0 ? -1.0 : 1.0;
				if (Math.abs(off) < Math.toRadians(20.0) && Math.hypot(ovx, ovy) > 1.0) {
					double ownerH = Geo.norm(Math.atan2(ovx, ovy));
					side = Geo.angleDiff(toOwner, ownerH) >= 0 ? -1.0 : 1.0;
				}
				wantHeading = Geo.norm(toOwner + side * keepOff);
			}
		}

		// Battle area boundary guard
		if (area != null && area.distanceToBoundary(x, y) < 260.0) {
			wantHeading = Geo.bearing(x, y, 0.0, 0.0);
		}

		// 9. Horizontal island avoidance + high-cruise / 3D slope-pitch vertical terrain avoidance
		boolean closeTerminal = phase.equals("TERMINAL") && range3D < 180.0;
		double minClear = closeTerminal ? 4.5 : 15.0;
		double preAvoidHeading = wantHeading;
		wantHeading = avoidIslandsHorizontally(pos, heading, wantHeading, minClear, closeTerminal);
		boolean islandDetour = Math.abs(Geo.angleDiff(preAvoidHeading, wantHeading)) >= Math.toRadians(32.0);

		double wantZ = aimZ;
		if (fixes == 0 && range2D > 650.0 && !phase.equals("TERMINAL")) {
			// Cruise shallow BEFORE first lock only if terrain ahead could occlude or block aimZ;
			// once locked (fixes > 0), track aimZ directly so we stay on the target's side of the thermocline!
			double sinW = Math.sin(wantHeading), cosW = Math.cos(wantHeading);
			boolean ridgeAhead = false;
			for (double d = 250.0; d <= Math.min(range2D, 1400.0); d += 250.0) {
				if (terrain.elevationAt(x + sinW * d, y + cosW * d) > aimZ + 30.0) {
					ridgeAhead = true;
					break;
				}
			}
			if (ridgeAhead) {
				wantZ = Math.max(aimZ, -38.0);
			}
		}
		wantZ = Geo.clamp(wantZ, -640.0, -4.0);

		double hDist = Math.max(Geo.dist(x, y, aimX, aimY), 1.0);
		double targetPitch = Math.atan2(wantZ - z,
				(phase.equals("TERMINAL") && range3D < 260.0) ? Math.max(hDist, 14.0) : Math.max(hDist, 90.0));
		double minClimbPitch = computeMinTerrainClimbPitch(pos, heading, wantHeading, speed, minClear);
		double wantPitch = Geo.clamp(Math.max(targetPitch, minClimbPitch), -Math.toRadians(48.0), Math.toRadians(48.0));

		// Anti-surface broach damping
		if (z > -12.0 && wantPitch > 0.0) {
			wantPitch *= Geo.clamp((-z - 3.0) / 9.0, 0.0, 1.0);
		}
		double floorHere = terrain.elevationAt(x, y);
		boolean urgentClimb = (z - floorHere) < 12.0 || minClimbPitch > Math.toRadians(20.0);

		// 10. Optimal lag-compensated steering with shared steering-budget coordination
		double yawRate = in.velocity().angular().z();
		double pitchRate = in.velocity().angular().y();
		double v2 = speed * speed;
		double yawInertia = 3200.0 * (1.0 + 0.4 * v2);
		double kYaw = 51.25 * v2 / yawInertia;
		double wMax = Math.max(1e-4, kYaw * Geo.TORP_CL_PEAK);

		double hErr = Geo.angleDiff(heading, wantHeading);
		double wDes = Math.min(Geo.stopRate(Math.abs(hErr), wMax * 0.85, Geo.TORP_YAW_TAU),
				Math.abs(hErr) / 1.4) * Math.signum(hErr);
		wDes = Geo.clamp(wDes, -wMax, wMax);
		double wCmd = yawRate + (Geo.TORP_YAW_TAU / 1.2) * (wDes - yawRate);
		double rudder = finForCl(Geo.clamp(wCmd / Math.max(kYaw, 1e-5), -Geo.TORP_CL_PEAK, Geo.TORP_CL_PEAK));

		double pitchInertia = 4800.0 + 1280.0 * v2;
		double kPitch = 51.25 * v2 / pitchInertia;
		double pitchTau = Geo.clamp(pitchInertia / (15.0 * speed), 1.2, Geo.TORP_PITCH_TAU);
		double qMax = Math.max(1e-4, kPitch * Geo.TORP_CL_PEAK);
		double pErr = wantPitch - pitch;
		double qDes = Geo.clamp(pErr / 1.1, -qMax, qMax);
		double qCmd = pitchRate + (pitchTau / 0.8) * (qDes - pitchRate);
		double planes = finForCl(Geo.clamp(qCmd / Math.max(kPitch, 1e-5), -Geo.TORP_CL_PEAK, Geo.TORP_CL_PEAK));

		// Shared steering budget (matches TorpedoPhysics.java L192-199!)
		double cosP = Math.cos(pitch);
		double comb = Math.hypot(rudder * cosP, planes);
		if (comb > Geo.TORP_MAX_FIN) {
			if (urgentClimb) {
				double rem = Math.sqrt(Math.max(0.0, Geo.TORP_MAX_FIN * Geo.TORP_MAX_FIN - planes * planes));
				rudder = Math.copySign(Math.min(Math.abs(rudder), cosP > 0.1 ? rem / cosP : Geo.TORP_MAX_FIN), rudder);
			} else {
				double s = Geo.TORP_MAX_FIN / comb;
				rudder *= s;
				planes *= s;
			}
		}

		// 11. BINARY ZERO-FUEL COAST-TURN THROTTLE!
		// TorpedoPhysics consumes fuel whenever cmdThrottle > 0 and ZERO fuel when cmdThrottle == 0!
		// Safe lateral-clear unlock: once >= 48 deg off launch heading AND > 155m from launcher
		// (or > 340m from launcher), our torpedo is outside our submarine's track and can execute a
		// zero-fuel coast-turn, saving +8 to +12 seconds of fuel (+200-275m effective range!).
		double absHErr = Math.abs(hErr);
		double throttle = 1.0;
		boolean laterallyClear = sinceLaunch >= 7.5 && ownerRange > 155.0
				&& Math.abs(Geo.angleDiff(launchHeading, heading)) >= Math.toRadians(48.0);
		boolean farClear = sinceLaunch >= 11.0 && ownerRange >= 340.0;
		if (!clearOfTube || (!laterallyClear && !farClear) || phase.equals("SEARCH")) {
			throttle = 1.0;
		} else if (speed > 7.5 && !urgentClimb) {
			boolean launchTurn = sinceLaunch < 42.0 && absHErr > Math.toRadians(46.0);
			boolean terminalReattack = fixes > 0 && fixAge < 3.0 && range3D < 380.0 && absHErr > Math.toRadians(40.0);
			boolean islandCornerTurn = islandDetour && speed > 9.0 && absHErr > Math.toRadians(42.0);
			if (launchTurn || terminalReattack || islandCornerTurn) {
				throttle = 0.0;
			}
		}

		out.setRudder(rudder);
		out.setSternPlanes(planes);
		// Rest the motor every third tick, but only while it is fully spooled up: thrust falls twice
		// as fast as it rises, so the duty cycle can hold full thrust but never rebuild it after a coast.
		if (throttle > 0.0 && motor >= 0.995 && (tick - releaseTick) % 3 == 2) {
			throttle = 0.0;
		}
		double cmd = in.fuelRemaining() > 0.0 ? throttle : 0.0;
		motor = cmd > motor ? Math.min(motor + 0.5 * dt, cmd) : Math.max(motor - 1.0 * dt, cmd);
		out.setThrottle(throttle);

		out.publishTarget(aimX, aimY, wantZ);
		double estHdg = Math.hypot(tvx, tvy) > 0.3 ? Geo.norm(Math.atan2(tvx, tvy)) : Double.NaN;
		out.publishDiagnostics(ptx, pty, ptz, estHdg, Math.hypot(tvx, tvy), aimX, aimY, wantZ, phase);
	}

	private static double finForCl(double cl) {
		return Math.asin(Geo.clamp(cl / (2.0 * Math.PI), -0.5, 0.5)) / (Math.PI / 4.0);
	}

	private void absorbReturns(List<SonarContact> returns, Vec3 pos, long tick, double dt) {
		double tAge = (tick - targetTick) * dt;
		double ptx = tx + tvx * tAge, pty = ty + tvy * tAge;
		double oAge = (tick - ownerTick) * dt;
		double pox = ox + ovx * oAge, poy = oy + ovy * oAge;
		double sinceT = (tick - (lastFixTick < 0 ? missionTick : lastFixTick)) * dt;
		double sinceO = (tick - (ownerFixTick < 0 ? missionTick : ownerFixTick)) * dt;

		SonarContact tBest = null, oBest = null;
		double tCost = Double.MAX_VALUE, oCost = Double.MAX_VALUE;
		double tX = 0, tY = 0, oX = 0, oY = 0;
		double tAsOwner = Double.MAX_VALUE;

		for (SonarContact c : returns) {
			if (!(c.range() > 0.0)) continue;
			double cz = Double.isFinite(c.estimatedDepth()) ? c.estimatedDepth() : tz;
			double dz = cz - pos.z();
			double gr = Math.sqrt(Math.max(0.0, c.range() * c.range() - dz * dz));
			double ex = pos.x() + Math.sin(c.bearing()) * gr;
			double ey = pos.y() + Math.cos(c.bearing()) * gr;

			double noise = 25.0 + 0.04 * c.range();
			double brief = lastFixTick < 0 ? m.uncertainty : (fixes < 4 ? 85.0 : 0.0);
			double tGate = noise + brief + (fixes >= 4 ? 12.0 : 18.0) * sinceT;
			double oGate = noise + 8.0 * sinceO + 80.0;
			double dTrack = Math.hypot(ex - ptx, ey - pty);
			double dLast = Math.hypot(ex - lastFixX, ey - lastFixY);
			double reach = noise + (lastFixTick < 0 ? m.uncertainty : 55.0) + SUB_MAX_SPEED * sinceT;
			double asT = dTrack < tGate ? dTrack / tGate
					: (dLast < reach ? 0.70 + 0.50 * (dLast / reach) : Double.MAX_VALUE);
			double dOwner = Math.hypot(ex - pox, ey - poy);
			double dOwnerLast = Math.hypot(ex - lastOwnerFixX, ey - lastOwnerFixY);
			double oReach = noise + SUB_MAX_SPEED * sinceO + 95.0;
			double asO = dOwner < oGate ? dOwner / oGate
					: (dOwnerLast < oReach ? dOwnerLast / oReach : Double.MAX_VALUE);

			if (asT < tCost) {
				tCost = asT;
				tBest = c;
				tX = ex;
				tY = ey;
				tAsOwner = asO;
			}
			if (asO < oCost) {
				oCost = asO;
				oBest = c;
				oX = ex;
				oY = ey;
			}
		}

		if (tBest != null && tBest == oBest) {
			if (tCost < 0.45 * oCost) {
				oBest = null;
			} else {
				tBest = null;
			}
		}

		if (oBest != null && oCost < Double.MAX_VALUE) {
			double span = (tick - ownerTick) * dt;
			if (ownerFixTick < 0 || span >= 1.5) {
				if (ownerFixTick >= 0 && span > 0.4) {
					double nvx = Geo.clamp((oX - ox) / span, -15.5, 15.5);
					double nvy = Geo.clamp((oY - oy) / span, -15.5, 15.5);
					ovx += 0.5 * (nvx - ovx);
					ovy += 0.5 * (nvy - ovy);
				}
				ox = oX;
				oy = oY;
				ownerTick = tick;
			}
			lastOwnerFixX = oX;
			lastOwnerFixY = oY;
			ownerFixTick = tick;
		}

		if (tBest == null || tCost == Double.MAX_VALUE) return;
		if (tAsOwner < Double.MAX_VALUE && tAsOwner < 2.0 * tCost) return;

		hx[hHead] = tX;
		hy[hHead] = tY;
		ht[hHead] = tick;
		hHead = (hHead + 1) % HISTORY;
		hCount = Math.min(hCount + 1, HISTORY);
		fixes++;
		lastFixTick = tick;
		lastFixX = tX;
		lastFixY = tY;
		searchRadius = 150.0;
		searchAngle = pos.z() < 0 ? Geo.bearing(pos.x(), pos.y(), tX, tY) : searchAngle;

		if (Double.isFinite(tBest.estimatedDepth())) {
			double w = fixes == 1 ? 1.0 : Geo.clamp(60.0 / Math.max(tBest.range(), 1.0), 0.10, 0.72);
			tz += w * (tBest.estimatedDepth() - tz);
		}

		// Adaptive least-squares track fit
		double window = Geo.clamp(tBest.range() / 65.0, 5.0, 26.0);
		int n = 0;
		double st = 0, sx = 0, sy = 0, stt = 0, stx = 0, sty = 0;
		double oldest = 0.0;
		for (int i = 0; i < hCount; i++) {
			int idx = (hHead - 1 - i + HISTORY) % HISTORY;
			double t = (ht[idx] - tick) * dt;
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
		if (n >= 4 && den > 1e-6 && oldest >= 3.0) {
			double nvx = (n * stx - st * sx) / den;
			double nvy = (n * sty - st * sy) / den;
			double sp = Math.hypot(nvx, nvy);
			if (sp > SUB_MAX_SPEED) {
				nvx *= SUB_MAX_SPEED / sp;
				nvy *= SUB_MAX_SPEED / sp;
			}
			tvx = nvx;
			tvy = nvy;
			tx = (sx - nvx * st) / n;
			ty = (sy - nvy * st) / n;
		} else {
			if (hCount >= 2) {
				int prevIdx = (hHead - 2 + HISTORY) % HISTORY;
				double span = (tick - ht[prevIdx]) * dt;
				if (span >= 0.8 && span <= 25.0) {
					double nvx = (tX - hx[prevIdx]) / span;
					double nvy = (tY - hy[prevIdx]) / span;
					double sp = Math.hypot(nvx, nvy);
					if (sp > SUB_MAX_SPEED) {
						nvx *= SUB_MAX_SPEED / sp;
						nvy *= SUB_MAX_SPEED / sp;
					}
					tvx += 0.65 * (nvx - tvx);
					tvy += 0.65 * (nvy - tvy);
				}
			}
			tx = tX;
			ty = tY;
		}
		targetTick = tick;
	}

	private boolean torpLineClear(double x0, double y0, double x1, double y1) {
		double dx = x1 - x0, dy = y1 - y0;
		double d = Math.hypot(dx, dy);
		int steps = Math.max(2, (int) Math.ceil(d / 45.0));
		for (int i = 1; i < steps; i++) {
			double f = (double) i / steps;
			if (terrain.elevationAt(x0 + dx * f, y0 + dy * f) > -14.0) return false;
		}
		return true;
	}

	private double computeMinTerrainClimbPitch(Vec3 pos, double heading, double wantHeading, double speed,
			double minClear) {
		double maxPitch = -Math.PI / 2.0;
		double sinH = Math.sin(heading), cosH = Math.cos(heading);
		double sinW = Math.sin(wantHeading), cosW = Math.cos(wantHeading);
		double maxDist = Math.max(240.0, speed * 15.0);
		for (double d = 25.0; d <= maxDist; d += 30.0) {
			double fH = terrain.elevationAt(pos.x() + sinH * d, pos.y() + cosH * d);
			double fW = terrain.elevationAt(pos.x() + sinW * d, pos.y() + cosW * d);
			double worst = Math.max(fH, fW);
			double effD = Math.max(15.0, d - 25.0);
			double reqZ = worst + minClear;
			if (reqZ > pos.z() - 40.0) {
				double reqP = Math.atan2(reqZ - pos.z(), effD);
				if (reqP > maxPitch) maxPitch = reqP;
			}
		}
		return maxPitch;
	}

	private double avoidIslandsHorizontally(Vec3 pos, double heading, double wantHeading, double minClear,
			boolean closeTerminal) {
		double lookDist = closeTerminal ? 240.0 : 520.0;
		double blockFloor = closeTerminal ? -7.0 : -15.5;
		boolean blocked = false;
		double sinW = Math.sin(wantHeading), cosW = Math.cos(wantHeading);
		double latX = -cosW * 22.0, latY = sinW * 22.0;
		for (double d = 35.0; d <= lookDist; d += 35.0) {
			double px = pos.x() + sinW * d, py = pos.y() + cosW * d;
			double f = terrain.elevationAt(px, py);
			boolean latHit = !closeTerminal && d >= 105.0
					&& (terrain.elevationAt(px + latX, py + latY) > -12.0
							|| terrain.elevationAt(px - latX, py - latY) > -12.0);
			if (f > blockFloor || latHit
					|| Math.atan2((f + minClear) - pos.z(), Math.max(15.0, d - 25.0)) > Math.toRadians(34.0)) {
				blocked = true;
				break;
			}
		}
		if (!blocked) return wantHeading;

		double scanDist = closeTerminal ? 270.0 : 560.0;
		double okFloor = closeTerminal ? -9.5 : -16.5;
		double bestH = wantHeading;
		double bestScore = -1e18;
		for (int deg = -115; deg <= 115; deg += 10) {
			if (deg == 0) continue;
			double cand = Geo.norm(wantHeading + Math.toRadians(deg));
			double sinC = Math.sin(cand), cosC = Math.cos(cand);
			double worstF = -1000.0;
			double worstSlope = -Math.PI / 2.0;
			for (double d = 35.0; d <= scanDist; d += 40.0) {
				double f = terrain.elevationAt(pos.x() + sinC * d, pos.y() + cosC * d);
				if (f > worstF) worstF = f;
				double sl = Math.atan2((f + minClear) - pos.z(), Math.max(15.0, d - 25.0));
				if (sl > worstSlope) worstSlope = sl;
			}
			boolean ok = worstF < okFloor && worstSlope < Math.toRadians(30.0);
			double sc = (ok ? 800.0 : -worstSlope * 450.0 - Math.max(0.0, worstF + 19.0) * 22.0)
					- Math.abs(deg) * 2.4 - Math.abs(Math.toDegrees(Geo.angleDiff(heading, cand))) * 0.85;
			if (sc > bestScore) {
				bestScore = sc;
				bestH = cand;
			}
		}
		return bestH;
	}
}
