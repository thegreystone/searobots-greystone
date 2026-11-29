package se.hirt.searobots.sub.greystone;

import se.hirt.searobots.api.BattleArea;
import se.hirt.searobots.api.SubmarineInput;
import se.hirt.searobots.api.SubmarineOutput;
import se.hirt.searobots.api.TerrainMap;
import se.hirt.searobots.api.Vec3;

/**
 * Precision lag-compensated submarine autopilot with 64-second curved terrain rollout, boundary
 * shield, quiet sprint-and-drift gliding, and deliberate loud acoustic baiting.
 */
final class Helm {

	enum PropMode {
		SILENT_GLIDE, CRUISE, FLANK, LOUD_BAIT
	}

	static final double CLEARANCE = 44.0;
	static final double SHALLOWEST = -24.0;
	static final double DEEPEST = -384.0;
	private static final double IMPASSABLE_FLOOR = SHALLOWEST - 20.0;

	private final TerrainMap terrain;
	private final BattleArea area;
	private final SeaChart chart;
	private final double startingHp;

	private boolean drifting;
	private double ballastCmd = 0.5;
	private double trackedActualThrottle;
	private boolean lastClutch = true;
	private long quietSinceTick = Long.MAX_VALUE / 2;

	// Path rollout cache
	private double cachedCeiling = SHALLOWEST;
	private double cachedHazardTime = Double.MAX_VALUE;
	private long predictedTick = -100;
	private double predictedFor = Double.NaN;
	private int forcedTurn;
	private long forcedTurnUntil = -1;
	private double predCeiling;
	private double predHazardTime;

	// Grounding back-off
	private boolean backingOff;
	private long backOffSince;
	private double backOffHeading = Double.NaN;

	boolean terrainAlarm;
	double floorCeilingZ;

	Helm(TerrainMap terrain, BattleArea area, SeaChart chart, double startingHp) {
		this.terrain = terrain;
		this.area = area;
		this.chart = chart;
		this.startingHp = startingHp;
	}

	static double wantedRate(double err, double wMax) {
		double a = Math.abs(err);
		double w = Math.min(Geo.stopRate(a, wMax * 0.80, Geo.SUB_TAU), a / 5.5);
		return Math.min(w, wMax * 0.97) * Math.signum(err);
	}

	private static double turnError(double heading, double wanted, int forced) {
		double err = Geo.angleDiff(heading, wanted);
		if (forced > 0 && err < -0.35) err += Geo.TWO_PI;
		else if (forced < 0 && err > 0.35) err -= Geo.TWO_PI;
		return err;
	}

	private static boolean turnsThroughThreat(double curH, double wantH, int forced, double threatBrg) {
		if (!Double.isFinite(threatBrg)) return false;
		double err = turnError(curH, wantH, forced);
		if (Math.abs(err) < Math.toRadians(30.0)) return false;
		if (err > 0.0) {
			double cw = Geo.norm(threatBrg - curH);
			return cw > Math.toRadians(20.0) && cw < err + Math.toRadians(20.0);
		}
		double ccw = Geo.norm(curH - threatBrg);
		return ccw > Math.toRadians(20.0) && ccw < (-err) + Math.toRadians(20.0);
	}

	double trackedActualThrottle() {
		return trackedActualThrottle;
	}

	boolean lastClutch() {
		return lastClutch;
	}

	double ownNoiseLevelDb(SubmarineInput in) {
		var self = in.self();
		double hpr = Geo.clamp(self.hp() / startingHp, 0.0, 1.0);
		double sl = Geo.ownSourceLevelDb(self.surgeSpeed(), self.pose().position().z(),
				lastClutch, trackedActualThrottle, hpr);
		return Math.max(55.0, sl - 35.0);
	}

	void drive(SubmarineInput in, SubmarineOutput out, double heading, double depth, double speed,
			PropMode propMode, boolean urgent, double threatBearing) {
		var state = in.self();
		var pose = state.pose();
		Vec3 pos = pose.position();
		double v = state.surgeSpeed();
		double absV = Math.abs(v);
		double dt = in.deltaTimeSeconds();
		long tick = in.tick();
		double hpr = Geo.clamp(state.hp() / startingHp, 0.0, 1.0);
		double dmg = hpr * hpr;
		double thrustFactor = 0.3 + 0.7 * dmg;
		double controlFactor = 0.4 + 0.6 * dmg;
		double yawRate = state.velocity().angular().z();
		double pitchRate = state.velocity().angular().y();
		double pitch = pose.pitch();
		double vz = state.velocity().linear().z();

		Vec3 ground = in.groundVelocity();
		double driftX = ground.x() - state.velocity().linear().x();
		double driftY = ground.y() - state.velocity().linear().y();

		// 1. Pre-check battle area boundary so path rollout predicts the inward-clamped turn
		double edge = area.distanceToBoundary(pos.x(), pos.y());
		double turnScale = 1.0 / controlFactor;
		heading = applyBoundaryGuard(pos, heading, edge, turnScale, pose.heading(), threatBearing);
		if (edge < 340.0 * Math.sqrt(turnScale)) {
			speed = Math.max(speed, 6.5);
		}

		// 2. Curved 64-second forward rollout (forcedTurn ONLY for >=135 deg reversals in open water,
		// NEVER turning a normal course change into a 335 deg full-circle spin!)
		if (forcedTurn != 0 && (tick > forcedTurnUntil || edge < 750.0
				|| Math.abs(Geo.angleDiff(pose.heading(), heading)) < Math.toRadians(95.0))) {
			forcedTurn = 0;
		}
		if (tick - predictedTick >= 4 || Double.isNaN(predictedFor)
				|| Math.abs(Geo.angleDiff(predictedFor, heading)) > 0.1) {
			predictPath(pos, pose.heading(), yawRate, v, heading, speed, controlFactor, forcedTurn, driftX, driftY);
			boolean reversal = Math.abs(Geo.angleDiff(pose.heading(), heading)) >= Math.toRadians(135.0);
			if (predHazardTime < 46.0 && v > 1.0 && reversal && edge >= 750.0) {
				double ceilA = predCeiling, hazA = predHazardTime;
				int natural = forcedTurn != 0 ? forcedTurn : (Geo.angleDiff(pose.heading(), heading) >= 0 ? 1 : -1);
				boolean crossesThreat = turnsThroughThreat(pose.heading(), heading, -natural, threatBearing);
				predictPath(pos, pose.heading(), yawRate, v, heading, speed, controlFactor, -natural, driftX, driftY);
				if (predHazardTime > hazA + 10.0 && (!crossesThreat || hazA < 18.0)) {
					forcedTurn = -natural;
					forcedTurnUntil = tick + 50 * 45;
				} else {
					predCeiling = ceilA;
					predHazardTime = hazA;
				}
			}
			cachedCeiling = predCeiling;
			cachedHazardTime = predHazardTime;
			predictedTick = tick;
			predictedFor = heading;
		}
		double ceilingNow = cachedCeiling;
		floorCeilingZ = ceilingNow;

		// 3. Hazard slowing & grounding recovery
		double commit = Math.max(12.0, absV * 2.3 + 7.0);
		if (urgent) {
			backingOff = false;
			if (imminentHullImpact(pos, pose.heading(), 85.0)) {
				heading = openWaterHeading(pos, pose.heading(), threatBearing);
				speed = Math.min(speed, 3.5);
			} else if (cachedHazardTime < commit) {
				heading = openWaterHeading(pos, pose.heading(), threatBearing);
				speed = Math.min(speed, 7.8);
			} else if (cachedHazardTime < commit + 14.0) {
				speed = Math.min(speed, 10.5);
			}
		} else if (cachedHazardTime < 50.0 && !backingOff) {
			speed = Math.min(speed, cachedHazardTime < commit + 12.0 ? 2.5 : 4.5);
		}
		if (!urgent && cachedHazardTime < commit && v > -0.3 && !backingOff) {
			backingOff = true;
			backOffSince = tick;
			backOffHeading = openWaterHeading(pos, pose.heading(), threatBearing);
		}

		double reverseTarget = Double.NaN;
		if (backingOff) {
			if ((tick - backOffSince) % 250 == 249) {
				backOffHeading = openWaterHeading(pos, pose.heading(), threatBearing);
			}
			boolean facingOut = Math.abs(Geo.angleDiff(pose.heading(), backOffHeading)) < Math.toRadians(30.0);
			boolean aheadClear = hazardFree(pos, pose.heading(), 280.0);
			if ((facingOut && aheadClear) || tick - backOffSince > 50 * 100) {
				backingOff = false;
				predictedFor = Double.NaN;
			} else {
				if (aheadClear) {
					reverseTarget = 3.0;
				} else {
					double ahead = clearDistance(pos, pose.heading(), 300.0);
					double astern = clearDistance(pos, pose.heading() + Math.PI, 300.0);
					// Never command 0.0 speed while backingOff — zero speed kills rudder authority!
					reverseTarget = (ahead >= 80.0 || ahead >= astern) ? 2.8 : -2.6;
				}
				heading = backOffHeading;
			}
		}
		terrainAlarm = backingOff;

		// FINAL UNBREAKABLE BOUNDARY GUARD: scales turn/stop margins with hull damage (turnScale)
		// so even a crippled sub never crosses the boundary, while never reversing when already
		// parallel/inward (eliminating near-zero-speed rudder stalls along the rim)!
		double guardBand = 580.0 * turnScale;
		if (edge < guardBand) {
			heading = applyBoundaryGuard(pos, heading, edge, turnScale, pose.heading(), threatBearing);
			double stopScale = Math.sqrt(turnScale);
			if (edge < 360.0 * stopScale) {
				double gx = area.distanceToBoundary(pos.x() + 10, pos.y()) - area.distanceToBoundary(pos.x() - 10, pos.y());
				double gy = area.distanceToBoundary(pos.x(), pos.y() + 10) - area.distanceToBoundary(pos.x(), pos.y() - 10);
				if (Math.hypot(gx, gy) > 1e-6) {
					double inward = Math.atan2(gx, gy);
					double offIn = Math.abs(Geo.angleDiff(pose.heading(), inward));
					if (offIn <= Math.toRadians(94.0)) {
						// Already parallel or pointing inward: keep brisk forward steerageway and NEVER back out!
						speed = Math.max(speed, 7.2);
						if (!Double.isNaN(reverseTarget) && reverseTarget < 0) {
							reverseTarget = 3.5;
						}
					} else if (edge < 175.0 * stopScale
							&& (v > -0.4 || edge < 120.0 * stopScale)
							&& (offIn > Math.toRadians(108.0) || edge < 115.0 * stopScale)) {
						// Arrest outward momentum close to boundary, then immediately resume brisk forward inward turn!
						reverseTarget = -3.5;
						heading = inward;
					} else {
						// Turning inward in outer buffer: moderate speed tightens turn radius while keeping strong yaw rate
						speed = Geo.clamp(speed, 6.8, 9.2);
						if (!Double.isNaN(reverseTarget) && reverseTarget < 0 && edge >= 145.0 * stopScale) {
							reverseTarget = 3.5;
						} else if (!Double.isNaN(reverseTarget) && reverseTarget > 0 && edge < 210.0 * stopScale) {
							reverseTarget = -2.8;
						}
					}
				}
			}
		}

		// 4. Propulsion & clutch control
		boolean quiet = (propMode == PropMode.SILENT_GLIDE);
		double throttle;
		boolean clutch = true;
		double steady = Geo.sq(speed / Geo.SUB_MAX_SPEED) / thrustFactor;

		if (!Double.isNaN(reverseTarget)) {
			drifting = false;
			if (reverseTarget < 0) throttle = v > reverseTarget ? -1.0 : -0.5;
			else if (reverseTarget > 0) throttle = v < reverseTarget ? 0.35 : 0.0;
			else throttle = v > 0.3 ? -1.0 : (v < -0.3 ? 0.4 : 0.0);
		} else if (propMode == PropMode.FLANK || propMode == PropMode.LOUD_BAIT) {
			drifting = false;
			throttle = Geo.clamp(steady + 0.5 * (speed - v), 0.0, 1.0);
			if (propMode == PropMode.LOUD_BAIT && speed >= 13.5) {
				throttle = 1.0;
			}
		} else if (quiet && speed <= 6.8) {
			double hi = Math.min(Math.max(speed, 3.0), Math.max(3.5, Geo.cavitationSpeed(pos.z()) - 0.6));
			double lo = Math.max(2.4, hi * 0.55);
			if (drifting) {
				if (v < lo) drifting = false;
			} else if (v >= hi) {
				drifting = true;
			}
			if (drifting) {
				throttle = 0.0;
				clutch = false;
			} else {
				throttle = Geo.clamp(Geo.sq((hi + 1.8) / Geo.SUB_MAX_SPEED) / thrustFactor, 0.18, 0.45);
			}
		} else {
			drifting = false;
			throttle = Geo.clamp(steady + 0.4 * (speed - v), 0.0, 1.0);
			if (v > speed + 2.5 && cachedHazardTime < 50.0) {
				throttle = urgent ? 0.0 : -0.6;
			}
		}

		// 5. Heading control (exact hydrodynamic inversion)
		double kYaw = 92250.0 * v * absV * controlFactor / (5.625e7 * (1.0 + 0.05 * v * v));
		double wMax = Math.abs(kYaw) * Geo.SUB_CL_MAX;
		double err = turnError(pose.heading(), heading, backingOff ? 0 : forcedTurn);
		double wDes = wantedRate(err, wMax);
		double wCmd = yawRate + (Geo.SUB_TAU / 5.0) * (wDes - yawRate);
		double cl;
		if (Math.abs(kYaw) < 1e-5) {
			cl = Math.signum(err) * Geo.SUB_CL_MAX * (v >= 0 ? 1.0 : -1.0);
		} else {
			cl = Geo.clamp(wCmd / kYaw, -Geo.SUB_CL_MAX, Geo.SUB_CL_MAX);
		}
		double rudder = cl / Geo.SUB_CL_PER_UNIT;

		// 6. Depth control (coupled planes + ballast)
		double zCmd = Geo.clamp(Math.max(depth, ceilingNow), DEEPEST, SHALLOWEST);
		double ip = 8.4375e7 * (1.0 + 0.05 * v * v);
		double aP = 76875.0 * v * absV * controlFactor / ip;
		double bP = (2.4525e7 + 576562.0 * v * v) / ip;
		double pitchSinMax = Math.min(0.9, Math.abs(aP) * Geo.SUB_CL_MAX / bP);
		double pitchLim = Math.min(Math.toRadians(22.0), Math.asin(pitchSinMax) * 0.85);
		boolean pressed = ceilingNow > pos.z() - 3.0;
		boolean emergency = ceilingNow > pos.z() + 2.0 && zCmd > pos.z() + 2.0;

		double ez = zCmd - (pos.z() + vz * 5.0);
		double absEz = Math.abs(ez);
		double diveLim = Math.min(Math.toRadians(10.0), pitchLim);
		double climbLim = Math.min(pressed ? Math.toRadians(20.0) : Math.toRadians(14.0), pitchLim);
		double vzMax = 1.25 + absV * Math.sin(ez > 0 ? climbLim : diveLim);
		double vzDes = Math.signum(ez) * Math.min(vzMax, Math.min(absEz * 0.10, Math.sqrt(0.08 * absEz)));
		if (emergency) {
			vzDes = Math.min(vzMax, Math.max(0.3, 0.12 * (-12.0 - pos.z())));
		}
		double thetaDes = 0.0;
		if (v > 2.5) {
			thetaDes = Math.asin(Geo.clamp(vzDes * (emergency ? 1.0 : 0.8) / v,
					-Math.sin(diveLim), Math.sin(climbLim)));
		}
		double planes = 0.0;
		if (Math.abs(aP) > 1e-5) {
			double wn = 0.22;
			double acc = wn * wn * (thetaDes - pitch) - 2.0 * wn * pitchRate;
			double qCmd = pitchRate + Geo.SUB_TAU * acc;
			double clP = Geo.clamp((qCmd + bP * Math.sin(pitch)) / aP, -Geo.SUB_CL_MAX, Geo.SUB_CL_MAX);
			planes = clP / Geo.SUB_CL_PER_UNIT;
		}
		double heave = vz - v * Math.sin(pitch);
		double heaveDes = Geo.clamp(vzDes - v * Math.sin(pitch), -1.3, 1.3);
		if (emergency && pos.z() < -45.0) {
			heaveDes = 1.3;
		}
		double force = 399750.0 * heaveDes * Math.abs(heaveDes) + 5.625e6 * 0.6 * (heaveDes - heave);
		double ballastWanted = Geo.clamp(0.5 + force / (2.0 * 735750.0), 0.0, 1.0);
		if (quiet && !pressed) {
			double maxStep = 0.015 * dt;
			ballastCmd += Geo.clamp(ballastWanted - ballastCmd, -maxStep, maxStep);
		} else if (propMode == PropMode.LOUD_BAIT && !pressed && Math.abs(ez) < 20.0) {
			// Subtle ballast cycling adds +5 dB acoustic beacon without disrupting depth!
			double dither = Math.sin(tick * 0.04) * 0.08;
			ballastCmd = Geo.clamp(ballastWanted + dither, 0.35, 0.65);
		} else {
			ballastCmd = ballastWanted;
		}

		// Track internal throttle/clutch state for accurate acoustic self-noise estimation
		double maxDelta = 0.25 * dt;
		if (throttle > trackedActualThrottle) {
			trackedActualThrottle = Math.min(trackedActualThrottle + maxDelta, throttle);
		} else {
			trackedActualThrottle = Math.max(trackedActualThrottle - maxDelta, throttle);
		}
		boolean nowQuiet = !clutch && trackedActualThrottle <= 0.001;
		if (nowQuiet && quietSinceTick > tick) quietSinceTick = tick;
		if (!nowQuiet) quietSinceTick = Long.MAX_VALUE / 2;
		lastClutch = clutch;

		out.setEngineClutch(clutch);
		out.setThrottle(throttle);
		out.setRudder(rudder);
		out.setSternPlanes(planes);
		out.setBallast(ballastCmd);
	}

	private void predictPath(Vec3 pos, double heading, double yawRate, double v, double wanted, double wantedSpeed,
			double controlFactor, int forced, double driftX, double driftY) {
		double x = pos.x(), y = pos.y();
		double h = heading, w = yawRate, speed = Math.max(v, 0.5);
		double ceiling = terrain.elevationAt(x, y) + CLEARANCE;
		ceiling = Math.max(ceiling, terrain.elevationAt(x - Math.sin(h) * 40.0, y - Math.cos(h) * 40.0) + CLEARANCE - 8.0);
		double hazard = Double.MAX_VALUE;
		double z0 = pos.z();
		double dt = 1.0;
		for (double t = dt; t <= 64.0; t += dt) {
			if (t > 40.0) dt = 2.0;
			double k = 92250.0 * speed * speed * controlFactor / (5.625e7 * (1.0 + 0.05 * speed * speed));
			double wMax = k * Geo.SUB_CL_MAX;
			double err = turnError(h, wanted, forced);
			if (Math.abs(Geo.angleDiff(h, wanted)) < 0.3) err = Geo.angleDiff(h, wanted);
			double wCmd = Geo.clamp(w + (Geo.SUB_TAU / 5.0) * (wantedRate(err, wMax) - w), -wMax, wMax);
			w += (wCmd - w) * (dt / Geo.SUB_TAU);
			h += w * dt;
			speed += Geo.clamp(wantedSpeed - speed, -0.15 * dt, 0.35 * dt);
			double sx = Math.sin(h), sy = Math.cos(h);
			x += (speed * sx + driftX) * dt;
			y += (speed * sy + driftY) * dt;
			double bx = x + sx * 35.0, by = y + sy * 35.0;
			double raw = Math.max(terrain.elevationAt(x, y),
					Math.max(terrain.elevationAt(bx, by),
							Math.max(terrain.elevationAt(x + sy * 35.0, y - sx * 35.0),
									terrain.elevationAt(x - sy * 35.0, y + sx * 35.0))));
			double reachable = z0 + Math.max(0.0, t - 7.0) * (1.05 + 0.11 * speed) * (0.60 + 0.40 * controlFactor);
			if (hazard == Double.MAX_VALUE && (raw > IMPASSABLE_FLOOR || raw + 22.0 > Math.max(z0, reachable)
					|| area.distanceToBoundary(bx, by) < 100.0)) {
				hazard = t;
			}
			double need = raw + CLEARANCE - 0.8 * Math.max(0.0, t - 12.0);
			if (need > ceiling) ceiling = need;
		}
		predCeiling = ceiling;
		predHazardTime = hazard;
	}

	private boolean imminentHullImpact(Vec3 pos, double heading, double limit) {
		double sx = Math.sin(heading), sy = Math.cos(heading);
		double hullFloor = Math.max(-32.0, pos.z() - 13.0);
		for (double d = 25.0; d <= limit; d += 20.0) {
			double px = pos.x() + sx * d, py = pos.y() + sy * d;
			if (terrain.elevationAt(px, py) > hullFloor || area.distanceToBoundary(px, py) < 95.0) {
				return true;
			}
		}
		return false;
	}

	private double clearDistance(Vec3 pos, double heading, double limit) {
		double sx = Math.sin(heading), sy = Math.cos(heading);
		double tooHigh = Math.min(IMPASSABLE_FLOOR - 4.0, pos.z() - 24.0);
		for (double d = 25.0; d <= limit; d += 25.0) {
			double px = pos.x() + sx * d, py = pos.y() + sy * d;
			if (terrain.elevationAt(px, py) > tooHigh || area.distanceToBoundary(px, py) < 120.0) {
				return d - 25.0;
			}
		}
		return limit;
	}

	private boolean hazardFree(Vec3 pos, double heading, double distance) {
		double sx = Math.sin(heading), sy = Math.cos(heading);
		double tooHigh = Math.min(IMPASSABLE_FLOOR - 4.0, pos.z() - 24.0);
		for (double d = 0.0; d <= distance; d += 25.0) {
			double px = pos.x() + sx * d, py = pos.y() + sy * d;
			if (terrain.elevationAt(px, py) > tooHigh || area.distanceToBoundary(px, py) < 120.0) {
				return false;
			}
		}
		return true;
	}

	private double applyBoundaryGuard(Vec3 pos, double heading, double edge, double turnScale,
			double currentHeading, double threatBearing) {
		double effEdge = edge / turnScale;
		if (effEdge >= 580.0) return heading;
		double gx = area.distanceToBoundary(pos.x() + 10, pos.y()) - area.distanceToBoundary(pos.x() - 10, pos.y());
		double gy = area.distanceToBoundary(pos.x(), pos.y() + 10) - area.distanceToBoundary(pos.x(), pos.y() - 10);
		if (Math.hypot(gx, gy) <= 1e-6) return heading;
		double inward = Math.atan2(gx, gy);
		double allowed;
		if (effEdge < 160.0) {
			allowed = Math.toRadians(20.0);
		} else if (effEdge < 250.0) {
			allowed = Math.toRadians(20.0 + (effEdge - 160.0) / 90.0 * 36.0);
		} else if (effEdge < 360.0) {
			allowed = Math.toRadians(56.0 + (effEdge - 250.0) / 110.0 * 24.0);
		} else {
			allowed = Math.toRadians(80.0 + (effEdge - 360.0) / 220.0 * 15.0);
		}
		double off = Geo.wrap(heading - inward);
		if (Math.abs(off) > allowed) {
			double side = Math.signum(off);
			if (side == 0.0) side = 1.0;
			if (Math.abs(off) > Math.toRadians(145.0)) {
				double hPos = Geo.norm(inward + allowed);
				double hNeg = Geo.norm(inward - allowed);
				double scPos = -Math.abs(Geo.angleDiff(currentHeading, hPos));
				double scNeg = -Math.abs(Geo.angleDiff(currentHeading, hNeg));
				if (Double.isFinite(threatBearing)) {
					scPos += Math.abs(Geo.angleDiff(threatBearing, hPos)) * 0.8;
					scNeg += Math.abs(Geo.angleDiff(threatBearing, hNeg)) * 0.8;
				}
				side = scPos >= scNeg ? 1.0 : -1.0;
			}
			return Geo.norm(inward + side * allowed);
		}
		return heading;
	}

	private double openWaterHeading(Vec3 pos, double heading, double threatBearing) {
		double best = heading + Math.PI;
		double bestScore = -1e18;
		for (int i = 0; i < 16; i++) {
			double h = heading + i * (Geo.TWO_PI / 16.0);
			double run = chart.freeRun(pos.x(), pos.y(), h, 900.0);
			double sx = Math.sin(h), sy = Math.cos(h);
			double worst = -1e9;
			for (double d = 40.0; d <= 400.0; d += 40.0) {
				worst = Math.max(worst, terrain.elevationAt(pos.x() + sx * d, pos.y() + sy * d));
			}
			double turn = Math.abs(Geo.wrap(h - heading));
			double score = run - worst * 2.0 - turn * 120.0;
			if (Double.isFinite(threatBearing)) {
				double offThreat = Math.abs(Geo.angleDiff(threatBearing, h));
				if (offThreat < Math.toRadians(62.0)) {
					score -= (Math.toRadians(62.0) - offThreat) * 900.0;
				}
			}
			if (worst > IMPASSABLE_FLOOR - 10.0) score -= 5000.0;
			if (area.distanceToBoundary(pos.x() + sx * 400.0, pos.y() + sy * 400.0) < 350.0) score -= 8000.0;
			if (score > bestScore) {
				bestScore = score;
				best = h;
			}
		}
		return Geo.norm(best);
	}
}
