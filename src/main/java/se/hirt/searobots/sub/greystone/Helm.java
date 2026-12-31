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
	private double trackedActualRudder;
	private double trackedActualPlanes;
	private double trackedActualBallast = 0.5;
	private boolean lastClutch = true;
	private long quietSinceTick = Long.MAX_VALUE / 2;

	// Coupled 3D path rollout & control-setting optimizer cache
	private double cachedCeiling = SHALLOWEST;
	private double cachedHazardTime = Double.MAX_VALUE;
	private double cachedTerrainHazardTime = Double.MAX_VALUE;
	private double cachedBoundaryHazardTime = Double.MAX_VALUE;
	private double cachedHardImpactTime = Double.MAX_VALUE;
	private long predictedTick = -100;
	private double predictedFor = Double.NaN;
	private double predictedSpeedFor = Double.NaN;
	private int forcedTurn;
	private long forcedTurnUntil = -1;

	// Scratch outputs from simulateTrajectory3D (zero allocation)
	private double simCeiling;
	private double simHazardTime;
	private double simRockHazardTime;
	private double simHardImpactTime;
	private double simWorstClear;
	private double simMinEdge;
	private double simEndX;
	private double simEndY;
	private double simEndH;

	// Cached optimal 3D trajectory control settings near terrain / cover
	private long optTick = -100;
	private double optWantedHeading = Double.NaN;
	private double optCmdHeading = Double.NaN;
	private double optCmdSpeed = Double.NaN;
	private double optCmdCeiling = SHALLOWEST;
	private int optTurnDir;
	private boolean optNeedsReverse;

	// Grounding back-off
	private boolean backingOff;
	private boolean rockBackOff;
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
		double wBuoy = vz - v * Math.sin(pitch);
		boolean bridgeTransit = depth > -19.0;
		double effShallowest = bridgeTransit ? -11.5 : SHALLOWEST;
		double effClearance = bridgeTransit ? 13.5 : CLEARANCE;
		double effMinClear = bridgeTransit ? 9.0 : 22.0;
		double effImpassable = bridgeTransit ? -19.5 : IMPASSABLE_FLOOR;

		double zTop = effShallowest;
		if (hpr < 0.20 && !bridgeTransit) {
			double sx0 = Math.sin(pose.heading()), sy0 = Math.cos(pose.heading());
			double localFloor = Math.max(terrain.elevationAt(pos.x(), pos.y()),
					Math.max(terrain.elevationAt(pos.x() + sx0 * 60.0, pos.y() + sy0 * 60.0),
							terrain.elevationAt(pos.x() + sx0 * 125.0, pos.y() + sy0 * 125.0)));
			if (localFloor > -44.0) {
				zTop = Math.max(effShallowest, Math.min(-14.0, localFloor + 20.0));
			}
		}

		// 1. Pre-check battle area boundary so 3D rollout predicts the inward-clamped turn
		double edge = area.distanceToBoundary(pos.x(), pos.y());
		double turnScale = 1.0 / controlFactor;
		heading = applyBoundaryGuard(pos, heading, edge, turnScale, pose.heading(), threatBearing);
		if (edge < 340.0 * Math.sqrt(turnScale)) {
			speed = Math.max(speed, 6.5);
		}
		double captainHeading = heading;
		double captainSpeed = speed;

		// 2. Nominal 64-second curved forward rollout (preserves proven open-water & bridge ceiling timing)
		if (forcedTurn != 0 && (tick > forcedTurnUntil || edge < 750.0
				|| Math.abs(Geo.angleDiff(pose.heading(), heading)) < Math.toRadians(95.0))) {
			forcedTurn = 0;
		}
		if (tick - predictedTick >= 4 || Double.isNaN(predictedFor)
				|| Math.abs(Geo.angleDiff(predictedFor, heading)) > 0.1) {
			predictPath(pos, pose.heading(), yawRate, v, heading, speed, controlFactor, forcedTurn, driftX, driftY,
					effClearance, effMinClear, effImpassable);
			boolean reversal = Math.abs(Geo.angleDiff(pose.heading(), heading)) >= Math.toRadians(135.0);
			if (predHazardTime < 46.0 && v > 1.0 && reversal && edge >= 750.0) {
				double ceilA = predCeiling, hazA = predHazardTime;
				double terrHazA = predTerrainHazardTime, bndHazA = predBoundaryHazardTime;
				int natural = forcedTurn != 0 ? forcedTurn : (Geo.angleDiff(pose.heading(), heading) >= 0 ? 1 : -1);
				boolean crossesThreat = turnsThroughThreat(pose.heading(), heading, -natural, threatBearing);
				predictPath(pos, pose.heading(), yawRate, v, heading, speed, controlFactor, -natural, driftX, driftY,
						effClearance, effMinClear, effImpassable);
				if (predHazardTime > hazA + 10.0 && (!crossesThreat || hazA < 18.0)) {
					forcedTurn = -natural;
					forcedTurnUntil = tick + 50 * 45;
				} else {
					predCeiling = ceilA;
					predHazardTime = hazA;
					predTerrainHazardTime = terrHazA;
					predBoundaryHazardTime = bndHazA;
				}
			}
			cachedCeiling = predCeiling;
			cachedHazardTime = predHazardTime;
			cachedTerrainHazardTime = predTerrainHazardTime;
			cachedBoundaryHazardTime = predBoundaryHazardTime;
			predictedTick = tick;
			predictedFor = heading;
		}
		double ceilingNow = cachedCeiling;

		// 3. Coupled 3D Trajectory & Control-Setting Optimizer:
		//    - Urgent modes (EVADE / OPEN / SLIP_COV / COVER_RUN / ALARM): verifies nominal 3D path first
		//      (Phase 0), tries throttling into >=36 deg turns to tighten 3D turn radius (Phase A), and
		//      otherwise contours smoothly around islands & boundary buffers in 3D (Phase B).
		//    - Non-urgent modes (SEARCH / HERD / HOLD / KITE): open-water backingOff egress with 3D astern
		//      cliff protection.
		double commit = Math.max(12.0, absV * 2.3 + 7.0);
		boolean imminentRock = imminentRockImpact(pos, pose.heading(), pitch, 85.0, bridgeTransit);
		boolean imminentBnd = imminentBoundaryImpact(pos, pose.heading(), 85.0);
		boolean imminentAny = imminentRock || imminentBnd;
		int activeTurnDir = forcedTurn;
		boolean activeTurnBraking = false;
		double reverseTarget = Double.NaN;

		if (urgent) {
			backingOff = false;
			boolean safeRimFor3D = edge >= 185.0 * Math.sqrt(turnScale);
			boolean urgent3DHazard = !bridgeTransit && !imminentBnd && (imminentRock || rockBackOff
					|| cachedTerrainHazardTime < commit
					|| (safeRimFor3D && cachedHazardTime < commit));
			if (!urgent3DHazard) {
				rockBackOff = false;
				optTick = -100;
				optNeedsReverse = false;
				if (imminentAny) {
					heading = fallbackOpenHeading(pos, pose.heading(), threatBearing, effImpassable, bridgeTransit);
					speed = Math.min(speed, 3.5);
				} else if (cachedHazardTime < commit) {
					heading = fallbackOpenHeading(pos, pose.heading(), threatBearing, effImpassable, bridgeTransit);
					speed = Math.min(speed, bridgeTransit ? 6.2 : 7.8);
				} else if ((edge < 460.0 * Math.sqrt(turnScale) && cachedBoundaryHazardTime < commit + 14.0)
						|| (bridgeTransit && cachedHazardTime < commit + 14.0)) {
					speed = Math.min(speed, 10.5);
				}
			} else {
				boolean captainShifted = !Double.isNaN(optWantedHeading)
						&& (tick - optTick) >= 6
						&& Math.abs(Geo.angleDiff(optWantedHeading, captainHeading)) > Math.toRadians(14.0);
				long minOptGap = imminentAny ? 10 : 16;
				if (tick - optTick >= minOptGap || Double.isNaN(optWantedHeading) || captainShifted) {
					findSafe3DTrajectory(pos, pose.heading(), yawRate, pitch, pitchRate, v, wBuoy,
							captainHeading, captainSpeed, depth, thrustFactor, controlFactor, forcedTurn,
							driftX, driftY, zTop, effClearance, effMinClear, effImpassable,
							false, true, threatBearing);
					optTick = tick;
					optWantedHeading = captainHeading;
				}
				ceilingNow = Math.max(ceilingNow, optCmdCeiling);
				heading = optCmdHeading;
				speed = optCmdSpeed;
				activeTurnDir = optTurnDir;
				activeTurnBraking = speed < captainSpeed - 1.0;

				if (optNeedsReverse) {
					if (!rockBackOff) {
						rockBackOff = true;
						backOffSince = tick;
					}
				} else if (rockBackOff) {
					boolean clearAhead = rockFreeAhead(pos, pose.heading(), 240.0, effImpassable, effMinClear);
					if (clearAhead || tick - backOffSince > 50 * 60) {
						rockBackOff = false;
						predictedFor = Double.NaN;
					}
				}

				if ((optNeedsReverse || rockBackOff)
						&& asternRockSafe3D(pos, pose.heading(), pitch, effImpassable, false)
						&& area.distanceToBoundary(pos.x() - Math.sin(pose.heading()) * 140.0,
								pos.y() - Math.cos(pose.heading()) * 140.0) >= 110.0) {
					reverseTarget = -2.8;
					activeTurnDir = 0;
				} else {
					rockBackOff = false;
				}
			}
		} else {
			rockBackOff = false;
			optTick = -100;
			optNeedsReverse = false;
			if (cachedHazardTime < 50.0 && !backingOff) {
				speed = Math.min(speed, cachedHazardTime < commit + 12.0 ? 2.5 : 4.5);
			}
			if (cachedHazardTime < commit && v > -0.3 && !backingOff) {
				backingOff = true;
				backOffSince = tick;
				backOffHeading = fallbackOpenHeading(pos, pose.heading(), threatBearing, effImpassable, bridgeTransit);
			}
			if (backingOff) {
				if ((tick - backOffSince) % 250 == 249) {
					backOffHeading = fallbackOpenHeading(pos, pose.heading(), threatBearing, effImpassable, bridgeTransit);
				}
				boolean facingOut = Math.abs(Geo.angleDiff(pose.heading(), backOffHeading)) < Math.toRadians(30.0);
				boolean aheadClear = boundaryAndRockFree(pos, pose.heading(), 280.0, effImpassable, effMinClear);
				if ((facingOut && aheadClear) || tick - backOffSince > 50 * 100) {
					backingOff = false;
					predictedFor = Double.NaN;
				} else {
					if (aheadClear) {
						reverseTarget = 3.0;
					} else {
						double ahead = clearDistance(pos, pose.heading(), 300.0, effImpassable, effMinClear);
						double astern = asternRockSafe3D(pos, pose.heading(), pitch, effImpassable, bridgeTransit)
								? clearDistance(pos, pose.heading() + Math.PI, 300.0, effImpassable, effMinClear)
								: 0.0;
						reverseTarget = (ahead >= 80.0 || ahead >= astern) ? 2.8 : -2.6;
					}
					heading = backOffHeading;
					activeTurnDir = 0;
				}
			}
		}
		floorCeilingZ = ceilingNow;
		terrainAlarm = backingOff || rockBackOff || optNeedsReverse;

		// FINAL UNBREAKABLE BOUNDARY GUARD: scales turn/stop margins with hull damage (turnScale)
		// so even a crippled sub never crosses the boundary, while checking 3D astern ROCK clearance
		// so we never reverse stern-first into a coastal island cliff!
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
					boolean asternClearOfRock = asternRockSafe3D(pos, pose.heading(), pitch, effImpassable, bridgeTransit);
					boolean bowBlockedByRock = imminentRock;
					if (offIn <= Math.toRadians(94.0)) {
						// Already parallel or pointing inward: keep brisk forward steerageway unless shallow rock sits right off bow!
						if (!bowBlockedByRock) {
							speed = Math.max(speed, 7.2);
							if (!Double.isNaN(reverseTarget) && reverseTarget < 0) {
								reverseTarget = 3.5;
							}
						} else {
							speed = Math.min(speed, 4.2);
						}
					} else if (edge < 175.0 * stopScale
							&& (v > -0.4 || edge < 120.0 * stopScale)
							&& (offIn > Math.toRadians(108.0) || edge < 115.0 * stopScale)) {
						// Never forfeit by crossing the outer boundary: always reverse if inside 135m*stopScale,
						// and only pivot forward in 135..175m*stopScale when a shallow cliff sits right behind stern!
						if (asternClearOfRock || edge < 135.0 * stopScale) {
							reverseTarget = -3.5;
							heading = inward;
						} else {
							reverseTarget = Double.NaN;
							speed = Geo.clamp(speed, 4.2, 5.6);
							activeTurnBraking = true;
							heading = inward;
						}
					} else {
						// Turning inward in outer buffer: moderate speed tightens turn radius while keeping strong yaw rate
						speed = bowBlockedByRock ? Math.min(speed, 4.8) : Geo.clamp(speed, 6.8, 9.2);
						if (!Double.isNaN(reverseTarget) && reverseTarget < 0 && edge >= 145.0 * stopScale && !bowBlockedByRock) {
							reverseTarget = 3.5;
						} else if (!Double.isNaN(reverseTarget) && reverseTarget > 0 && edge < 210.0 * stopScale
								&& asternClearOfRock) {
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
		} else if (activeTurnBraking && v > speed + 1.8) {
			// Active surge braking matched to simulateTrajectory3D to tighten turning advance around islands/shoals!
			drifting = false;
			throttle = -0.65;
		} else if (propMode == PropMode.FLANK || propMode == PropMode.LOUD_BAIT) {
			drifting = false;
			throttle = Geo.clamp(steady + 0.5 * (speed - v), 0.0, 1.0);
			if (propMode == PropMode.LOUD_BAIT && speed >= 13.5 && !terrainAlarm) {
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
		double err = turnError(pose.heading(), heading, (!Double.isNaN(reverseTarget) && reverseTarget < 0) ? 0 : activeTurnDir);
		double wDes = wantedRate(err, wMax);
		double wCmd = yawRate + (Geo.SUB_TAU / 5.0) * (wDes - yawRate);
		double cl;
		if (Math.abs(kYaw) < 1e-5) {
			cl = Math.signum(err) * Geo.SUB_CL_MAX * (v >= 0 ? 1.0 : -1.0);
		} else {
			cl = Geo.clamp(wCmd / kYaw, -Geo.SUB_CL_MAX, Geo.SUB_CL_MAX);
		}
		double rudder = cl / Geo.SUB_CL_PER_UNIT;

		// 6. Depth control (exact proven open-water response + near-surface broach & stern-dip shields!)
		double zCmd = Geo.clamp(Math.max(depth, ceilingNow), DEEPEST, zTop);
		double ip = 8.4375e7 * (1.0 + 0.05 * v * v);
		double aP = 76875.0 * v * absV * controlFactor / ip;
		double bP = (2.4525e7 + 576562.0 * v * v) / ip;
		double pitchSinMax = Math.min(0.9, Math.abs(aP) * Geo.SUB_CL_MAX / bP);
		double pitchLim = Math.min(Math.toRadians(22.0), Math.asin(pitchSinMax) * 0.85);
		boolean pressed = ceilingNow > pos.z() - 3.0;
		double broachGuard = bridgeTransit ? -7.5 : -13.5;
		boolean broachRisk = pos.z() > (bridgeTransit ? -10.5 : -21.5)
				&& (pos.z() + vz * 3.8 + Math.max(0.0, trackedActualBallast - 0.5) * 4.0 > broachGuard);
		boolean emergency = !broachRisk && ceilingNow > pos.z() + 2.0 && zCmd > pos.z() + 2.0;

		double ez = zCmd - (pos.z() + vz * 5.0);
		double absEz = Math.abs(ez);
		double diveLim = Math.min(Math.toRadians(10.0), pitchLim);
		double climbLim = Math.min(pressed ? Math.toRadians(20.0) : Math.toRadians(14.0), pitchLim);

		// Stern-dip guard ONLY when stern is already within 16m of rising seabed
		double hSin = Math.sin(pose.heading()), hCos = Math.cos(pose.heading());
		double sternFloor = terrain.elevationAt(pos.x() - hSin * 38.0, pos.y() - hCos * 38.0);
		if (pos.z() - sternFloor < 16.0) {
			double maxSternSin = Geo.clamp((pos.z() - sternFloor - 5.5) / 38.0, 0.07, Math.sin(climbLim));
			climbLim = Math.min(climbLim, Math.asin(maxSternSin));
		}

		double vzMax = 1.25 + absV * Math.sin(ez > 0 ? climbLim : diveLim);
		double vzDes = Math.signum(ez) * Math.min(vzMax, Math.min(absEz * 0.10, Math.sqrt(0.08 * absEz)));
		if (emergency) {
			vzDes = Math.min(vzMax, Math.max(0.3, 0.12 * (-12.0 - pos.z())));
		}
		if (broachRisk) {
			vzDes = Math.min(vzDes, (broachGuard - pos.z()) * 0.22);
		}

		double thetaDes = 0.0;
		if (v > 2.5) {
			thetaDes = Math.asin(Geo.clamp(vzDes * (emergency ? 1.0 : 0.8) / v,
					-Math.sin(diveLim), Math.sin(climbLim)));
		}
		if (broachRisk) {
			thetaDes = Math.min(thetaDes, 0.0);
		}
		double planes = 0.0;
		if (Math.abs(aP) > 1e-5) {
			double wn = 0.22;
			double acc = wn * wn * (thetaDes - pitch) - 2.0 * wn * pitchRate;
			double qCmd = pitchRate + Geo.SUB_TAU * acc;
			double clP = Geo.clamp((qCmd + bP * Math.sin(pitch)) / aP, -Geo.SUB_CL_MAX, Geo.SUB_CL_MAX);
			planes = clP / Geo.SUB_CL_PER_UNIT;
		}
		double heave = wBuoy;
		double heaveDes = Geo.clamp(vzDes - v * Math.sin(pitch), -1.3, 1.3);
		if (emergency && pos.z() < -45.0) {
			heaveDes = 1.3;
		}
		double force = 399750.0 * heaveDes * Math.abs(heaveDes) + 5.625e6 * 0.6 * (heaveDes - heave);
		double ballastWanted = Geo.clamp(0.5 + force / (2.0 * 735750.0), 0.0, 1.0);
		if (broachRisk) {
			ballastWanted = Math.min(ballastWanted, 0.40);
		}
		if (quiet && !pressed && !broachRisk) {
			double maxStep = 0.015 * dt;
			ballastCmd += Geo.clamp(ballastWanted - ballastCmd, -maxStep, maxStep);
		} else if (propMode == PropMode.LOUD_BAIT && !pressed && !broachRisk && Math.abs(ez) < 20.0) {
			// Subtle ballast cycling adds +5 dB acoustic beacon without disrupting depth!
			double dither = Math.sin(tick * 0.04) * 0.08;
			ballastCmd = Geo.clamp(ballastWanted + dither, 0.35, 0.65);
		} else {
			ballastCmd = ballastWanted;
		}

		// Track internal actuator states matching exact SubmarinePhysics slew rates
		double maxThrDelta = 0.25 * dt;
		trackedActualThrottle += Geo.clamp(throttle - trackedActualThrottle, -maxThrDelta, maxThrDelta);
		double maxSurfDelta = 0.57 * dt;
		trackedActualRudder += Geo.clamp(rudder - trackedActualRudder, -maxSurfDelta, maxSurfDelta);
		trackedActualPlanes += Geo.clamp(planes - trackedActualPlanes, -maxSurfDelta, maxSurfDelta);
		double maxBalDelta = 0.20 * dt;
		trackedActualBallast += Geo.clamp(ballastCmd - trackedActualBallast, -maxBalDelta, maxBalDelta);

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

	/**
	 * Coupled 3D submarine trajectory forward integrator matching SeaRobots 0.1.4 hydrodynamics:
	 * surge thrust/drag with throttle slew, rudder slew + 30s yaw lag, stern-plane pitch + hydrostatic
	 * restoring torque + 0.20/s ballast heave, and 3D bow/center/stern/beam terrain &amp; broach envelope.
	 */
	private void simulateTrajectory3D(Vec3 pos, double h0, double w0, double pitch0, double q0,
			double v0, double wBuoy0, double cmdHeading, double cmdSpeed, double cmdDepth,
			double thrustFactor, double controlFactor, int forced, double reverseCmd,
			double driftX, double driftY, double zTop, double clearance, double minClear,
			double impassableFloor, boolean bridgeTransit, boolean urgent, boolean activeBrake,
			boolean fastSearch) {
		double x = pos.x(), y = pos.y(), z = pos.z();
		double h = h0, w = w0, pitch = pitch0, q = q0, v = v0, wBuoy = wBuoy0;
		double actThr = trackedActualThrottle;
		double actCl = trackedActualRudder * Geo.SUB_CL_PER_UNIT;
		double actBal = trackedActualBallast;
		double startEdge = area.distanceToBoundary(x, y);
		double broachZ = bridgeTransit ? -5.0 : -9.5;
		double broachGuard = bridgeTransit ? -9.0 : -15.5;
		double hardClearLim = bridgeTransit ? 6.0 : 13.5;
		double edgeHazLim = bridgeTransit ? 110.0
				: (urgent ? 190.0 / Math.sqrt(Math.max(0.4, controlFactor)) : 115.0);

		double sx0 = Math.sin(h), sy0 = Math.cos(h);
		double ceiling = terrain.elevationAt(x, y) + clearance;
		ceiling = Math.max(ceiling, terrain.elevationAt(x - sx0 * 38.0, y - sy0 * 38.0) + clearance - 6.0);

		double hazard = Double.MAX_VALUE;
		double rockHazard = Double.MAX_VALUE;
		double hardImpact = Double.MAX_VALUE;
		double worstClear = 999.0;
		double minEdgeSeen = 9999.0;
		double endX = x, endY = y, endH = h;

		double dt = fastSearch ? 1.5 : 1.0;
		double maxHorizon = fastSearch ? 96.0 : 64.0;
		double cumDist = 0.0;
		for (double t = dt; t <= maxHorizon; t += dt) {
			if (fastSearch && t > 36.0) dt = 3.0;
			else if (fastSearch && t > 21.0) dt = 2.5;
			else if (!fastSearch && t > 36.0) dt = 2.0;

			// 1. Propulsion & surge speed
			double thrTarget;
			if (!Double.isNaN(reverseCmd)) {
				thrTarget = v > reverseCmd ? -1.0 : -0.5;
			} else if (activeBrake && v > cmdSpeed + 1.8) {
				thrTarget = -0.65;
			} else {
				double steady = Geo.sq(cmdSpeed / Geo.SUB_MAX_SPEED) / thrustFactor;
				thrTarget = Geo.clamp(steady + 0.42 * (cmdSpeed - v), 0.0, 1.0);
				if (v > cmdSpeed + 2.5) {
					thrTarget = urgent ? 0.0 : -0.6;
				}
			}
			actThr += Geo.clamp(thrTarget - actThr, -0.25 * dt, 0.25 * dt);
			double thrust = actThr >= 0.0
					? (2.7e6 * actThr * thrustFactor)
					: (v <= -3.0 ? 0.0 : 0.81e6 * actThr * thrustFactor);
			double cd = (v < 0.0) ? 90000.0 : (Math.abs(actThr) < 1e-4 ? 18000.0 : 12000.0);
			v += ((thrust - cd * v * Math.abs(v)) / 3.75e6) * dt;
			double absV = Math.abs(v);

			// 2. Rudder & yaw dynamics
			double kYaw = 92250.0 * v * absV * controlFactor / (5.625e7 * (1.0 + 0.05 * v * v));
			double wMax = Math.abs(kYaw) * Geo.SUB_CL_MAX;
			double err = turnError(h, cmdHeading, forced);
			if (Math.abs(Geo.angleDiff(h, cmdHeading)) < 0.30) {
				err = Geo.angleDiff(h, cmdHeading);
			}
			double wCmd = w + (Geo.SUB_TAU / 5.0) * (wantedRate(err, wMax) - w);
			double clDes;
			if (Math.abs(kYaw) < 1e-5) {
				clDes = Math.signum(err) * Geo.SUB_CL_MAX * (v >= 0.0 ? 1.0 : -1.0);
			} else {
				clDes = Geo.clamp(wCmd / kYaw, -Geo.SUB_CL_MAX, Geo.SUB_CL_MAX);
			}
			double maxClStep = 0.57 * Geo.SUB_CL_PER_UNIT * dt;
			actCl += Geo.clamp(clDes - actCl, -maxClStep, maxClStep);
			double alpha = dt / (Geo.SUB_TAU + 0.5 * dt);
			w += (kYaw * actCl - w) * alpha;
			h += w * dt;

			double sx = Math.sin(h), sy = Math.cos(h);

			// 3. Proactive lookahead ceiling + coupled pitch & ballast vertical dynamics
			double lookD = Math.max(45.0, v * 15.0);
			double floorLook = (v >= 0.0)
					? terrain.elevationAt(x + sx * lookD, y + sy * lookD)
					: terrain.elevationAt(x - sx * 75.0, y - sy * 75.0);
			double floorHere = terrain.elevationAt(x, y);
			double stepCeil = Math.max(floorHere + clearance, floorLook + clearance - 4.0);
			double zCmd = Geo.clamp(Math.max(cmdDepth, Math.max(ceiling, stepCeil)), DEEPEST, zTop);

			double ip = 8.4375e7 * (1.0 + 0.05 * v * v);
			double aP = 76875.0 * v * absV * controlFactor / ip;
			double bP = (2.4525e7 + 576562.5 * v * v) / ip;
			double pitchSinMax = Math.min(0.9, Math.abs(aP) * Geo.SUB_CL_MAX / bP);
			double pitchLim = Math.min(Math.toRadians(22.0), Math.asin(pitchSinMax) * 0.85);
			boolean pressed = stepCeil > z - 3.0;

			double sinP0 = Math.sin(pitch);
			double vzCur = v * sinP0 + wBuoy;
			double zStop = z + vzCur * 5.2 + (actBal - 0.5) * 8.5;
			double ez = zCmd - zStop;
			double absEz = Math.abs(ez);
			double diveLim = Math.min(Math.toRadians(10.0), pitchLim);
			double climbLim = Math.min(pressed ? Math.toRadians(19.0) : Math.toRadians(14.0), pitchLim);
			double vzMax = 1.25 + absV * Math.sin(ez > 0.0 ? climbLim : diveLim);
			double vzDes = Math.signum(ez) * Math.min(vzMax, Math.min(absEz * 0.11, Math.sqrt(0.085 * absEz)));
			boolean broachRisk = z + vzCur * 4.2 > broachGuard;
			if (broachRisk) {
				vzDes = Math.min(vzDes, (broachGuard - z) * 0.22);
			}

			double thetaDes = 0.0;
			if (v > 2.2) {
				thetaDes = Math.asin(Geo.clamp(vzDes * (pressed ? 0.95 : 0.80) / v,
						-Math.sin(diveLim), Math.sin(climbLim)));
			}
			if (broachRisk) {
				thetaDes = Math.min(thetaDes, 0.0);
			}
			double clP = 0.0;
			if (Math.abs(aP) > 1e-5) {
				double acc = 0.0484 * (thetaDes - pitch) - 0.44 * q;
				double qCmd = q + Geo.SUB_TAU * acc;
				clP = Geo.clamp((qCmd + bP * sinP0) / aP, -Geo.SUB_CL_MAX, Geo.SUB_CL_MAX);
			}
			q += ((aP * clP - bP * sinP0) - q) * alpha;
			pitch = Geo.clamp(pitch + q * dt, -0.7854, 0.7854);
			if ((pitch >= 0.7853 && q > 0.0) || (pitch <= -0.7853 && q < 0.0)) q = 0.0;

			double sinP = Math.sin(pitch);
			double cosP = Math.sqrt(Math.max(0.0, 1.0 - sinP * sinP));
			double heaveDes = Geo.clamp(vzDes - v * sinP, -1.3, 1.3);
			if (pressed && zCmd > z + 6.0 && z < -42.0 && !broachRisk) {
				heaveDes = 1.3;
			}
			double force = 399750.0 * heaveDes * Math.abs(heaveDes) + 5.625e6 * 0.6 * (heaveDes - wBuoy);
			double balWanted = Geo.clamp(0.5 + force / (2.0 * 735750.0), 0.0, 1.0);
			if (broachRisk) {
				balWanted = Math.min(balWanted, 0.40);
			}
			actBal += Geo.clamp(balWanted - actBal, -0.20 * dt, 0.20 * dt);
			wBuoy += ((2.0 * 735750.0 * (actBal - 0.5) - 399750.0 * wBuoy * Math.abs(wBuoy)) / 5.625e6) * dt;

			// 4. Advance 3D position & track spatial lookahead distance
			x += (v * sx * cosP + driftX) * dt;
			y += (v * sy * cosP + driftY) * dt;
			z = Math.min(0.0, z + (v * sinP + wBuoy) * dt);
			if (z >= 0.0 && wBuoy > 0.0) wBuoy = 0.0;
			cumDist += absV * dt;
			if (t <= 36.0 || cumDist <= 340.0) {
				endX = x;
				endY = y;
			}

			// 5. Full-coverage 7-point 3D hull & bow-quarter footprint (zero blind gap for narrow pinnacles!)
			double bx = x + sx * 38.0, by = y + sy * 38.0;
			double stx = x - sx * 38.0, sty = y - sy * 38.0;
			double flCenter = terrain.elevationAt(x, y);
			double flBow = terrain.elevationAt(bx, by);
			double flStern = terrain.elevationAt(stx, sty);
			double flInnerBeam = Math.max(terrain.elevationAt(x + sy * 15.0, y - sx * 15.0),
					terrain.elevationAt(x - sy * 15.0, y + sx * 15.0));
			double qx = x + sx * 18.0, qy = y + sy * 18.0;
			double flOuterFlank = Math.max(terrain.elevationAt(qx + sy * 29.0, qy - sx * 29.0),
					terrain.elevationAt(qx - sy * 29.0, qy + sx * 29.0));
			double rawWide = Math.max(Math.max(flCenter, flBow), Math.max(flStern, Math.max(flInnerBeam, flOuterFlank)));

			double zBow = z + 38.0 * sinP;
			double zStern = z - 38.0 * sinP;
			double zQuarter = z + 18.0 * sinP;
			double hullClear = Math.min(
					Math.min(zBow - flBow, zStern - flStern),
					Math.min(z - flCenter, z - flInnerBeam));
			double wideClear = Math.min(hullClear, zQuarter - flOuterFlank);
			if (hullClear < worstClear) worstClear = hullClear;

			double edgeBow = area.distanceToBoundary(bx, by);
			double edgeMin = edgeBow < 180.0 ? Math.min(edgeBow, area.distanceToBoundary(stx, sty)) : edgeBow;
			if (edgeMin < minEdgeSeen) minEdgeSeen = edgeMin;
			double zHigh = Math.max(zBow, zStern);

			boolean rockHaz = rawWide > impassableFloor || wideClear < minClear || zHigh > broachZ;
			boolean bndHaz = edgeMin < 105.0 || (edgeMin < edgeHazLim && edgeMin < startEdge - 6.0);
			if (rockHazard == Double.MAX_VALUE && rockHaz) {
				rockHazard = t;
			}
			if (hazard == Double.MAX_VALUE && (rockHaz || bndHaz)) {
				hazard = t;
			}
			if (hardImpact == Double.MAX_VALUE && (hullClear < hardClearLim
					|| zHigh > -3.8 || edgeMin < 75.0)) {
				hardImpact = t;
			}
			double need = Math.max(flCenter, Math.max(flBow, Math.max(flInnerBeam, flOuterFlank)))
					+ clearance - 0.8 * Math.max(0.0, t - 12.0);
			if (need > ceiling) ceiling = need;
			if (fastSearch && ((hardImpact < Double.MAX_VALUE && hazard < Double.MAX_VALUE && t >= 24.0)
					|| (t >= 52.0 && cumDist >= 520.0))) {
				break;
			}
		}
		simCeiling = ceiling;
		simHazardTime = hazard;
		simRockHazardTime = rockHazard;
		simHardImpactTime = hardImpact;
		simWorstClear = worstClear;
		simMinEdge = minEdgeSeen;
		simEndX = endX;
		simEndY = endY;
		simEndH = Geo.norm(endH);
	}

	/**
	 * Searches coupled (heading, targetSpeed, turnDirection) settings using true 3D curved rollouts
	 * so Greystone first tries nominal course (Phase 0), then throttling into an active turn (&gt;=36 deg)
	 * to stay on its desired cover/escape course (Phase A), and otherwise contours smoothly around
	 * island and battle-area geometry without grounding, broaching, or boundary-brake traps (Phase B).
	 */
	private void findSafe3DTrajectory(Vec3 pos, double curH, double yawRate, double pitch, double pitchRate,
			double v, double wBuoy, double wantHeading, double wantSpeed, double wantDepth,
			double thrustFactor, double controlFactor, int prefTurn, double driftX, double driftY,
			double zTop, double effClearance, double effMinClear, double effImpassable,
			boolean bridgeTransit, boolean urgent, double threatBearing) {

		double startEdge = area.distanceToBoundary(pos.x(), pos.y());
		double turnToWant = Math.abs(Geo.angleDiff(curH, wantHeading));
		int natural = prefTurn != 0 ? prefTurn : (Geo.angleDiff(curH, wantHeading) >= 0.0 ? 1 : -1);
		boolean largeTurn = turnToWant >= Math.toRadians(105.0);
		int maxDirIdx = largeTurn ? 2 : 1;

		// Phase 0: Verify nominal (wantHeading, wantSpeed) under true 3D pitch+ballast+boundary hydrodynamics FIRST!
		simulateTrajectory3D(pos, curH, yawRate, pitch, pitchRate, v, wBuoy,
				wantHeading, wantSpeed, wantDepth, thrustFactor, controlFactor, prefTurn, Double.NaN,
				driftX, driftY, zTop, effClearance, effMinClear, effImpassable,
				bridgeTransit, urgent, false, true);
		if (simHardImpactTime == Double.MAX_VALUE && simHazardTime == Double.MAX_VALUE) {
			optCmdHeading = wantHeading;
			optCmdSpeed = wantSpeed;
			optCmdCeiling = simCeiling;
			optTurnDir = prefTurn;
			optNeedsReverse = false;
			return;
		}

		double bestH = wantHeading;
		double bestSpd = Math.min(wantSpeed, urgent ? 6.4 : 5.2);
		double bestCeil = simCeiling;
		int bestDir = prefTurn;
		double bestHard = simHardImpactTime;
		boolean hasThreat = Double.isFinite(threatBearing);
		double bestScore = score3DCandidate(curH, wantHeading, wantHeading, wantSpeed, prefTurn,
				startEdge, bridgeTransit, urgent, threatBearing, hasThreat);

		// Phase A: ONLY when actively turning (>=36 deg), test whether throttling into the turn tightens
		// the 3D turning radius enough to clear the obstacle shoulder or boundary buffer!
		if (turnToWant >= Math.toRadians(36.0)) {
			double[] turnSpeeds = {
				Math.min(wantSpeed, urgent ? 10.8 : 8.2),
				Math.min(wantSpeed, 6.4)
			};
			for (int di = 0; di < maxDirIdx; di++) {
				int tDir = (di == 0) ? (prefTurn != 0 ? prefTurn : 0) : -natural;
				if (di == 1 && turnsThroughThreat(curH, wantHeading, tDir, threatBearing)) continue;
				for (double candSpd : turnSpeeds) {
					boolean brake = candSpd < wantSpeed - 1.0;
					simulateTrajectory3D(pos, curH, yawRate, pitch, pitchRate, v, wBuoy,
							wantHeading, candSpd, wantDepth, thrustFactor, controlFactor, tDir, Double.NaN,
							driftX, driftY, zTop, effClearance, effMinClear, effImpassable,
							bridgeTransit, urgent, brake, true);
					if (simHardImpactTime == Double.MAX_VALUE && simHazardTime == Double.MAX_VALUE) {
						optCmdHeading = wantHeading;
						optCmdSpeed = candSpd;
						optCmdCeiling = simCeiling;
						optTurnDir = tDir;
						optNeedsReverse = false;
						return;
					}
					double sc = score3DCandidate(curH, wantHeading, wantHeading, candSpd, tDir,
							startEdge, bridgeTransit, urgent, threatBearing, hasThreat);
					if (sc > bestScore) {
						bestScore = sc;
						bestH = wantHeading;
						bestSpd = candSpd;
						bestCeil = simCeiling;
						bestDir = tDir;
						bestHard = simHardImpactTime;
					}
				}
			}
		}

		// Phase B: Search 3D curved trajectory fan around wantHeading to contour cleanly around islands & rim
		double[] degOffsets = {
			20.0, -20.0, 40.0, -40.0, 62.0, -62.0, 86.0, -86.0,
			112.0, -112.0, 142.0, -142.0, 175.0
		};
		double sFast = Math.min(wantSpeed, urgent ? 11.4 : 7.6);
		double sTight = Math.min(wantSpeed, urgent ? 6.0 : 3.6);

		for (double deg : degOffsets) {
			double candH = Geo.norm(wantHeading + Math.toRadians(deg));
			boolean brakeFast = sFast < wantSpeed - 1.0;
			simulateTrajectory3D(pos, curH, yawRate, pitch, pitchRate, v, wBuoy,
					candH, sFast, wantDepth, thrustFactor, controlFactor, 0, Double.NaN,
					driftX, driftY, zTop, effClearance, effMinClear, effImpassable,
					bridgeTransit, urgent, brakeFast, true);
			double scFast = score3DCandidate(curH, wantHeading, candH, sFast, 0,
					startEdge, bridgeTransit, urgent, threatBearing, hasThreat);
			double hazFast = simHazardTime;
			if (scFast > bestScore) {
				bestScore = scFast;
				bestH = candH;
				bestSpd = sFast;
				bestCeil = simCeiling;
				bestDir = 0;
				bestHard = simHardImpactTime;
			}
			if (sTight < sFast - 0.8 && hazFast < Double.MAX_VALUE) {
				simulateTrajectory3D(pos, curH, yawRate, pitch, pitchRate, v, wBuoy,
						candH, sTight, wantDepth, thrustFactor, controlFactor, 0, Double.NaN,
						driftX, driftY, zTop, effClearance, effMinClear, effImpassable,
						bridgeTransit, urgent, true, true);
				double scTight = score3DCandidate(curH, wantHeading, candH, sTight, 0,
						startEdge, bridgeTransit, urgent, threatBearing, hasThreat);
				if (scTight > bestScore) {
					bestScore = scTight;
					bestH = candH;
					bestSpd = sTight;
					bestCeil = simCeiling;
					bestDir = 0;
					bestHard = simHardImpactTime;
				}
			}
		}

		optCmdHeading = bestH;
		optCmdSpeed = bestSpd;
		optCmdCeiling = bestCeil;
		optTurnDir = bestDir;
		optNeedsReverse = bestHard < (urgent ? 9.5 : 14.5);
	}

	private double score3DCandidate(double curH, double wantHeading, double candH, double candSpd, int tDir,
			double startEdge, boolean bridgeTransit, boolean urgent, double threatBearing, boolean hasThreat) {
		double sc;
		if (simHardImpactTime == Double.MAX_VALUE && simHazardTime == Double.MAX_VALUE) {
			sc = 250_000.0;
		} else if (simHardImpactTime == Double.MAX_VALUE) {
			sc = 100_000.0 + Math.min(52.0, simHazardTime) * 850.0;
		} else {
			sc = simHardImpactTime * 1_800.0 + Math.min(52.0, simHazardTime) * 350.0;
		}
		sc += Math.min(44.0, Math.max(-20.0, simWorstClear)) * 12.0;
		if (!bridgeTransit) {
			sc += Math.min(chart.roomAt(simEndX, simEndY), 1000.0) * 0.30;
			double revStrip = Math.min(220.0, startEdge - 20.0);
			if (simMinEdge < revStrip) {
				sc -= (revStrip - simMinEdge) * 240.0;
			}
		}
		sc -= Math.abs(Geo.angleDiff(wantHeading, candH)) * 235.0;
		sc += candSpd * (urgent ? 18.0 : 7.0);

		if (hasThreat) {
			double offThreat = Math.abs(Geo.angleDiff(threatBearing, candH));
			if (offThreat < Math.toRadians(64.0)) {
				sc -= (Math.toRadians(64.0) - offThreat) * 950.0;
			}
			if (turnsThroughThreat(curH, candH, tDir, threatBearing)) {
				sc -= 380.0;
			}
			if (chart.hasHardCover) {
				double tsx = Math.sin(threatBearing), tcy = Math.cos(threatBearing);
				if (terrain.elevationAt(simEndX + tsx * 340.0, simEndY + tcy * 340.0) > -9.0
						|| terrain.elevationAt(simEndX + tsx * 720.0, simEndY + tcy * 720.0) > -9.0) {
					sc += 130.0;
				}
			}
		}
		return sc;
	}

	private boolean imminentRockImpact(Vec3 pos, double heading, double pitch, double limit, boolean bridgeTransit) {
		double sx = Math.sin(heading), sy = Math.cos(heading);
		double sinP = Math.sin(pitch);
		double minZ = Math.min(pos.z() + 38.0 * sinP, pos.z());
		double hullFloor = Math.max(bridgeTransit ? -18.5 : -32.0, minZ - (bridgeTransit ? 6.5 : 13.0));
		for (double d = 25.0; d <= limit; d += 20.0) {
			double px = pos.x() + sx * d, py = pos.y() + sy * d;
			if (terrain.elevationAt(px, py) > hullFloor) {
				return true;
			}
		}
		return false;
	}

	private boolean imminentBoundaryImpact(Vec3 pos, double heading, double limit) {
		double sx = Math.sin(heading), sy = Math.cos(heading);
		for (double d = 25.0; d <= limit; d += 20.0) {
			if (area.distanceToBoundary(pos.x() + sx * d, pos.y() + sy * d) < 95.0) {
				return true;
			}
		}
		return false;
	}

	private boolean boundaryAndRockFree(Vec3 pos, double heading, double distance, double impassableFloor, double minClear) {
		double sx = Math.sin(heading), sy = Math.cos(heading);
		double tooHigh = Math.min(impassableFloor - 4.0, pos.z() - (minClear + 2.0));
		for (double d = 0.0; d <= distance; d += 25.0) {
			double px = pos.x() + sx * d, py = pos.y() + sy * d;
			if (terrain.elevationAt(px, py) > tooHigh || area.distanceToBoundary(px, py) < 120.0) {
				return false;
			}
		}
		return true;
	}

	private double clearDistance(Vec3 pos, double heading, double limit, double impassableFloor, double minClear) {
		double sx = Math.sin(heading), sy = Math.cos(heading);
		double tooHigh = Math.min(impassableFloor - 4.0, pos.z() - (minClear + 2.0));
		for (double d = 25.0; d <= limit; d += 25.0) {
			double px = pos.x() + sx * d, py = pos.y() + sy * d;
			if (terrain.elevationAt(px, py) > tooHigh || area.distanceToBoundary(px, py) < 120.0) {
				return d - 25.0;
			}
		}
		return limit;
	}

	private double predCeiling;
	private double predHazardTime;
	private double predTerrainHazardTime;
	private double predBoundaryHazardTime;

	private void predictPath(Vec3 pos, double heading, double yawRate, double v, double wanted, double wantedSpeed,
			double controlFactor, int forced, double driftX, double driftY, double clearance, double minClear,
			double impassableFloor) {
		double x = pos.x(), y = pos.y();
		double h = heading, w = yawRate, speed = Math.max(v, 0.5);
		double ceiling = terrain.elevationAt(x, y) + clearance;
		ceiling = Math.max(ceiling, terrain.elevationAt(x - Math.sin(h) * 40.0, y - Math.cos(h) * 40.0) + clearance - 8.0);
		double hazard = Double.MAX_VALUE;
		double terrainHazard = Double.MAX_VALUE;
		double boundaryHazard = Double.MAX_VALUE;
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
			boolean rockHit = raw > impassableFloor || raw + minClear > Math.max(z0, reachable);
			boolean bndHit = area.distanceToBoundary(bx, by) < 100.0;
			if (terrainHazard == Double.MAX_VALUE && rockHit) {
				terrainHazard = t;
			}
			if (boundaryHazard == Double.MAX_VALUE && bndHit) {
				boundaryHazard = t;
			}
			if (hazard == Double.MAX_VALUE && (rockHit || bndHit)) {
				hazard = t;
			}
			double need = raw + clearance - 0.8 * Math.max(0.0, t - 12.0);
			if (need > ceiling) ceiling = need;
		}
		predCeiling = ceiling;
		predHazardTime = hazard;
		predTerrainHazardTime = terrainHazard;
		predBoundaryHazardTime = boundaryHazard;
	}

	/**
	 * Verifies 3D stern ROCK clearance behind the submarine before ANY astern reverse command is
	 * allowed (does NOT check distanceToBoundary so boundary braking works in open water while never
	 * reversing stern-first into a cliff!).
	 */
	private boolean asternRockSafe3D(Vec3 pos, double heading, double pitch, double impassableFloor,
			boolean bridgeTransit) {
		double sx = Math.sin(heading), sy = Math.cos(heading);
		double sternDip = 38.0 * Math.max(0.0, Math.sin(pitch));
		double sternSafeFloor = Math.min(impassableFloor + (bridgeTransit ? 3.0 : 7.0),
				pos.z() - sternDip - (bridgeTransit ? 9.0 : 15.0));
		for (double d = 20.0; d <= 180.0; d += 20.0) {
			double px = pos.x() - sx * d, py = pos.y() - sy * d;
			if (terrain.elevationAt(px, py) > sternSafeFloor) {
				return false;
			}
		}
		return true;
	}

	private boolean rockFreeAhead(Vec3 pos, double heading, double distance, double impassableFloor, double minClear) {
		double sx = Math.sin(heading), sy = Math.cos(heading);
		double tooHigh = Math.max(impassableFloor, pos.z() - minClear);
		for (double d = 25.0; d <= distance; d += 25.0) {
			double px = pos.x() + sx * d, py = pos.y() + sy * d;
			if (terrain.elevationAt(px, py) > tooHigh) {
				return false;
			}
		}
		return true;
	}

	private boolean shallowRockFreeAhead(Vec3 pos, double heading, double distance, double impassableFloor) {
		double sx = Math.sin(heading), sy = Math.cos(heading);
		for (double d = 25.0; d <= distance; d += 25.0) {
			double px = pos.x() + sx * d, py = pos.y() + sy * d;
			if (terrain.elevationAt(px, py) > impassableFloor) {
				return false;
			}
		}
		return true;
	}

	private double fallbackOpenHeading(Vec3 pos, double heading, double threatBearing, double impassableFloor,
			boolean bridgeTransit) {
		double best = heading + Math.PI;
		double bestScore = -1e18;
		for (int i = 0; i < 16; i++) {
			double h = heading + i * (Geo.TWO_PI / 16.0);
			double run = bridgeTransit ? 600.0 : chart.freeRun(pos.x(), pos.y(), h, 900.0);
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
			if (worst > impassableFloor - (bridgeTransit ? 4.0 : 10.0)) score -= 5000.0;
			if (area.distanceToBoundary(pos.x() + sx * 400.0, pos.y() + sy * 400.0) < 350.0) score -= 8000.0;
			if (score > bestScore) {
				bestScore = score;
				best = h;
			}
		}
		return Geo.norm(best);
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
}
