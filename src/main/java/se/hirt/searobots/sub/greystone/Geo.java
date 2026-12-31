package se.hirt.searobots.sub.greystone;

import se.hirt.searobots.api.TerrainMap;
import se.hirt.searobots.api.ThermalLayer;
import se.hirt.searobots.api.Vec3;
import se.hirt.searobots.api.VehicleConfig;

import java.util.List;

/**
 * Core geometry, acoustics, and hydrodynamic math mirroring the exact SeaRobots 0.1.3 physics.
 */
final class Geo {

	static final double TWO_PI = 2.0 * Math.PI;
	static final double WATER_DENSITY = 1025.0;

	// Submarine hydrodynamics (VehicleConfig.submarine())
	static final double SUB_TAU = 30.0;
	static final double SUB_STALL = Math.toRadians(25.0);
	static final double SUB_CL_MAX = 2.0 * Math.PI * SUB_STALL;
	static final double SUB_CL_PER_UNIT = 2.0 * Math.PI * (Math.PI / 4.0);
	static final double SUB_MAX_RUDDER = SUB_STALL / (Math.PI / 4.0); // ~0.5556
	static final double SUB_MAX_SPEED = 15.0;

	// Torpedo hydrodynamics (VehicleConfig.torpedo())
	static final double TORP_YAW_TAU = 10.0;
	static final double TORP_PITCH_TAU = 6.0;
	static final double TORP_STALL = Math.toRadians(30.0);
	static final double TORP_CL_PEAK = 2.0 * Math.PI * Math.sin(TORP_STALL); // pi
	static final double TORP_MAX_FIN = TORP_STALL / (Math.PI / 4.0); // ~0.6667
	static final double TORP_MAX_SPEED = 23.0;
	static final double TORP_FUEL_SECONDS = 240.0;
	/**
	 * Powered endurance of our own torpedoes. On SeaRobots 0.1.5 fuel burns only on ticks with a
	 * positive throttle command, so resting the motor every third tick stretches 240 s to 360 s.
	 */
	static final double OWN_TORP_FUEL_SECONDS = 360.0;

	private static final VehicleConfig SUB_CFG = VehicleConfig.submarine();

	private Geo() {
	}

	static double clamp(double v, double lo, double hi) {
		return v < lo ? lo : (v > hi ? hi : v);
	}

	static double sq(double v) {
		return v * v;
	}

	/** Normalizes angle to [0, 2*pi). */
	static double norm(double a) {
		double r = a % TWO_PI;
		return r < 0 ? r + TWO_PI : r;
	}

	/** Wraps signed angle to [-pi, pi]. */
	static double wrap(double a) {
		double r = a % TWO_PI;
		if (r > Math.PI) r -= TWO_PI;
		if (r < -Math.PI) r += TWO_PI;
		return r;
	}

	/** Signed shortest turn angle from {@code from} to {@code to} in [-pi, pi]. */
	static double angleDiff(double from, double to) {
		return wrap(to - from);
	}

	/** Compass bearing (0 = +Y North, clockwise) from (x0,y0) to (x1,y1). */
	static double bearing(double x0, double y0, double x1, double y1) {
		return norm(Math.atan2(x1 - x0, y1 - y0));
	}

	static double dist(double x0, double y0, double x1, double y1) {
		return Math.hypot(x1 - x0, y1 - y0);
	}

	static double dist3(double x0, double y0, double z0, double x1, double y1, double z1) {
		double dx = x1 - x0, dy = y1 - y0, dz = z1 - z0;
		return Math.sqrt(dx * dx + dy * dy + dz * dz);
	}

	static double cavitationSpeed(double z) {
		return SUB_CFG.baseCavitationSpeed() + Math.max(0.0, -z) * SUB_CFG.cavitationDepthFactor();
	}

	static double subTopSpeed(double hpRatio) {
		double r = clamp(hpRatio, 0.0, 1.0);
		return SUB_MAX_SPEED * Math.sqrt(0.3 + 0.7 * r * r);
	}

	static double subMaxYawRate(double speed, double hpRatio) {
		double r = clamp(hpRatio, 0.0, 1.0);
		double cf = 0.4 + 0.6 * r * r;
		double v2 = speed * speed;
		return 92250.0 * v2 * cf / (5.625e7 * (1.0 + 0.05 * v2)) * SUB_CL_MAX;
	}

	/**
	 * Exact turn rate that can still be braked to zero within {@code angle} under first-order lag
	 * {@code tau} with opposite authority {@code wDec}.
	 */
	static double stopRate(double angle, double wDec, double tau) {
		if (angle <= 0.0 || wDec < 1e-6) {
			return 0.0;
		}
		double c = angle / (tau * wDec);
		double x = Math.sqrt(2.0 * c) + c / 3.0;
		for (int i = 0; i < 3; i++) {
			if (x < 1e-9) break;
			x -= (x - Math.log1p(x) - c) * (1.0 + x) / x;
		}
		return Math.max(0.0, x) * wDec;
	}

	/**
	 * Exact 2D intercept time for pursuer at water speed {@code speed} catching a target at
	 * relative position (rx, ry) moving at relative velocity (vx, vy).
	 */
	static double interceptTime2D(double rx, double ry, double vx, double vy, double speed) {
		double v = Math.max(speed, 4.0);
		double a = vx * vx + vy * vy - v * v;
		double b = 2.0 * (rx * vx + ry * vy);
		double c = rx * rx + ry * ry;
		if (Math.abs(a) < 1e-6) {
			return b < -1e-6 ? -c / b : Math.sqrt(c) / v;
		}
		double disc = b * b - 4.0 * a * c;
		if (disc < 0.0) {
			return Math.sqrt(c) / v;
		}
		double sqD = Math.sqrt(disc);
		double t1 = (-b - sqD) / (2.0 * a);
		double t2 = (-b + sqD) / (2.0 * a);
		double t = (t1 > 0.0 && t2 > 0.0) ? Math.min(t1, t2) : (t1 > 0.0 ? t1 : t2);
		return t > 0.0 ? Math.min(t, 300.0) : Math.sqrt(c) / v;
	}

	/**
	 * 3D current-compensated intercept point (water-frame aim point).
	 */
	static Vec3 solveIntercept3D(double ox, double oy, double oz, double curX, double curY, double ownSpeed,
			double tx, double ty, double tz, double tvx, double tvy, double tvz, double maxLeadSeconds) {
		double rvx = tvx - curX;
		double rvy = tvy - curY;
		double rvz = tvz;
		double dx = tx - ox, dy = ty - oy, dz = tz - oz;
		double v = Math.max(ownSpeed, 4.0);
		double a = rvx * rvx + rvy * rvy + rvz * rvz - v * v;
		double b = 2.0 * (dx * rvx + dy * rvy + dz * rvz);
		double c = dx * dx + dy * dy + dz * dz;
		double tGo;
		if (Math.abs(a) < 1e-6) {
			tGo = b < -1e-6 ? -c / b : Math.sqrt(c) / v;
		} else {
			double disc = b * b - 4.0 * a * c;
			if (disc < 0.0) {
				tGo = Math.sqrt(c) / v;
			} else {
				double sqD = Math.sqrt(disc);
				double t1 = (-b - sqD) / (2.0 * a);
				double t2 = (-b + sqD) / (2.0 * a);
				if (t1 > 0.0 && t2 > 0.0) tGo = Math.min(t1, t2);
				else if (t1 > 0.0) tGo = t1;
				else if (t2 > 0.0) tGo = t2;
				else tGo = Math.sqrt(c) / v;
			}
		}
		tGo = clamp(tGo, 0.0, maxLeadSeconds);
		return new Vec3(tx + rvx * tGo, ty + rvy * tGo, tz + rvz * tGo);
	}

	/** Time of closest approach (seconds >= 0) given relative position r and relative velocity w. */
	static double timeOfClosestApproach(double rx, double ry, double rz, double wx, double wy, double wz) {
		double w2 = wx * wx + wy * wy + wz * wz;
		if (w2 < 1e-6) return 0.0;
		return Math.max(0.0, -(rx * wx + ry * wy + rz * wz) / w2);
	}

	/** Approximate distance from relative point (rx,ry,rz) to submarine hull ellipsoid (37.5 x 6 x 5 m). */
	static double approxHullDistance(double rx, double ry, double rz, double tvx, double tvy) {
		double sp = Math.hypot(tvx, tvy);
		double along, across;
		if (sp > 0.5) {
			double ux = tvx / sp, uy = tvy / sp;
			along = rx * ux + ry * uy;
			across = rx * uy - ry * ux;
		} else {
			along = 0.0;
			across = Math.hypot(rx, ry);
		}
		double k = Math.sqrt(sq(along / 37.5) + sq(across / 6.0) + sq(rz / 5.0));
		double len = Math.sqrt(along * along + across * across + rz * rz);
		return k <= 1.0 ? 0.0 : len * (1.0 - 1.0 / k);
	}

	/**
	 * One-way terrain acoustic occlusion in dB along the 3D segment, matching SonarModel.
	 * Uses a slightly coarser step for fast tactical checks while preserving accuracy.
	 */
	static double terrainOcclusionDb(TerrainMap terrain, double x0, double y0, double z0,
			double x1, double y1, double z1, double stepMeters) {
		double dx = x1 - x0, dy = y1 - y0;
		double d = Math.hypot(dx, dy);
		if (d < 1.0) return 0.0;
		double cell = terrain.getCellSize();
		double step = Math.max(stepMeters, cell * 0.5);
		int samples = Math.max(2, (int) Math.ceil(d / step));
		double scale = (d / samples) / cell;
		double totalDb = 0.0;
		for (int i = 1; i < samples; i++) {
			double f = (double) i / samples;
			double floor = terrain.elevationAt(x0 + dx * f, y0 + dy * f);
			double lineZ = z0 + (z1 - z0) * f;
			if (floor > lineZ) {
				if (floor >= 0.0) {
					totalDb += 30.0 * scale;
				} else {
					totalDb += 15.0 * Math.min((floor - lineZ) / 50.0, 1.0) * scale;
				}
			}
		}
		return totalDb;
	}

	/** Deepest thermocline bottom depth, or NaN if none. */
	static double deepestThermoclineBottom(List<ThermalLayer> layers) {
		if (layers == null || layers.isEmpty()) return Double.NaN;
		double deepest = Double.POSITIVE_INFINITY;
		for (var l : layers) {
			if (l.bottom() < deepest) deepest = l.bottom();
		}
		return deepest;
	}

	/** Estimated own radiated source level (dB) matching SubmarinePhysics. */
	static double ownSourceLevelDb(double speed, double z, boolean clutch, double actualThrottle, double hpRatio) {
		double v = Math.abs(speed);
		double sl = 90.0 + 2.0 * v;
		if (!clutch && actualThrottle <= 0.001) {
			sl -= 15.0;
		}
		double cav = cavitationSpeed(z);
		if (v > cav) {
			sl += 15.0 * Math.min((v - cav) / cav, 1.0);
		}
		if (actualThrottle < -0.1) {
			sl += 12.0 * Math.abs(actualThrottle);
		}
		if (z > -50.0) {
			sl += 5.0 * (1.0 + z / 50.0);
		}
		sl += (1.0 - clamp(hpRatio, 0.0, 1.0)) * 10.0;
		return sl;
	}
}
