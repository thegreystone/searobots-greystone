package se.hirt.searobots.sub.greystone;

import java.util.Locale;

/**
 * Compact launch mission passed from {@link GreystoneSubmarine} to {@link GreystoneTorpedo}.
 * Carries target kinematics, launcher exclusion track, proximity fuse, lateral spread offset,
 * and up to 5 island-wrap dogleg waypoints.
 */
final class Mission {

	boolean valid;
	double tx, ty, tz, tvx, tvy;
	double uncertainty = 300.0;
	double ox, oy, ovx, ovy;
	double escHeading;
	double fuseRadius = 15.5;
	double spread;
	long launchTick;
	int wpCount;
	final double[] wpX = new double[5];
	final double[] wpY = new double[5];

	String encode() {
		var sb = new StringBuilder(220);
		sb.append(String.format(Locale.ROOT,
				"G1;%.1f;%.1f;%.1f;%.2f;%.2f;%.0f;%.1f;%.1f;%.2f;%.2f;%.3f;%.1f;%.0f;%d;%d",
				tx, ty, tz, tvx, tvy, uncertainty, ox, oy, ovx, ovy, escHeading, fuseRadius, spread, launchTick,
				wpCount));
		for (int i = 0; i < wpCount; i++) {
			sb.append(String.format(Locale.ROOT, ";%.1f;%.1f", wpX[i], wpY[i]));
		}
		return sb.toString();
	}

	static Mission decode(String raw, double fbX, double fbY, double fbZ, double fbHeading) {
		Mission m = new Mission();
		if (raw != null && raw.startsWith("G1;")) {
			String[] p = raw.split(";");
			try {
				if (p.length >= 16) {
					m.tx = Double.parseDouble(p[1]);
					m.ty = Double.parseDouble(p[2]);
					m.tz = Double.parseDouble(p[3]);
					m.tvx = Double.parseDouble(p[4]);
					m.tvy = Double.parseDouble(p[5]);
					m.uncertainty = Double.parseDouble(p[6]);
					m.ox = Double.parseDouble(p[7]);
					m.oy = Double.parseDouble(p[8]);
					m.ovx = Double.parseDouble(p[9]);
					m.ovy = Double.parseDouble(p[10]);
					m.escHeading = Double.parseDouble(p[11]);
					m.fuseRadius = Double.parseDouble(p[12]);
					m.spread = Double.parseDouble(p[13]);
					m.launchTick = Long.parseLong(p[14]);
					int wc = Math.clamp(Integer.parseInt(p[15]), 0, 5);
					int idx = 16;
					for (int i = 0; i < wc && idx + 1 < p.length; i++) {
						m.wpX[i] = Double.parseDouble(p[idx++]);
						m.wpY[i] = Double.parseDouble(p[idx++]);
						m.wpCount++;
					}
					m.valid = Double.isFinite(m.tx) && Double.isFinite(m.ty) && Double.isFinite(m.tz);
					if (m.valid) return m;
				}
			} catch (RuntimeException ignored) {
				// fall through to safe fallback
			}
		}
		m.tx = fbX + Math.sin(fbHeading) * 1600.0;
		m.ty = fbY + Math.cos(fbHeading) * 1600.0;
		m.tz = fbZ;
		m.ox = fbX;
		m.oy = fbY;
		m.escHeading = Geo.norm(fbHeading + Math.PI);
		m.uncertainty = 600.0;
		m.valid = true;
		return m;
	}
}
