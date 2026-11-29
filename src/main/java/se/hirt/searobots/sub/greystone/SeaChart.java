package se.hirt.searobots.sub.greystone;

import se.hirt.searobots.api.BattleArea;
import se.hirt.searobots.api.TerrainMap;

/**
 * Tactical terrain atlas built once in {@code onMatchStart}.
 * <p>
 * Maintains both submarine navigable water (100m dilated grid, sea room, connected components)
 * AND torpedo navigable water (islands &amp; shallow reefs only), plus precomputed distance to hard
 * acoustic/physical cover so Greystone always knows where to put rock between itself and threats,
 * and can route dogleg torpedoes cleanly around islands.
 */
final class SeaChart {

	static final double CELL = 100.0;
	static final double SUB_HARD_FLOOR = -58.0;
	static final double SUB_CLIFF_FLOOR = -48.0;
	static final double SUB_SHALLOW_FLOOR = -82.0;
	static final double SUB_COMFORT_FLOOR = -185.0;
	static final double TORP_BLOCK_FLOOR = -10.0;
	static final double ENEMY_TORP_BLOCK_FLOOR = -4.0;
	static final double COVER_FLOOR = -8.0;
	static final double BOUNDARY_BLOCK = 300.0;
	static final double BOUNDARY_SOFT = 900.0;
	static final double TIGHT_ROOM = 620.0;

	final TerrainMap terrain;
	final BattleArea area;
	final int n;
	final double origin;

	final float[] ownFloor;
	final float[] dilatedFloor;
	final float[] subCost; // 0 = impassable for submarine
	final boolean[] torpPassable; // true = comfortably passable for own dogleg torpedo
	final boolean[] enemyTorpPassable; // true = passable for hostile torpedo (blocked only by solid islands)
	final boolean[] hardCover; // true = true surface/awash island blocker
	final float[] room; // distance (m) to nearest sub shoal or boundary
	final float[] coverDist; // distance (m) to nearest hard cover island/reef
	final int[] region; // connected component id of sub passable water
	final boolean hasHardCover;

	// Reusable A* buffers
	private final float[] g;
	private final int[] parent;
	private final int[] stamp;
	private final int[] heap;
	private final float[] heapKey;
	private final int[] rawPath;
	private int heapSize;
	private int searchId;

	// Planned submarine route
	final double[] routeX = new double[64];
	final double[] routeY = new double[64];
	int routeLength;

	// Planned torpedo dogleg waypoints
	final double[] torpWpX = new double[8];
	final double[] torpWpY = new double[8];
	int torpWpCount;

	SeaChart(TerrainMap terrain, BattleArea area) {
		this.terrain = terrain;
		this.area = area;
		double extent = area.extent();
		this.n = (int) Math.ceil(2.0 * extent / CELL) + 1;
		this.origin = -(n - 1) * CELL / 2.0;
		int total = n * n;
		ownFloor = new float[total];
		dilatedFloor = new float[total];
		subCost = new float[total];
		torpPassable = new boolean[total];
		enemyTorpPassable = new boolean[total];
		hardCover = new boolean[total];
		room = new float[total];
		coverDist = new float[total];
		region = new int[total];

		g = new float[total];
		parent = new int[total];
		stamp = new int[total];
		heap = new int[total * 4 + 32];
		heapKey = new float[total * 4 + 32];
		rawPath = new int[total];

		hasHardCover = build();
	}

	private boolean build() {
		double half = CELL * 0.5;
		double step = 20.0;
		boolean anyCover = false;

		for (int r = 0; r < n; r++) {
			double cy = origin + r * CELL;
			for (int c = 0; c < n; c++) {
				double cx = origin + c * CELL;
				double max = -1e9;
				for (double oy = -half; oy <= half + 1e-6; oy += step) {
					for (double ox = -half; ox <= half + 1e-6; ox += step) {
						double e = terrain.elevationAt(cx + ox, cy + oy);
						if (e > max) max = e;
					}
				}
				int i = r * n + c;
				ownFloor[i] = (float) max;
				double edge = area.distanceToBoundary(cx, cy);
				torpPassable[i] = (max <= TORP_BLOCK_FLOOR) && (edge >= 60.0);
				enemyTorpPassable[i] = (max <= ENEMY_TORP_BLOCK_FLOOR) && (edge >= 60.0);
				if (max > COVER_FLOOR && edge > 350.0) {
					hardCover[i] = true;
					anyCover = true;
				}
			}
		}

		// 3x3 dilation for conservative submarine floor
		for (int r = 0; r < n; r++) {
			for (int c = 0; c < n; c++) {
				float max = -1e9f;
				for (int dr = -1; dr <= 1; dr++) {
					int rr = r + dr;
					if (rr < 0 || rr >= n) continue;
					for (int dc = -1; dc <= 1; dc++) {
						int cc = c + dc;
						if (cc < 0 || cc >= n) continue;
						float e = ownFloor[rr * n + cc];
						if (e > max) max = e;
					}
				}
				dilatedFloor[r * n + c] = max;
			}
		}

		// Submarine traversal costs: keep -56m..-82m saddles PASSABLE (high cost) so narrow passes
		// never trap us in an isolated basin, while strongly preferring deep water (< -82m)!
		for (int r = 0; r < n; r++) {
			double cy = origin + r * CELL;
			for (int c = 0; c < n; c++) {
				double cx = origin + c * CELL;
				int i = r * n + c;
				double edge = area.distanceToBoundary(cx, cy);
				float own = ownFloor[i];
				float crossMax = own;
				if (c > 0) crossMax = Math.max(crossMax, ownFloor[i - 1]);
				if (c < n - 1) crossMax = Math.max(crossMax, ownFloor[i + 1]);
				if (r > 0) crossMax = Math.max(crossMax, ownFloor[i - n]);
				if (r < n - 1) crossMax = Math.max(crossMax, ownFloor[i + n]);
				if (edge < BOUNDARY_BLOCK || own > SUB_HARD_FLOOR || crossMax > SUB_CLIFF_FLOOR) {
					subCost[i] = 0f;
					continue;
				}
				float ceil = dilatedFloor[i];
				double k = 1.0;
				if (ceil > SUB_SHALLOW_FLOOR) {
					double f = Geo.clamp((ceil - SUB_SHALLOW_FLOOR) / (SUB_CLIFF_FLOOR - SUB_SHALLOW_FLOOR), 0.0, 1.0);
					k = 5.5 + 7.5 * f;
				} else if (ceil > SUB_COMFORT_FLOOR) {
					double f = (ceil - SUB_COMFORT_FLOOR) / (SUB_SHALLOW_FLOOR - SUB_COMFORT_FLOOR);
					k += 3.0 * f * f;
				}
				if (edge < BOUNDARY_SOFT) {
					double f = (BOUNDARY_SOFT - edge) / (BOUNDARY_SOFT - BOUNDARY_BLOCK);
					k += 2.0 * f;
				}
				subCost[i] = (float) k;
			}
		}

		// Chamfer transform for sea room AND true physical hard cover distance (islands/reefs > -8m)
		float far = 1e6f;
		for (int r = 0; r < n; r++) {
			for (int c = 0; c < n; c++) {
				int i = r * n + c;
				boolean hazard = ownFloor[i] > -64.0 || area.distanceToBoundary(cellX(c), cellY(r)) < 0;
				room[i] = hazard ? 0f : far;
				coverDist[i] = hardCover[i] ? 0f : far;
			}
		}
		chamferTransform(room);
		chamferTransform(coverDist);

		// Cap sea room by exact battle area boundary distance & add tight-water penalty
		for (int r = 0; r < n; r++) {
			double cy = cellY(r);
			for (int c = 0; c < n; c++) {
				int i = r * n + c;
				double edge = Math.max(0.0, area.distanceToBoundary(cellX(c), cy));
				if (edge < room[i]) room[i] = (float) edge;
				if (subCost[i] > 0f && room[i] < TIGHT_ROOM) {
					double f = 1.0 - room[i] / TIGHT_ROOM;
					subCost[i] += (float) (1.2 * f * f);
				}
			}
		}

		// Label 8-connected submarine water regions
		int nextRegion = 0;
		for (int i = 0; i < n * n; i++) {
			if (subCost[i] == 0f || region[i] != 0) continue;
			nextRegion++;
			int head = 0, tail = 0;
			rawPath[tail++] = i;
			region[i] = nextRegion;
			while (head < tail) {
				int cur = rawPath[head++];
				int cc = cur % n, cr = cur / n;
				for (int dr = -1; dr <= 1; dr++) {
					int nr = cr + dr;
					if (nr < 0 || nr >= n) continue;
					for (int dc = -1; dc <= 1; dc++) {
						int nc = cc + dc;
						if (nc < 0 || nc >= n) continue;
						int ni = nr * n + nc;
						if (subCost[ni] > 0f && region[ni] == 0) {
							region[ni] = nextRegion;
							rawPath[tail++] = ni;
						}
					}
				}
			}
		}
		return anyCover;
	}

	private void chamferTransform(float[] dist) {
		float s = (float) CELL;
		float d = (float) (CELL * 1.41421356);
		for (int r = 0; r < n; r++) {
			for (int c = 0; c < n; c++) {
				int i = r * n + c;
				float v = dist[i];
				if (c > 0) v = Math.min(v, dist[i - 1] + s);
				if (r > 0) {
					v = Math.min(v, dist[i - n] + s);
					if (c > 0) v = Math.min(v, dist[i - n - 1] + d);
					if (c < n - 1) v = Math.min(v, dist[i - n + 1] + d);
				}
				dist[i] = v;
			}
		}
		for (int r = n - 1; r >= 0; r--) {
			for (int c = n - 1; c >= 0; c--) {
				int i = r * n + c;
				float v = dist[i];
				if (c < n - 1) v = Math.min(v, dist[i + 1] + s);
				if (r < n - 1) {
					v = Math.min(v, dist[i + n] + s);
					if (c < n - 1) v = Math.min(v, dist[i + n + 1] + d);
					if (c > 0) v = Math.min(v, dist[i + n - 1] + d);
				}
				dist[i] = v;
			}
		}
	}

	// ── Grid queries ─────────────────────────────────────────────────

	int col(double x) {
		return (int) Math.round((x - origin) / CELL);
	}

	int row(double y) {
		return (int) Math.round((y - origin) / CELL);
	}

	double cellX(int c) {
		return origin + c * CELL;
	}

	double cellY(int r) {
		return origin + r * CELL;
	}

	boolean inGrid(int c, int r) {
		return c >= 0 && c < n && r >= 0 && r < n;
	}

	boolean passable(double x, double y) {
		int c = col(x), r = row(y);
		return inGrid(c, r) && subCost[r * n + c] > 0f;
	}

	boolean deepPassable(double x, double y) {
		int c = col(x), r = row(y);
		if (!inGrid(c, r)) return false;
		float k = subCost[r * n + c];
		return k > 0f && k < 5.2f;
	}

	float costAt(double x, double y) {
		int c = col(x), r = row(y);
		return inGrid(c, r) ? subCost[r * n + c] : 0f;
	}

	double roomAt(double x, double y) {
		int c = col(x), r = row(y);
		return inGrid(c, r) ? room[r * n + c] : 0.0;
	}

	double coverDistAt(double x, double y) {
		int c = col(x), r = row(y);
		return inGrid(c, r) ? coverDist[r * n + c] : 1e6;
	}

	double ceilingAt(double x, double y) {
		int c = col(x), r = row(y);
		return inGrid(c, r) ? dilatedFloor[r * n + c] : 0.0;
	}

	double ownFloorAt(double x, double y) {
		int c = col(x), r = row(y);
		return inGrid(c, r) ? ownFloor[r * n + c] : 0.0;
	}

	int regionAt(double x, double y) {
		int c = col(x), r = row(y);
		return inGrid(c, r) ? region[r * n + c] : 0;
	}

	boolean connected(double x0, double y0, double x1, double y1) {
		int a = regionAt(x0, y0);
		return a != 0 && a == regionAt(x1, y1);
	}

	double freeRun(double x, double y, double heading, double maxDist) {
		boolean requireDeep = deepPassable(x, y);
		double sx = Math.sin(heading), sy = Math.cos(heading);
		double step = CELL * 0.5;
		for (double d = step; d <= maxDist; d += step) {
			double px = x + sx * d, py = y + sy * d;
			if (requireDeep ? !deepPassable(px, py) : !passable(px, py)) {
				return d - step;
			}
		}
		return maxDist;
	}

	/** Free run counting ANY navigable water (including -56m..-82m saddles) for honest enemy escape sims. */
	double anyFreeRun(double x, double y, double heading, double maxDist) {
		double sx = Math.sin(heading), sy = Math.cos(heading);
		double step = CELL * 0.5;
		for (double d = step; d <= maxDist; d += step) {
			if (!passable(x + sx * d, y + sy * d)) {
				return d - step;
			}
		}
		return maxDist;
	}

	boolean clearLine(double x0, double y0, double x1, double y1, float maxCost) {
		double dx = x1 - x0, dy = y1 - y0;
		double d = Math.hypot(dx, dy);
		int steps = Math.max(1, (int) Math.ceil(d / (CELL * 0.5)));
		for (int i = 0; i <= steps; i++) {
			double t = (double) i / steps;
			float k = costAt(x0 + dx * t, y0 + dy * t);
			if (k == 0f || k > maxCost) return false;
		}
		return true;
	}

	/** True if a torpedo can fly straight without hitting any island/reef shallower than -10m. */
	boolean torpDirectClear(double x0, double y0, double x1, double y1) {
		double dx = x1 - x0, dy = y1 - y0;
		double d = Math.hypot(dx, dy);
		int steps = Math.max(2, (int) Math.ceil(d / 35.0));
		for (int i = 1; i < steps; i++) {
			double t = (double) i / steps;
			if (terrain.elevationAt(x0 + dx * t, y0 + dy * t) > -10.0) {
				return false;
			}
		}
		return true;
	}

	/** True if an island/shoal (> -4.5m) physically blocks straight hostile torpedo flight. */
	boolean blockedBySurfaceIsland(double x0, double y0, double x1, double y1) {
		double dx = x1 - x0, dy = y1 - y0;
		double d = Math.hypot(dx, dy);
		int steps = Math.max(2, (int) Math.ceil(d / 35.0));
		for (int i = 1; i < steps; i++) {
			double t = (double) i / steps;
			if (terrain.elevationAt(x0 + dx * t, y0 + dy * t) > -4.5) {
				return true;
			}
		}
		return false;
	}

	/** True if a straight torpedo line stays clear of islands with generous lateral margin. */
	private boolean torpWideClear(double x0, double y0, double x1, double y1) {
		double dx = x1 - x0, dy = y1 - y0;
		double d = Math.hypot(dx, dy);
		if (d < 1.0) return true;
		double nx = -dy / d * 40.0, ny = dx / d * 40.0;
		int steps = Math.max(2, (int) Math.ceil(d / 45.0));
		for (int i = 1; i < steps; i++) {
			double t = (double) i / steps;
			double px = x0 + dx * t, py = y0 + dy * t;
			if (terrain.elevationAt(px, py) > -14.0
					|| terrain.elevationAt(px + nx, py + ny) > -10.0
					|| terrain.elevationAt(px - nx, py - ny) > -10.0) {
				return false;
			}
		}
		return true;
	}

	int nearestPassable(double x, double y, int wantedRegion) {
		int c0 = Math.clamp(col(x), 0, n - 1), r0 = Math.clamp(row(y), 0, n - 1);
		if (subCost[r0 * n + c0] > 0f && (wantedRegion == 0 || region[r0 * n + c0] == wantedRegion)) {
			return r0 * n + c0;
		}
		for (int rad = 1; rad < n; rad++) {
			int best = -1;
			double bestD = Double.MAX_VALUE;
			for (int dr = -rad; dr <= rad; dr++) {
				for (int dc = -rad; dc <= rad; dc++) {
					if (Math.abs(dr) != rad && Math.abs(dc) != rad) continue;
					int r = r0 + dr, c = c0 + dc;
					if (!inGrid(c, r)) continue;
					int i = r * n + c;
					if (subCost[i] == 0f || (wantedRegion != 0 && region[i] != wantedRegion)) continue;
					double d = Math.hypot(cellX(c) - x, cellY(r) - y) * subCost[i];
					if (d < bestD) {
						bestD = d;
						best = i;
					}
				}
			}
			if (best >= 0) return best;
		}
		return -1;
	}

	int nearestTorpPassable(double x, double y) {
		int c0 = Math.clamp(col(x), 0, n - 1), r0 = Math.clamp(row(y), 0, n - 1);
		if (torpPassable[r0 * n + c0]) return r0 * n + c0;
		for (int rad = 1; rad < 20; rad++) {
			for (int dr = -rad; dr <= rad; dr++) {
				for (int dc = -rad; dc <= rad; dc++) {
					if (Math.abs(dr) != rad && Math.abs(dc) != rad) continue;
					int r = r0 + dr, c = c0 + dc;
					if (inGrid(c, r) && torpPassable[r * n + c]) return r * n + c;
				}
			}
		}
		return -1;
	}

	int nearestEnemyTorpPassable(double x, double y) {
		int c0 = Math.clamp(col(x), 0, n - 1), r0 = Math.clamp(row(y), 0, n - 1);
		if (enemyTorpPassable[r0 * n + c0]) return r0 * n + c0;
		for (int rad = 1; rad < 20; rad++) {
			for (int dr = -rad; dr <= rad; dr++) {
				for (int dc = -rad; dc <= rad; dc++) {
					if (Math.abs(dr) != rad && Math.abs(dc) != rad) continue;
					int r = r0 + dr, c = c0 + dc;
					if (inGrid(c, r) && enemyTorpPassable[r * n + c]) return r * n + c;
				}
			}
		}
		return -1;
	}

	// ── Submarine A* routing ─────────────────────────────────────────

	boolean planSubRoute(double startX, double startY, double goalX, double goalY) {
		routeLength = 0;
		int start = nearestPassable(startX, startY, 0);
		if (start < 0) return false;
		int goal = nearestPassable(goalX, goalY, region[start]);
		if (goal < 0) return false;
		if (start == goal) {
			routeX[0] = cellX(goal % n);
			routeY[0] = cellY(goal / n);
			routeLength = 1;
			return true;
		}
		searchId++;
		heapSize = 0;
		int gc = goal % n, gr = goal / n;
		g[start] = 0f;
		parent[start] = -1;
		stamp[start] = searchId;
		push(start, octile(start % n, start / n, gc, gr));

		boolean found = false;
		while (heapSize > 0) {
			float key = heapKey[0];
			int cur = pop();
			int cc = cur % n, cr = cur / n;
			float gCur = g[cur];
			if (key > gCur + octile(cc, cr, gc, gr) + 1e-3f) continue;
			if (cur == goal) {
				found = true;
				break;
			}
			for (int dr = -1; dr <= 1; dr++) {
				int nr = cr + dr;
				if (nr < 0 || nr >= n) continue;
				for (int dc = -1; dc <= 1; dc++) {
					if (dr == 0 && dc == 0) continue;
					int nc = cc + dc;
					if (nc < 0 || nc >= n) continue;
					int ni = nr * n + nc;
					float k = subCost[ni];
					if (k == 0f) continue;
					float stepLen = (dr != 0 && dc != 0) ? 1.4142f : 1.0f;
					float tent = gCur + stepLen * 0.5f * (k + subCost[cur]);
					if (stamp[ni] != searchId || tent < g[ni]) {
						stamp[ni] = searchId;
						g[ni] = tent;
						parent[ni] = cur;
						push(ni, tent + octile(nc, nr, gc, gr));
					}
				}
			}
		}
		if (!found) return false;

		int len = 0;
		for (int i = goal; i != -1; i = parent[i]) rawPath[len++] = i;

		int anchor = len - 1;
		double ax = passable(startX, startY) ? startX : cellX(rawPath[anchor] % n);
		double ay = passable(startX, startY) ? startY : cellY(rawPath[anchor] % n);
		int out = 0;
		while (anchor > 0 && out < routeX.length - 1) {
			int next = anchor - 1;
			for (int cand = 0; cand < anchor - 1; cand++) {
				int idx = rawPath[cand];
				float lim = Math.max(subCost[idx], costAt(ax, ay)) + 0.6f;
				if (clearLine(ax, ay, cellX(idx % n), cellY(idx / n), lim)) {
					next = cand;
					break;
				}
			}
			int idx = rawPath[next];
			ax = cellX(idx % n);
			ay = cellY(idx / n);
			routeX[out] = ax;
			routeY[out] = ay;
			out++;
			anchor = next;
		}
		if (out == 0) {
			routeX[0] = cellX(goal % n);
			routeY[0] = cellY(goal / n);
			out = 1;
		}
		routeLength = out;
		return true;
	}

	// ── Torpedo island-wrap A* dogleg planner ────────────────────────

	/**
	 * Plans a short, island-clearing dogleg path for a torpedo from (sx,sy) to (tx,ty). Returns
	 * the total path length in meters, or {@code Double.POSITIVE_INFINITY} if unreachable. Populates
	 * {@link #torpWpX}/{@link #torpWpY} with intermediate corner waypoints (excluding target).
	 */
	double planTorpDogleg(double sx, double sy, double tx, double ty) {
		torpWpCount = 0;
		if (torpDirectClear(sx, sy, tx, ty)) {
			return Geo.dist(sx, sy, tx, ty);
		}
		int start = nearestTorpPassable(sx, sy);
		int goal = nearestTorpPassable(tx, ty);
		if (start < 0 || goal < 0) return Double.POSITIVE_INFINITY;

		searchId++;
		heapSize = 0;
		int gc = goal % n, gr = goal / n;
		g[start] = 0f;
		parent[start] = -1;
		stamp[start] = searchId;
		push(start, octile(start % n, start / n, gc, gr));

		boolean found = false;
		while (heapSize > 0) {
			float key = heapKey[0];
			int cur = pop();
			int cc = cur % n, cr = cur / n;
			float gCur = g[cur];
			if (key > gCur + octile(cc, cr, gc, gr) + 1e-3f) continue;
			if (cur == goal) {
				found = true;
				break;
			}
			if (gCur > 56.0f) continue; // > 5600m: beyond torpedo max fuel anyway
			for (int dr = -1; dr <= 1; dr++) {
				int nr = cr + dr;
				if (nr < 0 || nr >= n) continue;
				for (int dc = -1; dc <= 1; dc++) {
					if (dr == 0 && dc == 0) continue;
					int nc = cc + dc;
					if (nc < 0 || nc >= n) continue;
					int ni = nr * n + nc;
					if (!torpPassable[ni]) continue;
					float stepLen = (dr != 0 && dc != 0) ? 1.4142f : 1.0f;
					// Slightly prefer staying 1 cell off beaches so torpedo turns cleanly around corners
					float marginPen = coverDist[ni] < 150f ? 1.25f : 1.0f;
					float tent = gCur + stepLen * marginPen;
					if (stamp[ni] != searchId || tent < g[ni]) {
						stamp[ni] = searchId;
						g[ni] = tent;
						parent[ni] = cur;
						push(ni, tent + octile(nc, nr, gc, gr));
					}
				}
			}
		}
		if (!found) return Double.POSITIVE_INFINITY;

		int len = 0;
		for (int i = goal; i != -1; i = parent[i]) rawPath[len++] = i;

		// String-pull into up to 5 crisp corner waypoints
		double ax = sx, ay = sy;
		int anchor = len - 1;
		double totalDist = 0.0;
		int out = 0;
		while (anchor > 0 && out < 5) {
			int next = anchor - 1;
			for (int cand = 0; cand < anchor - 1; cand++) {
				int idx = rawPath[cand];
				if (torpWideClear(ax, ay, cellX(idx % n), cellY(idx / n))) {
					next = cand;
					break;
				}
			}
			int idx = rawPath[next];
			double nx = cellX(idx % n), ny = cellY(idx / n);
			totalDist += Geo.dist(ax, ay, nx, ny);
			ax = nx;
			ay = ny;
			anchor = next;
			if (anchor > 0) {
				torpWpX[out] = ax;
				torpWpY[out] = ay;
				out++;
			}
		}
		if (anchor > 0) {
			totalDist += Geo.dist(ax, ay, tx, ty);
		}
		torpWpCount = out;
		return totalDist;
	}

	private static float octile(int c, int r, int gc, int gr) {
		int dc = Math.abs(c - gc), dr = Math.abs(r - gr);
		return Math.max(dc, dr) + 0.4142f * Math.min(dc, dr);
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
