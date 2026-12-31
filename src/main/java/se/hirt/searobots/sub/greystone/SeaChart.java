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
	static final int MAX_MAJOR_BASINS = 8;
	static final int MAX_PORTALS_PER_PAIR = 3;

	static final class BasinPortal {
		final int fromRegion;
		final int toRegion;
		final double entryX, entryY;
		final double exitX, exitY;
		final float saddleCost;
		final float bottleneckFloor;
		final float exitFloor;
		final float exitCoverDist;
		final float exitCoverScore;
		final float exitRoom;
		final float baseScore;

		BasinPortal(int fromRegion, int toRegion, double entryX, double entryY, double exitX, double exitY,
				float saddleCost, float bottleneckFloor, float exitFloor, float exitCoverDist,
				float exitCoverScore, float exitRoom, float baseScore) {
			this.fromRegion = fromRegion;
			this.toRegion = toRegion;
			this.entryX = entryX;
			this.entryY = entryY;
			this.exitX = exitX;
			this.exitY = exitY;
			this.saddleCost = saddleCost;
			this.bottleneckFloor = bottleneckFloor;
			this.exitFloor = exitFloor;
			this.exitCoverDist = exitCoverDist;
			this.exitCoverScore = exitCoverScore;
			this.exitRoom = exitRoom;
			this.baseScore = baseScore;
		}
	}

	final TerrainMap terrain;
	final BattleArea area;
	final int n;
	final double origin;

	final float[] ownFloor;
	final float[] dilatedFloor;
	final float[] subCost; // 0 = impassable for submarine
	final boolean[] bridgePassable; // true = cautiously passable (-32m..-58m saddle) for emergency basin crossing
	final boolean[] torpPassable; // true = comfortably passable for own dogleg torpedo
	final boolean[] enemyTorpPassable; // true = passable for hostile torpedo (blocked only by solid islands)
	final boolean[] hardCover; // true = true surface/awash island blocker
	final float[] room; // distance (m) to nearest sub shoal or boundary
	final float[] coverDist; // distance (m) to nearest hard cover island/reef
	final int[] region; // connected component id of sub passable water (1 = largest basin, descending)
	final boolean hasHardCover;

	// Precomputed basin topology & cover-scored inter-basin saddle graph
	int numRegions;
	int totalPassableCells;
	int[] regionCells = new int[1];
	int majorBasinCount;
	boolean hasSeparatedBasins;
	private BasinPortal[][][] portals;
	private int[][] portalCounts;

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
	final double[] routeX = new double[96];
	final double[] routeY = new double[96];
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
		bridgePassable = new boolean[total];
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
				bridgePassable[i] = (edge >= 260.0) && (own <= -26.5f);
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
		analyzeBasins(nextRegion, anyCover);
		return anyCover;
	}

	/**
	 * Precomputes map basin topology at {@code init()}: sorts deep-water components by size,
	 * detects genuine multi-basin separations, and runs multi-source Dijkstra across shallow
	 * saddles to discover up to {@link #MAX_PORTALS_PER_PAIR} spatially distinct crossings per
	 * basin pair — scoring both saddle bottleneck clearance/width AND exit cover in the new basin.
	 */
	private void analyzeBasins(int rawRegions, boolean anyCover) {
		numRegions = rawRegions;
		totalPassableCells = 0;
		majorBasinCount = 0;
		hasSeparatedBasins = false;
		if (rawRegions <= 0) {
			regionCells = new int[1];
			return;
		}

		int total = n * n;
		int[] rawCounts = new int[rawRegions + 1];
		for (int i = 0; i < total; i++) {
			int r = region[i];
			if (r > 0) {
				rawCounts[r]++;
				totalPassableCells++;
			}
		}

		// Sort regions 1..rawRegions descending by area so Major Basins are always 1..majorBasinCount
		int[] order = new int[rawRegions + 1];
		for (int r = 1; r <= rawRegions; r++) order[r] = r;
		for (int i = 2; i <= rawRegions; i++) {
			int keyReg = order[i];
			int keyCnt = rawCounts[keyReg];
			int j = i - 1;
			while (j >= 1 && rawCounts[order[j]] < keyCnt) {
				order[j + 1] = order[j];
				j--;
			}
			order[j + 1] = keyReg;
		}
		int[] remap = new int[rawRegions + 1];
		regionCells = new int[rawRegions + 1];
		for (int newId = 1; newId <= rawRegions; newId++) {
			int oldId = order[newId];
			remap[oldId] = newId;
			regionCells[newId] = rawCounts[oldId];
		}
		for (int i = 0; i < total; i++) {
			if (region[i] > 0) {
				region[i] = remap[region[i]];
			}
		}

		int minMajorCells = Math.max(115, (int) (totalPassableCells * 0.08));
		int limit = Math.min(rawRegions, MAX_MAJOR_BASINS);
		for (int r = 1; r <= limit; r++) {
			if (regionCells[r] >= minMajorCells) {
				majorBasinCount = r;
			} else {
				break;
			}
		}
		hasSeparatedBasins = (majorBasinCount >= 2);
		if (!hasSeparatedBasins) {
			return;
		}

		portals = new BasinPortal[majorBasinCount + 1][majorBasinCount + 1][MAX_PORTALS_PER_PAIR];
		portalCounts = new int[majorBasinCount + 1][majorBasinCount + 1];

		float[] dist = new float[total];
		float[] worstFloor = new float[total];
		float[] destTravel = new float[total];
		int[] entryIdx = new int[total];
		float[] candScores = new float[total];

		for (int fromReg = 1; fromReg <= majorBasinCount; fromReg++) {
			java.util.Arrays.fill(dist, Float.POSITIVE_INFINITY);
			heapSize = 0;

			// Seed multi-source Dijkstra from rim cells of fromReg
			for (int r = 0; r < n; r++) {
				for (int c = 0; c < n; c++) {
					int i = r * n + c;
					if (region[i] != fromReg) continue;
					dist[i] = 0f;
					worstFloor[i] = -200f;
					destTravel[i] = 0f;
					entryIdx[i] = i;
					boolean onRim = false;
					for (int dr = -1; dr <= 1 && !onRim; dr++) {
						int nr = r + dr;
						if (nr < 0 || nr >= n) continue;
						for (int dc = -1; dc <= 1; dc++) {
							int nc = c + dc;
							if (nc >= 0 && nc < n && region[nr * n + nc] != fromReg) {
								onRim = true;
								break;
							}
						}
					}
					if (onRim) {
						push(i, 0f);
					}
				}
			}

			while (heapSize > 0) {
				float dCur = heapKey[0];
				int cur = pop();
				if (dCur > dist[cur] + 1e-3f) continue;
				int curReg = region[cur];
				boolean curInOtherMajor = (curReg >= 1 && curReg <= majorBasinCount && curReg != fromReg);
				int cc = cur % n, cr = cur / n;
				for (int dr = -1; dr <= 1; dr++) {
					int nr = cr + dr;
					if (nr < 0 || nr >= n) continue;
					for (int dc = -1; dc <= 1; dc++) {
						if (dr == 0 && dc == 0) continue;
						int nc = cc + dc;
						if (nc < 0 || nc >= n) continue;
						int ni = nr * n + nc;
						int niReg = region[ni];
						if (niReg == fromReg) continue;
						if (subCost[ni] == 0f && !bridgePassable[ni]) continue;
						if (dr != 0 && dc != 0
								&& (ownFloor[cr * n + nc] > -20.0f || ownFloor[nr * n + cc] > -20.0f)) {
							continue;
						}
						// Do not route through an intermediate Major Basin B to claim a direct A->C portal
						if (curInOtherMajor && niReg != curReg) continue;

						boolean niInOtherMajor = (niReg >= 1 && niReg <= majorBasinCount && niReg != fromReg);
						float stepMetres = (dr != 0 && dc != 0) ? 141.42136f : 100.0f;
						float stepCells = (dr != 0 && dc != 0) ? 1.4142136f : 1.0f;
						float newDestTravel = 0f;
						float stepCost;
						float newWorst;
						if (niInOtherMajor) {
							newDestTravel = curInOtherMajor ? (destTravel[cur] + stepMetres) : stepMetres;
							if (newDestTravel > 950.0f) continue;
							stepCost = stepCells * subCost[ni] * 1.15f;
							newWorst = worstFloor[cur];
						} else {
							stepCost = stepCells * bridgeStepCost(ni);
							newWorst = (subCost[ni] == 0f) ? Math.max(worstFloor[cur], ownFloor[ni]) : worstFloor[cur];
						}
						float tent = dCur + stepCost;
						if (tent < dist[ni]) {
							dist[ni] = tent;
							worstFloor[ni] = newWorst;
							destTravel[ni] = newDestTravel;
							entryIdx[ni] = (curReg == fromReg) ? cur : entryIdx[cur];
							push(ni, tent);
						}
					}
				}
			}

			// Extract up to MAX_PORTALS_PER_PAIR distinct cover-scored portals into each other Major Basin
			for (int toReg = 1; toReg <= majorBasinCount; toReg++) {
				if (toReg == fromReg) continue;
				boolean hasComfortCandidates = false;
				for (int j = 0; j < total; j++) {
					if (region[j] == toReg && Float.isFinite(dist[j])
							&& destTravel[j] >= 160.0f && ownFloor[j] <= -72.0f) {
						hasComfortCandidates = true;
						break;
					}
				}

				int candCount = 0;
				for (int j = 0; j < total; j++) {
					if (region[j] != toReg || !Float.isFinite(dist[j])) continue;
					if (hasComfortCandidates && (destTravel[j] < 160.0f || ownFloor[j] > -72.0f)) continue;
					float covScore = computeExitCoverScore(j, toReg, anyCover);
					double clearMetres = Math.max(0.0, -worstFloor[j] - 26.5);
					double depthBonus = Math.min(85.0, Math.max(0.0, -ownFloor[j] - 70.0) * 0.70);
					double roomBonus = room[j] < 220.0f ? -130.0 : Math.min(75.0, room[j] * 0.08);
					candScores[j] = (float) (-dist[j] + clearMetres * 7.5 + covScore + depthBonus + roomBonus);
					rawPath[candCount++] = j;
				}
				if (candCount == 0) continue;

				int picked = 0;
				float bestScore0 = -1e18f;
				while (picked < MAX_PORTALS_PER_PAIR) {
					int bestJ = -1;
					float bestS = -1e18f;
					for (int k = 0; k < candCount; k++) {
						int j = rawPath[k];
						float s = candScores[j];
						if (s <= bestS) continue;
						double exX = cellX(j % n), exY = cellY(j / n);
						int eIdx = entryIdx[j];
						double enX = cellX(eIdx % n), enY = cellY(eIdx / n);
						boolean distinct = true;
						for (int p = 0; p < picked; p++) {
							BasinPortal prev = portals[fromReg][toReg][p];
							if (Geo.dist(exX, exY, prev.exitX, prev.exitY) < 1350.0
									&& Geo.dist(enX, enY, prev.entryX, prev.entryY) < 1350.0) {
								distinct = false;
								break;
							}
						}
						if (distinct) {
							bestS = s;
							bestJ = j;
						}
					}
					if (bestJ < 0) break;
					if (picked == 0) {
						bestScore0 = bestS;
					} else if (bestS < bestScore0 - 650.0f) {
						break;
					}
					int eIdx = entryIdx[bestJ];
					float covScore = computeExitCoverScore(bestJ, toReg, anyCover);
					portals[fromReg][toReg][picked++] = new BasinPortal(
							fromReg, toReg,
							cellX(eIdx % n), cellY(eIdx / n),
							cellX(bestJ % n), cellY(bestJ / n),
							dist[bestJ], worstFloor[bestJ], ownFloor[bestJ],
							coverDist[bestJ], covScore, room[bestJ], bestS);
				}
				portalCounts[fromReg][toReg] = picked;
			}
		}
	}

	/**
	 * Convex shallow-depth + lateral-rock-proximity traversal cost for shallow inter-basin cells.
	 * Strongly favors wider, deeper passes (-45m..-55m) over razor-thin -27m cracks beside rocks.
	 */
	float bridgeStepCost(int idx) {
		if (subCost[idx] > 0f) return subCost[idx];
		float shallow = Math.max(0f, ownFloor[idx] + 58.0f);
		float lat = Math.max(0f, dilatedFloor[idx] + 24.0f);
		return 40.0f + 1.5f * shallow + 0.20f * shallow * shallow + 5.5f * lat;
	}

	/**
	 * Evaluates tactical cover &amp; defilade quality at candidate exit staging cell {@code j} upon
	 * emerging into destination basin {@code toReg}: rewards nearby hard island bastions (&gt; -8m
	 * torpedo/sonar blockers at 230..1100m standoff) and high submerged ridge shoulders beside a
	 * deep plunge pool.
	 */
	private float computeExitCoverScore(int j, int toReg, boolean anyCover) {
		double hardBonus = 0.0;
		float cDist = coverDist[j];
		if (anyCover && cDist <= 1100.0f && room[j] >= 200.0f) {
			if (cDist >= 230.0f && room[j] >= 260.0f) {
				double fit = 1.0 - Math.min(1.0, Math.abs(cDist - 500.0) / 600.0);
				hardBonus = 95.0 + 100.0 * fit;
			} else {
				hardBonus = 45.0;
			}
		}
		double ridgeBonus = 0.0;
		if (ownFloor[j] <= -95.0f) {
			double jx = cellX(j % n), jy = cellY(j / n);
			int blockedDirs = 0, openDeepDirs = 0;
			double maxRidge = -1e9;
			for (int d = 0; d < 8; d++) {
				double ang = d * (Math.PI * 0.25);
				double sx = Math.sin(ang), sy = Math.cos(ang);
				double r1 = terrain.elevationAt(jx + sx * 320.0, jy + sy * 320.0);
				double r2 = terrain.elevationAt(jx + sx * 580.0, jy + sy * 580.0);
				double hi = Math.max(r1, r2);
				if (hi > -42.0) {
					blockedDirs++;
					if (hi > maxRidge) maxRidge = hi;
				}
				int oc = col(jx + sx * 500.0), or = row(jy + sy * 500.0);
				if (inGrid(oc, or) && region[or * n + oc] == toReg && ownFloor[or * n + oc] <= -95.0f) {
					openDeepDirs++;
				}
			}
			if (blockedDirs >= 2 && openDeepDirs >= 3) {
				ridgeBonus = Math.min(115.0, (-ownFloor[j] + maxRidge) * 0.65);
			}
		}
		return (float) Math.min(230.0, hardBonus + 0.65 * ridgeBonus);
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

	/**
	 * Positive 2-wall corner confinement depth (m) inside a 90-deg rectangular arena corner.
	 */
	double cornerPin(double px, double py) {
		if (area instanceof BattleArea.Rectangular rect) {
			double dx = Math.max(0.0, rect.halfWidth() - Math.abs(px));
			double dy = Math.max(0.0, rect.halfHeight() - Math.abs(py));
			if (dx < 1400.0 && dy < 1400.0) {
				return (1400.0 - dx) * (1400.0 - dy) / 1400.0;
			}
		}
		return 0.0;
	}

	boolean isMajorBasin(int reg) {
		return reg >= 1 && reg <= majorBasinCount;
	}

	double regionShare(int reg) {
		if (reg <= 0 || reg >= regionCells.length || totalPassableCells <= 0) return 0.0;
		return (double) regionCells[reg] / totalPassableCells;
	}

	boolean hasBridgeFrom(int fromReg) {
		if (!hasSeparatedBasins || !isMajorBasin(fromReg)) return false;
		for (int toReg = 1; toReg <= majorBasinCount; toReg++) {
			if (toReg != fromReg && portalCounts[fromReg][toReg] > 0) return true;
		}
		return false;
	}

	int portalCount(int fromReg, int toReg) {
		if (!hasSeparatedBasins || !isMajorBasin(fromReg) || !isMajorBasin(toReg)) return 0;
		return portalCounts[fromReg][toReg];
	}

	BasinPortal portal(int fromReg, int toReg, int idx) {
		return portals[fromReg][toReg][idx];
	}

	/** Nearest Major Basin ID (within 700m) for classifying passive/estimated enemy coordinates. */
	int nearestMajorBasinAt(double x, double y) {
		int r0 = regionAt(x, y);
		if (isMajorBasin(r0)) return r0;
		int c = Math.clamp(col(x), 0, n - 1), r = Math.clamp(row(y), 0, n - 1);
		for (int rad = 1; rad <= 7; rad++) {
			for (int dr = -rad; dr <= rad; dr++) {
				for (int dc = -rad; dc <= rad; dc++) {
					if (Math.abs(dr) != rad && Math.abs(dc) != rad) continue;
					int nr = r + dr, nc = c + dc;
					if (inGrid(nc, nr) && isMajorBasin(region[nr * n + nc])) {
						return region[nr * n + nc];
					}
				}
			}
		}
		return 0;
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

	/**
	 * Emergency inter-basin A* route allowing cautious shallow-saddle crossings ({@code <= -31.5m})
	 * with heavy cost penalty so the submarine crosses the narrowest saddle into an unexplored deep
	 * basin only when minutes pass with zero acoustic contact.
	 */
	boolean planBridgeRoute(double startX, double startY, double goalX, double goalY) {
		routeLength = 0;
		int start = nearestBridgePassable(startX, startY);
		int goal = nearestPassable(goalX, goalY, 0);
		if (start < 0 || goal < 0) return false;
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
			float curCost = bridgeStepCost(cur);
			for (int dr = -1; dr <= 1; dr++) {
				int nr = cr + dr;
				if (nr < 0 || nr >= n) continue;
				for (int dc = -1; dc <= 1; dc++) {
					if (dr == 0 && dc == 0) continue;
					int nc = cc + dc;
					if (nc < 0 || nc >= n) continue;
					int ni = nr * n + nc;
					if (subCost[ni] == 0f && !bridgePassable[ni]) continue;
					if (dr != 0 && dc != 0
							&& (ownFloor[cr * n + nc] > -20.0f || ownFloor[nr * n + cc] > -20.0f)) {
						continue;
					}
					float niCost = bridgeStepCost(ni);
					float stepLen = (dr != 0 && dc != 0) ? 1.4142f : 1.0f;
					float tent = gCur + stepLen * 0.5f * (niCost + curCost);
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
		double ax = cellX(rawPath[anchor] % n);
		double ay = cellY(rawPath[anchor] / n);
		int out = 0;
		while (anchor > 0 && out < routeX.length - 1) {
			int next = anchor - 1;
			boolean anchorDeep = subCost[rawPath[anchor]] > 0f;
			for (int cand = 0; cand < anchor - 1; cand++) {
				int idx = rawPath[cand];
				double tx = cellX(idx % n), ty = cellY(idx / n);
				if (anchorDeep && subCost[idx] > 0f) {
					float lim = Math.max(subCost[idx], Math.max(1.0f, costAt(ax, ay))) + 0.6f;
					if (clearLine(ax, ay, tx, ty, lim)) {
						next = cand;
						break;
					}
				} else if (Geo.dist(ax, ay, tx, ty) <= 600.0) {
					float segMaxFloor = -200f;
					float segMaxDilated = -200f;
					for (int k = cand; k <= anchor; k++) {
						int rk = rawPath[k];
						if (ownFloor[rk] > segMaxFloor) segMaxFloor = ownFloor[rk];
						if (dilatedFloor[rk] > segMaxDilated) segMaxDilated = dilatedFloor[rk];
					}
					double floorLim = Math.min(-26.5, segMaxFloor + 3.0);
					double dilatedLim = segMaxDilated + 4.0;
					if (clearBridgeLine(ax, ay, tx, ty, floorLim, dilatedLim)) {
						next = cand;
						break;
					}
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

	private boolean clearBridgeLine(double x0, double y0, double x1, double y1,
			double maxFloorAllowed, double maxDilatedAllowed) {
		double dx = x1 - x0, dy = y1 - y0;
		double d = Math.hypot(dx, dy);
		int steps = Math.max(1, (int) Math.ceil(d / (CELL * 0.4)));
		for (int i = 0; i <= steps; i++) {
			double t = (double) i / steps;
			double px = x0 + dx * t, py = y0 + dy * t;
			int c = col(px), r = row(py);
			if (!inGrid(c, r)) return false;
			int idx = r * n + c;
			if (subCost[idx] == 0f && !bridgePassable[idx]) return false;
			if (dilatedFloor[idx] > maxDilatedAllowed) return false;
			if (terrain.elevationAt(px, py) > maxFloorAllowed) return false;
		}
		return true;
	}

	private int nearestBridgePassable(double x, double y) {
		int c0 = Math.clamp(col(x), 0, n - 1), r0 = Math.clamp(row(y), 0, n - 1);
		if (subCost[r0 * n + c0] > 0f || bridgePassable[r0 * n + c0]) return r0 * n + c0;
		for (int rad = 1; rad < 25; rad++) {
			for (int dr = -rad; dr <= rad; dr++) {
				for (int dc = -rad; dc <= rad; dc++) {
					if (Math.abs(dr) != rad && Math.abs(dc) != rad) continue;
					int r = r0 + dr, c = c0 + dc;
					if (inGrid(c, r) && (subCost[r * n + c] > 0f || bridgePassable[r * n + c])) {
						return r * n + c;
					}
				}
			}
		}
		return -1;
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
