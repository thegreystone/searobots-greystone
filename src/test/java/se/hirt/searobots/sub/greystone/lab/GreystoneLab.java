package se.hirt.searobots.sub.greystone.lab;

import se.hirt.searobots.api.MatchConfig;
import se.hirt.searobots.api.TerrainMap;
import se.hirt.searobots.api.Vec3;
import se.hirt.searobots.api.VehicleConfig;
import se.hirt.searobots.engine.ControllerLoader;
import se.hirt.searobots.engine.ControllerLoader.ResolvedController;
import se.hirt.searobots.engine.GeneratedWorld;
import se.hirt.searobots.engine.SimulationListener;
import se.hirt.searobots.engine.SimulationLoop;
import se.hirt.searobots.engine.SimulationLoop.ControllerLimits;
import se.hirt.searobots.engine.SubmarineSnapshot;
import se.hirt.searobots.engine.TorpedoSnapshot;
import se.hirt.searobots.engine.WorldGenerator;

import java.io.OutputStream;
import java.io.PrintStream;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.SplittableRandom;
import java.util.TreeMap;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;
import java.util.concurrent.ThreadLocalRandom;

/**
 * Headless simulation and deep post-mortem lab for Greystone.
 * <p>
 * Commands:
 * <pre>
 *   gauntlet [--games 17] [--seed hex] [--threads 16] [--minutes 120] [--targets builtins|spec1,spec2,...]
 *   series   --b &lt;spec&gt; [--a greystone] [--games 17] [--seed hex] [--threads 16] [--verbose]
 *   trace    --b &lt;spec&gt; --seed &lt;hex&gt; [--swap] [--every 10] [--minutes 120]
 *   nav      [--games 16] [--seed hex] [--minutes 30]
 * </pre>
 */
public final class GreystoneLab {

	private static final PrintStream OUT = System.out;
	private static final long GAME_WATCHDOG_NANOS = 240_000_000_000L;

	private static final Map<String, String> ALIASES = new LinkedHashMap<>();
	static {
		ALIASES.put("greystone", "se.hirt.searobots.sub.greystone.GreystoneSubmarine");
		ALIASES.put("gs", "se.hirt.searobots.sub.greystone.GreystoneSubmarine");
	}

	private static final List<String> BUILTINS = List.of("default", "claude", "codex", "gemini");

	private GreystoneLab() {
	}

	public static void main(String[] args) throws Exception {
		if (args.length == 0) {
			OUT.println("Usage: GreystoneLab gauntlet|series|trace|nav [options]");
			return;
		}
		String cmd = args[0];
		String aSpec = "greystone";
		String bSpec = "gemini";
		String targets = "builtins";
		int games = 17;
		Long masterSeed = null;
		int threads = Math.max(2, Math.min(20, Runtime.getRuntime().availableProcessors() - 4));
		int minutes = 120;
		boolean swap = false;
		int every = 10;
		boolean verbose = false;
		boolean limits = true;

		for (int i = 1; i < args.length; i++) {
			switch (args[i]) {
			case "--a" -> aSpec = args[++i];
			case "--b" -> bSpec = args[++i];
			case "--targets" -> targets = args[++i];
			case "--games" -> games = Integer.parseInt(args[++i]);
			case "--seed" -> masterSeed = parseHex(args[++i]);
			case "--threads" -> threads = Integer.parseInt(args[++i]);
			case "--minutes" -> minutes = Integer.parseInt(args[++i]);
			case "--swap" -> swap = true;
			case "--every" -> every = Integer.parseInt(args[++i]);
			case "--verbose" -> verbose = true;
			case "--no-limits" -> limits = false;
			default -> throw new IllegalArgumentException("Unknown argument: " + args[i]);
			}
		}

		// Suppress engine's noisy per-torpedo stdout logs
		System.setOut(new PrintStream(OutputStream.nullOutputStream()));

		long seed = masterSeed != null ? masterSeed : ThreadLocalRandom.current().nextLong();
		ResolvedController ca = resolve(aSpec);

		switch (cmd) {
		case "nav" -> runNav(ca, games, seed, threads, minutes);
		case "trace" -> {
			ResolvedController cb = resolve(bSpec);
			GameResult r = playGame(1, seed, swap, ca, cb, minutes, limits, every, true);
			OUT.println(r.summaryLine());
			if (!r.postMortem.isEmpty()) {
				OUT.print(r.postMortem);
			}
		}
		case "series" -> {
			ResolvedController cb = resolve(bSpec);
			runSeries(ca, cb, games, seed, threads, minutes, limits, verbose, true);
		}
		case "gauntlet" -> {
			List<String> oppList = new ArrayList<>();
			if ("builtins".equalsIgnoreCase(targets) || "all".equalsIgnoreCase(targets)) {
				oppList.addAll(BUILTINS);
			} else {
				for (String part : targets.split(",")) {
					String spec = part.trim();
					if (!spec.isEmpty()) {
						oppList.add(spec);
					}
				}
			}
			OUT.printf(Locale.ROOT, "=== GREYSTONE GAUNTLET (%d games/opponent, masterSeed=%016x, threads=%d) ===%n",
					games, seed, threads);
			var summaries = new ArrayList<SeriesResult>();
			var seedRng = new SplittableRandom(seed);
			for (String opp : oppList) {
				long oppSeed = seedRng.nextLong();
				ResolvedController cb = resolve(opp);
				summaries.add(runSeries(ca, cb, games, oppSeed, threads, minutes, limits, verbose, false));
			}
			printGauntletTable(ca, summaries);
		}
		default -> throw new IllegalArgumentException("Unknown command: " + cmd);
		}
		OUT.flush();
	}

	private static long parseHex(String s) {
		String clean = s.trim();
		if (clean.startsWith("0x") || clean.startsWith("0X")) {
			clean = clean.substring(2);
		}
		return Long.parseUnsignedLong(clean, 16);
	}

	private static ResolvedController resolve(String spec) {
		String mapped = ALIASES.getOrDefault(spec.toLowerCase(Locale.ROOT), spec);
		return ControllerLoader.resolve(mapped);
	}

	// ── Solo navigation stress test ──────────────────────────────────

	private static void runNav(ResolvedController sub, int games, long masterSeed, int threads, int minutes)
			throws Exception {
		var rng = new SplittableRandom(masterSeed);
		long[] seeds = new long[games];
		for (int i = 0; i < games; i++) {
			seeds[i] = rng.nextLong();
		}
		OUT.printf(Locale.ROOT, "SOLO NAV TEST: %s (%d maps, %dm, seed=%016x)%n", sub.displayName(), games, minutes,
				masterSeed);
		int clean = 0;
		try (ExecutorService pool = Executors.newFixedThreadPool(threads)) {
			var futures = new ArrayList<Future<String>>();
			for (int i = 0; i < games; i++) {
				final long s = seeds[i];
				futures.add(pool.submit(() -> {
					MatchConfig cfg = MatchConfig.withDefaults(s).withMatchDurationTicks(minutes * 60 * 50);
					GeneratedWorld world = new WorldGenerator().generate(cfg);
					var sim = new SimulationLoop();
					sim.setSpeedMultiplier(1e9);
					sim.setControllerLimits(ControllerLimits.leagueDefaults());
					int[] hp = {cfg.startingHp()};
					double[] minClear = {1e9};
					double[] minEdge = {1e9};
					sim.run(world, List.of(sub.factory().get()), List.of(VehicleConfig.submarine()),
							new SimulationListener() {
								@Override
								public void onTick(long tick, List<SubmarineSnapshot> subs,
										List<TorpedoSnapshot> torps) {
									var st = subs.getFirst();
									var p = st.pose().position();
									hp[0] = st.hp();
									double clear = p.z() - world.terrain().elevationAt(p.x(), p.y());
									minClear[0] = Math.min(minClear[0], clear);
									minEdge[0] = Math.min(minEdge[0],
											cfg.battleArea().distanceToBoundary(p.x(), p.y()));
								}

								@Override
								public void onMatchEnd() {
								}
							});
					String forf = sim.forfeitReason(0);
					long cpu = sim.controllerCpuNanos(0) / 1_000_000L;
					boolean ok = hp[0] == cfg.startingHp() && forf.isEmpty();
					return String.format(Locale.ROOT, "%s seed=%016x hp=%4d minClear=%5.1f minEdge=%5.0f cpu=%4dms %s",
							ok ? "OK  " : "FAIL", s, hp[0], minClear[0], minEdge[0], cpu, forf);
				}));
			}
			for (var f : futures) {
				String line = f.get();
				if (line.startsWith("OK")) {
					clean++;
				}
				OUT.println("  " + line);
			}
		}
		OUT.printf(Locale.ROOT, "NAV SUMMARY: %d/%d clean (0 damage, 0 forfeits)%n", clean, games);
	}

	// ── Series & Gauntlet ────────────────────────────────────────────

	private record SeriesResult(String oppName, String oppShort, long masterSeed, int wins, int losses, int draws,
			int slow, int forfeits, double avgKillSec, long peakCpuMs, SideTotals aStats, SideTotals bStats) {
	}

	private static SeriesResult runSeries(ResolvedController a, ResolvedController b, int games, long masterSeed,
			int threads, int minutes, boolean limits, boolean verbose, boolean printBreakdown) throws Exception {
		var rng = new SplittableRandom(masterSeed);
		long[] seeds = new long[games];
		for (int i = 0; i < games; i++) {
			seeds[i] = rng.nextLong();
		}
		long t0 = System.currentTimeMillis();
		var results = new ArrayList<GameResult>();
		try (ExecutorService pool = Executors.newFixedThreadPool(threads)) {
			var futures = new ArrayList<Future<GameResult>>(games);
			for (int i = 0; i < games; i++) {
				final int num = i + 1;
				final long s = seeds[i];
				futures.add(pool.submit(() -> playGame(num, s, num % 2 == 0, a, b, minutes, limits, 0, false)));
			}
			for (var f : futures) {
				results.add(f.get());
			}
		}

		int wins = 0, losses = 0, draws = 0, slow = 0, forfeits = 0;
		double killTimeSum = 0;
		long peakCpu = 0;
		var aTot = new SideTotals();
		var bTot = new SideTotals();
		var modeHitStats = new TreeMap<String, int[]>();
		int[] rangeShots = new int[5], rangeHits = new int[5];
		int[] aspectShots = new int[4], aspectHits = new int[4];
		int[] roomShots = new int[4], roomHits = new int[4];

		OUT.printf(Locale.ROOT, "%n--- %s vs %s (%d games, seed=%016x) ---%n", a.displayName(), b.displayName(), games,
				masterSeed);
		for (var g : results) {
			if (g.timedOutWall) {
				slow++;
				OUT.println("  " + g.summaryLine());
				continue;
			}
			if (g.winner == 1) {
				wins++;
				killTimeSum += g.ticks / 50.0;
			} else if (g.winner == -1) {
				losses++;
			} else {
				draws++;
			}
			if (g.sideA.forfeit != null) {
				forfeits++;
			}
			peakCpu = Math.max(peakCpu, g.sideA.cpuMs);
			aTot.add(g.sideA);
			bTot.add(g.sideB);

			for (var ev : g.enemyTorpEvents) {
				int rb = ev.launchRange < 2200 ? 0 : (ev.launchRange < 2800 ? 1 : (ev.launchRange < 3400 ? 2 : (ev.launchRange < 4000 ? 3 : 4)));
				rangeShots[rb]++;
				if (ev.hit) rangeHits[rb]++;
				int ab = ev.aspectDeg < 45 ? 0 : (ev.aspectDeg < 90 ? 1 : (ev.aspectDeg < 135 ? 2 : 3));
				aspectShots[ab]++;
				if (ev.hit) aspectHits[ab]++;
				int sb = ev.seaRoom < 400 ? 0 : (ev.seaRoom < 800 ? 1 : (ev.seaRoom < 1300 ? 2 : 3));
				roomShots[sb]++;
				if (ev.hit) roomHits[sb]++;
				String mKey = ev.statusAtLaunch.split(" ")[0];
				int[] ms = modeHitStats.computeIfAbsent(mKey, k -> new int[2]);
				ms[0]++;
				if (ev.hit) ms[1]++;
			}

			if (verbose || g.winner <= 0) {
				OUT.println("  " + g.summaryLine());
				if (g.winner <= 0 && !g.postMortem.isEmpty()) {
					OUT.print(g.postMortem);
				}
			}
		}

		int validGames = Math.max(1, wins + losses + draws);
		double winPct = 100.0 * wins / validGames;
		double avgKill = wins > 0 ? killTimeSum / wins : 0;
		double wallSec = (System.currentTimeMillis() - t0) / 1000.0;
		OUT.printf(Locale.ROOT,
				"RESULT %s vs %s: %d-%d-%d (W-L-D, %.1f%%) avgKill=%.0fs peakCPU=%dms forf=%d wall=%.1fs%n",
				a.displayName(), b.displayName(), wins, losses, draws, winPct, avgKill, peakCpu, forfeits, wallSec);
		OUT.printf(Locale.ROOT, "  %-10s %s%n", a.shortName(), aTot);
		OUT.printf(Locale.ROOT, "  %-10s %s%n", b.shortName(), bTot);

		if (printBreakdown || losses > 0) {
			OUT.printf(Locale.ROOT,
					"  Hits taken by range:   <2.2k:%d/%d  2.2-2.8k:%d/%d  2.8-3.4k:%d/%d  3.4-4k:%d/%d  >4k:%d/%d%n",
					rangeHits[0], rangeShots[0], rangeHits[1], rangeShots[1], rangeHits[2], rangeShots[2],
					rangeHits[3], rangeShots[3], rangeHits[4], rangeShots[4]);
			OUT.printf(Locale.ROOT,
					"  Hits taken by aspect:  0-45:%d/%d  45-90:%d/%d  90-135:%d/%d  135-180:%d/%d%n",
					aspectHits[0], aspectShots[0], aspectHits[1], aspectShots[1], aspectHits[2], aspectShots[2],
					aspectHits[3], aspectShots[3]);
			OUT.printf(Locale.ROOT,
					"  Hits taken by seaRoom: <400:%d/%d  400-800:%d/%d  800-1300:%d/%d  >1300:%d/%d%n",
					roomHits[0], roomShots[0], roomHits[1], roomShots[1], roomHits[2], roomShots[2],
					roomHits[3], roomShots[3]);
			var msb = new StringBuilder("  Hits taken by mode:   ");
			for (var e : modeHitStats.entrySet()) {
				msb.append(String.format(Locale.ROOT, " %s:%d/%d", e.getKey(), e.getValue()[1], e.getValue()[0]));
			}
			OUT.println(msb);
		}
		OUT.flush();
		return new SeriesResult(b.displayName(), b.shortName(), masterSeed, wins, losses, draws, slow, forfeits,
				avgKill, peakCpu, aTot, bTot);
	}

	private static void printGauntletTable(ResolvedController a, List<SeriesResult> results) {
		OUT.println();
		OUT.println("=".repeat(104));
		OUT.printf(Locale.ROOT, "GAUNTLET SCOREBOARD: %s%n", a.displayName());
		OUT.println("=".repeat(104));
		OUT.printf(Locale.ROOT, "%-16s %4s %4s %4s %6s %7s %8s %11s %11s %6s %16s%n",
				"Opponent", "W", "L", "D", "Win%", "KillT", "PeakCPU", "Our Hit/Fir", "Opp Hit/Fir", "Forf", "SeriesSeed");
		OUT.println("-".repeat(104));
		int tw = 0, tl = 0, td = 0, tf = 0;
		for (var r : results) {
			int n = Math.max(1, r.wins + r.losses + r.draws);
			OUT.printf(Locale.ROOT, "%-16s %4d %4d %4d %5.1f%% %6.0fs %6dms %5d/%-5d %5d/%-5d %6d %016x%n",
					r.oppName, r.wins, r.losses, r.draws, 100.0 * r.wins / n, r.avgKillSec, r.peakCpuMs,
					r.aStats.hits, r.aStats.fired, r.bStats.hits, r.bStats.fired, r.forfeits, r.masterSeed);
			tw += r.wins;
			tl += r.losses;
			td += r.draws;
			tf += r.forfeits;
		}
		int tn = Math.max(1, tw + tl + td);
		OUT.println("-".repeat(104));
		OUT.printf(Locale.ROOT, "%-16s %4d %4d %4d %5.1f%%  (Net: %+d, Forfeits: %d)%n",
				"TOTAL", tw, tl, td, 100.0 * tw / tn, tw - tl, tf);
		OUT.println("=".repeat(104));
	}

	// ── Single Game Execution & Post-Mortem Diagnostics ──────────────

	private static final class SideStats {
		int fired, hits, terrainCrashes, selfHits, otherDamage, hp;
		double hitRangeSum, missRangeSum;
		int missCount;
		boolean dead;
		String forfeit;
		long cpuMs;
	}

	private static final class SideTotals {
		int fired, hits, terrainCrashes, selfHits, otherDamage, deaths, forfeits;
		double hitRangeSum, missRangeSum;
		int missCount;

		void add(SideStats s) {
			fired += s.fired;
			hits += s.hits;
			terrainCrashes += s.terrainCrashes;
			selfHits += s.selfHits;
			otherDamage += s.otherDamage;
			hitRangeSum += s.hitRangeSum;
			missRangeSum += s.missRangeSum;
			missCount += s.missCount;
			if (s.dead) deaths++;
			if (s.forfeit != null) forfeits++;
		}

		@Override
		public String toString() {
			double hitPct = fired > 0 ? 100.0 * hits / fired : 0;
			double avgHit = hits > 0 ? hitRangeSum / hits : 0;
			double avgMiss = missCount > 0 ? missRangeSum / missCount : 0;
			return String.format(Locale.ROOT,
					"fired=%d hits=%d (%.0f%%) terrCrash=%d selfHit=%d hitR=%.0f missR=%.0f nonTorpDmg=%d",
					fired, hits, hitPct, terrainCrashes, selfHits, avgHit, avgMiss, otherDamage);
		}
	}

	private record EnemyTorpEvent(double launchSec, double launchRange, double aspectDeg, double seaRoom,
			String statusAtLaunch, boolean hit, double cpa, String fate) {
	}

	private static final class TorpTracker {
		final int id;
		final int ownerSlot;
		final long launchTick;
		final double launchRange;
		final double targetAspectDeg;
		final double targetSeaRoom;
		final String targetStatus;
		double minDistEnemy = Double.MAX_VALUE;
		double minDistOwner = Double.MAX_VALUE;
		long lastTick;
		double lastSpeed;
		double lastFuel;
		double lastX, lastY, lastZ;
		boolean hitEnemy;
		boolean hitOwner;

		TorpTracker(int id, int ownerSlot, long launchTick, double launchRange, double targetAspectDeg,
				double targetSeaRoom, String targetStatus) {
			this.id = id;
			this.ownerSlot = ownerSlot;
			this.launchTick = launchTick;
			this.launchRange = launchRange;
			this.targetAspectDeg = targetAspectDeg;
			this.targetSeaRoom = targetSeaRoom;
			this.targetStatus = targetStatus;
			this.lastTick = launchTick;
		}
	}

	private static final class GameResult {
		int number;
		long seed;
		boolean swapped;
		int winner; // 1=A, -1=B, 0=draw
		String reason;
		long ticks;
		boolean timedOutWall;
		final SideStats sideA = new SideStats();
		final SideStats sideB = new SideStats();
		final List<EnemyTorpEvent> enemyTorpEvents = new ArrayList<>();
		final StringBuilder postMortem = new StringBuilder();

		String summaryLine() {
			String res = timedOutWall ? "SLOW" : (winner == 1 ? "WIN " : (winner == -1 ? "LOSS" : "DRAW"));
			long sec = ticks / 50L;
			return String.format(Locale.ROOT,
					"#%02d %016x %s %s %-8s %3dm%02ds HP:%4d/%-4d T:%d(%d)/%d(%d) CPU:%4dms%s",
					number, seed, swapped ? "swp" : "std", res, reason, sec / 60, sec % 60,
					sideA.hp, sideB.hp, sideA.fired, sideA.hits, sideB.fired, sideB.hits, sideA.cpuMs,
					sideA.forfeit != null ? " [FORF: " + sideA.forfeit + "]" : "");
		}
	}

	private static double approxSeaRoom(GeneratedWorld world, double x, double y) {
		double best = world.config().battleArea().distanceToBoundary(x, y);
		TerrainMap t = world.terrain();
		for (double r = 100; r < Math.min(best, 2000); r += 100) {
			int n = 16;
			for (int i = 0; i < n; i++) {
				double a = i * (2 * Math.PI / n);
				if (t.elevationAt(x + Math.sin(a) * r, y + Math.cos(a) * r) > -78.0) {
					return r;
				}
			}
		}
		return Math.min(best, 2000);
	}

	private static double occlusionEstimate(TerrainMap t, Vec3 a, Vec3 b) {
		double dx = b.x() - a.x(), dy = b.y() - a.y();
		double d = Math.hypot(dx, dy);
		if (d < 1) return 0;
		double step = t.getCellSize();
		int n = Math.max(2, (int) Math.ceil(d / step));
		double db = 0;
		for (int i = 1; i < n; i++) {
			double f = (double) i / n;
			double fl = t.elevationAt(a.x() + dx * f, a.y() + dy * f);
			double lz = a.z() + (b.z() - a.z()) * f;
			if (fl > lz) {
				db += fl >= 0 ? 30.0 : 15.0 * Math.min((fl - lz) / 50.0, 1.0);
			}
		}
		return db;
	}

	private static GameResult playGame(int number, long seed, boolean swap, ResolvedController a, ResolvedController b,
			int minutes, boolean limits, int traceEverySec, boolean trace) {
		GameResult res = new GameResult();
		res.number = number;
		res.seed = seed;
		res.swapped = swap;

		int slotA = swap ? 1 : 0;
		int slotB = swap ? 0 : 1;
		ResolvedController c0 = swap ? b : a;
		ResolvedController c1 = swap ? a : b;

		MatchConfig cfg = MatchConfig.withDefaults(seed).withMatchDurationTicks(minutes * 60 * 50);
		GeneratedWorld world = new WorldGenerator().generate(cfg);
		var sim = new SimulationLoop();
		sim.setSpeedMultiplier(1e9);
		if (limits) {
			sim.setControllerLimits(ControllerLimits.leagueDefaults());
		}

		long startWall = System.nanoTime();
		int[] prevHp = {cfg.startingHp(), cfg.startingHp()};
		Map<Integer, TorpTracker> liveTorps = new HashMap<>();
		List<TorpTracker> finishedTorps = new ArrayList<>();

		sim.run(world, List.of(c0.factory().get(), c1.factory().get()),
				List.of(VehicleConfig.submarine(), VehicleConfig.submarine()), new SimulationListener() {
					@Override
					public void onTick(long tick, List<SubmarineSnapshot> subs, List<TorpedoSnapshot> torps) {
						if (!trace && System.nanoTime() - startWall > GAME_WATCHDOG_NANOS) {
							res.timedOutWall = true;
							res.reason = "WATCHDOG";
							res.ticks = tick;
							sim.stop();
							return;
						}
						SubmarineSnapshot sA = subs.get(slotA);
						SubmarineSnapshot sB = subs.get(slotB);
						Vec3 pA = sA.pose().position();
						Vec3 pB = sB.pose().position();

						// Track live torpedoes
						boolean anyDetonatedNearA = false;
						boolean anyDetonatedNearB = false;

						for (var t : torps) {
							TorpTracker tr = liveTorps.get(t.id());
							if (tr == null) {
								int ownerSlot = t.ownerId();
								SubmarineSnapshot target = (ownerSlot == slotA) ? sB : sA;
								Vec3 pOwner = subs.get(ownerSlot).pose().position();
								Vec3 pTgt = target.pose().position();
								double r = Math.hypot(pTgt.x() - pOwner.x(), pTgt.y() - pOwner.y());
								double brgTgtToOwner = Math.atan2(pOwner.x() - pTgt.x(), pOwner.y() - pTgt.y());
								double diff = Math.atan2(Math.sin(brgTgtToOwner - target.pose().heading()),
										Math.cos(brgTgtToOwner - target.pose().heading()));
								double asp = Math.abs(Math.toDegrees(diff));
								double room = approxSeaRoom(world, pTgt.x(), pTgt.y());
								tr = new TorpTracker(t.id(), ownerSlot, tick, r, asp, room, target.status());
								liveTorps.put(t.id(), tr);
								if (trace) {
									OUT.printf(Locale.ROOT,
											"[%5.0fs] LAUNCH %s torp#%d at R=%.0fm tgtAsp=%.0fdeg tgtRoom=%.0fm tgtSpd=%.1f '%s'%n",
											tick / 50.0, ownerSlot == slotA ? a.shortName() : b.shortName(), t.id(), r,
											asp, room, target.speed(), target.status());
								}
							}
							Vec3 tp = t.pose().position();
							SubmarineSnapshot owner = subs.get(tr.ownerSlot);
							SubmarineSnapshot enemy = subs.get(1 - tr.ownerSlot);
							double dEnemy = tp.distanceTo(enemy.pose().position());
							double dOwner = tp.distanceTo(owner.pose().position());
							tr.minDistEnemy = Math.min(tr.minDistEnemy, dEnemy);
							if (tick - tr.launchTick > 250) {
								tr.minDistOwner = Math.min(tr.minDistOwner, dOwner);
							}
							tr.lastTick = tick;
							tr.lastSpeed = t.speed();
							tr.lastFuel = t.fuelRemaining();
							tr.lastX = tp.x();
							tr.lastY = tp.y();
							tr.lastZ = tp.z();

							if (!t.alive()) {
								if (t.detonated()) {
									if (dEnemy < 90.0) {
										tr.hitEnemy = true;
										if (1 - tr.ownerSlot == slotA) anyDetonatedNearA = true;
										else anyDetonatedNearB = true;
									}
									if (tick - tr.launchTick > 250 && dOwner < 90.0) {
										tr.hitOwner = true;
										if (tr.ownerSlot == slotA) anyDetonatedNearA = true;
										else anyDetonatedNearB = true;
									}
								}
								liveTorps.remove(t.id());
								finishedTorps.add(tr);
								if (trace) {
									double floor = world.terrain().elevationAt(tp.x(), tp.y());
									String fate = tr.hitEnemy ? "HIT!"
											: (tr.hitOwner ? "SELF-HIT!"
													: (t.detonated() && tp.z() - floor < 8.0 ? "TERRAIN-CRASH"
															: (t.fuelRemaining() <= 0.1 ? "FUEL-OUT" : "LOST")));
									OUT.printf(Locale.ROOT,
											"[%5.0fs] TORP#%d (%s) %s CPA=%.0fm fuel=%.1fs spd=%.1f z=%.0f fl=%.0f%n",
											tick / 50.0, t.id(), tr.ownerSlot == slotA ? a.shortName() : b.shortName(),
											fate, tr.minDistEnemy, t.fuelRemaining(), t.speed(), tp.z(), floor);
								}
							}
						}

						// Non-torpedo damage tracking (grounding / pressure)
						int dA = prevHp[slotA] - sA.hp();
						int dB = prevHp[slotB] - sB.hp();
						if (dA > 0 && !anyDetonatedNearA) {
							res.sideA.otherDamage += dA;
							if (trace) {
								OUT.printf(Locale.ROOT,
										"[%5.0fs] %s NON-TORP DMG -%d (hp=%d) z=%.1f fl=%.1f spd=%.1f '%s'%n",
										tick / 50.0, a.shortName(), dA, sA.hp(), pA.z(),
										world.terrain().elevationAt(pA.x(), pA.y()), sA.speed(), sA.status());
							}
						}
						if (dB > 0 && !anyDetonatedNearB) {
							res.sideB.otherDamage += dB;
						}
						prevHp[slotA] = sA.hp();
						prevHp[slotB] = sB.hp();

						if (trace && traceEverySec > 0 && tick % (traceEverySec * 50L) == 0) {
							double dist = Math.hypot(pA.x() - pB.x(), pA.y() - pB.y());
							double occ = occlusionEstimate(world.terrain(), pA, pB);
							OUT.printf(Locale.ROOT,
									"[%4.0fs] R=%5.0f occ=%3.0fdB | %s (%5.0f,%5.0f,%4.0f) h=%03.0f v=%4.1f SL=%3.0f hp=%4d '%-20s' | %s (%5.0f,%5.0f,%4.0f) h=%03.0f v=%4.1f SL=%3.0f hp=%4d '%s'%n",
									tick / 50.0, dist, occ,
									a.shortName(), pA.x(), pA.y(), pA.z(), Math.toDegrees(sA.pose().heading()),
									sA.speed(), sA.sourceLevelDb(), sA.hp(), sA.status(),
									b.shortName(), pB.x(), pB.y(), pB.z(), Math.toDegrees(sB.pose().heading()),
									sB.speed(), sB.sourceLevelDb(), sB.hp(), sB.status());
						}
					}

					@Override
					public void onMatchEnd() {
					}
				});

		if (res.timedOutWall) {
			return res;
		}

		// Finalize any still-live torps
		finishedTorps.addAll(liveTorps.values());

		var outcome = sim.matchOutcome();
		if (outcome != null) {
			res.ticks = outcome.tick() + 1;
			var oA = outcome.controllers().get(slotA);
			var oB = outcome.controllers().get(slotB);
			res.sideA.hp = oA.hp();
			res.sideB.hp = oB.hp();
			res.sideA.fired = oA.torpedoesFired();
			res.sideB.fired = oB.torpedoesFired();
			res.sideA.cpuMs = oA.cpuNanos() / 1_000_000L;
			res.sideB.cpuMs = oB.cpuNanos() / 1_000_000L;
			res.sideA.dead = oA.hp() <= 0;
			res.sideB.dead = oB.hp() <= 0;
			res.sideA.forfeit = oA.forfeited() ? (oA.forfeitReason().isEmpty() ? "Forfeited" : oA.forfeitReason()) : null;
			res.sideB.forfeit = oB.forfeited() ? (oB.forfeitReason().isEmpty() ? "Forfeited" : oB.forfeitReason()) : null;

			boolean aliveA = oA.hp() > 0 && !oA.forfeited();
			boolean aliveB = oB.hp() > 0 && !oB.forfeited();
			if (aliveA && !aliveB) {
				res.winner = 1;
				res.reason = oB.forfeited() ? "FORFEIT" : "KILL";
			} else if (aliveB && !aliveA) {
				res.winner = -1;
				res.reason = oA.forfeited() ? "FORFEIT" : "KILL";
			} else if (!aliveA && !aliveB) {
				res.winner = 0;
				res.reason = (oA.forfeited() || oB.forfeited()) ? "DBL_FORF" : "MUTUAL";
			} else {
				res.winner = 0;
				res.reason = "TIMEOUT";
			}
		}

		for (var tr : finishedTorps) {
			SideStats s = (tr.ownerSlot == slotA) ? res.sideA : res.sideB;
			double fl = world.terrain().elevationAt(tr.lastX, tr.lastY);
			boolean terrCrash = !tr.hitEnemy && !tr.hitOwner && (tr.lastZ - fl < 10.0) && tr.lastFuel > 2.0;
			if (tr.hitEnemy) {
				s.hits++;
				s.hitRangeSum += tr.launchRange;
			} else {
				s.missCount++;
				s.missRangeSum += tr.launchRange;
				if (terrCrash) s.terrainCrashes++;
			}
			if (tr.hitOwner) s.selfHits++;

			if (tr.ownerSlot == slotB) {
				String fate = tr.hitEnemy ? "HIT" : (terrCrash ? "TERR" : (tr.lastFuel <= 0.5 ? "FUEL" : "MISS"));
				var ev = new EnemyTorpEvent(tr.launchTick / 50.0, tr.launchRange, tr.targetAspectDeg,
						tr.targetSeaRoom, tr.targetStatus, tr.hitEnemy, tr.minDistEnemy, fate);
				res.enemyTorpEvents.add(ev);
				if (tr.hitEnemy) {
					res.postMortem.append(String.format(Locale.ROOT,
							"    -> HIT by opp torp#%d launched@%.0fs R=%.0fm ourAsp=%.0fdeg ourRoom=%.0fm ourMode='%s' fuelLeft=%.0fs%n",
							tr.id, ev.launchSec, ev.launchRange, ev.aspectDeg, ev.seaRoom, ev.statusAtLaunch,
							tr.lastFuel));
				}
			}
		}
		if (res.sideA.otherDamage > 0) {
			res.postMortem.append(String.format(Locale.ROOT, "    -> NON-TORP DAMAGE TAKEN: %d hp%n",
					res.sideA.otherDamage));
		}
		return res;
	}
}
