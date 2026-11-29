package se.hirt.searobots.sub.greystone;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import se.hirt.searobots.api.MatchConfig;
import se.hirt.searobots.api.VehicleConfig;
import se.hirt.searobots.engine.LeaguePreflight;
import se.hirt.searobots.engine.SimulationListener;
import se.hirt.searobots.engine.SimulationLoop;
import se.hirt.searobots.engine.SimulationLoop.ControllerLimits;
import se.hirt.searobots.engine.SimulationListeners;
import se.hirt.searobots.engine.SubmarineSnapshot;
import se.hirt.searobots.engine.TorpedoSnapshot;
import se.hirt.searobots.engine.WorldGenerator;
import se.hirt.searobots.engine.replay.ReplayWriter;
import se.hirt.searobots.engine.ships.DefaultAttackSub;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;

/**
 * Automated verification suite for Greystone: league pre-flight compliance, mission serialization,
 * kinematic math sanity, solo navigation safety, and recorded combat replay.
 */
class GreystoneSubmarineTest {

	@Test
	void passesLeaguePreflightAndBytecodeScan() throws Exception {
		var report = LeaguePreflight.check(Path.of("src", "main", "java"),
				GreystoneSubmarine.class.getName(), true);
		assertTrue(report.passed(), "League pre-flight failed: " + report.errors());
		assertEquals("Greystone", report.displayName());
		assertEquals("GS", report.shortName());
	}

	@Test
	void encodesAndDecodesMissionWithDoglegWaypoints() {
		Mission m = new Mission();
		m.tx = 1234.5;
		m.ty = -987.6;
		m.tz = -140.0;
		m.tvx = 8.25;
		m.tvy = -4.50;
		m.uncertainty = 180.0;
		m.ox = -500.0;
		m.oy = 400.0;
		m.ovx = -10.0;
		m.ovy = 5.0;
		m.escHeading = 2.125;
		m.fuseRadius = 16.2;
		m.spread = 90.0;
		m.launchTick = 4200L;
		m.wpCount = 2;
		m.wpX[0] = 200.0;
		m.wpY[0] = 300.0;
		m.wpX[1] = 800.0;
		m.wpY[1] = -200.0;

		Mission decoded = Mission.decode(m.encode(), 0, 0, -100, 0);
		assertTrue(decoded.valid);
		assertEquals(m.tx, decoded.tx, 0.2);
		assertEquals(m.ty, decoded.ty, 0.2);
		assertEquals(m.fuseRadius, decoded.fuseRadius, 0.2);
		assertEquals(2, decoded.wpCount);
		assertEquals(200.0, decoded.wpX[0], 0.2);
		assertEquals(-200.0, decoded.wpY[1], 0.2);

		// Malformed data must safely fall back without throwing
		Mission fb = Mission.decode("corrupted;;;data", 100.0, 200.0, -120.0, 0.0);
		assertTrue(fb.valid);
		assertFalse(Double.isNaN(fb.tx));
	}

	@Test
	void survivesSoloPatrolWithoutTerrainDamage() {
		long[] seeds = {0x2cL, 0x13L, 0x77L};
		for (long seed : seeds) {
			var config = MatchConfig.withDefaults(seed).withMatchDurationTicks(5 * 60 * 50);
			var world = new WorldGenerator().generate(config);
			var sim = new SimulationLoop();
			sim.setSpeedMultiplier(1e9);
			sim.setControllerLimits(ControllerLimits.leagueDefaults());

			var hp = new AtomicInteger(config.startingHp());
			var forfeited = new AtomicBoolean(false);
			sim.run(world, List.of(new GreystoneSubmarine()), List.of(VehicleConfig.submarine()),
					new SimulationListener() {
						@Override
						public void onTick(long tick, List<SubmarineSnapshot> subs, List<TorpedoSnapshot> torps) {
							var s = subs.getFirst();
							hp.set(s.hp());
							if (s.forfeited()) forfeited.set(true);
						}

						@Override
						public void onMatchEnd() {
						}
					});

			assertEquals("", sim.forfeitReason(0), "Seed " + Long.toHexString(seed) + " triggered forfeit");
			assertFalse(forfeited.get());
			assertEquals(config.startingHp(), hp.get(), "Expected zero grounding/pressure damage on seed " + seed);
		}
	}

	@Test
	void runsCombatMatchAndRecordsReplay() throws Exception {
		long seed = 0x13L;
		var config = MatchConfig.withDefaults(seed).withMatchDurationTicks(20 * 60 * 50);
		var world = new WorldGenerator().generate(config);

		var sim = new SimulationLoop();
		sim.setSpeedMultiplier(1e9);
		sim.setControllerLimits(ControllerLimits.leagueDefaults());
		sim.setTicksAfterDecision(10 * 50);

		Path replayPath = Path.of("target", "replays", "greystone-vs-default.srl");
		Files.createDirectories(replayPath.getParent());
		var frames = new AtomicInteger();
		var counter = new SimulationListener() {
			@Override
			public void onTick(long tick, List<SubmarineSnapshot> subs, List<TorpedoSnapshot> torps) {
				frames.incrementAndGet();
			}

			@Override
			public void onMatchEnd() {
			}
		};

		try (var writer = new ReplayWriter(config, world.spawnPoints(), replayPath)) {
			sim.run(world, List.of(new GreystoneSubmarine(), new DefaultAttackSub()),
					List.of(VehicleConfig.submarine(), VehicleConfig.submarine()),
					SimulationListeners.composite(counter, writer));
		}

		assertEquals("", sim.forfeitReason(0));
		assertTrue(frames.get() > 100);
		assertTrue(Files.isRegularFile(replayPath) && Files.size(replayPath) > 0);
	}
}
