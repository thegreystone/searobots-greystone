package se.hirt.searobots.sub.greystone;

import se.hirt.searobots.api.BattleArea;
import se.hirt.searobots.api.ContactEstimate;
import se.hirt.searobots.api.FiringSolution;
import se.hirt.searobots.api.MatchConfig;
import se.hirt.searobots.api.MatchContext;
import se.hirt.searobots.api.Purpose;
import se.hirt.searobots.api.StrategicWaypoint;
import se.hirt.searobots.api.SubmarineController;
import se.hirt.searobots.api.SubmarineInput;
import se.hirt.searobots.api.SubmarineOutput;
import se.hirt.searobots.api.TerrainMap;
import se.hirt.searobots.api.TorpedoController;
import se.hirt.searobots.api.TorpedoLaunchCommand;
import se.hirt.searobots.api.Vec3;
import se.hirt.searobots.api.Waypoint;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Greystone: Open League autonomous attack submarine commander.
 * <p>
 * Core doctrine:
 * <ol>
 * <li><b>Plan Your Cover Before Shots Fly:</b> builds a dual submarine/torpedo {@link SeaChart} at
 * match start and continuously computes both a terrain-aware {@link TacticalEscape} route (where
 * islands force pursuing torpedoes to detour or crash) and a pre-planned hiding pocket
 * ({@code coverAnchor}) so Greystone already knows which rock shoulder it will duck behind before
 * any exchange begins.</li>
 * <li><b>Acoustic Kiting &amp; Terrain Dominance ("Siren Trap"):</b> when facing hunters or
 * stalkers outside our no-escape kill envelope, makes deliberate loud noise while steaming
 * obliquely away toward cover/open sea room — pulling enemies bow-on into our asymmetric
 * shoot-on-the-run kill window where our coast-turn torpedoes catch them while theirs cannot reach
 * us.</li>
 * <li><b>One-Way Acoustic Mirror &amp; Island-Wrap Doglegs:</b> exploits the 2x vs 1x terrain
 * occlusion asymmetry behind ridges/islands (hearing active pingers while hidden from their echoes)
 * and launches silent multi-waypoint dogleg torpedoes around islands.</li>
 * <li><b>Shoot-on-the-Run + Smart Dynamic Fuse + Counter-Punch:</b> launches while already angled
 * toward escape/cover (zero bow-alignment delay thanks to zero-fuel coast-turn torpedoes), sizes
 * proximity fuses to the widest guaranteed 2-hit (or 1-hit finisher) radius, and executes crisp
 * point-blank 3D beam-cut jukes only if a fast torpedo ever closes inside 230m.</li>
 * </ol>
 */
public final class GreystoneSubmarine implements SubmarineController {

	private static final double DT = 0.02;
	private static final double COMBAT_DEPTH = -68.0;
	private static final double SEARCH_DEPTH = -52.0;
	private static final double TORP_SPEED = 22.8;

	private MatchContext context;
	private MatchConfig config;
	private TerrainMap terrain;
	private BattleArea area;
	private SeaChart chart;
	private Helm helm;
	private SonarIntel intel;
	private TacticalEscape escape;
	private EngagementSim duelSim;

	private final List<StrategicWaypoint> objectives = new ArrayList<>();
	private int objectiveIndex;

	// Current submarine kinematics
	private long tick;
	private double x, y, z, heading, speed, hpRatio;
	private int torpedoes;

	// Navigation route cache
	private final double[] navX = new double[64];
	private final double[] navY = new double[64];
	private int navLen, navIdx;
	private double navGoalX = Double.NaN, navGoalY = Double.NaN;
	private long navPlanTick = -100_000;

	// Adopted escape route cache
	private final double[] runX = new double[48];
	private final double[] runY = new double[48];
	private int runLen, runIdx;
	private boolean evadeRouteValid;
	private long evadePlanTick = -100_000;
	private long openRoutePlanTick = -100_000;
	private boolean escapingViaCover;

	// Point-blank 3D juke state (last-resort < 230m)
	private long jukeStartTick = -100_000;
	private long jukeCooldownTick = -100_000;
	private double jukeSign = 1.0;

	// Engagement & tactical assessment cache
	private boolean escapable = true;
	private boolean comfortable = true;
	private boolean canKill, straightHit, nearMiss, targetCornered;
	private long shotAssessedTick = -100_000;
	private long escapeAssessedTick = -100_000;
	private long coverAssessedTick = -100_000;
	private long occAssessedTick = -100_000;
	private double cachedOccNow;
	private long doglegAssessedTick = -100_000;
	private boolean cachedDoglegViable;
	private double cachedDogDist = Double.POSITIVE_INFINITY;

	// Salvo state
	private int salvoLeft;
	private int salvoTotal;
	private long nextShotTick;
	private long lastSalvoStartTick = -100_000;
	private boolean salvoUseDogleg;
	private double salvoEgressHeading;

	// Tactical posture & search state
	private int flankSide = 1;
	private long flankSideUntil = -1;
	private long searchGoalUntil = -1;
	private boolean pingedLastTick;
	private double stealthDepth = -230.0;
	private String mode = "INIT";

	@Override
	public String name() {
		return "Greystone";
	}

	@Override
	public String shortName() {
		return "GS";
	}

	@Override
	public TorpedoController createTorpedoController() {
		return new GreystoneTorpedo();
	}

	@Override
	public void setObjectives(List<StrategicWaypoint> list) {
		objectives.clear();
		if (list != null) objectives.addAll(list);
		objectiveIndex = 0;
	}

	@Override
	public void onMatchStart(MatchContext context) {
		this.context = context;
		this.config = context.config();
		this.terrain = context.terrain();
		this.area = config.battleArea();
		this.chart = new SeaChart(terrain, area);
		this.helm = new Helm(terrain, area, chart, config.startingHp());
		this.intel = new SonarIntel(context, chart);
		this.escape = new TacticalEscape(chart);
		this.duelSim = new EngagementSim(chart);

		double therm = Geo.deepestThermoclineBottom(context.thermalLayers());
		this.stealthDepth = Double.isFinite(therm) ? Geo.clamp(therm - 38.0, -320.0, -180.0) : -230.0;

		this.navLen = this.navIdx = 0;
		this.runLen = this.runIdx = 0;
		this.evadeRouteValid = false;
		this.openRoutePlanTick = -100_000;
		this.escapable = this.comfortable = true;
		this.canKill = this.straightHit = this.nearMiss = this.targetCornered = false;
		this.salvoLeft = this.salvoTotal = 0;
		this.pingedLastTick = false;
		this.mode = "SEARCH";
	}

	@Override
	public void onTick(SubmarineInput in, SubmarineOutput out) {
		tick = in.tick();
		var self = in.self();
		Vec3 pos = self.pose().position();
		x = pos.x();
		y = pos.y();
		z = pos.z();
		heading = self.pose().heading();
		speed = self.surgeSpeed();
		hpRatio = Geo.clamp(self.hp() / (double) config.startingHp(), 0.0, 1.0);
		torpedoes = self.torpedoesRemaining();

		// 1. Update acoustic & active intelligence
		intel.update(in, helm.ownNoiseLevelDb(in), pingedLastTick);

		// 2. Gather confirmed & suspected torpedo threats
		boolean activeThreat = gatherActiveThreats();
		boolean enemyVerifiedFar = intel.enemy.valid && intel.enemy.activeAgeSec(tick) < 22.0
				&& Geo.dist(x, y, intel.enemy.px(tick), intel.enemy.py(tick)) > 5150.0;
		boolean distantPassiveTorp = !activeThreat && enemyVerifiedFar && (tick - intel.passiveTorpWarningTick) < 50 * 8;
		boolean passiveTorpWarn = !activeThreat && !enemyVerifiedFar && (tick - intel.passiveTorpWarningTick) < 50 * 8;
		boolean launchTransientWarn = !activeThreat && (tick - intel.launchAlertTick) < 50 * 14
				&& (!intel.enemy.valid || Geo.dist(x, y, intel.enemy.px(tick), intel.enemy.py(tick)) < 4300.0);
		double freshSuspectBrg = (tick - intel.passiveTorpWarningTick) < 50 * 10 ? intel.passiveTorpBearing
				: ((tick - intel.launchAlertTick) < 50 * 16 ? intel.launchAlertBearing : Double.NaN);

		double wantHeading;
		double wantDepth = COMBAT_DEPTH;
		double wantSpeed = 11.5;
		Helm.PropMode propMode = Helm.PropMode.CRUISE;
		boolean urgent = false;
		boolean wantPing = false;
		double helmThreatBrg = Double.NaN;

		if (activeThreat || passiveTorpWarn || launchTransientWarn) {
			// ── EVADE: Terrain-Aware Island Duck + Open-Water Outrun + Counter-Punch ──
			mode = "EVADE";
			urgent = true;
			propMode = Helm.PropMode.FLANK;
			wantSpeed = Geo.SUB_MAX_SPEED;
			wantPing = true; // already at flank speed -> exact active positions of all torps & enemy!

			if (!activeThreat) {
				escape.clearThreats();
				double passiveElapsed = passiveTorpWarn ? Math.max(0.0, (tick - intel.passiveTorpStartTick) * DT) : 0.0;
				double estFuel = Math.max(40.0, Geo.TORP_FUEL_SECONDS + 12.0 - passiveElapsed);
				if (intel.enemy.valid) {
					escape.addThreat(intel.enemy.px(tick), intel.enemy.py(tick), estFuel, TORP_SPEED);
				} else {
					double tb = passiveTorpWarn ? intel.passiveTorpBearing : intel.launchAlertBearing;
					if (Double.isFinite(tb)) {
						escape.addThreat(x + Math.sin(tb) * 2000.0, y + Math.cos(tb) * 2000.0, estFuel, TORP_SPEED);
					}
				}
			}

			// Point-blank last-resort 3D beam-cut juke ONLY if a fast torpedo is < 145m!
			SonarIntel.Weapon closest = intel.closestHostileWeapon(tick, x, y);
			if (closest != null) {
				helmThreatBrg = Geo.bearing(x, y, closest.px(tick), closest.py(tick));
			} else if (Double.isFinite(freshSuspectBrg)) {
				helmThreatBrg = freshSuspectBrg;
			} else if (intel.enemy.valid) {
				helmThreatBrg = Geo.bearing(x, y, intel.enemy.px(tick), intel.enemy.py(tick));
			}
			boolean inJuke = (tick - jukeStartTick) < 280;
			if (!inJuke && closest != null && Double.isFinite(closest.range) && closest.range < 145.0
					&& (Double.isNaN(closest.closing) || closest.closing > 3.0)
					&& tick >= jukeCooldownTick) {
				jukeStartTick = tick;
				jukeCooldownTick = tick + 900;
				double tb = Geo.bearing(x, y, closest.px(tick), closest.py(tick));
				jukeSign = Geo.angleDiff(heading, tb) >= 0 ? -1.0 : 1.0;
				inJuke = true;
			}

			if (inJuke && closest != null) {
				mode = "JUKE";
				double tb = Geo.bearing(x, y, closest.px(tick), closest.py(tick));
				wantHeading = clearHeading(tb + jukeSign * Math.toRadians(78.0), 450.0);
				wantDepth = (z > -190.0) ? Math.max(-320.0, chart.ceilingAt(x, y) + 55.0) : -75.0;
			} else {
				if (tick - evadePlanTick >= 180 || !evadeRouteValid) {
					boolean ok = escape.plan(x, y, heading, speed, hpRatio, 0.5, 6.0, true);
					adoptEscapeRoute();
					escapingViaCover = escape.escapedViaCover;
					evadeRouteValid = true;
					evadePlanTick = tick;
					if (!ok) mode = "EVADE!";
				}
				if (escapingViaCover) mode = "COVER_RUN";
				wantHeading = followEscapeRoute();
				if (Double.isNaN(wantHeading)) {
					wantHeading = fallbackFlee(freshSuspectBrg);
				}
				// Tight-pivot speed when reversing >105 deg so we don't drift forward toward incoming torps!
				double revErr = Math.abs(Geo.angleDiff(heading, wantHeading));
				if (revErr > Math.toRadians(105.0) && speed > 11.2) {
					wantSpeed = 10.2;
				}
				// Dive deeper when slipping behind rock cover to maximize acoustic occlusion!
				if (escapingViaCover) {
					wantDepth = Math.max(-240.0, Math.min(-140.0, chart.ceilingAt(x, y) + 55.0));
				} else {
					wantDepth = Geo.clamp(z, -210.0, -58.0);
				}
			}

			// Opportunistic counter-punch while evading (gated by kinematic viability)
			considerEvadeCounterPunch(out);

		} else if (objectiveIndex < objectives.size()) {
			// ── Mandatory navigation objectives ──
			mode = "OBJECTIVE";
			evadeRouteValid = false;
			StrategicWaypoint wp = objectives.get(objectiveIndex);
			if (Geo.dist(x, y, wp.x(), wp.y()) < Math.max(wp.arrivalRadius(), 160.0)) {
				objectiveIndex++;
			}
			wantHeading = navigateTo(wp.x(), wp.y());
			wantDepth = wp.preferredDepth();
			wantSpeed = wp.targetSpeed() > 0 ? wp.targetSpeed() : 9.0;
			propMode = Helm.PropMode.CRUISE;

		} else if (intel.enemyDead || !intel.enemy.valid || intel.enemy.updateAgeSec(tick) > 85.0) {
			// ── SEARCH: High-altitude ridge-clearing active sweep & bastion claiming ──
			mode = intel.enemyDead ? "DONE" : "SEARCH";
			evadeRouteValid = false;
			wantPing = !intel.enemyDead;

			if (tick > searchGoalUntil || !intel.lookout.haveGoal
					|| Geo.dist(x, y, intel.lookout.goalX, intel.lookout.goalY) < 360.0) {
				boolean hint = intel.enemy.valid && !intel.enemyDead;
				boolean wary = hint && !intel.isEnemyDry();
				double standOff = wary ? (intel.enemyHp <= 550.0 ? 2950.0 : 4050.0) : 0.0;
				intel.lookout.chooseGoal(tick, x, y, intel.enemy.x, intel.enemy.y, hint, standOff,
						intel.enemy.updateAgeSec(tick));
				searchGoalUntil = tick + 50 * (hint ? 95 : 140);
			}
			wantHeading = intel.lookout.haveGoal ? navigateTo(intel.lookout.goalX, intel.lookout.goalY) : heading;
			wantSpeed = intel.enemyDead ? 4.0 : (intel.isEnemyDry() ? 14.5 : 12.2);
			if (!intel.enemyDead && !intel.isEnemyDry() && intel.enemy.valid && intel.enemy.updateAgeSec(tick) < 360.0) {
				double ax = x + Math.sin(wantHeading) * 750.0, ay = y + Math.cos(wantHeading) * 750.0;
				if (chart.coverDistAt(ax, ay) < 550.0 || chart.ceilingAt(ax, ay) > -95.0) {
					wantSpeed = 9.8;
				}
			}
			if (intel.isEnemyDry() && !intel.enemyDead) {
				propMode = Helm.PropMode.FLANK;
			}
			wantDepth = SEARCH_DEPTH;

			// If a quiet enemy we cannot see just pinged us, turn away immediately!
			if (!intel.enemyDead && (tick - intel.lastEnemyPingTick) < 50 * 45 && intel.enemyPings < 5
					&& Double.isFinite(intel.lastEnemyPingBearing)) {
				mode = "ALARM";
				wantHeading = clearHeading(intel.lastEnemyPingBearing + Math.PI, 900.0);
				wantSpeed = Geo.SUB_MAX_SPEED;
				propMode = Helm.PropMode.FLANK;
			}

		} else {
			// ── ENGAGE: Pre-Planned Cover, Acoustic Kiting, Corner-Herding & Ambush ──
			evadeRouteValid = false;
			double ex = intel.enemy.px(tick);
			double ey = intel.enemy.py(tick);
			double ez = intel.enemy.z;
			double range = Geo.dist(x, y, ex, ey);
			double brg = Geo.bearing(x, y, ex, ey);
			boolean enemyDry = intel.isEnemyDry();
			boolean dry = (torpedoes == 0);
			if (!enemyDry && range < 5000.0) {
				helmThreatBrg = brg;
			}
			double blindAge = intel.enemy.activeAgeSec(tick);
			boolean unseen = blindAge > 8.5;

			// Check acoustic occlusion periodically (5 Hz — fast & accurate for One-Way Mirror!)
			if (tick - occAssessedTick >= 10) {
				cachedOccNow = Geo.terrainOcclusionDb(terrain, x, y, z, ex, ey, ez, 30.0);
				occAssessedTick = tick;
			}
			double occNow = cachedOccNow;
			boolean hiddenBehindRock = occNow >= 65.0;

			// 1. Periodically assess shot killability, own escape safety, AND pre-planned cover!
			if (tick - shotAssessedTick >= 50) {
				assessShot(ex, ey, brg);
				shotAssessedTick = tick;
			}
			boolean spawnUrgent = (tick < 50 * 25 && range < 3500.0 && (tick - escapeAssessedTick) >= 35)
					|| (!escapable && (tick - escapeAssessedTick) >= 50);
			if (tick - escapeAssessedTick >= 150 || spawnUrgent) {
				double creep = unseen ? Math.min(7.5 * blindAge, range * 0.45) : 0.0;
				assessEscape(ex - Math.sin(brg) * creep, ey - Math.cos(brg) * creep, brg, range - creep,
						enemyDry, unseen ? 12.0 : 6.5);
				escapeAssessedTick = tick;
			}
			if (tick - coverAssessedTick >= 175) {
				escape.updatePrePlannedCover(x, y, ex, ey, ez);
				coverAssessedTick = tick;
			}

			// 2. Choose strategic flank side: favor our pre-planned cover anchor OR larger sea room!
			if (tick > flankSideUntil) {
				flankSide = chooseTacticalFlank(brg, ex, ey);
				flankSideUntil = tick + 50 * 25;
			}

			// 3. Ping discipline:
			//    - ONE-WAY ACOUSTIC MIRROR: behind rock (occ >= 68 dB) against an active pinger,
			//      stay silent so they lose LOS and sail bow-on toward our island shoulder!
			boolean oneWayMirror = hiddenBehindRock && intel.isActivePingingEnemy(tick)
					&& (tick - intel.lastEnemyPingTick) < 50 * 14
					&& intel.enemy.activeAgeSec(tick) < 28.0
					&& range > 2600.0 && range < 4500.0 && !dry;
			wantPing = !oneWayMirror;

			// 4. Select tactical posture
			double closingRate = -(intel.enemy.vx * Math.sin(brg) + intel.enemy.vy * Math.cos(brg));

			if (!escapable) {
				// Enemy could hit us if they fire now -> open at urgent flank along our escape route!
				mode = escape.escapedViaCover ? "SLIP_COV" : "OPEN";
				urgent = true;
				wantHeading = followEscapeRoute();
				if (Double.isNaN(wantHeading)) {
					wantHeading = preserveEgress(safeClearHeading(brg + Math.PI, 850.0, brg, enemyDry), brg, range);
				}
				double revErr = Math.abs(Geo.angleDiff(heading, wantHeading));
				wantSpeed = (revErr > Math.toRadians(105.0) && speed > 11.0) ? 10.2 : Geo.SUB_MAX_SPEED;
				propMode = Helm.PropMode.FLANK;
				wantDepth = escape.escapedViaCover
						? Math.max(-230.0, Math.min(-140.0, chart.ceilingAt(x, y) + 55.0)) : COMBAT_DEPTH;

			} else if (dry) {
				// Out of torpedoes -> stay alive & duck behind cover / stay far!
				mode = "DRY";
				if (escape.hasCoverAnchor && range < 5500.0) {
					wantHeading = navigateTo(escape.coverAnchorX, escape.coverAnchorY);
					wantDepth = escape.coverAnchorZ;
					wantSpeed = 11.5;
				} else {
					wantHeading = range < 6500.0 ? clearHeading(brg + Math.PI, 900.0)
							: clearHeading(brg + flankSide * Math.toRadians(90.0), 900.0);
					wantSpeed = range < 5000.0 ? 12.0 : 6.0;
					wantDepth = stealthDepth;
				}
				propMode = range < 4800.0 ? Helm.PropMode.CRUISE : Helm.PropMode.SILENT_GLIDE;
				wantPing = range < 5200.0;

			} else if (enemyDry) {
				// Enemy has 0 torpedoes left -> run them down at FLANK speed and execute them!
				mode = "FINISH";
				wantHeading = range > 1200.0 ? navigateTo(ex, ey)
						: clearHeading(brg + flankSide * Math.toRadians(55.0), 500.0);
				wantSpeed = Geo.SUB_MAX_SPEED;
				propMode = Helm.PropMode.FLANK;

			} else if (oneWayMirror) {
				// ONE-WAY ACOUSTIC MIRROR AMBUSH!
				// We hear their 220 dB pings through the ridge while they CANNOT see us!
				// Glide quietly in safe beam/quarter aspect behind the rock, drawing them bow-on!
				mode = "MIRROR";
				propMode = Helm.PropMode.SILENT_GLIDE;
				wantSpeed = 5.5;
				wantDepth = Math.max(-250.0, Math.min(-150.0, chart.ceilingAt(x, y) + 52.0));
				wantHeading = safeClearHeading(brg + flankSide * Math.toRadians(102.0), 800.0, brg, enemyDry);

			} else if (!comfortable && !isEndgameMatador(range, unseen)) {
				// ALWAYS prioritize comfortable safety BEFORE kiting/herding — EXCEPT during Endgame
				// Matador Press (enemy down to final 1-2 torps, WE are proven escapable with >=1050m
				// wide-open sea room -> press to the escapable edge to force them dry or cornered!)
				mode = "HOLD";
				double holdAngle = (intel.enemyRuns == 1 && range > 3250.0 && Math.hypot(x, y) < 4200.0)
						? Math.toRadians(106.0) : Math.toRadians(122.0);
				wantHeading = safeClearHeading(brg + flankSide * holdAngle, 900.0, brg, enemyDry);
				wantSpeed = 13.0;
				propMode = Helm.PropMode.CRUISE;

			} else if (shouldAcousticKite(range, closingRate, unseen)) {
				// SIREN TRAP (ACOUSTIC KITING):
				// Only kite when we have ample center sea room (never kite ourselves into the wall!)
				// and enemy is actively charging (>4.2 m/s) or beside a physical island bastion.
				mode = "KITE";
				propMode = Helm.PropMode.LOUD_BAIT;
				double kiteAngle = (range < 3250.0) ? Math.toRadians(130.0) : Math.toRadians(116.0);
				if (escape.hasCoverAnchor && escape.coverIsPhysicalIsland && escape.coverTimeSec < 85.0) {
					double toCov = Geo.bearing(x, y, escape.coverAnchorX, escape.coverAnchorY);
					double relCov = Math.abs(Geo.angleDiff(brg, toCov));
					if (relCov >= Math.toRadians(105.0)) {
						wantHeading = safeClearHeading(toCov, 750.0, brg, enemyDry);
					} else {
						wantHeading = safeClearHeading(brg + flankSide * kiteAngle, 850.0, brg, enemyDry);
					}
				} else {
					wantHeading = safeClearHeading(brg + flankSide * kiteAngle, 850.0, brg, enemyDry);
				}
				wantSpeed = closingRate > 4.5 ? 12.2 : 13.5;
				wantDepth = -54.0;

			} else if (range > 4650.0 && !unseen && !distantPassiveTorp) {
				mode = "CLOSE";
				wantHeading = navigateTo(ex, ey);
				wantSpeed = 12.6;
				propMode = Helm.PropMode.CRUISE;

			} else {
				// OBLIQUE STALK, CENTER-CONTROL CORNER-HERDING & ENDGAME MATADOR PRESS:
				// Seize the interior and pressure opponents steadily. When a runner is down to its
				// last 1-2 torps and we have wide-open room (>=1050m) & escapable proof, press in at
				// 56-64 deg to either bait out their final shots (-> FINISH) or pin them into canKill!
				boolean matador = isEndgameMatador(range, unseen);
				// Only treat an enemy as genuinely beached/immobilized if < 0.25 m/s for 24+ fixes (~2 min!)
				boolean stuckEnemy = !unseen && intel.enemy.velocityKnown && intel.enemy.speed() < 0.25
						&& intel.enemy.steadyFixes >= 24 && intel.totalEnemyTorpsEstimated() == 0;
				mode = matador ? "MATADOR" : "HERD";
				double stalkAngle;
				if (unseen) {
					stalkAngle = Math.toRadians(80.0);
				} else if (stuckEnemy && range > 3400.0) {
					stalkAngle = Math.toRadians(36.0);
				} else if (matador) {
					stalkAngle = range > 3350.0 ? Math.toRadians(56.0) : Math.toRadians(66.0);
				} else if (intel.enemyRuns == 1) {
					stalkAngle = range > 3700.0 ? Math.toRadians(62.0) : Math.toRadians(76.0);
				} else {
					stalkAngle = range > 3650.0 ? Math.toRadians(60.0) : Math.toRadians(72.0);
				}
				wantHeading = safeClearHeading(brg + flankSide * stalkAngle, 850.0, brg, enemyDry);
				wantSpeed = matador ? 13.0 : 12.5;
				propMode = Helm.PropMode.CRUISE;
			}

			if (!enemyDry && !urgent && !oneWayMirror && !mode.equals("OPEN") && !mode.equals("SLIP_COV")) {
				wantHeading = preserveEgress(wantHeading, brg, range);
			}

			// SAFE-TURN-THROUGH-STERN GUARD: Never sweep our bow through 0 deg (straight at an
			// armed enemy!) when switching flanks inside 4.8 km — turn cleanly through the stern!
			if (!enemyDry && !mode.equals("CLOSE") && !mode.equals("FINISH") && range < 4800.0) {
				wantHeading = avoidTurningThroughEnemy(wantHeading, brg);
			}

			// 5. Evaluate firing (including island-wrap dogleg ambushes!)
			considerFiring(out, ex, ey, range, brg, enemyDry, hiddenBehindRock);
		}

		if (Double.isNaN(wantHeading)) {
			wantHeading = heading;
			wantSpeed = Math.min(wantSpeed, 3.0);
		}

		// Execute scheduled salvo launches
		continueSalvo(out);

		// Emit active sonar ping if requested and ready
		pingedLastTick = wantPing && in.activeSonarCooldownTicks() == 0;
		if (pingedLastTick) {
			out.activeSonarPing();
		}

		// Drive helm & publish 3D viewer telemetry
		helm.drive(in, out, wantHeading, wantDepth, wantSpeed, propMode, urgent, helmThreatBrg);
		publishTelemetry(out, wantHeading, wantDepth);
	}

	// ── Tactical Decision Helpers ────────────────────────────────────

	/**
	 * Acoustic kiting is devastating when:
	 * 1) We have torpedoes and are in/near the engagement band (2200–4800m),
	 * 2) Enemy is NOT a proven cautious runner who ignores bait (OR enemy is already closing bow-on
	 *    toward us, in which case kiting obliquely widens our asymmetry to an instant kill!),
	 * 3) We are comfortable and have sea room or cover to kite into.
	 */
	/**
	 * Endgame Matador Press: when a cautious runner is down to its last 1-2 torpedoes (&ge;6 used)
	 * and we still have &ge;2 torpedoes + wide-open sea room (&ge;1050m) + proven escapability,
	 * press steadily to the true escapable boundary (~2.9-3.1 km) to force them either to expend
	 * their final shots (instant FINISH) or back into a corner (instant canKill)!
	 */
	private boolean isEndgameMatador(double range, boolean unseen) {
		if (unseen || !escapable || torpedoes < 2 || hpRatio < 0.85) return false;
		// Only apply aggressive Endgame Matador Press against active-pinging cautious runners
		// (we hold crisp live track while forcing their last 1-2 torpedoes in wide-open water!)
		return intel.enemyRuns == 1 && intel.isActivePingingEnemy(tick)
				&& intel.totalEnemyTorpsEstimated() >= 6
				&& range > 2850.0 && range < 4400.0
				&& chart.roomAt(x, y) >= 1050.0 && Math.hypot(x, y) < 4350.0;
	}

	private boolean shouldAcousticKite(double range, double closingRate, boolean unseen) {
		if (unseen || range < 2200.0 || range > 4500.0) return false;
		// NEVER kite ourselves into the outer rim or tight water!
		if (Math.hypot(x, y) > 4300.0 || chart.roomAt(x, y) < 850.0) return false;
		// Only kite when enemy is actively charging (>4.2 m/s), dragging them bow-on into canKill!
		// (Never kite away from a slow 4 m/s TMA stalker — seize the center and corner them instead!)
		if (closingRate > 4.2 && range < 4000.0 && !canKill) {
			return true;
		}
		// Or if non-runner enemy is stalking beside a true physical torpedo-blocking island bastion!
		if (intel.enemyRuns != 1 && range >= 2600.0 && range <= 4100.0
				&& escape.hasCoverAnchor && escape.coverIsPhysicalIsland
				&& escape.coverTimeSec < 75.0 && chart.roomAt(x, y) > 900.0) {
			return true;
		}
		return false;
	}

	/**
	 * Picks the flank side (+1 starboard / -1 port of enemy bearing) using Center-Control
	 * Corner-Herding:
	 * 1) Keeps generous open sea room behind & ahead of us,
	 * 2) Strongly claims the map interior (never letting aggressive opponents pin us to the wall!),
	 * 3) Cuts off off-center runners from retreating back to the center,
	 * 4) Aligns with a true physical island bastion when available.
	 */
	private int chooseTacticalFlank(double enemyBrg, double ex, double ey) {
		double scorePos = 0.0, scoreNeg = 0.0;
		double enemyOffCenter = Math.hypot(ex, ey);
		double selfOffCenter = Math.hypot(x, y);
		double centerWeight = selfOffCenter > 3800.0 ? 0.82 : 0.48;
		double cutX = ex * 0.42, cutY = ey * 0.42;

		for (int s : new int[] {1, -1}) {
			double h = Geo.norm(enemyBrg + s * Math.toRadians(98.0));
			double run = chart.freeRun(x, y, h, 2600.0);
			double px = x + Math.sin(h) * 1350.0, py = y + Math.cos(h) * 1350.0;
			double rm = chart.roomAt(px, py);
			double sc = run * 1.05 + rm * 0.90;

			// Dominant Center-Control & Cut-Off weight: keep US in the open center, herd enemy outward!
			sc -= Math.hypot(px, py) * centerWeight;
			if (enemyOffCenter > 1500.0) {
				sc -= Geo.dist(px, py, cutX, cutY) * 0.34;
			}
			// Bonus for keeping a true physical torpedo-blocking island on our egress flank!
			if (escape.hasCoverAnchor && escape.coverIsPhysicalIsland) {
				double covBrg = Geo.bearing(x, y, escape.coverAnchorX, escape.coverAnchorY);
				double diffCov = Math.abs(Geo.angleDiff(h, covBrg));
				sc += Math.max(0.0, (Math.PI / 2.0 - diffCov)) * 480.0;
			}
			// Mild hysteresis to avoid needless flip-flops
			if (Math.signum(Geo.angleDiff(enemyBrg, heading)) == s) sc += 220.0;

			if (s > 0) scorePos = sc;
			else scoreNeg = sc;
		}
		return scorePos >= scoreNeg ? 1 : -1;
	}

	private boolean gatherActiveThreats() {
		escape.clearThreats();
		boolean any = false;
		for (SonarIntel.Weapon w : intel.weapons) {
			if (!intel.isWeaponThreat(w, tick, x, y)) continue;
			double unseen = (tick - w.tick) * DT;
			double wx, wy;
			if (unseen > 8.0 && w.hostile) {
				// Hostile weapon briefly occluded behind a ridge: assume it may be homing directly
				// toward us instead of flying blindly past, so we never turn back into it!
				double dToSelf = Geo.dist(w.x, w.y, x, y);
				double adv = Math.min(dToSelf * 0.75, 21.0 * unseen);
				double toSelf = Geo.bearing(w.x, w.y, x, y);
				wx = w.x + Math.sin(toSelf) * adv;
				wy = w.y + Math.cos(toSelf) * adv;
			} else {
				wx = w.px(tick);
				wy = w.py(tick);
			}
			escape.addThreat(wx, wy, Math.max(w.hostileFuelLeft(tick), 0.0), TORP_SPEED);
			any = true;
		}
		return any;
	}

	private void assessEscape(double ex, double ey, double brg, double range, boolean enemyDry, double delay) {
		if (enemyDry) {
			escapable = comfortable = true;
			return;
		}
		double closer = Math.min(580.0, range * 0.24);
		double comfMargin = chart.roomAt(x, y) < 900.0 ? 17.5 : 13.5;
		escape.clearThreats();
		escape.addThreat(ex - Math.sin(brg) * closer, ey - Math.cos(brg) * closer, Geo.TORP_FUEL_SECONDS, 23.5);
		comfortable = escape.plan(x, y, heading, speed, hpRatio, delay, comfMargin, false);
		if (comfortable) {
			escapable = true;
			return;
		}
		escape.clearThreats();
		escape.addThreat(ex, ey, Geo.TORP_FUEL_SECONDS, 23.2);
		escapable = escape.plan(x, y, heading, speed, hpRatio, 5.0, 10.0, true);
		if (!escapable) {
			boolean routeExhausted = runLen == 0 || Double.isNaN(followEscapeRoute())
					|| !chart.clearLine(x, y, runX[runIdx], runY[runIdx], 5.5f);
			if (routeExhausted || (tick - openRoutePlanTick) >= 50 * 5) {
				adoptEscapeRoute();
				openRoutePlanTick = tick;
			}
		}
	}

	private void assessShot(double ex, double ey, double brg) {
		canKill = straightHit = nearMiss = targetCornered = false;
		if (intel.enemy.steadyFixes < 2 && intel.enemy.sigma > 320.0) return;

		double eh = (intel.enemy.velocityKnown && intel.enemy.speed() > 0.8)
				? intel.enemy.heading() : Geo.norm(brg + Math.PI);
		double es = intel.enemy.velocityKnown ? intel.enemy.speed() : 4.0;
		double ehp = Geo.clamp(intel.enemyHp / config.startingHp(), 0.05, 1.0);
		double range = Geo.dist(x, y, ex, ey);

		// Honest anyFreeRun cornering + realistic stagger/coast fuel margin against fast runners
		double fuelBudget = Geo.TORP_FUEL_SECONDS - 21.0;
		if (intel.enemyRuns == 1 && ehp > 0.75 && range > 3600.0) {
			fuelBudget -= 6.0;
		}
		canKill = duelSim.simulate(x, y, heading, speed + 3.0, ex, ey, eh, es, ehp, true, 1.5, fuelBudget);
		targetCornered = duelSim.targetCornered;
		nearMiss = !canKill && duelSim.closest < 420.0;
		straightHit = canKill || (duelSim.simulate(x, y, heading, speed + 3.0, ex, ey, eh, es, ehp, false, 0.0,
				Geo.TORP_FUEL_SECONDS - 14.0) && duelSim.hitTime < 185.0);
	}

	private void considerFiring(SubmarineOutput out, double ex, double ey, double range, double brg,
			boolean enemyDry, boolean hiddenBehindRock) {
		if (torpedoes <= 0 || salvoLeft > 0 || intel.enemyDead || range < 420.0) return;
		// Never expend our final torpedo against an armed, healthy opponent (1 hit cannot kill >650 HP,
		// and going DRY surrenders deterrence!)
		if (torpedoes == 1 && !enemyDry && intel.enemyHp > 650.0) return;
		if (intel.enemy.activeAgeSec(tick) > 7.5 && intel.enemy.sigma > 360.0) return;
		// Hard long-range discipline: never throw torpedoes into the void beyond 4.1 km!
		if (range > 4100.0) return;
		if (enemyDry && range > 2800.0) return;

		double closing = -(intel.enemy.vx * Math.sin(brg) + intel.enemy.vy * Math.cos(brg));
		boolean cornerBreak = !escapable && !enemyDry && torpedoes > 3 && range < 3300.0 && closing > -1.0
				&& (intel.enemyRuns == 1 || intel.totalEnemyTorpsEstimated() > 0);
		if ((tick - lastSalvoStartTick) < 50 * 22
				|| (intel.ownWeaponsRunning(tick) > 0 && !cornerBreak)
				|| (cornerBreak && (tick - lastSalvoStartTick) < 50 * 85)) {
			return;
		}

		boolean directClear = chart.torpDirectClear(x, y, ex, ey);
		boolean doglegViable = false;
		double dogDist = range;
		if (!directClear) {
			if (range >= 2650.0) return;
			if (tick - doglegAssessedTick >= 40) {
				cachedDogDist = chart.planTorpDogleg(x, y, ex, ey);
				cachedDoglegViable = cachedDogDist < 3050.0 && chart.torpWpCount > 0;
				doglegAssessedTick = tick;
			}
			if (cachedDoglegViable) {
				doglegViable = true;
				dogDist = cachedDogDist;
			} else {
				return;
			}
		}

		boolean steadyVel = intel.enemy.velocityKnown && (intel.enemy.steadyFixes >= 4 || range < 2200.0);
		boolean fire = false;
		int count = 2;

		if (doglegViable) {
			// Island-wrap ambush! Enemy has zero LOS until the torpedo pops around the corner!
			fire = (dogDist < 2550.0) || (closing > 1.5 && dogDist < 2950.0);
			count = (intel.enemyHp <= 500.0) ? 1 : 2;
		} else if (canKill) {
			fire = true;
			count = (intel.enemyHp <= 490.0 && range < 1850.0) ? 1 : 2;
		} else if (cornerBreak) {
			// Enemy has cornered us -> fire 1 forcing torpedo to make a runner break off!
			fire = true;
			count = 1;
		} else if (enemyDry) {
			fire = range < 2150.0;
			count = (intel.enemyHp <= 490.0) ? 1 : 2;
		} else if (intel.enemyRuns == 1) {
			// Against a proven runner: save ammo for real kills, island doglegs, truly immobilized
			// targets (<0.25 m/s for 24+ fixes), or a single forcing corner-pressure shot with surplus!
			boolean stuckTarget = steadyVel && intel.enemy.speed() < 0.25 && intel.enemy.steadyFixes >= 24 && range < 3800.0;
			boolean cornerForce = nearMiss && straightHit && targetCornered && torpedoes >= 5 && range < 2900.0;
			fire = stuckTarget || cornerForce;
			count = stuckTarget ? 2 : 1;
		} else if (intel.enemyRuns == -1) {
			fire = straightHit && steadyVel && range < 3950.0;
			count = 2;
		} else {
			// Unknown opponent: send ONE sharp probing torpedo to test if they run (saves 7 torps!)
			boolean stuckTarget = steadyVel && intel.enemy.speed() < 0.25 && intel.enemy.steadyFixes >= 24 && range < 3800.0;
			fire = stuckTarget || (straightHit && steadyVel && range < 3500.0 && (closing > 1.2 || range < 2950.0));
			count = stuckTarget ? 2 : 1;
		}

		// Protect our final 2 reserve torpedoes against armed opponents so we never go DRY on low-odds tail chases
		if (fire && torpedoes <= 2 && !enemyDry) {
			boolean highConf = (doglegViable && dogDist < 2500.0)
					|| (canKill && (range < 3350.0 || targetCornered || intel.enemyHp <= 550.0
							|| (duelSim.hitTime > 0 && duelSim.hitTime < 175.0)));
			if (!highConf) return;
		}

		if (!fire) return;

		out.publishFiringSolution(new FiringSolution(ex, ey,
				intel.enemy.velocityKnown ? intel.enemy.heading() : Double.NaN,
				intel.enemy.velocityKnown ? intel.enemy.speed() : -1.0,
				canKill ? 1.0 : 0.7));

		salvoUseDogleg = doglegViable;
		salvoLeft = Math.min(count, torpedoes);
		salvoTotal = salvoLeft;
		nextShotTick = tick;
		lastSalvoStartTick = tick;
		salvoEgressHeading = Geo.norm(brg + Math.PI);
	}

	/**
	 * Disciplined evade counter-punch: while fleeing an enemy torpedo (stealth already zero),
	 * snap-fire ONLY when the counter-shot is genuinely lethal or punishes a close-in hunter.
	 */
	private void considerEvadeCounterPunch(SubmarineOutput out) {
		if (torpedoes <= 0 || salvoLeft > 0 || intel.enemyDead || !intel.enemy.valid) return;
		boolean enemyDry = intel.isEnemyDry();
		if (torpedoes == 1 && !enemyDry && intel.enemyHp > 650.0) return;
		if (intel.ownWeaponsRunning(tick) > 0 || (tick - lastSalvoStartTick) < 50 * 42) return;
		if (intel.enemy.activeAgeSec(tick) > 8.5) return;

		double ex = intel.enemy.px(tick), ey = intel.enemy.py(tick);
		double range = Geo.dist(x, y, ex, ey);
		if (range < 450.0 || range > 3050.0) return;
		if (!chart.torpDirectClear(x, y, ex, ey)) return;

		double brg = Geo.bearing(x, y, ex, ey);
		double closing = -(intel.enemy.vx * Math.sin(brg) + intel.enemy.vy * Math.cos(brg));
		assessShot(ex, ey, brg);
		if (torpedoes <= 2 && !enemyDry && !(canKill && (range < 2600.0 || intel.enemyHp <= 550.0))) return;
		boolean worthCounter = canKill
				|| (intel.enemyRuns != 1 && straightHit && intel.enemy.steadyFixes >= 4 && range < 2750.0)
				|| (range < 2000.0 && closing > 3.0 && torpedoes > 3);
		if (!worthCounter) return;

		salvoUseDogleg = false;
		salvoLeft = Math.min(canKill ? 2 : 1, torpedoes);
		salvoTotal = salvoLeft;
		nextShotTick = tick;
		lastSalvoStartTick = tick;
		salvoEgressHeading = heading;
	}

	private void continueSalvo(SubmarineOutput out) {
		if (salvoLeft <= 0 || tick < nextShotTick || !intel.enemy.valid) return;
		if (torpedoes <= 0 || intel.enemyDead) {
			salvoLeft = 0;
			return;
		}
		// Never launch a torpedo straight into a cliff in front of our bow (point-blank rock blast!)
		double bowSx = Math.sin(heading), bowSy = Math.cos(heading);
		for (double d = 25.0; d <= 125.0; d += 15.0) {
			if (terrain.elevationAt(x + bowSx * d, y + bowSy * d) > z - 12.0) {
				nextShotTick = tick + 25;
				return;
			}
		}
		double ex = intel.enemy.px(tick);
		double ey = intel.enemy.py(tick);
		double ez = intel.enemy.z;
		double fuse = chooseOptimalFuse();

		Mission m = new Mission();
		m.tx = ex;
		m.ty = ey;
		m.tz = ez;
		m.tvx = intel.enemy.velocityKnown ? intel.enemy.vx : 0.0;
		m.tvy = intel.enemy.velocityKnown ? intel.enemy.vy : 0.0;
		m.uncertainty = Math.max(100.0, intel.enemy.sigma + 14.0 * intel.enemy.activeAgeSec(tick));
		m.ox = x;
		m.oy = y;
		m.ovx = speed * Math.sin(heading);
		m.ovy = speed * Math.cos(heading);
		m.escHeading = salvoEgressHeading;
		m.fuseRadius = fuse;
		int shotIdx = salvoTotal - salvoLeft;
		m.spread = shotIdx == 0 ? 0.0 : (shotIdx % 2 == 1 ? 90.0 : -90.0);
		m.launchTick = tick;

		if (salvoUseDogleg) {
			double d = chart.planTorpDogleg(x, y, ex, ey);
			if (Double.isFinite(d) && chart.torpWpCount > 0) {
				m.wpCount = Math.min(5, chart.torpWpCount);
				for (int i = 0; i < m.wpCount; i++) {
					m.wpX[i] = chart.torpWpX[i];
					m.wpY[i] = chart.torpWpY[i];
				}
			}
		}

		out.launchTorpedo(new TorpedoLaunchCommand(Geo.bearing(x, y, ex, ey), 0.0, fuse, m.encode()));
		intel.noteOwnLaunch(tick, x, y, fuse);
		salvoLeft--;
		// 5.2s stagger: prevents double-fuse waste while ensuring the second finishes the crippled target!
		nextShotTick = tick + 260;
	}

	/**
	 * Optimal dynamic proximity fuse: widest radius that still guarantees a clean 2-hit kill on
	 * healthy targets (~15.7m -> 564 dmg x2 = 1128 dmg!) or 1-hit kill on damaged targets (capped
	 * at 22.5m for generous friendly-fire margin).
	 */
	private double chooseOptimalFuse() {
		double hp = Math.max(intel.enemyHp, 30.0);
		double blast = config.blastRadius();
		double single = blast * (1.0 - Math.sqrt(hp / 1200.0)) - 1.5;
		// 14.8m on healthy 1000 HP target -> 595 dmg x 2 = 1190 dmg (guaranteed 2-hit kill!)
		double pair = blast * (1.0 - Math.sqrt(hp / 2400.0)) - 2.9;
		double fuse = (single >= 12.0 ? single : pair);

		// Safe separation at 5 seconds when owner proximity-fuse exemption expires
		double v0 = Math.max(speed, 0.0) + 3.0;
		double a0 = 0.5 * Math.log((23.0 + v0) / Math.max(23.0 - v0, 0.01));
		double run = 133.3 * Math.log(Math.cosh(a0 + 0.8625) / Math.cosh(a0));
		double sep = run - 5.0 * Math.min(Geo.SUB_MAX_SPEED, Math.max(speed, 0.0) + 1.2);
		fuse = Math.min(fuse, Math.min(22.5, sep - 12.0));

		return Geo.clamp(fuse, config.minFuseRadius(), Math.min(config.maxFuseRadius(), 22.5));
	}

	// ── Navigation & Route Helpers ───────────────────────────────────

	private double navigateTo(double gx, double gy) {
		boolean moved = Double.isNaN(navGoalX) || Geo.dist(gx, gy, navGoalX, navGoalY) > 350.0;
		boolean need = navLen == 0 || navIdx >= navLen || moved || (tick - navPlanTick) > 50 * 40;
		if (need) {
			if (chart.planSubRoute(x, y, gx, gy)) {
				navLen = Math.min(chart.routeLength, navX.length);
				System.arraycopy(chart.routeX, 0, navX, 0, navLen);
				System.arraycopy(chart.routeY, 0, navY, 0, navLen);
				navIdx = 0;
			} else {
				navX[0] = gx;
				navY[0] = gy;
				navLen = 1;
				navIdx = 0;
			}
			navGoalX = gx;
			navGoalY = gy;
			navPlanTick = tick;
		}
		while (navIdx < navLen - 1 && Geo.dist(x, y, navX[navIdx], navY[navIdx]) < 260.0) {
			navIdx++;
		}
		return Geo.bearing(x, y, navX[navIdx], navY[navIdx]);
	}

	/** Keeps room for an escape turn when an engagement course would take us toward the rim. */
	private double preserveEgress(double preferred, double enemyBearing, double range) {
		double edge = area.distanceToBoundary(x, y);
		if (edge > 2400.0 || range > 5500.0) return preferred;
		double projectedEdge = area.distanceToBoundary(x + 1100.0 * Math.sin(preferred),
				y + 1100.0 * Math.cos(preferred));
		if (projectedEdge > 1450.0 || projectedEdge >= edge) return preferred;

		double best = preferred;
		double bestScore = Double.NEGATIVE_INFINITY;
		for (int offset = -6; offset <= 6; offset++) {
			double candidate = preferred + Math.toRadians(15.0 * offset);
			double aspect = Math.abs(Geo.angleDiff(enemyBearing, candidate));
			if (aspect < Math.toRadians(82.0) || chart.freeRun(x, y, candidate, 1100.0) < 1100.0) continue;
			double turn = Math.abs(Geo.angleDiff(heading, candidate));
			double margin = area.distanceToBoundary(x + 1100.0 * Math.sin(candidate),
					y + 1100.0 * Math.cos(candidate));
			double score = Math.min(1800.0, margin) - 320.0 * turn - 25.0 * Math.abs(offset);
			if (score > bestScore) {
				bestScore = score;
				best = candidate;
			}
		}
		return Geo.norm(best);
	}

	private double clearHeading(double preferred, double minRun) {
		if (!chart.passable(x, y) && area.distanceToBoundary(x, y) < SeaChart.BOUNDARY_BLOCK + 80.0) {
			return Geo.bearing(x, y, 0.0, 0.0);
		}
		for (int i = 0; i <= 12; i++) {
			double off = Math.toRadians(15.0) * i;
			if (chart.freeRun(x, y, preferred + off * flankSide, minRun) >= minRun) {
				return Geo.norm(preferred + off * flankSide);
			}
			if (i > 0 && chart.freeRun(x, y, preferred - off * flankSide, minRun) >= minRun) {
				return Geo.norm(preferred - off * flankSide);
			}
		}
		return Geo.norm(preferred);
	}

	/**
	 * Like {@link #clearHeading}, but refuses to deflect bow-on (&lt; 65 deg) toward an armed enemy
	 * unless no safer obstacle-free heading exists.
	 */
	private double safeClearHeading(double preferred, double minRun, double enemyBrg, boolean enemyDry) {
		if (enemyDry) return clearHeading(preferred, minRun);
		if (!chart.passable(x, y) && area.distanceToBoundary(x, y) < SeaChart.BOUNDARY_BLOCK + 80.0) {
			return Geo.bearing(x, y, 0.0, 0.0);
		}
		double minOffEnemy = Math.toRadians(65.0);
		double[] runs = {minRun, Math.min(minRun * 0.5, 450.0)};
		for (double rReq : runs) {
			for (int i = 0; i <= 12; i++) {
				double off = Math.toRadians(15.0) * i;
				double h1 = Geo.norm(preferred + off * flankSide);
				if (Math.abs(Geo.angleDiff(enemyBrg, h1)) >= minOffEnemy && chart.freeRun(x, y, h1, rReq) >= rReq) {
					return h1;
				}
				if (i > 0) {
					double h2 = Geo.norm(preferred - off * flankSide);
					if (Math.abs(Geo.angleDiff(enemyBrg, h2)) >= minOffEnemy && chart.freeRun(x, y, h2, rReq) >= rReq) {
						return h2;
					}
				}
			}
		}
		return clearHeading(preferred, minRun);
	}

	/**
	 * Prevents flank flips from turning our bow THROUGH the enemy's bearing (0 deg aspect!).
	 * If the shortest angular path from current {@code heading} to {@code targetHeading} crosses
	 * directly across {@code enemyBrg}, steers through the stern (180 deg away) instead.
	 */
	private double avoidTurningThroughEnemy(double targetHeading, double enemyBrg) {
		double curRel = Geo.angleDiff(enemyBrg, heading);
		double tgtRel = Geo.angleDiff(enemyBrg, targetHeading);
		// Only intervene if target is safely off the enemy (>=68 deg) and we'd swing across the bow!
		if (Math.abs(tgtRel) < Math.toRadians(68.0)) return targetHeading;
		if (curRel * tgtRel < 0.0 && Math.abs(curRel) + Math.abs(tgtRel) < Math.PI) {
			// Shortest turn crosses 0 deg (pointing right at the enemy)! Turn through stern instead!
			double sternSide = curRel >= 0.0 ? 1.0 : -1.0;
			return Geo.norm(enemyBrg + sternSide * Math.toRadians(155.0));
		}
		return targetHeading;
	}

	private void adoptEscapeRoute() {
		runLen = Math.min(escape.routeLength, runX.length);
		System.arraycopy(escape.routeX, 0, runX, 0, runLen);
		System.arraycopy(escape.routeY, 0, runY, 0, runLen);
		runIdx = 0;
	}

	private double followEscapeRoute() {
		while (runIdx < runLen - 1 && Geo.dist(x, y, runX[runIdx], runY[runIdx]) < 260.0) {
			runIdx++;
		}
		if (runIdx >= runLen) return Double.NaN;
		if (runIdx == runLen - 1 && Geo.dist(x, y, runX[runIdx], runY[runIdx]) < 150.0) return Double.NaN;
		return Geo.bearing(x, y, runX[runIdx], runY[runIdx]);
	}

	private double fallbackFlee(double suspectBearing) {
		SonarIntel.Weapon closest = intel.closestHostileWeapon(tick, x, y);
		double threatBrg = Double.NaN;
		if (closest != null) {
			threatBrg = Geo.bearing(x, y, closest.px(tick), closest.py(tick));
		} else if (Double.isFinite(suspectBearing)) {
			threatBrg = suspectBearing;
		} else if (intel.enemy.valid) {
			threatBrg = Geo.bearing(x, y, intel.enemy.px(tick), intel.enemy.py(tick));
		}
		if (Double.isFinite(threatBrg)) {
			return safeClearHeading(Geo.norm(threatBrg + Math.PI), 750.0, threatBrg, false);
		}
		return clearHeading(heading, 750.0);
	}

	// ── 3D Viewer Telemetry ──────────────────────────────────────────

	private void publishTelemetry(SubmarineOutput out, double wantHeading, double wantDepth) {
		if (intel.enemy.valid) {
			double age = intel.enemy.updateAgeSec(tick);
			double alive = intel.enemyDead ? 0.05 : Geo.clamp(1.0 - age / 140.0, 0.05, 1.0);
			out.publishContactEstimate(new ContactEstimate(intel.enemy.px(tick), intel.enemy.py(tick),
					alive * 0.9, alive, intel.enemy.sigma,
					intel.enemy.velocityKnown ? intel.enemy.heading() : Double.NaN,
					intel.enemy.velocityKnown ? intel.enemy.speed() : -1.0, "enemy"));
			out.publishStrategicWaypoint(new Waypoint(intel.enemy.px(tick), intel.enemy.py(tick), intel.enemy.z, true),
					mode.startsWith("EVADE") || mode.equals("COVER_RUN") ? Purpose.EVADE : Purpose.INTERCEPT);
		}
		if (escape.hasCoverAnchor) {
			out.publishStrategicWaypoint(new Waypoint(escape.coverAnchorX, escape.coverAnchorY, escape.coverAnchorZ,
					false), Purpose.EVADE);
		}
		for (SonarIntel.Weapon w : intel.weapons) {
			if (w.live && !w.own) {
				out.publishContactEstimate(new ContactEstimate(w.px(tick), w.py(tick), 0.85, 1.0, 65.0,
						Double.NaN, 22.0, "torp"));
			}
		}
		if (mode.startsWith("EVADE") || mode.equals("COVER_RUN") || mode.equals("OPEN") || mode.equals("SLIP_COV")) {
			for (int i = runIdx; i < runLen; i++) {
				out.publishWaypoint(new Waypoint(runX[i], runY[i], wantDepth, i == runIdx));
			}
		} else {
			out.publishWaypoint(new Waypoint(x + Math.sin(wantHeading) * 400.0, y + Math.cos(wantHeading) * 400.0,
					Math.max(wantDepth, helm.floorCeilingZ), true));
		}

		if ((tick & 7) == 0) {
			double r = intel.enemy.valid ? Geo.dist(x, y, intel.enemy.px(tick), intel.enemy.py(tick)) : -1.0;
			out.setStatus(String.format(Locale.ROOT, "%s R%.0f %s%s%s%s e%d h%d", mode, r,
					escapable ? "S" : "-", comfortable ? "M" : "-",
					canKill ? "K" : (straightHit ? "k" : "-"),
					escape.hasCoverAnchor ? "C" : "-",
					intel.totalEnemyTorpsEstimated(), intel.ownHits));
		}
	}
}
