# Greystone (`searobots-greystone`)

**Greystone** (`GS`) is a pure-Java 25 autonomous attack submarine and homing torpedo commander built for the **SeaRobots Open League**.

## Tactical Doctrine

Greystone is engineered around planning terrain geometry *before* torpedo exchanges begin, enforcing asymmetric firing envelopes, and never surrendering sea room:

1. **Plan Cover Before Shots Fly (`SeaChart` + `TacticalEscape`)**
   - Builds a dual 100 m tactical atlas at match start: dilated submarine navigable water (keeping `-58 m..-82 m` saddles passable so narrow ridges never trap the boat in isolated basins), conservative own-torpedo water (`<= -10 m`), and true surface-island enemy torpedo blockers (`<= -4 m`).
   - Continuously scouts pre-engagement true-island hiding pockets (`coverAnchor`) and blends bounded exact torpedo wave-front arrival fields with continuous Euclidean open-water escape rays so escape routes exploit real island shields without losing speed to grid doglegs.
2. **Siren-Trap Acoustic Kiting (`KITE`) & Center-Control Corner-Herding (`HERD`)**
   - When facing hunters with open interior sea room (`room >= 850 m`), engages `LOUD_BAIT` propulsion to pull closing enemies bow-on into Greystone's asymmetric shoot-on-the-run kill envelope while steaming obliquely toward cover or open water.
   - Seizes the interior center of the battle area to herd stealth stalkers and runners toward corners and map edges, while preserving escape-turn clearance whenever an engagement course approaches the map rim.
3. **One-Way Acoustic Mirror (`MIRROR`) & Silent Island-Wrap Doglegs**
   - Exploits the 2x-vs-1x terrain occlusion asymmetry behind rock shoulders against active-pinging opponents: glides silently (`SILENT_GLIDE`) while listening to 220 dB pings through the ridge, then launches 5-waypoint dogleg torpedoes that hold active pings until clearing the island shoulder.
4. **Lateral-Clear Zero-Fuel Coast-Turn Torpedoes (`GreystoneTorpedo`)**
   - Runs straight out of the tube (`>= 4.5 s && ownerRange > 85 m`) with dual-hull target/launcher active disambiguation and a `125 m` bow-cliff launch guard.
   - Once laterally clear (`>= 48°` off launch heading and `> 155 m` from launcher, or `>= 11 s && >= 340 m`), drops throttle to `0.0` during sharp launch turns, island-avoidance detours, and terminal re-attacks — cutting turn radius, conserving 100% of its 240 s powered endurance (+200–275 m effective range), and tracking target depth across the thermocline once locked.
   - Sizes proximity fuses dynamically to the widest guaranteed 2-hit kill radius (`~14.8 m` on a healthy 1000 HP target, or 1-hit finisher radius on damaged targets) with post-CPA manual detonation fallback.
5. **Exact Engine-Verified Ammo Accounting & Endgame Matador Press (`SonarIntel`)**
   - Tracks enemy torpedo expenditure with one-echo-per-track active weapon association, coast-turn fuel buffers, and deduplicated `ExplosionEvent.torpedoId()` accounting plus a 245 s silent-salvo flush window so Greystone never double-counts occluded salvos or rushes prematurely into an armed opponent.
   - Reserves a final deterrence torpedo against healthy armed opponents and, once an enemy is down to its final torpedoes in wide-open water, applies `MATADOR` pressure to force them dry before executing a 15 m/s `FLANK` `FINISH`.

## Architecture (`src/main/java/se/hirt/searobots/sub/greystone/`)

9 self-contained source files (~180 KB total; Open League limits: 64 files / 512 KB), zero external dependencies beyond `searobots-api`:

| File | Responsibility |
|---|---|
| `GreystoneSubmarine.java` | Main commander state machine (`EVADE`, `COVER_RUN`, `JUKE`, `OPEN`, `HOLD`, `MIRROR`, `KITE`, `HERD`, `MATADOR`, `FINISH`, `SEARCH`), salvo firing, dynamic fuse, and 3D viewer telemetry |
| `GreystoneTorpedo.java` | Autonomous homing torpedo: tube runout, dual-hull anti-friendly-fire, silent island doglegs, zero-fuel coast-turn, 3D slope-pitch avoidance, post-CPA detonation |
| `SeaChart.java` | 100 m submarine/torpedo terrain atlas, chamfer sea-room & island cover fields, connected components, A* sub routing, and 5-waypoint torpedo dogleg planner |
| `TacticalEscape.java` | Bounded exact torpedo arrival Dijkstra over `enemyTorpPassable`, continuous Euclidean escape rays, and pre-planned cover anchor scouting |
| `Helm.java` | Lag-compensated hydrodynamic autopilot, 64 s curved terrain rollout, damage-scaled tangent-friendly boundary guard, `SILENT_GLIDE` / `LOUD_BAIT` propulsion |
| `SonarIntel.java` | Active/passive submarine & torpedo separation, adaptive LS velocity fit, Levenberg-Marquardt bearings-only TMA, launch-transient detection, exact ammo tracking, area sweep lookout |
| `EngagementSim.java` | 2D forward kinematic rollout modeling Greystone's coast-turn torpedo vs honest terrain/boundary-evading targets |
| `Mission.java` | Compact semicolon-encoded launch brief with target/owner kinematics and up to 5 dogleg waypoints |
| `Geo.java` | Shared hydrodynamic, 3D intercept, CPA, ellipsoid hull distance, terrain occlusion, and self-noise math |

## Verification & 17-Game Built-In Gauntlet Results

### Open League Pre-Flight & Navigation Safety
- **Open League Pre-Flight (`LeaguePreflight`)**: **PASS** on SeaRobots **`0.1.4`** — `9 files -> 14 classes`, `name="Greystone"`, `shortName="GS"`, zero forbidden APIs.
- **Unit & Integration Tests (`mvn test`)**: **4/4 PASS** on SeaRobots **`0.1.4`**.
- **Solo Navigation (`16 maps × 25 m`)**: **16/16 clean** (`0 damage, 0 forfeits`) on SeaRobots **`0.1.4`**.

### SeaRobots `0.1.4` — Dual-Seed 17-Game Gauntlets (136 Total Matches)
17 games per built-in opponent (alternating standard/swapped spawns, 120-minute match cap, league CPU limits) on two independent master seeds (`353f7f45e15e3552` and `6d5b0c2fa3e98617`):

| Opponent | Seed `353f7f45e15e3552` (17g) | Seed `6d5b0c2fa3e98617` (17g) | Combined (34g) | Decisive Win % | Forfeits |
|---|---:|---:|---:|---:|---:|
| **Claude** (built-in) | 16–0–1 | 17–0–0 | **33–0–1** | 100.0% | 0 |
| **Default** (built-in) | 17–0–0 | 14–0–3 | **31–0–3** | 100.0% | 0 |
| **Codex** (built-in) | 14–1–2 | 14–0–3 | **28–1–5** | 96.6% | 0 |
| **Gemini** (built-in) | 11–2–4 | 14–2–1 | **25–4–5** | 86.2% | 0 |
| **TOTAL** | **58–3–7** (Net +55) | **59–2–7** (Net +57) | **117–5–14 (Net +112)** | **95.9%** | **0** |

Peak single-match CPU across all 136 matches: `7,859 ms` (limit `30,000 ms`).

## Building, Testing & Running Simulations

```bash
# Run unit tests, Open League pre-flight, and registration manifest check (SeaRobots 0.1.4)
mvn test
mvn -Pcheck
mvn -Pmanifest

# Watch a live 3D match
mvn -Pwatch -Dopponent=gemini -Dspeed=8

# Run a 17-game sparring series via LeagueSparringRunner
mvn -Pmatch33 -Dopponent=gemini -Dgames=17

# Run a 17-game built-in gauntlet via GreystoneLab (use ';' instead of ':' on Windows)
mvn test-compile
java -cp target/classes:target/test-classes:<searobots-api.jar>:<searobots-engine.jar> \
  se.hirt.searobots.sub.greystone.lab.GreystoneLab gauntlet \
  --targets builtins --games 17 --seed 353f7f45e15e3552 --threads 16
```

## License

BSD-3-Clause — see [LICENSE](LICENSE).
