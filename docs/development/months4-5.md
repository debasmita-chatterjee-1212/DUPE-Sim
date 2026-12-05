# DUPE-Sim Months 4–5 — Terrain dynamics (T2) and slip calibration

**Goal:** traction that depends on *where* the robot is (terrain classes) and *when*
(wetness events such as rain), applied inside the physics loop, plus a measured table that
links compliance values to real slip.

**Gate:** the ramp calibration table is complete, and in `rain_onset` the slip and speed
change visibly at the scheduled time (30–40 s), while `terrain_dry` with the same seed does not.

## What's new

| Item | What it does |
| --- | --- |
| `dupe_sim_terrain` (new, C++) | gz-sim world system `TerrainDynamics`. Every physics step it finds each wheel's terrain class and wetness and sets its slip compliance = lerp(dry, wet, wetness). Writes ground truth to `terrain_<ts>.csv`. |
| Scenario `terrain:` section | Classes (dry/wet compliance), regions (circle/rect, later overrides earlier), rain events (start time, ramp, area) |
| `world:=ramp ramp_deg:=N` | Flat ground + one straight 14 m ramp of N degrees, starting 3 m ahead of the robot |
| Scenarios | `ramp_climb` (calibration), `terrain_dry` and `rain_onset` (same route and map; rain at 30 s only in the second) |
| `calibrate_slip.py` | Sweeps slope × compliance on the ramp, writes the slip table |
| `terrain_timeline.py` | 5-s windows of terrain class, wetness, compliance next to the robot's slip, speed and drift |

Terrain values in `terrain_dry`/`rain_onset` are **placeholders** until the calibration has run.

**Known limitation (Gazebo Harmonic):** the friction coefficient μ cannot be changed at
runtime, so traction is varied through slip compliance only (μ = 1 throughout).

## 1. Install and build

Drag `dupe_sim_weeks4-5.zip` into `\\wsl.localhost\Ubuntu-24.04\home\debuc\projects\dupe_sim`:

```bash
cd ~/projects/dupe_sim
unzip -o dupe_sim_weeks4-5.zip && rm dupe_sim_weeks4-5.zip
find . -name "*Zone.Identifier" -delete
chmod +x dupe_sim_ws/src/*/scripts/*.py
cd dupe_sim_ws && colcon build && source install/setup.bash
```

This is the first C++ Gazebo plugin in the project: if `dupe_sim_terrain` fails to build,
paste the first error block.

## 2. Smoke test: does the plugin load and control the wheels?

```bash
ros2 launch dupe_sim_gazebo sim.launch.py scenario:=rain_onset headless:=true 2>&1 | grep -E "TerrainDynamics|scenario finished|Error|error"
```

Expect:

```
[TerrainDynamics] 3 classes, 2 regions, 1 wetness events, 2 wheels, logging to ...
[TerrainDynamics] controlling ugv_01::left_wheel
[TerrainDynamics] controlling ugv_01::right_wheel
... scenario finished at sim t = 60.00 s
```

Then:

```bash
ros2 run dupe_sim_evaluation terrain_timeline.py
```

`wet` should be 0.00 until 30 s, rise through 30–40 s and stay at 1.00; `c_lon` follows the
class and wetness; slip should rise and speed fall after the rain.

## 3. Paired comparison: the effect of rain alone

```bash
ros2 launch dupe_sim_gazebo sim.launch.py scenario:=terrain_dry headless:=true
ros2 run dupe_sim_evaluation terrain_timeline.py
ros2 run dupe_sim_evaluation compare_runs.py --last 2
```

The two runs share seed, route and terrain map, so their timelines should be identical up
to about 30 s and diverge afterwards. `compare_runs` reports how far apart they end up.

## 4. Slip calibration

Quick check first (4 runs, ~4 min):

```bash
ros2 run dupe_sim_evaluation calibrate_slip.py --slopes 0 10 --compliance 0 1
```

Then the full sweep (5 slopes × 5 compliance values, ~25 min, unattended; finished runs are
skipped if you restart it):

```bash
ros2 run dupe_sim_evaluation calibrate_slip.py
```

It prints a table of median longitudinal slip (rows: slope 0–20°, columns: compliance
0–2) and writes `~/dupe_sim_logs/calibration/calibration.csv`. A `*` marks runs where the
robot did not reach the top of the ramp (it got stuck).

From the table we choose the class values, e.g. "wet grass = compliance giving about 0.3
slip on 10°", and replace the placeholders in the scenarios.

## Acceptance (Weeks 4–5 gate)

| Test | Pass condition |
| --- | --- |
| Plugin loads | Log shows the class/region/event counts and "controlling" both wheels |
| Wetness timing | `wet` = 0 before 30 s, reaches 1 by 40 s (rain_onset) |
| Traction responds | Slip up / speed down after 30 s in rain_onset, not in terrain_dry |
| Paired runs | terrain_dry vs rain_onset identical before 30 s |
| Calibration | Full table, slip increasing with both slope and compliance |
| Repeatability | Two rain_onset runs: `compare_runs --last 2` = 0.0 cm |

## Troubleshooting

| Symptom | Fix |
| --- | --- |
| `dupe_sim_terrain` CMake error about gz-sim | Paste the error; the CMake file tries the ROS vendor names first, then gz-sim8 |
| `Failed to load system plugin [dupe_sim_terrain_dynamics]` | Check `ls ~/projects/dupe_sim/dupe_sim_ws/install/dupe_sim_terrain/lib/dupe_sim_terrain/` shows `libdupe_sim_terrain_dynamics.so` |
| No "controlling" lines | Robot not found: the plugin expects model `ugv_01` with links `left_wheel` / `right_wheel` |
| No `terrain_<ts>.csv` | Scenario has no `terrain:` section (e.g. `circle_climb`); that is expected |
| `another Gazebo is already running` | `pkill -f "gz sim"; pkill -f parameter_bridge` |

**Send back:** the smoke-test lines, both timelines, the `compare_runs` output and the
calibration table.
