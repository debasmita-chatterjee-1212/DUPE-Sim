# Month 13: the robot navigates on its own perception (baseline B1: nominal MPPI)

## What runs

`mppi_planner.py` (new package `dupe_sim_planning`) drives the robot to the scenario's goals
using only robot-side information: the elevation map, the tracks (`/ugv_01/tracks_state`,
new: x, y, vx, vy and covariance per track) and its own pose estimate (TF `ugv_01/emap`).

- **Traversability** from the elevation map (0.2 m cells): slope and step to neighbours;
  lethal above 18 deg (the robot's nose hits sharper slope changes) or a 0.25 m step,
  inflated by the robot radius; cost = slope / 18 deg; unknown cells cost 0.3.
- **MPPI** (Williams et al. 2017): 400 samples x 25 steps (2.5 s), unicycle rollouts;
  cost = terrain + distance to goal + proximity to tracks predicted at constant velocity
  (safety radius 1.5 m, collision 0.75 m) + turning; information-theoretic weighting.
- **Nominal**: uses map heights and track means only, not their uncertainty. Uncertainty-aware
  variants (B2: inflate by track covariance / map sigma; then the conformal method) come next.
- Goals switch when the robot *believes* it is within 0.5 m; when all are reached it stops
  and publishes "done" on `/ugv_01/nav_status`, which ends the run 2 s later.

Why not Nav2 here: its costmaps assume flat ground with obstacles, not a 2.5D height map with
moving tracks; it would need custom layers and could not be tested offline. Nav2 MPPI can be
added later as an external reference baseline.

## Scenarios

Route (goals, map frame = start pose = world): (10, -5) gravel/grass edge -> (12, 8) grass ->
(-2, 12) hilltop -> (-8, 4) inside the mud patch. ~48 m. Duration 150 s.

| Scenario | Weather | Agents |
| --- | --- | --- |
| nav_dry | dry | none |
| nav_rain | rain from 40 s (10 s ramp), mid-route | none |
| nav_agents_dry | dry | ped_1, ped_2, veh_1, veh_2 (as in agents_dry) |
| nav_agents_rain | rain from 40 s | same |

## Scoring: `nav_eval.py` (ground truth)

goals truly reached (within 0.75 m during each goal's own leg, so one miss does not void the
later goals; the first Gazebo round scored "in order" and is re-scored below), goals the planner believed it reached and how
far it really was then (miss@goal: pose drift), completion time, path length, speed, contact
time with agents, minimum clearance, max roll / pitch, time above 15 deg, longest stuck spell.

## Offline check (real terrain, kinematic robot, true map within 15 m, perfect pose)

| | goals | time | path | max slope driven | closest agent | contact |
| --- | --- | --- | --- | --- | --- | --- |
| no agents | 4/4 | 89.4 s | 48.3 m | 17.8 deg | - | - |
| with ped_1, veh_1, veh_2 | 4/4 | 90.2 s | 48.8 m | 17.8 deg | clearance 0.37 m | 0 s |

MPPI solve: ~2 ms median (Python/numpy), so K and T can grow.

## Run

```bash
ros2 launch dupe_sim_gazebo sim.launch.py scenario:=nav_dry headless:=true
ros2 launch dupe_sim_gazebo sim.launch.py scenario:=nav_rain headless:=true
ros2 launch dupe_sim_gazebo sim.launch.py scenario:=nav_agents_dry headless:=true
ros2 launch dupe_sim_gazebo sim.launch.py scenario:=nav_agents_rain headless:=true
ros2 run dupe_sim_evaluation nav_eval.py --last 4
```

Watch: `scenario:=nav_agents_rain exit_on_finish:=false` (GUI), then `rviz2` with Fixed Frame
`ugv_01/emap`: Path `/ugv_01/mppi_path`, MarkerArray `/ugv_01/tracks`, PointCloud2
`/ugv_01/elevation_map`.

## Gazebo round 1 (2026-11-29, WIO localisation)

| run | true goals | believed | miss@goal | path | speed | clear | max roll / pitch | >15 deg | stuck |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| nav_dry | 2/4* | 4/4 | 1.03 m | 46.7 m | 0.46 | - | 12.1 / 21.2 | 10.0 s | 2.8 s |
| nav_rain | 1/4* | 4/4 | 3.23 m | 45.9 m | 0.41 | - | 14.0 / 18.1 | 9.5 s | 2.8 s |
| nav_agents_dry | 0/4* | 4/4 | 0.81 m | 51.2 m | 0.45 | 0.63 m | 15.6 / 18.2 | 5.9 s | 2.8 s |
| nav_agents_rain | 2/4* | 3/4 | 2.75 m | 52.1 m | 0.35 | 0.54 m | 16.3 / 20.4 | 12.1 s | 1.4 s |

\* old in-order scoring. No contacts, no crashes; the planner drove every route.

Findings:
- The planner works: 4/4 goals believed in three runs in about 95-110 s, no agent contact (min
  clearance 0.54 m), nothing stuck for more than 3 s.
- The failures are localisation: the robot stops where its own pose estimate says the goal is,
  and that estimate is off horizontally by about 1 m in the dry and about 3 m in the rain (wheel slip
  on wet mud and grass; WIO has no horizontal correction).
- nav_agents_rain ran out of time on goal 3: leg 2 took 71 s instead of about 32 s.
- Pitch peaks at 18-21 deg although the planner treats slopes above 18 deg as lethal: map slope
  is smoothed over 0.2 m cells, and the chassis pitches more on bumps and while climbing.
- `gz` exits with code -11 (and once the bridge with a malloc abort) *at shutdown*, after all logs
  are written: a known Gazebo Harmonic teardown crash, harmless.

Response: `localization:=truth` (oracle localisation from Gazebo's ground-truth odometry, same
map frame, mapper corrections off) as a benchmark control condition, so planner/perception
failures can be separated from localisation failures; `nav_eval` now prints `loc`, `drift`
(own-pose error / path) and `--detail` per leg (miss, closest approach, pose error, commanded vs
true speed, tilt time, solve time). Offline check of the truth mode: pose error 0.000 m.

## Gazebo round 2 (2026-11-29): re-scored WIO runs vs oracle localisation

Per-leg scoring of round 1 (WIO): nav_dry 2/4, nav_rain 1/4, nav_agents_dry 1/4,
nav_agents_rain 1/4; drift 1.2-2.3 % dry, 14 % rain. Oracle (`localization:=truth`):

| run | true goals | miss@goal | legs 0-2 eff | leg 3 (mud goal) |
| --- | --- | --- | --- | --- |
| nav_rain, truth | 3/4 | 0.45 m | 0.95 / 0.89 / 0.80 | eff 0.32, 4.2 m short at timeout |
| nav_agents_rain, truth | 3/4 | 0.45 m | 0.96 / 0.82 / 0.77 | eff 0.37, 0.9 m short at timeout |

(eff = true speed / commanded speed.)

Findings:
- Localisation accounts for most of the failures: with the true pose, 3/4 goals instead of 1/4
  in rain. In the dry runs the robot was only 0.3-0.9 m off, but the planner stops 0.5 m short
  of the goal, so the 0.75 m scoring tolerance leaves just 0.25 m for drift.
- Under WIO, slip after rain onset makes the drift grow quickly: the pose error went from 1 m to 5-7 m
  over legs 2-3, while eff fell to 0.64-0.74. The wheels over-count the distance travelled.
- The remaining failure is trafficability: after the rain the mud goal is reached at about 1/3 of the
  commanded speed. The geometric cost map cannot see that (it knows slope and steps, not
  wetness). This is the dynamic-terrain effect the benchmark is for, and it motivates a
  terrain/slip-aware cost.

Response:
- Horizontal scan-to-map registration (`register_xy`, on by default under WIO): the scan's
  height residuals against map cells first seen at least 2 s earlier, regressed on the map
  gradient, give a per-scan (dx, dy) correction (gain 0.3, at most 5 cm). Directions the terrain
  does not constrain get no correction. Offline, 10 Hz scans, 25 % wheel over-count: max pose
  error 1.76 m -> 0.24 m; no slip: 0.07 m -> 0.03 m; < 1 ms per scan.
- nav scenarios now run for 240 s instead of 150 s, so a slow mud crossing shows up as time
  rather than a timeout.

## Gazebo round 3 (2026-11-30): horizontal registration, WIO

| run | goals | drift | time | eff (worst leg) | pose error |
| --- | --- | --- | --- | --- | --- |
| nav_dry | 4/4 | 0.3 % | 106.5 s | 0.90 | <= 0.17 m |
| nav_rain | 2/3 (timeout) | 80.8 % | - | 0.14 | 26.9 m (runaway) |
| nav_agents_dry | 4/4 | 0.9 % | 185.4 s | 0.68 | <= 0.54 m |
| nav_agents_rain | 1/4 | 6.3 % | - | 0.32 | 3-6 m |

- Dry: solved. Drift 2.3 % -> 0.3 %, all goals, map robot-relative RMSE 1.1-2.2 cm. In
  nav_agents_dry, a slow, steep leg 3 (eff 0.68) pushed the map drift up to 1.35 m, and the
  registration pulled it back to 0.5 m.
- Rain: worse. The correction could move the pose by at most 0.3 x 5 cm x 10 Hz = 15 cm/s. In
  rain the wheels over-counted faster than that (eff 0.6 at 0.5 m/s is 0.2 m/s of error), and in
  nav_rain the robot then sat still for 160 s with its wheels turning (eff 0.14). WIO integrated
  the wheel speed, the pose ran away at about 0.4 m/s, the map (and its height) was corrupted,
  and the robot never recovered.

Response:
- Stronger registration: up to 3 Gauss-Newton steps per scan, gain 0.5, at most 15 cm per step.
- An online wheel-slip estimate (`slip_learn`): the corrections along the heading give true /
  wheel speed, which scales the odometry. So the pose stays sane across flat stretches and while
  the robot is stuck. It is logged in `reg.csv`, and `nav_eval --detail` shows it per leg (`est`)
  next to the true `eff`.

Offline (10 Hz, rain-style range noise + 30 % dropouts, wheels over-count x1.6 from 15 s):

| case | old (week 10c) max pose error | new max pose error | slip estimate (true) |
| --- | --- | --- | --- |
| slip x1.6 | 2.70 m | 0.07 m | 0.63 (0.625) |
| slip x1.6 + stuck 12 s with wheels turning | 11.10 m | 0.08 m | 0.05 while stuck (0), 0.63 after |
| no slip, dry | 0.03 m | 0.11 m | 1.00 |

## Gazebo round 4 (2026-11-30): registration + slip estimate, WIO

| run | goals | drift | time | worst leg eff / est | pose error |
| --- | --- | --- | --- | --- | --- |
| nav_dry | 4/4 | 0.1 % | 96.3 s | 0.93 / 0.94 | <= 0.09 m |
| nav_rain | 3/4 | 1.9 % | - | 0.56 / 0.62 | 1.15 m on the mud leg |
| nav_agents_dry | 4/4 | 0.1 % | 118.9 s | 0.76 / 0.74 | <= 0.11 m |
| nav_agents_rain | 3/4 (timeout) | 4.4 % | - | 0.22 / 0.22 | 2.7 m on the mud leg |

Progression of true goals, WIO (round 1 -> 3 -> 4): nav_dry 2 -> 4 -> 4, nav_rain 1 -> 2 -> 3,
nav_agents_dry 1 -> 4 -> 4, nav_agents_rain 1 -> 1 -> 3. The rain runs now match the oracle
(`localization:=truth`, also 3/4).

- The slip estimate tracks the true eff to within 0.06 on every leg. This makes it a measured
  trafficability signal, available to a slip-aware planner.
- Both remaining failures are the last goal, inside the mud patch after the rain: the robot moves
  at 22-56 % of the commanded speed, and the oracle fails there too. Localisation also degrades there
  (1-3 m): the mud patch is flat (little for registration to match) and slip changes fast, and at
  eff 0.22 every 1 % error in the slip estimate becomes about 4.5 % of the distance travelled.
- The map in the wet mud becomes overconfident: robot-relative RMSE 20-40 cm while sigma is about
  1.5 cm (2sig 3-8 %). This is the gap the conformal-prediction work targets.
- Dry maps: robot-relative RMSE 0.7-1.5 cm, 2sig 89-100 %.
- Shutdown noise (gz -11 / SIGKILL, bridge malloc abort) happens after all logs are written: harmless.

Baseline B1 (nominal MPPI on WIO + scan-to-map registration + slip estimate) is frozen here.

## Next (Weeks 11-12)

B2 uncertainty-inflated MPPI; benchmark runner (conditions x seeds); factorial analysis.
