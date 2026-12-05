# DUPE-Sim

**Describe a mission in one file, watch the robot do it, and get the errors to expect.**

DUPE-Sim is a ROS 2 / Gazebo simulator for ground robots (UGVs) driving on outdoor terrain
that changes while they drive: rain that turns gravel slippery, mud patches, hills, and
people and vehicles that move around the robot and react to it. You write what you want to
test (terrain, weather, agents, the robot's task). DUPE-Sim builds the world, runs the
robot's full software stack many times, and writes a report with **95 % bounds** on the
errors a new run should stay within: how far it strays from its route, how wrong its own
position estimate gets, how accurate its terrain map is, and how often it touches someone.

```yaml
# crowd.yaml: 6 people and 2 vehicles that react to the robot, 3 goals across them
terrain: {shape: rolling, surface: gravel}
weather: {rain: {start: 40, ramp: 10}}
agents: {pedestrians: 6, vehicles: 2, behaviour: reactive}
mission:
  goals: [[7, 5], [-7, 5], [0, -7]]
  time_limit: 150
evaluate: {runs: 20, planner: B4}
```
```bash
dupe_sim check crowd.yaml          # finds every mistake at once, suggests fixes
dupe_sim run crowd.yaml --view     # watch one run (Gazebo, + --belief for the robot's view)
dupe_sim run crowd.yaml            # 20 headless runs -> report.html
dupe_sim replay crowd.yaml --run 7 # replay any run in the browser, or --video for an MP4
```

## What you get

- **A preview** (`preview.png`): a top-down picture of the terrain, surfaces, agent routes
  and goals, made before anything runs, so you can check the mission is what you meant.
- **Live view of a single run:** Gazebo shows the world, and an optional RViz panel shows
  what the robot *believes*: its map, the people it tracks with their predicted zones, its
  planned route and the path it has driven.
- **The report** (`report.html`, a single file you can send to anyone):
  mission success rate with a confidence interval, time to complete, distance from the path
  or detour from the route, the robot's own position error, terrain-map error, contacts with
  people or vehicles (and whether the robot caused them), and how much people had to give
  way. Every number has a distribution-free 95 % bound and a strip showing all runs. The
  worst run is linked to a replay.
- **Replays:** a browser player for any run (true path vs. the robot's belief, agents,
  margins), or an MP4/GIF to put in a talk.

## The robot's stack

Each run uses the robot's own perception and planning, not ground truth:

| part | what it does |
|---|---|
| Localisation | wheel + IMU odometry with LiDAR correction (`onboard`), or `perfect` for comparison |
| Elevation mapping | a 2.5-D height map with per-cell uncertainty, with moving agents masked out |
| Tracking and prediction | LiDAR agent tracker with **conformal** prediction zones (calibrated to ≥ 95 % coverage) |
| Planning | MPPI with four presets: `B1` (no margins), `B3L` (calibrated margins), `B4` (calibrated margins that relax when the robot is stuck, the default) |

## Install

Two ways, both described in [docs/install.md](docs/install.md):

- **Docker** (any Linux or Windows 11 + WSL2 machine, nothing else to install): build the
  image once, then use `docker/dupe_sim` exactly like the native command.
- **Native** on Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic.

## Documentation

| | |
|---|---|
| [docs/install.md](docs/install.md) | native and Docker installation, first run, troubleshooting |
| [docs/missions.md](docs/missions.md) | the mission file: every key, its range and default, the presets |
| [docs/metrics.md](docs/metrics.md) | what each number in the report means and how its bound is computed |
| [docs/docker.md](docs/docker.md) | Docker details (mounts, GUI, networking) |
| [docs/platform.md](docs/platform.md) | how the platform was built (design notes) |

## Status

Version 0.1. One robot model (`dupe_ugv`, a differential-drive UGV with a 3-D LiDAR and an IMU),
square terrains of 32–128 m, and generated or hand-written agents. Planned next: your own
robot model, imported terrain (DEMs), and validation against real-robot runs.

## Citing

A paper describing the benchmark is in preparation. Until then, please cite this repository
(see [CITATION.cff](CITATION.cff); GitHub's "Cite this repository" button uses it).

## Licence

BSD 3-Clause, see [LICENSE](LICENSE).
