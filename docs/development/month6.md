# DUPE-Sim Month 6 — Agents on terrain + rolling resistance

**Goal:** 2 pedestrians and 2 vehicles that move over the hilly terrain, follow its height,
slow down on mud, wet ground and uphill; plus rolling resistance so mud slows the robot even
on flat ground.

**Gate:** same seed gives identical agent trajectories; agents sit on the ground and slow down
where expected; on flat ground, mud produces the predicted slip (~0.22).

## What's new

| Item | What it does |
| --- | --- |
| Terrain plugin, extended (C++) | Heightmap lookup; moves the agents every physics step; rolling-resistance drag on the robot; agent ground truth in `agents_<ts>.csv` |
| `check_height_mapping.py` | Finds how Gazebo maps the heightmap image onto the world (from a robot log); saves `~/.dupe_sim/heightmap_mapping.yaml` |
| Scenario `agents:` section | name, type (pedestrian/vehicle), motion (waypoints / constant_velocity / random_walk), speed, start, waypoints, heading, seed |
| Class fields `rr`, `ped`, `veh` | Rolling resistance [dry, wet]; pedestrian and vehicle speed factors [dry, wet] |
| `coupling:` section | `agents_follow_terrain`, `agent_speed_from_terrain`, `rolling_resistance` (on/off) |
| Scenarios | `agents_dry`, `agents_rain` (same map and agents; rain at 30 s only in the second), `flat_mud` (rolling-resistance check) |
| `agents_check.py` | Per-agent distance, height range and mean speed per class (dry/wet); `--compare` for repeatability |

**The agents:**
- `ped_1` paces north–south at x = 8 m, at 1.2 m/s.
- `ped_2` wanders next to the mud patch, a seeded random walk at 1.0 m/s.
- `veh_1` drives straight at 1.0 m/s and bounces off the map edges.
- `veh_2` drives a square loop at 1.0 m/s; its north side crosses the mud.

Pedestrians are orange cylinders and vehicles red boxes. Both have collision, so the LiDAR
sees them and the robot can hit them.

Old scenarios (`circle_climb`, `terrain_dry`, `rain_onset`, …) define no `rr`, so their
results are unchanged.

## 1. Install and build

Drag `dupe_sim_week6.zip` into `\\wsl.localhost\Ubuntu-24.04\home\debuc\projects\dupe_sim`:

```bash
cd ~/projects/dupe_sim && unzip -o dupe_sim_week6.zip && rm dupe_sim_week6.zip
find . -name "*Zone.Identifier" -delete && chmod +x dupe_sim_ws/src/*/scripts/*.py
cd dupe_sim_ws && colcon build && source install/setup.bash
```

## 2. Find the heightmap mapping (once)

Uses one of your existing hilly-terrain runs (e.g. the last `rain_onset`):

```bash
ros2 run dupe_sim_evaluation check_height_mapping.py
```

Expect one mapping with an error of a few cm and every other orientation far worse
(0.3 m or more). It is saved automatically; if it prints a WARNING, send the output.

## 3. Rolling resistance on flat ground

```bash
ros2 launch dupe_sim_gazebo sim.launch.py world:=ramp ramp_deg:=0 scenario:=flat_mud headless:=true
ros2 run dupe_sim_evaluation terrain_timeline.py
```

Expect slip ≈ 0.00 on gravel (first ~15 s), then ≈ 0.22 on mud with speed ≈ 0.31 m/s.

## 4. Agents: watch, then measure

```bash
ros2 launch dupe_sim_gazebo sim.launch.py scenario:=agents_dry exit_on_finish:=false      # GUI
```

Check that the agents stand on the ground (not floating or buried) as they cross the hills.

```bash
ros2 launch dupe_sim_gazebo sim.launch.py scenario:=agents_dry headless:=true
ros2 launch dupe_sim_gazebo sim.launch.py scenario:=agents_dry headless:=true
ros2 run dupe_sim_evaluation agents_check.py --compare        # repeatability: expect 0.0 cm
ros2 launch dupe_sim_gazebo sim.launch.py scenario:=agents_rain headless:=true
ros2 run dupe_sim_evaluation agents_check.py                  # speeds by class, dry/wet
ros2 run dupe_sim_evaluation terrain_timeline.py
```

Expected speeds (before uphill slow-down):

| | gravel dry/wet | grass dry/wet | mud dry/wet |
| --- | --- | --- | --- |
| pedestrian (1.2 m/s nominal) | 1.20 / 1.08 | 1.14 / 1.02 | 0.72 / 0.60 |
| vehicle (1.0 m/s nominal) | 1.00 / 0.85 | 0.90 / 0.70 | 0.40 / 0.30 |

## Acceptance (Week 6 gate)

| Test | Pass condition |
| --- | --- |
| Heightmap mapping | Clear winner saved (error a few cm) |
| Agents on the ground | GUI: no floating or buried agents; z range in `agents_check` follows the hills |
| Terrain-dependent speed | Mean speeds per class close to the table above (lower uphill) |
| Repeatability | `agents_check --compare` of two identical runs: 0.0 cm |
| Rolling resistance | flat_mud: slip ≈ 0.22 on mud, ≈ 0 on gravel |

## Troubleshooting

| Symptom | Fix |
| --- | --- |
| `[TerrainDynamics] ... heightmap none` | The height grid is only made for `world:=terrain`; check `~/.dupe_sim/height_513_s7.bin` exists |
| Agents floating or buried | The mapping is wrong: re-run step 2 on a hilly-terrain run and send its output |
| Agents don't move | Look for `[TerrainDynamics] ... 4 agents` in the launch output; the models must be named like the agents |
| Robot knocked over by an agent | Possible: agents don't avoid the robot yet. Note the time; it is deterministic |

## Results (laptop, 2026-11-29) — gate passed

| Test | Result |
| --- | --- |
| Heightmap mapping | spacing n, flip_y; RMSE 0.66 cm (defaults confirmed) |
| Agents on the ground | z ranges 0.9-2.2 m per agent, following the hills |
| Rolling resistance (flat_mud) | slip 0.004 gravel / 0.219 mud, mud speed 0.31 m/s (predicted 0.22, 0.31) |
| Repeatability | 0.0 cm, all 4 agents |
| Terrain-dependent speed (agents_rain) | below |

| Agent | Class | Target dry / wet | Measured dry / wet |
| --- | --- | --- | --- |
| ped_2 (1.0 m/s) | gravel | 1.00 / 0.90 | 0.94 / 0.85 |
| ped_2 | mud | 0.60 / 0.50 | 0.53 / 0.49 |
| ped_1 (1.2 m/s) | grass | 1.14 / 1.02 | 1.05 / 0.92 |
| vehicles (1.0 m/s) | grass | 0.90 / 0.70 | 0.67-0.83 / 0.57 |
| vehicles | gravel | 1.00 / 0.85 | 0.94 / 0.69 |
| veh_2 | mud (dry) | 0.40 | 0.40 |

Measured speeds sit slightly under target: uphill slows agents, downhill does not speed them
up. Note: with `exit_on_finish:=false` the world keeps running after the scenario, so agent
distances in GUI runs exceed the 60 s values.
