# Mission files

A mission is one YAML file with up to six sections. Only `mission:` is required; everything
else has a default. `dupe_sim new my_mission` writes a fully commented template, and
`dupe_sim examples` lists ready-made missions to copy.

```yaml
name: my_mission                 # default: the file name
terrain:  {...}                  # the ground
weather:  dry                    # or rain
agents:   {...}                  # people and vehicles
robot:    {model: dupe_ugv}
mission:  {...}                  # what the robot must do  (required)
evaluate: {...}                  # how many runs, which planner
```

**Coordinates.** Metres, x east and y north. The origin is the robot's start: the centre of
the terrain, on a flat pad of 3 m radius, facing +x. A 64 m terrain spans −32 … +32 m.

**Checking.** `dupe_sim check my_mission.yaml` reports *every* problem at once, suggests the
closest valid word for typos (`surfce` → `surface`), and warns about things that are allowed
but probably not intended. When the terrain is built, it also warns about slopes on the route
too steep to climb.

---

## terrain

| key | values | default | meaning |
|---|---|---|---|
| `shape` | `flat`, `gentle`, `rolling`, `rugged` | `rolling` | relief preset (table below) |
| `size` | 32 – 128 | 64 | side of the square terrain, m |
| `seed` | whole number | 7 | which random terrain of that shape; same seed = same hills |
| `surface` | `gravel`, `grass`, `mud` | `gravel` | the ground everywhere, unless a patch covers it |
| `patches` | list | none | other surfaces laid on top, in order (later patches win) |

| shape | relief | notes |
|---|---|---|
| `flat` | 0.2 m | almost level |
| `gentle` | 1.5 m | low, smooth hills |
| `rolling` | 3 m | the benchmark terrain |
| `rugged` | 4.5 m | steep, broken ground; some slopes may be too steep for the robot |

A patch is a circle or a rectangle:
```yaml
patches:
  - {surface: mud,   center: [-6, 8], radius: 5}       # circle
  - {surface: grass, min: [4, -32],   max: [32, 32]}   # rectangle
```

**Surfaces.** Each surface sets how much the wheels slip, dry and wet, how much it resists
rolling, and how fast people and vehicles move on it. The slip values are calibrated so that
on a 10° slope the robot slips about this much:

| surface | slip dry → wet | people / vehicles move at (dry) |
|---|---|---|
| gravel | 2 % → 8 % | full speed |
| grass | 5 % → 25 % | 95 % / 90 % |
| mud | 25 % → 50 % | 60 % / 40 % |

## weather

```yaml
weather: dry                               # default
weather: rain                              # raining from the start, fully wet after 10 s
weather: {rain: {start: 40, ramp: 10}}     # rain from 40 s, ground fully wet at 50 s
```
As the ground gets wet, slip rises to the surface's wet value, and people and vehicles slow
down a little.

## agents

Agents are generated from counts, and the layout is fixed by `seed`, so every run of a
mission meets the same people on the same routes. The randomness between runs comes from
the robot's sensors and timing.

| key | values | default | meaning |
|---|---|---|---|
| `pedestrians` | 0 – 30 | 0 | half wander at random, half walk back and forth across the area |
| `vehicles` | 0 – 10 | 0 | the first drives around the area's edge, the others drive back and forth along lanes |
| `behaviour` | `reactive`, `ignore_robot` | `reactive` | reactive pedestrians step aside or stop for the robot and reactive vehicles brake; `ignore_robot` agents keep going (a worst case) |
| `area` | 4 – size/2 − 1 | 9 (smaller on small terrains) | agents stay within ±area m of the start |
| `seed` | whole number | 1 | which layout |
| `extra` | list | none | your own agents, written out (below) |

Speeds are 0.8–1.2 m/s for pedestrians and 0.7–1.1 m/s for vehicles. No agent starts on the
robot's pad. The check warns when there are more than 0.15 agents per m², because the robot
will stall often.

**Your own agents** (`extra`). Each needs a unique `name`, a `type` (`pedestrian` or
`vehicle`) and one of three motions:
```yaml
extra:
  - {name: guard,   type: pedestrian, motion: waypoints, speed: 1.0,
     waypoints: [[5, -5], [5, 5], [-5, 5]]}                  # walks them in a loop
  - {name: cart,    type: vehicle, motion: constant_velocity, speed: 1.0,
     start: [-12, -8], heading_deg: 30}                      # straight line
  - {name: visitor, type: pedestrian, motion: random_walk, speed: 0.9,
     start: [-6, 6], seed: 3, turn_sigma_deg: 40}            # turns ~40° each second
```
Waypoint agents go back to the first point after the last. Agents follow the terrain height
and slow down on slippery surfaces like the generated ones.

## robot

Only `model: dupe_ugv` in version 0.1: a differential-drive UGV (12.5 kg) with a 3-D LiDAR,
an IMU and wheel odometry. It cruises at up to about 0.6 m/s. Your own robot models are
planned.

## mission (required)

Give **either** `goals` **or** `path`:

| key | values | meaning |
|---|---|---|
| `goals` | list of `[x, y]` | reach these in order, by any route the planner chooses. The report shows the *detour from the route* (distance from the straight line between goals) |
| `path` | list of `[x, y]`, ≥ 2 | follow the path start → points as closely as possible. The report shows the *distance from the path* |
| `time_limit` | 20 – 1800 s, default 150 | the run ends here, whether or not it is done |

Points must lie at least 3 m inside the terrain's edge. The check warns when the route is
longer than the robot can drive in `time_limit` at 0.6 m/s.

A goal counts as reached within 0.75 m. A path counts as completed when the robot reaches
its end (within 0.75 m) having covered at least 95 % of its length.

## evaluate

| key | values | default | meaning |
|---|---|---|---|
| `runs` | 1 – 200 | 20 | headless runs for the report. **19 or more** are needed for a 95 % bound |
| `planner` | `B1`, `B3L`, `B4`, `B4_b5` | `B4` | which planner (table below) |
| `localization` | `onboard`, `perfect` | `onboard` | the robot's own estimate, or the true pose (to separate localisation errors from the rest) |

| planner | behaviour around people and vehicles |
|---|---|
| `B1` | no safety margins: drives at their predicted positions' edge. Fastest, most contacts |
| `B3L` | calibrated (conformal) margins around each agent's predicted zone. Safest, but can stall in crowds |
| `B4` | B3L's margins, relaxed gradually while the robot is stuck and restored once it moves; stays within 3 m of the straight route between goals. **Recommended** |
| `B4_b5` | B4 exactly as in the published benchmark (no route corridor, faster relaxing) |

All four use the robot's real footprint against each agent's measured size.

---

## Example missions

| example | what it tests |
|---|---|
| `crowd_reactive` | 6 pedestrians + 2 vehicles that react, 3 goals across them, gravel and grass |
| `rain_hills` | hills, a mud patch and rain from 40 s: how pose and map errors grow |
| `path_patrol` | a square patrol path on grass hills with light foot traffic |
| `template` | every key, commented |

## Running

| command | does |
|---|---|
| `dupe_sim build m.yaml` | builds the terrain and writes `preview.png`, without running |
| `dupe_sim run m.yaml --view` | one run with Gazebo open. `--belief` adds the robot's-view panel (RViz); `--keep-open` leaves the windows open at the end. A replay is written afterwards |
| `dupe_sim run m.yaml` | `evaluate.runs` headless runs, then `report.html`. Re-running resumes; finished runs are kept. `--runs N` overrides the count |
| `dupe_sim report m.yaml` | rewrites the report from the runs so far (`--rescore` re-evaluates the saved logs first, e.g. after an update) |
| `dupe_sim replay m.yaml --run 7` | HTML player for run 7; `--video` also renders an MP4 (GIF without ffmpeg), `--speed 4` sets the speed-up |
| `dupe_sim presets` | prints the shapes, surfaces and planners |

**After changing a mission**, give it a new `name` (or delete
`~/dupe_sim_logs/bench/mission_<name>/`). Finished runs are never repeated, so runs made
with the old settings would otherwise be counted in the new report.
