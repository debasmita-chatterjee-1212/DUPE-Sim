# Month 11-12: the robot sees the moving agents

## What runs

`object_tracker.py` (dupe_sim_perception) uses only robot-side data: the weather-degraded
cloud `/ugv_01/scan/points` and the robot's own pose (TF `ugv_01/emap` from the elevation
mapper). No ground truth.

1. **Rain clutter removal (range continuity).** In the organized scan (16 rings x 1024
   columns) a point is kept only if a left/right neighbour has a similar range: real
   surfaces are continuous, a raindrop echo is not (the beams beside it pass through).
2. **Detection.** Gravity-aligned 0.4 m grid; a point is "high" if > 0.25 m above the lowest
   point of its cell, or if its whole cell floats > 0.4 m above its 8 neighbours (a low
   vehicle far away hit by one ring). Obstacle cells (>= 3 high points) are grouped
   (8-connected); a cluster must have at least 1.2 x the beam columns crossing one cell at
   its distance (~78 / d points), as a real object is hit by every column crossing it.
3. **Tracking.** Constant-velocity Kalman filter per object (x, y, vx, vy), greedy
   nearest-neighbour association within 1.5 m, confirmed after 3 hits, deleted after 1 s
   without one.

Out: `/ugv_01/tracks` (MarkerArray: discs sized by the 1-sigma position uncertainty and
velocity arrows, frame `ugv_01/emap`) and `~/dupe_sim_logs/tracks_<timestamp>.csv`.
On automatically for scenarios with agents (`tracker:=false` to switch off).

## Offline checks (real terrain, ray-cast scans)

| Test | Result |
| --- | --- |
| 5 robot positions on the hills, 4 agents each, dry | 0 false detections; 39 of 54 visible agents detected per scan (others mostly hidden behind hills or hit by < 5 beams) |
| same, 1 % raindrop echoes (full rain in the model) | before range continuity: 1.6 false detections per scan; after: 0 |
| same, 2 % echoes (twice the model's rain) | 0 false detections |
| 2 pedestrians crossing in front, 6-8 s, 1 % echoes | 2 tracks, 0 false, 0 ID switches; position error 0.19 m (the LiDAR sees the near surface of a 0.25 m-radius person, not its centre); velocity error 0.03-0.09 m/s; 2sig 100 % |

Development notes: per-cell point counts alone could not separate rain clutter near the
sensor (dense beams) from objects; a distance-scaled density rule and a voxel "isolated point"
filter reduced it, range continuity removed it.

## How it is scored

`track_eval.py` compares robot-relative positions (track seen from the robot's own pose vs
agent seen from the robot's true pose), so the robot's drift does not count against the
tracker. Windows: before rain (< 30 s), rain ramp (30-40 s), full rain (>= 40 s).
Columns: agent-scans in range (15 m; agents hidden by hills count as missed), recall,
false tracks per second, position and velocity RMSE, ID switches, and 2sig (share of matched
tracks whose error is inside the track's own 95 % ellipse; 95 % if honest).

## Experiment

```bash
ros2 launch dupe_sim_gazebo sim.launch.py scenario:=agents_dry headless:=true
ros2 launch dupe_sim_gazebo sim.launch.py scenario:=agents_rain headless:=true
ros2 run dupe_sim_evaluation track_eval.py --last 2
```

Watch it:

```bash
ros2 launch dupe_sim_gazebo sim.launch.py scenario:=agents_rain exit_on_finish:=false
rviz2   # Fixed Frame ugv_01/emap; add MarkerArray /ugv_01/tracks,
        # PointCloud2 /ugv_01/scan/points and /ugv_01/elevation_map
```

## Acceptance

| Test | Pass |
| --- | --- |
| Tracker runs at scan rate | tracks_<ts>.csv has ~10 scan rows per second |
| Dry | recall well above 50 % of in-range agent-time, false tracks rare |
| Rain | effect on recall / false tracks / errors measured (the value is a result) |
| Consistency | 2sig reported per window |

## Laptop results, first run (2026-11-29)

Start-up fix: a method named `handle` shadowed rclpy Node's internal `handle`; renamed
(`process_scan`). All nodes checked for such clashes.

| window | run | in range | recall | false/s | pos RMSE | vel RMSE | id sw | 2sig |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| < 30 s | dry = rain (identical) | 1088 | 60 % | 0.00 | 0.27 m | 0.32 m/s | 3 | 56 % |
| 30-40 s | dry | 246 | 76 % | 1.00 | 0.30 | 0.32 | 1 | 52 % |
| 30-40 s | rain | 247 | 81 % | 0.00 | 0.32 | 0.32 | 0 | 48 % |
| >= 40 s | dry | 353 | 48 % | 0.00 | 0.29 | 0.39 | 4 | 39 % |
| >= 40 s | rain | 254 | 82 % | 0.00 | 0.21 | 0.48 | 0 | 38 % |

- Rain clutter: 0 false tracks in full rain (range-continuity filter works on real scans).
- Tracker over-confident (2sig 38-56 %): position error ~0.2-0.3 m mostly the near-surface
  offset (the filter assumes a centre measurement); velocity error 0.3-0.5 m/s from turning
  agents under a constant-velocity model.
- Recall is not comparable between dry and rain as measured: rain changes which agents are
  in range and in view (agents slow, robot drifts differently), and agents hidden by hills
  counted as misses. Evaluator now adds line-of-sight visibility over the true terrain and
  recall over visible agents ("rec vis").

### With line-of-sight visibility (same logs)

| window | run | in range | visible | recall | rec vis |
| --- | --- | --- | --- | --- | --- |
| < 30 s | dry = rain | 1088 | 780 (72 %) | 60 % | 82 % |
| 30-40 s | dry | 246 | 242 | 76 % | 78 % |
| 30-40 s | rain | 247 | 243 | 81 % | 82 % |
| >= 40 s | dry | 353 | 318 | 48 % | 53 % |
| >= 40 s | rain | 254 | 202 | 82 % | 77 % |

- Hills hide 28 % of in-range agent time before the rain: terrain occlusion is a first-order
  limit on seeing dynamic agents.
- Rain does not measurably reduce detection of visible agents here (77-82 % in rain vs 82 %
  before it); the range-continuity filter removes the clutter and the lost returns are
  mostly far, shallow-angle ground.
- The dry run's late dip (53 %) is scene geometry (which agents are where, how far), not
  weather: single runs cannot separate the two; per-agent / per-distance breakdown and
  repeated seeds in the Weeks 10-12 benchmark will.
