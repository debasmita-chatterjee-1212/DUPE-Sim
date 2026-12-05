# Months 8-10: the robot's own elevation map, and how wrong it is

## What runs

`elevation_mapper.py` (new package `dupe_sim_perception`) uses only robot-side data:

| Input | Used for |
| --- | --- |
| /ugv_01/scan/points (the weather-degraded cloud) | heights |
| /ugv_01/odom (wheel speed v, yaw rate w) | position and heading, integrated (drifts with slip) |
| /ugv_01/imu (orientation) | roll and pitch only (gravity makes them observable) |

Pose = wheel-inertial odometry: dp = R(roll, pitch, yaw) * [v dt, 0, 0]. Map frame = the
robot's pose at t = 1 s. Grid 64 m x 64 m, 0.2 m cells; per cell a height mu and variance var,
fused per scan (1D Kalman), with a 4-sigma gate against clutter (3 rejections in a row reset
the cell). The variance models sensor noise only, NOT pose drift.

**Height correction (added after the first runs).** First laptop runs (dry): the robot's
height estimate climbed steadily to +1.3 m while the robot really ended where it started, so
the whole map sat ~1 m too high. `wio_check.py` showed the IMU matches the truth to 0.1 deg, and
integrating the TRUE pitch drifted identically. The ground-truth log
(run_20261129_120630.csv) showed why: the robot follows the terrain to within 1 cm, but on the
hills its chassis reads 2-6 deg more nose-up than the slope it travels along (both climbing and
descending; 0 on the flat pad). Cause not pinned down from here; likely the rear caster and
the wheels settling differently on the rough heightmap. Integrating speed x tilt turns that
into ~5 % of the distance as height error, always the same sign
(body-frame decomposition, 8-50 s: -1.06 m of true motion along the chassis z axis).
Fix, as real robots do: the robot stands on ground it has already mapped, so each scan its
height is pulled towards the median mapped height under its footprint (gain 0.3, radius
0.4 m, confident cells only). Uses its own map, no ground truth. Offline, with the measured
tilt offset: height drift bounded at ~3-13 cm instead of +69 cm and growing; map RMSE near the
robot ~7 cm steady instead of 44 cm and growing. (The LiDAR projection itself is right: the
LiDAR sits on the same tilted chassis the IMU measures.)

Outputs: `/ugv_01/elevation_map` (PointCloud2 with a `sigma` field, 1 Hz, frame
`ugv_01/emap`, TF from base_footprint) and snapshots every 5 s in
`~/dupe_sim_logs/emap_<timestamp>/`. On by default on the hilly terrain
(`elevation_map:=false` to switch off).

## How it is scored

`emap_eval.py` places the map in the world with the TRUE start pose, so every later error
is the robot's. Per snapshot: pose drift (xy, z), map RMSE / bias / 95th percentile, all
cells and near the robot (< 10 m), and **2sig** = fraction of cells whose true error is within
2 x the map's own sigma (95 % if the map's uncertainty were honest).

Offline check (real terrain, synthetic scans, 3 % wheel slip, 1 cm noise): map RMSE ~1 cm,
drift up to 10 cm, 2sig 97-100 %: honest when the only errors are small sensor noise.

## Experiment: 2 x 2 (traction x LiDAR)

```bash
ros2 launch dupe_sim_gazebo sim.launch.py scenario:=terrain_dry headless:=true
ros2 launch dupe_sim_gazebo sim.launch.py scenario:=rain_onset headless:=true
ros2 launch dupe_sim_gazebo sim.launch.py scenario:=rain_onset headless:=true lidar_weather:=false
ros2 run dupe_sim_evaluation emap_eval.py --last 3
```

| Run | Traction | LiDAR |
| --- | --- | --- |
| terrain_dry | dry | dry (1 cm noise) |
| rain_onset | rain from 30 s | rain from 30 s |
| rain_onset, lidar_weather:=false | rain | ideal |

Rain affects the map through two separate routes: slip → pose drift → map shifted; and
LiDAR → noisier, shorter-range heights. The third run separates them.

Expect: identical rows before 30 s for the first two runs (same everything until the rain;
the third has no 1 cm noise); after 30 s more drift and higher RMSE in rain; and the key
question: does **2sig** stay near 95 %, or does the map become over-confident when drift
and rain grow? Over-confidence is the gap the conformal-prediction work targets.

## Watch it

```bash
ros2 launch dupe_sim_gazebo sim.launch.py scenario:=rain_onset exit_on_finish:=false
rviz2   # Fixed Frame ugv_01/odom; add PointCloud2 /ugv_01/elevation_map
        # (Color Transformer: Intensity, Channel Name: z or sigma)
```

## Acceptance

| Test | Pass |
| --- | --- |
| Mapper runs at scan rate | no lag warnings; snapshots every 5 s |
| Dry map | RMSE near the robot a few cm; drift grows slowly |
| Rain | drift and RMSE rise after 30 s; difference from ideal-LiDAR run shows the LiDAR share |
| Calibration | 2sig reported for every snapshot (the value itself is a result, not a pass/fail) |

## Laptop results, round 2 (with height correction; heading from wheels), 2026-11-29

Height drift now bounded (dry +4..+29 cm, rain -38..+54 cm; was +131 / +153 cm and growing).
Remaining map error follows the HORIZONTAL drift: 1.9 m dry by 41 s, 7.3 m in rain by 56 s.
On hills a map shifted sideways has height errors of slope x shift.

| t = 56 s, near robot | drift xy | RMSE | bias | 2sig |
| --- | --- | --- | --- | --- |
| dry | 2.3 m | 36 cm | +15 cm | 13 % |
| rain, rainy LiDAR | 7.3 m | 55 cm | +1 cm | 8 % |
| rain, ideal LiDAR | 7.3 m | 62 cm | +8 cm | 8 % |

- Identical until 31 s (rain starts at 30 s).
- Rainy vs ideal LiDAR: no meaningful difference here: rain damages the map through slip and
  pose drift, not through the LiDAR (provisional: LiDAR strengths are uncalibrated, and the
  heading problem below dominated).
- 2sig 8-20 %: the map's own sigma badly under-states its error (pose drift is not in it).

Cause of the horizontal drift: heading came from the wheel odometry's yaw rate, which is
fooled by sideways slip on the hills. Fix: heading from the IMU gyro
(`heading_source: gyro`, default), as real robots do. Caveat: Gazebo's IMU has no noise
configured, so this heading is optimistic; adding a realistic IMU noise model (gyro bias
drift ~0.5-1 deg/min) is on the list.

## Laptop results, round 3 (gyro heading), 2026-11-29

| t = 56 s | drift xy | drift z | near RMSE | near bias | 2sig |
| --- | --- | --- | --- | --- | --- |
| dry | 57 cm (was 2.3 m) | +3 cm (+12..+42 during) | 22 cm | +17 cm | 15 % |
| rain, rainy LiDAR | 144 cm (was 7.3 m) | +135 cm | 88 cm | +80 cm | 3 % |
| rain, ideal LiDAR | 146 cm | +53 cm | 36 cm | +28 cm | 10 % |

- Gyro heading cut horizontal drift 4-5x; rain still raises it (57 -> 145 cm).
- Height: the contact correction keeps pose and map consistent but cannot remove an offset
  they share (absolute height is unobservable without GPS / landmarks); much of it is set on
  the first descent before ground under the robot is mapped.
- Same trajectory in both rain runs, but rainy LiDAR -> height drift +135 vs +53 cm, near
  RMSE 88 vs 36 cm. Hypothesis: the height correction uses the mapped ground under the robot,
  which rain makes noisier and sparser -> a perception -> localization coupling. One run
  each: needs repeats (LiDAR seeds) before claiming it.
- Evaluator now also reports robot-relative error (heights measured from the robot, as a
  local planner uses them), which removes the shared vertical offset.
- Shutdown: lidar_weather / elevation_mapper could crash while ROS shut down (rclpy failed to
  take a last message); harmless (snapshots already written), now caught.

## Round 4: fixing the dry baseline (robot-relative error 15-23 cm dry)

Offline tests (real terrain, measured tilt offset, chassis rocking +-1.1 deg at 2 Hz):

| Variant | robot-relative error near robot |
| --- | --- |
| footprint correction, perfect message timing | 2-9 cm |
| plane-fit correction (1.5 m) | 6-29 cm (worse: a plane extrapolates badly on bumpy hills) |
| footprint, IMU delivered 60 ms late (old code) | 5-10 cm; whole-map RMSE doubled (9 vs 4.5 cm) |
| footprint, IMU 60 ms late, time-synchronised (new code) | identical to perfect timing |

Change: the mapper now keys everything by message time stamps: IMU roll / pitch / gyro yaw
history interpolated at each odometry sample and at each scan's stamp; odometry and scans
wait in short queues until the IMU data for their time has arrived. Before, it used "the
latest IMU message", which can be tens of ms off when messages arrive in bursts.
Footprint correction stays the default (`z_correction: footprint`; `plane` optional).
New: `wio.csv` per run and `wio_diag.py` (correction rate, robot height error, raw tilt-
integration error per metre, error of the mapped ground under the robot).

### Round 4 laptop result (time sync only) and the real causes

Dry, robot-relative error unchanged (14-23 cm). `wio_diag.py` showed:
- 10-15 s (first descent, tight circle starts): height correction found ground in 2 % of
  scans (1 usable cell), raw tilt integration erred 10.5 cm/m, height error reached +23 cm.
- After that the correction works (78-100 %) but ground err ~= z err: the ground ahead was
  mapped while the height was already wrong, so the correction copies the offset; the
  circling route revisits areas mapped with different offsets (seams).
Causes:
1. Blind zone: LiDAR 5 cm above a 0.6 x 0.4 m chassis; its lowest beams hit the chassis, so
   no ground within ~1.3-2 m; on a 1.7 m-radius circle the next ground stays in it.
2. Tilt offset: from the dry ground-truth log the robot travels 2.7 deg (+-2) lower than its
   chassis x axis points while on terrain, independent of slope.
Fix: motion direction = chassis pitch + offset (start 2.7 deg, refined online every metre
from the height corrections; LiDAR projection still uses the true chassis attitude), and a
0.9 m plane-fit fallback when nothing is mapped under the robot.
Offline (blind zone + offset reproduced): robot-relative error 1.5-5.6 cm (was 2-8),
whole-map RMSE ~2 cm (was ~4), 2sig up to 90-97 %. Learning from 0 settles near 2 deg.

### Round 5: tilt offset alone was not enough -> scan-to-map height registration

Laptop (tilt-offset learning + fallback): correction found ground in 60 % of descent scans
(was 2 %) and the raw tilt error after 15 s was ~0 cm/m, but the height still ended 20-30 cm
high with ground err ~= z err: the map and the robot height only ever checked against each
other, so drift during the descent was frozen into the map and copied back.
Fix: vertical scan-to-map registration. Each scan is compared with the confident cells it
overlaps (~800 per scan, mostly metres away, mapped earlier from other poses); the median
height difference is removed (gain 0.5) from scan and pose before fusing.
Offline (blind zone, tilt offset varying 2.7 +- 2 deg, chassis rocking): height drift
<= 1.5 cm (was up to 4.5), robot-relative error 0.6-0.9 cm (1.5-5.5), map RMSE ~1.1 cm
(~2), 2sig 90-100 % (26-94 %). `reg.csv` logs each scan's shift; `wio_diag.py` shows it.

### Round 5 laptop result (dry) — baseline fixed

| | before (round 4) | with registration |
| --- | --- | --- |
| height drift | +17..+42 cm | -1.4..+3.9 cm |
| robot-relative error near robot | 14-23 cm | 1.6-4.5 cm |
| map RMSE near robot | 14-30 cm | 1.4-5.3 cm |
| 2sig near robot | 9-25 % | 40-93 % |

Each scan aligned against 1,200-1,850 map cells. Remaining error grows slowly with the
horizontal drift (40-50 cm by 40 s, still uncorrected: registration is vertical only).
Small follow-up fix: the tilt-offset learner did not account for registration shifts
(raw tilt error went to +10..+16 cm/m while registration removed it); it now adds them
back before attributing the error to the tilt offset.

## Week 8 result: dry vs rain vs rain-with-ideal-LiDAR (2026-11-29, final mapper)

Near the robot (< 10 m); identical until 31 s (rain starts at 30 s).

| t | dry: rel. err / 2sig | rain, rainy LiDAR | rain, ideal LiDAR |
| --- | --- | --- | --- |
| 36 s | 3.9 cm / 57 % | 6.1 cm / 25 % | 5.8 cm / 25 % |
| 41 s | 4.8 / 53 % | 9.8 / 16 % | 9.0 / 19 % |
| 46 s | 5.7 / 47 % | 13.0 / 33 % | 12.2 / 33 % |
| 51 s | 6.1 / 44 % | 13.4 / 28 % | 12.7 / 29 % |
| 56 s | 6.2 / 44 % | 22.3 / 6 % | 13.7 / 16 % |

Horizontal drift at 56 s: dry 66 cm, rain 154-155 cm (both rain runs). Map sigma stays
1.1-1.4 cm in all three runs.

Findings:
1. Rain roughly doubles the map error through slip alone (ideal LiDAR, same path): the
   larger horizontal drift misplaces the map on slopes.
2. The rainy LiDAR adds to it, mainly late in the run (22 vs 14 cm at 56 s): the mapped
   ground under the robot is worse (ground err up to 26-29 cm vs 10-13 cm), and the height
   registration has to make much larger corrections (up to -2.5 m per 5 s window vs -0.6 m dry).
3. The map does not know it is raining: its sigma is unchanged while its error doubles to
   triples, so 2sig falls from ~45-60 % (dry, late) to 6-33 % (rain). Over-confidence that
   grows with the weather is the gap adaptive conformal prediction is meant to close.
Caveats: one run per case (repeat with seeds in the Weeks 10-12 benchmark); LiDAR rain
strengths uncalibrated; IMU noiseless; horizontal drift uncorrected (registration is
vertical only).
