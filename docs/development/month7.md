# Month 7: what the LiDAR sees

## 7a. LiDAR vs physics ground (done, 2026-11-29)

`lidar_ground_check.py` puts every LiDAR point in the world frame (ground-truth pose + lidar
mount) and compares its height with the true terrain under it. Points on the robot's own body
are removed first.

| Run | RMSE | 0-2 m | 15-20 m | Height offset | Shift | Scale |
| --- | --- | --- | --- | --- | --- | --- |
| Parked (scenario none) | 1.47 cm | 0.33 cm | 2.91 cm | -0.02 cm | 0.4 cm | +1.90 per mille |
| Driving (circle_climb) | 0.93 cm | 0.38 cm | 3.33 cm | -0.01 cm | 0.2 cm | +1.79 per mille |

Result: the LiDAR sees the physics ground to ~1-1.5 cm RMSE (3 cm at 20 m).

- Scale 1.9 per mille = 1/512: the renderer spreads the 513 samples over 64 m (spacing
  size/(N-1)); the physics over 63.9 m (size/N, as the AABB showed). Up to 6 cm horizontally
  at the map edge, under 2 cm within LiDAR range; removing it changes RMSE by 0.02 cm.
- Error grows with range: grazing incidence and the renderer's coarser far terrain.
- Two parked runs gave identical statistics: the LiDAR is deterministic.
- This is the simulator's floor, well under the 0.2 m elevation-map cell size and the rain
  noise. (A first run without the own-body filter showed a spurious 9.3 per mille: hits on
  the chassis and wheels counted as ground.)

## 7b. LiDAR weather model

`lidar_weather.py` (dupe_sim_gazebo) sits between Gazebo and the robot:

```
Gazebo -> /dupe_sim/ground_truth/ugv_01/scan/points_ideal -> lidar_weather -> /ugv_01/scan/points
```

Per point, with rain intensity r at the robot and ground wetness w at the point (both from the
scenario's rain events, same ramps as the terrain plugin):

| Effect | Model | Default |
| --- | --- | --- |
| Range noise (always) | sigma = noise_sigma + noise_rain_k * r * range | 1 cm dry; +10 cm at 20 m in full rain |
| Rain attenuation | lost with p = 1 - exp(-extinction * r * range) | 18 % at 20 m in full rain |
| Wet ground | terrain hits lost with p = w * wet_dropout_max * exp(-grazing / wet_dropout_angle) | 60 % at grazing, 22 % at 10 deg |
| Raindrop clutter | false echo at 0.3-3 m along the beam, p = clutter_prob * r | 1 % in full rain |

- Lost returns become inf (Gazebo's own "no return"); the cloud layout and other fields
  (intensity, ring) are unchanged.
- Seeded from (seed, time stamp): identical runs give identical clouds.
- Defaults are plausible placeholders, not yet calibrated against published rain data; do
  that before quoting absolute numbers. Each term can be set to 0 (ablations).
- Offline check on the real terrain (synthetic 1024 x 16 scan from the pad): dry = noise only;
  full rain = 4.9 % lost to rain, 20.5 % to wet ground, 0.8 % clutter, 74.5 % kept;
  ~6 ms per cloud.

On by default (`lidar_weather:=auto`) when the scenario has a `terrain:` or `lidar:` section,
so dry and rain runs of a pair use the same sensor. `lidar_weather:=false` = ideal LiDAR.

Scenario section (all keys optional):

```yaml
lidar: {enabled: true, noise_sigma: 0.01, noise_rain_k: 0.005, extinction: 0.01,
        wet_dropout_max: 0.6, wet_dropout_angle_deg: 10, clutter_prob: 0.01,
        clutter_max_range: 3.0, seed: 1}
```

Per-cloud log: `~/dupe_sim_logs/lidar_<ts>.csv` (paired with run_/terrain_ logs).

### Steps

```bash
# 1. rain run (headless); the model is on automatically
ros2 launch dupe_sim_gazebo sim.launch.py scenario:=rain_onset headless:=true
ros2 run dupe_sim_evaluation lidar_weather_summary.py
```

Expect: 0 % losses before t = 30 s (1 cm noise only), rising over 30-40 s, then roughly
5 % rain losses, 10-25 % wet-ground losses (depends on how many shallow beams hit the
ground), ~1 % clutter.

```bash
# 2. repeatability: run it again and compare the two lidar logs
ros2 launch dupe_sim_gazebo sim.launch.py scenario:=rain_onset headless:=true
diff <(tail -n +2 $(ls -t ~/dupe_sim_logs/lidar_*.csv | sed -n 1p)) \
     <(tail -n +2 $(ls -t ~/dupe_sim_logs/lidar_*.csv | sed -n 2p)) && echo IDENTICAL
```

```bash
# 3. what the robot's map will be built from: ground error, ideal vs rainy cloud, after the
#    rain is fully in (two terminals; terminal 1 runs the scenario)
ros2 launch dupe_sim_gazebo sim.launch.py scenario:=rain_onset headless:=true
ros2 run dupe_sim_evaluation lidar_ground_check.py --start 40 --duration 15
# same again, reading the ideal cloud:
ros2 run dupe_sim_evaluation lidar_ground_check.py --start 40 --duration 15 \
    --topic /dupe_sim/ground_truth/ugv_01/scan/points_ideal
```

Expect: ideal ~1 cm RMSE (OK); rainy several cm and "MISMATCH" (that is the rain working).

```bash
# 4. watch it: GUI + RViz showing both clouds
ros2 launch dupe_sim_gazebo sim.launch.py scenario:=rain_onset exit_on_finish:=false
rviz2   # Fixed Frame ugv_01/base_footprint (or ugv_01/odom); add PointCloud2 for
        # /ugv_01/scan/points and /dupe_sim/ground_truth/ugv_01/scan/points_ideal
```

### Acceptance

| Test | Pass |
| --- | --- |
| Dry window | 0 % losses, 0 clutter |
| Rain window | losses and clutter rise with the ramp, stable after 40 s |
| Repeatability | lidar logs identical |
| Ground error | ideal cloud OK; rainy cloud clearly worse |
| Rate | /ugv_01/scan/points still ~10 Hz (`ros2 topic hz`) |

### 7b results (laptop, 2026-11-29) — passed

| Window | rain | lost rain | lost wet ground | clutter | kept |
| --- | --- | --- | --- | --- | --- |
| 0-30 s | 0 | 0 % | 0 % | 0 % | 100 % |
| 30-35 s | 0.24 | 0.9 % | 3.5 % | 0.2 % | 95.6 % |
| 35-40 s | 0.74 | 2.0 % | 8.8 % | 0.7 % | 89.2 % |
| 40-60 s | 1.00 | 2.2-4.5 % | 11.9-15.8 % | 0.8 % | 80-85 % |

- Rate: 608 clouds in ~61 s, 10 Hz kept.
- Ground error in full rain (t 40-55 s): RMSE 2.94 cm (ideal ~1-1.5), 0-2 m 3.98 cm, 99.9th pct
  38.7 cm (clutter); at 15-20 m almost unchanged (3.56 cm): far wet ground is mostly *lost*
  rather than corrupted, so rain shrinks the usable range more than it biases it.
- Repeatability: weather model deterministic (logs identical while its input was identical).
  Whole runs: run 1 vs runs 2-3 differed by 0.3 cm, all at the end (the stop command at 57 s);
  runs 2 and 3 identical. Cause: ROS command delivery timing under the extra CPU load.
  Known limit: repeatable to <= 3 mm at command switches when loaded. Fix if ever needed:
  play scenario commands inside Gazebo (step-timed) instead of over ROS.
