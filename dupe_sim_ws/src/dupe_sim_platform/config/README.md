# Default calibration files

Every simulation reads two files from `~/.dupe_sim/`:

| file | what it holds | made by |
|---|---|---|
| `heightmap_mapping.yaml` | how Gazebo lays the heightmap image onto world x/y, so the agents walk on the same ground the robot drives on | `ros2 run dupe_sim_evaluation check_height_mapping.py` |
| `tracker_calib.yaml` | the tracker's offline conformal offset `est_err_q` (97.5 % quantile of its own position error) | `ros2 run dupe_sim_evaluation calib_tracker.py b1` |

`dupe_sim` copies the versions in this folder to `~/.dupe_sim/` the first time it runs, but only for files
that are missing, so a file you calibrated yourself is never overwritten. They match Gazebo
Harmonic and the default robot. Recalibrate only if you change the simulator version or the
robot's sensors.
