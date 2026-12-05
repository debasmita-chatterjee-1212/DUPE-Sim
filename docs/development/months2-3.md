# DUPE-Sim Months 2–3 — UGV on static terrain (T1)

**Goal:** one UGV, as proper ROS 2 packages, drives a scripted scenario on heightmap terrain,
with ground truth (3D pose, roll, pitch) logged separately from what the robot sees.

**Gate (from the plan):** roll and pitch are logged, and the same scenario + seed gives the
same trajectory.

## What's in the workspace

| Package | Contents |
| --- | --- |
| `dupe_sim_description` | `urdf/ugv.urdf.xacro`: diff-drive UGV, 1024×16 LiDAR @ 10 Hz, IMU @ 100 Hz, wheel odometry, ground-truth 3D odometry, joint states. All topics namespaced by robot name. |
| `dupe_sim_gazebo` | `sim.launch.py`, terrain world generator, bridge config, `scenario_driver.py` (commands on sim time), scenarios `circle_climb` and `straight_line` |
| `dupe_sim_evaluation` | `gt_logger` (C++, CSV at 50 Hz), `topic_rate` (C++ rate checker), `summarize_run.py`, `compare_runs.py` |

**Topics (ROS side)**

| Topic | Who may use it |
| --- | --- |
| `/ugv_01/cmd_vel`, `/ugv_01/odom`, `/ugv_01/scan`, `/ugv_01/scan/points`, `/ugv_01/imu`, `/ugv_01/joint_states`, `/tf` | Robot |
| `/dupe_sim/ground_truth/ugv_01/odom` | Evaluator only (gt_logger) |

Wheel odometry (`/ugv_01/odom`) integrates wheel rotation, so it drifts when wheels slip.
Ground truth comes straight from the physics engine.

## 1. Install into the repo

Drag `dupe_sim_weeks2-3.zip` into `\\wsl.localhost\Ubuntu-24.04\home\debuc\projects\dupe_sim`, then:

```bash
cd ~/projects/dupe_sim
unzip -o dupe_sim_weeks2-3.zip && rm dupe_sim_weeks2-3.zip
find . -name "*Zone.Identifier" -delete
chmod +x dupe_sim_ws/src/*/scripts/*.py
```

## 2. Dependencies and build

```bash
sudo apt install -y ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-ros-gz \
                    python3-yaml python3-numpy python3-colcon-common-extensions
cd ~/projects/dupe_sim/dupe_sim_ws
colcon build
source install/setup.bash
echo "source ~/projects/dupe_sim/dupe_sim_ws/install/setup.bash" >> ~/.bashrc
```

Use plain `colcon build` (not `--symlink-install`) so the scripts keep their execute bit.
After changing any file, rebuild with `colcon build` and re-source.

## 3. First run (GUI)

```bash
ros2 launch dupe_sim_gazebo sim.launch.py
```

What should happen:

1. Gazebo opens **paused** with the terrain; the robot appears on the centre pad.
2. After about 5–10 s the driver logs `robot and bridge ready`, then `world unpaused`.
3. The robot drives `circle_climb` for 60 s of sim time, then everything shuts down.
4. `gt_logger` printed the CSV path at start (in `~/dupe_sim_logs/`).

Then:

```bash
ros2 run dupe_sim_evaluation summarize_run.py      # newest log
```

Expect non-zero max |roll| and |pitch| (the robot climbs the slopes), a path length of
roughly 25–30 m, and odometry drift that grows over the run.

## 4. Sensor rates through the bridge (C++ checker)

Start the sim without a scenario, headless:

```bash
ros2 launch dupe_sim_gazebo sim.launch.py scenario:=none headless:=true log:=false
```

In a second terminal:

```bash
ros2 run dupe_sim_evaluation topic_rate --ros-args -p topic:=/ugv_01/scan/points -p type:=sensor_msgs/msg/PointCloud2
ros2 run dupe_sim_evaluation topic_rate --ros-args -p topic:=/ugv_01/imu -p type:=sensor_msgs/msg/Imu
```

Expect about 10 Hz for the point cloud and 100 Hz for the IMU. Stop the sim with Ctrl+C.

## 5. Repeatability

```bash
for i in 1 2 3; do ros2 launch dupe_sim_gazebo sim.launch.py headless:=true; done
ros2 run dupe_sim_evaluation compare_runs.py --last 3
```

Target: worst max difference < 5 cm over the 60 s run. Commands still travel through the
bridge, so small differences are expected; exact repeatability comes in Weeks 4–5, when the
terrain plugin applies commands inside the physics loop.

## 6. Ground-truth isolation

```bash
ros2 launch dupe_sim_gazebo sim.launch.py scenario:=none headless:=true log:=false
# second terminal:
ros2 topic list | grep -i truth          # only /dupe_sim/ground_truth/ugv_01/odom
```

## Optional: see it in RViz

```bash
rviz2
```

Fixed frame `ugv_01/odom`; add **RobotModel** (description topic `/ugv_01/robot_description`),
**PointCloud2** (`/ugv_01/scan/points`) and **TF**.

## Acceptance (Weeks 2–3 gate)

| Test | Pass condition |
| --- | --- |
| Robot moves and turns | `circle_climb` completes; path length ≈ 25–30 m |
| Sensors publish | Point cloud ≈ 10 Hz, IMU ≈ 100 Hz (step 4) |
| Roll and pitch logged | `summarize_run.py` shows non-zero max roll and pitch |
| Odometry drift measured | `odom_err_xy` column present and growing |
| Repeatability | `compare_runs.py --last 3` worst max difference < 5 cm |
| Information isolation | Ground truth only under `/dupe_sim/ground_truth/` |

## Troubleshooting

| Symptom | Fix |
| --- | --- |
| `ModuleNotFoundError: xacro` during launch | `sudo apt install ros-jazzy-xacro` |
| World stays paused, driver never says "ready" | Check `gz topic -l \| grep ugv_01`. If the robot topics are missing, the spawn failed: read the `create` lines in the launch output |
| Robot spawns but doesn't move | `ros2 topic info /ugv_01/cmd_vel` should show 1 publisher and 1 subscription |
| `gt_logger` writes no rows | `ros2 topic hz /dupe_sim/ground_truth/ugv_01/odom` should show ≈ 50 Hz |
| Black window / rendering errors | `echo $GALLIUM_DRIVER` must print `d3d12` |
| Leftover processes | `pkill -f "gz sim"; pkill -f parameter_bridge` |

**Send back:** the `summarize_run.py` output, both `topic_rate` lines, the `compare_runs.py`
output, and any error from the launch terminal.
