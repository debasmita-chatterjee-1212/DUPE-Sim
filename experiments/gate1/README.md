# DUPE-Sim — Gate 1: stack + performance baseline

**Goal:** prove ROS 2 Jazzy + Gazebo Harmonic run on this laptop with heightmap terrain and a
LiDAR-equipped UGV, and find the richest configuration that keeps real-time factor (RTF) ≥ 0.8.

**Done when:** `results.csv` and `laptop.yaml` exist, the LiDAR publishes, and the robot drives
on the terrain in the GUI check.

---

## 1. Install (Ubuntu 24.04)

ROS 2 Jazzy apt source (official method; if it differs, follow
https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html):

```bash
sudo apt update && sudo apt install -y curl software-properties-common
sudo add-apt-repository universe
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
sudo apt update
sudo apt install -y ros-jazzy-desktop ros-jazzy-ros-gz python3-numpy git
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc && source ~/.bashrc
```

`ros-jazzy-ros-gz` pulls in Gazebo Harmonic.

**Check:**

```bash
gz sim --version          # should print 8.x (Harmonic)
gz sim shapes.sdf         # GUI opens with shapes; close it
ros2 topic list           # prints /parameter_events and /rosout
```

## 2. Create the repository

```bash
mkdir -p ~/projects/dupe_sim && cd ~/projects/dupe_sim
git init
mkdir -p dupe_sim_ws/src docs config/hardware experiments tests tools
# copy this gate1/ folder into experiments/
```

## 3. Look at it once (GUI check)

```bash
cd ~/projects/dupe_sim/experiments/gate1
python3 gen_heightmap.py --size 129
python3 make_world.py --heightmap terrain_129_s7.png --vchannels 1 --out world.sdf
gz sim -r world.sdf
```

In a second terminal, drive the robot:

```bash
gz topic -t /model/ugv/cmd_vel -m gz.msgs.Twist -p "linear: {x: 0.5}, angular: {z: 0.2}"
gz topic -e -t /scan -n 1 | head -20      # LiDAR data appears
gz topic -e -t /imu -n 1                   # IMU data appears
```

Check: the robot sits on the flat centre pad, drives in a circle, climbs onto the slopes,
and doesn't sink into or fall through the terrain. Also add the visualize-lidar plugin from
the GUI's top-right menu (⋮ → Visualize Lidar) to see the beams.

## 4. ROS bridge check

```bash
ros2 run ros_gz_bridge parameter_bridge \
  /scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan \
  /imu@sensor_msgs/msg/Imu[gz.msgs.IMU \
  /model/ugv/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry
# new terminal:
ros2 topic hz /scan       # about the configured rate (10 Hz)
```

## 5. Run the sweep (close the GUI first)

```bash
python3 sweep.py --quick     # 4 configs, about 4 min: sanity check
python3 sweep.py             # 32 configs, about 25–30 min
```

It varies LiDAR beams (180/360), vertical channels (1 = planar, 16 = 3D), LiDAR rate
(5/10 Hz), heightmap resolution (129/257 px) and physics step (4/10 ms). Each config runs
headless for 10 s of warm-up and 30 s of measurement while the robot drives.

Outputs:

- `results.csv`: RTF mean/min, CPU % (all cores), RAM added, LiDAR publishing yes/no.
- `laptop.yaml`: the richest config with mean RTF ≥ 0.8. Copy it to `config/hardware/`.
- `logs/`: one Gazebo log per config.

**Why vertical channels matter:** a planar (1-channel) LiDAR cannot build an elevation map.
Terrain perception later (Weeks 7–8) needs the 16-channel option, so that row of the
results decides how terrain mapping is done on this laptop.

## Troubleshooting

| Symptom | Fix |
| --- | --- |
| `LiDAR ok: False` everywhere, logs mention EGL / rendering | Rerun with `python3 sweep.py --no-headless-rendering`; check `glxinfo -B` shows Mesa/OpenGL ≥ 3.3 |
| `RTF 0.0`, no samples | Gazebo failed to start: read the matching file in `logs/` |
| Robot falls through the terrain | Heightmap collision not supported by the physics engine: report it, we switch engine or use a mesh |
| World fails to load the heightmap | Image must be square, 2ⁿ+1 px; regenerate with `gen_heightmap.py` |
| Leftover Gazebo after Ctrl-C | `pkill -f "gz sim"` |

## Send back

`results.csv`, `laptop.yaml`, the output of `gz sim --version`, `nproc`, `free -h`, and
`glxinfo -B | head -20`. Those decide the scope for Weeks 2–3.
