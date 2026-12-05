# Installing DUPE-Sim

Choose **Docker** if you only want to run missions, or **native** if you will change the
code. Both give the same `dupe_sim` command and the same results.

| | Docker | Native |
|---|---|---|
| Works on | Linux, or Windows 11 with WSL2 | Ubuntu 24.04 (on its own or in WSL2) |
| You install | Docker | ROS 2 Jazzy, Gazebo Harmonic, build tools |
| Disk | ~7 GB image | ~5 GB |
| Time | one `docker build`, 10–40 min | 30–60 min |
| Best for | running missions, labs, teaching | developing the stack |

Hardware: 4+ CPU cores and 8 GB RAM (16 GB recommended). A GPU is optional, because the
LiDAR renders in software without one (slower). One 150 s mission run takes about 3–5 min on
a laptop.

---

## A. Docker

### 1. Install Docker
- **Linux:** follow docs.docker.com/engine/install for your distribution.
- **Windows 11:** install WSL2 with Ubuntu (`wsl --install -d Ubuntu-24.04` in PowerShell),
  then install Docker Engine *inside* Ubuntu as on Linux. Docker Desktop also works.

Let your user run Docker without `sudo` (log out and back in afterwards):
```bash
sudo usermod -aG docker $USER
docker run hello-world        # should print "Hello from Docker!"
```

### 2. Build the image
```bash
git clone https://github.com/debasmita-chatterjee-1212/DUPE-Sim.git ~/dupe_sim
cd ~/dupe_sim
docker build -f docker/Dockerfile -t dupe_sim .
```

### 3. First mission
```bash
mkdir -p ~/missions && cd ~/missions
~/dupe_sim/docker/dupe_sim new trial --example crowd_reactive
~/dupe_sim/docker/dupe_sim check trial.yaml
~/dupe_sim/docker/dupe_sim run trial.yaml --view --belief     # one run, with windows
~/dupe_sim/docker/dupe_sim run trial.yaml                     # 20 runs + report
```
Results land in `~/missions/dupe_sim_logs/`. To type just `dupe_sim`, add
`alias dupe_sim=~/dupe_sim/docker/dupe_sim` to `~/.bashrc`. More in [docker.md](docker.md).

---

## B. Native (Ubuntu 24.04)

### 1. ROS 2 Jazzy and Gazebo Harmonic
Follow the official ROS 2 Jazzy install for Ubuntu (deb packages, `ros-jazzy-desktop`).
Then:
```bash
sudo apt install ros-jazzy-ros-gz python3-colcon-common-extensions python3-rosdep \
                 python3-matplotlib python3-pil python3-yaml ffmpeg
sudo rosdep init 2>/dev/null; rosdep update
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc && source ~/.bashrc
gz sim --version        # should say Gazebo Sim, version 8.x (Harmonic)
```
`ffmpeg` is only needed for MP4 replays. Without it, `replay --video` writes a GIF.

### 2. Build DUPE-Sim
```bash
git clone https://github.com/debasmita-chatterjee-1212/DUPE-Sim.git ~/dupe_sim
cd ~/dupe_sim/dupe_sim_ws
rosdep install --from-paths src --ignore-src -y -r
colcon build
echo "source ~/dupe_sim/dupe_sim_ws/install/setup.bash" >> ~/.bashrc
echo 'alias dupe_sim="ros2 run dupe_sim_platform dupe_sim.py"' >> ~/.bashrc
source ~/.bashrc
```

### 3. First mission
```bash
mkdir -p ~/missions && cd ~/missions
dupe_sim new trial --example crowd_reactive
dupe_sim run trial.yaml --view
```
On the first run, `dupe_sim` copies the two default calibration files to `~/.dupe_sim/` (see
[Calibration](#calibration)). Results land in `~/dupe_sim_logs/`.

---

## Where things go

| | Native | Docker |
|---|---|---|
| your mission files | anywhere (e.g. `~/missions/`) | the folder you run `docker/dupe_sim` from |
| built mission, preview, report, replays | `~/dupe_sim_logs/missions/<name>/` | `./dupe_sim_logs/missions/<name>/` |
| raw logs of every run | `~/dupe_sim_logs/bench/mission_<name>/` | `./dupe_sim_logs/bench/mission_<name>/` |
| calibration, generated terrains | `~/.dupe_sim/` | inside the container |

To open a report from WSL in your Windows browser:
`explorer.exe "$(wslpath -w ~/dupe_sim_logs/missions/trial/report.html)"`

## Calibration

Every run reads two files from `~/.dupe_sim/`:
- `heightmap_mapping.yaml`: how Gazebo lays the terrain image onto the world, so people
  and vehicles walk on the same ground the robot drives on;
- `tracker_calib.yaml`: the tracker's offline error quantile, which makes its prediction
  zones cover ≥ 95 % of real agent positions.

Defaults that match Gazebo Harmonic and the `dupe_ugv` robot ship in
`dupe_sim_platform/config/` and are installed automatically. A file you made yourself is
never overwritten. Recalibrate only after changing the Gazebo version or the robot's sensors:
```bash
ros2 run dupe_sim_evaluation check_height_mapping.py     # after any one run on hills
ros2 run dupe_sim_evaluation calib_tracker.py b1         # after running benchmark b1
```

## Troubleshooting

| symptom | fix |
|---|---|
| `dupe_sim: command not found` | `source ~/.bashrc` (the alias and workspace are set there) |
| Gazebo window is black or very slow | normal without a GPU; headless runs are unaffected. In WSL, update the GPU driver on Windows |
| windows don't open from Docker on Linux | run `xhost +local:` once per login |
| `permission denied ... docker.sock` | `sudo usermod -aG docker $USER`, then log out and in |
| a run says `attempt 1 failed` | the runner retries it once by itself; stray processes from crashed runs are killed automatically |
| a long batch was interrupted | run the same `dupe_sim run` again: finished runs are kept and it resumes |
| "not enough space" in WSL | WSL's disk lives on C:. Move it with `wsl --export` / `wsl --import` to another drive |
| two DUPE-Sim instances interfere | give each its own `ROS_DOMAIN_ID` (Docker uses 42 by default) |
