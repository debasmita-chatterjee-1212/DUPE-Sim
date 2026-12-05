# DUPE-Sim in Docker (platform M5)

A lab can run the platform without installing ROS 2 or Gazebo: one image holds ROS 2 Jazzy,
Gazebo Harmonic and the built workspace. The `docker/dupe_sim` wrapper behaves like the
native `dupe_sim` command.

## Build (once, ~10–40 min, image ~7 GB)

From the repository root:
```bash
docker build -f docker/Dockerfile -t dupe_sim .
```
The default calibration files (heightmap orientation, the tracker's offline conformal
offset) ship in `dupe_sim_platform/config/` and are installed on first use. See
[install.md](install.md#calibration).

## Use

Run the wrapper from the folder where your mission files are:
```bash
docker/dupe_sim new my_mission --example crowd_reactive   # writes ./my_mission.yaml
docker/dupe_sim check my_mission.yaml
docker/dupe_sim run my_mission.yaml                      # N headless runs + report
docker/dupe_sim run my_mission.yaml --view --belief      # one run, Gazebo + RViz
docker/dupe_sim replay my_mission.yaml --run 3 --video
docker/dupe_sim shell                                    # a shell inside the container
docker/dupe_sim shell -c "ls /root/.dupe_sim"            # one command inside it
```
Put the wrapper on your PATH (or copy it next to your missions) to use it from anywhere.

- **Mission files:** the current folder is mounted at `/missions`.
- **Results:** they land in `./dupe_sim_logs/` (missions/<name>/report.html, previews,
  replays; bench/mission_<name>/ for the run logs). Set `DUPE_SIM_LOGS=/some/path` to put
  them elsewhere.
- **File ownership:** files are handed back to your user when the command ends.
- **GUI:** on Windows the wrapper uses WSLg. On Linux it uses X11 (run `xhost +local:` once
  per session).
- **Graphics without a GPU:** Gazebo renders the LiDAR even when headless. With no GPU
  passed through, rendering falls back to software, which works but is slower.
- **Networking:** `--network host --ipc host` keep ROS 2 discovery working, and
  `ROS_DOMAIN_ID` defaults to 42 so the container's nodes do not mix with other ROS 2
  systems on the network.

## Files
- `docker/Dockerfile`: `osrf/ros:jazzy-desktop-full` + ros_gz + ffmpeg; the workspace is
  rosdep-installed and colcon-built.
- `docker/entrypoint.sh`: sources ROS and the workspace, runs `dupe_sim` with the
  arguments, and gives the written files back to the host user.
- `docker/dupe_sim`: the host wrapper (mounts, GUI, user id).
- `.dockerignore`: only the sources and docker/ go into the build context.
