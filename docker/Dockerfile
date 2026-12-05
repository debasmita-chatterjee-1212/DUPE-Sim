# DUPE-Sim platform image: ROS 2 Jazzy + Gazebo Harmonic + the DUPE-Sim workspace.
#   docker build -f docker/Dockerfile -t dupe_sim .          (from the repository root)
#   docker/dupe_sim run missions/my_mission.yaml             (wrapper: mounts, GUI)
FROM osrf/ros:jazzy-desktop-full

ENV DEBIAN_FRONTEND=noninteractive DUPE_SIM_IN_DOCKER=1
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-ros-gz ffmpeg python3-matplotlib python3-yaml python3-pil python3-numpy \
    && rm -rf /var/lib/apt/lists/*

# workspace: sources only (build/install/log are excluded by .dockerignore)
WORKDIR /opt/dupe_sim
COPY dupe_sim_ws/src dupe_sim_ws/src
RUN apt-get update && . /opt/ros/jazzy/setup.sh && \
    rosdep install --from-paths dupe_sim_ws/src --ignore-src -y -r && \
    rm -rf /var/lib/apt/lists/*
RUN . /opt/ros/jazzy/setup.sh && cd dupe_sim_ws && \
    colcon build --event-handlers console_direct- && rm -rf build log

# calibration files: dupe_sim installs the defaults from dupe_sim_platform/config into
# /root/.dupe_sim on first use; height grids are generated on demand into the same folder

COPY docker/entrypoint.sh /usr/local/bin/entrypoint.sh
RUN chmod +x /usr/local/bin/entrypoint.sh
# missions are mounted at /missions, results at /root/dupe_sim_logs (see docker/dupe_sim)
WORKDIR /missions
ENTRYPOINT ["/usr/local/bin/entrypoint.sh"]
CMD ["--help"]
