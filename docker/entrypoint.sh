#!/bin/bash
# Container entry: ROS + workspace environment, then dupe_sim with the given arguments
# (or a shell: docker/dupe_sim shell).
set -e
touch /tmp/.started
source /opt/ros/jazzy/setup.bash
source /opt/dupe_sim/dupe_sim_ws/install/setup.bash
if [ "$1" = "shell" ]; then
    shift
    exec bash "$@"            # docker/dupe_sim shell            interactive
fi                            # docker/dupe_sim shell -c "cmd"   one command
# run, then give the files written to the mounted folders back to the host user
set +e
ros2 run dupe_sim_platform dupe_sim.py "$@"
rc=$?
if [ -n "$HOST_UID" ]; then
    chown -R "$HOST_UID:${HOST_GID:-$HOST_UID}" /root/dupe_sim_logs 2>/dev/null
    find /missions -maxdepth 1 -newer /tmp/.started -exec chown "$HOST_UID:${HOST_GID:-$HOST_UID}" {} + 2>/dev/null
fi
exit $rc
