"""DUPE-Sim v0.2 bringup: terrain world + one UGV + bridge + scenario + ground-truth log.

Examples
  ros2 launch dupe_sim_gazebo sim.launch.py                          # GUI, circle_climb
  ros2 launch dupe_sim_gazebo sim.launch.py headless:=true           # batch run
  ros2 launch dupe_sim_gazebo sim.launch.py scenario:=straight_line seed:=3
  ros2 launch dupe_sim_gazebo sim.launch.py scenario:=none           # drive it yourself

The world starts PAUSED; the scenario driver unpauses it once everything is ready, runs
the scenario on sim time and (by default) shuts the whole launch down when it finishes.
"""
import os
import subprocess

import xacro
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

WORLD = "dupe_terrain"
PAD_LEVEL = 0.5  # fraction of terrain height where the flat spawn pad sits (gen_heightmap.py)

ARGS = [
    ("robot", "ugv_01", "robot / model name (also the ROS namespace)"),
    ("scenario", "circle_climb", "scenario name in dupe_sim_gazebo/scenarios, a .yaml path, "
                                 "or 'none' to drive manually"),
    ("seed", "7", "terrain seed"),
    ("terrain_px", "513", "heightmap resolution, 2^k + 1"),
    ("size_xy", "64.0", "terrain width (m)"),
    ("size_z", "3.0", "terrain height range (m)"),
    ("step", "0.004", "physics step (s)"),
    ("lidar_beams", "1024", "horizontal LiDAR samples"),
    ("lidar_channels", "16", "vertical LiDAR channels (1 = planar)"),
    ("lidar_rate", "10", "LiDAR rate (Hz)"),
    ("slip_lon", "0.0", "longitudinal wheel slip compliance (0 = rigid grip)"),
    ("slip_lat", "0.0", "lateral wheel slip compliance"),
    ("headless", "false", "true = no GUI (server only, headless rendering)"),
    ("log", "true", "run the ground-truth logger"),
    ("log_file", "", "CSV path; empty = ~/dupe_sim_logs/run_<timestamp>.csv"),
    ("exit_on_finish", "true", "shut everything down when the scenario ends"),
]


def truthy(v):
    return str(v).lower() in ("1", "true", "yes", "on")


def launch_setup(context):
    a = {name: LaunchConfiguration(name).perform(context) for name, _, _ in ARGS}
    robot = a["robot"]

    # Refuse to start next to another Gazebo: shared topic names would mix two robots' data.
    running = subprocess.run(["pgrep", "-fa", "gz sim"], capture_output=True, text=True).stdout
    running = [line for line in running.splitlines() if "pgrep" not in line]
    if running:
        raise RuntimeError(
            "another Gazebo is already running:\n  " + "\n  ".join(running)
            + "\nStop it first:  pkill -f 'gz sim'; pkill -f parameter_bridge")
    lib = os.path.join(get_package_prefix("dupe_sim_gazebo"), "lib", "dupe_sim_gazebo")
    share = get_package_share_directory("dupe_sim_gazebo")
    work = os.path.expanduser("~/.dupe_sim")
    os.makedirs(work, exist_ok=True)

    # 1. Terrain world (generated once per size/seed, then reused)
    world = os.path.join(work, f"world_{a['terrain_px']}_s{a['seed']}.sdf")
    subprocess.run(["python3", os.path.join(lib, "make_terrain_world.py"),
                    "--size", a["terrain_px"], "--seed", a["seed"],
                    "--size-xy", a["size_xy"], "--size-z", a["size_z"],
                    "--step", a["step"], "--world-name", WORLD, "--out", world], check=True)

    # 2. Robot description
    desc = xacro.process_file(
        os.path.join(get_package_share_directory("dupe_sim_description"), "urdf", "ugv.urdf.xacro"),
        mappings={"name": robot, "lidar_beams": a["lidar_beams"],
                  "lidar_channels": a["lidar_channels"], "lidar_rate": a["lidar_rate"],
                  "slip_lon": a["slip_lon"], "slip_lat": a["slip_lat"]},
    ).toxml()

    # 3. Bridge config for this robot
    with open(os.path.join(share, "config", "bridge.yaml.template")) as f:
        bridge_cfg = f.read().replace("{robot}", robot)
    bridge_yaml = os.path.join(work, f"bridge_{robot}.yaml")
    with open(bridge_yaml, "w") as f:
        f.write(bridge_cfg)

    # 4. Gazebo, started paused (no -r)
    gz_cmd = ["gz", "sim", "-v", "3", world]
    if truthy(a["headless"]):
        gz_cmd[2:2] = ["-s", "--headless-rendering"]
    actions = [ExecuteProcess(cmd=gz_cmd, output="screen", on_exit=Shutdown())]

    spawn_z = PAD_LEVEL * float(a["size_z"]) + 0.05
    actions += [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             namespace=robot, output="screen",
             parameters=[{"robot_description": desc, "use_sim_time": True,
                          "frame_prefix": f"{robot}/"}]),
        Node(package="ros_gz_sim", executable="create", output="screen",
             arguments=["-world", WORLD, "-topic", f"/{robot}/robot_description",
                        "-name", robot, "-z", f"{spawn_z:.3f}"]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
             parameters=[{"config_file": bridge_yaml, "use_sim_time": True}]),
    ]

    if truthy(a["log"]):
        actions.append(Node(package="dupe_sim_evaluation", executable="gt_logger",
                            output="screen",
                            parameters=[{"robot": robot, "output": a["log_file"],
                                         "use_sim_time": True}]))

    if a["scenario"].lower() != "none":
        scenario = a["scenario"]
        if not scenario.endswith(".yaml"):
            scenario = os.path.join(share, "scenarios", scenario + ".yaml")
        actions.append(Node(package="dupe_sim_gazebo", executable="scenario_driver.py",
                            output="screen",
                            parameters=[{"robot": robot, "world": WORLD, "scenario": scenario,
                                         "use_sim_time": True}],
                            on_exit=Shutdown() if truthy(a["exit_on_finish"]) else None))
    else:
        actions.append(ExecuteProcess(
            cmd=["bash", "-c", "sleep 8 && gz service -s /world/" + WORLD + "/control "
                 "--reqtype gz.msgs.WorldControl --reptype gz.msgs.Boolean --timeout 5000 "
                 "--req 'pause: false'"], output="screen"))
    return actions


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=default, description=desc)
         for name, default, desc in ARGS]
        + [OpaqueFunction(function=launch_setup)]
    )
