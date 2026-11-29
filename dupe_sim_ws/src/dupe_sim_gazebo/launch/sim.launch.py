"""DUPE-Sim v0.2 bringup: world + one UGV + bridge + scenario + ground-truth logs.

Examples
  ros2 launch dupe_sim_gazebo sim.launch.py                          # GUI, circle_climb
  ros2 launch dupe_sim_gazebo sim.launch.py headless:=true           # batch run
  ros2 launch dupe_sim_gazebo sim.launch.py scenario:=rain_onset     # traction changes mid-run
  ros2 launch dupe_sim_gazebo sim.launch.py world:=ramp ramp_deg:=10 scenario:=ramp_climb
  ros2 launch dupe_sim_gazebo sim.launch.py world:=side_slope ramp_deg:=10 scenario:=side_traverse
  ros2 launch dupe_sim_gazebo sim.launch.py scenario:=none           # drive it yourself

The world starts PAUSED; the scenario driver unpauses it once everything is ready, runs
the scenario on sim time and (by default) shuts the whole launch down when it finishes.

If the scenario file has a `terrain:` section, the terrain-dynamics plugin is added to the
world: it sets each wheel's slip from the terrain class under it and the wetness at that
time. Without one, the wheels keep the slip_lon / slip_lat launch values.
"""
import math
import os
import subprocess
import time
from xml.sax.saxutils import escape

import xacro
import yaml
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
    ("world", "terrain", "terrain = hilly heightmap, ramp = flat ground + one ramp, "
                         "side_slope = drive across a slope that rises to the left"),
    ("ramp_deg", "10", "slope (deg) for world:=ramp or world:=side_slope; 0 = flat"),
    ("seed", "7", "terrain seed"),
    ("terrain_px", "513", "heightmap resolution, 2^k + 1"),
    ("size_xy", "64.0", "terrain width (m)"),
    ("size_z", "3.0", "terrain height range (m)"),
    ("step", "0.004", "physics step (s)"),
    ("lidar_beams", "1024", "horizontal LiDAR samples"),
    ("lidar_channels", "16", "vertical LiDAR channels (1 = planar)"),
    ("lidar_rate", "10", "LiDAR rate (Hz)"),
    ("slip_lon", "0.0", "longitudinal wheel slip compliance when no terrain section is used"),
    ("slip_lat", "0.0", "lateral wheel slip compliance when no terrain section is used"),
    ("headless", "false", "true = no GUI (server only, headless rendering)"),
    ("log", "true", "write the ground-truth logs"),
    ("log_file", "", "robot CSV path; empty = ~/dupe_sim_logs/run_<timestamp>.csv "
                     "(terrain log goes next to it as terrain_<same>.csv)"),
    ("exit_on_finish", "true", "shut everything down when the scenario ends"),
]


def truthy(v):
    return str(v).lower() in ("1", "true", "yes", "on")


def shape_xml(spec, indent):
    """Shape keys of a region/event dict -> SDF child elements."""
    shape = spec.get("shape", "all")
    out = [f"{indent}<shape>{escape(shape)}</shape>"]
    if shape == "circle":
        cx, cy = spec["center"]
        out.append(f"{indent}<cx>{cx}</cx><cy>{cy}</cy><r>{spec['radius']}</r>")
    elif shape == "rect":
        (x0, y0), (x1, y1) = spec["min"], spec["max"]
        out.append(f"{indent}<x_min>{x0}</x_min><y_min>{y0}</y_min>"
                   f"<x_max>{x1}</x_max><y_max>{y1}</y_max>")
    return "\n".join(out)


def terrain_plugin_xml(terrain, robot, log_path):
    """Scenario `terrain:` section -> <plugin> block for the world."""
    lines = ['    <plugin filename="dupe_sim_terrain_dynamics" name="dupe_sim::TerrainDynamics">']
    classes = terrain["classes"]
    lines.append(f"      <base_class>{escape(terrain.get('base_class', next(iter(classes))))}"
                 "</base_class>")
    for name, c in classes.items():
        dry = c["dry"]
        wet = c.get("wet", dry)
        lines.append(f"      <class><name>{escape(name)}</name>"
                     f"<dry_lon>{dry[0]}</dry_lon><dry_lat>{dry[1]}</dry_lat>"
                     f"<wet_lon>{wet[0]}</wet_lon><wet_lat>{wet[1]}</wet_lat></class>")
    for r in terrain.get("regions", []):
        lines.append(f"      <region><class>{escape(r['class'])}</class>")
        lines.append(shape_xml(r, "        "))
        lines.append("      </region>")
    for e in terrain.get("events", []):
        if e.get("type", "rain") != "rain":
            raise ValueError(f"unsupported terrain event type: {e.get('type')}")
        lines.append(f"      <wetness_event><t_start>{e['t_start']}</t_start>"
                     f"<ramp>{e.get('ramp_s', 1.0)}</ramp>")
        lines.append(shape_xml(e, "        "))
        lines.append("      </wetness_event>")
    for wheel in ("left_wheel", "right_wheel"):
        lines.append(f"      <wheel>{robot}::{wheel}</wheel>")
    if log_path:
        lines.append(f"      <log_file>{escape(log_path)}</log_file>")
        lines.append("      <log_period>0.02</log_period>")
    lines.append("    </plugin>")
    return "\n".join(lines)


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

    # 0. Scenario and log paths (robot log and terrain log share one timestamp)
    scenario_path, scenario = None, {}
    if a["scenario"].lower() != "none":
        scenario_path = a["scenario"]
        if not scenario_path.endswith(".yaml"):
            scenario_path = os.path.join(share, "scenarios", scenario_path + ".yaml")
        with open(scenario_path) as f:
            scenario = yaml.safe_load(f)
    log_on = truthy(a["log"])
    run_log = os.path.expanduser(a["log_file"]) if a["log_file"] else os.path.expanduser(
        f"~/dupe_sim_logs/run_{time.strftime('%Y%m%d_%H%M%S')}.csv")
    terrain_log = os.path.join(os.path.dirname(run_log),
                               "terrain_" + os.path.basename(run_log).replace("run_", "", 1))
    if log_on:
        os.makedirs(os.path.dirname(run_log), exist_ok=True)

    # 1. Terrain-dynamics plugin block, if the scenario defines terrain
    extra_xml = ""
    if scenario.get("terrain"):
        extra_xml = terrain_plugin_xml(scenario["terrain"], robot, terrain_log if log_on else "")
    extra_path = os.path.join(work, "extra_world.xml")
    with open(extra_path, "w") as f:
        f.write(extra_xml)

    # 2. World
    tag = os.path.splitext(os.path.basename(scenario_path))[0] if scenario_path else "none"
    spawn_roll = 0.0
    if a["world"] in ("ramp", "side_slope"):
        side = a["world"] == "side_slope"
        world = os.path.join(work, f"world_{a['world']}{a['ramp_deg']}_{tag}.sdf")
        subprocess.run(["python3", os.path.join(lib, "make_ramp_world.py"),
                        "--slope", a["ramp_deg"], "--step", a["step"], "--world-name", WORLD,
                        "--extra-xml", extra_path, "--out", world] + (["--side"] if side else []),
                       check=True)
        spawn_z = 0.05
        if side:
            spawn_roll = math.radians(float(a["ramp_deg"]))  # sit flat on the tilted plate
    elif a["world"] == "terrain":
        world = os.path.join(work, f"world_{a['terrain_px']}_s{a['seed']}_{tag}.sdf")
        subprocess.run(["python3", os.path.join(lib, "make_terrain_world.py"),
                        "--size", a["terrain_px"], "--seed", a["seed"],
                        "--size-xy", a["size_xy"], "--size-z", a["size_z"],
                        "--step", a["step"], "--world-name", WORLD,
                        "--extra-xml", extra_path, "--out", world], check=True)
        spawn_z = PAD_LEVEL * float(a["size_z"]) + 0.05
    else:
        raise ValueError(f"world must be 'terrain', 'ramp' or 'side_slope', got '{a['world']}'")

    # 3. Robot description
    desc = xacro.process_file(
        os.path.join(get_package_share_directory("dupe_sim_description"), "urdf", "ugv.urdf.xacro"),
        mappings={"name": robot, "lidar_beams": a["lidar_beams"],
                  "lidar_channels": a["lidar_channels"], "lidar_rate": a["lidar_rate"],
                  "slip_lon": a["slip_lon"], "slip_lat": a["slip_lat"]},
    ).toxml()

    # 4. Bridge config for this robot
    with open(os.path.join(share, "config", "bridge.yaml.template")) as f:
        bridge_cfg = f.read().replace("{robot}", robot)
    bridge_yaml = os.path.join(work, f"bridge_{robot}.yaml")
    with open(bridge_yaml, "w") as f:
        f.write(bridge_cfg)

    # 5. Gazebo, started paused (no -r), with our plugin directory on its search path
    plugin_dir = os.path.join(get_package_prefix("dupe_sim_terrain"), "lib", "dupe_sim_terrain")
    plugin_path = ":".join(p for p in [plugin_dir, os.environ.get("GZ_SIM_SYSTEM_PLUGIN_PATH", "")]
                           if p)
    gz_cmd = ["gz", "sim", "-v", "3", world]
    if truthy(a["headless"]):
        gz_cmd[2:2] = ["-s", "--headless-rendering"]
    actions = [ExecuteProcess(cmd=gz_cmd, output="screen", on_exit=Shutdown(),
                              additional_env={"GZ_SIM_SYSTEM_PLUGIN_PATH": plugin_path})]

    actions += [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             namespace=robot, output="screen",
             parameters=[{"robot_description": desc, "use_sim_time": True,
                          "frame_prefix": f"{robot}/"}]),
        Node(package="ros_gz_sim", executable="create", output="screen",
             arguments=["-world", WORLD, "-topic", f"/{robot}/robot_description",
                        "-name", robot, "-z", f"{spawn_z:.3f}", "-R", f"{spawn_roll:.6f}"]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
             parameters=[{"config_file": bridge_yaml, "use_sim_time": True}]),
    ]

    if log_on:
        actions.append(Node(package="dupe_sim_evaluation", executable="gt_logger",
                            output="screen",
                            parameters=[{"robot": robot, "output": run_log,
                                         "use_sim_time": True}]))

    if scenario_path:
        actions.append(Node(package="dupe_sim_gazebo", executable="scenario_driver.py",
                            output="screen",
                            parameters=[{"robot": robot, "world": WORLD,
                                         "scenario": scenario_path, "use_sim_time": True}],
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
