"""DUPE-Sim v0.2 bringup: world + one UGV + bridge + scenario + ground-truth logs.

Examples
  ros2 launch dupe_sim_gazebo sim.launch.py                          # GUI, circle_climb
  ros2 launch dupe_sim_gazebo sim.launch.py headless:=true           # batch run
  ros2 launch dupe_sim_gazebo sim.launch.py scenario:=rain_onset     # traction changes mid-run
  ros2 launch dupe_sim_gazebo sim.launch.py scenario:=agents_rain    # + pedestrians and vehicles
  ros2 launch dupe_sim_gazebo sim.launch.py world:=ramp ramp_deg:=10 scenario:=ramp_climb
  ros2 launch dupe_sim_gazebo sim.launch.py world:=side_slope ramp_deg:=10 scenario:=side_traverse
  ros2 launch dupe_sim_gazebo sim.launch.py scenario:=none           # drive it yourself

The world starts PAUSED; the scenario driver unpauses it once everything is ready, runs
the scenario on sim time and (by default) shuts the whole launch down when it finishes.

If the scenario file has a `terrain:` and/or `agents:` section, the terrain-dynamics plugin
is added to the world: it sets each wheel's slip from the terrain class under it and the
wetness at that time, applies rolling resistance, and moves the agents (pedestrians,
vehicles) over the terrain. Without one, the wheels keep the slip_lon / slip_lat values.
Agents follow the heightmap using ~/.dupe_sim/heightmap_mapping.yaml (from
check_height_mapping.py).

With a GUI, the terrain classes are painted on the ground (translucent: gravel grey, grass
green, mud brown, or `color: [r, g, b]` per class) and darken as rain soaks in. This is
drawn as GUI-only markers: the LiDAR, the physics and the logs are unaffected.

LiDAR weather (lidar_weather.py): Gazebo's ideal cloud goes to
/dupe_sim/ground_truth/<robot>/scan/points_ideal; the robot gets /<robot>/scan/points with
range noise, rain losses, wet-ground losses and raindrop clutter (scenario `lidar:` section).

Elevation map (dupe_sim_perception/elevation_mapper.py): the robot's own 2.5D map from
/<robot>/scan/points + wheel odometry + IMU (no ground truth); snapshots every 5 s to
~/dupe_sim_logs/emap_<timestamp>/ for emap_eval.py.

Obstacle tracker (dupe_sim_perception/object_tracker.py): detects and tracks pedestrians and
vehicles in /<robot>/scan/points, in the elevation map's frame; /<robot>/tracks for RViz and
~/dupe_sim_logs/tracks_<timestamp>.csv for track_eval.py.

Planner (dupe_sim_planning/mppi_planner.py): for scenarios with `goals:`, drives the robot
with MPPI on its own map and tracks; ~/dupe_sim_logs/nav_<timestamp>.csv for nav_eval.py.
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
    ("roughness", "0.5", "terrain roughness: weight of the finer noise octaves (0-1)"),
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
    ("lidar_weather", "auto", "LiDAR weather model between Gazebo and the robot: auto = on when "
                              "the scenario has a terrain or lidar section, true, false"),
    ("elevation_map", "auto", "robot's own elevation map (dupe_sim_perception): auto = on for "
                              "world:=terrain, true, false"),
    ("tracker", "auto", "robot's obstacle tracker (dupe_sim_perception): auto = on when the "
                        "scenario has agents and the elevation map runs, true, false"),
    ("localization", "auto", "robot pose for the map and planner: wio (wheel-inertial "
                             "odometry) or truth (oracle, benchmark control); auto = the "
                             "scenario's localization: key, else wio"),
    ("planner", "auto", "MPPI planner (dupe_sim_planning): auto = on when the scenario has goals"),
    ("overlay", "auto", "paint terrain classes / wetness in the GUI: auto = on when a GUI "
                        "runs on hilly terrain or flat ground, true, false"),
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


DEFAULT_TERRAIN = {"base_class": "ground", "classes": {"ground": {"dry": [0.0, 0.0]}}}
MAPPING_FILE = os.path.expanduser("~/.dupe_sim/heightmap_mapping.yaml")


def pair(c, key, default):
    v = c.get(key, default)
    return (v, v) if isinstance(v, (int, float)) else (v[0], v[1] if len(v) > 1 else v[0])


def agent_xml(ag):
    """One agent -> <agent> block for the plugin."""
    out = [f"      <agent><name>{escape(ag['name'])}</name><type>{escape(ag['type'])}</type>"
           f"<motion>{escape(ag.get('motion', 'waypoints'))}</motion>"
           f"<speed>{ag.get('speed', 1.0)}</speed>"]
    if "waypoints" in ag:
        out.append("        <waypoints>" + "; ".join(f"{x} {y}" for x, y in ag["waypoints"])
                   + "</waypoints>")
    if "start" in ag:
        out.append(f"        <x>{ag['start'][0]}</x><y>{ag['start'][1]}</y>")
    for key in ("heading_deg", "seed", "turn_sigma_deg"):
        if key in ag:
            out.append(f"        <{key}>{ag[key]}</{key}>")
    out.append("      </agent>")
    return "\n".join(out)


def agent_model_xml(ag):
    """Visible, collidable model the plugin moves (gravity off, pose set every step)."""
    if ag["type"] == "vehicle":
        geom, h, color, mass = "<box><size>1.0 0.6 0.5</size></box>", 0.5, "0.8 0.15 0.1 1", 80
    else:
        geom, h, color, mass = ("<cylinder><radius>0.25</radius><length>1.7</length></cylinder>",
                                1.7, "0.95 0.6 0.1 1", 70)
    x, y = ag["waypoints"][0] if "waypoints" in ag else ag.get("start", [0, 0])
    return f"""
    <model name="{escape(ag['name'])}">
      <pose>{x} {y} 5 0 0 0</pose>
      <link name="body">
        <gravity>false</gravity>
        <inertial><mass>{mass}</mass>
          <inertia><ixx>10</ixx><iyy>10</iyy><izz>10</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
        </inertial>
        <collision name="collision"><pose>0 0 {h / 2} 0 0 0</pose><geometry>{geom}</geometry></collision>
        <visual name="visual"><pose>0 0 {h / 2} 0 0 0</pose><geometry>{geom}</geometry>
          <material><diffuse>{color}</diffuse><ambient>{color}</ambient></material></visual>
      </link>
    </model>"""


def read_mapping():
    """Heightmap image-to-world mapping found by check_height_mapping.py (or defaults)."""
    m = {"spacing": "n", "flip_x": False, "flip_y": True, "transpose": False}
    if os.path.exists(MAPPING_FILE):
        with open(MAPPING_FILE) as f:
            m.update({k: v for k, v in (yaml.safe_load(f) or {}).items() if k in m})
    else:
        print(f"[sim.launch] {MAPPING_FILE} not found: agents use the default heightmap "
              "mapping; run check_height_mapping.py on a terrain run")
    return m


def terrain_plugin_xml(scenario, robot, terrain_log, agent_log, height_file,
                       overlay=False):
    """Scenario `terrain:` / `agents:` / `coupling:` sections -> <plugin> block."""
    terrain = scenario.get("terrain") or DEFAULT_TERRAIN
    coupling = scenario.get("coupling", {})
    lines = ['    <plugin filename="dupe_sim_terrain_dynamics" name="dupe_sim::TerrainDynamics">']
    classes = terrain["classes"]
    lines.append(f"      <base_class>{escape(terrain.get('base_class', next(iter(classes))))}"
                 "</base_class>")
    for name, c in classes.items():
        dry = c["dry"]
        wet = c.get("wet", dry)
        rr, ped, veh = pair(c, "rr", 0.0), pair(c, "ped", 1.0), pair(c, "veh", 1.0)
        lines.append(f"      <class><name>{escape(name)}</name>"
                     f"<dry_lon>{dry[0]}</dry_lon><dry_lat>{dry[1]}</dry_lat>"
                     f"<wet_lon>{wet[0]}</wet_lon><wet_lat>{wet[1]}</wet_lat>"
                     f"<rr_dry>{rr[0]}</rr_dry><rr_wet>{rr[1]}</rr_wet>"
                     f"<ped_dry>{ped[0]}</ped_dry><ped_wet>{ped[1]}</ped_wet>"
                     f"<veh_dry>{veh[0]}</veh_dry><veh_wet>{veh[1]}</veh_wet>"
                     + (f"<color>{' '.join(str(v) for v in c['color'][:3])}</color>"
                        if "color" in c else "") + "</class>")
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
    lines.append(f"      <robot_link>{robot}::base_footprint</robot_link>"
                 "<robot_mass>12.5</robot_mass>")
    if height_file:
        m = read_mapping()
        lines.append(f"      <heightmap><file>{escape(height_file)}</file>"
                     f"<spacing>{m['spacing']}</spacing>"
                     f"<flip_x>{str(m['flip_x']).lower()}</flip_x>"
                     f"<flip_y>{str(m['flip_y']).lower()}</flip_y>"
                     f"<transpose>{str(m['transpose']).lower()}</transpose></heightmap>")
    for ag in scenario.get("agents", []):
        lines.append(agent_xml(ag))
    if "agent_bounds" in scenario:
        # agents reflect off |x|, |y| = bounds (m); default 28 = the whole map
        lines.append(f"      <bounds>{float(scenario['agent_bounds'])}</bounds>")
    rx = scenario.get("agent_reaction")
    if rx:
        # agents react to the robot (week 14); `agent_reaction: true` takes the defaults
        rx = rx if isinstance(rx, dict) else {}
        lines.append("      <reaction><enabled>true</enabled>" + "".join(
            f"<{k}>{float(rx[k])}</{k}>" for k in
            ("range", "clearance", "horizon", "gain", "fov_deg", "veh_lat") if k in rx)
            + "</reaction>")
    for key in ("agents_follow_terrain", "agent_speed_from_terrain", "rolling_resistance"):
        lines.append(f"      <{key}>{str(coupling.get(key, True)).lower()}</{key}>")
    if terrain_log:
        lines.append(f"      <log_file>{escape(terrain_log)}</log_file>")
        lines.append(f"      <agent_log_file>{escape(agent_log)}</agent_log_file>")
        lines.append("      <log_period>0.02</log_period>")
    if overlay:
        ov = scenario.get("overlay", {})
        lines.append(f"      <overlay><enabled>true</enabled><cell>{ov.get('cell', 0.5)}</cell>"
                     f"<lift>{ov.get('lift', 0.03)}</lift><alpha>{ov.get('alpha', 0.45)}</alpha>"
                     f"<half_extent>{ov.get('half_extent', 32)}</half_extent>"
                     f"<grid>{ov.get('grid', 4)}</grid></overlay>")
    lines.append("    </plugin>")
    return "\n".join(lines) + "".join(agent_model_xml(ag) for ag in scenario.get("agents", []))


def terrain_tag(px, seed, size_xy, size_z, roughness):
    """File-name tag of a heightmap: the historic name for the default shape (64 m, 3 m,
    roughness 0.5), every shape parameter in it otherwise (so terrains never share files)."""
    base = f"{int(px)}_s{int(seed)}"
    if (float(size_xy), float(size_z), float(roughness)) == (64.0, 3.0, 0.5):
        return base
    return f"{base}_x{float(size_xy):g}_z{float(size_z):g}_r{float(roughness):g}"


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
    # a scenario may fix the terrain shape (missions do): it overrides the launch arguments
    for key, arg in (("seed", "seed"), ("size_xy", "size_xy"), ("size_z", "size_z"),
                     ("roughness", "roughness"), ("px", "terrain_px")):
        if key in (scenario.get("terrain_shape") or {}):
            a[arg] = str(scenario["terrain_shape"][key])
    ttag = terrain_tag(a["terrain_px"], a["seed"], a["size_xy"], a["size_z"], a["roughness"])
    log_on = truthy(a["log"])
    run_log = os.path.expanduser(a["log_file"]) if a["log_file"] else os.path.expanduser(
        f"~/dupe_sim_logs/run_{time.strftime('%Y%m%d_%H%M%S')}.csv")
    stamp = os.path.basename(run_log).replace("run_", "", 1)
    terrain_log = os.path.join(os.path.dirname(run_log), "terrain_" + stamp)
    agent_log = os.path.join(os.path.dirname(run_log), "agents_" + stamp)
    height_file = (os.path.join(work, f"height_{ttag}.bin")
                   if a["world"] == "terrain" else "")
    if log_on:
        os.makedirs(os.path.dirname(run_log), exist_ok=True)

    # 1. Terrain-dynamics plugin block, if the scenario defines terrain
    # Overlay: only drawn on ground it can follow (hilly heightmap or flat ground), and only
    # useful with a GUI.
    flat = a["world"] == "ramp" and float(a["ramp_deg"]) == 0.0
    overlay = (truthy(a["overlay"]) if a["overlay"].lower() != "auto"
               else not truthy(a["headless"]) and (a["world"] == "terrain" or flat))
    if overlay and not (a["world"] == "terrain" or flat):
        print("[sim.launch] overlay: drawn on flat ground; it will not follow the ramp/slope")
    extra_xml = ""
    if scenario.get("terrain") or scenario.get("agents"):
        extra_xml = terrain_plugin_xml(scenario, robot, terrain_log if log_on else "",
                                       agent_log, height_file, overlay)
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
        world = os.path.join(work, f"world_{ttag}_{tag}.sdf")
        subprocess.run(["python3", os.path.join(lib, "make_terrain_world.py"),
                        "--size", a["terrain_px"], "--seed", a["seed"],
                        "--size-xy", a["size_xy"], "--size-z", a["size_z"],
                        "--roughness", a["roughness"],
                        "--step", a["step"], "--world-name", WORLD,
                        "--extra-xml", extra_path, "--height-out", height_file,
                        "--out", world], check=True)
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

    # 4. Bridge config for this robot. With the LiDAR weather model on, Gazebo's ideal cloud
    # goes to a ground-truth topic and the model publishes the robot's /<robot>/scan/points.
    weather = (truthy(a["lidar_weather"]) if a["lidar_weather"].lower() != "auto"
               else bool(scenario.get("terrain") or scenario.get("lidar")))
    with open(os.path.join(share, "config", "bridge.yaml.template")) as f:
        bridge_cfg = f.read()
    if weather:
        bridge_cfg = bridge_cfg.replace('ros_topic_name: "/{robot}/scan/points"',
                                        'ros_topic_name: "/dupe_sim/ground_truth/{robot}/scan/points_ideal"')
    bridge_cfg = bridge_cfg.replace("{robot}", robot)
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

    if weather:
        actions.append(Node(package="dupe_sim_gazebo", executable="lidar_weather.py",
                            output="screen",
                            parameters=[{"robot": robot, "scenario": scenario_path or "",
                                         "height_file": height_file,
                                         "log_file": os.path.join(os.path.dirname(run_log),
                                                                  "lidar_" + stamp) if log_on else "",
                                         "use_sim_time": True}]))

    emap = (truthy(a["elevation_map"]) if a["elevation_map"].lower() != "auto"
            else a["world"] == "terrain")
    if emap:
        actions.append(Node(package="dupe_sim_perception", executable="elevation_mapper.py",
                            output="screen",
                            parameters=[{"robot": robot, "use_sim_time": True,
                                         "localization": (a["localization"]
                                                          if a["localization"] != "auto" else
                                                          str(scenario.get("localization",
                                                                           "wio"))),
                                         "snapshot_dir": os.path.join(
                                             os.path.dirname(run_log),
                                             "emap_" + os.path.splitext(stamp)[0])
                                         if log_on else ""}]))

    track = (truthy(a["tracker"]) if a["tracker"].lower() != "auto"
             else emap and bool(scenario.get("agents")))
    if track:
        actions.append(Node(package="dupe_sim_perception", executable="object_tracker.py",
                            output="screen",
                            parameters=[{"robot": robot, "use_sim_time": True,
                                         "lidar_beams": int(a["lidar_beams"]),
                                         "log_file": os.path.join(os.path.dirname(run_log),
                                                                  "tracks_" + stamp)
                                         if log_on else ""}]))

    plan = (truthy(a["planner"]) if a["planner"].lower() != "auto"
            else bool(scenario.get("goals")))
    if plan:
        actions.append(Node(package="dupe_sim_planning", executable="mppi_planner.py",
                            output="screen",
                            parameters=[{"robot": robot, "scenario": scenario_path,
                                         "use_sim_time": True,
                                         "log_file": os.path.join(os.path.dirname(run_log),
                                                                  "nav_" + stamp)
                                         if log_on else ""}]))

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
