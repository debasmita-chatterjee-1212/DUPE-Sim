#!/usr/bin/env python3
"""Write a calibration world: flat ground plus one straight ramp (or a side slope).

The robot spawns at the origin facing +x; the ramp's top surface starts at ground level at
x = ramp_start and rises along +x. Used by calibrate_slip.py to measure slip versus slope
and slip compliance on clean geometry (the hilly terrain mixes slopes).
"""
import argparse
import math


def side_slope_xml(slope_deg, x_min=-5.0, x_max=25.0, width=14.0, thickness=0.4):
    """A wide plate tilted about the x axis: driving along +x, the ground rises to the left
    (+y) by slope_deg. Its top surface passes through the origin, where the robot spawns."""
    th = math.radians(slope_deg)
    length = x_max - x_min
    cx = 0.5 * (x_min + x_max)
    # top surface through the origin: centre = -(thickness/2) * surface normal
    cy = 0.5 * thickness * math.sin(th)
    cz = -0.5 * thickness * math.cos(th)
    return f"""
    <model name="side_slope">
      <static>true</static>
      <pose>{cx:.4f} {cy:.4f} {cz:.4f} {th:.6f} 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>{length} {width} {thickness}</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>{length} {width} {thickness}</size></box></geometry>
          <material><diffuse>0.5 0.55 0.4 1</diffuse></material>
        </visual>
      </link>
    </model>"""


def ramp_world_sdf(world_name, slope_deg, step, render_engine, extra_xml="",
                   ramp_start=3.0, length=14.0, width=4.0, thickness=0.4, side=False):
    th = math.radians(slope_deg)
    ramp = ""
    if side:
        ramp = side_slope_xml(slope_deg)
    elif slope_deg > 0:
        # midpoint of the top surface, then move half a thickness along the inward normal
        mx = ramp_start + 0.5 * length * math.cos(th)
        mz = 0.5 * length * math.sin(th)
        cx = mx + 0.5 * thickness * math.sin(th)
        cz = mz - 0.5 * thickness * math.cos(th)
        ramp = f"""
    <model name="ramp">
      <static>true</static>
      <pose>{cx:.4f} 0 {cz:.4f} 0 {-th:.6f} 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>{length} {width} {thickness}</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>{length} {width} {thickness}</size></box></geometry>
          <material><diffuse>0.55 0.5 0.4 1</diffuse></material>
        </visual>
      </link>
    </model>"""
    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="{world_name}">
    <physics name="step" type="ignored">
      <max_step_size>{step}</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>{render_engine}</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <model name="ground">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <material><diffuse>0.45 0.45 0.4 1</diffuse></material>
        </visual>
      </link>
    </model>
{ramp}
{extra_xml}
  </world>
</sdf>
"""


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--slope", type=float, default=10.0, help="ramp slope in degrees (0 = flat)")
    p.add_argument("--side", action="store_true",
                   help="side slope instead of a ramp: drive across it, the ground rises to the left")
    p.add_argument("--step", type=float, default=0.004)
    p.add_argument("--render-engine", default="ogre2")
    p.add_argument("--world-name", default="dupe_terrain")
    p.add_argument("--extra-xml", default="")
    p.add_argument("--out", required=True)
    a = p.parse_args()
    extra = open(a.extra_xml).read() if a.extra_xml else ""
    with open(a.out, "w") as f:
        f.write(ramp_world_sdf(a.world_name, a.slope, a.step, a.render_engine, extra,
                               side=a.side))
    print(f"world: {a.out}")


if __name__ == "__main__":
    main()
