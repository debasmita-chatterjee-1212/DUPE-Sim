#!/usr/bin/env python3
"""Write a Gazebo Harmonic world: heightmap terrain + one differential-drive UGV
with a GPU LiDAR and an IMU. All sweep parameters are command-line options.

Topics (Gazebo side):
  /model/ugv/cmd_vel      gz.msgs.Twist      (drive the robot)
  /model/ugv/odometry     gz.msgs.Odometry
  /scan                   gz.msgs.LaserScan  (+ /scan/points when vchannels > 1)
  /imu                    gz.msgs.IMU
  /world/dupe_gate1/stats gz.msgs.WorldStatistics (real-time factor)
"""
import argparse
import os

import numpy as np

from gen_heightmap import PAD_LEVEL, write_png

WORLD_NAME = "dupe_gate1"


def ensure_textures(folder):
    diffuse = os.path.join(folder, "tex_diffuse.png")
    normal = os.path.join(folder, "tex_normal.png")
    if not os.path.exists(diffuse):
        rng = np.random.default_rng(0)
        base = 110 + rng.integers(-12, 12, size=(64, 64, 1))
        write_png(diffuse, np.clip(base * np.array([1.0, 0.92, 0.78]), 0, 255).astype(np.uint8))
    if not os.path.exists(normal):
        write_png(normal, np.tile(np.array([128, 128, 255], np.uint8), (64, 64, 1)))
    return diffuse, normal


def lidar_vertical(vchannels):
    if vchannels <= 1:
        return ("<vertical><samples>1</samples><resolution>1</resolution>"
                "<min_angle>0</min_angle><max_angle>0</max_angle></vertical>")
    # 16-channel style: +/- 15 degrees
    return (f"<vertical><samples>{vchannels}</samples><resolution>1</resolution>"
            "<min_angle>-0.2618</min_angle><max_angle>0.2618</max_angle></vertical>")


def world_sdf(hm_path, size_xy, size_z, beams, vchannels, rate, step, render_engine):
    hm = os.path.abspath(hm_path)
    diffuse, normal = ensure_textures(os.path.dirname(hm))
    spawn_z = PAD_LEVEL * size_z + 0.05
    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="{WORLD_NAME}">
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

    <model name="terrain">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry>
            <heightmap>
              <uri>file://{hm}</uri>
              <size>{size_xy} {size_xy} {size_z}</size>
              <pos>0 0 0</pos>
            </heightmap>
          </geometry>
        </collision>
        <visual name="visual">
          <geometry>
            <heightmap>
              <use_terrain_paging>false</use_terrain_paging>
              <texture>
                <diffuse>file://{diffuse}</diffuse>
                <normal>file://{normal}</normal>
                <size>4</size>
              </texture>
              <uri>file://{hm}</uri>
              <size>{size_xy} {size_xy} {size_z}</size>
              <pos>0 0 0</pos>
            </heightmap>
          </geometry>
        </visual>
      </link>
    </model>

    <model name="ugv">
      <pose>0 0 {spawn_z:.3f} 0 0 0</pose>

      <link name="chassis">
        <pose>0 0 0.15 0 0 0</pose>
        <inertial>
          <mass>10</mass>
          <inertia><ixx>0.1667</ixx><iyy>0.3333</iyy><izz>0.4333</izz>
            <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
        </inertial>
        <collision name="collision"><geometry><box><size>0.6 0.4 0.2</size></box></geometry></collision>
        <visual name="visual"><geometry><box><size>0.6 0.4 0.2</size></box></geometry>
          <material><diffuse>0.2 0.4 0.8 1</diffuse></material></visual>

        <sensor name="lidar" type="gpu_lidar">
          <pose>0.1 0 0.15 0 0 0</pose>
          <topic>scan</topic>
          <update_rate>{rate}</update_rate>
          <always_on>1</always_on>
          <visualize>false</visualize>
          <lidar>
            <scan>
              <horizontal><samples>{beams}</samples><resolution>1</resolution>
                <min_angle>-3.14159</min_angle><max_angle>3.14159</max_angle></horizontal>
              {lidar_vertical(vchannels)}
            </scan>
            <range><min>0.15</min><max>20.0</max><resolution>0.01</resolution></range>
          </lidar>
        </sensor>

        <sensor name="imu" type="imu">
          <always_on>1</always_on>
          <update_rate>100</update_rate>
          <topic>imu</topic>
        </sensor>
      </link>

      <link name="left_wheel">
        <pose>0.1 0.25 0.1 -1.5707 0 0</pose>
        <inertial><mass>1</mass>
          <inertia><ixx>0.00271</ixx><iyy>0.00271</iyy><izz>0.005</izz>
            <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
        <collision name="collision"><geometry><cylinder><radius>0.1</radius><length>0.05</length></cylinder></geometry></collision>
        <visual name="visual"><geometry><cylinder><radius>0.1</radius><length>0.05</length></cylinder></geometry></visual>
      </link>

      <link name="right_wheel">
        <pose>0.1 -0.25 0.1 -1.5707 0 0</pose>
        <inertial><mass>1</mass>
          <inertia><ixx>0.00271</ixx><iyy>0.00271</iyy><izz>0.005</izz>
            <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
        <collision name="collision"><geometry><cylinder><radius>0.1</radius><length>0.05</length></cylinder></geometry></collision>
        <visual name="visual"><geometry><cylinder><radius>0.1</radius><length>0.05</length></cylinder></geometry></visual>
      </link>

      <link name="caster">
        <pose>-0.22 0 0.05 0 0 0</pose>
        <inertial><mass>0.5</mass>
          <inertia><ixx>0.0005</ixx><iyy>0.0005</iyy><izz>0.0005</izz>
            <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
        <collision name="collision"><geometry><sphere><radius>0.05</radius></sphere></geometry>
          <surface><friction><ode><mu>0</mu><mu2>0</mu2></ode></friction></surface></collision>
        <visual name="visual"><geometry><sphere><radius>0.05</radius></sphere></geometry></visual>
      </link>

      <joint name="left_wheel_joint" type="revolute">
        <parent>chassis</parent><child>left_wheel</child>
        <axis><xyz>0 0 1</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis>
      </joint>
      <joint name="right_wheel_joint" type="revolute">
        <parent>chassis</parent><child>right_wheel</child>
        <axis><xyz>0 0 1</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis>
      </joint>
      <joint name="caster_joint" type="fixed">
        <parent>chassis</parent><child>caster</child>
      </joint>

      <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
        <left_joint>left_wheel_joint</left_joint>
        <right_joint>right_wheel_joint</right_joint>
        <wheel_separation>0.5</wheel_separation>
        <wheel_radius>0.1</wheel_radius>
        <odom_publish_frequency>20</odom_publish_frequency>
        <topic>/model/ugv/cmd_vel</topic>
        <odom_topic>/model/ugv/odometry</odom_topic>
      </plugin>
    </model>
  </world>
</sdf>
"""


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--heightmap", required=True, help="PNG from gen_heightmap.py")
    p.add_argument("--size-xy", type=float, default=64.0)
    p.add_argument("--size-z", type=float, default=3.0)
    p.add_argument("--beams", type=int, default=360)
    p.add_argument("--vchannels", type=int, default=1, help="1 = planar, 16 = 3D LiDAR")
    p.add_argument("--rate", type=float, default=10.0, help="LiDAR rate in Hz")
    p.add_argument("--step", type=float, default=0.004, help="physics step in s")
    p.add_argument("--render-engine", default="ogre2")
    p.add_argument("--out", default="world.sdf")
    a = p.parse_args()
    with open(a.out, "w") as f:
        f.write(world_sdf(a.heightmap, a.size_xy, a.size_z, a.beams, a.vchannels,
                          a.rate, a.step, a.render_engine))
    print(f"wrote {a.out}")


if __name__ == "__main__":
    main()
