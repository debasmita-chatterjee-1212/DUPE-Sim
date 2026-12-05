#!/usr/bin/env python3
"""Write a Gazebo Harmonic terrain world (no robot) for DUPE-Sim.

The heightmap PNG and textures are generated next to the world file if missing, so the
same (size, seed) always gives the same terrain. Robots are spawned separately.
"""
import argparse
import os
import struct

import numpy as np

from gen_heightmap import make_heightmap, write_png


def write_height_grid(path, png_px, size_xy, size_z):
    """Raw height grid for the C++ terrain plugin.

    Format (little-endian): int32 n, float64 size_xy, then n*n float32 heights in metres,
    row-major in IMAGE order (row 0 = first image row). How image rows/columns map to world
    x/y is decided by the plugin's mapping settings (see check_height_mapping.py).
    """
    h = png_px.astype(np.float32) / 255.0 * np.float32(size_z)
    with open(path, "wb") as f:
        f.write(struct.pack("<i", h.shape[0]))
        f.write(struct.pack("<d", float(size_xy)))
        f.write(h.astype("<f4").tobytes())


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


def world_sdf(world_name, hm, size_xy, size_z, step, render_engine, extra_xml=""):
    diffuse, normal = ensure_textures(os.path.dirname(hm))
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
    <!-- Gazebo's flat reference grid would cut through the hills; the terrain plugin draws a
         grid that follows the ground instead (overlay). -->
    <scene><grid>false</grid></scene>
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
{extra_xml}
  </world>
</sdf>
"""


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--size", type=int, default=513, help="heightmap px per side, 2^k + 1")
    p.add_argument("--seed", type=int, default=7)
    p.add_argument("--roughness", type=float, default=0.5)
    p.add_argument("--size-xy", type=float, default=64.0)
    p.add_argument("--size-z", type=float, default=3.0)
    p.add_argument("--pad-radius", type=float, default=3.0)
    p.add_argument("--step", type=float, default=0.004)
    p.add_argument("--render-engine", default="ogre2")
    p.add_argument("--world-name", default="dupe_terrain")
    p.add_argument("--extra-xml", default="", help="file whose XML is inserted into <world>")
    p.add_argument("--height-out", default="", help="also write the raw height grid here")
    p.add_argument("--out", required=True, help="world .sdf path")
    a = p.parse_args()

    folder = os.path.dirname(os.path.abspath(a.out))
    os.makedirs(folder, exist_ok=True)
    shape = ("" if (a.size_xy, a.size_z, a.roughness) == (64.0, 3.0, 0.5)
             else f"_x{a.size_xy:g}_z{a.size_z:g}_r{a.roughness:g}")
    hm = os.path.join(folder, f"terrain_{a.size}_s{a.seed}{shape}.png")
    px = make_heightmap(a.size, a.seed, a.roughness, a.size_xy, a.pad_radius)
    if not os.path.exists(hm):
        write_png(hm, px)
    if a.height_out:
        write_height_grid(a.height_out, px, a.size_xy, a.size_z)
    extra = open(a.extra_xml).read() if a.extra_xml else ""
    with open(a.out, "w") as f:
        f.write(world_sdf(a.world_name, hm, a.size_xy, a.size_z, a.step, a.render_engine, extra))
    print(f"world: {a.out}")


if __name__ == "__main__":
    main()
