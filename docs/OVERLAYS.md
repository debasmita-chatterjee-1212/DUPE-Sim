# Visual overlay: terrain classes and wetness in the Gazebo window

The terrain plugin paints each terrain class on the ground as a translucent coloured layer
and darkens it as rain soaks in, so a screenshot or video shows what the robot is driving on.

| Class | Colour |
| --- | --- |
| gravel | grey |
| grass | green |
| mud | brown |
| others | `color: [r, g, b]` in the scenario's class entry (0-1), else a fixed palette |

Wet ground: colour × (1 − 0.55·w), opacity 0.45 → 0.70 as wetness w goes 0 → 1, drawn in
steps of 0.1 (so the 10 s rain ramp darkens in 10 visible steps).

## Visual only

Drawn as Gazebo *markers* with GUI visibility. The LiDAR, the physics, the logs and the
results are exactly the same with or without it. Headless runs never draw it.

## Use

```bash
ros2 launch dupe_sim_gazebo sim.launch.py scenario:=agents_rain exit_on_finish:=false
ros2 launch dupe_sim_gazebo sim.launch.py scenario:=rain_onset exit_on_finish:=false overlay:=false   # plain terrain
```

`overlay:=auto` (default) = on when the GUI runs on the hilly terrain or on flat ground
(`world:=ramp ramp_deg:=0`, e.g. `flat_mud`); off for headless runs, ramps and side slopes.

Optional per-scenario tuning (all keys optional):

```yaml
overlay: {cell: 0.5, lift: 0.03, alpha: 0.45, half_extent: 32, grid: 4}
```

`cell` = patch resolution in metres (smaller = smoother region edges, more triangles).
`grid` = spacing of the grid lines draped over the ground (m, through the origin; 0 = none).
The hilly world turns off Gazebo's own flat 20 m grid (`<scene><grid>false</grid>`), which
cut through the hills; the draped grid replaces it over the whole map.

## How it is built

- The map is cut into 0.5 m cells (127 × 127 on the 64 m terrain). Each cell gets the class
  at its centre (same `ClassAt` as the physics, so the colours match exactly where the slip
  changes).
- Each cell corner sits at the highest ground within half a cell plus 3 cm, so the patches
  never dip under the hills (checked offline: min clearance 2.3 cm, typical 7 cm).
- One marker per (class, wetness step). The plugin redraws only when a wetness step changes,
  plus twice after the GUI appears (its window may still be loading).

## Limits

- Region edges are stepped at 0.5 m.
- Patches float a few cm above the ground, so the wheels look slightly sunk into them.
- Ramps and side slopes are not followed (overlay off there by default).
