# Simulation Demonstrations

This document presents visual demonstrations of
the DUPE-Sim autonomous ground navigation platform.

All screenshots and animations are captured from
actual simulation executions using Gazebo and RViz.

The demonstrations illustrate system functionality
and complement the quantitative experimental
evaluation.

---

## 1. Integrated Simulation and Navigation

DUPE-Sim combines physics-based environmental
simulation with real-time perception and
motion planning.

![Integrated execution](../assets/gifs/gazebo_rviz_integration.gif)

*Simultaneous Gazebo and RViz execution during
an autonomous navigation mission.*

![Integrated simulation screenshot](../assets/screenshots/gazebo_rviz_integration.png)

---

## 2. Outdoor Terrain Environment

The simulation environment incorporates uneven
terrain, weather change with heavy rain, different surface regions and moving
pedestrian and vehicle agents.

![Outdoor terrain](../assets/screenshots/outdoor_terrain.png)

![Terrain navigation](../assets/gifs/terrain_navigation.gif)

*Navigation within the simulated outdoor environment with heavy rain and three different types of terrain structure.
Playback accelerated to three times the original
recording speed.*

---

## 3. Dynamic-Agent Encounters

The simulation supports navigation scenarios
involving multiple moving agents.

Pedestrians and vehicles are represented using
simplified geometric models to facilitate
controlled experimental evaluation.

### Dense-Agent Navigation

![Dense encounter environment](../assets/screenshots/dense_encounter.png)

![Dense agent navigation](../assets/gifs/dense_agent_navigation.gif)

### Dynamic-Agent Interaction

![Dynamic agent encounter](../assets/gifs/dynamic_agent_encounter.gif)

![Encounter screenshot](../assets/screenshots/dynamic_agent_encounter.png)

These demonstrations illustrate the interaction
conditions investigated within the navigation
framework.

They do not independently establish collision-free
operation or comparative planner superiority.

---

## 4. Elevation Mapping and Motion Planning

RViz provides visualization of the robot's
environmental representation and navigation state.

The visualization includes:

- Terrain elevation representation.
- LiDAR observations.
- Tracked-agent visualization.
- Current planned trajectory.
- Mission route.
- Previously traversed robot path.
- Robot footprint and estimated pose.

![RViz mapping and planning](../assets/screenshots/rviz_mapping_planning.png)

### Mapping and Trajectory Updates

![Mapping and planning](../assets/gifs/mapping_and_planning.gif)

*Evolution of the environmental representation
and navigation trajectory during mission execution.*

### Local Planning

![Local planning](../assets/gifs/rviz_local_planning.gif)

*Visualization of the robot's local navigation
state and planned motion.*

---

## 5. Visualization Conventions

The RViz interface provides complementary
representations of the environment and robot
navigation behaviour.

| Visual element | Representation |
|---|---|
| Coloured terrain points | Elevation-map representation |
| White point observations | LiDAR measurements |
| Orange route | Mission route |
| Yellow trajectory | Previously traversed robot path |
| Green trajectory | Current local plan |

The Gazebo environment uses simplified visual
representations of the robot and dynamic agents.

The emphasis is on simulation dynamics,
perception, navigation and experimental
evaluation rather than photorealistic rendering.

---

## 6. Demonstration Scope

The visual demonstrations illustrate the
operation of the integrated simulation platform.

They are qualitative examples and are not
substitutes for controlled experimental evidence.

Quantitative comparisons of localisation,
mapping, prediction calibration, mission
performance and safety-related behaviour
are reported separately.

---

## Related Documentation

- [System architecture](ARCHITECTURE.md)
- [Technical methodology](METHODOLOGY.md)
- [Experimental methodology](EXPERIMENTS.md)
- [Results and discussion](DISCUSSION.md)
- [Experimental results](../results/README.md)
- [Final statistical report](../results/report.md)
