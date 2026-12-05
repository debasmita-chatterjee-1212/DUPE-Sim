# DUPE-Sim

### Uncertainty-Aware Autonomous Ground Navigation in Dynamic Outdoor Environments

![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-orange)
![Python](https://img.shields.io/badge/Python-3776AB)
![C++](https://img.shields.io/badge/C%2B%2B-00599C)
![Docker](https://img.shields.io/badge/Docker-Supported-2496ED)
![Domain](https://img.shields.io/badge/Domain-Autonomous%20Robotics-168575)

DUPE-Sim is a modular robotics simulation and
experimental research platform for investigating
uncertainty-aware autonomous ground navigation
in dynamic outdoor environments.

The framework integrates physics-based terrain
simulation, onboard localisation, probabilistic
elevation mapping, dynamic-agent tracking,
adaptive conformal prediction and terrain-aware
Model Predictive Path Integral (MPPI) control.

It investigates how environmental disturbances,
perception uncertainty and planning conservatism
influence navigation performance, safety-related
behaviour and interactions with surrounding agents.

![DUPE-Sim integrated demonstration](assets/gifs/gazebo_rviz_integration.gif)

*Integrated Gazebo simulation and RViz perception
and planning during autonomous mission execution.*

---

## Project at a Glance

| Component | Scope |
|---|---|
| Simulation framework | ROS 2 Jazzy and Gazebo Harmonic |
| Robot | Differential-drive unmanned ground vehicle |
| Environment | Uneven terrain, variable wetness, wheel slip and dynamic agents |
| Localisation | Wheel–IMU odometry with LiDAR correction |
| Mapping | Probabilistic 2.5D elevation mapping |
| Prediction | Kalman tracking and adaptive conformal calibration |
| Planning | Terrain-aware and uncertainty-aware MPPI |
| Adaptation | Progress-dependent margin relaxation and agent-relevance gating |
| Architecture | Seven modular ROS 2 packages |
| Experimental evaluation | 280 principal simulation runs |
| Final benchmark | 240 runs across three planners and two encounter scenarios |
| Deployment support | Docker and configurable YAML missions |

---

## 1. Research Motivation

Autonomous ground navigation in outdoor environments
requires more than geometric obstacle avoidance.

Terrain-dependent mobility disturbances, imperfect
localisation, degraded sensor observations and
unpredictable surrounding agents introduce
uncertainty throughout the navigation pipeline.

Although uncertainty-aware planning can encourage
more cautious navigation, excessive conservatism
may restrict mission progress without producing
a corresponding improvement in safety-related
outcomes.

DUPE-Sim investigates these relationships through
an integrated simulation and controlled experimental
evaluation framework.

### Research Objectives

- Investigate the effects of environmental
  disturbances on localisation and mapping.
- Evaluate the reliability of probabilistic
  terrain representations.
- Improve the empirical calibration of dynamic-agent
  prediction uncertainty.
- Investigate the trade-off between prediction
  uncertainty, navigation progress and safety-related
  behaviour.
- Evaluate adaptive mechanisms for managing
  excessive planning conservatism.
- Characterize interactions between the robot
  and surrounding dynamic agents.

[Research objectives and contributions](docs/RESEARCH.md)

---

## 2. Core Technical Contributions

### Dynamic Outdoor Environment Simulation

- Procedurally generated terrain elevation.
- Multiple terrain surface classes.
- Spatially and temporally varying wetness.
- Terrain-dependent longitudinal and lateral
  wheel slip.
- Rolling resistance.
- Weather-dependent LiDAR degradation.
- Reactive and non-reactive pedestrian and
  vehicle agents.

Dynamic terrain refers primarily to changing
surface mobility properties and environmental
conditions rather than deformation of the
terrain geometry.

![Dynamic environment navigation](assets/gifs/dense_agent_navigation.gif)

### Probabilistic Perception

- Onboard wheel–IMU localisation with
  LiDAR-based correction.
- Oracle-localisation experimental control.
- Probabilistic 2.5D elevation mapping.
- Dynamic-agent masking.
- Kalman-filter-based agent tracking.
- Multi-horizon constant-velocity prediction.
- Adaptive uncertainty calibration.

![Elevation mapping and motion planning](assets/screenshots/rviz_mapping_planning.png)

### Uncertainty-Aware Motion Planning

- Vectorized MPPI trajectory rollouts.
- Terrain-aware navigation costs.
- Dynamic-agent collision and proximity costs.
- Covariance-based prediction regions.
- Adaptive conformal prediction regions.
- Progress-dependent uncertainty-margin relaxation.
- Agent-relevance gating.
- Receding-horizon control.

### Experimental Infrastructure

- Configurable YAML missions.
- Automated seeded benchmark execution.
- Multi-level performance metric collection.
- Paired statistical comparisons.
- Automated statistical reports and figures.
- Browser-based reporting and simulation replay.
- Containerized execution support.

[Technical methodology](docs/METHODOLOGY.md) |
[Simulation demonstrations](docs/DEMONSTRATIONS.md)

---

## 3. System Architecture

The platform follows a modular, closed-loop
architecture connecting environmental simulation,
perception, planning and experimental evaluation.

```mermaid
flowchart TB
    subgraph SIM["Simulation Layer"]
        DESC["Robot description"]
        TERR["Terrain dynamics"]
        GAZ["Gazebo environment"]
    end

    subgraph NAV["Autonomous Navigation Layer"]
        PERC["Localisation and perception"]
        PLAN["Uncertainty-aware MPPI"]
    end

    subgraph EXP["Experimental and Application Layer"]
        EVAL["Evaluation and benchmarking"]
        PLAT["Mission interface and reporting"]
    end

    DESC --> GAZ
    TERR --> GAZ
    GAZ -->|Sensor observations| PERC
    PERC -->|Pose, maps and predictions| PLAN
    PLAN -->|Motion commands| GAZ

    PLAT -->|Mission configuration| GAZ
    PLAT -->|Navigation goals| PLAN

    GAZ -.->|Reference states| EVAL
    PERC -.->|Perception diagnostics| EVAL
    PLAN -.->|Planning diagnostics| EVAL
    EVAL -->|Results| PLAT

    classDef simulation fill:#E8EFF7,stroke:#52769B,color:#18334F
    classDef navigation fill:#E1F2EB,stroke:#398573,color:#16483C
    classDef evaluation fill:#EEE8F6,stroke:#8766A8,color:#493461

    class DESC,TERR,GAZ simulation
    class PERC,PLAN navigation
    class EVAL,PLAT evaluation
```

### ROS 2 Packages

| Package | Responsibility |
|---|---|
| [dupe_sim_description](dupe_sim_ws/src/dupe_sim_description/) | Robot and sensor configuration |
| [dupe_sim_gazebo](dupe_sim_ws/src/dupe_sim_gazebo/) | Simulation environments and scenarios |
| [dupe_sim_terrain](dupe_sim_ws/src/dupe_sim_terrain/) | Terrain-dependent mobility dynamics |
| [dupe_sim_perception](dupe_sim_ws/src/dupe_sim_perception/) | Mapping, tracking and uncertainty calibration |
| [dupe_sim_planning](dupe_sim_ws/src/dupe_sim_planning/) | MPPI and adaptive planning |
| [dupe_sim_evaluation](dupe_sim_ws/src/dupe_sim_evaluation/) | Benchmarking and evaluation |
| [dupe_sim_platform](dupe_sim_ws/src/dupe_sim_platform/) | Mission interface, reporting and replay |

[Detailed system architecture and subsystem diagrams](docs/ARCHITECTURE.md)

---

## 4. Motion Planning Framework

The framework investigates five configurations
within a shared MPPI planning architecture.

| Planner | Configuration |
|---|---|
| B1 | Nominal MPPI baseline |
| B2 | Covariance-based uncertainty-aware MPPI |
| B3 | Conformal uncertainty-aware MPPI |
| B3L | Less conservative conformal MPPI |
| B4 | Adaptive uncertainty-aware MPPI |

B4 introduces progress-dependent uncertainty-margin
relaxation and agent-relevance gating to investigate
whether mission progress lost through excessive
conservatism can be partially recovered.

The final b5 benchmark compares B1, B3L and B4.

The adaptive mechanism is heuristic and does not
establish formal collision-avoidance guarantees.

---

## 5. Experimental Evaluation

The principal experimental evaluation comprises
280 simulation runs across two studies.

| Study | Experimental design | Runs |
|---|---|---:|
| b1: Localisation and environmental disturbances | Weather × localisation × agent presence × 5 seeds | 40 |
| b5: Final planner comparison | 3 planners × 2 encounter scenarios × 40 seeds | 240 |
| Total | | 280 |

Intermediate benchmarks support system development,
diagnostic investigation and planner refinement.

The evaluation includes mission performance,
localisation drift, elevation-map uncertainty,
prediction calibration, contact events, minimum
clearance and surrounding-agent disruption.

[Experimental design and statistical methodology](docs/EXPERIMENTS.md)

---

## 6. Key Experimental Findings

### 6.1. Environmental Disturbances and Localisation

Rain substantially degrades navigation performance,
including under oracle localisation.

The combination of rain and onboard localisation
also produces considerable deterioration in
elevation-map uncertainty coverage.

| Condition | Map two-sigma coverage |
|---|---:|
| Dry, oracle | 99% |
| Dry, onboard | 93% |
| Rain, oracle | 96% |
| Rain, onboard | 38% |

![Localisation and weather results](results/figures/fig1_localisation_weather.png)

These findings demonstrate the importance of
considering environmental disturbances and
localisation-dependent uncertainty propagation
jointly.

### 6.2. Prediction Uncertainty Calibration

| Prediction approach | Empirical coverage | Mean radius |
|---|---:|---:|
| Covariance | 83% | 0.95 m |
| Covariance + process noise | 95% | 3.03 m |
| Adaptive conformal | 97% | 1.95 m |

Adaptive conformal calibration achieves:

- 97% overall empirical prediction coverage.
- Approximately 35.6% smaller mean prediction
  radius than covariance with process noise.
- Approximately 55.5% smaller mean prediction
  radius at a 2.5-second prediction horizon.

![Prediction calibration results](results/figures/fig2_prediction_coverage.png)

These results describe empirical calibration
performance under the evaluated simulation
conditions, not a formal coverage guarantee.

### 6.3. Adaptive Planning and Mission Progress

| Scenario | B1 | B3L | B4 |
|---|---:|---:|---:|
| Non-reactive: full mission success | 68% | 15% | 42% |
| Reactive: full mission success | 80% | 12% | 28% |

![Mission completion results](results/figures/fig5_goals_by_planner.png)

B4 partially recovers mission progress relative
to B3L.

In the non-reactive encounter scenario, the
paired improvement is 0.45 goals, with a
Holm-adjusted p-value of 0.013.

The corresponding improvement in the reactive
scenario is statistically inconclusive.

Nominal MPPI retains the highest mission
completion performance.

### 6.4. Safety–Progress Trade-off

| Non-reactive encounters | B1 | B3L | B4 |
|---|---:|---:|---:|
| Total observed contacts | 53 | 30 | 34 |
| Heuristically attributed at-fault contacts | 12 | 10 | 5 |

The uncertainty-aware planners exhibit fewer
observed contacts than nominal MPPI.

However, the contact-count reductions are not
statistically established after multiple
comparison correction.

The experiments therefore identify a trade-off
between uncertainty-dependent caution and
mission progress rather than demonstrating
universal superiority of the adaptive planner.

### 6.5. Additional Findings

- Elevation-map calibration produces a modest
  improvement but does not resolve the underlying
  uncertainty mismatch.
- Reactive-agent behaviour substantially changes
  the observed interaction conditions.
- No contacts are observed across the 120
  reactive-scenario runs.
- Agent-disruption metrics reveal mixed
  interaction outcomes across planner variants.

Zero observed contacts do not establish
zero underlying collision risk.

### Experimental Evidence

- [Results and scientific discussion](docs/DISCUSSION.md)
- [Final experimental results](results/README.md)
- [Detailed statistical report](results/report.md)
- [Final run-level dataset](results/results.csv)
- [All experimental figures](results/figures/)

---

## 7. Simulation Demonstrations

The repository contains recordings captured
from actual Gazebo and RViz simulation executions.

| Demonstration | Recording |
|---|---|
| Terrain navigation | [View GIF](assets/gifs/terrain_navigation.gif) |
| Dense-agent navigation | [View GIF](assets/gifs/dense_agent_navigation.gif) |
| Dynamic-agent encounters | [View GIF](assets/gifs/dynamic_agent_encounter.gif) |
| Elevation mapping and planning | [View GIF](assets/gifs/mapping_and_planning.gif) |
| RViz local planning | [View GIF](assets/gifs/rviz_local_planning.gif) |
| Integrated simulation and perception | [View GIF](assets/gifs/gazebo_rviz_integration.gif) |

[Complete demonstration gallery](docs/DEMONSTRATIONS.md)

---

## 8. Technology Stack

| Technology | Application |
|---|---|
| ROS 2 Jazzy | Modular robotics software and communication |
| Gazebo Harmonic | Physics-based simulation |
| RViz | Perception and navigation visualization |
| Python | Perception, planning, evaluation and automation |
| C++ | Custom terrain dynamics plugin |
| YAML | Mission and benchmark configuration |
| Docker | Containerized execution |
| NumPy | Numerical computation and vectorized planning |

---

## 9. Installation and Execution

DUPE-Sim provides native and containerized
execution support.

The installation documentation describes
the required dependencies and workspace
configuration.

- [Installation instructions](docs/install.md)
- [Docker deployment](docs/docker.md)
- [Mission configuration](docs/missions.md)
- [Platform interface](docs/platform.md)
- [Visualization overlays](docs/overlays.md)

The retained simulation configurations,
benchmark scripts and evaluation infrastructure
are intended to facilitate experimental replication.

Independent reproduction of the complete
experimental campaign has not been established.

---

## 10. Repository Structure

```text
DUPE-Sim/
├── assets/
│   ├── gifs/
│   └── screenshots/
├── config/
├── docker/
├── docs/
│   ├── RESEARCH.md
│   ├── METHODOLOGY.md
│   ├── EXPERIMENTS.md
│   ├── DISCUSSION.md
│   ├── ARCHITECTURE.md
│   ├── DEMONSTRATIONS.md
│   └── development/
├── dupe_sim_ws/
│   └── src/
│       ├── dupe_sim_description/
│       ├── dupe_sim_gazebo/
│       ├── dupe_sim_terrain/
│       ├── dupe_sim_perception/
│       ├── dupe_sim_planning/
│       ├── dupe_sim_evaluation/
│       └── dupe_sim_platform/
├── experiments/
├── results/
│   ├── figures/
│   ├── results.csv
│   ├── report.md
│   └── README.md
├── CITATION.cff
├── LICENSE
└── README.md
```

The structure above highlights the principal
research and implementation components.

---

## 11. Documentation

### Research Documentation

| Document | Description |
|---|---|
| [Research overview](docs/RESEARCH.md) | Research questions, objectives and contributions |
| [Technical methodology](docs/METHODOLOGY.md) | Mathematical and engineering foundations |
| [Experimental methodology](docs/EXPERIMENTS.md) | Experimental design and statistical analysis |
| [Results and discussion](docs/DISCUSSION.md) | Scientific interpretation and limitations |
| [System architecture](docs/ARCHITECTURE.md) | Package architecture and data-flow diagrams |
| [Demonstrations](docs/DEMONSTRATIONS.md) | Simulation recordings and visualizations |

### Implementation Documentation

| Document | Description |
|---|---|
| [Installation](docs/install.md) | Environment and dependency setup |
| [Docker](docs/docker.md) | Containerized deployment |
| [Missions](docs/missions.md) | Mission configuration |
| [Platform](docs/platform.md) | Mission execution and reporting |
| [Calibration](docs/calibration.md) | Terrain slip calibration |
| [Metrics](docs/metrics.md) | Experimental metric definitions |
| [Overlays](docs/overlays.md) | Visualization conventions |

### Experimental Records

| Resource | Description |
|---|---|
| [Results directory](results/) | Retained experimental evidence |
| [Statistical report](results/report.md) | Detailed statistical comparisons |
| [Run-level dataset](results/results.csv) | Final 240-run benchmark |
| [Development archive](docs/development/README.md) | Research and implementation progression |

---

## 12. Limitations

DUPE-Sim is a simulation-based research
platform rather than a production-ready
or certified autonomous navigation system.

Its principal limitations include:

- Approximate terrain and sensor models.
- Simplified predictive robot dynamics.
- Constant-velocity dynamic-agent prediction.
- Incomplete elevation-map uncertainty calibration.
- Heuristic adaptive uncertainty management.
- Finite collision penalties rather than hard
  safety constraints.
- Limited statistical power for rare contact events.
- No external navigation-stack comparison.
- No physical robot validation.
- Unavailability of the original b1 run-level CSV.

The final experimental results should be
interpreted within the evaluated simulation
conditions.

---

## 13. Future Research Directions

- Slip-aware predictive motion models.
- Joint localisation and mapping uncertainty
  propagation.
- Interaction-aware dynamic-agent prediction.
- Risk-sensitive adaptive planning.
- Improved elevation-map calibration.
- Exposure-normalized agent-interaction metrics.
- Evaluation against external navigation frameworks.
- Physical robot and simulation-to-real validation.

---

## 14. Citation and License

Citation metadata is available in
[CITATION.cff](CITATION.cff).

See [LICENSE](LICENSE) for licensing information.

---

DUPE-Sim integrates environmental simulation,
probabilistic perception, uncertainty-aware
planning and controlled experimental evaluation
to investigate the challenges of reliable
autonomous ground navigation in dynamic
outdoor environments.
