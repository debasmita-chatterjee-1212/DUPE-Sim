# System Architecture

DUPE-Sim follows a modular, closed-loop architecture
integrating environmental simulation, robot localisation,
probabilistic perception, uncertainty-aware motion
planning and experimental evaluation.

The platform is implemented using ROS 2 Jazzy and
Gazebo Harmonic.

The diagrams below represent functional subsystem
relationships and conceptual data flow. They are not
exhaustive ROS 2 topic or node graphs.

---

## 1. Package Architecture

The implementation is organized into seven ROS 2
packages with distinct functional responsibilities.

```mermaid
flowchart TB

    subgraph SIM["Simulation Layer"]
        DESC["dupe_sim_description<br/>Robot model and sensors"]
        GAZ["dupe_sim_gazebo<br/>Worlds, weather and agents"]
        TERR["dupe_sim_terrain<br/>Terrain mobility dynamics"]
    end

    subgraph NAV["Autonomous Navigation Layer"]
        PERC["dupe_sim_perception<br/>Mapping, tracking and calibration"]
        PLAN["dupe_sim_planning<br/>MPPI and adaptive planning"]
    end

    subgraph EXP["Experimental and Application Layer"]
        EVAL["dupe_sim_evaluation<br/>Metrics and benchmarking"]
        PLAT["dupe_sim_platform<br/>Missions, reports and replay"]
    end

    DESC --> GAZ
    TERR --> GAZ
    GAZ -->|Sensor observations| PERC
    PERC -->|Maps and predictions| PLAN
    PLAN -->|Motion commands| GAZ

    PLAT -->|Mission configuration| GAZ
    PLAT -->|Navigation objectives| PLAN

    GAZ -.->|Reference states| EVAL
    PERC -.->|Perception diagnostics| EVAL
    PLAN -.->|Planning diagnostics| EVAL
    EVAL -->|Experimental results| PLAT

    classDef simulation fill:#E8EFF7,stroke:#52769B,color:#18334F
    classDef navigation fill:#E1F2EB,stroke:#398573,color:#16483C
    classDef evaluation fill:#EEE8F6,stroke:#8766A8,color:#493461

    class DESC,GAZ,TERR simulation
    class PERC,PLAN navigation
    class EVAL,PLAT evaluation
```

### Package Responsibilities

| Package | Primary responsibility |
|---|---|
| [dupe_sim_description](../dupe_sim_ws/src/dupe_sim_description/) | Robot description and sensor configuration |
| [dupe_sim_gazebo](../dupe_sim_ws/src/dupe_sim_gazebo/) | Environment generation, weather and dynamic agents |
| [dupe_sim_terrain](../dupe_sim_ws/src/dupe_sim_terrain/) | Wheel slip, wetness and terrain-dependent mobility |
| [dupe_sim_perception](../dupe_sim_ws/src/dupe_sim_perception/) | Elevation mapping, agent tracking and uncertainty calibration |
| [dupe_sim_planning](../dupe_sim_ws/src/dupe_sim_planning/) | Terrain-aware MPPI and adaptive uncertainty management |
| [dupe_sim_evaluation](../dupe_sim_ws/src/dupe_sim_evaluation/) | Metric collection, benchmark execution and statistical analysis |
| [dupe_sim_platform](../dupe_sim_ws/src/dupe_sim_platform/) | Mission interface, reporting and replay |

Solid arrows represent functional information or
control flow. Dashed arrows represent experimental
observations and diagnostic information.

---

## 2. Perception and Uncertainty Pipeline

The perception pipeline constructs representations
of terrain geometry and surrounding dynamic agents
from simulated sensor observations.

```mermaid
flowchart TD

    ENV["Outdoor environment<br/>Terrain, weather and agents"]

    ENV --> WHEEL["Wheel odometry"]
    ENV --> IMU["Inertial measurements"]
    ENV --> LIDAR["LiDAR observations"]

    WHEEL --> LOC["Onboard localisation"]
    IMU --> LOC
    LIDAR --> LOC

    ENV -.-> ORACLE["Oracle localisation<br/>Experimental control"]

    LOC --> POSE["Selected robot pose"]
    ORACLE -.-> POSE

    POSE --> MAP["2.5D elevation mapping"]
    LIDAR --> MAP

    LIDAR --> TRACK["Dynamic-agent tracking"]
    POSE --> TRACK

    TRACK -->|Dynamic-agent masking| MAP

    MAP --> MCAL["Map uncertainty calibration"]

    TRACK --> PRED["Constant-velocity prediction"]
    PRED --> COV["Covariance-based regions"]
    PRED --> CONF["Adaptive conformal regions"]

    MCAL --> TERRAIN["Terrain representation<br/>Elevation and uncertainty"]
    COV --> AGENTS["Predicted agent states<br/>and uncertainty regions"]
    CONF --> AGENTS

    TERRAIN --> PLAN["Motion planning"]
    AGENTS --> PLAN
    POSE --> PLAN

    classDef input fill:#E8EFF7,stroke:#52769B,color:#18334F
    classDef perception fill:#E1F2EB,stroke:#398573,color:#16483C
    classDef uncertainty fill:#FFF1D9,stroke:#BA9148,color:#624719
    classDef output fill:#EEE8F6,stroke:#8766A8,color:#493461

    class ENV,WHEEL,IMU,LIDAR,ORACLE input
    class LOC,POSE,MAP,TRACK,PRED perception
    class MCAL,COV,CONF uncertainty
    class TERRAIN,AGENTS,PLAN output
```

### Localisation

The platform supports onboard localisation and
oracle localisation as alternative experimental
conditions.

Oracle localisation provides a reference condition
for isolating the influence of pose-estimation errors.

### Terrain Representation

The elevation-mapping subsystem maintains a 2.5D
representation of terrain elevation and uncertainty.

Dynamic-agent masking reduces contamination of the
terrain representation by moving objects.

### Dynamic-Agent Representation

The tracking subsystem estimates agent positions
and velocities.

Constant-velocity prediction provides future
position estimates over multiple prediction horizons.

Covariance-based and conformally calibrated
prediction regions characterize spatial uncertainty.

### Uncertainty Calibration

Adaptive calibration mechanisms are evaluated for
both agent prediction and elevation mapping.

The resulting uncertainty representations are
investigated in relation to navigation performance.

See [Technical methodology](METHODOLOGY.md)
for the underlying mathematical formulations.

---

## 3. Adaptive MPPI Planning Architecture

The motion-planning subsystem evaluates sampled
control sequences using terrain information,
navigation objectives and dynamic-agent predictions.

```mermaid
flowchart TD

    subgraph INPUT["Planning Inputs"]
        POSE["Estimated robot state"]
        GOAL["Current navigation goal"]
        MAP["Terrain representation"]
        AGENT["Agent predictions and uncertainty"]
        PREV["Previous control solution"]
    end

    subgraph ADAPT["Adaptive Uncertainty Management - B4"]
        PROG["Navigation progress assessment"]
        GATE["Agent-relevance gating"]
        MARGIN["Effective uncertainty margins"]
    end

    subgraph MPPI["MPPI Planning"]
        SAMPLE["Sample control sequences"]
        ROLL["Predict candidate trajectories"]
        COST["Evaluate navigation costs"]
        WEIGHT["Cost-weighted control update"]
        CMD["Select first control action"]
    end

    POSE --> PROG
    GOAL --> PROG
    AGENT --> GATE
    POSE --> GATE

    PROG --> MARGIN
    GATE --> MARGIN
    AGENT --> MARGIN

    PREV --> SAMPLE
    SAMPLE --> ROLL
    POSE --> ROLL
    ROLL --> COST

    GOAL --> COST
    MAP --> COST
    AGENT --> COST
    MARGIN --> COST

    COST --> WEIGHT
    WEIGHT --> CMD

    CMD --> ROBOT["Robot motion in Gazebo"]
    ROBOT --> OBS["Updated environmental observations"]
    OBS --> NEXT["Next planning iteration"]

    WEIGHT -.->|Warm start| PREV
    NEXT -.-> POSE

    classDef input fill:#E8EFF7,stroke:#52769B,color:#18334F
    classDef adaptive fill:#FFF1D9,stroke:#BA9148,color:#624719
    classDef planning fill:#E1F2EB,stroke:#398573,color:#16483C
    classDef output fill:#EEE8F6,stroke:#8766A8,color:#493461

    class POSE,GOAL,MAP,AGENT,PREV input
    class PROG,GATE,MARGIN adaptive
    class SAMPLE,ROLL,COST,WEIGHT,CMD planning
    class ROBOT,OBS,NEXT output
```

### Planning Process

1. Obtain the current robot state, navigation goal
   and environmental representations.

2. Generate candidate control sequences using the
   previous planning solution where applicable.

3. Propagate the candidate trajectories using
   the nominal predictive motion model.

4. Evaluate trajectories using navigation,
   terrain, control and collision-related costs.

5. Compute a cost-weighted control update.

6. Execute the first control action.

7. Repeat using updated environmental observations.

### Adaptive Planning

The B4 configuration introduces progress-dependent
margin relaxation and agent-relevance gating.

These mechanisms modify the influence of prediction
uncertainty on the planning objective.

The adaptive branch is specific to B4 and does not
represent a component enabled in every planner variant.

The planner uses finite collision penalties rather
than formally enforced collision-avoidance constraints.

Consequently, the architecture does not establish
guaranteed collision-free navigation.

### Planner Configurations

| Variant | Uncertainty-management strategy |
|---|---|
| B1 | Nominal MPPI |
| B2 | Covariance-based uncertainty |
| B3 | Conformal uncertainty |
| B3L | Less conservative conformal uncertainty |
| B4 | Adaptive uncertainty management |

The final benchmark compares B1, B3L and B4.

---

## 4. Experimental and Mission Workflow

The experimental infrastructure connects mission
configuration, simulation execution, metric
collection and statistical evaluation.

```mermaid
flowchart TD

    subgraph CONFIG["Configuration"]
        YAML["YAML mission definition"]
        BENCH["Benchmark configuration"]
        SEED["Random seeds and scenario factors"]
        VALID["Configuration validation"]
    end

    subgraph EXEC["Simulation Execution"]
        WORLD["Scenario and world generation"]
        STACK["ROS 2 navigation stack"]
        RUN["Closed-loop mission execution"]
    end

    subgraph LOG["Experimental Observations"]
        GT["Ground-truth reference states"]
        PER["Perception diagnostics"]
        NAV["Navigation and contact metrics"]
        INT["Agent-interaction metrics"]
    end

    subgraph ANALYSIS["Evaluation and Reporting"]
        AGG["Run-level metric aggregation"]
        CSV["Benchmark results CSV"]
        STAT["Statistical analysis"]
        FIG["Comparative figures"]
        REPORT["Statistical report"]
        REPLAY["Browser reports and replay"]
    end

    YAML --> VALID
    BENCH --> VALID
    SEED --> WORLD
    VALID --> WORLD
    VALID --> STACK

    WORLD --> RUN
    STACK --> RUN

    RUN --> GT
    RUN --> PER
    RUN --> NAV
    RUN --> INT

    GT --> AGG
    PER --> AGG
    NAV --> AGG
    INT --> AGG

    AGG --> CSV
    CSV --> STAT
    STAT --> FIG
    STAT --> REPORT
    FIG --> REPORT

    RUN --> REPLAY
    AGG --> REPLAY

    classDef config fill:#E8EFF7,stroke:#52769B,color:#18334F
    classDef execution fill:#E1F2EB,stroke:#398573,color:#16483C
    classDef logging fill:#FFF1D9,stroke:#BA9148,color:#624719
    classDef analysis fill:#EEE8F6,stroke:#8766A8,color:#493461

    class YAML,BENCH,SEED,VALID config
    class WORLD,STACK,RUN execution
    class GT,PER,NAV,INT logging
    class AGG,CSV,STAT,FIG,REPORT,REPLAY analysis
```

The benchmark infrastructure supports systematic
comparison of navigation configurations under
controlled simulation conditions.

Ground-truth information is used for experimental
evaluation and explicitly configured oracle studies.

The final reported experimental campaign comprises:

- 40 runs in the b1 localisation study.
- 240 runs in the b5 planner study.

See [Experimental methodology](EXPERIMENTS.md)
for the experimental design and statistical methods.

---

## 5. Functional Data Interfaces

The following table summarizes the principal
information exchanged between subsystems.

These are conceptual data interfaces rather than
literal ROS 2 topic names or message definitions.

| Producer | Information | Consumer |
|---|---|---|
| Simulation environment | Wheel, IMU and LiDAR observations | Localisation and perception |
| Localisation | Estimated robot pose | Mapping, tracking and planning |
| Elevation mapping | Terrain elevation and uncertainty | Motion planning |
| Agent tracking | Estimated positions and velocities | Motion prediction |
| Prediction and calibration | Future agent states and uncertainty regions | Motion planning |
| Mission interface | Navigation goals and scenario configuration | Simulation and planning |
| Motion planning | Robot motion commands | Simulated robot |
| Simulation and navigation | Reference states and diagnostics | Experimental evaluation |
| Evaluation infrastructure | Run-level results and metrics | Statistical analysis and reporting |

The exact runtime interfaces are defined by the
source code and launch configurations within the
[ROS 2 workspace](../dupe_sim_ws/).

---

## 6. Architectural Design Principles

### Modularity

Environmental simulation, perception, planning and
evaluation are separated into functional packages.

### Closed-Loop Operation

Navigation decisions are repeatedly updated using
new environmental observations and robot states.

### Experimental Control

Oracle localisation, controlled environmental
conditions and seeded scenarios support comparative
investigation of subsystem behaviour.

### Multi-Level Evaluation

The framework evaluates localisation, mapping,
prediction, mission progress, contact behaviour
and interactions with surrounding agents.

### Configurable Execution

Mission definitions and benchmark configurations
allow different experimental conditions to be
investigated within a shared simulation framework.

### Reproducibility Support

Containerized execution, retained configurations
and automated evaluation scripts are intended to
facilitate experimental replication.

Independent reproduction of the complete experimental
campaign has not been established.

---

## Related Documentation

- [Research objectives and contributions](RESEARCH.md)
- [Technical methodology](METHODOLOGY.md)
- [Experimental methodology](EXPERIMENTS.md)
- [Results and discussion](DISCUSSION.md)
- [Final experimental results](../results/README.md)
- [ROS 2 source workspace](../dupe_sim_ws/src/)
