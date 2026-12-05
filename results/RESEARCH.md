# Research Overview

## 1. Research Motivation

Autonomous ground robots operating in outdoor environments
must navigate under uncertainty arising from terrain
properties, environmental disturbances, imperfect sensing,
localisation errors and the behaviour of surrounding agents.

Unlike structured indoor environments, outdoor environments
exhibit spatially heterogeneous and temporally varying
conditions that influence both robot mobility and perception.

Adverse weather can degrade sensor observations, alter
wheel–terrain interactions and increase localisation errors.
These errors can subsequently affect environmental mapping,
uncertainty estimation and motion planning.

Furthermore, although uncertainty-aware planning can
encourage cautious behaviour, excessively conservative
decisions may prevent a robot from completing its mission.

DUPE-Sim investigates these interconnected challenges
through an integrated simulation and experimental
benchmarking framework for autonomous ground robots.

---

## 2. Research Aim

The principal aim of this research is to investigate the
relationships between environmental uncertainty, robot
perception, localisation, uncertainty calibration and
autonomous navigation performance in dynamic outdoor
environments.

A secondary aim is to develop a configurable simulation
and benchmarking platform that supports systematic
investigation of these relationships under controlled
experimental conditions.

---

## 3. Research Questions

### RQ1 — Environmental Disturbances and Localisation

How do changing environmental conditions affect robot
localisation, elevation-map reliability and mission
completion?

### RQ2 — Prediction Uncertainty

Can adaptive conformal calibration provide empirically
reliable prediction regions for dynamic agents while
avoiding unnecessarily large uncertainty margins?

### RQ3 — Mapping Uncertainty

To what extent can online uncertainty calibration improve
the reliability of elevation-map uncertainty estimates
under imperfect localisation?

### RQ4 — Safety–Progress Trade-off

How do uncertainty-dependent collision margins affect
mission completion, contact events and navigation
efficiency in encounter-dense environments?

### RQ5 — Adaptive Motion Planning

Can progress-dependent margin relaxation and agent-relevance
gating partially recover mission progress lost through
conservative uncertainty-aware planning?

### RQ6 — Robot–Environment Interaction

How do different planning strategies affect surrounding
agents, and how do reactive and non-reactive agent
behaviours influence navigation outcomes?

---

## 4. Research Objectives

The research is organized around six principal objectives.

1. Develop a configurable outdoor simulation environment
   incorporating terrain-dependent mobility, weather-induced
   disturbances and dynamic agents.

2. Investigate the effects of environmental disturbances
   and localisation errors on elevation mapping and
   autonomous navigation.

3. Implement and evaluate adaptive uncertainty calibration
   for dynamic-agent predictions and elevation-map estimates.

4. Integrate terrain information and agent-prediction
   uncertainty into a sampling-based motion planning
   framework.

5. Investigate excessive planner conservatism and develop
   adaptive mechanisms intended to recover mission progress.

6. Establish a systematic benchmarking infrastructure
   supporting controlled experiments, statistical comparisons,
   failure analysis and performance reporting.

---

## 5. Research Framework

The research follows an integrated perception–planning–
evaluation framework.

```mermaid
flowchart TD
    A[Dynamic Outdoor Environment]
    B[Terrain and Weather Disturbances]
    C[Robot Sensors and Localisation]
    D[Elevation Mapping]
    E[Dynamic Agent Tracking]
    F[Uncertainty Estimation and Calibration]
    G[Uncertainty-Aware MPPI]
    H[Adaptive Margin Relaxation]
    I[Robot Motion and Agent Interaction]
    J[Experimental Evaluation]

    A --> B
    B --> C
    C --> D
    C --> E
    D --> F
    E --> F
    D --> G
    F --> G
    G --> H
    H --> I
    I --> A
    I --> J
    C --> J
    F --> J
```

The framework connects environmental modelling, perception,
uncertainty estimation and planning within a closed-loop
simulation.

Experimental evaluation is performed across multiple
subsystems rather than exclusively at the level of final
mission completion.

---

## 6. Principal Contributions

### 6.1. Dynamic Environmental Simulation

A configurable ROS 2 and Gazebo simulation framework
incorporating:

- Procedurally generated terrain.
- Spatially varying terrain properties.
- Weather-dependent surface conditions.
- Wheel slip and rolling resistance.
- Weather-dependent LiDAR degradation.
- Reactive and non-reactive dynamic agents.

The framework enables investigation of environmental
disturbances affecting both robot mobility and perception.

Dynamic terrain in this work refers primarily to changing
surface conditions, mobility properties and surrounding
agents rather than physical deformation of terrain geometry.

### 6.2. Localisation–Mapping Uncertainty Investigation

A controlled factorial investigation of the relationships
between weather, localisation and elevation-map uncertainty.

Oracle localisation is used as an experimental control
to distinguish the influence of localisation errors from
other environmental effects.

The investigation demonstrates that adverse weather can
substantially degrade mission performance even when
ground-truth localisation is available.

It also identifies a strong interaction between weather
and onboard localisation in the deterioration of
elevation-map uncertainty coverage.

### 6.3. Adaptive Prediction Uncertainty Calibration

An adaptive conformal calibration approach is integrated
with dynamic-agent tracking and motion prediction.

The method is evaluated against:

- Kalman covariance-based prediction regions.
- Covariance regions incorporating process noise.
- Conformally calibrated prediction regions.

The final evaluation reports approximately 97% empirical
prediction coverage with a mean prediction radius of
1.95 m, compared with 95% coverage and a mean radius of
3.03 m for covariance with process noise.

These findings demonstrate a favourable empirical
coverage–radius trade-off within the evaluated scenarios.

### 6.4. Adaptive Uncertainty-Aware Motion Planning

An uncertainty-aware Model Predictive Path Integral
(MPPI) planning framework is developed to incorporate
terrain information and dynamic-agent prediction regions.

An adaptive planner variant introduces:

- Progress-dependent uncertainty-margin relaxation.
- Agent-relevance gating.
- Adaptive responses to excessive planning conservatism.

The final experiments demonstrate partial recovery of
mission progress relative to conservative conformal
planning in non-reactive encounter scenarios.

The adaptive planner does not establish unconditional
superiority over nominal MPPI or formally guaranteed
collision-free navigation.

### 6.5. Agent-Interaction Evaluation

The benchmarking framework evaluates the influence of
robot navigation on surrounding agents through metrics
including:

- Agent slowing.
- Forced avoidance distance.
- Integrated path deviation.
- Maximum path deviation.
- Personal-space intrusion.

The evaluation distinguishes intended agent motion from
actual motion to reduce confounding from terrain-dependent
and waypoint-dependent behaviour.

This extends the assessment beyond robot-centric mission
performance to include environmental interaction.

### 6.6. Research Benchmarking Infrastructure

A configurable experimental infrastructure supporting:

- YAML-based mission specification.
- Seeded simulation scenarios.
- Controlled factorial experiments.
- Paired planner comparisons.
- Automated metric collection.
- Statistical performance analysis.
- Browser-based reports.
- Simulation replay and failure inspection.
- Containerized execution.

The infrastructure is intended to support systematic
evaluation and future investigation of autonomous
navigation under uncertainty.

---

## 7. Experimental Evidence

The retained final research evidence comprises two
principal experimental studies.

| Study | Experimental design | Runs |
|---|---|---:|
| B1 localisation study | Weather × localisation × agent conditions | 40 |
| B5 planner study | Scenario × planner × paired random seed | 240 |
| Total | Principal reported studies | 280 |

The B5 planner study compares three planner variants
across reactive and non-reactive encounter scenarios,
using 40 seeds per planner–scenario combination.

The statistical analysis includes bootstrap confidence
intervals, paired permutation tests and Holm correction
for multiple planner comparisons.

For detailed numerical results, see:

- [Experimental results overview](../results/README.md)
- [Statistical analysis](../results/report.md)
- [B5 run-level dataset](../results/results.csv)

---

## 8. Principal Research Findings

### Environmental effects

Adverse weather substantially reduces mission completion
even with oracle localisation, indicating that
localisation errors alone do not explain the observed
navigation degradation.

### Localisation and map reliability

Under rain conditions, onboard localisation is associated
with a reduction in elevation-map two-sigma coverage to
approximately 38%, compared with 96% under oracle
localisation.

### Prediction calibration

Conformal prediction achieves approximately 97% empirical
coverage with a 35.6% smaller mean prediction radius
than covariance incorporating process noise.

### Planning conservatism

Conservative uncertainty-aware planning substantially
reduces mission completion relative to nominal MPPI
in the evaluated encounter scenarios.

### Adaptive planning

In non-reactive encounter scenarios, adaptive planning
recovers an average of 0.45 additional goals relative
to conservative conformal planning.

The paired improvement is statistically supported
(Holm-corrected p = 0.013).

Observed reductions in contact events do not establish
statistically significant improvements in safety.

### Agent responsiveness

Reactive agents substantially change the observed
navigation trade-offs. Nominal MPPI achieves the
highest mission completion in the reactive scenario,
with no recorded contacts across the evaluated planners.

### Map calibration limitations

Online elevation-map calibration provides a modest
improvement in empirical uncertainty coverage but
does not achieve the nominal coverage target in the
final planner benchmark.

---

## 9. Research Scope and Limitations

The research is conducted within a simulation-based
experimental framework.

Its principal limitations include:

- Absence of physical robot validation.
- Approximate terrain and weather disturbance models.
- Limited calibration against real-world sensor data.
- Simplified motion and agent-prediction models.
- Correlated prediction observations.
- Residual elevation-map uncertainty miscalibration.
- Heuristic adaptive margin relaxation.
- Absence of formal collision-avoidance guarantees.
- Limited statistical evidence for contact reductions.
- Dependence on the evaluated scenario distributions.
- Absence of an external navigation-stack baseline
  in the reported final planner comparisons.

The original B1 run-level CSV is no longer available.
Its findings are retained through the original
statistical summaries and figures.

The B5 run-level dataset is retained in the repository.

These limitations define the scope of the conclusions
and identify opportunities for future investigation.

---

## 10. Future Research Directions

Potential extensions of the framework include:

- Joint propagation of localisation and mapping uncertainty.
- Slip-aware predictive motion models.
- Interaction-aware prediction of surrounding agents.
- Behaviour-dependent uncertainty margins.
- Formal risk constraints within sampling-based planning.
- Comparison with external navigation frameworks.
- Physical robot validation and simulation-to-real transfer.
- Exposure-normalized agent-disruption metrics.

These directions are proposed extensions rather than
capabilities established by the current implementation.

---

## 11. Research Significance

DUPE-Sim provides an integrated framework for studying
the interaction between environmental uncertainty,
robot perception, uncertainty calibration and
autonomous navigation.

The research demonstrates that improved prediction
calibration does not necessarily translate into improved
mission-level performance.

Instead, uncertainty-aware navigation requires careful
consideration of the relationships between prediction
reliability, planning conservatism, environmental
conditions and surrounding-agent behaviour.

The framework and experimental findings provide a
foundation for further research into robust, adaptive
and uncertainty-aware autonomous systems.

---

## Related Documentation

- [Main project README](../README.md)
- [Experimental results](../results/README.md)
- [Statistical report](../results/report.md)
- [Research and development log](development/README.md)
