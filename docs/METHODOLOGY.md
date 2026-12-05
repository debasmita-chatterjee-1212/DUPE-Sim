# Technical Methodology

## 1. System Overview

DUPE-Sim is a simulation-based research platform for
investigating uncertainty-aware autonomous ground
navigation in dynamic outdoor environments.

The platform is implemented using ROS 2 Jazzy and
Gazebo Harmonic, with modular components for environmental
simulation, localisation, perception, motion planning,
mission execution and experimental evaluation.

The methodology follows a closed-loop architecture in
which environmental observations inform navigation
decisions, and the resulting robot motion generates
subsequent observations.

Ground-truth information is retained for experimental
evaluation and controlled oracle-localisation studies.

---

## 2. Software and Simulation Architecture

The implementation is organized into seven ROS 2 packages.

| Package | Responsibility |
|---|---|
| `dupe_sim_description` | Robot description and physical configuration |
| `dupe_sim_gazebo` | Simulation worlds, scenarios and environmental disturbances |
| `dupe_sim_terrain` | Terrain-dependent mobility dynamics |
| `dupe_sim_perception` | Elevation mapping, agent tracking and uncertainty calibration |
| `dupe_sim_planning` | Terrain-aware and uncertainty-aware motion planning |
| `dupe_sim_evaluation` | Metric collection, benchmarking and statistical analysis |
| `dupe_sim_platform` | Mission configuration, execution, reporting and replay |

The modular architecture separates environmental modelling
from navigation and experimental evaluation, allowing
individual components to be investigated under controlled
conditions.

[ROS 2 source workspace](../dupe_sim_ws/src/)

---

## 3. Environmental Modelling

### 3.1. Terrain Geometry

The outdoor environment is represented using procedurally
generated elevation fields.

Terrain elevation can be expressed as a spatial function:

$$
z = h(x,y)
$$

where $x$ and $y$ denote horizontal position and $h$
represents terrain elevation.

The resulting geometry provides variations in local
slope and surface elevation that influence robot mobility.

Terrain generation and world construction are implemented
within the simulation package.

### 3.2. Terrain Surface Properties

Terrain geometry and surface mobility properties are
treated as distinct environmental characteristics.

The terrain model incorporates three principal surface
classes:

- Gravel
- Grass
- Mud

Each class is associated with different mobility
properties under dry and wet conditions.

Spatially and temporally varying wetness modifies
the effective wheel–terrain interaction.

Dynamic terrain in this framework therefore refers
primarily to changing surface properties and mobility
conditions rather than deformation of the elevation field.

### 3.3. Wheel–Terrain Interaction

Terrain-dependent wheel slip is implemented through
Gazebo's WheelSlip system and the custom terrain
dynamics plugin.

Both longitudinal and lateral slip are considered.

Preliminary simulation calibration established the
following approximate relationship:

$$
s \approx 1.46c\sin(\theta)
$$

where:

- $s$ is the measured slip ratio.
- $c$ is the configured slip compliance.
- $\theta$ is the terrain slope angle.

The coefficient of 1.46 arises from the relationship
between the slope-dependent gravitational loading
of the drive wheels and the configured wheel normal force.

The initial terrain-class calibration is summarized below.

| Terrain | Dry slip at 10° | Wet slip at 10° | Dry compliance | Wet compliance |
|---|---:|---:|---:|---:|
| Gravel | 2% | 8% | 0.08 | 0.32 |
| Grass | 5% | 25% | 0.20 | 1.00 |
| Mud | 25% | 50% | 1.00 | 2.00 |

These values represent simulation calibration targets,
not experimentally validated real-world soil properties.

The final terrain plugin additionally incorporates
terrain-dependent rolling resistance.

The calibration procedure and original measurements
are available in:

- [Slip calibration methodology](calibration.md)
- [Longitudinal calibration data](calibration_longitudinal.csv)
- [Lateral calibration data](calibration_lateral.csv)

### 3.4. Weather Disturbances

Weather affects two principal aspects of navigation:

1. Robot mobility through changes in terrain wetness
   and wheel–terrain interaction.
2. Environmental perception through degradation of
   LiDAR observations.

The weather model allows investigation of combined
mobility and sensing disturbances.

The LiDAR degradation model is an approximate
simulation model and is not calibrated against
a specific physical sensor operating in rainfall.

### 3.5. Dynamic Agents

The environment incorporates moving pedestrian
and vehicle agents.

Two behavioural conditions are considered:

- Non-reactive agents following prescribed motion.
- Reactive agents adapting their motion in response
  to the robot.

Agent motion is also influenced by environmental
conditions.

The distinction between intended and actual agent
motion supports evaluation of robot-induced disruption
without attributing all naturally occurring motion
variation to the robot.

### Implementation

- [Terrain dynamics plugin](../dupe_sim_ws/src/dupe_sim_terrain/src/TerrainDynamics.cc)
- [Terrain model](../dupe_sim_ws/src/dupe_sim_gazebo/scripts/terrain_model.py)
- [Heightmap generation](../dupe_sim_ws/src/dupe_sim_gazebo/scripts/gen_heightmap.py)
- [World generation](../dupe_sim_ws/src/dupe_sim_gazebo/scripts/make_terrain_world.py)
- [Weather-dependent LiDAR](../dupe_sim_ws/src/dupe_sim_gazebo/scripts/lidar_weather.py)
- [Scenario driver](../dupe_sim_ws/src/dupe_sim_gazebo/scripts/scenario_driver.py)

---

## 4. Robot Modelling

### 4.1. Physical Configuration

The simulated unmanned ground vehicle uses a
differential-drive configuration.

The configuration used during slip calibration
has the following physical parameters.

| Parameter | Value |
|---|---:|
| Robot mass | 12.5 kg |
| Wheel radius | 0.1 m |
| Track width | 0.5 m |
| Configured wheel normal force | 42 N |
| Rear support | Passive caster |

### 4.2. Nominal Kinematic Model

The nominal planar robot state is represented as:

$$
\mathbf{x} =
\begin{bmatrix}
x & y & \psi
\end{bmatrix}^{T}
$$

where $\psi$ denotes the robot heading.

The control input is represented as:

$$
\mathbf{u} =
\begin{bmatrix}
v & \omega
\end{bmatrix}^{T}
$$

where $v$ and $\omega$ denote linear and angular
velocity respectively.

The nominal differential-drive kinematic relationships
are:

$$
\dot{x}=v\cos\psi
$$

$$
\dot{y}=v\sin\psi
$$

$$
\dot{\psi}=\omega
$$

These equations describe the simplified planar
motion model used to explain the planning framework.

Actual simulated motion is additionally influenced
by terrain geometry, slip, rolling resistance and
physical interactions.

Consequently, the motion predicted by the nominal
kinematic model can differ from the motion realized
within the simulator.

### 4.3. Sensor Configuration

The navigation framework incorporates:

- Wheel odometry.
- Inertial measurements.
- LiDAR observations.

Ground-truth robot and agent states are retained
for evaluation and controlled experimental comparisons.

The simulated IMU does not represent a fully
characterized physical sensor noise model.

[Robot description package](../dupe_sim_ws/src/dupe_sim_description/)

---

## 5. Localisation

Two localisation conditions are supported.

### 5.1. Oracle Localisation

Ground-truth robot pose is used as an experimental
control.

This condition allows environmental effects to be
investigated independently of onboard localisation
errors.

Oracle localisation is not intended to represent
a deployable autonomous localisation solution.

### 5.2. Onboard Localisation

The onboard localisation approach combines wheel
odometry and inertial information with LiDAR-based
correction.

Wheel slip can introduce discrepancies between
odometry-derived motion and actual robot motion.

Weather-dependent degradation of LiDAR observations
can further affect the reliability of localisation
correction.

The estimated robot pose is subsequently used
for environmental mapping and navigation.

### 5.3. Error Propagation

Localisation errors influence the transformation
of sensor observations into the environmental
reference frame.

Conceptually, a sensor observation is transformed as:

```math
\mathbf{p}_{w} = \mathbf{T}_{wb}\mathbf{T}_{bs}\mathbf{p}_{s}
```

where:

- $\mathbf{p}_{s}$ is a sensor-frame observation.
- $\mathbf{T}_{bs}$ transforms sensor coordinates
  into the robot body frame.
- $\mathbf{T}_{wb}$ transforms robot coordinates
  into the world or mapping frame.

Errors in the estimated robot transformation can
therefore introduce spatial inconsistencies into
the reconstructed environment.

This relationship motivates the controlled comparison
between oracle and onboard localisation.

---

## 6. Probabilistic Elevation Mapping

### 6.1. Map Representation

The environment is represented using a 2.5D
elevation map.

Each observed grid cell maintains an elevation
estimate and associated uncertainty.

Conceptually, a cell can be represented as:

$$
M_{ij}=(\mu_{ij},\sigma_{ij}^{2})
$$

where:

- $\mu_{ij}$ is the estimated cell elevation.
- $\sigma_{ij}^{2}$ represents elevation uncertainty.

The representation supports terrain-aware navigation
without requiring a complete volumetric reconstruction
of the environment.

### 6.2. Map Construction

The mapping process incorporates:

1. Acquisition of LiDAR observations.
2. Transformation using the estimated robot pose.
3. Association of observations with elevation-map cells.
4. Updating of cell elevation and uncertainty estimates.
5. Masking of observations associated with dynamic agents.

Dynamic-agent masking reduces contamination of
the terrain representation by moving objects.

### 6.3. Terrain Information for Planning

The elevation map provides information relevant
to navigation, including local elevation variation
and terrain gradients.

Terrain-dependent planning costs discourage
trajectories through unfavourable terrain.

Map uncertainty provides additional information
about the reliability of the estimated terrain.

### 6.4. Mapping Evaluation

Elevation-map performance is evaluated through
measures including:

- Elevation estimation error.
- Relative elevation RMSE.
- Map drift.
- Empirical uncertainty coverage.

Relative elevation evaluation helps distinguish
local terrain reconstruction quality from global
reference-frame drift.

[Elevation mapping implementation](../dupe_sim_ws/src/dupe_sim_perception/scripts/elevation_mapper.py)

---

## 7. Dynamic-Agent Tracking and Prediction

### 7.1. Agent State Representation

Dynamic-agent tracking uses a planar motion-state
representation incorporating position and velocity.

A constant-velocity state can be expressed as:

$$
\mathbf{s}=
\begin{bmatrix}
p_x & p_y & v_x & v_y
\end{bmatrix}^{T}
$$

where $p_x$ and $p_y$ represent position and
$v_x$ and $v_y$ represent velocity components.

### 7.2. State Estimation

Kalman-filter-based state estimation provides
agent motion estimates and associated covariance.

The general prediction equations are:

```math
\hat{\mathbf{s}}_{k|k-1} = \mathbf{F}\hat{\mathbf{s}}_{k-1|k-1}
```

```math
\mathbf{P}_{k|k-1} = \mathbf{F}\mathbf{P}_{k-1|k-1}\mathbf{F}^{T} + \mathbf{Q}
```

where:

- $\mathbf{F}$ is the state transition matrix.
- $\mathbf{P}$ is the state covariance.
- $\mathbf{Q}$ represents process uncertainty.

Observations are used to update the estimated
agent states.

### 7.3. Future Position Prediction

Future agent position is estimated using
a constant-velocity prediction model.

For prediction horizon $\tau$:

```math
\hat{\mathbf{p}}(t+\tau) = \hat{\mathbf{p}}(t) + \tau\hat{\mathbf{v}}(t)
```

Prediction uncertainty generally increases with
the prediction horizon.

The constant-velocity model provides a computationally
efficient approximation but does not explicitly
predict complex interactive agent behaviour.

### 7.4. Prediction Regions

The framework evaluates three approaches to
constructing prediction regions:

- Covariance-based prediction regions.
- Covariance regions incorporating process noise.
- Adaptively calibrated conformal prediction regions.

Prediction regions are represented through
horizon-dependent spatial uncertainty margins.

[Dynamic-agent tracking implementation](../dupe_sim_ws/src/dupe_sim_perception/scripts/object_tracker.py)

---

## 8. Adaptive Uncertainty Calibration

### 8.1. Motivation

Model-derived uncertainty estimates do not necessarily
correspond to the actual distribution of prediction
or mapping errors.

Under environmental disturbances and imperfect
localisation, nominal uncertainty regions may be
systematically underconfident or overconservative.

DUPE-Sim investigates adaptive calibration as a
mechanism for improving empirical uncertainty coverage.

### 8.2. Prediction Error

A conceptual spatial prediction error is defined as:

```math
e_{\tau}(t) = \left\|\mathbf{p}(t+\tau)-\hat{\mathbf{p}}(t+\tau|t)\right\|_2
```

where the predicted and subsequently observed
positions are compared at the same prediction horizon.

Robot-relative prediction evaluation is used in
the reported final calibration analysis.

### 8.3. Empirical Coverage

For a prediction region with radius $r_{\tau}$,
empirical coverage is expressed as:

```math
\widehat{C}_{\tau} = \frac{1}{N_{\tau}}\sum_{i=1}^{N_{\tau}}\mathbb{1}\left(e_{\tau,i}\leq r_{\tau,i}\right)
```

where $N_{\tau}$ denotes the number of evaluated
predictions at horizon $\tau$.

The nominal prediction coverage target is 95%.

Coverage is evaluated alongside prediction-region
size because arbitrarily large regions can achieve
high coverage while providing limited planning utility.

### 8.4. Adaptive Conformal Calibration

The implemented calibration mechanism adaptively
tracks error quantiles using subsequently available
observations.

Horizon-dependent calibration allows prediction
regions to reflect differences in short-term and
long-term prediction uncertainty.

Pooled initialization supports newly observed
agents before sufficient agent-specific calibration
information becomes available.

The calibration mechanism is intended to improve
empirical coverage while limiting unnecessary
prediction-region inflation.

The evaluated prediction observations are temporally
correlated. Consequently, the reported empirical
coverage should not be interpreted as an independently
validated finite-sample conformal guarantee.

### 8.5. Elevation-Map Calibration

A related calibration mechanism adjusts elevation-map
uncertainty estimates.

The nominal two-sigma coverage criterion is:

$$
|z-\mu|\leq 2\sigma
$$

where $z$ represents the reference elevation and
$\mu$ and $\sigma$ denote estimated elevation
and standard deviation.

Empirical coverage is evaluated before and after
calibration.

The final experiments demonstrate that calibration
does not completely eliminate map uncertainty
mismatch.

### Implementation

- [Conformal calibration](../dupe_sim_ws/src/dupe_sim_perception/scripts/conformal.py)
- [Prediction evaluation](../dupe_sim_ws/src/dupe_sim_evaluation/scripts/pred_eval.py)
- [Elevation-map evaluation](../dupe_sim_ws/src/dupe_sim_evaluation/scripts/emap_eval.py)

---

## 9. Terrain-Aware Motion Planning

### 9.1. Model Predictive Path Integral Control

The navigation framework uses Model Predictive
Path Integral (MPPI) control.

MPPI evaluates multiple sampled control sequences
over a finite prediction horizon.

Each candidate sequence produces a predicted
robot trajectory, which is evaluated using
a navigation cost function.

The resulting control decision is obtained
through cost-dependent weighting of the sampled
control perturbations.

The first control action is executed, and the
planning process is repeated using updated
environmental observations.

### 9.2. Predictive Rollouts

The planning process uses a simplified planar
motion model to propagate sampled control sequences.

Conceptually:

```math
\mathbf{x}_{k+1} = f(\mathbf{x}_{k},\mathbf{u}_{k})
```

where $f$ represents the discrete predictive
motion model.

The implementation evaluates sampled trajectories
using vectorized computation.

Warm-starting allows the previous control solution
to inform the next planning iteration.

### 9.3. Navigation Cost

The navigation objective combines multiple
cost components.

A conceptual representation is:

$$
J =
J_{\mathrm{goal}}
+
J_{\mathrm{terrain}}
+
J_{\mathrm{collision}}
+
J_{\mathrm{control}}
$$

where the terms represent:

- Progress toward mission goals.
- Terrain-related navigation costs.
- Collision and proximity penalties.
- Control-related penalties.

This expression summarizes the functional
roles of the cost components rather than
reproducing every implementation-specific term
or numerical weight.

### 9.4. Cost-Weighted Control Update

The general MPPI weighting relationship can
be expressed as:

$$
w_i=
\frac{\exp(-J_i/\lambda)}
{\sum_j\exp(-J_j/\lambda)}
$$

where:

- $J_i$ is the cost of sampled trajectory $i$.
- $\lambda$ is a temperature parameter.
- $w_i$ is its normalized weight.

Lower-cost trajectories receive greater influence
on the resulting control update.

The planner uses a receding-horizon strategy
to incorporate updated terrain and agent information.

### 9.5. Uncertainty-Aware Collision Costs

Predicted agent positions and their associated
uncertainty regions influence the collision
cost assigned to candidate robot trajectories.

A conceptual separation condition is:

```math
d_{\tau} > r_{\mathrm{robot}} + r_{\mathrm{agent}} + r_{\mathrm{uncertainty},\tau}
```

where $d_{\tau}$ is the predicted robot–agent
separation at horizon $\tau$.

Increasing the uncertainty margin encourages
greater separation but can also restrict the
available low-cost navigation trajectories.

The implementation uses collision penalties
within the optimization objective rather than
formally enforced hard safety constraints.

Consequently, the above relationship describes
the intended separation behaviour and is not
a guaranteed invariant.

---

## 10. Planner Variants

The development process investigates five
planner configurations.

| Variant | Description |
|---|---|
| B1 | Nominal MPPI baseline |
| B2 | Covariance-based uncertainty-aware MPPI |
| B3 | Conformal uncertainty-aware MPPI |
| B3L | Less conservative conformal MPPI |
| B4 | Adaptive uncertainty-aware MPPI |

The final B5 benchmark focuses on B1, B3L
and B4.

These variants allow investigation of the
effects of prediction uncertainty and planner
conservatism within a shared planning framework.

The comparison is therefore an internal
methodological comparison rather than a
benchmark against external navigation stacks.

---

## 11. Adaptive Motion Planning

### 11.1. Excessive Conservatism

Large uncertainty regions can cause candidate
trajectories to receive substantial proximity
or collision penalties.

In encounter-dense environments, this can
result in:

- Excessive slowing.
- Repeated avoidance behaviour.
- Limited forward progress.
- Incomplete missions.

The adaptive planner is designed to investigate
whether some of this lost progress can be recovered.

### 11.2. Progress-Dependent Margin Relaxation

B4 introduces a mechanism that adjusts the
effective uncertainty margin according to
navigation progress.

Conceptually:

```math
r_{\mathrm{effective},\tau} = \alpha(t)r_{\mathrm{calibrated},\tau}
```
where $\alpha(t)$ represents a progress-dependent
margin scaling factor.

This expression illustrates the principle of
adaptive margin adjustment rather than specifying
the complete implemented update rule.

The mechanism reduces excessive conservatism
when navigation progress is restricted.

Margin relaxation represents a deliberate
trade-off between uncertainty-dependent caution
and mission progress.

### 11.3. Agent-Relevance Gating

Not every tracked agent is equally relevant
to the robot's immediate navigation decision.

Agent-relevance gating modifies the influence
of agents on the planning objective according
to their relevance to the robot's motion.

The mechanism is intended to reduce unnecessary
conservatism caused by agents that are unlikely
to constrain immediate progress.

### 11.4. Interpretation

The adaptive mechanism is heuristic.

It does not establish:

- Formal collision-avoidance guarantees.
- Guaranteed preservation of nominal conformal
  coverage after margin relaxation.
- Globally optimal navigation behaviour.

Its effectiveness is assessed through controlled
experimental comparisons.

[MPPI and adaptive planning implementation](../dupe_sim_ws/src/dupe_sim_planning/scripts/mppi_planner.py)

---

## 12. Closed-Loop Mission Execution

The navigation system operates as a closed-loop
perception and planning framework.

```mermaid
flowchart TD
    A[Mission configuration] --> B[Simulation environment]
    B --> C[Sensor observations]
    C --> D[Robot localisation]
    C --> E[Dynamic-agent tracking]
    D --> F[Elevation mapping]
    E --> G[Prediction and calibration]
    F --> H[MPPI trajectory evaluation]
    G --> H
    D --> H
    A --> H
    H --> I[Control selection]
    I --> J[Robot motion]
    J --> B
    J --> K[Goal and progress evaluation]
    K --> H
    B --> L[Experimental logging]
    D --> L
    F --> L
    G --> L
    K --> L
```

Mission configurations specify the navigation
objectives and experimental conditions.

The planner continuously updates its control
decisions using available robot, terrain and
agent information.

Mission execution continues until the configured
termination conditions are satisfied.

[Mission configuration documentation](missions.md)

---

## 13. Experimental Evaluation Infrastructure

The evaluation framework collects information
from multiple levels of the navigation system.

| Evaluation level | Representative measurements |
|---|---|
| Localisation | Pose error and drift |
| Mapping | Elevation error and uncertainty coverage |
| Tracking | Recall, position error and identity consistency |
| Prediction | Empirical coverage and prediction radius |
| Navigation | Goals reached, completion and travel time |
| Safety-related behaviour | Contacts and minimum clearance |
| Terrain interaction | Roll, pitch and stuck duration |
| Agent interaction | Slowing, deviation and personal-space intrusion |
| Adaptive planning | Margin relaxation activity |

The framework supports seeded experimental runs,
automated metric collection and comparative analysis.

Mission-level evaluation is complemented by
subsystem-level diagnostics to investigate the
mechanisms underlying observed navigation outcomes.

For detailed metric definitions, refer to
[Evaluation metrics](metrics.md).

---

## 14. Mission Interface and Reporting

The platform provides a configurable mission
interface supporting:

- YAML-based mission definition.
- Configuration validation.
- Scenario preview.
- Mission execution.
- Experimental report generation.
- Simulation replay and inspection.

The reporting infrastructure supports interpretation
of navigation outcomes and investigation of
individual failure cases.

Containerized execution is provided to support
consistent software environments.

Further documentation:

- [Platform interface](platform.md)
- [Mission configuration](missions.md)
- [Docker deployment](docker.md)
- [Installation instructions](install.md)

---

## 15. Methodological Limitations

The technical methodology incorporates several
deliberate approximations.

| Component | Limitation |
|---|---|
| Terrain | Surface properties are approximate simulation models |
| Weather | LiDAR degradation is not physically sensor-calibrated |
| Robot dynamics | Planning rollouts do not fully model terrain-induced slip |
| Localisation | Errors can propagate into mapping and prediction |
| Mapping | Uncertainty calibration remains incomplete |
| Tracking | Constant-velocity prediction simplifies agent behaviour |
| Calibration | Observations are correlated and coverage is empirical |
| Planning | Collision costs are not formal hard constraints |
| Adaptation | Margin relaxation and relevance gating are heuristic |
| Validation | Physical robot deployment has not been evaluated |

These limitations should be considered when
interpreting the experimental findings.

The platform is intended as a simulation-based
research framework rather than a certified
autonomous navigation system.

---

## 16. Related Documentation

- [Research objectives and contributions](RESEARCH.md)
- [Slip calibration](calibration.md)
- [Evaluation metrics](metrics.md)
- [Mission configuration](missions.md)
- [Platform interface](platform.md)
- [Experimental results](../results/README.md)
- [Final statistical report](../results/report.md)
- [Research and development archive](development/README.md)
