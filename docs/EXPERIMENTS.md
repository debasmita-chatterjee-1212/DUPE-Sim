# Experimental Methodology

## 1. Evaluation Strategy

The experimental evaluation of DUPE-Sim investigates
the relationships between environmental disturbances,
localisation accuracy, uncertainty calibration,
motion planning and mission-level navigation performance.

The evaluation is conducted through controlled
simulation experiments rather than physical robot trials.

Two principal experimental studies are reported:

- A factorial localisation study investigating
  environmental disturbances and mapping reliability.
- A comparative planner study investigating
  uncertainty-aware navigation and adaptive planning.

Intermediate benchmarks support system development,
diagnostic investigation and refinement of the
final experimental methodology.

---

## 2. Benchmark Development

The experimental campaign evolved through five
benchmark stages.

| Benchmark | Purpose |
|---|---|
| b1 | Environmental disturbances, localisation and mapping |
| b2 | Initial comparison of uncertainty-aware planner variants |
| b3 | Investigation of encounter-dense navigation |
| b4 | Development and assessment of adaptive planning |
| b5 | Final comparative planner evaluation |

Lowercase benchmark identifiers (b1–b5) refer to
experimental campaigns, while uppercase planner
identifiers (B1–B4, including B3L) refer to
motion-planning configurations.

The principal reported experimental evidence comprises
40 runs from the b1 localisation study and 240 runs
from the b5 planner study.

Intermediate benchmarks are developmental investigations
and are not treated as additional independent validation
of the final planner.

Benchmark configurations:

- [b1 configuration](../dupe_sim_ws/src/dupe_sim_evaluation/benchmarks/b1.yaml)
- [b2 configuration](../dupe_sim_ws/src/dupe_sim_evaluation/benchmarks/b2.yaml)
- [b3 configuration](../dupe_sim_ws/src/dupe_sim_evaluation/benchmarks/b3.yaml)
- [b4 configuration](../dupe_sim_ws/src/dupe_sim_evaluation/benchmarks/b4.yaml)
- [b5 configuration](../dupe_sim_ws/src/dupe_sim_evaluation/benchmarks/b5.yaml)

---

## 3. Study I — Environmental Disturbances and Localisation

### 3.1. Objective

The localisation study investigates how environmental
conditions and localisation accuracy influence
navigation performance and elevation-map reliability.

Oracle localisation is included as an experimental
control to distinguish localisation-dependent effects
from other environmental disturbances.

### 3.2. Experimental Design

A fully crossed 2 × 2 × 2 factorial design is used.

| Independent variable | Level 1 | Level 2 |
|---|---|---|
| Weather | Dry | Rain |
| Localisation | Oracle | Onboard wheel–IMU with LiDAR correction |
| Dynamic agents | None | Mixed agents |

The nominal MPPI planner (B1) is held constant
throughout the study.

Each experimental condition is evaluated using
five random seeds.

The resulting design comprises:

```math
N = 2 \times 2 \times 2 \times 5 = 40
```

### 3.3. Experimental Conditions

| Weather | Localisation | Agents | Runs |
|---|---|---|---:|
| Dry | Oracle | None | 5 |
| Dry | Oracle | Mixed | 5 |
| Dry | Onboard | None | 5 |
| Dry | Onboard | Mixed | 5 |
| Rain | Oracle | None | 5 |
| Rain | Oracle | Mixed | 5 |
| Rain | Onboard | None | 5 |
| Rain | Onboard | Mixed | 5 |
| Total | | | 40 |

### 3.4. Dependent Variables

The principal evaluated outcomes are:

- Number of goals reached.
- Full mission completion.
- Localisation drift.
- Elevation-map two-sigma uncertainty coverage.

Each mission contains four navigation goals.

### 3.5. Experimental Controls

The oracle-localisation condition provides a reference
in which estimated-pose errors are removed from the
navigation pipeline.

Comparisons between oracle and onboard localisation
allow investigation of the additional effects associated
with localisation error.

Comparisons between dry and rain conditions capture
the combined influence of weather-dependent sensing
and mobility disturbances.

The design does not independently isolate every
individual weather-related disturbance.

### 3.6. Factorial Effects

Main effects are evaluated for weather, localisation
and agent presence.

The weather–localisation interaction is evaluated
using a difference-in-differences contrast.

Let Y denote an outcome averaged across the
agent conditions.

```math
\Delta_{\mathrm{interaction}} = (\bar{Y}_{\mathrm{rain,onboard}}-\bar{Y}_{\mathrm{rain,oracle}})-(\bar{Y}_{\mathrm{dry,onboard}}-\bar{Y}_{\mathrm{dry,oracle}})
```

This contrast measures whether the effect of
onboard localisation differs between dry
and rain conditions.

Simple localisation effects are additionally
evaluated separately for each weather condition.

---

## 4. Study II — Final Planner Evaluation

### 4.1. Objective

The final planner benchmark investigates whether
uncertainty-aware motion planning improves
navigation behaviour and whether adaptive margin
relaxation can recover progress lost through
excessive conservatism.

The evaluation considers both robot-centric
performance and interactions with surrounding agents.

### 4.2. Planner Configurations

Three planner variants are evaluated.

| Planner | Configuration |
|---|---|
| B1 | Nominal MPPI baseline |
| B3L | Less conservative conformal uncertainty-aware MPPI |
| B4 | Adaptive uncertainty-aware MPPI with margin relaxation and relevance gating |

The earlier covariance-based and full conformal
planner variants are investigated during the
intermediate development benchmarks.

The final benchmark concentrates on the comparison
between nominal, conformal and adaptive planning.

### 4.3. Encounter Scenarios

Two encounter-dense scenarios are evaluated.

| Scenario identifier | Agent behaviour |
|---|---|
| `enc_dry` | Non-reactive agents |
| `enc_react` | Reactive agents |

Both scenarios use dry environmental conditions
and onboard localisation.

Non-reactive agents provide a controlled encounter
condition in which agents do not adapt their motion
in response to the robot.

Reactive agents modify their behaviour in response
to the robot, introducing interaction-dependent
navigation conditions.

These scenarios investigate different interaction
mechanisms rather than serving as independent
weather conditions.

### 4.4. Experimental Design

The final benchmark uses a balanced planner–scenario
design with 40 seeds per combination.

```math
N = 3 \times 2 \times 40 = 240
```

| Scenario | B1 | B3L | B4 | Total |
|---|---:|---:|---:|---:|
| Non-reactive | 40 | 40 | 40 | 120 |
| Reactive | 40 | 40 | 40 | 120 |
| Total | 80 | 80 | 80 | 240 |

Each mission contains three navigation goals.

### 4.5. Paired Experimental Design

Planner comparisons are paired by scenario
and random seed.

The use of corresponding seeds provides common
initial environmental conditions across planner
variants.

Pairing reduces variability associated with
differences in scenario generation.

In reactive scenarios, subsequent agent trajectories
may differ between planners because agent behaviour
depends on robot motion.

Identical seeds therefore do not imply identical
realized interaction trajectories.

### 4.6. Controlled Variables

The final benchmark retains a shared:

- Simulation framework.
- Robot configuration.
- Localisation approach.
- Mission structure.
- Environmental condition.
- Evaluation infrastructure.

The principal experimental variables are planner
configuration and agent responsiveness.

---

## 5. Evaluation Metrics

The experimental framework records performance
at multiple levels of the navigation system.

### 5.1. Mission Performance

| Metric | Interpretation |
|---|---|
| Goals reached | Number of navigation objectives achieved |
| Full mission success | Completion of all mission goals |
| Completion time | Time required to reach all goals |
| Path length | Distance travelled by the robot |
| Mean speed | Average navigation speed |
| Stuck duration | Time spent in restricted-progress conditions |

Mission completion is evaluated separately from
successful execution of the simulation process.

A simulation can execute successfully without
the robot completing its mission.

### 5.2. Safety-Related Behaviour

| Metric | Interpretation |
|---|---|
| Contact events | Recorded physical contact events |
| Contact duration | Time spent in contact |
| At-fault contacts | Contacts attributed to robot motion using a heuristic |
| Minimum clearance | Minimum recorded separation from surrounding agents |

The at-fault contact metric is a motion-based
attribution heuristic rather than a definitive
determination of responsibility.

Observed contact counts describe performance
within the evaluated simulations and do not
establish formal collision probabilities or
guarantees of collision-free operation.

### 5.3. Localisation and Mapping

| Metric | Interpretation |
|---|---|
| Localisation drift | Accumulated pose-estimation error |
| Maximum pose error | Largest recorded pose discrepancy |
| Elevation RMSE | Elevation reconstruction error |
| Relative elevation RMSE | Local terrain reconstruction error |
| Map drift | Spatial inconsistency in the reconstructed map |
| Two-sigma coverage | Empirical reliability of elevation uncertainty |

Raw and calibrated map uncertainty estimates
are evaluated separately.

### 5.4. Tracking and Prediction

| Metric | Interpretation |
|---|---|
| Tracking recall | Proportion of reference agents successfully tracked |
| Position RMSE | Agent position-estimation error |
| False-track rate | Incorrect tracking detections |
| Identity switches | Changes in assigned tracking identity |
| Prediction coverage | Proportion of prediction errors within the estimated region |
| Mean prediction radius | Average spatial extent of prediction uncertainty |

Prediction coverage is evaluated alongside
prediction radius to distinguish reliable
calibration from excessive uncertainty inflation.

### 5.5. Agent Interaction

| Metric | Interpretation |
|---|---|
| Agent slowing | Reduction in agent motion associated with robot interaction |
| Forced avoidance | Additional avoidance displacement |
| Integrated path deviation | Accumulated deviation from intended motion |
| Maximum path deviation | Largest observed deviation |
| Personal-space intrusion | Recorded intrusion into agent proximity regions |

Intended and actual agent motion are distinguished
to reduce confounding from terrain-dependent
mobility and prescribed waypoint behaviour.

Non-reactive scenarios provide a negative control
for selected robot-induced agent-response metrics.

### 5.6. Adaptive Planner Behaviour

The adaptive planner is additionally evaluated
through recorded margin-relaxation activity.

These measurements help identify how frequently
the adaptive mechanism is engaged and characterize
its relationship with navigation performance.

Detailed metric definitions are available in
[Evaluation metrics](metrics.md).

---

## 6. Uncertainty Calibration Evaluation

### 6.1. Agent Prediction

Three prediction-region approaches are compared:

1. Kalman covariance.
2. Covariance incorporating process noise.
3. Adaptive conformal calibration.

Prediction performance is evaluated in
robot-relative coordinates.

The evaluated prediction horizons are:

| Horizon |
|---:|
| 0.1 s |
| 0.5 s |
| 1.0 s |
| 1.5 s |
| 2.0 s |
| 2.5 s |

The nominal coverage target is 95%.

The evaluation examines:

- Empirical coverage at each horizon.
- Mean prediction radius at each horizon.
- Overall empirical coverage.
- Overall mean prediction radius.
- Empirical error quantiles.

The comparison investigates the trade-off between
prediction reliability and spatial conservatism.

Prediction observations are temporally correlated
and should not be treated as independent
experimental trials.

The coverage analysis is also conditional on
predictions for which evaluation observations
are available.

### 6.2. Elevation-Map Calibration

Elevation-map uncertainty is evaluated using
the proportion of reference elevation observations
within the estimated two-sigma interval.

Raw and calibrated uncertainty coverage are
compared within the same experimental runs.

The final b5 benchmark contains dry scenarios only.

Consequently, the final map-calibration comparison
does not establish calibration performance in rain.

Earlier rain-calibration investigations are retained
as developmental evidence.

---

## 7. Statistical Analysis

### 7.1. Experimental Unit

The principal experimental unit for mission-level
statistical comparisons is an individual
simulation run.

Planner comparisons use matched run pairs
identified by scenario and random seed.

Individual sensor observations, tracking updates
and prediction samples are not equivalent to
independent simulation runs.

### 7.2. Descriptive Statistics

The analysis reports appropriate combinations of:

- Mean performance.
- Mission completion proportions.
- Raw contact counts.
- Mean paired differences.
- Empirical uncertainty coverage.
- Confidence intervals.

Descriptive trends are distinguished from
statistically supported comparisons.

### 7.3. Bootstrap Confidence Intervals

The final statistical report uses 95% bootstrap
confidence intervals with 5,000 resamples.

For factorial comparisons, runs are resampled
within experimental cells.

For paired planner comparisons, matched
differences are resampled while preserving
the experimental pairing.

Bootstrap intervals quantify uncertainty in
the estimated effects under the adopted
resampling procedure.

Rare contact events can produce unstable or
degenerate bootstrap intervals, particularly
when few matched pairs differ.

Raw counts and permutation-test results are
therefore considered alongside these intervals.

### 7.4. Paired Planner Comparisons

For a given outcome, the paired difference
between two planner configurations is:

```math
d_i = Y_{A,i}-Y_{B,i}
```

The mean paired effect is:

```math
\bar{d} = \frac{1}{n}\sum_{i=1}^{n}d_i
```

where n denotes the number of eligible
matched run pairs.

Sign-flip permutation tests are used to evaluate
paired planner differences.

The procedure evaluates the observed paired
effect against effects obtained by changing
the signs of matched differences.

### 7.5. Multiple Comparisons

Holm correction is applied to the planner
comparisons within each evaluated outcome.

This reduces the risk of false-positive
findings arising from multiple comparisons.

The interpretation considers adjusted p-values,
effect sizes and confidence intervals together.

The correction is not interpreted as a
single global adjustment across every
metric and experimental analysis.

### 7.6. Factorial Comparisons

Factorial effects are calculated from
experimental cell means.

Bootstrap resampling is used to estimate
confidence intervals and bootstrap-based
p-values for the reported factorial effects.

The analysis includes:

- Weather main effect.
- Localisation main effect.
- Agent-presence main effect.
- Weather–localisation interaction.
- Simple localisation effects.

### 7.7. Completion-Time Analysis

Completion-time statistics are conditional
on successful mission completion and the
availability of recorded completion times.

Paired completion-time comparisons include
only matched runs with eligible completion
times for both planners.

The number of eligible pairs can therefore
differ between planner comparisons.

Completion time is interpreted jointly with
mission completion rather than as an
unconditional measure of navigation efficiency.

### 7.8. Interpretation of Rare Events

Zero recorded contacts do not establish
zero underlying collision risk.

Similarly, a reduction in observed contact
counts does not necessarily establish a
statistically supported safety improvement.

Rare-event findings are interpreted using
raw counts, effect estimates, confidence
intervals and permutation-test results.

---

## 8. Experimental Execution and Reproducibility

The benchmark infrastructure supports:

1. Selection of a benchmark configuration.
2. Generation of seeded experimental scenarios.
3. Execution of the configured planner variants.
4. Automated collection of performance metrics.
5. Aggregation of run-level results.
6. Statistical analysis and figure generation.

The experimental execution and analysis scripts
are retained within the evaluation package.

### Benchmark implementation

- [Benchmark execution](../dupe_sim_ws/src/dupe_sim_evaluation/scripts/bench_run.py)
- [Benchmark summarization](../dupe_sim_ws/src/dupe_sim_evaluation/scripts/bench_summary.py)
- [Statistical analysis](../dupe_sim_ws/src/dupe_sim_evaluation/scripts/bench_analysis.py)

The repository also retains Docker-based execution
support and mission configuration documentation.

These components are intended to facilitate
future experimental replication.

Successful reproduction of the complete campaign
on an independent computing environment has
not been established.

---

## 9. Experimental Data Availability

The retained experimental evidence includes:

| Experimental record | Availability |
|---|---|
| b1 statistical summaries | Available |
| b1 evaluation figures | Available |
| b1 original run-level CSV | Unavailable |
| b5 run-level CSV | Available |
| b5 statistical report | Available |
| Final evaluation figures | Available |

The original b1 run-level dataset is no longer
available.

Its reported statistics cannot be independently
recomputed from the retained aggregate results alone.

The b5 dataset contains 240 run records and
58 recorded fields.

The retained run-level CSV supports mission-level
analysis. It should not be interpreted as a
complete archive of every sensor observation
or individual prediction residual.

See the [experimental results directory](../results/)
for the retained evidence.

---

## 10. Experimental Limitations

The experimental methodology has the following
principal limitations:

- Simulation-based evaluation without physical
  robot validation.
- Approximate environmental and sensor models.
- Limited scenario distributions.
- No external navigation-stack baseline.
- Limited statistical power for rare contacts.
- Temporally correlated prediction observations.
- Conditional completion-time comparisons.
- Potential dependence of calibration results
  on tracking availability.
- Mission-level interaction metrics influenced
  by differences in exposure duration.
- Missing original b1 run-level data.
- Development and evaluation conducted within
  the same overall simulation framework.

The final benchmark provides comparative evidence
within the evaluated conditions.

It does not establish universal planner superiority,
formal safety guarantees or real-world generalization.

---

## 11. Related Documentation

- [Research overview](RESEARCH.md)
- [Technical methodology](METHODOLOGY.md)
- [Evaluation metrics](metrics.md)
- [Mission configuration](missions.md)
- [Earlier statistical methodology](analysis.md)
- [Experimental results overview](../results/README.md)
- [Final statistical report](../results/report.md)
- [B5 run-level dataset](../results/results.csv)
- [Development archive](development/README.md)
