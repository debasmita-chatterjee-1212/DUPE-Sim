# Results and Discussion

## 1. Overview

The experimental evaluation of DUPE-Sim investigates
the interaction between environmental disturbances,
localisation reliability, uncertainty calibration,
motion planning and autonomous navigation performance.

The principal findings are derived from two studies:

- The b1 factorial localisation study comprising
  40 simulation runs.
- The b5 comparative planner study comprising
  240 simulation runs.

The discussion considers both successful methodological
outcomes and limitations identified during evaluation.

Detailed statistical comparisons, confidence intervals
and experimental figures are available in the
[final statistical report](../results/report.md).

---

## 2. Environmental Disturbances and Localisation

### 2.1. Effect of Weather on Navigation

| Condition | Mean goals reached (/4) | Full mission success |
|---|---:|---:|
| Dry, oracle | 4.00 | 100% |
| Dry, onboard | 4.00 | 100% |
| Rain, oracle | 3.10 | 20% |
| Rain, onboard | 3.00 | 10% |

Rain reduces the average number of goals reached
by 0.95, with a 95% confidence interval of
[-1.15, -0.75].

The corresponding reduction in full mission
success is 85 percentage points.

Importantly, substantial performance degradation
occurs even when oracle localisation is available.

This indicates that localisation errors alone
cannot explain the observed reduction in
navigation performance.

Terrain-dependent mobility disturbances and
weather-dependent sensing degradation remain
plausible contributing mechanisms.

The experimental design does not independently
quantify their individual contributions.

### 2.2. Weather–Localisation Interaction

![Weather and localisation](../results/figures/fig1_localisation_weather.png)

| Condition | Localisation drift | Map two-sigma coverage |
|---|---:|---:|
| Dry, oracle | 0.1% | 99% |
| Dry, onboard | 0.2% | 93% |
| Rain, oracle | 0.0% | 96% |
| Rain, onboard | 5.5% | 38% |

The combination of rain and onboard localisation
produces substantial deterioration in both
localisation and map uncertainty reliability.

The estimated weather–localisation interaction
is:

- +5.37 percentage points for localisation drift.
- -52.18 percentage points for map uncertainty coverage.

The respective 95% confidence intervals are
[3.54, 7.67] and [-55.87, -48.06].

These results demonstrate that uncertainty
within the mapping subsystem is strongly
dependent on the reliability of the localisation
information used to construct the map.

However, the localisation effect on mission
completion is not statistically established
in this experimental study.

### 2.3. Implications

Improving localisation alone may be insufficient
to ensure reliable navigation under adverse
environmental conditions.

Robust outdoor autonomy requires consideration
of environmental mobility constraints, sensor
reliability and uncertainty propagation across
multiple subsystems.

---

## 3. Dynamic-Agent Prediction Calibration

### 3.1. Coverage and Prediction-Region Size

![Prediction calibration](../results/figures/fig2_prediction_coverage.png)

| Prediction method | Empirical coverage | Mean radius |
|---|---:|---:|
| Covariance | 83% | 0.95 m |
| Covariance with process noise | 95% | 3.03 m |
| Adaptive conformal | 97% | 1.95 m |

The covariance-only approach produces relatively
compact prediction regions but does not achieve
the nominal 95% coverage target.

Incorporating process noise improves overall
coverage but substantially increases the size
of prediction regions.

Adaptive conformal calibration achieves higher
overall empirical coverage while maintaining
smaller mean prediction regions than the
covariance-plus-process-noise approach.

The relative reduction in mean prediction
radius is approximately 35.6%.

### 3.2. Horizon-Dependent Behaviour

The benefits of conformal calibration are
particularly apparent at longer prediction
horizons.

At a prediction horizon of 2.5 seconds:

| Method | Mean prediction radius |
|---|---:|
| Covariance | 1.69 m |
| Covariance with process noise | 7.85 m |
| Adaptive conformal | 3.49 m |

The conformal approach reduces the mean
prediction radius by approximately 55.5%
relative to covariance with process noise.

At shorter horizons, however, conformal
prediction regions remain comparatively
conservative.

At 0.1 seconds, the conformal approach
achieves 100% observed coverage with a
mean radius of 0.79 m.

The corresponding empirical 95th-percentile
prediction error is 0.42 m.

This indicates that calibration efficiency
is not uniform across prediction horizons.

### 3.3. Interpretation

The prediction results demonstrate a favourable
empirical coverage–radius trade-off for adaptive
conformal calibration within the evaluated
simulation conditions.

Nevertheless, the approximately 11.7 million
evaluated predictions are temporally correlated
observations rather than independent trials.

The analysis is also conditional on the
availability of evaluable predictions.

The reported coverage therefore represents
empirical calibration performance and should
not be interpreted as a formal finite-sample
coverage guarantee.

Furthermore, calibrated prediction regions do
not automatically establish safe or efficient
robot navigation.

---

## 4. Elevation-Map Uncertainty Calibration

![Map uncertainty calibration](../results/figures/fig3_map_calibration.png)

The final planner benchmark evaluates raw and
calibrated elevation-map uncertainty under
dry environmental conditions.

| Measure | Coverage |
|---|---:|
| Raw two-sigma coverage | 77% |
| Calibrated two-sigma coverage | 78% |
| Mean paired improvement | +1.4 percentage points |

The paired improvement has a reported 95%
confidence interval of [1.1, 1.8] percentage
points.

Although calibration improves empirical coverage,
the resulting uncertainty estimates remain
substantially below the nominal coverage target.

This is an important negative result.

The implemented calibration mechanism does not
fully compensate for the uncertainty mismatch
within the elevation-mapping subsystem.

Potential contributing mechanisms include
localisation-dependent spatial errors and
correlated mapping residuals.

These mechanisms require further investigation.

The final b5 benchmark contains no rain scenarios.
Consequently, its calibration results cannot
establish performance under adverse weather.

---

## 5. Comparative Planner Performance

The final benchmark compares three configurations:

- B1: Nominal MPPI.
- B3L: Less conservative conformal MPPI.
- B4: Adaptive uncertainty-aware MPPI.

Each configuration is evaluated using 40 seeds
in each of two encounter scenarios.

![Mission completion across planners](../results/figures/fig5_goals_by_planner.png)

### 5.1. Non-Reactive Encounter Scenario

| Planner | Mean goals (/3) | Full mission success | Mean completion time |
|---|---:|---:|---:|
| B1 | 2.67 | 68% | 106 s |
| B3L | 1.90 | 15% | 134 s |
| B4 | 2.35 | 42% | 136 s |

The nominal MPPI baseline achieves the highest
mission completion performance.

Conformal uncertainty-aware planning substantially
reduces mission progress relative to the nominal
baseline.

The adaptive planner partially recovers this
lost progress.

The paired difference between B4 and B3L is
+0.45 goals, with a 95% confidence interval
of [0.17, 0.75] and a Holm-adjusted p-value
of 0.013.

This provides statistical evidence that adaptive
planning improves mission progress relative to
B3L in the non-reactive encounter scenario.

However, B4 remains inferior to nominal MPPI
in terms of goals reached.

The paired difference between B4 and B1 is
-0.33 goals, with a Holm-adjusted p-value
of 0.014.

### 5.2. Reactive Encounter Scenario

| Planner | Mean goals (/3) | Full mission success | Mean completion time |
|---|---:|---:|---:|
| B1 | 2.80 | 80% | 107 s |
| B3L | 1.85 | 12% | 130 s |
| B4 | 2.10 | 28% | 129 s |

Nominal MPPI again achieves the highest
mission completion performance.

B4 achieves higher average mission progress
than B3L, but the improvement is not
statistically established.

The paired difference is +0.25 goals,
with a 95% confidence interval of
[-0.03, 0.53] and a Holm-adjusted
p-value of 0.114.

Consequently, the effectiveness of the adaptive
mechanism appears dependent on the evaluated
interaction conditions.

### 5.3. Completion-Time Interpretation

Completion-time statistics are conditional on
successful missions with available timing data.

They do not represent the average duration of
all experimental runs.

For matched successful missions, B4 requires
more time than B1:

| Scenario | Paired time difference | Eligible pairs | Adjusted p-value |
|---|---:|---:|---:|
| Non-reactive | +28.24 s | 12 | 0.002 |
| Reactive | +41.30 s | 7 | 0.034 |

These comparisons indicate slower completion
for B4 within the eligible matched subsets.

They should not be generalized to all
experimental runs.

---

## 6. Safety–Progress Trade-off

### 6.1. Non-Reactive Encounters

![Non-reactive safety and time](../results/figures/fig4_safety_vs_time_enc_dry.png)

| Planner | Total contact events | Heuristically attributed at-fault contacts |
|---|---:|---:|
| B1 | 53 | 12 |
| B3L | 30 | 10 |
| B4 | 34 | 5 |

The uncertainty-aware planners exhibit fewer
observed contact events than nominal MPPI.

B4 also exhibits the lowest observed number
of heuristically attributed at-fault contacts.

However, none of the paired contact-count
comparisons establish statistically significant
improvements after Holm correction.

The observed reductions should therefore be
interpreted as descriptive trends rather than
confirmed safety improvements.

B3L does demonstrate a statistically supported
improvement in minimum clearance relative
to B1:

- Mean paired improvement: 0.17 m.
- 95% confidence interval: [0.05, 0.29] m.
- Holm-adjusted p-value: 0.027.

This provides evidence that conformal planning
encourages greater separation in the evaluated
non-reactive encounters.

The improvement is accompanied by substantially
reduced mission completion.

### 6.2. Reactive Encounters

![Reactive safety and time](../results/figures/fig4_safety_vs_time_enc_react.png)

No contact events are recorded across the
120 reactive-scenario runs.

Under these conditions, nominal MPPI achieves
the highest mission completion without any
observed contacts.

The results suggest that surrounding-agent
responsiveness can substantially influence
the practical value of conservative planning.

However, zero observed contacts do not
establish zero underlying collision risk.

The findings are conditional on the simulated
reactive-agent behaviour.

### 6.3. Interpretation

The experiments reveal a trade-off between
uncertainty-dependent caution and mission
progress.

Larger uncertainty margins may encourage
greater separation while restricting the
planner's available navigation options.

Excessive conservatism can consequently
reduce mission completion without producing
a statistically established improvement
in contact outcomes.

The results motivate adaptive uncertainty
management rather than unconditional
inflation of collision margins.

---

## 7. Effectiveness of Adaptive Planning

The B4 planner introduces progress-dependent
margin relaxation and agent-relevance gating
to address excessive conservatism.

The recorded proportion of relaxed planning
steps is:

| Scenario | Relaxed steps |
|---|---:|
| Non-reactive | 57% |
| Reactive | 60% |

The adaptive mechanism is therefore active
during a substantial proportion of planning
steps.

The strongest supported result is the recovery
of mission progress relative to B3L in the
non-reactive encounter scenario.

However, the experiments also establish
important limitations:

- B4 does not recover the full mission
  performance of nominal MPPI.
- The reactive-scenario improvement over B3L
  is statistically inconclusive.
- Contact reductions are not statistically
  established.
- Successful matched missions take longer
  than with nominal MPPI.

The final benchmark evaluates the combined
adaptive configuration.

It does not independently isolate the
contributions of margin relaxation and
agent-relevance gating.

B4 should therefore be interpreted as an
experimental mechanism for managing planner
conservatism rather than a universally
superior navigation strategy.

---

## 8. Interaction with Surrounding Agents

![Agent disruption evaluation](../results/figures/fig6_disruption.png)

### 8.1. Reactive-Agent Disruption

| Metric | B1 | B3L | B4 |
|---|---:|---:|---:|
| Agent slowing (agent-s) | 5.60 | 3.37 | 3.62 |
| Forced avoidance (m) | 7.70 | 6.74 | 6.30 |
| Integrated path deviation (m-s) | 3.62 | 5.14 | 5.43 |
| Maximum deviation (m) | 0.41 | 0.53 | 0.52 |

The disruption metrics reveal different
interaction patterns across planner variants.

Nominal MPPI exhibits greater observed
agent slowing and forced avoidance.

The uncertainty-aware planners exhibit
greater observed path deviation.

These results illustrate that different
interaction metrics need not favour the
same navigation strategy.

The observed B4 differences are not
statistically established after multiple
comparison correction.

Consequently, the adaptive planner cannot
be claimed to reduce overall agent disruption.

### 8.2. Non-Reactive Control

The non-reactive scenario produces zero
recorded agent slowing and integrated
path deviation across planner variants.

Forced avoidance measurements are also
approximately zero.

This provides a useful negative-control
check for selected disruption metrics.

However, differences in personal-space
intrusion remain observable.

B3L reduces personal-space intrusion
relative to B1 by an average of 2.33 seconds.

The Holm-adjusted p-value is 0.005.

### 8.3. Metric Interpretation

The disruption analysis extends evaluation
beyond robot-centric performance.

Nevertheless, the metrics are accumulated
over complete experimental runs.

Differences in mission duration and the
number of encountered agents may influence
the measured disruption.

Future evaluation should investigate
exposure-normalized interaction metrics
alongside whole-mission measurements.

---

## 9. Summary of Research Findings

| Research question | Principal finding | Evidence assessment |
|---|---|---|
| RQ1: Environmental disturbances | Rain degrades navigation and interacts with localisation errors | Supported within the factorial study |
| RQ2: Prediction uncertainty | Conformal calibration improves the empirical coverage-radius trade-off | Supported by descriptive calibration evidence |
| RQ3: Mapping uncertainty | Calibration produces modest improvement but remains below target | Partial improvement |
| RQ4: Safety-progress trade-off | Conservative planning improves selected separation metrics but reduces mission progress | Supported for selected outcomes |
| RQ5: Adaptive planning | B4 partially recovers progress relative to B3L | Supported in non-reactive encounters; inconclusive in reactive encounters |
| RQ6: Agent interaction | Planner and agent behaviour influence disruption patterns | Mixed evidence |

The results do not identify a single planner
that dominates every evaluated outcome.

Instead, the findings demonstrate the
importance of evaluating uncertainty-aware
navigation across multiple performance
dimensions.

---

## 10. Limitations and Threats to Validity

### 10.1. Internal Validity

The interpretation of experimental effects
is limited by:

- Coupled weather-related sensing and
  mobility disturbances.
- Combined evaluation of the B4 adaptive
  mechanisms.
- Differences in realized reactive-agent
  trajectories across planner variants.
- Conditional completion-time comparisons.

### 10.2. Statistical Validity

The statistical evidence is limited by:

- Rare contact events.
- Temporally correlated prediction observations.
- Small eligible completion-time subsets.
- Multiple evaluated performance outcomes.
- Missing original b1 run-level data.

Failure to establish statistical significance
does not demonstrate equivalence between
planner variants.

### 10.3. External Validity

The experimental findings are conditional
on the simulated environment, robot model,
sensor approximations and agent behaviours.

Physical robot validation and evaluation
against external navigation frameworks
have not been conducted.

The results should not be generalized
directly to real-world autonomous systems.

### 10.4. Measurement Validity

The at-fault contact metric is based on
a motion-dependent attribution heuristic.

Agent-disruption metrics depend on the
implemented intended-motion reference.

Prediction coverage depends on the
availability of evaluable predictions.

These measurements provide useful experimental
indicators but do not fully characterize
real-world navigation safety or social
acceptability.

---

## 11. Future Research Directions

The findings motivate several extensions.

| Identified limitation | Potential research direction |
|---|---|
| Localisation-dependent map errors | Joint localisation and mapping uncertainty propagation |
| Terrain-induced prediction mismatch | Slip-aware predictive robot dynamics |
| Short-horizon overconservatism | Horizon-dependent calibration refinement |
| Restricted mission progress | Risk-sensitive adaptive planning |
| Simplified agent prediction | Interaction-aware motion prediction |
| Uncertain safety improvements | Larger and more diverse encounter evaluations |
| Mission-dependent disruption | Exposure-normalized interaction metrics |
| Simulation-only evaluation | Physical robot validation and simulation-to-real assessment |

These directions represent future research
opportunities rather than capabilities
established by the current implementation.

---

## 12. Conclusion

DUPE-Sim establishes an integrated simulation
and benchmarking framework for investigating
uncertainty-aware autonomous ground navigation.

The experimental results demonstrate that
environmental disturbances can substantially
degrade navigation performance and amplify
localisation-dependent mapping uncertainty.

Adaptive conformal calibration achieves a
favourable empirical prediction coverage-radius
trade-off relative to the evaluated
covariance-based alternatives.

However, improved uncertainty calibration
does not necessarily translate into improved
mission-level navigation performance.

Conservative uncertainty-aware planning
reduces mission completion, while adaptive
margin relaxation and agent-relevance gating
partially recover progress under selected
experimental conditions.

The results highlight the importance of
jointly evaluating prediction reliability,
navigation efficiency, safety-related behaviour
and interactions with surrounding agents.

The principal contribution of DUPE-Sim is
therefore both methodological and experimental:
an integrated framework for investigating
these relationships and controlled evidence
of the trade-offs that arise within
uncertainty-aware autonomous navigation.

---

## Related Documentation

- [Research objectives](RESEARCH.md)
- [Technical methodology](METHODOLOGY.md)
- [Experimental methodology](EXPERIMENTS.md)
- [Final results overview](../results/README.md)
- [Statistical report](../results/report.md)
- [Run-level dataset](../results/results.csv)
