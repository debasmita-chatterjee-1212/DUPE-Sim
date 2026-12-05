# Experimental Results

This directory records the completed DUPE-Sim localisation (b1) and planner (b5) studies. See the [full statistical report](report.md) for confidence intervals, paired comparisons and calibration results.

## Evidence and provenance

- [results.csv](results.csv): original B5 run-level data, 240 records, 58 fields, 40 seeds per planner and scenario. All records have status `ok` (execution status, not mission success).
- [report.md](report.md): supplied B1 (40 runs) and B5 statistical summaries, with reporting clarifications and corrected figure links. B1 run-level data and prediction-level logs are not included in this package.
- [figures/](figures/): seven original analysis figures, retained unchanged.

## Principal findings

- B1: rain reduced mission completion even with oracle localisation; map coverage fell to 38% with onboard localisation in rain, versus 96% with oracle pose.
- Agent prediction: pooled empirical coverage was 97% for conformal calibration versus 95% for covariance plus process noise, with mean radii of 1.95 m versus 3.03 m. Prediction observations are correlated and do not constitute independent trials or safety guarantees.
- B5: B4 recovered 0.45 goals on average relative to B3L in non-reactive encounters (Holm-adjusted p = 0.013), but remained below nominal B1. Observed at-fault contacts fell from 12 (B1) to 5 (B4); the difference was not statistically significant after correction.
- Reactive encounters: no contacts were observed for any planner. Nominal B1 achieved the highest mission completion.
- Map calibration: dry coverage improved by 1.4 percentage points but remained below the 95% target. No rain comparison is available for this calibration analysis.

## Figures

| Figure | Subject |
|---|---|
| [1](figures/fig1_localisation_weather.png) | B1 localisation and weather |
| [2](figures/fig2_prediction_coverage.png) | Pooled agent prediction coverage and radius |
| [3](figures/fig3_map_calibration.png) | Map uncertainty calibration |
| [4a](figures/fig4_safety_vs_time_enc_dry.png) | Non-reactive encounters: contacts and completion time |
| [4b](figures/fig4_safety_vs_time_enc_react.png) | Reactive encounters: contacts and completion time |
| [5](figures/fig5_goals_by_planner.png) | Goals reached by planner |
| [6](figures/fig6_disruption.png) | Agent disruption metrics |

## Interpretation limits

These are simulation results, not physical robot validation. Completion times are conditional on success; contact attribution is heuristic. Zero observed contacts do not establish zero risk. The report preserves the original analysis rather than recomputing statistical tests.
