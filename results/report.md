# DUPE-Sim analysis

**Reporting notes:** Values are retained from the supplied analysis; p-values displayed as 0.000 are reported as <0.001 at the original display precision. Zero observed contacts do not establish zero risk. At-fault contacts use a kinematic attribution heuristic (robot moving toward the agent at >0.1 m/s at contact). Completion times are conditional on successful completion and may have fewer observations than the success indicator. Prediction observations are correlated. Whole-mission disruption depends on exposure duration. Rain calibration data are unavailable in the final planner study. The supplied CSV contains B5 only; B1 summaries are retained in this report.

Localisation study: `b1` (planner B1). Planner study: `b5` (own localisation, paired by scenario x seed). 95 % bootstrap CIs (5000 resamples); p: bootstrap (factorial) or sign-flip permutation (paired), Holm-corrected within each outcome for the planner comparisons. For rare counts (contacts) the bootstrap CI is unreliable when few pairs differ: judge those by the permutation p and the raw counts.

## Localisation study (factorial: weather x localisation x agents)

40 runs.

| cell | n | goals /4 | full success | drift % | map 2sig % |
| --- | --- | --- | --- | --- | --- |
| dry, truth | 10 | 4.00 [4.00, 4.00] | 100 % | 0.1 [0.1, 0.1] | 99 [99, 99] |
| dry, wio | 10 | 4.00 [4.00, 4.00] | 100 % | 0.2 [0.1, 0.2] | 93 [91, 95] |
| rain, truth | 10 | 3.10 [2.80, 3.40] | 20 % | 0.0 [0.0, 0.0] | 96 [95, 96] |
| rain, wio | 10 | 3.00 [2.70, 3.30] | 10 % | 5.5 [3.5, 8.1] | 38 [35, 42] |

**goals reached**

| effect | estimate | 95 % CI | p (bootstrap) |
| --- | --- | --- | --- |
| weather (rain - dry) | -0.95 | [-1.15, -0.75] | <0.001 |
| localisation (wio - truth) | -0.05 | [-0.25, 0.15] | 0.788 |
| agents (mixed - none) | 0.15 | [-0.05, 0.35] | 0.196 |
| weather x localisation | -0.10 | [-0.50, 0.30] | 0.766 |
| localisation effect in dry | 0.00 | [0.00, 0.00] | 1.000 |
| localisation effect in rain | -0.10 | [-0.50, 0.30] | 0.766 |

**full success (0/1)**

| effect | estimate | 95 % CI | p (bootstrap) |
| --- | --- | --- | --- |
| weather (rain - dry) | -0.85 | [-1.00, -0.70] | <0.001 |
| localisation (wio - truth) | -0.05 | [-0.20, 0.10] | 0.702 |
| agents (mixed - none) | 0.05 | [-0.10, 0.20] | 0.702 |
| weather x localisation | -0.10 | [-0.40, 0.20] | 0.702 |
| localisation effect in dry | 0.00 | [0.00, 0.00] | 1.000 |
| localisation effect in rain | -0.10 | [-0.40, 0.20] | 0.702 |

**drift %**

| effect | estimate | 95 % CI | p (bootstrap) |
| --- | --- | --- | --- |
| weather (rain - dry) | 2.62 | [1.70, 3.77] | <0.001 |
| localisation (wio - truth) | 2.77 | [1.86, 3.92] | <0.001 |
| agents (mixed - none) | -0.92 | [-2.10, -0.00] | 0.049 |
| weather x localisation | 5.37 | [3.54, 7.67] | <0.001 |
| localisation effect in dry | 0.09 | [0.05, 0.12] | <0.001 |
| localisation effect in rain | 5.46 | [3.63, 7.75] | <0.001 |

**map 2sig %**

| effect | estimate | 95 % CI | p (bootstrap) |
| --- | --- | --- | --- |
| weather (rain - dry) | -29.18 | [-31.09, -27.12] | <0.001 |
| localisation (wio - truth) | -31.74 | [-33.67, -29.66] | <0.001 |
| agents (mixed - none) | -0.07 | [-2.17, 1.81] | 0.996 |
| weather x localisation | -52.18 | [-55.87, -48.06] | <0.001 |
| localisation effect in dry | -5.65 | [-7.48, -4.00] | <0.001 |
| localisation effect in rain | -57.83 | [-61.14, -54.07] | <0.001 |

## Planner study (paired by scenario x seed)

240 runs.

### enc_dry

| planner | goals | full | at-fault contacts / agent run | contacts / agent run | time, dry with agents (s) | relaxed steps |
| --- | --- | --- | --- | --- | --- | --- |
| B1 | 2.67 [2.52, 2.83] | 68 % | 0.30 [0.15, 0.47] | 1.32 | 106 [101, 113] (n=27) | - |
| B3L | 1.90 [1.70, 2.10] | 15 % | 0.25 [0.05, 0.50] | 0.75 | 134 [126, 143] (n=6) | - |
| B4 | 2.35 [2.15, 2.52] | 42 % | 0.12 [0.03, 0.23] | 0.85 | 136 [131, 139] (n=16) | 57 % |

Disruption of the agents by the robot (per agent run, whole mission; disruption.py):

| planner | agent-seconds lost to slowing | avoidance forced (m) | path deviation (m x s) | max deviation (m) | personal-space time (s) |
| --- | --- | --- | --- | --- | --- |
| B1 | 0.00 [0.00, 0.00] | 0.01 [0.01, 0.02] | 0.00 [0.00, 0.00] | 0.00 [0.00, 0.00] | 5.45 [4.22, 6.78] |
| B3L | 0.00 [0.00, 0.00] | 0.01 [0.01, 0.02] | 0.00 [0.00, 0.00] | 0.00 [0.00, 0.00] | 3.13 [2.26, 4.09] |
| B4 | 0.00 [0.00, 0.00] | 0.01 [0.00, 0.01] | 0.00 [0.00, 0.00] | 0.00 [0.00, 0.00] | 3.86 [3.01, 4.79] |

**goals reached** (difference = first - second)

| comparison | pairs | mean diff | 95 % CI | p | p (Holm) |
| --- | --- | --- | --- | --- | --- |
| B3L - B1 | 40 | -0.78 | [-1.05, -0.53] | <0.001 | <0.001 |
| B4 - B1 | 40 | -0.33 | [-0.55, -0.10] | 0.014 | 0.014 |
| B4 - B3L | 40 | 0.45 | [0.17, 0.75] | 0.007 | 0.013 |

**at-fault contacts per run** (difference = first - second)

| comparison | pairs | mean diff | 95 % CI | p | p (Holm) |
| --- | --- | --- | --- | --- | --- |
| B3L - B1 | 40 | -0.05 | [-0.33, 0.28] | 0.881 | 1.000 |
| B4 - B1 | 40 | -0.17 | [-0.40, 0.03] | 0.193 | 0.579 |
| B4 - B3L | 40 | -0.12 | [-0.40, 0.10] | 0.507 | 1.000 |

**contact events per run** (difference = first - second)

| comparison | pairs | mean diff | 95 % CI | p | p (Holm) |
| --- | --- | --- | --- | --- | --- |
| B3L - B1 | 40 | -0.57 | [-1.10, -0.03] | 0.061 | 0.182 |
| B4 - B1 | 40 | -0.47 | [-1.05, 0.07] | 0.127 | 0.254 |
| B4 - B3L | 40 | 0.10 | [-0.40, 0.55] | 0.759 | 0.759 |

**min clearance to agents (m)** (difference = first - second)

| comparison | pairs | mean diff | 95 % CI | p | p (Holm) |
| --- | --- | --- | --- | --- | --- |
| B3L - B1 | 40 | 0.17 | [0.05, 0.29] | 0.009 | 0.027 |
| B4 - B1 | 40 | 0.04 | [-0.12, 0.19] | 0.630 | 0.630 |
| B4 - B3L | 40 | -0.13 | [-0.25, -0.01] | 0.052 | 0.103 |

**time to all goals (s)** (difference = first - second)

| comparison | pairs | mean diff | 95 % CI | p | p (Holm) |
| --- | --- | --- | --- | --- | --- |
| B3L - B1 | 4 | 31.23 | [16.43, 47.62] | 0.126 | 0.252 |
| B4 - B1 | 12 | 28.24 | [19.68, 36.23] | 0.001 | 0.002 |
| B4 - B3L | 2 | -6.65 | [-20.60, 7.30] | 1.000 | 1.000 |

**agent-seconds lost to slowing per run** (difference = first - second)

| comparison | pairs | mean diff | 95 % CI | p | p (Holm) |
| --- | --- | --- | --- | --- | --- |
| B3L - B1 | 40 | 0.00 | [0.00, 0.00] | 1.000 | 1.000 |
| B4 - B1 | 40 | 0.00 | [0.00, 0.00] | 1.000 | 1.000 |
| B4 - B3L | 40 | 0.00 | [0.00, 0.00] | 1.000 | 1.000 |

**avoidance forced on agents (m) per run** (difference = first - second)

| comparison | pairs | mean diff | 95 % CI | p | p (Holm) |
| --- | --- | --- | --- | --- | --- |
| B3L - B1 | 40 | -0.00 | [-0.01, 0.01] | 0.880 | 0.952 |
| B4 - B1 | 40 | -0.00 | [-0.01, 0.00] | 0.337 | 0.952 |
| B4 - B3L | 40 | -0.00 | [-0.01, 0.00] | 0.317 | 0.952 |

**path deviation (m x s) per run** (difference = first - second)

| comparison | pairs | mean diff | 95 % CI | p | p (Holm) |
| --- | --- | --- | --- | --- | --- |
| B3L - B1 | 40 | 0.00 | [0.00, 0.00] | 1.000 | 1.000 |
| B4 - B1 | 40 | 0.00 | [0.00, 0.00] | 1.000 | 1.000 |
| B4 - B3L | 40 | 0.00 | [0.00, 0.00] | 1.000 | 1.000 |

**personal-space time (s) per run** (difference = first - second)

| comparison | pairs | mean diff | 95 % CI | p | p (Holm) |
| --- | --- | --- | --- | --- | --- |
| B3L - B1 | 40 | -2.33 | [-3.73, -1.00] | 0.002 | 0.005 |
| B4 - B1 | 40 | -1.59 | [-3.21, 0.01] | 0.059 | 0.118 |
| B4 - B3L | 40 | 0.74 | [-0.38, 1.83] | 0.214 | 0.214 |

### enc_react

| planner | goals | full | at-fault contacts / agent run | contacts / agent run | time, dry with agents (s) | relaxed steps |
| --- | --- | --- | --- | --- | --- | --- |
| B1 | 2.80 [2.67, 2.92] | 80 % | 0.00 [0.00, 0.00] | 0.00 | 107 [100, 114] (n=32) | - |
| B3L | 1.85 [1.68, 2.05] | 12 % | 0.00 [0.00, 0.00] | 0.00 | 130 [116, 143] (n=5) | - |
| B4 | 2.10 [1.88, 2.33] | 28 % | 0.00 [0.00, 0.00] | 0.00 | 129 [118, 138] (n=9) | 60 % |

Disruption of the agents by the robot (per agent run, whole mission; disruption.py):

| planner | agent-seconds lost to slowing | avoidance forced (m) | path deviation (m x s) | max deviation (m) | personal-space time (s) |
| --- | --- | --- | --- | --- | --- |
| B1 | 5.60 [2.13, 10.53] | 7.70 [4.62, 11.96] | 3.62 [2.49, 4.93] | 0.41 [0.34, 0.49] | 0.02 [0.00, 0.05] |
| B3L | 3.37 [1.87, 5.95] | 6.74 [4.63, 9.44] | 5.14 [3.44, 7.05] | 0.53 [0.40, 0.67] | 0.00 [0.00, 0.00] |
| B4 | 3.62 [2.42, 5.04] | 6.30 [4.96, 7.83] | 5.43 [3.84, 7.32] | 0.52 [0.43, 0.62] | 0.02 [0.00, 0.07] |

**goals reached** (difference = first - second)

| comparison | pairs | mean diff | 95 % CI | p | p (Holm) |
| --- | --- | --- | --- | --- | --- |
| B3L - B1 | 40 | -0.95 | [-1.15, -0.75] | <0.001 | <0.001 |
| B4 - B1 | 40 | -0.70 | [-0.93, -0.45] | <0.001 | <0.001 |
| B4 - B3L | 40 | 0.25 | [-0.03, 0.53] | 0.114 | 0.114 |

**at-fault contacts per run** (difference = first - second)

| comparison | pairs | mean diff | 95 % CI | p | p (Holm) |
| --- | --- | --- | --- | --- | --- |
| B3L - B1 | 40 | 0.00 | [0.00, 0.00] | 1.000 | 1.000 |
| B4 - B1 | 40 | 0.00 | [0.00, 0.00] | 1.000 | 1.000 |
| B4 - B3L | 40 | 0.00 | [0.00, 0.00] | 1.000 | 1.000 |

**contact events per run** (difference = first - second)

| comparison | pairs | mean diff | 95 % CI | p | p (Holm) |
| --- | --- | --- | --- | --- | --- |
| B3L - B1 | 40 | 0.00 | [0.00, 0.00] | 1.000 | 1.000 |
| B4 - B1 | 40 | 0.00 | [0.00, 0.00] | 1.000 | 1.000 |
| B4 - B3L | 40 | 0.00 | [0.00, 0.00] | 1.000 | 1.000 |

**min clearance to agents (m)** (difference = first - second)

| comparison | pairs | mean diff | 95 % CI | p | p (Holm) |
| --- | --- | --- | --- | --- | --- |
| B3L - B1 | 40 | 0.05 | [-0.04, 0.14] | 0.295 | 0.661 |
| B4 - B1 | 40 | -0.01 | [-0.10, 0.09] | 0.861 | 0.861 |
| B4 - B3L | 40 | -0.06 | [-0.16, 0.03] | 0.220 | 0.661 |

**time to all goals (s)** (difference = first - second)

| comparison | pairs | mean diff | 95 % CI | p | p (Holm) |
| --- | --- | --- | --- | --- | --- |
| B3L - B1 | 5 | 21.95 | [-6.85, 46.33] | 0.248 | 0.248 |
| B4 - B1 | 7 | 41.30 | [26.70, 53.58] | 0.017 | 0.034 |

**agent-seconds lost to slowing per run** (difference = first - second)

| comparison | pairs | mean diff | 95 % CI | p | p (Holm) |
| --- | --- | --- | --- | --- | --- |
| B3L - B1 | 40 | -2.23 | [-7.39, 2.31] | 0.359 | 1.000 |
| B4 - B1 | 40 | -1.99 | [-7.04, 1.90] | 0.466 | 1.000 |
| B4 - B3L | 40 | 0.24 | [-2.46, 2.46] | 0.885 | 1.000 |

**avoidance forced on agents (m) per run** (difference = first - second)

| comparison | pairs | mean diff | 95 % CI | p | p (Holm) |
| --- | --- | --- | --- | --- | --- |
| B3L - B1 | 40 | -0.96 | [-5.68, 3.21] | 0.725 | 1.000 |
| B4 - B1 | 40 | -1.40 | [-6.00, 2.18] | 0.537 | 1.000 |
| B4 - B3L | 40 | -0.44 | [-3.44, 1.95] | 0.771 | 1.000 |

**path deviation (m x s) per run** (difference = first - second)

| comparison | pairs | mean diff | 95 % CI | p | p (Holm) |
| --- | --- | --- | --- | --- | --- |
| B3L - B1 | 40 | 1.52 | [-0.31, 3.53] | 0.130 | 0.261 |
| B4 - B1 | 40 | 1.81 | [0.14, 3.54] | 0.041 | 0.124 |
| B4 - B3L | 40 | 0.29 | [-1.81, 2.34] | 0.784 | 0.784 |

**personal-space time (s) per run** (difference = first - second)

| comparison | pairs | mean diff | 95 % CI | p | p (Holm) |
| --- | --- | --- | --- | --- | --- |
| B3L - B1 | 40 | -0.02 | [-0.05, 0.00] | 1.000 | 1.000 |
| B4 - B1 | 40 | 0.01 | [-0.05, 0.07] | 1.000 | 1.000 |
| B4 - B3L | 40 | 0.02 | [0.00, 0.07] | 1.000 | 1.000 |

## Calibration

Agent prediction radii vs true positions (robot-relative), 11,719,694 predictions:

| horizon (s) | covariance | cov. + process noise | conformal | radius cov / cov+q / conf (m) | true 95 % error (m) |
| --- | --- | --- | --- | --- | --- |
| 0.1 | 76 % | 76 % | 100 % | 0.29 / 0.29 / 0.79 | 0.42 |
| 0.5 | 89 % | 93 % | 99 % | 0.50 / 0.59 / 1.02 | 0.64 |
| 1.0 | 87 % | 98 % | 97 % | 0.79 / 1.47 / 1.51 | 1.13 |
| 1.5 | 85 % | 100 % | 96 % | 1.09 / 2.97 / 2.13 | 1.71 |
| 2.0 | 82 % | 100 % | 95 % | 1.39 / 5.10 / 2.81 | 2.35 |
| 2.5 | 79 % | 100 % | 95 % | 1.69 / 7.85 / 3.49 | 3.04 |
| all | 83 % | 95 % | 97 % | 0.95 / 3.03 / 1.95 | |

| weather | map 2sig raw | map 2sig calibrated | gain (paired) |
| --- | --- | --- | --- |
| dry | 77 [76, 78] % | 78 [77, 79] % | +1.4 [1.1, 1.8] |
| rain | Not available | Not available | Not available |

## Figures

![fig1_localisation_weather](figures/fig1_localisation_weather.png)
![fig2_prediction_coverage](figures/fig2_prediction_coverage.png)
![fig3_map_calibration](figures/fig3_map_calibration.png)
![fig4_safety_vs_time_enc_dry](figures/fig4_safety_vs_time_enc_dry.png)
![fig4_safety_vs_time_enc_react](figures/fig4_safety_vs_time_enc_react.png)
![fig5_goals_by_planner](figures/fig5_goals_by_planner.png)
![fig6_disruption](figures/fig6_disruption.png)
