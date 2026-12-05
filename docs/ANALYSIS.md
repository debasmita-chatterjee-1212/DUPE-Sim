# Analysis: statistics and figures (`bench_analysis.py`)

> [!NOTE]
> This document describes an earlier stage of the
> experimental analysis, including the b2 planner benchmark.
> For the consolidated experimental methodology and final
> b5 evaluation, refer to [EXPERIMENTS.md](EXPERIMENTS.md)
> and the [final statistical report](../results/report.md).


```bash
ros2 run dupe_sim_evaluation bench_analysis.py          # reads bench/b1 and bench/b2
```

Writes `~/dupe_sim_logs/bench/analysis/`: `report.md` (all tables), `effects_localisation.csv`,
`effects_planners.csv` and `fig1`-`fig5` as PNG and PDF (PDF for the paper). No simulation.

## Design

**Localisation study** (b1, planner B1, 2 x 2 x 2 factorial: weather x localisation x agents,
5 seeds per cell). Effects are computed from cell means, so unequal cell sizes don't bias
them:
- main effects: rain - dry, wio - truth, agents - none;
- interaction weather x localisation = (rain: wio - truth) - (dry: wio - truth), plus the
  simple localisation effect separately in dry and in rain;
- 95 % bootstrap CIs (runs resampled within each cell) and a bootstrap two-sided p.

Outcomes: goals reached, full success, drift, map 2sig.

**Planner study** (b2, own localisation, core v2). Runs are paired by scenario x seed (same
terrain, weather onset and agent motion), and the comparisons are B2/B3/B3L vs B1, B3 and B3L vs
B2, and B3L vs B3. Each reports the mean paired difference, a 95 % paired-bootstrap CI and a
sign-flip permutation p (20 000 permutations), Holm-corrected over the six comparisons within
each outcome.

Outcomes:
- goals reached;
- at-fault contacts and contact events (agent scenarios);
- minimum clearance;
- time to all goals (pairs where both reached every goal).

Contacts are rare, so with few differing pairs the bootstrap CI is unreliable; judge them by the
permutation p and the raw counts.

**Calibration:**
- prediction coverage and mean radius per horizon, pooled over all b2 agent runs (robot-relative);
- map 2sig raw vs calibrated by weather, with the paired gain.

## Figures

Colour follows the method in every figure (validated palette): B1 / raw grey, covariance (B2)
blue, conformal (B3, calibrated map) orange, B3L aqua; covariance + process noise is black and
dashed. Markers repeat the identity, so colour is never the only cue, and every figure has a
legend. Titles are descriptive, so the figures stay correct whatever the data show.

| figure | content |
| --- | --- |
| fig1 | localisation x weather: goals reached and map 2sig (interaction plot) |
| fig2 | prediction radii: coverage vs horizon (95 % target) and mean radius (log) with the radius actually needed |
| fig3 | map 2sig, raw vs calibrated, dry vs rain |
| fig4 | safety vs time: at-fault contacts per agent run vs time to all goals (agents, dry) |
| fig5 | goals reached per planner and scenario, every run shown |
