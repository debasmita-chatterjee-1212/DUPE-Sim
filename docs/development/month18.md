# Month 18: encounter benchmark (b3)

Why: in b2, contacts were too rare (about 0.3 per agent run, 10 agent runs per planner) to compare
the planners' safety. b3 is built for many close interactions per run.

Scenario `enc_dry` (dupe_sim_gazebo/scenarios/enc_dry.yaml):
- 8 agents confined to |x|, |y| <= 9 m around the start (new scenario key `agent_bounds`,
  passed to the plugin's `<bounds>`; agents reflect off the edge);
- 3 non-reactive random walkers (1.0 / 1.0 / 0.8 m/s, heading +-40 deg every second),
  3 crossing pedestrians, 2 vehicles (a perimeter loop and a back-and-forth lane);
- 3 goals across the zone (~37 m), 150 s; dry ground, no mud region, no rain.

Each seed changes the walkers' paths (seed x 1000 + scenario seed) and every agent's speed
(x U(0.9, 1.1)).

Benchmark `b3`: B1, B2, B3, B3L (MPPI core v2), own localisation, seeds 1-20 = 80 runs (~3 h).

```bash
ros2 run dupe_sim_evaluation bench_run.py b3 --dry-run
ros2 run dupe_sim_evaluation bench_run.py b3
ros2 run dupe_sim_evaluation bench_summary.py b3
ros2 run dupe_sim_evaluation contact_check.py b3
ros2 run dupe_sim_evaluation bench_analysis.py --plan b3     # -> bench/analysis_b3/
```

Primary outcome: at-fault contacts per run (robot closing > 0.1 m/s at contact), paired by
seed, sign-flip permutation test, Holm over the six planner pairs. Secondary: all contact
events, minimum clearance, goals, time to all goals, prediction coverage in a crowd.
`bench_analysis.py` now works for any agent scenario: agent runs = agents != none; timing =
dry runs with agents.
