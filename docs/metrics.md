# What the report means

`report.html` turns a mission's runs into the errors a **new run** of the same mission should
be expected to show. Every card answers one question, gives a typical value and a 95 % bound,
and plots every run as a dot so you can see the spread and the outliers. The worst run is
named, and every run can be replayed.

All errors are measured against the simulator's **ground truth** (the true robot pose, the
true terrain, the true agents), which a real robot never has. The robot itself only uses its
own sensors.

---

## How the 95 % bound works

For a quantity measured once per run (e.g. the largest position error in a run), sort the N
runs' values and take the ⌈0.95 (N + 1)⌉-th smallest. If the runs are independent and a new
run comes from the same mission, **the new run's value is at or below this bound with at
least 95 % probability**. This holds whatever the distribution looks like: no normality, no
fitted model (it is a split-conformal bound).

- It needs **N ≥ 19**. With fewer runs the card shows the typical value and says so.
- With N = 19 or 20 the bound is the worst run. With 40 runs it is the second-worst, so more
  runs give a tighter, less outlier-driven bound.
- Lower bounds (closest approach) work the same way from the other end.

The success rate uses a **Wilson 95 % interval** (correct for small N and for 0 % or
100 %). Contact counts use a **Poisson 95 % upper limit**: with 0 contacts in 20 runs, the
rate could still be as high as 0.15 per run.

"Typical" is the median over the runs.

---

## The cards

### Mission completed
How many runs reached all goals in order (or completed the whole path) within the time
limit. A goal is reached when the true robot centre comes within 0.75 m of it. A path is
completed when the robot ends within 0.75 m of its end after covering ≥ 95 % of its length.

### Time to complete
Over the runs that completed: the typical time, and the time 95 % of completing runs stay
within.

### Distance from the path (path missions)
At each moment, the true robot's distance from the path. The progress along the path is
tracked so that a loop or crossing never jumps ahead. Per run, the card takes the **largest**
distance and also reports the run's average. This is how much free width the path needs.

### Detour from the route (goal missions)
At each moment, the true robot's distance from the straight route start → goal 1 → goal 2 → …
Per run, the largest value. Detours mostly come from making way for people and vehicles,
and from going around slopes. Leave at least this much free space beside the route.

### Robot's own position error
The distance between where the robot thinks it is (its onboard localisation) and where it
really is, in metres. Per run, the largest value. This drifts with wheel slip, so it grows
on wet or muddy ground and on slopes. With `localization: perfect` it is zero by design.

### Terrain map error
The height error of the elevation map the robot builds, as RMS (cm) over the cells within
10 m of the robot (the part a planner uses). Heights are measured *relative to the robot*,
because a robot without GPS cannot know its absolute height, but horizontal drift still
counts. This error grows when the robot's pose drifts: a map built from a wrong pose
places the hills in the wrong spot.

### Contacts with people or vehicles
Any overlap between the robot's footprint and an agent's body (exact shapes, not circles),
counted as events.
- **Caused by the robot** means it was moving towards the agent faster than 0.1 m/s just
  before the contact. Contacts where only the agent closed in, e.g. a vehicle that ignores
  the robot running into it while it waits, are counted but not blamed.
- **Closest approach**: the smallest gap between the robot and any agent in a run (negative
  = overlap). The bound is a lower bound: 95 % of runs keep at least this gap.

### Disruption to people (reactive agents)
Reactive pedestrians step aside or stop for the robot, so the robot rarely touches them, but
they pay for it. Each agent logs the motion it *intended* (where it would have walked without
the robot), so the cost is measured exactly:
- **Avoidance (m)**: total metres of forced change in the agents' motion (sidestepping
  and slowing together) while the robot was within 4.5 m.
- **Walking time lost (s)**: agent-seconds lost to slowing down, where 1 s = one person
  standing still for one second.

---

## Which numbers to trust, and limits

- **Simulation, not reality.** The bounds hold for the simulated mission. The sensor models,
  slip calibration and agent behaviour are approximations, so treat the report as the
  expected errors *before* real-world effects, and validate on hardware before relying on it.
- **Same mission only.** A bound says nothing about a different terrain, crowd or planner.
  Change the mission and rerun.
- **The runs differ by sensor noise and timing.** The agent layout is fixed by
  `agents.seed`. To include different layouts in the bound, make several missions with
  different seeds.
- **More runs, steadier bounds.** 20 runs give a valid bound that is still sensitive to one
  bad run. Use 40+ for numbers you will publish.
- **Tracker calibration.** The planner's prediction zones are calibrated to cover ≥ 95 % of
  real agent positions (measured 95–97 % on 11.7 million predictions). This calibration was
  done on the default robot and sensors.

## Raw data

Each run's logs (true pose, estimated pose, map snapshots, tracks, predictions, plans) are in
`dupe_sim_logs/bench/mission_<name>/runs/`, and the per-run numbers are in `results.csv` in
the same folder. The report's column names map to `results.csv` as follows:

| report | results.csv |
|---|---|
| completed / time | `success`, `t_done` |
| distance from the path | `path_xte_max`, `path_xte_mean`, `path_done_pct` |
| detour from the route | `route_dev_max`, `route_dev_mean` |
| position error | `pose_err_max` |
| map error | `map_rel_rmse` (in m; the report shows cm) |
| contacts | `contact_events`, `contact_atfault`, `clearance` |
| disruption | `disrupt_deflect_m`, `disrupt_slow_s`, `disrupt_intrude_s` |
