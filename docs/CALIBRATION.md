# DUPE-Sim slip calibration (2026-11-29)

Gazebo Harmonic, DART physics, WheelSlip system, differential-drive UGV (12.5 kg,
wheel radius 0.1 m, track 0.5 m, frictionless rear caster, `wheel_normal_force` = 42 N).
Raw data: `docs/calibration_longitudinal.csv`, `docs/calibration_lateral.csv`.

## Result

Both longitudinal and lateral slip follow

    slip = 1.46 * c * sin(slope)

where c is the WheelSlip compliance. The factor is physical: each drive wheel carries half
the weight component along the slope (12.5 kg * 9.81 / 2 = 61 N * sin(slope)), and WheelSlip
divides by the configured wheel load of 42 N: 61 / 42 = 1.46.

## Longitudinal (ramp climb, 0.4 m/s)

| slope | c = 0.25 | 0.5 | 1 | 2 |
| --- | --- | --- | --- | --- |
| 5°  | 0.032 | 0.064 | 0.127 | 0.254 |
| 10° | 0.063 | 0.127 | 0.253 | 0.506 |
| 15° | 0.094 | 0.189 | 0.377 | 0.755 |

0° gives 0.000 at every c (see limitations). 20°: the robot cannot mount the ramp's sharp
edge (approach angle between 15° and 20°), independent of c.

## Lateral (side-slope traverse, 0.4 m/s, longitudinal c = 0)

Lateral slip ratio = |tan(crab angle)|, where the measurement is clean:

| slope | c = 0.25 | 0.5 | 1 | 2 |
| --- | --- | --- | --- | --- |
| 10° | 0.062 | 0.123 | (yaw, see below) | 0.565 |
| 15° | 0.090 | 0.182 | 0.389 | 0.768 |

Prediction 1.46 * c * sin(15°) = 0.094 / 0.189 / 0.378 / 0.756: match within 3%.

**Yaw on side slopes.** The scenario holds no heading, and the robot rotates: up to 41° of
heading drift per 16 m. At 10–15° it mostly turns uphill (lateral resistance only at the drive
wheels, about 9 cm ahead of the centre of mass, so the rear swings downhill); at 5° it turns
slightly downhill and barely crabs. The direction of rotation is sensitive (10°, c = 1 turned
the other way). A clean lateral table needs a heading-holding driver; to be re-measured when
closed-loop control exists (Weeks 10–12).

## Terrain classes used in the scenarios

c = target slip at 10° / (1.46 * sin 10°) = target / 0.253

| class | dry slip @10° | wet slip @10° | c dry | c wet |
| --- | --- | --- | --- | --- |
| gravel | 2% | 8% | 0.08 | 0.32 |
| grass | 5% | 25% | 0.20 | 1.00 |
| mud | 25% | 50% | 1.00 | 2.00 |

The same c is used for both directions. Targets are first estimates, to be refined from
terramechanics literature.

## Limitations

- **No runtime friction change:** Gazebo Harmonic cannot change μ at runtime; traction is
  varied through slip compliance only (μ = 1).
- **No rolling resistance:** slip is zero on flat ground at constant speed, for every class.
  Mud should slow the robot even on the flat; planned as a terrain-dependent drag force in
  the terrain plugin (Week 6).
- **Approach angle 15–20°** at sharp edges: a vehicle-geometry limit, logged as its own
  failure type ("blocked by geometry"), separate from "stuck from slip".
- **Open-loop yaw on side slopes** (above).
