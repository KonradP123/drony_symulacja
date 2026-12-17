# Calibration of the simulation and the converter (2026-12-16)

How far the SITL can be trusted, and where the numbers in `profiles.yaml` and `converter.yaml` come
from. Test flight, unless stated otherwise: the example stack on a faster circle (radius 0.6 m,
4 laps in 28 s, about 1 m/s peak), profile `arena`.

## Attitude response: simulation against arena

The response of the measured tilt to the commanded tilt, identified with the same ARX tool on the
arena flights of 2026-11-24 and on SITL flights. For this comparison the SITL flights command the
desired attitude directly and send the planned body rates, as the arena flights' MPC did.

| | steady gain | 50 % | 63 % | 90 % |
|---|---|---|---|---|
| Arena | 0.97-1.00 | 30 ms | 30-40 ms | 50-70 ms |
| SITL, motor lag 0.0125 s | 0.95 | 60 ms | 70 ms | 110 ms |
| **SITL, motor lag 0.03 s (`arena`)** | 0.95 | 50 ms | 60 ms | 80 ms |
| SITL, motor lag 0.065 s | 0.94 | 50 ms | 50 ms | 70 ms |

The simulated drone is about 20 ms slower than the real one, so the SITL errs on the safe side. The
motor lag hardly matters in this range. With planned rates the SITL tracks with 4.0 cm RMSE; the
MPC's arena flights had about 3 cm on a slower circle.

**Rolling moment removed.** CrazySim's model has `rollingMomentCoefficient` 1e-7. Gazebo applies it
with the same sign on all four rotors, although the moments of rotors turning in opposite directions
cancel. It acted as a torque proportional to the speed, across the flight direction, and made the
tilt gain 1.3 instead of 1. `crazyflie.sdf.jinja` sets it to 0.

**Not simulated:** battery sag, ground effect, air flow from walls, wrong inertia, propeller damage,
loss of single radio packets, marker confusion.

## From thrust and torque to a setpoint

`converter.py` predicts the attitude `lead_time` ahead under the commanded torque and sends it with
the thrust. Position RMSE [cm]:

| `lead_time` | `arena` | `slow_link` | `heavy` |
|---|---|---|---|
| 0.06 s | 9.9 | 7.6 | 11.8 |
| **0.08 s** | 6.0-6.9 | 5.1 | 8.8-9.4 |
| 0.10 s | 5.3-5.8 | 5.4-5.7 | 8.0-8.5 |
| 0.12 s | 5.0-5.2 | 5.7 | 8.5 |
| 0.15 s | oscillates, fails | 7.2 | oscillates, fails |

0.10-0.12 s track slightly better; 0.08 s keeps more distance from the oscillation at 0.15 s.

`rate_feedforward` 0.3-0.6 gains about 1 cm in `arena`, but feeds the measured rates back over the
radio. Rates that contain feedback made the drone flip in other tests, so it stays 0.

**Why not cf_bridge's own conversion (`acceleration.source: wrench`)?** It sends the predicted body
rates, which contain the measured ones. With the example controller and `lead_time` 0.08 the drone
falls in `ideal`, `arena` and `heavy`.

**Attitude gains that fly** (example controller, `lead_time` 0.08 s; kR / J, with damping to match):

| kR / J [1/s²] | 60 | 100 | 225 (example) | 400 | 625 | 900 |
|---|---|---|---|---|---|---|
| RMSE [cm], `arena` | 14.3 | 9.0 | 6.0-6.9 | 5.2 | 4.7 | 4.5 |

## What is not verified

- **The converter has not flown on the real drone.** The interface behind it (acceleration, attitude,
  `source: controller`) is the one of the successful arena flights, but there an MPC filled it.
  The instructor flies the example stack first, under supervision.
- A busy PC disturbs the SITL: with four simulations in parallel one flight ended because odometry
  paused for 160 ms. The reported simulation speed does not show such short pauses.
