# cf_bridge

Node `epas::CrazyflieBridge` (`platform:=crazyflie`) connects the stack to a Crazyflie flown
through cf_autonomy's crazyflie server (`crazyflie-mocap` repository), which keeps the radio, the
motion capture (extpos) and the Crazyflie's high-level commander. Two command interfaces
(`command_interface`):

- `acceleration` (default): the **stock firmware** with its geometric controller
  (`stabilizer.controller = 2`, Mellinger) flies the controller's commands, as in KNODE-MPC
  (Chee et al.): the controller's own acceleration setpoint (`acceleration.source: controller`,
  the configs' setting) or its thrust and torque (`wrench`) become the acceleration, attitude and
  body rates of a full-state setpoint (see Commands). The fast attitude loop runs onboard, so the
  radio's round trip (≈ 33 ms) only delays the stack's position-level loop.
- `motor_thrusts`: the motor thrust firmware
  (`crazyflie-firmware/examples/app_motor_thrust_controller`, `stabilizer.controller = 6`):
  velocityWorld setpoints are motor thrusts, every other setpoint is flown by the onboard PID.
  The attitude loop then runs over the radio, which made the flights of 2026-10-30 unstable
  (`/mnt/workspace/flights-cf/REPORT.md`).

```
mocap_pipeline ─/mocap/poses─► offset_marker ─/poses─► crazyflie_server ─extpos─► Kalman filter
                                                         │  ▲
                 cf_1/odometry (nav_msgs/Odometry, 100 Hz) │  │ cf_1/cmd_acceleration | cmd_motor_thrusts
                                                         ▼  │ cf_1/takeoff, go_to, land, notify_setpoints_stop
   uav_control/odometry, takeoff_status ◄── cf_bridge ◄── uav_control/acceleration_setpoint (source: controller)
                                            │          ◄── uav_control/thrust_and_torque | motor_thrusts (otherwise)
                                            serves uav_control/go_to, uav_control/land
```

Which of these an MPC should use, what each one sends to the firmware and the flight results:
`docs/crazyflie_mpc.md`.

Without a Crazyflie: the Crazyflie SITL (`/mnt/workspace/crazyflie_sitl`, container
`cf_sitl_container`, `./connect_cf_sim.sh`) runs the same server against CrazySim's firmware in
Gazebo (no mocap: Gazebo sends the pose to the firmware); fly it with `vehicle:=crazyflie_sitl`
(`config/cf_bridge_crazyflie_sitl.yaml`: the lab settings with `mocap_topic: ""`)
(`docs/crazyflie_flight_procedure.md`, "SITL first").

## Flight

| State | What flies | Leaves when |
|---|---|---|
| `WAIT_ODOMETRY` | nothing | odometry and motion capture arrive → `takeoff(takeoff_height, takeoff_duration)` |
| `TAKEOFF` | high-level commander | `takeoff_duration` passed and z within `takeoff_tolerance` → `takeoff_status` true |
| `HOVER` | high-level commander | `uav_control/go_to` → `go_to` (the orchestrator's `GO_TO_START`), or the first command |
| `POSITIONING` | high-level commander | the controller's first command |
| `FLYING` | the stack's controller | see below → `LAND` |
| `LAND` | high-level commander | `land` to the ground z, then `notify_setpoints_stop` (both again every `land_retry_period` while still up); `landing_duration` passed and on the ground |
| `LANDED` | nothing | `motor_thrusts`: zero thrust for `motor_stop_duration`, so the supervisor sees it landed (the stock firmware's high-level commander stops the motors itself); one flight per launch |

`FLYING` lands (hands back to the Crazyflie) when the commands stop for `command_timeout` (the
end of the trajectory: `hold_after_completion` is off on real platforms), the odometry is older
than `odometry_timeout`, the motion capture (`mocap_topic`) is older than `mocap_timeout` (the
onboard estimate, and the geofence check on it, drift without it), the Crazyflie leaves the
geofence, a command is not finite, or `uav_control/land` is called. `go_to` goals outside the
geofence are rejected (the orchestrator then lands).

`land` goes first: every low-level setpoint (motor or full state) stops the high-level planner, which would otherwise send
"motors off" after `notify_setpoints_stop`. Sent first, `land` is planned from the current state
while the firmware holds position, and flies as soon as `notify_setpoints_stop` relaxes the
priority. The firmware also holds position on that null setpoint, so a lost `land` costs a
retry, not a fall. If the radio link itself is lost, the firmware holds position for up to 2 s;
then its supervisor stops the motors.

## Commands

### `acceleration` (`<cf_name>/cmd_acceleration`)

`std_msgs/Float32MultiArray` [ax, ay, az, qx, qy, qz, qw, wx, wy, wz]: world acceleration without
gravity [m/s²] (the frame of the onboard estimate, = the stack's world), attitude body (FLU) to
world, body angular velocity [rad/s] (`acceleration_commands.hpp`).

**`acceleration.source: controller`** (the configs' setting): the controller's own
`uav_control/acceleration_setpoint` (uav_interfaces/AccelerationSetpoint, published by
`ControllerNode` when `compute_control()` sets one) is passed through, with m (a + g e_z) clamped
in magnitude like the wrench's thrust below; wrenches and rotor thrusts are ignored (a controller
without setpoints never takes over, and the bridge warns). The setpoints:

- acados MPCs (mpc, gp_mpc, rdrv_mpc, knode_mpc, pinnacadrone; parameter
  `acceleration_setpoint_node`, default 1, 0 = none): the thrust of the first input (applied now)
  along the attitude the MPC predicts at that shooting node, with the body rates predicted there
  (with 0 the bridge never enters `FLYING`: the high-level commander keeps hovering at the start
  and nothing lands it but `uav_control/land`);
- pd_mellinger: its PD acceleration, the attitude of its roll / pitch / yaw setpoints and the
  reference's body rates (flatness).

In the SITL (circle r 0.5 m, peak 0.8 m/s; `flights-cf/sitl/SITL_FLIGHTS.md`) mpc tracks at
5.6–5.8 cm RMSE against 16 cm with `wrench`; nodes 2 / 3 (0.2 / 0.3 s ahead) give 11 / 23 cm.
Node 1's own thrust (instead of node 0's) left z 23 cm high: only the first input carries the
immediate correction.

**`acceleration.source: wrench`**: from the wrench (`uav_control/thrust_and_torque`;
`uav_control/motor_thrusts` are allocated to their wrench first, saturated to [0, 1]):

1. The attitude and the body rates are predicted `acceleration.lead_time` ahead from the latest
   odometry under the commanded torque (Euler's rigid-body equations with the vehicle's inertia,
   RK4): the command acts after the radio's round trip, and the onboard controller then turns the
   vehicle the way the stack's controller wanted. The lead must be > 0 (the node throws otherwise): at
   0 the command is the measured attitude and rates, the torque has no effect and Mellinger
   neither levels nor damps the vehicle (flipped in the arena on 2026-11-23).
2. a = T / m · R e_z − g e_z, with the collective thrust T clamped to
   [`acceleration.min_thrust_to_weight` · m g, 4 · max rotor thrust]: the onboard controller
   normalises m (a + g e_z), which must not vanish.

The crazyflie server sends it as a full-state setpoint. The firmware's Mellinger controller
computes its thrust vector from `ctrlMel.mass` · (a + g e_z), takes the yaw of the attitude, and
the rates as the feedforward of its attitude rate loop. The setpoint's position and velocity are
the latest onboard estimate extrapolated to its arrival (server side), so the onboard position PID
only acts on the error of that prediction. Any controller works this way: a controller that
computes rotor thrusts (mpc with `input_type: motor_thrusts`, ramp_net, ...) is converted to its
wrench. The thrust-and-torque MPCs (`mpc_params.input_type: thrust_and_torque`) and pd_mellinger
publish the wrench directly.

### `motor_thrusts` (`<cf_name>/cmd_motor_thrusts`)

- `uav_control/motor_thrusts`: the stack's rotor order (1 front-right, 2 rear-left, 3 front-left,
  4 rear-right) becomes the Crazyflie's (M1 front-right, M2 rear-right, M3 rear-left,
  M4 front-left), clamped to [0, 1]. The values are fractions of the firmware's `THRUST_MAX`
  (0.12 N, legacy propellers), which `vehicles/crazyflie.yaml` sets as the maximum rotor thrust
  (`thrust_coefficient · max_rotor_speed²`), so they are not rescaled. The firmware compensates
  the battery voltage.
- `uav_control/thrust_and_torque`: allocated with `uav_utils/rotor_allocation.hpp`.

### `thrust_and_rates` (`<cf_name>/cmd_thrust_rates`)

Stock firmware with the PID controller (`stabilizer.controller 1`, the server's
`crazyflies_stack_rates.yaml`) in rate mode, for the thrust-and-rates MPC
(`docs/crazyflie_rate_mpc.md`). `uav_control/thrust_and_rates` (collective thrust [N], body rates
[rad/s]) becomes `[roll_rate, pitch_rate, yaw_rate, thrust]` in the firmware's units and signs
(`rate_commands.hpp`): deg/s with the pitch rate negated (the PID tracks it against `-gyro.y`),
and the base thrust of every motor as the 0 … 65535 word, `T / 4 / motor_log.thrust_max · 65535`,
kept above `rates.min_thrust_to_weight` of the weight. The server sends it as a generic commander
manual packet (rate mode). Wrenches and rotor thrusts are ignored.

Tests: `test/test_rate_commands.cpp` (units, signs, thrust bounds), `test/test_motor_commands.cpp` (including the signs of the firmware's mixer),
`test/test_acceleration_commands.cpp` (hover, tilt, torque, gyroscopic coupling, clamps, the
controller's setpoints, the topic layout), the node against a fake server in
`test/test_cf_bridge_node.cpp` (all three interfaces, both acceleration sources).

## Odometry

The crazyflie server publishes the onboard Kalman estimate (mocap position fused with the IMU) as
`<cf_name>/odometry`: world-frame position and velocity, attitude, body (FLU) angular velocity,
stamped when it is received. The bridge relays it with the frames `world` / `base_link`. The
mocap's single marker gives no attitude, so there is no other source of it.

## Motor logs

The controller's command is not what the motors get: with `acceleration` the onboard Mellinger
adds its own feedback, the firmware mixes, compensates the battery voltage and caps the PWM. For
datasets the bridge publishes the rotor thrusts the Crazyflie really drives, normalised by the
vehicle's maximum rotor thrust (`uav_interfaces/MotorThrusts`, stamped with the server's receive
time like the odometry), from two custom log blocks of the crazyflie server
(`crazyflies_stack.yaml` `firmware_logging.custom_topics`, `crazyflie_interfaces/LogDataGeneric`,
100 Hz):

| Log block (`motor_log.*_topic`) | Variables | Published | Exact |
|---|---|---|---|
| `cf_1/motor_commands` (A) | `ctrlMel.cmd_thrust`, `cmd_roll`, `cmd_pitch`, `cmd_yaw` | `uav_control/onboard_motor_thrusts` | the firmware's legacy mixing; not when a motor saturates (the firmware caps the PWM after battery compensation; A clips each motor) |
| `cf_1/motor_pwm` (B) | `motor.m1` … `m4` (applied PWM), `pm.vbat` | `uav_control/applied_motor_thrusts` | the firmware's thrust curve of the motor voltage at its low-passed battery voltage (`SupplyVoltageFilter`); includes the cap |

`motor_log.thrust_max`, `thrust_min`, `battery_compensated` and `voltage_to_thrust` must be the
flashed firmware's (`src/platform/interface/platform_defaults_cf2.h`): `cf_bridge.yaml` has the
legacy propellers (`crazyflie-firmware/configs/cf2_legacy_props_defconfig`), with
`thrust_max` = the vehicle's `kf · ω_max²`. In CrazySim (`cf_bridge_crazyflie_sitl.yaml`) the
thrust is linear in the PWM, 0.1383 N at 65535. Checked in the SITL (2026-11-03): A and B agree
and the hover thrust is the weight within 0.2 %. Each sample is a snapshot of the 1 kHz motor
loop. `make_dataset` uses B, else A, else the controller's commands (`--commands`).

## Parameters (`config/cf_bridge.yaml`)

| Parameter | Default | Meaning |
|---|---|---|
| `cf_name` | `cf_1` | the Crazyflie's namespace on the server |
| `command_interface` | `acceleration` | `acceleration` (stock firmware, Mellinger), `motor_thrusts` (motor thrust firmware) or `thrust_and_rates` (stock firmware, PID in rate mode) |
| `rates.min_thrust_to_weight` | 0.1 | `thrust_and_rates`: lower bound of the collective thrust / m g |
| `acceleration.source` | `wrench` (configs: `controller`) | the controller's `uav_control/acceleration_setpoint` (`controller`) or its wrench along the measured attitude (`wrench`) |
| `acceleration.lead_time` | 0.04 s | attitude prediction horizon: the odometry's age plus the uplink; must be > 0 with `source: wrench` |
| `acceleration.min_thrust_to_weight` | 0.1 | lower bound of the collective thrust / m g |
| `process_rate_hz` | 100 | rate of the state machine |
| `takeoff_height` | 1.0 m | world z of the take-off (= `uav_orchestrator_crazyflie.yaml` `start_z`) |
| `takeoff_duration`, `go_to_duration`, `landing_duration` | 3 s | high-level commander durations |
| `takeoff_tolerance` | 0.1 m | take-off done / on the ground |
| `motor_stop_duration` | 2.5 s | zero thrust after landing |
| `command_timeout` | 0.1 s | |
| `odometry_timeout` | 0.15 s | |
| `mocap_topic`, `mocap_timeout` | `/mocap/poses`, 0.2 s | `""` = not checked |
| `land_retry_period` | 1 s | |
| `motor_log.onboard_topic`, `motor_log.pwm_topic` | `""` (configs: `motor_commands`, `motor_pwm`) | the server's motor log blocks under `<cf_name>/`; `""` = off |
| `motor_log.thrust_max`, `thrust_min`, `battery_compensated`, `voltage_to_thrust` | legacy propellers | the flashed firmware's motor model (above) |
| `geofence.min`, `geofence.max` | [−1.2, −1.2, −0.1], [1.2, 1.2, 2.0] m (configs: [−1.55, −2.8, −0.1], [1.55, 2.8, 2.0] m) | world frame (mocap origin); the configs hold KNODE-MPC's circles (r ≤ 1.25 m, either direction) started at (0, 0, 1) |

## Interfaces

`platforms/crazyflie_interfaces` is a copy of the four crazyswarm2 services the bridge calls and
of the server's `LogDataGeneric` message, so the stack does not depend on crazyswarm2. Do not build it in a workspace that also contains
crazyswarm2.

The flight procedure (firmware, start order, DDS check, staged first flights) is in
`docs/crazyflie_flight_procedure.md`.
