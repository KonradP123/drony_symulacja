# Student guide

1. [Set up](#1-set-up) 2. [Put your code in](#2-put-your-code-in) 3. [Fly in the SITL](#3-fly-in-the-sitl)
4. [Get cleared](#4-get-cleared) 5. [Fly in the arena](#5-fly-in-the-arena) 6. [Problems](#6-problems)

SITL = software in the loop: the Crazyflie's real firmware runs on your PC and flies a simulated
drone. Motion capture, radio delay and the lab's safety software are there, too.

## 1. Set up

Linux with Docker (`docker run hello-world` must work without `sudo`).

```bash
./cf load crazyflie-student-sitl.tar.gz   # attached file; or ./cf build
./cf test                                 # a few seconds
./cf sim                                  # about one minute: the example flies a circle
```

The last command ends with `PASS`. Open `flights/<newest>/flight.png`.

## 2. Put your code in

Everything is in `student_ws/src/student_stack/student_stack/`. `my_stack.py` connects your planner
and your controller; `planner.py` and `controller.py` are a working example to replace.

```python
class MyStack(Stack):
    rate_hz = 100.0                     # how often control() is called
    def __init__(self, vehicle): ...    # self.duration [s]: the drone lands afterwards
    def reference(self, t): ...         # -> Reference (pos, vel, acc, yaw)
    def control(self, t, state): ...    # -> Wrench or MotorThrusts
```

  Your symbolic generators and Lee/MPC regulators are also available as
  `student_stack.trajectory_generators` and `student_stack.regulators`. For example, create a
  minimum-snap trajectory, wrap it as a planner with `TrajectoryPlanner(trajectory)`, and use
  `RegulatorLee(vehicle)` as the controller. For MPC, construct
  `RegulatorMPC(vehicle, trajectory=trajectory)` and pass the current `t` to
  `controller.control(state, reference, t=t)`. Check all generated paths against the limits below
  before flying; the circle and lemniscate generators are geometric paths and do not enforce them.

  ```python
  trajectory = GeneratorTrajektorii(dt=0.01).minimal_snap(
    [[0, 0, 1], [0.2, 0.2, 1.1], [0, 0, 1]], [8, 8]
  )
  self.planner = TrajectoryPlanner(trajectory)
  self.controller = RegulatorLee(vehicle)  # or RegulatorMPC(vehicle, trajectory=trajectory)
  ```

Plain Python and NumPy, no ROS. Take the mass and inertia from `self.vehicle`, do not type them in:
they are the drone's that you will fly.

### Conventions: compare them with your simulator

Most failed first flights are one of these.

| | |
|---|---|
| World frame | z **up**, origin on the arena floor [m] |
| Body frame | x forward, y **left**, z up |
| `state.quaternion` | body to world, order **(w, x, y, z)**; `state.rotation` is the matrix |
| `state.velocity` | **world** frame [m/s] |
| `state.angular_velocity` | **body** frame [rad/s] |
| `Wrench` | thrust [N], torque [N m] about body x, y, z |
| `MotorThrusts` [N] | M1 front-right, M2 rear-right, M3 rear-left, M4 front-left |
| Turning direction | M1, M3 counter-clockwise, M2, M4 clockwise, seen from above |
| Limits | 0 ... 0.12 N per motor; hovering already takes 76 % of it |

Positive torque about x rolls the **right** side down, about y pitches the nose **down**, about z turns
counter-clockwise.

### Trajectory

It must start and end at rest with yaw 0 at the start, and stay within `config/limits.yaml`:
|x| ≤ 1.3 m, |y| ≤ 2.55 m, z from 0.4 to 1.75 m, at most 1 m/s and 3 m/s². The drone flies to
`reference(0)` by itself before your code starts.

### Your code is a ROS 2 node or C++?

Put the package into `student_ws/src/` and start it with
`./cf sim --cmd "ros2 run my_pkg my_node" --start 0 0 1` (`--start`: where your trajectory begins).

| Topic | Type | |
|---|---|---|
| `uav_control/odometry` | `nav_msgs/Odometry` | subscribe (best effort), 100 Hz; the linear velocity is in the **world** frame, the angular one in the body frame |
| `uav_control/thrust_and_torque` | `uav_interfaces/ThrustAndTorque` | publish this, at about 100 Hz, ... |
| `uav_control/motor_thrusts` | `uav_interfaces/MotorThrusts` | ... or this: normalised 0 ... 1, order **FR, RL, FL, RR** |
| `uav_control/reference` | `nav_msgs/Odometry` | publish your reference: without it the flight cannot pass (below) |

**The reference** is only for grading; nothing uses it to fly. The tracking error, the pass/fail
result, `flight.png` and `reference.csv` come from comparing it with where the drone really was. (A
Python `Stack` publishes `reference(t)` automatically.)

- Publish it with every command, about 100 Hz, from when your node takes over until it ends.
- Default QoS (reliable, depth 10): a best-effort publisher is not received.
- Put where the drone should be **now**, not a point ahead on your plan: the error is measured when
  the message arrives.
- Only `pose.pose.position` (world frame, m) is graded. Velocity (`twist.twist.linear`, world frame)
  and yaw (`pose.pose.orientation`) are only recorded.

```python
from nav_msgs.msg import Odometry

reference_pub = node.create_publisher(Odometry, 'uav_control/reference', 10)

def publish_reference(node, publisher, position, velocity):
    """position, velocity: the point your controller tracks right now (world frame)."""
    msg = Odometry()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.header.frame_id = 'world'
    p, v = msg.pose.pose.position, msg.twist.twist.linear
    p.x, p.y, p.z = (float(x) for x in position)
    v.x, v.y, v.z = (float(x) for x in velocity)
    msg.pose.pose.orientation.w = 1.0  # yaw 0
    publisher.publish(msg)
```

End the node when the trajectory is over: the drone then lands. Signs and trajectory are **not**
checked before such a flight, so be extra careful.

### What happens to your command

Motor commands over the radio would arrive too late to keep the drone stable. So the stack computes
where your torque would turn the drone within 0.08 s, and sends that attitude with your thrust to the
controller on board, which does the fast stabilisation. For you this means:

- your control law decides where the drone flies; the fastest attitude dynamics are the firmware's;
- gains from your own simulator may need tuning. In the SITL, attitude gains kR/J from 60 to 900 1/s²
  fly; stiffer ones track better ([calibration.md](calibration.md)).

## 3. Fly in the SITL

Go from easy to hard:

```bash
./cf sim --profile ideal       # no delay, no noise: is the controller right at all?
./cf sim                       # "arena": what to expect from the real drone
./cf sim --profile slow_link   # bad radio, motion capture drops out
./cf sim --profile heavy       # 5 % heavier than your controller believes
```

Add `--gui` to watch (needs more CPU). While it flies: `Enter` or `Ctrl-C` = land,
`k` + `Enter` = motors off.

Before every flight your code is checked for wrong signs, units and trajectory limits; nothing takes
off if that fails. Afterwards look into `flights/<time>-<profile>/`:

| File | |
|---|---|
| `flight.png` | path, position over time, your motor commands |
| `stack.log` | what your code printed, and its errors |
| `*.csv` | reference, odometry, truth (simulation only), commands, setpoints |
| `bag/` | everything as a ROS bag |

A flight passes with RMSE ≤ 15 cm, largest error ≤ 35 cm, at most 5 % saturated commands and
`control()` faster than 8 ms.

## 4. Get cleared

```bash
./cf check        # all four profiles, about 4 minutes
```

`CLEARED for the arena` is valid for exactly this code: after **any** change to your code or to
`config/`, run it again. Bring the cleared folder, including `flights/`, to the lab.

## 5. Fly in the arena

**What stays the same:** your code, the onboard firmware, the Crazyflie server, the safety software,
take-off, landing, the report. **What changes:** the simulated drone, radio and motion capture are
replaced by the real ones, and `./cf sim` becomes `./cf arena`.

1. Put the drone on its start mark, front towards +x. Everybody leaves, the net is closed.
2. `./cf arena`. It connects and checks the odometry, the position and the battery (≥ 3.9 V).
3. Read what it prints. Is the position right? Type `FLY`.
4. It takes off to 1 m, flies to your start point, waits until it is steady, then your code takes over.
5. It lands when your trajectory ends.

**Keep one hand on the keyboard:** `Enter` = land. `k` + `Enter` = motors off, it falls: for a drone
about to hit something. From a second terminal: `./cf land`, `./cf kill`.

It lands by itself when it leaves the geofence, when your code fails or pauses for more than 0.1 s, or
when odometry or motion capture stop. After a flip or a fall the motors stop.

**Expect** larger errors than in the SITL and a drone that sinks a little as the battery empties. If a
flight differs clearly from the SITL, do not tune in the arena: take the `flights/` folder home,
compare the plots, fix it in the SITL, get cleared again.

## 6. Problems

| You see | Try |
|---|---|
| `wrong sign: ...` | the conventions table in section 2 |
| `thrust is ... x the weight` | return N, not a normalised value or PWM; use `self.vehicle.mass` |
| `your stack does not load` | the traceback above it; a missing Python package: ask the instructor |
| `stopped sending commands` | `control()` is too slow or hangs: compute heavy things in `__init__` |
| flies in `ideal`, oscillates in `arena` | too aggressive for the delay: lower the position and velocity gains first |
| `commands ask a motor for a thrust outside` | slower trajectory, lower gains |
| steady height error in `heavy` | normal without an integrator |
| `this computer is too slow`, `the odometry stopped` in the SITL | close other programs, no `--gui`, plug in the laptop |
| `name ... already in use` | another flight is running, or `docker rm -f cf_student_flight` |
| `NOT CLEARED for the arena` | it says why; run `./cf check` |
