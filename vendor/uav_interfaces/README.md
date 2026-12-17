# uav_interfaces

Messages, services and actions shared by the stack (definitions only).

| Interface | Purpose |
|---|---|
| `msg/FlatOutputs` | one trajectory point: position, yaw and their derivatives up to snap, `timestamp` [us] from the start |
| `msg/Trajectory` | `FlatOutputs[]` with the sampling `time_step` [s] |
| `msg/ThrustAndTorque` | controller command: collective thrust [N], body torque [N m] (FLU) |
| `msg/MotorThrusts` | controller command: rotor thrusts as fractions [0, 1] of the maximum rotor thrust (rotor order in the message file) |
| `msg/TakeoffStatus` | platform ready to fly |
| `srv/GetTrajectory` | start point + horizon + step -> trajectory |
| `action/FollowTrajectory` | goal: trajectory; feedback: points done; result message |

See [docs/architecture.md](../../docs/architecture.md) for the topics.
