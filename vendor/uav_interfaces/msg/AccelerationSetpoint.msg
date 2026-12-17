# Setpoint of an onboard geometric controller (the Crazyflie's Mellinger: cf_bridge
# `acceleration.source: controller`), published by controllers that provide one next to their
# command: what the controller intends the vehicle to do, rather than the attitude it has now.

# Timestamp [us]
uint64 timestamp

# World (ENU) acceleration without gravity [m/s^2]: the force m (a + g e_z) the controller wants
geometry_msgs/Vector3 acceleration

# Attitude body (FLU) to world (ENU)
geometry_msgs/Quaternion orientation

# Body (FLU) angular velocity [rad/s]
geometry_msgs/Vector3 angular_velocity
