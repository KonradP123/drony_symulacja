# Collective thrust and commanded body rates for an onboard body rate loop (the Crazyflie's stock
# PID controller in rate mode: cf_bridge command_interface thrust_and_rates).

# Timestamp [us]
uint64 timestamp

# Collective thrust [N]
float64 collective_thrust

# Commanded body (FLU) angular velocity [rad/s]
geometry_msgs/Vector3 body_rates
