# Per-rotor thrust command, normalised to [0, 1] of the maximum rotor thrust
# (vehicle.thrust_coefficient * vehicle.max_rotor_speed^2).
# Rotor order (X configuration, as PX4 x500): 1 front-right, 2 rear-left, 3 front-left, 4 rear-right.

# Timestamp [us]
uint64 timestamp

# Normalised rotor thrusts
float64[4] thrusts
