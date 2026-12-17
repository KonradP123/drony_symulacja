# uav_utils

Shared C++ helpers, the reference recorder and the analysis scripts.

- `vehicle_params.hpp`: `epas::VehicleParams` and `declare_vehicle_params(node)` reading the
  `vehicle.*` parameters of the vehicle YAML (no defaults; invalid values throw).
- `rotor_allocation.hpp`: wrench <-> rotor thrusts for the X quadrotor (FLU, x500 rotor order).
- `trajectory_utils.hpp`: flat output -> full reference state (attitude, rates, thrust, torque);
  `flat_output_msg.hpp`: flat output -> `FlatOutputs` message.
- Node `epas::TrajectoryWatcher` (`trajectory_watcher`): writes every
  `uav_control/reference_trajectory` as reference states to `ref_trajectory_csv_path`
  (`debug.launch.py` points it into the experiment directory).
- Scripts: `extract_trajectory.py` (bag -> `extracted_trajectory.csv` and plots),
  `compare_trajectories.py` (RMSE, max errors, DTW against the reference), `metrics.py` (DTW),
  `dtw_statistics.py --group LABEL EXP... [--group ...] [--baseline LABEL] [--csv FILE]`
  (median and 25th / 75th percentiles of the planar DTW, 3D DTW and RMSE over repeated runs,
  change of the median against a baseline: KNODE-MPC's Figs. 6-7).
