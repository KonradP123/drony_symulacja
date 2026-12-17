"""Extract UAV trajectory data directly from a ROS2 bag.

Usage:
    # Extract from the latest rosbag:
    python3 extract_trajectory.py

    # Extract from a specific rosbag:
    python3 extract_trajectory.py --bag ~/ros2_ws/src/rosbags/2026_04_09-08_32_49

    # Custom output path:
    python3 extract_trajectory.py --output my_trajectory.csv

    # With plot:
    python3 extract_trajectory.py --plot
"""

import argparse
import os
import shutil
import sqlite3
from pathlib import Path

import matplotlib
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

ROSBAG_DIR = Path(os.path.expanduser('~/ros2_ws/src/experiments'))

# Unified topics (controller-agnostic)
ODOMETRY_TOPIC = '/uav_control/odometry'
WRENCH_TOPIC = '/uav_control/thrust_and_torque'
MOTOR_THRUSTS_TOPIC = '/uav_control/motor_thrusts'
ACTION_STATUS_TOPIC = '/uav_control/follow_trajectory/_action/status'

# action_msgs/msg/GoalStatus constants
_STATUS_ACCEPTED = 1
_STATUS_EXECUTING = 2


def get_latest_rosbag() -> Path:
    """Find the most recent rosbag directory (an experiment directory with a .db3 file)."""
    bags = sorted(d for d in ROSBAG_DIR.iterdir() if d.is_dir() and any(d.glob('*.db3')))
    if not bags:
        raise FileNotFoundError(f'No rosbags found in {ROSBAG_DIR}')
    return bags[-1]


def read_rosbag(bag_path: Path) -> dict[str, list]:
    """Read messages from a ROS2 bag (SQLite3 .db3 format).

    Returns a dict mapping topic names to lists of (timestamp_ns, message) tuples.
    """
    db3_files = list(bag_path.glob('*.db3'))
    if not db3_files:
        raise FileNotFoundError(f'No .db3 files found in {bag_path}')

    data: dict[str, list] = {}

    for db3_file in sorted(db3_files):
        conn = sqlite3.connect(str(db3_file))
        cursor = conn.cursor()

        # Get topic name -> type mapping
        cursor.execute('SELECT id, name, type FROM topics')
        topic_map = {}
        for topic_id, name, msg_type in cursor.fetchall():
            topic_map[topic_id] = (name, msg_type)

        # Read all messages
        cursor.execute('SELECT topic_id, timestamp, data FROM messages ORDER BY timestamp')
        for topic_id, timestamp, raw_data in cursor.fetchall():
            if topic_id not in topic_map:
                continue
            topic_name, msg_type = topic_map[topic_id]
            if topic_name not in data:
                data[topic_name] = []
            try:
                msg_class = get_message(msg_type)
                msg = deserialize_message(raw_data, msg_class)
                data[topic_name].append((timestamp, msg))
            except Exception as e:
                print(f'Warning: failed to deserialize message on {topic_name}: {e}')

        conn.close()

    return data


def extract_odometry(msg) -> dict:
    """Extract state fields from a nav_msgs/Odometry message."""
    return {
        'x': msg.pose.pose.position.x,
        'y': msg.pose.pose.position.y,
        'z': msg.pose.pose.position.z,
        'qw': msg.pose.pose.orientation.w,
        'qx': msg.pose.pose.orientation.x,
        'qy': msg.pose.pose.orientation.y,
        'qz': msg.pose.pose.orientation.z,
        'vx': msg.twist.twist.linear.x,
        'vy': msg.twist.twist.linear.y,
        'vz': msg.twist.twist.linear.z,
        'wx': msg.twist.twist.angular.x,
        'wy': msg.twist.twist.angular.y,
        'wz': msg.twist.twist.angular.z,
    }


def extract_wrench(msg) -> dict:
    """Extract fields from a ThrustAndTorque message."""
    return {
        'thrust': msg.collective_thrust,
        'torque_x': msg.torque.x,
        'torque_y': msg.torque.y,
        'torque_z': msg.torque.z,
    }


def extract_motor_thrusts(msg) -> dict:
    """Extract fields from a MotorThrusts message."""
    return {f'u{i}': thrust for i, thrust in enumerate(msg.thrusts)}


def messages_to_dataframe(
    messages: list[tuple], extract_fn, timestamp_field: str = 'timestamp'
) -> pd.DataFrame:
    """Convert list of (bag_timestamp_ns, msg) to a DataFrame.

    All timestamps are normalized to microseconds.
    """
    rows = []
    for bag_ts_ns, msg in messages:
        row = extract_fn(msg)
        # Use the message's own timestamp if available, otherwise derive from
        # header.stamp or bag timestamp. Normalize everything to microseconds.
        if hasattr(msg, 'timestamp'):
            # Custom messages (ReferenceState, ThrustAndTorque) store us
            row[timestamp_field] = msg.timestamp
        elif hasattr(msg, 'header') and msg.header.stamp.sec > 0:
            # Standard ROS messages (PoseStamped, etc.) use header.stamp
            row[timestamp_field] = (
                msg.header.stamp.sec * 1_000_000 + msg.header.stamp.nanosec // 1_000
            )
        else:
            # Fallback: bag timestamp is in nanoseconds → convert to us
            row[timestamp_field] = bag_ts_ns // 1_000
        rows.append(row)
    return pd.DataFrame(rows)


def get_execution_window(
    messages: list[tuple], duration_us: int | None = None
) -> tuple[int, int | None] | None:
    """Return (start_us, end_us) of the first accepted goal, in message time.

    The start is the goal acceptance stamp (the controller's clock, so it matches the odometry
    and command stamps also with simulated time). The end is start + duration_us when the
    trajectory duration is known, otherwise open-ended.
    """
    for _, msg in messages:
        for status in msg.status_list:
            if status.status in (_STATUS_ACCEPTED, _STATUS_EXECUTING):
                stamp = status.goal_info.stamp
                start_us = stamp.sec * 1_000_000 + stamp.nanosec // 1_000
                return (start_us, start_us + duration_us if duration_us is not None else None)
    return None


def reference_duration_us(bag_path: Path) -> int | None:
    """Duration of the reference trajectory saved by trajectory_watcher [us], if present."""
    reference = bag_path / 'reference_trajectory.csv'
    if not reference.exists():
        return None
    return int(pd.read_csv(reference)['time_from_start'].iloc[-1])


def copy_wind_config(bag_path: Path) -> None:
    """Copy the wind config CSV into the experiment directory if found in param dumps."""
    import yaml

    for param_file in bag_path.glob('params_*.yaml'):
        try:
            with open(param_file) as f:
                params = yaml.safe_load(f)
        except Exception:
            continue
        # Walk the YAML to find wind_file parameter
        for node_params in params.values():
            ros_params = node_params.get('ros__parameters', {})
            wind_file = ros_params.get('wind_file')
            if wind_file and Path(wind_file).is_file():
                dest = bag_path / Path(wind_file).name
                if not dest.exists():
                    shutil.copy2(wind_file, dest)
                    print(f'Wind config copied: {wind_file} -> {dest}')
                return


def merge_dataframes(
    state_df: pd.DataFrame,
    ref_df: pd.DataFrame | None = None,
    control_df: pd.DataFrame | None = None,
    gt_df: pd.DataFrame | None = None,
    wind_df: pd.DataFrame | None = None,
) -> pd.DataFrame:
    """Merge all DataFrames onto state timestamps using nearest-match."""
    merged = state_df.sort_values('timestamp').reset_index(drop=True)

    for df in [ref_df, control_df, gt_df, wind_df]:
        if df is not None and not df.empty:
            df = df.sort_values('timestamp').reset_index(drop=True)
            merged = pd.merge_asof(
                merged,
                df,
                on='timestamp',
                direction='forward',
                tolerance=10_000,  # 10 ms tolerance for nearest match
            )

    merged = merged.dropna().reset_index(drop=True)
    return merged


def plot_trajectory(df: pd.DataFrame, output_path: Path | None = None) -> None:
    """Plot executed state vs reference trajectory, with optional Gazebo ground truth."""
    has_gt = 'gt_position_x' in df.columns
    has_ref = 'ref_position_x' in df.columns

    # Convert timestamp to seconds from start
    t = (df['timestamp'] - df['timestamp'].iloc[0]) / 1e6

    fig = plt.figure(figsize=(18, 14))
    fig.suptitle('UAV Trajectory Analysis', fontsize=14)

    # --- Row 1: XY + XZ + YZ projections ---
    ax_xy = fig.add_subplot(3, 4, 1)
    if has_ref:
        ax_xy.plot(
            df['ref_position_x'],
            df['ref_position_y'],
            label='Reference',
            alpha=0.7,
            linestyle='--',
            color='tab:orange',
        )
    ax_xy.plot(df['x'], df['y'], label='PX4 State', alpha=0.8, color='tab:blue')
    if has_gt:
        ax_xy.plot(
            df['gt_position_x'],
            df['gt_position_y'],
            label='Gazebo GT',
            alpha=0.5,
            linestyle=':',
            color='tab:green',
        )
    ax_xy.set_xlabel('X [m]')
    ax_xy.set_ylabel('Y [m]')
    ax_xy.set_title('XY Plane')
    ax_xy.set_aspect('equal')
    ax_xy.legend(fontsize=7)
    ax_xy.grid(True)

    ax_xz = fig.add_subplot(3, 4, 2)
    if has_ref:
        ax_xz.plot(
            df['ref_position_x'],
            df['ref_position_z'],
            label='Reference',
            alpha=0.7,
            linestyle='--',
            color='tab:orange',
        )
    ax_xz.plot(df['x'], df['z'], label='PX4 State', alpha=0.8, color='tab:blue')
    if has_gt:
        ax_xz.plot(
            df['gt_position_x'],
            df['gt_position_z'],
            label='Gazebo GT',
            alpha=0.5,
            linestyle=':',
            color='tab:green',
        )
    ax_xz.set_xlabel('X [m]')
    ax_xz.set_ylabel('Z [m]')
    ax_xz.set_title('XZ Plane')
    ax_xz.legend(fontsize=7)
    ax_xz.grid(True)

    ax_yz = fig.add_subplot(3, 4, 3)
    if has_ref:
        ax_yz.plot(
            df['ref_position_y'],
            df['ref_position_z'],
            label='Reference',
            alpha=0.7,
            linestyle='--',
            color='tab:orange',
        )
    ax_yz.plot(df['y'], df['z'], label='PX4 State', alpha=0.8, color='tab:blue')
    if has_gt:
        ax_yz.plot(
            df['gt_position_y'],
            df['gt_position_z'],
            label='Gazebo GT',
            alpha=0.5,
            linestyle=':',
            color='tab:green',
        )
    ax_yz.set_xlabel('Y [m]')
    ax_yz.set_ylabel('Z [m]')
    ax_yz.set_title('YZ Plane')
    ax_yz.legend(fontsize=7)
    ax_yz.grid(True)

    # Linear velocity magnitude
    ax_vel = fig.add_subplot(3, 4, 4)
    vel_mag = np.sqrt(df['vx'] ** 2 + df['vy'] ** 2 + df['vz'] ** 2)
    ax_vel.plot(t, vel_mag, label='PX4 State', alpha=0.8, color='tab:blue')
    if has_ref:
        ref_vel_mag = np.sqrt(
            df['ref_linear_velocity_x'] ** 2
            + df['ref_linear_velocity_y'] ** 2
            + df['ref_linear_velocity_z'] ** 2
        )
        ax_vel.plot(
            t, ref_vel_mag, label='Reference', alpha=0.7, linestyle='--', color='tab:orange'
        )
    ax_vel.set_xlabel('Time [s]')
    ax_vel.set_ylabel('|v| [m/s]')
    ax_vel.legend(fontsize=7)
    ax_vel.grid(True)

    # --- Row 2: Position X, Y, Z over time ---
    for i, axis in enumerate(['x', 'y', 'z']):
        ax = fig.add_subplot(3, 4, 5 + i)
        if has_ref:
            ax.plot(
                t,
                df[f'ref_position_{axis}'],
                label='Reference',
                alpha=0.7,
                linestyle='--',
                color='tab:orange',
            )
        ax.plot(t, df[f'{axis}'], label='PX4 State', alpha=0.8, color='tab:blue')
        if has_gt:
            ax.plot(
                t,
                df[f'gt_position_{axis}'],
                label='Gazebo GT',
                alpha=0.5,
                linestyle=':',
                color='tab:green',
            )
        ax.set_xlabel('Time [s]')
        ax.set_ylabel(f'{axis.upper()} [m]')
        ax.legend(fontsize=7)
        ax.grid(True)

    # Linear acceleration magnitude
    ax_acc = fig.add_subplot(3, 4, 8)
    # The acceleration is not measured: differentiate the velocity and low-pass filter it
    # (5th-order Butterworth, 5 Hz cutoff at the 100 Hz odometry rate)
    from scipy.signal import butter, filtfilt

    b, a = butter(5, 5.0 / (0.5 * 100.0), btype='low', analog=False)
    acc_x, acc_y, acc_z = (filtfilt(b, a, np.gradient(df[v], t)) for v in ('vx', 'vy', 'vz'))
    acc_mag = np.sqrt(acc_x**2 + acc_y**2 + acc_z**2)
    ax_acc.plot(t, acc_mag, label='PX4 State', alpha=0.8, color='tab:blue')
    if has_ref:
        ref_acc_mag = np.sqrt(
            df['ref_linear_acceleration_x'] ** 2
            + df['ref_linear_acceleration_y'] ** 2
            + df['ref_linear_acceleration_z'] ** 2
        )
        ax_acc.plot(
            t,
            ref_acc_mag,
            label='Reference',
            alpha=0.7,
            linestyle='--',
            color='tab:orange',
        )
    ax_acc.set_xlabel('Time [s]')
    ax_acc.set_ylabel('|a| [m/s²]')
    ax_acc.legend(fontsize=7)
    ax_acc.grid(True)

    # --- Row 3: Control inputs over time (rotor thrusts or wrench) ---
    if 'u0' in df.columns:
        controls = [(f'u{i}', f'Rotor {i + 1} thrust [-]') for i in range(4)]
    elif 'thrust' in df.columns:
        controls = [
            ('thrust', 'Collective thrust [N]'),
            ('torque_x', 'Torque x [N m]'),
            ('torque_y', 'Torque y [N m]'),
            ('torque_z', 'Torque z [N m]'),
        ]
    else:
        controls = []
    for i, (column, label) in enumerate(controls):
        ax_u = fig.add_subplot(3, 4, 9 + i)
        ax_u.plot(t, df[column], alpha=0.8, color='tab:blue')
        ax_u.set_xlabel('Time [s]')
        ax_u.set_ylabel(label)
        ax_u.grid(True)

    if output_path is not None:
        plot_path = output_path.with_suffix('.png')
        fig.savefig(plot_path, dpi=150)
        print(f'Plot saved to: {plot_path}')

    if matplotlib.get_backend().lower() != 'agg':
        plt.show()


def main():
    """Extract trajectory data from a ROS2 bag and save to CSV."""
    parser = argparse.ArgumentParser(
        description='Extract UAV trajectory data directly from a ROS2 bag.'
    )
    parser.add_argument(
        '--bag',
        type=str,
        default=None,
        help='Path to rosbag directory. Defaults to latest bag.',
    )
    parser.add_argument(
        '--output',
        type=str,
        default=None,
        help='Output CSV path. Auto-generated if not specified.',
    )
    parser.add_argument(
        '--plot',
        action='store_true',
        default=False,
        help='Show trajectory plots after extraction.',
    )
    args = parser.parse_args()

    # Resolve bag path
    if args.bag:
        bag_path = Path(args.bag)
    else:
        bag_path = get_latest_rosbag()
    print(f'Reading rosbag: {bag_path}')

    # Read bag
    data = read_rosbag(bag_path)
    print(f'Found topics: {list(data.keys())}')
    for topic, msgs in data.items():
        print(f'  {topic}: {len(msgs)} messages')

    # Determine execution time window from action status
    execution_window = None
    if ACTION_STATUS_TOPIC in data:
        execution_window = get_execution_window(
            data[ACTION_STATUS_TOPIC], reference_duration_us(bag_path)
        )
        if execution_window:
            t0, t1 = execution_window
            duration = (t1 - t0) / 1e6 if t1 else None
            print(
                f'Execution window: {duration:.1f}s'
                if duration
                else 'Execution window: open-ended'
            )
        else:
            print('Warning: action status topic found but no goal execution detected')
    else:
        print('Warning: action status topic not found, using all data')

    # Extract DataFrames
    if ODOMETRY_TOPIC not in data:
        raise ValueError(f'State topic {ODOMETRY_TOPIC} not found in bag')

    state_df = messages_to_dataframe(data[ODOMETRY_TOPIC], extract_odometry)
    print(f'PX4 state samples: {len(state_df)}')

    # Controllers publish either rotor thrusts or a wrench
    control_df = None
    if MOTOR_THRUSTS_TOPIC in data:
        control_df = messages_to_dataframe(data[MOTOR_THRUSTS_TOPIC], extract_motor_thrusts)
    elif WRENCH_TOPIC in data:
        control_df = messages_to_dataframe(data[WRENCH_TOPIC], extract_wrench)
    if control_df is not None:
        print(f'Control samples: {len(control_df)}')

    # Merge
    merged = merge_dataframes(state_df, control_df)
    print(f'Merged samples: {len(merged)}')

    # Trim to execution window
    if execution_window:
        t0, t1 = execution_window
        mask = merged['timestamp'] >= t0
        if t1 is not None:
            mask &= merged['timestamp'] <= t1
        before = len(merged)
        merged = merged[mask].reset_index(drop=True)
        print(f'Trimmed to execution window: {before} -> {len(merged)} samples')

    # Print some stats
    print(f'Final trajectory samples: {len(merged)}')
    print(
        f'Time range: {merged["timestamp"].iloc[0] / 1e6:.1f} '
        f'-> {merged["timestamp"].iloc[-1] / 1e6:.1f} s'
    )
    print(f'Average time step: {merged["timestamp"].diff().mean() / 1e3:.2f} ms')

    # Determine output path
    if args.output:
        output_path = Path(args.output)
    else:
        output_path = bag_path / 'extracted_trajectory.csv'

    merged.to_csv(output_path, index=False)
    print(f'Saved to: {output_path}')

    if args.plot:
        plot_trajectory(merged, output_path)


if __name__ == '__main__':
    main()
