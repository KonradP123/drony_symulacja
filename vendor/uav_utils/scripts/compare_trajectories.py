"""Compare reference trajectory with extracted (executed) trajectory.

Both files share the same position/velocity/angular-velocity column names.
The reference CSV uses a relative ``time_from_start`` column (µs), while the
extracted CSV uses an absolute ``timestamp`` column (µs) that is normalized
to a relative time before alignment.

Usage:
    # Use defaults (latest experiment):
    python3 compare_trajectories.py

    # Explicit experiment directory:
    python3 compare_trajectories.py --experiment-dir ~/ros2_ws/src/experiments/2024-06-05_15-30-00

    # Custom output:
    python3 compare_trajectories.py --output comparison.png
"""

import argparse
import os
from pathlib import Path

import matplotlib
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from metrics import dtw, tslearn_dtw

EXPERIMENTS_DIR = Path(os.path.expanduser('~/ros2_ws/src/experiments'))
DEFAULT_REF_FILE = 'reference_trajectory.csv'

# Shared state columns present in both CSVs
POS_COLS = ['x', 'y', 'z']
VEL_COLS = ['vx', 'vy', 'vz']
ANG_COLS = ['wx', 'wy', 'wz']
QUAT_COLS = ['qw', 'qx', 'qy', 'qz']


# ---------------------------------------------------------------------------
# I/O helpers
# ---------------------------------------------------------------------------


def get_latest_extracted() -> Path:
    """Return the path to the latest extracted_trajectory.csv in experiments."""
    bags = sorted(EXPERIMENTS_DIR.iterdir())
    for bag in reversed(bags):
        csv = bag / 'extracted_trajectory.csv'
        if csv.exists():
            return csv
    raise FileNotFoundError(f'No extracted_trajectory.csv found in {EXPERIMENTS_DIR}')


def load_ref(path: Path) -> pd.DataFrame:
    """Load reference trajectory CSV and rename time column to ``t_us``."""
    df = pd.read_csv(path)
    df = df.rename(columns={'time_from_start': 't_us'})
    return df.sort_values('t_us').reset_index(drop=True)


def load_actual(path: Path) -> pd.DataFrame:
    """Load extracted trajectory CSV and normalize timestamp to relative time."""
    df = pd.read_csv(path)
    df['t_us'] = (df['timestamp'] - df['timestamp'].iloc[0]).astype('int64')
    return df.sort_values('t_us').reset_index(drop=True)


# ---------------------------------------------------------------------------
# Alignment
# ---------------------------------------------------------------------------


def align(ref: pd.DataFrame, actual: pd.DataFrame) -> pd.DataFrame:
    """Merge *actual* onto *ref* timestamps (nearest match, 200 ms tolerance).

    Reference columns keep their names; actual columns are prefixed with
    ``act_`` to avoid collisions.
    """
    # Ensure both keys share the same int64 dtype for merge_asof
    ref = ref.copy()
    actual = actual.copy()
    ref['t_us'] = ref['t_us'].astype('int64')
    actual['t_us'] = actual['t_us'].astype('int64')

    actual_prefixed = actual.rename(columns={c: f'act_{c}' for c in actual.columns if c != 't_us'})
    merged = pd.merge_asof(
        ref.sort_values('t_us'),
        actual_prefixed.sort_values('t_us'),
        on='t_us',
        direction='nearest',
        tolerance=5_000,  # 5 ms
    )
    # Keep only rows where actual data was found
    merged = merged.dropna(subset=[f'act_{c}' for c in POS_COLS]).reset_index(drop=True)
    return merged


# ---------------------------------------------------------------------------
# Error metrics
# ---------------------------------------------------------------------------


def compute_errors(df: pd.DataFrame) -> dict:
    """Compute position, velocity, and angular velocity errors and RMSE."""
    pos_err = np.sqrt(sum((df[c] - df[f'act_{c}']) ** 2 for c in POS_COLS))
    vel_err = np.sqrt(sum((df[c] - df[f'act_{c}']) ** 2 for c in VEL_COLS))
    ang_err = np.sqrt(sum((df[c] - df[f'act_{c}']) ** 2 for c in ANG_COLS))
    return {
        'pos_err': pos_err,
        'vel_err': vel_err,
        'ang_err': ang_err,
        'pos_rmse': float(np.sqrt((pos_err**2).mean())),
        'vel_rmse': float(np.sqrt((vel_err**2).mean())),
        'ang_rmse': float(np.sqrt((ang_err**2).mean())),
        'pos_max': float(pos_err.max()),
        'vel_max': float(vel_err.max()),
        'ang_max': float(ang_err.max()),
    }


# ---------------------------------------------------------------------------
# Plotting
# ---------------------------------------------------------------------------


def _axis_label(col: str) -> str:
    units = {
        'x': 'm',
        'y': 'm',
        'z': 'm',
        'vx': 'm/s',
        'vy': 'm/s',
        'vz': 'm/s',
        'wx': 'rad/s',
        'wy': 'rad/s',
        'wz': 'rad/s',
    }
    return f'{col} [{units.get(col, "")}]'


def plot_comparison(df: pd.DataFrame, errors: dict, output: Path | None = None) -> None:
    """Plot reference vs executed trajectory and error metrics."""
    t = df['t_us'] / 1e6  # us → seconds

    ref_kw = {'label': 'Reference', 'linestyle': '--', 'color': 'tab:orange', 'alpha': 0.85}
    act_kw = {'label': 'Executed', 'linestyle': '-', 'color': 'tab:blue', 'alpha': 0.85}
    err_kw = {'color': 'crimson', 'alpha': 0.85}

    fig = plt.figure(figsize=(20, 16))
    fig.suptitle('Trajectory Comparison: Reference vs Executed', fontsize=14, fontweight='bold')

    # ------------------------------------------------------------------
    # Row 1 – Position X, Y, Z + position error
    # ------------------------------------------------------------------
    for i, col in enumerate(POS_COLS):
        ax = fig.add_subplot(4, 4, i + 1)
        ax.plot(t, df[col], **ref_kw)
        ax.plot(t, df[f'act_{col}'], **act_kw)
        ax.set_xlabel('Time [s]')
        ax.set_ylabel(_axis_label(col))
        ax.set_title(f'Position {col.upper()}')
        ax.legend(fontsize=7)
        ax.grid(True)

    ax = fig.add_subplot(4, 4, 4)
    ax.plot(t, errors['pos_err'], **err_kw)
    ax.set_xlabel('Time [s]')
    ax.set_ylabel('Error [m]')
    ax.set_title(f'Position Error  RMSE={errors["pos_rmse"]:.4f} m')
    ax.grid(True)

    # ------------------------------------------------------------------
    # Row 2 – Velocity Vx, Vy, Vz + velocity error
    # ------------------------------------------------------------------
    for i, col in enumerate(VEL_COLS):
        ax = fig.add_subplot(4, 4, 5 + i)
        ax.plot(t, df[col], **ref_kw)
        ax.plot(t, df[f'act_{col}'], **act_kw)
        ax.set_xlabel('Time [s]')
        ax.set_ylabel(_axis_label(col))
        ax.set_title(f'Velocity {col[1:].upper()}')
        ax.legend(fontsize=7)
        ax.grid(True)

    ax = fig.add_subplot(4, 4, 8)
    ax.plot(t, errors['vel_err'], **err_kw)
    ax.set_xlabel('Time [s]')
    ax.set_ylabel('Error [m/s]')
    ax.set_title(f'Velocity Error  RMSE={errors["vel_rmse"]:.4f} m/s')
    ax.grid(True)

    # ------------------------------------------------------------------
    # Row 3 – 2D projections + 3D trajectory
    # ------------------------------------------------------------------
    proj_pairs = [('x', 'y'), ('x', 'z'), ('y', 'z')]
    for i, (cx, cy) in enumerate(proj_pairs):
        ax = fig.add_subplot(4, 4, 9 + i)
        ax.plot(df[cx], df[cy], **ref_kw)
        ax.plot(df[f'act_{cx}'], df[f'act_{cy}'], **act_kw)
        ax.set_xlabel(f'{cx.upper()} [m]')
        ax.set_ylabel(f'{cy.upper()} [m]')
        ax.set_title(f'{cx.upper()}{cy.upper()} Plane')
        ax.set_aspect('equal')
        ax.legend(fontsize=7)
        ax.grid(True)

    try:
        ax = fig.add_subplot(4, 4, 12, projection='3d')
        ax.plot(df['x'], df['y'], df['z'], **ref_kw)
        ax.plot(df['act_x'], df['act_y'], df['act_z'], **act_kw)
        ax.set_xlabel('X')
        ax.set_ylabel('Y')
        ax.set_zlabel('Z')
        ax.set_title('3D Trajectory')
        ax.legend(fontsize=7)
    except Exception:
        # Fallback: XY plane repeated when 3D is unavailable
        ax = fig.add_subplot(4, 4, 12)
        ax.plot(df['x'], df['y'], **ref_kw)
        ax.plot(df['act_x'], df['act_y'], **act_kw)
        ax.set_xlabel('X [m]')
        ax.set_ylabel('Y [m]')
        ax.set_title('XY (3D unavailable)')
        ax.set_aspect('equal')
        ax.legend(fontsize=7)
        ax.grid(True)

    # ------------------------------------------------------------------
    # Row 4 – Angular velocity Wx, Wy, Wz + summary
    # ------------------------------------------------------------------
    for i, col in enumerate(ANG_COLS):
        ax = fig.add_subplot(4, 4, 13 + i)
        ax.plot(t, df[col], **ref_kw)
        ax.plot(t, df[f'act_{col}'], **act_kw)
        ax.set_xlabel('Time [s]')
        ax.set_ylabel(_axis_label(col))
        ax.set_title(f'Angular Vel {col[1:].upper()}')
        ax.legend(fontsize=7)
        ax.grid(True)

    # Summary text box
    ax = fig.add_subplot(4, 4, 16)
    ax.axis('off')
    summary_lines = [
        f'Duration:        {t.iloc[-1]:.1f} s',
        f'Aligned samples: {len(df)}',
        '',
        f'Position RMSE:   {errors["pos_rmse"]:.4f} m',
        f'Position max:    {errors["pos_max"]:.4f} m',
        '',
        f'Velocity RMSE:   {errors["vel_rmse"]:.4f} m/s',
        f'Velocity max:    {errors["vel_max"]:.4f} m/s',
        '',
        f'Ang vel RMSE:    {errors["ang_rmse"]:.4f} rad/s',
        f'Ang vel max:     {errors["ang_max"]:.4f} rad/s',
    ]
    ax.text(
        0.05,
        0.95,
        '\n'.join(summary_lines),
        transform=ax.transAxes,
        verticalalignment='top',
        fontsize=9,
        fontfamily='monospace',
        bbox={'boxstyle': 'round', 'facecolor': 'wheat', 'alpha': 0.5},
    )
    ax.set_title('Summary', fontsize=10)

    plt.tight_layout()

    if output is not None:
        fig.savefig(output, dpi=150, bbox_inches='tight')
        print(f'Plot saved to: {output}')

    if matplotlib.get_backend().lower() != 'agg':
        plt.show()


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------


def main() -> None:
    """Compare reference and executed UAV trajectories."""
    parser = argparse.ArgumentParser(
        description='Compare reference and executed UAV trajectories.'
    )
    parser.add_argument(
        '--experiment-dir',
        type=str,
        default=None,
        help='Path to experiment directory containing extracted_trajectory.csv. '
        'Defaults to the latest experiment in ~/ros2_ws/src/experiments.',
    )
    parser.add_argument(
        '--output',
        default=None,
        help='Output PNG path. Defaults to <actual_dir>/trajectory_comparison.png',
    )
    args = parser.parse_args()

    if args.experiment_dir is not None:
        actual_path = Path(args.experiment_dir).expanduser() / 'extracted_trajectory.csv'
        if not actual_path.exists():
            raise FileNotFoundError(f'No extracted_trajectory.csv found in {args.experiment_dir}')
    else:
        actual_path = get_latest_extracted()

    ref_path = actual_path.parent / DEFAULT_REF_FILE
    if not ref_path.exists():
        raise FileNotFoundError(f'No reference trajectory CSV found in {actual_path.parent}')

    print(f'Reference : {ref_path}')
    print(f'Actual    : {actual_path}')

    ref_df = load_ref(ref_path)
    actual_df = load_actual(actual_path)

    print(f'Reference samples : {len(ref_df)}')
    print(f'Actual samples    : {len(actual_df)}')

    # Trim reference to the execution duration of the actual trajectory
    actual_duration_us = actual_df['t_us'].iloc[-1]
    ref_df = ref_df[ref_df['t_us'] <= actual_duration_us].reset_index(drop=True)
    print(
        f'Ref trimmed to execution window ({actual_duration_us / 1e6:.1f} s): {len(ref_df)} '
        f'samples'
    )

    merged = align(ref_df, actual_df)
    print(f'Aligned samples   : {len(merged)}')

    if merged.empty:
        print(
            'ERROR: no overlapping data after alignment - check that both files '
            'cover the same trajectory execution window.'
        )
        return

    errors = compute_errors(merged)
    planned = merged[POS_COLS].to_numpy()
    flown = merged[[f'act_{c}' for c in POS_COLS]].to_numpy()
    print(f'\nPosition RMSE : {errors["pos_rmse"]:.4f} m  (max {errors["pos_max"]:.4f} m)')
    # The metric of KNODE-MPC (Chee et al.): compare it as a ratio to a baseline's flight
    print(f'Position DTW  : {tslearn_dtw(planned, flown):.4f} m  (KNODE-MPC / tslearn)')
    # The paper's Crazyflie experiments (Figs. 6-7) report the planar (x, y) DTW
    print(f'Planar DTW    : {tslearn_dtw(planned[:, :2], flown[:, :2]):.4f} m  (x, y)')
    print(f'Velocity RMSE : {errors["vel_rmse"]:.4f} m/s (max {errors["vel_max"]:.4f} m/s)')
    print(f'Ang vel  RMSE : {errors["ang_rmse"]:.4f} rad/s (max {errors["ang_max"]:.4f} rad/s)')

    # Sum-of-distances DTW of the position paths (insensitive to small time offsets)
    print(f'Position DTW distance (sum of distances): {dtw(planned, flown):.4f} m')

    output = Path(args.output) if args.output else actual_path.parent / 'trajectory_comparison.png'
    plot_comparison(merged, errors, output)


if __name__ == '__main__':
    main()
