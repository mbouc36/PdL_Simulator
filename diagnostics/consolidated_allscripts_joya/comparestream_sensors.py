
import time
from pathlib import Path
from datetime import datetime

import serial
from serial.tools import list_ports
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt


BAUD_RATE = 115200
DURATION = 30

EXPECTED_INTERVAL_MS = 16

# Accelerometer configuration
ACC_FULL_SCALE_G = 2.0
ACC_NEAR_LIMIT_G = 1.8
ACC_SATURATION_G = 1.99

CONDITIONS = {
    '1': 'stationary',
    '2': 'slow',
    '3': 'rapid'
}

COLUMNS = [
    'timestamp_ms',
    'front_weight',
    'back_weight',
    'left_distance',
    'right_distance'
] + [
    f'{side}_{sensor}_{axis}'
    for side in ('left', 'right')
    for sensor in ('a', 'g', 'm')
    for axis in ('x', 'y', 'z')
]


def record(ser, condition, duration):

    input(
        f'Prepare for {condition} movement. '
        'Press Enter to start...'
    )

    ser.reset_input_buffer()

    rows = []
    rejected = 0
    start = time.monotonic()

    print(f'Recording {condition} for {duration} seconds...')

    while time.monotonic() - start < duration:

        raw = ser.readline()

        if not raw:
            continue

        if not raw.endswith(b'\n'):
            rejected += 1
            continue

        try:
            values = [
                float(x)
                for x in raw.decode('ascii').strip().split(',')
            ]

            if (
                len(values) != len(COLUMNS)
                or not np.isfinite(values).all()
            ):
                raise ValueError('Invalid row')

            rows.append(
                values + [time.monotonic() - start]
            )

        except (ValueError, UnicodeError):
            rejected += 1

    df = pd.DataFrame(
        rows,
        columns=COLUMNS + ['host_elapsed_s']
    )

    print(
        f'Collected {len(df)} rows; '
        f'rejected {rejected} lines.'
    )

    return df


def analyse(df, condition):

    df = df.copy()

    # ==========================
    # Timing analysis
    # ==========================

    dt = df['timestamp_ms'].diff()

    # Account for 32-bit millis() rollover
    dt = dt.mask(dt < -(2**31), dt + 2**32)

    valid = dt > 0

    df['dt_ms'] = dt.where(valid)

    intervals = df['dt_ms'].dropna()

    df['elapsed_s'] = (
        df['dt_ms'].fillna(0).cumsum() / 1000
    )

    stats = {
        'condition': condition,
        'rows': len(df),
        'valid_intervals': len(intervals),
        'invalid_intervals': int(
            (dt.notna() & ~valid).sum()
        ),
        'frequency_hz': 1000 / intervals.mean(),
        'mean_dt_ms': intervals.mean(),
        'std_dt_ms': intervals.std(ddof=0),
        'min_dt_ms': intervals.min(),
        'max_dt_ms': intervals.max(),
        'p95_dt_ms': intervals.quantile(0.95),
        'long_interval_pct': 100 * (
            intervals > 1.5 * EXPECTED_INTERVAL_MS
        ).mean()
    }

    for side in ('left', 'right'):

        # ==========================
        # Gyroscope analysis
        # ==========================

        gyro = df[
            [f'{side}_g_{a}' for a in 'xyz']
        ]

        repeated = gyro.eq(gyro.shift()).all(axis=1)

        df[f'{side}_repeated'] = repeated & valid

        stats[f'{side}_repeated_pct'] = (
            100 * repeated[valid].mean()
        )

        stats[f'{side}_repeated_count'] = int(
            (repeated & valid).sum()
        )

        stats[f'{side}_peak_abs_dps'] = (
            gyro.abs().max().max()
        )

        # ==========================
        # Accelerometer analysis
        # ==========================

        accel = df[
            [f'{side}_a_{a}' for a in 'xyz']
        ]

        abs_accel = accel.abs()

        # Largest absolute acceleration on any axis
        peak_per_row = abs_accel.max(axis=1)

        df[f'{side}_accel_peak_g'] = peak_per_row

        # Acceleration vector magnitude
        accel_norm = np.linalg.norm(
            accel.to_numpy(),
            axis=1
        )

        df[f'{side}_accel_norm_g'] = accel_norm

        # Identify readings approaching saturation
        near_limit = peak_per_row >= ACC_NEAR_LIMIT_G

        # Identify potentially saturated readings
        saturated = peak_per_row >= ACC_SATURATION_G

        df[f'{side}_accel_near_limit'] = near_limit

        df[f'{side}_accel_saturated'] = saturated

        # Overall accelerometer statistics
        stats[f'{side}_peak_abs_accel_g'] = (
            peak_per_row.max()
        )

        stats[f'{side}_p99_accel_g'] = (
            peak_per_row.quantile(0.99)
        )

        stats[f'{side}_mean_accel_norm_g'] = (
            accel_norm.mean()
        )

        stats[f'{side}_std_accel_norm_g'] = (
            accel_norm.std()
        )

        stats[f'{side}_peak_accel_norm_g'] = (
            accel_norm.max()
        )

        # Near-limit statistics
        stats[f'{side}_near_limit_count'] = int(
            near_limit.sum()
        )

        stats[f'{side}_near_limit_pct'] = (
            100 * near_limit.mean()
        )

        # Potential saturation statistics
        stats[f'{side}_saturation_count'] = int(
            saturated.sum()
        )

        stats[f'{side}_saturation_pct'] = (
            100 * saturated.mean()
        )

        # Remaining nominal measurement headroom
        stats[f'{side}_accel_headroom_g'] = (
            ACC_FULL_SCALE_G - peak_per_row.max()
        )

        # Individual axis statistics
        for axis in 'xyz':

            values = df[f'{side}_a_{axis}']

            axis_saturated = (
                values.abs() >= ACC_SATURATION_G
            )

            stats[f'{side}_a_{axis}_min_g'] = (
                values.min()
            )

            stats[f'{side}_a_{axis}_max_g'] = (
                values.max()
            )

            stats[f'{side}_a_{axis}_peak_g'] = (
                values.abs().max()
            )

            stats[f'{side}_a_{axis}_saturation_count'] = int(
                axis_saturated.sum()
            )

            stats[f'{side}_a_{axis}_saturation_pct'] = (
                100 * axis_saturated.mean()
            )

        # Preliminary range assessment
        peak = peak_per_row.max()

        if saturated.any():
            assessment = 'POSSIBLE SATURATION'

        elif peak >= ACC_NEAR_LIMIT_G:
            assessment = 'LIMITED HEADROOM'

        elif peak >= 1.5:
            assessment = 'MODERATE HEADROOM'

        else:
            assessment = 'GOOD HEADROOM'

        stats[f'{side}_range_assessment'] = assessment

    return df, stats


def plot_results(recordings):

    # Original timing and gyroscope plots
    fig, axes = plt.subplots(
        len(recordings),
        3,
        squeeze=False,
        figsize=(15, 3.5 * len(recordings))
    )

    for row, (condition, df) in enumerate(
        recordings.items()
    ):

        ax = axes[row, 0]

        ax.plot(
            df['elapsed_s'],
            df['dt_ms'],
            linewidth=0.8
        )

        ax.axhline(
            EXPECTED_INTERVAL_MS,
            linestyle='--',
            label='Nominal 16 ms'
        )

        ax.set(
            title=f'{condition}: output intervals',
            xlabel='Time (s)',
            ylabel='Interval (ms)'
        )

        ax.legend()

        for col, side in enumerate(
            ('left', 'right'), 1
        ):

            ax = axes[row, col]

            for axis in 'xyz':

                ax.plot(
                    df['elapsed_s'],
                    df[f'{side}_g_{axis}'],
                    label=axis,
                    linewidth=0.8
                )

            repeated = df[df[f'{side}_repeated']]

            ax.scatter(
                repeated['elapsed_s'],
                repeated[f'{side}_g_x'],
                marker='x',
                color='red',
                s=18,
                label='Repeated XYZ (marked on X)'
            )

            ax.set(
                title=f'{condition}: {side} gyro',
                xlabel='Time (s)',
                ylabel='Angular velocity (deg/s)'
            )

            ax.legend(fontsize=8)

    fig.tight_layout()

    return fig


def plot_accelerometers(recordings):

    fig, axes = plt.subplots(
        len(recordings),
        2,
        squeeze=False,
        figsize=(15, 3.5 * len(recordings))
    )

    for row, (condition, df) in enumerate(
        recordings.items()
    ):

        for col, side in enumerate(('left', 'right')):

            ax = axes[row, col]

            for axis in 'xyz':

                values = df[f'{side}_a_{axis}']

                ax.plot(
                    df['elapsed_s'],
                    values,
                    label=axis,
                    linewidth=0.8
                )

                # Highlight potentially clipped samples
                clipped = (
                    values.abs() >= ACC_SATURATION_G
                )

                ax.scatter(
                    df.loc[clipped, 'elapsed_s'],
                    values[clipped],
                    color='red',
                    marker='x',
                    s=25,
                    zorder=5
                )

            # Full-scale limits
            ax.axhline(
                ACC_FULL_SCALE_G,
                color='red',
                linestyle='--',
                label='Full-scale limit'
            )

            ax.axhline(
                -ACC_FULL_SCALE_G,
                color='red',
                linestyle='--'
            )

            # Near-saturation thresholds
            ax.axhline(
                ACC_NEAR_LIMIT_G,
                color='orange',
                linestyle=':',
                label='Near saturation'
            )

            ax.axhline(
                -ACC_NEAR_LIMIT_G,
                color='orange',
                linestyle=':'
            )

            # Highlight regions near saturation
            ax.axhspan(
                ACC_NEAR_LIMIT_G,
                ACC_FULL_SCALE_G,
                color='orange',
                alpha=0.1
            )

            ax.axhspan(
                -ACC_FULL_SCALE_G,
                -ACC_NEAR_LIMIT_G,
                color='orange',
                alpha=0.1
            )

            peak = df[f'{side}_accel_peak_g'].max()

            saturation_pct = 100 * df[
                f'{side}_accel_saturated'
            ].mean()

            ax.set(
                title=(
                    f'{condition}: {side} accelerometer\n'
                    f'Peak = {peak:.3f} g | '
                    f'Potential saturation = '
                    f'{saturation_pct:.2f}%'
                ),
                xlabel='Time (s)',
                ylabel='Acceleration (g)'
            )

            plot_limit = max(
                ACC_FULL_SCALE_G * 1.1,
                peak * 1.05
            )

            ax.set_ylim(-plot_limit, plot_limit)

            ax.legend(fontsize=8)

    fig.tight_layout()

    return fig


def plot_acceleration_norm(recordings):

    fig, axes = plt.subplots(
        len(recordings),
        2,
        squeeze=False,
        figsize=(15, 3 * len(recordings))
    )

    for row, (condition, df) in enumerate(
        recordings.items()
    ):

        for col, side in enumerate(('left', 'right')):

            ax = axes[row, col]

            ax.plot(
                df['elapsed_s'],
                df[f'{side}_accel_norm_g'],
                linewidth=0.8,
                label='Acceleration magnitude'
            )

            ax.axhline(
                1.0,
                linestyle='--',
                color='black',
                label='Gravity (1 g)'
            )

            ax.set(
                title=f'{condition}: {side} acceleration norm',
                xlabel='Time (s)',
                ylabel='Acceleration magnitude (g)'
            )

            ax.legend(fontsize=8)

    fig.tight_layout()

    return fig


def plot_magnetometers(recordings):
    fig, axes = plt.subplots(
        len(recordings), 2, squeeze=False,
        figsize=(15, 3.5 * len(recordings))
    )

    for row, (condition, df) in enumerate(recordings.items()):
        for col, side in enumerate(('left', 'right')):
            ax = axes[row, col]

            for axis in 'xyz':
                ax.plot(
                    df['elapsed_s'],
                    df[f'{side}_m_{axis}'],
                    label=axis.upper(),
                    linewidth=0.8
                )

            ax.set(
                title=f'{condition}: {side} magnetometer',
                xlabel='Time (s)',
                ylabel='Magnetic field (µT)'
            )
            ax.legend(fontsize=8)

    fig.tight_layout()
    return fig


def print_accelerometer_summary(summaries):

    summary = pd.DataFrame(summaries.values())

    columns = ['condition']

    for side in ('left', 'right'):

        columns.extend([
            f'{side}_peak_abs_accel_g',
            f'{side}_p99_accel_g',
            f'{side}_near_limit_pct',
            f'{side}_saturation_count',
            f'{side}_saturation_pct',
            f'{side}_range_assessment'
        ])

    print('\nACCELEROMETER RANGE SUMMARY')
    print('=' * 70)

    print(
        summary[columns]
        .round(3)
        .to_string(index=False)
    )

    print('\nRANGE ASSESSMENT')

    for condition, stats in summaries.items():

        for side in ('left', 'right'):

            peak = stats[f'{side}_peak_abs_accel_g']

            count = stats[f'{side}_saturation_count']

            assessment = stats[f'{side}_range_assessment']

            print(
                f'{condition:12s} | '
                f'{side:5s} | '
                f'Peak: {peak:.3f} g | '
                f'Potentially clipped rows: {count} | '
                f'{assessment}'
            )


def main():

    ports = list(list_ports.comports())

    for p in ports:
        print(f'{p.device}: {p.description}')

    port = input(
        'Arduino serial port '
        '(e.g. COM3 or /dev/ttyACM0): '
    ).strip()

    folder = Path(
        'imu_diagnostics_'
        + datetime.now().strftime('%Y%m%d_%H%M%S')
    )

    folder.mkdir(exist_ok=True)

    recordings = {}
    summaries = {}

    try:

        with serial.Serial(
            port,
            BAUD_RATE,
            timeout=0.2
        ) as ser:

            print(
                'Allow Arduino startup and '
                'load-cell calibration to finish.'
            )

            print(
                f'Accelerometer range: '
                f'+/-{ACC_FULL_SCALE_G} g'
            )

            input('When Arduino is ready, press Enter...')

            while True:

                choice = input(
                    '\n1 Stationary'
                    ' | 2 Slow'
                    ' | 3 Rapid'
                    ' | 4 Compare'
                    ' | q Quit: '
                ).strip().lower()

                if choice == 'q':
                    break

                if choice == '4':

                    if not recordings:

                        print('No recordings yet.')
                        continue

                    print(
                        pd.DataFrame(summaries.values())
                        .round(3)
                        .to_string(index=False)
                    )

                    print_accelerometer_summary(summaries)

                    # Original diagnostic plots
                    fig_gyro = plot_results(recordings)

                    fig_gyro.savefig(
                        folder / 'comparison.png',
                        dpi=150
                    )

                    # Accelerometer saturation plots
                    fig_accel = plot_accelerometers(
                        recordings
                    )

                    fig_accel.savefig(
                        folder / 'accelerometer_saturation.png',
                        dpi=150
                    )

                    # Acceleration magnitude plots
                    fig_norm = plot_acceleration_norm(
                        recordings
                    )

                    fig_norm.savefig(
                        folder / 'acceleration_norm.png',
                        dpi=150
                    )

                    # Magnetometer XYZ plots
                    fig_mag = plot_magnetometers(recordings)
                    fig_mag.savefig(
                        folder / 'magnetometer.png',
                        dpi=150
                    )

                    plt.show()

                    plt.close('all')

                    continue

                if choice not in CONDITIONS:
                    continue

                condition = CONDITIONS[choice]

                df = record(
                    ser,
                    condition,
                    DURATION
                )

                if len(df) < 2:

                    print(
                        'Insufficient valid data; '
                        'check the serial connection.'
                    )

                    continue

                df, stats = analyse(df, condition)

                recordings[condition] = df
                summaries[condition] = stats

                stamp = datetime.now().strftime(
                    '%H%M%S_%f'
                )

                df.to_csv(
                    folder / f'{condition}_{stamp}.csv',
                    index=False
                )

                pd.DataFrame(
                    summaries.values()
                ).to_csv(
                    folder / 'summary.csv',
                    index=False
                )

                print(pd.Series(stats).to_string())

                print_accelerometer_summary({
                    condition: stats
                })

    except (
        serial.SerialException,
        KeyboardInterrupt
    ) as exc:

        print(f'Acquisition stopped: {exc}')

    print(f'Results saved in {folder.resolve()}')


if __name__ == '__main__':
    main()
