import time
from pathlib import Path
from datetime import datetime
import serial
from serial.tools import list_ports
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

BAUD_RATE = 115200
DURATION = 30  # seconds per recording
EXPECTED_INTERVAL_MS = 16  # Arduino integer division: 1000/60
CONDITIONS = {'1': 'stationary', '2': 'slow', '3': 'rapid'}
COLUMNS = ['timestamp_ms', 'front_weight', 'back_weight',
           'left_distance', 'right_distance'] + [
    f'{side}_{sensor}_{axis}' for side in ('left', 'right')
    for sensor in ('a', 'g', 'm') for axis in ('x', 'y', 'z')]


def record(ser, condition, duration):
    input(f'Prepare for {condition} movement. Press Enter to start...')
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
            values = [float(x) for x in raw.decode('ascii').strip().split(',')]
            if len(values) != len(COLUMNS) or not np.isfinite(values).all():
                raise ValueError('Invalid row')
            rows.append(values + [time.monotonic() - start])
        except (ValueError, UnicodeError):
            rejected += 1
    df = pd.DataFrame(rows, columns=COLUMNS + ['host_elapsed_s'])
    print(f'Collected {len(df)} rows; rejected {rejected} lines.')
    return df


def analyse(df, condition):
    df = df.copy()
    # Account for the 32-bit millis() rollover.
    dt = df['timestamp_ms'].diff()
    dt = dt.mask(dt < -(2**31), dt + 2**32)
    valid = dt > 0
    df['dt_ms'] = dt.where(valid)
    intervals = df['dt_ms'].dropna()
    df['elapsed_s'] = df['dt_ms'].fillna(0).cumsum() / 1000
    stats = {'condition': condition, 'rows': len(df),
             'valid_intervals': len(intervals),
             'invalid_intervals': int((dt.notna() & ~valid).sum()),
             'frequency_hz': 1000 / intervals.mean(),
             'mean_dt_ms': intervals.mean(),
             'std_dt_ms': intervals.std(ddof=0),
             'min_dt_ms': intervals.min(), 'max_dt_ms': intervals.max(),
             'p95_dt_ms': intervals.quantile(.95),
             'long_interval_pct': 100 * (intervals > 1.5 * EXPECTED_INTERVAL_MS).mean()}
    for side in ('left', 'right'):
        gyro = df[[f'{side}_g_{a}' for a in 'xyz']]
        repeated = gyro.eq(gyro.shift()).all(axis=1)
        df[f'{side}_repeated'] = repeated & valid
        stats[f'{side}_repeated_pct'] = 100 * repeated[valid].mean()
        stats[f'{side}_repeated_count'] = int((repeated & valid).sum())
        stats[f'{side}_peak_abs_dps'] = gyro.abs().max().max()
    return df, stats


def plot_results(recordings):
    fig, axes = plt.subplots(len(recordings), 3, squeeze=False,
                             figsize=(15, 3.5 * len(recordings)))
    for row, (condition, df) in enumerate(recordings.items()):
        ax = axes[row, 0]
        ax.plot(df['elapsed_s'], df['dt_ms'], linewidth=.8)
        ax.axhline(EXPECTED_INTERVAL_MS, linestyle='--', label='Nominal 16 ms')
        ax.set(title=f'{condition}: output intervals', xlabel='Time (s)', ylabel='Interval (ms)')
        ax.legend()
        for col, side in enumerate(('left', 'right'), 1):
            ax = axes[row, col]
            for axis in 'xyz':
                ax.plot(df['elapsed_s'], df[f'{side}_g_{axis}'], label=axis, linewidth=.8)
            repeated = df[df[f'{side}_repeated']]
            ax.scatter(repeated['elapsed_s'], repeated[f'{side}_g_x'],
                       marker='x', color='red', s=18, label='Repeated XYZ (marked on X)')
            ax.set(title=f'{condition}: {side} gyro', xlabel='Time (s)', ylabel='Angular velocity (deg/s)')
            ax.legend(fontsize=8)
    fig.tight_layout()
    return fig


def main():
    ports = list(list_ports.comports())
    for p in ports:
        print(f'{p.device}: {p.description}')
    port = input('Arduino serial port (e.g. COM3 or /dev/ttyACM0): ').strip()
    folder = Path('imu_diagnostics_' + datetime.now().strftime('%Y%m%d_%H%M%S'))
    folder.mkdir(exist_ok=True)
    recordings, summaries = {}, {}
    try:
        with serial.Serial(port, BAUD_RATE, timeout=.2) as ser:
            print('Allow Arduino startup and load-cell calibration to finish.')
            input('When Arduino is ready, press Enter...')
            while True:
                choice = input('\n1 Stationary | 2 Slow | 3 Rapid | 4 Compare | q Quit: ').strip().lower()
                if choice == 'q':
                    break
                if choice == '4':
                    if not recordings:
                        print('No recordings yet.')
                        continue
                    print(pd.DataFrame(summaries.values()).round(3).to_string(index=False))
                    fig = plot_results(recordings)
                    fig.savefig(folder / 'comparison.png', dpi=150)
                    plt.show()
                    plt.close(fig)
                    continue
                if choice not in CONDITIONS:
                    continue
                condition = CONDITIONS[choice]
                df = record(ser, condition, DURATION)
                if len(df) < 2:
                    print('Insufficient valid data; check the serial connection.')
                    continue
                df, stats = analyse(df, condition)
                recordings[condition], summaries[condition] = df, stats
                stamp = datetime.now().strftime('%H%M%S_%f')
                df.to_csv(folder / f'{condition}_{stamp}.csv', index=False)
                pd.DataFrame(summaries.values()).to_csv(folder / 'summary.csv', index=False)
                print(pd.Series(stats).to_string())
    except (serial.SerialException, KeyboardInterrupt) as exc:
        print(f'Acquisition stopped: {exc}')
    print(f'Results saved in {folder.resolve()}')


if __name__ == '__main__':
    main()
