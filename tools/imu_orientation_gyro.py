"""Version: 2.0
Description: Compute relative IMU orientation using gyroscope integration only.
"""
import os
import sys
import json
import math
import numpy as np
from scipy.spatial.transform import Rotation

MILLISECOND_TO_SECOND_CONVERSION = 1000
MAX_DT = 0.5
CONFIG_FILENAME = os.path.join(
    os.path.dirname(os.path.abspath(__file__)),
    '../calibration/imu_calibration/cal_data.json',
)
sys.path.append(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))


class IMUQuaternionTrackerGyro:
    def __init__(self, name='left', config_file=CONFIG_FILENAME, use_offset=False):
        self.name = name
        self.use_offset = use_offset
        self.load_calibration_data(config_file)
        self.reset()

    def load_calibration_data(self, file):
        with open(file, 'r', encoding='utf-8') as f:
            data = json.load(f)[self.name]
        self.gOffset = data['gOffset']
        self._bias = np.array([self.gOffset[a] for a in 'xyz'], dtype=float)
        if not np.isfinite(self._bias).all():
            raise ValueError('Non-finite gyro calibration offset')
        self.heading_offset = Rotation.from_euler(
            'z', -data.get('heading_offset', 0), degrees=True
        )

    def reset(self):
        """Set the current pose as the relative origin on the next sample."""
        self.q = np.array([1., 0., 0., 0.])
        self.previous_time = None

    def clean_data(self, value):
        value = float(str(value).strip())
        if not math.isfinite(value):
            raise ValueError('Non-finite sensor value')
        return value

    def get_imu_data(self, values):
        """Parse timestamp (ms) and gyro (deg/s); ignore accel and mag."""
        stamp = self.clean_data(values[0])
        gyro = np.radians(np.array(list(map(self.clean_data, values[4:7]))) - self._bias)
        dt = 0.0 if self.previous_time is None else (
            stamp - self.previous_time
        ) / MILLISECOND_TO_SECOND_CONVERSION
        self.previous_time = stamp
        return dt, gyro

    def update(self, dt, gyro):
        """Integrate body-frame angular velocity; quaternion is scalar-first."""
        if 0 < dt <= MAX_DT:
            current = Rotation.from_quat(self.q[[1, 2, 3, 0]])
            increment = Rotation.from_rotvec(gyro * dt)
            self.q = (current * increment).as_quat()[[3, 0, 1, 2]]
        return self.q.copy()

    def get_quaternion(self, line):
        values = line.split(',') if isinstance(line, str) else line
        if len(values) not in (7, 10):
            print(f'Incorrect number of variables passed: {values}')
            return None
        try:
            dt, gyro = self.get_imu_data(values)
        except (ValueError, TypeError) as e:
            print(f'Failed to convert sensor data: {e}')
            return None
        q = self.update(dt, gyro)
        if self.use_offset:
            q = self.apply_heading_offset(q)
        return q.tolist()

    def apply_heading_offset(self, q):
        rotation = Rotation.from_quat(np.asarray(q)[[1, 2, 3, 0]])
        return (self.heading_offset * rotation).as_quat()[[3, 0, 1, 2]]

    def get_z_heading(self, rotation):
        z_direction = rotation.apply([0., 0., 1.])
        return np.degrees(np.arctan2(z_direction[1], z_direction[0])) % 360


def poll_serial_port():
    from tools.serial_parser import SerialParser
    ser = SerialParser()
    tracker = IMUQuaternionTracker()
    while True:
        line = ser.get_serial_line()
        if line is None:
            continue
        quaternion = tracker.get_quaternion(line)
        if quaternion is not None:
            print([quaternion])


if __name__ == '__main__':
    poll_serial_port()
