"""
Version: 2.0
Description: Compute IMU orientation using accelerometer and gyroscope only.
"""

import os
import sys
import json
import math
import numpy as np
from ahrs.filters import Madgwick
from scipy.spatial.transform import Rotation

MILLISECOND_TO_SECOND_CONVERSION = 1000
CONFIG_FILENAME = os.path.join(
    os.path.dirname(os.path.abspath(__file__)),
    "../calibration/imu_calibration/cal_data.json",
)

sys.path.append(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from tools.serial_parser import SerialParser


class IMUQuaternionTracker6axis:
    STARTING_GAIN = 0.9
    SETTLED_GAIN = 0.2

    def __init__(self, name="left", config_file=CONFIG_FILENAME, use_offset=True):
        self.filter = Madgwick(gain=self.STARTING_GAIN)
        self.q = np.array([1.0, 0.0, 0.0, 0.0])
        self.name = name
        self.load_calibration_data(config_file)
        self.previous_time = None
        self.use_offset = use_offset

    def load_calibration_data(self, file):
        """Load accelerometer and gyroscope calibration data."""
        with open(file, "r", encoding="utf-8") as f:
            data = json.load(f)[self.name]

        self.accOffset = data["accOffset"]
        self.accScale = data["accScale"]
        self.gOffset = data["gOffset"]
        self.heading_offset = Rotation.from_euler(
            "z", -data.get("heading_offset", 0), degrees=True
        )

    def clean_data(self, value):
        """Parse a finite numeric value without altering its contents."""
        value = float(str(value).strip())
        if not math.isfinite(value):
            raise ValueError("Non-finite sensor value")
        return value

    def get_imu_data(self, values):
        """Read and calibrate accelerometer and gyroscope data only."""
        time, ax, ay, az, gx, gy, gz = map(self.clean_data, values[:7])

        axCal = (ax - self.accOffset["x"]) * self.accScale["x"]
        ayCal = (ay - self.accOffset["y"]) * self.accScale["y"]
        azCal = (az - self.accOffset["z"]) * self.accScale["z"]

        gxCal = math.radians(gx - self.gOffset["x"])
        gyCal = math.radians(gy - self.gOffset["y"])
        gzCal = math.radians(gz - self.gOffset["z"])

        gyro_data = np.array([gxCal, gyCal, gzCal])
        acc_data = np.array([axCal, ayCal, azCal])

        dt = 0.0 if self.previous_time is None else (
            time - self.previous_time
        ) / MILLISECOND_TO_SECOND_CONVERSION
        self.previous_time = time

        return dt, gyro_data, acc_data

    def update(self, dt, gyro, accel) -> np.ndarray:
        """Compute quaternion using the 6-axis Madgwick filter."""
        if 0 < dt <= 0.5:
            self.q = self.filter.updateIMU(
                self.q, gyr=gyro, acc=accel, dt=dt
            )
        return self.q

    def get_quaternion(self, line):
        values = line.split(",") if isinstance(line, str) else line

        if len(values) not in (7, 10):
            print(f"Incorrect number of variables passed: {values}")
            return

        try:
            dt, gyro, accel = self.get_imu_data(values)
        except ValueError as e:
            print(f"Failed to convert to float with error: {e}")
            return

        q = self.update(dt, gyro, accel)

        if self.use_offset:
            q = self.apply_heading_offset(q)

        return [round(float(value), 5) for value in q]

    def set_gain(self, gain=SETTLED_GAIN):
        """Update gain of Madgwick filter."""
        print(f"IMU {self.name} gain updated to {gain}")
        self.filter.gain = gain

    def apply_heading_offset(self, q):
        rotation = Rotation.from_quat(q, scalar_first=True)
        corrected_rotation = self.heading_offset * rotation
        return corrected_rotation.as_quat(scalar_first=True)

    def get_z_heading(self, rotation):
        z_direction = rotation.apply([0.0, 0.0, 1.0])
        heading = np.degrees(np.arctan2(z_direction[1], z_direction[0]))
        return heading % 360


def poll_serial_port():
    """Read serial port and print quaternions."""
    ser = SerialParser()
    tracker = IMUQuaternionTracker()

    while True:
        line = ser.get_serial_line()
        if line is None:
            continue

        quaternion = tracker.get_quaternion(line)
        if quaternion is None:
            print("Failed to retrieve quaternion")
            continue

        print([quaternion])


if __name__ == "__main__":
    poll_serial_port()
