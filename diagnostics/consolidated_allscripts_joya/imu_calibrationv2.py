"""
imu_calibration.py — calibration using the continuous stream_sensors.ino firmware.

Based on the supplied imu_calibration.py (Michael Boucouvalas, v1.5).
Keep BOTH tools connected; select the tool to calibrate in the GUI.

Input (23 CSV fields):
  timestamp_ms, front_weight, back_weight, left_distance, right_distance,
  left_ax, left_ay, left_az, left_gx, left_gy, left_gz, left_mx, left_my, left_mz,
  right_ax, right_ay, right_az, right_gx, right_gy, right_gz, right_mx, right_my, right_mz

Arduino units: acceleration in g, angular velocity in deg/s, magnetic field in uT.
No software smoothing, low-pass, median filtering, or resampling.
Stationary means estimate gyro bias; accel and mag share one slow-rotation
capture using independent per-axis min/max calibration. No individual samples
are removed from the calibration calculations. Raw capture CSV is optional.
Output: cal_data.json, with the existing left/right and XYZ dictionary structure.
"""

import csv
import json
from datetime import datetime
import os
import sys
import time
from collections import deque
from pathlib import Path

import numpy as np

AXES = "xyz"
SIDES = ("left", "right")
FIELDS = 23
CAL_FILE = Path(__file__).resolve().with_name("cal_data.json")
GYRO_SECONDS = 30.0
ROTATION_MIN_SECONDS = 30.0
ROTATION_MAX_SECONDS = 180.0
# Approximate angular travel about each physical gyro axis, for coverage guidance.
# This is not a calibrated attitude estimate, and does not modify accel/mag data.
ROTATION_TARGET_DEG = 270.0
ROTATION_MIN_DPS = 2.0
ROTATION_MAX_DPS = 60.0
MIN_ROWS_PER_SECOND = 30
STATIC_MAX_STD_G = 0.025
# Practical capture-quality checks, not formal manufacturer specifications.
GYRO_MAX_STD_DPS = 0.5
GYRO_MAX_ABS_MEAN_DPS = 5.0
ACC_MAX_STATIC_NORM_SPREAD_G = 0.06


def xyz(values):
    """Python floats, in the order expected by the existing JSON reader."""
    return dict(zip(AXES, map(float, values)))


def vector(values):
    return np.array([values[a] for a in AXES], dtype=float)


def identity_calibration():
    return {
        "accOffset": xyz([0, 0, 0]),
        "accScale": xyz([1, 1, 1]),
        "gOffset": xyz([0, 0, 0]),
        "magOffset": xyz([0, 0, 0]),
        "magScale": xyz([1, 1, 1]),
    }


def parse_row(line):
    """Return timestamp and two 3x3 arrays (accel, gyro, mag), or None."""
    try:
        fields = line.decode("ascii").strip().split(",")
        if len(fields) != FIELDS:
            return None
        values = np.array([float(v) for v in fields])
        t = values[0]
        if not np.isfinite(values).all() or not (0 <= t < 2**32) or t != int(t):
            return None
        return int(t), {
            "left": values[5:14].reshape(3, 3),
            "right": values[14:23].reshape(3, 3),
        }
    except (UnicodeError, ValueError, OverflowError):
        return None


class StreamReader:
    """Nonblocking line framing; keep partial lines and unwrap millis()."""
    def __init__(self, ser):
        self.ser = ser
        self.buffer = bytearray()
        self.previous = None
        self.elapsed = 0
        self.rejected = 0
        self.discard_partial = True

    def flush(self):
        self.ser.reset_input_buffer()
        self.buffer.clear()
        # A flush can cut a CSV row in half. Ignore through the first newline.
        self.discard_partial = True

    def read(self):
        self.buffer.extend(self.ser.read(self.ser.in_waiting))
        lines = self.buffer.split(b"\n")
        self.buffer = bytearray(lines.pop())
        if len(self.buffer) > 4096:
            self.buffer.clear()
            self.discard_partial = True
            self.rejected += 1
        for line in lines:
            if self.discard_partial:
                self.discard_partial = False
                continue
            item = parse_row(line)
            if item is None:
                self.rejected += 1
                continue
            t, sensors = item
            if self.previous is not None:
                dt = (t - self.previous) & 0xFFFFFFFF
                if dt == 0 or dt >= 2**31:
                    self.rejected += 1
                    continue
                self.elapsed += dt
            self.previous = t
            yield self.elapsed / 1000.0, sensors


def calibrate_gyro(samples):
    """Estimate one zero-rate bias per axis using unfiltered stationary rows."""
    s = np.asarray(samples)
    a, g = s[:, 0, :], s[:, 1, :]
    bias = g.mean(axis=0)
    if (g.std(axis=0).max() > GYRO_MAX_STD_DPS
            or np.abs(bias).max() > GYRO_MAX_ABS_MEAN_DPS
            or np.ptp(np.linalg.norm(a, axis=1)) > ACC_MAX_STATIC_NORM_SPREAD_G
            or a.std(axis=0).max() > STATIC_MAX_STD_G):
        raise ValueError("Movement or excessive noise detected. Keep the tool stationary and retry.")
    return xyz(bias), xyz(g.std(axis=0))


def calibrate_acc(samples):
    """Independent bias and gain from full slow-rotation raw extrema."""
    a = np.asarray(samples)[:, 0, :]
    low, high = a.min(axis=0), a.max(axis=0)
    span = high - low
    if np.any(low > -0.8) or np.any(high < 0.8) or np.any((span < 1.7) | (span > 2.3)):
        raise ValueError(
            f"Inadequate or excessive accel range (g): min={low.round(3)}, max={high.round(3)}. "
            "Rotate slowly in all directions so each axis reaches about -1 g and +1 g."
        )
    norm = np.linalg.norm(a, axis=1)
    if norm.min() < 0.75 or norm.max() > 1.25:
        raise ValueError("Acceleration magnitude departed substantially from 1 g. "
                         "Avoid jerks and translation, then repeat the entire rotation.")
    offset, scale = (high + low) / 2.0, 2.0 / span
    corrected = (a - offset) * scale
    eig = np.linalg.eigvalsh(np.cov(corrected, rowvar=False))
    if eig[-1] <= 0 or eig[0] / eig[-1] < 0.05:
        raise ValueError("Accelerometer orientations did not cover 3D adequately; repeat all-axis rotation.")
    return xyz(offset), xyz(scale), float(np.std(np.linalg.norm(corrected, axis=1)))


def motion_increment(gyro_dps, dt):
    """Approximate dominant-axis angular travel for the on-screen guide only."""
    v = np.asarray(gyro_dps, dtype=float)
    speed = np.linalg.norm(v)
    result = np.zeros(3)
    if 0 < dt <= 0.1 and ROTATION_MIN_DPS <= speed <= ROTATION_MAX_DPS:
        axis = int(np.argmax(np.abs(v)))
        result[axis] = abs(v[axis]) * dt
    return result


def rotation_quality(samples, times, gyro_bias):
    """Check the entire capture; never clip, smooth or selectively fit input samples."""
    rows = np.asarray(samples)
    corrected_gyro = rows[:, 1, :] - vector(gyro_bias)
    times = np.asarray(times)
    if len(rows) < 2 or len(times) != len(rows):
        raise ValueError("Insufficient data for rotation calibration.")
    speed = np.linalg.norm(corrected_gyro, axis=1)
    if np.max(speed) > 90 or np.mean(speed > ROTATION_MAX_DPS) > 0.02:
        raise ValueError("The tool rotated too rapidly. Aim for 10–30 deg/s and repeat the capture.")
    travel = sum(
        (motion_increment(g, dt) for g, dt in zip(corrected_gyro[1:], np.diff(times))),
        np.zeros(3)
    )
    if np.any(travel < ROTATION_TARGET_DEG):
        raise ValueError(f"Insufficient slow rotation about at least one axis (degrees): {travel.round(0)}.")
    return travel


def calibrate_combined(samples, times, gyro_bias):
    """Compute BOTH calibrations from exactly the same unfiltered capture."""
    travel = rotation_quality(samples, times, gyro_bias)
    ao, ac, astd = calibrate_acc(samples)
    mo, mc, mstd = calibrate_mag(samples)
    return {"accOffset": ao, "accScale": ac, "magOffset": mo, "magScale": mc}, astd, mstd, travel


def save_raw_csv(directory, side, kind, times, rows):
    """Optional diagnostic export; timestamps are unwrapped device-relative seconds."""
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    path = directory / f"{side}_{kind}_{stamp}.csv"
    header = ["device_elapsed_s"] + [
        f"{sensor}_{axis}_{unit}"
        for sensor, unit in (("acc", "g"), ("gyro", "dps"), ("mag", "uT"))
        for axis in AXES
    ]
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(header)
        writer.writerows([float(t), *map(float, np.asarray(row).ravel())] for t, row in zip(times, rows))
    return path


def calibrate_mag(samples):
    """Original diagonal hard/soft-iron model, on unfiltered uT measurements."""
    m = np.asarray(samples)[:, 2, :]
    low, high = m.min(axis=0), m.max(axis=0)
    span = high - low
    if np.any(span < 10.0):
        raise ValueError("Insufficient magnetic range on one or more axes. Rotate in all directions.")
    offset = (high + low) / 2.0
    scale = 2.0 / span
    corrected = (m - offset) * scale
    # Reject grossly one-plane/incomplete rotations. This is NOT an ellipsoid fit.
    eig = np.linalg.eigvalsh(np.cov(corrected, rowvar=False))
    if eig[-1] <= 0 or eig[0] / eig[-1] < 0.05:
        raise ValueError("Magnetic rotation did not cover 3D adequately; repeat all-axis rotation.")
    if np.any(np.abs(m) >= 395):
        raise ValueError("Possible magnetometer clipping near +/-400 uT. Check interference.")
    return xyz(offset), xyz(scale), float(np.std(np.linalg.norm(corrected, axis=1)))


def apply_calibration(raw, cal):
    # Input and output acceleration g; gyro deg/s; mag normalized after calibration.
    return np.array([
        (raw[0] - vector(cal["accOffset"])) * vector(cal["accScale"]),
        raw[1] - vector(cal["gOffset"]),
        (raw[2] - vector(cal["magOffset"])) * vector(cal["magScale"]),
    ])


def save_json(path, entries):
    """Merge only completed sides, preserve other entries and back up old JSON."""
    path = Path(path)
    if path.exists():
        original = path.read_bytes()
        existing = json.loads(original)
        if not isinstance(existing, dict):
            raise ValueError("Existing calibration JSON is not an object. No file changed.")
        # Never silently overwrite the original backup.
        backup = path.with_name(path.name + ".bak")
        if not backup.exists():
            backup.write_bytes(original)
    else:
        existing = {}
    existing.update(entries)
    temp = path.with_suffix(path.suffix + ".tmp")
    with temp.open("w", encoding="utf-8") as f:
        json.dump(existing, f, indent=4, allow_nan=False)
        f.write("\n")
    os.replace(temp, path)


def main():
    # GUI/serial imports confined to main so numerical functions can be tested.
    import serial
    from PyQt5 import QtCore, QtWidgets
    import pyqtgraph as pg

    # Keep the same config location/convention used by the supplied script.
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))
    from update_config import load_config
    cfg = load_config()
    port, baud = cfg["serial_port"], int(cfg["baud_rate"])

    app = QtWidgets.QApplication(sys.argv)
    try:
        ser = serial.Serial(port, baud, timeout=0)
    except serial.SerialException as e:
        QtWidgets.QMessageBox.critical(None, "Serial error", str(e))
        return 1

    class CalibrationWindow(QtWidgets.QWidget):
        def __init__(self):
            super().__init__()
            self.setWindowTitle("IMU calibration — stream_sensors.ino")
            self.resize(1250, 900)
            self.reader = StreamReader(ser)
            self.reader.flush()
            self.side = "left"
            self.cal = {s: identity_calibration() for s in SIDES}
            # Do not load legacy calibration automatically (possibly wrong units/settings).
            self.done = {s: set() for s in SIDES}
            self.saved = set()
            self.capture = None
            # Completed rotation clouds are kept separately from rolling live history.
            self.rotation_cloud = {side: None for side in SIDES}
            self.raw_dir = CAL_FILE.parent / ("imu_calibration_raw_" + datetime.now().strftime("%Y%m%d_%H%M%S"))
            self.latest = None
            self.last_received = None
            self.history = deque(maxlen=2000)
            self.last_render = 0
            layout = QtWidgets.QVBoxLayout(self)
            top = QtWidgets.QHBoxLayout()
            top.addWidget(QtWidgets.QLabel("Tool:"))
            self.selector = QtWidgets.QComboBox()
            self.selector.addItems(SIDES)
            self.selector.currentTextChanged.connect(self.switch_side)
            top.addWidget(self.selector)
            self.raw_view = QtWidgets.QCheckBox("Show raw values")
            top.addWidget(self.raw_view)
            self.live_scatter = QtWidgets.QCheckBox("Live scatter instead of captured rotation")
            top.addWidget(self.live_scatter)
            self.save_csv = QtWidgets.QCheckBox("Save raw CSV captures")
            top.addWidget(self.save_csv)
            self.status = QtWidgets.QLabel("Waiting for valid CSV from Arduino…")
            top.addWidget(self.status, 1)
            layout.addLayout(top)

            self.progress = QtWidgets.QLabel("Warm up both IMUs before calibrating.")
            self.progress.setWordWrap(True)
            layout.addWidget(self.progress)
            grid = QtWidgets.QGridLayout()
            layout.addLayout(grid, 1)
            self.scatter = {}
            self.plots = {}
            self.gyro_lines = {}
            for row, group in enumerate(("acc", "mag", "gyro")):
                for col, pair in enumerate(("xy", "yz", "xz") if group != "gyro" else AXES):
                    key = group + pair
                    p = pg.PlotWidget()
                    p.showGrid(x=True, y=True, alpha=0.25)
                    grid.addWidget(p, row, col)
                    self.plots[key] = p
                    if group == "gyro":
                        p.setTitle(f"Gyro {pair.upper()}")
                        p.setLabel("bottom", "Time", units="s")
                        p.setLabel("left", "Angular velocity", units="deg/s")
                        self.gyro_lines[pair] = p.plot(pen=pg.mkPen("#63aaff", width=1.5))
                        p.addItem(pg.InfiniteLine(pos=0, angle=0, pen=pg.mkPen("#808080")))
                    else:
                        p.setAspectLocked(True)
                        item = pg.ScatterPlotItem(size=4, pen=None, brush=pg.mkBrush(
                            (75, 190, 255, 150) if group == "acc" else (255, 190, 80, 150)))
                        p.addItem(item)
                        self.scatter[key] = item

            self.norm_label = QtWidgets.QLabel("")
            layout.addWidget(self.norm_label)
            self.attitude_label = QtWidgets.QLabel("Unfused tilt/heading diagnostic (not tool orientation)")
            layout.addWidget(self.attitude_label)
            # Keep a separate optional magnetic-direction display like the original.
            self.mag_window = None
            try:
                import pyqtgraph.opengl as gl
                self.mag_window = gl.GLViewWidget()
                self.mag_window.setWindowTitle("Magnetic direction — unit sphere")
                self.mag_window.resize(600, 600)
                self.mag_window.setCameraPosition(distance=3, elevation=30, azimuth=45)
                mesh = gl.MeshData.sphere(rows=20, cols=30, radius=1)
                self.mag_window.addItem(gl.GLMeshItem(
                    meshdata=mesh, smooth=True, color=(0.3, 0.3, 0.3, 0.15),
                    shader="shaded", glOptions="translucent"))
                for i, color in enumerate(((1,0,0,1), (0,1,0,1), (0,0,1,1))):
                    end = np.eye(3)[i] * 1.2
                    self.mag_window.addItem(gl.GLLinePlotItem(
                        pos=np.array([[0,0,0], end]), color=color, width=2))
                self.arrow = gl.GLLinePlotItem(pos=np.zeros((2, 3)), color=(1,0.6,0,1), width=3)
                self.mag_window.addItem(self.arrow)
            except ImportError:
                pass

            controls = QtWidgets.QHBoxLayout()
            layout.addLayout(controls)
            self.gyro_button = QtWidgets.QPushButton("Calibrate gyro (30 s)")
            self.rotation_button = QtWidgets.QPushButton("Start accel + mag rotation")
            self.cancel_button = QtWidgets.QPushButton("Cancel capture")
            self.save_button = QtWidgets.QPushButton("Save calibration JSON")
            self.view_button = QtWidgets.QPushButton("3D magnetic direction")
            for b in (self.gyro_button, self.rotation_button,
                      self.cancel_button, self.save_button, self.view_button):
                controls.addWidget(b)
            self.gyro_button.clicked.connect(self.start_gyro)
            self.rotation_button.clicked.connect(self.toggle_rotation)
            self.cancel_button.clicked.connect(self.cancel_capture)
            self.save_button.clicked.connect(self.save)
            self.view_button.clicked.connect(self.show_mag)
            self.view_button.setEnabled(self.mag_window is not None)
            self.timer = QtCore.QTimer(self)
            self.timer.timeout.connect(self.tick)
            self.timer.start(10)
            self.refresh_controls()

        def show_mag(self):
            if self.mag_window is not None:
                self.mag_window.show()

        def info(self, title, message):
            QtWidgets.QMessageBox.information(self, title, message)

        def warn(self, message):
            QtWidgets.QMessageBox.warning(self, "Calibration", message)

        def confirm(self, title, text):
            return QtWidgets.QMessageBox.question(
                self, title, text, QtWidgets.QMessageBox.Ok | QtWidgets.QMessageBox.Cancel
            ) == QtWidgets.QMessageBox.Ok

        def clear_history(self, *_):
            self.history.clear()

        def switch_side(self, side):
            self.side = side
            self.clear_history()
            self.latest = None
            self.progress.setText(f"Selected {side} tool. Calibrate it in its final mounting.")
            self.refresh_controls()

        def refresh_controls(self):
            job = self.capture is not None
            rotation_job = job and self.capture["kind"] == "rotation"
            self.selector.setEnabled(not job)
            self.gyro_button.setEnabled(not job)
            self.rotation_button.setEnabled(rotation_job or (not job and "gyro" in self.done[self.side]))
            self.rotation_button.setText("Finish accel + mag" if rotation_job else "Start accel + mag rotation")
            self.save_csv.setEnabled(not job)
            self.cancel_button.setEnabled(job)
            ready = any(self.done[s] == {"gyro", "acc", "mag"} and s not in self.saved for s in SIDES)
            self.save_button.setEnabled(not job and ready)
            txt = " | ".join(f"{s}: {len(self.done[s])}/3 calibrated" +
                             (" (saved)" if s in self.saved else "") for s in SIDES)
            self.status.setText(txt)

        def begin_capture(self, kind, duration):
            if self.last_received is None or time.monotonic() - self.last_received > 2:
                self.warn("No recent valid serial data. Check the Arduino is running the continuous 23-field sketch.")
                return False
            self.reader.flush()
            self.clear_history()
            self.capture = {"kind": kind, "duration": duration, "start": time.monotonic(),
                            "rows": [], "times": [], "side": self.side,
                            "travel": np.zeros(3), "save_csv": self.save_csv.isChecked()}
            self.refresh_controls()
            return True

        def start_gyro(self):
            if self.confirm("Gyroscope bias", f"Keep the {self.side} tool completely stationary. "
                            "Allow the IMU to warm up first. Press OK for a 30-second raw capture."):
                self.begin_capture("gyro", GYRO_SECONDS)

        def toggle_rotation(self):
            if self.capture is not None and self.capture["kind"] == "rotation":
                self.finish_capture()
                return
            if "gyro" not in self.done[self.side]:
                self.warn("Calibrate the stationary gyroscope first.")
                return
            if self.confirm("Combined accelerometer and magnetometer",
                            f"Rotate the {self.side} tool slowly around its physical X, Y and Z axes. "
                            "Aim for roughly one full turn about each axis (or several back-and-forth "
                            "turns if cables restrict rotation). Keep speed around 10–30 deg/s. "
                            "Vary the tilt so every acceleration axis reaches approximately +1 g and -1 g; "
                            "do not simply spin around a vertical axis. Avoid translation, jerks and "
                            "changing magnetic fields. Pause briefly at the extreme orientations. "
                            "Record for at least 30 seconds (typically 60–120 s); click Finish when "
                            "all three angular-travel indicators reach their targets."):
                self.live_scatter.setChecked(False)
                self.begin_capture("rotation", ROTATION_MAX_SECONDS)

        def cancel_capture(self):
            self.capture = None
            self.clear_history()
            self.refresh_controls()
            self.progress.setText("Capture cancelled; previously completed parameters and rotation cloud unchanged.")

        def mark_done(self, *kinds):
            self.done[self.side].update(kinds)
            self.saved.discard(self.side)
            self.refresh_controls()

        def finish_capture(self):
            c = self.capture
            if c is None:
                return
            elapsed = time.monotonic() - c["start"]
            rotation = c["kind"] == "rotation"
            required = ROTATION_MIN_SECONDS if rotation else GYRO_SECONDS
            min_rows = int(required * MIN_ROWS_PER_SECOND)
            span = c["times"][-1] - c["times"][0] if len(c["times"]) >= 2 else 0
            enough = elapsed >= required - 0.05 and len(c["rows"]) >= min_rows and span >= 0.85 * required
            if rotation:
                enough = enough and bool(np.all(c["travel"] >= ROTATION_TARGET_DEG))
                # Keep collecting if user presses Finish before coverage is sufficient.
                if not enough and elapsed < ROTATION_MAX_SECONDS:
                    self.progress.setText("Continue slow rotation until X, Y and Z reach their targets.")
                    return
            self.capture = None
            self.refresh_controls()
            # Export even if quality checks fail, so a rejected capture can be diagnosed.
            if c["save_csv"] and c["rows"]:
                try:
                    path = save_raw_csv(self.raw_dir, c["side"], c["kind"], c["times"], c["rows"])
                    print(f"Saved unfiltered capture: {path}")
                except OSError as exc:
                    self.warn(f"Could not save optional raw CSV: {exc}")
            if not enough:
                self.warn("Insufficient valid data, device-time coverage, or angular travel. "
                          "Repeat the capture; calibration parameters have not changed.")
                return
            cal = self.cal[c["side"]]
            try:
                if not rotation:
                    bias, std = calibrate_gyro(c["rows"])
                    cal["gOffset"] = bias
                    self.mark_done("gyro")
                    self.info("Gyroscope complete", f"Bias (deg/s): {bias}\n"
                              f"Stationary standard deviation (deg/s): {std}")
                else:
                    values, astd, mstd, travel = calibrate_combined(c["rows"], c["times"], cal["gOffset"])
                    # Update both atomically only after both calibrations pass.
                    cal.update(values)
                    self.rotation_cloud[c["side"]] = np.asarray(c["rows"]).copy()
                    self.live_scatter.setChecked(False)
                    self.mark_done("acc", "mag")
                    self.info("Combined calibration complete",
                              f"Accelerometer offsets (g): {values['accOffset']}\n"
                              f"Independent accel gains: {values['accScale']}\n"
                              f"Magnetometer offsets (uT): {values['magOffset']}\n"
                              f"Independent mag gains (1/uT): {values['magScale']}\n"
                              f"Corrected accel magnitude SD: {astd:.4f} g\n"
                              f"Corrected mag magnitude SD: {mstd:.4f} (normalized)\n"
                              f"Approximate angular travel X/Y/Z: {travel.round(0)} deg\n"
                              "Toggle Show raw values to compare the same captured point cloud.")
                self.progress.setText(f"{c['side']} {c['kind']} complete ({len(c['rows'])} unfiltered rows).")
            except ValueError as e:
                self.warn(str(e))
                self.progress.setText("Calibration not updated; repeat the capture.")
            self.refresh_controls()

        def save(self):
            completed = {s: self.cal[s] for s in SIDES
                         if self.done[s] == {"gyro", "acc", "mag"}}
            if not completed:
                self.warn("Complete stationary gyro and combined accel + mag calibration for at least one tool first.")
                return
            missing = [s for s in SIDES if s not in completed]
            note = f"\nNot recalibrated this session: {', '.join(missing)}. Existing entries for them will be preserved." if missing else ""
            if not self.confirm("Save calibration",
                                f"Update {', '.join(completed)} in:\n{CAL_FILE}{note}\n"
                                "The original JSON is backed up once if it exists."):
                return
            try:
                save_json(CAL_FILE, completed)
                self.saved.update(completed)
                self.refresh_controls()
                self.info("Saved", str(CAL_FILE))
            except (OSError, ValueError, TypeError) as e:
                self.warn(f"Could not save calibration: {e}")

        def tick(self):
            now = time.monotonic()
            try:
                for elapsed, sensors in self.reader.read():
                    raw = sensors[self.side]
                    self.last_received = now
                    self.latest = raw
                    if self.capture is not None:
                        c = self.capture
                        if c["kind"] == "rotation" and c["times"]:
                            g = raw[1] - vector(self.cal[self.side]["gOffset"])
                            c["travel"] += motion_increment(g, elapsed - c["times"][-1])
                        c["rows"].append(raw.copy())
                        c["times"].append(elapsed)
                    # Store original samples; corrected display only transforms each sample independently.
                    self.history.append((elapsed, raw.copy()))
            except serial.SerialException as e:
                self.timer.stop()
                self.warn(f"Serial connection lost: {e}")
                return
            if self.capture is not None:
                c = self.capture
                spent = now - c["start"]
                if c["kind"] == "rotation":
                    travel = " | ".join(f"{axis.upper()} {v:.0f}/{ROTATION_TARGET_DEG:.0f} deg"
                                        for axis, v in zip(AXES, c["travel"]))
                    speed = np.linalg.norm(self.latest[1] - vector(self.cal[self.side]["gOffset"])) if self.latest is not None else 0
                    self.progress.setText(f"{c['side']} rotation: {spent:.1f} s | {len(c['rows'])} raw rows | "
                                          f"{travel} | speed {speed:.1f} deg/s")
                else:
                    self.progress.setText(f"{c['side']} gyro: {spent:.1f} s | {len(c['rows'])} raw rows")
                if spent >= c["duration"]:
                    self.finish_capture()
            if now - self.last_render >= 0.05:
                self.last_render = now
                self.render()

        def render(self):
            if not self.history:
                for line in self.gyro_lines.values():
                    line.setData([], [])
                if self.rotation_cloud[self.side] is None:
                    for item in self.scatter.values():
                        item.setData([], [])
                return
            if self.last_received is not None and time.monotonic() - self.last_received > 2:
                self.progress.setText("No recent valid 23-field CSV rows. Check serial and Arduino.")
            t = np.array([item[0] for item in self.history])
            raw = np.array([item[1] for item in self.history])
            a, g, m = raw[:, 0].copy(), raw[:, 1].copy(), raw[:, 2].copy()
            cal = self.cal[self.side]
            active = self.capture["kind"] if self.capture else None
            show_raw = self.raw_view.isChecked()
            raw_a = show_raw or active == "rotation" or "acc" not in self.done[self.side]
            raw_g = show_raw or active == "gyro" or "gyro" not in self.done[self.side]
            raw_m = show_raw or active == "rotation" or "mag" not in self.done[self.side]
            if not raw_a:
                a = (a - vector(cal["accOffset"])) * vector(cal["accScale"])
            if not raw_g:
                g = g - vector(cal["gOffset"])
            if not raw_m:
                m = (m - vector(cal["magOffset"])) * vector(cal["magScale"])
            # Use every captured rotation sample, not the 2000-row rolling history.
            # Keep gyro traces and instantaneous norm/attitude readouts live.
            cloud = None
            if active == "rotation" and self.capture["rows"]:
                cloud = np.asarray(self.capture["rows"])
            elif not self.live_scatter.isChecked():
                cloud = self.rotation_cloud[self.side]
            a_cloud, m_cloud = a, m
            if cloud is not None:
                a_cloud, m_cloud = cloud[:, 0], cloud[:, 2]
                if not raw_a:
                    a_cloud = (a_cloud - vector(cal["accOffset"])) * vector(cal["accScale"])
                if not raw_m:
                    m_cloud = (m_cloud - vector(cal["magOffset"])) * vector(cal["magScale"])
            source_label = "capture" if cloud is not None else "live"
            for group, data, unit, is_raw in (("acc", a_cloud, "g", raw_a),
                                              ("mag", m_cloud, "uT" if raw_m else "normalized", raw_m)):
                for pair in ("xy", "yz", "xz"):
                    i, j = (AXES.index(v) for v in pair)
                    key = group + pair
                    p = self.plots[key]
                    p.setTitle(f"{group.title()} {pair.upper()} ({'raw' if is_raw else 'calibrated'}, {source_label})")
                    p.setLabel("bottom", pair[0].upper(), units=unit)
                    p.setLabel("left", pair[1].upper(), units=unit)
                    self.scatter[key].setData(data[:, i], data[:, j])
                    if group == "acc":
                        lim = max(1.2, float(np.abs(data).max()) * 1.05)
                    elif is_raw:
                        lim = max(10, float(np.abs(data).max()) * 1.05)
                    else:
                        lim = max(1.2, float(np.abs(data).max()) * 1.05)
                    p.setRange(xRange=(-lim, lim), yRange=(-lim, lim), padding=0)
            mask = t >= t[-1] - 5.0
            for axis in AXES:
                i = AXES.index(axis)
                self.gyro_lines[axis].setData(t[mask], g[mask, i])
                self.plots["gyro"+axis].setTitle(f"Gyro {axis.upper()} ({'raw' if raw_g else 'bias corrected'})")
                self.plots["gyro"+axis].setXRange(max(0, t[-1]-5), max(5, t[-1]), padding=0)
            norm = np.linalg.norm(m[-1])
            self.norm_label.setText(
                f"|a| = {np.linalg.norm(a[-1]):.4f} g   |m| = {norm:.4f} "
                f"{'uT' if raw_m else '(normalized)'}   Rejected input rows: {self.reader.rejected}"
            )
            # Preserve the original accel/mag-only attitude preview as a diagnostic.
            # These sensor-frame formulas are not a verified tool-to-world transform.
            if not raw_a and not raw_m and norm > 1e-9 and np.linalg.norm(a[-1]) > 1e-9:
                ax, ay, az = a[-1]
                mx, my, mz = m[-1]
                roll = np.arctan2(ay, az)
                pitch = np.arctan2(-ax, np.hypot(ay, az))
                mhx = mx*np.cos(pitch) + my*np.sin(roll)*np.sin(pitch) + mz*np.cos(roll)*np.sin(pitch)
                mhy = my*np.cos(roll) - mz*np.sin(roll)
                yaw = np.degrees(np.arctan2(mhy, mhx)) % 360
                self.attitude_label.setText(
                    f"Unfused sensor-frame diagnostic: roll {-np.degrees(roll):+.1f} deg | "
                    f"pitch {-np.degrees(pitch):+.1f} deg | heading {yaw:.1f} deg"
                )
            else:
                self.attitude_label.setText("Unfused tilt/heading diagnostic: calibrate accel and mag, then show corrected data.")
            if self.mag_window is not None and self.mag_window.isVisible() and norm > 1e-9:
                # Normalization is just for the directional visualization, not for calibration.
                self.arrow.setData(pos=np.array([[0, 0, 0], m[-1]/norm]))

        def closeEvent(self, event):
            pending = any(self.done[s] and s not in self.saved for s in SIDES)
            if pending and not self.confirm("Exit", "Unsaved calibration changes will be lost. Exit?"):
                event.ignore()
                return
            self.timer.stop()
            if self.mag_window is not None:
                self.mag_window.close()
            ser.close()
            event.accept()

    try:
        window = CalibrationWindow()
        window.show()
        return app.exec_()
    finally:
        if ser.is_open:
            ser.close()


if __name__ == "__main__":
    sys.exit(main())
