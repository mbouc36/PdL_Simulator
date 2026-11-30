"""Dual IMU new pegboard live camera overlay. All geometry in mm."""

import os
import sys
import time
from collections import deque
import numpy as np
import serial
import cv2
from scipy.spatial.transform import Rotation
from PyQt5.QtCore import Qt, QThread, pyqtSignal, QTimer
from PyQt5.QtGui import QImage, QPixmap
from PyQt5.QtWidgets import (QApplication, QWidget, QVBoxLayout, QHBoxLayout,
                             QLabel, QPushButton, QComboBox, QGroupBox, QGridLayout)

# Locate the project root even when this script is moved one directory higher.
from pathlib import Path
_here = Path(__file__).resolve().parent
_project_root = next((p for p in (_here, *_here.parents)
                      if (p / 'update_config.py').is_file()
                      and (p / 'tools' / 'imu_orientation.py').is_file()), None)
if _project_root is None:
    raise ImportError('Cannot find project root containing update_config.py and tools/imu_orientation.py')
sys.path.insert(0, str(_project_root))
from update_config import load_config
from tools.imu_orientation import IMUQuaternionTracker
from tools.tof_manager import TOFManager

config = load_config()
SERIAL_PORT = config['serial_port']
BAUD_RATE = config['baud_rate']
MADGWICK_GAIN = 0.1  # Constant throughout initialization AND normal operation.
CONVERGENCE_THRESHOLD_DEG = 1.0
CONVERGENCE_WINDOW_S = 1.0
STABILITY_DURATION_S = 2.0
MAX_CONVERGENCE_TIME_S = 120.0  # Exit program if both IMUs have not converged.
PRINT_INTERVAL_S = 1
QUATERNION_ORDER = 'wxyz'
INVERT_QUATERNION = False
MAX_ZERO_SAMPLE_AGE_S = 0.5
TOOL_LENGTH_MM = 285.5  # wall to tip
LEFT_TOF_OFFSET_MM = 37.743  # RCM to ToF, opposite +shaft
RIGHT_TOF_OFFSET_MM = 36.214
TOF_TO_MM = 1.0
LEFT_X_SIGN = 1
RIGHT_X_SIGN = 1
IMU_AXIS_LENGTH_MM = 22.0
IMU_FROM_TOF_MM = 0.0  # visualization proxy, not measured IMU position
LEFT_ZERO_HOLE = 'R1C1'
RIGHT_ZERO_HOLE = 'R1C7'

# Fusion XYZ: right, forward, up. New WRF XYZ: forward, left, up.
FUSION_LEFT_RCM = (-39.413, -52.663, -45.256)
FUSION_RIGHT_RCM = (41.444, -53.383, -47.122)
FUSION_CAMERA = (0.0, -39.337, -40.776)
FUSION_HOLES = {
    'R1C1': (-15.273, 4.798, -142.628),
    'R1C2': (16.727, 4.798, -142.628),
    'R2C1': (-15.273, 22.798, -142.628),
    'R2C2': (16.727, 22.798, -142.628),
    'R3C1': (-15.273, 40.798, -142.628),
    'R3C2': (16.727, 40.798, -142.628),
    'R4C1': (-15.273, 58.798, -142.628),
    'R4C2': (16.727, 58.798, -142.628),
    'R5C1': (-15.273, 76.798, -142.628),
    'R5C2': (16.727, 76.798, -142.628),
    'R6C1': (-15.273, 94.798, -142.628),
    'R6C2': (16.727, 94.798, -142.628),
}


NEW_FUSION_HOLES = {
    'R1C1': (-36.544, 0.826, -143.317),
    'R1C7': (37.956, 0.826, -143.317),
    'R2C5': (17.206, 4.576, -126.317),
    'R3C2': (-33.294, 9.576, -126.317),
    'R3C3': (-13.294, 9.576, -126.317),
    'R4C4': (4.706, 19.576, -126.317),
    'R4C6': (29.706, 19.576, -126.317),
    'R5C2': (-33.294, 34.576, -126.317),
    'R5C3': (-13.294, 34.576, -126.317),
    'R6C4': (4.706, 49.576, -126.317),
    'R6C6': (29.706, 49.576, -126.317),
    'R7C2': (-33.294, 59.576, -126.317),
    'R7C3': (-13.294, 59.576, -126.317),
    'R8C5': (17.206, 64.576, -126.317),
}
BOARD_CONFIGS = {
    'Original 6x2': {'holes': FUSION_HOLES, 'left_zero': 'R1C1', 'right_zero': 'R1C2'},
    'New 14-hole': {'holes': NEW_FUSION_HOLES, 'left_zero': 'R1C1', 'right_zero': 'R1C7'},
}


def fusion_to_wrf(point):
    delta = np.asarray(point, dtype=float) - np.asarray(FUSION_LEFT_RCM, dtype=float)
    return np.array([delta[1], -delta[0], delta[2]], dtype=float)


LEFT_RCM = fusion_to_wrf(FUSION_LEFT_RCM)
RIGHT_RCM = fusion_to_wrf(FUSION_RIGHT_RCM)
CAMERA_LENS = fusion_to_wrf(FUSION_CAMERA)
HOLES = {name: fusion_to_wrf(p) for name, p in NEW_FUSION_HOLES.items()}


def as_rotation(q):
    q = np.asarray(q, dtype=float).reshape(-1)
    if q.size != 4 or not np.isfinite(q).all() or np.linalg.norm(q) < 1e-10:
        raise ValueError('Invalid quaternion')
    q = q / np.linalg.norm(q)
    if QUATERNION_ORDER == 'wxyz':
        q = [q[1], q[2], q[3], q[0]]
    elif QUATERNION_ORDER != 'xyzw':
        raise ValueError('QUATERNION_ORDER must be wxyz or xyzw')
    rot = Rotation.from_quat(q)
    return rot.inv() if INVERT_QUATERNION else rot


def quat_wxyz(rotation):
    x, y, z, w = rotation.as_quat()
    return np.array([w, x, y, z])


def quat_text(rotation):
    return np.array2string(quat_wxyz(rotation), precision=4, suppress_small=True)


def raw_quat_text(q):
    return np.array2string(np.asarray(q), precision=4, suppress_small=True)


def expected_rotation(rcm, hole, x_sign=1):
    """IMU-to-WRF: local Z along shaft; local X as upward as possible."""
    if x_sign not in (-1, 1):
        raise ValueError('x_sign must be +/-1')
    z = np.asarray(hole) - np.asarray(rcm)
    length = np.linalg.norm(z)
    if length < 1e-10:
        raise ValueError('Hole coincides with RCM')
    z /= length
    up = np.array([0.0, 0.0, 1.0])
    x = up - np.dot(up, z) * z
    x_len = np.linalg.norm(x)
    if x_len < 1e-8:
        raise ValueError('Shaft vertical: tick-down cannot determine roll')
    x = x_sign * x / x_len
    y = np.cross(z, x)
    y /= np.linalg.norm(y)
    return Rotation.from_matrix(np.column_stack((x, y, z)))


def expected_tof(rcm, hole, tof_offset):
    """tip = RCM + (tool_length - tof_offset - tof) * unit_shaft."""
    tip_from_rcm = np.linalg.norm(np.asarray(hole) - np.asarray(rcm))
    return TOOL_LENGTH_MM - tof_offset - tip_from_rcm


def geometry(rcm, rotation, tof, offset):
    z = rotation.apply([0, 0, 1])
    tof_position = rcm - offset * z
    wall = tof_position - tof * z
    tip = wall + TOOL_LENGTH_MM * z
    imu = tof_position + IMU_FROM_TOF_MM * z
    return {'rcm': rcm, 'tof': tof_position, 'wall': wall, 'tip': tip, 'imu': imu}


class AngularStabilityMonitor:
    """Detect a stable quaternion over a full time window, sustained in time.

    This measures relative rotation magnitude, NOT absolute pose accuracy.
    """
    def __init__(self):
        self.history = deque()
        self.stable_since = None
        self.converged = False
        self.samples = 0
        self.window_angle_deg = None

    def update(self, q, now):
        if self.converged:
            return True
        self.samples += 1
        self.history.append((now, as_rotation(q)))
        while len(self.history) > 1 and now - self.history[1][0] >= CONVERGENCE_WINDOW_S:
            self.history.popleft()
        oldest_time, oldest_rot = self.history[0]
        if now - oldest_time < CONVERGENCE_WINDOW_S:
            self.stable_since = None
            return False
        self.window_angle_deg = max(
            np.degrees((oldest_rot.inv() * rot).magnitude())
            for _, rot in self.history
        )
        if self.window_angle_deg < CONVERGENCE_THRESHOLD_DEG:
            if self.stable_since is None:
                self.stable_since = now
            if now - self.stable_since >= STABILITY_DURATION_S:
                self.converged = True
        else:
            self.stable_since = None
        return self.converged


class SerialData(QThread):
    sample = pyqtSignal(object)
    error = pyqtSignal(str)
    converged = pyqtSignal(object)
    progress = pyqtSignal(str)
    failed = pyqtSignal(str)

    def __init__(self):
        super().__init__()
        self.running = True

    def stop(self):
        self.running = False

    def run(self):
        try:
            ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.5)
        except Exception as exc:
            self.failed.emit(f'Serial connection failed: {exc}')
            return
        try:
            left_tracker = IMUQuaternionTracker('left', use_offset=False)
            right_tracker = IMUQuaternionTracker('right', use_offset=False)
            left_tracker.set_gain(MADGWICK_GAIN)
            right_tracker.set_gain(MADGWICK_GAIN)
            tof_manager = TOFManager()
            left_monitor = AngularStabilityMonitor()
            right_monitor = AngularStabilityMonitor()
            ready = False
            first_timestamp = None
            start = time.monotonic()  # Timeout includes waiting for first valid data.
            last_print = 0.0
            while self.running:
                now = time.monotonic()
                if not ready and now - start >= MAX_CONVERGENCE_TIME_S:
                    message = (f'CONVERGENCE TIMEOUT after {MAX_CONVERGENCE_TIME_S:.1f}s: '
                               f'LEFT={left_monitor.converged} '
                               f'({left_monitor.samples} samples), '
                               f'RIGHT={right_monitor.converged} '
                               f'({right_monitor.samples} samples). Exiting.')
                    print(message, flush=True)
                    self.failed.emit(message)
                    break
                try:
                    parts = ser.readline().decode('utf-8').strip().split(',')
                    if len(parts) < 23:
                        continue
                    arduino_time = parts[0]
                    if first_timestamp is None:
                        first_timestamp = float(arduino_time)
                        left_tracker.previous_time = first_timestamp
                        right_tracker.previous_time = first_timestamp
                        continue
                    left_q = left_tracker.get_quaternion([arduino_time] + parts[5:14])
                    right_q = right_tracker.get_quaternion([arduino_time] + parts[14:23])
                    if left_q is None or right_q is None:
                        continue
                    left_q = np.asarray(left_q, dtype=float)
                    right_q = np.asarray(right_q, dtype=float)
                    if not np.isfinite(left_q).all() or not np.isfinite(right_q).all():
                        continue
                    now = time.monotonic()
                    if not ready:
                        left_monitor.update(left_q, now)
                        right_monitor.update(right_q, now)
                        if now - last_print >= PRINT_INTERVAL_S:
                            def detail(m):
                                angle = ('waiting' if m.window_angle_deg is None
                                         else f'{m.window_angle_deg:.3f} deg')
                                return f'{angle}, {m.samples} samples, converged={m.converged}'
                            msg = (f'{now-start:.1f}s | LEFT: {detail(left_monitor)} '
                                   f'| RIGHT: {detail(right_monitor)}')
                            print(msg, flush=True)
                            self.progress.emit(msg)
                            last_print = now
                        if left_monitor.converged and right_monitor.converged:
                            ready = True
                            result = {'elapsed_s': now-start,
                                      'left_samples': left_monitor.samples,
                                      'right_samples': right_monitor.samples}
                            print(f'BOTH IMUs CONVERGED in {now-start:.2f}s; GUI opening. '
                                  f'Gain remains {MADGWICK_GAIN}.', flush=True)
                            self.converged.emit(result)
                    # Keep updating quaternions with constant gain after convergence.
                    d = list(tof_manager.get_distances(parts[3:5]))
                    if len(d) < 2:
                        continue
                    self.sample.emit((now, left_q.copy(), float(d[0]) * TOF_TO_MM,
                                      right_q.copy(), float(d[1]) * TOF_TO_MM))
                except Exception as exc:
                    self.error.emit(f'Data error: {exc}')
        finally:
            ser.close()


# Camera settings: change index/backend as required by your system.
CAMERA_INDEX = 0
CAMERA_WIDTH = 1280
CAMERA_HEIGHT = 720
CAMERA_FPS = 30
CAMERA_HFOV_DEG = 110.0
CAMERA_PITCH_DEG = 40.0
# Optional OpenCV calibration at the actual capture resolution.
CAMERA_MATRIX = None
DIST_COEFFS = None

# WRF +X forward, +Y left, +Z up. OpenCV +x right, +y down, +z forward.
R_WC = Rotation.from_euler('y', CAMERA_PITCH_DEG, degrees=True).as_matrix() @ np.array([
    [0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])
R_CW = R_WC.T


def project(point, width, height):
    pc = R_CW @ (np.asarray(point, dtype=float) - CAMERA_LENS)
    if not np.isfinite(pc).all() or pc[2] <= 1e-6:
        return None
    f = width / (2 * np.tan(np.deg2rad(CAMERA_HFOV_DEG / 2)))
    K = (np.array([[f, 0, (width-1)/2], [0, f, (height-1)/2], [0, 0, 1.]])
         if CAMERA_MATRIX is None else np.asarray(CAMERA_MATRIX, dtype=float))
    dist = np.zeros(5) if DIST_COEFFS is None else np.asarray(DIST_COEFFS, dtype=float)
    uv, _ = cv2.projectPoints(pc.reshape(1, 3), np.zeros(3), np.zeros(3), K, dist)
    u, v = uv.reshape(2)
    if not np.isfinite([u, v]).all() or not (0 <= u < width and 0 <= v < height):
        return None
    return min(width-1, round(u)), min(height-1, round(v))


class CameraWorker(QThread):
    error = pyqtSignal(str)

    def __init__(self):
        super().__init__()
        self.running = True
        self.frame = None

    def run(self):
        cap = cv2.VideoCapture(CAMERA_INDEX)
        try:
            if not cap.isOpened():
                self.error.emit('Cannot open camera. Check CAMERA_INDEX and permissions.')
                return
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, CAMERA_WIDTH)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CAMERA_HEIGHT)
            cap.set(cv2.CAP_PROP_FPS, CAMERA_FPS)
            while self.running:
                ok, frame = cap.read()
                if not ok:
                    self.frame = None
                    self.error.emit('Camera frame unavailable.')
                    break
                self.frame = frame
        finally:
            cap.release()


class VerificationGUI(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('New pegboard — live camera overlay')
        self.resize(1280, 820)
        self.latest = None
        self.zero = None
        self.ready = False
        self.camera = None
        self.setFocusPolicy(Qt.StrongFocus)
        root = QVBoxLayout(self)
        self.status = QLabel('Waiting for both IMUs to converge...')
        self.status.setWordWrap(True)
        root.addWidget(self.status)
        self.button = QPushButton('Calibrate (Z): LEFT R1C1 / RIGHT R1C7 — tick marks DOWN')
        self.button.setEnabled(False)
        self.button.clicked.connect(self.zero_now)
        root.addWidget(self.button)
        root.addWidget(QLabel('Cyan: peg locations | Green: left tip | Red: right tip'))
        self.video = QLabel('Camera opens after Z calibration.')
        self.video.setAlignment(Qt.AlignCenter)
        self.video.setMinimumSize(320, 240)
        from PyQt5.QtWidgets import QSizePolicy, QShortcut
        from PyQt5.QtGui import QKeySequence
        self.video.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        root.addWidget(self.video, 1)
        self.shortcut = QShortcut(QKeySequence('Z'), self)
        self.shortcut.setAutoRepeat(False)
        self.shortcut.activated.connect(self.zero_now)
        self.thread = SerialData()
        self.thread.sample.connect(self.receive)
        self.thread.converged.connect(self.on_converged)
        self.thread.progress.connect(self.status.setText)
        self.thread.error.connect(self.status.setText)
        self.thread.failed.connect(self.on_failed)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.render)
        self.thread.start()

    def receive(self, sample):
        self.latest = sample

    def on_converged(self, result):
        self.ready = True
        self.button.setEnabled(True)
        self.status.setText('Both IMUs converged. Place LEFT at R1C1 and RIGHT at R1C7, tick marks down, then press Z.')
        self.show()
        self.raise_()
        self.activateWindow()

    def on_failed(self, message):
        print(message, flush=True)
        QApplication.instance().exit(1)

    def zero_now(self):
        if not self.ready or self.latest is None:
            return
        stamp, lq, lt, rq, rt = self.latest
        if time.monotonic() - stamp > MAX_ZERO_SAMPLE_AGE_S:
            self.status.setText('Cannot calibrate: stale sensor sample.')
            return
        try:
            self.zero = (
                expected_rotation(LEFT_RCM, HOLES[LEFT_ZERO_HOLE], LEFT_X_SIGN) * as_rotation(lq).inv(),
                expected_rotation(RIGHT_RCM, HOLES[RIGHT_ZERO_HOLE], RIGHT_X_SIGN) * as_rotation(rq).inv())
        except ValueError as exc:
            self.status.setText(str(exc))
            return
        self.status.setText('Calibrated. Live overlay uses measured ToF; Z recalibrates at the starting spots.')
        if self.camera is None or not self.camera.isRunning():
            self.camera = CameraWorker()
            self.camera.error.connect(self.status.setText)
            self.camera.start()
        self.timer.start(round(1000 / CAMERA_FPS))

    def render(self):
        if self.camera is None or self.camera.frame is None:
            return
        frame = self.camera.frame.copy()
        h, w = frame.shape[:2]
        for name, point in HOLES.items():
            uv = project(point, w, h)
            if uv is not None:
                cv2.circle(frame, uv, 5, (255, 255, 0), -1, cv2.LINE_AA)
                cv2.putText(frame, name, (uv[0]+7, uv[1]-7), cv2.FONT_HERSHEY_SIMPLEX, .45, (255,255,0), 1, cv2.LINE_AA)
        if self.zero is not None and self.latest is not None:
            stamp, lq, lt, rq, rt = self.latest
            if time.monotonic() - stamp <= MAX_ZERO_SAMPLE_AGE_S:
                for name, q, tof, rcm, offset, correction, color in (
                    ('L', lq, lt, LEFT_RCM, LEFT_TOF_OFFSET_MM, self.zero[0], (0,255,0)),
                    ('R', rq, rt, RIGHT_RCM, RIGHT_TOF_OFFSET_MM, self.zero[1], (0,0,255))):
                    if not np.isfinite(tof) or tof < 0 or TOOL_LENGTH_MM-offset-tof < 0:
                        continue
                    try:
                        tip = geometry(rcm, correction * as_rotation(q), tof, offset)['tip']
                        uv = project(tip, w, h)
                    except ValueError:
                        continue
                    if uv is not None:
                        cv2.circle(frame, uv, 10, color, 2, cv2.LINE_AA)
                        cv2.drawMarker(frame, uv, color, cv2.MARKER_CROSS, 13, 2)
                        cv2.putText(frame, name, (uv[0]+12, uv[1]+15), cv2.FONT_HERSHEY_SIMPLEX, .6, color, 2)
            else:
                cv2.putText(frame, 'STALE SENSOR DATA', (15,30), cv2.FONT_HERSHEY_SIMPLEX, .7, (0,0,255), 2)
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        image = QImage(rgb.data, w, h, rgb.strides[0], QImage.Format_RGB888).copy()
        self.video.setPixmap(QPixmap.fromImage(image).scaled(self.video.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))

    def shutdown(self):
        self.timer.stop()
        self.thread.stop()
        if self.camera is not None:
            self.camera.running = False
            self.camera.wait()
        self.thread.wait()

    def closeEvent(self, event):
        event.accept()
        QApplication.instance().quit()


if __name__ == '__main__':
    app = QApplication(sys.argv)
    app.setQuitOnLastWindowClosed(False)
    gui = VerificationGUI()
    app.aboutToQuit.connect(gui.shutdown)
    print(f'Waiting for both IMUs at constant gain {MADGWICK_GAIN}; timeout {MAX_CONVERGENCE_TIME_S}s.')
    sys.exit(app.exec())
