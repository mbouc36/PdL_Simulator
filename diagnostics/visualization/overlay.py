"""Dual IMU live camera overlay using saved 1280x720 calibration. Geometry in mm."""

import os
import json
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
CONVERGENCE_THRESHOLD_DEG = 5.0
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
    'R1C1': (-36.941,1.259,-130.275),
    'R1C7': (30.309,-2.741,-130.275),
    'R2C5': (17.206, 4.576, -113.766),
    'R3C2': (-33.294, 9.576, -113.766),
    'R3C3': (-13.294, 9.576, -113.766),
    'R4C4': (4.706, 19.576, -113.766),
    'R4C6': (29.706, 19.576, -113.766),
    'R5C2': (-33.294, 34.576, -113.766),
    'R5C3': (-13.294, 34.576, -113.766),
    'R6C4': (4.706, 49.576, -113.766),
    'R6C6': (29.706, 49.576, -113.766),
    'R7C2': (-33.294, 59.576, -113.766),
    'R7C3': (-13.294, 59.576, -113.766),
    'R8C5': (17.206, 64.576, -113.766),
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


# Camera calibration: same working directory as peg_extrinsic_calibration.py.
CAMERA_INDEX = 0
CAMERA_WIDTH, CAMERA_HEIGHT = 1280, 720
CAMERA_FPS = 30
CAMERA_FORMAT = "MJPG"
CALIBRATION_FILE = Path.cwd() / 'overlay_calibration' / 'camera_calibration.json'


def load_camera_calibration(path):
    if not path.is_file():
        raise FileNotFoundError(f'Calibration not found: {path}. Run peg_extrinsic_calibration.py first.')
    with path.open('r', encoding='utf-8') as f:
        data = json.load(f)
    K = np.asarray(data['camera_matrix'], dtype=np.float64).reshape(3, 3)
    D = np.asarray(data['dist_coeffs'], dtype=np.float64).reshape(-1, 1)
    rvec = np.asarray(data['rvec'], dtype=np.float64).reshape(3, 1)
    tvec = np.asarray(data['tvec'], dtype=np.float64).reshape(3, 1)
    w, h = data['image_width'], data['image_height']
    if (w, h) != (CAMERA_WIDTH, CAMERA_HEIGHT):
        raise ValueError(f'Calibration resolution mismatch: expected {CAMERA_WIDTH}x{CAMERA_HEIGHT}, got {w}x{h}. Recalibrate at the required resolution.')
    offset = float(data.get('peg_z_offset_mm', 0.0))
    if not all(np.isfinite(x).all() for x in (K, D, rvec, tvec, offset)):
        raise ValueError('Non-finite camera calibration values')
    if w <= 0 or h <= 0 or K[0, 0] <= 0 or K[1, 1] <= 0:
        raise ValueError('Invalid camera resolution or focal length')
    if D.size not in (0, 4, 5, 8, 12, 14):
        raise ValueError('Invalid pinhole distortion coefficients')
    R, _ = cv2.Rodrigues(rvec)
    print(f'Loaded camera calibration: {path.resolve()}')
    print(f'Calibrated resolution: {w} x {h}; camera WRF (mm): {(-R.T @ tvec).ravel()}')
    print(f'Peg Z offset: {offset} mm; saved RMS: {data.get("rms_after_px", "unknown")} px')
    return K, D if D.size else None, rvec, tvec, R, offset


(CAMERA_MATRIX, DIST_COEFFS, CAMERA_RVEC, CAMERA_TVEC, R_CW,
 PEG_Z_OFFSET_MM) = load_camera_calibration(CALIBRATION_FILE)


def project(point, width, height):
    if (width, height) != (CAMERA_WIDTH, CAMERA_HEIGHT):
        return None
    point = np.asarray(point, dtype=np.float64).reshape(3, 1)
    pc = R_CW @ point + CAMERA_TVEC
    if not np.isfinite(pc).all() or pc[2, 0] <= 1e-6:
        return None
    uv, _ = cv2.projectPoints(point.reshape(1, 3), CAMERA_RVEC,
                              CAMERA_TVEC, CAMERA_MATRIX, DIST_COEFFS)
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
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*CAMERA_FORMAT))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, CAMERA_WIDTH)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CAMERA_HEIGHT)
            cap.set(cv2.CAP_PROP_FPS, CAMERA_FPS)
            print(f'Requested camera: {CAMERA_WIDTH}x{CAMERA_HEIGHT} @ {CAMERA_FPS} FPS, {CAMERA_FORMAT}', flush=True)
            print(f'Driver reports: {cap.get(cv2.CAP_PROP_FRAME_WIDTH):g}x{cap.get(cv2.CAP_PROP_FRAME_HEIGHT):g} @ {cap.get(cv2.CAP_PROP_FPS):g} FPS', flush=True)
            fourcc = int(cap.get(cv2.CAP_PROP_FOURCC))
            print('Driver format:', ''.join(chr((fourcc >> (8*i)) & 255) for i in range(4)), flush=True)
            verified = False
            while self.running:
                ok, frame = cap.read()
                if not ok or frame is None or frame.size == 0:
                    self.frame = None
                    self.error.emit('Camera frame unavailable.')
                    break
                h, w = frame.shape[:2]
                if (w, h) != (CAMERA_WIDTH, CAMERA_HEIGHT):
                    self.frame = None
                    self.error.emit(f"Camera resolution mismatch: expected {CAMERA_WIDTH}x{CAMERA_HEIGHT}, got {w}x{h}")
                    break
                if not verified:
                    print(f'Live camera frame verified: {w}x{h}', flush=True)
                    verified = True
                self.frame = frame
        except Exception as exc:
            self.error.emit(f'Camera error: {exc}')
        finally:
            self.frame = None
            cap.release()


class VerificationGUI(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('New pegboard — live camera overlay')
        self.resize(1280, 950)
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
        root.addWidget(QLabel('Cyan: pegs | Green: left calibration / tip | Red: right calibration / tip'))
        controls = QGroupBox('Live verification — tick marks down for expected orientation')
        grid = QGridLayout(controls)
        self.selectors = [QComboBox(), QComboBox()]
        self.infos = [QLabel(), QLabel()]
        for i, (side, zero) in enumerate((('LEFT', LEFT_ZERO_HOLE), ('RIGHT', RIGHT_ZERO_HOLE))):
            selector = self.selectors[i]
            selector.addItems(list(HOLES))
            selector.setCurrentText(zero)
            grid.addWidget(QLabel(side + ' target peg'), 0, i * 2)
            grid.addWidget(selector, 0, i * 2 + 1)
            self.infos[i].setStyleSheet('font-family: monospace; font-size: 12px;')
            self.infos[i].setTextInteractionFlags(Qt.TextSelectableByMouse)
            grid.addWidget(self.infos[i], 1, i * 2, 1, 2)
            selector.currentTextChanged.connect(self.refresh_measurements)
        root.addWidget(controls)
        self.refresh_measurements()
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
        self.measurement_timer = QTimer(self)
        self.measurement_timer.timeout.connect(self.refresh_measurements)
        self.measurement_timer.start(100)
        self.thread.start()

    def receive(self, sample):
        self.latest = sample
        self.refresh_measurements()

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
        self.refresh_measurements()
        self.status.setText('Calibrated. Live overlay uses measured ToF; Z recalibrates at the starting spots.')
        if self.camera is None or not self.camera.isRunning():
            self.camera = CameraWorker()
            self.camera.error.connect(self.on_camera_error)
            self.camera.start()
        self.timer.start(round(1000 / CAMERA_FPS))

    def on_camera_error(self, message):
        print(message, flush=True)
        self.timer.stop()
        self.status.setText(message + ' Press Z to retry.')
        self.video.clear()
        self.video.setText('Camera stopped: ' + message)

    def refresh_measurements(self, *args):
        for i, (rcm, offset, sign) in enumerate(((LEFT_RCM, LEFT_TOF_OFFSET_MM, LEFT_X_SIGN),
                                                (RIGHT_RCM, RIGHT_TOF_OFFSET_MM, RIGHT_X_SIGN))):
            name = self.selectors[i].currentText()
            hole = HOLES[name].copy()
            if name not in (LEFT_ZERO_HOLE, RIGHT_ZERO_HOLE):
                hole[2] += PEG_Z_OFFSET_MM
            exp = expected_rotation(rcm, hole, sign)
            et = expected_tof(rcm, hole, offset)
            lines = [f'Expected ToF: {et:.3f} mm',
                     f'Expected WRF q: {quat_text(exp)}']
            if self.latest is None or time.monotonic() - self.latest[0] > MAX_ZERO_SAMPLE_AGE_S:
                lines.append('Live data unavailable / stale')
            else:
                q, tof = self.latest[1+2*i:3+2*i]
                raw = np.asarray(q)
                if QUATERNION_ORDER == 'xyzw':
                    raw = raw[[3, 0, 1, 2]]
                lines.append(f'Raw AHRS q:     {raw_quat_text(raw)}')
                valid = np.isfinite(tof) and 0 <= tof <= TOOL_LENGTH_MM-offset
                lines.append(f'Live ToF: {tof:.3f} mm | error: {tof-et:+.3f} mm' if valid else f'Live ToF: {tof} mm (invalid)')
                if self.zero is not None:
                    try:
                        measured = self.zero[i] * as_rotation(q)
                        mq = quat_wxyz(measured)
                        if np.dot(mq, quat_wxyz(exp)) < 0:
                            mq = -mq
                        angle = np.degrees((exp.inv() * measured).magnitude())
                        shaft = np.degrees(np.arccos(np.clip(np.dot(exp.apply([0,0,1]), measured.apply([0,0,1])), -1, 1)))
                        lines += [f'Measured WRF q: {raw_quat_text(mq)}',
                                  f'Orientation error: {angle:.2f} deg | shaft: {shaft:.2f} deg']
                        if valid:
                            tip = geometry(rcm, measured, tof, offset)['tip']
                            lines.append(f'Tip error: {np.linalg.norm(tip-hole):.2f} mm')
                    except ValueError as exc:
                        lines.append(f'Invalid orientation: {exc}')
                else:
                    lines.append('Measured WRF q: press Z first')
            self.infos[i].setText('\n'.join(lines))

    def render(self):
        self.refresh_measurements()
        if self.camera is None:
            return
        raw = self.camera.frame
        if raw is None:
            return
        frame = raw.copy()
        h, w = frame.shape[:2]
        if (w, h) != (CAMERA_WIDTH, CAMERA_HEIGHT):
            self.camera.running = False
            self.on_camera_error(f'Invalid render resolution: {w}x{h}')
            return
        for name, point in HOLES.items():
            peg = point.copy()
            if name == LEFT_ZERO_HOLE:
                color, label = (0,255,0), name + ' LEFT CAL'
            elif name == RIGHT_ZERO_HOLE:
                color, label = (0,0,255), name + ' RIGHT CAL'
            else:
                peg[2] += PEG_Z_OFFSET_MM
                color, label = (255,255,0), name
            uv = project(peg, w, h)
            if uv is not None:
                cv2.circle(frame, uv, 5, color, -1, cv2.LINE_AA)
                cv2.putText(frame, label, (uv[0]+7, uv[1]-7), cv2.FONT_HERSHEY_SIMPLEX, .45, color, 1, cv2.LINE_AA)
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
                    text = f'{name} TIP: X={tip[0]:.1f} Y={tip[1]:.1f} Z={tip[2]:.1f} mm'
                    pos = (15, 30 if name == 'L' else 55)
                    cv2.putText(frame, text, pos, cv2.FONT_HERSHEY_SIMPLEX, .55, (0,0,0), 4, cv2.LINE_AA)
                    cv2.putText(frame, text, pos, cv2.FONT_HERSHEY_SIMPLEX, .55, color, 2, cv2.LINE_AA)
                    if uv is not None:
                        cv2.circle(frame, uv, 10, color, 2, cv2.LINE_AA)
                        cv2.drawMarker(frame, uv, color, cv2.MARKER_CROSS, 13, 2)
                        cv2.putText(frame, name, (uv[0]+12, uv[1]+15), cv2.FONT_HERSHEY_SIMPLEX, .6, color, 2)
            else:
                cv2.putText(frame, 'STALE SENSOR DATA', (15,30), cv2.FONT_HERSHEY_SIMPLEX, .7, (0,0,255), 2)
        for i, (side, rcm, offset, sign, color) in enumerate((
                ('L', LEFT_RCM, LEFT_TOF_OFFSET_MM, LEFT_X_SIGN, (0,255,0)),
                ('R', RIGHT_RCM, RIGHT_TOF_OFFSET_MM, RIGHT_X_SIGN, (0,0,255)))):
            name = self.selectors[i].currentText()
            hole = HOLES[name].copy()
            if name not in (LEFT_ZERO_HOLE, RIGHT_ZERO_HOLE):
                hole[2] += PEG_Z_OFFSET_MM
            exp = expected_rotation(rcm, hole, sign)
            uv = project(hole, w, h)
            if uv is not None:
                cv2.circle(frame, uv, 14 + i*5, color, 2, cv2.LINE_AA)
            lines = [f'{side} target {name} | expected q: {quat_text(exp)}',
                     f'Expected ToF: {expected_tof(rcm, hole, offset):.2f} mm']
            if self.latest is not None and time.monotonic()-self.latest[0] <= MAX_ZERO_SAMPLE_AGE_S:
                q, tof = self.latest[1+2*i:3+2*i]
                lines.append(f'Live ToF: {tof:.2f} mm')
                if self.zero is not None:
                    try:
                        mq = quat_wxyz(self.zero[i] * as_rotation(q))
                        if np.dot(mq, quat_wxyz(exp)) < 0:
                            mq = -mq
                        lines.append(f'Live WRF q: {raw_quat_text(mq)}')
                    except ValueError:
                        lines.append('Invalid quaternion')
            else:
                lines.append('Live data stale / unavailable')
            for j, line in enumerate(lines):
                pos = (12 + i*640, h-86+j*22)
                cv2.putText(frame, line, pos, cv2.FONT_HERSHEY_SIMPLEX, .48, (0,0,0), 4, cv2.LINE_AA)
                cv2.putText(frame, line, pos, cv2.FONT_HERSHEY_SIMPLEX, .48, color, 1, cv2.LINE_AA)
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        image = QImage(rgb.data, w, h, rgb.strides[0], QImage.Format_RGB888).copy()
        self.video.setPixmap(QPixmap.fromImage(image).scaled(self.video.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))

    def shutdown(self):
        self.timer.stop()
        self.measurement_timer.stop()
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
