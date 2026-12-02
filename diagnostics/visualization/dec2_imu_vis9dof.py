"""Live IMU-only axis verification. Place beside dual_tofandquaternion_verification.py."""
import os
import sys
import time
import numpy as np
import serial
import pyqtgraph.opengl as gl
from scipy.spatial.transform import Rotation
from PyQt5.QtCore import QThread, pyqtSignal, QTimer
from PyQt5.QtWidgets import (QApplication, QWidget, QVBoxLayout, QHBoxLayout,
                             QLabel, QPushButton, QComboBox, QShortcut, QCheckBox)
from PyQt5.QtGui import QKeySequence

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '../..')))
from update_config import load_config
from tools.imu_orientation import IMUQuaternionTracker

MADGWICK_GAIN = 0.1
IMU_Y_OFFSET = 1.5
REFERENCE = Rotation.from_matrix([[0, 0, 1], [0, -1, 0], [1, 0, 0]])
INVERT_QUATERNION = False
SETTLE_COUNT = 400
MAX_AGE = 0.5
SIDES = ('left', 'right')
COLORS = ((1, .2, .2, 1), (.2, 1, .2, 1), (.25, .55, 1, 1))


def as_rotation(q):
    q = np.asarray(q, dtype=float)
    if q.shape != (4,) or not np.isfinite(q).all() or np.linalg.norm(q) < 1e-10:
        raise ValueError('Invalid quaternion')
    r = Rotation.from_quat(q[[1, 2, 3, 0]])
    return r.inv() if INVERT_QUATERNION else r


class SerialWorker(QThread):
    sample = pyqtSignal(str, object, float, int)
    error = pyqtSignal(str)

    def run(self):
        try:
            config = load_config()
            trackers = {s: IMUQuaternionTracker(s, use_offset=False) for s in SIDES}
            for tracker in trackers.values():
                tracker.set_gain(MADGWICK_GAIN)
            counts = dict.fromkeys(SIDES, 0)
            previous = dict.fromkeys(SIDES, None)
            with serial.Serial(config['serial_port'], config['baud_rate'], timeout=.2) as ser:
                while not self.isInterruptionRequested():
                    try:
                        parts = ser.readline().decode('utf-8').strip().split(',')
                        if len(parts) < 23:
                            continue
                        stamp = float(parts[0])
                        if not np.isfinite(stamp):
                            continue
                    except (ValueError, UnicodeError):
                        continue
                    # Include accelerometer, gyroscope and magnetometer fields.
                    for side, fields in zip(SIDES, (parts[5:14], parts[14:23])):
                        try:
                            values = np.asarray(fields, dtype=float)
                            if not np.isfinite(values).all():
                                continue
                            tracker = trackers[side]
                            old = previous[side]
                            previous[side] = stamp
                            if old is None or not 0 < stamp-old <= 500:
                                tracker.previous_time = stamp
                                continue
                            tracker.previous_time = old
                            q = tracker.get_quaternion([parts[0]] + fields)
                            if q is None:
                                continue
                            r = as_rotation(q)
                            counts[side] += 1
                            self.sample.emit(side, r, time.monotonic(), counts[side])
                        except Exception as exc:
                            self.error.emit(f'{side}: {exc}')
        except Exception as exc:
            self.error.emit(f'Serial/setup error: {exc}')


class GUI(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('9-axis IMU live WRF axis verification (magnetometer enabled)')
        self.resize(1050, 800)
        self.latest = {}
        self.zeros = {}
        self.last_error = ''
        layout = QVBoxLayout(self)
        controls = QHBoxLayout()
        self.selector = QComboBox()
        self.selector.addItems(SIDES)
        controls.addWidget(QLabel('IMU:'))
        controls.addWidget(self.selector)
        button = QPushButton('Zero selected IMU (Z)')
        button.clicked.connect(self.zero)
        controls.addWidget(button)
        self.show_both = QCheckBox('Show both IMUs')
        self.show_both.setEnabled(False)
        self.show_both.setToolTip('Zero both IMUs independently to enable dual view.')
        controls.addWidget(self.show_both)
        controls.addWidget(QLabel(f'Gain: {MADGWICK_GAIN:g}'))
        layout.addLayout(controls)
        layout.addWidget(QLabel('Hold IMU +X up, +Y right, +Z forward. Keep still and press Z.'))
        layout.addWidget(QLabel('Thin axes: fixed WRF. Thick axes: live IMU. Red X / Green Y / Blue Z.'))
        self.status = QLabel('Waiting for serial data...')
        layout.addWidget(self.status)
        self.readout = QLabel('')
        self.readout.setStyleSheet('font-family: monospace;')
        layout.addWidget(self.readout)
        self.view = gl.GLViewWidget()
        self.view.setCameraPosition(distance=7, elevation=25, azimuth=45)
        layout.addWidget(self.view, 1)
        grid = gl.GLGridItem()
        grid.setSize(6, 6)
        grid.setSpacing(.5, .5)
        self.view.addItem(grid)
        self.axes = {s: [] for s in SIDES}
        self.labels = {s: [] for s in SIDES}
        self.origins = {}
        for i, color in enumerate(COLORS):
            end = np.eye(3)[i]*1.5
            self.view.addItem(gl.GLLinePlotItem(pos=np.vstack((-end, end)), color=(*color[:3], .55), width=1, antialias=True))
            self.view.addItem(gl.GLTextItem(pos=end, text='WRF +'+'XYZ'[i], color=(220,220,220,255)))
        for side in SIDES:
            for i, color in enumerate(COLORS):
                axis = gl.GLLinePlotItem(pos=np.zeros((2,3)), color=color, width=5, antialias=True)
                label = gl.GLTextItem(pos=np.zeros(3), text=f'{side[0].upper()} +'+ 'XYZ'[i], color=tuple(int(c*255) for c in color))
                self.axes[side].append(axis)
                self.labels[side].append(label)
                self.view.addItem(axis)
                self.view.addItem(label)
            self.origins[side] = gl.GLTextItem(pos=np.zeros(3), text=side.upper(), color=(255,255,255,255))
            self.view.addItem(self.origins[side])
        self.shortcut = QShortcut(QKeySequence('Z'), self)
        self.shortcut.activated.connect(self.zero)
        self.selector.currentTextChanged.connect(self.refresh)
        self.show_both.toggled.connect(self.refresh)
        self.worker = SerialWorker()
        self.worker.sample.connect(self.receive)
        self.worker.error.connect(self.error)
        self.worker.start()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(33)
        self.refresh()

    def receive(self, side, rotation, stamp, count):
        self.latest[side] = (rotation, stamp, count)

    def error(self, message):
        self.last_error = message

    def zero(self):
        side = self.selector.currentText()
        sample = self.latest.get(side)
        if sample is None or time.monotonic()-sample[1] > MAX_AGE or sample[2] < SETTLE_COUNT:
            self.last_error = 'Zero rejected: wait for fresh, settled data.'
            self.refresh()
            return
        self.zeros[side] = sample[0]
        self.last_error = ''
        self.show_both.setEnabled(all(s in self.zeros for s in SIDES))
        self.refresh()

    def refresh(self, *_):
        selected = self.selector.currentText()
        dual = self.show_both.isChecked() and all(s in self.zeros for s in SIDES)
        active = SIDES if dual else (selected,)
        statuses = []
        readouts = []
        now = time.monotonic()
        for side in SIDES:
            sample = self.latest.get(side)
            fresh = sample is not None and now-sample[1] <= MAX_AGE
            visible = side in active and fresh and side in self.zeros
            for item in self.axes[side] + self.labels[side] + [self.origins[side]]:
                item.setVisible(visible)
            if side not in active:
                continue
            if not fresh:
                statuses.append(f'{side.upper()}: no fresh data')
                continue
            raw, _, count = sample
            if not visible:
                state = f'Settling {count}/{SETTLE_COUNT}' if count < SETTLE_COUNT else 'Ready — press Z'
                statuses.append(f'{side.upper()}: {state}')
                continue
            r = REFERENCE * self.zeros[side].inv() * raw
            matrix = r.as_matrix()
            origin = np.zeros(3)
            if dual:
                origin[1] = IMU_Y_OFFSET if side == 'left' else -IMU_Y_OFFSET
            for i in range(3):
                end = matrix[:, i]
                self.axes[side][i].setData(pos=np.vstack((origin, origin + end)))
                self.labels[side][i].setData(pos=origin + end*1.08)
            self.origins[side].setData(pos=origin + np.array([0., 0., -.2]))
            q = r.as_quat()[[3,0,1,2]]
            angle = np.degrees((REFERENCE.inv()*r).magnitude())
            statuses.append(f'{side.upper()}: tracking | rotation from zero: {angle:.2f} deg')
            readouts.append(f'{side.upper()} — Local axes in WRF [X, Y, Z]\n' + '\n'.join(f'IMU +{a}: {matrix[:,i]}' for i,a in enumerate('XYZ')) + f'\nWRF quaternion [w,x,y,z]: {np.round(q,5)}')
        zeroed = ', '.join(s.upper() for s in SIDES if s in self.zeros) or 'none'
        statuses.append(f'Zeroed: {zeroed}')
        if self.last_error:
            statuses.append(self.last_error)
        self.status.setText('\n'.join(statuses))
        self.readout.setText('\n\n'.join(readouts))

    def closeEvent(self, event):
        self.timer.stop()
        self.worker.requestInterruption()
        self.worker.wait()
        super().closeEvent(event)


if __name__ == '__main__':
    np.set_printoptions(precision=4, suppress=True)
    app = QApplication(sys.argv)
    gui = GUI()
    gui.show()
    sys.exit(app.exec())
