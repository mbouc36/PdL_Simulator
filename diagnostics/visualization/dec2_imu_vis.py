"""Live IMU-only axis verification. Place beside dual_tofandquaternion_verification.py."""
import os
import sys
import time
import numpy as np
import serial
import pyqtgraph as pg
import pyqtgraph.opengl as gl
from scipy.spatial.transform import Rotation
from PyQt5.QtCore import Qt, QThread, pyqtSignal, QTimer
from PyQt5.QtWidgets import (QApplication, QWidget, QVBoxLayout, QHBoxLayout,
                             QLabel, QPushButton, QComboBox, QShortcut)
from PyQt5.QtGui import QKeySequence

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '../..')))
from update_config import load_config
from tools.imu_orientation2 import IMUQuaternionTracker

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
                    for side, fields in zip(SIDES, (parts[5:14], parts[14:23])):
                        try:
                            values = np.asarray(fields, dtype=float)
                            if not np.isfinite(values).all():
                                continue
                            tracker = trackers[side]
                            # Skip first sample and discontinuities rather than integrate a large dt.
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
                            if counts[side] == SETTLE_COUNT:
                                tracker.set_gain(.2)
                            self.sample.emit(side, r, time.monotonic(), counts[side])
                        except Exception as exc:
                            self.error.emit(f'{side}: {exc}')
        except Exception as exc:
            self.error.emit(f'Serial/setup error: {exc}')


class GUI(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('IMU-only live WRF axis verification')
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
        layout.addLayout(controls)
        layout.addWidget(QLabel('Hold IMU +X up, +Y right, +Z forward. Keep still and press Z.'))
        layout.addWidget(QLabel('Thin axes: fixed WRF. Thick axes: live IMU. Red X / Green Y / Blue Z.'))
        self.status = QLabel('Waiting for serial data...')
        layout.addWidget(self.status)
        self.readout = QLabel('')
        self.readout.setStyleSheet('font-family: monospace;')
        layout.addWidget(self.readout)
        self.view = gl.GLViewWidget()
        self.view.setCameraPosition(distance=5, elevation=25, azimuth=45)
        layout.addWidget(self.view, 1)
        grid = gl.GLGridItem()
        grid.setSize(4, 4)
        grid.setSpacing(.5, .5)
        self.view.addItem(grid)
        self.axes = []
        self.labels = []
        for i, color in enumerate(COLORS):
            end = np.eye(3)[i]*1.5
            self.view.addItem(gl.GLLinePlotItem(pos=np.vstack((-end, end)), color=(*color[:3], .55), width=1, antialias=True))
            self.view.addItem(gl.GLTextItem(pos=end, text='WRF +'+'XYZ'[i], color=(220,220,220,255)))
            self.axes.append(gl.GLLinePlotItem(pos=np.zeros((2,3)), color=color, width=5, antialias=True))
            self.labels.append(gl.GLTextItem(pos=np.zeros(3), text='IMU +'+'XYZ'[i], color=tuple(int(c*255) for c in color)))
            self.view.addItem(self.axes[-1])
            self.view.addItem(self.labels[-1])
        self.shortcut = QShortcut(QKeySequence('Z'), self)
        self.shortcut.activated.connect(self.zero)
        self.selector.currentTextChanged.connect(self.refresh)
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
            return
        self.zeros[side] = sample[0]
        self.last_error = ''
        self.refresh()

    def refresh(self, *_):
        side = self.selector.currentText()
        sample = self.latest.get(side)
        fresh = sample is not None and time.monotonic()-sample[1] <= MAX_AGE
        visible = fresh and side in self.zeros
        for item in self.axes + self.labels:
            item.setVisible(visible)
        suffix = (' | '+self.last_error) if self.last_error else ''
        if not fresh:
            self.status.setText(f'{side.upper()}: no fresh data'+suffix)
            self.readout.clear()
            return
        raw, _, count = sample
        if not visible:
            self.status.setText(f'{side.upper()}: '+(f'Settling {count}/{SETTLE_COUNT}' if count < SETTLE_COUNT else 'Ready — press Z')+suffix)
            self.readout.clear()
            return
        r = REFERENCE * self.zeros[side].inv() * raw
        matrix = r.as_matrix()
        for i in range(3):
            end = matrix[:, i]
            self.axes[i].setData(pos=np.vstack((np.zeros(3), end)))
            self.labels[i].setData(pos=end*1.08)
        q = r.as_quat()[[3,0,1,2]]
        angle = np.degrees((REFERENCE.inv()*r).magnitude())
        self.status.setText(f'{side.upper()}: tracking | rotation from zero: {angle:.2f} deg'+suffix)
        self.readout.setText('Local axes in WRF [X, Y, Z]\n'+'\n'.join(f'IMU +{a}: {matrix[:,i]}' for i,a in enumerate('XYZ'))+f'\nWRF quaternion [w,x,y,z]: {np.round(q,5)}')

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
