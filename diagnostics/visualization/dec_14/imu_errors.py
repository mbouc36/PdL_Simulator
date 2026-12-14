"""Guided single-IMU diagnostics. Compare the three project tracker implementations."""
import argparse
import csv
import json
import sys
import time
from pathlib import Path
from datetime import datetime, timezone
from collections import deque
import numpy as np
from scipy.spatial.transform import Rotation as R

MODES = ('gyro', 'imu6', 'marg9')
AXES = 'xyz'
TESTS = ['Stationary sensors', 'Stationary drift', 'Six-position acceleration',
         'Slow rotations', 'Return to zero', 'Fast versus slow',
         'Magnetic environment', 'Fusion comparison']
REFERENCE = R.from_matrix([[0,0,1],[0,-1,0],[1,0,0]])

def angle(r): return np.degrees(r.magnitude())
def vec(r): return np.degrees(r.as_rotvec())
def parse(line, fmt, side):
    p = np.asarray(line.strip().split(','), float)
    n = {'dual':23, 'single10':10, 'single9':9}[fmt]
    if len(p) != n: raise ValueError('Unexpected packet length')
    v = p[5:14] if fmt=='dual' and side=='left' else p[14:23] if fmt=='dual' else p[-9:]
    t = None if fmt=='single9' else p[0]/1000
    if not np.isfinite(v).all() or (t is not None and not np.isfinite(t)): raise ValueError('Nonfinite packet')
    return t,v

def stats(rows, base, expected=None, gyro_range=125):
    a = np.array([r['cal'] for r in rows]); raw=np.array([r['raw'] for r in rows]); dt=np.array([r['dt'] for r in rows])
    out={'samples':len(rows),'duration_s':float(sum(dt)), 'rate_hz':float(1/dt.mean()), 'dt_mean_ms':float(dt.mean()*1000), 'dt_max_ms':float(dt.max()*1000), 'dt_std_ms':float(dt.std()*1000)}
    for name, data in [('raw',raw),('cal',a)]:
        for j,s in enumerate(('acc','gyro','mag')):
            v=data[:,3*j:3*j+3]; norm=np.linalg.norm(v,axis=1)
            for k,axis in enumerate(AXES):
                out[f'{name}_{s}_{axis}_mean']=float(v[:,k].mean()); out[f'{name}_{s}_{axis}_std']=float(v[:,k].std())
            for k,f in [('mean',np.mean),('std',np.std),('min',np.min),('max',np.max)]: out[f'{name}_{s}_norm_{k}']=float(f(norm))
    out['gyro_peak_axis_dps']=float(np.abs(raw[:,3:6]).max()); out['gyro_near_range_samples']=int(np.sum(np.max(np.abs(raw[:,3:6]),axis=1)>=.95*gyro_range))
    for m in MODES:
        rr=R.from_quat([r[m].as_quat() for r in rows]); rel=base[m].inv()*rr; end=rel.mean(); errors=angle(rel); jitter=angle(rr.mean().inv()*rr)
        out.update({f'{m}_mean_from_base_deg':float(angle(end)),f'{m}_last_from_base_deg':float(errors[-1]),f'{m}_max_from_base_deg':float(errors.max()),f'{m}_jitter_rms_deg':float(np.sqrt(np.mean(jitter**2))),f'{m}_net_change_deg':float(angle(rr[0].inv()*rr[-1]))})
        for k,x in enumerate(vec(end)): out[f'{m}_rotvec_{AXES[k]}_deg']=float(x)
        if expected is not None:
            e=angle(expected.inv()*rel); out[f'{m}_nominal_rmse_deg']=float(np.sqrt(np.mean(e**2))); out[f'{m}_nominal_mean_pose_error_deg']=float(angle(expected.inv()*end))
    for first, second in [('gyro','imu6'),('gyro','marg9'),('imu6','marg9')]:
        out[f'{first}_{second}_relative_disagreement_deg']=float(angle((base[first].inv()*rows[-1][first]).inv()*(base[second].inv()*rows[-1][second])))
    return out

def mean_pose(rows): return {m:R.from_quat([r[m].as_quat() for r in rows]).mean() for m in MODES}

def protocol(test):
    # phase, instruction, duration, baseline reset, nominal axis/angle, moving
    def p(name,msg,sec=5,base=False,target=None,moving=False): return (name,msg,sec,base,target,moving)
    initial='Rest tool in marked initial pose (+X approximately up, +Z forward).'
    if test==0: return [p('stationary',initial,60,True)]
    if test==1: return [p('baseline',initial,5,True),p('drift','Do not move the tool.',120)]
    if test==2: return [p(f'{a}{s:+d}',f'Point {"+" if s>0 else "-"}{a.upper()} upward. Rest or support tool.',5,i==0) for i,(a,s) in enumerate((a,s) for a in AXES for s in (1,-1))]
    if test==3: return [p('baseline',initial,5,True)]+[p(f'{a}{s:+d}',f'From ORIGINAL pose, slowly rotate {s:+d} degrees about original local {a.upper()} (right-hand rule). Hold final pose.',5,False,(a,s)) for a in AXES for s in (90,-90)]
    if test==4: return [p('baseline',initial,5,True)]+[p(f'return_{i}','Rotate away, then return to the marked original pose. Rest tool.',5,False,('x',0)) for i in range(1,6)]
    if test==5:
        phases=[]
        for speed in ('slow','fast'):
            phases += [p(speed+'_baseline',initial,5,True),p(speed+'_motion',f'After clicking Start, rotate +90 degrees about original local Z {"over about 3 seconds" if speed=="slow" else "in about 0.5–1 second, safely"}; then hold.',6,False,None,True),p(speed+'_endpoint','Keep the final pose unchanged.',5,False,('z',90))]
        return phases
    if test==6: return [p('clean',initial+' Away from magnetic objects.',10,True),p('disturbed','Keep tool fixed; bring a representative nearby metal object into the environment (no strong magnets).',10),p('restored','Remove object without moving tool.',10)]
    return [p('baseline',initial,5,True),p('stationary','Keep tool still.',30),p('motion','After Start, rotate freely and slowly, then return to original pose before capture ends.',20,False,None,True),p('return','Rest in original pose.',10,False,('x',0))]

def main():
    ap=argparse.ArgumentParser(description=__doc__); ap.add_argument('--port'); ap.add_argument('--baud',type=int); ap.add_argument('--format',choices=['dual','single10','single9'],default='dual'); ap.add_argument('--gyro-range',type=float,default=125); ap.add_argument('--output',type=Path,default=Path(__file__).parent/'imu_validation_results'); args=ap.parse_args()
    import serial
    from PyQt5 import QtCore, QtWidgets
    import pyqtgraph as pg
    import pyqtgraph.opengl as gl
    for parent in Path(__file__).resolve().parents:
        if (parent / 'tools' / 'imu_orientation.py').is_file():
            sys.path.insert(0, str(parent))
            break
    else:
        raise ModuleNotFoundError('Cannot locate project root containing tools/imu_orientation.py')
    from tools.imu_orientation import IMUQuaternionTracker
    from tools.imu_orientation2 import IMUQuaternionTracker6axis
    from tools.imu_orientation_gyro import IMUQuaternionTrackerGyro
    if args.port is None or args.baud is None:
        from update_config import load_config
        cfg=load_config(); args.port=args.port or cfg['serial_port']; args.baud=args.baud or cfg['baud_rate']
    class Worker(QtCore.QThread):
        sample=QtCore.pyqtSignal(object); failed=QtCore.pyqtSignal(str)
        def __init__(self,side,gain): super().__init__(); self.side=side; self.gain=gain
        def run(self):
            try:
                trackers = {
                    'gyro': IMUQuaternionTrackerGyro(self.side, use_offset=False),
                    'imu6': IMUQuaternionTracker6axis(self.side, use_offset=False),
                    'marg9': IMUQuaternionTracker(self.side, use_offset=False),
                }
                for mode in ('imu6', 'marg9'):
                    trackers[mode].set_gain(self.gain)
                tr = trackers['marg9']
                coeff={k:np.array([getattr(tr,k)[a] for a in AXES],float) for k in ('accOffset','accScale','gOffset','magOffset','magScale')}
                if not all(np.isfinite(v).all() for v in coeff.values()) or any(np.any(coeff[k]<=0) for k in ('accScale','magScale')): raise ValueError('Invalid calibration coefficients')
                for mode, keys in [('gyro', ('gOffset',)), ('imu6', ('accOffset','accScale','gOffset'))]:
                    for key in keys:
                        actual = np.array([getattr(trackers[mode], key)[axis] for axis in AXES], float)
                        if not np.allclose(actual, coeff[key], rtol=0, atol=1e-12):
                            raise ValueError(f'Calibration mismatch: {mode} {key}')
                prev=None; bad=0; gaps=0
                with serial.Serial(args.port,args.baud,timeout=.2) as ser:
                    while not self.isInterruptionRequested():
                        line=ser.readline()
                        if not line: continue
                        now=time.monotonic()
                        try: stamp,raw=parse(line.decode(),args.format,self.side)
                        except (ValueError,UnicodeError): bad+=1; continue
                        stamp=now if stamp is None else stamp; old=prev; prev=stamp
                        if old is None: continue
                        dt=stamp-old
                        if not 0<dt<=.5: gaps+=1; continue
                        a=(raw[:3]-coeff['accOffset'])*coeff['accScale']; g=raw[3:6]-coeff['gOffset']; m=(raw[6:]-coeff['magOffset'])*coeff['magScale']
                        # Use identical raw packets and timestamps; trackers calibrate internally.
                        # Synchronize previous_time even after a skipped packet or timestamp gap.
                        packet = [str(stamp*1000)] + [str(float(v)) for v in raw]
                        q = {}
                        for mode, tracker in trackers.items():
                            tracker.previous_time = old*1000
                            returned = tracker.get_quaternion(packet.copy())
                            if returned is None:
                                raise ValueError(f'{mode}: tracker rejected a valid packet')
                            q[mode] = np.asarray(returned, dtype=float)
                            if q[mode].shape != (4,) or not np.isfinite(q[mode]).all() or np.linalg.norm(q[mode])<1e-9:
                                raise ValueError(f'{mode}: invalid fusion quaternion')
                        row=dict(t=now,stamp=stamp,dt=dt,raw=raw,cal=np.r_[a,g,m],bad=bad,gaps=gaps,coeff={k:v.tolist() for k,v in coeff.items()})
                        for mode in MODES: row[mode]=R.from_quat(q[mode][[1,2,3,0]]); row[mode+'_qnorm']=float(np.linalg.norm(q[mode]))
                        self.sample.emit(row)
            except Exception as e: self.failed.emit(str(e))
    class GUI(QtWidgets.QWidget):
        def __init__(self):
            super().__init__(); self.setWindowTitle('Single IMU validation'); self.resize(1200,900); self.worker=None; self.latest=None; self.zero=None; self.history=deque(maxlen=6000); self.rows=[]; self.phases=[]; self.index=0; self.active=False; self.base=None; self.completed=set(); self.run_dir=None; self.started=0; self.queue=[]
            layout=QtWidgets.QVBoxLayout(self); bar=QtWidgets.QHBoxLayout(); layout.addLayout(bar)
            self.side=QtWidgets.QComboBox(); self.side.addItems(['left','right']); bar.addWidget(self.side); self.gain=QtWidgets.QDoubleSpinBox(); self.gain.setRange(.001,1); self.gain.setDecimals(3); self.gain.setValue(.1); bar.addWidget(QtWidgets.QLabel('Gain')); bar.addWidget(self.gain)
            self.connect_btn=QtWidgets.QPushButton('Connect'); bar.addWidget(self.connect_btn); self.connect_btn.clicked.connect(self.connect_sensor)
            self.zero_btn=QtWidgets.QPushButton('Zero display'); bar.addWidget(self.zero_btn); self.zero_btn.clicked.connect(self.set_zero)
            self.mode=QtWidgets.QComboBox(); self.mode.addItems(MODES); bar.addWidget(self.mode)
            self.status=QtWidgets.QLabel('Disconnected'); layout.addWidget(self.status)
            body=QtWidgets.QHBoxLayout(); layout.addLayout(body,1); self.view=gl.GLViewWidget(); self.view.setCameraPosition(distance=5,elevation=25,azimuth=40); body.addWidget(self.view,1); grid=gl.GLGridItem(); self.view.addItem(grid); self.lines=[]
            for j,c in enumerate([(1,.2,.2,1),(.2,1,.2,1),(.25,.55,1,1)]):
                line=gl.GLLinePlotItem(pos=np.zeros((2,3)),color=c,width=4,antialias=True); self.view.addItem(line); self.lines.append(line)
            self.plots=[]; plotbox=QtWidgets.QVBoxLayout(); body.addLayout(plotbox,1)
            for title in ('Calibrated acceleration (g)','Calibrated gyro (deg/s)','Calibrated magnetic field (normalized)','Rotation from display zero (deg; gyro / 6 / 9)'):
                plot=pg.PlotWidget(title=title); plot.addLegend(); plot.setLabel('bottom','Time','s'); plotbox.addWidget(plot); self.plots.append([plot.plot(pen=c,name=n) for c,n in zip(('r','g','b'),MODES if title.startswith('Rotation') else AXES)])
            self.diag=QtWidgets.QLabel(); self.diag.setWordWrap(True); layout.addWidget(self.diag)
            controls=QtWidgets.QHBoxLayout(); layout.addLayout(controls); self.test=QtWidgets.QComboBox(); self.test.addItems(TESTS); controls.addWidget(self.test)
            for name,fn in [('Select test',self.select_test),('Run all',self.run_all),('Start phase',self.start_phase),('Abort test',self.abort)]:
                b=QtWidgets.QPushButton(name); b.clicked.connect(fn); controls.addWidget(b)
            self.instruction=QtWidgets.QLabel('Connect, allow filter to settle, then select a test.'); self.instruction.setWordWrap(True); layout.addWidget(self.instruction); self.progress=QtWidgets.QProgressBar(); layout.addWidget(self.progress); self.log=QtWidgets.QPlainTextEdit(); self.log.setReadOnly(True); self.log.setMaximumHeight(130); layout.addWidget(self.log)
            self.timer=QtCore.QTimer(self); self.timer.timeout.connect(self.tick); self.timer.start(100)
        def connect_sensor(self):
            if self.worker is not None:
                self.abort(); self.worker.requestInterruption(); self.worker.wait(); self.worker=None; self.connect_btn.setText('Connect'); self.side.setEnabled(True); self.gain.setEnabled(True); self.latest=None; self.status.setText('Disconnected'); return
            self.history.clear(); self.zero=None; self.latest=None; self.completed.clear(); self.queue=[]; self.run_dir=args.output/(datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')+'_'+self.side.currentText()); self.run_dir.mkdir(parents=True)
            self.worker=Worker(self.side.currentText(),self.gain.value()); self.worker.sample.connect(self.receive); self.worker.failed.connect(self.failure); self.worker.start(); self.connect_btn.setText('Disconnect'); self.side.setEnabled(False); self.gain.setEnabled(False); self.status.setText('Connecting / waiting for samples')
        def failure(self,msg): self.abort(); self.status.setText('ERROR: '+msg); self.log.appendPlainText(msg)
        def receive(self,row):
            self.latest=row; self.history.append(row)
            if self.zero is None:
                self.zero={m:row[m] for m in MODES}; (self.run_dir/'metadata.json').write_text(json.dumps(dict(side=self.side.currentText(),gain=self.gain.value(),packet_format=args.format,port=args.port,baud=args.baud,gyro_range_dps=args.gyro_range,heading_offset=False,tracker_classes={'gyro':'tools.imu_orientation_gyro.IMUQuaternionTrackerGyro','imu6':'tools.imu_orientation2.IMUQuaternionTracker6axis','marg9':'tools.imu_orientation.IMUQuaternionTracker'},coefficients=row['coeff'],units={'raw':'g, deg/s, uT','cal':'g, deg/s, normalized magnetic field'}),indent=2))
            if self.active and self.started<=row['t']<=self.started+self.phases[self.index][2]: self.rows.append(row)
        def set_zero(self):
            if self.latest: self.zero={m:self.latest[m] for m in MODES}
        def select_test(self):
            if self.active: return
            self.queue=[]; self.prepare(self.test.currentIndex())
        def run_all(self):
            if self.active: return
            self.queue=list(range(1,8)); self.prepare(0)
        def prepare(self,i):
            self.test.setCurrentIndex(i); self.phases=protocol(i); self.index=0; self.base=None; self.test_id=i; self.attempt=datetime.now(timezone.utc).strftime('%H%M%S_%f'); self.show_phase()
        def show_phase(self):
            name,msg,sec,_,_,moving=self.phases[self.index]; self.instruction.setText(f'{TESTS[self.test_id]} | {self.index+1}/{len(self.phases)} | {name}: {msg} '+('Move during capture as instructed.' if moving else 'Wait until stable before Start; hold still throughout.')+f' Capture: {sec}s.'); self.progress.setValue(0)
        def start_phase(self):
            if self.active or not self.phases or self.latest is None or time.monotonic()-self.latest['t']>.5: return
            self.rows=[]; self.started=time.monotonic(); self.active=True; self.start_bad=self.latest['bad']; self.start_gaps=self.latest['gaps']
        def abort(self): self.active=False; self.phases=[]; self.queue=[]; self.rows=[]; self.instruction.setText('Test stopped. Previously saved phases retained.')
        def finish(self):
            self.active=False; name,msg,sec,reset,target,moving=self.phases[self.index]; rows=self.rows
            if len(rows)<max(5,int(sec*2)) or rows[-1]['t']-rows[0]['t']<sec*.8:
                self.log.appendPlainText('Insufficient sample coverage; repeat phase.'); self.show_phase(); return
            if reset or self.base is None: self.base=mean_pose(rows)
            expected=R.from_euler(*target,degrees=True) if target else None
            result=stats(rows,self.base,expected,args.gyro_range); result.update(test=TESTS[self.test_id],phase=name,attempt=self.attempt,side=self.side.currentText(),gain=self.gain.value(),moving=moving,invalid_packets=rows[-1]['bad']-self.start_bad,timestamp_gaps=rows[-1]['gaps']-self.start_gaps)
            if self.test_id==1 and name=='drift':
                for m in MODES: result[m+'_net_drift_deg_per_min']=result[m+'_net_change_deg']*60/(rows[-1]['t']-rows[0]['t'])
            if self.test_id==2:
                ideal=np.zeros(3); ideal[AXES.index(name[0])]=int(name[1:]); result['acc_mean_vector_error_g']=float(np.linalg.norm(np.mean([r['cal'][:3] for r in rows],axis=0)-ideal))
            stem=f'{self.test_id+1:02d}_{self.attempt}_{name}'; path=self.run_dir/(stem+'_samples.csv')
            with path.open('w',newline='') as f:
                w=csv.writer(f); w.writerow(['elapsed_s','source_time_s','dt_s','bad_total','gaps_total']+[f'{kind}_{s}_{a}' for kind in ('raw','cal') for s in ('acc','gyro','mag') for a in AXES]+[f'{m}_{k}' for m in MODES for k in ('qw','qx','qy','qz','qnorm','relative_rx_deg','relative_ry_deg','relative_rz_deg','relative_angle_deg')]);
                for r in rows:
                    values=[r['t']-self.started,r['stamp'],r['dt'],r['bad'],r['gaps'],*r['raw'],*r['cal']]
                    for m in MODES:
                        rel=self.base[m].inv()*r[m]; values.extend([*r[m].as_quat()[[3,0,1,2]],r[m+'_qnorm'],*vec(rel),float(angle(rel))])
                    w.writerow(values)
            result['sample_file']=path.name; (self.run_dir/(stem+'_summary.json')).write_text(json.dumps(result,indent=2)); summary=self.run_dir/'summary.csv'; existing=[]
            if summary.exists():
                with summary.open(newline='') as f: existing=list(csv.DictReader(f))
            existing.append(result); keys=list(dict.fromkeys(k for r in existing for k in r)); temp=summary.with_suffix('.tmp')
            with temp.open('w',newline='') as f: w=csv.DictWriter(f,fieldnames=keys); w.writeheader(); w.writerows(existing)
            temp.replace(summary); self.log.appendPlainText(f'Saved {name}: {len(rows)} samples | mean from baseline: gyro {result["gyro_mean_from_base_deg"]:.2f} / 6-axis {result["imu6_mean_from_base_deg"]:.2f} / 9-axis {result["marg9_mean_from_base_deg"]:.2f} deg | {path.name}')
            self.index+=1
            if self.index<len(self.phases): self.show_phase()
            else:
                self.completed.add(self.test_id); self.phases=[]; self.instruction.setText(f'{len(self.completed)}/8 tests completed. Results: {self.run_dir}')
                if self.queue: self.prepare(self.queue.pop(0))
        def tick(self):
            if self.active:
                elapsed=time.monotonic()-self.started; duration=self.phases[self.index][2]; self.progress.setValue(min(100,int(100*elapsed/duration)))
                if elapsed>=duration:
                    try: self.finish()
                    except Exception as e: self.active=False; self.log.appendPlainText('Save/analysis error: '+str(e))
            if self.latest is None: return
            r=self.latest; age=time.monotonic()-r['t']; self.status.setText(f'{len(self.completed)}/8 | {"LIVE" if age<.5 else "STALE"} | invalid {r["bad"]} | gaps {r["gaps"]} | dt {r["dt"]*1000:.1f} ms | heading offset OFF')
            if self.zero is None: return
            m=self.mode.currentText(); rot=REFERENCE*self.zero[m].inv()*r[m]
            for j,line in enumerate(self.lines): line.setData(pos=np.array([[0,0,0],rot.apply(np.eye(3)[j])*(1.8 if j==2 else 1)]))
            self.diag.setText(' | '.join(f'{k}: raw {np.array2string(r["raw"][j*3:j*3+3],precision=3)} cal {np.array2string(r["cal"][j*3:j*3+3],precision=3)} norm {np.linalg.norm(r["cal"][j*3:j*3+3]):.3f}' for j,k in enumerate(('Acc g','Gyro deg/s','Mag normalized')))+'\n'+ ' | '.join(f'{m}: {angle(self.zero[m].inv()*r[m]):.2f} deg, q norm {r[m+"_qnorm"]:.6f}' for m in MODES))
            h=[x for x in self.history if x['t']>=r['t']-60]; t=np.array([x['t']-r['t'] for x in h]); a=np.array([x['cal'] for x in h]);
            for j in range(3):
                for k in range(3): self.plots[j][k].setData(t,a[:,j*3+k])
            for k,m in enumerate(MODES): self.plots[3][k].setData(t,angle(self.zero[m].inv()*R.from_quat([x[m].as_quat() for x in h])))
        def closeEvent(self,event):
            if self.worker: self.worker.requestInterruption(); self.worker.wait()
            event.accept()
    app=QtWidgets.QApplication(sys.argv[:1]); gui=GUI(); gui.show(); sys.exit(app.exec_())

if __name__=='__main__': main()
