"""Interactive WRF-to-camera optical and pose calibration; three nested modes."""
import argparse
import json
import time
from pathlib import Path
from scipy.optimize import least_squares
import cv2
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

CAMERA_INDEX = 0
WIDTH, HEIGHT, FPS = 1280, 720, 30
HFOV_DEG = 110.0
PITCH_DEG = 40.0
# Optional measured OpenCV intrinsics at the actual capture resolution.
CAMERA_MATRIX = None
DIST_COEFFS = None
LEFT_RCM_FUSION = np.array([-39.413, -52.663, -45.256])
CAMERA_FUSION = (0., -39.337, -40.776)
PEGS = {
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

def fusion_to_wrf(p):
    x, y, z = np.asarray(p) - LEFT_RCM_FUSION
    return np.array([y, -x, z])

def capture(index):
    cap = cv2.VideoCapture(index)
    try:
        if not cap.isOpened():
            raise RuntimeError(f'Cannot open camera {index}')
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        for prop, val in [(cv2.CAP_PROP_FRAME_WIDTH, WIDTH), (cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT), (cv2.CAP_PROP_FPS, FPS)]:
            cap.set(prop, val)
        frame = None
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline or frame is None:
            ok, img = cap.read()
            if ok and img is not None:
                frame = img
            if time.monotonic() > deadline + 3:
                break
        if frame is None:
            raise RuntimeError('No camera frame received')
        return frame
    finally:
        cap.release()

def nominal(w, h):
    a = np.deg2rad(PITCH_DEG)
    c, s = np.cos(a), np.sin(a)
    R = np.array([[0., -1., 0.], [-s, 0., -c], [c, 0., -s]])
    C = fusion_to_wrf(CAMERA_FUSION)
    f = w / (2 * np.tan(np.deg2rad(HFOV_DEG)/2))
    K = np.array([[f,0,(w-1)/2],[0,f,(h-1)/2],[0,0,1.]])
    return K, np.zeros(5), cv2.Rodrigues(R)[0], (-R@C).reshape(3,1)


def project_points(xyz, r, t, K, D):
    return cv2.projectPoints(xyz, r, t, K, D)[0].reshape(-1,2)


MODES = ('fixed_pose', 'fixed_position', 'unconstrained')


def fit_mode(xyz, uv, K0, D0, r0, t0, w, h, mode):
    # Dimensionless optimization variables improve numerical conditioning.
    R0 = cv2.Rodrigues(r0)[0]
    C0 = (-R0.T @ t0).ravel()
    d0 = np.asarray(D0).ravel()
    x0 = np.r_[np.log([K0[0,0]/w, K0[1,1]/w]),
               K0[0,2]/w, K0[1,2]/h, d0]
    lo = np.r_[np.log([.05,.05]), -.25,-.25, [-2,-2,-.2,-.2,-2]]
    hi = np.r_[np.log([5.,5.]), 1.25,1.25, [2,2,.2,.2,2]]
    if mode != 'fixed_pose':
        x0 = np.r_[x0, np.zeros(3)]
        lo = np.r_[lo, [-np.pi]*3]; hi = np.r_[hi, [np.pi]*3]
    if mode == 'unconstrained':
        x0 = np.r_[x0, np.zeros(3)]
        lo = np.r_[lo, [-2.]*3]; hi = np.r_[hi, [2.]*3]
    if np.any(x0 < lo) or np.any(x0 > hi):
        raise ValueError('Initial intrinsics outside optimization bounds')

    def unpack(x):
        fx, fy = w*np.exp(x[:2])
        K = np.array([[fx,0,x[2]*w],[0,fy,x[3]*h],[0,0,1.]])
        D = x[4:9].copy()
        R = R0 if mode == 'fixed_pose' else cv2.Rodrigues(x[9:12])[0] @ R0
        C = C0 if mode != 'unconstrained' else C0 + 100*x[12:15]
        r = cv2.Rodrigues(R)[0]
        t = (-R@C).reshape(3,1)
        return K,D,R,C,r,t

    def residual(x):
        K,D,R,C,r,t = unpack(x)
        depth = ((xyz-C)@R.T)[:,2]
        # Soft cheirality penalty; final solution must have positive depths.
        pred = project_points(xyz,r,t,K,D)
        return np.r_[(pred-uv).ravel(), 100*np.maximum(0,1-depth)]

    opt = least_squares(residual,x0,bounds=(lo,hi),x_scale='jac',
                        max_nfev=4000,ftol=1e-10,xtol=1e-10,gtol=1e-10)
    K,D,R,C,r,t = unpack(opt.x)
    if np.any(((xyz-C)@R.T)[:,2]<=0):
        raise RuntimeError('Fitted points behind camera')
    fitted = project_points(xyz,r,t,K,D)
    if not np.isfinite(fitted).all(): raise RuntimeError('Invalid projection')
    errors = np.linalg.norm(fitted-uv,axis=1)
    singular = np.linalg.svd(opt.jac[:2*len(xyz)],compute_uv=False)
    cond = float(singular[0]/singular[-1]) if singular[-1]>0 else None
    angle = float(np.degrees(np.linalg.norm(cv2.Rodrigues(R@R0.T)[0])))
    return dict(K=K,D=D,r=r,t=t,uv=fitted,after=errors,
                rms_after=float(np.sqrt(np.mean(errors**2))),
                position_shift_mm=float(np.linalg.norm(C-C0)),
                orientation_shift_deg=angle, success=bool(opt.success),
                optimizer_message=str(opt.message), parameters=len(opt.x),
                jacobian_condition=cond, active_bounds=np.flatnonzero(opt.active_mask).tolist())



class PosePlot:
    """Interactive WRF plot; camera axes are columns of R.T, not R."""
    def __init__(self, xyz, names, r0, t0):
        self.xyz, self.names = xyz, names
        self.r0, self.t0 = r0, t0
        plt.ion()
        self.fig = plt.figure(figsize=(10, 8))
        self.ax = self.fig.add_subplot(111, projection='3d')
        self.fig.subplots_adjust(bottom=.23, top=.88)
        self.update({}, None)
        plt.show(block=False)

    def update(self, results, selected):
        ax = self.ax
        elev, azim = ax.elev, ax.azim
        ax.clear()
        ax.view_init(elev=elev, azim=azim)
        xyz = self.xyz
        ax.scatter(*xyz.T, color='black', s=20)
        for name, point in zip(self.names, xyz):
            ax.text(*point, name, fontsize=7)
        # Reference surface only: regular peg centres lie on a common Z plane.
        regular = xyz[2:]
        xx, yy = np.meshgrid([regular[:,0].min(), regular[:,0].max()],
                             [regular[:,1].min(), regular[:,1].max()])
        ax.plot_surface(xx, yy, np.full_like(xx, regular[:,2].mean()),
                        color='gray', alpha=.13, shade=False)
        extents = [xyz, np.zeros((1,3))]
        def axes(C, basis, length, style, alpha):
            for i, color in enumerate(('red','green','blue')):
                end = C + length*basis[:,i]
                ax.plot(*np.vstack([C,end]).T, color=color, linestyle=style,
                        alpha=alpha, linewidth=2)
                ax.text(*end, 'XYZ'[i], color=color, fontsize=8, alpha=alpha)
                extents.append(end[None,:])
        axes(np.zeros(3), np.eye(3), 18, '-', 1)
        ax.text(0,0,0,'WRF', fontsize=9)
        poses = [('Nominal', self.r0, self.t0, 'gray', 'o', ':')]
        colors = ('#e69f00','#009e73','#cc79a7')
        markers = ('s','^','D')
        styles = ('--','-.','-')
        for i, mode in enumerate(MODES):
            if mode in results:
                f = results[mode]
                poses.append((f'{i+1}: {mode}', f['r'], f['t'], colors[i], markers[i], styles[i]))
        handles = []
        # Draw every pose at its true location; coincident centres are intentional.
        for label, r, t, color, marker, style in poses:
            R = cv2.Rodrigues(r)[0]
            C = (-R.T @ t).ravel()
            active = selected is not None and label.endswith(selected) and label != 'Nominal'
            ax.scatter(*C, color=color, marker=marker, s=85 if active else 48,
                       depthshade=False, facecolors='none' if label=='Nominal' else color)
            axes(C, R.T, 24, style, 1 if active else .65)
            end = C + 65*R.T[:,2]
            ax.plot(*np.vstack([C,end]).T, color=color, linestyle=style, alpha=.7)
            extents.extend([C[None,:],end[None,:]])
            handles.append(Line2D([0],[0], color=color, marker=marker, linestyle=style, label=label))
        ax.legend(handles=handles, loc='upper left', fontsize=8)
        points = np.vstack(extents)
        mid = (points.max(0)+points.min(0))/2
        half = max(np.ptp(points,axis=0))/2+8
        ax.set_xlim(mid[0]-half,mid[0]+half)
        ax.set_ylim(mid[1]-half,mid[1]+half)
        ax.set_zlim(mid[2]-half,mid[2]+half)
        ax.set_box_aspect((1,1,1))
        ax.set(xlabel='WRF X (mm)', ylabel='WRF Y (mm)', zlabel='WRF Z (mm)',
               title='Camera poses and peg centres | selected: '+str(selected or 'nominal'))
        for artist in list(self.fig.texts): artist.remove()
        lines = ['Camera axes: X red, Y green, Z blue (forward); long coloured line = optical axis.',
                 'Gray surface = regular peg-centre footprint, not measured board edges.',
                 'Nominal and fixed-position centres coincide; overlapping axes are expected.']
        for i, mode in enumerate(MODES):
            if mode in results:
                f=results[mode]; R=cv2.Rodrigues(f['r'])[0]; C=(-R.T@f['t']).ravel()
                lines.append(f'{i+1} {mode}: C=({C[0]:.2f}, {C[1]:.2f}, {C[2]:.2f}) mm | '
                             f'RMS {f["rms_after"]:.2f} px | shift {f["position_shift_mm"]:.2f} mm | '
                             f'rotation {f["orientation_shift_deg"]:.2f} deg' + ('' if f['success'] else ' | NOT CONVERGED'))
        self.fig.text(.025,.025,'\n'.join(lines),fontsize=8,va='bottom')
        self.fig.canvas.draw_idle()

    def pump(self):
        if plt.fignum_exists(self.fig.number):
            self.fig.canvas.flush_events()


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--camera', type=int, default=CAMERA_INDEX)
    ap.add_argument('--image', help='Existing raw photograph')
    ap.add_argument('--intrinsics', type=Path, help='JSON with camera_matrix, dist_coeffs, image_width, image_height (OpenCV pinhole model)')
    ap.add_argument('--output', type=Path, default=Path.cwd() / 'overlay_calibration')
    ap.add_argument('--peg-z-offset', type=float, default=0., help='WRF Z offset in mm for regular pegs only')
    ap.add_argument('--mode', choices=(*MODES,'all'), default='all')
    args = ap.parse_args()
    raw = cv2.imread(args.image) if args.image else capture(args.camera)
    if raw is None: raise RuntimeError('Cannot read image')
    h,w = raw.shape[:2]
    K,D,r0,t0 = nominal(w,h)
    source = 'nominal HFOV; zero distortion'
    if args.intrinsics:
        data = json.loads(args.intrinsics.read_text())
        if (data['image_width'],data['image_height']) != (w,h):
            raise ValueError('Intrinsic calibration resolution must match photograph')
        K,D = np.array(data['camera_matrix'],float), np.array(data['dist_coeffs'],float)
        source = str(args.intrinsics)
    elif CAMERA_MATRIX is not None:
        if (w,h)!=(WIDTH,HEIGHT): raise ValueError('Configured intrinsic resolution mismatch')
        K = np.asarray(CAMERA_MATRIX,float)
        D = np.zeros(5) if DIST_COEFFS is None else np.asarray(DIST_COEFFS,float)
        source = 'script constants'
    if K.shape!=(3,3) or not np.isfinite(K).all() or min(K[0,0],K[1,1])<=0 or not np.isfinite(D).all():
        raise ValueError('Invalid intrinsics')
    D = np.asarray(D,float).ravel()
    if D.size == 4: D = np.r_[D,0.]
    if D.size != 5: raise ValueError("Only OpenCV 4/5 coefficient pinhole distortion supported")
    if not np.allclose(K, [[K[0,0],0,K[0,2]],[0,K[1,1],K[1,2]],[0,0,1]]):
        raise ValueError("Only zero-skew standard pinhole intrinsics supported")
    names = list(PEGS)
    xyz = np.array([fusion_to_wrf(p) for p in PEGS.values()],float)
    xyz[2:,2] += args.peg_z_offset
    initial = project_points(xyz,r0,t0,K,D)
    plot = PosePlot(xyz, names, r0, t0)
    clicks = []
    result = None
    results = {}
    selected = MODES[0] if args.mode == "all" else args.mode
    show_nominal = True
    status = 'Click actual centres in order; U undo; R reset; H hide nominal'
    args.output.mkdir(parents=True,exist_ok=True)
    def save_image(name,img):
        if not cv2.imwrite(str(args.output/name),img): raise IOError('Cannot save '+name)
    save_image('raw_photo.png',raw)
    # Explicit display scaling keeps mouse coordinates in original image pixels.
    scale = min(1., 1280/w, 760/h)
    dw,dh = round(w*scale),round(h*scale)
    win = 'Peg extrinsic calibration'
    cv2.namedWindow(win,cv2.WINDOW_AUTOSIZE)
    def mouse(event,x,y,flags,param):
        nonlocal result,status
        if event==cv2.EVENT_LBUTTONDOWN and len(clicks)<len(names) and y<dh:
            clicks.append([(x+.5)*w/dw-.5,(y+.5)*h/dh-.5]); result=None; results.clear()
            plot.update(results, None)
            status = 'All points selected. Press C to fit.' if len(clicks)==len(names) else 'Click next actual centre'
    cv2.setMouseCallback(win,mouse)
    def render():
        img=raw.copy()
        rad=max(4,round(w/250)); fs=max(.4,w/2200); thick=max(1,round(w/900))
        def point(p): return tuple(np.rint(p).astype(int))
        def visible(p): return np.isfinite(p).all() and 0<=p[0]<w and 0<=p[1]<h
        for i,name in enumerate(names):
            color=(0,255,0) if i==0 else (0,0,255) if i==1 else (255,255,0)
            if show_nominal and visible(initial[i]):
                q=point(initial[i]); cv2.circle(img,q,rad+2,(0,165,255),thick,cv2.LINE_AA)
                cv2.putText(img,name,(q[0]+rad,q[1]-rad),0,fs,(0,165,255),thick,cv2.LINE_AA)
            if i<len(clicks):
                q=point(clicks[i]); cv2.drawMarker(img,q,(255,255,255),cv2.MARKER_CROSS,rad*3,thick)
            if result is not None and visible(result['uv'][i]):
                q=point(result['uv'][i]); cv2.circle(img,q,rad,color,thick+1,cv2.LINE_AA)
                cv2.line(img,point(clicks[i]),q,(255,0,255),thick,cv2.LINE_AA)
                cv2.putText(img,name,(q[0]+rad,q[1]+rad+10),0,fs,color,thick,cv2.LINE_AA)
        return img
    try:
        while True:
            overlay=render()
            view=cv2.resize(overlay,(dw,dh),interpolation=cv2.INTER_AREA)
            view=cv2.copyMakeBorder(view,0,86,0,0,cv2.BORDER_CONSTANT,value=(25,25,25))
            prompt=f'Click {names[len(clicks)]} ({len(clicks)+1}/14)' if len(clicks)<14 else f'14/14 selected | C fit | S save | 1/2/3 view | {selected}'
            for j,line in enumerate([prompt,status,'Orange: nominal | White: clicked | Cyan/green/red: fitted | U undo R reset H toggle Q quit']):
                cv2.putText(view,line,(8,dh+20+j*25),0,.48,(240,240,240),1,cv2.LINE_AA)
            cv2.imshow(win,view)
            plot.pump()
            key=cv2.waitKey(30)&255
            if key in (27,ord('q')) or cv2.getWindowProperty(win,cv2.WND_PROP_VISIBLE)<1: break
            if key==ord('h'): show_nominal=not show_nominal
            if key==ord('u') and clicks: clicks.pop(); result=None; results.clear(); status='Last click removed'; plot.update(results, None)
            if key==ord('r'): clicks.clear(); result=None; results.clear(); status='Reset'; plot.update(results, None)
            if key in (ord('1'),ord('2'),ord('3')):
                candidate = MODES[key-ord('1')]
                if candidate in results:
                    selected = candidate; result = results[selected]
                    plot.update(results, selected)
                    status = f'{selected}: RMS {result["rms_after"]:.2f} px'
            if key==ord('c'):
                if len(clicks)!=len(names): status='Select all points first'; continue
                results.clear(); result=None
                uv=np.array(clicks,float)
                before=np.linalg.norm(initial-uv,axis=1)
                rms_before=float(np.sqrt(np.mean(before**2)))
                for mode in MODES if args.mode=='all' else (args.mode,):
                    try:
                        fit=fit_mode(xyz,uv,K,D,r0,t0,w,h,mode)
                        fit.update(before=before,rms_before=rms_before)
                        results[mode]=fit
                        print(f'{mode}: RMS {rms_before:.3f} -> {fit["rms_after"]:.3f} px; '
                              f'centre shift {fit["position_shift_mm"]:.3f} mm; '
                              f'rotation {fit["orientation_shift_deg"]:.3f} deg; '
                              f'converged={fit["success"]}; condition={fit["jacobian_condition"]}')
                        print('K:',fit['K'], 'D:',fit['D'])
                        for name,e in zip(names,fit['after']): print(f'  {name}: {e:.3f} px')
                    except (ValueError,RuntimeError,cv2.error,np.linalg.LinAlgError) as exc:
                        print(f'{mode} failed: {exc}')
                if results:
                    selected=next(iter(results)); result=results[selected]
                    status=f'{selected}: RMS {result["rms_after"]:.2f} px | 1/2/3 view | S save'
                else: status='All fits failed; see console'
                plot.update(results, selected if results else None)
            if key==ord('s'):
                if not results: status='Fit with C before saving'; continue
                previous=selected
                comparison={}
                all_payloads={}
                for mode,fit in results.items():
                    result=fit
                    R=cv2.Rodrigues(fit['r'])[0]; t=fit['t']
                    metrics={k:fit[k] for k in ('rms_before','rms_after','position_shift_mm',
                        'orientation_shift_deg','success','optimizer_message','parameters',
                        'jacobian_condition','active_bounds')}
                    payload=dict(mode=mode,image_width=w,image_height=h,
                        camera_matrix=fit['K'].tolist(),dist_coeffs=fit['D'].tolist(),
                        rvec=fit['r'].ravel().tolist(),tvec=t.ravel().tolist(),
                        R_wrf_to_camera=R.tolist(),camera_position_wrf_mm=(-R.T@t).ravel().tolist(),
                        intrinsics_source=source,convention='X_camera = R_wrf_to_camera @ X_wrf + tvec; mm; OpenCV pinhole',
                        peg_z_offset_mm=args.peg_z_offset,rms_before_px=fit['rms_before'],rms_after_px=fit['rms_after'],
                        diagnostics=metrics,points=[dict(name=n,wrf_mm=p.tolist(),clicked_px=q,
                        nominal_px=b.tolist(),fitted_px=a.tolist(),error_px=float(e))
                        for n,p,q,b,a,e in zip(names,xyz,clicks,initial,fit['uv'],fit['after'])])
                    (args.output/f'camera_calibration_{mode}.json').write_text(json.dumps(payload,indent=2))
                    all_payloads[str(MODES.index(mode)+1)] = payload
                    save_image(f'overlay_{mode}.png',render())
                    comparison[mode]=dict(**metrics,camera_matrix=payload['camera_matrix'],
                        dist_coeffs=payload['dist_coeffs'],camera_position_wrf_mm=payload['camera_position_wrf_mm'])
                    if mode==previous:
                        (args.output/'camera_calibration.json').write_text(json.dumps(payload,indent=2))
                        save_image('calibrated_overlay.png',render())
                selected=previous; result=results[selected]
                (args.output/'comparison.json').write_text(json.dumps(comparison,indent=2))
                R0 = cv2.Rodrigues(r0)[0]
                combined = dict(selected_mode=previous, requested_mode=args.mode,
                    missing_modes=[m for m in MODES if m not in results],
                    nominal=dict(camera_matrix=K.tolist(), dist_coeffs=D.tolist(),
                        rvec=r0.ravel().tolist(), tvec=t0.ravel().tolist(),
                        R_wrf_to_camera=R0.tolist(), camera_position_wrf_mm=(-R0.T@t0).ravel().tolist()),
                    modes=all_payloads)
                (args.output/'camera_calibration_all_modes.json').write_text(json.dumps(combined,indent=2))
                plot.fig.savefig(args.output/'camera_pose_comparison.png',dpi=160)
                status='Saved all available fits and 3D plot'; print(status)
    finally:
        cv2.destroyAllWindows()
        plt.close(plot.fig)

if __name__=='__main__': main()
