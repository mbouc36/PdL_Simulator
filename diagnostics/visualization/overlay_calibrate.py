"""Interactive WRF-to-camera extrinsic calibration. No sensors required."""
import argparse
import json
import time
from pathlib import Path
import cv2
import numpy as np

CAMERA_INDEX = 0
WIDTH, HEIGHT, FPS = 1280, 720, 30
CAMERA_FORMAT = "MJPG"
HFOV_DEG = 110.0
PITCH_DEG = 40.0
# Optional measured OpenCV intrinsics at the actual capture resolution.
#from brown intrinsics 
CAMERA_MATRIX = np.array([
    [622.0548791592757, 0.0, 601.4722523891064],
    [0.0, 623.1226599178625, 380.580434698988],
    [0.0, 0.0, 1.0]
], dtype=np.float64)

DIST_COEFFS = np.array([
    -0.22504668156191063,
    -0.027945588091929215,
     0.00026373777096575467,
     0.0026527608845589874,
     0.08763070929382942
], dtype=np.float64)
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

def verify_resolution(frame):
    if frame is None or frame.size == 0:
        raise RuntimeError('No valid image received')
    h, w = frame.shape[:2]
    if (w, h) != (WIDTH, HEIGHT):
        raise RuntimeError(
            f'Resolution mismatch: expected {WIDTH}x{HEIGHT}, got {w}x{h}. '
            'Calibration aborted; no image resizing is permitted.'
        )
    return frame


def capture(index):
    cap = cv2.VideoCapture(index)
    try:
        if not cap.isOpened():
            raise RuntimeError(f'Cannot open camera {index}')
        for prop, val in [
            (cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*CAMERA_FORMAT)),
            (cv2.CAP_PROP_FRAME_WIDTH, WIDTH),
            (cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT),
            (cv2.CAP_PROP_FPS, FPS),
        ]:
            if not cap.set(prop, val):
                print(f'Warning: driver did not confirm property {prop}')
        print(f'Requested: {WIDTH}x{HEIGHT} @ {FPS} FPS, {CAMERA_FORMAT}')
        start = time.monotonic()
        deadline = start + 7.0
        last_size = None
        while time.monotonic() < deadline:
            ok, img = cap.read()
            if not ok or img is None or img.size == 0:
                time.sleep(0.01)
                continue
            last_size = (img.shape[1], img.shape[0])
            if time.monotonic() - start < 2.0:
                continue
            if last_size != (WIDTH, HEIGHT):
                continue
            verify_resolution(img)
            fourcc = int(cap.get(cv2.CAP_PROP_FOURCC))
            fmt = ''.join(chr((fourcc >> (8*i)) & 255) for i in range(4))
            print(f'Verified frame: {WIDTH}x{HEIGHT}')
            print(f'Driver-reported FPS: {cap.get(cv2.CAP_PROP_FPS):.2f}; format: {fmt!r}')
            if fmt != CAMERA_FORMAT:
                print('Warning: reported capture format differs from requested MJPG')
            return img
        raise RuntimeError(f'Could not obtain {WIDTH}x{HEIGHT} frame; last received size: {last_size}')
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


def fit_pose(xyz, uv, K, D, r0, t0):
    ok, r, t = cv2.solvePnP(xyz, uv, K, D, r0.copy(), t0.copy(), True,
                            flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise RuntimeError('solvePnP failed')
    r,t = cv2.solvePnPRefineLM(xyz, uv, K, D, r,t)
    R = cv2.Rodrigues(r)[0]
    if not np.isfinite(r).all() or not np.isfinite(t).all() or np.any((xyz@R.T+t.ravel())[:,2]<=0):
        raise RuntimeError('Invalid pose or points behind camera')
    return r,t


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--camera', type=int, default=CAMERA_INDEX)
    ap.add_argument('--image', help='Existing raw photograph')
    ap.add_argument('--intrinsics', type=Path, help='JSON with camera_matrix, dist_coeffs, image_width, image_height (OpenCV pinhole model)')
    ap.add_argument('--output', type=Path, default=Path.cwd() / 'overlay_calibration')
    ap.add_argument('--peg-z-offset', type=float, default=0., help='WRF Z offset in mm for regular pegs only')
    args = ap.parse_args()
    raw = cv2.imread(args.image) if args.image else capture(args.camera)
    verify_resolution(raw)
    h,w = raw.shape[:2]
    print(f'Calibration image verified: {w}x{h}')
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
    names = list(PEGS)
    xyz = np.array([fusion_to_wrf(p) for p in PEGS.values()],float)
    xyz[2:,2] += args.peg_z_offset
    initial = project_points(xyz,r0,t0,K,D)
    clicks = []
    result = None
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
            clicks.append([(x+.5)*w/dw-.5,(y+.5)*h/dh-.5]); result=None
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
            prompt=f'Click {names[len(clicks)]} ({len(clicks)+1}/14)' if len(clicks)<14 else '14/14 selected | C fit | S save'
            for j,line in enumerate([prompt,status,'Orange: nominal | White: clicked | Cyan/green/red: fitted | U undo R reset H toggle Q quit']):
                cv2.putText(view,line,(8,dh+20+j*25),0,.48,(240,240,240),1,cv2.LINE_AA)
            cv2.imshow(win,view)
            key=cv2.waitKey(30)&255
            if key in (27,ord('q')) or cv2.getWindowProperty(win,cv2.WND_PROP_VISIBLE)<1: break
            if key==ord('h'): show_nominal=not show_nominal
            if key==ord('u') and clicks: clicks.pop(); result=None; status='Last click removed'
            if key==ord('r'): clicks.clear(); result=None; status='Reset'
            if key==ord('c'):
                if len(clicks)!=14: status='Select all 14 points first'; continue
                try:
                    uv=np.array(clicks,float)
                    r,t=fit_pose(xyz,uv,K,D,r0,t0)
                    fitted=project_points(xyz,r,t,K,D)
                    before=np.linalg.norm(initial-uv,axis=1); after=np.linalg.norm(fitted-uv,axis=1)
                    rms=lambda e: float(np.sqrt(np.mean(e**2)))
                    result=dict(r=r,t=t,uv=fitted,before=before,after=after,rms_before=rms(before),rms_after=rms(after))
                    status=f'RMS {rms(before):.2f} -> {rms(after):.2f} px | S save'
                    print(status)
                    for name,b,a in zip(names,before,after): print(f'{name}: {b:.2f} -> {a:.2f} px')
                    print('Camera WRF mm:',(-cv2.Rodrigues(r)[0].T@t).ravel())
                except (cv2.error,RuntimeError) as exc: result=None; status='Fit failed; check clicks'; print(exc)
            if key==ord('s'):
                if result is None: status='Fit with C before saving'; continue
                R=cv2.Rodrigues(result['r'])[0]; t=result['t']
                payload=dict(image_width=w,image_height=h,camera_fps_requested=None if args.image else FPS,camera_format_requested=None if args.image else CAMERA_FORMAT,camera_matrix=K.tolist(),dist_coeffs=D.ravel().tolist(),
                    rvec=result['r'].ravel().tolist(),tvec=t.ravel().tolist(),R_wrf_to_camera=R.tolist(),
                    camera_position_wrf_mm=(-R.T@t).ravel().tolist(),intrinsics_source=source,
                    convention='X_camera = R_wrf_to_camera @ X_wrf + tvec; mm; OpenCV pinhole',
                    peg_z_offset_mm=args.peg_z_offset,rms_before_px=result['rms_before'],rms_after_px=result['rms_after'],
                    points=[dict(name=n,wrf_mm=p.tolist(),clicked_px=q,nominal_px=b.tolist(),fitted_px=a.tolist(),error_px=float(e)) for n,p,q,b,a,e in zip(names,xyz,clicks,initial,result['uv'],result['after'])])
                (args.output/'camera_calibration.json').write_text(json.dumps(payload,indent=2))
                save_image('calibrated_overlay.png',render()); status='Saved calibration JSON and overlay'; print(status)
    finally: cv2.destroyAllWindows()

if __name__=='__main__': main()
