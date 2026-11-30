"""Single-photo CAD pegboard projection test. No sensors required."""
import argparse
import time
from pathlib import Path
import cv2
import numpy as np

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

def fusion_to_wrf(p):
    x, y, z = np.asarray(p) - LEFT_RCM_FUSION
    return np.array([y, -x, z])

def project(w, h, pitch, hfov):
    a = np.deg2rad(pitch)
    c, s = np.cos(a), np.sin(a)
    # Rows: camera right, down, forward expressed in WRF.
    R = np.array([[0., -1., 0.], [-s, 0., -c], [c, 0., -s]])
    C = fusion_to_wrf(CAMERA_FUSION)
    f = w / (2 * np.tan(np.deg2rad(hfov) / 2))
    K = np.array([[f, 0., (w-1)/2], [0., f, (h-1)/2], [0., 0., 1.]]) if CAMERA_MATRIX is None else np.asarray(CAMERA_MATRIX, dtype=float)
    D = np.zeros(5) if DIST_COEFFS is None else np.asarray(DIST_COEFFS, dtype=float)
    xyz = np.array([fusion_to_wrf(p) for p in PEGS.values()])
    cam = (R @ (xyz-C).T).T
    print('Camera WRF (mm):', C, '\nK:\n', K)
    for name, p in zip(PEGS, cam):
        if p[2] <= 0:
            yield name, None, 'behind camera'
            continue
        uv, _ = cv2.projectPoints(p.reshape(1,3), np.zeros(3), np.zeros(3), K, D)
        u,v = uv.reshape(2)
        yield name, (u,v), 'visible' if 0 <= u < w and 0 <= v < h else 'outside image'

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

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera', type=int, default=CAMERA_INDEX)
    parser.add_argument('--image', help='Use an existing photo instead of camera')
    parser.add_argument('--pitch', type=float, default=PITCH_DEG)
    parser.add_argument('--hfov', type=float, default=HFOV_DEG)
    parser.add_argument('--output', type=Path, default=Path('peg_test_output'))
    parser.add_argument('--no-display', action='store_true')
    args = parser.parse_args()
    if not 0 < args.hfov < 180:
        parser.error('HFOV must be between 0 and 180 degrees')
    raw = cv2.imread(args.image) if args.image else capture(args.camera)
    if raw is None:
        raise RuntimeError('Could not read input photo')
    h,w = raw.shape[:2]
    print(f'Actual image: {w} x {h}; pitch={args.pitch}; HFOV={args.hfov}')
    out = raw.copy()
    scale = max(0.45, w/1280 * 0.55)
    radius = max(4, round(w/160))
    thickness = max(1, round(w/640))
    for name, uv, status in project(w,h,args.pitch,args.hfov):
        print(f'{name:5s} {str(None if uv is None else np.round(uv,2)):25s} {status}')
        if status != 'visible':
            continue
        x,y = np.rint(uv).astype(int)
        color = (0,255,0) if name == 'R1C1' else (0,0,255) if name == 'R1C7' else (255,255,0)
        label = name + (' LEFT CAL' if name == 'R1C1' else ' RIGHT CAL' if name == 'R1C7' else '')
        cv2.circle(out,(x,y),radius+2,(0,0,0),thickness+2,cv2.LINE_AA)
        cv2.circle(out,(x,y),radius,color,-1,cv2.LINE_AA)
        (tw,th),_ = cv2.getTextSize(label,cv2.FONT_HERSHEY_SIMPLEX,scale,thickness)
        pos = (max(0,min(x+radius+4,w-tw-2)),max(th+2,min(y-radius,h-2)))
        cv2.putText(out,label,pos,cv2.FONT_HERSHEY_SIMPLEX,scale,(0,0,0),thickness+3,cv2.LINE_AA)
        cv2.putText(out,label,pos,cv2.FONT_HERSHEY_SIMPLEX,scale,color,thickness,cv2.LINE_AA)
    args.output.mkdir(parents=True,exist_ok=True)
    for name, img in [('raw_photo.png',raw),('peg_overlay.png',out)]:
        path = args.output/name
        if not cv2.imwrite(str(path),img):
            raise RuntimeError(f'Failed to save {path}')
        print('Saved:',path.resolve())
    if not args.no_display:
        cv2.namedWindow('Peg overlay test',cv2.WINDOW_NORMAL)
        cv2.imshow('Peg overlay test',out)
        cv2.waitKey(0)
        cv2.destroyAllWindows()

if __name__ == '__main__':
    main()
