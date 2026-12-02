import json
from pathlib import Path
import cv2
import numpy as np

CAMERA_INDEX = 0
WIDTH, HEIGHT, FPS = 1280, 720, 30
CALIBRATION_FILE = Path.cwd() / 'overlay_calibration' / 'camera_calibration.json'
LEFT_RCM_FUSION = np.array([-39.413, -52.663, -45.256])
POINTS = {
    'R1C1': (-36.941, 1.259, -130.275),
    'R1C7': (30.309, -2.741, -130.275),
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
    'R9C1': (-48.316, 99.909, -128.275),
    'R9C2': (49.684, 99.909, -128.275),
}

def fusion_to_wrf(p):
    x, y, z = np.asarray(p, dtype=float) - LEFT_RCM_FUSION
    return np.array([y, -x, z])

def main():
    with CALIBRATION_FILE.open(encoding='utf-8') as f:
        data = json.load(f)
    if (data['image_width'], data['image_height']) != (WIDTH, HEIGHT):
        raise ValueError('Calibration resolution mismatch')
    K = np.asarray(data['camera_matrix'], dtype=float).reshape(3, 3)
    D = np.asarray(data['dist_coeffs'], dtype=float).reshape(-1, 1)
    rvec = np.asarray(data['rvec'], dtype=float).reshape(3, 1)
    tvec = np.asarray(data['tvec'], dtype=float).reshape(3, 1)
    if D.size not in (0, 4, 5, 8, 12, 14) or not all(np.isfinite(a).all() for a in (K,D,rvec,tvec)) or min(K[0,0],K[1,1]) <= 0:
        raise ValueError('Invalid pinhole calibration')
    R, _ = cv2.Rodrigues(rvec)
    xyz = np.array([fusion_to_wrf(p) for p in POINTS.values()])
    offset = float(data.get('peg_z_offset_mm', 0.0))
    if not np.isfinite(offset):
        raise ValueError('Invalid peg Z offset')
    # Match the original calibration for the 12 regular pegs only.
    # New R9 coordinates are treated as exact physical target coordinates.
    xyz[2:14, 2] += offset
    uv, _ = cv2.projectPoints(xyz, rvec, tvec, K, D if D.size else None)
    uv = uv.reshape(-1, 2)
    depth = (xyz @ R.T + tvec.ravel())[:, 2]
    visible = (depth > 0) & np.isfinite(uv).all(axis=1) & (uv[:,0] >= 0) & (uv[:,0] < WIDTH) & (uv[:,1] >= 0) & (uv[:,1] < HEIGHT)
    print('Loaded:', CALIBRATION_FILE.resolve())
    print('Saved calibration RMS:', data.get('rms_after_px', 'unknown'))
    for name, p, pixel, ok in zip(POINTS, xyz, uv, visible):
        print(f'{name}: WRF {p.round(3)} mm -> {pixel.round(2)} px' + ('' if ok else ' (not visible)'))
    cap = cv2.VideoCapture(CAMERA_INDEX)
    try:
        if not cap.isOpened():
            raise RuntimeError('Cannot open camera')
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
        cap.set(cv2.CAP_PROP_FPS, FPS)
        while True:
            ok, frame = cap.read()
            if not ok or frame is None:
                raise RuntimeError('Camera frame unavailable')
            if frame.shape[:2] != (HEIGHT, WIDTH):
                raise RuntimeError(f'Unexpected frame size: {frame.shape[:2]}')
            for name, pixel, ok in zip(POINTS, uv, visible):
                if not ok:
                    continue
                u, v = np.rint(pixel).astype(int)
                u, v = min(u, WIDTH-1), min(v, HEIGHT-1)
                color = (0, 255, 255) if name.startswith('R9') else (255, 255, 0)
                cv2.drawMarker(frame, (u,v), color, cv2.MARKER_CROSS, 15, 2)
                cv2.circle(frame, (u,v), 7, color, 1)
                cv2.putText(frame, name, (min(u+9, WIDTH-65), max(v-9, 15)), cv2.FONT_HERSHEY_SIMPLEX, .5, color, 1, cv2.LINE_AA)
            cv2.imshow('Known point projection | C save | Q quit', frame)
            key = cv2.waitKey(1) & 255
            if key in (ord('q'), ord('Q'), 27):
                break
            if key in (ord('c'), ord('C')):
                output = CALIBRATION_FILE.parent / 'known_points_overlay.png'
                if not cv2.imwrite(str(output), frame):
                    raise IOError('Could not save overlay')
                print('Saved:', output.resolve())
    finally:
        cap.release()
        cv2.destroyAllWindows()

if __name__ == '__main__':
    main()
