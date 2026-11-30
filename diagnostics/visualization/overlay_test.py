
"""Single-photo calibrated CAD pegboard projection test.
No sensors required.
"""

import argparse
import json
import time
from pathlib import Path

import cv2
import numpy as np


# ============================================================
# CONFIGURATION
# ============================================================

CAMERA_INDEX = 0
FPS = 30
CAMERA_WIDTH = 1280
CAMERA_HEIGHT = 720
CAMERA_FORMAT = "MJPG"

CALIBRATION_FILE = (
    Path.cwd()
    / 'overlay_calibration'
    / 'camera_calibration.json'
)

RAW_OUTPUT_DIR = Path.cwd() / 'overlay_calibration'
OUTPUT_DIR = Path.cwd() / 'peg_test_output'

LEFT_RCM_FUSION = np.array([
    -39.413, -52.663, -45.256
])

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

CALIBRATION_PEGS = ('R1C1', 'R1C7')


# ============================================================
# FUSION TO WRF
# ============================================================

def fusion_to_wrf(p):

    x, y, z = (
        np.asarray(p, dtype=np.float64)
        - LEFT_RCM_FUSION
    )

    return np.array([y, -x, z], dtype=np.float64)


# ============================================================
# LOAD CAMERA CALIBRATION
# ============================================================

def load_calibration(path):

    path = Path(path)

    if not path.is_file():
        raise FileNotFoundError(
            f'Calibration file not found:\n'
            f'{path.resolve()}\n'
            'Run peg_extrinsic_calibration.py first.'
        )

    with path.open('r', encoding='utf-8') as f:
        data = json.load(f)

    K = np.asarray(
        data['camera_matrix'],
        dtype=np.float64
    ).reshape(3, 3)

    D = np.asarray(
        data['dist_coeffs'],
        dtype=np.float64
    ).reshape(-1, 1)

    rvec = np.asarray(
        data['rvec'],
        dtype=np.float64
    ).reshape(3, 1)

    tvec = np.asarray(
        data['tvec'],
        dtype=np.float64
    ).reshape(3, 1)

    width = int(data['image_width'])
    height = int(data['image_height'])

    peg_z_offset = float(
        data.get('peg_z_offset_mm', 0.0)
    )

    if not all(
        np.isfinite(a).all()
        for a in (K, D, rvec, tvec)
    ):
        raise ValueError(
            'Calibration contains invalid values.'
        )

    if (width, height) != (CAMERA_WIDTH, CAMERA_HEIGHT):
        raise ValueError(
            f'Calibration resolution {width}x{height} does not match '
            f'required {CAMERA_WIDTH}x{CAMERA_HEIGHT}. Recalibrate at the required resolution.'
        )

    if K[0, 0] <= 0 or K[1, 1] <= 0:
        raise ValueError('Invalid focal length.')

    if D.size not in (0, 4, 5, 8, 12, 14):
        raise ValueError('Invalid distortion coefficients.')

    if not np.isfinite(peg_z_offset):
        raise ValueError('Invalid peg Z offset.')

    if D.size == 0:
        D = None

    # WRF-to-camera rotation matrix.
    R, _ = cv2.Rodrigues(rvec)

    # Camera optical centre in WRF.
    C = (-R.T @ tvec).reshape(3)

    # Camera forward direction in WRF.
    optical_axis = R.T @ np.array([0., 0., 1.])

    pitch = np.degrees(
        np.arctan2(
            -optical_axis[2],
            np.hypot(
                optical_axis[0],
                optical_axis[1]
            )
        )
    )

    yaw = np.degrees(
        np.arctan2(
            optical_axis[1],
            optical_axis[0]
        )
    )

    print('\n' + '=' * 60)
    print('LOADED CAMERA CALIBRATION')
    print('=' * 60)

    print('File:', path.resolve())
    print(f'Resolution: {width} x {height}')

    print('\nCamera matrix K:')
    print(K)

    print('\nDistortion coefficients:')
    print(None if D is None else D.ravel())

    print('\nRotation vector:')
    print(rvec.ravel())

    print('\nTranslation vector (mm):')
    print(tvec.ravel())

    print('\nCamera position WRF (mm):')
    print(np.round(C, 4))

    print(f'\nCamera pitch: {pitch:.3f} degrees')
    print(f'Camera yaw:   {yaw:.3f} degrees')
    print(f'Peg Z offset: {peg_z_offset:.3f} mm')

    rms = data.get('rms_after_px')

    if rms is not None:
        print(f'Saved calibration RMS: {rms:.3f} px')

    print('=' * 60 + '\n')

    return {
        'K': K,
        'D': D,
        'R': R,
        'rvec': rvec,
        'tvec': tvec,
        'width': width,
        'height': height,
        'peg_z_offset': peg_z_offset,
        'rms': rms
    }


# ============================================================
# PROJECT PEGBOARD POINTS USING SAVED CALIBRATION
# ============================================================

def project(w, h, calibration):

    K = calibration['K']
    D = calibration['D']
    R = calibration['R']
    rvec = calibration['rvec']
    tvec = calibration['tvec']

    names = list(PEGS.keys())

    # Convert all CAD peg coordinates to WRF.
    xyz = np.array(
        [fusion_to_wrf(PEGS[name]) for name in names],
        dtype=np.float64
    )

    # Apply the same peg height offset used during
    # extrinsic calibration, excluding calibration spots.
    for i, name in enumerate(names):

        if name not in CALIBRATION_PEGS:
            xyz[i, 2] += calibration['peg_z_offset']

    # Transform WRF points into camera coordinates.
    cam = (R @ xyz.T + tvec).T

    for name, point_wrf, point_cam in zip(
        names, xyz, cam
    ):

        if not np.isfinite(point_cam).all():
            yield name, None, 'invalid point'
            continue

        # Reject points behind the camera.
        if point_cam[2] <= 1e-6:
            yield name, None, 'behind camera'
            continue

        # Apply saved extrinsics, intrinsics and distortion.
        uv, _ = cv2.projectPoints(
            point_wrf.reshape(1, 3),
            rvec,
            tvec,
            K,
            D
        )

        u, v = uv.reshape(2)

        if not np.isfinite([u, v]).all():
            yield name, None, 'invalid projection'
            continue

        status = (
            'visible'
            if 0 <= u < w and 0 <= v < h
            else 'outside image'
        )

        yield name, (u, v), status


# ============================================================
# CAPTURE SINGLE PHOTO
# ============================================================

def capture(index, width, height):
    if (width, height) != (CAMERA_WIDTH, CAMERA_HEIGHT):
        raise ValueError('Unexpected requested capture resolution')
    cap = cv2.VideoCapture(index)
    try:
        if not cap.isOpened():
            raise RuntimeError(f'Cannot open camera {index}')
        for prop, value in [
            (cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*CAMERA_FORMAT)),
            (cv2.CAP_PROP_FRAME_WIDTH, width),
            (cv2.CAP_PROP_FRAME_HEIGHT, height),
            (cv2.CAP_PROP_FPS, FPS),
        ]:
            if not cap.set(prop, value):
                print(f'Warning: driver did not acknowledge property {prop}')
        print(f'Requested: {width} x {height} @ {FPS} FPS, {CAMERA_FORMAT}')
        print(f'Driver reports: {cap.get(cv2.CAP_PROP_FRAME_WIDTH):g} x '
              f'{cap.get(cv2.CAP_PROP_FRAME_HEIGHT):g}, '
              f'{cap.get(cv2.CAP_PROP_FPS):g} FPS')
        code = int(cap.get(cv2.CAP_PROP_FOURCC))
        fmt = ''.join(chr((code >> (8*i)) & 255) for i in range(4))
        print(f'Driver format: {fmt!r}')
        if fmt != CAMERA_FORMAT:
            print('Warning: requested MJPG format not confirmed by driver.')
        print('Warming up camera...')
        start = time.monotonic()
        last_shape = None
        while time.monotonic() - start < 7.0:
            ok, img = cap.read()
            if not ok or img is None:
                time.sleep(0.01)
                continue
            h, w = img.shape[:2]
            last_shape = (w, h)
            if (w, h) != (width, height):
                continue
            if time.monotonic() - start >= 2.0:
                print(f'Verified captured frame: {w} x {h}')
                return img.copy()
        raise RuntimeError(
            f'No valid {width}x{height} frame received; last frame: {last_shape}. '
            'No image will be resized or projected.'
        )
    finally:
        cap.release()


# ============================================================
# MAIN
# ============================================================

def main():

    parser = argparse.ArgumentParser(
        description=__doc__
    )

    parser.add_argument(
        '--camera',
        type=int,
        default=CAMERA_INDEX
    )

    parser.add_argument(
        '--image',
        type=Path,
        help='Use an existing photo instead of camera'
    )

    parser.add_argument(
        '--calibration',
        type=Path,
        default=CALIBRATION_FILE,
        help='Path to camera_calibration.json'
    )

    parser.add_argument(
        '--output',
        type=Path,
        default=OUTPUT_DIR
    )

    parser.add_argument(
        '--no-display',
        action='store_true'
    )

    args = parser.parse_args()

    # --------------------------------------------------------
    # Load saved calibration
    # --------------------------------------------------------

    calibration = load_calibration(args.calibration)

    width = calibration['width']
    height = calibration['height']

    # --------------------------------------------------------
    # Capture or load photo
    # --------------------------------------------------------

    if args.image:

        raw = cv2.imread(str(args.image))

    else:

        raw = capture(
            args.camera,
            width,
            height
        )

    if raw is None:
        raise RuntimeError('Could not read input photo')

    h, w = raw.shape[:2]

    print(f'Actual image: {w} x {h}')

    # Require the same resolution used for calibration.
    if (w, h) != (width, height):

        raise RuntimeError(
            f'Image resolution does not match calibration.\n'
            f'Calibration: {width} x {height}\n'
            f'Actual:      {w} x {h}\n'
            'Use the same camera resolution as calibration.'
        )

    # --------------------------------------------------------
    # Draw projected peg locations
    # --------------------------------------------------------

    # Save an untouched test photograph before drawing any overlays.
    # Use a separate name to preserve the original calibration photograph.
    RAW_OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    raw_path = RAW_OUTPUT_DIR / 'raw_test_photo.png'
    if not cv2.imwrite(str(raw_path), raw):
        raise RuntimeError(f'Failed to save {raw_path}')
    print('Saved unmodified photo:', raw_path.resolve())

    out = raw.copy()

    scale = max(0.45, w / 1280 * 0.55)
    radius = max(4, round(w / 160))
    thickness = max(1, round(w / 640))

    visible_count = 0

    print('\nPROJECTED PEG LOCATIONS')
    print('-' * 60)

    for name, uv, status in project(w, h, calibration):

        print(
            f'{name:5s} '
            f'{str(None if uv is None else np.round(uv, 2)):25s} '
            f'{status}'
        )

        if status != 'visible':
            continue

        visible_count += 1

        x, y = np.rint(uv).astype(int)

        x = int(np.clip(x, 0, w - 1))
        y = int(np.clip(y, 0, h - 1))

        # Green: left calibration spot.
        # Red: right calibration spot.
        # Cyan: regular peg locations.
        if name == 'R1C1':

            color = (0, 255, 0)
            label = name + ' LEFT CAL'

        elif name == 'R1C7':

            color = (0, 0, 255)
            label = name + ' RIGHT CAL'

        else:

            color = (255, 255, 0)
            label = name

        # Black outline.
        cv2.circle(
            out,
            (x, y),
            radius + 2,
            (0, 0, 0),
            thickness + 2,
            cv2.LINE_AA
        )

        # Projected peg dot.
        cv2.circle(
            out,
            (x, y),
            radius,
            color,
            -1,
            cv2.LINE_AA
        )

        # Small black centre marker.
        cv2.circle(
            out,
            (x, y),
            1,
            (0, 0, 0),
            -1,
            cv2.LINE_AA
        )

        (tw, th), _ = cv2.getTextSize(
            label,
            cv2.FONT_HERSHEY_SIMPLEX,
            scale,
            thickness
        )

        pos = (
            max(0, min(x + radius + 4, w - tw - 2)),
            max(th + 2, min(y - radius, h - 2))
        )

        # Label outline.
        cv2.putText(
            out,
            label,
            pos,
            cv2.FONT_HERSHEY_SIMPLEX,
            scale,
            (0, 0, 0),
            thickness + 3,
            cv2.LINE_AA
        )

        # Label.
        cv2.putText(
            out,
            label,
            pos,
            cv2.FONT_HERSHEY_SIMPLEX,
            scale,
            color,
            thickness,
            cv2.LINE_AA
        )

    print('-' * 60)
    print(f'Visible pegs: {visible_count}/{len(PEGS)}')

    # --------------------------------------------------------
    # Display calibration information on image
    # --------------------------------------------------------

    info = [
        'CALIBRATED PEG OVERLAY',
        f'Resolution: {w} x {h}',
        f'Visible pegs: {visible_count}/{len(PEGS)}'
    ]

    if calibration['rms'] is not None:

        info.append(
            f"Saved calibration RMS: "
            f"{calibration['rms']:.3f} px"
        )

    for i, line in enumerate(info):

        pos = (12, 25 + i * 24)

        cv2.putText(
            out,
            line,
            pos,
            cv2.FONT_HERSHEY_SIMPLEX,
            scale,
            (0, 0, 0),
            thickness + 3,
            cv2.LINE_AA
        )

        cv2.putText(
            out,
            line,
            pos,
            cv2.FONT_HERSHEY_SIMPLEX,
            scale,
            (255, 255, 255),
            thickness,
            cv2.LINE_AA
        )

    # --------------------------------------------------------
    # Save images
    # --------------------------------------------------------

    args.output.mkdir(
        parents=True,
        exist_ok=True
    )

    for name, img in [
        ('raw_photo.png', raw),
        ('peg_overlay.png', out)
    ]:

        path = args.output / name

        if not cv2.imwrite(str(path), img):
            raise RuntimeError(
                f'Failed to save {path}'
            )

        print('Saved:', path.resolve())

    # --------------------------------------------------------
    # Display result
    # --------------------------------------------------------

    if not args.no_display:

        window = 'Calibrated Peg Overlay Test'

        cv2.namedWindow(
            window,
            cv2.WINDOW_NORMAL
        )

        cv2.imshow(window, out)

        print('\nPress any key to close.')

        cv2.waitKey(0)
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
