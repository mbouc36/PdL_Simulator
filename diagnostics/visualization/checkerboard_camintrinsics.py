import argparse
import json
from pathlib import Path
import cv2 as cv
import numpy as np


# ============================================================
# CONFIGURATION
# ============================================================

SIZE = (1280, 720)
PATTERN = (7, 7)
SQUARE_SIZE_MM = 9.525

CAMERA_INDEX = 0
FPS = 30

INPUT_FOLDER = Path("checkerboard")
OUTPUT_FOLDER = Path("intrinsics")

MIN_IMAGES = 20


# ============================================================
# CHECKERBOARD CORNER DETECTION
# ============================================================

def corners(im):
    gray = cv.cvtColor(im, cv.COLOR_BGR2GRAY)

    return cv.findChessboardCornersSB(
        gray,
        PATTERN,
        flags=cv.CALIB_CB_NORMALIZE_IMAGE
    )


# ============================================================
# IMAGE CAPTURE
# ============================================================

def capture(folder, index):
    folder.mkdir(parents=True, exist_ok=True)

    cap = cv.VideoCapture(index)

    try:
        if not cap.isOpened():
            raise RuntimeError("Camera unavailable")

        cap.set(
            cv.CAP_PROP_FOURCC,
            cv.VideoWriter_fourcc(*"MJPG")
        )
        cap.set(cv.CAP_PROP_FRAME_WIDTH, SIZE[0])
        cap.set(cv.CAP_PROP_FRAME_HEIGHT, SIZE[1])
        cap.set(cv.CAP_PROP_FPS, FPS)

        n = 0

        while True:
            ok, im = cap.read()

            if not ok:
                raise RuntimeError("Frame unavailable")

            if im.shape[1::-1] != SIZE:
                raise RuntimeError("Wrong resolution")

            found, c = corners(im)
            view = im.copy()

            if found:
                cv.drawChessboardCorners(
                    view, PATTERN, c, found
                )

            cv.putText(
                view,
                f"C: save | Q: quit | saved {n}",
                (15, 30),
                cv.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 255, 0),
                2
            )

            cv.imshow("Calibration capture", view)

            key = cv.waitKey(1) & 255

            if key in (ord("q"), ord("Q")):
                break

            if key in (ord("c"), ord("C")):
                i = 0

                while (
                    folder / f"checkerboard_{i:03d}.png"
                ).exists():
                    i += 1

                filename = (
                    folder / f"checkerboard_{i:03d}.png"
                )

                if not cv.imwrite(str(filename), im):
                    raise RuntimeError("Save failed")

                n += 1
                print(f"Saved: {filename}")

    finally:
        cap.release()
        cv.destroyAllWindows()


# ============================================================
# CAMERA MODEL FITTING
# ============================================================

def fit(model, O, I):

    # Fisheye distortion model
    if model == "fisheye":

        object_points = [
            o.reshape(1, -1, 3).astype(np.float64)
            for o in O
        ]

        image_points = [
            i.reshape(1, -1, 2).astype(np.float64)
            for i in I
        ]

        K = np.eye(3, dtype=np.float64)
        D = np.zeros((4, 1), dtype=np.float64)

        flags = (
            cv.fisheye.CALIB_RECOMPUTE_EXTRINSICS
            | cv.fisheye.CALIB_CHECK_COND
            | cv.fisheye.CALIB_FIX_SKEW
        )

        return cv.fisheye.calibrate(
            object_points,
            image_points,
            SIZE,
            K,
            D,
            flags=flags
        )

    # Rational or standard Brown-Conrady model
    flags = (
        cv.CALIB_RATIONAL_MODEL
        if model == "rational"
        else 0
    )

    return cv.calibrateCamera(
        O,
        I,
        SIZE,
        None,
        None,
        flags=flags
    )


# ============================================================
# POINT PROJECTION
# ============================================================

def project(model, o, r, t, K, D):

    if model == "fisheye":

        return cv.fisheye.projectPoints(
            o.reshape(1, -1, 3).astype(np.float64),
            r,
            t,
            K,
            D
        )[0].reshape(-1, 2)

    return cv.projectPoints(
        o,
        r,
        t,
        K,
        D
    )[0].reshape(-1, 2)


# ============================================================
# VALIDATION
# ============================================================

def validate(model, O, I, K, D):

    errors = []

    for o, i in zip(O, I):

        if model == "fisheye":

            # Convert distorted image points into
            # undistorted normalized camera coordinates
            pts = cv.fisheye.undistortPoints(
                i.astype(np.float64),
                K,
                D
            )

            k = np.eye(3, dtype=np.float64)
            d = None

        else:
            pts = i
            k = K
            d = D

        # Estimate checkerboard pose
        ok, r, t = cv.solvePnP(
            o,
            pts,
            k,
            d
        )

        if not ok:
            raise RuntimeError("Validation pose failed")

        # Project physical checkerboard corners
        # back into the original distorted image
        projected = project(
            model,
            o,
            r,
            t,
            K,
            D
        )

        # Calculate squared pixel errors
        e = projected - i.reshape(-1, 2)

        errors.extend(
            np.sum(e * e, axis=1)
        )

    return float(
        np.sqrt(np.mean(errors))
    )


# ============================================================
# INTRINSIC CALIBRATION
# ============================================================

def calibrate(folder, square, out):

    if square <= 0:
        raise ValueError("Square size must be positive")

    if not folder.is_dir():
        raise RuntimeError(
            f"Input folder not found: {folder.resolve()}"
        )

    print("\nCAMERA CALIBRATION")
    print("=" * 60)

    print(f"OpenCV version: {cv.__version__}")
    print(f"Resolution: {SIZE[0]} x {SIZE[1]}")
    print(f"Checkerboard pattern: {PATTERN}")
    print(f"Square size: {square} mm")
    print(f"Input folder: {folder.resolve()}")
    print(f"Output folder: {out.resolve()}")

    print("=" * 60)

    # --------------------------------------------------------
    # Generate physical 3D checkerboard corner coordinates
    # --------------------------------------------------------

    cols, rows = PATTERN

    obj = np.zeros(
        (cols * rows, 3),
        dtype=np.float32
    )

    obj[:, :2] = (
        np.mgrid[0:cols, 0:rows]
        .T.reshape(-1, 2) * square
    )

    # All checkerboard corners lie on Z = 0

    O = []
    I = []

    images = sorted(folder.glob("*.png"))

    print(f"\nFound {len(images)} images.\n")

    # --------------------------------------------------------
    # Detect checkerboard corners
    # --------------------------------------------------------

    for p in images:

        im = cv.imread(str(p))

        if im is None:
            print(f"SKIPPED: {p.name} - unreadable image")
            continue

        if im.shape[1::-1] != SIZE:
            print(f"SKIPPED: {p.name} - incorrect resolution")
            continue

        found, c = corners(im)

        if found:

            O.append(obj.copy())
            I.append(c)

            print(f"ACCEPTED: {p.name}")

        else:

            print(
                f"REJECTED: {p.name} - corners not detected"
            )

    print(f"\nValid images: {len(O)} / {len(images)}")

    if len(O) < MIN_IMAGES:

        raise RuntimeError(
            f"Need at least {MIN_IMAGES} valid images. "
            "30-40 recommended."
        )

    # --------------------------------------------------------
    # Split training and validation datasets
    # --------------------------------------------------------

    idx = np.random.default_rng(42).permutation(len(O))

    n = max(4, len(O) // 5)

    test = idx[:n]
    train = idx[n:]

    print(f"Training images: {len(train)}")
    print(f"Validation images: {len(test)}")

    out.mkdir(parents=True, exist_ok=True)

    results = []

    # --------------------------------------------------------
    # Evaluate all three distortion models
    # --------------------------------------------------------

    for model in ("brown", "rational", "fisheye"):

        print(f"\nCalibrating {model} model...")

        try:

            # Training calibration
            rms, K, D, _, _ = fit(
                model,
                [O[j] for j in train],
                [I[j] for j in train]
            )

            # Validation using unseen checkerboard images
            val = validate(
                model,
                [O[j] for j in test],
                [I[j] for j in test],
                K,
                D
            )

            # Final calibration using all valid images
            rms_all, K, D, _, _ = fit(
                model,
                O,
                I
            )

            # Verify numerical validity
            if (
                not np.isfinite(K).all()
                or not np.isfinite(D).all()
                or not np.isfinite(val)
                or not np.isfinite(rms)
                or not np.isfinite(rms_all)
            ):
                raise RuntimeError(
                    "Nonfinite calibration result"
                )

            if K[0, 0] <= 0 or K[1, 1] <= 0:
                raise RuntimeError(
                    "Invalid estimated focal length"
                )

            # ------------------------------------------------
            # Save calibration parameters
            # ------------------------------------------------

            data = {
                "camera_model": (
                    "opencv_fisheye"
                    if model == "fisheye"
                    else "opencv_pinhole"
                ),

                "distortion_model": model,

                "image_width": SIZE[0],
                "image_height": SIZE[1],

                "camera_matrix": K.tolist(),
                "dist_coeffs": D.ravel().tolist(),

                "training_rms_px": float(rms),
                "validation_rms_px": float(val),
                "rms_reprojection_error_px": float(rms_all),

                "square_size_mm": square,
                "checkerboard_pattern": list(PATTERN),

                "number_of_images": len(O),
                "number_of_training_images": len(train),
                "number_of_validation_images": len(test)
            }

            filename = out / f"intrinsics_{model}.json"

            filename.write_text(
                json.dumps(data, indent=2)
            )

            results.append(
                (model, rms, val, rms_all)
            )

            # ------------------------------------------------
            # Display calibration results
            # ------------------------------------------------

            print("\n" + "=" * 60)
            print(f"MODEL: {model.upper()}")
            print("=" * 60)

            print(f"Training RMS:   {rms:.4f} px")
            print(f"Validation RMS: {val:.4f} px")
            print(f"Final RMS:      {rms_all:.4f} px")

            print("\nCamera intrinsic matrix K:")
            print(K)

            print("\nIntrinsic parameters:")

            print(f"fx = {K[0, 0]:.4f} px")
            print(f"fy = {K[1, 1]:.4f} px")
            print(f"cx = {K[0, 2]:.4f} px")
            print(f"cy = {K[1, 2]:.4f} px")

            print("\nDistortion coefficients:")

            if model == "fisheye":

                names = [
                    "k1", "k2", "k3", "k4"
                ]

            else:

                names = [
                    "k1", "k2", "p1", "p2",
                    "k3", "k4", "k5", "k6",
                    "s1", "s2", "s3", "s4",
                    "tau_x", "tau_y"
                ]

            for name, value in zip(names, D.ravel()):
                print(f"{name:6s} = {value:.10f}")

            print(f"\nSaved: {filename}")

        except (cv.error, RuntimeError, AttributeError) as e:

            print(f"\n{model} calibration failed:")
            print(e)

    # --------------------------------------------------------
    # Final model comparison
    # --------------------------------------------------------

    print("\n" + "=" * 70)
    print("CALIBRATION SUMMARY")
    print("=" * 70)

    print(
        f"{'Model':<12}"
        f"{'Training RMS':>16}"
        f"{'Validation RMS':>18}"
        f"{'Final RMS':>14}"
    )

    for model, rms, val, rms_all in results:

        print(
            f"{model:<12}"
            f"{rms:>16.4f}"
            f"{val:>18.4f}"
            f"{rms_all:>14.4f}"
        )

    if results:

        best = min(
            results,
            key=lambda x: x[2]
        )

        print(f"\nLowest validation RMS: {best[0]}")
        print(f"Validation error: {best[2]:.4f} px")

        print(
            "\nCheck the physical plausibility of the "
            "distortion model before selecting it."
        )

    else:

        print("\nNo camera models calibrated successfully.")


# ============================================================
# MAIN
# ============================================================

if __name__ == "__main__":

    p = argparse.ArgumentParser()

    p.add_argument(
        "mode",
        nargs="?",
        default="calibrate",
        choices=["capture", "calibrate"]
    )

    p.add_argument(
        "--folder",
        type=Path,
        default=INPUT_FOLDER
    )

    p.add_argument(
        "--camera",
        type=int,
        default=CAMERA_INDEX
    )

    p.add_argument(
        "--square-mm",
        type=float,
        default=SQUARE_SIZE_MM
    )

    p.add_argument(
        "--output",
        type=Path,
        default=OUTPUT_FOLDER
    )

    a = p.parse_args()

    if a.mode == "capture":

        capture(
            a.folder,
            a.camera
        )

    else:

        calibrate(
            a.folder,
            a.square_mm,
            a.output
        )