import cv2
from pathlib import Path

CAMERA_INDEX = 0
WIDTH = 1280
HEIGHT = 720
FPS = 30

# Create output directory
folder = Path("checkerboard")
folder.mkdir(exist_ok=True)

# Open camera
cap = cv2.VideoCapture(CAMERA_INDEX)

if not cap.isOpened():
    raise RuntimeError("Could not open camera.")

cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
cap.set(cv2.CAP_PROP_FPS, FPS)

count = 0

print("Press C to capture an image.")
print("Press Q to quit.")

try:
    while True:
        ret, frame = cap.read()

        if not ret:
            print("Failed to read camera frame.")
            break

        h, w = frame.shape[:2]

        # Verify actual camera resolution
        if (w, h) != (WIDTH, HEIGHT):
            raise RuntimeError(
                f"Expected {WIDTH}x{HEIGHT}, received {w}x{h}"
            )

        cv2.imshow("Checkerboard Capture", frame)

        key = cv2.waitKey(1) & 0xFF

        if key in (ord("c"), ord("C")):

            # Prevent overwriting existing images
            while (folder / f"checkerboard_{count:03d}.png").exists():
                count += 1

            filename = folder / f"checkerboard_{count:03d}.png"

            if cv2.imwrite(str(filename), frame):
                print(f"Saved: {filename}")
                count += 1
            else:
                print("Failed to save image.")

        elif key in (ord("q"), ord("Q")):
            break

finally:
    cap.release()
    cv2.destroyAllWindows()