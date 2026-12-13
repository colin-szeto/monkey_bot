#!/usr/bin/env python3
"""
Fisheye camera calibration for the robot camera.

Step 1 - capture checkerboard photos:
    python3 camera_calibration.py capture
    Hold a printed checkerboard in front of the camera at different angles and
    distances, covering the whole image (especially the edges). Press Enter to
    grab a frame. Frames where the board is found are saved to calib_images/.
    Type q + Enter to stop. Aim for 20 or more good frames.

Step 2 - solve the calibration:
    python3 camera_calibration.py solve
    Writes camera_calibration.npz (camera matrix K and fisheye distortion D),
    used by ceilingPose.py and by the webserver to remove the fisheye effect.

Checkerboard: the default is 8 x 5 INNER corners (a 9 x 6 square board) with
25 mm squares. If you print a different board, change BOARD and SQUARE_MM below.
"""
import glob
import os
import sys
import time
import urllib.error
import urllib.request

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
IMAGE_DIR = os.path.join(HERE, "calib_images")
OUTPUT = os.path.join(HERE, "camera_calibration.npz")
CAMERA_INDEX = int(os.environ.get("CAMERA", 0))
# The webserver holds the camera while it is running, so frames come from its /camera.jpg first.
SNAPSHOT_URL = os.environ.get("CAMERA_SNAPSHOT", "http://127.0.0.1:8000/camera.jpg")

BOARD = (8, 5)        # inner corners (columns, rows); a 9 x 6 square board has 8 x 5 inner corners
SQUARE_MM = 25.0      # size of one square, in millimetres


def find_board(gray):
    """Find the checkerboard corners. Tries the more tolerant detector first, then the classic one."""
    found, corners = cv2.findChessboardCornersSB(gray, BOARD, None)
    if found:
        return True, corners.reshape(-1, 1, 2).astype(np.float32)
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
    return cv2.findChessboardCorners(gray, BOARD, flags)


class FrameSource:
    """Raw frames from the running webserver if it is up, otherwise straight from the camera."""

    def __init__(self):
        self.cap = None

    def read(self):
        frame = self._from_server()
        if frame is not None:
            return frame
        if self.cap is None:
            self.cap = cv2.VideoCapture(CAMERA_INDEX)
            if not self.cap.isOpened():
                self.cap.release()
                self.cap = None
                raise RuntimeError(f"no webserver at {SNAPSHOT_URL} and could not open camera {CAMERA_INDEX}")
        for _ in range(5):   # discard a few frames so the capture is not stale
            self.cap.read()
        ok, frame = self.cap.read()
        if not ok:
            raise RuntimeError("camera read failed")
        return frame

    def close(self):
        if self.cap is not None:
            self.cap.release()

    @staticmethod
    def _from_server():
        try:
            with urllib.request.urlopen(SNAPSHOT_URL, timeout=5) as resp:
                data = np.frombuffer(resp.read(), np.uint8)
        except (OSError, urllib.error.URLError):
            return None
        return cv2.imdecode(data, cv2.IMREAD_COLOR)


def capture():
    os.makedirs(IMAGE_DIR, exist_ok=True)
    source = FrameSource()
    saved = len(glob.glob(os.path.join(IMAGE_DIR, "*.jpg")))
    print("Press Enter to capture a frame, or type q then Enter to finish.")
    try:
        while True:
            answer = input("> ").strip().lower()
            if answer == "q":
                break
            # Countdown so you can move the board and hold still before the frame is grabbed.
            for remaining in range(5, 0, -1):
                print(f"  capturing in {remaining}...", flush=True)
                time.sleep(1)
            try:
                frame = source.read()
            except RuntimeError as err:
                print(f"  {err}")
                continue
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            found, _ = find_board(gray)
            if not found:
                print("  checkerboard not found in this frame, try again")
                continue
            saved += 1
            path = os.path.join(IMAGE_DIR, f"calib_{saved:03d}.jpg")
            cv2.imwrite(path, frame)
            print(f"  saved {path} ({saved} total)")
    finally:
        source.close()
    print(f"{saved} images in {IMAGE_DIR}")


def solve():
    paths = sorted(glob.glob(os.path.join(IMAGE_DIR, "*.jpg")))
    if len(paths) < 10:
        sys.exit(f"need at least 10 images in {IMAGE_DIR}, found {len(paths)}")

    # 3D corner positions of the board, in millimetres, on the board plane (z = 0).
    objp = np.zeros((1, BOARD[0] * BOARD[1], 3), np.float64)
    objp[0, :, :2] = np.mgrid[0:BOARD[0], 0:BOARD[1]].T.reshape(-1, 2) * SQUARE_MM

    objpoints, imgpoints = [], []
    size = None
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, 1e-6)
    for path in paths:
        img = cv2.imread(path)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        if size is None:
            size = gray.shape[::-1]
        if gray.shape[::-1] != size:
            print(f"skipping {path}: different image size")
            continue
        found, corners = find_board(gray)
        if not found:
            print(f"skipping {path}: no checkerboard")
            continue
        corners = cv2.cornerSubPix(gray, corners, (3, 3), (-1, -1), criteria)
        objpoints.append(objp)
        imgpoints.append(corners.reshape(1, -1, 2))

    if len(objpoints) < 10:
        sys.exit(f"only {len(objpoints)} usable images, need at least 10")

    K = np.zeros((3, 3))
    D = np.zeros((4, 1))
    flags = cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_FIX_SKEW
    rms, K, D, _, _ = cv2.fisheye.calibrate(
        objpoints, imgpoints, size, K, D, flags=flags, criteria=criteria
    )
    np.savez(OUTPUT, K=K, D=D, image_size=np.array(size))
    print(f"RMS reprojection error: {rms:.3f} px (good is below about 1.0)")
    print("K =\n", K)
    print("D =", D.ravel())
    print(f"saved {OUTPUT}")


if __name__ == "__main__":
    if len(sys.argv) != 2 or sys.argv[1] not in ("capture", "solve"):
        sys.exit(__doc__)
    capture() if sys.argv[1] == "capture" else solve()
