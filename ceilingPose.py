#!/usr/bin/env python3
"""
Find the robot's position from the ceiling ArUco marker.

- Uses the fisheye calibration in camera_calibration.npz (run camera_calibration.py first).
- Marker: DICT_7X7_50, ID 0, 365 mm square, mounted on the ceiling (set MARKER_MM to the printed size).
- Prints where the camera is relative to the marker centre, and the distance
  from the camera down to the marker plane.

Usage:
    python3 ceilingPose.py              # live from the camera, prints about 2 times a second
    python3 ceilingPose.py photo.jpg    # one image file
"""
import os
import sys
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
CALIBRATION = os.path.join(HERE, "camera_calibration.npz")
CAMERA_INDEX = int(os.environ.get("CAMERA", 0))

DICTIONARY = cv2.aruco.DICT_7X7_50
MARKER_ID = 0
MARKER_MM = 365.0   # printed side length of the ceiling marker, in mm
MM_PER_INCH = 25.4


def load_calibration():
    if not os.path.exists(CALIBRATION):
        sys.exit(f"{CALIBRATION} not found. Run camera_calibration.py capture, then solve.")
    data = np.load(CALIBRATION)
    return data["K"], data["D"]


def make_detector():
    params = cv2.aruco.DetectorParameters()
    # Sub-pixel corners: the marker is small at ceiling distance, and position error grows with corner error.
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(DICTIONARY), params)


def find_marker_corners(frame, detector):
    """Corners (4 x 1 x 2) of marker MARKER_ID in the frame, or None."""
    corners, ids, _ = detector.detectMarkers(frame)
    if ids is None:
        return None
    for marker_corners, marker_id in zip(corners, ids.ravel()):
        if marker_id == MARKER_ID:
            return marker_corners
    return None


def pose_from_corners(marker_corners, K, D, marker_mm=MARKER_MM):
    """Return (camera_position_mm_in_marker_frame, drop_distance_mm) or None."""
    # Remove the fisheye distortion from the corner positions only.
    pts = marker_corners.reshape(-1, 1, 2).astype(np.float64)
    undistorted = cv2.fisheye.undistortPoints(pts, K, D, P=K)

    half = marker_mm / 2.0
    # Marker corners in marker coordinates (z = 0), in ArUco order: TL, TR, BR, BL.
    obj = np.array([[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]],
                   dtype=np.float64)
    ok, rvec, tvec = cv2.solvePnP(obj, undistorted, K, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None
    R, _ = cv2.Rodrigues(rvec)
    cam_pos = (-R.T @ tvec).ravel()          # camera position in the marker frame
    drop = abs(float(cam_pos[2]))            # distance from camera to the marker plane
    return cam_pos, drop


def marker_pose(frame, detector, K, D, marker_mm=MARKER_MM):
    """Return (camera_position_mm_in_marker_frame, drop_distance_mm) or None."""
    corners = find_marker_corners(frame, detector)
    if corners is None:
        return None
    return pose_from_corners(corners, K, D, marker_mm)


def describe(result):
    if result is None:
        return "marker not found"
    pos, drop = result
    x, y, _ = pos
    return (f"camera offset from marker centre x={x:7.0f} mm y={y:7.0f} mm  "
            f"drop to ceiling={drop:6.0f} mm ({drop / MM_PER_INCH:5.1f} in)")


def main():
    K, D = load_calibration()
    detector = make_detector()

    if len(sys.argv) > 1:
        frame = cv2.imread(sys.argv[1])
        if frame is None:
            sys.exit(f"could not read {sys.argv[1]}")
        print(describe(marker_pose(frame, detector, K, D)))
        return

    from camera_calibration import FrameSource   # frames from the running webserver, or the camera
    source = FrameSource()
    try:
        while True:
            try:
                frame = source.read()
            except RuntimeError as err:
                sys.exit(str(err))
            print(describe(marker_pose(frame, detector, K, D)), flush=True)
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        source.close()


if __name__ == "__main__":
    main()
