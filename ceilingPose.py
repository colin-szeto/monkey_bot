#!/usr/bin/env python3
"""
Find the robot's position from the ceiling ArUco marker.

- Uses the fisheye calibration in camera_calibration.npz (run camera_calibration.py first).
- Marker: DICT_7X7_50, ID 0, 365 mm square, mounted on the robot (set MARKER_MM to the printed size).
- The camera is on the ceiling looking down; the marker is on the robot.
- Prints where the robot is relative to the camera's centre, its distance,
  and its heading (the direction of the robot's front in the image).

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
    """Robot pose from the marker on the robot, seen by the ceiling camera.

    Returns (position_mm, distance_mm, heading_deg) or None:
    - position_mm: marker centre (robot) x, y, z in the camera frame; x and y are the offset
      from the camera's optical centre, z is the height below the camera.
    - distance_mm: straight-line distance from the camera to the marker.
    - heading_deg: direction of the robot's front (the marker's top edge) in the image.
      0 means the front points to the top of the image; positive turns clockwise.
    """
    # Remove the fisheye distortion from the corner positions only.
    pts = marker_corners.reshape(-1, 1, 2).astype(np.float64)
    undistorted = cv2.fisheye.undistortPoints(pts, K, D, P=K)

    half = marker_mm / 2.0
    # Marker corners in marker coordinates, in ArUco order: TL, TR, BR, BL. The top edge is +y.
    obj = np.array([[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]],
                   dtype=np.float64)
    ok, rvec, tvec = cv2.solvePnP(obj, undistorted, K, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None
    R, _ = cv2.Rodrigues(rvec)
    position = tvec.ravel()                          # marker centre in the camera frame
    distance = float(np.linalg.norm(position))
    front = R @ np.array([0.0, 1.0, 0.0])            # robot front direction, in the camera frame
    # Camera frame: x to the right, y down the image. Heading 0 is up the image (-y).
    heading = float(np.degrees(np.arctan2(front[0], -front[1])))
    return position, distance, heading


def marker_pose(frame, detector, K, D, marker_mm=MARKER_MM):
    """Return pose_from_corners() for the marker in the frame, or None."""
    corners = find_marker_corners(frame, detector)
    if corners is None:
        return None
    return pose_from_corners(corners, K, D, marker_mm)


def describe(result):
    if result is None:
        return "marker not found"
    pos, distance, heading = result
    x, y, z = pos
    return (f"robot offset from camera x={x:7.0f} mm y={y:7.0f} mm  "
            f"distance={distance:6.0f} mm ({distance / MM_PER_INCH:5.1f} in)  heading={heading:6.1f} deg")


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
