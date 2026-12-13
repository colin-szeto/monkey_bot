#!/usr/bin/env python3
"""
Robot navigation geometry, in pixels of the undistorted ceiling view.

The ceiling camera sees the robot's ArUco marker. From the marker's corners we get the robot's
centre and its front direction on screen. From those and a clicked waypoint we get how far the
robot is from the waypoint and how far it must turn (clockwise positive).

Used by the ceiling Pi's webserver. The robot Pi only reads the results over HTTP.
"""
import numpy as np

# Which marker edge faces the robot's front, as corner indexes (ArUco order is TL, TR, BR, BL).
FRONT_EDGE = (0, 1)


def rotate(vec, degrees):
    """Rotate a 2D image vector clockwise on screen (image y points down) by degrees."""
    theta = np.radians(degrees)
    x, y = vec
    return np.array([x * np.cos(theta) - y * np.sin(theta),
                     x * np.sin(theta) + y * np.cos(theta)])


def robot_pose_px(marker_corners, K, D, arrow_deg, front_edge=FRONT_EDGE):
    """Robot centre and front direction in undistorted pixels.

    marker_corners: 4 x 1 x 2 corners as found on the raw (fisheye) image.
    Returns (centre, front), both 2-element arrays. front is a direction, not a point.
    """
    import cv2
    raw = marker_corners.reshape(-1, 1, 2).astype(np.float64)
    pts = cv2.fisheye.undistortPoints(raw, K, D, P=K).reshape(-1, 2)   # same pixels as the undistorted view
    centre = pts.mean(axis=0)
    edge_mid = (pts[front_edge[0]] + pts[front_edge[1]]) / 2.0
    front = rotate(edge_mid - centre, arrow_deg)
    return centre, front


def error_to(centre, front, target):
    """Distance (pixels) from the robot centre to target, and the heading error in degrees.

    heading_deg is how far the robot must turn to face the target: positive is clockwise on screen,
    negative is anticlockwise, and 0 means it already faces the target.
    """
    to_target = np.asarray(target, dtype=np.float64) - np.asarray(centre, dtype=np.float64)
    distance = float(np.linalg.norm(to_target))
    if distance == 0.0:
        return 0.0, 0.0
    fx, fy = front
    tx, ty = to_target
    cross = fx * ty - fy * tx        # sign of the turn from front to target
    dot = fx * tx + fy * ty
    heading = float(np.degrees(np.arctan2(cross, dot)))
    return distance, heading
