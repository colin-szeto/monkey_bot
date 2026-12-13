#!/usr/bin/env python3
"""
Web server that shows the robot's camera in a browser on another computer.

- Serves the landing page (index.html) and the camera page (camera.html).
- GET /camera.mjpg  -> live MJPEG stream from the webcam

This version does not control the motors and does not import motorAPI.

There is no login. Only run this on a network you trust.
"""
import os
import threading
import time
import json
import sys
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))

PORT = int(os.environ.get("PORT", 8000))
ALLOWED_PAGES = {"/", "/index.html", "/camera.html"}

# --- Camera -------------------------------------------------------------
# One shared capture thread feeds every viewer. It runs only while at least one
# browser is watching, and releases the camera when the last viewer leaves, so
# followThePath.py can use the camera otherwise.
CAMERA_INDEX = int(os.environ.get("CAMERA", 0))
JPEG_QUALITY = 70
cam_cond = threading.Condition()
cam = {"viewers": 0, "frame": None, "raw": None, "error": None, "thread": None,
       "mode": "none", "undistort": True, "aruco_mm": 365.0, "arrow_deg": 90.0,
       "waypoint": None,   # (x, y) in undistorted view pixels, set by clicking the video
       "pose": None,       # robot centre and front, with the time it was measured (monotonic seconds)
       "size": None}       # (width, height) of the undistorted view
MODES = ("none", "checkerboard", "aruco")   # what the live view marks up; "none" shows the plain camera
ARUCO_MM_RANGE = (20.0, 5000.0)
SETTING_KEYS = ("mode", "undistort", "aruco_mm", "arrow_deg")
ARUCO_ID = 0
ARUCO_DICT = "DICT_7X7_50"   # the 7x7 dictionary; ID 0 is the marker we look for


CALIBRATION = os.path.join(HERE, "..", "camera_calibration.npz")   # written by camera_calibration.py at the repo root

# camera_calibration.py is imported inside camera_loop (it needs OpenCV), so the server still starts without it.
sys.path.insert(0, os.path.join(HERE, ".."))


def fisheye_maps(cv2):
    """Maps that remove the fisheye distortion, or None if there is no calibration yet."""
    if not os.path.exists(CALIBRATION):
        return None
    data = np.load(CALIBRATION)
    K, D = data["K"], data["D"]
    width, height = (int(v) for v in data["image_size"])
    return cv2.fisheye.initUndistortRectifyMap(
        K, D, np.eye(3), K, (width, height), cv2.CV_16SC2
    )


def make_aruco_detector(cv2):
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, ARUCO_DICT))
    return cv2.aruco.ArucoDetector(dictionary, params)


# Which edge of the marker faces the robot's front, as corner indexes (ArUco order is TL, TR, BR, BL).
# The marker is mounted on the robot, so its top edge (TL to TR) is the front unless it was mounted differently.
FRONT_EDGE = (0, 1)


def draw_front_arrow(cv2, frame, marker_corners, arrow_deg):
    """Arrow on the marker showing the robot's front.

    Starts from the marker's front edge direction (FRONT_EDGE), then turns it by arrow_deg,
    clockwise on screen, to match how the marker is mounted on the robot.
    """
    pts = marker_corners.reshape(-1, 2).astype(np.float64)
    center = pts.mean(axis=0)
    front_mid = (pts[FRONT_EDGE[0]] + pts[FRONT_EDGE[1]]) / 2.0
    d = front_mid - center
    theta = np.radians(arrow_deg)
    # Image y points down, so this rotation is clockwise on screen for positive angles.
    rotated = np.array([d[0] * np.cos(theta) - d[1] * np.sin(theta),
                        d[0] * np.sin(theta) + d[1] * np.cos(theta)])
    tip = center + 0.9 * rotated
    side = float(np.linalg.norm(pts[0] - pts[1]))
    cv2.arrowedLine(frame, tuple(int(v) for v in center), tuple(int(v) for v in tip),
                    (0, 255, 255), max(2, int(side / 25)), tipLength=0.35)


def mark_aruco(cv2, frame, detector, arrow_deg=90.0):
    """Outline every ArUco marker on the frame. Returns (ID 0 found, label, ID 0 corners or None)."""
    corners, ids, _ = detector.detectMarkers(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
    if ids is None:
        return False, f"aruco 7x7 ID {ARUCO_ID}: not found", None
    cv2.aruco.drawDetectedMarkers(frame, corners, ids)
    for marker_corners, marker_id in zip(corners, ids.ravel()):
        if marker_id == ARUCO_ID:
            draw_front_arrow(cv2, frame, marker_corners, arrow_deg)
            return True, f"aruco 7x7 ID {ARUCO_ID}: FOUND", marker_corners
    return False, f"aruco 7x7 ID {ARUCO_ID}: not found (other IDs seen)", None


def find_marker_corners(cv2, frame, detector):
    """Corners of marker ID 0 on the frame, without drawing. None if not visible."""
    corners, ids, _ = detector.detectMarkers(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
    if ids is None:
        return None
    for marker_corners, marker_id in zip(corners, ids.ravel()):
        if marker_id == ARUCO_ID:
            return marker_corners
    return None


def ensure_camera_running():
    # Call with cam_cond held or not; takes the lock itself.
    with cam_cond:
        if cam["thread"] is None:
            start_camera_locked()


def calibrated_size():
    """(width, height) of the calibrated view, or None before calibration."""
    if not os.path.exists(CALIBRATION):
        return None
    width, height = (int(v) for v in np.load(CALIBRATION)["image_size"])
    return width, height


def load_calibration_matrices():
    """Camera matrix K and distortion D from camera_calibration.npz, or (None, None)."""
    if not os.path.exists(CALIBRATION):
        return None, None
    data = np.load(CALIBRATION)
    return data["K"], data["D"]


def camera_loop():
    try:
        import cv2  # from the project venv; imported here so the rest of the server runs without it
    except ImportError:
        with cam_cond:
            cam["error"] = "OpenCV is not installed in this Python (run from the project venv)"
        return
    cap = cv2.VideoCapture(CAMERA_INDEX)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)   # keep the driver from queuing old frames
    stop = threading.Event()
    reader_thread = None
    latest = {"frame": None, "seq": 0}
    latest_lock = threading.Lock()

    def reader():
        # Reads as fast as the camera delivers, so the newest frame is always ready.
        while not stop.is_set():
            ok, frame = cap.read()
            if not ok:
                with cam_cond:
                    cam["error"] = "camera read failed"
                    cam_cond.notify_all()
                stop.set()
                return
            with latest_lock:
                latest["frame"] = frame
                latest["seq"] += 1

    try:
        if not cap.isOpened():
            with cam_cond:
                cam["error"] = f"could not open camera {CAMERA_INDEX}"
            return
        from camera_calibration import BOARD, find_board  # same detector as the calibration script
        from ceilingPose import pose_from_corners         # marker distance from the ceiling marker
        from navigation import FRONT_EDGE, robot_pose_px
        aruco_detector = make_aruco_detector(cv2)
        undistort = fisheye_maps(cv2)
        K, D = load_calibration_matrices()
        reader_thread = threading.Thread(target=reader, daemon=True)
        reader_thread.start()
        last_seq = 0
        while not stop.is_set():
            with cam_cond:
                if cam["viewers"] == 0 and cam["waypoint"] is None:
                    break   # nobody is watching and no navigation is running
                mode = cam["mode"]
                use_undistort = cam["undistort"]
                aruco_mm = cam["aruco_mm"]
                arrow_deg = cam["arrow_deg"]
                waypoint = cam["waypoint"]
            with latest_lock:
                frame, seq = latest["frame"], latest["seq"]
            if frame is None or seq == last_seq:
                time.sleep(0.005)
                continue
            last_seq = seq
            frame = frame.copy()
            # Keep an untouched copy for /camera.jpg, which calibration and ceilingPose read.
            raw = frame.copy()
            # Mark up the raw frame first (the same view the calibration tools use), then remove the fisheye.
            nav_corners = None
            if mode == "aruco":
                found, label, marker_corners = mark_aruco(cv2, frame, aruco_detector, arrow_deg)
                nav_corners = marker_corners
                if marker_corners is not None and K is not None:
                    pose = pose_from_corners(marker_corners, K, D, aruco_mm)
                    if pose is not None:
                        pos, distance, heading = pose
                        heading = (heading + arrow_deg) % 360
                        cv2.putText(frame, f"robot x={pos[0]:.0f} y={pos[1]:.0f} mm  "
                                    f"dist={distance:.0f} mm ({distance / 25.4:.1f} in)  heading={heading:.0f} deg",
                                    (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
                        cv2.putText(frame, f"marker {aruco_mm:.0f} mm", (10, 90),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
                if found:
                    cv2.putText(frame, label, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 0), 2)
                else:
                    cv2.putText(frame, label, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 2)
            elif mode == "checkerboard":
                found, corners = find_board(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
                if found:
                    cv2.drawChessboardCorners(frame, BOARD, corners, found)
                label = "checkerboard: FOUND" if found else "checkerboard: not found"
                cv2.putText(frame, label, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.9,
                            (0, 255, 0) if found else (0, 0, 255), 2)

            # Navigation needs the marker in every mode, even when no marker overlay is shown.
            if nav_corners is None and waypoint is not None and K is not None:
                nav_corners = find_marker_corners(cv2, frame, aruco_detector)

            # Robot pose for navigation, in undistorted pixels (the same space as the clicks).
            pose_now = None
            if nav_corners is not None and K is not None:
                centre, front = robot_pose_px(nav_corners, K, D, arrow_deg, FRONT_EDGE)
                pose_now = {"centre": centre, "front": front, "t": time.monotonic()}
            with cam_cond:
                cam["pose"] = pose_now

            if use_undistort and undistort is not None:
                frame = cv2.remap(frame, undistort[0], undistort[1], cv2.INTER_LINEAR)
            if waypoint is not None:
                wp = (int(round(waypoint[0])), int(round(waypoint[1])))
                if pose_now is not None:
                    c = (int(round(pose_now["centre"][0])), int(round(pose_now["centre"][1])))
                    cv2.line(frame, c, wp, (255, 0, 255), 2)
                cv2.circle(frame, wp, 12, (255, 0, 255), 3)
                cv2.putText(frame, "waypoint", (wp[0] + 16, wp[1] + 5), cv2.FONT_HERSHEY_SIMPLEX,
                            0.6, (255, 0, 255), 2)
            ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
            if ok:
                with cam_cond:
                    cam["frame"] = buf.tobytes()
                    cam["raw"] = raw
                    cam_cond.notify_all()
    finally:
        stop.set()
        if reader_thread is not None:
            reader_thread.join(timeout=3)   # let the reader leave cap.read() before releasing the camera
        cap.release()
        with cam_cond:
            cam["thread"] = None
            # Another viewer may have arrived while this thread was shutting down.
            if cam["viewers"] > 0 and cam["error"] is None:
                start_camera_locked()
            cam_cond.notify_all()


def start_camera_locked():
    # Call with cam_cond held.
    cam["error"] = None
    cam["raw"] = None   # drop a frame left over from the last run, so snapshots wait for a fresh one
    cam["thread"] = threading.Thread(target=camera_loop, daemon=True)
    cam["thread"].start()


class Handler(SimpleHTTPRequestHandler):
    def do_GET(self):
        path = self.path.split("?")[0]
        if path == "/camera.mjpg":
            return self.serve_camera()
        if path == "/camera.jpg":
            return self.serve_snapshot()
        if path == "/api/settings":
            with cam_cond:
                settings = {k: cam[k] for k in SETTING_KEYS}
            return self.send_json(200, {**settings, "modes": list(MODES),
                                        "calibrated": os.path.exists(CALIBRATION),
                                        "image_size": calibrated_size()})
        if path == "/api/nav":
            return self.send_nav()
        # Only the pages listed above are public; do not serve server.py or other files.
        if path not in ALLOWED_PAGES:
            return self.send_json(404, {"error": "not found"})
        super().do_GET()

    def do_POST(self):
        path = self.path.split("?")[0]
        if path == "/api/waypoint":
            return self.set_waypoint()
        if path == "/api/nav/clear":
            with cam_cond:
                cam["waypoint"] = None
                cam["pose"] = None
                cam_cond.notify_all()
            return self.send_json(200, {"waypoint": None})
        if path != "/api/settings":
            return self.send_json(404, {"error": "not found"})
        length = int(self.headers.get("Content-Length", 0))
        if length > 1024:
            return self.send_json(413, {"error": "request too large"})
        try:
            body = json.loads(self.rfile.read(length) or b"{}")
            if not isinstance(body, dict):
                raise ValueError("expected a JSON object")
        except ValueError:
            return self.send_json(400, {"error": "send a JSON object such as {\"mode\": \"aruco\"}"})
        update = {}
        if "mode" in body:
            if body["mode"] not in MODES:
                return self.send_json(400, {"error": f"mode must be one of {list(MODES)}"})
            update["mode"] = body["mode"]
        if "undistort" in body:
            if not isinstance(body["undistort"], bool):
                return self.send_json(400, {"error": "undistort must be true or false"})
            update["undistort"] = body["undistort"]
        if "arrow_deg" in body:
            try:
                angle = float(body["arrow_deg"])
            except (TypeError, ValueError):
                angle = None
            if angle is None or not (-360.0 <= angle <= 360.0):
                return self.send_json(400, {"error": "arrow_deg must be a number from -360 to 360"})
            update["arrow_deg"] = angle % 360.0
        if "aruco_mm" in body:
            try:
                size = float(body["aruco_mm"])
            except (TypeError, ValueError):
                size = None
            if size is None or not (ARUCO_MM_RANGE[0] <= size <= ARUCO_MM_RANGE[1]):
                return self.send_json(400, {"error": f"aruco_mm must be a number from {ARUCO_MM_RANGE[0]:g} to {ARUCO_MM_RANGE[1]:g}"})
            update["aruco_mm"] = size
        with cam_cond:
            cam.update(update)
            settings = {k: cam[k] for k in SETTING_KEYS}
        self.send_json(200, settings)

    def read_json(self, limit=1024):
        length = int(self.headers.get("Content-Length", 0))
        if length > limit:
            raise ValueError("request too large")
        body = json.loads(self.rfile.read(length) or b"{}")
        if not isinstance(body, dict):
            raise ValueError("expected a JSON object")
        return body

    def set_waypoint(self):
        """Store a waypoint clicked on the video. Coordinates are undistorted view pixels."""
        if not os.path.exists(CALIBRATION):
            return self.send_json(409, {"error": "no calibration yet; waypoints need the undistorted view"})
        with cam_cond:
            undistort_on = cam["undistort"]
        if not undistort_on:
            return self.send_json(409, {"error": "turn distortion correction on before setting a waypoint"})
        try:
            body = self.read_json()
            x, y = float(body["x"]), float(body["y"])
        except (ValueError, KeyError, TypeError) as err:
            return self.send_json(400, {"error": f"send JSON like {{\"x\": 320, \"y\": 240}} ({err})"})
        width, height = calibrated_size()
        if not (0 <= x < width and 0 <= y < height):
            return self.send_json(400, {"error": f"waypoint must be inside the {width} x {height} view"})
        with cam_cond:
            cam["waypoint"] = (x, y)
            cam_cond.notify_all()
        ensure_camera_running()
        self.send_json(200, {"waypoint": [x, y]})

    def send_nav(self):
        """Robot pose and error to the waypoint, for the robot Pi to drive from."""
        from navigation import error_to
        with cam_cond:
            waypoint, pose = cam["waypoint"], cam["pose"]
        if waypoint is not None:
            ensure_camera_running()
        now = time.monotonic()
        body = {"waypoint": list(waypoint) if waypoint is not None else None,
                "pose": None, "error": None}
        if pose is not None:
            body["pose"] = {"centre": [float(v) for v in pose["centre"]],
                            "front": [float(v) for v in pose["front"]],
                            "age_ms": round((now - pose["t"]) * 1000)}
            if waypoint is not None:
                distance, heading = error_to(pose["centre"], pose["front"], waypoint)
                body["error"] = {"distance_px": round(distance, 1), "heading_deg": round(heading, 1)}
        self.send_json(200, body)

    def serve_snapshot(self):
        """One untouched (raw, not undistorted, not marked up) full-quality frame, for calibration."""
        import cv2
        with cam_cond:
            cam["viewers"] += 1
            if cam["thread"] is None:
                start_camera_locked()
        try:
            with cam_cond:
                cam_cond.wait_for(lambda: cam["raw"] is not None or cam["error"], timeout=5)
                raw, error = cam["raw"], cam["error"]
            if raw is None:
                return self.send_json(503, {"error": error or "camera did not start"})
            ok, buf = cv2.imencode(".jpg", raw, [cv2.IMWRITE_JPEG_QUALITY, 95])
            if not ok:
                return self.send_json(500, {"error": "could not encode frame"})
            body = buf.tobytes()
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            self.wfile.write(body)
        finally:
            with cam_cond:
                cam["viewers"] -= 1
                cam_cond.notify_all()

    def serve_camera(self):
        with cam_cond:
            cam["viewers"] += 1
            if cam["thread"] is None:
                start_camera_locked()
        try:
            with cam_cond:
                cam_cond.wait_for(lambda: cam["frame"] is not None or cam["error"], timeout=5)
                first, error = cam["frame"], cam["error"]
            if first is None:
                return self.send_json(503, {"error": error or "camera did not start"})

            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()

            last = None
            while True:
                with cam_cond:
                    cam_cond.wait_for(lambda: cam["frame"] is not last or cam["error"], timeout=2)
                    frame, error = cam["frame"], cam["error"]
                if error:
                    break
                if frame is None or frame is last:
                    continue
                self.wfile.write(
                    b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                    + str(len(frame)).encode() + b"\r\n\r\n" + frame + b"\r\n"
                )
                last = frame
        except (BrokenPipeError, ConnectionResetError):
            pass  # the viewer closed the page
        finally:
            with cam_cond:
                cam["viewers"] -= 1
                cam_cond.notify_all()

    def send_json(self, code, obj):
        body = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def end_headers(self):
        # Pages change while the server runs; stop browsers from reusing an old camera.html.
        if self.path.split("?")[0] in ALLOWED_PAGES:
            self.send_header("Cache-Control", "no-cache")
        super().end_headers()

    def log_message(self, fmt, *args):
        pass  # keep the console quiet


def main():
    server = ThreadingHTTPServer(("0.0.0.0", PORT), partial(Handler, directory=HERE))
    print(f"Serving on http://0.0.0.0:{PORT}/  (camera page: /camera.html)", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down.", flush=True)


if __name__ == "__main__":
    main()
