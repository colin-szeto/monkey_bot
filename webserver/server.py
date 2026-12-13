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
       "mode": "none", "undistort": True, "aruco_mm": 365.0}
MODES = ("none", "checkerboard", "aruco")   # what the live view marks up; "none" shows the plain camera
ARUCO_MM_RANGE = (20.0, 5000.0)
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


def mark_aruco(cv2, frame, detector):
    """Outline every ArUco marker on the frame. Returns (ID 0 found, label, ID 0 corners or None)."""
    corners, ids, _ = detector.detectMarkers(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
    if ids is None:
        return False, f"aruco 7x7 ID {ARUCO_ID}: not found", None
    cv2.aruco.drawDetectedMarkers(frame, corners, ids)
    for marker_corners, marker_id in zip(corners, ids.ravel()):
        if marker_id == ARUCO_ID:
            return True, f"aruco 7x7 ID {ARUCO_ID}: FOUND", marker_corners
    return False, f"aruco 7x7 ID {ARUCO_ID}: not found (other IDs seen)", None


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
        aruco_detector = make_aruco_detector(cv2)
        undistort = fisheye_maps(cv2)
        K, D = load_calibration_matrices()
        reader_thread = threading.Thread(target=reader, daemon=True)
        reader_thread.start()
        last_seq = 0
        while not stop.is_set():
            with cam_cond:
                if cam["viewers"] == 0:
                    break
                mode = cam["mode"]
                use_undistort = cam["undistort"]
                aruco_mm = cam["aruco_mm"]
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
            if mode == "aruco":
                found, label, marker_corners = mark_aruco(cv2, frame, aruco_detector)
                if marker_corners is not None and K is not None:
                    pose = pose_from_corners(marker_corners, K, D, aruco_mm)
                    if pose is not None:
                        pos, drop = pose
                        cv2.putText(frame, f"camera x={pos[0]:.0f} y={pos[1]:.0f} height={drop:.0f} mm "
                                    f"({drop / 25.4:.1f} in), marker {aruco_mm:.0f} mm",
                                    (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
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
            if use_undistort and undistort is not None:
                frame = cv2.remap(frame, undistort[0], undistort[1], cv2.INTER_LINEAR)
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
                settings = {k: cam[k] for k in ("mode", "undistort", "aruco_mm")}
            return self.send_json(200, {**settings, "modes": list(MODES),
                                        "calibrated": os.path.exists(CALIBRATION)})
        # Only the pages listed above are public; do not serve server.py or other files.
        if path not in ALLOWED_PAGES:
            return self.send_json(404, {"error": "not found"})
        super().do_GET()

    def do_POST(self):
        if self.path.split("?")[0] != "/api/settings":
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
            settings = {k: cam[k] for k in ("mode", "undistort", "aruco_mm")}
        self.send_json(200, settings)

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
