#!/usr/bin/env python3
"""
Web server that lets a browser on another computer drive the robot.

- Serves the landing page (index.html) and the gamepad page (gamepad.html).
- POST /api/drive  {"m1": int, "m2": int}  -> sets motor values via motorAPI.Movement
- POST /api/stop                            -> sets both motors to 0

Safety: the Arduino keeps running the last command it received, so if the
browser stops sending (tab closed, Wi-Fi drop, laptop asleep) a watchdog
thread stops the motors after WATCHDOG_TIMEOUT seconds.

There is no login. Only run this on a network you trust.
"""
import json
import os
import sys
import threading
import time
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "monkey_bot"))
from motorAPI import Movement  # noqa: E402

PORT = int(os.environ.get("PORT", 8000))
WATCHDOG_TIMEOUT = 0.5   # seconds without a command before the motors stop
MAX_VALUE = 255          # same range as the Arduino sketch
ALLOWED_PAGES = {"/", "/index.html", "/gamepad.html"}

bot = Movement()
lock = threading.Lock()
state = {"m1": 0, "m2": 0, "last": 0.0}

# --- Camera -------------------------------------------------------------
# One shared capture thread feeds every viewer. It runs only while at least one
# browser is watching, and releases the camera when the last viewer leaves, so
# followThePath.py can use the camera otherwise.
CAMERA_INDEX = int(os.environ.get("CAMERA", 0))
CAMERA_FRAME_DELAY = 0.07   # about 12 frames per second
JPEG_QUALITY = 70
cam_cond = threading.Condition()
cam = {"viewers": 0, "frame": None, "error": None, "thread": None}


def camera_loop():
    try:
        import cv2  # from the project venv; imported here so the rest of the server runs without it
    except ImportError:
        with cam_cond:
            cam["error"] = "OpenCV is not installed in this Python (run from the project venv)"
        return
    cap = cv2.VideoCapture(CAMERA_INDEX)
    try:
        if not cap.isOpened():
            with cam_cond:
                cam["error"] = f"could not open camera {CAMERA_INDEX}"
            return
        while True:
            with cam_cond:
                if cam["viewers"] == 0:
                    break
            ok, frame = cap.read()
            if not ok:
                with cam_cond:
                    cam["error"] = "camera read failed"
                break
            ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
            if ok:
                with cam_cond:
                    cam["frame"] = buf.tobytes()
                    cam_cond.notify_all()
            time.sleep(CAMERA_FRAME_DELAY)
    finally:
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
    cam["thread"] = threading.Thread(target=camera_loop, daemon=True)
    cam["thread"].start()


def clamp(value):
    try:
        value = int(value)
    except (TypeError, ValueError):
        raise ValueError("motor values must be integers")
    return max(-MAX_VALUE, min(MAX_VALUE, value))


def set_motors(m1, m2):
    with lock:
        if (m1, m2) != (state["m1"], state["m2"]):
            bot.send_to_arduino(m1, m2, delay=False)
            state["m1"], state["m2"] = m1, m2
        state["last"] = time.monotonic()


def watchdog():
    while True:
        time.sleep(0.1)
        with lock:
            stale = time.monotonic() - state["last"] > WATCHDOG_TIMEOUT
            if stale and (state["m1"], state["m2"]) != (0, 0):
                bot.send_to_arduino(0, 0, delay=False)
                state["m1"], state["m2"] = 0, 0
                print("watchdog: no command received, motors stopped", flush=True)


class Handler(SimpleHTTPRequestHandler):
    def do_GET(self):
        path = self.path.split("?")[0]
        if path == "/camera.mjpg":
            return self.serve_camera()
        # Only the pages listed above are public; do not serve server.py or other files.
        if path not in ALLOWED_PAGES:
            return self.send_json(404, {"error": "not found"})
        super().do_GET()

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

    def do_POST(self):
        if self.path == "/api/drive":
            length = int(self.headers.get("Content-Length", 0))
            if length > 1024:
                return self.send_json(413, {"error": "request too large"})
            try:
                data = json.loads(self.rfile.read(length) or b"{}")
                m1, m2 = clamp(data.get("m1", 0)), clamp(data.get("m2", 0))
            except (ValueError, AttributeError) as err:
                return self.send_json(400, {"error": str(err)})
            set_motors(m1, m2)
            return self.send_json(200, {"m1": m1, "m2": m2})

        if self.path == "/api/stop":
            set_motors(0, 0)
            return self.send_json(200, {"m1": 0, "m2": 0})

        self.send_json(404, {"error": "not found"})

    def send_json(self, code, obj):
        body = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, fmt, *args):
        pass  # drive commands arrive about 20 times a second; keep the console quiet


def main():
    threading.Thread(target=watchdog, daemon=True).start()
    server = ThreadingHTTPServer(("0.0.0.0", PORT), partial(Handler, directory=HERE))
    print(f"Serving on http://0.0.0.0:{PORT}/  (gamepad page: /gamepad.html)", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down.", flush=True)
    finally:
        set_motors(0, 0)
        bot.close()


if __name__ == "__main__":
    main()
