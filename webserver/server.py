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
        # Only the two pages are public; do not serve server.py or other files.
        if self.path.split("?")[0] not in ALLOWED_PAGES:
            return self.send_json(404, {"error": "not found"})
        super().do_GET()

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
