#!/usr/bin/env python3
"""
Drive the robot to the waypoint clicked on the ceiling camera's video.

Runs on the robot Pi. The ceiling Pi (webserver) measures the robot's marker and reports
GET /api/nav: the waypoint, the robot's pose age, and the distance (pixels) and heading error
(degrees, clockwise positive) to the waypoint.

Usage:
    python3 navigator.py                  # DRY RUN: prints the motor commands, sends nothing
    python3 navigator.py --live           # sends the commands to the Arduino via motorAPI

Safety:
- Stops (0, 0) when the data is stale, missing, or the server can't be reached.
- Stops when the robot is within ARRIVE_PX of the waypoint.
- Sends 0, 0 on exit (Ctrl+C or an error). The Arduino keeps the last command it receives, so
  a crash with the motors running is not stopped by this script alone: keep the robot where you
  can reach it and use the Ctrl+C stop.
- Speeds are capped at MAX_SPEED. Start low.

Motor convention (from motorAPI.yaw): a positive turn is clockwise, sent as m1 negative and
m2 positive, so m1 drives the right wheel and m2 the left. Confirm this with the motor test before
going live.
"""
import argparse
import json
import os
import sys
import time
import urllib.error
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))

# --- Settings -------------------------------------------------------------
CAMERA_URL = os.environ.get("CAMERA_URL", "http://192.168.0.127:8000")
POLL_S = 0.05            # seconds between polls of the ceiling Pi (20 per second; motor commands are still rate-limited)
RESEND_S = 0.5           # resend the same motor command this often, to keep it fresh
REQUEST_TIMEOUT_S = 1.0  # a slow or missing server counts as no data (Wi-Fi can pause briefly)
MAX_AGE_MS = 400         # older pose than this means the robot can't see its own position
ARRIVE_PX = 30           # stop when within this many pixels of the waypoint
HEADING_TOL_DEG = 12     # turn in place until within this heading error
TURN_SPEED = 90          # speed used when turning in place (0-255)
MIN_DRIVE = 70           # least power used when driving, so the robot moves at all (0-255)
MAX_SPEED = 160          # cap on driving speed (0-255)
REVERSE_MAX_SPEED = 120  # cap when backing up, a little slower for safety
REVERSE_ENTER_DEG = 110  # start backing up when the waypoint is more than this far behind
REVERSE_STAY_DEG = 70    # go back to driving forward only when it is closer than this
DRIVE_GAIN = 0.5         # drive speed per pixel of distance
STEER_GAIN = 0.8         # wheel difference per degree of heading error


def fetch_nav():
    """Return (nav JSON, None), or (None, problem) if the ceiling Pi can't be read."""
    try:
        with urllib.request.urlopen(CAMERA_URL + "/api/nav", timeout=REQUEST_TIMEOUT_S) as resp:
            return json.loads(resp.read()), None
    except urllib.error.HTTPError as err:
        return None, f"HTTP {err.code} from {CAMERA_URL}"
    except (OSError, ValueError) as err:
        return None, f"{type(err).__name__}: {err}"


def decide(nav, reversing=False):
    """Turn the ceiling Pi's answer into (m1, m2, reason, reversing).

    m1 is the right wheel, m2 the left. reversing says whether the robot is backing up toward a
    waypoint that is behind it; it switches with a margin so it doesn't flip back and forth.
    """
    if nav is None:
        return 0, 0, "no data from the ceiling Pi", False
    if nav.get("waypoint") is None:
        return 0, 0, "no waypoint", False
    pose = nav.get("pose")
    error = nav.get("error")
    if pose is None or error is None:
        return 0, 0, "robot marker not seen", False
    if pose["age_ms"] > MAX_AGE_MS:
        return 0, 0, f"pose is {pose['age_ms']} ms old", False

    distance = error["distance_px"]
    heading = error["heading_deg"]
    if distance <= ARRIVE_PX:
        return 0, 0, f"arrived ({distance:.0f} px)", False

    # Decide whether to drive forward or back up. The waypoint is "behind" when it is more than
    # about 90 degrees from the front. The margins stop it switching when the waypoint sits near 90.
    magnitude = abs(heading)
    if reversing:
        reversing = magnitude > REVERSE_STAY_DEG
    else:
        reversing = magnitude > REVERSE_ENTER_DEG

    if reversing:
        # Backing up: the rear must face the waypoint, so the error is measured from the rear.
        err = heading - 180 if heading > 0 else heading + 180
        direction = "reverse"
    else:
        err = heading
        direction = "drive"

    if abs(err) > HEADING_TOL_DEG:
        # Turn in place. Positive means clockwise: right wheel back, left wheel forward.
        sign = 1 if err > 0 else -1
        return -sign * TURN_SPEED, sign * TURN_SPEED, f"turn {err:+.0f} deg", reversing

    # Move toward the waypoint, steering to reduce the error. Reverse flips the drive direction only;
    # the steering sign is the same, because it turns the whole robot.
    cap = REVERSE_MAX_SPEED if reversing else MAX_SPEED
    speed = min(cap, max(MIN_DRIVE, DRIVE_GAIN * distance))
    if reversing:
        speed = -speed
    steer = STEER_GAIN * err
    m1 = int(round(speed - steer))
    m2 = int(round(speed + steer))
    return clamp(m1), clamp(m2), f"{direction} {distance:.0f} px, error {err:+.0f} deg", reversing


def clamp(value):
    return max(-255, min(255, int(value)))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--live", action="store_true", help="send commands to the motors (default: dry run)")
    parser.add_argument("--url", default=None, help=f"ceiling Pi address (default {CAMERA_URL})")
    args = parser.parse_args()
    if args.url:
        globals()["CAMERA_URL"] = args.url

    movement = None
    if args.live:
        sys.path.insert(0, HERE)
        from motorAPI import Movement   # the only process that opens the serial port
        movement = Movement()
        print("LIVE: commands are sent to the motors. Ctrl+C stops.", flush=True)
    else:
        print("DRY RUN: commands are printed, nothing is sent. Use --live to drive.", flush=True)

    def send(m1, m2):
        if movement is not None:
            movement.send_to_arduino(m1, m2, delay=False)

    print(f"Reading the ceiling Pi at {CAMERA_URL}", flush=True)
    last = None
    reversing = False
    sent = (0, 0)        # the last motor command actually sent
    sent_at = time.monotonic()
    try:
        send(0, 0)
        while True:
            nav, problem = fetch_nav()
            m1, m2, reason, reversing = decide(nav, reversing)
            if problem:
                reason = f"no data from the ceiling Pi ({problem})"
                m1, m2 = 0, 0
            if (m1, m2, reason) != last:
                print(f"{m1:5d} {m2:5d}  {reason}", flush=True)
                last = (m1, m2, reason)
            # Only send when the command changes, or resend it every RESEND_S seconds.
            # The Arduino keeps running the last command, so this avoids flooding its serial input.
            now = time.monotonic()
            if (m1, m2) != sent or now - sent_at >= RESEND_S:
                send(m1, m2)
                sent, sent_at = (m1, m2), now
            time.sleep(POLL_S)
    except KeyboardInterrupt:
        print("\nStopping.", flush=True)
    finally:
        try:
            send(0, 0)
        finally:
            if movement is not None:
                movement.close()


if __name__ == "__main__":
    main()
