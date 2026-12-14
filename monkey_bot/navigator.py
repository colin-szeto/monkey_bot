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
ARDUINO_TIMEOUT_S = 1.0  # the Arduino stops the motors if no command arrives in this time
RESEND_S = 0.3           # resend the same motor command this often, to keep it fresh
SLOW_MS = 200            # report a ceiling Pi reply slower than this
REQUEST_TIMEOUT_S = 0.4  # a slow or missing server counts as no data (Wi-Fi can pause briefly)
# Worst gap between two sends: one resend interval, one slow request, one poll pause.
assert RESEND_S + REQUEST_TIMEOUT_S + POLL_S < ARDUINO_TIMEOUT_S, "navigator could be silent longer than the Arduino timeout"
MAX_AGE_MS = 400         # older pose than this means the robot can't see its own position
ARRIVE_PX = 30           # stop when within this many pixels of the waypoint
HEADING_TOL_DEG = 12     # turn in place until within this heading error
TURN_SPEED = 90          # speed used when turning in place (0-255)
MIN_DRIVE = 70           # least power used when driving, so the robot moves at all (0-255)
MAX_SPEED = 160          # cap on driving speed (0-255)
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


def decide(nav):
    """Turn the ceiling Pi's answer into (m1, m2, reason).

    m1 is the right wheel, m2 the left. The robot only ever drives forward: it turns in place
    to face the waypoint, then drives.
    """
    if nav is None:
        return 0, 0, "no data from the ceiling Pi"
    if nav.get("waypoint") is None:
        return 0, 0, "no waypoint"
    pose = nav.get("pose")
    error = nav.get("error")
    if pose is None or error is None:
        return 0, 0, "robot marker not seen"
    if pose["age_ms"] > MAX_AGE_MS:
        return 0, 0, f"pose is {pose['age_ms']} ms old"

    distance = error["distance_px"]
    heading = error["heading_deg"]
    if distance <= ARRIVE_PX:
        return 0, 0, f"arrived ({distance:.0f} px)"

    if abs(heading) > HEADING_TOL_DEG:
        # Turn in place. Positive means clockwise: right wheel back, left wheel forward.
        sign = 1 if heading > 0 else -1
        return -sign * TURN_SPEED, sign * TURN_SPEED, f"turn {heading:+.0f} deg"

    # Drive toward the waypoint, steering to reduce the error.
    speed = min(MAX_SPEED, max(MIN_DRIVE, DRIVE_GAIN * distance))
    steer = STEER_GAIN * heading
    m1 = int(round(speed - steer))
    m2 = int(round(speed + steer))
    return clamp(m1), clamp(m2), f"drive {distance:.0f} px, heading {heading:+.0f} deg"


def clamp(value):
    return max(-255, min(255, int(value)))


LOG_DIR = os.path.join(HERE, "logs")
HEARTBEAT_S = 5.0        # write a summary line this often
LOOP_GAP_MS = 300        # report a gap between control loop passes longer than this
SEND_GAP_MS = 600        # report a gap between motor commands longer than this


class RunLog:
    """One log file per run in monkey_bot/logs, also echoed to the terminal."""

    def __init__(self):
        os.makedirs(LOG_DIR, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.path = os.path.join(LOG_DIR, f"navigator_{stamp}.log")
        self.file = open(self.path, "a", buffering=1)

    def write(self, text, echo=True):
        line = f"{time.strftime('%H:%M:%S')}.{int(time.time() * 1000) % 1000:03d}  {text}"
        self.file.write(line + "\n")
        self.file.flush()
        os.fsync(self.file.fileno())   # so the lines survive if the Pi freezes or loses power
        if echo:
            print(line, flush=True)

    def close(self):
        self.file.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--live", action="store_true", help="send commands to the motors (default: dry run)")
    parser.add_argument("--url", default=None, help=f"ceiling Pi address (default {CAMERA_URL})")
    args = parser.parse_args()
    if args.url:
        globals()["CAMERA_URL"] = args.url

    log = RunLog()
    mode = "LIVE" if args.live else "DRY RUN"
    log.write(f"start: mode={mode} url={CAMERA_URL} poll={POLL_S}s resend={RESEND_S}s "
              f"request_timeout={REQUEST_TIMEOUT_S}s arduino_timeout={ARDUINO_TIMEOUT_S}s file={log.path}")

    movement = None
    if args.live:
        sys.path.insert(0, HERE)
        from motorAPI import Movement   # the only process that opens the serial port
        movement = Movement()
        print("LIVE: commands are sent to the motors. Ctrl+C stops.", flush=True)
    else:
        print("DRY RUN: commands are printed, nothing is sent. Use --live to drive.", flush=True)

    counts = {"polls": 0, "sends": 0, "slow_replies": 0, "loop_gaps": 0, "send_gaps": 0,
              "max_fetch_ms": 0.0, "max_loop_gap_ms": 0.0, "max_send_gap_ms": 0.0}

    def send(m1, m2):
        now = time.monotonic()
        if counts["sends"]:
            gap = (now - state["last_send"]) * 1000
            if gap > SEND_GAP_MS:
                counts["send_gaps"] += 1
                log.write(f"gap: {gap:.0f} ms since the last motor command")
            counts["max_send_gap_ms"] = max(counts["max_send_gap_ms"], gap)
        state["last_send"] = now
        counts["sends"] += 1
        if movement is not None:
            movement.send_to_arduino(m1, m2, delay=False)

    state = {"last_send": time.monotonic()}
    last = None
    sent = (0, 0)        # the last motor command actually sent
    sent_at = time.monotonic()
    last_pass = time.monotonic()
    last_beat = time.monotonic()
    exit_reason = "normal exit"
    log.write(f"read the ceiling Pi at {CAMERA_URL}")
    try:
        send(0, 0)
        sent, sent_at = (0, 0), time.monotonic()
        while True:
            pass_start = time.monotonic()
            loop_gap = (pass_start - last_pass) * 1000
            last_pass = pass_start
            if loop_gap > LOOP_GAP_MS:
                counts["loop_gaps"] += 1
                log.write(f"gap: {loop_gap:.0f} ms between control loop passes")
            counts["max_loop_gap_ms"] = max(counts["max_loop_gap_ms"], loop_gap)

            nav, problem = fetch_nav()
            took_ms = (time.monotonic() - pass_start) * 1000
            counts["polls"] += 1
            counts["max_fetch_ms"] = max(counts["max_fetch_ms"], took_ms)
            if took_ms > SLOW_MS:
                counts["slow_replies"] += 1
                log.write(f"slow reply from the ceiling Pi: {took_ms:.0f} ms"
                          + (f" ({problem})" if problem else ""))
            m1, m2, reason = decide(nav)
            if problem:
                reason = f"no data from the ceiling Pi ({problem})"
                m1, m2 = 0, 0
            if (m1, m2, reason) != last:
                log.write(f"{m1:5d} {m2:5d}  {reason}")
                last = (m1, m2, reason)
            # Only send when the command changes, or resend it every RESEND_S seconds.
            # The Arduino keeps running the last command, so this avoids flooding its serial input.
            now = time.monotonic()
            if (m1, m2) != sent or now - sent_at >= RESEND_S:
                send(m1, m2)
                sent, sent_at = (m1, m2), now
            if now - last_beat >= HEARTBEAT_S:
                last_beat = now
                log.write(f"status: polls={counts['polls']} sends={counts['sends']} "
                          f"slow_replies={counts['slow_replies']} loop_gaps={counts['loop_gaps']} "
                          f"send_gaps={counts['send_gaps']} max_fetch={counts['max_fetch_ms']:.0f}ms "
                          f"max_loop_gap={counts['max_loop_gap_ms']:.0f}ms "
                          f"max_send_gap={counts['max_send_gap_ms']:.0f}ms", echo=False)
            time.sleep(POLL_S)
    except KeyboardInterrupt:
        exit_reason = "Ctrl+C"
        print("\nStopping.", flush=True)
    except Exception:
        import traceback
        exit_reason = "error"
        log.write("error:\n" + traceback.format_exc())
        raise
    finally:
        try:
            send(0, 0)
        except Exception as err:
            log.write(f"could not send the final stop: {err}")
        if movement is not None:
            movement.close()
        log.write(f"exit: {exit_reason}. polls={counts['polls']} sends={counts['sends']} "
                  f"max_fetch={counts['max_fetch_ms']:.0f}ms max_loop_gap={counts['max_loop_gap_ms']:.0f}ms "
                  f"max_send_gap={counts['max_send_gap_ms']:.0f}ms")
        log.close()


if __name__ == "__main__":
    main()
