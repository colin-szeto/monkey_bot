# Monkey Bot

A two-motor robot with a Raspberry Pi on board, driven by an Arduino motor controller. A second Pi
mounted on the ceiling watches the robot with a fisheye camera and tells it where to go.

## Guides

- [Software guide](https://docs.google.com/document/d/1rAqYy_Hbyt91NQdsyiIdc2HpsDl63-w1-0pjRwaanog/edit?tab=t.0)
- [Hardware guide](https://docs.google.com/presentation/d/1cuNobz678yLq0ZGOavXBjCEFVs3JI8tuQ7nYSeA9rMw/edit?slide=id.p#slide=id.p)

## The two Pis

| Pi | Address | Role | Hardware |
|---|---|---|---|
| **Ceiling Pi** | `192.168.0.127` | Sees the robot, measures its pose, serves the video page, works out the error to the waypoint | Arducam fisheye camera on the ceiling, looking down |
| **Robot Pi** | `192.168.0.126` | Decides the motor commands and sends them to the Arduino | USB serial to the Arduino (`/dev/ttyUSB0`) |

The ceiling Pi doesn't drive the motors, and the robot Pi doesn't see the camera. The robot Pi
gets only numbers from the ceiling Pi: how far the waypoint is in pixels, and how many degrees the
robot has to turn to face it. Then it decides how to move.

Both Pis run this repository, on branch `cam_only`.

## Architecture

```mermaid
flowchart LR
    subgraph CEIL["Ceiling Pi 192.168.0.127"]
        CAM[Fisheye camera] --> LOOP[camera loop<br/>server.py]
        LOOP -->|marker corners| POSE[ceilingPose.py<br/>navigation.py]
        POSE -->|robot centre, front| LOOP
        UI[camera.html<br/>click = waypoint] -->|POST /api/waypoint| API
        LOOP --> API[/GET /api/nav/]
    end
    subgraph ROBOT["Robot Pi 192.168.0.126"]
        NAV[navigator.py<br/>decide] -->|m1,m2| MA[motorAPI.py<br/>Movement]
    end
    MA -->|serial 9600 baud<br/>'m1,m2' lines| ARD[Arduino<br/>motor_move.ino]
    ARD --> MOTORS[Motors]
    NAV -->|GET /api/nav, 20 per second| API
```

Sequence of one control cycle:

```mermaid
sequenceDiagram
    participant Cam as Ceiling camera
    participant Ceil as Ceiling Pi (server.py)
    participant Rob as Robot Pi (navigator.py)
    participant Ard as Arduino
    Cam->>Ceil: frame
    Ceil->>Ceil: find marker, pose, error to waypoint
    Rob->>Ceil: GET /api/nav (every 50 ms)
    Ceil-->>Rob: waypoint, pose age, distance, heading error
    Rob->>Rob: decide: turn, drive, reverse or stop
    alt command changed, or 0.5 s since last send
        Rob->>Ard: "m1,m2" over USB serial
    end
    Ard->>Ard: run the last command until a new one arrives
```

## Which script runs where

### Ceiling Pi (192.168.0.127)

Run the webserver with the project venv (it has OpenCV):

```bash
cd ~/Documents/monkey_bot/webserver && /home/pi/Documents/venv/bin/python server.py
```

Open `http://192.168.0.127:8000/camera.html` in a browser to see the video, choose the overlay
and set the marker size, and click the video to set a waypoint.

| File | Purpose |
|---|---|
| `webserver/server.py` | The server. Runs the camera loop, the overlays, and the HTTP API. Starts the camera only while someone is watching or a waypoint is set. |
| `webserver/camera.html` | The video and control page. |
| `webserver/index.html` | Landing page. |
| `ceilingPose.py` | Robot pose from the marker: centre offset, distance and heading. |
| `navigation.py` | Robot centre and front direction, and the distance and heading error to a waypoint. |
| `camera_calibration.py` | Captures checkerboard photos and solves the fisheye calibration. Only needed if the camera or its mount changes. |
| `camera_calibration.npz` | The solved calibration, used by the server and `ceilingPose.py`. |

### Robot Pi (192.168.0.126)

Pull the branch, then run the navigator:

```bash
cd ~/Documents/monkey_bot && git pull origin cam_only
cd monkey_bot && python3 navigator.py --url http://192.168.0.127:8000 --live
```

Leave out `--live` for a dry run. Then it prints the commands and sends nothing.

| File | Purpose |
|---|---|
| `monkey_bot/navigator.py` | The decisions. Polls `/api/nav`, decides turn, drive, reverse or stop, and sends the commands. Stops (0, 0) on missing or stale data, and on arrival. |
| `monkey_bot/motorAPI.py` | `Movement` class: opens the serial port and sends `m1,m2` lines. |
| `monkey_bot/motorTest.py` | Hardware check: drives forward and turns for 3 seconds each. Run it first on a new robot. |
| `monkey_bot/gamepad.py`, `followThePath.py`, `hsvPicker.py` | Older scripts from before the ceiling camera. Not used by the navigator. |

### Arduino

`motor_move/motor_move.ino` reads one line at a time (`m1,m2`, values from -255 to 255) and drives
the motors. It has no timeout, so it keeps running the last command it received.

## Interfaces

The ceiling Pi's HTTP API:

| Method and path | Used by | Purpose |
|---|---|---|
| `GET /camera.mjpg` | video page | Live video stream |
| `GET /camera.jpg` | calibration and `ceilingPose.py` | One raw full-quality frame |
| `GET /api/settings` | video page | Overlay mode, distortion correction, marker size, arrow angle |
| `POST /api/settings` | video page | Change any of those settings |
| `POST /api/waypoint` | video page | Set the waypoint from a click, in corrected-view pixels. Needs distortion correction on. |
| `GET /api/nav` | navigator | Waypoint, robot pose with its age, distance and heading error |
| `POST /api/nav/clear` | video page | Remove the waypoint |

The serial command from the robot Pi to the Arduino is one line, `m1,m2\n`. `m1` is the right wheel
and `m2` the left, as inferred from `motorAPI.yaw`.

## Decisions

Where each decision is made:

| Decision | Made on | Where in the code |
|---|---|---|
| Where the robot is and which way it faces | Ceiling Pi | `ceilingPose.py`, `navigation.py` |
| How far and in which direction the waypoint is | Ceiling Pi | `navigation.error_to` |
| Forward, turn, reverse or stop, and the wheel speeds | Robot Pi | `navigator.decide` |
| When to send a motor command | Robot Pi | `navigator.main` |

The navigator's rules, in order:

1. No data, no waypoint, no marker, or a pose older than 400 ms: stop.
2. Within 30 px of the waypoint: stop.
3. Waypoint more than 110° behind the front: reverse. Back to forward within 70°.
4. Heading error over 12°: turn in place at 90.
5. Otherwise: drive at a speed proportional to the distance (70 to 160, reverse up to 120), steering by the heading error.

## Latency

Measured on the ceiling Pi with ArUco mode on and a waypoint set:

| Stage | Measured | Notes |
|---|---|---|
| Pose updates on the ceiling Pi | about 18 per second | Limited by frame processing |
| Pose age when read | median 29 ms, max 71 ms | Age is measured on the ceiling Pi |
| Video lag, ArUco mode | about 0.1 s | Simulated 30 fps camera |
| Video lag, checkerboard mode | about 0.6 s | Detector takes about 0.4 s per frame |

Estimated, not measured:

| Stage | Estimate | Notes |
|---|---|---|
| Robot poll interval | 50 ms | navigator polls at 20 per second |
| Network request | a few ms on a wired or quiet Wi-Fi link | Longer on a busy network |
| Motor command | on change, or every 0.5 s | Serial at 9600 baud, sent right away |
| Full control loop | about 100 to 150 ms | Motor response not measured |

The ceiling server sends each reply with HTTP/1.0, so every poll opens a new connection.

## Known issues

- **The robot spins in place** when it reaches a waypoint. The turn runs at a fixed speed with no slowdown, so it overshoots the 12° window and turns back. See the navigator's turn logic.
- **Navigation doesn't work in checkerboard mode.** The ceiling Pi only measures the robot's pose in ArUco mode or with no overlay.
- **No Arduino timeout.** If the navigator stops while the robot is moving, the motors keep the last command. Ctrl+C sends a stop, but a crash may not.
- **Turn direction not confirmed.** The sign of a turn on the video depends on whether the image is mirrored. Confirm it with the `yaw` test before live driving.
- **Overlay mismatch with distortion correction off.** The waypoint and robot centre are drawn in corrected-view coordinates, so they appear shifted in the raw view. Navigation itself is unaffected.

## Setup

Both Pis need the project venv with OpenCV on the ceiling Pi. The robot Pi needs `pyserial` only.

```bash
# ceiling Pi
cd ~/Documents && python3 -m venv venv && source venv/bin/activate
pip install opencv-python numpy   # the venv on the ceiling Pi already has opencv-python 5.1; libgl1 is needed (sudo apt install libgl1)

# robot Pi
pip install pyserial
```

First run on a new robot: `motorTest.py`, then the navigator in dry-run mode, then `--live` with the
robot on the floor, you present, and Ctrl+C ready.
