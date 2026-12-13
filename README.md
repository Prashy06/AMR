# AMR Sensor Fusion, SLAM & Distributed Motion Control Dashboard
 
Real-time autonomous safety monitoring and navigation for a differential-drive AMR.
A **Jetson Orin Nano** perceives, fuses and decides; a **Raspberry Pi 4** receives, validates and drives the motors over Wi-Fi.
 
Jetson Orin Nano · Raspberry Pi 4 · ROS 2 Humble · TensorRT YOLOv8 · LiDAR LD-08 · Depth Anything V3 · UDP/IP · Flask
 
[![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-blue?logo=ros)](https://docs.ros.org/en/humble/)
[![Platform](https://img.shields.io/badge/Platform-Jetson%20Orin%20Nano-green?logo=nvidia)](https://developer.nvidia.com/embedded/jetson-orin-nano)
[![Motion controller](https://img.shields.io/badge/Motion%20Controller-Raspberry%20Pi%204-c51a4a?logo=raspberrypi)](https://www.raspberrypi.com/products/raspberry-pi-4-model-b/)
[![Python](https://img.shields.io/badge/Python-3.10-blue?logo=python)](https://www.python.org/)
[![TensorRT](https://img.shields.io/badge/TensorRT-FP16-orange?logo=nvidia)](https://developer.nvidia.com/tensorrt)
[![License](https://img.shields.io/badge/License-Apache%202.0-blue)](LICENSE)
 
<img width="1920" height="1080" alt="vlcsnap-2026-12-13-07h56m53s973" src="https://github.com/user-attachments/assets/7aff843c-7b3c-4b06-9887-c110978b8eac" />
 
---
 
## Table of Contents
 
- [Overview](#overview)
- [System Architecture](#system-architecture)
- [Hardware](#hardware)
- [Software Prerequisites](#software-prerequisites)
- [Repository Structure](#repository-structure)
- [Installation and Build](#installation-and-build)
- [Configuration](#configuration)
- [Running the System](#running-the-system)
- [Motion Link (Jetson to Raspberry Pi)](#motion-link-jetson-to-raspberry-pi)
- [Safety Behavior](#safety-behavior)
- [ROS 2 Topics](#ros-2-topics)
- [Bring-Up Verification Checklist](#bring-up-verification-checklist)
- [Troubleshooting](#troubleshooting)
- [Known Limitations](#known-limitations)
- [Contributing](#contributing)
- [License](#license)
 
---
 
## Overview
 
The **AMR Sub-3D Sensor Fusion Dashboard** is a real-time safety monitoring GUI and navigation front end designed to run on a **NVIDIA Jetson Orin Nano**. It fuses:
 
- 🟢 **LD-08 2D LiDAR**: 360° obstacle mapping via the `/scan` topic
- 🔵 **Depth Anything V3**: monocular pseudo-depth estimation (no stereo camera needed)
- 🟡 **YOLOv8n TensorRT FP16**: real-time object detection at the edge
- 🟣 **Spatial fusion and SLAM**: Sub-3D map (LiDAR 2D + depth-lifted 3D), safety zone arbiter (SAFE / WARN / STOP)
 
The Jetson does **not** drive the motors. It sends robot-level motion commands (`linear_x`, `angular_z`, safety state, e-stop) as small UDP packets over Wi-Fi to a dedicated **Raspberry Pi 4 motion controller**. The Pi validates every packet, mixes it into left/right PWM for an **L298N** driver, and runs its own local watchdog so the robot stops by itself if the link, the Jetson, or the dashboard disappears.
 
**Key features**
 
- Real-time edge AI inference (TensorRT FP16), LiDAR + depth spatial fusion, Sub-3D visualization, RViz2 point clouds
- RViz-style LiDAR mapping in the dashboard (range rings, RGB origin axes, rainbow scan points, rays) with `/amr/lidar_cloud` published for RViz2
- Dynamic SAFE / WARN / STOP safety zones feeding obstacle-aware motion
- **Mode 1 (AUTO)** navigation from the fusion arbiter, plus **MANUAL** (keyboard) and **IDLE** modes
- Distributed design: perception on the Jetson, actuation on the Pi, UDP/Wi-Fi in between (replaces the earlier OpenCR UART bridge)
- Pi-hosted **Flask** supervisory server (status page, e-stop, reset, live tuning), so the Jetson carries no extra load
- Local, fail-safe Pi watchdog (250 ms), latched e-stop, re-arm only on a fresh zero-velocity command
 
> **Note:** The perception stack is designed specifically for NVIDIA Jetson hardware (JetPack 6.x). TensorRT and CUDA are not available on standard x86 machines without an NVIDIA GPU and the CUDA toolkit.
 
---
 
## System Architecture
 
```mermaid
flowchart LR
  subgraph J["Jetson Orin Nano"]
    LIDAR["LD-08 LiDAR<br/>/dev/ttyUSB0"] -->|"/scan"| DASH
    CAM["USB camera<br/>/dev/video0"] -->|"/image_raw"| DASH
    DEPTH["Depth Anything V3<br/>ROS 2 node"] -->|"depth + point cloud"| DASH
    DASH["dashboard.py (PyQt5)<br/>Sub-3D fusion, YOLOv8n TensorRT FP16<br/>SAFE / WARN / STOP arbiter"] --> BRIDGE["UdpBridge<br/>udp_bridge.py"]
  end
  subgraph P["Raspberry Pi 4"]
    RX["app.py<br/>UDP receiver, watchdog, Flask :8080"] --> DRV["gpiozero / lgpio<br/>PWM and direction"]
  end
  BRIDGE -->|"UDP :5005 commands, 20 Hz"| RX
  RX -->|"UDP :5006 telemetry, 10 Hz"| BRIDGE
  DRV --> L298N["L298N driver"] --> MOTORS["4 x DC motors"]
```
 
<img width="647" height="1024" alt="download (3)" src="https://github.com/user-attachments/assets/c1ca89d2-a356-467c-8595-f1f6915ed1b2" />
 
| Layer | Runs on | Responsibility |
|---|---|---|
| Perception and intelligence | Jetson Orin Nano | ROS 2 drivers, TensorRT inference, depth, LiDAR fusion, SLAM/mapping, safety classification, navigation decisions, GUI, keyboard teleop |
| Communication | Shared Wi-Fi | UDP/IP, JSON packets, 20 Hz commands (also the heartbeat), 10 Hz telemetry, HTTP only for low-rate supervision |
| Motion control | Raspberry Pi 4 | Packet validation, differential-drive mixing, PWM and direction signals, watchdog, e-stop, status page |
| Actuation | L298N + 4 DC motors | Bidirectional motor drive |
 
> **Principle:** the Jetson perceives, understands, plans and decides. The Raspberry Pi receives, validates and executes. The motor driver actuates. The Pi needs no ROS 2, CUDA, TensorRT or AI framework.
 
---
 
## Hardware
 
### Components
 
| Component | Model | Interface | Notes |
|-----------|-------|-----------|-------|
| **Compute** | NVIDIA Jetson Orin Nano (8 GB) | n/a | JetPack 6.x required |
| **2D LiDAR** | LDRobot LD-08 (LDS-02) | `/dev/ttyUSB0` | 115200 baud |
| **RGB camera** | USB UVC camera | `/dev/video0` | 640×360 @ V4L2 |
| **Display** | HDMI / DisplayPort | `$DISPLAY` | Required for the PyQt5 GUI (or use `--headless`) |
| **Motion controller** | Raspberry Pi 4 | Wi-Fi, GPIO | Raspberry Pi OS, Python 3 |
| **Motor driver** | L298N dual H-bridge | PWM + GPIO | Two channels: left side and right side |
| **Motors** | 4 × DC motors | Driver outputs | Two motors in parallel per channel |
| **Motor power** | 15 V rechargeable battery | DC | Through a physical e-stop switch / fuse |
| **Pi power** | USB-C power bank | USB-C | Separate from the motor supply |
 
> The TensorRT engine is compiled for the Orin Nano's GPU architecture and **cannot** be transferred to other devices.
 
### Raspberry Pi to L298N wiring (BCM numbering)
 
| L298N | Pi GPIO (BCM) | Physical pin | Notes |
|---|---|---|---|
| ENA | GPIO12 | 32 | Left PWM. **Remove the ENA jumper** |
| IN1 / IN2 | GPIO5 / GPIO19 | 29 / 35 | Left direction |
| ENB | GPIO13 | 33 | Right PWM. **Remove the ENB jumper** |
| IN3 / IN4 | GPIO16 / GPIO26 | 36 / 37 | Right direction |
| GND | GND | 34 / 39 | **Common ground with the Pi is mandatory** |
| OUT1 / OUT2 | n/a | n/a | Front-left + rear-left motors |
| OUT3 / OUT4 | n/a | n/a | Front-right + rear-right motors |
| +12V (VS) | 15 V battery | n/a | Via physical e-stop switch / fuse |
 
Electrical and safety notes:
 
- A single L298N has only two channels, so this layout is a four-wheel skid-steer (left pair / right pair). A Mecanum chassis would need four independent channels.
- Two motors per channel are only safe if their **combined stall current** stays within the L298N's electrical and thermal limits. Add a heatsink.
- Above 12 V, many L298N boards recommend removing the **5V-EN regulator jumper** and supplying the logic 5 V separately. **Never power the Pi from the L298N's 5 V output.**
- The L298N drops roughly 2–3 V, so motors see less than the battery voltage.
- A software stop is **not** a substitute for a **hardware emergency stop** that cuts motor power independently.
 
---
 
## Software Prerequisites
 
### Jetson Orin Nano
 
#### Operating system and JetPack
 
**Required:** NVIDIA JetPack 6.x.
 
```bash
cat /etc/nv_tegra_release
# or
dpkg -l | grep nvidia-jetpack
```
 
#### ROS 2 Humble (Full Desktop)
 
```bash
sudo apt install -y software-properties-common curl
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
  http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list
 
sudo apt update && sudo apt install -y ros-humble-desktop
```
 
#### ROS 2 package dependencies
 
```bash
sudo apt install -y \
  ros-humble-v4l2-camera \
  ros-humble-cv-bridge \
  ros-humble-sensor-msgs \
  python3-sensor-msgs-py \
  python3-colcon-common-extensions
```
 
#### Python dependencies
 
All Jetson Python dependencies are listed in [`requirements.txt`](requirements.txt).
 
```bash
pip3 install -r requirements.txt
```
 
> **Important:** `tensorrt` and `rclpy` are **not** in `requirements.txt`. They ship with JetPack and ROS 2 respectively and must not be pip-installed. The Jetson-side UDP bridge (`udp_bridge.py`) uses only the Python standard library.
 
```bash
python3 -c "import tensorrt; print('TensorRT:', tensorrt.__version__)"
source /opt/ros/humble/setup.bash && python3 -c "import rclpy; print('rclpy OK')"
```
 
#### Depth Anything V3 ROS 2 node
 
The launcher requires the `depth_anything_v3` ROS 2 package in a separate workspace:
 
```bash
mkdir -p ~/depth_ws/src && cd ~/depth_ws/src
git clone https://github.com/saurabh1002/depth_anything_ros.git depth_anything_v3
 
cd ~/depth_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```
 
> If your `depth_ws` is at a different path, export `DEPTH_WS=/your/path` before running the launcher.
 
#### Serial port permissions (one-time)
 
```bash
sudo usermod -aG dialout $USER
# Log out and back in, or apply immediately:
newgrp dialout
```
 
### Raspberry Pi 4
 
Raspberry Pi OS (Bookworm recommended) with Python 3. Prefer the distro packages:
 
```bash
sudo apt update && sudo apt install -y python3-flask python3-gpiozero python3-lgpio
```
 
or use `raspberry_pi/requirements.txt` (`flask`, `gpiozero`, `lgpio`). No ROS 2, CUDA or TensorRT is needed on the Pi.
 
### Network (both devices)
 
- Both devices must be on the **same Wi-Fi/router subnet without client isolation**.
- Use fixed or reserved IPs (the examples below use Jetson `172.31.98.89` and Pi `172.31.98.51`; replace with yours).
- **Disable Wi-Fi power saving** on both, or latency spikes will trip the 250 ms watchdog:
 
```bash
iw dev <iface> get power_save     # must print: Power save: off
```
 
---
 
## Repository Structure
 
```text
ros2_ws/
├── start_amr.sh                 # ⭐ Start Jetson + RPi (no file transfer; prompts Jetson & Pi IPs)
├── sync_and_start_amr.sh        # Start Jetson + RPi + resync all files via rsync
├── start_jetson.sh              # Jetson-only launcher (prompts Jetson & Pi IPs; GUI / headless / RViz2)
├── run_sub3d_dashboard.sh       # Compatibility wrapper around start_jetson.sh
├── dashboard.py                 # PyQt5 GUI, AUTO/MANUAL/IDLE modes, single UdpBridge owner, /amr/lidar_cloud PointCloud2
├── udp_bridge.py                # Jetson → Pi UDP (20 Hz), telemetry (10 Hz), HTTP client (stdlib only)
├── sub3d_map_widget.py          # Custom Sub-3D spatial fusion map widget
├── fusion_mapper.py             # LiDAR + depth spatial fusion, SAFE / WARN / STOP arbiter
├── vslam_tracker.py             # Visual SLAM tracker
├── trt_yolo.py                  # TensorRT YOLOv8n FP16 inference engine
├── amr_config.json              # Runtime config (LiDAR front offset, UDP/HTTP target)
├── amr_rviz.rviz                # RViz2 profile (base_scan frame: /scan, /amr/lidar_cloud)
├── requirements.txt             # Jetson Python dependencies
├── yolov8n.engine               # ⚠️ NOT in repo: generate on-device (see below)
├── src/
│   ├── ld08_driver/             # LiDAR ROS 2 C++ driver (publishes /scan in base_scan)
│   └── amr_recovery_sim/        # AMR fleet recovery simulation package
│       └── amr_recovery_sim/
│           ├── amr_agent.py
│           ├── fleet_manager.py
│           ├── hitl_bridge.py
│           └── network_sim.py
├── raspberry_pi/                # Self-contained Pi package (Flask + gpiozero + lgpio, no ROS/CUDA)
│   ├── start_rpi.sh             # Pi launcher (Jetson & Pi IP prompt, Wi-Fi power-save off, foreground or --service)
│   ├── app.py                   # Flask server (:8080) + 50 Hz control loop + 10 Hz UDP telemetry
│   ├── udp_receiver.py          # UDP :5005 packet validation and allowed_sources filter
│   ├── safety_watchdog.py       # DISARMED / ARMED / ESTOP state machine (250 ms timeout)
│   ├── motor_controller.py      # Differential mixing, stiction min_duty, ramping, L298N GPIO
│   ├── motor_config.json        # BCM pins, PWM limits, kinematics, safety and network config
│   ├── keyboard_teleop.py       # Standalone Pi bench test (service stopped)
│   ├── run_motor_controller.sh  # systemd ExecStart wrapper (GPIOZERO_PIN_FACTORY=lgpio)
│   ├── amr-motor.service        # systemd unit
│   └── requirements.txt         # flask, gpiozero, lgpio
└── build/                       # colcon build output (git-ignored)
```
 
---
 
## Installation and Build
 
### Clone the repository
 
```bash
git clone https://github.com/<your-org>/ros2amrdash.git
cd ros2amrdash/ros2_ws
```
 
### Install Python dependencies (Jetson)
 
```bash
pip3 install -r requirements.txt
```
 
### Build the ROS 2 workspace
 
```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```
 
### Generate the TensorRT engine
 
`yolov8n.engine` is **not included** because TensorRT engines are compiled for a specific GPU architecture and are not portable. Generate it on the Jetson:
 
```bash
pip3 install ultralytics
wget https://github.com/ultralytics/assets/releases/download/v0.0.0/yolov8n.pt
 
# Export to a TensorRT FP16 engine (runs on the Jetson GPU, takes ~5–10 min)
yolo export model=yolov8n.pt format=engine device=0 half=True imgsz=640
 
cp yolov8n.engine /path/to/ros2amrdash/ros2_ws/
```
 
### Set up Depth Anything V3
 
Follow [Depth Anything V3 ROS 2 node](#depth-anything-v3-ros-2-node).
 
### Deploy the Raspberry Pi package
 
Copy the `raspberry_pi/` folder to the Pi (the examples assume `~/amr/raspberry_pi`):
 
```bash
rsync -av raspberry_pi/ pi@172.31.98.51:~/amr/raspberry_pi/
```
 
Then wire the L298N as described in [Hardware](#hardware) and, **before connecting the Jetson**, run the motor bench test with the wheels off the ground (see the [checklist](#bring-up-verification-checklist)).
 
---
 
## Configuration
 
### Jetson: `amr_config.json`
 
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `front_offset_deg` | float | `180.0` | Rotation (degrees) from the LiDAR's hardware 0° mark to the AMR's forward direction. Adjust if the scan map appears rotated. |
 
```json
{
  "front_offset_deg": 180.0
}
```
 
The file is auto-saved by the dashboard when you move the offset slider. It also stores the UDP/HTTP target for the Pi; every starter script prompts for the Jetson and Pi IPs (press Enter to keep the saved ones).
 
### Raspberry Pi: `raspberry_pi/motor_config.json`
 
| Section | Contents |
|---|---|
| `network` | Listen/bind addresses, command and telemetry ports (5005 / 5006), HTTP port (8080), `jetson_ip`, `allowed_sources` (UDP source allow-list) |
| `pins` | BCM pins for ENA / IN1 / IN2 / ENB / IN3 / IN4 |
| `pwm` | PWM frequency, deadband, `min_duty` (stiction), `max_duty`, left/right inversion |
| `kinematics` | Maximum linear (m/s) and angular (rad/s) speeds used to normalize commands |
| `safety` | Command timeout (250 ms), `warn_scale`, control and telemetry rates, duty ramp step |
 
`pwm.min_duty`, `pwm.max_duty`, `safety.warn_scale` and `kinematics.*` can be tuned live through `PATCH /api/config` (runtime only; copy good values into the file by hand). All timing, PWM and speed values are starting design values, **not measured results**: tune them on your robot.
 
---
 
## Running the System
 
Every starter script prompts for **both the Jetson IP and the Raspberry Pi IP** on startup. Press **Enter** (blank) to keep the previously used IP, or pass `--no-prompt` to any script to reuse the saved IPs without prompting.
 
### 1. Start Jetson + Raspberry Pi (no file transfer)
 
```bash
cd ~/ros2_ws
./start_amr.sh                 # prompts Jetson & Pi IPs, starts RPi service + Jetson
./start_amr.sh --local         # same, full 3D GUI on Jetson monitor (:1)
./start_amr.sh --local --rviz  # same + RViz2
./start_amr.sh --headless      # same, terminal-only Jetson mode
```
 
### 2. Start Jetson + Raspberry Pi + resync all files (`rsync`)
 
Use this whenever you edited anything inside `raspberry_pi/` and want to transfer the updated files to the Pi before starting:
 
```bash
cd ~/ros2_ws
./sync_and_start_amr.sh          # prompts IPs, rsyncs raspberry_pi/, starts RPi + Jetson
./sync_and_start_amr.sh --local  # same, full 3D GUI on Jetson monitor (:1)
```
 
### 3. Start each device individually
 
Use this when you are not starting the Pi over SSH from the Jetson. Always start the **Pi first**, then the Jetson.
 
#### Raspberry Pi (`172.31.98.51`)
 
```bash
cd ~/amr/raspberry_pi
./start_rpi.sh            # prompts Jetson & Pi IPs (Enter = keep), foreground live logs (stops the systemd unit first)
# or run in the background via systemd:
./start_rpi.sh --service  # prompts Jetson & Pi IPs (Enter = keep), systemd service
```
 
Web status page: `http://172.31.98.51:8080/` (use `http://`, not `https://`).
 
#### Jetson Orin Nano (`172.31.98.89`)
 
```bash
cd ~/ros2_ws
./start_jetson.sh                 # auto-uses fast --lite GUI over SSH, full 3D on the local display
./start_jetson.sh --headless      # terminal-only mode (see keyboard controls below)
./start_jetson.sh --full          # force full OpenGL 3D GUI over X11
./start_jetson.sh --local         # render the full 3D GUI on the Jetson's own monitor (:1)
./start_jetson.sh --local --rviz  # also launch RViz2 with amr_rviz.rviz
```
 
`start_jetson.sh` prompts for the Jetson and Pi IPs (Enter keeps the saved ones), then:
 
1. Prints the resolved workspace path and display info
2. Checks the LiDAR serial device and grants permissions on `/dev/ttyUSB0`
3. Verifies the TensorRT `.engine` file exists
4. Checks the Raspberry Pi's Flask health endpoint
5. Sources ROS 2 Humble and the workspace overlays
6. Starts `v4l2_camera_node`, `ld08_driver` and `depth_anything_v3` in the background
7. Opens the Sub-3D dashboard (`dashboard.py`), the single `UdpBridge` owner
8. Tears down all background nodes cleanly on `Ctrl+C`
 
`run_sub3d_dashboard.sh` is kept as a compatibility wrapper and calls `start_jetson.sh`.
 
Custom depth workspace:
 
```bash
DEPTH_WS=/path/to/your/depth_ws ./start_jetson.sh
```
 
### Manual step-by-step (debugging)
 
```bash
# Source environments (all terminals)
source /opt/ros/humble/setup.bash
source ~/depth_ws/install/setup.bash        # adjust path if different
source /path/to/ros2amrdash/ros2_ws/install/setup.bash
export OMP_NUM_THREADS=1
 
# Terminal 1: USB camera
ros2 run v4l2_camera v4l2_camera_node \
  --ros-args -p video_device:=/dev/video0 -p image_size:="[640,360]"
 
# Terminal 2: LiDAR driver
ros2 run ld08_driver ld08_driver
 
# Terminal 3: Depth Anything V3
ros2 launch depth_anything_v3 depth_anything_v3.launch.py \
  input_image_topic:=/image_raw \
  input_camera_info_topic:=/camera_info
 
# Terminal 4: Dashboard GUI (owns the UdpBridge)
cd /path/to/ros2amrdash/ros2_ws
python3 dashboard.py
```
 
> Only **one** process on the Jetson may own the `UdpBridge` (it binds UDP `:5006`). If `udp_bridge.py` smoke tests report "Address already in use", the dashboard is already running.
 
### Modes
 
| Mode | Description |
|---|---|
| **AUTO** (Mode 1) | Navigation from the Sub-3D fusion arbiter. Fails safe to `HALT` until `/scan` is present and fresh |
| **MANUAL** | WASD / arrow-key teleoperation. Releasing the key sends zero-motion |
| **IDLE** | Holds zero velocity |
 
The GUI also provides **E-STOP** and **Reset E-Stop** buttons and shows the live Pi link state (`ARMED` / `DISARMED` / `ESTOP`), applied PWM and command readout.
 
### Keyboard and SSH terminal controls
 
Available in `--headless` mode and in the GUI terminal:
 
| Key | Action |
|---|---|
| `A` | Switch to **AUTO** mode (`Shift+A` when already in `MANUAL`) |
| `M` | Switch to **MANUAL** mode |
| `S` | Latch **E-STOP** (`Shift+S` or `E` when already in `MANUAL`) |
| `R` | **Reset E-Stop** |
| `Space` (or `I`) | **IDLE**: immediate zero-velocity stop |
| Arrow keys (`↑` `↓` `←` `→`) or `w` `a` `s` `d` | While in `MANUAL`: drive forward / reverse / turn left / turn right |
| `Q` (or `Ctrl+C`) | Quit cleanly |
 
### SSH / remote display
 
```bash
ssh <your-user>@<jetson-ip>
export DISPLAY=:0
export XAUTHORITY=$HOME/.Xauthority
./start_jetson.sh
```
 
---
 
## Motion Link (Jetson to Raspberry Pi)
 
The Jetson sends **robot-level** commands, never GPIO details, so all hardware-specific behavior stays on the Pi. The hot path (20 Hz commands) stays on UDP; everything else (status, e-stop, tuning, monitoring page) is served by Flask on the Pi.
 
### Jetson → Pi: UDP `:5005`, 20 Hz (also the heartbeat)
 
```json
{
  "sid": 183746192,
  "seq": 1024,
  "mode": "AUTO",
  "linear_x": 0.25,
  "angular_z": 0.10,
  "safety": "SAFE",
  "estop": false
}
```
 
| Field | Purpose |
|---|---|
| `sid` | Session id, random per Jetson process. A new `sid` resets sequence tracking and disarms the Pi |
| `seq` | Strictly increasing within a session; stale / duplicate / out-of-order packets are rejected |
| `mode` | `AUTO` / `MANUAL` / `IDLE` (`IDLE` never moves the motors) |
| `linear_x` | Requested linear velocity (m/s) |
| `angular_z` | Requested angular velocity (rad/s), positive = counter-clockwise |
| `safety` | Perception classification: `SAFE` / `WARN` / `STOP` |
| `estop` | `true` latches an emergency stop on the Pi |
 
### Pi → Jetson: UDP `:5006`, 10 Hz
 
```json
{
  "ack_seq": 1024,
  "status": "ARMED",
  "reason": "OK",
  "left_pwm": 35,
  "right_pwm": 45,
  "watchdog": "OK",
  "fault": false,
  "uptime_s": 812.4
}
```
 
`status` is `ARMED`, `DISARMED` or `ESTOP`. `left_pwm` / `right_pwm` are the **applied** signed duty in percent. Without wheel encoders this is **not** measured wheel speed.
 
### Pi Flask API and status page: HTTP `:8080`
 
| Method | Path | Purpose |
|---|---|---|
| GET | `/` | Live status page with auto-refresh and E-STOP / Reset E-Stop buttons |
| GET | `/api/health` | Liveness check |
| GET | `/api/status` | State, reason, last seq, command age, applied PWM, counters |
| POST | `/api/estop` | Latch e-stop (independent of UDP) |
| POST | `/api/estop/reset` | Clear latched e-stop → `DISARMED` |
| GET / PATCH | `/api/config` | Read / live-tune `pwm.min_duty`, `pwm.max_duty`, `safety.warn_scale`, `kinematics.*` (runtime only) |
| POST | `/api/cmd` | **Bench testing only**: same JSON as UDP, with the Jetson bridge stopped |
 
> The Flask API has **no authentication**. Run it only on a trusted network.
 
### Differential drive
 
| Movement | Left motors | Right motors |
|---|---|---|
| Forward | Forward | Forward |
| Reverse | Reverse | Reverse |
| Rotate left | Reverse | Forward |
| Rotate right | Forward | Reverse |
| Gradual left | Lower PWM | Higher PWM |
| Gradual right | Higher PWM | Lower PWM |
| Stop | Disabled | Disabled |
 
### Pi safety state machine
 
```mermaid
stateDiagram-v2
  [*] --> DISARMED: boot
  DISARMED --> ARMED: valid cmd, mode not IDLE, linear 0 and angular 0
  ARMED --> DISARMED: no valid cmd for 250 ms, or new sid
  ARMED --> ESTOP: estop flag in UDP, or POST /api/estop
  DISARMED --> ESTOP: estop flag in UDP, or POST /api/estop
  ESTOP --> DISARMED: POST /api/estop/reset
```
 
- At boot and after any fault or session change the Pi is `DISARMED` (motors off) until a **fresh zero-velocity command** arrives.
- If no valid UDP packet arrives within **250 ms**, the Pi transitions to `DISARMED (TIMEOUT)` and hard-stops the motors.
- While the Pi is not `ARMED`, the Jetson bridge sends zero velocity, so after a Wi-Fi drop the robot stops, re-arms on a zero command, then resumes. It never jumps straight back into motion.
 
---
 
## Safety Behavior
 
| Condition | Controller response |
|---|---|
| Obstacle in warning zone (`WARN`) | Output scaled by `safety.warn_scale` |
| Obstacle in stop zone (`STOP`) | Motor outputs disabled |
| Wi-Fi disconnected / no UDP for 250 ms | Local watchdog disables motors |
| Dashboard or Jetson process killed | Watchdog-triggered stop |
| Invalid, oversized, stale or foreign-source packet | Rejected and counted, never applied |
| Keyboard key released (MANUAL) | Zero-motion command sent |
| `/scan` absent or stale (AUTO) | Navigation holds `HALT` |
| Pi startup | Motors disabled by default |
| Communication restored | Requires a fresh valid zero command to re-arm |
| E-stop (GUI, status page, or UDP flag) | Latched until `Reset E-Stop` |
| Physical emergency stop | Cuts motor power independently of all software |
 
The watchdog runs **locally on the Pi** and never depends on a STOP packet arriving from the Jetson.
 
---
 
## ROS 2 Topics
 
| Topic | Type | Direction | Description |
|-------|------|-----------|-------------|
| `/scan` | `sensor_msgs/LaserScan` | Subscribe | 360° LiDAR scan from LD-08 (frame `base_scan`) |
| `/image_raw` | `sensor_msgs/Image` | Subscribe | RGB camera frames (640×360) |
| `/camera_info` | `sensor_msgs/CameraInfo` | Subscribe | Camera calibration info |
| `/depth_anything_v3/output/depth_image` | `sensor_msgs/Image` | Subscribe | Monocular depth map |
| `/depth_anything_v3/output/point_cloud` | `sensor_msgs/PointCloud2` | Subscribe | Lifted 3D point cloud |
| `/amr/lidar_cloud` | `sensor_msgs/PointCloud2` | Publish | LiDAR cloud for RViz2 (frame `base_scan`) |
 
`dashboard.py` also renders RViz-style LiDAR mapping in Panel 3 (range rings, RGB origin axes, rainbow scan points and rays). Launch RViz2 with `--rviz` to use `amr_rviz.rviz` (`/scan` and `/amr/lidar_cloud` in the `base_scan` frame).
 
---
 
## Bring-Up Verification Checklist
 
Do all of this with the **wheels off the ground**.
 
1. **Network:** `ping` both ways (`172.31.98.89` ⇄ `172.31.98.51`) and confirm Wi-Fi power saving is off on both devices.
2. **Motor bench test (Pi only):** stop the service (`sudo systemctl stop amr-motor`) and run `python3 ~/amr/raspberry_pi/keyboard_teleop.py`. Confirm left/right direction and that `min_duty` actually starts the motors.
3. **Start the Pi controller:** `./start_rpi.sh --service`, then verify `curl http://172.31.98.51:8080/api/status` reports `"state": "DISARMED", "reason": "BOOT"`.
4. **Link smoke test (Jetson):** with the dashboard **not** running, `python3 udp_bridge.py` → the Pi arms, runs forward, rotates left, stops, and telemetry is printed.
5. **Watchdog and Wi-Fi drop test:** `kill -9` the bridge mid-motion, or toggle Wi-Fi off → motors stop within ~250 ms (`DISARMED / TIMEOUT`); re-arming requires a zero command.
6. **E-stop and safety test:** press `E-STOP` in the Jetson GUI or on `http://172.31.98.51:8080` → immediate `ESTOP` latch until `Reset E-Stop`. Send `WARN` (output reduced) and `STOP` (zero output).
7. **Mode 1 full run:** `./start_jetson.sh`, confirm `Pi Link: ARMED` and the live PWM/command readout, then click **AUTO**. This requires the LiDAR on `/dev/ttyUSB0` to be active; AUTO fails safe to `HALT` if `/scan` is absent or stale.
 
---
 
## Troubleshooting
 
### Jetson and perception
 
#### `ERROR: yolov8n.engine missing`
 
The TensorRT engine was not found in the repo directory. Generate it on-device: see [Generate the TensorRT engine](#generate-the-tensorrt-engine).
 
#### `WARNING: /dev/ttyUSB0 not found`
 
```bash
ls /dev/ttyUSB*          # verify the device appears
dmesg | tail -20         # look for USB serial attach events
sudo chmod 666 /dev/ttyUSB0
```
 
#### `ModuleNotFoundError: No module named 'tensorrt'`
 
TensorRT ships with JetPack 6. If this fails, reinstall TensorRT via the JetPack SDK Manager:
 
```bash
python3 -c "import tensorrt"
```
 
#### `ModuleNotFoundError: No module named 'sensor_msgs_py'`
 
```bash
sudo apt install python3-sensor-msgs-py
```
 
#### `ModuleNotFoundError: No module named 'OpenGL'`
 
```bash
pip3 install PyOpenGL PyOpenGL-accelerate
```
 
#### PyQt5 / display errors (`cannot connect to X server`)
 
```bash
echo $DISPLAY          # should output :0 or :1
xhost +local:          # allow local connections (dev/debug only)
```
 
Or run `./start_jetson.sh --headless`.
 
#### LiDAR scan appears rotated
 
Adjust `front_offset_deg` in `amr_config.json`. A value of `180.0` means the LiDAR's hardware 0° mark faces backward relative to the AMR's forward direction.
 
#### `depth_anything_v3` launch fails
 
```bash
source ~/depth_ws/install/setup.bash
ros2 pkg list | grep depth_anything
```
 
If it is not found, see [Depth Anything V3 ROS 2 node](#depth-anything-v3-ros-2-node).
 
### Motion link and Raspberry Pi
 
| Symptom | Likely cause / fix |
|---|---|
| A script used an old or wrong IP | IPs are saved between runs. Enter the new Jetson/Pi IP at the prompt (blank keeps the saved one), or edit the saved config before using `--no-prompt` |
| Pi stays `DISARMED`, command age empty | Packets not arriving: wrong Pi IP, different subnet, router client isolation, `allowed_sources` does not include the Jetson IP |
| Pi arms but the Jetson shows no `Pi Link` | Telemetry (UDP `:5006`) blocked, wrong `jetson_ip` in `motor_config.json`. The bridge sends zero until it sees `ARMED`, so the robot will not move (fail-safe) |
| Frequent `DISARMED / TIMEOUT` while moving | Wi-Fi power saving still on, weak signal, congested band (try 5 GHz) |
| `Address already in use` on the Jetson | A second process is trying to own the `UdpBridge`; the dashboard already owns it |
| Status page does not load | Use `http://`, not `https://`, and check `curl http://<pi-ip>:8080/api/health` |
| Motors hum but do not turn | Raise `pwm.min_duty` (live via `PATCH /api/config`) |
| One side spins the wrong way | Flip that side's inversion flag in `motor_config.json` rather than rewiring |
| Robot jerks on direction change | Lower the duty ramp step in `motor_config.json` |
| `gpiozero` pin factory errors | Install `python3-lgpio`, ensure `GPIOZERO_PIN_FACTORY=lgpio`, user is in the `gpio` group |
| L298N very hot | Combined motor current too high for one channel: add a heatsink, lower `pwm.max_duty`, or use a higher-current driver |
 
---
 
## Known Limitations
 
- **No wheel encoders:** the Pi reports applied PWM, not actual speed. Commanded and actual velocity can differ.
- **No hard real-time guarantees:** Raspberry Pi OS (general-purpose Linux), Linux GPIO PWM and Wi-Fi UDP are not real-time. The OpenCR microcontroller used previously was.
- **Single L298N:** two independent channels only. Mecanum / omnidirectional motion needs four.
- **Unauthenticated, unencrypted link:** UDP/JSON and the Flask API are plain text on the LAN. Use a trusted network.
- UDP configuration, watchdog timing, safety multipliers and the differential-drive model are **design decisions**, not measured results. Verify motor current ratings, wheel configuration and the SLAM setup on your hardware before relying on them.
 
---
 
## Contributing
 
Pull requests are welcome. For major changes, please open an issue first.
 
1. Fork the repository
2. Create your feature branch: `git checkout -b feature/your-feature`
3. Commit your changes: `git commit -m 'feat: add your feature'`
4. Push to the branch: `git push origin feature/your-feature`
5. Open a Pull Request
 
---
 
## License
 
This project is licensed under the **Apache License 2.0**; see the [LICENSE](LICENSE) file for details.
 
The `ld08_driver` ROS 2 package is originally from [ROBOTIS-GIT/ld08_driver](https://github.com/ROBOTIS-GIT/ld08_driver), also under Apache 2.0.
 
---
 
<div align="center">
  Built for <strong>Smart India Hackathon (SIH)</strong> &nbsp;·&nbsp; Jetson Orin Nano &nbsp;·&nbsp; Raspberry Pi 4 &nbsp;·&nbsp; ROS 2 Humble
</div>
 
