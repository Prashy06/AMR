# AMR Sensor Fusion, Sub-3D Dashboard & Raspberry Pi Motion Link

Consolidated workspace for **Mode 1 (Autonomous)** on the **Jetson Orin Nano** (ROS 2 Humble perception, TensorRT YOLOv8, Depth Anything V3, LD_08 LiDAR fusion, Sub-3D PyQt5 dashboard, RViz2 point clouds) and **Raspberry Pi 4** (Flask supervisory server, UDP receiver, fail-safe watchdog, L298N motor driver).

---

## Directory Layout (Jetson + Raspberry Pi)

```text
ros2_ws/
├── start_amr.sh                  # 1. Start Jetson + RPi (no file transfer; prompts Jetson & Pi IPs)
├── sync_and_start_amr.sh         # 2. Start Jetson + RPi + Resync all files via rsync
├── start_jetson.sh               # Jetson-only launcher (prompts Jetson & Pi IPs; GUI/headless/RViz2)
├── run_sub3d_dashboard.sh        # Compatibility wrapper -> start_jetson.sh
├── dashboard.py                  # Sub-3D GUI + AUTO/MANUAL/IDLE navigation + UdpBridge + /amr/* PointCloud2
├── udp_bridge.py                 # Stdlib-only Jetson -> Pi UDP (20 Hz) / telemetry (10 Hz) / HTTP client
├── amr_config.json               # Front heading offset + UDP/HTTP target config
├── amr_rviz.rviz                 # RViz2 profile (base_scan frame: /scan, /amr/lidar_cloud)
├── fusion_mapper.py              # Spatial sensor fusion & safety arbiter (SAFE / WARN / STOP)
├── trt_yolo.py                   # TensorRT FP16 YOLOv8 detector
├── sub3d_map_widget.py           # Sub-3D map widget
├── vslam_tracker.py              # VSLAM tracker
├── src/
│   ├── ld08_driver/              # LD_08 LiDAR ROS 2 driver (publishes /scan in base_scan)
│   └── amr_recovery_sim/         # Recovery simulation ROS 2 package
└── raspberry_pi/                 # Self-contained Pi package (Flask + gpiozero + lgpio, no ROS/CUDA)
    ├── start_rpi.sh              # Pi launcher (IP prompt, Wi-Fi powersave off, foreground or --service)
    ├── app.py                    # Flask server (:8080) + 50 Hz control loop + 10 Hz UDP telemetry
    ├── udp_receiver.py           # UDP :5005 packet validation & allowed_sources filter
    ├── safety_watchdog.py        # DISARMED / ARMED / ESTOP state machine (250 ms timeout)
    ├── motor_controller.py       # Differential mixing, stiction min_duty, ramp, L298N GPIO
    ├── motor_config.json         # BCM pins, PWM limits, kinematics, safety & network config
    ├── keyboard_teleop.py        # Standalone Pi bench-test script (service stopped)
    ├── run_motor_controller.sh   # systemd ExecStart wrapper (GPIOZERO_PIN_FACTORY=lgpio)
    ├── amr-motor.service         # systemd unit
    └── requirements.txt          # flask, gpiozero, lgpio
```

---

## Communication & Control Architecture

```text
 JETSON ORIN NANO                               RASPBERRY PI 4
 ┌─────────────────────────────────┐            ┌────────────────────────────────────┐
 │ ROS 2: v4l2_camera + ld08 + DA3 │            │ raspberry_pi/app.py                │
 │ fusion_mapper.py -> safety/cmd  │  UDP :5005 │  ├─ udp_receiver   (thread)        │
 │ dashboard.py / udp_bridge.py   ────────────▶ │  ├─ safety_watchdog (250ms)        │
 │  (20 Hz cmd/heartbeat)         ◀──────────── │  ├─ control loop  (50 Hz -> L298N) │
 │                                 │  UDP :5006 │  ├─ telemetry     (10 Hz)          │
 │ E-Stop / Reset / Status UI     ────────────▶ │  └─ Flask API + UI (:8080)         │
 └─────────────────────────────────┘  HTTP :8080└────────────────────────────────────┘
```

- **Jetson → Pi (UDP `:5005`, 20 Hz):** `sid`, `seq`, `mode` (`AUTO` / `MANUAL` / `IDLE`), `linear_x`, `angular_z`, `safety` (`SAFE` / `WARN` / `STOP`), `estop`.
- **Pi → Jetson (UDP `:5006`, 10 Hz):** `ack_seq`, `status` (`ARMED` / `DISARMED` / `ESTOP`), `reason`, `left_pwm`, `right_pwm`, `watchdog`, `fault`, `uptime_s`.
- **Pi Flask API & Web UI (`http://<pi-ip>:8080/`):**
  - `GET /` — Live status page with E-STOP and Reset E-Stop buttons (use `http://`, not `https://`)
  - `GET /api/health` / `GET /api/status` — Health & full runtime telemetry/counters
  - `POST /api/estop` / `POST /api/estop/reset` — Latch / clear e-stop (`ESTOP` → `DISARMED`)
  - `GET / PATCH /api/config` — Runtime tuning (`pwm.min_duty`, `pwm.max_duty`, `safety.warn_scale`, `kinematics.*`)
  - `POST /api/cmd` — Bench testing only (with Jetson bridge stopped)
- **ROS 2 LiDAR Mapping:** `dashboard.py` publishes `/amr/lidar_cloud` (`PointCloud2` in `base_scan`) and renders RViz-style LiDAR mapping (range rings, RGB origin axes, rainbow scan points, rays) in Panel 3.

### Pi Safety State Machine & Wiring

```text
boot ─▶ DISARMED ──(valid cmd, mode≠IDLE, v=0, w=0)──▶ ARMED ──▶ L298N follows commands
          ▲  ▲                                           │
          │  └──────── 250 ms timeout / new sid ─────────┘
          │                                              │ estop:true or POST /api/estop
          └─────── POST /api/estop/reset ─────────── ESTOP (latched, motors off)
```

| L298N | Pi GPIO (BCM) | Physical Pin | Notes |
|---|---|---|---|
| ENA | GPIO12 | 32 | Remove jumper (Left PWM) |
| IN1 / IN2 | GPIO5 / GPIO19 | 29 / 35 | Left direction |
| ENB | GPIO13 | 33 | Remove jumper (Right PWM) |
| IN3 / IN4 | GPIO16 / GPIO26 | 36 / 37 | Right direction |

---

## Consolidated Startup

Every starter script prompts for **both the Jetson IP and Raspberry Pi IP** on startup — press **Enter** (blank) to keep the previously used IP.

### 1. Start Jetson + RPi (No File Transfer)
```bash
cd ~/ros2_ws
./start_amr.sh                 # prompts Jetson & Pi IPs, starts RPi service + Jetson
./start_amr.sh --local         # same, full 3D GUI on Jetson monitor (:1)
./start_amr.sh --local --rviz  # same + RViz2
./start_amr.sh --headless      # same, terminal-only Jetson mode
```

### 2. Start Jetson + RPi + Resync All Files (`rsync`)
Use this whenever you edited anything inside `raspberry_pi/` and want to transfer all updated files to the Pi before starting:
```bash
cd ~/ros2_ws
./sync_and_start_amr.sh                 # prompts IPs, rsyncs raspberry_pi/, starts RPi + Jetson
./sync_and_start_amr.sh --local         # same, full 3D GUI on Jetson monitor (:1)
```

### 3. Start Each Device Individually (if not using SSH from Jetson)
- **Raspberry Pi:**
  ```bash
  cd ~/amr/raspberry_pi
  ./start_rpi.sh              # prompts Jetson & Pi IPs (Enter = keep), foreground logs
  ./start_rpi.sh --service    # prompts Jetson & Pi IPs (Enter = keep), systemd service
  ```
- **Jetson only:**
  ```bash
  cd ~/ros2_ws
  ./start_jetson.sh --local   # prompts Jetson & Pi IPs (Enter = keep), starts Jetson
  ```

*(Pass `--no-prompt` to any script to reuse the previously saved IPs without prompting.)*

### Keyboard & SSH Terminal Controls (`--headless` and GUI terminal)
- **`A`**: Switch to **AUTO** mode (`Shift+A` when already in `MANUAL`)
- **`M`**: Switch to **MANUAL** mode
- **`S`**: Latch **E-STOP** (`Shift+S` or `E` when already in `MANUAL`)
- **`R`**: **Reset E-Stop**
- **`Space`** (or **`I`**): **IDLE** (immediate zero-velocity stop)
- **Arrow keys (`↑`/`↓`/`←`/`→`)** or **`w`/`a`/`s`/`d`** (while in `MANUAL`): Drive Forward / Reverse / Turn Left / Turn Right
- **`Q`** (or **`Ctrl+C`**): Quit cleanly

---

## Bring-Up & Verification Checklist (Wheels Off the Ground)

1. **Network:** Ensure both devices are on the same Wi-Fi/router without client isolation and Wi-Fi power saving is off (`iw dev <iface> get power_save` → `Power save: off`).
2. **Bench test (Pi only):** Stop service (`sudo systemctl stop amr-motor`), run `python3 ~/amr/raspberry_pi/keyboard_teleop.py` to verify motor direction and `min_duty`.
3. **Link smoke test (Jetson):** Run `python3 udp_bridge.py` with `amr-motor` active on the Pi.
4. **Watchdog & E-stop checks:** Kill bridge mid-motion (`DISARMED / TIMEOUT` within ~250 ms); trigger `E-STOP` and `Reset E-Stop` via Jetson GUI or `http://<pi-ip>:8080/`.
5. **Mode 1 autonomous:** Click **AUTO** in `dashboard.py` (requires `/dev/ttyUSB0` LiDAR active; fails safe to `HALT` if `/scan` is absent/stale).
