# AMR Sensor Fusion & SLAM Dashboard — Jetson ⇄ Raspberry Pi Motion Link

## Communication Architecture (UDP + Flask, Mode 1: Autonomous)

The Jetson Orin Nano (`172.31.98.89`) runs perception, sensor fusion (`fusion_mapper.py`), and `dashboard.py`, which owns the single `UdpBridge` instance (`udp_bridge.py`). The Raspberry Pi 4 (`172.31.98.51`) runs `raspberry_pi/app.py`, which drives the L298N motor driver via `gpiozero`/`lgpio` (`ena=12, in1=5, in2=19, enb=13, in3=16, in4=26`) and hosts the supervisory Flask server.

- **Jetson → Pi (UDP `:5005`, 20 Hz):** Movement/navigation commands (`sid`, `seq`, `mode`, `linear_x`, `angular_z`, `safety`, `estop`) that also act as the heartbeat.
- **Pi → Jetson (UDP `:5006`, 10 Hz):** Telemetry (`ack_seq`, `status`, `reason`, `left_pwm`, `right_pwm`, `watchdog`, `fault`, `uptime_s`).
- **Pi Flask API & Status Page (HTTP `:8080`):** Supervisory layer only (never on the 20 Hz hot path):
  - `GET /` — Live status page with auto-refresh and E-STOP / Reset E-Stop buttons
  - `GET /api/health` — Liveness check
  - `GET /api/status` — State, reason, last seq, command age, applied PWM, counters
  - `POST /api/estop` — Latch e-stop (independent of UDP)
  - `POST /api/estop/reset` — Clear latched e-stop → `DISARMED`
  - `GET / PATCH /api/config` — Read / live-tune `pwm.min_duty`, `pwm.max_duty`, `safety.warn_scale`, `kinematics.*` (runtime only)
  - `POST /api/cmd` — Bench testing only (same JSON as UDP, with Jetson bridge stopped)

<img width="647" height="1024" alt="download (3)" src="https://github.com/user-attachments/assets/c1ca89d2-a356-467c-8595-f1f6915ed1b2" />

### Pi Safety State Machine

```
          boot
            │
            ▼
      ┌──────────┐  valid cmd, mode≠IDLE,      ┌─────────┐
      │ DISARMED │ ──── linear=0 & angular=0 ─▶ │  ARMED  │──▶ motors follow commands
      └──────────┘ ◀── no valid cmd 250 ms ─── └─────────┘
            ▲      ◀── new sid (Jetson restart)      │
            │                                         │ estop:true (UDP) or POST /api/estop
   POST /api/estop/reset                              ▼
            └────────────────────────────────── ┌─────────┐
                                                 │  ESTOP  │ (latched, motors off)
                                                 └─────────┘
```

- At boot and after any fault or session change, the Pi is `DISARMED` (motors off) until a fresh zero-velocity command arrives.
- If no valid UDP packet arrives within `250 ms`, the Pi watchdog transitions to `DISARMED (TIMEOUT)` and hard-stops the motors.
- `dashboard.py` supports `AUTO` (Mode 1 navigation from the Sub-3D fusion arbiter, fail-safe `HALT` until `/scan` arrives), `MANUAL` (WASD/arrow keys), and `IDLE` (hold zero velocity), plus `E-STOP` and `Reset E-Stop` buttons.

---

## Consolidated Startup

### 1. Raspberry Pi (`172.31.98.51`)
```bash
cd ~/amr/raspberry_pi
./start_rpi.sh            # foreground with live logs (stops systemd unit first)
# or run in the background via systemd:
./start_rpi.sh --service
```
Web status page: `http://172.31.98.51:8080/`

### 2. Jetson Orin Nano (`172.31.98.89`)
```bash
cd ~/ros2_ws
./start_jetson.sh             # auto-uses fast --lite GUI over SSH, full 3D on local display
./start_jetson.sh --headless  # terminal-only mode (zero X11 rendering overhead)
./start_jetson.sh --full      # force full OpenGL 3D GUI over X11
./start_jetson.sh --local     # render full 3D GUI on the Jetson's own monitor (:1)
./start_jetson.sh --local --rviz  # also launch RViz2 with amr_rviz.rviz (/amr/depth_cloud + /amr/lidar_cloud + /scan)
```
This checks hardware & RPi Flask health, sources ROS 2 Humble, starts `v4l2_camera_node`, `ld08_driver`, and `depth_anything_v3`, and opens the Sub-3D Sensor Fusion Dashboard GUI (`dashboard.py`) as the single `UdpBridge` owner.

---

## Bring-Up Verification Checklist (Wheels Off the Ground)

1. **Network:** Confirm `ping` both ways (`172.31.98.89` ⇄ `172.31.98.51`) and disable Wi-Fi power saving on both devices (`iw dev <iface> get power_save` → `Power save: off`).
2. **Motor bench test (Pi only):** Stop service (`sudo systemctl stop amr-motor`), run `python3 ~/amr/raspberry_pi/keyboard_teleop.py` to confirm left/right direction and `min_duty`.
3. **Start Pi controller:** `./start_rpi.sh --service` and verify `curl http://172.31.98.51:8080/api/status` reports `"state": "DISARMED", "reason": "BOOT"`.
4. **Link smoke test (Jetson):** `python3 udp_bridge.py` → Pi arms, runs forward, rotates left, stops, and prints telemetry.
5. **Watchdog & Wi-Fi drop test:** `kill -9` mid-motion or toggle Wi-Fi off → motors stop within ~250 ms (`DISARMED / TIMEOUT`); re-arm requires zero command.
6. **E-stop & safety test:** Click `E-STOP` on the Jetson GUI or `http://172.31.98.51:8080` → immediate `ESTOP` latch until `Reset E-Stop`.
7. **Mode 1 full run:** Run `./start_jetson.sh`, verify `Pi Link: ARMED` and live PWM/command readout on the Jetson GUI.
