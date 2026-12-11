#!/usr/bin/env bash
# ==============================================================================
# Consolidated Raspberry Pi Startup (Flask + UDP Receiver + Watchdog + L298N)
# Usage:
#   ./start_rpi.sh            # Foreground run with live logs (stops systemd unit first)
#   ./start_rpi.sh --service  # Start/restart amr-motor.service in background via systemd
# ==============================================================================
set -euo pipefail

APP_DIR="$(cd "$(dirname "$0")" && pwd)"
cd "${APP_DIR}"

MODE="${1:-foreground}"

echo "=================================================================="
echo "   RASPBERRY PI - AMR MOTOR CONTROLLER (FLASK + UDP + L298N)"
echo "=================================================================="

# 1. Verify Python dependencies
python3 -c "import flask, gpiozero, lgpio" 2>/dev/null || {
    echo "ERROR: Missing Python packages. Install with:"
    echo "  sudo apt update && sudo apt install -y python3-flask python3-gpiozero python3-lgpio"
    exit 1
}

# 2. Disable Wi-Fi power saving if possible
if [ -x /usr/sbin/iw ] && ip link show wlan0 >/dev/null 2>&1; then
    sudo -n /usr/sbin/iw dev wlan0 set power_save off 2>/dev/null || true
    echo "Wi-Fi power save: $(/usr/sbin/iw dev wlan0 get power_save 2>/dev/null || echo unknown)"
fi

# 3. Print active configuration summary
PI_IP="$(hostname -I | awk '{print $1}')"
python3 -c '
import json
c = json.load(open("motor_config.json"))
n = c["network"]
print("Jetson IP:", n["jetson_ip"], "| UDP cmd:", n["cmd_port"], "| UDP tel:", n["telemetry_port"])
print("GPIO pins (BCM):", c["pins"])
'
echo "Flask UI : http://${PI_IP:-127.0.0.1}:8080/"

# 4. Launch in requested mode without port/GPIO conflicts
if [ "${MODE}" = "--service" ]; then
    pkill -f "${APP_DIR}/app.py" 2>/dev/null || true
    if [ ! -f /etc/systemd/system/amr-motor.service ]; then
        sudo cp "${APP_DIR}/amr-motor.service" /etc/systemd/system/amr-motor.service
        sudo systemctl daemon-reload
    fi
    sudo systemctl enable --now amr-motor
    sudo systemctl restart amr-motor
    sleep 1
    systemctl status amr-motor --no-pager -l | head -n 15
    if command -v curl >/dev/null 2>&1; then
        echo "Live /api/status: $(curl -sf http://127.0.0.1:8080/api/status || echo unreachable)"
    fi
    echo "Service active. Follow logs with: journalctl -u amr-motor -f"
else
    if systemctl is-active --quiet amr-motor 2>/dev/null; then
        echo "Stopping amr-motor.service to take exclusive GPIO/UDP ownership..."
        sudo systemctl stop amr-motor
    fi
    pkill -f "${APP_DIR}/app.py" 2>/dev/null || true
    sleep 0.3
    export GPIOZERO_PIN_FACTORY=lgpio
    echo "Starting app.py in foreground (Ctrl+C to stop)..."
    exec python3 "${APP_DIR}/app.py"
fi
