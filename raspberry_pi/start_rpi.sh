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

MODE="foreground"
NO_PROMPT=0
for arg in "$@"; do
    case "${arg}" in
        --service) MODE="service" ;;
        --no-prompt|-y) NO_PROMPT=1 ;;
    esac
done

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

# 3. Prompt for Jetson IP and Raspberry Pi IP (Enter keeps previously used IP)
DETECTED_PI_IP="$(hostname -I 2>/dev/null | awk '{print $1}' || true)"
echo "Detected Pi local IP : ${DETECTED_PI_IP:-unknown}"
read -r CUR_JETSON_IP CUR_PI_IP <<< "$(python3 -c '
import json, sys
n = json.load(open("motor_config.json")).get("network", {})
print(n.get("jetson_ip") or "any", n.get("pi_ip") or sys.argv[1] or "192.168.29.8")
' "${DETECTED_PI_IP}" 2>/dev/null || echo "any 192.168.29.8")"

NEW_JETSON_IP="${CUR_JETSON_IP}"
NEW_PI_IP="${CUR_PI_IP}"

if [ "${NO_PROMPT}" -eq 0 ] && [ -t 0 ]; then
    while true; do
        read -r -p "Enter Jetson IP [${CUR_JETSON_IP}] (Enter = keep, 'any' = allow any): " INPUT_JETSON_IP
        INPUT_JETSON_IP="${INPUT_JETSON_IP// /}"
        if [ -z "${INPUT_JETSON_IP}" ]; then
            break
        elif [ "${INPUT_JETSON_IP}" = "any" ] || [ "${INPUT_JETSON_IP}" = "0.0.0.0" ]; then
            NEW_JETSON_IP="any"
            break
        elif python3 -c 'import ipaddress,sys; ipaddress.IPv4Address(sys.argv[1])' "${INPUT_JETSON_IP}" 2>/dev/null; then
            NEW_JETSON_IP="${INPUT_JETSON_IP}"
            break
        else
            echo "Invalid IPv4 address '${INPUT_JETSON_IP}'. Try again."
        fi
    done

    while true; do
        read -r -p "Enter Raspberry Pi IP [${CUR_PI_IP}] (Enter = keep): " INPUT_PI_IP
        INPUT_PI_IP="${INPUT_PI_IP// /}"
        if [ -z "${INPUT_PI_IP}" ]; then
            break
        elif python3 -c 'import ipaddress,sys; ipaddress.IPv4Address(sys.argv[1])' "${INPUT_PI_IP}" 2>/dev/null; then
            NEW_PI_IP="${INPUT_PI_IP}"
            break
        else
            echo "Invalid IPv4 address '${INPUT_PI_IP}'. Try again."
        fi
    done

    python3 -c '
import json, sys
j_ip, p_ip = sys.argv[1], sys.argv[2]
c = json.load(open("motor_config.json"))
n = c.setdefault("network", {})
n["pi_ip"] = p_ip
if j_ip == "any":
    n["jetson_ip"] = ""
    n["allowed_sources"] = []
else:
    n["jetson_ip"] = j_ip
    n["allowed_sources"] = [j_ip]
with open("motor_config.json", "w") as f:
    json.dump(c, f, indent=2)
    f.write("\n")
' "${NEW_JETSON_IP}" "${NEW_PI_IP}"
fi

PI_IP="${NEW_PI_IP}"

# 4. Print active configuration summary
python3 -c '
import json
c = json.load(open("motor_config.json"))
n = c["network"]
print("Jetson IP:", n["jetson_ip"] or "(auto from peer)", "| Pi IP:", n.get("pi_ip", ""), "| allowed_sources:", n["allowed_sources"] or "(any)", "| UDP cmd:", n["cmd_port"], "| UDP tel:", n["telemetry_port"])
print("GPIO pins (BCM):", c["pins"])
'
echo "Flask UI : http://${PI_IP:-127.0.0.1}:8080/"

# 5. Launch in requested mode without port/GPIO conflicts
if [ "${MODE}" = "service" ]; then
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
