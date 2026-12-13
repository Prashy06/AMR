#!/usr/bin/env bash
# ==============================================================================
# 1. Start Jetson + RPi (NO file transfer; updates IPs, starts RPi + Jetson)
# Use ./sync_and_start_amr.sh (or --resync) when you also want to transfer files.
# ==============================================================================
set -euo pipefail

WS_DIR="$(cd "$(dirname "$0")" && pwd)"
CONFIG_FILE="${WS_DIR}/amr_config.json"
PI_CONFIG="${WS_DIR}/raspberry_pi/motor_config.json"

NO_PROMPT=0
JETSON_ONLY=0
RESYNC=0
JETSON_ARGS=()

for arg in "$@"; do
    case "$arg" in
        --no-prompt|-y) NO_PROMPT=1 ;;
        --jetson-only) JETSON_ONLY=1 ;;
        --resync) RESYNC=1 ;;
        *) JETSON_ARGS+=("$arg") ;;
    esac
done

DETECTED_JETSON_IP="$(hostname -I 2>/dev/null | awk '{print $1}' || true)"
read -r JETSON_IP PI_IP PI_USER <<< "$(python3 -c '
import json, sys
jc, rc, det = sys.argv[1], sys.argv[2], sys.argv[3]
u, n = {}, {}
try: u = json.load(open(jc)).get("udp", {})
except Exception: pass
try: n = json.load(open(rc)).get("network", {})
except Exception: pass
print(u.get("jetson_ip") or n.get("jetson_ip") or det or "192.168.29.131",
      u.get("pi_ip") or n.get("pi_ip") or "192.168.29.8",
      u.get("pi_user") or "rpi")
' "${CONFIG_FILE}" "${PI_CONFIG}" "${DETECTED_JETSON_IP}")"

echo "=================================================================="
if [ "${RESYNC}" -eq 1 ]; then
    echo "   AMR LAUNCHER: START JETSON + RPI + RESYNC ALL FILES"
else
    echo "   AMR LAUNCHER: START JETSON + RPI (NO FILE TRANSFER)"
fi
echo "=================================================================="
echo "Detected Jetson IP : ${DETECTED_JETSON_IP:-unknown}"

if [ "${NO_PROMPT}" -eq 0 ] && [ -t 0 ]; then
    while true; do
        read -r -p "Enter Jetson IP [${JETSON_IP}] (Enter = keep): " IN_JETSON
        IN_JETSON="${IN_JETSON// /}"
        [ -z "${IN_JETSON}" ] && break
        if python3 -c 'import ipaddress,sys; ipaddress.IPv4Address(sys.argv[1])' "${IN_JETSON}" 2>/dev/null; then
            JETSON_IP="${IN_JETSON}"
            break
        fi
        echo "Invalid IPv4 address '${IN_JETSON}'. Try again."
    done

    while true; do
        read -r -p "Enter Raspberry Pi IP [${PI_IP}] (Enter = keep): " IN_PI
        IN_PI="${IN_PI// /}"
        [ -z "${IN_PI}" ] && break
        if python3 -c 'import ipaddress,sys; ipaddress.IPv4Address(sys.argv[1])' "${IN_PI}" 2>/dev/null; then
            PI_IP="${IN_PI}"
            break
        fi
        echo "Invalid IPv4 address '${IN_PI}'. Try again."
    done

    read -r -p "Enter Raspberry Pi SSH user [${PI_USER}] (Enter = keep): " IN_USER
    IN_USER="${IN_USER// /}"
    if [ -n "${IN_USER}" ]; then
        PI_USER="${IN_USER}"
    fi
fi

# Save Jetson & Pi IPs in both local configs
python3 -c '
import json, sys
jc, rc, j_ip, p_ip, p_user = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4], sys.argv[5]
with open(jc, "r") as f:
    j = json.load(f)
j.setdefault("udp", {})["jetson_ip"] = j_ip
j["udp"]["pi_ip"] = p_ip
j["udp"]["pi_user"] = p_user
with open(jc, "w") as f:
    json.dump(j, f, indent=2)
    f.write("\n")
with open(rc, "r") as f:
    r = json.load(f)
r.setdefault("network", {})["jetson_ip"] = j_ip
r["network"]["pi_ip"] = p_ip
r["network"]["allowed_sources"] = [j_ip]
with open(rc, "w") as f:
    json.dump(r, f, indent=2)
    f.write("\n")
' "${CONFIG_FILE}" "${PI_CONFIG}" "${JETSON_IP}" "${PI_IP}" "${PI_USER}"

echo "Using Jetson=${JETSON_IP} | Pi=${PI_USER}@${PI_IP}"

if [ "${JETSON_ONLY}" -eq 0 ]; then
    echo ""
    if [ "${RESYNC}" -eq 1 ]; then
        echo "[Pi] Resyncing all files in raspberry_pi/ -> ${PI_USER}@${PI_IP}:~/amr/raspberry_pi/ ..."
        if rsync -avz --exclude "__pycache__" --exclude "*.pyc" --exclude ".lgd-nfy*" "${WS_DIR}/raspberry_pi/" "${PI_USER}@${PI_IP}:~/amr/raspberry_pi/"; then
            echo "[Pi] Starting amr-motor.service on ${PI_USER}@${PI_IP}..."
            ssh "${PI_USER}@${PI_IP}" "chmod +x ~/amr/raspberry_pi/run_motor_controller.sh ~/amr/raspberry_pi/start_rpi.sh && ~/amr/raspberry_pi/start_rpi.sh --service --no-prompt"
        else
            echo "WARNING: Could not resync/start ${PI_USER}@${PI_IP}. Continuing with Jetson launch..."
        fi
    else
        echo "[Pi] Starting amr-motor.service on ${PI_USER}@${PI_IP} (no file transfer)..."
        if ! ssh "${PI_USER}@${PI_IP}" "python3 -c 'import json,os; p=os.path.expanduser(\"~/amr/raspberry_pi/motor_config.json\"); c=json.load(open(p)); n=c.setdefault(\"network\",{}); n[\"jetson_ip\"]=\"${JETSON_IP}\"; n[\"pi_ip\"]=\"${PI_IP}\"; n[\"allowed_sources\"]=[\"${JETSON_IP}\"]; json.dump(c,open(p,\"w\"),indent=2)' && ~/amr/raspberry_pi/start_rpi.sh --service --no-prompt"; then
            echo "WARNING: Could not start ${PI_USER}@${PI_IP} over SSH. Continuing with Jetson launch..."
        fi
    fi
fi

echo ""
exec "${WS_DIR}/start_jetson.sh" --no-prompt ${JETSON_ARGS[@]+"${JETSON_ARGS[@]}"}
