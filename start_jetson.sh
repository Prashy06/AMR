#!/usr/bin/env bash
# ==============================================================================
# Consolidated Jetson Orin Nano Startup (Sub-3D Dashboard + ROS 2 + UdpBridge)
# ==============================================================================
set -euo pipefail

WS_DIR="/home/orin/ros2_ws"
DEPTH_WS="/home/orin/depth_ws"
CONFIG_FILE="${WS_DIR}/amr_config.json"

if [ -z "${DISPLAY:-}" ]; then
    if [ -S /tmp/.X11-unix/X1 ]; then
        export DISPLAY=":1"
    else
        export DISPLAY=":0"
    fi
fi
export OMP_NUM_THREADS=1

IS_HEADLESS=0
WITH_RVIZ=0
NO_PROMPT=0
PASS_ARGS=()
for arg in "$@"; do
    case "$arg" in
        --headless) IS_HEADLESS=1; PASS_ARGS+=("$arg") ;;
        --rviz) WITH_RVIZ=1 ;;
        --no-prompt|-y) NO_PROMPT=1 ;;
        --local)
            if [ -S /tmp/.X11-unix/X1 ]; then export DISPLAY=":1"; else export DISPLAY=":0"; fi
            if [ -f "/run/user/$(id -u)/gdm/Xauthority" ]; then export XAUTHORITY="/run/user/$(id -u)/gdm/Xauthority"; fi
            PASS_ARGS+=("--full")
            ;;
        *) PASS_ARGS+=("$arg") ;;
    esac
done

CYAN='\033[0;36m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
RED='\033[0;31m'
BOLD='\033[1m'
NC='\033[0m'

echo -e "${CYAN}${BOLD}===================================================================${NC}"
echo -e "${CYAN}${BOLD}   JETSON ORIN NANO - SUB-3D DASHBOARD & RPI MOTION LINK LAUNCHER  ${NC}"
echo -e "${CYAN}${BOLD}===================================================================${NC}"
echo -e "  -> DISPLAY: ${GREEN}${DISPLAY}${NC}"
if [ "${IS_HEADLESS}" -eq 1 ]; then
    echo -e "  -> Mode:    ${GREEN}HEADLESS (no X11 GUI, zero SSH rendering overhead)${NC}"
elif [ -n "${SSH_CONNECTION:-}" ]; then
    echo -e "  -> Mode:    ${YELLOW}SSH detected — auto-selecting --lite GUI (use --headless for CLI only, or --full for OpenGL)${NC}"
fi

# 1. Prompt for Jetson IP and Raspberry Pi IP (Enter keeps previously used IP)
DETECTED_JETSON_IP="$(hostname -I 2>/dev/null | awk '{print $1}' || true)"
echo -e "  -> Detected local IP : ${GREEN}${DETECTED_JETSON_IP:-unknown}${NC}"

PI_CONFIG="${WS_DIR}/raspberry_pi/motor_config.json"
read -r JETSON_IP PI_IP HTTP_PORT <<< "$(python3 -c '
import json, sys
jc, rc, det = sys.argv[1], sys.argv[2], sys.argv[3]
u, n = {}, {}
try: u = json.load(open(jc)).get("udp", {})
except Exception: pass
try: n = json.load(open(rc)).get("network", {})
except Exception: pass
print(u.get("jetson_ip") or n.get("jetson_ip") or det or "192.168.29.131", u.get("pi_ip") or n.get("pi_ip") or "192.168.29.8", u.get("http_port", 8080))
' "${CONFIG_FILE}" "${PI_CONFIG}" "${DETECTED_JETSON_IP}")"

if [ "${NO_PROMPT}" -eq 0 ] && [ -t 0 ]; then
    while true; do
        read -r -p "  -> Enter Jetson IP [${JETSON_IP}] (Enter = keep): " IN_JETSON
        IN_JETSON="${IN_JETSON// /}"
        [ -z "${IN_JETSON}" ] && break
        if python3 -c 'import ipaddress,sys; ipaddress.IPv4Address(sys.argv[1])' "${IN_JETSON}" 2>/dev/null; then
            JETSON_IP="${IN_JETSON}"
            break
        fi
        echo -e "  -> ${RED}Invalid IPv4 address '${IN_JETSON}'. Try again.${NC}"
    done
    while true; do
        read -r -p "  -> Enter Raspberry Pi IP [${PI_IP}] (Enter = keep): " IN_PI
        IN_PI="${IN_PI// /}"
        [ -z "${IN_PI}" ] && break
        if python3 -c 'import ipaddress,sys; ipaddress.IPv4Address(sys.argv[1])' "${IN_PI}" 2>/dev/null; then
            PI_IP="${IN_PI}"
            break
        fi
        echo -e "  -> ${RED}Invalid IPv4 address '${IN_PI}'. Try again.${NC}"
    done
    python3 -c '
import json, sys
jc, rc, j_ip, p_ip = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4]
try: j = json.load(open(jc))
except Exception: j = {}
j.setdefault("udp", {})["jetson_ip"] = j_ip
j["udp"]["pi_ip"] = p_ip
with open(jc, "w") as f: json.dump(j, f, indent=2); f.write("\n")
try:
    r = json.load(open(rc))
    r.setdefault("network", {})["jetson_ip"] = j_ip
    r["network"]["pi_ip"] = p_ip
    r["network"]["allowed_sources"] = [j_ip]
    with open(rc, "w") as f: json.dump(r, f, indent=2); f.write("\n")
except Exception: pass
' "${CONFIG_FILE}" "${PI_CONFIG}" "${JETSON_IP}" "${PI_IP}"
fi
echo -e "  -> Using Jetson=${GREEN}${JETSON_IP}${NC} | Pi=${GREEN}${PI_IP}${NC}"

# 2. Hardware & model checks
echo -e "\n${BOLD}[1/5] Checking Hardware & TensorRT Engine...${NC}"
if [ -e "/dev/ttyUSB0" ]; then
    echo -e "  -> LiDAR:    ${GREEN}/dev/ttyUSB0 detected (LD_08)${NC}"
    chmod 666 /dev/ttyUSB0 2>/dev/null || true
else
    echo -e "  -> LiDAR:    ${YELLOW}WARNING: /dev/ttyUSB0 not found (safety holds HALT until /scan arrives)${NC}"
fi

if [ -e "/dev/video0" ]; then
    echo -e "  -> Camera:   ${GREEN}/dev/video0 detected${NC}"
else
    echo -e "  -> Camera:   ${YELLOW}WARNING: /dev/video0 not found${NC}"
fi

ENGINE_PATH="${WS_DIR}/yolov8n.engine"
if [ -f "${ENGINE_PATH}" ]; then
    echo -e "  -> TensorRT: ${GREEN}${ENGINE_PATH} verified${NC}"
else
    echo -e "  -> TensorRT: ${RED}ERROR: ${ENGINE_PATH} missing!${NC}"
    exit 1
fi

# 3. Check Raspberry Pi Flask + UDP server
echo -e "\n${BOLD}[2/5] Checking Raspberry Pi Flask Server (${PI_IP}:${HTTP_PORT})...${NC}"
if command -v curl >/dev/null 2>&1 && curl -sf --max-time 2 "http://${PI_IP}:${HTTP_PORT}/api/health" >/dev/null 2>&1; then
    echo -e "  -> RPi Link: ${GREEN}ONLINE (http://${PI_IP}:${HTTP_PORT})${NC}"
else
    echo -e "  -> RPi Link: ${YELLOW}NOT REACHABLE YET — start ./start_rpi.sh on the Pi (dashboard will stay fail-safe)${NC}"
fi

# 4. Source ROS 2 Humble & Workspaces
echo -e "\n${BOLD}[3/5] Sourcing ROS 2 Humble Environment...${NC}"
set +u
source /opt/ros/humble/setup.bash
if [ -f "${WS_DIR}/install/setup.bash" ]; then
    source "${WS_DIR}/install/setup.bash"
fi
if [ -f "${DEPTH_WS}/install/setup.bash" ]; then
    source "${DEPTH_WS}/install/setup.bash"
fi
set -u

# 5. Clean up lingering nodes or duplicate UdpBridge owners (single owner on :5006)
echo -e "\n${BOLD}[4/5] Starting ROS 2 Sensor & Depth Nodes...${NC}"
pkill -f "${WS_DIR}/dashboard.py" 2>/dev/null || true
pkill -f "${WS_DIR}/udp_bridge.py" 2>/dev/null || true
killall -9 ld08_driver v4l2_camera_node depth_anything_v3_main 2>/dev/null || true
sleep 0.5

cleanup() {
    trap - SIGINT SIGTERM EXIT
    echo -e "\n${YELLOW}[!] Shutting down Sub-3D GUI and ROS 2 nodes...${NC}"
    killall -9 ld08_driver v4l2_camera_node depth_anything_v3_main rviz2 2>/dev/null || true
    echo -e "${GREEN}[✓] Clean shutdown complete.${NC}"
}
trap cleanup SIGINT SIGTERM EXIT

ros2 run v4l2_camera v4l2_camera_node --ros-args -p video_device:=/dev/video0 -p image_size:="[640,360]" > /dev/null 2>&1 &
if [ -e "/dev/ttyUSB0" ]; then
    ros2 run ld08_driver ld08_driver > /dev/null 2>&1 &
fi
if [ "${IS_HEADLESS}" -eq 0 ]; then
    ros2 launch depth_anything_v3 depth_anything_v3.launch.py input_image_topic:=/image_raw input_camera_info_topic:=/camera_info > /dev/null 2>&1 &
fi
if [ "${WITH_RVIZ}" -eq 1 ] && [ "${IS_HEADLESS}" -eq 0 ]; then
    rviz2 -d "${WS_DIR}/amr_rviz.rviz" > /dev/null 2>&1 &
fi
sleep 1.5

# 6. Launch Sub-3D Dashboard (single owner of UdpBridge)
echo -e "\n${BOLD}[5/5] Launching Sub-3D Sensor Fusion Dashboard on ${DISPLAY}...${NC}"
echo -e "${CYAN}Press Ctrl+C or close the window to stop all drivers and the bridge.${NC}\n"

cd "${WS_DIR}"
python3 "${WS_DIR}/dashboard.py" ${PASS_ARGS[@]+"${PASS_ARGS[@]}"}
