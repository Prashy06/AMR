#!/bin/bash
# ==============================================================================
# AMR Hardware-In-The-Loop (HITL) Simulation Launcher
# ==============================================================================

set -e

# ANSI Color Codes
CYAN='\033[0;36m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BOLD='\033[1m'
NC='\033[0m' # No Color

echo -e "${CYAN}${BOLD}===================================================================${NC}"
echo -e "${CYAN}${BOLD}       HARDWARE-IN-THE-LOOP (HITL) AMR RECOVERY LAUNCHER           ${NC}"
echo -e "${CYAN}${BOLD}===================================================================${NC}"

# 1. Source ROS 2 Environment
source /opt/ros/humble/setup.bash
PKG_DIR="/home/orin/ros2_ws/src/amr_recovery_sim/amr_recovery_sim"

# 2. Trap Exit Signals for Clean Shutdown
cleanup() {
    trap - SIGINT SIGTERM EXIT
    echo -e "\n${YELLOW}[!] Shutting down HITL simulation nodes...${NC}"
    killall -9 python3 2>/dev/null || true
    echo -e "${GREEN}[✓] Clean shutdown complete.${NC}"
    exit 0
}
trap cleanup SIGINT SIGTERM EXIT

killall -9 python3 2>/dev/null || true

echo -e "\n${BOLD}[1/4] Starting Fleet Manager...${NC}"
python3 "$PKG_DIR/fleet_manager.py" &
sleep 1

echo -e "${BOLD}[2/4] Starting Network Simulator (Air Gap & LoRa)...${NC}"
python3 "$PKG_DIR/network_sim.py" &
sleep 1

echo -e "${BOLD}[3/4] Spawning Virtual AMR-2 (Rescue AMR) at X=5.0...${NC}"
python3 "$PKG_DIR/amr_agent.py" --ros-args -p amr_name:="amr2" -p start_x:=5.0 &
sleep 1

echo -e "${BOLD}[4/4] Starting HITL Bridge for PHYSICAL AMR-1...${NC}"
python3 "$PKG_DIR/hitl_bridge.py" &
sleep 1

echo -e "\n${GREEN}${BOLD}HITL Simulation is running!${NC}"
echo -e "Waiting for your physical robot's /odom and Nav2 /goal_pose..."
echo -e "You can now launch your regular physical SLAM/Nav2 bringup in another terminal."

# Auto-drive the robot out of bounds to trigger the simulation!
(
    echo -e "\n${YELLOW}${BOLD}[AUTO-TEST] Initiating TC-02 & TC-04 sequence in 5 seconds...${NC}"
    sleep 5
    echo -e "${YELLOW}${BOLD}[AUTO-TEST] Publishing /goal_pose (X=12.0) to drive physical robot into the Dead Zone...${NC}"
    ros2 topic pub --once /goal_pose geometry_msgs/PoseStamped "{header: {frame_id: 'map'}, pose: {position: {x: 12.0, y: 0.0}, orientation: {w: 1.0}}}" > /dev/null 2>&1
) &

wait
