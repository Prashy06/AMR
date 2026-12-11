#!/bin/bash
# ==============================================================================
# AMR Wi-Fi Loss & LoRa Recovery Simulation Launcher
# ==============================================================================

set -e

# ANSI Color Codes
CYAN='\033[0;36m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
RED='\033[0;31m'
BOLD='\033[1m'
NC='\033[0m' # No Color

echo -e "${CYAN}${BOLD}===================================================================${NC}"
echo -e "${CYAN}${BOLD}       AMR RECOVERY & NETWORK SIMULATION LAUNCHER                  ${NC}"
echo -e "${CYAN}${BOLD}===================================================================${NC}"

# 1. Source ROS 2 Environment
source /opt/ros/humble/setup.bash

# Define paths to our scripts
PKG_DIR="/home/orin/ros2_ws/src/amr_recovery_sim/amr_recovery_sim"

# 2. Trap Exit Signals for Clean Shutdown
cleanup() {
    trap - SIGINT SIGTERM EXIT
    echo -e "\n${YELLOW}[!] Shutting down simulation nodes...${NC}"
    killall -9 python3 2>/dev/null || true
    echo -e "${GREEN}[✓] Clean shutdown complete.${NC}"
    exit 0
}
trap cleanup SIGINT SIGTERM EXIT

# Kill any existing stray python processes (careful if other things are running, but standard for this env)
killall -9 python3 2>/dev/null || true

# 3. Launch Simulation Nodes
echo -e "\n${BOLD}[1/4] Starting Fleet Manager...${NC}"
python3 "$PKG_DIR/fleet_manager.py" &
sleep 1

echo -e "${BOLD}[2/4] Starting Network Simulator (Air Gap & LoRa)...${NC}"
python3 "$PKG_DIR/network_sim.py" &
sleep 1

echo -e "${BOLD}[3/4] Spawning AMR-1 (Target AMR) at X=0.0...${NC}"
python3 "$PKG_DIR/amr_agent.py" --ros-args -p amr_name:="amr1" -p start_x:=0.0 &
sleep 1

echo -e "${BOLD}[4/4] Spawning AMR-2 (Rescue AMR) at X=5.0...${NC}"
python3 "$PKG_DIR/amr_agent.py" --ros-args -p amr_name:="amr2" -p start_x:=5.0 &
sleep 1

echo -e "${BOLD}[5/5] Launching Simulation GUI...${NC}"
python3 "$PKG_DIR/sim_gui.py" &
sleep 1

echo -e "\n${GREEN}${BOLD}Simulation is running!${NC}"
echo -e "AMR-1 is ONLINE inside the Wi-Fi zone (X < 10.0)."
echo -e "AMR-2 is ONLINE inside the Wi-Fi zone."
echo -e "\n${CYAN}To trigger TC-02 (Wi-Fi Drop) and TC-04 (Recovery Dispatch), open a new terminal and send AMR-1 out of bounds:${NC}"
echo -e "  ros2 topic pub /amr1/goal_pose geometry_msgs/PoseStamped \"{header: {frame_id: 'map'}, pose: {position: {x: 12.0, y: 0.0}}}\" -1"
echo -e "\nPress ${BOLD}Ctrl+C${NC} in this terminal to terminate the simulation.\n"

# Keep script running to catch Ctrl+C
wait
