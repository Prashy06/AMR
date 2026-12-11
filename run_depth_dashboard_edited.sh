#!/bin/bash
# ==============================================================================
# JETSON ORIN NANO - DEPTH ANYTHING V3 DASHBOARD LAUNCHER
# Based on run_sub3d_dashboard.sh, adapted for dashboard_edited.py
#
# Key difference from the original script: this does NOT force
# DISPLAY=:0. Forcing :0 only works if you're logged in on the
# Jetson's own physical monitor. Over SSH -X, the real forwarded
# display is something like localhost:10.0 -- overwriting it with
# :0 is exactly what caused the "could not connect to display"
# crash earlier. This script just uses whatever DISPLAY your SSH
# session already set up.
# ==============================================================================

set -e

# Clean up any lingering background processes to ensure cameras/hardware are free
killall -9 ld08_driver v4l2_camera_node depth_anything_v3_main 2>/dev/null || true

# Trap Exit Signals for Clean Shutdown
cleanup() {
    trap - SIGINT SIGTERM EXIT
    echo -e "\n[!] Shutting down GUI and ROS 2 background nodes..."
    killall -9 ld08_driver v4l2_camera_node depth_anything_v3_main 2>/dev/null || true
    echo -e "[✓] Clean shutdown complete."
    exit 0
}
trap cleanup SIGINT SIGTERM EXIT

WORKSPACE=~/ros2_ws
DASHBOARD_FILE="dashboard_edited.py"

echo "=============================================================================="
echo "     JETSON ORIN NANO - DEPTH ANYTHING V3 DASHBOARD LAUNCHER"
echo "=============================================================================="
echo ""

echo "[1/5] Checking display..."
if [ -z "$DISPLAY" ]; then
    echo "  -> ERROR: DISPLAY is not set."
    echo "     Reconnect with: ssh -X orin@<jetson-ip>"
    exit 1
fi
echo "  -> Using DISPLAY: $DISPLAY"

echo ""
echo "[2/5] Verifying connected hardware..."
if [ -e /dev/ttyUSB0 ]; then
    echo "  -> LiDAR:   /dev/ttyUSB0 detected"
else
    echo "  -> WARNING: /dev/ttyUSB0 not found"
fi
if [ -e /dev/ttyACM0 ]; then
    echo "  -> OpenCR:  /dev/ttyACM0 detected"
else
    echo "  -> WARNING: /dev/ttyACM0 not found"
fi
if [ -e /dev/video0 ]; then
    echo "  -> Camera:  /dev/video0 detected"
else
    echo "  -> WARNING: /dev/video0 not found"
fi

echo ""
echo "[3/5] Checking CUDA TensorRT model..."
if [ -f "$WORKSPACE/yolov8n.engine" ]; then
    echo "  -> Model:   TensorRT engine found ($WORKSPACE/yolov8n.engine)"
else
    echo "  -> WARNING: $WORKSPACE/yolov8n.engine not found"
fi

echo ""
echo "[4/5] Sourcing ROS 2 Humble environment..."
source /opt/ros/humble/setup.bash
if [ -f "$WORKSPACE/install/setup.bash" ]; then
    source "$WORKSPACE/install/setup.bash"
fi

echo ""
echo "[5/5] Launching Background ROS 2 Nodes..."
ros2 run v4l2_camera v4l2_camera_node --ros-args -p video_device:=/dev/video0 -p image_size:="[640,360]" > /dev/null 2>&1 &
ros2 run ld08_driver ld08_driver > /dev/null 2>&1 &
ros2 launch depth_anything_v3 depth_anything_v3.launch.py input_image_topic:=/image_raw input_camera_info_topic:=/camera_info > /dev/null 2>&1 &
sleep 2

echo ""
echo "=============================================================================="
echo "Launching dashboard on display $DISPLAY..."
echo "Press Ctrl+C in this terminal to terminate the application."
echo "=============================================================================="
echo ""

cd "$WORKSPACE"
python3 "$DASHBOARD_FILE"

echo ""
echo "[!] Dashboard exited."
