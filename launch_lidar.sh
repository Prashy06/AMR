#!/bin/bash

cleanup() {
    echo -e "\nShutting down all ROS 2 nodes..."
    trap - SIGINT SIGTERM
    kill $(jobs -p) 2>/dev/null
    exit 0
}

trap cleanup SIGINT SIGTERM

# Dynamically find the active USB port
LIDAR_PORT=$(ls /dev/ttyUSB* 2>/dev/null | head -n 1)

if [ -z "$LIDAR_PORT" ]; then
    echo "ERROR: No LiDAR detected on /dev/ttyUSB*. Check your connection."
    exit 1
fi

echo "Found LiDAR mapped to: $LIDAR_PORT"
echo "Requesting sudo to brute-force serial port permissions..."
sudo chmod 666 $LIDAR_PORT

echo "Sourcing ROS 2 and local workspace..."
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash

echo "Starting LD08 LiDAR driver..."
ros2 launch ld08_driver ld08.launch.py port:=$LIDAR_PORT &
sleep 2

echo "Publishing static transforms (brute-forcing all frame names)..."
ros2 run tf2_ros static_transform_publisher --x 0 --y 0 --z 0 --yaw 0 --pitch 0 --roll 0 --frame-id odom --child-frame-id base_footprint &
ros2 run tf2_ros static_transform_publisher --x 0 --y 0 --z 0 --yaw 0 --pitch 0 --roll 0 --frame-id base_footprint --child-frame-id base_link &
ros2 run tf2_ros static_transform_publisher --x 0 --y 0 --z 0 --yaw 0 --pitch 0 --roll 0 --frame-id base_link --child-frame-id base_scan &
ros2 run tf2_ros static_transform_publisher --x 0 --y 0 --z 0 --yaw 0 --pitch 0 --roll 0 --frame-id base_scan --child-frame-id laser &
sleep 1

echo "Starting SLAM Toolbox..."
ros2 launch slam_toolbox online_async_launch.py &
sleep 2

echo "Launching RViz2..."
rviz2 &

echo "All processes running. Press Ctrl+C to kill everything."
wait
