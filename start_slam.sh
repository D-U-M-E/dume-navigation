
#!/bin/bash

# Load ROS 2 and workspace
source /opt/ros/lyrical/setup.bash
source ~/ros2_ws/install/setup.bash

# Detect LiDAR USB port
PORT=${1:-$(ls /dev/ttyUSB* 2>/dev/null | head -n 1)}

if [ -z "$PORT" ] || [ ! -e "$PORT" ]; then
    echo "ERROR: LiDAR not connected."
    exit 1
fi

echo "LiDAR detected at $PORT"

# Clean up processes when exiting
cleanup() {
    echo "Stopping all ROS processes..."
    for pid in $(jobs -pr); do
        kill -INT -- "-$pid" 2>/dev/null
    done
    wait
}

set -m

trap cleanup EXIT
trap 'exit 0' INT TERM

# Start LiDAR driver
echo "Starting LiDAR..."

ros2 launch sllidar_ros2 sllidar_a1_launch.py \
    serial_port:="$PORT" &

# Wait for laser scans
if ! timeout 20s ros2 topic echo /scan sensor_msgs/msg/LaserScan \
    --once --qos-reliability best_effort > /dev/null; then
    echo "ERROR: LiDAR is not publishing scans."
    exit 1
fi

echo "LiDAR ready."

# Static mounting transform
ros2 run tf2_ros static_transform_publisher \
    --frame-id base_footprint \
    --child-frame-id laser &

sleep 2

# Start RF2O dynamic odometry
echo "Starting RF2O odometry..."

ros2 run rf2o_laser_odometry rf2o_laser_odometry_node --ros-args \
    -p laser_scan_topic:=/scan \
    -p odom_topic:=/odom \
    -p publish_tf:=true \
    -p base_frame_id:=base_footprint \
    -p odom_frame_id:=odom \
    -p 'init_pose_from_topic:=""' \
    -p freq:=10.0 &

# Wait for odometry
if ! timeout 20s ros2 topic echo /odom nav_msgs/msg/Odometry \
    --once --qos-reliability best_effort > /dev/null; then
    echo "ERROR: RF2O is not publishing odometry."
    exit 1
fi

echo "Odometry ready."

# Start SLAM Toolbox
echo "Starting SLAM Toolbox..."

ros2 launch slam_toolbox online_async_launch.py \
    slam_params_file:="$HOME/slam_params.yaml" \
    use_sim_time:=false &

# Wait for map
if ! timeout 30s ros2 topic echo /map nav_msgs/msg/OccupancyGrid \
    --once --qos-durability transient_local \
    --field info > /dev/null; then
    echo "ERROR: SLAM Toolbox is not publishing a map."
    exit 1
fi

echo "Mapping ready."

# Open RViz
rviz2 &

echo "================================"
echo "All systems running successfully."
echo "Press Ctrl+C to stop everything."
echo "================================"

wait
