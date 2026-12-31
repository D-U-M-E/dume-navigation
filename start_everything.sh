#!/usr/bin/env bash

# ==========================================
# D.U.M.E. - LiDAR Mapping System V3
# ==========================================

for setup in /opt/ros/lyrical/setup.bash "$HOME/ros2_ws/install/setup.bash"; do
    if [[ ! -f "$setup" ]]; then
        echo "[ERROR] Missing $setup. Run: bash setup_lidar.sh" >&2
        exit 1
    fi
    source "$setup" || exit 1
done

set -eo pipefail

# Project directory
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# Configuration files
FUSION="$DIR/map_fusion_v3.py"
SLAM_PARAMS="$HOME/slam_params.yaml"
COST_PARAMS="$HOME/costmap_params.yaml"
RVIZ_CONFIG="$DIR/lidar_stable.rviz"

# Support configurations stored inside the repository
if [[ -f "$DIR/slam_params.yaml" ]]; then
    SLAM_PARAMS="$DIR/slam_params.yaml"
fi

if [[ -f "$DIR/costmap_params.yaml" ]]; then
    COST_PARAMS="$DIR/costmap_params.yaml"
fi

if [[ ! -f "$RVIZ_CONFIG" ]]; then
    RVIZ_CONFIG="$HOME/lidar_fusion.rviz"
fi

pids=()
lidar_started=false

# ==========================================
# Error handling
# ==========================================

die() {
    echo "[ERROR] $*" >&2
    exit 1
}

cleanup() {
    trap '' INT TERM

    echo ""
    echo "[DUME] Shutting down..."

    if "$lidar_started"; then
        timeout 3s ros2 service call \
            /stop_motor std_srvs/srv/Empty '{}' \
            >/dev/null 2>&1 || true
    fi

    # Stop processes in reverse startup order
    for ((i=${#pids[@]}-1; i>=0; i--)); do
        kill -TERM -- "-${pids[i]}" 2>/dev/null || true
    done

    # Allow up to five seconds for graceful shutdown
    for ((n=0; n<50; n++)); do
        alive=false

        for pid in "${pids[@]}"; do
            if kill -0 -- "-$pid" 2>/dev/null; then
                alive=true
            fi
        done

        "$alive" || break
        sleep 0.1
    done

    # Clean up remaining processes
    for pid in "${pids[@]}"; do
        kill -KILL -- "-$pid" 2>/dev/null || true
        wait "$pid" 2>/dev/null || true
    done

    echo "[DUME] Shutdown complete."
}

trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

# ==========================================
# Helper functions
# ==========================================

start_process() {
    echo "[DUME] Starting $1..."
    shift

    setsid "$@" &
    pids+=("$!")
}

wait_for_topic() {
    local seconds="$1"
    local topic="$2"
    local message_type="$3"

    shift 3

    echo "[DUME] Waiting for $topic..."

    timeout "${seconds}s" ros2 topic echo \
        "$topic" "$message_type" \
        --once --field header "$@" >/dev/null \
        || die "No data received from $topic."

    echo "[READY] $topic"
}

# ==========================================
# Verify dependencies
# ==========================================

for file in "$FUSION" "$SLAM_PARAMS" "$COST_PARAMS"; do
    [[ -f "$file" ]] || die "Missing file: $file"
done

python3 -c 'import numpy, rclpy, tf2_ros' \
    || die "Missing Python dependencies."

for package in \
    sllidar_ros2 \
    rf2o_laser_odometry \
    slam_toolbox \
    nav2_costmap_2d \
    tf2_ros \
    rviz2
do
    ros2 pkg prefix "$package" >/dev/null \
        || die "Missing ROS package: $package"
done

# Prevent duplicate mapping processes
nodes=$(timeout 15s ros2 node list) \
    || die "Cannot inspect ROS nodes."

if grep -Eq '^/(sllidar_node|slam_toolbox|CLaserOdometry2DNode|costmap|costmap/costmap|map_fusion)$' <<< "$nodes"; then
    die "Existing mapping processes detected. Stop them first."
fi

# ==========================================
# Detect LiDAR USB port
# ==========================================

if [[ -n "${1:-}" ]]; then
    PORT="$1"
else
    shopt -s nullglob
    ports=(/dev/ttyUSB*)
    shopt -u nullglob
    # The A1's USB adapter always says 10c4:ea60, so never open an Arduino by accident
    lidars=()
    for p in "${ports[@]}"; do
        id=$(udevadm info -q property -n "$p" 2>/dev/null \
            | awk -F= '$1=="ID_VENDOR_ID"{v=$2} $1=="ID_MODEL_ID"{m=$2} END{print v":"m}')
        if [[ "$id" == 10c4:ea60 ]]; then lidars+=("$p"); fi
    done
    ports=("${lidars[@]}")

    if [[ ${#ports[@]} -eq 0 ]]; then
        die "No LiDAR USB device detected."
    fi

    if [[ ${#ports[@]} -gt 1 ]]; then
        die "Multiple USB devices detected. Specify the port manually."
    fi

    PORT="${ports[0]}"
fi

[[ -c "$PORT" ]] || die "Invalid USB port: $PORT"

[[ -r "$PORT" && -w "$PORT" ]] \
    || die "USB permission denied. Check dialout permissions."

echo "=========================================="
echo "       D.U.M.E. MAPPING SYSTEM V3"
echo "=========================================="
echo "LiDAR:   $PORT"
echo "Fusion:  $FUSION"
echo "SLAM:    $SLAM_PARAMS"
echo "Nav2:    $COST_PARAMS"
echo "=========================================="

# ==========================================
# 1. Start LiDAR
# ==========================================

start_process "RPLIDAR A1" \
    ros2 launch sllidar_ros2 sllidar_a1_launch.py \
    serial_port:="$PORT" \
    serial_baudrate:=115200

lidar_started=true

wait_for_topic 25 /scan sensor_msgs/msg/LaserScan \
    --qos-reliability best_effort

# ==========================================
# 2. Publish LiDAR mounting transform
# ==========================================

start_process "LiDAR Transform" \
    ros2 run tf2_ros static_transform_publisher \
    --frame-id base_footprint \
    --child-frame-id laser

# ==========================================
# 3. Start RF2O dynamic odometry
# ==========================================

start_process "RF2O Odometry" \
    ros2 run rf2o_laser_odometry rf2o_laser_odometry_node \
    --ros-args \
    -p laser_scan_topic:=/scan \
    -p odom_topic:=/odom \
    -p publish_tf:=true \
    -p base_frame_id:=base_footprint \
    -p odom_frame_id:=odom \
    -p 'init_pose_from_topic:=""' \
    -p freq:=10.0

wait_for_topic 30 /odom nav_msgs/msg/Odometry \
    --qos-reliability best_effort

# ==========================================
# 4. Start SLAM Toolbox
# ==========================================

start_process "SLAM Toolbox" \
    ros2 launch slam_toolbox online_async_launch.py \
    slam_params_file:="$SLAM_PARAMS" \
    use_sim_time:=false

wait_for_topic 45 /map nav_msgs/msg/OccupancyGrid \
    --qos-reliability reliable \
    --qos-durability transient_local

# ==========================================
# 5. Start Nav2 costmap
# ==========================================

start_process "Nav2 Costmap" \
    ros2 run nav2_costmap_2d nav2_costmap_2d \
    --ros-args \
    --params-file "$COST_PARAMS"

NODE=""

echo "[DUME] Discovering Nav2 lifecycle node..."

for ((i=0; i<15; i++)); do

    NODE=$(timeout 5s ros2 lifecycle nodes 2>/dev/null \
        | awk '$1=="/costmap" || $1=="/costmap/costmap" {print $1; exit}' \
        || true)

    [[ -n "$NODE" ]] && break

    sleep 1
done

[[ -n "$NODE" ]] || die "Nav2 lifecycle node not found."

echo "[DUME] Found $NODE"

# ==========================================
# 6. Configure and activate Nav2
# ==========================================

STATE=$(timeout 10s ros2 lifecycle get "$NODE")

if [[ "$STATE" == unconfigured* ]]; then

    echo "[DUME] Configuring Nav2..."

    timeout 30s ros2 lifecycle set "$NODE" configure

    STATE=$(timeout 10s ros2 lifecycle get "$NODE")
fi

if [[ "$STATE" == inactive* ]]; then

    echo "[DUME] Activating Nav2..."

    timeout 60s ros2 lifecycle set "$NODE" activate

    STATE=$(timeout 10s ros2 lifecycle get "$NODE")
fi

[[ "$STATE" == active* ]] \
    || die "Nav2 failed to activate: $STATE"

echo "[READY] Nav2 active."

COSTMAP_TOPIC="${COSTMAP_TOPIC:-/costmap}"

wait_for_topic 30 "$COSTMAP_TOPIC" nav_msgs/msg/OccupancyGrid \
    --qos-reliability best_effort

# ==========================================
# 7. Start Map Fusion V3
# ==========================================

start_process "Map Fusion V3" \
    python3 "$FUSION" \
    --ros-args \
    -p map_topic:=/map \
    -p costmap_topic:="$COSTMAP_TOPIC" \
    -p scan_topic:=/scan \
    -p output_topic:=/corrected_map \
    -p live_topic:=/fusion_live \
    -p confirmation_seconds:=1.0 \
    -p clear_scans:=3 \
    -p wall_hold:=true \
    -p foreground:=true \
    -p wall_exclusion:=0.12 \
    -p clearance_margin:=0.12 \
    -p publish_hz:=10.0

wait_for_topic 30 /corrected_map nav_msgs/msg/OccupancyGrid \
    --qos-reliability reliable \
    --qos-durability transient_local

# ==========================================
# 8. Start RViz
# ==========================================

if [[ -f "$RVIZ_CONFIG" ]]; then

    start_process "RViz" rviz2 -d "$RVIZ_CONFIG"

else

    start_process "RViz" rviz2

fi

echo ""
echo "=========================================="
echo "        D.U.M.E. SYSTEM STARTED"
echo "=========================================="
echo "LiDAR:             READY"
echo "RF2O:              READY"
echo "SLAM Toolbox:      READY"
echo "Nav2:              ACTIVE"
echo "Map Fusion V3:     PUBLISHING"
echo "=========================================="
echo "Stable map:        /corrected_map"
echo "Live fusion:       /fusion_live"
echo "Original map:      /map"
echo "=========================================="
echo "Check logs for 'Fused map v3'."
echo "Press Ctrl+C to stop everything."
echo "=========================================="

wait -n "${pids[@]}"
