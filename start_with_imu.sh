#!/usr/bin/env bash

# ==========================================
# D.U.M.E. - LiDAR Mapping System V3, with the IMU
# start_everything.sh plus imu_node.py. The map freezes when the LiDAR tilts.
# If it picks the wrong USB ports: LIDAR_PORT=/dev/ttyUSB0 IMU_PORT=/dev/ttyUSB1 bash start_with_imu.sh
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
IMU_NODE="$DIR/imu_node.py"
IMU_YAW="${IMU_YAW:-0.0}"    # degrees, if the IMU's X arrow doesn't point to the LiDAR's motor
SLAM_PARAMS="$HOME/slam_params.yaml"
COST_PARAMS="$HOME/costmap_params.yaml"
RVIZ_CONFIG="$DIR/lidar_stable.rviz"

# Support configurations stored inside the repository
if [[ -f "$DIR/slam_params.yaml" ]]; then
    SLAM_PARAMS="$DIR/slam_params.yaml"
fi
# settings tuned for the IMU
if [[ -f "$DIR/slam_params_imu.yaml" ]]; then
    SLAM_PARAMS="$DIR/slam_params_imu.yaml"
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

for file in "$FUSION" "$IMU_NODE" "$SLAM_PARAMS" "$COST_PARAMS"; do
    [[ -f "$file" ]] || die "Missing file: $file"
done

python3 -c 'import numpy, rclpy, tf2_ros' \
    || die "Missing Python dependencies."

for package in \
    sllidar_ros2 \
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

if grep -Eq '^/(sllidar_node|slam_toolbox|costmap|costmap/costmap|map_fusion|dume_imu)$' <<< "$nodes"; then
    die "Mapping is already running. Close it with: bash $DIR/stop_mapping.sh"
fi

# ==========================================
# Find the USB ports
# ==========================================

# The A1M8's USB adapter always says 10c4:ea60. Anything else is an Arduino.
usb_id() {
    udevadm info -q property -n "$1" 2>/dev/null \
        | awk -F= '$1=="ID_VENDOR_ID"{v=$2} $1=="ID_MODEL_ID"{m=$2} END{print v":"m}'
}

PORT="${LIDAR_PORT:-${1:-}}"
IMU="${IMU_PORT:-}"
lidars=()
arduinos=()
shopt -s nullglob
for p in /dev/ttyUSB* /dev/ttyACM*; do
    if [[ "$p" == "$PORT" || "$p" == "$IMU" ]]; then continue; fi
    if [[ "$(usb_id "$p")" == 10c4:ea60 ]]; then lidars+=("$p"); else arduinos+=("$p"); fi
done
shopt -u nullglob

if [[ -z "$PORT" ]]; then
    [[ ${#lidars[@]} -gt 0 ]] || die "No LiDAR found. Check its cable, or set LIDAR_PORT."
    [[ ${#lidars[@]} -eq 1 ]] || die "These all look like the LiDAR: ${lidars[*]}. Set LIDAR_PORT and IMU_PORT."
    PORT="${lidars[0]}"
fi
if [[ -z "$IMU" ]]; then
    [[ ${#arduinos[@]} -gt 0 ]] || die "No IMU Arduino found. Check its cable, or set IMU_PORT."
    # never guess: opening the port of the joystick's Arduino would restart it
    [[ ${#arduinos[@]} -eq 1 ]] || die "More than one Arduino: ${arduinos[*]}. Unplug the others, or set IMU_PORT."
    IMU="${arduinos[0]}"
fi

for p in "$PORT" "$IMU"; do
    [[ -c "$p" ]] || die "Invalid USB port: $p"
    [[ -r "$p" && -w "$p" ]] || die "USB permission denied for $p. Check dialout permissions."
done

echo "=========================================="
echo "       D.U.M.E. MAPPING SYSTEM V3"
echo "=========================================="
echo "LiDAR:   $PORT"
echo "IMU:     $IMU"
echo "Fusion:  $FUSION"
echo "SLAM:    $SLAM_PARAMS"
echo "Nav2:    $COST_PARAMS"
echo "=========================================="

# ==========================================
# 0. Start the IMU
# ==========================================

echo "[DUME] KEEP THE LIDAR STILL AND FLAT until it says IMU ready."

start_process "IMU" \
    python3 "$IMU_NODE" \
    --ros-args \
    -p port:="$IMU" \
    -p imu_yaw_degrees:="$IMU_YAW"

wait_for_topic 40 /imu/data sensor_msgs/msg/Imu \
    --qos-reliability best_effort

# ==========================================
# 1. Start LiDAR
# ==========================================

# It sends /scan_raw. The IMU node passes the level ones on as /scan.

start_process "RPLIDAR A1" \
    ros2 run sllidar_ros2 sllidar_node \
    --ros-args \
    -r __node:=sllidar_node \
    -r scan:=/scan_raw \
    -p channel_type:=serial \
    -p serial_port:="$PORT" \
    -p serial_baudrate:=115200 \
    -p frame_id:=laser \
    -p inverted:=false \
    -p angle_compensate:=true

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
# 3. Movement comes from the IMU node now, instead of RF2O
# ==========================================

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
echo "IMU:               READY"
echo "Movement:          READY"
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
