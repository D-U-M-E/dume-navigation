#!/usr/bin/env bash
# Gets the two LiDAR packages, fixes them for ROS 2 Lyrical and builds them in ~/ros2_ws.
# Safe to run again. Then use start_everything.sh.
set -eo pipefail
WS="${WS:-$HOME/ros2_ws}"
ROS="${ROS_SETUP:-/opt/ros/lyrical/setup.bash}"
say() { echo; echo "[DUME] $*"; }

# a Python environment like dume-env can confuse the build
if [[ -n "$VIRTUAL_ENV" ]]; then PATH="${PATH//"$VIRTUAL_ENV/bin:"/}"; unset VIRTUAL_ENV; fi

[[ -f "$ROS" ]] || { echo "ROS 2 Lyrical isn't installed ($ROS is missing)."; exit 1; }

if [[ -z "$SKIP_INSTALL" ]]; then
  say "Installing what it needs (it may ask for your password)..."
  sudo apt-get update
  sudo apt-get install -y git build-essential cmake python3-numpy python3-colcon-common-extensions \
    libeigen3-dev ros-lyrical-slam-toolbox ros-lyrical-nav2-costmap-2d ros-lyrical-rviz2 \
    ros-lyrical-tf2-ros ros-lyrical-tf2-ros-py ros-lyrical-tf2-geometry-msgs
fi

say "Getting the LiDAR driver and RF2O..."
mkdir -p "$WS/src"
get() {   # folder, address, exact version this was tested with
  if [[ ! -d "$WS/src/$1/.git" ]]; then git clone -q "$2" "$WS/src/$1"; fi
  if ! grep -q "DUME_LYRICAL" "$WS/src/$1/CMakeLists.txt"; then
    if [[ -n "$(git -C "$WS/src/$1" status --porcelain)" ]]; then
      echo "$1 already has someone's changes in it, so I'm leaving it alone."
      return
    fi
    git -C "$WS/src/$1" checkout -q "$3"
  fi
}
get sllidar_ros2 https://github.com/Slamtec/sllidar_ros2.git 34300099fadfc772965962dec837bf436706188f
get rf2o_laser_odometry https://github.com/MAPIRlab/rf2o_laser_odometry.git b38c68e46387b98845ecbfeb6660292f967a00d3

say "Fixing them for Lyrical..."
WS="$WS" /usr/bin/env python3 - << 'EOF'
import os, re, subprocess
src = os.path.join(os.environ["WS"], "src")

def edit(path, change):
    path = os.path.join(src, path)
    old = open(path).read()
    new = change(old)
    if new != old:
        open(path, "w").write(new)

def untouched(name):
    folder = os.path.join(src, name)
    return not subprocess.run(["git", "-C", folder, "status", "--porcelain"],
                              capture_output=True, text=True).stdout.strip()

def common(text):
    text = re.sub(r"cmake_minimum_required\(VERSION 3\.5\)",
                  "cmake_minimum_required(VERSION 3.20)   # DUME_LYRICAL: changed to build on Lyrical", text)
    return text.replace("set(CMAKE_CXX_STANDARD 14)", "set(CMAKE_CXX_STANDARD 20)")

if untouched("sllidar_ros2"):
    def driver(text):
        # Lyrical removed ament_target_dependencies
        return re.sub(r"ament_target_dependencies\((\w+)\s+rclcpp\s+std_srvs\s+sensor_msgs\s*\)",
                      r"target_link_libraries(\1 rclcpp::rclcpp ${std_srvs_TARGETS} ${sensor_msgs_TARGETS})",
                      common(text))
    edit("sllidar_ros2/CMakeLists.txt", driver)

if untouched("rf2o_laser_odometry"):
    def odometry(text):
        text = common(text)
        text = re.sub(r"find_package\((?:Boost|eigen3_cmake_module) REQUIRED\)\n", "", text)
        text = text.replace("  ${Boost_INCLUDE_DIRS}\n", "")
        text = re.sub(r"set\(DEPENDENCIES.*?\)", """set(DEPENDENCIES
  rclcpp::rclcpp
  tf2::tf2
  tf2_ros::tf2_ros
  tf2_geometry_msgs::tf2_geometry_msgs
  ${std_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  Eigen3::Eigen
)""", text, count=1, flags=re.S)
        return text.replace("ament_target_dependencies(", "target_link_libraries(")
    edit("rf2o_laser_odometry/CMakeLists.txt", odometry)
    # these need ROS 1 or aren't used
    edit("rf2o_laser_odometry/package.xml",
         lambda t: re.sub(r" *<\w+>(?:cmake_modules|eigen3_cmake_module)</\w+>\n", "", t))
    # the old .h files are gone in Lyrical
    edit("rf2o_laser_odometry/include/rf2o_laser_odometry/CLaserOdometry2DNode.hpp",
         lambda t: re.sub(r"(#include <tf2(?:_ros)?/[\w/]+)\.h>", r"\1.hpp>", t))
EOF

say "Building (about a minute)..."
source "$ROS"
cd "$WS"
colcon build --packages-select sllidar_ros2 rf2o_laser_odometry --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS=-w
source install/setup.bash
for p in sllidar_ros2 rf2o_laser_odometry; do ros2 pkg prefix "$p" >/dev/null; done

# start_everything.sh uses this view when lidar_stable.rviz is missing
if [[ ! -f "$HOME/lidar_fusion.rviz" ]]; then
  cat > "$HOME/lidar_fusion.rviz" << 'EOF'
Panels:
  - Class: rviz_common/Displays
    Name: Displays
  - Class: rviz_common/Views
    Name: Views
Visualization Manager:
  Class: ""
  Displays:
    - Class: rviz_default_plugins/Map
      Name: Corrected map
      Enabled: true
      Value: true
      Alpha: 0.8
      Color Scheme: map
      Draw Behind: true
      Topic:
        Value: /corrected_map
        Depth: 1
        Durability Policy: Transient Local
        History Policy: Keep Last
        Reliability Policy: Reliable
      Update Topic:
        Value: /corrected_map_updates
        Depth: 5
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Reliable
    - Class: rviz_default_plugins/LaserScan
      Name: Laser
      Enabled: true
      Value: true
      Style: Flat Squares
      Size (m): 0.04
      Color Transformer: FlatColor
      Color: 255; 40; 40
      Topic:
        Value: /scan
        Depth: 5
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Best Effort
    - Class: rviz_default_plugins/TF
      Name: Robot position
      Enabled: true
      Value: true
      Marker Scale: 0.7
  Global Options:
    Background Color: 48; 48; 48
    Fixed Frame: map
    Frame Rate: 30
  Tools:
    - Class: rviz_default_plugins/MoveCamera
  Views:
    Current:
      Class: rviz_default_plugins/TopDownOrtho
      Name: Current View
      Scale: 80
      X: 0
      Y: 0
      Angle: 0
Window Geometry:
  Width: 1200
  Height: 800
EOF
fi

if ! id -nG "$USER" | grep -qw dialout; then
  say "Letting you use the LiDAR's USB port..."
  [[ -n "$SKIP_INSTALL" ]] || sudo usermod -aG dialout "$USER"
  echo "RESTART THE PC once before you start the LiDAR."
fi
say "ALL DONE. The LiDAR packages are ready."
