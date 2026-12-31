# dume-navigation
With the help of the Lidar and sensors on D.U.M.E, we can create a simulated area map of the environment and using Nav2 and Rviz 2 in Linux Ubuntu's ROS 2, we can pathfind D.U.M.E around walls, people and obstacles to reach its destination 

# D.U.M.E. mapping

The spatial memory of D.U.M.E., a power wheelchair we're turning into a self-driving robot.
This part uses a 360-degree LiDAR to map its surroundings, estimate where it is and keep track of obstacles as they move around.
It sends everything to the rest of the robot through ROS 2.

<img width="808" height="576" alt="simulation" src="https://github.com/user-attachments/assets/81de80d4-1a38-40c1-be0b-a293dfa9ec90" />


*The robot builds a map of its surroundings as it moves. Black represents obstacles, white represents free space and grey represents unexplored areas. Simulation for now.*

## What it does

- **Maps its surroundings** using a 360-degree laser scanner
- **Tracks its movement** by comparing consecutive laser scans, without needing wheel encoders or an IMU
- **Remembers previously explored areas** even when they're outside the LiDAR's current field of view
- **Removes ghost walls** when previously detected objects are moved somewhere else
- **Reduces wall jitter** and duplicate outlines caused by small differences between sensor measurements and the map
- **Detects its USB port automatically** when a single USB serial device is connected

## The hardware
/
<img width="2160" height="2880" alt="setup1" src="https://github.com/user-attachments/assets/88cb2647-6939-4614-8337-c877afb600cc" />
<img width="2880" height="2160" alt="setup2" src="https://github.com/user-attachments/assets/0036ab6f-7bee-4d48-9153-06245333bceb" />


We're using an RPLIDAR A1M8 connected to a laptop through USB.

The LiDAR spins continuously, measuring the distance between itself and surrounding objects at different angles. These measurements are used to build a two-dimensional representation of the environment.

## How it works

| Component | What it does |
|---|---|
| SLLIDAR ROS 2 | Reads measurements from the physical LiDAR |
| RF2O | Estimates position and rotation by comparing consecutive scans |
| SLAM Toolbox | Builds a map and estimates the robot's location within it |
| Nav2 Costmap | Keeps track of nearby obstacles and recently observed free space |
| Map Fusion | Combines historical and live measurements to correct the map |
| RViz2 | Displays everything in real time |

The system uses four coordinate frames:

```text
map
 └── odom
      └── base_footprint
           └── laser
```

- **`map`** represents the environment.
- **`odom`** provides a continuous reference for movement.
- **`base_footprint`** represents the robot's position and orientation on the ground.
- **`laser`** represents the LiDAR's mounting position.

## Removing ghost walls

One of the problems we ran into was that objects could become part of the map even after they had been moved.

For example, if a chair stays in the same place for long enough, SLAM Toolbox can interpret it as a permanent obstacle. If someone moves the chair while the robot is in another room, its previous location may remain occupied on the map.

To address this, we developed a Python map fusion node using NumPy, ROS 2 and TF2.

<img width="1486" height="1058" alt="mapped_room" src="https://github.com/user-attachments/assets/e5b81316-233c-42c0-a48e-8645a40841d8" />


The algorithm:

1. Reads the historical map, live costmap and LiDAR measurements.
2. Transforms their coordinates into compatible reference frames.
3. Identifies occupied cells that recent measurements suggest are empty.
4. Checks whether laser beams actually travel through those cells.
5. Requires repeated observations spanning at least one second before clearing them.
6. Remembers confirmed corrections during the mapping session.

An obstacle isn't removed simply because the robot can no longer see it. The robot has to observe that its previous location is now free.

If the obstacle returns, new measurements can restore its occupancy.

## What it sends

| Topic | Message type | What it contains |
|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | Raw laser distances and angles |
| `/odom` | `nav_msgs/Odometry` | Estimated position, orientation and velocity |
| `/map` | `nav_msgs/OccupancyGrid` | Original SLAM map |
| `/costmap` | `nav_msgs/OccupancyGrid` | Nearby obstacles and free space |
| `/corrected_map` | `nav_msgs/OccupancyGrid` | Stabilized map with confirmed corrections |
| `/fusion_live` | `nav_msgs/OccupancyGrid` | Combined map with live Nav2 obstacles |
| `/tf` | `tf2_msgs/TFMessage` | Dynamic coordinate transformations |
| `/tf_static` | `tf2_msgs/TFMessage` | Fixed coordinate transformations |

The occupancy grids represent the environment as a flattened two-dimensional array.

| Value | Meaning |
|---|---|
| `-1` | Unknown space |
| `0` | Free space |
| `1–99` | Intermediate occupancy or cost values |
| `100` | Occupied space |

Distances are measured in metres and angles in radians.

## Set it up

You need Ubuntu 26.04, ROS 2 Lyrical, an RPLIDAR A1M8 and a USB connection.

Install the required packages:

```bash
sudo apt update

sudo apt install -y \
    python3-numpy \
    python3-colcon-common-extensions \
    python3-rosdep \
    ros-lyrical-slam-toolbox \
    ros-lyrical-nav2-costmap-2d \
    ros-lyrical-rviz2 \
    ros-lyrical-tf2-ros \
    ros-lyrical-tf2-ros-py \
    libeigen3-dev \
    libboost-dev
```

Give your user access to USB serial devices:

```bash
sudo usermod -aG dialout "$USER"
```

Log out and back in for the permission change to take effect.

### LiDAR driver and odometry

The startup script expects a ROS 2 workspace at `~/ros2_ws` containing the following packages:

- [SLLIDAR ROS 2](https://github.com/Slamtec/sllidar_ros2)
- [RF2O Laser Odometry](https://github.com/MAPIRlab/rf2o_laser_odometry)

The upstream ROS 2 version of RF2O required modifications to its CMake configuration, package dependencies and TF2 headers to compile on our Lyrical installation.

Make sure both packages are built before continuing.

```bash
source /opt/ros/lyrical/setup.bash
source ~/ros2_ws/install/setup.bash

ros2 pkg list | grep -E 'sllidar|rf2o'
```

You should see:

```text
rf2o_laser_odometry
sllidar_ros2
```

### Mapping configuration

Place this repository in `~/Coding/DUME`, then run:

```bash
cd ~/Coding/DUME

bash setup_lidar.sh
```

It installs the ROS packages, builds the LiDAR and RF2O code for Lyrical, and checks everything. It asks for your password because it installs packages.

## Run it

Connect the LiDAR and run:

```bash
~/Coding/DUME/start_everything.sh
```

The startup script automatically launches the LiDAR driver, coordinate transforms, RF2O, SLAM Toolbox, Nav2, map fusion and RViz.

It waits for each required topic to publish data before starting the next component.

Press `Ctrl + C` to stop everything.

If multiple USB serial devices are connected, specify the LiDAR's port manually:

```bash
~/Coding/DUME/start_everything.sh /dev/ttyUSB0
```

To create a shorter command:

```bash
echo 'alias lidar="bash ~/Coding/DUME/start_everything.sh"' >> ~/.bashrc
source ~/.bashrc
```

You can now start everything by typing:

```bash
lidar
```

## View the map

RViz opens automatically with the saved configuration.

Set the fixed frame to `map` and select the display you want to inspect.

| Display | What it shows |
|---|---|
| `/corrected_map` | Stabilized environmental map |
| `/fusion_live` | Combined map with live obstacle measurements |
| `/map` | Original SLAM Toolbox output |
| `/costmap` | Local Nav2 obstacle data |
| `/scan` | Raw LiDAR measurements |

Enable one map display at a time when comparing them. Overlapping displays can make walls appear thicker than they actually are.

## Check that everything works

Open another terminal:

```bash
source /opt/ros/lyrical/setup.bash
source ~/ros2_ws/install/setup.bash
```

Check the LiDAR:

```bash
ros2 topic hz /scan
```

Check odometry:

```bash
ros2 topic hz /odom
```

Check the corrected map:

```bash
ros2 topic hz /corrected_map
```

Check the robot's estimated position and rotation:

```bash
ros2 run tf2_ros tf2_echo odom base_footprint
```

You can also run the map fusion algorithm's offline tests without connecting the LiDAR:

```bash
python3 ~/Coding/DUME/map_fusion_v3.py --self-test
```

## Files

| File | What it does |
|---|---|
| `start_everything.sh` | Starts and stops the entire mapping system |
| `setup_lidar.sh` | Installs and builds everything once |
| `start_with_imu.sh` | The same as `start_everything.sh`, but with the IMU. The map freezes when the LiDAR tilts |
| `imu_node.py` | Straightens every scan with the gyroscope and works out where the LiDAR is |
| `dume_imu/` | The program for the ESP32 with the MPU-6050 |
| `slam_params_imu.yaml` | SLAM settings for the IMU version |
| `stop_mapping.sh` | Closes every mapping program that's still running |
| `map_fusion_v3.py` | Coordinate transformations, obstacle clearing, correction memory and wall stabilization |
| `map_fusion_1s.py` | Older version. Nothing uses it anymore |
| `slam_params.yaml` | SLAM Toolbox mapping configuration |
| `costmap_params.yaml` | Nav2 obstacle detection and clearing configuration |
| `lidar_stable.rviz` | Saved RViz visualization settings |

## Not done yet

- The LiDAR only scans a single horizontal plane. Without the IMU, tilting it distorts the map.
- Position estimates can drift over time, especially during rapid movement or in areas with few recognizable features.
- Map corrections are currently stored in memory and are lost when the fusion node restarts.
- Large changes in SLAM alignment can invalidate previous corrections.
- The stabilization algorithm can suppress small obstacles near existing walls in the corrected display.
- The mapping system doesn't know what individual objects are. That's where the camera and perception system come in.
- Rooms still need to be identified and associated with locations on the map.
- The corrected map needs further testing on the physical wheelchair.
- The RF2O compatibility changes still need to be packaged for easier installation.

## Before anything uses this to drive

- `/localization_health` says if the position can be trusted. The other topics can look fine while it's lost.
- `/corrected_map` is only for looking at. It hides things 5 to 15 cm from a wall, so never plan with it.
- A big position error (25 cm, or 8 degrees) can erase real walls from `/corrected_map`. So can glass.
- A chair closer than 25 cm to a wall can stay on the map after it's moved.
- `robot_radius: 0.15` isn't the size of the wheelchair. Somebody has to measure it.

Tests: `python3 -m pytest -q tests` needs only numpy and pytest.

## Safety

This system doesn't drive the wheelchair. It provides spatial information for the rest of the robot.

A two-dimensional LiDAR can miss stairs, drop-offs, glass, low obstacles and objects above its scanning plane.

The corrected map is experimental and must never be the only source of collision avoidance. Missing or outdated sensor data should never be interpreted as clear space.

The robot needs independent obstacle detection, a physical emergency stop and a way to immediately disable the motors.

## Built with

- [ROS 2](https://ros.org/)
- [SLLIDAR ROS 2](https://github.com/Slamtec/sllidar_ros2)
- [RF2O Laser Odometry](https://github.com/MAPIRlab/rf2o_laser_odometry)
- [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox)
- [Nav2](https://github.com/ros-navigation/navigation2)
- [NumPy](https://numpy.org/)
- [RViz](https://github.com/ros2/rviz)
