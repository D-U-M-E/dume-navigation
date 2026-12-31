#!/usr/bin/env bash
# Closes every mapping program that's still running. Doesn't touch the cameras or the voice.
names='start_with_imu\.sh|start_everything\.sh|start_slam\.sh|imu_node\.py|map_fusion[_a-z0-9]*\.py|sllidar_node|sllidar_a1_launch|rf2o_laser_odometry_node|slam_toolbox|nav2_costmap_2d|static_transform_publisher.*laser|rviz2'
left() { pgrep -u "$UID" -f "$names" | grep -vx "$$"; }
for signal in INT TERM KILL; do
  pids=$(left) || break
  kill -"$signal" $pids 2>/dev/null
  for _ in 1 2 3 4 5 6 7 8; do left >/dev/null || break; sleep 1; done
done
if [[ -r /opt/ros/lyrical/setup.bash ]]; then source /opt/ros/lyrical/setup.bash; ros2 daemon stop >/dev/null 2>&1; fi
if left >/dev/null; then echo "Still running:"; ps -o pid,args -p "$(left | paste -sd,)"; else echo "All mapping programs are closed."; fi
