#!/bin/bash

cd /home/unitree
echo "Recording logs..."
pkill -f "bag record"
echo "Recording logs..."
#ros2 bag record /camera/infra1/image_rect_raw /camera/infra2/image_rect_raw /dm_unitree/robot_odom_utm /dm_unitree/robot_odom /camera/depth/image_rect_raw  /control_points /cloud_global_path /inflated_grid_map /camera/color/image_raw /dm_test/odom /dm_unitree/enu_pose /dm/vlp_ecef /dm_unitree/vlp_accepted_or_rejected
#ros2 bag record /dm_unitree/robot_odom_utm /camera/depth/image_rect_raw /camera/color/image_raw /dm_test/odom /dm_unitree/enu_pose /dm/vlp_ecef /dm_unitree/vlp_accepted_or_rejected
ros2 bag record /inflated_grid_map_filtered  /control_points_filtered /cloud_global_path /camera/depth/image_rect_raw /camera/infra1/image_rect_raw /dm_unitree/offset /dm_unitree/robot_odom /dm_unitree/robot_offset
echo "Recording logs..."
