#!/bin/bash
# 获取当前脚本的绝对路径
SCRIPT_PATH="$(readlink -f "$0")"
# 获取脚本所在目录
SCRIPT_DIR="$(dirname "$SCRIPT_PATH")"
# 输出路径信息
echo "当前脚本路径: $SCRIPT_PATH"
echo "脚本所在目录: $SCRIPT_DIR"
cd $SCRIPT_DIR/..

source /opt/ros/foxy/setup.bash
#ros2 run realsense2_camera realsense2_camera_node &

# 查找并终止dm_pose_generate_suanli.py 和 control.py 进程
pkill -f "dm_pose_generate_suanli.py"
pkill -f "dm_pose_generate_unitree.py"
pkill -f "dm_pose_generate_b2.py"
pkill -f "dm_pose_generate"
pkill -f "control_ai_b2.py"
pkill -f "control.py"
pkill -f "test_controller_without_rviz_b2.py"
pkill -f "global_planner"

source install/setup.bash
ros2 launch ground_robot_planner test_controller_without_rviz_b2.py > /tmp/controller.txt 2>&1 &

python3 src/ground_robot_planner/tools/python/global_planner.py --robot-id 019738a3-18db-7141-9610-5c3ae1cc2a67 --pgm-name src/ground_robot_planner/tools/python/generate_png_from_plys/programs/z_map.pgm --resolution 0.5 > /tmp/global_path.txt 2>&1 &
sleep 5

python3 src/ground_robot_planner/tools/python/dm_pose_generate.py --robot-id 019738a3-18db-7141-9610-5c3ae1cc2a67 --static-dir /home/dm/yishang/GroundRobotPlanner_ros2 > /tmp/dm_pose.txt 2>&1 &

python3 src/ground_robot_planner/tools/python/control_ai_b2.py > /tmp/control_ai.txt 2>&1 &

# source install/setup.bash
# ros2 launch ground_robot_planner test_controller_without_rviz_b2.py

