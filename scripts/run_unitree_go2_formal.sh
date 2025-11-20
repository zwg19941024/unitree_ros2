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
pkill -f "dm_pose"
pkill -f "global_planner"
pkill -f "control_ai"
pkill -f "control.py"
pkill -f "test_controller_without_rviz.py"
pkill -f "test_controller_without_rviz"

source install/setup.bash
ros2 launch ground_robot_planner test_controller_without_rviz_test.py > /tmp/controller.txt 2>&1 &
#ros2 launch ground_robot_planner test_controller_without_rviz_suanli.py > /tmp/controller.txt 2>&1 &
python3 src/ground_robot_planner/tools/python/global_planner.py --robot-id 019714f5-a358-77b8-9369-3a463bd4c9ff --pgm-name src/ground_robot_planner/tools/python/generate_png_from_plys/programs/z_map.pgm --resolution 0.5 > /tmp/global_path.txt 2>&1 &
sleep 5
python3 src/ground_robot_planner/tools/python/dm_pose_generate.py --robot-id 019714f5-a358-77b8-9369-3a463bd4c9ff --ros-dir /home/unitree/ProjectsDM/GroundRobotPlanner_ros2  --static-dir /home/unitree/DogProjects/GroundRobotPlanner_ros2 > /tmp/dm_pose.txt 2>&1 &
sleep 3
python3 src/ground_robot_planner/tools/python/control_ai.py > /tmp/control_ai.txt 2>&1 &
#python3 src/ground_robot_planner/tools/python/dm_pose_generate.py --robot-id 019714f5-a358-77b8-9369-3a463bd4c9ff > /tmp/dm_pose.txt 2>&1 &
