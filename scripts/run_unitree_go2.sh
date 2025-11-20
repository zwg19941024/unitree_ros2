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

# 查找并终止dm_pose_generate.py 和 control.py 进程
pkill -f "dm_pose_generate.py"
pkill -f "control.py"
pkill -f "test_controller.py"

python3 src/ground_robot_planner/tools/python/dm_pose_generate.py &

python3 src/ground_robot_planner/tools/python/control.py &

source install/setup.bash
ros2 launch ground_robot_planner test_controller.py