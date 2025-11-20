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
pkill -f "fake_robot.py"
pkill -f "contorller"
pkill -f "rviz2"

source install/setup.bash
ros2 launch ground_robot_planner test_controller.py > 1.txt 2>&1 &

sleep 10

python3 src/ground_robot_planner/tools/python/fake_robot.py 

#source install/setup.bash
#ros2 launch ground_robot_planner test_controller.py
