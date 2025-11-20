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
pkill -f "dm_pose_"
pkill -f "control_ai.py"
pkill -f "control.py"
pkill -f "test_controller_without_rviz.py"
pkill -f "test_controller_without_rviz_test.py"
pkill -f "test_controller_without_rviz_test_sg.py"
pkill -f "global_planner"
pkill -f "robot_sync"
pkill -f "rs_d435"


# 全局地图
#python3 src/ground_robot_planner/tools/python/global_planner.py --robot-id dbfef1aa0b064bcf9d30ec3ad0886edb --pgm-name src/ground_robot_planner/tools/python/generate_png_from_plys/programs/jmw17.pgm --resolution 0.5 > /tmp/global_path.txt 2>&1 &
#sleep 5

#python3 src/ground_robot_planner/tools/python/dm_pose_generate_unitree.py &
#python3 src/ground_robot_planner/tools/python/dm_pose_generate_sg.py &
#python3 src/ground_robot_planner/tools/python/dm_pose_generate.py --robot-id dbfef1aa0b064bcf9d30ec3ad0886edb &

python3 src/ground_robot_planner/tools/python/control_ai.py  > /tmp/control_ai.txt 2>&1 & 

source install/setup.bash
ros2 run ground_robot_planner rs_d435_node > /tmp/realsense.txt  2>&1 &
ros2 launch ground_robot_planner test_controller_without_rviz_test_sg.py  > /tmp/controller.txt 2>&1 &

python3 src/ground_robot_planner/tools/python/global_planner.py --robot-id dbfef1aa0b064bcf9d30ec3ad0886edb --pgm-name src/ground_robot_planner/tools/python/generate_png_from_plys/programs/SG.pgm --resolution 0.5 > /tmp/global_path.txt 2>&1 &
sleep 5

python3 src/ground_robot_planner/tools/python/dm_pose_generate.py --robot-id dbfef1aa0b064bcf9d30ec3ad0886edb --cloud-global-path-topic dog_global_path_sg --goal-topic dog_goal_sg > /tmp/dm_pose.txt 2>&1 &

sleep 5

python3 src/ground_robot_planner/tools/python/robot_sync.py --robot-id dbfef1aa0b064bcf9d30ec3ad0886edb   > /tmp/robot_sync.txt 2>&1 &
