@echo off

REM 进入项目目录
cd /d "%~dp0.."

REM 删除已存在的容器
docker rm -f ground_robot_planner_dev

REM 启动容器
docker run -itd ^
  -v "%cd%":/workspace ^
  -v /dev/shm:/dev/shm ^
  -v C:\Users\%USERNAME%\projects\GroundRobotPlanner_ros2:/projects ^
  -p 6080:80 ^
  --privileged ^
  --name ground_robot_planner_dev ^
  ground_robot_planner_dev

REM 进入容器
docker exec -it ground_robot_planner_dev /bin/bash

pause