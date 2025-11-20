#!/bin/bash

# 进入项目目录
cd "$(dirname "$0")/.."

docker rm -f ground_robot_planner_dev

docker run -itd \
  -v $(pwd):/workspace \
  -v /dev/shm:/dev/shm \
  -v /Users/fangxiaole/Downloads:/normal \
  -v /Users/fangxiaole/projects:/projects \
  -p 6080:80\
  --privileged \
  --name ground_robot_planner_dev \
  ground_robot_planner_dev

docker exec -it ground_robot_planner_dev /bin/bash
