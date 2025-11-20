#!/bin/bash

# 进入项目目录
cd "$(dirname "$0")/.."

echo $(pwd)

# 构建开发镜像
docker build -t ground_robot_planner_dev -f artifacts/docker/dev.Dockerfile .


