@echo off

REM 进入项目目录
cd /d "%~dp0.."

echo %cd%

REM 构建开发镜像
docker build -t ground_robot_planner_dev -f artifacts/docker/dev.Dockerfile .

pause