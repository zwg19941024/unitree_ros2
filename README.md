# 地面机器人导航系统

## 1 系统概述

这是一个用于驱动地面机器人的规划和导航系统，基于ego planner，环境ROS2开发。该系统实现了从目标点设置、路径规划到路径跟踪的完整导航功能，能够处理动态障碍物避障和紧急停止等情况。

## 1.2 系统架构

该系统由以下几个核心组件组成：

### 1.1.1 控制器 (Controller)

控制器是系统的中央协调模块，它管理整个导航过程的状态转换。主要状态包括：

- **WAITING_TARGET**: 等待用户设置导航目标
- **PLANNING**: 规划从当前位置到目标点的路径
- **FOLLOWING**: 跟踪规划好的路径
- **REPLANNING**: 当检测到原路径不可行时重新规划
- **EMERGENCY_STOP**: 检测到障碍物时紧急停止

控制器以10Hz的频率运行，通过状态机模式处理不同状态下的行为。

### 1.1.2. 路径规划器 (AStarPlanner)

- 使用改进的A*算法进行路径规划
- 实现了基于栅格地图的障碍物检测
- 支持路径平滑处理和控制点生成

### 1.1.3. 路径跟踪器 (PathFollower)

- 实现差分驱动机器人的路径跟踪
- 使用纯跟踪(Pure Pursuit)算法计算前视点
- 针对差分驱动机器人进行了特别优化：
  - 限制最大线速度为0.8米/秒
  - 限制最大角速度为±0.3弧度/秒
  - 无法横向移动，仅可前进和旋转

### 1.1.4. 栅格地图 (GridMap)

- 维护环境的三维栅格表示
- 支持从深度相机数据更新地图
- 提供障碍物检测和投影功能

### 1.1.5. 模拟工具

- 提供假机器人实现，用于无硬件测试
- 支持模拟深度图生成，每5秒在随机数据和全零数据之间切换

## 2 工作原理

大量模仿和参考了[ego planner](https://github.com/ZJU-FAST-Lab/ego-planner)

### 路径规划算法

系统使用改进的A*算法进行路径规划，特点包括：

1. 改进的启发式函数，考虑障碍物密度
2. 规划后进行路径平滑处理，使路径更连续
3. 基于平滑路径生成控制点，用于路径跟踪

### 路径跟踪控制

对于差分驱动机器人的路径跟踪控制策略：

1. 计算前视点(Lookahead Point)，作为机器人的即时目标
2. 根据偏航角误差决定控制策略：
   - 偏航误差大于0.4弧度（约23度）时，停止前进，原地转向
   - 偏航误差小时，同时前进和转向，实现平滑跟踪
3. 靠近终点时逐渐减速
4. 限制线速度和角速度在安全范围内
    - xvel = 线速度（前进速度）
    - yvel = 0（暂时无差分驱动无横向移动）
    - rvel = 角速度（旋转速度）

### 紧急避障机制

系统实现了两级安全机制：

1. **紧急停止检测**：检测机器人前方特定距离内是否有障碍物
2. **路径重规划**：当检测到控制点上有障碍物时触发重新规划

## 部署测试过的环境

### 宇树机器狗 go2的环境下，还要安装以下：

- ROS2 Foxy
- Eigen3
- tf2
- 编译工具链(CMake, gcc14)
- 执行了 realsense run 的程序，有深度图，topic /depth/image_rect_raw
- odom 采用go2 自带的topic /utlidar/lidar，不然的话还需要安装 vins：https://deepmirror.sg.larksuite.com/wiki/GI2gwKievihmSaknYfWultfJsif?from=from_lark_index_search&ccm_open_type=from_lark_index_search

### 安装步骤


1. 克隆仓库：

```bash
git clone https://your-repository/ground_robot_planner.git
```

2. 安装依赖：
    - opencv～
    - unitresdk～
    - 。。。

4. 进入文件后编译：
```bash
colcon build
```

5. 设置环境：

```bash
source ~/robot_ws/install/setup.bash
```

## 测试方法

### 模拟一个机器人
```bash
cd src/ground_robot_planner/tools/python
python3 fake_robot.py 
```

### 静态地图
  - 创建
  ```
  cd  src/ground_robot_planner/tools/python
  python3 create_static_pgm.py
  ```

  - test_static_map_binary.pgm 保存在src/ground_robot_planner/tools/python 中了

  - 设置grid_map.cpp 中static_map_path_的值

### 从ply点云中创建静态图：
    ```
    python3 create_static_pgm_from_ply.py output.ply output.pgm --height=66.1 --resolution=0.1
    ```

### 启动导航系统：

```bash
ros2 launch ground_robot_planner test_controller.py
```

### 使用RViz可视化
在RViz中可以：
- 监控机器人位置和姿态
- 查看路径规划结果
- 观察局部地图更新
- 设置导航目标点


## 3 系统限制

1. 适用于差分驱动地面机器人
2. 线速度限制为0.8米/秒
3. 角速度限制为±0.3弧度/秒
4. 假设地面较为平整

## 4 测试视频

[观看模拟一个机器人测试视频](test_videos/test.mp4)

[观看模拟一个机器人 + 静态地图 测试视频](test_videos/test_static_map.mp4)

[观看宇树go2测试视频](test_videos/on_go2_test.mp4)

[观看从ply点云中创建静态图测试视频](test_videos/office_static_pgm_run.mp4)


