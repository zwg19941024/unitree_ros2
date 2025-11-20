# DWA (Dynamic Window Approach) 算法

## 概述

DWA（动态窗口法）是一种局部路径规划算法，用于在动态环境中为移动机器人生成安全、平滑的控制指令。

## 算法特点

- **实时性**：算法计算速度快，适合实时控制
- **安全性**：考虑障碍物约束，确保机器人不会碰撞
- **平滑性**：生成平滑的控制指令，避免急转弯
- **目标导向**：朝向目标点运动，同时避开障碍物

## 核心组件

### 1. 动态窗口计算
根据机器人当前状态和动力学约束，计算可行的速度范围：
- 基本约束：最大/最小线速度和角速度
- 加速度约束：考虑加速度限制
- 安全约束：避免碰撞

### 2. 轨迹生成
在动态窗口内采样速度组合，生成预测轨迹：
- 使用简单的运动学模型
- 预测时间窗口内的轨迹
- 考虑机器人的运动学约束

### 3. 代价函数评估
使用多目标优化，平衡不同目标：

#### heading_cost（朝向代价）
- 目标：让机器人朝向目标点
- 公式：`1 - angle_diff(θ_traj_end, θ_goal) / π`
- 权重：`heading_weight`

#### obstacle_cost（障碍物代价）
- 目标：避免碰撞障碍物
- 公式：`min_distance_to_obstacle(traj)`
- 权重：`obstacle_weight`

#### velocity_cost（速度代价）
- 目标：优化前进速度
- 公式：`v / max_v`
- 权重：`velocity_weight`

#### path_cost（路径代价）
- 目标：靠近全局路径
- 公式：`distance_to_global_path(traj.end)`
- 权重：`path_weight`

## 使用方法

### 1. 基本使用

```cpp
#include "dwa.h"

// 创建DWA对象
auto node = rclcpp::Node::make_shared("dwa_node");
auto dwa = std::make_shared<ground_robot_planner::DWA>(node);
dwa->init();

// 设置目标点
Eigen::Vector2d goal(10.0, 5.0);
dwa->setGoal(goal);

// 计算控制指令
RobotState current_state(0.0, 0.0, 0.0, 0.5, 0.0);
std::vector<Eigen::Vector2d> global_path;
std::vector<Eigen::Vector2d> obstacles;

ControlCommand cmd = dwa->computeControlCommand(
    current_state, global_path, obstacles);
```

### 2. 参数配置

在 `config/dwa_params.yaml` 中配置参数：

```yaml
dwa:
  max_v: 1.0              # 最大线速度
  max_omega: 1.0          # 最大角速度
  predict_time: 2.0       # 预测时间
  heading_weight: 1.0     # 朝向权重
  obstacle_weight: 10.0   # 障碍物权重
  # ... 更多参数
```

### 3. 启动测试

```bash
# 编译
colcon build --packages-select ground_robot_planner

# 运行DWA测试
ros2 launch ground_robot_planner dwa_test.launch.py

# 或者直接运行示例
ros2 run ground_robot_planner dwa_example
```

## 参数调优建议

### 1. 障碍物避让
- 如果机器人经常撞到障碍物：
  - 增加 `obstacle_weight`
  - 减小 `obstacle_threshold`
  - 增加 `predict_time`

### 2. 路径跟踪
- 如果机器人偏离全局路径：
  - 增加 `path_weight`
  - 调整 `heading_weight`

### 3. 运动平滑性
- 如果运动不够平滑：
  - 调整 `max_acc_v` 和 `max_acc_omega`
  - 减小速度采样步长
  - 增加 `predict_time`

### 4. 计算性能
- 如果计算时间太长：
  - 减少 `predict_time`
  - 增加速度采样步长
  - 减少障碍物点数量

## 集成到现有系统

### 1. 在 NavigationManager 中使用

```cpp
// 在 navigation_manager.h 中添加
#include "dwa.h"
std::shared_ptr<DWA> dwa_planner_;

// 在 navigation_manager.cpp 中初始化
dwa_planner_ = std::make_shared<DWA>(node_);
dwa_planner_->init();
```

### 2. 替换现有路径跟踪

```cpp
// 使用DWA替代简单的路径跟踪
ControlCommand cmd = dwa_planner_->computeControlCommand(
    current_robot_state, global_path, obstacles);
```

## 算法优势

1. **实时性**：计算速度快，适合实时控制
2. **安全性**：考虑障碍物约束，避免碰撞
3. **平滑性**：生成平滑的控制指令
4. **灵活性**：可以调整权重来平衡不同目标
5. **鲁棒性**：对动态环境有良好的适应性

## 注意事项

1. **参数调优**：需要根据具体机器人调整参数
2. **计算负载**：采样数量影响计算时间
3. **局部最优**：可能陷入局部最优解
4. **动态环境**：需要实时更新障碍物信息

## 扩展功能

- 可以添加更多代价函数（如平滑性代价）
- 可以优化采样策略
- 可以添加预测障碍物运动
- 可以结合全局规划器使用
