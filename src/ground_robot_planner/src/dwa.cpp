#include "dwa.h"
#include <algorithm>
#include <limits>

namespace ground_robot_planner
{

DWA::DWA(rclcpp::Node::SharedPtr node)
    : node_(node), logger_(node_->get_logger())
{
    // 初始化目标点为原点
    goal_ = Eigen::Vector2d(0.0, 0.0);
}

void DWA::init()
{
    RCLCPP_INFO(logger_, "初始化DWA算法...");
    
    // 从参数服务器获取参数
    params_.max_v = node_->declare_parameter("dwa.max_v", 1.0);
    params_.min_v = node_->declare_parameter("dwa.min_v", -0.5);
    params_.max_omega = node_->declare_parameter("dwa.max_omega", 1.0);
    params_.min_omega = node_->declare_parameter("dwa.min_omega", -1.0);
    params_.max_acc_v = node_->declare_parameter("dwa.max_acc_v", 0.5);
    params_.max_acc_omega = node_->declare_parameter("dwa.max_acc_omega", 1.0);
    params_.predict_time = node_->declare_parameter("dwa.predict_time", 2.0);
    params_.dt = node_->declare_parameter("dwa.dt", 0.1);
    params_.heading_weight = node_->declare_parameter("dwa.heading_weight", 1.0);
    params_.obstacle_weight = node_->declare_parameter("dwa.obstacle_weight", 10.0);
    params_.velocity_weight = node_->declare_parameter("dwa.velocity_weight", 1.0);
    params_.path_weight = node_->declare_parameter("dwa.path_weight", 1.0);
    params_.obstacle_threshold = node_->declare_parameter("dwa.obstacle_threshold", 0.3);
    
    RCLCPP_INFO(logger_, "DWA参数设置完成:");
    RCLCPP_INFO(logger_, "  最大线速度: %.2f m/s", params_.max_v);
    RCLCPP_INFO(logger_, "  最大角速度: %.2f rad/s", params_.max_omega);
    RCLCPP_INFO(logger_, "  预测时间: %.2f s", params_.predict_time);
    RCLCPP_INFO(logger_, "  障碍物阈值: %.2f m", params_.obstacle_threshold);
}

void DWA::setParams(const DWAParams& params)
{
    params_ = params;
    RCLCPP_INFO(logger_, "DWA参数已更新");
}

ControlCommand DWA::computeControlCommand(
    const RobotState& current_state,
    const std::vector<Eigen::Vector2d>& global_path,
    const std::vector<Eigen::Vector2d>& obstacles)
{
    // 计算动态窗口
    auto dynamic_window = calculateDynamicWindow(current_state);
    double v_min = dynamic_window[0];
    double v_max = dynamic_window[1];
    double omega_min = dynamic_window[2];
    double omega_max = dynamic_window[3];
    
    // 生成候选轨迹并评估
    Trajectory best_trajectory;
    ControlCommand best_command;
    double best_cost = std::numeric_limits<double>::max();
    
    // 速度采样
    double v_step = (v_max - v_min) / 20.0;  // 20个速度采样点
    double omega_step = (omega_max - omega_min) / 20.0;  // 20个角速度采样点
    
    for (double v = v_min; v <= v_max; v += v_step)
    {
        for (double omega = omega_min; omega <= omega_max; omega += omega_step)
        {
            // 生成轨迹
            Trajectory traj = generateTrajectory(current_state, v, omega);
            
            // 计算轨迹代价
            double cost = calculateTrajectoryCost(traj, global_path, obstacles);
            
            // 更新最优轨迹
            if (cost < best_cost)
            {
                best_cost = cost;
                best_trajectory = traj;
                best_command = ControlCommand(v, omega);
            }
        }
    }
    
    RCLCPP_DEBUG(logger_, "最优控制指令: v=%.2f, omega=%.2f, 代价=%.2f", 
                 best_command.v, best_command.omega, best_cost);
    
    return best_command;
}

void DWA::setGoal(const Eigen::Vector2d& goal)
{
    goal_ = goal;
    RCLCPP_INFO(logger_, "设置目标点: (%.2f, %.2f)", goal_.x(), goal_.y());
}

bool DWA::isGoalReached(const RobotState& current_state, double goal_tolerance) const
{
    double dist = (Eigen::Vector2d(current_state.x, current_state.y) - goal_).norm();
    return dist < goal_tolerance;
}

std::vector<double> DWA::calculateDynamicWindow(const RobotState& current_state)
{
    // 基本约束
    double v_min = std::max(params_.min_v, current_state.v - params_.max_acc_v * params_.dt);
    double v_max = std::min(params_.max_v, current_state.v + params_.max_acc_v * params_.dt);
    double omega_min = std::max(params_.min_omega, current_state.omega - params_.max_acc_omega * params_.dt);
    double omega_max = std::min(params_.max_omega, current_state.omega + params_.max_acc_omega * params_.dt);
    
    return {v_min, v_max, omega_min, omega_max};
}

Trajectory DWA::generateTrajectory(const RobotState& current_state, double v, double omega)
{
    Trajectory traj;
    
    // 初始状态
    double x = current_state.x;
    double y = current_state.y;
    double theta = current_state.theta;
    
    // 预测时间步数
    int steps = static_cast<int>(params_.predict_time / params_.dt);
    
    for (int i = 0; i <= steps; ++i)
    {
        double time = i * params_.dt;
        
        // 添加轨迹点
        traj.points.emplace_back(x, y, theta, v, omega, time);
        
        // 更新状态（简单的运动学模型）
        x += v * std::cos(theta) * params_.dt;
        y += v * std::sin(theta) * params_.dt;
        theta += omega * params_.dt;
        theta = normalizeAngle(theta);
    }
    
    return traj;
}

double DWA::calculateTrajectoryCost(
    const Trajectory& traj,
    const std::vector<Eigen::Vector2d>& global_path,
    const std::vector<Eigen::Vector2d>& obstacles)
{
    double heading_cost = calculateHeadingCost(traj);
    double obstacle_cost = calculateObstacleCost(traj, obstacles);
    double velocity_cost = calculateVelocityCost(traj);
    double path_cost = calculatePathCost(traj, global_path);
    
    double total_cost = params_.heading_weight * heading_cost +
                       params_.obstacle_weight * obstacle_cost +
                       params_.velocity_weight * velocity_cost +
                       params_.path_weight * path_cost;
    
    return total_cost;
}

double DWA::calculateHeadingCost(const Trajectory& traj)
{
    if (traj.points.empty())
        return 0.0;
    
    // 获取轨迹终点
    const auto& end_point = traj.points.back();
    
    // 计算朝向目标的角度
    double goal_angle = std::atan2(goal_.y() - end_point.y, goal_.x() - end_point.x);
    
    // 计算角度差
    double angle_diff = std::abs(angleDiff(end_point.theta, goal_angle));
    
    // 朝向代价：越接近目标方向得分越高
    return 1.0 - angle_diff / M_PI;
}

double DWA::calculateObstacleCost(const Trajectory& traj, const std::vector<Eigen::Vector2d>& obstacles)
{
    if (obstacles.empty())
        return 0.0;
    
    double min_distance = std::numeric_limits<double>::max();
    
    // 检查轨迹上每个点与障碍物的距离
    for (const auto& point : traj.points)
    {
        Eigen::Vector2d traj_point(point.x, point.y);
        
        for (const auto& obstacle : obstacles)
        {
            double dist = distance(traj_point, obstacle);
            min_distance = std::min(min_distance, dist);
        }
    }
    
    // 如果距离障碍物太近，返回很大的代价
    if (min_distance < params_.obstacle_threshold)
    {
        return 1000.0;  // 很大的代价
    }
    
    // 距离障碍物越近，代价越大
    return 1.0 / (min_distance + 0.1);
}

double DWA::calculateVelocityCost(const Trajectory& traj)
{
    if (traj.points.empty())
        return 0.0;
    
    // 优化前进速度：速度越接近最大速度越好
    double avg_velocity = 0.0;
    for (const auto& point : traj.points)
    {
        avg_velocity += point.v;
    }
    avg_velocity /= traj.points.size();
    
    return avg_velocity / params_.max_v;
}

double DWA::calculatePathCost(const Trajectory& traj, const std::vector<Eigen::Vector2d>& global_path)
{
    if (global_path.empty() || traj.points.empty())
        return 0.0;
    
    // 找到轨迹终点
    const auto& end_point = traj.points.back();
    Eigen::Vector2d traj_end(end_point.x, end_point.y);
    
    // 找到全局路径上最近的点
    double min_distance = std::numeric_limits<double>::max();
    for (const auto& path_point : global_path)
    {
        double dist = distance(traj_end, path_point);
        min_distance = std::min(min_distance, dist);
    }
    
    // 距离全局路径越近越好
    return min_distance;
}

double DWA::distance(const Eigen::Vector2d& p1, const Eigen::Vector2d& p2)
{
    return (p1 - p2).norm();
}

double DWA::angleDiff(double angle1, double angle2)
{
    double diff = angle1 - angle2;
    return normalizeAngle(diff);
}

double DWA::normalizeAngle(double angle)
{
    while (angle > M_PI)
        angle -= 2.0 * M_PI;
    while (angle < -M_PI)
        angle += 2.0 * M_PI;
    return angle;
}

int DWA::findClosestPointToGoal(const Trajectory& traj, const Eigen::Vector2d& goal)
{
    if (traj.points.empty())
        return -1;
    
    int closest_idx = 0;
    double min_distance = std::numeric_limits<double>::max();
    
    for (size_t i = 0; i < traj.points.size(); ++i)
    {
        Eigen::Vector2d point(traj.points[i].x, traj.points[i].y);
        double dist = distance(point, goal);
        if (dist < min_distance)
        {
            min_distance = dist;
            closest_idx = i;
        }
    }
    
    return closest_idx;
}

} // namespace ground_robot_planner
