// src/path_follower.cpp
#include "path_follower.h"
#include <cmath> // for hypot

namespace ground_robot_planner
{

    PathFollower::PathFollower()
        : Node("path_follower"), // ROS2 节点初始化
          lookahead_distance_(0.5),
          lookahead_distance_factor_(10.0),
          target_reached_threshold_(0.3),
          max_x_velocity_(1.5),
          max_angular_velocity_(1.0),
          max_replan_distance_(0.5),
          slowdown_distance_(0.5),
          min_linear_velocity_(0.1),
          current_target_idx_(0),
          reached_final_goal_(false),
          paused_(false)
    {
    }

    size_t PathFollower::getCurrentTargetIndex() const
    {
        return current_target_idx_;
    }

    void PathFollower::init()
    {
        // 从参数声明和获取
        this->declare_parameter("follower.lookahead_distance", 1.0);
        this->declare_parameter("follower.target_reached_threshold", 0.2);
        this->declare_parameter("follower.max_x_velocity", 1.0);
        this->declare_parameter("follower.max_y_velocity", 0.5);
        this->declare_parameter("follower.max_angular_velocity", 0.5);
        this->declare_parameter("follower.max_replan_distance", 0.5);
        this->declare_parameter("follower.slowdown_distance", 2.0);
        this->declare_parameter("follower.min_linear_velocity", 0.1);
        this->declare_parameter("follower.emergency_stop_distance", 0.05);
        this->declare_parameter("follower.lookahead_distance_factor", 10.0);

        // --- 新增参数 ---
        this->declare_parameter("follower.prediction_horizon_secs", 0.7);
        this->declare_parameter("follower.prediction_dt", 0.1);
        this->declare_parameter("follower.robot_radius", 0.25); // 与 A* 规划器参数匹配

        lookahead_distance_ = this->get_parameter("follower.lookahead_distance").as_double();
        target_reached_threshold_ = this->get_parameter("follower.target_reached_threshold").as_double();
        max_x_velocity_ = this->get_parameter("follower.max_x_velocity").as_double();
        max_y_velocity_ = this->get_parameter("follower.max_y_velocity").as_double();
        max_angular_velocity_ = this->get_parameter("follower.max_angular_velocity").as_double();
        max_replan_distance_ = this->get_parameter("follower.max_replan_distance").as_double();
        slowdown_distance_ = this->get_parameter("follower.slowdown_distance").as_double();
        min_linear_velocity_ = this->get_parameter("follower.min_linear_velocity").as_double();
        emergency_stop_distance_ = this->get_parameter("follower.emergency_stop_distance").as_double();
        lookahead_distance_factor_ = this->get_parameter("follower.lookahead_distance_factor").as_double();

        // --- 新增参数 ---
        prediction_horizon_secs_ = this->get_parameter("follower.prediction_horizon_secs").as_double();
        prediction_dt_ = this->get_parameter("follower.prediction_dt").as_double();
        robot_radius_ = this->get_parameter("follower.robot_radius").as_double();

        // collision_check_radius_cells_ 需要在 GridMap 设置后计算
        collision_check_radius_cells_ = 0; // 初始化

        // 创建发布器
        target_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("current_target", 1);
        lookahead_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("lookahead_point", 1);

        RCLCPP_INFO(this->get_logger(), "Path follower initialized with lookahead distance: %.2f m", lookahead_distance_);
        RCLCPP_INFO(this->get_logger(), "Max linear velocity: %.2f m/s, Max angular velocity: %.2f rad/s",
                    max_x_velocity_, max_angular_velocity_);
        RCLCPP_INFO(this->get_logger(), "Emergency stop distance: %.2f m", emergency_stop_distance_);        
    }

    void PathFollower::setPath(const std::vector<Eigen::Vector2d> &path)
    {
        std::lock_guard<std::mutex> lock(path_mutex_);

        path_ = path;
        current_target_idx_ = 0;
        reached_final_goal_ = false;

        RCLCPP_INFO(this->get_logger(), "New path set with %lu waypoints", path.size());
    }

    void PathFollower::reset()
    {
        std::lock_guard<std::mutex> lock(path_mutex_);
        
        if (path_.empty()) {
            return;
        }
        path_.clear();
        planner_->publishPath(path_, "global_planned_path");
        if (control_points_.empty()) {
            return;
        }
        control_points_ = planner_->generateControlPoints(path_);
        current_target_idx_ = 0;
        reached_final_goal_ = false;

        RCLCPP_INFO(this->get_logger(), "Path follower reset");
    }

    Eigen::Vector2d PathFollower::getCurrentVelocity()
    {
        return current_velocity_;
    }

    FollowState PathFollower::update(const Eigen::Vector3d &current_position,
                                     const Eigen::Quaterniond &current_orientation,
                                     geometry_msgs::msg::Twist &cmd_vel)
    {
        // --- 使用 path_ 和 control_points_ 进行检查 ---
        // 确保有有效的原始路径 *和* 控制点
        if (path_.empty() || control_points_.empty() || reached_final_goal_ || paused_)
        {
            cmd_vel.linear.x = 0.0;
            cmd_vel.linear.y = 0.0;
            cmd_vel.angular.z = 0.0;
            current_velocity_ = Eigen::Vector2d(cmd_vel.linear.x, cmd_vel.linear.y);
            return FollowState::GOAL_REACHED;
        }

        // 检查是否到达最终目标
        RCLCPP_INFO(this->get_logger(), "path_.back(): %f, %f", path_.back().x(), path_.back().y());
        RCLCPP_INFO(this->get_logger(), "current_position: %f, %f", current_position.x(), current_position.y());
        double distance_to_final = (Eigen::Vector2d(current_position.x(), current_position.y()) -
                                    path_.back()) // <-- 使用 path_.back()
                                       .norm();
        RCLCPP_INFO(this->get_logger(), "distance_to_final: %f", distance_to_final);
        RCLCPP_INFO(this->get_logger(), "target_reached_threshold_: %f", target_reached_threshold_);
        if (distance_to_final < target_reached_threshold_)
        {
            reached_final_goal_ = true;
            cmd_vel.linear.x = 0.0;
            cmd_vel.linear.y = 0.0;
            cmd_vel.angular.z = 0.0;
            current_velocity_ = Eigen::Vector2d(cmd_vel.linear.x, cmd_vel.linear.y);
            RCLCPP_INFO(this->get_logger(), "Final goal (from original path) reached!");
            return FollowState::GOAL_REACHED;
        }

        // 检查是否需要紧急制动
        if (checkEmergencyStop(current_position, current_orientation))
        {
            RCLCPP_WARN(this->get_logger(), "紧急制动");
            cmd_vel.linear.x = 0.0;
            cmd_vel.linear.y = 0.0;
            cmd_vel.angular.z = 0.0;
            current_velocity_ = Eigen::Vector2d(cmd_vel.linear.x, cmd_vel.linear.y);
            return FollowState::EMERGENCY_STOP;
        }

        // 更新当前目标控制点索引 以及是否偏离
        updateTargetIndex(current_position);

        lookahead_point_ = calculateLookaheadPoint(current_position);
        RCLCPP_INFO(this->get_logger(), "lookahead_point_: %f, %f", lookahead_point_.x(), lookahead_point_.y());

        // 计算速度 (基于 lookahead_point_)
        double xvel, yvel, rvel;
        calculateVelocities(current_position, current_orientation, xvel, yvel, rvel);
        RCLCPP_INFO(this->get_logger(), "前瞻性碰撞前: xvel: %f, yvel: %f, rvel: %f", xvel, yvel, rvel);
        cmd_vel.linear.x = xvel;
        cmd_vel.linear.y = yvel;
        cmd_vel.angular.z = rvel;

        current_velocity_ = Eigen::Vector2d(cmd_vel.linear.x, cmd_vel.linear.y);

        return FollowState::CONTINUE; // 未到达最终目标
    }

    double PathFollower::getLookaheadDistance()
    {
        return lookahead_distance_;
    }

    bool PathFollower::hasObstacleInControlPoints()
    {
        int start_idx = current_target_idx_;
        int end_idx = current_target_idx_ + 50;
        
        if (end_idx >= control_points_.size())
        {
            end_idx = control_points_.size() - 1;
        }
        
        for (int i = start_idx; i < end_idx; ++i)
        {
            auto point = control_points_[i];
            Eigen::Vector3d point_3d(point.x(), point.y(), 0.0);
            if (!grid_map_)
            {
                RCLCPP_ERROR(this->get_logger(), "hasObstacleInControlPoints: GridMap 未初始化!");
                return true; // 无法检查，假设有障碍
            }
            Eigen::Vector3i idx = grid_map_->posToIndex(point_3d);
            // 使用 checkCollision 进行检查
            if (planner_->checkCollision(idx.x(), idx.y(), grid_map_->getInflated2DMap()))
            {
                RCLCPP_WARN(this->get_logger(), "控制点 (%.2f, %.2f) -> (%d, %d) 在障碍物中!", point.x(), point.y(), idx.x(), idx.y());
                return true; // 发现障碍物
            }
        }
        return false; // 所有控制点都安全
    }

   void PathFollower::calculateVelocities(const Eigen::Vector3d &current_position,
                                           const Eigen::Quaterniond &current_orientation,
                                           double &xvel, double &yvel, double &rvel)
    {
        // 获取机器人当前朝向（偏航角）
        double roll, pitch, yaw;
        tf2::Quaternion q(current_orientation.x(), current_orientation.y(),
                          current_orientation.z(), current_orientation.w());
        tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

        // 计算前视点相对于当前位置的向量和角度
        Eigen::Vector2d robot_pos(current_position.x(), current_position.y());
        Eigen::Vector2d look_vec = lookahead_point_ - robot_pos;
        double desired_yaw = std::atan2(look_vec.y(), look_vec.x());

        // 计算偏航角误差，范围[-pi, pi]
        double yaw_error = desired_yaw - yaw;
        if (yaw_error > M_PI)
            yaw_error -= 2 * M_PI;
        if (yaw_error < -M_PI)
            yaw_error += 2 * M_PI;

        // 计算到目标的距离
        double distance_to_goal = (robot_pos - control_points_.back()).norm();

        // 设置速度限制
        double max_x_velocity = max_x_velocity_;
        double max_angular_velocity = max_angular_velocity_;
        
        // 计算基础线速度（考虑靠近终点时减速）
        double linear_velocity = max_x_velocity_;
        // 增大减速距离，让机器人更早开始减速
        double extended_slowdown_distance = slowdown_distance_ * 1.5;
        if (distance_to_goal < extended_slowdown_distance)
        {
            // 使用二次函数进行平滑减速而不是线性减速
            double ratio = distance_to_goal / extended_slowdown_distance;
            linear_velocity = min_linear_velocity_ + (max_x_velocity_ - min_linear_velocity_) * (ratio * ratio);
        }

        // 转向角的绝对值
        double abs_steering = std::abs(yaw_error);
        
        // 设置转向角阈值（弧度）
        double max_steering_angle = M_PI / 2.0;  // 90度为最大转向角
        
        // 计算速度与转向角的关系
        // 1. 前进速度与转向角成反比
        double speed_factor = 1.0 - std::min(1.0, abs_steering / max_steering_angle);
        xvel = linear_velocity * (0.2 + 0.8 * speed_factor);  // 保留最低20%的速度
        
        // 2. 旋转速度与转向角成正比
        double steering_gain = 1.0;  // 转向增益系数
        rvel = yaw_error * steering_gain;
        
        // 不使用横向速度
        yvel = 0.0;
        
        // 限制速度在合理范围内
        xvel = std::clamp(xvel, min_linear_velocity_, max_x_velocity);
        rvel = std::clamp(rvel, -max_angular_velocity, max_angular_velocity);

        if (std::abs(yaw_error) > 0.5) { 
            xvel = 0.0;
            yvel = 0.0;
            rvel = std::clamp(yaw_error * steering_gain, -max_angular_velocity, max_angular_velocity);
            return;
        }

        RCLCPP_DEBUG(this->get_logger(), "差速驱动控制: xvel=%.2f, yvel=%.2f, rvel=%.2f, yaw_error=%.2f",
                     xvel, yvel, rvel, yaw_error);
    }

    Eigen::Vector2d PathFollower::getCurrentTarget()
    {
        std::lock_guard<std::mutex> lock(path_mutex_);

        if (path_.empty() || current_target_idx_ >= path_.size())
        {
            return Eigen::Vector2d(0, 0);
        }

        return path_[current_target_idx_];
    }

    bool PathFollower::reachedGoal()
    {
        return reached_final_goal_;
    }

    bool PathFollower::hasValidPath()
    {
        std::lock_guard<std::mutex> lock(path_mutex_);
        return !path_.empty();
    }

    bool PathFollower::updateTargetIndex(const Eigen::Vector3d &current_position)
    {
        if (control_points_.empty())
        {
            return false;
        }

        // 找到距离当前机器人位置最近的路径点
        Eigen::Vector2d current_pos_2d(current_position.x(), current_position.y());

        // 搜索范围：从当前目标点开始往后找一段距离，避免回头
        size_t search_start = current_target_idx_;
        size_t search_end = current_target_idx_ + 10; // 向前搜索10个点

        // 确保不会超出数组范围
        if (search_end >= control_points_.size())
        {
            search_end = control_points_.size();
        }

        double min_distance = std::numeric_limits<double>::max();
        size_t closest_idx = current_target_idx_;

        // 在搜索范围内找最近点
        for (size_t i = search_start; i < search_end; ++i)
        {
            double distance = (current_pos_2d - control_points_[i]).norm();
            if (distance < min_distance)
            {
                min_distance = distance;
                closest_idx = i;
            }
        }

        if (min_distance > 1.0)
        {
            return false;
        }

        // 如果找到更近的点，更新目标点索引
        if (closest_idx > current_target_idx_)
        {
            current_target_idx_ = closest_idx;
            RCLCPP_DEBUG(this->get_logger(), "Updated target index to %zu", current_target_idx_);
        }

        // 检查是否可以前进到下一个点
        while (current_target_idx_ < control_points_.size() - 1)
        {
            // 计算当前点到下一个点的向量
            Eigen::Vector2d path_segment = control_points_[current_target_idx_ + 1] - control_points_[current_target_idx_];
            double segment_length = path_segment.norm();

            // 避免除以零
            if (segment_length < 1e-6)
            {
                current_target_idx_++;
                continue;
            }

            Eigen::Vector2d path_direction = path_segment / segment_length;
            Eigen::Vector2d current_vec = current_pos_2d - control_points_[current_target_idx_];

            // 计算投影
            double projection = current_vec.dot(path_direction);

            // 如果投影大于路径段长度且距离小于阈值，可以前进到下一个点
            if (projection > segment_length &&
                (current_pos_2d - control_points_[current_target_idx_ + 1]).norm() < target_reached_threshold_)
            {
                current_target_idx_++;
                RCLCPP_DEBUG(this->get_logger(), "Advanced to next target point: %zu", current_target_idx_);
            }
            else
            {
                break;
            }
        }
        return true;
    }

    Eigen::Vector2d PathFollower::calculateLookaheadPoint(const Eigen::Vector3d &current_position)
    {
        if (control_points_.empty())
        {
            return Eigen::Vector2d(current_position.x(), current_position.y());
        }

        // 当前位置
        Eigen::Vector2d current_pos_2d(current_position.x(), current_position.y());
        Eigen::Vector2d current_target = control_points_[current_target_idx_];

        auto distance_to_target = (current_pos_2d - current_target).norm();
        double velocity_factor = std::min(1.0, std::max(0.3, current_velocity_.norm() / max_x_velocity_));
        double dynamic_lookahead = lookahead_distance_ * velocity_factor;
        auto distance_factor = 1 / exp(distance_to_target * lookahead_distance_factor_); // 使用指数函数来计算距离因子
        RCLCPP_INFO(this->get_logger(), "\ndistance_factor:%f: %f", distance_to_target, distance_factor);

        // 如果已经到达最后一个点，返回最后一个点
        if (current_target_idx_ >= control_points_.size() - 1)
        {
            return control_points_.back();
        }

        // 从当前目标点开始，找到距离超过前视距离的第一个点
        for (size_t i = current_target_idx_; i < control_points_.size() - 1; ++i)
        {
            // 当前线段的起点和终点
            Eigen::Vector2d p1 = control_points_[i];
            Eigen::Vector2d p2 = control_points_[i + 1];

            // 计算投影点
            Eigen::Vector2d v1 = current_pos_2d - p1;
            Eigen::Vector2d v2 = p2 - p1;

            double l2 = v2.squaredNorm(); // 线段长度的平方

            if (l2 < 1e-6)
            { // 线段太短，直接跳过
                continue;
            }

            // 计算投影点参数
            double t = v1.dot(v2) / l2;
            t = std::max(0.0, std::min(1.0, t)); // 限制在[0,1]范围内

            // 计算投影点
            Eigen::Vector2d projection = p1 + t * v2;

            // 计算当前位置到投影点的距离
            double distance = (current_pos_2d - projection).norm();

            // 如果距离超过前视距离，使用该线段计算前视点
            if (distance >= dynamic_lookahead)
            {
                // 计算圆与线段的交点
                double a = v2.squaredNorm();
                double b = 2 * (v1.dot(v2) - t * v2.squaredNorm());
                double c = v1.squaredNorm() - t * t * v2.squaredNorm() - dynamic_lookahead * dynamic_lookahead;

                double discriminant = b * b - 4 * a * c;

                if (discriminant < 0)
                {
                    // 无交点，返回线段终点
                    return p2;
                }

                // 计算两个可能的交点
                double t1 = (-b + std::sqrt(discriminant)) / (2 * a);
                double t2 = (-b - std::sqrt(discriminant)) / (2 * a);

                // 选择较大的t值，确保向前看
                double t_intersect = std::max(t1, t2);
                t_intersect = std::max(0.0, std::min(1.0, t_intersect)); // 限制在[0,1]范围内

                return p1 + t_intersect * v2;
            }

            // 如果是最后一段，直接返回终点
            if (i == control_points_.size() - 2)
            {
                return p2;
            }
        }

        // 默认返回当前目标点
        return control_points_[current_target_idx_];
    }

    double PathFollower::calculateSteeringAngle(const Eigen::Vector3d &current_position,
                                                const Eigen::Quaterniond &current_orientation)
    {
        // 获取机器人当前朝向（偏航角）
        double roll, pitch, yaw;
        tf2::Quaternion q(current_orientation.x(), current_orientation.y(),
                          current_orientation.z(), current_orientation.w());
        tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

        // 计算前视点相对于当前位置的角度
        Eigen::Vector2d robot_pos(current_position.x(), current_position.y());
        Eigen::Vector2d look_vec = lookahead_point_ - robot_pos;
        double desired_yaw = std::atan2(look_vec.y(), look_vec.x());

        // 计算偏航角误差，范围[-pi, pi]
        double yaw_error = desired_yaw - yaw;
        if (yaw_error > M_PI)
            yaw_error -= 2 * M_PI;
        if (yaw_error < -M_PI)
            yaw_error += 2 * M_PI;

        // 简单的P控制
        double steering_angle = yaw_error;

        return steering_angle;
    }

    void PathFollower::publishVisualization(const Eigen::Vector3d &current_position)
    {
        // 发布当前目标点
        auto target_marker = std::make_unique<visualization_msgs::msg::Marker>();
        target_marker->header.frame_id = "map";
        target_marker->header.stamp = this->now();
        target_marker->ns = "current_target";
        target_marker->id = 0;
        target_marker->type = visualization_msgs::msg::Marker::SPHERE;
        target_marker->action = visualization_msgs::msg::Marker::ADD;

        if (current_target_idx_ < path_.size())
        {
            target_marker->pose.position.x = path_[current_target_idx_].x();
            target_marker->pose.position.y = path_[current_target_idx_].y();
        }
        else
        {
            target_marker->pose.position.x = current_position.x();
            target_marker->pose.position.y = current_position.y();
        }

        target_marker->pose.position.z = 0.3; // 略高于地面
        target_marker->pose.orientation.w = 1.0;
        target_marker->scale.x = 0.3;
        target_marker->scale.y = 0.3;
        target_marker->scale.z = 0.3;
        target_marker->color.r = 1.0;
        target_marker->color.g = 0.0;
        target_marker->color.b = 0.0;
        target_marker->color.a = 1.0;

        // 发布前视点
        auto lookahead_marker = std::make_unique<visualization_msgs::msg::Marker>();
        lookahead_marker->header.frame_id = "map";
        lookahead_marker->header.stamp = this->now();
        lookahead_marker->ns = "lookahead_point";
        lookahead_marker->id = 0;
        lookahead_marker->type = visualization_msgs::msg::Marker::SPHERE;
        lookahead_marker->action = visualization_msgs::msg::Marker::ADD;
        lookahead_marker->pose.position.x = lookahead_point_.x();
        lookahead_marker->pose.position.y = lookahead_point_.y();
        lookahead_marker->pose.position.z = 0.3; // 略高于地面
        lookahead_marker->pose.orientation.w = 1.0;
        lookahead_marker->scale.x = 0.2;
        lookahead_marker->scale.y = 0.2;
        lookahead_marker->scale.z = 0.2;
        lookahead_marker->color.r = 0.0;
        lookahead_marker->color.g = 1.0;
        lookahead_marker->color.b = 0.0;
        lookahead_marker->color.a = 1.0;

        target_pub_->publish(std::move(target_marker));
        lookahead_pub_->publish(std::move(lookahead_marker));
    }

    // 检查是否在障碍物中
    bool PathFollower::checkInObstacle(const Eigen::Vector3d &current_position)
    {
        if (!grid_map_)
        {
            RCLCPP_WARN(this->get_logger(), "网格地图未设置，无法检查障碍物");
            return false;
        }
        
        return grid_map_->isOccupied(current_position);
    }

    // 检查是否需要紧急制动
    bool PathFollower::checkEmergencyStop(const Eigen::Vector3d &current_position,
                                          const Eigen::Quaterniond &current_orientation)
    {
        // 检查自身位置以及前方20cm内是否有障碍物
        if (!grid_map_)
        {
            RCLCPP_WARN(this->get_logger(), "网格地图未设置，无法检查障碍物");
            return false;
        }

        // 获取机器人朝向
        double roll, pitch, yaw;
        tf2::Quaternion q(current_orientation.x(), current_orientation.y(),
                          current_orientation.z(), current_orientation.w());
        tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

        // 机器人朝向矢量
        double direction_x = cos(yaw);
        double direction_y = sin(yaw);

        // 检查自身位置
        Eigen::Vector3d current_point(current_position.x(), current_position.y(), 0.0);
        if (grid_map_->isOccupied(current_point))
        {
            RCLCPP_WARN(this->get_logger(), "机器人当前位置处于障碍物中");
            return true;
        }

        // 检查前方emergency_stop_distance_内的多个点
        const double check_distance = emergency_stop_distance_; // 检查前方
        const int num_samples = emergency_stop_distance_ / 0.05;         // 采样点数量

        for (int i = 1; i <= num_samples; ++i) {
            double distance = check_distance * i / num_samples;
            double center_x = current_position.x() + direction_x * distance;
            double center_y = current_position.y() + direction_y * distance;
            // 以采样点为圆心，半径为robot_radius_，在圆周上采样若干点
            for (double angle = 0; angle < 2 * M_PI; angle += M_PI / 8) {
                double sample_x = center_x + robot_radius_ * cos(angle);
                double sample_y = center_y + robot_radius_ * sin(angle);
                Eigen::Vector3d sample_point(sample_x, sample_y, 0.0);
                if (grid_map_->isOccupied(sample_point)) {
                    // 检测到障碍物
                    return true;
                }
            }
        }

        return false;
    }

    // --- 新增: 实现前瞻性碰撞检查 --- (const 成员函数)
    bool PathFollower::checkPredictedTrajectoryCollision(const geometry_msgs::msg::Twist& cmd_vel,
                                                       const Eigen::Vector3d& current_pos,
                                                       const Eigen::Quaterniond& current_orient)
    {
        if (!grid_map_) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                               "GridMap 未设置，无法执行预测碰撞检查！");
            return false;
        }
        if (collision_check_radius_cells_ <= 0) {
             RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                               "碰撞检查半径未计算，无法执行预测碰撞检查！");
            return false;
        }

        double current_sim_time = 0.0;
        Eigen::Vector3d sim_pos = current_pos;
        Eigen::Quaterniond sim_orient = current_orient;

        // 获取偏航角
        double roll, pitch, current_yaw;
        tf2::Quaternion sim_tf2_q(sim_orient.x(), sim_orient.y(), sim_orient.z(), sim_orient.w());
        tf2::Matrix3x3(sim_tf2_q).getRPY(roll, pitch, current_yaw);

        // 记录碰撞发生的时间和位置
        double collision_time = prediction_horizon_secs_;
        Eigen::Vector3d collision_pos = sim_pos;

        while (current_sim_time < prediction_horizon_secs_) {
            // 简单欧拉积分
            double dt = prediction_dt_;
            double cos_yaw = std::cos(current_yaw);
            double sin_yaw = std::sin(current_yaw);
            sim_pos.x() += (cmd_vel.linear.x * cos_yaw - cmd_vel.linear.y * sin_yaw) * dt;
            sim_pos.y() += (cmd_vel.linear.x * sin_yaw + cmd_vel.linear.y * cos_yaw) * dt;
            current_yaw += cmd_vel.angular.z * dt;
            // 保持 yaw 在 [-pi, pi]
            while (current_yaw > M_PI) current_yaw -= 2.0 * M_PI;
            while (current_yaw < -M_PI) current_yaw += 2.0 * M_PI;

            current_sim_time += dt;

            // 检查预测位置的碰撞
            Eigen::Vector3i sim_idx = grid_map_->posToIndex(Eigen::Vector3d(sim_pos.x(), sim_pos.y(), 0.0));

            bool collision_detected = false;
            for (int dx = -collision_check_radius_cells_; dx <= collision_check_radius_cells_; ++dx) {
                for (int dy = -collision_check_radius_cells_; dy <= collision_check_radius_cells_; ++dy) {
                    if (std::hypot(static_cast<double>(dx), static_cast<double>(dy)) > collision_check_radius_cells_) {
                        continue;
                    }

                    Eigen::Vector3i check_idx = sim_idx + Eigen::Vector3i(dx, dy, 0);

                    if (grid_map_->isInflated(check_idx)) {
                        collision_detected = true;
                        if (current_sim_time < collision_time) {
                            collision_time = current_sim_time;
                            collision_pos = sim_pos;
                        }
                        break;
                    }
                }
                if (collision_detected) break;
            }

            if (collision_detected) {
                // 计算到碰撞点的距离
                double distance_to_collision = (Eigen::Vector2d(current_pos.x(), current_pos.y()) - 
                                              Eigen::Vector2d(collision_pos.x(), collision_pos.y())).norm();
                
                // 如果碰撞点很远，可以继续前进
                if (distance_to_collision > 2.0 * robot_radius_) {
                    RCLCPP_DEBUG(this->get_logger(), "预测到远距离碰撞，距离: %.2f m", distance_to_collision);
                    return false;
                }
                
                // 如果碰撞点较近，需要减速
                if (distance_to_collision > robot_radius_) {
                    RCLCPP_DEBUG(this->get_logger(), "预测到近距离碰撞，距离: %.2f m", distance_to_collision);
                    return true;
                }
                
                // 如果碰撞点非常近，需要立即停止
                RCLCPP_DEBUG(this->get_logger(), "预测到紧急碰撞，距离: %.2f m", distance_to_collision);
                return true;
            }
        }

        return false; // 整个预测轨迹安全
    }
    // ----------------------------------

    // --- 实现 Getters ---
    std::vector<Eigen::Vector2d> PathFollower::getPath() const
    {
        std::lock_guard<std::mutex> lock(path_mutex_);
        return path_;
    }
    std::vector<Eigen::Vector2d> PathFollower::getControlPoints() const
    {
        std::lock_guard<std::mutex> lock(path_mutex_);
        return control_points_;
    }
    // --- 结束 Getters 实现 ---

    void PathFollower::setControlPoints(const std::vector<Eigen::Vector2d> &control_points)
    {
        std::lock_guard<std::mutex> lock(path_mutex_);
        control_points_ = control_points;
        current_target_idx_ = 0;
        reached_final_goal_ = false;
        RCLCPP_INFO(this->get_logger(), "Control points set with %zu points (PathFollower)", control_points_.size());
    }

    void PathFollower::setGridMap(std::shared_ptr<GridMap> grid_map)
    {
        grid_map_ = grid_map;

        RCLCPP_INFO(this->get_logger(), "当前坐标：%f, %f, %f", current_position_.x(), current_position_.y(), current_position_.z());

        // --- 计算碰撞检查半径 (栅格单位) ---
        if (grid_map_ && grid_map_->getResolution() > 0 && robot_radius_ > 0) {
            collision_check_radius_cells_ = static_cast<int>(std::ceil(robot_radius_ / grid_map_->getResolution()));
             RCLCPP_INFO(this->get_logger(), "计算得到碰撞检查半径: %d 个栅格 (机器人半径 %.2f m, 分辨率 %.3f m/cell)",
                         collision_check_radius_cells_, robot_radius_, grid_map_->getResolution());
        } else {
             RCLCPP_ERROR(this->get_logger(), "无法计算碰撞检查半径！GridMap 或 robot_radius 无效。");
             collision_check_radius_cells_ = 1; // 设一个最小默认值以防万一
        }
        // ----------------------------------
    }

    void PathFollower::setPlanner(std::shared_ptr<AStarPlanner> planner)
    {
        planner_ = planner;
    }

    void PathFollower::setMaxVelocity(double max_x_velocity)
    {
        RCLCPP_INFO(this->get_logger(), "收到速度调节消息");
        // 获取新的速度值
        double new_velocity = max_x_velocity;
        
        // 验证速度值的合理性
        if (new_velocity <= 0.0) {
            RCLCPP_WARN(this->get_logger(), "收到无效的速度值: %.2f，速度必须大于0", new_velocity);
            return;
        }
        
        // 设置合理的速度上限，避免过高的速度
        const double max_allowed_velocity = 2.0; // 最大允许速度 5 m/s
        if (new_velocity > max_allowed_velocity) {
            RCLCPP_WARN(this->get_logger(), "速度值 %.2f 超过最大允许值 %.2f，将限制为最大值", 
                       new_velocity, max_allowed_velocity);
            new_velocity = max_allowed_velocity;
        }
        
        // 更新最大速度
        double old_velocity = max_x_velocity_;
        max_x_velocity_ = new_velocity;
        
        RCLCPP_INFO(this->get_logger(), "速度已从 %.2f m/s 调整为 %.2f m/s", old_velocity, max_x_velocity_);
    }
} // namespace ground_robot_planner