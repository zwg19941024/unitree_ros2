#include "navigation_manager.h"
#include "parameter_manager.h"
#include "statistics_manager.h"
#include "state_manager.h"
#include "grid_map.h"
#include "astar_planner.h"
#include "path_follower.h"

namespace ground_robot_planner
{

NavigationManager::NavigationManager(rclcpp::Node::SharedPtr node)
    : node_(node),
      control_rate_(10.0),
      replan_check_interval_(1.0),
      received_cloud_goal_(false),
      received_test_goal_(false),
      call_update_window_(false),
      already_replanned_(false),
      current_idx_(0),
      first_enter_stop_state_(true),
      first_enter_turn_state_(true)
{
}

void NavigationManager::init()
{
    RCLCPP_INFO(node_->get_logger(), "初始化导航管理器...");
    
    try {
        // 初始化管理组件
        param_manager_ = std::make_shared<ParameterManager>(node_);
        state_manager_ = std::make_shared<StateManager>(node_);
        stats_manager_ = std::make_shared<StatisticsManager>(node_);
        
        // 获取控制参数
        control_rate_ = param_manager_->declareAndGet<double>("controller.control_rate", 10.0);
        replan_check_interval_ = param_manager_->declareAndGet<double>("controller.replan_check_interval", 1.0);
        emergency_check_distance_ = param_manager_->declareAndGet<double>("controller.emergency_stop_distance", 0.5);
        emergency_check_width_ = param_manager_->declareAndGet<double>("controller.emergency_check_width", 0.3);
        emergency_check_steps_ = param_manager_->declareAndGet<int>("controller.emergency_check_steps", 5);
        lookahead_distance_ = param_manager_->declareAndGet<double>("controller.lookahead_distance", 3.0);

        // 初始化核心组件
        grid_map_ = std::make_shared<GridMap>(node_);
        grid_map_->init(node_);
        
        planner_ = std::make_shared<AStarPlanner>(node_);
        planner_->init(grid_map_);
        
        path_follower_ = std::make_shared<PathFollower>();
        path_follower_->init();
        
        // 设置ROS接口
        setupROSInterface();
        
        // 初始化时间
        last_replan_check_time_ = node_->now();
        last_obstacle_check_time_ = node_->now();
        end_planning_flag_ = false;
        cloud_path_flag_ = false;

        
        RCLCPP_INFO(node_->get_logger(), "导航管理器初始化完成");
        RCLCPP_INFO(node_->get_logger(), "紧急停止监控频率: 50Hz");
    }
    catch (const std::exception& e) {
        RCLCPP_ERROR(node_->get_logger(), "初始化过程中发生异常: %s", e.what());
        throw;
    }
}

void NavigationManager::setupROSInterface()
{
    setupSubscribers();
    setupPublishers();
}

void NavigationManager::setupSubscribers()
{
    // 目标相关订阅
    goal_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/move_base_simple/goal", 1,
        std::bind(&NavigationManager::goalCallback, this, std::placeholders::_1));
    
    cancel_sub_ = node_->create_subscription<std_msgs::msg::Empty>(
        "/cancel_navigation", 1,
        std::bind(&NavigationManager::cancelCallback, this, std::placeholders::_1));
    
    global_path_sub_ = node_->create_subscription<nav_msgs::msg::Path>(
        "/cloud_global_path", 1,
        std::bind(&NavigationManager::globalPathCallback, this, std::placeholders::_1));
    
    // 控制相关订阅
    speed_sub_ = node_->create_subscription<std_msgs::msg::Float64>(
        "/velocity/value", 1,
        std::bind(&NavigationManager::speedCallback, this, std::placeholders::_1));
    
    lookat_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/move_base_simple/lookat", 1,
        std::bind(&NavigationManager::lookatCallback, this, std::placeholders::_1));
    
    point_sub_ = node_->create_subscription<std_msgs::msg::String>(
        "/point/type", 1,
        std::bind(&NavigationManager::pointtypeCallback, this, std::placeholders::_1));
    
    // 手动控制订阅
    move_forward_sub_ = node_->create_subscription<std_msgs::msg::Empty>(
        "/move_forward", 1,
        std::bind(&NavigationManager::moveForwardCallback, this, std::placeholders::_1));
    
    turn_left_sub_ = node_->create_subscription<std_msgs::msg::Empty>(
        "/turn_left", 1,
        std::bind(&NavigationManager::turnLeftCallback, this, std::placeholders::_1));
    
    turn_right_sub_ = node_->create_subscription<std_msgs::msg::Empty>(
        "/turn_right", 1,
        std::bind(&NavigationManager::turnRightCallback, this, std::placeholders::_1));
    
    stop_sub_ = node_->create_subscription<std_msgs::msg::Empty>(
        "/stop", 10,
        std::bind(&NavigationManager::stopCallback, this, std::placeholders::_1));

    end_planning_flag_sub_ = node_->create_subscription<std_msgs::msg::Empty>(
        "/end_planning_flag", 1,
        std::bind(&NavigationManager::endPlanningFlagCallback, this, std::placeholders::_1));

    cloud_path_flag_sub_ = node_->create_subscription<std_msgs::msg::Empty>(
        "/cloud_path_flag", 1,
        std::bind(&NavigationManager::cloudPathFlagCallback, this, std::placeholders::_1));

    // map_update_signal_sub_ = node_->create_subscription<std_msgs::msg::Empty>(
    //     "/map_update_signal", 1,
    //     std::bind(&NavigationManager::mapUpdateSignalCallback, this, std::placeholders::_1));
}

void NavigationManager::setupPublishers()
{
    cmd_vel_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 1);
    state_pub_ = node_->create_publisher<std_msgs::msg::String>("/navigation_state", 1);
    lookat_cmd_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>("/lookat_cmd", 1);
    update_window_pub_ = node_->create_publisher<std_msgs::msg::Empty>("/update_window_local", 1);
    mission_reached_pub_ = node_->create_publisher<std_msgs::msg::String>("/mission_reached", 1);
    reached_pub_ = node_->create_publisher<std_msgs::msg::Empty>("/reached", 1);
}

bool NavigationManager::everythingOk() {
    if (!grid_map_){
        RCLCPP_ERROR(node_->get_logger(), "grid_map_为空");
        return false;
    }
    // 检查机器人depth传感器是否正常
    if (!grid_map_->checkDepthSensor()) {
        RCLCPP_ERROR(node_->get_logger(), "机器人depth传感器异常");
        return false;
    }
    // 检查机器人 odom 是否正常
    if (!grid_map_->checkOdom()){
        RCLCPP_ERROR(node_->get_logger(), "机器人odom异常");
        return false;
    }
    return true;
}

void NavigationManager::run()
{
    // 降低主循环频率到5Hz，紧急停止由独立的高频监控处理
    double main_loop_rate = control_rate_;  // 5Hz
    rclcpp::Rate rate(main_loop_rate);
    
    RCLCPP_INFO(node_->get_logger(), "主循环频率: %.1f Hz", main_loop_rate);

    while (rclcpp::ok()) {
        // 发布当前状态
        auto state_msg = std::make_unique<std_msgs::msg::String>();
        state_msg->data = state_manager_->getStateString();
        state_pub_->publish(std::move(state_msg));
        
        // 处理当前状态
        handleState();

        // 检查地图边界
        Eigen::Vector3d map_size = grid_map_->getMapSize();
        Eigen::Vector3d map_origin = grid_map_->getMapOrigin();

        Eigen::Vector3d current_pos = grid_map_->current_position_;
        
        if ((current_pos.x() < map_size.x() / 4.0 + map_origin.x() 
            || current_pos.y() < map_size.y() / 4.0 + map_origin.y())
            || (current_pos.x() > map_size.x() * 3.0 / 4.0 + map_origin.x() 
                || current_pos.y() > map_size.y() * 3.0 / 4.0 + map_origin.y())) {
            RCLCPP_WARN(node_->get_logger(), "机器人超出更新窗口，尝试更新窗口");
            grid_map_->updateMapWindow();
        }
        
        rclcpp::spin_some(node_);
        rate.sleep();
    }
}

bool NavigationManager::setGoal(const Eigen::Vector2d& goal)
{
    std::lock_guard<std::mutex> lock(goal_mutex_);
    
    goal_position_ = goal;
    received_test_goal_ = true;
    
    // 如果当前是等待目标状态，转换到规划状态
    if (state_manager_->getCurrentState() == ControllerState::WAITING_TARGET) {
        state_manager_->changeState(ControllerState::PLANNING);
    }
    
    return true;
}

void NavigationManager::stop()
{
    // 停止机器人
    auto cmd_vel = std::make_unique<geometry_msgs::msg::Twist>();
    cmd_vel->linear.x = 0;
    cmd_vel->linear.y = 0;
    cmd_vel->angular.z = 0;
    cmd_vel_pub_->publish(std::move(cmd_vel));
}

void NavigationManager::pause()
{
    if (path_follower_) {
        path_follower_->pause();
    }
}

void NavigationManager::resume()
{
    if (path_follower_) {
        path_follower_->resume();
    }
}

ControllerState NavigationManager::getCurrentState() const
{
    return state_manager_->getCurrentState();
}

std::string NavigationManager::getStateString() const
{
    return state_manager_->getStateString();
}

void NavigationManager::printStatistics() const
{
    auto movement_stats = stats_manager_->getMovementStats();
    auto planning_stats = stats_manager_->getPlanningStats();
    auto stop_stats = stats_manager_->getStopStats();
    
    RCLCPP_INFO(node_->get_logger(), "=== 导航统计信息 ===");
    RCLCPP_INFO(node_->get_logger(), "总距离: %.2f m", movement_stats.total_distance);
    RCLCPP_INFO(node_->get_logger(), "移动时间: %.2f s", movement_stats.total_movement_time);
    RCLCPP_INFO(node_->get_logger(), "平均速度: %.2f m/s", movement_stats.average_speed);
    RCLCPP_INFO(node_->get_logger(), "最大速度: %.2f m/s", movement_stats.max_speed_achieved);
    RCLCPP_INFO(node_->get_logger(), "人为停止次数: %d", stop_stats.manual_stop_count.load());
    RCLCPP_INFO(node_->get_logger(), "规划总次数: %d", planning_stats.total_attempts.load());
    RCLCPP_INFO(node_->get_logger(), "规划成功次数: %d", planning_stats.success_count.load());
    RCLCPP_INFO(node_->get_logger(), "规划失败次数: %d", planning_stats.failure_count.load());
    RCLCPP_INFO(node_->get_logger(), "==================");
}

void NavigationManager::handleState()
{
    ControllerState current_state = state_manager_->getCurrentState();

    if (!everythingOk() && !grid_map_->dev_flag_) {
        RCLCPP_ERROR(node_->get_logger(), "机器人状态异常，无法进行导航");
        handleStopState();
        return;
    }
    
    switch (current_state) {
        case ControllerState::WAITING_TARGET:
            handleWaitingTargetState();
            break;
        case ControllerState::CLOUD_GLOBAL_PATH:
            handleCloudGlobalPathState();
            break;
        case ControllerState::PLANNING:
            handlePlanningState();
            break;
        case ControllerState::FOLLOWING:
            handleFollowingState();
            break;
        case ControllerState::EMERGENCY_STOP:
            handleEmergencyStopState();
            break;
        case ControllerState::LOCAL_REPLANNING:
            handleLocalReplanningState();
            break;
        case ControllerState::BACK_OFF:
            handleBackOffState();
            break;
        case ControllerState::STOP:
            handleStopState();
            break;
        case ControllerState::IN_OBSTACLE:
            handleInObstacleState();
            break;
        case ControllerState::MOVE_FORWARD:
            handleMoveForwardState();
            break;
        case ControllerState::TURN_LEFT:
            handleTurnLeftState();
            break;
        case ControllerState::TURN_RIGHT:
            handleTurnRightState();
            break;
    }
}

void NavigationManager::mapUpdateSignalCallback(const std_msgs::msg::Empty::SharedPtr /*msg*/)
{
    auto current_state = state_manager_->getCurrentState();
    if (current_state == ControllerState::FOLLOWING) {
        handleLocalReplanningState();
    }
}

// 回调函数实现
void NavigationManager::goalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr goal)
{
    Eigen::Vector2d goal_pos(goal->pose.position.x, goal->pose.position.y);
    setGoal(goal_pos);
    current_idx_ = 0;
        RCLCPP_INFO(node_->get_logger(), "收到新目标: (%.2f, %.2f)", goal_pos.x(), goal_pos.y());
}

void NavigationManager::cancelCallback(const std_msgs::msg::Empty::SharedPtr /*msg*/)
{
    RCLCPP_INFO(node_->get_logger(), "收到取消请求");
    stop();
    state_manager_->changeState(ControllerState::WAITING_TARGET);
}

void NavigationManager::globalPathCallback(const nav_msgs::msg::Path::SharedPtr msg)
{
    first_enter_stop_state_ = true;
    
    RCLCPP_INFO(node_->get_logger(), "收到云端全局规划路径");
    std::vector<Eigen::Vector2d> eigenGlobalPath;
    for (const auto& pose : msg->poses) {
        Eigen::Vector2d pathPose(pose.pose.position.x, pose.pose.position.y);
        eigenGlobalPath.push_back(pathPose);
    }
    
    path_ = eigenGlobalPath;
    received_cloud_goal_ = true;
    received_test_goal_ = false;
    current_idx_ = 0;
    
    state_manager_->changeState(ControllerState::CLOUD_GLOBAL_PATH);
}

void NavigationManager::speedCallback(const std_msgs::msg::Float64::SharedPtr msg)
{
    if (path_follower_) {
        path_follower_->setMaxVelocity(msg->data);
    }
}

void NavigationManager::lookatCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(lookat_mutex_);
    lookat_position_ = Eigen::Vector3d(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
}

void NavigationManager::moveForwardCallback(const std_msgs::msg::Empty::SharedPtr /*msg*/)
{
    RCLCPP_INFO(node_->get_logger(), "收到前进信号");
    state_manager_->changeState(ControllerState::MOVE_FORWARD);
}

void NavigationManager::turnLeftCallback(const std_msgs::msg::Empty::SharedPtr /*msg*/)
{
    RCLCPP_INFO(node_->get_logger(), "收到左转信号");
    state_manager_->changeState(ControllerState::TURN_LEFT);
}

void NavigationManager::turnRightCallback(const std_msgs::msg::Empty::SharedPtr /*msg*/)
{
    RCLCPP_INFO(node_->get_logger(), "收到右转信号");
    state_manager_->changeState(ControllerState::TURN_RIGHT);
}

void NavigationManager::cloudPathFlagCallback(const std_msgs::msg::Empty::SharedPtr /*msg*/)
{
    RCLCPP_INFO(node_->get_logger(), "收到云端路径标志");
    cloud_path_flag_ = true;
    end_planning_flag_ = false;
}

void NavigationManager::endPlanningFlagCallback(const std_msgs::msg::Empty::SharedPtr /*msg*/)
{
    RCLCPP_INFO(node_->get_logger(), "收到结束规划标志");
    end_planning_flag_ = true;
    cloud_path_flag_ = false;
}

void NavigationManager::stopCallback(const std_msgs::msg::Empty::SharedPtr /*msg*/)
{
    stats_manager_->recordManualStop();
    printStatistics();
    stats_manager_->updateStatsFile("STOP");
    state_manager_->changeState(ControllerState::STOP);
}

void NavigationManager::pointtypeCallback(const std_msgs::msg::String::SharedPtr msg)
{
    point_type_ = msg->data;
}

// 状态处理函数实现
void NavigationManager::handleWaitingTargetState()
{
    // 确保机器人停止
    stop();
    
    // 重置状态
    std::lock_guard<std::mutex> lock(lookat_mutex_);
    lookat_position_ = Eigen::Vector3d(0, 0, 0);
    point_type_ = "";
    already_replanned_ = false;
    call_update_window_ = false;
    end_planning_flag_ = false;
    cloud_path_flag_ = false;
    
    // 检查是否收到新目标
    std::lock_guard<std::mutex> goal_lock(goal_mutex_);
    if (received_test_goal_) {
        state_manager_->changeState(ControllerState::PLANNING);
        return;
    }
    
    if (received_cloud_goal_) {
        return;
    }
}

void NavigationManager::handlePlanningState()
{
    RCLCPP_INFO(node_->get_logger(), "进入规划状态...");
    
    Eigen::Vector3d current_pos;
    Eigen::Vector2d goal_pos;
    if (!getCurrentPoseAndGoal(current_pos, goal_pos)) {
        return;
    }
    
    // 记录规划尝试
    stats_manager_->recordPlanningAttempt(false); // 先记录尝试
    
    // 调用全局规划
    std::vector<Eigen::Vector2d> global_path;
    Eigen::Vector2d adjusted_goal;
    bool success = planner_->planGlobal(
        Eigen::Vector2d(current_pos.x(), current_pos.y()),
        goal_pos,
        global_path,
        adjusted_goal);
    
    if (success && !global_path.empty()) {
        RCLCPP_INFO(node_->get_logger(), "全局规划成功，路径点数: %zu", global_path.size());
        
        // 设置路径给PathFollower
        control_points_ = planner_->generateControlPoints(global_path);
        RCLCPP_INFO(node_->get_logger(), "control_points_ size: %zu", control_points_.size());
        path_ = control_points_;
        RCLCPP_INFO(node_->get_logger(), "path_ size: %zu", path_.size());
        path_follower_->setPath(path_);
        path_follower_->setControlPoints(control_points_);
        path_follower_->setPlanner(planner_);
        path_follower_->setGridMap(grid_map_);
        
        // 更新目标
        if ((adjusted_goal - goal_pos).norm() > 1e-3) {
            RCLCPP_WARN(node_->get_logger(), "目标点被调整为 (%.2f, %.2f)", adjusted_goal.x(), adjusted_goal.y());
            goal_position_ = adjusted_goal;
        }
        
        stats_manager_->recordPlanningAttempt(true); // 记录成功
        state_manager_->changeState(ControllerState::FOLLOWING);
    } else {
        RCLCPP_ERROR(node_->get_logger(), "全局规划失败，返回等待状态");
        stop();
        if (path_follower_) {
            path_follower_->reset();
        }
        
        std::lock_guard<std::mutex> lock(lookat_mutex_);
        lookat_position_ = Eigen::Vector3d(0, 0, 0);
        current_idx_ = 0;
        point_type_ = "";
        
        stats_manager_->recordPlanningAttempt(false); // 记录失败
        state_manager_->changeState(ControllerState::WAITING_TARGET);
    }
}

void NavigationManager::handleCloudGlobalPathState()
{
    if (!path_.empty()) {
        RCLCPP_INFO(node_->get_logger(), "云端全局规划成功，路径点数: %zu", path_.size());
        
        // 设置路径给PathFollower
        control_points_ = planner_->generateControlPoints(path_);
        path_ = control_points_;
        path_follower_->setPath(path_);
        path_follower_->setControlPoints(control_points_);
        path_follower_->setPlanner(planner_);
        path_follower_->setGridMap(grid_map_);
        
        if (grid_map_->has_static_map_) {
            grid_map_->updateMapWindow();
        }
        
        goal_position_ = path_.back();
        
        received_cloud_goal_ = false;
        already_replanned_ = false;
        call_update_window_ = false;
        
        state_manager_->changeState(ControllerState::FOLLOWING);
    } else {
        RCLCPP_ERROR(node_->get_logger(), "全局规划失败，返回等待状态");
        stop();
        if (path_follower_) {
            path_follower_->reset();
        }
        state_manager_->changeState(ControllerState::WAITING_TARGET);
    }
}

void NavigationManager::handleFollowingState()
{
    if (!grid_map_->pose_received_) {
        RCLCPP_WARN(node_->get_logger(), "No pose received, cannot follow path");
        return;
    }
    
    // 检查是否有新的目标
    {
        std::lock_guard<std::mutex> lock(goal_mutex_);
        if (received_test_goal_) {
            RCLCPP_INFO(node_->get_logger(), "收到新目标点，停止当前路径跟随并重新规划");
            stop();
            state_manager_->changeState(ControllerState::PLANNING);
            return;
        }
        
        if (received_cloud_goal_) {
            RCLCPP_INFO(node_->get_logger(), "收到云端新目标点，停止当前路径跟随并重新规划");
            stop();
            state_manager_->changeState(ControllerState::CLOUD_GLOBAL_PATH);
            return;
        }
    }
    
    Eigen::Vector3d current_pos;
    Eigen::Vector2d goal_pos;
    if (!getCurrentPoseAndGoal(current_pos, goal_pos)) {
        return;
    }
    
    // 更新移动统计
    static Eigen::Vector2d last_position = Eigen::Vector2d(current_pos.x(), current_pos.y());
    Eigen::Vector2d current_position_2d(current_pos.x(), current_pos.y());
    double distance = (current_position_2d - last_position).norm();
    double dt = 1.0 / 5.0; // 假设固定时间步长
    double current_speed = distance / dt;
    stats_manager_->updateMovementStats(distance, dt, current_speed);
    last_position = current_position_2d;
    
    // 路径跟踪
    auto cmd_vel = std::make_unique<geometry_msgs::msg::Twist>();
    FollowState follow_state = path_follower_->update(
        grid_map_->current_position_,
        grid_map_->current_orientation_,
        *cmd_vel);
    
    // 发布速度命令
    cmd_vel_pub_->publish(std::move(cmd_vel));
    
    switch (follow_state) {
        case FollowState::CONTINUE:
            // 继续跟随，检查是否需要局部重规划
            handleLocalReplanningState();
            break;
        case FollowState::GOAL_REACHED:
            RCLCPP_INFO(node_->get_logger(), "目标点到达，停止");
            printStatistics();
            stats_manager_->updateStatsFile("GOAL_REACHED");
            stop();
            publishLookatCmd();
            reached_pub_->publish(std::move(std::make_unique<std_msgs::msg::Empty>()));
            if (path_follower_) {
                path_follower_->reset();
            }
            {
                std::lock_guard<std::mutex> lock(lookat_mutex_);
                lookat_position_ = Eigen::Vector3d(0, 0, 0);
            }
            current_idx_ = 0;
            point_type_ = "";
            state_manager_->changeState(ControllerState::WAITING_TARGET);
            break;
        case FollowState::EMERGENCY_STOP:
            // 紧急停止现在由独立的高频监控处理，这里只记录日志
            RCLCPP_WARN(node_->get_logger(), "紧急停止状态由高频监控处理");
            stop();
            state_manager_->changeState(ControllerState::EMERGENCY_STOP);
            break;
    }
}

void NavigationManager::handleLocalReplanningState()
{
    RCLCPP_INFO(node_->get_logger(), "进入局部重新规划状态...");
    
    Eigen::Vector3d current_pos;
    Eigen::Vector2d goal_pos;
    if (!getCurrentPoseAndGoal(current_pos, goal_pos)) {
        return;
    }
    
    // 记录规划尝试
    stats_manager_->recordPlanningAttempt(false);
    
    RCLCPP_INFO(node_->get_logger(), "current_idx_: %zu", current_idx_);
    
    // 使用动态 lookahead：根据速度和路径曲率自适应调整
    double lookahead = lookahead_distance_;
    RCLCPP_INFO(node_->get_logger(), "Dynamic lookahead: %.2f m", lookahead);
    
    for (size_t i = current_idx_; i < path_.size() - 1; ++i)
    {
        double current_distance = (path_[i] - Eigen::Vector2d(current_pos.x(), current_pos.y())).norm();
        double current_distance1 = (path_[i + 1] - Eigen::Vector2d(current_pos.x(), current_pos.y())).norm();
        current_idx_ = i;
        if (current_distance > lookahead && current_distance1 > current_distance)
        {
            break;
        }
    }
    
    // 路径一致性：设置上一次路径，避免左右摇摆
    {
        std::lock_guard<std::mutex> lock(last_path_mutex_);
        if (!last_local_path_.empty()) {
            planner_->setPreviousPath(last_local_path_);
        }
    }
    
    // 调用局部规划
    std::vector<Eigen::Vector2d> local_path;
    size_t target_path_index;
    bool success = planner_->planLocal(
        Eigen::Vector2d(current_pos.x(), current_pos.y()),
        path_,
        current_idx_,
        local_path,
        target_path_index);
    
    if (success && !local_path.empty()) {
        RCLCPP_INFO(node_->get_logger(), "局部规划成功");
        stats_manager_->recordPlanningAttempt(true);
        
        // 路径一致性：保存当前路径作为下一次的上一次路径
        {
            std::lock_guard<std::mutex> lock(last_path_mutex_);
            last_local_path_ = local_path;
        }
        
        received_cloud_goal_ = false;
        received_test_goal_ = false;
        control_points_ = planner_->generateControlPoints(local_path);
        path_follower_->setControlPoints(control_points_);
        state_manager_->changeState(ControllerState::FOLLOWING);
    } else {
        RCLCPP_ERROR(node_->get_logger(), "局部重新规划失败");
        stats_manager_->recordPlanningAttempt(false);
        state_manager_->changeState(ControllerState::FOLLOWING);
        // if (end_planning_flag_) {
        //     update_window_pub_->publish(std::move(std::make_unique<std_msgs::msg::Empty>()));
        // }
    }
}

void NavigationManager::handleEmergencyStopState()
{
    stop();
    RCLCPP_WARN(node_->get_logger(), "Emergency stop triggered");
    RCLCPP_WARN(node_->get_logger(), "紧急停止，退后");
    state_manager_->changeState(ControllerState::BACK_OFF);
}

void NavigationManager::handleBackOffState()
{
    // 检查是否有新的目标
    {
        std::lock_guard<std::mutex> lock(goal_mutex_);
        if (received_test_goal_) {
            RCLCPP_INFO(node_->get_logger(), "收到新目标点，停止当前路径跟随并重新规划");
            stop();
            state_manager_->changeState(ControllerState::PLANNING);
            return;
        }
        
        if (received_cloud_goal_) {
            RCLCPP_INFO(node_->get_logger(), "收到云端新目标点，停止当前路径跟随并重新规划");
            stop();
            state_manager_->changeState(ControllerState::CLOUD_GLOBAL_PATH);
            return;
        }
    }
    
    RCLCPP_INFO(node_->get_logger(), "进入退后状态...");
    
    // 退后
    auto cmd_vel = std::make_unique<geometry_msgs::msg::Twist>();
    cmd_vel->linear.x = -0.3;
    cmd_vel->linear.y = 0;
    cmd_vel->angular.z = 0;
    cmd_vel_pub_->publish(std::move(cmd_vel));
    
    if (path_follower_->checkEmergencyStop(
        grid_map_->current_position_,
        grid_map_->current_orientation_
    )) {
        state_manager_->changeState(ControllerState::BACK_OFF);
        return;
    }
    
    stop();
    state_manager_->changeState(ControllerState::LOCAL_REPLANNING);
}

void NavigationManager::handleStopState()
{
    RCLCPP_INFO(node_->get_logger(), "进入STOP状态...");
    stop();
    
    if (path_follower_) {
        path_follower_->reset();
    }
    
    {
        std::lock_guard<std::mutex> lock(lookat_mutex_);
        lookat_position_ = Eigen::Vector3d(0, 0, 0);
    }
    current_idx_ = 0;
    point_type_ = "";
    
    if (first_enter_stop_state_) {
        stop_start_time_ = node_->now();
        first_enter_stop_state_ = false;
        RCLCPP_INFO(node_->get_logger(), "进入STOP状态，开始计时2秒...");
    }
    
    rclcpp::Duration elapsed = node_->now() - stop_start_time_;
    if (elapsed.seconds() < 2.0) {
        return;
    }
    
    first_enter_stop_state_ = true;
    state_manager_->changeState(ControllerState::WAITING_TARGET);
}

void NavigationManager::handleInObstacleState()
{
    RCLCPP_INFO(node_->get_logger(), "进入在障碍物中状态...");
    
    if (grid_map_->has_static_map_) {
        RCLCPP_INFO(node_->get_logger(), "有可能静态图造成，关闭静态地图");
        grid_map_->static_map_on_ = false;
        grid_map_->clearMapAll();
        state_manager_->changeState(ControllerState::LOCAL_REPLANNING);
    } else {
        RCLCPP_INFO(node_->get_logger(), "没有静态地图，直接等待状态");
        stop();
        state_manager_->changeState(ControllerState::LOCAL_REPLANNING);
    }
}

void NavigationManager::handleMoveForwardState()
{
    RCLCPP_INFO(node_->get_logger(), "进入前进状态...");
    auto current_pos = grid_map_->current_position_;
    auto current_orientation = grid_map_->current_orientation_;
    auto forward_pos = current_pos + current_orientation.toRotationMatrix() * Eigen::Vector3d(2, 0, 0);
    goal_position_ = Eigen::Vector2d(forward_pos.x(), forward_pos.y());
    state_manager_->changeState(ControllerState::PLANNING);
}

void NavigationManager::handleTurnLeftState()
{
    RCLCPP_INFO(node_->get_logger(), "进入左转状态...");
    auto cmd_vel = std::make_unique<geometry_msgs::msg::Twist>();
    cmd_vel->linear.x = 0;
    cmd_vel->linear.y = 0;
    cmd_vel->angular.z = 1.0;
    cmd_vel_pub_->publish(std::move(cmd_vel));
    
    if (first_enter_turn_state_) {
        turn_start_time_ = node_->now();
        first_enter_turn_state_ = false;
        RCLCPP_INFO(node_->get_logger(), "进入左转状态，开始计时1秒...");
    }
    
    rclcpp::Duration elapsed = node_->now() - turn_start_time_;
    if (elapsed.seconds() < 1.0) {
        return;
    }
    
    first_enter_turn_state_ = true;
    state_manager_->changeState(ControllerState::WAITING_TARGET);
}

void NavigationManager::handleTurnRightState()
{
    RCLCPP_INFO(node_->get_logger(), "进入右转状态...");
    auto cmd_vel = std::make_unique<geometry_msgs::msg::Twist>();
    cmd_vel->linear.x = 0;
    cmd_vel->linear.y = 0;
    cmd_vel->angular.z = -1.0;
    cmd_vel_pub_->publish(std::move(cmd_vel));
    
    if (first_enter_turn_state_) {
        turn_start_time_ = node_->now();
        first_enter_turn_state_ = false;
        RCLCPP_INFO(node_->get_logger(), "进入右转状态，开始计时1秒...");
    }
    
    rclcpp::Duration elapsed = node_->now() - turn_start_time_;
    if (elapsed.seconds() < 1.0) {
        return;
    }
    
    first_enter_turn_state_ = true;
    state_manager_->changeState(ControllerState::WAITING_TARGET);
}

bool NavigationManager::getCurrentPoseAndGoal(Eigen::Vector3d& current_pos, Eigen::Vector2d& goal_pos)
{
    if (!grid_map_ || !grid_map_->pose_received_) {
        RCLCPP_WARN(node_->get_logger(), "无有效位姿信息");
        return false;
    }
    current_pos = grid_map_->current_position_;
    
    {
        std::lock_guard<std::mutex> lock(goal_mutex_);
        if (goal_position_.norm() < 1e-6) {
            RCLCPP_WARN(node_->get_logger(), "无有效目标点");
            return false;
        }
        goal_pos = goal_position_;
        received_test_goal_ = false;
        received_cloud_goal_ = false;
    }
    return true;
}

void NavigationManager::publishLookatCmd()
{
    std::lock_guard<std::mutex> lock(lookat_mutex_);
    
    if (point_type_ == "mission") {
        auto mission_reached_msg = std_msgs::msg::String();
        mission_reached_msg.data = "mission_point_reached";
        mission_reached_pub_->publish(mission_reached_msg);
        return;
    }
    
    if (lookat_position_.x() == 0 && lookat_position_.y() == 0 && lookat_position_.z() == 0) {
        return;
    }
    
    geometry_msgs::msg::PoseStamped lookat_msg;
    lookat_msg.header.stamp = node_->now();
    lookat_msg.header.frame_id = "map";
    lookat_msg.pose.position.x = lookat_position_.x();
    lookat_msg.pose.position.y = lookat_position_.y();
    lookat_msg.pose.position.z = lookat_position_.z();
    lookat_cmd_pub_->publish(lookat_msg);
}

void NavigationManager::publishUpdateWindow()
{
    if (!end_planning_flag_) {
        RCLCPP_INFO(node_->get_logger(), "发布更新窗口");
        update_window_pub_->publish(std::move(std::make_unique<std_msgs::msg::Empty>()));
        call_update_window_ = true;
    } else {
        state_manager_->changeState(ControllerState::PLANNING);
    }
}

// 紧急停止监控回调函数
void NavigationManager::emergencyMonitorCallback()
{
    // 只在跟随状态下进行紧急停止检测
    if (state_manager_->getCurrentState() != ControllerState::FOLLOWING) {
        return;
    }

    
    // 快速检查紧急停止条件
    if (checkEmergencyStop()) {
        std::lock_guard<std::mutex> lock(emergency_mutex_);
        emergencyStop();
    }
}

// 检查紧急停止条件
bool NavigationManager::checkEmergencyStop()
{
    if (!grid_map_ || !grid_map_->pose_received_) {
        return false;
    }
    
    // 获取当前位置和朝向
    Eigen::Vector3d current_pos = grid_map_->current_position_;
    Eigen::Quaterniond current_ori = grid_map_->current_orientation_;
    
    // 检查前方短距离内的障碍物
    const double check_distance = emergency_check_distance_;  // 检查前方0.5米
    const double check_width = emergency_check_width_;     // 检查宽度0.3米
    const int check_steps = emergency_check_steps_;          // 检查步数
    
    Eigen::Vector3d forward_direction = current_ori.toRotationMatrix() * Eigen::Vector3d(1, 0, 0);
    
    for (int i = 1; i <= check_steps; ++i) {
        double distance = (check_distance * i) / check_steps;
        Eigen::Vector3d check_pos = current_pos + forward_direction * distance;
        
        // 检查左右两侧
        for (double offset = -check_width/2; offset <= check_width/2; offset += 0.1) {
            Eigen::Vector3d side_direction = current_ori.toRotationMatrix() * Eigen::Vector3d(0, 1, 0);
            Eigen::Vector3d side_pos = check_pos + side_direction * offset;
            
            // 检查该位置是否有障碍物
            if (grid_map_->isOccupied(side_pos)) {
                RCLCPP_WARN(node_->get_logger(), "检测到前方障碍物，距离: %.2f米", distance);
                return true;
            }
        }
    }
    
    return false;
}

// 计算动态 lookahead 距离
double NavigationManager::calculateDynamicLookahead(const Eigen::Vector3d& current_pos, size_t start_idx)
{
    // 基础 lookahead 距离（参数化，可以从配置文件读取）
    const double base_lookahead = 3.0;
    const double min_lookahead = 1.0;  // 最小 lookahead
    const double max_lookahead = 8.0;  // 最大 lookahead
    const double velocity_factor_weight = 1.5;  // 速度因子权重
    const double curvature_factor_weight = 2.0;  // 曲率因子权重
    
    // 1. 基于速度的因子
    double velocity_factor = 1.0;
    if (path_follower_)
    {
        Eigen::Vector2d current_velocity = path_follower_->getCurrentVelocity();
        double speed = current_velocity.norm();
        
        // 从参数管理器获取最大速度（如果没有则使用默认值）
        double max_speed = param_manager_ ? 
            param_manager_->declareAndGet<double>("follower.max_x_velocity", 1.0) : 1.0;
        
        if (max_speed > 0.0)
        {
            // 速度越快，lookahead 越远
            // 使用归一化速度，范围 [0, 1]
            double normalized_speed = std::min(1.0, speed / max_speed);
            velocity_factor = 1.0 + velocity_factor_weight * normalized_speed;
        }
    }
    
    // 2. 基于路径曲率的因子
    double curvature_factor = 1.0;
    if (path_.size() > start_idx + 2)
    {
        // 计算前方路径段的平均曲率
        double max_curvature = 0.0;
        const size_t lookahead_samples = std::min(static_cast<size_t>(10), path_.size() - start_idx - 1);
        
        for (size_t i = start_idx; i < start_idx + lookahead_samples && i < path_.size() - 2; ++i)
        {
            // 计算三点之间的曲率（使用向量叉积和点积）
            Eigen::Vector2d p1 = path_[i];
            Eigen::Vector2d p2 = path_[i + 1];
            Eigen::Vector2d p3 = path_[i + 2];
            
            Eigen::Vector2d v1 = p2 - p1;
            Eigen::Vector2d v2 = p3 - p2;
            
            double v1_norm = v1.norm();
            double v2_norm = v2.norm();
            
            if (v1_norm > 1e-6 && v2_norm > 1e-6)
            {
                // 计算转向角度（使用叉积的符号判断左转/右转）
                double cross_product = v1.x() * v2.y() - v1.y() * v2.x();
                double dot_product = v1.dot(v2);
                
                // 计算角度变化（弧度）
                double cos_angle = dot_product / (v1_norm * v2_norm);
                cos_angle = std::max(-1.0, std::min(1.0, cos_angle)); // 限制在 [-1, 1]
                double angle = std::acos(cos_angle);
                
                // 曲率 = 角度变化 / 平均路径长度
                // 使用叉积的绝对值来考虑转向的急缓程度
                double segment_length = (v1_norm + v2_norm) / 2.0;
                double curvature = angle / (segment_length + 1e-6);
                
                max_curvature = std::max(max_curvature, curvature);
            }
        }
        
        // 曲率越大，lookahead 越短
        // 使用反比例关系：curvature_factor = 1 / (1 + curvature * weight)
        curvature_factor = 1.0 / (1.0 + max_curvature * curvature_factor_weight);
    }
    
    // 3. 组合计算最终 lookahead
    double dynamic_lookahead = base_lookahead * velocity_factor * curvature_factor;
    
    // 限制在合理范围内
    dynamic_lookahead = std::max(min_lookahead, std::min(max_lookahead, dynamic_lookahead));
    
    return dynamic_lookahead;
}

// 执行紧急停止
void NavigationManager::emergencyStop()
{
    RCLCPP_WARN(node_->get_logger(), "紧急停止触发！");
    
    // 立即停止机器人
    stop();
    
    // 改变状态
    state_manager_->changeState(ControllerState::EMERGENCY_STOP);
    
    // 记录统计信息
    // stats_manager_->recordManualStop();
}

} // namespace ground_robot_planner
