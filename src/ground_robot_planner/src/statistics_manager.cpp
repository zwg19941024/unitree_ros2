#include "statistics_manager.h"

namespace ground_robot_planner
{

StatisticsManager::StatisticsManager(rclcpp::Node::SharedPtr node)
    : node_(node)
{
    // 初始化统计文件
    createStatsFile();
}

void StatisticsManager::updateMovementStats(double distance, double dt, double current_speed)
{
    std::lock_guard<std::mutex> lock(movement_mutex_);
    
    rclcpp::Time current_time = node_->now();
    
    // 初始化跟踪统计
    if (!tracking_initialized_) {
        following_start_time_ = current_time;
        last_following_time_ = current_time;
        tracking_initialized_ = true;
        movement_stats_.is_moving = false;
        RCLCPP_INFO(node_->get_logger(), "开始路径跟踪统计");
        return;
    }
    
    // 累计距离
    movement_stats_.total_distance += distance;
    
    // 只在有速度时累计移动时间
    if (current_speed > movement_threshold_) {
        if (!movement_stats_.is_moving) {
            movement_stats_.is_moving = true;
            RCLCPP_DEBUG(node_->get_logger(), "开始移动，速度: %.3f m/s", current_speed);
        }
        movement_stats_.total_movement_time += dt;
    } else {
        if (movement_stats_.is_moving) {
            movement_stats_.is_moving = false;
            RCLCPP_DEBUG(node_->get_logger(), "停止移动，速度: %.3f m/s", current_speed);
        }
    }
    
    // 计算平均速度
    if (movement_stats_.total_movement_time > 0.0) {
        movement_stats_.average_speed = movement_stats_.total_distance / movement_stats_.total_movement_time;
    }
    
    // 更新最大速度
    if (current_speed > movement_stats_.max_speed_achieved) {
        movement_stats_.max_speed_achieved = current_speed;
    }
    
    last_following_time_ = current_time;
}

void StatisticsManager::resetMovementStats()
{
    std::lock_guard<std::mutex> lock(movement_mutex_);
    tracking_initialized_ = false;
    movement_stats_ = MovementStats{};
}

void StatisticsManager::recordPlanningAttempt(bool success)
{
    planning_stats_.total_attempts++;
    if (success) {
        planning_stats_.success_count++;
    } else {
        planning_stats_.failure_count++;
    }
    
    RCLCPP_INFO(node_->get_logger(), "规划统计 - 总次数: %d, 成功: %d, 失败: %d", 
                planning_stats_.total_attempts.load(), 
                planning_stats_.success_count.load(), 
                planning_stats_.failure_count.load());
}

void StatisticsManager::resetPlanningStats()
{
    planning_stats_.total_attempts = 0;
    planning_stats_.success_count = 0;
    planning_stats_.failure_count = 0;
}

void StatisticsManager::recordManualStop()
{
    stop_stats_.manual_stop_count++;
    RCLCPP_INFO(node_->get_logger(), "收到停止信号 (第 %d 次人为停止)", 
                stop_stats_.manual_stop_count.load());
}

void StatisticsManager::createStatsFile()
{
    // 生成带时间戳的文件名
    std::string timestamp = getCurrentTimestamp();
    stats_file_path_ = "robot_stats_" + timestamp + ".txt";
    
    // 创建文件并写入初始信息
    std::ofstream file(stats_file_path_);
    if (file.is_open()) {
        file << "=== 机器人运行统计文档 ===" << std::endl;
        file << "创建时间: " << timestamp << std::endl;
        file << "=================================" << std::endl;
        file << std::endl;
        file.close();
        RCLCPP_INFO(node_->get_logger(), "统计文档已创建: %s", stats_file_path_.c_str());
    } else {
        RCLCPP_ERROR(node_->get_logger(), "无法创建统计文档: %s", stats_file_path_.c_str());
    }
}

void StatisticsManager::updateStatsFile(const std::string& event_type)
{
    if (stats_file_path_.empty()) {
        RCLCPP_WARN(node_->get_logger(), "统计文档路径为空，跳过更新");
        return;
    }
    
    logStatsToFile(event_type);
}

StatisticsManager::MovementStats StatisticsManager::getMovementStats() const
{
    std::lock_guard<std::mutex> lock(movement_mutex_);
    return movement_stats_;
}

StatisticsManager::PlanningStats StatisticsManager::getPlanningStats() const
{
    return planning_stats_;
}

StatisticsManager::StopStats StatisticsManager::getStopStats() const
{
    return stop_stats_;
}

std::string StatisticsManager::getCurrentTimestamp()
{
    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        now.time_since_epoch()) % 1000;
    
    std::stringstream ss;
    ss << std::put_time(std::localtime(&time_t), "%Y%m%d_%H%M%S");
    ss << "_" << std::setfill('0') << std::setw(3) << ms.count();
    return ss.str();
}

void StatisticsManager::logStatsToFile(const std::string& event_type)
{
    std::ofstream file(stats_file_path_, std::ios::app);
    if (file.is_open()) {
        std::string timestamp = getCurrentTimestamp();
        file << "[" << timestamp << "] " << event_type << " 事件统计:" << std::endl;
        
        // 移动统计
        auto movement_stats = getMovementStats();
        file << "  总距离: " << std::fixed << std::setprecision(2) << movement_stats.total_distance << " m" << std::endl;
        file << "  移动时间: " << std::fixed << std::setprecision(2) << movement_stats.total_movement_time 
             << " s (" << std::fixed << std::setprecision(2) << movement_stats.total_movement_time / 60.0 << " 分钟)" << std::endl;
        file << "  平均速度: " << std::fixed << std::setprecision(2) << movement_stats.average_speed << " m/s" << std::endl;
        file << "  最大速度: " << std::fixed << std::setprecision(2) << movement_stats.max_speed_achieved << " m/s" << std::endl;
        
        // 停止统计
        auto stop_stats = getStopStats();
        file << "  人为停止次数: " << stop_stats.manual_stop_count.load() << std::endl;
        
        // 规划统计
        auto planning_stats = getPlanningStats();
        file << "  机器人端上路径规划总次数: " << planning_stats.total_attempts.load() << std::endl;
        file << "  机器人端上路径规划成功次数: " << planning_stats.success_count.load() << std::endl;
        file << "  机器人端上路径规划失败次数: " << planning_stats.failure_count.load() << std::endl;
        
        // 成功率
        int total = planning_stats.total_attempts.load();
        int success = planning_stats.success_count.load();
        double success_rate = total > 0 ? (double)success / total * 100.0 : 0.0;
        file << "  成功率: " << std::fixed << std::setprecision(1) << success_rate << "%" << std::endl;
        
        file << "---------------------------------" << std::endl;
        file << std::endl;
        file.close();
        RCLCPP_INFO(node_->get_logger(), "统计文档已更新: %s", stats_file_path_.c_str());
    } else {
        RCLCPP_ERROR(node_->get_logger(), "无法更新统计文档: %s", stats_file_path_.c_str());
    }
}

} // namespace ground_robot_planner
