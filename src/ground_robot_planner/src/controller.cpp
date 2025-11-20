// src/controller_new.cpp - 重构后的简化版Controller
#include "controller.h"

namespace ground_robot_planner
{

Controller::Controller()
    : Node("controller")
{
}

void Controller::init()
{
    RCLCPP_INFO(this->get_logger(), "初始化新的控制器...");
    
    try {
        // 创建导航管理器
        navigation_manager_ = std::make_shared<NavigationManager>(shared_from_this());
        navigation_manager_->init();
       
        RCLCPP_INFO(this->get_logger(), "新控制器初始化完成");
    }
    catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "初始化过程中发生异常: %s", e.what());
        throw;
    }
}

void Controller::run()
{
    RCLCPP_INFO(this->get_logger(), "启动新控制器主循环...");
    
    if (!navigation_manager_) {
        RCLCPP_ERROR(this->get_logger(), "导航管理器未初始化");
        return;
    }
    
    // 启动导航管理器
    navigation_manager_->run();
}

bool Controller::setGoal(const Eigen::Vector2d& goal)
{
    if (navigation_manager_) {
        return navigation_manager_->setGoal(goal);
    }
    return false;
}

void Controller::stop()
{
    if (navigation_manager_) {
        navigation_manager_->stop();
    }
}

void Controller::pause()
{
    if (navigation_manager_) {
        navigation_manager_->pause();
    }
}

void Controller::resume()
{
    if (navigation_manager_) {
        navigation_manager_->resume();
    }
}

ControllerState Controller::getCurrentState() const
{
    if (navigation_manager_) {
        return navigation_manager_->getCurrentState();
    }
    return ControllerState::WAITING_TARGET;
}

std::string Controller::getStateString() const
{
    if (navigation_manager_) {
        return navigation_manager_->getStateString();
    }
    return "UNKNOWN";
}

void Controller::printStatistics() const
{
    if (navigation_manager_) {
        navigation_manager_->printStatistics();
    }
}

} // namespace ground_robot_planner
