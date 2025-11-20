// src/navigation_manager_node.cpp - 直接使用NavigationManager的节点
#include <rclcpp/rclcpp.hpp>
#include "navigation_manager.h"

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    
    try {
        // 创建ROS节点
        auto ros_node = std::make_shared<rclcpp::Node>("navigation_manager");
        
        // 创建并初始化导航管理器
        auto node = std::make_shared<ground_robot_planner::NavigationManager>(ros_node);
        node->init();
        
        RCLCPP_INFO(ros_node->get_logger(), "导航管理器节点启动成功");
        
        // 运行导航管理器
        node->run();
        
    } catch (const std::exception& e) {
        RCLCPP_ERROR(rclcpp::get_logger("navigation_manager_node"), 
                    "导航管理器节点运行出错: %s", e.what());
        rclcpp::shutdown();
        return 1;
    }
    
    rclcpp::shutdown();
    return 0;
}
