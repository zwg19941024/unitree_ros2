// src/controller_node.cpp - 使用重构后代码的新节点
#include <rclcpp/rclcpp.hpp>
#include "controller.h"

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    
    try {
        // 创建并初始化新的控制器节点
        auto node = std::make_shared<ground_robot_planner::Controller>();
        node->init();
        
        RCLCPP_INFO(node->get_logger(), "新的控制器节点启动成功");
        
        // 运行控制器
        node->run();
        
    } catch (const std::exception& e) {
        RCLCPP_ERROR(rclcpp::get_logger("controller_node"), 
                    "控制器节点运行出错: %s", e.what());
        rclcpp::shutdown();
        return 1;
    }
    
    rclcpp::shutdown();
    return 0;
}
