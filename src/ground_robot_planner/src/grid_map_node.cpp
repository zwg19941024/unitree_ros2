// src/grid_map_node.cpp
#include <rclcpp/rclcpp.hpp>
#include "grid_map.h"

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    
    // 创建一个ROS 2节点
    auto node = std::make_shared<rclcpp::Node>("grid_map_node");
    // 将节点传递给GridMap
    auto grid_map_ = std::make_shared<ground_robot_planner::GridMap>(node);
    grid_map_->init(node);
    
    // 运行节点直到被杀死
    rclcpp::spin(node);
    
    rclcpp::shutdown();
    return 0;
}
