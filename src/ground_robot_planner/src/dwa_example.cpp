/**
 * @file dwa_example.cpp
 * @brief DWA算法使用示例
 * 
 * 展示如何在现有导航系统中集成DWA算法
 */

#include "dwa.h"
#include "rclcpp/rclcpp.hpp"
#include <vector>
#include <iostream>

using namespace ground_robot_planner;

/**
 * @brief DWA算法使用示例
 */
class DWAExample
{
public:
    DWAExample() : node_(rclcpp::Node::make_shared("dwa_example"))
    {
        // 初始化DWA算法
        dwa_ = std::make_shared<DWA>(node_);
        dwa_->init();
        
        // 设置目标点
        Eigen::Vector2d goal(10.0, 5.0);
        dwa_->setGoal(goal);
        
        RCLCPP_INFO(node_->get_logger(), "DWA示例初始化完成");
    }
    
    /**
     * @brief 运行DWA算法示例
     */
    void runExample()
    {
        // 模拟机器人状态
        RobotState current_state(0.0, 0.0, 0.0, 0.5, 0.0);
        
        // 模拟全局路径
        std::vector<Eigen::Vector2d> global_path;
        global_path.emplace_back(2.0, 1.0);
        global_path.emplace_back(4.0, 2.0);
        global_path.emplace_back(6.0, 3.0);
        global_path.emplace_back(8.0, 4.0);
        global_path.emplace_back(10.0, 5.0);
        
        // 模拟障碍物
        std::vector<Eigen::Vector2d> obstacles;
        obstacles.emplace_back(3.0, 1.5);
        obstacles.emplace_back(5.0, 2.5);
        obstacles.emplace_back(7.0, 3.5);
        
        // 运行DWA算法
        for (int step = 0; step < 100; ++step)
        {
            // 计算控制指令
            ControlCommand cmd = dwa_->computeControlCommand(
                current_state, global_path, obstacles);
            
            // 更新机器人状态（简单的运动学模型）
            current_state.x += cmd.v * std::cos(current_state.theta) * 0.1;
            current_state.y += cmd.v * std::sin(current_state.theta) * 0.1;
            current_state.theta += cmd.omega * 0.1;
            
            // 角度归一化
            while (current_state.theta > M_PI) current_state.theta -= 2.0 * M_PI;
            while (current_state.theta < -M_PI) current_state.theta += 2.0 * M_PI;
            
            // 打印状态
            if (step % 10 == 0)
            {
                RCLCPP_INFO(node_->get_logger(), 
                    "步骤 %d: 位置(%.2f, %.2f), 朝向%.2f, 控制指令(v=%.2f, ω=%.2f)",
                    step, current_state.x, current_state.y, current_state.theta,
                    cmd.v, cmd.omega);
            }
            
            // 检查是否到达目标
            if (dwa_->isGoalReached(current_state, 0.5))
            {
                RCLCPP_INFO(node_->get_logger(), "已到达目标！");
                break;
            }
        }
    }

private:
    rclcpp::Node::SharedPtr node_;
    std::shared_ptr<DWA> dwa_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    
    DWAExample example;
    example.runExample();
    
    rclcpp::shutdown();
    return 0;
}
