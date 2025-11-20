#include "parameter_manager.h"

namespace ground_robot_planner
{

ParameterManager::ParameterManager(rclcpp::Node::SharedPtr node)
    : node_(node)
{
}

bool ParameterManager::validateParameter(const std::string& name, const std::string& expected_type)
{
    if (!node_->has_parameter(name)) {
        RCLCPP_ERROR(node_->get_logger(), "Parameter '%s' not found", name.c_str());
        return false;
    }
    
    // 这里可以添加类型验证逻辑
    return true;
}

void ParameterManager::declareParameters(const std::unordered_map<std::string, std::string>& param_config)
{
    for (const auto& [name, type] : param_config) {
        if (!node_->has_parameter(name)) {
            // 根据类型声明参数
            if (type == "double") {
                node_->declare_parameter(name, 0.0);
            } else if (type == "int") {
                node_->declare_parameter(name, 0);
            } else if (type == "bool") {
                node_->declare_parameter(name, false);
            } else if (type == "string") {
                node_->declare_parameter(name, "");
            }
        }
    }
}

void ParameterManager::setParameterUpdateCallback(const std::string& name, std::function<void()> callback)
{
    update_callbacks_[name] = callback;
}

} // namespace ground_robot_planner
