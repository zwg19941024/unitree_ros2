#include "state_manager.h"

namespace ground_robot_planner
{

StateManager::StateManager(rclcpp::Node::SharedPtr node)
    : node_(node),
      current_state_(ControllerState::WAITING_TARGET),
      previous_state_(ControllerState::WAITING_TARGET),
      state_start_time_(node->now()),
      has_previous_state_(false)
{
}

ControllerState StateManager::getCurrentState() const
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    return current_state_;
}

void StateManager::changeState(ControllerState new_state)
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    
    // 验证状态转换
    if (!isValidTransitionInternal(current_state_, new_state)) {
        RCLCPP_WARN(node_->get_logger(), "无效的状态转换: %s -> %s", 
                    getStateString(current_state_).c_str(), 
                    getStateString(new_state).c_str());
        return;
    }
    
    // 记录状态变化
    previous_state_ = current_state_;
    has_previous_state_ = true;
    
    RCLCPP_INFO(node_->get_logger(), "状态转换: %s -> %s", 
                getStateString(current_state_).c_str(), 
                getStateString(new_state).c_str());
    
    current_state_ = new_state;
    state_start_time_ = node_->now();
    
    // 调用回调函数
    if (state_change_callback_) {
        state_change_callback_(previous_state_, current_state_);
    }
}

std::string StateManager::getStateString() const
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    return getStateString(current_state_);
}

std::string StateManager::getStateString(ControllerState state) const
{
    switch (state) {
        case ControllerState::WAITING_TARGET:
            return "WAITING_TARGET";
        case ControllerState::CLOUD_GLOBAL_PATH:
            return "CLOUD_GLOBAL_PATH";
        case ControllerState::PLANNING:
            return "PLANNING";
        case ControllerState::LOCAL_REPLANNING:
            return "LOCAL_REPLANNING";
        case ControllerState::FOLLOWING:
            return "FOLLOWING";
        case ControllerState::EMERGENCY_STOP:
            return "EMERGENCY_STOP";
        case ControllerState::BACK_OFF:
            return "BACK_OFF";
        case ControllerState::STOP:
            return "STOP";
        case ControllerState::IN_OBSTACLE:
            return "IN_OBSTACLE";
        case ControllerState::MOVE_FORWARD:
            return "MOVE_FORWARD";
        case ControllerState::TURN_LEFT:
            return "TURN_LEFT";
        case ControllerState::TURN_RIGHT:
            return "TURN_RIGHT";
        default:
            return "UNKNOWN";
    }
}

bool StateManager::hasStateHistory() const
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    return has_previous_state_;
}

ControllerState StateManager::getPreviousState() const
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    return previous_state_;
}

void StateManager::setStateChangeCallback(std::function<void(ControllerState, ControllerState)> callback)
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_change_callback_ = callback;
}

bool StateManager::isValidTransition(ControllerState from, ControllerState to) const
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    return isValidTransitionInternal(from, to);
}

rclcpp::Duration StateManager::getStateDuration() const
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    return node_->now() - state_start_time_;
}

void StateManager::resetStateTimer()
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_start_time_ = node_->now();
}

bool StateManager::isValidTransitionInternal(ControllerState from, ControllerState to) const
{
    // 定义有效的状态转换规则
    switch (from) {
        case ControllerState::WAITING_TARGET:
            return to == ControllerState::PLANNING || 
                   to == ControllerState::STOP ||
                   to == ControllerState::CLOUD_GLOBAL_PATH ||
                   to == ControllerState::MOVE_FORWARD ||
                   to == ControllerState::TURN_LEFT ||
                   to == ControllerState::TURN_RIGHT;
                   
        case ControllerState::PLANNING:
            return to == ControllerState::FOLLOWING || 
                   to == ControllerState::WAITING_TARGET ||
                   to == ControllerState::EMERGENCY_STOP;
                   
        case ControllerState::CLOUD_GLOBAL_PATH:
            return to == ControllerState::FOLLOWING || 
                   to == ControllerState::WAITING_TARGET;
                   
        case ControllerState::FOLLOWING:
            return to == ControllerState::LOCAL_REPLANNING || 
                   to == ControllerState::EMERGENCY_STOP ||
                   to == ControllerState::IN_OBSTACLE ||
                   to == ControllerState::WAITING_TARGET ||
                   to == ControllerState::PLANNING ||
                   to == ControllerState::CLOUD_GLOBAL_PATH ||
                   to == ControllerState::STOP;
                   
        case ControllerState::LOCAL_REPLANNING:
            return to == ControllerState::FOLLOWING || 
                   to == ControllerState::EMERGENCY_STOP ||
                   to == ControllerState::WAITING_TARGET;
                   
        case ControllerState::EMERGENCY_STOP:
            return to == ControllerState::BACK_OFF || 
                   to == ControllerState::WAITING_TARGET;
                   
        case ControllerState::BACK_OFF:
            return to == ControllerState::LOCAL_REPLANNING || 
                   to == ControllerState::WAITING_TARGET ||
                   to == ControllerState::STOP ||
                   to == ControllerState::PLANNING ||
                   to == ControllerState::CLOUD_GLOBAL_PATH;
                   
        case ControllerState::STOP:
            return to == ControllerState::WAITING_TARGET;
            
        case ControllerState::IN_OBSTACLE:
            return to == ControllerState::LOCAL_REPLANNING || 
                   to == ControllerState::WAITING_TARGET;
                   
        case ControllerState::MOVE_FORWARD:
            return to == ControllerState::PLANNING || 
                   to == ControllerState::WAITING_TARGET;
                   
        case ControllerState::TURN_LEFT:
        case ControllerState::TURN_RIGHT:
            return to == ControllerState::WAITING_TARGET;
            
        default:
            return false;
    }
}

} // namespace ground_robot_planner
