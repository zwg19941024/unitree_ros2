// src/astar_planner.cpp
#include "astar_planner.h"
#include <algorithm>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <queue> // 用于 BFS 计算距离场
#include <cmath> // 用于 std::hypot, std::ceil
#include <limits> // For std::numeric_limits
#include <unordered_map> // For came_from in A*
#include <unordered_set> // For closed_set in A*

namespace ground_robot_planner {

AStarPlanner::AStarPlanner(rclcpp::Node::SharedPtr node) 
    : node_(node), 
      logger_(node->get_logger()),
      robot_radius_(0.5),         // 默认机器人半径
      robot_radius_cells_(0.25),
      safety_margin_(0.0),        // 默认安全裕度
      obstacle_cost_weight_(100.0), // 默认障碍物代价权重
      resolution_(0.2),             // 默认分辨率
      max_lookahead_distance_(1.5),  // 默认最大前瞻距离
      direction_consistency_weight_(2.0)  // 默认方向一致性权重
{
    // --- 声明参数 ---
    node_->declare_parameter("planner.robot_radius", 0.2); // 机器人半径 (米)
    node_->declare_parameter("planner.safety_margin", 0.1); // 额外安全距离 (米)
    node_->declare_parameter("planner.obstacle_cost_weight", 10.0); // 障碍物距离代价的权重因子
    node_->declare_parameter("planner.control_point_spacing", 1.0); // 控制点间距(如果仍需生成)
    node_->declare_parameter("planner.max_lookahead_distance", 1.5); // 最大前瞻距离
    node_->declare_parameter("planner.direction_consistency_weight", 2.0); // 方向一致性权重，用于避免左右摇摆

    // --- 创建发布器 ---
    path_pub_global_ = node_->create_publisher<nav_msgs::msg::Path>("global_planned_path_filtered", 1);
    path_pub_local_ = node_->create_publisher<nav_msgs::msg::Path>("local_planned_path_filtered", 1);
    control_points_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>("control_points_filtered", 1);
    explored_nodes_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>("explored_nodes_filtered", 1);
    distance_field_pub_ = node_->create_publisher<nav_msgs::msg::OccupancyGrid>("distance_field_vis_filtered", 1); // 可视化距离场

    RCLCPP_INFO(logger_, "A* Planner 构造完成.");
}

void AStarPlanner::init(std::shared_ptr<GridMap> grid_map) {
    grid_map_ = grid_map;
    
    // --- 获取参数 ---
    robot_radius_ = node_->get_parameter("planner.robot_radius").as_double();
    safety_margin_ = node_->get_parameter("planner.safety_margin").as_double();
    obstacle_cost_weight_ = node_->get_parameter("planner.obstacle_cost_weight").as_double();
    control_point_spacing_ = node_->get_parameter("planner.control_point_spacing").as_double(); // 如果需要
    max_lookahead_distance_ = node_->get_parameter("planner.max_lookahead_distance").as_double();
    direction_consistency_weight_ = node_->get_parameter("planner.direction_consistency_weight").as_double();

    // 获取地图分辨率
    if (!grid_map_) {
         RCLCPP_ERROR(logger_, "GridMap 指针为空!");
         throw std::runtime_error("GridMap pointer is null in AStarPlanner::init");
    }
    resolution_ = grid_map_->getResolution();
    if (resolution_ <= 0) {
         RCLCPP_ERROR(logger_, "无效的地图分辨率: %f", resolution_);
         throw std::runtime_error("Invalid map resolution");
    }

    // 计算栅格单位的机器人半径（包含安全裕度）
    robot_radius_cells_ = static_cast<int>(std::ceil((robot_radius_ + safety_margin_) / resolution_));

    RCLCPP_INFO(logger_, "A* Planner 初始化完成:");
    RCLCPP_INFO(logger_, "  Robot Radius (m): %.2f (Cells: %d, incl. Safety Margin: %.2f)",
                robot_radius_, robot_radius_cells_, safety_margin_);
    RCLCPP_INFO(logger_, "  Obstacle Cost Weight: %.2f", obstacle_cost_weight_);
    RCLCPP_INFO(logger_, "  Map Resolution (m/cell): %.3f", resolution_);
    RCLCPP_INFO(logger_, "  Control Point Spacing (m): %.2f", control_point_spacing_); // 如果需要
    RCLCPP_INFO(logger_, "  Max Lookahead Distance (m): %.2f", max_lookahead_distance_);
}


// --- 碰撞检测 (替代旧的 isValidNode) ---
bool AStarPlanner::checkCollision(int x, int y, const nav_msgs::msg::OccupancyGrid &map) {
    // 检查中心点是否在地图内
    if (x < 0 || x >= static_cast<int>(map.info.width) || y < 0 || y >= static_cast<int>(map.info.height)) {
        return true; // 中心点在地图外，视为碰撞
    }

    // 检查以 (x, y) 为中心，半径为 robot_radius_cells_ 的圆形区域
    for (int dx = -robot_radius_cells_; dx <= robot_radius_cells_; ++dx) {
        for (int dy = -robot_radius_cells_; dy <= robot_radius_cells_; ++dy) {
            // 使用圆形检查，更精确
            if (std::hypot(dx, dy) > robot_radius_cells_) {
                continue;
            }

            int nx = x + dx;
            int ny = y + dy;
            
            // 检查邻居点是否在地图内
            if (nx < 0 || nx >= static_cast<int>(map.info.width) || ny < 0 || ny >= static_cast<int>(map.info.height)) {
                return true; // 机器人部分区域在地图外，视为碰撞
            }

            // 检查邻居点是否是障碍物
            int nidx = ny * map.info.width + nx;
            if (nidx >= 0 && nidx < map.data.size()) { // 增加索引边界检查
                if (map.data[nidx] > 50) { // 假设占用值 > 50 为障碍物
                    return true; // 检测到碰撞
                }
            } else {
                 RCLCPP_WARN(logger_, "Collision check index out of bounds: nidx=%d, map_size=%zu", nidx, map.data.size());
                 return true; // 索引越界视为碰撞
            }
        }
    }
    return false; // 无碰撞
}


// --- 计算障碍物距离场 ---
std::vector<float> AStarPlanner::calculateDistanceField(const nav_msgs::msg::OccupancyGrid &map) {
    int width = map.info.width;
    int height = map.info.height;
    size_t map_size = width * height;
    std::vector<float> distance_field(map_size, std::numeric_limits<float>::max());
    std::queue<std::pair<int, int>> q;

    // 1. 初始化队列，将所有障碍物单元距离设为0并加入队列
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            int idx = y * width + x;
            if (map.data[idx] > 50) { // 是障碍物
                distance_field[idx] = 0.0f;
                q.push({x, y});
            }
        }
    }

    // 2. 执行 BFS 计算距离
    while (!q.empty()) {
        std::pair<int, int> current = q.front();
        q.pop();
        int cx = current.first;
        int cy = current.second;
        int current_idx = cy * width + cx;

        // 检查8个邻居
        for (int i = 0; i < 8; ++i) {
            int nx = cx + dx_[i];
            int ny = cy + dy_[i];
            int next_idx = ny * width + nx;

            // 检查边界
            if (nx >= 0 && nx < width && ny >= 0 && ny < height) {
                // 计算到邻居的新距离
                float new_dist = distance_field[current_idx] + costs_[i]; // 使用栅格距离
                // 如果找到了更短的距离
                if (new_dist < distance_field[next_idx]) {
                    distance_field[next_idx] = new_dist;
                    q.push({nx, ny});
                }
            }
        }
    }

     // --- 可视化距离场 (可选) ---
     if (distance_field_pub_->get_subscription_count() > 0) {
        auto dist_map_msg = std::make_unique<nav_msgs::msg::OccupancyGrid>(map); // 复制元数据
        float max_dist = 0.0f;
        for(float dist : distance_field) {
            if (dist < std::numeric_limits<float>::max() && dist > max_dist) {
                max_dist = dist;
            }
        }
        max_dist = std::max(max_dist, 1.0f); // 防止除零

        for (size_t i = 0; i < map_size; ++i) {
            if (distance_field[i] == 0.0f) { // 障碍物
                dist_map_msg->data[i] = 100;
            } else if (distance_field[i] < std::numeric_limits<float>::max()) { // 可达空间
                // 将距离归一化到 0-99
                 dist_map_msg->data[i] = static_cast<int8_t>(std::max(0.0, 99.0 * (1.0 - distance_field[i] / max_dist)));
            } else { // 不可达
                dist_map_msg->data[i] = -1; // 未知
            }
        }
        distance_field_pub_->publish(std::move(dist_map_msg));
     }

    return distance_field;
}

// --- 计算障碍物代价 ---
double AStarPlanner::calculateObstacleCost(int x, int y, const std::vector<float>& distance_field, int grid_width) {
    int idx = y * grid_width + x;
    if (idx < 0 || idx >= distance_field.size()) {
        return obstacle_cost_weight_ * 10.0; // 越界，给一个高代价
    }

    float dist = distance_field[idx];

    // 如果距离非常小（接近障碍物），给一个非常高的代价
    if (dist <= robot_radius_cells_ + 1.0f ) {
         double factor = std::max(0.0, static_cast<double>(robot_radius_cells_) + 1.0 - dist);
         return obstacle_cost_weight_ * factor * factor; // 二次惩罚
    }
    // 距离稍远，代价逐渐减小
    return obstacle_cost_weight_ / (dist + 1.0); // 反比代价，加1避免除零
}

// --- 计算启发式函数 (欧几里得距离) ---
double AStarPlanner::calculateHeuristic(int x1, int y1, int x2, int y2) {
    return std::hypot(x1 - x2, y1 - y2);
}

// --- 设置上一次路径，用于路径一致性 ---
void AStarPlanner::setPreviousPath(const std::vector<Eigen::Vector2d>& previous_path) {
    previous_path_ = previous_path;
}

// --- 计算方向一致性代价 ---
double AStarPlanner::calculateDirectionConsistencyCost(int from_x, int from_y, int to_x, int to_y) {
    if (previous_path_.empty() || direction_consistency_weight_ <= 0.0) {
        return 0.0;  // 如果没有上一次路径或权重为0，不增加代价
    }
    
    // 计算当前移动方向（从 from 到 to）
    Eigen::Vector2d current_dir(to_x - from_x, to_y - from_y);
    double current_dir_norm = current_dir.norm();
    if (current_dir_norm < 1e-6) {
        return 0.0;
    }
    current_dir.normalize();
    
    // 查找上一次路径中与当前位置最接近的点
    double min_dist = std::numeric_limits<double>::max();
    size_t closest_idx = 0;
    
    // 将栅格坐标转换为世界坐标
    Eigen::Vector3d from_pos = grid_map_->indexToPos(Eigen::Vector3i(from_x, from_y, 0));
    Eigen::Vector2d from_pos_2d(from_pos.x(), from_pos.y());
    
    for (size_t i = 0; i < previous_path_.size(); ++i) {
        double dist = (previous_path_[i] - from_pos_2d).norm();
        if (dist < min_dist) {
            min_dist = dist;
            closest_idx = i;
        }
    }
    
    // 如果距离太远，不应用一致性代价（可能是新的路径段）
    const double max_consistency_distance = resolution_ * 5.0;  // 5个栅格的距离
    if (min_dist > max_consistency_distance) {
        return 0.0;
    }
    
    // 计算上一次路径在最近点的方向
    if (closest_idx < previous_path_.size() - 1) {
        Eigen::Vector2d prev_dir = previous_path_[closest_idx + 1] - previous_path_[closest_idx];
        double prev_dir_norm = prev_dir.norm();
        if (prev_dir_norm > 1e-6) {
            prev_dir.normalize();
            
            // 计算方向差异（使用点积，范围 [-1, 1]）
            double dot_product = current_dir.dot(prev_dir);
            dot_product = std::max(-1.0, std::min(1.0, dot_product));  // 限制范围
            
            // 方向差异越大，代价越高
            // dot_product = 1 表示方向相同（代价为0）
            // dot_product = -1 表示方向相反（代价最大）
            double direction_diff = 1.0 - dot_product;  // 范围 [0, 2]
            
            // 返回方向一致性代价（方向越不一致，代价越高）
            return direction_consistency_weight_ * direction_diff;
        }
    }
    
    return 0.0;
}

// --- 清理 A* 内部状态 ---
void AStarPlanner::clear() {
    while (!open_list_.empty()) {
        open_list_.pop();
    }
    closed_list_.clear();
    g_cost_map_.clear();
}

// --- 核心 A* 实现 ---
bool AStarPlanner::planAStarCore(const Eigen::Vector3i &start_idx, const Eigen::Vector3i &goal_idx,
                                 const nav_msgs::msg::OccupancyGrid &map,
                                 const std::vector<float>& distance_field,
                                 std::vector<std::pair<int, int>> &path_indices)
{
    clear(); // 清理状态

    // 创建起始节点
    AStarNode start_node(start_idx.x(), start_idx.y());
    start_node.g_cost = 0;
    start_node.h_cost = calculateHeuristic(start_idx.x(), start_idx.y(), goal_idx.x(), goal_idx.y());
    start_node.obs_cost = 0.0;//calculateObstacleCost(start_idx.x(), start_idx.y(), distance_field, map.info.width);
    start_node.f_cost = start_node.g_cost + start_node.h_cost + start_node.obs_cost;
    start_node.parent_x = -1;
    start_node.parent_y = -1;
    RCLCPP_INFO(logger_, "h_cost: %f", start_node.h_cost);
    RCLCPP_INFO(logger_, "obs_cost: %f", start_node.obs_cost);
    RCLCPP_INFO(logger_, "g_cost: %f", start_node.g_cost);
    RCLCPP_INFO(logger_, "f_cost: %f", start_node.f_cost);
    RCLCPP_INFO(logger_, "start_idx: %d, %d", start_idx.x(), start_idx.y());
    RCLCPP_INFO(logger_, "goal_idx: %d, %d", goal_idx.x(), goal_idx.y());

    // 将起始节点加入开放列表和 g_cost_map
    open_list_.push(start_node);
    g_cost_map_[std::make_pair(start_idx.x(), start_idx.y())] = start_node.g_cost;
    // explored_nodes_[std::make_pair(start_idx.x(), start_idx.y())] = start_node; // for visualization
    
    bool found_path = false;
    
    while (!open_list_.empty()) {
        // 获取 f_cost 最小的节点
        AStarNode current = open_list_.top();
        open_list_.pop();
        
        auto current_key = std::make_pair(current.x, current.y);

        // 如果已经在 closed_list 中，则跳过 (这不应该发生，因为我们下面会检查)
        if (closed_list_.count(current_key)) {
            continue;
        }

        // 将当前节点加入 closed_list
        closed_list_[current_key] = current;
        // explored_nodes_[current_key] = current; // for visualization

        // 检查是否到达目标
        if (current.x == goal_idx.x() && current.y == goal_idx.y()) {
            found_path = true;
            RCLCPP_INFO(logger_, "A* 找到目标!");
            break; // 找到路径
        }

        // 探索邻居
        for (int i = 0; i < 8; ++i) {
            int nx = current.x + dx_[i];
            int ny = current.y + dy_[i];
            auto neighbor_key = std::make_pair(nx, ny);
            
            // 检查邻居是否在地图内
            if (nx < 0 || nx >= static_cast<int>(map.info.width) || ny < 0 || ny >= static_cast<int>(map.info.height)) {
                continue;
            }
            
            // 检查邻居是否发生碰撞
            if (checkCollision(nx, ny, map)) {
                continue;
            }
            
            // 如果邻居已经在 closed_list 中，跳过
            if (closed_list_.count(neighbor_key)) {
                continue;
            }

            // 计算到达邻居的 g_cost
            double base_g_cost = current.g_cost + costs_[i];
            
            // 计算方向一致性代价（避免左右摇摆）
            double direction_cost = calculateDirectionConsistencyCost(current.x, current.y, nx, ny);
            
            // g_cost 包含方向一致性代价，方向不一致会增加路径代价
            double tentative_g_cost = base_g_cost + direction_cost;

            // 检查是否是第一次访问或找到了更优路径
            // 注意：这里比较的是包含方向一致性代价的 g_cost
            if (!g_cost_map_.count(neighbor_key) || tentative_g_cost < g_cost_map_[neighbor_key]) {
                // 更新 g_cost（包含方向一致性代价）
                g_cost_map_[neighbor_key] = tentative_g_cost;

                // 计算 h_cost 和 obs_cost
                double h_cost = calculateHeuristic(nx, ny, goal_idx.x(), goal_idx.y());
                double obs_cost = calculateObstacleCost(nx, ny, distance_field, map.info.width);
                // f_cost = g_cost + h_cost + obs_cost（direction_cost 已包含在 g_cost 中）
                double f_cost = tentative_g_cost + h_cost + obs_cost;

                // 创建邻居节点
                AStarNode neighbor(nx, ny);
                neighbor.g_cost = tentative_g_cost;
                neighbor.h_cost = h_cost;
                neighbor.obs_cost = obs_cost;
                neighbor.f_cost = f_cost;
                neighbor.parent_x = current.x;
                neighbor.parent_y = current.y;
                
                // 加入开放列表
                open_list_.push(neighbor);
                // explored_nodes_[neighbor_key] = neighbor; // for visualization
            }
        }
    }

    publishExploredNodes(); // 可视化探索过的节点

    if (found_path) {
        // 重建路径索引
        path_indices.clear();
        std::pair<int, int> current_idx = std::make_pair(goal_idx.x(), goal_idx.y());
        while(current_idx.first != -1) {
            path_indices.push_back(current_idx);
            auto it = closed_list_.find(current_idx);
            if (it == closed_list_.end()) break; // 安全检查
            current_idx = std::make_pair(it->second.parent_x, it->second.parent_y);
        }
        std::reverse(path_indices.begin(), path_indices.end());
        return true;
    } else {
        RCLCPP_WARN(logger_, "A* Core 未能找到路径");
        return false;
    }
}


// --- 重建路径 (从栅格索引到世界坐标) ---
std::vector<Eigen::Vector2d> AStarPlanner::reconstructPath(const std::pair<int, int>& goal_idx) {
    std::vector<Eigen::Vector2d> path;
    std::pair<int, int> current_idx = goal_idx;

    while (current_idx.first != -1 && current_idx.second != -1) {
        Eigen::Vector3d world_pos = grid_map_->indexToPos(Eigen::Vector3i(current_idx.first, current_idx.second, 0));
        path.push_back(Eigen::Vector2d(world_pos.x(), world_pos.y()));

        auto it = closed_list_.find(current_idx);
        if (it == closed_list_.end() || (it->second.parent_x == -1 && it->second.parent_y == -1)) {
             // 到达起点或找不到父节点
             if (it != closed_list_.end() && !(it->second.parent_x == -1 && it->second.parent_y == -1)) {
                RCLCPP_ERROR(logger_, "Reconstruct path failed: node (%d, %d) not found in closed list!", current_idx.first, current_idx.second);
             }
            break;
        }
        current_idx = std::make_pair(it->second.parent_x, it->second.parent_y);
    }

    std::reverse(path.begin(), path.end());
    return path;
}


// --- 全局规划 ---
bool AStarPlanner::planGlobal(const Eigen::Vector2d &start, const Eigen::Vector2d &goal,
                            std::vector<Eigen::Vector2d> &path, Eigen::Vector2d &adjusted_goal)
{
    RCLCPP_INFO(logger_, "开始全局规划...");
    if (!grid_map_) {
        RCLCPP_ERROR(logger_, "GridMap 未初始化!");
        return false;
    }
    
    // 1. 获取地图
    nav_msgs::msg::OccupancyGrid map = grid_map_->getInflated2DMap();
    if (map.info.width == 0 || map.info.height == 0) {
        RCLCPP_ERROR(logger_, "获取到的地图无效 (尺寸为0)!");
        return false;
    }
     RCLCPP_INFO(logger_, "获取地图完成: %dx%d", map.info.width, map.info.height);

    // 2. 计算距离场
    std::vector<float> distance_field = calculateDistanceField(map);
    RCLCPP_INFO(logger_, "计算距离场完成.");

    // 3. 转换坐标并检查有效性
    Eigen::Vector3i start_idx = grid_map_->posToIndex(Eigen::Vector3d(start.x(), start.y(), 0.0));
    Eigen::Vector3i goal_idx = grid_map_->posToIndex(Eigen::Vector3d(goal.x(), goal.y(), 0.0));
    Eigen::Vector3i original_goal_idx = goal_idx; // 保存原始目标索引

    // 检查起点
    // if (checkCollision(start_idx.x(), start_idx.y(), map)) {
    //      RCLCPP_ERROR(logger_, "全局规划失败: 起点 (%.2f, %.2f) -> (%d, %d) 处发生碰撞!", start.x(), start.y(), start_idx.x(), start_idx.y());
    //      // 尝试寻找起点附近的可行点？目前先报错返回
    //      return false;
    // }

    // 检查/调整终点
    bool goal_adjusted = false;
    if (checkCollision(goal_idx.x(), goal_idx.y(), map)) {
        RCLCPP_WARN(logger_, "全局规划: 目标点 (%.2f, %.2f) -> (%d, %d) 处发生碰撞，尝试寻找附近可行点...",
                  goal.x(), goal.y(), goal_idx.x(), goal_idx.y());
        if (!findNearbyValidGoal(start_idx, original_goal_idx, map, distance_field, goal_idx)) {
             RCLCPP_ERROR(logger_, "全局规划失败: 无法在目标点附近找到可行点!");
             return false;
        }
        goal_adjusted = true;
        Eigen::Vector3d adjusted_goal_3d = grid_map_->indexToPos(goal_idx);
        adjusted_goal = Eigen::Vector2d(adjusted_goal_3d.x(), adjusted_goal_3d.y());
        RCLCPP_INFO(logger_, "找到新的有效目标点: (%d, %d) -> (%.2f, %.2f)", goal_idx.x(), goal_idx.y(), adjusted_goal.x(), adjusted_goal.y());
    } else {
        adjusted_goal = goal; // 原始目标有效
    }


    // 4. 调用核心 A*
    std::vector<std::pair<int, int>> path_indices;
    bool success = planAStarCore(start_idx, goal_idx, map, distance_field, path_indices);

    if (success) {
        // 5. 重建路径
        path = reconstructPath(path_indices.back()); // 使用索引重建
        RCLCPP_INFO(logger_, "全局路径重建完成，点数: %zu", path.size());

        // 6. 平滑路径 (可选)
        path = smoothPath(path);
        RCLCPP_INFO(logger_, "全局路径平滑完成.");

        // 7. 发布路径
        publishPath(path, "global_planned_path");

        RCLCPP_INFO(logger_, "全局规划成功!");
        return true;
    } else {
        RCLCPP_ERROR(logger_, "全局规划失败: A*未能找到路径!");
    return false;
    }
}

// --- 局部规划 ---
bool AStarPlanner::planLocal(const Eigen::Vector2d &start,
                           const std::vector<Eigen::Vector2d>& global_path,
                           size_t current_path_index,
                           std::vector<Eigen::Vector2d> &local_path,
                           size_t &target_path_index)
{
     RCLCPP_INFO(logger_, "开始局部规划...");
     if (!grid_map_) {
        RCLCPP_ERROR(logger_, "GridMap 未初始化!");
        return false;
     }
     if (global_path.empty()) {
        RCLCPP_ERROR(logger_, "全局路径为空!");
        return false;
     }

     // 1. 获取地图和距离场
     nav_msgs::msg::OccupancyGrid map = grid_map_->getInflated2DMap();
     if (map.info.width == 0 || map.info.height == 0) {
        RCLCPP_ERROR(logger_, "局部规划: 获取地图和距离场失败!");
        return false;
     }
     std::vector<float> distance_field = calculateDistanceField(map);
     RCLCPP_INFO(logger_, "局部规划: 获取地图和距离场完成.");

     // 2. 确定局部目标点
     Eigen::Vector2d local_goal;
     Eigen::Vector3d local_goal_3d;
     bool found_local_goal = false;
     double dist_traveled = 0.0;
     // 从当前目标点索引开始向前查找
     RCLCPP_INFO(logger_, "局部规划: 开始查找局部目标点");
     RCLCPP_INFO(logger_, "当前目标点索引: %zu", current_path_index);
     RCLCPP_INFO(logger_, "全局路径大小: %zu", global_path.size());
     // 修复：确保不会越界访问
     for (size_t i = current_path_index; i < global_path.size() - 1; ++i) {
        Eigen::Vector3i test_idx = grid_map_->posToIndex(Eigen::Vector3d(global_path[i+1].x(), global_path[i+1].y(), 0.0));
        if (!checkCollision(test_idx.x(), test_idx.y(), map)) {
            local_goal = global_path[i+1];
            target_path_index = i+1;
            found_local_goal = true;
            RCLCPP_INFO(logger_, "局部规划: 找到安全的局部目标点 (%.2f, %.2f) 在原路径索引 %zu", 
                    local_goal.x(), local_goal.y(), i+1);
            break;
        } else {
            const int search_radius = 3;
            for (int dx = -search_radius; dx <= search_radius; ++dx) {
                for (int dy = -search_radius; dy <= search_radius; ++dy) {
                    if (dx*dx + dy*dy <= search_radius*search_radius) {
                        if (!checkCollision(test_idx.x() + dx, test_idx.y() + dy, map)) {
                            local_goal_3d = grid_map_->indexToPos(Eigen::Vector3i(test_idx.x() + dx, test_idx.y() + dy, 0.0));
                            local_goal = Eigen::Vector2d(local_goal_3d.x(), local_goal_3d.y());
                            target_path_index = i+1;
                            found_local_goal = true;
                            RCLCPP_INFO(logger_, "局部规划: 找到安全的局部目标点 (%.2f, %.2f) 在原路径索引 %zu", 
                                    local_goal.x(), local_goal.y(), i+1);
                            break;
                        }
                    }
                }
                if (found_local_goal) break;
            }
        }
        if (found_local_goal) break;
     }

     // 如果找不到合适的前瞻点，尝试使用路径终点（如果有效）
     if (!found_local_goal) {
        RCLCPP_ERROR(logger_, "局部规划失败: 无法在原路径上找到有效的局部目标点");
        return false;
     }

     // 3. 转换坐标并检查有效性
     Eigen::Vector3i start_idx = grid_map_->posToIndex(Eigen::Vector3d(start.x(), start.y(), 0.0));
     Eigen::Vector3i goal_idx = grid_map_->posToIndex(Eigen::Vector3d(local_goal.x(), local_goal.y(), 0.0));

    //  if (checkCollision(start_idx.x(), start_idx.y(), map)) {
    //      RCLCPP_ERROR(logger_, "局部规划失败: 当前起点 (%.2f, %.2f) 处发生碰撞!", start.x(), start.y());
    //      return false;
    //  }
     // 局部目标点在上面已经检查过了

     // 4. 调用核心 A*
     std::vector<std::pair<int, int>> path_indices;
     bool success = planAStarCore(start_idx, goal_idx, map, distance_field, path_indices);

     if (success) {
        // 5. 重建路径
        local_path = reconstructPath(path_indices.back());
        RCLCPP_INFO(logger_, "局部路径重建完成，点数: %zu", local_path.size());

        // 6. 平滑路径 (可选)
        local_path = smoothPath(local_path);
       RCLCPP_INFO(logger_, "局部路径平滑完成.");

        // 7. 发布路径
        publishPath(local_path, "local_planned_path");

        RCLCPP_INFO(logger_, "局部规划成功!");
        return true;
     } else {
         RCLCPP_ERROR(logger_, "局部规划失败: A*未能找到路径!");
         return false;
     }
}


// --- 寻找附近有效目标点 ---
bool AStarPlanner::findNearbyValidGoal(const Eigen::Vector3i& start_idx,
                                    const Eigen::Vector3i& original_goal_idx,
                                    const nav_msgs::msg::OccupancyGrid& map,
                                    const std::vector<float>& distance_field,
                                    Eigen::Vector3i& new_goal_idx,
                                    int search_radius_cells)
{
    // 使用 BFS 从原始目标点开始向外搜索最近的有效点
    std::queue<Eigen::Vector3i> q;
    std::unordered_map<std::pair<int, int>, bool, NodeHash> visited;

    q.push(original_goal_idx);
    visited[std::make_pair(original_goal_idx.x(), original_goal_idx.y())] = true;

    while(!q.empty()) {
        Eigen::Vector3i current = q.front();
        q.pop();

        // 检查当前点是否有效且距离不超过搜索半径
        int dx_to_orig = current.x() - original_goal_idx.x();
        int dy_to_orig = current.y() - original_goal_idx.y();
        if (std::hypot(dx_to_orig, dy_to_orig) > search_radius_cells) {
            continue; // 超出搜索范围
        }

        // 检查是否为有效目标点（无碰撞）
        if (!checkCollision(current.x(), current.y(), map)) {
            // 找到了一个有效点，尝试规划到此点以确认可达性
            std::vector<std::pair<int, int>> temp_path_indices;
             RCLCPP_INFO(logger_, "找到潜在附近有效点 (%d, %d)，尝试规划...", current.x(), current.y());
            // 创建临时的A*状态（不清空全局 closed_list 等）
            // 注意：这里的 A* 只是为了检查可达性，不包含完整的代价优化
            std::priority_queue<AStarNode, std::vector<AStarNode>, std::greater<AStarNode>> temp_open;
            std::unordered_map<std::pair<int, int>, AStarNode, NodeHash> temp_closed;
            std::unordered_map<std::pair<int, int>, double, NodeHash> temp_g_cost;
             AStarNode temp_start_node(start_idx.x(), start_idx.y());
             temp_start_node.g_cost = 0;
             temp_start_node.h_cost = calculateHeuristic(start_idx.x(), start_idx.y(), current.x(), current.y());
             temp_start_node.f_cost = temp_start_node.g_cost + temp_start_node.h_cost;
             temp_open.push(temp_start_node);
             temp_g_cost[std::make_pair(start_idx.x(), start_idx.y())] = 0;

             bool reachable = false;
             while(!temp_open.empty()){
                 AStarNode temp_current = temp_open.top();
                 temp_open.pop();
                 auto temp_current_key = std::make_pair(temp_current.x, temp_current.y);
                 if(temp_closed.count(temp_current_key)) continue;
                 temp_closed[temp_current_key] = temp_current;

                 if(temp_current.x == current.x() && temp_current.y == current.y()){
                     reachable = true;
                     break;
                 }
                 for(int i=0; i<8; ++i){
                     int nx = temp_current.x + dx_[i];
                     int ny = temp_current.y + dy_[i];
                     auto neighbor_key = std::make_pair(nx, ny);
                     if (nx < 0 || nx >= map.info.width || ny < 0 || ny >= map.info.height || checkCollision(nx, ny, map) || temp_closed.count(neighbor_key)) continue;
                     double tentative_g = temp_current.g_cost + costs_[i];
                     if(!temp_g_cost.count(neighbor_key) || tentative_g < temp_g_cost[neighbor_key]){
                         temp_g_cost[neighbor_key] = tentative_g;
                         AStarNode neighbor(nx, ny);
                         neighbor.g_cost = tentative_g;
                         neighbor.h_cost = calculateHeuristic(nx, ny, current.x(), current.y());
                         neighbor.f_cost = neighbor.g_cost + neighbor.h_cost;
                         temp_open.push(neighbor);
                     }
                 }
             }


            if (reachable) {
                new_goal_idx = current;
                RCLCPP_INFO(logger_, "确认附近有效点 (%d, %d) 可达。", current.x(), current.y());
        return true;
            } else {
                 RCLCPP_INFO(logger_, "潜在附近有效点 (%d, %d) 不可达，继续搜索...", current.x(), current.y());
            }
        }

        // 将邻居加入队列
        for (int i = 0; i < 8; ++i) {
            int nx = current.x() + dx_[i];
            int ny = current.y() + dy_[i];
            auto neighbor_key = std::make_pair(nx, ny);

            if (nx >= 0 && nx < map.info.width && ny >= 0 && ny < map.info.height && !visited[neighbor_key]) {
                visited[neighbor_key] = true;
                q.push({nx, ny, 0}); // Z 坐标设为0
            }
        }
    }

    RCLCPP_WARN(logger_, "在搜索半径 %d 内未找到可达的有效目标点", search_radius_cells);
    return false; // 未找到
}

// --- 路径平滑 (梯度下降法) ---
std::vector<Eigen::Vector2d> AStarPlanner::smoothPath(const std::vector<Eigen::Vector2d>& path) {
    if (path.size() <= 2) return path;

    nav_msgs::msg::OccupancyGrid map_2d = grid_map_->getInflated2DMap();
    std::vector<Eigen::Vector2d> smoothed_path = path; // 从原始路径开始

    // 平滑参数
    const double weight_data = 0.1;    // 靠近原始路径的权重 (调低)
    const double weight_smooth = 0.4;  // 路径自身平滑的权重 (调高)
    const double weight_obstacle = 0.5;// 远离障碍物的权重 (新增)
    const double tolerance = 0.001;    // 收敛阈值
    const int max_iterations = 15;    // 最大迭代次数

    std::vector<float> distance_field = calculateDistanceField(map_2d); // 计算距离场

    for (int iter = 0; iter < max_iterations; ++iter) {
        double total_change = 0.0;

        for (size_t i = 1; i < smoothed_path.size() - 1; ++i) {
            Eigen::Vector2d current_point = smoothed_path[i];
            Eigen::Vector2d original_point = path[i]; // 对应的原始路径点
            Eigen::Vector2d prev_point = smoothed_path[i-1];
            Eigen::Vector2d next_point = smoothed_path[i+1];

            // 计算梯度
            Eigen::Vector2d data_grad = weight_data * (current_point - original_point);
            Eigen::Vector2d smooth_grad = weight_smooth * (2.0 * current_point - prev_point - next_point);

            // 计算障碍物梯度 (推离障碍物)
            Eigen::Vector2d obs_grad(0.0, 0.0);
            Eigen::Vector3i current_idx = grid_map_->posToIndex(Eigen::Vector3d(current_point.x(), current_point.y(), 0.0));
            int idx = current_idx.y() * map_2d.info.width + current_idx.x();
            if (idx >= 0 && idx < distance_field.size()) {
                 float dist = distance_field[idx];
                 // 只在靠近障碍物时施加推力 (例如小于 2 倍机器人半径)
                 if (dist < robot_radius_cells_ * 2.0 && dist > 1e-3) {
                    // 梯度方向是距离增加最快的方向，需要找到距离场的梯度
                    // 简单的近似：检查邻居距离，向距离大的方向移动
                    float grad_x = 0.0, grad_y = 0.0;
                    int nx_p = current_idx.x() + 1, nx_n = current_idx.x() - 1;
                    int ny_p = current_idx.y() + 1, ny_n = current_idx.y() - 1;
                    if(nx_p < map_2d.info.width) grad_x += distance_field[current_idx.y() * map_2d.info.width + nx_p]; else grad_x += dist;
                    if(nx_n >= 0) grad_x -= distance_field[current_idx.y() * map_2d.info.width + nx_n]; else grad_x -= dist;
                    if(ny_p < map_2d.info.height) grad_y += distance_field[ny_p * map_2d.info.width + current_idx.x()]; else grad_y += dist;
                    if(ny_n >= 0) grad_y -= distance_field[ny_n * map_2d.info.width + current_idx.x()]; else grad_y -= dist;

                    obs_grad = Eigen::Vector2d(grad_x, grad_y).normalized();
                    // 代价与距离成反比
                    obs_grad *= weight_obstacle / (dist * dist + 0.1); // 距离越近，推力越大
                 }
            }

            // 更新点的位置 (负梯度方向移动)
            Eigen::Vector2d update = -(data_grad + smooth_grad - obs_grad); // 减去障碍物梯度（推离）
            Eigen::Vector2d next_pos = current_point + update * 0.1; // 学习率 0.1

            // 碰撞检测：如果新位置碰撞，则不移动或移动幅度减小
            Eigen::Vector3i next_idx = grid_map_->posToIndex(Eigen::Vector3d(next_pos.x(), next_pos.y(), 0.0));
            if (!checkCollision(next_idx.x(), next_idx.y(), map_2d)) {
                 smoothed_path[i] = next_pos;
                 total_change += update.norm();
        } else {
                 // 如果碰撞，可以尝试只应用平滑和数据项，或者干脆不移动
                  Eigen::Vector2d safe_update = -(data_grad + smooth_grad);
                  Eigen::Vector2d safe_next_pos = current_point + safe_update * 0.05; // 更小的学习率
                  Eigen::Vector3i safe_next_idx = grid_map_->posToIndex(Eigen::Vector3d(safe_next_pos.x(), safe_next_pos.y(), 0.0));
                  if (!checkCollision(safe_next_idx.x(), safe_next_idx.y(), map_2d)) {
                      smoothed_path[i] = safe_next_pos;
                      total_change += safe_update.norm();
                  }
                  // else { // 如果还是碰撞，则保持不动 }
            }
        }

        if (total_change < tolerance) {
            RCLCPP_INFO(logger_, "路径平滑在 %d 次迭代后收敛。", iter + 1);
            break;
        }
         if (iter == max_iterations - 1) {
             RCLCPP_WARN(logger_, "路径平滑达到最大迭代次数 %d。", max_iterations);
         }
    }

    return smoothed_path;
}


// --- 检查线段碰撞 ---
bool AStarPlanner::hasObstacleInLine(const Eigen::Vector2d &start, const Eigen::Vector2d &end,
                                   const nav_msgs::msg::OccupancyGrid &map) {
    Eigen::Vector3i start_idx = grid_map_->posToIndex(Eigen::Vector3d(start.x(), start.y(), 0.0));
    Eigen::Vector3i end_idx = grid_map_->posToIndex(Eigen::Vector3d(end.x(), end.y(), 0.0));

    int x0 = start_idx.x();
    int y0 = start_idx.y();
    int x1 = end_idx.x();
    int y1 = end_idx.y();

    int dx = std::abs(x1 - x0);
    int dy = -std::abs(y1 - y0); // 使用负数形式
    int sx = x0 < x1 ? 1 : -1;
    int sy = y0 < y1 ? 1 : -1;
    int err = dx + dy; /* error value e_xy */

    while (true) {
        // 检查当前点是否碰撞
        if (checkCollision(x0, y0, map)) {
                    return true;
                }
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 >= dy) { /* e_xy+e_x > 0 */
            err += dy;
            x0 += sx;
        }
        if (e2 <= dx) { /* e_xy+e_y < 0 */
            err += dx;
            y0 += sy;
        }
    }
    return false; // 没有碰撞
}

// --- 生成控制点 ---
std::vector<Eigen::Vector2d> AStarPlanner::generateControlPoints(const std::vector<Eigen::Vector2d>& path) {
    if (path.size() < 2) {
        // RCLCPP_WARN(logger_, "Path is too short to generate control points");
        return path; // 如果路径很短，直接返回原路径作为控制点
    }

    std::vector<Eigen::Vector2d> control_points;
    control_points.push_back(path.front()); // 加入起点

    double accumulated_dist = 0.0;
    for (size_t i = 0; i < path.size() - 1; ++i) {
        Eigen::Vector2d p1 = path[i];
        Eigen::Vector2d p2 = path[i+1];
        double segment_length = (p2 - p1).norm();
        Eigen::Vector2d segment_dir = (segment_length > 1e-6) ? (p2 - p1) / segment_length : Eigen::Vector2d(0,0);

        while (accumulated_dist + segment_length >= control_point_spacing_) {
            double remaining_dist_on_segment = control_point_spacing_ - accumulated_dist;
            Eigen::Vector2d new_control_point = p1 + segment_dir * remaining_dist_on_segment;
            control_points.push_back(new_control_point);

            // 更新 p1 和 segment_length 以处理剩余部分
            p1 = new_control_point;
            segment_length -= remaining_dist_on_segment;
            accumulated_dist = 0.0; // 重置累积距离，因为我们找到了一个控制点
        }
        // 累积当前段剩余的距离
        accumulated_dist += segment_length;
    }

    // 总是加入路径的终点
    if ((control_points.back() - path.back()).norm() > 1e-3) { // 避免重复添加终点
        control_points.push_back(path.back());
    }
    publishControlPoints(control_points);

    return control_points;
}

// --- 发布路径 ---
void AStarPlanner::publishPath(const std::vector<Eigen::Vector2d>& path, const std::string& topic) {
    auto path_msg = std::make_unique<nav_msgs::msg::Path>();
    path_msg->header.frame_id = "map";
    path_msg->header.stamp = node_->now();

    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr publisher;
    if (topic == "global_planned_path") {
        publisher = path_pub_global_;
    } else if (topic == "local_planned_path") {
        publisher = path_pub_local_;
    } else {
        RCLCPP_WARN(logger_, "未知的路径发布话题: %s, 默认发布到全局话题", topic.c_str());
        publisher = path_pub_global_;
    }
     if (!publisher) {
         RCLCPP_ERROR(logger_, "路径发布器 '%s' 未初始化!", topic.c_str());
         return;
     }


    for (size_t i = 0; i < path.size(); ++i) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header = path_msg->header;
        pose.pose.position.x = path[i].x();
        pose.pose.position.y = path[i].y();
        pose.pose.position.z = 0.1; // 稍微抬高可视化

        // 计算朝向
        double yaw = 0.0;
        if (i < path.size() - 1) {
            yaw = std::atan2(path[i+1].y() - path[i].y(), path[i+1].x() - path[i].x());
        } else if (i > 0) {
            yaw = std::atan2(path[i].y() - path[i-1].y(), path[i].x() - path[i-1].x());
        }

        tf2::Quaternion q;
        q.setRPY(0, 0, yaw);
        pose.pose.orientation = tf2::toMsg(q);

        path_msg->poses.push_back(pose);
    }

    publisher->publish(std::move(path_msg));
}

// --- 发布控制点 ---
void AStarPlanner::publishControlPoints(const std::vector<Eigen::Vector2d>& control_points) {
    // (实现与之前类似，保持不变)
    auto marker = std::make_unique<visualization_msgs::msg::Marker>();
    marker->header.frame_id = "map";
    marker->header.stamp = node_->now();
    marker->ns = "control_points";
    marker->id = 0;
    marker->type = visualization_msgs::msg::Marker::SPHERE_LIST;
    marker->action = visualization_msgs::msg::Marker::ADD;
    marker->scale.x = 0.2; marker->scale.y = 0.2; marker->scale.z = 0.2;
    marker->color.r = 1.0; marker->color.g = 1.0; marker->color.b = 0.0; marker->color.a = 1.0;
    marker->pose.orientation.w = 1.0;

    for (const auto& point : control_points) {
        geometry_msgs::msg::Point p;
        p.x = point.x(); p.y = point.y(); p.z = 0.15; // 比路径高一点
        marker->points.push_back(p);
    }
    control_points_pub_->publish(std::move(marker));
}

// --- 发布探索过的节点 ---
void AStarPlanner::publishExploredNodes() {
     if (explored_nodes_pub_->get_subscription_count() == 0) return; // 如果没有订阅者，则不发布

    auto marker = std::make_unique<visualization_msgs::msg::Marker>();
    marker->header.frame_id = "map";
    marker->header.stamp = node_->now();
    marker->ns = "explored_nodes";
    marker->id = 0;
    marker->type = visualization_msgs::msg::Marker::POINTS;
    marker->action = visualization_msgs::msg::Marker::ADD;
    marker->scale.x = resolution_ * 0.5; // 点大小设为半个栅格
    marker->scale.y = resolution_ * 0.5;
    marker->pose.orientation.w = 1.0;
    marker->color.a = 0.6; // 半透明

    // closed list (已确定最优路径的节点) - 蓝色
    marker->color.r = 0.0; marker->color.g = 0.0; marker->color.b = 1.0;
    marker->points.reserve(closed_list_.size()); // 预分配空间
    for (const auto& pair : closed_list_) {
        Eigen::Vector3d world_pos = grid_map_->indexToPos(Eigen::Vector3i(pair.first.first, pair.first.second, 0));
        geometry_msgs::msg::Point p;
        p.x = world_pos.x(); p.y = world_pos.y(); p.z = 0.05;
        marker->points.push_back(p);
    }

    // open list (待扩展的节点) - 绿色 (需要遍历，效率稍低)
    // marker->color.r = 0.0; marker->color.g = 1.0; marker->color.b = 0.0;
    // std::priority_queue<AStarNode, std::vector<AStarNode>, std::greater<AStarNode>> temp_q = open_list_;
    // while(!temp_q.empty()){
    //     AStarNode node = temp_q.top();
    //     temp_q.pop();
    //     Eigen::Vector3d world_pos = grid_map_->indexToPos(Eigen::Vector3i(node.x, node.y, 0));
    //     geometry_msgs::msg::Point p;
    //     p.x = world_pos.x(); p.y = world_pos.y(); p.z = 0.06; // 稍微高一点区分
    //     marker->points.push_back(p);
    // }

    explored_nodes_pub_->publish(std::move(marker));
}

// --- 添加 hasObstacleInControlPoints 的实现 ---
bool AStarPlanner::hasObstacleInControlPoints(
    const std::vector<Eigen::Vector2d>& control_points,
    const nav_msgs::msg::OccupancyGrid& map)
{
    for (const auto& point : control_points) {
        Eigen::Vector3d point_3d(point.x(), point.y(), 0.0);
         if (!grid_map_) {
             RCLCPP_ERROR(logger_, "hasObstacleInControlPoints: GridMap 未初始化!");
             return true; // 无法检查，假设有障碍
         }
        Eigen::Vector3i idx = grid_map_->posToIndex(point_3d);
        // 使用 checkCollision 进行检查
        if (checkCollision(idx.x(), idx.y(), map)) {
            RCLCPP_WARN(logger_, "控制点 (%.2f, %.2f) -> (%d, %d) 在障碍物中!", point.x(), point.y(), idx.x(), idx.y());
            return true; // 发现障碍物
        }
    }
    return false; // 所有控制点都安全
}

} // namespace ground_robot_planner