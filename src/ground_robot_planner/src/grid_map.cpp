#include "grid_map.h"
#include <opencv2/opencv.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <queue>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/time_synchronizer.h>
#include <chrono>
#include <random>
#include <std_msgs/msg/empty.hpp>

namespace ground_robot_planner
{

    GridMap::GridMap() : pose_received_(false), depth_image_received_(false)
    {
        // 默认相机参数
        fx_ = 525.0;
        fy_ = 525.0;
        cx_ = 320.0;
        cy_ = 240.0;
    }

    GridMap::GridMap(rclcpp::Node::SharedPtr node) : node_(node)
    {}

    void GridMap::init(rclcpp::Node::SharedPtr node)
    {
        node_ = node;
        // 从参数服务器获取参数
        resolution_ = node_->declare_parameter<double>("grid_map.resolution", 0.1);
        map_size_x_ = node_->declare_parameter<double>("grid_map.map_size_x", 40.0);
        map_size_y_ = node_->declare_parameter<double>("grid_map.map_size_y", 40.0);
        map_size_z_ = node_->declare_parameter<double>("grid_map.map_size_z", 2.0);
        min_obstacle_height_ = node_->declare_parameter<double>("grid_map.min_obstacle_height", 0.1);
        max_obstacle_height_ = node_->declare_parameter<double>("grid_map.max_obstacle_height", 0.83);
        inflation_radius_ = node_->declare_parameter<double>("grid_map.inflation_radius", 0.10);
        camera_height_ = node_->declare_parameter<double>("grid_map.camera_height", 0.6);
        depth_sampling_step_ = node_->declare_parameter<int>("grid_map.depth_sampling_step", 10);
        vis_update_rate_ = node_->declare_parameter<int>("grid_map.vis_update_rate", 1);
        clear_map_flag_ = node_->declare_parameter<bool>("grid_map.clear_map_flag", true);
        max_depth_ = node_->declare_parameter<double>("grid_map.max_depth", 3.0);
        min_depth_ = node_->declare_parameter<double>("grid_map.min_depth", 0.1);
        cut_upper_ratio_ = node_->declare_parameter<double>("grid_map.cut_upper_ratio", 0.2);
        cut_lower_ratio_ = node_->declare_parameter<double>("grid_map.cut_lower_ratio", 0.65);
        obstacle_clear_time_ = node_->declare_parameter<double>("grid_map.obstacle_clear_time", 5.0);
        dev_flag_ = node_->declare_parameter<bool>("grid_map.dev_flag", false);
        static_map_origin_x_ = node_->declare_parameter<double>("grid_map.static_map_min_east", 238654.848);
        static_map_origin_y_ = node_->declare_parameter<double>("grid_map.static_map_min_north", 3364362.39);
        static_map_resolution_ = node_->declare_parameter<double>("grid_map.static_map_resolution", 0.5);
        clear_map_factor_ = node_->declare_parameter<double>("grid_map.clear_map_factor", 100.0);
        // 设置相机参数
        fx_ = node_->declare_parameter<double>("camera.fx", 426.8505554199219);
        fy_ = node_->declare_parameter<double>("camera.fy", 426.8505554199219);
        cx_ = node_->declare_parameter<double>("camera.cx", 428.82977294921875);
        cy_ = node_->declare_parameter<double>("camera.cy", 235.17550659179688);
        image_width_ = node_->declare_parameter<int>("camera.image_width", 848);
        image_height_ = node_->declare_parameter<int>("camera.image_height", 480);

        // 话题参数
        offset_topic_ = node_->declare_parameter<std::string>("topic.offset_topic", "/dm_unitree/robot_offset");
        image_topic_ = node_->declare_parameter<std::string>("topic.image_topic", "/depth/image_rect_raw");
        pose_topic_ = node_->declare_parameter<std::string>("topic.pose_topic", "/utlidar/robot_odom");

        RCLCPP_INFO(node_->get_logger(), "image_width: %d", image_width_);
        RCLCPP_INFO(node_->get_logger(), "image_height: %d", image_height_);
        RCLCPP_INFO(node_->get_logger(), "image_topic: %s", image_topic_.c_str());
        RCLCPP_INFO(node_->get_logger(), "pose_topic: %s", pose_topic_.c_str());
        RCLCPP_INFO(node_->get_logger(), "offset_topic: %s", offset_topic_.c_str());

        // 计算栅格尺寸
        grid_size_x_ = static_cast<int>(map_size_x_ / resolution_);
        grid_size_y_ = static_cast<int>(map_size_y_ / resolution_);
        grid_size_z_ = static_cast<int>(map_size_z_ / resolution_);

        // 计算膨胀步数
        inflate_steps_ = static_cast<int>(inflation_radius_ / resolution_);

        // 设置地图原点
        map_origin_ = Eigen::Vector3d(-map_size_x_ / 2.0, -map_size_y_ / 2.0, -camera_height_);

        old_point0_ = map_origin_;

        // 添加静态地图路径参数
        static_map_path_ = node_->declare_parameter<std::string>("grid_map.static_map_path", "");
        // "src/ground_robot_planner/tools/python/test_static_map_binary.pgm");
        has_static_map_ = false;
        static_map_on_ = false;

        // 预计算常用的转换矩阵
        precomputeProjectionMatrix();
        // 初始化地图
        initMap();

        // 订阅深度图和位姿
        click_sub_ = node_->create_subscription<geometry_msgs::msg::PointStamped>(
            "/clicked_point", 1,
            std::bind(&GridMap::clickCallback, this, std::placeholders::_1));

        depth_sub_ = node_->create_subscription<sensor_msgs::msg::Image>(
            image_topic_, 1,
            std::bind(&GridMap::depthImageCallback, this, std::placeholders::_1));

        pose_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
            pose_topic_, 1,
            std::bind(&GridMap::poseCallback, this, std::placeholders::_1));

        offset_topic_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
            offset_topic_, 1,
            std::bind(&GridMap::offsetCallback, this, std::placeholders::_1));

        // 发布栅格地图用于可视化
        map_pub_ = node_->create_publisher<nav_msgs::msg::OccupancyGrid>("grid_map_filtered", 1);
        inflated_map_pub_ = node_->create_publisher<nav_msgs::msg::OccupancyGrid>("inflated_grid_map_filtered", 1);
        obstacle_marker_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>("obstacle_marker_filtered", 1);
        obstacle_mask_image_pub_ = node_->create_publisher<sensor_msgs::msg::Image>("obstacle_mask_image_filtered", 1);
        robot_body_pose_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>("/robot_body_pose", 1);
        map_update_signal_pub_ = node_->create_publisher<std_msgs::msg::Empty>("/map_update_signal", 1);
        
        // 创建无效数据发布器
        depth_image_invalid_pub_ = node_->create_publisher<std_msgs::msg::Empty>("/depth_image_invalid", 1);
        odom_invalid_pub_ = node_->create_publisher<std_msgs::msg::Empty>("/odom_invalid", 1);

        RCLCPP_INFO(node_->get_logger(), "3D Grid map initialized with resolution: %f, size: %f x %f x %f",
                    resolution_, map_size_x_, map_size_y_, map_size_z_);
        RCLCPP_INFO(node_->get_logger(), "Inflation radius: %f m (%d steps)", inflation_radius_, inflate_steps_);

        // 如果提供了静态地图路径，尝试加载
        RCLCPP_INFO(node_->get_logger(), "static_map_path_: %s", static_map_path_.c_str());
        if (!static_map_path_.empty())
        {
            RCLCPP_INFO(node_->get_logger(), "尝试加载静态地图: %s", static_map_path_.c_str());
            has_static_map_ = loadStaticMapFromPGM(static_map_path_);
            if (has_static_map_)
            {
                static_map_on_ = true;
                RCLCPP_INFO(node_->get_logger(), "静态地图成功加载: %s", static_map_path_.c_str());
            }
            else
            {
                static_map_on_ = false;
                RCLCPP_ERROR(node_->get_logger(), "无法加载静态地图: %s", static_map_path_.c_str());
            }
        }

        // --------------------------------------------------------------------

            // --- 新增：初始化累积更新区域和定时器 ---
        {
            std::lock_guard<std::mutex> lock(update_region_mutex_);
            accumulated_update_min_ = Eigen::Vector3i(grid_size_x_, grid_size_y_, grid_size_z_);
            accumulated_update_max_ = Eigen::Vector3i(-1, -1, -1);
            map_updated_since_last_tick_ = false;
        }
        
        // 初始化回调互斥锁
        callback_mutex_ = std::make_unique<std::mutex>();
        
        // 创建处理和发布的定时器 (例如 1Hz)
        processing_timer_ = node_->create_wall_timer(
            std::chrono::milliseconds(10),
            std::bind(&GridMap::processAndPublishMapCallback, this));

        // 初始化时间差
        last_depth_image_time_ = 0.0;
        last_odom_time_ = 0.0;
        current_odom_time_ = 0.0;
        current_depth_image_time_ = 0.0;    
        difference_depth_image_time_ = 0.0;
        difference_odom_time_ = 0.0;
        // ----------------------------------------
    }

    

    // 更新地图, 移动窗口
    void GridMap::updateMapWindow() {
        old_point0_ = map_origin_;
        auto last_current_position_idx = posToIndex(current_position_);
        auto grid_map_last = grid_map_;
        
        map_origin_ = Eigen::Vector3d(-map_size_x_ / 2.0 + current_position_.x(), -map_size_y_ / 2.0 + current_position_.y(), -camera_height_);
        auto current_position_idx = posToIndex(current_position_);

        last_inflated_2d_map_.header.frame_id = "map";
        last_inflated_2d_map_.info.resolution = resolution_;
        last_inflated_2d_map_.info.width = grid_size_x_;
        last_inflated_2d_map_.info.height = grid_size_y_;
        last_inflated_2d_map_.info.origin.position.x = map_origin_.x();
        last_inflated_2d_map_.info.origin.position.y = map_origin_.y();
        last_inflated_2d_map_.info.origin.position.z = map_origin_.z();
        last_inflated_2d_map_.info.origin.orientation.w = 1.0;
        last_inflated_2d_map_.data.resize(grid_size_x_ * grid_size_y_, -1); // 初始化为未知

        Eigen::Vector3d offset_double = (map_origin_ - old_point0_) / resolution_;
        Eigen::Vector3i offset_index(static_cast<int>(round(offset_double.x())),
                              static_cast<int>(round(offset_double.y())),
                              static_cast<int>(round(offset_double.z())));
        RCLCPP_INFO(node_->get_logger(), "offset_index: %d, %d, %d", offset_index.x(), offset_index.y(), offset_index.z());
        
        clearMapAll();
        for (int i = -10; i < 10; ++i){
            for (int j = -10; j < 10; ++j){
                for (int k = 0; k < 10; ++k){
                    Eigen::Vector3i detected_position_idx = Eigen::Vector3i(i, j, k) + last_current_position_idx;
                    if (isInMap(detected_position_idx) 
                        && grid_map_last[toAddress(detected_position_idx)] == CellState::OCCUPIED) {
                        Eigen::Vector3i current_filled_idx = Eigen::Vector3i(i, j, k) + current_position_idx;
                        if (isInMap(current_filled_idx)) {
                            grid_map_[toAddress(current_filled_idx)] = CellState::OCCUPIED;
                        }
                    }
                }
            }
        }

        if (has_static_map_) {  
            static_map_on_ = true;
        }

        if (has_static_map_ && static_map_on_) {
            offset_x_ = offset_x_ + offset_index.x();
            offset_y_ = offset_y_ + offset_index.y();   
            RCLCPP_INFO(node_->get_logger(), "grid_map_ to static_map offset_x_: %d, offset_y_: %d", offset_x_, offset_y_);
            int num_occupied = 0;
            for (int i = 0; i < grid_size_y_; ++i)
            {
                for (int j = 0; j < grid_size_x_; ++j)
                {
                    int idx_static = (i + offset_y_) * static_map_width_ + (j + offset_x_);
                    for (int z = 0; z < grid_size_z_; ++z)
                    {
                        int idx_grid = toAddress(j, i, z);
                        if (static_grid_map_raw_[idx_static] == CellState::OCCUPIED) {
                            num_occupied++;
                            is_static_loaded_map_[idx_grid] = true;
                        }
                        grid_map_[idx_grid] = static_grid_map_raw_[idx_static];
                    }
                }
            }
            RCLCPP_INFO(node_->get_logger(), "static_grid_map_ loaded, occupied num: %d", num_occupied);
            
        }
    }

    void GridMap::precomputeProjectionMatrix()
    {
        // 预计算像素到相机坐标系的投影矩阵
        projection_matrix_ = Eigen::Matrix4d::Identity();
        projection_matrix_(0, 0) = 1.0 / fx_;
        projection_matrix_(1, 1) = 1.0 / fy_;
        projection_matrix_(0, 2) = -cx_ / fx_;
        projection_matrix_(1, 2) = -cy_ / fy_;

        // 可以预计算多个深度值的点云样本
        depth_sample_x_.resize(image_width_);
        depth_sample_y_.resize(image_height_);

        for (int u = 0; u < image_width_; ++u)
        {
            depth_sample_x_[u] = (u - cx_) / fx_;
        }

        for (int v = 0; v < image_height_; ++v)
        {
            depth_sample_y_[v] = (v - cy_) / fy_;
        }
    }

    void GridMap::initMap()
    {
        // 使用写锁初始化2D地图缓存
        std::unique_lock write_lock(map_2d_mutex_);

        // 重置3D栅格地图
        grid_map_.resize(grid_size_x_ * grid_size_y_ * grid_size_z_, CellState::UNKNOWN);
        static_grid_map_.resize(grid_size_x_ * grid_size_y_ * grid_size_z_, CellState::UNKNOWN);
        obstacle_last_timestamps_.resize(grid_size_x_ * grid_size_y_ * grid_size_z_, 0.0);
        obstacle_first_timestamps_.resize(grid_size_x_ * grid_size_y_ * grid_size_z_, 0.0);
        count_hit_and_miss_.resize(grid_size_x_ * grid_size_y_ * grid_size_z_, 0);
        count_hit_.resize(grid_size_x_ * grid_size_y_ * grid_size_z_, 0);
        inflated_map_.resize(grid_size_x_ * grid_size_y_ * grid_size_z_, false);
        random_map_.resize(grid_size_x_ * grid_size_y_ * grid_size_z_, false);
        log_odds_buffer_.resize(grid_size_x_ * grid_size_y_ * grid_size_z_, 0.0f);
        is_static_loaded_map_.resize(grid_size_x_ * grid_size_y_ * grid_size_z_, false);

        RCLCPP_INFO(node_->get_logger(), "3D栅格地图已创建，尺寸为 %d x %d x %d 个单元格",
                    grid_size_x_, grid_size_y_, grid_size_z_);

        // 使用 has_parameter 和 get_parameter 组合
        if (node_->has_parameter("grid_map.prob_hit"))
        {
            prob_hit_log_ = logit(node_->get_parameter("grid_map.prob_hit").as_double());
        }
        else
        {
            // 保持原始参数，但稍微提高hit概率
            prob_hit_log_ = node_->declare_parameter<double>("grid_map.prob_hit", 0.7);
            prob_hit_log_ = logit(prob_hit_log_);
        }

        if (node_->has_parameter("grid_map.prob_miss"))
        {
            prob_miss_log_ = logit(node_->get_parameter("grid_map.prob_miss").as_double());
        }
        else
        {
            // 稍微提高miss概率，但不要太高
            prob_miss_log_ = node_->declare_parameter<double>("grid_map.prob_miss", 0.35);
            prob_miss_log_ = logit(prob_miss_log_);
        }

        if (node_->has_parameter("grid_map.clamp_min"))
        {
            clamp_min_log_ = logit(node_->get_parameter("grid_map.clamp_min").as_double());
        }
        else
        {
            clamp_min_log_ = node_->declare_parameter<double>("grid_map.clamp_min", 0.12);
            clamp_min_log_ = logit(clamp_min_log_);
        }

        if (node_->has_parameter("grid_map.clamp_max"))
        {
            clamp_max_log_ = logit(node_->get_parameter("grid_map.clamp_max").as_double());
        }
        else
        {
            clamp_max_log_ = node_->declare_parameter<double>("grid_map.clamp_max", 0.97);
            clamp_max_log_ = logit(clamp_max_log_);
        }

        if (node_->has_parameter("grid_map.min_occupancy_log"))
        {
            min_occupancy_log_ = logit(node_->get_parameter("grid_map.min_occupancy_log").as_double());
        }
        else
        {
            // 稍微降低占用阈值，但保持相对保守
            min_occupancy_log_ = node_->declare_parameter<double>("grid_map.min_occupancy_log", 0.8);
            min_occupancy_log_ = logit(min_occupancy_log_);
        }

        // 将概率转换为对数几率
        RCLCPP_INFO(node_->get_logger(), "3D Grid map created with %d x %d x %d cells",
                    grid_size_x_, grid_size_y_, grid_size_z_);
        RCLCPP_INFO(node_->get_logger(), "min_occupancy_log_: %f", min_occupancy_log_);
        RCLCPP_INFO(node_->get_logger(), "clamp_max_log_: %f", clamp_max_log_);
        RCLCPP_INFO(node_->get_logger(), "clamp_min_log_: %f", clamp_min_log_);
        RCLCPP_INFO(node_->get_logger(), "Probability parameters: hit_log=%.2f, miss_log=%.2f", prob_hit_log_, prob_miss_log_);

        // 初始化一个空的位姿
        current_position_ = Eigen::Vector3d(0.0, 0.0, 0.5); // 假设相机高度为0.5米
        current_orientation_ = Eigen::Quaterniond(1.0, 0.0, 0.0, 0.0);

        // 相机到机器人坐标系的转换矩阵
        cam2body_ << 0.0, 0.0, 1.0, -0.237,
                     -1.0, 0.0, 0.0, 0.0,
                     0.0, -1.0, 0.0, 0.198,
                     0.0, 0.0, 0.0, 1.0;

        // 初始化 last_inflated_2d_map_ 的元数据
        last_inflated_2d_map_.header.frame_id = "map";
        last_inflated_2d_map_.info.resolution = resolution_;
        last_inflated_2d_map_.info.width = grid_size_x_;
        last_inflated_2d_map_.info.height = grid_size_y_;
        last_inflated_2d_map_.info.origin.position.x = map_origin_.x();
        last_inflated_2d_map_.info.origin.position.y = map_origin_.y();
        last_inflated_2d_map_.info.origin.position.z = map_origin_.z();
        last_inflated_2d_map_.info.origin.orientation.w = 1.0;
        last_inflated_2d_map_.data.resize(grid_size_x_ * grid_size_y_, -1); // 初始化为未知
    }

    void GridMap::updateCellLogOdds(int idx, bool hit)
    {
       // 更新栅格状态
        // if (hit)
        // {
        //     // 如果命中，更新网格最后更新时间
        //     obstacle_last_timestamps_[idx] = node_->now().seconds();
        //     if (obstacle_first_timestamps_[idx] == 0.0)
        //         obstacle_first_timestamps_[idx] = node_->now().seconds();
        // }

        // 对数几率更新
        double log_odds_update =
            count_hit_[idx] >= count_hit_and_miss_[idx] - count_hit_[idx] ? prob_hit_log_ : prob_miss_log_;

        count_hit_[idx] = count_hit_and_miss_[idx] = 0;

        // 更新对数几率值
        log_odds_buffer_[idx] =
            std::min(std::max(log_odds_buffer_[idx] + log_odds_update, clamp_min_log_),
                     clamp_max_log_);

        if (log_odds_buffer_[idx] > min_occupancy_log_)
        {
            grid_map_[idx] = CellState::OCCUPIED;

            obstacle_last_timestamps_[idx] = node_->now().seconds();
            if (obstacle_first_timestamps_[idx] == 0.0)
                obstacle_first_timestamps_[idx] = node_->now().seconds();
        }
        else
        {
            grid_map_[idx] = CellState::UNKNOWN;
        }
    }

    // 通用地图区域遍历函数
    void GridMap::forEachCellInRegion(const Eigen::Vector3i &min_idx, const Eigen::Vector3i &max_idx, 
                                     std::function<void(int, int, int, int)> cell_processor)
    {
        for (int x = min_idx.x(); x <= max_idx.x(); ++x)
        {
            for (int y = min_idx.y(); y <= max_idx.y(); ++y)
            {
                for (int z = min_idx.z(); z <= max_idx.z(); ++z)
                {
                    int idx = toAddress(x, y, z);
                    cell_processor(x, y, z, idx);
                }
            }
        }
    }

    void GridMap::clearCellsInRegion(const Eigen::Vector3i &min_idx, const Eigen::Vector3i &max_idx)
    {
        forEachCellInRegion(min_idx, max_idx, [this](int x, int y, int z, int idx) {
            log_odds_buffer_[idx] = log_odds_buffer_[idx] * 0.3;
            if (log_odds_buffer_[idx] < clamp_min_log_)
            {
                grid_map_[idx] = CellState::UNKNOWN;
            }
        });
    }
    

    void GridMap::inflateObstaclesInRegion(const Eigen::Vector3i &min_idx, const Eigen::Vector3i &max_idx)
    {
        const int inflate_radius = inflate_steps_;
        
        // 计算膨胀区域边界
        Eigen::Vector3i expanded_min = min_idx - Eigen::Vector3i(inflate_radius, inflate_radius, inflate_radius);
        Eigen::Vector3i expanded_max = max_idx + Eigen::Vector3i(inflate_radius, inflate_radius, inflate_radius);
        
        // 限制在地图范围内
        expanded_min = Eigen::Vector3i(std::max(0, expanded_min.x()), std::max(0, expanded_min.y()), std::max(0, expanded_min.z()));
        expanded_max = Eigen::Vector3i(std::min(grid_size_x_ - 1, expanded_max.x()), 
                                     std::min(grid_size_y_ - 1, expanded_max.y()), 
                                     std::min(grid_size_z_ - 1, expanded_max.z()));
        
        forEachCellInRegion(expanded_min, expanded_max, [this, inflate_radius](int x, int y, int z, int idx) {
            // 检查是否在膨胀范围内
            bool should_inflate = false;
            for (int dx = -inflate_radius; dx <= inflate_radius && !should_inflate; ++dx)
            {
                for (int dy = -inflate_radius; dy <= inflate_radius && !should_inflate; ++dy)
                {
                    for (int dz = -inflate_radius; dz <= inflate_radius && !should_inflate; ++dz)
                    {
                        int nx = x + dx;
                        int ny = y + dy;
                        int nz = z + dz;
                        
                        if (nx >= 0 && nx < grid_size_x_ && 
                            ny >= 0 && ny < grid_size_y_ && 
                            nz >= 0 && nz < grid_size_z_)
                        {
                            int neighbor_idx = toAddress(nx, ny, nz);
                            if (grid_map_[neighbor_idx] == CellState::OCCUPIED)
                            {
                                double distance = std::sqrt(dx*dx + dy*dy + dz*dz);
                                if (distance <= inflate_radius)
                                {
                                    should_inflate = true;
                                }
                            }
                        }
                    }
                }
            }
            
            if (should_inflate)
            {
                inflated_map_[idx] = true;
            }
        });
    }

    void GridMap::clearMapAll()
    {
        // 使用并行化清理
        const int total_size = grid_size_x_ * grid_size_y_ * grid_size_z_;
        
        #pragma omp parallel for
        for (int i = 0; i < total_size; ++i)
        {
            inflated_map_[i] = false;
            grid_map_[i] = CellState::UNKNOWN;
            obstacle_last_timestamps_[i] = 0.0;
            obstacle_first_timestamps_[i] = 0.0;
            static_grid_map_[i] = CellState::UNKNOWN;
            is_static_loaded_map_[i] = false;
            clicked_point_set_.clear();
        }
        RCLCPP_INFO(node_->get_logger(), "clearMapAll");
    }

    void GridMap::clearMap()
    {
        // 获取机器人当前位置的栅格坐标
        double current_time = node_->now().seconds();

        auto set_obstacle_ = [&](int i)
        {
            auto first_t = obstacle_first_timestamps_[i];
            auto last_t = obstacle_last_timestamps_[i];

            if (first_t == 0.0 || last_t <= first_t) {
                inflated_map_[i] = false;
                grid_map_[i] = CellState::UNKNOWN;
                obstacle_last_timestamps_[i] = 0.0;
                return;
            }
            auto x_factor = (current_time - last_t);
            auto y_factor = (last_t - first_t);
            
            auto incr_score = std::log(y_factor + 1) * clear_map_factor_; // with log
            auto decr_score = std::exp(x_factor) / exp(1);
            if (decr_score > incr_score)
                resetGrid(i, false); // 重置栅格
        };

        // 重置所有栅格状态和对数几率值
        for (int i = 0; i < grid_size_x_ * grid_size_y_ * grid_size_z_; ++i)
        {
            if (is_static_loaded_map_[i])
                continue;
            set_obstacle_(i);
        }
    }

    bool GridMap::checkAndFixIndex(Eigen::Vector3i &index)
    {
        bool valid = true;

        if (index.x() < 0)
        {
            index.x() = 0;
            valid = false;
        }
        else if (index.x() >= grid_size_x_)
        {
            index.x() = grid_size_x_ - 1;
            valid = false;
        }

        if (index.y() < 0)
        {
            index.y() = 0;
            valid = false;
        }
        else if (index.y() >= grid_size_y_)
        {
            index.y() = grid_size_y_ - 1;
            valid = false;
        }

        if (index.z() < 0)
        {
            index.z() = 0;
            valid = false;
        }
        else if (index.z() >= grid_size_z_)
        {
            index.z() = grid_size_z_ - 1;
            valid = false;
        }

        return valid;
    }

    Eigen::Vector3i GridMap::posToIndex(const Eigen::Vector3d &pos)
    {
        Eigen::Vector3d idx_double = (pos - map_origin_) / resolution_;
        Eigen::Vector3i index(static_cast<int>(round(idx_double.x())),
                              static_cast<int>(round(idx_double.y())),
                              static_cast<int>(round(idx_double.z())));
        //checkAndFixIndex(index);
        return index;
    }

    Eigen::Vector3d GridMap::indexToPos(const Eigen::Vector3i &index)
    {
        Eigen::Vector3i safe_index = index;
        checkAndFixIndex(safe_index);
        return Eigen::Vector3d(safe_index.x() * resolution_ + map_origin_.x(),
                               safe_index.y() * resolution_ + map_origin_.y(),
                               safe_index.z() * resolution_ + map_origin_.z());
    }

    bool GridMap::isInMap(const Eigen::Vector3d &pos)
    {
        Eigen::Vector3d idx_double = (pos - map_origin_) / resolution_;
        Eigen::Vector3i idx(static_cast<int>(round(idx_double.x())),
                              static_cast<int>(round(idx_double.y())),
                              static_cast<int>(round(idx_double.z())));
        return isInMap(idx);
    }

    bool GridMap::isInMap(const Eigen::Vector3i &index)
    {
        if (index.x() < 0 || index.x() >= grid_size_x_)
            return false;
        if (index.y() < 0 || index.y() >= grid_size_y_)
            return false;
        if (index.z() < 0 || index.z() >= grid_size_z_)
            return false;
        return true;
    }

    bool GridMap::isOccupied(const Eigen::Vector3d &pos)
    {
        Eigen::Vector3i idx = posToIndex(pos);
        return isOccupied(idx);
    }

    bool GridMap::isOccupied(const Eigen::Vector3i &index)
    {
        if (!isInMap(index))
            return true; // 地图外默认为占用

        std::lock_guard<std::mutex> lock(map_mutex_);
        return grid_map_[toAddress(index.x(), index.y(), index.z())] == CellState::OCCUPIED 
            || inflated_map_[toAddress(index.x(), index.y(), index.z())] == true;
    }

    bool GridMap::isInflated(const Eigen::Vector3d &pos)
    {
        Eigen::Vector3i idx = posToIndex(pos);
        return isInflated(idx);
    }

    bool GridMap::isInflated(const Eigen::Vector3i &index)
    {
        if (!isInMap(index))
            return true; // 地图外默认为膨胀区域

        std::lock_guard<std::mutex> lock(map_mutex_);
        return inflated_map_[toAddress(index.x(), index.y(), index.z())];
    }

    void GridMap::offsetCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
    {
        auto offset_double = Eigen::Vector3d(msg->pose.position.x, 
            msg->pose.position.y, msg->pose.position.z);
        RCLCPP_INFO(node_->get_logger(), "offset: %f, %f, %f", 
            offset_double.x(), offset_double.y(), offset_double.z());
        auto old_inflated_map = inflated_map_;
        auto old_grid_map = grid_map_;
        auto old_obstacle_last_timestamps = obstacle_last_timestamps_;
        auto old_obstacle_first_timestamps = obstacle_first_timestamps_;

        clearMapAll();
         // 设置地图原点
        map_origin_ = Eigen::Vector3d(-map_size_x_ / 2.0, -map_size_y_ / 2.0, -map_size_z_ / 2.0);
        last_inflated_2d_map_.header.frame_id = "map";
        last_inflated_2d_map_.info.resolution = resolution_;
        last_inflated_2d_map_.info.width = grid_size_x_;
        last_inflated_2d_map_.info.height = grid_size_y_;
        last_inflated_2d_map_.info.origin.position.x = map_origin_.x();
        last_inflated_2d_map_.info.origin.position.y = map_origin_.y();
        last_inflated_2d_map_.info.origin.position.z = 0.0;
        last_inflated_2d_map_.info.origin.orientation.w = 1.0;
        last_inflated_2d_map_.data.resize(grid_size_x_ * grid_size_y_, -1); // 初始化为未知


        if (has_static_map_ && static_map_on_) {
            RCLCPP_INFO(node_->get_logger(), "map_origin_: %f, %f, %f", map_origin_.x(), map_origin_.y(), map_origin_.z());
            RCLCPP_INFO(node_->get_logger(), "resolution_: %f", resolution_);
            RCLCPP_INFO(node_->get_logger(), "grid_size_x_: %d, grid_size_y_: %d, grid_size_z_: %d", grid_size_x_, grid_size_y_, grid_size_z_);
            RCLCPP_INFO(node_->get_logger(), "static_map_origin_x_: %f, static_map_origin_y_: %f", static_map_origin_x_, static_map_origin_y_);
            RCLCPP_INFO(node_->get_logger(), "static_map_width_: %d, static_map_height_: %d", static_map_width_, static_map_height_);
            RCLCPP_INFO(node_->get_logger(), "static_map_resolution_: %f", static_map_resolution_);

            double grid_map_size_x_meter = grid_size_x_ * resolution_;
            double grid_map_size_y_meter = grid_size_y_ * resolution_;
            double grid_map_origin_x_ = offset_double.x() - grid_map_size_x_meter / 2;
            double grid_map_origin_y_ = offset_double.y() - grid_map_size_y_meter / 2;
            RCLCPP_INFO(node_->get_logger(), "grid_map_origin_x_: %f, grid_map_origin_y_: %f", grid_map_origin_x_, grid_map_origin_y_);

            offset_x_ = static_cast<int>((grid_map_origin_x_ - static_map_origin_x_) / resolution_);
            offset_y_ = static_cast<int>((grid_map_origin_y_ - static_map_origin_y_) / resolution_);
            RCLCPP_INFO(node_->get_logger(), "grid_map_ to static_map offset_x_: %d, offset_y_: %d", offset_x_, offset_y_);
            int num_occupied = 0;
            for (int i = 0; i < grid_size_y_; ++i)
            {
                for (int j = 0; j < grid_size_x_; ++j)
                {
                    int idx_static = (i + offset_y_) * static_map_width_ + (j + offset_x_);
                    for (int z = static_cast<int>(-grid_size_z_ / 2); z < static_cast<int>(grid_size_z_ / 2); ++z)
                    {
                        int idx_grid = toAddress(j, i, z);
                        if (static_grid_map_raw_[idx_static] == CellState::OCCUPIED) {
                            num_occupied++;
                            is_static_loaded_map_[idx_grid] = true;
                        }
                        grid_map_[idx_grid] = static_grid_map_raw_[idx_static];
                    }
                }
            }
            RCLCPP_INFO(node_->get_logger(), "static_grid_map_ loaded, occupied num: %d", num_occupied);
            
        }
    }

    void GridMap::clickCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg)
    {
        RCLCPP_INFO(node_->get_logger(), "clicked_point: %f, %f, %f", msg->point.x, msg->point.y, msg->point.z);
        Eigen::Vector3i index = posToIndex(Eigen::Vector3d(msg->point.x, msg->point.y, msg->point.z));
        clicked_point_set_.push_back(toAddress(index.x(), index.y(), index.z()));
        RCLCPP_INFO(node_->get_logger(), "clicked_point_set_.size(): %d", clicked_point_set_.size());
    }

    void GridMap::poseCallback(const nav_msgs::msg::Odometry::SharedPtr odom)
    {
        current_position_ = Eigen::Vector3d(
            odom->pose.pose.position.x,
            odom->pose.pose.position.y,
            odom->pose.pose.position.z);
        current_orientation_ = Eigen::Quaterniond(
            odom->pose.pose.orientation.w,
            odom->pose.pose.orientation.x,
            odom->pose.pose.orientation.y,
            odom->pose.pose.orientation.z);
        pose_received_ = true;
        last_odom_time_ = current_odom_time_;
        current_odom_time_ = node_->now().seconds();
    }

    bool GridMap::checkOdom()
    {
        // 检查是否从未收到过里程计数据
        if (last_odom_time_ == 0.0)
        {
            RCLCPP_WARN(node_->get_logger(), "未收到里程计数据");
            // 发布里程计无效消息
            auto invalid_msg = std::make_unique<std_msgs::msg::Empty>();
            odom_invalid_pub_->publish(std::move(invalid_msg));
            return false;
        }
        
        // 计算当前时间与上次里程计数据的时间差
        double current_time = node_->now().seconds();
        // 如果超过3秒没有收到里程计数据，认为传感器停止
        if (current_time - current_odom_time_ > 3)
        {
            RCLCPP_WARN(node_->get_logger(), "当前时间: %.3f秒, 上次里程计时间: %.3f秒", current_time, last_odom_time_);
            // 发布里程计无效消息
            auto invalid_msg = std::make_unique<std_msgs::msg::Empty>();
            odom_invalid_pub_->publish(std::move(invalid_msg));
            return false;
        }
        
        return true;
    }

    void GridMap::depthImageCallback(const sensor_msgs::msg::Image::SharedPtr depth_img)
    {
        // RCLCPP_INFO(node_->get_logger(), "Depth image callback");
        try
        {
            current_depth_image_ = cv_bridge::toCvShare(depth_img);
            depth_image_received_ = true;
            if (depth_image_received_)
            {
                // RCLCPP_INFO(node_->get_logger(), "Depth image received");
            }
            else
            {
                // RCLCPP_ERROR(node_->get_logger(), "Depth image not received");
            }
        }
        catch (cv_bridge::Exception &e)
        {
            RCLCPP_ERROR(node_->get_logger(), "CV bridge exception: %s", e.what());
        }
        catch (std::exception &e)
        {
            RCLCPP_ERROR(node_->get_logger(), "Exception in depth image callback: %s", e.what());
        }
        last_depth_image_time_ = current_depth_image_time_;
        current_depth_image_time_ = node_->now().seconds();
        //depth_img->header.stamp.sec + depth_img->header.stamp.nanosec * 1e-9;
    }

    bool GridMap::checkDepthSensor()
    {
        // 检查是否从未收到过深度图数据
        if (last_depth_image_time_ == 0.0)
        {
            RCLCPP_WARN(node_->get_logger(), "未收到深度图数据");
            // 发布深度图无效消息
            auto invalid_msg = std::make_unique<std_msgs::msg::Empty>();
            depth_image_invalid_pub_->publish(std::move(invalid_msg));
            return false;
        }
        
        // 计算当前时间与上次深度图数据的时间差
        double current_time = node_->now().seconds();
        if (current_time - current_depth_image_time_ > 3)
        {
            RCLCPP_WARN(node_->get_logger(), "当前时间: %.3f秒, 上次深度图时间: %.3f秒", current_time, last_depth_image_time_);
            // 发布深度图无效消息
            auto invalid_msg = std::make_unique<std_msgs::msg::Empty>();
            depth_image_invalid_pub_->publish(std::move(invalid_msg));
            return false;
        }
        
        return true;
    }

    // 提取深度图处理逻辑
    cv::Mat GridMap::processDepthImage(const cv::Mat& raw_depth)
    {
        cv::Mat downsampled, filtered1, filtered2, result;
        cv::resize(raw_depth, downsampled, cv::Size(), 0.5, 0.5, cv::INTER_NEAREST);
        cv::medianBlur(downsampled, filtered1, 5);
        cv::medianBlur(filtered1, filtered2, 5);
        cv::resize(filtered2, result, raw_depth.size(), 0, 0, cv::INTER_NEAREST);
        return result;
    }

    // 通用的深度值提取函数
    float GridMap::extractDepthValue(const cv::Mat& depth_image, int u, int v)
    {
        if (depth_image.type() == CV_16UC1)
        {
            return static_cast<float>(depth_image.at<uint16_t>(v, u)) / 1000.0f;
        }
        else if (depth_image.type() == CV_32FC1)
        {
            return depth_image.at<float>(v, u);
        }
        return 0.0f;
    }

    // 通用的深度图遍历函数
    void GridMap::forEachDepthPixel(const cv::Mat& depth_image, 
                                   std::function<void(int u, int v, float depth)> pixel_processor)
    {
        const int start_row = static_cast<int>(cut_upper_ratio_ * depth_image.rows);
        const int end_row = static_cast<int>(cut_lower_ratio_ * depth_image.rows);
        const int step_v = std::max(depth_sampling_step_, 5);
        const int step_u = std::max(depth_sampling_step_, 5);

        for (int v = start_row; v < end_row; v += step_v)
        {
            for (int u = 0; u < depth_image.cols; u += step_u)
            {
                if ((u + v) % 4 != 0) continue;  // 简单随机稀疏化
                float depth = extractDepthValue(depth_image, u, v);
                pixel_processor(u, v, depth);
                    
            }
        }
    }

    // 通用的坐标转换函数
    Eigen::Vector3d GridMap::cameraToWorld(const Eigen::Vector3d& camera_point, const CameraParams& params)
    {
        return params.camera_pos + Eigen::Vector3d(
            params.R[0][0] * camera_point.x() + params.R[0][1] * camera_point.y() + params.R[0][2] * camera_point.z(),
            params.R[1][0] * camera_point.x() + params.R[1][1] * camera_point.y() + params.R[1][2] * camera_point.z(),
            params.R[2][0] * camera_point.x() + params.R[2][1] * camera_point.y() + params.R[2][2] * camera_point.z());
    }

    // 通用的3D点计算函数
    Eigen::Vector3d GridMap::compute3DPoint(int u, int v, float depth)
    {
        return Eigen::Vector3d(
            depth_sample_x_[u] * depth,
            depth_sample_y_[v] * depth,
            depth);
    }

    // 提取坐标转换逻辑
    Eigen::Matrix4d GridMap::computeCameraTransform()
    {
        static Eigen::Matrix4d last_cam2world = Eigen::Matrix4d::Identity();
        static bool matrix_cached = false;

        if (!matrix_cached || 
            (current_position_ - last_position_).norm() > 0.01 || 
            (current_orientation_.coeffs() - last_orientation_.coeffs()).norm() > 0.01)
        {
            Eigen::Quaterniond body_q = Eigen::Quaterniond(current_orientation_.w(),
                                                       current_orientation_.x(),
                                                       current_orientation_.y(),
                                                       current_orientation_.z());
            Eigen::Matrix3d body_r_m = body_q.toRotationMatrix();
            Eigen::Matrix4d body2world;
            body2world.block<3, 3>(0, 0) = body_r_m;
            body2world(0, 3) = current_position_.x();
            body2world(1, 3) = current_position_.y();
            body2world(2, 3) = current_position_.z();
            body2world(3, 3) = 1.0;
            last_cam2world = body2world * cam2body_;

            last_position_ = current_position_;
            last_orientation_ = current_orientation_;
            matrix_cached = true;
        }
        return last_cam2world;
    }

    void GridMap::updateMapFromDepthImage(const std::shared_ptr<rclcpp::TimerBase> /*event*/)
    {
        if (!pose_received_ || !depth_image_received_)
        {
            RCLCPP_WARN_THROTTLE(
                node_->get_logger(),
                *node_->get_clock(),
                1000,
                "No pose data received yet, skipping depth image processing");
            return;
        }

        // 如果设置了清理标志，则清理地图
        static int frame_count_ = 0;
        if (frame_count_ % 3 == 0)
        {
            inflated_map_.assign(grid_size_x_ * grid_size_y_ * grid_size_z_, false);
            
            if (clear_map_flag_)
                clearMap();
        }
        frame_count_++;

        // 检查深度图类型和尺寸
        if (current_depth_image_->image.empty())
        {
            RCLCPP_ERROR(node_->get_logger(), "Empty depth image received");
            return;
        }

        // 计算变换矩阵
        Eigen::Matrix4d cam2world = computeCameraTransform();
        const cv::Mat &depth_mat = current_depth_image_->image;

        current_body_position_ = cam2world.block<3, 1>(0, 3);
        
        // 发布机器人本体位姿
        publishRobotBodyPose(cam2world);
        
        // 处理深度图
        filtered_depth_image_ = processDepthImage(depth_mat);

        // 使用缓存的相机参数
        CameraParams camera_params = getCameraParams();
        
        // 预分配更新队列
        std::vector<UpdateInfo> update_vector;
        update_vector.reserve(1000);
        
        // 处理深度图数据
        processDepthImageData(filtered_depth_image_, camera_params, update_vector);
        
        // 批量处理更新
        processMapUpdates(update_vector);

        // --- 添加计时结束和日志输出 ---
        // auto end_time = node_->get_clock()->now();
        // auto duration = end_time - start_time;
        // RCLCPP_INFO_THROTTLE(
        //     node_->get_logger(),
        //     *node_->get_clock(),
        //     1000, // 每 1000ms (1s) 打印一次
        //     "updateMapFromDepthImage duration: %.3f ms",
        //     duration.seconds() * 1000.0);
        // -----------------------------
    }

    void GridMap::inflateObstacles(const std::shared_ptr<rclcpp::TimerBase> /*event*/)
    {
        RCLCPP_INFO(node_->get_logger(), "Inflating obstacles...");
        // std::lock_guard<std::mutex> lock(map_mutex_);

        // 创建距离场
        std::vector<float> distance_field(grid_size_x_ * grid_size_y_ * grid_size_z_, INFINITY);

// 初始化障碍物点的距离为0
#pragma omp parallel for
        for (int i = 0; i < grid_size_x_ * grid_size_y_ * grid_size_z_; ++i)
        {
            if (grid_map_[i] == CellState::OCCUPIED)
            {
                distance_field[i] = 0.0f;
            }
        }

        RCLCPP_INFO(node_->get_logger(), "Distance field initialized.");

// 前向扫描
#pragma omp parallel for collapse(2)
        for (int z = 0; z < grid_size_z_; ++z)
        {
            for (int y = 0; y < grid_size_y_; ++y)
            {
                for (int x = 0; x < grid_size_x_; ++x)
                {
                    int idx = toAddress(x, y, z);
                    float min_dist = distance_field[idx];

                    // 检查前方的相邻点
                    if (x > 0)
                        min_dist = std::min(min_dist, distance_field[toAddress(x - 1, y, z)] + 1.0f);
                    if (y > 0)
                        min_dist = std::min(min_dist, distance_field[toAddress(x, y - 1, z)] + 1.0f);
                    if (z > 0)
                        min_dist = std::min(min_dist, distance_field[toAddress(x, y, z - 1)] + 1.0f);

                    distance_field[idx] = min_dist;
                }
            }
        }

        RCLCPP_INFO(node_->get_logger(), "Distance field computed.");

// 后向扫描
#pragma omp parallel for collapse(2)
        for (int z = grid_size_z_ - 1; z >= 0; --z)
        {
            for (int y = grid_size_y_ - 1; y >= 0; --y)
            {
                for (int x = grid_size_x_ - 1; x >= 0; --x)
                {
                    int idx = toAddress(x, y, z);
                    float min_dist = distance_field[idx];

                    // 检查后方的相邻点
                    if (x < grid_size_x_ - 1)
                        min_dist = std::min(min_dist, distance_field[toAddress(x + 1, y, z)] + 1.0f);
                    if (y < grid_size_y_ - 1)
                        min_dist = std::min(min_dist, distance_field[toAddress(x, y + 1, z)] + 1.0f);
                    if (z < grid_size_z_ - 1)
                        min_dist = std::min(min_dist, distance_field[toAddress(x, y, z + 1)] + 1.0f);

                    distance_field[idx] = min_dist;
                }
            }
        }

        RCLCPP_INFO(node_->get_logger(), "Distance field computed.");

        // 设置膨胀区域
        const float inflate_dist = static_cast<float>(inflate_steps_);
#pragma omp parallel for
        for (int i = 0; i < grid_size_x_ * grid_size_y_ * grid_size_z_; ++i)
        {
            inflated_map_[i] = (distance_field[i] <= inflate_dist);
        }
        RCLCPP_INFO(node_->get_logger(), "Obstacles inflated.");
    }

    nav_msgs::msg::OccupancyGrid GridMap::getInflated2DMap() const
    {
        std::shared_lock read_lock(map_2d_mutex_);
        return last_inflated_2d_map_;
    }

    // 通用的地图数据生成函数
    void GridMap::generateMapData(nav_msgs::msg::OccupancyGrid& map_msg, nav_msgs::msg::OccupancyGrid& inflated_map_msg)
    {
        rclcpp::Time current_time = node_->now();

        // 设置元数据
        {
            std::shared_lock read_lock(map_2d_mutex_);
            map_msg.header.frame_id = last_inflated_2d_map_.header.frame_id;
            map_msg.info = last_inflated_2d_map_.info;
        }
        map_msg.header.stamp = current_time;
        inflated_map_msg.header = map_msg.header;
        inflated_map_msg.info = map_msg.info;

        // 初始化地图数据
        const int map_size = grid_size_x_ * grid_size_y_;
        map_msg.data.resize(map_size, 0);
        inflated_map_msg.data.resize(map_size, 0);

        // 使用并行化填充地图数据
        #pragma omp parallel for collapse(2)
        for (int i = 0; i < grid_size_x_; ++i)
        {
            for (int j = 0; j < grid_size_y_; ++j)
            {
                int idx = j * grid_size_x_ + i;
                bool has_obstacle = false;
                bool is_inflated = false;
                for (int k = 0; k < grid_size_z_; ++k)
                {
                    if (grid_map_[toAddress(i, j, k)] == CellState::OCCUPIED)
                    {
                        has_obstacle = true;
                    }
                    if (inflated_map_[toAddress(i, j, k)])
                    {
                        is_inflated = true;
                    }
                    if (has_obstacle && is_inflated)
                        break;
                }
                if (has_obstacle)
                    map_msg.data[idx] = 100;
                if (is_inflated)
                    inflated_map_msg.data[idx] = 100;
            }
        }
    }

    void GridMap::publishMap(const std::shared_ptr<rclcpp::TimerBase> /*event*/)
    {
        std::lock_guard<std::mutex> lock(map_mutex_);

        auto map_msg = std::make_unique<nav_msgs::msg::OccupancyGrid>();
        auto inflated_map_msg = std::make_unique<nav_msgs::msg::OccupancyGrid>();
        
        generateMapData(*map_msg, *inflated_map_msg);

        // 更新缓存的2D膨胀地图
        {
            std::unique_lock write_lock(map_2d_mutex_);
            last_inflated_2d_map_.header = inflated_map_msg->header;
            last_inflated_2d_map_.info = inflated_map_msg->info;
            last_inflated_2d_map_.data = inflated_map_msg->data;
        }

        // 发布地图
        map_pub_->publish(std::move(map_msg));
        
        auto inflated_map_to_publish = std::make_unique<nav_msgs::msg::OccupancyGrid>();
        {
            std::shared_lock read_lock(map_2d_mutex_);
            *inflated_map_to_publish = last_inflated_2d_map_;
        }
        inflated_map_pub_->publish(std::move(inflated_map_to_publish));
    }

    bool GridMap::loadStaticMapFromPGM(const std::string &filename)
    {
        std::ifstream file(filename, std::ios::in | std::ios::binary);
        if (!file)
        {
            RCLCPP_ERROR(node_->get_logger(), "无法打开静态地图文件: %s", filename.c_str());
            return false;
        }

        // 读取PGM头部
        std::string format;
        int width, height, max_val;
        file >> format;

        // 跳过注释
        char ch = file.get();
        while (ch == '\n' || ch == ' ')
            ch = file.get();
        if (ch == '#')
        {
            std::string comment;
            std::getline(file, comment);
            ch = file.get();
            while (ch == '\n' || ch == ' ')
                ch = file.get();
        }
        else
        {
            file.putback(ch);
        }

        file >> width >> height >> max_val;
        // 跳过最后一个空白字符
        file.get();

        RCLCPP_INFO(node_->get_logger(), "正在加载PGM静态地图: 格式=%s, 尺寸=%dx%d, 最大值=%d",
                    format.c_str(), width, height, max_val);

        // 检查格式
        if (format != "P2" && format != "P5")
        {
            RCLCPP_ERROR(node_->get_logger(), "不支持的PGM格式: %s", format.c_str());
            return false;
        }

        // 读取图像数据
        std::vector<unsigned char> pgm_data(width * height);

        if (format == "P2")
        { // ASCII 格式
            for (int i = 0; i < height; i++)
            {
                for (int j = 0; j < width; j++)
                {
                    int val;
                    file >> val;
                    pgm_data[i * width + j] = static_cast<unsigned char>(val);
                }
            }
        }
        else
        { // P5 二进制格式
            file.read(reinterpret_cast<char *>(pgm_data.data()), width * height);
        }

        if (file.fail())
        {
            RCLCPP_ERROR(node_->get_logger(), "读取PGM数据时出错");
            return false;
        }
        
        double static_map_resolution = static_map_resolution_;
        double static_map_width_meter = width * static_map_resolution;
        double static_map_height_meter = height * static_map_resolution;
        static_map_width_ = static_cast<int>(static_map_width_meter / resolution_);
        static_map_height_ = static_cast<int>(static_map_height_meter / resolution_);
        RCLCPP_INFO(node_->get_logger(), "全静态地图尺寸: %d x %d， 分辨率: %f", static_map_width_, static_map_height_, resolution_);
        static_grid_map_raw_.resize(static_map_width_ * static_map_height_, CellState::UNKNOWN);

        int num_occupied = 0;
        
        for (int i = 0; i < static_map_height_; ++i)
        {
            for (int j = 0; j < static_map_width_; ++j)
            {
                double x = i * resolution_;
                double y = j * resolution_;
                int idx_x = static_cast<int>((x / static_map_resolution));
                int idx_y = static_cast<int>((y / static_map_resolution));
                int idx_pgm = idx_x * width + idx_y;
                unsigned char val = pgm_data[idx_pgm];
                CellState state = (val < 128) ? CellState::OCCUPIED : CellState::UNKNOWN;
                if (state == CellState::OCCUPIED)
                    num_occupied++;
                int idx_static = i * static_map_width_ + j;
                static_grid_map_raw_[idx_static] = state;
            }
        }
        RCLCPP_INFO(node_->get_logger(), "raw静态地图加载完成, 障碍物数量: %d", num_occupied);
        return true;
    }

    // 添加析构函数的定义
    GridMap::~GridMap()
    {
        // 清理资源（如果有的话）
    }

    // --- 新增：处理和发布地图的回调函数实现 ---
    void GridMap::processAndPublishMapCallback()
    {
        // 尝试获取互斥锁，如果获取失败则跳过本次执行
        std::unique_lock<std::mutex> lock(*callback_mutex_, std::try_to_lock);
        if (!lock.owns_lock()) {
            RCLCPP_WARN_THROTTLE(
                node_->get_logger(),
                *node_->get_clock(),
                1000,
                "processAndPublishMapCallback: 上一次回调还在执行，跳过本次调用");
            return;
        }
        
        auto callback_start_time = node_->get_clock()->now();
        
        // 1. 更新地图（无锁处理）
        updateMapFromDepthImage(nullptr);

        // 2. 发布障碍物mask（如果需要）
        if (dev_flag_)
        {
            publishObstacleMaskImage();
        }

        // 3. 膨胀障碍物（在更新地图后）
        {
            std::lock_guard<std::mutex> lock(map_mutex_);
            inflateObstaclesInRegion(accumulated_update_min_, accumulated_update_max_);
        }

        // 4. 生成并发布2D地图
        publishMapData();

        map_update_signal_pub_->publish(std_msgs::msg::Empty());

        // 5. 发布 3d 地图
        // --- 发布 3D 障碍物可视化 Marker ---
        {
            visualization_msgs::msg::MarkerArray marker_array;
            int marker_id = 0;
            rclcpp::Time now = node_->now();

            // 只在主线程锁定地图
            std::lock_guard<std::mutex> lock(map_mutex_);

            for (int x = 0; x < grid_size_x_; ++x)
            {
                for (int y = 0; y < grid_size_y_; ++y)
                {
                    for (int z = 0; z < grid_size_z_; ++z)
                    {
                        int idx = toAddress(x, y, z);
                        if (grid_map_[idx] == CellState::OCCUPIED && !is_static_loaded_map_[idx])
                        {
                            visualization_msgs::msg::Marker marker;
                            marker.header.frame_id = "map";
                            marker.header.stamp = now;
                            marker.ns = "obstacles_3d";
                            marker.id = marker_id++;
                            marker.type = visualization_msgs::msg::Marker::CUBE;
                            marker.action = visualization_msgs::msg::Marker::ADD;
                            marker.pose.position.x = map_origin_(0) + (x + 0.5) * resolution_;
                            marker.pose.position.y = map_origin_(1) + (y + 0.5) * resolution_;
                            marker.pose.position.z = map_origin_(2) + (z + 0.5) * resolution_;
                            marker.pose.orientation.x = 0.0;
                            marker.pose.orientation.y = 0.0;
                            marker.pose.orientation.z = 0.0;
                            marker.pose.orientation.w = 1.0;
                            marker.scale.x = resolution_;
                            marker.scale.y = resolution_;
                            marker.scale.z = resolution_;

                            // 根据高度设置颜色：从绿色到红色的梯度
                            // 计算高度归一化值 (0.0 到 1.0)
                            double z_world = map_origin_(2) + (z + 0.5) * resolution_;
                            double z_min = map_origin_(2);
                            double z_max = map_origin_(2) + grid_size_z_ * resolution_;
                            double z_normalized = (z_world - z_min) / (z_max - z_min);
                            z_normalized = std::max(0.0, std::min(1.0, z_normalized)); // 限制在 [0, 1]
                            
                            // 从绿色(0,1,0)到红色(1,0,0)的线性插值
                            marker.color.r = static_cast<float>(z_normalized);      // 0.0 -> 1.0 (低->高)
                            marker.color.g = static_cast<float>(1.0 - z_normalized); // 1.0 -> 0.0 (低->高)
                            marker.color.b = 0.0f;
                            marker.color.a = 1.0f;
                            marker.lifetime = rclcpp::Duration(0, 500000000); // 0.5秒
                            marker_array.markers.push_back(marker);
                        } 
                    }
                }
            }
            // 发布 MarkerArray
            obstacle_marker_pub_->publish(marker_array);
        }



        // --- 添加回调总计时结束和日志输出 ---
        auto callback_end_time = node_->get_clock()->now();
        auto callback_duration = callback_end_time - callback_start_time;
        RCLCPP_INFO_THROTTLE(
            node_->get_logger(),
            *node_->get_clock(),
            1000, // 每 1s 打印一次
            "processAndPublishMapCallback total duration: %.3f ms",
            callback_duration.seconds() * 1000.0);
        // -----------------------------------
    }
    // --------------------------------

    // 发布障碍物mask彩色图像
    void GridMap::publishObstacleMaskImage()
    {
        if (!pose_received_ || !depth_image_received_ || !obstacle_mask_image_pub_)
            return;

        const cv::Mat &depth_mat = current_depth_image_->image;
        cv::Mat processed_depth = processDepthImage(depth_mat);
        cv::Mat mask_img(processed_depth.rows, processed_depth.cols, CV_8UC3, cv::Scalar(0, 0, 0));
        
        CameraParams params = getCameraParams();
        
        forEachDepthPixel(processed_depth, [this, &mask_img, &params](int u, int v, float depth) {
            // 计算3D点
            Eigen::Vector3d camera_point = compute3DPoint(u, v, depth);
            
            // 转换到世界坐标系
            Eigen::Vector3d world_point = cameraToWorld(camera_point, params);
                
            if (world_point.z() > params.min_obstacle_height - 0.33)
            {
                Eigen::Vector3i idx = posToIndex(world_point);
                int buffer_idx = toAddress(idx);
                if (!isInMap(idx)) return;
                if (grid_map_[buffer_idx] == CellState::OCCUPIED)
                {
                    mask_img.at<cv::Vec3b>(v, u) = cv::Vec3b(0, 0, 255); // 红色
                }
            }
        });
        
        cv_bridge::CvImage out_msg;
        out_msg.header = obstacle_mask_header_;
        out_msg.encoding = "bgr8";
        out_msg.image = mask_img;
        obstacle_mask_image_pub_->publish(*out_msg.toImageMsg());
    }

    void GridMap::resetGrid(int idx, bool reset_first)
    {
        grid_map_[idx] = CellState::UNKNOWN;
	    log_odds_buffer_[idx] = 0.0;

	    obstacle_last_timestamps_[idx] = 0.0;
        if (reset_first)
            obstacle_first_timestamps_[idx] = 0.0;
    }

    // 计算相机参数
    GridMap::CameraParams GridMap::computeCameraParams(const Eigen::Matrix4d& cam2world)
    {
        CameraParams params;
        params.camera_pos = current_position_;
        params.floor_height = params.camera_pos.z() - camera_height_;
        params.min_depth = min_depth_;
        params.max_depth = max_depth_;
        params.min_obstacle_height = min_obstacle_height_;
        params.max_obstacle_height = max_obstacle_height_;

        // 从四元数创建旋转矩阵
        Eigen::Quaterniond q1 = Eigen::Quaterniond(cam2world.block<3, 3>(0, 0));
        tf2::Quaternion q(q1.x(), q1.y(), q1.z(), q1.w());
        params.R = tf2::Matrix3x3(q);

        return params;
    }

    // 通用的相机参数计算函数（带缓存）
    GridMap::CameraParams GridMap::getCameraParams()
    {
        static CameraParams cached_params;
        static bool params_cached = false;
        static Eigen::Vector3d last_camera_pos = Eigen::Vector3d::Zero();
        static Eigen::Quaterniond last_orientation = Eigen::Quaterniond::Identity();

        // 检查是否需要重新计算
        if (!params_cached || 
            (current_position_ - last_camera_pos).norm() > 0.01 || 
            (current_orientation_.coeffs() - last_orientation.coeffs()).norm() > 0.01)
        {
            Eigen::Matrix4d cam2world = computeCameraTransform();
            cached_params = computeCameraParams(cam2world);
            
            last_camera_pos = current_position_;
            last_orientation = current_orientation_;
            params_cached = true;
        }
        
        return cached_params;
    }

    // 处理深度图数据
    void GridMap::processDepthImageData(const cv::Mat& filtered_depth, const CameraParams& params, std::vector<UpdateInfo>& updates)
    {
        forEachDepthPixel(filtered_depth, [this, &params, &updates](int u, int v, float depth) {
            // 计算3D点
            Eigen::Vector3d camera_point = compute3DPoint(u, v, depth);

            // 转换到世界坐标系
            Eigen::Vector3d world_point = cameraToWorld(camera_point, params);

            // 检查高度条件
            bool valid_height = (isInMap(world_point) && 
                world_point.z() > params.floor_height + params.min_obstacle_height && 
                world_point.z() < params.max_obstacle_height + params.floor_height &&
                depth <= max_depth_ && std::isfinite(depth));

            // 射线追踪
            RayCaster raycaster;
            raycaster.setInput(params.camera_pos, world_point, resolution_,
                             Eigen::Vector3i(grid_size_x_, grid_size_y_, grid_size_z_), this);

            Eigen::Vector3i ray_idx;
            while (raycaster.step(ray_idx))
            {
                if (!isInMap(ray_idx)) continue;

                int buffer_idx = toAddress(ray_idx);
                if (count_hit_and_miss_[buffer_idx] == 0)
                {
                    UpdateInfo info;
                    info.idx = buffer_idx;
                    info.hit = false;
                    updates.push_back(info);
                }
                count_hit_and_miss_[buffer_idx]++;

                accumulated_update_min_ = Eigen::Vector3i(std::min(accumulated_update_min_.x(), ray_idx.x()),
                                                      std::min(accumulated_update_min_.y(), ray_idx.y()),
                                                      std::min(accumulated_update_min_.z(), ray_idx.z()));
                accumulated_update_max_ = Eigen::Vector3i(std::max(accumulated_update_max_.x(), ray_idx.x()),
                                                      std::max(accumulated_update_max_.y(), ray_idx.y()),
                                                      std::max(accumulated_update_max_.z(), ray_idx.z()));
            }

            // 处理射线终点
            if (valid_height)
            {
                int buffer_idx = toAddress(ray_idx);
                if (count_hit_and_miss_[buffer_idx] == 0)
                {
                    UpdateInfo info;
                    info.idx = buffer_idx;
                    info.hit = true;
                    updates.push_back(info);
                }
                count_hit_and_miss_[buffer_idx]++;
                count_hit_[buffer_idx]++;


                accumulated_update_min_ = Eigen::Vector3i(std::min(accumulated_update_min_.x(), ray_idx.x()),
                                                      std::min(accumulated_update_min_.y(), ray_idx.y()),
                                                      std::min(accumulated_update_min_.z(), ray_idx.z()));
                accumulated_update_max_ = Eigen::Vector3i(std::max(accumulated_update_max_.x(), ray_idx.x()),
                                                      std::max(accumulated_update_max_.y(), ray_idx.y()),
                                                      std::max(accumulated_update_max_.z(), ray_idx.z()));
            }
        });
    }

    // 批量处理地图更新
    void GridMap::processMapUpdates(const std::vector<UpdateInfo>& updates)
    {
        if (updates.empty()) return;

        // 批量更新
        for (const auto& info : updates)
        {
            updateCellLogOdds(info.idx, info.hit);
        }

        for (const auto& idx : clicked_point_set_)
        {
            grid_map_[idx] = CellState::OCCUPIED;
            obstacle_last_timestamps_[idx] = node_->now().seconds();
            if (obstacle_first_timestamps_[idx] == 0.0)
                obstacle_first_timestamps_[idx] = node_->now().seconds();
        }
    }

    // 发布地图数据
    void GridMap::publishMapData()
    {
        auto map_msg = std::make_unique<nav_msgs::msg::OccupancyGrid>();
        auto inflated_map_msg = std::make_unique<nav_msgs::msg::OccupancyGrid>();
        
        // 短时间锁定地图数据
        {
            std::lock_guard<std::mutex> map_lock(map_mutex_);
            generateMapData(*map_msg, *inflated_map_msg);
        }

        // 更新缓存
        {
            std::unique_lock write_lock(map_2d_mutex_);
            last_inflated_2d_map_.header = inflated_map_msg->header;
            last_inflated_2d_map_.info = inflated_map_msg->info;
            last_inflated_2d_map_.data = inflated_map_msg->data;
        }

        // 发布地图
        map_pub_->publish(std::move(map_msg));
        
        auto inflated_map_to_publish = std::make_unique<nav_msgs::msg::OccupancyGrid>();
        {
            std::shared_lock read_lock(map_2d_mutex_);
            *inflated_map_to_publish = last_inflated_2d_map_;
        }
        inflated_map_pub_->publish(std::move(inflated_map_to_publish));
    }

    // 发布机器人本体位姿
    void GridMap::publishRobotBodyPose(const Eigen::Matrix4d& cam2world)
    {
        if (!robot_body_pose_pub_) return;

        geometry_msgs::msg::PoseStamped pose_msg;
        pose_msg.header.stamp = node_->now();
        pose_msg.header.frame_id = "map";

        // 提取位置
        pose_msg.pose.position.x = cam2world(0, 3);
        pose_msg.pose.position.y = cam2world(1, 3);
        pose_msg.pose.position.z = cam2world(2, 3);

        // 提取旋转矩阵并转换为四元数
        pose_msg.pose.orientation.x = current_orientation_.x();
        pose_msg.pose.orientation.y = current_orientation_.y();
        pose_msg.pose.orientation.z = current_orientation_.z();
        pose_msg.pose.orientation.w = current_orientation_.w();

        robot_body_pose_pub_->publish(pose_msg);
    }
} // namespace ground_robot_planner
