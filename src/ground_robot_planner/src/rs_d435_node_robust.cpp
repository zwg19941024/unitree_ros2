// file: src/rs_d435_node_robust.cpp - 带自动重连的RealSense节点
#include <librealsense2/rs.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <chrono>
#include <thread>

using std::placeholders::_1;

class RsInfraDepthNode : public rclcpp::Node {
public:
    RsInfraDepthNode()
    : Node("rs_d435_node"), is_connected_(false), reconnect_attempts_(0), last_frame_time_(0)
    {
        infra_pub_ = create_publisher<sensor_msgs::msg::Image>("/camera/infra1/image_rect_raw", 10);
        depth_pub_ = create_publisher<sensor_msgs::msg::Image>("/camera/depth/image_rect_raw", 10);

        // 初始化设备
        initializeDevice();
        
        // 创建定时器用于数据采集
        timer_ = create_wall_timer(
            std::chrono::milliseconds(1000/30),   // 30 Hz
            std::bind(&RsInfraDepthNode::timerCallback, this));
            
        // 创建重连定时器
        reconnect_timer_ = create_wall_timer(
            std::chrono::seconds(2),   // 每2秒检查一次连接
            std::bind(&RsInfraDepthNode::reconnectCallback, this));
    }

private:
    void initializeDevice() {
        try {
            // 停止现有管道
            if (pipe_.get_active_profile().get_streams().size() > 0) {
                pipe_.stop();
                RCLCPP_INFO(get_logger(), "停止现有RealSense管道");
            }
            
            // 检查设备连接
            rs2::context ctx;
            auto devices = ctx.query_devices();
            if (devices.size() == 0) {
                RCLCPP_WARN(get_logger(), "未找到RealSense设备，等待连接...");
                is_connected_ = false;
                return;
            }
            
            RCLCPP_INFO(get_logger(), "发现 %zu 个RealSense设备", devices.size());
            
            // 尝试启动管道
            pipe_.start(cfg_);
            is_connected_ = true;
            reconnect_attempts_ = 0;
            last_frame_time_ = get_clock()->now().seconds();
            
            RCLCPP_INFO(get_logger(), "RealSense设备连接成功！");
            
        } catch (const rs2::error& e) {
            RCLCPP_ERROR(get_logger(), "RealSense初始化失败: %s", e.what());
            RCLCPP_ERROR(get_logger(), "失败函数: %s", e.get_failed_function().c_str());
            RCLCPP_ERROR(get_logger(), "失败参数: %s", e.get_failed_args().c_str());
            is_connected_ = false;
        }
    }
    
    void reconnectCallback() {
        if (is_connected_) {
            // 检查是否还在接收数据
            double current_time = get_clock()->now().seconds();
            if (current_time - last_frame_time_ > 5.0) {  // 5秒没有数据认为断开
                RCLCPP_WARN(get_logger(), "检测到设备可能断开，尝试重连...");
                is_connected_ = false;
            } else {
                return;  // 设备正常，不需要重连
            }
        }
        
        if (!is_connected_) {
            reconnect_attempts_++;
            RCLCPP_INFO(get_logger(), "尝试重连RealSense设备 (第 %d 次)", reconnect_attempts_);
            
            try {
                initializeDevice();
            } catch (const std::exception& e) {
                RCLCPP_WARN(get_logger(), "重连失败: %s", e.what());
            }
        }
    }

    void timerCallback() {
        if (!is_connected_) {
            return;  // 设备未连接，跳过
        }
        
        try {
            rs2::frameset frames;
            if (!pipe_.poll_for_frames(&frames)) {
                return;  // 没有新帧
            }
            
            // 更新最后接收帧的时间
            last_frame_time_ = get_clock()->now().seconds();
            
            auto depth = frames.get_depth_frame();
            auto ir1   = frames.get_infrared_frame(1);

            // 发布深度图像
            if (depth_pub_->get_subscription_count() > 0) {
                cv::Mat depth_mat(cv::Size(640,360), CV_16UC1, (void*)depth.get_data(), cv::Mat::AUTO_STEP);
                auto msg = cv_bridge::CvImage(std_msgs::msg::Header(), "16UC1", depth_mat).toImageMsg();
                msg->header.stamp = get_clock()->now();
                msg->header.frame_id = "camera_depth_optical_frame";
                depth_pub_->publish(*msg);
            }

            // 发布红外图像
            if (infra_pub_->get_subscription_count() > 0) {
                cv::Mat ir_mat(cv::Size(640,360), CV_8UC1, (void*)ir1.get_data(), cv::Mat::AUTO_STEP);
                auto msg = cv_bridge::CvImage(std_msgs::msg::Header(), "mono8", ir_mat).toImageMsg();
                msg->header.stamp = get_clock()->now();
                msg->header.frame_id = "camera_infra1_optical_frame";
                infra_pub_->publish(*msg);
            }
            
        } catch (const rs2::error& e) {
            RCLCPP_ERROR(get_logger(), "RealSense数据采集错误: %s", e.what());
            is_connected_ = false;
        } catch (const std::exception& e) {
            RCLCPP_ERROR(get_logger(), "数据处理错误: %s", e.what());
        }
    }

    // 成员变量
    rs2::pipeline pipe_;
    rs2::config cfg_ = []{
        rs2::config c;
        // 启用深度流 - 640x360 @30Hz
        c.enable_stream(RS2_STREAM_DEPTH, 640, 360, RS2_FORMAT_Z16, 30);
        // 启用红外流 - 640x360 @30Hz  
        c.enable_stream(RS2_STREAM_INFRARED, 1, 640, 360, RS2_FORMAT_Y8, 30);
        return c;
    }();
    
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr infra_pub_, depth_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr reconnect_timer_;
    
    // 连接状态管理
    bool is_connected_;
    int reconnect_attempts_;
    double last_frame_time_;
};

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    
    RCLCPP_INFO(rclcpp::get_logger("main"), "启动带自动重连的RealSense节点...");
    
    auto node = std::make_shared<RsInfraDepthNode>();
    
    try {
        rclcpp::spin(node);
    } catch (const std::exception& e) {
        RCLCPP_ERROR(rclcpp::get_logger("main"), "节点运行错误: %s", e.what());
    }
    
    rclcpp::shutdown();
    return 0;
}
