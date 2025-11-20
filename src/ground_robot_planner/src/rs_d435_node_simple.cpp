// file: src/rs_d435_node_simple.cpp - 简化版RealSense节点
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
    : Node("rs_d435_node")
    {
        infra_pub_ = create_publisher<sensor_msgs::msg::Image>("/camera/infra1/image_rect_raw", 10);
        depth_pub_ = create_publisher<sensor_msgs::msg::Image>("/camera/depth/image_rect_raw", 10);

        // 简单的初始化
        initializeDevice();
        
        // 创建定时器
        timer_ = create_wall_timer(
            std::chrono::milliseconds(1000/30),   // 30 Hz
            std::bind(&RsInfraDepthNode::timerCallback, this));
    }

private:
    void initializeDevice() {
        try {
            // 停止现有管道（如果有）
            try {
                pipe_.stop();
            } catch (...) {
                // 忽略停止错误
            }
            
            // 等待一下
            std::this_thread::sleep_for(std::chrono::milliseconds(1000));
            
            // 启动管道
            pipe_.start(cfg_);
            is_connected_ = true;
            
            RCLCPP_INFO(get_logger(), "RealSense设备连接成功！");
            
        } catch (const rs2::error& e) {
            RCLCPP_ERROR(get_logger(), "RealSense初始化失败: %s", e.what());
            is_connected_ = false;
        }
    }

    void timerCallback() {
        if (!is_connected_) {
            // 简单的重连逻辑：每5秒尝试一次
            static auto last_attempt = std::chrono::steady_clock::now();
            auto now = std::chrono::steady_clock::now();
            if (std::chrono::duration_cast<std::chrono::seconds>(now - last_attempt).count() >= 5) {
                RCLCPP_INFO(get_logger(), "尝试重连RealSense设备...");
                initializeDevice();
                last_attempt = now;
            }
            return;
        }
        
        try {
            rs2::frameset frames;
            if (!pipe_.poll_for_frames(&frames)) {
                return;
            }
            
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
            is_connected_ = false;
        }
    }

    // 成员变量
    rs2::pipeline pipe_;
    rs2::config cfg_ = []{
        rs2::config c;
        c.enable_stream(RS2_STREAM_DEPTH, 640, 360, RS2_FORMAT_Z16, 30);
        c.enable_stream(RS2_STREAM_INFRARED, 1, 640, 360, RS2_FORMAT_Y8, 30);
        return c;
    }();
    
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr infra_pub_, depth_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    
    // 简单的状态管理
    bool is_connected_ = false;
};

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    
    RCLCPP_INFO(rclcpp::get_logger("main"), "启动简化版RealSense节点...");
    
    auto node = std::make_shared<RsInfraDepthNode>();
    
    try {
        rclcpp::spin(node);
    } catch (const std::exception& e) {
        RCLCPP_ERROR(rclcpp::get_logger("main"), "节点运行错误: %s", e.what());
    }
    
    rclcpp::shutdown();
    return 0;
}
