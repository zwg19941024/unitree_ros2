// file: src/rs_d435_node.cpp - 最简单版本
#include <librealsense2/rs.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>

using std::placeholders::_1;

class RsInfraDepthNode : public rclcpp::Node {
public:
    RsInfraDepthNode()
    : Node("rs_d435_node")
    {
        infra_pub_ = create_publisher<sensor_msgs::msg::Image>("/camera/infra1/image_rect_raw", 10);
        depth_pub_ = create_publisher<sensor_msgs::msg::Image>("/camera/depth/image_rect_raw", 10);
        rgb_pub_ = create_publisher<sensor_msgs::msg::Image>("/camera/color/image_rect_raw", 10);

        try {
            // 检查设备连接
            rs2::context ctx;
            auto devices = ctx.query_devices();
            if (devices.size() == 0) {
                RCLCPP_ERROR(get_logger(), "No RealSense devices found!");
                return;
            }
            
            RCLCPP_INFO(get_logger(), "Found %zu RealSense device(s)", devices.size());
            
            // 启动管道
            rs2::pipeline_profile profile = pipe_.start(cfg_);
            
            // 关闭红外发射器（但保留 infra1 流）
            try {
                auto depth_sensor = profile.get_device().first<rs2::depth_sensor>();
                depth_sensor.set_option(RS2_OPTION_EMITTER_ENABLED, 0);
                RCLCPP_INFO(get_logger(), "Infrared emitter disabled.");
            } catch (const rs2::error& e) {
                RCLCPP_WARN(get_logger(), "Failed to disable emitter: %s", e.what());
            }
            
            RCLCPP_INFO(get_logger(), "RealSense Infrared + Depth + RGB publisher started (emitter disabled).");
            
            // 打印内参
            printIntrinsics(profile);
        } catch (const rs2::error& e) {
            RCLCPP_ERROR(get_logger(), "RealSense error: %s", e.what());
            RCLCPP_ERROR(get_logger(), "Failed function: %s", e.get_failed_function().c_str());
            RCLCPP_ERROR(get_logger(), "Failed args: %s", e.get_failed_args().c_str());
            return;
        }

        timer_ = create_wall_timer(
            std::chrono::milliseconds(1000/30),   // 30 Hz
            std::bind(&RsInfraDepthNode::timerCallback, this));
    }

private:
    void printIntrinsics(const rs2::pipeline_profile& profile) {
        try {
            // 获取深度流的内参
            auto depth_stream = profile.get_stream(RS2_STREAM_DEPTH);
            if (depth_stream) {
                auto intrinsics = depth_stream.as<rs2::video_stream_profile>().get_intrinsics();
                RCLCPP_INFO(get_logger(), "=== Depth Camera Intrinsics ===");
                RCLCPP_INFO(get_logger(), "  Resolution: %dx%d", intrinsics.width, intrinsics.height);
                RCLCPP_INFO(get_logger(), "  fx: %.6f", intrinsics.fx);
                RCLCPP_INFO(get_logger(), "  fy: %.6f", intrinsics.fy);
                RCLCPP_INFO(get_logger(), "  cx: %.6f", intrinsics.ppx);
                RCLCPP_INFO(get_logger(), "  cy: %.6f", intrinsics.ppy);
                RCLCPP_INFO(get_logger(), "  Model: %s", 
                    intrinsics.model == RS2_DISTORTION_NONE ? "None" :
                    intrinsics.model == RS2_DISTORTION_MODIFIED_BROWN_CONRADY ? "Modified Brown Conrady" :
                    intrinsics.model == RS2_DISTORTION_INVERSE_BROWN_CONRADY ? "Inverse Brown Conrady" :
                    intrinsics.model == RS2_DISTORTION_FTHETA ? "FTheta" :
                    "Unknown");
                if (intrinsics.model != RS2_DISTORTION_NONE) {
                    RCLCPP_INFO(get_logger(), "  Distortion coefficients: [%.6f, %.6f, %.6f, %.6f, %.6f]",
                        intrinsics.coeffs[0], intrinsics.coeffs[1], intrinsics.coeffs[2],
                        intrinsics.coeffs[3], intrinsics.coeffs[4]);
                }
            }
            
            // 获取红外流1的内参
            auto ir1_stream = profile.get_stream(RS2_STREAM_INFRARED, 1);
            if (ir1_stream) {
                auto intrinsics = ir1_stream.as<rs2::video_stream_profile>().get_intrinsics();
                RCLCPP_INFO(get_logger(), "=== Infrared 1 Camera Intrinsics ===");
                RCLCPP_INFO(get_logger(), "  Resolution: %dx%d", intrinsics.width, intrinsics.height);
                RCLCPP_INFO(get_logger(), "  fx: %.6f", intrinsics.fx);
                RCLCPP_INFO(get_logger(), "  fy: %.6f", intrinsics.fy);
                RCLCPP_INFO(get_logger(), "  cx: %.6f", intrinsics.ppx);
                RCLCPP_INFO(get_logger(), "  cy: %.6f", intrinsics.ppy);
                RCLCPP_INFO(get_logger(), "  Model: %s", 
                    intrinsics.model == RS2_DISTORTION_NONE ? "None" :
                    intrinsics.model == RS2_DISTORTION_MODIFIED_BROWN_CONRADY ? "Modified Brown Conrady" :
                    intrinsics.model == RS2_DISTORTION_INVERSE_BROWN_CONRADY ? "Inverse Brown Conrady" :
                    intrinsics.model == RS2_DISTORTION_FTHETA ? "FTheta" :
                    "Unknown");
                if (intrinsics.model != RS2_DISTORTION_NONE) {
                    RCLCPP_INFO(get_logger(), "  Distortion coefficients: [%.6f, %.6f, %.6f, %.6f, %.6f]",
                        intrinsics.coeffs[0], intrinsics.coeffs[1], intrinsics.coeffs[2],
                        intrinsics.coeffs[3], intrinsics.coeffs[4]);
                }
            }
            
            // 获取 RGB 流的内参
            auto color_stream = profile.get_stream(RS2_STREAM_COLOR);
            if (color_stream) {
                auto intrinsics = color_stream.as<rs2::video_stream_profile>().get_intrinsics();
                RCLCPP_INFO(get_logger(), "=== RGB Camera Intrinsics ===");
                RCLCPP_INFO(get_logger(), "  Resolution: %dx%d", intrinsics.width, intrinsics.height);
                RCLCPP_INFO(get_logger(), "  fx: %.6f", intrinsics.fx);
                RCLCPP_INFO(get_logger(), "  fy: %.6f", intrinsics.fy);
                RCLCPP_INFO(get_logger(), "  cx: %.6f", intrinsics.ppx);
                RCLCPP_INFO(get_logger(), "  cy: %.6f", intrinsics.ppy);
                RCLCPP_INFO(get_logger(), "  Model: %s", 
                    intrinsics.model == RS2_DISTORTION_NONE ? "None" :
                    intrinsics.model == RS2_DISTORTION_MODIFIED_BROWN_CONRADY ? "Modified Brown Conrady" :
                    intrinsics.model == RS2_DISTORTION_INVERSE_BROWN_CONRADY ? "Inverse Brown Conrady" :
                    intrinsics.model == RS2_DISTORTION_FTHETA ? "FTheta" :
                    "Unknown");
                if (intrinsics.model != RS2_DISTORTION_NONE) {
                    RCLCPP_INFO(get_logger(), "  Distortion coefficients: [%.6f, %.6f, %.6f, %.6f, %.6f]",
                        intrinsics.coeffs[0], intrinsics.coeffs[1], intrinsics.coeffs[2],
                        intrinsics.coeffs[3], intrinsics.coeffs[4]);
                }
            }
        } catch (const rs2::error& e) {
            RCLCPP_WARN(get_logger(), "Failed to get intrinsics: %s", e.what());
        }
    }
    
    void timerCallback() {
        rs2::frameset frames;
        if (!pipe_.poll_for_frames(&frames)) return;

        auto depth = frames.get_depth_frame();
        auto ir1   = frames.get_infrared_frame(1);
        auto color = frames.get_color_frame();

        // 发布深度图像
        if (depth_pub_->get_subscription_count() > 0) {
            cv::Mat depth_mat(cv::Size(640,360), CV_16UC1, (void*)depth.get_data(), cv::Mat::AUTO_STEP);
            auto msg = cv_bridge::CvImage(std_msgs::msg::Header(), "16UC1", depth_mat).toImageMsg();
            msg->header.stamp = get_clock()->now();
            depth_pub_->publish(*msg);
        }

        // 发布红外图像
        if (infra_pub_->get_subscription_count() > 0) {
            cv::Mat ir_mat(cv::Size(640,360), CV_8UC1, (void*)ir1.get_data(), cv::Mat::AUTO_STEP);
            auto msg = cv_bridge::CvImage(std_msgs::msg::Header(), "mono8", ir_mat).toImageMsg();
            msg->header.stamp = get_clock()->now();
            infra_pub_->publish(*msg);
        }

        // 发布 RGB 图像
        if (rgb_pub_->get_subscription_count() > 0 && color) {
            // RealSense 返回的是 BGR 格式
            cv::Mat color_mat(cv::Size(640,480), CV_8UC3, (void*)color.get_data(), cv::Mat::AUTO_STEP);
            auto msg = cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", color_mat).toImageMsg();
            msg->header.stamp = get_clock()->now();
            rgb_pub_->publish(*msg);
        }
    }

    rs2::pipeline pipe_;
    rs2::config cfg_ = []{
        rs2::config c;
        c.enable_stream(RS2_STREAM_DEPTH, 640, 360, RS2_FORMAT_Z16, 30);
        c.enable_stream(RS2_STREAM_INFRARED, 1, 640, 360, RS2_FORMAT_Y8, 30);
        c.enable_stream(RS2_STREAM_COLOR, 640, 480, RS2_FORMAT_BGR8, 30);
        return c;
    }();
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr infra_pub_, depth_pub_, rgb_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RsInfraDepthNode>());
    rclcpp::shutdown();
    return 0;
}