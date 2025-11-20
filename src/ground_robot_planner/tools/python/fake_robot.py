#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from std_msgs.msg import Header
import numpy as np
import math
import time

class SimpleRobotSimulator(Node):
    def __init__(self):
        super().__init__('simple_robot_simulator')

        # Robot state
        self.x = 2
        self.y = 1
        self.theta = 0.0  # orientation in radians
        self.vx = 0.0
        self.vtheta = 0.0
        
        # 添加深度图交替显示的计时器
        self.use_random_depth = True
        self.depth_switch_time = 0.0

        # Publishers
        self.odom_pub = self.create_publisher(Odometry, '/dm_unitree/robot_odom', 10)
        self.pose_pub = self.create_publisher(PoseStamped, '/dm_unitree/robot_pose', 10)
        self.depth_pub = self.create_publisher(Image, '/camera/depth/image_rect_raw', 10)
        self.offset_pub = self.create_publisher(PoseStamped, '/dm_unitree/robot_offset', 10)
        self.odom_utm_pub = self.create_publisher(Odometry, '/dm_unitree/robot_odom_utm', 10)

        # Subscriber
        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)

        # Timer (提高频率至 200Hz)
        self.timer = self.create_timer(0.005, self.update)

        self.last_time = self.get_clock().now()

    def cmd_vel_callback(self, msg: Twist):
        self.vx = msg.linear.x
        self.vy = msg.linear.y
        self.vtheta = msg.angular.z
        self.get_logger().info(f'Received cmd_vel: vx={self.vx:.2f}, vy={self.vy:.2f}, vtheta={self.vtheta:.2f}')

    def update(self):
        # Time delta
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds / 1e9
        self.last_time = now
        if dt > 0.1:
            dt = 0.1

        # Update robot pose
        self.x += self.vx * math.cos(self.theta) * dt
        self.y += self.vx * math.sin(self.theta) * dt
        self.theta += self.vtheta * dt

        # Publish odometry
        self.publish_odometry(now)

        # Publish pose
        self.publish_pose(now)

        # Publish fake depth image
        self.publish_depth(now)

    def publish_offset(self, now):
        offset = PoseStamped()
        offset.header.stamp = now.to_msg()
        offset.header.frame_id = 'map'
        offset.pose.position.x = 150.0
        offset.pose.position.y = 50.0
        self.offset_pub.publish(offset)

    def publish_odometry(self, now):
        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = math.sin(self.theta / 2.0)
        odom.pose.pose.orientation.w = math.cos(self.theta / 2.0)
        odom.twist.twist.linear.x = self.vx
        odom.twist.twist.angular.z = self.vtheta
        self.odom_pub.publish(odom)

        odom_utm = Odometry()
        odom_utm.header.stamp = now.to_msg()
        odom_utm.header.frame_id = 'odom'
        odom_utm.child_frame_id = 'base_link'
        odom_utm.pose.pose.position.x = self.x + 150.0
        odom_utm.pose.pose.position.y = self.y + 50.0
        odom_utm.pose.pose.orientation.z = math.sin(self.theta / 2.0)
        odom_utm.pose.pose.orientation.w = math.cos(self.theta / 2.0)
        odom_utm.twist.twist.linear.x = self.vx
        odom_utm.twist.twist.angular.z = self.vtheta
        self.odom_utm_pub.publish(odom_utm)

    def publish_pose(self, now):
        pose = PoseStamped()
        pose.header.stamp = now.to_msg()
        pose.header.frame_id = 'map'
        pose.pose.position.x = self.x
        pose.pose.position.y = self.y
        pose.pose.orientation.z = math.sin(self.theta / 2.0)
        pose.pose.orientation.w = math.cos(self.theta / 2.0)
        self.pose_pub.publish(pose)

    def publish_depth(self, now):
        # 检查是否需要切换深度图模式
        current_time = time.time()
        if current_time - self.depth_switch_time >= 5.0:  # 每5秒切换一次
            self.value = np.random.randint(1000, 4001) # 不再需要
            self.use_random_depth = True #not self.use_random_depth
            self.depth_switch_time = current_time
            self.get_logger().info(f'切换深度图模式: {"随机数据(多障碍物)" if self.use_random_depth else "全零数据"}')

        # 创建深度图消息
        width = 640
        height = 360
        
        depth_msg = Image()
        depth_msg.header.stamp = now.to_msg()
        depth_msg.header.frame_id = 'camera_depth_optical_frame'
        depth_msg.height = height
        depth_msg.width = width
        depth_msg.encoding = '16UC1'
        depth_msg.step = width * 2  # 2 bytes per pixel
        
        # 根据当前模式生成深度数据
        if self.use_random_depth:
            # 使用随机深度数据
            #depth_array = np.random.randint(0, 255, (height, width), dtype=np.uint16)
            
            # 创建基础背景（远距离）
            depth_array = np.ones((height, width), dtype=np.uint16) * 8000  # 8米(8000mm)作为背景
            
            # --- 生成多个随机障碍物 ---
            num_obstacles = np.random.randint(1, 6) # 随机生成 1 到 5 个障碍物
            # self.get_logger().info(f"生成 {num_obstacles} 个障碍物", throttle_duration_sec=1.0)

            for _ in range(num_obstacles):
                # 随机深度 (1m to 6m)
                obs_depth = np.random.randint(1000, 6001)
                # 随机大小 (宽度 5%~20%, 高度 5%~30%)
                obs_w = np.random.randint(int(width * 0.05), int(width * 0.20))
                obs_h = np.random.randint(int(height * 0.05), int(height * 0.30))
                # 随机中心位置 (确保障碍物在图像内)
                obs_u_center = np.random.randint(obs_w // 2, width - obs_w // 2)
                obs_v_center = np.random.randint(obs_h // 2, height - obs_h // 2)
                # 计算边界
                u_start = obs_u_center - obs_w // 2
                u_end = u_start + obs_w
                v_start = obs_v_center - obs_h // 2
                v_end = v_start + obs_h
                # 在数组上绘制障碍物
                depth_array[v_start:v_end, u_start:u_end] = obs_depth
                # self.get_logger().info(f"  障碍物: Depth={obs_depth/1000.0:.1f}m @({obs_u_center},{obs_v_center}), Size=({obs_w}x{obs_h})", throttle_duration_sec=1.0)
            # --------------------------
            
            # 添加一些噪声
            noise = np.random.randint(-100, 100, (height, width), dtype=np.int16)
            depth_array = np.clip(depth_array + noise, 0, 65535).astype(np.uint16)
        else:
            # 使用全零深度数据
            depth_array = np.zeros((height, width), dtype=np.uint16)
            
        depth_msg.data = depth_array.tobytes()
        
        self.depth_pub.publish(depth_msg)

def main(args=None):
    rclpy.init(args=args)
    node = SimpleRobotSimulator()
    node.publish_offset(node.get_clock().now())
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
