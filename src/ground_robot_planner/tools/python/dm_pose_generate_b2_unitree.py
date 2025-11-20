#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
import pyproj
import numpy as np
import math
import json
import paho.mqtt.client as mqtt
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Header
from nav_msgs.msg import Path
import std_msgs.msg
import time
from std_msgs.msg import String

USING_GIVEN_OFFSET = False
offset_x = (758107.2 + 758049.94) / 2
offset_y = (2521585.8 + 2521500.8) / 2

class DMPoseGenerator(Node):
    def __init__(self):
        super().__init__('dm_pose_generator')

        self.get_data = False
        self.last_offset_x = 0.0
        self.last_offset_y = 0.0
        self.offset_x =  (758107.2 + 758049.94) / 2
        self.offset_y =  (2521585.8 + 2521500.8) / 2
        self.utm_x = 0.0
        self.utm_y = 0.0
        self.wgs_x = 0.0
        self.wgs_y = 0.0
        self.latest_goal_payload = None

        # 创建订阅者，监听 /dm_unitree/enu_pose 话题
        self.odom_sub = self.create_subscription(
            Odometry,
            '/dm_unitree/enu_pose',
            self.odom_callback,
            10
        )
        
        self.odom_lidar_utm = self.create_subscription(
            Odometry,
            '/utlidar/robot_odom',
            self.odom_lidar_callback,
            10
        )

        self.update_window_sub = self.create_subscription(
            std_msgs.msg.Empty,
            '/update_window',
            self.update_window_callback,
            10
        )

        # 创建发布者，发布 PoseStamped 消息到 /dm_unitree/robot_pose 话题
        self.offset_pub = self.create_publisher(
            PoseStamped,
            '/dm_unitree/robot_offset',
            10
        )

        # 创建发布者，发布 Odometry 消息到 /dm_unitree/robot_odom 话题
        self.odom_pub = self.create_publisher(
            Odometry,
            '/dm_unitree/robot_odom',
            10
        )
        
        self.odom_pub_utm = self.create_publisher(
            Odometry,
            '/dm_unitree/robot_odom_utm',
            10
        )

        # 初始化 UTM 转换器
        self.transformer = None
        self.get_logger().info('DM Pose Generator 已启动')

        self.mqtt_client = mqtt.Client()
        self.mqtt_client.on_connect = self.on_connect
        self.mqtt_client.on_message = self.on_message

        # 设置MQTT连接参数
        self.mqtt_client.connect("47.96.170.89", 8003, 60)
        self.mqtt_client.loop_start()

        # 创建发布者，发布到move_base_simple/goal
        self.goal_publisher = self.create_publisher(
            PoseStamped,
            '/move_base_simple/goal',
            10
        )

        self.lookat_publisher = self.create_publisher(
            PoseStamped,
            '/move_base_simple/lookat',
            10
        )

        self.type_publisher = self.create_publisher(
            String,
            '/point/type',
            10
        )

        self.stop_publisher = self.create_publisher(
            std_msgs.msg.Empty,
            '/stop',
            10
        )

        self.global_path_publisher = self.create_publisher(
            Path,
            '/cloud_global_path',
            10
        )

        self.move_forward_publisher = self.create_publisher(
            std_msgs.msg.Empty,
            '/move_forward',
            10
        )
        
        self.turn_left_publisher = self.create_publisher(
            std_msgs.msg.Empty,
            '/turn_left',
            10
        )
        
        self.turn_right_publisher = self.create_publisher(  
            std_msgs.msg.Empty,
            '/turn_right',
            10
        )

    def on_connect(self, client, userdata, flags, rc):
        self.get_logger().info(f'已连接到MQTT服务器，状态码: {rc}')
        # 订阅指定的主题
        client.subscribe("dog_poi_test/019738a3-18db-7141-9610-5c3ae1cc2a67")
        client.subscribe("dog_position_test/019738a3-18db-7141-9610-5c3ae1cc2a67")
        client.subscribe("dog_global_path_unitree/019738a3-18db-7141-9610-5c3ae1cc2a67")
        client.subscribe("dog_goal_unitree/019738a3-18db-7141-9610-5c3ae1cc2a67")
        client.subscribe("mission/pause_resume/019738a3-18db-7141-9610-5c3ae1cc2a67")

    def on_message(self, client, userdata, msg):
        try:
            # 解析JSON消息
            if msg.topic == "dog_poi_test/019738a3-18db-7141-9610-5c3ae1cc2a67":
                payload = msg.payload.decode('utf-8')
                self.get_logger().info(f'收到MQTT消息: {payload}')
                data = json.loads(payload)

                # 提取位置信息
                location = data.get('location', [0, 0, 0])
                rotation = data.get('rotation', [0, 0, 0])

                if len(location) >= 3:
                    lat, lon, height = location[0], location[1], location[2]
                    print(f"lat: {lat}, lon: {lon}, height: {height}")

                    print("self.transformer: ", self.transformer)

                    # 使用节点的转换器将WGS84坐标转换为UTM坐标
                    if self.transformer is None:
                        # 确定 UTM 区域
                        zone_number = math.floor((lon + 180) / 6) + 1
                        self.get_logger().info(f'初始化 UTM 转换器，区域: {zone_number}N')

                        # 创建从 WGS84 到 UTM 的转换器
                        self.transformer = pyproj.Transformer.from_crs(
                            "EPSG:4326",  # WGS84
                            f"+proj=utm +zone={zone_number} +datum=WGS84 +units=m +no_defs +north",  # UTM 北半球
                            always_xy=True
                        )

                    utm_x, utm_y = self.transformer.transform( lon, lat)
                    print(f"utm_x: {utm_x}, utm_y: {utm_y}")

                    self.offset_x = self.utm_x
                    self.offset_y = self.utm_y

                    # 应用偏移
                    utm_x = utm_x - self.offset_x
                    utm_y = utm_y - self.offset_y

                    # 创建PoseStamped消息
                    pose_msg = PoseStamped()
                    pose_msg.header = Header()
                    pose_msg.header.stamp = self.get_clock().now().to_msg()
                    pose_msg.header.frame_id = "map"

                    # 设置位置
                    pose_msg.pose.position.x = utm_x
                    pose_msg.pose.position.y = utm_y
                    pose_msg.pose.position.z = height

                    # 设置方向（从欧拉角转换为四元数）
                    pose_msg.pose.orientation.x = 0.0
                    pose_msg.pose.orientation.y = 0.0
                    pose_msg.pose.orientation.z = 0.0
                    pose_msg.pose.orientation.w = 1.0

                    # 发布目标位置
                    self.goal_publisher.publish(pose_msg)
                    self.get_logger().info(f'已发布目标位置: x={utm_x}, y={utm_y}, z={height}')
                else:
                    self.get_logger().warning(f'位置数据格式不正确: {location}')
            elif msg.topic == "dog_position_test/019738a3-18db-7141-9610-5c3ae1cc2a67":
                payload = msg.payload.decode('utf-8')
                print(f"payload: {payload}")
                if payload == "stop":
                    self.stop_publisher.publish(std_msgs.msg.Empty())
                if payload == "move_forward":
                    self.move_forward_publisher.publish(std_msgs.msg.Empty())
                if payload == "turn_left":
                    self.turn_left_publisher.publish(std_msgs.msg.Empty())
                if payload == "turn_right":
                    self.turn_right_publisher.publish(std_msgs.msg.Empty())
            elif msg.topic == "mission/pause_resume/019738a3-18db-7141-9610-5c3ae1cc2a67":
                payload = msg.payload.decode('utf-8')
                print(f"payload: {payload}")
                if payload == "pause":
                    self.stop_publisher.publish(std_msgs.msg.Empty())
            elif msg.topic == "dog_goal_unitree/019738a3-18db-7141-9610-5c3ae1cc2a67":
                payload = msg.payload.decode('utf-8')
                print(f"payload: {payload}")
                print("收到新目标点，更新")
                self.latest_goal_payload = payload
            elif msg.topic == "dog_global_path_unitree/019738a3-18db-7141-9610-5c3ae1cc2a67":
                payload = msg.payload.decode('utf-8')
                # print(f"payload: {payload}")
                data = json.loads(payload)
                print("收到新路径，更新")
                # print("self.wgs_x: ", self.wgs_x)
                # print("self.wgs_y: ", self.wgs_y)
                if (data["poses"]):
                    self.last_offset_x = self.offset_x
                    self.last_offset_y = self.offset_y
                    self.offset_x = self.utm_x
                    self.offset_y = self.utm_y
                    # 创建 Path 消息
                    path_msg = Path()
                    path_msg.header = Header()
                    path_msg.header.stamp = self.get_clock().now().to_msg()
                    path_msg.header.frame_id = "map"
                    path_msg.poses = []
                    for pose in data["poses"]:
                        lon = pose["pose"]["position"]['x']
                        lat = pose["pose"]["position"]['y']
                        height = pose["pose"]["position"]['z']
                        print(f"lat: {lat}, lon: {lon}, height: {height}")
                        utm_x, utm_y = self.transformer.transform( lon, lat)
                        print(f"utm_x: {utm_x}, utm_y: {utm_y}")
                        x = utm_x - self.offset_x
                        y = utm_y - self.offset_y
                        print(f"x: {x}, y: {y}")
                        pose_stamped = PoseStamped()
                        pose_stamped.header = path_msg.header
                        pose_stamped.pose.position.x = x
                        pose_stamped.pose.position.y = y
                        pose_stamped.pose.position.z = height
                        pose_stamped.pose.orientation.x = 0.0
                        pose_stamped.pose.orientation.y = 0.0
                        pose_stamped.pose.orientation.z = 0.0
                        pose_stamped.pose.orientation.w = 1.0
                        path_msg.poses.append(pose_stamped)
                    self.global_path_publisher.publish(path_msg)
                    self.get_logger().info('已发布全局路径')

                    offset_msg = PoseStamped()
                    offset_msg.header = path_msg.header
                    offset_msg.pose.position.x = self.offset_x # - self.last_offset_x
                    offset_msg.pose.position.y = self.offset_y # - self.last_offset_y
                    offset_msg.pose.position.z = 0.0
                    offset_msg.pose.orientation.x = 0.0
                    offset_msg.pose.orientation.y = 0.0 
                    offset_msg.pose.orientation.z = 0.0
                    offset_msg.pose.orientation.w = 1.0
                    self.offset_pub.publish(offset_msg)

                    if (data["request"]):
                        print("data['request']: ", data["request"])
                        #try:
                        #    if (data["request"]["lookat"]):
                        #        lookat_msg = PoseStamped()
                        #        lookat_msg.header = path_msg.header
                        #        lookat_msg.pose.position.x = data["request"]["lookat"][0]
                        #        lookat_msg.pose.position.y = data["request"]["lookat"][1]
                        #        lookat_msg.pose.position.z = data["request"]["lookat"][2]
                        #        self.lookat_publisher.publish(lookat_msg)
                        #        self.get_logger().info('已发布朝向位置')
                        #except Exception as e:
                        #    self.get_logger().error(f'处理朝向位置时出错: {str(e)}')

                        try:
                            if (data["request"]["type"]):
                                print("data['request']['type']: ", data["request"]["type"])
                                type_msg = String()
                                type_msg.data = data["request"]["type"]
                                self.type_publisher.publish(type_msg)
                                self.get_logger().info('已发布类型')
                        except Exception as e:
                            self.get_logger().error(f'处理类型时出错: {str(e)}')

        except json.JSONDecodeError:
            self.get_logger().error(f'JSON解析错误: {msg.payload}')
        except Exception as e:
            self.get_logger().error(f'处理MQTT消息时出错: {str(e)}')

    def goal_callback(self, msg: PoseStamped):
        self.get_logger().info(f'收到目标位置: x={msg.pose.position.x}, y={msg.pose.position.y}, z={msg.pose.position.z}')
        # 更新 offset_x 和 offset_y
        self.offset_x = self.utm_x
        self.offset_y = self.utm_y

    def update_window_callback(self, msg: std_msgs.msg.Empty):
        self.get_logger().info('收到更新窗口消息')
        if self.latest_goal_payload:
            # 发送最新的目标位置到MQTT
            try:
                self.mqtt_client.publish(
                    "dog_goal_unitree/019738a3-18db-7141-9610-5c3ae1cc2a67",
                    self.latest_goal_payload
                )
                self.get_logger().info('已发送目标位置到MQTT')
            except Exception as e:
                self.get_logger().error(f'发送MQTT消息时出错: {str(e)}')
                
    def odom_lidar_callback(self, msg: Odometry):
        if not self.get_data:
            odom_lidar_msg = Odometry()
            odom_lidar_msg.header = msg.header
            odom_lidar_msg.header.frame_id = 'odom'
            odom_lidar_msg.child_frame_id = 'base_link'
            odom_lidar_msg.pose.pose.position.x = msg.pose.pose.position.x
            odom_lidar_msg.pose.pose.position.y = msg.pose.pose.position.y
            odom_lidar_msg.pose.pose.position.z = msg.pose.pose.position.z
            odom_lidar_msg.pose.pose.orientation = msg.pose.pose.orientation
            odom_lidar_msg.twist = msg.twist
            self.odom_pub.publish(odom_lidar_msg)
        
        
    def odom_callback(self, msg: Odometry):
        # 从 Odometry 消息中获取 WGS84 (EPSG:4326) 坐标
        lat = msg.pose.pose.position.x  # 纬度
        lon = msg.pose.pose.position.y  # 经度
        self.wgs_x = lon
        self.wgs_y = lat

        # 如果转换器尚未初始化，则根据第一个接收到的坐标初始化
        if self.transformer is None:
            # 确定 UTM 区域
            zone_number = math.floor((lon + 180) / 6) + 1
            self.get_logger().info(f'初始化 UTM 转换器，区域: {zone_number}N')

            # 创建从 WGS84 到 UTM 的转换器
            self.transformer = pyproj.Transformer.from_crs(
                "EPSG:4326",  # WGS84
                f"+proj=utm +zone={zone_number} +datum=WGS84 +units=m +no_defs +north",  # UTM 北半球
                always_xy=True
            )

        # 将 WGS84 坐标转换为 UTM 坐标
        east, north = self.transformer.transform(lon, lat)

        self.utm_x = east
        self.utm_y = north

        if not USING_GIVEN_OFFSET and not self.get_data:
            self.offset_x = east
            self.offset_y = north
            self.get_data = True

        # 创建 Odometry 消息
        odom_msg = Odometry()
        odom_msg.header = msg.header
        odom_msg.header.frame_id = 'odom'
        odom_msg.child_frame_id = 'base_link'

        # 设置位置
        odom_msg.pose.pose.position.x = east - self.offset_x
        odom_msg.pose.pose.position.y = north - self.offset_y
        odom_msg.pose.pose.position.z = 0.0

        # 设置方向
        odom_msg.pose.pose.orientation = msg.pose.pose.orientation

        # 速度信息可以从原始消息复制
        odom_msg.twist = msg.twist

        # 发布里程计消息
        self.odom_pub.publish(odom_msg)
        
        
        # 创建 Odometry 消息
        odom_msg_utm = Odometry()
        odom_msg_utm.header = msg.header
        odom_msg_utm.header.frame_id = 'odom'
        odom_msg_utm.child_frame_id = 'base_link'

        # 设置位置
        odom_msg_utm.pose.pose.position.x = east
        odom_msg_utm.pose.pose.position.y = north
        odom_msg_utm.pose.pose.position.z = 0.0

        # 设置方向
        odom_msg_utm.pose.pose.orientation = msg.pose.pose.orientation

        # 速度信息可以从原始消息复制
        odom_msg_utm.twist = msg.twist

        # 发布里程计消息
        self.odom_pub_utm.publish(odom_msg_utm)
        
        

def main(args=None):
    rclpy.init(args=args)
    node = DMPoseGenerator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('收到 Ctrl+C 信号，程序正在优雅退出...')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
