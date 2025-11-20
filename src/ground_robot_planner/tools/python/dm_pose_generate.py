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
import argparse
import sys
import os
import glob
import re
import threading
import time

USING_GIVEN_OFFSET = False
offset_x = (758107.2 + 758049.94) / 2
offset_y = (2521585.8 + 2521500.8) / 2

class DMPoseGenerator(Node):
    def __init__(self, robot_id: str = '01936c3a-751a-743b-ae1f-b33d41787358', goal_topic: str = 'dog_goal', cloud_global_path_topic: str = 'dog_global_path', mqtt_host: str = '47.96.170.89', mqtt_port: int = 8003, static_dir: str = '/home/unitree/workspace/GroundRobotPlanner_ros2', ros_dir: str = '/home/unitree/workspace/GroundRobotPlanner_ros2', depth_image_node_name: str = 'rs_d435_node'):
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
        self.robot_id = robot_id
        self.goal_topic = goal_topic
        self.cloud_global_path_topic = cloud_global_path_topic
        self.mqtt_host = mqtt_host
        self.mqtt_port = mqtt_port
        self.ros_dir = ros_dir
        self.depth_image_node_name = depth_image_node_name
        self.static_dir = static_dir
        self.depth_image_invalid_flag = False
        self.odom_invalid_flag = False
        self.node_starting_flag = False
        
        # 添加时间戳记录
        self.last_depth_invalid_time = 0.0
        self.last_odom_invalid_time = 0.0
        self.node_starting_time = 0.0

        print(f"robot_id: {self.robot_id}, goal_topic: {self.goal_topic}, cloud_global_path_topic: {self.cloud_global_path_topic}")
        print(f"mqtt_host: {self.mqtt_host}, mqtt_port: {self.mqtt_port}")
        print(f"static_dir: {self.static_dir}")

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

        self.depth_image_invalid_sub = self.create_subscription(
            std_msgs.msg.Empty,
            '/depth_image_invalid',
            self.depth_image_invalid_callback,
            10
        )
        
        self.odom_invalid_sub = self.create_subscription(
            std_msgs.msg.Empty,
            '/odom_invalid',
            self.odom_invalid_callback,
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

        self.speed_publisher = self.create_publisher(
            std_msgs.msg.Float64,
            '/velocity/value',
            10
        )

        # 初始化 UTM 转换器
        self.transformer = None
        self.get_logger().info('DM Pose Generator 已启动')

        # MQTT连接参数
        self.mqtt_connected = False
        self.mqtt_reconnect_attempts = 0
        self.max_reconnect_attempts = 10
        self.reconnect_delay = 5  # 重连延迟（秒）
        
        # 初始化MQTT客户端
        self.mqtt_client = mqtt.Client()
        self.mqtt_client.on_connect = self.on_connect
        self.mqtt_client.on_disconnect = self.on_disconnect
        self.mqtt_client.on_message = self.on_message
        
        # 设置MQTT连接参数
        self.mqtt_client.connect(self.mqtt_host, self.mqtt_port, 60)
        self.mqtt_client.loop_start()
        
        # 启动连接监控线程
        self.connection_monitor_thread = threading.Thread(target=self._monitor_connection, daemon=True)
        self.connection_monitor_thread.start()
        
        # 创建定时器检查无效标志
        self.flag_check_timer = self.create_timer(1.0, self.check_invalid_flags)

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

        self.cloud_path_flag_publisher = self.create_publisher(
            std_msgs.msg.Empty,
            '/cloud_path_flag',
            10
        )

    def on_connect(self, client, userdata, flags, rc):
        if rc == 0:
            self.mqtt_connected = True
            self.mqtt_reconnect_attempts = 0
            self.get_logger().info(f'✅ 已连接到MQTT服务器，状态码: {rc}')
            # 订阅指定的主题
            client.subscribe("dog_poi_test/" + self.robot_id)
            client.subscribe("dog_position_test/" + self.robot_id)
            client.subscribe("dog_poi_local/" + self.robot_id)
            client.subscribe(self.cloud_global_path_topic + "/" + self.robot_id)
            client.subscribe(self.goal_topic + "/" + self.robot_id)
            client.subscribe("velocity" + "/" + self.robot_id)
            client.subscribe("static/" + self.robot_id)
            self.get_logger().info('📡 已订阅所有MQTT主题')
        else:
            self.mqtt_connected = False
            self.get_logger().error(f'❌ MQTT连接失败，状态码: {rc}')
    
    def restart_depth_image_node(self):
        """
        重启深度图节点
        """
        try:
            # 杀死现有进程
            os.system('pkill -f ' + self.depth_image_node_name + ' 2>/dev/null')
            
            # 等待一下确保进程完全停止
            import time
            time.sleep(1)
            
            # 使用subprocess来避免管道问题
            import subprocess
            cmd = f"bash -c 'source {self.ros_dir}/install/setup.bash && ros2 run ground_robot_planner {self.depth_image_node_name} > /tmp/realsense.txt 2>&1 &'"
            print("cmd: ", cmd)
            subprocess.Popen(cmd, shell=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            self.get_logger().info('深度图节点重启命令已执行')
            
        except Exception as e:
            self.get_logger().error(f'重启深度图节点时出错: {str(e)}')
    
    def on_disconnect(self, client, userdata, rc):
        self.mqtt_connected = False
        self.stop_publisher.publish(std_msgs.msg.Empty())
        if rc != 0:
            self.get_logger().warning(f'⚠️ MQTT连接意外断开，状态码: {rc}')
        else:
            self.get_logger().info('🔌 MQTT连接正常断开')

    def on_message(self, client, userdata, msg):
        try:
            # 解析JSON消息
            if msg.topic == "dog_poi_local/" + self.robot_id:
                payload = msg.payload.decode('utf-8')
                self.get_logger().info(f'收到MQTT消息: {payload}')
                data = json.loads(payload)
                print(f"data: {data}")
                location = data.get('location', [0, 0, 0])
                if (len(location) >= 3):
                    x, y, z = location[0], location[1], 0.0
                    pose_msg = PoseStamped()
                    pose_msg.header = Header()
                    pose_msg.header.stamp = self.get_clock().now().to_msg()
                    pose_msg.header.frame_id = "map"
                    pose_msg.pose.position.x = x
                    pose_msg.pose.position.y = y
                    pose_msg.pose.position.z = z
                    pose_msg.pose.orientation.x = 0.0
                    pose_msg.pose.orientation.y = 0.0
                    pose_msg.pose.orientation.z = 0.0
                    pose_msg.pose.orientation.w = 1.0
                    self.goal_publisher.publish(pose_msg)
                    self.get_logger().info(f'已发布目标位置: x={x}, y={y}, z={z}')
                else:
                    self.get_logger().warning(f'位置数据格式不正确: {location}')
            elif msg.topic == "dog_poi_test/" + self.robot_id:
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

                    offset_msg = PoseStamped()
                    offset_msg.header = Header()
                    offset_msg.pose.position.x = self.offset_x # - self.last_offset_x
                    offset_msg.pose.position.y = self.offset_y # - self.last_offset_y
                    offset_msg.pose.position.z = 0.0
                    offset_msg.pose.orientation.x = 0.0
                    offset_msg.pose.orientation.y = 0.0 
                    offset_msg.pose.orientation.z = 0.0
                    offset_msg.pose.orientation.w = 1.0
                    self.offset_pub.publish(offset_msg)


                    self.cloud_path_flag_publisher.publish(std_msgs.msg.Empty())
                else:
                    self.get_logger().warning(f'位置数据格式不正确: {location}')
            elif msg.topic == "dog_position_test/" + self.robot_id:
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
            elif msg.topic == self.goal_topic + "/" + self.robot_id:
                payload = msg.payload.decode('utf-8')
                print(f"payload: {payload}")
                print("收到新目标点，更新")
                self.latest_goal_payload = payload
            elif msg.topic == "velocity" + "/" + self.robot_id:
                payload = msg.payload.decode('utf-8')
                print(f"payload: {payload}")
                # 将字符串转换为浮点数
                try:
                    velocity_value = float(payload)
                    # 创建 Float64 消息，设置 data 字段
                    velocity_msg = std_msgs.msg.Float64()
                    velocity_msg.data = velocity_value
                    self.speed_publisher.publish(velocity_msg)
                    print(f"发布速度: {velocity_value} m/s")
                except ValueError:
                    print(f"错误: 无法将 '{payload}' 转换为浮点数")
            elif msg.topic == self.cloud_global_path_topic + "/" + self.robot_id:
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
                    self.cloud_path_flag_publisher.publish(std_msgs.msg.Empty())
                    self.get_logger().info('已发布全局路径')

                    offset_msg = PoseStamped()
                    offset_msg.header = Header()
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
                        try:
                            if (data["request"]["lookat"]):
                                lookat_msg = PoseStamped()
                                lookat_msg.header = path_msg.header
                                lookat_msg.pose.position.x = data["request"]["lookat"][0]
                                lookat_msg.pose.position.y = data["request"]["lookat"][1]
                                lookat_msg.pose.position.z = data["request"]["lookat"][2]
                                self.lookat_publisher.publish(lookat_msg)
                                self.get_logger().info('已发布朝向位置')
                        except Exception as e:
                            self.get_logger().error(f'处理朝向位置时出错: {str(e)}')
                        
                        try:
                            if (data["request"]["type"]):
                                print("data['request']['type']: ", data["request"]["type"])
                                type_msg = String()
                                type_msg.data = data["request"]["type"]
                                self.type_publisher.publish(type_msg)
                                self.get_logger().info('已发布类型')
                        except Exception as e:
                            self.get_logger().error(f'处理类型时出错: {str(e)}')
            elif msg.topic == "static/" + self.robot_id:
                payload = msg.payload.decode('utf-8').strip()
                print(f"收到static topic消息: {payload}")
                if payload.lower() == "get":
                    self.send_latest_stats()
                else:
                    self.get_logger().warning(f'未知的static命令: {payload}')

        except json.JSONDecodeError:
            self.get_logger().error(f'JSON解析错误: {msg.payload}')
        except Exception as e:
            self.get_logger().error(f'处理MQTT消息时出错: {str(e)}')

    def goal_callback(self, msg: PoseStamped):
        self.get_logger().info(f'收到目标位置: x={msg.pose.position.x}, y={msg.pose.position.y}, z={msg.pose.position.z}')
        # 更新 offset_x 和 offset_y
        self.offset_x = self.utm_x
        self.offset_y = self.utm_y

    def depth_image_invalid_callback(self, msg: std_msgs.msg.Empty):
        self.get_logger().info('收到深度图无效消息')
        if (not self.node_starting_flag):
            self.get_logger().info('深度图无效，重启深度图节点')
            self.node_starting_flag = True
            self.node_starting_time = self.get_clock().now().nanoseconds / 1e9
            print("self.node_starting_time: ", self.node_starting_time)
            self.restart_depth_image_node()
        self.depth_image_invalid_flag = True
        self.last_depth_invalid_time = self.get_clock().now().nanoseconds / 1e9
        self.mqtt_client.publish("depth_image_invalid/" + self.robot_id, "1")

    def odom_invalid_callback(self, msg: std_msgs.msg.Empty):
        self.get_logger().info('收到里程计无效消息')
        self.odom_invalid_flag = True
        self.last_odom_invalid_time = self.get_clock().now().nanoseconds / 1e9
        self.mqtt_client.publish("odom_invalid/" + self.robot_id, "1")

    def check_invalid_flags(self):
        """检查无效标志，如果5秒内没有收到无效消息则恢复标志"""
        current_time = self.get_clock().now().nanoseconds / 1e9
        
        # 检查深度图无效标志
        if self.depth_image_invalid_flag and self.last_depth_invalid_time > 0:
            time_since_last_depth_invalid = current_time - self.last_depth_invalid_time
            if time_since_last_depth_invalid > 5.0:
                self.depth_image_invalid_flag = False
                self.get_logger().info('深度图无效标志已恢复为False (5秒内未收到无效消息)')
                self.mqtt_client.publish("depth_image_invalid/" + self.robot_id, "0")
        
        # 检查里程计无效标志
        if self.odom_invalid_flag and self.last_odom_invalid_time > 0:
            time_since_last_odom_invalid = current_time - self.last_odom_invalid_time
            if time_since_last_odom_invalid > 5.0:
                self.odom_invalid_flag = False
                self.get_logger().info('里程计无效标志已恢复为False (5秒内未收到无效消息)')
                self.mqtt_client.publish("odom_invalid/" + self.robot_id, "0")

        if self.node_starting_flag and self.node_starting_time > 0:
            time_since_node_starting = current_time - self.node_starting_time
            if time_since_node_starting > 10.0:
                self.node_starting_flag = False
                self.get_logger().info('深度图节点启动标志已恢复为False (10秒内未收到启动消息)')

    def update_window_callback(self, msg: std_msgs.msg.Empty):
        self.get_logger().info('收到更新窗口消息')
        if self.latest_goal_payload:
            # 发送最新的目标位置到MQTT
            success = self._safe_mqtt_publish(
                self.goal_topic + "/" + self.robot_id,
                self.latest_goal_payload
            )
            if success:
                self.get_logger().info('✅ 已发送目标位置到MQTT')
            else:
                self.get_logger().warning('⚠️ 发送目标位置到MQTT失败')
                
    def send_latest_stats(self):
        """查找最新的统计文档并推送到MQTT"""
        try:
            # 检查目录是否存在
            if not os.path.exists(self.static_dir):
                error_msg = f"统计文档目录不存在: {self.static_dir}"
                self.get_logger().error(error_msg)
                self._safe_mqtt_publish("static/" + self.robot_id, error_msg)
                return
            
            # 查找所有robot_stats_*.txt文件
            pattern = os.path.join(self.static_dir, "robot_stats_*.txt")
            stats_files = glob.glob(pattern)
            
            if not stats_files:
                error_msg = f"在目录 {self.static_dir} 中未找到统计文档"
                self.get_logger().warning(error_msg)
                self._safe_mqtt_publish("static/" + self.robot_id, error_msg)
                return
            
            # 按修改时间排序，获取最新的文件
            latest_file = max(stats_files, key=os.path.getmtime)
            self.get_logger().info(f'找到最新统计文档: {latest_file}')
            
            # 读取文件内容
            try:
                with open(latest_file, 'r', encoding='utf-8') as f:
                    content = f.read()
                
                # 准备响应消息
                response = {
                    "status": "success",
                    "filename": os.path.basename(latest_file),
                    "filepath": latest_file,
                    "content": content,
                    "timestamp": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(os.path.getmtime(latest_file)))
                }
                
                # 将响应转换为JSON字符串
                import json
                response_json = json.dumps(response, ensure_ascii=False, indent=2)
                
                # 发布到MQTT
                self.mqtt_client.publish("static/" + self.robot_id, response_json)
                self.get_logger().info(f'已发送统计文档到MQTT: {os.path.basename(latest_file)}')
                
            except Exception as e:
                error_msg = f"读取统计文档失败: {str(e)}"
                self.get_logger().error(error_msg)
                self._safe_mqtt_publish("static/" + self.robot_id, error_msg)
                
        except Exception as e:
            error_msg = f"处理统计文档请求时出错: {str(e)}"
            self.get_logger().error(error_msg)
            self.mqtt_client.publish("static/" + self.robot_id, error_msg)
    
    def _monitor_connection(self):
        """监控MQTT连接状态并自动重连"""
        while True:
            try:
                if not self.mqtt_connected:
                    if self.mqtt_reconnect_attempts < self.max_reconnect_attempts:
                        self.mqtt_reconnect_attempts += 1
                        self.get_logger().info(f'🔄 尝试重连MQTT服务器 (第{self.mqtt_reconnect_attempts}次)')
                        
                        try:
                            self.mqtt_client.reconnect()
                            time.sleep(self.reconnect_delay)
                        except Exception as e:
                            self.get_logger().error(f'重连失败: {str(e)}')
                            time.sleep(self.reconnect_delay)
                    else:
                        self.get_logger().error(f'❌ 已达到最大重连次数 ({self.max_reconnect_attempts})，停止重连')
                        time.sleep(30)  # 等待30秒后重置重连计数
                        self.mqtt_reconnect_attempts = 0
                else:
                    # 连接正常，等待一段时间再检查
                    time.sleep(5)
                    
            except Exception as e:
                self.get_logger().error(f'连接监控出错: {str(e)}')
                time.sleep(10)
    
    def _safe_mqtt_publish(self, topic: str, payload: str) -> bool:
        """安全发布MQTT消息，带重连机制"""
        try:
            if self.mqtt_connected:
                self.mqtt_client.publish(topic, payload)
                return True
            else:
                self.get_logger().warning(f'MQTT未连接，无法发布消息到 {topic}')
                return False
        except Exception as e:
            self.get_logger().error(f'发布MQTT消息失败: {str(e)}')
            return False
                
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

        if not self.get_data:
            self.offset_x = east
            self.offset_y = north
            self.get_data = True
            offset_msg = PoseStamped()
            offset_msg.header = Header()
            offset_msg.pose.position.x = self.offset_x # - self.last_offset_x
            offset_msg.pose.position.y = self.offset_y # - self.last_offset_y
            offset_msg.pose.position.z = 0.0
            offset_msg.pose.orientation.x = 0.0
            offset_msg.pose.orientation.y = 0.0 
            offset_msg.pose.orientation.z = 0.0
            offset_msg.pose.orientation.w = 1.0
            self.offset_pub.publish(offset_msg)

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
        
        

def parse_arguments():
    """解析命令行参数"""
    parser = argparse.ArgumentParser(description='DM Pose Generator - 处理机器人位置和路径数据')
    
    parser.add_argument(
        '--robot-id', 
        type=str, 
        default='01936c3a-751a-743b-ae1f-b33d41787358',
        help='机器人ID (默认: 01936c3a-751a-743b-ae1f-b33d41787358)'
    )
    
    parser.add_argument(
        '--goal-topic', 
        type=str, 
        default='dog_goal',
        help='目标话题名称 (默认: dog_goal)'
    )
    
    parser.add_argument(
        '--cloud-global-path-topic', 
        type=str, 
        default='dog_global_path',
        help='云端全局路径话题名称 (默认: dog_global_path)'
    )
    
    parser.add_argument(
        '--mqtt-host', 
        type=str, 
        default='47.96.170.89',
        help='MQTT服务器地址 (默认: 47.96.170.89)'
    )
    
    parser.add_argument(
        '--mqtt-port', 
        type=int, 
        default=8003,
        help='MQTT服务器端口 (默认: 8003)'
    )
    
    parser.add_argument(
        '--static-dir', 
        type=str, 
        default='/home/unitree/workspace/GroundRobotPlanner_ros2',
        help='统计文档目录路径 (默认: /home/unitree/workspace/GroundRobotPlanner_ros2)'
    )

    parser.add_argument(
        '--ros-dir', 
        type=str, 
        default='/home/unitree/workspace/GroundRobotPlanner_ros2',
        help='ROS工作空间目录路径 (默认: /home/unitree/workspace/GroundRobotPlanner_ros2)'
    )

    parser.add_argument(
        '--depth-image-node-name', 
        type=str, 
        default='rs_d435_node',
        help='深度图节点名称 (默认: rs_d435_node)'
    )
    
    return parser.parse_args()

def main(args=None):
    # 解析命令行参数
    parsed_args = parse_arguments()
    
    # 初始化ROS2
    rclpy.init(args=args)
    
    # 创建节点实例，传入解析的参数
    node = DMPoseGenerator(
        robot_id=parsed_args.robot_id,
        goal_topic=parsed_args.goal_topic,
        cloud_global_path_topic=parsed_args.cloud_global_path_topic,
        mqtt_host=parsed_args.mqtt_host,
        mqtt_port=parsed_args.mqtt_port,
        static_dir=parsed_args.static_dir,
        ros_dir=parsed_args.ros_dir,
        depth_image_node_name=parsed_args.depth_image_node_name,
    )
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('收到 Ctrl+C 信号，程序正在优雅退出...')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
