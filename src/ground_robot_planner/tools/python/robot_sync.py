import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from visualization_msgs.msg import MarkerArray, Marker
import paho.mqtt.client as mqtt
import json
import argparse

class ROS2ToMQTT(Node):
    def __init__(self, robot_id, mqtt_host, mqtt_port):
        super().__init__('ros2_to_mqtt')
        
        # 参数配置
        self.robot_id = robot_id
        self.mqtt_host = mqtt_host
        self.mqtt_port = mqtt_port
        
        # MQTT 客户端初始化
        self.mqtt_client = mqtt.Client()
        self.mqtt_client.connect(self.mqtt_host, self.mqtt_port)
        
        # 订阅 ROS2 话题
        self.subscription_odom = self.create_subscription(
            Odometry,
            '/dm_unitree/robot_odom',
            self.odom_callback,
            10
        )
        self.subscription_marker = self.create_subscription(
            MarkerArray,
            '/obstacle_marker_filtered',
            self.marker_callback,
            10
        )
        self.subscription_control_points = self.create_subscription(
            Marker,
            '/control_points_filtered',
            self.control_points_callback,
            10
        )
        
        # 缓存机器人位姿数据和 marker 数据
        self.odom_data = None
        self.marker_data = None
        self.control_points_data = None

        # 定时器：每隔 1 秒触发一次发送
        self.timer = self.create_timer(0.5, self.timer_callback)  # 时间间隔为 1.0 秒

    def odom_callback(self, msg):
        # 提取机器人位置和姿态，仅缓存数据，不触发 MQTT 发布
        self.odom_data = {
            'position': {
                'x': msg.pose.pose.position.x,
                'y': msg.pose.pose.position.y,
                'z': msg.pose.pose.position.z,
            },
            'orientation': {
                'x': msg.pose.pose.orientation.x,
                'y': msg.pose.pose.orientation.y,
                'z': msg.pose.pose.orientation.z,
                'w': msg.pose.pose.orientation.w,
            }
        }
    
    def marker_callback(self, msg):
        # 提取 occupancy 数据并缓存
        self.marker_data = []
        for marker in msg.markers:
            self.marker_data.append({
                'id': marker.id,
                'type': marker.type,
                'pose': {
                    'position': {
                        'x': marker.pose.position.x,
                        'y': marker.pose.position.y,
                        'z': marker.pose.position.z,
                    },
                    'orientation': {
                        'x': marker.pose.orientation.x,
                        'y': marker.pose.orientation.y,
                        'z': marker.pose.orientation.z,
                        'w': marker.pose.orientation.w,
                    }
                },
                'scale': {
                    'x': marker.scale.x,
                    'y': marker.scale.y,
                    'z': marker.scale.z,
                },
                'color': {
                    'r': marker.color.r,
                    'g': marker.color.g,
                    'b': marker.color.b,
                    'a': marker.color.a,
                }
            })
    
    def control_points_callback(self, msg):
        # 提取控制点数据并缓存
        self.control_points_data = {
            'id': msg.id,
            'type': msg.type,
            'action': msg.action,
            'pose': {
                'position': {
                    'x': msg.pose.position.x,
                    'y': msg.pose.position.y,
                    'z': msg.pose.position.z,
                },
                'orientation': {
                    'x': msg.pose.orientation.x,
                    'y': msg.pose.orientation.y,
                    'z': msg.pose.orientation.z,
                    'w': msg.pose.orientation.w,
                }
            },
            'scale': {
                'x': msg.scale.x,
                'y': msg.scale.y,
                'z': msg.scale.z,
            },
            'color': {
                'r': msg.color.r,
                'g': msg.color.g,
                'b': msg.color.b,
                'a': msg.color.a,
            },
            'points': []
        }
        
        # 如果有points数据，也提取出来
        if hasattr(msg, 'points') and msg.points:
            for point in msg.points:
                self.control_points_data['points'].append({
                    'x': point.x,
                    'y': point.y,
                    'z': point.z
                })
    
    def timer_callback(self):
        # 定时发送数据
        if self.marker_data is not None and self.odom_data is not None:
            # 构造需要发布的数据
            payload = {
                'robot_id': self.robot_id,
                'odom': self.odom_data,  # 包含上次缓存的位姿数据
                'occupancy': self.marker_data,
            }
            
            # 如果control_points数据存在，也添加到payload中
            if self.control_points_data is not None:
                payload['control_points'] = self.control_points_data
            
            # 发布到 MQTT
            topic = f'occupancy/{self.robot_id}'
            self.mqtt_client.publish(topic, json.dumps(payload))
            self.get_logger().info(f'Published data to MQTT topic {topic}')

def main():
    # 使用 argparse 解析命令行参数
    parser = argparse.ArgumentParser(description="ROS2 to MQTT bridge")
    parser.add_argument('--robot-id', type=str, required=True, help="Unique ID of the robot")
    parser.add_argument('--mqtt-host', type=str, default='47.96.170.89', help="MQTT broker host (default: 47.96.170.89)")
    parser.add_argument('--mqtt-port', type=int, default=8003, help="MQTT broker port (default: 8003)")
    args = parser.parse_args()
    
    # 初始化 ROS2 节点
    rclpy.init(args=None)  # 这里不传递 argparse 的参数
    
    # 创建 ROS2ToMQTT 节点并传递命令行参数
    ros2_to_mqtt = ROS2ToMQTT(args.robot_id, args.mqtt_host, args.mqtt_port)
    
    try:
        rclpy.spin(ros2_to_mqtt)
    except KeyboardInterrupt:
        pass
    finally:
        ros2_to_mqtt.mqtt_client.disconnect()
        ros2_to_mqtt.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
