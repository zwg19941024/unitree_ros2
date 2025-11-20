#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
import sys

class GoalPublisher(Node):
    def __init__(self):
        super().__init__('goal_publisher')
        self.publisher = self.create_publisher(PoseStamped, '/move_base_simple/goal', 10)

    def publish_goal(self, x, y):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y) 
        msg.pose.position.z = 0.0
        
        # 设置四元数,朝向为0度
        msg.pose.orientation.x = 0.0
        msg.pose.orientation.y = 0.0
        msg.pose.orientation.z = 0.0
        msg.pose.orientation.w = 1.0

        self.publisher.publish(msg)
        self.get_logger().info(f'发布目标点: x={x}, y={y}')

def main():
    if len(sys.argv) != 3:
        print("用法: python3 set_goal.py x y")
        sys.exit(1)

    rclpy.init()
    node = GoalPublisher()
    
    try:
        x = float(sys.argv[1])
        y = float(sys.argv[2])
        node.publish_goal(x, y)
        rclpy.spin_once(node)
    except ValueError:
        print("错误:请输入有效的数字坐标")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
