#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
import cv2
import cv_bridge
import os
import numpy as np

class ImageSaver(Node):
    def __init__(self):
        super().__init__('image_saver')
        
        # 创建存储文件夹
        self.save_dir = 'images'
        if not os.path.exists(self.save_dir):
            os.makedirs(self.save_dir)
            
        self.counter = 0
        self.bridge = cv_bridge.CvBridge()
        
        # 创建订阅者
        self.depth_sub = self.create_subscription(
            Image,
            '/depth/image_rect_raw',
            self.depth_callback,
            10)
            
        self.mask_sub = self.create_subscription(
            Image,
            '/obstacle_mask_image', 
            self.mask_callback,
            10)
            
        self.get_logger().info('图像保存节点已启动')

    def depth_callback(self, msg):
        try:
            # 转换深度图像
            cv_image = self.bridge.imgmsg_to_cv2(msg)
            
            # 检查图像类型并保存
            if cv_image.dtype == np.uint16:
                self.get_logger().info(f'接收到16位深度图像，保存为depth_{self.counter}')
                cv2.imwrite(f'{self.save_dir}/depth_{self.counter}.png', cv_image)
            elif cv_image.dtype == np.float32:
                self.get_logger().info(f'接收到32位深度图像，保存为depth_{self.counter}')
                # 将浮点数据缩放到16位整数范围
                cv_image = (cv_image * 65535).astype(np.uint16)
                cv2.imwrite(f'{self.save_dir}/depth_{self.counter}.png', cv_image)
                
        except Exception as e:
            self.get_logger().error(f'深度图像处理错误: {str(e)}')

    def mask_callback(self, msg):
        try:
            # 转换障碍物掩码图像
            cv_image = self.bridge.imgmsg_to_cv2(msg)
            self.get_logger().info(f'接收到障碍物掩码图像，保存为obstacle_{self.counter}')
            cv2.imwrite(f'{self.save_dir}/obstacle_{self.counter}.png', cv_image)
            self.counter += 1
            
        except Exception as e:
            self.get_logger().error(f'掩码图像处理错误: {str(e)}')

def main(args=None):
    rclpy.init(args=args)
    node = ImageSaver()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
