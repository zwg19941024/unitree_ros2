#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from std_msgs.msg import Empty
import argparse
import sys
import os
import subprocess
import signal
import time
import glob
import shutil
from pathlib import Path as PathLib


class RosbagRecordServer(Node):
    def __init__(self, work_dir):
        super().__init__('rosbag_record_server')
        
        self.work_dir = PathLib(work_dir)
        self.work_dir.mkdir(parents=True, exist_ok=True)
        
        self.recording_process = None
        self.is_recording = False
        self.log_file_handle = None
        
        # 订阅路径话题
        self.cloud_global_path_sub = self.create_subscription(
            Path,
            '/cloud_global_path',
            self.cloud_global_path_callback,
            10
        )
        
        self.global_planned_path_sub = self.create_subscription(
            Path,
            '/global_planned_path_filtered',
            self.global_planned_path_callback,
            10
        )
        
        # 订阅停止话题
        self.stop_sub = self.create_subscription(
            Empty,
            '/stop',
            self.stop_callback,
            10
        )

        # 订阅 reached 话题
        self.reached_sub = self.create_subscription(
            Empty,
            '/reached',
            self.reached_callback,
            10
        )
        
        # 标志位，记录是否收到过路径消息
        self.cloud_path_received = False
        self.planned_path_received = False
        
        self.get_logger().info(f'Rosbag record server initialized, work_dir: {self.work_dir}')
    
    def cloud_global_path_callback(self, msg):
        """处理 /cloud_global_path 消息"""
        self.cloud_path_received = True
        self.check_and_start_recording()
    
    def global_planned_path_callback(self, msg):
        print("global_planned_path_callback")

        """处理 /global_planned_path 消息"""
        self.planned_path_received = True
        self.check_and_start_recording()
    
    def check_and_start_recording(self):
        print("check_and_start_recording")
        """检查是否两个路径都收到，如果是则开始录制"""
        if self.cloud_path_received or self.planned_path_received:
            self.cloud_path_received = False
            self.planned_path_received = False
            
            # 如果正在录制，先停止并等待完成
            if self.is_recording:
                self.get_logger().info('current recording already started...')
                return
            
            self.start_recording()
    
    def start_recording(self):
        """开始录制 rosbag"""
        # 清理旧文件夹，保留最近两个
        print("start_cleaning_old_folders")
        self.cleanup_old_folders()
        
        print("create_new_bag_dir")
        # 创建时间戳目录路径，但不创建目录本身
        # ros2 bag record -o <dir> 如果目录不存在会自动创建
        # 如果目录已存在会报错，所以不预先创建
        timestamp = time.strftime('%Y%m%d_%H%M%S')
        bag_dir = self.work_dir / timestamp
        bag_dir_abs = bag_dir.resolve()
        
        # 如果目录已存在，删除它（防止冲突）
        if bag_dir.exists():
            self.get_logger().warn(f'Bag directory already exists, removing: {bag_dir_abs}')
            shutil.rmtree(bag_dir)
        
        self.get_logger().info(f'Bag directory (will be created by ros2 bag): {bag_dir_abs}')
        
        # 构建 ros2 bag record 命令
        topics = [
            '/inflated_grid_map_filtered',
            '/control_points_filtered',
            '/cloud_global_path',
            '/camera/depth/image_rect_raw',
            '/camera/infra1/image_rect_raw',
            '/dm_unitree/offset',
            '/dm_unitree/robot_odom',
            '/dm_unitree/robot_offset',
            '/global_planned_path'
        ]
        
        # ros2 bag record 的输出文件路径（放在 work_dir 下，因为 bag_dir 可能还不存在）
        work_dir_abs = self.work_dir.resolve()
        log_file = work_dir_abs / f'rosbag_record_{timestamp}.log'
        
        # 使用时间戳目录作为输出目录，ros2 bag record 会自动创建它
        cmd = ['ros2', 'bag', 'record', '-o', str(bag_dir_abs)] + topics
        print("cmd: ", cmd)
        self.get_logger().info(f'Starting rosbag recording in: {bag_dir_abs}')
        self.get_logger().info(f'Command: {" ".join(cmd)}')
        
        try:
            # 启动录制进程
            # 将输出重定向到日志文件，避免缓冲区阻塞
            # 注意：使用追加模式，并且不立即关闭文件
            log_f = open(log_file, 'a')  # 追加模式，避免覆盖
            self.recording_process = subprocess.Popen(
                cmd,
                stdout=log_f,
                stderr=subprocess.STDOUT,  # 将 stderr 也重定向到 stdout
                cwd=str(work_dir_abs),  # 使用 work_dir 作为工作目录
                preexec_fn=os.setsid  # 创建新的进程组，便于管理
            )
            # 保存文件句柄，在停止录制时关闭
            self.log_file_handle = log_f
            self.is_recording = True
            self.get_logger().info(f'Rosbag recording started, PID: {self.recording_process.pid}')
            self.get_logger().info(f'Log file: {log_file}')
        except Exception as e:
            self.get_logger().error(f'Failed to start recording: {e}')
            import traceback
            self.get_logger().error(traceback.format_exc())
    
    def reached_callback(self, msg):
        print("reached_callback")
        self.get_logger().info('Received reached signal')
        self.stop_recording()
        
    def stop_callback(self, msg):
        """处理 /stop 消息，停止录制"""
        self.get_logger().info('Received stop signal')
        self.stop_recording()
    
    def stop_recording(self):
        """停止录制，返回 True 表示成功停止，False 表示失败"""
        if not self.is_recording:
            self.get_logger().warn('Not recording, nothing to stop')
            return True  # 没有在录制，视为成功
        
        if not self.recording_process:
            self.get_logger().warn('No recording process found')
            self.is_recording = False
            return True  # 没有进程，视为成功
        
        try:
            # 发送 SIGINT 信号停止录制
            self.recording_process.send_signal(signal.SIGINT)
            
            # 等待进程结束（最多等待5秒）
            try:
                self.recording_process.wait(timeout=5)
                self.get_logger().info('Rosbag recording stopped gracefully')
            except subprocess.TimeoutExpired:
                self.get_logger().warn('Recording process did not stop gracefully, killing...')
                self.recording_process.kill()
                self.recording_process.wait()
                self.get_logger().info('Rosbag recording process killed')
            
            return True
        except Exception as e:
            self.get_logger().error(f'Error stopping recording: {e}')
            return False
        finally:
            # 关闭日志文件句柄
            if self.log_file_handle:
                try:
                    self.log_file_handle.close()
                except Exception as e:
                    self.get_logger().warn(f'Error closing log file: {e}')
                finally:
                    self.log_file_handle = None
            
            self.recording_process = None
            self.is_recording = False
    
    def cleanup_old_folders(self):
        """清理旧文件夹，只保留时间上最近的两个"""
        try:
            # 获取所有文件夹
            folders = [f for f in self.work_dir.iterdir() if f.is_dir()]
            
            if len(folders) <= 2:
                return
            
            # 按修改时间排序（最新的在前）
            folders.sort(key=lambda x: x.stat().st_mtime, reverse=True)
            
            # 删除除了最近两个之外的所有文件夹
            for folder in folders[2:]:
                self.get_logger().info(f'Removing old folder: {folder}')
                shutil.rmtree(folder)
            
            self.get_logger().info(f'Cleaned up old folders, kept {min(2, len(folders))} most recent')
        except Exception as e:
            self.get_logger().error(f'Error cleaning up old folders: {e}')
    
    def destroy_node(self):
        """节点销毁时停止录制"""
        self.stop_recording()
        super().destroy_node()


def main(args=None):
    parser = argparse.ArgumentParser(description='ROS2 bag record server')
    parser.add_argument(
        '--work-dir',
        dest='work_dir',
        type=str,
        default='/home/unitree/rosbags/',
        help='Working directory for storing rosbags (default: /home/unitree/rosbags/)'
    )
    
    args = parser.parse_args()
    
    rclpy.init(args=sys.argv)
    
    node = RosbagRecordServer(args.work_dir)
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
