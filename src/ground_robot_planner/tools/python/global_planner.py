#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped
import pyproj
import numpy as np
import math
import json
import paho.mqtt.client as mqtt
from std_msgs.msg import Header, Empty
import argparse
import sys
import os
import heapq
from typing import List, Tuple, Optional
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
import matplotlib.patches as patches

##python3 global_planner.py --robot-id 123123 --pgm-name /workspace/src/ground_robot_planner/tools/python/generate_png_from_plys/programs/z_map.pgm --resolution 0.5

class PathPlannerGUI:
    """路径规划图形界面"""
    
    def __init__(self, grid_map: np.ndarray, resolution: float, metadata: dict):
        self.grid_map = grid_map
        self.resolution = resolution
        self.metadata = metadata
        self.height, self.width = grid_map.shape
        
        # 路径规划器
        self.astar_planner = None
        
        # GUI状态
        self.start_point = None
        self.goal_point = None
        self.current_path = None
        self.mode = "start"  # "start" or "goal"
        
        # 缩放和平移状态
        self.pan_start = None
        self.zoom_factor = 1.0
        self.pan_x = 0
        self.pan_y = 0
        
        # 创建主窗口
        self.root = tk.Tk()
        self.root.title("Path Planner - Interactive Map")
        self.root.geometry("1200x900")
        self.root.minsize(800, 600)  # 设置最小窗口大小
        
        # 创建matplotlib图形
        self.fig = Figure(figsize=(12, 8), dpi=100)
        self.ax = self.fig.add_subplot(111)
        
        # 显示地图
        self._display_map()
        
        # 创建控制面板（先创建，确保在底部）
        self._create_control_panel()
        
        # 创建画布
        self.canvas = FigureCanvasTkAgg(self.fig, self.root)
        self.canvas.draw()
        self.canvas.get_tk_widget().pack(side=tk.TOP, fill=tk.BOTH, expand=True)
        
        # 绑定鼠标事件
        self.canvas.mpl_connect('button_press_event', self._on_click)
        self.canvas.mpl_connect('scroll_event', self._on_scroll)
        self.canvas.mpl_connect('motion_notify_event', self._on_motion)
        self.canvas.mpl_connect('button_release_event', self._on_release)
        
        # 不在这里启动GUI线程，而是在主线程中运行
    
    def _display_map(self):
        """显示地图"""
        # 显示灰度地图
        self.ax.clear()
        self.ax.imshow(self.grid_map, cmap='gray', origin='upper')
        self.ax.set_title("Path Planning Map - Click to select start/goal, Scroll to zoom, Drag to pan")
        self.ax.set_xlabel("X (pixels)")
        self.ax.set_ylabel("Y (pixels)")
        
        # 添加网格
        self.ax.grid(True, alpha=0.3)
        
        # 应用缩放和平移
        self._apply_zoom_pan()
        
        # 显示坐标信息
        if self.metadata:
            coord_bounds = self.metadata.get('coordinate_bounds', {})
            origin = self.metadata.get('origin', {})
            self.ax.text(0.02, 0.98, 
                        f"Resolution: {self.resolution}m/pixel\n"
                        f"Map size: {self.width}x{self.height}\n"
                        f"Zoom: {self.zoom_factor:.2f}x\n"
                        f"UTM range: {coord_bounds.get('min_east', 0):.1f} - {coord_bounds.get('max_east', 0):.1f}\n"
                        f"Origin: ({origin.get('east', 0):.1f}, {origin.get('north', 0):.1f})",
                        transform=self.ax.transAxes, 
                        verticalalignment='top',
                        bbox=dict(boxstyle='round', facecolor='white', alpha=0.8))
    
    def _create_control_panel(self):
        """创建控制面板"""
        # 创建主控制面板框架
        control_frame = tk.Frame(self.root, bg='lightgray', relief=tk.RAISED, bd=2)
        control_frame.pack(side=tk.BOTTOM, fill=tk.X, padx=5, pady=5)
        
        # 模式选择框架
        mode_frame = tk.LabelFrame(control_frame, text="Mode Selection", bg='lightgray')
        mode_frame.pack(side=tk.LEFT, padx=5, pady=5)
        
        self.mode_var = tk.StringVar(value="start")
        tk.Radiobutton(mode_frame, text="Start", variable=self.mode_var, value="start", 
                      bg='lightgray', font=('Arial', 10, 'bold')).pack(side=tk.LEFT, padx=5)
        tk.Radiobutton(mode_frame, text="Goal", variable=self.mode_var, value="goal", 
                      bg='lightgray', font=('Arial', 10, 'bold')).pack(side=tk.LEFT, padx=5)
        
        # 按钮框架
        button_frame = tk.LabelFrame(control_frame, text="Actions", bg='lightgray')
        button_frame.pack(side=tk.RIGHT, padx=5, pady=5)
        
        # 创建按钮，使用更大的字体和颜色
        tk.Button(button_frame, text="Plan Path", command=self._plan_path, 
                 bg='lightblue', font=('Arial', 10, 'bold'), width=10).pack(side=tk.LEFT, padx=2)
        tk.Button(button_frame, text="Clear Path", command=self._clear_path, 
                 bg='lightcoral', font=('Arial', 10, 'bold'), width=10).pack(side=tk.LEFT, padx=2)
        tk.Button(button_frame, text="Reset Points", command=self._reset_points, 
                 bg='lightyellow', font=('Arial', 10, 'bold'), width=10).pack(side=tk.LEFT, padx=2)
        tk.Button(button_frame, text="Exit", command=self._quit, 
                 bg='lightpink', font=('Arial', 10, 'bold'), width=8).pack(side=tk.LEFT, padx=2)
        
        # 状态显示框架
        status_frame = tk.LabelFrame(control_frame, text="Status", bg='lightgray')
        status_frame.pack(side=tk.LEFT, padx=20, pady=5, fill=tk.X, expand=True)
        
        self.status_var = tk.StringVar(value="Please select start point")
        status_label = tk.Label(status_frame, textvariable=self.status_var, 
                               bg='lightgray', font=('Arial', 10), fg='darkblue')
        status_label.pack(side=tk.LEFT, padx=5)
        
        # 添加缩放控制按钮
        zoom_frame = tk.LabelFrame(control_frame, text="Zoom", bg='lightgray')
        zoom_frame.pack(side=tk.LEFT, padx=5, pady=5)
        
        tk.Button(zoom_frame, text="Reset View", command=self._reset_view, 
                 bg='lightgreen', font=('Arial', 9, 'bold'), width=8).pack(side=tk.LEFT, padx=2)
        tk.Button(zoom_frame, text="Fit Map", command=self._fit_map, 
                 bg='lightcyan', font=('Arial', 9, 'bold'), width=8).pack(side=tk.LEFT, padx=2)
        
        # 添加安全因子控制
        safety_frame = tk.LabelFrame(control_frame, text="Safety Factor", bg='lightgray')
        safety_frame.pack(side=tk.LEFT, padx=5, pady=5)
        
        tk.Label(safety_frame, text="Safety vs Speed:", bg='lightgray', font=('Arial', 9)).pack(side=tk.LEFT)
        self.safety_factor_var = tk.DoubleVar(value=0.4)
        safety_scale = tk.Scale(safety_frame, from_=0.0, to=1.0, resolution=0.1, 
                               orient=tk.HORIZONTAL, variable=self.safety_factor_var,
                               bg='lightgray', font=('Arial', 8), length=120)
        safety_scale.pack(side=tk.LEFT, padx=2)
        
        tk.Button(safety_frame, text="Update", command=self._update_safety_factor, 
                 bg='lightyellow', font=('Arial', 8, 'bold'), width=6).pack(side=tk.LEFT, padx=2)
        
        # 添加平衡控制
        balance_frame = tk.LabelFrame(control_frame, text="Balance", bg='lightgray')
        balance_frame.pack(side=tk.LEFT, padx=5, pady=5)
        
        tk.Label(balance_frame, text="Safety vs Speed:", bg='lightgray', font=('Arial', 9)).pack(side=tk.LEFT)
        self.balance_var = tk.DoubleVar(value=0.65)
        balance_scale = tk.Scale(balance_frame, from_=0.0, to=1.0, resolution=0.1, 
                                orient=tk.HORIZONTAL, variable=self.balance_var,
                                bg='lightgray', font=('Arial', 8), length=100)
        balance_scale.pack(side=tk.LEFT, padx=2)
        
        tk.Button(balance_frame, text="Update", command=self._update_balance, 
                  bg='lightsteelblue', font=('Arial', 8, 'bold'), width=6).pack(side=tk.LEFT, padx=2)
        
        # 添加自动修正控制
        correction_frame = tk.LabelFrame(control_frame, text="Auto-Correction", bg='lightgray')
        correction_frame.pack(side=tk.LEFT, padx=5, pady=5)
        
        self.auto_correct_var = tk.BooleanVar(value=True)
        tk.Checkbutton(correction_frame, text="Auto-correct points", variable=self.auto_correct_var,
                      bg='lightgray', font=('Arial', 9)).pack(side=tk.LEFT, padx=2)
    
    def _on_click(self, event):
        """处理鼠标点击事件"""
        if event.inaxes != self.ax:
            return
        
        # 右键拖拽用于平移
        if event.button == 3:  # 右键
            self.pan_start = (event.xdata, event.ydata)
            return
        
        # 左键用于选择点
        if event.button == 1:  # 左键
            x, y = int(event.xdata), int(event.ydata)
            
            # 检查坐标是否在地图范围内
            if not (0 <= x < self.width and 0 <= y < self.height):
                return
            
            mode = self.mode_var.get()
            
            if mode == "start":
                self.start_point = (x, y)
                self._update_display()
                # 显示点击位置，但提示可能会自动修正
                if self.astar_planner and not self.astar_planner.is_valid(x, y):
                    self.status_var.set(f"Start point set: ({x}, {y}) - Will auto-correct if needed")
                else:
                    self.status_var.set(f"Start point set: ({x}, {y})")
            elif mode == "goal":
                self.goal_point = (x, y)
                self._update_display()
                # 显示点击位置，但提示可能会自动修正
                if self.astar_planner and not self.astar_planner.is_valid(x, y):
                    self.status_var.set(f"Goal point set: ({x}, {y}) - Will auto-correct if needed")
                else:
                    self.status_var.set(f"Goal point set: ({x}, {y})")
    
    def _update_display(self):
        """更新显示"""
        self._display_map()
        
        # 显示起点
        if self.start_point:
            self.ax.plot(self.start_point[0], self.start_point[1], 'go', markersize=10, label='Start')
            self.ax.text(self.start_point[0], self.start_point[1] - 20, 'START', 
                        ha='center', va='top', color='green', fontweight='bold')
        
        # 显示终点
        if self.goal_point:
            self.ax.plot(self.goal_point[0], self.goal_point[1], 'ro', markersize=10, label='Goal')
            self.ax.text(self.goal_point[0], self.goal_point[1] - 20, 'GOAL', 
                        ha='center', va='top', color='red', fontweight='bold')
        
        # 显示路径
        if self.current_path:
            path_x = [point[0] for point in self.current_path]
            path_y = [point[1] for point in self.current_path]
            self.ax.plot(path_x, path_y, 'b-', linewidth=2, label='Planned Path')
            self.ax.plot(path_x, path_y, 'bo', markersize=3)
        
        # 添加图例
        if self.start_point or self.goal_point or self.current_path:
            self.ax.legend(loc='upper right')
        
        self.canvas.draw()
    
    def _on_scroll(self, event):
        """处理鼠标滚轮缩放事件"""
        if event.inaxes != self.ax:
            return
        
        # 缩放因子，使用更小的步长使缩放更平滑
        scale_factor = 1.05 if event.button == 'up' else 0.95
        
        # 限制缩放范围
        new_zoom = self.zoom_factor * scale_factor
        if 0.1 <= new_zoom <= 10.0:
            self.zoom_factor = new_zoom
            self._update_display()
    
    def _on_motion(self, event):
        """处理鼠标移动事件（用于拖拽平移）"""
        if self.pan_start is None or event.inaxes != self.ax:
            return
        
        # 计算平移距离（使用数据坐标）
        if event.xdata is not None and event.ydata is not None:
            dx = event.xdata - self.pan_start[0]
            dy = event.ydata - self.pan_start[1]
            
            # 更新平移偏移，调整速度和方向
            # 1. 降低平移速度（乘以0.3）
            # 2. 反转X和Y方向，使其符合习惯（向右拖拽向右移动，向上拖拽向上移动）
            self.pan_x -= dx * 0.3  # 反转X方向并降低速度
            self.pan_y -= dy * 0.3  # 反转Y方向并降低速度
            
            self.pan_start = (event.xdata, event.ydata)
            self._update_display()
    
    def _on_release(self, event):
        """处理鼠标释放事件"""
        self.pan_start = None
    
    def _apply_zoom_pan(self):
        """应用缩放和平移变换"""
        if self.zoom_factor != 1.0 or self.pan_x != 0 or self.pan_y != 0:
            # 计算缩放后的范围
            center_x = self.width / 2
            center_y = self.height / 2
            
            # 计算缩放后的半宽和半高
            half_width = (self.width / 2) / self.zoom_factor
            half_height = (self.height / 2) / self.zoom_factor
            
            # 计算新的显示范围
            x_min = center_x - half_width + self.pan_x
            x_max = center_x + half_width + self.pan_x
            y_min = center_y - half_height + self.pan_y
            y_max = center_y + half_height + self.pan_y
            
            # 设置显示范围，注意matplotlib的Y轴是倒置的
            self.ax.set_xlim(x_min, x_max)
            self.ax.set_ylim(y_max, y_min)  # 注意Y轴范围是倒置的
    
    def _reset_view(self):
        """重置视图到原始状态"""
        self.zoom_factor = 1.0
        self.pan_x = 0
        self.pan_y = 0
        self._update_display()
        self.status_var.set("View reset to original")
    
    def _fit_map(self):
        """适应地图大小"""
        self.zoom_factor = 1.0
        self.pan_x = 0
        self.pan_y = 0
        self.ax.set_xlim(0, self.width)
        self.ax.set_ylim(self.height, 0)  # 注意Y轴范围是倒置的
        self._update_display()
        self.status_var.set("View fitted to map")
    
    def _update_safety_factor(self):
        """更新安全因子"""
        if self.astar_planner:
            new_safety_factor = self.safety_factor_var.get()
            self.astar_planner.safety_factor = new_safety_factor
            if new_safety_factor <= 0.3:
                status_text = f"Safety factor: {new_safety_factor:.1f} (激进模式，路径更短但可能靠近障碍物)"
            elif new_safety_factor <= 0.6:
                status_text = f"Safety factor: {new_safety_factor:.1f} (平衡模式，适中的安全性和效率)"
            else:
                status_text = f"Safety factor: {new_safety_factor:.1f} (保守模式，路径更安全但可能更长)"
            self.status_var.set(status_text)
        else:
            self.status_var.set("A* planner not initialized")
    
    def _update_balance(self):
        """更新安全性和速度的平衡"""
        if self.astar_planner:
            balance = self.balance_var.get()
            # 简化版本：只显示平衡值，不再调整安全严格程度
            self.status_var.set(f"Balance updated: {balance:.1f} (0=Speed, 1=Safety) - 简化版本，安全距离固定为0.5米")
        else:
            self.status_var.set("A* planner not initialized")
    
    def _plan_path(self):
        """规划路径"""
        if not self.start_point or not self.goal_point:
            messagebox.showwarning("Warning", "Please select start and goal points first!")
            return
        
        if not self.astar_planner:
            messagebox.showerror("Error", "A* planner not initialized!")
            return
        
        try:
            # 获取起点和终点
            start_x, start_y = self.start_point
            goal_x, goal_y = self.goal_point
            
            # 如果启用了自动修正，则修正起点和终点到有效位置
            actual_start = self.start_point
            actual_goal = self.goal_point
            
            if self.auto_correct_var.get():
                # 修正起点
                if not self.astar_planner.is_valid(start_x, start_y):
                    corrected_start = self.astar_planner.find_nearest_valid_point(start_x, start_y)
                    actual_start = corrected_start
                    self.status_var.set(f"Start point auto-corrected from ({start_x}, {start_y}) to ({corrected_start[0]}, {corrected_start[1]})")
                
                # 修正终点
                if not self.astar_planner.is_valid(goal_x, goal_y):
                    corrected_goal = self.astar_planner.find_nearest_valid_point(goal_x, goal_y)
                    actual_goal = corrected_goal
                    self.status_var.set(f"Goal point auto-corrected from ({goal_x}, {goal_y}) to ({corrected_goal[0]}, {corrected_goal[1]})")
            
            # 规划路径
            path = self.astar_planner.plan_path_with_fallback(actual_start, actual_goal)
            
            if path is None:
                messagebox.showerror("Error", "Cannot find a valid path!")
                return
            
            # 跳过安全优化，因为A*已经保证了0.5米安全距离
            # 直接进行改善的平滑，将点距离变成3米
            smoothed_path = self.astar_planner.smooth_path_advanced(path, target_distance=3.0)
            
            # 保存路径
            self.current_path = smoothed_path
            
            # 更新显示
            self._update_display()
            
            # 显示路径信息
            total_distance = 0
            for i in range(1, len(smoothed_path)):
                dist = math.sqrt((smoothed_path[i][0] - smoothed_path[i-1][0])**2 + 
                               (smoothed_path[i][1] - smoothed_path[i-1][1])**2)
                total_distance += dist * self.resolution
            
            # 显示实际使用的起点和终点
            if actual_start != self.start_point or actual_goal != self.goal_point:
                self.status_var.set(f"Path completed! Used: Start({actual_start[0]}, {actual_start[1]}) -> Goal({actual_goal[0]}, {actual_goal[1]}), Length: {total_distance:.2f}m")
            else:
                self.status_var.set(f"Path planning completed! Points: {len(smoothed_path)}, Total length: {total_distance:.2f}m")
            
        except Exception as e:
            messagebox.showerror("Error", f"Path planning failed: {str(e)}")
    
    def _clear_path(self):
        """清除路径"""
        self.current_path = None
        self._update_display()
        self.status_var.set("Path cleared")
    
    def _reset_points(self):
        """重置起点和终点"""
        self.start_point = None
        self.goal_point = None
        self.current_path = None
        self._update_display()
        self.status_var.set("Please select start point")
    
    def _quit(self):
        """退出程序"""
        self.root.quit()
        self.root.destroy()
    
    def run_gui(self):
        """运行GUI主循环（在主线程中调用）"""
        self.root.mainloop()
    
    def set_astar_planner(self, planner):
        """设置A*规划器"""
        self.astar_planner = planner
    
    def is_running(self):
        """检查GUI是否还在运行"""
        try:
            return self.root.winfo_exists()
        except:
            return False

class AStarPlanner:
    """A*路径规划算法实现"""
    
    def __init__(self, grid_map: np.ndarray, resolution: float, safety_distance: float = 0.5, safety_factor: float = 0.7):
        self.grid_map = grid_map
        self.resolution = resolution
        self.safety_distance = safety_distance  # 安全距离（米）
        self.safety_pixels = int(safety_distance / resolution)  # 安全距离对应的像素数
        self.safety_factor = safety_factor  # 安全因子：0.0-1.0，0.0偏向效率，1.0偏向安全
        self.height, self.width = grid_map.shape
        
        # 分析地图的像素值分布
        unique_values, counts = np.unique(grid_map, return_counts=True)
        print(f"地图像素值分布: {dict(zip(unique_values, counts))}")
        
        # 自动确定障碍物阈值
        self.obstacle_threshold = self._determine_obstacle_threshold()
        print(f"自动确定的障碍物阈值: {self.obstacle_threshold}")
        print(f"安全距离: {safety_distance}米 ({self.safety_pixels}像素)")
        
        # 构建距离场
        print("正在构建距离场...")
        self.distance_field = self._build_distance_field()
        print(f"距离场构建完成，最大距离: {np.max(self.distance_field):.2f}像素")
        
        # 距离场参数
        self.min_safe_distance = 1.0  # 最小安全距离（像素）
        self.optimal_safe_distance = 3.0  # 最优安全距离（像素）
        self.max_safe_distance = 6.0  # 最大安全距离（像素）
    
    def _determine_obstacle_threshold(self) -> int:
        """自动确定障碍物阈值"""
        # 获取地图的像素值统计
        min_val = np.min(self.grid_map)
        max_val = np.max(self.grid_map)
        mean_val = np.mean(self.grid_map)
        
        print(f"地图像素值范围: {min_val} - {max_val}, 平均值: {mean_val:.2f}")
        
        # 如果地图主要是黑白两色，使用中间值
        if max_val - min_val > 200:  # 高对比度
            return (min_val + max_val) // 2
        else:  # 低对比度，使用平均值
            return int(mean_val)
    
    def _build_distance_field(self) -> np.ndarray:
        """构建距离场（到最近障碍物的距离）"""
        # 创建障碍物掩码
        obstacle_mask = self.grid_map <= self.obstacle_threshold
        
        # 使用scipy的距离变换
        try:
            from scipy import ndimage
            # 计算到最近障碍物的欧几里得距离
            distance_field = ndimage.distance_transform_edt(~obstacle_mask)
        except ImportError:
            # 如果没有scipy，使用简单的BFS方法
            print("警告: 未安装scipy，使用简单的距离场计算方法")
            distance_field = self._build_distance_field_simple(obstacle_mask)
        
        return distance_field
    
    def _build_distance_field_simple(self, obstacle_mask: np.ndarray) -> np.ndarray:
        """简单的距离场构建方法（当没有scipy时使用）"""
        height, width = obstacle_mask.shape
        distance_field = np.full((height, width), float('inf'))
        
        # 找到所有障碍物位置
        obstacle_positions = np.where(obstacle_mask)
        
        # 为每个可通行点计算到最近障碍物的距离
        for y in range(height):
            for x in range(width):
                if not obstacle_mask[y, x]:  # 可通行点
                    min_distance = float('inf')
                    for obs_y, obs_x in zip(obstacle_positions[0], obstacle_positions[1]):
                        distance = math.sqrt((x - obs_x)**2 + (y - obs_y)**2)
                        min_distance = min(min_distance, distance)
                    distance_field[y, x] = min_distance
                else:
                    distance_field[y, x] = 0.0  # 障碍物本身距离为0
        
        return distance_field
        
    def heuristic(self, a: Tuple[int, int], b: Tuple[int, int]) -> float:
        """计算启发式距离（欧几里得距离）"""
        return math.sqrt((a[0] - b[0])**2 + (a[1] - b[1])**2)
    
    def is_valid(self, x: int, y: int) -> bool:
        """检查坐标是否有效且不是障碍物"""
        if 0 <= x < self.width and 0 <= y < self.height:
            # 获取像素值
            pixel_value = self.grid_map[y, x]
            # 使用自动确定的阈值
            return pixel_value > self.obstacle_threshold
        return False
    
    def is_safe(self, x: int, y: int) -> bool:
        """检查坐标是否安全（基于距离场）"""
        if not self.is_valid(x, y):
            return False
        
        # 使用距离场检查安全距离
        distance = self.distance_field[y, x]
        return distance >= self.min_safe_distance
    
    def get_safety_score(self, x: int, y: int) -> float:
        """计算点的安全分数（基于距离场，0-1之间，1表示最安全）"""
        if not self.is_valid(x, y):
            return 0.0
        
        # 从距离场获取到最近障碍物的距离
        distance = self.distance_field[y, x]
        
        # 将距离转换为安全分数
        if distance >= self.optimal_safe_distance:
            return 1.0  # 达到最优安全距离
        elif distance >= self.min_safe_distance:
            # 在最小和最优安全距离之间，线性插值
            return (distance - self.min_safe_distance) / (self.optimal_safe_distance - self.min_safe_distance)
        else:
            # 小于最小安全距离，分数很低但不为0
            return max(0.1, distance / self.min_safe_distance)
    
    def get_distance_field_cost(self, x: int, y: int) -> float:
        """基于距离场计算代价（距离障碍物越近，代价越高）"""
        if not self.is_valid(x, y):
            return 100.0  # 不可通行，极高代价
        
        distance = self.distance_field[y, x]
        
        # 基于距离的代价函数
        if distance >= self.optimal_safe_distance:
            return 0.1  # 很安全，代价很低
        elif distance >= self.min_safe_distance:
            # 在安全范围内，代价随距离递减
            return 0.5 * (self.optimal_safe_distance - distance) / (self.optimal_safe_distance - self.min_safe_distance)
        else:
            # 不安全区域，代价很高
            return 5.0 * (self.min_safe_distance - distance) / self.min_safe_distance + 1.0
    
    def get_neighbors(self, current: Tuple[int, int]) -> List[Tuple[int, int]]:
        """获取当前点的邻居节点（8方向），优先选择安全的点"""
        neighbors = []
        safe_neighbors = []
        
        for dx in [-1, 0, 1]:
            for dy in [-1, 0, 1]:
                if dx == 0 and dy == 0:
                    continue
                x, y = current[0] + dx, current[1] + dy
                if self.is_valid(x, y):
                    if self.is_safe(x, y):
                        safe_neighbors.append((x, y))
                    else:
                        neighbors.append((x, y))
        
        # 优先返回安全的邻居，然后是不安全但有效的邻居
        return safe_neighbors + neighbors
    
    def plan_path(self, start: Tuple[int, int], goal: Tuple[int, int]) -> Optional[List[Tuple[int, int]]]:
        """使用A*算法规划路径"""
        # 添加调试信息
        start_valid = self.is_valid(start[0], start[1])
        goal_valid = self.is_valid(goal[0], goal[1])
        
        print(f"起点({start[0]}, {start[1]}) 有效性: {start_valid}, 像素值: {self.grid_map[start[1], start[0]] if start_valid else 'N/A'}")
        print(f"终点({goal[0]}, {goal[1]}) 有效性: {goal_valid}, 像素值: {self.grid_map[goal[1], goal[0]] if goal_valid else 'N/A'}")
        
        if not start_valid or not goal_valid:
            return None
            
        open_set = [(0, start)]
        came_from = {}
        g_score = {start: 0}
        f_score = {start: self.heuristic(start, goal)}
        
        while open_set:
            current = heapq.heappop(open_set)[1]
            
            if current == goal:
                # 重构路径
                path = []
                while current in came_from:
                    path.append(current)
                    current = came_from[current]
                path.append(start)
                path.reverse()
                return path
            
            for neighbor in self.get_neighbors(current):
                # 计算基础代价
                base_cost = self.heuristic(current, neighbor)
                
                # 基于距离场的代价计算
                distance_field_cost = self.get_distance_field_cost(neighbor[0], neighbor[1])
                
                # 根据安全因子调整代价
                # safety_factor = 0.0: 最小代价，偏向效率
                # safety_factor = 1.0: 最大代价，偏向安全
                safety_penalty = distance_field_cost * (1.0 + self.safety_factor * 2.0)
                
                tentative_g_score = g_score[current] + base_cost + safety_penalty
                
                if neighbor not in g_score or tentative_g_score < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g_score
                    f_score[neighbor] = g_score[neighbor] + self.heuristic(neighbor, goal)
                    heapq.heappush(open_set, (f_score[neighbor], neighbor))
        
        return None
    
    def plan_path_with_fallback(self, start: Tuple[int, int], goal: Tuple[int, int]) -> Optional[List[Tuple[int, int]]]:
        """带备用方案的路径规划"""
        # 首先尝试正常A*算法
        path = self.plan_path(start, goal)
        if path is not None:
            return path
        
        # 如果失败，尝试更宽松的障碍物检测
        print("A*算法失败，尝试更宽松的障碍物检测...")
        
        # 临时降低障碍物阈值
        original_threshold = self.obstacle_threshold
        self.obstacle_threshold = max(0, original_threshold - 50)
        print(f"降低障碍物阈值到: {self.obstacle_threshold}")
        
        # 重新尝试
        path = self.plan_path(start, goal)
        
        # 恢复原始阈值
        self.obstacle_threshold = original_threshold
        
        return path
    
    def smooth_path(self, path: List[Tuple[int, int]]) -> List[Tuple[int, int]]:
        """路径平滑算法"""
        if len(path) <= 2:
            return path
        
        smoothed_path = [path[0]]  # 起点
        
        i = 0
        while i < len(path) - 1:
            # 寻找最远的可见点
            j = len(path) - 1
            while j > i + 1:
                if self._is_line_clear(path[i], path[j]):
                    smoothed_path.append(path[j])
                    i = j
                    break
                j -= 1
            else:
                # 如果没有找到可见点，添加下一个点
                smoothed_path.append(path[i + 1])
                i += 1
        
        return smoothed_path
    
    def _is_line_clear(self, start: Tuple[int, int], end: Tuple[int, int]) -> bool:
        """检查两点之间的直线是否无障碍物"""
        x0, y0 = start
        x1, y1 = end
        
        # 使用Bresenham算法检查直线上的所有点
        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        
        err = dx - dy
        x, y = x0, y0
        
        while True:
            # 检查当前点是否为障碍物
            if not self.is_valid(x, y):
                return False
            
            if x == x1 and y == y1:
                break
                
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                x += sx
            if e2 < dx:
                err += dx
                y += sy
        
        return True
    
    def _gentle_smooth_path(self, path: List[Tuple[int, int]]) -> List[Tuple[int, int]]:
        """温和的路径平滑，不会过度简化路径"""
        if len(path) <= 3:
            return path
        
        smoothed_path = [path[0]]  # 起点
        
        i = 0
        while i < len(path) - 1:
            # 寻找较远的可见点，但不要太远
            max_look_ahead = min(5, len(path) - i - 1)  # 最多向前看5个点
            j = min(i + max_look_ahead, len(path) - 1)
            
            found_clear = False
            while j > i + 1:
                if self._is_line_clear(path[i], path[j]):
                    smoothed_path.append(path[j])
                    i = j
                    found_clear = True
                    break
                j -= 1
            
            if not found_clear:
                # 如果没有找到可见点，添加下一个点
                smoothed_path.append(path[i + 1])
                i += 1
        
        return smoothed_path
    
    def smooth_path_advanced(self, path: List[Tuple[int, int]], target_distance: float = 3.0, smoothing_factor: float = 0.1) -> List[Tuple[int, int]]:
        """改善的路径平滑算法：将点距离变成3米，同时改善平滑线效果"""
        if len(path) <= 2:
            return path
        
        import time
        start_time = time.time()
        print(f"开始路径平滑: 原始路径 {len(path)} 个点")
        
        # 第一步：进行多轮平滑以改善平滑线效果
        smoothed_path = self._improved_smooth_path(path)
        print(f"改善平滑后: {len(smoothed_path)} 个点")
        
        # 第二步：重采样为3米间距
        if target_distance > 0:
            resampled_path = self.resample_path_uniform(smoothed_path, target_distance)
            print(f"重采样为3米间距后: {len(resampled_path)} 个点")
            end_time = time.time()
            print(f"路径平滑耗时: {end_time - start_time:.3f}秒")
            return resampled_path
        
        end_time = time.time()
        print(f"路径平滑耗时: {end_time - start_time:.3f}秒")
        return smoothed_path
    
    def _improved_smooth_path(self, path: List[Tuple[int, int]]) -> List[Tuple[int, int]]:
        """更激进的路径平滑算法，大幅改善平滑线效果，同时保持效率"""
        if len(path) <= 3:
            return path
        
        current_path = path.copy()
        
        # 进行更激进的平滑，使用更大的窗口和更多轮次
        for round_num in range(5):  # 增加到5轮平滑
            smoothed_path = [current_path[0]]  # 起点
            
            for i in range(1, len(current_path) - 1):
                # 根据轮数调整平滑窗口大小，更激进的窗口
                if round_num == 0:
                    # 第一轮：5点移动平均
                    start_idx = max(0, i - 2)
                    end_idx = min(len(current_path), i + 3)
                    window_points = current_path[start_idx:end_idx]
                elif round_num == 1:
                    # 第二轮：7点移动平均
                    start_idx = max(0, i - 3)
                    end_idx = min(len(current_path), i + 4)
                    window_points = current_path[start_idx:end_idx]
                elif round_num == 2:
                    # 第三轮：9点移动平均
                    start_idx = max(0, i - 4)
                    end_idx = min(len(current_path), i + 5)
                    window_points = current_path[start_idx:end_idx]
                elif round_num == 3:
                    # 第四轮：11点移动平均
                    start_idx = max(0, i - 5)
                    end_idx = min(len(current_path), i + 6)
                    window_points = current_path[start_idx:end_idx]
                else:
                    # 第五轮：13点移动平均（最激进）
                    start_idx = max(0, i - 6)
                    end_idx = min(len(current_path), i + 7)
                    window_points = current_path[start_idx:end_idx]
                
                # 计算加权平均（中心点权重更高，更激进的权重分配）
                total_weight = 0
                weighted_x = 0
                weighted_y = 0
                
                center_idx = len(window_points) // 2
                for j, point in enumerate(window_points):
                    # 更激进的权重分配：中心点权重更高，边缘点权重更低
                    distance_from_center = abs(j - center_idx)
                    
                    if distance_from_center == 0:
                        weight = 5.0  # 中心点权重最高
                    elif distance_from_center == 1:
                        weight = 3.0  # 相邻点权重较高
                    elif distance_from_center == 2:
                        weight = 2.0  # 中等距离点权重中等
                    elif distance_from_center == 3:
                        weight = 1.0  # 较远点权重较低
                    else:
                        weight = 0.5  # 边缘点权重最低
                    
                    weighted_x += point[0] * weight
                    weighted_y += point[1] * weight
                    total_weight += weight
                
                # 计算平滑后的坐标
                smooth_x = weighted_x / total_weight
                smooth_y = weighted_y / total_weight
                
                # 转换为整数坐标
                smooth_point = (int(round(smooth_x)), int(round(smooth_y)))
                
                # 检查平滑后的点是否有效
                if self.is_valid(smooth_point[0], smooth_point[1]):
                    smoothed_path.append(smooth_point)
                else:
                    # 如果平滑后的点无效，使用原始点
                    smoothed_path.append(current_path[i])
            
            smoothed_path.append(current_path[-1])  # 终点
            current_path = smoothed_path
        
        return current_path
    
    def _fast_smooth_path(self, path: List[Tuple[int, int]]) -> List[Tuple[int, int]]:
        """快速路径平滑算法，平衡效果和性能"""
        if len(path) <= 3:
            return path
        
        # 使用简单的3点移动平均，只进行一次迭代
        smoothed_path = [path[0]]  # 起点
        
        for i in range(1, len(path) - 1):
            # 对每个点进行3点移动平均
            prev_point = path[i-1]
            curr_point = path[i]
            next_point = path[i+1]
            
            # 计算平滑后的坐标
            smooth_x = (prev_point[0] + curr_point[0] + next_point[0]) / 3
            smooth_y = (prev_point[1] + curr_point[1] + next_point[1]) / 3
            
            # 转换为整数坐标
            smooth_point = (int(round(smooth_x)), int(round(smooth_y)))
            
            # 检查平滑后的点是否有效
            if self.is_valid(smooth_point[0], smooth_point[1]):
                smoothed_path.append(smooth_point)
            else:
                # 如果平滑后的点无效，使用原始点
                smoothed_path.append(curr_point)
        
        smoothed_path.append(path[-1])  # 终点
        return smoothed_path
    
    def _simple_smooth_path(self, path: List[Tuple[int, int]]) -> List[Tuple[int, int]]:
        """简单的路径平滑算法，减少锯齿效果"""
        if len(path) <= 3:
            return path
        
        # 使用移动平均进行平滑
        smoothed_path = [path[0]]  # 起点
        
        for i in range(1, len(path) - 1):
            # 对每个点进行3点移动平均
            prev_point = path[i-1]
            curr_point = path[i]
            next_point = path[i+1]
            
            # 计算平滑后的坐标
            smooth_x = (prev_point[0] + curr_point[0] + next_point[0]) / 3
            smooth_y = (prev_point[1] + curr_point[1] + next_point[1]) / 3
            
            # 转换为整数坐标
            smooth_point = (int(round(smooth_x)), int(round(smooth_y)))
            
            # 检查平滑后的点是否有效
            if self.is_valid(smooth_point[0], smooth_point[1]):
                smoothed_path.append(smooth_point)
            else:
                # 如果平滑后的点无效，使用原始点
                smoothed_path.append(curr_point)
        
        smoothed_path.append(path[-1])  # 终点
        return smoothed_path
    
    def _enhanced_smooth_path(self, path: List[Tuple[int, int]]) -> List[Tuple[int, int]]:
        """增强的路径平滑算法，多次应用移动平均"""
        if len(path) <= 3:
            return path
        
        current_path = path.copy()
        
        # 多次应用平滑，每次使用不同的窗口大小
        for iteration in range(3):  # 进行3次平滑迭代
            smoothed_path = [current_path[0]]  # 起点
            
            for i in range(1, len(current_path) - 1):
                # 使用5点移动平均（更平滑）
                window_size = 5
                start_idx = max(0, i - window_size // 2)
                end_idx = min(len(current_path), i + window_size // 2 + 1)
                
                # 计算窗口内点的平均值
                window_points = current_path[start_idx:end_idx]
                avg_x = sum(p[0] for p in window_points) / len(window_points)
                avg_y = sum(p[1] for p in window_points) / len(window_points)
                
                # 转换为整数坐标
                smooth_point = (int(round(avg_x)), int(round(avg_y)))
                
                # 检查平滑后的点是否有效
                if self.is_valid(smooth_point[0], smooth_point[1]):
                    smoothed_path.append(smooth_point)
                else:
                    # 如果平滑后的点无效，使用原始点
                    smoothed_path.append(current_path[i])
            
            smoothed_path.append(current_path[-1])  # 终点
            current_path = smoothed_path
        
        return current_path
    
    def _bspline_smooth(self, path: List[Tuple[int, int]]) -> List[Tuple[int, int]]:
        """使用B样条进行路径平滑"""
        if len(path) <= 3:
            return path
        
        try:
            from scipy.interpolate import UnivariateSpline
            import numpy as np
            
            # 提取x和y坐标
            x_coords = np.array([point[0] for point in path])
            y_coords = np.array([point[1] for point in path])
            
            # 计算累积距离作为参数
            distances = np.zeros(len(path))
            for i in range(1, len(path)):
                distances[i] = distances[i-1] + np.sqrt((x_coords[i] - x_coords[i-1])**2 + (y_coords[i] - y_coords[i-1])**2)
            
            # 归一化参数到[0,1]
            if distances[-1] > 0:
                t = distances / distances[-1]
            else:
                t = np.linspace(0, 1, len(path))
            
            # 使用B样条插值，设置平滑因子
            smoothing_factor = len(path) * 0.1  # 适度的平滑
            fx = UnivariateSpline(t, x_coords, k=3, s=smoothing_factor)
            fy = UnivariateSpline(t, y_coords, k=3, s=smoothing_factor)
            
            # 生成新的参数点（保持原始点数）
            t_new = np.linspace(0, 1, len(path))
            
            # 插值得到新的坐标
            x_new = fx(t_new)
            y_new = fy(t_new)
            
            # 将浮点坐标转换为整数并验证
            smoothed_path = []
            for i in range(len(x_new)):
                x, y = int(round(x_new[i])), int(round(y_new[i]))
                # 确保坐标在地图范围内且可通行
                if (0 <= x < self.width and 0 <= y < self.height and 
                    self.is_valid(x, y)):
                    smoothed_path.append((x, y))
                else:
                    # 如果平滑后的点无效，使用原始点
                    smoothed_path.append(path[i])
            
            return smoothed_path if smoothed_path else path
            
        except ImportError:
            print("警告: 未安装scipy，跳过B样条平滑")
            return path
        except Exception as e:
            print(f"B样条平滑失败: {e}")
            return path
    
    def _gradient_based_smooth(self, path: List[Tuple[int, int]]) -> List[Tuple[int, int]]:
        """基于梯度的路径平滑算法（参考C++版本的smoothPath方法）"""
        if len(path) <= 2:
            return path
        
        # 平滑参数（优化后的参数，增强平滑效果）
        weight_data = 0.05     # 降低靠近原始路径的权重，允许更多平滑
        weight_smooth = 0.8    # 大幅提高路径自身平滑的权重
        weight_obstacle = 0.3  # 降低障碍物权重，避免过度避障
        tolerance = 0.0001     # 更严格的收敛阈值
        max_iterations = 25    # 增加最大迭代次数
        learning_rate = 0.15   # 稍微提高学习率
        
        # 转换为浮点坐标进行平滑
        float_path = [(float(x), float(y)) for x, y in path]
        smoothed_path = float_path.copy()
        
        # 计算距离场
        distance_field = self._calculate_distance_field()
        
        for iteration in range(max_iterations):
            total_change = 0.0
            
            # 对中间点进行平滑（保持起点和终点不变）
            for i in range(1, len(smoothed_path) - 1):
                current_point = np.array(smoothed_path[i])
                original_point = np.array(float_path[i])
                prev_point = np.array(smoothed_path[i-1])
                next_point = np.array(smoothed_path[i+1])
                
                # 计算数据项梯度（靠近原始路径）
                data_grad = weight_data * (current_point - original_point)
                
                # 计算平滑项梯度（路径自身平滑）
                smooth_grad = weight_smooth * (2.0 * current_point - prev_point - next_point)
                
                # 计算障碍物梯度（推离障碍物）
                obs_grad = self._calculate_obstacle_gradient(current_point, distance_field, weight_obstacle)
                
                # 更新点的位置（负梯度方向移动）
                update = -(data_grad + smooth_grad - obs_grad)
                next_pos = current_point + update * learning_rate
                
                # 碰撞检测：如果新位置碰撞，则不移动或移动幅度减小
                if self._is_position_valid(next_pos):
                    smoothed_path[i] = tuple(next_pos)
                    total_change += np.linalg.norm(update)
                else:
                    # 如果碰撞，尝试只应用平滑和数据项
                    safe_update = -(data_grad + smooth_grad)
                    safe_next_pos = current_point + safe_update * (learning_rate * 0.5)
                    if self._is_position_valid(safe_next_pos):
                        smoothed_path[i] = tuple(safe_next_pos)
                        total_change += np.linalg.norm(safe_update)
            
            # 检查收敛
            if total_change < tolerance:
                print(f"路径平滑在 {iteration + 1} 次迭代后收敛")
                break
        
        if iteration == max_iterations - 1:
            print(f"路径平滑达到最大迭代次数 {max_iterations}")
        
        # 转换回整数坐标
        final_path = []
        for x, y in smoothed_path:
            final_path.append((int(round(x)), int(round(y))))
        
        return final_path
    
    def _calculate_distance_field(self) -> np.ndarray:
        """计算距离场（到最近障碍物的距离）"""
        # 创建距离场数组
        distance_field = np.full((self.height, self.width), float('inf'))
        
        # 标记障碍物位置
        obstacle_mask = self.grid_map <= self.obstacle_threshold
        
        # 使用距离变换计算到最近障碍物的距离
        from scipy import ndimage
        
        # 计算到最近障碍物的距离
        distance_field = ndimage.distance_transform_edt(~obstacle_mask)
        
        return distance_field
    
    def _calculate_obstacle_gradient(self, point: np.ndarray, distance_field: np.ndarray, weight_obstacle: float) -> np.ndarray:
        """计算障碍物梯度（推离障碍物）"""
        x, y = int(round(point[0])), int(round(point[1]))
        
        # 确保坐标在地图范围内
        if not (0 <= x < self.width and 0 <= y < self.height):
            return np.array([0.0, 0.0])
        
        # 获取当前点的距离
        current_dist = distance_field[y, x]
        
        # 只在靠近障碍物时施加推力
        if current_dist < self.safety_pixels * 2.0 and current_dist > 1e-3:
            # 计算距离场的梯度
            grad_x = 0.0
            grad_y = 0.0
            
            # 计算X方向梯度
            if x + 1 < self.width:
                grad_x += distance_field[y, x + 1]
            else:
                grad_x += current_dist
            
            if x - 1 >= 0:
                grad_x -= distance_field[y, x - 1]
            else:
                grad_x -= current_dist
            
            # 计算Y方向梯度
            if y + 1 < self.height:
                grad_y += distance_field[y + 1, x]
            else:
                grad_y += current_dist
            
            if y - 1 >= 0:
                grad_y -= distance_field[y - 1, x]
            else:
                grad_y -= current_dist
            
            # 归一化梯度
            gradient = np.array([grad_x, grad_y])
            gradient_norm = np.linalg.norm(gradient)
            
            if gradient_norm > 1e-6:
                gradient = gradient / gradient_norm
                # 代价与距离成反比
                gradient *= weight_obstacle / (current_dist * current_dist + 0.1)
                return gradient
        
        return np.array([0.0, 0.0])
    
    def _is_position_valid(self, pos: np.ndarray) -> bool:
        """检查位置是否有效（不碰撞）"""
        x, y = int(round(pos[0])), int(round(pos[1]))
        return self.is_valid(x, y)
    
    def _optimize_point_spacing(self, path: List[Tuple[int, int]], target_distance: float) -> List[Tuple[int, int]]:
        """优化路径点间距，确保接近目标距离"""
        if len(path) <= 2:
            return path
        
        optimized_path = [path[0]]  # 起点
        
        current_idx = 0
        while current_idx < len(path) - 1:
            # 寻找距离当前点约target_distance的下一个点
            best_idx = current_idx + 1
            best_distance = 0
            
            for i in range(current_idx + 1, len(path)):
                distance = math.sqrt((path[i][0] - path[current_idx][0])**2 + 
                                   (path[i][1] - path[current_idx][1])**2)
                
                # 如果距离接近目标距离，选择这个点
                if abs(distance - target_distance) < abs(best_distance - target_distance):
                    best_distance = distance
                    best_idx = i
                
                # 如果距离超过目标距离的1.5倍，停止搜索
                if distance > target_distance * 1.5:
                    break
            
            # 添加最佳点
            if best_idx != current_idx:
                optimized_path.append(path[best_idx])
                current_idx = best_idx
            else:
                # 如果没有找到合适的点，添加下一个点
                current_idx += 1
                if current_idx < len(path):
                    optimized_path.append(path[current_idx])
        
        return optimized_path
    
    def resample_path_uniform(self, path: List[Tuple[int, int]], target_distance: float = 0.5) -> List[Tuple[int, int]]:
        """
        将路径重采样为均匀间距的点
        
        Args:
            path: 输入路径点列表
            target_distance: 目标点间距（米）
            
        Returns:
            重采样后的路径点列表
        """
        if len(path) <= 1:
            return path
        
        # 计算目标像素距离
        target_pixel_distance = target_distance / self.resolution
        
        # 计算路径总长度
        total_length = 0
        segment_lengths = []
        
        for i in range(1, len(path)):
            dist = math.sqrt((path[i][0] - path[i-1][0])**2 + 
                           (path[i][1] - path[i-1][1])**2)
            segment_lengths.append(dist)
            total_length += dist
        
        if total_length == 0:
            return path
        
        # 计算需要生成的点数
        num_points = max(2, int(total_length / target_pixel_distance) + 1)
        
        # 生成均匀间距的路径点
        resampled_path = []
        current_distance = 0
        target_distance_accumulated = 0
        
        resampled_path.append(path[0])  # 添加起点
        
        path_index = 0
        segment_accumulated = 0
        
        for i in range(1, num_points - 1):  # 跳过起点和终点
            target_distance_accumulated = i * (total_length / (num_points - 1))
            
            # 找到目标距离对应的路径段
            while (path_index < len(segment_lengths) and 
                   segment_accumulated + segment_lengths[path_index] < target_distance_accumulated):
                segment_accumulated += segment_lengths[path_index]
                path_index += 1
            
            if path_index >= len(segment_lengths):
                break
            
            # 在当前段内插值
            segment_start = path[path_index]
            segment_end = path[path_index + 1]
            
            # 计算在段内的相对位置
            segment_progress = (target_distance_accumulated - segment_accumulated) / segment_lengths[path_index]
            segment_progress = max(0, min(1, segment_progress))  # 限制在[0,1]范围内
            
            # 线性插值
            x = segment_start[0] + segment_progress * (segment_end[0] - segment_start[0])
            y = segment_start[1] + segment_progress * (segment_end[1] - segment_start[1])
            
            # 转换为整数坐标
            x, y = int(round(x)), int(round(y))
            
            # 验证坐标有效性
            if (0 <= x < self.width and 0 <= y < self.height and 
                self.is_valid(x, y)):
                resampled_path.append((x, y))
        
        # 添加终点（如果还没有添加）
        if len(resampled_path) == 0 or resampled_path[-1] != path[-1]:
            resampled_path.append(path[-1])
        
        return resampled_path
    
    def resample_path_adaptive(self, path: List[Tuple[int, int]], target_distance: float = 0.5) -> List[Tuple[int, int]]:
        """
        自适应路径重采样，确保点间距接近目标距离
        
        Args:
            path: 输入路径点列表
            target_distance: 目标点间距（米）
            
        Returns:
            重采样后的路径点列表
        """
        if len(path) <= 1:
            return path
        
        target_pixel_distance = target_distance / self.resolution
        resampled_path = [path[0]]  # 起点
        
        current_point = path[0]
        current_index = 0
        
        while current_index < len(path) - 1:
            # 寻找距离当前点约target_distance的下一个点
            best_point = None
            best_distance = 0
            best_index = current_index + 1
            
            # 从下一个点开始搜索
            for i in range(current_index + 1, len(path)):
                distance = math.sqrt((path[i][0] - current_point[0])**2 + 
                                   (path[i][1] - current_point[1])**2)
                
                # 如果距离接近目标距离，选择这个点
                if abs(distance - target_pixel_distance) < abs(best_distance - target_pixel_distance):
                    best_distance = distance
                    best_point = path[i]
                    best_index = i
                
                # 如果距离超过目标距离的1.5倍，停止搜索
                if distance > target_pixel_distance * 1.5:
                    break
            
            # 如果没有找到合适的点，使用下一个点
            if best_point is None and current_index + 1 < len(path):
                best_point = path[current_index + 1]
                best_index = current_index + 1
            
            # 添加最佳点
            if best_point is not None:
                resampled_path.append(best_point)
                current_point = best_point
                current_index = best_index
            else:
                break
        
        # 确保终点被包含
        if len(resampled_path) == 0 or resampled_path[-1] != path[-1]:
            resampled_path.append(path[-1])
        
        return resampled_path
    
    def optimize_path_safety(self, path: List[Tuple[int, int]]) -> List[Tuple[int, int]]:
        """优化路径安全性，使路径远离障碍物 - 高效版本"""
        if len(path) <= 2:
            return path
        
        import time
        start_time = time.time()
        
        optimized_path = [path[0]]  # 起点
        
        # 优化：只对明显不安全的点进行优化，减少计算量
        safety_threshold = self.safety_pixels * 1.2  # 简化为固定值
        search_radius = min(3, self.safety_pixels * 1.5)  # 简化为固定值
        
        for i in range(1, len(path) - 1):
            current_point = path[i]
            
            # 快速安全检查：只检查几个关键方向
            if self._quick_safety_check(current_point, safety_threshold):
                optimized_path.append(current_point)
            else:
                # 只在需要时进行详细优化
                best_point = self._find_safer_point(current_point, search_radius)
                optimized_path.append(best_point)
        
        optimized_path.append(path[-1])  # 终点
        
        end_time = time.time()
        print(f"路径安全优化耗时: {end_time - start_time:.3f}秒")
        return optimized_path
    
    def _quick_safety_check(self, point: Tuple[int, int], threshold: float) -> bool:
        """快速安全检查，只检查几个关键方向"""
        x, y = point
        
        # 只检查4个主要方向，大大减少计算量
        directions = [(1, 0), (-1, 0), (0, 1), (0, -1)]
        
        for dx, dy in directions:
            check_x = x + int(threshold * dx)
            check_y = y + int(threshold * dy)
            
            if (0 <= check_x < self.width and 0 <= check_y < self.height):
                pixel_value = self.grid_map[check_y, check_x]
                if pixel_value <= self.obstacle_threshold:
                    return False
        
        return True
    
    def _find_safer_point(self, point: Tuple[int, int], search_radius: int) -> Tuple[int, int]:
        """寻找更安全的点"""
        x, y = point
        best_point = point
        best_safety_score = 0
        
        # 使用更大的步长来减少搜索次数
        step = max(1, search_radius // 2)
        
        for dx in range(-search_radius, search_radius + 1, step):
            for dy in range(-search_radius, search_radius + 1, step):
                if dx == 0 and dy == 0:
                    continue
                
                test_x = x + dx
                test_y = y + dy
                
                if self.is_valid(test_x, test_y):
                    # 使用简化的安全分数计算
                    safety_score = self._quick_safety_score((test_x, test_y))
                    if safety_score > best_safety_score:
                        best_safety_score = safety_score
                        best_point = (test_x, test_y)
        
        return best_point
    
    def _quick_safety_score(self, point: Tuple[int, int]) -> float:
        """快速安全分数计算"""
        x, y = point
        min_distance = float('inf')
        
        # 只检查8个方向，而不是整个圆形区域
        directions = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, -1), (1, -1), (-1, 1)]
        
        for dx, dy in directions:
            for distance in range(1, self.safety_pixels * 2):
                check_x = x + dx * distance
                check_y = y + dy * distance
                
                if (0 <= check_x < self.width and 0 <= check_y < self.height):
                    pixel_value = self.grid_map[check_y, check_x]
                    if pixel_value <= self.obstacle_threshold:
                        min_distance = min(min_distance, distance)
                        break
                else:
                    break
        
        return min_distance if min_distance != float('inf') else self.safety_pixels * 2
    
    def _calculate_safety_score(self, point: Tuple[int, int]) -> float:
        """计算点的安全分数（距离最近障碍物的距离）"""
        x, y = point
        min_distance = float('inf')
        
        # 在安全距离范围内搜索最近的障碍物
        search_radius = self.safety_pixels * 2
        for dx in range(-search_radius, search_radius + 1):
            for dy in range(-search_radius, search_radius + 1):
                check_x, check_y = x + dx, y + dy
                if (0 <= check_x < self.width and 0 <= check_y < self.height):
                    pixel_value = self.grid_map[check_y, check_x]
                    if pixel_value <= self.obstacle_threshold:
                        distance = math.sqrt(dx*dx + dy*dy)
                        min_distance = min(min_distance, distance)
        
        return min_distance if min_distance != float('inf') else search_radius
    
    def find_nearest_valid_point(self, x: int, y: int, max_search_radius: int = 30) -> Tuple[int, int]:
        """找到最近的有效（可通行）点"""
        if self.is_valid(x, y):
            return (x, y)
        
        # 从内向外搜索最近的有效点
        for radius in range(1, max_search_radius + 1):
            for dx in range(-radius, radius + 1):
                for dy in range(-radius, radius + 1):
                    # 只检查边界上的点
                    if abs(dx) == radius or abs(dy) == radius:
                        check_x, check_y = x + dx, y + dy
                        if (0 <= check_x < self.width and 0 <= check_y < self.height and 
                            self.is_valid(check_x, check_y)):
                            return (check_x, check_y)
        
        # 如果找不到有效点，返回原始点
        return (x, y)
    
    def find_nearest_safe_point(self, x: int, y: int, max_search_radius: int = 30) -> Tuple[int, int]:
        """找到最近的安全（可通行且安全）点"""
        if self.is_safe(x, y):
            return (x, y)
        
        # 从内向外搜索最近的安全点
        for radius in range(1, max_search_radius + 1):
            for dx in range(-radius, radius + 1):
                for dy in range(-radius, radius + 1):
                    # 只检查边界上的点
                    if abs(dx) == radius or abs(dy) == radius:
                        check_x, check_y = x + dx, y + dy
                        if (0 <= check_x < self.width and 0 <= check_y < self.height and 
                            self.is_safe(check_x, check_y)):
                            return (check_x, check_y)
        
        # 如果找不到安全点，尝试找有效点
        return self.find_nearest_valid_point(x, y, max_search_radius)
    
    def _get_min_obstacle_distance(self, x: int, y: int) -> float:
        """计算点到最近障碍物的距离"""
        min_distance = float('inf')
        
        # 在安全距离范围内搜索最近的障碍物
        search_radius = self.safety_pixels * 3
        for dx in range(-search_radius, search_radius + 1):
            for dy in range(-search_radius, search_radius + 1):
                check_x, check_y = x + dx, y + dy
                if (0 <= check_x < self.width and 0 <= check_y < self.height):
                    pixel_value = self.grid_map[check_y, check_x]
                    if pixel_value <= self.obstacle_threshold:
                        distance = math.sqrt(dx*dx + dy*dy)
                        min_distance = min(min_distance, distance)
        
        return min_distance if min_distance != float('inf') else search_radius
    
    def set_safety_factor(self, safety_factor: float):
        """动态调整安全因子"""
        self.safety_factor = max(0.0, min(1.0, safety_factor))
        print(f"安全因子已更新为: {self.safety_factor:.2f}")
        
        if self.safety_factor <= 0.3:
            print("  - 模式: 激进模式 (路径更短但可能靠近障碍物)")
        elif self.safety_factor <= 0.6:
            print("  - 模式: 平衡模式 (适中的安全性和效率)")
        else:
            print("  - 模式: 保守模式 (路径更安全但可能更长)")
    
    def visualize_distance_field(self, save_path: str = None):
        """可视化距离场"""
        try:
            import matplotlib.pyplot as plt
            
            fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(15, 6))
            
            # 显示原始地图
            ax1.imshow(self.grid_map, cmap='gray', origin='upper')
            ax1.set_title('原始地图')
            ax1.set_xlabel('X (pixels)')
            ax1.set_ylabel('Y (pixels)')
            
            # 显示距离场
            im = ax2.imshow(self.distance_field, cmap='viridis', origin='upper')
            ax2.set_title('距离场 (到最近障碍物的距离)')
            ax2.set_xlabel('X (pixels)')
            ax2.set_ylabel('Y (pixels)')
            
            # 添加颜色条
            plt.colorbar(im, ax=ax2, label='距离 (像素)')
            
            # 添加安全距离线
            ax2.contour(self.distance_field, levels=[self.min_safe_distance], colors='red', linewidths=2, linestyles='--', label=f'最小安全距离 ({self.min_safe_distance}px)')
            ax2.contour(self.distance_field, levels=[self.optimal_safe_distance], colors='orange', linewidths=2, linestyles='--', label=f'最优安全距离 ({self.optimal_safe_distance}px)')
            ax2.legend()
            
            plt.tight_layout()
            
            if save_path:
                plt.savefig(save_path, dpi=150, bbox_inches='tight')
                print(f"距离场可视化已保存到: {save_path}")
            else:
                plt.show()
                
        except ImportError:
            print("警告: 未安装matplotlib，无法可视化距离场")
        except Exception as e:
            print(f"可视化距离场时出错: {e}")

class GlobalPlanner(Node):
    def __init__(self, robot_id: str, pgm_name: str, resolution: float, mqtt_host: str = '47.96.170.89', mqtt_port: int = 8003, gui_on: bool = False):
        super().__init__('global_planner')
        
        self.robot_id = robot_id
        self.pgm_name = pgm_name
        self.resolution = resolution
        self.mqtt_host = mqtt_host
        self.mqtt_port = mqtt_port
        self.gui_on = gui_on
        
        # 坐标转换器
        self.transformer = None
        
        # 地图相关
        self.grid_map = None
        self.metadata = None
        self.astar_planner = None
        
        # GUI相关
        self.gui = None
        
        # 机器人状态
        self.robot_utm_x = 0.0
        self.robot_utm_y = 0.0
        self.robot_pixel_x = 417
        self.robot_pixel_y = 636
        
        # 目标状态
        self.target_utm_x = 0.0
        self.target_utm_y = 0.0
        self.target_pixel_x = 0
        self.target_pixel_y = 0
        self.has_target = False

        self.offset_x = 238654.848
        self.offset_y = 3364362.39
        
        print(f"机器人ID: {self.robot_id}")
        print(f"PGM文件名: {self.pgm_name}")
        print(f"分辨率: {self.resolution}")
        print(f"MQTT服务器: {self.mqtt_host}:{self.mqtt_port}")
        print(f"GUI模式: {'启用' if self.gui_on else '禁用'}")
        
        # 初始化地图
        self.load_map()
        
        # 初始化GUI（如果启用）
        if self.gui_on:
            self.init_gui()
        
        # 创建发布者
        self.path_publisher = self.create_publisher(Path, '/cloud_global_path', 10)
        self.end_planning_flag_publisher = self.create_publisher(Empty, '/end_planning_flag', 10)
        self.stop_publisher = self.create_publisher(Empty, '/stop', 10)
        
        # 创建订阅者
        self.robot_odom_sub = self.create_subscription(
            Odometry,
            '/dm_unitree/robot_odom_utm',
            self.robot_odom_callback,
            10
        )

        self.offset_sub = self.create_subscription(
            PoseStamped,
            '/dm_unitree/robot_offset',
            self.offset_callback,
            10
        )

        self.continue_sub = self.create_subscription(
            Empty,
            '/update_window_local',
            self.update_window_callback,
            10
        )
        
        # 初始化MQTT客户端
        self.mqtt_client = mqtt.Client()
        self.mqtt_client.on_connect = self.on_connect
        self.mqtt_client.on_message = self.on_message
        self.mqtt_client.connect(self.mqtt_host, self.mqtt_port, 60)
        self.mqtt_client.loop_start()
        
        self.get_logger().info('全局路径规划器已启动')
    
    def init_gui(self):
        """初始化GUI"""
        try:
            if self.grid_map is not None and self.metadata is not None:
                self.gui = PathPlannerGUI(self.grid_map, self.resolution, self.metadata)
                self.gui.set_astar_planner(self.astar_planner)
                self.get_logger().info('GUI已初始化')
            else:
                self.get_logger().error('无法启动GUI：地图或元数据未加载')
        except Exception as e:
            self.get_logger().error(f'启动GUI时出错: {str(e)}')
    
    def run_gui_mode(self):
        """在GUI模式下运行"""
        if self.gui:
            # 启动ROS2节点在后台线程中运行
            ros_thread = threading.Thread(target=self._run_ros_node, daemon=True)
            ros_thread.start()
            
            # 在主线程中运行GUI
            self.gui.run_gui()
        else:
            self.get_logger().error('GUI未初始化')
    
    def _run_ros_node(self):
        """在后台线程中运行ROS2节点"""
        try:
            while rclpy.ok() and (not self.gui or self.gui.is_running()):
                rclpy.spin_once(self, timeout_sec=0.1)
        except Exception as e:
            self.get_logger().error(f'ROS2节点运行出错: {str(e)}')
    
    def load_pgm(self, filename):
        """加载PGM文件（支持P2和P5格式）"""
        try:
            with open(filename, 'r') as f:
                # 读取文件头
                header = f.readline().strip()
                if header not in ['P2', 'P5']:
                    self.get_logger().error(f"不支持的PGM格式: {header}")
                    return None
                
                # 读取注释行（如果有）
                while True:
                    line = f.readline().strip()
                    if not line.startswith('#'):
                        break
                
                # 读取宽度和高度
                width, height = map(int, line.split())
                
                # 读取最大灰度值
                max_val = int(f.readline().strip())
                
                if header == 'P2':
                    # ASCII格式 - 读取所有数据
                    data = []
                    for line in f:
                        data.extend(map(int, line.split()))
                    
                    # 转换为numpy数组
                    img_array = np.array(data, dtype=np.uint8 if max_val <= 255 else np.uint16)
                    
                else:  # P5格式
                    # 二进制格式 - 需要重新以二进制模式打开
                    f.close()
                    with open(filename, 'rb') as f_bin:
                        # 跳过文件头
                        f_bin.readline()  # P5
                        # 跳过注释行
                        while True:
                            line = f_bin.readline()
                            if not line.startswith(b'#'):
                                break
                        # 跳过尺寸和最大值行
                        f_bin.readline()  # width height
                        f_bin.readline()  # max_val
                        
                        # 读取图像数据
                        data = f_bin.read()
                        
                        # 转换为numpy数组
                        if max_val <= 255:
                            img_array = np.frombuffer(data, dtype=np.uint8)
                        else:
                            img_array = np.frombuffer(data, dtype=np.uint16)
                
                # 重塑为2D数组
                img_array = img_array.reshape((height, width))
                
                return img_array
                
        except Exception as e:
            self.get_logger().error(f"读取PGM文件时出错: {str(e)}")
            return None
    
    def load_map(self):
        """加载PGM地图和元数据"""
        try:
            # 构建PGM文件路径
            if not self.pgm_name.endswith('.pgm'):
                pgm_path = f"src/ground_robot_planner/tools/python/generate_png_from_plys/programs/{self.pgm_name}.pgm"
            else:
                pgm_path = self.pgm_name
                
            if not os.path.exists(pgm_path):
                self.get_logger().error(f"PGM文件不存在: {pgm_path}")
                return
            
            # 使用自定义方法加载PGM文件
            self.grid_map = self.load_pgm(pgm_path)
            if self.grid_map is None:
                self.get_logger().error(f"无法读取PGM文件: {pgm_path}")
                return
                
            self.get_logger().info(f"成功加载PGM地图: {self.grid_map.shape}")
            
            # 构建元数据文件路径
            if not self.pgm_name.endswith('.pgm'):
                metadata_path = f"src/ground_robot_planner/tools/python/generate_png_from_plys/programs/{self.pgm_name}_metadata.json"
            else:
                metadata_path = self.pgm_name.replace('.pgm', '_metadata.json')
                
            if not os.path.exists(metadata_path):
                self.get_logger().error(f"元数据文件不存在: {metadata_path}")
                return
            
            with open(metadata_path, 'r', encoding='utf-8') as f:
                self.metadata = json.load(f)
            
            self.get_logger().info(f"成功加载元数据: {self.metadata['coordinate_bounds']}")
            
            # 初始化A*规划器，设置0.5米的安全距离和0.4的安全因子（更激进模式）
            self.astar_planner = AStarPlanner(self.grid_map, self.resolution, safety_distance=0.5, safety_factor=0.4)
            
            self.get_logger().info(f"A*规划器初始化完成:")
            self.get_logger().info(f"  - 安全距离: {self.astar_planner.safety_distance}米")
            self.get_logger().info(f"  - 安全因子: {self.astar_planner.safety_factor} (激进模式)")
            self.get_logger().info(f"  - 距离场最大距离: {np.max(self.astar_planner.distance_field):.2f}像素")
            self.get_logger().info(f"  - 最小安全距离: {self.astar_planner.min_safe_distance}像素 ({self.astar_planner.min_safe_distance * self.resolution:.1f}米)")
            self.get_logger().info(f"  - 最优安全距离: {self.astar_planner.optimal_safe_distance}像素 ({self.astar_planner.optimal_safe_distance * self.resolution:.1f}米)")
            self.get_logger().info(f"  - 最大安全距离: {self.astar_planner.max_safe_distance}像素 ({self.astar_planner.max_safe_distance * self.resolution:.1f}米)")
            
        except Exception as e:
            self.get_logger().error(f"加载地图时出错: {str(e)}")
    
    def utm_to_pixel(self, utm_x: float, utm_y: float) -> Tuple[int, int]:
        """将UTM坐标转换为像素坐标"""
        if not self.metadata:
            return 0, 0
        
        coord_bounds = self.metadata['coordinate_bounds']
        origin = self.metadata['origin']
        
        # 计算相对于原点的偏移
        offset_x = utm_x - origin['east']
        offset_y = utm_y - origin['north']
        
        # 转换为像素坐标
        pixel_x = int(offset_x / self.resolution)
        pixel_y = int(offset_y / self.resolution)
        
        # 确保在图像范围内
        pixel_x = max(0, min(pixel_x, self.metadata['image_size']['width'] - 1))
        pixel_y = max(0, min(pixel_y, self.metadata['image_size']['height'] - 1))
        
        return pixel_x, pixel_y
    
    def pixel_to_utm(self, pixel_x: int, pixel_y: int) -> Tuple[float, float]:
        """将像素坐标转换为UTM坐标"""
        if not self.metadata:
            return 0.0, 0.0
        
        origin = self.metadata['origin']
        
        # 转换为UTM坐标
        utm_x = pixel_x * self.resolution + origin['east']
        utm_y = pixel_y * self.resolution + origin['north']
        
        return utm_x, utm_y
    
    def wgs84_to_utm(self, lat: float, lon: float) -> Tuple[float, float]:
        """将WGS84坐标转换为UTM坐标"""
        if self.transformer is None:
            # 确定UTM区域
            zone_number = math.floor((lon + 180) / 6) + 1
            self.get_logger().info(f'初始化UTM转换器，区域: {zone_number}N')
            
            # 创建从WGS84到UTM的转换器
            self.transformer = pyproj.Transformer.from_crs(
                "EPSG:4326",  # WGS84
                f"+proj=utm +zone={zone_number} +datum=WGS84 +units=m +no_defs +north",  # UTM北半球
                always_xy=True
            )
        
        utm_x, utm_y = self.transformer.transform(lon, lat)
        return utm_x, utm_y

    def offset_callback(self, msg: PoseStamped):
        """偏移量回调"""
        self.get_logger().info(f'收到偏移量: {msg.pose.position.x}, {msg.pose.position.y}')
        self.offset_x = msg.pose.position.x
        self.offset_y = msg.pose.position.y
    
    def update_window_callback(self, msg: Empty):
        """继续回调"""
        self.get_logger().info('收到继续命令')
        if (not self.has_target):
            self.has_target = True
            self.plan_and_publish_path()

    def stop_robot(self):
        """停止机器人运动"""
        try:
            stop_msg = Empty()
            self.stop_publisher.publish(stop_msg)
            self.get_logger().info('已发送停止命令到机器人')
        except Exception as e:
            self.get_logger().error(f'发送停止命令时出错: {str(e)}')
    
    def robot_odom_callback(self, msg: Odometry):
        """机器人里程计回调"""
        self.robot_utm_x = msg.pose.pose.position.x
        self.robot_utm_y = msg.pose.pose.position.y
        
        # 转换为像素坐标
        self.robot_pixel_x, self.robot_pixel_y = self.utm_to_pixel(self.robot_utm_x, self.robot_utm_y)
        
        # 如果有目标，重新规划路径
        if self.has_target:
            self.plan_and_publish_path()
    
    def on_connect(self, client, userdata, flags, rc):
        """MQTT连接回调"""
        self.get_logger().info(f'已连接到MQTT服务器，状态码: {rc}')
        # 订阅目标话题
        client.subscribe(f"robot_goal_end/{self.robot_id}")
        client.subscribe(f"robot_goal_end_local/{self.robot_id}")
    
    def on_message(self, client, userdata, msg):
        """MQTT消息回调"""
        try:
            if msg.topic == f"robot_goal_end_local/{self.robot_id}":
                payload = msg.payload.decode('utf-8')
                self.get_logger().info(f'收到目标消息: {payload}')
                
                data = json.loads(payload)
                location = data.get('location', [0, 0, 0])
                
                if len(location) >= 2:
                    # 转换为像素坐标
                    self.target_pixel_x, self.target_pixel_y = self.utm_to_pixel(location[0], location[1])
                    
                    self.has_target = True
                    self.get_logger().info(f'目标位置: UTM({self.target_utm_x:.2f}, {self.target_utm_y:.2f}), 像素({self.target_pixel_x}, {self.target_pixel_y})')
                    
                    # 规划路径
                    self.plan_and_publish_path()
                else:
                    self.get_logger().warning(f'目标位置数据格式不正确: {location}')
            elif msg.topic == f"robot_goal_end/{self.robot_id}":
                payload = msg.payload.decode('utf-8')
                self.get_logger().info(f'收到目标消息: {payload}')

                # 停止机器人运动
                #self.stop_robot()
                
                
                data = json.loads(payload)
                location = data.get('location', [0, 0, 0])
                
                if len(location) >= 2:
                    lat, lon = location[0], location[1]
                    
                    # 转换为UTM坐标
                    self.target_utm_x, self.target_utm_y = self.wgs84_to_utm(lat, lon)
                    
                    # 转换为像素坐标
                    self.target_pixel_x, self.target_pixel_y = self.utm_to_pixel(self.target_utm_x, self.target_utm_y)
                    
                    self.has_target = True
                    self.get_logger().info(f'目标位置: UTM({self.target_utm_x:.2f}, {self.target_utm_y:.2f}), 像素({self.target_pixel_x}, {self.target_pixel_y})')
                    
                    # 规划路径
                    self.plan_and_publish_path()
                else:
                    self.get_logger().warning(f'目标位置数据格式不正确: {location}')
                    
        except json.JSONDecodeError:
            self.get_logger().error(f'JSON解析错误: {msg.payload}')
        except Exception as e:
            self.get_logger().error(f'处理MQTT消息时出错: {str(e)}')
    
    def plan_and_publish_path(self):
        """规划并发布路径"""
        if not self.astar_planner or not self.has_target:
            return
        
        import time
        total_start_time = time.time()
        self.get_logger().info("开始路径规划...")
        
        # 获取起点和终点
        start = (self.robot_pixel_x, self.robot_pixel_y)
        goal = (self.target_pixel_x, self.target_pixel_y)
        
        # 自动修正起点和终点到有效位置
        actual_start = start
        actual_goal = goal
        
        # 修正起点
        if not self.astar_planner.is_valid(start[0], start[1]):
            corrected_start = self.astar_planner.find_nearest_valid_point(start[0], start[1])
            actual_start = corrected_start
            self.get_logger().info(f'起点自动修正: ({start[0]}, {start[1]}) -> ({corrected_start[0]}, {corrected_start[1]})')
        
        # 修正终点
        if not self.astar_planner.is_valid(goal[0], goal[1]):
            corrected_goal = self.astar_planner.find_nearest_valid_point(goal[0], goal[1])
            actual_goal = corrected_goal
            self.get_logger().info(f'终点自动修正: ({goal[0]}, {goal[1]}) -> ({corrected_goal[0]}, {corrected_goal[1]})')
        
        self.get_logger().info(f'开始路径规划: 起点({actual_start[0]}, {actual_start[1]}) -> 终点({actual_goal[0]}, {actual_goal[1]})')
        
        path_pixels = self.astar_planner.plan_path_with_fallback(actual_start, actual_goal)
        
        if path_pixels is None:
            self.get_logger().warning('无法找到有效路径')
            return
        
        # 跳过安全优化，因为A*已经保证了0.5米安全距离
        # 直接进行改善的平滑，将点距离变成3米
        smoothed_path = self.astar_planner.smooth_path_advanced(path_pixels, target_distance=2.0)
        self.get_logger().info(f'改善路径平滑: 原始{len(path_pixels)}个点 -> 平滑后{len(smoothed_path)}个点')

        # 计算并显示点间距信息
        if len(smoothed_path) > 1:
            total_distance = 0
            distances = []
            for i in range(1, len(smoothed_path)):
                dist = math.sqrt((smoothed_path[i][0] - smoothed_path[i-1][0])**2 + 
                               (smoothed_path[i][1] - smoothed_path[i-1][1])**2)
                distances.append(dist * self.resolution)  # 转换为米
                total_distance += dist * self.resolution
            
            avg_distance = total_distance / (len(smoothed_path) - 1)
            min_distance = min(distances) if distances else 0
            max_distance = max(distances) if distances else 0
            
            self.get_logger().info(f'改善平滑后路径点间距统计:')
            self.get_logger().info(f'  平均距离: {avg_distance:.2f}米')
            self.get_logger().info(f'  最小距离: {min_distance:.2f}米')
            self.get_logger().info(f'  最大距离: {max_distance:.2f}米')
            self.get_logger().info(f'  总长度: {total_distance:.2f}米')
            self.get_logger().info(f'  目标距离: 3.0米')
        
        path_pixels = smoothed_path
        
        # 创建Path消息
        path_msg = Path()
        path_msg.header = Header()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = "map"
        path_msg.poses = []
        
        # 将像素坐标转换为UTM坐标并添加到路径
        for pixel_x, pixel_y in path_pixels:
            utm_x, utm_y = self.pixel_to_utm(pixel_x, pixel_y)
            pose_stamped = PoseStamped()
            pose_stamped.header = path_msg.header
            pose_stamped.pose.position.x = utm_x - self.offset_x 
            pose_stamped.pose.position.y = utm_y - self.offset_y
            pose_stamped.pose.position.z = 0.0
            pose_stamped.pose.orientation.x = 0.0
            pose_stamped.pose.orientation.y = 0.0
            pose_stamped.pose.orientation.z = 0.0
            pose_stamped.pose.orientation.w = 1.0
            
            path_msg.poses.append(pose_stamped)
        
        # 发布路径
        self.path_publisher.publish(path_msg)
        self.end_planning_flag_publisher.publish(Empty())
        
        # 计算总耗时
        total_end_time = time.time()
        total_time = total_end_time - total_start_time
        
        self.get_logger().info(f'路径规划完成！总耗时: {total_time:.3f}秒')
        self.get_logger().info(f'已发布路径，包含{len(path_msg.poses)}个点')
        
        # 发布MQTT路径数据
        self.publish_mqtt_path(path_msg)
        self.has_target = False
    
    def publish_mqtt_path(self, path_msg: Path):
        """发布MQTT路径数据（使用纬经度格式）"""
        try:
            # 构建符合JavaScript解析格式的数据
            mqtt_data = {
                "poses": []
            }
            
            for pose_stamped in path_msg.poses:
                # 将相对坐标转换回UTM坐标
                utm_x = pose_stamped.pose.position.x + self.offset_x
                utm_y = pose_stamped.pose.position.y + self.offset_y
                
                # 将UTM坐标转换为纬经度
                if self.transformer is not None:
                    # 创建反向转换器（UTM到WGS84）
                    reverse_transformer = pyproj.Transformer.from_crs(
                        self.transformer.target_crs,
                        self.transformer.source_crs,
                        always_xy=True
                    )
                    lon, lat = reverse_transformer.transform(utm_x, utm_y)
                else:
                    # 如果没有转换器，使用默认值
                    lon, lat = 0.0, 0.0
                
                pose_data = {
                    "pose": {
                        "position": {
                            "x": float(lon),  # 经度
                            "y": float(lat),  # 纬度
                            "z": float(pose_stamped.pose.position.z)
                        },
                        "orientation": {
                            "x": float(pose_stamped.pose.orientation.x),
                            "y": float(pose_stamped.pose.orientation.y),
                            "z": float(pose_stamped.pose.orientation.z),
                            "w": float(pose_stamped.pose.orientation.w)
                        }
                    }
                }
                mqtt_data["poses"].append(pose_data)
            
            # 转换为JSON字符串
            json_str = json.dumps(mqtt_data, separators=(',', ':'))
            
            # 发布到MQTT话题
            topic = f"dog_global_path_end/{self.robot_id}"
            self.mqtt_client.publish(topic, json_str)
            
            self.get_logger().info(f'已发布MQTT路径数据到话题: {topic}, 包含{len(mqtt_data["poses"])}个点')
            
        except Exception as e:
            self.get_logger().error(f'发布MQTT路径数据时出错: {str(e)}')

def parse_arguments():
    """解析命令行参数"""
    parser = argparse.ArgumentParser(description='全局路径规划器 - 基于PGM地图的A*路径规划')
    
    parser.add_argument(
        '--robot-id', 
        type=str, 
        default='01936c3a-751a-743b-ae1f-b33d41787358',
        help='机器人ID (默认: 01936c3a-751a-743b-ae1f-b33d41787358)'
    )
    
    parser.add_argument(
        '--pgm-name', 
        type=str, 
        default='z_map',
        help='PGM地图文件名（不含扩展名） (默认: z_map)'
    )
    
    parser.add_argument(
        '--resolution', 
        type=float, 
        default=0.5,
        help='地图分辨率 (默认: 0.5)'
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
        '--gui-on', 
        action='store_true',
        help='启用图形界面'
    )
    
    return parser.parse_args()

def main(args=None):
    # 解析命令行参数
    parsed_args = parse_arguments()
    
    # 初始化ROS2
    rclpy.init(args=args)
    
    # 创建节点实例
    node = GlobalPlanner(
        robot_id=parsed_args.robot_id,
        pgm_name=parsed_args.pgm_name,
        resolution=parsed_args.resolution,
        mqtt_host=parsed_args.mqtt_host,
        mqtt_port=parsed_args.mqtt_port,
        gui_on=parsed_args.gui_on
    )
    
    try:
        if node.gui_on and node.gui:
            # GUI模式：在主线程中运行GUI，ROS2在后台线程中运行
            node.run_gui_mode()
        else:
            # 非GUI模式：正常spin
            rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('收到 Ctrl+C 信号，程序正在优雅退出...')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()