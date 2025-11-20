import os
import sys
import math
import numpy as np
import cv2
from scipy.spatial import cKDTree
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
from PIL import Image, ImageTk
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
import matplotlib.patches as patches
import threading
import time

class PointCloudVisualizer:
    def __init__(self, root):
        self.root = root
        self.root.title("Point Cloud Visualizer")
        self.root.geometry("1600x900")
        
        # 数据存储
        self.ply_folder = ""
        self.z_map = None
        self.z_map_norm = None
        self.binary_map = None
        self.coords_bounds = None
        self.resolution = 0.5
        self.height_threshold = 15.5
        self.min_height_threshold = -10.0
        
        # 编辑模式
        self.edit_mode = False
        self.brush_size = 5
        self.brush_type = "add"  # "add" or "remove"
        
        # 二值化参数
        self.binary_min = 0
        self.binary_max = 255
        
        self.setup_ui()
        
    def setup_ui(self):
        # 主框架
        main_frame = ttk.Frame(self.root)
        main_frame.pack(fill=tk.BOTH, expand=True, padx=10, pady=10)
        
        # 左侧控制面板
        control_frame = ttk.LabelFrame(main_frame, text="Control Panel", width=450)
        control_frame.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 10))
        
        # 文件选择
        file_frame = ttk.LabelFrame(control_frame, text="File Selection")
        file_frame.pack(fill=tk.X, padx=5, pady=2)
        
        ttk.Button(file_frame, text="Select PLY Folder", command=self.select_ply_folder).pack(fill=tk.X, padx=5, pady=1)
        ttk.Button(file_frame, text="Import PNG Map", command=self.import_png_map).pack(fill=tk.X, padx=5, pady=1)
        self.folder_label = ttk.Label(file_frame, text="No folder selected", wraplength=430)
        self.folder_label.pack(padx=5, pady=1)
        
        # 参数设置
        param_frame = ttk.LabelFrame(control_frame, text="Parameters")
        param_frame.pack(fill=tk.X, padx=5, pady=1)
        
        ttk.Label(param_frame, text="Resolution (m):").pack(anchor=tk.W, padx=5)
        self.resolution_var = tk.DoubleVar(value=0.5)
        resolution_entry = ttk.Entry(param_frame, textvariable=self.resolution_var, width=10)
        resolution_entry.pack(anchor=tk.W, padx=5, pady=0)
        
        ttk.Label(param_frame, text="Min Height (m):").pack(anchor=tk.W, padx=5)
        self.min_height_threshold_var = tk.DoubleVar(value=-10.0)
        min_height_entry = ttk.Entry(param_frame, textvariable=self.min_height_threshold_var, width=10)
        min_height_entry.pack(anchor=tk.W, padx=5, pady=0)
        
        ttk.Label(param_frame, text="Max Height (m):").pack(anchor=tk.W, padx=5)
        self.height_threshold_var = tk.DoubleVar(value=15.5)
        height_entry = ttk.Entry(param_frame, textvariable=self.height_threshold_var, width=10)
        height_entry.pack(anchor=tk.W, padx=5, pady=0)
        
        # 生成按钮
        ttk.Button(control_frame, text="Generate Height Map", command=self.generate_height_map_threaded).pack(fill=tk.X, padx=5, pady=1)
        
        # 二值化设置
        binary_frame = ttk.LabelFrame(control_frame, text="Binary Settings")
        binary_frame.pack(fill=tk.X, padx=5, pady=1)
        
        ttk.Button(binary_frame, text="Generate Binary Map", command=self.generate_binary_map_threaded).pack(fill=tk.X, padx=5, pady=1)
        
        # 视图模式
        view_mode_frame = ttk.LabelFrame(control_frame, text="View Mode")
        view_mode_frame.pack(fill=tk.X, padx=5, pady=1)
        
        self.view_mode_var = tk.StringVar(value="height")
        ttk.Radiobutton(view_mode_frame, text="Height Map", variable=self.view_mode_var, value="height", command=self.switch_view).pack(anchor=tk.W, padx=5)
        ttk.Radiobutton(view_mode_frame, text="Binary Map", variable=self.view_mode_var, value="binary", command=self.switch_view).pack(anchor=tk.W, padx=5)
        ttk.Radiobutton(view_mode_frame, text="Overlay View", variable=self.view_mode_var, value="overlay", command=self.switch_view).pack(anchor=tk.W, padx=5)
        
        # 叠加视图透明度控制
        self.overlay_alpha_var = tk.DoubleVar(value=0.3)
        ttk.Label(view_mode_frame, text="Height Map Transparency:").pack(anchor=tk.W, padx=5)
        alpha_scale = ttk.Scale(view_mode_frame, from_=0.0, to=1.0, variable=self.overlay_alpha_var, orient=tk.HORIZONTAL, command=lambda x: self.update_overlay_view())
        alpha_scale.pack(fill=tk.X, padx=5, pady=0)
        
        # 视图控制
        view_frame = ttk.LabelFrame(control_frame, text="View Control")
        view_frame.pack(fill=tk.X, padx=5, pady=1)
        
        zoom_buttons_frame = ttk.Frame(view_frame)
        zoom_buttons_frame.pack(fill=tk.X, padx=5, pady=1)
        
        ttk.Button(zoom_buttons_frame, text="Zoom In", command=self.zoom_in).pack(side=tk.LEFT, padx=2)
        ttk.Button(zoom_buttons_frame, text="Zoom Out", command=self.zoom_out).pack(side=tk.LEFT, padx=2)
        ttk.Button(zoom_buttons_frame, text="Reset", command=self.reset_zoom).pack(side=tk.LEFT, padx=2)
        
        ttk.Label(view_frame, text="Mouse: Wheel=Zoom, Right=Pan, Left=Edit").pack(anchor=tk.W, padx=5, pady=0)
        ttk.Label(view_frame, text="Keys: Ctrl++/-/0").pack(anchor=tk.W, padx=5, pady=0)
        ttk.Label(view_frame, text="Edit: Click or drag on image").pack(anchor=tk.W, padx=5, pady=0)
        ttk.Label(view_frame, text="Coordinate System: X=East, Y=North").pack(anchor=tk.W, padx=5, pady=0)
        
        # 编辑工具
        edit_frame = ttk.LabelFrame(control_frame, text="Edit Tools")
        edit_frame.pack(fill=tk.X, padx=5, pady=1)
        
        self.edit_mode_var = tk.BooleanVar()
        edit_check = ttk.Checkbutton(edit_frame, text="Enable Edit Mode", variable=self.edit_mode_var, command=self.toggle_edit_mode)
        edit_check.pack(anchor=tk.W, padx=5, pady=0)
        
        ttk.Label(edit_frame, text="Brush Size:").pack(anchor=tk.W, padx=5)
        self.brush_size_var = tk.IntVar(value=5)
        brush_scale = ttk.Scale(edit_frame, from_=1, to=20, variable=self.brush_size_var, orient=tk.HORIZONTAL)
        brush_scale.pack(fill=tk.X, padx=5, pady=0)
        
        brush_frame = ttk.Frame(edit_frame)
        brush_frame.pack(fill=tk.X, padx=5, pady=0)
        
        self.brush_type_var = tk.StringVar(value="add")
        ttk.Radiobutton(brush_frame, text="Add", variable=self.brush_type_var, value="add").pack(side=tk.LEFT)
        ttk.Radiobutton(brush_frame, text="Remove", variable=self.brush_type_var, value="remove").pack(side=tk.LEFT)
        
        # 导出
        export_frame = ttk.LabelFrame(control_frame, text="Export")
        export_frame.pack(fill=tk.X, padx=5, pady=1)
        
        ttk.Button(export_frame, text="Export Binary Map", command=self.export_binary_map).pack(fill=tk.X, padx=5, pady=1)
        
        # 状态显示
        status_frame = ttk.LabelFrame(control_frame, text="Status")
        status_frame.pack(fill=tk.X, padx=5, pady=1)
        
        self.status_label = ttk.Label(status_frame, text="Ready", wraplength=430)
        self.status_label.pack(padx=5, pady=1)
        
        self.progress_bar = ttk.Progressbar(status_frame, mode='indeterminate')
        self.progress_bar.pack(fill=tk.X, padx=5, pady=1)
        
        # 右侧显示区域
        display_frame = ttk.LabelFrame(main_frame, text="Image Display")
        display_frame.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)
        
        # 创建matplotlib图形
        self.fig = Figure(figsize=(12, 8))
        self.ax = self.fig.add_subplot(111)
        self.ax2 = None  # 对比视图的第二个子图
        self.canvas = FigureCanvasTkAgg(self.fig, display_frame)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        
        # 绑定鼠标事件
        self.canvas.mpl_connect('button_press_event', self.on_mouse_click)
        self.canvas.mpl_connect('scroll_event', self.on_scroll)
        self.canvas.mpl_connect('button_press_event', self.on_mouse_press)
        self.canvas.mpl_connect('button_release_event', self.on_mouse_release)
        self.canvas.mpl_connect('motion_notify_event', self.on_mouse_move)
        
        # 添加键盘快捷键
        self.root.bind('<Control-plus>', self.zoom_in)
        self.root.bind('<Control-minus>', self.zoom_out)
        self.root.bind('<Control-0>', self.reset_zoom)
        
        # 平移状态
        self.panning = False
        self.pan_start = None
        
        # 编辑拖拽状态
        self.drawing = False
        self.last_draw_pos = None
        
    def update_status(self, message):
        """更新状态信息"""
        self.status_label.config(text=message)
        self.root.update()
    
    def start_progress(self):
        """开始进度条"""
        self.progress_bar.start(10)
        self.root.update()
    
    def stop_progress(self):
        """停止进度条"""
        self.progress_bar.stop()
        self.root.update()
    
    def select_ply_folder(self):
        folder = filedialog.askdirectory(title="选择PLY文件文件夹")
        if folder:
            self.ply_folder = folder
            self.folder_label.config(text=f"Selected: {os.path.basename(folder)}")
    
    def import_png_map(self):
        """导入已存在的PNG地图文件"""
        file_path = filedialog.askopenfilename(
            title="选择PNG地图文件",
            filetypes=[("PNG files", "*.png"), ("PGM files", "*.pgm"), ("All files", "*.*")]
        )
        
        if file_path:
            try:
                # 读取图像
                if file_path.lower().endswith('.pgm'):
                    # 读取PGM文件
                    with open(file_path, 'r') as f:
                        # 跳过头部信息
                        line = f.readline().strip()
                        if line != 'P2':
                            raise ValueError("不支持的PGM格式")
                        
                        # 读取尺寸
                        while True:
                            line = f.readline().strip()
                            if not line.startswith('#'):
                                break
                        width, height = map(int, line.split())
                        
                        # 读取最大灰度值
                        while True:
                            line = f.readline().strip()
                            if not line.startswith('#'):
                                break
                        max_val = int(line)
                        
                        # 读取像素数据
                        pixels = []
                        for line in f:
                            pixels.extend(map(int, line.split()))
                        
                        # 转换为numpy数组
                        binary_map = np.array(pixels).reshape((height, width)).astype(np.uint8)
                else:
                    # 读取PNG文件
                    binary_map = cv2.imread(file_path, cv2.IMREAD_GRAYSCALE)
                    if binary_map is None:
                        raise ValueError("无法读取PNG文件")
                
                # 设置为二值图
                self.binary_map = binary_map
                
                # 创建虚拟的高度图用于显示
                self.z_map_norm = binary_map.copy()
                
                # 设置默认的坐标边界（用户可以在导出时手动设置）
                self.coords_bounds = (0, binary_map.shape[1] * 0.5, 0, binary_map.shape[0] * 0.5)
                self.resolution = 0.5
                
                # 显示图像
                self.display_single_image(self.binary_map, "Imported Binary Map")
                
                # 更新状态
                self.update_status(f"成功导入PNG地图: {os.path.basename(file_path)}")
                self.folder_label.config(text=f"Imported: {os.path.basename(file_path)}")
                
                messagebox.showinfo("成功", f"成功导入PNG地图文件!\n尺寸: {binary_map.shape[1]} x {binary_map.shape[0]}")
                
            except Exception as e:
                messagebox.showerror("错误", f"导入PNG文件失败: {str(e)}")
                self.update_status(f"导入失败: {str(e)}")
            
    def get_ply_bounds(self, ply_folder):
        min_east, max_east = float('inf'), float('-inf')
        min_north, max_north = float('inf'), float('-inf')
        min_z, max_z = float('inf'), float('-inf')
        ply_files = [f for f in os.listdir(ply_folder) if f.endswith('.ply')]
        if not ply_files:
            messagebox.showerror("Error", "No PLY files found")
            return None

        for ply_file in ply_files:
            ply_path = os.path.join(ply_folder, ply_file)
            with open(ply_path, 'r') as f:
                header = True
                vertex_count = 0
                while header:
                    line = f.readline()
                    if line.startswith('element vertex'):
                        vertex_count = int(line.strip().split()[-1])
                    if line.strip() == 'end_header':
                        header = False
                # 读取点云数据
                coords = []
                for _ in range(vertex_count):
                    line = f.readline()
                    if not line:
                        break
                    parts = line.strip().split()
                    if len(parts) < 3:
                        continue
                    x, y, z = map(float, parts[:3])
                    coords.append([x, y, z])
                if not coords:
                    continue
                coords = np.array(coords)
                min_east = min(min_east, np.min(coords[:, 0]))
                max_east = max(max_east, np.max(coords[:, 0]))
                min_north = min(min_north, np.min(coords[:, 1]))
                max_north = max(max_north, np.max(coords[:, 1]))
                min_z = min(min_z, np.min(coords[:, 2]))
                max_z = max(max_z, np.max(coords[:, 2]))

        print(f"East范围: {min_east:.3f} ~ {max_east:.3f}，距离: {max_east - min_east:.3f} 米")
        print(f"North范围: {min_north:.3f} ~ {max_north:.3f}，距离: {max_north - min_north:.3f} 米")
        print(f"高度范围: {min_z:.3f} ~ {max_z:.3f}，距离: {max_z - min_z:.3f} 米")
        return min_east, max_east, min_north, max_north, min_z, max_z
    
    def generate_height_map_threaded(self):
        """线程化的高度图生成"""
        if not self.ply_folder:
            messagebox.showerror("Error", "Please select PLY folder first")
            return
        
        # 禁用按钮
        for widget in self.root.winfo_children():
            if isinstance(widget, ttk.Button):
                widget.config(state='disabled')
        
        # 开始进度显示
        self.start_progress()
        self.update_status("Starting height map generation...")
        
        # 在新线程中运行
        thread = threading.Thread(target=self.generate_height_map)
        thread.daemon = True
        thread.start()
    
    def generate_height_map(self):
        try:
            self.update_status("Reading PLY files...")
            self.resolution = self.resolution_var.get()
            self.height_threshold = self.height_threshold_var.get()
            self.min_height_threshold = self.min_height_threshold_var.get()
            
            # 获取边界
            bounds = self.get_ply_bounds(self.ply_folder)
            if bounds is None:
                return
            min_east, max_east, min_north, max_north, min_z, max_z = bounds
            
            # 读取点云数据
            all_coords = []
            ply_files = [f for f in os.listdir(self.ply_folder) if f.endswith('.ply')]
            
            self.update_status(f"Processing {len(ply_files)} PLY files...")
            
            for i, ply_file in enumerate(ply_files):
                self.update_status(f"Reading file {i+1}/{len(ply_files)}: {ply_file}")
                ply_path = os.path.join(self.ply_folder, ply_file)
                with open(ply_path, 'r') as f:
                    header = True
                    vertex_count = 0
                    while header:
                        line = f.readline()
                        if line.startswith('element vertex'):
                            vertex_count = int(line.strip().split()[-1])
                        if line.strip() == 'end_header':
                            header = False
                    for _ in range(vertex_count):
                        line = f.readline()
                        if not line:
                            break
                        parts = line.strip().split()
                        if len(parts) < 3:
                            continue
                        x, y, z = map(float, parts[:3])
                        # 只保留在高度范围内的点
                        if self.min_height_threshold <= z <= self.height_threshold:
                            all_coords.append([x, y, z])
            
            if not all_coords:
                messagebox.showerror("Error", "No point cloud data read")
                return
            
            all_coords = np.array(all_coords)
            
            # 生成网格
            self.update_status("Generating grid...")
            # x_size 对应 East 方向（图像宽度），y_size 对应 North 方向（图像高度）
            x_size = int(math.ceil((max_east - min_east) / self.resolution)) + 1
            y_size = int(math.ceil((max_north - min_north) / self.resolution)) + 1
            
            z_map = np.full((y_size, x_size), np.nan)
            grid_z_values = [[[] for _ in range(x_size)] for _ in range(y_size)]
            
            self.update_status("Processing point cloud data...")
            for i, (east, north, z) in enumerate(all_coords):
                if i % 10000 == 0:  # 每处理10000个点更新一次状态
                    self.update_status(f"Processing points: {i}/{len(all_coords)}")
                # 将 East 坐标映射到 x 轴（图像列），North 坐标映射到 y 轴（图像行）
                xi = int((east - min_east) // self.resolution)
                yi = int((north - min_north) // self.resolution)
                if 0 <= xi < x_size and 0 <= yi < y_size:
                    grid_z_values[yi][xi].append(z)
            
            for yi in range(y_size):
                for xi in range(x_size):
                    if grid_z_values[yi][xi]:
                        z_map[yi, xi] = np.median(grid_z_values[yi][xi])
                    else:
                        z_map[yi, xi] = np.nan
            
            # 标准化
            self.update_status("Normalizing data...")
            z_map_norm = z_map.copy()
            valid_mask = ~np.isnan(z_map_norm)
            if np.any(valid_mask):
                z_min = np.nanmin(z_map_norm)
                z_max = np.nanmax(z_map_norm)
                if z_max > z_min:
                    z_map_norm[valid_mask] = (z_map_norm[valid_mask] - z_min) / (z_max - z_min) * 255
                else:
                    z_map_norm[valid_mask] = 0
                z_map_norm[~valid_mask] = 0
            else:
                z_map_norm[:, :] = 0
            
            # 保持东北天坐标系：x轴向右（向东），y轴向上（向北）
            # 不需要翻转，因为网格生成时已经正确映射了坐标
            
            self.z_map = z_map
            self.z_map_norm = z_map_norm.astype(np.uint8)
            self.coords_bounds = (min_east, max_east, min_north, max_north)
            
            # 显示图像
            self.update_status("Displaying result...")
            self.display_single_image(self.z_map_norm, "Height Map")
            
            # 完成处理
            self.update_status(f"Height map generation completed! (ENU coordinate system, Height range: {self.min_height_threshold:.1f}m to {self.height_threshold:.1f}m)")
            self.stop_progress()
            
            # 重新启用按钮
            self.root.after(0, self.enable_buttons)
            self.root.after(0, lambda: messagebox.showinfo("Success", f"Height map generated successfully!\nHeight range: {self.min_height_threshold:.1f}m to {self.height_threshold:.1f}m"))
            
        except Exception as e:
            self.update_status(f"Error: {str(e)}")
            self.stop_progress()
            self.root.after(0, self.enable_buttons)
            self.root.after(0, lambda: messagebox.showerror("Error", f"Error generating height map: {str(e)}"))
    
    def enable_buttons(self):
        """重新启用所有按钮"""
        for widget in self.root.winfo_children():
            if isinstance(widget, ttk.Button):
                widget.config(state='normal')
    
    def generate_binary_map_threaded(self):
        """线程化的二值图生成"""
        if self.z_map_norm is None:
            messagebox.showerror("Error", "Please generate height map first")
            return
        
        # 禁用按钮
        for widget in self.root.winfo_children():
            if isinstance(widget, ttk.Button):
                widget.config(state='disabled')
        
        # 开始进度显示
        self.start_progress()
        self.update_status("Generating binary map...")
        
        # 在新线程中运行
        thread = threading.Thread(target=self.generate_binary_map)
        thread.daemon = True
        thread.start()
    
    def generate_binary_map(self):
        try:
            # 简化的二值化：有数值的地方为255，没数值的地方为0
            binary_map = np.zeros_like(self.z_map_norm, dtype=np.uint8)
            mask = self.z_map_norm > 0  # 有数值的地方
            binary_map[mask] = 255
            
            self.binary_map = binary_map
            
            # 根据当前视图模式显示
            self.switch_view()
            
            # 完成处理
            self.update_status("Binary map generation completed!")
            self.stop_progress()
            
            # 重新启用按钮
            self.root.after(0, self.enable_buttons)
            self.root.after(0, lambda: messagebox.showinfo("Success", "Binary map generated successfully!"))
            
        except Exception as e:
            self.update_status(f"Error: {str(e)}")
            self.stop_progress()
            self.root.after(0, self.enable_buttons)
            self.root.after(0, lambda: messagebox.showerror("Error", f"Error generating binary map: {str(e)}"))
    
    def switch_view(self):
        """切换视图模式"""
        if self.z_map_norm is None:
            return
            
        view_mode = self.view_mode_var.get()
        
        if view_mode == "height":
            self.display_single_image(self.z_map_norm, "Height Map")
        elif view_mode == "binary":
            if self.binary_map is not None:
                self.display_single_image(self.binary_map, "Binary Map")
            else:
                messagebox.showwarning("Warning", "Please generate binary map first")
        elif view_mode == "overlay":
            if self.binary_map is not None:
                self.display_overlay_view()
            else:
                messagebox.showwarning("Warning", "Please generate binary map first")
    
    def display_single_image(self, image, title):
        """显示单张图像"""
        # 保存当前视图状态
        if hasattr(self, 'ax') and self.ax is not None:
            try:
                xlim = self.ax.get_xlim()
                ylim = self.ax.get_ylim()
                save_limits = True
            except:
                save_limits = False
        else:
            save_limits = False
        
        self.fig.clear()
        self.ax = self.fig.add_subplot(111)
        # 使用 origin='lower' 确保 y 轴向上增长（向北），x 轴向右增长（向东）
        self.ax.imshow(image, cmap='gray', origin='lower')
        self.ax.set_title(title)
        self.ax.set_xlabel('East (X)')
        self.ax.set_ylabel('North (Y)')
        
        # 恢复视图状态
        if save_limits:
            self.ax.set_xlim(xlim)
            self.ax.set_ylim(ylim)
        
        self.canvas.draw()
    
    def display_overlay_view(self):
        """显示叠加视图"""
        # 保存当前视图状态
        if hasattr(self, 'ax') and self.ax is not None:
            try:
                xlim = self.ax.get_xlim()
                ylim = self.ax.get_ylim()
                save_limits = True
            except:
                save_limits = False
        else:
            save_limits = False
        
        self.fig.clear()
        
        # 创建单个子图用于叠加显示
        self.ax = self.fig.add_subplot(111)
        self.ax2 = None  # 叠加视图不需要第二个轴
        
        # 首先显示二值图作为背景
        self.ax.imshow(self.binary_map, cmap='gray', origin='lower')
        
        # 然后叠加高度图，使用透明度
        alpha = self.overlay_alpha_var.get()
        self.ax.imshow(self.z_map_norm, cmap='viridis', origin='lower', alpha=alpha)
        
        self.ax.set_title("Overlay View (Binary + Height Map)")
        self.ax.set_xlabel('East (X)')
        self.ax.set_ylabel('North (Y)')
        
        # 恢复视图状态
        if save_limits:
            self.ax.set_xlim(xlim)
            self.ax.set_ylim(ylim)
        
        self.fig.tight_layout()
        self.canvas.draw()
    
    def update_overlay_view(self, value=None):
        """更新叠加视图的透明度"""
        if self.view_mode_var.get() == "overlay" and self.binary_map is not None:
            self.display_overlay_view()
    

    
    def toggle_edit_mode(self):
        self.edit_mode = self.edit_mode_var.get()
        if self.edit_mode:
            messagebox.showinfo("Edit Mode", "Edit mode enabled. Click on image to add/remove areas.")
    
    def on_mouse_click(self, event):
        if not self.edit_mode or self.binary_map is None:
            return
            
        # 检查是否在轴上点击
        if event.inaxes != self.ax:
            return
            
        # 只有左键点击才进行编辑
        if event.button == 1:  # 左键
            x, y = int(event.xdata), int(event.ydata)
            if 0 <= x < self.binary_map.shape[1] and 0 <= y < self.binary_map.shape[0]:
                self.apply_brush(x, y)
                # 开始拖拽编辑
                self.drawing = True
                self.last_draw_pos = (x, y)
    
    def on_mouse_press(self, event):
        """鼠标按下事件"""
        if event.inaxes != self.ax:
            return
            
        # 右键按下开始平移
        if event.button == 3:  # 右键
            self.panning = True
            self.pan_start = (event.xdata, event.ydata)
            self.pan_ax = event.inaxes  # 记录平移起始位置
    
    def on_mouse_release(self, event):
        """鼠标释放事件"""
        self.panning = False
        self.pan_start = None
        self.pan_ax = None
        
        # 停止拖拽编辑
        self.drawing = False
        self.last_draw_pos = None
    
    def on_mouse_move(self, event):
        """鼠标移动事件"""
        # 处理拖拽编辑
        if self.drawing and self.edit_mode and event.inaxes == self.ax:
            x, y = int(event.xdata), int(event.ydata)
            if 0 <= x < self.binary_map.shape[1] and 0 <= y < self.binary_map.shape[0]:
                if self.last_draw_pos is not None:
                    # 在两点之间绘制连续线条
                    self.draw_line(self.last_draw_pos[0], self.last_draw_pos[1], x, y)
                self.last_draw_pos = (x, y)
        
        # 处理平移
        if not self.panning or event.inaxes != self.ax:
            return
            
        if self.pan_start is None:
            return
            
        # 计算移动距离
        dx = event.xdata - self.pan_start[0]
        dy = event.ydata - self.pan_start[1]
        
        # 更新视图边界
        cur_xlim = self.ax.get_xlim()
        cur_ylim = self.ax.get_ylim()
        
        self.ax.set_xlim(cur_xlim[0] - dx, cur_xlim[1] - dx)
        self.ax.set_ylim(cur_ylim[0] - dy, cur_ylim[1] - dy)
        
        # 叠加视图不需要同步其他轴
        
        # 更新起始点
        self.pan_start = (event.xdata, event.ydata)
        
        self.canvas.draw()
    
    def on_scroll(self, event):
        """鼠标滚轮缩放"""
        if event.inaxes != self.ax:
            return
            
        # 获取当前缩放级别
        cur_xlim = self.ax.get_xlim()
        cur_ylim = self.ax.get_ylim()
        
        # 设置缩放因子
        base_scale = 1.1
        if event.button == 'up':
            scale_factor = 1 / base_scale
        else:
            scale_factor = base_scale
            
        # 计算新的边界
        new_width = (cur_xlim[1] - cur_xlim[0]) * scale_factor
        new_height = (cur_ylim[1] - cur_ylim[0]) * scale_factor
        
        # 以鼠标位置为中心进行缩放
        relx = (cur_xlim[1] - event.xdata) / (cur_xlim[1] - cur_xlim[0])
        rely = (cur_ylim[1] - event.ydata) / (cur_ylim[1] - cur_ylim[0])
        
        new_xlim = [event.xdata - new_width * (1 - relx), event.xdata + new_width * relx]
        new_ylim = [event.ydata - new_height * (1 - rely), event.ydata + new_height * rely]
        
        # 更新轴的缩放
        self.ax.set_xlim(new_xlim)
        self.ax.set_ylim(new_ylim)
        
        # 叠加视图不需要同步其他轴
        
        self.canvas.draw()
    
    def zoom_in(self, event=None):
        """放大"""
        cur_xlim = self.ax.get_xlim()
        cur_ylim = self.ax.get_ylim()
        
        # 以图像中心为缩放中心
        center_x = (cur_xlim[0] + cur_xlim[1]) / 2
        center_y = (cur_ylim[0] + cur_ylim[1]) / 2
        
        new_width = (cur_xlim[1] - cur_xlim[0]) * 0.8
        new_height = (cur_ylim[1] - cur_ylim[0]) * 0.8
        
        new_xlim = [center_x - new_width/2, center_x + new_width/2]
        new_ylim = [center_y - new_height/2, center_y + new_height/2]
        
        self.ax.set_xlim(new_xlim)
        self.ax.set_ylim(new_ylim)
        
        # 叠加视图不需要同步其他轴
        
        self.canvas.draw()
    
    def zoom_out(self, event=None):
        """缩小"""
        cur_xlim = self.ax.get_xlim()
        cur_ylim = self.ax.get_ylim()
        
        # 以图像中心为缩放中心
        center_x = (cur_xlim[0] + cur_xlim[1]) / 2
        center_y = (cur_ylim[0] + cur_ylim[1]) / 2
        
        new_width = (cur_xlim[1] - cur_xlim[0]) * 1.25
        new_height = (cur_ylim[1] - cur_ylim[0]) * 1.25
        
        new_xlim = [center_x - new_width/2, center_x + new_width/2]
        new_ylim = [center_y - new_height/2, center_y + new_height/2]
        
        self.ax.set_xlim(new_xlim)
        self.ax.set_ylim(new_ylim)
        
        # 叠加视图不需要同步其他轴
        
        self.canvas.draw()
    
    def reset_zoom(self, event=None):
        """重置缩放"""
        if self.z_map_norm is not None:
            new_xlim = (0, self.z_map_norm.shape[1])
            new_ylim = (0, self.z_map_norm.shape[0])
            
            self.ax.set_xlim(new_xlim)
            self.ax.set_ylim(new_ylim)
            
            # 叠加视图不需要同步其他轴
            
            self.canvas.draw()
    
    def apply_brush(self, x, y):
        brush_size = self.brush_size_var.get()
        brush_type = self.brush_type_var.get()
        
        # 创建圆形画笔
        y_indices, x_indices = np.ogrid[:self.binary_map.shape[0], :self.binary_map.shape[1]]
        mask = (x_indices - x)**2 + (y_indices - y)**2 <= brush_size**2
        
        if brush_type == "add":
            self.binary_map[mask] = 255
        else:  # remove
            self.binary_map[mask] = 0
        
        # 更新显示
        if self.view_mode_var.get() == "overlay":
            self.update_overlay_view()
        else:
            self.display_single_image(self.binary_map, "Binary Map (Edited)")
    
    def draw_line(self, x1, y1, x2, y2):
        """在两点之间绘制连续线条"""
        brush_size = self.brush_size_var.get()
        brush_type = self.brush_type_var.get()
        
        # 使用Bresenham算法绘制直线
        points = self.get_line_points(x1, y1, x2, y2)
        
        for x, y in points:
            if 0 <= x < self.binary_map.shape[1] and 0 <= y < self.binary_map.shape[0]:
                # 创建圆形画笔
                y_indices, x_indices = np.ogrid[:self.binary_map.shape[0], :self.binary_map.shape[1]]
                mask = (x_indices - x)**2 + (y_indices - y)**2 <= brush_size**2
                
                if brush_type == "add":
                    self.binary_map[mask] = 255
                else:  # remove
                    self.binary_map[mask] = 0
        
        # 更新显示
        if self.view_mode_var.get() == "overlay":
            self.update_overlay_view()
        else:
            self.display_single_image(self.binary_map, "Binary Map (Edited)")
    
    def get_line_points(self, x1, y1, x2, y2):
        """使用Bresenham算法获取直线上的所有点"""
        points = []
        dx = abs(x2 - x1)
        dy = abs(y2 - y1)
        
        if dx > dy:
            # 水平线
            if x1 > x2:
                x1, x2 = x2, x1
                y1, y2 = y2, y1
            
            y = y1
            y_step = 1 if y2 > y1 else -1
            error = dx / 2
            
            for x in range(x1, x2 + 1):
                points.append((x, y))
                error -= dy
                if error < 0:
                    y += y_step
                    error += dx
        else:
            # 垂直线
            if y1 > y2:
                x1, x2 = x2, x1
                y1, y2 = y2, y1
            
            x = x1
            x_step = 1 if x2 > x1 else -1
            error = dy / 2
            
            for y in range(y1, y2 + 1):
                points.append((x, y))
                error -= dx
                if error < 0:
                    x += x_step
                    error += dy
        
        return points
    
    def update_overlay_view(self):
        """更新叠加视图（保持缩放状态）"""
        # 保存当前缩放状态
        if hasattr(self, 'ax') and self.ax is not None:
            try:
                xlim = self.ax.get_xlim()
                ylim = self.ax.get_ylim()
                save_limits = True
            except:
                save_limits = False
        else:
            save_limits = False
        
        # 重新显示图像
        self.ax.clear()
        
        # 首先显示二值图作为背景
        self.ax.imshow(self.binary_map, cmap='gray', origin='lower')
        
        # 然后叠加高度图，使用透明度
        alpha = self.overlay_alpha_var.get()
        self.ax.imshow(self.z_map_norm, cmap='viridis', origin='lower', alpha=alpha)
        
        self.ax.set_title("Overlay View (Binary + Height Map)")
        self.ax.set_xlabel('East (X)')
        self.ax.set_ylabel('North (Y)')
        
        # 恢复缩放状态
        if save_limits:
            self.ax.set_xlim(xlim)
            self.ax.set_ylim(ylim)
        
        self.canvas.draw()
    

    
    def export_binary_map(self):
        if self.binary_map is None:
            messagebox.showerror("Error", "Please generate binary map first")
            return
            
        # 选择保存路径
        file_path = filedialog.asksaveasfilename(
            defaultextension=".png",
            filetypes=[("PNG files", "*.png"), ("All files", "*.*")]
        )
        
        if file_path:
            try:
                # 由于显示时使用了origin='lower'，图像已经是正确的东北天坐标系
                # x轴向右（向东），y轴向上（向北）
                # 直接导出，不需要翻转
                export_image = self.binary_map.copy()
                
                # 导出PNG文件
                cv2.imwrite(file_path, export_image)
                
                # 同时导出PGM文件
                pgm_file_path = file_path.replace('.png', '.pgm')
                with open(pgm_file_path, 'w') as f:
                    # PGM文件头
                    f.write("P2\n")  # PGM ASCII格式
                    f.write(f"{export_image.shape[1]} {export_image.shape[0]}\n")  # 宽度 高度
                    f.write("255\n")  # 最大灰度值
                    
                    # 写入图像数据
                    for row in export_image:
                        for pixel in row:
                            f.write(f"{pixel} ")
                        f.write("\n")
                
                # 导出坐标信息
                if self.coords_bounds is not None:
                    min_east, max_east, min_north, max_north = self.coords_bounds
                    resolution = self.resolution
                    
                    # 计算原点坐标
                    origin_x = min_east
                    origin_y = min_north
                    
                    # 创建坐标信息文件
                    coord_file_path = file_path.replace('.png', '_coordinates.txt')
                    with open(coord_file_path, 'w') as f:
                        f.write(f"# Binary Map Coordinate Information\n")
                        f.write(f"# Generated by Point Cloud Visualizer\n")
                        f.write(f"# Coordinate System: ENU (East-North-Up)\n\n")
                        f.write(f"# Image file: {os.path.basename(file_path)}\n")
                        f.write(f"# Resolution: {resolution} meters\n")
                        f.write(f"# Image size: {self.binary_map.shape[1]} x {self.binary_map.shape[0]} pixels\n")
                        f.write(f"# Image coordinate system: X-axis = East, Y-axis = North\n\n")
                        f.write(f"# Coordinate bounds:\n")
                        f.write(f"# East: {min_east:.6f} to {max_east:.6f}\n")
                        f.write(f"# North: {min_north:.6f} to {max_north:.6f}\n\n")
                        f.write(f"# Origin coordinates:\n")
                        f.write(f"origin_x = {origin_x:.6f}  # East coordinate of image origin\n")
                        f.write(f"origin_y = {origin_y:.6f}  # North coordinate of image origin\n\n")
                        f.write(f"# Coordinate conversion (ENU system):\n")
                        f.write(f"# For pixel (x, y) in the image:\n")
                        f.write(f"# real_east = x * {resolution} + {origin_x:.6f}\n")
                        f.write(f"# real_north = y * {resolution} + {origin_y:.6f}\n\n")
                        f.write(f"# Example:\n")
                        f.write(f"# Pixel (100, 200) corresponds to:\n")
                        f.write(f"# real_east = 100 * {resolution} + {origin_x:.6f} = {100 * resolution + origin_x:.6f}\n")
                        f.write(f"# real_north = 200 * {resolution} + {origin_y:.6f} = {200 * resolution + origin_y:.6f}\n")
                    
                    # 同时创建JSON元数据文件
                    metadata = {
                        "image_file": os.path.basename(file_path),
                        "coordinate_system": "ENU (East-North-Up)",
                        "resolution": resolution,
                        "image_size": {
                            "width": self.binary_map.shape[1],
                            "height": self.binary_map.shape[0]
                        },
                        "coordinate_bounds": {
                            "east": {"min": min_east, "max": max_east},
                            "north": {"min": min_north, "max": max_north}
                        },
                        "origin": {
                            "east": origin_x,
                            "north": origin_y
                        },
                        "coordinate_conversion": {
                            "formula": f"real_east = pixel_x * {resolution} + {origin_x:.6f}, real_north = pixel_y * {resolution} + {origin_y:.6f}",
                            "resolution": resolution,
                            "origin_east": origin_x,
                            "origin_north": origin_y
                        },
                        "generated_by": "Point Cloud Visualizer",
                        "timestamp": time.strftime("%Y-%m-%d %H:%M:%S")
                    }
                    
                    # 保存JSON文件
                    json_file_path = file_path.replace('.png', '_metadata.json')
                    import json
                    with open(json_file_path, 'w', encoding='utf-8') as f:
                        json.dump(metadata, f, indent=2, ensure_ascii=False)
                    
                    messagebox.showinfo("Success", f"PNG map exported to: {file_path}\nPGM map exported to: {pgm_file_path}\nCoordinate info saved to: {coord_file_path}\nJSON metadata saved to: {json_file_path}")
                else:
                    messagebox.showinfo("Success", f"Binary map exported to: {file_path}")
                    
            except Exception as e:
                messagebox.showerror("Error", f"Export failed: {str(e)}")
    

    


def main():
    root = tk.Tk()
    app = PointCloudVisualizer(root)
    root.mainloop()

if __name__ == "__main__":
    main()
