import numpy as np
from plyfile import PlyData
import cv2

def create_pgm_from_ply(ply_file, output_file, height_threshold, resolution=0.1):
    """
    从PLY点云文件创建PGM格式地图
    
    参数:
        ply_file: 输入PLY文件路径
        output_file: 输出PGM文件路径
        height_threshold: 高度阈值,高于此值的点被视为障碍物
        resolution: 地图分辨率(米/像素)
    """
    # 读取PLY文件
    plydata = PlyData.read(ply_file)
    vertex = plydata.elements[0].data
    
    # 获取点云数据
    x = vertex['x']
    y = vertex['y']
    z = vertex['z']
    
    # 计算地图尺寸
    x_min, x_max = np.min(x), np.max(x)
    y_min, y_max = np.min(y), np.max(y)
    
    print("x_min, y_min, x_max, y_max", x_min, y_min, x_max, y_max);
    width = int((x_max - x_min) / resolution) + 1
    height = int((y_max - y_min) / resolution) + 1
    
    # 创建空白地图(255表示自由空间)
    map_data = np.ones((height, width), dtype=np.uint8) * 255
    
    # 遍历所有点
    for i in range(len(x)):
        if z[i] > height_threshold:
            # 将点云坐标转换为地图像素坐标
            pixel_x = int((x[i] - x_min) / resolution)
            pixel_y = int((y[i] - y_min) / resolution)
            
            # 确保坐标在地图范围内
            if 0 <= pixel_x < width and 0 <= pixel_y < height:
                # 标记障碍物(0表示障碍物)
                map_data[pixel_y, pixel_x] = 0
    
    # 保存为PGM文件
    cv2.imwrite(output_file, map_data)
    
    print(f"地图尺寸: {width}x{height}像素")
    print(f"分辨率: {resolution}米/像素")
    print(f"实际覆盖范围: {x_max-x_min:.2f}x{y_max-y_min:.2f}米")

if __name__ == "__main__":
    import argparse
    
    parser = argparse.ArgumentParser(description='从PLY点云文件创建PGM格式地图')
    parser.add_argument('ply_file', help='输入PLY文件路径')
    parser.add_argument('output_file', help='输出PGM文件路径')
    parser.add_argument('--height', type=float, default=67.0, help='高度阈值')
    parser.add_argument('--resolution', type=float, default=0.1, help='地图分辨率(米/像素)')
    
    args = parser.parse_args()
    
    create_pgm_from_ply(args.ply_file, args.output_file,
                       args.height, args.resolution)
