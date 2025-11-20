import numpy as np
import cv2
import os

def create_pgm_map(width=400, height=400, resolution=0.1):
    """
    创建一个简单的 PGM 格式地图
    
    参数:
        width: 地图宽度（像素）
        height: 地图高度（像素）
        resolution: 地图分辨率（米/像素）
    """
    # 创建一个空白地图 (值为255表示自由空间)
    map_data = np.ones((height, width), dtype=np.uint8) * 255
    
    # 添加一些障碍物 (值为0表示障碍物)
    # 1. 添加边界墙
    border_width = 10
    map_data[0:border_width, :] = 0  # 上边界
    map_data[height-border_width:height, :] = 0  # 下边界
    map_data[:, 0:border_width] = 0  # 左边界
    map_data[:, width-border_width:width] = 0  # 右边界
    
    # 2. 添加一些矩形障碍物
    map_data[100:120, 100:300] = 0  # 水平障碍物
    map_data[200:300, 150:170] = 0  # 垂直障碍物
    
    # 3. 添加一个圆形障碍物
    center = (300, 300)
    radius = 50
    for i in range(height):
        for j in range(width):
            if (i - center[1])**2 + (j - center[0])**2 < radius**2:
                map_data[i, j] = 0
    
    return map_data

def save_pgm_map(map_data, filename, resolution=0.1):
    """
    保存地图为 PGM 格式
    
    参数:
        map_data: 地图数据 (2D numpy array)
        filename: 输出文件名
        resolution: 地图分辨率 (米/像素)
    """
    height, width = map_data.shape
    
    # 写入 PGM 文件
    with open(filename, 'w') as f:
        # PGM 文件头
        f.write(f"P2\n")
        f.write(f"# Generated map with resolution {resolution} m/pixel\n")
        f.write(f"{width} {height}\n")
        f.write("255\n")  # 最大像素值
        
        # 写入数据 (每行一个像素值)
        for i in range(height):
            for j in range(width):
                f.write(f"{map_data[i, j]} ")
            f.write("\n")
    
    # 也保存为更紧凑的 PGM 二进制格式 (P5)
    cv2.imwrite(filename.replace(".pgm", "_binary.pgm"), map_data)
    
    print(f"地图已保存至 {filename}")

def create_yaml_metadata(pgm_filename, resolution=0.1):
    """
    创建 ROS map YAML 元数据文件
    
    参数:
        pgm_filename: PGM 文件名
        resolution: 地图分辨率 (米/像素)
    """
    yaml_filename = pgm_filename.replace(".pgm", ".yaml")
    
    with open(yaml_filename, 'w') as f:
        f.write(f"image: {os.path.basename(pgm_filename)}\n")
        f.write(f"resolution: {resolution}\n")
        f.write(f"origin: [-20.0, -20.0, 0.0]\n")  # [x, y, yaw]
        f.write(f"occupied_thresh: 0.65\n")
        f.write(f"free_thresh: 0.196\n")
        f.write(f"negate: 0\n")
    
    print(f"YAML 元数据已保存至 {yaml_filename}")

if __name__ == "__main__":
    # 创建地图
    map_data = create_pgm_map(400, 400, 0.1)
    
    # 保存为 PGM 文件
    output_file = "test_static_map.pgm"
    save_pgm_map(map_data, output_file, 0.1)
    
    # 创建 YAML 元数据文件
    create_yaml_metadata(output_file, 0.1)