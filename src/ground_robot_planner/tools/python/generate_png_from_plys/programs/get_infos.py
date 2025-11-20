import os
import math
import numpy as np
import cv2

def get_ply_bounds(ply_folder):
    min_east, max_east = float('inf'), float('-inf')
    min_north, max_north = float('inf'), float('-inf')
    min_z, max_z = float('inf'), float('-inf')
    ply_files = [f for f in os.listdir(ply_folder) if f.endswith('.ply')]
    if not ply_files:
        print("未找到任何 ply 文件")
        return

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

def generate_2d_z_map(ply_folder, resolution=0.5):
   # 首先获取所有点
    all_coords = []
    min_east, max_east, min_north, max_north, min_z, max_z = get_ply_bounds(ply_folder)
    ply_files = [f for f in os.listdir(ply_folder) if f.endswith('.ply')]
    if not ply_files:
        print("未找到任何 ply 文件")
        return None, None, None, None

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
            for _ in range(vertex_count):
                line = f.readline()
                if not line:
                    break
                parts = line.strip().split()
                if len(parts) < 3:
                    continue
                x, y, z = map(float, parts[:3])
                # 过滤掉 z >= 17 的点云（屋顶或二层以上）
                if z < 15.5:
                    all_coords.append([x, y, z])

    if not all_coords:
        print("未读取到任何点云数据")
        return None, None, None, None

    all_coords = np.array(all_coords)

    # 计算网格大小
    x_size = int(math.ceil((max_east - min_east) / resolution)) + 1
    y_size = int(math.ceil((max_north - min_north) / resolution)) + 1

    # 初始化 2D 数据库
    z_map = np.full((y_size, x_size), np.nan)

    # 用于存储每个格子的 z 值列表
    grid_z_values = [[[] for _ in range(x_size)] for _ in range(y_size)]

    # 填充每个格子的 z 值
    for x, y, z in all_coords:
        xi = int((x - min_east) // resolution)
        yi = int((y - min_north) // resolution)
        if 0 <= xi < x_size and 0 <= yi < y_size:
            grid_z_values[yi][xi].append(z)

    # 计算每个格子的中值
    for yi in range(y_size):
        for xi in range(x_size):
            if grid_z_values[yi][xi]:
                z_map[yi, xi] = np.median(grid_z_values[yi][xi])
            else:
                z_map[yi, xi] = np.nan

    # z_map 标准化到 0-255
    z_map_norm = z_map.copy()
    # 只对非 nan 区域做归一化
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

    z_map_uint8 = z_map_norm.astype(np.uint8)
    # 翻转x轴方向（水平翻转）
    z_map_uint8 = np.fliplr(z_map_uint8)
    # 保存为 png 图片
    cv2.imwrite("z_map.png", z_map_uint8)
    print(f"分辨率: {resolution}")

    # 返回 z_map 以及坐标范围和分辨率
    return z_map, (min_east, max_east), (min_north, max_north), resolution


if __name__ == "__main__":
    z_map, (min_east, max_east), (min_north, max_north), resolution = generate_2d_z_map("../data")
    print(z_map)
    print(min_east, max_east, min_north, max_north, resolution)
