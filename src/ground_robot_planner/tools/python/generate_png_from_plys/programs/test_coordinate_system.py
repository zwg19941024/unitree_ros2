#!/usr/bin/env python3
"""
测试坐标系统正确性的脚本
验证东北天坐标系的实现是否正确
"""

import numpy as np
import matplotlib.pyplot as plt

def test_coordinate_system():
    """测试坐标系统"""
    print("测试东北天坐标系统...")
    
    # 模拟点云数据（East, North, Z）
    # 创建一个简单的测试场景：东向范围 0-10m，北向范围 0-8m
    test_coords = [
        [0, 0, 1],    # 西南角
        [10, 0, 1],   # 东南角
        [0, 8, 1],    # 西北角
        [10, 8, 1],   # 东北角
        [5, 4, 2],    # 中心点
    ]
    
    # 计算边界
    min_east = min(coord[0] for coord in test_coords)
    max_east = max(coord[0] for coord in test_coords)
    min_north = min(coord[1] for coord in test_coords)
    max_north = max(coord[1] for coord in test_coords)
    
    print(f"East范围: {min_east} ~ {max_east}")
    print(f"North范围: {min_north} ~ {max_north}")
    
    # 设置分辨率
    resolution = 1.0
    
    # 生成网格
    x_size = int((max_east - min_east) / resolution) + 1
    y_size = int((max_north - min_north) / resolution) + 1
    
    print(f"网格大小: {x_size} x {y_size}")
    
    # 创建网格
    grid = np.zeros((y_size, x_size), dtype=np.uint8)
    
    # 将点映射到网格
    for east, north, z in test_coords:
        xi = int((east - min_east) / resolution)
        yi = int((north - min_north) / resolution)
        if 0 <= xi < x_size and 0 <= yi < y_size:
            grid[yi, xi] = 255
            print(f"点 ({east}, {north}) 映射到像素 ({xi}, {yi})")
    
    # 显示结果
    plt.figure(figsize=(10, 8))
    plt.imshow(grid, cmap='gray', origin='lower')
    plt.title('东北天坐标系测试\nX轴=East, Y轴=North')
    plt.xlabel('East (X)')
    plt.ylabel('North (Y)')
    
    # 添加坐标轴标签
    plt.xticks(range(x_size), [f"{min_east + i * resolution:.1f}" for i in range(x_size)])
    plt.yticks(range(y_size), [f"{min_north + i * resolution:.1f}" for i in range(y_size)])
    
    # 添加网格线
    plt.grid(True, alpha=0.3)
    
    # 添加方向指示
    plt.arrow(0.5, 0.5, 2, 0, head_width=0.2, head_length=0.2, fc='red', ec='red', label='East')
    plt.arrow(0.5, 0.5, 0, 2, head_width=0.2, head_length=0.2, fc='blue', ec='blue', label='North')
    plt.text(2.5, 0.5, 'East', color='red', fontsize=12)
    plt.text(0.5, 2.5, 'North', color='blue', fontsize=12)
    
    plt.tight_layout()
    plt.show()
    
    print("坐标系统测试完成！")
    print("验证要点：")
    print("1. X轴应该向右增长（East方向）")
    print("2. Y轴应该向上增长（North方向）")
    print("3. 图像原点应该在左下角")
    print("4. 像素坐标应该正确映射到地理坐标")

if __name__ == "__main__":
    test_coordinate_system()
