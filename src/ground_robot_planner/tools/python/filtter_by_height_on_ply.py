import numpy as np
from plyfile import PlyData, PlyElement

def filter_ply_by_dimensions(input_file, output_file, 
                              min_height, max_height, 
                              min_x, max_x, 
                              min_y, max_y):
    """
    根据高度过滤PLY点云文件
    
    参数:
        input_file: 输入PLY文件路径
        output_file: 输出PLY文件路径  
        min_height: 最小高度阈值
        max_height: 最大高度阈值
        min_x: 最小X坐标阈值
        max_x: 最大X坐标阈值
        min_y: 最小Y坐标阈值
        max_y: 最大Y坐标阈值
    """
    # 读取PLY文件
    plydata = PlyData.read(input_file)
    vertex = plydata.elements[0].data
    
    # 获取点云数据
    x = vertex['x']
    y = vertex['y']
    z = vertex['z']
    
    # 根据高度、X、Y过滤点
    mask = ((z >= min_height) & (z <= max_height) &
            (x >= min_x) & (x <= max_x) &
            (y >= min_y) & (y <= max_y))
    
    # 创建新的点云数据
    filtered_x = x[mask]
    filtered_y = y[mask]
    filtered_z = z[mask]
    
    # 如果存在颜色数据,也进行过滤
    has_colors = False
    if 'red' in vertex.dtype.names:
        has_colors = True
        red = vertex['red'][mask]
        green = vertex['green'][mask]
        blue = vertex['blue'][mask]
    
    # 创建新的vertex数据
    if has_colors:
        vertex_data = np.zeros(len(filtered_x), 
                             dtype=[('x', 'f4'), ('y', 'f4'), ('z', 'f4'),
                                   ('red', 'u1'), ('green', 'u1'), ('blue', 'u1')])
        vertex_data['red'] = red
        vertex_data['green'] = green 
        vertex_data['blue'] = blue
    else:
        vertex_data = np.zeros(len(filtered_x),
                             dtype=[('x', 'f4'), ('y', 'f4'), ('z', 'f4')])
    
    vertex_data['x'] = filtered_x
    vertex_data['y'] = filtered_y
    vertex_data['z'] = filtered_z
    
    # 创建新的PLY文件，保持原始文件的注释
    comments = plydata.comments
    filtered_ply = PlyData([PlyElement.describe(vertex_data, 'vertex')], 
                          text=True, 
                          comments=comments)
    filtered_ply.write(output_file)
    
    print(f"原始点云数量: {len(x)}")
    print(f"过滤后点云数量: {len(filtered_x)}")
    print(f"过滤掉的点云数量: {len(x) - len(filtered_x)}")

if __name__ == "__main__":
    import argparse
    
    parser = argparse.ArgumentParser(description='根据X, Y, Z坐标范围过滤PLY点云文件')
    parser.add_argument('input_file', help='输入PLY文件路径')
    parser.add_argument('output_file', help='输出PLY文件路径')
    parser.add_argument('--min_height', type=float, default=65.0, help='最小高度(Z)阈值')
    parser.add_argument('--max_height', type=float, default=70.0, help='最大高度(Z)阈值')
    parser.add_argument('--min_x', type=float, default=float('-inf'), help='最小X坐标阈值')
    parser.add_argument('--max_x', type=float, default=float('inf'), help='最大X坐标阈值')
    parser.add_argument('--min_y', type=float, default=float('-inf'), help='最小Y坐标阈值')
    parser.add_argument('--max_y', type=float, default=float('inf'), help='最大Y坐标阈值')
    
    args = parser.parse_args()
    
    filter_ply_by_dimensions(args.input_file, args.output_file, 
                             args.min_height, args.max_height,
                             args.min_x, args.max_x,
                             args.min_y, args.max_y)
