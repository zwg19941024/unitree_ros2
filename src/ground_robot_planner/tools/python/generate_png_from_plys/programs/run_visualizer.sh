#!/bin/bash

# 切换到脚本所在目录
cd "$(dirname "$0")"

# 检查Python是否安装
if ! command -v python3 &> /dev/null; then
    echo "错误: 未找到Python3，请先安装Python3"
    exit 1
fi

# 检查tkinter是否可用
python3 -c "import tkinter" 2>/dev/null
if [ $? -ne 0 ]; then
    echo "错误: tkinter不可用。在某些系统上需要单独安装："
    echo "Ubuntu/Debian: sudo apt-get install python3-tk"
    echo "CentOS/RHEL: sudo yum install python3-tkinter"
    echo "macOS: 通常已预装"
    exit 1
fi

# 安装依赖（如果需要）
echo "检查并安装依赖..."
pip3 install -r requirements.txt

# 运行可视化工具
echo "启动点云可视化工具..."
python3 point_cloud_visualizer.py
