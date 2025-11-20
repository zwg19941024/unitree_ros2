FROM tiryoh/ros2-desktop-vnc:foxy

# 设置非交互式安装
ENV DEBIAN_FRONTEND=noninteractive

# 设置时区
ENV TZ=Asia/Shanghai
RUN ln -snf /usr/share/zoneinfo/$TZ /etc/localtime && echo $TZ > /etc/timezone

# 安装基础工具
RUN apt-get update && apt-get install -y \
    curl \
    gnupg2 \
    lsb-release \
    software-properties-common \
    build-essential \
    git \
    wget \
    && rm -rf /var/lib/apt/lists/*

# 添加 ROS2 仓库
RUN curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
RUN echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" | tee /etc/apt/sources.list.d/ros2.list > /dev/null

# 安装 ROS2 Foxy
RUN apt-get update && apt-get install -y \
    ros-foxy-desktop \
    python3-colcon-common-extensions \
    ros-foxy-pcl-ros \
    && rm -rf /var/lib/apt/lists/*

# 安装 OpenCV 依赖
RUN apt-get update && apt-get install -y \
    libopencv-dev \
    python3-opencv \
    && rm -rf /var/lib/apt/lists/*

# 安装 CMake
RUN apt-get update && apt-get install -y \
    cmake \
    python3-tk \
    build-essential \
    libssl-dev \
    libusb-1.0-0-dev \
    pkg-config \
    libgtk-3-dev \
    && rm -rf /var/lib/apt/lists/*

RUN pip3 install --upgrade pillow
RUN pip3 install pyproj

# 安装 RealSense SDK
RUN git clone https://github.com/IntelRealSense/librealsense.git
RUN cd librealsense && \
    mkdir build && cd build && \
    cmake ../ -DBUILD_EXAMPLES=true -DFORCE_RSUSB_BACKEND=true && \
    make -j$(nproc) && \
    make install

# 设置环境变量
ENV ROS_DISTRO=foxy
RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /root/.bashrc

# 设置工作目录
WORKDIR /workspace

# 设置入口点
CMD ["/bin/bash"]
