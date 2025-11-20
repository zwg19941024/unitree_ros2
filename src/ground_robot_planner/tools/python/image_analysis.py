import cv2
import numpy as np

# 读取16位深度图像
depth_img = cv2.imread('images/depth_188.png', cv2.IMREAD_UNCHANGED)

# 将16位整数转换回实际深度值 (0.01-5.0米)
if depth_img.dtype == np.uint16:
    print("depth_img.dtype: ", depth_img.dtype)
    # 16位整数转换为实际深度值
    depth_float = depth_img.astype(np.float32) / 1000.0 
elif depth_img.dtype == np.float32:
    print("depth_img.dtype: ", depth_img.dtype)
    # 32位浮点数已经是实际深度值
    depth_float = depth_img
else:
    raise ValueError(f"不支持的深度图像类型: {depth_img.dtype}")


# 将深度值归一化到0-255范围
# depth_normalized = ((depth_float - 0.01) / (5.0 - 0.01) * 255).astype(np.uint8)

depth_normalized = np.where((depth_float > 0.01) & (depth_float < 5.0), 255, 0).astype(np.uint8)

# 创建彩色图像(只使用R通道)
color_img = np.zeros((depth_normalized.shape[0], depth_normalized.shape[1], 3), dtype=np.uint8)
color_img[:,:,2] = depth_normalized  # R通道

# 保存结果
cv2.imwrite('rst.png', color_img)

print("深度图像已转换并保存为rst.png")
