"""YOLO26n 低照度挑战。修改下面的函数，再运行复验命令。"""

import cv2
import numpy as np


def repair_low_light(image, gamma=0.45):
    """增强一张偏暗的 BGR uint8 图，返回尺寸和类型相同的新图。

    可以调亮度或对比度。保持坐标对应关系，避免移动、裁剪或重画目标。
    """
    if not isinstance(image, np.ndarray) or image.dtype != np.uint8 or image.ndim != 3:
        raise ValueError('image 必须是 BGR uint8 三通道图像')
    if not 0 < gamma <= 1:
        raise ValueError('gamma 必须大于 0 且不超过 1')
    # gamma < 1 提亮暗部；查找表逐像素变换，不改变几何坐标。
    lut = np.round(np.power(np.arange(256, dtype=np.float32) / 255.0, gamma) * 255)
    return cv2.LUT(image, lut.astype(np.uint8))
