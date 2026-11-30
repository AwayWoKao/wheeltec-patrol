"""地图显示预处理：矩形化（去噪/旋转/裁切/加粗）并输出 PNG + 像素仿射变换。

只用于 Web 显示；导航与定位仍读原始 PGM。
"""
import io
import json

import cv2
import numpy as np
from PIL import Image

RENDER_VERSION = 5  # 改渲染算法时 +1，避免旧缓存一直命中

WALL_COLOR = (47, 62, 78)
FREE_COLOR = (247, 249, 252)


def _clean_mask(mask, min_blob_px):
    count, labels, stats, _ = cv2.connectedComponentsWithStats(
        mask.astype(np.uint8), connectivity=8)
    clean = np.zeros_like(mask)
    for index in range(1, count):
        if stats[index, cv2.CC_STAT_AREA] >= int(min_blob_px):
            clean[labels == index] = True
    return clean


def _identity_meta(width, height):
    return {"matrix": [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            "width": int(width), "height": int(height), "angle": 0.0}


def render_display_assets(item, min_blob_px=30, wall=WALL_COLOR, free=FREE_COLOR):
    """返回 (PNG bytes, 变换元数据)。变换把原图像素映射到显示图像素。"""
    width, height = item["width"], item["height"]
    pixels = np.frombuffer(item["pixels"], dtype=np.uint8).reshape(height, width)
    maximum = float(item["maximum"]) or 255.0
    normalized = pixels.astype(np.float32) / maximum
    occupied = normalized if item["negate"] else 1.0 - normalized
    mask = occupied >= float(item["occupied_thresh"])
    if not mask.any():
        rgb = np.full((height, width, 3), free, dtype=np.uint8)
        buffer = io.BytesIO()
        Image.fromarray(rgb, "RGB").save(buffer, "PNG", optimize=True)
        return buffer.getvalue(), _identity_meta(width, height)

    clean = _clean_mask(mask, min_blob_px)
    if not clean.any():
        clean = mask
    points = cv2.findNonZero(clean.astype(np.uint8))
    (cx, cy), (rect_w, rect_h), angle = cv2.minAreaRect(points)
    angle = float(angle)
    while angle > 45.0:
        angle -= 90.0
    while angle < -45.0:
        angle += 90.0
    matrix = cv2.getRotationMatrix2D((float(cx), float(cy)), angle, 1.0)
    rotated = cv2.warpAffine(
        clean.astype(np.uint8), matrix, (width, height),
        flags=cv2.INTER_NEAREST, borderValue=0)
    ys, xs = np.nonzero(rotated)
    pad = 10
    x0 = max(int(xs.min()) - pad, 0)
    y0 = max(int(ys.min()) - pad, 0)
    x1 = min(int(xs.max()) + pad + 1, width)
    y1 = min(int(ys.max()) + pad + 1, height)
    crop = rotated[y0:y1, x0:x1]
    # 竖版图再顺时针转 90°，保证显示图长边横放
    extra = np.eye(3)
    if crop.shape[0] > crop.shape[1]:
        old_height = crop.shape[0]
        crop = np.rot90(crop, k=-1)
        extra = np.array([[0.0, -1.0, old_height - 1.0],
                          [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
    crop = cv2.dilate(crop, np.ones((3, 3), np.uint8), iterations=2)
    rgb = np.full((crop.shape[0], crop.shape[1], 3), free, dtype=np.uint8)
    rgb[crop > 0] = wall
    buffer = io.BytesIO()
    Image.fromarray(rgb, "RGB").save(buffer, "PNG", optimize=True)
    # 原图像素 -> 显示像素：先旋转，再减裁切偏移，最后可能再转 90°
    shift = np.array([[1.0, 0.0, -x0], [0.0, 1.0, -y0], [0.0, 0.0, 1.0]])
    full = np.vstack([matrix, [0.0, 0.0, 1.0]])
    affine = extra @ shift @ full
    meta = {
        "matrix": [[float(value) for value in row] for row in affine[:2]],
        "width": int(crop.shape[1]),
        "height": int(crop.shape[0]),
        "angle": angle,
    }
    return buffer.getvalue(), meta


def render_display_png(item, min_blob_px=30, wall=WALL_COLOR, free=FREE_COLOR):
    data, _ = render_display_assets(item, min_blob_px, wall, free)
    return data