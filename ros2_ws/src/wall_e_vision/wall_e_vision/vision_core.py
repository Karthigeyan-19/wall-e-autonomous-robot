"""Pure image processing for brightly colored *simulated* litter.

Not a learned detector: HSV thresholds are calibrated to the Gazebo arena
and must not be presented as general-purpose trash recognition.
"""
from __future__ import annotations
import math
from typing import Optional

import cv2
import numpy as np

# OpenCV hue 0..179. The ranges separate the arena's six brightly colored props.
# A given prop might have several components due to lighting/shadows; keep largest.
HSV_RANGES = {
    'red': [((0, 110, 75), (9, 255, 255)), ((171, 110, 75), (179, 255, 255))],
    'orange': [((10, 95, 85), (24, 255, 255))],
    'yellow': [((25, 80, 90), (39, 255, 255))],
    'green': [((40, 75, 70), (86, 255, 255))],
    'cyan': [((87, 65, 75), (100, 255, 255))],
    'blue': [((101, 65, 70), (132, 255, 255))],
}


def decode_bgr(data: bytes, width: int, height: int, step: int, encoding: str) -> np.ndarray:
    """Decode a padded ROS Image RGB/BGR (3 or 4 channel) to contiguous BGR."""
    encoding = encoding.lower()
    if encoding not in ('rgb8', 'bgr8', 'rgba8', 'bgra8'):
        raise ValueError(f'Unsupported camera encoding: {encoding}')
    channels = 4 if encoding.endswith('a8') else 3
    if width < 1 or height < 1 or step < width * channels:
        raise ValueError('Invalid image dimensions or row stride')
    buffer = np.frombuffer(data, dtype=np.uint8)
    if buffer.size < height * step:
        raise ValueError('Image data shorter than height * step')
    arr = buffer[:height * step].reshape(height, step)
    arr = arr[:, :width * channels].reshape(height, width, channels)
    if encoding == 'rgb8':
        return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
    if encoding == 'rgba8':
        return cv2.cvtColor(arr, cv2.COLOR_RGBA2BGR)
    if encoding == 'bgra8':
        return cv2.cvtColor(arr, cv2.COLOR_BGRA2BGR)
    return arr.copy()


def detect_colors(bgr: np.ndarray, min_area: int = 60, fx: Optional[float] = None) -> list[dict]:
    """Return per-color bounding boxes and camera-frame bearings (no depth)."""
    if bgr.ndim != 3 or bgr.shape[2] != 3:
        raise ValueError('Expected HxWx3 BGR image')
    h, w = bgr.shape[:2]
    # Camera horizontal FOV is 1.047 radians in existing WALL-E URDF.
    fx = float(fx) if fx is not None and fx > 0 else w / (2 * math.tan(1.047 / 2))
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    kernel = np.ones((3, 3), dtype=np.uint8)
    detections = []
    for label, ranges in HSV_RANGES.items():
        mask = np.zeros((h, w), dtype=np.uint8)
        for low, high in ranges:
            mask = cv2.bitwise_or(mask, cv2.inRange(hsv, np.array(low), np.array(high)))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        count, components, stats, centers = cv2.connectedComponentsWithStats(mask, 8)
        for i in range(1, count):
            x, y, bw, bh, area = map(int, stats[i])
            if area < min_area:
                continue
            cx, cy = map(float, centers[i])
            # Positive bearing means LEFT of image center/robot forward.
            bearing = math.atan2((w / 2 - cx), fx)
            detections.append({
                'color': label,
                'bbox_xywh': [x, y, bw, bh],
                'center_px': [round(cx, 1), round(cy, 1)],
                'bearing_rad': round(bearing, 4),
                'area_px': area,
            })
    detections.sort(key=lambda d: d['area_px'], reverse=True)
    return detections


def annotate(bgr: np.ndarray, detections: list[dict]) -> np.ndarray:
    image = bgr.copy()
    for detection in detections:
        x, y, w, h = detection['bbox_xywh']
        cv2.rectangle(image, (x, y), (x + w, y + h), (0, 0, 0), 2)
        cv2.putText(image, f"{detection['color']} {detection['bearing_rad']:+.2f} rad",
                    (max(0, x), max(16, y - 6)), cv2.FONT_HERSHEY_SIMPLEX,
                    0.48, (255, 255, 255), 2, cv2.LINE_AA)
    return image
