"""Shared camera and color-target helpers for the e-puck controllers.

The camera image in Webots is BGRA. Where the OpenCV package is installed we
use it for HSV thresholding and contours; the helper keeps the conversion and
bearing geometry in one place so phases 3 to 5 use the same definitions.
"""

import math

import numpy as np

try:
    import cv2
except ImportError:  # pragma: no cover - Webots on a machine without OpenCV
    cv2 = None

# HSV bounds for the bright green target sphere used in the phase worlds.
# OpenCV hue is 0..179. Values were tuned on rendered frames from Webots R2025a.
LOWER_GREEN = np.array([45, 90, 60], dtype=np.uint8)
UPPER_GREEN = np.array([85, 255, 255], dtype=np.uint8)
MIN_CONTOUR_AREA = 20.0


def frame_from_bgra(image_bytes, width, height):
    """Return an (H, W, 3) BGR uint8 array from Webots BGRA bytes."""
    frame = np.frombuffer(image_bytes, np.uint8).reshape((height, width, 4))
    return frame[:, :, :3].copy()


def detect_green(bgr):
    """Detect the green target; return None or a dict with pixel and geometry."""
    if cv2 is None:
        raise RuntimeError("OpenCV is not available in this Python interpreter")
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, LOWER_GREEN, UPPER_GREEN)
    kernel = np.ones((3, 3), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    contour = max(contours, key=cv2.contourArea)
    area = float(cv2.contourArea(contour))
    if area < MIN_CONTOUR_AREA:
        return None
    moments = cv2.moments(contour)
    if moments["m00"] == 0:
        return None
    cx = moments["m10"] / moments["m00"]
    cy = moments["m01"] / moments["m00"]
    x, y, w, h = cv2.boundingRect(contour)
    return {
        "cx": float(cx), "cy": float(cy), "area": area,
        "bbox": (int(x), int(y), int(w), int(h)),
        "mask_pixels": int(mask.sum() // 255),
    }


def bearing_from_cx(cx, width, fov):
    """Pinhole horizontal bearing in radians; positive to the image right."""
    f_px = (width / 2.0) / math.tan(fov / 2.0)
    return math.atan2(cx - width / 2.0, f_px)


def focal_px(width, fov):
    return (width / 2.0) / math.tan(fov / 2.0)
