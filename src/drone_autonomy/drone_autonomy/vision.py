"""
OpenCV detector for the red ground vehicle, seen from above.

Pipeline: blur -> HSV threshold -> morphology -> contours -> shape and size checks -> score.

Colour alone would also accept red barrels and barriers. The drone knows its height, so the
size of each blob can be converted to metres and compared with the real car.
"""

from dataclasses import dataclass
import math

import cv2
import numpy as np


@dataclass
class DetectorConfig:
    """Colour limits (OpenCV HSV, hue 0-179) and the expected size of the car in metres."""

    hue_low: int = 8            # red wraps around: accepted hue is 0..hue_low and
    hue_high: int = 170         # hue_high..179
    min_saturation: int = 120
    min_value: int = 50
    car_length: float = 1.8
    car_width: float = 0.8
    min_size_ratio: float = 0.75    # measured / real size. The upper limit is looser because
    max_size_ratio: float = 1.5     # away from the image centre the sides are visible too
    min_fill: float = 0.65      # contour area / area of its rotated bounding box
    min_pixels: int = 60


@dataclass
class Detection:
    """One vehicle in the image. Sizes are in pixels, the angle in radians."""

    u: float
    v: float
    length: float
    width: float
    angle: float
    score: float
    at_border: bool
    box: np.ndarray


class VehicleDetector:
    """Find the car in a BGR image taken by the downward camera."""

    def __init__(self, config=None):
        self.config = config or DetectorConfig()
        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))

    def color_mask(self, image):
        """Binary mask of saturated red pixels, cleaned of specks and small holes."""
        cfg = self.config
        hsv = cv2.cvtColor(cv2.GaussianBlur(image, (5, 5), 0), cv2.COLOR_BGR2HSV)
        low = cv2.inRange(hsv, (0, cfg.min_saturation, cfg.min_value), (cfg.hue_low, 255, 255))
        high = cv2.inRange(
            hsv, (cfg.hue_high, cfg.min_saturation, cfg.min_value), (179, 255, 255))
        mask = cv2.bitwise_or(low, high)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)
        # Closing joins the bonnet and the roof across the dark windscreen.
        return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel, iterations=3)

    def detect(self, image, pixels_per_meter):
        """
        Return (best Detection or None, mask).

        pixels_per_meter  image scale at the height of the car: focal length / distance
        """
        mask = self.color_mask(image)
        contours = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
        candidates = [self._evaluate(c, image.shape, pixels_per_meter) for c in contours]
        candidates = [c for c in candidates if c is not None]
        return max(candidates, key=lambda c: c.score, default=None), mask

    def _evaluate(self, contour, shape, pixels_per_meter):
        cfg = self.config
        area = cv2.contourArea(contour)
        if area < cfg.min_pixels:
            return None

        rect = cv2.minAreaRect(contour)
        u, v = rect[0]
        box = cv2.boxPoints(rect)
        # Which side is the long one is ambiguous in minAreaRect, so measure the box itself.
        side_a, side_b = box[1] - box[0], box[2] - box[1]
        long_side, short_side = sorted((side_a, side_b), key=np.linalg.norm, reverse=True)
        length, width = float(np.linalg.norm(long_side)), float(np.linalg.norm(short_side))
        fill = area / max(length * width, 1.0)
        if fill < cfg.min_fill:
            return None

        x, y, w, h = cv2.boundingRect(contour)
        at_border = x <= 1 or y <= 1 or x + w >= shape[1] - 1 or y + h >= shape[0] - 1

        length_ratio = length / pixels_per_meter / cfg.car_length
        width_ratio = width / pixels_per_meter / cfg.car_width
        if at_border:
            # Only part of the car is visible: it may look too small, never too big.
            if length_ratio > cfg.max_size_ratio:
                return None
            if length_ratio * width_ratio * fill < 0.3:
                return None
            # The low score tells the follower not to start tracking on a partial view.
            score = 0.3 * fill
        else:
            if min(length_ratio, width_ratio) < cfg.min_size_ratio \
                    or max(length_ratio, width_ratio) > cfg.max_size_ratio:
                return None
            score = fill * (1.0 - 0.5 * (abs(length_ratio - 1.0) + abs(width_ratio - 1.0)))

        return Detection(
            u=float(u), v=float(v), length=length, width=width,
            angle=math.atan2(long_side[1], long_side[0]),
            score=float(score), at_border=at_border, box=box)


def draw_overlay(image, detection, mask, text=''):
    """Return a copy of the image with the detection, the mask and a status line drawn in."""
    out = image.copy()
    height, width = out.shape[:2]
    cv2.drawMarker(out, (width // 2, height // 2), (255, 255, 255), cv2.MARKER_CROSS, 24, 1)
    if detection is not None:
        center = (int(round(detection.u)), int(round(detection.v)))
        cv2.drawContours(out, [detection.box.astype(np.int32)], 0, (0, 255, 0), 2)
        cv2.circle(out, center, 4, (0, 255, 255), -1)
        cv2.line(out, (width // 2, height // 2), center, (0, 255, 255), 1)
        cv2.putText(out, 'vehicle %.2f' % detection.score, (center[0] + 12, center[1] - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
    # Small view of the mask in the corner.
    small = cv2.cvtColor(
        cv2.resize(mask, (width // 4, height // 4), interpolation=cv2.INTER_NEAREST),
        cv2.COLOR_GRAY2BGR)
    out[height - small.shape[0]:, width - small.shape[1]:] = small
    if text:
        cv2.putText(out, text, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(out, text, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1,
                    cv2.LINE_AA)
    return out
