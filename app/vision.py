"""Rule-based vision v1.

This is NOT a trained machine-learning model yet. It finds the largest
object contour in the image, measures its centre and the angle of its
long side, and returns PASS when the angle is inside the tolerance.
Later, a trained model can replace predict_image() while keeping the
same API response shape.
"""
from __future__ import annotations

import math
import time

import cv2
import numpy as np


def _long_side_angle_deg(box: np.ndarray) -> float:
    """Angle of the longest rectangle edge, normalised to [-90, 90)."""
    best_len = -1.0
    best_angle = 0.0
    for i in range(4):
        p1 = box[i]
        p2 = box[(i + 1) % 4]
        dx = float(p2[0] - p1[0])
        dy = float(p2[1] - p1[1])
        length = math.hypot(dx, dy)
        if length > best_len:
            best_len = length
            best_angle = math.degrees(math.atan2(dy, dx))
    while best_angle >= 90.0:
        best_angle -= 180.0
    while best_angle < -90.0:
        best_angle += 180.0
    return best_angle


def _candidate_contours(gray: np.ndarray):
    blurred = cv2.GaussianBlur(gray, (5, 5), 0)
    _, otsu = cv2.threshold(blurred, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    frame_area = gray.shape[0] * gray.shape[1]
    candidates = []
    for binary in (otsu, cv2.bitwise_not(otsu)):
        contours, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            area = cv2.contourArea(contour)
            # Ignore noise and contours that are basically the whole frame
            # (that is the background, not the part).
            if area < 0.001 * frame_area or area > 0.90 * frame_area:
                continue
            candidates.append(contour)
    return candidates


def predict_image(image_bytes: bytes, angle_tolerance_deg: float = 10.0) -> dict:
    started = time.perf_counter()
    array = np.frombuffer(image_bytes, dtype=np.uint8)
    image = cv2.imdecode(array, cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError("invalid_image")

    height, width = image.shape[:2]
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    candidates = _candidate_contours(gray)

    def done(result: dict) -> dict:
        result["decision_time_ms"] = round((time.perf_counter() - started) * 1000.0, 3)
        result["model"] = "rule_based_v1"
        result["model_trained"] = False
        return result

    if not candidates:
        return done({
            "result": "FAIL",
            "reason": "no_part_found",
            "confidence": 0.0,
            "centre": None,
            "angle_deg": None,
            "angle_tolerance_deg": angle_tolerance_deg,
        })

    contour = max(candidates, key=cv2.contourArea)
    rect = cv2.minAreaRect(contour)
    (cx, cy), (rect_w, rect_h), _ = rect
    box = cv2.boxPoints(rect)
    angle = _long_side_angle_deg(box)

    contour_area = cv2.contourArea(contour)
    rect_area = max(rect_w * rect_h, 1.0)
    solidity = min(contour_area / rect_area, 1.0)
    # Heuristic confidence only: how rectangle-like and clear the object is.
    confidence = round(float(0.5 + 0.5 * solidity), 3)

    passed = abs(angle) <= angle_tolerance_deg
    return done({
        "result": "PASS" if passed else "FAIL",
        "reason": "angle_within_tolerance" if passed else "angle_out_of_tolerance",
        "confidence": confidence,
        "centre": {
            "x_px": round(float(cx), 2),
            "y_px": round(float(cy), 2),
            "x_norm": round(float(cx) / width, 4),
            "y_norm": round(float(cy) / height, 4),
            "image_width": width,
            "image_height": height,
        },
        "angle_deg": round(float(angle), 2),
        "angle_tolerance_deg": angle_tolerance_deg,
        "object_size_px": {"width": round(float(rect_w), 2), "height": round(float(rect_h), 2)},
    })
