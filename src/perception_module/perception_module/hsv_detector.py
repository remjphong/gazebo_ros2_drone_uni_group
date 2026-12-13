"""Reusable HSV disease detector and ground-truth spatial matcher (Module D - Khanh)."""

import csv
import math
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np


def load_diseased_crops(csv_path: str) -> List[Dict[str, Any]]:
    crops: List[Dict[str, Any]] = []
    path = Path(csv_path)
    if not path.exists():
        return crops
    with path.open("r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            cls = str(row.get("class", "")).strip().lower()
            if cls in ("severe", "mild"):
                crops.append({
                    "target_id": row["id"].strip(),
                    "severity": cls,
                    "world_xyz_m": [
                        float(row["x_east_m"]),
                        float(row["y_north_m"]),
                        float(row["z_up_m"]),
                    ],
                })
    return crops


def detect_hsv_disease(
    bgr_frame: np.ndarray,
    yellow_lower: Tuple[int, int, int] = (15, 100, 100),
    yellow_upper: Tuple[int, int, int] = (35, 255, 255),
    red_lower: Tuple[int, int, int] = (0, 100, 100),
    red_upper: Tuple[int, int, int] = (15, 255, 255),
    min_ratio: float = 0.005,
    high_conf_ratio: float = 0.025,
) -> Tuple[bool, float, float, np.ndarray, np.ndarray]:
    hsv = cv2.cvtColor(bgr_frame, cv2.COLOR_BGR2HSV)
    mask_yellow = cv2.inRange(hsv, np.array(yellow_lower, dtype=np.uint8), np.array(yellow_upper, dtype=np.uint8))
    mask_red = cv2.inRange(hsv, np.array(red_lower, dtype=np.uint8), np.array(red_upper, dtype=np.uint8))
    mask = cv2.bitwise_or(mask_yellow, mask_red)

    ratio = float(np.count_nonzero(mask)) / float(mask.size) if mask.size > 0 else 0.0
    detected = ratio > min_ratio
    if not detected:
        confidence = 0.0
    else:
        # Map ratio smoothly: min_ratio -> 0.55, >= high_conf_ratio -> 0.85..0.96
        norm = min(1.0, max(0.0, (ratio - min_ratio) / max(1e-6, high_conf_ratio - min_ratio)))
        confidence = round(0.55 + 0.40 * norm, 3)

    annotated = bgr_frame.copy()
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for cnt in contours:
        if cv2.contourArea(cnt) >= 25:
            x, y, w, h = cv2.boundingRect(cnt)
            color = (0, 0, 255) if confidence >= 0.70 else (0, 165, 255)
            cv2.rectangle(annotated, (x, y), (x + w, y + h), color, 2)

    status_text = (
        f"DISEASE DETECTED (conf={confidence:.2f}, ratio={ratio:.2%})"
        if detected
        else f"HEALTHY / NO TARGET (ratio={ratio:.2%})"
    )
    cv2.putText(annotated, status_text, (16, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (0, 0, 255) if detected else (0, 220, 0), 2)
    return detected, ratio, confidence, mask, annotated


def match_ground_truth_target(
    camera_world_xyz: List[float],
    diseased_crops: List[Dict[str, Any]],
    max_search_radius_m: float = 12.0,
) -> Optional[Dict[str, Any]]:
    best_crop = None
    best_dist = float("inf")
    cx, cy, cz = float(camera_world_xyz[0]), float(camera_world_xyz[1]), float(camera_world_xyz[2])
    for crop in diseased_crops:
        tx, ty, tz = crop["world_xyz_m"]
        dist = math.hypot(tx - cx, ty - cy)
        if dist < best_dist and dist <= max_search_radius_m:
            best_dist = dist
            best_crop = crop
    if best_crop is None:
        return None
    tx, ty, tz = best_crop["world_xyz_m"]
    return {
        "target_id": best_crop["target_id"],
        "severity": best_crop["severity"],
        "world_xyz_m": [round(tx, 3), round(ty, 3), round(tz, 3)],
        "relative_xyz_m": [round(tx - cx, 3), round(ty - cy, 3), round(tz - cz, 3)],
    }
