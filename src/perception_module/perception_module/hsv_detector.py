"""Reusable HSV disease detector (Red=Severe/HIGH, Yellow=Mild/MEDIUM), 3D RGB-D Nadir back-projector,
and spatial cluster tracker (Module D - Khanh)."""

import csv
import math
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np


def load_diseased_crops(csv_path: str) -> List[Dict[str, Any]]:
    """Legacy helper retained for backward compatibility with offline fixtures."""
    crops: List[Dict[str, Any]] = []
    if not csv_path:
        return crops
    path = Path(csv_path)
    if not path.is_file():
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


def analyze_hsv_severity(
    bgr_frame: np.ndarray,
    yellow_lower: Tuple[int, int, int] = (16, 100, 100),
    yellow_upper: Tuple[int, int, int] = (35, 255, 255),
    red_lower: Tuple[int, int, int] = (0, 100, 100),
    red_upper: Tuple[int, int, int] = (15, 255, 255),
    min_ratio: float = 0.005,
    high_conf_ratio: float = 0.025,
) -> Dict[str, Any]:
    """Detect diseased crops and classify spray dose by color:
    - RED  (severe) -> spray_level=HIGH,   45 ml/s, 4.0 s (~180 ml)
    - YELLOW (mild) -> spray_level=MEDIUM, 25 ml/s, 2.5 s (~62.5 ml)
    """
    hsv = cv2.cvtColor(bgr_frame, cv2.COLOR_BGR2HSV)
    b_ch, g_ch, r_ch = cv2.split(bgr_frame)
    rg_diff = r_ch.astype(np.int16) - g_ch.astype(np.int16)
    rb_diff = r_ch.astype(np.int16) - b_ch.astype(np.int16)
    h_ch = hsv[:, :, 0]
    warm_h = (h_ch <= 20) | (h_ch >= 168)

    # Classic v10 red/orange HSV bounds (hue extended to 18) guarded by R-G >= 45 to reject brown soil/bark
    r_hi_ext = (max(int(red_upper[0]), 18), int(red_upper[1]), int(red_upper[2]))
    mask_red_low = cv2.inRange(hsv, np.array(red_lower, dtype=np.uint8), np.array(r_hi_ext, dtype=np.uint8))
    mask_red_high = cv2.inRange(hsv, np.array((168, 100, 100), dtype=np.uint8), np.array((179, 255, 255), dtype=np.uint8))
    mask_red_hsv = cv2.bitwise_and(
        cv2.bitwise_or(mask_red_low, mask_red_high),
        np.where(rg_diff >= 45, 255, 0).astype(np.uint8),
    )
    # Chromaticity fallback for Gazebo sunlit/washed-out orange where S drops below 100
    mask_red_orange = np.where((r_ch >= 165) & (rg_diff >= 45) & (rb_diff >= 70) & warm_h, 255, 0).astype(np.uint8)
    mask_red = cv2.bitwise_or(mask_red_hsv, mask_red_orange)

    # Keep v10 yellow logic intact, excluding pixels already classified as severe orange/red
    mask_yellow = cv2.inRange(hsv, np.array(yellow_lower, dtype=np.uint8), np.array(yellow_upper, dtype=np.uint8))
    mask_yellow = cv2.bitwise_and(mask_yellow, cv2.bitwise_not(mask_red))
    mask = cv2.bitwise_or(mask_yellow, mask_red)

    total_px = float(mask.size) if mask.size > 0 else 1.0
    red_ratio = float(np.count_nonzero(mask_red)) / total_px
    yellow_ratio = float(np.count_nonzero(mask_yellow)) / total_px
    ratio = float(np.count_nonzero(mask)) / total_px
    detected = ratio > min_ratio

    if not detected:
        warm_probe = (rg_diff >= 28) & (rb_diff >= 50) & (r_ch >= 140)
        warm_cnt = int(np.count_nonzero(warm_probe))
        if warm_cnt / total_px >= 0.04:
            import time as _dbg_t
            now_d = _dbg_t.monotonic()
            if now_d - globals().get("_HSV_DBG_TS", 0.0) >= 2.0:
                globals()["_HSV_DBG_TS"] = now_d
                mb = np.median(bgr_frame[warm_probe], axis=0)
                mh = np.median(hsv[warm_probe], axis=0)
                print(
                    f"[HSV_DBG] missed warm patch ({warm_cnt / total_px:.1%}): "
                    f"medRGB=({int(mb[2])},{int(mb[1])},{int(mb[0])}) medHSV=({int(mh[0])},{int(mh[1])},{int(mh[2])}) "
                    f"y={yellow_lower}..{yellow_upper} r={red_lower}..{red_upper}",
                    flush=True,
                )
        confidence = 0.0
        severity = "none"
        color_label = "GREEN"
        spray_level = "NONE"
        spray_rate_ml_s = 0.0
        spray_duration_s = 0.0
    else:
        norm = min(1.0, max(0.0, (ratio - min_ratio) / max(1e-6, high_conf_ratio - min_ratio)))
        confidence = round(0.55 + 0.40 * norm, 3)
        if red_ratio >= 0.0035 and red_ratio >= 0.35 * ratio:
            severity = "severe"
            color_label = "RED"
            spray_level = "HIGH"
            spray_rate_ml_s = 45.0
            spray_duration_s = 4.0
        else:
            severity = "mild"
            color_label = "YELLOW"
            spray_level = "MEDIUM"
            spray_rate_ml_s = 25.0
            spray_duration_s = 2.5

    annotated = bgr_frame.copy()
    for cnt_mask, box_color, tag in (
        (mask_red, (0, 0, 255), "SEVERE-RED"),
        (mask_yellow, (0, 215, 255), "MILD-YELLOW"),
    ):
        contours, _ = cv2.findContours(cnt_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for cnt in contours:
            if cv2.contourArea(cnt) >= 35:
                x, y, w, h = cv2.boundingRect(cnt)
                cv2.rectangle(annotated, (x, y), (x + w, y + h), box_color, 2)
                cv2.putText(annotated, tag, (x, max(18, y - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, box_color, 1)

    status_text = (
        f"DISEASE: {color_label} ({spray_level} {spray_rate_ml_s:.0f}ml/s) conf={confidence:.2f}"
        if detected
        else f"HEALTHY (ratio={ratio:.2%})"
    )
    banner_color = (0, 0, 255) if severity == "severe" else ((0, 215, 255) if severity == "mild" else (0, 220, 0))
    cv2.rectangle(annotated, (0, 0), (annotated.shape[1], 44), (18, 22, 30), -1)
    cv2.putText(annotated, status_text, (12, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.68, banner_color, 2)

    return {
        "detected": detected,
        "severity": severity,
        "color_label": color_label,
        "red_ratio": round(red_ratio, 5),
        "yellow_ratio": round(yellow_ratio, 5),
        "total_ratio": round(ratio, 5),
        "confidence": confidence,
        "spray_level": spray_level,
        "spray_rate_ml_s": spray_rate_ml_s,
        "spray_duration_s": spray_duration_s,
        "mask": mask,
        "mask_red": mask_red,
        "mask_yellow": mask_yellow,
        "annotated": annotated,
    }


def detect_hsv_disease(
    bgr_frame: np.ndarray,
    yellow_lower: Tuple[int, int, int] = (16, 100, 100),
    yellow_upper: Tuple[int, int, int] = (35, 255, 255),
    red_lower: Tuple[int, int, int] = (0, 100, 100),
    red_upper: Tuple[int, int, int] = (15, 255, 255),
    min_ratio: float = 0.005,
    high_conf_ratio: float = 0.025,
) -> Tuple[bool, float, float, np.ndarray, np.ndarray]:
    res = analyze_hsv_severity(
        bgr_frame,
        yellow_lower=yellow_lower,
        yellow_upper=yellow_upper,
        red_lower=red_lower,
        red_upper=red_upper,
        min_ratio=min_ratio,
        high_conf_ratio=high_conf_ratio,
    )
    return res["detected"], res["total_ratio"], res["confidence"], res["mask"], res["annotated"]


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


def _rotate_body_to_enu(
    roll_rad: float,
    pitch_rad: float,
    yaw_rad: float,
    bx: float,
    by: float,
    bz: float,
) -> Tuple[float, float, float]:
    cr, sr = math.cos(roll_rad), math.sin(roll_rad)
    cp, sp = math.cos(pitch_rad), math.sin(pitch_rad)
    cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)

    x1 = bx
    y1 = cr * by - sr * bz
    z1 = sr * by + cr * bz

    x2 = cp * x1 + sp * z1
    y2 = y1
    z2 = -sp * x1 + cp * z1

    x3 = cy * x2 - sy * y2
    y3 = sy * x2 + cy * y2
    z3 = z2
    return x3, y3, z3


def estimate_world_xyz_from_depth(
    mask: np.ndarray,
    depth_m: np.ndarray,
    camera_world_xyz: List[float],
    yaw_rad: float = 0.0,
    hfov_rad: float = 1.21,
    roll_rad: float = 0.0,
    pitch_rad: float = 0.0,
    intrinsics: Optional[Tuple[float, float, float, float]] = None,
    cam_offset_body_m: Tuple[float, float, float] = (0.095, 0.0, -0.025),
) -> Optional[List[float]]:
    if mask is None or depth_m is None or mask.size == 0 or depth_m.size == 0:
        return None
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    largest = max(contours, key=cv2.contourArea)
    if cv2.contourArea(largest) < 25:
        return None
    m = cv2.moments(largest)
    if m["m00"] == 0:
        return None

    mh, mw = mask.shape[:2]
    dh, dw = depth_m.shape[:2]
    u_rgb = m["m10"] / m["m00"]
    v_rgb = m["m01"] / m["m00"]
    u_d = max(0, min(dw - 1, int(round(u_rgb * (dw / float(mw))))))
    v_d = max(0, min(dh - 1, int(round(v_rgb * (dh / float(mh))))))

    patch = depth_m[max(0, v_d - 4):min(dh, v_d + 5), max(0, u_d - 4):min(dw, u_d + 5)]
    valid = patch[np.isfinite(patch) & (patch > 0.25) & (patch < 20.0)]
    if valid.size == 0:
        return None
    z_depth = float(np.median(valid))

    if intrinsics is not None and intrinsics[0] > 1.0 and intrinsics[1] > 1.0:
        fx, fy, cx, cy = intrinsics
    else:
        fx = (mw / 2.0) / math.tan(hfov_rad / 2.0)
        fy = fx
        cx = mw / 2.0
        cy = mh / 2.0

    x_body = -(v_rgb - cy) * z_depth / fy + float(cam_offset_body_m[0])
    y_body = -(u_rgb - cx) * z_depth / fx + float(cam_offset_body_m[1])
    z_body = -z_depth + float(cam_offset_body_m[2])

    dx_enu, dy_enu, dz_enu = _rotate_body_to_enu(roll_rad, pitch_rad, yaw_rad, x_body, y_body, z_body)
    wx = float(camera_world_xyz[0]) + dx_enu
    wy = float(camera_world_xyz[1]) + dy_enu
    wz = max(0.0, float(camera_world_xyz[2]) + dz_enu)
    return [round(wx, 3), round(wy, 3), round(wz, 3)]




def estimate_footprint_from_mask(
    mask: np.ndarray,
    depth_m: Optional[np.ndarray],
    camera_world_xyz: List[float],
    home_z_m: float = 0.0,
    canopy_height_m: float = 0.85,
    yaw_rad: float = 0.0,
    hfov_rad: float = 1.21,
    roll_rad: float = 0.0,
    pitch_rad: float = 0.0,
    intrinsics: Optional[Tuple[float, float, float, float]] = None,
    cam_offset_body_m: Tuple[float, float, float] = (0.095, 0.0, -0.025),
    stride: int = 3,
) -> Optional[Dict[str, Any]]:
    """Project ALL diseased contours (multi-row patch) to world ENU via ray-plane intersection."""
    if mask is None or mask.size == 0:
        return None
    if abs(roll_rad) > math.radians(10.0) or abs(pitch_rad) > math.radians(10.0):
        return None

    kernel = np.ones((3, 3), dtype=np.uint8)
    clean = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    contours, _ = cv2.findContours(clean, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    filtered = np.zeros_like(clean)
    kept = 0
    for cnt in contours:
        if cv2.contourArea(cnt) >= 40:
            cv2.drawContours(filtered, [cnt], -1, 255, -1)
            kept += 1
    if kept == 0:
        return None

    mh, mw = filtered.shape[:2]
    if intrinsics is not None and intrinsics[0] > 1.0 and intrinsics[1] > 1.0:
        fx, fy, cx, cy = intrinsics
    else:
        fx = (mw / 2.0) / math.tan(hfov_rad / 2.0)
        fy = fx
        cx = mw / 2.0
        cy = mh / 2.0

    sub = filtered[::stride, ::stride]
    vs_idx, us_idx = np.nonzero(sub)
    if us_idx.size < 8:
        return None
    us = (us_idx * stride).astype(np.float32)
    vs = (vs_idx * stride).astype(np.float32)

    bx = -(vs - cy) / fy
    by = -(us - cx) / fx
    bz = -np.ones_like(bx)

    cr, sr = math.cos(roll_rad), math.sin(roll_rad)
    cp, sp = math.cos(pitch_rad), math.sin(pitch_rad)
    cy_, sy_ = math.cos(yaw_rad), math.sin(yaw_rad)

    x1 = bx
    y1 = cr * by - sr * bz
    z1 = sr * by + cr * bz
    x2 = cp * x1 + sp * z1
    y2 = y1
    z2 = -sp * x1 + cp * z1
    dx = cy_ * x2 - sy_ * y2
    dy = sy_ * x2 + cy_ * y2
    dz = z2

    valid_ray = dz < -0.30
    if int(np.count_nonzero(valid_ray)) < 8:
        return None
    dx, dy, dz = dx[valid_ray], dy[valid_ray], dz[valid_ray]
    us, vs = us[valid_ray], vs[valid_ray]

    ox, oy, oz = _rotate_body_to_enu(
        roll_rad, pitch_rad, yaw_rad,
        float(cam_offset_body_m[0]), float(cam_offset_body_m[1]), float(cam_offset_body_m[2]),
    )
    cam_x = float(camera_world_xyz[0]) + ox
    cam_y = float(camera_world_xyz[1]) + oy
    cam_z = float(camera_world_xyz[2]) + oz

    canopy_z = float(home_z_m) + float(canopy_height_m)
    z_plane = canopy_z
    if depth_m is not None and depth_m.size > 0:
        dh, dw = depth_m.shape[:2]
        u_d = np.clip(np.round(us * (dw / float(mw))).astype(np.int32), 0, dw - 1)
        v_d = np.clip(np.round(vs * (dh / float(mh))).astype(np.int32), 0, dh - 1)
        ds = depth_m[v_d, u_d]
        good_d = np.isfinite(ds) & (ds > 0.5) & (ds < 24.0)
        if int(np.count_nonzero(good_d)) >= 12:
            est_z = float(np.median(cam_z + ds[good_d] * dz[good_d]))
            if (home_z_m + 0.15) <= est_z <= (home_z_m + 1.60):
                z_plane = est_z

    if cam_z - z_plane < 1.2:
        return None
    t = (z_plane - cam_z) / dz
    wx = cam_x + t * dx
    wy = cam_y + t * dy

    pts = np.column_stack((wx, wy))
    cell_m = 0.5
    xmin_all, ymin_all = float(np.min(wx)), float(np.min(wy))
    xmax_all, ymax_all = float(np.max(wx)), float(np.max(wy))
    gw = int(math.ceil((xmax_all - xmin_all) / cell_m)) + 5
    gh = int(math.ceil((ymax_all - ymin_all) / cell_m)) + 5
    if gw > 220 or gh > 220 or gw <= 0 or gh <= 0:
        return None
    grid = np.zeros((gh, gw), dtype=np.uint8)
    ix = np.clip(np.floor((wx - xmin_all) / cell_m).astype(np.int32) + 2, 0, gw - 1)
    iy = np.clip(np.floor((wy - ymin_all) / cell_m).astype(np.int32) + 2, 0, gh - 1)
    grid[iy, ix] = 255
    # Bridge ONLY East-West 1.2m aisle gaps between the 3 parallel rows; never bridge North-South patches
    bridged = cv2.dilate(grid, cv2.getStructuringElement(cv2.MORPH_RECT, (5, 1)))
    n_lbl, lbl_map = cv2.connectedComponents(bridged)

    patches: List[Dict[str, Any]] = []
    pt_lbl = lbl_map[iy, ix]
    for lbl in range(1, n_lbl):
        sel = pt_lbl == lbl
        if int(np.count_nonzero(sel)) < 8:
            continue
        px_s = pts[sel, 0]
        py_s = pts[sel, 1]
        x0, x1 = float(np.percentile(px_s, 2)), float(np.percentile(px_s, 98))
        y0, y1 = float(np.percentile(py_s, 2)), float(np.percentile(py_s, 98))
        cx_i = np.floor(px_s / cell_m).astype(np.int32)
        cy_i = np.floor(py_s / cell_m).astype(np.int32)
        uniq_cells = np.unique(np.column_stack((cx_i, cy_i)), axis=0).tolist()
        patches.append({
            "world_xyz_m": [round((x0 + x1) / 2.0, 3), round((y0 + y1) / 2.0, 3), round(max(0.0, z_plane), 3)],
            "bbox_xy": [round(x0, 2), round(x1, 2), round(y0, 2), round(y1, 2)],
            "area_m2": round(max(0.5, (x1 - x0) * (y1 - y0)), 1),
            "cells_05m": uniq_cells,
            "pixel_count": int(px_s.size),
        })
    if not patches:
        return None
    return {"patches": patches, "z_plane": round(z_plane, 3)}


class DiseaseAreaMapper:
    """Multi-frame occupancy-grid fusion (0.5m cells, hits>=2) for tight diseased-area bboxes."""

    def __init__(self, cell_m: float = 0.5, merge_gap_m: float = 1.5, min_cell_hits: int = 2):
        self.cell_m = float(cell_m)
        self.merge_gap_m = float(merge_gap_m)
        self.min_cell_hits = int(min_cell_hits)
        self._areas: List[Dict[str, Any]] = []
        self._next_id = 1

    def update_patch(
        self,
        patch: Dict[str, Any],
        confidence: float,
        stamp_ns: int,
        severity: str = "mild",
        color_label: str = "YELLOW",
        spray_level: str = "MEDIUM",
        spray_rate_ml_s: float = 25.0,
        spray_duration_s: float = 2.5,
    ) -> None:
        bx0, bx1, by0, by1 = [float(v) for v in patch["bbox_xy"]]
        cx = (bx0 + bx1) / 2.0
        cy = (by0 + by1) / 2.0
        cells = patch.get("cells_05m") or []
        if not cells:
            return

        best = None
        best_dist = float("inf")
        for a in self._areas:
            if a["severity"] != severity:
                continue
            ax0, ax1, ay0, ay1 = a["bbox_xy"]
            acx, acy = a["world_xyz_m"][0], a["world_xyz_m"][1]
            overlap = (
                bx0 <= ax1 + self.merge_gap_m and bx1 >= ax0 - self.merge_gap_m
                and by0 <= ay1 + self.merge_gap_m and by1 >= ay0 - self.merge_gap_m
            )
            dist = math.hypot(cx - acx, cy - acy)
            if (overlap or dist <= 5.5) and dist < best_dist:
                nx0, nx1 = min(ax0, bx0), max(ax1, bx1)
                ny0, ny1 = min(ay0, by0), max(ay1, by1)
                if (nx1 - nx0) <= 10.5 and (ny1 - ny0) <= 11.5:
                    best = a
                    best_dist = dist

        if best is None:
            aid = f"area_{self._next_id:02d}"
            self._next_id += 1
            best = {
                "target_id": aid,
                "cells": {},
                "world_xyz_m": [round(cx, 2), round(cy, 2), 0.0],
                "bbox_xy": [round(bx0, 2), round(bx1, 2), round(by0, 2), round(by1, 2)],
                "area_m2": round(max(1.0, (bx1 - bx0) * (by1 - by0)), 1),
                "confidence": round(float(confidence), 3),
                "severity": severity,
                "color_label": color_label,
                "spray_level": spray_level,
                "spray_rate_ml_s": float(spray_rate_ml_s),
                "spray_duration_s": float(spray_duration_s),
                "hits": 0,
                "last_seen_ns": stamp_ns,
            }
            self._areas.append(best)

        cdict = best["cells"]
        for ix, iy in cells:
            key = (int(ix), int(iy))
            cdict[key] = cdict.get(key, 0) + 1
        best["hits"] += 1
        best["last_seen_ns"] = stamp_ns
        best["confidence"] = round(max(best["confidence"], float(confidence)), 3)

        solid = [k for k, cnt in cdict.items() if cnt >= self.min_cell_hits]
        if len(solid) < 6:
            solid = list(cdict.keys())
        xs = [(k[0] + 0.5) * self.cell_m for k in solid]
        ys = [(k[1] + 0.5) * self.cell_m for k in solid]
        half = self.cell_m / 2.0
        nbx0, nbx1 = min(xs) - half, max(xs) + half
        nby0, nby1 = min(ys) - half, max(ys) + half
        best["bbox_xy"] = [round(nbx0, 2), round(nbx1, 2), round(nby0, 2), round(nby1, 2)]
        best["world_xyz_m"] = [round((nbx0 + nbx1) / 2.0, 2), round((nby0 + nby1) / 2.0, 2), 0.0]
        best["area_m2"] = round(max(1.0, (nbx1 - nbx0) * (nby1 - nby0)), 1)

    def get_confirmed_areas(self, min_hits: int = 2) -> List[Dict[str, Any]]:
        out: List[Dict[str, Any]] = []
        for a in self._areas:
            if a["hits"] < min_hits:
                continue
            out.append({
                "target_id": a["target_id"],
                "world_xyz_m": list(a["world_xyz_m"]),
                "bbox_xy": list(a["bbox_xy"]),
                "area_m2": float(a["area_m2"]),
                "confidence": float(a["confidence"]),
                "severity": a["severity"],
                "color_label": a["color_label"],
                "spray_level": a["spray_level"],
                "spray_rate_ml_s": float(a["spray_rate_ml_s"]),
                "spray_duration_s": float(a["spray_duration_s"]),
                "hits": int(a["hits"]),
            })
        return out




def detect_tall_obstacles_from_depth(
    depth_m: Optional[np.ndarray],
    camera_world_xyz: List[float],
    home_z_m: float = 0.0,
    yaw_rad: float = 0.0,
    hfov_rad: float = 1.21,
    roll_rad: float = 0.0,
    pitch_rad: float = 0.0,
    intrinsics: Optional[Tuple[float, float, float, float]] = None,
    min_obs_height_m: float = 1.20,
    stride: int = 4,
) -> List[List[float]]:
    """Detect trees & low obstacles (z>=1.20m above field ground) from downward D435i depth."""
    if depth_m is None or depth_m.size == 0:
        return []
    if abs(roll_rad) > math.radians(14.0) or abs(pitch_rad) > math.radians(14.0):
        return []
    stride = min(int(stride), 4)
    dh, dw = depth_m.shape[:2]
    if intrinsics is not None and intrinsics[0] > 1.0 and intrinsics[1] > 1.0:
        fx, fy, cx, cy = intrinsics
    else:
        fx = (dw / 2.0) / math.tan(hfov_rad / 2.0)
        fy = fx
        cx = dw / 2.0
        cy = dh / 2.0

    sub_d = depth_m[::stride, ::stride]
    valid = np.isfinite(sub_d) & (sub_d > 1.0) & (sub_d < 22.0)
    if int(np.count_nonzero(valid)) < 6:
        return []
    vs_i, us_i = np.nonzero(valid)
    ds = sub_d[vs_i, us_i]
    us = (us_i * stride).astype(np.float32)
    vs = (vs_i * stride).astype(np.float32)

    # Auto-correct if Gazebo depth_image encodes Euclidean range instead of planar Z
    rx = (us - cx) / fx
    ry = (vs - cy) / fy
    r_sq = rx * rx + ry * ry
    center_m = r_sq < 0.04
    outer_m = r_sq > 0.25
    if int(np.count_nonzero(center_m)) >= 8 and int(np.count_nonzero(outer_m)) >= 8:
        med_c = float(np.median(ds[center_m]))
        med_o = float(np.median(ds[outer_m]))
        if med_c > 2.0 and med_o > med_c * 1.12:
            ds = ds / np.sqrt(1.0 + r_sq)

    bx = -(vs - cy) * ds / fy + 0.095
    by = -(us - cx) * ds / fx
    bz = -ds - 0.025

    cr, sr = math.cos(roll_rad), math.sin(roll_rad)
    cp, sp = math.cos(pitch_rad), math.sin(pitch_rad)
    cy_, sy_ = math.cos(yaw_rad), math.sin(yaw_rad)
    x1, y1, z1 = bx, cr * by - sr * bz, sr * by + cr * bz
    x2, y2, z2 = cp * x1 + sp * z1, y1, -sp * x1 + cp * z1
    wx = float(camera_world_xyz[0]) + (cy_ * x2 - sy_ * y2)
    wy = float(camera_world_xyz[1]) + (sy_ * x2 + cy_ * y2)
    wz = float(camera_world_xyz[2]) + z2

    # Field ground is z=0.0m (crops are 0.85m); do not add main_pad offset (0.35m) to obstacle cutoff
    ground_z = 0.0 if abs(float(home_z_m)) <= 0.6 else float(home_z_m)
    eff_min_h = min(float(min_obs_height_m), 1.12)
    tall = (wz >= ground_z + eff_min_h) & (wz <= float(camera_world_xyz[2]) - 1.2)
    if int(np.count_nonzero(tall)) < 4:
        return []
    tx, ty, tz = wx[tall], wy[tall], (wz[tall] - ground_z)
    cx_i = np.floor(tx).astype(np.int32)
    cy_i = np.floor(ty).astype(np.int32)
    cells, counts = np.unique(np.column_stack((cx_i, cy_i)), axis=0, return_counts=True)
    out: List[List[float]] = []
    for (gx, gy), cnt in zip(cells, counts):
        if int(cnt) >= 2:
            cell_z = tz[(cx_i == gx) & (cy_i == gy)]
            z_top = float(np.percentile(cell_z, 90)) if cell_z.size > 0 else 4.5
            out.append([round(float(gx) + 0.5, 1), round(float(gy) + 0.5, 1), round(z_top, 2)])
    return out


class TargetClusterTracker:
    """Spatial deduplication & EMA clustering with variable-rate severity tracking."""

    def __init__(
        self,
        cluster_radius_m: float = 6.5,
        min_confirm_frames: int = 2,
        ema_alpha: float = 0.25,
    ):
        self.cluster_radius_m = float(cluster_radius_m)
        self.min_confirm_frames = int(min_confirm_frames)
        self.ema_alpha = float(ema_alpha)
        self._clusters: List[Dict[str, Any]] = []
        self._next_id = 1

    def update(
        self,
        world_xyz_m: List[float],
        confidence: float,
        pixel_ratio: float,
        stamp_ns: int,
        severity: str = "mild",
        color_label: str = "YELLOW",
        spray_level: str = "MEDIUM",
        spray_rate_ml_s: float = 25.0,
        spray_duration_s: float = 2.5,
    ) -> Optional[Dict[str, Any]]:
        wx, wy, wz = float(world_xyz_m[0]), float(world_xyz_m[1]), float(world_xyz_m[2])
        best_cluster = None
        best_dist = float("inf")
        for c in self._clusters:
            dist = math.hypot(wx - c["world_xyz_m"][0], wy - c["world_xyz_m"][1])
            if dist <= self.cluster_radius_m and dist < best_dist:
                best_dist = dist
                best_cluster = c

        if best_cluster is None:
            cid = f"rgbd_plot_{self._next_id:02d}"
            self._next_id += 1
            best_cluster = {
                "target_id": cid,
                "world_xyz_m": [round(wx, 3), round(wy, 3), round(wz, 3)],
                "confidence": round(float(confidence), 3),
                "pixel_ratio": round(float(pixel_ratio), 5),
                "severity": severity,
                "color_label": color_label,
                "spray_level": spray_level,
                "spray_rate_ml_s": float(spray_rate_ml_s),
                "spray_duration_s": float(spray_duration_s),
                "hits": 1,
                "last_seen_ns": stamp_ns,
            }
            self._clusters.append(best_cluster)
        else:
            a = self.ema_alpha
            old = best_cluster["world_xyz_m"]
            best_cluster["world_xyz_m"] = [
                round((1.0 - a) * old[0] + a * wx, 3),
                round((1.0 - a) * old[1] + a * wy, 3),
                round((1.0 - a) * old[2] + a * wz, 3),
            ]
            best_cluster["confidence"] = round(max(best_cluster["confidence"], float(confidence)), 3)
            best_cluster["pixel_ratio"] = round(max(best_cluster["pixel_ratio"], float(pixel_ratio)), 5)
            # Upgrade to severe if any observation confirms red severe disease
            if severity == "severe":
                best_cluster["severity"] = "severe"
                best_cluster["color_label"] = "RED"
                best_cluster["spray_level"] = "HIGH"
                best_cluster["spray_rate_ml_s"] = max(best_cluster["spray_rate_ml_s"], float(spray_rate_ml_s))
                best_cluster["spray_duration_s"] = max(best_cluster["spray_duration_s"], float(spray_duration_s))
            best_cluster["hits"] += 1
            best_cluster["last_seen_ns"] = stamp_ns

        if best_cluster["hits"] >= self.min_confirm_frames:
            return dict(best_cluster)
        return None

    def get_confirmed_targets(self, camera_world_xyz: List[float], source: str) -> List[Dict[str, Any]]:
        cx, cy, cz = float(camera_world_xyz[0]), float(camera_world_xyz[1]), float(camera_world_xyz[2])
        out: List[Dict[str, Any]] = []
        for c in self._clusters:
            if c["hits"] < self.min_confirm_frames:
                continue
            tx, ty, tz = c["world_xyz_m"]
            out.append({
                "target_id": c["target_id"],
                "confidence": c["confidence"],
                "severity": c["severity"],
                "color_label": c["color_label"],
                "spray_level": c["spray_level"],
                "spray_rate_ml_s": c["spray_rate_ml_s"],
                "spray_duration_s": c["spray_duration_s"],
                "world_xyz_m": [round(tx, 3), round(ty, 3), round(tz, 3)],
                "relative_xyz_m": [round(tx - cx, 3), round(ty - cy, 3), round(tz - cz, 3)],
                "pixel_ratio": c["pixel_ratio"],
                "cluster_hits": c["hits"],
                "source": source,
            })
        return out
