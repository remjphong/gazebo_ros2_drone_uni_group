"""ROS 2 node for Decision Module A (S02 v3: Reactive Safety, Recovery, and Spot Variable-Rate Spraying)."""

import json
import math
import time
from typing import Any, Dict, List, Optional, Tuple

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from .decision_engine import DecisionEngine
from .decision_types import Decision, HOLD_POSITION, SPRAY_TARGET

RETURN_TO_LAUNCH = "RETURN_TO_LAUNCH"
CONTINUE_TO_WAYPOINT = "CONTINUE_TO_WAYPOINT"


class SpotSprayCoordinator:
    """Coordinates reactive LiDAR safety, post-impact recovery, and spot variable-rate spraying:
      - RED (severe)    -> spray_level=HIGH,   45 ml/s, 4.0 s (~180 ml), 2.5 m AGL
      - YELLOW (mild)   -> spray_level=MEDIUM, 25 ml/s, 2.5 s (~62.5 ml), 2.8 m AGL
    Sprays directly over the detected diseased spot (no perimeter orbit), then moves on or RTLs.
    """

    def __init__(
        self,
        spray_arrive_radius_m: float = 3.5,
        completed_plot_radius_m: float = 6.5,
        min_tank_percent_to_spray: float = 5.0,
    ):
        self.spray_arrive_radius_m = float(spray_arrive_radius_m)
        self.completed_plot_radius_m = float(completed_plot_radius_m)
        self.min_tank_percent_to_spray = float(min_tank_percent_to_spray)

        self.active_spray_target: Optional[str] = None
        self.active_spray_center_xyz: Optional[List[float]] = None
        self.active_spray_severity: str = "severe"
        self.active_spray_color: str = "RED"
        self.active_spray_level: str = "HIGH"
        self.active_spray_rate_ml_s: float = 45.0
        self.active_spray_duration_s: float = 4.0
        self.active_spray_agl_m: float = 2.5
        self.spray_started_at: Optional[float] = None
        self.spray_hover_reached_at: Optional[float] = None

        self.completed_targets: set[str] = set()
        self.completed_centers_xy: List[Tuple[float, float]] = []
        self.service_state: str = "NONE"  # NONE | RTB_SERVICE | RECHARGING | FAST_RESUME
        self.resume_checkpoint_enu: Optional[List[float]] = None
        self.service_cycles: int = 0
        self.fast_resume_sent: bool = False
        self.service_refill_tank: bool = True
        self.mission_phase: str = "SCOUT"  # SCOUT | PREPARE_SPRAY | SPRAY | DONE
        self.scouted_targets: List[Dict[str, Any]] = []
        self.spray_queue: List[Dict[str, Any]] = []
        self.spray_queue_idx: int = 0
        self._last_spray_plan_tid: Optional[str] = None
        self.active_explore_idx: Optional[int] = None
        self.explore_wps: List[List[float]] = []
        self.explore_wp_idx: int = 0
        self.explore_started_at: Optional[float] = None
        self.tour_preview_sent: bool = False

    def is_target_completed(self, target_id: str, world_xyz: Optional[List[float]] = None) -> bool:
        if target_id and target_id in self.completed_targets:
            return True
        if isinstance(world_xyz, list) and len(world_xyz) >= 2:
            tx, ty = float(world_xyz[0]), float(world_xyz[1])
            for cx, cy in self.completed_centers_xy:
                if math.hypot(tx - cx, ty - cy) <= self.completed_plot_radius_m:
                    return True
        return False

    def _sync_scouted_area(self, area_dict: Dict[str, Any]) -> None:
        """Sync exact ray-projected disease area from perception (no drone-pose drift!)."""
        tid = str(area_dict.get("target_id", ""))
        txyz = area_dict.get("world_xyz_m")
        bbox = area_dict.get("bbox_xy")
        if not tid or not isinstance(txyz, list) or len(txyz) < 2 or not isinstance(bbox, list) or len(bbox) < 4:
            return
        cx, cy = float(txyz[0]), float(txyz[1])
        # Keep strictly inside exact 50x50m garden bounds [-25, 25] x [-45, 5]
        if cx < -26.5 or cx > 26.5 or cy < -46.5 or cy > 6.5:
            return
        bx0, bx1, by0, by1 = [float(v) for v in bbox[:4]]
        bx0, bx1 = max(-25.5, bx0), min(25.5, bx1)
        by0, by1 = max(-45.5, by0), min(5.5, by1)
        if bx1 - bx0 < 0.5 or by1 - by0 < 0.5:
            return
        sev = str(area_dict.get("severity") or "severe").lower()
        area_m2 = round((bx1 - bx0) * (by1 - by0), 1)
        center = [round((bx0 + bx1) / 2.0, 2), round((by0 + by1) / 2.0, 2), 0.0]

        for existing in self.scouted_targets:
            if existing["target_id"] == tid:
                existing["bbox_xy"] = [round(bx0, 2), round(bx1, 2), round(by0, 2), round(by1, 2)]
                existing["world_xyz_m"] = center
                existing["area_m2"] = area_m2
                existing["severity"] = sev
                return
            if existing["severity"] == sev:
                ex0, ex1, ey0, ey1 = existing["bbox_xy"]
                if bx0 <= ex1 + 1.5 and bx1 >= ex0 - 1.5 and by0 <= ey1 + 1.5 and by1 >= ey0 - 1.5:
                    nx0, nx1 = min(ex0, bx0), max(ex1, bx1)
                    ny0, ny1 = min(ey0, by0), max(ey1, by1)
                    if (nx1 - nx0) <= 10.5 and (ny1 - ny0) <= 11.5:
                        existing["bbox_xy"] = [round(nx0, 2), round(nx1, 2), round(ny0, 2), round(ny1, 2)]
                        existing["world_xyz_m"] = [round((nx0 + nx1) / 2.0, 2), round((ny0 + ny1) / 2.0, 2), 0.0]
                        existing["area_m2"] = round((nx1 - nx0) * (ny1 - ny0), 1)
                        return

        self.scouted_targets.append({
            "target_id": tid,
            "world_xyz_m": center,
            "bbox_xy": [round(bx0, 2), round(bx1, 2), round(by0, 2), round(by1, 2)],
            "area_m2": area_m2,
            "severity": sev,
            "explored": True,
            "sprayed": False,
        })

    @staticmethod
    def _build_area_spray_wps(bbox_xy: List[float], swath_m: float = 2.8) -> List[List[float]]:
        x0, x1, y0, y1 = [float(v) for v in bbox_xy]
        in_x0 = x0 + 0.9 if (x1 - x0) > 2.4 else (x0 + x1) / 2.0
        in_x1 = x1 - 0.9 if (x1 - x0) > 2.4 else (x0 + x1) / 2.0
        in_y0 = y0 + 0.6 if (y1 - y0) > 1.8 else (y0 + y1) / 2.0
        in_y1 = y1 - 0.6 if (y1 - y0) > 1.8 else (y0 + y1) / 2.0
        width = max(0.0, in_x1 - in_x0)
        # 3 lanes over ~6m span hit the 3 parallel crop rows dead center (-3, 0, +3m)
        n_lanes = max(1, min(3, int(round(width / max(1.0, swath_m))) + 1)) if width > 1.0 else 1
        wps: List[List[float]] = []
        for i in range(n_lanes):
            frac = 0.5 if n_lanes == 1 else i / float(n_lanes - 1)
            lx = in_x0 + frac * width
            if i % 2 == 0:
                wps.append([round(lx, 2), round(in_y0, 2)])
                wps.append([round(lx, 2), round(in_y1, 2)])
            else:
                wps.append([round(lx, 2), round(in_y1, 2)])
                wps.append([round(lx, 2), round(in_y0, 2)])
        return wps

    @staticmethod
    def _optimize_tsp_order(start_xy: Tuple[float, float], targets: List[Dict[str, Any]]) -> List[Dict[str, Any]]:
        if len(targets) <= 1:
            return list(targets)
        # Nearest-Neighbor construction
        unvisited = list(targets)
        order: List[Dict[str, Any]] = []
        cx, cy = start_xy
        while unvisited:
            best_i = min(
                range(len(unvisited)),
                key=lambda i: math.hypot(unvisited[i]["world_xyz_m"][0] - cx, unvisited[i]["world_xyz_m"][1] - cy),
            )
            nxt = unvisited.pop(best_i)
            order.append(nxt)
            cx, cy = nxt["world_xyz_m"][0], nxt["world_xyz_m"][1]
        # 2-Opt refinement
        def _route_len(seq: List[Dict[str, Any]]) -> float:
            pts = [start_xy] + [(t["world_xyz_m"][0], t["world_xyz_m"][1]) for t in seq] + [start_xy]
            return sum(math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]) for i in range(len(pts) - 1))
        improved = True
        while improved and len(order) >= 3:
            improved = False
            best_d = _route_len(order)
            for i in range(len(order) - 1):
                for j in range(i + 1, len(order)):
                    cand = order[:i] + list(reversed(order[i:j + 1])) + order[j + 1:]
                    d = _route_len(cand)
                    if d + 1e-3 < best_d:
                        order = cand
                        best_d = d
                        improved = True
        return order

    def mark_completed(self, target_id: str, world_xyz: Optional[List[float]] = None) -> None:
        if target_id:
            self.completed_targets.add(target_id)
        if isinstance(world_xyz, list) and len(world_xyz) >= 2:
            self.completed_centers_xy.append((float(world_xyz[0]), float(world_xyz[1])))

    @staticmethod
    def _spot_ned(target_xyz: List[float], home_enu: List[float], agl_m: float) -> Dict[str, float]:
        return {
            "north_m": round(float(target_xyz[1]) - float(home_enu[1]), 3),
            "east_m": round(float(target_xyz[0]) - float(home_enu[0]), 3),
            "down_m": round(-abs(float(agl_m)), 3),
        }

    def _dose_from_target(self, target_dict: Optional[Dict[str, Any]], live_det: Optional[Dict[str, Any]]) -> Tuple[str, str, str, float, float, float]:
        sev = str((target_dict or {}).get("severity") or (live_det or {}).get("severity") or "severe").lower()
        if sev == "mild":
            return "mild", "YELLOW", "MEDIUM", 25.0, 2.5, 2.8
        return "severe", "RED", "HIGH", 45.0, 4.0, 2.5

    @staticmethod
    def _cluster_mapped_obstacles(
        obs_xy: List[List[float]],
        link_dist: float = 4.2,
        pad_m: float = 0.6,
        max_rad_m: float = 3.2,
    ) -> List[Tuple[float, float, float]]:
        n = len(obs_xy)
        if n == 0:
            return []
        vis = [False] * n
        clusters: List[Tuple[float, float, float]] = []
        for i in range(n):
            if vis[i]:
                continue
            q = [i]
            vis[i] = True
            pts: List[Tuple[float, float]] = []
            while q:
                idx = q.pop()
                cx0, cy0 = float(obs_xy[idx][0]), float(obs_xy[idx][1])
                pts.append((cx0, cy0))
                for j in range(n):
                    if not vis[j]:
                        if math.hypot(float(obs_xy[j][0]) - cx0, float(obs_xy[j][1]) - cy0) <= link_dist:
                            vis[j] = True
                            q.append(j)
            mx = sum(p[0] for p in pts) / len(pts)
            my = sum(p[1] for p in pts) / len(pts)
            rad = max((math.hypot(p[0] - mx, p[1] - my) for p in pts), default=0.35)
            clusters.append((mx, my, min(max_rad_m, rad + pad_m)))
        return clusters

    def _sanitize_spray_wps(
        self,
        wps: List[List[float]],
        obs_xy: List[List[float]],
        bbox_xy: List[float],
        buffer_m: float = 1.8,
    ) -> List[List[float]]:
        if not obs_xy or not wps:
            return wps
        clusters = self._cluster_mapped_obstacles(obs_xy)
        bx0, bx1, by0, by1 = [float(v) for v in bbox_xy]
        out: List[List[float]] = []
        for wp in wps:
            x, y = float(wp[0]), float(wp[1])
            blocked = False
            for ox, oy, orad in clusters:
                min_r = orad + buffer_m
                d = math.hypot(x - ox, y - oy)
                if d < min_r:
                    ux, uy = ((x - ox) / d, (y - oy) / d) if d > 1e-3 else (1.0, 0.0)
                    nx, ny = ox + ux * (min_r + 0.35), oy + uy * (min_r + 0.35)
                    if (bx0 - 1.5 <= nx <= bx1 + 1.5) and (by0 - 1.5 <= ny <= by1 + 1.5):
                        x, y = nx, ny
                    else:
                        blocked = True
                        break
            if not blocked:
                out.append([round(x, 2), round(y, 2)])
        return out if out else wps

    def _detour_around_obstacles(
        self,
        cur_xy: Tuple[float, float],
        tgt_xy: Tuple[float, float],
        obs_xy: List[List[float]],
        buffer_m: float = 1.6,
        link_dist: float = 4.2,
        pad_m: float = 0.6,
        max_rad_m: float = 3.2,
    ) -> Optional[List[float]]:
        if not obs_xy:
            return None
        clusters = self._cluster_mapped_obstacles(obs_xy, link_dist=link_dist, pad_m=pad_m, max_rad_m=max_rad_m)
        ax, ay = float(cur_xy[0]), float(cur_xy[1])
        bx, by = float(tgt_xy[0]), float(tgt_xy[1])
        vx, vy = bx - ax, by - ay
        l2 = vx * vx + vy * vy
        if l2 < 0.25:
            return None
        best_obs = None
        best_t = 2.0
        for ox, oy, orad in clusters:
            safe_r = orad + buffer_m
            t = max(0.0, min(1.0, ((ox - ax) * vx + (oy - ay) * vy) / l2))
            d_seg = math.hypot(ox - (ax + t * vx), oy - (ay + t * vy))
            if d_seg < safe_r and 0.02 < t < 0.98 and t < best_t:
                best_t = t
                best_obs = (ox, oy, safe_r)
        if best_obs is None:
            return None
        ox, oy, safe_r = best_obs
        L = max(1e-6, math.sqrt(l2))
        nx, ny = -vy / L, vx / L
        c1 = (ox + nx * (safe_r + 0.7), oy + ny * (safe_r + 0.7))
        c2 = (ox - nx * (safe_r + 0.7), oy - ny * (safe_r + 0.7))
        d1 = math.hypot(c1[0] - ax, c1[1] - ay) + math.hypot(c1[0] - bx, c1[1] - by)
        d2 = math.hypot(c2[0] - ax, c2[1] - ay) + math.hypot(c2[0] - bx, c2[1] - by)
        chosen = c1 if d1 <= d2 else c2
        return [round(chosen[0], 2), round(chosen[1], 2)]


    @staticmethod
    def _pt_blocked_in_band(pt_xy: List[float], obs_xy: List[List[float]], buffer_m: float = 1.15) -> bool:
        px, py = float(pt_xy[0]), float(pt_xy[1])
        for o in obs_xy:
            if len(o) >= 2 and math.hypot(px - float(o[0]), py - float(o[1])) < buffer_m:
                return True
        return False

    def _choose_spray_altitude_and_obs(
        self,
        pt_xy: List[float],
        base_agl: float,
        obs_by_band: Dict[str, List[List[float]]],
        fallback_obs_xy: List[List[float]],
        locked_mode: Optional[str] = None,
    ) -> Tuple[float, List[List[float]], str]:
        if not obs_by_band or "spray" not in obs_by_band:
            return base_agl, fallback_obs_xy, "SPRAY"
        b_under = obs_by_band.get("under") or []
        b_spray = obs_by_band.get("spray") or []
        b_over = obs_by_band.get("over") or []

        # Giu khoa do cao cho diem hien tai (chong nhap nho len/xuong), chi chuyen tang neu tang da khoa thuc su bi chan
        if locked_mode == "UNDER":
            if not self._pt_blocked_in_band(pt_xy, b_under, buffer_m=0.95):
                return 1.65, b_under, "UNDER"
            if not self._pt_blocked_in_band(pt_xy, b_over, buffer_m=1.05):
                return 6.5, b_over, "OVER"
            return 1.65, b_under, "UNDER_TRUNK"
        if locked_mode == "OVER":
            if not self._pt_blocked_in_band(pt_xy, b_over, buffer_m=1.05):
                return 6.5, b_over, "OVER"
            return base_agl, b_spray, "SPRAY"

        # 1) Neu do cao phun chuan (4.5m AGL) thoang -> phun binh thuong
        if not self._pt_blocked_in_band(pt_xy, b_spray, buffer_m=1.15):
            return base_agl, b_spray, "SPRAY"
        # 2) Bi tan cay thap che o 4.5m -> UU TIEN ha sau xuong 1.65m AGL (duoi tan 2.8m) de LiDAR quet than & phun sat goc
        if not self._pt_blocked_in_band(pt_xy, b_under, buffer_m=0.95):
            return 1.65, b_under, "UNDER"
        # 3) Neu duoi tan cung bi chan (trau / trung dung tam than cay) -> nang len 6.5m AGL phun phu tu tren xuong
        if not self._pt_blocked_in_band(pt_xy, b_over, buffer_m=1.05):
            return 6.5, b_over, "OVER"
        return base_agl, b_spray, "SPRAY_TRUNK"

    def evaluate_override(
        self,
        base_decision: Decision,
        drone: Dict[str, Any],
        navigation: Dict[str, Any],
        safety: Optional[Dict[str, Any]],
        perception: Optional[Dict[str, Any]],
        now_monotonic: float,
    ) -> Tuple[Decision, Dict[str, Any], Optional[Dict[str, Any]]]:
        extra: Dict[str, Any] = {
            "spray_mode": "NONE",
            "spray_level": "NONE",
            "spray_color": "NONE",
            "spray_rate_ml_s": 0.0,
            "spray_elapsed_s": 0.0,
            "spray_duration_s": 0.0,
            "reactive_override": False,
            "recovery_mode": False,
            "recommended_speed_mps": float(navigation.get("recommended_speed_mps", 2.5)),
            "current_task_vi": "Đang bay hành trình tới khu vực kiểm tra",
            "next_task_vi": "Quét camera tìm vùng cây sâu bệnh và phun thuốc tại chỗ",
        }
        replan_req: Optional[Dict[str, Any]] = None

        home_enu = drone.get("home_world_enu_m") or [56.0, -40.0, 0.35]
        pose_enu = drone.get("pose_world_enu") or home_enu
        tank_pct = float(drone.get("tank_percent", 100.0))
        bat_pct = float(drone.get("battery_percent", 100.0))
        drone_srv = str(drone.get("service_state", "NONE")).upper()
        nav_mode = str(navigation.get("nav_mode", "")).lower()
        nav_wps_pre = navigation.get("waypoints_world_enu_m") or []
        extra["service_state"] = self.service_state
        extra["service_rtb"] = False
        extra["service_cycles"] = self.service_cycles

        # 1. Post-impact recovery gate
        rec_state = str(drone.get("recovery_state", "NORMAL")).upper()
        if rec_state in ("STABILIZING", "RETREATING", "REPLAN_REQUESTED"):
            extra["recovery_mode"] = True
            extra["recommended_speed_mps"] = 1.0 if rec_state == "RETREATING" else 0.0
            extra["current_task_vi"] = f"Đang tự ổn định & phục hồi sau rung lắc ({rec_state})"
            extra["next_task_vi"] = "Tính lại đường bay an toàn và tiếp tục nhiệm vụ"
            req_replan = rec_state == "REPLAN_REQUESTED"
            dec = Decision(
                HOLD_POSITION,
                "CRITICAL",
                f"Post-impact recovery active ({rec_state})",
                request_replan=req_replan,
                spray_active=False,
            )
            if req_replan:
                replan_req = {
                    "request_type": "RECOVERY_REPLAN",
                    "route_id": navigation.get("route_id", "UNKNOWN"),
                    "reason": f"Post-impact recovery ({rec_state})",
                }
            return dec, extra, replan_req

        # 2. Reactive LiDAR safety gate
        if isinstance(safety, dict):
            s_level = str(safety.get("safety_level", "CLEAR")).upper()
            if isinstance(safety.get("recommended_speed_mps"), (int, float)):
                extra["recommended_speed_mps"] = min(
                    extra["recommended_speed_mps"], float(safety["recommended_speed_mps"])
                )
            if s_level == "EVADE" and isinstance(safety.get("evade_waypoint_ned"), dict):
                extra["reactive_override"] = True
                extra["recommended_speed_mps"] = 1.0
                extra["current_task_vi"] = f"Đang lùi tránh khẩn cấp vật cản ({safety.get('min_obstacle_dist_m')}m)"
                extra["next_task_vi"] = "Lập lại đường vòng tránh cây rồi bay tiếp"
                dec = Decision(
                    CONTINUE_TO_WAYPOINT,
                    "CRITICAL",
                    f"Reactive LiDAR EVADE (min_dist={safety.get('min_obstacle_dist_m')}m)",
                    target_waypoint=safety["evade_waypoint_ned"],
                    request_replan=True,
                    spray_active=False,
                )
                replan_req = {
                    "request_type": "REACTIVE_EVADE",
                    "route_id": navigation.get("route_id", "UNKNOWN"),
                    "reason": dec.reason,
                }
                return dec, extra, replan_req
            if s_level == "BRAKE":
                extra["reactive_override"] = True
                extra["recommended_speed_mps"] = 0.0
                extra["current_task_vi"] = f"Đang phanh khẩn cấp trước vật cản ({safety.get('min_obstacle_dist_m')}m)"
                extra["next_task_vi"] = "Chờ A* tìm đường vòng an toàn qua vật cản"
                dec = Decision(
                    HOLD_POSITION,
                    "HIGH",
                    f"Reactive LiDAR BRAKE (min_dist={safety.get('min_obstacle_dist_m')}m)",
                    request_replan=True,
                    spray_active=False,
                )
                replan_req = {
                    "request_type": "REACTIVE_BRAKE",
                    "route_id": navigation.get("route_id", "UNKNOWN"),
                    "reason": dec.reason,
                }
                return dec, extra, replan_req
            if s_level == "CAUTION":
                extra["current_task_vi"] = f"Đang bay chậm vòng tránh cây ({safety.get('min_obstacle_dist_m')}m)"

        # 2b. Full-field 2-Phase Demo (40m x 40m):
        #     Phase 1 SCOUT (0ml, 6.8m AGL, 8.0m/s + area outline trace)
        #     -> PREPARE_SPRAY (charge + 1000ml + TSP+A* full preview)
        #     -> Phase 2 PRECISION_SPRAY (8.0m/s A* transit + 1.5m/s full-area zigzag spray)
        if nav_mode == "coverage":
            live_det_cov = (perception or {}).get("live_detection") if isinstance(perception, dict) else None
            perc_targets_cov = (perception or {}).get("targets") or [] if isinstance(perception, dict) else []
            s_lvl_cov = str((safety or {}).get("safety_level", "CLEAR")).upper()
            extra["mission_phase"] = self.mission_phase
            extra["scouted_count"] = len(self.scouted_targets)
            extra["sprayed_count"] = len(self.completed_targets)
            extra["refill_tank"] = self.service_refill_tank
            extra["disease_areas"] = [
                {
                    "target_id": t["target_id"],
                    "world_xyz_m": list(t["world_xyz_m"]),
                    "bbox_xy": list(t["bbox_xy"]),
                    "area_m2": float(t["area_m2"]),
                    "severity": str(t["severity"]),
                    "explored": bool(t.get("explored", False)),
                    "sprayed": bool(t.get("sprayed", False)) or self.is_target_completed(t["target_id"], t["world_xyz_m"]),
                }
                for t in self.scouted_targets
            ]

            # Sync exact ray-projected diseased areas during Phase 1 (NEVER expand by drone pose!)
            if self.mission_phase == "SCOUT":
                perc_areas_cov = (perception or {}).get("disease_areas") or [] if isinstance(perception, dict) else []
                for area_item in perc_areas_cov:
                    self._sync_scouted_area(area_item)

            # Handle active RTB_SERVICE / RECHARGING / FAST_RESUME
            if self.service_state == "RTB_SERVICE":
                req_preview = None
                if self.mission_phase == "PREPARE_SPRAY" and not self.tour_preview_sent and self.spray_queue:
                    self.tour_preview_sent = True
                    req_preview = {
                        "request_type": "PREVIEW_SPRAY_TOUR",
                        "route_id": navigation.get("route_id", "UNKNOWN"),
                        "targets": self.spray_queue,
                        "reason": "Publish full optimal TSP+A* route preview for dashboard",
                    }
                if drone_srv == "RECHARGING_REFILLING":
                    self.service_state = "RECHARGING"
                elif drone_srv == "READY_TO_RESUME":
                    self.service_state = "FAST_RESUME" if self.mission_phase == "SCOUT" else "NONE"
                    self.fast_resume_sent = False
                    if self.mission_phase == "PREPARE_SPRAY":
                        self.mission_phase = "SPRAY"
                        self._last_spray_plan_tid = None
                else:
                    extra["service_state"] = "RTB_SERVICE"
                    extra["service_rtb"] = True
                    extra["refill_tank"] = self.service_refill_tank
                    extra["recommended_speed_mps"] = 2.2 if s_lvl_cov == "CAUTION" else 4.0
                    if self.mission_phase == "PREPARE_SPRAY":
                        total_m2 = sum(float(t.get("area_m2", 0.0)) for t in self.spray_queue)
                        extra["current_task_vi"] = f"Xong Pha 1 ({len(self.spray_queue)} vùng bệnh, ~{total_m2:.0f}m²) — bay nhanh về nạp thuốc"
                        extra["next_task_vi"] = "Sạc 100%, nạp 1000ml thuốc và bắt đầu Pha 2 phun phủ toàn bộ diện tích"
                    else:
                        extra["current_task_vi"] = f"Về bãi sạc/nạp (Pin {bat_pct:.0f}%, Thuốc {tank_pct:.0f}%)"
                        extra["next_task_vi"] = "Sạc đầy pin/thuốc rồi bay tốc độ tối đa quay lại phun nốt"
                    return Decision(RETURN_TO_LAUNCH, "HIGH", "Service RTB", spray_active=False), extra, req_preview

            if self.service_state == "RECHARGING":
                if drone_srv == "READY_TO_RESUME":
                    if self.mission_phase == "PREPARE_SPRAY":
                        self.mission_phase = "SPRAY"
                        self.service_state = "NONE"
                        self._last_spray_plan_tid = None
                    elif self.mission_phase == "SPRAY":
                        self.service_state = "NONE"
                        self._last_spray_plan_tid = None
                    else:
                        self.service_state = "FAST_RESUME"
                        self.fast_resume_sent = False
                else:
                    extra["service_state"] = "RECHARGING"
                    extra["service_rtb"] = True
                    extra["refill_tank"] = self.service_refill_tank
                    extra["recommended_speed_mps"] = 0.0
                    extra["current_task_vi"] = f"Đang sạc pin ({bat_pct:.0f}%) & nạp thuốc ({tank_pct:.0f}%) tại bãi đáp"
                    extra["next_task_vi"] = "Cất cánh tốc độ cao (4.0 m/s) chạy lộ trình tối ưu trên bản đồ"
                    return Decision(HOLD_POSITION, "HIGH", "Recharging and refilling at pad", spray_active=False), extra, None

            if self.service_state == "FAST_RESUME":
                ckpt = self.resume_checkpoint_enu
                d_ckpt = (
                    math.hypot(float(pose_enu[0]) - float(ckpt[0]), float(pose_enu[1]) - float(ckpt[1]))
                    if isinstance(ckpt, list) and len(ckpt) >= 2
                    else 0.0
                )
                if ckpt is None or d_ckpt <= 3.5:
                    self.service_state = "NONE"
                    self.resume_checkpoint_enu = None
                    self.fast_resume_sent = False
                else:
                    req_fast = None
                    if not self.fast_resume_sent:
                        self.fast_resume_sent = True
                        req_fast = {
                            "request_type": "FAST_RESUME",
                            "route_id": navigation.get("route_id", "UNKNOWN"),
                            "resume_point_enu": ckpt,
                            "reason": "Fast resume to scout checkpoint",
                        }
                    extra["service_state"] = "FAST_RESUME"
                    extra["recommended_speed_mps"] = 2.2 if s_lvl_cov == "CAUTION" else 4.0
                    extra["current_task_vi"] = f"Bay tốc độ cao (4.0 m/s) về điểm dừng Pha 1 (còn {d_ckpt:.1f}m)"
                    extra["next_task_vi"] = "Tiếp tục trinh sát nốt phần vườn còn lại"
                    return Decision(
                        CONTINUE_TO_WAYPOINT,
                        "MEDIUM",
                        f"Fast resume to scout checkpoint (dist={d_ckpt:.1f}m)",
                        target_waypoint=self._spot_ned(ckpt, home_enu, 11.8),
                        spray_active=False,
                    ), extra, req_fast

            # Smart RTB check (physics battery + distance to home, or empty tank during Phase 2)
            if self.mission_phase in ("SCOUT", "SPRAY") and self.service_state == "NONE":
                dist_home = math.hypot(float(pose_enu[0]) - float(home_enu[0]), float(pose_enu[1]) - float(home_enu[1]))
                smart_bat_threshold = min(38.0, max(20.0, 15.0 + dist_home * 0.14))
                need_bat = bat_pct <= smart_bat_threshold
                need_tank = (self.mission_phase == "SPRAY") and (tank_pct <= self.min_tank_percent_to_spray)
                if need_bat or need_tank:
                    exact_x = round(float(pose_enu[0]), 2)
                    exact_y = round(float(pose_enu[1]), 2)
                    self.resume_checkpoint_enu = [
                        exact_x,
                        exact_y,
                        round(max(float(home_enu[2]) + 5.5, float(pose_enu[2])), 2),
                    ]
                    # Pin exact mid-spray dry-tank position at current index so resume returns here without skipping
                    if (
                        self.mission_phase == "SPRAY"
                        and self.active_spray_target is not None
                        and self.spray_queue_idx < len(self.spray_queue)
                    ):
                        cur_sq = self.spray_queue[self.spray_queue_idx]
                        sq_wps = cur_sq.get("area_wps") or []
                        sq_idx = int(cur_sq.get("area_wp_idx", 0))
                        if 0 <= sq_idx < len(sq_wps):
                            nxt_x, nxt_y = float(sq_wps[sq_idx][0]), float(sq_wps[sq_idx][1])
                            if math.hypot(exact_x - nxt_x, exact_y - nxt_y) > 0.6:
                                sq_wps.insert(sq_idx, [exact_x, exact_y])
                                cur_sq["area_wps"] = sq_wps
                    self.service_state = "RTB_SERVICE"
                    self.service_cycles += 1
                    self.service_refill_tank = (self.mission_phase == "SPRAY")
                    self.active_spray_target = None
                    self.active_spray_center_xyz = None
                    self.spray_started_at = None
                    self.spray_hover_reached_at = None
                    self.active_explore_idx = None
                    why = "Pin yếu so với quãng đường về bãi" if need_bat else "Bình thuốc đã cạn"
                    extra["service_state"] = "RTB_SERVICE"
                    extra["service_rtb"] = True
                    extra["refill_tank"] = self.service_refill_tank
                    extra["recommended_speed_mps"] = 2.2 if s_lvl_cov == "CAUTION" else 4.0
                    extra["current_task_vi"] = f"{why} — lưu tiến độ & quay về bãi (lần {self.service_cycles})"
                    extra["next_task_vi"] = "Sạc/nạp đầy rồi bay tốc độ cao ra làm tiếp"
                    return Decision(RETURN_TO_LAUNCH, "HIGH", f"Smart service RTB ({why})", spray_active=False), extra, None

            # PHASE 1: SCOUT (0ml dry tank, 11.8m AGL, 4.0 m/s — full patches mapped cleanly in 1 pass)
            if self.mission_phase == "SCOUT":
                if len(nav_wps_pre) == 0:
                    if not self.scouted_targets:
                        self.mission_phase = "DONE"
                        extra["current_task_vi"] = "Đã quét hết vườn 40x40m, không có bệnh — quay về bãi đáp"
                        return Decision(RETURN_TO_LAUNCH, "MEDIUM", "Scout complete; no diseased plots found", spray_active=False), extra, None
                    self.spray_queue = self._optimize_tsp_order((float(home_enu[0]), float(home_enu[1])), self.scouted_targets)
                    for sq in self.spray_queue:
                        sq["area_wps"] = self._build_area_spray_wps(sq["bbox_xy"], swath_m=2.8)
                        sq["area_wp_idx"] = 0
                    self.spray_queue_idx = 0
                    self.tour_preview_sent = False
                    self.mission_phase = "PREPARE_SPRAY"
                    self.service_state = "RTB_SERVICE"
                    self.service_refill_tank = True
                    self.service_cycles += 1
                    extra["service_state"] = "RTB_SERVICE"
                    extra["service_rtb"] = True
                    extra["refill_tank"] = True
                    extra["recommended_speed_mps"] = 4.0
                    total_m2 = sum(float(t.get("area_m2", 0.0)) for t in self.spray_queue)
                    extra["current_task_vi"] = f"Xong Pha 1 ({len(self.spray_queue)} vùng, ~{total_m2:.0f}m²) — tối ưu TSP+A* & về nạp thuốc"
                    extra["next_task_vi"] = "Bắt đầu Pha 2 bay tốc độ cao phun kín từng vùng bệnh"
                    return Decision(
                        RETURN_TO_LAUNCH,
                        "HIGH",
                        f"Phase 1 scout complete ({len(self.spray_queue)} areas); returning to load tank",
                        spray_active=False,
                    ), extra, {
                        "request_type": "PREVIEW_SPRAY_TOUR",
                        "route_id": navigation.get("route_id", "UNKNOWN"),
                        "targets": self.spray_queue,
                        "reason": "Compute full optimal TSP+A* route for dashboard",
                    }

                extra["recommended_speed_mps"] = 2.2 if s_lvl_cov == "CAUTION" else 4.0
                extra["current_task_vi"] = f"Pha 1 Trinh sát không tải (4.0 m/s, 11.8m AGL) — đã vẽ {len(self.scouted_targets)} vùng bệnh"
                extra["next_task_vi"] = "Quét hết 40x40m, vẽ đường tối ưu lên bản đồ và về nạp thuốc"
                return Decision(
                    CONTINUE_TO_WAYPOINT,
                    "MEDIUM",
                    f"Phase 1 high-speed scouting ({len(self.scouted_targets)} areas mapped)",
                    target_waypoint=navigation.get("next_waypoint"),
                    spray_active=False,
                ), extra, None

            # PHASE 2: PRECISION AREA SPRAY (8.0m/s A* transit + 1.5m/s full-area zigzag spray)
            if self.mission_phase == "SPRAY":
                while self.spray_queue_idx < len(self.spray_queue):
                    t_cur = self.spray_queue[self.spray_queue_idx]
                    if self.is_target_completed(t_cur["target_id"], t_cur["world_xyz_m"]):
                        t_cur["sprayed"] = True
                        self.spray_queue_idx += 1
                    else:
                        break

                if self.spray_queue_idx >= len(self.spray_queue):
                    self.mission_phase = "DONE"
                    extra["service_rtb"] = False
                    extra["current_task_vi"] = f"Hoàn thành phun 100% ({len(self.completed_targets)}/{len(self.spray_queue)} vùng bệnh) — quay về bãi đáp"
                    extra["next_task_vi"] = "Hạ cánh và kết thúc demo"
                    return Decision(RETURN_TO_LAUNCH, "MEDIUM", "All disease areas sprayed; final RTL", spray_active=False), extra, None

                cur_t = self.spray_queue[self.spray_queue_idx]
                tid = cur_t["target_id"]
                mapped_obs_xy = navigation.get("mapped_obstacles_xy") or []
                obs_by_band = navigation.get("mapped_obstacles_by_band") or {}
                # Chi dich diem neu vat can dac xuyen suot ca 3 tang under+spray+over (than cay cao), giu 100% diem duoi tan
                b_u = obs_by_band.get("under") or []
                b_s = obs_by_band.get("spray") or []
                b_o = obs_by_band.get("over") or []
                solid_trunk_obs = [
                    o for o in b_u
                    if self._pt_blocked_in_band(o, b_s, buffer_m=0.9) and self._pt_blocked_in_band(o, b_o, buffer_m=0.9)
                ] if ("spray" in obs_by_band) else []
                area_wps = cur_t.get("area_wps") or self._build_area_spray_wps(cur_t["bbox_xy"], swath_m=2.8)
                if solid_trunk_obs and int(cur_t.get("_obs_sanitized_cnt", -1)) != len(solid_trunk_obs):
                    aw_cur = int(cur_t.get("area_wp_idx", 0))
                    done_part = area_wps[:aw_cur]
                    rem_part = self._sanitize_spray_wps(area_wps[aw_cur:], solid_trunk_obs, cur_t["bbox_xy"], buffer_m=1.0)
                    area_wps = done_part + rem_part
                    cur_t["_obs_sanitized_cnt"] = len(solid_trunk_obs)
                cur_t["area_wps"] = area_wps
                aw_idx = int(cur_t.get("area_wp_idx", 0))
                if aw_idx >= len(area_wps):
                    cur_t["sprayed"] = True
                    self.mark_completed(tid, cur_t["world_xyz_m"])
                    self.active_spray_target = None
                    self.spray_queue_idx += 1
                    return Decision(HOLD_POSITION, "MEDIUM", f"Completed spraying area {tid}", spray_active=False), extra, None

                entry_xy = area_wps[aw_idx]
                d_to_entry = math.hypot(float(pose_enu[0]) - float(entry_xy[0]), float(pose_enu[1]) - float(entry_xy[1]))

                # High-speed A* transit to the unsprayed area entry point
                expected_route_id = f"opt-spray-{tid}"
                if self.active_spray_target != tid and d_to_entry > 3.2:
                    if navigation.get("route_id") != expected_route_id:
                        req_plan = {
                            "request_type": "PLAN_SPRAY_TARGET",
                            "route_id": navigation.get("route_id", "UNKNOWN"),
                            "target_id": tid,
                            "target_world_xyz_m": [entry_xy[0], entry_xy[1], 0.0],
                            "reason": f"Optimal Phase-2 A* route to area {tid}",
                        }
                        extra["recommended_speed_mps"] = 0.0
                        extra["current_task_vi"] = f"Tính đường A* tối ưu tới vùng {tid} ({cur_t['area_m2']:.0f}m²)"
                        return Decision(HOLD_POSITION, "MEDIUM", f"Planning A* route to {tid}", spray_active=False), extra, req_plan

                    extra["recommended_speed_mps"] = 2.2 if s_lvl_cov == "CAUTION" else 4.0
                    extra["current_task_vi"] = (
                        f"Pha 2 bay hết công suất (4.0 m/s) tới vùng {tid} "
                        f"[{self.spray_queue_idx + 1}/{len(self.spray_queue)}] (còn {d_to_entry:.1f}m)"
                    )
                    extra["next_task_vi"] = f"Giảm tốc phun phủ kín {cur_t['area_m2']:.0f}m² vùng bệnh"
                    return Decision(
                        CONTINUE_TO_WAYPOINT,
                        "MEDIUM",
                        f"Phase 2 full-speed A* transit to {tid} (dist={d_to_entry:.1f}m)",
                        target_waypoint=navigation.get("next_waypoint") or self._spot_ned([entry_xy[0], entry_xy[1], 0.0], home_enu, 4.5),
                        spray_active=False,
                    ), extra, None

                # Inside diseased area -> slow variable-rate zigzag spraying across EVERY point of bbox_xy
                if self.active_spray_target != tid:
                    sev, color, level, rate_ml_s, _dur_s, agl_m = self._dose_from_target(cur_t, live_det_cov)
                    self.active_spray_target = tid
                    self.active_spray_center_xyz = list(cur_t["world_xyz_m"])
                    self.active_spray_severity = sev
                    self.active_spray_color = color
                    self.active_spray_level = level
                    self.active_spray_rate_ml_s = rate_ml_s
                    self.active_spray_agl_m = agl_m
                    self.spray_started_at = now_monotonic

                cur_agl_now = float(pose_enu[2]) - float(home_enu[2])
                wp_locks = cur_t.setdefault("_wp_alt_locks", {})
                if cur_t.get("_wp_timer_idx") != aw_idx:
                    cur_t["_wp_timer_idx"] = aw_idx
                    cur_t["_wp_entered_at"] = now_monotonic
                    cur_t["_stage_entered_at"] = now_monotonic
                    cur_t["_probe_reached_at"] = None

                locked_cur = wp_locks.get(aw_idx)
                pre_agl, _, pre_tag = self._choose_spray_altitude_and_obs(
                    entry_xy, self.active_spray_agl_m, obs_by_band, mapped_obs_xy, locked_mode=locked_cur
                )
                wp_elapsed = now_monotonic - float(cur_t.get("_wp_entered_at", now_monotonic))
                stage_elapsed = now_monotonic - float(cur_t.get("_stage_entered_at", now_monotonic))
                reached_wp = (d_to_entry <= 2.0 and abs(cur_agl_now - pre_agl) <= 1.4)
                timed_out_wp = (wp_elapsed > 22.0) or (locked_cur == "OVER" and stage_elapsed > 8.0)

                if reached_wp or timed_out_wp:
                    aw_idx += 1
                    cur_t["area_wp_idx"] = aw_idx
                    cur_t["_wp_timer_idx"] = aw_idx
                    cur_t["_wp_entered_at"] = now_monotonic
                    cur_t["_stage_entered_at"] = now_monotonic
                    cur_t["_probe_reached_at"] = None
                    self.spray_started_at = now_monotonic

                if aw_idx >= len(area_wps):
                    cur_t["sprayed"] = True
                    self.mark_completed(tid, cur_t["world_xyz_m"])
                    self.active_spray_target = None
                    self.active_spray_center_xyz = None
                    self.spray_started_at = None
                    self.spray_queue_idx += 1
                    extra["spray_mode"] = "COMPLETED"
                    extra["current_task_vi"] = f"Đã phun phủ xong {tid} ({cur_t['area_m2']:.0f}m²) — tăng tốc tới vùng tiếp theo"
                    return Decision(HOLD_POSITION, "MEDIUM", f"Completed area spray {tid}", spray_active=False), extra, None

                cur_pt = area_wps[aw_idx]
                locked_mode = wp_locks.get(aw_idx)
                stage_elapsed = now_monotonic - float(cur_t.get("_stage_entered_at", now_monotonic))
                # Escalate tang neu qua 8s hoac gap BRAKE/EVADE o tang hien tai
                if locked_mode is None and stage_elapsed > 8.0:
                    locked_mode = "UNDER"
                    wp_locks[aw_idx] = "UNDER"
                    cur_t["_stage_entered_at"] = now_monotonic
                    cur_t["_probe_reached_at"] = None
                elif locked_mode == "UNDER" and (s_lvl_cov in ("BRAKE", "EVADE") or stage_elapsed > 8.0):
                    locked_mode = "OVER"
                    wp_locks[aw_idx] = "OVER"
                    cur_t["_stage_entered_at"] = now_monotonic
                    cur_t["_probe_reached_at"] = None

                chosen_agl, band_obs_xy, band_tag = self._choose_spray_altitude_and_obs(
                    cur_pt, self.active_spray_agl_m, obs_by_band, mapped_obs_xy, locked_mode=locked_mode
                )
                if band_tag in ("UNDER", "OVER") and wp_locks.get(aw_idx) != band_tag:
                    wp_locks[aw_idx] = band_tag
                    cur_t["_stage_entered_at"] = now_monotonic
                    cur_t["_probe_reached_at"] = None

                # Ha/nang do cao tai cho truoc khi tien vao, roi dung 1.0s o tang UNDER de LiDAR quet ro than cay
                alt_diff = abs(cur_agl_now - chosen_agl)
                changing_alt = alt_diff > 0.75
                scanning_under = False
                if band_tag == "UNDER" and not changing_alt:
                    if cur_t.get("_probe_reached_at") is None:
                        cur_t["_probe_reached_at"] = now_monotonic
                    if (now_monotonic - float(cur_t["_probe_reached_at"])) < 1.0:
                        scanning_under = True

                reprobing_alt = changing_alt or scanning_under
                if reprobing_alt:
                    detour_pt = None
                    target_pt = [float(pose_enu[0]), float(pose_enu[1])]
                else:
                    is_under = band_tag.startswith("UNDER")
                    detour_pt = self._detour_around_obstacles(
                        (float(pose_enu[0]), float(pose_enu[1])),
                        (float(cur_pt[0]), float(cur_pt[1])),
                        band_obs_xy,
                        buffer_m=0.85 if is_under else 1.15,
                        link_dist=1.8 if is_under else 3.2,
                        pad_m=0.25 if is_under else 0.45,
                        max_rad_m=1.1 if is_under else 2.2,
                    )
                    # Chong ket vong lap detour: neu drone da dung ngay tai detour_pt (<1.0m) ma van chua vao duoc cur_pt -> chuyen tang ngay
                    if detour_pt is not None and math.hypot(float(pose_enu[0]) - detour_pt[0], float(pose_enu[1]) - detour_pt[1]) < 1.0:
                        if wp_locks.get(aw_idx) != "OVER":
                            wp_locks[aw_idx] = "OVER"
                            cur_t["_stage_entered_at"] = now_monotonic
                            cur_t["_probe_reached_at"] = None
                            chosen_agl = 6.5
                            detour_pt = None
                            target_pt = [float(pose_enu[0]), float(pose_enu[1])]
                            reprobing_alt = True
                        else:
                            # Da o tang OVER ma van sat ria -> cho phun bu tu vi tri gan nhat
                            detour_pt = None
                            target_pt = cur_pt
                    else:
                        target_pt = detour_pt if detour_pt is not None else cur_pt
                bx0, bx1, by0, by1 = [float(v) for v in cur_t["bbox_xy"]]
                over_patch = (
                    (not reprobing_alt)
                    and (detour_pt is None)
                    and (bx0 - 1.5 <= float(pose_enu[0]) <= bx1 + 1.5)
                    and (by0 - 1.5 <= float(pose_enu[1]) <= by1 + 1.5)
                )
                spot_ned = self._spot_ned([target_pt[0], target_pt[1], 0.0], home_enu, chosen_agl)
                extra["spray_mode"] = "AREA_VARIABLE_RATE"
                extra["spray_level"] = self.active_spray_level
                extra["spray_color"] = self.active_spray_color
                extra["spray_rate_ml_s"] = self.active_spray_rate_ml_s if over_patch else 0.0
                extra["spray_elapsed_s"] = round(aw_idx, 1)
                extra["spray_duration_s"] = round(len(area_wps), 1)
                extra["recommended_speed_mps"] = 1.5
                extra["target_world_xyz_m"] = [cur_pt[0], cur_pt[1], 0.0]
                vn_color = "ĐỎ (nặng)" if self.active_spray_color == "RED" else "VÀNG (nhẹ)"
                vn_dose = "LIỀU CAO (45 ml/s)" if self.active_spray_level == "HIGH" else "LIỀU VỪA (25 ml/s)"
                extra["current_task_vi"] = (
                    f"Pha 2 phun phủ {cur_t['area_m2']:.0f}m² {vn_color} • {vn_dose} "
                    f"[{self.spray_queue_idx + 1}/{len(self.spray_queue)}] (điểm {aw_idx + 1}/{len(area_wps)})"
                )
                extra["next_task_vi"] = "Tăng tốc 4.0 m/s theo đường A* sang vùng bệnh kế tiếp"
                return Decision(
                    SPRAY_TARGET,
                    "MEDIUM",
                    f"Area spray {tid} [{self.active_spray_color}/{self.active_spray_level}] wp {aw_idx + 1}/{len(area_wps)}",
                    target_waypoint=spot_ned,
                    target_id=tid,
                    spray_active=over_patch,
                ), extra, None

            # DONE -> Final RTL
            extra["service_rtb"] = False
            extra["current_task_vi"] = "Hoàn thành toàn bộ nhiệm vụ vườn 40x40m — đang quay về hạ cánh"
            return Decision(RETURN_TO_LAUNCH, "MEDIUM", "Mission complete; final RTL", spray_active=False), extra, None

        # 3. Critical battery / weather / emergency RTL
        if base_decision.action in ("EMERGENCY", "LAND") or (
            base_decision.action == RETURN_TO_LAUNCH and base_decision.priority in ("CRITICAL", "HIGH")
        ):
            if "battery" in base_decision.reason.lower() or "weather" in base_decision.reason.lower():
                self.active_spray_target = None
                self.spray_started_at = None
                extra["current_task_vi"] = "Pin yếu / thời tiết xấu — đang quay về bãi đáp"
                extra["next_task_vi"] = "Hạ cánh an toàn và tắt động cơ"
                return base_decision, extra, None

        # 4. Tank empty check -> RTL
        if tank_pct <= self.min_tank_percent_to_spray and self.active_spray_target is not None:
            self.active_spray_target = None
            self.spray_started_at = None
            extra["current_task_vi"] = "Bình thuốc đã cạn — đang quay về bãi đáp nạp thuốc"
            extra["next_task_vi"] = "Hạ cánh tại east_pad và tắt động cơ"
            dec = Decision(RETURN_TO_LAUNCH, "HIGH", "Spray tank empty; returning to launch", spray_active=False)
            return dec, extra, None

        # 5. Spot-Spray Trigger ("gặp đâu phun đó, liều lượng theo màu sắc")
        live_det = (perception or {}).get("live_detection") if isinstance(perception, dict) else None
        perc_targets = (perception or {}).get("targets") or [] if isinstance(perception, dict) else []
        nav_target_id = navigation.get("target_id")
        nav_target_xyz = navigation.get("target_world_xyz_m")
        nav_wps = navigation.get("waypoints_world_enu_m") or []

        if self.active_spray_target is None:
            cand_id: Optional[str] = None
            cand_xyz: Optional[List[float]] = None
            cand_obj: Optional[Dict[str, Any]] = None

            # Priority A: Live camera sees disease right underneath OR confirmed RGB-D target within arrival radius
            for t in perc_targets:
                tid = str(t.get("target_id", ""))
                txyz = t.get("world_xyz_m")
                if not tid or not isinstance(txyz, list) or len(txyz) < 2:
                    continue
                if self.is_target_completed(tid, txyz):
                    continue
                d_xy = math.hypot(float(pose_enu[0]) - float(txyz[0]), float(pose_enu[1]) - float(txyz[1]))
                if d_xy <= self.spray_arrive_radius_m or (isinstance(live_det, dict) and live_det.get("detected") and d_xy <= 5.0):
                    cand_id = tid
                    cand_xyz = [float(txyz[0]), float(txyz[1]), float(txyz[2]) if len(txyz) >= 3 else 0.0]
                    cand_obj = t
                    break

            # Priority B: Arrived at planned mission target
            if (
                cand_id is None
                and nav_target_id
                and isinstance(nav_target_xyz, list)
                and len(nav_target_xyz) >= 2
                and not self.is_target_completed(str(nav_target_id), nav_target_xyz)
            ):
                d_xy = math.hypot(float(pose_enu[0]) - float(nav_target_xyz[0]), float(pose_enu[1]) - float(nav_target_xyz[1]))
                if d_xy <= self.spray_arrive_radius_m or (len(nav_wps) == 0 and d_xy <= 5.5):
                    cand_id = str(nav_target_id)
                    cand_xyz = [float(nav_target_xyz[0]), float(nav_target_xyz[1]), 0.0]

            if cand_id and cand_xyz and tank_pct > self.min_tank_percent_to_spray:
                sev, color, level, rate_ml_s, dur_s, agl_m = self._dose_from_target(cand_obj, live_det)
                self.active_spray_target = cand_id
                self.active_spray_center_xyz = cand_xyz
                self.active_spray_severity = sev
                self.active_spray_color = color
                self.active_spray_level = level
                self.active_spray_rate_ml_s = rate_ml_s
                self.active_spray_duration_s = dur_s
                self.active_spray_agl_m = agl_m
                self.spray_started_at = now_monotonic
                self.spray_hover_reached_at = None

        # 6. Execute Spot-Spray directly over the diseased patch
        if self.active_spray_target is not None and self.active_spray_center_xyz is not None:
            # Dynamically upgrade to HIGH if live camera sees strong RED directly below while spraying
            if isinstance(live_det, dict) and live_det.get("detected") and live_det.get("severity") == "severe":
                self.active_spray_severity = "severe"
                self.active_spray_color = "RED"
                self.active_spray_level = "HIGH"
                self.active_spray_rate_ml_s = 45.0
                self.active_spray_duration_s = max(self.active_spray_duration_s, 4.0)
                self.active_spray_agl_m = 2.5

            d_to_spot = math.hypot(
                float(pose_enu[0]) - self.active_spray_center_xyz[0],
                float(pose_enu[1]) - self.active_spray_center_xyz[1],
            )
            if self.spray_hover_reached_at is None and (d_to_spot <= 2.2 or (now_monotonic - (self.spray_started_at or now_monotonic)) >= 4.0):
                self.spray_hover_reached_at = now_monotonic

            spray_elapsed = (
                (now_monotonic - self.spray_hover_reached_at)
                if self.spray_hover_reached_at is not None
                else 0.0
            )
            spraying_now = self.spray_hover_reached_at is not None

            if spraying_now and spray_elapsed >= self.active_spray_duration_s:
                finished_id = self.active_spray_target
                finished_xyz = self.active_spray_center_xyz
                self.mark_completed(finished_id, finished_xyz)
                self.active_spray_target = None
                self.active_spray_center_xyz = None
                self.spray_started_at = None
                self.spray_hover_reached_at = None

                has_more = any(
                    float(t.get("confidence", 0.0)) >= 0.70
                    and not self.is_target_completed(str(t.get("target_id", "")), t.get("world_xyz_m"))
                    for t in perc_targets
                )
                if not has_more and len(nav_wps) == 0:
                    extra["spray_mode"] = "COMPLETED"
                    extra["current_task_vi"] = f"Đã phun xong {finished_id} — chuyển sang quay về bãi đáp (RTL)"
                    extra["next_task_vi"] = "Hạ cánh tại bãi đáp east_pad và tắt động cơ"
                    dec = Decision(
                        RETURN_TO_LAUNCH,
                        "MEDIUM",
                        f"Spot spray completed for {finished_id}; returning to launch",
                        spray_active=False,
                    )
                    return dec, extra, None
                return base_decision, extra, None

            spot_ned = self._spot_ned(self.active_spray_center_xyz, home_enu, self.active_spray_agl_m)
            extra["spray_mode"] = "SPOT_VARIABLE_RATE"
            extra["spray_level"] = self.active_spray_level
            extra["spray_color"] = self.active_spray_color
            extra["spray_rate_ml_s"] = self.active_spray_rate_ml_s if spraying_now else 0.0
            extra["spray_elapsed_s"] = round(spray_elapsed, 2)
            extra["spray_duration_s"] = self.active_spray_duration_s
            extra["recommended_speed_mps"] = 1.2
            extra["target_world_xyz_m"] = self.active_spray_center_xyz

            vn_color = "ĐỎ (bệnh nặng)" if self.active_spray_color == "RED" else "VÀNG (bệnh nhẹ)"
            vn_dose = "LIỀU CAO (45 ml/s)" if self.active_spray_level == "HIGH" else "LIỀU VỪA (25 ml/s)"
            if spraying_now:
                extra["current_task_vi"] = (
                    f"Đang phun tại chỗ {vn_dose} cho vùng {vn_color} "
                    f"({spray_elapsed:.1f}/{self.active_spray_duration_s:.1f}s)"
                )
                extra["next_task_vi"] = "Tắt vòi phun và quay về bãi đáp (RTL)"
            else:
                extra["current_task_vi"] = f"Đang căn tâm & hạ độ cao ({self.active_spray_agl_m}m) vào vùng {vn_color}"
                extra["next_task_vi"] = f"Mở vòi phun {vn_dose} trong {self.active_spray_duration_s:.1f}s"

            dec = Decision(
                SPRAY_TARGET,
                "MEDIUM",
                f"Spot spray {self.active_spray_target} [{self.active_spray_color}/{self.active_spray_level}] {spray_elapsed:.1f}/{self.active_spray_duration_s:.1f}s",
                target_waypoint=spot_ned,
                target_id=self.active_spray_target,
                spray_active=spraying_now,
            )
            return dec, extra, None

        # 7. All targets / full coverage completed -> Final RTL
        if (self.completed_targets or nav_mode == "coverage") and len(nav_wps) == 0 and self.service_state == "NONE" and base_decision.action in (HOLD_POSITION, SPRAY_TARGET, CONTINUE_TO_WAYPOINT):
            extra["current_task_vi"] = "Hoàn thành phun thuốc — đang quay về bãi đáp (RTL)"
            extra["next_task_vi"] = "Hạ cánh an toàn và tắt động cơ"
            dec = Decision(
                RETURN_TO_LAUNCH,
                "MEDIUM",
                "All spray targets completed; returning to launch",
                spray_active=False,
            )
            return dec, extra, None

        if base_decision.action == RETURN_TO_LAUNCH:
            extra["current_task_vi"] = "Đang bay quay về bãi đáp (RTL)"
            extra["next_task_vi"] = "Hạ cánh và tắt động cơ"
        elif base_decision.action == HOLD_POSITION:
            extra["current_task_vi"] = "Đang giữ vị trí trên không (HOLD)"
            extra["next_task_vi"] = "Chờ tín hiệu điều hướng hoặc lệnh tiếp theo"

        return base_decision, extra, replan_req


# Backward-compatible alias for tests
SprayOrbitCoordinator = SpotSprayCoordinator


class DecisionNode(Node):
    def __init__(self):
        super().__init__("decision_node")
        self.declare_parameter("battery_return_threshold_percent", 25.0)
        self.declare_parameter("battery_percent_per_meter", 0.05)
        self.declare_parameter("battery_reserve_percent", 10.0)
        self.declare_parameter("min_target_confidence", 0.70)
        self.declare_parameter("spray_arrive_radius_m", 3.5)
        self.declare_parameter("spray_altitude_m", 2.6)
        self.declare_parameter("spray_duration_sec", 3.0)
        self.declare_parameter("spray_orbit_timeout_sec", 120.0)
        self.declare_parameter("input_timeout_sec", 3.0)
        self.declare_parameter("decision_rate_hz", 10.0)
        self.declare_parameter("mission_id", "")

        self.input_timeout = float(self.get_parameter("input_timeout_sec").value)
        rate = float(self.get_parameter("decision_rate_hz").value)
        configured_mission = str(self.get_parameter("mission_id").value).strip()

        self.engine = DecisionEngine({
            "battery_return_threshold_percent": float(self.get_parameter("battery_return_threshold_percent").value),
            "battery_percent_per_meter": float(self.get_parameter("battery_percent_per_meter").value),
            "battery_reserve_percent": float(self.get_parameter("battery_reserve_percent").value),
            "min_target_confidence": float(self.get_parameter("min_target_confidence").value),
            "spray_arrive_radius_m": float(self.get_parameter("spray_arrive_radius_m").value),
            "spray_altitude_m": float(self.get_parameter("spray_altitude_m").value),
        })

        self.coordinator = SpotSprayCoordinator(
            spray_arrive_radius_m=float(self.get_parameter("spray_arrive_radius_m").value),
        )

        self.data: Dict[str, Optional[Dict[str, Any]]] = {
            k: None for k in ("drone", "navigation", "environment", "motion", "perception", "safety")
        }
        self.received_at: Dict[str, Optional[float]] = {k: None for k in self.data}
        self.decision_id = 0
        self.last_signature = None
        self.locked_mission_id = bool(configured_mission)
        self.mission_id = configured_mission or "default-mission"
        self._last_replan_sent_at: float = 0.0

        self.create_subscription(String, "/drone/status", lambda msg: self._receive("drone", msg), 20)
        self.create_subscription(String, "/navigation/status", lambda msg: self._receive("navigation", msg), 10)
        self.create_subscription(String, "/navigation/safety", lambda msg: self._receive("safety", msg), 20)
        self.create_subscription(String, "/environment/status", lambda msg: self._receive("environment", msg), 10)
        self.create_subscription(String, "/motion/status", lambda msg: self._receive("motion", msg), 10)
        self.create_subscription(String, "/perception/targets", lambda msg: self._receive("perception", msg), 10)

        self.command_pub = self.create_publisher(String, "/decision/command", 10)
        self.replan_pub = self.create_publisher(String, "/navigation/replan_request", 10)
        self.status_pub = self.create_publisher(String, "/decision/status", 10)

        self.timer = self.create_timer(1.0 / rate, self._evaluate)
        self.get_logger().info(
            f"Decision Module A v3 (Spot Variable-Rate Spray + ReactiveSafety) started "
            f"(mission_id={self.mission_id}, rate={rate}Hz)."
        )

    def _receive(self, key: str, msg: String) -> None:
        try:
            parsed = json.loads(msg.data)
            if not isinstance(parsed, dict):
                raise ValueError("JSON root must be an object.")
            msg_mission_id = parsed.get("mission_id")
            if isinstance(msg_mission_id, str) and msg_mission_id.strip():
                msg_mission_id = msg_mission_id.strip()
                if not self.locked_mission_id and key in ("drone", "navigation"):
                    self.mission_id = msg_mission_id
                    self.locked_mission_id = True
                elif self.locked_mission_id and msg_mission_id != self.mission_id:
                    return
            self.data[key] = parsed
            self.received_at[key] = time.monotonic()
        except Exception as exc:
            self.get_logger().error(f"Invalid JSON on '{key}': {exc}")

    def _is_fresh(self, key: str) -> bool:
        received = self.received_at.get(key)
        return received is not None and (time.monotonic() - received) <= self.input_timeout

    def _publish_json(self, publisher, payload: dict) -> None:
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False, allow_nan=False)
        publisher.publish(msg)

    def _evaluate(self) -> None:
        required = ("drone", "navigation", "environment")
        stale = [k for k in required if not self._is_fresh(k)]
        now_m = time.monotonic()
        extra_fields: Dict[str, Any] = {}
        replan_req: Optional[Dict[str, Any]] = None

        if stale:
            if not self._is_fresh("drone"):
                return
            decision = Decision(HOLD_POSITION, "HIGH", "Missing or stale input: " + ", ".join(stale))
            extra_fields = {
                "current_task_vi": "Đang chờ dữ liệu đồng bộ từ các cảm biến",
                "next_task_vi": "Bắt đầu hành trình khi đủ tín hiệu",
            }
        else:
            drone = self.data["drone"] or {}
            navigation = self.data["navigation"] or {}
            environment = self.data["environment"] or {}
            motion = self.data["motion"] if self._is_fresh("motion") else {}
            safety = self.data["safety"] if self._is_fresh("safety") else None
            raw_perc = self.data["perception"] if self._is_fresh("perception") else None

            perception = None
            if raw_perc is not None:
                remaining = [
                    t for t in (raw_perc.get("targets") or [])
                    if not self.coordinator.is_target_completed(str(t.get("target_id", "")), t.get("world_xyz_m"))
                ]
                perception = dict(raw_perc, targets=remaining)

            base_decision = self.engine.decide(drone, navigation, environment, motion, perception)
            prev_completed = len(self.coordinator.completed_targets)
            decision, extra_fields, replan_req = self.coordinator.evaluate_override(
                base_decision=base_decision,
                drone=drone,
                navigation=navigation,
                safety=safety,
                perception=perception,
                now_monotonic=now_m,
            )
            if len(self.coordinator.completed_targets) > prev_completed:
                self.get_logger().info(f"SPOT_SPRAY_COMPLETED=1 completed={sorted(self.coordinator.completed_targets)}")

        signature = (
            decision.action,
            decision.priority,
            decision.reason,
            json.dumps(decision.target_waypoint, sort_keys=True, allow_nan=False),
            decision.request_replan,
            decision.target_id,
            decision.spray_active,
            extra_fields.get("spray_mode"),
            extra_fields.get("spray_level"),
            extra_fields.get("reactive_override"),
            extra_fields.get("recovery_mode"),
        )

        self.decision_id += 1
        stamp_ns = self.get_clock().now().nanoseconds
        payload = decision.to_dict(self.decision_id)
        payload["schema_version"] = 1
        payload["mission_id"] = self.mission_id
        payload["stamp_ns"] = stamp_ns
        payload.update(extra_fields)

        self._publish_json(self.command_pub, payload)
        self._publish_json(self.status_pub, payload)

        if replan_req is not None and (now_m - self._last_replan_sent_at >= 0.8):
            self._last_replan_sent_at = now_m
            req_payload = {
                "schema_version": 1,
                "mission_id": self.mission_id,
                "stamp_ns": stamp_ns,
            }
            req_payload.update(replan_req)
            self._publish_json(self.replan_pub, req_payload)
        elif decision.request_replan and signature != self.last_signature:
            navigation = self.data["navigation"] or {}
            self._last_replan_sent_at = now_m
            self._publish_json(self.replan_pub, {
                "schema_version": 1,
                "mission_id": self.mission_id,
                "stamp_ns": stamp_ns,
                "request_type": "REPLAN",
                "route_id": navigation.get("route_id", "UNKNOWN"),
                "reason": decision.reason,
            })

        self.last_signature = signature


def main(args=None):
    rclpy.init(args=args)
    node = DecisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
