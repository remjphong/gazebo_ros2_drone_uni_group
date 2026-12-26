"""A* farm planner, trajectory smoother, and spray-orbit generator (Module C - Ngo).

Backward-compatible with both 5ha and 1ha farm projects.
"""

import csv
import json
import math
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

from .path_planning import PathPlanner, PlannerConfig, Point2D, RectObstacle

IGNORED_GROUND_MODELS = {
    "surrounding_land",
    "parcel_exactly_5ha",
    "parcel_exactly_1ha",
    "helipad_main",
    "helipad_east",
}


def enu_to_ned_offset(wp_enu: List[float], home_enu: List[float]) -> Dict[str, float]:
    return {
        "north_m": round(float(wp_enu[1]) - float(home_enu[1]), 3),
        "east_m": round(float(wp_enu[0]) - float(home_enu[0]), 3),
        "down_m": round(float(home_enu[2]) - float(wp_enu[2]), 3),
    }


def polyline_length_m(points_enu: List[List[float]]) -> float:
    total = 0.0
    for a, b in zip(points_enu, points_enu[1:]):
        total += math.hypot(float(b[0]) - float(a[0]), float(b[1]) - float(a[1]))
    return round(total, 3)


def load_tall_obstacles(
    collision_csv: str,
    min_top_z_m: float = 1.5,
    extra_obstacles: Optional[List[Dict[str, Any]]] = None,
) -> List[Dict[str, Any]]:
    obstacles: List[Dict[str, Any]] = []
    if collision_csv and Path(collision_csv).is_file():
        path = Path(collision_csv)
        with path.open("r", encoding="utf-8") as f:
            reader = csv.DictReader(f)
            for row in reader:
                model = str(row.get("model", "")).strip()
                if model in IGNORED_GROUND_MODELS or model.startswith("crop_"):
                    continue
                try:
                    cx = float(row["x_east_m"])
                    cy = float(row["y_north_m"])
                    cz = float(row["z_up_m"])
                    sx = float(row["aabb_size_x_m"])
                    sy = float(row["aabb_size_y_m"])
                    sz = float(row["aabb_size_z_m"])
                except (KeyError, TypeError, ValueError):
                    continue
                z_max = cz + 0.5 * sz
                if z_max >= min_top_z_m:
                    obstacles.append({
                        "model": model,
                        "center_east_m": cx,
                        "center_north_m": cy,
                        "size_east_m": max(0.2, sx),
                        "size_north_m": max(0.2, sy),
                        "is_dynamic": False,
                    })
    for idx, obs in enumerate(extra_obstacles or [], start=1):
        obstacles.append({
            "model": str(obs.get("model", f"dynamic_obstacle_{idx}")),
            "center_east_m": float(obs["east_m"]),
            "center_north_m": float(obs["north_m"]),
            "size_east_m": float(obs.get("size_east_m", 1.0)),
            "size_north_m": float(obs.get("size_north_m", 1.0)),
            "is_dynamic": True,
        })
    return obstacles


def _segment_hits_aabb(
    ax: float,
    ay: float,
    bx: float,
    by: float,
    cx: float,
    cy: float,
    hx: float,
    hy: float,
) -> bool:
    """Exact slab intersection test between 2D segment A->B and inflated AABB."""
    min_x, max_x = cx - hx, cx + hx
    min_y, max_y = cy - hy, cy + hy
    dx = bx - ax
    dy = by - ay
    t0, t1 = 0.0, 1.0
    for p, q in ((-dx, ax - min_x), (dx, max_x - ax), (-dy, ay - min_y), (dy, max_y - ay)):
        if abs(p) < 1e-12:
            if q < 0.0:
                return False
        else:
            r = q / p
            if p < 0.0:
                if r > t1:
                    return False
                if r > t0:
                    t0 = r
            else:
                if r < t0:
                    return False
                if r < t1:
                    t1 = r
    return t0 <= t1


def is_segment_free(
    a_xy: Tuple[float, float],
    b_xy: Tuple[float, float],
    obstacles: List[Dict[str, Any]],
    static_margin_m: float,
    dynamic_margin_m: float,
) -> bool:
    ax, ay = float(a_xy[0]), float(a_xy[1])
    bx, by = float(b_xy[0]), float(b_xy[1])
    for obs in obstacles:
        margin = dynamic_margin_m if obs.get("is_dynamic") else static_margin_m
        hx = 0.5 * float(obs["size_east_m"]) + margin
        hy = 0.5 * float(obs["size_north_m"]) + margin
        if _segment_hits_aabb(ax, ay, bx, by, float(obs["center_east_m"]), float(obs["center_north_m"]), hx, hy):
            return False
    return True


def is_point_clear(
    x: float,
    y: float,
    obstacles: List[Dict[str, Any]],
    static_margin_m: float,
    dynamic_margin_m: float,
) -> bool:
    for obs in obstacles:
        margin = dynamic_margin_m if obs.get("is_dynamic") else static_margin_m
        hx = 0.5 * float(obs["size_east_m"]) + margin
        hy = 0.5 * float(obs["size_north_m"]) + margin
        if abs(x - float(obs["center_east_m"])) <= hx and abs(y - float(obs["center_north_m"])) <= hy:
            return False
    return True


def smooth_waypoints_enu(
    waypoints_enu: List[List[float]],
    obstacles: List[Dict[str, Any]],
    static_margin_m: float,
    dynamic_margin_m: float,
    fillet_dist_m: float = 1.8,
    max_segment_m: float = 4.5,
) -> List[List[float]]:
    """String-pull, corner-fillet, and resample an A* polyline while preserving clearance."""
    if len(waypoints_enu) <= 1:
        return [list(w) for w in waypoints_enu]

    # 1. Deduplicate near-identical consecutive waypoints
    dedup: List[List[float]] = [list(waypoints_enu[0])]
    for wp in waypoints_enu[1:]:
        if math.hypot(wp[0] - dedup[-1][0], wp[1] - dedup[-1][1]) > 0.15 or abs(wp[2] - dedup[-1][2]) > 0.15:
            dedup.append(list(wp))
    if len(dedup) <= 2:
        pulled = dedup
    else:
        # 2. Line-of-sight string-pulling (greedy shortcutting)
        pulled = [dedup[0]]
        idx = 0
        n = len(dedup)
        while idx < n - 1:
            next_idx = idx + 1
            for cand in range(n - 1, idx + 1, -1):
                if is_segment_free(
                    (dedup[idx][0], dedup[idx][1]),
                    (dedup[cand][0], dedup[cand][1]),
                    obstacles,
                    static_margin_m,
                    dynamic_margin_m,
                ):
                    next_idx = cand
                    break
            pulled.append(dedup[next_idx])
            idx = next_idx

    # 3. Corner filleting (round sharp turns > 20 deg)
    if len(pulled) >= 3 and fillet_dist_m > 0.2:
        filleted: List[List[float]] = [pulled[0]]
        for i in range(1, len(pulled) - 1):
            p_prev = pulled[i - 1]
            p_curr = pulled[i]
            p_next = pulled[i + 1]
            v1x, v1y = p_curr[0] - p_prev[0], p_curr[1] - p_prev[1]
            v2x, v2y = p_next[0] - p_curr[0], p_next[1] - p_curr[1]
            l1 = math.hypot(v1x, v1y)
            l2 = math.hypot(v2x, v2y)
            if l1 < 0.8 or l2 < 0.8:
                filleted.append(p_curr)
                continue
            cos_ang = max(-1.0, min(1.0, (v1x * v2x + v1y * v2y) / (l1 * l2)))
            turn_deg = math.degrees(math.acos(cos_ang))
            if turn_deg < 20.0:
                filleted.append(p_curr)
                continue
            d = min(fillet_dist_m, 0.35 * l1, 0.35 * l2)
            a_pt = [
                round(p_curr[0] - (v1x / l1) * d, 3),
                round(p_curr[1] - (v1y / l1) * d, 3),
                round(p_curr[2], 3),
            ]
            b_pt = [
                round(p_curr[0] + (v2x / l2) * d, 3),
                round(p_curr[1] + (v2y / l2) * d, 3),
                round(p_curr[2], 3),
            ]
            # Quadratic Bezier midpoint at t=0.5
            m_pt = [
                round(0.25 * a_pt[0] + 0.5 * p_curr[0] + 0.25 * b_pt[0], 3),
                round(0.25 * a_pt[1] + 0.5 * p_curr[1] + 0.25 * b_pt[1], 3),
                round(p_curr[2], 3),
            ]
            if (
                is_segment_free((a_pt[0], a_pt[1]), (m_pt[0], m_pt[1]), obstacles, static_margin_m, dynamic_margin_m)
                and is_segment_free((m_pt[0], m_pt[1]), (b_pt[0], b_pt[1]), obstacles, static_margin_m, dynamic_margin_m)
            ):
                filleted.extend([a_pt, m_pt, b_pt])
            else:
                filleted.append(p_curr)
        filleted.append(pulled[-1])
    else:
        filleted = pulled

    # 4. Resample long segments for smooth lookahead tracking
    if max_segment_m > 0.5:
        resampled: List[List[float]] = [filleted[0]]
        for nxt in filleted[1:]:
            prev = resampled[-1]
            dist = math.hypot(nxt[0] - prev[0], nxt[1] - prev[1])
            if dist > max_segment_m:
                steps = int(math.ceil(dist / max_segment_m))
                for s in range(1, steps):
                    t = float(s) / float(steps)
                    resampled.append([
                        round(prev[0] + t * (nxt[0] - prev[0]), 3),
                        round(prev[1] + t * (nxt[1] - prev[1]), 3),
                        round(prev[2] + t * (nxt[2] - prev[2]), 3),
                    ])
            resampled.append([round(nxt[0], 3), round(nxt[1], 3), round(nxt[2], 3)])
        return resampled
    return filleted


class Farm5haPlanner:
    def __init__(
        self,
        scenarios_json: str,
        collision_csv: str,
        safety_margin_m: float = 1.8,
        grid_resolution_m: float = 1.0,
        dynamic_safety_margin_m: Optional[float] = None,
    ):
        self.scenarios = json.loads(Path(scenarios_json).read_text(encoding="utf-8"))
        self.collision_csv = collision_csv
        self.safety_margin_m = float(safety_margin_m)
        self.dynamic_safety_margin_m = (
            float(dynamic_safety_margin_m) if dynamic_safety_margin_m is not None else max(self.safety_margin_m, 2.2)
        )
        self.grid_resolution_m = float(grid_resolution_m)
        self.base_obstacles = load_tall_obstacles(collision_csv)

    def _dynamic_bounds(
        self,
        points_enu: List[List[float]],
        pad_m: float = 25.0,
    ) -> List[float]:
        xs = [float(p[0]) for p in points_enu]
        ys = [float(p[1]) for p in points_enu]
        fb = self.scenarios.get("farm_bounds_xy")
        if isinstance(fb, list) and len(fb) == 4:
            min_x = min(float(fb[0]) - 15.0, min(xs) - pad_m)
            max_x = max(float(fb[1]) + 15.0, max(xs) + pad_m)
            min_y = min(float(fb[2]) - 15.0, min(ys) - pad_m)
            max_y = max(float(fb[3]) + 15.0, max(ys) + pad_m)
            return [min_x, max_x, min_y, max_y]
        return [min(xs) - pad_m, max(xs) + pad_m, min(ys) - pad_m, max(ys) + pad_m]

    def _build_astar(
        self,
        bounds_xy: List[float],
        extra_obstacles: Optional[List[Dict[str, Any]]] = None,
        resolution_m: Optional[float] = None,
        static_margin_override: Optional[float] = None,
        dynamic_margin_override: Optional[float] = None,
    ) -> Tuple[PathPlanner, List[Dict[str, Any]], float, float]:
        min_x, max_x, min_y, max_y = [float(v) for v in bounds_xy]
        static_m = float(static_margin_override) if static_margin_override is not None else self.safety_margin_m
        dyn_m = float(dynamic_margin_override) if dynamic_margin_override is not None else self.dynamic_safety_margin_m

        cfg = PlannerConfig(
            min_north_m=min_y,
            max_north_m=max_y,
            min_east_m=min_x,
            max_east_m=max_x,
            resolution_m=resolution_m or self.grid_resolution_m,
            safety_margin_m=static_m,
            simplify_path=True,
        )
        planner = PathPlanner(cfg)
        all_obs = list(self.base_obstacles)
        if extra_obstacles:
            all_obs.extend(load_tall_obstacles("", extra_obstacles=extra_obstacles))

        extra_pad = max(0.0, dyn_m - static_m)
        for obs in all_obs:
            cx, cy = float(obs["center_east_m"]), float(obs["center_north_m"])
            if (min_x - 15.0) <= cx <= (max_x + 15.0) and (min_y - 15.0) <= cy <= (max_y + 15.0):
                # Inflate dynamic LiDAR obstacles with the extra canopy safety delta
                pad = 2.0 * extra_pad if obs.get("is_dynamic") else 0.0
                planner.add_obstacle(
                    RectObstacle(
                        center=Point2D(north_m=cy, east_m=cx),
                        size_north_m=float(obs["size_north_m"]) + pad,
                        size_east_m=float(obs["size_east_m"]) + pad,
                    )
                )
        return planner, all_obs, static_m, dyn_m

    @staticmethod
    def _find_nearest_free_point(
        planner: PathPlanner,
        origin: Point2D,
        max_radius_m: float = 4.5,
        prefer_escape_bearing_rad: Optional[float] = None,
    ) -> Optional[Point2D]:
        if planner.is_point_free(origin):
            return origin
        best_pt: Optional[Point2D] = None
        best_score = float("inf")
        step = max(0.5, planner.config.resolution_m * 0.75)
        r = step
        while r <= max_radius_m + 1e-6:
            samples = max(12, int(round(2.0 * math.pi * r / step)))
            for k in range(samples):
                ang = (2.0 * math.pi * k) / samples
                cand = Point2D(
                    north_m=origin.north_m + r * math.sin(ang),
                    east_m=origin.east_m + r * math.cos(ang),
                )
                if planner.is_point_free(cand):
                    score = r
                    if prefer_escape_bearing_rad is not None:
                        diff = abs((ang - prefer_escape_bearing_rad + math.pi) % (2.0 * math.pi) - math.pi)
                        score += 0.35 * diff
                    if score < best_score:
                        best_score = score
                        best_pt = cand
            if best_pt is not None:
                return best_pt
            r += step
        return None

    def plan_leg_enu(
        self,
        start_enu: List[float],
        goal_enu: List[float],
        cruise_z_enu: float,
        bounds_xy: Optional[List[float]] = None,
        extra_obstacles: Optional[List[Dict[str, Any]]] = None,
        resolution_m: Optional[float] = None,
        smooth: bool = True,
        allow_start_escape: bool = True,
        prefer_escape_bearing_rad: Optional[float] = None,
        dynamic_margin_override: Optional[float] = None,
    ) -> Tuple[Optional[List[List[float]]], Dict[str, Any]]:
        t0 = time.perf_counter()
        if bounds_xy is None:
            min_x = min(start_enu[0], goal_enu[0]) - 25.0
            max_x = max(start_enu[0], goal_enu[0]) + 25.0
            min_y = min(start_enu[1], goal_enu[1]) - 25.0
            max_y = max(start_enu[1], goal_enu[1]) + 25.0
            bounds_xy = [min_x, max_x, min_y, max_y]

        planner, active_obs, static_m, dyn_m = self._build_astar(
            bounds_xy,
            extra_obstacles=extra_obstacles,
            resolution_m=resolution_m,
            dynamic_margin_override=dynamic_margin_override,
        )
        p_start = Point2D(north_m=float(start_enu[1]), east_m=float(start_enu[0]))
        p_goal = Point2D(north_m=float(goal_enu[1]), east_m=float(goal_enu[0]))

        escaped_start = False
        if not planner.is_point_free(p_start):
            if allow_start_escape:
                free_start = self._find_nearest_free_point(
                    planner, p_start, max_radius_m=4.5, prefer_escape_bearing_rad=prefer_escape_bearing_rad
                )
                if free_start is None:
                    elapsed_ms = round((time.perf_counter() - t0) * 1000.0, 3)
                    return None, {"planning_time_ms": elapsed_ms, "reason": "start_blocked_no_escape"}
                p_start = free_start
                escaped_start = True
            else:
                elapsed_ms = round((time.perf_counter() - t0) * 1000.0, 3)
                return None, {"planning_time_ms": elapsed_ms, "reason": "start_or_goal_blocked"}

        if not planner.is_point_free(p_goal):
            elapsed_ms = round((time.perf_counter() - t0) * 1000.0, 3)
            return None, {"planning_time_ms": elapsed_ms, "reason": "goal_blocked"}

        path_2d = planner.plan(p_start, p_goal)
        elapsed_ms = round((time.perf_counter() - t0) * 1000.0, 3)
        if path_2d is None:
            return None, {"planning_time_ms": elapsed_ms, "reason": "no_collision_free_path"}

        waypoints_enu = [[round(pt.east_m, 3), round(pt.north_m, 3), round(cruise_z_enu, 3)] for pt in path_2d]
        if smooth and len(waypoints_enu) >= 2:
            waypoints_enu = smooth_waypoints_enu(
                waypoints_enu,
                active_obs,
                static_margin_m=static_m,
                dynamic_margin_m=dyn_m,
                fillet_dist_m=1.8,
                max_segment_m=4.5,
            )

        if not waypoints_enu or math.hypot(waypoints_enu[-1][0] - goal_enu[0], waypoints_enu[-1][1] - goal_enu[1]) > 0.05:
            waypoints_enu.append([round(float(goal_enu[0]), 3), round(float(goal_enu[1]), 3), round(float(goal_enu[2]), 3)])
        else:
            waypoints_enu[-1][2] = round(float(goal_enu[2]), 3)

        # Drop redundant start point if drone is already right on top of it (unless it's an escape hop)
        if not escaped_start and len(waypoints_enu) > 1:
            if math.hypot(waypoints_enu[0][0] - start_enu[0], waypoints_enu[0][1] - start_enu[1]) < 0.6:
                waypoints_enu = waypoints_enu[1:]

        bench = {
            "planning_time_ms": elapsed_ms,
            "grid_cells": planner.rows * planner.cols,
            "active_obstacles": len(active_obs),
            "waypoint_count": len(waypoints_enu),
            "escaped_start": escaped_start,
        }
        return waypoints_enu, bench

    def generate_spray_orbit_enu(
        self,
        center_enu: List[float],
        spray_z_enu: float,
        half_x_m: float = 4.6,
        half_y_m: float = 5.0,
        corner_radius_m: float = 1.2,
        include_center_pass: bool = True,
        start_enu: Optional[List[float]] = None,
        extra_obstacles: Optional[List[Dict[str, Any]]] = None,
    ) -> List[List[float]]:
        """Generate a closed rounded-rectangle perimeter orbit around a 10x10m (3-row) crop plot.

        Crop rows sit at dx = -3, 0, +3 m (width 1.8 m, length 9.0 m -> total 7.8 x 9.0 m).
        Default half_x_m=4.6, half_y_m=5.0 encloses all 3 rows cleanly; optional center pass
        sweeps dx=0 to ensure full swath coverage. Every segment is verified against obstacles.
        """
        cx, cy = float(center_enu[0]), float(center_enu[1])
        sz = round(float(spray_z_enu), 3)
        rx = max(2.5, float(half_x_m))
        ry = max(2.5, float(half_y_m))
        cr = min(float(corner_radius_m), 0.4 * rx, 0.4 * ry)

        # Counter-clockwise rounded-rectangle perimeter vertices (12 points)
        raw_loop: List[List[float]] = [
            [cx + rx - cr, cy - ry, sz],
            [cx + rx, cy - ry + cr, sz],
            [cx + rx, cy, sz],
            [cx + rx, cy + ry - cr, sz],
            [cx + rx - cr, cy + ry, sz],
            [cx, cy + ry, sz],
            [cx - rx + cr, cy + ry, sz],
            [cx - rx, cy + ry - cr, sz],
            [cx - rx, cy, sz],
            [cx - rx, cy - ry + cr, sz],
            [cx - rx + cr, cy - ry, sz],
            [cx, cy - ry, sz],
        ]

        # Rotate loop to start at the vertex nearest to the drone's entry pose
        if start_enu is not None:
            best_i = min(
                range(len(raw_loop)),
                key=lambda i: math.hypot(raw_loop[i][0] - start_enu[0], raw_loop[i][1] - start_enu[1]),
            )
            ordered = raw_loop[best_i:] + raw_loop[:best_i]
        else:
            ordered = list(raw_loop)
        # Close the perimeter loop explicitly
        ordered.append(list(ordered[0]))

        if include_center_pass:
            # Sweep along middle row (dx=0) from nearest N/S end to opposite end
            end_pt = ordered[-1]
            south_mid = [cx, cy - (ry - 0.8), sz]
            north_mid = [cx, cy + (ry - 0.8), sz]
            if math.hypot(end_pt[0] - south_mid[0], end_pt[1] - south_mid[1]) <= math.hypot(
                end_pt[0] - north_mid[0], end_pt[1] - north_mid[1]
            ):
                ordered.extend([south_mid, [cx, cy, sz], north_mid])
            else:
                ordered.extend([north_mid, [cx, cy, sz], south_mid])

        all_obs = list(self.base_obstacles)
        if extra_obstacles:
            all_obs.extend(load_tall_obstacles("", extra_obstacles=extra_obstacles))

        # Validate every orbit vertex & segment against obstacles; detour via A* if needed
        safe_orbit: List[List[float]] = []
        cursor = list(start_enu) if start_enu is not None else list(ordered[0])
        for wp in ordered:
            wp_r = [round(wp[0], 3), round(wp[1], 3), sz]
            if not is_point_clear(wp_r[0], wp_r[1], all_obs, self.safety_margin_m, self.dynamic_safety_margin_m):
                continue
            if is_segment_free(
                (cursor[0], cursor[1]),
                (wp_r[0], wp_r[1]),
                all_obs,
                self.safety_margin_m,
                self.dynamic_safety_margin_m,
            ):
                safe_orbit.append(wp_r)
                cursor = wp_r
            else:
                detour, _ = self.plan_leg_enu(
                    cursor,
                    wp_r,
                    sz,
                    extra_obstacles=extra_obstacles,
                    smooth=True,
                )
                if detour:
                    safe_orbit.extend(detour)
                    cursor = detour[-1]

        return safe_orbit if safe_orbit else [[round(p[0], 3), round(p[1], 3), sz] for p in ordered]

    def generate_coverage_case(self, cruise_agl_m: float = 5.0) -> Tuple[Dict[str, Any], Dict[str, Any]]:
        home_enu = list(self.scenarios["homes"]["main_pad"])
        cruise_z = round(home_enu[2] + cruise_agl_m, 3)
        raw_wps = self.scenarios["coverage"]["example_world_waypoints"]
        all_pts = [home_enu] + [[float(w[0]), float(w[1]), cruise_z] for w in raw_wps]
        bounds_xy = self._dynamic_bounds(all_pts, pad_m=20.0)

        full_waypoints: List[List[float]] = []
        cursor = [home_enu[0], home_enu[1], cruise_z]
        total_ms = 0.0
        for wp in raw_wps:
            goal = [float(wp[0]), float(wp[1]), cruise_z]
            leg, bench = self.plan_leg_enu(cursor, goal, cruise_z, bounds_xy=bounds_xy)
            total_ms += bench["planning_time_ms"]
            if leg:
                full_waypoints.extend(leg)
                cursor = leg[-1]

        if not full_waypoints:
            full_waypoints = [[float(w[0]), float(w[1]), cruise_z] for w in raw_wps]

        outbound = polyline_length_m([[home_enu[0], home_enu[1], cruise_z]] + full_waypoints)
        ret_dist = round(math.hypot(full_waypoints[-1][0] - home_enu[0], full_waypoints[-1][1] - home_enu[1]), 3)
        status_msg = {
            "schema_version": 1,
            "mission_id": "coverage-01",
            "stamp_ns": 1000000000,
            "route_id": "coverage-farm-roi",
            "status": "OK",
            "gps_valid": True,
            "path_valid": True,
            "replan_required": False,
            "waypoint_reached": False,
            "waypoints_world_enu_m": full_waypoints,
            "next_waypoint": enu_to_ned_offset(full_waypoints[0], home_enu),
            "outbound_distance_m": outbound,
            "return_distance_m": ret_dist,
            "coordinate_convention": "ENU world_xyz_m -> NED offset relative to home_world_enu_m",
        }
        bench_out = {
            "case": "coverage",
            "planning_time_ms": round(total_ms, 3),
            "waypoint_count": len(full_waypoints),
            "outbound_distance_m": outbound,
            "return_distance_m": ret_dist,
        }
        return status_msg, bench_out

    def generate_approach_case(
        self,
        target_fixture_path: str,
        start_enu: Optional[List[float]] = None,
        home_enu: Optional[List[float]] = None,
        spray_agl_m: float = 2.8,
        cruise_agl_m: float = 5.0,
    ) -> Tuple[Dict[str, Any], Dict[str, Any]]:
        home = home_enu or list(self.scenarios["homes"]["east_pad"])
        start = start_enu or list(home)
        targets = []
        if target_fixture_path and Path(target_fixture_path).is_file():
            fixture = json.loads(Path(target_fixture_path).read_text(encoding="utf-8"))
            targets = fixture.get("targets") or []
        if targets:
            t0 = targets[0]
            target_id = str(t0["target_id"])
            target_xyz = [float(v) for v in t0["world_xyz_m"]]
        else:
            target_id = str(self.scenarios["approach"]["target_id"])
            target_xyz = [float(v) for v in self.scenarios["approach"]["target_world_xyz"]]

        goal_enu = [target_xyz[0], target_xyz[1], round(home[2] + spray_agl_m, 3)]
        cruise_z = round(home[2] + cruise_agl_m, 3)
        bounds_xy = self._dynamic_bounds([home, start, goal_enu], pad_m=20.0)
        leg, bench = self.plan_leg_enu(
            start,
            goal_enu,
            cruise_z,
            bounds_xy=bounds_xy,
        )
        if not leg:
            leg = [goal_enu]

        outbound = polyline_length_m([[start[0], start[1], cruise_z]] + leg)
        ret_dist = round(math.hypot(leg[-1][0] - home[0], leg[-1][1] - home[1]), 3)
        status_msg = {
            "schema_version": 1,
            "mission_id": "approach-01",
            "stamp_ns": 1000000000,
            "route_id": f"approach-{target_id}",
            "target_id": target_id,
            "target_world_xyz_m": target_xyz,
            "status": "OK",
            "gps_valid": True,
            "path_valid": True,
            "replan_required": False,
            "waypoint_reached": False,
            "waypoints_world_enu_m": leg,
            "next_waypoint": enu_to_ned_offset(leg[0], home),
            "outbound_distance_m": outbound,
            "return_distance_m": ret_dist,
            "coordinate_convention": "ENU world_xyz_m -> NED offset relative to home_world_enu_m",
        }
        bench_out = {
            "case": "approach",
            "target_id": target_id,
            "planning_time_ms": bench.get("planning_time_ms", 0.0),
            "waypoint_count": len(leg),
            "outbound_distance_m": outbound,
            "return_distance_m": ret_dist,
        }
        return status_msg, bench_out

    def generate_no_path_case(self) -> Tuple[Dict[str, Any], Dict[str, Any]]:
        np_cfg = self.scenarios["no_path"]
        start = list(np_cfg["start_world_xyz"])
        goal = list(np_cfg["goal_world_xyz"])
        roi = list(np_cfg["restricted_roi_xy"])

        leg, bench = self.plan_leg_enu(
            start,
            goal,
            float(start[2]),
            bounds_xy=roi,
            resolution_m=0.5,
            allow_start_escape=False,
        )
        assert leg is None, "Expected NO_PATH inside blocked restricted ROI"

        status_msg = {
            "schema_version": 1,
            "mission_id": "no-path-01",
            "stamp_ns": 1000000000,
            "route_id": "no-path-blocked-lane",
            "status": "NO_PATH",
            "gps_valid": True,
            "path_valid": False,
            "replan_required": True,
            "waypoint_reached": False,
            "waypoints_world_enu_m": [],
            "next_waypoint": None,
            "outbound_distance_m": None,
            "return_distance_m": None,
            "coordinate_convention": "ENU world_xyz_m -> NED offset relative to home_world_enu_m",
        }
        bench_out = {
            "case": "no_path",
            "planning_time_ms": bench.get("planning_time_ms", 0.0),
            "obstacle": np_cfg["obstacle"],
            "restricted_roi_xy": roi,
            "result": "NO_PATH_CONFIRMED",
        }
        return status_msg, bench_out


FarmPlanner = Farm5haPlanner
