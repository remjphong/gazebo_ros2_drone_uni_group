"""A* 5ha farm planner and S02 v1 route generator (Module C - Ngo)."""

import csv
import json
import math
import sys
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

NGO_SCRIPTS = Path.home() / "drone-test-all/ngo/drone-farm/scripts"
if str(NGO_SCRIPTS) not in sys.path:
    sys.path.insert(0, str(NGO_SCRIPTS))

from path_planning import PathPlanner, PlannerConfig, Point2D, RectObstacle  # noqa: E402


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
    extra_obstacles: Optional[List[Dict[str, float]]] = None,
) -> List[Dict[str, Any]]:
    obstacles: List[Dict[str, Any]] = []
    path = Path(collision_csv)
    if path.exists():
        with path.open("r", encoding="utf-8") as f:
            reader = csv.DictReader(f)
            for row in reader:
                model = str(row.get("model", "")).strip()
                if model in ("surrounding_land", "parcel_exactly_5ha") or model.startswith("crop_"):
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
                    })
    for idx, obs in enumerate(extra_obstacles or [], start=1):
        obstacles.append({
            "model": obs.get("model", f"dynamic_obstacle_{idx}"),
            "center_east_m": float(obs["east_m"]),
            "center_north_m": float(obs["north_m"]),
            "size_east_m": float(obs.get("size_east_m", 3.0)),
            "size_north_m": float(obs.get("size_north_m", 3.0)),
        })
    return obstacles


class Farm5haPlanner:
    def __init__(
        self,
        scenarios_json: str,
        collision_csv: str,
        safety_margin_m: float = 1.4,
        grid_resolution_m: float = 1.0,
    ):
        self.scenarios = json.loads(Path(scenarios_json).read_text(encoding="utf-8"))
        self.collision_csv = collision_csv
        self.safety_margin_m = safety_margin_m
        self.grid_resolution_m = grid_resolution_m
        self.base_obstacles = load_tall_obstacles(collision_csv)

    def _build_astar(
        self,
        bounds_xy: List[float],
        extra_obstacles: Optional[List[Dict[str, float]]] = None,
        resolution_m: Optional[float] = None,
    ) -> Tuple[PathPlanner, List[Dict[str, Any]]]:
        min_x, max_x, min_y, max_y = [float(v) for v in bounds_xy]
        cfg = PlannerConfig(
            min_north_m=min_y,
            max_north_m=max_y,
            min_east_m=min_x,
            max_east_m=max_x,
            resolution_m=resolution_m or self.grid_resolution_m,
            safety_margin_m=self.safety_margin_m,
            simplify_path=True,
        )
        planner = PathPlanner(cfg)
        all_obs = list(self.base_obstacles)
        if extra_obstacles:
            all_obs.extend(load_tall_obstacles("", extra_obstacles=extra_obstacles))
        for obs in all_obs:
            # Keep only obstacles overlapping the planning ROI
            cx, cy = obs["center_east_m"], obs["center_north_m"]
            if (min_x - 15.0) <= cx <= (max_x + 15.0) and (min_y - 15.0) <= cy <= (max_y + 15.0):
                planner.add_obstacle(
                    RectObstacle(
                        center=Point2D(north_m=cy, east_m=cx),
                        size_north_m=obs["size_north_m"],
                        size_east_m=obs["size_east_m"],
                    )
                )
        return planner, all_obs

    def plan_leg_enu(
        self,
        start_enu: List[float],
        goal_enu: List[float],
        cruise_z_enu: float,
        bounds_xy: Optional[List[float]] = None,
        extra_obstacles: Optional[List[Dict[str, float]]] = None,
        resolution_m: Optional[float] = None,
    ) -> Tuple[Optional[List[List[float]]], Dict[str, Any]]:
        t0 = time.perf_counter()
        if bounds_xy is None:
            min_x = min(start_enu[0], goal_enu[0]) - 25.0
            max_x = max(start_enu[0], goal_enu[0]) + 25.0
            min_y = min(start_enu[1], goal_enu[1]) - 25.0
            max_y = max(start_enu[1], goal_enu[1]) + 25.0
            bounds_xy = [min_x, max_x, min_y, max_y]

        planner, active_obs = self._build_astar(bounds_xy, extra_obstacles, resolution_m)
        p_start = Point2D(north_m=float(start_enu[1]), east_m=float(start_enu[0]))
        p_goal = Point2D(north_m=float(goal_enu[1]), east_m=float(goal_enu[0]))

        if not planner.is_point_free(p_start) or not planner.is_point_free(p_goal):
            elapsed_ms = round((time.perf_counter() - t0) * 1000.0, 3)
            return None, {"planning_time_ms": elapsed_ms, "reason": "start_or_goal_blocked"}

        path_2d = planner.plan(p_start, p_goal)
        elapsed_ms = round((time.perf_counter() - t0) * 1000.0, 3)
        if path_2d is None:
            return None, {"planning_time_ms": elapsed_ms, "reason": "no_collision_free_path"}

        waypoints_enu = [[round(pt.east_m, 3), round(pt.north_m, 3), round(cruise_z_enu, 3)] for pt in path_2d]
        if not waypoints_enu or math.hypot(waypoints_enu[-1][0] - goal_enu[0], waypoints_enu[-1][1] - goal_enu[1]) > 0.05:
            waypoints_enu.append([round(float(goal_enu[0]), 3), round(float(goal_enu[1]), 3), round(float(goal_enu[2]), 3)])
        else:
            waypoints_enu[-1][2] = round(float(goal_enu[2]), 3)

        bench = {
            "planning_time_ms": elapsed_ms,
            "grid_cells": planner.rows * planner.cols,
            "active_obstacles": len(active_obs),
            "waypoint_count": len(waypoints_enu),
        }
        return waypoints_enu, bench

    def generate_coverage_case(self, cruise_agl_m: float = 5.0) -> Tuple[Dict[str, Any], Dict[str, Any]]:
        home_enu = list(self.scenarios["homes"]["main_pad"])
        cruise_z = round(home_enu[2] + cruise_agl_m, 3)
        raw_wps = self.scenarios["coverage"]["example_world_waypoints"]

        full_waypoints: List[List[float]] = []
        cursor = [home_enu[0], home_enu[1], cruise_z]
        total_ms = 0.0
        for wp in raw_wps:
            goal = [float(wp[0]), float(wp[1]), cruise_z]
            leg, bench = self.plan_leg_enu(cursor, goal, cruise_z, bounds_xy=[-135.0, -50.0, -165.0, -70.0])
            total_ms += bench["planning_time_ms"]
            if leg:
                full_waypoints.extend(leg)
                cursor = leg[-1]

        outbound = polyline_length_m([[home_enu[0], home_enu[1], cruise_z]] + full_waypoints)
        ret_dist = round(math.hypot(full_waypoints[-1][0] - home_enu[0], full_waypoints[-1][1] - home_enu[1]), 3)
        status_msg = {
            "schema_version": 1,
            "mission_id": "coverage-01",
            "stamp_ns": 1000000000,
            "route_id": "coverage-5ha-roi",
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
        spray_agl_m: float = 3.0,
        cruise_agl_m: float = 5.0,
    ) -> Tuple[Dict[str, Any], Dict[str, Any]]:
        home = home_enu or list(self.scenarios["homes"]["east_pad"])
        start = start_enu or list(home)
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
        leg, bench = self.plan_leg_enu(
            start,
            goal_enu,
            cruise_z,
            bounds_xy=[35.0, 95.0, -175.0, -75.0],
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
        home_enu = list(self.scenarios["homes"]["east_pad"])
        start = list(np_cfg["start_world_xyz"])
        goal = list(np_cfg["goal_world_xyz"])
        roi = list(np_cfg["restricted_roi_xy"])

        leg, bench = self.plan_leg_enu(start, goal, float(start[2]), bounds_xy=roi, resolution_m=0.5)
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
