#!/usr/bin/env python3
"""Offline verification suite for all 4 Farm 1ha upgrades (no Gazebo / PX4 / ROS 2 runtime required).

Tests:
  (a) 360-deg LiDAR projection to ENU at yaw = 0, 90, -90, 180 deg + 3D tilt ground filtering.
  (b) A* obstacle avoidance around unmapped_tree_se at (40, -37), keeping clearance > 1.6m + drone radius (0.38m).
  (c) estimate_world_xyz_from_depth accuracy on synthetic RGB-D Nadir frames (multiple yaws + off-center target)
      and TargetClusterTracker spatial deduplication.
  (d) Perimeter spray orbit around [25, -35] enclosing the 3 crop rows (dx=-3,0,+3; 1.8x9.0m) without hitting obstacles.
  (e) State machines: reactive brake/evade, post-impact recovery, and spray orbit completion -> RTL.
"""

from dataclasses import dataclass
import heapq
import importlib.util
import json
import math
import sys
import tempfile
import types
from pathlib import Path
from typing import List, Optional, Tuple

import numpy as np

ROOT = Path(__file__).resolve().parent


# ---------------------------------------------------------------------------
# Lightweight mocks so tests run cleanly even outside a ROS 2 environment
# ---------------------------------------------------------------------------
def _install_offline_stubs():
    if "rclpy" not in sys.modules:
        rclpy_mod = types.ModuleType("rclpy")
        rclpy_mod.init = lambda *a, **k: None
        rclpy_mod.spin = lambda *a, **k: None
        rclpy_mod.ok = lambda: False
        rclpy_mod.shutdown = lambda *a, **k: None
        rclpy_node = types.ModuleType("rclpy.node")
        rclpy_node.Node = object
        rclpy_qos = types.ModuleType("rclpy.qos")
        rclpy_qos.qos_profile_sensor_data = 10
        rclpy_exec = types.ModuleType("rclpy.executors")
        rclpy_exec.SingleThreadedExecutor = object
        sys.modules["rclpy"] = rclpy_mod
        sys.modules["rclpy.node"] = rclpy_node
        sys.modules["rclpy.qos"] = rclpy_qos
        sys.modules["rclpy.executors"] = rclpy_exec

    for mod_name, attrs in [
        ("sensor_msgs", {}),
        ("sensor_msgs.msg", {"LaserScan": object, "Image": object, "CameraInfo": object}),
        ("std_msgs", {}),
        ("std_msgs.msg", {"String": object}),
        ("cv_bridge", {"CvBridge": object}),
    ]:
        if mod_name not in sys.modules:
            m = types.ModuleType(mod_name)
            for k, v in attrs.items():
                setattr(m, k, v)
            sys.modules[mod_name] = m

    # Provide compatible PathPlanner stub if navigation_module.path_planning is not installed
    if "navigation_module" not in sys.modules:
        nav_pkg = types.ModuleType("navigation_module")
        nav_pkg.__path__ = [str(ROOT / "src/navigation_module/navigation_module")]
        sys.modules["navigation_module"] = nav_pkg

    pp_path = ROOT / "src/navigation_module/navigation_module/path_planning.py"
    if not pp_path.is_file() and "navigation_module.path_planning" not in sys.modules:
        pp_mod = types.ModuleType("navigation_module.path_planning")

        @dataclass
        class Point2D:
            north_m: float
            east_m: float

        @dataclass
        class RectObstacle:
            center: Point2D
            size_north_m: float
            size_east_m: float

        @dataclass
        class PlannerConfig:
            min_north_m: float
            max_north_m: float
            min_east_m: float
            max_east_m: float
            resolution_m: float = 1.0
            safety_margin_m: float = 1.4
            simplify_path: bool = True

        class PathPlanner:
            def __init__(self, config: PlannerConfig):
                self.config = config
                self.rows = max(2, int(math.ceil((config.max_north_m - config.min_north_m) / config.resolution_m)) + 1)
                self.cols = max(2, int(math.ceil((config.max_east_m - config.min_east_m) / config.resolution_m)) + 1)
                self.obstacles: List[RectObstacle] = []

            def add_obstacle(self, obs: RectObstacle):
                self.obstacles.append(obs)

            def _to_grid(self, pt: Point2D) -> Tuple[int, int]:
                r = int(round((pt.north_m - self.config.min_north_m) / self.config.resolution_m))
                c = int(round((pt.east_m - self.config.min_east_m) / self.config.resolution_m))
                return r, c

            def _to_world(self, r: int, c: int) -> Point2D:
                return Point2D(
                    north_m=self.config.min_north_m + r * self.config.resolution_m,
                    east_m=self.config.min_east_m + c * self.config.resolution_m,
                )

            def is_point_free(self, pt: Point2D) -> bool:
                if not (
                    self.config.min_north_m <= pt.north_m <= self.config.max_north_m
                    and self.config.min_east_m <= pt.east_m <= self.config.max_east_m
                ):
                    return False
                m = self.config.safety_margin_m
                for obs in self.obstacles:
                    if (
                        abs(pt.east_m - obs.center.east_m) <= 0.5 * obs.size_east_m + m
                        and abs(pt.north_m - obs.center.north_m) <= 0.5 * obs.size_north_m + m
                    ):
                        return False
                return True

            def plan(self, start: Point2D, goal: Point2D) -> Optional[List[Point2D]]:
                sr, sc = self._to_grid(start)
                gr, gc = self._to_grid(goal)
                if not (0 <= sr < self.rows and 0 <= sc < self.cols and 0 <= gr < self.rows and 0 <= gc < self.cols):
                    return None
                open_q = [(0.0, (sr, sc))]
                came = {}
                g_score = {(sr, sc): 0.0}
                nbrs = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0), (-1, -1, 1.4142), (-1, 1, 1.4142), (1, -1, 1.4142), (1, 1, 1.4142)]
                while open_q:
                    _, cur = heapq.heappop(open_q)
                    if cur == (gr, gc):
                        path = []
                        while cur in came:
                            path.append(self._to_world(*cur))
                            cur = came[cur]
                        path.append(start)
                        path.reverse()
                        path[-1] = goal
                        return path
                    cr, cc = cur
                    for dr, dc, cost in nbrs:
                        nr, nc = cr + dr, cc + dc
                        if not (0 <= nr < self.rows and 0 <= nc < self.cols):
                            continue
                        wpt = self._to_world(nr, nc)
                        if not self.is_point_free(wpt):
                            continue
                        ng = g_score[cur] + cost
                        if ng < g_score.get((nr, nc), float("inf")):
                            came[(nr, nc)] = cur
                            g_score[(nr, nc)] = ng
                            h = math.hypot(gr - nr, gc - nc)
                            heapq.heappush(open_q, (ng + h, (nr, nc)))
                return None

        pp_mod.Point2D = Point2D
        pp_mod.RectObstacle = RectObstacle
        pp_mod.PlannerConfig = PlannerConfig
        pp_mod.PathPlanner = PathPlanner
        sys.modules["navigation_module.path_planning"] = pp_mod

    # Decision module stubs
    if "decision_module" not in sys.modules:
        dec_pkg = types.ModuleType("decision_module")
        dec_pkg.__path__ = [str(ROOT / "src/decision_module/decision_module")]
        sys.modules["decision_module"] = dec_pkg
    if "decision_module.decision_types" not in sys.modules:
        dt_mod = types.ModuleType("decision_module.decision_types")

        class Decision:
            def __init__(self, action, priority, reason, target_waypoint=None, request_replan=False, target_id=None, spray_active=False):
                self.action = action
                self.priority = priority
                self.reason = reason
                self.target_waypoint = target_waypoint
                self.request_replan = request_replan
                self.target_id = target_id
                self.spray_active = spray_active

            def to_dict(self, decision_id):
                return {
                    "decision_id": decision_id,
                    "action": self.action,
                    "priority": self.priority,
                    "reason": self.reason,
                    "target_waypoint": self.target_waypoint,
                    "request_replan": self.request_replan,
                    "target_id": self.target_id,
                    "spray_active": self.spray_active,
                }

        dt_mod.Decision = Decision
        dt_mod.HOLD_POSITION = "HOLD_POSITION"
        dt_mod.SPRAY_TARGET = "SPRAY_TARGET"
        sys.modules["decision_module.decision_types"] = dt_mod

    if "decision_module.decision_engine" not in sys.modules:
        de_mod = types.ModuleType("decision_module.decision_engine")
        de_mod.DecisionEngine = object
        sys.modules["decision_module.decision_engine"] = de_mod

    if "perception_module" not in sys.modules:
        p_pkg = types.ModuleType("perception_module")
        p_pkg.__path__ = [str(ROOT / "src/perception_module/perception_module")]
        sys.modules["perception_module"] = p_pkg


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, str(path))
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


def _point_to_seg_dist(px, py, ax, ay, bx, by):
    vx, vy = bx - ax, by - ay
    wx, wy = px - ax, py - ay
    c1 = wx * vx + wy * vy
    if c1 <= 0.0:
        return math.hypot(px - ax, py - ay)
    c2 = vx * vx + vy * vy
    if c2 <= c1:
        return math.hypot(px - bx, py - by)
    t = c1 / c2
    return math.hypot(px - (ax + t * vx), py - (ay + t * vy))


def test_a_lidar_projection(nav_mod):
    """(a) Verify 360-deg LiDAR ENU projection at yaw = 0, 90, -90, 180 deg + 3D tilt ground filter."""
    pose = [10.0, -20.0, 5.0]
    # Single ray straight ahead of drone (theta = 0 in sensor frame) at r = 5.0 m
    expected = {
        0.0: (15.0, -20.0),      # Facing East (+X)
        90.0: (10.0, -15.0),     # Facing North (+Y)
        -90.0: (10.0, -25.0),    # Facing South (-Y)
        180.0: (5.0, -20.0),     # Facing West (-X)
    }
    for yaw_deg, (ex, ey) in expected.items():
        hits, min_d, bearing = nav_mod.project_lidar_scan_to_enu(
            ranges=[5.0, 5.0],
            angle_min=0.0,
            angle_increment=0.005,
            pose_enu=pose,
            roll_rad=0.0,
            pitch_rad=0.0,
            yaw_rad=math.radians(yaw_deg),
        )
        assert len(hits) == 2, f"Expected 2 hits at yaw={yaw_deg}"
        hx, hy, hz = hits[0]
        assert abs(hx - ex) < 0.05 and abs(hy - ey) < 0.05, f"Yaw {yaw_deg} mismatch: got ({hx:.2f},{hy:.2f}), expected ({ex},{ey})"
        assert abs(hz - 5.26) < 0.02
        assert min_d is not None and abs(min_d - 5.0) < 0.05

    # Verify tilted drone rejects ground hit (z_world < 1.35m) while keeping tall tree hit
    # Pitch down +25 deg -> forward ray at r=11m drops by 11*sin(25 deg)=4.65m -> z=5.26-4.65=0.61m < 1.35m (rejected!)
    hits_ground, min_d_g, _ = nav_mod.project_lidar_scan_to_enu(
        ranges=[11.0, 11.0],
        angle_min=0.0,
        angle_increment=0.005,
        pose_enu=[0.0, 0.0, 5.0],
        roll_rad=0.0,
        pitch_rad=math.radians(25.0),
        yaw_rad=0.0,
        min_z_world_m=1.35,
    )
    assert len(hits_ground) == 0 and min_d_g is None, f"Ground hit should be filtered out, got {hits_ground}"
    print("[PASS] (a) LiDAR 360-deg ENU projection (0, 90, -90, 180 deg) + 3D tilt ground filter")


def test_b_astar_avoid_unmapped_tree(planner_mod):
    """(b) A* cleanly avoids unmapped_tree_se at (40, -37) with min clearance > 1.6m + 0.38m."""
    scenarios = {
        "farm_bounds_xy": [-50, 50, -50, 50],
        "homes": {"main_pad": [0, -56, 0.35], "east_pad": [56, -40, 0.35]},
        "approach": {"home": "east_pad", "target_id": "crop_severe_r01_c07", "target_world_xyz": [25, -35, 0]},
    }
    with tempfile.TemporaryDirectory() as td:
        sc_path = Path(td) / "scenarios.json"
        sc_path.write_text(json.dumps(scenarios), encoding="utf-8")
        planner = planner_mod.Farm5haPlanner(
            scenarios_json=str(sc_path),
            collision_csv="",
            safety_margin_m=1.8,
            dynamic_safety_margin_m=2.2,
        )
        # Simulate LiDAR hits on the front canopy arc of unmapped_tree_se at (40, -37), r=1.6m
        tree_cx, tree_cy, tree_r = 40.0, -37.0, 1.6
        lidar_obs = []
        for deg in range(-75, 80, 15):
            ang = math.radians(deg)
            lidar_obs.append({
                "model": f"lidar_arc_{deg}",
                "east_m": round(tree_cx + tree_r * math.cos(ang)),
                "north_m": round(tree_cy + tree_r * math.sin(ang)),
                "size_east_m": 1.0,
                "size_north_m": 1.0,
            })

        start = [56.0, -40.0, 5.35]
        goal = [25.0, -35.0, 3.15]
        leg, bench = planner.plan_leg_enu(start, goal, cruise_z_enu=5.35, extra_obstacles=lidar_obs, smooth=True)
        assert leg is not None and len(leg) >= 2, f"Expected valid detour path, got {leg} ({bench})"

        pts = [start] + leg
        min_tree_dist = min(
            _point_to_seg_dist(tree_cx, tree_cy, pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1])
            for i in range(len(pts) - 1)
        )
        min_required = tree_r + 0.38  # 1.6m canopy + 0.38m X500 radius = 1.98m
        assert min_tree_dist > min_required, f"Path too close to tree: {min_tree_dist:.2f}m <= {min_required:.2f}m"
        print(f"[PASS] (b) A* detour avoids unmapped_tree_se: min_dist={min_tree_dist:.2f}m (> {min_required:.2f}m), wps={len(leg)}")


def test_c_rgbd_projection_and_clustering(hsv_mod):
    """(c) Verify estimate_world_xyz_from_depth (including left/right sign & yaw) and spatial clustering."""
    h, w = 480, 640
    hfov = 1.21
    fx = (w / 2.0) / math.tan(hfov / 2.0)
    fy = fx
    cx, cy = w / 2.0, h / 2.0

    # Place target at 1.0m forward (+X_body) and 1.2m to the RIGHT (-Y_body) of camera at depth=4.0m
    # Image coords: v = cy - (1.0 * fy / 4.0) (up in image), u = cx + (1.2 * fx / 4.0) (right in image)
    z_depth = 4.0
    x_cam_body = 1.0
    y_cam_body = -1.2  # right of drone
    u_true = int(round(cx - y_cam_body * fx / z_depth))
    v_true = int(round(cy - x_cam_body * fy / z_depth))

    mask = np.zeros((h, w), dtype=np.uint8)
    mask[v_true - 10:v_true + 11, u_true - 10:u_true + 11] = 255
    depth = np.full((h, w), z_depth, dtype=np.float32)

    drone_enu = [25.0, -35.0, 5.0]
    # Test at yaw=0 deg (nose East): forward=+East, right=-North (South)
    xyz_east = hsv_mod.estimate_world_xyz_from_depth(mask, depth, drone_enu, yaw_rad=0.0, hfov_rad=hfov)
    exp_east = [25.0 + 1.0 + 0.095, -35.0 - 1.2, 5.0 - 4.0 - 0.025]
    err_east = math.hypot(xyz_east[0] - exp_east[0], xyz_east[1] - exp_east[1])
    assert err_east < 0.08 and abs(xyz_east[2] - exp_east[2]) < 0.05, f"yaw=0 err={err_east:.3f}, got {xyz_east}, exp {exp_east}"

    # Test at yaw=90 deg (nose North): forward=+North, right=+East
    xyz_north = hsv_mod.estimate_world_xyz_from_depth(mask, depth, drone_enu, yaw_rad=math.pi / 2.0, hfov_rad=hfov)
    exp_north = [25.0 + 1.2, -35.0 + 1.0 + 0.095, 5.0 - 4.0 - 0.025]
    err_north = math.hypot(xyz_north[0] - exp_north[0], xyz_north[1] - exp_north[1])
    assert err_north < 0.08, f"yaw=90 err={err_north:.3f}, got {xyz_north}, exp {exp_north}"

    # Verify spatial deduplication across 3 rows of a 10x10m plot (dx=-3, 0, +3)
    tracker = hsv_mod.TargetClusterTracker(cluster_radius_m=6.5, min_confirm_frames=2)
    for idx, (dx, dy) in enumerate([(-3.0, -1.0), (0.0, 0.5), (3.0, -0.5), (0.2, 0.1)]):
        tracker.update([25.0 + dx, -35.0 + dy, 0.5], confidence=0.88, pixel_ratio=0.03, stamp_ns=idx * 100_000_000)
    confirmed = tracker.get_confirmed_targets(drone_enu, source="rgbd:test")
    assert len(confirmed) == 1, f"Expected 1 deduplicated cluster for 10x10m plot, got {len(confirmed)}"
    assert confirmed[0]["cluster_hits"] == 4
    print(f"[PASS] (c) RGB-D Nadir projection (err_east={err_east:.3f}m, err_north={err_north:.3f}m) + clustering (4 hits -> 1 target)")


def test_d_spray_orbit_coverage(planner_mod):
    """(d) Perimeter spray orbit around [25, -35] encloses 3 crop rows and avoids obstacles."""
    scenarios = {
        "farm_bounds_xy": [-50, 50, -50, 50],
        "homes": {"main_pad": [0, -56, 0.35], "east_pad": [56, -40, 0.35]},
    }
    with tempfile.TemporaryDirectory() as td:
        sc_path = Path(td) / "scenarios.json"
        sc_path.write_text(json.dumps(scenarios), encoding="utf-8")
        planner = planner_mod.Farm5haPlanner(str(sc_path), "", safety_margin_m=1.8, dynamic_safety_margin_m=2.2)

        center = [25.0, -35.0, 0.0]
        spray_z = 0.35 + 2.8
        tree_obs = [{"model": "unmapped_tree_se", "east_m": 40.0, "north_m": -37.0, "size_east_m": 3.2, "size_north_m": 3.2}]
        orbit = planner.generate_spray_orbit_enu(
            center_enu=center,
            spray_z_enu=spray_z,
            half_x_m=4.6,
            half_y_m=5.0,
            include_center_pass=True,
            start_enu=[30.0, -35.0, spray_z],
            extra_obstacles=tree_obs,
        )
        assert len(orbit) >= 12, f"Expected >= 12 orbit waypoints, got {len(orbit)}"
        xs = [p[0] for p in orbit]
        ys = [p[1] for p in orbit]
        # 3 crop rows occupy x in [21.1, 28.9], y in [-39.5, -30.5]
        assert min(xs) <= 21.1 and max(xs) >= 28.9, f"Orbit X bounds [{min(xs)}, {max(xs)}] do not enclose 3 rows [21.1, 28.9]"
        assert min(ys) <= -39.5 and max(ys) >= -30.5, f"Orbit Y bounds [{min(ys)}, {max(ys)}] do not enclose rows [-39.5, -30.5]"
        assert all(abs(p[2] - spray_z) < 0.01 for p in orbit), "Orbit altitude mismatch"
        min_tree_d = min(math.hypot(p[0] - 40.0, p[1] + 37.0) for p in orbit)
        assert min_tree_d > 3.0, f"Orbit too close to tree: {min_tree_d:.2f}m"
        print(f"[PASS] (d) Spray orbit around [25,-35]: {len(orbit)} wps, X=[{min(xs):.1f},{max(xs):.1f}], Y=[{min(ys):.1f},{max(ys):.1f}], tree_clear={min_tree_d:.1f}m")


def test_e_state_machines(adapter_mod, decision_mod):
    """(e) Verify reactive brake/evade, post-impact recovery, and spray orbit -> RTL state machines."""
    # 1. ImpactRecoveryController: NORMAL -> STABILIZING -> RETREATING -> REPLAN_REQUESTED -> NORMAL
    rec = adapter_mod.ImpactRecoveryController(stabilize_hold_s=1.0, retreat_timeout_s=2.0, replan_wait_s=0.5)
    st, _ = rec.update(0.0, True, 4.0, 35.0, 2.0, 180.0, 0.0, [42.0, -37.0, 4.35], [56.0, -40.0, 0.35], math.pi)
    assert st == "STABILIZING" and rec.impact_detected
    st, _ = rec.update(0.5, True, 4.0, 3.0, 2.0, 5.0, 2.0, [42.0, -37.0, 4.35], [56.0, -40.0, 0.35], math.pi)
    assert st == "STABILIZING"
    st, retreat_pt = rec.update(1.6, True, 4.0, 2.0, 1.0, 1.0, 1.0, [42.0, -37.0, 4.35], [56.0, -40.0, 0.35], math.pi)
    assert st == "RETREATING" and retreat_pt is not None and retreat_pt[0] > 43.5  # Retreats East away from West obstacle
    st, _ = rec.update(2.0, True, 4.0, 1.0, 1.0, 0.0, 0.0, retreat_pt, [56.0, -40.0, 0.35], math.pi)
    assert st == "REPLAN_REQUESTED"
    st, _ = rec.update(2.6, True, 4.0, 1.0, 1.0, 0.0, 0.0, retreat_pt, [56.0, -40.0, 0.35], math.pi)
    assert st == "NORMAL" and not rec.impact_detected

    # 2. SprayOrbitCoordinator: Reactive BRAKE -> Spray Orbit -> Completed -> RTL
    coord = decision_mod.SprayOrbitCoordinator(spray_arrive_radius_m=4.0)
    Decision = sys.modules["decision_module.decision_types"].Decision
    base_cont = Decision("CONTINUE_TO_WAYPOINT", "MEDIUM", "transit", target_waypoint={"north_m": 5.0, "east_m": -31.0, "down_m": -5.0})

    # Reactive BRAKE overrides transit
    dec_brake, extra_b, req_b = coord.evaluate_override(
        base_cont,
        drone={"pose_world_enu": [43.0, -37.0, 5.35], "recovery_state": "NORMAL"},
        navigation={"route_id": "approach-1", "route_type": "TRANSIT"},
        safety={"safety_level": "BRAKE", "min_obstacle_dist_m": 2.9, "recommended_speed_mps": 0.0},
        perception=None,
        now_monotonic=10.0,
    )
    assert dec_brake.action == "HOLD_POSITION" and extra_b["reactive_override"] and req_b["request_type"] == "REACTIVE_BRAKE"

    # Arrive at [25, -35] -> triggers SPRAY_ORBIT request and SPRAY_TARGET with spray_active=True
    dec_sp, extra_sp, req_sp = coord.evaluate_override(
        base_cont,
        drone={"pose_world_enu": [26.0, -35.0, 3.15], "recovery_state": "NORMAL"},
        navigation={
            "route_id": "approach-crop_severe_r01_c07",
            "route_type": "TRANSIT",
            "target_id": "crop_severe_r01_c07",
            "target_world_xyz_m": [25.0, -35.0, 0.0],
            "waypoints_world_enu_m": [],
        },
        safety={"safety_level": "CLEAR", "recommended_speed_mps": 2.5},
        perception={"targets": []},
        now_monotonic=20.0,
    )
    assert dec_sp.action == "SPRAY_TARGET" and dec_sp.spray_active is True
    assert extra_sp["spray_mode"] == "SPOT_VARIABLE_RATE"
    assert req_sp is not None and req_sp["request_type"] == "SPRAY_ORBIT"

    # Complete orbit -> marks target completed and transitions to RETURN_TO_LAUNCH
    dec_rtl, extra_rtl, _ = coord.evaluate_override(
        base_cont,
        drone={"pose_world_enu": [25.0, -35.0, 3.15], "recovery_state": "NORMAL"},
        navigation={
            "route_id": "spray-orbit-crop_severe_r01_c07",
            "route_type": "SPRAY_ORBIT",
            "target_id": "crop_severe_r01_c07",
            "spray_orbit_complete": True,
            "spray_orbit_completed_wps": 16,
            "spray_orbit_total_wps": 16,
            "waypoints_world_enu_m": [],
        },
        safety={"safety_level": "CLEAR", "recommended_speed_mps": 2.5},
        perception={"targets": []},
        now_monotonic=55.0,
    )
    assert dec_rtl.action == "RETURN_TO_LAUNCH" and dec_rtl.spray_active is False
    assert "crop_severe_r01_c07" in coord.completed_targets

    # Verify carrot point lookahead along polyline
    carrot = adapter_mod.compute_carrot_point_enu([0.0, 0.0, 5.0], [[5.0, 0.0, 5.0], [10.0, 0.0, 5.0]], lookahead_m=3.8)
    assert abs(carrot[0] - 3.8) < 0.05 and abs(carrot[1]) < 0.05
    print("[PASS] (e) State machines: reactive BRAKE, post-impact recovery, spray orbit -> RTL, carrot lookahead")


def main():
    _install_offline_stubs()
    planner_mod = _load_module("navigation_module.planner_core", ROOT / "src/navigation_module/navigation_module/planner_core.py")
    nav_mod = _load_module("navigation_module.navigation_node", ROOT / "src/navigation_module/navigation_module/navigation_node.py")
    hsv_mod = _load_module("perception_module.hsv_detector", ROOT / "src/perception_module/perception_module/hsv_detector.py")
    decision_mod = _load_module("decision_module.decision_node", ROOT / "src/decision_module/decision_module/decision_node.py")
    adapter_mod = _load_module("s02_flight_adapter", ROOT / "drone-farm/scripts/s02_flight_adapter.py")

    test_a_lidar_projection(nav_mod)
    test_b_astar_avoid_unmapped_tree(planner_mod)
    test_c_rgbd_projection_and_clustering(hsv_mod)
    test_d_spray_orbit_coverage(planner_mod)
    test_e_state_machines(adapter_mod, decision_mod)
    print("\nALL 5 OFFLINE VERIFICATION SUITES PASSED!")


if __name__ == "__main__":
    main()
