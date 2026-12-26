"""ROS 2 node for Module C (Ngo): Smooth A* Planner, 3D Tilt-Compensated LiDAR Avoidance,
Reactive Safety Layer, and Perimeter Spray Orbit generator."""

from collections import deque
import json
import math
from typing import Any, Deque, Dict, List, Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from .planner_core import Farm5haPlanner, enu_to_ned_offset, polyline_length_m


def _rot_zyx(roll_rad: float, pitch_rad: float, yaw_rad: float, vx: float, vy: float, vz: float) -> Tuple[float, float, float]:
    """Rotate vector (vx, vy, vz) from body FLU to world ENU via R_z(yaw) @ R_y(pitch) @ R_x(roll)."""
    cr, sr = math.cos(roll_rad), math.sin(roll_rad)
    cp, sp = math.cos(pitch_rad), math.sin(pitch_rad)
    cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)

    # R_x(roll)
    x1 = vx
    y1 = cr * vy - sr * vz
    z1 = sr * vy + cr * vz
    # R_y(pitch)
    x2 = cp * x1 + sp * z1
    y2 = y1
    z2 = -sp * x1 + cp * z1
    # R_z(yaw)
    x3 = cy * x2 - sy * y2
    y3 = sy * x2 + cy * y2
    z3 = z2
    return x3, y3, z3


def project_lidar_scan_to_enu(
    ranges: List[float],
    angle_min: float,
    angle_increment: float,
    pose_enu: List[float],
    roll_rad: float = 0.0,
    pitch_rad: float = 0.0,
    yaw_rad: float = 0.0,
    lidar_mount_z_m: float = 0.26,
    min_range_m: float = 0.55,
    max_range_m: float = 14.0,
    min_z_world_m: float = 1.35,
) -> Tuple[List[Tuple[float, float, float]], Optional[float], Optional[float]]:
    """Project 2D 360-deg LiDAR rays into 3D ENU world coordinates with full tilt compensation.

    Filters out ground (z~0) and crop-row hits (z<=0.85m) using 3D ray height z_world >= min_z_world_m.
    Returns (hits_enu_xyz, min_confirmed_dist_m, nearest_bearing_enu_rad).
    """
    px, py, pz = float(pose_enu[0]), float(pose_enu[1]), float(pose_enu[2])
    hits: List[Tuple[float, float, float]] = []
    valid_rays: List[Tuple[int, float, float, float]] = []

    for idx, raw_r in enumerate(ranges):
        r = float(raw_r)
        if not math.isfinite(r) or r < min_range_m or r > max_range_m:
            continue
        theta = angle_min + idx * angle_increment
        bx = r * math.cos(theta)
        by = r * math.sin(theta)
        bz = lidar_mount_z_m
        dx, dy, dz = _rot_zyx(roll_rad, pitch_rad, yaw_rad, bx, by, bz)
        wx, wy, wz = px + dx, py + dy, pz + dz
        if wz < min_z_world_m:
            continue
        hits.append((wx, wy, wz))
        horiz_d = math.hypot(dx, dy)
        bearing_enu = math.atan2(dy, dx)
        valid_rays.append((idx, horiz_d, bearing_enu, r))

    # Require at least 2 nearby valid rays (within 3 indices and 0.6m) for reactive min distance
    min_dist: Optional[float] = None
    nearest_bearing: Optional[float] = None
    n_valid = len(valid_rays)
    for i in range(n_valid):
        idx_i, d_i, b_i, _ = valid_rays[i]
        confirmed = False
        if i > 0 and (idx_i - valid_rays[i - 1][0]) <= 3 and abs(d_i - valid_rays[i - 1][1]) <= 0.6:
            confirmed = True
        elif i + 1 < n_valid and (valid_rays[i + 1][0] - idx_i) <= 3 and abs(valid_rays[i + 1][1] - d_i) <= 0.6:
            confirmed = True
        if confirmed and (min_dist is None or d_i < min_dist):
            min_dist = d_i
            nearest_bearing = b_i

    return hits, min_dist, nearest_bearing


class NavigationNode(Node):
    def __init__(self):
        super().__init__("navigation_node")
        self.declare_parameter("scenarios_json", "/home/phong/drone-sim/simulation/farm_5ha_project/config/scenarios.json")
        self.declare_parameter("collision_csv", "/home/phong/drone-sim/simulation/farm_5ha_project/config/collision_geometry.csv")
        self.declare_parameter("perception_fixture_json", "")
        self.declare_parameter("default_mode", "coverage")
        self.declare_parameter("mission_id", "coverage-01")
        self.declare_parameter("cruise_altitude_agl_m", 5.0)
        self.declare_parameter("spray_altitude_agl_m", 2.8)
        self.declare_parameter("waypoint_reach_radius_m", 1.5)
        self.declare_parameter("spray_waypoint_reach_radius_m", 1.3)
        self.declare_parameter("safety_margin_m", 1.8)
        self.declare_parameter("lidar_safety_margin_m", 2.8)
        self.declare_parameter("grid_resolution_m", 1.0)
        self.declare_parameter("publish_rate_hz", 5.0)
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("lidar_mount_z_m", 0.26)
        self.declare_parameter("lidar_min_range_m", 0.55)
        self.declare_parameter("lidar_max_range_m", 14.0)
        self.declare_parameter("lidar_obstacle_box_m", 1.0)
        self.declare_parameter("lidar_min_flight_alt_m", 1.8)
        self.declare_parameter("lidar_min_ground_z_m", 1.35)
        self.declare_parameter("lidar_max_tilt_deg", 15.0)
        self.declare_parameter("lidar_max_yaw_rate_dps", 45.0)
        self.declare_parameter("lidar_min_hits_per_cell", 2)
        self.declare_parameter("lidar_max_cells_per_scan", 45)
        self.declare_parameter("lidar_cell_ttl_s", 22.0)
        self.declare_parameter("lidar_caution_dist_m", 5.5)
        self.declare_parameter("lidar_brake_dist_m", 3.5)
        self.declare_parameter("lidar_evade_dist_m", 2.2)
        self.declare_parameter("replan_cooldown_s", 1.2)
        self.declare_parameter("spray_orbit_half_x_m", 4.6)
        self.declare_parameter("spray_orbit_half_y_m", 5.0)
        self.declare_parameter("spray_orbit_corner_radius_m", 1.2)
        self.declare_parameter("spray_orbit_include_center", True)

        scenarios_json = str(self.get_parameter("scenarios_json").value)
        collision_csv = str(self.get_parameter("collision_csv").value)
        self.fixture_json = str(self.get_parameter("perception_fixture_json").value)
        self.mode = str(self.get_parameter("default_mode").value)
        self.mission_id = str(self.get_parameter("mission_id").value)
        self.cruise_agl = float(self.get_parameter("cruise_altitude_agl_m").value)
        self.spray_agl = float(self.get_parameter("spray_altitude_agl_m").value)
        self.reach_radius = float(self.get_parameter("waypoint_reach_radius_m").value)
        self.spray_reach_radius = float(self.get_parameter("spray_waypoint_reach_radius_m").value)
        self.safety_margin = float(self.get_parameter("safety_margin_m").value)
        self.lidar_safety_margin = float(self.get_parameter("lidar_safety_margin_m").value)
        self.lidar_mount_z_m = float(self.get_parameter("lidar_mount_z_m").value)
        self.lidar_min_range = float(self.get_parameter("lidar_min_range_m").value)
        self.lidar_max_range = float(self.get_parameter("lidar_max_range_m").value)
        self.lidar_box_m = float(self.get_parameter("lidar_obstacle_box_m").value)
        self.lidar_min_alt = float(self.get_parameter("lidar_min_flight_alt_m").value)
        self.lidar_min_ground_z = float(self.get_parameter("lidar_min_ground_z_m").value)
        self.lidar_max_tilt_deg = float(self.get_parameter("lidar_max_tilt_deg").value)
        self.lidar_max_yaw_rate_dps = float(self.get_parameter("lidar_max_yaw_rate_dps").value)
        self.lidar_min_hits = int(self.get_parameter("lidar_min_hits_per_cell").value)
        self.lidar_max_cells_per_scan = int(self.get_parameter("lidar_max_cells_per_scan").value)
        self.lidar_cell_ttl_s = float(self.get_parameter("lidar_cell_ttl_s").value)
        self.caution_dist_m = float(self.get_parameter("lidar_caution_dist_m").value)
        self.brake_dist_m = float(self.get_parameter("lidar_brake_dist_m").value)
        self.evade_dist_m = float(self.get_parameter("lidar_evade_dist_m").value)
        self.replan_cooldown_ns = int(float(self.get_parameter("replan_cooldown_s").value) * 1e9)
        self.orbit_half_x = float(self.get_parameter("spray_orbit_half_x_m").value)
        self.orbit_half_y = float(self.get_parameter("spray_orbit_half_y_m").value)
        self.orbit_corner_r = float(self.get_parameter("spray_orbit_corner_radius_m").value)
        self.orbit_include_center = bool(self.get_parameter("spray_orbit_include_center").value)
        scan_topic = str(self.get_parameter("scan_topic").value)
        rate = float(self.get_parameter("publish_rate_hz").value)

        self.planner = Farm5haPlanner(
            scenarios_json=scenarios_json,
            collision_csv=collision_csv,
            safety_margin_m=self.safety_margin,
            grid_resolution_m=float(self.get_parameter("grid_resolution_m").value),
            dynamic_safety_margin_m=self.lidar_safety_margin,
        )

        self.home_enu: List[float] = list(
            self.planner.scenarios["homes"]["east_pad" if self.mode in ("approach", "detour", "no_path") else "main_pad"]
        )
        self.pose_enu: List[float] = list(self.home_enu)
        self.yaw_rad: float = 0.0
        self.roll_deg: float = 0.0
        self.pitch_deg: float = 0.0
        self.yaw_rate_dps: float = 0.0
        self._has_attitude: bool = False
        self._last_att_ns: int = 0
        self._last_att_yaw_rad: float = 0.0
        self._last_unstable_ns: int = 0
        self._last_move_pose: List[float] = list(self.home_enu)
        self._state_history: Deque[Tuple[int, List[float], float, float, float]] = deque(maxlen=50)

        self.gps_valid = True
        self.active_target_id: Optional[str] = None
        self.active_target_world_xyz: Optional[List[float]] = None
        self.replan_count = 0
        self.no_path_recovery_attempts = 0

        self._lidar_cells: Dict[Tuple[int, int], float] = {}
        self._lidar_cells_3d: Dict[Tuple[int, int, int], float] = {}
        self._depth_cells: Dict[Tuple[int, int], float] = {}
        self._depth_cells_3d: Dict[Tuple[int, int, int], float] = {}
        self._ray_clear_counts: Dict[Tuple[int, int, int], int] = {}
        self._last_replan_ns: int = 0
        self._last_clutter_warn_ns: int = 0
        self._last_goal_enu: Optional[List[float]] = None

        # Reactive safety state
        self.safety_level: str = "CLEAR"
        self.min_obstacle_dist_m: Optional[float] = None
        self.nearest_obstacle_bearing_enu_rad: Optional[float] = None
        self.recommended_speed_mps: float = 2.5
        self.evade_waypoint_enu: Optional[List[float]] = None
        self._last_safety_pub_ns: int = 0

        # Route & spray-orbit state
        self.route_id = "init-route"
        self.route_type = "TRANSIT"
        self.status = "OK"
        self.path_valid = True
        self.replan_required = False
        self.waypoints_enu: List[List[float]] = []
        self.current_idx = 0
        self.waypoint_reached_flag = False
        self.outbound_distance_m: Optional[float] = 0.0
        self.return_distance_m: Optional[float] = 0.0
        self.spray_orbit_total_wps: int = 0
        self.spray_orbit_completed_wps: int = 0
        self.spray_orbit_complete: bool = False

        self._load_initial_route()
        if self.waypoints_enu:
            self._last_goal_enu = list(self.waypoints_enu[-1])

        self.create_subscription(String, "/drone/status", self._on_drone_status, 20)
        self.create_subscription(String, "/perception/targets", self._on_perception_targets, 10)
        self.create_subscription(String, "/navigation/replan_request", self._on_replan_request, 10)
        self.create_subscription(LaserScan, scan_topic, self._on_laser_scan, qos_profile_sensor_data)
        self.nav_pub = self.create_publisher(String, "/navigation/status", 10)
        self.safety_pub = self.create_publisher(String, "/navigation/safety", 10)

        self.timer = self.create_timer(1.0 / rate, self._publish_status)
        self.get_logger().info(
            f"NavigationNode (Module C v2: 3D-LiDAR + ReactiveSafety + SprayOrbit) started "
            f"mode='{self.mode}', mission_id='{self.mission_id}', waypoints={len(self.waypoints_enu)}, "
            f"static_margin={self.safety_margin}m, lidar_margin={self.lidar_safety_margin}m"
        )

    @staticmethod
    def _angle_diff_rad(a: float, b: float) -> float:
        return (a - b + math.pi) % (2.0 * math.pi) - math.pi

    def _get_interpolated_state(self, target_ns: int) -> Tuple[List[float], float, float, float]:
        if not self._state_history:
            return (
                list(self.pose_enu),
                math.radians(self.roll_deg),
                -math.radians(self.pitch_deg),
                self.yaw_rad,
            )
        if target_ns <= 0 or len(self._state_history) == 1:
            _, p, r, pi, y = self._state_history[-1]
            return list(p), r, pi, y
        if target_ns >= self._state_history[-1][0]:
            _, p, r, pi, y = self._state_history[-1]
            return list(p), r, pi, y
        if target_ns <= self._state_history[0][0]:
            _, p, r, pi, y = self._state_history[0]
            return list(p), r, pi, y

        prev = self._state_history[0]
        for cur in list(self._state_history)[1:]:
            if prev[0] <= target_ns <= cur[0]:
                dt = max(1, cur[0] - prev[0])
                alpha = float(target_ns - prev[0]) / float(dt)
                pose = [prev[1][i] + alpha * (cur[1][i] - prev[1][i]) for i in range(3)]
                roll = prev[2] + alpha * (cur[2] - prev[2])
                pitch = prev[3] + alpha * (cur[3] - prev[3])
                yaw = prev[4] + alpha * self._angle_diff_rad(cur[4], prev[4])
                return pose, roll, pitch, yaw
            prev = cur
        _, p, r, pi, y = self._state_history[-1]
        return list(p), r, pi, y

    def _prune_stale_cells(self, now_s: float, max_age_s: Optional[float] = None) -> None:
        if self.mode == "coverage":
            # Persist all obstacles discovered in Phase 1 for Phase 2 optimal A* routing
            return
        ttl = self.lidar_cell_ttl_s if max_age_s is None else max_age_s
        stale = [k for k, t in self._lidar_cells.items() if (now_s - t) > ttl]
        for k in stale:
            del self._lidar_cells[k]

    @staticmethod
    def _agl_to_band(agl_m: float) -> int:
        # Lop do cao min 1.0m (0..16) de bay o 5.5-6.8m KHONG bao gio xoa nham tan cay 3.0-5.0m
        return max(0, min(16, int(math.floor(float(agl_m)))))

    def _cells_for_agl_range(self, min_bin: int, max_bin: int, include_depth: bool = True) -> Dict[Tuple[int, int], float]:
        merged: Dict[Tuple[int, int], float] = {}
        for (gx, gy, b), ts in self._lidar_cells_3d.items():
            if min_bin <= b <= max_bin:
                merged[(gx, gy)] = ts
        if include_depth:
            for (gx, gy, b), ts in self._depth_cells_3d.items():
                if min_bin <= b <= max_bin and (gx, gy) not in merged:
                    merged[(gx, gy)] = ts
        return merged

    def _cells_for_band(self, band: int, include_depth: bool = True) -> Dict[Tuple[int, int], float]:
        # Lay dung lop hien tai (+/- 0 cho ray-clearing, dung khoang hep cho kiem tra va cham)
        return self._cells_for_agl_range(band, band, include_depth=include_depth)

    def _mapped_obstacles_by_band(self) -> Dict[str, List[List[float]]]:
        s = self.lidar_box_m
        hx, hy = float(self.home_enu[0]), float(self.home_enu[1])
        # under: 1.0-2.5m (duoi tan cay thap, quanh than), spray: 3.0-5.0m, over: 6.0-8.9m, high: >=9.0m
        band_specs = {
            "under": (1, 2),
            "spray": (3, 5),
            "over": (6, 8),
            "high": (9, 16),
        }
        out_bands: Dict[str, List[List[float]]] = {}
        for name, (b0, b1) in band_specs.items():
            cells = self._cells_for_agl_range(b0, b1, include_depth=True)
            pts: List[List[float]] = []
            for (gx, gy) in cells.keys():
                ex, ny = float(gx) * s, float(gy) * s
                if self.mode == "coverage":
                    if math.hypot(ex - hx, ny - hy) < 10.0:
                        continue
                    if ex < -27.0 or ex > 27.0 or ny < -47.0 or ny > 7.0:
                        continue
                pts.append([round(ex, 1), round(ny, 1)])
            out_bands[name] = pts[:160]
        return out_bands

    def _dynamic_obstacles(
        self,
        include_depth: bool = True,
        target_agl_m: Optional[float] = None,
        all_bands: bool = False,
    ) -> List[Dict[str, Any]]:
        now_s = self.get_clock().now().nanoseconds * 1e-9
        self._prune_stale_cells(now_s)
        s = self.lidar_box_m
        hx, hy = float(self.home_enu[0]), float(self.home_enu[1])
        out: List[Dict[str, Any]] = []
        if all_bands:
            merged_cells = dict(self._lidar_cells)
            if include_depth:
                for k_d, t_d in self._depth_cells.items():
                    if k_d not in merged_cells:
                        merged_cells[k_d] = t_d
        else:
            ref_agl = (float(self.pose_enu[2]) - float(self.home_enu[2])) if target_agl_m is None else float(target_agl_m)
            b = self._agl_to_band(ref_agl)
            merged_cells = self._cells_for_agl_range(max(0, b - 1), min(16, b), include_depth=include_depth)
        for (gx, gy) in merged_cells.keys():
            ex, ny = float(gx) * s, float(gy) * s
            if self.mode == "coverage":
                # Filter ground-tilt artifacts near main_pad or outside the 40x40m farm
                if math.hypot(ex - hx, ny - hy) < 10.0:
                    continue
                if ex < -27.0 or ex > 27.0 or ny < -47.0 or ny > 7.0:
                    continue
            out.append({
                "model": f"lidar_obs_{gx}_{gy}",
                "east_m": ex,
                "north_m": ny,
                "size_east_m": s,
                "size_north_m": s,
            })
        return out

    def _obs_bbox_str(self) -> str:
        if not self._lidar_cells:
            return "none"
        s = self.lidar_box_m
        xs = [gx * s for gx, _ in self._lidar_cells.keys()]
        ys = [gy * s for _, gy in self._lidar_cells.keys()]
        return f"x=[{min(xs):.1f},{max(xs):.1f}] y=[{min(ys):.1f},{max(ys):.1f}]"

    @staticmethod
    def _point_to_segment_dist(px: float, py: float, ax: float, ay: float, bx: float, by: float) -> float:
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

    def _path_blocked_by_lidar(self, lookahead_wps: int = 4) -> bool:
        if self.status != "OK" or not self.waypoints_enu or self.current_idx >= len(self.waypoints_enu):
            return False
        pts = [self.pose_enu] + self.waypoints_enu[self.current_idx:self.current_idx + lookahead_wps]
        agl_now = float(self.pose_enu[2]) - float(self.home_enu[2])
        thresh = self.lidar_safety_margin if agl_now >= 9.0 else (self.lidar_safety_margin + 0.35 * self.lidar_box_m)
        s = self.lidar_box_m
        check_cells = self._cells_for_band(self._agl_to_band(agl_now), include_depth=(agl_now < 9.0))
        for (gx, gy) in check_cells.keys():
            ox, oy = float(gx) * s, float(gy) * s
            for i in range(len(pts) - 1):
                if self._point_to_segment_dist(ox, oy, pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1]) < thresh:
                    return True
        return False

    def _publish_safety(self, now_ns: int) -> None:
        evade_ned = enu_to_ned_offset(self.evade_waypoint_enu, self.home_enu) if self.evade_waypoint_enu else None
        payload = {
            "schema_version": 1,
            "mission_id": self.mission_id,
            "stamp_ns": now_ns,
            "safety_level": self.safety_level,
            "min_obstacle_dist_m": round(self.min_obstacle_dist_m, 3) if self.min_obstacle_dist_m is not None else None,
            "nearest_obstacle_bearing_enu_rad": (
                round(self.nearest_obstacle_bearing_enu_rad, 4)
                if self.nearest_obstacle_bearing_enu_rad is not None
                else None
            ),
            "recommended_speed_mps": round(self.recommended_speed_mps, 2),
            "evade_waypoint_enu": self.evade_waypoint_enu,
            "evade_waypoint_ned": evade_ned,
        }
        out = String()
        out.data = json.dumps(payload, ensure_ascii=False)
        self.safety_pub.publish(out)
        self._last_safety_pub_ns = now_ns

    def _update_reactive_safety(
        self,
        now_ns: int,
        pose_enu: List[float],
        min_dist: Optional[float],
        nearest_bearing: Optional[float],
    ) -> None:
        prev_level = self.safety_level
        self.min_obstacle_dist_m = min_dist
        self.nearest_obstacle_bearing_enu_rad = nearest_bearing
        self.evade_waypoint_enu = None

        if min_dist is None or min_dist > self.caution_dist_m:
            self.safety_level = "CLEAR"
            self.recommended_speed_mps = 1.5 if self.route_type == "SPRAY_ORBIT" else 4.0
        elif min_dist > self.brake_dist_m:
            self.safety_level = "CAUTION"
            self.recommended_speed_mps = 1.4
        elif min_dist > self.evade_dist_m:
            in_forward_cone = True
            if nearest_bearing is not None and self.status == "OK" and self.waypoints_enu and self.current_idx < len(self.waypoints_enu):
                next_wp = self.waypoints_enu[self.current_idx]
                travel_ang = math.atan2(next_wp[1] - pose_enu[1], next_wp[0] - pose_enu[0])
                in_forward_cone = abs(self._angle_diff_rad(nearest_bearing, travel_ang)) <= math.radians(50.0)
            if in_forward_cone:
                self.safety_level = "BRAKE"
                self.recommended_speed_mps = 0.0
            else:
                self.safety_level = "CAUTION"
                self.recommended_speed_mps = 1.2
        else:
            self.safety_level = "EVADE"
            self.recommended_speed_mps = 1.0
            if nearest_bearing is not None:
                # Retreat 2.8m directly opposite the nearest obstacle
                escape_ang = nearest_bearing + math.pi
                escape_z = min(self.home_enu[2] + 15.8, max(pose_enu[2] + 0.6, self.home_enu[2] + self.spray_agl))
                self.evade_waypoint_enu = [
                    round(pose_enu[0] + 2.8 * math.cos(escape_ang), 3),
                    round(pose_enu[1] + 2.8 * math.sin(escape_ang), 3),
                    round(escape_z, 3),
                ]

        # Publish immediately on level change or at >= 10 Hz when in BRAKE/EVADE
        if (
            self.safety_level != prev_level
            or (self.safety_level in ("BRAKE", "EVADE") and (now_ns - self._last_safety_pub_ns) >= 100_000_000)
            or (now_ns - self._last_safety_pub_ns) >= 200_000_000
        ):
            self._publish_safety(now_ns)

    def _on_laser_scan(self, msg: LaserScan) -> None:
        agl = self.pose_enu[2] - self.home_enu[2]
        now_ns = self.get_clock().now().nanoseconds
        if agl < min(self.lidar_min_alt, 1.1) or not msg.ranges or not self._has_attitude:
            self._update_reactive_safety(now_ns, self.pose_enu, None, None)
            return

        if (
            abs(self.roll_deg) > self.lidar_max_tilt_deg
            or abs(self.pitch_deg) > self.lidar_max_tilt_deg
            or abs(self.yaw_rate_dps) > self.lidar_max_yaw_rate_dps
        ):
            self._last_unstable_ns = now_ns
            return
        if (now_ns - self._last_unstable_ns) < 150_000_000:
            return

        scan_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        # Only use scan timestamp if it's in the same epoch as our ROS clock
        if abs(scan_ns - now_ns) > 5_000_000_000:
            scan_ns = now_ns
        pose_sync, roll_rad, pitch_rad, yaw_rad = self._get_interpolated_state(scan_ns)

        now_s = now_ns * 1e-9
        self._prune_stale_cells(now_s)

        hits, min_dist, nearest_bearing = project_lidar_scan_to_enu(
            ranges=list(msg.ranges),
            angle_min=float(msg.angle_min),
            angle_increment=float(msg.angle_increment),
            pose_enu=pose_sync,
            roll_rad=roll_rad,
            pitch_rad=pitch_rad,
            yaw_rad=yaw_rad,
            lidar_mount_z_m=self.lidar_mount_z_m,
            min_range_m=self.lidar_min_range,
            max_range_m=self.lidar_max_range,
            min_z_world_m=self.lidar_min_ground_z,
        )
        self._update_reactive_safety(now_ns, pose_sync, min_dist, nearest_bearing)

        s = self.lidar_box_m
        cur_band = self._agl_to_band(agl)
        cell_hits: Dict[Tuple[int, int, int], int] = {}
        for wx, wy, wz in hits:
            b = self._agl_to_band(float(wz) - float(self.home_enu[2]))
            cell3 = (int(round(wx / s)), int(round(wy / s)), b)
            cell_hits[cell3] = cell_hits.get(cell3, 0) + 1

        confirmed = [c for c, cnt in cell_hits.items() if cnt >= self.lidar_min_hits]
        if len(confirmed) > self.lidar_max_cells_per_scan:
            if (now_ns - self._last_clutter_warn_ns) > 2_000_000_000:
                self._last_clutter_warn_ns = now_ns
                self.get_logger().warning(
                    f"Dropped dense scan: {len(confirmed)} cells > {self.lidar_max_cells_per_scan} "
                    f"(agl={agl:.2f}m, roll={self.roll_deg:.1f}, pitch={self.pitch_deg:.1f})"
                )
            return

        added_new = False
        confirmed_set = set(confirmed)
        for cell3 in confirmed:
            gx, gy, b = cell3
            if cell3 not in self._lidar_cells_3d:
                added_new = True
            self._lidar_cells_3d[cell3] = now_s
            self._lidar_cells[(gx, gy)] = now_s
            self._ray_clear_counts.pop(cell3, None)

        # Layer-local ray-clearing: neu tia LiDAR xuyen qua o cu o dung tang cur_band -> xoa bong ma
        n_rays = len(msg.ranges)
        a_min = float(msg.angle_min)
        a_inc = float(msg.angle_increment)
        if n_rays > 16 and abs(a_inc) > 1e-6:
            px, py = float(pose_sync[0]), float(pose_sync[1])
            cand_keys = set(k for k in self._lidar_cells_3d.keys() if k[2] == cur_band) | set(
                k for k in self._depth_cells_3d.keys() if k[2] == cur_band
            )
            for cell3 in cand_keys:
                if cell3 in confirmed_set:
                    continue
                gx, gy, b = cell3
                cx, cy = float(gx) * s, float(gy) * s
                dist = math.hypot(cx - px, cy - py)
                if dist < 1.2 or dist > 8.5:
                    continue
                bearing_enu = math.atan2(cy - py, cx - px)
                rel_ang = self._angle_diff_rad(bearing_enu, yaw_rad)
                r_idx = int(round((rel_ang - a_min) / a_inc))
                if 0 <= r_idx < n_rays:
                    ray_r = float(msg.ranges[r_idx])
                    passed_through = (not math.isfinite(ray_r)) or (ray_r > dist + 1.0)
                    if passed_through:
                        cnt = self._ray_clear_counts.get(cell3, 0) + 1
                        if cnt >= 4:
                            self._lidar_cells_3d.pop(cell3, None)
                            self._depth_cells_3d.pop(cell3, None)
                            self._ray_clear_counts.pop(cell3, None)
                        else:
                            self._ray_clear_counts[cell3] = cnt
                    else:
                        self._ray_clear_counts.pop(cell3, None)

        urgent = self.safety_level in ("BRAKE", "EVADE")
        cooldown = 500_000_000 if urgent else self.replan_cooldown_ns
        if (added_new or urgent) and (now_ns - self._last_replan_ns) > cooldown and self._path_blocked_by_lidar():
            self._last_replan_ns = now_ns
            try:
                self._trigger_replan(reason="LIDAR_REACTIVE_OBSTACLE" if urgent else "LIDAR_SCAN_OBSTACLE")
            except Exception as exc:
                self.get_logger().error(f"LiDAR replan exception: {exc}")

    def _start_spray_orbit(self, target_id: str, center_xyz: List[float]) -> None:
        spray_z = round(self.home_enu[2] + self.spray_agl, 3)
        extra = self._dynamic_obstacles()
        orbit_wps = self.planner.generate_spray_orbit_enu(
            center_enu=center_xyz,
            spray_z_enu=spray_z,
            half_x_m=self.orbit_half_x,
            half_y_m=self.orbit_half_y,
            corner_radius_m=self.orbit_corner_r,
            include_center_pass=self.orbit_include_center,
            start_enu=self.pose_enu,
            extra_obstacles=extra,
        )
        self.active_target_id = target_id
        self.active_target_world_xyz = list(center_xyz)
        self.route_type = "SPRAY_ORBIT"
        self.route_id = f"spray-orbit-{target_id}"
        self.status = "OK"
        self.path_valid = True
        self.replan_required = False
        self.waypoints_enu = orbit_wps
        self._last_goal_enu = list(orbit_wps[-1])
        self.current_idx = 0
        self.spray_orbit_total_wps = len(orbit_wps)
        self.spray_orbit_completed_wps = 0
        self.spray_orbit_complete = False
        self.outbound_distance_m = polyline_length_m([self.pose_enu] + orbit_wps)
        self.return_distance_m = round(math.hypot(orbit_wps[-1][0] - self.home_enu[0], orbit_wps[-1][1] - self.home_enu[1]), 3)
        self.get_logger().info(
            f"Generated SPRAY_ORBIT for {target_id} around {[round(v, 2) for v in center_xyz]}: "
            f"{len(orbit_wps)} waypoints at z={spray_z:.2f}m (AGL={self.spray_agl:.2f}m)."
        )

    def _trigger_replan(self, reason: str = "REPLAN_REQUEST") -> None:
        if self.route_type == "SPRAY_ORBIT" and self.waypoints_enu and self.current_idx < len(self.waypoints_enu):
            # Replan only the blocked leg to the next remaining orbit waypoint while preserving the rest of the orbit
            next_orbit_wp = list(self.waypoints_enu[self.current_idx])
            tail_orbit = list(self.waypoints_enu[self.current_idx + 1:])
            extra = self._dynamic_obstacles()
            detour, _ = self.planner.plan_leg_enu(
                self.pose_enu,
                next_orbit_wp,
                round(self.home_enu[2] + self.spray_agl, 3),
                extra_obstacles=extra,
                prefer_escape_bearing_rad=(
                    (self.nearest_obstacle_bearing_enu_rad + math.pi)
                    if self.nearest_obstacle_bearing_enu_rad is not None
                    else None
                ),
            )
            if detour:
                self.replan_count += 1
                self.waypoints_enu = detour + tail_orbit
                self.current_idx = 0
                self.status = "OK"
                self.path_valid = True
                self.replan_required = False
                self.get_logger().info(f"Replan SPRAY_ORBIT ({reason}) #{self.replan_count}: {len(self.waypoints_enu)} wps left.")
                return

        if self.mode == "coverage" and self.waypoints_enu and self.current_idx < len(self.waypoints_enu) - 1:
            s_box = self.lidar_box_m
            agl_now = float(self.pose_enu[2]) - float(self.home_enu[2])
            block_r = self.lidar_safety_margin + (0.35 * s_box)
            check_cells = self._cells_for_band(self._agl_to_band(agl_now), include_depth=(agl_now < 9.0))

            def _wp_clear(wp: List[float]) -> bool:
                for (gx, gy) in check_cells.keys():
                    if math.hypot(float(wp[0]) - float(gx) * s_box, float(wp[1]) - float(gy) * s_box) < block_r:
                        return False
                return True

            target_idx = self.current_idx
            max_skip = min(len(self.waypoints_enu) - 1, self.current_idx + 3)
            while target_idx < max_skip and not _wp_clear(self.waypoints_enu[target_idx]):
                target_idx += 1

            rejoin_wp = list(self.waypoints_enu[target_idx])
            tail_wps = list(self.waypoints_enu[target_idx + 1:])
            seg_z = round(float(rejoin_wp[2]), 3)
            plan_obs = self._dynamic_obstacles(include_depth=(agl_now < 9.0))
            detour, _ = self.planner.plan_leg_enu(
                self.pose_enu,
                rejoin_wp,
                seg_z,
                extra_obstacles=plan_obs,
                allow_start_escape=True,
                prefer_escape_bearing_rad=(
                    (self.nearest_obstacle_bearing_enu_rad + math.pi)
                    if self.nearest_obstacle_bearing_enu_rad is not None
                    else None
                ),
            )
            if detour:
                self.replan_count += 1
                self.waypoints_enu = detour + tail_wps
                self.current_idx = 0
                self.status = "OK"
                self.path_valid = True
                self.replan_required = False
                self.get_logger().info(
                    f"Local coverage detour ({reason}) #{self.replan_count}: "
                    f"rejoin_idx={target_idx}, detour={len(detour)} wps, tail={len(tail_wps)} wps preserved."
                )
                return

        if self.waypoints_enu and self.current_idx < len(self.waypoints_enu):
            goal = list(self.waypoints_enu[-1])
            self._last_goal_enu = list(goal)
        elif self._last_goal_enu is not None and self.mode != "no_path":
            goal = list(self._last_goal_enu)
        else:
            return

        self.replan_count += 1
        extra = self._dynamic_obstacles()
        cruise_z = round(self.home_enu[2] + self.cruise_agl, 3)
        escape_bearing = (
            (self.nearest_obstacle_bearing_enu_rad + math.pi)
            if self.nearest_obstacle_bearing_enu_rad is not None
            else None
        )
        leg, bench = self.planner.plan_leg_enu(
            self.pose_enu,
            goal,
            cruise_z,
            extra_obstacles=extra,
            allow_start_escape=(self.mode != "no_path"),
            prefer_escape_bearing_rad=escape_bearing,
        )

        # Tiered NO_PATH recovery: widen ROI and/or relax aged LiDAR cells if not in no_path test mode
        if leg is None and self.mode != "no_path":
            self.no_path_recovery_attempts += 1
            wide_bounds = self.planner._dynamic_bounds([self.pose_enu, goal, self.home_enu], pad_m=35.0)
            leg, bench = self.planner.plan_leg_enu(
                self.pose_enu,
                goal,
                cruise_z,
                bounds_xy=wide_bounds,
                extra_obstacles=extra,
                allow_start_escape=True,
                prefer_escape_bearing_rad=escape_bearing,
            )
            if leg is None and self.no_path_recovery_attempts >= 2:
                now_s = self.get_clock().now().nanoseconds * 1e-9
                self._prune_stale_cells(now_s, max_age_s=8.0)
                extra = self._dynamic_obstacles()
                leg, bench = self.planner.plan_leg_enu(
                    self.pose_enu,
                    goal,
                    cruise_z,
                    bounds_xy=wide_bounds,
                    extra_obstacles=extra,
                    allow_start_escape=True,
                    prefer_escape_bearing_rad=escape_bearing,
                    dynamic_margin_override=max(1.5, self.lidar_safety_margin - 0.6),
                )

        bbox = self._obs_bbox_str()
        if leg is None:
            self.status = "NO_PATH"
            self.path_valid = False
            self.replan_required = True
            self.waypoints_enu = []
            self.outbound_distance_m = None
            self.return_distance_m = None
            self.get_logger().warning(
                f"Replan ({reason}) #{self.replan_count} -> NO_PATH "
                f"(cells={len(extra)}, {bbox}, pose={[round(v, 2) for v in self.pose_enu]})."
            )
        else:
            self.no_path_recovery_attempts = 0
            self.status = "OK"
            self.path_valid = True
            self.replan_required = False
            self.waypoints_enu = leg
            self.current_idx = 0
            self.outbound_distance_m = polyline_length_m([self.pose_enu] + leg)
            self.return_distance_m = round(math.hypot(leg[-1][0] - self.home_enu[0], leg[-1][1] - self.home_enu[1]), 3)
            self.get_logger().info(
                f"Replan ({reason}) #{self.replan_count} succeeded: {len(leg)} waypoints "
                f"(cells={len(extra)}, {bbox}, pose={[round(v, 2) for v in self.pose_enu]}, "
                f"yaw={math.degrees(self.yaw_rad):.1f}deg, roll={self.roll_deg:.1f}, pitch={self.pitch_deg:.1f}, "
                f"escaped={bench.get('escaped_start', False)})."
            )

    def _load_initial_route(self) -> None:
        if self.mode == "approach":
            msg, _ = self.planner.generate_approach_case(
                self.fixture_json,
                start_enu=self.pose_enu,
                home_enu=self.home_enu,
                spray_agl_m=self.spray_agl,
                cruise_agl_m=self.cruise_agl,
            )
            self.active_target_id = msg.get("target_id")
            self.active_target_world_xyz = msg.get("target_world_xyz_m")
        elif self.mode == "no_path":
            msg, _ = self.planner.generate_no_path_case()
        elif self.mode == "detour":
            det = self.planner.scenarios["detour"]
            self.home_enu = list(self.planner.scenarios["homes"][det["home"]])
            self.pose_enu = list(self.home_enu)
            leg, _ = self.planner.plan_leg_enu(
                det["start_world_xyz"], det["goal_world_xyz"], self.home_enu[2] + self.cruise_agl
            )
            leg = leg or list(det["reference_world_waypoints"])
            msg = {
                "route_id": "east-detour-01",
                "status": "OK",
                "path_valid": True,
                "replan_required": False,
                "waypoints_world_enu_m": leg,
                "outbound_distance_m": polyline_length_m([self.home_enu] + leg),
                "return_distance_m": round(math.hypot(leg[-1][0] - self.home_enu[0], leg[-1][1] - self.home_enu[1]), 3),
            }
        else:
            # Phase 1 Scout: compact 40m x 40m demo garden [-25,15] x [-35,5] at 6.8m AGL (~9.4m camera swath)
            scout_agl = 11.8
            home_enu = list(self.planner.scenarios["homes"]["main_pad"])
            self.home_enu = list(home_enu)
            self.pose_enu = list(home_enu)
            self.optimal_route_enu = []
            scout_z = round(home_enu[2] + scout_agl, 3)
            lanes_x = [-21.1, -10.55, 0.0, 10.55, 21.1]
            raw_wps = []
            for idx, lx in enumerate(lanes_x):
                y0, y1 = (-45.5, 5.5) if idx % 2 == 0 else (5.5, -45.5)
                raw_wps.append([lx, y0, scout_z])
                raw_wps.append([lx, y1, scout_z])
            bounds_xy = [-38.0, 38.0, -64.0, 18.0]
            full_wps = []
            cursor = [home_enu[0], home_enu[1], scout_z]
            for goal in raw_wps:
                leg, _ = self.planner.plan_leg_enu(cursor, goal, scout_z, bounds_xy=bounds_xy)
                if leg:
                    full_wps.extend(leg)
                    cursor = list(leg[-1])
                else:
                    full_wps.append(goal)
                    cursor = list(goal)
            msg = {
                "route_id": "scout-40m-01",
                "status": "OK",
                "path_valid": True,
                "replan_required": False,
                "waypoints_world_enu_m": full_wps,
                "outbound_distance_m": polyline_length_m([home_enu] + full_wps),
                "return_distance_m": round(math.hypot(full_wps[-1][0] - home_enu[0], full_wps[-1][1] - home_enu[1]), 3),
            }
            self.get_logger().info(f"Generated Phase-1 SCOUT_40M route: {len(full_wps)} wps at AGL={scout_agl}m.")

        self.route_type = "TRANSIT"
        self.route_id = msg["route_id"]
        self.status = msg["status"]
        self.path_valid = msg["path_valid"]
        self.replan_required = msg["replan_required"]
        self.waypoints_enu = list(msg["waypoints_world_enu_m"])
        self.current_idx = 0
        self.outbound_distance_m = msg["outbound_distance_m"]
        self.return_distance_m = msg["return_distance_m"]

    def _on_drone_status(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            now_ns = self.get_clock().now().nanoseconds
            if isinstance(data.get("mission_id"), str) and data["mission_id"].strip():
                self.mission_id = data["mission_id"].strip()
            self.gps_valid = bool(data.get("position_valid", True))
            if isinstance(data.get("home_world_enu_m"), list) and len(data["home_world_enu_m"]) >= 3:
                self.home_enu = [float(v) for v in data["home_world_enu_m"][:3]]
            if isinstance(data.get("roll_deg"), (int, float)):
                self.roll_deg = float(data["roll_deg"])
            if isinstance(data.get("pitch_deg"), (int, float)):
                self.pitch_deg = float(data["pitch_deg"])
            if isinstance(data.get("yaw_rate_dps"), (int, float)):
                self.yaw_rate_dps = float(data["yaw_rate_dps"])
            if isinstance(data.get("yaw_rad"), (int, float)):
                new_yaw = float(data["yaw_rad"])
                if not isinstance(data.get("yaw_rate_dps"), (int, float)):
                    if self._last_att_ns > 0 and now_ns > self._last_att_ns:
                        dt = (now_ns - self._last_att_ns) * 1e-9
                        if 0.01 < dt < 2.0:
                            self.yaw_rate_dps = math.degrees(self._angle_diff_rad(new_yaw, self._last_att_yaw_rad)) / dt
                self.yaw_rad = new_yaw
                self._last_att_yaw_rad = new_yaw
                self._last_att_ns = now_ns
                self._has_attitude = True
            elif isinstance(data.get("yaw_deg"), (int, float)):
                self.yaw_rad = math.radians(float(data["yaw_deg"]))
                self._has_attitude = True
            if isinstance(data.get("pose_world_enu"), list) and len(data["pose_world_enu"]) >= 3:
                new_pose = [float(v) for v in data["pose_world_enu"][:3]]
                if not self._has_attitude:
                    dx = new_pose[0] - self._last_move_pose[0]
                    dy = new_pose[1] - self._last_move_pose[1]
                    if math.hypot(dx, dy) > 0.25:
                        self.yaw_rad = math.atan2(dy, dx)
                        self._last_move_pose = list(new_pose)
                self.pose_enu = new_pose
                stamp_ns = int(data.get("stamp_ns", now_ns))
                if abs(stamp_ns - now_ns) > 5_000_000_000:
                    stamp_ns = now_ns
                self._state_history.append((
                    stamp_ns,
                    list(new_pose),
                    math.radians(self.roll_deg),
                    -math.radians(self.pitch_deg),
                    self.yaw_rad,
                ))
                self._update_progress()
        except Exception:
            pass

    def _update_progress(self) -> None:
        if self.status != "OK" or not self.waypoints_enu or self.current_idx >= len(self.waypoints_enu):
            return
        active_wp = self.waypoints_enu[self.current_idx]
        dist = math.hypot(self.pose_enu[0] - active_wp[0], self.pose_enu[1] - active_wp[1])
        if self.route_type == "SPRAY_ORBIT":
            r_thresh = self.spray_reach_radius
        elif self.mode == "coverage":
            r_thresh = max(self.reach_radius, 2.4)
        else:
            r_thresh = self.reach_radius
        if dist <= r_thresh:
            self.get_logger().info(
                f"[{self.route_type}] Waypoint {self.current_idx + 1}/{len(self.waypoints_enu)} reached (err={dist:.2f}m)."
            )
            self.current_idx += 1
            self.waypoint_reached_flag = True
            if self.route_type == "SPRAY_ORBIT":
                self.spray_orbit_completed_wps = min(self.spray_orbit_total_wps, self.spray_orbit_completed_wps + 1)
                if self.current_idx >= len(self.waypoints_enu):
                    self.spray_orbit_complete = True
                    self.get_logger().info(
                        f"SPRAY_ORBIT_ROUTE_COMPLETE=1 target_id={self.active_target_id} "
                        f"wps={self.spray_orbit_completed_wps}/{self.spray_orbit_total_wps}"
                    )
        else:
            self.waypoint_reached_flag = False

    def _on_perception_targets(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            # Ingest downward D435i depth obstacles (trees + buffalos/low obstacles) in ALL modes
            tall_obs = data.get("tall_obstacles_xyz") or data.get("tall_obstacles_xy") or []
            if tall_obs:
                now_s = self.get_clock().now().nanoseconds * 1e-9
                cell_s = max(0.2, float(self.lidar_box_m))
                hx, hy = float(self.home_enu[0]), float(self.home_enu[1])
                for pt in tall_obs:
                    if not isinstance(pt, (list, tuple)) or len(pt) < 2:
                        continue
                    ox, oy = float(pt[0]), float(pt[1])
                    oz = float(pt[2]) if len(pt) >= 3 else 4.5
                    if ox < -27.0 or ox > 27.0 or oy < -47.0 or oy > 7.0:
                        continue
                    if math.hypot(ox - hx, oy - hy) < 10.0:
                        continue
                    gx, gy = int(round(ox / cell_s)), int(round(oy / cell_s))
                    self._depth_cells[(gx, gy)] = now_s
                    # oz tinh theo mat dat (ground_z=0), quy ve AGL so voi home_enu[2]
                    oz_agl = max(0.5, oz - float(self.home_enu[2]))
                    b_top = self._agl_to_band(oz_agl)
                    # Chi danh dau dung lop be mat tren (va -1m cho do day tan) -> KHONG do bong xuong duoi tan
                    self._depth_cells_3d[(gx, gy, b_top)] = now_s
                    if oz >= 3.2 and b_top >= 4:
                        self._depth_cells_3d[(gx, gy, b_top - 1)] = now_s

            # Never hijack an active spray orbit or full-field coverage route
            if self.route_type == "SPRAY_ORBIT" and not self.spray_orbit_complete:
                return
            if self.mode == "coverage":
                return
            if data.get("mission_id") and data["mission_id"] != self.mission_id:
                return
            targets = [t for t in (data.get("targets") or []) if float(t.get("confidence", 0.0)) >= 0.70]
            if not targets:
                return
            best = max(targets, key=lambda t: float(t.get("confidence", 0.0)))
            tid = str(best.get("target_id", ""))
            txyz = best.get("world_xyz_m")
            if tid and tid != self.active_target_id and isinstance(txyz, list) and len(txyz) >= 3:
                # Avoid re-routing if already heading to essentially the same plot (< 4.5m away)
                if self.active_target_world_xyz is not None:
                    if math.hypot(float(txyz[0]) - self.active_target_world_xyz[0], float(txyz[1]) - self.active_target_world_xyz[1]) < 4.5:
                        return
                goal_enu = [float(txyz[0]), float(txyz[1]), round(self.home_enu[2] + self.spray_agl, 3)]
                cruise_z = round(self.home_enu[2] + self.cruise_agl, 3)
                leg, _ = self.planner.plan_leg_enu(
                    self.pose_enu, goal_enu, cruise_z, extra_obstacles=self._dynamic_obstacles()
                )
                if leg:
                    self.active_target_id = tid
                    self.active_target_world_xyz = [float(txyz[0]), float(txyz[1]), float(txyz[2])]
                    self.route_type = "TRANSIT"
                    self.route_id = f"approach-{tid}"
                    self.status = "OK"
                    self.path_valid = True
                    self.replan_required = False
                    self.waypoints_enu = leg
                    self._last_goal_enu = list(leg[-1])
                    self.current_idx = 0
                    self.outbound_distance_m = polyline_length_m([self.pose_enu] + leg)
                    self.return_distance_m = round(math.hypot(leg[-1][0] - self.home_enu[0], leg[-1][1] - self.home_enu[1]), 3)
                    self.get_logger().info(f"Planned dynamic approach route to {tid} ({len(leg)} waypoints).")
        except Exception as exc:
            self.get_logger().error(f"Error processing /perception/targets: {exc}")

    def _on_replan_request(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            if data.get("mission_id") and data["mission_id"] != self.mission_id:
                return
            req_type = str(data.get("request_type", "REPLAN")).upper()
            if req_type == "PREVIEW_SPRAY_TOUR":
                targets_list = data.get("targets") or []
                cruise_z = round(self.home_enu[2] + 4.5, 3)
                cursor = [float(self.home_enu[0]), float(self.home_enu[1]), cruise_z]
                tour: List[List[float]] = [list(cursor)]
                dyn_obs = self._dynamic_obstacles(target_agl_m=4.5)
                for t in targets_list:
                    txyz = t.get("world_xyz_m")
                    if not isinstance(txyz, list) or len(txyz) < 2:
                        continue
                    goal = [float(txyz[0]), float(txyz[1]), cruise_z]
                    leg, _ = self.planner.plan_leg_enu(cursor, goal, cruise_z, extra_obstacles=dyn_obs)
                    leg = leg or [goal]
                    tour.extend(leg)
                    cursor = list(leg[-1])
                ret_goal = [float(self.home_enu[0]), float(self.home_enu[1]), cruise_z]
                ret_leg, _ = self.planner.plan_leg_enu(cursor, ret_goal, cruise_z, extra_obstacles=dyn_obs)
                tour.extend(ret_leg or [ret_goal])
                self.optimal_route_enu = [[round(p[0], 2), round(p[1], 2)] for p in tour]
                self.get_logger().info(
                    f"Computed FULL OPTIMAL TSP+A* TOUR: {len(self.optimal_route_enu)} pts avoiding {len(self._lidar_cells)} cells."
                )
                return
            if req_type == "PLAN_SPRAY_TARGET":
                tid = str(data.get("target_id") or "spray-target")
                txyz = data.get("target_world_xyz_m")
                if isinstance(txyz, list) and len(txyz) >= 2:
                    cruise_z = round(self.home_enu[2] + 4.5, 3)
                    goal = [float(txyz[0]), float(txyz[1]), cruise_z]
                    leg, _ = self.planner.plan_leg_enu(
                        self.pose_enu, goal, cruise_z, extra_obstacles=self._dynamic_obstacles(target_agl_m=4.5)
                    )
                    leg = leg or [goal]
                    self.waypoints_enu = leg
                    self.current_idx = 0
                    self.active_target_id = tid
                    self.active_target_world_xyz = [float(txyz[0]), float(txyz[1]), 0.0]
                    self.route_type = "SPRAY_TRANSIT"
                    self.route_id = f"opt-spray-{tid}"
                    self.status = "OK"
                    self.path_valid = True
                    self.replan_required = False
                    self.get_logger().info(
                        f"Planned optimal A* Phase-2 route to {tid} ({len(leg)} wps, "
                        f"mapped_obstacles={len(self._lidar_cells)} cells)."
                    )
                return
            if req_type == "FAST_RESUME":
                resume_xyz = data.get("resume_point_enu")
                if isinstance(resume_xyz, list) and len(resume_xyz) >= 2:
                    cruise_z = round(self.home_enu[2] + self.cruise_agl, 3)
                    goal = [float(resume_xyz[0]), float(resume_xyz[1]), cruise_z]
                    leg, _ = self.planner.plan_leg_enu(
                        self.pose_enu, goal, cruise_z, extra_obstacles=self._dynamic_obstacles()
                    )
                    leg = leg or [goal]
                    remaining = self.waypoints_enu[self.current_idx:] if self.waypoints_enu else []
                    self.waypoints_enu = leg + remaining
                    self.current_idx = 0
                    self.route_type = "FAST_RESUME"
                    self.status = "OK"
                    self.path_valid = True
                    self.replan_required = False
                    self.get_logger().info(
                        f"Planned FAST_RESUME ({len(leg)} wps) to {[round(v, 1) for v in goal]}, "
                        f"preserving {len(remaining)} coverage wps."
                    )
                return
            if req_type == "SPRAY_ORBIT":
                tid = str(data.get("target_id") or self.active_target_id or "spray-target")
                txyz = data.get("target_world_xyz_m") or self.active_target_world_xyz or self.pose_enu
                if isinstance(txyz, list) and len(txyz) >= 2:
                    center = [float(txyz[0]), float(txyz[1]), float(txyz[2]) if len(txyz) >= 3 else 0.0]
                    if self.route_type != "SPRAY_ORBIT" or self.active_target_id != tid or self.spray_orbit_complete:
                        self._start_spray_orbit(tid, center)
                return
            self._trigger_replan(reason=req_type)
        except Exception as exc:
            self.get_logger().error(f"Replan request failed: {exc}")

    def _publish_status(self) -> None:
        now_ns = self.get_clock().now().nanoseconds
        if (
            self.status == "NO_PATH"
            and self.mode != "no_path"
            and self._last_goal_enu is not None
            and (now_ns - self._last_replan_ns) > 2_000_000_000
        ):
            self._last_replan_ns = now_ns
            try:
                self._trigger_replan(reason="NO_PATH_RECOVERY")
            except Exception as exc:
                self.get_logger().error(f"Recovery replan error: {exc}")

        remaining = self.waypoints_enu[self.current_idx:] if self.status == "OK" else []
        if self.status == "NO_PATH":
            next_wp = None
            out_d = None
            ret_d = None
        elif remaining:
            next_wp = enu_to_ned_offset(remaining[0], self.home_enu)
            out_d = polyline_length_m([self.pose_enu] + remaining)
            ret_d = round(math.hypot(remaining[-1][0] - self.home_enu[0], remaining[-1][1] - self.home_enu[1]), 3)
        else:
            next_wp = None
            out_d = 0.0
            ret_d = round(math.hypot(self.pose_enu[0] - self.home_enu[0], self.pose_enu[1] - self.home_enu[1]), 3)

        payload: Dict[str, Any] = {
            "schema_version": 1,
            "mission_id": self.mission_id,
            "stamp_ns": now_ns,
            "route_id": self.route_id,
            "route_type": self.route_type,
            "nav_mode": self.mode,
            "coverage_percent": round(100.0 * min(self.current_idx, len(self.waypoints_enu)) / max(1, len(self.waypoints_enu)), 1),
            "mapped_obstacles_xy": [[round(float(o["east_m"]), 1), round(float(o["north_m"]), 1)] for o in self._dynamic_obstacles(all_bands=True) if "east_m" in o and "north_m" in o][:160],
            "mapped_obstacles_by_band": self._mapped_obstacles_by_band(),
            "optimal_route_enu": getattr(self, "optimal_route_enu", []),
            "farm_demo_bounds_xy": [-25.0, 25.0, -45.0, 5.0],
            "status": self.status,
            "gps_valid": self.gps_valid,
            "path_valid": self.path_valid if self.status == "OK" else False,
            "replan_required": self.replan_required,
            "waypoint_reached": self.waypoint_reached_flag,
            "waypoints_world_enu_m": remaining,
            "next_waypoint": next_wp,
            "outbound_distance_m": out_d,
            "return_distance_m": ret_d,
            "lidar_obstacle_cells": len(self._lidar_cells),
            "safety_level": self.safety_level,
            "min_obstacle_dist_m": round(self.min_obstacle_dist_m, 3) if self.min_obstacle_dist_m is not None else None,
            "recommended_speed_mps": round(self.recommended_speed_mps, 2),
            "spray_orbit_total_wps": self.spray_orbit_total_wps,
            "spray_orbit_completed_wps": self.spray_orbit_completed_wps,
            "spray_orbit_complete": self.spray_orbit_complete,
        }
        if self.active_target_id:
            payload["target_id"] = self.active_target_id
        if self.active_target_world_xyz:
            payload["target_world_xyz_m"] = self.active_target_world_xyz

        out = String()
        out.data = json.dumps(payload, ensure_ascii=False)
        self.nav_pub.publish(out)
        self.waypoint_reached_flag = False


def main(args=None):
    rclpy.init(args=args)
    node = NavigationNode()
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
