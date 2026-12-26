"""Full S02 v2 ROS 2 <-> PX4 SITL Flight Adapter (Module B - Phong).

Upgrades:
  - 20 Hz telemetry & attitude/rate publishing (/drone/status) synchronized with 20 Hz /scan.
  - Smooth Lookahead / Carrot-Point controller on top of PX4 native goto_location (no stop-and-go
    waypoint jerking, dynamic speed caps, yaw-continuity without sudden North snaps).
  - Direct sub-50ms reactive safety braking from /navigation/safety.
  - Post-impact / severe-tilt anomaly detection & recovery state machine
    (STABILIZING -> RETREATING -> REPLAN_REQUESTED -> NORMAL).
  - Continuous SPRAY_ACTIVE=1 perimeter orbit execution.
"""

import argparse
import asyncio
import json
import math
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

try:
    import rclpy
    from mavsdk_grpc import System
    from rclpy.executors import SingleThreadedExecutor
    from std_msgs.msg import String
except ImportError:  # Allow offline unit tests to import pure helpers without ROS2/MAVSDK
    rclpy = None
    System = Any
    SingleThreadedExecutor = Any
    String = Any

SCENARIOS_DEFAULT = Path.home() / "drone-sim/simulation/farm_5ha_project/config/scenarios.json"
EARTH_RADIUS_M = 6378137.0


def ned_offset_to_gps(
    home_lat: float, home_lon: float, home_abs_alt: float, north_m: float, east_m: float, down_m: float
) -> Tuple[float, float, float]:
    lat = home_lat + math.degrees(north_m / EARTH_RADIUS_M)
    lon = home_lon + math.degrees(east_m / (EARTH_RADIUS_M * math.cos(math.radians(home_lat))))
    abs_alt = home_abs_alt - down_m
    return lat, lon, abs_alt


def gps_to_world_enu(
    lat: float, lon: float, rel_alt: float, home_lat: float, home_lon: float, home_enu: list
) -> list:
    dn = math.radians(lat - home_lat) * EARTH_RADIUS_M
    de = math.radians(lon - home_lon) * EARTH_RADIUS_M * math.cos(math.radians(home_lat))
    return [
        round(float(home_enu[0]) + de, 3),
        round(float(home_enu[1]) + dn, 3),
        round(float(home_enu[2]) + float(rel_alt), 3),
    ]


def select_segment_corner_enu(
    pose_enu: List[float],
    waypoints_enu: List[List[float]],
    turn_deg_thresh: float = 18.0,
    max_dist_m: float = 62.0,
) -> Optional[List[float]]:
    """Return the corner/end waypoint of the current straight leg.
    Prevents PX4 goto_location() stop-and-go surging from short sliding carrots,
    while never skipping past an unreached turn vertex."""
    if not waypoints_enu:
        return None
    if len(waypoints_enu) == 1:
        return list(waypoints_enu[0])
    p0 = pose_enu
    w0 = waypoints_enu[0]
    w1 = waypoints_enu[1]
    ax0 = float(w1[0]) - float(w0[0])
    ay0 = float(w1[1]) - float(w0[1])
    n0 = math.hypot(ax0, ay0)
    if n0 < 1e-3:
        return list(w0)
    # If drone is still off-line entering a turn vertex, go straight to w0 first
    ex0 = float(w0[0]) - float(p0[0])
    ey0 = float(w0[1]) - float(p0[1])
    ne0 = math.hypot(ex0, ey0)
    if ne0 > 1.0:
        entry_cos = (ex0 * ax0 + ey0 * ay0) / (ne0 * n0)
        if entry_cos < math.cos(math.radians(25.0)):
            return list(w0)

    z0 = float(w0[2])
    best = list(w1)
    cos_thresh = math.cos(math.radians(turn_deg_thresh))
    for j in range(2, len(waypoints_enu)):
        prev = waypoints_enu[j - 1]
        cur = waypoints_enu[j]
        if abs(float(cur[2]) - z0) > 0.8:
            break
        vx = float(cur[0]) - float(prev[0])
        vy = float(cur[1]) - float(prev[1])
        nv = math.hypot(vx, vy)
        if nv < 1e-3:
            best = list(cur)
            continue
        dot = (ax0 * vx + ay0 * vy) / (n0 * nv)
        dist = math.hypot(float(cur[0]) - float(p0[0]), float(cur[1]) - float(p0[1]))
        if dot >= cos_thresh and dist <= max_dist_m:
            best = list(cur)
        else:
            break
    return best


def compute_carrot_point_enu(
    pose_enu: List[float],
    waypoints_enu: List[List[float]],
    lookahead_m: float = 3.8,
) -> Optional[List[float]]:
    """Compute a sliding lookahead (carrot) point without cutting sharp corners."""
    if not waypoints_enu:
        return None
    ax, ay, az = float(pose_enu[0]), float(pose_enu[1]), float(pose_enu[2])
    bx, by, bz = float(waypoints_enu[0][0]), float(waypoints_enu[0][1]), float(waypoints_enu[0][2])
    seg0 = math.hypot(bx - ax, by - ay)
    remaining = max(0.5, float(lookahead_m))
    if seg0 >= remaining:
        t = remaining / max(seg0, 1e-6)
        return [round(ax + t * (bx - ax), 3), round(ay + t * (by - ay), 3), round(bz, 3)]
    # Prevent corner-cutting deadlock: fly directly to corner waypoint if turn is sharp
    if len(waypoints_enu) >= 2 and seg0 > 0.2:
        cx, cy = float(waypoints_enu[1][0]), float(waypoints_enu[1][1])
        seg1 = math.hypot(cx - bx, cy - by)
        if seg1 > 0.2:
            dot = ((bx - ax) * (cx - bx) + (by - ay) * (cy - by)) / (seg0 * seg1)
            if dot < 0.75:
                return [round(bx, 3), round(by, 3), round(bz, 3)]
    pts = [list(pose_enu)] + [list(w) for w in waypoints_enu]
    for i in range(len(pts) - 1):
        px, py = float(pts[i][0]), float(pts[i][1])
        qx, qy, qz = float(pts[i + 1][0]), float(pts[i + 1][1]), float(pts[i + 1][2])
        slen = math.hypot(qx - px, qy - py)
        if slen < 1e-6:
            continue
        if slen >= remaining:
            t = remaining / slen
            return [round(px + t * (qx - px), 3), round(py + t * (qy - py), 3), round(qz, 3)]
        remaining -= slen
    last = waypoints_enu[-1]
    return [round(float(last[0]), 3), round(float(last[1]), 3), round(float(last[2]), 3)]


class ImpactRecoveryController:
    """Pure state-machine for impact/tilt anomaly detection and post-impact recovery."""

    def __init__(
        self,
        max_tilt_deg: float = 28.0,
        max_rate_dps: float = 140.0,
        safe_tilt_deg: float = 8.0,
        stabilize_hold_s: float = 1.0,
        stabilize_timeout_s: float = 4.0,
        retreat_dist_m: float = 2.0,
        retreat_timeout_s: float = 3.0,
        replan_wait_s: float = 1.0,
    ):
        self.max_tilt_deg = float(max_tilt_deg)
        self.max_rate_dps = float(max_rate_dps)
        self.safe_tilt_deg = float(safe_tilt_deg)
        self.stabilize_hold_s = float(stabilize_hold_s)
        self.stabilize_timeout_s = float(stabilize_timeout_s)
        self.retreat_dist_m = float(retreat_dist_m)
        self.retreat_timeout_s = float(retreat_timeout_s)
        self.replan_wait_s = float(replan_wait_s)

        self.state: str = "NORMAL"
        self.impact_detected: bool = False
        self.state_entered_s: float = 0.0
        self.stable_since_s: Optional[float] = None
        self.retreat_target_enu: Optional[List[float]] = None

    def update(
        self,
        now_s: float,
        in_air: bool,
        rel_alt_m: float,
        roll_deg: float,
        pitch_deg: float,
        roll_rate_dps: float,
        pitch_rate_dps: float,
        pose_enu: List[float],
        home_enu: List[float],
        nearest_obs_bearing_rad: Optional[float],
        last_heading_enu_rad: float = 0.0,
    ) -> Tuple[str, Optional[List[float]]]:
        """Advance recovery state machine; returns (state, optional_retreat_target_enu)."""
        if not in_air or rel_alt_m < 1.2:
            if self.state != "NORMAL":
                self.state = "NORMAL"
                self.impact_detected = False
                self.retreat_target_enu = None
            return self.state, None

        severe = (
            abs(roll_deg) > self.max_tilt_deg
            or abs(pitch_deg) > self.max_tilt_deg
            or abs(roll_rate_dps) > self.max_rate_dps
            or abs(pitch_rate_dps) > self.max_rate_dps
        )

        if self.state == "NORMAL":
            if severe:
                self.state = "STABILIZING"
                self.impact_detected = True
                self.state_entered_s = now_s
                self.stable_since_s = None
                self.retreat_target_enu = None
            return self.state, None

        if self.state == "STABILIZING":
            is_calm = (
                abs(roll_deg) < self.safe_tilt_deg
                and abs(pitch_deg) < self.safe_tilt_deg
                and abs(roll_rate_dps) < 25.0
                and abs(pitch_rate_dps) < 25.0
            )
            if is_calm:
                if self.stable_since_s is None:
                    self.stable_since_s = now_s
            else:
                self.stable_since_s = None

            req_hold = max(float(self.stabilize_hold_s), 1.2)
            held_ok = self.stable_since_s is not None and (now_s - self.stable_since_s) >= req_hold
            timed_out = (now_s - self.state_entered_s) >= max(float(self.stabilize_timeout_s), 4.0)
            if held_ok or timed_out:
                escape_ang = (
                    (nearest_obs_bearing_rad + math.pi)
                    if nearest_obs_bearing_rad is not None
                    else (last_heading_enu_rad + math.pi)
                )
                retreat_d = max(float(self.retreat_dist_m), 3.2)
                # Climb +1.6m during retreat to clear tree canopy edges and prevent getting wedged
                safe_z = min(
                    float(home_enu[2]) + 15.8,
                    max(float(pose_enu[2]) + 1.6, float(home_enu[2]) + 4.5),
                )
                self.retreat_target_enu = [
                    round(float(pose_enu[0]) + retreat_d * math.cos(escape_ang), 3),
                    round(float(pose_enu[1]) + retreat_d * math.sin(escape_ang), 3),
                    round(safe_z, 3),
                ]
                self.state = "RETREATING"
                self.state_entered_s = now_s
            return self.state, self.retreat_target_enu

        if self.state == "RETREATING":
            if severe and (now_s - self.state_entered_s) >= 0.4:
                # Secondary bump while retreating -> halt & re-stabilize immediately
                self.state = "STABILIZING"
                self.state_entered_s = now_s
                self.stable_since_s = None
                self.retreat_target_enu = None
                return self.state, None
            reached = False
            if self.retreat_target_enu is not None:
                d = math.hypot(
                    float(pose_enu[0]) - self.retreat_target_enu[0],
                    float(pose_enu[1]) - self.retreat_target_enu[1],
                )
                reached = d <= 0.85
            if reached or (now_s - self.state_entered_s) >= max(float(self.retreat_timeout_s), 5.0):
                self.state = "REPLAN_REQUESTED"
                self.state_entered_s = now_s
                self.retreat_target_enu = None
            return self.state, self.retreat_target_enu

        if self.state == "REPLAN_REQUESTED":
            if (now_s - self.state_entered_s) >= self.replan_wait_s:
                self.state = "NORMAL"
                self.impact_detected = False
            return self.state, None

        return self.state, None


class S02FlightAdapter:
    def __init__(self, args: argparse.Namespace):
        self.args = args
        scenarios = json.loads(Path(args.scenarios).read_text(encoding="utf-8"))
        pad_key = "east_pad" if args.pad == "east" else "main_pad"
        self.home_enu = list(scenarios["homes"][pad_key])
        self.mission_id = args.mission_id

        self.context = rclpy.Context()
        rclpy.init(context=self.context)
        self.node = rclpy.create_node("phong_s02_flight_adapter", context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)

        self.drone_pub = self.node.create_publisher(String, "/drone/status", 20)
        self.motion_pub = self.node.create_publisher(String, "/motion/status", 10)
        self.env_pub = self.node.create_publisher(String, "/environment/status", 10)
        self.node.create_subscription(String, "/decision/command", self._on_command, 10)
        self.node.create_subscription(String, "/navigation/status", self._on_nav_status, 10)
        self.node.create_subscription(String, "/navigation/safety", self._on_nav_safety, 20)
        self.node.create_subscription(String, "/sim/fault_inject", self._on_fault_inject, 10)

        self.connected = False
        self.position_valid = False
        self.failsafe_active = False
        self.in_air = False
        self.armed = False
        self.flight_mode = "UNKNOWN"
        self.battery_mah = float(getattr(args, "battery_mah", 3000.0))
        self.battery_capacity_wh = 14.8 * (self.battery_mah / 1000.0)
        self.battery_percent = float(args.battery_percent)
        self.battery_wh_remaining = self.battery_capacity_wh * (self.battery_percent / 100.0)
        self.current_power_w = 22.0
        self.override_battery: Optional[float] = None
        self.service_state = "NONE"
        self.service_started_ts: Optional[float] = None
        self.service_rtb_active = False
        self.service_duration_s = 6.0
        self._service_start_bat = 100.0
        self._service_start_tank = 1000.0
        self.weather_safe = True
        self.obstacle_detected = False

        self.home_lat = 37.410686
        self.home_lon = -121.998269
        self.home_abs_alt = 38.20
        self.cur_lat = self.home_lat
        self.cur_lon = self.home_lon
        self.cur_rel_alt = 0.0

        self.cur_roll_deg = 0.0
        self.cur_pitch_deg = 0.0
        self.cur_yaw_ned_deg = 90.0
        self.roll_rate_dps = 0.0
        self.pitch_rate_dps = 0.0
        self.yaw_rate_dps = 0.0
        self.vx_enu = 0.0
        self.vy_enu = 0.0
        self.vz_enu = 0.0
        self._last_pose_enu: Optional[List[float]] = None
        self._last_pose_ts: float = 0.0
        self._last_travel_heading_rad: float = 0.0

        self.latest_cmd: Optional[Dict[str, Any]] = None
        self.latest_nav_waypoints_enu: List[List[float]] = []
        self.latest_safety: Dict[str, Any] = {}
        self.last_decision_id = 0
        self.motion_state = "ACCEPTED"
        self.waypoint_index = 0
        self.rtl_dispatched = False
        self.land_dispatched = False
        self.last_rtl_sent_ts = 0.0
        self.spray_count = 0
        self.spray_active = False
        self._spray_logged_target: Optional[str] = None
        self.tank_capacity_ml = 1000.0
        self.tank_remaining_ml = max(0.0, min(self.tank_capacity_ml, float(getattr(args, "initial_tank_ml", 1000.0))))
        self.service_refill_tank = True
        self.total_sprayed_ml = 0.0
        self.spray_level = "NONE"
        self.spray_color = "NONE"
        self.spray_rate_ml_s = 0.0
        self._last_spray_log_ts = 0.0

        # Smooth carrot-point tracking state
        self._last_goto_enu: Optional[List[float]] = None
        self._last_goto_ts: float = 0.0
        self._last_action: Optional[str] = None
        self._last_speed_cmd: float = -1.0
        self._reactive_brake_held: bool = False

        # Impact / tilt recovery controller
        self.recovery = ImpactRecoveryController()
        self._recovery_hold_sent: bool = False
        self._recovery_retreat_sent: bool = False

    def close(self):
        try:
            self.executor.shutdown()
        finally:
            try:
                self.node.destroy_node()
            finally:
                self.context.try_shutdown()

    def _pub(self, pub, payload: Dict[str, Any]):
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        pub.publish(msg)

    def _now_ns(self) -> int:
        return self.node.get_clock().now().nanoseconds

    def _on_fault_inject(self, msg: String):
        try:
            data = json.loads(msg.data)
            if "battery_percent" in data:
                self.override_battery = float(data["battery_percent"])
            if "weather_safe" in data:
                self.weather_safe = bool(data["weather_safe"])
            if "obstacle_detected" in data:
                self.obstacle_detected = bool(data["obstacle_detected"])
            print(f"[B-FAULT] Injected: {data}", flush=True)
        except Exception as exc:
            print(f"[B-FAULT] Invalid JSON: {exc}", flush=True)

    def _on_nav_status(self, msg: String):
        try:
            data = json.loads(msg.data)
            if data.get("mission_id") and data["mission_id"] != self.mission_id:
                return
            wps = data.get("waypoints_world_enu_m")
            if isinstance(wps, list):
                self.latest_nav_waypoints_enu = [
                    [float(w[0]), float(w[1]), float(w[2])] for w in wps if isinstance(w, list) and len(w) >= 3
                ]
            obs_xy = data.get("mapped_obstacles_xy")
            if isinstance(obs_xy, list):
                self.latest_mapped_obstacles_xy = [
                    [float(o[0]), float(o[1])] for o in obs_xy if isinstance(o, (list, tuple)) and len(o) >= 2
                ]
        except Exception:
            pass

    def _on_nav_safety(self, msg: String):
        try:
            data = json.loads(msg.data)
            if data.get("mission_id") and data["mission_id"] != self.mission_id:
                return
            self.latest_safety = data
            s_level = str(data.get("safety_level", "CLEAR")).upper()
            self.obstacle_detected = s_level in ("BRAKE", "EVADE")
        except Exception:
            pass

    def _on_command(self, msg: String):
        try:
            cmd = json.loads(msg.data)
            if not isinstance(cmd, dict):
                return
            cmd_mid = cmd.get("mission_id")
            if isinstance(cmd_mid, str) and cmd_mid.strip() and cmd_mid != self.mission_id:
                return
            self.latest_cmd = cmd
        except Exception as exc:
            print(f"[B-CMD] Invalid JSON: {exc}", flush=True)

    async def _telemetry_tasks(self, drone: System):
        async def watch_pos():
            async for pos in drone.telemetry.position():
                if math.isfinite(pos.latitude_deg) and math.isfinite(pos.longitude_deg):
                    self.cur_lat = pos.latitude_deg
                    self.cur_lon = pos.longitude_deg
                    self.cur_rel_alt = pos.relative_altitude_m
                    self.position_valid = True

        async def watch_air():
            async for val in drone.telemetry.in_air():
                self.in_air = bool(val)

        async def watch_armed():
            async for val in drone.telemetry.armed():
                self.armed = bool(val)

        async def watch_mode():
            async for mode in drone.telemetry.flight_mode():
                self.flight_mode = str(mode.name)

        async def watch_battery():
            async for _bat in drone.telemetry.battery():
                # Physics-based battery model in _publish_periodic is authoritative
                pass

        async def watch_attitude():
            try:
                async for att in drone.telemetry.attitude_euler():
                    if math.isfinite(att.yaw_deg):
                        self.cur_yaw_ned_deg = float(att.yaw_deg)
                        if not hasattr(self, "initial_yaw_ned_deg"):
                            self.initial_yaw_ned_deg = float(att.yaw_deg)
                    if math.isfinite(att.roll_deg):
                        self.cur_roll_deg = float(att.roll_deg)
                    if math.isfinite(att.pitch_deg):
                        self.cur_pitch_deg = float(att.pitch_deg)
            except Exception as exc:
                print(f"[B-WARN] attitude_euler stream stopped: {exc}", flush=True)

        async def watch_ang_vel():
            try:
                async for av in drone.telemetry.attitude_angular_velocity_body():
                    if math.isfinite(av.roll_rad_s):
                        self.roll_rate_dps = math.degrees(float(av.roll_rad_s))
                    if math.isfinite(av.pitch_rad_s):
                        self.pitch_rate_dps = math.degrees(float(av.pitch_rad_s))
                    if math.isfinite(av.yaw_rad_s):
                        self.yaw_rate_dps = math.degrees(float(av.yaw_rad_s))
            except Exception as exc:
                print(f"[B-WARN] angular_velocity stream unavailable (fallback active): {exc}", flush=True)

        await asyncio.gather(
            watch_pos(),
            watch_air(),
            watch_armed(),
            watch_mode(),
            watch_battery(),
            watch_attitude(),
            watch_ang_vel(),
        )

    async def _set_speed_smooth(self, drone: System, speed_mps: float):
        clamped = max(0.8, min(6.0, float(speed_mps)))
        if abs(clamped - self._last_speed_cmd) >= 0.45:
            try:
                await drone.action.set_current_speed(clamped)
                self._last_speed_cmd = clamped
                print(f"[B-SPD] set_current_speed({clamped:.2f} m/s) OK", flush=True)
            except Exception as exc:
                print(f"[B-SPD-WARN] set_current_speed({clamped:.2f}) failed: {exc}", flush=True)

    @staticmethod
    def _compute_rtl_detour_xy(
        start_enu: List[float],
        goal_enu: List[float],
        obs_xy: List[List[float]],
        buffer_m: float = 2.5,
    ) -> Optional[List[float]]:
        if not obs_xy:
            return None
        ax, ay = float(start_enu[0]), float(start_enu[1])
        bx, by = float(goal_enu[0]), float(goal_enu[1])
        vx, vy = bx - ax, by - ay
        l2 = vx * vx + vy * vy
        if l2 < 9.0:
            return None

        # Gom cum cac o vat can gan nhau (ban kinh <= 4.2m)
        n = len(obs_xy)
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
                        if math.hypot(float(obs_xy[j][0]) - cx0, float(obs_xy[j][1]) - cy0) <= 4.2:
                            vis[j] = True
                            q.append(j)
            mx = sum(p[0] for p in pts) / len(pts)
            my = sum(p[1] for p in pts) / len(pts)
            rad = max((math.hypot(p[0] - mx, p[1] - my) for p in pts), default=0.5)
            clusters.append((mx, my, min(2.8, rad + 0.5)))

        best_obs = None
        best_t = 2.0
        for ox, oy, orad in clusters:
            safe_r = orad + buffer_m
            t = max(0.0, min(1.0, ((ox - ax) * vx + (oy - ay) * vy) / l2))
            d_seg = math.hypot(ox - (ax + t * vx), oy - (ay + t * vy))
            if d_seg < safe_r and 0.04 < t < 0.96 and t < best_t:
                best_t = t
                best_obs = (ox, oy, safe_r)

        if best_obs is None:
            return None

        ox, oy, safe_r = best_obs
        L = max(1e-6, math.sqrt(l2))
        nx, ny = -vy / L, vx / L
        offset = safe_r + 1.0
        c1 = (ox + nx * offset, oy + ny * offset)
        c2 = (ox - nx * offset, oy - ny * offset)

        def _score(cand: Tuple[float, float]) -> float:
            pen = 0.0
            for cx, cy, crad in clusters:
                if math.hypot(cand[0] - cx, cand[1] - cy) < (crad + buffer_m):
                    pen += 100.0
            return pen + math.hypot(cand[0] - ax, cand[1] - ay) + math.hypot(cand[0] - bx, cand[1] - by)

        chosen = c1 if _score(c1) <= _score(c2) else c2
        return [round(chosen[0], 2), round(chosen[1], 2)]


    def _anti_loop_carrot(self, carrot: list, now_ts: float) -> list:
        if not isinstance(carrot, list) or len(carrot) < 3:
            return carrot
        cx, cy, cz = float(carrot[0]), float(carrot[1]), float(carrot[2])
        hist = getattr(self, "_carrot_hist", [])
        hist = [(t, x, y, z) for (t, x, y, z) in hist if (now_ts - t) <= 18.0]
        hist.append((now_ts, cx, cy, cz))
        self._carrot_hist = hist

        # 1) Z hysteresis: tranh nhay 4.85 <-> 9.85m lien tuc
        last_z = getattr(self, "_stable_carrot_z", None)
        last_xy = getattr(self, "_stable_carrot_xy", None)
        if last_z is not None and last_xy is not None:
            if abs(cz - last_z) < 5.5 and (now_ts - getattr(self, "_last_z_flip_ts", 0.0)) < 5.0:
                cz = last_z
            elif abs(cz - last_z) >= 4.0:
                self._last_z_flip_ts = now_ts
        self._stable_carrot_z = cz
        self._stable_carrot_xy = (cx, cy)

        # 2) Ping-pong / BRAKE loop guard: neu dao dong qua lai >= 3 lan quanh 2 cum cach nhau > 12m
        brake_hits = getattr(self, "_brake_loop_hits", 0)
        s_level = str(getattr(self, "latest_safety", {}).get("safety_level", "CLEAR")).upper()
        if s_level in ("BRAKE", "EVADE"):
            brake_hits += 1
        else:
            brake_hits = max(0, brake_hits - 1)
        self._brake_loop_hits = brake_hits

        distinct_clusters = []
        for _, x, y, _ in hist[-8:]:
            if all(((x - ux) ** 2 + (y - uy) ** 2) > 144.0 for ux, uy in distinct_clusters):
                distinct_clusters.append((x, y))

        if brake_hits >= 3 and len(distinct_clusters) >= 2:
            cz = max(cz, float(self.home_enu[2]) + 7.2)
            self._brake_loop_hits = 1
        return [round(cx, 3), round(cy, 3), round(cz, 3)]

    async def _send_goto_enu(
        self,
        drone: System,
        target_enu: List[float],
        speed_mps: float,
        force: bool = False,
    ) -> bool:
        now_ts = asyncio.get_running_loop().time()
        if not force and self._last_goto_enu is not None:
            d_xy = math.hypot(target_enu[0] - self._last_goto_enu[0], target_enu[1] - self._last_goto_enu[1])
            d_z = abs(target_enu[2] - self._last_goto_enu[2])
            # Never re-send identical goto_location() target (prevents PX4 trajectory reset wobble)
            if d_xy < 0.25 and d_z < 0.25:
                return False
            min_dt = 0.90 if speed_mps >= 3.0 else 0.55
            min_dxy = 2.00 if speed_mps >= 3.0 else 0.80
            min_dz = 0.80 if speed_mps >= 3.0 else 0.30
            if (now_ts - self._last_goto_ts) < min_dt:
                return False
            if d_xy < min_dxy and d_z < min_dz:
                return False

        north_m = float(target_enu[1]) - float(self.home_enu[1])
        east_m = float(target_enu[0]) - float(self.home_enu[0])
        down_m = -(float(target_enu[2]) - float(self.home_enu[2]))
        lat, lon, abs_alt = ned_offset_to_gps(
            self.home_lat, self.home_lon, self.home_abs_alt, north_m, east_m, down_m
        )
        await self._set_speed_smooth(drone, speed_mps)
        # Hold current yaw to avoid sudden North (0 deg) snaps that smear 360-deg LiDAR scans
        hold_yaw_ned = float(getattr(self, "initial_yaw_ned_deg", getattr(self, "cur_yaw_ned_deg", 90.0)))
        await drone.action.goto_location(lat, lon, abs_alt, hold_yaw_ned)
        self._last_goto_enu = list(target_enu)
        self._last_goto_ts = now_ts
        self.waypoint_index += 1
        return True

    async def _handle_safety_and_recovery(self, drone: System, pose_enu: List[float]) -> bool:
        """Returns True if recovery or direct reactive brake took control this tick."""
        now_ts = asyncio.get_running_loop().time()
        nearest_bearing = self.latest_safety.get("nearest_obstacle_bearing_enu_rad")
        if not isinstance(nearest_bearing, (int, float)):
            nearest_bearing = None

        prev_rec = self.recovery.state
        rec_state, retreat_enu = self.recovery.update(
            now_s=now_ts,
            in_air=self.in_air,
            rel_alt_m=self.cur_rel_alt,
            roll_deg=self.cur_roll_deg,
            pitch_deg=self.cur_pitch_deg,
            roll_rate_dps=self.roll_rate_dps,
            pitch_rate_dps=self.pitch_rate_dps,
            pose_enu=pose_enu,
            home_enu=self.home_enu,
            nearest_obs_bearing_rad=nearest_bearing,
            last_heading_enu_rad=self._last_travel_heading_rad,
        )

        if rec_state != prev_rec:
            print(
                f"[B-RECOVERY] {prev_rec} -> {rec_state} "
                f"(roll={self.cur_roll_deg:.1f}, pitch={self.cur_pitch_deg:.1f}, "
                f"rates=({self.roll_rate_dps:.0f},{self.pitch_rate_dps:.0f})dps)",
                flush=True,
            )
            self._recovery_hold_sent = False
            self._recovery_retreat_sent = False

        if rec_state == "STABILIZING":
            self._set_spray_active(False)
            if not self._recovery_hold_sent and self.in_air:
                self._recovery_hold_sent = True
                self._last_goto_enu = None
                await drone.action.hold()
            return True

        if rec_state == "RETREATING":
            self._set_spray_active(False)
            if not self._recovery_retreat_sent and retreat_enu is not None:
                self._recovery_retreat_sent = True
                await self._send_goto_enu(drone, retreat_enu, speed_mps=1.0, force=True)
            return True

        if rec_state == "REPLAN_REQUESTED":
            if not self._recovery_hold_sent and self.in_air:
                self._recovery_hold_sent = True
                await drone.action.hold()
            return True

        # Sub-50ms direct reactive EVADE & BRAKE from 20Hz LiDAR
        s_level = str(self.latest_safety.get("safety_level", "CLEAR")).upper()
        if s_level == "EVADE" and self.in_air and not self.rtl_dispatched and not self.land_dispatched:
            self._set_spray_active(False)
            self._reactive_brake_held = False
            ev_enu = self.latest_safety.get("evade_waypoint_enu")
            now_ev = asyncio.get_event_loop().time()
            last_ev = getattr(self, "_last_evade_cmd_s", 0.0)
            if isinstance(ev_enu, list) and len(ev_enu) >= 3:
                if (now_ev - last_ev) >= 0.35:
                    self._last_evade_cmd_s = now_ev
                    self._last_goto_enu = None
                    ev_z = min(float(self.home_enu[2]) + 15.8, max(float(ev_enu[2]), float(pose_enu[2]) + 0.8))
                    await self._send_goto_enu(drone, [float(ev_enu[0]), float(ev_enu[1]), ev_z], speed_mps=1.4, force=True)
                    print(
                        f"[B-SAFETY] Reactive EVADE retreat (min_dist={self.latest_safety.get('min_obstacle_dist_m')}m)",
                        flush=True,
                    )
            else:
                await drone.action.hold()
            return True

        if s_level == "BRAKE" and self.in_air and not self.rtl_dispatched and not self.land_dispatched:
            if not self._reactive_brake_held:
                self._reactive_brake_held = True
                self._last_goto_enu = None
                await drone.action.hold()
                print(
                    f"[B-SAFETY] Reactive BRAKE hold (min_dist={self.latest_safety.get('min_obstacle_dist_m')}m)",
                    flush=True,
                )
            return True
        if s_level != "BRAKE":
            self._reactive_brake_held = False
        return False

    def _set_spray_active(self, active: bool, target_id: Optional[str] = None):
        if active != self.spray_active:
            self.spray_active = active
            print(
                f"SPRAY_ACTIVE={1 if active else 0} target_id={target_id or self._spray_logged_target}",
                flush=True,
            )
            if active:
                self.spray_count += 1
                self._spray_logged_target = target_id

    async def _ensure_airborne(self, drone: System, target_agl_m: float) -> bool:
        if not self.armed:
            await drone.action.arm()
            print("ARM_ACCEPTED=1", flush=True)
            await asyncio.sleep(0.5)
        if not self.in_air or self.cur_rel_alt < 1.1:
            target_alt = max(3.5, abs(float(target_agl_m)))
            await drone.action.set_takeoff_altitude(target_alt)
            await drone.action.takeoff()
            for _ in range(120):
                if self.in_air and self.cur_rel_alt >= 2.4:
                    break
                await asyncio.sleep(0.2)
            if self.cur_rel_alt < 2.3:
                print(f"[B-RETRY] Climb incomplete (alt={self.cur_rel_alt:.2f}m), retrying...", flush=True)
                return False
            print(f"AIRBORNE_CONFIRMED=1 alt={self.cur_rel_alt:.2f}m", flush=True)
        return True

    async def _execute_command(self, drone: System, cmd: Dict[str, Any], pose_enu: List[float]):
        action = str(cmd.get("action", "")).upper()
        decision_id = int(cmd.get("decision_id", 0))
        wp = cmd.get("target_waypoint")
        rec_speed = float(cmd.get("recommended_speed_mps", 2.5))
        reactive_override = bool(cmd.get("reactive_override", False))

        self.last_decision_id = decision_id
        action_changed = action != self._last_action

        if self.service_state == "RECHARGING_REFILLING":
            self._set_spray_active(False)
            return

        try:
            if action in ("CONTINUE_TO_WAYPOINT", "MOVE_TO_NEXT_WAYPOINT", "APPROACH_TARGET"):
                self._set_spray_active(False)
                self.rtl_dispatched = False
                self.land_dispatched = False
                self.service_rtb_active = False
                if self.service_state == "READY_TO_RESUME":
                    self.service_state = "NONE"
                if not isinstance(wp, dict) and not self.latest_nav_waypoints_enu:
                    self.motion_state = "REJECTED"
                    self._publish_motion()
                    return

                desired_agl = abs(float(wp["down_m"])) if isinstance(wp, dict) else 4.0
                if not await self._ensure_airborne(drone, desired_agl):
                    return

                if reactive_override and isinstance(wp, dict):
                    target_enu = [
                        self.home_enu[0] + float(wp["east_m"]),
                        self.home_enu[1] + float(wp["north_m"]),
                        self.home_enu[2] - float(wp["down_m"]),
                    ]
                    sent = await self._send_goto_enu(drone, target_enu, speed_mps=min(rec_speed, 1.2), force=action_changed)
                elif self.latest_nav_waypoints_enu:
                    target_enu = select_segment_corner_enu(pose_enu, self.latest_nav_waypoints_enu)
                    if target_enu is not None and rec_speed >= 3.0 and self.latest_nav_waypoints_enu:
                        end_wp = self.latest_nav_waypoints_enu[-1]
                        d_end = math.hypot(end_wp[0] - pose_enu[0], end_wp[1] - pose_enu[1])
                        if d_end > 9.0:
                            # Clear Z2 corridor (7.0m AGL): above 5.0m short trees and 2.6m below tall tree canopies
                            target_enu = [target_enu[0], target_enu[1], max(target_enu[2], self.home_enu[2] + 7.0)]
                    sent = await self._send_goto_enu(drone, target_enu, speed_mps=rec_speed, force=action_changed)
                else:
                    target_enu = [
                        self.home_enu[0] + float(wp["east_m"]),
                        self.home_enu[1] + float(wp["north_m"]),
                        self.home_enu[2] - float(wp["down_m"]),
                    ]
                    sent = await self._send_goto_enu(drone, target_enu, speed_mps=rec_speed, force=action_changed)

                if sent or action_changed:
                    self.motion_state = "EXECUTING"
                    self._publish_motion()
                    print(
                        f"[B-EXEC] decision_id={decision_id} action={action} "
                        f"carrot={self._last_goto_enu} speed={rec_speed:.2f}m/s",
                        flush=True,
                    )
                self._last_action = action

            elif action == "SPRAY_TARGET":
                self.rtl_dispatched = False
                self.land_dispatched = False
                tid = str(cmd.get("target_id") or "")
                spray_flag = bool(cmd.get("spray_active", False)) and self.tank_remaining_ml > 5.0
                self.spray_level = str(cmd.get("spray_level", "HIGH" if spray_flag else "NONE"))
                self.spray_color = str(cmd.get("spray_color", "RED" if spray_flag else "NONE"))
                self.spray_rate_ml_s = float(cmd.get("spray_rate_ml_s", 0.0)) if spray_flag else 0.0
                self._set_spray_active(spray_flag, target_id=tid)

                if not await self._ensure_airborne(drone, 2.8):
                    return

                if isinstance(wp, dict):
                    target_enu = [
                        self.home_enu[0] + float(wp["east_m"]),
                        self.home_enu[1] + float(wp["north_m"]),
                        self.home_enu[2] - float(wp["down_m"]),
                    ]
                    await self._send_goto_enu(drone, target_enu, speed_mps=max(0.8, min(2.2, rec_speed)), force=action_changed)

                now_ts = asyncio.get_running_loop().time()
                if spray_flag and (now_ts - self._last_spray_log_ts >= 0.8 or action_changed):
                    self._last_spray_log_ts = now_ts
                    self.motion_state = "EXECUTING"
                    self._publish_motion()
                    print(
                        f"[B-SPRAY] target={tid} color={self.spray_color} level={self.spray_level} "
                        f"rate={self.spray_rate_ml_s:.0f}ml/s tank={self.tank_remaining_ml:.0f}/{self.tank_capacity_ml:.0f}ml "
                        f"({100.0 * self.tank_remaining_ml / self.tank_capacity_ml:.1f}%) "
                        f"t={cmd.get('spray_elapsed_s', 0)}/{cmd.get('spray_duration_s', 0)}s",
                        flush=True,
                    )
                self._last_action = action

            elif action == "HOLD_POSITION":
                self._set_spray_active(False)
                if action_changed:
                    self._last_goto_enu = None
                    if self.in_air:
                        await drone.action.hold()
                    self.motion_state = "SUCCEEDED"
                    self._publish_motion()
                    print(f"HOLD_CONFIRMED=1 decision_id={decision_id}", flush=True)
                self._last_action = action

            elif action == "RETURN_TO_LAUNCH":
                self._set_spray_active(False)
                self.service_rtb_active = bool(cmd.get("service_rtb", False))
                self.service_refill_tank = bool(cmd.get("refill_tank", True))
                now_ts = asyncio.get_running_loop().time()
                dx_h = self.home_enu[0] - pose_enu[0]
                dy_h = self.home_enu[1] - pose_enu[1]
                d_xy = math.hypot(dx_h, dy_h)
                cur_agl = max(0.0, pose_enu[2] - self.home_enu[2])

                if not self.rtl_dispatched or action_changed:
                    self.rtl_dispatched = True
                    self.land_dispatched = False
                    self.last_rtl_sent_ts = now_ts
                    self._rtl_start_dist = max(1.0, d_xy)
                    self._rtl_start_agl = max(1.6, cur_agl)
                    # Fast low-altitude flexible RTL: 6.0m AGL clears 5m trees/buffalos; detour laterally around tall trees
                    self._rtl_cruise_agl = 6.0 if d_xy > 12.0 else max(2.2, min(cur_agl, 6.0))
                    obs_xy = getattr(self, "latest_mapped_obstacles_xy", [])
                    detour_xy = (
                        self._compute_rtl_detour_xy(pose_enu, self.home_enu, obs_xy, buffer_m=2.5)
                        if d_xy > 10.0
                        else None
                    )
                    if detour_xy is not None:
                        self._rtl_mid_enu = [detour_xy[0], detour_xy[1], self.home_enu[2] + self._rtl_cruise_agl]
                        self._rtl_stage = "DETOUR"
                    else:
                        self._rtl_mid_enu = None
                        self._rtl_stage = "GLIDE" if d_xy <= 14.0 else "HOME"
                    self.motion_state = "EXECUTING"
                    self._publish_motion()
                    print(
                        f"RTL_FAST_FLEX=1 decision_id={decision_id} d_xy={d_xy:.1f}m "
                        f"cruise_agl={self._rtl_cruise_agl:.1f}m stage={self._rtl_stage} detour={detour_xy}",
                        flush=True,
                    )

                if self.in_air:
                    if d_xy <= 1.8:
                        if not self.land_dispatched:
                            self.land_dispatched = True
                            self._rtl_stage = "LAND"
                            self._last_goto_enu = None
                            await self._set_speed_smooth(drone, 1.5)
                            await drone.action.land()
                            print(f"RTL_SOFT_LAND=1 d_xy={d_xy:.2f}m agl={cur_agl:.2f}m", flush=True)
                    elif getattr(self, "_rtl_stage", "HOME") == "DETOUR" and self._rtl_mid_enu is not None:
                        d_mid = math.hypot(pose_enu[0] - self._rtl_mid_enu[0], pose_enu[1] - self._rtl_mid_enu[1])
                        if d_mid <= 3.8:
                            self._rtl_mid_enu = None
                            self._rtl_stage = "GLIDE" if d_xy <= 14.0 else "HOME"
                            tgt_z = self.home_enu[2] + (2.2 if self._rtl_stage == "GLIDE" else self._rtl_cruise_agl)
                            spd = 3.5 if self._rtl_stage == "GLIDE" else 6.5
                            await self._send_goto_enu(drone, [self.home_enu[0], self.home_enu[1], tgt_z], speed_mps=spd, force=True)
                        else:
                            await self._send_goto_enu(drone, self._rtl_mid_enu, speed_mps=6.5, force=action_changed)
                    elif d_xy <= 14.0:
                        entering_glide = getattr(self, "_rtl_stage", "") != "GLIDE"
                        self._rtl_stage = "GLIDE"
                        # Smooth 3D diagonal descent directly to 2.2m AGL over main_pad
                        target_enu = [self.home_enu[0], self.home_enu[1], self.home_enu[2] + 2.2]
                        await self._send_goto_enu(drone, target_enu, speed_mps=3.5, force=(action_changed or entering_glide))
                    else:
                        cruise_agl = getattr(self, "_rtl_cruise_agl", 6.0)
                        target_enu = [self.home_enu[0], self.home_enu[1], self.home_enu[2] + cruise_agl]
                        await self._send_goto_enu(drone, target_enu, speed_mps=6.5, force=action_changed)
                self._last_action = action

            elif action in ("LAND", "EMERGENCY"):
                self._set_spray_active(False)
                if not self.land_dispatched:
                    self.land_dispatched = True
                    self._last_goto_enu = None
                    self.motion_state = "EXECUTING"
                    self._publish_motion()
                    await drone.action.land()
                    print(f"LAND_DISPATCHED=1 decision_id={decision_id}", flush=True)
                self._last_action = action
        except Exception as exc:
            self.motion_state = "FAILED"
            self._publish_motion()
            print(f"[B-ERR] action={action} failed: {exc}", flush=True)

    def _publish_motion(self):
        self._pub(self.motion_pub, {
            "schema_version": 1,
            "mission_id": self.mission_id,
            "stamp_ns": self._now_ns(),
            "decision_id": self.last_decision_id,
            "state": self.motion_state,
            "waypoint_index": self.waypoint_index,
            "spray_active": self.spray_active,
            "spray_level": self.spray_level if self.spray_active else "NONE",
            "spray_color": self.spray_color if self.spray_active else "NONE",
            "spray_rate_ml_s": round(self.spray_rate_ml_s, 1) if self.spray_active else 0.0,
            "tank_remaining_ml": round(self.tank_remaining_ml, 1),
            "tank_capacity_ml": round(self.tank_capacity_ml, 1),
            "tank_percent": round(100.0 * self.tank_remaining_ml / max(1.0, self.tank_capacity_ml), 1),
            "total_sprayed_ml": round(self.total_sprayed_ml, 1),
        })

    def _publish_periodic(self, pose_enu: List[float]):
        now_ts = asyncio.get_running_loop().time()
        if self._last_pose_enu is not None and (now_ts - self._last_pose_ts) > 0.01:
            dt = now_ts - self._last_pose_ts
            if self.spray_active and self.spray_rate_ml_s > 0.0 and dt < 1.0:
                used = min(self.tank_remaining_ml, self.spray_rate_ml_s * dt)
                self.tank_remaining_ml = max(0.0, self.tank_remaining_ml - used)
                self.total_sprayed_ml += used
            self.vx_enu = (pose_enu[0] - self._last_pose_enu[0]) / dt
            self.vy_enu = (pose_enu[1] - self._last_pose_enu[1]) / dt
            self.vz_enu = (pose_enu[2] - self._last_pose_enu[2]) / dt
            if math.hypot(self.vx_enu, self.vy_enu) > 0.3:
                self._last_travel_heading_rad = math.atan2(self.vy_enu, self.vx_enu)

            # Real physics-based battery discharge OR pad recharge/refill
            if self.service_state == "RECHARGING_REFILLING" and self.service_started_ts is not None:
                frac = min(1.0, max(0.0, (now_ts - self.service_started_ts) / self.service_duration_s))
                self.battery_percent = round(self._service_start_bat + (100.0 - self._service_start_bat) * frac, 2)
                self.battery_wh_remaining = self.battery_capacity_wh * (self.battery_percent / 100.0)
                target_tank = self.tank_capacity_ml if self.service_refill_tank else self._service_start_tank
                self.tank_remaining_ml = round(self._service_start_tank + (target_tank - self._service_start_tank) * frac, 1)
                self.current_power_w = 0.0
                if frac >= 1.0:
                    self.battery_percent = 100.0
                    self.battery_wh_remaining = self.battery_capacity_wh
                    self.tank_remaining_ml = target_tank
                    self.service_state = "READY_TO_RESUME"
                    self.service_rtb_active = False
                    print(
                        f"[B-SERVICE] SERVICE COMPLETE (bat=100.0%, tank={self.tank_remaining_ml:.0f}ml) -> RESUME!",
                        flush=True,
                    )
            elif dt < 1.0:
                m_total = 2.15 + (self.tank_remaining_ml / 1000.0)
                if self.in_air or self.armed:
                    p_hover = ((m_total * 9.81) ** 1.5) / (0.62 * math.sqrt(2.0 * 1.225 * 0.203))
                    v_xy = math.hypot(self.vx_enu, self.vy_enu)
                    p_drag = 0.5 * 1.225 * 0.14 * (v_xy ** 3) + 4.5 * v_xy
                    p_climb = max(0.0, m_total * 9.81 * self.vz_enu / 0.75)
                    p_pump = 22.0 if (self.spray_active and self.spray_rate_ml_s >= 40.0) else (15.0 if self.spray_active else 0.0)
                    p_total = p_hover + p_drag + p_climb + p_pump + 22.0
                else:
                    p_total = 22.0
                self.current_power_w = round(p_total, 1)
                self.battery_wh_remaining = max(0.0, self.battery_wh_remaining - (p_total * dt / 3600.0))
                self.battery_percent = round(100.0 * self.battery_wh_remaining / max(1.0, self.battery_capacity_wh), 2)
        self._last_pose_enu = list(pose_enu)
        self._last_pose_ts = now_ts

        bat = self.override_battery if self.override_battery is not None else self.battery_percent
        yaw_ned = float(getattr(self, "cur_yaw_ned_deg", 90.0))
        self._pub(self.drone_pub, {
            "schema_version": 1,
            "mission_id": self.mission_id,
            "stamp_ns": self._now_ns(),
            "connected": self.connected,
            "position_valid": self.position_valid,
            "failsafe_active": self.failsafe_active,
            "battery_percent": bat,
            "power_w": self.current_power_w,
            "tank_remaining_ml": round(self.tank_remaining_ml, 1),
            "tank_capacity_ml": round(self.tank_capacity_ml, 1),
            "tank_percent": round(100.0 * self.tank_remaining_ml / max(1.0, self.tank_capacity_ml), 1),
            "total_sprayed_ml": round(self.total_sprayed_ml, 1),
            "spray_level": self.spray_level if self.spray_active else "NONE",
            "spray_color": self.spray_color if self.spray_active else "NONE",
            "spray_rate_ml_s": round(self.spray_rate_ml_s, 1) if self.spray_active else 0.0,
            "carrot_enu": [round(float(v), 2) for v in self._last_goto_enu] if self._last_goto_enu else None,
            "service_state": self.service_state,
            "flight_mode": self.flight_mode,
            "home_world_enu_m": self.home_enu,
            "pose_world_enu": pose_enu,
            "roll_deg": round(float(self.cur_roll_deg), 2),
            "pitch_deg": round(float(self.cur_pitch_deg), 2),
            "yaw_ned_deg": round(yaw_ned, 2),
            "yaw_rad": round(math.radians(90.0 - yaw_ned), 4),
            "roll_rate_dps": round(float(self.roll_rate_dps), 2),
            "pitch_rate_dps": round(float(self.pitch_rate_dps), 2),
            "yaw_rate_dps": round(float(self.yaw_rate_dps), 2),
            "velocity_enu_mps": [round(self.vx_enu, 2), round(self.vy_enu, 2), round(self.vz_enu, 2)],
            "spray_active": self.spray_active,
            "impact_detected": self.recovery.impact_detected,
            "recovery_state": self.recovery.state,
        })
        self._pub(self.env_pub, {
            "schema_version": 1,
            "mission_id": self.mission_id,
            "stamp_ns": self._now_ns(),
            "obstacle_detected": self.obstacle_detected,
            "weather_safe": self.weather_safe,
        })
        self._publish_motion()

    async def run(self):
        drone = System(mavsdk_server_address=self.args.mavsdk_server_address)
        print("[B-1] Connecting PX4 SITL via MAVSDK...", flush=True)
        await drone.connect(system_address=self.args.system_address)
        async for state in drone.core.connection_state():
            if state.is_connected:
                self.connected = True
                break
        print("[B-2] PX4 Connected. Waiting for home GPS...", flush=True)

        async def _wait_home_health():
            last_log = 0.0
            async for health in drone.telemetry.health():
                now_l = asyncio.get_running_loop().time()
                mag_ok = getattr(health, "is_magnetometer_calibration_ok", "?")
                gyr_ok = getattr(health, "is_gyrometer_calibration_ok", "?")
                acc_ok = getattr(health, "is_accelerometer_calibration_ok", "?")
                if health.is_global_position_ok and health.is_home_position_ok:
                    print(
                        f"[B-2] Health OK: global={health.is_global_position_ok} "
                        f"home={health.is_home_position_ok} local={health.is_local_position_ok} "
                        f"mag={mag_ok} armable={health.is_armable}",
                        flush=True,
                    )
                    return True
                if (now_l - last_log) >= 2.0:
                    last_log = now_l
                    print(
                        f"[B-2] waiting... global={health.is_global_position_ok} "
                        f"home={health.is_home_position_ok} local={health.is_local_position_ok} "
                        f"gyr={gyr_ok} acc={acc_ok} mag={mag_ok} armable={health.is_armable}",
                        flush=True,
                    )
            return False

        try:
            await asyncio.wait_for(_wait_home_health(), timeout=45.0)
        except asyncio.TimeoutError:
            print("[B-2] TIMEOUT 45s waiting for global/home OK! Check EKF/mag in px4_gazebo.log.", flush=True)
            return
        async for home in drone.telemetry.home():
            if math.isfinite(home.latitude_deg) and math.isfinite(home.longitude_deg):
                self.home_lat = home.latitude_deg
                self.home_lon = home.longitude_deg
                self.home_abs_alt = home.absolute_altitude_m
                break
        print(f"HOME_CONFIRMED lat={self.home_lat:.7f} lon={self.home_lon:.7f} home_enu={self.home_enu}", flush=True)
        print("[B-2b] Waiting for PX4 EKF2 & pre-arm checks (is_armable)...", flush=True)
        armable_ok = False
        for sec in range(45):
            async for health in drone.telemetry.health():
                if health.is_armable and health.is_global_position_ok and health.is_local_position_ok:
                    armable_ok = True
                break
            if armable_ok:
                print(f"ARMABLE_CONFIRMED=1 (after {sec}s)", flush=True)
                break
            if sec % 3 == 0:
                print(f"  ... calibrating EKF2 ({sec}s/45s)", flush=True)
            await asyncio.sleep(1.0)

        # Unlock PX4 max horizontal/vertical cruise speed for high-speed Phase 1 & 2 transit
        try:
            await drone.action.set_maximum_speed(6.0)
            print("[B-CFG] set_maximum_speed(6.0) OK", flush=True)
        except Exception as exc:
            print(f"[B-CFG-WARN] set_maximum_speed failed: {exc}", flush=True)
        for pname, pval in (
            ("MPC_XY_VEL_MAX", 6.0),
            ("MPC_XY_CRUISE", 4.0),
            ("MPC_ACC_HOR", 2.4),
            ("MPC_JERK_AUTO", 3.0),
            ("MPC_Z_VEL_MAX_UP", 3.5),
            ("MPC_Z_VEL_MAX_DN", 2.5),
        ):
            try:
                await drone.param.set_param_float(pname, pval)
                print(f"[B-CFG] {pname}={pval} OK", flush=True)
            except Exception as exc:
                print(f"[B-CFG-WARN] {pname}={pval} failed: {exc}", flush=True)
        telem_task = asyncio.create_task(self._telemetry_tasks(drone))
        try:
            # 20 Hz control & telemetry loop synchronized with 20 Hz RPLIDAR /scan
            for _ in range(int(self.args.max_seconds * 20)):
                self.executor.spin_once(timeout_sec=0)
                pose_enu = gps_to_world_enu(
                    self.cur_lat, self.cur_lon, self.cur_rel_alt,
                    self.home_lat, self.home_lon, self.home_enu,
                )
                self._publish_periodic(pose_enu)

                intercepted = await self._handle_safety_and_recovery(drone, pose_enu)
                if not intercepted and self.latest_cmd is not None:
                    await self._execute_command(drone, self.latest_cmd, pose_enu)

                if (self.rtl_dispatched or self.land_dispatched) and not self.in_air and not self.armed:
                    err = math.hypot(pose_enu[0] - self.home_enu[0], pose_enu[1] - self.home_enu[1])
                    if self.service_rtb_active and self.service_state != "RECHARGING_REFILLING":
                        self.rtl_dispatched = False
                        self.land_dispatched = False
                        self.service_state = "RECHARGING_REFILLING"
                        self.service_started_ts = asyncio.get_running_loop().time()
                        self._service_start_bat = self.battery_percent
                        self._service_start_tank = self.tank_remaining_ml
                        print(
                            f"[B-SERVICE] Landed at pad (err={err:.2f}m, bat={self.battery_percent:.1f}%, "
                            f"tank={self.tank_remaining_ml:.0f}ml) -> Recharging & Refilling ({self.service_duration_s:.0f}s)...",
                            flush=True,
                        )
                    else:
                        print(f"LANDING_CONFIRMED=1 DISARM_CONFIRMED=1 HOME_ERROR_M={err:.3f}", flush=True)
                        print("S02_FLIGHT_ADAPTER=PASS", flush=True)
                        break
                await asyncio.sleep(0.05)
        finally:
            telem_task.cancel()


def main():
    parser = argparse.ArgumentParser(description="S02 v2 PX4 Flight Adapter (Module B - Phong)")
    parser.add_argument("--mavsdk-server-address", default="127.0.0.1")
    parser.add_argument("--system-address", default="udpin://0.0.0.0:14540")
    parser.add_argument("--pad", choices=["main", "east"], default="east")
    parser.add_argument("--mission-id", default="approach-01")
    parser.add_argument("--battery-percent", type=float, default=100.0)
    parser.add_argument("--battery-mah", type=float, default=3000.0)
    parser.add_argument("--initial-tank-ml", type=float, default=1000.0)
    parser.add_argument("--scenarios", default=str(SCENARIOS_DEFAULT))
    parser.add_argument("--max-seconds", type=float, default=600.0)
    args = parser.parse_args()

    adapter = S02FlightAdapter(args)
    try:
        asyncio.run(adapter.run())
    except KeyboardInterrupt:
        pass
    finally:
        adapter.close()


if __name__ == "__main__":
    main()
