"""ROS 2 node for Module C (Ngo): Path Planner & /navigation/status publisher (S02 v1)."""

import json
import math
from typing import Any, Dict, List, Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from .planner_core import Farm5haPlanner, enu_to_ned_offset, polyline_length_m


class NavigationNode(Node):
    def __init__(self):
        super().__init__("navigation_node")
        self.declare_parameter("scenarios_json", "/home/phong/drone-test-all/simulation/farm_5ha_project/config/scenarios.json")
        self.declare_parameter("collision_csv", "/home/phong/drone-test-all/simulation/farm_5ha_project/config/collision_geometry.csv")
        self.declare_parameter("perception_fixture_json", "/home/phong/drone-test-all/evidence/khanh/perception_targets_valid.json")
        self.declare_parameter("default_mode", "coverage")
        self.declare_parameter("mission_id", "coverage-01")
        self.declare_parameter("cruise_altitude_agl_m", 5.0)
        self.declare_parameter("spray_altitude_agl_m", 3.0)
        self.declare_parameter("waypoint_reach_radius_m", 1.2)
        self.declare_parameter("safety_margin_m", 1.4)
        self.declare_parameter("grid_resolution_m", 1.0)
        self.declare_parameter("publish_rate_hz", 2.0)

        scenarios_json = str(self.get_parameter("scenarios_json").value)
        collision_csv = str(self.get_parameter("collision_csv").value)
        self.fixture_json = str(self.get_parameter("perception_fixture_json").value)
        self.mode = str(self.get_parameter("default_mode").value)
        self.mission_id = str(self.get_parameter("mission_id").value)
        self.cruise_agl = float(self.get_parameter("cruise_altitude_agl_m").value)
        self.spray_agl = float(self.get_parameter("spray_altitude_agl_m").value)
        self.reach_radius = float(self.get_parameter("waypoint_reach_radius_m").value)
        rate = float(self.get_parameter("publish_rate_hz").value)

        self.planner = Farm5haPlanner(
            scenarios_json=scenarios_json,
            collision_csv=collision_csv,
            safety_margin_m=float(self.get_parameter("safety_margin_m").value),
            grid_resolution_m=float(self.get_parameter("grid_resolution_m").value),
        )

        self.home_enu: List[float] = list(
            self.planner.scenarios["homes"]["east_pad" if self.mode in ("approach", "detour", "no_path") else "main_pad"]
        )
        self.pose_enu: List[float] = list(self.home_enu)
        self.gps_valid = True
        self.active_target_id: Optional[str] = None
        self.replan_count = 0

        self.route_id = "init-route"
        self.status = "OK"
        self.path_valid = True
        self.replan_required = False
        self.waypoints_enu: List[List[float]] = []
        self.current_idx = 0
        self.waypoint_reached_flag = False
        self.outbound_distance_m: Optional[float] = 0.0
        self.return_distance_m: Optional[float] = 0.0

        self._load_initial_route()

        self.create_subscription(String, "/drone/status", self._on_drone_status, 10)
        self.create_subscription(String, "/perception/targets", self._on_perception_targets, 10)
        self.create_subscription(String, "/navigation/replan_request", self._on_replan_request, 10)
        self.nav_pub = self.create_publisher(String, "/navigation/status", 10)

        self.timer = self.create_timer(1.0 / rate, self._publish_status)
        self.get_logger().info(
            f"NavigationNode (Module C) started mode='{self.mode}', mission_id='{self.mission_id}', waypoints={len(self.waypoints_enu)}"
        )

    def _load_initial_route(self) -> None:
        if self.mode == "approach":
            msg, _ = self.planner.generate_approach_case(
                self.fixture_json, start_enu=self.pose_enu, home_enu=self.home_enu,
                spray_agl_m=self.spray_agl, cruise_agl_m=self.cruise_agl
            )
            self.active_target_id = msg.get("target_id")
        elif self.mode == "no_path":
            msg, _ = self.planner.generate_no_path_case()
        elif self.mode == "detour":
            det = self.planner.scenarios["detour"]
            self.home_enu = list(self.planner.scenarios["homes"][det["home"]])
            self.pose_enu = list(self.home_enu)
            leg, _ = self.planner.plan_leg_enu(
                det["start_world_xyz"], det["goal_world_xyz"], self.home_enu[2] + self.cruise_agl,
                bounds_xy=[45.0, 105.0, -180.0, -140.0]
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
            msg, _ = self.planner.generate_coverage_case(cruise_agl_m=self.cruise_agl)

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
            if isinstance(data.get("mission_id"), str) and data["mission_id"].strip():
                self.mission_id = data["mission_id"].strip()
            self.gps_valid = bool(data.get("position_valid", True))
            if isinstance(data.get("home_world_enu_m"), list) and len(data["home_world_enu_m"]) >= 3:
                self.home_enu = [float(v) for v in data["home_world_enu_m"][:3]]
            if isinstance(data.get("pose_world_enu"), list) and len(data["pose_world_enu"]) >= 3:
                self.pose_enu = [float(v) for v in data["pose_world_enu"][:3]]
                self._update_progress()
        except Exception:
            pass

    def _update_progress(self) -> None:
        if self.status != "OK" or not self.waypoints_enu or self.current_idx >= len(self.waypoints_enu):
            return
        active_wp = self.waypoints_enu[self.current_idx]
        dist = math.hypot(self.pose_enu[0] - active_wp[0], self.pose_enu[1] - active_wp[1])
        if dist <= self.reach_radius:
            self.get_logger().info(f"Waypoint {self.current_idx + 1}/{len(self.waypoints_enu)} reached (err={dist:.2f}m).")
            self.current_idx += 1
            self.waypoint_reached_flag = True
        else:
            self.waypoint_reached_flag = False

    def _on_perception_targets(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            if data.get("mission_id") and data["mission_id"] != self.mission_id:
                return
            targets = [t for t in (data.get("targets") or []) if float(t.get("confidence", 0.0)) >= 0.70]
            if not targets:
                return
            best = max(targets, key=lambda t: float(t.get("confidence", 0.0)))
            tid = str(best.get("target_id", ""))
            txyz = best.get("world_xyz_m")
            if tid and tid != self.active_target_id and isinstance(txyz, list) and len(txyz) >= 3:
                goal_enu = [float(txyz[0]), float(txyz[1]), round(self.home_enu[2] + self.spray_agl, 3)]
                cruise_z = round(self.home_enu[2] + self.cruise_agl, 3)
                leg, _ = self.planner.plan_leg_enu(self.pose_enu, goal_enu, cruise_z)
                if leg:
                    self.active_target_id = tid
                    self.route_id = f"approach-{tid}"
                    self.status = "OK"
                    self.path_valid = True
                    self.replan_required = False
                    self.waypoints_enu = leg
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
            self.replan_count += 1
            if not self.waypoints_enu or self.current_idx >= len(self.waypoints_enu):
                return
            goal = self.waypoints_enu[-1]
            # Place a dynamic obstacle 4m ahead of current pose to force detour or NO_PATH
            blocked = [{"east_m": self.pose_enu[0] + 4.0, "north_m": self.pose_enu[1], "size_east_m": 4.0, "size_north_m": 6.0}]
            leg, _ = self.planner.plan_leg_enu(
                self.pose_enu, goal, round(self.home_enu[2] + self.cruise_agl, 3), extra_obstacles=blocked
            )
            if leg is None:
                self.status = "NO_PATH"
                self.path_valid = False
                self.replan_required = True
                self.waypoints_enu = []
                self.outbound_distance_m = None
                self.return_distance_m = None
                self.get_logger().warning("Replan resulted in NO_PATH.")
            else:
                self.status = "OK"
                self.path_valid = True
                self.replan_required = False
                self.waypoints_enu = leg
                self.current_idx = 0
                self.outbound_distance_m = polyline_length_m([self.pose_enu] + leg)
                self.return_distance_m = round(math.hypot(leg[-1][0] - self.home_enu[0], leg[-1][1] - self.home_enu[1]), 3)
                self.get_logger().info(f"Replan succeeded (#{self.replan_count}): {len(leg)} waypoints.")
        except Exception as exc:
            self.get_logger().error(f"Replan failed: {exc}")

    def _publish_status(self) -> None:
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
            # All waypoints completed -> S02 triggers RTL in Module A
            next_wp = None
            out_d = 0.0
            ret_d = round(math.hypot(self.pose_enu[0] - self.home_enu[0], self.pose_enu[1] - self.home_enu[1]), 3)

        payload: Dict[str, Any] = {
            "schema_version": 1,
            "mission_id": self.mission_id,
            "stamp_ns": self.get_clock().now().nanoseconds,
            "route_id": self.route_id,
            "status": self.status,
            "gps_valid": self.gps_valid,
            "path_valid": self.path_valid if self.status == "OK" else False,
            "replan_required": self.replan_required,
            "waypoint_reached": self.waypoint_reached_flag,
            "waypoints_world_enu_m": remaining,
            "next_waypoint": next_wp,
            "outbound_distance_m": out_d,
            "return_distance_m": ret_d,
        }
        if self.active_target_id:
            payload["target_id"] = self.active_target_id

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
