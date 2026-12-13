"""ROS 2 node for Decision Module A (S02 v1 + 4-zone multi-sortie spray, battery recharge & verification)."""

import json
import math
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from .decision_engine import DecisionEngine
from .decision_types import (
    APPROACH_TARGET,
    CONTINUE_TO_WAYPOINT,
    Decision,
    HOLD_POSITION,
    RETURN_TO_LAUNCH,
    SPRAY_TARGET,
)


class DecisionNode(Node):
    def __init__(self):
        super().__init__("decision_node")
        self.declare_parameter("battery_return_threshold_percent", 25.0)
        self.declare_parameter("battery_percent_per_meter", 0.05)
        self.declare_parameter("battery_reserve_percent", 10.0)
        self.declare_parameter("min_target_confidence", 0.70)
        self.declare_parameter("spray_arrive_radius_m", 2.5)
        self.declare_parameter("spray_altitude_m", 4.5)
        self.declare_parameter("spray_duration_sec", 2.0)
        self.declare_parameter("input_timeout_sec", 3.0)
        self.declare_parameter("decision_rate_hz", 2.0)
        self.declare_parameter("mission_id", "")
        self.declare_parameter("verify_after_spray", False)

        timeout = float(self.get_parameter("input_timeout_sec").value)
        rate = float(self.get_parameter("decision_rate_hz").value)
        self.spray_duration = float(self.get_parameter("spray_duration_sec").value)
        self.spray_alt = float(self.get_parameter("spray_altitude_m").value)
        self.verify_after_spray = bool(self.get_parameter("verify_after_spray").value)
        configured_mission = str(self.get_parameter("mission_id").value).strip()

        self.input_timeout = timeout
        self.engine = DecisionEngine({
            "battery_return_threshold_percent": float(self.get_parameter("battery_return_threshold_percent").value),
            "battery_percent_per_meter": float(self.get_parameter("battery_percent_per_meter").value),
            "battery_reserve_percent": float(self.get_parameter("battery_reserve_percent").value),
            "min_target_confidence": float(self.get_parameter("min_target_confidence").value),
            "spray_arrive_radius_m": float(self.get_parameter("spray_arrive_radius_m").value),
            "spray_altitude_m": self.spray_alt,
        })

        self.data = {
            "drone": None,
            "navigation": None,
            "environment": None,
            "motion": None,
            "perception": None,
        }
        self.received_at = {key: None for key in self.data}
        self.decision_id = 0
        self.last_signature = None
        self.locked_mission_id = bool(configured_mission)
        self.mission_id = configured_mission or "default-mission"
        self.active_spray_target: str | None = None
        self.spray_started_at: float | None = None
        self.completed_targets: set[str] = set()
        self.sprayed_records: list[tuple[str, list[float]]] = []
        self.verified_targets: set[str] = set()
        self.low_bat_injected = False
        self.recharging_rtl_active = False

        self.create_subscription(String, "/drone/status", lambda msg: self._receive("drone", msg), 10)
        self.create_subscription(String, "/navigation/status", lambda msg: self._receive("navigation", msg), 10)
        self.create_subscription(String, "/environment/status", lambda msg: self._receive("environment", msg), 10)
        self.create_subscription(String, "/motion/status", lambda msg: self._receive("motion", msg), 10)
        self.create_subscription(String, "/perception/targets", lambda msg: self._receive("perception", msg), 10)

        self.command_pub = self.create_publisher(String, "/decision/command", 10)
        self.replan_pub = self.create_publisher(String, "/navigation/replan_request", 10)
        self.status_pub = self.create_publisher(String, "/decision/status", 10)
        self.fault_pub = self.create_publisher(String, "/sim/fault_inject", 10)

        self.timer = self.create_timer(1.0 / rate, self._evaluate)
        self.get_logger().info(
            f"Decision Module A started (mission_id={self.mission_id}, verify_after_spray={self.verify_after_spray})."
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
        return received is not None and time.monotonic() - received <= self.input_timeout

    def _publish_json(self, publisher, payload: dict):
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False, allow_nan=False)
        publisher.publish(msg)

    def _evaluate(self) -> None:
        required = ("drone", "navigation", "environment")
        stale = [key for key in required if not self._is_fresh(key)]

        if stale:
            if not self._is_fresh("drone"):
                return
            decision = Decision(HOLD_POSITION, "HIGH", "Missing or stale input: " + ", ".join(stale))
        else:
            drone = self.data["drone"] or {}
            navigation = self.data["navigation"] or {}
            environment = self.data["environment"] or {}
            motion = self.data["motion"] if self._is_fresh("motion") else {}
            raw_perc = self.data["perception"] if self._is_fresh("perception") else None

            pose = drone.get("pose_world_enu") or [54.0, -165.0, 0.35]
            home = drone.get("home_world_enu_m") or [54.0, -165.0, 0.35]

            perception = None
            target_xyz_map: dict[str, list[float]] = {}
            remaining_targets: list[dict] = []
            if raw_perc is not None:
                for t in raw_perc.get("targets") or []:
                    tid = str(t.get("target_id", ""))
                    if isinstance(t.get("world_xyz_m"), list):
                        target_xyz_map[tid] = [float(v) for v in t["world_xyz_m"][:3]]
                    if tid and tid not in self.completed_targets:
                        remaining_targets.append(t)
                perception = dict(raw_perc, targets=remaining_targets)

            # Handle low-battery RTL latch until battery is recharged >= 95%
            if self.recharging_rtl_active:
                if float(drone.get("battery_percent", 0.0)) >= 95.0:
                    self.recharging_rtl_active = False
                    self.get_logger().info("Battery recharged to >=95% -> Resuming Sortie 2 for remaining targets!")
                else:
                    decision = Decision(RETURN_TO_LAUNCH, "HIGH", "Low battery (14%): returning to recharge")
            else:
                decision = self.engine.decide(drone, navigation, environment, motion, perception)

                # Enforce true 2D proximity check before spraying (prevents stale SUCCEEDED trigger)
                if decision.action in (APPROACH_TARGET, SPRAY_TARGET) and decision.target_id in target_xyz_map:
                    wxyz = target_xyz_map[decision.target_id]
                    dist_to_target = math.hypot(float(pose[0]) - wxyz[0], float(pose[1]) - wxyz[1])
                    wp_ned = {
                        "north_m": round(wxyz[1] - float(home[1]), 3),
                        "east_m": round(wxyz[0] - float(home[0]), 3),
                        "down_m": -round(self.spray_alt, 3),
                    }
                    if dist_to_target <= 3.0:
                        decision = Decision(
                            SPRAY_TARGET,
                            "HIGH",
                            f"Arrived at {decision.target_id} (err={dist_to_target:.2f}m) -> Spraying",
                            target_waypoint=wp_ned,
                            target_id=decision.target_id,
                            spray_active=True,
                        )
                    else:
                        decision = Decision(
                            APPROACH_TARGET,
                            "HIGH",
                            f"Approaching {decision.target_id} (dist={dist_to_target:.1f}m)",
                            target_waypoint=wp_ned,
                            target_id=decision.target_id,
                            spray_active=False,
                        )

                # Trigger low battery after spraying 2 zones while en route to 3rd zone
                if (
                    self.verify_after_spray
                    and not self.low_bat_injected
                    and len(self.completed_targets) >= 2
                    and decision.action == APPROACH_TARGET
                    and decision.target_id in target_xyz_map
                ):
                    wxyz3 = target_xyz_map[decision.target_id]
                    dist3 = math.hypot(float(pose[0]) - wxyz3[0], float(pose[1]) - wxyz3[1])
                    last_sprayed_xyz = self.sprayed_records[-1][1]
                    moved_away = math.hypot(float(pose[0]) - last_sprayed_xyz[0], float(pose[1]) - last_sprayed_xyz[1])
                    if moved_away >= 12.0 and dist3 > 10.0:
                        self.low_bat_injected = True
                        self.recharging_rtl_active = True
                        if self.data["drone"] is not None:
                            self.data["drone"]["battery_percent"] = 14.0
                        self.get_logger().warning("Battery dropped to 14% after 2 zones -> Returning home to recharge!")
                        self._publish_json(self.fault_pub, {"battery_percent": 14.0})
                        decision = Decision(RETURN_TO_LAUNCH, "HIGH", "Low battery (14%): returning to recharge")

                # Track spray completion
                if decision.action == SPRAY_TARGET and decision.target_id:
                    now = time.monotonic()
                    if self.active_spray_target != decision.target_id:
                        self.active_spray_target = decision.target_id
                        self.spray_started_at = now
                    elif self.spray_started_at is not None and (now - self.spray_started_at) >= self.spray_duration:
                        tid = decision.target_id
                        self.completed_targets.add(tid)
                        if tid in target_xyz_map:
                            self.sprayed_records.append((tid, target_xyz_map[tid]))
                        self.get_logger().info(f"Completed spray for {tid} ({len(self.completed_targets)} zones sprayed).")
                        self.active_spray_target = None
                        self.spray_started_at = None

                # Verification sweep over all sprayed zones before final RTL
                if (
                    self.verify_after_spray
                    and not remaining_targets
                    and float(drone.get("battery_percent", 0.0)) >= 35.0
                    and self.sprayed_records
                    and len(self.verified_targets) < len(self.sprayed_records)
                ):
                    for tid, wxyz in self.sprayed_records:
                        if tid in self.verified_targets:
                            continue
                        dist_v = math.hypot(float(pose[0]) - wxyz[0], float(pose[1]) - wxyz[1])
                        if dist_v <= 3.5:
                            self.verified_targets.add(tid)
                            self.get_logger().info(
                                f"VERIFICATION_PASS_OK: {tid} verified ({len(self.verified_targets)}/{len(self.sprayed_records)})."
                            )
                        else:
                            wp_ned = {
                                "north_m": round(wxyz[1] - float(home[1]), 3),
                                "east_m": round(wxyz[0] - float(home[0]), 3),
                                "down_m": -round(self.spray_alt, 3),
                            }
                            decision = Decision(
                                CONTINUE_TO_WAYPOINT,
                                "NORMAL",
                                f"Verifying treated zone: {tid} ({len(self.verified_targets)+1}/{len(self.sprayed_records)})",
                                target_waypoint=wp_ned,
                                target_id=tid,
                            )
                            break

                    if len(self.verified_targets) == len(self.sprayed_records):
                        decision = Decision(
                            RETURN_TO_LAUNCH,
                            "NORMAL",
                            "All 4 diseased zones sprayed & verified -> Returning home",
                        )

        signature = (
            decision.action,
            decision.priority,
            decision.reason,
            json.dumps(decision.target_waypoint, sort_keys=True, allow_nan=False),
            decision.request_replan,
            decision.target_id,
            decision.spray_active,
        )

        self.decision_id += 1
        stamp_ns = self.get_clock().now().nanoseconds

        payload = decision.to_dict(self.decision_id)
        payload["schema_version"] = 1
        payload["mission_id"] = self.mission_id
        payload["stamp_ns"] = stamp_ns

        self._publish_json(self.command_pub, payload)
        self._publish_json(self.status_pub, payload)

        if decision.request_replan and signature != self.last_signature:
            navigation = self.data["navigation"] or {}
            request = {
                "schema_version": 1,
                "mission_id": self.mission_id,
                "stamp_ns": stamp_ns,
                "route_id": navigation.get("route_id", "UNKNOWN"),
                "reason": decision.reason,
            }
            self._publish_json(self.replan_pub, request)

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
