"""ROS 2 node for Decision Module A (S02 v1 compliant with spray-completion state)."""

import json
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from .decision_engine import DecisionEngine
from .decision_types import Decision, HOLD_POSITION, SPRAY_TARGET


class DecisionNode(Node):
    def __init__(self):
        super().__init__("decision_node")
        self.declare_parameter("battery_return_threshold_percent", 25.0)
        self.declare_parameter("battery_percent_per_meter", 0.05)
        self.declare_parameter("battery_reserve_percent", 10.0)
        self.declare_parameter("min_target_confidence", 0.70)
        self.declare_parameter("spray_arrive_radius_m", 2.0)
        self.declare_parameter("spray_altitude_m", 3.0)
        self.declare_parameter("spray_duration_sec", 2.5)
        self.declare_parameter("input_timeout_sec", 3.0)
        self.declare_parameter("decision_rate_hz", 2.0)
        self.declare_parameter("mission_id", "")

        timeout = float(self.get_parameter("input_timeout_sec").value)
        rate = float(self.get_parameter("decision_rate_hz").value)
        self.spray_duration = float(self.get_parameter("spray_duration_sec").value)
        configured_mission = str(self.get_parameter("mission_id").value).strip()

        self.input_timeout = timeout
        self.engine = DecisionEngine({
            "battery_return_threshold_percent": float(self.get_parameter("battery_return_threshold_percent").value),
            "battery_percent_per_meter": float(self.get_parameter("battery_percent_per_meter").value),
            "battery_reserve_percent": float(self.get_parameter("battery_reserve_percent").value),
            "min_target_confidence": float(self.get_parameter("min_target_confidence").value),
            "spray_arrive_radius_m": float(self.get_parameter("spray_arrive_radius_m").value),
            "spray_altitude_m": float(self.get_parameter("spray_altitude_m").value),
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

        self.create_subscription(String, "/drone/status", lambda msg: self._receive("drone", msg), 10)
        self.create_subscription(String, "/navigation/status", lambda msg: self._receive("navigation", msg), 10)
        self.create_subscription(String, "/environment/status", lambda msg: self._receive("environment", msg), 10)
        self.create_subscription(String, "/motion/status", lambda msg: self._receive("motion", msg), 10)
        self.create_subscription(String, "/perception/targets", lambda msg: self._receive("perception", msg), 10)

        self.command_pub = self.create_publisher(String, "/decision/command", 10)
        self.replan_pub = self.create_publisher(String, "/navigation/replan_request", 10)
        self.status_pub = self.create_publisher(String, "/decision/status", 10)

        self.timer = self.create_timer(1.0 / rate, self._evaluate)
        self.get_logger().info(f"Decision Module A started (mission_id={self.mission_id}).")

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

            perception = None
            if raw_perc is not None:
                filtered = [
                    t for t in (raw_perc.get("targets") or [])
                    if str(t.get("target_id", "")) not in self.completed_targets
                ]
                perception = dict(raw_perc, targets=filtered)

            decision = self.engine.decide(drone, navigation, environment, motion, perception)

            if decision.action == SPRAY_TARGET and decision.target_id:
                now = time.monotonic()
                if self.active_spray_target != decision.target_id:
                    self.active_spray_target = decision.target_id
                    self.spray_started_at = now
                elif self.spray_started_at is not None and (now - self.spray_started_at) >= self.spray_duration:
                    self.completed_targets.add(decision.target_id)
                    self.get_logger().info(f"Completed simulated spray for {decision.target_id}.")
                    self.active_spray_target = None
                    self.spray_started_at = None
                    filtered_after = [
                        t for t in ((perception or {}).get("targets") or [])
                        if str(t.get("target_id", "")) not in self.completed_targets
                    ]
                    decision = self.engine.decide(
                        drone, navigation, environment, motion,
                        dict(perception, targets=filtered_after) if perception is not None else None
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
