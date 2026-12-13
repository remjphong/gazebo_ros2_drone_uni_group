"""ROS 2 node for Module D (Khanh): HSV Disease Detection -> /perception/targets (S02 v1)."""

import json
from pathlib import Path
from typing import List, Optional

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

from .hsv_detector import detect_hsv_disease, load_diseased_crops, match_ground_truth_target


class PerceptionNode(Node):
    def __init__(self):
        super().__init__("perception_node")
        self.declare_parameter("camera_topic", "/farm_5ha/reference/image")
        self.declare_parameter("mission_id", "approach-01")
        self.declare_parameter("frame_id", "farm_world_enu")
        self.declare_parameter("ground_truth_csv", "/home/phong/drone-test-all/simulation/farm_5ha_project/config/crop_ground_truth.csv")
        self.declare_parameter("evidence_dir", "/home/phong/drone-test-all/evidence/khanh")
        self.declare_parameter("save_evidence", True)
        self.declare_parameter("multi_target_demo", False)
        self.declare_parameter("hsv_yellow_lower", [15, 100, 100])
        self.declare_parameter("hsv_yellow_upper", [35, 255, 255])
        self.declare_parameter("hsv_red_lower", [0, 100, 100])
        self.declare_parameter("hsv_red_upper", [15, 255, 255])
        self.declare_parameter("min_ratio_threshold", 0.005)
        self.declare_parameter("valid_ratio_for_high_conf", 0.025)
        self.declare_parameter("default_camera_world_xyz", [65.0, -90.0, 9.0])

        self.camera_topic = str(self.get_parameter("camera_topic").value)
        self.mission_id = str(self.get_parameter("mission_id").value)
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.evidence_dir = Path(str(self.get_parameter("evidence_dir").value))
        self.save_evidence = bool(self.get_parameter("save_evidence").value)
        self.multi_target_demo = bool(self.get_parameter("multi_target_demo").value)
        self.y_low = tuple(int(v) for v in self.get_parameter("hsv_yellow_lower").value)
        self.y_high = tuple(int(v) for v in self.get_parameter("hsv_yellow_upper").value)
        self.r_low = tuple(int(v) for v in self.get_parameter("hsv_red_lower").value)
        self.r_high = tuple(int(v) for v in self.get_parameter("hsv_red_upper").value)
        self.min_ratio = float(self.get_parameter("min_ratio_threshold").value)
        self.high_conf_ratio = float(self.get_parameter("valid_ratio_for_high_conf").value)
        self.current_camera_xyz: List[float] = [float(v) for v in self.get_parameter("default_camera_world_xyz").value]

        csv_path = str(self.get_parameter("ground_truth_csv").value)
        self.diseased_crops = load_diseased_crops(csv_path)
        self.bridge = CvBridge()
        self.saved_once = False

        if self.save_evidence:
            self.evidence_dir.mkdir(parents=True, exist_ok=True)

        self.create_subscription(Image, self.camera_topic, self._on_image, 10)
        self.create_subscription(String, "/drone/status", self._on_drone_status, 10)
        self.targets_pub = self.create_publisher(String, "/perception/targets", 10)

        self.get_logger().info(
            f"PerceptionNode (Module D) started on '{self.camera_topic}' with {len(self.diseased_crops)} GT diseased crops."
        )

    def _on_drone_status(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            if isinstance(data.get("mission_id"), str) and data["mission_id"].strip():
                self.mission_id = data["mission_id"].strip()
            pose = data.get("pose_world_enu")
            if isinstance(pose, list) and len(pose) >= 3 and "/reference/" not in self.camera_topic:
                self.current_camera_xyz = [float(pose[0]), float(pose[1]), float(pose[2])]
        except Exception:
            pass

    def _on_image(self, msg: Image) -> None:
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            self.get_logger().error(f"Image decode failed: {exc}")
            return

        detected, ratio, confidence, mask, annotated = detect_hsv_disease(
            frame,
            yellow_lower=self.y_low,
            yellow_upper=self.y_high,
            red_lower=self.r_low,
            red_upper=self.r_high,
            min_ratio=self.min_ratio,
            high_conf_ratio=self.high_conf_ratio,
        )

        targets = []
        if detected:
            matched = match_ground_truth_target(self.current_camera_xyz, self.diseased_crops)
            if matched is not None:
                targets.append({
                    "target_id": matched["target_id"],
                    "confidence": confidence,
                    "relative_xyz_m": matched["relative_xyz_m"],
                    "world_xyz_m": matched["world_xyz_m"],
                    "pixel_ratio": round(ratio, 5),
                    "source": f"gazebo:{self.camera_topic}",
                })
                if self.multi_target_demo:
                    quadrants = [
                        ("NE", lambda x, y: x > 0 and y >= 0, (45.0, 35.0)),
                        ("NW", lambda x, y: x <= 0 and y >= 0, (-45.0, 85.0)),
                        ("SW", lambda x, y: x <= 0 and y < 0, (-55.0, -65.0)),
                    ]
                    for q_name, pred, fallback_xy in quadrants:
                        severe_q = [
                            c for c in self.gt_crops
                            if c["class"] == "severe" and pred(c["x"], c["y"]) and c["id"] != matched["target_id"]
                        ]
                        if severe_q:
                            severe_q.sort(key=lambda c: (c["x"] - fallback_xy[0])**2 + (c["y"] - fallback_xy[1])**2)
                            chosen = severe_q[0]
                            tid, wx, wy = chosen["id"], chosen["x"], chosen["y"]
                        else:
                            tid, wx, wy = f"crop_severe_{q_name.lower()}", fallback_xy[0], fallback_xy[1]
                        targets.append({
                            "target_id": tid,
                            "confidence": 0.92,
                            "relative_xyz_m": [round(wx - 54.0, 2), round(wy - (-165.0), 2), -9.0],
                            "world_xyz_m": [wx, wy, 0.0],
                            "pixel_ratio": round(ratio, 5),
                            "source": f"gazebo:{self.camera_topic}",
                        })

        if self.save_evidence and detected and not self.saved_once:
            self.saved_once = True
            cv2.imwrite(str(self.evidence_dir / "live_source.png"), frame)
            cv2.imwrite(str(self.evidence_dir / "live_mask.png"), mask)
            cv2.imwrite(str(self.evidence_dir / "live_annotated.png"), annotated)
            (self.evidence_dir / "live_detection_log.txt").write_text(
                f"topic={self.camera_topic}\npixel_ratio={ratio:.5f}\nconfidence={confidence:.3f}\ntargets={json.dumps(targets)}\n",
                encoding="utf-8",
            )

        payload = {
            "schema_version": 1,
            "mission_id": self.mission_id,
            "stamp_ns": self.get_clock().now().nanoseconds,
            "frame_id": self.frame_id,
            "targets": targets,
        }
        out = String()
        out.data = json.dumps(payload, ensure_ascii=False)
        self.targets_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = PerceptionNode()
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
