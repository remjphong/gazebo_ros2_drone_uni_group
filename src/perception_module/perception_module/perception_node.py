"""ROS 2 node for Module D (Khanh): Real RGB-D HSV Severity Detection + 3D Projection -> /perception/targets."""

import json
import math
from pathlib import Path
from typing import List, Optional, Tuple

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from .hsv_detector import (
    TargetClusterTracker,
    analyze_hsv_severity,
    DiseaseAreaMapper,
    detect_tall_obstacles_from_depth,
    estimate_footprint_from_mask,
    estimate_world_xyz_from_depth,
)


class PerceptionNode(Node):
    def __init__(self):
        super().__init__("perception_node")
        default_ev = str(Path.home() / "drone-sim/runtime_logs/perception")

        self.declare_parameter("camera_topic", "/x500_farm_agri/d435i/image")
        self.declare_parameter("depth_topic", "/x500_farm_agri/d435i/depth_image")
        self.declare_parameter("camera_info_topic", "/x500_farm_agri/d435i/camera_info")
        self.declare_parameter("mission_id", "approach-01")
        self.declare_parameter("frame_id", "farm_world_enu")
        self.declare_parameter("ground_truth_csv", "")
        self.declare_parameter("evidence_dir", default_ev)
        self.declare_parameter("save_evidence", False)
        self.declare_parameter("hsv_yellow_lower", [16, 100, 100])
        self.declare_parameter("hsv_yellow_upper", [35, 255, 255])
        self.declare_parameter("hsv_red_lower", [0, 100, 100])
        self.declare_parameter("hsv_red_upper", [15, 255, 255])
        self.declare_parameter("min_ratio_threshold", 0.005)
        self.declare_parameter("valid_ratio_for_high_conf", 0.025)
        self.declare_parameter("default_camera_world_xyz", [56.0, -40.0, 5.0])
        self.declare_parameter("fallback_hfov_rad", 1.21)
        self.declare_parameter("cluster_radius_m", 6.5)
        self.declare_parameter("min_confirm_frames", 2)
        self.declare_parameter("max_depth_age_s", 1.0)
        self.declare_parameter("min_detection_agl_m", 1.5)

        self.camera_topic = str(self.get_parameter("camera_topic").value)
        self.depth_topic = str(self.get_parameter("depth_topic").value)
        self.camera_info_topic = str(self.get_parameter("camera_info_topic").value)
        self.mission_id = str(self.get_parameter("mission_id").value)
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.evidence_dir = Path(str(self.get_parameter("evidence_dir").value))
        self.save_evidence = bool(self.get_parameter("save_evidence").value)
        self.y_low = tuple(int(v) for v in self.get_parameter("hsv_yellow_lower").value)
        self.y_high = tuple(int(v) for v in self.get_parameter("hsv_yellow_upper").value)
        self.r_low = tuple(int(v) for v in self.get_parameter("hsv_red_lower").value)
        self.r_high = tuple(int(v) for v in self.get_parameter("hsv_red_upper").value)
        self.min_ratio = float(self.get_parameter("min_ratio_threshold").value)
        self.high_conf_ratio = float(self.get_parameter("valid_ratio_for_high_conf").value)
        self.fallback_hfov_rad = float(self.get_parameter("fallback_hfov_rad").value)
        self.max_depth_age_ns = int(float(self.get_parameter("max_depth_age_s").value) * 1e9)
        self.min_detection_agl_m = float(self.get_parameter("min_detection_agl_m").value)

        self.current_camera_xyz: List[float] = [float(v) for v in self.get_parameter("default_camera_world_xyz").value]
        self.home_z_m: float = 0.35
        self.roll_rad: float = 0.0
        self.pitch_rad: float = 0.0
        self.yaw_rad: float = 0.0

        self.latest_depth_m: Optional[np.ndarray] = None
        self.latest_depth_ns: int = 0
        self.camera_intrinsics: Optional[Tuple[float, float, float, float]] = None

        self.tracker = TargetClusterTracker(
            cluster_radius_m=float(self.get_parameter("cluster_radius_m").value),
            min_confirm_frames=int(self.get_parameter("min_confirm_frames").value),
        )
        self.bridge = CvBridge()
        self.saved_once = False

        if self.save_evidence:
            self.evidence_dir.mkdir(parents=True, exist_ok=True)

        self.create_subscription(Image, self.camera_topic, self._on_image, 10)
        self.create_subscription(Image, self.depth_topic, self._on_depth, 10)
        self.create_subscription(CameraInfo, self.camera_info_topic, self._on_camera_info, 10)
        self.create_subscription(String, "/drone/status", self._on_drone_status, 20)
        self.targets_pub = self.create_publisher(String, "/perception/targets", 10)
        self.annotated_pub = self.create_publisher(Image, "/perception/annotated_image", 5)

        self.get_logger().info(
            f"PerceptionNode (Module D v3: RGB-D Color Severity + Live Feed) started on "
            f"rgb='{self.camera_topic}', depth='{self.depth_topic}'."
        )

    def _on_drone_status(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            if isinstance(data.get("mission_id"), str) and data["mission_id"].strip():
                self.mission_id = data["mission_id"].strip()
            home = data.get("home_world_enu_m")
            if isinstance(home, list) and len(home) >= 3:
                self.home_z_m = float(home[2])
            pose = data.get("pose_world_enu")
            if isinstance(pose, list) and len(pose) >= 3 and "/reference/" not in self.camera_topic:
                self.current_camera_xyz = [float(pose[0]), float(pose[1]), float(pose[2])]
            if isinstance(data.get("roll_deg"), (int, float)):
                self.roll_rad = math.radians(float(data["roll_deg"]))
            if isinstance(data.get("pitch_deg"), (int, float)):
                self.pitch_rad = -math.radians(float(data["pitch_deg"]))
            if isinstance(data.get("yaw_rad"), (int, float)):
                self.yaw_rad = float(data["yaw_rad"])
        except Exception:
            pass

    def _on_camera_info(self, msg: CameraInfo) -> None:
        try:
            k = msg.k
            if len(k) >= 9 and float(k[0]) > 1.0 and float(k[4]) > 1.0:
                self.camera_intrinsics = (float(k[0]), float(k[4]), float(k[2]), float(k[5]))
        except Exception:
            pass

    def _on_depth(self, msg: Image) -> None:
        try:
            raw = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
            if raw is None or raw.size == 0:
                return
            depth_m = raw.astype(np.float32) * 0.001 if raw.dtype == np.uint16 else raw.astype(np.float32)
            self.latest_depth_m = depth_m
            self.latest_depth_ns = self.get_clock().now().nanoseconds
        except Exception as exc:
            self.get_logger().warning(f"Depth decode failed: {exc}")

    def _on_image(self, msg: Image) -> None:
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            self.get_logger().error(f"Image decode failed: {exc}")
            return

        now_ns = self.get_clock().now().nanoseconds
        agl = self.current_camera_xyz[2] - self.home_z_m

        res = analyze_hsv_severity(
            frame,
            yellow_lower=self.y_low,
            yellow_upper=self.y_high,
            red_lower=self.r_low,
            red_upper=self.r_high,
            min_ratio=self.min_ratio,
            high_conf_ratio=self.high_conf_ratio,
        )

        # Publish annotated live frame for dashboard
        try:
            ann_msg = self.bridge.cv2_to_imgmsg(res["annotated"], encoding="bgr8")
            ann_msg.header = msg.header
            self.annotated_pub.publish(ann_msg)
        except Exception:
            pass

        depth_fresh = (
            self.latest_depth_m is not None
            and (now_ns - self.latest_depth_ns) <= self.max_depth_age_ns
        )

        if not hasattr(self, "tall_obs_hits"):
            self.tall_obs_hits = {}
        if depth_fresh and agl >= 2.5:
            obs_cells = detect_tall_obstacles_from_depth(
                depth_m=self.latest_depth_m,
                camera_world_xyz=self.current_camera_xyz,
                home_z_m=self.home_z_m,
                yaw_rad=self.yaw_rad,
                hfov_rad=self.fallback_hfov_rad,
                roll_rad=self.roll_rad,
                pitch_rad=self.pitch_rad,
                intrinsics=self.camera_intrinsics,
            )
            if not hasattr(self, "tall_obs_zmax"):
                self.tall_obs_zmax = {}
            for pt in obs_cells:
                ox, oy = float(pt[0]), float(pt[1])
                oz = float(pt[2]) if len(pt) >= 3 else 4.5
                k = (ox, oy)
                self.tall_obs_hits[k] = self.tall_obs_hits.get(k, 0) + 1
                prev_z = self.tall_obs_zmax.get(k)
                self.tall_obs_zmax[k] = oz if prev_z is None else max(prev_z, oz)

        if res["detected"] and agl >= self.min_detection_agl_m:
            world_xyz = None
            if depth_fresh:
                world_xyz = estimate_world_xyz_from_depth(
                    mask=res["mask"],
                    depth_m=self.latest_depth_m,
                    camera_world_xyz=self.current_camera_xyz,
                    yaw_rad=self.yaw_rad,
                    hfov_rad=self.fallback_hfov_rad,
                    roll_rad=self.roll_rad,
                    pitch_rad=self.pitch_rad,
                    intrinsics=self.camera_intrinsics,
                )
            elif agl >= 1.8:
                synthetic_depth = np.full(res["mask"].shape[:2], max(0.5, agl - 0.5), dtype=np.float32)
                world_xyz = estimate_world_xyz_from_depth(
                    mask=res["mask"],
                    depth_m=synthetic_depth,
                    camera_world_xyz=self.current_camera_xyz,
                    yaw_rad=self.yaw_rad,
                    hfov_rad=self.fallback_hfov_rad,
                    roll_rad=self.roll_rad,
                    pitch_rad=self.pitch_rad,
                    intrinsics=self.camera_intrinsics,
                )

            in_crop_field = (
                world_xyz is not None
                and (-26.5 <= float(world_xyz[0]) <= 26.5)
                and (-46.5 <= float(world_xyz[1]) <= 6.5)
            )
            if in_crop_field:
                self.tracker.update(
                    world_xyz_m=world_xyz,
                    confidence=res["confidence"],
                    pixel_ratio=res["total_ratio"],
                    stamp_ns=now_ns,
                    severity=res["severity"],
                    color_label=res["color_label"],
                    spray_level=res["spray_level"],
                    spray_rate_ml_s=res["spray_rate_ml_s"],
                    spray_duration_s=res["spray_duration_s"],
                )

            if not hasattr(self, "area_mapper"):
                self.area_mapper = DiseaseAreaMapper(cell_m=0.5, merge_gap_m=1.5, min_cell_hits=2)
            depth_arg = self.latest_depth_m if depth_fresh else None
            if not in_crop_field:
                res["red_ratio"] = 0.0
                res["yellow_ratio"] = 0.0
            for sub_mask, ratio_val, sev_lbl, col_lbl, lvl_lbl, rate_v, dur_v in (
                (res.get("mask_red"), res["red_ratio"], "severe", "RED", "HIGH", 45.0, 4.0),
                (res.get("mask_yellow"), res["yellow_ratio"], "mild", "YELLOW", "MEDIUM", 25.0, 2.5),
            ):
                if sub_mask is not None and ratio_val >= 0.0025:
                    fp = estimate_footprint_from_mask(
                        mask=sub_mask,
                        depth_m=depth_arg,
                        camera_world_xyz=self.current_camera_xyz,
                        home_z_m=self.home_z_m,
                        canopy_height_m=0.85,
                        yaw_rad=self.yaw_rad,
                        hfov_rad=self.fallback_hfov_rad,
                        roll_rad=self.roll_rad,
                        pitch_rad=self.pitch_rad,
                        intrinsics=self.camera_intrinsics,
                    )
                    if fp is not None:
                        for patch in fp["patches"]:
                            self.area_mapper.update_patch(
                                patch=patch,
                                confidence=res["confidence"],
                                stamp_ns=now_ns,
                                severity=sev_lbl,
                                color_label=col_lbl,
                                spray_level=lvl_lbl,
                                spray_rate_ml_s=rate_v,
                                spray_duration_s=dur_v,
                            )

        if self.save_evidence and res["detected"] and not self.saved_once:
            self.saved_once = True
            cv2.imwrite(str(self.evidence_dir / "live_source.png"), frame)
            cv2.imwrite(str(self.evidence_dir / "live_mask.png"), res["mask"])
            cv2.imwrite(str(self.evidence_dir / "live_annotated.png"), res["annotated"])

        targets = self.tracker.get_confirmed_targets(
            camera_world_xyz=self.current_camera_xyz,
            source=f"rgbd:{self.camera_topic}",
        )

        out = String()
        out.data = json.dumps({
            "schema_version": 1,
            "mission_id": self.mission_id,
            "stamp_ns": now_ns,
            "frame_id": self.frame_id,
            "depth_ready": depth_fresh,
            "intrinsics_ready": self.camera_intrinsics is not None,
            "live_detection": {
                "detected": res["detected"],
                "severity": res["severity"],
                "color_label": res["color_label"],
                "spray_level": res["spray_level"],
                "spray_rate_ml_s": res["spray_rate_ml_s"],
                "red_ratio": res["red_ratio"],
                "yellow_ratio": res["yellow_ratio"],
                "confidence": res["confidence"],
            },
            "targets": targets,
            "disease_areas": self.area_mapper.get_confirmed_areas(min_hits=2) if hasattr(self, "area_mapper") else [],
            "tall_obstacles_xy": [[k[0], k[1]] for k, c in getattr(self, "tall_obs_hits", {}).items() if c >= 2][:120],
            "tall_obstacles_xyz": [
                [k[0], k[1], round(float(getattr(self, "tall_obs_zmax", {}).get(k, 4.5)), 2)]
                for k, c in getattr(self, "tall_obs_hits", {}).items()
                if c >= 2
            ][:160],
        }, ensure_ascii=False)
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
