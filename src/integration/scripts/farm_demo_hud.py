"""Real-time Ground Control Station HUD for Drone Farm 5ha SITL Integration."""

import argparse
import csv
import json
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

try:
    import tkinter as tk
    HAS_TK = True
except Exception:
    HAS_TK = False


class FarmDemoHud(Node):
    def __init__(self, snapshot_path: str):
        super().__init__("farm_demo_hud")
        self.bridge = CvBridge()
        self.snapshot_path = Path(snapshot_path)
        self.snapshot_path.parent.mkdir(parents=True, exist_ok=True)

        base = Path.home() / "drone-test-all/simulation/farm_5ha_project/config"
        self.crops = self._load_crops(base / "crop_ground_truth.csv")
        self.obstacles = self._load_obstacles(base / "collision_geometry.csv")

        self.latest_frame = None
        self.drone = {}
        self.nav = {}
        self.perc = {}
        self.cmd = {}
        self.trail = deque(maxlen=1200)
        self.sprayed_pts = []
        self.has_drone_cam = False
        self.tick_count = 0

        self.create_subscription(Image, "/farm_5ha/reference/image", self._on_img, 10)
        self.create_subscription(
            Image,
            "/world/farm_5ha_project/model/x500_lidar_cam_0/link/camera_link/sensor/camera/image",
            self._on_drone_img,
            10,
        )
        self.create_subscription(String, "/drone/status", lambda m: self._on_json("drone", m), 10)
        self.create_subscription(String, "/navigation/status", lambda m: self._on_json("nav", m), 10)
        self.create_subscription(String, "/perception/targets", lambda m: self._on_json("perc", m), 10)
        self.create_subscription(String, "/decision/command", lambda m: self._on_json("cmd", m), 10)
        self.fault_pub = self.create_publisher(String, "/sim/fault_inject", 10)

        self.root = None
        self.tk_label = None
        if HAS_TK:
            try:
                self.root = tk.Tk()
                self.root.title("Drone Farm 5ha - Ground Control Station (A+B+C+D)")
                self.tk_label = tk.Label(self.root)
                self.tk_label.pack()
                self.root.bind("b", lambda _e: self._inject_battery(11.0))
                self.root.bind("r", lambda _e: self._inject_battery(88.0))
                self.root.bind("q", lambda _e: rclpy.shutdown())
            except Exception:
                self.root = None

        self.timer = self.create_timer(0.25, self._render)
        self.get_logger().info(f"Ground Control HUD started (tk_gui={self.root is not None}, snapshot={self.snapshot_path}).")

    def _inject_battery(self, pct: float):
        m = String()
        m.data = json.dumps({"battery_percent": pct})
        self.fault_pub.publish(m)
        self.get_logger().warning(f"Injected battery_percent={pct}%")

    def _load_crops(self, path: Path):
        out = []
        if path.exists():
            with path.open("r", encoding="utf-8") as f:
                for row in csv.DictReader(f):
                    out.append((row["class"].strip(), float(row["x_east_m"]), float(row["y_north_m"])))
        return out

    def _load_obstacles(self, path: Path):
        out = []
        if path.exists():
            with path.open("r", encoding="utf-8") as f:
                for row in csv.DictReader(f):
                    m = row["model"].strip()
                    if m in ("surrounding_land", "parcel_exactly_5ha") or m.startswith("crop_"):
                        continue
                    if float(row["z_up_m"]) + 0.5 * float(row["aabb_size_z_m"]) >= 1.5:
                        out.append((float(row["x_east_m"]), float(row["y_north_m"]), float(row["aabb_size_x_m"]), float(row["aabb_size_y_m"])))
        return out

    def _on_img(self, msg: Image):
        if not self.has_drone_cam:
            self.latest_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")

    def _on_drone_img(self, msg: Image):
        self.has_drone_cam = True
        self.latest_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")

    def _on_json(self, slot: str, msg: String):
        try:
            data = json.loads(msg.data)
            setattr(self, slot, data)
            if slot == "drone" and isinstance(data.get("pose_world_enu"), list):
                self.trail.append(tuple(data["pose_world_enu"][:2]))
            if slot == "cmd" and data.get("spray_active") and isinstance(self.drone.get("pose_world_enu"), list):
                pt = tuple(self.drone["pose_world_enu"][:2])
                if not self.sprayed_pts or (abs(self.sprayed_pts[-1][0] - pt[0]) > 4.0 or abs(self.sprayed_pts[-1][1] - pt[1]) > 4.0):
                    self.sprayed_pts.append(pt)
        except Exception:
            pass

    def _w2px(self, x_east: float, y_north: float):
        px = int(20 + (x_east + 140.0) / 270.0 * 500.0)
        py = int(560 - (y_north + 185.0) / 320.0 * 540.0)
        return px, py

    def _render(self):
        self.tick_count += 1
        cam_pane = np.zeros((580, 640, 3), dtype=np.uint8)
        cam_pane[:] = (24, 28, 32)
        if self.latest_frame is not None:
            resized = cv2.resize(self.latest_frame, (640, 480))
            hsv = cv2.cvtColor(resized, cv2.COLOR_BGR2HSV)
            m1 = cv2.inRange(hsv, np.array([15, 100, 100]), np.array([35, 255, 255]))
            m2 = cv2.inRange(hsv, np.array([0, 100, 100]), np.array([15, 255, 255]))
            mask = cv2.bitwise_or(m1, m2)
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for c in contours:
                if cv2.contourArea(c) >= 25:
                    x, y, w, h = cv2.boundingRect(c)
                    cv2.rectangle(resized, (x, y), (x + w, y + h), (0, 0, 255), 2)
            cam_pane[0:480, 0:640] = resized
        else:
            cv2.putText(cam_pane, "GAZEBO RGB STREAM ACTIVE", (140, 240), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (180, 220, 180), 2)

        action = self.cmd.get("action", "INIT")
        spray = self.cmd.get("spray_active", False)
        bat = self.drone.get("battery_percent", 0.0)
        pose = self.drone.get("pose_world_enu", [0.0, 0.0, 0.0])
        targets = self.perc.get("targets") or []
        cmd_tid = self.cmd.get("target_id")
        t_str = f"{cmd_tid}" if cmd_tid else (f"{targets[0]['target_id']} (conf={targets[0]['confidence']:.2f})" if targets else "None")

        cv2.rectangle(cam_pane, (0, 480), (640, 580), (18, 22, 26), -1)
        act_color = (0, 220, 255) if spray else ((0, 120, 255) if "RTL" in action or "HOLD" in action else (80, 230, 120))
        cv2.putText(cam_pane, f"FSM ACTION: {action}", (14, 512), cv2.FONT_HERSHEY_SIMPLEX, 0.72, act_color, 2)
        cv2.putText(cam_pane, f"TARGET: {t_str} | SPRAY: {'ACTIVE' if spray else 'OFF'}", (14, 540), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (230, 230, 230), 1)
        cv2.putText(cam_pane, f"BAT: {bat:.1f}% | ENU: ({pose[0]:.1f}, {pose[1]:.1f}, {pose[2]:.1f})m | [B]=LowBat [Q]=Quit", (14, 566), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (170, 210, 240), 1)

        map_pane = np.zeros((580, 540, 3), dtype=np.uint8)
        map_pane[:] = (28, 38, 28)
        p1 = self._w2px(-100.0, 125.0)
        p2 = self._w2px(100.0, -125.0)
        cv2.rectangle(map_pane, p1, p2, (52, 72, 48), -1)
        cv2.rectangle(map_pane, p1, p2, (110, 160, 110), 2)

        for cls, cx, cy in self.crops:
            px, py = self._w2px(cx, cy)
            col = (40, 150, 55) if cls == "healthy" else ((0, 180, 240) if cls == "mild" else (30, 50, 230))
            cv2.circle(map_pane, (px, py), 2, col, -1)

        for ox, oy, sx, sy in self.obstacles:
            a = self._w2px(ox - sx * 0.5, oy + sy * 0.5)
            b = self._w2px(ox + sx * 0.5, oy - sy * 0.5)
            cv2.rectangle(map_pane, a, b, (40, 110, 210), -1)

        wps = self.nav.get("waypoints_world_enu_m") or []
        prev = self._w2px(pose[0], pose[1])
        for wp in wps:
            nxt = self._w2px(wp[0], wp[1])
            cv2.line(map_pane, prev, nxt, (255, 220, 60), 2)
            cv2.circle(map_pane, nxt, 4, (255, 220, 60), -1)
            prev = nxt

        if len(self.trail) >= 2:
            pts = np.array([self._w2px(x, y) for x, y in self.trail], dtype=np.int32)
            cv2.polylines(map_pane, [pts], False, (240, 240, 240), 2)

        home = self.drone.get("home_world_enu_m", [54.0, -165.0, 0.35])
        hx, hy = self._w2px(home[0], home[1])
        cv2.drawMarker(map_pane, (hx, hy), (255, 255, 255), cv2.MARKER_CROSS, 12, 2)

        for sx, sy in self.sprayed_pts:
            spx, spy = self._w2px(sx, sy)
            cv2.circle(map_pane, (spx, spy), 12, (60, 240, 120), 2)

        dx, dy = self._w2px(pose[0], pose[1])
        cv2.circle(map_pane, (dx, dy), 7, (255, 255, 0), -1)
        if spray:
            cv2.circle(map_pane, (dx, dy), 18, (0, 230, 255), 2)

        cv2.putText(map_pane, f"5HA FARM RADAR | MISSION: {self.cmd.get('mission_id', 'init')}", (16, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (240, 240, 240), 2)

        canvas = np.hstack([cam_pane, map_pane])
        if self.tick_count % 10 == 0 or spray:
            cv2.imwrite(str(self.snapshot_path), canvas)

        if self.root is not None and self.tk_label is not None:
            try:
                rgb = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB)
                ppm = f"P6 {rgb.shape[1]} {rgb.shape[0]} 255\n".encode("ascii") + rgb.tobytes()
                img = tk.PhotoImage(data=ppm)
                self.tk_label.configure(image=img)
                self.tk_label.image = img
                self.root.update_idletasks()
                self.root.update()
            except Exception:
                self.root = None


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--snapshot", default="/tmp/hud_snapshot.png")
    args, _ = parser.parse_known_args()
    rclpy.init()
    node = FarmDemoHud(args.snapshot)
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
