"""Full S02 v1 ROS 2 <-> PX4 SITL Flight Adapter (Module B - Phong).

Publishes:
  - /drone/status
  - /motion/status
  - /environment/status
Subscribes:
  - /decision/command
  - /sim/fault_inject (optional JSON override for battery/weather/obstacle tests)
"""

import argparse
import asyncio
import json
import math
from pathlib import Path
from typing import Any, Dict, Optional, Tuple

import rclpy
from mavsdk_grpc import System
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String

SCENARIOS_DEFAULT = Path.home() / "drone-test-all/simulation/farm_5ha_project/config/scenarios.json"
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

        self.drone_pub = self.node.create_publisher(String, "/drone/status", 10)
        self.motion_pub = self.node.create_publisher(String, "/motion/status", 10)
        self.env_pub = self.node.create_publisher(String, "/environment/status", 10)
        self.node.create_subscription(String, "/decision/command", self._on_command, 10)
        self.node.create_subscription(String, "/sim/fault_inject", self._on_fault_inject, 10)

        self.connected = False
        self.position_valid = False
        self.failsafe_active = False
        self.in_air = False
        self.armed = False
        self.flight_mode = "UNKNOWN"
        self.battery_percent = float(args.battery_percent)
        self.override_battery: Optional[float] = None
        self.weather_safe = True
        self.obstacle_detected = False

        self.home_lat = 37.410686
        self.home_lon = -121.998269
        self.home_abs_alt = 38.20
        self.cur_lat = self.home_lat
        self.cur_lon = self.home_lon
        self.cur_rel_alt = 0.0

        self.latest_cmd: Optional[Dict[str, Any]] = None
        self.last_executed_sig: Optional[Tuple[Any, ...]] = None
        self.last_decision_id = 0
        self.motion_state = "ACCEPTED"
        self.waypoint_index = 0
        self.rtl_dispatched = False
        self.land_dispatched = False
        self.last_rtl_sent_ts = 0.0
        self.sortie_count = 0
        self.spray_count = 0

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
            async for bat in drone.telemetry.battery():
                if self.override_battery is None and math.isfinite(bat.remaining_percent):
                    pct = bat.remaining_percent * 100.0 if bat.remaining_percent <= 1.0 else bat.remaining_percent
                    self.battery_percent = round(max(0.0, min(100.0, pct)), 2)

        await asyncio.gather(watch_pos(), watch_air(), watch_armed(), watch_mode(), watch_battery())

    async def _execute_command(self, drone: System, cmd: Dict[str, Any]):
        action = str(cmd.get("action", "")).upper()
        decision_id = int(cmd.get("decision_id", 0))
        wp = cmd.get("target_waypoint")
        wp_sig = (round(wp["north_m"], 2), round(wp["east_m"], 2), round(wp["down_m"], 2)) if isinstance(wp, dict) else None
        sig = (action, wp_sig, cmd.get("target_id"))

        self.last_decision_id = decision_id
        if sig == self.last_executed_sig:
            return
        self.motion_state = "ACCEPTED"
        self._publish_motion()

        print(f"[B-EXEC] decision_id={decision_id} action={action} wp={wp_sig} target={cmd.get('target_id')}", flush=True)

        try:
            if action in ("CONTINUE_TO_WAYPOINT", "MOVE_TO_NEXT_WAYPOINT", "APPROACH_TARGET"):
                self.rtl_dispatched = False
                self.land_dispatched = False
                if not isinstance(wp, dict):
                    self.motion_state = "REJECTED"
                    self._publish_motion()
                    return
                if not self.armed:
                    await drone.action.arm()
                    print("ARM_ACCEPTED=1", flush=True)
                    await asyncio.sleep(0.5)
                if not self.in_air or self.cur_rel_alt < 2.5:
                    target_alt = max(4.0, abs(float(wp["down_m"])))
                    await drone.action.set_takeoff_altitude(target_alt)
                    await drone.action.takeoff()
                    for _ in range(120):
                        if self.in_air and self.cur_rel_alt >= 2.6:
                            break
                        await asyncio.sleep(0.25)
                    if self.cur_rel_alt < 2.5:
                        print(f"[B-RETRY] Climb incomplete (alt={self.cur_rel_alt:.2f}m), retrying next cycle...", flush=True)
                        self.last_executed_sig = None
                        return
                    print(f"AIRBORNE_CONFIRMED=1 alt={self.cur_rel_alt:.2f}m", flush=True)
                self.last_executed_sig = sig

                lat, lon, abs_alt = ned_offset_to_gps(
                    self.home_lat, self.home_lon, self.home_abs_alt,
                    float(wp["north_m"]), float(wp["east_m"]), float(wp["down_m"]),
                )
                self.waypoint_index += 1
                self.motion_state = "EXECUTING"
                self._publish_motion()
                try:
                    await drone.action.set_current_speed(11.0)
                except Exception:
                    pass
                await drone.action.goto_location(lat, lon, abs_alt, 0.0)

            elif action == "SPRAY_TARGET":
                self.last_executed_sig = sig
                if self.in_air:
                    await drone.action.hold()
                self.spray_count += 1
                self.motion_state = "EXECUTING"
                self._publish_motion()
                print(f"SPRAY_SIMULATED=1 count={self.spray_count} target_id={cmd.get('target_id')}", flush=True)
                await asyncio.sleep(1.5)
                self.motion_state = "SUCCEEDED"
                self._publish_motion()

            elif action == "HOLD_POSITION":
                self.last_executed_sig = sig
                if self.in_air:
                    await drone.action.hold()
                self.motion_state = "SUCCEEDED"
                self._publish_motion()
                print(f"HOLD_CONFIRMED=1 decision_id={decision_id}", flush=True)

            elif action == "RETURN_TO_LAUNCH":
                self.last_executed_sig = sig
                now_ts = asyncio.get_running_loop().time()
                if not self.rtl_dispatched or (self.in_air and self.flight_mode != "RETURN_TO_LAUNCH" and (now_ts - self.last_rtl_sent_ts) > 4.0):
                    self.rtl_dispatched = True
                    self.last_rtl_sent_ts = now_ts
                    self.motion_state = "EXECUTING"
                    self._publish_motion()
                    await drone.action.return_to_launch()
                    print(f"RTL_DISPATCHED=1 decision_id={decision_id} mode={self.flight_mode}", flush=True)

            elif action in ("LAND", "EMERGENCY"):
                self.last_executed_sig = sig
                if not self.land_dispatched:
                    self.land_dispatched = True
                    self.motion_state = "EXECUTING"
                    self._publish_motion()
                    await drone.action.land()
                    print(f"LAND_DISPATCHED=1 decision_id={decision_id}", flush=True)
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
        })

    def _publish_periodic(self):
        pose_enu = gps_to_world_enu(
            self.cur_lat, self.cur_lon, self.cur_rel_alt,
            self.home_lat, self.home_lon, self.home_enu,
        )
        bat = self.override_battery if self.override_battery is not None else self.battery_percent
        self._pub(self.drone_pub, {
            "schema_version": 1,
            "mission_id": self.mission_id,
            "stamp_ns": self._now_ns(),
            "connected": self.connected,
            "position_valid": self.position_valid,
            "failsafe_active": self.failsafe_active,
            "battery_percent": bat,
            "flight_mode": self.flight_mode,
            "home_world_enu_m": self.home_enu,
            "pose_world_enu": pose_enu,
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

        async for health in drone.telemetry.health():
            if health.is_global_position_ok and health.is_home_position_ok:
                break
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

        telem_task = asyncio.create_task(self._telemetry_tasks(drone))
        try:
            for _ in range(int(self.args.max_seconds * 10)):
                self.executor.spin_once(timeout_sec=0)
                self._publish_periodic()
                if self.latest_cmd is not None:
                    await self._execute_command(drone, self.latest_cmd)
                if (self.rtl_dispatched or self.land_dispatched) and not self.in_air and not self.armed:
                    pose_enu = gps_to_world_enu(
                        self.cur_lat, self.cur_lon, self.cur_rel_alt,
                        self.home_lat, self.home_lon, self.home_enu,
                    )
                    err = math.hypot(pose_enu[0] - self.home_enu[0], pose_enu[1] - self.home_enu[1])
                    if self.args.multi_sortie and self.sortie_count < 1:
                        self.sortie_count += 1
                        print(f"SORTIE_1_LANDED=1 HOME_ERROR_M={err:.3f} -> SIMULATING_BATTERY_RECHARGE_100%", flush=True)
                        for _ in range(30):
                            self.executor.spin_once(timeout_sec=0)
                            self._publish_periodic()
                            await asyncio.sleep(0.1)
                        self.override_battery = 100.0
                        self.rtl_dispatched = False
                        self.land_dispatched = False
                        self.last_executed_sig = None
                        self.motion_state = "ACCEPTED"
                        print("BATTERY_RECHARGED_100_PERCENT=1 -> RESUMING_SORTIE_2", flush=True)
                    else:
                        print(f"LANDING_CONFIRMED=1 DISARM_CONFIRMED=1 HOME_ERROR_M={err:.3f}", flush=True)
                        print("S02_FLIGHT_ADAPTER=PASS", flush=True)
                        break
                await asyncio.sleep(0.1)
        finally:
            telem_task.cancel()


def main():
    parser = argparse.ArgumentParser(description="S02 v1 PX4 Flight Adapter (Module B - Phong)")
    parser.add_argument("--mavsdk-server-address", default="127.0.0.1")
    parser.add_argument("--system-address", default="udpin://0.0.0.0:14540")
    parser.add_argument("--pad", choices=["main", "east"], default="east")
    parser.add_argument("--mission-id", default="approach-01")
    parser.add_argument("--battery-percent", type=float, default=88.0)
    parser.add_argument("--scenarios", default=str(SCENARIOS_DEFAULT))
    parser.add_argument("--max-seconds", type=float, default=600.0)
    parser.add_argument("--multi-sortie", action="store_true")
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
