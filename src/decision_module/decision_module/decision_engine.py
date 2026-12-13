"""Pure decision logic for Decision Module A (S02 v1 compliant)."""

import math
from typing import Any, Dict, List, Optional
from .decision_types import (
    Decision,
    CONTINUE_TO_WAYPOINT,
    MOVE_TO_NEXT_WAYPOINT,
    APPROACH_TARGET,
    SPRAY_TARGET,
    HOLD_POSITION,
    RETURN_TO_LAUNCH,
    LAND,
    EMERGENCY,
)
from .safety_manager import (
    battery_is_low_for_return,
    has_valid_position,
    validate_waypoint,
)


def _enu_to_ned_offset(
    target_enu: List[float], home_enu: List[float], spray_alt_m: float = 3.0
) -> Dict[str, float]:
    north_m = round(float(target_enu[1]) - float(home_enu[1]), 3)
    east_m = round(float(target_enu[0]) - float(home_enu[0]), 3)
    down_m = round(-abs(float(spray_alt_m)), 3)
    return {"north_m": north_m, "east_m": east_m, "down_m": down_m}


class DecisionEngine:
    def __init__(self, params: Optional[Dict[str, Any]] = None):
        self.params = params or {}

    def decide(
        self,
        drone: Dict[str, Any],
        navigation: Dict[str, Any],
        environment: Dict[str, Any],
        motion: Optional[Dict[str, Any]] = None,
        perception: Optional[Dict[str, Any]] = None,
    ) -> Decision:
        motion = motion or {}
        min_conf = float(self.params.get("min_target_confidence", 0.70))
        spray_radius_m = float(self.params.get("spray_arrive_radius_m", 2.0))
        spray_alt_m = float(self.params.get("spray_altitude_m", 3.0))

        # 1. Active failsafe.
        if drone.get("failsafe_active") is True:
            return Decision(EMERGENCY, "CRITICAL", "PX4 reports an active failsafe.")

        # 2. Connection check.
        if drone.get("connected") is not True:
            return Decision(HOLD_POSITION, "CRITICAL", "Drone connection is not confirmed.")

        position_ok = has_valid_position(drone, navigation)

        # 3. Battery check (energy policy for return distance).
        if battery_is_low_for_return(drone, navigation, self.params):
            if position_ok:
                return Decision(RETURN_TO_LAUNCH, "HIGH", "Battery is below return cost + reserve.")
            return Decision(LAND, "CRITICAL", "Battery is low and position is invalid.")

        # 4. GPS and position check.
        if not position_ok:
            return Decision(HOLD_POSITION, "HIGH", "GPS or drone position is invalid.")

        # 5. Weather check (independent from /perception/targets).
        if environment.get("weather_safe") is False:
            return Decision(RETURN_TO_LAUNCH, "HIGH", "Weather conditions are unsafe.")

        # 6. Motion execution check.
        if str(motion.get("state", "")).upper() == "FAILED":
            return Decision(HOLD_POSITION, "HIGH", "Motion module reported execution failure.")

        # 7. Obstacle / NO_PATH handling.
        if environment.get("obstacle_detected") is True:
            return Decision(
                HOLD_POSITION, "HIGH", "Obstacle detected. Request replan.", request_replan=True
            )

        nav_status = navigation.get("status", "OK")
        if nav_status == "NO_PATH" or navigation.get("path_valid") is False or navigation.get("replan_required") is True:
            return Decision(
                HOLD_POSITION, "HIGH", "Route may be blocked. Request Module C to replan.", request_replan=True
            )

        # 8. Perception target check (/perception/targets or fallback environment.targets).
        if perception is not None:
            targets = perception.get("targets") or []
        else:
            targets = environment.get("targets") or []

        valid_targets = [
            t for t in targets
            if isinstance(t, dict) and float(t.get("confidence", 0.0)) >= min_conf
        ]

        waypoint = navigation.get("next_waypoint")
        waypoints_list = navigation.get("waypoints_world_enu_m")

        # 9. Valid target (>= 0.70): approach or simulated spray.
        if valid_targets:
            best = max(valid_targets, key=lambda t: float(t.get("confidence", 0.0)))
            target_id = str(best.get("target_id", "unknown-target"))
            conf = float(best.get("confidence", 0.0))
            target_xyz = best.get("world_xyz_m")
            home_xyz = drone.get("home_world_enu_m")
            pose_xyz = drone.get("pose_world_enu")

            target_ned = waypoint if validate_waypoint(waypoint) else None
            if target_ned is None and isinstance(target_xyz, list) and len(target_xyz) >= 3 and isinstance(home_xyz, list) and len(home_xyz) >= 3:
                target_ned = _enu_to_ned_offset(target_xyz, home_xyz, spray_alt_m)

            arrived_target = bool(navigation.get("waypoint_reached"))
            if not arrived_target and isinstance(target_xyz, list) and len(target_xyz) >= 2 and isinstance(pose_xyz, list) and len(pose_xyz) >= 2:
                horiz_dist = math.hypot(float(target_xyz[0]) - float(pose_xyz[0]), float(target_xyz[1]) - float(pose_xyz[1]))
                if horiz_dist <= spray_radius_m:
                    arrived_target = True

            if arrived_target:
                return Decision(
                    SPRAY_TARGET,
                    "NORMAL",
                    f"Target {target_id} valid (confidence={conf:.2f} >= {min_conf:.2f}). Simulated spraying active.",
                    target_waypoint=target_ned,
                    target_id=target_id,
                    spray_active=True,
                )
            return Decision(
                APPROACH_TARGET,
                "NORMAL",
                f"Target {target_id} valid (confidence={conf:.2f} >= {min_conf:.2f}). Approaching target.",
                target_waypoint=target_ned,
                target_id=target_id,
                spray_active=False,
            )

        # 10. Low confidence targets (< 0.70): reject spraying and hold position.
        if targets and not valid_targets:
            return Decision(
                HOLD_POSITION,
                "HIGH",
                f"All targets below confidence {min_conf:.2f}. No spraying.",
            )

        # 11. Route completion -> RETURN_TO_LAUNCH (S02 rule: waypoints_world_enu_m == []).
        if isinstance(waypoints_list, list) and len(waypoints_list) == 0 and nav_status == "OK":
            return Decision(
                RETURN_TO_LAUNCH,
                "NORMAL",
                "All waypoints completed (waypoints_world_enu_m empty). Returning to launch.",
            )

        # 12. Waypoint validation.
        if not validate_waypoint(waypoint):
            return Decision(HOLD_POSITION, "HIGH", "Navigation module has not supplied a valid waypoint.")

        # 13. Waypoint reached -> advance.
        if navigation.get("waypoint_reached") is True:
            return Decision(MOVE_TO_NEXT_WAYPOINT, "NORMAL", "Current waypoint reached.", target_waypoint=waypoint)

        # 14. Normal flight along planned route.
        return Decision(CONTINUE_TO_WAYPOINT, "NORMAL", "Navigation is valid. Continue to waypoint.", target_waypoint=waypoint)
