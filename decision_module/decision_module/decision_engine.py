"""Pure decision logic for Decision Module A."""

from typing import Any, Dict, Optional
from .decision_types import (
    Decision, CONTINUE_TO_WAYPOINT, MOVE_TO_NEXT_WAYPOINT,
    HOLD_POSITION, RETURN_TO_LAUNCH, LAND, EMERGENCY,
)
from .safety_manager import (
    battery_is_low_for_return, has_valid_position, validate_waypoint,
)


class DecisionEngine:
    def __init__(self, params: Optional[Dict[str, Any]] = None):
        self.params = params or {}

    def decide(
        self,
        drone: Dict[str, Any],
        navigation: Dict[str, Any],
        environment: Dict[str, Any],
        motion: Optional[Dict[str, Any]] = None,
    ) -> Decision:
        motion = motion or {}

        # 1. Active failsafe.
        if drone.get("failsafe_active") is True:
            return Decision(EMERGENCY, "CRITICAL", "PX4 reports an active failsafe.")

        # 2. Connection check.
        if drone.get("connected") is not True:
            return Decision(HOLD_POSITION, "CRITICAL", "Drone connection is not confirmed.")

        position_ok = has_valid_position(drone, navigation)

        # 3. Battery check (uses energy policy for return distance).
        if battery_is_low_for_return(drone, navigation, self.params):
            if position_ok:
                return Decision(RETURN_TO_LAUNCH, "HIGH", "Battery is below return cost + reserve.")
            return Decision(LAND, "CRITICAL", "Battery is low and position is invalid.")

        # 4. GPS and position check.
        if not position_ok:
            return Decision(HOLD_POSITION, "HIGH", "GPS or drone position is invalid.")

        # 5. Weather check.
        if environment.get("weather_safe") is False:
            return Decision(RETURN_TO_LAUNCH, "HIGH", "Weather conditions are unsafe.")

        # 6. Motion execution check.
        if str(motion.get("state", "")).upper() == "FAILED":
            return Decision(HOLD_POSITION, "HIGH", "Motion module reported execution failure.")

        # 7. NO_PATH handling from C.
        nav_status = navigation.get("status", "OK")
        if nav_status == "NO_PATH" or navigation.get("path_valid") is False or navigation.get("replan_required") is True:
            return Decision(
                HOLD_POSITION, "HIGH", "Route may be blocked. Request Module C to replan.", request_replan=True
            )

        # 8. Target check (confidence < 0.70 or empty).
        targets = environment.get("targets", [])
        if environment.get("obstacle_detected") is True:
            return Decision(
                HOLD_POSITION, "HIGH", "Obstacle detected. Request replan.", request_replan=True
            )
            
        valid_targets = [t for t in targets if t.get("confidence", 0.0) >= 0.70]
        if not valid_targets and targets:
            return Decision(HOLD_POSITION, "HIGH", "All targets below confidence 0.70. No spraying.")

        # 9. Waypoint validation.
        waypoint = navigation.get("next_waypoint")
        if not validate_waypoint(waypoint):
            if valid_targets:
                return Decision(HOLD_POSITION, "NORMAL", "Reached target zone, holding for spray.")
            return Decision(HOLD_POSITION, "HIGH", "Navigation module has not supplied a valid waypoint.")

        # 10. Waypoint reached.
        if navigation.get("waypoint_reached") is True:
            return Decision(MOVE_TO_NEXT_WAYPOINT, "NORMAL", "Current waypoint reached.", target_waypoint=waypoint)

        # 11. Normal decision.
        return Decision(CONTINUE_TO_WAYPOINT, "NORMAL", "Navigation is valid. Continue to waypoint.", target_waypoint=waypoint)
