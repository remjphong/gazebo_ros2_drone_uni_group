"""Data models and action names for Decision Module A."""

from dataclasses import dataclass
from typing import Any, Dict, Optional


CONTINUE_TO_WAYPOINT = "CONTINUE_TO_WAYPOINT"
MOVE_TO_NEXT_WAYPOINT = "MOVE_TO_NEXT_WAYPOINT"
APPROACH_TARGET = "APPROACH_TARGET"
SPRAY_TARGET = "SPRAY_TARGET"
HOLD_POSITION = "HOLD_POSITION"
RETURN_TO_LAUNCH = "RETURN_TO_LAUNCH"
LAND = "LAND"
EMERGENCY = "EMERGENCY"


@dataclass
class Decision:
    action: str
    priority: str
    reason: str
    target_waypoint: Optional[Dict[str, float]] = None
    request_replan: bool = False
    target_id: Optional[str] = None
    spray_active: bool = False

    def to_dict(self, decision_id: int) -> Dict[str, Any]:
        payload: Dict[str, Any] = {
            "decision_id": decision_id,
            "action": self.action,
            "priority": self.priority,
            "target_waypoint": self.target_waypoint,
            "reason": self.reason,
            "request_replan": self.request_replan,
            "spray_active": self.spray_active,
        }
        if self.target_id is not None:
            payload["target_id"] = self.target_id
        return payload
