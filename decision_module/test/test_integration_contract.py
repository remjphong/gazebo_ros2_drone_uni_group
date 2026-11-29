import unittest
from decision_module.decision_engine import DecisionEngine

class TestIntegrationContract(unittest.TestCase):
    def setUp(self):
        self.params = {
            "battery_return_threshold_percent": 25.0,
            "battery_percent_per_meter": 0.05,
            "battery_reserve_percent": 10.0,
        }
        self.engine = DecisionEngine(self.params)
        self.drone = {
            "connected": True, "battery_percent": 80.0,
            "position_valid": True, "failsafe_active": False,
        }
        self.navigation = {
            "gps_valid": True, "path_valid": True, "replan_required": False,
            "status": "OK", "return_distance_m": 100.0,
            "next_waypoint": {"north_m": 10.0, "east_m": 8.0, "down_m": -3.0},
        }
        self.environment = {"obstacle_detected": False, "weather_safe": True, "targets": []}

    def test_no_path(self):
        self.navigation["status"] = "NO_PATH"
        self.navigation["path_valid"] = False
        result = self.engine.decide(self.drone, self.navigation, self.environment)
        self.assertEqual(result.action, "HOLD_POSITION")
        self.assertTrue(result.request_replan)

    def test_empty_targets(self):
        self.environment["targets"] = []
        result = self.engine.decide(self.drone, self.navigation, self.environment)
        self.assertEqual(result.action, "CONTINUE_TO_WAYPOINT")

    def test_low_confidence_targets(self):
        self.environment["targets"] = [{"target_id": "t1", "confidence": 0.50}]
        result = self.engine.decide(self.drone, self.navigation, self.environment)
        self.assertEqual(result.action, "HOLD_POSITION")
        self.assertIn("confidence", result.reason)

    def test_low_battery_for_return(self):
        self.drone["battery_percent"] = 12.0
        result = self.engine.decide(self.drone, self.navigation, self.environment)
        self.assertEqual(result.action, "RETURN_TO_LAUNCH")

    def test_sufficient_battery_for_return(self):
        self.drone["battery_percent"] = 20.0
        result = self.engine.decide(self.drone, self.navigation, self.environment)
        self.assertNotEqual(result.action, "RETURN_TO_LAUNCH")

if __name__ == "__main__":
    unittest.main()
