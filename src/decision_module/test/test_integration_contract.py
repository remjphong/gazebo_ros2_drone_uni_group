import unittest
from decision_module.decision_engine import DecisionEngine


class TestIntegrationContract(unittest.TestCase):
    def setUp(self):
        self.engine = DecisionEngine({
            "battery_percent_per_meter": 0.05,
            "battery_reserve_percent": 10.0,
            "min_target_confidence": 0.70,
        })
        self.drone = {"connected": True, "position_valid": True, "battery_percent": 50.0}
        self.navigation = {
            "status": "OK",
            "gps_valid": True,
            "path_valid": True,
            "next_waypoint": {"north_m": 10.0, "east_m": 5.0, "down_m": -5.0},
            "return_distance_m": 200.0,
        }
        self.environment = {"weather_safe": True, "obstacle_detected": False}

    def test_low_battery_for_return(self):
        self.drone["battery_percent"] = 20.0
        result = self.engine.decide(self.drone, self.navigation, self.environment)
        self.assertEqual(result.action, "RETURN_TO_LAUNCH")

    def test_sufficient_battery_for_return(self):
        self.drone["battery_percent"] = 25.0
        result = self.engine.decide(self.drone, self.navigation, self.environment)
        self.assertEqual(result.action, "CONTINUE_TO_WAYPOINT")

    def test_no_path(self):
        self.navigation["status"] = "NO_PATH"
        result = self.engine.decide(self.drone, self.navigation, self.environment)
        self.assertEqual(result.action, "HOLD_POSITION")
        self.assertTrue(result.request_replan)

    def test_low_confidence_targets(self):
        self.environment["targets"] = [{"target_id": "t1", "confidence": 0.50}]
        result = self.engine.decide(self.drone, self.navigation, self.environment)
        self.assertEqual(result.action, "HOLD_POSITION")

    def test_empty_targets(self):
        self.environment["targets"] = []
        result = self.engine.decide(self.drone, self.navigation, self.environment)
        self.assertEqual(result.action, "CONTINUE_TO_WAYPOINT")

    def test_valid_target_approach_and_spray(self):
        self.drone["home_world_enu_m"] = [54.0, -165.0, 0.35]
        self.drone["pose_world_enu"] = [54.0, -165.0, 5.0]
        self.navigation["next_waypoint"] = None
        perception = {
            "targets": [
                {"target_id": "crop_severe_r03_c16", "confidence": 0.88, "world_xyz_m": [65.0, -90.0, 0.0]}
            ]
        }
        res_approach = self.engine.decide(self.drone, self.navigation, self.environment, perception=perception)
        self.assertEqual(res_approach.action, "APPROACH_TARGET")
        self.assertEqual(res_approach.target_id, "crop_severe_r03_c16")
        self.assertFalse(res_approach.spray_active)

        self.drone["pose_world_enu"] = [65.0, -90.0, 3.0]
        res_spray = self.engine.decide(self.drone, self.navigation, self.environment, perception=perception)
        self.assertEqual(res_spray.action, "SPRAY_TARGET")
        self.assertTrue(res_spray.spray_active)

    def test_route_finished_triggers_rtl(self):
        self.navigation["waypoints_world_enu_m"] = []
        self.navigation["next_waypoint"] = None
        res = self.engine.decide(self.drone, self.navigation, self.environment, perception={"targets": []})
        self.assertEqual(res.action, "RETURN_TO_LAUNCH")


if __name__ == "__main__":
    unittest.main()
