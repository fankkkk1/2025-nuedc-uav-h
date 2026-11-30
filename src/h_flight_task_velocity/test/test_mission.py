import math
import unittest

from h_flight_task_velocity.mission import (
    Waypoint,
    limit_velocity_step,
    load_mission_config,
    quaternion_to_yaw,
    velocity_to_waypoint,
    waypoint_reached,
)


class MissionTest(unittest.TestCase):
    def test_load_velocity_config_defaults(self):
        config = load_mission_config(
            {"mission": {"waypoints": [{"x": 0.0, "y": 0.0, "z": 1.2}]}}
        )
        self.assertEqual(config.position_gain, 1.2)
        self.assertEqual(config.max_vertical_speed, 0.4)
        self.assertEqual(config.max_acceleration, 0.8)

    def test_velocity_points_at_waypoint_and_obeys_horizontal_limit(self):
        target = Waypoint("target", 3.0, 4.0, 0.0)
        velocity = velocity_to_waypoint(
            (0.0, 0.0, 0.0), target, 1.2, 0.8, 0.4
        )
        self.assertAlmostEqual(math.hypot(velocity[0], velocity[1]), 0.8)
        self.assertAlmostEqual(velocity[0], 0.48)
        self.assertAlmostEqual(velocity[1], 0.64)

    def test_velocity_slows_near_waypoint(self):
        target = Waypoint("target", 1.0, 0.0, 1.0)
        velocity = velocity_to_waypoint(
            (0.9, 0.0, 1.0), target, 1.2, 0.8, 0.4
        )
        self.assertAlmostEqual(velocity[0], 0.12)
        self.assertEqual(velocity[1:], (0.0, 0.0))

    def test_velocity_obeys_vertical_limit(self):
        target = Waypoint("takeoff", 0.0, 0.0, 2.0)
        velocity = velocity_to_waypoint(
            (0.0, 0.0, 0.0), target, 1.2, 0.8, 0.4
        )
        self.assertEqual(velocity, (0.0, 0.0, 0.4))

    def test_velocity_step_obeys_acceleration_limit(self):
        command = limit_velocity_step(
            (0.0, 0.0, 0.0), (0.8, 0.0, 0.0), 0.8, 0.05
        )
        self.assertAlmostEqual(command[0], 0.04)
        self.assertEqual(command[1:], (0.0, 0.0))

    def test_velocity_step_preserves_small_change(self):
        command = limit_velocity_step(
            (0.1, 0.2, 0.0), (0.11, 0.19, 0.0), 0.8, 0.05
        )
        self.assertEqual(command, (0.11, 0.19, 0.0))

    def test_waypoint_reached(self):
        target = Waypoint("target", 1.0, 2.0, 3.0)
        self.assertTrue(waypoint_reached((1.1, 2.0, 3.0), target, 0.2))
        self.assertFalse(waypoint_reached((1.3, 2.0, 3.0), target, 0.2))

    def test_quaternion_to_yaw_rejects_zero_quaternion(self):
        with self.assertRaisesRegex(ValueError, "non-zero"):
            quaternion_to_yaw(0.0, 0.0, 0.0, 0.0)

    def test_rejects_nonpositive_velocity_parameters(self):
        with self.assertRaisesRegex(ValueError, "cruise_speed"):
            load_mission_config(
                {
                    "mission": {
                        "cruise_speed": 0.0,
                        "waypoints": [{"x": 0.0, "y": 0.0, "z": 1.2}],
                    }
                }
            )


if __name__ == "__main__":
    unittest.main()
