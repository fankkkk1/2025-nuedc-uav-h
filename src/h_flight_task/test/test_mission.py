import math

import pytest

from h_flight_task.mission import (
    load_mission_config,
    quaternion_to_yaw,
    waypoint_reached,
    yaw_to_quaternion,
)


def test_load_mission_config():
    cfg = load_mission_config(
        {
            "mission": {
                "takeoff_altitude": 1.5,
                "waypoints": [
                    {"name": "start", "x": 0.0, "y": 0.0, "z": 1.5},
                    {"name": "next", "x": 1.0, "y": 0.0, "z": 1.5, "hold_sec": 0.5},
                ],
            }
        }
    )
    assert cfg.takeoff_altitude == 1.5
    assert len(cfg.waypoints) == 2
    assert cfg.waypoints[1].hold_sec == 0.5
    assert cfg.no_fly_zones == []


def test_waypoint_reached():
    cfg = load_mission_config(
        {"mission": {"acceptance_radius": 0.2, "waypoints": [{"x": 1, "y": 2, "z": 3}]}}
    )
    assert waypoint_reached((1.1, 2.0, 3.0), cfg.waypoints[0], cfg.acceptance_radius)
    assert not waypoint_reached((1.3, 2.0, 3.0), cfg.waypoints[0], cfg.acceptance_radius)


def test_yaw_to_quaternion_zero_yaw():
    qx, qy, qz, qw = yaw_to_quaternion(0.0)
    assert qx == 0.0
    assert qy == 0.0
    assert qz == 0.0
    assert qw == 1.0


@pytest.mark.parametrize("yaw_deg", [-180.0, -90.0, 0.0, 45.0, 90.0, 179.0])
def test_quaternion_to_yaw_round_trip(yaw_deg):
    yaw_rad = math.radians(yaw_deg)
    assert quaternion_to_yaw(*yaw_to_quaternion(yaw_rad)) == pytest.approx(yaw_rad)


def test_quaternion_to_yaw_rejects_zero_quaternion():
    with pytest.raises(ValueError, match="non-zero"):
        quaternion_to_yaw(0.0, 0.0, 0.0, 0.0)


def test_reject_waypoint_inside_no_fly_zone():
    with pytest.raises(ValueError, match="inside no-fly zone"):
        load_mission_config(
            {
                "map": {
                    "no_fly_zones": [
                        {"name": "block", "min_x": 0.0, "max_x": 2.0, "min_y": 0.0, "max_y": 2.0}
                    ]
                },
                "mission": {"waypoints": [{"name": "bad", "x": 1.0, "y": 1.0, "z": 1.0}]},
            }
        )


def test_reject_segment_crossing_no_fly_zone():
    with pytest.raises(ValueError, match="crosses no-fly zone"):
        load_mission_config(
            {
                "map": {
                    "no_fly_zones": [
                        {"name": "block", "min_x": 1.0, "max_x": 2.0, "min_y": 1.0, "max_y": 2.0}
                    ]
                },
                "mission": {
                    "waypoints": [
                        {"name": "before", "x": 0.0, "y": 1.5, "z": 1.0},
                        {"name": "after", "x": 3.0, "y": 1.5, "z": 1.0},
                    ]
                },
            }
        )
