from h_flight_task.mission import load_mission_config, waypoint_reached, yaw_to_quaternion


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
