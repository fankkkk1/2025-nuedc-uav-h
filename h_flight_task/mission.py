from dataclasses import dataclass
import math
from typing import Any, Dict, Iterable, List, Optional


@dataclass(frozen=True)
class Waypoint:
    name: str
    x: float
    y: float
    z: float
    yaw_deg: float = 0.0
    hold_sec: float = 0.0


@dataclass(frozen=True)
class MissionConfig:
    takeoff_altitude: float
    cruise_speed: float
    acceptance_radius: float
    yaw_acceptance_deg: float
    setpoint_rate_hz: float
    offboard_setpoint_warmup_sec: float
    auto_land_after_mission: bool
    waypoints: List[Waypoint]


def _require_number(data: Dict[str, Any], key: str) -> float:
    value = data.get(key)
    if not isinstance(value, (int, float)):
        raise ValueError(f"'{key}' must be a number")
    return float(value)


def load_mission_config(data: Dict[str, Any]) -> MissionConfig:
    mission = data.get("mission", {})
    if not isinstance(mission, dict):
        raise ValueError("'mission' must be a mapping")

    waypoints_raw = mission.get("waypoints", [])
    if not isinstance(waypoints_raw, list) or not waypoints_raw:
        raise ValueError("'mission.waypoints' must be a non-empty list")

    waypoints = [_parse_waypoint(item, idx) for idx, item in enumerate(waypoints_raw)]
    return MissionConfig(
        takeoff_altitude=float(mission.get("takeoff_altitude", waypoints[0].z)),
        cruise_speed=float(mission.get("cruise_speed", 0.8)),
        acceptance_radius=float(mission.get("acceptance_radius", 0.18)),
        yaw_acceptance_deg=float(mission.get("yaw_acceptance_deg", 12.0)),
        setpoint_rate_hz=float(mission.get("setpoint_rate_hz", 20.0)),
        offboard_setpoint_warmup_sec=float(mission.get("offboard_setpoint_warmup_sec", 2.0)),
        auto_land_after_mission=bool(mission.get("auto_land_after_mission", True)),
        waypoints=waypoints,
    )


def _parse_waypoint(item: Any, idx: int) -> Waypoint:
    if not isinstance(item, dict):
        raise ValueError(f"waypoint {idx} must be a mapping")
    return Waypoint(
        name=str(item.get("name", f"wp_{idx:02d}")),
        x=_require_number(item, "x"),
        y=_require_number(item, "y"),
        z=_require_number(item, "z"),
        yaw_deg=float(item.get("yaw_deg", 0.0)),
        hold_sec=float(item.get("hold_sec", 0.0)),
    )


def distance_xyz(a: Iterable[float], b: Iterable[float]) -> float:
    ax, ay, az = a
    bx, by, bz = b
    return math.sqrt((ax - bx) ** 2 + (ay - by) ** 2 + (az - bz) ** 2)


def yaw_to_quaternion(yaw_rad: float) -> tuple[float, float, float, float]:
    half = yaw_rad * 0.5
    return (0.0, 0.0, math.sin(half), math.cos(half))


def waypoint_reached(
    current_xyz: Optional[Iterable[float]],
    target: Waypoint,
    acceptance_radius: float,
) -> bool:
    if current_xyz is None:
        return False
    return distance_xyz(current_xyz, (target.x, target.y, target.z)) <= acceptance_radius
