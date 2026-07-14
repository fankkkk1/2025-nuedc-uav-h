from dataclasses import dataclass
import math
from typing import Any, Dict, Iterable, List, Optional, Tuple


@dataclass(frozen=True)
class Waypoint:
    name: str
    x: float
    y: float
    z: float
    yaw_deg: float = 0.0
    hold_sec: float = 0.0


@dataclass(frozen=True)
class NoFlyZone:
    name: str
    min_x: float
    max_x: float
    min_y: float
    max_y: float
    margin_m: float = 0.0

    @property
    def guarded_min_x(self) -> float:
        return self.min_x - self.margin_m

    @property
    def guarded_max_x(self) -> float:
        return self.max_x + self.margin_m

    @property
    def guarded_min_y(self) -> float:
        return self.min_y - self.margin_m

    @property
    def guarded_max_y(self) -> float:
        return self.max_y + self.margin_m


@dataclass(frozen=True)
class MissionConfig:
    takeoff_altitude: float
    cruise_speed: float
    acceptance_radius: float
    yaw_acceptance_deg: float
    setpoint_rate_hz: float
    offboard_setpoint_warmup_sec: float
    auto_land_after_mission: bool
    position_gain: float
    max_vertical_speed: float
    max_acceleration: float
    waypoints: List[Waypoint]
    no_fly_zones: List[NoFlyZone]


def _require_number(data: Dict[str, Any], key: str) -> float:
    value = data.get(key)
    if not isinstance(value, (int, float)):
        raise ValueError(f"'{key}' must be a number")
    return float(value)


def _positive(value: float, key: str) -> float:
    if value <= 0.0:
        raise ValueError(f"'{key}' must be greater than zero")
    return value


def load_mission_config(data: Dict[str, Any]) -> MissionConfig:
    mission = data.get("mission", {})
    if not isinstance(mission, dict):
        raise ValueError("'mission' must be a mapping")

    waypoints_raw = mission.get("waypoints", [])
    if not isinstance(waypoints_raw, list) or not waypoints_raw:
        raise ValueError("'mission.waypoints' must be a non-empty list")

    waypoints = [_parse_waypoint(item, idx) for idx, item in enumerate(waypoints_raw)]
    no_fly_zones = _parse_no_fly_zones(data.get("map", {}))
    validate_mission_safety(waypoints, no_fly_zones)

    acceptance_radius = _positive(
        float(mission.get("acceptance_radius", 0.18)), "mission.acceptance_radius"
    )
    cruise_speed = _positive(
        float(mission.get("cruise_speed", 0.8)), "mission.cruise_speed"
    )
    return MissionConfig(
        takeoff_altitude=float(mission.get("takeoff_altitude", waypoints[0].z)),
        cruise_speed=cruise_speed,
        acceptance_radius=acceptance_radius,
        yaw_acceptance_deg=float(mission.get("yaw_acceptance_deg", 12.0)),
        setpoint_rate_hz=_positive(
            float(mission.get("setpoint_rate_hz", 20.0)), "mission.setpoint_rate_hz"
        ),
        offboard_setpoint_warmup_sec=float(
            mission.get("offboard_setpoint_warmup_sec", 2.0)
        ),
        auto_land_after_mission=bool(mission.get("auto_land_after_mission", True)),
        position_gain=_positive(
            float(mission.get("position_gain", 1.2)), "mission.position_gain"
        ),
        max_vertical_speed=_positive(
            float(mission.get("max_vertical_speed", 0.4)),
            "mission.max_vertical_speed",
        ),
        max_acceleration=_positive(
            float(mission.get("max_acceleration", 0.8)), "mission.max_acceleration"
        ),
        waypoints=waypoints,
        no_fly_zones=no_fly_zones,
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


def _parse_no_fly_zones(map_data: Any) -> List[NoFlyZone]:
    if not isinstance(map_data, dict):
        return []
    zones_raw = map_data.get("no_fly_zones", [])
    if zones_raw is None:
        return []
    if not isinstance(zones_raw, list):
        raise ValueError("'map.no_fly_zones' must be a list")
    return [_parse_no_fly_zone(item, idx) for idx, item in enumerate(zones_raw)]


def _parse_no_fly_zone(item: Any, idx: int) -> NoFlyZone:
    if not isinstance(item, dict):
        raise ValueError(f"no-fly zone {idx} must be a mapping")
    min_x = _require_number(item, "min_x")
    max_x = _require_number(item, "max_x")
    min_y = _require_number(item, "min_y")
    max_y = _require_number(item, "max_y")
    if min_x > max_x or min_y > max_y:
        raise ValueError(f"no-fly zone {idx} has invalid min/max bounds")
    return NoFlyZone(
        name=str(item.get("name", f"no_fly_{idx:02d}")),
        min_x=min_x,
        max_x=max_x,
        min_y=min_y,
        max_y=max_y,
        margin_m=float(item.get("margin_m", 0.0)),
    )


def distance_xyz(a: Iterable[float], b: Iterable[float]) -> float:
    ax, ay, az = a
    bx, by, bz = b
    return math.sqrt((ax - bx) ** 2 + (ay - by) ** 2 + (az - bz) ** 2)


def velocity_to_waypoint(
    current_xyz: Iterable[float],
    target: Waypoint,
    position_gain: float,
    cruise_speed: float,
    max_vertical_speed: float,
) -> Tuple[float, float, float]:
    """Convert a map-frame waypoint error into a bounded velocity setpoint."""
    x, y, z = current_xyz
    vx = position_gain * (target.x - x)
    vy = position_gain * (target.y - y)
    vz = position_gain * (target.z - z)

    horizontal_speed = math.hypot(vx, vy)
    if horizontal_speed > cruise_speed:
        scale = cruise_speed / horizontal_speed
        vx *= scale
        vy *= scale
    vz = max(-max_vertical_speed, min(max_vertical_speed, vz))
    return (vx, vy, vz)


def limit_velocity_step(
    previous: Iterable[float],
    desired: Iterable[float],
    max_acceleration: float,
    dt_sec: float,
) -> Tuple[float, float, float]:
    """Limit the magnitude of one velocity change to max_acceleration * dt."""
    previous_tuple = tuple(previous)
    desired_tuple = tuple(desired)
    delta = tuple(d - p for p, d in zip(previous_tuple, desired_tuple))
    delta_speed = math.sqrt(sum(value * value for value in delta))
    max_delta = max(0.0, max_acceleration * dt_sec)
    if delta_speed <= max_delta or delta_speed <= 1e-12:
        return desired_tuple
    scale = max_delta / delta_speed
    return tuple(p + scale * d for p, d in zip(previous_tuple, delta))


def point_in_no_fly_zone(x: float, y: float, zone: NoFlyZone) -> bool:
    return (
        zone.guarded_min_x <= x <= zone.guarded_max_x
        and zone.guarded_min_y <= y <= zone.guarded_max_y
    )


def segment_intersects_no_fly_zone(a: Waypoint, b: Waypoint, zone: NoFlyZone) -> bool:
    if point_in_no_fly_zone(a.x, a.y, zone) or point_in_no_fly_zone(b.x, b.y, zone):
        return True

    left = zone.guarded_min_x
    right = zone.guarded_max_x
    bottom = zone.guarded_min_y
    top = zone.guarded_max_y
    edges = [
        ((left, bottom), (right, bottom)),
        ((right, bottom), (right, top)),
        ((right, top), (left, top)),
        ((left, top), (left, bottom)),
    ]
    return any(
        _segments_intersect((a.x, a.y), (b.x, b.y), e0, e1) for e0, e1 in edges
    )


def validate_mission_safety(waypoints: List[Waypoint], zones: List[NoFlyZone]) -> None:
    for zone in zones:
        for wp in waypoints:
            if point_in_no_fly_zone(wp.x, wp.y, zone):
                raise ValueError(
                    f"waypoint '{wp.name}' is inside no-fly zone '{zone.name}'"
                )
        for prev, curr in zip(waypoints, waypoints[1:]):
            if segment_intersects_no_fly_zone(prev, curr, zone):
                raise ValueError(
                    f"path segment '{prev.name}' -> '{curr.name}' crosses "
                    f"no-fly zone '{zone.name}'"
                )


def _segments_intersect(a0, a1, b0, b1) -> bool:
    def orient(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])

    def on_segment(p, q, r):
        return (
            min(p[0], r[0]) <= q[0] <= max(p[0], r[0])
            and min(p[1], r[1]) <= q[1] <= max(p[1], r[1])
        )

    o1 = orient(a0, a1, b0)
    o2 = orient(a0, a1, b1)
    o3 = orient(b0, b1, a0)
    o4 = orient(b0, b1, a1)
    eps = 1e-9
    if o1 * o2 < -eps and o3 * o4 < -eps:
        return True
    if abs(o1) <= eps and on_segment(a0, b0, a1):
        return True
    if abs(o2) <= eps and on_segment(a0, b1, a1):
        return True
    if abs(o3) <= eps and on_segment(b0, a0, b1):
        return True
    if abs(o4) <= eps and on_segment(b0, a1, b1):
        return True
    return False


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 1e-9:
        raise ValueError("orientation quaternion must be non-zero")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    sin_yaw = 2.0 * (w * z + x * y)
    cos_yaw = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(sin_yaw, cos_yaw)


def waypoint_reached(
    current_xyz: Optional[Iterable[float]],
    target: Waypoint,
    acceptance_radius: float,
) -> bool:
    if current_xyz is None:
        return False
    return distance_xyz(current_xyz, (target.x, target.y, target.z)) <= acceptance_radius
