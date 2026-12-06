"""
Pure (ROS-free) safety-filter logic for the UGV.

Kept separate from the ROS node so it can be unit-tested on any machine.

All geometry is in base_link: x forward, y left, metres. Distances are
measured from the robot's footprint edge, not from the lidar origin.
"""

import math
from dataclasses import dataclass, field


@dataclass
class Footprint:
    front: float = 0.225       # base_link origin -> front bumper (m)
    rear: float = 0.225        # base_link origin -> rear bumper (m)
    half_width: float = 0.205  # base_link origin -> outer wheel edge (m)

    @property
    def circumradius(self):
        return math.hypot(max(self.front, self.rear), self.half_width)


@dataclass
class SafetyConfig:
    footprint: Footprint = field(default_factory=Footprint)
    side_margin: float = 0.05        # extra corridor width each side (m)
    front_stop: float = 0.30         # stop when obstacle this close to bumper (m)
    front_slow: float = 0.80         # start slowing down at this distance (m)
    rear_stop: float = 0.25          # same, behind the rear bumper (m)
    reaction_time: float = 0.3       # adds v * t to the stop distance (s)
    rotate_margin: float = 0.05      # clearance needed around circumradius to spin (m)
    max_linear: float = 0.35         # provisional ceiling from interface contract (m/s)
    max_angular: float = 1.5         # rad/s
    avoid_mode: str = 'steer'        # 'steer' = turn away from obstacles, 'stop' = only stop
    avoid_turn_speed: float = 0.7    # rad/s used while steering around an obstacle
    reverse_speed: float = 0.10      # m/s used when boxed in (positive number)
    reverse_time: float = 1.0        # s


@dataclass
class Clearances:
    front: float = math.inf       # free distance ahead of the bumper inside the corridor
    rear: float = math.inf        # free distance behind the rear bumper inside the corridor
    left: float = math.inf        # closest point on the left side (sector +x..-x, y>0)
    right: float = math.inf
    rotation_blocked: bool = False


def scan_to_points(ranges, angle_min, angle_increment, range_min, range_max,
                   laser_x=0.0, laser_y=0.0, laser_yaw=0.0):
    """Convert LaserScan ranges into (x, y) points in base_link."""
    pts = []
    c, s = math.cos(laser_yaw), math.sin(laser_yaw)
    for i, r in enumerate(ranges):
        if not (math.isfinite(r) and range_min < r < range_max):
            continue
        a = angle_min + i * angle_increment
        lx, ly = r * math.cos(a), r * math.sin(a)
        pts.append((laser_x + c * lx - s * ly, laser_y + s * lx + c * ly))
    return pts


def compute_clearances(points, cfg: SafetyConfig) -> Clearances:
    fp = cfg.footprint
    hw = fp.half_width + cfg.side_margin
    spin_r = fp.circumradius + cfg.rotate_margin
    out = Clearances()
    for x, y in points:
        inside = -fp.rear <= x <= fp.front and abs(y) <= fp.half_width
        if inside:
            continue  # returns from the robot's own body (mast, battery, cables)
        if abs(y) <= hw:
            if x > fp.front:
                out.front = min(out.front, x - fp.front)
            elif x < -fp.rear:
                out.rear = min(out.rear, -fp.rear - x)
        if -fp.rear <= x <= fp.front + 0.6:
            if y > 0:
                out.left = min(out.left, max(0.0, y - fp.half_width))
            else:
                out.right = min(out.right, max(0.0, -y - fp.half_width))
        if math.hypot(x, y) < spin_r:
            out.rotation_blocked = True
    return out


def merge_depth(cl: Clearances, depth_lcr, camera_to_bumper=0.015):
    """Fold forward depth-camera sector distances (m, -1 = unknown) into lidar clearances.

    Unknown depth never clears anything; it just leaves the lidar result as is.
    """
    if not depth_lcr or len(depth_lcr) != 3:
        return cl
    dl, dc, dr = depth_lcr
    if dc > 0:
        cl.front = min(cl.front, max(0.0, dc - camera_to_bumper))
    if dl > 0:
        cl.left = min(cl.left, dl)
    if dr > 0:
        cl.right = min(cl.right, dr)
    return cl


@dataclass
class FilterState:
    state: str = 'IDLE'
    steer_dir: float = 0.0      # +1 left, -1 right, 0 none (held while avoiding)
    reverse_until: float = 0.0


def _clamp(v, lim):
    return max(-lim, min(lim, v))


def filter_command(lin, ang, cl: Clearances, cfg: SafetyConfig, st: FilterState, now: float):
    """Return a safe (lin, ang, state_name) given the requested command and clearances."""
    lin = _clamp(lin, cfg.max_linear)
    ang = _clamp(ang, cfg.max_angular)

    # Finish an in-progress escape reverse first.
    if st.reverse_until > now:
        if cl.rear > cfg.rear_stop:
            st.state = 'AVOID_REVERSE'
            return -cfg.reverse_speed, 0.0, st.state
        st.reverse_until = 0.0

    if lin > 0.0:
        stop_d = cfg.front_stop + lin * cfg.reaction_time
        if cl.front <= stop_d:
            if cfg.avoid_mode != 'steer':
                st.state = 'BLOCKED_FRONT'
                return 0.0, (0.0 if cl.rotation_blocked else ang), st.state
            # Steer: pick a side once and hold it until the front is clear.
            if st.steer_dir == 0.0:
                st.steer_dir = 1.0 if cl.left >= cl.right else -1.0
            if not cl.rotation_blocked:
                st.state = 'AVOID_LEFT' if st.steer_dir > 0 else 'AVOID_RIGHT'
                return 0.0, st.steer_dir * cfg.avoid_turn_speed, st.state
            if cl.rear > cfg.rear_stop + 0.1:
                st.reverse_until = now + cfg.reverse_time
                st.state = 'AVOID_REVERSE'
                return -cfg.reverse_speed, 0.0, st.state
            st.state = 'HALT_BOXED_IN'
            return 0.0, 0.0, st.state
        st.steer_dir = 0.0
        if cl.front < cfg.front_slow:
            span = max(cfg.front_slow - stop_d, 1e-3)
            lin *= max(0.0, min(1.0, (cl.front - stop_d) / span))
            st.state = 'SLOWING'
        else:
            st.state = 'PASS'
        return lin, ang, st.state

    st.steer_dir = 0.0
    if lin < 0.0:
        if cl.rear <= cfg.rear_stop + abs(lin) * cfg.reaction_time:
            st.state = 'BLOCKED_REAR'
            return 0.0, (0.0 if cl.rotation_blocked else ang), st.state
        st.state = 'PASS'
        return lin, ang, st.state

    # Pure rotation.
    if ang != 0.0 and cl.rotation_blocked:
        st.state = 'BLOCKED_ROTATION'
        return 0.0, 0.0, st.state
    st.state = 'PASS' if ang != 0.0 else 'IDLE'
    return 0.0, ang, st.state
