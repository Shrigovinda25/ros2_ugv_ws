import math

from ugv_bringup.safety_logic import (
    SafetyConfig, FilterState, Clearances, scan_to_points, compute_clearances,
    merge_depth, filter_command,
)
from ugv_bringup.drive_math import wheel_speeds, encoder_step

CFG = SafetyConfig()


def run(lin, ang, cl, st=None, now=0.0, cfg=CFG):
    st = st or FilterState()
    return filter_command(lin, ang, cl, cfg, st, now), st


def test_clear_path_passes_and_clamps():
    (l, a, s), _ = run(1.0, 3.0, Clearances())
    assert s == 'PASS' and l == CFG.max_linear and a == CFG.max_angular


def test_front_obstacle_steers_toward_clearer_side():
    cl = Clearances(front=0.2, left=2.0, right=0.5)
    (l, a, s), st = run(0.3, 0.0, cl)
    assert l == 0.0 and a > 0 and s == 'AVOID_LEFT'
    cl2 = Clearances(front=0.2, left=0.4, right=2.0)   # side choice is held
    (l, a, s), _ = run(0.3, 0.0, cl2, st)
    assert a > 0


def test_front_obstacle_stop_mode():
    cfg = SafetyConfig(avoid_mode='stop')
    (l, a, s), _ = run(0.3, 0.2, Clearances(front=0.1), cfg=cfg)
    assert l == 0.0 and s == 'BLOCKED_FRONT'


def test_boxed_in_reverses_then_halts():
    cl = Clearances(front=0.1, rear=1.0, rotation_blocked=True)
    (l, a, s), st = run(0.3, 0.0, cl, now=10.0)
    assert l < 0 and s == 'AVOID_REVERSE'
    cl.rear = 0.1
    (l, a, s), st = run(0.3, 0.0, cl, st, now=10.5)
    assert l == 0.0 and s == 'HALT_BOXED_IN'


def test_slows_near_obstacle():
    (l, a, s), _ = run(0.3, 0.0, Clearances(front=0.6))
    assert 0 < l < 0.3 and s == 'SLOWING'


def test_reverse_blocked_by_rear_obstacle():
    (l, a, s), _ = run(-0.2, 0.0, Clearances(rear=0.2))
    assert l == 0.0 and s == 'BLOCKED_REAR'


def test_rotation_blocked():
    (l, a, s), _ = run(0.0, 1.0, Clearances(rotation_blocked=True))
    assert a == 0.0 and s == 'BLOCKED_ROTATION'


def test_clearances_from_scan_measured_from_bumper():
    # Laser 0.10 m ahead of base_link; object 1.0 m straight ahead of the laser.
    pts = scan_to_points([1.0], 0.0, 0.01, 0.1, 12.0, laser_x=0.10)
    cl = compute_clearances(pts, CFG)
    assert math.isclose(cl.front, 0.10 + 1.0 - CFG.footprint.front, abs_tol=1e-6)
    # Object touching the rear bumper must NOT count as clear (old bug: 0.33 m read as clear).
    pts = scan_to_points([0.33], math.pi, 0.01, 0.1, 12.0, laser_x=0.10)
    cl = compute_clearances(pts, CFG)
    assert cl.rear < 0.01


def test_points_inside_footprint_ignored_and_sides():
    cl = compute_clearances([(0.0, 0.1), (0.0, 0.5), (0.0, -0.3)], CFG)
    assert cl.front == math.inf
    assert math.isclose(cl.left, 0.5 - CFG.footprint.half_width)
    assert math.isclose(cl.right, 0.3 - CFG.footprint.half_width)
    assert cl.rotation_blocked  # (0, -0.3) is inside the spin circle


def test_wide_corridor_catches_wheel_path():
    # 0.18 m to the side, 0.4 m ahead: old +-10 deg sector missed this.
    cl = compute_clearances([(0.6, 0.18)], CFG)
    assert cl.front < 0.5


def test_unknown_depth_never_clears():
    cl = merge_depth(Clearances(front=0.5), [-1.0, -1.0, -1.0])
    assert cl.front == 0.5
    cl = merge_depth(Clearances(front=2.0), [-1.0, 0.25, -1.0])
    assert cl.front < 0.25


def test_wheel_speeds_scale_together():
    l, r = wheel_speeds(0.35, 1.5, 0.36, 0.35)
    assert max(abs(l), abs(r)) <= 0.35 + 1e-9
    assert r > l
    assert math.isclose((r - l) / (r + l), (1.5 * 0.18) / 0.35, rel_tol=1e-6)


def test_encoder_counts_per_rev():
    # One full wheel revolution with PPR=600 counted on both edges = 1200 ticks.
    d, th = encoder_step(1200, 1200, 1200, 0.035, 0.2)
    assert math.isclose(d, 2 * math.pi * 0.035)
    assert th == 0.0
