# SPDX-License-Identifier: BSD-3-Clause
"""Issue #212: Layer D stop zone is a rectangle in base_link.

The zone was a ±30° fan (1.0-2.0 m) until 2026-12-08. On the 2026-11-27
drives its far corners reached static objects 0.9-1.0 m beside Nav2's path
and the chair stopped for good. The rectangle is x 1.0-2.0 m, |y| <= 0.4 m,
bounds inclusive.

What the tests pin:
- the four edges (x = 1.0 / 2.0, y = ±0.4), probed 1 mm inside and outside
  because r cos / r sin of a reconstructed beam do not land exactly on an
  off-axis edge; on the x axis the edges are exact and inclusive;
- left / right symmetry with the real pointcloud_to_laserscan geometry
  (float32 angle_min / angle_increment). The pre-#212 loop accumulated the
  angle and its fan was -30.0°..+29.5°;
- the node uses the shipped constants (FailsafeNode._on_scan);
- broken angle metadata fails closed: a finite return with an infinite or
  NaN angle blocks instead of raising (an exception would kill the node and
  silence /cmd_vel_safety), and an exception inside the check also blocks.

Time is injected by replacing FailsafeNode._now_s / _steady_s; no ROS traffic.
"""
import math
import struct

import pytest
import rclpy
from sensor_msgs.msg import LaserScan

from whill_safety.failsafe_node import (
    FORWARD_CLEAR_HYSTERESIS_S, FORWARD_POINT_COUNT_MIN,
    FORWARD_ZONE_HALF_WIDTH_M, FORWARD_ZONE_X_MAX_M, FORWARD_ZONE_X_MIN_M,
    FailsafeNode, forward_zone_blocked)

BLOCKED = 'D:forward_blocked'
EPS = 1e-3


def _f32(v):
    # LaserScan.angle_min / angle_increment are float32 on the wire; a bag or
    # a live /scan hands the subscriber the float32 value, not the yaml one.
    return struct.unpack('f', struct.pack('f', v))[0]


# whill_navigation/config/pointcloud_to_laserscan.yaml
P2LS_ANGLE_MIN = _f32(-3.141592)
P2LS_ANGLE_MAX = _f32(3.141592)
P2LS_INC = _f32(0.008726646)
P2LS_BINS = int(math.ceil((P2LS_ANGLE_MAX - P2LS_ANGLE_MIN) / P2LS_INC))


def _point(x, y):
    """(ranges, angle_min, angle_increment) of one return at base_link (x, y)."""
    return [math.hypot(x, y)], math.atan2(y, x), 0.01


def _blocked(ranges, amin, inc, count_min=FORWARD_POINT_COUNT_MIN):
    return forward_zone_blocked(
        ranges, amin, inc, FORWARD_ZONE_X_MIN_M, FORWARD_ZONE_X_MAX_M,
        FORWARD_ZONE_HALF_WIDTH_M, count_min)


def test_shipped_zone_is_the_decided_rectangle():
    # Changing these needs the user's approval (Issue #212, 2026-12-08).
    assert (FORWARD_ZONE_X_MIN_M, FORWARD_ZONE_X_MAX_M,
            FORWARD_ZONE_HALF_WIDTH_M) == (1.0, 2.0, 0.4)
    assert FORWARD_POINT_COUNT_MIN == 1
    assert FORWARD_CLEAR_HYSTERESIS_S == 0.5


@pytest.mark.parametrize('x', [1.0, 1.5, 2.0])
def test_on_axis_x_edges_are_inclusive(x):
    assert _blocked(*_point(x, 0.0))


@pytest.mark.parametrize('x', [1.0 - EPS, 2.0 + EPS, 0.6, 3.0])
def test_outside_in_x(x):
    assert not _blocked(*_point(x, 0.0))


@pytest.mark.parametrize('side', [1.0, -1.0])
@pytest.mark.parametrize('x', [1.0 + EPS, 1.5, 2.0 - EPS])
def test_lateral_edges(side, x):
    assert _blocked(*_point(x, side * (0.4 - EPS)))
    assert not _blocked(*_point(x, side * (0.4 + EPS)))


@pytest.mark.parametrize('sx', [1.0, -1.0])
@pytest.mark.parametrize('sy', [1.0, -1.0])
def test_corners(sx, sy):
    # sx picks the near (1.0) or far (2.0) corner.
    x_in = 1.0 + EPS if sx > 0 else 2.0 - EPS
    x_out = 1.0 - EPS if sx > 0 else 2.0 + EPS
    y_in = sy * (0.4 - EPS)
    assert _blocked(*_point(x_in, y_in))
    assert not _blocked(*_point(x_out, y_in))
    assert not _blocked(*_point(x_in, sy * (0.4 + EPS)))


def test_the_old_fan_corner_no_longer_stops():
    # 2026-11-27 drive04: the stop came from points at ~1.94 m, -30°
    # (base_link y about -0.97 m), a static object beside the path.
    r, a = 1.94, math.radians(-30.0)
    assert not _blocked([r], a, 0.01)
    # Straight behind / beside the chair is not Layer D's job either.
    assert not _blocked(*_point(-1.5, 0.0))
    assert not _blocked(*_point(0.0, 0.3))


def test_non_finite_ranges_are_skipped():
    _, amin, inc = _point(1.5, 0.0)
    assert not _blocked([math.inf], amin, inc)
    assert not _blocked([math.nan], amin, inc)
    assert not _blocked([-math.inf], amin, inc)


def test_count_threshold():
    amin, inc = 0.0, 0.01
    assert not _blocked([1.5, 5.0], amin, inc, count_min=2)
    assert _blocked([1.5, 1.5], amin, inc, count_min=2)


@pytest.mark.parametrize('amin,inc', [
    (math.inf, 0.01), (-math.inf, 0.01), (0.0, math.inf), (0.0, math.nan),
    (math.nan, 0.01), (0.0, 1e308)])
def test_non_finite_angles_fail_closed(amin, inc):
    # 1e308: beam 0 is fine (0 rad, 5 m = outside), beam 1 has no return and
    # beam 2's angle 2e308 overflows to inf.
    assert _blocked([5.0, math.inf, 1.5], amin, inc)


@pytest.mark.parametrize('amin,inc', [(math.inf, 0.01), (0.0, math.nan)])
def test_non_finite_angles_without_returns_stay_clear(amin, inc):
    assert not _blocked([math.inf, math.nan], amin, inc)


def test_empty_scan_is_clear():
    assert not _blocked([], 0.0, 0.01)
    assert not _blocked([], math.inf, math.nan)


def _p2ls_bins_inside(x):
    """Signed angles (deg) of p2ls bins whose return at forward distance x is inside."""
    inside = []
    for i in range(P2LS_BINS):
        a = P2LS_ANGLE_MIN + i * P2LS_INC
        c = math.cos(a)
        if c <= 0.0:
            continue
        ranges = [math.inf] * P2LS_BINS
        ranges[i] = x / c
        if forward_zone_blocked(
                ranges, P2LS_ANGLE_MIN, P2LS_INC, FORWARD_ZONE_X_MIN_M,
                FORWARD_ZONE_X_MAX_M, FORWARD_ZONE_HALF_WIDTH_M, 1):
            inside.append(math.degrees(a))
    return inside


@pytest.mark.parametrize('x', [1.0 + EPS, 1.5, 2.0 - EPS])
def test_left_right_symmetric_with_p2ls_bins(x):
    inside = _p2ls_bins_inside(x)
    left = sorted(round(a, 3) for a in inside if a > 1e-3)
    right = sorted(round(-a, 3) for a in inside if a < -1e-3)
    assert left and left == right
    # The outermost bin on each side is the last one with x tan(a) <= 0.4.
    edge = math.degrees(math.atan2(FORWARD_ZONE_HALF_WIDTH_M, x))
    assert edge - 0.5 < left[-1] <= edge


# --- node ---------------------------------------------------------------

class _Clock:
    def __init__(self, t):
        self.t = t


class _FakePub:
    def publish(self, msg):
        pass


@pytest.fixture
def node(monkeypatch):
    clock = _Clock(1000.0)
    monkeypatch.setattr(FailsafeNode, '_now_s', lambda self: clock.t)
    monkeypatch.setattr(FailsafeNode, '_steady_s', lambda self: clock.t)
    rclpy.init(args=['--ros-args'])
    try:
        n = FailsafeNode()
    except Exception:
        rclpy.shutdown()
        raise
    n._pub = _FakePub()
    yield n, clock
    n.destroy_node()
    rclpy.try_shutdown()


def _scan(x, y):
    s = LaserScan()
    ranges, s.angle_min, s.angle_increment = _point(x, y)
    s.ranges = ranges
    return s


def test_node_stops_inside_and_not_beside(node):
    n, clock = node
    n._on_scan(_scan(1.5, 0.5))
    assert BLOCKED not in n._active_layers()
    n._on_scan(_scan(1.5, -0.5))
    assert BLOCKED not in n._active_layers()
    n._on_scan(_scan(1.5, 0.3))
    assert BLOCKED in n._active_layers()
    clock.t += FORWARD_CLEAR_HYSTERESIS_S
    n._on_scan(_scan(1.5, -0.5))
    assert BLOCKED not in n._active_layers()


@pytest.mark.parametrize('amin,inc', [
    (math.inf, 0.01), (0.0, math.inf), (0.0, math.nan)])
def test_node_bad_angles_stop_without_crashing(node, amin, inc):
    n, _ = node
    s = LaserScan()
    s.angle_min, s.angle_increment = amin, inc
    s.ranges = [5.0]
    n._on_scan(s)
    assert BLOCKED in n._active_layers()


def test_node_empty_scan_is_clear(node):
    n, _ = node
    n._on_scan(LaserScan())
    assert BLOCKED not in n._active_layers()


def test_node_exception_in_check_blocks(node, monkeypatch):
    import whill_safety.failsafe_node as fn

    def boom(*_):
        raise RuntimeError('unexpected')
    monkeypatch.setattr(fn, 'forward_zone_blocked', boom)
    n, _ = node
    n._on_scan(_scan(5.0, 0.0))
    assert BLOCKED in n._active_layers()
