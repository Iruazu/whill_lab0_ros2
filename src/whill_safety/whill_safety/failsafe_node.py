#!/usr/bin/env python3
"""M6R-3 lite failsafe (2026-08-01 demo scope).

Publishes zero /cmd_vel_safety while any of the layers below trips.
twist_mux (priority 100 on the safety topic) then wins over Nav2 output
on the shared /cmd_vel bus and the chair coasts to a stop.

Layers (per ADR-0007 §Demo-scope reduction):

  A  /reinitialization_requested received within LAYER_A_HOLD_S
     (operator says "stopping to reset localizer")
  B  either
       - /alignment_status fitness_score > FITNESS_MAX for FITNESS_WINDOW_S
       - /alignment_status has_converged == false for FITNESS_WINDOW_S
       - /pcl_pose silent for PCL_POSE_TIMEOUT_S
  C  /velodyne_points_no_ground silent for PERCEPTION_TIMEOUT_S
     (patchworkpp_node crash / hang. M6R4-3 F3 mitigation: with
     use_collision_detection: true, a silent perception pipe would
     leave stale obstacle_layer cells while the chair moves. Layer C
     forces a stop within ~2 s of the pipe going silent.)
  D  /scan has >= FORWARD_POINT_COUNT_MIN points inside a forward
     base_link rectangle (x FORWARD_ZONE_X_MIN_M..FORWARD_ZONE_X_MAX_M,
     |y| <= FORWARD_ZONE_HALF_WIDTH_M; a ±30° fan until Issue #212).
     Continuous clear for
     FORWARD_CLEAR_HYSTERESIS_S releases. M6R4-3 V2 blocker mitigation
     (2026-07-16 field): RPP's own collision_check reaches only ~0.3 m
     along the carrot, and once the planner replans around the person
     the "obstacle on path" condition drops entirely. Layer D provides
     the stop-for-obstacle behaviour independently of Nav2 planning.
     See ADR-0007 §Layer D for the geometry rationale.
     D:scan_silent (Issue #193, parameter scan_silent_sec, default 0.0 =
     off, recommended 0.5 = SCAN_SILENT_S_RECOMMENDED):
     /scan silent for scan_silent_sec after its first message. Without
     it a dead LiDAR / driver / pointcloud_to_laserscan froze Layer D at
     its last decision and the chair kept moving. Releases after scans
     have been back for SCAN_SILENT_RELEASE_S.

Optional (parameter layer_d_rescue_enabled, default false, Issue #161,
ADR-0013 proposed): while Layer D is the ONLY active layer, a fresh
/cmd_vel_teleop command with no forward component (reverse / rotate within
limits) is RELAYED by this node on /cmd_vel_safety instead of the zero.
The safety slot (priority 100) never goes silent, so neither Nav2 nor a
forward teleop command can reach /cmd_vel while the stop holds.

Optional (parameter startup_grace_sec, default 0.0 = off, Issue #159):
  B/C/D inputs that have received NOTHING startup_grace_sec after start
  (/pcl_pose, /velodyne_points_no_ground, /scan) stop the chair as
  '<layer>:<name>_never_arrived' until their first message.

Deliberately omitted (post-demo backlog): jump detection (3-frame /pcl_pose
delta), SAFE_HOLD release hysteresis, G4 hardware 3-test acceptance. The
demo is operated with a walker beside the chair whose WHILL joystick
bypasses this path, so we accept the small risk of brief flapping on
condition-clear in exchange for keeping the code minimal for 2026-08-01.
"""

import math
import signal

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from sensor_msgs.msg import LaserScan, PointCloud2


FITNESS_MAX = 1.0
FITNESS_WINDOW_S = 2.0
PCL_POSE_TIMEOUT_S = 1.0
# /velodyne_points_no_ground publishes at ~10 Hz (matches VLP-16 rate).
# 2 s silent = 20 missed frames; that is well past any realistic
# scheduling jitter and definitively means patchworkpp_node is down.
PERCEPTION_TIMEOUT_S = 2.0
# Layer D — forward perception gate, a rectangle in base_link (Issue #212,
# decided 2026-12-08). Original rationale in ADR-0007 §Layer D.
#
# Why a rectangle and not the earlier ±30° fan: the fan's half-width grows
# with distance (±0.92 m at 1.6 m, ±1.0 m at 2.0 m). Nav2 keeps its path
# 0.66-0.70 m from occupied cells (inflation 0.6 m, robot_radius 0.45 m),
# so on the 2026-11-27 drives the far corners of the fan reached walls /
# poles 0.9-1.0 m beside the path. Those do not move, Layer D never
# released, and Nav2 looped on "Failed to make progress" (bags drive03 /
# drive04, Issue #212 comments). The stop zone only has to cover what the
# chair will drive through, so its width should not grow with distance.
#
# Half-width 0.4 m: the chair's half-width is 0.277 m (CR2 official width
# 0.554 m, docs/calibration-ledger.md §1), so 0.4 m covers the body with
# ~0.12 m on each side. Against the measured 0.66-0.70 m path-to-obstacle
# clearance it still leaves ~0.27 m before a static object beside the path
# enters the zone. Re-running the two 2026-11-27 bags with this zone
# (drive03 / drive04) leaves 1-2 blocked scans each, i.e. the 0.5 s
# hysteresis, instead of the 88 s / 54 s stops. Half-widths 0.3-0.7 m
# all gave 1-2 scans on those bags; 0.4 m was chosen for the geometry
# above, not tuned on the bags.
#
# x 1.0-2.0 m keeps the fan's radial band: Patchwork++ drops points closer
# than 1.0 m as WHILL body self-return (whill_perception/config/
# patchworkpp.yaml `min_range: 1.0`), so /scan has nothing below 1.0 m
# anyway (ADR-0007 §Layer D "Patchwork++ min_range alignment"). 2.0 m gives
# ~4.4 s at speed normal (0.45 m/s) and ~6.7 s at slow (0.3 m/s);
# velocity_smoother's max_decel 0.5 m/s² stops within ~0.2 m / 0.09 m.
# The x bounds are now forward distance rather than radial range. At the
# far end, inside |y| <= 0.4 m, the two differ by at most 0.04 m (x = 2.0 m
# is r = 2.04 m at the corner). At the near end the rectangle starts up to
# ~8 cm later than the old radial band: r = 1.0 m at |y| = 0.4 m is
# x = 0.92 m, which the radial test admitted and x >= 1.0 m does not.
# Patchwork++ min_range 1.0 already drops returns that close, so the
# difference does not remove anything /scan actually carries.
#
# Kept as constants, not ROS parameters: the zone is a safety boundary and
# changing it needs the user's approval (same policy as the other failsafe
# defaults). A parameter would let any launch widen or shrink it silently.
# forward_zone_blocked() takes the bounds as arguments so tests and offline
# bag replays can vary them without touching the node.
FORWARD_ZONE_X_MIN_M = 1.0
FORWARD_ZONE_X_MAX_M = 2.0
FORWARD_ZONE_HALF_WIDTH_M = 0.4
# 1, not 5: 2026-07-19 field の実測 (band_probe, 149 scan) で、帯内に人が
# 立っていても点数は 0-2 点が支配的 (>=3 は 6/149)。ADR-0009 の「脚 ~4 点」
# は現行の /scan (129 bin と疎) では成立せず、3 以上のいかなる閾値でも
# 単独歩行者の検出がフリッカーする。1 点で即遮断し、解除は 0.5 s
# ヒステリシス (5 連続クリア scan) に委ねる。ghost 1 点での不要停止は
# 増え得るが、demo は並走運用で「止まりすぎ」は安全側。/scan が疎な根本
# 原因 (p2ls 角度分解能 / ADR-0009 再検証) は Issue #102 で追う。
FORWARD_POINT_COUNT_MIN = 1
FORWARD_CLEAR_HYSTERESIS_S = 0.5
# 壊れた /scan（角度が非有限、判定の例外）のログの間隔。10 Hz で毎回出すと
# /rosout があふれる。停止そのものは毎 scan で効く。
SCAN_BAD_LOG_THROTTLE_S = 1.0
# Dead-input watchdog: how long we tolerate a first-message-arm layer
# staying unarmed before shouting ERROR. 2026-07-16 incident: Layer D's
# /scan subscription defaulted to RELIABLE while p2ls publishes
# BEST_EFFORT — the QoS mismatch produced a silent subscribe (0
# messages) and the layer never armed. The chair drove into a person
# during V2 verification because failsafe stayed dormant. The watchdog
# turns that failure mode from silent to loud.
STARTUP_DEAD_INPUT_TIMEOUT_S = 10.0
# Issue #159: an input that NEVER arrives is only logged by the watchdog
# above; the first-message-arm layers stay unarmed and nothing stops. With
# startup_grace_sec > 0, such an input becomes an active layer of its own
# ("<layer>:<name>_never_arrived") once the grace expires, and clears on
# its first message, after which the normal silence check takes over
# (B:pcl_pose_silent, C:perception_silent, and since #193 D:scan_silent).
# 0.0 (the default) disables it, i.e. the pre-#159 behaviour: warning only.
# Changing the default needs the user's approval (failsafe change), so the
# default stays off and the option is documented in the package README.
STARTUP_GRACE_S_DEFAULT = 0.0
LAYER_A_HOLD_S = 1.0
PUBLISH_HZ = 20.0
# Issue #193: Layer D の /scan 途絶監視（D:scan_silent）。
# 既定は 0.0（無効）。failsafe / twist_mux の既定は、ユーザーが実機で確かめる
# まで変えない方針（#159 の startup_grace_sec 0.0、#161 の救援 false と同じ）。
# #156 の実機確認（通常の起動で D:scan_silent が出ない、pointcloud_to_laserscan
# を止めると約 0.5 s で止まる）の後に、既定を推奨値 0.5 にする。
# 推奨値 0.5 s の判断理由:
#  - /scan は 10 Hz。2026-07-22〜31 の走行 bag 11 本（/scan 21,206 通）の
#    記録時刻の間隔は中央値 0.101 s、最大 0.213 s（/velodyne_points も同時に
#    約 40 s 途切れた 2 か所を除く。これは LiDAR 側か記録側の途絶で、止まるのが
#    正しい）。0.5 s は 4 scan 連続の欠落で、計測した最大の 2 倍以上の余裕がある。
#  - FORWARD_CLEAR_HYSTERESIS_S と同じ値にすると、最後の scan で前方が
#    塞がっていた場合、D:forward_blocked が解ける時刻（最後の塞がり + 0.5 s）
#    に D:scan_silent が入れ替わりで作動し、停止が途切れない（判定は >=）。
#  - 0.3 m/s で 0.5 s + 1 tick は約 0.17 m。ゼロ指令の後の減速距離
#    （velocity_smoother の max_decel 0.5 m/s² で約 0.09 m）を足しても約 0.26 m で、
#    Layer D の停止域の手前端 1.0 m より十分短い。
# 0.0 で無効（#193 以前の動作、現在の既定）。上流（Patchwork++、LiDAR）ごと止まった場合は
# C:perception_silent（2 s）も作動するので、これが効くのは
# pointcloud_to_laserscan だけが止まった場合と、途絶から 2 s までの間。
SCAN_SILENT_S_RECOMMENDED = 0.5
SCAN_SILENT_S_DEFAULT = 0.0
# 解除のヒステリシス。受信が戻ってからこの時間、途絶が再発しなければ解く。
# Layer D の解除（5 連続の空き scan）と同じ考え方で、断続的に届く /scan
# （例: 0.6 s おき）で作動と解除を繰り返さないようにする。
SCAN_SILENT_RELEASE_S = FORWARD_CLEAR_HYSTERESIS_S
# 0 以外でこの範囲を外れる値は起動時に WARN する（拒否はしない）。0.1 s 未満は
# 10 Hz の 1 周期より短く、正常な揺らぎで止まる。5 s を超えると、0.3 m/s で
# 1.5 m 以上を Layer D 無しで進み、停止域（前方 1〜2 m）の意味が無くなる。
SCAN_SILENT_SANE_RANGE_S = (0.1, 5.0)
# Issue #161 / ADR-0013 (proposed) — teleop rescue while Layer D stops.
# Default off: changing the stop behaviour needs the user's approval.
RESCUE_LAYER = 'D:forward_blocked'
# twist_mux's teleop timeout (config/twist_mux.yaml; test_failsafe_rescue.py
# pins the two together). A relayed command may outlive the operator's last
# teleop message by up to rescue_cmd_timeout_s + one tick; that must stay
# shorter than what twist_mux itself would honour for teleop.
# This is a copy, not a read of the yaml: if twist_mux is ever started with
# another config (or the teleop timeout in twist_mux.yaml changes), change
# this value with it.
TWIST_MUX_TELEOP_TIMEOUT_S = 0.5
# Rescue relay WARN logs: one line per change is useful, but a 2 Hz flapping
# teleop (Wi-Fi jitter) would otherwise flood /rosout.
RESCUE_LOG_THROTTLE_S = 1.0
# Head-room on top of timeout + tick for DDS / executor jitter.
RESCUE_TIMING_MARGIN_S = 0.1
# 0.3 s: the Web UI streams at 10 Hz, so two lost commands are tolerated.
RESCUE_CMD_TIMEOUT_S = 0.3
# Ceilings for a command to count as rescue. Commands outside are refused
# (zero continues), not clamped. 0.2 m/s = the Web UI reverse speed
# (velocity_smoother limits reverse further to 0.1); 0.6 rad/s =
# dispatch_node's TELEOP_WZ_MAX.
RESCUE_MAX_REVERSE_MPS = 0.2
RESCUE_MAX_WZ = 0.6


def scan_angles_finite(angle_min, angle_increment):
    """True when the LaserScan angle metadata can be used for Layer D."""
    return math.isfinite(angle_min) and math.isfinite(angle_increment)


def forward_zone_blocked(ranges, angle_min, angle_increment, x_min, x_max,
                         half_width, count_min):
    """True when >= count_min /scan returns fall inside the Layer D rectangle.

    The rectangle is x_min <= x <= x_max and |y| <= half_width in the scan
    frame (base_link, pointcloud_to_laserscan's target_frame); bounds are
    inclusive. Non-finite ranges (inf = no return) are skipped.

    Each beam's angle is angle_min + i * angle_increment. Before #212 the
    loop added angle_increment to a running sum starting from the float32
    angle_min, and the ±30° test then admitted -30.0° but not +30.0° (the
    effective fan was -30.0°..+29.5°, one 0.5° bin short on the left).
    Indexing keeps the rounding error per beam instead of accumulating it.

    Fail-closed on broken angle metadata: math.cos / math.sin raise on an
    infinite angle, and an exception here would kill the node and silence
    /cmd_vel_safety (twist_mux then lets Nav2 through). With a non-finite
    angle_min / angle_increment, or a beam angle that overflows, any finite
    return counts as blocked: we cannot tell where it is, so we treat it as
    in front. The caller logs the bad metadata (scan_angles_finite()).
    """
    angles_ok = scan_angles_finite(angle_min, angle_increment)
    count = 0
    for i, r in enumerate(ranges):
        if not math.isfinite(r):
            continue
        if not angles_ok:
            return True
        a = angle_min + i * angle_increment
        if not math.isfinite(a):
            return True
        x = r * math.cos(a)
        if x_min <= x <= x_max and abs(r * math.sin(a)) <= half_width:
            count += 1
            # Stop counting once the threshold is met: Layer D fires and
            # stays engaged for the hysteresis regardless of the count.
            if count >= count_min:
                return True
    return False


def never_arrived_layers(now, anchor, grace_s, last_times):
    """Active-layer labels for inputs that never arrived within grace_s.

    last_times maps a layer label (e.g. 'C:perception_never_arrived') to
    the input's last arrival time, or None if nothing has arrived yet.
    grace_s <= 0 disables the check. anchor is None while the clock has
    not started (use_sim_time before the first /clock); nothing fires then,
    because a grace measured from time 0 would expire on the first bag
    timestamp.
    """
    if grace_s <= 0.0 or anchor is None or now - anchor < grace_s:
        return []
    return [label for label, last in last_times.items() if last is None]


def silence_step(now, last_time, silent_s, release_s, latched, ok_since):
    """One tick of a post-first-message silence monitor (Issue #193).

    Returns (latched, ok_since). latched True means the layer is active.
    - silent_s <= 0 disables it; last_time None (nothing received yet) keeps
      it inert, so the never-arrived case stays with #159's option.
    - active while now - last_time >= silent_s.
    - once active, it stays active until the input has been back (not
      silent) for release_s; ok_since is when that started.
    A clock that steps back (bag --clock loop, use_sim_time):
    - ok_since in the future is pulled back to now, so the release is not
      held for the size of the jump;
    - last_time in the future reads as "not silent" here (now - last_time is
      negative), which would delay the detection by the size of the jump
      (fail-open). The caller must clamp last_time to now before calling;
      FailsafeNode._update_scan_silent does.
    """
    if silent_s <= 0.0 or last_time is None:
        return False, None
    if now - last_time >= silent_s:
        return True, None
    if not latched:
        return False, None
    if ok_since is None or now < ok_since:
        ok_since = now
    if now - ok_since >= release_s:
        return False, None
    return True, ok_since


def _to_float(s):
    try:
        return float(s)
    except (TypeError, ValueError):
        return None


def _to_bool(s):
    if s is None:
        return None
    lo = str(s).strip().lower()
    if lo in ('true', '1', 'ok'):
        return True
    if lo in ('false', '0'):
        return False
    return None


def rescue_command_ok(cmd, max_reverse_mps, max_wz):
    """True when a teleop Twist cannot move the chair forward.

    Reverse (-max_reverse_mps <= x <= 0) and rotation (|z| <= max_wz) only;
    every other component must be exactly 0 and every value finite, so a
    malformed or unexpected command fails closed.
    """
    lin, ang = cmd.linear, cmd.angular
    vals = (lin.x, lin.y, lin.z, ang.x, ang.y, ang.z)
    if not all(math.isfinite(v) for v in vals):
        return False
    return (-max_reverse_mps <= lin.x <= 0.0
            and abs(ang.z) <= max_wz
            and lin.y == 0.0 and lin.z == 0.0
            and ang.x == 0.0 and ang.y == 0.0)


def rescue_cmd_valid(cmd_ok, cmd_age_s, timeout_s):
    """The latest teleop command is fresh and rescue-shaped."""
    # A negative age (clock stepped back) is not "fresh": refuse it.
    return (cmd_ok and cmd_age_s is not None
            and 0.0 <= cmd_age_s <= timeout_s)


def rescue_relay_allowed(active, cmd_ok, cmd_age_s, timeout_s):
    """True when failsafe should relay the teleop command instead of zero.

    Only Layer D on its own: A (reinit), B (localization), C (perception)
    and any later-added layer (e.g. #159's *_never_arrived) keep the zero.
    """
    return (tuple(active) == (RESCUE_LAYER,)
            and rescue_cmd_valid(cmd_ok, cmd_age_s, timeout_s))


def check_rescue_timing(timeout_s, publish_hz):
    """Raise unless the relay cannot outlive twist_mux's teleop timeout."""
    if not timeout_s > 0.0 or not publish_hz > 0.0 or not (
            timeout_s + 1.0 / publish_hz + RESCUE_TIMING_MARGIN_S
            < TWIST_MUX_TELEOP_TIMEOUT_S):
        raise ValueError(
            f'rescue_cmd_timeout_s={timeout_s!r} + 1/publish_hz '
            f'({publish_hz!r} Hz) + {RESCUE_TIMING_MARGIN_S}s margin must '
            f'be < the twist_mux teleop timeout {TWIST_MUX_TELEOP_TIMEOUT_S}s')


class FailsafeNode(Node):

    def __init__(self):
        super().__init__('failsafe_node')

        # Issue #159. ParameterValue(value_type=float) in safety_launch.py
        # keeps a launch value like "10" from arriving as an integer and
        # failing the double type check here.
        self._startup_grace_s = self._declare_seconds(
            'startup_grace_sec', STARTUP_GRACE_S_DEFAULT,
            'the never-arrived stop')

        self._last_reinit_time = None
        self._fitness_bad_since = None
        self._converged_bad_since = None
        self._last_pose_time = None
        self._last_perception_time = None
        self._last_scan_time = None
        self._forward_last_blocked_time = None
        # Issue #193. ParameterValue(value_type=float) in safety_launch.py,
        # as for startup_grace_sec.
        self._scan_silent_s = self._declare_seconds(
            'scan_silent_sec', SCAN_SILENT_S_DEFAULT,
            'the /scan silence stop')
        # 途絶監視が使う最終受信時刻。_last_scan_time と分けるのは、
        # use_sim_time で /clock より前に届いた scan（時刻 0）を数えないため。
        # 時刻 0 を最終受信にすると、最初の /clock で bag の時刻に跳んだ瞬間に
        # 途絶と判定してしまう。_last_scan_time は DEAD INPUT と #159 の判定に
        # 使うので、意味を変えない。
        self._scan_rx_time = None
        self._scan_silent = False
        self._scan_ok_since = None
        self._active_prev = ()
        self._start_time = self._now_s()
        self._dead_input_warned = False
        # Grace anchor for never_arrived_layers(). Separate from _start_time
        # so the existing DEAD INPUT warning keeps its exact behaviour. With
        # use_sim_time the clock reads 0 until the first /clock message;
        # anchoring there would expire the grace on the first bag stamp.
        # (The existing DEAD INPUT check does exactly that: it counts from
        # _start_time=0 and fires on the first sim tick. Pre-existing, left
        # unchanged so the default stays bit-for-bit.)
        self._grace_anchor = self._start_time if self._start_time > 0.0 \
            else None

        self.create_subscription(
            Bool, '/reinitialization_requested', self._on_reinit, 10)
        self.create_subscription(
            DiagnosticArray, '/alignment_status', self._on_alignment, 10)
        # PoseWithCovarianceStamped: lidar_localization_ros2 publishes
        # /pcl_pose as PoseWithCovarianceStamped (covariance is used by
        # the M6R-2 alignment gate). An earlier PoseStamped subscription
        # here silently type-mismatched — B:pcl_pose_silent never had a
        # last_pose_time to time out against, so failsafe layer B could
        # not observe a genuine localizer stall. Verified in Phase B on
        # 2026-07-14 that the fixed type reaches the callback.
        self.create_subscription(
            PoseWithCovarianceStamped, '/pcl_pose', self._on_pcl_pose, 10)
        # Layer C: /velodyne_points_no_ground is Patchwork++'s output
        # (whill_perception, ADR-0011). Sensor-data QoS (BEST_EFFORT +
        # KEEP_LAST 5) matches the publisher; a Reliable subscription
        # would silently fail to receive, which would falsely trip Layer C
        # from launch. Only the message arrival timestamp is used; the
        # payload is discarded — cheap for a 10 Hz PointCloud2.
        self.create_subscription(
            PointCloud2, '/velodyne_points_no_ground',
            self._on_perception, qos_profile_sensor_data)
        # Layer D: /scan is p2ls_node's output (whill_navigation
        # nav_launch.py). p2ls publishes BEST_EFFORT (sensor QoS) —
        # verified 2026-07-16 field after an incident in which this
        # subscription defaulted to RELIABLE and received zero messages,
        # leaving Layer D silently unarmed and the chair driving into a
        # person during V2 verification. qos_profile_sensor_data
        # (BEST_EFFORT + KEEP_LAST 5) is compatible with either
        # publisher policy, so this is the safe choice regardless of
        # what upstream ends up doing.
        self.create_subscription(
            LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)

        self._pub = self.create_publisher(Twist, '/cmd_vel_safety', 10)
        # Kept as an attribute so the rescue timing check uses the real rate
        # (C3 turns it into a parameter; substitute there).
        self._publish_hz = PUBLISH_HZ
        self._init_rescue()
        self.create_timer(1.0 / self._publish_hz, self._tick)

        # 任意機能は 1 件ずつ注記を足す。#161（Layer D 救援）と #159
        # （startup_grace_sec）は互いに独立なので、両方を並べて起動ログに出す。
        ready_notes = [
            self._rescue_note(),
            f'scan silent >= {self._scan_silent_s}s stops'
            if self._scan_silent_s > 0.0
            else 'scan silence: not monitored',
            f'never-arrived inputs stop after {self._startup_grace_s}s'
            if self._startup_grace_s > 0.0
            else 'never-arrived inputs: warning only']
        self.get_logger().info(
            f'failsafe_node ready: fitness > {FITNESS_MAX} for '
            f'{FITNESS_WINDOW_S}s | pcl_pose silent > {PCL_POSE_TIMEOUT_S}s | '
            f'perception silent > {PERCEPTION_TIMEOUT_S}s | '
            f'forward_blocked >= {FORWARD_POINT_COUNT_MIN} pts in base_link '
            f'x {FORWARD_ZONE_X_MIN_M}-{FORWARD_ZONE_X_MAX_M} m, '
            f'|y| <= {FORWARD_ZONE_HALF_WIDTH_M} m, '
            f'hysteresis {FORWARD_CLEAR_HYSTERESIS_S}s | '
            f'A hold {LAYER_A_HOLD_S}s | publish {PUBLISH_HZ:.0f} Hz'
            + ''.join(f' | {n}' for n in ready_notes))
        self._warn_scan_silent_config()

    def _declare_seconds(self, name, default, what):
        # 負や NaN を「無効」と黙って読むと、打ち間違いで停止が切れる。起動を
        # 拒否する（#159 の startup_grace_sec から、#193 の scan_silent_sec でも
        # 同じ扱いにするため共通化した）。
        value = float(self.declare_parameter(name, default).value)
        if not math.isfinite(value) or value < 0.0:
            raise ValueError(
                f'{name}={value!r} must be a finite value >= 0 '
                f'(0 disables {what})')
        return value

    def _warn_scan_silent_config(self):
        # 動作は変えず、ログだけ出す（既定の変更はユーザーの承認が要るため）。
        lo, hi = SCAN_SILENT_SANE_RANGE_S
        if self._scan_silent_s > 0.0 \
                and not lo <= self._scan_silent_s <= hi:
            self.get_logger().warn(
                f'scan_silent_sec={self._scan_silent_s}s is outside '
                f'{lo}-{hi}s (recommended {SCAN_SILENT_S_RECOMMENDED}s): '
                f'below {lo}s normal /scan jitter stops the chair, above '
                f'{hi}s the chair drives that long without Layer D')
        # ADR-0013: 救援は Layer D が見ていることが前提。/scan の途絶を監視し
        # ないまま救援を有効にすると、/scan が死んだ後の救援の可否も、停止そのもの
        # も最後の判定に依存する。
        if self._rescue_enabled and self._scan_silent_s == 0.0:
            self.get_logger().warn(
                'layer_d_rescue_enabled is true but scan_silent_sec is 0.0: '
                'a dead /scan is not detected (#193). Pass '
                f'failsafe_scan_silent_sec:={SCAN_SILENT_S_RECOMMENDED} '
                'with the rescue.')

    def _init_rescue(self):
        # Issue #161. Declared even when disabled so `ros2 param get` shows
        # the state; the subscription exists only when enabled, so the
        # default node graph is unchanged.
        self._rescue_enabled = bool(self.declare_parameter(
            'layer_d_rescue_enabled', False).value)
        self._rescue_timeout_s = float(self.declare_parameter(
            'rescue_cmd_timeout_s', RESCUE_CMD_TIMEOUT_S).value)
        self._rescue_max_reverse = float(self.declare_parameter(
            'rescue_max_reverse_mps', RESCUE_MAX_REVERSE_MPS).value)
        self._rescue_max_wz = float(self.declare_parameter(
            'rescue_max_wz', RESCUE_MAX_WZ).value)
        if self._rescue_enabled:
            # Refuse values that would silently widen the bypass. Only when
            # enabled: the default configuration must start whatever
            # publish_hz is (C3 makes it a parameter; at <= 10 Hz the timing
            # check fails by design, and that must not stop the failsafe).
            check_rescue_timing(self._rescue_timeout_s, self._publish_hz)
            for name, v in (
                    ('rescue_max_reverse_mps', self._rescue_max_reverse),
                    ('rescue_max_wz', self._rescue_max_wz)):
                if not math.isfinite(v) or v < 0.0:
                    raise ValueError(
                        f'{name}={v!r} must be a finite value >= 0')
        # Teleop freshness is measured on a steady clock: the teleop stream
        # is live operator input, and ROS time can step back (bag --clock
        # loop, use_sim_time), which would make a stale command look fresh.
        self._steady = Clock(clock_type=ClockType.STEADY_TIME)
        self._rescue_cmd = Twist()
        self._rescue_cmd_ok = False
        self._rescue_cmd_time = None
        self._relaying = False
        if self._rescue_enabled:
            # Same depth as twist_mux's own subscription.
            self.create_subscription(
                Twist, '/cmd_vel_teleop', self._on_teleop, 10)

    def _rescue_note(self):
        if not self._rescue_enabled:
            return 'Layer D rescue off'
        return (f'Layer D rescue relay ON (reverse <= '
                f'{self._rescue_max_reverse} m/s, |wz| <= '
                f'{self._rescue_max_wz} rad/s, teleop fresh <= '
                f'{self._rescue_timeout_s}s)')

    def _on_teleop(self, msg):
        self._rescue_cmd = msg
        self._rescue_cmd_time = self._steady_s()
        self._rescue_cmd_ok = rescue_command_ok(
            msg, self._rescue_max_reverse, self._rescue_max_wz)
        # A non-rescue command (e.g. forward) while relaying: zero at once
        # instead of relaying the previous reverse until the next tick.
        # Forward teleop itself cannot reach /cmd_vel either way, because
        # the safety slot stays live.
        if self._relaying and not self._rescue_cmd_ok:
            self._end_relay('teleop command not reverse/rotate')

    def _steady_s(self):
        return self._steady.now().nanoseconds * 1e-9

    def _rescue_cmd_age(self):
        return None if self._rescue_cmd_time is None \
            else self._steady_s() - self._rescue_cmd_time

    def _end_relay(self, why):
        self._relaying = False
        self.get_logger().warn(f'failsafe RESCUE ended — {why}',
                               throttle_duration_sec=RESCUE_LOG_THROTTLE_S)
        self._pub.publish(Twist())

    def _rescue_output(self, active):
        """Twist to publish on /cmd_vel_safety this tick, or None (silent).

        Rescue disabled: zero while any layer is active, else silent, i.e.
        exactly the pre-#161 behaviour.
        """
        if not self._rescue_enabled:
            return Twist() if active else None
        age = self._rescue_cmd_age()
        if active:
            if rescue_relay_allowed(active, self._rescue_cmd_ok, age,
                                    self._rescue_timeout_s):
                if not self._relaying:
                    self.get_logger().warn(
                        'failsafe RESCUE relay — Layer D only, teleop '
                        'reverse/rotate relayed on /cmd_vel_safety',
                        throttle_duration_sec=RESCUE_LOG_THROTTLE_S)
                self._relaying = True
                return self._rescue_cmd
            if self._relaying:
                self._relaying = False
                self.get_logger().warn(
                    f'failsafe RESCUE ended — {list(active)}',
                    throttle_duration_sec=RESCUE_LOG_THROTTLE_S)
            return Twist()
        if self._relaying:
            # Layer D cleared mid-relay. Keep relaying until the teleop goes
            # stale (or stops being rescue-shaped), then send one zero: going
            # silent at once would let the last relayed motion hold in
            # twist_mux's safety slot for its 0.5 s timeout and drop the
            # operator's release-zero (it arrives on the outranked teleop).
            if rescue_cmd_valid(self._rescue_cmd_ok, age,
                                self._rescue_timeout_s):
                return self._rescue_cmd
            self._end_relay('teleop stale after Layer D cleared')
        return None

    def _now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_reinit(self, msg):
        # data=True is the trigger; data=False is treated as "no signal"
        # per Issue #67. A momentary True latches for LAYER_A_HOLD_S.
        if msg.data:
            self._last_reinit_time = self._now_s()

    def _on_alignment(self, msg):
        # Walk every DiagnosticStatus / KeyValue so we tolerate any upstream
        # rearrangement of the fields we do not depend on.
        fitness = None
        converged = None
        for status in msg.status:
            for kv in status.values:
                if kv.key == 'fitness_score':
                    v = _to_float(kv.value)
                    if v is not None:
                        fitness = v
                elif kv.key == 'has_converged':
                    v = _to_bool(kv.value)
                    if v is not None:
                        converged = v

        now = self._now_s()
        if fitness is not None:
            if fitness > FITNESS_MAX:
                if self._fitness_bad_since is None:
                    self._fitness_bad_since = now
            else:
                self._fitness_bad_since = None
        if converged is not None:
            if not converged:
                if self._converged_bad_since is None:
                    self._converged_bad_since = now
            else:
                self._converged_bad_since = None

    def _on_pcl_pose(self, msg):
        self._last_pose_time = self._now_s()

    def _on_perception(self, msg):
        self._last_perception_time = self._now_s()

    def _on_scan(self, msg):
        # Every scan updates _last_scan_time — this is what the dead-input
        # watchdog checks. _forward_last_blocked_time only ticks when the
        # zone is blocked; a silent scan pipe would leave both at None
        # and the watchdog would not know whether Layer D armed via
        # "first zone block" or "first scan arrived". Track both.
        now = self._now_s()
        self._last_scan_time = now
        if now > 0.0:
            self._scan_rx_time = now
        if not scan_angles_finite(msg.angle_min, msg.angle_increment):
            # forward_zone_blocked() は有限の点が1つでもあれば塞がりとみなす
            # （位置が分からない点を前方として扱う）。原因の切り分け用に知らせる。
            self.get_logger().warn(
                f'/scan angle metadata not finite (angle_min={msg.angle_min}, '
                f'angle_increment={msg.angle_increment}): any finite return '
                f'is treated as blocking Layer D',
                throttle_duration_sec=SCAN_BAD_LOG_THROTTLE_S)
        try:
            blocked = forward_zone_blocked(
                msg.ranges, msg.angle_min, msg.angle_increment,
                FORWARD_ZONE_X_MIN_M, FORWARD_ZONE_X_MAX_M,
                FORWARD_ZONE_HALF_WIDTH_M, FORWARD_POINT_COUNT_MIN)
        except Exception as e:
            # 判定の例外でノードが落ちると /cmd_vel_safety が止まり、twist_mux の
            # safety 枠が 0.5 s で切れて Nav2 が通る（fail-open）。想定外の scan は
            # 塞がりとして扱い、ノードは生かす（fail-closed）。
            self.get_logger().error(
                f'Layer D check raised {type(e).__name__}: {e} — treating '
                f'/scan as blocked',
                throttle_duration_sec=SCAN_BAD_LOG_THROTTLE_S)
            blocked = True
        if blocked:
            # 受信時刻と同じ値にする（時計を2回読むと、塞がりの時刻が
            # 受信より後になり、D:scan_silent への引き継ぎの判定がずれる）。
            self._forward_last_blocked_time = now

    def _active_layers(self, now=None):
        # _tick から now を受け取り、同じ tick の判定を1つの時刻で行う。
        # 引数なし（テストや調査での直接呼び出し）は時計を読む。
        if now is None:
            now = self._now_s()
        out = []
        if self._last_reinit_time is not None \
                and now - self._last_reinit_time < LAYER_A_HOLD_S:
            out.append('A:reinit')
        if self._fitness_bad_since is not None \
                and now - self._fitness_bad_since >= FITNESS_WINDOW_S:
            out.append('B:fitness')
        if self._converged_bad_since is not None \
                and now - self._converged_bad_since >= FITNESS_WINDOW_S:
            out.append('B:converged')
        # pcl_pose watchdog: only after first reception, otherwise startup
        # would trip immediately before the localizer produced anything.
        if self._last_pose_time is not None \
                and now - self._last_pose_time > PCL_POSE_TIMEOUT_S:
            out.append('B:pcl_pose_silent')
        # Layer C perception watchdog: same "arm on first reception"
        # pattern so bringup does not trip during the ~1 s window
        # patchworkpp needs to load its config and receive its first
        # scan.
        if self._last_perception_time is not None \
                and now - self._last_perception_time > PERCEPTION_TIMEOUT_S:
            out.append('C:perception_silent')
        # Layer D forward-zone gate: fires while the zone is blocked
        # and stays engaged for HYSTERESIS_S after the last blocked
        # scan. Same first-message-arm pattern as Layer A/C.
        if self._forward_last_blocked_time is not None \
                and now - self._forward_last_blocked_time < FORWARD_CLEAR_HYSTERESIS_S:
            out.append('D:forward_blocked')
        # Issue #193: /scan silent after its first message. The state is
        # advanced in _tick (_update_scan_silent); this only reads it, so
        # calling _active_layers() twice does not double-step the release.
        # It is a separate label from D:forward_blocked, so the rescue relay
        # (RESCUE_LAYER alone) is refused while it is active: with no /scan,
        # Layer D cannot see what the rescue would reverse or turn into.
        if self._scan_silent:
            out.append('D:scan_silent')
        # Issue #159: inputs that never arrived. Appended last so the labels
        # of the pre-existing layers keep their order in the log.
        out.extend(never_arrived_layers(
            now, self._grace_anchor, self._startup_grace_s, {
                'B:pcl_pose_never_arrived': self._last_pose_time,
                'C:perception_never_arrived': self._last_perception_time,
                'D:scan_never_arrived': self._last_scan_time,
            }))
        return tuple(out)

    def _update_scan_silent(self, now):
        # 時計が戻ったとき（bag --clock のループ、use_sim_time）、未来の最終受信
        # 時刻のままだと、戻った分だけ途絶の検出が遅れる（fail-open）。now に
        # 揃えて、戻った時点から scan_silent_sec を数え直す。
        if self._scan_rx_time is not None and now < self._scan_rx_time:
            self._scan_rx_time = now
        self._scan_silent, self._scan_ok_since = silence_step(
            now, self._scan_rx_time, self._scan_silent_s,
            SCAN_SILENT_RELEASE_S, self._scan_silent, self._scan_ok_since)

    def _tick(self):
        now = self._now_s()
        if self._grace_anchor is None and now > 0.0:
            self._grace_anchor = now
        # Dead-input watchdog: shout once when the startup budget expires
        # if any first-message-arm layer has not received its input.
        # 2026-07-16 incident: Layer D was subscribing to /scan on the
        # default (RELIABLE) QoS while p2ls publishes BEST_EFFORT — zero
        # messages, zero armed layers, and a contact test that failed
        # closed against a person. The gate must not be silent when it
        # cannot arm.
        if (not self._dead_input_warned
                and now - self._start_time > STARTUP_DEAD_INPUT_TIMEOUT_S):
            missing = []
            if self._last_pose_time is None:
                missing.append('B:/pcl_pose')
            if self._last_perception_time is None:
                missing.append('C:/velodyne_points_no_ground')
            if self._last_scan_time is None:
                missing.append('D:/scan')
            if missing:
                self.get_logger().error(
                    f'DEAD INPUT after '
                    f'{STARTUP_DEAD_INPUT_TIMEOUT_S:.0f}s: {missing} — '
                    f'these subscriptions received ZERO messages. Likely '
                    f'DDS/QoS mismatch, wrong topic name, or upstream '
                    f'not running. The listed failsafe layers CANNOT '
                    f'ARM. Do not drive.')
            self._dead_input_warned = True

        self._update_scan_silent(now)
        active = self._active_layers(now)
        if active != self._active_prev:
            if active:
                self.get_logger().warn(
                    f'failsafe ENGAGED — {list(active)}')
            else:
                # While relaying, the safety topic is not silent yet.
                self.get_logger().info(
                    'failsafe RELEASED'
                    + (' (rescue relay continuing)' if self._relaying else ''))
            self._active_prev = active
        out = self._rescue_output(active)
        if out is not None:
            self._pub.publish(out)


def _raise_keyboard_interrupt(*_):
    raise KeyboardInterrupt()


def main():
    # Clean shutdown path for `ros2 launch` and manual Ctrl-C.
    #
    # rclpy's default signal handling (SignalHandlerOptions.ALL) shuts down
    # the context inside the C-level signal handler, which races the wait-
    # set `rclpy.spin` is blocked on. In humble that surfaces as a bare
    # `rclpy._rclpy_pybind11.RCLError: the given context is not valid`
    # leaking out of spin — neither `KeyboardInterrupt` nor
    # `ExternalShutdownException` — and the process exits 1 with a
    # traceback.
    #
    # Trading rclpy's handlers for plain Python handlers keeps the exit
    # path Pythonic: SIGINT (Python default) raises KeyboardInterrupt,
    # and we install the same for SIGTERM so `ros2 launch` teardown also
    # exits cleanly. rclpy.try_shutdown() in `finally` is the idempotent
    # variant so double-shutdown does not error either.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, _raise_keyboard_interrupt)
    signal.signal(signal.SIGTERM, _raise_keyboard_interrupt)

    node = FailsafeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
