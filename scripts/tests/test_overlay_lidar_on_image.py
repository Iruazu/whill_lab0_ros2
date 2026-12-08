"""overlay_lidar_on_image.py の投影と TF の連鎖を、合成の点で確かめる（ROS 不要）。

画素の期待値は手で計算できる点（光軸上・光軸から横にずれた点）で書く。ずらしの符号
（pitch + でカメラが下を向き、物が画像の上へ動く）は、報告や台帳に書く値の向きを決めるので
試験で固定する。
"""
import math
from pathlib import Path
import sys

import numpy as np
import pytest

SCRIPTS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCRIPTS))
import overlay_lidar_on_image as ov  # noqa: E402

K = np.array([[600.0, 0.0, 320.0], [0.0, 610.0, 240.0], [0.0, 0.0, 1.0]])
D0 = np.zeros(5)
# realsense2_camera の camera_color_frame → camera_color_optical_frame（x 右・y 下・z 前）
Q_OPT = (-0.5, 0.5, -0.5, 0.5)


def edges(cam_xyz=(0.47, 0.378, 0.73), cam_rpy_deg=(0.0, 0.0, 0.0)):
    """bag の /tf_static と同じ形の木。velodyne と camera_link が base_link にぶら下がる。"""
    return {
        'velodyne': ('base_link', ov.make_T((0.42, 0.36, 0.771), np.eye(3))),
        'camera_link': ('base_link', ov.make_T(
            cam_xyz, ov.rpy_to_R(*(math.radians(a) for a in cam_rpy_deg)))),
        'camera_color_frame': ('camera_link', ov.make_T((0, 0, 0), np.eye(3))),
        'camera_color_optical_frame': ('camera_color_frame',
                                       ov.make_T((0, 0, 0), ov.quat_to_R(*Q_OPT))),
    }


def to_pixel(e, p_base):
    T = ov.chain_T(e, 'camera_color_optical_frame', 'base_link')
    Pc = np.asarray([p_base], float) @ T[:3, :3].T + T[:3, 3]
    uv, ok = ov.project(Pc, K, D0, 'plumb_bob', 640, 480)
    return uv[0], bool(ok[0])


def test_point_on_optical_axis_hits_principal_point():
    (u, v), ok = to_pixel(edges(), (3.47, 0.378, 0.73))
    assert ok
    assert u == pytest.approx(320.0) and v == pytest.approx(240.0)


def test_left_and_up_offsets():
    # 2 m 先で 0.2 m 左（base_link の +y）・0.1 m 上 → u = cx − fx·0.1、v = cy − fy·0.05
    (u, v), _ = to_pixel(edges(), (2.47, 0.578, 0.83))
    assert u == pytest.approx(320.0 - 600.0 * 0.1)
    assert v == pytest.approx(240.0 - 610.0 * 0.05)


def test_velodyne_chain_goes_through_base_link():
    # velodyne 系の点を base_link 経由で camera へ。velodyne 原点 = base (0.42, 0.36, 0.771)
    T = ov.chain_T(edges(), 'camera_color_optical_frame', 'velodyne')
    p = T[:3, :3] @ np.array([3.05, 0.018, -0.041]) + T[:3, 3]
    # base では (3.47, 0.378, 0.73) = 光軸上 3 m
    assert p == pytest.approx([0.0, 0.0, 3.0], abs=1e-9)


def test_point_behind_camera_is_rejected():
    _, ok = to_pixel(edges(), (0.0, 0.378, 0.73))
    assert not ok


def test_pitch_plus_moves_objects_up():
    p = (3.47, 0.378, 0.73)
    (_, v0), _ = to_pixel(edges(), p)
    e = edges()
    e['camera_link'] = ('base_link', ov.perturb_edge(e['camera_link'][1], None, None,
                                                     drpy_deg=(0, 1, 0)))
    (_, v1), _ = to_pixel(e, p)
    assert v1 == pytest.approx(240.0 - 610.0 * math.tan(math.radians(1.0)))
    assert v1 < v0


def test_yaw_plus_moves_objects_right():
    e = edges()
    e['camera_link'] = ('base_link', ov.perturb_edge(e['camera_link'][1], None, None,
                                                     drpy_deg=(0, 0, 1)))
    (u, _), _ = to_pixel(e, (3.47, 0.378, 0.73))
    assert u == pytest.approx(320.0 + 600.0 * math.tan(math.radians(1.0)))


def test_override_replaces_recorded_value():
    T = ov.perturb_edge(edges()['camera_link'][1], (0.46, 0.38, 0.70), (0.0, 2.0, 0.0),
                        dxyz=(0.01, 0, 0))
    assert T[:3, 3] == pytest.approx([0.47, 0.38, 0.70])
    assert [math.degrees(a) for a in ov.R_to_rpy(T[:3, :3])] == pytest.approx([0, 2, 0])


def test_rpy_roundtrip():
    r = (math.radians(0.3), math.radians(-1.2), math.radians(2.5))
    assert ov.R_to_rpy(ov.rpy_to_R(*r)) == pytest.approx(r)


def test_plumb_bob_matches_opencv():
    cv2 = pytest.importorskip('cv2')
    D = np.array([0.1, -0.05, 0.001, -0.002, 0.01])
    P = np.array([[0.3, -0.2, 2.0], [-0.5, 0.4, 3.0], [0.0, 0.0, 1.5]])
    uv, _ = ov.project(P, K, D, 'plumb_bob', 640, 480)
    ref, _ = cv2.projectPoints(P, np.zeros(3), np.zeros(3), K, D)
    assert uv == pytest.approx(ref[:, 0, :], abs=1e-6)


def test_unknown_distortion_model_stops():
    with pytest.raises(ValueError):
        ov.project(np.array([[0, 0, 1.0]]), K, D0, 'equidistant', 640, 480)


def test_chain_without_link_stops():
    e = edges()
    del e['camera_link']
    with pytest.raises(ValueError):
        ov.chain_T(e, 'camera_color_optical_frame', 'velodyne')


def test_pair_frames_respects_max_gap():
    clouds = [0.0, 0.1, 0.2, 0.3]
    images = [0.01, 0.11, 0.29]
    # 等間隔の中央: 4 本から 2 本 → 1, 3。3 は 0.29 と 0.01 差、1 は 0.11 と 0.01 差
    assert ov.pair_frames(clouds, images, 2, 0.05) == [
        (1, 1, pytest.approx(0.01)), (3, 2, pytest.approx(-0.01))]
    assert ov.pair_frames(clouds, [0.5], 2, 0.05) == []


def test_rpy_to_R_fixed_value():
    # tf2 の setRPY(0.1, 0.2, 0.3) = Rz(0.3)·Ry(0.2)·Rx(0.1) を手で掛けた値（小数 9 桁）。
    # 往復の試験だけでは、規約を丸ごと取り違えても通るので値で固定する。
    expected = [[0.936293364, -0.275095847, 0.218350663],
                [0.289629478, 0.956425086, -0.036957014],
                [-0.198669331, 0.097843395, 0.975170327]]
    assert ov.rpy_to_R(0.1, 0.2, 0.3) == pytest.approx(np.array(expected), abs=1e-9)


def test_rational_polynomial_matches_opencv():
    cv2 = pytest.importorskip('cv2')
    D = np.array([0.1, -0.05, 0.001, -0.002, 0.01, 0.02, -0.01, 0.005])
    P = np.array([[0.3, -0.2, 2.0], [-0.5, 0.4, 3.0], [0.0, 0.0, 1.5]])
    uv, _ = ov.project(P, K, D, 'rational_polynomial', 640, 480)
    ref, _ = cv2.projectPoints(P, np.zeros(3), np.zeros(3), K, D)
    assert uv == pytest.approx(ref[:, 0, :], abs=1e-6)


def test_tf_conflict_warns_only_on_real_difference(capsys):
    e = edges()
    same = ('base_link', e['camera_link'][1].copy())
    assert not ov.warn_tf_conflict(e, 'camera_link', same)
    assert not ov.warn_tf_conflict(e, 'new_frame', same)
    moved = e['camera_link'][1].copy()
    moved[0, 3] += 1e-3
    assert ov.warn_tf_conflict(e, 'camera_link', ('base_link', moved))
    assert ov.warn_tf_conflict(e, 'camera_link', ('odom', e['camera_link'][1]))
    err = capsys.readouterr().err
    assert '違う値' in err and '親が' in err
