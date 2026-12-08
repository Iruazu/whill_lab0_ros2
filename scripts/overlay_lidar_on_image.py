#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""bag の LiDAR 点群を D435 のカラー画像に重ね、base_link→camera_link を目視で確かめる（#146）。

目的: 研究で使うのはまずカラー画像で、base_link→camera_link（0.47, 0.378, 0.73、回転 0）が
合っているかを深度の校正（#148）と切り離して確かめる。LiDAR の点を画像に投影し、物の縁
（コーンの側面・柱・建物の角）と、点の距離の切り替わりが一致するかを人が見て判断する。

変換は bag の /tf_static をそのまま使う（値を二重に持たない。記録したときの TF で重ねる）:
  velodyne → base_link → camera_link → camera_color_frame → camera_color_optical_frame
camera_link より先（color_frame・optical_frame）は realsense2_camera が工場の外部パラメータ
から出すもので、depth→color の小さな回転（2026-11-16 の bag で roll 約 0.8°）を含む。
ここは比べる対象ではないので、上書きできるのは base_link→camera_link だけにした。
--camera-xyz / --camera-rpy で値を置き換え、--sweep で小さくずらした候補を並べる。

確かめられるのは「LiDAR に対するカメラの姿勢」で、base_link→camera_link 単独ではない。
点は velodyne 系から base_link を経由するので、base_link→velodyne の誤差（特に未測定の
yaw −0.317°、台帳 §2.1）も同じように画像のずれになり、この重ね方では区別できない。
ずれが見えたときに camera_link だけを直すと、LiDAR 側の誤差を camera_link に移すことになる。

x（camera_link の前後、光軸の向き）はほとんど検証できない。光軸から X 離れた点の画素は
fx·X/Z なので、Z が dx 変わったときの動きは fx·X·dx/Z² で、2 m 先・光軸から 0.3 m の点で
dx = 3 cm でも約 1.4 px にしかならない（y・z・回転は fx·dx/Z で 9 px）。--sweep の x±3cm は
「x ではほとんど変わらない」ことを見せるための候補で、x を確かめる手段ではない。x は
巻尺（台帳 §3）を正とする。
ずらし（--sweep）は base_link 系での x・y・z の加算と、RPY への加算（度）。現行の回転は 0
なので、RPY への加算は tf2 の RPY（R = Rz(yaw)·Ry(pitch)·Rx(roll)、static_transform_publisher
と同じ）そのもの。camera_link は x 前・y 左・z 上なので、pitch が + だとカメラは下を向き、
画像の中の物は上へ動く。yaw が + だとカメラは左を向き、物は右へ動く。

時刻の合わせ方: 点群を --frames 本、bag の中で等間隔に（各区間の中央を）選び、それぞれに header.stamp が最も
近いカラー画像を組む。差が --max-gap（既定 0.05 s）を超える組は使わない。0.05 s は点群の
周期（10 Hz）の半分で、画像は 30 Hz なので静止 bag では差は 17 ms 以下になる（2026-11-16 の
bag で実測）。動いている bag では差のぶん物がずれて見えるので、静止 bag で使う。
点群の 1 回転（0.1 s）の中の時刻の違いは扱わない（静止なら影響しない）。

投影: camera_info の K と D。distortion_model は plumb_bob（realsense2_camera が
"Brown-Conrady" をこの名前で出す。k1, k2, p1, p2, k3）と rational_polynomial（OpenCV の
8 係数 k1, k2, p1, p2, k3, k4, k5, k6。分母に k4〜k6）だけを
扱い、それ以外（equidistant など）は止める。D435 のカラーは D がすべて 0 で出ている
（2026-11-16 の bag）が、0 でない D も同じ式で扱う。

見え方の注意:
  - LiDAR はカメラより約 4 cm 上・5 cm 後ろにあるので、物の陰（カメラからは見えず LiDAR
    からは見える背景）の点が物の縁の外側に少し出る。縁の片側だけにはみ出すのはこの
    視差で、TF のずれではない。両側に同じ向きに出るずれを見る
  - Hi-Res の校正表（±10°）では最下の ring が床に届くのは約 4.4 m 先からなので、
    それより手前の床には点が無い。地面の線は 4.4 m より先で見る
  - 色は既定で距離（--vmin〜--vmax、近い = 青、遠い = 赤の TURBO）。--color-by intensity で
    反射強度にすると、路面の白線の上の点（2026-11-16 の bag では周りより暗い 1〜4）が画像の
    白線に載るかで、地面の位置を見られる
  - 点の列の端は物の縁の内側で終わりやすい（VLP-16 の水平の刻み 0.2° = 約 2 px）。
    2026-11-16 の bag では、コーンと建物の右の縁で 3〜6 px 内側、コーンの左の縁は ±1 px
    だった（#146 の記録）。片側だけを見て TF のずれと判断しない

出力（--out の下）:
  <bag>_<cloud の番号>_<候補>.png   重ねた画像。候補 base は、--camera-xyz / --camera-rpy が
                                    無ければ bag の TF のまま。どちらかを渡したときは候補名の
                                    前に ovr-<値> を付け（例 ovr-x0.460_y0.378_z0.730_r0.00_
                                    p1.00_y0.00_base）、記録の値の絵と取り違えないようにする
  <bag>_<cloud の番号>_sweep.png    --sweep のとき、候補を並べた一覧（--crop で切り出し・拡大）
  summary.json                      記録の base_link→camera_link、候補ごとに実際に使った
                                    camera_link の xyz・rpy、camera_info・組んだ時刻と差
                                    （同じ --out で回すと上書きする）

例:
  # bag の TF のまま、3 フレーム
  python3 -I scripts/overlay_lidar_on_image.py ~/bags/2026-11-16-static/cone_2p_141506 \\
      --frames 3 --out ~/whill_audit_20261127/146_overlay
  # ずらした候補を並べる（コーンの辺りを切り出して 2 倍）
  python3 -I scripts/overlay_lidar_on_image.py ~/bags/2026-11-16-static/cone_2p_141506 \\
      --frames 1 --sweep --crop 200 150 460 400 --zoom 2 --out <dir>
  # camera_link の値を置き換えて比べる（RPY は度）
  python3 -I scripts/overlay_lidar_on_image.py <bag> --camera-xyz 0.46 0.378 0.73 \\
      --camera-rpy 0 1.0 0 --out <dir>

-I（カレントディレクトリと PYTHONPATH を読まない）で動かすと ROS の Python パスが外れる
ので、rosbag2_py が import できないときは /opt/ros/$ROS_DISTRO の site-packages だけを
足す（_import_ros）。ROS の setup.bash は先に source しておく（C の共有ライブラリの
LD_LIBRARY_PATH は -I でも効く）。投影の計算は ROS なしで動く
（scripts/tests/test_overlay_lidar_on_image.py が合成の点で確かめる）。bag は読むだけ。
"""
import argparse
import importlib.util
import json
import math
import os
import sys
from pathlib import Path

import cv2
import numpy as np

CLOUD_TOPIC = '/velodyne_points'
IMAGE_TOPIC = '/camera/camera/color/image_raw/compressed'
INFO_TOPIC = '/camera/camera/color/camera_info'
# 上書き・ずらしの対象。これより先は realsense2_camera の工場の値なので触らない。
CAM_PARENT, CAM_CHILD = 'base_link', 'camera_link'
# 点の最小の奥行き。これより近い点（カメラの直前・後ろ）は投影が発散するので捨てる。
MIN_DEPTH_M = 0.2

# --sweep の候補。(名前, dxyz [m], drpy [deg])。ずらしの幅は依頼の ±1°・±3 cm で、
# 巻尺の誤差（1 cm）と「水平の申告」の疑い（~1° 上向き、#149）を包む大きさにした。
# 1° は 2 m 先で 3.5 cm、画像では約 10 px（fx 608）、3 cm は 2 m 先で約 9 px なので、
# どちらも目で見分けられる。roll も入れる（ホルダの共締めで傾き得るのに未確認のため）。
# x±3cm は検証のためではなく、x では画像がほとんど動かない（fx·X·dx/Z²、モジュールの
# docstring）ことを見せるために残している。x±3cm が「合って見える」ことを x の確認としない。
SWEEP = [
    ('base', (0, 0, 0), (0, 0, 0)),
    ('pitch+1', (0, 0, 0), (0, 1, 0)),
    ('pitch-1', (0, 0, 0), (0, -1, 0)),
    ('yaw+1', (0, 0, 0), (0, 0, 1)),
    ('yaw-1', (0, 0, 0), (0, 0, -1)),
    ('roll+1', (0, 0, 0), (1, 0, 0)),
    ('roll-1', (0, 0, 0), (-1, 0, 0)),
    ('x+3cm', (0.03, 0, 0), (0, 0, 0)),
    ('x-3cm', (-0.03, 0, 0), (0, 0, 0)),
    ('y+3cm', (0, 0.03, 0), (0, 0, 0)),
    ('y-3cm', (0, -0.03, 0), (0, 0, 0)),
    ('z+3cm', (0, 0, 0.03), (0, 0, 0)),
    ('z-3cm', (0, 0, -0.03), (0, 0, 0)),
]


# ---------------------------------------------------------------- 幾何（ROS 不要）

def rpy_to_R(r: float, p: float, y: float) -> np.ndarray:
    """tf2 の setRPY と同じ Rz(y)·Ry(p)·Rx(r)（ラジアン）。lidar_floor_fit.py と同じ規約。"""
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p),
                              math.sin(p), math.cos(y), math.sin(y))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def R_to_rpy(R: np.ndarray) -> tuple[float, float, float]:
    """rpy_to_R の逆（pitch が ±90° でない範囲）。"""
    p = -math.asin(max(-1.0, min(1.0, R[2, 0])))
    return math.atan2(R[2, 1], R[2, 2]), p, math.atan2(R[1, 0], R[0, 0])


def quat_to_R(x: float, y: float, z: float, w: float) -> np.ndarray:
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def make_T(xyz, R: np.ndarray) -> np.ndarray:
    """親←子の 4x4。子の系の点を親の系へ移す（tf2 の parent→child の transform と同じ向き）。"""
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = xyz
    return T


def chain_T(edges: dict[str, tuple[str, np.ndarray]], target: str, source: str) -> np.ndarray:
    """静的 TF の木で、source 系の点を target 系へ移す 4x4 を求める。

    edges は {子: (親, 親←子)}。両方から根まで辿り、共通の祖先で繋ぐ。
    """
    def to_root(f):
        path, T = {f: np.eye(4)}, np.eye(4)
        while f in edges:
            parent, T_pc = edges[f]
            T = T_pc @ T
            f = parent
            if f in path:
                raise ValueError(f'TF に循環: {f}')
            path[f] = T
        return path

    ps, pt = to_root(source), to_root(target)
    common = next((f for f in ps if f in pt), None)
    if common is None:
        raise ValueError(f'TF が繋がらない: {source} → {target}（bag の /tf_static を確かめる）')
    return np.linalg.inv(pt[common]) @ ps[common]


def perturb_edge(T_pc: np.ndarray, xyz: tuple[float, float, float] | None,
                 rpy_deg: tuple[float, float, float] | None,
                 dxyz=(0.0, 0.0, 0.0), drpy_deg=(0.0, 0.0, 0.0)) -> np.ndarray:
    """base_link→camera_link を置き換え（xyz・rpy_deg）、さらにずらす（dxyz・drpy_deg）。

    ずらしは親（base_link）系での並進の加算と RPY への加算。RPY への加算にしたのは、
    台帳と launch が RPY で値を持つので、採るときにそのまま書き写せるため。
    """
    t = T_pc[:3, 3].copy() if xyz is None else np.asarray(xyz, float)
    rpy = R_to_rpy(T_pc[:3, :3]) if rpy_deg is None else tuple(math.radians(a) for a in rpy_deg)
    t = t + np.asarray(dxyz, float)
    rpy = tuple(a + math.radians(d) for a, d in zip(rpy, drpy_deg))
    return make_T(t, rpy_to_R(*rpy))


def project(P_opt: np.ndarray, K: np.ndarray, D: np.ndarray, model: str,
            width: int, height: int) -> tuple[np.ndarray, np.ndarray]:
    """optical 系（x 右・y 下・z 前）の点を画素へ。(uv [N,2], 画像の中に入る mask) を返す。

    plumb_bob は OpenCV の 5 係数（k1, k2, p1, p2, k3）と同じ式。camera_info の K を使う
    （P ではなく）。カラーの image_raw は歪み補正前の画像なので K と D の組が正しい。
    D435 のカラーは D = 0 で K と P が同じ値なので、2026-11-16 の bag ではどちらでも同じ。
    """
    z = P_opt[:, 2]
    front = z > MIN_DEPTH_M
    zs = np.where(front, z, 1.0)
    x, y = P_opt[:, 0] / zs, P_opt[:, 1] / zs
    if model in ('plumb_bob', 'rational_polynomial'):
        d = np.zeros(8)
        d[:min(len(D), 8)] = D[:8]
        k1, k2, p1, p2, k3, k4, k5, k6 = d
        r2 = x * x + y * y
        radial = ((1 + k1 * r2 + k2 * r2 ** 2 + k3 * r2 ** 3)
                  / (1 + k4 * r2 + k5 * r2 ** 2 + k6 * r2 ** 3))
        xd = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
        yd = y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
    else:
        raise ValueError(f'未対応の distortion_model: {model!r}')
    u = K[0, 0] * xd + K[0, 1] * yd + K[0, 2]
    v = K[1, 1] * yd + K[1, 2]
    inside = front & (u >= 0) & (u < width) & (v >= 0) & (v < height)
    return np.c_[u, v], inside


def draw_overlay(img: np.ndarray, uv: np.ndarray, rng: np.ndarray, value: np.ndarray,
                 vmin: float, vmax: float, radius: int, label: str) -> np.ndarray:
    """value（距離か反射強度）で色を付けた点を描く。

    遠い点から描き、手前の物の点が上に来るようにする（rng は描く順だけに使う）。
    """
    out = img.copy()
    t = np.clip((value - vmin) / max(vmax - vmin, 1e-6), 0, 1)
    # TURBO で小さい（近い）= 青、大きい（遠い）= 赤。最初は近い = 赤にしたが、コーン（橙）に載った点が
    # コーンと同じ色になって縁が見えなかった（2026-11-16 の bag）。近い物の縁を見るので、
    # 近い側を橙と反対の青にした。
    lut = cv2.applyColorMap(np.arange(256, dtype=np.uint8).reshape(-1, 1),
                            cv2.COLORMAP_TURBO)[:, 0]
    col = lut[(t * 255).astype(int)]
    for i in np.argsort(-rng):
        c = tuple(int(v) for v in col[i])
        cv2.circle(out, (int(round(uv[i, 0])), int(round(uv[i, 1]))), radius, c, -1,
                   lineType=cv2.LINE_AA)
    cv2.putText(out, label, (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(out, label, (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1,
                cv2.LINE_AA)
    return out


def montage(tiles: list[np.ndarray], cols: int) -> np.ndarray:
    h, w = tiles[0].shape[:2]
    rows = math.ceil(len(tiles) / cols)
    out = np.full((rows * h, cols * w, 3), 255, np.uint8)
    for i, t in enumerate(tiles):
        r, c = divmod(i, cols)
        out[r * h:(r + 1) * h, c * w:(c + 1) * w] = t
    return out


def warn_tf_conflict(edges: dict[str, tuple[str, np.ndarray]], child: str,
                     new: tuple[str, np.ndarray], where: str = '') -> bool:
    """/tf_static に同じ子が違う親・違う値で入っていたら stderr に警告する。警告したら True。

    同じ値の繰り返し（publisher の再起動・latched の再送）は普通にあるので黙る。違う値は
    二重起動や途中での launch のやり直しで起き得て、後の値で上書きする（どちらが正しいかは
    ここでは決められない）ので、気付けるように出す。1e-6 は float の往復の誤差より十分大きく、
    意味のある値の差（0.1 mm・0.06 mrad より小さい）よりも小さい。
    """
    old = edges.get(child)
    if old is None:
        return False
    if old[0] != new[0]:
        print(f'警告 {where}: /tf_static の {child} の親が {old[0]} と {new[0]} の 2 通りある。'
              f'後の {new[0]} を使う', file=sys.stderr)
        return True
    diff = float(np.abs(old[1] - new[1]).max())
    if diff > 1e-6:
        print(f'警告 {where}: /tf_static の {old[0]}→{child} が違う値で 2 回ある'
              f'（最大差 {diff:.3g}）。後の値を使う', file=sys.stderr)
        return True
    return False


def pair_frames(cloud_stamps: list[float], image_stamps: list[float], n: int,
                max_gap: float) -> list[tuple[int, int, float]]:
    """点群を n 本等間隔に選び、header.stamp が最も近い画像と組む。(点群, 画像, 差) を返す。"""
    if not cloud_stamps or not image_stamps:
        return []
    img = np.asarray(image_stamps)
    # 各区間の真ん中を取る（n = 1 なら bag の中央）。端は記録の開始・終了の直後・直前で、
    # 人がまだ写っていたりトピックが揃っていなかったりするので避ける。
    idx = np.unique(((np.arange(n) + 0.5) / n * len(cloud_stamps)).astype(int))
    out = []
    for ci in idx:
        j = int(np.argmin(np.abs(img - cloud_stamps[ci])))
        gap = float(img[j] - cloud_stamps[ci])
        if abs(gap) <= max_gap:
            out.append((int(ci), j, gap))
    return out


# ---------------------------------------------------------------- bag（ROS が要る）

def _import_ros():
    """-I で外れる ROS の Python パスを /opt/ros/$ROS_DISTRO から足して import する。

    PYTHONPATH をそのまま戻すと -I の意味（作業ディレクトリ等の無関係なコードを読まない）が
    無くなるので、ROS のインストール先だけを足す。
    """
    if importlib.util.find_spec('rosbag2_py') is None:
        ver = f'python{sys.version_info.major}.{sys.version_info.minor}'
        root = Path('/opt/ros') / os.environ.get('ROS_DISTRO', 'humble')
        for p in (root / 'lib' / ver / 'site-packages',
                  root / 'local' / 'lib' / ver / 'dist-packages'):
            if p.is_dir() and str(p) not in sys.path:
                sys.path.append(str(p))
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CameraInfo, CompressedImage, PointCloud2
    from tf2_msgs.msg import TFMessage
    return rosbag2_py, deserialize_message, CameraInfo, CompressedImage, PointCloud2, TFMessage


def _stamp(h) -> float:
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def _cloud_xyzi(m) -> tuple[np.ndarray, np.ndarray | None]:
    """PointCloud2 の x, y, z（と、あれば intensity。どれも float32）を読む。NaN の点は捨てる。

    intensity は --color-by intensity のときだけ要るので、無ければ None を返し、要るときに
    main で止める（距離で色を付けるだけなら intensity の無い点群でも動くように）。
    """
    off = {f.name: f.offset for f in m.fields}
    missing = [k for k in ('x', 'y', 'z') if k not in off]
    if missing:
        raise RuntimeError(f'{CLOUD_TOPIC} に {missing} の field が無い')
    names, offs = ['x', 'y', 'z'], [off['x'], off['y'], off['z']]
    if 'intensity' in off:
        names.append('i')
        offs.append(off['intensity'])
    dt = np.dtype({'names': names, 'formats': ['<f4'] * len(names), 'offsets': offs,
                   'itemsize': m.point_step})
    a = np.frombuffer(bytes(m.data), dtype=dt)
    P = np.c_[a['x'], a['y'], a['z']].astype(float)
    ok = np.isfinite(P).all(1)
    return P[ok], (a['i'][ok].astype(float) if 'i' in names else None)


def read_bag(path: str, n_frames: int, max_gap: float):
    """2 回読む。1 回目で時刻と TF・camera_info、2 回目で選んだ点群と画像だけを取り出す。

    全部を保持すると 12 s の bag でも点群 75 MB・画像 30 MB になるので、選んだものだけ残す。
    """
    rosbag2_py, deser, CameraInfo, CompressedImage, PointCloud2, TFMessage = _import_ros()

    def open_reader(topics):
        r = rosbag2_py.SequentialReader()
        r.open(rosbag2_py.StorageOptions(uri=path, storage_id=''),
               rosbag2_py.ConverterOptions('cdr', 'cdr'))
        r.set_filter(rosbag2_py.StorageFilter(topics=topics))
        return r

    edges, info, cs, ims = {}, None, [], []
    r = open_reader(['/tf_static', INFO_TOPIC, CLOUD_TOPIC, IMAGE_TOPIC])
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic == '/tf_static':
            for tr in deser(data, TFMessage).transforms:
                q, t = tr.transform.rotation, tr.transform.translation
                new = (tr.header.frame_id, make_T((t.x, t.y, t.z),
                                                  quat_to_R(q.x, q.y, q.z, q.w)))
                warn_tf_conflict(edges, tr.child_frame_id, new, path)
                edges[tr.child_frame_id] = new
        elif topic == INFO_TOPIC:
            if info is None:
                info = deser(data, CameraInfo)
        elif topic == CLOUD_TOPIC:
            cs.append(_stamp(deser(data, PointCloud2).header))
        else:
            ims.append(_stamp(deser(data, CompressedImage).header))
    if info is None:
        raise RuntimeError(f'{INFO_TOPIC} が無い')
    pairs = pair_frames(cs, ims, n_frames, max_gap)
    want_c = {c for c, _, _ in pairs}
    want_i = {i for _, i, _ in pairs}
    clouds, images, frame_id = {}, {}, None
    ci = ii = 0
    r = open_reader([CLOUD_TOPIC, IMAGE_TOPIC])
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic == CLOUD_TOPIC:
            if ci in want_c:
                m = deser(data, PointCloud2)
                clouds[ci] = _cloud_xyzi(m)
                frame_id = m.header.frame_id
            ci += 1
        else:
            if ii in want_i:
                m = deser(data, CompressedImage)
                im = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_COLOR)
                if im is None:
                    raise RuntimeError(f'{IMAGE_TOPIC} の #{ii} を復号できない'
                                       f'（format {m.format!r}）')
                images[ii] = im
            ii += 1
    return edges, info, pairs, clouds, images, frame_id, (len(cs), len(ims))


def main() -> int:
    ap = argparse.ArgumentParser(description='LiDAR 点群をカラー画像に重ねる（#146）')
    ap.add_argument('bags', nargs='+', help='rosbag2 のディレクトリ（読むだけ）')
    ap.add_argument('--out', required=True, help='出力先のディレクトリ')
    ap.add_argument('--frames', type=int, default=3, help='bag ごとの点群の本数（等間隔）')
    ap.add_argument('--max-gap', type=float, default=0.05,
                    help='点群と画像の header.stamp の差の上限 [s]（既定 0.05 = 点群周期の半分）')
    ap.add_argument('--camera-xyz', type=float, nargs=3, metavar=('X', 'Y', 'Z'),
                    help='base_link→camera_link の並進を置き換える [m]')
    ap.add_argument('--camera-rpy', type=float, nargs=3, metavar=('R', 'P', 'Y'),
                    help='base_link→camera_link の RPY を置き換える [deg]')
    ap.add_argument('--sweep', action='store_true',
                    help='±1°・±3 cm ずらした候補も描き、一覧（_sweep.png）にする')
    ap.add_argument('--crop', type=int, nargs=4, metavar=('U0', 'V0', 'U1', 'V1'),
                    help='一覧に使う範囲 [px]（個々の PNG は全体のまま）')
    ap.add_argument('--zoom', type=float, default=1.0, help='一覧の切り出しの拡大率')
    ap.add_argument('--cols', type=int, default=5, help='一覧の列の数')
    ap.add_argument('--only', nargs='+', metavar='NAME',
                    help='--sweep の候補を名前で絞る（例: base pitch+1 pitch-1）')
    ap.add_argument('--color-by', choices=('range', 'intensity'), default='range',
                    help='点の色。intensity は路面の白線と画像の白線を比べるとき')
    ap.add_argument('--vmin', type=float, help='色の下限（既定 range 0.5 m / intensity 0）')
    ap.add_argument('--vmax', type=float, help='色の上限（既定 range 10 m / intensity 40）')
    ap.add_argument('--radius', type=int, default=2, help='点の半径 [px]')
    ap.add_argument('--no-singles', action='store_true',
                    help='--sweep のとき、候補ごとの PNG を書かず一覧だけにする')
    args = ap.parse_args()

    # 一覧の描画は数枚なので 1 スレッドで足りる。録画や他の解析と同時に回しても邪魔しない。
    cv2.setNumThreads(1)
    out = Path(args.out).expanduser()
    out.mkdir(parents=True, exist_ok=True)
    variants = SWEEP if args.sweep else SWEEP[:1]
    if args.only:
        unknown = set(args.only) - {v[0] for v in SWEEP}
        if unknown:
            ap.error(f'--only に無い候補: {sorted(unknown)}（{[v[0] for v in SWEEP]}）')
        variants = [v for v in variants if v[0] in args.only]
        if not variants:
            ap.error('--only で候補が 1 つも残らない（--sweep なしで選べるのは base だけ）')
    if args.crop:
        u0, v0, u1, v1 = args.crop
        if not (0 <= u0 < u1 and 0 <= v0 < v1):
            ap.error(f'--crop は 0 ≤ U0 < U1、0 ≤ V0 < V1: {args.crop}')
    if args.zoom <= 0:
        ap.error(f'--zoom は正: {args.zoom}')
    # 置き換えたときは候補名に値を入れ、記録の値の絵と同じ名前にならないようにする。
    tag = ''
    if args.camera_xyz or args.camera_rpy:
        parts = []
        if args.camera_xyz:
            parts += [f'{k}{v:.3f}' for k, v in zip('xyz', args.camera_xyz)]
        if args.camera_rpy:
            parts += [f'{k}{v:.2f}' for k, v in zip('rpy', args.camera_rpy)]
        tag = 'ovr-' + '_'.join(parts) + '_'
    # intensity の既定 0〜40: 2026-11-16 の bag の 3〜9 m の路面は 10〜90 % 点で 4〜16、縁石・
    # 草の縁で 34 まで。白線は強くならず、逆に 1〜4 に落ちる（理由は確かめていない）ので、
    # 上限を 255 にすると全部同じ色になる。
    vmin = args.vmin if args.vmin is not None else (0.5 if args.color_by == 'range' else 0.0)
    vmax = args.vmax if args.vmax is not None else (10.0 if args.color_by == 'range' else 40.0)
    summary = {'args': vars(args), 'bags': {}}
    n_pairs = 0

    for bag in args.bags:
        name = Path(bag.rstrip('/')).name
        edges, info, pairs, clouds, images, frame_id, counts = read_bag(
            bag, args.frames, args.max_gap)
        if not pairs:
            print(f'{name}: --max-gap {args.max_gap} s 以内の組が無い', file=sys.stderr)
            continue
        cam_frame = info.header.frame_id
        if args.color_by == 'intensity' and any(c[1] is None for c in clouds.values()):
            raise RuntimeError(f'{name}: {CLOUD_TOPIC} に intensity の field が無い'
                               '（--color-by range を使う）')
        if args.crop and (args.crop[2] > info.width or args.crop[3] > info.height):
            raise RuntimeError(f'{name}: --crop {args.crop} が画像 {info.width}x{info.height} '
                               'の外に出る')
        if CAM_CHILD not in edges or edges[CAM_CHILD][0] != CAM_PARENT:
            raise RuntimeError(f'{name}: /tf_static に {CAM_PARENT}→{CAM_CHILD} が無い')
        T_bc_rec = edges[CAM_CHILD][1]
        K = np.array(info.k).reshape(3, 3)
        D = np.array(info.d, float)
        rec_rpy = [math.degrees(a) for a in R_to_rpy(T_bc_rec[:3, :3])]
        bag_sum = {
            'counts': {'clouds': counts[0], 'images': counts[1]},
            'cloud_frame': frame_id, 'camera_frame': cam_frame,
            'camera_info': {'width': info.width, 'height': info.height,
                            'distortion_model': info.distortion_model,
                            'd': list(D), 'k': list(info.k)},
            'recorded_base_to_camera_link': {'xyz': T_bc_rec[:3, 3].tolist(),
                                             'rpy_deg': rec_rpy},
            'candidates': {},
            'frames': [],
        }
        print(f'{name}: TF base_link→camera_link 記録値 xyz={T_bc_rec[:3, 3].round(4).tolist()} '
              f'rpy_deg={np.round(rec_rpy, 3).tolist()}、{info.distortion_model} D={D.tolist()}')
        for ci, ii, gap in pairs:
            P, inten = clouds[ci]
            img = images[ii]
            # camera_info の K はその大きさの画像の画素なので、違えば投影は意味をなさない
            # （カラーの解像度を変えて記録し、camera_info が古いままの場合など）。
            if img.shape[:2] != (info.height, info.width):
                raise RuntimeError(f'{name}: 画像 #{ii} が {img.shape[1]}x{img.shape[0]} で、'
                                   f'camera_info の {info.width}x{info.height} と違う')
            rng = np.linalg.norm(P, axis=1)
            val = rng if args.color_by == 'range' else inten
            tiles = []
            for vbase, dxyz, drpy in variants:
                vname = tag + vbase
                T_bc = perturb_edge(T_bc_rec, args.camera_xyz, args.camera_rpy, dxyz, drpy)
                bag_sum['candidates'][vname] = {
                    'xyz': T_bc[:3, 3].tolist(),
                    'rpy_deg': [math.degrees(a) for a in R_to_rpy(T_bc[:3, :3])]}
                e = dict(edges)
                e[CAM_CHILD] = (CAM_PARENT, T_bc)
                T = chain_T(e, cam_frame, frame_id)
                Pc = P @ T[:3, :3].T + T[:3, 3]
                uv, ok = project(Pc, K, D, info.distortion_model, info.width, info.height)
                label = f'{name} #{ci} {vname} (dt {gap * 1e3:+.0f} ms)'
                im = draw_overlay(img, uv[ok], rng[ok], val[ok], vmin, vmax, args.radius, label)
                if not (args.sweep and args.no_singles):
                    cv2.imwrite(str(out / f'{name}_{ci:03d}_{vname}.png'), im)
                if args.sweep:
                    if args.crop:
                        u0, v0, u1, v1 = args.crop
                        t = im[v0:v1, u0:u1]
                        t = cv2.resize(t, None, fx=args.zoom, fy=args.zoom,
                                       interpolation=cv2.INTER_NEAREST)
                        # 切り出すとラベルが消えるので、候補名だけを書き直す。
                        cv2.putText(t, vname, (6, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                                    (0, 0, 0), 3, cv2.LINE_AA)
                        cv2.putText(t, vname, (6, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                                    (255, 255, 255), 1, cv2.LINE_AA)
                    else:
                        t = im
                    tiles.append(t)
            if args.sweep:
                cv2.imwrite(str(out / f'{name}_{ci:03d}_sweep.png'), montage(tiles, args.cols))
            bag_sum['frames'].append({'cloud_index': ci, 'image_index': ii,
                                      'gap_s': gap, 'points': int(len(P))})
            print(f'  点群 #{ci} ↔ 画像 #{ii}（差 {gap * 1e3:+.1f} ms）')
            n_pairs += 1
        summary['bags'][name] = bag_sum
    (out / 'summary.json').write_text(json.dumps(summary, indent=1, ensure_ascii=False))
    if n_pairs == 0:
        print('どの bag でも点群と画像の組ができなかった', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
