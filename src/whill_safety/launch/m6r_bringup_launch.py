"""M6-R unified bringup (Issue #66 / M6R-2).

Single command that stacks the M4-R odom layer under the M6-R
scan-to-map localizer:

  1. `whill_localization/odom_bringup_launch.py` — sensors + WHILL driver
     + M4-R EKF. Publishes `odom -> base_link` and the
     `base_link -> {imu_link, velodyne, camera_link}` static chain.
  2. `lidar_localization_ros2/lidar_localization.launch.py` (upstream
     LifecycleNode with configure -> active transitions built in).
     Publishes `map -> odom` when a scan matches the loaded PCD. Its
     `odom` subscription is remapped to the M4-R EKF `/odometry/filtered`
     so the localizer runs with an odometry constraint (Issue #108); see
     `config/m6r_lidar_localization.yaml` for the use_odom rationale.

Resulting TF chain after both settle (REP-105):

    map (lidar_localization)
    └── odom (ekf_filter_node, M4-R)
        └── base_link (EKF-integrated, smooth)
            ├── imu_link, velodyne, camera_link (static, PR #74 pitch=-8)

Map selection: pass `site:=<name>`. The launch resolves
`docs/maps/<site>/static.pcd` at launch time and injects it as the
localizer's `map_path` param via a generated per-run yaml under
`/tmp/`. The rest of the NDT tuning (score_threshold, ndt_resolution,
...) comes from `config/m6r_lidar_localization.yaml` verbatim.

Mutual exclusion (this launch is transitive — running ANY of the
included launches in parallel duplicates the entire subtree):

  - Do NOT run `whill_sensors_bringup/sensors_launch.py`. This launch
    includes it via `odom_bringup_launch.py`. 2026-07-16 field
    measured `/velodyne_points` at 39.4 Hz (4× normal) with the
    parallel run, RealSense contended for the USB device and looped
    on error, and every safety-critical node (ekf, failsafe,
    lidar_localization, twist_mux) doubled.
  - Do NOT run `whill_localization/odom_bringup_launch.py`. Same
    reason — this launch includes it directly.
  - Do NOT run `whill_localization/localization_launch.py` (FAST-LIO).
    FAST-LIO was frozen as a runtime localizer by the 2026-06-11
    platform pivot; it is retained only for offline map-making.

Node ownership (which launch is the sole author):

  velodyne_driver_node, velodyne_pointcloud_transform_node,
  velodyne_laserscan_node               -> sensors_launch (included)
  rt_usb_9axisimu_driver, imu_sign_corrector,
  static_transform_publisher × 3        -> sensors_launch (included)
  whill_driver                          -> odom_bringup (included)
  ekf_filter_node                       -> odom_bringup (included)
  lidar_localization                    -> this launch
  failsafe_node, twist_mux              -> safety_launch (included)

Everything above is authored ONCE by this bringup. Running anything
extra at the sensor / odom / localizer layer duplicates those nodes.

To operate (SINGLE terminal — do not open a second bringup terminal):

    ros2 launch whill_safety m6r_bringup_launch.py \\
        site:=campus-m8

Then in RViz, use "2D Pose Estimate" to publish `/initialpose`. The
localizer converges in a few seconds, `map -> odom` starts flowing,
and `/pcl_pose` tracks the chair through the map.

Verification (fresh terminal, after ~20 s):

    ros2 node list | sort | uniq -c | sort -rn | head
    # every count MUST be 1 — a "2 /velodyne_driver_node" line means a
    # duplicate bringup is running

For bag replay use `scripts/m6r_smoke_test.sh` instead of this launch;
that script sets `use_sim_time` and publishes an initial pose from a
script, both of which live-operation does not need.

RealSense: pass `realsense:=true` to also start the D435. Default off
because the D435 is not consumed by the M6-R runtime stack and past
USB 2.1 enumeration issues make an accidental start expensive.
"""

import os
import tempfile

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
# SetRemap lives in launch_ros.actions, NOT launch.actions — importing it
# from the latter raises ImportError only at launch-description evaluation
# time (colcon build stays green), which is why the CLAUDE.md rule requires
# `--show-args` after touching this file.
from launch_ros.actions import SetRemap


_MAPS_ROOT_ENV = 'WHILL_MAPS_ROOT'
_DEFAULT_MAPS_ROOT_REL = os.path.join('docs', 'maps')
# 2026-07-12 M6R-2 live acceptance PASS was at the `campus` map's origin
# (工農研横). `campus-outdoor-corrected` is the M6R-1 smoke map (7号館
# 発進地点) and would reject every scan on a chair started at 工農研横.
# Keep the smoke map available via explicit `site:=campus-outdoor-corrected`.
# 2026-11-13: 既定を campus-m8 に変えた（ユーザー判断、#190）。理由：#186 の
# LiDAR の TF と Hi-Res 校正で、07-24 の bag の NDT 再生の fitness が旧 campus
# より小さく（docs/maps/campus-m8/README.md 4 節）、#186 は main に入った。
# 発進点は旧 campus と同じ工農研横（原点のずれ 0.07 m）。旧 `campus` は
# `site:=campus` で選べる fallback として残す。屋外の受入（#156）はこの既定で行う。
# static.pcd は Git 管理外なので、checkout に正本を複製しないと起動時に止まる。
_DEFAULT_SITE = 'campus-m8'


def _repo_root_from_pkg_share(pkg_share):
    """Recover the repo root from an installed package share dir.

    A colcon install puts our share at `<repo>/install/whill_safety/share/
    whill_safety`. Walking up four levels gets us to the repo root reliably.
    This lookup runs at launch time so it does not have to be robust to
    every possible install layout — but it does need to handle the
    developer's `install/` layout without breaking. `WHILL_MAPS_ROOT` is
    the escape hatch.
    """
    return os.path.abspath(os.path.join(pkg_share, '..', '..', '..', '..'))


def _generate_localizer_launch(context):
    """Compute map_path from the site arg and hand the upstream launch a
    per-run yaml with map_path already filled in.

    Runs at launch time (OpaqueFunction) so the site arg is resolved from
    LaunchConfiguration and the yaml is materialised before
    IncludeLaunchDescription loads the upstream launch.
    """
    site = LaunchConfiguration('site').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context)

    pkg_share = get_package_share_directory('whill_safety')
    template_path = os.path.join(pkg_share, 'config', 'm6r_lidar_localization.yaml')

    # Locate the map. Prefer WHILL_MAPS_ROOT (used by the smoke test wrappers)
    # so a reviewer can point at an alternate maps registry without editing
    # this file. Fall back to the docs/maps/ layout under the repo root.
    maps_root = os.environ.get(_MAPS_ROOT_ENV)
    if not maps_root:
        maps_root = os.path.join(_repo_root_from_pkg_share(pkg_share), _DEFAULT_MAPS_ROOT_REL)
    map_pcd = os.path.abspath(os.path.join(maps_root, site, 'static.pcd'))

    if not os.path.isfile(map_pcd):
        raise RuntimeError(
            f'm6r_bringup: static.pcd not found for site={site!r}.\n'
            f'  Looked at: {map_pcd}\n'
            f'  Set {_MAPS_ROOT_ENV}=<path> to override the maps registry '
            f'root, or run:\n'
            f'    ls {maps_root}\n'
            f'  to see the available sites.\n'
            # static.pcd は Git 管理外なので、既定の campus-m8 は checkout の後に
            # 正本を複製するまで必ずここで止まる。手順の場所をその場で示す。
            f'  static.pcd は Git 管理外。campus-m8 なら '
            f'docs/maps/campus-m8/README.md 2 節「static.pcd の置き場」の手順で '
            f'正本を複製する（旧地図は site:=campus）。'
        )

    with open(template_path) as f:
        params = yaml.safe_load(f)
    # Fill map_path in the wildcard node namespace ("/**") so the localizer
    # picks it up regardless of the actual node name at runtime.
    params['/**']['ros__parameters']['map_path'] = map_pcd

    # Write to a per-launch tempfile. NamedTemporaryFile keeps the file
    # around after this function returns because delete=False; launch
    # subprocesses need the file to still exist when they load it.
    tmp = tempfile.NamedTemporaryFile(
        prefix='m6r_lidar_localization_',
        suffix='.yaml',
        delete=False,
        mode='w',
    )
    yaml.safe_dump(params, tmp)
    tmp.close()

    localizer_launch = os.path.join(
        get_package_share_directory('lidar_localization_ros2'),
        'launch',
        'lidar_localization.launch.py',
    )

    # Odometry constraint wiring (Issue #108). The localizer subscribes to
    # `odom` (nav_msgs/Odometry, component.cpp:998) when `use_odom: true`, but
    # the upstream launch only exposes remaps for /cloud, /twist and /imu —
    # there is no odom_topic argument. Wrap the include in a scoped
    # GroupAction + SetRemap so the odom subscription resolves to the M4-R EKF
    # output without editing the third_party launch. `/odom` (the subscription
    # is created relative in the root namespace, i.e. `/odom`) -> the EKF's
    # `/odometry/filtered`. best_effort sub (SensorDataQoS) accepts the EKF's
    # reliable publisher, so no QoS bridge is needed.
    return [
        GroupAction([
            SetRemap(src='/odom', dst='/odometry/filtered'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(localizer_launch),
                launch_arguments={
                    'localization_param_dir': tmp.name,
                    'cloud_topic': '/velodyne_points',
                    # /imu is remapped to the REP-145 sign-corrected topic
                    # (imu_sign_corrector, Issue #56), not the raw driver
                    # output. Today (2026-07-12) use_imu_preintegration is
                    # false so this value is not consumed, but future flips
                    # to true would silently integrate the wrong-sign gravity
                    # if /imu/data_raw were wired here. Matches M4-R EKF
                    # (ekf_odom.yaml:109) and M6R-1 smoke_test.sh:199.
                    'imu_topic': '/imu/data_rep145',
                    # Upstream default is true. That path syncs each scan
                    # against /imu preintegration; with /imu absent (which is
                    # our operating condition — use_imu:false in the yaml)
                    # the scan callback stalls forever. Verified 2026-07-12
                    # M6R-2 live: a solo run with this flag flipped false is
                    # what unblocked the acceptance PASS (docs/m6r-bench-data/
                    # 2026-07-12-acceptance-campus/manifest.yaml, root cause
                    # #2). M4-R EKF already consumes IMU downstream, so any
                    # preintegration inside the localizer would double-count.
                    'use_imu_preintegration': 'false',
                    # The M4-R static TF chain already publishes base_link ->
                    # velodyne (PR #61 / PR #74 pitch fix). Suppressing the
                    # upstream's own base -> lidar identity avoids two
                    # publishers on the same TF edge.
                    'publish_lidar_tf': 'false',
                    'use_sim_time': use_sim_time,
                }.items(),
            ),
        ]),
    ]


def generate_launch_description():
    odom_bringup_launch = os.path.join(
        get_package_share_directory('whill_localization'),
        'launch',
        'odom_bringup_launch.py',
    )
    safety_launch = os.path.join(
        get_package_share_directory('whill_safety'),
        'launch',
        'safety_launch.py',
    )
    # Same default as sensors_launch.py (#144); forwarded via odom_bringup.
    hires_calibration = os.path.join(
        get_package_share_directory('velodyne_pointcloud'),
        'params', 'VLP16_hires_db.yaml')

    teleop_joy_launch = os.path.join(
        get_package_share_directory('whill_safety'),
        'launch',
        'teleop_joy_launch.py',
    )

    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument(
            'site',
            default_value=_DEFAULT_SITE,
            description='Name of the map directory under docs/maps/ to '
                        'load. Resolves to <maps_root>/<site>/static.pcd '
                        'at launch time. Override the maps root itself '
                        'with the WHILL_MAPS_ROOT env var if you are not '
                        'launching from a colcon workspace that mirrors '
                        'this repo layout.'),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Forwarded to the M4-R EKF, the localizer, and '
                        'the safety layer. Keep false for live sensor '
                        'operation. Flip true if you are launching this '
                        'against a bag played with --clock (rare — '
                        'scripts/m6r_smoke_test.sh is the usual bag-'
                        'replay entry point).'),
        DeclareLaunchArgument(
            'failsafe_layer_d_rescue',
            default_value='false',
            description='Forwarded to safety_launch (Issue #161, ADR-0013 '
                        'proposed). true = while only Layer D stops the '
                        'chair, failsafe relays teleop reverse/rotate on '
                        '/cmd_vel_safety.'),
        DeclareLaunchArgument(
            'realsense',
            default_value='false',
            description='Forward to sensors_launch to start the D435. Off '
                        'by default — the D435 is not consumed by the M6-R '
                        'runtime stack, and past USB 2.1 enumeration issues '
                        'make an accidental start expensive. Flip true for '
                        'camera-specific tests.'),
        DeclareLaunchArgument(
            'velodyne_calibration',
            default_value=hires_calibration,
            description='Forwarded to sensors_launch.py: Velodyne '
                        'elevation table. Default VLP16_hires_db.yaml '
                        '(#144). The map must have been built from '
                        'clouds with the same table.'),
        DeclareLaunchArgument(
            'failsafe_startup_grace_sec',
            default_value='0.0',
            description='Forwarded to safety_launch (Issue #159). 0.0 = '
                        'never-arrived inputs are only logged; > 0 = they '
                        'stop the chair after this many seconds.'),
        DeclareLaunchArgument(
            'failsafe_scan_silent_sec',
            default_value='0.0',
            description='Forwarded to safety_launch (Issue #193). /scan '
                        'silent this long after its first message stops '
                        'the chair (D:scan_silent); 0.0 (default) disables '
                        'it. Recommended 0.5 after the #156 field check.'),
        DeclareLaunchArgument(
            'joy',
            default_value='false',
            description='true でゲームパッド teleop（teleop_joy_launch.py, '
                        'Issue #214）も起動する。PS5、L1 を押している'
                        '間だけ /cmd_vel_teleop を出す。既定 false: '
                        'ゲームパッドが無いと joy_node が開けずに警告を出し'
                        '続けるため。'),

        # M4-R odom layer: sensors + driver + EKF.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(odom_bringup_launch),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'realsense': LaunchConfiguration('realsense'),
                'velodyne_calibration':
                    LaunchConfiguration('velodyne_calibration'),
            }.items()),

        # M6-R scan-to-map localizer. Wrapped in an OpaqueFunction so the
        # `site` arg is resolved (and validated to an actual file on disk)
        # before the upstream launch loads.
        OpaqueFunction(function=_generate_localizer_launch),

        # M6R-3 lite safety layer (failsafe_node + twist_mux). Runs
        # regardless of whether Nav2 (M6R-4) is up: with no Nav2 there
        # is simply nothing on /cmd_vel_nav for the mux to forward, and
        # /cmd_vel_safety fires only when a failsafe layer trips.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(safety_launch),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'failsafe_layer_d_rescue':
                    LaunchConfiguration('failsafe_layer_d_rescue'),
                'failsafe_startup_grace_sec':
                    LaunchConfiguration('failsafe_startup_grace_sec'),
                'failsafe_scan_silent_sec':
                    LaunchConfiguration('failsafe_scan_silent_sec'),
            }.items()),

        # ゲームパッド teleop（#214）。twist_mux の teleop 枠に入るので
        # safety_launch の後ろに置く。
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(teleop_joy_launch),
            condition=IfCondition(LaunchConfiguration('joy')),
            launch_arguments={'use_sim_time': use_sim_time}.items()),
    ])
