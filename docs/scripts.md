# スクリプト一覧

`scripts/` の索引。起動順序は [runbook](runbook-live-demo.md)、ビルドは [開発環境](development.md)。

引数・依存・出力先は各スクリプトの冒頭を読む。引数なしで実行して使い方を調べない（セットアップや実機動作が始まるものがある）。

## セットアップ

| ファイル | 用途 |
| --- | --- |
| `install_ros2_humble.sh` | ROS 2環境の導入 |
| `import_upstream.sh` | `whill_lab.repos` の取得、Patchwork++除外設定、rosdep |
| `install_udev_rules.sh` | `/dev/whill` / `/dev/imu` のudev規則 |
| `grant_serial_access.sh` | serialアクセス権の設定 |
| `install_velodyne_network.sh` | 有線NICのnetplan設定。引数はNIC名 |
| `configure_proxy.sh` | proxy関連の設定 |
| `install_cuda.sh` | CUDA環境の導入 |
| `install_glim.sh` | GLIMの導入 |
| `install_gril_calib.sh` | GRIL-Calibの導入 |
| `install_nvidia_suspend_fix.sh` | NVIDIA suspend/resume対策 |

OS・権限・ネットワークを変えるものがある。中身を確認してから実行する。構築済みの PC では不要。

## 実機・配車・検証

| ファイル | 用途・注意 |
| --- | --- |
| `start_stack.sh` | 実機bringup・Nav2・RVizの統合起動（#226）。既定は配車なし（実験）、`--dispatch` でTLS配車Webを加える（見学デモ）。地図・安全層・起動前の確認は両方で同じで、配車ありだけがwaypoints・証明書・Web背景の同期・8000/9090番を確かめる。既定は site campus-m8 / variant candidate（旧地図は --site campus）/ speed normal / ゲームパッドteleop（joy:=true、`--no-joy` で外す）。--dry-run（起動前の確認の一覧も表示）/ --preflight対応。Ctrl-C・SIGTERM・端末の終了（HUP）のどれでも、起動したlaunchとノードをsessionごと止めて残りを表示する（#194）。残ったときは起動時に表示するsession IDで `pgrep -a -s <sid,...>`、分からなければ `pgrep -af -- 'ros2 launch\|--ros-args'` で探してSIGTERM（後者は別ターミナルのbag再生などのノードも出るのでPIDを確かめる） |
| `start_dispatch_demo.sh` | `start_stack.sh --dispatch` と同じ（配車ありの入口。既存の手順・習慣のために残す） |
| `m6r_preflight.sh` | check 0〜5の走行前検査 |
| `m6r_smoke_test.sh` | bag再生でlocalizer等を検証する入口 |
| `m6r_record_calib_bag.sh` | 校正用bagの記録 |
| `record_avoidance_bag.sh` | 屋外試験の bag を mcap で `~/bags/<run>/` に記録する。`--profile static`（#149 静止確認、D435 必須）/ `drive`（#156 受け入れ・比較、既定）。RMW・DDS XML・NIC・governor・入力トピックを録画前に確かめる。記録後に全トピックの件数を `<run>/drop_counts.csv` へ足す（欠落率は周期の基準がある `/velodyne_points` 10 Hz だけ。他の基準は #219 で決める） |
| `mux_selection_from_bag.py` | drive の bag から、twist_mux が時刻ごとにどの入力（safety / teleop / navigation / none）を選んでいたかを再構成する（#215）。humble の twist_mux は選択を出さないので、3 つの入力の到着時刻と `src/whill_safety/config/twist_mux.yaml` の priority・timeout で同じ判定をし、`/cmd_vel` の各メッセージを同じ内容の入力と突き合わせて一致を確かめる。出力は `--out` の下の区間の CSV（区間ごとの出したはずの件数と記録された `/cmd_vel` の件数つき。何も出さない勝者の区間を見分ける）・`/cmd_vel` の出所の CSV・`summary.json`（一致の件数と一致率、内容で出所を決められなかった出力は ambiguous として別に数える、使った yaml の sha256）。記録時と設定が違う bag は `--config` でそのときの yaml を渡す。bag は読むだけ |
| `check_object_placement.py` | 静止確認の bag で、置いた物と床が base_link のどこに出るかを LiDAR と深度で求める（#149、[計画書](plans/2026-10-28-avoidance-baseline.md) §4.2）。TF の既定値は校正台帳 §2.1（2026-11-13 のテープ固定より前の bag は計画書行の値を渡す）。見えるはずの物の未検出も報告する |
| `move_bags.py` | `docs/` の bag を `~/bags/` へ移す。既定は確認だけ（[置き場](bags.md)） |
| `m7_make_tls_cert.sh` | 配車Webの証明書作成。接続先IPを指定 |
| `m7_https_server.py` | dispatch launchが使うHTTPS配信 |
| `m7_make_web_map.py` | YAMLの画像からWeb背景とmetaを生成 |
| `check_map_sync.py` | Web背景とmetaがNav2の地図YAMLと揃っているかを確かめる（demo_regression・起動前検査が実行） |
| `mock_navigate_to_pose.py` | 模擬Nav2 action。実機bringupを再現しない |
| `m7_ws_smoke.py` | rosbridge経由の投入・取消を含むE2E検証。実機での受動診断には使わない |
| `m4r3_ekf_bench.py` | bagによるEKFの解析 |
| `check_static.py` | IMU bagの静止区間の解析 |

## SLAM・動的除去・校正

| ファイル | 用途 |
| --- | --- |
| `m5r3_run_glim.sh` | GLIMのオフライン実行 |
| `velodyne_reproject_bag.py` | 誤った校正で記録した点群を、ring を使って正しい校正へ補正した bag を作る（入力は読むだけ） |
| `velodyne_reproject_verify.sh`, `velodyne_compare_clouds.py` | 上の補正を、パケットのある bag でドライバ（velodyne_transform_node）の出力と点ごとに比べる（[手順](maps/campus-m8/README.md)） |
| `lidar_floor_fit.py` | 静止 bag の床面から base_link→velodyne の z・roll・pitch を求める（校正台帳 §2.1 の出典） |
| `lidar_yaw_from_drive.py` | 走行 bag の NDT の姿勢（記録の `/pcl_pose` か `ndt_replay_compare.py` の `poses_full.txt`）から、進んだ向きと車体の向きの差で base_link→velodyne の yaw を求める（#149、[方法](lidar-yaw-measurement.md)）。`--stops` で停止の組を使う |
| `overlay_lidar_on_image.py` | 静止 bag の LiDAR 点群を D435 のカラー画像に重ね、base_link→camera_link が合っているかを目で確かめる（#146）。変換は bag の `/tf_static`（velodyne → base_link → camera_link → color optical）、投影は `camera_info` の K・D（plumb_bob と 8 係数の rational_polynomial）。確かめられるのは LiDAR に対するカメラの姿勢で、base_link→velodyne の誤差（未測定の yaw など）も同じずれとして混ざる。x（光軸の向きの前後）は画像がほとんど動かない（fx·X·dx/Z²、2 m 先で 3 cm でも 1〜2 px）ので検証できず、`--sweep` の x±3cm は確認に使わない。点群と画像は header.stamp の差 `--max-gap`（既定 0.05 s）以内で組む。`--camera-xyz` / `--camera-rpy` で camera_link の値を置き換え（出力名に `ovr-<値>` が付き、`summary.json` に候補ごとの使った値が残る）、`--sweep` で ±1°・±3 cm ずらした候補の一覧（`--crop` `--zoom` で拡大）を出す。`--color-by intensity` で路面の白線と比べる。ROS の Python パスは `-I` でも足す。bag は読むだけ |
| `imu_investigation/` | GLIM の IMU 調査（#147）の対照実験と解析。[報告](reports/2026-11-02-glim-imu-root-cause.md) |
| `m5r3_export_merged_ply.py` | 結合点群の出力 |
| `m5r_glim_to_pcd.py` | GLIM結果のPCD化 |
| `m5r_run_dufomap.sh`, `m5r_run_dufomap_core.py` | DUFOMap処理 |
| `m5r_dufomap_diff.py` | 動的除去の差分解析 |
| `m5r3_loop_error.py`, `m5r3_b1_numeric.py` | 地図のループ・高さずれ解析 |
| `map_tilt_metrics.py` | 地図の傾き（軌跡の平面、始点・終点の地面）と点数。campus の 1.81° と同じ式 |
| `map_align.py` | 同じ bag から作った2つの地図の座標変換を、軌跡の同時刻の点から求める。waypoint の写像と局所差も出す |
| `m5r4_run_gril_calib.sh` | LiDAR / IMU校正 |

## 占有格子・v2マスク

| ファイル | 用途 |
| --- | --- |
| `pcd_to_occupancy_v2.py` | v2用レイヤ・占有格子生成 |
| `clean_isolated_occupancy.py` | 孤立セルの除去 |
| `init_v2_sidecars.py` | v2マスクの初期化 |
| `gen_auto_free_mask.py` | 自動free mask生成 |
| `compose_occupancy.py` | レイヤとマスクの合成 |
| `pipeline_v2_verify.py` | v2成果物の検証 |
| `map_transfer_masks.py` | 旧地図の手塗り（マスクと final.pgm への直接の塗り）を、作り直した地図の格子へ写した候補を作る。確定はしない |
| `map_route_check.py` | 配車地点が FREE にあり、車体の幅でつながるかを確かめる（Nav2 は動かさない） |
| `nav2_plan_check.py` | 地図ごとに map_server と planner_server だけを起動し（`nav2_params.yaml` の global_costmap・NavFn をそのまま使う）、配車地点の全ての順序つきの組で経路を計画する。成否、長さ、OCC・非 FREE までの最短距離、経路上のコスト、最初の地図からの経路のずれを出す（#154）。ROS 2 を source して使う。domain 87（0 は不可。同じ domain に map_server・planner_server が居れば止まる）、cmd_vel を出すノードは起動しない。届いた global costmap が読ませた pgm と一致しなければ計画せずに止まる。出力は `--out-dir` の `plans.json` と経路を重ねた `plans_crop.png` |
| `map_roadway_from_curbs.py` | static.pcd の地面の高さから縁石を抽出し、軌跡から領域成長して走行可能域（roadway）を自動で作る試作（#202）。手塗りの候補との IoU と、`--compose` で合成と配車4地点の確認まで行う。出力は `docs/maps/<site>/v2/experiments/202/`（大きい物は `~/bags/m8-experiments/202/`）。`--ground-npz` で PCD の代わりに `map_ground_raster_from_bag.py` の密な面を読み、`--intensity-npz` でその地面の強度が `--max-intensity`（既定 20）以上のセル（芝・植栽）を領域成長の壁に足す。既定の地図は変えない |
| `map_roadway_vs_gsi.py` | 走行可能域のマスクを、#205 の `map_georef_gsi.py` と同じ GSI の道路の面と比べ（IoU・precision・recall）、地面の強度で舗装と判定した面のうち手塗りに入っていない面積を数える（#202、202c）。出力は `docs/maps/<site>/v2/experiments/202c/intensity_gate/` |
| `map_gsi_edge_snap.py` | GSI の道路縁を 1 m の区間ごとに、法線方向 ±1.5 m で自分たちの証拠（段 > 構造物 > 反射強度）へ寄せ、補正後の道路の面・幅の検算（GSI・補正後・舗装の幅、差 0.5 m 超の一覧）・安全側の版を作る試作（#202、202d）。出力は `docs/maps/<site>/v2/experiments/202d/`、大きい物は `~/bags/m8-experiments/202d/`、GIMP 用の 2 枚は `~/bags/m8-experiments/gimp-layers/`。既定の地図は変えない |
| `map_widen_hand_roadway.py` | 手塗りの roadway を、202d の補正後の地理院の縁のうち段・構造物で寄せた区間（赤・橙）に面する所だけ、その縁まで外へ広げた候補を作る（#154、154w）。上限（既定 1.5 m）、補正後の縁の外側のセルは落とす、段・構造物（正方形で 1 セル太らせる）と keepout の優先、除外の箱（既定は Q2・R1・R5 の 5 か所）、手塗りに接する成分だけ。2026-11-19 の判断（R1〜R6）で、上限まで広がった区間はその区間の帯を全部落とし（`--capped-policy drop`、既定）、帯の中の 3 セル以下の段・構造物の点は手塗りの内側の塩と同じ規則で消す（roadway にだけ足して gen_auto_free_mask に消させる。`--band-salt-max-cells 3`、既定）。ただし 1 セル以下の隙間で並ぶ点は 1 つの塊とみなし、生垣・柵の点の格子は障害物として残す（`--band-salt-gap-cells 1`、既定。0 で手塗りの内側と同じ生の 8 連結）。`--compare-summary` で別の版の summary の主な数字を写す。前の振る舞いは `--capped-policy clip --band-salt-max-cells 0` と前の箱で再現できる。既存の合成（gen_auto_free_mask → compose_occupancy）で地図を作り、手塗りのまま合成した地図が今の既定の地図と同じことを確かめたうえで、waypoint の 4 地点・面積・inflation の余裕を比べる。入力が前回の広げた版と同じなら止まる（二重に広げない）。出力は `docs/maps/<site>/v2/experiments/154w/`、大きい物は `~/bags/m8-experiments/154w/`、GIMP 用は `~/bags/m8-experiments/gimp-layers/19_widened_candidate.png`。地図そのものは変えない（2026-11-19 に既定の版を手で `candidate` に採用した。入力と比べる地図の既定は、採用前の版を残した `*_hand`） |
| `map_ground_raster_from_bag.py` | bag の各スキャンを GLIM の軌跡（`traj_lidar.txt`）で直接地図に重ね、正本の DUFOMap のボクセルに入る点だけで、v2 の 5 cm の格子に点数・最小・下位百分位・最大・地面の強度の平均の面（npz）を作る（#202、202c）。GLIM は回し直さない。キャッシュで中断から再開できる。出力は `~/bags/m8-experiments/202c/` と確認画像の `docs/maps/<site>/v2/experiments/202c/` |
| `map_georef_gsi.py` | 国土地理院の地理院タイル（写真 z18、ベクトル z16）を取得し（`fetch`）、構造物層を GSI の建物に合わせて map → 平面直角座標系第IX系・緯度経度の変換を求め（`align`、`docs/maps/campus-m8/georef.yaml`）、写真の重ね絵と GSI の道路の面に対する IoU を出す（`report`）（#205、[説明](maps/campus-m8/reference-gsi.md)）。タイルは `~/bags/m8-experiments/205/raw/`。既定の地図は変えない |
| `audit_free_leaks.py` | free領域の漏れ解析 |
| `check_dds_nic.py` | DDS の XML の NIC と、LiDAR のサブネットを持つ実機の NIC の一致を確かめる |
| `check_device_aliases.sh` | `/dev/whill` `/dev/imu` が在り、udev 規則の VID:PID の機器を指すかを確かめる（preflight の check 0b） |
| `check_failsafe_inputs.sh` | failsafe の入力が届いているかを、同じ QoS で確かめる |
| `demo_regression.sh` | マージ前のデモ回帰チェック（[手順](regression-check.md)）。実機不要 |
| `regression/` | 回帰チェックの基準と bag 再生の検査。`ndt_replay_compare.py` は地図・LiDAR の TF・点群を選んで NDT の当てはまりを測る（[campus-m8](maps/campus-m8/README.md) の 4 節）。姿勢は `poses.txt`（yaw のみ）と `poses_full.txt`（四元数）に残す。`patchwork_height_compare.py` は Patchwork++ の設定値違いを同じフレームで比べる（[whill_perception](../src/whill_perception/README.md)） |
| `run_tests.sh` | 自作パッケージと `scripts/tests` のテストを1コマンドで回す（実機不要） |
| `tests/test_step_accessible.py` | 段差処理のテスト |
| `tests/test_check_object_placement.py` | `check_object_placement.py` の計算（校正表の判定・投影し直し・物の誤差・床の勾配）と、TF の既定値が launch・台帳と一致することのテスト（ROS 不要。ROS があれば bag の補正ツールとの一致も確かめる） |
| `tests/test_lidar_yaw_from_drive.py` | `lidar_yaw_from_drive.py` の符号・蛇行と前後の揺れへの頑健さ・後退・停止の組を、合成の走行で確かめるテスト（ROS 不要） |
| `tests/test_mux_selection_from_bag.py` | `mux_selection_from_bag.py` の再構成（優先度での上書き・0.5 秒の timeout とその境目・teleop を離した後・途切れ・timeout ≤ 0・priority 0 と丸め・同時刻）、yaml の読み方、`/cmd_vel` との突き合わせ（窓の端・1 対 1・ambiguous）を、合成のメッセージの列で確かめるテスト。priority・timeout は現行の `twist_mux.yaml` を読む。rosbag2_py があれば小さな bag を作って、無いトピックと 0 件のトピックの扱いも確かめる |
| `tests/test_overlay_lidar_on_image.py` | `overlay_lidar_on_image.py` の投影（光軸上・横と上のずれ・カメラの後ろ・plumb_bob と rational_polynomial が OpenCV と一致）、RPY の規約（固定値）、TF の連鎖と `/tf_static` の食い違いの警告、ずらしの符号（pitch + で物が上、yaw + で物が右）、点群と画像の組み方を合成の点で確かめるテスト（ROS 不要） |
| `tests/test_record_avoidance_bag.py` | `record_avoidance_bag.sh` の録画前の確認と記録後の確認のテスト（偽の ros2・ip。実機不要） |
| `tests/test_dispatch_demo_launcher.py` | `start_stack.sh` と入口 `start_dispatch_demo.sh` の引数・配車なしで配車の検査を含まないこと・static.pcd の有無と sha256 の検査・終了処理のテスト（ROS・車体は起動しない） |
| `tests/test_default_site_consistency.py` | 既定の site と variant が 3 つの launch・起動スクリプト・`check_map_sync.py` で揃っているかのテスト（ROS は使わない） |

地図生成は成果物を書き換える。現用地図を再生成する前に入力・出力先・mask を確認する。

## 退避したスクリプト（`scripts/archive/`）

現行の手順では使わない。旧地図の出所として残している。

| スクリプト | 用途 |
| --- | --- |
| `archive/pcd_to_occupancy_grid.py` | FAST-LIO が保存した PCD から占有格子を作る（旧 M5-b、`lab-legacy-m5b` の出所） |
| `archive/m5r_pcd_to_occupancy.py` | DUFOMap の PCD から占有格子を作る旧版（2026-07 の旧地図の出所）。現行は `pcd_to_occupancy_v2.py` |

2026-11-27 に削除したスクリプト：`setup_workspace.sh`、`pcd_to_traversability.py`、`m5r3_fix_imu_bag.py`。`git show 64f7a49:scripts/<名前>` で読める。
