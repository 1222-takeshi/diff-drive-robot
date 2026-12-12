# ddr_navigation

Nav2設定・launchパッケージ。

## 役割

- Nav2パラメータ
- SLAM Toolbox設定
- マップ保存・読み込み

## TF の前提

`slam.launch.py` は `base_link`→`laser_frame` の static TF を出さない。`laser_frame` は URDF（`ddr_description/urdf/ddr.urdf.xacro`）にあり、robot_state_publisher が `/tf_static` に出す。そのため `slam.launch.py` は `ddr_bringup/robot.launch.py`（または `ddr_description/display.launch.py`）と一緒に起動する。

## slam.launch.py の use_sim_time

`slam.launch.py` は引数 `use_sim_time`（既定 `false`）を持ち、同じ値をこの launch が起動する 2 つのノード（`slam_toolbox` と YDLIDAR ドライバ `ydlidar_ros2_driver_node`）の `use_sim_time` パラメータに渡す。

```
ros2 launch ddr_navigation slam.launch.py use_sim_time:=true
```

- 引数を省略すれば `false` で、実機の起動は従来どおり。
- `use_sim_time:=true` を付けても、この launch は YDLIDAR ドライバも起動する。シミュレータでは `/scan` が base driver 経由で来る（後述の `nav2_sim.launch.py` の節を参照）ため、この launch をそのまま sim の `/scan` 経路で使えるかは本 README では確認していない。
- 同じ `/clock` を使うため、`ddr_bringup` 側も `sim.launch.py`（`use_sim_time=true` 固定）か、`robot.launch.py use_sim_time:=true` で起動して揃える。
- 引数が 2 ノードへ渡ることは単体テスト（`test/test_launch_configuration.py`）で確認している。実際の起動（シミュレータでの TF の時刻外挿を含む）と実機での動作は未確認。

## シミュレータ用マップ（map_sim）

Unity シミュレータの部屋（内寸 4.0 m × 4.0 m、壁厚 0.05 m、DiffDriveRoomBuilder がコード生成）に対応する静的マップ。`maps/map_sim.pgm` / `maps/map_sim.yaml` を map_server で読み込む。

- 仕様：解像度 0.05 m、原点 [-2.5, -2.5, 0.0]、100×100 セル。内側は free、壁の帯（|x| または |y| が 2.0〜2.05 m）は occupied、外側は unknown。
- フレーム対応：map の原点＝部屋の中心＝ロボットの開始姿勢であり、シミュレータ起動時の ROS の odom 原点と一致する。軸は ROS 座標（x 前方、y 左方）で、Unity 側との変換は既存の約束どおり。
- 再生成：`python3 ros2_ws/src/ddr_navigation/tools/generate_sim_map.py`（リポジトリルートから実行）。決定的な生成で、再実行しても同じマップになる。
- 検証：同じスクリプトに `--verify` を付けると、コミット済みマップが部屋形状どおりか（中心とゴール候補3点が free、壁の帯が occupied、外側が unknown）を確認できる。単体テストは `ros2_ws/src/ddr_navigation/test/` にあり、`scripts/ci/run-check.sh nav-tests` で実行できる。

## シミュレータ用自己位置推定（AMCL）

`launch/localization_sim.launch.py` が map_server（map_sim）と AMCL を `use_sim_time=true` で起動する（中身は nav2_bringup の localization_launch.py にシミュレータ用の既定値を与えたもの）。パラメータは `config/nav2_params_sim.yaml`（自己位置推定の節と、後述のナビゲーションの節を同じファイルに置く）。

- AMCL は `set_initial_pose: true` で初期姿勢 (0, 0, 0) を明示する。部屋が正方形で `/scan` が4回対称の曖昧さを持つため、大域自己位置推定には頼らず、開始姿勢を錨にして追従させる。
- 起動順序は DDPlayer → `ddr_bringup sim.launch.py` → 本 launch。`/tf` で map→odom が継続して引け、`/amcl_pose` が開始姿勢付近に収束すれば成立。

### コンテナの前提（Nav2 の導入）

実行コンテナ（rus-ros-jazzy）には Nav2 が入っていないため、初回だけ次を行う。コンテナの再作成で消えるので、その都度必要。

```bash
docker exec rus-ros-jazzy bash -lc 'apt-get update && apt-get install -y ros-jazzy-navigation2 ros-jazzy-nav2-bringup'

（navigation2 メタパッケージには nav2_bringup が含まれないため、bringup は別途入れる。）
```

## シミュレータ用 Nav2 接続

`launch/nav2_sim.launch.py` が nav2_bringup の bringup_launch.py をシミュレータ用の既定値（map=map_sim.yaml、params_file=nav2_params_sim.yaml、use_sim_time=true、slam=false）で include し、自己位置推定とナビゲーション一式を起動する。実機用 `nav2.launch.py` と違い、LiDAR ドライバは起動しない（`/scan` はシミュレータから base driver 経由で来る）。

- 起動順序は DDPlayer → `ddr_bringup sim.launch.py` → 本 launch。コンテナへの Nav2 導入が前提（上記「コンテナの前提」参照）。
- 成立の目安：ライフサイクルノード（自己位置推定側2つとナビゲーション側一式）がすべて active になり、NavigateToPose のゴールを送るとロボットが自律走行して到達し、結果が SUCCEEDED になること。
- sim 用パラメータの実機用との主な違い（詳細は `config/nav2_params_sim.yaml` 内のコメント）：ゴール許容誤差を検証基準（位置 0.15 m・向き 0.20 rad）より厳しい 0.10 m / 0.15 rad に締めている。フットプリントは URDF の車体寸法 0.20 m × 0.15 m の矩形を使い、costmap と collision_monitor に共通させている。全節に use_sim_time=true を明示している。

## シミュレータ用 RTAB-Map（Sim Cam 検証）

新本線（Pi Camera 単眼＋融合オドメトリ＋RTAB-Map）の sim 先行検証用に、`launch/rtabmap_sim.launch.py` が RTAB-Map を単眼＋外部オドメトリ構成で起動する。Nav2 の sim 構成（`nav2_sim.launch.py`）とは分けてあり、同時には起動しない。

- 入力経路：画像はシミュレータのカメラモデルが出す `/camera/image_raw`（rgb8、640×480、10 Hz）と `/camera/camera_info`（同じ stamp で対）。オドメトリは base_driver の `/odom` トピック（sim では車輪オドメトリ、実機では融合オドメトリが入る受け口）。RTAB-Map の視覚オドメトリは単眼では使わず、外部オドメトリ入力＋ループ閉じ込み＋グラフ最適化の構成とする（`odom_frame_id` を空にしてトピック入力を選ぶのが rtabmap_ros の作法）。
- カメラの光学フレーム `camera_frame` は URDF（`ddr_description`）に定義し、robot_state_publisher が出す（laser_frame と同じ扱い）。取り付け位置（前方 0.09 m・上方 0.08 m）はシミュレータ側のカメラモデル配置と一致させてある。
- パラメータは `config/rtabmap_params_sim.yaml` に外出し。キーフレーム処理は 1 Hz（`Rtabmap/DetectionRate`）に絞る軽量構成。データベースは起動ごとに消して作り直す（`--delete_db_on_start`、保存先は launch 引数 `database_path`、既定 `/tmp/rtabmap_sim.db`）。
- 起動順序は DDPlayer → `ddr_bringup sim.launch.py` → 本 launch。
- 成立の目安：走行に伴い `/rtabmap/info` でノードが増え、map→odom の TF が引けること。ループ閉じ込み・壁再現率・到達の本計測は Sim Cam 検証の後段で行う（合格条件は `docs/roadmap.md` の事前登録どおり）。

### コンテナの前提（RTAB-Map の導入）

Nav2 と同様、実行コンテナには RTAB-Map が入っていないため、初回だけ次を行う。コンテナの再作成で消えるので、その都度必要。

```bash
docker exec rus-ros-jazzy bash -lc 'apt-get update && apt-get install -y ros-jazzy-rtabmap-ros'
```

## 状態

シミュレータ側は map_sim、AMCL による自己位置推定、Nav2 接続（単一ゴール到達の実証まで）実装済み。複数ゴールの正式な検証は MN3 で行う。実機向けは未実装。M4で着手予定。

### 実接続の確認記録（2026-11-28）

DDPlayer（robots-unity-sim のカメラ／超音波モデル入りビルド）と rus-ros-jazzy の組み合わせで確認した。

- カメラ：15 秒の観測窓で `/camera/image_raw` 130 件（約 8.6 Hz、公称 10 Hz）・`/camera/camera_info` 131 件を受信。stamp の対は 130/130 一致、frame は両方とも `camera_frame`、画像は 640×480 rgb8、歪みモデルは plumb_bob。
- 超音波：`/sonar/front`・`/sonar/front_left`・`/sonar/front_right` は各 130 件（約 8.6 Hz）配信され、frame・視野角（0.2618 rad）・範囲（0.02〜4.0 m）は仕様どおり。ただし現行の ROS 2 Jazzy の `sensor_msgs/Range` には末尾に `variance` フィールドがあり、シミュレータ側の送信（52 バイト）が標準（56 バイト）より短いため、通常の購読ではデシリアライズできない。値の確認は raw 受信に variance 分を補って行った（静止時の値は 3 本とも約 0.42 m で、コーン下端が床に当たる幾何と整合する）。修正は robots-unity-sim の Issue #232 で追跡する。合成格子や接触判定で超音波を通常購読する前に解消が要る。
- RTAB-Map：1 m × 4 辺の正方形周回を走らせ、データベースにノード 105 件・近傍リンク 44 件・ループ閉じ込みリンク 39 件が記録された（ループ閉じ込みの大半は開始地点での静止中に発火したもの）。map→odom の TF は出力されており、`tools/sim_eval` の記録ツールで走行中の TF（map→odom 1006 サンプル）と `/odom` 姿勢（1010 件）を記録できた。RTAB-Map の処理時間は中央値 0.006 秒（1 Hz 処理、実行ホスト側の値）。
- 注意：Pico の TCP 接続は、プレイヤー起動直後に sim launch を接続すると切断と再接続を繰り返すことがある。プレイヤーの起動が落ち着いてから sim launch を起動すると安定する（この確認では接続 1 回・受信失敗 0 回）。

## シミュレータ用合成格子（Sim Cam 検証）

RTAB-Map の占有格子は深度／スキャン前提で単眼では使えないため、占有格子は自前で合成する。`launch/synthetic_grid_sim.launch.py` が `synthetic_grid_node` を起動し（RTAB-Map の launch とは分けてある）、合成ロジックの本体は ROS 非依存の `ddr_navigation/grid_core.py` に置く。単体テストは `test/test_grid_core.py`（`scripts/ci/run-check.sh nav-tests`）。

合成の入力と規則：

- 点群レイヤ：RTAB-Map の集合点群 `/rtabmap/cloud_map` を高さ帯（既定 0.03〜1.0 m）で切り、2D に投影して占有とする。床面の点を除くための帯である。RTAB-Map の最適化済み点群として扱い、フリー消去では消さない。
- 超音波レイヤ：`/sonar/front`・`/sonar/front_left`・`/sonar/front_right` の測距を、補正済み姿勢（TF の map→base_link。ドリフトする生オドメトリでは塗らない）＋取り付けオフセット（パラメータ外出し。超音波のフレームは TF に無いため）で配置し、ヒット位置に占有、ビームの通過区間をフリーとして投票する。占有とフリーは投票数で決め、ロボットが実際に通過したセルは後からフリーが勝てる（床をかすめたコーン等の誤ヒット対策）。
- 軌跡レイヤ：map 系のロボット位置の周辺（既定半径 0.12 m）をフリーとして投票する。
- 出力：`/synthetic_grid`（nav_msgs/OccupancyGrid、map フレーム）に配信し、map_server 形式のファイル（PGM＋YAML）も定期保存する（保存先はパラメータ `output_dir`、既定 `/tmp/synthetic_grid`）。格子の幾何（解像度 0.05 m、原点 [-2.5, -2.5]、100×100）は map_sim と同じで、真値の壁ライン（部屋内寸 |x|・|y| = 2.0 m）とセル対応が取れる。

起動順序は DDPlayer → `ddr_bringup sim.launch.py` → `rtabmap_sim.launch.py` → 本 launch。パラメータは `config/synthetic_grid_params_sim.yaml`。

### 動作確認の記録（2026-11-28）

DDPlayer（robots-unity-sim main `27bbef2e` のビルド）と rus-ros-jazzy で、正方形周回（±1.2 m の4隅＋中心復帰＋その場1回転）を走らせて確認した。記録は Mac の `~/workspace/ddr-wt/i144-run-20261128/`（PGM／YAML とスナップショット）。

- 合成格子は生成され、`/synthetic_grid` の配信とファイル保存・再読み込み（PGM を読み戻して同じセル値になること）ができた。最終スナップショットは占有 467 セル・フリー 2396 セル・未知 7137 セル。
- 目視では、フリーに消された走行領域の周囲に超音波ヒットの壁らしい輪郭が現れた。ただし輪郭は脚ごとに回転して重なっており、これは合成に使う姿勢（RTAB-Map の補正後姿勢）にオドメトリのヨードリフト（直進1辺ごとに約 +0.31 rad）が残っているためである。走行終了時点で map→odom の補正は identity で、この走行では RTAB-Map の補正がドリフトを打ち消していない。姿勢誤差の切り分けと計測は後段（Issue #145）の対象。
- 点群レイヤの寄与は 0 セルだった。単眼＋外部オドメトリ構成の RTAB-Map は集合点群を出さず（`/rtabmap/cloud_map` は 0 点、mapData のノードの word_pts も空）、特徴点の3D位置は公開されないことを実接続で確認した。この構成では壁の再現は超音波と軌跡が担う（比較文書の前提どおり）。点群レイヤの入力経路は用意してあり、点群が出る構成（深度の追加等）に変えればそのまま寄与する。


## シミュレータ用軽量 go-to-goal（Sim Cam 検証）

Nav2 を使わない本線のナビゲーション。`launch/go_to_goal_sim.launch.py` が `go_to_goal_node` を起動し、制御ロジックの本体は ROS 非依存の `ddr_navigation/go_to_goal_core.py` に置く。単体テストは `test/test_go_to_goal_core.py` と `test/test_go_to_goal_node.py`（`scripts/ci/run-check.sh nav-tests`）。設計と根拠は `docs/sim-cam-go-to-goal.md`。

振る舞いの要点：

- 入力は補正済み姿勢（TF の map→base_link）、合成格子 `/synthetic_grid`、超音波3本の測距。ゴールは `/go_to_goal/goal`（PoseStamped、map フレーム）で1件ずつ受け、`/cmd_vel` を出す。状態（idle / align / drive / final_align / done / blocked / estop / timeout）は `/go_to_goal/status` に配信する。
- ゴールへの直進が基本で、未知・フリーは走行可能、占有セルだけが進路を塞ぐ。直線区間上に占有が先読み距離（既定 1.0 m）以内にあれば停止して格子の更新を待ち、迂回計画はしない。
- 超音波の緊急停止は格子と独立に常時有効（停止 0.20 m・解除 0.30 m のヒステリシス）。コントローラの到達許容（0.10 m・0.15 rad）は、登録済みの判定基準（0.15 m・0.20 rad）より狭く置いてある。

起動順序は DDPlayer → `ddr_bringup sim.launch.py` → `rtabmap_sim.launch.py` → `synthetic_grid_sim.launch.py` → 本 launch。パラメータは `config/go_to_goal_params_sim.yaml`。

状態：実装と単体テストまで完了。実走確認は Issue #153 のシミュレータ使用が終わった後に行い、正式な到達検証（9回試行）は地図化検証（Issue #145）の再計測合格の後に実施する。

## 実機向けの土台（MN6 / MN7）

MN6（Issue #136）・MN7（Issue #134）向けに、sim と同じノードを使う実機用の launch とパラメータを用意した（実機では未確認）。

| launch | パラメータ |
|---|---|
| `launch/rtabmap.launch.py` | `config/rtabmap_params.yaml` |
| `launch/synthetic_grid.launch.py` | `config/synthetic_grid_params.yaml` |
| `launch/go_to_goal.launch.py` | `config/go_to_goal_params.yaml` |

起動順序は `ddr_bringup robot.launch.py` → `rtabmap.launch.py` → `synthetic_grid.launch.py` → `go_to_goal.launch.py`。前提・暫定値・走行前の確認事項は `docs/real-robot-navigation-foundation.md` を参照。
