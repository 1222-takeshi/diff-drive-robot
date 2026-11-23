# ddr_navigation

Nav2設定・launchパッケージ。

## 役割

- Nav2パラメータ
- SLAM Toolbox設定
- マップ保存・読み込み

## TF の前提

`slam.launch.py` は `base_link`→`laser_frame` の static TF を出さない。`laser_frame` は URDF（`ddr_description/urdf/ddr.urdf.xacro`）にあり、robot_state_publisher が `/tf_static` に出す。そのため `slam.launch.py` は `ddr_bringup/robot.launch.py`（または `ddr_description/display.launch.py`）と一緒に起動する。

## シミュレータ用マップ（map_sim）

Unity シミュレータの部屋（内寸 4.0 m × 4.0 m、壁厚 0.05 m、DiffDriveRoomBuilder がコード生成）に対応する静的マップ。`maps/map_sim.pgm` / `maps/map_sim.yaml` を map_server で読み込む。

- 仕様：解像度 0.05 m、原点 [-2.5, -2.5, 0.0]、100×100 セル。内側は free、壁の帯（|x| または |y| が 2.0〜2.05 m）は occupied、外側は unknown。
- フレーム対応：map の原点＝部屋の中心＝ロボットの開始姿勢であり、シミュレータ起動時の ROS の odom 原点と一致する。軸は ROS 座標（x 前方、y 左方）で、Unity 側との変換は既存の約束どおり。
- 再生成：`python3 ros2_ws/src/ddr_navigation/tools/generate_sim_map.py`（リポジトリルートから実行）。決定的な生成で、再実行しても同じマップになる。
- 検証：同じスクリプトに `--verify` を付けると、コミット済みマップが部屋形状どおりか（中心とゴール候補3点が free、壁の帯が occupied、外側が unknown）を確認できる。単体テストは `ros2_ws/src/ddr_navigation/test/` にあり、`scripts/ci/run-check.sh nav-tests` で実行できる。

## シミュレータ用自己位置推定（AMCL）

`launch/localization_sim.launch.py` が map_server（map_sim）と AMCL を `use_sim_time=true` で起動する（中身は nav2_bringup の localization_launch.py にシミュレータ用の既定値を与えたもの）。パラメータは `config/nav2_params_sim.yaml` で、当面は自己位置推定の節のみを置く（ナビゲーションの節は Nav2 接続の作業で同じファイルに足す）。

- AMCL は `set_initial_pose: true` で初期姿勢 (0, 0, 0) を明示する。部屋が正方形で `/scan` が4回対称の曖昧さを持つため、大域自己位置推定には頼らず、開始姿勢を錨にして追従させる。
- 起動順序は DDPlayer → `ddr_bringup sim.launch.py` → 本 launch。`/tf` で map→odom が継続して引け、`/amcl_pose` が開始姿勢付近に収束すれば成立。

### コンテナの前提（Nav2 の導入）

実行コンテナ（rus-ros-jazzy）には Nav2 が入っていないため、初回だけ次を行う。コンテナの再作成で消えるので、その都度必要。

```bash
docker exec rus-ros-jazzy bash -lc 'apt-get update && apt-get install -y ros-jazzy-navigation2 ros-jazzy-nav2-bringup'

（navigation2 メタパッケージには nav2_bringup が含まれないため、bringup は別途入れる。）
```

## 状態

シミュレータ側は map_sim と AMCL による自己位置推定まで実装済み。実機向けは未実装。M4で着手予定。
