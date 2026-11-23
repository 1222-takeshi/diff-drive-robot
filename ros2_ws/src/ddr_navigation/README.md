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

## 状態

未実装。M4で着手予定。
