# ddr_navigation

Nav2設定・launchパッケージ。

## 役割

- Nav2パラメータ
- SLAM Toolbox設定
- マップ保存・読み込み

## TF の前提

`slam.launch.py` は `base_link`→`laser_frame` の static TF を出さない。`laser_frame` は URDF（`ddr_description/urdf/ddr.urdf.xacro`）にあり、robot_state_publisher が `/tf_static` に出す。そのため `slam.launch.py` は `ddr_bringup/robot.launch.py`（または `ddr_description/display.launch.py`）と一緒に起動する。

## 状態

未実装。M4で着手予定。
