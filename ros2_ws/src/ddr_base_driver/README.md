# ddr_base_driver

Pico ↔ ROS 2 ブリッジドライバ。

## 役割

- USBシリアルでPicoと通信
- cmd_vel → モーター指令変換
- エンコーダ値 → odom公開
- 指令タイムアウト監視

## 診断

`/diagnostics`（`diagnostic_msgs/DiagnosticArray`）に1秒周期で接続状態を1件公開する。

- name: `base_driver_node: connection`、hardware_id: `pico`
- 使用中の接続（TCP は `conn`、シリアルは `ser`）があれば OK / `connected`、なければ ERROR / `disconnected`
- values: `transport`（`tcp` / `serial`）、`connected`（`true` / `false`）
- 接続先やシリアルパス、エンコーダ・IMU の鮮度は含めない

実機での確認は未実施（#6 の受け入れ条件は未達成）。

## パラメータファイル

- `config/params.yaml`: 実機用。`wheel_separation` 0.14 は較正（#69〜#72）で決めるまでそのまま。node の既定値（`declare_parameter`）も同じ 0.14 で据え置き、シミュレーションでは `params_sim.yaml` の 0.12873 で上書きする（#87 で決定）。
- `config/params_sim.yaml`: シミュレーション用（mock_pico / Unity）。接続先は書かず、`pico_tcp` か `PICO_TCP` で渡す。例: `ros2 launch ddr_base_driver base_driver.launch.py params_file:=$(ros2 pkg prefix ddr_base_driver)/share/ddr_base_driver/config/params_sim.yaml pico_tcp:=host.docker.internal:9000`

## 状態

実装済み。
