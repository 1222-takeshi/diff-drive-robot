# Roadmap

## Milestone 0: HW文書化 + スモークテスト

| ID | タスク | 状態 |
|----|--------|------|
| M0-01 | 初期HW構成の文書化 | 完了 |
| M0-02 | Motor AのみのMicroPythonスモークテスト | 未着手 |
| M0-03 | Motor BのみのMicroPythonスモークテスト | 未着手 |
| M0-04 | 左右モーターの低速手動テスト | 未着手 |

## Milestone 1: Pico SDK モーター制御

- Pico SDKの最小ビルド
- L9110Sモーター制御（PWM + 方向）
- 指令タイムアウト（300ms）
- USBシリアルプロトコル

## Milestone 2: ROS 2 ワークスペース

- ROS 2ワークスペース構築
- ddr_base_driver（Pico ↔ ROS 2 ブリッジ）
- ddr_description（URDF）
- teleop（手動走行）
- diagnostics

## Milestone 3: センサー融合

- エンコーダセンサー選定・実装
- 車輪速度制御（PID）
- ホイールオドメトリ
- BNO055 IMU融合

## Milestone 4: SLAM + Nav2

- YDLIDAR X4 ドライバ
- SLAM Toolbox
- Nav2 自律走行
