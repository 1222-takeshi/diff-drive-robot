# TASKS.md

## 現在のタスク

- [ ] M1: Pico SDK モーター制御 + USBシリアルプロトコル

## Milestone 0: HW文書化 + スモークテスト (完了)

- [x] M0-01: 初期HW構成の文書化
- [x] M0-02: Motor AのみのMicroPythonスモークテスト
- [x] M0-03: Motor BのみのMicroPythonスモークテスト
- [x] M0-04: 左右モーターの低速手動テスト

## Milestone 1: Pico SDK モーター制御

- [ ] Pico SDKの最小ビルド
- [ ] L9110Sモーター制御
- [ ] 指令タイムアウト
- [ ] USBシリアルプロトコル

## Milestone 2: ROS 2 ワークスペース

- [ ] ROS 2ワークスペース構築
- [ ] ddr_base_driver
- [ ] URDF (ddr_description)
- [ ] teleop
- [ ] diagnostics

## Milestone 3: センサー融合

- [x] エンコーダセンサー選定（LM393系フォトインタラプタモジュール×2、所持・接続済み。2026-09-18 に配線確認：VCC 3.3V、D0→GP6/GP7。残る関連作業はスリット数の確定のみで、Encoder diagnostic（PR #230 で実装済み）による実測を MN1 セッションで実施する）
- [ ] 車輪速度制御
- [ ] オドメトリ
- [ ] IMU融合（Pololu MiniIMU-9 v5）

## Milestone 4: 地図作成 + 自律走行

- [ ] Pi Camera + RTAB-Map（地図作成・自己位置推定）
- [ ] 軽量 go-to-goal（自律走行）
- [ ] 超音波（緊急停止）

（2026-11-28 に YDLIDAR X4 + SLAM Toolbox + Nav2 から本線を変更した。
2026-12-02 の再整理で実機フェーズは docs/roadmap.md の P0〜P5 に寄せ、
本マイルストーンの項目は P4（Global localization）で活用する位置づけとした。
直近は Encoder＋IMU の段階（P0〜P2）を先行させる。全体像は docs/roadmap.md を参照）
