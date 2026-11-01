# Differential Drive Robot Platform

差動二輪移動ロボット基盤

## 概要

AliExpress「Avoidance Tracking Motor Smart Car Set」をベースに、Raspberry Pi Pico と ROS 2 を用いた差動二輪移動ロボットを開発するプロジェクト。

## 現在の構成

- Raspberry Pi Pico（USB給電）
- L9110S デュアルDCモータードライバ
- 左右DCギヤモーター × 2
- モーター電源: 単3NiMH 4本（公称4.8V）

## 最終目標

1. 左右DCモーター制御
2. 手動走行（teleop）
3. エンコーダによる車輪速度制御
4. ホイールオドメトリ
5. IMU融合
6. YDLIDAR X4 による2D SLAM
7. ROS 2 / Nav2 による自律走行

## リポジトリ構造

```
diff-drive-robot/
├── hardware/       # BOM, pinmap, wiring, power-budget
├── config/         # ロボット設定 (robot.yaml)
├── docs/           # 設計文書, ADR, セーフティ
├── firmware/pico/  # Picoファームウェア
├── ros2_ws/        # ROS 2ワークスペース
└── .github/        # PR/Issueテンプレート
```

## Docker

- Pico の TCP 接続先は `PICO_TCP`（`host:port`）で渡す。移行期間のあいだは、`base_driver_node.py` が今も読んでいる `PICO_TCP_HOST` と `PICO_TCP_PORT` も `docker/docker-compose.yml` に残している

## 安全上の注意

- 初期テストでは車輪を床から浮かせる
- PWMは75%以下に制限（実機検証済み）
- モーター電源とPicoのプラスを接続しない
- 詳細は [docs/safety.md](docs/safety.md) 参照

## 開発フェーズ

| Phase | 内容 | 状態 |
|-------|------|------|
| M0 | HW文書化 + スモークテスト | 完了 |
| M1 | Pico SDK モーター制御 | 進行中 |
| M2 | ROS 2 ワークスペース | 未着手 |
| M3 | エンコーダ + IMU | 未着手 |
| M4 | LiDAR + SLAM + Nav2 | 未着手 |

## 検証済みHW仕様

- Motor A (左): GP3=正転, GP2=逆転 (L9110S A-1B/A-1A)
- Motor B (右): GP5=正転, GP4=逆転 (L9110S B-1B/B-1A)
- PWM: 75% (49151/65535), 1kHz
- 前進・後進・左旋回・右旋回 検証済み
