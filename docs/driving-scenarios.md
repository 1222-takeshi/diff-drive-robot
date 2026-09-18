# Driving Validation Scenarios

## Purpose

本書は、現行の小型差動二輪車から将来の大型・積載車体まで、共通して使う走行評価シナリオを定義する。

評価は「動いた / 動かなかった」ではなく、同じ条件で繰り返して位置・姿勢誤差を比較できることを目的とする。

本書の P0〜P5 は**走行評価の成熟度**を表し、既存の M0〜M4 開発Milestoneとは別軸である。

## Validation phases

| Phase | 構成 | 到達目標 |
|---|---|---|
| P0 | Motor control | 前進・後退・左右旋回を安全に実行できる |
| P1 | + Encoder | 距離・左右輪速度を再現可能にする |
| P2 | + Encoder + IMU | dead reckoningで閉ループ走行後に元位置・元姿勢へ戻れる |
| P3 | 同上 | 既知の開始姿勢から相対座標のPoint-to-Point走行ができる |
| P4 | + global localization | 任意位置から再局在し、絶対座標ベースでPoint-to-Point走行できる |
| P5 | Larger chassis + payload | 荷物を搭載した状態でPoint-to-Point搬送を再現可能にする |

P4で利用するglobal localization手段は固定しない。Camera / Visual SLAM / AprilTag / LiDAR等を比較して選択する。

## Common scenario definition

各シナリオは以下を記録する。

- Purpose
- Initial pose
- Command / trajectory
- Expected final pose
- Speed
- Payload
- Repetitions
- Metrics
- Acceptance criteria
- Required sensors

座標系は初期姿勢を原点 `(x, y, yaw) = (0, 0, 0)` とする。

初期評価では、特記がない限り以下を使用する。

- Speed: 0.15〜0.20 m/sを目安に、安全に実行できる値
- Payload: 0 kg
- Repetitions: 原則10回
- 実行環境: 障害物のない平坦な床面

## S01 — Straight

**Purpose:** 直進性と距離再現性を確認する。

- Initial pose: `(0, 0, 0)`
- Command / trajectory: 1.0 m前進
- Expected final pose: `(1.0, 0, 0)`
- Required sensors:
  - P0: なし
  - P1以降: Encoder
- Metrics:
  - traveled distance error
  - lateral error
  - final yaw error
  - left/right wheel velocity difference

S01は主にEncoderとwheel velocity controlの基礎評価に使う。

## S02 — Forward / Reverse Return

**Purpose:** 距離推定、前後進の対称性、backlashの影響を確認する。

- Initial pose: `(0, 0, 0)`
- Command / trajectory:
  1. 1.0 m前進
  2. 1.0 m後退
- Expected final pose: `(0, 0, 0)`
- Required sensors: Encoder
- Metrics:
  - final position error
  - final yaw error
  - forward/reverse distance error
  - left/right wheel velocity difference
- Initial acceptance criteria:
  - final position error <= 0.10 m
  - final yaw error <= 5 deg

## S03 — Turn Return

**Purpose:** 旋回再現性とyaw推定精度を確認する。

- Initial pose: `(0, 0, 0)`
- Command / trajectory:
  1. 180 deg旋回
  2. 同方向へさらに180 deg旋回、または逆方向へ180 deg旋回
- Expected final pose: `(0, 0, 0)`
- Required sensors:
  - Encoder
  - IMU
- Metrics:
  - final yaw error
  - position displacement during turn
  - turn-to-turn repeatability

旋回方向はテスト結果に影響するため、実験記録ではCW / CCWを必ず残す。

## S04 — Forward / Turn / Forward / Turn Return

**Purpose:** 距離推定、旋回、odometry累積誤差をまとめて評価する。

- Initial pose: `(0, 0, 0)`
- Command / trajectory:
  1. 1.0 m前進
  2. 180 deg旋回
  3. 1.0 m前進
  4. 180 deg旋回
- Expected final pose: `(0, 0, 0)`
- Required sensors:
  - Encoder
  - IMU
- Metrics:
  - final position error
  - final yaw error
  - accumulated odometry error
  - run-to-run repeatability
- Initial acceptance criteria:
  - final position error <= 0.15 m
  - final yaw error <= 10 deg

S04を、P2到達判定の代表シナリオとする。

## Repetition and reporting

単発成功だけでは合格としない。実施可能な場合は各シナリオを10回繰り返す。

最低限、以下を記録する。

- success rate
- mean final position error
- max final position error
- position error standard deviation
- mean final yaw error
- max final yaw error
- yaw error standard deviation
- execution time

取得可能な場合は以下も記録する。

- battery voltage
- payload mass
- wheel velocity logs
- odometry trajectory

## Future Point-to-Point scenarios

P3以降では以下を追加する。

- S10: A → B
- S11: A → B → A
- S12: A → B → C → A
- S13: payloadあり A → B
- S14: payloadあり A → B → A

大型化後もS01〜S04を再実行し、小型車体との性能差、無積載 / 積載時の性能差を比較する。

## Scope boundary

本書は走行期待値と評価方法のみを定義する。

以下の実装方式は別Issueで扱う。

- Encoder driver
- wheel velocity PID
- IMU fusion
- odometry
- Point-to-Point controller
- Nav2
- LiDAR SLAM
- Visual SLAM
- Camera integration
- Jetson Nano integration

受入基準や距離は初期ベンチマーク用の暫定値であり、実測結果に基づく変更は別Issueで管理する。
