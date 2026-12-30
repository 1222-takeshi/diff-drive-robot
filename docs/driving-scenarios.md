# Driving Validation Scenarios

## Purpose

現行の小型差動二輪車から将来の大型・積載車体まで、共通して使える走行評価シナリオを定義する。
単発の「動いた / 動かなかった」ではなく、同じ条件を繰り返して位置・姿勢誤差を比較できることを目的とする。

P0〜P5は**走行評価の成熟度**であり、既存のM0〜M4開発Milestoneとは別軸である。

## Validation phases

| Phase | 構成 | 到達目標 |
|---|---|---|
| P0 | Motor control | 前進・後退・左右旋回を安全に実行できる |
| P1 | + Encoder | 距離・左右輪速度を再現可能にする |
| P2 | + Encoder + IMU | dead reckoningで閉ループ走行後に元位置・元姿勢へ戻れる |
| P3 | 同上 | 既知の開始姿勢から相対座標のPoint-to-Point走行ができる |
| P4 | + global localization | 任意位置から再局在し、絶対座標ベースでPoint-to-Point走行できる |
| P5 | Larger chassis + payload | 荷物を搭載した状態でPoint-to-Point搬送を再現可能にする |

P4のglobal localization手段は固定せず、Camera / Visual SLAM / AprilTag / LiDAR等を比較して選択する。

## Common test conditions

各シナリオは次を記録する。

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

初期姿勢は `(x, y, yaw) = (0, 0, 0)` とする。
特記がない限り、速度は0.15〜0.20 m/sを目安、Payloadは0 kg、障害物のない平坦な床面で原則10回実施する。

## S01 — Straight

- Purpose: 直進性と距離再現性の確認
- Initial pose: `(0, 0, 0)`
- Command: 1.0 m前進
- Expected final pose: `(1.0, 0, 0)`
- Required sensors: P0はなし、P1以降はEncoder
- Metrics: traveled distance error / lateral error / final yaw error / left-right wheel velocity difference
- Acceptance criteria: 初期段階では定量基準を固定せず、S02/S04の基礎データとして記録する

## S02 — Forward / Reverse Return

- Purpose: 距離推定、前後進の対称性、backlashの影響確認
- Initial pose: `(0, 0, 0)`
- Command: 1.0 m前進 → 1.0 m後退
- Expected final pose: `(0, 0, 0)`
- Required sensors: Encoder
- Metrics: final position error / final yaw error / forward-reverse distance error / left-right wheel velocity difference
- Initial acceptance criteria:
  - final position error <= 0.10 m
  - final yaw error <= 5 deg

## S03 — Turn Return

- Purpose: 旋回再現性とyaw推定精度の確認
- Initial pose: `(0, 0, 0)`
- Command: 180 deg旋回 → 180 deg旋回
- Expected final pose: `(0, 0, 0)`
- Required sensors: Encoder + IMU
- Metrics: final yaw error / position displacement during turn / turn-to-turn repeatability
- Acceptance criteria: 初期段階では定量基準を固定せず、P2評価用データを蓄積する

旋回方向は結果に影響するため、CW / CCWを実験記録に残す。
同方向に2回旋回するケースと、逆方向に戻すケースは区別して記録する。

## S04 — Forward / Turn / Forward / Turn Return

- Purpose: 距離推定、旋回、odometry累積誤差の総合評価
- Initial pose: `(0, 0, 0)`
- Command: 1.0 m前進 → 180 deg旋回 → 1.0 m前進 → 180 deg旋回
- Expected final pose: `(0, 0, 0)`
- Required sensors: Encoder + IMU
- Metrics: final position error / final yaw error / accumulated odometry error / run-to-run repeatability
- Initial acceptance criteria:
  - final position error <= 0.15 m
  - final yaw error <= 10 deg

S04をP2到達判定の代表シナリオとする。

## Repetition and reporting

単発成功だけでは合格としない。実施可能な場合は各シナリオを10回繰り返し、最低限次を記録する。

- success rate
- mean / max / standard deviation of final position error
- mean / max / standard deviation of final yaw error
- execution time

取得可能な場合はbattery voltage、payload mass、wheel velocity logs、odometry trajectoryも残す。

## Future Point-to-Point scenarios

| ID | Scenario |
|---|---|
| S10 | A → B |
| S11 | A → B → A |
| S12 | A → B → C → A |
| S13 | payloadあり A → B |
| S14 | payloadあり A → B → A |

大型化後もS01〜S04を再実行し、小型車体との性能差、無積載 / 積載時の性能差を比較する。

自己位置推定の精度の物差し（主基準＝停止点で測る位置・向き、副基準＝走行中のドリフト、合格は両方を満たすこと）の構造は、docs/roadmap.md の「実機の自己位置推定の精度基準（事前登録の構造）」に確定した構造として置かれている（2026-12-04 に確定）。S10〜S14 の受入基準は、この構造に沿って登録する。

### センサ系統と sim 側の対応

センサ系統と sim 側の対応の一覧は [実機走行シナリオと sim 側の対応](real-scenario-correspondence.md) を参照する。

- 直近の系統は Encoder + IMU、目標の系統は単眼カメラ + RTAB-Map である。段階付けは [ロードマップ](roadmap.md) に置く。
- 必要センサーは段階に依存し、S01 は P0 ではセンサなし、P1 以降は Encoder である。
- P4 の global localization の手段は、本書では固定していない。
- 本書の Acceptance criteria は実機側のもので、sim 試行の合否には使わない。

## Scope boundary

本書は走行期待値と評価方法のみを定義する。
Encoder driver、wheel velocity PID、IMU fusion、odometry、Point-to-Point controller、Nav2、LiDAR SLAM、Visual SLAM、Camera、Jetson Nanoの実装は別Issueで扱う。

受入基準や距離は初期ベンチマーク用の暫定値であり、実測結果に基づく変更は別Issueで管理する。
