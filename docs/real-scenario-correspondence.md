# 実機走行シナリオと sim 側の対応

## 目的と位置づけ

本書は [第3段階設計](psim-lsim-stage3-design.md)の設計5（Issue #298）を具体化し、実機走行シナリオと sim 側の実行手段・記録を対応づける。[実機の受入基準](driving-scenarios.md)と sim 側の登録済み基準は別々に管理し、本書による対応づけでいずれの基準も変更しない。

## S01〜S04 の対応表

sim 側は全行をオドメトリ評価の系で扱う。走行は `drive_scenario.py`、記録は `record_odom.py` と `record_truth.py`、集計は `eval_odom.py` を使う。地図化・到達の系の登録済み基準は S01〜S04 には適用しない。

区間の `drive` は開始時の向きに沿った符号付き距離（m）、`turn` は符号付き旋回角（rad）を表す。以下の `d` は CCW で +1、CW で −1 とする。

| ID | 実機の初期姿勢 | 実機の指令 | 実機の期待最終姿勢 | 実機の必要センサー | sim 側の実行手段・区間 | 実機の物差し | sim の物差し | 対応区分と理由 |
|---|---|---|---|---|---|---|---|---|
| S01 | `(0, 0, 0)` | 1.0 m 前進 | `(1.0, 0, 0)` | P0 はなし、P1 以降は Encoder | オドメトリ評価、`[(drive, 1.0)]` | 定量基準は固定せず、S02/S04 の基礎データとして記録 | `eval_odom` で閾値なしの集計 | 対応。直進指令を再現し、双方でデータを記録できる |
| S02 | `(0, 0, 0)` | 1.0 m 前進 → 1.0 m 後退 | `(0, 0, 0)` | Encoder | オドメトリ評価、`[(drive, 1.0), (drive, -1.0)]` | 最終位置誤差 ≤ 0.10 m、最終 yaw 誤差 ≤ 5 deg | `eval_odom` の `errors.final_pos` と `errors.final_yaw` を集計。実機の閾値は実機側のみで用いる | 対応。同じ前後進の往復を実行できる |
| S03 | `(0, 0, 0)` | 180 deg 旋回 → 180 deg 旋回。CW / CCW と、同方向に 2 回か逆方向に戻すかを区別して記録 | `(0, 0, 0)` | Encoder + IMU | オドメトリ評価。 `return` は `[(turn, dπ), (turn, -dπ)]`、`same` は `[(turn, dπ), (turn, dπ)]` | 定量基準は固定せず、P2 評価用データを蓄積 | `eval_odom` で閾値なしの集計 | 対応（下記の部分対応）。`--direction` と `--turn-mode` で旋回の条件を指定し、両方を JSON に記録できる |
| S04 | `(0, 0, 0)` | 1.0 m 前進 → 180 deg 旋回 → 1.0 m 前進 → 180 deg 旋回 | `(0, 0, 0)` | Encoder + IMU | オドメトリ評価、`[(drive, 1.0), (turn, dπ), (drive, 1.0), (turn, dπ)]` | 最終位置誤差 ≤ 0.15 m、最終 yaw 誤差 ≤ 10 deg。P2 到達判定の代表シナリオ | `eval_odom` で閾値なしの集計。実機の閾値は実機側のみで用いる | 対応（下記の部分対応）。前進と旋回を組み合わせた往復を実行できる |

S03/S04 の部分対応は、エンコーダオドメトリ評価としての対応を指す。現行 sim の `/odom` は `EncoderOdometry` が生成する。

現行の既定 sim 構成では、`EncoderOdometry` が車輪エンコーダから並進距離増分を求め、有効期間内の IMU yaw から向きを更新する。IMU データが無い場合や古い場合はエンコーダの旋回増分を使う。この設定（`yaw_source: imu`）は 2026-11-10 の #100 で sim 用 `params_sim.yaml` に追加された。有効期間内の IMU yaw には、受信した yaw をジャイロ z 成分で短時間外挿した値を含む。専用の sim 起動ファイルは、その後 2026-11-14 の #109 で追加された。

この IMU yaw の採用はセンサごとの情報の使い分けであり、EKF / UKF による融合ではない。実機側の IMU の扱いは MN5 の計画上の位置づけである。MN5 の進捗に合わせて本表を更新する。

### 共通条件

| 実機の条件 | sim 側での扱い |
|---|---|
| 初期姿勢 `(0, 0, 0)` | `/sim/reset` 後の sim 原点 |
| 速度の目安 0.15〜0.20 m/s | `--speed` で直進制御のクランプ上限を指定する。既定値は 0.15 m/s |
| Payload 0 kg | sim に積載量の概念はない。S01〜S04 は無積載のため実用上の差はない |
| 障害物のない平坦な床面 | 空室の `plain` シナリオ |
| 原則 10 回 | 下記手順で 1 回ずつ独立した試行として実行・保存する |

### 判定の物差しの出所

実機側は [Driving Validation Scenarios](driving-scenarios.md) の Acceptance criteria を参照する。AC-B-2〜4 は requirements v1.3.24 の §1・§3.6 で定める mock 専用の判定基準で、`eval_mock_odom` で判定する（Issue #358）。Unity の S01〜S04 の sim 試行に使う閾値の出所ではない。S01〜S04 の sim 試行では閾値を渡さず、集計のみを行う。出力は `OVERALL: NOT JUDGED`、結果 JSON の `overall_pass` は `null` となる。

### 2センサ系統の対応一覧

既存の情報を一覧化する。詳細は上の [S01〜S04 の対応表](#s01s04-の対応表)、[Driving Validation Scenarios](driving-scenarios.md)、[ロードマップ](roadmap.md) の段階表を参照する。

| 系統 | センサ | sim 側の構成・根拠 | sim 側の評価 |
|---|---|---|---|
| 1（直近） | Encoder + IMU | 既定構成の `EncoderOdometry`。並進は車輪エンコーダ、向きは有効期間内の IMU yaw | S01〜S04 のオドメトリ評価 |
| 2（目標） | 単眼カメラ + RTAB-Map | sim 用の `rtabmap_sim.launch.py` と `rtabmap_params_sim.yaml`（実機用の設定ではない） | 地図化は `eval_mapping`、到達は `verify_arrival` |

- 系統1は、IMU データが無い場合や古い場合、エンコーダの旋回増分にフォールバックする。
- 系統2は、Sim Cam の既定起動でも base_driver の `/odom` を共有し、RTAB-Map がループ閉じ込みと `map→odom` 補正を担う。
- 超音波3本（`/sonar/front`・`/sonar/front_left`・`/sonar/front_right`）は、Sim Cam の到達・接触判定側の入力である。

#### 段階との対応

- 必要センサーは段階で異なる。実機の S01 は P0 ではセンサなし、P1 以降は Encoder で、S02 は Encoder である。
- S01〜S04 は P0〜P2 に対応する（段階表の代表割当）。MN1〜MN5 も P0〜P2 に対応する。
- P3 の専用マイルストーンは P2 完了時に分割予定である。P3 は MN7 の sim 資産のコアを利用する計画である。

#### 記録と判定の限界

- S01〜S04 の3成果物（`scenario_record.json`・`odom_result.json`・`batch_results.json`）には `yaw_source` の専用フィールドがなく、試行記録から採用した yaw 源は確認できない。
- これは3成果物単独の限界である。セッション／スイープには供給 YAML の保存や manifest への記録の経路があり、base_driver は解決した値を起動ログに出す。
- 実機 S04 の Metrics にある accumulated odometry error に関して、sim 側の現行 `eval_odom` には軌跡誤差の集計（推定位置誤差の平均・最大・RMS）がある。ただし、実機側の項目との対応づけには定義が必要である。
- 最終誤差の反復統計（平均・最大・標準偏差）は、[Repetition and reporting](driving-scenarios.md#repetition-and-reporting) に由来する。
- 実機側の期待最終姿勢・閾値は公開文書で確認できるが、実機側の算出式と sim との等価性は明示されていないため、最終誤差の同等性は未決とする。
- S01〜S04 の sim 試行では合否を判定しない。実機側の Acceptance criteria は実機側のみで用いる。

## S10〜S14 の置き場

S10〜S12 の対応候補は到達の系（go-to-goal）。P4（Global localization）を前提とし、受入基準は [ロードマップ](roadmap.md) の「実機の自己位置推定の精度基準（事前登録の構造）」に沿って別途登録する。

| ID | 実機の指令 | sim 側の対応区分と理由 |
|---|---|---|
| S10 | A → B | 未対応。P4 と基準登録を要するため、置き場のみ確保 |
| S11 | A → B → A | 未対応。P4 と基準登録を要するため、置き場のみ確保 |
| S12 | A → B → C → A | 未対応。P4 と基準登録を要するため、置き場のみ確保 |
| S13 | payload あり A → B | 非対応。sim に積載の概念がない |
| S14 | payload あり A → B → A | 非対応。sim に積載の概念がない |

## sim 側受け口

### 実行手順

1. 既存手順で `plain` の player とコンテナ側の sim スタックを起動する。セッションランナー経由で実行する場合は既存の占有機構が適用される。ここでの 1 試行はシナリオ 1 回の実行を指す。
2. 既存の `/sim/reset` 手順で原点へ戻し、リセット完了を確認する。
3. ROS 2 環境で `python3 -m tools.sim_eval.record_odom odom.csv` と `python3 -m tools.sim_eval.record_truth truth.csv` を別々に起動する。両方の記録が始まった後、既定の静止アンカー用に sim 時間で少なくとも 1 秒間静止する。
4. 対象のシナリオと条件を指定して走行する。例として S03 の CW・逆方向戻しは次の通り。

   ```sh
   python3 -m tools.sim_eval.drive_scenario --scenario S03 --direction cw --turn-mode return --speed 0.15 scenario_record.json
   ```

5. 停止後のサンプルを取得してから、両方のレコーダーを Ctrl-C で停止し、CSV を確定する。
6. 閾値を指定せずに集計する。

   ```sh
   python3 -m tools.sim_eval.eval_odom --odom odom.csv --truth truth.csv --out odom_result.json
   ```

7. 4 ファイルを試行専用の run ディレクトリに保存する。次の試行もリセットからやり直す。

### 記録と反復集計

| ファイル | 内容 |
|---|---|
| `odom.csv` | `/odom` の時刻・位置・yaw |
| `truth.csv` | sim 真値の時刻・位置・yaw |
| `scenario_record.json` | シナリオ、方向、速度、S03 の旋回方式、完了した区間と終了時刻、走行開始・終了時刻 |
| `odom_result.json` | 対応づけた odom と真値の誤差の集計結果 |

[Repetition and reporting](driving-scenarios.md#repetition-and-reporting) に沿って、同条件の 10 試行の `errors.final_pos`（m）と `errors.final_yaw`（rad）それぞれについて、平均、最大、標準偏差を記録する。sim の値は静止アンカーで補正した odom と真値の差である。実行時間は各試行の `run_end - run_start`（sim 秒）を記録する。sim 側の合否基準が未確定の間は、判定指標として最終誤差の統計のみを残し、成功率は算出しない。

10 試行の集計書式を以下に定義する。

| 項目 | 内容 |
|---|---|
| `scenario` | シナリオ ID |
| `trials` | 集計対象の試行数 |
| `final_pos` | `mean` / `max` / `std`（m） |
| `final_yaw` | `mean` / `max` / `std`（rad） |

実機の記録時期は MN 系 Issue の進捗に依存する。実機の記録が揃った時点で、試行ごとの最終位置・yaw 誤差とその反復統計を同じ項目で残し、本表から両側の記録を参照できるようにする。
