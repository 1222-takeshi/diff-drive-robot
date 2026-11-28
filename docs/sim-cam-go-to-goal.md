# Sim Cam 軽量 go-to-goal の設計（Issue #146）

Issue #146「到達検証」の前倒し作業として、軽量 go-to-goal
コントローラを設計・実装した記録である。本書の範囲は設計と実装
までで、正式な到達検証（9回試行の計測）は含まない。正式検証は
前提である地図化検証（Issue #145）の再計測合格の後に、登録済みの
物差し（後述）のままで別途実施する。合格条件と測り方は変更して
いない。

## 位置づけ

本線（2026-11-28 の切替）では Nav2 を使わない。自己位置推定は
RTAB-Map（単眼＋外部オドメトリ）、地図は合成格子が担い、残る
ナビゲーションは本コントローラが全部である。実機 MN7（Issue
#134）でも同じコントローラを使う前提で、制御ロジックは ROS
非依存のコア（`ddr_navigation/go_to_goal_core.py`）に切り出し、
ノード（`ddr_navigation/go_to_goal_node.py`）は入出力の接続だけを
持つ。単体テストはコアと、ノード側の純粋関数（姿勢の yaw 変換・
測距の最小値）を対象にする。

## 設計

### 入出力

- 姿勢：TF の map → base_link（RTAB-Map の補正後姿勢。ドリフト
  する生オドメトリだけでは進まない）。
- 地図：`/synthetic_grid`（nav_msgs/OccupancyGrid、map フレーム）。
  役割は「進路が塞がれているか」の判定だけで、経路計画には使わない。
- ゴール：`/go_to_goal/goal`（geometry_msgs/PoseStamped、map
  フレーム）で1件ずつ受ける。
- 出力：`/cmd_vel`（geometry_msgs/Twist）と、状態を
  `/go_to_goal/status`（std_msgs/String、transient local）に
  配信する。検証ハーネスはゴールを順に送り、状態と最終姿勢で
  成否を判定する。
- 緊急停止の入力：超音波3本（`/sonar/front`・`/sonar/front_left`・
  `/sonar/front_right`、sensor_msgs/Range）の最小値。

### 振る舞い（状態機械）

状態は idle → align → drive → final_align → done で、横断する
停止状態として blocked・estop・timeout がある。

- align：ゴール方向への方位誤差が `align_threshold_rad`
  （既定 0.20 rad）以下になるまでその場で回転する。
- drive：方位へ P 制御で舵を取りながら前進する。線速度は距離に
  比例させ、上限 `max_linear_speed`（既定 0.20 m/s）で頭打ちに
  する。方位誤差が閾値を超えたら align に戻る。
- blocked：ロボットからゴールへの直線区間上に占有セルが
  `blocked_lookahead_m`（既定 1.0 m）以内にある間は停止して
  格子の更新を待つ。迂回路の計画はしない（理由は後述）。
- final_align：ゴールの xy 許容（後述）に入ったら、ゴール yaw へ
  その場回転で合わせる。yaw 許容に入れば done。
- estop：超音波の最小測距が `sonar_stop_distance_m`（既定
  0.20 m）を下回ると全状態に優先して停止する。解除は
  `sonar_resume_distance_m`（既定 0.30 m）を上回ってから
  （ヒステリシス）。+∞（無反射）と NaN は障害物情報を持たない
  ため停止条件にしない。
- timeout：ゴール受付から `goal_timeout_sec`（既定 120 秒、
  ノードのクロック＝ sim では sim 時間）を超えたら停止して
  timeout を保持する。

### 判断の根拠

- **直進＋停止に留める**：検証環境は障害物のない 4 m × 4 m の
  部屋で、壁は合成格子に占有として現れる。ゴールはいずれも
  壁から離れており、直線区間が壁を横切ることはない。迂回計画を
  入れると、壁再現率の不足（途切れた壁）をコントローラ側の
  工夫で隠してしまい、「格子が合格していること」を前提にした
  到達検証の意味が薄れる。塞がれたら止まる、が前提を素直に
  映す振る舞いである。
- **未知・フリーを走行可能とする**：合成格子は走行した範囲しか
  フリーにならず、未走行域は未知のままである。到達試行は地図化
  走行の後に同じ部屋で行うため、ゴール周辺は既知化している
  前提だが、未知を塞ぐ扱いにすると経路の大半が「塞がれて」
  しまう。占有は合成側が投票で決めた確度の高い情報であり、
  占有だけを遮断に使う。
- **緊急停止は格子と独立に常時有効**：格子は1 Hz 級の配信で、
  反射の瞬時性では超音波の生測距に劣る。接触判定の閾値
  0.05 m に対して停止距離 0.20 m は十分手前にあり、停止が
  間に合う側に倒してある。
- **コントローラの停止許容は判定基準より狭く置く**：xy 0.10 m・
  yaw 0.15 rad（パラメータ）。done に達した時点で、登録済みの
  到達許容（0.15 m・0.20 rad）を余裕を持って満たすためである。
  これはコントローラのパラメータであり、判定基準の変更では
  ない。

## パラメータ

すべて ROS 2 パラメータとして外出しし、sim 用の値は
`config/go_to_goal_params_sim.yaml` に置く（ノード完全名
`/go_to_goal` をトップキーにする。短いキーでは無言で未適用に
なるため）。

| パラメータ | 既定値 | 意味 |
|---|---|---|
| max_linear_speed | 0.20 m/s | 線速度上限 |
| max_angular_speed | 1.0 rad/s | 角速度上限 |
| linear_gain | 1.0 | 距離への P ゲイン |
| angular_gain | 2.0 | 方位・yaw 誤差への P ゲイン |
| align_threshold_rad | 0.20 rad | align と drive の切替閾値 |
| goal_xy_tolerance | 0.10 m | コントローラの到達判定（位置） |
| goal_yaw_tolerance | 0.15 rad | コントローラの到達判定（向き） |
| blocked_lookahead_m | 1.0 m | 占有で停止する先読み距離 |
| sonar_stop_distance_m | 0.20 m | 緊急停止の距離 |
| sonar_resume_distance_m | 0.30 m | 緊急停止の解除距離 |
| goal_timeout_sec | 120.0 s | ゴールごとの制限時間 |
| occupied_threshold | 50 | 占有とみなす格子値の下限 |
| control_period_sec | 0.1 s | 制御周期（10 Hz） |

## 正式検証への接続（登録済みの物差し）

正式検証は docs/roadmap.md「Sim Cam 検証の事前登録」3. の物差し
をそのまま使う（2026-11-28 に結果を見る前に固定。後から緩め
ない）：

- ゴール3点（既存の Nav2 検証と同じ座標：G1 (1.2, 1.2, yaw 0)、
  G2 (-1.2, 1.0, yaw π/2)、G3 (-1.0, -1.2, yaw π)）を順に送り
  各3回、合計9回。
- 1回の成功は120秒以内に到達し、最終姿勢が位置 0.15 m 以内・
  向き 0.20 rad 以内。
- 合格は9回中8回以上の成功、かつ全試行で接触0回。接触判定は
  超音波モデルの最小距離が 0.05 m 未満になった試行を接触と
  みなす。

手順の接続：ハーネスは `/go_to_goal/goal` へゴールを送り、
`/go_to_goal/status` が done / timeout / blocked の継続等で
試行の終わりを判定し、真値（`/sim/truth`）との最終姿勢差と、
試行中の超音波最小距離を集計する。コントローラ側の done は
成否の目安であり、合否は上記の物差しでハーネスが判定する
（コントローラの自己申告で合格にしない）。

## 状態と残課題

- 実装と単体テストまで完了（nav-tests にコア・ノード合わせて
  追加）。`scripts/ci/run-check.sh` の影響範囲（nav-tests・
  structure・repo-tests・secrets）は通過を確認した。
- **実走確認は未実施**：DDPlayer＋sim 一式でのライブ実行は、
  並行作業（Issue #153）がシミュレータ実機リソースを使用中の
  ため行っていない。起動順序（DDPlayer → ddr_bringup
  sim.launch.py → rtabmap_sim.launch.py →
  synthetic_grid_sim.launch.py → go_to_goal_sim.launch.py）での
  実走は、#153 の完了後に行う。
- 正式な到達検証（9回試行）は #145 の再計測合格が前提で、
  その後に実施する。接触判定の入力を超音波モデルへ差し替えた
  ハーネス（`tools/sim_eval/verify_arrival.py`）と実施手順
  （docs/sim-cam-arrival-verification.md）は実装済みで、到達
  試行は地図化と同一セッションで続けて行う形に定めた。
