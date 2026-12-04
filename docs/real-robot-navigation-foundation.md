# 実機ナビゲーションの土台（MN6 / MN7）

## 目的

実機 MN6（Issue #136、RTAB-Map による地図作成と自己位置推定）と
MN7（Issue #134、軽量 go-to-goal による自律走行）に向けて、実機
セッションの前に ROS 側の土台（launch とパラメータ）を用意した記録
である。本変更は合格条件を定義しない。MN6・MN7 の合格条件は、各
フェーズを計画するときに別途登録する。実機での動作は未確認である。

なお、MN6・MN7 の合格条件を登録するときの自己位置推定の精度基準の
構造（主基準＝停止点で測る、副基準＝走行中のドリフト、合格は
両方を満たすこと）は、docs/roadmap.md の「実機の自己位置推定の
精度基準（事前登録の構造）」に確定した構造として置かれている
（2026-12-04 に確定）。MN6・MN7 の合格条件は、この構造に沿って
登録する。

## sim と実機のファイル対応

パスは `ros2_ws/src/ddr_navigation/` からの相対である。

| sim | 実機 |
|---|---|
| `launch/rtabmap_sim.launch.py` | `launch/rtabmap.launch.py` |
| `config/rtabmap_params_sim.yaml` | `config/rtabmap_params.yaml` |
| `launch/synthetic_grid_sim.launch.py` | `launch/synthetic_grid.launch.py` |
| `config/synthetic_grid_params_sim.yaml` | `config/synthetic_grid_params.yaml` |
| `launch/go_to_goal_sim.launch.py` | `launch/go_to_goal.launch.py` |
| `config/go_to_goal_params_sim.yaml` | `config/go_to_goal_params.yaml` |

実機の RTAB-Map はデータベースを起動時に消さない（蓄積した地図その
ものであるため）。地図を作り直すときは、ノード停止中にデータベース
ファイルを手で削除する。

## 実機の前提

- カメラ：Raspberry Pi Camera（単眼）のドライバが
  `/camera/image_raw` と `/camera/camera_info` を frame_id
  `camera_frame`（URDF に定義済み）で配信する。ドライバの起動は本
  変更の範囲外である。
- オドメトリ：base_driver が車輪＋IMU の融合オドメトリを `/odom` に
  配信する（トピックの約束は sim と同じ）。
- 超音波：`/sonar/front`・`/sonar/front_left`・`/sonar/front_right`
  （sensor_msgs/Range）を実機の超音波パブリッシャが配信する。
  パブリッシャは本変更の範囲外で、未実装である。
- 起動順序：`ddr_bringup robot.launch.py` → `rtabmap.launch.py` →
  `synthetic_grid.launch.py` → `go_to_goal.launch.py`。

### 走行前に確認すること

- 超音波の緊急停止は、受信した測距にだけ反応する。測距が1件も
  届いていなくても go-to-goal は走行し、配信が途中で止まった場合は
  最後の値を使い続ける。3本の配信が継続していることを確認するまで
  ゴールを送らない。
- 現行の `ddr_base_driver/config/params.yaml`（`robot.launch.py` の
  既定）は `odom_source` を指定しておらず、既定の `command`（指令値
  からの推定）になる。上記の融合オドメトリの前提は、MN1〜MN5 の
  実測反映でパラメータを設定するまで満たされない。

## 暫定値

| 項目 | 現在の暫定設定 | 置き換える時点 |
|---|---|---|
| 超音波の取り付けオフセット | 取り付け設計値（`docs/sim-cam-sonar-mounting.md`）：前方 +0.10 m、横 ±0.05 m、振り角 ±45 度、上向き 7 度 | 実ブラケット配置の実測後（MN1〜MN5 の実測反映） |
| 格子の幾何 | sim の部屋（4 m × 4 m）の写し：解像度 0.05 m、100×100、原点 (-2.5, -2.5) | MN6 セッションで地図作成の前に実環境を覆う大きさへ変更 |
| 境界の投票許容 | `sonar_boundary_tolerance` 0.01 m（壁がセル境界に揃う sim の部屋で確認した値） | MN6 で効果を再検討 |
| RTAB-Map の検出レートと特徴点上限 | 1 Hz、400（sim から引き継ぎ） | MN6 で実機計算機の負荷を確認 |
| ループ閉じ込みの構成 | appearance-only（`RGBD/Enabled` false）、`Rtabmap/LoopThr` 0.20（sim で確定した構成を引き継ぎ。姿勢グラフ最適化は動かず、地図の全体整合は融合オドメトリの精度に依存する） | MN6 の計画時に、実機オドメトリのドリフトを踏まえてランドマーク併用や深度追加の要否とあわせて再確認 |
| QoS（画像・camera_info・odom） | いずれも 1（RELIABLE）。BEST_EFFORT の配信元には 2 が必要 | MN6 の立ち上げ時に実パブリッシャと照合 |
| データベースの保存先 | `/tmp/rtabmap.db`（launch 引数 `database_path` で永続する絶対パスを渡す） | MN6 セッション |
| go-to-goal の速度上限 | 0.20 m/s・1.0 rad/s。ファームウェアの車輪 50 RPM 上限（現行の車輪半径で約 0.18 m/s）により直進の実効値はこれより低い | MN3・MN5 の実測後と MN7 の計画時 |
| 超音波の停止・解除距離 | 0.20 m・0.30 m（HC-SR04 級を仮定） | MN6・MN7 で実センサーと照合 |

go-to-goal の到達許容（0.10 m・0.15 rad）とタイムアウト（120 秒）は
コントローラのパラメータであり、実機の合格条件ではない。

## sim との共通部分

ノードとコアは sim と同じものを使う（`synthetic_grid_node`・
`go_to_goal_node` と、ROS 非依存の `grid_core.py`・
`go_to_goal_core.py`）。したがって sim と実機の振る舞いの差は、
パラメータと入力の特性だけから生じる。
