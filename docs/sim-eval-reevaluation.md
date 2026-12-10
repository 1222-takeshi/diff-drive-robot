# 再評価の定型化：ログ単位の様式と定型手順

第3段階の設計6（docs/psim-lsim-stage3-design.md）に対応する文書。再評価の範囲は S0 合意どおり推定・知覚側に限る。これまで部品単位で行われてきた再処理（合成格子の再構成、RTAB-Map DB の再処理、オドメトリの再生）を、入力の指定方法・再評価の実行・結果の出し方の3点で揃えた定型手順として定義する。

## 1. ログ単位の様式

再評価の入力は、run の記録一式（保管先に置かれた run ディレクトリ）を「ログ単位」とする。構成は次のとおり。

| ファイル | 内容 | 生成元 | 再評価での役割 |
| --- | --- | --- | --- |
| run_manifest.json | run の識別情報（run_id、シナリオ、対象コミット、開始時刻、フェーズ結果） | write_run_manifest.py（実行ランナー） | 再評価記録の provenance の元情報 |
| result_summary.json | 結果サマリ様式 version 1 の要約 | convert_result_summary.py／archive_run.py | 元の run の判定の参照（書き換えない） |
| phase_results.json | フェーズごとの記録（ツール、終了コード、結果ファイル） | 実行ランナー | 参照 |
| scenario.txt／scenario.yaml | シナリオ名／シナリオ定義の写し | 走行スクリプト | 再判定のシナリオ解決 |
| phases.json | 走行フェーズの区切り（lap2_start、run_end、区間） | drive_mapping.py | 再構成の時刻窓（run_end）の出所 |
| truth.csv | 真値姿勢の時系列 | record_truth.py | 再判定の入力（配置・姿勢・再現率） |
| odom.csv | オドメトリ姿勢の時系列 | record_odom.py | 再構成の配置（odom）、ヨー再生の入力 |
| map_pose.csv | 最適化姿勢と map→odom 補正の時系列 | record_map_pose.py | 再構成の配置（odom の補正合成、map） |
| info.csv／info_stats.json | RTAB-Map の Info 更新と統計（ループ閉じ込み受理ペア等） | record_rtabmap_info.py | 再判定の入力 |
| sonar_stamps.csv | 合成格子ノードが配置したソナー読み取りの記録（トピック、時刻、生の測距、TF 代替の有無） | synthetic_grid_node（sonar_record） | 再構成の入力 |
| synthetic_grid.pgm／.yaml | 保存済みの合成格子（地図化終了時点のスナップショット） | snapshot_grid.py | 再構成との照合（一致率・IoU） |
| rtabmap.db | RTAB-Map のデータベース | RTAB-Map 本体 | DB 再処理の入力 |
| mapping_result.json（旧名 eval_result.json）／arrival_result.json／odom_result.json | 各判定の結果 | eval_mapping.py 等 | 参照（再評価で書き換えない） |
| arrival_truth.csv、各種 *.log、topics.txt | 到達フェーズの真値、ログ、トピック一覧 | 各記録ツール | 参照 |

地図化の再評価（§2 の経路1）に必須なのは truth.csv、odom.csv、map_pose.csv、info.csv、info_stats.json、phases.json、sonar_stamps.csv で、シナリオ run では scenario.txt も使う。古い run ではファイル名や有無が一部異なる（例：合成格子のファイル名、結果ファイル名）。不足がある場合は再評価の手順側が失敗として記録し、推測で補わない。

## 2. 再評価の定型手順

### 経路1：地図化の再評価（reevaluate_run.py）

保管済み run の合成格子をオフラインで再構成し、登録済みの判定基準のまま再判定する。手順は次で固定する。

1. 再構成（reconstruct_grid.py）：sonar_stamps.csv の読み取りを、配置姿勢系列に沿って合成格子へ再配置する。合成そのものはライブと同じコード（ddr_navigation の grid_core と配置関数）を使う。再構成は地図化フェーズの範囲（phases.json の run_end まで）に限る。ソナーの記録は到達フェーズまで続く一方、保存済みの格子は地図化終了時点のスナップショットであるためである。
2. 再判定（eval_mapping.py）：再構成した格子を入力に、run に登録された判定基準（シナリオ、合格条件）で判定し直す。基準は変えない。
3. 記録：結果は出力先に新しい記録として出す。run_manifest.json（再評価の provenance ブロック付き：元の run、ツール、配置姿勢系列、パラメータ上書き）と、結果サマリ様式 version 1 の result_summary.json を生成し、あわせて reeval_result.json（各手順の終了コードと総合判定）を置く。

配置姿勢系列（--pose-source）の意味は次のとおり。

- odom（既定）：odom.csv の姿勢に map_pose.csv の補正を合成した系列。ライブの合成格子ノードはオンラインの TF で配置しており、その TF はこの合成と等しいため、ライブ等価の配置になる。記録済み run では保存済み格子とほぼ完全一致する（§3）。
- map：map_pose.csv の最適化姿勢。グラフ最適化後の事後系列であり、ライブの配置には使われていない。要因分離のための比較用。
- truth：truth.csv の真値姿勢。配置誤差を取り除いた上限の参照用。

パラメータを変えた再評価は、再構成のパラメータ上書き（--hit-weight、--boundary-tolerance、--params）で表す。上書き内容は provenance に記録される。再評価は元の run の合否を書き換えない。再評価の結果は、それ自体が新しい記録として扱う。

### 経路2：オドメトリ・ヨーの再評価（replay_odom_yaw.py）

truth.csv からファームウェアの行ストリームを合成して EncoderOdometry へ流し、ヨーの遅れをオフラインで A/B 比較する既存の型。入力は run ディレクトリ、出力は標準出力への比較結果。再評価の対象がオドメトリ推定の場合はこの経路を使う。

### 経路3：RTAB-Map DB の再処理（rtabmap-reprocess）

rtabmap.db を対象に、RTAB-Map 本体の再処理（rtabmap-reprocess）で検出器やパラメータを変えた地図化をやり直す型。手順は次で固定する。

1. 入力：対象 run の rtabmap.db を作業用にコピーする（元の DB は変更しない）。
2. 実行：rtabmap-reprocess にコピーを渡し、変更するパラメータを明示して再処理する。再処理後の姿勢・統計を CSV 群（map_pose.csv、info.csv 等の形）として書き出し、経路1の再判定にかける。
3. 記録：経路1と同じく、結果は新しい記録として出す。変更したパラメータは provenance に残す。

## 3. 検証実績（2026-12-10）

- i268-run-20261206（plain）：既定の手順（配置 odom）で再評価し、元の判定どおり合格を再現した。壁再現率は4面とも 1.000 で元の記録と一致。再構成格子と保存済み格子の一致率は 0.9998、占有セルの IoU は 0.9965。
- i187-rerun-20261129（obstacles、Issue #198 の対象 run）：当時の境界許容幅 0.010 を指定して再評価し、障害物の再現率が診断文書の再構成値と一致した（A1 0.821、A2 0.821、A3 0.688、A4 0.312、A5 0.688）。壁の再現率は診断文書の記載どおり実測より数セル高い側に出た。総合判定は元の記録どおり不合格。
- 同 run で境界許容幅を現行の登録値 0.020 に変えた再評価では、壁の再現率だけが 0.902〜0.988 へ上がり、障害物は不変だった。診断文書の見積もりと整合する。

## 4. 限界

- ライブ格子の cloud 層（/rtabmap/cloud_map の投影）は、点群がログ単位に記録されていないため再構成できない。再構成はソナー層と軌跡 carve のみで、点群 CSV（x,y,z ヘッダ）を --cloud-points で与えた場合だけ cloud 層も再現する。
- 軌跡 carve の位相（ライブのタイマとサンプリングのずれ）など、記録から復元できないタイミング差が残差として残る（Issue #198 の診断 §7 と同じ性質）。
- ソナーの最大測距は記録に含まれないため、再構成では配置当時の登録値（既定 4.0m）を仮定する。変更する場合は --max-range で明示する。
- センサ再生をスタックへ流して出力を作り直す経路（LSim の後段）は本手順の対象外で、第3段階では扱わない（設計6の確認事項）。
