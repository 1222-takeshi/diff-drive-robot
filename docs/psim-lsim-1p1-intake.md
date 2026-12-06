# 1-P1 受け口の棚卸し（既存シナリオの一括実行と自動集計）

## 目的と範囲

PSim／LSim 計画の 1-P1（既存シナリオの一括実行と自動集計）について、2輪側の受け口を前倒しで用意するための棚卸しである。対象シナリオの洗い出し、現行の実行手順、集計形式、共通基盤側との境界面を、現行の実態どおりに書き出す。

今回は棚卸しまでで、実装は含まない。判定基準・登録済みシナリオの内容は変更しない。全体の棚卸し（docs/psim-lsim-inventory.md、Issue #241）で不足分として挙げた「シナリオスイートの一括実行と結果の自動集計」に対する、2輪側の現状の受け口を具体化する位置づけである。

## 対象シナリオの洗い出し

一括実行の対象になりうる既存シナリオは次のとおり。地図化と到達は、合成格子を保存ファイルから再読み込みできないため、同一セッションで連続実行することが前提になる（地図化を `KEEP_STACK=1` で実行し、スタックを残したまま到達へ進む）。

| 呼び名 | 内容と登録 | 実行の入口 | プレイヤー | 所要の目安 |
|---|---|---|---|---|
| 地図化・素の部屋 | 地図化の正式検証（Issue #145） | `run_mapping.sh`（`SCENARIO` 既定 plain、`RUN_DIR` で記録先） | plain ビルド | 走行は下記 A・B より区間が少なく短い。フェーズ全体（起動シーケンスの固定待ち約1分＋走行＋後処理）は分単位の規模 |
| 到達・素の部屋 | 到達の正式検証（Issue #146、G1・G2・G3×3＝9試行） | `run_arrival.sh`（地図化と同一セッション） | plain ビルド（地図化と同一） | 正式実施の実績で各試行 10.7〜19.8 秒。フェーズ全体は数分 |
| 地図化・シナリオA | 障害物の多い環境の地図化（Issue #187、追加シナリオ） | `run_mapping.sh`（`SCENARIO=obstacles`） | obstacles ビルド | 改訂後の合格ランの実績で走行全体 357.7 秒 |
| 到達・シナリオA | G1・G2・G3×3＝9試行＋制約確認 C1（採点外） | `run_arrival.sh`（`SCENARIO=obstacles`） | obstacles ビルド（地図化と同一） | 9試行は各 10.9〜20.0 秒（合格ラン実績）。C1 は blocked のまま 120 秒で timeout になることが期待結果のため、その分が加わる |
| 地図化・シナリオB | 家の地形の地図化（Issue #188、追加シナリオ） | `run_mapping.sh`（`SCENARIO=house`） | house ビルド | 合格ランの実績で走行全体 384.0 秒 |
| 到達・シナリオB | ツアー形式 9レッグ×3ツアー＝27試行 | `run_arrival.sh`（`SCENARIO=house`） | house ビルド（地図化と同一） | レッグごとに数秒〜数十秒。フェーズ全体は10分前後の目安 |
| 到達スモーク | 単一ゴール等の確認実行（正式検証ではない） | `verify_arrival` を直接実行（`--goals G1 --repeats 1 --min-successes 1` 等。スタックと go-to-goal が起動済みの前提） | 実行中セッションのもの | 数分 |

このほかに、実行を伴わないオフライン判定（記録に対して後から何度でも実行できる）として、eval_mapping（地図化の判定）、eval_odom（オドメトリ集計・判定）、check_tf（TF と /odom の stamp 一致）、replay_odom_yaw（ヨー遅れの A/B 再生）がある。これらは一括「実行」の対象ではないが、一括「集計」の対象にはなる。

参考として、Nav2 到達検証（verify_nav2）は 2026-11-28 の本線切替で棚上げ中であり、現行の本線（RTAB-Map＋go-to-goal）の一括実行の対象に含めるかは未決である（後述の未決事項）。

### 共通の前提条件

- DDPlayer がシナリオ別にビルドされ、起動済みであること。シナリオの選択（`DD_SCENARIO`）はプレイヤーのビルド時に決まるため、plain／obstacles／house で別ビルドになる。ビルドは Unity の batchmode 実行を伴う現行では手作業の工程で、シナリオの切り替えはプレイヤーの作り直しを意味する。
- 実行は共有コンテナ rus-ros-jazzy の中で行う（他トラックも使用するため、再作成・再起動はしない。同時に走らせられるセッションは1つだけである）。コンテナ側の作業場所は /tmp/i145（リポジトリの複製）と /ddr_ws（ビルド済みワークスペース）で、被検証対象の版を変えるときは複製の更新とビルドが実行前に必要になる。
- 環境変数 `ROS_DOMAIN_ID=20`。スクリプトは開始時に残留プロセスの preflight を内蔵し、汚れた状態では開始しない。
- プレイヤーの起動直後は Pico の TCP 接続が不安定なため、起動が落ち着いてから地図化を始める。

## 現行の実行手順の棚卸し

1シナリオ（地図化＋到達の1セッション）を実行して結果を記録するまでの、現行の実態どおりの手順。は人の手が入る箇所。

1. プレイヤーを対象シナリオでビルドし（DD_SCENARIO を指定）、起動して落ち着くまで待つ。
2. 被検証対象の版に合わせて、コンテナ内の /tmp/i145（リポジトリ複製）と /ddr_ws（ワークスペース）を更新する（差分のコピーとビルド。コンテナが再作成された場合はワークスペースの再準備と Nav2 パッケージの再導入も要る）。
3. RUN_DIR（記録先ディレクトリ）を決め、地図化を実行する：`KEEP_STACK=1 RUN_DIR=<記録先> SCENARIO=<シナリオ> bash tools/sim_eval/run_mapping.sh`。preflight、スタック起動、記録ツールの起動、登録走行（drive_mapping）、記録の停止までがスクリプト内で自動。記録一式（truth.csv、odom.csv、tf_samples.json、map_pose.csv、RTAB-Map の info と DB、phases.json、sonar_stamps.csv、synthetic_grid.pgm／synthetic_grid.yaml、scenario.txt／scenario.yaml、各ログ）が RUN_DIR に集まる。
4. 地図化の判定を eval_mapping.py で別途実行する。合成格子の保存 PGM は RUN_DIR 内のコピー（synthetic_grid.pgm）を取る（run_mapping.sh が格子ノードの保存先 /tmp/synthetic_grid から PGM と YAML を RUN_DIR へコピーする。移行期間は /tmp/synthetic_grid から直接取ることもできる）。結果 JSON が要る場合は `--out` を明示する。正式検証では、到達フェーズの開始前にこの判定で合格を確認する運用である。
5. 到達を実行する：`RUN_DIR=<記録先> SCENARIO=<シナリオ> bash tools/sim_eval/run_arrival.sh`（地図化と同じ RUN_DIR と SCENARIO を指定）。preflight、go-to-goal の起動、verify_arrival の実行（arrival_result.json／arrival_result.txt／arrival_truth.csv を RUN_DIR へ出力）、go-to-goal の終了までが自動。
6. 後片付けとして、残したスタック（sim launch、RTAB-Map、合成格子）を止め、残留プロセスが無いことを確認する。
7. 生データ一式（RTAB-Map の DB を含む）を保管場所へコピーし、結果を Issue へ記録し、正式検証の場合は記録文書（docs/sim-cam-*-verification.md、シナリオ別の結果文書）を作成・更新する。

つまり自動化されているのは「1フェーズの実行と記録の収集」までで、プレイヤーの用意、版の反映、地図化の判定、後片付け、記録の保管と文書化は手作業である。

## 集計形式の棚卸し

各ツールが出す結果の形式は次のとおり。終了コードの規約（0＝合格、1＝不合格、2＝使用法・入力・環境のエラー）は全ツールで一致している。

| ツール | 出力ファイル | 主なフィールド・内容 |
|---|---|---|
| verify_arrival.py | `arrival_result.json`＋`arrival_result.txt`（要約）＋`arrival_truth.csv`（試行ごとの真値系列） | JSON は criteria（物差しの値）、setup、trials（試行ごとの状態・所要時間・経路長・最終姿勢誤差・超音波最小・成否と理由）、overall（ok、successes、trials、contacts、min_successes、invalid、reasons）。シナリオA では constraint（制約確認試行の結果）も入る |
| eval_mapping.py | `--out` 指定時のみ結果 JSON（無指定では標準出力のテキストのみ） | 素の部屋：loop_closures、final_pose、wall_reproduction、processing_time、checks、overall_pass。シナリオ指定時：targets、records、checks、overall_pass（モードで構造が異なる） |
| eval_odom.py | `--out` 指定時のみ結果 JSON（無指定では標準出力のテキストのみ） | counts、anchor、errors（位置・向きの max／RMS／mean／final）、checks、overall_pass（閾値を渡さない場合は null で「未判定」） |
| verify_nav2.py | 結果 JSON＋要約テキスト | verify_arrival と同系（criteria／setup／trials／overall）。棚上げ中の旧本線用 |
| check_tf.py | 標準出力の PASS／FAIL 行のみ（結果ファイルは無い） | 終了コードで成否を返す |
| check_qos.py | 標準出力のみ（入力スナップショットの保存は可） | 終了コードで成否を返す |
| drive_mapping.py | `phases.json` | route、segments、run_start、lap*_start（区間の境界時刻） |
| run ディレクトリのメタ | `scenario.txt`、（plain 以外は）`scenario.yaml` のコピー、`topics.txt`、各ツールのログ | シナリオ名と定義の控え。ラン全体を1ファイルで表すマニフェストは無い |

### そのまま使えるもの

- 終了コードの規約が全ツールで一致しているため、一括実行の成否判定の共通の物差しとしてそのまま使える。
- verify_arrival の結果 JSON は、物差し（criteria）・設定（setup）・試行明細・総合（overall）が1ファイルに揃っており、そのまま集計の入力にできる。
- 記録が RUN_DIR 単位で完結する形（記録ファイル一式が1ディレクトリに集まる）は、ラン単位の受け渡しにそのまま使える。

### 形式の統一が要るもの

- 総合判定の持ち方がツールで異なる。verify 系は overall.ok、eval 系は overall_pass で、eval_odom には「未判定」（閾値がリポジトリ外の要件文書にあるため）、verify_arrival には「計測無効」（不合格とは分けて再実行を促す区分）がある。一括集計の状態の語彙（合格／不合格／計測無効／未判定／環境エラー）への対応づけが要る。
- eval_mapping と eval_odom は `--out` を渡さないと結果 JSON が残らず、現行の運用は標準出力の転記に依存している。一括実行では `--out` の必須化などの規約が要る。
- eval_mapping の結果 JSON は、素の部屋とシナリオ指定で構造が異なる（総合判定と checks は共通だが、明細の持ち方が違う）。
- check_tf と check_qos には機械可読な結果ファイルが無い（標準出力と終了コードのみ）。
- ラン全体のメタ情報（シナリオ、被検証対象の版、プレイヤーのビルド条件、実行日時、RUN_DIR）が1ファイルにまとまっていない。scenario.txt、phases.json、verify 系の setup に分散しており、集計側がランを識別・比較するためのキーが揃わない。

## 1-P1 の受け口（境界面）

### 共通基盤側から受け取る想定の入力

- 実行指示：対象シナリオとフェーズの組（地図化のみ／地図化＋到達）、被検証対象の版、記録先（RUN_DIR またはラン ID）の割り当て。地図化→到達の同一セッション制約を含む実行順序。
- プレイヤー：シナリオ別にビルド済みのプレイヤーの受け渡し（置き場所と起動方法）。現行は2輪側の手作業であり、1-P1 でどう分担するかは未決。
- 実行環境：共有コンテナ rus-ros-jazzy の占有の調整（他トラックと同時には使えない）。

### 2輪側が出す出力

- ラン単位の結果：各フェーズの終了コード、結果 JSON（到達は arrival_result.json、地図化は eval_mapping の `--out` JSON）、RUN_DIR の記録一式。
- 集計用の要約：シナリオ、合否、主要数値（壁再現率、成功試行数など）。現行では記録文書と Issue コメントがこの役割を担っており、機械可読な形は未整備（上記の統一が要るものと対応する）。

### 未決事項

以下は本書では決めず、S0 のすり合わせ（特に論点④「PSim の実行基盤」）の結論に従属するものとして書き出す。

1. 実行指示の形式（ファイル、コマンドライン、キュー等）と、プレイヤーのビルド・起動の責任分担（シナリオごとに Unity ビルドが必要な工程をどちらが持つか）。
2. 共有コンテナの排他と、実行タイミングの調整方法。
3. 結果 JSON のスキーマ統一の範囲（上記「形式の統一が要るもの」をどこまで揃えるか。判定基準そのものは変更しない）。
4. ランマニフェスト（ランを識別・比較するためのメタ情報1ファイル）の形式と必須項目。
5. 失敗の分類と再実行の方針（計測無効・環境エラーのときに、一括実行側がどう扱うか）。
6. 地図化の判定（eval_mapping）が現行では実行フローの外の手作業である点の扱い（一括実行に組み込むか、現行どおり分けるか）。
7. verify_nav2（棚上げ中）を一括実行の対象に含めるか。


### S0 での決定（2026-12-06、追記）

S0 すり合わせの論点4の決定により、1-P1 は 1-P1a（結果サマリ様式の統一と、既存のトラック別 run スクリプトが産んだ run 記録に対する集計・比較の共通化、第1段階）と、実行自動化（第2段階の設計課題）に分割された（決定記録の読み替え R3）。上記7件の未決事項は本決定に従属し、この分割の範囲（第1段階＝集計・比較の共通化に必要な境界面、第2段階＝実行自動化の境界面）で、2輪側が順に詰める扱いになった。「最初の一手」は 1-P1a と 1-L1（基盤側の記録対象トピックの拡張）である。決定の正本は基盤側の決定記録（Mac `~/workspace/.s2r/diffdrive-s0-decision-record-2026-12-06.md`）。

## 関連

- docs/psim-lsim-inventory.md（全体の棚卸し。すり合わせ論点6件を含む）
- docs/sim-cam-mapping-verification.md（地図化の正式検証、Issue #145）
- docs/sim-cam-arrival-verification.md（到達の正式検証の手順、Issue #146）
- docs/sim-cam-extra-scenarios.md（追加シナリオA／B の登録、Issue #182）
- tools/sim_eval/README.md（ツールの範囲と使い方）
