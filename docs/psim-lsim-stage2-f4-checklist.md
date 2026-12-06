# 第2段階 F-4 登録値での運用開始確認チェックリスト

Issue #266 の残件2件（登録値での運用開始の確認、実走での再実行の確認）を、次回1回のセッションでまとめて確認し、証拠が揃えば両方を閉じられるようにするための手順と確認項目をまとめる。

- 位置づけ： 本書は手順書であり、判定基準・登録済みシナリオ・F-4 の登録値は変更しない。登録値の正本は F-4 確定版（Mac `~/workspace/.s2r/diffdrive-stage2-f4-preregistration-2026-12-06.md`）であり、本書と食い違う場合は F-4 確定版を正とする。
- 前例： 初回実走（Issue #268、run_id `i268-run-20261206`）は自動再実行の登録値なしで実施した。本書のセッションは、登録値での運用の最初の実施として、その続きに当たる。確定値を過去の run の扱いへ遡って適用はしない（過去の run の記録は読み取りのみで、再判定しない）。

## 1. 登録値（F-4 確定値）

| 項目 | 確定値 | 本セッションでの効かせ方 |
|---|---|---|
| 1. 自動再実行の上限回数 | 元の run 1件につき最大2回（合わせて最大3試行）。系譜の連鎖で数え、error と invalid は分けない | `retry_policy.py` の `--max-retries` へ **2** を渡す |
| 2. 占有時間の上限 | 占有宣言で置ける `expected_end_at` の長さは開始から最大120分。当面は運用上の規則として効く（ツールは長さを検査しない） | ランナー起動時に `--expected-minutes 120` を明示する（ランナーの既定値は60分のため、明示しないと登録値の運用にならない） |
| 3. 手作業の介入の数え方 | 上限値ではなく自動化の評価の物差し。定義・数える範囲・数えないものは F-4 項目3のとおり。最初の計測実行は「介入なしの完走を目標、介入があれば理由を記録」 | §6 の様式でセッション記録側に残す |

前提（変えないもの）：

- 自動再実行の対象は error と invalid のみで、fail は再実行しない。再実行は新しい RUN_DIR として残し、元の RUN_DIR は上書きしない（設計6）。
- 正式検証の run は登録文書の扱いを優先する。再実行ポリシーは運用者が明示的に起動したときだけ動く。
- 失敗を意図的に作る手順は入れない。再実行の対象（error／invalid の run）が自然に発生した場合にだけ、分岐A（§5）へ進む。

## 2. 対象セッション

- シナリオは素の部屋（plain）、地図化→地図化の判定→到達の通常フローとする（#268 と同形）。
- 実行指示（YAML）は #268 の形に倣う：
  - `format_version`: 1（再実行の指示は retry_policy が版2で生成するため、初回の指示は版1でよい）
  - `scenario`: plain、`player.scenario`: plain
  - `target.commit`: 被検証対象のコミット（原則として実行時点の origin/main）
  - `player.commit`: robots-unity-sim チェックアウトの HEAD
  - `memo`: Issue #266 と「F-4 登録値での運用開始確認」の旨を書く
  - `run_id`: `i266-run-<YYYYMMDD>` を明示する（衝突する場合は連番）
- 実行コマンド（チェックアウトのルートで、#268 と同じ形）：

```bash
nohup python3.11 -m tools.sim_eval.run_session <実行指示.yaml> \
  --expected-minutes 120 \
  --report ~/workspace/ddr-wt/<run_id>-session-report.json \
  > ~/workspace/ddr-wt/<run_id>-runner.log 2>&1 &
```

## 3. 手順と確認項目

### ステップ0：開始前の確認

- [ ] 占有記録が空きであること： `python3.11 tools/sim_eval/sim_occupancy.py status` で、現行の占有が無い（state が released、または記録なし）ことを確認する。占有がある場合は開始せず、占有者への確認を経てから扱う（自動で待って再開しない）。
- [ ] 計測開始前の残留プロセス確認（preflight）を行い、プレイヤー・コンテナ側に前回の残留が無いことを確認する。
- [ ] 共有コンテナ（rus-ros-jazzy）の再作成・再起動・停止はしない。

### ステップ1：実行指示の作成

- [ ] §2 の形で実行指示を作成し、`target.commit`／`player.commit` が実行時点の実在のコミットであることを確認する。

### ステップ2：セッションの実行

- [ ] §2 のコマンドでランナーを起動する（`--expected-minutes 120` の明示を忘れないこと）。

### ステップ3：実行中の確認

- [ ] 占有記録（`~/workspace/ddr-wt/sim-occupancy.json`）に、holder／scenario／run_id／started_at／expected_end_at が記録され、`expected_end_at − started_at` が120分以内であること。
- [ ] 介入が発生したら、その場で §6 のメモへ記録する（後から思い出して書かない）。見込みを超える見通しになった場合の `expected_end_at` の更新は占有者の義務であり、介入には数えない。

### ステップ4：終了後の確認

- [ ] セッション報告（`<run_id>-session-report.json`）の result／failure_class／各フェーズの結果を確認する。
- [ ] 占有記録の state が released になり、released_at が記録されていること。
- [ ] 保管先（`~/workspace/ddr-wt/<run_id>/`）に、phase_results.json（フェーズごとの終了コード）、run_manifest.json、result_summary.json が揃っていること。
- [ ] 後片付けの確認： プレイヤーのプロセスが残っていないこと、コンテナ内に sim の残留プロセスが無いこと。

### ステップ5：登録値での再実行判定の評価（decision-only）

セッションの run の記録（保管先）に対して、登録値で再実行ポリシーを評価する。`--directive` を付けないため、判定の報告のみで、再実行セッションは起動しない。

```bash
python3.11 -m tools.sim_eval.retry_policy ~/workspace/ddr-wt/<run_id> \
  --max-retries 2 \
  --report ~/workspace/ddr-wt/<run_id>-retry-decision.json
```

- [ ] decision の `state` が、その run の実際の結果と一致すること（result_summary.json の各評価の状態から導かれる run の状態と照合する。分類は結果 JSON から導出され、終了コードでは分類しない）。
- [ ] decision に `max_retries: 2` が記録され、`eligible`／`allowed`／（対象外の場合は）`blocked_by` が状態語彙で示されること。
- [ ] 終了コードは、再実行可なら 0、不可なら 1 が正常な結果である（1 はエラーではない）。

### ステップ6：再実行の分岐

ステップ5の decision に従い、§5 の分岐Aまたは分岐Bへ進む。

### ステップ7：記録とクローズ判定

- [ ] §7 の証拠が揃っていることを確認し、結果を Issue #266 へコメントする。コメントには少なくとも次を含める： セッションの run_id と結果、占有宣言の長さ（分）、retry decision の要点（state／eligible／allowed／max_retries）、分岐A／B のどちらだったか、介入の件数と各件の理由・内容（無ければ「介入なし」）。
- [ ] §7 のクローズ条件を両方とも満たせば、Issue #266 を閉じる。

## 4. （予備）過去の実記録での評価

必要なら、ステップ5の評価を保管済みの過去の run（例： `~/workspace/ddr-wt/i268-run-20261206`）に対しても同じコマンドで行い、実記録での分類が安定していることの2件目の材料にできる。これは読み取りのみの確認であり、過去の run の扱いを変えるものではない。

## 5. 再実行の分岐

### 分岐A：再実行の対象が発生した場合（state が error／invalid で allowed）

登録値で再実行セッションを実走する。再実行は通常のランナーセッションとして実行される。

```bash
python3.11 -m tools.sim_eval.retry_policy ~/workspace/ddr-wt/<run_id> \
  --max-retries 2 \
  --directive <元の実行指示.yaml> \
  --expected-minutes 120 \
  --report ~/workspace/ddr-wt/<run_id>-retry1-report.json
```

確認項目：

- [ ] 新しい run_id が `<起点の run_id>-retry1` となり、新しい RUN_DIR のセッションとして実行されること。元の RUN_DIR が上書きされていないこと。
- [ ] 新しい run の run_manifest.json に `retry` 項目（of_run_id／root_run_id／reason＝状態語彙の値／attempt＝1）が記録されること。
- [ ] 占有は再実行のセッションごとに宣言し直されること（占有記録に再実行側の宣言と解放が残ること）。宣言の長さは120分以内であること。
- [ ] 再実行セッションの報告が retry レポート（`<run_id>-retry1-report.json`）の `session` に残り、result が session_completed であること。
- [ ] 再実行セッションでは、地図化の判定（mapping_eval）と保管（archive）のフックが retry_policy 経由では接続されず、各フェーズが not_connected と記録される想定であること（mapping_eval 未接続時は到達を止めない）。想定と違う記録になっていれば、その内容を記録して切り分ける。
  - 保管が必要な場合は `archive_run.py` を単独で実行して保管し、地図化の判定は保管後の記録に対して eval_mapping を再実行できる（判定は記録に対して後から再実行できる性質を保つ、設計7）。これらの手作業のツール実行は介入として数え、§6 の様式で記録する。
- [ ] 再実行した run も error／invalid になった場合は、同じ手順を繰り返してよい（系譜の attempt が上限2未満の間だけ）。上限に達したら decision が `blocked_by`（retry limit reached）を示し、自動では再実行しない。最後の試行の状態のまま記録に残す。

### 分岐B：再実行の対象が発生しなかった場合（state が pass／fail／unjudged）

- 再実行は行わない（設計どおり。fail は結果であり、再実行の対象ではない）。
- ステップ5の decision レポートが、この分岐での確認の証拠になる： 実記録から分類が正しく導かれ、登録値（max_retries＝2）での上限判定と、対象外である理由（blocked_by）が示されていること。
- 再実行セッションの実行そのものは、対象の run が発生した最初の定常実行で分岐Aの手順に従って行う。本書でその手順を固定したうえで、本分岐でも §7 のとおり残件を閉じる。

## 6. 介入の記録（F-4 項目3）

- 数える範囲： セッション開始（占有の宣言）から解放（後片付けと保管の完了）まで。
- 数えるもの： 実行指示とランナーの手順の外側で人が行う、セッションの進行または記録に影響する操作（例： ランナーが止まった後に run スクリプト・評価ツール・変換器・保管ツールを手で実行すること、プレイヤーやコンテナ内プロセスの手作業での起動・停止、記録の手作業でのコピー・補完、失効候補の占有の通常の流れの外での解放）。同じ原因に対する一連の対処は1件とする。
- 数えないもの： `expected_end_at` の更新（占有者の義務）、自動再実行、結果・記録を読むだけの操作、実行指示の作成と実行開始の操作、解放後の結果確認・Issue への記録。
- 記録の様式： セッション記録側に揃える。セッション報告と同じ置き場に `~/workspace/ddr-wt/<run_id>-interventions.md` を置き、件ごとに「時刻／理由／内容」を書く。介入がなかった場合は、その旨（「介入なし」）だけを書いたファイルを用意する（記録が無いことと介入が無いことを区別するため）。Issue #266 へのコメントにも件数と各件の理由・内容（または「介入なし」）を引用する。

## 7. 残件ごとのクローズ条件と証拠

| 残件 | クローズ条件 | 証拠 | 記録先 |
|---|---|---|---|
| 1. 登録値での運用開始の確認 | 登録値の運用でセッションが1回完走し（占有宣言の長さ120分以内を明示し、解放まで完了）、かつ終了した run の実記録に対して `retry_policy.py` を `--max-retries 2` で評価し decision レポートが残っていること | 占有記録（started_at／expected_end_at／released_at）、セッション報告（result／failure_class／フェーズ結果）、retry decision レポート（max_retries＝2、state／eligible／allowed） | Issue #266 のコメント。ファイルは `~/workspace/ddr-wt/` の各記録 |
| 2. 実走での再実行の確認 | 分岐A： 再実行セッションが実走され、系譜と再宣言の記録が残っていること。分岐B： decision レポートにより、実記録に対する分類と登録値での上限判定が正しく働くことが確認できていること（再実行セッションの実行は、対象の run が発生した最初の定常実行で分岐Aの手順により行う） | 分岐A： retry レポート（decision と session）、新しい run の run_manifest.json の retry 項目、占有記録。分岐B： retry decision レポート（state が実結果と一致、blocked_by が状態語彙で示される） | Issue #266 のコメント。ファイルは `~/workspace/ddr-wt/` の各記録 |

## 関連文書

- F-4 確定版： Mac `~/workspace/.s2r/diffdrive-stage2-f4-preregistration-2026-12-06.md`（登録値の正本）
- 設計： `docs/psim-lsim-stage2-design.md`（設計5＝占有、設計6＝失敗の分類と再実行）
- 実装： `tools/sim_eval/run_session.py`、`tools/sim_eval/retry_policy.py`、`tools/sim_eval/sim_occupancy.py`、`tools/sim_eval/write_run_manifest.py`、`tools/sim_eval/archive_run.py`
- 初回実走の記録： Issue #268（run_id `i268-run-20261206`）
- 本書の対象： Issue #266（分割案 H）
