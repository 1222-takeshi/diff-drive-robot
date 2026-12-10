# 次回評価ループの退行検出規則案（Issue #345）

## 位置づけと対象

次回周の実行前にループ指示へ宣言して、その周の退行比較に使う案である。次回の正式 baseline は未選定。登録済みの合否は各 run の正本に従う。既存結果への遡及適用は行わない。ループ指示と報告の形式は [ループエンジニアリング設計](loop-engineering-design.md) に従う。

比較対象は obstacles と house の mapping／arrival、計4セルを推奨する。plain は観測対象として扱い、次回の退行比較用 suite と baseline の双方から外すことを推奨する。plain の mapping 正本には `wall_reproduction_min` があり、`targets_rate_min` はない。plain を両側に入れれば、status・セル欠落の検出対象になり、両側の arrival に `successes` があればその規則も適用される。mapping 指標の欠落に範囲の制御を任せない。

## 現行の退行検出

`run_loop.py` は `(scenario, kind)` で照合し、同一キーが片側に複数あれば開始時刻が最も新しい記録を代表にする。target／player の版やシナリオ定義の hash は照合キーに含まれない。

| finding | 条件 |
|---|---|
| `status_regression` | baseline の `pass` が今回 `pass` 以外になる |
| `metric_regression` | 規則に指定した数値が悪化方向に `max_regression` を超えて動く。判定に使う差が許容幅と等しければ発生しない |
| `missing_entry` | baseline にあったセルが今回側にない |

規則が受け取る項目は `kind`、`metric`、`direction`、`max_regression` の4つ。検証時にこれらだけを取り出し、判定時は同じ `kind` の全比較セルに適用する。未知項目として `scenario` を足しても無視され、絞り込みには使えない。片側でも指標が欠落または非数値なら、その規則を通知なしで飛ばす。`notes` には今回側だけのセルを `new_entry`、非 `pass` から `pass` に変わったセルを `improvement` として記録する。

## 指標と一次記録

mapping の `targets_rate_min` は obstacles／house の正本にある。各対象の占有セル数を対象セル総数で割った `occupied / total` の最小値で、単位のない 0～1 の比率。arrival の `successes`、`trials`、`contacts`、`invalid` は採点対象の試行件数で、制約確認用の試行を含まない。いずれの規則案も大きい方が良い指標を比較する。

出所は run ID ごとに保管された `result_summary.json`、`run_manifest.json`、`scenario.yaml`（記録のある run）。`run_loop.py` は `result_summary.json` に記録済みの `targets_rate_min` を比較する。`targets` の `occupied / total` は記録値との突き合わせに使った。観測値と差の表示は小数第4位に丸め、差の計算には丸め前の記録値を使う。表の「—」は指標または評価の記録なし。

### 通常のスイートとループ

i290 と i301 の target commit はそれぞれ `175727c9` と `1a7836ab`。player commit は両方とも `011760b2`（Unity 6000.0.85f1）だが、ビルド時刻は異なる。両方でシナリオごとの `scenario.yaml` SHA-256 は一致する（obstacles `88d337e1…`、house `f602ca5e…`、plain は記録なし）。

| run_id | targets_rate_min（最小対象と占有セル数） | successes / trials | contacts | invalid |
|---|---|---:|---:|---:|
| `i290-suite3-20261210-plain` | —（wall_reproduction_min 1.0000、mapping は `fail`、`no_misclosures: false`） | — | — | — |
| `i290-suite3-20261210-obstacles` | 0.9756（east 80/82） | 9/9 | 0 | 0 |
| `i290-suite3-20261210-house` | 0.9333（P3 28/30） | 26/27 | 0 | 0 |
| `i301-loop-rt-20261210-plain` | —（wall_reproduction_min 1.0000） | 9/9 | 0 | 0 |
| `i301-loop-rt-20261210-obstacles` | 0.9643（A1 27/28） | 9/9 | 0 | 0 |
| `i301-loop-rt-20261210-house` | 0.9000（P3 27/30） | 27/27 | 0 | 0 |

### スイープと再評価

i335 は obstacles、i336 は house。通常2件と比べ、target は `55dcd1b5`、player は `99c50a95` ともに別版で、シナリオ定義の hash は各シナリオで一致する。g1 は車輪径 `0.067183 m` を明示。g2 は車輪径 `0.063824 m` と `base_driver.wheel_radius: 0.031912`、g3 は `go_to_goal.max_linear_speed: 0.12` を意図的に設定している。これらは条件差を含む観測範囲の参考に限る。

| run_id | targets_rate_min（最小対象と占有セル数） | successes / trials | contacts | invalid |
|---|---|---:|---:|---:|
| `i335-sweep-20261210-g1` | 0.9878（west・north 各81/82） | 9/9 | 0 | 0 |
| `i335-sweep-20261210-g2` | 0.9643（A1 27/28） | 9/9 | 0 | 0 |
| `i335-sweep-20261210-g3` | 0.9878（east 81/82） | 9/9 | 0 | 0 |
| `i336-sweep-20261210-g1` | 0.9667（P3 29/30） | 27/27 | 0 | 0 |
| `i336-sweep-20261210-g2` | 0.9000（P3 27/30） | 27/27 | 0 | 0 |
| `i336-sweep-20261210-g3` | 0.9000（P3 27/30） | 27/27 | 0 | 0 |

`i297-verify-i187` と `i297-verify-i187-tol02` はともに再評価の obstacles mapping（いずれも `fail`、最小 0.3125、A4 5/16、arrival 記録なし）。正本の subject と manifest の target／player commit、シナリオ hash が記録されておらず、通常 run と同じ条件の記録として扱えないため、規則値の根拠から外す。

## 次回周に宣言する規則案

```yaml
regression:
  metric_rules:
    - kind: mapping
      metric: targets_rate_min
      direction: higher_is_better
      max_regression: 0.07
    - kind: arrival
      metric: successes
      direction: higher_is_better
      max_regression: 1
```

### mapping の許容幅 0.07（比率差で7ポイント）

- 通常2件の絶対差は obstacles で 0.0113、house で 0.0333。
- 条件の異なる g1 まで含めると、obstacles は 0.9643～0.9878（幅 0.0235）、house は 0.9000～0.9667（幅 0.0667）。g2／g3 の結果も今回の記録ではこの範囲内だが、パラメータを変えた観測である。
- 占有セル1個による刻みは、obstacles では小対象16・28セルでそれぞれ 0.0625・0.0357、壁82セルで 0.0122。house では30・36・82・88セルでそれぞれ 0.0333・0.0278・0.0122・0.0114。最小対象が入れ替わる場合（例は i290 と i301 の obstacles）、最小値の差を同一対象のセル数の差には換算できない。
- 0.07 は通常2件の差、条件差を含む g1 までの幅、例示した対象の1セル分を許容し、それを超える低下を拾うための運用上の値。現行形式で次回から使えるよう両シナリオで共通にする。この幅は obstacles の観測幅より広い。同じ対象が最小のままなら、0.07 を初めて超える占有セル減少は、総数16・28・82セルでそれぞれ2・2・6個、総数30・36セルで各3個、88セルで7個となる。
- 登録済み合格線は `eval_mapping.py` の `MIN_WALL_RATE = 0.80`。obstacles／house の mapping では全対象が 0.80 以上で `pass`。例えば baseline が 26/30（約 0.8667）なら、24/30（0.8000）への低下は約 0.0667 で、合格線まで後退しても metric finding は出ない。今回値が 0.80 未満なら mapping は `fail` となり、baseline が `pass` であれば低下幅とは独立に `status_regression` が出る。例えば 25/30 から 23/30 なら、低下は約 0.0667 で metric finding は出ず、status finding は出る。

### arrival の許容幅 1（成功試行1件）

通常2件では house に 26/27 と 27/27、obstacles に 9/9 が記録された。house で観測した1件差を許容するため両シナリオで共通の絶対幅1件を使う。1件は obstacles で全試行の約11.1%、house で約3.7%に当たり、割合としての感度は異なる。

| baseline の successes の例 | metric finding なし（1件減） | metric finding あり（2件以上減） |
|---|---:|---:|
| obstacles の 9 | 8 | 7以下 |
| house の 27 | 26 | 25以下 |

`run_loop.py` は baseline の成功数 B と今回の成功数 C について `B - C > 1` で metric finding を出す。`trials` の一致は自動検証しないため、両側の試行数を照合する。

登録済みの `min_successes` は obstacles が 8/9、house が 24/27。接触・無効試行など他の失格要因がない場合、obstacles の `pass` 内の 9→8 は検出できない。9からは7以下、8からは6以下で metric finding が出るが、いずれも既に `fail` の範囲で、8→7 では `status_regression` のみが出る。house では 27→25・24 や 26→24 で `pass` のまま metric finding が先行する。

`contacts` と `invalid` は `metric_rules` から外す。接触が1件でもあれば `verify_arrival.py` が `overall.ok` を false にし、変換器は `invalid >= 1` を優先して `status=invalid` にする（invalid が0で `overall.ok` が false なら `fail`）。baseline が `pass` ならどちらも `status_regression` で拾える。接触と無効試行が併発すると `invalid` が優先され、status だけでは接触が見えない。やむを得ず非 `pass` の baseline を使う場合は `status_regression` が働かないため、正本を手動で確認する。

再実行後は各 suite 要素の最終 run（`final_run_id`）だけを比較する。途中の `invalid` が `pass` に回復すると status finding に出ないため、`attempt` と suite 報告で途中経過を確認する。obstacles の制約確認試行 C1 は `overall.ok` や採点件数の集計外であり、`metrics.constraint_established` は boolean なので `metric_rules` でも拾えない。制約確認の成否は正本で確認する。

## 比較の限界と宣言時の確認

- mapping／arrival ともに同条件反復の記録がなく、版や設定の差と実行のばらつきは分離できない。1 run 対1 run のため、baseline が高いと一時的な低下も拾いやすく、低いと低下を見逃しやすい。mapping の最小値は一つの対象の落ち込みに反応する一方、最小値を更新しない他の対象の悪化は表れない。
- metric finding は数値の後退を示す。原因や登録済み基準の合否は正本や元記録で確認する。今回が `fail` でも指標が改善していれば、その規則の metric finding は出ない。
- 採点対象の試行数やシナリオ定義を変えた場合は、この規則での直接比較を見送り、別条件として記録する。target／player の意図的な変更は事前に明示し、変更そのものが比較目的ならそれ以外の条件をそろえる。測定条件が変わる場合は比較の成立と baseline の見直しを実行前に判断する。

### 実行前のチェックリスト

- [ ] 対象 suite、baseline の run ID と定義、規則、指示の形式版を実行前に固定する。suite と baseline の双方に `plain`、スイープ、再評価、動的シナリオ（`dynamic.yaml`）・動的 probe が入っていないことを確認する。
- [ ] suite の SHA-256 を `suite_sha256` に記録する。baseline 定義と両側のシナリオ定義の SHA-256 は実ファイルから計算して全桁を記録・照合し、target／player の版とビルド条件も記録する。suite の hash はランナーが照合する。結果を見てから変更しない。
- [ ] baseline は人手で登録し、差し替え理由は定義の `memo` に残す。過去周の baseline は自動更新されない。
- [ ] baseline 正本で対象4セルすべてが `pass`、両 arrival の `contacts`／`invalid` がともに0であることを確認する。mapping の `targets_rate_min` と arrival の `successes` が数値で、arrival の `trials` が obstacles 9／house 27 で今回の計画と一致し、シナリオ定義と採点条件が比較可能であることを確認する。条件を満たすまで宣言を保留する。
- [ ] F-4 の事前登録値を再実行上限（`--max-retries`）に指定する。再実行対象は error／invalid のみ。占有見込みは F-4 の事前登録と実行計画に合わせて `--expected-minutes` に明示する。

### 実行後のチェックリスト

- [ ] 報告の `result` が `aborted` でなく、両側に読み取り問題がなく、両側の `superseded` が空であることを確認する。代表 run・`attempt`、両側の4セル、指標名と数値の実在、`trials` の一致を照合する。指標欠落や試行数不一致は比較未確認として記録する。
- [ ] suite 報告で再実行の経過を確認する。arrival の `contacts`／`invalid`、元正本の `verdict.reasons`、obstacles の `constraint_established` を確認する。ループ報告にない項目は元正本で確認する。

## 読み取り専用 identity replay（実施済み）

2026-12-10 に `i345-loop-metric-replay-20261210` を実施。指示は `format_version: 2`、報告は `mode: replay`、`replay.executed: false`。終了コードは0。報告の保管先はリポジトリ外の Mac 上の `~/workspace/ddr-wt/i345-loop-metric-replay-20261210/loop-report.json`。replay 指示では `suite` と `suite_sha256` を省く。

両側とも `i301-loop-rt-20261210-obstacles` と `i301-loop-rt-20261210-house` を使用。両側で4セルすべて `pass`、読み取り問題なし、`superseded` は両側とも空。findings 0件、notes 0件、`result: no_regressions`。全セルで両側の `subject` は `1a7836ab07616359951e28f92013927aef901b39`、`attempt` は0。

| シナリオ | mapping `targets_rate_min` | arrival `successes / trials` | `contacts` | `invalid` |
|---|---:|---:|---:|---:|
| obstacles | 0.9642857142857143 | 9/9 | 0 | 0 |
| house | 0.9 | 27/27 | 0 | 0 |

同一 run 同士では差がなく、findings 0件は構成上の帰結である。既存結果の退行判定、閾値の妥当性、誤警報率の評価には使えない。指標名の誤記でも規則は通知なしで飛ばされうるため、`metric_rules` の各 `kind`／`metric` と `comparison.cells` の各 `kind`／`metrics` キーを両側で突き合わせ、表の数値が存在することを確認した。

### 入力の SHA-256

以下は報告の `replay.inputs` の記録値。各 run の summary／manifest の hash は両側で一致する。

- 指示 `loop.yaml` — `ccde206907af67dadd73fec39bafe491a7d6f6744e8b895a6c3b92953df1e1a4`
- baseline 定義 `baseline.json` — `b0341ef1933e87c00eb60beffeef2b7e62ea0c0c373a4fbdbbb71b9bafc8fbc0`

| run ID | `result_summary.json` | `run_manifest.json` |
|---|---|---|
| `i301-loop-rt-20261210-obstacles` | `d3b00fe10ab59d0e3e1ff3251073178d9767c68161b9d5c1f2e42524b1c0794e` | `ebf7891f0dee9e75d3b566165929cb2f7b073b24b3e9783dda2804925a10394a` |
| `i301-loop-rt-20261210-house` | `521105d0dfb07db021d3f559ea25444eb45eb24237cdfef375351231a77f1a7f` | `76394bd494e7b486c995f30836b908c5b6fe7dfe978c1e97216a7240b5845b95` |
