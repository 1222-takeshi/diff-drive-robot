# Pico 較正手順書（Issue #71 / PR-20）

`tools/calib/calib_pico.py` で走行試験（trial）を記録し、その結果を
`calib_result.yaml`（候補値・統計・合否）にまとめるための手順を、
Takeshi が一人で実施できるようにまとめたものである。

- 安全の正は [safety.md](safety.md)。本書と矛盾する場合は safety.md を優先する。
- 実機の幾何（車輪径・車輪間距離）の既存実測は
  [measurement-record-20261129.md](measurement-record-20261129.md)。
- エンコーダのパルス数計測（DIAG）は
  [mn1-session-procedure.md](mn1-session-procedure.md) の
  「Encoder diagnostic の手順」を使う。
- ツールが出す値は **候補値**。`params.yaml` への反映はレビュー後に
  別 PR で行う（この手順では自動反映しない）。

## 対象パラメータ

| パラメータ | 意味 | 単位 |
|-----------|------|------|
| `wheel_radius` | 車輪半径 | m |
| `wheel_separation` | 左右車輪間距離（トレッド） | m |
| `encoder_slits` | ホスト側の実スリット数（1 回転のパルス数 P） | pulse/rev |
| `firmware_encoder_slits` | ファームウェア `config.h` の `ENCODER_SLITS`（F、現在は 24） | slit |
| `max_linear_speed` | VEL 255 の直進速度（候補値から換算） | m/s |

## 事前準備

1. `safety.md` の実機試験前チェックリストを確認する。
   - ESTOP（モーター電源の物理切断手段）を確保する。
   - 異常発熱・異音・異臭があれば即停止する。
   - テスト走行では車輪を床に接地させる必要があるため、周囲に障害物のない
     広い場所を確保する。初回の通電確認は `safety.md` に従い車輪を浮かせて行う。
2. モーター電源を切った状態で Pico を USB 接続し、シリアルポートを確認する。
   - Linux: `/dev/ttyACM0`、macOS: `/dev/tty.usbmodem*`。
   - 実機の `run --port` には `pyserial` が必要。`--mock` は標準ライブラリだけで動く。
3. 較正セッション用の新しいディレクトリを用意する（例: `/tmp/calib-20261223`）。
   既に `trial_*.json` があるディレクトリは `run` がエラーにする
   （前のセッションを上書きしないため）。セッションごとに新しいディレクトリを使う。
4. USB ケーブルは車輪に絡まないように上方へ逃がし、直進約 0.4 m と
   その場旋回約 1 回転（`--duration 8` の場合の目安）に足りる長さと余裕を持たせる。

## 手順 0: mock でのドライラン（AC-C-0）

実機を使わずに `run` → `summarize` の一通りを確認する。モーターは動かさない。

```sh
PYTHONDONTWRITEBYTECODE=1 python3 -m tools.calib.calib_pico run \
    --mock --out-dir /tmp/calib-mock --trials 3
PYTHONDONTWRITEBYTECODE=1 python3 -m tools.calib.calib_pico summarize \
    /tmp/calib-mock --out /tmp/calib-mock/calib_result.yaml
```

確認項目:

- `trial_*.json` が 6 個（straight 3・turn 3）できる。
- `calib_result.yaml` の `verdict.overall` が `PASS` になる。
- 候補値が mock の真値に近い（`wheel_radius` ≈ 0.0335915、
  `wheel_separation` ≈ 0.12873、`encoder_slits` = 20、`firmware_encoder_slits` = 24）。

mock の結果は手順の確認用であり、実機の較正値ではない。

## 手順 1: 参照パラメータを用意する

`run` に渡す参照値（全 trial で共通）を決める。

1. **車輪半径 `wheel_radius`**: ノギスで車輪径を測り、半径に換算する。
   既存の実測値は直径 0.067183 m → 半径 0.0335915 m。
2. **車輪間距離 `wheel_separation`**: 左右車輪の接地面中心間（トレッド）を測る。
   既存の実測値は 0.12873 m。
3. **エンコーダのスリット数 `encoder_slits`（P）**:
   モーター電源を切った状態で `mn1-session-procedure.md` の DIAG 手順を実施する。
   `DIAG ON` → 車輪を手で 1 回転 → `DIAG READ` → `DIAG ZERO` を左右それぞれ
   3 回以上繰り返し、rising edge 数の代表値を決める。
   `DIAG OFF` で通常モードに戻す（戻しただけでは動かない。新しい VEL が必要）。
4. **`firmware_encoder_slits`（F）**: `firmware/pico/src/config.h` の
   `ENCODER_SLITS` と同じ値を渡す（現在は 24）。

参照値が左右で大きく異なる場合や、どちらを採用したか判断が必要な場合は、
推測で決めず、採用した値と理由を記録に残す。

## 手順 2: 実機で trial を実行する

先に、車輪を浮かせた状態で回転方向と停止を確認する。初回の通電は
`safety.md` に従い片方のモーターだけを接続して行う。確認できたら両方を接続し、
モーター電源を入れて次を実行する（距離の入力は空欄、ディレクトリは使い捨て）。

```sh
PYTHONDONTWRITEBYTECODE=1 python3 -m tools.calib.calib_pico run \
    --port /dev/ttyACM0 --out-dir /tmp/calib-lifted --kind straight --trials 1
```

続いてロボットを床に置き、本番の trial を実行する。
新しいディレクトリを指定し、直進（straight）と旋回（turn）を各 3 回以上実施する。

```sh
PYTHONDONTWRITEBYTECODE=1 python3 -m tools.calib.calib_pico run \
    --port /dev/ttyACM0 \
    --out-dir /tmp/calib-real \
    --trials 3 \
    --duration 8 \
    --wheel-radius 0.0335915 \
    --wheel-separation 0.12873 \
    --encoder-slits 20 \
    --firmware-encoder-slits 24
```

- 各 trial の前に確認のプロンプトが出る。手と周囲の物を離してから Enter を押す
  （`q` で中止）。押すとすぐに動き出す。
- 各 trial は `VEL 60 60`（直進）または `VEL 60 -60`（旋回）を指定秒数 5 Hz で送り、
  `VEL 0 0` で停止する。ランプ降下の終了を待ってから次の trial に進む。
- 直進 trial では、停止後に**実際に進んだ直線距離 [m]** を測って入力する
  （プロンプトは trial ごとに表示される。空欄にすると距離なしの trial になる）。
  車輪のスリップや直進ずれで距離が測れない場合は、無理に値を入れず再試験する。
- 旋回 trial は IMU の yaw 変化を使うため、距離入力は求められない。
- yaw は地磁気で補正されるため、地磁気が乱れていると長い旋回で実際より小さく
  読み、`wheel_separation` が大きく出る（ばらつきが小さいので `PASS` になりうる）。
  値を採用する前に、床の目印で 1 回の旋回角を測り、表示される `yaw=`（rad）と
  大きくずれないことを確認する。
- 途中で異常（発熱・異音・暴走）を感じたら、すぐにモーター電源を物理的に切る。
- ENC のパルスは整数なので、走行が短いと推定がずれる。既定の 2 秒では
  片輪約 9 パルス（1 パルス = 約 11%）しかないため、実機では 8 秒以上を使う
  （8 秒で約 38 パルス、1 パルス = 約 3%）。同じ方向の偏りは
  `relative_stdev` では検出できない。mock は端数パルスを返すのでこの誤差は出ない。
- 速度・時間を変える場合は `--velocity`（1〜255）と `--duration`（秒）で指定する。

## 手順 3: 結果をまとめる

```sh
PYTHONDONTWRITEBYTECODE=1 python3 -m tools.calib.calib_pico summarize \
    /tmp/calib-real --out /tmp/calib-real/calib_result.yaml
```

`--out` を省略すると `SESSION_DIR/calib_result.yaml` に出力する。

### 出力の見方

`calib_result.yaml` は次の 3 部構成（`params.yaml` と同じ
`base_driver.ros__parameters` 形式の候補値を含む）:

1. `base_driver.ros__parameters`: 候補値
   - `wheel_radius`: 直進 trial の平均から推定
   - `wheel_separation`: 旋回 trial の平均から推定（半径は直進 trial の推定値、
     直進がなければ参照値を使う）
   - `encoder_slits`: DIAG で求めて `run` に渡した参照値（推定しない。旋回だけでは
     車輪間距離と分離できないため）
   - `firmware_encoder_slits`: 参照値（ファームウェアの F）
   - `max_linear_speed`: `target_rpm_max × 2π × wheel_radius / 60 × F / P`
2. `statistics`: 各推定値の `n`（有効 trial 数）、`mean`、`stdev`、
   `min`、`max`、`relative_stdev`（標準偏差 / 平均の絶対値）
3. `verdict`: パラメータごとの `PASS` / `FAIL` / `INCOMPLETE` と `overall`

### 合否の基準（既定値）

- 各パラメータについて、有効な trial が `--min-trials`（既定 3）未満なら
  `INCOMPLETE`。
- 有効 trial が 3 件以上で、`relative_stdev` が
  `--max-relative-stdev`（既定 0.05 = 5%）以下なら `PASS`、超えたら `FAIL`。
- `overall` は `FAIL` > `INCOMPLETE` > `PASS` の順で厳しい方を採用する。
- 形式不正・距離欠落・旋回の符号不一致・参照パラメータ不一致などの trial は
  `invalid_trials` に理由つきで記録され、集計から除かれる。
  距離などが欠けた trial があると `overall` は `PASS` にならない。

終了コード: `0` = `overall: PASS`、`1` = `FAIL` または `INCOMPLETE`、
`2` = 引数・ディレクトリ・ファイルのエラー。

### FAIL / INCOMPLETE のとき

- `INCOMPLETE`: `invalid_trials` の理由（距離の入力漏れ、ENC が片輪 0、旋回の
  向きと yaw 符号の不一致など）を直し、**新しいディレクトリ**で `run` を
  最初からやり直す（`run` は既存の trial に追記しない）。
- `FAIL`: `statistics` のばらつきを確認し、スリップ・車線ずれ・測定ミスが
  ないか見直して再試験する。実機の再現性が悪い場合は、無理に値を採用せず
  原因（床の状態、タイヤの滑り、エンコーダの取り付けなど）を記録する。

## trial ファイル（`trial_*.json`）の形式

`run` が書き出す JSON は `summarize` の入力になる。手動で作る場合も同じ形式にする。

| フィールド | 内容 |
|-----------|------|
| `kind` | `straight` または `turn` |
| `params` | 参照パラメータ（`wheel_radius`、`wheel_separation`、`encoder_slits`、`firmware_encoder_slits`） |
| `enc_left_rpm_sec` / `enc_right_rpm_sec` | ENC（rpm）× 制御周期の積分（符号付き、rpm·s） |
| `yaw_delta_rad` | trial 中の IMU yaw 変化（rad、直進は 0 付近） |
| `measured_distance_m` | 直進 trial の実測距離（m）。旋回では `null` |
| `firmware` | `target_rpm_max`、`ramp_rpm_per_step`、`control_period_s` |
| `source` | `mock` または `serial` |

同じセッション内の全 trial は同じ参照パラメータに揃える（不一致は無効 trial になる）。
停止時にファームウェアが ENC 行を出さない最後のランプ降下分は、
`firmware` の値から `tail_correction_rpm_sec()` で補正している。

## 手順 4: 候補値の扱い

`calib_result.yaml` の候補値はそのまま `params.yaml` を書き換えない。
`verdict.overall` が `PASS` であることを確認し、値をレビューしてから、
別 Issue / 別 PR で `ros2_ws/src/ddr_base_driver/config/params.yaml` と
関連テストの期待値を更新する。反映時は `docs/mn1-params-template.yaml` の
換算方針（`max_linear_speed` は VEL 255 = 50 RPM と F/P の比を掛ける）を参照する。

## テスト（mock のみ・実機不要）

```sh
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest tools.calib.test_calib_pico -v
```

mock 相手の `run --mock` → `summarize` の通し確認、推定値・統計・合否、
不正 trial の扱いを含む。
