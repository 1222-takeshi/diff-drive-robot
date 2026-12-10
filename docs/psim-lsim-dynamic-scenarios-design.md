# 動的シナリオの表現設計（シナリオ YAML の拡張と Unity 側との境界面）

Issue #294（第3段階の分割案 F）。親 Issue は #288、土台の設計は
docs/psim-lsim-stage3-design.md の設計3である。本書は設計3の
未決事項3（動的シナリオの表現の詳細）を詰めたもので、表現設計の
正本とする。実装は分割案 G（Issue #295）で、本書を入力として
Unity 側と sim 側を分けて進める。

本書の範囲は、シナリオ YAML への項目追加の設計と、Unity 側との
境界面の固定までである。判定基準は本書では作らない（8節）。

## 1. 現行のシナリオ YAML（拡張の土台）

シナリオ定義の正本は `tools/sim_eval/scenarios/` の YAML で、
現行は obstacles.yaml と house.yaml の2件がある（登録文書は
docs/sim-cam-extra-scenarios.md）。素の部屋（plain）は YAML を
持たず、暗黙の空環境として扱う。現行のトップレベル項目は次の
とおりである。

| 項目 | 内容 |
|---|---|
| `scenario` | シナリオの識別名 |
| `room` | 部屋（inner_width / inner_depth / wall_thickness / wall_height） |
| `objects` | 静的な物体の列。各要素は name / kind（box・partition）/ center [x, y] / size [x方向, y方向] / height |
| `doorways` | ドア開口の列。各要素は name / rect [x0, y0, x1, y1] |
| `mapping_route` | 地図化走行の手順（lap_waypoints / laps / reverse_lap_waypoints） |
| `arrival` | 到達試行の手順（goals / repeats / constraint_goal、または tours / legs） |

座標はすべて map フレーム（部屋中心が原点、単位は m、yaw は
rad）である。読み手（eval_mapping.py 等）は項目を `.get()` で
読み、存在しない項目は「なし」として扱う。未知のトップレベル
キーは無視される。

Unity 側のシーン生成は、正本と同値の定義を C# 側に持ち
（DiffDriveScenario.cs）、EditMode テストで一致を固定している。
プレイヤーはシナリオをビルド時に DD_SCENARIO で固定する。

## 2. 拡張の原則

1. 追加は、トップレベルの任意キーの追加でのみ行う。追加項目を
   使わないシナリオは従来どおりに読め、意味が変わらない
   （後方互換。7節）。
2. 座標・単位・時刻の約束は現行を継承する。位置は map
   フレーム、長さは m、角度は rad、時刻は sim 時間（/clock）
   で測る。
3. 名前はシナリオ内で一意とする。`objects` と `actors` は
   同じ名前空間を共有し（一つの物体を静的・動的の両方で宣言
   しない）、`events` と `faults` の名前はそれぞれの中で
   一意とする。
4. 宣言的に書く。手続きやスクリプトは持ち込まない。乱数は
   使わない（現行シナリオと同じく、実行は再現可能とする）。
5. シナリオ YAML に版項目（format_version 等）は新設しない。
   互換は「任意キーの追加のみで拡張する」という規則で担保
   し、既存キーの意味の変更・必須化は破壊的変更として扱う
   （本書の改訂と関係者の合意を要する）。

## 3. 動的アクター（`actors`）

経路で動く障害物・他アクターを宣言する。トップレベルキー
`actors`（任意）に列で書く。形状・寸法の項目は `objects` と
同じ項目名・同じ意味とし、違いは運動の宣言だけである。

| 項目 | 必須 | 内容 |
|---|---|---|
| `name` | ○ | 名前（objects と共有する名前空間で一意） |
| `kind` | ○ | 形状の種別。objects と同じ語彙とし、当面は box |
| `size` | ○ | フットプリント [x方向, y方向]（m） |
| `height` | ○ | 高さ（m） |
| `waypoints` | ○ | 経路のウェイポイント列（1点以上）。先頭が初期位置 |
| `speed` | △ | 区間の既定速度（m/s）。waypoints が2点以上なら必須 |
| `mode` | － | once（既定）/ loop / pingpong |
| `initial_yaw` | － | 初期の向き（rad）。既定は最初の区間の進行方向、1点のみの場合は 0 |
| `face_motion` | － | 移動中に進行方向を向くか（既定 true）。false なら initial_yaw で固定 |
| `start` | － | 開始の形（後述）。既定は at_start |

ウェイポイントの各要素は、`[x, y]` の列か、次の辞書のどちら
でも書ける（混在可）。

- `at`: [x, y]（必須）
- `speed`: そのウェイポイントへ向かう区間の速度（m/s）。
  アクターの `speed` を上書きする
- `dwell`: 到着後の停止時間（s）。既定 0

`start` は辞書で書く。

- `{type: at_start}`：シナリオ開始と同時に、初期位置から
  移動を始める
- `{type: triggered, trigger: <トリガ>}`：初期位置で静止し、
  トリガ（5節）が発火した時点で移動を始める
- `{type: hidden}`：出現するまで存在しない。イベントの
  `show`（5節）で初期位置に現れ、そのまま移動を始める
  （waypoints が1点なら静止したまま現れる）

運動の意味は次で固定する。

- 移動はウェイポイント間の直線補間で、区間の速度は一定と
  する（加速・減速は表現しない）。
- `once` は最終点で停止、`loop` は最終点から先頭へ直線で
  戻って繰り返し、`pingpong` は列を逆順に辿って往復する。
- `dwell` の間はその場で停止し、向きは維持する。
- アクターはシナリオ開始（t=0）時点で waypoints の先頭に
  存在する（`start.type` が hidden の場合を除く）。

## 4. ドア開口の変化（`doorways` の拡張と `set_door`）

ドア開口の開閉は、可動のパネルとして表現する。

- `doorways` の各要素に任意項目 `panel` を追加し、その開口に
  対応するパネルのアクター名を指す。
- パネルは `actors` に宣言する。通常のアクターと異なり、
  waypoints は2点ちょうどとし、先頭が閉位置、2点目が開位置
  とする。`start` と `mode` は使わない（パネルは `set_door`
  でのみ動く）。
- イベントの action `set_door`（5節）が、パネルを開位置
  （open: true）または閉位置（open: false）へ、パネルに
  宣言された `speed` で動かす。
- 開口の評価範囲（rect）は従来どおり doorways の宣言が正で
  あり、ドアの開閉は「その範囲に物理的に何があるか」を
  変えるだけである。開き具合の中間値（0..1）は持たない。

## 5. イベント（`events`）とトリガ

時刻または条件で発火する環境変化を宣言する。トップレベル
キー `events`（任意）に列で書く。

| 項目 | 必須 | 内容 |
|---|---|---|
| `name` | ○ | 名前（events の中で一意） |
| `trigger` | ○ | 発火条件（トリガ） |
| `actions` | ○ | 環境変化の列（1つ以上）。宣言順に適用する |
| `repeat_every` | － | time トリガでのみ有効な繰り返し間隔（s）。発火は at + k × repeat_every（k = 0, 1, …） |

トリガは辞書で書き、アクターの `start`（3節）と形式を共有
する。

- `{type: time, at: <秒>}`：シナリオ開始を原点（t=0）とする
  sim 秒に達したとき
- `{type: ego_within, center: [x, y], radius: <m>}`：自車が
  円内に入ったとき。自車位置は真値（/sim/truth の自車姿勢）
  で判定する（イベントは環境側の仕掛けであり、被検証対象の
  推定に依存させない）。開始時点で既に円内にいる場合は
  t=0 で発火する

イベント同士の連鎖（他のイベントの発火をトリガにする形）は
持たない。必要になれば任意キーの追加で拡張する。

action の語彙は次で固定する。

| type | 項目 | 意味 |
|---|---|---|
| `show` | `target`: objects または actors の name | 対象を出現させる。objects は `initially_hidden: true`（後述）のもの、actors は `start.type: hidden` のものが対象 |
| `hide` | `target`: 同上 | 対象を消去する |
| `set_door` | `doorway`: doorways の name、`open`: true / false | 4節のパネルを開閉する |
| `set_environment` | `key`、`value` | 環境条件の変更。骨格のみ（6節） |

静的な物体の出現に対応するため、`objects` の各要素に任意
項目 `initially_hidden`（既定 false）を追加する。true の
物体はシナリオ開始時点では存在せず、`show` で現れる。

同じ sim 時刻に複数のイベントが発火する場合は、宣言順に
評価・適用する。各イベントは既定で1回だけ発火する
（`repeat_every` を持つ time トリガを除く）。

## 6. 故障注入（`faults`）と環境条件（`environment`）— 骨格のみ

センサ故障の注入と環境条件（照明・路面）の変化は、本書では
宣言の置き場と項目の骨格だけを固定し、語彙と意味は確定
しない。

`faults`（トップレベル、任意）の各要素の骨格：

| 項目 | 内容 |
|---|---|
| `name` | 名前（faults の中で一意） |
| `target` | 対象の識別子（文字列。語彙は未確定） |
| `trigger` | 5節のトリガと同じ形式 |
| `kind` | 故障の種類（文字列。語彙は未確定） |
| `params` | 任意の辞書（内容は未確定） |

`environment`（トップレベル、任意）は辞書とし、予約キー
として `lighting`（照明）と `floor`（路面）を持つ。値の型・
単位・既定値・意味は確定しない。イベントの `set_environment`
も、対象キーを指す置き場だけを持ち、値の意味は確定しない。

target / kind の語彙と各項目の意味は、センサモデル側
（robots-unity-sim）の対応と合わせて、後続の設計で確定
する。本書の段階では、`faults` と `environment` を含む
シナリオは実行系の対応外であり、7節の「解釈できない宣言を
無視して進めない」規則の対象とする。

## 7. 後方互換の担保

- 新規キー（`actors` / `events` / `faults` / `environment`）
  と新規の任意項目（`doorways.panel`、
  `objects.initially_hidden`）はすべて任意であり、欠けて
  いれば「その要素なし」として現行と同一の意味になる。
- 登録済みのシナリオ（obstacles.yaml / house.yaml）は変更
  しない。plain が YAML を持たない扱いも維持する。
- 既存の読み手は未知のトップレベルキーを無視するため、
  新規キーの追加によって既存シナリオの読み込み・判定は
  変わらない。
- ただし、動的要素を含むシナリオを、それを解釈しない実行系
  で実行すると、環境が静的なまま判定だけが進む誤った実行に
  なる。分割案 G への要求として、実行系は動的要素の存在を
  検出し、対応していない場合は実行を拒否すること（無視して
  進めないこと）を明記する。`faults` / `environment` を含む
  シナリオも、対応が入るまでは同じ扱いとする。

## 8. Unity 側との境界面

両側の境界面は、シナリオ YAML の形式（本書の項目定義）と
する。座標系・単位・時刻の約束は1節・2節のとおり現行を
継承する。

Unity 側（robots-unity-sim、分割案 G の範囲）の責務：

- アクターの生成（t=0 の配置、hidden の扱い）と経路追従
  （直線補間・一定速度・dwell・mode の意味は3節のとおり）
- イベントの監視（時刻は sim 時間、自車位置は真値）と
  action の適用、ドアパネルの開閉
- 動的物体のセンサモデルへの反映（超音波の反射、カメラへの
  映り込み）。表面の前提（外壁と同じ単色）は動的物体にも
  適用する
- 真値の出力：アクターの時刻つき姿勢を /sim/truth の系で
  得られること（判定側が「時刻 t におけるアクター位置」を
  引けることが要求。形式の詳細は G で決める）
- 発火したイベントを、sim 時刻つきで run の記録に残すこと
  （事後に発火時刻を照合できるようにするため）
- 静的項目の C# 複写と EditMode テストで同値を固定する
  流儀は維持し、動的項目についても YAML との同値性を固定
  する。YAML を直接読む形への複写の解消は、本書の範囲外
  とする（S0 論点1の R1 の経緯による）

sim 側（diff-drive-robot、分割案 G の範囲）の責務：

- YAML の読み込みと検証（本書の項目定義に対する形式検証。
  名前の一意性、参照の解決（show / hide の target、
  doorways.panel、トリガの参照）、speed の必須条件、
  パネルの waypoints が2点であること、等）
- 実行手順：mapping_route / arrival は従来どおり静的な手順
  として扱う。動的要素は環境側が自律的に動くため、実行
  手順への変更は持たない
- 新しい動的シナリオを登録する際は、シナリオ名の追加に
  伴う実行系の対応（プレイヤーのシナリオ切り替え、実行
  指示のシナリオ検証）も G の範囲で行う

## 9. 判定の扱い

- 動的シナリオの判定基準は本書では作らない。各動的シナリオ
  の登録時に、登録文書で別途事前登録する（既存の追加
  シナリオと同じ流儀）。
- 既存の登録済み基準（Issue #145・#146・#187・#188 と各
  登録文書）には触れない。
- 本書は表現と境界面のみを固定し、基準の新設・変更を
  含まない。

## 10. 形式の例示

次は形式の例示であり、登録済みシナリオではない（数値に
意味はない）。

```yaml
scenario: dynamic_example

room:
  inner_width: 4.0
  inner_depth: 4.0
  wall_thickness: 0.05
  wall_height: 1.0

objects:
  - name: B1
    kind: box
    center: [1.20, -1.20]
    size: [0.30, 0.30]
    height: 0.40
    initially_hidden: true

actors:
  # 経路を往復する動く障害物。開始はイベント E1 の発火時。
  - name: M1
    kind: box
    size: [0.30, 0.30]
    height: 0.40
    waypoints:
      - [-1.50, 0.80]
      - {at: [1.50, 0.80], dwell: 2.0}
    speed: 0.25
    mode: pingpong
    start: {type: triggered, trigger: {type: time, at: 20.0}}
  # ドア D1 のパネル（閉位置・開位置の2点）。
  - name: DP1
    kind: box
    size: [0.90, 0.05]
    height: 1.0
    waypoints:
      - [0.65, 0.50]
      - [1.55, 0.50]
    speed: 0.20

doorways:
  - name: D1
    rect: [0.20, 0.45, 1.10, 0.55]
    panel: DP1

events:
  - name: E1
    trigger: {type: ego_within, center: [0.0, -1.00], radius: 0.50}
    actions:
      - {type: show, target: B1}
  - name: E2
    trigger: {type: time, at: 60.0}
    actions:
      - {type: set_door, doorway: D1, open: true}

faults:
  - name: F1
    target: sonar_front
    trigger: {type: time, at: 30.0}
    kind: dropout
    params: {}

environment:
  lighting: {}
  floor: {}
```

（例示中の M1 の開始は `start` 側のトリガで宣言している。
E1 は B1 の出現だけを行う。両者は独立に発火する。）

## 関連

- 土台の設計： docs/psim-lsim-stage3-design.md（設計3、
  未決事項3）
- 棚卸し： docs/psim-lsim-inventory.md（Issue #241）
- S0 決定と2輪側の立場： docs/s0-psim-lsim-position.md
  （論点1の R1）
- 現行シナリオの正本： tools/sim_eval/scenarios/obstacles.yaml、
  tools/sim_eval/scenarios/house.yaml
- 現行シナリオの登録文書： docs/sim-cam-extra-scenarios.md
  （Issue #182）
- Unity 側の現行定義： robots-unity-sim
  unity/Assets/Robots/DiffDrive/Room/Runtime/DiffDriveScenario.cs
- 実装の分割案： Issue #295（分割案 G）
