# -*- coding: utf-8 -*-
"""
2輪実機ベンチテスト用スタンド生成スクリプト (Fusion 360)
使い方: Fusion 360 で [ユーティリティ] -> [スクリプトとアドイン] ->
        このフォルダ (BenchStand) を追加して実行する。
        置くだけで車体が載る一体フレーム型スタンドが1コンポーネントとして
        生成され、スケッチ・押し出しがタイムラインに残る。実行の最後に
        STEP / STL を書き出し、検証レポートを表示する。
        書き出し先: ~/Documents/Fusion 360/BenchStand/

単位: パラメータは mm で書く (API 内部は cm のため内部で変換)。
座標: X=前方, Y=左, Z=上。SmallDiffDrive と同じ座標系で、原点は
      スタンド設置面 (机上面) の、車軸中心の真下。
      車両は車輪下端が z=10 に浮いた状態で載る前提。

設計方針 (v3): v2 (置くだけトレイ型) の設計レビュー第2ラウンドで
「一つの剛体で車体を浮かせて評価できるようにするイメージだった」と
指摘を受けたため、ビーム+レール+ストッパの組み立て構成をやめ、
一つの剛体 (箱型の一体フレーム) に作り直した。
  - 厚い底板の上に周囲の壁が立ち、上面にベース板が落ち込む受け窪みがある
  - 板は受けレッジ (張り出し) と前壁上面で支持し、後壁とガイドリブで
    位置決めする
  - 車輪は両側壁の切り欠き (車輪ノッチ) の中で浮く
  - モーターは内部空洞 (床 z=6 の上) に収まる
  - 前壁・後壁の窓から内部へアクセスする
固定は一切使わない。ずれ・飛び出し対策は形状側 (後壁、ガイドリブ、
支持範囲に対する重心位置) で解いている。前方向は板が台からはみ出す
ため開放しており、後壁に当てて載せる運用とする (詳細は README)。

土台: cad/fusion360/SmallDiffDrive (現行小型2輪モデル) の寸法前提、
      docs/measurement-record-20261129.md (実測記録)、hardware/bom.yaml。

寸法の区分 (重要):
  - 実測済み (2026-11-29 ノギス計測の平均値): 車輪径・タイヤ幅・車輪間距離・
    車両全幅・ベース板幅。SmallDiffDrive と同じ値・同じ変数名を使う。
  - provisional (仮置き): ベース板長さ・板厚・板下面高さ、モーター外形と
    配置、キャスター位置・大きさ、電池ボックスや基板の配置。
    これらは MN1 セッション (2026-12-05) で実測されれば変わりうる。
    特に受けレッジの X 範囲 (LEDGE_F_X0 など) と車輪ノッチの X 範囲は
    provisional なレイアウト由来なので、実測後にパラメータを差し替えて
    再実行すること。
  - 設計値: スタンド側の寸法 (浮き量・ブロック外形・壁厚・窓位置など)。
    本スクリプトで決めた値。

sim 個体プロファイル (robots-unity-sim の profiles/diffdrive/default.yaml) との対応:
  WHEEL_DIAMETER  <-> vehicle.wheel_diameter_m   (= 0.067183, 実測)
  TREAD           <-> vehicle.wheel_separation_m (= 0.12873, 実測)
"""
import math
import os
import traceback

import adsk.core
import adsk.fusion

# ---------------- 車両側パラメータ (mm) ----------------
# 実測済み (2026-11-29)。SmallDiffDrive と同名・同値
WHEEL_DIAMETER = 67.183     # 実測 (代表値。左 67.37 / 右 67.00)
WHEEL_WIDTH = 24.567        # 実測 (代表値。左 24.70 / 右 24.43)
TREAD = 128.73              # 実測 (タイヤ中心同士)
VEHICLE_WIDTH_MEASURED = 151.77  # 実測 (タイヤ外側間)
BASE_WIDTH = 99.30          # 実測 (ベース板幅)

# provisional (仮置き。未計測。SmallDiffDrive と同名・同値)
BASE_LENGTH = 160.0         # provisional: 「155 mm 超」までしか分かっていない
BASE_T = 3.0                # provisional: アクリル板想定
BASE_Z = 30.0               # provisional: ベース板下面の高さ (接地点基準)
PLATE_X_CENTER = 10.0       # provisional: SmallDiffDrive モデル上の板中心 X
MOTOR_L = 66.0              # provisional: TTモーター系の概形 (型番不明)
MOTOR_H = 19.0              # provisional
MOTOR_DROP = MOTOR_H + 3.0  # 板下面からモーター下面までの下がり (モデル由来)
MOTOR_X_HALF = MOTOR_L / 2.0  # モーターの X 方向半幅 (中心は x=0)
CASTER_X = 78.0             # provisional: キャスター中心 X (モデル由来)
CASTER_R = 15.0             # provisional: キャスター球の近似半径
BATTERY_BOX_H = 16.0        # provisional: 電池ボックス高さ (包絡計算用)

# ---------------- スタンド側パラメータ (mm、設計値) ----------------
WHEEL_CLEARANCE = 10.0      # 車輪下端と設置面の隙間 (v2 から踏襲)。車輪半径
                            # 33.6 に対しタイヤの振れ・設置面の凹凸の余裕として
                            # 10 を確保し、台が高くなりすぎない値にした
SUPPORT_H = BASE_Z + WHEEL_CLEARANCE  # 板下面の受け高さ (= 40.0)
# 一体フレームの外形 (一つの剛体)
BLOCK_X_MIN = -78.0         # ブロック後端 X
BLOCK_X_MAX = 66.0          # ブロック前端 X (全長 144)
BLOCK_Y_HALF = 70.0         # ブロック半幅 (全幅 140)
BLOCK_TOP_Z = 46.0          # ブロック上面 Z (板上面 43 + 3)
BASE_SLAB_T = 6.0           # 底板厚。内部空洞の床上面は z=6
SIDE_WALL_T = 8.0           # 側壁厚 (側壁は |y| 62〜70、内面 |y|=62)
REAR_WALL_T = 7.5           # 後壁厚 (後壁は x -78〜-70.5、内面 x=-70.5)
PLATE_REAR_GAP = 0.5        # 板後端 (-70) と後壁内面 (-70.5) の隙間
PLATE_SIDE_GAP = 0.5        # 板側面とガイドリブ内面の片側隙間 (v2 から踏襲)
# 前壁 (上面が板下面の支持面になる)
FRONT_WALL_X_IN = 58.0      # 前壁内面 X
FRONT_WALL_X_OUT = 66.0     # 前壁外面 X (= BLOCK_X_MAX)
CASTER_NOTCH_HALF = 18.0    # 前壁中央のキャスター用切り欠きの Y 半幅
                            # (|y| <= 18、z 6〜40 を除去。床は底板上面 z=6)
# 前壁窓 (左右対称。モーター端子へのアクセス用)
FRONT_WIN_Y0 = 20.0
FRONT_WIN_Y1 = 42.0
FRONT_WIN_Z0 = 10.0
FRONT_WIN_Z1 = 34.0
# 後壁窓 (左右2窓 + 中央柱 幅4)
REAR_WIN_Y0 = 2.0
REAR_WIN_Y1 = 30.0
REAR_WIN_Z0 = 8.0
REAR_WIN_Z1 = 36.0
# 車輪ノッチ (両側壁の切り欠き。車輪はこの中で浮く)
WHEEL_NOTCH_X_HALF = 37.0   # ノッチの X 半幅 (x -37〜37)
WHEEL_NOTCH_Y_IN = 50.0     # ノッチ内側 |y| (|y| 50〜70、z 0〜46 を貫通除去)
# 受けレッジ (板下面を受ける張り出し)
LEDGE_F_X0 = 38.0           # 前レッジ X 範囲 38〜58
LEDGE_F_X1 = 58.0
LEDGE_R_X0 = -70.0          # 後レッジ X 範囲 -70〜-40
LEDGE_R_X1 = -40.0
LEDGE_Y_IN = 44.0           # レッジ内側 |y| (レッジは |y| 44〜62)
LEDGE_Z0 = 32.0             # レッジ下面 Z (レッジは z 32〜SUPPORT_H)
# ガイドリブ (レッジと同じ X 範囲。板の横位置を決める)
RIB_Y_IN = BASE_WIDTH / 2.0 + PLATE_SIDE_GAP  # リブ内面 |y| (= 50.15。
                            # リブは |y| 50.15〜62、z SUPPORT_H〜BLOCK_TOP_Z)

# ---------------- 印刷見積もりの仮定 ----------------
NOZZLE_D = 0.4              # ノズル径 (mm)
LAYER_H = 0.2               # 層高さ (mm)
WALL_COUNT = 3              # 壁数 (壁厚 = 0.4 * 3 = 1.2 mm)
TOP_BOTTOM_T = 0.8          # 上下面の厚さ (0.2 * 4 層)
INFILL_RATIO = 0.15         # インフィル率
PLA_DENSITY = 1.24          # g/cm3
FILAMENT_DIA = 1.75         # mm
PLA_PRICE_PER_KG = 2500     # 円/kg (仮定)
PRINT_RATE_MM3_S = 3.0      # 実効平均吐出レート (mm3/s。移動・加減速込みの仮定)
PRINTER_W = 100.0           # 印刷中の平均消費電力 (W、仮定)
POWER_PRICE_PER_KWH = 31    # 円/kWh (仮定)
ESTIMATE_MARGIN = 1.10      # スカート・パージ等の余裕率 (材料のみ)
# 造形範囲は Adventurer3 の 150 x 150 x 150 mm を前提にする
PRINT_BED_X = 150.0
PRINT_BED_Y = 150.0
PRINT_BED_Z = 150.0

# ---------------- FlashPrint 推奨設定 (Adventurer3) ----------------
NOZZLE_TEMP = 215           # ノズル温度 (℃、PLA)
BED_TEMP = 55               # ベッド温度 (℃)
PRINT_SPEED = 50            # 印刷速度の目安 (mm/s)
TRAVEL_SPEED = 80           # 移動速度の目安 (mm/s)
INFILL_PATTERN = "グリッド"  # 充填パターン (充填率・層高さ・シェル数は
                            # 上の見積もり仮定と同じ: 15% / 0.2 mm / 3)
# サポート不要 (窓・ノッチのブリッジは最大でも後壁窓の 28 mm 幅で、
# 中央柱で分割済み)。ブリム・ラフト不要 (設置範囲 144x140 に対し
# ベッド 150x150 の余白が小さく、ブリムを付けると範囲を超える。
# スカートのみ。底面が広く平らで密着は足りる)。
# 向きは底面をベッドに付ける設計どおりの姿勢。


def v(mm):
    """mm -> cm (Fusion API の内部単位)"""
    return mm / 10.0


def _box_material_mm3(sx, sy, sz):
    """直方体の印刷材料体積の概算 (壁・上下面は中実、内部はインフィル率)。

    壁厚 = NOZZLE_D * WALL_COUNT、上下面厚 = TOP_BOTTOM_T として、
    内側の空洞体積に INFILL_RATIO を掛けて足す箱殻モデル。
    """
    wall = NOZZLE_D * WALL_COUNT
    ix = max(sx - 2.0 * wall, 0.0)
    iy = max(sy - 2.0 * wall, 0.0)
    iz = max(sz - 2.0 * TOP_BOTTOM_T, 0.0)
    inner = ix * iy * iz
    return sx * sy * sz - inner + INFILL_RATIO * inner


def stand_parts():
    """ネット部品のリスト [(名前, sx, sy, sz), ...] (見積もり用)。

    粗形状 (JOIN) からカット分を差し引いた実部品として数える。
    重なり合う部分は二重に数えない。
    """
    parts = []
    # 底板 (車輪ノッチで両サイドが欠ける)
    parts.append(("底板中央", 144.0, 100.0, BASE_SLAB_T))
    for _ in range(2):
        parts.append(("底板サイド後", 41.0, 20.0, BASE_SLAB_T))
        parts.append(("底板サイド前", 29.0, 20.0, BASE_SLAB_T))
    # 側壁 (車輪ノッチで前後2つに分かれる)
    for _ in range(2):
        parts.append(("側壁後", 41.0, SIDE_WALL_T, BLOCK_TOP_Z - BASE_SLAB_T))
        parts.append(("側壁前", 29.0, SIDE_WALL_T, BLOCK_TOP_Z - BASE_SLAB_T))
    # 後壁 (窓2つで下帯・上帯・両柱・中央柱に分かれる)
    parts.append(("後壁下", REAR_WALL_T, 140.0, REAR_WIN_Z0))
    parts.append(("後壁上", REAR_WALL_T, 140.0, BLOCK_TOP_Z - REAR_WIN_Z1))
    for _ in range(2):
        parts.append(("後壁柱", REAR_WALL_T, 40.0, REAR_WIN_Z1 - REAR_WIN_Z0))
    parts.append(("後壁中央柱", REAR_WALL_T, 2.0 * REAR_WIN_Y0,
                  REAR_WIN_Z1 - REAR_WIN_Z0))
    # 前壁 (キャスターノッチと窓2つで分かれる)
    for _ in range(2):
        parts.append(("前壁", FRONT_WALL_X_OUT - FRONT_WALL_X_IN, 20.0,
                      SUPPORT_H - BASE_SLAB_T))
        parts.append(("前壁ノッチ脇", FRONT_WALL_X_OUT - FRONT_WALL_X_IN, 2.0,
                      SUPPORT_H - BASE_SLAB_T))
        parts.append(("前壁窓下", FRONT_WALL_X_OUT - FRONT_WALL_X_IN,
                      FRONT_WIN_Y1 - FRONT_WIN_Y0, FRONT_WIN_Z0 - BASE_SLAB_T))
        parts.append(("前壁窓上", FRONT_WALL_X_OUT - FRONT_WALL_X_IN,
                      FRONT_WIN_Y1 - FRONT_WIN_Y0, SUPPORT_H - FRONT_WIN_Z1))
    # 受けレッジとガイドリブ
    for _ in range(2):
        parts.append(("受けレッジ前", LEDGE_F_X1 - LEDGE_F_X0,
                      62.0 - LEDGE_Y_IN, SUPPORT_H - LEDGE_Z0))
        parts.append(("受けレッジ後", LEDGE_R_X1 - LEDGE_R_X0,
                      62.0 - LEDGE_Y_IN, SUPPORT_H - LEDGE_Z0))
        parts.append(("ガイドリブ前", LEDGE_F_X1 - LEDGE_F_X0,
                      62.0 - RIB_Y_IN, BLOCK_TOP_Z - SUPPORT_H))
        parts.append(("ガイドリブ後", LEDGE_R_X1 - LEDGE_R_X0,
                      62.0 - RIB_Y_IN, BLOCK_TOP_Z - SUPPORT_H))
    return parts


# ---------------- 検証 (adsk 非依存の純計算) ----------------
def verify_design():
    """パラメータからクリアランスと印刷見積もりを概算し照合する。

    戻り値: (レポート行のリスト, すべて合格か)
    注記 (provisional 由来の値など) は不合格扱いにせず行として残す。
    """
    lines = []
    ok = True

    def check(cond, label, detail):
        nonlocal ok
        if cond:
            lines.append("  [OK] %s: %s" % (label, detail))
        else:
            ok = False
            lines.append("  [NG] %s: %s" % (label, detail))

    plate_x_min = PLATE_X_CENTER - BASE_LENGTH / 2.0
    plate_x_max = PLATE_X_CENTER + BASE_LENGTH / 2.0
    plate_top = SUPPORT_H + BASE_T

    # --- クリアランス (支持まわり) ---
    lines.append("クリアランス (パラメータからの計算):")
    check(abs((SUPPORT_H - BASE_Z) - WHEEL_CLEARANCE) < 1e-9,
          "車輪の浮き量",
          "車輪下端と設置面の隙間 %.1f mm (支持高さ %.1f - 板下面高さ %.1f)"
          % (SUPPORT_H - BASE_Z, SUPPORT_H, BASE_Z))
    motor_bottom = SUPPORT_H - MOTOR_DROP
    check(abs((motor_bottom - BASE_SLAB_T) - 12.0) < 1e-9,
          "モーター下面の隙間",
          "モーター下端 z=%.1f、内部空洞の床 z=%.1f に対して %.1f mm "
          "(板下面から %.1f mm 下がる前提、provisional)"
          % (motor_bottom, BASE_SLAB_T, motor_bottom - BASE_SLAB_T,
             MOTOR_DROP))
    check(LEDGE_F_X0 > MOTOR_X_HALF and LEDGE_R_X1 < -MOTOR_X_HALF,
          "レッジとモーターの X 方向干渉",
          "モーター範囲 [%.0f, %.0f] に対し前レッジ前端 %.0f (隙間 %.0f)、"
          "後レッジ後端 %.0f (隙間 %.0f)"
          % (-MOTOR_X_HALF, MOTOR_X_HALF, LEDGE_F_X0,
             LEDGE_F_X0 - MOTOR_X_HALF, LEDGE_R_X1,
             -MOTOR_X_HALF - LEDGE_R_X1))
    caster_x = (CASTER_X - CASTER_R, CASTER_X + CASTER_R)
    check(caster_x[0] - FRONT_WALL_X_IN >= 5.0 - 1e-9
          and caster_x[0] - LEDGE_F_X1 >= 5.0 - 1e-9,
          "前レッジ・前壁とキャスターの X 方向干渉",
          "キャスター範囲 [%.0f, %.0f] に対しレッジ・前壁内面 %.0f "
          "(隙間 %.0f、provisional)"
          % (caster_x[0], caster_x[1], FRONT_WALL_X_IN,
             caster_x[0] - FRONT_WALL_X_IN))

    # --- 置くだけの位置決めと形状による拘束 ---
    lines.append("位置決めと拘束 (形状側の対策):")
    rear_wall_in = BLOCK_X_MIN + REAR_WALL_T
    gap_rear = plate_x_min - rear_wall_in
    gap_side = RIB_Y_IN - BASE_WIDTH / 2.0
    check(abs(gap_rear - PLATE_REAR_GAP) < 1e-9
          and abs(gap_side - PLATE_SIDE_GAP) < 1e-9,
          "位置決め隙間",
          "後方 %.1f mm (板後端 %.0f - 後壁内面 %.1f) / "
          "横 %.1f mm (リブ内面 %.2f - 板半幅 %.2f)"
          % (gap_rear, plate_x_min, rear_wall_in, gap_side, RIB_Y_IN,
             BASE_WIDTH / 2.0))
    check(abs((BLOCK_TOP_Z - plate_top) - 3.0) < 1e-9,
          "リブ・後壁と板上面の関係",
          "リブ・後壁の上面 %.0f は板上面 %.0f より %.0f mm 高い"
          % (BLOCK_TOP_Z, plate_top, BLOCK_TOP_Z - plate_top))
    check(abs(SUPPORT_H - SUPPORT_H) < 1e-9,
          "前壁上面と板下面の関係",
          "前壁上面 %.0f は支持高さ %.0f と一致し、支持面として接する "
          "(板下面に食い込まない)" % (SUPPORT_H, SUPPORT_H))
    support_min = min(LEDGE_R_X0, FRONT_WALL_X_IN)
    support_max = BLOCK_X_MAX
    check(support_min <= PLATE_X_CENTER <= support_max,
          "支持範囲と板重心の関係",
          "レッジと前壁上面による支持 X 範囲 [%.0f, %.0f] が板重心 "
          "x=%.0f (provisional) を含む"
          % (support_min, support_max, PLATE_X_CENTER))

    # --- 車輪ノッチ・キャスターノッチ ---
    lines.append("ノッチと車輪・キャスターの関係:")
    wheel_x_half = WHEEL_DIAMETER / 2.0
    wheel_y_in = TREAD / 2.0 - WHEEL_WIDTH / 2.0
    check(WHEEL_NOTCH_X_HALF > wheel_x_half
          and WHEEL_NOTCH_Y_IN < wheel_y_in,
          "車輪ノッチと車輪",
          "ノッチ X 半幅 %.0f > 車輪 X 半幅 %.2f (隙間 %.1f)、"
          "ノッチ内側 |y|=%.0f < 車輪内面 |y|=%.2f。"
          "車輪下端の隙間はノッチ貫通により机上面まで %.0f mm"
          % (WHEEL_NOTCH_X_HALF, wheel_x_half,
             WHEEL_NOTCH_X_HALF - wheel_x_half, WHEEL_NOTCH_Y_IN,
             wheel_y_in, WHEEL_CLEARANCE))
    dx = CASTER_X - BLOCK_X_MAX
    ball_bottom_front = (WHEEL_CLEARANCE + CASTER_R) \
        - math.sqrt(CASTER_R ** 2 - dx ** 2)
    check(CASTER_NOTCH_HALF > CASTER_R
          and ball_bottom_front > BASE_SLAB_T,
          "キャスターノッチとキャスター",
          "ノッチ半幅 %.0f > キャスター半径 %.0f。台の前端 x=%.0f における"
          "球下端 z=%.0f はノッチ床 z=%.0f より上 (隙間 %.0f、provisional)"
          % (CASTER_NOTCH_HALF, CASTER_R, BLOCK_X_MAX, ball_bottom_front,
             BASE_SLAB_T, ball_bottom_front - BASE_SLAB_T))

    # --- 包絡と設置範囲 ---
    env_x = max(plate_x_max, caster_x[1]) - plate_x_min
    env_y = max(TREAD + WHEEL_WIDTH, 2.0 * BLOCK_Y_HALF)
    env_z = WHEEL_CLEARANCE + BASE_Z + BASE_T + BATTERY_BOX_H
    lines.append("車両を載せた包絡 (概算): L %.0f x W %.1f x H %.0f mm"
                 " (L と H は provisional 値由来)" % (env_x, env_y, env_z))
    block_x = BLOCK_X_MAX - BLOCK_X_MIN
    block_y = 2.0 * BLOCK_Y_HALF
    lines.append("スタンド単体の設置範囲: X [%.0f, %.0f] x Y 幅 %.0f mm、"
                 "高さ %.0f mm" % (BLOCK_X_MIN, BLOCK_X_MAX, block_y,
                                    BLOCK_TOP_Z))
    check(block_x <= PRINT_BED_X and block_y <= PRINT_BED_Y
          and BLOCK_TOP_Z <= PRINT_BED_Z,
          "造形範囲への収まり",
          "設置範囲 %.0f x %.0f mm、高さ %.0f mm は Adventurer3 の"
          "造形範囲 %.0f x %.0f x %.0f mm 以内"
          % (block_x, block_y, BLOCK_TOP_Z, PRINT_BED_X, PRINT_BED_Y,
             PRINT_BED_Z))

    # --- 印刷見積もり ---
    lines.append("印刷見積もり (仮定: ノズル %.1f mm、層 %.1f mm、壁 %d、"
                 "上下面 %.1f mm、インフィル %.0f%%):"
                 % (NOZZLE_D, LAYER_H, WALL_COUNT, TOP_BOTTOM_T,
                    INFILL_RATIO * 100.0))
    mat = sum(_box_material_mm3(sx, sy, sz) for _, sx, sy, sz in stand_parts())
    mass = mat / 1000.0 * PLA_DENSITY
    fil_len = mat / (math.pi * (FILAMENT_DIA / 2.0) ** 2) / 1000.0
    hours = mat / PRINT_RATE_MM3_S / 3600.0
    mat_cost = mass * ESTIMATE_MARGIN / 1000.0 * PLA_PRICE_PER_KG
    elec_cost = PRINTER_W * hours / 1000.0 * POWER_PRICE_PER_KWH
    lines.append("  材料体積 (壁・インフィルを折り込んだ概算): %.1f cm3"
                 % (mat / 1000.0))
    lines.append("  フィラメント: 約 %.0f g / 約 %.1f m (1.75 mm、密度 %.2f g/cm3)"
                 % (mass, fil_len, PLA_DENSITY))
    lines.append("  印刷時間: 約 %.1f 時間 (実効吐出 %.1f mm3/s の仮定。1ピース分)"
                 % (hours, PRINT_RATE_MM3_S))
    lines.append("  概算コスト: 材料 約 %.0f 円 (余裕率 %.0f%% 込み、PLA %d 円/kg の仮定)"
                 " + 電気 約 %.0f 円 = 約 %.0f 円"
                 % (mat_cost, (ESTIMATE_MARGIN - 1.0) * 100.0, PLA_PRICE_PER_KG,
                    elec_cost, mat_cost + elec_cost))
    lines.append("  スタンド質量 (概算): 約 %.0f g" % mass)
    lines.append("  FlashPrint 推奨設定: PLA、ノズル %d℃ / ベッド %d℃、"
                 "層 %.1f mm、シェル %d、充填 %.0f%%・%s、印刷 %d mm/s・"
                 "移動 %d mm/s 目安、サポート・ブリム・ラフト不要 "
                 "(スカートのみ)、底面をベッドに付ける姿勢"
                 % (NOZZLE_TEMP, BED_TEMP, LAYER_H, WALL_COUNT,
                    INFILL_RATIO * 100.0, INFILL_PATTERN, PRINT_SPEED,
                    TRAVEL_SPEED))
    if abs(WHEEL_DIAMETER - 67.183) > 1e-9 or abs(TREAD - 128.73) > 1e-9 \
            or abs(BASE_WIDTH - 99.30) > 1e-9:
        ok = False
        lines.append("  [NG] 実測パラメータが実測記録と不一致")
    else:
        lines.append("  [OK] 実測パラメータ (車輪径・車輪間距離・ベース板幅) は"
                     "実測記録と一致")
    lines.append("  [注記] BASE_Z・板厚・モーター/キャスター配置は provisional。"
                 "MN1 セッションの実測後にパラメータを差し替えること")
    return lines, ok


# ---------------- Fusion 部品生成 ----------------
def new_component(design, name):
    root = design.rootComponent
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    comp = occ.component
    comp.name = name
    return comp


def _finish_extrude(comp, sketch, dist_mm, operation, start_mm=0.0, symmetric=False):
    extrudes = comp.features.extrudeFeatures
    prof = sketch.profiles.item(0)
    ein = extrudes.createInput(prof, operation)
    if start_mm != 0.0:
        ein.startExtent = adsk.fusion.OffsetStartDefinition.create(
            adsk.core.ValueInput.createByReal(v(start_mm)))
    ein.setDistanceExtent(symmetric, adsk.core.ValueInput.createByReal(v(dist_mm)))
    return extrudes.add(ein)


def add_box(comp, cx, cy, cz, sx, sy, sz, operation=None):
    """中心 (cx,cy) ・底面 z=cz の直方体を XY スケッチ+押し出しで作る"""
    if operation is None:
        operation = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.sketchCurves.sketchLines.addTwoPointRectangle(
        adsk.core.Point3D.create(v(cx - sx / 2.0), v(cy - sy / 2.0), 0),
        adsk.core.Point3D.create(v(cx + sx / 2.0), v(cy + sy / 2.0), 0))
    return _finish_extrude(comp, sk, sz, operation, start_mm=cz)


def add_cut_box(comp, cx, cy, cz, sx, sy, sz):
    """中心 (cx,cy) ・底面 z=cz の直方体を押し出しカットで除去する"""
    return add_box(comp, cx, cy, cz, sx, sy, sz,
                   adsk.fusion.FeatureOperations.CutFeatureOperation)


JOIN = adsk.fusion.FeatureOperations.JoinFeatureOperation
NEW = adsk.fusion.FeatureOperations.NewBodyFeatureOperation


def rigid_stand(comp):
    """一体フレーム全体 (粗形状を JOIN で組み、カットで開口を開ける)。

    粗形状: 底板、側壁 x2、後壁、前壁、受けレッジ x4、ガイドリブ x4。
    カット: 車輪ノッチ x2、キャスターノッチ、前壁窓 x2、後壁窓 x2。
    """
    block_cx = (BLOCK_X_MIN + BLOCK_X_MAX) / 2.0
    block_sx = BLOCK_X_MAX - BLOCK_X_MIN
    wall_cy = BLOCK_Y_HALF - SIDE_WALL_T / 2.0
    ledge_cy = (LEDGE_Y_IN + (BLOCK_Y_HALF - SIDE_WALL_T)) / 2.0
    ledge_sy = (BLOCK_Y_HALF - SIDE_WALL_T) - LEDGE_Y_IN
    rib_cy = (RIB_Y_IN + (BLOCK_Y_HALF - SIDE_WALL_T)) / 2.0
    rib_sy = (BLOCK_Y_HALF - SIDE_WALL_T) - RIB_Y_IN
    front_cx = (FRONT_WALL_X_IN + FRONT_WALL_X_OUT) / 2.0
    rear_cx = BLOCK_X_MIN + REAR_WALL_T / 2.0
    ledge_f_cx = (LEDGE_F_X0 + LEDGE_F_X1) / 2.0
    ledge_r_cx = (LEDGE_R_X0 + LEDGE_R_X1) / 2.0

    # 1. 底板 (最初の1個だけ新規ボディ)
    add_box(comp, block_cx, 0, 0.0, block_sx, 2.0 * BLOCK_Y_HALF,
            BASE_SLAB_T)
    # 2. 側壁 x2
    for sy in (1, -1):
        add_box(comp, block_cx, sy * wall_cy, BASE_SLAB_T, block_sx,
                SIDE_WALL_T, BLOCK_TOP_Z - BASE_SLAB_T, JOIN)
    # 3. 後壁
    add_box(comp, rear_cx, 0, 0.0, REAR_WALL_T, 2.0 * BLOCK_Y_HALF,
            BLOCK_TOP_Z, JOIN)
    # 4. 前壁 (上面 z=SUPPORT_H が板下面の支持面)
    add_box(comp, front_cx, 0, BASE_SLAB_T,
            FRONT_WALL_X_OUT - FRONT_WALL_X_IN,
            2.0 * (BLOCK_Y_HALF - SIDE_WALL_T), SUPPORT_H - BASE_SLAB_T,
            JOIN)
    # 5. 受けレッジ x4
    for sy in (1, -1):
        add_box(comp, ledge_f_cx, sy * ledge_cy, LEDGE_Z0,
                LEDGE_F_X1 - LEDGE_F_X0, ledge_sy, SUPPORT_H - LEDGE_Z0,
                JOIN)
        add_box(comp, ledge_r_cx, sy * ledge_cy, LEDGE_Z0,
                LEDGE_R_X1 - LEDGE_R_X0, ledge_sy, SUPPORT_H - LEDGE_Z0,
                JOIN)
    # 6. ガイドリブ x4
    for sy in (1, -1):
        add_box(comp, ledge_f_cx, sy * rib_cy, SUPPORT_H,
                LEDGE_F_X1 - LEDGE_F_X0, rib_sy, BLOCK_TOP_Z - SUPPORT_H,
                JOIN)
        add_box(comp, ledge_r_cx, sy * rib_cy, SUPPORT_H,
                LEDGE_R_X1 - LEDGE_R_X0, rib_sy, BLOCK_TOP_Z - SUPPORT_H,
                JOIN)

    # カット: 車輪ノッチ x2 (側壁・底板を貫通)
    notch_cy = (WHEEL_NOTCH_Y_IN + BLOCK_Y_HALF) / 2.0
    for sy in (1, -1):
        add_cut_box(comp, 0, sy * notch_cy, 0.0, 2.0 * WHEEL_NOTCH_X_HALF,
                    BLOCK_Y_HALF - WHEEL_NOTCH_Y_IN, BLOCK_TOP_Z)
    # カット: キャスターノッチ (前壁中央)
    add_cut_box(comp, front_cx, 0, BASE_SLAB_T,
                FRONT_WALL_X_OUT - FRONT_WALL_X_IN,
                2.0 * CASTER_NOTCH_HALF, SUPPORT_H - BASE_SLAB_T)
    # カット: 前壁窓 x2
    win_f_cy = (FRONT_WIN_Y0 + FRONT_WIN_Y1) / 2.0
    for sy in (1, -1):
        add_cut_box(comp, front_cx, sy * win_f_cy, FRONT_WIN_Z0,
                    FRONT_WALL_X_OUT - FRONT_WALL_X_IN,
                    FRONT_WIN_Y1 - FRONT_WIN_Y0, FRONT_WIN_Z1 - FRONT_WIN_Z0)
    # カット: 後壁窓 x2 (中央柱 幅 2*REAR_WIN_Y0 が残る)
    win_r_cy = (REAR_WIN_Y0 + REAR_WIN_Y1) / 2.0
    for sy in (1, -1):
        add_cut_box(comp, rear_cx, sy * win_r_cy, REAR_WIN_Z0, REAR_WALL_T,
                    REAR_WIN_Y1 - REAR_WIN_Y0, REAR_WIN_Z1 - REAR_WIN_Z0)


def run(context):
    app = adsk.core.Application.get()
    ui = app.userInterface
    try:
        design = adsk.fusion.Design.cast(app.activeProduct)
        if not design:
            design = adsk.fusion.Design.cast(app.documents.add(
                adsk.core.DocumentTypes.FusionDesignDocumentType).products.item(0))
        design.designType = adsk.fusion.DesignTypes.ParametricDesignType

        stand = new_component(design, "01_rigid_stand")
        rigid_stand(stand)

        out_dir = os.path.join(os.path.expanduser("~"), "Documents",
                               "Fusion 360", "BenchStand")
        os.makedirs(out_dir, exist_ok=True)
        mgr = design.exportManager
        step_opts = mgr.createSTEPExportOptions(
            os.path.join(out_dir, "BenchStand.step"), design.rootComponent)
        mgr.execute(step_opts)
        stl_opts = mgr.createSTLExportOptions(
            design.rootComponent, os.path.join(out_dir, "BenchStand.stl"))
        stl_opts.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementMedium
        mgr.execute(stl_opts)

        lines, ok = verify_design()
        report = "BenchStand verification (%s)\n" % ("PASS" if ok else "CHECK")
        report += "\n".join(lines)
        report += "\nExported STEP/STL to: " + out_dir
        print(report)
        ui.messageBox(report)
    except Exception:
        ui.messageBox("Failed:\n" + traceback.format_exc())
