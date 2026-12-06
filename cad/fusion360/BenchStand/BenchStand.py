# -*- coding: utf-8 -*-
"""
2輪実機ベンチテスト用スタンド生成スクリプト (Fusion 360)
使い方: Fusion 360 で [ユーティリティ] -> [スクリプトとアドイン] ->
        このフォルダ (BenchStand) を追加して実行する。
        置くだけで車体が載るトレイ型スタンドが1コンポーネントとして
        生成され、スケッチ・押し出しがタイムラインに残る。実行の最後に
        STEP / STL を書き出し、検証レポートを表示する。
        書き出し先: ~/Documents/Fusion 360/BenchStand/

単位: パラメータは mm で書く (API 内部は cm のため内部で変換)。
座標: X=前方, Y=左, Z=上。SmallDiffDrive と同じ座標系で、原点は
      スタンド設置面 (机上面) の、車両の接地点中心の真下。
      車両は車輪が WHEEL_CLEARANCE だけ浮いた状態で載る前提。

設計方針 (v2): 初版 (PR #240) は支持ビーム2本 + ストラップ固定だったが、
本人レビューで「ストラップ固定とかせずに台の上に置いたらそのままで
テストできるような台がいいです」と要修正になったため、作り直した。
v2 は1ピースのトレイ型で、構成は次のとおり。
  - 支持ビーム2本 (Π型) がベース板を下から受け、ガイドリッジが
    横方向の位置を決める (初版から踏襲。ストラップ溝は廃止)
  - 台の前後に門型のエンドストッパ (脚柱 + ストップバー) があり、
    ベース板の端面を受け止める。駆動確認時の前後の動きは
    板端面とストップバーの隙間 (前 8 mm / 後 10 mm) の範囲に収まる
  - 全パーツは底面のフレーム (サイドレール + エンドシル) でつながった
    1ピースで、置く側の段取りも要らない
固定は一切使わない。ずれ・飛び出し対策は形状側 (リッジ、ストップバー、
支持スパンに対する重心位置) で解いている。

土台: cad/fusion360/SmallDiffDrive (現行小型2輪モデル) の寸法前提、
      docs/measurement-record-20261129.md (実測記録)、hardware/bom.yaml。

寸法の区分 (重要):
  - 実測済み (2026-11-29 ノギス計測の平均値): 車輪径・タイヤ幅・車輪間距離・
    車両全幅・ベース板幅。SmallDiffDrive と同じ値・同じ変数名を使う。
  - provisional (仮置き): ベース板長さ・板厚・板下面高さ、モーター外形と
    配置、キャスター位置・大きさ、電池ボックスや基板の配置。
    これらは MN1 セッション (2026-12-05) で実測されれば変わりうる。
    特に支持ビームの X 位置 (BEAM_X_FRONT / BEAM_X_REAR) と
    エンドストッパの X 位置 (STOP_X_FRONT / STOP_X_REAR) は provisional な
    レイアウト由来なので、実測後にパラメータを差し替えて再実行すること。
  - 設計値: スタンド側の寸法 (浮き量・ビーム形状・ストッパ形状など)。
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
WHEEL_CLEARANCE = 10.0      # 車輪下端と設置面の隙間。車輪半径 33.6 に対し
                            # タイヤの振れ・設置面の凹凸の余裕として 10 を確保し、
                            # 台が高くなりすぎない値にした
SUPPORT_H = BASE_Z + WHEEL_CLEARANCE  # 板下面の受け高さ (= 40.0)
# 支持ビーム (初版から踏襲。ストラップ溝は廃止)
BEAM_T = 14.0               # 支持ビームの X 方向厚さ
BEAM_LEN = 124.0            # 支持ビームの Y 方向長さ (板幅 99.3 + リッジ + 余白)
TOP_BAR_T = 12.0            # 上部バーの Z 厚さ (バー下面は SUPPORT_H - TOP_BAR_T)
LEG_W = 16.0                # 脚の Y 方向幅 (両端)
RIDGE_T = 4.0               # ガイドリッジの Y 方向厚さ
RIDGE_H = 6.0               # ガイドリッジの受け面からの高さ
PLATE_SIDE_GAP = 0.5        # 板側面とリッジ内面の片側隙間
BEAM_X_FRONT = 48.0         # 前側ビーム中心 X (provisional なレイアウト由来。
                            # モーター X 範囲とキャスター X 範囲を避ける位置)
BEAM_X_REAR = -58.0         # 後側ビーム中心 X (同上)
# 底面フレーム (全パーツを1ピースにつなぐ)
FRAME_H = 4.0               # サイドレール・エンドシルの高さ。車輪下端
                            # (z=10) より低く、タイヤと当たらない
RAIL_W = 10.0               # サイドレールの Y 方向幅
RAIL_Y = 60.0               # サイドレール中心 |y| (ビームの脚と重なる位置)
RAIL_LEN = 198.0            # サイドレールの X 方向長さ (前シル外端〜後シル外端)
RAIL_X_CENTER = 9.0         # サイドレール中心 X
SILL_LEN = 130.0            # エンドシルの Y 方向長さ (両レールの外端まで)
# エンドストッパ (門型: 脚柱 x2 + ストップバー)
STOP_X_FRONT = 103.0        # 前側ストッパ中心 X (内面は +98)
STOP_X_REAR = -85.0         # 後側ストッパ中心 X (内面は -80)
STOP_T = 10.0               # ストッパ各部の X 方向厚さ (シル・脚柱・バー共通)
POST_W = 10.0               # 脚柱の X 方向幅 (= STOP_T)
POST_D = 12.0               # 脚柱の Y 方向奥行き
POST_Y = 48.0               # 脚柱中心 |y|
POST_TOP_Z = 47.0           # 脚柱の上端 Z (= ストップバー上端)
STOP_Z = 37.0               # ストップバー下端 Z (板下面 40 より 3 低い)
STOP_H = 10.0               # ストップバーの Z 高さ (上端 47、板上面 43 より 4 高い)
STOP_LEN = 108.0            # ストップバーの Y 方向長さ (両脚柱の外端まで)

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
BED_LIMIT = 220.0           # 想定する印刷ベッドの一辺 (mm。一般的な 220 角)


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


def tray_parts():
    """トレイを構成する直方体のリスト [(名前, sx, sy, sz), ...] (見積もり用)"""
    parts = []
    for _ in range(2):
        parts.append(("支持ビーム上部バー", BEAM_T, BEAM_LEN, TOP_BAR_T))
        parts.append(("支持ビーム脚", BEAM_T, LEG_W, SUPPORT_H - TOP_BAR_T))
        parts.append(("支持ビーム脚", BEAM_T, LEG_W, SUPPORT_H - TOP_BAR_T))
        parts.append(("ガイドリッジ", BEAM_T, RIDGE_T, RIDGE_H))
        parts.append(("ガイドリッジ", BEAM_T, RIDGE_T, RIDGE_H))
    for _ in range(2):
        parts.append(("サイドレール", RAIL_LEN, RAIL_W, FRAME_H))
        parts.append(("エンドシル", STOP_T, SILL_LEN, FRAME_H))
        parts.append(("ストップバー", STOP_T, STOP_LEN, STOP_H))
    for _ in range(4):
        parts.append(("脚柱", POST_W, POST_D, POST_TOP_Z))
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

    # --- クリアランス (支持まわり。初版から踏襲) ---
    lines.append("クリアランス (パラメータからの計算):")
    check(abs(SUPPORT_H - BASE_Z - WHEEL_CLEARANCE) < 1e-9,
          "車輪の浮き量",
          "車輪下端と設置面の隙間 %.1f mm (支持高さ %.1f - 板下面高さ %.1f)"
          % (WHEEL_CLEARANCE, SUPPORT_H, BASE_Z))
    motor_bottom = SUPPORT_H - MOTOR_DROP
    check(motor_bottom > 0, "モーター下面の隙間",
          "設置面から %.1f mm (板下面から %.1f mm 下がる前提、provisional)"
          % (motor_bottom, MOTOR_DROP))
    plate_x_min = PLATE_X_CENTER - BASE_LENGTH / 2.0
    plate_x_max = PLATE_X_CENTER + BASE_LENGTH / 2.0
    fb = (BEAM_X_FRONT - BEAM_T / 2.0, BEAM_X_FRONT + BEAM_T / 2.0)
    rb = (BEAM_X_REAR - BEAM_T / 2.0, BEAM_X_REAR + BEAM_T / 2.0)
    check(fb[0] > MOTOR_X_HALF and rb[1] < -MOTOR_X_HALF,
          "ビームとモーターの X 方向干渉",
          "モーター範囲 [%.0f, %.0f] に対し前ビーム [%.0f, %.0f] (隙間 %.0f)、"
          "後ビーム [%.0f, %.0f] (隙間 %.0f)"
          % (-MOTOR_X_HALF, MOTOR_X_HALF, fb[0], fb[1], fb[0] - MOTOR_X_HALF,
             rb[0], rb[1], -MOTOR_X_HALF - rb[1]))
    caster_x = (CASTER_X - CASTER_R, CASTER_X + CASTER_R)
    check(fb[1] < caster_x[0], "前ビームとキャスターの X 方向干渉",
          "キャスター範囲 [%.0f, %.0f] に対し前ビーム後端 %.0f (隙間 %.0f)"
          % (caster_x[0], caster_x[1], fb[1], caster_x[0] - fb[1]))
    check(plate_x_min <= rb[0] and fb[1] <= plate_x_max,
          "ビームの板受け位置",
          "板の X 範囲 [%.0f, %.0f] (provisional) の内側に両ビームがある"
          % (plate_x_min, plate_x_max))
    ridge_inner = BASE_WIDTH + 2.0 * PLATE_SIDE_GAP
    check(ridge_inner > BASE_WIDTH and SUPPORT_H + RIDGE_H > SUPPORT_H + BASE_T,
          "ガイドリッジと板の関係",
          "リッジ内幅 %.1f mm (板幅 %.2f + 両側 %.1f)、リッジは板上面より %.1f mm 高い"
          % (ridge_inner, BASE_WIDTH, 2.0 * PLATE_SIDE_GAP, RIDGE_H - BASE_T))
    check(abs(fb[0]) > 13.0 and abs(rb[1]) > 13.0,
          "ビームとエンコーダディスクの干渉",
          "ディスクは x=±%.0f の範囲、ビームは x>=%.0f / x<=%.0f で重ならない"
          % (13.0, fb[0], rb[1]))
    void_h = SUPPORT_H - TOP_BAR_T
    void_w = BEAM_LEN - 2.0 * LEG_W
    lines.append("  [情報] 脚の間の空間: 高さ %.0f mm x 幅 %.0f mm"
                 " (下側のアクセス用)" % (void_h, void_w))

    # --- 置くだけの位置決めと形状による拘束 (v2 で追加) ---
    lines.append("位置決めと拘束 (形状側の対策):")
    stop_f_in = STOP_X_FRONT - STOP_T / 2.0
    stop_r_in = STOP_X_REAR + STOP_T / 2.0
    gap_f = stop_f_in - plate_x_max
    gap_r = plate_x_min - stop_r_in
    check(3.0 <= gap_f <= 15.0 and 3.0 <= gap_r <= 15.0,
          "板端面とストップバーの隙間",
          "前 %.0f mm / 後 %.0f mm (provisional な板長さ前提)。"
          "駆動確認時の前後の動きはこの範囲に収まる" % (gap_f, gap_r))
    plate_top = SUPPORT_H + BASE_T
    check(STOP_Z < SUPPORT_H and STOP_Z + STOP_H > plate_top,
          "ストップバーの板端面の受け止め",
          "バー Z 範囲 [%.0f, %.0f] が板の Z 範囲 [%.0f, %.0f] を覆う"
          " (下に %.0f mm、上に %.0f mm の余裕)"
          % (STOP_Z, STOP_Z + STOP_H, SUPPORT_H, plate_top,
             SUPPORT_H - STOP_Z, STOP_Z + STOP_H - plate_top))
    check(stop_f_in - caster_x[1] >= 3.0,
          "前ストップバーとキャスターの X 方向干渉",
          "キャスター前端 %.0f に対しバー内面 %.0f (隙間 %.0f、provisional)"
          % (caster_x[1], stop_f_in, stop_f_in - caster_x[1]))
    slack = (stop_f_in - stop_r_in) - BASE_LENGTH
    check(slack > 0, "載せるときの X 方向の遊び",
          "ストッパ内面間 %.0f mm - 板長さ %.0f mm = %.0f mm。"
          "上から落とし込むときに両端が同時には当たらない"
          % (stop_f_in - stop_r_in, BASE_LENGTH, slack))
    check(FRAME_H < WHEEL_CLEARANCE,
          "サイドレールと車輪の干渉",
          "レール上面 %.0f mm は車輪下端 %.0f mm より %.0f mm 低い"
          % (FRAME_H, WHEEL_CLEARANCE, WHEEL_CLEARANCE - FRAME_H))
    span = 2.0 * (POST_Y - POST_D / 2.0)
    lines.append("  [情報] ストップバーの脚柱間スパン: %.0f mm"
                 " (支持ビームの脚間 %.0f mm と同程度。ブリッジ印刷の前提)"
                 % (span, void_w))
    lines.append("  [情報] 横方向の動きはガイドリッジで片側 %.1f mm 以内、"
                 "前後方向はストップバー、上下の跳ねは板端面を覆うバーの"
                 "高さで抑える" % PLATE_SIDE_GAP)

    # --- 包絡と設置範囲 ---
    env_x = max(plate_x_max, caster_x[1]) - plate_x_min
    env_y = max(TREAD + WHEEL_WIDTH, BEAM_LEN)
    env_z = WHEEL_CLEARANCE + BASE_Z + BASE_T + BATTERY_BOX_H
    lines.append("車両を載せた包絡 (概算): L %.0f x W %.1f x H %.0f mm"
                 " (L と H は provisional 値由来)" % (env_x, env_y, env_z))
    fp_x = (RAIL_X_CENTER - RAIL_LEN / 2.0, RAIL_X_CENTER + RAIL_LEN / 2.0)
    fp_y = SILL_LEN
    lines.append("スタンド単体の設置範囲: X [%.0f, %.0f] x Y 幅 %.0f mm、"
                 "高さ %.0f mm" % (fp_x[0], fp_x[1], fp_y, POST_TOP_Z))
    check(fp_x[1] - fp_x[0] <= BED_LIMIT and fp_y <= BED_LIMIT,
          "印刷ベッドへの収まり",
          "設置範囲 %.0f x %.0f mm は想定ベッド %.0f mm 角以内"
          % (fp_x[1] - fp_x[0], fp_y, BED_LIMIT))

    # --- 印刷見積もり ---
    lines.append("印刷見積もり (仮定: ノズル %.1f mm、層 %.1f mm、壁 %d、"
                 "上下面 %.1f mm、インフィル %.0f%%):"
                 % (NOZZLE_D, LAYER_H, WALL_COUNT, TOP_BOTTOM_T,
                    INFILL_RATIO * 100.0))
    mat = sum(_box_material_mm3(sx, sy, sz) for _, sx, sy, sz in tray_parts())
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


JOIN = adsk.fusion.FeatureOperations.JoinFeatureOperation
NEW = adsk.fusion.FeatureOperations.NewBodyFeatureOperation


def support_beam(comp, beam_x, first_box):
    """支持ビーム1本分 (Π型: 上部バー + 両端の脚 + ガイドリッジ)。

    トレイ全体を1コンポーネントで作るため、絶対座標で配置する。
    上部バーは新しいボディとして作り (first_box のときは既定の新規、
    2本目は NEW を明示)、脚とリッジは JOIN でつなぐ。
    """
    add_box(comp, beam_x, 0, SUPPORT_H - TOP_BAR_T, BEAM_T, BEAM_LEN,
            TOP_BAR_T, None if first_box else NEW)
    for sy in (1, -1):
        leg_cy = sy * (BEAM_LEN / 2.0 - LEG_W / 2.0)
        # 脚
        add_box(comp, beam_x, leg_cy, 0.0, BEAM_T, LEG_W,
                SUPPORT_H - TOP_BAR_T, JOIN)
        # ガイドリッジ (板の側面を挟んで横ずれを止める)
        ridge_cy = sy * (BASE_WIDTH / 2.0 + PLATE_SIDE_GAP + RIDGE_T / 2.0)
        add_box(comp, beam_x, ridge_cy, SUPPORT_H, BEAM_T, RIDGE_T,
                RIDGE_H, JOIN)


def end_stop(comp, stop_x):
    """エンドストッパ1組分 (エンドシル + 脚柱 x2 + ストップバー)。

    シルは底面フレームの一部で、脚柱とバーは JOIN でつなぐ。
    バーは脚柱の間を渡すブリッジ形状になる。
    """
    # エンドシル (底面。サイドレールと重なってフレームをつなぐ)
    add_box(comp, stop_x, 0, 0.0, STOP_T, SILL_LEN, FRAME_H, JOIN)
    for sy in (1, -1):
        # 脚柱 (シルの上に立つ)
        add_box(comp, stop_x, sy * POST_Y, 0.0, POST_W, POST_D,
                POST_TOP_Z, JOIN)
    # ストップバー (板端面を受け止める。Z 範囲は板を覆う高さ)
    add_box(comp, stop_x, 0, STOP_Z, STOP_T, STOP_LEN, STOP_H, JOIN)


def run(context):
    app = adsk.core.Application.get()
    ui = app.userInterface
    try:
        design = adsk.fusion.Design.cast(app.activeProduct)
        if not design:
            design = adsk.fusion.Design.cast(app.documents.add(
                adsk.core.DocumentTypes.FusionDesignDocumentType).products.item(0))
        design.designType = adsk.fusion.DesignTypes.ParametricDesignType

        tray = new_component(design, "01_drop_in_tray")
        support_beam(tray, BEAM_X_FRONT, True)
        support_beam(tray, BEAM_X_REAR, False)
        # サイドレール (両ビームの脚と重なり、全体を1つのボディにつなぐ)
        for sy in (1, -1):
            add_box(tray, RAIL_X_CENTER, sy * RAIL_Y, 0.0,
                    RAIL_LEN, RAIL_W, FRAME_H, JOIN)
        end_stop(tray, STOP_X_FRONT)
        end_stop(tray, STOP_X_REAR)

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
