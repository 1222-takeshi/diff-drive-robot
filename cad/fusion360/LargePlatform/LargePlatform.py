# -*- coding: utf-8 -*-
"""
4輪大型プラットフォーム (P5) 車体生成スクリプト (Fusion 360)
使い方: Fusion 360 で [ユーティリティ] -> [スクリプトとアドイン] ->
        このフォルダ (LargePlatform) を追加して実行する。
        各部品がコンポーネントとして生成され、スケッチ・押し出しが
        タイムラインに残る。実行の最後に STEP / STL を書き出し、
        検証レポート (外形寸法・質量概算・前提との照合) を表示する。
        書き出し先: ~/Documents/Fusion 360/LargePlatform/

単位: パラメータは mm で書く (API 内部は cm のため内部で変換)。
座標: X=前方, Y=左, Z=上。原点は接地点中心 (4輪の接地パッチ重心の真下)。

設計の出発点: docs/large-platform-concept.md (Issue #232)。
推奨構成 A (4輪スキッドステア、4モーター差動) の設計たたき台であり、
仕様を確定するものではない。数値の区分はコンセプトメモと同じ:
  - 確認済み: 在庫台帳・引き継ぎ・実測で裏付けがあるもの
  - 仮定: 本スクリプトで仮置きした設計点。実物確認・実測で置き換える

sim 個体プロファイル (robots-unity-sim の profiles) との対応:
  WHEEL_DIAMETER  <-> vehicle.wheel_diameter_m        (= 0.120)
  TREAD           <-> vehicle.wheel_separation_m      (= 0.400)
  WHEELBASE       <-> vehicle.wheelbase_m (拡張項目。2輪プロファイルには無い)
  SONAR_TILT_DEG  <-> sonar.mount.tilt_deg            (= 7.0)
  SONAR_YAW_DEG   <-> sonar.mount.yaw_deg             (= 45.0)
  SONAR_FORWARD   <-> sonar.mount.forward_m (前方ソナーの前方オフセット)
  SONAR_SIDE_Y    <-> sonar.mount.side_m (側方ソナーの横オフセット相当)
  SONAR_HEIGHT    <-> ソナー中心高さ。小型側プロファイルの sonar.mount.up_m は
                      base_link 基準 (0.10) だが、大型版では Sim Cam で確定した
                      「床面から約 0.13 m」を設計値として直接持つ (README 参照)
  PC_SPACE_*      <-> 搭載PCマウント領域 (メモ第6節の要件と対応)

製作方針: ブラケット類は 3D プリント、板材はアルミ板の切り出し/安価な
外注を想定し、新規購入は最小限にする (本人の製作方針)。
"""
import math
import os
import traceback

import adsk.core
import adsk.fusion

# ---------------- パラメータ (mm, deg) ----------------
# 車輪・台車幾何
WHEEL_DIAMETER = 120.0    # 仮定: メモの新規車輪 100〜125 mm 級からの設計点
WHEEL_WIDTH = 32.0        # 仮定
TIRE_INNER_R = 42.0       # タイヤ内径側 (リム外径) の概算。質量計算用
WHEELBASE = 330.0         # 仮定: 前後車軸間距離
TREAD = 400.0             # 仮定: 左右車輪中心間距離 (車体幅 500 mm 以下から)

# シャーシ (アルミ板想定)
DECK_LENGTH = 380.0       # 仮定
DECK_WIDTH = 340.0        # 仮定
LOWER_DECK_T = 4.0        # 下段デッキ板厚
LOWER_DECK_Z = 80.0       # 下段デッキ下面の高さ (モーター上端 78.5 の上)
UPPER_DECK_T = 3.0        # 上段 (荷物) デッキ板厚
UPPER_DECK_Z = 205.0      # 上段デッキ下面の高さ
POST_SIZE = 20.0          # 支柱は 2020 アルミフレーム想定
CARGO_RIM_H = 30.0        # 荷物デッキの縁の高さ

# モーター (HW-0014 エンコーダ付きギアモーター 12V と同クラスを想定)
MOTOR_BODY_DIA = 37.0     # 仮定: 台帳に詳細仕様の記載なし
MOTOR_BODY_LEN = 75.0     # 仮定: ギアボックス+エンコーダ込み
MOTOR_MASS_G = 300.0      # 仮定: 1個あたり (ブラケット込み)
MOTOR_TOP_Z = 60.0 + MOTOR_BODY_DIA / 2.0   # 車軸高さ = 車輪半径 60

# バッテリー (2S Li-ion 流用前提。HW-0001/HW-0002 クラス)
BATTERY_L = 150.0         # 仮定
BATTERY_W = 55.0          # 仮定
BATTERY_H = 30.0          # 仮定
BATTERY_MASS_G = 350.0    # 仮定

# モータードライバ (L298N モジュール流用。HW-0023/HW-0085)
DRIVER_L = 43.0           # 公称級 (未実測)
DRIVER_W = 43.0
DRIVER_H = 32.0           # ヒートシンク込みの概算
DRIVER_MASS_G = 90.0      # 仮定

# 制御基板
PICO_L = 51.0             # 公称
PICO_W = 21.0
PCA9685_L = 62.0          # 公称級 (HW-0090)
PCA9685_W = 25.0
IMU_W = 21.0              # MPU-6050 モジュール (HW-0079) 公称級
IMU_L = 16.0

# 超音波 (HC-SR04 流用。HW-0083) — Sim Cam で確定した取り付け条件
SONAR_HEIGHT = 130.0      # 確定条件: 床面から約 0.13 m
SONAR_TILT_DEG = 7.0      # 確定条件: 上向き約 7 度
SONAR_YAW_DEG = 45.0      # 確定条件: 側方2本は ±45 度
SONAR_FORWARD = 198.0     # 前方ブラケット前面の x (デッキ前端 190 の前方)
SONAR_SIDE_Y = 140.0      # 側方ソナーの横位置 (ブラケット隅の 45 度面)
SONAR_BOARD_W = 45.0      # HC-SR04 基板 公称
SONAR_BOARD_H = 20.0
SONAR_TRANSDUCER_R = 8.0  # 送受波器 半径 公称
BRACKET_Z0 = 105.0        # 前方ブラケットの下端
BRACKET_Z1 = 155.0        # 前方ブラケットの上端 (中心 130 を挟む)

# カメラ パンチルト (MG946R 流用 HW-0095 + PCA9685 HW-0090、Pi Camera HW-0084/0093)
SERVO_L = 40.7            # MG946R 本体 公称 (色分けアーム前例の値)
SERVO_W = 19.7
SERVO_H = 42.9
CAMERA_W = 25.0           # Pi Camera 基板 公称
CAMERA_H = 24.0

# 搭載PCマウント領域 (メモ第6節の要件に対応するパラメータ)
PC_SPACE_L = 170.0        # 設計仮定: マウント領域 長さ
PC_SPACE_W = 120.0        # 設計仮定: マウント領域 幅
PC_SPACE_H = 45.0         # 設計仮定: マウント領域 高さ (基板+放熱の空間)
PC_PLACEHOLDER_L = 110.0  # 標準クラス想定の置き台寸法 (Orin Nano 級ボード)
PC_PLACEHOLDER_W = 90.0
PC_PLACEHOLDER_H = 40.0
PC_MASS_G = 600.0         # 設計仮定: 標準クラスの質量 (上限目安は 1.0 kg)

# 材料密度 (g/cm3) と部品質量の仮定
DENSITY_AL = 2.70
DENSITY_PETG = 1.24
DENSITY_RUBBER = 1.10
ELECTRONICS_MASS_G = 150.0   # 仮定: Pico+PCA9685+IMU+配線
SONAR_MASS_G = 25.0          # 仮定: HC-SR04 1個
PANTILT_MASS_G = 125.0       # 仮定: サーボ+ブラケット+カメラ
MISC_MASS_G = 200.0          # 仮定: ねじ・配線・小物

# 前提 (コンセプトメモ第1節)
LIMIT_WIDTH_MM = 500.0       # 車体幅の目安
LIMIT_WEIGHT_KG = 10.0       # 車体重量の目安
STEP_TARGET_MM = 20.0        # 乗り越え対象の段差 (敷居級)


def v(mm):
    """mm -> cm (Fusion API の内部単位)"""
    return mm / 10.0


# ---------------- 検証 (adsk 非依存の純計算) ----------------
def verify_design():
    """パラメータから外形寸法・体積・質量を概算し、前提と照合する。

    Fusion 内でも単体 (check_design.py) でも同じ関数を使う。
    戻り値: (レポート行のリスト, すべて合格か)
    """
    lines = []
    ok = True

    def check(name, value, limit, unit, mode="max"):
        nonlocal ok
        passed = value <= limit if mode == "max" else value >= limit
        if not passed:
            ok = False
        lines.append("  [%s] %s: %.1f %s (目安 %s %.1f %s)" % (
            "OK" if passed else "NG", name, value, unit,
            "<=" if mode == "max" else ">=", limit, unit))

    wheel_r = WHEEL_DIAMETER / 2.0
    axle_z = wheel_r
    # 外形寸法
    env_x = max(DECK_LENGTH, WHEELBASE + WHEEL_DIAMETER,
                SONAR_FORWARD + 2 * SONAR_TRANSDUCER_R + 4.0)
    env_y = TREAD + WHEEL_WIDTH
    env_z = UPPER_DECK_Z + UPPER_DECK_T + 70.0   # カメラ最上部 (概算)
    clearance = min(LOWER_DECK_Z, axle_z - MOTOR_BODY_DIA / 2.0)
    lines.append("外形寸法 (概算): L %.0f x W %.0f x H %.0f mm" % (env_x, env_y, env_z))
    lines.append("最低地上高: %.1f mm (モーター下端)" % clearance)
    lines.append("ソナー中心高さ: %.0f mm / 傾き %.0f 度 / 側方振り角 ±%.0f 度"
                 % (SONAR_HEIGHT, SONAR_TILT_DEG, SONAR_YAW_DEG))
    check("車体幅", env_y, LIMIT_WIDTH_MM, "mm")
    check("最低地上高 (段差目標に対して)", clearance, STEP_TARGET_MM, "mm", mode="min")

    # 体積・質量 (解析概算)
    def box_vol(l, w, h):
        return l * w * h / 1000.0   # mm3 -> cm3

    parts = []
    parts.append(("下段デッキ (Al)", box_vol(DECK_LENGTH, DECK_WIDTH, LOWER_DECK_T), DENSITY_AL))
    parts.append(("上段デッキ (Al)", box_vol(DECK_LENGTH, DECK_WIDTH, UPPER_DECK_T), DENSITY_AL))
    rim_vol = (2 * box_vol(DECK_LENGTH, 3.0, CARGO_RIM_H)
               + 2 * box_vol(3.0, DECK_WIDTH - 6.0, CARGO_RIM_H))
    parts.append(("荷物デッキ縁 (Al)", rim_vol, DENSITY_AL))
    post_len = UPPER_DECK_Z - (LOWER_DECK_Z + LOWER_DECK_T)
    parts.append(("支柱 2020 x4 (中空率0.6)",
                  4 * box_vol(POST_SIZE, POST_SIZE, post_len) * 0.6, DENSITY_AL))
    tire_vol = math.pi * (wheel_r ** 2 - TIRE_INNER_R ** 2) * WHEEL_WIDTH / 1000.0
    hub_vol = math.pi * TIRE_INNER_R ** 2 * 12.0 / 1000.0
    parts.append(("車輪 x4 (タイヤ+リム)", 4 * (tire_vol + hub_vol), DENSITY_RUBBER))
    # 前方ブラケット (平面バンド形状の面積 x 高さ)
    band = [(176, -172), (188, -108), (188, 108), (176, 172),
            (184, 172), (198, 112), (198, -112), (184, -172)]
    area = 0.0
    for i in range(len(band)):
        x1, y1 = band[i]
        x2, y2 = band[(i + 1) % len(band)]
        area += x1 * y2 - x2 * y1
    bracket_vol = abs(area) / 2.0 * (BRACKET_Z1 - BRACKET_Z0) / 1000.0
    parts.append(("前方ソナーブラケット (PETG)", bracket_vol, DENSITY_PETG))

    total_vol = sum(p[1] for p in parts)
    total_mass = sum(p[1] * p[2] for p in parts)
    fixed = [("モーター x4 (仮定)", MOTOR_MASS_G * 4),
             ("バッテリー 2S (仮定)", BATTERY_MASS_G),
             ("L298N x2 (仮定)", DRIVER_MASS_G * 2),
             ("制御基板・配線 (仮定)", ELECTRONICS_MASS_G),
             ("搭載PC 標準クラス想定 (仮定)", PC_MASS_G),
             ("ソナー x3 (仮定)", SONAR_MASS_G * 3),
             ("カメラパンチルト (仮定)", PANTILT_MASS_G),
             ("ねじ・小物 (仮定)", MISC_MASS_G)]
    total_mass += sum(m for _, m in fixed)
    lines.append("材料体積 (解析概算): %.0f cm3" % total_vol)
    for name, vol, den in parts:
        lines.append("    %s: %.0f cm3 -> %.0f g" % (name, vol, vol * den))
    for name, mass in fixed:
        lines.append("    %s: %.0f g" % (name, mass))
    lines.append("車体質量 (概算, PC込み標準クラス想定): %.2f kg" % (total_mass / 1000.0))
    check("車体質量 (目安に対して)", total_mass / 1000.0, LIMIT_WEIGHT_KG, "kg")
    lines.append("  [参考] 積載 3〜5 kg は車体質量とは別枠 (メモ第1節の定義)")
    lines.append("  [参考] PC マウント領域: %.0f x %.0f x %.0f mm (下段デッキ後部)"
                 % (PC_SPACE_L, PC_SPACE_W, PC_SPACE_H))
    return lines, ok


# ---------------- Fusion 部品生成 ----------------
def new_component(design, name, x=0.0, y=0.0, z=0.0):
    root = design.rootComponent
    mat = adsk.core.Matrix3D.create()
    if x or y or z:
        mat.translation = adsk.core.Vector3D.create(v(x), v(y), v(z))
    occ = root.occurrences.addNewComponent(mat)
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


def add_cyl_y(comp, r, len_mm, operation=None):
    """部品ローカル原点中心・Y軸方向の円柱 (XZ スケッチ+対称押し出し)"""
    if operation is None:
        operation = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
    sk = comp.sketches.add(comp.xZConstructionPlane)
    sk.sketchCurves.sketchCircles.addByCenterRadius(
        adsk.core.Point3D.create(0, 0, 0), v(r))
    return _finish_extrude(comp, sk, len_mm, operation, symmetric=True)


def add_cyl_x(comp, dy, dz, r, len_mm, operation=None):
    """部品ローカルで (y=dy, z=dz) を通る X軸方向の円柱 (YZ スケッチ+対称押し出し)"""
    if operation is None:
        operation = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
    sk = comp.sketches.add(comp.yZConstructionPlane)
    sk.sketchCurves.sketchCircles.addByCenterRadius(
        adsk.core.Point3D.create(v(dy), v(dz), 0), v(r))
    return _finish_extrude(comp, sk, len_mm, operation, symmetric=True)


JOIN = adsk.fusion.FeatureOperations.JoinFeatureOperation
CUT = adsk.fusion.FeatureOperations.CutFeatureOperation


def lower_deck(design):
    c = new_component(design, "01_lower_deck")
    add_box(c, 0, 0, LOWER_DECK_Z, DECK_LENGTH, DECK_WIDTH, LOWER_DECK_T)
    # ケーブル通し穴 (仮置き位置)
    for (x, y) in [(120, 0), (-60, 100), (-60, -100)]:
        sk = c.sketches.add(c.xYConstructionPlane)
        sk.sketchCurves.sketchCircles.addByCenterRadius(
            adsk.core.Point3D.create(v(x), v(y), 0), v(6))
        _finish_extrude(c, sk, LOWER_DECK_T + 4, CUT, start_mm=LOWER_DECK_Z - 2)
    return c


def upper_deck(design):
    c = new_component(design, "02_upper_deck_cargo")
    add_box(c, 0, 0, UPPER_DECK_Z, DECK_LENGTH, DECK_WIDTH, UPPER_DECK_T)
    top = UPPER_DECK_Z + UPPER_DECK_T
    add_box(c, 0, DECK_WIDTH / 2.0 - 1.5, top, DECK_LENGTH, 3, CARGO_RIM_H, JOIN)
    add_box(c, 0, -DECK_WIDTH / 2.0 + 1.5, top, DECK_LENGTH, 3, CARGO_RIM_H, JOIN)
    add_box(c, DECK_LENGTH / 2.0 - 1.5, 0, top, 3, DECK_WIDTH - 6, CARGO_RIM_H, JOIN)
    add_box(c, -DECK_LENGTH / 2.0 + 1.5, 0, top, 3, DECK_WIDTH - 6, CARGO_RIM_H, JOIN)
    return c


def posts(design):
    c = new_component(design, "03_posts")
    z0 = LOWER_DECK_Z + LOWER_DECK_T
    h = UPPER_DECK_Z - z0
    for sx in (1, -1):
        for sy in (1, -1):
            add_box(c, sx * (DECK_LENGTH / 2.0 - 25), sy * (DECK_WIDTH / 2.0 - 25),
                    z0, POST_SIZE, POST_SIZE, h)
    return c


def wheel_motor(design, name, front, left):
    """車輪+モーター+ブラケット。ローカル原点=車軸中心で組み、配置する"""
    sx = 1 if front else -1
    sy = 1 if left else -1
    wx = sx * WHEELBASE / 2.0
    wy = sy * TREAD / 2.0
    wz = WHEEL_DIAMETER / 2.0
    # 車輪 (タイヤ+ハブ)
    c = new_component(design, name + "_wheel", wx, wy, wz)
    add_cyl_y(c, WHEEL_DIAMETER / 2.0, WHEEL_WIDTH)
    add_cyl_y(c, 20.0, WHEEL_WIDTH + 4.0, JOIN)
    # シャフト (モーター端からハブへ)
    c2 = new_component(design, name + "_shaft", wx, sy * (TREAD / 2.0 - 10.0), wz)
    add_cyl_y(c2, 6.0, 50.0)
    # モーター (車体内側) + 上部ブラケット
    my = sy * (TREAD / 2.0 - MOTOR_BODY_LEN / 2.0 - 25.0)
    c3 = new_component(design, name + "_motor", wx, my, wz)
    add_cyl_y(c3, MOTOR_BODY_DIA / 2.0, MOTOR_BODY_LEN)
    add_cyl_y(c3, 16.0, MOTOR_BODY_LEN + 16.0, JOIN)   # ギアボックス+エンコーダ蓋の概形
    # 取付パッド: モーター上面から下段デッキ下面までを繋ぐ
    pad_top = LOWER_DECK_Z - wz
    pad_btm = MOTOR_BODY_DIA / 2.0 - 4.0
    add_box(c3, 0, sy * 15.0, pad_btm, 60, 50, pad_top - pad_btm, JOIN)
    return c


def battery(design):
    c = new_component(design, "08_battery_2s")
    z0 = LOWER_DECK_Z + LOWER_DECK_T
    add_box(c, 30, 0, z0, BATTERY_L, BATTERY_W, BATTERY_H)
    add_box(c, 30, 0, z0 + BATTERY_H, BATTERY_L - 20, BATTERY_W - 16, 3, JOIN)
    return c


def electronics(design):
    c = new_component(design, "09_electronics")
    z0 = LOWER_DECK_Z + LOWER_DECK_T
    # L298N x2 (前方左右)
    for sy in (1, -1):
        add_box(c, 140, sy * 55, z0, DRIVER_L, DRIVER_W, DRIVER_H)
    # Pico (前方中央、スペーサー上)
    add_box(c, 140, 0, z0 + 6, PICO_L, PICO_W, 2)
    # PCA9685 (側方)
    add_box(c, 88, -70, z0 + 4, PCA9685_L, PCA9685_W, 2)
    # IMU MPU-6050 (車体中心付近に剛固定)
    add_box(c, 0, 80, z0 + 3, IMU_L, IMU_W, 2)
    return c


def pc_bay(design):
    """搭載PCマウント領域 (パラメータ化した確保スペース)"""
    c = new_component(design, "10_pc_bay")
    z0 = LOWER_DECK_Z + LOWER_DECK_T
    cx = -(DECK_LENGTH / 2.0) + PC_SPACE_L / 2.0 + 5.0
    add_box(c, cx, 0, z0, PC_SPACE_L, PC_SPACE_W, 2)             # マウント板
    for sx in (1, -1):
        for sy in (1, -1):
            add_box(c, cx + sx * (PC_SPACE_L / 2.0 - 5), sy * (PC_SPACE_W / 2.0 - 5),
                    z0 + 2, 6, 6, PC_SPACE_H)                    # 隅の支柱 (高さ=確保空間)
    # 標準クラス想定のプレースホルダ (クラス変更時は寸法パラメータで追従)
    add_box(c, cx, 0, z0 + 4, PC_PLACEHOLDER_L, PC_PLACEHOLDER_W, PC_PLACEHOLDER_H, JOIN)
    return c


def sonar_bracket(design):
    """前方ブラケット (平面は45度隅面を持つバンド形状) + HC-SR04 x3

    注: ソナー筐体の向き (側方 ±45 度・上向き 7 度) はブラケット印刷時に
    隅面と傾きで与える前提で、本モデルでは筐体は前方向きの簡易表現に留める。
    取り付け条件そのもの (高さ 130 mm・各角度) はパラメータに保持している。
    """
    c = new_component(design, "11_sonar_bracket")
    pts = [(176, -172), (188, -108), (188, 108), (176, 172),
           (184, 172), (198, 112), (198, -112), (184, -172)]
    sk = c.sketches.add(c.xYConstructionPlane)
    lines = sk.sketchCurves.sketchLines
    for i in range(len(pts)):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % len(pts)]
        lines.addByTwoPoints(adsk.core.Point3D.create(v(x1), v(y1), 0),
                             adsk.core.Point3D.create(v(x2), v(y2), 0))
    _finish_extrude(c, sk, BRACKET_Z1 - BRACKET_Z0,
                    adsk.fusion.FeatureOperations.NewBodyFeatureOperation,
                    start_mm=BRACKET_Z0)
    return c


def sonar_unit(design, name, cx, cy):
    """HC-SR04 1本 (基板+送受波器2個)。ローカル原点=基板中心"""
    c = new_component(design, name, cx, cy, SONAR_HEIGHT)
    add_box(c, 0, 0, -SONAR_BOARD_H / 2.0, 3, SONAR_BOARD_W, SONAR_BOARD_H)
    for dy in (11, -11):
        add_cyl_x(c, dy, 0, SONAR_TRANSDUCER_R, 10, JOIN)
    return c


def camera_pan_tilt(design):
    c = new_component(design, "12_camera_pan_tilt")
    top = UPPER_DECK_Z + UPPER_DECK_T
    add_box(c, 150, 0, top, 50, 50, 6)                                # 土台
    add_box(c, 150, 0, top + 6, SERVO_W, SERVO_L, SERVO_H - 8, JOIN)  # パン (MG946R 縦置き概形)
    add_box(c, 162, 0, top + SERVO_H + 2, 8, 34, 34, JOIN)            # チルト腕
    add_box(c, 168, 0, top + SERVO_H + 8, 3, CAMERA_W, CAMERA_H, JOIN)  # カメラ基板
    return c


def run(context):
    app = adsk.core.Application.get()
    ui = app.userInterface
    try:
        design = adsk.fusion.Design.cast(app.activeProduct)
        if not design:
            design = adsk.fusion.Design.cast(app.documents.add(
                adsk.core.DocumentTypes.FusionDesignDocumentType).products.item(0))
        design.designType = adsk.fusion.DesignTypes.ParametricDesignType

        lower_deck(design)
        upper_deck(design)
        posts(design)
        wheel_motor(design, "04_fl", True, True)
        wheel_motor(design, "05_fr", True, False)
        wheel_motor(design, "06_rl", False, True)
        wheel_motor(design, "07_rr", False, False)
        battery(design)
        electronics(design)
        pc_bay(design)
        sonar_bracket(design)
        sonar_unit(design, "11_sonar_center", SONAR_FORWARD + 2, 0)
        sonar_unit(design, "11_sonar_left", 193, SONAR_SIDE_Y)
        sonar_unit(design, "11_sonar_right", 193, -SONAR_SIDE_Y)
        camera_pan_tilt(design)

        # STEP / STL 書き出し
        out_dir = os.path.join(os.path.expanduser("~"), "Documents",
                               "Fusion 360", "LargePlatform")
        os.makedirs(out_dir, exist_ok=True)
        mgr = design.exportManager
        step_opts = mgr.createSTEPExportOptions(
            os.path.join(out_dir, "LargePlatform.step"), design.rootComponent)
        mgr.execute(step_opts)
        stl_opts = mgr.createSTLExportOptions(
            design.rootComponent, os.path.join(out_dir, "LargePlatform.stl"))
        stl_opts.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementMedium
        mgr.execute(stl_opts)

        lines, ok = verify_design()
        report = "LargePlatform verification (%s)\n" % ("PASS" if ok else "CHECK")
        report += "\n".join(lines)
        report += "\nExported STEP/STL to: " + out_dir
        print(report)
        ui.messageBox(report)
    except Exception:
        ui.messageBox("Failed:\n" + traceback.format_exc())
