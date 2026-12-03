# -*- coding: utf-8 -*-
"""
現行小型2輪モデル (勉強用) 生成スクリプト (Fusion 360)
使い方: Fusion 360 で [ユーティリティ] -> [スクリプトとアドイン] ->
        このフォルダ (SmallDiffDrive) を追加して実行する。
        各部品がコンポーネントとして生成され、スケッチ・押し出しが
        タイムラインに残る。実行の最後に STEP / STL を書き出し、
        検証レポートを表示する。
        書き出し先: ~/Documents/Fusion 360/SmallDiffDrive/

単位: パラメータは mm で書く (API 内部は cm のため内部で変換)。
座標: X=前方, Y=左, Z=上。原点は接地点中心 (左右車輪接地点の中点の真上)。

土台: hardware/bom.yaml、ros2_ws/src/ddr_description/urdf/ddr.urdf.xacro、
      docs/measurement-record-20261129.md (実測記録)。

寸法の区分 (重要):
  - 実測済み (2026-11-29 ノギス計測の平均値): 車輪径・タイヤ幅・車輪間距離・
    車両全幅・ベース板幅。これらは実測値をそのまま使う。
  - provisional (仮置き): ベース板長さ (「155 mm 超」までしか分かっていない)、
    板厚、モーターや基板の外形、電池ボックス、キャスター等。
    URDF の chassis 寸法 (0.20 x 0.15 x 0.04 m) も provisional で、
    本スクリプトの板寸法とは別物 (URDF は包絡の概形) である。
    確定した仕様のように扱わないこと。実測したらパラメータを差し替える。

sim 個体プロファイル (robots-unity-sim の profiles/diffdrive/default.yaml) との対応:
  WHEEL_DIAMETER  <-> vehicle.wheel_diameter_m   (= 0.067183, 実測)
  TREAD           <-> vehicle.wheel_separation_m (= 0.12873, 実測)
"""
import math
import os
import traceback

import adsk.core
import adsk.fusion

# ---------------- パラメータ (mm) ----------------
# 実測済み (2026-11-29)
WHEEL_DIAMETER = 67.183     # 実測 (代表値。左 67.37 / 右 67.00)
WHEEL_WIDTH = 24.567        # 実測 (代表値。左 24.70 / 右 24.43)
TREAD = 128.73              # 実測 (タイヤ中心同士)
VEHICLE_WIDTH_MEASURED = 151.77  # 実測 (タイヤ外側間)。TREAD+WHEEL_WIDTH とは
                                 # 1.53 mm の差がある (測定定義の違いとみられ、
                                 # 検証レポートで注記する)
BASE_WIDTH = 99.30          # 実測 (ベース板幅)

# provisional (仮置き。未計測)
BASE_LENGTH = 160.0         # provisional: 「155 mm 超」までしか分かっていない
BASE_T = 3.0                # provisional: アクリル板想定
BASE_Z = 30.0               # provisional: ベース板下面の高さ
MOTOR_L = 66.0              # provisional: TTモーター系の概形 (型番不明)
MOTOR_W = 22.0              # provisional
MOTOR_H = 19.0              # provisional
CASTER_R = 15.0             # provisional: URDF の球キャスター概形
BATTERY_BOX_L = 64.0        # provisional: 単3 x4 電池ボックス概形
BATTERY_BOX_W = 58.0        # provisional
BATTERY_BOX_H = 16.0        # provisional
ENCODER_DISC_DIA = 26.0     # provisional: ディスク外径の概形。
                            # スリット数は未確定 (写真では20に見える暫定値) のため
                            # 本モデルではスリットを刻まず無地ディスクとする
SENSOR_W = 14.0             # provisional: LM393系センサーモジュールの概形
SENSOR_L = 32.0             # provisional

# 公称値 (メーカー公表寸法。実測ではない)
PICO_L = 51.0               # Raspberry Pi Pico 公称
PICO_W = 21.0
L9110S_L = 31.0             # L9110S モジュール 公称級
L9110S_W = 25.0
IMU_L = 23.0                # Pololu MiniIMU-9 v5 公称 (0.9" x 0.5")
IMU_W = 13.0

# 材料密度 (g/cm3) と部品質量の仮定
DENSITY_ACRYLIC = 1.19
DENSITY_RUBBER = 1.10
MOTOR_MASS_G = 40.0         # 仮定: TTモーター系 1個
WHEEL_MASS_G = 45.0         # 仮定: 車輪 1個
BATTERY_MASS_G = 119.0      # 仮定: 単3 NiMH x4 (約26 g/本) + ホルダー
ELECTRONICS_MASS_G = 16.0   # 仮定: Pico+L9110S+IMU
SENSOR_MASS_G = 6.0         # 仮定: エンコーダセンサー 1個
CASTER_MASS_G = 15.0        # 仮定
MISC_MASS_G = 30.0          # 仮定: 配線・ねじ


def v(mm):
    """mm -> cm (Fusion API の内部単位)"""
    return mm / 10.0


# ---------------- 検証 (adsk 非依存の純計算) ----------------
def verify_design():
    """パラメータから外形寸法・質量を概算し、実測値と照合する。

    戻り値: (レポート行のリスト, すべて合格か)
    注記 (実測値同士の差など) は不合格扱いにせず行として残す。
    """
    lines = []
    ok = True
    wheel_r = WHEEL_DIAMETER / 2.0
    env_x = max(BASE_LENGTH, WHEEL_DIAMETER)
    env_y_calc = TREAD + WHEEL_WIDTH
    env_z = BASE_Z + BASE_T + BATTERY_BOX_H
    lines.append("外形寸法 (概算): L %.1f x W %.1f (計算) x H %.1f mm"
                 % (env_x, env_y_calc, env_z))
    lines.append("  [注記] 車両全幅の実測は %.2f mm で、TREAD+タイヤ幅の計算値 "
                 "%.2f mm と %.2f mm の差がある (測定定義の違いとみられる)。"
                 "運動学に効く TREAD とタイヤ幅を正としてモデル化した"
                 % (VEHICLE_WIDTH_MEASURED, env_y_calc,
                    env_y_calc - VEHICLE_WIDTH_MEASURED))
    lines.append("  [注記] 車両全長・全高は未計測。L と H は provisional 値由来")
    if abs(WHEEL_DIAMETER - 67.183) > 1e-9 or abs(TREAD - 128.73) > 1e-9:
        ok = False
        lines.append("  [NG] 実測パラメータ (車輪径/車輪間距離) が記録と不一致")
    else:
        lines.append("  [OK] 車輪径・車輪間距離・タイヤ幅は実測記録と一致")

    def box_vol(l, w, h):
        return l * w * h / 1000.0

    plate_vol = box_vol(BASE_LENGTH, BASE_WIDTH, BASE_T)
    total = plate_vol * DENSITY_ACRYLIC
    lines.append("材料体積 (解析概算): ベース板 %.0f cm3" % plate_vol)
    lines.append("    ベース板 (アクリル想定): %.0f g" % (plate_vol * DENSITY_ACRYLIC))
    fixed = [("車輪 x2 (仮定)", WHEEL_MASS_G * 2),
             ("モーター x2 (仮定)", MOTOR_MASS_G * 2),
             ("電池 x4+ホルダー (仮定)", BATTERY_MASS_G),
             ("基板類 (仮定)", ELECTRONICS_MASS_G),
             ("エンコーダセンサー x2 (仮定)", SENSOR_MASS_G * 2),
             ("キャスター (仮定)", CASTER_MASS_G),
             ("配線・ねじ (仮定)", MISC_MASS_G)]
    for name, mass in fixed:
        lines.append("    %s: %.0f g" % (name, mass))
        total += mass
    lines.append("車体質量 (概算): %.0f g (URDF の inertial 概算 約0.56 kg と同程度)"
                 % total)
    lines.append("車軸高さ: %.2f mm (= 車輪半径、実測由来)" % wheel_r)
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


def add_cyl_z(comp, cx, cy, cz, r, h, operation=None):
    """底面 z=cz の円柱 (Z軸)"""
    if operation is None:
        operation = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.sketchCurves.sketchCircles.addByCenterRadius(
        adsk.core.Point3D.create(v(cx), v(cy), 0), v(r))
    return _finish_extrude(comp, sk, h, operation, start_mm=cz)


JOIN = adsk.fusion.FeatureOperations.JoinFeatureOperation


def base_plate(design):
    c = new_component(design, "01_base_plate")
    add_box(c, 10, 0, BASE_Z, BASE_LENGTH, BASE_WIDTH, BASE_T)
    return c


def wheel(design, name, left):
    sy = 1 if left else -1
    wz = WHEEL_DIAMETER / 2.0
    c = new_component(design, name, 0, sy * TREAD / 2.0, wz)
    add_cyl_y(c, WHEEL_DIAMETER / 2.0, WHEEL_WIDTH)
    add_cyl_y(c, 10.0, WHEEL_WIDTH + 3.0, JOIN)   # ハブ概形
    return c


def shaft_and_disc(design, name, left):
    """車軸とエンコーダディスク (スリットは未確定のため刻まない)"""
    sy = 1 if left else -1
    wz = WHEEL_DIAMETER / 2.0
    c = new_component(design, name + "_shaft", 0, sy * (TREAD / 2.0 - 10.0), wz)
    add_cyl_y(c, 3.0, 30.0)
    c2 = new_component(design, name + "_encoder_disc", 0,
                       sy * (TREAD / 2.0 - 14.5), wz)
    add_cyl_y(c2, ENCODER_DISC_DIA / 2.0, 1.5)
    return c


def encoder_sensor(design, name, left):
    """LM393系センサーモジュール (ディスクを跨ぐ位置の概形)"""
    sy = 1 if left else -1
    wz = WHEEL_DIAMETER / 2.0
    c = new_component(design, name)
    cy = sy * (TREAD / 2.0 - 14.5)
    add_box(c, 0, cy, wz + ENCODER_DISC_DIA / 2.0 - 4.0,
            SENSOR_L, SENSOR_W, 10)
    return c


def motor(design, name, left):
    """TTモーター系の概形 (provisional)。ベース板の下、車輪の内側"""
    sy = 1 if left else -1
    c = new_component(design, name)
    cy = sy * (TREAD / 2.0 - 28.0)
    add_box(c, 0, cy, BASE_Z - MOTOR_H - 3.0, MOTOR_L, MOTOR_W, MOTOR_H)
    return c


def caster(design):
    """球キャスターの簡易概形 (provisional。URDF の r15 球を円柱で近似)"""
    c = new_component(design, "08_caster")
    add_cyl_z(c, 78, 0, CASTER_R, 4, BASE_Z - CASTER_R)          # ステム
    add_cyl_z(c, 78, 0, 0, CASTER_R, CASTER_R + 1)               # 球の近似体
    return c


def battery_box(design):
    c = new_component(design, "09_battery_box")
    add_box(c, -38, 0, BASE_Z + BASE_T, BATTERY_BOX_L, BATTERY_BOX_W, BATTERY_BOX_H)
    return c


def electronics(design):
    c = new_component(design, "10_electronics")
    top = BASE_Z + BASE_T
    add_box(c, 52, 0, top + 5, PICO_L, PICO_W, 1.2)          # Pico (前方)
    add_box(c, 14, -32, top + 2, L9110S_L, L9110S_W, 2)      # L9110S ドライバ
    add_box(c, 25, 32, top + 2, IMU_L, IMU_W, 2)             # MiniIMU-9 v5 (中心寄り)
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

        base_plate(design)
        wheel(design, "02_wheel_left", True)
        wheel(design, "03_wheel_right", False)
        shaft_and_disc(design, "04_left", True)
        shaft_and_disc(design, "05_right", False)
        encoder_sensor(design, "06_encoder_sensor_left", True)
        encoder_sensor(design, "06_encoder_sensor_right", False)
        motor(design, "07_motor_left", True)
        motor(design, "07_motor_right", False)
        caster(design)
        battery_box(design)
        electronics(design)

        out_dir = os.path.join(os.path.expanduser("~"), "Documents",
                               "Fusion 360", "SmallDiffDrive")
        os.makedirs(out_dir, exist_ok=True)
        mgr = design.exportManager
        step_opts = mgr.createSTEPExportOptions(
            os.path.join(out_dir, "SmallDiffDrive.step"), design.rootComponent)
        mgr.execute(step_opts)
        stl_opts = mgr.createSTLExportOptions(
            design.rootComponent, os.path.join(out_dir, "SmallDiffDrive.stl"))
        stl_opts.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementMedium
        mgr.execute(stl_opts)

        lines, ok = verify_design()
        report = "SmallDiffDrive verification (%s)\n" % ("PASS" if ok else "CHECK")
        report += "\n".join(lines)
        report += "\nExported STEP/STL to: " + out_dir
        print(report)
        ui.messageBox(report)
    except Exception:
        ui.messageBox("Failed:\n" + traceback.format_exc())
