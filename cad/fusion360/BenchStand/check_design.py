# -*- coding: utf-8 -*-
"""
BenchStand.py の静的検証 (Fusion 360 本体を使わない検証)。

adsk モジュールをスタブで差し替えて BenchStand を import し、
パラメータの純計算 (verify_design) を実行して実測記録との照合結果を表示する。
Fusion API の呼び出し自体 (スケッチ・押し出しの実挙動) は検証対象外で、
それは Fusion 上でスクリプトを実行したときに初めて確認できる。

使い方: python3 check_design.py
"""
import importlib.util
import math
import os
import sys
import types


def install_adsk_stubs():
    adsk = types.ModuleType("adsk")
    core = types.ModuleType("adsk.core")
    fusion = types.ModuleType("adsk.fusion")

    class _Dummy:
        def __init__(self, *args, **kwargs):
            pass

        @classmethod
        def create(cls, *args, **kwargs):
            return cls()

    core.Application = _Dummy
    core.Matrix3D = _Dummy
    core.Point3D = _Dummy
    core.ValueInput = _Dummy
    core.Vector3D = _Dummy
    core.DocumentTypes = types.SimpleNamespace(
        FusionDesignDocumentType="FusionDesignDocumentType")

    class _Ops:
        NewBodyFeatureOperation = "new"
        JoinFeatureOperation = "join"
        CutFeatureOperation = "cut"

    fusion.FeatureOperations = _Ops
    fusion.Design = _Dummy
    fusion.DesignTypes = types.SimpleNamespace(ParametricDesignType="param")
    fusion.OffsetStartDefinition = _Dummy
    fusion.MeshRefinementSettings = types.SimpleNamespace(MeshRefinementMedium="med")
    adsk.core = core
    adsk.fusion = fusion
    sys.modules["adsk"] = adsk
    sys.modules["adsk.core"] = core
    sys.modules["adsk.fusion"] = fusion


def main():
    install_adsk_stubs()
    here = os.path.dirname(os.path.abspath(__file__))
    spec = importlib.util.spec_from_file_location(
        "BenchStand", os.path.join(here, "BenchStand.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)

    lines, ok = mod.verify_design()
    print("BenchStand verification (%s)" % ("PASS" if ok else "CHECK"))
    for line in lines:
        print(line)

    # 実測記録 (docs/measurement-record-20261129.md) との一致チェック
    assert mod.WHEEL_DIAMETER == 67.183
    assert mod.WHEEL_WIDTH == 24.567
    assert mod.TREAD == 128.73
    assert mod.VEHICLE_WIDTH_MEASURED == 151.77
    assert mod.BASE_WIDTH == 99.30
    # スタンド側の設計値の整合チェック
    assert mod.SUPPORT_H == mod.BASE_Z + mod.WHEEL_CLEARANCE
    assert mod.WHEEL_CLEARANCE == 10.0
    # モーター下端 (z=18) と内部空洞の床 (z=6) の隙間が 12 mm
    assert (mod.SUPPORT_H - mod.MOTOR_DROP) - mod.BASE_SLAB_T == 12.0
    # レッジとモーターの X 隙間 (前 5 / 後 7)
    assert mod.LEDGE_F_X0 - mod.MOTOR_X_HALF == 5.0
    assert -mod.MOTOR_X_HALF - mod.LEDGE_R_X1 == 7.0
    # 前レッジ・前壁とキャスターの X 隙間が 5 mm
    assert (mod.CASTER_X - mod.CASTER_R) - mod.FRONT_WALL_X_IN == 5.0
    # 位置決め隙間: 後方 0.5 / 横 0.5
    plate_x_min = mod.PLATE_X_CENTER - mod.BASE_LENGTH / 2.0
    rear_wall_in = mod.BLOCK_X_MIN + mod.REAR_WALL_T
    assert plate_x_min - rear_wall_in == mod.PLATE_REAR_GAP == 0.5
    assert mod.RIB_Y_IN - mod.BASE_WIDTH / 2.0 == mod.PLATE_SIDE_GAP == 0.5
    # リブ・後壁が板上面より 3 mm 高い
    assert mod.BLOCK_TOP_Z - (mod.SUPPORT_H + mod.BASE_T) == 3.0
    # 車輪ノッチと車輪: X 半幅に余裕があり、内側が車輪内面より内側
    assert mod.WHEEL_NOTCH_X_HALF > mod.WHEEL_DIAMETER / 2.0
    assert mod.WHEEL_NOTCH_Y_IN < mod.TREAD / 2.0 - mod.WHEEL_WIDTH / 2.0
    # キャスターノッチ: 半幅が球半径より大きく、台前端での球下端が床より上
    assert mod.CASTER_NOTCH_HALF > mod.CASTER_R
    dx = mod.CASTER_X - mod.BLOCK_X_MAX
    ball_bottom = (mod.WHEEL_CLEARANCE + mod.CASTER_R) \
        - math.sqrt(mod.CASTER_R ** 2 - dx ** 2)
    assert ball_bottom == 16.0 and ball_bottom > mod.BASE_SLAB_T
    # 前壁上面が支持高さと一致すること (前壁は z=BASE_SLAB_T から
    # SUPPORT_H-BASE_SLAB_T の高さで作る)
    assert mod.BASE_SLAB_T + (mod.SUPPORT_H - mod.BASE_SLAB_T) == mod.SUPPORT_H
    # 支持範囲 [-70, 66] が板重心 (provisional) を含むこと
    assert mod.LEDGE_R_X0 <= mod.PLATE_X_CENTER <= mod.BLOCK_X_MAX
    # 造形範囲 (Adventurer3: 150 x 150 x 150) への収まり
    assert mod.BLOCK_X_MAX - mod.BLOCK_X_MIN <= mod.PRINT_BED_X == 150.0
    assert 2.0 * mod.BLOCK_Y_HALF <= mod.PRINT_BED_Y == 150.0
    assert mod.BLOCK_TOP_Z <= mod.PRINT_BED_Z == 150.0
    if not ok:
        sys.exit(1)
    print("measured-value correspondence: OK")


if __name__ == "__main__":
    main()
