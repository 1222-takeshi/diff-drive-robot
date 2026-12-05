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
    if not ok:
        sys.exit(1)
    print("measured-value correspondence: OK")


if __name__ == "__main__":
    main()
