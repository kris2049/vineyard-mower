# -*- coding: utf-8 -*-
"""
DriveCorner v0.3 - 单角驱动模块组合建模（定稿四件套 + 传动轴 + 承力件）。

运行方式 (CodexBridge):
  python3 tools/fusion_client.py --file hardware/chassis/fusion_corner_model.py

本文件是驱动模块的"组合建模"载体（用户指定）：后续组合建模都改这个文件。
单独的零件建模文件另有其名（Wheel_255x78_v0.1、FK12_7001A_DB_v0.1 等）。

存储规则（2026-11-18 起，用户要求）：所有建模文件只本地存储，
不调用 saveAs、不保存到 Fusion 云端。本地导出 f3d/step/png 到 exports/。

定稿件（STEP 导入，坐标系以各自脚本为准）:
  DriveMotor_24V100W.step    电机: 端面在局部 y=20, 输出轴朝 -Y, 轴 Ø12x22
                             (标准键 4x4x15: 轴键槽深 2.5, 键凸 1.5)
  SpiderCoupling_12x12.step  联轴器: 沿 +Y, 毂A 0..22 / 弹性体 22..38 /
                             毂B 38..60, 双毂 4mm 键槽在局部 +Z
  FK12_7001A_DB_v0.1.step    轴承座: 沿 +Y, 凸台 -10..0, 安装面 0,
                             座体 0..17, 7001A DB 对 -6..10,
                             轴环 10..22.5, 锁母 22.5..29.5 (E=29.5)
  Wheel_255x78_v0.1.step     轮胎: 沿 +Y, 胎 ±39, 轮毂盘 8..20,
                             抱紧联轴器法兰 20..28 / 本体 28..44 (+Y 为内侧)

装配轴向链 (X 指向轮侧, 轴线高度 Z=127.5, 单位 mm):
  电机端面       X = 0    (定稿导入, 机体 -138..0, 输出轴 0..22)
  联轴器         0..60    (毂A 套电机轴, 毂B 38..60)
  横梁           -208..64 30x50 (Z 48..98), 端面 M12 攻丝
  法兰板         64..72   90x104x8, 中心孔 Ø36.05(H7 配 FK12 凸台),
                          4xØ5.2 BCD46(电机长螺栓), 4xM4 PCD44, 2xØ13(横梁)
  FK12 轴承座    安装面 X=72: 凸台 62..72 嵌板孔, 座体 72..89,
                          7001A DB 对 66..82, 锁母 94.5..101.5
  传动轴(40Cr)   38..130  Ø12; 键 4x4x15 @42..57(+Z 入毂B); 轴肩 Ø16x2 @64..66
  轮胎          中心 X=149: 胎 110..188, 抱紧联轴器本体 109..125 /
                法兰 125..133, 轮毂盘 133..141 (轮 STEP 实测值)
  紧固件         M5x75 x4(电机), M12 x2(横梁), M4x25 x4(FK12 固定)

关键校核 (2026-11-19):
  - 轮心 149 到轴承对中心 74 悬臂 75mm; 600N 动态载荷 -> 45 N·m 倾覆力矩,
    DB 作用点间距 19.6mm -> 单列等效约 2.3kN < 7001A 动载 5.4kN (2.4x)。
  - 轴 Ø12 悬臂弯曲应力约 262 MPa, 须 40Cr 调质 (304 不满足), 与 DESIGN.md 一致。
  - 键/键槽角位: 电机键与毂A 键槽、传动轴键与毂B 键槽均朝 +Z, 装配对齐。
  - 锁母后端 101.5 与抱紧联轴器本体 109 间隔 7.5mm, 无干涉。
"""

import math
import os

import adsk.core
import adsk.fusion

MM = 0.1
app = adsk.core.Application.get()

EXPORT_DIR = "/Users/zjz/vineyard-mower/hardware/chassis/exports"
STEP_MOTOR = os.path.join(EXPORT_DIR, "DriveMotor_24V100W.step")
STEP_COUPLING = os.path.join(EXPORT_DIR, "SpiderCoupling_12x12.step")
STEP_FK12 = os.path.join(EXPORT_DIR, "FK12_7001A_DB_v0.1.step")
STEP_WHEEL = os.path.join(EXPORT_DIR, "Wheel_255x78_v0.1.step")
OUT_STEP = os.path.join(EXPORT_DIR, "DriveCorner_v0.3.step")
OUT_F3D = os.path.join(EXPORT_DIR, "DriveCorner_v0.3.f3d")
OUT_PNG = {
    "iso": os.path.join(EXPORT_DIR, "DriveCorner_v0.3_iso.png"),
    "front": os.path.join(EXPORT_DIR, "DriveCorner_v0.3_front.png"),
    "side": os.path.join(EXPORT_DIR, "DriveCorner_v0.3_side.png"),
}

AXLE_Z = 127.5


def V(x, y, z):
    return adsk.core.Vector3D.create(x * MM, y * MM, z * MM)


def P(x, y, z):
    return adsk.core.Point3D.create(x * MM, y * MM, z * MM)


def unit(x, y, z):
    return adsk.core.Vector3D.create(x, y, z)


def move_body(comp, body, matrix):
    coll = adsk.core.ObjectCollection.create()
    coll.add(body)
    move_input = comp.features.moveFeatures.createInput2(coll)
    if not move_input.defineAsFreeMove(matrix):
        raise RuntimeError("defineAsFreeMove failed for " + body.name)
    comp.features.moveFeatures.add(move_input)


def _orient_cylinder_body(comp, body, a, b):
    d = adsk.core.Vector3D.create(b.x - a.x, b.y - a.y, b.z - a.z)
    w = adsk.core.Vector3D.create(d.x, d.y, d.z)
    w.normalize()
    ref = V(1, 0, 0) if abs(w.x) < 0.9 else V(0, 1, 0)
    dot = ref.x * w.x + ref.y * w.y + ref.z * w.z
    u = adsk.core.Vector3D.create(ref.x - dot * w.x, ref.y - dot * w.y,
                                  ref.z - dot * w.z)
    u.normalize()
    v = w.crossProduct(u)
    v.normalize()
    m = adsk.core.Matrix3D.create()
    m.setWithCoordinateSystem(a, u, v, w)
    move_body(comp, body, m)


def cyl(comp, name, p1, p2, dia, opacity=None):
    a, b = P(*p1), P(*p2)
    d = adsk.core.Vector3D.create(b.x - a.x, b.y - a.y, b.z - a.z)
    length = d.length
    if length < 1e-6:
        raise ValueError("zero-length cylinder: " + name)
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.sketchCurves.sketchCircles.addByCenterRadius(
        adsk.core.Point3D.create(0, 0, 0), dia * MM / 2.0)
    ext = comp.features.extrudeFeatures.addSimple(
        sk.profiles.item(0),
        adsk.core.ValueInput.createByReal(length),
        adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    body = ext.bodies.item(0)
    body.name = name
    _orient_cylinder_body(comp, body, a, b)
    if opacity is not None:
        try:
            body.opacity = opacity
        except Exception:
            pass
    sk.isVisible = False
    return body


def tube(comp, name, p1, p2, od, id_, opacity=None):
    a, b = P(*p1), P(*p2)
    d = adsk.core.Vector3D.create(b.x - a.x, b.y - a.y, b.z - a.z)
    length = d.length
    if length < 1e-6:
        raise ValueError("zero-length tube: " + name)
    if id_ >= od:
        raise ValueError("tube ID must be smaller: " + name)
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.sketchCurves.sketchCircles.addByCenterRadius(
        adsk.core.Point3D.create(0, 0, 0), od * MM / 2.0)
    sk.sketchCurves.sketchCircles.addByCenterRadius(
        adsk.core.Point3D.create(0, 0, 0), id_ * MM / 2.0)
    prof = None
    for p in sk.profiles:
        if p.profileLoops.count == 2:
            prof = p
            break
    if prof is None:
        prof = sk.profiles.item(0)
    ext = comp.features.extrudeFeatures.addSimple(
        prof,
        adsk.core.ValueInput.createByReal(length),
        adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    body = ext.bodies.item(0)
    body.name = name
    _orient_cylinder_body(comp, body, a, b)
    if opacity is not None:
        try:
            body.opacity = opacity
        except Exception:
            pass
    sk.isVisible = False
    return body


def box(comp, name, sx, sy, sz, cx, cy, cz):
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.sketchCurves.sketchLines.addTwoPointRectangle(
        P(cx - sx / 2.0, cy - sy / 2.0, 0),
        P(cx + sx / 2.0, cy + sy / 2.0, 0))
    ext = comp.features.extrudeFeatures.addSimple(
        sk.profiles.item(0),
        adsk.core.ValueInput.createByReal(sz * MM),
        adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    body = ext.bodies.item(0)
    body.name = name
    m = adsk.core.Matrix3D.create()
    m.translation = V(0, 0, cz - sz / 2.0)
    move_body(comp, body, m)
    sk.isVisible = False
    return body


_MATERIAL_CACHE = {}


def paint(body, names):
    for name in names:
        if name in _MATERIAL_CACHE:
            m = _MATERIAL_CACHE[name]
        else:
            m = None
            for lib in app.materialLibraries:
                m = lib.materials.itemByName(name)
                if m:
                    break
            _MATERIAL_CACHE[name] = m
        if m is not None:
            try:
                body.material = m
                return
            except Exception:
                pass


def cut(comp, target, tool):
    tools = adsk.core.ObjectCollection.create()
    tools.add(tool)
    inp = comp.features.combineFeatures.createInput(target, tools)
    inp.operation = adsk.fusion.FeatureOperations.CutFeatureOperation
    comp.features.combineFeatures.add(inp)


def import_step(comp, path, name, matrix):
    holder = comp.occurrences.addNewComponent(matrix)
    holder.component.name = name
    opts = app.importManager.createSTEPImportOptions(path)
    app.importManager.importToTarget2(opts, holder.component)
    return holder


def build():
    # 窗口卫生: 只保留最新的组合建模文档
    for d in list(app.documents):
        if d.name == "无标题" or d.name.startswith("DriveCorner"):
            try:
                d.close(False)
            except Exception:
                pass
    doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    doc.activate()
    globals()["_BUILT_DOC"] = doc
    design = adsk.fusion.Design.cast(
        doc.products.itemByProductType("DesignProductType"))
    try:
        design.unitsManager.defaultLengthUnits = "mm"
    except Exception:
        pass
    comp = design.rootComponent
    info = {}

    # ---- 定稿四件套导入 ----
    m_motor = adsk.core.Matrix3D.create()
    m_motor.setWithCoordinateSystem(
        P(20, 0, AXLE_Z), unit(0, 1, 0), unit(-1, 0, 0), unit(0, 0, 1))
    holder_motor = import_step(comp, STEP_MOTOR, "01_电机_定稿", m_motor)

    m_coup = adsk.core.Matrix3D.create()
    m_coup.setWithCoordinateSystem(
        P(0, 0, AXLE_Z), unit(0, -1, 0), unit(1, 0, 0), unit(0, 0, 1))
    import_step(comp, STEP_COUPLING, "02_联轴器_定稿", m_coup)

    m_fk = adsk.core.Matrix3D.create()
    m_fk.setWithCoordinateSystem(
        P(72, 0, AXLE_Z), unit(0, -1, 0), unit(1, 0, 0), unit(0, 0, 1))
    holder_fk = import_step(comp, STEP_FK12, "03_FK12轴承座_定稿", m_fk)

    m_whl = adsk.core.Matrix3D.create()
    m_whl.setWithCoordinateSystem(
        P(149, 0, AXLE_Z), unit(0, 1, 0), unit(-1, 0, 0), unit(0, 0, 1))
    holder_wheel = import_step(comp, STEP_WHEEL, "04_轮胎_定稿", m_whl)

    # ---- 横梁: 30(Y)x50(Z)x272(X), 端面 X=64, 2xM12 攻丝 ----
    beam = box(comp, "横梁_30x50_实心铝", 272, 30, 50, -72, 0, 73)
    paint(beam, ["铝 6061", "Aluminum"])
    for hz in (60.0, 82.0):
        tool = cyl(comp, "_beam_hole", (38, 0, hz), (64, 0, hz), 12.0)
        cut(comp, beam, tool)

    # ---- 法兰板 90x104x8 (64..72): 中心孔 Ø36.05 + 4xØ5.2 + 4xM4 + 2xØ13 ----
    plate = box(comp, "法兰板_90x104x8", 8, 90, 104, 68, 0, 106.0)
    paint(plate, ["钢，油漆面层，深灰", "Steel"])
    cut(comp, plate, cyl(comp, "_plate_hole36", (30, 0, AXLE_Z),
                         (80, 0, AXLE_Z), 36.05))
    for ang in (0, 90, 180, 270):
        a = math.radians(ang)
        cut(comp, plate, cyl(comp, "_plate_m5", (60, 23.0 * math.cos(a),
                                                  AXLE_Z + 23.0 * math.sin(a)),
                             (76, 23.0 * math.cos(a),
                              AXLE_Z + 23.0 * math.sin(a)), 5.2))
    for sx in (-1, 1):
        for sz in (-1, 1):
            cut(comp, plate, cyl(comp, "_plate_m4",
                                 (60, 15.556 * sx, AXLE_Z + 15.556 * sz),
                                 (76, 15.556 * sx, AXLE_Z + 15.556 * sz), 3.3))
    for hz in (60.0, 82.0):
        cut(comp, plate, cyl(comp, "_plate_m12", (60, 0, hz), (76, 0, hz), 13.0))

    # ---- 传动轴 (40Cr): Ø12 (38..124) + 轴肩 Ø16x2 (64..66) + 键 4x4x15 ----
    axle1 = cyl(comp, "传动轴_40Cr_Ø12", (38, 0, AXLE_Z), (130, 0, AXLE_Z), 12.0)
    axle2 = cyl(comp, "传动轴_轴肩Ø16", (64, 0, AXLE_Z), (66, 0, AXLE_Z), 16.0)
    for a in (axle1, axle2):
        paint(a, ["钢，镀锌", "Steel"])
    cut(comp, axle1, box(comp, "_axle_keyway", 15, 4, 2.5,
                         49.5, 0, AXLE_Z + 4.75))
    key = box(comp, "传动轴键_4x4x15", 15, 4, 4, 49.5, 0, AXLE_Z + 5.5)
    paint(key, ["钢，镀锌", "Steel"])

    # ---- 紧固件 ----
    for hz in (60.0, 82.0):
        cyl(comp, "M12_螺杆", (38, 0, hz), (72, 0, hz), 12.0)
        cyl(comp, "M12_螺栓头", (72, 0, hz), (84, 0, hz), 18.0)
    for ang in (0, 90, 180, 270):
        a = math.radians(ang)
        cy_, cz_ = 23.0 * math.cos(a), AXLE_Z + 23.0 * math.sin(a)
        cyl(comp, "M5_电机长螺栓", (-2, cy_, cz_), (59, cy_, cz_), 5.0)
        cyl(comp, "M5_螺栓头", (59, cy_, cz_), (64, cy_, cz_), 8.5)
    for sx in (-1, 1):
        for sz in (-1, 1):
            cy_, cz_ = 15.556 * sx, AXLE_Z + 15.556 * sz
            cyl(comp, "M4_FK12螺钉", (72, cy_, cz_), (89, cy_, cz_), 4.0)
            cyl(comp, "M4_螺钉头", (85, cy_, cz_), (89, cy_, cz_), 8.0)

    # ---- 自检包围盒 ----
    info["bbox_mm"] = []
    for occ in comp.occurrences:
        bb = occ.boundingBox
        info["bbox_mm"].append({
            "name": occ.component.name,
            "x": [round(bb.minPoint.x * 10, 1), round(bb.maxPoint.x * 10, 1)],
            "z": [round(bb.minPoint.z * 10, 1), round(bb.maxPoint.z * 10, 1)],
        })
    for b in comp.bRepBodies:
        if b.name.startswith("传动轴"):
            bb = b.boundingBox
            info["bbox_mm"].append({
                "name": b.name,
                "x": [round(bb.minPoint.x * 10, 1), round(bb.maxPoint.x * 10, 1)],
                "z": [round(bb.minPoint.z * 10, 1), round(bb.maxPoint.z * 10, 1)],
            })

    try:
        app.activeViewport.fit()
    except Exception:
        pass

    return {"document": doc.name, "bodies": comp.bRepBodies.count, **info}


result = build()

# ---- 本地 f3d 存档 (不保存云端) ----
try:
    active_doc = _BUILT_DOC
    active_design = adsk.fusion.Design.cast(
        active_doc.products.itemByProductType("DesignProductType"))
    f3d_opts = active_design.exportManager.createFusionArchiveExportOptions(
        OUT_F3D)
    active_design.exportManager.execute(f3d_opts)
    result["f3d_export"] = {
        "path": OUT_F3D,
        "size": os.path.getsize(OUT_F3D),
    }
except Exception as exc:
    result["f3d_export"] = "FAIL " + str(exc)[:160]

# ---- STEP 导出 ----
try:
    active_doc = _BUILT_DOC
    active_design = adsk.fusion.Design.cast(
        active_doc.products.itemByProductType("DesignProductType"))
    step_opts = active_design.exportManager.createSTEPExportOptions(
        OUT_STEP, active_design.rootComponent)
    active_design.exportManager.execute(step_opts)
    result["step_export"] = {
        "path": OUT_STEP,
        "size": os.path.getsize(OUT_STEP),
    }
except Exception as exc:
    result["step_export"] = "FAIL " + str(exc)[:160]

# ---- 截图 (iso / front / side) ----
try:
    vp = app.activeViewport
    cam = vp.camera
    cam.isSmoothTransition = False
    for key, (eye, target, up) in {
            "iso": ((230, 230, 250), (90, 0, AXLE_Z), (0, 0, 1)),
            "front": ((90, -220, AXLE_Z + 20), (90, 0, AXLE_Z), (0, 0, 1)),
            "side": ((300, 0, AXLE_Z + 20), (90, 0, AXLE_Z), (0, 0, 1)),
    }.items():
        cam.eye = adsk.core.Point3D.create(*eye)
        cam.target = adsk.core.Point3D.create(*target)
        cam.upVector = adsk.core.Vector3D.create(*up)
        vp.camera = cam
        vp.fit()
        vp.refresh()
        adsk.doEvents()
        vp.saveAsImageFile(OUT_PNG[key], 1600, 1200)
        result.setdefault("png", {})[key] = OUT_PNG[key]
except Exception as exc:
    result["png"] = "FAIL " + str(exc)[:160]
