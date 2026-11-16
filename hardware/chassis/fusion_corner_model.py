# -*- coding: utf-8 -*-
"""
DriveCorner v0.2 - 单角动力模块（定稿电机/联轴器/轴承 + 底盘承力件）

方案B（用户确认），原则：简单可靠、尽量标准件、三件套用已定稿模型。

承重路径: 轮 → 传动轴 → 7201B DB 轴承对 → 轴承座 → 焊缝 → 法兰板
          → 2×M12 → 横梁端面
电机:     4×M5×70 从轮侧穿过 隔环+法兰板 拧入电机端面(BCD46, 盲孔),
          只传反扭矩与自重; 同心度靠隔环后止口 Ø57.5 定位电机端面。
旋转件:   传动轴 / 联轴器 / 轮胎(轮毂待定, 暂按轮辋 Ø12 直装占位)。

定稿三件套（STEP 导入，坐标系以各自脚本为准）:
  DriveMotor_24V100W.step       电机: 端面在局部 y=20, 轴朝 -Y
  SpiderCoupling_12x12.step     联轴器: 沿 +Y, 毂A 0..22 / 弹性体 22..38 / 毂B 38..60
  Bearing7201B_DB_P5_Open.step  轴承对: 沿 +Y, 0..20, 大端面向外

轴向链 (X 指向轮侧, mm; 轴线高度 Z=127.5, 地平面 Z=0):
  电机面      X = 0 (定稿模型导入, 机体 -138..0)
  铝隔环      X = 0..52   Ø60/Ø44, 后止口 Ø57.5×1, 4×Ø5.2 BCD46
  联轴器      X = 0..60   Ø40×60 (定稿模型导入)
  法兰板      X = 52..60  90(Y)×104(Z)×8, 中心孔 Ø50, 2×Ø13
  轴承座护套  X = 60..68  Ø64/Ø56 (M5 螺栓头通道)
  轴承座后段  X = 68..96  Ø44/Ø32 (M12锁母68..76 + 7201B对 76..96)
  油封段      X = 96..103 Ø44/Ø28 (唇形油封 16×28×7)
  传动轴      X = 38..96  Ø12;  96..103 轴肩 Ø16;  103..160 Ø12
  轮胎占位    X = 109..187 Ø255×78, 内孔 Ø12

承力校核: 整车60kg、单轮动态600N、轮心力臂~150mm → 法兰弯矩≈90 N·m;
2×M12(12.9) 竖向间距22mm → 单栓交替拉力≈4.1kN(<25%预紧); 摩擦抗剪富余。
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
STEP_BEARING = os.path.join(EXPORT_DIR, "Bearing7201B_DB_P5_Open.step")
OUT_STEP = os.path.join(EXPORT_DIR, "DriveCorner_v0.2.step")


def V(x, y, z):
    return adsk.core.Vector3D.create(x * MM, y * MM, z * MM)


def P(x, y, z):
    return adsk.core.Point3D.create(x * MM, y * MM, z * MM)


def move_body(comp, body, matrix):
    coll = adsk.core.ObjectCollection.create()
    coll.add(body)
    move_input = comp.features.moveFeatures.createInput2(coll)
    if not move_input.defineAsFreeMove(matrix):
        raise RuntimeError("defineAsFreeMove failed for " + body.name)
    comp.features.moveFeatures.add(move_input)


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


def unit(x, y, z):
    return adsk.core.Vector3D.create(x, y, z)


AXLE_Z = 127.5


def build():
    for d in list(app.documents):
        if d.name == "无标题" or d.name.startswith("DriveCorner"):
            try:
                d.close(False)
            except Exception:
                pass
    doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    design = adsk.fusion.Design.cast(
        doc.products.itemByProductType("DesignProductType"))
    try:
        design.unitsManager.defaultLengthUnits = "mm"
    except Exception:
        pass
    comp = design.rootComponent

    # ---- 定稿三件套导入 ----
    m_motor = adsk.core.Matrix3D.create()
    m_motor.setWithCoordinateSystem(
        P(20, 0, AXLE_Z), unit(0, 1, 0), unit(-1, 0, 0), unit(0, 0, 1))
    import_step(comp, STEP_MOTOR, "01_电机_定稿", m_motor)

    m_coup = adsk.core.Matrix3D.create()
    m_coup.setWithCoordinateSystem(
        P(0, 0, AXLE_Z), unit(0, -1, 0), unit(1, 0, 0), unit(0, 0, 1))
    import_step(comp, STEP_COUPLING, "02_联轴器_定稿", m_coup)

    m_brg = adsk.core.Matrix3D.create()
    m_brg.setWithCoordinateSystem(
        P(76, 0, AXLE_Z), unit(0, -1, 0), unit(1, 0, 0), unit(0, 0, 1))
    import_step(comp, STEP_BEARING, "03_7201B对_定稿", m_brg)

    # ---- 横梁: 30(Y)×50(Z)×260(X) 实心铝, 端面 X=52 ----
    beam = box(comp, "横梁_30x50_实心铝", 260, 30, 50, -78, 0, 73)
    paint(beam, ["铝 6061", "Aluminum"])
    for hz in (60.0, 82.0):
        tool = cyl(comp, "_beam_hole", (52, 0, hz), (26, 0, hz), 12.0)
        cut(comp, beam, tool)

    # ---- 铝隔环 Ø60/Ø44 ×52 (0..52), 后止口 Ø57.5×1, 4×Ø5.2 BCD46 ----
    ring = tube(comp, "铝隔环_OD60ID44x52", (0, 0, AXLE_Z), (52, 0, AXLE_Z),
                60.0, 44.0)
    paint(ring, ["铝 6061", "Aluminum"])
    tool = cyl(comp, "_ring_spigot", (0, 0, AXLE_Z), (1, 0, AXLE_Z), 57.5)
    cut(comp, ring, tool)
    for ang in (0, 90, 180, 270):
        a = math.radians(ang)
        cy_, cz_ = 23.0 * math.cos(a), AXLE_Z + 23.0 * math.sin(a)
        tool = cyl(comp, "_ring_m5", (-2, cy_, cz_), (54, cy_, cz_), 5.2)
        cut(comp, ring, tool)

    # ---- 法兰板 90×104×8 (52..60), 中心孔 Ø50, 2×Ø13 ----
    plate = box(comp, "法兰板_90x104x8", 8, 90, 104, 56, 0, 106.0)
    paint(plate, ["钢，油漆面层，深灰", "Steel"])
    tool = cyl(comp, "_plate_hole50", (2, 0, AXLE_Z), (110, 0, AXLE_Z), 50.0)
    cut(comp, plate, tool)
    for hz in (60.0, 82.0):
        tool = cyl(comp, "_plate_m12", (43, 0, hz), (69, 0, hz), 13.0)
        cut(comp, plate, tool)

    # ---- 轴承座: 护套 Ø64/Ø56 (60..68) + 后段 Ø44/Ø32 (68..96) + 油封段 Ø44/Ø28 (96..103) ----
    collar = tube(comp, "轴承座_护套", (60, 0, AXLE_Z), (68, 0, AXLE_Z), 64, 56)
    rear = tube(comp, "轴承座_后段", (68, 0, AXLE_Z), (96, 0, AXLE_Z), 44, 32)
    sealh = tube(comp, "轴承座_油封段", (96, 0, AXLE_Z), (103, 0, AXLE_Z), 44, 28)
    for h in (collar, rear, sealh):
        paint(h, ["钢，油漆面层，深灰", "Steel"])

    # ---- 传动轴 Ø12 (38..96) + 轴肩 Ø16 (96..103) + Ø12 (103..160) + 键 4×15 ----
    axle1 = cyl(comp, "传动轴_Ø12", (38, 0, AXLE_Z), (96, 0, AXLE_Z), 12.0)
    axle2 = cyl(comp, "传动轴_轴肩Ø16", (96, 0, AXLE_Z), (103, 0, AXLE_Z), 16.0)
    axle3 = cyl(comp, "传动轴_轮端Ø12", (103, 0, AXLE_Z), (160, 0, AXLE_Z), 12.0)
    for a in (axle1, axle2, axle3):
        paint(a, ["不锈钢，拉丝", "Steel - Satin"])
    tool = box(comp, "_axle_keyway", 15, 4, 2, 49.5, 0, AXLE_Z + 5.0)
    cut(comp, axle1, tool)
    key = box(comp, "传动轴_键4x4x15", 15, 4, 4, 49.5, 0, AXLE_Z + 6.0)
    paint(key, ["钢，镀锌", "Steel"])

    # ---- M12 锁母(68..76) + 止动垫圈(76..78) ----
    nut = cyl(comp, "M12锁母", (68, 0, AXLE_Z), (76, 0, AXLE_Z), 20.0)
    washer = cyl(comp, "止动垫圈", (76, 0, AXLE_Z), (78, 0, AXLE_Z), 22.0)
    paint(nut, ["钢，镀锌", "Steel"])
    paint(washer, ["钢，镀锌", "Steel"])

    # ---- 唇形油封 TC 16×28×7 (96..103) ----
    seal = tube(comp, "唇形油封_16x28x7",
                (96, 0, AXLE_Z), (103, 0, AXLE_Z), 28.0, 16.0)
    paint(seal, ["橡胶，黑色", "Rubber - Nitrile"])

    # ---- 紧固件: 2×M12 承重螺栓 + 4×M5×70 电机螺栓 ----
    for hz in (60.0, 82.0):
        cyl(comp, "M12_螺杆", (26, 0, hz), (60, 0, hz), 12.0)
        cyl(comp, "M12_螺栓头", (60, 0, hz), (72, 0, hz), 18.0)
    for ang in (0, 90, 180, 270):
        a = math.radians(ang)
        cy_, cz_ = 23.0 * math.cos(a), AXLE_Z + 23.0 * math.sin(a)
        cyl(comp, "M5_螺杆", (-6, cy_, cz_), (60, cy_, cz_), 5.0)
        cyl(comp, "M5_螺栓头", (60, cy_, cz_), (64, cy_, cz_), 8.5)

    # ---- 轮胎占位 Ø255×78, 内孔 Ø12 (109..187) ----
    tire = tube(comp, "轮胎_占位_Ø255x78",
                (109, 0, AXLE_Z), (187, 0, AXLE_Z), 255.0, 12.0, opacity=0.3)
    paint(tire, ["橡胶，黑色", "Rubber"])

    try:
        app.activeViewport.fit()
    except Exception:
        pass

    return {"document": doc.name, "bodies": comp.bRepBodies.count}


result = build()

try:
    active_doc = app.activeDocument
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
