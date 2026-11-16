# -*- coding: utf-8 -*-
"""
DriveCorner v0.1 - 单角动力模块（电机 + 底盘承力法兰 + 轴承座 + 轮胎占位）

方案B（用户已确认）:
  承重路径: 轮 → 传动轴 → 7201B DB 轴承对 → 轴承座 → 焊缝 → 法兰板
           → 2×M12 → 横梁端面
  电机:     4×M5 只传反扭矩与自重(端面止口 Ø57.5 定位), 不承重
  旋转件:   传动轴 / 联轴器 / 轮胎(轮毂尺寸待定, 暂按轮辋 Ø12 直装占位)

轴向链 (X 指向轮侧, mm; 轴线高度 Z=127.5, 地平面 Z=0):
  电机面      X = -52 (Ø57, 4×M5 盲孔 BCD46, 输出轴 Ø12×22 向 +X, 顶端 -30)
  隔环        X = -52..0  OD58/ID44 铝环, 后止口 Ø57.5×1, 4×Ø5.2 BCD46
  法兰板      X = 0..8   90(Y)×104(Z), 中心孔 Ø50, 2×Ø13 M12孔
  梅花联轴器  X = -52..8  Ø40×60 (毂A -52..-30 / 弹性体 -30..-24 / 毂B -24..8)
  轴承座      X = 8..64  OD64/ID56 (联轴器护套 + M5 头部通道)
              X = 64..96  OD44/ID32 (M12锁母 64..76 + 7201B 对 76..96)
              X = 96..103 OD44/ID28 (唇形油封 16×28×7)
  传动轴      X = -24..96 Ø12;  X = 96..103 轴肩 Ø16;  X = 103..160 Ø12
  轮胎占位    X = 109..189 Ø255×78, 内孔 Ø12 (轮毂/抱紧联轴器待定)

承力校核 (整机 60 kg, 单轮动态 600 N, 轮心到法兰面 150 mm):
  法兰面弯矩 ≈ 90 N·m; 2×M12(12.9级) 竖向间距 10 mm → 单栓交替拉力
  ≈ 9 kN < 0.25×预紧(≈37 kN); 摩擦抗剪 2×0.15×37 kN ≫ 0.6 kN。√
"""

import math
import os

import adsk.core
import adsk.fusion

MM = 0.1
app = adsk.core.Application.get()

STEP_PATH = "/Users/zjz/vineyard-mower/hardware/chassis/exports/DriveCorner_v0.1.step"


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
    prof = max(sk.profiles, key=lambda p: p.areaProperties().area)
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

    # ---- 横梁: 30(Y)×50(Z)×260(X) 实心铝, 端面 X=0, 中心 Z=73 (48..98) ----
    beam = box(comp, "横梁_30x50_实心铝", 260, 30, 50, -130, 0, 73)
    paint(beam, ["铝 6061", "Aluminum"])
    for hz in (60.0, 82.0):
        tool = cyl(comp, "_beam_hole", (0, 0, hz), (-26, 0, hz), 12.0)
        cut(comp, beam, tool)

    # ---- 法兰板: 90(Y)×104(Z)×8, 中心 (0,0,106) → X=0..8, Z 54..158 ----
    plate = box(comp, "法兰板_90x104x8", 8, 90, 104, 4, 0, 106.0)
    paint(plate, ["钢，油漆面层，深灰", "Steel"])
    tool = cyl(comp, "_plate_hole50", (-46, 0, AXLE_Z), (54, 0, AXLE_Z), 50.0)
    cut(comp, plate, tool)
    # 后止口 Ø57.5×1 (定位电机端面)
    tool = cyl(comp, "_spigot", (0, 0, AXLE_Z), (1, 0, AXLE_Z), 57.5)
    cut(comp, plate, tool)
    # 2×M12 过孔 (承重螺栓)
    for hz in (60.0, 82.0):
        tool = cyl(comp, "_plate_m12", (-9, 0, hz), (17, 0, hz), 13.0)
        cut(comp, plate, tool)

    # ---- 电机 (简化): 减速器 Ø57×63 (-115..-52) + 电机体 Ø57×75 (-190..-115) ----
    gear = cyl(comp, "减速器_Ø57x63", (-115, 0, AXLE_Z), (-52, 0, AXLE_Z), 57.0)
    motor = cyl(comp, "电机体_Ø57x75", (-190, 0, AXLE_Z), (-115, 0, AXLE_Z), 57.0)
    paint(gear, ["钢，油漆面层，深灰", "Steel"])
    paint(motor, ["钢，油漆面层，深灰", "Steel"])
    shaft = cyl(comp, "电机输出轴_Ø12x22", (-52, 0, AXLE_Z), (-30, 0, AXLE_Z), 12.0)
    paint(shaft, ["不锈钢，拉丝", "Steel - Satin"])
    # 键槽: 轴座深2 (Z 131.5..133.5), 毂槽深2 (Z 133.5..135.5), 键 4×4×15
    tool = box(comp, "_shaft_keyway", 15, 4, 2, -37.5, 0, AXLE_Z + 6.0 - 1.0)
    cut(comp, shaft, tool)
    key = box(comp, "平键_4x4x15", 15, 4, 4, -37.5, 0, AXLE_Z + 6.0)
    paint(key, ["钢，镀锌", "Steel"])

    # ---- 隔环 OD54/ID46 ×52, 后止口 Ø57.5×1, 4×Ø5.2 BCD46 ----
    spacer = tube(comp, "电机隔环_OD58ID44x52", (-52, 0, AXLE_Z), (0, 0, AXLE_Z), 58.0, 44.0)
    paint(spacer, ["铝 6061", "Aluminum"])
    tool = cyl(comp, "_ring_spigot", (-52, 0, AXLE_Z), (-51, 0, AXLE_Z), 57.5)
    cut(comp, spacer, tool)
    for ang in (45, 135, 225, 315):
        a = math.radians(ang)
        tool = cyl(comp, "_ring_m5",
                   (-26, 16.0 * math.cos(a), AXLE_Z + 16.0 * math.sin(a)),
                   (-26, 36.0 * math.cos(a), AXLE_Z + 36.0 * math.sin(a)),
                   5.2)
        cut(comp, spacer, tool)

    # ---- 梅花联轴器 Ø40×60 (毂A 22 + 弹性体 6 + 毂B 32), 孔12/12 ----
    hub_a = tube(comp, "联轴器_毂A", (-52, 0, AXLE_Z), (-30, 0, AXLE_Z), 40, 12)
    tool = box(comp, "_hubA_keyway", 15, 4, 2, -37.5, 0, AXLE_Z + 7.0)
    cut(comp, hub_a, tool)
    spider = cyl(comp, "联轴器_弹性体", (-30, 0, AXLE_Z), (-24, 0, AXLE_Z), 40.0)
    hub_b = tube(comp, "联轴器_毂B", (-24, 0, AXLE_Z), (8, 0, AXLE_Z), 40, 12)
    paint(hub_a, ["铝，蓝色阳极电镀", "Aluminum"])
    paint(hub_b, ["铝，蓝色阳极电镀", "Aluminum"])
    paint(spider, ["铜，合金", "Copper"])

    # ---- 轴承座 (焊于法兰板): 前护套 OD56/ID50 (8..64) + 后段 OD44/ID32 (64..96) + 油封段 OD44/ID28 (96..103) ----
    hs_front = tube(comp, "轴承座_前护套", (8, 0, AXLE_Z), (64, 0, AXLE_Z), 64, 56)
    hs_rear = tube(comp, "轴承座_后段", (64, 0, AXLE_Z), (96, 0, AXLE_Z), 44, 32)
    hs_seal = tube(comp, "轴承座_油封段", (96, 0, AXLE_Z), (103, 0, AXLE_Z), 44, 28)
    for h in (hs_front, hs_rear, hs_seal):
        paint(h, ["钢，油漆面层，深灰", "Steel"])

    # ---- 传动轴: Ø12 (30..96) + 轴肩 Ø16 (96..103) + Ø12 (103..160) ----
    axle1 = cyl(comp, "传动轴_Ø12", (-24, 0, AXLE_Z), (96, 0, AXLE_Z), 12.0)
    axle2 = cyl(comp, "传动轴_轴肩Ø16", (96, 0, AXLE_Z), (103, 0, AXLE_Z), 16.0)
    axle3 = cyl(comp, "传动轴_轮端Ø12", (103, 0, AXLE_Z), (160, 0, AXLE_Z), 12.0)
    for a in (axle1, axle2, axle3):
        paint(a, ["不锈钢，拉丝", "Steel - Satin"])

    # ---- 7201B DB 轴承对 (简化): 外圈 32×10 ×2, 内圈 19.76×10 ×2 (76..96) ----
    for i, (x0, tag) in enumerate(((76.0, "1"), (86.0, "2"))):
        oring = tube(comp, "轴承外圈_%s" % tag,
                     (x0, 0, AXLE_Z), (x0 + 10, 0, AXLE_Z), 32.0, 26.5)
        iring = tube(comp, "轴承内圈_%s" % tag,
                     (x0, 0, AXLE_Z), (x0 + 10, 0, AXLE_Z), 19.76, 12.0)
        paint(oring, ["不锈钢，拉丝", "Steel - Satin"])
        paint(iring, ["不锈钢，拉丝", "Steel - Satin"])

    # ---- M12 锁母 + 垫圈 (64..76), 轻预紧由配对磨削保证 ----
    nut = cyl(comp, "M12锁母", (64, 0, AXLE_Z), (74, 0, AXLE_Z), 20.0)
    washer = cyl(comp, "止动垫圈", (74, 0, AXLE_Z), (76, 0, AXLE_Z), 22.0)
    paint(nut, ["钢，镀锌", "Steel"])
    paint(washer, ["钢，镀锌", "Steel"])

    # ---- 唇形油封 TC 16×28×7 (96..103) ----
    seal = tube(comp, "唇形油封_16x28x7",
                (96, 0, AXLE_Z), (103, 0, AXLE_Z), 28.0, 16.0)
    paint(seal, ["橡胶，黑色", "Rubber - Nitrile"])

    # ---- 紧固件 ----
    for hz in (60.0, 82.0):
        cyl(comp, "M12_螺栓头", (8, 0, hz), (20, 0, hz), 18.0)
        cyl(comp, "M12_螺杆", (8, 0, hz), (-26, 0, hz), 12.0)
    for ang in (45, 135, 225, 315):
        a = math.radians(ang)
        cy_, cz_ = 23.0 * math.cos(a), AXLE_Z + 23.0 * math.sin(a)
        cyl(comp, "M5_螺杆", (8, cy_, cz_), (-58, cy_, cz_), 5.0)
        cyl(comp, "M5_螺栓头", (8, cy_, cz_), (12, cy_, cz_), 8.5)

    # ---- 轮胎占位 Ø255×78, 内孔 Ø12, 轮心 X=150 (轮毂/抱紧联轴器待定) ----
    tire = tube(comp, "轮胎_占位_Ø255x78",
                (109, 0, AXLE_Z), (187, 0, AXLE_Z), 255.0, 12.0, opacity=0.3)
    paint(tire, ["橡胶，黑色", "Rubber"])

    try:
        app.activeViewport.fit()
    except Exception:
        pass

    return {
        "document": doc.name,
        "bodies": comp.bRepBodies.count,
    }


result = build()

try:
    active_doc = app.activeDocument
    active_design = adsk.fusion.Design.cast(
        active_doc.products.itemByProductType("DesignProductType"))
    step_opts = active_design.exportManager.createSTEPExportOptions(
        STEP_PATH, active_design.rootComponent)
    active_design.exportManager.execute(step_opts)
    result["step_export"] = {
        "path": STEP_PATH,
        "size": os.path.getsize(STEP_PATH),
    }
except Exception as exc:
    result["step_export"] = "FAIL " + str(exc)[:160]
