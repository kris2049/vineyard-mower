# -*- coding: utf-8 -*-
"""
Single drive motor model (24V 100W gearmotor, 1:50).

Run through CodexBridge:
  python3 tools/fusion_client.py --file hardware/chassis/fusion_motor_model.py

Builds ONE detailed motor along +Y (output shaft pointing +Y), with:
  * output shaft 12 x 22 mm (face to tip), key 4 x 15 at the shaft tip
  * gearbox 57 mm x 63 mm, one piece incl. its front face with 4x M5 on BCD 46
  * motor body 57 mm x 75 mm, one piece incl. its rear cap
"""

import math

import adsk.core
import adsk.fusion

MM = 0.1
app = adsk.core.Application.get()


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


def _orient(comp, body, a, b):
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


def cyl(comp, name, p1, p2, dia):
    a, b = P(*p1), P(*p2)
    d = adsk.core.Vector3D.create(b.x - a.x, b.y - a.y, b.z - a.z)
    length = d.length
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.sketchCurves.sketchCircles.addByCenterRadius(
        adsk.core.Point3D.create(0, 0, 0), dia * MM / 2.0)
    ext = comp.features.extrudeFeatures.addSimple(
        sk.profiles.item(0),
        adsk.core.ValueInput.createByReal(length),
        adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    body = ext.bodies.item(0)
    body.name = name
    _orient(comp, body, a, b)
    sk.isVisible = False
    return body


_MATERIAL_CACHE = {}


def paint(body, name):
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
        except Exception:
            pass


def cut(comp, target, tool):
    coll = adsk.core.ObjectCollection.create()
    coll.add(tool)
    inp = comp.features.combineFeatures.createInput(target, coll)
    inp.operation = adsk.fusion.FeatureOperations.CutFeatureOperation
    comp.features.combineFeatures.add(inp)


def build():
    doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    design = adsk.fusion.Design.cast(
        doc.products.itemByProductType("DesignProductType"))
    try:
        design.unitsManager.defaultLengthUnits = "mm"
    except Exception:
        pass
    root = design.rootComponent

    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    m = occ.component
    m.name = "行走电机_24V100W"

    # ---- output shaft: sticks OUT of the mounting face (toward -Y) ----
    shaft = cyl(m, "输出轴_Ø12x22", (0, 20, 0), (0, -2, 0), 12)
    paint(shaft, "不锈钢，抛光")
    # 标准 4x4 键: 轴键槽深 2.5, 键凸出 1.5 (2026-11-19 修正,
    # 旧版 4mm 高键与定稿联轴器 2.5mm 深键槽干涉)
    cut(m, shaft, box(m, "_轴键槽_4x2.5", 4, 15, 2.5, 0, 5.5, 4.75))
    paint(box(m, "平键_4x4x15", 4, 15, 4, 0, 5.5, 5.5), "钢")

    # ---- gearbox: 63 mm, one piece including its front mounting face ----
    paint(cyl(m, "减速器_Ø57x63", (0, 20, 0), (0, 83, 0), 57),
          "钢，油漆面层，深灰")
    for dx, dz in ((23, 0), (-23, 0), (0, 23), (0, -23)):
        paint(cyl(m, "M5安装孔", (dx, 20, dz), (dx, 28, dz), 5.2),
              "塑料，不透明的黑色")

    # ---- motor body: 75 mm, one piece including its rear cap ----
    paint(cyl(m, "电机本体_Ø57x75", (0, 83, 0), (0, 158, 0), 57),
          "钢，油漆面层，深灰")

    try:
        app.activeViewport.fit()
    except Exception:
        pass

    return {
        "document": doc.name,
        "components": root.occurrences.count,
        "bodies": sum(root.occurrences.item(i).component.bRepBodies.count
                      for i in range(root.occurrences.count)),
    }


result = build()
