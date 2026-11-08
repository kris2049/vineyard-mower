# -*- coding: utf-8 -*-
"""
Single drive motor model (24V 100W gearmotor, 1:50).

Run through CodexBridge:
  python3 tools/fusion_client.py --file hardware/chassis/fusion_motor_model.py

Builds ONE detailed motor along +Y (output shaft pointing +Y), with:
  * output shaft 12 x 20 mm + 4 x 15 key
  * gearhead front flange 62 mm with 4x M5 holes on BCD 46
  * gearbox 57 mm with two ring ribs (63 mm long)
  * motor body 57 mm with 8 cooling fins (75 mm long)
  * rear end cap + junction box with cable gland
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

    # ---- output shaft + key ----
    paint(cyl(m, "输出轴_Ø12x20", (0, 0, 0), (0, 20, 0), 12), "不锈钢，抛光")
    paint(box(m, "平键_4x15", 4, 15, 4, 0, 9.5, 8), "钢")

    # ---- gearhead front flange: 62 x 8, same thickness as the rear cap ----
    paint(cyl(m, "前端法兰_Ø62x8", (0, 20, 0), (0, 28, 0), 62), "铝")
    for dx, dz in ((23, 0), (-23, 0), (0, 23), (0, -23)):
        paint(cyl(m, "M5安装孔", (dx, 20, dz), (dx, 28, dz), 5.2),
              "塑料，不透明的黑色")

    # ---- gearbox: 57 mm, same color as the motor body ----
    paint(cyl(m, "减速器体_Ø57", (0, 28, 0), (0, 85, 0), 57),
          "钢，油漆面层，深灰")

    # ---- metallic silver connector between gearbox and motor body ----
    paint(cyl(m, "银色连接环_Ø59x5", (0, 85, 0), (0, 90, 0), 59), "铝")

    # ---- motor body: 57 mm, 75 mm long ----
    paint(cyl(m, "电机体_Ø57", (0, 90, 0), (0, 154, 0), 57),
          "钢，油漆面层，深灰")

    # ---- rear end cap (same color as the motor) + junction box ----
    paint(cyl(m, "电机后盖_Ø57x8", (0, 154, 0), (0, 162, 0), 57),
          "钢，油漆面层，深灰")
    for dx, dz in ((20, 0), (-20, 0), (0, 20), (0, -20)):
        paint(cyl(m, "后盖螺钉", (dx, 156, dz), (dx, 159, dz), 4),
              "钢，镀锌")
    paint(box(m, "接线盒", 44, 40, 32, 0, 122, 52.5),
          "塑料，不透明的黑色")

    # ---- black rubber cable on the rear cap, wrapping three wires ----
    paint(cyl(m, "橡胶电缆_Ø8", (0, 158, -28.5), (0, 158, -62), 8),
          "橡胶，黑色")
    paint(cyl(m, "线芯_红", (0, 158, -62), (-8, 158, -88), 2.6),
          "钢，油漆面层，红色")
    paint(cyl(m, "线芯_黑", (0, 158, -62), (0, 158, -90), 2.6),
          "塑料，不透明的黑色")
    paint(cyl(m, "线芯_蓝", (0, 158, -62), (8, 158, -88), 2.6),
          "钢，油漆面层，蓝色")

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
