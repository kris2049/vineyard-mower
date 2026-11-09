# -*- coding: utf-8 -*-
"""
Standalone spider coupling (梅花联轴器) model, bore 12 x 12.

Run through CodexBridge:
  python3 tools/fusion_client.py --file hardware/chassis/fusion_coupling_model.py

Geometry (along +Y): OD 30 mm, total length 40 mm.
  * hub A: 0..15 mm, clamps the motor shaft (12 mm bore, M4 clamp screw)
  * spider: 15..25 mm, 6-lobe elastomer
  * hub B: 25..40 mm, clamps the transmission shaft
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


def tube(comp, name, p1, p2, od, id_):
    a, b = P(*p1), P(*p2)
    d = adsk.core.Vector3D.create(b.x - a.x, b.y - a.y, b.z - a.z)
    length = d.length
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
    m.name = "梅花联轴器_12x12"

    # ---- hub A: clamps the motor shaft ----
    paint(tube(m, "毂A_Ø30x15", (0, 0, 0), (0, 15, 0), 30, 12),
          "铝，蓝色阳极电镀")
    paint(cyl(m, "毂A夹紧螺钉_M4", (10, 7.5, -11), (10, 7.5, 11), 4),
          "钢，镀锌")

    # ---- six-lobe elastomer spider ----
    for i in range(6):
        ang = i * math.pi / 3.0
        paint(cyl(m, "梅花弹性体齿",
                  (8.5 * math.cos(ang), 15, 8.5 * math.sin(ang)),
                  (8.5 * math.cos(ang), 25, 8.5 * math.sin(ang)), 5),
              "铜，合金")

    # ---- hub B: clamps the transmission shaft ----
    paint(tube(m, "毂B_Ø30x15", (0, 25, 0), (0, 40, 0), 30, 12),
          "铝，蓝色阳极电镀")
    paint(cyl(m, "毂B夹紧螺钉_M4", (10, 32.5, -11), (10, 32.5, 11), 4),
          "钢，镀锌")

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
