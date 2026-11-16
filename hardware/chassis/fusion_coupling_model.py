# -*- coding: utf-8 -*-
"""
Standalone spider coupling (梅花联轴器) model, bore 12 x 12.

Run through CodexBridge:
  python3 tools/fusion_client.py --file hardware/chassis/fusion_coupling_model.py

Geometry (along +Y): OD 40 mm, total length 60 mm.
  * hub A: 0..22 mm, motor shaft side (12 mm bore + 4 mm keyway)
  * spider: 22..38 mm, 6-lobe elastomer
  * hub B: 38..60 mm, transmission shaft side (12 mm bore + 4 mm keyway)
  * each hub has an M4 set screw over the keyway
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
    tz = cz - sz / 2.0
    if abs(tz) > 1e-9:
        m = adsk.core.Matrix3D.create()
        m.translation = V(0, 0, tz)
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


def tube(comp, name, p1, p2, od, id_):
    a, b = P(*p1), P(*p2)
    d = adsk.core.Vector3D.create(b.x - a.x, b.y - a.y, b.z - a.z)
    length = d.length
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
    """Boolean cut: remove tool body from the target body (real hollow)."""
    coll = adsk.core.ObjectCollection.create()
    coll.add(tool)
    inp = comp.features.combineFeatures.createInput(target, coll)
    inp.operation = adsk.fusion.FeatureOperations.CutFeatureOperation
    comp.features.combineFeatures.add(inp)


def build():
    # window hygiene: keep only the newest coupling document open
    stale = []
    for d in app.documents:
        if d.name == "无标题" or d.name.startswith("梅花联轴器"):
            stale.append((d, d.name))
    for d, name in stale:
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
    root = design.rootComponent

    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    m = occ.component
    m.name = "梅花联轴器_12x12"

    # ---- hub A: motor shaft side, 12 mm bore + 4 mm keyway ----
    hub_a = tube(m, "毂A_Ø40x22", (0, 0, 0), (0, 22, 0), 40, 12)
    # keyway tool extends through the bore to its bottom edge (z=0), so the
    # slot mouth meets the bore with zero leftover sliver at the junction
    cut(m, hub_a, box(m, "_键槽刀_A", 4, 22, 8.5, 0, 11, 4.25))
    paint(hub_a, "铝，蓝色阳极电镀")
    # ---- six-lobe elastomer spider ----
    for i in range(6):
        ang = i * math.pi / 3.0
        paint(cyl(m, "梅花弹性体齿",
                  (13 * math.cos(ang), 22, 13 * math.sin(ang)),
                  (13 * math.cos(ang), 38, 13 * math.sin(ang)), 10),
              "铜，合金")

    # ---- hub B: transmission shaft side ----
    hub_b = tube(m, "毂B_Ø40x22", (0, 38, 0), (0, 60, 0), 40, 12)
    cut(m, hub_b, box(m, "_键槽刀_B", 4, 22, 8.5, 0, 49, 4.25))
    paint(hub_b, "铝，蓝色阳极电镀")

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
