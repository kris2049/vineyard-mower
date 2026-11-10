# -*- coding: utf-8 -*-
"""
7201B DB (back-to-back, P5, nylon cage, 2RS, medium preload) bearing pair.

Run through CodexBridge:
  python3 tools/fusion_client.py --file hardware/chassis/fusion_bearing_model.py

Two modes:
  1. If `hardware/chassis/imports/bearing_7201B.step` exists (downloaded from
     CADENAS / TraceParts / GrabCAD / a vendor site), it is imported and a
     second instance is placed back-to-back (DB) against it.
  2. Otherwise a parametric fallback pair is built (two 12x32x10 rings with
     a nylon-cage ring, back-to-back, medium preload noted in the name).
"""

import os
import math

import adsk.core
import adsk.fusion

MM = 0.1
app = adsk.core.Application.get()

IMPORT_PATH = "/Users/zjz/vineyard-mower/hardware/chassis/imports/bearing_7201B.step"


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


def build_parametric_pair(root):
    """Fallback: two back-to-back rings with nylon-cage rings."""
    comp = root.occurrences.addNewComponent(adsk.core.Matrix3D.create()).component
    comp.name = "7201B_DB_P5_参数化"
    for base, tag in ((0, "1"), (10, "2")):
        paint(tube(comp, "外圈_%s" % tag,
                   (0, base, 0), (0, base + 10, 0), 32, 26.5),
              "不锈钢，拉丝")
        paint(tube(comp, "尼龙保持架_%s" % tag,
                   (0, base + 1.5, 0), (0, base + 8.5, 0), 24, 20),
              "尼龙 6/6")
        paint(tube(comp, "内圈_%s" % tag,
                   (0, base, 0), (0, base + 10, 0), 20, 12),
              "不锈钢，拉丝")
    return comp


def build():
    for d in list(app.documents):
        if d.name == "无标题" or d.name.startswith("7201B"):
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

    imported = None
    if os.path.exists(IMPORT_PATH):
        holder = root.occurrences.addNewComponent(
            adsk.core.Matrix3D.create())
        holder.component.name = "7201B_单列_导入"
        try:
            opts = app.importManager.createSTEPImportOptions(IMPORT_PATH)
            app.importManager.importToTarget2(opts, holder.component)
            # second instance, flipped 180 deg (back-to-back) at +10 mm
            m = adsk.core.Matrix3D.create()
            m.setWithCoordinateSystem(
                V(0, 10, 0), V(1, 0, 0), V(0, -1, 0), V(0, 0, -1))
            root.occurrences.addExistingComponent(holder.component, m)
            imported = True
        except Exception:
            imported = False

    if not imported:
        comp = build_parametric_pair(root)
        comp.name = "7201B_DB_P5_2RS_参数化"

    try:
        app.activeViewport.fit()
    except Exception:
        pass

    return {
        "document": doc.name,
        "imported": bool(imported),
        "components": root.occurrences.count,
    }


result = build()
