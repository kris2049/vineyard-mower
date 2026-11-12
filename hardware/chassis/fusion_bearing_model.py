# -*- coding: utf-8 -*-
"""
7201B DB pair (back-to-back, P5, light preload, OPEN type, nylon cage).

Run through CodexBridge:
  python3 tools/fusion_client.py --file hardware/chassis/fusion_bearing_model.py

Two modes:
  1. If `hardware/chassis/imports/bearing_7201B.step` exists (a VERIFIED
     manufacturer STEP), it is imported and a second instance is placed
     back-to-back (DB, broad load faces outward) against it.
  2. Otherwise a parametric pair is built from published FAG/SKF data:
     - FAG 7201-B-XL-TVP (open): d=12, D=32, B=10, r=0.6/r1=0.3,
       alpha=40 deg, a=14.2;
       outer ring D1=24.63 (small shoulder) / D2=25.89 (large shoulder) /
       D3=28.79 (snap counterbore), inner ring d1=19.76 / d2=17.02.
     - Internal geometry (not catalog-published; derived, see imports/README):
       ball pitch dia Dpw=21.4, balls Z=10 x Dw=4.763 (3/16"),
       circular raceways (groove radius Dw/2+0.03) tangent to the balls
       exactly on the 40 deg load line (single point contact),
       TVP nylon window cage (one piece: band + 10 windows),
       OPEN type: no seals, no seal grooves.
     - DB pair, faces flush, P5 tolerance class, light preload (ground for
       light preload; visually the backs touch).

Coordinate frame: bearing axis along +Y, load face (large shoulders) of the
first bearing at y=0, second bearing at y=20; backs touch at y=10.
"""

import math
import os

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


_MATERIAL_CACHE = {}


def paint(body, names):
    """Try a list of material names (first hit wins)."""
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


def revolve_poly(comp, name, segs):
    """Revolve a closed profile (mm) about the Y axis.

    segs: list of dicts:
      {"line": (r, y)}                                   - straight segment
      {"arc": {"c": (r, y), "a": (r, y), "m": (r, y), "b": (r, y)}} - arc
            from a through m to b (addByThreePoints, direction implied)
    """
    sk = comp.sketches.add(comp.xYConstructionPlane)
    lines = sk.sketchCurves.sketchLines
    first_pt = None
    prev = None
    for seg in segs:
        if "line" in seg:
            r, y = seg["line"]
            pt = adsk.core.Point3D.create(r * MM, y * MM, 0)
            if prev is None:
                first_pt = pt
            else:
                lines.addByTwoPoints(prev, pt)
            prev = pt
        else:
            c = seg["arc"]["c"]
            a = seg["arc"]["a"]
            m = seg["arc"]["m"]
            b = seg["arc"]["b"]
            start = adsk.core.Point3D.create(a[0] * MM, a[1] * MM, 0)
            mid = adsk.core.Point3D.create(m[0] * MM, m[1] * MM, 0)
            end = adsk.core.Point3D.create(b[0] * MM, b[1] * MM, 0)
            arc = sk.sketchCurves.sketchArcs.addByThreePoints(
                start, mid, end)
            if prev is None:
                first_pt = arc.startSketchPoint
            else:
                if prev.distanceTo(arc.startSketchPoint.geometry) > 1e-9:
                    lines.addByTwoPoints(prev, arc.startSketchPoint)
            prev = arc.endSketchPoint
    if prev is not None and prev.distanceTo(first_pt) > 1e-9:
        lines.addByTwoPoints(prev, first_pt)
    axis = lines.addByTwoPoints(
        adsk.core.Point3D.create(0, -1 * MM, 0),
        adsk.core.Point3D.create(0, 11 * MM, 0))
    axis.isConstruction = True
    prof = sk.profiles.item(0)
    rev_input = comp.features.revolveFeatures.createInput(
        prof, axis, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    rev_input.setAngleExtent(
        False, adsk.core.ValueInput.createByReal(2 * math.pi))
    rev = comp.features.revolveFeatures.add(rev_input)
    body = rev.bodies.item(0)
    body.name = name
    sk.isVisible = False
    return body


def sphere_at(comp, name, r_mm, y_mm, r_c_mm, ang_deg):
    """Solid ball at polar position (r_c, y, angle) around the Y axis."""
    a = math.radians(ang_deg)
    sk = comp.sketches.add(comp.xYConstructionPlane)
    cx = r_c_mm * MM
    cy = y_mm * MM
    arc = sk.sketchCurves.sketchArcs.addByCenterStartSweep(
        adsk.core.Point3D.create(cx, cy, 0),
        adsk.core.Point3D.create(cx - r_mm * MM, cy, 0),
        math.pi)
    sk.sketchCurves.sketchLines.addByTwoPoints(
        arc.startSketchPoint, arc.endSketchPoint)
    axis = sk.sketchCurves.sketchLines.addByTwoPoints(
        arc.startSketchPoint, arc.endSketchPoint)
    axis.isConstruction = True
    rev_input = comp.features.revolveFeatures.createInput(
        sk.profiles.item(0), axis,
        adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    rev_input.setAngleExtent(
        False, adsk.core.ValueInput.createByReal(2 * math.pi))
    rev = comp.features.revolveFeatures.add(rev_input)
    body = rev.bodies.item(0)
    body.name = name
    sk.isVisible = False
    if abs(ang_deg % 360.0) > 1e-9:
        m = adsk.core.Matrix3D.create()
        m.setToRotation(a, V(0, 1, 0), P(0, 0, 0))
        move_body(comp, body, m)
    return body


def cut_many(comp, target, tools):
    coll = adsk.core.ObjectCollection.create()
    for t in tools:
        coll.add(t)
    inp = comp.features.combineFeatures.createInput(target, coll)
    inp.operation = adsk.fusion.FeatureOperations.CutFeatureOperation
    comp.features.combineFeatures.add(inp)


def wedge_window(comp, s, k):
    """Wedge tool for cage window k: rectangle revolved +-14.2 deg about Y."""
    half = math.radians(14.2)
    sk = comp.sketches.add(comp.xYConstructionPlane)
    lines = sk.sketchCurves.sketchLines
    lines.addTwoPointRectangle(
        adsk.core.Point3D.create(9.0 * MM, 0, 0),
        adsk.core.Point3D.create(13.0 * MM, 5.0 * MM, 0))
    axis = lines.addByTwoPoints(
        adsk.core.Point3D.create(0, -1 * MM, 0),
        adsk.core.Point3D.create(0, 11 * MM, 0))
    axis.isConstruction = True
    rev_input = comp.features.revolveFeatures.createInput(
        sk.profiles.item(0), axis,
        adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    rev_input.setAngleExtent(
        True, adsk.core.ValueInput.createByReal(half))
    rev = comp.features.revolveFeatures.add(rev_input)
    body = rev.bodies.item(0)
    body.name = "_win_%02d" % k
    sk.isVisible = False
    # rotate by theta_k about Y, then translate so the window spans
    # local u in [2.5, 7.5] (extrude already spans y 0..5; shift center).
    m = adsk.core.Matrix3D.create()
    m.setToRotation(math.radians(360.0 * k / Z_BALLS),
                    V(0, 1, 0), P(0, 0, 0))
    ty = (_tx(5.0, s) - 2.5) - 0.0
    m.translation = V(0, ty, 0)
    move_body(comp, body, m)
    return body


# ---- 7201B geometry (mm) ----------------------------------------------------

D_BORE = 12.0
D_OD = 32.0
B_WIDTH = 10.0

# FAG 7201-B-XL-TVP published shoulder/counterbore diameters (open type)
INNER_LARGE_D = 19.76   # d1, load side
INNER_SMALL_D = 17.02   # d2, non-load side
OUTER_LARGE_D = 25.89   # D2, load side
OUTER_SMALL_D = 24.63   # D1, non-load side
OUTER_CBORE_D = 28.79   # D3, snap counterbore on non-load side

# Derived internal geometry (documented in imports/README.md)
ALPHA = math.radians(40.0)
DW = 4.763          # ball dia (3/16")
Z_BALLS = 10
DPW = 21.4          # ball pitch dia
RP = DPW / 2.0
RB = DW / 2.0       # ball radius
RG = RB + 0.03      # raceway groove radius
# raceway arc centers: contact point - RG * n (n = 40-deg load-line normal)
GC_OUT = (RP + RB * math.cos(ALPHA) - RG * math.cos(ALPHA),
          5.0 + RB * math.sin(ALPHA) - RG * math.sin(ALPHA))
GC_IN = (RP - RB * math.cos(ALPHA) + RG * math.cos(ALPHA),
         5.0 - RB * math.sin(ALPHA) + RG * math.sin(ALPHA))

CAGE_R_IN = 10.0
CAGE_R_OUT = 12.1
CAGE_U_LO = 1.9
CAGE_U_HI = 8.1


def _tx(u, s):
    """Local u in [0,10] -> global y. s=+1 bearing at y 0..10, s=-1 at 10..20."""
    return u if s > 0 else 20.0 - u


def _m(u, s):
    return _tx(u, s)


def _mirror_segs(segs, s):
    out = []
    for seg in segs:
        if "line" in seg:
            r, u = seg["line"]
            out.append({"line": (r, _m(u, s))})
        else:
            c, a, m, b = (seg["arc"]["c"], seg["arc"]["a"],
                          seg["arc"]["m"], seg["arc"]["b"])
            out.append({"arc": {
                "c": (c[0], _m(c[1], s)),
                "a": (a[0], _m(a[1], s)),
                "m": (m[0], _m(m[1], s)),
                "b": (b[0], _m(b[1], s)),
            }})
    return out


def _outer_segs():
    """Open outer ring section, local u frame, load face at u=0."""
    return [
        {"line": (D_OD / 2, 0.0)},
        {"line": (OUTER_LARGE_D / 2, 0.0)},
        {"line": (OUTER_LARGE_D / 2, 4.162)},
        {"arc": {"c": GC_OUT, "a": (OUTER_LARGE_D / 2, 4.162),
                 "m": (RP + RB * math.cos(ALPHA), 5.0 + RB * math.sin(ALPHA)),
                 "b": (OUTER_SMALL_D / 2, 6.751)}},
        {"line": (OUTER_SMALL_D / 2, 9.0)},
        {"line": (OUTER_CBORE_D / 2, 9.0)},
        {"line": (OUTER_CBORE_D / 2, 10.0)},
        {"line": (D_OD / 2, 10.0)},
    ]


def _inner_segs():
    """Inner ring section, local u frame, load face at u=0."""
    return [
        {"line": (D_BORE / 2, 10.0)},
        {"line": (INNER_SMALL_D / 2, 10.0)},
        {"line": (INNER_SMALL_D / 2, 5.977)},
        {"arc": {"c": GC_IN, "a": (INNER_SMALL_D / 2, 5.977),
                 "m": (RP - RB * math.cos(ALPHA), 5.0 - RB * math.sin(ALPHA)),
                 "b": (INNER_LARGE_D / 2, 2.760)}},
        {"line": (INNER_LARGE_D / 2, 2.0)},
        {"line": (INNER_LARGE_D / 2, 0.0)},
        {"line": (D_BORE / 2, 0.0)},
    ]


def _cage_segs():
    return [
        {"line": (CAGE_R_IN, CAGE_U_LO)},
        {"line": (CAGE_R_OUT, CAGE_U_LO)},
        {"line": (CAGE_R_OUT, CAGE_U_HI)},
        {"line": (CAGE_R_IN, CAGE_U_HI)},
    ]


def build_single(comp, prefix, s):
    """One open bearing. s=+1: y 0..10 (load face y=0); s=-1: y 10..20."""
    outer = revolve_poly(comp, "外圈_%s" % prefix, _mirror_segs(_outer_segs(), s))
    inner = revolve_poly(comp, "内圈_%s" % prefix, _mirror_segs(_inner_segs(), s))
    paint(outer, ["不锈钢，拉丝", "Steel - Satin"])
    paint(inner, ["不锈钢，拉丝", "Steel - Satin"])

    # balls
    for k in range(Z_BALLS):
        b = sphere_at(comp, "滚珠_%s_%02d" % (prefix, k + 1),
                      RB, _tx(5.0, s), RP, 360.0 * k / Z_BALLS)
        paint(b, ["不锈钢，拉丝", "Steel - Satin"])

    # TVP nylon window cage: one band, 10 windows cut in a single combine
    cage = revolve_poly(comp, "尼龙保持架_%s" % prefix,
                        _mirror_segs(_cage_segs(), s))
    tools = [wedge_window(comp, s, k) for k in range(Z_BALLS)]
    cut_many(comp, cage, tools)
    paint(cage, ["尼龙 6/6", "Nylon 6/6"])
    return [outer, inner, cage]


def build_parametric_pair(root):
    comp = root.occurrences.addNewComponent(adsk.core.Matrix3D.create()).component
    comp.name = "7201B_DB_P5_开式_轻预紧"
    build_single(comp, "1", +1)
    build_single(comp, "2", -1)
    return comp


def build():
    for d in list(app.documents):
        if (d.name == "无标题" or d.name.startswith("7201B")
                or d.name.startswith("Bearing7201B")):
            try:
                d.close(False)
            except Exception:
                pass
    doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    globals()["_BUILT_DOC"] = doc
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
            m = adsk.core.Matrix3D.create()
            m.setWithCoordinateSystem(
                V(0, 10, 0), V(1, 0, 0), V(0, -1, 0), V(0, 0, -1))
            root.occurrences.addExistingComponent(holder.component, m)
            imported = True
        except Exception:
            imported = False

    if not imported:
        build_parametric_pair(root)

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

# Export STEP while the document is freshly active and unsaved
# (Fusion exports a 545-byte stub if run after saveAs on this version).
STEP_PATH = "/Users/zjz/vineyard-mower/hardware/chassis/exports/Bearing7201B_DB_P5_Open.step"
try:
    active_doc = _BUILT_DOC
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
