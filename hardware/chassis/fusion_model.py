# -*- coding: utf-8 -*-
"""
Vineyard chassis v0.3 - Fusion 360 API model generator.

Run through CodexBridge:
  python3 tools/fusion_client.py --file hardware/chassis/fusion_model.py

Includes real 4040/2020 T-slot profiles, corner brackets, fasteners,
electronics tray/standoffs, and a supported battery cradle.
Coordinate system: X = forward, Y = left, Z = up. Units in this script are mm.
Fusion API geometry values are cm, so every dimension is converted by MM.
"""

import math
import traceback

import adsk.core
import adsk.fusion

MM = 0.1
app = adsk.core.Application.get()
ui = app.userInterface


def V(x, y, z):
    return adsk.core.Vector3D.create(x * MM, y * MM, z * MM)


def P(x, y, z):
    return adsk.core.Point3D.create(x * MM, y * MM, z * MM)


def new_component(name):
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    comp = occ.component
    comp.name = name
    return comp


def move_body(comp, body, matrix):
    coll = adsk.core.ObjectCollection.create()
    coll.add(body)
    move_input = comp.features.moveFeatures.createInput2(coll)
    if not move_input.defineAsFreeMove(matrix):
        raise RuntimeError("defineAsFreeMove failed for " + body.name)
    comp.features.moveFeatures.add(move_input)


def box(comp, name, sx, sy, sz, cx, cy, cz):
    """Axis-aligned box, dimensions/position in mm, cz is center height."""
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.sketchCurves.sketchLines.addTwoPointRectangle(
        P(cx - sx / 2.0, cy - sy / 2.0, 0),
        P(cx + sx / 2.0, cy + sy / 2.0, 0),
    )
    ext = comp.features.extrudeFeatures.addSimple(
        sk.profiles.item(0),
        adsk.core.ValueInput.createByReal(sz * MM),
        adsk.fusion.FeatureOperations.NewBodyFeatureOperation,
    )
    body = ext.bodies.item(0)
    body.name = name
    m = adsk.core.Matrix3D.create()
    m.translation = V(0, 0, cz - sz / 2.0)
    move_body(comp, body, m)
    sk.isVisible = False
    return body


def cyl(comp, name, p1, p2, dia, opacity=None):
    """Cylinder between two mm-space points."""
    a = P(*p1)
    b = P(*p2)
    d = adsk.core.Vector3D.create(b.x - a.x, b.y - a.y, b.z - a.z)
    length = d.length
    if length < 1e-6:
        raise ValueError("zero-length cylinder: " + name)
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.sketchCurves.sketchCircles.addByCenterRadius(
        adsk.core.Point3D.create(0, 0, 0), dia * MM / 2.0
    )
    ext = comp.features.extrudeFeatures.addSimple(
        sk.profiles.item(0),
        adsk.core.ValueInput.createByReal(length),
        adsk.fusion.FeatureOperations.NewBodyFeatureOperation,
    )
    body = ext.bodies.item(0)
    body.name = name

    w = adsk.core.Vector3D.create(d.x, d.y, d.z)
    w.normalize()
    ref = V(1, 0, 0) if abs(w.x) < 0.9 else V(0, 1, 0)
    dot = ref.x * w.x + ref.y * w.y + ref.z * w.z
    u = adsk.core.Vector3D.create(
        ref.x - dot * w.x, ref.y - dot * w.y, ref.z - dot * w.z
    )
    u.normalize()
    v = w.crossProduct(u)
    v.normalize()
    m = adsk.core.Matrix3D.create()
    m.setWithCoordinateSystem(a, u, v, w)
    move_body(comp, body, m)
    if opacity is not None:
        try:
            body.opacity = opacity
        except Exception:
            pass
    sk.isVisible = False
    return body


def slot_profile_points(size, throat_half, throat_depth, cavity_half, cavity_depth):
    """Closed polygon for a square aluminium extrusion with 4 T-slots."""
    h = size / 2.0
    return [
        # top edge, right -> left
        (h, h), (throat_half, h), (throat_half, h - throat_depth),
        (cavity_half, h - throat_depth), (cavity_half, h - cavity_depth),
        (-cavity_half, h - cavity_depth), (-cavity_half, h - throat_depth),
        (-throat_half, h - throat_depth), (-throat_half, h), (-h, h),
        # left edge, top -> bottom
        (-h, throat_half), (-h + throat_depth, throat_half),
        (-h + throat_depth, cavity_half), (-h + cavity_depth, cavity_half),
        (-h + cavity_depth, -cavity_half), (-h + throat_depth, -cavity_half),
        (-h + throat_depth, -throat_half), (-h, -throat_half), (-h, -h),
        # bottom edge, left -> right
        (-throat_half, -h), (-throat_half, -h + throat_depth),
        (-cavity_half, -h + throat_depth), (-cavity_half, -h + cavity_depth),
        (cavity_half, -h + cavity_depth), (cavity_half, -h + throat_depth),
        (throat_half, -h + throat_depth), (throat_half, -h), (h, -h),
        # right edge, bottom -> top
        (h, -throat_half), (h - throat_depth, -throat_half),
        (h - throat_depth, -cavity_half), (h - cavity_depth, -cavity_half),
        (h - cavity_depth, cavity_half), (h - throat_depth, cavity_half),
        (h - throat_depth, throat_half), (h, throat_half),
    ]


def profile_body(comp, name, p1, p2, size, throat_half, throat_depth,
                 cavity_half, cavity_depth):
    """Extrude a T-slot profile between two mm-space points."""
    a, b = P(*p1), P(*p2)
    d = adsk.core.Vector3D.create(b.x - a.x, b.y - a.y, b.z - a.z)
    length = d.length
    if length < 1e-6:
        raise ValueError("zero-length profile: " + name)
    sk = comp.sketches.add(comp.xYConstructionPlane)
    pts = slot_profile_points(size, throat_half, throat_depth,
                              cavity_half, cavity_depth)
    lines = sk.sketchCurves.sketchLines
    for i, (x, y) in enumerate(pts):
        nx, ny = pts[(i + 1) % len(pts)]
        lines.addByTwoPoints(P(x, y, 0), P(nx, ny, 0))
    if sk.profiles.count != 1:
        raise RuntimeError("%s: expected 1 profile, got %d" % (name, sk.profiles.count))
    ext = comp.features.extrudeFeatures.addSimple(
        sk.profiles.item(0),
        adsk.core.ValueInput.createByReal(length),
        adsk.fusion.FeatureOperations.NewBodyFeatureOperation,
    )
    body = ext.bodies.item(0)
    body.name = name
    w = adsk.core.Vector3D.create(d.x, d.y, d.z)
    w.normalize()
    ref = V(1, 0, 0) if abs(w.x) < 0.9 else V(0, 1, 0)
    dot = ref.x * w.x + ref.y * w.y + ref.z * w.z
    u = adsk.core.Vector3D.create(ref.x - dot * w.x,
                                  ref.y - dot * w.y,
                                  ref.z - dot * w.z)
    u.normalize()
    v = w.crossProduct(u)
    v.normalize()
    m = adsk.core.Matrix3D.create()
    m.setWithCoordinateSystem(a, u, v, w)
    move_body(comp, body, m)
    sk.isVisible = False
    return body


def p4040(comp, name, p1, p2):
    return profile_body(comp, name, p1, p2, 40, 4, 6, 6, 12)


def p2020(comp, name, p1, p2):
    return profile_body(comp, name, p1, p2, 20, 3, 3, 3.5, 5)


def add_params():
    values = [
        ("frame_length", "700 mm", "主框长"),
        ("frame_width", "380 mm", "主框宽"),
        ("wheelbase", "500 mm", "轴距"),
        ("track", "440 mm", "轮距"),
        ("wheel_dia", "125 mm", "轮径"),
        ("ground_clearance", "135 mm", "4040 下沿离地"),
        ("deck_height", "245 mm", "电控平台顶面高度"),
        ("pps_od", "67 mm", "PPS 筒外径"),
    ]
    warnings = []
    for name, value, comment in values:
        try:
            design.userParameters.add(
                name,
                adsk.core.ValueInput.createByString(value),
                "mm",
                comment,
            )
        except Exception as exc:
            warnings.append("%s: %s" % (name, exc))
    return warnings


def build():
    # New design document.
    doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    try:
        design = adsk.fusion.Design.cast(app.activeProduct)
        design.unitsManager.defaultLengthUnits = "mm"
    except Exception:
        design = adsk.fusion.Design.cast(app.activeProduct)
    global root
    root = design.rootComponent
    warnings = add_params()

    # Dimensions
    frame_l, frame_w, rail = 700.0, 380.0, 40.0
    wheelbase, track, wheel_d, wheel_w = 500.0, 440.0, 125.0, 40.0
    rail_z, rail_top, ground = 155.0, 175.0, 135.0
    axle_z = wheel_d / 2.0  # 62.5
    deck_z = 235.0
    pps_od, pps_len = 67.0, 150.0
    motor_od = 57.0

    # ---- 4040 frame ----
    frame = new_component("01_Frame_4040")
    p4040(frame, "侧梁_L", (-350, -170, rail_z), (350, -170, rail_z))
    p4040(frame, "侧梁_R", (-350, 170, rail_z), (350, 170, rail_z))
    for x, nm in ((-330, "端梁_后"), (330, "端梁_前")):
        p4040(frame, nm, (x, -150, rail_z), (x, 150, rail_z))
    for x, nm in ((-250, "轴位横梁_后"), (250, "轴位横梁_前")):
        p4040(frame, nm, (x, -150, rail_z), (x, 150, rail_z))
    p4040(frame, "电池托梁", (0, -150, rail_z), (0, 150, rail_z))

    # ---- 2020 electronics deck ----
    deck = new_component("02_Deck_2020")
    p2020(deck, "平台纵梁_L", (-310, -140, deck_z), (310, -140, deck_z))
    p2020(deck, "平台纵梁_R", (-310, 140, deck_z), (310, 140, deck_z))
    p2020(deck, "平台横梁_后", (-300, -130, deck_z), (-300, 130, deck_z))
    p2020(deck, "平台横梁_前", (300, -130, deck_z), (300, 130, deck_z))
    for x in (-310, 310):
        for y in (-140, 140):
            p2020(deck, "立柱", (x, y, 175), (x, y, 225))

    # ---- trays, standoffs and battery cradle ----
    mounts = new_component("09_Mounts")
    box(mounts, "电控托盘_3mm", 580, 260, 3, 0, 0, 228.5)
    for x in (-80, 80):
        for y in (-80, 80):
            cyl(mounts, "电控支柱", (x, y, 230), (x, y, 245), 10)
    box(mounts, "电池托盘_3mm", 200, 280, 3, 0, 0, 58.5)
    for x in (-80, 80):
        p2020(mounts, "电池吊架横撑", (x, -150, 130), (x, 150, 130))
        for y in (-120, 120):
            box(mounts, "电池吊架", 12, 12, 60, x, y, 90)

    # ---- visible connection brackets and fasteners ----
    cons = new_component("10_Connectors")
    for sx in (-1, 1):
        for sy in (-1, 1):
            box(cons, "4040角件_X", 60, 8, 5, sx * 280, sy * 154, rail_z)
            box(cons, "4040角件_Y", 8, 60, 5, sx * 314, sy * 120, rail_z)
            for bx, by in ((sx * 280, sy * 154), (sx * 314, sy * 120)):
                cyl(cons, "M6螺栓头", (bx, by, rail_z + 2.5),
                    (bx, by, rail_z + 6.5), 10)
    for x in (-250, 0, 250):
        for sy in (-1, 1):
            box(cons, "横梁连接件", 50, 8, 5, x, sy * 154, rail_z)
            cyl(cons, "M6螺栓头", (x, sy * 154, rail_z + 2.5),
                (x, sy * 154, rail_z + 6.5), 10)
    for x in (-300, 300):
        for y in (-140, 140):
            box(cons, "2020角件_X", 30, 6, 3, x, y, deck_z)
            box(cons, "2020角件_Y", 6, 30, 3, x, y, deck_z)
            cyl(cons, "M5螺栓头", (x, y, deck_z + 1.5),
                (x, y, deck_z + 4.5), 8)
    for x in (-310, 310):
        for y in (-140, 140):
            box(cons, "2020立柱角件", 20, 6, 3, x, y, 200)
            cyl(cons, "M5螺栓头", (x, y, 201.5), (x, y, 204.5), 8)
    for x in (-80, 80):
        for sy in (-1, 1):
            box(cons, "电池横撑角件", 30, 6, 4, x, sy * 154, 130)

    # ---- wheels ----
    wheels = new_component("03_Wheels")
    for x, rear in ((-250, "后"), (250, "前")):
        for y, side in ((-220, "L"), (220, "R")):
            cyl(wheels, "轮_%s%s" % (rear, side),
                (x, y - wheel_w / 2, axle_z), (x, y + wheel_w / 2, axle_z),
                wheel_d)
            cyl(wheels, "轮毂_%s%s" % (rear, side),
                (x, y - 23, axle_z), (x, y + 23, axle_z), 40)

    # ---- motors / PPS pods ----
    motors = new_component("04_Motors_PPS")
    for x, rear in ((-250, "后"), (250, "前")):
        for y, side in ((-220, "L"), (220, "R")):
            s = -1 if y < 0 else 1
            # PPS shell: 150 mm long, outer 67 mm, translucent if supported
            cyl(motors, "PPS_%s%s" % (rear, side),
                (x, s * 55, axle_z), (x, s * 205, axle_z), pps_od, 0.32)
            # gearbox 63 mm, motor body 75 mm
            cyl(motors, "减速器_%s%s" % (rear, side),
                (x, s * 137, axle_z), (x, s * 200, axle_z), motor_od)
            cyl(motors, "电机体_%s%s" % (rear, side),
                (x, s * 62, axle_z), (x, s * 137, axle_z), motor_od)
            # Ø12 shaft from gearbox face to wheel hub
            cyl(motors, "输出轴_%s%s" % (rear, side),
                (x, s * 200, axle_z), (x, s * 220, axle_z), 12)

    # ---- front walking beam and passive suspension ----
    susp = new_component("05_Front_Suspension")
    box(susp, "前摇摆横梁", 30, 440, 30, 250, 0, axle_z)
    cyl(susp, "中央纵向枢轴", (210, 0, axle_z), (290, 0, axle_z), 20)
    box(susp, "枢轴座_L", 20, 30, 30, 210, 0, axle_z)
    box(susp, "枢轴座_R", 20, 30, 30, 290, 0, axle_z)
    cyl(susp, "中央摇臂", (130, 0, 175), (250, 0, axle_z), 20)
    cyl(susp, "线圈避震", (170, 0, 175), (230, 0, 90), 25, 0.9)
    cyl(susp, "M8扭矩拉杆", (180, 0, 175), (250, 0, axle_z), 8)

    # ---- rear fixed axle ----
    rear = new_component("06_Rear_Fixed_Axle")
    box(rear, "后固定横梁", 30, 440, 30, -250, 0, axle_z)
    for y in (-160, 160):
        box(rear, "后固定座", 40, 30, 72.5, -250, y, (ground + axle_z) / 2.0)

    # ---- battery ----
    battery = new_component("07_Battery")
    box(battery, "电池包_24V", 160, 240, 60, 0, 0, 90)

    # ---- electronics ----
    elec = new_component("08_Electronics")
    box(elec, "电控盒", 180, 200, 80, 0, 0, 285)
    box(elec, "IMU", 30, 30, 10, 0, 0, 250)
    cyl(elec, "急停按钮", (-200, 0, 245), (-200, 0, 265), 30)

    # Fit model in viewport
    try:
        app.activeViewport.fit()
    except Exception:
        pass

    return {
        "document": doc.name,
        "components": root.occurrences.count,
        "bodies": sum(root.occurrences.item(i).component.bRepBodies.count
                      for i in range(root.occurrences.count)),
        "parameter_warnings": warnings,
    }


result = build()
