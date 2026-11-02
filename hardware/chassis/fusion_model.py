# -*- coding: utf-8 -*-
"""
Vineyard chassis v0.7 - Fusion 360 API model generator.

Run through CodexBridge:
  python3 tools/fusion_client.py --file hardware/chassis/fusion_model.py

Includes real 4040/2020 T-slot profiles, corner brackets, fasteners,
electronics tray/standoffs, a fully enclosed battery cradle with secondary
tethers, a circular mid-mounted mower deck, tapped-end + bracket joint hardware,
UCP204 pivots, detailed clevis pins, and low-profile dual RTK antennas.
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
    frame_l, frame_w, rail = 800.0, 380.0, 40.0
    wheelbase, track, wheel_d, wheel_w = 600.0, 440.0, 125.0, 40.0
    rail_z, rail_top, ground = 155.0, 175.0, 135.0
    axle_z = wheel_d / 2.0  # 62.5
    deck_z = 235.0
    pps_od, pps_len = 67.0, 150.0
    motor_od = 57.0

    # ---- 4040 frame ----
    frame = new_component("01_Frame_4040")
    p4040(frame, "侧梁_L", (-400, -170, rail_z), (400, -170, rail_z))
    p4040(frame, "侧梁_R", (-400, 170, rail_z), (400, 170, rail_z))
    for x, nm in ((-380, "端梁_后"), (380, "端梁_前")):
        p4040(frame, nm, (x, -150, rail_z), (x, 150, rail_z))
    for x, nm in ((-300, "轴位横梁_后"), (300, "轴位横梁_前")):
        p4040(frame, nm, (x, -150, rail_z), (x, 150, rail_z))
    p4040(frame, "电池托梁", (-250, -150, rail_z), (-250, 150, rail_z))
    p4040(frame, "前悬臂支点横梁", (180, -150, rail_z), (180, 150, rail_z))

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
    box(mounts, "电池托盘_3mm", 200, 280, 3, -270, 0, 103.5)
    for x in (-350, -190):
        p2020(mounts, "电池吊架横撑", (x, -150, 200), (x, 150, 200))
        for sy in (-1, 1):
            box(mounts, "电池横撑立柱", 20, 20, 15, x, sy * 154, 182.5)
        for y in (-135, 135):
            box(mounts, "电池吊架", 12, 12, 85, x, y, 147.5)

    # ---- visible connection brackets and fasteners ----
    cons = new_component("10_Connectors")
    # Tapped-end connections: cross members threaded M8/M6, through-bolted from
    # the side-rail slot. No corner brackets needed at these end joints.
    for x in (-380, -300, -250, 300, 380):
        for sy in (-1, 1):
            cyl(cons, "M8端攻丝螺栓", (x, sy * 184, rail_z),
                (x, sy * 190, rail_z), 12)
    for x in (-300, 300):
        for sy in (-1, 1):
            cyl(cons, "M6端攻丝螺栓", (x, sy * 146, deck_z),
                (x, sy * 150, deck_z), 9)
    # Posts: tap M6 at post ends and through-bolt into rails/deck rails
    for x in (-310, 310):
        for y in (-140, 140):
            cyl(cons, "立柱M6上端", (x, y, 220), (x, y, 225), 9)
            cyl(cons, "立柱M6下端", (x, y, 170), (x, y, 175), 9)
    # Battery support bars -> posts: small brackets (slot-to-slot, no tapping)
    for x in (-350, -190):
        for sy in (-1, 1):
            box(cons, "电池横撑角件", 30, 6, 4, x, sy * 154, 190)
            cyl(cons, "电池横撑M6", (x, sy * 154, 191.5), (x, sy * 154, 195.5), 10)
    # Deck support bars -> side rails: small brackets (mid-span connection)
    for x in (-140, 140):
        for sy in (-1, 1):
            box(cons, "刀盘横梁角件", 30, 6, 4, x, sy * 154, 130)
            cyl(cons, "刀盘横梁M6", (x, sy * 154, 131.5), (x, sy * 154, 135.5), 10)

    # ---- wheels ----
    wheels = new_component("03_Wheels")
    for x, rear in ((-300, "后"), (300, "前")):
        for y, side in ((-220, "L"), (220, "R")):
            cyl(wheels, "轮_%s%s" % (rear, side),
                (x, y - wheel_w / 2, axle_z), (x, y + wheel_w / 2, axle_z),
                wheel_d)
            cyl(wheels, "轮毂_%s%s" % (rear, side),
                (x, y - 23, axle_z), (x, y + 23, axle_z), 40)

    # ---- motors / PPS pods ----
    motors = new_component("04_Motors_PPS")
    for x, rear in ((-300, "后"), (300, "前")):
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

    def pin_kit(tag, x, z, half_len, dia):
        for sy in (-1, 1):
            cyl(susp, tag + "_青铜衬套", (x, sy * (half_len - 8), z),
                (x, sy * (half_len - 8) + sy * 6, z), dia + 4)
            cyl(susp, tag + "_R形销", (x, sy * half_len, z),
                (x, sy * half_len, z + 8), 3)

    box(susp, "前摇摆横梁", 30, 440, 30, 300, 0, axle_z)
    cyl(susp, "中央纵向枢轴", (260, 0, axle_z), (340, 0, axle_z), 20)
    box(susp, "枢轴座_L", 20, 30, 30, 260, 0, axle_z)
    box(susp, "枢轴座_R", 20, 30, 30, 340, 0, axle_z)
    # standard pillow block bearing units on the walking beam
    for x in (260, 340):
        box(susp, "UCP204底座", 36, 44, 12, x, 0, 56)
        cyl(susp, "UCP204轴承座", (x - 14, 0, axle_z), (x + 14, 0, axle_z), 50)
    # chassis-side clevis for the central swing arm
    box(susp, "摇臂车架耳板_L", 30, 5, 40, 180, -20, 175)
    box(susp, "摇臂车架耳板_R", 30, 5, 40, 180, 20, 175)
    cyl(susp, "摇臂车架销", (180, -27, 175), (180, 27, 175), 12)
    pin_kit("摇臂车架", 180, 175, 27, 12)
    box(susp, "摇臂加强板", 80, 80, 5, 180, 0, 177.5)
    p4040(susp, "中央摇臂_4040", (180, 0, 170), (300, 0, 67.5))
    # beam-side clevis
    box(susp, "摇臂横梁耳板_L", 40, 5, 40, 300, -20, axle_z)
    box(susp, "摇臂横梁耳板_R", 40, 5, 40, 300, 20, axle_z)
    cyl(susp, "摇臂横梁销", (300, -27, axle_z), (300, 27, axle_z), 12)
    pin_kit("摇臂横梁", 300, axle_z, 27, 12)
    # coil-over upper/lower clevis
    box(susp, "避震上耳板_L", 30, 5, 30, 220, -18, 175)
    box(susp, "避震上耳板_R", 30, 5, 30, 220, 18, 175)
    cyl(susp, "避震上销", (220, -24, 175), (220, 24, 175), 10)
    pin_kit("避震上", 220, 175, 24, 10)
    cyl(susp, "线圈避震", (220, 0, 175), (280, 0, 90), 25, 0.9)
    box(susp, "避震下耳板_L", 30, 5, 30, 280, -18, 90)
    box(susp, "避震下耳板_R", 30, 5, 30, 280, 18, 90)
    cyl(susp, "避震下销", (280, -24, 90), (280, 24, 90), 10)
    pin_kit("避震下", 280, 90, 24, 10)
    # torque link with clevis at both ends
    box(susp, "拉杆上耳板_L", 24, 5, 26, 230, -16, 175)
    box(susp, "拉杆上耳板_R", 24, 5, 26, 230, 16, 175)
    cyl(susp, "拉杆上销", (230, -22, 175), (230, 22, 175), 10)
    pin_kit("拉杆上", 230, 175, 22, 10)
    cyl(susp, "M8扭矩拉杆", (230, 0, 175), (320, 0, axle_z), 8)
    box(susp, "拉杆下耳板_L", 30, 5, 30, 320, -16, axle_z)
    box(susp, "拉杆下耳板_R", 30, 5, 30, 320, 16, axle_z)
    cyl(susp, "拉杆下销", (320, -22, axle_z), (320, 22, axle_z), 10)
    pin_kit("拉杆下", 320, axle_z, 22, 10)
    cyl(susp, "扭矩拉杆杆端_上", (230, 0, 170), (230, 0, 180), 16)
    cyl(susp, "扭矩拉杆杆端_下", (320, 0, axle_z - 5), (320, 0, axle_z + 5), 16)

    # ---- rear fixed axle ----
    rear = new_component("06_Rear_Fixed_Axle")
    box(rear, "后固定横梁", 30, 440, 30, -300, 0, axle_z)
    for y in (-160, 160):
        box(rear, "后固定座", 40, 30, 72.5, -300, y, (ground + axle_z) / 2.0)
        cyl(rear, "后轴固定螺栓", (-300, y, 135), (-300, y, 139), 12)
        cyl(rear, "后轴固定螺栓", (-300, y, axle_z - 2), (-300, y, axle_z + 2), 12)

    # ---- battery ----
    battery = new_component("07_Battery")
    box(battery, "电池包_24V", 160, 240, 80, -270, 0, 145)
    # enclosure: 4 walls + lid + 2 steel straps
    box(battery, "电池箱壁_前", 3, 260, 86, -360, 0, 148)
    box(battery, "电池箱壁_后", 3, 260, 86, -180, 0, 148)
    box(battery, "电池箱壁_L", 180, 3, 86, -270, -130, 148)
    box(battery, "电池箱壁_R", 180, 3, 86, -270, 130, 148)
    box(battery, "电池箱盖", 180, 260, 3, -270, 0, 192.5)
    for x in (-350, -190):
        box(battery, "电池钢带", 20, 264, 2, x, 0, 195)
        for sy in (-1, 1):
            cyl(battery, "电池二次防脱钢索", (x, sy * 130, 195),
                (x, sy * 168, 165), 3)
    box(battery, "电池熔断器", 20, 30, 25, -175, 115, 150)

    # ---- electronics ----
    elec = new_component("08_Electronics")
    box(elec, "电控盒", 180, 200, 80, 0, 0, 285)
    box(elec, "IMU", 30, 30, 10, 0, 0, 250)
    cyl(elec, "急停按钮", (-200, 0, 245), (-200, 0, 265), 30)

    # ---- mid-mounted mower deck (blade-bar type) ----
    mower = new_component("11_MowerDeck")
    deck_env = cyl(mower, "圆形刀盘壳", (0, 0, 35), (0, 0, 125), 340, 0.22)
    try:
        deck_env.opacity = 0.22
    except Exception:
        pass
    cyl(mower, "刀盘底板", (0, 0, 33.5), (0, 0, 36.5), 300)
    cyl(mower, "刀盘顶板", (0, 0, 121.5), (0, 0, 124.5), 300)
    # robust blade bar with swinging flails
    box(mower, "刀条", 300, 40, 10, 0, 0, 55)
    cyl(mower, "刀条中心毂", (0, 0, 45), (0, 0, 65), 80)
    for x in (-120, 120):
        box(mower, "甩刀", 60, 30, 6, x, 0, 55)
    box(mower, "侧排草口", 60, 100, 40, 185, 190, 80)
    # vertical deck motor and universal mounting plate
    cyl(mower, "刀盘电机", (0, 0, 130), (0, 0, 210), 70)
    box(mower, "刀盘电机安装板", 140, 140, 8, 0, 0, 130)
    for x in (-50, 50):
        for y in (-50, 50):
            cyl(mower, "刀盘电机M6", (x, y, 134), (x, y, 138), 8)
    # deck support crossbars and four adjustable hangers
    for x in (-140, 140):
        p2020(mower, "刀盘承重横梁", (x, -150, 130), (x, 150, 130))
        for y in (-145, 145):
            box(mower, "刀盘挂架", 20, 20, 10, x, y, 130)
            cyl(mower, "刀盘挂架销", (x - 25, y, 130), (x + 25, y, 130), 8)
    # anti-scalp rollers
    for x in (-140, 140):
        for y in (-140, 140):
            cyl(mower, "防蹭滚轮", (x, y - 25, 40), (x, y + 25, 40), 40)
    box(mower, "前保险杠", 20, 320, 40, 410, 0, 140)
    box(mower, "后保险杠", 20, 320, 40, -410, 0, 140)

    # ---- dual RTK course antennas ----
    rtk = new_component("13_RTK_Antennas")
    for x, tag in ((-350, "后"), (350, "前")):
        p2020(rtk, "RTK天线横梁%s" % tag, (x, -150, 235), (x, 150, 235))
        box(rtk, "天线底座%s" % tag, 40, 40, 8, x, 0, 249)
        cyl(rtk, "扼流圈地网%s" % tag, (x, 0, 246), (x, 0, 264), 140)
        cyl(rtk, "RTK天线%s" % tag, (x, 0, 264), (x, 0, 299), 60)
        cyl(rtk, "天线馈线%s" % tag, (x, 20, 246), (x, 20, 280), 4)

    # ---- estimated center of gravity marker ----
    cg = new_component("12_CG_Marker")
    box(cg, "估算重心CG", 20, 20, 20, -70, 0, 120)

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
