# -*- coding: utf-8 -*-
"""
Vineyard chassis v0.11 - Fusion 360 API model generator.

Run through CodexBridge:
  python3 tools/fusion_client.py --file hardware/chassis/fusion_model.py

Window hygiene: each run closes any leftover Vineyard_Chassis / unnamed tabs,
so Fusion always shows only the newest generated document.

v0.15 changes:
  * PPS motor pods removed entirely. Motors now mount ONLY by their front
    face (4x M5 on BCD 46, same face as the output shaft): the bearing flange
    plate (72 x 8 mm) is dual-purpose - the bearing housing is welded to its
    outboard face, and the motor bolts to its inboard face. Motor body
    (gearbox 63 + motor 75) cantilevers inboard.
  * Walking beam and rear beam dropped to Z=68..98 so they pass BELOW the
    motors (motor bottom at 99). Pivot pin/lugs, swing arm, damper, torque
    links, rear post and flange bolts re-computed accordingly.
v0.13 changes:
  * Bearing cartridge now anchors to the chassis beam, not the PPS pod end
    plate: the housing (OD 44) passes through a 90 mm flange plate welded to
    it, and the flange is bolted to the beam END FACE with 2x M10. Beams are
    extended to +/-174 so their tips protrude past the pod (face at 171).
    Radial wheel load path: wheel -> shaft -> 7201B pair -> housing -> flange
    -> M10 bolts -> beam -> frame. The motor shaft and PPS pod only carry
    torque/their own weight.
v0.12 changes:
  * Wheel drive refined with a dedicated transmission shaft (传动轴):
    motor 12 mm output shaft -> 梅花联轴器 (spider coupling) -> shaft -> 7201B-2RS P4
    DB angular-contact pair -> wheel hub -> industrial clamp coupling. The
    bearing cartridge (OD 44) passes through the rim centre bore (OD 50) into
    the pneumatic tire hollow, so the wheel no longer hangs on the gearbox
    output bearing. PPS pod shortened to 144 mm (motor 75 + gearbox 63 fit).
    Shaft: 12 mm, 40Cr / stainless option documented in DESIGN.md.
v0.11 changes:
  * Real drive wheels: 255 mm pneumatic tires (78 mm wide, 1.98 kg each),
    industrial clamp coupling on a 12 mm motor shaft. Track widened to 470 mm
    so the 78 mm tires clear the 4040 side rails. Axle height = 127.5 mm.
  * 4x drive boards (140 x 100 x 40 mm) + control box + IMU + e-stop laid out
    on the 2020 electronics deck (deck raised to 252 mm, tray on top).
  * Battery: simple four-side 2020 perimeter frame hanging under the rear of
    the frame on 4 corner standoff blocks (no extra brackets, no crossbar
    through the pack).
  * Front passive rocker pivot rebuilt: the old floating "pivot blocks +
    longitudinal shaft + UCP204 pair" cluster is REMOVED. The walking beam
    now pivots on a 20 mm pin carried by a bearing block bolted under the
    front axle crossbar, plus the 4040 swing arm, coil-over and two torque
    links. Every joint has lugs, pins and R-clips.
  * Connection rules applied everywhere: profile ends either tap M8/M6 and
    through-bolt from the mating slot, or land on a physical standoff/post;
    nothing floats, nothing pierces a neighbouring body.
RTK antennas, mower deck guard/blades and CG marker cubes are intentionally
omitted from the model; plans remain in DESIGN.md.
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

# WHEELS_VISIBLE = False skips the whole 03_Wheels component, useful when
# inspecting the drive cartridge / motor mounting without wheels in the way.
WHEELS_VISIBLE = True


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


_MATERIAL_CACHE = {}


def mat(name):
    """Find a Fusion physical material by name (cached)."""
    if name in _MATERIAL_CACHE:
        return _MATERIAL_CACHE[name]
    found = None
    for lib in app.materialLibraries:
        m = lib.materials.itemByName(name)
        if m:
            found = m
            break
    _MATERIAL_CACHE[name] = found
    return found


def paint(body, name):
    """Assign a physical material (visual color) to a body; safe no-op if missing."""
    m = mat(name)
    if m is not None:
        try:
            body.material = m
        except Exception:
            pass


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


def _orient_cylinder_body(comp, body, a, b):
    """Move/rotate an extruded Z cylinder from a to b (mm space)."""
    d = adsk.core.Vector3D.create(b.x - a.x, b.y - a.y, b.z - a.z)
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


def cyl(comp, name, p1, p2, dia, opacity=None):
    """Solid cylinder between two mm-space points."""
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
    _orient_cylinder_body(comp, body, a, b)
    if opacity is not None:
        try:
            body.opacity = opacity
        except Exception:
            pass
    sk.isVisible = False
    return body


def tube(comp, name, p1, p2, od, id_, opacity=None):
    """Hollow cylinder (annular cross-section) between two mm-space points."""
    a = P(*p1)
    b = P(*p2)
    d = adsk.core.Vector3D.create(b.x - a.x, b.y - a.y, b.z - a.z)
    length = d.length
    if length < 1e-6:
        raise ValueError("zero-length tube: " + name)
    if id_ >= od:
        raise ValueError("tube inner diameter must be smaller: " + name)
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.sketchCurves.sketchCircles.addByCenterRadius(
        adsk.core.Point3D.create(0, 0, 0), od * MM / 2.0
    )
    sk.sketchCurves.sketchCircles.addByCenterRadius(
        adsk.core.Point3D.create(0, 0, 0), id_ * MM / 2.0
    )
    if sk.profiles.count < 1:
        raise RuntimeError("%s: no profiles in tube sketch" % name)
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
        adsk.fusion.FeatureOperations.NewBodyFeatureOperation,
    )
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
        raise RuntimeError("%s: expected 1 profile, got %d"
                           % (name, sk.profiles.count))
    ext = comp.features.extrudeFeatures.addSimple(
        sk.profiles.item(0),
        adsk.core.ValueInput.createByReal(length),
        adsk.fusion.FeatureOperations.NewBodyFeatureOperation,
    )
    body = ext.bodies.item(0)
    body.name = name
    _orient_cylinder_body(comp, body, a, b)
    sk.isVisible = False
    return body


def p4040(comp, name, p1, p2):
    return profile_body(comp, name, p1, p2, 40, 4, 6, 6, 12)


def p2020(comp, name, p1, p2):
    return profile_body(comp, name, p1, p2, 20, 3, 3, 3.5, 5)


def add_params(design):
    values = [
        ("frame_length", "800 mm", "主框长"),
        ("frame_width", "380 mm", "主框宽"),
        ("wheelbase", "600 mm", "轴距"),
        ("track", "470 mm", "轮距"),
        ("wheel_dia", "255 mm", "充气轮径"),
        ("wheel_width", "78 mm", "充气轮宽"),
        ("ground_clearance", "68 mm", "最低点(前后横梁下沿)离地"),
        ("deck_height", "265 mm", "电控托盘顶面高度"),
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
    # Window hygiene: close any leftover Vineyard_Chassis tabs (and unnamed
    # scratch docs) from previous runs before creating the new one, so Fusion
    # always shows only the newest generated document. Other user documents
    # are left untouched.
    stale = []
    for d in app.documents:
        if d.name == "无标题" or d.name.startswith("Vineyard_Chassis"):
            stale.append((d, d.name))
    for d, name in stale:
        try:
            d.close(False)
        except Exception:
            pass

    def apply_finishes():
        """Post-pass: paint bodies by name so each part is recognizable."""
        rules = [
            (("侧梁", "端梁", "轴位横梁", "前悬臂支点横梁", "平台纵梁", "平台横梁",
              "立柱", "电池框", "中央摇臂", "前摇摆横梁", "后固定横梁",
              "电控托盘"), "铝 6061"),
            (("枢轴耳板", "摇臂车架耳板", "摇臂横梁耳板", "避震上耳板", "避震下耳板",
              "拉杆上耳板", "拉杆下耳板", "后桥中支座", "前保险杠", "后保险杠",
              "保险杠臂", "M8扭矩拉杆", "扭矩拉杆杆端"), "钢"),
            (("线圈避震", "急停按钮"), "钢，油漆面层，红色"),
            (("电池包", "电池箱盖", "电控盒", "IMU"), "塑料，不透明的黑色"),
            (("电控托盘",), "铝 6061"),
            (("M8端攻丝螺栓", "立柱M6", "平台M6", "托盘螺栓", "电池框角螺栓",
              "电池框固定螺栓", "枢轴耳板螺栓", "摇臂耳板螺栓", "悬挂耳板螺栓",
              "后支座螺栓", "法兰梁螺栓"), "钢，镀锌"),
            (("青铜衬套",), "青铜，铸造"),
            (("R形销",), "钢，镀锌"),
        ]
        for i in range(root.occurrences.count):
            comp = root.occurrences.item(i).component
            for b in comp.bRepBodies:
                for keys, mname in rules:
                    if any(b.name.startswith(k) for k in keys):
                        paint(b, mname)
                        break

    # New design document.
    doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    design = adsk.fusion.Design.cast(
        doc.products.itemByProductType("DesignProductType"))
    try:
        design.unitsManager.defaultLengthUnits = "mm"
    except Exception:
        pass
    global root
    root = design.rootComponent
    warnings = add_params(design)

    # ---- dimensions (mm) ----
    wheelbase, track = 600.0, 470.0
    wheel_d, wheel_w = 255.0, 78.0
    axle_z = wheel_d / 2.0          # 127.5
    rail_z = 202.0                  # 4040 centerline -> spans 182..222
    rail_top, rail_bot = rail_z + 20.0, rail_z - 20.0      # 222 / 182
    deck_z = 252.0                  # 2020 centerline -> 242..262
    tray_cz = 263.5                 # 3 mm tray -> 262..265, top face 265
    pps_od, pod_in, pod_out = 67.0, 27.0, 171.0
    motor_od = 57.0
    wc = track / 2.0                # 235 wheel center
    tire_in = wc - wheel_w / 2.0    # 196
    tire_out = wc + wheel_w / 2.0   # 274
    rim_od, rim_id = 150.0, 50.0
    hub_d, hub_len = 48.0, 32.0
    coup_d, coup_len = 40.0, 24.0
    shaft_d = 12.0                 # wheel shaft / motor shaft diameter

    # ---- 4040 frame ----
    frame = new_component("01_Frame_4040")
    p4040(frame, "侧梁_L", (-400, -170, rail_z), (400, -170, rail_z))
    p4040(frame, "侧梁_R", (-400, 170, rail_z), (400, 170, rail_z))
    for x, nm in ((-380, "端梁_后"), (380, "端梁_前")):
        p4040(frame, nm, (x, -150, rail_z), (x, 150, rail_z))
    for x, nm in ((-300, "轴位横梁_后"), (300, "轴位横梁_前")):
        p4040(frame, nm, (x, -150, rail_z), (x, 150, rail_z))
    p4040(frame, "前悬臂支点横梁", (180, -150, rail_z), (180, 150, rail_z))
    # bumpers on short arms bolted/welded to the end cross members
    box(frame, "前保险杠", 20, 320, 40, 445, 0, rail_z)
    box(frame, "后保险杠", 20, 320, 40, -445, 0, rail_z)
    for sy in (-1, 1):
        box(frame, "前保险杠臂", 55, 20, 20, 407.5, sy * 120, rail_z)
        box(frame, "后保险杠臂", 55, 20, 20, -407.5, sy * 120, rail_z)

    # ---- 2020 electronics deck ----
    deck = new_component("02_Deck_2020")
    p2020(deck, "平台纵梁_L", (-310, -140, deck_z), (310, -140, deck_z))
    p2020(deck, "平台纵梁_R", (-310, 140, deck_z), (310, 140, deck_z))
    p2020(deck, "平台横梁_后", (-300, -130, deck_z), (-300, 130, deck_z))
    p2020(deck, "平台横梁_前", (300, -130, deck_z), (300, 130, deck_z))
    for x in (-310, 310):
        for y in (-140, 140):
            p2020(deck, "立柱", (x, y, rail_top), (x, y, deck_z - 10))

    # ---- wheels: pneumatic tire + rim + hub + clamp coupling ----
    if WHEELS_VISIBLE:
        wheels = new_component("03_Wheels")
        for x, rear in ((-300, "后"), (300, "前")):
            for s, side in ((-1, "L"), (1, "R")):
                tag = "%s%s" % (rear, side)
                paint(tube(wheels, "轮胎_%s" % tag,
                     (x, s * tire_in, axle_z), (x, s * tire_out, axle_z),
                     wheel_d, rim_od), "橡胶，黑色")
                paint(tube(wheels, "轮辋盘_%s" % tag,
                     (x, s * 230, axle_z), (x, s * 240, axle_z), rim_od, rim_id)
                     , "铝 6061")
                paint(tube(wheels, "轮毂_%s" % tag,
                     (x, s * 242, axle_z), (x, s * (242 + hub_len), axle_z),
                     hub_d, shaft_d), "铝 7075")
                paint(tube(wheels, "抱紧联轴器_%s" % tag,
                     (x, s * 244, axle_z), (x, s * (244 + coup_len), axle_z),
                     coup_d, shaft_d), "不锈钢，拉丝")
                for cy in (250, 262):
                    cyl(wheels, "联轴器夹紧螺钉_%s" % tag,
                        (x + 9, s * cy, axle_z - 10),
                        (x + 9, s * cy, axle_z + 10), 5)

    # ---- drive cartridge: coupling + bearing pair + transmission shaft ----
    drive = new_component("04_Drive_Cartridge")
    for x, rear in ((-300, "后"), (300, "前")):
        for s, side in ((-1, "L"), (1, "R")):
            tag = "%s%s" % (rear, side)
            # bearing housing: from the beam tip (s*174) through the rim bore (OD 44 < 50)
            paint(tube(drive, "轴承座_%s" % tag,
                 (x, s * 174, axle_z), (x, s * 242, axle_z), 44, 32), "钢")
            # mounting flange welded to the housing, bolted to the beam end face
            paint(tube(drive, "轴承座法兰_%s" % tag,
                 (x, s * 174, axle_z), (x, s * 182, axle_z), 72, 44), "钢")
            paint(tube(drive, "焊缝_%s" % tag,
                 (x, s * 178, axle_z), (x, s * 182, axle_z), 50, 44), "钢，镀锌")
            for bx in (x - 15, x + 15):
                cyl(drive, "法兰梁螺栓_%s" % tag,
                    (bx, s * 171, 83), (bx, s * 182, 83), 10)
            # elastic jaw coupling: hub A on motor shaft, spider, hub B on wheel shaft
            paint(tube(drive, "梅花联轴器毂A_%s" % tag,
                 (x, s * 174, axle_z), (x, s * 194, axle_z), 25, shaft_d),
                  "铝，蓝色阳极电镀")
            paint(cyl(drive, "梅花弹性体_%s" % tag,
                (x, s * 194, axle_z), (x, s * 199, axle_z), 25, 0.7), "铜，合金")
            for i in range(6):
                ang = i * math.pi / 3.0
                cyl(drive, "梅花弹性体齿_%s" % tag,
                    (x + 8.5 * math.cos(ang), s * 194, axle_z + 8.5 * math.sin(ang)),
                    (x + 8.5 * math.cos(ang), s * 199, axle_z + 8.5 * math.sin(ang)),
                    5)
            paint(tube(drive, "梅花联轴器毂B_%s" % tag,
                 (x, s * 199, axle_z), (x, s * 211, axle_z), 25, shaft_d),
                  "铝，蓝色阳极电镀")
            for cy in (184, 205):
                cyl(drive, "联轴器夹紧螺钉_%s" % tag,
                    (x + 9, s * cy, axle_z - 12.5),
                    (x + 9, s * cy, axle_z + 12.5), 4)
            # M12 locknut, DB angular-contact pair (7201B-2RS P4), seal cap
            paint(tube(drive, "M12锁紧螺母_%s" % tag,
                 (x, s * 211, axle_z), (x, s * 217, axle_z), 18, shaft_d),
                  "钢，镀锌")
            paint(tube(drive, "7201B_外侧_%s" % tag,
                 (x, s * 214, axle_z), (x, s * 224, axle_z), 32, shaft_d),
                  "不锈钢，拉丝")
            paint(tube(drive, "7201B_内侧_%s" % tag,
                 (x, s * 224, axle_z), (x, s * 234, axle_z), 32, shaft_d),
                  "不锈钢，拉丝")
            paint(tube(drive, "端盖油封_%s" % tag,
                 (x, s * 237, axle_z), (x, s * 242, axle_z), 32, 16), "橡胶，黑色")
            # transmission shaft: coupling zone, shoulder, wheel-hub zone
            paint(cyl(drive, "传动轴_%s" % tag,
                (x, s * 199, axle_z), (x, s * 234, axle_z), shaft_d),
                  "不锈钢，抛光")
            paint(cyl(drive, "传动轴肩_%s" % tag,
                (x, s * 234, axle_z), (x, s * 237, axle_z), 16), "不锈钢，抛光")
            paint(cyl(drive, "传动轴端_%s" % tag,
                (x, s * 237, axle_z), (x, s * 274, axle_z), shaft_d),
                  "不锈钢，抛光")
    # ---- motors: face-mounted on the bearing flange plate (no pods) ----
    motors = new_component("05_Motors_FaceMounted")
    for x, rear in ((-300, "后"), (300, "前")):
        for s, side in ((-1, "L"), (1, "R")):
            tag = "%s%s" % (rear, side)
            # gearbox (63 mm, face side) + motor body (75 mm) cantilever inboard
            paint(cyl(motors, "减速器_%s" % tag,
                (x, s * 111, axle_z), (x, s * 169, axle_z), motor_od), "铝")
            paint(cyl(motors, "减速器前端法兰_%s" % tag,
                (x, s * 169, axle_z), (x, s * 174, axle_z), 62), "铝")
            paint(cyl(motors, "电机体_%s" % tag,
                (x, s * 44, axle_z), (x, s * 111, axle_z), motor_od),
                  "钢，油漆面层，深灰")
            paint(cyl(motors, "电机后盖_%s" % tag,
                (x, s * 36, axle_z), (x, s * 44, axle_z), motor_od), "铝")
            paint(box(motors, "电机接线盒_%s" % tag, 44, 40, 32, 300, s * 70, 172),
                  "塑料，不透明的黑色")
            # 4x M5 from the wheel side through the flange plate into the motor face
            for dy, dz in ((23, 0), (-23, 0), (0, 23), (0, -23)):
                paint(cyl(motors, "电机安装螺栓_%s" % tag,
                    (x + dy, s * 168, axle_z + dz), (x + dy, s * 182, axle_z + dz), 5),
                      "钢，镀锌")
                paint(cyl(motors, "电机安装螺栓头_%s" % tag,
                    (x + dy, s * 182, axle_z + dz), (x + dy, s * 188, axle_z + dz), 9),
                      "钢，镀锌")
            # 12 mm output shaft, 20 mm long, enters the coupling hub A
            paint(cyl(motors, "输出轴_%s" % tag,
                (x, s * 174, axle_z), (x, s * 194, axle_z), shaft_d),
                  "不锈钢，抛光")

    # ---- front walking beam and passive suspension ----
    susp = new_component("06_Front_Suspension")

    def pin_kit(tag, x, z, yc, half_len, dia):
        for sy in (-1, 1):
            cyl(susp, tag + "_青铜衬套",
                (x, yc + sy * (half_len - 8), z),
                (x, yc + sy * (half_len - 8) + sy * 6, z), dia + 4)
            cyl(susp, tag + "_R形销",
                (x, yc + sy * half_len, z),
                (x, yc + sy * half_len, z + 8), 3)

    # walking beam: solid bar BELOW the motors (Z=68..98)
    box(susp, "前摇摆横梁", 50, 348, 30, 300, 0, 83)
    # pivot lugs bolted under the axle crossbar, pin through the beam
    box(susp, "枢轴耳板_前", 8, 34, 99, 292, 0, 132.5)
    box(susp, "枢轴耳板_后", 8, 34, 99, 308, 0, 132.5)
    cyl(susp, "中央枢轴销", (288, 0, 83), (312, 0, 83), 20)
    for px in (288, 312):
        cyl(susp, "枢轴R形销", (px, 0, 83), (px, 0, 91), 3)
    # chassis-side clevis for the central swing arm (under the 180 crossbar)
    box(susp, "摇臂车架耳板_L", 30, 5, 35, 180, -22.5, 164.5)
    box(susp, "摇臂车架耳板_R", 30, 5, 35, 180, 22.5, 164.5)
    cyl(susp, "摇臂车架销", (180, -27, 164.5), (180, 27, 164.5), 12)
    pin_kit("摇臂车架", 180, 164.5, 0, 27, 12)
    p4040(susp, "中央摇臂_4040", (180, 0, rail_bot - 20), (270, 0, 83))
    # beam-side clevis
    box(susp, "摇臂横梁耳板_L", 40, 5, 40, 285, -20, 83)
    box(susp, "摇臂横梁耳板_R", 40, 5, 40, 285, 20, 83)
    cyl(susp, "摇臂横梁销", (285, -25, 83), (285, 25, 83), 12)
    pin_kit("摇臂横梁", 285, 83, 0, 25, 12)
    # coil-over: upper on the 180 crossbar, lower clamped on the 4040 swing arm
    damper_bot = (245, 0, 104.95)
    box(susp, "避震上耳板_L", 30, 5, 30, 180, 28, 167)
    box(susp, "避震上耳板_R", 30, 5, 30, 180, 38, 167)
    cyl(susp, "避震上销", (180, 26, 167), (180, 42, 167), 10)
    pin_kit("避震上", 180, 167, 33, 8, 10)
    cyl(susp, "线圈避震", (180, 33, 167), damper_bot, 25, 0.9)
    box(susp, "避震下耳板_L", 30, 5, 30, damper_bot[0], -8, damper_bot[2])
    box(susp, "避震下耳板_R", 30, 5, 30, damper_bot[0], 8, damper_bot[2])
    cyl(susp, "避震下销", (damper_bot[0], -14, damper_bot[2]),
        (damper_bot[0], 14, damper_bot[2]), 10)
    pin_kit("避震下", damper_bot[0], damper_bot[2], 0, 14, 10)
    # two symmetric torque links: 180 crossbar -> walking beam
    for s, side in ((-1, "L"), (1, "R")):
        box(susp, "拉杆上耳板_%s" % side, 24, 5, 26, 180, s * 54, 169)
        cyl(susp, "拉杆上销_%s" % side,
            (180, s * 46, 169), (180, s * 62, 169), 10)
        pin_kit("拉杆上" + side, 180, 169, s * 54, 8, 10)
        cyl(susp, "M8扭矩拉杆_%s" % side,
            (180, s * 54, 169), (250, s * 22, 104.95), 8)
        cyl(susp, "扭矩拉杆杆端_上%s" % side,
            (180, s * 54, 164), (180, s * 54, 174), 16)
        box(susp, "拉杆下耳板_%s" % side, 30, 5, 30, 250, s * 22, 104.95)
        cyl(susp, "拉杆下销_%s" % side,
            (250, s * 14, 104.95), (250, s * 30, 104.95), 10)
        cyl(susp, "拉杆下青铜衬套_%s" % side,
            (250, s * 14, 104.95), (250, s * 20, 104.95), 14)
        cyl(susp, "拉杆下R形销_%s" % side,
            (250, s * 30, 104.95), (250, s * 30, 112.95), 3)
        cyl(susp, "扭矩拉杆杆端_下%s" % side,
            (250, s * 22, 99.95), (250, s * 22, 109.95), 16)

    # ---- rear fixed axle ----
    rear = new_component("07_Rear_Fixed_Axle")
    box(rear, "后固定横梁", 30, 348, 30, -300, 0, 83)
    box(rear, "后桥中支座", 50, 50, 84, -300, 0, 140)
    for zlo, zhi in ((88, 96), (178, 190)):
        for sy in (-1, 1):
            cyl(rear, "后支座螺栓",
                (-300, sy * 12, zlo), (-300, sy * 12, zhi), 10)

    # ---- battery: flat pack in a 2020 perimeter frame on the rear of the tray ----
    battery = new_component("08_Battery")
    box(battery, "电池包_24V", 180, 160, 80, -180, 0, 305)
    box(battery, "电池箱盖", 180, 160, 3, -180, 0, 346.5)
    box(battery, "电池熔断器", 20, 30, 25, -88, 0, 285)

    # ---- electronics ----
    elec = new_component("09_Electronics")
    box(elec, "电控盒", 180, 200, 80, 30, 60, 305)
    for bx, by in ((-220, -55), (220, -55), (-220, 55), (220, 55)):
        box(elec, "行走驱动板", 140, 100, 40, bx, by, 242)
    box(elec, "IMU", 30, 30, 10, -185, -120, 270)
    cyl(elec, "急停按钮", (-260, 140, 265), (-260, 140, 295), 30)

    # ---- trays and battery cradle ----
    mounts = new_component("10_Mounts")
    box(mounts, "电控托盘_3mm", 620, 320, 3, 0, 0, tray_cz)
    # battery: simple euro-profile perimeter frame on the tray, pack sits inside
    for x in (-280, -80):
        p2020(mounts, "电池框纵梁", (x, -90, 275), (x, 90, 275))
    for y in (-90, 90):
        p2020(mounts, "电池框横梁", (-260, y, 275), (-100, y, 275))

    # ---- visible connection brackets and fasteners ----
    cons = new_component("11_Connectors")
    # Tapped-end connections: cross members threaded M8, through-bolted from
    # the side-rail slot. No corner brackets needed at these end joints.
    for x in (-380, -300, 180, 300, 380):
        for sy in (-1, 1):
            cyl(cons, "M8端攻丝螺栓", (x, sy * 190, rail_z),
                (x, sy * 146, rail_z), 12)
    # Deck: posts tap M6 at both ends, through-bolted into rails/beams
    for x in (-310, 310):
        for y in (-140, 140):
            cyl(cons, "立柱M6上端", (x, y, 238), (x, y, 246), 9)
            cyl(cons, "立柱M6下端", (x, y, 218), (x, y, 226), 9)
    # deck cross members: M6 through side beam slots
    for x in (-300, 300):
        for sy in (-1, 1):
            cyl(cons, "平台M6端螺栓", (x, sy * 128, deck_z),
                (x, sy * 142, deck_z), 9)
    # tray fastened to deck beams
    for x in (-290, 290):
        for y in (-140, 140):
            cyl(cons, "托盘螺栓", (x, y, 259), (x, y, 266), 8)
    # battery perimeter frame corners: tapped X-beams through-bolted into Y-beams
    for x in (-280, -80):
        for sy in (-1, 1):
            cyl(cons, "电池框角螺栓", (x - 8, sy * 90, 275),
                (x + 8, sy * 90, 275), 9)
    # battery frame fastened down to the tray
    for x in (-280, -80):
        for sy in (-1, 1):
            cyl(cons, "电池框固定螺栓", (x, sy * 90, 276), (x, sy * 90, 284), 8)
    # pivot bearing block into the front axle crossbar
    for px in (292, 308):
        for sy in (-1, 1):
            cyl(cons, "枢轴耳板螺栓", (px, sy * 14, 178), (px, sy * 14, 190), 10)
    # swing-arm lugs bolted vertically to the 180 crossbar
    for bx in (174, 186):
        for sy in (-1, 1):
            cyl(cons, "摇臂耳板螺栓", (bx, sy * 24, 158), (bx, sy * 24, 186), 8)
    # damper and torque-link lugs bolted vertically into the 180 crossbar
    for bx in (174, 186):
        for yp in (28, 38, -54, 54):
            cyl(cons, "悬挂耳板螺栓", (bx, yp, 158), (bx, yp, 186), 8)

    # mower deck system intentionally left out (guard/blades removed per user);
    # space between axles is kept clear for the future circular deck.
    # RTK antennas removed from model per request; mounting plan kept in docs.
    # CG is documented in DESIGN.md instead of a floating cube.

    try:
        app.activeViewport.fit()
    except Exception:
        pass
    apply_finishes()

    return {
        "document": doc.name,
        "components": root.occurrences.count,
        "bodies": sum(root.occurrences.item(i).component.bRepBodies.count
                      for i in range(root.occurrences.count)),
        "parameter_warnings": warnings,
    }


result = build()
