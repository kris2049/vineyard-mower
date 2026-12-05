# -*- coding: utf-8 -*-
"""
Wheel 255x78 - 充气轮总成（轮胎 + 钢轮辋轮毂 + 抱紧式联轴器）

用户确认的实测参数:
  轮胎: 充气胎 Ø255 x 78 (宽)
  联轴器: 工业级抱紧式联轴器, 孔径 Ø12, 用螺丝+螺母固定在轮毂上,
          轮毂与联轴器之间没有多余的法兰

坐标: 轮轴沿 +Y, 轮心在 y=0; 轮胎占 y=-39..+39。
      +Y 指向车辆内侧(抱紧式联轴器一侧); 胎冠在 r=127.5。

结构 (全部参数见下方常量区, 标 [假设] 的待用户实测后只改数字即可):
  轮胎      Ø255 x 78, 胎冠宽 50, 20 条周向横纹槽
  轮辋      钢, 4" 轮辋座 Ø101.6 x 宽 58, 胎圈凸缘 Ø109, 壁 2.5
  轮毂盘    与轮辋一体, 偏内侧 y=+8..+16, 满圆盘 Ø96.6 x 8, 中心孔 Ø12.5
  抱紧联轴器 Ø40 x 24 (法兰 Ø60 x 8 + 本体 Ø40 x 16), 内孔 Ø12
            y=+16..+24 法兰, y=+24..+40 本体
            x=0 平面顶部切 1.6 宽径向缝, 2x M5 内六角夹紧螺钉沿 X 穿过
  连接     4x M6 螺栓(PCD 52, Ø6.5 通孔) 从轮辋内腔侧穿盘+法兰,
           螺母在法兰外侧; 夹紧螺钉锁 Ø12 传动轴

运行: python3 tools/fusion_client.py --file hardware/chassis/fusion_wheel_model.py
"""

import math
import os

import adsk.core
import adsk.fusion

MM = 0.1
app = adsk.core.Application.get()

EXPORT_DIR = "/Users/zjz/vineyard-mower/hardware/chassis/exports"
# 命名: 本文件是"单独轮胎建模"; 驱动模块组合建模用 DriveCorner_*.f3d。
# 2026-11-18 起所有建模文件只本地存储, 不保存到 Fusion 云端。
BASE_NAME = "Wheel_255x78_v0.1"
OUT_STEP = os.path.join(EXPORT_DIR, BASE_NAME + ".step")
OUT_F3D = os.path.join(EXPORT_DIR, BASE_NAME + ".f3d")
OUT_PNG = {
    "iso": os.path.join(EXPORT_DIR, BASE_NAME + "_iso.png"),
    "front": os.path.join(EXPORT_DIR, BASE_NAME + "_front.png"),
    "side": os.path.join(EXPORT_DIR, BASE_NAME + "_side.png"),
}

# ---------------- 可调参数区 ----------------
# 实测 (用户提供)
TIRE_OD = 255.0          # 轮胎外径
TIRE_W = 78.0            # 轮胎断面宽
COUP_BORE = 12.0         # 抱紧联轴器孔径

# [假设] 10 寸充气胎常用 4" 轮辋, 待实测轮辋座/凸缘
RIM_SEAT_D = 101.6       # 轮辋座直径 (4")
RIM_FLANGE_D = 109.0     # 胎圈凸缘外径
RIM_W = 58.0             # 轮辋环轴向宽
RIM_T = 2.5              # 轮辋壁厚

# [假设] 轮毂盘
HUB_T = 8.0              # 轮毂盘厚
HUB_OFFSET = 12.0        # 盘中心相对轮心向 +Y 偏置 (内侧)
HUB_BORE_D = 12.5        # 中心孔 (轴头让位)

# [假设] 抱紧式联轴器 (Ø40x24 沿用 DESIGN.md 旧数据, 法兰尺寸待实测)
COUP_BODY_OD = 40.0
COUP_BODY_L = 16.0
COUP_FLANGE_D = 60.0
COUP_FLANGE_T = 8.0
CLAMP_SLIT_W = 1.6       # 开口缝宽
CLAMP_SCREW_D = 5.0      # M5 夹紧螺钉

# [假设] 轮毂-联轴器螺栓组
BOLT_PCD = 52.0          # 4x 孔分布圆
BOLT_CLEAR_D = 6.5       # M6 通孔
BOLT_D = 6.0             # M6 螺杆
BOLT_HEAD_D = 10.0       # M6 头/螺母对边近似
BOLT_HEAD_H = 5.0

TREAD_GROOVE_N = 20      # 胎面横纹槽数
TREAD_R0 = 118.0         # 槽底半径
TREAD_Y = 25.0           # 槽轴向半宽
TREAD_W = 5.0            # 槽宽(冠部弦向)
# -----------------------------------------

# 派生
TIRE_R = TIRE_OD / 2.0
TIRE_HALF = TIRE_W / 2.0
SEAT_R = RIM_SEAT_D / 2.0
FLANGE_R = RIM_FLANGE_D / 2.0
RIM_IN_R = SEAT_R - RIM_T
FLANGE_IN_Y = RIM_W / 2.0 - 3.0     # 凸缘内侧面 y=26
FLANGE_OUT_Y = RIM_W / 2.0           # 凸缘外侧面 y=29
HUB_LO = HUB_OFFSET - HUB_T / 2.0   # 盘 y=+12
HUB_HI = HUB_OFFSET + HUB_T / 2.0   # 盘 y=+20
COUP_FL_LO = HUB_HI                   # 法兰起 y=20
COUP_FL_HI = COUP_FL_LO + COUP_FLANGE_T   # 法兰止 y=28
COUP_BD_HI = COUP_FL_HI + COUP_BODY_L      # 本体止 y=44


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


def revolve_poly(comp, name, segs):
    """Revolve a closed profile (mm, r=x, y=axial) about the Y axis."""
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
                if prev.distanceTo(pt) > 1e-9:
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
                first_pt = start
            else:
                if prev.distanceTo(start) > 1e-9:
                    lines.addByTwoPoints(prev, start)
            prev = end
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


def cut_many(comp, target, tools, keep_tools=False):
    coll = adsk.core.ObjectCollection.create()
    for t in tools:
        coll.add(t)
    inp = comp.features.combineFeatures.createInput(target, coll)
    inp.operation = adsk.fusion.FeatureOperations.CutFeatureOperation
    inp.isKeepToolBodies = keep_tools
    comp.features.combineFeatures.add(inp)


def join_many(comp, target, tools):
    coll = adsk.core.ObjectCollection.create()
    for t in tools:
        coll.add(t)
    inp = comp.features.combineFeatures.createInput(target, coll)
    inp.operation = adsk.fusion.FeatureOperations.JoinFeatureOperation
    comp.features.combineFeatures.add(inp)


def tire_segs():
    """充气胎断面: 胎冠宽 50 + 圆弧胎肩/胎侧, 内缘贴 4" 轮辋座与凸缘."""
    crown_half = TREAD_Y
    return [
        {"line": (FLANGE_R, 35.0)},
        {"line": (FLANGE_R, FLANGE_IN_Y)},
        {"line": (SEAT_R, FLANGE_IN_Y)},
        {"line": (SEAT_R, -FLANGE_IN_Y)},
        {"line": (FLANGE_R, -FLANGE_IN_Y)},
        {"line": (FLANGE_R, -35.0)},
        {"arc": {"c": (88.0, -38.5), "a": (FLANGE_R, -35.0),
                 "m": (88.0, -38.5),
                 "b": (118.0, -26.5)}},
        {"arc": {"c": (124.5, -26.0), "a": (118.0, -26.5),
                 "m": (124.5, -26.0),
                 "b": (TIRE_R, -crown_half)}},
        {"line": (TIRE_R, crown_half)},
        {"arc": {"c": (124.5, 26.0), "a": (TIRE_R, crown_half),
                 "m": (124.5, 26.0),
                 "b": (118.0, 26.5)}},
        {"arc": {"c": (88.0, 38.5), "a": (118.0, 26.5),
                 "m": (88.0, 38.5),
                 "b": (FLANGE_R, 35.0)}},
    ]


def rim_segs():
    """钢轮辋环(带胎圈凸缘), revolve 后与轮毂盘 join."""
    return [
        {"line": (RIM_IN_R, -FLANGE_OUT_Y)},   # 内壁下
        {"line": (FLANGE_R, -FLANGE_OUT_Y)},   # 下凸缘底面
        {"line": (FLANGE_R, -FLANGE_IN_Y)},    # 下凸缘外壁
        {"line": (SEAT_R, -FLANGE_IN_Y)},      # 下凸缘内面
        {"line": (SEAT_R, FLANGE_IN_Y)},       # 轮辋座
        {"line": (FLANGE_R, FLANGE_IN_Y)},     # 上凸缘内面
        {"line": (FLANGE_R, FLANGE_OUT_Y)},    # 上凸缘外壁
        {"line": (RIM_IN_R, FLANGE_OUT_Y)},    # 上凸缘顶面
    ]


def hub_disc_segs():
    """轮毂盘 (偏内侧): 内孔到轮辋内壁."""
    return [
        {"line": (HUB_BORE_D / 2.0, HUB_LO)},
        {"line": (HUB_BORE_D / 2.0, HUB_HI)},
        {"line": (RIM_IN_R, HUB_HI)},
        {"line": (RIM_IN_R, HUB_LO)},
    ]


def coupling_segs():
    """抱紧式联轴器: 法兰 Ø60x8 + 本体 Ø40x16, 内孔 Ø12 贯穿."""
    return [
        {"line": (COUP_BORE / 2.0, COUP_FL_LO)},
        {"line": (COUP_BORE / 2.0, COUP_BD_HI)},
        {"line": (COUP_BODY_OD / 2.0, COUP_BD_HI)},
        {"line": (COUP_BODY_OD / 2.0, COUP_FL_HI)},
        {"line": (COUP_FLANGE_D / 2.0, COUP_FL_HI)},
        {"line": (COUP_FLANGE_D / 2.0, COUP_FL_LO)},
    ]


def build():
    # 窗口卫生: 只保留最新的轮子文档
    for d in list(app.documents):
        if d.name == "无标题" or d.name.startswith(("Wheel_", "轮子")):
            try:
                d.close(False)
            except Exception:
                pass
    doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    doc.activate()
    globals()["_BUILT_DOC"] = doc
    design = adsk.fusion.Design.cast(
        doc.products.itemByProductType("DesignProductType"))
    try:
        design.unitsManager.defaultLengthUnits = "mm"
    except Exception:
        pass
    root = design.rootComponent
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    comp = occ.component
    comp.name = "充气轮总成_255x78"

    # ---- 轮胎 ----
    tire = revolve_poly(comp, "充气胎_255x78", tire_segs())
    paint(tire, ["橡胶，黑色", "Rubber"])

    # 胎面横纹: 一个楔绕 Y 阵列后一次性切
    half_angle = math.asin(TREAD_W / 2.0 / ((TIRE_R + TREAD_R0) / 2.0))
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.sketchCurves.sketchLines.addTwoPointRectangle(
        P(TREAD_R0, -TREAD_Y, 0), P(TIRE_R, TREAD_Y, 0))
    axis = sk.sketchCurves.sketchLines.addByTwoPoints(
        adsk.core.Point3D.create(0, -1 * MM, 0),
        adsk.core.Point3D.create(0, 11 * MM, 0))
    axis.isConstruction = True
    rev_input = comp.features.revolveFeatures.createInput(
        sk.profiles.item(0), axis,
        adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    rev_input.setAngleExtent(
        False, adsk.core.ValueInput.createByReal(2.0 * half_angle))
    rev = comp.features.revolveFeatures.add(rev_input)
    wedge = rev.bodies.item(0)
    wedge.name = "_胎纹楔"
    sk.isVisible = False
    wedge_coll = adsk.core.ObjectCollection.create()
    wedge_coll.add(wedge)
    pat_input = comp.features.circularPatternFeatures.createInput(
        wedge_coll, comp.yConstructionAxis)
    pat_input.quantity = adsk.core.ValueInput.createByReal(TREAD_GROOVE_N)
    pat_input.totalAngle = adsk.core.ValueInput.createByString("360 deg")
    pat_feat = comp.features.circularPatternFeatures.add(pat_input)
    tools = []
    seen = set()
    for b in pat_feat.bodies:
        if b.entityToken not in seen:
            seen.add(b.entityToken)
            tools.append(b)
    if wedge.isValid:
        if wedge.entityToken not in seen:
            tools.append(wedge)
    cut_many(comp, tire, tools)

    # ---- 钢轮辋环 + 轮毂盘 (join 为一体) ----
    rim = revolve_poly(comp, "钢轮辋_4inch", rim_segs())
    disc = revolve_poly(comp, "轮毂盘", hub_disc_segs())
    join_many(comp, rim, [disc])
    paint(rim, ["钢，镀锌", "Steel"])

    # ---- 抱紧式联轴器 ----
    coup = revolve_poly(comp, "抱紧式联轴器_12", coupling_segs())
    paint(coup, ["钢，镀锌", "Steel"])
    slit = box(comp, "_开口缝刀", CLAMP_SLIT_W, COUP_BODY_L,
               COUP_BODY_OD / 2.0 - COUP_BORE / 2.0, 0.0,
               (COUP_FL_HI + COUP_BD_HI) / 2.0,
               COUP_BORE / 2.0
               + (COUP_BODY_OD / 2.0 - COUP_BORE / 2.0) / 2.0)
    cut_many(comp, coup, [slit])

    # ---- 4x M6 通孔 (盘 + 法兰) 与螺栓组 ----
    for i in range(4):
        ang = math.radians(90.0 * i)
        bx = BOLT_PCD / 2.0 * math.cos(ang)
        bz = BOLT_PCD / 2.0 * math.sin(ang)
        hole = cyl(comp, "_M6孔_%d" % i,
                   (bx, HUB_LO, bz), (bx, COUP_FL_HI, bz), BOLT_CLEAR_D)
        cut_many(comp, rim, [hole], keep_tools=True)
        cut_many(comp, coup, [hole])
        # 螺栓: 头在轮辋内腔(-Y 侧), 螺母在法兰外侧
        cyl(comp, "M6螺杆_%d" % i, (bx, COUP_FL_HI + BOLT_HEAD_H, bz),
            (bx, HUB_LO, bz), BOLT_D)
        cyl(comp, "M6螺栓头_%d" % i, (bx, HUB_LO, bz),
            (bx, HUB_LO - BOLT_HEAD_H, bz), BOLT_HEAD_D)
        nut = cyl(comp, "M6螺母_%d" % i, (bx, COUP_FL_HI + BOLT_HEAD_H, bz),
                  (bx, COUP_FL_HI, bz), BOLT_HEAD_D)
        paint(nut, ["钢，镀锌", "Steel"])

    # ---- 2x M5 夹紧螺钉, 沿 X 穿过开口缝 ----
    # 螺钉在 z=±8 处沿 X 穿过开口缝两侧的实体壁(不穿中心孔)
    for i, (ypos, zpos) in enumerate(
            ((COUP_FL_HI + 3.0, 8.0), (COUP_BD_HI - 3.0, -8.0))):
        cyl(comp, "M5夹紧螺钉_%d" % i, (13.0, ypos, zpos),
            (-13.0, ypos, zpos), CLAMP_SCREW_D)
        cyl(comp, "M5螺钉头_%d" % i, (13.0, ypos, zpos),
            (17.5, ypos, zpos), 8.5)

    # ---- 充气嘴示意 ----
    stem = cyl(comp, "充气嘴", (RIM_IN_R, 0.0, 0.0), (58.0, 0.0, 0.0), 6.0)
    paint(stem, ["橡胶，黑色", "Rubber"])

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

# STEP 必须在 saveAs 之前导出 (此版本 Fusion 在 saveAs 后导出会得到空 stub)
try:
    active_doc = _BUILT_DOC
    active_design = adsk.fusion.Design.cast(
        active_doc.products.itemByProductType("DesignProductType"))
    step_opts = active_design.exportManager.createSTEPExportOptions(
        OUT_STEP, active_design.rootComponent)
    active_design.exportManager.execute(step_opts)
    result["step_export"] = {
        "path": OUT_STEP,
        "size": os.path.getsize(OUT_STEP),
    }
except Exception as exc:
    result["step_export"] = "FAIL " + str(exc)[:160]

# ---- 截图 (iso / front / side) ----
try:
    vp = app.activeViewport
    cam = vp.camera
    cam.isSmoothTransition = False
    for key, (eye, target, up) in {
            "iso": ((30, 30, 30), (0, 0, 0), (0, 1, 0)),
            "front": ((0, -40, 0), (0, 0, 0), (0, 0, 1)),
            "side": ((40, 0, 0), (0, 0, 0), (0, 1, 0)),
    }.items():
        cam.eye = adsk.core.Point3D.create(*eye)
        cam.target = adsk.core.Point3D.create(*target)
        cam.upVector = adsk.core.Vector3D.create(*up)
        vp.camera = cam
        vp.fit()
        vp.refresh()
        adsk.doEvents()
        vp.saveAsImageFile(OUT_PNG[key], 1600, 1200)
        result.setdefault("png", {})[key] = OUT_PNG[key]
except Exception as exc:
    result["png"] = "FAIL " + str(exc)[:160]
