# -*- coding: utf-8 -*-
"""
FK12 固定侧丝杆支撑座（轴承座），内装 7001A P5 DB（背对背）配对轴承。

运行方式 (CodexBridge):
  python3 tools/fusion_client.py --file hardware/chassis/fusion_fk12_model.py

数据来源（已交叉核对）:
  - THK 目录 A15-346~349 (FK型圆形固定侧 FK10~30)
  - MISUMI / TBI / SYK / Maedler / HZMotion 同型号表格
  - 客服确认: 7001A DB 配对轴承需另订，到货后装入标准 FK12 座体

FK12 关键尺寸 (mm):
  d=12(轴径)  L=27(总长)  H=10(定位凸台高)  F=17(座体深)
  E=29.5(安装面→锁母后端)  Dg6=36(-0.009/-0.025, 定位凸台)
  A=54(安装板宽)  B=44(安装板高)  PCD=44
  4xØ4.5 通孔 + Ø8x4 沉头 (45°均布), M4 安装螺钉
  T=19(锁母对边 SW19, M12x1.0)  轴承 7001A (12x28x8, 30°接触角) x2
  套筒(轴环) Ø15x5.5 x2  重量约 0.22~0.26 kg

为何必须 DB(背对背): 轮子悬臂装在传动轴外端，轮心倾覆力矩由轴承座承担。
  DF(面对面) 载荷作用点间距约 3.6mm, 37 N·m 倾覆力矩下等效单列载荷
  约 10.3kN > 7001A 动载 5.4kN, 超载;
  DB(背对背) 间距约 19.6mm, 等效单列载荷约 1.9kN, 约 2.8 倍裕量。

坐标系: 轴沿 +Y。安装面(与车架法兰板贴合面)在 y=0; 凸台朝 -Y(嵌入法兰板
  Ø36 孔); 座体朝 +Y; 锁母在 +Y 末端。X=54 宽方向, Z=44 高方向。

轴向布置 (y, mm):
  凸台 Ø36 g6          -10 .. 0    (内孔 Ø22 密封位 -10..-6)
  轴承孔 Ø28           -6 .. 10    (两列 7001A 各 8mm)
  座体                 -0 .. 17    (54x44, 4xØ4.5/Ø8x4 沉孔, 45° PCD44)
  后沉孔 Ø16           10 .. 17    (轴环1 通道)
  前轴承               -6 .. 2     (承载面朝 -Y)
  后轴承                2 .. 10    (承载面朝 +Y), 两轴承背面在 y=2 相靠 (DB)
  轴环1 Ø15x5.5        10 .. 15.5  (压后轴承内圈)
  轴环2 Ø15x5.5        17 .. 22.5
  锁母 M12x1 SW19x7    22.5 .. 29.5 (E=29.5)
  (参考轴 Ø12 仅作 DB 装配示意, 默认不建模: 传动轴在组合建模 DriveCorner
   中按此轴向链建模, 避免导入后出现重复轴)

内部细节(轴环位置/密封位 Ø22/后沉孔 Ø16)为结合 Sungil 厂商 STEP 与
标准装配推断, 已在 DESIGN.md 标注为推断项。
"""

import math
import os

import adsk.core
import adsk.fusion

MM = 0.1
app = adsk.core.Application.get()

EXPORT_DIR = "/Users/zjz/vineyard-mower/hardware/chassis/exports"
OUT_STEP = os.path.join(EXPORT_DIR, "FK12_7001A_DB_v0.1.step")
OUT_F3D = os.path.join(EXPORT_DIR, "FK12_7001A_DB_v0.1.f3d")
OUT_PNG = {
    "iso": os.path.join(EXPORT_DIR, "FK12_7001A_DB_v0.1_iso.png"),
    "front": os.path.join(EXPORT_DIR, "FK12_7001A_DB_v0.1_front.png"),
    "side": os.path.join(EXPORT_DIR, "FK12_7001A_DB_v0.1_side.png"),
}

# 本地存储原则: 本脚本不调用 saveAs, 所有产出只写本地 exports/。

# ---- FK12 参数 -------------------------------------------------------------

D_SHAFT = 12.0      # 轴径
L_TOTAL = 27.0      # 凸台前端 -> 座体后端
H_BOSS = 10.0       # 凸台高
F_BODY = 17.0       # 座体深
E_TOTAL = 29.5      # 安装面 -> 锁母后端
DG6_BOSS = 36.0     # 定位凸台 g6 (-0.009/-0.025)
A_PLATE = 54.0      # 安装板宽 (X)
B_PLATE = 44.0      # 安装板高 (Z)
PCD = 44.0
HOLE_D = 4.5
CBORE_D = 8.0
CBORE_H = 4.0
NUT_SW = 19.0
NUT_H = 7.0
COLLAR_D = 15.0
COLLAR_H = 5.5
INCLUDE_REF_SHAFT = False   # 参考轴仅示意用, 组合建模中由传动轴承担

# ---- 7001A (12x28x8, 30°) 参数化内部几何(推断, 见 DESIGN.md) ---------------

B_D = 12.0          # 轴承内径
B_OD = 28.0         # 轴承外径
B_W = 8.0           # 轴承宽
ALPHA = math.radians(30.0)
DW = 3.969          # 滚珠直径
Z_BALLS = 9
DPW = 20.0          # 滚珠节圆
RP = DPW / 2.0
RB = DW / 2.0
RG = RB + 0.05      # 沟道半径
# 沟道圆弧中心 (在 30° 载荷线上, 与滚珠相切)
GC_OUT = (RP + (RB - RG) * math.cos(ALPHA),
          4.0 + (RB - RG) * math.sin(ALPHA))
GC_IN = (RP - (RB - RG) * math.cos(ALPHA),
         4.0 - (RB - RG) * math.sin(ALPHA))
# 环肩 (沟道可达范围内取整, 推断)
OUT_R_LOAD = 11.90     # 外圈承载面侧孔半径 (Ø23.8)
OUT_R_NARR = 11.98     # 外圈背面侧孔半径 (Ø23.96)
IN_R_LOAD = 8.10       # 内圈承载面侧外圆半径 (Ø16.2)
IN_R_NARR = 8.05       # 内圈背面侧外圆半径 (Ø16.1)

# 沟道与肩的切点 (几何自洽, 由 RG/GC 计算)
def _tan_upper(gr, gy, r):
    """沟道圆弧上 r 处靠上方的交点 y。"""
    dx = r - gr
    dy = math.sqrt(max(RG * RG - dx * dx, 0.0))
    return gy + dy


def _tan_lower(gr, gy, r):
    """沟道圆弧上 r 处靠下方的交点 y。"""
    dx = r - gr
    dy = math.sqrt(max(RG * RG - dx * dx, 0.0))
    return gy - dy


# 外圈: 承载面侧切点在上方, 背面侧切点在下方(沟道包裹滚珠外侧)
OUT_T_LOAD = _tan_upper(GC_OUT[0], GC_OUT[1], OUT_R_LOAD)
OUT_T_NARR = _tan_lower(GC_OUT[0], GC_OUT[1], OUT_R_NARR)
# 内圈: 两侧切点均在上方(沟道包裹滚珠内侧, 背面侧在上, 承载面侧更高)
IN_T_NARR = _tan_upper(GC_IN[0], GC_IN[1], IN_R_NARR)
IN_T_LOAD = _tan_upper(GC_IN[0], GC_IN[1], IN_R_LOAD)

# 保持架: 带 9 窗尼龙带
CAGE_R_IN = 9.8
CAGE_R_OUT = 11.0
CAGE_U_LO = 1.6
CAGE_U_HI = 6.4
CAGE_WIN_HALF = math.radians(13.5)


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
    _orient(comp, body, a, b)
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
    tz = cz - sz / 2.0
    if abs(tz) > 1e-9:
        m = adsk.core.Matrix3D.create()
        m.translation = V(0, 0, tz)
        move_body(comp, body, m)
    sk.isVisible = False
    return body


def hex_extrude(comp, name, af, p1, p2):
    """正六边形(对边 af)从 p1 拉伸到 p2。"""
    a, b = P(*p1), P(*p2)
    d = adsk.core.Vector3D.create(b.x - a.x, b.y - a.y, b.z - a.z)
    length = d.length
    r = af / math.sqrt(3.0)
    sk = comp.sketches.add(comp.xYConstructionPlane)
    lines = sk.sketchCurves.sketchLines
    pts = []
    for k in range(6):
        ang = math.radians(60.0 * k)
        pts.append(adsk.core.Point3D.create(
            r * math.cos(ang) * MM, r * math.sin(ang) * MM, 0))
    for k in range(6):
        lines.addByTwoPoints(pts[k], pts[(k + 1) % 6])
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
    """绕 Y 轴旋转闭合轮廓 (mm)。segs: {"line": (r,y)} / {"arc": {...}}。"""
    sk = comp.sketches.add(comp.xYConstructionPlane)
    lines = sk.sketchCurves.sketchLines

    def _pt(p):
        return p.geometry if hasattr(p, "geometry") else p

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
                if _pt(prev).distanceTo(arc.startSketchPoint.geometry) > 1e-9:
                    lines.addByTwoPoints(_pt(prev), arc.startSketchPoint)
            prev = arc.endSketchPoint
    if prev is not None and _pt(prev).distanceTo(_pt(first_pt)) > 1e-9:
        lines.addByTwoPoints(_pt(prev), _pt(first_pt))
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
    rev_input = comp.features.revolveFeatures.createInput(
        sk.profiles.item(0), sk.sketchCurves.sketchLines.item(0),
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


def join_many(comp, target, others):
    coll = adsk.core.ObjectCollection.create()
    for t in others:
        coll.add(t)
    inp = comp.features.combineFeatures.createInput(target, coll)
    inp.operation = adsk.fusion.FeatureOperations.JoinFeatureOperation
    comp.features.combineFeatures.add(inp)


def _tx(u, s):
    """局部 u(0..8) -> 全局 y。s=+1: 前轴承 y=-6+u; s=-1: 后轴承 y=10-u。"""
    return (-6.0 + u) if s > 0 else (10.0 - u)


def _mirror_segs(segs, s):
    out = []
    for seg in segs:
        if "line" in seg:
            r, u = seg["line"]
            out.append({"line": (r, _tx(u, s))})
        else:
            c, a, m, b = (seg["arc"]["c"], seg["arc"]["a"],
                          seg["arc"]["m"], seg["arc"]["b"])
            out.append({"arc": {
                "c": (c[0], _tx(c[1], s)),
                "a": (a[0], _tx(a[1], s)),
                "m": (m[0], _tx(m[1], s)),
                "b": (b[0], _tx(b[1], s)),
            }})
    return out


def _outer_segs():
    cp = (RP + RB * math.cos(ALPHA), 4.0 + RB * math.sin(ALPHA))
    # 两段浅弧: 承载侧切点 -> 接触点 -> 背面侧切点
    mid_a = (GC_OUT[0] + RG * math.cos(math.radians(23.6)),
             GC_OUT[1] + RG * math.sin(math.radians(23.6)))
    mid_b = (GC_OUT[0] + RG * math.cos(math.radians(12.0)),
             GC_OUT[1] + RG * math.sin(math.radians(12.0)))
    return [
        {"line": (B_OD / 2, 0.0)},
        {"line": (OUT_R_LOAD, 0.0)},
        {"line": (OUT_R_LOAD, OUT_T_LOAD)},
        {"arc": {"c": GC_OUT, "a": (OUT_R_LOAD, OUT_T_LOAD),
                 "m": mid_a, "b": cp}},
        {"arc": {"c": GC_OUT, "a": cp, "m": mid_b,
                 "b": (OUT_R_NARR, OUT_T_NARR)}},
        {"line": (OUT_R_NARR, 8.0)},
        {"line": (B_OD / 2, 8.0)},
    ]


def _inner_segs():
    cp = (RP - RB * math.cos(ALPHA), 4.0 - RB * math.sin(ALPHA))
    mid_a = (GC_IN[0] + RG * math.cos(math.radians(189.0)),
             GC_IN[1] + RG * math.sin(math.radians(189.0)))
    mid_b = (GC_IN[0] + RG * math.cos(math.radians(186.0)),
             GC_IN[1] + RG * math.sin(math.radians(186.0)))
    return [
        {"line": (B_D / 2, 8.0)},
        {"line": (IN_R_NARR, 8.0)},
        {"line": (IN_R_NARR, IN_T_NARR)},
        {"arc": {"c": GC_IN, "a": (IN_R_NARR, IN_T_NARR),
                 "m": mid_a, "b": cp}},
        {"arc": {"c": GC_IN, "a": cp, "m": mid_b,
                 "b": (IN_R_LOAD, IN_T_LOAD)}},
        {"line": (IN_R_LOAD, 0.0)},
        {"line": (B_D / 2, 0.0)},
    ]


def _cage_segs():
    return [
        {"line": (CAGE_R_IN, CAGE_U_LO)},
        {"line": (CAGE_R_OUT, CAGE_U_LO)},
        {"line": (CAGE_R_OUT, CAGE_U_HI)},
        {"line": (CAGE_R_IN, CAGE_U_HI)},
    ]


def cage_window(comp, s, k):
    """保持架窗刀: r 9.85..10.9, y 局部 1.9..6.1, 绕 Y ±13.5°。"""
    sk = comp.sketches.add(comp.xYConstructionPlane)
    lines = sk.sketchCurves.sketchLines
    lines.addTwoPointRectangle(
        adsk.core.Point3D.create(9.85 * MM, 1.9 * MM, 0),
        adsk.core.Point3D.create(10.90 * MM, 6.1 * MM, 0))
    axis = lines.addByTwoPoints(
        adsk.core.Point3D.create(0, -1 * MM, 0),
        adsk.core.Point3D.create(0, 11 * MM, 0))
    axis.isConstruction = True
    rev_input = comp.features.revolveFeatures.createInput(
        sk.profiles.item(0), axis,
        adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    rev_input.setAngleExtent(
        True, adsk.core.ValueInput.createByReal(CAGE_WIN_HALF))
    rev = comp.features.revolveFeatures.add(rev_input)
    body = rev.bodies.item(0)
    body.name = "_win_%d_%02d" % (s + 1, k)
    sk.isVisible = False
    m = adsk.core.Matrix3D.create()
    m.setToRotation(math.radians(360.0 * k / Z_BALLS),
                    V(0, 1, 0), P(0, 0, 0))
    ty = _tx(4.0, s) - 4.0
    m.translation = V(0, ty, 0)
    move_body(comp, body, m)
    return body


def build_bearing(comp, prefix, s):
    """单列 7001A。s=+1: y -6..2; s=-1: y 2..10 (镜像, DB 背对背)。"""
    outer = revolve_poly(comp, "外圈_%s" % prefix,
                         _mirror_segs(_outer_segs(), s))
    inner = revolve_poly(comp, "内圈_%s" % prefix,
                         _mirror_segs(_inner_segs(), s))
    paint(outer, ["不锈钢，拉丝", "Steel - Satin"])
    paint(inner, ["不锈钢，拉丝", "Steel - Satin"])
    for k in range(Z_BALLS):
        b = sphere_at(comp, "滚珠_%s_%02d" % (prefix, k + 1),
                      RB, _tx(4.0, s), RP, 360.0 * k / Z_BALLS)
        paint(b, ["不锈钢，拉丝", "Steel - Satin"])
    cage = revolve_poly(comp, "尼龙保持架_%s" % prefix,
                        _mirror_segs(_cage_segs(), s))
    tools = [cage_window(comp, s, k) for k in range(Z_BALLS)]
    cut_many(comp, cage, tools)
    paint(cage, ["尼龙 6/6", "Nylon 6/6"])
    return [outer, inner, cage]


def build():
    # 窗口卫生: 只保留最新 FK12 文档
    for d in list(app.documents):
        if d.name == "无标题" or d.name.startswith("FK12"):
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

    # ---- 座体: 54x44x17 + 凸台 Ø36x10 ----
    body = box(root, "FK12座体", A_PLATE, F_BODY, B_PLATE, 0.0,
               F_BODY / 2.0, 0.0)
    boss = cyl(root, "定位凸台Ø36g6", (-0.0, -H_BOSS, 0.0),
               (0.0, 0.0, 0.0), DG6_BOSS)
    join_many(root, body, [boss])
    paint(body, ["钢，染黑", "Steel"])

    # ---- 内孔: 密封位 Ø22 -> 轴承孔 Ø28 -> 后沉孔 Ø16 ----
    seal_bore = cyl(root, "_密封位Ø22", (0.0, -H_BOSS, 0.0),
                    (0.0, -6.0, 0.0), 22.0)
    bear_bore = cyl(root, "_轴承孔Ø28", (0.0, -6.0, 0.0),
                    (0.0, 10.0, 0.0), 28.0)
    rear_bore = cyl(root, "_后沉孔Ø16", (0.0, 10.0, 0.0),
                    (0.0, F_BODY, 0.0), 16.0)
    cut_many(root, body, [seal_bore, bear_bore, rear_bore])

    # ---- 4xØ4.5 通孔 + Ø8x4 沉头 (45°均布, PCD44) ----
    tools = []
    for k in range(4):
        ang = math.radians(45.0 + 90.0 * k)
        x = PCD / 2.0 * math.cos(ang)
        z = PCD / 2.0 * math.sin(ang)
        hole = cyl(root, "_安装孔%d" % k, (x, 0.0, z),
                   (x, F_BODY, z), HOLE_D)
        cb = cyl(root, "_沉头%d" % k, (x, F_BODY - CBORE_H, z),
                 (x, F_BODY, z), CBORE_D)
        tools.extend([hole, cb])
    cut_many(root, body, tools)

    # ---- 两列 7001A, DB 背对背 ----
    build_bearing(root, "前", +1)
    build_bearing(root, "后", -1)

    # ---- 轴环 x2 + 锁母 M12x1 SW19x7 + M4 止动螺钉 ----
    coll1 = cyl(root, "轴环1_Ø15x5.5", (0.0, 10.0, 0.0),
                (0.0, 15.5, 0.0), COLLAR_D)
    coll2 = cyl(root, "轴环2_Ø15x5.5", (0.0, 17.0, 0.0),
                (0.0, 22.5, 0.0), COLLAR_D)
    for c in (coll1, coll2):
        cbore = cyl(root, "_轴环内孔", (0.0, 8.0, 0.0), (0.0, 24.0, 0.0), 12.2)
        cut_many(root, c, [cbore])
    nut = hex_extrude(root, "锁母M12x1_SW19", NUT_SW,
                      (0.0, E_TOTAL - NUT_H, 0.0), (0.0, E_TOTAL, 0.0))
    # 锁母内孔 Ø12 (螺纹 M12x1 示意省略)
    nut_bore = cyl(root, "_锁母内孔", (0.0, E_TOTAL - NUT_H, 0.0),
                   (0.0, E_TOTAL, 0.0), 12.2)
    setscr = cyl(root, "_M4止动孔", (0.0, 26.0, 6.5),
                 (0.0, 26.0, 10.5), 3.4)
    cut_many(root, nut, [nut_bore, setscr])
    for c in (coll1, coll2, nut):
        paint(c, ["钢，染黑", "Steel"])

    # ---- 参考轴(示意, 默认关闭): Ø12 + 轴肩 Ø16x2 ----
    if INCLUDE_REF_SHAFT:
        shaft = cyl(root, "参考轴Ø12_示意", (0.0, -25.0, 0.0),
                    (0.0, 31.5, 0.0), D_SHAFT)
        should = cyl(root, "参考轴轴肩Ø16x2", (0.0, -8.0, 0.0),
                     (0.0, -6.0, 0.0), 16.0)
        join_many(root, shaft, [should])
        paint(shaft, ["不锈钢，拉丝", "Steel - Satin"])

    try:
        app.activeViewport.fit()
    except Exception:
        pass

    return {
        "document": doc.name,
        "bodies": root.bRepBodies.count,
        "checks": {
            "boss_g6_tol": "-0.009/-0.025 (modeled nominal 36)",
            "plate": "54(A)x44(B)x17(F)",
            "E": E_TOTAL,
            "bearing_pair": "7001A x2 DB (12x28x8, 30deg)",
        },
    }


result = build()

# ---- 自检: 打印关键包围盒 ----
try:
    root_comp = adsk.fusion.Design.cast(
        app.activeDocument.products.itemByProductType("DesignProductType")
    ).rootComponent
    for b in root_comp.bRepBodies:
        bb = b.boundingBox
        if "座体" in b.name or "参考轴" in b.name or "锁母" in b.name:
            result.setdefault("bbox_mm", []).append({
                "name": b.name,
                "x": [round(bb.minPoint.x * 10, 2), round(bb.maxPoint.x * 10, 2)],
                "y": [round(bb.minPoint.y * 10, 2), round(bb.maxPoint.y * 10, 2)],
                "z": [round(bb.minPoint.z * 10, 2), round(bb.maxPoint.z * 10, 2)],
            })
except Exception as exc:
    result["bbox_mm"] = "FAIL " + str(exc)[:160]

# 本地 f3d 存档
try:
    active_doc = _BUILT_DOC
    active_design = adsk.fusion.Design.cast(
        active_doc.products.itemByProductType("DesignProductType"))
    f3d_opts = active_design.exportManager.createFusionArchiveExportOptions(
        OUT_F3D)
    active_design.exportManager.execute(f3d_opts)
    result["f3d_export"] = {
        "path": OUT_F3D,
        "size": os.path.getsize(OUT_F3D),
    }
except Exception as exc:
    result["f3d_export"] = "FAIL " + str(exc)[:160]

# STEP 导出 (本脚本不 saveAs, 顺序无特殊要求)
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
            "iso": ((55, 55, 55), (0, 3, 0), (0, 1, 0)),
            "front": ((0, 0, 90), (0, 3, 0), (0, 1, 0)),
            "side": ((90, 0, 0), (0, 3, 0), (0, 1, 0)),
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
