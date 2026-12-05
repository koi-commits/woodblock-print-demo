"""印承千年 —— 参数化零件（build123d + bd_warehouse）。

每个零件一个函数，返回 build123d Solid，坐标即装配坐标（摆臂上的零件为“下位设计姿态”）。
所有尺寸取自 params.py。build_parts() 返回带元数据的零件表（组别/材料/类别/BOM 键/爆炸偏移）。
"""
from __future__ import annotations
import math
from dataclasses import dataclass, field
import build123d as bd
from build123d import Solid, Plane, Vector, Location
from bd_warehouse.fastener import SocketHeadCapScrew, HexNut
import params as P
import kinematics as K

DEG = math.pi / 180
EDGE_LOG: dict[str, str] = {}      # 零件名 -> 外露棱边处理结果（倒圆/倒角/未处理）


# =============================================================== 几何工具
def box(x0, x1, y0, y1, z0, z1):
    return Solid.make_box(x1 - x0, y1 - y0, z1 - z0, Plane(origin=(x0, y0, z0)))


def cyl(r, p0, p1):
    v = Vector(*p1) - Vector(*p0)
    return Solid.make_cylinder(r, v.length, Plane(origin=p0, z_dir=v))


def tube(ro, ri, p0, p1):
    return cyl(ro, p0, p1) - cyl(ri, p0, p1)


def sphere(r, c):
    return Solid.make_sphere(r).moved(Location(c))


def S(shape):
    """把布尔结果规整成单个 Solid。"""
    if isinstance(shape, Solid):
        return shape
    sols = shape.solids()
    if len(sols) == 1:
        return sols[0]
    out = sols[0]
    for s in sols[1:]:
        out = out.fuse(s)
    return out.solids()[0] if len(out.solids()) == 1 else out


def soften(solid, r, name=None, mode="fillet", edges=None):
    """外露棱边倒圆（失败则倒角，再失败保持原样并记录）。"""
    es = edges if edges is not None else solid.edges()
    try:
        out = solid.fillet(r, es) if mode == "fillet" else solid.chamfer(r, None, es)
        if name:
            EDGE_LOG[name] = f"{'R' if mode == 'fillet' else 'C'}{r}"
        return out
    except Exception:
        try:
            out = solid.chamfer(min(r, 0.5), None, es)
            if name:
                EDGE_LOG[name] = f"C{min(r, 0.5)}（倒圆失败改倒角）"
            return out
        except Exception:
            if name:
                EDGE_LOG[name] = "未处理（内核倒圆/倒角失败）"
            return solid


def yedges(solid):
    return [e for e in solid.edges() if abs(e.tangent_at(0.5).Y) > 0.999]


def poly_prism_xz(pts, y0, y1):
    w = bd.Wire.make_polygon([Vector(x, y0, z) for x, z in pts], close=True)
    return Solid.extrude(bd.Face(w), Vector(0, y1 - y0, 0))


def poly_prism_xy(pts, z0, z1):
    w = bd.Wire.make_polygon([Vector(x, y, z0) for x, y in pts], close=True)
    return Solid.extrude(bd.Face(w), Vector(0, 0, z1 - z0))


def knurled(r, p0, p1, n, depth, name=None):
    """直纹滚花圆柱（DIN 82 RAA 式，V 形齿槽 n 条）。"""
    v = Vector(*p1) - Vector(*p0)
    L = v.length
    body = Solid.make_cylinder(r, L)
    w = 2 * math.pi * r / n * 0.45
    tri = poly_prism_xy([(r - depth, 0), (r + 0.6, -w), (r + 0.6, w)], -0.1, L + 0.1)
    cutters = [tri.moved(Location((0, 0, 0), (0, 0, 1), 360 * i / n)) for i in range(n)]
    cut = cutters[0]
    for c in cutters[1:]:
        cut = cut.fuse(c)
    body = S(body - cut)
    try:
        ends = [e for e in body.edges() if e.geom_type == bd.GeomType.CIRCLE]
        body = body.chamfer(0.3, None, ends) if ends else body
    except Exception:
        pass
    if name:
        EDGE_LOG[name] = f"滚花 {n} 齿 × 深 {depth}"
    return body.moved(Location(Plane(origin=p0, z_dir=v)))


def place_fastener(f, origin, shank_dir):
    s = Solid(f.wrapped)
    d = Vector(*shank_dir)
    return s.moved(Location(Plane(origin=origin, z_dir=-d)))


def shcs(size, length, head_bottom, shank_dir):
    return place_fastener(SocketHeadCapScrew(size=size, length=length, fastener_type="iso4762", simple=True),
                          head_bottom, shank_dir)


def hexnut(size, bottom, axis_dir):
    n = HexNut(size=size, fastener_type="iso4032", simple=True)
    return Solid(n.wrapped).moved(Location(Plane(origin=bottom, z_dir=Vector(*axis_dir))))


def helix_spring(p0, p1, mean_r, wire, turns):
    """真实螺旋弹簧实体：圆截面沿螺旋线扫掠，两端各留 wire/2 使端圈落在端面内。"""
    v = Vector(*p1) - Vector(*p0)
    L = v.length
    h = L - wire - 0.02
    pitch = h / turns
    hx = bd.Helix(pitch=pitch, height=h, radius=mean_r)
    prof = bd.Face(bd.Wire.make_circle(wire / 2, Plane(origin=hx.position_at(0), z_dir=hx.tangent_at(0))))
    sp = Solid.sweep(prof, hx, is_frenet=True)
    sp = sp.moved(Location((0, 0, wire / 2 + 0.01)))
    return sp.moved(Location(Plane(origin=p0, z_dir=v)))


def annular_slot(cx, cy, r_mid, half_w, a0, a1, z0, z1, plane="xy", n=96):
    """圆弧槽（极角 a0→a1，度）。plane='xy' 极角 = atan2(y,x)；plane='xz' 点 = c + r(sin a, cos a)。"""
    ro, ri = r_mid + half_w, r_mid - half_w
    angs = [a0 + (a1 - a0) * i / n for i in range(n + 1)]

    def pt(r, a):
        a *= DEG
        return (cx + r * math.cos(a), cy + r * math.sin(a)) if plane == "xy" else (cx + r * math.sin(a), cy + r * math.cos(a))
    pts = [pt(ro, a) for a in angs] + [pt(ri, a) for a in reversed(angs)]
    if plane == "xy":
        prism = poly_prism_xy(pts, z0, z1)
        ends = [cyl(half_w, (*pt(r_mid, a), z0), (*pt(r_mid, a), z1)) for a in (a0, a1)]
    else:
        prism = poly_prism_xz(pts, z0, z1)
        ends = [cyl(half_w, (pt(r_mid, a)[0], z0, pt(r_mid, a)[1]), (pt(r_mid, a)[0], z1, pt(r_mid, a)[1])) for a in (a0, a1)]
    return prism.fuse(ends[0]).fuse(ends[1])


# =============================================================== 零件函数 —— 底板与基准
def base_plate():
    b = P.BASE
    s = soften(box(b["x0"], b["x1"], b["y0"], b["y1"], b["z0"], b["z1"]), b["fillet"], "base_plate")
    t = P.BASE_TEXT
    tx = bd.Text(t["text"], font_size=t["size"], font_path=t["font"], align=(bd.Align.CENTER, bd.Align.CENTER))
    txs = bd.extrude(tx, amount=t["depth"] + 0.2)
    pl = Plane(origin=(b["x1"] - t["depth"], t["y"], t["z"]), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
    s = s - txs.moved(Location(pl))
    for (x, y) in support_bolt_xy():
        s = s - cyl(2.5, (x, y, -5.0), (x, y, 0.0))
    return S(s)


def rubber_foot(i):
    x, y = P.FOOT["pts"][i]
    c = cyl(P.FOOT["d"] / 2, (x, y, P.BASE["z0"] - P.FOOT["h"]), (x, y, P.BASE["z0"]))
    return soften(c, 1.5, "rubber_foot", edges=[e for e in c.edges() if e.center().Z < P.BASE["z0"] - 1])


def datum_platform():
    d = P.DATUM
    s = soften(box(d["x0"], d["x1"], d["y0"], d["y1"], 0, d["z_top"]), 1.0, "datum_platform")
    for x, y in P.LOC_PINS:
        s = s - cyl(P.PIN_D / 2, (x, y, P.PIN_TOP - P.PIN_LEN - 0.01), (x, y, d["z_top"]))
    for x, y in P.THUMB_SCREWS:
        s = s - cyl(2.5, (x, y, 38.0), (x, y, d["z_top"]))
    pl = P.PLUNGER
    s = s - cyl(pl["body_d"] / 2, (d["x1"] - pl["body_len"] - 2, P.PLUNGERS["PX"]["pos"], 40.0), (d["x1"], P.PLUNGERS["PX"]["pos"], 40.0))
    return S(s)


def clamp_strip():
    st = P.STRIP
    s = soften(box(st["x0"], st["x1"], st["y0"], st["y1"], st["z0"], st["z0"] + st["t"]), 1.0, "clamp_strip")
    for x, y in P.LOC_PINS:
        s = s - cyl(P.PIN_D / 2, (x, y, st["z0"] - 1), (x, y, st["z0"] + st["t"] + 1))
    for x, y in P.THUMB_SCREWS:
        s = s - cyl(2.75, (x, y, st["z0"] - 1), (x, y, st["z0"] + st["t"] + 1))
    return S(s)


def loc_pin(i):
    x, y = P.LOC_PINS[i]
    c = cyl(P.PIN_D / 2, (x, y, P.PIN_TOP - P.PIN_LEN), (x, y, P.PIN_TOP))
    return soften(c, 0.4, "loc_pin", mode="chamfer")


def thumb_screw(i):
    x, y = P.THUMB_SCREWS[i]
    return shcs(P.THUMB["size"], P.THUMB["length"], (x, y, P.STRIP["z0"] + P.STRIP["t"]), (0, 0, -1))


def thumb_cap(i):
    x, y = P.THUMB_SCREWS[i]
    th = P.THUMB
    z0 = P.STRIP["z0"] + P.STRIP["t"] + th["cap_gap"]
    head_top = P.STRIP["z0"] + P.STRIP["t"] + 5.0
    k = knurled(th["cap_d"] / 2, (x, y, z0), (x, y, z0 + th["cap_h"]), 30, 0.4, "thumb_cap")
    k = k - cyl(4.37, (x, y, z0 - 0.1), (x, y, head_top))
    k = k - cyl(2.0, (x, y, head_top - 0.1), (x, y, z0 + th["cap_h"] + 0.1))
    return S(k)


# =============================================================== 木版底座 / 垫片 / 木版 / 微调
def block_base():
    b = P.BLOCK_BASE
    s = soften(box(b["x0"], b["x1"], b["y0"], b["y1"], 0, b["z_top"]), 1.0, "block_base")
    p = P.POCKET
    s = s - box(p["x0"], p["x1"], p["y0"], p["y1"], b["z_top"] - p["depth"], b["z_top"] + 1)
    return S(s)


def shim():
    p = P.POCKET
    s = box(p["x0"], p["x1"], p["y0"], p["y1"], P.BLOCK_BASE["z_top"] - p["depth"], P.BLOCK_BASE["z_top"])
    return soften(s, 0.3, "shim", mode="chamfer", edges=[e for e in s.edges() if e.center().Z > 29.5])


def woodblock():
    w = P.WOODBLOCK
    s = soften(box(w["x0"], w["x1"], w["y0"], w["y1"], w["z0"], w["z1"]), 0.5, "woodblock", mode="chamfer")
    pa = P.PATTERN
    z0, z1 = w["z1"] - pa["relief"], w["z1"] + 0.1
    # 浅浮雕（示意）：图案区内铲底 0.8，保留边框、远山、日轮、云纹为凸面（顶面仍为 Z=50）
    keep = box(pa["x0"], pa["x1"], pa["y0"], pa["y1"], z0, z1) - box(pa["x0"] + 2.5, pa["x1"] - 2.5, pa["y0"] + 2.5, pa["y1"] - 2.5, z0 - 1, z1 + 1)
    mountains = [(197.5, 167.5), (197.5, 282.5), (176, 282.5), (150, 266), (163, 250), (128, 224), (148, 207),
                 (137, 192), (160, 178), (168, 167.5)]
    keep = keep.fuse(poly_prism_xy(mountains, z0, z1))
    keep = keep.fuse(cyl(11.0, (104.0, 205.0, z0), (104.0, 205.0, z1)))
    for i, (xc, ya, yb) in enumerate([(116, 228, 270), (124, 238, 280), (132, 226, 262)]):
        keep = keep.fuse(box(xc - 0.9, xc + 0.9, ya, yb, z0, z1))
    bg = box(pa["x0"], pa["x1"], pa["y0"], pa["y1"], z0, z1) - keep
    s = s - bg
    r = P.REG_MARK
    for cx in (w["x0"] + r["inset"], w["x1"] - r["inset"]):
        for cy in (w["y0"] + r["inset"], w["y1"] - r["inset"]):
            s = s - box(cx - r["arm"], cx + r["arm"], cy - r["w"] / 2, cy + r["w"] / 2, w["z1"] - r["depth"], w["z1"] + 1)
            s = s - box(cx - r["w"] / 2, cx + r["w"] / 2, cy - r["arm"], cy + r["arm"], w["z1"] - r["depth"], w["z1"] + 1)
    return S(s)


def _knob_frame(face, pos):
    """返回 (原点 = 底座侧面上该轴线点, 外法线 n)。轴线高度 Z = KNOB.axis_z。"""
    z = P.KNOB["axis_z"]
    b = P.BLOCK_BASE
    if face == "x+":
        return Vector(b["x1"], pos, z), Vector(1, 0, 0)
    if face == "y-":
        return Vector(pos, b["y0"], z), Vector(0, -1, 0)
    if face == "y+":
        return Vector(pos, b["y1"], z), Vector(0, 1, 0)
    raise ValueError(face)


def _frame_box(o, n, s0, s1, half_w, z0, z1):
    """沿外法线 n 的 [s0,s1] × 宽 2·half_w × Z[z0,z1] 的盒子。"""
    a, b = o + n * s0, o + n * s1
    if abs(n.X) > 0.5:
        return box(min(a.X, b.X), max(a.X, b.X), o.Y - half_w, o.Y + half_w, z0, z1)
    return box(o.X - half_w, o.X + half_w, min(a.Y, b.Y), max(a.Y, b.Y), z0, z1)


def knob_bracket(key):
    k, kn = P.KNOB, (P.KNOBS[key] if key in P.KNOBS else P.PLUNGERS[key])
    o, n = _knob_frame(kn["face"], kn["pos"])
    s = soften(_frame_box(o, n, 0, k["bracket_t"], k["bracket_w"] / 2, k["bracket_z0"], k["bracket_z1"]), 1.0, "knob_bracket")
    hole_r = (P.PLUNGER["body_d"] if key in P.PLUNGERS else k["screw_d"]) / 2
    s = s - cyl(hole_r, tuple(o + n * -1), tuple(o + n * (k["bracket_t"] + 1)))
    return S(s)


def lead_screw(key):
    k, kn = P.KNOB, P.KNOBS[key]
    o, n = _knob_frame(kn["face"], kn["pos"])
    tip = o + n * (-5.0 + P.CONTACT_GAP)
    c = cyl(k["screw_d"] / 2, tuple(tip), tuple(o + n * 18.0))
    return soften(c, 0.3, "lead_screw", mode="chamfer")


def scale_ring(key):
    k, kn = P.KNOB, P.KNOBS[key]
    o, n = _knob_frame(kn["face"], kn["pos"])
    s0, s1 = k["bracket_t"], k["bracket_t"] + k["ring_t"]
    ring = tube(k["ring_d"] / 2, k["screw_d"] / 2 + 0.6, tuple(o + n * s0), tuple(o + n * s1))
    # 刻度：外圆周 24 条刻线
    pl = Plane(origin=tuple(o + n * s1), z_dir=tuple(n))
    tick = box(k["ring_d"] / 2 - 1.6, k["ring_d"] / 2 + 0.1, -0.15, 0.15, -0.3, 0.1)
    for i in range(24):
        ring = ring - tick.moved(Location(pl) * Location((0, 0, 0), (0, 0, 1), 15 * i))
    EDGE_LOG["scale_ring"] = "刻线 24 条"
    return S(ring)


def knob(key):
    k, kn = P.KNOB, P.KNOBS[key]
    o, n = _knob_frame(kn["face"], kn["pos"])
    s0 = k["bracket_t"] + k["ring_t"] + 2.0
    kb = knurled(k["d"] / 2, tuple(o + n * s0), tuple(o + n * (s0 + k["len"])), k["knurl_n"], k["knurl_depth"], "knob")
    kb = kb - cyl(k["screw_d"] / 2, tuple(o + n * (s0 - 1)), tuple(o + n * 18.0))
    return S(kb)


def spring_plunger(key):
    """M8 弹簧柱塞（外购标准件，示意：本体 + 伸出销，销端为球面）。"""
    pl = P.PLUNGER
    if key == "PX":
        y, z = P.PLUNGERS["PX"]["pos"], 40.0
        x_face = P.DATUM["x1"]
        body = cyl(pl["body_d"] / 2, (x_face - pl["body_len"], y, z), (x_face, y, z))
        tip_x = P.WOODBLOCK["x0"] - P.CONTACT_GAP
        nose = cyl(pl["nose_d"] / 2, (x_face, y, z), (tip_x - pl["nose_d"] / 2, y, z)).fuse(sphere(pl["nose_d"] / 2, (tip_x - pl["nose_d"] / 2, y, z)))
    else:
        x, z = P.PLUNGERS["PY"]["pos"], 40.0
        yf = P.BLOCK_BASE["y1"]
        body = cyl(pl["body_d"] / 2, (x, yf, z), (x, yf + 18.0, z))
        tip_y = P.WOODBLOCK["y1"] + P.CONTACT_GAP
        nose = cyl(pl["nose_d"] / 2, (x, yf, z), (x, tip_y + pl["nose_d"] / 2, z)).fuse(sphere(pl["nose_d"] / 2, (x, tip_y + pl["nose_d"] / 2, z)))
    return S(body.fuse(nose))


# =============================================================== 枢轴支座、轴承、阻尼器、扭簧
def support_bolt_xy():
    s = P.SUPPORT
    pts = []
    for side, yc in zip((0, 1), P.SUPPORT_Y):
        yb = yc - s["t"] / 2 - 7.5 if side == 0 else yc + s["t"] / 2 + 7.5
        pts += [(s["foot_x0"] + 5, yb), (s["foot_x1"] - 5, yb)]
    return pts


def support(side):
    s, yc = P.SUPPORT, P.SUPPORT_Y[side]
    y0, y1 = yc - s["t"] / 2, yc + s["t"] / 2
    up = box(s["x0"], s["x1"], y0, y1, 0, P.PIVOT[1]).fuse(cyl(s["top_r"], (P.PIVOT[0], y0, P.PIVOT[1]), (P.PIVOT[0], y1, P.PIVOT[1])))
    fy0, fy1 = (y0 - s["foot_out"] + s["t"], y1) if side == 0 else (y0, y1 + s["foot_out"] - s["t"])
    body = up.fuse(box(s["foot_x0"], s["foot_x1"], fy0, fy1, 0, s["foot_t"]))
    body = soften(S(body.clean()), 1.0, "support")
    px, pz = P.PIVOT
    b = P.BEARING
    if side == 0:
        body = body - cyl(b["D"] / 2, (px, y1 - b["B"], pz), (px, y1 + 1, pz)) - cyl(4.5, (px, y0 - 1, pz), (px, y1, pz))
        ts = P.TORSION_STOP
        body = body - cyl(ts["d"] / 2, (ts["x"], y0 - 1, ts["z"]), (ts["x"], y0 + 6, ts["z"]))
    else:
        body = body - cyl(b["D"] / 2, (px, y0 - 1, pz), (px, y0 + b["B"], pz)) - cyl(4.5, (px, y0, pz), (px, y1 + 1, pz))
    for x, y in support_bolt_xy()[2 * side: 2 * side + 2]:
        body = body - cyl(2.75, (x, y, -1), (x, y, s["foot_t"] + 1))
    return S(body)


def support_bolt(i):
    x, y = support_bolt_xy()[i]
    return shcs("M5-0.8", 12.0, (x, y, P.SUPPORT["foot_t"]), (0, 0, -1))


def flange_bearing(side):
    """F688ZZ 法兰深沟球轴承（标准件，按 d8 D16 B5 Df18 Bf1.1 建模，含密封盖示意槽）。"""
    b, px, pz = P.BEARING, P.PIVOT[0], P.PIVOT[1]
    yc = P.SUPPORT_Y[side]
    if side == 0:
        yb0, yb1, yf0, yf1 = yc, yc + 5, yc + 5, yc + 5 + b["Bf"]
    else:
        yb0, yb1, yf0, yf1 = yc - 5, yc, yc - 5 - b["Bf"], yc - 5
    body = tube(b["D"] / 2, b["d"] / 2, (px, yb0, pz), (px, yb1, pz)).fuse(tube(b["Df"] / 2, b["d"] / 2, (px, yf0, pz), (px, yf1, pz)))
    face_y = yf1 if side == 0 else yf0
    seal = tube(6.6, 5.2, (px, face_y - 0.2, pz), (px, face_y + 0.2, pz))
    return S(body - seal)


def pivot_shaft():
    c = cyl(P.SHAFT_D / 2, (P.PIVOT[0], P.SHAFT_Y[0], P.PIVOT[1]), (P.PIVOT[0], P.SHAFT_Y[1], P.PIVOT[1]))
    return soften(c, 0.5, "pivot_shaft", mode="chamfer")


def damper():
    d, px, pz = P.DAMPER, P.PIVOT[0], P.PIVOT[1]
    y0 = P.SUPPORT_Y[1] + P.SUPPORT["t"] / 2
    fl = box(px - d["flange_w"] / 2, px + d["flange_w"] / 2, y0, y0 + d["flange_t"], pz - d["flange_h"] / 2, pz + d["flange_h"] / 2)
    fl = soften(fl, 1.0)
    body = soften(cyl(d["d"] / 2, (px, y0 + d["flange_t"], pz), (px, y0 + d["flange_t"] + d["len"], pz)), 1.0, "damper")
    s = fl.fuse(body)
    s = s - cyl(P.SHAFT_D / 2, (px, y0 - 0.1, pz), (px, y0 + d["bore_depth"], pz))
    for dx in (-10, 10):
        s = s - cyl(1.6, (px + dx, y0 - 0.1, pz), (px + dx, y0 + d["flange_t"] + 0.1, pz))
    return S(s)


def collar():
    c, px, pz = P.COLLAR, P.PIVOT[0], P.PIVOT[1]
    y0, y1 = c["y0"], c["y0"] + c["len"]
    s = cyl(c["d"] / 2, (px, y0, pz), (px, y1, pz)).fuse(box(px - c["tab_w"] / 2, px + c["tab_w"] / 2, y0, y1, pz, pz + c["tab_r"]))
    s = soften(S(s), 0.5, "collar")
    s = s.fuse(cyl(c["pin_d"] / 2, (px, y1, pz + c["pin_r"]), (px, y1 + c["pin_len"], pz + c["pin_r"])))
    s = s - cyl(P.SHAFT_D / 2, (px, y0 - 1, pz), (px, y1 + 1, pz))
    return S(s)


def _leg_end(p_start, pin_c, clearance, z_end):
    """求一条从 p_start 出发、到 z=z_end 的直线腿，使其与销中心距离 = clearance，且销在其 +X 侧。"""
    sx, sz = p_start
    cx, cz = pin_c
    lo, hi = sx - 40, sx + 40
    for _ in range(80):
        x1 = 0.5 * (lo + hi)
        dx, dz = x1 - sx, z_end - sz
        L = math.hypot(dx, dz)
        cross = (dx * (cz - sz) - dz * (cx - sx)) / L
        # cross 的符号随方向变化；用 signed 距离保持销在腿的 +X 侧
        dist = abs(cross)
        side = (cx - (sx + dx * ((cz - sz) / dz))) if dz != 0 else 0
        if side > 0 and dist > clearance:
            lo = x1
        else:
            hi = x1
    return 0.5 * (lo + hi)


def torsion_spring():
    """扭簧（示意，占位）：6.5 圈 + 两条直腿。动腿压在轴环销 −X 侧，定腿靠在支座挡销 −X 侧。"""
    t, px, pz = P.TORSION, P.PIVOT[0], P.PIVOT[1]
    w = t["wire"]
    pitch = w + 0.2
    turns = t["turns"]
    hx = bd.Helix(pitch=pitch, height=pitch * turns, radius=t["mean_r"])
    prof = bd.Face(bd.Wire.make_circle(w / 2, Plane(origin=hx.position_at(0), z_dir=hx.tangent_at(0))))
    coil = Solid.sweep(prof, hx, is_frenet=True)
    # 局部 Z → 世界 +Y；局部 X → 世界 -X（起点在 −X 侧，6.5 圈后止于 +X 侧）
    y_start = t["y0"] + w / 2
    pl = Plane(origin=(px, y_start, pz), x_dir=(-1, 0, 0), z_dir=(0, 1, 0))
    coil = coil.moved(Location(pl))
    y_end = y_start + pitch * turns
    # 动腿
    c = P.COLLAR
    s0 = (px - t["mean_r"], pz)
    pin_c = (px, pz + c["pin_r"])
    x1 = _leg_end(s0, pin_c, c["pin_d"] / 2 + w / 2 + 0.02, pz + c["pin_r"] + 6)
    leg1 = cyl(w / 2, (s0[0], y_start, s0[1]), (x1, y_start, pz + c["pin_r"] + 6))
    # 定腿
    ts = P.TORSION_STOP
    s1 = (px + t["mean_r"], pz)
    x2 = _leg_end(s1, (ts["x"], ts["z"]), ts["d"] / 2 + w / 2 + 0.02, ts["z"] - 6)
    leg2 = cyl(w / 2, (s1[0], y_end, s1[1]), (x2, y_end, ts["z"] - 6))
    out = coil.fuse(leg1).fuse(leg2)
    out = out.fuse(sphere(w / 2, (s0[0], y_start, s0[1]))).fuse(sphere(w / 2, (s1[0], y_end, s1[1])))
    return S(out)


def torsion_stop_pin():
    ts = P.TORSION_STOP
    y0 = P.SUPPORT_Y[0] - P.SUPPORT["t"] / 2
    return soften(cyl(ts["d"] / 2, (ts["x"], y0 - ts["len"], ts["z"]), (ts["x"], y0 + 6, ts["z"])), 0.3, "torsion_stop_pin", mode="chamfer")


# =============================================================== 下限位、上位可调限位
def lower_post(side):
    lp = P.LOWER_POST
    y = lp["ys"][side]
    c = cyl(lp["d"] / 2, (lp["x"], y, 0), (lp["x"], y, P.ARM_PLATE_BOTTOM_Z))
    c = soften(c, 0.5, "lower_post", edges=[e for e in c.edges() if e.center().Z > 1])
    if side == 0:
        c = c - cyl(lp["magnet_d"] / 2, (lp["x"], lp["magnet_y"], P.ARM_PLATE_BOTTOM_Z - lp["magnet_h"]), (lp["x"], lp["magnet_y"], P.ARM_PLATE_BOTTOM_Z + 1))
    return S(c)


def magnet():
    lp = P.LOWER_POST
    return cyl(lp["magnet_d"] / 2, (lp["x"], lp["magnet_y"], P.ARM_PLATE_BOTTOM_Z - lp["magnet_h"]), (lp["x"], lp["magnet_y"], P.ARM_PLATE_BOTTOM_Z))


def steel_pin():
    lp = P.LOWER_POST
    return cyl(lp["steel_pin_d"] / 2, (lp["x"], lp["magnet_y"], P.ARM_PLATE_BOTTOM_Z), (lp["x"], lp["magnet_y"], P.ARM_PLATE_BOTTOM_Z + lp["steel_pin_h"]))


def stop_boss():
    b = P.STOP_BOSS
    s = soften(box(b["x0"], b["x1"], b["y0"], b["y1"], 0, b["z_top"]), 1.0, "stop_boss")
    ss = P.STOP_SCREW
    # 螺纹孔按螺钉模型的小径建模（螺纹啮合 = 同轴零间隙），使螺钉在任何 h 下都与限位座相连
    r = min(f.radius for f in stop_screw().faces() if f.geom_type == bd.GeomType.CYLINDER)
    return S(s - cyl(r, (ss["x"], ss["y"], -1), (ss["x"], ss["y"], b["z_top"] + 1)))


def stop_screw():
    ss = P.STOP_SCREW
    return shcs(ss["size"], ss["length"], (ss["x"], ss["y"], K.DESIGN_SCREW_TOP - ss["head_h"]), (0, 0, -1))


def stop_nut():
    ss = P.STOP_SCREW
    return hexnut(P.STOP_NUT["size"], (ss["x"], ss["y"], P.STOP_BOSS["z_top"]), (0, 0, 1))


# =============================================================== 摆臂
def arm_plate(side):
    y0, y1 = P.ARM_PLATE_Y[side]
    s = poly_prism_xz(P.ARM_PLATE_PROFILE, y0, y1)
    try:
        s = s.fillet(2.0, yedges(s))
    except Exception:
        pass
    s = soften(s, 0.5, "arm_plate")
    px, pz = P.PIVOT
    s = s - cyl(P.SHAFT_D / 2, (px, y0 - 1, pz), (px, y1 + 1, pz))
    for x in (sum(P.FRONT_BEAM_X) / 2, sum(P.REAR_BEAM_X) / 2):
        for z in P.BEAM_SCREW["zs"]:
            s = s - cyl(2.25, (x, y0 - 1, z), (x, y1 + 1, z))
    if side == 0:
        lp = P.LOWER_POST
        s = s - cyl(lp["steel_pin_d"] / 2, (lp["x"], lp["magnet_y"], P.ARM_PLATE_BOTTOM_Z - 1), (lp["x"], lp["magnet_y"], P.ARM_PLATE_BOTTOM_Z + lp["steel_pin_h"]))
    return S(s)


def _beam(xr, rear=False):
    s = soften(box(xr[0], xr[1], P.BEAM_Y[0], P.BEAM_Y[1], P.BEAM_Z[0], P.BEAM_Z[1]), 1.0, "beam")
    for y in P.ROD_Y:
        s = s - cyl(P.ROD_D / 2, (xr[0] - 1, y, P.ROD_Z), (xr[1] + 1, y, P.ROD_Z))
    xm = sum(xr) / 2
    for z in P.BEAM_SCREW["zs"]:
        s = s - cyl(2.0, (xm, P.BEAM_Y[0] - 1, z), (xm, P.BEAM_Y[0] + 8, z))
        s = s - cyl(2.0, (xm, P.BEAM_Y[1] - 8, z), (xm, P.BEAM_Y[1] + 1, z))
    if rear:
        s = s - cyl(9.0, (xr[0] - 1, P.UNIT_Y, P.UNIT_Z), (xr[1] + 1, P.UNIT_Y, P.UNIT_Z))
    return S(s)


def front_beam():
    return _beam(P.FRONT_BEAM_X)


def rear_beam():
    return _beam(P.REAR_BEAM_X, rear=True)


def beam_screw(i):
    side, k = divmod(i, 4)
    xm = sum(P.FRONT_BEAM_X) / 2 if k < 2 else sum(P.REAR_BEAM_X) / 2
    z = P.BEAM_SCREW["zs"][k % 2]
    if side == 0:
        return shcs(P.BEAM_SCREW["size"], P.BEAM_SCREW["length"], (xm, P.ARM_PLATE_Y[0][0], z), (0, 1, 0))
    return shcs(P.BEAM_SCREW["size"], P.BEAM_SCREW["length"], (xm, P.ARM_PLATE_Y[1][1], z), (0, -1, 0))


def guide_rod(i):
    y = P.ROD_Y[i]
    return soften(cyl(P.ROD_D / 2, (P.ROD_X[0], y, P.ROD_Z), (P.ROD_X[1], y, P.ROD_Z)), 0.3, "guide_rod", mode="chamfer")


def arm_handle():
    h = P.ARM_HANDLE
    z0 = P.BEAM_Z[1]
    zt = z0 + h["stem_h"]
    zg = zt + h["grip_d"] / 2 - 1
    s = cyl(h["stem_d"] / 2, (h["x"], h["y"], z0), (h["x"], h["y"], zt + 1))
    y0, y1 = h["y"] - h["grip_len"] / 2, h["y"] + h["grip_len"] / 2
    s = s.fuse(cyl(h["grip_d"] / 2, (h["x"], y0, zg), (h["x"], y1, zg)))
    s = s.fuse(sphere(h["grip_d"] / 2, (h["x"], y0, zg))).fuse(sphere(h["grip_d"] / 2, (h["x"], y1, zg)))
    return S(s)


def tens_bracket():
    b = P.TENS_BRACKET
    f = box(b["x0"], b["x0"] + b["flange_t"], b["y0"], b["y1"], b["z_bot"][0], b["z_top"][1])
    bot = box(b["x0"] + b["flange_t"], b["x1"], b["y0"], b["y1"], *b["z_bot"])
    top = box(b["x0"] + b["flange_t"], b["x1"], b["y0"], b["y1"], *b["z_top"])
    w1 = box(b["x0"] + b["flange_t"], b["x1"], b["y0"], b["y0"] + b["wall_t"], b["z_bot"][1], b["z_top"][0])
    w2 = box(b["x0"] + b["flange_t"], b["x1"], b["y1"] - b["wall_t"], b["y1"], b["z_bot"][1], b["z_top"][0])
    s = S(f.fuse(bot).fuse(top).fuse(w1).fuse(w2).clean())
    s = soften(s, 0.5, "tens_bracket")
    s = s - cyl(b["hole_d"] / 2, (b["x0"] - 1, P.UNIT_Y, P.UNIT_Z), (b["x0"] + b["flange_t"] + 1, P.UNIT_Y, P.UNIT_Z))
    t = P.TENS
    s = s - cyl(t["shaft_d"] / 2, (t["x"], t["y"], b["z_bot"][0] - 1), (t["x"], t["y"], b["z_top"][1] + 1))
    tl = P.TENS_LEVER
    px_, py_ = _polar_xy(t["x"], t["y"], tl["slot_r"], tl["slot_pin_world"])
    s = s - cyl(tl["slot_pin_d"] / 2, (px_, py_, b["z_top"][0] - 0.01), (px_, py_, b["z_top"][1] + 1))
    qx, qy = _polar_xy(t["x"], t["y"], tl["plunger_r"], tl["plunger_world"])
    s = s - cyl(P.PLUNGER_SMALL["body_d"] / 2, (qx, qy, b["z_top"][0] - 1), (qx, qy, b["z_top"][1] + 1))
    return S(s)


def _polar_xy(cx, cy, r, a):
    return cx + r * math.cos(a * DEG), cy + r * math.sin(a * DEG)


def _polar_xz(cx, cz, r, a):
    return cx + r * math.sin(a * DEG), cz + r * math.cos(a * DEG)


def tens_cam():
    """张紧偏心轮轴：竖直轴 Ø6 + 偏心轮 R9（偏心距 e=4，θ=0 时偏向 −X）。"""
    t = P.TENS
    s = cyl(t["shaft_d"] / 2, (t["x"], t["y"], t["shaft_z"][0]), (t["x"], t["y"], t["shaft_z"][1]))
    s = soften(s, 0.4, None, mode="chamfer")
    dsk = cyl(t["disk_r"], (t["x"] - P.TENS_E, t["y"], t["disk_z"][0]), (t["x"] - P.TENS_E, t["y"], t["disk_z"][1]))
    dsk = soften(dsk, 0.5, "tens_cam", mode="chamfer")
    return S(s.fuse(dsk))


def tens_lever():
    t, tl = P.TENS, P.TENS_LEVER
    z0, z1 = tl["z"]
    hub = soften(cyl(tl["hub_r"], (t["x"], t["y"], z0), (t["x"], t["y"], z1)), 0.8)
    arm = soften(box(t["x"] - tl["w"] / 2, t["x"] + tl["w"] / 2, t["y"] - tl["len"], t["y"], z0, z0 + 6.0), 1.0)
    gx, gy = t["x"], t["y"] - tl["len"]
    grip = soften(cyl(tl["grip_d"] / 2, (gx, gy, z0), (gx, gy, z0 + 6.0 + tl["grip_h"])), 2.0)
    s = S(hub.fuse(arm).fuse(grip))
    EDGE_LOG["tens_lever"] = "R0.8–R2"
    s = s - cyl(t["shaft_d"] / 2, (t["x"], t["y"], z0 - 1), (t["x"], t["y"], z1 + 1))
    # 底面圆弧限位槽（与支架上的销构成两端机械止挡）
    s = s - annular_slot(t["x"], t["y"], tl["slot_r"], tl["slot_pin_d"] / 2 + 0.1, tl["slot_pin_world"],
                         tl["slot_pin_world"] + P.TENS["theta_lock"], z0 - 0.1, z0 + 4.0, "xy")
    # 弹簧柱塞定位窝（放松位）
    qx, qy = _polar_xy(t["x"], t["y"], tl["plunger_r"], tl["plunger_world"])
    s = s - sphere(P.PLUNGER_SMALL["ball_d"] / 2 + 0.05, (qx, qy, z0 - 0.5))
    return S(s)


def tens_slot_pin():
    t, tl = P.TENS, P.TENS_LEVER
    x, y = _polar_xy(t["x"], t["y"], tl["slot_r"], tl["slot_pin_world"])
    zb = P.TENS_BRACKET["z_top"]
    return cyl(tl["slot_pin_d"] / 2, (x, y, zb[0]), (x, y, zb[1] + 3.5))


def tens_plunger_body():
    t, tl, ps = P.TENS, P.TENS_LEVER, P.PLUNGER_SMALL
    x, y = _polar_xy(t["x"], t["y"], tl["plunger_r"], tl["plunger_world"])
    zt = P.TENS_BRACKET["z_top"][1]
    s = cyl(ps["body_d"] / 2, (x, y, zt - ps["body_len"]), (x, y, zt))
    return S(s - cyl(ps["ball_d"] / 2, (x, y, zt - 4.0), (x, y, zt + 1)))


def tens_ball():
    t, tl, ps = P.TENS, P.TENS_LEVER, P.PLUNGER_SMALL
    x, y = _polar_xy(t["x"], t["y"], tl["plunger_r"], tl["plunger_world"])
    return sphere(ps["ball_d"] / 2, (x, y, P.TENS_BRACKET["z_top"][1] - 0.5))


def yoke():
    y = P.YOKE
    xc = P.TENS["x"] - P.TENS_E
    x0, x1 = xc - y["half_x_in"] - y["wall"], xc + y["half_x_in"] + y["wall"]
    s = soften(box(x0, x1, y["y0"], y["y1"], *y["z"]), 0.5, "yoke")
    s = s - box(xc - y["half_x_in"], xc + y["half_x_in"], y["slot_y"][0], y["slot_y"][1], y["z"][0] - 1, y["z"][1] + 1)
    s = s - cyl(P.ROD_D / 2, (x0 - 1, P.UNIT_Y, P.UNIT_Z), (xc - y["half_x_in"] + 0.5, P.UNIT_Y, P.UNIT_Z))
    return S(s)


# =============================================================== 钳口滑座
def union(*solids):
    """布尔并 + 体积校验（防止 OCC 偶发返回空结果）。"""
    out = solids[0]
    for o in solids[1:]:
        nxt = out.fuse(o)
        if nxt.volume < max(out.volume, o.volume) - 1e-6:
            raise RuntimeError("布尔并失败（体积异常）")
        out = nxt
    return S(out.clean())


def slide_body():
    L = P.LOWER_LIP
    jy0, jy1 = P.JAW_Y
    br, ch, lg = P.BRIDGE, P.CHEEK, P.LUG
    lip = box(P.JAW_FRONT_X, L["x1"], jy0, jy1, L["z0"], L["z1"])
    cheeks = [box(ch["x0"], ch["x1"], jy0, jy0 + ch["t"], L["z1"] - 0.5, ch["z1"] + 0.5),
              box(ch["x0"], ch["x1"], jy1 - ch["t"], jy1, L["z1"] - 0.5, ch["z1"] + 0.5)]
    bridge = box(br["x0"], br["x1"], jy0, jy1, br["z0"], br["z1"])
    hs = [box(P.FRONT_BEAM_X[1], P.FRONT_BEAM_X[1] + P.HOUSING_L, y0, y1, br["z1"] - 0.5, P.BEAM_Z[1]) for (y0, y1) in P.HOUSING_Y]
    lug = box(lg["x0"], lg["x1"], lg["y0"], lg["y1"], br["z1"] - 0.5, P.BEAM_Z[1])
    s = union(lip, *cheeks, bridge, *hs, lug)
    s = soften(s, 0.5, "slide_body")
    s = s - box(P.JAW_FRONT_X - 1, P.JAW_FRONT_X + P.JAW_DEPTH, P.PAD_Y[0], P.PAD_Y[1], L["z1"] - P.PAD_GROOVE, L["z1"] + 1)
    # 直线轴承座孔
    x0 = P.FRONT_BEAM_X[1]
    for y in P.ROD_Y:
        s = s - cyl(P.LM6UU["D"] / 2, (x0 - 1, y, P.ROD_Z), (x0 + 1.5 + P.LM6UU["L"], y, P.ROD_Z))
        s = s - cyl(3.5, (x0 - 1, y, P.ROD_Z), (x0 + P.HOUSING_L + 1, y, P.ROD_Z))
    # 筒体螺柱孔
    s = s - cyl(P.ROD_D / 2, (lg["x0"] - 1, P.UNIT_Y, P.UNIT_Z), (lg["x1"] + 1, P.UNIT_Y, P.UNIT_Z))
    # 铰销孔、偏心轴孔
    s = s - cyl(P.HINGE["d"] / 2, (P.HINGE["x"], jy0 - 1, P.HINGE["z"]), (P.HINGE["x"], jy1 + 1, P.HINGE["z"]))
    s = s - cyl(P.JAW_CAM["shaft_d"] / 2, (P.JAW_CAM["x"], jy0 - 1, P.JAW_CAM["z"]), (P.JAW_CAM["x"], jy1 + 1, P.JAW_CAM["z"]))
    # 常闭压簧上座孔
    cs = P.CLOSE_SPRING
    s = s - cyl(cs["seat_d_bridge"] / 2, (cs["x"], cs["y"], br["z0"] - 1), (cs["x"], cs["y"], br["z0"] + K.CS_POCKET))
    return S(s)


def lm6uu(i):
    l = P.LM6UU
    x0 = P.FRONT_BEAM_X[1] + 1.5
    y = P.ROD_Y[i]
    s = tube(l["D"] / 2, l["d"] / 2, (x0, y, P.ROD_Z), (x0 + l["L"], y, P.ROD_Z))
    off = (l["L"] - 13.5) / 2
    for xg in (x0 + off, x0 + l["L"] - off - l["groove_w"]):
        s = s - tube(l["D"] / 2 + 1, l["D"] / 2 - l["groove_d"], (xg, y, P.ROD_Z), (xg + l["groove_w"], y, P.ROD_Z))
    return S(s)


def lower_pad():
    return box(P.JAW_FRONT_X, P.JAW_FRONT_X + P.JAW_DEPTH, P.PAD_Y[0], P.PAD_Y[1], P.LOWER_LIP["z1"] - P.PAD_GROOVE, P.LOWER_LIP["z1"])


def upper_pad():
    z0 = P.CONTACT_Z_LOW + P.PAPER_T
    return box(P.JAW_FRONT_X, P.JAW_FRONT_X + P.JAW_DEPTH, P.PAD_Y[0], P.PAD_Y[1], z0, z0 + P.PAD_T)


def upper_lip():
    u = P.UPPER_LIP
    z0 = P.CONTACT_Z_LOW + P.PAPER_T + P.PAD_T
    front = soften(box(P.JAW_FRONT_X, u["front_x1"], P.JAW_Y[0], P.JAW_Y[1], z0, u["z_top"]), 0.5)
    ty0, ty1 = u["tail_y"]
    mid = box(u["front_x1"] - 0.5, 266.0, ty0, ty1, 54.0, u["tail_z"][1])
    tail = box(265.5, u["tail_x1"], ty0, ty1, *u["tail_z"])
    boss = cyl(u["boss_r"], (P.HINGE["x"], ty0, P.HINGE["z"]), (P.HINGE["x"], ty1, P.HINGE["z"]))
    rear = soften(S(mid.fuse(tail).fuse(boss).clean()), 0.5)
    s = S(front.fuse(rear))
    EDGE_LOG["upper_lip"] = "R0.5"
    s = s - cyl(P.HINGE["d"] / 2, (P.HINGE["x"], ty0 - 1, P.HINGE["z"]), (P.HINGE["x"], ty1 + 1, P.HINGE["z"]))
    cs = P.CLOSE_SPRING
    s = s - cyl(cs["seat_d_lip"] / 2, (cs["x"], cs["y"], u["z_top"] - K.CS_POCKET), (cs["x"], cs["y"], u["z_top"] + 1))
    return S(s)


def hinge_pin():
    return soften(cyl(P.HINGE["d"] / 2, (P.HINGE["x"], P.JAW_Y[0], P.HINGE["z"]), (P.HINGE["x"], P.JAW_Y[1], P.HINGE["z"])), 0.2, "hinge_pin", mode="chamfer")


def close_spring(p0=None, p1=None):
    cs = P.CLOSE_SPRING
    if p0 is None:
        p0, p1 = K.closing_spring_ends(0.0)
    return helix_spring(p0, p1, (cs["od"] - cs["wire"]) / 2, cs["wire"], cs["turns"])


def jaw_cam():
    j = P.JAW_CAM
    s = soften(cyl(j["shaft_d"] / 2, (j["x"], j["y0"], j["z"]), (j["x"], j["y1"], j["z"])), 0.4, None, mode="chamfer")
    for y in j["disk_ys"]:
        dsk = cyl(j["disk_r"], (j["x"], y, j["z"] + j["e"]), (j["x"], y + j["disk_w"], j["z"] + j["e"]))
        s = s.fuse(soften(dsk, 0.5, None, mode="chamfer"))
    EDGE_LOG["jaw_cam"] = "C0.4–C0.5"
    return S(s)


def jaw_bracket():
    b = P.JAW_BRACKET
    s = soften(box(b["x0"], b["x1"], b["y0"], b["y1"], b["z0"], b["z1"]), 1.0, "jaw_bracket")
    j, jl = P.JAW_CAM, P.JAW_LEVER
    s = s - cyl(j["shaft_d"] / 2, (j["x"], b["y0"] - 1, j["z"]), (j["x"], b["y1"] + 1, j["z"]))
    px_, pz_ = _polar_xz(j["x"], j["z"], jl["slot_r"], jl["slot_pin_world"])
    s = s - cyl(jl["slot_pin_d"] / 2, (px_, b["y0"] - 1, pz_), (px_, b["y0"] + 6, pz_))
    qx, qz = _polar_xz(j["x"], j["z"], jl["plunger_r"], jl["plunger_world"])
    s = s - cyl(P.PLUNGER_SMALL["body_d"] / 2, (qx, b["y0"] - 1, qz), (qx, b["y0"] + P.PLUNGER_SMALL["body_len"], qz))
    return S(s)


def jaw_lever():
    j, jl = P.JAW_CAM, P.JAW_LEVER
    y0, y1 = jl["y0"], jl["y0"] + jl["t"]
    hub = soften(cyl(jl["hub_r"], (j["x"], y0, j["z"]), (j["x"], y1, j["z"])), 0.8)
    arm = soften(box(-jl["w"] / 2, jl["w"] / 2, y0, y1 - 1.0, 0, jl["len"]), 1.0)
    arm = arm.moved(Location((j["x"], 0, j["z"])) * Location((0, 0, 0), (0, 1, 0), jl["beta"]))
    ex, ez = _polar_xz(j["x"], j["z"], jl["len"], jl["beta"])
    grip = soften(cyl(jl["grip_d"] / 2, (ex, y0 - jl["grip_len"], ez), (ex, y1 - 1.0, ez)), 2.0)
    s = S(hub.fuse(arm).fuse(grip))
    EDGE_LOG["jaw_lever"] = "R0.8–R2"
    s = s - cyl(j["shaft_d"] / 2, (j["x"], y0 - 1, j["z"]), (j["x"], y1 + 1, j["z"]))
    s = s - annular_slot(j["x"], j["z"], jl["slot_r"], jl["slot_pin_d"] / 2 + 0.1, jl["slot_pin_world"],
                         jl["slot_pin_world"] - P.JAW_CAM["theta_open"], y1 - 3.0, y1 + 0.1, "xz")
    qx, qz = _polar_xz(j["x"], j["z"], jl["plunger_r"], jl["plunger_world"])
    s = s - sphere(P.PLUNGER_SMALL["ball_d"] / 2 + 0.05, (qx, y1 + 0.5, qz))
    return S(s)


def jaw_slot_pin():
    j, jl = P.JAW_CAM, P.JAW_LEVER
    x, z = _polar_xz(j["x"], j["z"], jl["slot_r"], jl["slot_pin_world"])
    y0 = P.JAW_BRACKET["y0"]
    return cyl(jl["slot_pin_d"] / 2, (x, y0 - 3.5, z), (x, y0 + 6, z))


def jaw_plunger_body():
    j, jl, ps = P.JAW_CAM, P.JAW_LEVER, P.PLUNGER_SMALL
    x, z = _polar_xz(j["x"], j["z"], jl["plunger_r"], jl["plunger_world"])
    y0 = P.JAW_BRACKET["y0"]
    s = cyl(ps["body_d"] / 2, (x, y0, z), (x, y0 + ps["body_len"], z))
    return S(s - cyl(ps["ball_d"] / 2, (x, y0 - 1, z), (x, y0 + 4.0, z)))


def jaw_ball():
    j, jl, ps = P.JAW_CAM, P.JAW_LEVER, P.PLUNGER_SMALL
    x, z = _polar_xz(j["x"], j["z"], jl["plunger_r"], jl["plunger_world"])
    return sphere(ps["ball_d"] / 2, (x, P.JAW_BRACKET["y0"] - 0.5, z))


# =============================================================== 限载单元
def barrel():
    b = P.BARREL
    y, z = P.UNIT_Y, P.UNIT_Z
    s = cyl(b["od"] / 2, (b["x0"], y, z), (b["x1"], y, z))
    s = soften(s, 0.5, "barrel", mode="chamfer")
    s = s - cyl(b["id"] / 2, (b["x0"] + b["wall"], y, z), (b["x1"] + 1, y, z))
    s = s.fuse(cyl(P.ROD_D / 2, (b["x0"] - b["stud_len"], y, z), (b["x0"], y, z)))
    return S(s)


def barrel_cap():
    c = P.CAP
    y, z = P.UNIT_Y, P.UNIT_Z
    s = soften(cyl(P.BARREL["od"] / 2, (c["x0"], y, z), (c["x1"], y, z)), 0.5, "barrel_cap", mode="chamfer")
    return S(s - cyl(c["hole"] / 2, (c["x0"] - 1, y, z), (c["x1"] + 1, y, z)))


def limit_sleeve():
    s = P.SLEEVE
    x1 = P.CAP["x0"]
    x0 = x1 - (P.SPRING["free_len"] - P.PRELOAD - P.X_MAX)
    return tube(s["od"] / 2, s["id"] / 2, (x0, P.UNIT_Y, P.UNIT_Z), (x1, P.UNIT_Y, P.UNIT_Z))


def main_spring(x=0.0):
    sp = P.SPRING
    p0 = (280.0 + x, P.UNIT_Y, P.UNIT_Z)
    p1 = (P.SPRING_REAR_X, P.UNIT_Y, P.UNIT_Z)
    return helix_spring(p0, p1, (sp["od"] - sp["wire"]) / 2, sp["wire"], sp["n_total"])


def pull_rod():
    x0 = 280.0 - WASHER_T() - P.HEAD_NUT_T
    return soften(cyl(P.ROD_D / 2, (x0, P.UNIT_Y, P.UNIT_Z), (P.ROD_END_X, P.UNIT_Y, P.UNIT_Z)), 0.3, "pull_rod", mode="chamfer")


def WASHER_T():
    return P.WASHER["t"]


def head_nut():
    x0 = 280.0 - WASHER_T() - P.HEAD_NUT_T
    return hexnut("M6-1", (x0, P.UNIT_Y, P.UNIT_Z), (1, 0, 0))


def washer():
    w = P.WASHER
    return tube(w["od"] / 2, w["id"] / 2, (280.0 - w["t"], P.UNIT_Y, P.UNIT_Z), (280.0, P.UNIT_Y, P.UNIT_Z))


def dial_nut():
    d = P.DIAL_NUT
    x0 = P.CAP["x1"]
    k = knurled(d["d"] / 2, (x0, P.UNIT_Y, P.UNIT_Z), (x0 + d["len"], P.UNIT_Y, P.UNIT_Z), 36, 0.3, "dial_nut")
    k = k - cyl(P.ROD_D / 2, (x0 - 1, P.UNIT_Y, P.UNIT_Z), (x0 + d["len"] + 1, P.UNIT_Y, P.UNIT_Z))
    # 后端面刻度（20 格）
    pl = Plane(origin=(x0 + d["len"], P.UNIT_Y, P.UNIT_Z), z_dir=(1, 0, 0))
    tick = box(d["d"] / 2 - 3.0, d["d"] / 2 - 0.6, -0.2, 0.2, -0.3, 0.1)
    for i in range(d["ticks"]):
        L = tick if i % 5 else box(d["d"] / 2 - 4.5, d["d"] / 2 - 0.6, -0.25, 0.25, -0.3, 0.1)
        k = k - L.moved(Location(pl) * Location((0, 0, 0), (0, 0, 1), 360 / d["ticks"] * i))
    return S(k)


# =============================================================== 示意纸张（仅装配 STEP，不参与干涉）
def paper_solid(profile):
    import numpy as np
    p = np.asarray(profile, dtype=float)
    d = np.gradient(p, axis=0)
    n = np.stack([-d[:, 1], d[:, 0]], axis=1)
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    n[n[:, 1] < 0] *= -1
    top = p + n * P.PAPER_T
    pts = [tuple(q) for q in p] + [tuple(q) for q in top[::-1]]
    # 去掉重复点
    clean = [pts[0]]
    for q in pts[1:]:
        if math.dist(q, clean[-1]) > 1e-4:
            clean.append(q)
    return poly_prism_xz(clean, P.PAPER["y0"], P.PAPER["y1"])


# =============================================================== 零件表
@dataclass
class Part:
    name: str
    solid: object
    group: str            # 运动组
    mat: str              # 材质键（网页 PBR / GLB 颜色）
    cat: str              # 标准件 / 3D 打印件 / 加工件 / 外购件
    bom: str              # BOM 合并键
    spec: str             # 规格/材料说明
    label: str            # 中文名称
    explode: tuple = (0, 0, 0)
    section: bool = False  # 剖切显示时被剖开（限载单元相关）


def build_parts():
    parts: list[Part] = []

    def add(name, solid, group, mat, cat, bom, spec, label, explode=(0, 0, 0), section=False):
        parts.append(Part(name, solid, group, mat, cat, bom, spec, label, explode, section))

    G, AR, SL = "ground", "arm", "slide"
    # 底板与基准
    add("base_plate", base_plate(), G, "walnut", "加工件", "底板", "胡桃木 350×450×20，前侧面浅刻“印承千年”", "底板", (0, 0, -40))
    for i in range(4):
        add(f"rubber_foot_{i+1}", rubber_foot(i), G, "rubber", "标准件", "橡胶脚垫", "Ø20×5 橡胶脚垫（背胶）", "橡胶脚垫", (0, 0, -80))
    add("datum_platform", datum_platform(), G, "walnut", "加工件", "基准垫高台", "胡桃木 30×240×50，预埋 M5 螺母", "基准垫高台", (-30, 0, 0))
    add("clamp_strip", clamp_strip(), G, "alu_champ", "加工件", "夹纸压条", "6061 铝 30×240×8，香槟金阳极", "夹纸压条", (-30, 0, 60))
    for i in range(2):
        add(f"loc_pin_{i+1}", loc_pin(i), G, "steel", "标准件", "定位销", "ISO 8734 Ø4×20 不锈钢圆柱销", "定位销", (-30, 0, 100))
        add(f"thumb_screw_{i+1}", thumb_screw(i), G, "steel", "标准件", "M5×16 内六角螺钉", "ISO 4762 M5×16 A2", "手拧螺钉", (-30, 0, 120))
        add(f"thumb_cap_{i+1}", thumb_cap(i), G, "cinnabar", "3D打印件", "手拧滚花帽", "PETG 朱砂红 Ø14×6，压装于 M5 螺钉头", "手拧滚花帽", (-30, 0, 145))
    # 木版
    add("block_base", block_base(), G, "alu_dark", "加工件", "木版底座", "6061 铝 140×140×30，深灰阳极，顶面 134×134×1 槽", "木版底座", (0, 0, 0))
    add("shim", shim(), G, "petg", "3D打印件", "承托垫片", "PETG 134×134×1", "承托垫片", (0, 0, 30))
    add("woodblock", woodblock(), G, "pear", "加工件", "木版", "梨木 130×130×20，图案区 120×120 浅浮雕（示意）", "木版", (0, 0, 70))
    for key in ("X", "Y", "T"):
        kn = P.KNOBS[key]
        nvec = _knob_frame(kn["face"], kn["pos"])[1]
        nm = {"X": "X", "Y": "Y", "T": "θ"}[key]
        ev = lambda s: tuple(float(v) for v in (nvec * s))
        add(f"knob_bracket_{key}", knob_bracket(key), G, "petg", "3D打印件", "微调座", "PETG 24×6×40，内嵌 M5×0.5 螺纹铜套", f"{nm} 微调座", ev(25))
        add(f"lead_screw_{key}", lead_screw(key), G, "steel", "标准件", "微调螺杆", "M5×0.5 细牙螺杆 L=23 不锈钢", f"{nm} 微调螺杆", ev(45))
        add(f"scale_ring_{key}", scale_ring(key), G, "petg", "3D打印件", "刻度环", "PETG Ø18×2，24 格刻线", f"{nm} 刻度环", ev(60))
        add(f"knob_{key}", knob(key), G, "cinnabar", "加工件", "滚花微调旋钮", "6061 铝 Ø16×10 直纹滚花，朱砂红阳极", f"{nm} 微调旋钮", ev(80))
    add("knob_bracket_PY", knob_bracket("PY"), G, "petg", "3D打印件", "微调座", "PETG 24×6×40", "复位柱塞座", (0, 25, 0))
    add("plunger_PX", spring_plunger("PX"), G, "steel", "标准件", "弹簧柱塞 M8", "M8 弹簧柱塞（伸出销型）", "X 复位柱塞", (-45, 0, 0))
    add("plunger_PY", spring_plunger("PY"), G, "steel", "标准件", "弹簧柱塞 M8", "M8 弹簧柱塞（伸出销型）", "Y 复位柱塞", (0, 45, 0))
    # 支座、轴承、阻尼、扭簧
    for side in (0, 1):
        sgn = -1 if side == 0 else 1
        add(f"support_{'L' if side == 0 else 'R'}", support(side), G, "alu_dark", "加工件", "摆臂支座", "6061 铝，深灰阳极，F688 轴承座孔", "摆臂支座", (0, 50 * sgn, 0))
        add(f"bearing_{'L' if side == 0 else 'R'}", flange_bearing(side), G, "steel", "标准件", "法兰轴承 F688ZZ", "F688ZZ 8×16×5 法兰深沟球轴承", "法兰轴承", (0, 30 * sgn, 30))
    for i in range(4):
        add(f"support_bolt_{i+1}", support_bolt(i), G, "steel", "标准件", "M5×12 内六角螺钉", "ISO 4762 M5×12 A2", "支座螺钉", (0, 0, 40))
    add("damper", damper(), G, "alu_dark", "外购件", "旋转阻尼器", "旋转阻尼器 Ø20×15（示意尺寸，按选型替换）", "旋转阻尼器", (0, 90, 0))
    add("torsion_spring", torsion_spring(), G, "steel", "外购件", "扭簧", "扭簧 线径 1.2 中径 12.8 6.5 圈（占位）", "扭簧（上位偏置）", (0, -55, 0))
    add("torsion_stop_pin", torsion_stop_pin(), G, "steel", "标准件", "挡销 Ø4", "ISO 8734 Ø4×18", "扭簧挡销", (0, -40, 0))
    # 限位
    for side in (0, 1):
        add(f"lower_post_{side+1}", lower_post(side), G, "alu_dark", "加工件", "下限位柱", "6061 铝 Ø10×74", "下限位柱", (0, 0, -20))
    add("magnet", magnet(), G, "magnet", "标准件", "钕磁铁 Ø6×3", "N35 Ø6×3 磁铁（下位保持）", "下位磁吸", (0, 0, 30))
    add("stop_boss", stop_boss(), G, "alu_dark", "加工件", "上位限位座", "6061 铝 10×10×28，M5 螺纹", "上位限位座", (0, 0, -10))
    add("stop_screw", stop_screw(), "stop", "steel", "标准件", "M5×25 内六角螺钉", "ISO 4762 M5×25（上位可调限位螺钉）", "上位限位螺钉", (0, 0, 45))
    add("stop_nut", stop_nut(), G, "steel", "标准件", "M5 六角螺母", "ISO 4032 M5（锁紧）", "锁紧螺母", (0, 0, 25))
    # 摆臂（随摆臂转动）
    add("pivot_shaft", pivot_shaft(), AR, "steel", "标准件", "枢轴 Ø8 光轴", "Ø8 h6 光轴 L=255 不锈钢", "枢轴 Ø8", (0, 0, 60))
    add("collar", collar(), AR, "steel", "加工件", "扭簧驱动轴环", "45 钢 Ø18×8 带拨销，顶丝固定", "扭簧轴环", (0, -80, 60))
    for side in (0, 1):
        sgn = -1 if side == 0 else 1
        add(f"arm_plate_{'L' if side == 0 else 'R'}", arm_plate(side), AR, "alu_dark", "加工件", "摆臂侧板", "6061 铝 t5，深灰阳极", "摆臂侧板", (0, 45 * sgn, 90))
    add("steel_pin", steel_pin(), AR, "steel", "标准件", "吸合钢销 Ø4×4", "Ø4×4 碳钢销（与磁铁吸合）", "吸合钢销", (0, -45, 60))
    add("front_beam", front_beam(), AR, "alu_dark", "加工件", "前横梁（光轴座）", "6061 铝 14×186×20，深灰阳极", "前横梁 / 光轴座", (-20, 0, 110))
    add("rear_beam", rear_beam(), AR, "alu_dark", "加工件", "后横梁（光轴座）", "6061 铝 14×186×20，深灰阳极", "后横梁 / 光轴座", (20, 0, 110))
    for i in range(8):
        sgn = -1 if i < 4 else 1
        add(f"beam_screw_{i+1}", beam_screw(i), AR, "steel", "标准件", "M4×12 内六角螺钉", "ISO 4762 M4×12 A2", "横梁螺钉", (0, 75 * sgn, 90))
    for i in range(2):
        add(f"guide_rod_{i+1}", guide_rod(i), AR, "steel", "标准件", "光轴 Ø6×60", "Ø6 g6 光轴 L=60 轴承钢镀铬", "导向光轴 Ø6×60", (0, 0, 140))
    add("arm_handle", arm_handle(), AR, "cinnabar", "加工件", "摆臂把手", "6061 铝 T 形把手，朱砂红阳极", "摆臂把手", (-20, 0, 170))
    add("tens_bracket", tens_bracket(), AR, "alu_dark", "加工件", "张紧手柄座", "6061 铝 焊接/组合 U 形座", "张紧手柄座", (40, 0, 120))
    add("tens_cam", tens_cam(), "tenscam", "steel", "加工件", "张紧偏心轮轴", "45 钢 偏心距 e=4", "张紧偏心轮", (40, 0, 175))
    add("tens_lever", tens_lever(), "tenscam", "cinnabar", "加工件", "张紧手柄", "6061 铝 朱砂红阳极，底面圆弧限位槽", "张紧手柄", (40, 0, 205))
    add("tens_slot_pin", tens_slot_pin(), AR, "steel", "标准件", "限位销 Ø3", "ISO 8734 Ø3×6.5", "张紧手柄止挡销", (40, 0, 190))
    add("tens_plunger", tens_plunger_body(), AR, "steel", "标准件", "弹簧柱塞 M5", "M5 球头弹簧柱塞", "张紧手柄定位柱塞", (40, 0, 150))
    add("tens_ball", tens_ball(), "tball", "steel", "标准件", "(柱塞钢球)", "柱塞内 Ø3 钢球（随柱塞供货）", "柱塞钢球", (40, 0, 160))
    add("yoke", yoke(), "rod", "alu_champ", "加工件", "从动滑块（轭）", "6061 铝 香槟金阳极", "张紧从动件（轭）", (60, 0, 150))
    # 钳口滑座（随滑座平移）
    add("slide_body", slide_body(), SL, "alu_champ", "加工件", "钳口滑座", "6061 铝 香槟金阳极，下钳唇宽 160，2 mm 垫槽", "钳口滑座 / 下钳唇", (-60, 0, 30))
    for i in range(2):
        add(f"lm6uu_{i+1}", lm6uu(i), SL, "steel", "标准件", "直线轴承 LM6UU", "LM6UU 6×12×19", "直线轴承 LM6UU", (-60, 0, 60))
    add("lower_pad", lower_pad(), SL, "silicone", "标准件", "硅胶垫 2mm", "硅胶 2 mm 邵 A40，背胶", "下钳唇硅胶垫", (-60, 0, 10))
    add("hinge_pin", hinge_pin(), SL, "steel", "标准件", "铰销 Ø3×160", "Ø3×160 不锈钢销", "上钳唇铰销 Ø3", (-80, 0, 65))
    add("close_spring", close_spring(), "cspring", "steel", "外购件", "钳口常闭压簧", "压簧 线径 0.8 外径 6 （占位）", "钳口常闭压簧", (-80, 0, 110))
    add("jaw_cam", jaw_cam(), "jawcam", "steel", "加工件", "钳口偏心轴", "45 钢 Ø6，两偏心轮 R5 e=2", "钳口偏心轴", (-60, -30, 80))
    add("jaw_bracket", jaw_bracket(), SL, "alu_dark", "加工件", "钳口手柄座", "6061 铝 深灰阳极", "钳口手柄座", (-60, -45, 30))
    add("jaw_lever", jaw_lever(), "jawcam", "cinnabar", "加工件", "钳口手柄", "6061 铝 朱砂红阳极，圆弧限位槽", "钳口手柄", (-60, -75, 30))
    add("jaw_slot_pin", jaw_slot_pin(), SL, "steel", "标准件", "限位销 Ø3", "ISO 8734 Ø3×9.5", "钳口手柄止挡销", (-60, -60, 30))
    add("jaw_plunger", jaw_plunger_body(), SL, "steel", "标准件", "弹簧柱塞 M5", "M5 球头弹簧柱塞", "钳口手柄定位柱塞", (-60, -55, 20))
    add("jaw_ball", jaw_ball(), "jball", "steel", "标准件", "(柱塞钢球)", "柱塞内 Ø3 钢球（随柱塞供货）", "柱塞钢球", (-60, -65, 20))
    # 上钳唇（随铰销转动）
    add("upper_lip", upper_lip(), "lip", "alu_champ", "加工件", "上钳唇", "6061 铝 香槟金阳极", "上钳唇", (-80, 0, 90))
    add("upper_pad", upper_pad(), "lip", "silicone", "标准件", "硅胶垫 2mm", "硅胶 2 mm 邵 A40，背胶", "上钳唇硅胶垫", (-80, 0, 75))
    # 限载单元（筒体随滑座；拉杆组随张紧输出）
    add("barrel", barrel(), SL, "alu_dark", "加工件", "限载筒体", "6061 铝 Ø16×50（含 M6 螺柱）", "限载筒体 Ø16×50", (10, 0, 200), True)
    add("barrel_cap", barrel_cap(), SL, "alu_dark", "加工件", "筒体端盖", "6061 铝 Ø16×4", "筒体端盖", (35, 0, 200), True)
    add("limit_sleeve", limit_sleeve(), SL, "steel", "加工件", "后备限位套", "不锈钢管 Ø8×0.75 L=22（x_max=10）", "后备限位套（挡圈）", (25, 0, 230), True)
    add("main_spring", main_spring(0.0), "mspring", "steel", "外购件", "限载压簧", "压簧 线径0.5 外径10 自由长40 总圈12（占位）", "限载压簧", (15, 0, 245), True)
    add("pull_rod", pull_rod(), "rod", "steel", "标准件", "M6 拉杆", "M6 全牙螺杆 L≈54 不锈钢", "拉杆 M6", (30, 0, 265), True)
    add("head_nut", head_nut(), "rod", "steel", "标准件", "M6 六角螺母", "ISO 4032 M6", "拉杆头螺母", (0, 0, 265), True)
    add("washer", washer(), "rod", "steel", "加工件", "弹簧垫圈座", "不锈钢 Ø11×2", "弹簧座垫圈", (5, 0, 250), True)
    add("dial_nut", dial_nut(), "rod", "cinnabar", "加工件", "预紧刻度螺母", "6061 铝 M6 Ø18×7 滚花 20 格刻度，朱砂红", "预紧调节螺母（刻度环）", (45, 0, 215), True)
    return parts


GROUP_ORDER = ["ground", "stop", "arm", "slide", "lip", "jawcam", "tenscam", "rod", "jball", "tball", "cspring", "mspring"]
