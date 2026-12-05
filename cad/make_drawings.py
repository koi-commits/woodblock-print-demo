"""工程图（SVG）：总装三视图（HLR 消隐投影）+ 限载单元剖视图（Y=225 平面剖切）。

  python make_drawings.py
输出：
  drawings/assembly_three_view_S3_h6.svg   第一角投影：主视（自 −Y）、俯视、左视（自 −X）；隐藏线不画
  drawings/limiter_section.svg            限载单元 Y=225 剖视：S0（x=0）与 S3（h=6，x=x_op）两个状态，
                                           标注 s=8、x_op≥1、x_max=10、u_in=u_c+x、F≤F_pre+k·s
"""
from __future__ import annotations
import json, math, os, time
import numpy as np
import build123d as bd
from build123d import Compound, GeomType, Location
import params as P
import kinematics as K
import parts as PT
import assembly as A

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "drawings")
FONT = "font-family:'Noto Sans CJK SC','Source Han Sans SC','WenQuanYi Zen Hei','Microsoft YaHei',sans-serif"


# ------------------------------------------------------------------ 几何 → 2D 折线
def edge_pts(e, tol=0.25):
    if e.geom_type == GeomType.LINE:
        return [e.position_at(0), e.position_at(1)]
    n = int(min(160, max(6, math.ceil(e.length / tol))))
    return [e.position_at(t) for t in np.linspace(0, 1, n)]


def proj(shape, origin, up, look):
    vis, hid = shape.project_to_viewport(origin, up, look)
    return [[(p.X, p.Y) for p in edge_pts(e)] for e in vis], [[(p.X, p.Y) for p in edge_pts(e)] for e in hid]


def basis(origin, up, look):
    d = np.subtract(look, origin).astype(float)
    d /= np.linalg.norm(d)
    u = np.asarray(up, float)
    r = np.cross(d, u)
    r /= np.linalg.norm(r)
    u = np.cross(r, d)
    return np.asarray(look, float), r, u


def to2d(pts3, B):
    o, r, u = B
    a = np.asarray(pts3, float) - o
    return list(zip(a @ r, a @ u))


def path_d(polys, sx, sy, ox, oy, close=False):
    out = []
    for pl in polys:
        if len(pl) < 2:
            continue
        s = "M" + " L".join(f"{ox + sx * x:.2f},{oy - sy * y:.2f}" for x, y in pl)
        out.append(s + (" Z" if close else ""))
    return " ".join(out)


# ------------------------------------------------------------------ 三视图
def three_view():
    run = A.get_runs()[6]
    sample = run.keyframes_cache["S3"]
    items = A.place(sample, 6, with_paper=True)
    comp = Compound(children=[s for _, s, _ in items])
    views = {
        # 名称: (视点, 上方向, 看向)
        "front": ((175, -3000, 40), (0, 0, 1), (175, 225, 40)),     # 主视：自 −Y 看，屏幕 x=X，y=Z
        "top": ((175, 225, 3000), (0, 1, 0), (175, 225, 40)),       # 俯视：屏幕 x=X，y=Y
        "left": ((-3000, 225, 40), (0, 0, 1), (175, 225, 40)),      # 左视：自 −X 看，屏幕 x=−Y，y=Z
    }
    res = {}
    cache = os.path.join(OUT, ".hlr_cache.json")
    sig = repr(views) + repr(sorted(n for n, _, _ in items))
    if os.path.exists(cache):
        c = json.load(open(cache))
        if c.get("sig") == sig and os.path.getmtime(cache) > max(os.path.getmtime(os.path.join(HERE, f)) for f in ("params.py", "parts.py", "kinematics.py")):
            res = c["res"]
    for k, (o, u, l) in views.items():
        if k in res:
            continue
        t0 = time.time()
        vis, _ = proj(comp, o, u, l)
        res[k] = vis
        print(f"  HLR {k}: {len(vis)} 条可见边，{time.time() - t0:.0f} s")
        json.dump(dict(sig=sig, res=res), open(cache, "w"))
    # 版面（mm → px，比例 1:2 → 1 mm = 1.6 px）
    S = 1.6
    W, H = 1520, 1300
    # 视图中心在 SVG 中的位置；look_at=(175,225,40)
    cx_front, cy_front = 420, 250
    cx_top, cy_top = 420, 840                          # 俯视在主视下方（第一角）
    cx_left, cy_left = 1110, 250                       # 左视在主视右方（第一角）
    L = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" style="background:#fff">',
         f'<style>text{{{FONT};fill:#222}} .v{{fill:none;stroke:#111;stroke-width:0.7;stroke-linejoin:round;stroke-linecap:round}}'
         f' .dim{{stroke:#c0392b;stroke-width:0.8;fill:none}} .dt{{fill:#c0392b;font-size:13px}} .ttl{{font-size:16px;font-weight:600}}</style>',
         '<defs><marker id="a" viewBox="0 0 10 10" refX="10" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse">'
         '<path d="M0,1 L10,5 L0,9 z" fill="#c0392b"/></marker></defs>']
    L.append(f'<path class="v" d="{path_d(res["front"], S, S, cx_front, cy_front)}"/>')
    L.append(f'<path class="v" d="{path_d(res["top"], S, S, cx_top, cy_top)}"/>')
    L.append(f'<path class="v" d="{path_d(res["left"], S, S, cx_left, cy_left)}"/>')

    def X(xw, cx):
        return cx + S * (xw - 175)

    def Zs(zw, cy):
        return cy - S * (zw - 40)

    def Ys(yw, cy):
        return cy - S * (yw - 225)

    def hdim(x0, x1, y, text, ext_from=None):
        s = f'<line class="dim" x1="{x0:.1f}" y1="{y:.1f}" x2="{x1:.1f}" y2="{y:.1f}" marker-start="url(#a)" marker-end="url(#a)"/>'
        s += f'<text class="dt" x="{(x0 + x1) / 2:.1f}" y="{y - 4:.1f}" text-anchor="middle">{text}</text>'
        if ext_from is not None:
            for xx in (x0, x1):
                s += f'<line class="dim" style="stroke-width:0.4" x1="{xx:.1f}" y1="{ext_from:.1f}" x2="{xx:.1f}" y2="{y + 4:.1f}"/>'
        return s

    def vdim(x, y0, y1, text, ext_from=None):
        s = f'<line class="dim" x1="{x:.1f}" y1="{y0:.1f}" x2="{x:.1f}" y2="{y1:.1f}" marker-start="url(#a)" marker-end="url(#a)"/>'
        s += f'<text class="dt" x="{x - 4:.1f}" y="{(y0 + y1) / 2 + 4:.1f}" text-anchor="end">{text}</text>'
        if ext_from is not None:
            for yy in (y0, y1):
                s += f'<line class="dim" style="stroke-width:0.4" x1="{ext_from:.1f}" y1="{yy:.1f}" x2="{x + 4:.1f}" y2="{yy:.1f}"/>'
        return s

    # 主视图标注
    yb = Zs(-20, cy_front) + 28
    L.append(hdim(X(0, cx_front), X(350, cx_front), yb, "350", Zs(-20, cy_front)))
    L.append(hdim(X(245, cx_front), X(320, cx_front), Zs(-20, cy_front) + 52, "75（钳口前缘 X245 → 枢轴 X320）"))
    L.append(vdim(X(0, cx_front) - 30, Zs(0, cy_front), Zs(50, cy_front), "50", X(40, cx_front)))
    L.append(vdim(X(0, cx_front) - 62, Zs(0, cy_front), Zs(53, cy_front), "53 枢轴", X(320, cx_front)))
    px, pz = X(320, cx_front), Zs(53, cy_front)
    L.append(f'<circle cx="{px:.1f}" cy="{pz:.1f}" r="3" fill="none" stroke="#c0392b"/>'
             f'<line class="dim" x1="{px - 8:.1f}" y1="{pz:.1f}" x2="{px + 8:.1f}" y2="{pz:.1f}"/>'
             f'<line class="dim" x1="{px:.1f}" y1="{pz - 8:.1f}" x2="{px:.1f}" y2="{pz + 8:.1f}"/>')
    # 钳口圆弧（R=75.06，Z 50 → 62）
    O = (320.0, 53.0)
    arc = []
    for z in np.linspace(50, 62, 40):
        d = K.delta_for_contact_z(z, 0.0)
        p = K.jaw_point(d, 0.0)
        arc.append((X(p[0], cx_front), Zs(p[1], cy_front)))
    L.append('<polyline fill="none" stroke="#c0392b" stroke-width="1.2" stroke-dasharray="4 3" points="'
             + " ".join(f"{a:.1f},{b:.1f}" for a, b in arc) + '"/>')
    L.append(f'<text class="dt" x="{arc[-1][0] - 10:.1f}" y="{arc[-1][1] - 26:.1f}" text-anchor="end">钳口真实圆弧轨迹 Z50→62（R=75.06）</text>')
    # 俯视图标注
    L.append(hdim(X(0, cx_top), X(350, cx_top), Ys(0, cy_top) + 28, "350", Ys(0, cy_top)))
    L.append(vdim(X(0, cx_top) - 30, Ys(450, cy_top), Ys(0, cy_top), "450", X(0, cx_top)))
    L.append(f'<text class="dt" x="{X(245, cx_top):.1f}" y="{Ys(450, cy_top) - 16:.1f}" text-anchor="middle">钳口前缘 X=245</text>'
             f'<line class="dim" style="stroke-dasharray:3 3" x1="{X(245, cx_top):.1f}" y1="{Ys(450, cy_top) - 12:.1f}" x2="{X(245, cx_top):.1f}" y2="{Ys(0, cy_top):.1f}"/>')
    # 左视图标注
    yl = Zs(-20, cy_left) + 28
    L.append(hdim(cx_left + S * (225 - 450), cx_left + S * (225 - 0), yl, "450", Zs(-20, cy_left)))
    # 标题与说明
    L.append(f'<text class="ttl" x="{cx_front:.0f}" y="40" text-anchor="middle">主视图（自 −Y 方向）</text>')
    L.append(f'<text class="ttl" x="{cx_left:.0f}" y="40" text-anchor="middle">左视图（自 −X 方向）</text>')
    L.append(f'<text class="ttl" x="{cx_top:.0f}" y="{cy_top - 395:.0f}" text-anchor="middle">俯视图</text>')
    notes = ["印承千年 · 木版水印初学者覆纸辅助印台 —— 总装三视图",
             "状态 S3（钳口夹纸、张紧手柄锁止，摆臂上位 h=6）；第一角投影",
             "比例约 1:2（SVG 中 1 mm = 1.6 px）；单位 mm",
             "坐标：底板上表面 Z=0，X 为拉纸方向，Y 宽度，Z 向上",
             "build123d HLR 消隐投影自动生成；不画隐藏线；尺寸为参考尺寸",
             "纸张为示意（非柔性仿真）；俯视图中纸遮住了木版"]
    for i, t in enumerate(notes):
        L.append(f'<text x="{W - 560}" y="{H - 150 + i * 20}" style="font-size:{15 if i == 0 else 12}px;{"font-weight:600" if i == 0 else ""}">{t}</text>')
    L.append(f'<rect x="{W - 575}" y="{H - 175}" width="560" height="155" fill="none" stroke="#111" stroke-width="1"/>')
    L.append(f'<rect x="8" y="8" width="{W - 16}" height="{H - 16}" fill="none" stroke="#111" stroke-width="1.5"/>')
    L.append("</svg>")
    fn = os.path.join(OUT, "assembly_three_view_S3_h6.svg")
    open(fn, "w", encoding="utf-8").write("\n".join(L))
    print("  →", fn)


# ------------------------------------------------------------------ 限载单元剖视
SEC_COLORS = {
    "barrel": "#7f93a8", "barrel_cap": "#6c7f94", "limit_sleeve": "#c9a227", "main_spring": "#c0392b",
    "pull_rod": "#8e8e8e", "head_nut": "#a0a0a0", "washer": "#5d8a6a", "dial_nut": "#d35400",
    "slide_body": "#d8c79a", "yoke": "#b9a26e", "tens_cam": "#7a7a7a", "tens_bracket": "#8a8f99",
    "rear_beam": "#9aa0aa", "front_beam": "#9aa0aa",
}
SEC_LABEL = {
    "barrel": "筒体 OD16×50", "barrel_cap": "端盖", "limit_sleeve": "后备限位套", "main_spring": "限载压簧",
    "pull_rod": "拉杆 M6", "head_nut": "拉杆头螺母", "washer": "弹簧座", "dial_nut": "预紧刻度螺母",
    "slide_body": "滑座（耳座）", "yoke": "轭（从动件）", "tens_cam": "偏心轮 e=4", "tens_bracket": "张紧手柄座",
    "rear_beam": "后横梁", "front_beam": "前横梁",
}
CLIP = (236.0, 362.0, P.UNIT_Y, 420.0, 66.0, 122.0)


def section_state(key, h=6):
    """返回该状态下（摆臂坐标系 = 设计姿态）各零件 Y≥225 半体及其 Y=225 剖面。"""
    run = A.get_runs()[h]
    sample = run.keyframes_cache[key]
    Ms = K.group_matrices(sample, h)
    inv = A.loc_from(np.linalg.inv(Ms["arm"]))
    clip = PT.box(*CLIP)
    out = []
    for name, s, p in A.place(sample, h):
        if name not in SEC_COLORS:
            continue
        s = s.moved(inv)
        bb = s.bounding_box()
        if not (bb.min.Y < P.UNIT_Y < bb.max.Y):
            continue
        half = s.intersect(clip)
        if half is not None and not hasattr(half, "wrapped"):     # ShapeList（例如弹簧被剖成多段）
            sols = [q for q in half if q.volume > 1e-9]
            half = Compound(children=sols) if sols else None
        if half is None or half.volume < 1e-6:
            continue
        faces = [f for f in half.faces() if abs(f.center().Y - P.UNIT_Y) < 1e-4 and abs(abs(f.normal_at().Y) - 1) < 1e-6]
        out.append((name, half, faces))
    return sample, out


def section_svg():
    look = (300.0, P.UNIT_Y, 88.0)
    origin = (300.0, -3000.0, 88.0)
    up = (0, 0, 1)
    B = basis(origin, up, look)
    S = 7.0   # 1 mm = 7 px
    W, H = 1600, 1420
    L = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" style="background:#fff">',
         f'<style>text{{{FONT};fill:#222}} .v{{fill:none;stroke:#111;stroke-width:0.9;stroke-linejoin:round}}'
         ' .dim{stroke:#1f4e9c;stroke-width:1.1;fill:none} .dt{fill:#1f4e9c;font-size:17px} .lb{font-size:14px;fill:#333}'
         ' .ttl{font-size:20px;font-weight:600} .ld{stroke:#555;stroke-width:0.7;fill:none}</style>',
         '<defs><marker id="a" viewBox="0 0 10 10" refX="10" refY="5" markerWidth="8" markerHeight="8" orient="auto-start-reverse">'
         '<path d="M0,1 L10,5 L0,9 z" fill="#1f4e9c"/></marker>'
         '<pattern id="hatch" width="6" height="6" patternUnits="userSpaceOnUse" patternTransform="rotate(45)">'
         '<line x1="0" y1="0" x2="0" y2="6" stroke="#000" stroke-width="0.8" stroke-opacity="0.55"/></pattern></defs>']
    k = K.spring_rate()
    F_pre = k * P.PRELOAD
    panels = [("S0", 420), ("S3", 930)]
    cx = 760
    for key, cy in panels:
        t0 = time.time()
        sample, items = section_state(key)
        print(f"  剖切 {key}: {len(items)} 个零件，{time.time() - t0:.0f} s")
        X = lambda xw: cx + S * (xw - look[0])
        Zs = lambda zw: cy - S * (zw - look[2])
        # 剖面填充
        for name, half, faces in items:
            for f in faces:
                polys = []
                for w in f.wires():
                    pts = []
                    for e in w.edges():
                        pts += [(p.X, p.Y, p.Z) for p in edge_pts(e, 0.1)]
                    polys.append(to2d(pts, B))
                d = path_d(polys, S, S, cx, cy, close=True)
                L.append(f'<path d="{d}" fill="{SEC_COLORS[name]}" fill-rule="evenodd" fill-opacity="0.85"/>')
                L.append(f'<path d="{d}" fill="url(#hatch)" fill-rule="evenodd"/>')
        # 可见轮廓（HLR）
        comp = Compound(children=[h for _, h, _ in items])
        vis, _ = proj(comp, origin, up, look)
        L.append(f'<path class="v" d="{path_d(vis, S, S, cx, cy)}"/>')
        # 引线标签（仅 S0 面板；按 X 排序、两行交错，避免重叠）
        if key == "S0":
            anchors = []
            for name, half, faces in items:
                if faces:
                    f = max(faces, key=lambda q: q.area)
                    c = f.center()
                    anchors.append((X(c.X), Zs(c.Z), SEC_LABEL[name]))
            anchors.sort()
            last = [-1e9, -1e9, -1e9]
            for i, (ax, ay, txt) in enumerate(anchors):
                row = i % 3
                ly = cy - 175 - 24 * row
                lx = max(ax, last[row] + 15 * len(txt) + 24)
                last[row] = lx
                L.append(f'<polyline class="ld" points="{ax:.1f},{ay:.1f} {ax:.1f},{ly + 10:.1f} {lx:.1f},{ly + 6:.1f}"/>'
                         f'<circle cx="{ax:.1f}" cy="{ay:.1f}" r="2.2" fill="#555"/>'
                         f'<text class="lb" x="{lx:.1f}" y="{ly:.1f}" text-anchor="middle">{txt}</text>')
        # 标注
        d, x, u = sample["d"], sample["x"], sample["uin"]
        washer_face = 280.0 + d + x          # 弹簧座前端（与弹簧接触面）在摆臂坐标系中的 X
        sleeve_front = 312.0 + d - (P.SPRING["free_len"] - P.PRELOAD - P.X_MAX)
        yz = Zs(88.0 + 13)
        L.append(f'<line class="dim" x1="{X(washer_face):.1f}" y1="{yz:.1f}" x2="{X(sleeve_front):.1f}" y2="{yz:.1f}" marker-start="url(#a)" marker-end="url(#a)"/>')
        for xx in (washer_face, sleeve_front):
            L.append(f'<line class="dim" style="stroke-width:0.5" x1="{X(xx):.1f}" y1="{Zs(88 + 4):.1f}" x2="{X(xx):.1f}" y2="{yz - 6:.1f}"/>')
        gap = sleeve_front - washer_face
        if key == "S0":
            L.append(f'<text class="dt" x="{(X(washer_face) + X(sleeve_front)) / 2:.1f}" y="{yz - 8:.1f}" text-anchor="middle">x_max = {gap:.1f}（后备限位，正常操作不触及）</text>')
        else:
            L.append(f'<text class="dt" x="{(X(washer_face) + X(sleeve_front)) / 2:.1f}" y="{yz - 8:.1f}" text-anchor="middle">x_max − x = {gap:.2f}</text>')
        # 弹簧长度
        sp_len = 312.0 + d - washer_face
        yz2 = Zs(88.0 - 16)
        L.append(f'<line class="dim" x1="{X(washer_face):.1f}" y1="{yz2:.1f}" x2="{X(312 + d):.1f}" y2="{yz2:.1f}" marker-start="url(#a)" marker-end="url(#a)"/>')
        L.append(f'<text class="dt" x="{(X(washer_face) + X(312 + d)) / 2:.1f}" y="{yz2 + 20:.1f}" text-anchor="middle">弹簧长 {sp_len:.2f} = 40 − 预压 8 − x</text>')
        # 偏心输入
        tx = 340.0
        if key == "S0":
            L.append(f'<line class="dim" x1="{X(tx - 4):.1f}" y1="{Zs(62):.1f}" x2="{X(tx + 4):.1f}" y2="{Zs(62):.1f}" marker-start="url(#a)" marker-end="url(#a)"/>'
                     f'<text class="dt" x="{X(tx):.1f}" y="{Zs(62) + 22:.1f}" text-anchor="middle">s = 2e = 8（偏心输入行程）</text>')
        title = ("S0 · 未张紧：x = 0，u_in = 0" if key == "S0" else
                 f"S3 · 张紧锁止（h = 6）：u_in = {u:.3f} = u_c {d:.3f} + x {x:.3f}；x_op = {x:.3f} ≥ 1 ✔")
        L.append(f'<text class="ttl" x="60" y="{cy - (250 if key == "S0" else 190):.0f}">{title}</text>')
        if key == "S3":
            # 滑座位移 u_c
            yy = Zs(88 + 15)
            L.append(f'<line class="dim" x1="{X(266):.1f}" y1="{yy:.1f}" x2="{X(266 + d):.1f}" y2="{yy:.1f}" marker-end="url(#a)"/>'
                     f'<line class="dim" style="stroke-width:0.5" x1="{X(266):.1f}" y1="{Zs(88 + 8):.1f}" x2="{X(266):.1f}" y2="{yy - 6:.1f}"/>'
                     f'<text class="dt" x="{X(266) - 8:.1f}" y="{yy + 5:.1f}" text-anchor="end">u_c = {d:.3f}（滑座 / 钳口实际移动）</text>')
            L.append(f'<text class="lb" x="60" y="{cy - 160:.0f}">（零件名称同上）</text>')
    # 公式框
    fx, fy = 60, H - 230
    lines = [
        "限载单元关系（串联弹性限力）",
        f"u_in = u_c + x　　　　u_in：偏心输入（0 → s = 2e = {P.S_IN:g}）；u_c：钳口实际移动；x：弹簧附加压缩",
        f"F = F_pre + k·x ≤ F_pre + k·s　　　　k = {k:.4f} N/mm，F_pre = k·δ_pre = {F_pre:.3f} N，F_max ≤ {F_pre + k * P.S_IN:.3f} N",
        f"x_op ≥ 1（S3 工作点）；x_max = {P.X_MAX:g}（后备限位）；预压 + 8 时弹簧长 {P.SPRING['free_len'] - P.PRELOAD - 8:.0f} > 并紧长 {P.SPRING['n_total'] * P.SPRING['wire']:.1f}：不并紧",
        "弹簧参数（线径 0.5、外径 10、自由长 40）与 u_c = 1 为占位值，F 与 h 需实验确定。",
    ]
    L.append(f'<rect x="{fx - 20}" y="{fy - 34}" width="{W - 80}" height="{len(lines) * 30 + 20}" fill="#f6f8fb" stroke="#1f4e9c"/>')
    for i, t in enumerate(lines):
        L.append(f'<text x="{fx}" y="{fy + i * 30}" style="font-size:{19 if i == 0 else 16}px;{"font-weight:600" if i == 0 else ""}">{t}</text>')
    L.append(f'<text class="ttl" x="60" y="50">限载单元剖视图 A–A（Y = 225 平面，自 −Y 方向看；摆臂坐标系，比例约 3.5:1，SVG 中 1 mm = 7 px）</text>')
    L.append(f'<text class="lb" x="60" y="76">剖面填充颜色区分零件；45° 细线为剖面线。由 build123d 布尔剖切 + HLR 投影自动生成，尺寸取自 kinematics.py 计算值。</text>')
    L.append(f'<rect x="8" y="8" width="{W - 16}" height="{H - 16}" fill="none" stroke="#111" stroke-width="1.5"/>')
    L.append("</svg>")
    fn = os.path.join(OUT, "limiter_section.svg")
    open(fn, "w", encoding="utf-8").write("\n".join(L))
    print("  →", fn)


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    import sys
    what = sys.argv[1] if len(sys.argv) > 1 else "all"
    if what in ("all", "section"):
        section_svg()
    if what in ("all", "three"):
        three_view()
