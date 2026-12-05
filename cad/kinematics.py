"""印承千年 —— 运动学：摆臂圆弧、滑座、限载单元、两个偏心手柄、示意纸张形状。

只依赖 numpy + params.py（不依赖 CAD 内核），供 assembly.py / 网页共同使用。
运行  python kinematics.py  会打印校核结果并导出 viewer/data/states.json(.js)。

符号约定
  Δ   : 摆臂相对“下位设计姿态”的转角（绕 +Y，正值使钳口升高）
  d   : 滑座沿摆臂 x 轴相对名义位置的位移（正值 = 朝操作者/枢轴方向，即拉纸方向）
  u_in: 张紧手柄输出件（拉杆）位移 = e(1 - cos θt)
  x   : 弹簧附加压缩量 = u_in - d     （u_in = u_c + x）
  α   : 上钳唇张开角（绕铰销，正值 = 前端抬起）
  θj  : 钳口偏心轮转角（0 = 闭合，-188° = 张开并过死点锁止）
  θt  : 张紧偏心轮转角（0 = 放松，188° = 张紧并过死点锁止）
"""
from __future__ import annotations
import json, math, os, sys
import numpy as np
import params as P

DEG = math.pi / 180.0
PX, PZ = P.PIVOT


# =============================================================== 基本变换
def Ry(a_deg, cx=0.0, cz=0.0):
    a = a_deg * DEG
    c, s = math.cos(a), math.sin(a)
    M = np.eye(4)
    M[0, 0], M[0, 2], M[2, 0], M[2, 2] = c, s, -s, c
    T1, T2 = np.eye(4), np.eye(4)
    T1[0, 3], T1[2, 3] = cx, cz
    T2[0, 3], T2[2, 3] = -cx, -cz
    return T1 @ M @ T2


def Rz(a_deg, cx=0.0, cy=0.0):
    a = a_deg * DEG
    c, s = math.cos(a), math.sin(a)
    M = np.eye(4)
    M[0, 0], M[0, 1], M[1, 0], M[1, 1] = c, -s, s, c
    T1, T2 = np.eye(4), np.eye(4)
    T1[0, 3], T1[1, 3] = cx, cy
    T2[0, 3], T2[1, 3] = -cx, -cy
    return T1 @ M @ T2


def T(x=0.0, y=0.0, z=0.0):
    M = np.eye(4)
    M[:3, 3] = (x, y, z)
    return M


def rot2(x, z, a_deg, cx, cz):
    """平面 XZ 内绕 (cx,cz) 按 Ry 约定旋转。"""
    a = a_deg * DEG
    c, s = math.cos(a), math.sin(a)
    dx, dz = x - cx, z - cz
    return cx + dx * c + dz * s, cz - dx * s + dz * c


# =============================================================== 摆臂 / 钳口
def jaw_point(delta, d=0.0):
    """钳口前缘夹纸接触点 P（XZ）。"""
    return rot2(P.P_LOW[0] + d, P.P_LOW[1], delta, PX, PZ)


def jaw_dir(delta):
    """钳口夹持面方向（沿摆臂 x 轴，指向枢轴侧）。"""
    a = delta * DEG
    return math.cos(a), -math.sin(a)


def delta_for_contact_z(z, d=0.0):
    lo, hi = -5.0, 15.0
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        if jaw_point(mid, d)[1] < z:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def phi_of_delta(delta):
    return P.PHI_LOW + delta


# =============================================================== 上位限位螺钉
def stop_screw_top(delta):
    """尾部底边（设计姿态 Z=ARM_TAIL_Z）转动后，在螺钉头外缘 x=xs+r 处的高度 = 螺钉头顶面。"""
    xs = P.STOP_SCREW["x"] + P.STOP_SCREW["head_d"] / 2
    # 尾部底边上一点 (x0, ARM_TAIL_Z) 转动后的 x 需等于 xs：解 x0
    lo, hi = 300.0, 360.0
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        if rot2(mid, P.ARM_TAIL_Z, delta, PX, PZ)[0] < xs:
            lo = mid
        else:
            hi = mid
    x0 = 0.5 * (lo + hi)
    return rot2(x0, P.ARM_TAIL_Z, delta, PX, PZ)[1], x0


# =============================================================== 钳口偏心手柄 → 上钳唇张角
def jaw_cam_center(thj):
    a = thj * DEG
    return P.JAW_CAM["x"] + P.JAW_CAM["e"] * math.sin(a), P.JAW_CAM["z"] + P.JAW_CAM["e"] * math.cos(a)


def _tail_clearance(alpha, thj):
    """偏心轮与上钳唇尾部顶面（线段）之间的间隙。"""
    cx, cz = jaw_cam_center(thj)
    hx, hz = P.HINGE["x"], P.HINGE["z"]
    x0, x1, zt = 266.0, P.UPPER_LIP["tail_x1"], P.UPPER_LIP["tail_z"][1]
    a = np.array(rot2(x0, zt, alpha, hx, hz))
    b = np.array(rot2(x1, zt, alpha, hx, hz))
    c = np.array([cx, cz])
    ab = b - a
    t = np.clip(np.dot(c - a, ab) / np.dot(ab, ab), 0, 1)
    q = a + t * ab
    dist = np.linalg.norm(c - q)
    # 圆心在线段上方为正
    n = np.array([-ab[1], ab[0]])
    n = n / np.linalg.norm(n)
    if n[1] < 0:
        n = -n
    sgn = 1.0 if np.dot(c - q, n) >= 0 else -1.0
    return sgn * dist - P.JAW_CAM["disk_r"]


def lip_alpha(thj, margin=0.02):
    if _tail_clearance(0.0, thj) >= margin:
        return 0.0
    lo, hi = 0.0, 40.0
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        if _tail_clearance(mid, thj) < margin:
            lo = mid
        else:
            hi = mid
    return hi


# =============================================================== 张紧偏心手柄 / 限载单元
def u_in_of(tht):
    return P.TENS_E * (1 - math.cos(tht * DEG))


def spring_rate():
    s = P.SPRING
    D = s["od"] - s["wire"]
    return s["G"] * s["wire"] ** 4 / (8 * D ** 3 * s["n_active"])


def spring_len(x):
    return (P.SPRING_REAR_X - 280.0) - x   # 设计：垫圈后端面 X=280（安装长 32）


# =============================================================== 纸张剖面
A_PT = (P.DATUM_EDGE_X, 50.0)
DATUM_SEG = [(P.PAPER["x0"], 50.0), A_PT]


def smoothstep(t):
    t = min(max(t, 0.0), 1.0)
    return t * t * (3 - 2 * t)


def plen(pts):
    p = np.asarray(pts)
    return float(np.sum(np.linalg.norm(np.diff(p, axis=0), axis=1)))


def _taut_z(B, x):
    pts = np.asarray(taut_span(B))
    return np.interp(x, pts[:, 0], pts[:, 1])


def draped_span(B, A, xa=130.0, n=400):
    """松弛（斜搭）族：拉直线 + 在 [xa, Bx] 上叠加 sin² 上拱，A=0 即拉直。"""
    bx, bz = B
    xx = np.linspace(70.0, bx, n)
    zz = _taut_z(B, xx)
    m = xx > xa
    zz[m] += A * np.sin(np.pi * (xx[m] - xa) / (bx - xa)) ** 2
    return list(zip(xx, zz))


def taut_span(B):
    bx, bz = B
    hb = max(bz - 50.0, 0.0)
    D = bx - 70.0
    if hb >= P.H_CRIT:
        return [A_PT, (bx, bz)]
    Dp = D * math.sqrt(hb / P.H_CRIT) if hb > 0 else 0.0
    xc = bx - Dp
    return [A_PT, (xc, 50.0), (bx, bz)]


def hump_span(B, excess, x0=210.0, W=30.0, n=200):
    bx, bz = B
    if excess <= 1e-9:
        return [A_PT, (bx, bz)]
    lo, hi = 0.0, 30.0
    for _ in range(60):
        A = 0.5 * (lo + hi)
        xi = np.linspace(0, 1, n)
        z = 50 + A * np.sin(np.pi * xi) ** 2
        seg = [A_PT] + list(zip(x0 + xi * W, z)) + [(bx, bz)]
        if plen(seg) - (bx - 70.0) < excess:
            lo = A
        else:
            hi = A
    return seg


def extend_to_length(pts, total, direction):
    """把折线沿 direction 延长到总长 total（用于钳口内段 / 自由段）。"""
    L = plen(pts)
    rem = total - L
    if rem < -1e-6:
        # 截断
        out = [pts[0]]
        acc = 0.0
        for p0, p1 in zip(pts[:-1], pts[1:]):
            seg = math.dist(p0, p1)
            if acc + seg >= total:
                f = (total - acc) / seg
                out.append((p0[0] + f * (p1[0] - p0[0]), p0[1] + f * (p1[1] - p0[1])))
                return out
            out.append(p1)
            acc += seg
        return out
    ex, ez = direction
    last = pts[-1]
    return list(pts) + [(last[0] + rem * ex, last[1] + rem * ez)]


def resample(pts, n=P.PAPER_N, total=P.PAPER["len"], snap=False):
    p = np.asarray(pts, dtype=float)
    seg = np.linalg.norm(np.diff(p, axis=0), axis=1)
    keep = np.concatenate([[True], seg > 1e-9])
    p = p[keep]
    s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))])
    st = np.linspace(0, min(total, s[-1]), n)
    out = np.stack([np.interp(st, s, p[:, 0]), np.interp(st, s, p[:, 1])], axis=1)
    # 折点（基准边、钳口前缘、贴版起点等）精确保留：把最近的采样点移到折点上，避免弦线“切角”穿入支承面
    if snap and len(p) > 2:
        d = np.diff(p, axis=0)
        a = np.arctan2(d[:, 1], d[:, 0])
        turn = np.abs((np.diff(a) + np.pi) % (2 * np.pi) - np.pi)
        used = set()
        for k in np.nonzero(turn > 0.5 * DEG)[0] + 1:
            if s[k] > st[-1]:
                continue
            i = int(round(s[k] / st[-1] * (n - 1))) if st[-1] > 0 else 0
            if 0 < i < n - 1 and i not in used:
                out[i] = p[k]
                used.add(i)
    return out


def angles_of(prof):
    d = np.diff(prof, axis=0)
    return np.arctan2(d[:, 1], d[:, 0])


def from_angles(th, start=(P.PAPER["x0"], 50.0), total=P.PAPER["len"]):
    ds = total / len(th)
    pts = [np.array(start)]
    for a in th:
        pts.append(pts[-1] + ds * np.array([math.cos(a), math.sin(a)]))
    return np.array(pts)


def full_profile(span, B, tdir, total=P.PAPER["len"]):
    pts = DATUM_SEG[:1] + span            # span 以 A 点开头
    pts = extend_to_length(pts, total, tdir)
    return resample(pts, snap=True)


def curl_profile(xa=110.0, R=30.0, ang=70.0):
    pts = [(P.PAPER["x0"], 50.0), (xa, 50.0)]
    for a in np.linspace(0, ang, 40)[1:]:
        r = a * DEG
        pts.append((xa + R * math.sin(r), 50.0 + R * (1 - math.cos(r))))
    r = ang * DEG
    return resample(extend_to_length(pts, P.PAPER["len"], (math.cos(r), math.sin(r))))


def arch_profile(excess, xa=110.0, W=100.0, n=300):
    if excess <= 1e-9:
        return resample(extend_to_length([(P.PAPER["x0"], 50.0), (xa, 50.0)], P.PAPER["len"], (1, 0)))
    lo, hi = 0.0, 80.0
    for _ in range(60):
        A = 0.5 * (lo + hi)
        xi = np.linspace(0, 1, n)
        arc = list(zip(xa + W * xi, 50 + 0.5 * A * (1 - np.cos(2 * np.pi * xi))))
        if plen(arc) - W < excess:
            lo = A
        else:
            hi = A
    pts = [(P.PAPER["x0"], 50.0)] + arc
    return resample(extend_to_length(pts, P.PAPER["len"], (1, 0)))


# =============================================================== 状态求解
def solve_lambda(B, L_free, D0=None):
    """松弛族：找上拱幅值 A 使自由段长度 = L_free（返回 A）。"""
    if plen(draped_span(B, 0.0)) >= L_free:
        return 0.0
    lo, hi = 0.0, 60.0
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if plen(draped_span(B, mid)) < L_free:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def solve_d_taut(delta, L_free):
    """纸张拉直（含局部贴版）时，由长度守恒求滑座位移 d。"""
    lo, hi = -3.0, 12.0
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        if plen(taut_span(jaw_point(delta, mid))) < L_free:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


class Run:
    """一个上位高度 h 下的完整 S0–S8 流程。"""

    def __init__(self, h):
        self.h = h
        self.k = spring_rate()
        self.d_h = delta_for_contact_z(50.0 + h, 0.0)
        self.d_mid_guess = delta_for_contact_z(P.Z_MID, 0.0)
        self.u_lock = u_in_of(P.TENS["theta_lock"])
        self.u_dc = u_in_of(180.0)
        self.alpha_open = lip_alpha(P.JAW_CAM["theta_open"])
        B3 = jaw_point(self.d_h, P.U_C)
        self.L_free = math.dist(A_PT, B3)
        self.L_jaw = P.PAPER["len"] - (P.DATUM_EDGE_X - P.PAPER["x0"]) - self.L_free
        self.D0 = None
        self.lam2 = solve_lambda(jaw_point(self.d_h, 0.0), self.L_free)   # S0/S2 上拱幅值
        self.d4 = solve_d_taut(0.0, self.L_free)
        self.screw_top, _ = stop_screw_top(self.d_h)
        # S4' : 钳口 Z=52，d 由纸长守恒决定（迭代）
        dl = self.d_mid_guess
        for _ in range(30):
            dd = solve_d_taut(dl, self.L_free)
            dl = delta_for_contact_z(P.Z_MID, dd)
        self.d_mid = dl
        self.dd_mid = solve_d_taut(dl, self.L_free)

    # ---------- 单个采样点
    def sample(self, delta, d, thj, tht, paper, extra=None):
        uin = u_in_of(tht)
        x = uin - d
        alpha = lip_alpha(thj)
        Bx, Bz = jaw_point(delta, d)
        s = dict(delta=delta, d=d, thj=thj, tht=tht, uin=uin, x=x, alpha=alpha,
                 jball=1 if abs(thj) < 0.5 else 0, tball=1 if abs(tht) < 0.5 else 0,
                 Px=Bx, Pz=Bz, F=self.k * (P.PRELOAD + max(x, 0.0)),
                 cs=[list(e) for e in closing_spring_ends(alpha)],
                 paper=np.round(paper, 3).tolist())
        if extra:
            s.update(extra)
        return s

    def paper_draped(self, delta, d):
        B = jaw_point(delta, d)
        A = solve_lambda(B, self.L_free)
        return full_profile(draped_span(B, A), B, jaw_dir(delta))

    def paper_taut(self, delta, d):
        B = jaw_point(delta, d)
        return full_profile(taut_span(B), B, jaw_dir(delta))

    def paper_slack(self, delta, d, clamped=True, excess=None):
        B = jaw_point(delta, d)
        if excess is None:
            excess = self.L_free - (B[0] - 70.0)
        if clamped:
            return full_profile(hump_span(B, excess), B, jaw_dir(delta))
        span = hump_span((B[0] + (self.L_free - (B[0] - 70.0) - excess), 50.0), excess)
        return full_profile(span, B, (1.0, 0.0))

    # ---------- 关键状态
    def keyframes(self):
        dh = self.d_h
        K = {}
        K["S0"] = self.sample(dh, 0.0, P.JAW_CAM["theta_open"], 0.0, self.paper_draped(dh, 0.0))
        K["S2"] = self.sample(dh, 0.0, 0.0, 0.0, self.paper_draped(dh, 0.0))
        K["S3"] = self.sample(dh, P.U_C, 0.0, P.TENS["theta_lock"], self.paper_taut(dh, P.U_C))
        K["S4p"] = self.sample(self.d_mid, self.dd_mid, 0.0, P.TENS["theta_lock"],
                               self.paper_taut(self.d_mid, self.dd_mid))
        K["S4"] = self.sample(0.0, self.d4, 0.0, P.TENS["theta_lock"], self.paper_taut(0.0, self.d4))
        K["S5"] = self.sample(0.0, 0.0, 0.0, 0.0, self.paper_slack(0.0, 0.0))
        flat = resample(extend_to_length([(P.PAPER["x0"], 50.0), (70.0, 50.0)], P.PAPER["len"], (1, 0)))
        K["S6"] = self.sample(0.0, 0.0, P.JAW_CAM["theta_open"], 0.0, flat)
        K["S7"] = self.sample(0.0, 0.0, P.JAW_CAM["theta_open"], 0.0, flat, dict(baren=[140.0, 225.0, 0.0]))
        K["S8"] = self.sample(dh, 0.0, P.JAW_CAM["theta_open"], 0.0, curl_profile())
        return K

    # ---------- 过渡段（密采样）
    def segments(self, n=24):
        dh, thL, thO = self.d_h, P.TENS["theta_lock"], P.JAW_CAM["theta_open"]
        segs = []

        def seg(name, fn, m=n):
            segs.append(dict(name=name, dur=P.DURATIONS[name],
                             samples=[fn(i / m) for i in range(m + 1)]))

        # S0→S2 钳口闭合
        seg("S0-S2", lambda t: self.sample(dh, 0.0, thO * (1 - smoothstep(t)), 0.0, self.paper_draped(dh, 0.0)))

        # S2→S3 张紧：u_in 先吃掉松弛（d 增大），纸拉直后弹簧附加压缩
        def s23(t):
            tht = thL * smoothstep(t)
            uin = u_in_of(tht)
            d = min(uin, P.U_C)
            pap = self.paper_draped(dh, d) if d < P.U_C - 1e-9 else self.paper_taut(dh, d)
            return self.sample(dh, d, 0.0, tht, pap)
        seg("S2-S3", s23, 32)

        # S3→S4' / S4'→S4 受控落版：纸长守恒决定 d
        def lower(d0, d1):
            def f(t):
                de = d0 + (d1 - d0) * smoothstep(t)
                d = solve_d_taut(de, self.L_free)
                return self.sample(de, d, 0.0, thL, self.paper_taut(de, d))
            return f
        seg("S3-S4p", lower(dh, self.d_mid))
        seg("S4p-S4", lower(self.d_mid, 0.0))

        # S4→S5 卸力：先弹簧伸长到预压（x→0），再滑座退回（纸出现松弛）
        def s45(t):
            tht = thL * (1 - smoothstep(t))
            uin = u_in_of(tht)
            d = min(self.d4, uin)
            pap = self.paper_taut(0.0, d) if d >= self.d4 - 1e-9 else self.paper_slack(0.0, d)
            return self.sample(0.0, d, 0.0, tht, pap)
        seg("S4-S5", s45, 32)

        # S5→S6 钳口张开：纸放松、自由端回到 X=255
        e5 = self.L_free - (jaw_point(0.0, 0.0)[0] - 70.0)

        def s56(t):
            thj = thO * smoothstep(t)
            a = lip_alpha(thj)
            e = e5 * max(0.0, 1.0 - a / 2.0)
            if a <= 1e-9:
                pap = self.paper_slack(0.0, 0.0)
            else:
                pts = DATUM_SEG[:1] + hump_span((70.0 + 175.0, 50.0), e)[:-1]
                pap = resample(extend_to_length(pts, P.PAPER["len"], (1, 0)))
            return self.sample(0.0, 0.0, thj, 0.0, pap)
        seg("S5-S6", s56)

        # S6→S7 人工擦印（棕擦为示意道具，仅网页显示）
        flat = resample(extend_to_length([(P.PAPER["x0"], 50.0), (70.0, 50.0)], P.PAPER["len"], (1, 0)))

        def s67(t):
            # 棕擦：先落下，再在图案区内往复（Y 向 3 趟），最后停在中心
            if t < 0.15:
                k = smoothstep(t / 0.15)
                bx, by, bz = 140.0, 225.0, 40.0 * (1 - k)
            elif t < 0.9:
                u = (t - 0.15) / 0.75
                by = 225.0 + 40.0 * math.sin(2 * math.pi * 3 * u)
                bx = 140.0 + 35.0 * math.sin(2 * math.pi * u)
                bz = 0.0
            else:
                k = smoothstep((t - 0.9) / 0.1)
                bx, by, bz = 140.0, 225.0 + 0 * k, 0.0
            return self.sample(0.0, 0.0, thO, 0.0, flat, dict(baren=[bx, by, bz]))
        seg("S6-S7", s67, 72)

        # S7→S8 揭纸：A 段捏起纸中部、纸尾从钳口内向基准侧抽出；B 段纸卷起、摆臂回到上位
        arch_end = arch_profile(20.0)
        curl = curl_profile()
        thA, thB = angles_of(arch_end), angles_of(curl)

        def s78(t):
            ta = 0.45
            baren = [140.0, 225.0, 60.0 * smoothstep(t / 0.12)] if t < 0.12 else None
            if t <= ta:
                pap = arch_profile(20.0 * smoothstep(t / ta))
                ex = dict(baren=baren) if baren else None
                return self.sample(0.0, 0.0, thO, 0.0, pap, ex)
            u = smoothstep((t - ta) / (1 - ta))
            pap = from_angles((1 - u) * thA + u * thB)
            return self.sample(dh * u, 0.0, thO, 0.0, pap)
        seg("S7-S8", s78, 48)
        return segs


# =============================================================== 群组变换（与网页 JS 一致）
CS_POCKET = 1.5   # 上钳唇顶面与桥板底面各有 Ø7×1.5 弹簧座孔


def closing_spring_ends(alpha):
    """钳口常闭压簧两端点（滑座坐标系）。下端座在上钳唇座孔底（随 α 转动），上端座在桥板座孔顶。
    弹簧轴线与座面法线不平行时，按端圈外半径把端点沿轴线外移，保证端圈不嵌入座面（一侧点接触）。"""
    cs = P.CLOSE_SPRING
    hx, hz = P.HINGE["x"], P.HINGE["z"]
    bx, bz = rot2(cs["x"], P.UPPER_LIP["z_top"] - CS_POCKET, alpha, hx, hz)
    tx, tz = cs["x"], P.BRIDGE["z0"] + CS_POCKET
    ax = np.array([tx - bx, tz - bz])
    L = float(np.linalg.norm(ax))
    u = ax / L
    r_out = cs["od"] / 2
    n_lip = np.array([math.sin(alpha * DEG), math.cos(alpha * DEG)])     # 上钳唇座面法线（转动后）
    rel_b = math.acos(min(1.0, abs(float(np.dot(u, n_lip)))))
    rel_t = math.acos(min(1.0, abs(float(u[1]))))
    ob = r_out * math.tan(rel_b) + 0.01
    ot = r_out * math.tan(rel_t) + 0.01
    p0 = np.array([bx, bz]) + u * ob
    p1 = np.array([tx, tz]) - u * ot
    return (float(p0[0]), cs["y"], float(p0[1])), (float(p1[0]), cs["y"], float(p1[1]))


def group_matrices(s, h):
    arm = Ry(s["delta"], PX, PZ)
    slide = arm @ T(s["d"])
    M = {
        "ground": np.eye(4),
        "arm": arm,
        "slide": slide,
        "lip": slide @ Ry(s["alpha"], P.HINGE["x"], P.HINGE["z"]),
        "jawcam": slide @ Ry(s["thj"], P.JAW_CAM["x"], P.JAW_CAM["z"]),
        "tenscam": arm @ Rz(-s["tht"], P.TENS["x"], P.TENS["y"]),
        "rod": arm @ T(s["uin"]),
        "jball": slide @ T(0, 0 if s["jball"] else 1.02, 0),
        "tball": arm @ T(0, 0, 0 if s["tball"] else -1.02),
        "stop": T(0, 0, stop_screw_top(delta_for_contact_z(50.0 + h))[0] - DESIGN_SCREW_TOP),
    }
    return M


DESIGN_SCREW_TOP = None  # 设计姿态（h=6）螺钉顶面，模块加载时计算


def _init_design():
    global DESIGN_SCREW_TOP
    DESIGN_SCREW_TOP = stop_screw_top(delta_for_contact_z(50.0 + P.H_NOMINAL))[0]


_init_design()


# =============================================================== 校核与报告
def arc_checks():
    out = []
    def X(z):
        return jaw_point(delta_for_contact_z(z, 0.0), 0.0)[0]
    x62, x50, x52, x53 = X(62.0), X(50.0), X(52.0), X(53.0)
    out.append(("R_ref = |P_low - O|", P.R_REF, "75（任务书 R=75 为参考值；本模型 = 水平 75 与竖直 3 的合成半径）"))
    out.append(("φ 下位 (Z=50)", P.PHI_LOW, -2.29))
    out.append(("φ 上位 h=12 (Z=62)", P.PHI_LOW + delta_for_contact_z(62.0), 6.89))
    out.append(("φ 上位 h=6 (Z=56)", P.PHI_LOW + delta_for_contact_z(56.0), None))
    out.append(("φ 上位 h=4 (Z=54)", P.PHI_LOW + delta_for_contact_z(54.0), None))
    out.append(("|ΔX| Z 62→50（净位移，朝基准边）", abs(x50 - x62), 0.482))
    out.append(("|ΔX| Z 52→50（朝 +X，背离基准边）", abs(x50 - x52), 0.053))
    out.append(("|ΔX| Z 62→53（先朝基准边）", abs(x53 - x62), 0.542))
    out.append(("|ΔX| Z 53→50（再反向，朝 +X）", abs(x50 - x53), None))
    out.append(("X(Z=62), X(Z=53), X(Z=50)", (x62, x53, x50), None))
    return out


def report(runs):
    k = spring_rate()
    s = P.SPRING
    lines = []
    lines.append("== 钳口圆弧轨迹（滑座名义位置 d=0）==")
    for name, val, exp in arc_checks():
        if isinstance(val, tuple):
            lines.append(f"  {name}: " + ", ".join(f"{v:.4f}" for v in val))
        else:
            e = "" if exp is None else f"   (任务书: {exp})"
            lines.append(f"  {name}: {val:.4f}{e}")
    lines.append("  说明：任务书给的是位移大小；方向由 X(Z) 序列判断：62→53 X 减小（朝基准边 −X），53→50 X 增大（反向）。")
    lines.append("")
    lines.append(f"== 限载单元 ==  k = {k:.4f} N/mm（线径 {s['wire']}、外径 {s['od']}、有效圈 {s['n_active']}、总圈 {s['n_total']}，均为占位）")
    solid = s["n_total"] * s["wire"]
    L1 = s["free_len"] - P.PRELOAD
    lines.append(f"  自由长 {s['free_len']}，预压 {P.PRELOAD} → 安装长 {L1}；并紧长度 ≈ n_total·d = {solid:.2f}")
    lines.append(f"  预压+8 → 长 {L1 - 8:.2f} > 并紧 {solid:.2f}：{'不并紧 ✔' if L1 - 8 > solid else '并紧 ✘'}")
    lines.append(f"  后备限位 x_max={P.X_MAX} → 长 {L1 - P.X_MAX:.2f} > 并紧 {solid:.2f}：{'✔' if L1 - P.X_MAX > solid else '✘'}")
    lines.append(f"  F_pre = k·δ_pre = {k * P.PRELOAD:.3f} N；F_max ≤ F_pre + k·s = {k * (P.PRELOAD + P.S_IN):.3f} N")
    u_lock = u_in_of(P.TENS["theta_lock"])
    lines.append(f"  张紧手柄 e={P.TENS_E}：死点 u_in = {u_in_of(180):.3f}，锁止 {P.TENS['theta_lock']}° 时 u_in = {u_lock:.3f}")
    lines.append("")
    for h, r in runs.items():
        K = r.keyframes_cache
        lines.append(f"== h = {h} mm  (L_free = {r.L_free:.3f}, 钳口内纸长 {r.L_jaw:.3f}, 上位限位螺钉顶面 Z = {r.screw_top:.3f}) ==")
        lines.append(f"  {'状态':<5}{'φ(°)':>8}{'Δ(°)':>8}{'d':>8}{'u_in':>8}{'x':>8}{'α钳唇(°)':>10}{'θj':>8}{'θt':>8}{'P_x':>10}{'P_z':>9}{'F(N)':>8}")
        for key, v in K.items():
            lines.append(f"  {key:<5}{phi_of_delta(v['delta']):8.3f}{v['delta']:8.3f}{v['d']:8.3f}{v['uin']:8.3f}{v['x']:8.3f}"
                         f"{v['alpha']:10.3f}{v['thj']:8.1f}{v['tht']:8.1f}{v['Px']:10.3f}{v['Pz']:9.3f}{v['F']:8.3f}")
        x3 = K["S3"]["x"]
        xs = [smp["x"] for sg in r.segments_cache for smp in sg["samples"]]
        lines.append(f"  S3: x_op = {x3:.3f} {'≥ 1 ✔' if x3 >= 1 else '< 1 ✘'}；全流程 x ∈ [{min(xs):.3f}, {max(xs):.3f}]，"
                     f"{'未触及 x_max ✔' if max(xs) < P.X_MAX else '触及 x_max ✘'}")
        ds = [smp["d"] for sg in r.segments_cache for smp in sg["samples"]]
        lines.append(f"  滑座位移 d ∈ [{min(ds):.3f}, {max(ds):.3f}]（机械行程 0–10）")
        lines.append("")
    return "\n".join(lines)


def paper_clearance_2d(run):
    """纸剖面（XZ）与木版/基准台/压条顶面的简单 2D 检查：纸底面不得低于支承面。"""
    bad = []
    for sg in run.segments_cache:
        for i, smp in enumerate(sg["samples"]):
            p = np.asarray(smp["paper"])
            on_block = (p[:, 0] >= 40) & (p[:, 0] <= 205)
            if np.any(p[on_block, 1] < 50.0 - 1e-6):
                bad.append((sg["name"], i, float(p[on_block, 1].min())))
    return bad


def build_all():
    runs = {}
    for h in (P.H_MIN, P.H_NOMINAL, P.H_MAX):
        r = Run(h)
        r.keyframes_cache = r.keyframes()
        r.segments_cache = r.segments()
        runs[int(h)] = r
    return runs


def export_json(runs, path_dir):
    os.makedirs(path_dir, exist_ok=True)
    out = dict(
        meta=dict(project="印承千年", units="mm", note="由 cad/kinematics.py 生成，请勿手改"),
        consts=dict(pivot=[PX, PZ], hinge=[P.HINGE["x"], P.HINGE["z"]], jawcam=[P.JAW_CAM["x"], P.JAW_CAM["z"]],
                    tens=[P.TENS["x"], P.TENS["y"]], spring_rear=P.SPRING_REAR_X, spring_design_len=32.0,
                    close_spring=[P.CLOSE_SPRING["x"], P.CLOSE_SPRING["y"], P.UPPER_LIP["z_top"], P.BRIDGE["z0"]],
                    design_screw_top=DESIGN_SCREW_TOP, unit=[P.UNIT_Y, P.UNIT_Z], paper_y=[P.PAPER["y0"], P.PAPER["y1"]],
                    k=spring_rate(), preload=P.PRELOAD, s_in=P.S_IN, x_max=P.X_MAX, h_crit=P.H_CRIT, hold=P.HOLD,
                    arc=[list(jaw_point(delta_for_contact_z(z), 0.0)) for z in np.linspace(50, 62, 49)]),
        runs={},
    )
    for h, r in runs.items():
        scr = r.screw_top
        out["runs"][str(h)] = dict(
            h=h, L_free=r.L_free, screw_top=scr,
            keyframes={k: v for k, v in r.keyframes_cache.items()},
            segments=r.segments_cache,
            matrices={k: {g: np.round(m, 6).flatten().tolist() for g, m in group_matrices(v, h).items()}
                      for k, v in r.keyframes_cache.items()},
        )

    def default(o):
        if isinstance(o, (np.floating,)):
            return float(o)
        if isinstance(o, np.ndarray):
            return o.tolist()
        raise TypeError(type(o))

    def rnd(o):
        if isinstance(o, float):
            return round(o, 4)
        if isinstance(o, dict):
            return {k: rnd(v) for k, v in o.items()}
        if isinstance(o, list):
            return [rnd(v) for v in o]
        return o
    data = json.dumps(rnd(json.loads(json.dumps(out, default=default))), ensure_ascii=False, separators=(",", ":"))
    with open(os.path.join(path_dir, "states.json"), "w", encoding="utf-8") as f:
        f.write(data)
    with open(os.path.join(path_dir, "states.js"), "w", encoding="utf-8") as f:
        f.write("window.STATES=" + data + ";\n")
    return len(data)


if __name__ == "__main__":
    runs = build_all()
    txt = report(runs)
    print(txt)
    for h, r in runs.items():
        bad = paper_clearance_2d(r)
        print(f"h={h}: 纸剖面低于支承面的采样点 {len(bad)} 个", bad[:3])
    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, "kinematics_report.txt"), "w", encoding="utf-8") as f:
        f.write(txt + "\n")
    n = export_json(runs, os.path.join(here, "viewer", "data"))
    print("states.json bytes:", n)
