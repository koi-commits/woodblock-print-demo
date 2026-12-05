"""印承千年 —— 装配：按 kinematics 计算的状态放置零件；干涉 / 连接性检查；STEP 导出。

用法
  python assembly.py check     # S0–S8 × h=4/6/12 干涉 + 连接性 + 基准检查 → interference_report.md
  python assembly.py sweep     # 额外：h=6 全部过渡段抽样干涉检查（附在报告末尾）
  python assembly.py step      # 每个状态总装 STEP + 每个零件 STEP（设计姿态）
"""
from __future__ import annotations
import math, os, sys, time, json
import multiprocessing as mp
import numpy as np
import build123d as bd
from build123d import Location, Compound, Color
from OCP.gp import gp_Trsf
import params as P
import kinematics as K
import parts as PT

HERE = os.path.dirname(os.path.abspath(__file__))
STATE_KEYS = ["S0", "S2", "S3", "S4p", "S4", "S5", "S6", "S7", "S8"]
STATE_NAMES = {"S0": "S0", "S2": "S2", "S3": "S3", "S4p": "S4'", "S4": "S4", "S5": "S5", "S6": "S6", "S7": "S7", "S8": "S8"}
MAT_COLOR = {
    "walnut": (0.36, 0.24, 0.16), "pear": (0.80, 0.64, 0.46), "alu_dark": (0.28, 0.29, 0.31),
    "alu_champ": (0.80, 0.72, 0.56), "steel": (0.80, 0.81, 0.82), "petg": (0.62, 0.59, 0.55),
    "silicone": (0.86, 0.87, 0.87), "cinnabar": (0.76, 0.20, 0.14), "rubber": (0.10, 0.10, 0.10),
    "magnet": (0.70, 0.71, 0.73), "paper": (0.95, 0.92, 0.84),
}

_PARTS = None
_RUNS = None


def get_parts():
    global _PARTS
    if _PARTS is None:
        _PARTS = PT.build_parts()
    return _PARTS


def get_runs():
    global _RUNS
    if _RUNS is None:
        _RUNS = K.build_all()
    return _RUNS


def loc_from(M):
    t = gp_Trsf()
    t.SetValues(*[float(M[i, j]) for i in range(3) for j in range(4)])
    return Location(t)


def place(sample, h, with_paper=False):
    """返回 [(name, solid, Part)]：某一采样状态下的全部零件（世界坐标）。"""
    Ms = K.group_matrices(sample, h)
    out = []
    for p in get_parts():
        if p.group == "mspring":
            s = PT.main_spring(sample["x"]).moved(loc_from(Ms["slide"]))
        elif p.group == "cspring":
            p0, p1 = sample["cs"]
            s = PT.close_spring(tuple(p0), tuple(p1)).moved(loc_from(Ms["slide"]))
        else:
            s = p.solid.moved(loc_from(Ms[p.group]))
        out.append((p.name, s, p))
    if with_paper:
        out.append(("paper", PT.paper_solid(sample["paper"]), None))
    return out


# =============================================================== 干涉检查
def _bb(s):
    b = s.bounding_box()
    return np.array([b.min.X, b.min.Y, b.min.Z, b.max.X, b.max.Y, b.max.Z])


def _overlap(a, b, tol=0.0):
    return np.all(a[:3] < b[3:] + tol) and np.all(b[:3] < a[3:] + tol)


def check_config(args):
    """一个状态：逐对布尔求交（包围盒不重叠的对直接记 0）+ 连接性。"""
    h, key, sample = args
    t0 = time.time()
    items = place(sample, h)
    names = [n for n, _, _ in items]
    sols = [s for _, s, _ in items]
    bbs = [_bb(s) for s in sols]
    n = len(items)
    pairs_total = n * (n - 1) // 2
    pairs_bool = 0
    hits = []
    contacts = []
    for i in range(n):
        for j in range(i + 1, n):
            if _overlap(bbs[i], bbs[j], 1e-9):
                pairs_bool += 1
                c = sols[i].intersect(sols[j])
                v = 0.0 if c is None else sum(x.volume for x in c.solids()) if hasattr(c, "solids") else c.volume
                if v > 1e-6:
                    hits.append((names[i], names[j], v))
            if _overlap(bbs[i], bbs[j], P.CONNECT_TOL + 1e-6):
                d = sols[i].distance_to(sols[j])
                if d <= P.CONNECT_TOL:
                    contacts.append((i, j))
    # 连接性：从底板出发的连通分量
    parent = list(range(n))

    def f(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a
    for i, j in contacts:
        parent[f(i)] = f(j)
    root = f(names.index("base_plate"))
    floating = [names[i] for i in range(n) if f(i) != root]
    return dict(h=h, state=key, n=n, pairs_total=pairs_total, pairs_bool=pairs_bool,
                hits=hits, floating=floating, n_contacts=len(contacts), secs=time.time() - t0)


def datum_checks():
    parts = {p.name: p for p in get_parts()}
    wb = parts["woodblock"].solid.bounding_box()
    dp = parts["datum_platform"].solid.bounding_box()
    sb = parts["slide_body"].solid
    hous = sb.intersect(PT.box(240, 300, P.HOUSING_Y[0][0], P.HOUSING_Y[0][1], P.BEAM_Z[0] + 0.5, P.BEAM_Z[1]))
    if not hasattr(hous, "wrapped"):
        hous = Compound(children=list(hous))
    hb = hous.bounding_box()
    fb = parts["front_beam"].solid.bounding_box()
    rb = parts["rear_beam"].solid.bounding_box()
    travel = (rb.min.X - hb.max.X) + (hb.min.X - fb.max.X)
    sp = P.SPRING
    L1 = sp["free_len"] - P.PRELOAD
    solid_len = sp["n_total"] * sp["wire"]
    rows = [
        ("木版顶面 Z", wb.max.Z, 50.0),
        ("基准垫高台顶面 Z", dp.max.Z, 50.0),
        ("木版底面 Z（垫片上）", wb.min.Z, 30.0),
        ("定位销高出压条顶面（要求 ≤ 5）", parts["loc_pin_1"].solid.bounding_box().max.Z - parts["clamp_strip"].solid.bounding_box().max.Z, None),
        ("滑座行程（前止挡 + 后止挡间隙之和，d=0 时）", travel, 10.0),
        ("  其中 d=0 时距前梁（前止挡）", hb.min.X - fb.max.X, 0.0),
        ("  其中 d=0 时距后梁（后止挡）", rb.min.X - hb.max.X, 10.0),
        ("弹簧安装长（预压后）", L1, None),
        ("弹簧 预压+8 长度 / 并紧长度", (L1 - 8, solid_len), None),
        ("弹簧 x_max=10 长度 / 并紧长度", (L1 - P.X_MAX, solid_len), None),
    ]
    # 几何法：x=8 与 x=10 时弹簧实体螺距 > 线径（相邻圈不接触）
    for x in (8.0, P.X_MAX):
        Lx = L1 - x
        pitch = (Lx - sp["wire"] - 0.02) / sp["n_total"]
        rows.append((f"弹簧 x={x:g} 时节距 / 线径", (pitch, sp["wire"]), None))
    return rows


def _init_worker():
    get_parts()
    get_runs()


def run_check(sweep=False):
    runs = get_runs()
    jobs = []
    for h in (4, 6, 12):
        for key in STATE_KEYS:
            jobs.append((h, key, runs[h].keyframes_cache[key]))
    if sweep:
        r = runs[6]
        for sg in r.segments_cache:
            m = len(sg["samples"]) - 1
            for i in range(1, m, max(1, m // 6)):
                jobs.append((6, f"{sg['name']}@{i}/{m}", sg["samples"][i]))
    t0 = time.time()
    # 用 spawn：OCC 在 fork 之后可能因线程锁而死锁
    with mp.get_context("spawn").Pool(4, initializer=_init_worker) as pool:
        res = []
        for r in pool.imap(check_config, jobs, chunksize=1):
            res.append(r)
            print(f"  [{len(res)}/{len(jobs)}] h={r['h']} {r['state']}: 干涉 {len(r['hits'])} 对，悬空 {len(r['floating'])}，{r['secs']:.0f} s", flush=True)
    print(f"{len(jobs)} 个状态检查完成，用时 {time.time() - t0:.0f} s")
    return res


def write_report(res, path, extra_sweep=None):
    rows = datum_checks()
    L = []
    L.append("# 干涉检查报告 interference_report.md\n")
    L.append("> 由 `cad/assembly.py check` 自动生成。方法：对每个状态把全部实体（示意纸张除外）按运动学变换放到位，"
             "**逐对**判断：包围盒不重叠的零件对不可能有公共体积，直接记 0；包围盒重叠的零件对用 OCC 布尔求交（`intersect`）计算公共体积。"
             "体积 > 1e-6 mm³ 记为干涉。两根弹簧在每个状态按实际长度重新生成螺旋实体后参与检查。\n")
    L.append("> 连接性：两零件最小距离 ≤ 0.05 mm 视为相连（贴合 / 同轴配合 / 点接触），从底板出发做连通分量，"
             "不在底板连通分量内的零件即“悬空/未连接”。\n")
    tot_hits = sum(len(r["hits"]) for r in res)
    tot_float = sum(len(r["floating"]) for r in res)
    L.append(f"## 结论\n\n- 检查状态数：**{len(res)}**（S0–S8 × h = 4 / 6 / 12）\n- 干涉零件对：**{tot_hits}**\n- 悬空/未连接零件：**{tot_float}**")
    if extra_sweep:
        L.append(f"- 另：h=6 全部 8 个过渡段抽样 **{len(extra_sweep)}** 个中间姿态：干涉零件对 **{sum(len(r['hits']) for r in extra_sweep)}**，"
                 f"悬空 **{sum(len(r['floating']) for r in extra_sweep)}**")
    L.append("")
    L.append("## 各状态结果\n")
    L.append("| h | 状态 | 实体数 | 逐对总数 | 包围盒重叠→布尔求交对数 | 干涉对数 | 最大干涉体积 mm³ | 接触对数 | 悬空零件 |")
    L.append("|---|---|---|---|---|---|---|---|---|")
    for r in res:
        mx = max([v for _, _, v in r["hits"]], default=0.0)
        L.append(f"| {r['h']} | {STATE_NAMES.get(r['state'], r['state'])} | {r['n']} | {r['pairs_total']} | {r['pairs_bool']} | "
                 f"{len(r['hits'])} | {mx:.3g} | {r['n_contacts']} | {', '.join(r['floating']) or '无'} |")
    if tot_hits:
        L.append("\n## 干涉明细\n")
        for r in res:
            for a, b, v in r["hits"]:
                L.append(f"- h={r['h']} {r['state']}: {a} ∩ {b} = {v:.4f} mm³")
    L.append("\n## 基准与行程检查\n")
    L.append("| 项目 | 实测 | 要求 | 结论 |")
    L.append("|---|---|---|---|")
    for name, val, req in rows:
        if isinstance(val, tuple):
            ok = val[0] > val[1]
            L.append(f"| {name} | {val[0]:.3f} / {val[1]:.3f} | 前者 > 后者 | {'✔' if ok else '✘'} |")
        elif req is None:
            L.append(f"| {name} | {val:.3f} | — | — |")
        else:
            L.append(f"| {name} | {val:.3f} | {req:g} | {'✔' if abs(val - req) < 1e-6 else '✘'} |")
    if extra_sweep:
        L.append("\n## 附加：h=6 过渡段抽样（运动过程中间姿态）\n")
        L.append("| 采样 | 布尔求交对数 | 干涉对数 | 悬空零件 |")
        L.append("|---|---|---|---|")
        for r in extra_sweep:
            L.append(f"| {r['state']} | {r['pairs_bool']} | {len(r['hits'])} | {', '.join(r['floating']) or '无'} |")
            for a, b, v in r["hits"]:
                L.append(f"|  ↳ {a} ∩ {b} | | {v:.4f} mm³ | |")
    L.append("\n## 说明\n")
    L.append("- 示意纸张不参与干涉检查（按任务书）；纸张剖面另由 kinematics.py 做 2D 检查：所有采样点纸底面均不低于木版/基准台顶面。")
    L.append("- 配合面按名义尺寸“零间隙”建模（轴与孔同径、端面贴合），OCC 求交结果为空 / 体积 0，不计为干涉。")
    L.append("- 螺钉按 bd_warehouse `simple=True`（无螺纹牙型）建模；穿螺钉的孔按大径建模，"
             "上位限位座的 M5 螺纹孔按螺钉模型的小径建模（表示螺纹啮合，使螺钉在 h=4–12 任何位置都与限位座相连）。")
    L.append("\n## 迭代修复记录（首轮检查发现 → 修改 → 复检为 0）\n")
    L.append("| 首轮发现 | 原因 | 修改（均不涉及冻结尺寸） |")
    L.append("|---|---|---|")
    L.append("| close_spring ∩ upper_lip 0.607 mm³（S3） | 常闭压簧端圈与上钳唇后部相交 | 压簧 X 254→252，桥板前缘 X 250→247 |")
    L.append("| close_spring ∩ upper_lip 0.12 mm³（钳口张开 α=17.7° 的状态） | 端圈随钳唇倾斜，超出 Ø7 弹簧座孔边 | 上钳唇弹簧座孔 Ø7→Ø8.4 |")
    L.append("| lower_post ∩ arm_plate 1e-4 mm³（下位） | 侧板底边内凹角的圆角伸入限位柱顶缘 | 下限位柱 X 300→298 |")
    L.append("| stop_boss ∩ stop_nut 56.7 mm³（h=12） | 锁紧螺母随螺钉下移进入限位座 | 锁紧螺母固定在限位座顶面（不随 h 移动） |")
    L.append("| stop_screw、stop_nut 悬空（h=4 下位） | 螺钉上调后与限位座无接触（孔按大径） | 限位座螺纹孔按小径建模（螺纹啮合） |")
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(L) + "\n")


# =============================================================== STEP 导出
def colored(s, mat, label):
    s = s.moved(Location())
    s.color = Color(*MAT_COLOR[mat])
    s.label = label
    return s


STEP_CONFIGS = [(6, k) for k in STATE_KEYS] + [(4, "S3"), (12, "S3")]


def _export_one(cfg):
    h, key = cfg
    items = place(get_runs()[h].keyframes_cache[key], h, with_paper=True)
    ch = [colored(s, p.mat if p else "paper", name) for name, s, p in items]
    comp = Compound(children=ch, label=f"YinCheng_{key}_h{h}")
    fn = f"assembly_{key}_h{h}.step"
    bd.export_step(comp, os.path.join(HERE, "step", fn))
    return fn


def export_steps():
    """零件 STEP（设计姿态）+ 总装 STEP：h=6 的 S0–S8 共 9 个状态，另加 S3 的 h=4 / h=12 两个极限状态。"""
    parts = get_parts()
    sd = os.path.join(HERE, "step")
    os.makedirs(os.path.join(sd, "parts"), exist_ok=True)
    for p in parts:
        bd.export_step(colored(p.solid, p.mat, p.name), os.path.join(sd, "parts", f"{p.name}.step"))
    print(f"零件 STEP：{len(parts)} 个")
    with mp.get_context("spawn").Pool(4, initializer=_init_worker) as pool:
        for fn in pool.imap(_export_one, STEP_CONFIGS):
            print("wrote", fn, flush=True)


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else "check"
    if cmd in ("check", "sweep"):
        res = run_check(sweep=(cmd == "sweep"))
        json.dump(res, open(os.path.join(HERE, f"interference_raw_{cmd}.json"), "w"), ensure_ascii=False, indent=1)
        main = [r for r in res if "@" not in r["state"]]
        sweep = [r for r in res if "@" in r["state"]]
        write_report(main, os.path.join(HERE, "interference_report.md"), sweep or None)
        for r in res:
            if r["hits"] or r["floating"]:
                print(r["h"], r["state"], r["hits"], r["floating"])
        print("总干涉对:", sum(len(r["hits"]) for r in res), " 悬空:", sum(len(r["floating"]) for r in res))
    elif cmd == "report":       # 用已保存的结果重写报告
        res = json.load(open(os.path.join(HERE, f"interference_raw_{sys.argv[2] if len(sys.argv) > 2 else 'check'}.json")))
        main = [r for r in res if "@" not in r["state"]]
        sweep = [r for r in res if "@" in r["state"]]
        write_report(main, os.path.join(HERE, "interference_report.md"), sweep or None)
    elif cmd == "one":          # python assembly.py one 6 S4 [6 S6 ...]：逐个状态打印干涉明细
        a = sys.argv[2:]
        runs = get_runs()
        jobs = [(int(a[i]), a[i + 1], runs[int(a[i])].keyframes_cache[a[i + 1]]) for i in range(0, len(a), 2)]
        with mp.get_context("spawn").Pool(min(4, len(jobs)), initializer=_init_worker) as pool:
            for r in pool.imap(check_config, jobs):
                print(r["h"], r["state"], "干涉:", [(x, y, round(v, 4)) for x, y, v in r["hits"]], "悬空:", r["floating"], flush=True)
    elif cmd == "step":
        export_steps()
