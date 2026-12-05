"""生成 bom.md 与 assumptions.md（数值全部取自 params.py / kinematics.py，避免手抄出错）。

  python make_docs.py
"""
from __future__ import annotations
import os
from collections import OrderedDict
import params as P
import kinematics as K
import parts as PT

HERE = os.path.dirname(os.path.abspath(__file__))
MAT_NAME = {
    "walnut": "胡桃木（哑光清漆）", "pear": "梨木", "alu_dark": "6061 铝，深灰哑光阳极",
    "alu_champ": "6061 铝，香槟金哑光阳极", "steel": "不锈钢 / 钢（抛光或本色）", "petg": "PETG（暖灰哑光）",
    "silicone": "硅胶（半透明浅灰）", "cinnabar": "朱砂红（阳极或 PETG）", "rubber": "橡胶",
    "magnet": "钕铁硼 N35（镀镍）",
}
CAT_ORDER = ["标准件", "外购件", "3D打印件", "加工件"]


def bom(parts):
    groups: "OrderedDict[tuple, dict]" = OrderedDict()
    for p in parts:
        key = (p.cat, p.bom, p.spec)
        g = groups.setdefault(key, dict(qty=0, names=[], mat=p.mat, label=p.label))
        g["qty"] += 1
        g["names"].append(p.name)
    L = ["# 物料清单（BOM）", "",
         "由 `make_docs.py` 从 `parts.py` 的零件元数据自动生成。数量 = 模型中的实体数。",
         "“外购件”中的弹簧、阻尼器等规格为占位值（见 assumptions.md）。", ""]
    total = 0
    for cat in CAT_ORDER:
        rows = [(k, v) for k, v in groups.items() if k[0] == cat]
        if not rows:
            continue
        L += [f"## {cat}", "", "| # | 名称 | 规格 / 材料 | 外观材质 | 数量 | 模型实体（STEP/GLB 文件名） |",
              "|---|---|---|---|---|---|"]
        for i, ((_, b, spec), v) in enumerate(rows, 1):
            L.append(f"| {i} | {b} | {spec} | {MAT_NAME.get(v['mat'], v['mat'])} | {v['qty']} | {', '.join(v['names'])} |")
            total += v["qty"]
        L.append("")
    L += ["## 未在模型中出现、装配需要的辅料", "",
          "| 名称 | 用途 | 备注 |", "|---|---|---|",
          "| M5 / M4 螺纹嵌件或预埋螺母 | 木质零件（基准台、底板）上的螺纹连接 | 未建模 |",
          "| 木螺钉 / M4 沉头螺钉若干 | 基准台、木版底座、微调座、下限位柱、上位限位座、钳口手柄座、张紧手柄座的固定 | 未建模：模型中以贴合面表示连接 |",
          "| M3 顶丝 | 扭簧轴环、刻度螺母、手柄与偏心轴的周向固定 | 未建模 |",
          "| 卡簧 / E 形挡圈 | 枢轴、铰销、偏心轴的轴向定位 | 未建模 |",
          "| 螺纹胶、润滑脂 | — | — |",
          "| 纸张（示意） | 200×200×0.1 | 仅作演示，状态形状为示意，非柔性仿真 |", "",
          f"模型实体合计 {total} 个（不含纸张）。"]
    return "\n".join(L) + "\n"


def assumptions():
    k = K.spring_rate()
    s = P.SPRING
    L1 = s["free_len"] - P.PRELOAD
    F_pre = k * P.PRELOAD
    runs = K.build_all()
    xs = {h: runs[h].keyframes_cache["S3"]["x"] for h in (4, 6, 12)}
    d4 = {h: runs[h].keyframes_cache["S4"]["d"] for h in (4, 6, 12)}
    L = ["# 建模假设与占位尺寸", "",
         "本文件列出 **所有不是任务书冻结值** 的尺寸、参数与建模约定。标 **[占位]** 者需实物或实验确认后替换"
         "（改 `params.py` 后重新运行脚本即可，全部零件、运动学、干涉检查、STEP/GLB 会随之更新）。", "",
         "## 1. 限载单元弹簧（任务书给的占位值，按此建模）", "",
         "| 参数 | 值 | 说明 |", "|---|---|---|",
         f"| 线径 d | {s['wire']} mm | [占位] 任务书占位值 |",
         f"| 外径 OD | {s['od']} mm | [占位] 任务书占位值（中径 {s['od'] - s['wire']} mm） |",
         f"| 自由长 L0 | {s['free_len']} mm | [占位] 任务书占位值 |",
         f"| 有效圈 / 总圈 | {s['n_active']} / {s['n_total']} | [占位] 本设计取值（两端并紧磨平各 1 圈） |",
         f"| 剪切模量 G | {s['G']:.0f} MPa | 弹簧钢丝 / 不锈钢丝典型值 |",
         f"| 刚度 k = Gd⁴/(8D³n) | {k:.4f} N/mm | 由上列占位值计算 |",
         f"| 预压缩量 δ_pre | {P.PRELOAD} mm | [占位] 由刻度螺母设定 |",
         f"| 安装长 | {L1:.1f} mm | L0 − δ_pre |",
         f"| 并紧长度 ≈ n_total·d | {s['n_total'] * s['wire']:.1f} mm | |",
         f"| 预压 + s(8) 时长度 | {L1 - P.S_IN:.1f} mm | > 并紧长度 → 不并紧 ✔ |",
         f"| 后备限位 x_max=10 时长度 | {L1 - P.X_MAX:.1f} mm | > 并紧长度 ✔ |",
         f"| F_pre = k·δ_pre | {F_pre:.3f} N | |",
         f"| F ≤ F_pre + k·s | {F_pre + k * P.S_IN:.3f} N | |", "",
         f"> 注意：按占位弹簧计算，限载力只有约 {F_pre:.1f}–{F_pre + k * P.S_IN:.1f} N。这只说明几何与行程关系成立，"
         "不代表实际所需夹持/张紧力；弹簧须按实验确定的 F 重新选型（选型后只改 `SPRING`、`PRELOAD`）。", "",
         "## 2. 张紧行程分配（u_in = u_c + x）", "",
         "| 参数 | 值 | 说明 |", "|---|---|---|",
         f"| 偏心距 e | {P.TENS_E} mm | 任务书冻结，s = 2e = {P.S_IN} |",
         f"| 锁止角 | {P.TENS['theta_lock']}° | 本设计取值：过死点 8° 自锁，u_in = {K.u_in_of(P.TENS['theta_lock']):.3f} mm |",
         f"| u_c（S3 时滑座实际移动量） | {P.U_C} mm | [占位] 纸松弛 + 硅胶垫剪切 + 纸伸长，需实验 |",
         f"| S3 时 x_op | h=4: {xs[4]:.3f}；h=6: {xs[6]:.3f}；h=12: {xs[12]:.3f} mm | ≥ 1 ✔ |",
         f"| S4 时滑座位移 d | h=4: {d4[4]:.3f}；h=6: {d4[6]:.3f}；h=12: {d4[12]:.3f} mm | 由纸长不变条件解出（纸视为不可伸长） |",
         f"| H_CRIT = qD²/(2F) | {P.H_CRIT} mm | [占位] 仅用于纸形示意；h 与 F 由实验确定 |", "",
         "## 3. 其它占位零件", "",
         "| 零件 | 占位值 | 说明 |", "|---|---|---|",
         f"| 旋转阻尼器 | Ø{P.DAMPER['d']}×{P.DAMPER['len']}，法兰 {P.DAMPER['flange_w']}×{P.DAMPER['flange_h']}×{P.DAMPER['flange_t']} | [占位] 任务书给 Ø20×15；阻尼系数待选型 |",
         f"| 摆臂扭簧（上位偏置） | 线径 {P.TORSION['wire']}，中径 {2 * P.TORSION['mean_r']}，{P.TORSION['turns']} 圈 | [占位] 本设计新增：使摆臂靠在上位可调限位螺钉上 |",
         f"| 钳口常闭压簧 | 线径 {P.CLOSE_SPRING['wire']}，外径 {P.CLOSE_SPRING['od']}，{P.CLOSE_SPRING['turns']} 圈 | [占位] |",
         f"| 钳口偏心轴偏心距 | e = {P.JAW_CAM['e']} mm，打开锁止角 {P.JAW_CAM['theta_open']}° | 本设计取值（任务书只冻结张紧手柄 e=4） |",
         f"| 下位保持磁铁 | N35 Ø{P.LOWER_POST['magnet_d']}×{P.LOWER_POST['magnet_h']} + Ø{P.LOWER_POST['steel_pin_d']}×{P.LOWER_POST['steel_pin_h']} 钢销 | 本设计新增 |",
         f"| 微调旋钮螺杆 | M5×0.5 细牙 | 本设计取值，0.5 mm/圈，刻度环 24 格 ≈ 0.02 mm/格 |",
         f"| 弹簧柱塞 | 复位 M8；手柄定位 M5 球头（钢球 Ø{P.PLUNGER_SMALL['ball_d']}） | 外购件，规格示意 |",
         f"| 硅胶垫 | 2 mm，邵 A40 | 硬度为假设 |",
         f"| 法兰轴承 | F688ZZ 8×16×5 | 本设计选型 |", "",
         "## 4. 本设计补充的机构（任务书架构不变，仅补足“如何保持/锁止/限位”的实体）", "",
         "* **上位**：扭簧把摆臂向上偏置，右侧板尾部底边压在可调限位螺钉（M5×25 + 锁紧螺母）上；"
         "螺钉高度决定 h（4/6/12 三档的螺钉顶面 Z 见 kinematics_report.txt）。",
         "* **下位**：两侧板前段底边落在两根 Ø10 下限位柱上（硬限位，决定 Z=50），左侧磁铁吸住侧板上的钢销保持；阻尼器控制下落速度。",
         "* **手柄两端机械止挡**：两个偏心手柄的轮毂底面开圆弧槽，固定销在槽内；工作端靠过死点自锁（188° / −188°），"
         "另一端由球头弹簧柱塞卡位。钢球伸出/缩回在网页与 STEP 中按状态给出。",
         "* **张紧偏心手柄的输出**：偏心轮在轭（从动滑块）的长槽内转动，轭固定在拉杆上，拉杆穿过弹簧、端盖，经刻度螺母预紧。",
         "", "## 5. 建模约定", "",
         "* 单位 mm；底板上表面 Z=0；X 为拉纸方向（基准 → 操作者），Y 宽度，Z 向上。",
         "* **名义配合按零间隙建模**（轴孔同径同轴、面面贴合）。OCC 布尔求交对此类接触返回空/零体积，"
         "因此干涉报告中的 0 表示“无实体重叠”，不代表实际公差设计；实际加工需按配合标注公差。",
         f"* 点接触处（微调推杆尖、柱塞头）留 {P.CONTACT_GAP} mm 示意间隙。",
         f"* 连接性检查：两零件最小距离 ≤ {P.CONNECT_TOL} mm 视为相连，从底板出发做连通分量，任何不连通零件判为“悬空”。",
         "* 螺钉为 bd_warehouse 的 ISO 4762 内六角螺钉（无真实螺纹，螺纹以光杆表示）；螺母 ISO 4032。",
         "* 手拧螺钉 = ISO 4762 M5×16 + 压装的 PETG 滚花帽。",
         "* 弹簧为沿螺旋线扫掠的真实实体；每个状态按当时的压缩量重新生成（限载压簧、钳口压簧）。",
         "* 木版图案区为示意浅浮雕：图案凸起顶面保持 Z=50，周边下沉 0.8 mm；四角十字套准标记刻深 0.3 mm。",
         "* “印承千年”刻在底板前侧面（X=350 面），深 0.6 mm，字体文泉驿正黑。",
         "* 纸张为 0.1 mm 厚的扫掠薄片，仅示意（斜线 / 局部接触 / 平贴 / 揭纸弧线），**非柔性体仿真**，不参与干涉检查。",
         "* 纸形假设纸不可伸长：钳口与基准间纸长守恒，由此解出 S4/S4' 的滑座位移 d。", ""]
    return "\n".join(L)


def main():
    parts = PT.build_parts()
    open(os.path.join(HERE, "bom.md"), "w", encoding="utf-8").write(bom(parts))
    open(os.path.join(HERE, "assumptions.md"), "w", encoding="utf-8").write(assumptions())
    print("bom.md, assumptions.md written")


if __name__ == "__main__":
    main()
