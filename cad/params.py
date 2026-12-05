"""印承千年 · 木版水印初学者覆纸辅助印台 —— 全部尺寸参数（单位 mm）

坐标约定（冻结）：
  * 底板上表面 Z = 0，底板实体 Z -20 ~ 0；
  * X 为拉纸方向（从基准边指向操作者），Y 为宽度方向，Z 向上；
  * 摆臂上的所有零件以“下位”（钳口夹纸接触面 Z = 50，滑座名义位置）为设计姿态建模，
    其它状态由 kinematics.py 计算的刚体变换得到。

标注 [冻结] 的数值来自任务书，不得修改；标注 [占位] 的数值是建模假设，
汇总于 assumptions.md，需实物或实验确认。其余为本次设计取定的结构尺寸。
"""
from math import hypot, atan2, degrees

# ---------------------------------------------------------------- 通用
PAPER_T = 0.1          # [冻结] 纸厚
FIT = 0.0              # 名义配合按“零间隙同轴/贴合”建模（布尔求交体积为 0）
CONTACT_GAP = 0.02     # 推杆尖端等“点接触”处留 0.02 mm 示意间隙
CONNECT_TOL = 0.05     # 连接性检查：两零件最小距离 ≤ 此值视为相连

# ---------------------------------------------------------------- 底板 [冻结]
BASE = dict(x0=0.0, x1=350.0, y0=0.0, y1=450.0, z0=-20.0, z1=0.0, fillet=2.0)
BASE_TEXT = dict(text="印承千年", size=13.0, depth=0.6, y=225.0, z=-10.0,
                 font="/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc")
FOOT = dict(d=20.0, h=5.0, pts=[(22, 22), (328, 22), (22, 428), (328, 428)])  # 橡胶脚垫

# ---------------------------------------------------------------- 基准垫高台 + 夹纸压条 [冻结]
DATUM = dict(x0=40.0, x1=70.0, y0=105.0, y1=345.0, z_top=50.0)
STRIP = dict(x0=40.0, x1=70.0, y0=105.0, y1=345.0, t=8.0,
             z0=50.0 + PAPER_T)                 # 压条压在纸上：底面 = 50 + 纸厚
THUMB_SCREWS = [(55.0, 113.0), (55.0, 337.0)]   # M5 手拧螺钉（ISO 4762 + 滚花帽）
THUMB = dict(size="M5-0.8", length=16.0, cap_d=14.0, cap_h=6.0, cap_gap=0.5)
PIN_D = 4.0
LOC_PINS = [(47.0, 160.0), (47.0, 290.0)]       # Ø4 定位销（基准边外侧，纸边 X=55 之前）
PIN_TOP = STRIP["z0"] + STRIP["t"] + 4.0        # 销高出压条 4 mm（要求 ≤ 5）
PIN_LEN = 20.0

# ---------------------------------------------------------------- 木版底座 / 垫片 / 木版 [冻结]
BLOCK_BASE = dict(x0=70.0, x1=210.0, y0=155.0, y1=295.0, z_top=30.0)
POCKET = dict(x0=73.0, x1=207.0, y0=158.0, y1=292.0, depth=1.0)   # 134×134 深 1
SHIM_T = 1.0
WOODBLOCK = dict(x0=75.0, x1=205.0, y0=160.0, y1=290.0, z0=30.0, z1=50.0)
PATTERN = dict(x0=80.0, x1=200.0, y0=165.0, y1=285.0, relief=0.8)  # 图案区 120×120，浅浮雕深 0.8
REG_MARK = dict(arm=2.0, w=0.4, depth=0.3, inset=2.5)               # 四角十字套准标记

# 三个微调旋钮（X / Y / θ）+ 两个复位柱塞
KNOB = dict(d=16.0, len=10.0, knurl_n=40, knurl_depth=0.4, ring_d=18.0, ring_t=2.0,
            screw_d=5.0, axis_z=40.0, bracket_t=6.0, bracket_w=24.0, bracket_z0=8.0, bracket_z1=48.0)
KNOBS = {
    # name: (面, 沿该面的位置)
    "X": dict(face="x+", pos=225.0),   # X+ 面，Y=225，推杆沿 -X 顶木版
    "Y": dict(face="y-", pos=140.0),   # Y- 面，X=140，推杆沿 +Y
    "T": dict(face="y+", pos=185.0),   # Y+ 面，X=185，推杆沿 -Y（θ：绕 Y 推杆接触点转动）
}
PLUNGERS = {
    "PX": dict(face="datum", pos=225.0),  # 装在基准台 X=70 面，沿 +X 顶木版
    "PY": dict(face="y+", pos=95.0),      # Y+ 面 X=95，沿 -Y
}
PLUNGER = dict(body_d=8.0, body_len=15.0, nose_d=4.0)

# ---------------------------------------------------------------- 摆臂枢轴与支座 [冻结]
PIVOT = (320.0, 53.0)               # (X, Z) 枢轴 Ø8 沿 Y
SHAFT_D = 8.0
SUPPORT_Y = (120.0, 330.0)          # 两支座中心 Y
SUPPORT = dict(t=10.0, x0=306.0, x1=334.0, top_r=14.0,
               foot_x0=300.0, foot_x1=340.0, foot_t=8.0, foot_out=25.0)
BEARING = dict(d=8.0, D=16.0, B=5.0, Df=18.0, Bf=1.1)       # F688ZZ 法兰轴承
SHAFT_Y = (92.0, 347.0)
DAMPER = dict(d=20.0, len=15.0, flange_t=2.0, flange_w=26.0, flange_h=20.0, bore_depth=12.0)  # [占位] Ø20×15
COLLAR = dict(d=18.0, len=8.0, y0=92.0, tab_r=16.0, tab_w=8.0, pin_d=3.0, pin_r=14.0, pin_len=6.0)
TORSION = dict(wire=1.2, mean_r=6.4, turns=6.5, y0=102.5)     # [占位] 扭簧（使摆臂偏向上位）
TORSION_STOP = dict(x=331.0, z=30.0, d=4.0, len=12.0)       # 扭簧固定腿挡销（支座外侧）

# ---------------------------------------------------------------- 摆臂 [冻结的几何关系] + 结构尺寸
P_LOW = (245.0, 50.0)               # 下位、滑座名义位置时钳口前缘夹纸接触点 (X, Z)
R_REF = hypot(P_LOW[0] - PIVOT[0], P_LOW[1] - PIVOT[1])     # = 75.06（参考半径）
PHI_LOW = degrees(atan2(P_LOW[1] - PIVOT[1], PIVOT[0] - P_LOW[0]))  # -2.29°
CONTACT_Z_LOW = 50.0
H_NOMINAL, H_MIN, H_MAX = 6.0, 4.0, 12.0
Z_MID = 52.0                        # S4' 中间位钳口高度

ARM_PLATE_T = 5.0
ARM_PLATE_Y = ((127.0, 132.0), (318.0, 323.0))
ARM_PLATE_PROFILE = [(238, 74), (306, 74), (309, 62), (312, 46), (318, 42.5), (324, 42), (342, 42),
                     (345, 45), (345, 60), (336, 72), (318, 100), (238, 100)]
ARM_TAIL_Z = 42.0                   # 尾部底边（与上位限位螺钉接触）
ARM_PLATE_BOTTOM_Z = 74.0           # 前段底边（落在下限位柱上）
BEAM_Y = (132.0, 318.0)
BEAM_Z = (78.0, 98.0)
FRONT_BEAM_X = (240.0, 254.0)
REAR_BEAM_X = (286.0, 300.0)
BEAM_SCREW = dict(size="M4-0.7", length=12.0, zs=(83.0, 93.0))
ROD_D = 6.0
ROD_X = (240.0, 300.0)              # [冻结] Ø6×60 光轴
ROD_Y = (175.0, 275.0)
ROD_Z = 88.0
LM6UU = dict(d=6.0, D=12.0, L=19.0, groove_w=1.1, groove_d=0.5, groove_off=1.8)
HOUSING_L = 22.0                    # 行程 = (后梁前面 - 前梁后面) - 滑座轴承座长 = 32 - 22 = 10
ARM_HANDLE = dict(x=247.0, y=225.0, stem_d=10.0, stem_h=20.0, grip_d=14.0, grip_len=44.0)

# 下限位（落位重复性）与上位可调限位
LOWER_POST = dict(d=10.0, x=298.0, ys=(130.0, 320.0), magnet_y=129.5, magnet_d=6.0, magnet_h=3.0, steel_pin_d=4.0, steel_pin_h=4.0)
STOP_BOSS = dict(x0=329.0, x1=339.0, y0=315.0, y1=325.0, z_top=28.0)
STOP_SCREW = dict(x=334.0, y=320.0, size="M5-0.8", length=25.0, head_d=8.5, head_h=5.0)
STOP_NUT = dict(size="M5-0.8")

# ---------------------------------------------------------------- 钳口滑座 [冻结：宽 160、深 10、前缘 X=245]
JAW_Y = (145.0, 305.0)
JAW_DEPTH = 10.0
JAW_FRONT_X = 245.0
PAD_T = 2.0                         # 硅胶垫厚
PAD_GROOVE = 2.0                    # 下钳唇嵌槽深（垫装上后接触面 = Z 50）
PAD_Y = (147.0, 303.0)
LOWER_LIP = dict(x1=280.0, z0=44.0, z1=50.0)
CHEEK = dict(x0=258.0, x1=280.0, t=6.0, z1=71.5)
BRIDGE = dict(x0=247.0, x1=280.0, z0=71.5, z1=77.5)
HOUSING_Y = ((165.0, 185.0), (265.0, 285.0))
LUG = dict(x0=256.0, x1=266.0, y0=217.0, y1=233.0)
HINGE = dict(x=262.0, z=56.5, d=3.0)        # 上钳唇 Ø3 铰销
UPPER_LIP = dict(front_x1=257.0, z_top=58.0, tail_y=(152.0, 298.0), tail_x1=277.0, tail_z=(56.0, 60.0), boss_r=3.2)
CLOSE_SPRING = dict(x=252.0, y=225.0, od=6.0, wire=0.8, turns=6,     # [占位] 钳口常闭压簧
                    seat_d_lip=8.4, seat_d_bridge=7.0)  # 弹簧座孔径：上钳唇侧加大，容纳钳口张开 17.7° 时端圈倾斜

# 钳口偏心手柄（开合）
JAW_CAM = dict(x=274.0, z=63.5, shaft_d=6.0, e=2.0, disk_r=5.0, disk_w=8.0, disk_ys=(168.0, 274.0),
               y0=117.0, y1=305.0, theta_open=-188.0)       # e=2 为本设计取值（任务书未给定）
JAW_BRACKET = dict(x0=262.0, x1=286.0, y0=123.0, y1=145.0, z0=54.0, z1=73.0)
JAW_LEVER = dict(hub_r=12.0, t=5.0, y0=117.0, len=28.0, w=8.0, beta=-30.0, grip_d=10.0, grip_len=12.0,
                 slot_r=6.5, slot_pin_d=3.0, slot_pin_world=180.0, plunger_r=10.0, plunger_world=135.0)

# ---------------------------------------------------------------- 限载单元 [冻结：筒外径 16、长 50、M6、s=8、x_max=10]
UNIT_Y, UNIT_Z = 225.0, 88.0
BARREL = dict(x0=266.0, x1=312.0, od=16.0, id=12.0, wall=3.0, stud_len=8.0)
CAP = dict(x0=312.0, x1=316.0, hole=6.5)
SPRING = dict(wire=0.5, od=10.0, free_len=40.0, n_active=10, n_total=12, G=79300.0)  # [占位] 线径/外径/自由长
PRELOAD = 8.0                       # [占位] 初始预压缩量（由刻度螺母设定）
SPRING_REAR_X = 312.0               # 弹簧后端 = 端盖内面
WASHER = dict(od=11.0, id=6.4, t=2.0)
HEAD_NUT_T = 5.2                    # ISO 4032 M6
SLEEVE = dict(od=8.0, id=6.5)       # 后备限位套（挡圈）
X_MAX = 10.0                        # [冻结] 后备限位
S_IN = 8.0                          # [冻结] 名义输入行程 = 2e
DIAL_NUT = dict(d=18.0, len=7.0, ticks=20)
ROD_END_X = 326.95

# 张紧偏心手柄（装在摆臂后横梁上，竖直轴）
TENS_E = 4.0                        # [冻结] 偏心距
TENS = dict(x=340.0, y=225.0, shaft_d=6.0, disk_r=9.0, disk_z=(83.0, 93.0), shaft_z=(75.0, 110.0),
            theta_lock=188.0)
TENS_BRACKET = dict(x0=300.0, x1=352.0, y0=205.0, y1=245.0, flange_t=3.0, z_bot=(75.0, 78.0),
                    z_top=(99.0, 102.0), wall_t=3.0, hole_d=20.0)
YOKE = dict(half_x_in=9.05, wall=3.05, y0=208.5, y1=241.5, slot_y=(211.5, 238.5), z=(82.0, 94.0))
TENS_LEVER = dict(hub_r=14.0, z=(102.0, 110.0), len=50.0, w=10.0, grip_d=12.0, grip_h=16.0,
                  slot_r=7.0, slot_pin_d=3.0, slot_pin_world=0.0, plunger_r=11.2, plunger_world=270.0)
PLUNGER_SMALL = dict(body_d=5.0, body_len=7.0, ball_d=3.0, protrude=1.0)

# ---------------------------------------------------------------- 纸张 [冻结]
PAPER = dict(x0=55.0, x1=255.0, y0=125.0, y1=325.0, len=200.0)
DATUM_EDGE_X = 70.0                 # 纸在压条前缘 X=70 处离开基准
U_C = 1.0                           # [占位] S3 张紧时滑座实际移动量 u_c（纸松弛 + 硅胶垫剪切 + 纸伸长）
H_CRIT = 2.5                        # [占位] qD²/(2F)：小于此钳口高度时纸在基准端局部贴版（示意）
PAPER_N = 161                       # 纸剖面采样点数

# ---------------------------------------------------------------- 动画时长（秒，网页用）
DURATIONS = {"S0-S2": 3.0, "S2-S3": 4.0, "S3-S4p": 3.0, "S4p-S4": 3.0, "S4-S5": 3.5,
             "S5-S6": 3.0, "S6-S7": 6.0, "S7-S8": 6.0}
HOLD = 1.6                          # 每个状态停留
