# 印承千年 · 木版水印初学者覆纸辅助印台 —— 参数化 CAD 与 3D 演示

摆臂受控落版 + 可调预压串联弹性限力 + 两个偏心手柄 + 人工擦印。
全部几何由 Python 脚本（build123d + bd_warehouse）参数化生成；所有尺寸集中在 `params.py`。

> 概念演示 · 渐进贴版、无拖影、落位重复性、限载安全性均为设计目标，待实验验证。

## 目录

| 路径 | 内容 |
|---|---|
| `params.py` | 全部尺寸参数（[冻结] = 任务书值，[占位] = 待实验确认） |
| `parts.py` | 每个零件一个函数（约 60 个函数，95 个实体） |
| `kinematics.py` | 运动学：S0、S2、S3、S4′、S4、S5、S6、S7、S8，h = 4 / 6 / 12；圆弧位移校核；纸张示意剖面 → `kinematics_report.txt`、`viewer/data/states.*` |
| `assembly.py` | 按状态装配；逐对布尔求交干涉检查 + 连通性检查 → `interference_report.md`；STEP 导出 |
| `export_glb.py` | 每个零件的 GLB（带材质颜色）+ 网页内嵌数据 |
| `make_docs.py` | 生成 `bom.md`、`assumptions.md` |
| `make_drawings.py` | 生成 `drawings/` 下的 SVG 工程图 |
| `step/` | `assembly_<状态>_h6.step`（S0–S8 共 9 个）+ `assembly_S3_h4.step`、`assembly_S3_h12.step`；`parts/` 下 95 个零件 STEP（设计姿态） |
| `glb/` | 95 个零件 GLB（米制、glTF Y-up） |
| `drawings/` | `assembly_three_view_S3_h6.svg`（三视图）、`limiter_section.svg`（限载单元剖视，含 s=8、x_op≥1、x_max=10、u_in=u_c+x、F≤F_pre+k·s） |
| `viewer/index.html` | 离线 3D 动画网页（双击即可打开，不联网） |
| `renders/` | 1920×1080 渲染图；`demo_S0-S8_h6.webm` 全流程视频；`selfcheck/` 无头自检截图与日志 |
| `tools/` | `selfcheck.mjs`（无头浏览器自检 / 渲染 / 录制）、`verify_step.py`（STEP 重读校核）、`verify_glb.py`（GLB 位置校核） |

## 复现

```bash
python3 -m venv venv && venv/bin/pip install -r requirements.txt
cd cad
../venv/bin/python kinematics.py          # 运动学 + 报告 + 网页状态数据
../venv/bin/python assembly.py check      # 27 个状态干涉/连通检查（约 5 分钟，4 进程）
../venv/bin/python assembly.py sweep      # 另加 h=6 过渡段 50 个中间姿态（约 16 分钟）
../venv/bin/python assembly.py step       # STEP
../venv/bin/python export_glb.py          # GLB + 网页数据
../venv/bin/python make_docs.py           # bom.md / assumptions.md
../venv/bin/python make_drawings.py       # SVG 工程图
node tools/selfcheck.mjs check|renders|frames|record   # 需要 playwright + chromium；frames 需要 ffmpeg
```

## 网页查看器 `viewer/index.html`

- 双击打开（Chrome / Edge / Firefox）；Three.js r160 与 GLTFLoader 等打包在 `viewer/lib/three-bundle.min.js`，GLB 以 base64 内嵌在 `viewer/data/glb_data.js`，因此 `file://` 下也能加载，不访问任何外部网络。复制时请连同整个 `viewer/` 目录。
- 动画由 `kinematics.py` 导出的状态数据驱动（S0→S8 插值），网页内的刚体变换与 Python 关键帧矩阵逐元素比对，最大偏差 2.9e-4 mm。
- 控件：播放/暂停、上一步/下一步、状态跳转、速度、爆炸视图、剖切限载单元、h = 4/6/12、标签、SSAO、软阴影、3 个视角（总览 / 侧视 / 拉纸单元特写）、录制 webm。
- 侧视显示 h ≥ qD²/(2F)（理想小挠度膜模型，h 与 F 由实验确定）和钳口圆弧轨迹（含 X 放大 20× 的插图）。
- 录制：页内 `MediaRecorder` 录制画布（含字幕、横幅、标签），按真实时间推进（约 47 s），结束后在 WebM 头中补写时长并自动下载。帧率取决于电脑显卡（无头软件渲染下实测约 1 fps，见 `renders/demo_S0-S8_h6_inpage.webm`）；本仓库的 `renders/demo_S0-S8_h6.webm` 是用 `selfcheck.mjs frames` 逐帧截图再由 ffmpeg 编码的，节奏与时间轴一致。

## 在 SolidWorks 中打开 STEP 的说明

- **这些 STEP 不是 SolidWorks 原生文件**：没有配合（Mates）、没有特征树（导入后是无参数的“输入实体”）、没有 Motion Study。参数化在 `params.py` 中，改尺寸请改 Python 后重新生成。
- 每个 `assembly_*.step` 是**一个状态的静态位置**（各零件已按该状态放好）。若需在 SolidWorks 中做运动，请把 `step/parts/` 的零件（设计姿态，即下位、滑座名义位置）插入装配体后自行添加配合：枢轴同轴（X320, Z53, 沿 Y）、滑座沿 X 移动 0–10、上钳唇绕 Ø3 铰销、两个偏心轴等。
- 打开方式：文件 → 打开 → 类型选 STEP (*.step;*.stp)；建议在打开对话框的“选项”中选择把 STEP 作为装配体导入（使每个零件成为独立组件；选项的具体名称随 SolidWorks 版本不同）；单位为 **mm**。导入后可运行“输入诊断”，本仓库已用 `tools/verify_step.py` 重读校核：每个总装 96 个实体（95 个零件 + 示意纸张）、全部有效；95 个零件 STEP 各含 1 个有效实体。
- 零件名称写在 STEP 的产品标签中（与 `bom.md`、`glb/` 文件名一致），颜色按材质写入。
- 螺钉/螺母为 bd_warehouse ISO 4762 / ISO 4032 简化模型（无螺纹牙型）；弹簧为真实螺旋扫掠实体，总装中按该状态的压缩长度生成。
- 配合面按名义尺寸零间隙建模（见 `assumptions.md`），出图加工时需另加公差。
- 每个总装 STEP 约 19 MB（主要是滚花与刻字的曲面）。

## 未完成 / 限制

见仓库最终报告与 `assumptions.md`。要点：纸张为示意形状而非柔性仿真；弹簧、阻尼器等为占位参数；未使用 Blender（环境中没有），渲染图来自网页渲染器的无头截图。
