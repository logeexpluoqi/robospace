# robospace × MuJoCo 可视化 demo

把 **robospace 自己算出来的改进 DH（MDH）模型与轨迹** 放进 [MuJoCo](https://mujoco.org/) 里渲染成动画，并用 MuJoCo 的正运动学对库做**交叉验证**。

核心约定：Python 侧**不手写第二份机器人模型**，也不手改描述文件。C++ 程序 `mj_export` 把库里的 MDH 参数表（`RoboChain::links()`）、轨迹（**工具路径**：直线段 + 圆弧回转段经 `ik()` 逐点求解，或关节空间直接生成）、以及对应的 `fk()` 位姿导出成 JSON；**每个机型的 MuJoCo 描述单独存放在 `demo/robot/<id>.xml`**，由这份 JSON 生成（`--write-robots`），并有漂移校验（`--check-robots`）。因此画面里动的永远是「库自己算出来的模型和轨迹」。

`demo/` 下 5 个示例程序演示到的**每一个机型**都能被 MuJoCo 可视化，并且可以按「某个 demo」这个粒度一键演示（`--demo`）。

## 目录

```
demo/demo_models.h          7 个真实机型的单一来源（DH 表 + 来源 + 初始关节配置 + 工具路径），demo 与导出器共用
demo/mj_export.cpp          C++：导出 7 个机型的 MDH + 工具路径 + 运动轨迹 JSON（目标 mj_export）
demo/robot/<id>.xml         机器人描述文件：每个机型一个 MuJoCo MJCF（图元几何，无网格资产）
demo/mujoco/render_demo.py  Python：读描述文件 + 拼场景、离屏渲染 GIF/PNG、交叉验证
demo/run_demo.py            一键入口（跨平台 Python）：构建 -> 导出 -> 检查描述文件 ->（可选）跑 C++ demo -> 渲染 -> 汇总
demo/pyproject.toml         demo 的 Python 环境（由 uv 管理：mujoco / numpy / pillow）
demo/mujoco/README.md       本文档
```

## 覆盖的机型（7 个）与「demo ↔ 机型」对照

全部 7 个机型都是**真实公开机型**（或真实机型的子链），参数来源与外部核验记录在
`demo/demo_models.h` 中，示例程序、导出器与单元测试**共用同一份参数表**。

| robot id | 来源 demo | 真实机型 | DH 约定 | 运动方式 | 任务维数 | 关节数 |
|---|---|---|---|---|---|---|
| `ur5` | `demo_ur5` | Universal Robots UR5 | 标准 DH → `form_sdh` | **路径跟踪** | 6 | 6 |
| `iiwa7` | `demo_iiwa7` | KUKA LBR iiwa 7 R800 | 改进 DH（原表） | **路径跟踪** | 6 | 7 |
| `iiwa3` | `demo_iiwa7` | 同机型的前 3 关节（真实子链） | 改进 DH | **关节空间（无笛卡尔目标）** | 3 | 3 |
| `puma560` | `demo_puma560` | Unimation PUMA 560 | 标准 DH → `form_sdh` | **路径跟踪** | 6 | 6 |
| `puma560_tool` | `demo_puma560` | PUMA 560 + 工具行 + 锁死工具连杆 | 标准 DH（非平凡工具行） | **路径跟踪** | 6 | 7 |
| `scara4` | `demo_scara` | AdeptOne SCARA（R-R-R-P → R-R-P-R） | 标准 DH → `form_sdh` | **路径跟踪** | 3 | 4 |
| `cartesian3` | `demo_cartesian` | 三轴直角坐标机器人 | 正交构型（厂商无 DH 表） | **路径跟踪** | 3 | 3 |

### 每个机型的参数来源与外部核验

| robot id | 来源 | 外部核验（由 `test/real_robot_test.cpp` 固化为断言） |
|---|---|---|
| `ur5` | Universal Robots 官方 DH 参数页；并与官方 ROS 2 描述逐行核对 | 零位 \|p\| = 839.4 mm vs 官方 850 mm 臂展；末行 `a6=alpha6=0` → 补偿为单位阵；**与 `Universal_Robots_ROS2_Description` 的 URDF 逐行一致** |
| `iiwa7` | Zenodo《Inverse kinematics of the KUKA LBR iiwa R800》+ IJOMAM；并与 iiwa_stack URDF 核对 | **零位法兰 (0, 0, 1266) mm = KUKA 公布尺寸 A，偏差 0**；`d3+d5 = 800 mm`；**限位与偏移与 `IFL-CAMP/iiwa_stack` 的 URDF 一致** |
| `iiwa3` | 同上 iiwa 表的前 3 行 | 位置秩 = **2**，关节 3 位置列恒为 0，末端锁在半径 400 mm 球面 |
| `puma560` | Peter Corke Robotics Toolbox `mdl_puma560` | 零位腕心 (452.1, −150.05, 431.8) mm；**DH 表与 `qlim` 与 `mdl_puma560.m` 逐项一致**（`q2 = −90°` 超出真实限位 `[−45, 225]`） |
| `puma560_tool` | 上表 + 刻意非平凡的工具行 `a6=30mm, alpha6=20°` | 锁死连杆等价于标准 DH 补偿：`T(0,7) = T(0,6)·E` 误差 0 |
| `scara4` | 汉堡大学 TAMS《Introduction to Robotics》Assignment 2 | 零位水平半径 800 mm = `a1+a2` = 425+375（与公开臂展 ~800 mm 一致） |
| `cartesian3` | 结构为标准正交构型；行程取 Yamaha XY-X / MXYx 目录 | J 为**常数**正交置换阵、`JᵀJ = I`、与位形无关 |

> **两处「未确认」的外部信息**已在 `demo/demo_models.h` 明确标注为**建模选择**而非厂商数据：
> AdeptOne 的关节限位（原厂手册存在但抓取不到限位章节），以及直角坐标机型的 DH 轴顺序
> （厂商不公布龙门 DH 表）。相关数字没有被伪装成原厂参数。

### 开源模型调研：为什么这里是 MJCF 图元而不是下载来的网格模型

为了让「真实机型」不只是自述，我们核对了一遍公开的开源机器人描述（URDF / MJCF）：

1. **UR5 → 完全对上。** `UniversalRobots/Universal_Robots_ROS2_Description`（BSD-3-Clause）的
   `config/ur5/default_kinematics.yaml` 给出 shoulder / upper_arm / forearm / wrist_1/2/3 的关节
   原点，逐项复现本仓库的 `d1/a2/a3/d4/d5/d6 = 89.159 / −425 / −392.25 / 109.15 / 94.65 / 82.3 mm`
   与 `alpha = +90 / +90 / −90`。这条已经写进 `demo_models.h` 的「来源 / 核验」字段，并随
   `--write-robots` 出现在 `demo/robot/ur5.xml` 的文件头里。
2. **KUKA iiwa 7 R800 → 对上。** `IFL-CAMP/iiwa_stack`（BSD-2-Clause）的 `iiwa7.xacro` 关节限位是
   `±170 / ±120 / ±170 / ±120 / ±170 / ±120 / ±175`，本仓库完全一致；其累积关节偏移正好给出
   `d1 = 150+190 = 340`、`d3 = 210+190 = 400`、`d5 = 210+190 = 400`、`d7 = 81+45 = 126 mm`。
3. **PUMA 560 → 对上（在同一约定下）。** `petercorke/robotics-toolbox-matlab` 的
   [`mdl_puma560.m`](https://github.com/petercorke/robotics-toolbox-matlab/blob/master/models/mdl_puma560.m)
   的 `d/a/alpha` 与 `qlim`（`[−160,160] [−45,225] [−225,45] [−110,170] [−100,100] [−266,266]`）与本仓库
   逐项一致。同一台机器在别的仓库里会出现别的数字（例如 `roboticslibrary/rl` 把底座 660.4 mm 折进
   J1、alpha 整体反号），那是**坐标系约定**差异，不是矛盾。
4. **别把同系列的其它型号当成本机型。** MuJoCo Menagerie 里只有 **UR5e** 和 **iiwa 14**——与
   UR5、iiwa **7 R800** 不是同一台机器，肩部与腕部偏移都不同，直接替换会得到错误的运动学。
5. **SCARA 与三轴直角坐标没有能对上的开源描述**：能找到的 SCARA 描述（如 Dobot M1Pro）是另一台
   机型；Yamaha 龙门只公开 PDF/CAD。它们的数字仍来自公开图纸与目录，并在上面明确标注为建模选择。
6. **网格资产太重**：真实机型的官方描述普遍带 `.dae` / `.stl` / `.obj` 网格（Menagerie 的 UR5e
   资产是几十 MB 量级），而 `.dae` MuJoCo 还不支持。这些体积对仓库与渲染内存都不友好，且**与上面
   已经核验过的运动学无关**——所以 `demo/robot/*.xml` 用 MuJoCo 原生图元表达几何。
7. **MuJoCo 官方推荐的落地形态**正是「URDF 载入 → 另存为 MJCF（`mj_saveLastXML`）→ 之后只维护
   MJCF」。`demo/robot/*.xml` 就是这个「只维护 MJCF」的形态，只不过生成源是本仓库自己的模型
   （单一事实来源），而不是某个第三方 URDF。

因此：模型身份与运动学有**公开来源 + 独立核验**（上面每一条都可以点开核对），而几何是图元近似——
它只影响画面，不影响任何数值结论。

「demo ↔ 机型」的机器可读版本在 `build/mj_export.json` 的 `demos` 字段里：

```json
"demos": {
  "demo_cartesian": ["cartesian3"],
  "demo_iiwa7":     ["iiwa7", "iiwa3"],
  "demo_puma560":   ["puma560", "puma560_tool"],
  "demo_scara":     ["scara4"],
  "demo_ur5":       ["ur5"]
}
```

### 每个示例演示的都是「初始位姿 → 工具路径 → 运动过程」

`demo_models.h` 为每个机型定义了一个**初始关节配置** `q_init` 与一条**工具路径** `Path`。路径由若干**段**
（`PathPoint`）组成，每段用一个**基坐标系下的绝对位置** `(x, y, z)`（mm）加一个**相对初始位姿
`fk(q_init)` 的姿态偏置**（ZYX，度，左乘在初始姿态上）描述，并带一个段类型 `LegKind` 与采样点数。路径用
`PathBuilder` 流式构造：`to(x, y, z, samples, ...)` 到绝对点、`by(dx, dy, dz, ...)` 到相对点、
`arc(dz_delta, sweep, count, steps, drz, drx, dry)` 绕基座 Z 轴回转而**同时螺旋上升**（工具行程 ≈ 半径 × 回转角），
并在整段内**线性地**叠加工具的偏航 / 滚转 / 俯仰变化（`drz` / `drx` / `dry`），所以姿态在路径上也是连续变化的。
`waypoints()` 以 `fk(q_init)` 为第 0 个路点（**初始位姿本身**），随后每一段用**位置线性插值 + 姿态四元数 slerp**
展开成 `samples` 个路点（含该段终点），然后**逐路点用 `ik()` 求解**（以上一点解作下一点初值）。因此

* 文本示例打印：初始位姿、路径段数/路点数、TCP 路径长度与包围盒、路径终点位姿、每个路点的位置/姿态残差、
  到位位姿、最大残差与关节限位占用；
* MuJoCo 动画标注：**绿方块 = 初始位姿、红方块 = 路径终点、黄点 + 红/绿/蓝 x/y/z 三轴 = TCP 工具坐标系（姿态一变
  三轴立刻跟着转，沿途另摆 6 个同样的坐标系快照）、白点 = 路径拐点、淡蓝带 = TCP 轨迹（`fk_pose` 连成的连续带）**；
* 连杆橙色、关节深蓝（关节轴处的圆柱壳体）、底座灰蓝 —— 连杆与关节一眼可分，不会糊成一种颜色；
* JSON 里对应 `initial_pose` / `target_pose`（路径终点）/ `fk_pose`（TCP 轨迹，含位置与姿态）三个字段，
  路径本身在 `path` 字段里（见下）。

路径是**按各机型的真实工作空间设计并迭代出来的**，不是随便给的：它保证末端在整条路径上都不越限、不超出工作
空间。几个关键取舍（注释见 `demo/demo_models.h`）：

* **PUMA 560**：J1 只有 ±160°，工具起始方位角 −152.7°，回转超过约 160° 就会离开 J1 的可达方位带，
  所以回转取 150°（留 12 % 余量），并让**工具偏航跟随其位置的方位角**（`drz = 方位角 − (−152.7°)`）——
  若保持固定世界姿态，腕部（J4/J5/J6）会先顶到限位、路径不再可跟踪。工具**俯仰**再叠一个 −22° → +18° → −15° → +8°
  的摆动，让姿态变化看得见；整条路径的 \|p\| 始终低于 84 % 臂展。
* **SCARA**：从完全伸直的零位出发（752 mm，臂展 800 mm），第一段先内收到 r = 475 mm，然后两段圆弧
  **+160° 与 −180°** 绕基座轴回转（Z 轴同步升降），再径向外伸到 r = 620 mm、收回到 r = 397 mm —— 约 3.8 m。
  回转**故意不对称**，因为 J1 只有 ±132°，且该半径下肘部分支的可达方位带是单侧的；Z 行程（0…200 mm）
  始终落在 21 %～82 %。它是**位置任务**（3 维），路径里没有姿态目标（`drx/dry/drz` 会被 `waypoints()`
  丢弃），J4 的位置雅可比列恒为 0、最小范数解也不动它，所以工具坐标系整段不转 —— 这是库的计算结果。
* **iiwa 7 R800**：回转 150° 出去、再 150° 转回（一正一反、对称，A1 ±170° 留 20° 余量），工具偏航全程跟随方位角
  ——若姿态完全固定，A6 会在 ±120° 限位上顶到 100 % 而路径不再可跟踪；工具**俯仰**再叠 −35° / +55°。
  初始位姿是 `q_init = {0, 60, 0, −60, 0, 60, 0}`（TCP 在 (693, 0, 214) mm），因为旧值
  `{0, 60, 0, −90, 0, 90, 0}` 一开始就把 A4/A6 用到 75 %，大量路点不可达。行程 3978 mm，最紧 A6 86 %。
* **UR5**：六个关节都是 ±360°，所以一次 205° 的连续螺旋回转（175° + 30°）之后可以再**反向回转 175°**，
  工具偏航随方位角、俯仰在 −60° / +60° / −40° 之间摆动，最后一段再把手腕滚转 +40° —— 姿态一路都在变；
  两段长回转一正一反、构成对称回路，最坏占用仅 65 %（J1），行程 6005 mm，最坏 \|p\| 约 810 mm（臂展 850 mm）。
* **三轴直角坐标**：两圈矩形巡回 + 对角线的全行程巡游，全部落在厂商公布行程内（X 1000 / Y 700 / Z 200 mm）；
  三轴全为移动关节，**没有任何转动自由度**，因此工具姿态恒定（坐标系不动）；每个路点都精确可解（残差 7e-12 mm），
  还有一个测试把 TCP 轨迹长度与各段长度的闭式和交叉核对。

一个踩过并修掉的坑：`arc()` 的高度偏置必须**沿回转线性爬升**（螺旋）。早期版本把整个 `dz_delta` 加到每个弧点上，
产生 80 mm 的瞬时跳变，IK 因此失败。

### 为什么 `iiwa3` 是「关节空间演示」

`iiwa3` 是 KUKA LBR iiwa 7 R800 的**前 3 个关节**。该机型的改进 DH 表里**所有 `a` 都为 0**，因此末端
点（frame {3} 的原点）正好落在**关节 3 的轴线上**，关节 3 的位置雅可比列恒为零：

```
p_end - p_(joint 3 axis) 与关节 3 轴平行   =>   z_(3) x (p_end - p_(3)) = 0
```

结果是 3 个转动关节做位置任务时 `rank(J) = 2`（实测），末端点被约束在一个**球面**上——实测轨迹全程
`|p_end - frame{2} 原点| = 400.000000 mm`（即 `d3`）。所以对 `iiwa3` **不能用 3 维位置 IK 去追任意笛卡尔
路径**（工作空间只有 2 维），本 demo 对它改用**关节空间运动**，在 JSON 里标成
`"motion": "joint_space"` 且 `"target_pose": null`——明确标注「无笛卡尔目标」，而不是伪造一个目标位姿。

> 这里刻意**没有**引入自造的 3R 教学模型：调研确认工业界不存在以纯 3R 身份公开、且带权威 DH 表的
> 机型，因此改用真实机型的一段真实子链来演示秩亏，判据与数据都可溯源。

其余 6 个机型都用 `ik()` 逐点求解它们各自的工具路径（直线段 + 圆弧回转段），
采样点以上一点解作为下一点初值（continuation）。

## 依赖与安装

只需要 Python 3 + `mujoco`、`numpy`、`pillow` 三个包。**Python 环境由 [uv](https://docs.astral.sh/uv/) 管理**，声明在 `demo/pyproject.toml` 里：

```bash
uv sync          # 首次：创建 demo/.venv 并按 pyproject.toml 安装依赖
uv run demo/run_demo.py --no-gui
```

uv 会按 `requires-python`（>= 3.9）自动准备解释器，**不依赖系统的 pip 或 `python3-venv`**——
这也顺带解决了以前「Debian/Ubuntu 的 `python3 -m venv` 因缺少 `ensurepip` 直接失败」的问题。

不想用 uv 也可以：在任意已装好这三个包的 Python 环境里直接运行

```bash
python3 demo/mujoco/render_demo.py --model-json build/mj_export.json --no-gui   # 需要先生成 JSON
```

入口脚本 `demo/run_demo.py` 还会兜底：它先检查当前解释器能否导入 `mujoco` / `numpy` / `pillow`，
缺任何一项就自动改用 `uv run --project demo ...` 执行，并打印提示；如果本机连 uv 都没有，则给出
「安装 uv」与「手动 `pip install mujoco numpy pillow`」两条出路。

### 离线 / 无网络时的替代方案

* 在一台可联网的机器上下载 wheel，拷到本机后离线安装到 `demo/.venv`：
  ```bash
  uv pip install --no-index --find-links=wheels/ mujoco numpy pillow
  # 或不使用 uv：
  /path/to/python -m pip install --no-index --find-links=wheels/ mujoco numpy pillow
  ```
* 或者直接用任何已经装好这三个包的 Python 解释器跑 `demo/mujoco/render_demo.py`（见上）。

### 渲染后端

离屏渲染与交互窗口都依赖可用的 GL 后端。本仓库的验证环境里只有 `MUJOCO_GL=glfw` 成功：

| 环境 | 可用后端 | 说明 |
|---|---|---|
| 无显示器沙箱 / CI | `glfw` | `osmesa` / `egl` 均失败（未安装 `libOSMesa`） |
| WSL2 + WSLg | `glfw` | 同一个后端既能离屏渲染，也能打开交互窗口 |

所以脚本默认使用并导出 `MUJOCO_GL=glfw`，需要时可以从外部覆盖：

```bash
MUJOCO_GL=egl uv run demo/run_demo.py --no-gui
```

> WSL 下 WSLg 的 GL 是**软件渲染**（WSLg 日志里能看到
> `Failed to initialize glamor, falling back to sw`），因此画面帧率不高，但不影响正确性。

## 一键运行

```bash
uv run demo/run_demo.py                                  # 全部 7 个机型（有显示则开窗，否则离屏）
uv run demo/run_demo.py --no-gui                         # 强制离屏渲染，生成 7 套 GIF/海报
uv run demo/run_demo.py --demo demo_iiwa7                # 先跑 ./build/demo_iiwa7，再渲染 iiwa7 + iiwa3
uv run demo/run_demo.py --demo ur5                       # 同上（简写）
uv run demo/run_demo.py --demo scara                     # 渲染 scara4
uv run demo/run_demo.py --list                           # 列出所有机型、所属 demo 与描述文件后退出
uv run demo/run_demo.py --robot ur5 --robot scara4       # 只渲染指定机型
uv run demo/run_demo.py --fps 15 --frames 90 --width 800 --height 600
uv run demo/run_demo.py --jobs 2                         # 只用 2 个并行编译进程（内存紧张时）
uv run demo/run_demo.py --help                           # 中文用法说明（含 demo↔机型 对照表）
```

> **内存**：默认 `-j4` 而不是全部核心。Eigen 的重模板实例化会让单个编译进程的峰值内存达到 1GB
> 量级，16GB 机器上 20 核全并行会把内存打满；渲染按机型串行，描述文件里也没有网格资产。
> 实测：全量构建 + 首轮渲染峰值常驻内存约 1.8 GB，纯渲染（`--no-build`）约 0.55 GB。

### 机器人描述文件 `demo/robot/<id>.xml`

每个机型一个 MuJoCo MJCF 描述文件，文件名就是 `--robot` 接受的机型 id（`ur5.xml`、`iiwa7.xml`、
`iiwa3.xml`、`puma560.xml`、`puma560_tool.xml`、`scara4.xml`、`cartesian3.xml`）。每个文件都是
**独立可用**的机器人模型（只含这台机器人的颜色与连杆树），场景由渲染器拼上去。

它们**不需要手工维护**：

```bash
uv run demo/run_demo.py --write-robots   # 按库的模型重新生成 demo/robot/<id>.xml
uv run demo/run_demo.py --check-robots   # 漂移校验：与库的模型不一致就非零退出（纯文本比对，不加载 MuJoCo）
```

`--write-robots` / `--check-robots` 只需要 `build/mj_export.json`，所以可以配 `--no-build` 快速跑：

```bash
uv run demo/run_demo.py --check-robots --no-build
```

渲染时会额外做一层**数值**校验：`demo/robot/<id>.xml` 里的连杆树在 MuJoCo 里算出的正运动学，
必须与库 `fk()` 的每个采样点一致（见下面「交叉验证」）。

#### 接入外部描述文件（网格模型）

`demo/robot/<id>.xml` 也接受**手工编写、带网格**的描述文件：把文件放到同名路径（例如换成
`demo/robot/ur5.xml`），并把网格放在它旁边（用 `<compiler meshdir="...">` 指向）。渲染器会自动识别并
原样使用，规则如下。

- **不会被覆盖**：`--write-robots` / `--check-robots` 检测到文件里含 `<mesh>` 或 `meshdir` 就跳过它，
  生成器**不会**用图元模型覆盖外部模型。
- **网格路径**：`meshdir` 可以是相对描述文件的路径（渲染器会转成绝对路径）；格式用 `.stl` / `.obj`
  （`.dae` MuJoCo 不支持）。建议把网格放进 `demo/robot/<id>/` 并令 `meshdir="<id>"`，保持仓库自包含。
- **必须保持运动学骨架**：渲染时逐点比对 MuJoCo 正运动学与库 `fk()`（判据 1e-6），所以**只替换
  `<geom>`，不要改动**由 MDH 转换来的那部分结构：
  - `base → L1 → … → Ln → ee` 的 body 层级与命名；
  - 关节名 `j1 .. jn`、类型 `hinge`（转动）/ `slide`（移动）、轴为 body 局部 `z`；
  - body 的 `pos` / `quat`（即 `Rx(alpha)·Dx(a)` 与 `Dz(d)` 的放置）；
  - 末端 `ee` body 及其中的 `ee` site（TCP）；
  - `<compiler angle="radian"/>`（关节值按弧度解析）。
  **最稳妥**：先用 `--write-robots` 生成 `<id>.xml`，在它基础上只替换 `<geom>`，其余保持不动。
- **自带材质**：描述文件需自带 `<material>`（场景会复用它们来给连杆/底座上色）。
- **许可与出处**：外部网格/描述入库时请保留其原始许可，并在文件头注释里注明来源与许可。

### WSL / 桌面环境：默认打开交互窗口

渲染前脚本会检测显示环境并明确打印本次的模式：

| 环境 | 默认行为 | 日志 |
|---|---|---|
| 桌面环境，或 WSL + **WSLg**（`DISPLAY` / `WAYLAND_DISPLAY` 非空），**且**标准输出是终端 | **打开交互窗口**，轨迹循环播放直到你关闭窗口 | `渲染（交互窗口）` |
| 无显示 / CI / 容器，或标准输出非终端（被重定向、管道接走） | 离屏渲染，生成 GIF/海报 | `未检测到可用显示（DISPLAY / WAYLAND_DISPLAY），使用离屏渲染` |
| 显式给了 `--no-gui` | 离屏渲染 | `渲染（离屏）` |

macOS / Windows 上不需要 `DISPLAY` 这类环境变量，只要标准输出是终端即视为可交互。

要点：

* **窗口会循环播放**，鼠标左键旋转 / 右键平移 / 滚轮缩放，**关闭窗口后**才继续下一个机型；
* 交互模式**不生成** GIF/海报，脚本汇总里会提示
  `想生成 GIF/海报请加 --no-gui`；
* 「标准输出非终端就不自动开窗」是刻意的安全判断：窗口要手动关闭，无人值守的脚本 / CI 里
  自动开窗会**永久阻塞**，所以那种情况一律走离屏渲染；
* 想强制开窗用 `--gui`，想强制离屏用 `--no-gui`，也可以用环境变量 `ROBOSPACE_DEMO_GUI=0/1`。

WSL 下确认 WSLg 是否就绪：

```bash
echo "$DISPLAY" "$WAYLAND_DISPLAY"     # 例如 :0 wayland-0
ls /mnt/wslg/versions.txt              # WSLg 版本文件，存在即已启用
```

**如果窗口打开后几秒自己消失**：这是 WSLg 会话层面的问题（Windows 侧会话断开、软件 GL 被
合成器回收等），不是渲染错误。播放器已经把窗口同步频率固定为约 **60 Hz**，与动画 `--fps`
解耦（同步间隔过长时 WSLg 更容易把窗口拆掉）；先关掉其它 WSLg 窗口、重跑一次，或改用
`--no-gui` 看产物。

WSL 下另一种查看方式：把 `build/mujoco/` 用资源管理器直接打开（GIF/海报都是普通文件）

```bash
explorer.exe "$(wslpath -w build/mujoco)"
```

### `--demo` 做了什么

`--demo NAME`（`NAME` 接受 `demo_ur5` 或简写 `ur5`，可选 `demo_ur5` `demo_iiwa7` `demo_puma560`
`demo_scara` `demo_cartesian`）会：

1. 若 `./build/<demo>` 不存在，先 `cmake --build build --target <demo>`；
2. 运行 `./build/<demo>`，把它的**文本输出原样透传**给用户；
3. 调用 `render_demo.py --demo NAME`，**只渲染该 demo 覆盖的机型**。

这就是「demo 里的例子用 MuJoCo 可视化演示」：一条命令既能复现示例程序的文字输出，又能把该示例演示到的每个机型渲染成动画。它与 `--robot` 互斥（`--demo` 本身就是一组机型）。

`demo/run_demo.py` 还做的事：

1. 先检查当前解释器能否导入 `mujoco` / `numpy` / `pillow`，缺了就自动改用 uv 环境重跑（见「依赖与安装」）；
2. `build/` 未配置时执行 `cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DROBOSPACE_ENABLE_COVERAGE=OFF`（可用 Ninja 时加 `-G Ninja`；不新建其它构建目录）；
3. `cmake --build build --target mj_export -j <jobs>` 并运行它，导出 `build/mj_export.json`；
4. 检查 `demo/robot/<id>.xml`：缺哪个机型就按库的模型补哪个（`--check-robots` 时改为只校验）；
5. 调用 `demo/mujoco/render_demo.py`，中文汇总产物路径、IK 残差与交叉验证结果。

路径全部由脚本自身位置推导（相对路径参数按仓库根解析），不依赖调用者的当前目录。**Python/MuJoCo 相关的问题只会让脚本失败，不会影响 C++ 侧的构建**（`mj_export` 与 Python 之间只通过 JSON 文件通信）。

### 关于机型换代与旧产物清理

早期版本的示例用的是**自造机型**（`arm6` / `arm3_3r` / `arm3_rrp` / `arm3_tool` / `gantry3` /
`gantry6` / `arm7`）。现在全部换成了**真实公开机型**（`ur5` / `iiwa7` / `iiwa3` / `puma560` /
`puma560_tool` / `scara4` / `cartesian3`），对应的描述文件是 `demo/robot/` 下的 7 个 `<id>.xml`。
如果 `build/mujoco/` 里还留着旧文件名的产物（`.gif` / `.mp4` / `.xml` / `_poster.png`），
它们只是历史产物，删掉即可（`rm -f build/mujoco/arm6* build/mujoco/gantry* ...`）。

### render_demo.py 直接调用

```bash
MUJOCO_GL=glfw python demo/mujoco/render_demo.py \
    --model-json build/mj_export.json --robot-dir demo/robot \
    --out-dir build/mujoco \
    [--robot NAME]... [--demo NAME] [--list] [--frames N] [--fps N] [--gui] \
    [--write-robots | --check-robots]
```

| 参数 | 默认 | 说明 |
|---|---|---|
| `--model-json` | `build/mj_export.json` | `mj_export` 生成的 JSON |
| `--robot-dir` | `demo/robot` | 机器人描述文件目录（每个机型一个 `<id>.xml`） |
| `--out-dir` | `build/mujoco` | 产物目录 |
| `--robot` | 全部 | 可重复；只渲染指定 robot id |
| `--demo` | — | 只渲染某个 demo 覆盖的机型，接受 `demo_ur5` 或 `ur5`；与 `--robot` 互斥 |
| `--list` | 关 | 列出所有机型、所属 demo 与描述文件后退出（不需要 MuJoCo） |
| `--write-robots` | 关 | 按库的模型重新生成 `demo/robot/<id>.xml` 后退出（不需要 MuJoCo） |
| `--check-robots` | 关 | 校验描述文件与库的模型是否一致后退出（不需要 MuJoCo） |
| `--frames` | 约 9 s 对应帧数 | 动画帧数（轨迹按其线性重采样） |
| `--fps` | 20 | 动画帧率 |
| `--width` / `--height` | 640 / 480 | 渲染分辨率 |
| `--gui` | 关 | 用 `mujoco.viewer` 打开交互窗口循环播放；`run_demo.py` 在检测到显示时会自动加上它 |

退出码：**全部（被选中的）机型渲染成功且交叉验证通过才是 `0`**。

## 产物

全部中间与输出文件都在 `build/`（已被 `.gitignore` 忽略，不会提交仓库），
**提交进仓库的只有 `demo/robot/<id>.xml` 这 7 个机器人描述文件，以及一份现成的 GIF 画廊 `demo/gifs/`**：

```
demo/robot/<id>.xml                机器人描述文件（MJCF，提交进仓库；由 --write-robots 生成）
demo/gifs/<robot id>.gif           现成画廊：每个机型一份 480×360、约 9 s 的动画（提交进仓库，开箱即看）
demo/gifs/<robot id>_poster.png    画廊对应的多机位海报（960×720，提交进仓库）
build/mj_export.json               库导出的 MDH 模型 + 工具路径（path）+ 轨迹 + fk_pose + demos 分组
build/mujoco/<robot id>.gif        动画（离屏模式；无 ffmpeg 时为主产物）
build/mujoco/<robot id>.mp4        仅在系统存在 ffmpeg 时额外生成
build/mujoco/<robot id>_poster.png 多机位拼图（2×2，一个动画里取 4 帧）
build/mujoco/<robot id>.xml        渲染用的完整场景：描述文件 + 地面/灯光/位姿标记，便于排查
```

> 下表的 GIF/海报是**离屏模式**（`--no-gui`，或没有可用显示时）的产物；交互窗口模式只播放
> 动画、不写这些文件。动画默认 **180 帧 @ 20 fps ≈ 9 s**（比早期版本更长，便于看清整条轨迹）。

实测（默认 180 帧、640×480、20 fps ≈ 9 s；poster 为 1280×960）：

| robot | GIF 帧数 | GIF 大小 | poster 分辨率 |
|---|---|---|---|
| ur5 | 180 | 3571 KB | 1280×960 |
| iiwa7 | 180 | 3406 KB | 1280×960 |
| iiwa3 | 180 | 2620 KB | 1280×960 |
| puma560 | 180 | 3130 KB | 1280×960 |
| puma560_tool | 180 | 3154 KB | 1280×960 |
| scara4 | 180 | 3727 KB | 1280×960 |
| cartesian3 | 180 | 4132 KB | 1280×960 |

## MDH -> MJCF 的映射

库的连杆变换是 `T(i-1, i) = Rx(alpha)·Dx(a)·Rz(theta)·Dz(d)`（改进 DH / Craig）。每个机型的
`demo/robot/<id>.xml` 就是按下面的规则生成的：

* **`Rx(alpha_i)·Dx(a_i)` 作为 body 的固定 `pos`/`quat`（前置）**；
* 随后在该 body 内放一个绕**本地 z 轴**的关节：转动 → `hinge`，移动 → `slide`（`range` 取自 `qlim`）；
* 连杆末尾的 `Dz(d_i)` 由**下一个 body 的 `pos`** 承担：`Q_(i+1) = Dz(d_i)·Rx(alpha_(i+1))·Dx(a_(i+1))`，即
  `pos = (a_(i+1), 0, d_i)`、`quat = Rx(alpha_(i+1))`；最后一个连杆的 `d_n` 由末端 body 承担；
* 移动关节的常量 `theta` 是绕 z 的固定旋转，并入该 body 的 `quat`（`Rx(alpha)·Rz(theta)`），
  关节变量本身仍是沿 z 的平移；常量 `offset` 直接加到 `qpos` 上。

于是 MuJoCo 里的末端坐标系与库的 `T(0, n)` 逐项一致，交叉验证因此能到机器精度。

**几何**（只影响画面，不影响运动学）：连杆用 capsule / sphere / cylinder 等 **MuJoCo 原生图元**画出来，
`radius = max(8, 5% × 机器人最大尺寸)`；**连杆画橙色、关节画深蓝色**——每个转动关节在它的转轴（body 局部 z
轴过原点）上补一个半径 `1.4 × radius` 的圆柱壳体，比连杆更粗因而凸出成「关节」的样子，否则它会整个埋在连杆
胶囊里、和连杆糊成同一种颜色；当某段偏移同时含竖直分量与水平分量时（例如 SCARA 的立柱 + 大臂）拆成
**立柱 + 大臂**两段画，而不是斜拉一条；移动关节会在父体上补一条 `rail` 圆柱表示导轨，
滑台本身画成**圆滑柱**（滑动轴承）而不是方块，画面里不会出现来路不明的立方体。
文件是**纯文本几 KB**、零网格资产——这是刻意的选择：网上开源的机械臂 3D 模型多为几十 MB 量级的
STL/DAE 网格，对内存与仓库体积都不友好，而这些机型的运动学已经由公开 DH 表（见「参数来源」表）
与外部核验确定，用图元表达不影响任何结论。

**标记与场景**：末端工具坐标系只声明一次——它就是机器人描述里的 `ee` **site**（robospace 的 `T(0, n)`）；
渲染器往这个坐标系上**注入一个黄点 + 红/绿/蓝 x/y/z 三轴坐标系**作为 TCP 标记。**用坐标系而不是小球**是有
原因的：球体旋转对称，任何姿态看上去都一样，无法体现姿态变化；三轴坐标系随手一动就能读出姿态，这正是
「末端姿态变化能被看见」的关键。沿路径再稀疏地摆 **6 个同样的坐标系快照**（每 1/5 行程一个），于是整条
路径上工具姿态如何演变也能一眼读出。所有标记都**刻意做小**：TCP、起点/终点与轨迹都只是参考，不应喧宾夺主。
场景分**两遍**构建：第一遍**只编译机器人**（不含任何标记）来测量扫掠体半径，第二遍才按这个半径**重建**场景
（地面 + 标记），避免标记尺寸反过来影响它自己的测量基准。其余标记尺寸也都是扫掠体半径的固定比例：
TCP 黄点半径 `max(3 mm, 1.5 % × 扫掠体半径)`、三轴臂长 `max(20 mm, 6.5 % × 半径)`、
**绿方块（初始位姿）与红方块（终点）1.5 %、白点（路径拐点）1.0 %、淡蓝带（TCP 轨迹）0.45 %**；
起点/终点用**方块**、TCP 用**坐标系**、拐点用**圆点**、轨迹用**连续带**，四者形状 + 颜色都不同，不会认错。
白点只标直线段的端点，圆弧段不标；淡蓝带是库的 `fk_pose` 轨迹（每机型约 200 段 capsule 连成一条光滑带，
不再是密集小球），并且**关闭了场景阴影**，画面更干净、不会出现轨迹的锯齿状阴影。

### 锁死工具连杆（`qlim = {0, 0}`）在 MJCF 里的写法

`puma560_tool` 的第 7 个关节在库里是**锁死**的（`qlim = {0, 0}`）。注意「锁死」不等于「列为零」：
对姿态任务，转动关节的**角速度列恒为非零**；恒为零的只是**位置行**，而且那是因为它是**最后一个**
连杆（见 `doc/02` 的「末端原点在末关节轴上」定理）——把一个关节锁死在中段并不会让它的列变成 0。**MuJoCo 不接受 `range="0 0"`**（编译报 `range[0] should be smaller than range[1] in joint`），因此渲染器对这类关节生成**极小行程 + `limited="true"`** 的等效写法，并在该关节上方写一条 XML 注释：

```xml
<!-- locked link: qlim={0, 0} (rad) -> MuJoCo needs range[0] < range[1], so a +-1e-9
     band expresses the lock; the joint is always driven to its one constant value and never moves -->
<joint name="j4" type="hinge" axis="0 0 1" range="-1e-09 1e-09" limited="true"/>
```

* MuJoCo 能正常编译（不报错）；
* 渲染时该关节的 `qpos` 始终被驱动为它唯一的常量值（本例为 `0.0`），整个动画中**极差为 0**；
* 即便 `qpos` 取到 `±1e-9`（相当于 `±5.7e-8` 度），对末端位置的影响也只有 `1e-10 mm` 量级，远低于 `1e-6 mm` 的判据，不污染交叉验证。

渲染器会逐机型打印核验结果，例如：

```
    锁死关节 j4: qpos 恒为 0.000000（90 帧极差 0.0e+00），range=[-1e-09, 1e-09] -> MJCF 已编译且该关节全程不动
    锁死关节 j7: qpos 恒为 0.000000（90 帧极差 0.0e+00），range=[-1e-09, 1e-09] -> MJCF 已编译且该关节全程不动
```

## 交叉验证（这是什么、结果如何）

对每个机型、每个采样点：

1. 把 JSON 里的关节值写进 MuJoCo 的 `qpos` 并 `mj_forward`；
2. 读取末端 site 的世界位姿；
3. 与 JSON 里的 `fk_pose`（库 `fk()` 的结果，ZYX 欧拉角，单位与 `unit` 一致）比较，输出
   **最大位置误差（mm）** 与 **最大姿态误差（deg）**。

姿态误差用 Frobenius 度量 `theta = 2·asin(||Ra - Rb||_F / (2√2))`，而不是
`acos((tr-1)/2)`：后者在后两个旋转矩阵几乎相同时会撞上精度地板（约 1e-6 deg），
会让「正确的模型」也显示成不通过。

实测结果（目标：位置 < 1e-6 mm、姿态 < 1e-6 deg，即数值精度量级；采样点为每个机型的全部路点）：

| robot | TCP 路径 (mm) | 最大位置误差 (mm) | 最大姿态误差 (deg) | 结论 |
|---|---|---|---|---|
| ur5 | 6005 | 9.529e-13 | 1.490e-13 | 通过 |
| iiwa7 | 3978 | 1.267e-12 | 1.558e-13 | 通过 |
| iiwa3 | 关节空间 | 7.411e-13 | 9.934e-14 | 通过 |
| puma560 | 1804 | 1.103e-12 | 1.533e-13 | 通过 |
| puma560_tool | 1834 | 8.281e-13 | 3.975e-09 | 通过 |
| scara4 | 3818 | 3.640e-13 | 4.830e-14 | 通过 |
| cartesian3 | 5243 | 6.739e-13 | 3.137e-14 | 通过 |

7/7 全部通过；最差位置误差 **1.267e-12 mm**、最差姿态误差 **3.975e-09 deg**。误差量级就是双精度在
「几百 mm 量级的坐标 + 三角函数链式累积」上的舍入噪声，说明 MJCF 映射与库的 MDH 模型完全等价。

## IK / 轨迹质量

`mj_export` 为每个 IK 机型逐点校验收敛质量。`build/mj_export.json` 里每个机型带 `path`（`kind` / `samples` /
`length_mm` / `bounding_box_mm` / `legs`（逐段 `kind/x/y/z/drx/dry/drz/samples`）/ `via`（各段拐点））、
`ik_residual`（`pos_max_mm` / `ang_max_deg` / `fallback_count`）与 `limit_utilisation`（`max` / `joint`）；
`iiwa3` 是关节空间演示，`target_pose`、`path.legs` 与 `ik_residual` 均为 null：

| robot | 采样点 | 运动类型 | IK 最大位置残差 (mm) | IK 最大姿态残差 (deg) | 回退初值次数 | 限位占用 |
|---|---|---|---|---|---|---|
| ur5 | 397 | 路径跟踪 | 3.350e-10 | 2.642e-11 | 0 | 49 %（J1） |
| iiwa7 | 347 | 路径跟踪 | 1.237e-10 | 2.035e-12 | 0 | 88 %（J6） |
| iiwa3 | 90 | 关节空间（无笛卡尔目标，`target_pose = null`） | — | — | — | — |
| puma560 | 285 | 路径跟踪 | 9.407e-10 | 3.943e-11 | 0 | 88 %（J1） |
| puma560_tool | 285 | 路径跟踪 | 3.824e-13 | 5.712e-08 | 0 | 88 %（J1） |
| scara4 | 469 | 路径跟踪 | 6.478e-10 | —（位置任务） | 0 | 83 %（J3） |
| cartesian3 | 343 | 路径跟踪 | 6.712e-12 | —（位置任务） | 0 | 90 %（J3） |

全部 6 个路径跟踪机型、每型的**全部采样点**都收敛（`tol = 1e-9`），**没有一次用到回退初值**——说明各机型的
路径都留在工作空间中段，且每一段都短到能被数值 IK 跟踪：最紧的限位占用是直角坐标的 J3（90 %），
其次是 iiwa7 的 J6 与 PUMA 560 的 J1（均 88 %）、SCARA 的 Z 轴（83 %），都还没顶到限位。上表的限位占用即
`limit_utilisation` 的 `max` / `joint`。

## 交互模式（`--gui`）

`--gui` 用 `mujoco.viewer.launch_passive()` 打开真实窗口播放：

* **轨迹循环播放**，直到你关闭窗口；鼠标左键旋转 / 右键平移 / 滚轮缩放；
* 关闭窗口后继续下一个机型（7 个机型就是 7 个窗口，想只看一个用 `--robot NAME`）；
* 窗口内显示 `robospace / <robot id>` 标题文字；
* **不生成 GIF/海报**，需要产物请用 `--no-gui`（或去掉 `--gui` 在无显示环境下跑）。

窗口同步频率固定为约 **60 Hz**，与动画的 `--fps` 解耦：若按动画帧率同步，`--fps 5` 这类低帧率
会留下 0.2 s 的同步间隔，WSLg 会把窗口提前回收（实测 `--fps 5` 窗口只能存活数秒，解耦后可稳定
循环播放）。

失败处理：窗口打不开时 `play_gui` 会抛异常，渲染器**回退到离屏渲染**并打印中文提示，
不会中断流程。

## 常见问题

* **`mujoco` 导入失败 / 没有 pip**：`demo/run_demo.py` 会自动切换到 uv 环境（`demo/pyproject.toml`）；
  见上面「依赖与安装」。
* **离屏渲染报 GL 相关错误**：确认 `MUJOCO_GL=glfw`（脚本默认），并检查是否有可用的 GL 驱动。
* **WSL 下看不到画面**：见上面「WSL / 桌面环境：默认打开交互窗口」。速查：
  `echo "$DISPLAY" "$WAYLAND_DISPLAY"` 应有输出（如 `:0 wayland-0`）；有显示时入口脚本会打印
  `渲染（交互窗口）`。若窗口一闪而过，用
  `uv run demo/run_demo.py --no-gui` 生成 GIF/海报，再
  `explorer.exe "$(wslpath -w build/mujoco)"` 在 Windows 侧打开。
* **`--demo` 报「未知的 demo」**：可用 `demo_ur5` `demo_iiwa7` `demo_puma560` `demo_scara` `demo_cartesian`
  （或简写 `ur5` `iiwa7` `puma560` `scara` `cartesian`）。
* **想确认 MJCF 是否正确**：先跑 `uv run demo/run_demo.py --check-robots --no-build`（描述文件与库的模型
  逐字节比对），再看 `build/mujoco/<robot id>.xml`（描述文件 + 场景）；锁死关节上方有一条说明其
  等效写法的 XML 注释。
* **改了机型参数，描述文件怎么办**：`uv run demo/run_demo.py --write-robots` 重新生成；入口脚本在渲染前
  也会自动补齐缺失的描述文件，但**不会**覆盖已存在但内容落后的文件（那是 `--check-robots` 负责报出的）。
* **只想看某个机型 / 某组机型**：`uv run demo/run_demo.py --robot ur5`、`uv run demo/run_demo.py --demo scara`。
* **想看清单**：`uv run demo/run_demo.py --list`。
* **内存吃紧**：`--jobs 2` 降低构建并行度；渲染本身只需几百 MB。
