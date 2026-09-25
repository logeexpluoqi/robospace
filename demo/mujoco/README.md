# robospace × MuJoCo 可视化 demo

把 **robospace 自己算出来的改进 DH（MDH）模型与轨迹** 放进 [MuJoCo](https://mujoco.org/) 里渲染成动画，并用 MuJoCo 的正运动学对库做**交叉验证**。

核心约定：Python 侧**不手写第二份机器人模型**。C++ 程序 `mj_export` 把库里的 MDH 参数表（`RoboChain::links()`）、轨迹（笛卡尔路径经 `ik()` 求解，或关节空间直接生成）、以及对应的 `fk()` 位姿导出成 JSON；Python 侧只根据这份 MDH 参数表生成 MJCF 场景。因此画面里动的永远是「库自己算出来的模型和轨迹」。

`demo/` 下 5 个示例程序演示到的**每一个机型**都能被 MuJoCo 可视化，并且可以按「某个 demo」这个粒度一键演示（`--demo`）。

## 目录

```
demo/mj_export.cpp          C++：导出 9 个机型的 MDH + 轨迹 JSON（目标 mj_export）
demo/mujoco/render_demo.py  Python：MDH -> MJCF、离屏渲染 GIF/PNG、交叉验证
demo/run_mujoco.sh          一键脚本：配置/构建 -> 导出 ->（可选）跑 C++ demo -> 渲染 -> 汇总
demo/mujoco/README.md       本文档
```

## 覆盖的机型（9 个）与「demo ↔ 机型」对照

| robot id | 来源 demo | 说明 | 运动方式 | 任务维数 | 关节数 |
|---|---|---|---|---|---|
| `arm6` | `demo_arm6` | 6R 串联臂（3R 定位 + 3R 手腕） | 笛卡尔路径 + IK | 6 | 6 |
| `arm3_3r` | `demo_arm3` (A) | 3R 位置臂，位置雅可比**秩 2** | **关节空间（无 IK 目标）** | 3 | 3 |
| `arm3_rrp` | `demo_arm3` (B) | RRP / SCARA 式位置机器人 | 笛卡尔路径 + IK | 3 | 3 |
| `arm3_tool` | `demo_arm3` (C2) | 第 3 连杆垂直偏置 `a=300` + **锁死工具连杆** | 笛卡尔路径 + IK | 3 | 4 |
| `gantry3` | `demo_prismatic` (a) | 三轴直角坐标龙门（3 移动关节） | 笛卡尔路径 + IK | 3 | 3 |
| `gantry6` | `demo_prismatic` (b) | 龙门 + 3R 手腕 | 笛卡尔路径 + IK | 6 | 6 |
| `arm7` | `demo_arm7` | 7 自由度冗余 S-R-S 臂 | 笛卡尔路径 + IK | 6 | 7 |
| `puma560` | `demo_stdh` | 标准 DH 表经 `form_sdh()` 转换 | 笛卡尔路径 + IK | 6 | 6 |
| `puma560_tool` | `demo_stdh` [3] | PUMA560 + 工具行（**锁死工具连杆**） | 笛卡尔路径 + IK | 6 | 7 |

每个机型的 MDH 参数表与对应 `demo_*.cpp` 里的 `*Links()` **完全一致**（逐行复刻，没有另造参数）。

「demo ↔ 机型」的机器可读版本在 `build/mj_export.json` 的 `demos` 字段里：

```json
"demos": {
  "demo_arm3":      ["arm3_3r", "arm3_rrp", "arm3_tool"],
  "demo_arm6":      ["arm6"],
  "demo_arm7":      ["arm7"],
  "demo_prismatic": ["gantry3", "gantry6"],
  "demo_stdh":      ["puma560", "puma560_tool"]
}
```

每个机型在 JSON 里还有 `"demo": "demo_arm3"` 字段，以及 `"motion"`（`"ik"` 或 `"joint_space"`）和 `"path"`（路径描述、采样点数）。

### 为什么 `arm3_3r` 是「关节空间演示」

`arm3_3r` 是纯 3R（三个转动关节）位置臂。库的 FK 里，**末端坐标系的原点总是落在最后一个关节的轴线上**（相距 `d_last`），因此最后一个转动关节的**位置雅可比列恒为 0**：

```
p_end - p_(last) = d_last * z_(last)   =>   z_(last) x (p_end - p_(last)) = 0
```

结果是全转动关节的 n 关节臂做位置任务时 `rank(J) <= n - 1`；3R 臂的位置秩只有 **2**，末端点被约束在一个**球面**上（实测：轨迹全程 `|p_end - (0,0,100)| = 300.000000 mm`，`rank(J) = 2`）。

所以对 `arm3_3r` **不能用 3 维位置 IK 去追任意笛卡尔路径**——工作空间只有 2 维，硬解 IK 会大面积失败。本 demo 对它改用**关节空间运动**（`q1` 整周回转 + `q2`/`q3` 周期性摆动），在 JSON 里把它标成 `"motion": "joint_space"` 且 `"ik_residual": null`（明确标注「关节空间演示，无 IK 目标」，而不是伪造一个 IK 残差），日志里以 `[JS]` 前缀打印。它仍然有轨迹，因此**同样参加交叉验证**（比对 MuJoCo FK 与库的 `fk_pose`）。

顺带可以看到一个有意思的现象：`q3` 摆动会改变姿态但**完全不移动末端点位置**（正是秩 2 的直接后果）。

其余 8 个机型都用 `ik()` 逐点求解笛卡尔路径，采样点以上一点解作为下一点初值（continuation），并逐点热启动。

## 依赖与安装

需要 Python 3 + `mujoco`、`numpy`、`pillow`。

一键脚本会按下面的顺序自动找一个可用解释器，一般不需要手动操作：

1. 环境变量 `MUJOCO_PYTHON` 指定的解释器（优先级最高）；
2. 直接用系统 `python3` 试 `import mujoco`；
3. 都没有时，在 `build/mujoco-venv/` 下建虚拟环境，用 [get-pip.py](https://bootstrap.pypa.io/get-pip.py) 引导 pip 后 `pip install mujoco pillow numpy`（**需要联网**）。

> 注意：部分发行版（Debian/Ubuntu）的 `python3 -m venv` 因缺少 `ensurepip` 会直接失败。
> 脚本用 `python3 -m venv --without-pip` 绕过这一步再引导 pip；若连这一步也失败，请
> `sudo apt install python3-venv`，或自行准备环境后用 `MUJOCO_PYTHON` 指定。

### 离线 / 无网络时的替代方案

* 在任意可联网机器上下载 wheel：
  ```bash
  pip download mujoco pillow numpy -d wheels/
  ```
  把 `wheels/` 拷到本机，然后
  ```bash
  MUJOCO_PYTHON=/path/to/python bash demo/run_mujoco.sh
  # 或在目标解释器里离线安装：
  /path/to/python -m pip install --no-index --find-links=wheels/ mujoco pillow numpy
  ```
* 或者直接用任何已经装好 `mujoco` 的解释器：
  ```bash
  MUJOCO_PYTHON=/tmp/mjvenv/bin/python bash demo/run_mujoco.sh
  ```

### 渲染后端

离屏渲染依赖可用的 GL 后端。本仓库的验证环境（无显示器沙箱）**只有 `MUJOCO_GL=glfw` 成功**
（`osmesa` / `egl` 均失败），所以脚本默认使用并导出 `MUJOCO_GL=glfw`，需要时可以从外部覆盖：

```bash
MUJOCO_GL=egl MUJOCO_PYTHON=/path/to/python bash demo/run_mujoco.sh
```

## 一键运行

```bash
bash demo/run_mujoco.sh                                  # 全部 9 个机型，离屏渲染
bash demo/run_mujoco.sh --demo demo_arm3                 # 先跑 ./build/demo_arm3，再渲染它的 3 个机型
bash demo/run_mujoco.sh --demo arm3                      # 同上（简写）
bash demo/run_mujoco.sh --demo prismatic                 # 渲染 gantry3 + gantry6
bash demo/run_mujoco.sh --list                           # 列出所有机型及其所属 demo 后退出
bash demo/run_mujoco.sh --robot arm6 --robot gantry3     # 只渲染指定机型
bash demo/run_mujoco.sh --fps 15 --frames 90 --width 800 --height 600
bash demo/run_mujoco.sh --help                           # 中文用法说明（含 demo↔机型 对照表）
MUJOCO_PYTHON=/tmp/mjvenv/bin/python bash demo/run_mujoco.sh
```

### `--demo` 做了什么

`--demo NAME`（`NAME` 接受 `demo_arm3` 或简写 `arm3`）会：

1. 若 `./build/<demo>` 不存在，先 `cmake --build build --target <demo>`；
2. 运行 `./build/<demo>`，把它的**文本输出原样透传**给用户；
3. 调用 `render_demo.py --demo NAME`，**只渲染该 demo 覆盖的机型**。

这就是「demo 里的例子用 MuJoCo 可视化演示」：一条命令既能复现示例程序的文字输出，又能把该示例演示到的每个机型渲染成动画。它与 `--robot` 互斥（`--demo` 本身就是一组机型）。

脚本还做的事：

1. `build/` 未配置时执行 `cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release`（不新建其它构建目录）；
2. `cmake --build build --target mj_export` 并运行它，导出 `build/mj_export.json`；
3. 解析 Python 解释器（见上）；
4. 调用 `demo/mujoco/render_demo.py`（可用 `--gui` / `--robot NAME` / `--demo NAME` / `--list` 等参数透传）；
5. 清理改名前的旧产物（`gantry` → `gantry3`，见下）；
6. 中文汇总产物路径、IK 残差与交叉验证结果。

脚本使用 `set -euo pipefail`，路径由脚本自身位置推导，不依赖调用者的当前目录。**Python/MuJoCo 相关的问题只会让脚本失败，不会影响 C++ 侧的构建**（`mj_export` 与 Python 之间只通过 JSON 文件通信）。

### 关于 `gantry` → `gantry3` 的改名

早期版本里三轴龙门的 robot id 是 `gantry`；本版本为与 `demo_prismatic.cpp` 里的 `gantry3Links()` / `RoboChain<3,3> gantry3` 命名一致，改成了 **`gantry3`**。`run_mujoco.sh` 在渲染前会清理 `build/mujoco/` 下旧的 `gantry.gif` / `gantry.mp4` / `gantry.xml` / `gantry_poster.png`（如果存在）并打印中文提示，避免与新的 `gantry3.*` 混淆。`build/mujoco/` 下现在只有 9 个新机型的产物。

### render_demo.py 直接调用

```bash
MUJOCO_GL=glfw python demo/mujoco/render_demo.py \
    --model-json build/mj_export.json --out-dir build/mujoco \
    [--robot NAME]... [--demo NAME] [--list] [--frames N] [--fps N] [--gui]
```

| 参数 | 默认 | 说明 |
|---|---|---|
| `--model-json` | `build/mj_export.json` | `mj_export` 生成的 JSON |
| `--out-dir` | `build/mujoco` | 产物目录 |
| `--robot` | 全部 | 可重复；只渲染指定 robot id |
| `--demo` | — | 只渲染某个 demo 覆盖的机型，接受 `demo_arm3` 或 `arm3`；与 `--robot` 互斥 |
| `--list` | 关 | 列出所有机型及其所属 demo 后退出（不需要 MuJoCo） |
| `--frames` | 约 4.8 s 对应帧数 | 动画帧数（轨迹按其线性重采样） |
| `--fps` | 20 | 动画帧率 |
| `--width` / `--height` | 640 / 480 | 渲染分辨率 |
| `--gui` | 关 | 用 `mujoco.viewer` 打开交互窗口播放 |

退出码：**全部（被选中的）机型渲染成功且交叉验证通过才是 `0`**。

## 产物

全部中间与输出文件都在 `build/`（已被 `.gitignore` 忽略，不会提交仓库）：

```
build/mj_export.json               库导出的 MDH 模型 + 轨迹 + fk_pose + demos 分组
build/mujoco/<robot id>.gif        动画（无 ffmpeg 时为主产物）
build/mujoco/<robot id>.mp4        仅在系统存在 ffmpeg 时额外生成
build/mujoco/<robot id>_poster.png 多机位拼图（2×2，一个动画里取 4 帧）
build/mujoco/<robot id>.xml        由 MDH 参数生成的 MJCF 场景，便于排查
```

实测（默认 96 帧、640×480、20 fps ≈ 4.8 s；poster 为 1280×960；像素方差用于确认画面非空白）：

| robot | GIF 帧数 | GIF 大小 | poster 分辨率 | poster 像素方差 |
|---|---|---|---|---|
| arm6 | 96 | 1808 KB | 1280×960 | 615.6 |
| arm3_3r | 96 | 1196 KB | 1280×960 | 414.1 |
| arm3_rrp | 96 | 1414 KB | 1280×960 | 425.7 |
| arm3_tool | 96 | 1837 KB | 1280×960 | 673.1 |
| gantry3 | 96 | 1728 KB | 1280×960 | 491.0 |
| gantry6 | 96 | 1493 KB | 1280×960 | 342.9 |
| arm7 | 96 | 2036 KB | 1280×960 | 754.7 |
| puma560 | 96 | 1954 KB | 1280×960 | 626.6 |
| puma560_tool | 96 | 1991 KB | 1280×960 | 640.9 |

## MDH -> MJCF 的映射

库的连杆变换是 `T(i-1, i) = Rx(alpha)·Dx(a)·Rz(theta)·Dz(d)`（改进 DH / Craig）。映射到 MuJoCo 的方式是：

* **`Rx(alpha_i)·Dx(a_i)` 作为 body 的固定 `pos`/`quat`（前置）**；
* 随后在该 body 内放一个绕**本地 z 轴**的关节：转动 → `hinge`，移动 → `slide`（`range` 取自 `qlim`）；
* 连杆末尾的 `Dz(d_i)` 由**下一个 body 的 `pos`** 承担：`Q_(i+1) = Dz(d_i)·Rx(alpha_(i+1))·Dx(a_(i+1))`，即
  `pos = (a_(i+1), 0, d_i)`、`quat = Rx(alpha_(i+1))`；最后一个连杆的 `d_n` 由末端 body 承担；
* 移动关节的常量 `theta` 是绕 z 的固定旋转，并入该 body 的 `quat`（`Rx(alpha)·Rz(theta)`），
  关节变量本身仍是沿 z 的平移；常量 `offset` 直接加到 `qpos` 上。

于是 MuJoCo 里的末端坐标系与库的 `T(0, n)` 逐项一致，交叉验证因此能到机器精度。

### 锁死工具连杆（`qlim = {0, 0}`）在 MJCF 里的写法

`arm3_tool` 的第 4 个关节、`puma560_tool` 的第 7 个关节在库里是**锁死**的（`qlim = {0, 0}`，其雅可比列恒为 0）。**MuJoCo 不接受 `range="0 0"`**（编译报 `range[0] should be smaller than range[1] in joint`），因此渲染器对这类关节生成**极小行程 + `limited="true"`** 的等效写法，并在该关节上方写一条 XML 注释：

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

实测结果（目标：位置 < 1e-6 mm、姿态 < 1e-6 deg，即数值精度量级；每机型 90 个采样点）：

| robot | 最大位置误差 (mm) | 最大姿态误差 (deg) | 结论 |
|---|---|---|---|
| arm6 | 8.354e-13 | 1.615e-13 | 通过 |
| arm3_3r | 4.266e-13 | 9.884e-14 | 通过 |
| arm3_rrp | 1.531e-13 | 3.626e-14 | 通过 |
| arm3_tool | 2.829e-13 | 1.020e-13 | 通过 |
| gantry3 | 1.608e-13 | 3.137e-14 | 通过 |
| gantry6 | 4.451e-13 | 1.496e-13 | 通过 |
| arm7 | 7.552e-13 | 1.513e-13 | 通过 |
| puma560 | 5.310e-13 | 1.552e-13 | 通过 |
| puma560_tool | 5.853e-13 | 3.975e-09 | 通过 |

9/9 全部通过；最差位置误差 **8.354e-13 mm**、最差姿态误差 **3.975e-09 deg**。误差量级就是双精度在「几百 mm 量级的坐标 + 三角函数链式累积」上的舍入噪声，说明 MJCF 映射与库的 MDH 模型完全等价。

## IK / 轨迹质量

`mj_export` 为每个 IK 机型逐点校验收敛质量（见 `build/mj_export.json` 的 `ik_residual`；`arm3_3r` 是关节空间演示，没有 IK 目标）：

| robot | 采样点 | IK 最大位置残差 (mm) | IK 最大姿态残差 (deg) | 回退初值次数 |
|---|---|---|---|---|
| arm6 | 90 | 8.711e-10 | 6.393e-11 | 0 |
| arm3_3r | 90 | —（关节空间，无 IK 目标，`ik_residual = null`） | — | — |
| arm3_rrp | 90 | 9.184e-10 | —（位置任务） | 0 |
| arm3_tool | 90 | 1.180e-10 | —（位置任务） | 0 |
| gantry3 | 90 | 3.063e-12 | —（位置任务） | 0 |
| gantry6 | 90 | 5.118e-10 | 1.190e-09 | 0 |
| arm7 | 90 | 9.966e-10 | 9.109e-11 | 0 |
| puma560 | 90 | 9.962e-10 | 5.748e-09 | 0 |
| puma560_tool | 90 | 2.011e-13 | 5.721e-08 | 0 |

全部 8 个 IK 机型、每型 90 点都收敛（`tol = 1e-9`），**没有一次用到回退初值**——说明标称构型与路径尺寸都选在工作空间中部、离边界有裕度（例如 `arm3_tool` 的末端到 `(0,0,100)` 的距离 `r = sqrt(1e5 + 6e4·cos q3)` 在 200~400 mm 之间，标称构型取 `r ≈ 300 mm`，即壳厚中部的 100 mm 裕度处，再叠加 70 mm 的圆周运动也不会碰到边界）。

## 交互模式的限制

`--gui` 用 `mujoco.viewer.launch_passive()` 打开一个真实窗口实时播放。它需要**可用的显示环境**：

* 在有显示器/桌面的机器上可以正常使用；
* 在无显示器的沙箱 / 容器 / CI 里可能无法打开窗口，甚至退出时崩溃（segfault / core dump）。

因此**默认走离屏渲染**，`--gui` 是可选开关。`--gui` 播放失败时脚本会打印中文提示并**自动回退到离屏渲染**，不会中断整个流程。`--gui` 模式下不生成 GIF/PNG（只做交互播放），需要产物就用默认模式。

## 常见问题

* **`mujoco` 导入失败 / 没有 pip**：见上面「依赖与安装」，或用 `MUJOCO_PYTHON` 指定解释器。
* **离线渲染报 GL 相关错误**：确认 `MUJOCO_GL=glfw`（脚本默认），并检查是否有可用的 GL 驱动。
* **`--demo` 报「未知的 demo」**：可用 `demo_arm3` `demo_arm6` `demo_arm7` `demo_prismatic` `demo_stdh`
  （或简写 `arm3` `arm6` `arm7` `prismatic` `stdh`）。
* **想确认 MJCF 是否正确**：看 `build/mujoco/<robot id>.xml`，它是完全由 JSON 里的 MDH 参数生成的；
  锁死关节上方有一条说明其等效写法的 XML 注释。
* **只想看某个机型 / 某组机型**：`bash demo/run_mujoco.sh --robot arm6`、`bash demo/run_mujoco.sh --demo arm3`。
* **想看清单**：`bash demo/run_mujoco.sh --list`。
