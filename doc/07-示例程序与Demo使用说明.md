# 07 示例程序与 Demo 使用说明

> **一句话定位**：本文是 robospace 的**完整使用手册**——从构建第一条命令开始，
> 到把自有机器人接进库里、写自己的示例与测试、跑出覆盖率报告，全部走一遍，
> 并附上**真实运行输出**、自检清单与 FAQ。

## 本文覆盖

- 构建与运行（三种构建配置、可执行文件清单、**本仓库已配置好的 `build`**）；
- 五个示例程序的**逐段详解 + 真实运行输出 + 修改练习**；
- **MuJoCo 可视化 demo** 的原理、依赖、一键运行与产物查看；
- **接入自有机器人的完整可编译走查 + 自检清单**；
- 新增示例 / 新增测试 / 覆盖率流程；
- **FAQ**（现象 → 原因 → 解决）、**API 速查表**、**术语表**、交叉引用。

---

## 1. 构建与运行

### 1.1 三种构建配置（共用单一 `build/` 目录）

本项目**只使用一个构建目录 `build/`**：单元测试默认开启，下面三种用法通过在同一目录
重新给出 CMake 选项切换（切换后会重编受影响的目标，无需、也不建议新建目录）。


```mermaid
flowchart TD
    START["拿到源码"] --> CFG{"要做什么？"}
    CFG -->|"日常开发：库 + 测试 + demo + 示例"| A["cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release<br/>cmake --build build"]
    CFG -->|"只要库与测试"| B["cmake -S . -B build -DROBOSPACE_BUILD_DEMO=OFF<br/>cmake --build build"]
    CFG -->|"要覆盖率报告"| C["cmake -S . -B build -DROBOSPACE_ENABLE_COVERAGE=ON<br/>cmake --build build<br/>cmake --build build --target cov-report"]
    A --> RUN["运行可执行文件 / ctest"]
    B --> RUN
    C --> RUN
    RUN --> APPS["demo_arm6 / demo_arm3 / demo_prismatic / demo_arm7 / demo_stdh<br/>mj_export（可选，导出 MuJoCo 数据）<br/>test/robospace_tests（GoogleTest）"]
```

**CMake 选项一览**

| 选项 | 默认 | 说明 |
| --- | --- | --- |
| `ROBOSPACE_BUILD_DEMO` | `ON` | 是否构建 `demo/` 下的独立示例程序（5 个示例 + 可选的 `mj_export`） |
| `ROBOSPACE_BUILD_TESTS` | `ON` | 是否构建单元测试 |
| `ROBOSPACE_ENABLE_COVERAGE` | `OFF` | 是否开启 `--coverage` 插桩并启用 `cov-report` 目标 |
| `ROBOSPACE_GTEST_FETCH` | `ON` | 系统未安装 GoogleTest 时是否自动下载 |
| `ROBOSPACE_GTEST_URL` | 官方 v1.15.2 压缩包 | 可换用内网镜像地址 |
| `FETCHCONTENT_SOURCE_DIR_GOOGLETEST` | — | 离线构建时指向已下载的 googletest 源码目录 |

### 1.2 可执行文件清单

| 可执行文件 | 说明 | 任务维数 |
| --- | --- | --- |
| `<build>/demo_arm6` | 6 转动关节机械臂 | 6（位姿任务） |
| `<build>/demo_arm3` | 3R / RRP / 工具连杆三种位置机型对比 | 3（位置任务） |
| `<build>/demo_prismatic` | 直角坐标龙门 + 龙门 3R 手腕 | 3 与 6 |
| `<build>/demo_arm7` | 7 自由度冗余臂（S-R-S） | 6 |
| `<build>/demo_stdh` | 标准 DH → 改进 DH 转换（PUMA560） | 6 |
| `<build>/mj_export` | 导出各机型 MDH 表 + IK 轨迹 + FK 位姿为 JSON，供 MuJoCo 可视化使用（源码存在时才构建） | — |
| `<build>/test/robospace_tests` | GoogleTest 单元测试 | — |

> MuJoCo 可视化的产物（`build/mujoco/<robot>.gif`、`<robot>_poster.png`）不是可执行文件，
> 由 `demo/run_mujoco.sh` 生成后写入 `build/mujoco/`，见 §3。

### 1.3 本仓库已配置好的构建目录

本仓库的 `build/` 已是配置好的默认构建（Ninja + Release + GoogleTest 源码已缓存到
`build/_deps`，**不要新建目录**，否则会重新联网下载 GoogleTest）。两种常用配置都在同一目录：

| 配置 | 配置命令（在仓库根执行） | 用途 |
| --- | --- | --- |
| 默认 | `cmake -S . -B build` | 日常测试、运行示例（测试默认开启） |
| 覆盖率 | `cmake -S . -B build -DROBOSPACE_ENABLE_COVERAGE=ON` | `--coverage -O0 -g` 插桩与 `cov-report` |

切回默认配置：`cmake -S . -B build -DROBOSPACE_ENABLE_COVERAGE=OFF` 后重新构建。

```bash
cmake --build build                      # 增量构建
./build/demo_arm6                        # 运行示例
./build/demo_stdh                        # 标准 DH 转换示例
./build/mj_export                        # 导出 MuJoCo 数据（源码存在时才有）
./build/test/robospace_tests             # 全部单元测试
ctest --test-dir build --output-on-failure
```

若需重新配置 `build`（复用已下载的 GoogleTest 源码）：

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release \
      -DFETCHCONTENT_SOURCE_DIR_GOOGLETEST="$PWD/build/_deps/googletest-src"
```

### 1.4 在其它工程里使用本库

```cmake
add_subdirectory(<path-to-robospace>)   # 或把 robospace/ 目录拷进工程
target_link_libraries(my_app PRIVATE robospace)
```

```cpp
#include "robospace/robokinematic.hpp"   // 建模 + 运动学（推荐入口）
// 或 #include "robospace/robospace.h" 一次性包含全部模块（聚合，不实现功能）
```

库是 **INTERFACE（头文件）库**，无编译产物；唯一依赖是 Eigen（仓库内 `3rd/Eigen` 已内置）。

---

## 2. 五个示例程序

五个示例共享同一骨架，只有「机型参数」和「任务维数」不同：

```mermaid
flowchart LR
    S1["① 构造模型<br/>RoboChain + RoboLink 参数表"] --> S2["② 打印 MDH 参数表"]
    S2 --> S3["③ FK：位姿 + 齐次变换矩阵"]
    S3 --> S4["④ 雅可比 + rank"]
    S4 --> S5["⑤ IK 往返：以 FK 位姿为目标，打印误差"]
    S5 --> S6["⑥ 异常分支：不可达目标 -> runtime_error"]
    S6 --> S7["⑦ 打印结论"]
```

> 示例只依赖头文件库（`#include "robospace/robokinematic.hpp"`），
> 不依赖 GoogleTest，每个文件都是自包含的 `main()`。
> 源码见 `demo/demo_arm6.cpp`、`demo/demo_arm3.cpp`、`demo/demo_prismatic.cpp`、
> `demo/demo_arm7.cpp`、`demo/demo_stdh.cpp`。

### 2.1 `demo_arm6` —— 6R 机械臂（位姿任务）

**机型含义**：经典 6 自由度工业机械臂拓扑，前 3 个转动关节构成定位臂，
后 3 个转动关节构成（近似）球手腕；一般位形下 6×6 雅可比满秩。

**MDH 参数表**（`T(i-1,i) = Rx(alpha)·Dx(a)·Rz(theta)·Dz(d)`；转动关节
`theta = q + theta_const + offset`，`d = d_const`；长度 mm、角度 deg）

| $i$ | alpha(deg) | a(mm) | d(mm) | theta(deg) | 关节 |
| ---: | ---: | ---: | ---: | ---: | --- |
| 1 | 0 | 0 | 100 | 0 | 转动 q1 |
| 2 | 90 | 0 | 0 | 0 | 转动 q2 |
| 3 | -90 | 0 | 300 | 0 | 转动 q3 |
| 4 | 90 | 0 | 0 | 0 | 转动 q4 |
| 5 | -90 | 0 | 250 | 0 | 转动 q5 |
| 6 | 90 | 0 | 0 | 0 | 转动 q6 |

**真实运行输出**（`./build/demo_arm6`）：

```
================ 6R 机械臂 (demo_arm6) ================
任务空间维数 6 [x, y, z, rx, ry, rz]，关节数 6，角度单位 deg，长度单位 mm

[1] 改进 DH (MDH) 参数表: T(i-1,i) = Rx(alpha)*Dx(a)*Rz(theta)*Dz(d)
   i  name  alpha(deg)     a(mm)     d(mm)  theta(deg)      offset                qlim        type
   1    L1         0.0       0.0     100.0         0.0         0.0    -360.0     360.0    REVOLUTE
   2    L2        90.0       0.0       0.0         0.0         0.0    -360.0     360.0    REVOLUTE
   3    L3       -90.0       0.0     300.0         0.0         0.0    -360.0     360.0    REVOLUTE
   4    L4        90.0       0.0       0.0         0.0         0.0    -360.0     360.0    REVOLUTE
   5    L5       -90.0       0.0     250.0         0.0         0.0    -360.0     360.0    REVOLUTE
   6    L6        90.0       0.0       0.0         0.0         0.0    -360.0     360.0    REVOLUTE

[2] 正运动学 FK
  关节角 q(deg)   :      20.000     -30.000      40.000     -20.000      50.000      30.000
  末端位姿 pose   :     285.838     162.525     530.507     136.243     -10.916      96.399
  末端变换矩阵 T(0,6):
 -0.109   0.732   0.672 285.838
  0.976  -0.050   0.213 162.525
  0.189   0.679  -0.709 530.507
  0.000   0.000   0.000   1.000

[3] 几何雅可比 J (6x6)，转动关节列为「每弧度」
-162.53 -404.54  -67.13  -54.63    0.00    0.00
 285.84 -147.24   45.27 -180.58   -0.00   -0.00
   0.00  324.19   27.48  164.03    0.00    0.00
   0.00    0.34    0.47    0.79    0.58    0.67
   0.00   -0.94    0.17   -0.53    0.44    0.21
   1.00    0.00    0.87   -0.32    0.68   -0.71
  rank(J) = 6  (一般位形下满秩 6，末端可实现 6 维任意微小运动)

[4] 逆运动学 IK 往返：以上面 FK 的位姿为目标
  初值 q0(deg)    :       0.000       0.000       0.000       0.000       0.000       0.000
  IK 解 q(deg)    :      20.000     -30.000      40.000     -20.000      50.000      30.000
  位置误差 = 3.061e-13 mm，姿态误差 = 5.329e-15 deg

[5] 异常分支：给出一个远超工作空间的不可达目标
  目标 pose       :    3000.000    3000.000    3000.000       0.000       0.000       0.000
  已捕获 std::runtime_error: Inverse kinematics failed to converge, error norm: 4589.565596
  说明：IK 为局部数值解法，不可达 / 被限位阻挡时抛出运行时异常

================ demo_arm6 结束 ================
```

**要点解读**

| 观察 | 解释 |
| --- | --- |
| `rank(J) = 6` | 一般位形满秩，末端可实现 6 维任意微小运动 |
| 雅可比第 4~6 列（手腕）的 $J_v$ 部分较小 | 手腕离末端近，力臂短 |
| 第 6 列 $J_v = (0,0,0)$ 的前两行为 0、后一行 0 | **末端原点在末轴上**，末关节不改变位置（`doc/02` §7） |
| IK 从零初值精确回到原关节角 | 该位形远离奇异，6R 解唯一分支内可收敛 |
| 不可达目标残差 `4589.57` | 目标 $3000$ mm 远超工作空间（可达半径约 700 mm） |

**修改练习**

1. 把 $q$ 改成 $[0,0,0,0,0,0]$ 再跑，观察 `rank(J)` 是否仍为 6（提示：过零点可能奇异，见 `doc/03` §6.1）；
2. 把 `qlim` 全部改为 `{-90, 90}`，再用一个需要 $180°$ 的目标做 IK，观察异常与残差；
3. 把 `RoboChain<6, 6, ...>` 改成 `RoboChain<3, 6, ...>`（位置任务），
   观察雅可比变成 3×6、IK 只约束位置（姿态不再匹配）；
4. 给 `L6` 加 `theta = 90°` 常量偏置，观察 FK 位姿如何整体改变（等价于给 q6 加 90°）。

### 2.2 `demo_arm3` —— 3 自由度位置任务（3R / RRP / 工具连杆）

本示例在同一程序里对比三种建模方式，用来讲清 MDH 约定下
「**末端原点总落在最后一个关节的轴线上**」这一性质（完整推导见 `doc/02` §7）：

| 子示例 | 机型 | 关节 | 实测 `rank(J)` |
| --- | --- | --- | ---: |
| (A) | 3R 位置控制臂 | 3 转动 | **2**（退化，第 3 列恒为 0） |
| (B) | RRP（SCARA 式）位置机器人 | 2 转动 + 1 移动 | **3** |
| (C-1) | (A) + 锁死工具连杆 `RoboChain<3,4>` | 3 转动 + 锁死工具 | **2**（工具连杆无法增加自由度） |
| (C-2) | 修正第 3 连杆为 `a=300` + 锁死工具连杆 | 3 转动 + 锁死工具 | **3** |

#### (A) 3R 位置控制臂

| $i$ | alpha(deg) | a(mm) | d(mm) | theta(deg) | 关节 |
| ---: | ---: | ---: | ---: | ---: | --- |
| 1 | 0 | 0 | 100 | 0 | 转动 q1 |
| 2 | 90 | 0 | 0 | 0 | 转动 q2 |
| 3 | -90 | 0 | 300 | 0 | 转动 q3 |

**真实运行输出（节选）**：

```
=================== (A) 3R 位置控制臂 ===================
任务空间维数 3 [x, y, z]，关节数 3，角度单位 deg，长度单位 mm
FK 始终返回完整 6 维位姿，但本机型的 jacob/ik 只约束位置
[A-2] 正运动学 FK
  关节角 q(deg)   :      20.000     -30.000      40.000
  末端位姿 pose   :     140.954      51.303     359.808      20.361      22.521      64.095
  末端位置 [x,y,z] : 140.954  51.303 359.808 mm
  仅把 q3 改为 -110 度后的位置: 140.954  51.303 359.808 mm （与上面完全相同）

[A-3] 位置雅可比 J (3x3)，转动关节列为「每弧度」
 -51.30 -244.14   -0.00
 140.95  -88.86    0.00
   0.00  150.00    0.00
  rank(J) = 2  (第 3 列恒为 0)
  说明：末端原点落在最后一个关节的轴线上，故该关节位置列恒为 0；
        三个转动关节的位置秩最多为 3-1 = 2，末端只能在一个曲面上定位

[A-4] 位置 IK 往返：以 FK 的位置 [x,y,z] 为目标
  目标位置(mm)    :     140.954      51.303     359.808
  IK 解 q(deg)    :      20.000     -30.000      -0.000
  位置误差 = 4.972e-11 mm
  注意 q3 保持初值 0：其雅可比列为零，迭代中不会被更新
```

**三个可验证的结论**：

1. **把 $q_3$ 从 $40°$ 改成 $-110°$，末端位置完全不变**（仍是 `140.954, 51.303, 359.808`）；
2. **第 3 列恒为 0**，因此 `rank(J) = 2`；
3. **IK 解中 $q_3$ 保持初值 0**——它的雅可比列为零，迭代不会更新它（这也是「解不唯一」的体现）。

#### (B) RRP（SCARA 式）位置机器人

| $i$ | alpha(deg) | a(mm) | d(mm) | theta(deg) | qlim | 关节 |
| ---: | ---: | ---: | ---: | ---: | --- | --- |
| 1 | 0 | 0 | 100 | 0 | ±180° | 转动 q1 |
| 2 | 0 | 300 | 0 | 0 | ±180° | 转动 q2 |
| 3 | 0 | 250 | 0 | 0 | 0..500 mm | 移动 q3 |

$$
p_{\text{end}} = \big(300\cos q_1 + 250\cos(q_1+q_2),\ 300\sin q_1 + 250\sin(q_1+q_2),\ 100 + q_3\big)
$$

**真实运行输出（节选）**：

```
================ (B) RRP（SCARA 式）位置机器人 ================
[B-2] 正运动学 FK
  关节值 q        :      30.000     -45.000     120.000
  末端位姿 pose   :     501.289      85.295     220.000      -0.000      -0.000     -15.000
[B-3] 位置雅可比 J (3x3)
-85.30  64.70   0.00
501.29 241.48   0.00
  0.00  -0.00   1.00
  移动关节(第 3 列)     :       0.000       0.000       1.000
  移动关节轴线为单位列向量 (0, 0, 1)，即世界 z 轴：
  q3 每增加 1 mm，末端沿世界 z 正向平移 1 mm（供参考：q3 由 120 起）
  rank(J) = 3  (一般位形满秩 3；q2 = 0 手臂伸直时为奇异位形)

[B-4] 位置 IK 往返：以 FK 的位置 [x,y,z] 为目标
  目标位置(mm)    :     501.289      85.295     220.000
  初值 q0         :       0.000       0.000       0.000
  IK 解 q         :     -10.687      45.000     120.000
  位置误差 = 2.871e-11 mm
```

**要点**：移动关节的雅可比列是**单位列向量** $(0,0,1)$（世界 $z$ 轴），
即「每 mm 关节位移对应末端 1 mm 位移」；一般位形满秩 3；
其行列式有闭式 $\det J = L_1L_2\sin q_2$（$L_1 = 300$、$L_2 = 250$，见 `doc/03` §6.2）。

#### (C) 工具连杆建模（`qlim = {0,0}` 锁死）

工具点需要偏离最后一个关节的轴线（如夹爪长度）时，追加一个「工具连杆」，
并用 `qlim = {0, 0}` 把它的关节锁死。**锁死的刚性连杆不会增加自由度**，
它只是把工具点挪到别处。

**真实运行输出（节选）**：

```
[C-1] 在 (A) 的 3R 臂上追加工具连杆：RoboChain<3, 4>
  工具 T = (alpha 0, a 0, d 100)：偏置沿关节 3 的轴线
    第 3 列        :       0.000      -0.000       0.000
    rank(J) = 2   （工具点仍在该轴线上，第 3 列恒为 0）
  工具 T = (alpha 0, a 100, d 0)：偏置垂直于关节 3 的轴线
    第 3 列        :     -78.510      52.945      32.139
    |第 3 列| = 100.000 mm/rad（a = 100，列已非零）
    rank(J) = 2   （工具点始终落在半径 316.2278 mm 的球面上，仍秩 2）
      q3 =    0.0 度 -> |p_end - (0,0,100)| = 316.2278 mm
      q3 =   55.0 度 -> |p_end - (0,0,100)| = 316.2278 mm
      q3 =  110.0 度 -> |p_end - (0,0,100)| = 316.2278 mm
      q3 =  170.0 度 -> |p_end - (0,0,100)| = 316.2278 mm
[C-2] 修正链路：把第 3 连杆的 d = 300 改为 a = 300（沿轴线偏置 -> 垂距），
      再追加锁死工具连杆 (a = 100)：RoboChain<3, 4>
    第 3 列（有效关节）:     -71.907      64.365      26.200
    第 4 列（锁死关节）:       0.000       0.000       0.000
    rank(J) = 3   （一般位形满秩 3；锁死的第 4 列恒为 0）
    工具点位置(mm)    :     187.823     173.268    -201.798
    IK 解 q          :      35.000     -50.000      20.000       0.000
    位置误差 = 1.531e-13 mm
    锁死关节 q4 保持 0（限位为 [0, 0]，其雅可比列也为零）
```

| 链路 | 工具连杆偏置 | 第 3 列 | rank | IK 误差 |
| --- | --- | --- | ---: | ---: |
| (A) 3R：`L3: a=0, d=300` | `a=0, d=100`（沿轴） | $(0,0,0)$ | **2** | — |
| (A) 3R：`L3: a=0, d=300` | `a=100, d=0`（垂直） | $\lVert\cdot\rVert = 100$ mm/rad | **2** | — |
| 修正 3R：`L3: a=300, d=0` | `a=100, d=0` | $(-71.907, 64.365, 26.200)$ | **3** | $1.531\times10^{-13}$ mm |

**结论**：**垂直偏置 $a$ 让工具点离开末轴，沿轴线的 $d$ 偏置不改变该关节对位置的作用**；
但要让 `rank` 真正提升到 3，**链路本身必须非退化**（把第 3 连杆的 `d=300` 改成 `a=300`）。

#### (D) 异常分支

```
[D] 异常分支：给出一个不可达的位置目标（以 (B) 的 RRP 臂为例）
  目标位置(mm)    :    2000.000    2000.000    2000.000
  已捕获 std::runtime_error: Inverse kinematics failed to converge, error norm: 2678.071499
```

**修改练习**：把 (C-2) 的工具连杆 `qlim` 从 `{0,0}` 改为 `{-90,90}`（解锁），
观察 `rank(J)` 与 IK 解的变化；再想想为什么此时「末关节位置列」又变成 0（提示：它仍是**最后一个**
转动关节，只是现在工具点在它前面一个连杆上）。

### 2.3 `demo_prismatic` —— 含移动关节的两种机型

#### (a) 3 轴直角坐标龙门（位置任务，3 移动关节）

移动关节的关节变量是 $d$（mm），其关节轴即自身坐标系 $\{i\}$ 的 $z$ 轴；
利用前一连杆的常量 `theta` 把该 $z$ 轴偏航到新方向，即可让三个移动轴两两正交。

| $i$ | alpha(deg) | a(mm) | d(mm) | theta(deg) | 轴线 | 关节 |
| ---: | ---: | ---: | ---: | ---: | --- | --- |
| 1 | 0 | 0 | 0 | 0 | 世界 $z$ | 移动 q1 |
| 2 | -90 | 0 | 0 | 90 | 世界 $y$ | 移动 q2 |
| 3 | 90 | 0 | 0 | 0 | 世界 $x$ | 移动 q3 |

**真实运行输出（节选）**：

```
============ (a) 3 轴直角坐标龙门 (demo_prismatic) ============
任务空间维数 3 [x, y, z]，关节数 3（全部为移动关节），长度单位 mm
[a-3] 位置雅可比 J (3x3)：移动关节列为「每 mm」，即世界系下的关节轴方向
0.00 0.00 1.00
0.00 1.00 0.00
1.00 0.00 0.00
  rank(J) = 3  (三轴互相正交 -> 任意位形满秩 3)
[a-4] 位置 IK 往返：以 FK 的位置 [x,y,z] 为目标
  目标位置(mm)    :     150.000    -200.000     100.000
  IK 解 q(mm)     :     100.000    -200.000     150.000
  位置误差 = 0.000e+00 mm
[a-5] 异常分支：不可达目标
  已捕获 std::runtime_error: Inverse kinematics failed to converge, error norm: 2598.076211
```

**数值结论**：$J = [z, y, x]$（单位阵的带符号置换），`rank(J) = 3`（**任意位形**），
位置 IK **精确收敛**（误差 $0$）。

#### (b) 龙门 + 3R 手腕（6 自由度，位姿任务）

| $i$ | alpha(deg) | a(mm) | d(mm) | theta(deg) | 关节 |
| ---: | ---: | ---: | ---: | ---: | --- |
| 1 | 0 | 0 | 0 | 0 | 移动 q1（世界 $z$） |
| 2 | -90 | 0 | 0 | 90 | 移动 q2（世界 $y$） |
| 3 | 90 | 0 | 0 | 0 | 移动 q3（世界 $x$） |
| 4 | -90 | 0 | 100 | 0 | 转动 q4 |
| 5 | 90 | 0 | 0 | 0 | 转动 q5 |
| 6 | -90 | 0 | 150 | 0 | 转动 q6 |

**真实运行输出（节选）**：

```
============ (b) 龙门 + 3R 手腕（6 自由度）============
[b-3] 雅可比与秩
  一般位形 rank(J) = 6  (满秩 6，可独立调位置与姿态)
  q4 = q5 = 0 时 rank(J) = 5  (手腕三轴共面 -> 手腕奇异，丢失 1 个自由度)
[b-4] 位姿 IK 往返：以 FK 的完整位姿为目标
  IK 解 q         :     100.000    -200.000     150.000      20.000     -30.000      40.000
  位置误差 = 1.698e-11 mm，姿态误差 = 9.038e-12 deg
```

**数值结论**：一般位形满秩 6；特定位形 $q_4 = q_5 = 0$ 时手腕三轴共面，
`rank(J) = 5`（手腕奇异）。

### 2.4 `demo_arm7` —— 7 自由度冗余机械臂（S-R-S）

**机型含义**：S-R-S（球肩–转动肘–球腕）冗余臂，`LINK_NUM = 7 > TASK_DIM = 6`，冗余度 1。
一般位形下 `rank(J) = 6`，零空间维数 $7 - 6 = 1$，同一末端位姿可由无穷多组关节角实现。

| $i$ | alpha(deg) | a(mm) | d(mm) | theta(deg) | 关节 |
| ---: | ---: | ---: | ---: | ---: | --- |
| 1 | 0 | 0 | 150 | 0 | 转动 q1 |
| 2 | 90 | 0 | 0 | 0 | 转动 q2 |
| 3 | -90 | 0 | 400 | 0 | 转动 q3 |
| 4 | 90 | 0 | 0 | 0 | 转动 q4 |
| 5 | -90 | 0 | 100 | 0 | 转动 q5 |
| 6 | 90 | 0 | 0 | 0 | 转动 q6 |
| 7 | -90 | 0 | 100 | 0 | 转动 q7 |

**关于 $d_5$ 的调整**：最初建议的 $d_5 = 0$ 会使 $q_5$/$q_7$ 手腕轴线共面，
一般位形下 `rank(J) = 5`，无法跟踪 6 维位姿。把 $d_5$ 改为 `100` 后
（对 400 组随机位形取最小秩校验，结果为 6）恢复满秩，同时保持 S-R-S 构型不变。
注意 $q_1 \dots q_7$ 全为 0 的位形是手臂完全伸直的边界奇异位形（`rank = 3`），
属正常现象，本示例的秩演示使用一般位形。

**真实运行输出**：

```
============ 7 自由度冗余机械臂 (demo_arm7) ============
任务空间维数 6，关节数 7（S-R-S 构型），角度单位 deg，长度单位 mm
冗余度 = LINK_NUM - TASK_DIM = 1

[2] 正运动学与雅可比秩
  关节角 q(deg)   :      20.000     -30.000      40.000     -20.000      50.000      30.000      10.000
  末端位姿 pose   :     319.129     107.927     632.599      44.423     -18.038     103.655
  rank(J) = 6，零空间维数 = LINK_NUM - rank(J) = 1
  -> 冗余：同一末端位姿可由无穷多组关节角实现

[3] 冗余性：以同一末端位姿为目标，用两个不同初值求解 IK
  目标 pose       :     319.129     107.927     632.599      44.423     -18.038     103.655
  初值 A(deg)     :       0.000       0.000       0.000       0.000       0.000       0.000       0.000
  初值 B(deg)     :      40.000      20.000     -30.000      25.000     -20.000     -40.000      15.000
  解 A(deg)       :      23.022     -29.254      13.071     -20.000      66.575      24.303      17.700
  解 B(deg)       :      31.752     -33.773      77.604      20.000    -106.659     -12.507     114.226
  解 A 位置误差 = 1.739e-12 mm，姿态误差 = 2.161e-14 deg
  解 B 位置误差 = 1.146e-13 mm，姿态误差 = 2.010e-14 deg
  两组关节解之差 ‖q_A - q_B‖ = 2.157e+02 deg  (对应同一末端位姿)

[4] 异常分支：给出一个不可达目标
  目标 pose       :    5000.000    5000.000    5000.000       0.000       0.000       0.000
  已捕获 std::runtime_error: Inverse kinematics failed to converge, error norm: 8093.660917
  说明：冗余只能改变零空间内的关节角，无法弥补工作空间不足
```

**要点**：两组解的末端位姿误差都在 $10^{-13}$ 量级，但关节解相差 $215.7°$——
这是冗余性的直观展示；注意解 A 与解 B 的 $q_4$ 分别收敛到 $-20°$ 与 $+20°$
（两者在零空间内等价），而**零空间内的具体解取决于初值**。

**修改练习**

1. 把初值 B 改为解 A 的邻域（如 `解 A + 1°`），观察迭代次数是否大幅下降（提示：连续轨迹用上一周期解作初值）；
2. 把 `d5` 改回 `0`，在 400 组随机位形上统计最小 `rank`，验证是否退化为 5；
3. 把目标改到零位形附近的伸直边界，观察 `rank` 与收敛行为（提示：近奇异仍可能收敛，
   单元测试用 `max_iter = 6000` 锁定该行为）。

### 2.5 `demo_stdh` —— 标准 DH → 改进 DH 转换（PUMA560）

**机型含义**：很多厂商手册（PUMA560 / UR5 等）只给出**标准 DH**
（$T = R_z(\theta)D_z(d)D_x(a)R_x(\alpha)$，四参数同一行）参数表。本示例用
`form_sdh()` 把它转成本库的改进 DH 链，并演示转换公式 $T_{sdh}(q) = B\cdot T_{mdh}(q)\cdot E$
中**末端补偿 $E$ 不可省略**（完整推导见 `doc/08`）。

**标准 DH 参数表**（PUMA560，长度 mm、角度 deg）：

| $i$ | theta(deg) | d(mm) | a(mm) | alpha(deg) | 关节 |
| ---: | ---: | ---: | ---: | ---: | --- |
| 1 | 0 | 0 | 0 | 90 | 转动 q1 |
| 2 | 0 | 0 | 431.8 | 0 | 转动 q2 |
| 3 | 0 | 150.05 | 20.3 | -90 | 转动 q3 |
| 4 | 0 | 431.8 | 0 | 90 | 转动 q4 |
| 5 | 0 | 0 | 0 | -90 | 转动 q5 |
| 6 | 0 | 0 | 0 | 0 | 转动 q6 |

**真实运行输出**（`./build/demo_stdh`）：

```
================ 标准 DH -> 改进 DH 转换 (demo_stdh) ================
标准 DH:  T(i-1,i) = Rz(theta)Dz(d)Dx(a)Rx(alpha)
改进 DH:  T(i-1,i) = Rx(alpha)Dx(a)Rz(theta)Dz(d)  (本库约定)
关系:     T_sdh(q) = base_bias * chain.tr(q) * tool_bias

[1] 样本机器人 PUMA560 的标准 DH 参数表（长度 mm，角度 deg）
   i  theta(deg)       d(mm)       a(mm)  alpha(deg)        type
   1       0.000       0.000       0.000      90.000    REVOLUTE
   2       0.000       0.000     431.800       0.000    REVOLUTE
   3       0.000     150.050      20.300     -90.000    REVOLUTE
   4       0.000     431.800       0.000      90.000    REVOLUTE
   5       0.000       0.000       0.000     -90.000    REVOLUTE
   6       0.000       0.000       0.000       0.000    REVOLUTE

    转换得到的改进 DH 参数表：(a, alpha) 下标整体后移一行，theta / d 留在本行
   i    name  alpha(deg)       a(mm)       d(mm)  theta(deg)        type
   1      L1       0.000       0.000       0.000       0.000    REVOLUTE
   2      L2      90.000       0.000       0.000       0.000    REVOLUTE
   3      L3       0.000     431.800     150.050       0.000    REVOLUTE
   4      L4     -90.000      20.300     431.800       0.000    REVOLUTE
   5      L5      90.000       0.000       0.000       0.000    REVOLUTE
   6      L6     -90.000       0.000       0.000       0.000    REVOLUTE

    基座补偿 base_bias = I；末端补偿 tool_bias = Rx(alpha_6)Dx(a_6)
    last row: a_6 = 0.000 mm, alpha_6 = 0.000 deg -> tool_bias = I

[2] 两套建模的正运动学对比，关节角 q = [30.000, -40.000, 50.000, -30.000, 60.000, 20.000] deg
    标准 DH 链 T_sdh:
  0.3399  -0.1307  -0.9313 313.8647
  0.2670   0.9630  -0.0377   7.9470
  0.9018  -0.2358   0.3622 151.2094
  0.0000   0.0000   0.0000   1.0000
    改进 DH 链 T_mdh (base*tr*tool):
  0.3399  -0.1307  -0.9313 313.8647
  0.2670   0.9630  -0.0377   7.9470
  0.9018  -0.2358   0.3622 151.2094
  0.0000   0.0000   0.0000   1.0000
    最大残差 max|T_sdh - T_mdh| = 7.105e-15 (机器精度量级)

[3] 末端补偿为何必须：给 PUMA560 的末行加一个倾斜工具 a_6 = 30 mm, alpha_6 = 20 deg
    使用 tool_bias 后残差 = 7.105e-15
    忽略 tool_bias 时的残差 = 2.705e+01（约等于 a_6 = 30 mm，因此 6 自由度位姿会明显偏差）

[4] 用转换后的改进 DH 模型做一次 IK 往返（目标由 FK 生成）
    目标位姿 [x,y,z,rx,ry,rz] =     313.865      7.947    151.209    -33.070    -64.394     38.151
    IK 解 q =      30.000    -40.000     50.000    -30.000     60.000     20.000 deg
    IK 解与标准 DH 链目标的位姿残差 max|T_sdh(q) - T_sdh(q_ik)| = 1.001e-10
    说明：IK 为局部数值解法，解可能与原 q 不同（关节空间有多解），但末端位姿一致

================ demo_stdh 结束 ================
```

**要点解读**

| 观察 | 解释 |
| --- | --- |
| 改进 DH 的 `(alpha, a)` 整体「后移一行」，第 1 行取零 | 转换只是**参数下标移位**（`doc/08` §3） |
| `max|T_sdh - T_mdh| = 7.1e-15` | 转换在 `double` 下与标准 DH 定义一致（机器精度量级） |
| 末行 `a_6 = alpha_6 = 0` 时 `tool_bias = I` | 此时 $E=I$，可省略 |
| 第 [3] 段漏用 `tool_bias` 残差 `2.705e+01` | 约等于 $a_6 = 30$ mm，验证 $E$ **不可省略** |
| 第 [4] 段 IK 位姿残差 `1.001e-10` | 用转换后的模型做 IK 往返，末端位姿一致 |

**修改练习**

1. 把标准 DH 末行的 `a_6`/`alpha_6` 改回 0，观察 `tool_bias` 是否退化为单位阵；
2. 换用 UR5 的标准 DH 表（含移动关节也可），核对 `doc/08` §5 的实测残差；
3. 故意去掉 `* tool_bias`，观察残差从 $10^{-15}$ 跳到 $10^{1}$ 量级。

---

## 3. MuJoCo 可视化 demo

> 本节按 `demo/mujoco/` 的接口契约编写；**实测结果与实现细节由
> `demo/mujoco/README.md` 提供**，本文不重复编入具体数字。

### 3.1 它解决什么问题

前面的示例把运动学结果**打印成文本**。MuJoCo demo 则把同一套运动学**渲染成动画**：
`mj_export` 用库导出的 **MDH 连杆表**、用库的 `ik()` 求出的**关节轨迹**、以及库的 `fk()`
算出的**对应位姿**一起写成 JSON，再由 Python 脚本 `demo/mujoco/render_demo.py`
**自动生成 MJCF**（MuJoCo 的 XML 模型格式）并渲染。它的价值在于：

- **单一事实来源**：MJCF 完全由库导出的 MDH 参数生成，而不是手写第二份模型——
  模型一旦与库不一致，动画就会立刻穿帮；
- **逐点交叉验证**：用 MuJoCo 自己的正运动学与库的 `fk()` 逐位形比对，
  等于用两套独立实现互相校验，比单看打印输出更有说服力。

### 3.2 数据链路

```mermaid
flowchart LR
    A["demo/mj_export.cpp<br/>（C++，链接 robospace）"] -->|"导出"| B["build/mj_export.json<br/>MDH 连杆表 + IK 轨迹 + FK 位姿"]
    B -->|"读取并自动生成 MJCF"| C["demo/mujoco/render_demo.py<br/>（Python + mujoco）"]
    C --> D["build/mujoco/ 下每个机型一份动画 .gif 与海报图 _poster.png"]
    B -.->|"逐点交叉验证"| E["MuJoCo FK  vs  库 fk()"]
```

### 3.3 覆盖的机型

可视化覆盖 **`demo/` 下 5 个示例演示到的全部 9 个机型**（与示例一一对应，参数取自示例源码）：

| `--robot` 名称 | 所属 demo | 机型 | 任务维数 | 关节数 | 运动方式 |
| --- | --- | --- | ---: | ---: | --- |
| `arm6` | `demo_arm6` | 6R 机械臂 | 6 | 6 | 笛卡尔 IK |
| `arm3_3r` | `demo_arm3` (A) | 3R 位置臂（位置秩仅 2） | 3 | 3 | **关节空间**（见下） |
| `arm3_rrp` | `demo_arm3` (B) | RRP 位置机器人（2 转动 + 1 移动） | 3 | 3 | 笛卡尔 IK |
| `arm3_tool` | `demo_arm3` (C2) | 3R + 垂距修正 + 锁死工具连杆 | 3 | 4 | 笛卡尔 IK |
| `gantry3` | `demo_prismatic` (a) | 3 移动关节的直角坐标龙门 | 3 | 3 | 笛卡尔 IK |
| `gantry6` | `demo_prismatic` (b) | 龙门 + 3R 手腕 | 6 | 6 | 笛卡尔 IK |
| `arm7` | `demo_arm7` | 7 自由度冗余臂（S-R-S） | 6 | 7 | 笛卡尔 IK |
| `puma560` | `demo_stdh` | 由 `form_sdh` 从标准 DH 转换得到 | 6 | 6 | 笛卡尔 IK |
| `puma560_tool` | `demo_stdh` [3] | PUMA560 + 工具行（锁死工具连杆） | 6 | 7 | 笛卡尔 IK |

> **为什么 `arm3_3r` 用关节空间演示**：该链的末端原点落在最后一个关节的轴线上，其位置雅可比
> 第 3 列恒为 0，位置秩最多为 $n-1=2$——末端位置只由 $q_1,q_2$ 决定，被约束在半径 300 mm、
> 中心 $(0,0,100)$ 的**球面**上（见 [doc/02 §7](02-改进DH参数与正运动学.md)）。用 3 维位置
> IK 去追任意笛卡尔路径必然大面积失败，因此这里如实用**关节空间运动**演示（$q_1$ 整周回转 +
> $q_2/q_3$ 摆动），JSON 中标注 `"motion": "joint_space"` 且 `ik_residual` 为空，不伪造残差。

### 3.4 依赖与安装

| 依赖 | 说明 |
| --- | --- |
| C++ 构建 | **不依赖 MuJoCo**：`mj_export` 只是普通的 robospace 目标 |
| Python | + `mujoco`、`pillow` 两个包（仅渲染用） |
| 解释器 | 脚本会自动探测；缺失时可指定环境变量 `MUJOCO_PYTHON` |

若本机没有可用的 `mujoco`，`demo/run_mujoco.sh` 会尝试在 `build/mujoco-venv/`
创建虚拟环境并安装依赖；也可用 `MUJOCO_PYTHON=/path/to/python` 指向已有解释器。

### 3.5 一键运行

```bash
bash demo/run_mujoco.sh                     # 默认离屏渲染全部 9 个机型
bash demo/run_mujoco.sh --demo demo_arm3    # 先运行该示例，再渲染它覆盖的 3 个机型
bash demo/run_mujoco.sh --demo arm3         # 同上（短写）
bash demo/run_mujoco.sh --robot arm6        # 只渲染指定机型
bash demo/run_mujoco.sh --list              # 列出机型与所属 demo 对照
bash demo/run_mujoco.sh --gui               # 额外打开交互窗口
bash demo/run_mujoco.sh --help              # 查看全部参数
```

| 参数 | 说明 |
| --- | --- |
| `--demo NAME` | **推荐**：先运行对应的 C++ 示例程序（文本输出原样透传），再只渲染该示例覆盖的机型；`demo_arm3` 与 `arm3` 两种写法都可以 |
| `--robot NAME` | 只渲染单个机型（取值见 §3.3） |
| `--list` | 列出 9 个机型及其所属 demo、运动方式、路径 |
| `--gui` | 打开 MuJoCo 交互窗口（可选；**无显示 / 沙箱环境会失败，属预期**） |
| `--help` | 打印用法 |

`--robot` 与 `--demo` 不能同时使用。脚本会先确保 `build/mj_export` 已构建、再运行它导出
`build/mj_export.json`，最后调用 Python 渲染。每个示例程序运行结束时也会提示它自己的可视化
命令（例如 `bash demo/run_mujoco.sh --demo demo_arm6`）。

### 3.6 产物与查看

产物写入 `build/mujoco/`：

| 文件 | 说明 |
| --- | --- |
| `build/mujoco/<robot>.gif` | 每个机器人一份动画 |
| `build/mujoco/<robot>_poster.png` | 每个机器人一张静态海报图 |

默认使用**离屏渲染**（`MUJOCO_GL=glfw`），无需显示设备即可生成 GIF/PNG；
用图片查看器或浏览器打开上述文件即可。渲染的实测结果、生成耗时与逐点交叉验证误差
见 `demo/mujoco/README.md`。

### 3.7 常见问题

1. **`--gui` 打开失败或直接报错**：无显示 / 沙箱环境属预期，去掉 `--gui` 用默认离屏渲染；
2. **找不到 `mujoco` 模块**：脚本会尝试用 `build/mujoco-venv` 安装，或设
   `MUJOCO_PYTHON` 指向已装好 `mujoco`/`pillow` 的解释器；
3. **`build/mj_export` 不存在**：说明仓库里没有 `demo/mj_export.cpp`（该目标条件编译），
   或 `ROBOSPACE_BUILD_DEMO=OFF`；重新配置并构建即可；
4. **`build/mj_export.json` 是旧的**：改动机型参数后需重新运行 `bash demo/run_mujoco.sh`
   （它会重新构建并导出），不要直接复用旧 JSON。

---

## 4. 接入自有机器人的完整走查

下面是一份**可以直接编译运行**的完整程序（保存为 `my_robot.cpp`），
按它逐段替换成你的机型参数即可。

### 4.1 步骤 1：整理改进 DH 参数表

先按 `doc/02` §2 的规则确定每根关节的轴线、公垂线与原点，然后填出
`{ 名称, alpha, a, d, theta, offset, qlim, 关节类型 }` 八元组：

| $i$ | alpha | a | d | theta | offset | qlim | 类型 |
| ---: | ---: | ---: | ---: | ---: | ---: | --- | --- |
| 1 | 0° | 0 mm | 100 mm | 0° | 0° | ±360° | REVOLUTE |
| 2 | 90° | 0 mm | 0 mm | 0° | 0° | ±360° | REVOLUTE |
| 3 | -90° | 0 mm | 300 mm | 0° | 0° | ±360° | REVOLUTE |
| 4 | 90° | 0 mm | 0 mm | 0° | 0° | ±360° | REVOLUTE |
| 5 | -90° | 0 mm | 250 mm | 0° | 0° | ±360° | REVOLUTE |
| 6 | 90° | 0 mm | 0 mm | 0° | 0° | ±360° | REVOLUTE |
| 7 | -90° | 0 mm | 150 mm | 0° | 0° | ±360° | REVOLUTE |

**若你手上是标准 DH 参数表**（PUMA560 / UR5 那种「一行一个关节」的表），
用 `form_sdh` 转换（`doc/02` §1.3、`doc/08`）：

```cpp
// 标准 DH：T(i-1,i) = Rz(theta)Dz(d)Dx(a)Rx(alpha)，四参数同属一行
std::vector<rbs::StandardDhLink<double>> sdh = {
    { 0.0,   0.0,    0.0,   90.0 },   // theta, d, a, alpha
    { 0.0,   0.0,  431.8,    0.0 },
    { 0.0, 150.05,  20.3,  -90.0 },
    { 0.0, 431.8,    0.0,   90.0 },
    { 0.0,   0.0,    0.0,  -90.0 },
    { 0.0,   0.0,    0.0,    0.0 },
};
std::vector<rbs::JointType> types(6, rbs::JointType::REVOLUTE);
std::vector<rbs::VecX<2, double>> qlim(6, rbs::VecX<2, double>{ -180.0, 180.0 });

rbs::MatX<4, 4, double> base_bias, tool_bias;
const auto links = rbs::form_sdh<double, rbs::AngleUnit::DEG>(
        sdh, types, qlim, &base_bias, &tool_bias);
// 复现标准 DH 的工具坐标系：T_sdh(q) = base_bias * chain.tr(q) * tool_bias
```

### 4.2 步骤 2：完整可编译程序

```cpp
/**
 * my_robot.cpp —— 用 robospace 接入自有机器人的最小完整示例
 * 编译（在仓库根目录）：
 *   g++ -std=c++20 -O2 -I. -I3rd my_robot.cpp -o my_robot
 */
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>

#include "robospace/robokinematic.hpp"   // 建模 + 运动学（它包含 robochain.hpp）

namespace rbs = robospace;

int main()
{
    using rbs::AngleUnit;
    using rbs::JointType;

    // ---------- ① 机型参数（改进 DH）----------
    const std::vector<rbs::RoboLink<double, AngleUnit::DEG>> links = {
        { "L1",   0.0, 0.0, 100.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
        { "L2",  90.0, 0.0,   0.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
        { "L3", -90.0, 0.0, 300.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
        { "L4",  90.0, 0.0,   0.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
        { "L5", -90.0, 0.0, 250.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
        { "L6",  90.0, 0.0,   0.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
        { "L7", -90.0, 0.0, 150.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
    };
    std::cout << std::scientific << std::setprecision(3);

    // ---------- ② 构造链：TASK_DIM = 6（位姿任务），LINK_NUM = 7（冗余）----------
    rbs::RoboChain<6, 7, double, AngleUnit::DEG> robot("my_robot", links);
    std::cout << "name = " << robot.name() << ", initialized = " << robot.initialized() << "\n";

    // ---------- ③ 正运动学 ----------
    const rbs::VecX<7, double> q = { 15.0, -25.0, 40.0, -10.0, 60.0, 35.0, -5.0 };
    const rbs::CPt<double> pose = robot.fk(q, /*settr=*/true);        // 顺带缓存 T(0,7)
    std::cout << "pose = " << pose.transpose() << "\n";
    std::cout << "T(0,7):\n" << robot.tr() << "\n";

    // ---------- ④ 几何雅可比 + 秩 ----------
    const auto J = robot.jacob(q);
    std::cout << "J(6x7):\n" << J << "\n";
    std::cout << "rank(J) = " << rbs::rank(J)
              << ", 零空间维数 = " << (7 - rbs::rank(J)) << "\n";

    // ---------- ⑤ 关节速度 -> 末端速度（转动关节列是「每弧度」！）----------
    rbs::VecX<7, double> qd = rbs::VecX<7, double>::Zero();
    qd(0) = 1.0;                                        // 1 rad/s
    std::cout << "twist = " << (J * qd).transpose() << "  (mm/s ; rad/s)\n";

    // ---------- ⑥ 逆运动学往返 ----------
    try {
        const rbs::VecX<7, double> q_sol =
                robot.ik(pose, rbs::VecX<7, double>::Zero(), 1e-8, 4000);
        std::cout << "q_sol = " << q_sol.transpose() << "\n";
        std::cout << "pos err = " << (robot.fk(q_sol).head<3>() - pose.head<3>()).norm() << " mm\n";

        // 以「上一周期解」为初值并回写状态：连续轨迹的首选写法
        robot.joints(q_sol);
        robot.ik(pose, 1e-8, 200, /*setj=*/true);
        std::cout << "state = " << robot.joints().transpose() << "\n";
    } catch(const std::invalid_argument &e) {
        std::cerr << "参数错误: " << e.what() << "\n";   // 可修复
    } catch(const std::logic_error &e) {
        std::cerr << "模型未初始化: " << e.what() << "\n";
    } catch(const std::runtime_error &e) {
        std::cerr << "求解失败: " << e.what() << "\n";    // 含残差范数
    }

    // ---------- ⑦ 不可达目标：必须捕获 ----------
    rbs::CPt<double> far = pose;
    far.head<3>() += rbs::VecX<3, double>::Constant(5000.0);
    try {
        robot.ik(far, rbs::VecX<7, double>::Zero(), 1e-8, 500);
        std::cerr << "不应到达这里\n";
    } catch(const std::runtime_error &e) {
        std::cout << "已捕获: " << e.what() << "\n";
    }
    return 0;
}
```

**编译与运行**：

```bash
g++ -std=c++20 -O2 -I. -I3rd my_robot.cpp -o my_robot && ./my_robot
```

**实测输出**（g++ 13.3，`-std=c++20 -O2`）：

```
name = my_robot, initialized = 1
pose =  3.434e+02  4.782e+01  6.840e+02  4.056e+01 -2.533e+01  9.121e+01
T(0,7):
-1.906e-02 -7.537e-01  6.570e-01  3.434e+02
 9.037e-01 -2.941e-01 -3.112e-01  4.782e+01
 4.278e-01  5.878e-01  6.867e-01  6.840e+02
 0.000e+00  0.000e+00  0.000e+00  1.000e+00
J(6x7):
-4.782e+01 -5.641e+02  2.054e+01 -1.798e+02  6.446e+01  1.270e+01 -1.421e-14
 3.434e+02 -1.511e+02  7.284e+01 -2.975e+02  3.198e+01 -1.312e+02  0.000e+00
 0.000e+00  3.441e+02 -1.804e+01  1.416e+02 -4.717e+01 -7.160e+01  1.066e-14
 0.000e+00  2.588e-01  4.082e-01  7.610e-01  4.896e-01  7.492e-01  6.570e-01
 0.000e+00 -9.659e-01  1.094e-01 -5.892e-01  2.467e-01  3.718e-01 -3.112e-01
 1.000e+00  6.123e-17  9.063e-01 -2.717e-01  8.363e-01 -5.482e-01  6.867e-01
rank(J) = 6, 零空间维数 = 1
twist = -4.782e+01  3.434e+02  0.000e+00  0.000e+00  0.000e+00  1.000e+00  (mm/s ; rad/s)
q_sol =  1.571e+01 -2.477e+01  3.460e+01 -1.000e+01  6.444e+01  3.460e+01 -4.630e+00
pos err = 5.981e-11 mm
state =  1.571e+01 -2.477e+01  3.460e+01 -1.000e+01  6.444e+01  3.460e+01 -4.630e+00
已捕获: Inverse kinematics failed to converge, error norm: 8657.238555
```

**逐段解读**

| 输出 | 解读 |
| --- | --- |
| `T(0,7)` | 与 `doc/02` §9.3 的 XBot7 参考矩阵一致（同一机型） |
| `J` 的第 7 列 $J_v \approx (0,0,0)$ | **末端原点在末关节轴线上**的体现（`doc/02` §7） |
| `rank(J) = 6`，零空间维数 1 | 7 关节控制 6 维位姿，冗余度 1 |
| `twist` | 只让 $q_1$ 以 1 rad/s 转动时，末端线速度为 $(-47.82,\ 343.4,\ 0)$ mm/s、角速度 $(0,0,1)$ rad/s，即绕世界 $z$ 轴转动 |
| `q_sol` 与生成目标的 `q` 略有不同 | **冗余臂的解不唯一**（零空间内的差异），位置误差仍为 $6.0\times10^{-11}$ mm |
| `state` 与 `q_sol` 完全相同 | 以 `q_sol` 为初值再解一次，迭代 0~1 次即收敛（已在解上），`setj = true` 回写成功 |
| `error norm: 8657.238555` | 目标位置被整体平移 5000 mm，远超工作空间，`ik` 正确抛异常 |

### 4.3 步骤 3：接入流程总览

```mermaid
flowchart TD
    A["① 整理改进 DH 参数表<br/>（或用 form_sdh 转换）"] --> B{"参数齐全？<br/>含 qlim / offset / 关节类型"}
    B -->|"否"| A1["补齐：限位、零位偏移、移动/转动类型"]
    B -->|"是"| C["② 选 TASK_DIM<br/>只要位置=3，要位姿=6"]
    C --> D["③ 构造 RoboChain<TASK_DIM, LINK_NUM>"]
    D --> E["④ FK 自检：零位形位置/姿态是否符合几何直觉"]
    E --> F["⑤ rank(J) 自检：在多个位形上取最小值"]
    F --> G{"最小值 == TASK_DIM？"}
    G -->|"否"| G1["检查是否退化构型<br/>（全转动链位置秩 <= n-1，见 doc/02 §7）"]
    G1 --> G2["需要位置自由度？改 RRP 或追加锁死工具连杆"]
    G -->|"是"| H["⑥ IK 往返自检：<br/>target = fk(q_true)，从零初值求逆"]
    H --> I{"误差 < 1e-7 mm？"}
    I -->|"否"| I1["放宽容差 / 换更近的初值 / 检查限位"]
    I -->|"是"| J["⑦ 上线：连续轨迹用上一周期解作初值"]
```

### 4.4 自检清单

| # | 检查项 | 方法 | 通过标准 |
| ---: | --- | --- | --- |
| 1 | 参数表完整性 | 逐行对照手册，确认 `a/alpha/d/theta/offset/qlim/type` 都有 | 无缺项、单位正确 |
| 2 | 单位一致性 | 长度 mm；角度与 `UNIT` 一致（默认度） | 零位形 FK 位置与几何直觉相符 |
| 3 | 零位形 FK | 打印 `tr(q=0)` 的平移列 | 与手算一致（如沿 $z$ 叠加的 $d$ 之和） |
| 4 | **秩（多位数形取最小）** | `rank(jacob(q))`，用 100+ 组随机位形 | 6 维任务最小秩 = 6；3 维位置任务 = 3 |
| 5 | 奇异位形识别 | 找出秩下降的位形，确认它们在预期位置（伸直 / 手腕共面） | 与机型手册一致 |
| 6 | 雅可比有限差分 | 用中心差分与 `jacob()` 对比 | 相对偏差 $<10^{-6}$ |
| 7 | IK 往返 | `target = fk(q_true)`，从零初值求逆 | 位置误差 $<10^{-7}$ mm |
| 8 | IK 限位 | 把 `qlim` 缩小后求解 | 解落在限位内，或抛 `runtime_error` |
| 9 | 不可达目标 | 给一个远在工作空间外的目标 | 抛 `runtime_error`（含残差） |
| 10 | 拓扑 | `decltype(chain)::topology == rbs::ChainTopology::SERIAL` | 本库只支持串联开链 |
| 11 | 工具点 | 若 TCP 不在末轴上，追加锁死工具连杆并重测秩 | 秩不变（链路退化）或达到真实可动秩 |
| 12 | 线程安全 | 确认没有多线程共享同一实例的有副作用调用 | 各线程各持实例 |

---

## 5. 新增示例 / 测试 / 覆盖率流程

### 5.1 新增一个示例程序

1. 在 `demo/` 下新写 `demo_<name>.cpp`（自包含 `main()`，只依赖
   `robospace/` 与 `3rd/`）；
2. 在顶层 `CMakeLists.txt` 的 `DEMO_PROGRAMS` 列表里加上 `demo_<name>`；
3. 重新配置并构建（示例是显式列出的目标，**新增文件后必须重新运行 cmake 配置**）：

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release \
      -DFETCHCONTENT_SOURCE_DIR_GOOGLETEST="$PWD/build/_deps/googletest-src"
cmake --build build --target demo_<name>
./build/demo_<name>
```

### 5.2 新增一个测试

1. 在 `test/` 下新写 `<module>_test.cpp`，惯例是包含 `test_helpers.h`（避免断言宏与
   模板逗号冲突）与 `test_models.h`（共用机型与独立参考实现）；
2. 在 `test/CMakeLists.txt` 的 `ROBOSPACE_TEST_SOURCES` 里登记；
3. 构建并运行（`gtest_discover_tests` 会自动把用例注册进 `ctest`）：

```bash
cmake --build build
ctest --test-dir build --output-on-failure
./build/test/robospace_tests --gtest_filter='InverseKinematics.*'
```

**写测试的三条惯例**（本仓库现状）

| 惯例 | 说明 |
| --- | --- |
| 用**独立参考实现**做基准 | 例如 `test_models.h::ref_fk` 直接用 `Eigen::AngleAxis` 按定义构造，不复用被测代码 |
| 用**固定种子的伪随机位形** | `randomJoints<>(n, amplitude, seed)`，保证可复现 |
| 用 `test_helpers.h` 的包装宏 | 规避 `EXPECT_THROW(f<T>(...), E)` 里模板逗号被宏当成参数分隔符的问题 |

**当前测试规模（实测）**：`build/test/robospace_tests` 共 **194 个用例 / 48 个套件**，
全部通过；Release 下本机实测约 1.3 s（含 GoogleMock 派发用例）。

### 5.3 覆盖率工作流

```mermaid
flowchart LR
    A["cmake -S . -B build<br/>-DROBOSPACE_ENABLE_COVERAGE=ON"] --> B["cmake --build build<br/>（--coverage -O0 -g 插桩）"]
    B --> C["运行测试<br/>./build/test/robospace_tests<br/>（生成 *.gcda）"]
    C --> D["cmake --build build --target cov-report<br/>（gcovr 可用时用 gcovr，否则用 gcov_report.py）"]
    D --> E["读取 build/coverage.txt<br/>（阈值 --fail-under-line 80）"]
    C --> F{"重新编译过？"}
    F -->|"是"| G["先删除旧 *.gcda：<br/>find build -name '*.gcda' -delete<br/>否则 libgcov 报 checksum 不匹配"]
    G --> C
```

```bash
cmake -S . -B build -DROBOSPACE_ENABLE_COVERAGE=ON
cmake --build build
find build -name '*.gcda' -delete            # 重编译后必须先清理
./build/test/robospace_tests
cmake --build build --target cov-report      # 生成 build/coverage.txt
```

**实测覆盖率（本次最新结果，详见 `README` §6.2）**：

| 文件 | 已执行行 | 可执行行 | 行覆盖率 |
| --- | ---: | ---: | ---: |
| `robospace/robochain.hpp`（核心） | 92 | 92 | 100.0% |
| `robospace/robokinematic.hpp`（算法） | 121 | 123 | 98.4% |
| `robospace/robolink.hpp` | 80 | 80 | 100.0% |
| `robospace/robomath.hpp` | 91 | 91 | 100.0% |
| `robospace/robotensor.hpp` | 19 | 20 | 95.0% |
| **合计** | **403** | **406** | **99.3%** |

函数覆盖率 **541/699 = 77.4%**（统计口径按模板实例化计数，虚函数表项与析构会被计入，
故低于行覆盖率属预期）。未覆盖的 2 行是防御性分支（LDLT 求解出现非有限值的兜底、
阻尼因子超过上限的保护性跳出），正常数值范围内不会触发。
注意 **`robospace.h` 已不在覆盖率表中**——它现在只做包含，没有可执行行。

---

## 6. FAQ

### 1）编译报 `static assertion failed: TASK_DIM must be 3 ... or 6`

- **现象**：声明 `RoboChain<4, 6>` 时编译失败，错误指向 `static_assert`。
- **原因**：任务维数只支持 3（位置）与 6（位姿）。
- **解决**：改成 3 或 6；需要平面位姿 $[x, y, \phi]$ 等自定义子空间时，
  需自行用 `jacob()` 加选择矩阵拼装（库暂不支持，见 `README` §9）。

### 2）编译报 `links size must be equal to LINK_NUM` 的运行时异常

- **现象**：程序启动即抛 `std::invalid_argument`。
- **原因**：`create()` 要求 `links.size() == LINK_NUM`（模板参数）。
- **解决**：核对模板第二个参数与 `std::vector<RoboLink<..>>` 的元素个数；
  工具连杆也要计入 `LINK_NUM`。

### 3）`fk()` 返回的位姿和预期差一个固定的旋转

- **现象**：位置对得上，姿态差 $90°$ 或某个固定角。
- **原因**：`theta` 常量（或 `offset`）没填；或者 `order` 用了与预期不同的约定。
- **解决**：核对 `theta/offset`（`offset` 与关节量**叠加**，见 `doc/02` §4）；
  确认 `fk` 的 `order` 与你的姿态定义一致（默认 `ZYX` = ROS RPY）。

### 4）3 自由度位置臂的 `rank(J)` 只有 2

- **现象**：3 个转动关节，位置雅可比秩却是 2，末端只能在一个曲面上动。
- **原因**：MDH 约定下末端原点总在最后一个关节的轴线上（`doc/02` §7）。
- **解决**：改用 RRP（2 转动 + 1 移动），或把某一连杆的偏置从 `d` 改成 `a`
  并追加锁死的工具连杆（`demo_arm3` 的 C-2 就是范例）。

### 5）IK 抛 `runtime_error`，残差很大（几千）

- **现象**：异常消息里残差范数是几千。
- **原因**：目标超出工作空间（不可达）。
- **解决**：先做粗粒度可达性检查（如 $\lVert p_t \rVert$ 是否超过手臂总长）；
  冗余臂也不例外——**冗余只能改零空间内的解，不能扩大工作空间**。

### 6）IK 抛 `runtime_error`，残差不大（不到 1）

- **现象**：残差停在 $0.1 \sim 1$ 量级。
- **原因**：姿态方向收敛停滞（量纲不平衡）、或落入局部极小、或被限位卡住。
- **解决**：本库已实现按特征长度缩放（`doc/04` §5），若仍出现，按顺序检查：
  ① 关节是否贴在限位上（打印解与 `qlim` 对比）；② 目标是否接近奇异；
  ③ 换更近的初值（上一周期解）。

### 7）IK 解与「用来生成目标的关节角」不同

- **现象**：位姿完全对得上，但关节角不一样。
- **原因**：冗余（$n > 6$）或多解（肘上/肘下、腕翻转）；数值法只保证位姿一致。
- **解决**：这是正确行为。若要固定分支，需要更接近目标分支的初值；
  需要特定构型请用解析法或加零空间次级目标（库暂不支持）。

### 8）`V = J * qd` 的结果差了 57.3 倍

- **现象**：速度量级不对。
- **原因**：转动关节的雅可比列是**每弧度**，而 `qd` 传了「度/秒」。
- **解决**：转动关节的 `qd` 用 rad/s；单位换算用 `rbs::deg2rad`。

### 9）`q = 450°` 被拒绝

- **现象**：抛 `invalid_argument: q(0) is out of range [...]`。
- **原因**：库不做角度环绕归一化。
- **解决**：连续回转关节把 `qlim` 设为 $\pm\infty$ 或足够宽；或先自行归一化再传入。

### 10）调用 `tr()` 得到单位阵

- **现象**：`chain.tr()` 永远是单位阵。
- **原因**：`tr()` 返回**缓存**的 $T(0,n)$，只有 `settr = true` 的调用才会写入。
- **解决**：要按关节量算变换用 `tr(q)`；要用缓存先调用 `fk(q, true)` 或 `jacob(q, true)`。

### 11）`auto` 接住 `fk(q).head<3>()` 后数据是垃圾

- **现象**：目标位置随机变化，IK 报出莫名其妙的残差（例如 `error norm: 550`）。
- **原因**：`fk()` 返回临时对象，`head<3>()` 是它的视图，语句结束后临时对象被销毁，
  `auto` 推断出的表达式对象指向已释放的内存。
- **解决**：先落到具名对象再取子块：

  ```cpp
  const rbs::CPt<double> pose = chain.fk(q);
  const rbs::VecX<3, double> p = pose.head<3>();
  ```

### 12）`bash demo/run_mujoco.sh` 报找不到 `mujoco` 模块

- **现象**：`ModuleNotFoundError: No module named 'mujoco'`。
- **原因**：当前 Python 未安装 `mujoco` / `pillow`，或脚本在该环境下建虚拟环境失败
  （如离线、无 pip 源）。
- **解决**：先手动安装（`pip install mujoco pillow`），或用
  `MUJOCO_PYTHON=/path/to/python bash demo/run_mujoco.sh` 指向已装好依赖的解释器；
  **C++ 构建本身不依赖 MuJoCo**，此问题只影响渲染。

### 13）`--gui` 打不开窗口或报错

- **现象**：加 `--gui` 后报显示 / GL 相关错误，或直接卡住。
- **原因**：无显示 / 沙箱环境没有可用的图形界面（**默认离屏渲染不受影响**）。
- **解决**：去掉 `--gui`，使用默认离屏渲染（`MUJOCO_GL=glfw`），
  产物是 `build/mujoco/` 下的 GIF/PNG，用图片查看器打开即可。

### 14）找不到 `build/mj_export`

- **现象**：`./build/mj_export: No such file or directory`。
- **原因**：`demo/mj_export.cpp` 不存在（该目标条件编译），或配置时 `ROBOSPACE_BUILD_DEMO=OFF`。
- **解决**：确认源码存在并重新配置：
  `cmake -S . -B build -DROBOSPACE_BUILD_DEMO=ON && cmake --build build`。

### 15）改了机型参数但动画没变

- **现象**：动画与修改前一样。
- **原因**：`build/mj_export.json` 是旧的，或 `mj_export` 未重新构建。
- **解决**：重新运行 `bash demo/run_mujoco.sh`（内部会重建并重新导出 JSON），
  不要直接复用旧 JSON。

### 16）覆盖率报告与源码对不上 / `libgcov profiling error`

- **现象**：`overwriting an existing profile data with a different checksum`。
- **原因**：重新编译后旧 `*.gcda` 与新可执行文件校验和不匹配。
- **解决**：`find build -name '*.gcda' -delete` 后重跑测试，或使用全新构建目录。

---

## 7. API 速查表

### 7.1 建模与状态

| 接口 | 签名要点 | 说明 |
| --- | --- | --- |
| `RoboLink<FP, UNIT>` | `(name, alpha, a, d, theta, offset, qlim, type)` | 单连杆；`alpha/theta/offset/qlim` 按 `UNIT`，长度 mm |
| `RoboChain<TASK_DIM, LINK_NUM, FP, UNIT>` | `(name, links)` | 构造即校验连杆数量 |
| `create(name, links)` | — | 重置模型（含缓存 `T_`） |
| `initialized()` | `bool` | 是否已配置连杆 |
| `joints()` / `joints(q)` | 读 / 写全部关节量 | 写入时**严格校验限位**（强异常安全） |
| `offsets()` / `offsets(q)` | 读 / 写零位偏移 | 转动关节按 `UNIT`，移动关节按 mm |
| `links()` / `name()` / `tr()` | 只读访问 | `tr()` 返回缓存变换 |

### 7.2 运动学

| 接口 | 返回 | 说明 |
| --- | --- | --- |
| `tr(q, j_start = 0, j_end = LINK_NUM)` | `MatX<4,4,FP>` | 齐次变换，支持子链；**不校验限位** |
| `fk(q, settr = false, order = "ZYX")` | `CPt<FP>` | 完整 6 维位姿；`settr` 决定是否缓存 |
| `jacob(q, settr = false)` | `MatX<TASK_DIM, LINK_NUM, FP>` | 几何雅可比（世界系）；转动关节列每弧度 |
| `pinvjacob(q, eps = machine eps, settr = false)` | `MatX<LINK_NUM, TASK_DIM, FP>` | 截断 SVD 伪逆 |
| `ik(pt, q0, tol = 1e-6, max_iter = 1000, order = "ZYX")` | `VecX<LINK_NUM, FP>` | 阻尼最小二乘 + 回溯线搜索；失败抛 `runtime_error` |
| `ik(pt, tol = 1e-6, max_iter = 1000, setj = false, order = "ZYX")` | `VecX<LINK_NUM, FP>` | 以 `joints()` 为初值，可选回写状态 |

### 7.3 数学工具（`robomath.hpp`）

| 接口 | 说明 |
| --- | --- |
| `deg2rad(v)` / `rad2deg(v)` | 标量或向量换算 |
| `eul2rot(e, order)` / `rot2eul(R, order)` | 欧拉角 ↔ 旋转矩阵（6 种顺序） |
| `quat2rot(q)` / `rot2quat(R)` | 四元数 ↔ 旋转矩阵（自动归一化） |
| `eul2quat(e, order)` / `quat2eul(q, order)` | 欧拉角 ↔ 四元数 |
| `tform2trvec(T, order)` / `trvec2tform(p, order)` | 位姿向量 ↔ 齐次变换 |
| `itform(T)` | 刚体闭式逆 $[R^\top, -R^\top t]$ |
| `rank(A)` | 全主元 LU 判秩（接受任意矩阵表达式） |
| `pinv(A, eps = machine eps)` | 截断 SVD 伪逆，相对容差 |
| `fmod(x, y)` / `in_range(x, lim)` / `clip(x, lim)` | 浮点取模 / 区间判断 / 截断 |
| `kPi<T>` | 库内 $\pi$ 常量 |

### 7.4 张量与连杆转换

| 接口 | 说明 |
| --- | --- |
| `kron(A, B)` | Kronecker 积，$mp\times nq$ |
| `vecmat(A, B)` | $AX = YB$ 的单组约束矩阵 $M$，维数 $(qm)\times(qn+pm)$ |
| `StandardDhLink<FP>` | 标准 DH 单行参数 `{theta, d, a, alpha}` |
| `form_sdh(sdh, types, qlim, *base_bias, *tool_bias)` | 标准 DH → 改进 DH，输出 $B = I$、$E = R_x(\alpha_n)D_x(a_n)$ |

### 7.5 类型与枚举

| 名称 | 说明 |
| --- | --- |
| `AngleUnit { DEG, RAD }` | 角度单位 |
| `JointType { REVOLUTE, PRISMATIC }` | 关节类型 |
| `ChainTopology { SERIAL, CLOSED }` | 拓扑标签（`CLOSED` 预留） |
| `CPt<FP>` / `JPt<N,FP>` / `VecX<N,FP>` / `MatX<R,C,FP>` | 类型别名 |
| `DYNAMIC` | 动态维数（$-1$） |

---

## 8. 术语表

| 中文 | 英文 / 缩写 | 含义 |
| --- | --- | --- |
| 改进 DH | Modified DH (MDH) / Craig | $T = R_x(\alpha)D_x(a)R_z(\theta)D_z(d)$ |
| 标准 DH | Standard DH | $T = R_z(\theta)D_z(d)D_x(a)R_x(\alpha)$ |
| 正运动学 | Forward Kinematics (FK) | 关节量 → 末端位姿 |
| 逆运动学 | Inverse Kinematics (IK) | 末端位姿 → 关节量 |
| 雅可比矩阵 | Jacobian | 关节速度 → 末端速度的线性映射 |
| 几何雅可比 | geometric Jacobian | 映射到 $[\dot p; \omega]$（无欧拉角奇异） |
| 解析雅可比 | analytic Jacobian | 映射到 $[\dot p; \dot\phi]$（欧拉角速率） |
| 万向节死锁 | gimbal lock | 中间欧拉角 $= \pm90°$ 时角度不唯一 |
| 特殊正交群 | $SO(3)$ | 旋转矩阵集合 |
| 刚体变换群 | $SE(3)$ | 齐次变换矩阵集合 |
| 旋转向量 / 轴角 | rotation vector / axis-angle | $\theta u$，$SO(3)$ 的对数映射 |
| 四元数 | quaternion | $q = (w,x,y,z)$，无奇异的姿态表示 |
| 双覆盖 | double cover | $q$ 与 $-q$ 表示同一姿态 |
| 奇异值分解 | Singular Value Decomposition (SVD) | $A = U\Sigma V^\top$ |
| 伪逆 | Moore-Penrose pseudo-inverse | 满足四条件的唯一广义逆 |
| 阻尼最小二乘 | Damped Least Squares (DLS) / Levenberg | $(J^\top J + \mu I)^{-1}J^\top e$ |
| 信赖域 | trust region | 限制单步长度以维持线性化有效 |
| 回溯线搜索 | backtracking line search | 步长对折直到误差下降 |
| 特征长度 | characteristic length | 末端到基座的距离 $L$，用于量纲缩放 |
| 可操作度 | manipulability | $\sqrt{\det(JJ^\top)}$ |
| 零空间 | null space | $\{x : Jx = 0\}$，冗余臂的自运动空间 |
| 手眼标定 | hand-eye calibration | 求相机与末端（或基座）间的固定变换，形式为 $AX = XB$ / $AX = YB$ |
| 覆盖率 | code coverage | 已执行行 / 可执行行 |

---

## 9. 已知限制

1. **仅串联开链**：闭链、并联机构、浮动基座、关节弹性均未实现。API 上以
   `ChainTopology { SERIAL, CLOSED }` 预留区分，`CLOSED` 尚未实现；
   `robochain.hpp` 末尾注释给出了 `RoboClosedChain` 的规划接口。
2. **任务空间只有 3 或 6 维**：任意任务子空间（如平面位姿 $[x, y, \phi]$、纯姿态任务）为后续规划项。
3. **逆运动学为局部数值解法**：无随机重启、无零空间次级代价优化；
   冗余机器人返回最小范数解，零空间内的解取决于初值。
4. **无动力学**：`robodynamic.hpp` 目前是**占位**文件，仅有规划中的 API 说明
   （RNEA / CRBA / 正动力学 / 回归矩阵），未实现任何动力学算法。
5. **无轨迹规划**：`robointerp.hpp` 为占位，关节空间 / 笛卡尔空间插值尚未实现。
6. **限位为严格区间**：不做角度环绕归一化。
7. **标准 DH 转换只提供「一步」**：`form_sdh` 给出改进 DH 连杆与
   `base_bias`/`tool_bias`，但工具偏置需要调用方自行右乘（`doc/02` §1.3、`doc/08`）。

---

## 小结

- 构建三件事：默认（库 + 测试 + 5 个示例）、关闭 demo、开启覆盖率；
  本仓库已备好 `build`，**不要新建构建目录**（会重新下载依赖）；
- 五个示例覆盖「6R 位姿任务 / 3 自由度位置任务（含工具连杆）/ 移动关节机型 /
  7 自由度冗余臂 / 标准 DH 转换」，每个都有真实输出与可做的修改练习；
- MuJoCo 可视化 demo 覆盖五个示例演示到的**全部 9 个机型**：`bash demo/run_mujoco.sh`
  一键生成 `build/mujoco/` 下的动画与海报图，`--demo <示例名>` 可先跑该示例再渲染它覆盖的
  机型；MJCF 由库导出的 MDH 参数生成并与库的 `fk()` 逐点交叉验证（实测 ≤ 7e-13 mm）；
- 接入自有机器人的关键是**参数表 + 秩自检 + IK 往返自检**，本文给出了可编译的完整走查与
  12 项自检清单；
- 实测：194 个用例 / 48 个套件（全部通过）、覆盖率 403/406 = 99.3%；
- FAQ 覆盖了从编译断言到 `auto` 悬垂、从单位混用到 MuJoCo 渲染的高频问题。

---

## 相关文档

| 文档 | 关联内容 |
| --- | --- |
| `doc/01-位姿表示与坐标变换.md` | 欧拉角/四元数/齐次变换的数学定义与输出对照 |
| `doc/02-改进DH参数与正运动学.md` | 参数表填写规则、工具连杆建模、标准 DH 转换 |
| `doc/03-雅可比矩阵.md` | 示例中 `rank(J)` 与奇异位形的解释 |
| `doc/04-逆运动学数值方法.md` | IK 的收敛性、容差选型、失败模式 |
| `doc/05-线性代数工具.md` | `rank` / `pinv` / `kron` / `vecmat` 的数学基础 |
| `doc/06-数值实现与工程约定.md` | 分层架构图、异常约定、性能与线程安全、20 条陷阱 |
| `doc/08-标准DH到改进DH的转换.md` | 标准 DH 参数表的转换证明与用法 |
| `doc/09-API参考手册.md` | 完整 API 参考手册：逐接口的签名/参数/返回值/异常/单位/注意事项，全部示例可编译运行 |
| `demo/mujoco/README.md` | MuJoCo 可视化的实现细节与实测结果 |
