# robospace API 参考手册

> 本文是 **robospace**（C++20 header-only 机器人运动学库，基于改进 DH / Craig MDH 约定）的完整
> API 参考手册。
>
> - **定位**：面向两类读者——① 第一次使用本库、希望照着例子把程序跑起来的人；② 已经上手、需要逐个接口查签名/参数/返回值/异常/陷阱的人。
> - **与其它文档的分工**：`doc/01`–`doc/08` 讲**数学原理与推导**（为什么这样算、误差从哪里来、如何证明）；本文讲**接口契约**（怎么调用、参数含义、边界行为、会抛什么异常、有哪些坑）。原理细节一律交叉引用，不在本文重复推导。
> - **源码对应**：`robospace/` 目录下全部头文件（`robotype.h`、`robomath.hpp`、`robolink.hpp`、`robochain.hpp`、`robokinematic.hpp`、`robotensor.hpp`、`robodynamic.hpp`、`robointerp.hpp`、`robospace.h`）。
> - **准确性声明**：本文所有签名、默认值、单位、异常类型与消息文本均逐条与头文件核对；所有代码示例都集中在一个 `.cpp` 中真实编译、真实运行，文中数值均为**实测输出**（见 §2.4 的编译命令）。若本文与头文件冲突，**以头文件为准**。

---

## 目录

1. [概述与阅读指南](#1-概述与阅读指南)
2. [快速上手](#2-快速上手)
3. [命名与全局约定](#3-命名与全局约定)
4. [头文件与依赖层次](#4-头文件与依赖层次)
5. [类型系统（`robotype.h`）](#5-类型系统robotypeh)
6. [连杆模型（`RoboLink`）](#6-连杆模型robolink)
7. [标准 DH → MDH 转换（`StandardDhLink` / `form_sdh`）](#7-标准-dh--mdh-转换standarddhlink--form_sdh)
8. [机器人模型（`RoboChain`）](#8-机器人模型robochain)
9. [算法层与可替换设计（`robokinematic.hpp`）](#9-算法层与可替换设计robokinematichpp)
10. [数学工具（`robomath.hpp`）](#10-数学工具robomathhpp)
11. [张量工具（`robotensor.hpp`）](#11-张量工具robotensorhpp)
12. [占位与规划模块](#12-占位与规划模块)
13. [异常参考表](#13-异常参考表)
14. [单位与量纲总表](#14-单位与量纲总表)
15. [常见用法模式（Cookbook）](#15-常见用法模式cookbook)
16. [快速索引](#16-快速索引)
17. [相关文档](#17-相关文档)

---

## 1. 概述与阅读指南

### 1.1 本文覆盖什么

本文完整覆盖 robospace **当前已实现**的全部公开接口：

| 层 | 头文件 | 覆盖内容 |
| --- | --- | --- |
| 类型层 | `robotype.h` | `AngleUnit`、`ChainTopology`、`DYNAMIC`、`CPt`/`JPt`/`VecX`/`MatX` |
| 数学层 | `robomath.hpp` | 角度换算、欧拉角/旋转矩阵/四元数/齐次变换互转、`itform`、`rank`、`pinv` |
| 模型层 | `robolink.hpp` | `JointType`、`RoboLink`、`StandardDhLink`、`form_sdh` |
| 模型层 | `robochain.hpp` | `RoboChain`（模型 + 关节状态 + 算法虚接口 + 变换缓存）、`RoboSpace`（空占位） |
| 算法层 | `robokinematic.hpp` | `kinematic_impl::tr/jacob/ik` 及内部工具 |
| 张量层 | `robotensor.hpp` | `kron`、`vecmat` |
| 聚合 | `robospace.h` | 仅 include，无定义 |

**明确不在覆盖范围内的（尚未实现）**：`robodynamic.hpp`（动力学）、`robointerp.hpp`（轨迹插值）、
`RoboClosedChain`（闭链/并联）、任意任务子空间（如平面位姿 `[x,y,φ]`）、浮动基座、关节弹性。
第 12 章会列出它们的**规划接口**并标注「尚未实现」。

### 1.2 两条阅读路径

- **首次使用（自顶向下）**：§2 快速上手 → §3 全局约定 → §4 头文件与 include 规则 → §8 `RoboChain` →
  按需跳 §6/§7/§10。§15 Cookbook 给出可直接抄改的完整模式。
- **查签名（自底向上）**：直接在 §16 快速索引里找接口名 → 跳到对应章节的接口卡片；异常行为直接查 §13；
  单位换算直接查 §14。

### 1.3 本文约定符号

| 符号 | 含义 |
| --- | --- |
| `FP` | 浮点标量类型模板参数，默认 `double`；出现在 `RoboLink`/`RoboChain` |
| `T` | 数学函数的标量类型模板参数，默认 `double` |
| `UNIT` | 角度单位模板参数，`robospace::AngleUnit::DEG`（默认）或 `RAD` |
| `TASK_DIM` | 任务空间维数，**只能是 3 或 6** |
| `LINK_NUM` | 关节/连杆数，≥ 1 |
| `N` | Eigen 向量/矩阵的编译期维数；第 5 章各处标注默认值 |
| `[min, max]` | 闭区间，端点包含在内 |
| `→` | 函数返回类型或变换方向 |
| `q` | 关节向量；**转动关节单位为 `UNIT`，移动关节单位为 mm**（混合单位向量） |
| `T(i-1, i)` | 由连杆 `i` 描述的相邻坐标系齐次变换 |
| `(默认值)` | 参数表中括号内为该参数的默认值 |
| `adv` | 高级接口（属算法层使用，见 §8.9） |

---

## 2. 快速上手

### 2.1 环境

- 编译器：支持 C++20 的 g++/clang++（示例用 g++）。
- 依赖：Eigen，随库放在 `3rd/Eigen`，无需另行安装。
- 本库 **header-only**，无需链接任何库文件，只要 include 路径正确。

编译命令（在仓库根目录执行，`-I.` 供 `#include "robospace/..."`，`-I3rd` 供 Eigen）：

```bash
g++ -std=c++20 -O2 -I. -I3rd your_program.cpp -o your_program
```

### 2.2 最小可运行示例（2R 平面臂，位置任务）

> **为什么是「2R + 1 个锁死工具连杆」？** 在 MDH 下，末端坐标系的原点**总是落在最后一个关节的轴线上**，
> 所以最后一个转动关节对位置没有贡献（其位置雅可比列恒为 0）。要让末端离开末关节轴线，必须追加一个
> `qlim = {0, 0}` 的**锁死工具连杆**。这是本库最常见的建模套路，详见 §8.8 与 §15.5。

```cpp
#include <iostream>
#include <vector>

#include "robospace/robokinematic.hpp"   // 只要运动学就包含这一个（它已包含 robochain.hpp）

namespace rbs = robospace;

int main()
{
    // MDH 单段变换: T(i-1, i) = Rx(alpha) * Dx(a) * Rz(theta) * Dz(d)
    std::vector<rbs::RoboLink<double>> links = {
        { "L1", 0.0,   0.0, 0.0, 0.0, 0.0, { -180.0, 180.0 }, rbs::JointType::REVOLUTE }, // 转动 q1
        { "L2", 0.0, 300.0, 0.0, 0.0, 0.0, { -180.0, 180.0 }, rbs::JointType::REVOLUTE }, // 转动 q2
        { "T",  0.0, 250.0, 0.0, 0.0, 0.0, {    0.0,   0.0 }, rbs::JointType::REVOLUTE }, // 锁死工具连杆
    };
    rbs::RoboChain<3, 3, double, rbs::AngleUnit::DEG> arm("planar2r", links);

    const rbs::VecX<3, double> q(30.0, 45.0, 0.0);

    // 正运动学：TASK_DIM = 3，但 fk() 仍返回完整 6 维位姿 [x, y, z, rx, ry, rz]
    const rbs::CPt<double> pose = arm.fk(q, /*settr=*/true);
    std::cout << "pose = " << pose.transpose() << "\n";

    // 位置雅可比 (3 x 3)；转动关节列为 mm/rad
    std::cout << "J =\n" << arm.jacob(q) << "\n";

    // 逆运动学：局部数值解（阻尼最小二乘 + 信赖域 + 回溯线搜索）
    const rbs::VecX<3, double> target(324.5, 391.5, 0.0);
    const rbs::VecX<3, double> qi = arm.ik(target, rbs::VecX<3, double>(10.0, 20.0, 0.0), 1e-9, 500);
    std::cout << "ik = " << qi.transpose() << "\n";
    std::cout << "position error = " << (arm.fk(qi).head<3>() - target).norm() << " mm\n";
    return 0;
}
```

实测输出（`/tmp/api_doc_examples.cpp` 中的等价片段）：

```text
pose [x,y,z,rx,ry,rz] = 324.5124 391.4815 0.0000 0.0000 -0.0000 75.0000
J (3x3, mm/rad) =
-391.481 -241.481    0.000
 324.512   64.705    0.000
   0.000    0.000    0.000
rank(J) = 2 (column 3 is zero: T is locked)
IK q = 30.0040 44.9965 0.0000
IK position error (mm) = 1.608e-13
```

### 2.3 最小可运行示例（6R 位姿任务）

```cpp
#include <iostream>
#include <vector>

#include "robospace/robokinematic.hpp"

namespace rbs = robospace;

int main()
{
    std::vector<rbs::RoboLink<double>> links = {
        { "L1",  0.0, 0.0, 100.0, 0.0, 0.0, { -360.0, 360.0 }, rbs::JointType::REVOLUTE },
        { "L2", 90.0, 0.0,   0.0, 0.0, 0.0, { -360.0, 360.0 }, rbs::JointType::REVOLUTE },
        { "L3",-90.0, 0.0, 300.0, 0.0, 0.0, { -360.0, 360.0 }, rbs::JointType::REVOLUTE },
        { "L4", 90.0, 0.0,   0.0, 0.0, 0.0, { -360.0, 360.0 }, rbs::JointType::REVOLUTE },
        { "L5",-90.0, 0.0, 250.0, 0.0, 0.0, { -360.0, 360.0 }, rbs::JointType::REVOLUTE },
        { "L6", 90.0, 0.0,   0.0, 0.0, 0.0, { -360.0, 360.0 }, rbs::JointType::REVOLUTE },
    };
    rbs::RoboChain<6, 6, double, rbs::AngleUnit::DEG> arm("arm6", links);

    const rbs::VecX<6, double> q = { 10.0, -20.0, 30.0, -40.0, 50.0, -60.0 };
    const rbs::CPt<double> pose = arm.fk(q, true);

    const rbs::MatX<6, 6, double> J      = arm.jacob(q);
    const rbs::MatX<6, 6, double> Jpinv  = arm.pinvjacob(q);   // = pinv(J)
    const rbs::VecX<6, double>    q_ik   = arm.ik(pose, rbs::VecX<6, double>::Zero(), 1e-9, 2000);

    std::cout << "pose     = " << pose.transpose() << "\n";
    std::cout << "rank(J)  = " << rbs::rank(J) << "\n";
    std::cout << "ik       = " << q_ik.transpose() << "\n";
    return 0;
}
```

实测输出（验证程序中的等价片段，打印更完整）：

```text
initialized = true, task_dim = 6, link_num = 6
pose = 280.3884 131.0280 514.2712 -173.5511 41.3055 176.4130
rank(J) = 6, dim = 6x6
max|J*Jpinv - I| = 8.898e-14
IK q = 10.0000 -20.0000 30.0000 -40.0000 50.0000 -60.0000
IK joint error = -0.0000000002 0.0000000000 0.0000000003 -0.0000000000 -0.0000000002 0.0000000001
```

### 2.4 本文示例的公共前置代码与验证方式

§2.2 / §2.3 是**完整可编译**的最小程序；§6 之后的片段为突出接口只给出相关几行，它们都假定下面这段
**公共前置**（建模工厂函数 + 共享对象）已经存在：

```cpp
#include <iostream>
#include <vector>

#include "robospace/robospace.h"

namespace rbs = robospace;
using rbs::AngleUnit;
using rbs::JointType;

// 6R arm, the table of §2.3
std::vector<rbs::RoboLink<double>> arm6Links()
{
    return {
        { "L1", 0.0, 0.0, 100.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
        { "L2", 90.0, 0.0, 0.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
        { "L3", -90.0, 0.0, 300.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
        { "L4", 90.0, 0.0, 0.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
        { "L5", -90.0, 0.0, 250.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
        { "L6", 90.0, 0.0, 0.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
    };
}

// models from demo/demo_models.h (real robots); these two are illustrative teaching tables
std::vector<rbs::RoboLink<double>> arm3rLinks()
{
    return {
        { "L1", 0.0, 0.0, 100.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
        { "L2", 90.0, 0.0, 0.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
        { "L3", -90.0, 0.0, 300.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
    };
}

std::vector<rbs::RoboLink<double>> rrpLinks()
{
    return {
        { "L1", 0.0, 0.0, 100.0, 0.0, 0.0, { -180.0, 180.0 }, JointType::REVOLUTE },
        { "L2", 0.0, 300.0, 0.0, 0.0, 0.0, { -180.0, 180.0 }, JointType::REVOLUTE },
        { "L3", 0.0, 250.0, 0.0, 0.0, 0.0, { 0.0, 500.0 }, JointType::PRISMATIC },
    };
}

// shared objects referenced by the fragments of §8, §9 and §15
rbs::RoboChain<6, 6, double, AngleUnit::DEG> arm("arm6", arm6Links());
const rbs::VecX<6, double> q = { 10.0, -20.0, 30.0, -40.0, 50.0, -60.0 };
rbs::RoboChain<3, 3, double, AngleUnit::DEG> rrp("rrp", rrpLinks());
const rbs::VecX<3, double> qr = { 30.0, -45.0, 120.0 };
```

本文全部示例（含上述前置）集中在一个翻译单元中编译运行（该文件仅为验证用，**不入库**），命令：

```bash
cd /home/luoqi/work/robospace
g++ -std=c++20 -O2 -I. -I3rd /tmp/api_doc_examples.cpp -o /tmp/api_doc_examples && /tmp/api_doc_examples
```

### 2.5 常见首编译错误

| 现象 | 原因 | 处理 |
| --- | --- | --- |
| `static assertion failed: TASK_DIM must be 3 ... or 6` | `RoboChain` 的第一个模板实参不是 3/6 | 改成 3 或 6 |
| `... undefined reference to ... kinematic_impl::tr<...>` | 只 include 了 `robochain.hpp`，且在链接时用到了算法体 | 在**某个** TU 里 `#include "robospace/robokinematic.hpp"`（或 `robospace.h`） |
| `no matching function for call to 'tr()'` | 派生类覆写了 `tr(q, j0, j1)`，把无参缓存 getter `tr()` 遮蔽了 | 在派生类里加 `using Base::tr;`（见 §9.2） |
| `YOU_TRIED_CALLING_A_VECTOR_METHOD_ON_A_MATRIX` | 对矩阵误用 `dot()` 等向量方法 | 用 `A.cwiseProduct(B).sum()` / `A.cwiseAbs().maxCoeff()` 等 |

---

## 3. 命名与全局约定

### 3.1 命名规则

| 类别 | 规则 | 例子 |
| --- | --- | --- |
| 函数 / 方法 | 全小写 + 下划线 | `form_sdh`、`pinvjacob`、`dh_terms`、`check_joints`、`deg2rad` |
| 类型 / 类 / 模板 | PascalCase（缩写词保持大写） | `RoboChain`、`RoboLink`、`StandardDhLink`、`JointType`、`VecX` |
| 枚举值 | 全大写 | `AngleUnit::DEG`、`JointType::REVOLUTE`、`ChainTopology::SERIAL` |
| 编译期常量 / `constexpr` 成员 | 小写 `k` 前缀 | `kPi`、`kMaxRotationStep` |
| 静态 `constexpr` 特征 | 小写下划线 | `task_dim`、`link_num`、`unit`、`topology` |
| 私有成员 | 尾随下划线 | `links_`、`q_`、`T_`、`qlim_` |
| 命名空间 | 全小写；业内惯用别名 `rbs` | `robospace`、`robospace::detail`、`robospace::kinematic_impl` |
| 头文件 | `.h`（类型定义）/ `.hpp`（实现） | `robotype.h`、`robochain.hpp` |

### 3.2 单位与量纲（最重要的全局约定）

- **长度恒为 mm**：`a`、`d`、移动关节的 `offset/qlim/q`、位姿的 `x/y/z`、雅可比线速度行。
- **角度用 `UNIT`**：`alpha`、`theta`、转动关节的 `offset/qlim/q`、位姿的 `rx/ry/rz`。
  `UNIT` 是 `RoboChain`/`RoboLink` 的模板参数，默认 `DEG`。
- **内部一律以弧度存储角度**（`RoboLink` 私有成员 `alpha_/theta_/offset_/qlim_/q_`），访问器按传入
  `AngleUnit` 换算呈现；移动关节的量始终以 mm 存取，与 `UNIT` 无关。
- **关节向量是混合单位**：一个 `VecX<LINK_NUM, FP>` 里，转动关节分量单位 `UNIT`，移动关节分量单位 mm。
- **雅可比列是「每关节单位」**：转动关节列 = mm/rad（线速度）与无量纲（角速度）；移动关节列 = mm/mm
  （线速度，即为世界系单位方向）与 0（角速度）。
- 完整逐接口单位表见 §14。

### 3.3 坐标系与 MDH 约定

本库采用**改进 DH（Craig）**约定，相邻坐标系变换为：

$$
T(i-1,\,i) \;=\; Rx(\alpha)\;Dx(a)\;Rz(\theta)\;Dz(d)
$$

其中参数语义（与 `RoboLink` 访问器一一对应）：

| 参数 | 含义 | 单位 |
| --- | --- | --- |
| `alpha` | 绕 $x_{i-1}$ 从 $z_{i-1}$ 转到 $z_i$ 的角 | `UNIT` |
| `a` | 沿 $x_{i-1}$ 从 $z_{i-1}$ 平移到 $z_i$ 的距离 | mm |
| `theta` | 绕 $z_i$ 从 $x_{i-1}$ 转到 $x_i$ 的角 | `UNIT` |
| `d` | 沿 $z_i$ 从 $x_{i-1}$ 平移到 $x_i$ 的距离 | mm |

关节变量：**转动关节为 `theta`，移动关节为 `d`**。实际代入值为

$$
\text{转动}: \theta = q + \theta_{const} + \text{offset},\quad d = d_{const}
\qquad\qquad
\text{移动}: \theta = \theta_{const},\quad d = q + d_{const} + \text{offset}
$$

推导与几何解释见 `doc/02-改进DH参数与正运动学.md`。坐标系原点位置、世界系、位姿向量
$[x,y,z,r_x,r_y,r_z]$ 的约定见 `doc/01`、`doc/03`。

### 3.4 模板参数总览

| 模板参数 | 出现在 | 取值 | 默认 |
| --- | --- | --- | --- |
| `TASK_DIM` | `RoboChain` | 3 或 6 | 无（必填） |
| `LINK_NUM` | `RoboChain` | ≥ 1 的整数 | 无（必填） |
| `FP` | `RoboLink`、`RoboChain`、`StandardDhLink`、`form_sdh` | 浮点类型 | `double` |
| `UNIT` | `RoboLink`、`RoboChain`、`form_sdh` | `AngleUnit::DEG` / `RAD` | `AngleUnit::DEG` |
| `T` | `robomath` 各函数 | 浮点类型 | `double` |
| `N` | `VecX`/`JPt`/`deg2rad` 向量重载 | 编译期维数 | `DYNAMIC`（`VecX`）/ 必填（`JPt`） |
| `ROWS`,`COLS` | `MatX` | 编译期维数 | 均 `DYNAMIC` |

编译期约束（`robochain.hpp` 内 `static_assert`）：

```cpp
static_assert(LINK_NUM > 0, "LINK_NUM must be greater than 0");
static_assert(TASK_DIM == 3 || TASK_DIM == 6,
              "TASK_DIM must be 3 (position task [x, y, z]) or 6 (pose task [x, y, z, rx, ry, rz])");
```

### 3.5 异常三分类与处理范式

库内**不使用错误码**，全部通过异常报告（`<stdexcept>`）：

| 异常类型 | 语义 | 典型触发 |
| --- | --- | --- |
| `std::logic_error` | **编程错误**：对象状态不满足前置条件（最常见是「机器人尚未 `create`」） | 未初始化就调用 `fk`/`jacob`/`joints` 等 |
| `std::invalid_argument` | **参数错误**：传入的数值/配置越界或非法 | 关节超限、`qlim` 上下界颠倒、空 DH 表、非法欧拉顺序、`tol ≤ 0` |
| `std::runtime_error` | **运行结果错误**：合法输入但算法无法给出满足要求的解 | IK 未收敛 |

推荐的健壮调用范式：

```cpp
try {
    const auto qi = arm.ik(target, q0, 1e-9, 2000);
    // 只有收敛才会走到这里
} catch(const std::invalid_argument &e) {   // 参数/初值问题：修代码
    std::cerr << "bad argument: " << e.what() << "\n";
} catch(const std::logic_error &e) {        // 状态问题：先 create
    std::cerr << "bad state: " << e.what() << "\n";
} catch(const std::runtime_error &e) {      // 数值问题：换初值/放宽 tol/判可达性
    std::cerr << "no solution: " << e.what() << "\n";
}
```

注意标准库异常层次：`std::invalid_argument` **派生自** `std::logic_error`，而 `std::runtime_error` 与
`std::logic_error` 是**并列分支**（都直接派生自 `std::exception`）。因此 `catch(std::invalid_argument)` 必须
写在 `catch(std::logic_error)` **之前**，否则前者会被后者一并吞掉；`runtime_error` 的 `catch` 位置不受此约束。

### 3.6 线程安全与状态缓存

- `RoboChain` **不是线程安全的**：它内部持有可变状态——各 `RoboLink` 的 `q_`，以及变换缓存 `T_`。
  `fk(q, true)`、`jacob(q, true)`、`ik(...)`（内部用 `settr = true`）都会写缓存，因此**同一个实例不能
  被多个线程并发调用算法接口**。
- 只读接口（`name()`、`links()`、`initialized()`、`tr()` getter、模板特征）不修改状态，可并发读。
- **只读的纯算法接口并不存在**：`fk`/`jacob`/`ik` 都是非 `const`（`tr(q, ...)` 虽为 `const`，但如果
  走 `settr` 语义的缓存写入只发生在 `fk`/`jacob` 里）。多线程场景请**每线程各持一个 `RoboChain` 实例**，
  或在外层加锁。
- 变换缓存 `T_` 默认初始化为单位阵；`create()` 会把它重置为单位阵。

---

## 4. 头文件与依赖层次

### 4.1 分层依赖图

```mermaid
graph TD
    ROBO["robospace.h<br/>聚合头（仅 include，无定义）"]
    KIN["robokinematic.hpp<br/>算法层：FK / 雅可比 / IK 实现"]
    CHAIN["robochain.hpp<br/>核心：模型 + 关节状态 + 算法虚接口 + 缓存"]
    LINK["robolink.hpp<br/>连杆：RoboLink / StandardDhLink / form_sdh"]
    MATH["robomath.hpp<br/>数学：角度 / 姿态 / 秩 / 伪逆"]
    TYPE["robotype.h<br/>基础类型与别名"]
    TENSOR["robotensor.hpp<br/>张量：kron / vecmat"]
    DYN["robodynamic.hpp<br/>动力学占位（尚未实现）"]
    INTERP["robointerp.hpp<br/>插值占位（尚未实现）"]
    EIGEN["3rd/Eigen"]

    ROBO --> KIN
    ROBO --> CHAIN
    ROBO --> LINK
    ROBO --> MATH
    ROBO --> TYPE
    ROBO --> TENSOR
    ROBO --> DYN
    ROBO --> INTERP
    KIN --> CHAIN
    CHAIN --> LINK
    CHAIN --> MATH
    LINK --> MATH
    MATH --> TYPE
    TENSOR --> TYPE
    DYN --> KIN
    INTERP --> MATH
    TYPE --> EIGEN
    MATH --> EIGEN
```

### 4.2 各头文件内容与 include 时机

| 头文件 | 提供了什么 | 何时需要 include |
| --- | --- | --- |
| `robospace/robotype.h` | `AngleUnit`、`ChainTopology`、`DYNAMIC`、`CPt/JPt/VecX/MatX` | 只用到别名/枚举时；通常由其它头间接带入 |
| `robospace/robomath.hpp` | 角度换算、欧拉/四元数/齐次互转、`itform`、`rank`、`pinv` | 需要姿态换算或伪逆/判秩 |
| `robospace/robolink.hpp` | `JointType`、`RoboLink`、`StandardDhLink`、`form_sdh` | 需要单独构造/转换连杆，或做标准 DH 转换 |
| `robospace/robochain.hpp` | `RoboChain`、`RoboSpace`、虚接口、`kinematic_impl` **声明** | 只需要定义机器人/读写状态，或在派生类中覆写 |
| `robospace/robokinematic.hpp` | `kinematic_impl::tr/jacob/ik` **定义** + 内部工具 | **任何调用 `tr/fk/jacob/pinvjacob/ik` 的程序** |
| `robospace/robotensor.hpp` | `kron`、`vecmat` | 手眼标定/张量展开 |
| `robospace/robodynamic.hpp` | 规划中的动力学接口（**未实现**） | 仅阅读，当前无可用内容 |
| `robospace/robointerp.hpp` | 空（**未实现**） | 仅阅读 |
| `robospace/robospace.h` | 聚合以上全部 | 想要全量能力、不介意编译时间 |

### 4.3 包含规则（是坑，务必读）

1. **只要运动学**：`#include "robospace/robokinematic.hpp"` 即可（它已包含 `robochain.hpp`、`robomath.hpp`、`robotype.h`）。
2. **一次全量**：`#include "robospace/robospace.h"`。
3. **只包含 `robochain.hpp` 的能力边界**：可以**定义/构造机器人、读写关节状态与偏移、查询拓扑与连杆、
   读取 `dh_terms`/`dh_matrix`、读取变换缓存**——因为这些都是内联在头文件里的具体成员。
4. **但任何要链接成可执行文件的程序，都必须在某个 TU 里包含 `robokinematic.hpp`**。原因：`RoboChain` 的
   算法成员（`tr/fk/jacob/pinvjacob/ik`）是虚函数，其转发体会实例化 `kinematic_impl` 模板；**即使你只是
   构造一个 `RoboChain` 并链接**，编译器也会为该多态类生成虚表，虚表指向这些转发体，从而需要 `kinematic_impl`
   的定义。只含 `robochain.hpp` 会在**链接期**报未定义引用（不是编译期）。
5. `robospace.h` 本身**不含任何定义**，纯聚合。

---

## 5. 类型系统（`robotype.h`）

命名空间 `robospace`（惯用别名 `namespace rbs = robospace;`）。文件依赖 `<Eigen/Dense>`、`<Eigen/Geometry>`。

| 名称 | 定义 | 说明 |
| --- | --- | --- |
| `AngleUnit` | `enum class { DEG, RAD }` | 角度单位标签；作为 `RoboLink`/`RoboChain`/`form_sdh` 的模板参数 |
| `ChainTopology` | `enum class { SERIAL, CLOSED }` | 链拓扑标签；`RoboChain::topology == SERIAL`，`CLOSED` 为闭链预留（未实现） |
| `DYNAMIC` | `const int = -1` | 动态维数标记，与 `Eigen::Dynamic` 取值一致；**建议只在本库别名里用，不与 `Eigen::Dynamic` 混用** |
| `CPt<FP = double>` | `Eigen::Vector<FP, 6>` | 笛卡尔位姿向量 $[x,y,z,r_x,r_y,r_z]$（列向量） |
| `JPt<N, FP = double>` | `Eigen::Vector<FP, N>` | $N$ 维关节向量（**编译期固定**） |
| `VecX<N = DYNAMIC, FP = double>` | `Eigen::Vector<FP, N>` | 通用向量；`VecX<>` 即动态 `double` 向量 |
| `MatX<ROWS = DYNAMIC, COLS = DYNAMIC, FP = double>` | `Eigen::Matrix<FP, ROWS, COLS>` | 通用矩阵；`MatX<>` 即动态 `double` 矩阵 |

### 5.1 用法示例与实测

```cpp
#include "robospace/robotype.h"
namespace rbs = robospace;

std::cout << "DYNAMIC = " << rbs::DYNAMIC << "\n";                                  // -1

rbs::VecX<> v(3);                        // 动态大小 double 向量
v << 1.0, 2.0, 3.0;
rbs::MatX<> M(2, 2);                     // 动态大小 double 矩阵
M.setIdentity();
rbs::JPt<4> jp;                          // 固定 4 维 double 向量

rbs::CPt<double> pose;                   // = Eigen::Vector<double, 6>
```

实测输出：

```text
DYNAMIC = -1
VecX<> size = 3, MatX<> = 2x2, JPt<4> size = 4
```

**注意**：`VecX`/`MatX` 的 `T` 参数排在维数**之后**（`VecX<N, T>`）；这与常见写法 `Vector<T,N>` 相反，
写自定义模板参数时应留意。

---

## 6. 连杆模型（`RoboLink`）

`template<typename FP = double, AngleUnit UNIT = AngleUnit::DEG> class RoboLink`

一个 `RoboLink` 描述**一个关节 + 它到前一坐标系的固定几何**。它把「DH 常量」与「关节状态」**分开存储**：
常量构造后只读，状态通过 `q()`/`q(v)` 读写，两者互不覆盖。类有虚析构（可多态使用）。

### 6.1 构造与重置

| 接口 | 签名 | 说明 |
| --- | --- | --- |
| 默认构造 | `RoboLink()` | 全零：`alpha=a=d=theta=offset=q=0`，`qlim={0,0}`，`jtype=REVOLUTE`，`name=""` |
| 构造 | `RoboLink(std::string name, FP alpha, FP a, FP d, FP theta, FP offset, VecX<2,FP> qlim, JointType type)` | 内部调用 `create(...)` |
| 重置 | `void create(const std::string& name, FP alpha, FP a, FP d, FP theta, FP offset, const VecX<2,FP>& qlim, JointType type)` | 重设全部常量；并把关节状态初始化为 **限位内最接近 0 的值**：`q_ = clip(0, qlim_)` |

`create` 的异常：`qlim(0) > qlim(1)` → `std::invalid_argument`（消息见 §13）。

参数语义（**关键**）：

| 参数 | 含义 | 单位 | 备注 |
| --- | --- | --- | --- |
| `name` | 连杆名 | — | 由 `form_sdh` 生成时形如 `"L1"…"Ln"` |
| `alpha` | 绕 $x_{i-1}$ 的扭转角 | `UNIT` | 内部按 rad 存储 |
| `a` | 沿 $x_{i-1}$ 的公垂线长度 | mm | |
| `d` | 沿 $z_i$ 的偏置 | mm | 转动关节时为常量；移动关节时是**常量部分** |
| `theta` | 绕 $z_i$ 的转角 | `UNIT` | 转动关节时为**常量部分**；移动关节时为常量 |
| `offset` | **零位偏移** | `UNIT`(转动) / mm(移动) | 加在关节变量上（见 §3.3 公式） |
| `qlim` | 关节限位 `[min, max]` | `UNIT`(转动) / mm(移动) | 严格区间，不环绕 |
| `type` | `JointType::REVOLUTE` / `PRISMATIC` | — | 决定关节变量是 `theta` 还是 `d` |

### 6.2 读访问器

| 接口 | 签名 | 单位 / 默认 | 说明 |
| --- | --- | --- | --- |
| `name` | `const std::string& name() const` | — | 连杆名 |
| `alpha` | `FP alpha(AngleUnit unit = UNIT) const` | `UNIT` | DH 扭转角 |
| `a` | `FP a() const` | mm | 公垂线长度 |
| `d` | `FP d() const` | mm | **与关节状态无关**的常量部分 |
| `theta` | `FP theta(AngleUnit unit = UNIT) const` | `UNIT` | **与关节状态无关**的常量部分 |
| `offset` | `FP offset(AngleUnit unit = UNIT) const` | `UNIT`(转动)/mm(移动) | 零位偏移 |
| `qlim` | `VecX<2,FP> qlim(AngleUnit unit = UNIT) const` | `UNIT`(转动)/mm(移动) | `[min, max]` |
| `q` | `FP q(AngleUnit unit = UNIT) const` | `UNIT`(转动)/mm(移动) | 关节状态 |
| `jtype` | `JointType jtype() const` | — | 关节类型 |

> 对**移动关节**，`alpha()`/`theta()` 仍按角度（`UNIT`）返回，而 `d()/q()/offset()/qlim()` 一律为 mm；
> 传入的 `unit` 参数对移动关节的量**被忽略**。

### 6.3 写访问器 / 修改器

| 接口 | 签名 | 异常 | 说明 |
| --- | --- | --- | --- |
| `offset` | `void offset(FP offset, AngleUnit unit = UNIT)` | — | 设零位偏移（转动按 `unit` 换算；移动按 mm） |
| `qlim` | `void qlim(const VecX<2,FP>& qlim, AngleUnit unit = UNIT)` | 下界 > 上界 → `std::invalid_argument` | 设限位，并**立即把当前 `q` 重新 clip 进新限位** |
| `q` | `void q(FP q, AngleUnit unit = UNIT)` | 超限 → `std::invalid_argument` | 设关节状态|
| `jtype` | `void jtype(JointType type)` | — | 改关节类型（**不会**重新解释已存的 `offset_/q_`，慎用） |

### 6.4 「关节常量 / 零位偏移」的四种组合

`theta`(常量) 与 `offset` 都作用于转动角，但语义不同，可同时非零。四种典型用法：

| 场景 | `theta` | `offset` | 实际转动角 `θ` | 用途 |
| --- | --- | --- | --- | --- |
| 纯净连杆 | 0 | 0 | `q` | 关节零位就在坐标系对齐处 |
| 机械零位与 DH 零位不同 | 0 | `Δ` | `q + Δ` | 装配零位偏移（最常用） |
| DH 表自带常角 | `θ₀` | 0 | `q + θ₀` | `form_sdh` 转换来的表里 `theta` 常非零 |
| 两者叠加 | `θ₀` | `Δ` | `q + θ₀ + Δ` | 兼有 |

移动关节对应地：`d = q + d_{const} + offset`，其中 `d_{const}` 来自构造参数的 `d`。

### 6.5 示例与实测输出

```cpp
#include "robospace/robolink.hpp"
namespace rbs = robospace;
using rbs::JointType;

rbs::RoboLink<double, rbs::AngleUnit::DEG> link(
        "joint1", /*alpha=*/90.0, /*a=*/120.0, /*d=*/50.0, /*theta=*/30.0,
        /*offset=*/5.0, /*qlim=*/{ -180.0, 180.0 }, JointType::REVOLUTE);

link.q(120.0);                          // 120 deg
link.offset(10.0);                      // 10 deg
link.qlim({ 0.0, 60.0 });               // 当前 q 被重新 clip 到 60 deg

rbs::RoboLink<double, rbs::AngleUnit::DEG> pri(
        "slider", 0.0, 0.0, 0.0, 0.0, /*offset=*/10.0, { 0.0, 500.0 }, JointType::PRISMATIC);
pri.q(123.4);                           // 单位 mm
```

实测输出：

```text
name   = joint1
alpha  = 90.0000000000 deg = 1.5707963268 rad
a      = 120.0000000000 mm
d      = 50.0000000000 mm
theta  = 30.0000000000 deg (constant part)
offset = 5.0000000000 deg
qlim   = -180.0000 180.0000
initial q = 0.0000 deg (clipped 0 into qlim)
jtype  = REVOLUTE
after q(120): q = 120.0000 deg / 2.0944 rad
after offset(10): offset = 10.0000 deg
q(450) -> invalid_argument: joint value is out of qlim range
after qlim({0,60}): q = 60.0000 deg (re-clipped)
qlim({90,-90}) -> invalid_argument: qlim: lower bound must not be greater than upper bound
prismatic q = 123.4000 mm, offset = 10.0000 mm
```

### 6.6 注意事项

1. **限位是严格闭区间，不做角度环绕**：`±180°` 限位下 `450°` 会被 `q(450)` 直接拒绝（见实测）。
   连续回转关节请把 `qlim` 设得足够宽（如 `±1e9` 或 `±infinity`）。
2. **`qlim(lim)` 会修改已存状态**：设窄限位时当前 `q` 会被 clip（实测 `120° → qlim{0,60} → 60°`）。
   若想让「改限位」不静默改状态，请改限位后显式重设 `q`。
3. **`jtype(type)` 只改类型标签**，不会把已存的 `offset_`/`q_` 从角度重解释成 mm（或反之），也不会重新校验；
   运行中切换关节类型的场景请自行处理数值一致性。
4. `theta()`/`offset()` 有单位参数，`d()`/`a()` 没有（恒为 mm）。
5. 源码里 `theta()` 上方有一条注释称「对转动关节 DH 的 theta 恒为 0」——**该注释不准确**：`theta()`
   返回的是常量部分，`form_sdh` 转换得到的表里它常非零（实测 `theta = 30 deg`）。以行为为准。

---

## 7. 标准 DH → MDH 转换（`StandardDhLink` / `form_sdh`）

### 7.1 `StandardDhLink<FP = double>`

标准（原始）DH 表的**一行**（一个关节一行），字段语义与 `RoboLink` 对齐，按文献原样填写即可：

| 字段 | 类型 | 单位 | 含义 |
| --- | --- | --- | --- |
| `theta` | `FP` | `UNIT` | $\theta_i$ 的**常量部分**；转动关节再叠加关节变量 $q_i$ |
| `d` | `FP` | mm | $d_i$ 的**常量部分**；移动关节再叠加 $q_i$ |
| `a` | `FP` | mm | 本行公垂线长度 $a_i$ |
| `alpha` | `FP` | `UNIT` | 本行扭转角 $\alpha_i$ |

标准 DH 的原序为 $T(i-1,i)=Rz(\theta_i)\,Dz(d_i)\,Dx(a_i)\,Rx(\alpha_i)$。

### 7.2 `form_sdh`

```cpp
template<typename FP = double, AngleUnit UNIT = AngleUnit::DEG>
std::vector<RoboLink<FP, UNIT>>
form_sdh(const std::vector<StandardDhLink<FP>> &sdh,
         const std::vector<JointType>          &types,
         const std::vector<VecX<2, FP>>        &qlim,
         MatX<4, 4, FP> *base_bias = nullptr,     // 可选输出
         MatX<4, 4, FP> *tool_bias = nullptr);    // 可选输出
```

| 参数 | 类型 | 单位 | 说明 |
| --- | --- | --- | --- |
| `sdh` | `const std::vector<StandardDhLink<FP>>&` | — | 标准 DH 表，行 1 在前 |
| `types` | `const std::vector<JointType>&` | — | 每行关节类型，长度须等于 `sdh.size()` |
| `qlim` | `const std::vector<VecX<2,FP>>&` | `UNIT`(转动) / mm(移动) | 每行限位，长度须等于 `sdh.size()` |
| `base_bias` | `MatX<4,4,FP>*`（默认 `nullptr`） | — | 输出基座补偿；普通标准 DH 表为**单位阵** |
| `tool_bias` | `MatX<4,4,FP>*`（默认 `nullptr`） | — | 输出末端补偿 $E=Rx(\alpha_n)\,Dx(a_n)$ |

**返回值**：`std::vector<RoboLink<FP, UNIT>>`，长度与 `sdh` 相同，命名为 `"L1"…"Ln"`；`offset` 全为 0，
关节状态按限位初值初始化。

**异常**（`std::invalid_argument`）：

| 条件 | 消息 |
| --- | --- |
| `sdh` 为空 | `standard DH table must not be empty` |
| `types.size() != sdh.size()` | `joint type count must match the standard DH table size` |
| `qlim.size() != sdh.size()` | `joint limit count must match the standard DH table size` |
| `qlim` 某行下界 > 上界 | 由 `RoboLink` 构造抛出（`qlim: lower bound must not be greater than upper bound`） |

### 7.3 映射规则

两套约定描述**同一个积**，只是分组不同。因同一轴上的初等变换可交换（$Rx(\alpha)Dx(a)=Dx(a)Rx(\alpha)$），
标准 DH 的 $X_i=Dx(a_i)Rx(\alpha_i)$ 块可重排，得到：**(a, alpha) 整体下标后移一行**，关节量下标不变：

$$
\begin{aligned}
&\text{modified row } i:\quad \alpha'_{i-1}=\begin{cases}0 & i=1\\ \alpha_{i-1} & i>1\end{cases}
\qquad a'_{i-1}=\begin{cases}0 & i=1\\ a_{i-1} & i>1\end{cases}\\
&\phantom{\text{modified row } i:\quad} \theta'_i=\theta_i \qquad d'_i=d_i
\end{aligned}
$$

$$
\boxed{\;T_{sdh}(q) \;=\; B \cdot T_{mdh}(q) \cdot E\;},\qquad B=I,\quad E=Rx(\alpha_n)\,Dx(a_n)
$$

- **`base_bias`（B）恒为单位阵**。不存在任何常量基座补偿能把 $E^{-1}$ 挪到关节变换左侧，因此补偿**必然在末端侧**。
- **`tool_bias`（E）不可省略**。当末行 $a_n=\alpha_n=0$ 时 $E=I$（如 PUMA560、UR5）；否则忽略它会让末端
  位姿整体偏差约 $|a_n|$（实测漏用导致 **29.6 mm** 误差，见 `doc/08`）。

完整推导、数值证明与机型验证见 `doc/08-标准DH到改进DH的转换.md`。

### 7.4 示例（PUMA560）与实测输出

```cpp
#include "robospace/robolink.hpp"
namespace rbs = robospace;
using rbs::AngleUnit;
using rbs::JointType;

const std::vector<rbs::StandardDhLink<double>> table = {
    { 0.0, 0.0,    0.0,  90.0 },   // theta(deg), d(mm), a(mm), alpha(deg)
    { 0.0, 0.0,  431.8,   0.0 },
    { 0.0, 150.05, 20.3, -90.0 },
    { 0.0, 431.8,   0.0,  90.0 },
    { 0.0, 0.0,     0.0, -90.0 },
    { 0.0, 0.0,     0.0,   0.0 },
};
const std::vector<JointType> types(6, JointType::REVOLUTE);
const std::vector<rbs::VecX<2, double>> qlim(6, rbs::VecX<2, double>({ -180.0, 180.0 }));

rbs::MatX<4, 4, double> base_bias = rbs::MatX<4, 4, double>::Identity();
rbs::MatX<4, 4, double> tool_bias = rbs::MatX<4, 4, double>::Identity();
const std::vector<rbs::RoboLink<double>> links =
        rbs::form_sdh<double, AngleUnit::DEG>(table, types, qlim, &base_bias, &tool_bias);
```

实测输出（转换后的 MDH 表，(a, alpha) 整体后移一行，`theta`/`d` 留在本行）：

```text
converted links (name, alpha deg, a mm, d mm, theta deg):
  L1: alpha=   0.0, a=    0.00, d=    0.00, theta=0.00
  L2: alpha=  90.0, a=    0.00, d=    0.00, theta=0.00
  L3: alpha=   0.0, a=  431.80, d=  150.05, theta=0.00
  L4: alpha= -90.0, a=   20.30, d=  431.80, theta=0.00
  L5: alpha=  90.0, a=    0.00, d=    0.00, theta=0.00
  L6: alpha= -90.0, a=    0.00, d=    0.00, theta=0.00
base_bias = I ? true, tool_bias = I ? true
biased last row a_6=30, alpha_6=20 -> tool_bias translation = 30.00  0.00  0.00
  (ignore it and the tool frame is off by ~30 mm; see doc/08)
```

### 7.5 限制

- **仅支持「一行一关节」的标准 DH 表**，且关节量与 $(a,\alpha)$ 同行的机型。
- `base_bias` 恒为 `I`，不表达真正的基座安装变换；若机器人装在倾斜基座上，请自行左乘一个安装变换。
- 转换本身**不校验** `qlim` 语义（转动/移动单位不同需调用者保证）。
- 转换是可逆的（`T_sdh = I·T_mdh·E`），但反向（MDH → 标准 DH）**未提供**工具函数。

---

## 8. 机器人模型（`RoboChain`）

```cpp
template<int TASK_DIM, int LINK_NUM, typename FP = double, AngleUnit UNIT = AngleUnit::DEG>
class RoboChain;
```

`RoboChain` 是库的**核心**：它同时是「机器人定义」+「关节状态容器」+「运动学算法接口」+「变换缓存」。
算法体本身不在 `robochain.hpp`（那里只有转发），实现在 `robokinematic.hpp`（见 §9）。

### 8.1 模板参数与编译期约束

| 模板参数 | 约束 | 说明 |
| --- | --- | --- |
| `TASK_DIM` | `== 3` 或 `== 6` | 3 = 位置任务 $[x,y,z]$；6 = 位姿任务 $[x,y,z,r_x,r_y,r_z]$ |
| `LINK_NUM` | `> 0` | 关节/连杆数；冗余机器人取 `TASK_DIM < LINK_NUM` |
| `FP` | 浮点类型 | 默认 `double` |
| `UNIT` | `DEG`/`RAD` | 关节角单位，默认 `DEG` |

两个 `static_assert` 的报错文案见 §3.4（编译期硬报错）。

### 8.2 静态成员

| 成员 | 类型 | 值 / 含义 |
| --- | --- | --- |
| `topology` | `static constexpr ChainTopology` | 恒为 `ChainTopology::SERIAL`（本类只建模开链） |
| `task_dim` | `static constexpr int` | `= TASK_DIM` |
| `link_num` | `static constexpr int` | `= LINK_NUM` |
| `unit` | `static constexpr AngleUnit` | `= UNIT` |
| `Scalar` | 类型别名 | `= FP` |
| `JointVector` | 类型别名 | `= VecX<LINK_NUM, FP>` |
| `Pose` | 类型别名 | `= VecX<TASK_DIM, FP>` |
| `kMaxRotationStep` | `static constexpr FP` | `= 0.5`（rad）：IK 每次迭代转动关节的信赖域上限 |
| `kMaxTranslationStep` | `static constexpr FP` | `= 50`（mm）：IK 每次迭代移动关节的信任域上限 |

> `Scalar`/`task_dim`/`link_num`/`unit`/`kMaxRotationStep`/`kMaxTranslationStep` 会被算法层
> `kinematic_impl` 使用，**自定义算法也依赖这些名字**。

### 8.3 生命周期与查询

| 接口 | 签名 | 异常 | 说明 |
| --- | --- | --- | --- |
| 默认构造 | `RoboChain()` | — | 未初始化（`links_` 为空） |
| 构造 | `RoboChain(const std::string& name, const std::vector<RoboLink<FP,UNIT>>& links)` | 见下 | 转发 `create` |
| 创建/重置 | `void create(const std::string& name, const std::vector<RoboLink<FP,UNIT>>& links)` | `links.size() != LINK_NUM` → `std::invalid_argument("links size must be equal to LINK_NUM")` | 设置名字与连杆；**把变换缓存重置为单位阵** |
| 是否就绪 | `bool initialized() const` | — | `links_.size() == LINK_NUM` |
| 名字 | `const std::string& name() const` | — | |
| 连杆表 | `const std::vector<RoboLink<FP,UNIT>>& links() const` | — | 只读引用；`links()[i]` 访问第 i 个连杆的常量与状态 |

```cpp
rbs::RoboChain<6, 6, double> arm("arm6", arm6Links());
std::cout << arm.initialized() << " " << arm.name() << " " << arm.links()[0].name() << "\n";
// -> 1 arm6 L1
```

### 8.4 关节状态

| 接口 | 签名 | 异常 | 说明 |
| --- | --- | --- | --- |
| 写关节 | `void joints(const VecX<LINK_NUM,FP>& q)` | 未初始化 → `logic_error`；越限 → `invalid_argument`（消息含关节下标） | 逐关节写入 `links_[i].q(q(i), UNIT)` |
| 读关节 | `JPt<LINK_NUM,FP> joints() const` | 未初始化 → `logic_error` | 返回 `[q1..qn]`，转动单位 `UNIT`、移动单位 mm |
| 写偏移 | `void offsets(const VecX<LINK_NUM,FP>& offset)` | 未初始化 → `logic_error` | 写入各连杆零位偏移（**不校验范围**） |
| 读偏移 | `VecX<LINK_NUM,FP> offsets() const` | 未初始化 → `logic_error` | |

> `joints(q)` 会先 `check_joints(q)` 做**全量限位检查**（越限时抛的是**链**的消息，而不是 `RoboLink` 的
> `joint value is out of qlim range`）；若通过，再逐关节写入且每个 `RoboLink::q` 会再校验一次。

### 8.5 算法接口：`tr`（子链变换）

```cpp
virtual MatX<4, 4, FP> tr(const VecX<LINK_NUM,FP>& q,
                          int j_start = 0,
                          int j_end   = LINK_NUM) const;
```

| 参数 | 类型 | 默认 | 单位 | 说明 |
| --- | --- | --- | --- | --- |
| `q` | `const VecX<LINK_NUM,FP>&` | — | 转动 `UNIT` / 移动 mm | 关节向量 |
| `j_start` | `int` | `0` | — | 起始关节下标（含） |
| `j_end` | `int` | `LINK_NUM` | — | 结束关节下标（**不含**） |

**含义**：子链齐次变换 $T = T(j_{start},j_{start}+1)\cdots T(j_{end}-1,j_{end})$。

**返回**：`MatX<4,4,FP>` 齐次变换矩阵。

**异常**：未初始化 → `std::logic_error("RoboChain: links are not initialized")`；
索引非法（`j_start < 0 || j_end > LINK_NUM || j_start >= j_end`）→ `std::invalid_argument("j_start and j_end must be valid indices")`。

**注意（重要）**：这是**底层助手**：`q` 按原样使用，**不校验关节限位**（`fk/jacob/ik` 才校验），越界值会
静默产生一个变换。它同时也是**虚函数**，覆写它会改变 `fk` 所用的变换（见 §8.10 派发关系）。

```cpp
const rbs::MatX<4, 4, double> T03 = arm.tr(q, 0, 3);   // T(0,3)
std::cout << T03.block<3, 1>(0, 3).transpose() << " mm\n";
// 实测: 101.0472  17.8174 381.9078 mm
```

### 8.6 算法接口：`fk`（正运动学）

```cpp
virtual CPt<FP> fk(const VecX<LINK_NUM,FP>& q,
                   bool settr = false,
                   const std::string& order = "ZYX");
```

| 参数 | 类型 | 默认 | 说明 |
| --- | --- | --- | --- |
| `q` | `const VecX<LINK_NUM,FP>&` | — | 关节向量（转动 `UNIT` / 移动 mm） |
| `settr` | `bool` | `false` | 为 `true` 时把该位形的变换写入缓存 `T_` |
| `order` | `const std::string&` | `"ZYX"` | 姿态输出的欧拉角顺序；`fk` **始终**返回 6 维位姿，因此**无论 `TASK_DIM` 是 3 还是 6 都会用到并校验 `order`** |

**返回**：`CPt<FP>`，完整 6 维位姿 $[x,y,z,r_x,r_y,r_z]$（**即使 `TASK_DIM == 3` 也返回 6 维！**），
长度 mm，角度 `UNIT`。

**异常**：未初始化 → `logic_error`；关节越限 → `invalid_argument`；`order` 非法 →
`invalid_argument("Invalid euler angle order: " + order)`（**`TASK_DIM == 3` 也会校验**，实测：
`RoboChain<3,2>::fk` 传 `order="ABC"` 抛 `Invalid euler angle order: ABC`）。

**注意**：变换经**虚 `tr()`**取用，因此覆写 `tr` 会同时改变 `fk` 使用的变换。`settr = true` 写入的缓存
与 `tr(q,0,LINK_NUM)` 一致（`fk(q, true)` 后 `tr().isApprox(tr(q,0,n))` 为 `true`，实测）。

```cpp
const rbs::CPt<double> pose = arm.fk(q, /*settr=*/true, "ZYX");
// 实测 arm6 @ q={10,-20,30,-40,50,-60}: 280.3884 131.0280 514.2712 -173.5511 41.3055 176.4130
```

### 8.7 算法接口：`jacob` / `pinvjacob`

```cpp
virtual MatX<TASK_DIM, LINK_NUM, FP> jacob(const VecX<LINK_NUM,FP>& q,
                                           bool settr = false);

virtual MatX<LINK_NUM, TASK_DIM, FP>
pinvjacob(const VecX<LINK_NUM,FP>& q,
          FP eps = std::numeric_limits<FP>::epsilon(),
          bool settr = false);
```

`jacob` 参数：

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `q` | — | 关节向量 |
| `settr` | `false` | 为 `true` 时把该位形的变换写入缓存（**始终来自虚 `tr()`**） |

**返回**：几何雅可比，世界系 $J=[J_v;J_w]$：

- `TASK_DIM == 6` → `6 × LINK_NUM`；上 3 行为线速度行，下 3 行为角速度行。
- `TASK_DIM == 3` → `3 × LINK_NUM`，**只有线速度行**。

构造式：转动关节 $i$：$J_v = z_{i-1}\times(p_e-p_{i-1})$，$J_w = z_{i-1}$；
移动关节 $i$：$J_v = z_{i-1}$，$J_w = 0$（$z_{i-1}$/原点取自关节轴坐标系，世界系表达）。

量纲：线速度行对转动关节为 mm/rad、对移动关节为 mm/mm；角速度行对转动关节无量纲、对移动关节为 0。

**异常**：未初始化 → `logic_error`；关节越限 → `invalid_argument`。

**注意（关键）**：雅可比数值由**解析 MDH 算法**给出，**不经过虚 `tr()`**。因此「换模型」时必须
**同时覆写 `jacob`**；但 `settr = true` 写入缓存的变换**始终来自虚 `tr()`**，保证 `fk` 与 `jacob` 不会在
缓存里留下两个互相矛盾的变换。

`pinvjacob` 即 `pinv<FP>(jacob(q, settr), eps)`：

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `q` | — | 关节向量 |
| `eps` | `std::numeric_limits<FP>::epsilon()` | 伪逆的相对容差因子（语义见 §10.7） |
| `settr` | `false` | 同 `jacob` |

**返回**：`MatX<LINK_NUM, TASK_DIM, FP>`（即 $J^+$，维数 $n\times m$）。异常与 `jacob` 相同。

```cpp
const rbs::MatX<6, 6, double> J = arm.jacob(q);
const rbs::MatX<6, 6, double> Jp = arm.pinvjacob(q);
std::cout << rbs::rank(J) << "\n";                                          // 6
std::cout << (J * Jp - rbs::MatX<6,6,double>::Identity()).cwiseAbs().maxCoeff() << "\n"; // 8.898e-14
```

### 8.8 算法接口：`ik`（逆运动学，两个重载）

#### 重载 A：显式初值

```cpp
virtual VecX<LINK_NUM, FP> ik(const VecX<TASK_DIM,FP>& pt,
                              const JPt<LINK_NUM,FP>& q0,
                              FP tol = FP(1e-6),
                              int max_iter = 1000,
                              const std::string& order = "ZYX");
```

#### 重载 B：以当前关节状态为初值，可选回写

```cpp
virtual VecX<LINK_NUM, FP> ik(const VecX<TASK_DIM,FP>& pt,
                              FP tol = FP(1e-6),
                              int max_iter = 1000,
                              bool setj = false,
                              const std::string& order = "ZYX");
```

参数说明：

| 参数 | 类型 | 默认 | 单位 | 说明 |
| --- | --- | --- | --- | --- |
| `pt` | `VecX<TASK_DIM,FP>` | — | mm / `UNIT` | 目标：`TASK_DIM==3` 为 $[x,y,z]$；`TASK_DIM==6` 为 $[x,y,z,r_x,r_y,r_z]$（即 `CPt<FP>`） |
| `q0` | `JPt<LINK_NUM,FP>` | — | 转动 `UNIT`/移动 mm | 初值（仅重载 A） |
| `tol` | `FP` | `1e-6` | 与任务误差同量纲 | 任务误差向量 2-范数的收敛阈值；混合了 mm 与 rad（6 维任务） |
| `max_iter` | `int` | `1000` | — | 最大迭代次数 |
| `setj` | `bool` | `false` | — | 为 `true` 时把解回写到关节状态（`joints(q)`）（仅重载 B） |
| `order` | `const std::string&` | `"ZYX"` | — | 目标姿态的欧拉顺序；**仅 `TASK_DIM == 6` 才校验/生效** |

**返回**：`VecX<LINK_NUM,FP>` 关节解（转动 `UNIT` / 移动 mm）。

算法：**阻尼最小二乘 + 信赖域限幅 + 回溯线搜索**；姿态误差用旋转向量（轴角 log 映射），6 维任务对角度行
与角度误差做**特征长度行缩放**以平衡量纲（推导见 `doc/04`）。

**异常**：

| 条件 | 类型 | 消息 |
| --- | --- | --- |
| 未初始化 | `logic_error` | `RoboChain: links are not initialized` |
| 初值/目标越限 | `invalid_argument` | 越限消息（`q(i) is out of range [...]`） |
| `tol <= 0` | `invalid_argument` | `tol must be positive` |
| `max_iter <= 0` | `invalid_argument` | `max_iter must be positive` |
| **未收敛** | `runtime_error` | `Inverse kinematics failed to converge, error norm: <残差>` |

**注意**：

1. **局部数值解法**：依赖初值，可能落入局部极小；不可达或被限位阻挡时抛 `runtime_error`。
2. **冗余机器人返回最小范数解**，**不支持零空间自定义代价**（避障、行程中心化等）。
3. **同一物理目标在 `DEG` 与 `RAD` 两种 `UNIT` 下收敛路径可能不同**（步长换算与限位截断单位不同引入舍入
   差异，可能翻转线搜索的接受/拒绝），极端目标可能出现其中一个不收敛；可换 `UNIT`、改初值或放宽 `tol`。
4. `TASK_DIM == 3` 时 `order` 被忽略（内部把目标旋转取单位阵，位置任务不考虑姿态）。
5. 重载 B 内部先 `q0 = joints()`，再调用重载 A；`setj = true` 时结果回写。两者可**独立覆写**（见 §9）。

```cpp
// 6 维往返（目标由 FK 生成）
const rbs::VecX<6, double> qi = arm.ik(pose, rbs::VecX<6, double>::Zero(), 1e-9, 2000);

// 位置任务 + 回写：目标只有 [x,y,z]
const rbs::VecX<3, double> pi = rrp.ik(target_xyz, 1e-9, 2000, /*setj=*/true);
```

实测输出（RRP 位置臂）：

```text
target p = 501.2891 85.2952 220.0000
J rank = 3, prismatic column = 0.0000 0.0000 1.0000
IK q (2 deg + 1 mm) = -10.6870 45.0000 120.0000
position error = 2.871e-11 mm
setj=true wrote back: joints() == ik() ? true
unreachable target (2000, 2000, 2000) -> runtime_error: Inverse kinematics failed to converge, error norm: 2678.071499
tol <= 0 -> invalid_argument: tol must be positive
```

### 8.9 变换缓存与高级接口

**变换缓存**

| 接口 | 签名 | 说明 |
| --- | --- | --- |
| 读缓存 | `const MatX<4,4,FP>& tr() const` | 最近一次 `settr = true` 写入的变换；默认初始化为单位阵；**永不抛异常** |

缓存写入者：`fk(q, true)`、`jacob(q, true)`、以及 `ik(...)`（内部以 `settr = true` 调 `jacob`）。
`create()` 会把缓存重置为单位阵。注意 `tr(q, j0, j1)`（带参）**不写缓存**；`tr()`（无参）只读缓存，
两者是不同重载——派生类覆写带参 `tr` 时须 `using Base::tr;` 才能继续用无参 getter。

```cpp
arm.fk(q, /*settr=*/true);
std::cout << arm.tr().isApprox(arm.tr(q, 0, 6), 1e-12) << "\n";   // 实测 true
```

**高级接口（adv）**：留给算法层与外部算法使用；**除文档化的异常外不做额外校验**。

| 接口 | 签名 | 说明 |
| --- | --- | --- |
| `dh_terms` | `void dh_terms(int i, FP qi, FP& theta, FP& d) const` | 按关节类型算出第 `i` 关节的**实际** `theta`/`d`（内部单位 rad/mm）：转动 `theta=q_i+θ_c+off, d=d_c`；移动 `theta=θ_c, d=q_i+d_c+off`。**不做下标边界检查** |
| `dh_matrix` | `MatX<4,4,FP> dh_matrix(const RoboLink<FP,UNIT>& link, FP theta, FP d) const` | 由常量与关节值构造单段 $Rx(\alpha)Dx(a)Rz(\theta)Dz(d)$ 的 4×4 矩阵 |
| `check_init` | `void check_init() const` | 未初始化 → `logic_error("RoboChain: links are not initialized")` |
| `check_joints` | `void check_joints(const VecX<LINK_NUM,FP>& q) const` | 先 `check_init`；任一关节越限 → `invalid_argument("q(i) is out of range [lo, hi], got v")`（数值经 `std::to_string` 保留 6 位小数） |

```cpp
double theta = 0, d = 0;
arm.dh_terms(1, q(1), theta, d);                        // 实测 theta = -0.3491 rad, d = 0.0000 mm
const auto T1 = arm.dh_matrix(arm.links()[1], theta, d);
std::cout << T1.row(0) << "\n";                          // 实测 0.9397 0.3420 0.0000 0.0000
```

### 8.10 派发关系（谁调用谁）

```mermaid
graph LR
    U["用户代码"] --> FK["RoboChain::fk"]
    U --> JC["RoboChain::jacob"]
    U --> IKM["RoboChain::ik 两个重载"]
    FK -->|"check_joints 后"| TR["virtual tr"]
    TR --> KITR["kinematic_impl::tr"]
    JC -->|"雅可比数值"| KIJ["kinematic_impl::jacob 解析 MDH"]
    JC -->|"settr 为真时写缓存"| TR
    IKM --> KIII["kinematic_impl::ik"]
    KIII -->|"误差与线搜索"| TR
    KIII -->|"每步雅可比"| JC
    PJV["RoboChain::pinvjacob"] -->|"pinv"| JC
```

要点：

- `fk → 虚 tr()`：覆写 `tr` 会改变 `fk`。
- `ik → 虚 jacob()`（并且 `ik` 的误差/线搜索也走虚 `tr()`）：覆写 `jacob` 会改变 `ik`。
- `pinvjacob → 虚 jacob()`：覆写 `jacob` 会连带改变 `pinvjacob`。
- **`jacob` 的数值不受覆写 `tr` 影响**（它是独立的解析算法）；换模型必须同时覆写 `jacob`。

---

## 9. 算法层与可替换设计（`robokinematic.hpp`）

### 9.1 `kinematic_impl` 的组成

命名空间 `robospace::kinematic_impl`。**前 3 个**在 `robochain.hpp` 里**只有声明**（供转发体引用），
**定义**都在 `robokinematic.hpp`；**后 3 个内部工具**只在 `robokinematic.hpp` 定义。

| 函数 | 签名（省略 `template<...>`） | 说明 |
| --- | --- | --- |
| `tr` | `MatX<4,4,ChainT::Scalar> tr(const ChainT&, const VecT& q, int j_start, int j_end)` | 子链变换累乘；不校验限位；异常同 §8.5 |
| `jacob` | `MatX<ChainT::task_dim, ChainT::link_num, ChainT::Scalar> jacob(const ChainT&, const VecT& q)` | 解析几何雅可比；先 `check_joints` |
| `ik` | `VecT ik(ChainT&, const PoseT& pt, const VecT& q0, ChainT::Scalar tol, int max_iter, const std::string& order)` | 阻尼最小二乘 IK；`chain` 取**非 const 引用**（迭代中经 `jacob(q,true)` 写缓存） |
| `task_error` | `VecX<ChainT::task_dim, Scalar> task_error(const ChainT&, const MatX<4,4,Scalar>& T, const VecX<3,Scalar>& p_t, const MatX<3,3,Scalar>& R_t)` | 任务误差：6 维 = `[位置误差; 姿态旋转向量]`，3 维 = 仅位置 |
| `clamp_joints` | `VecX<ChainT::link_num, Scalar> clamp_joints(const ChainT&, const VecT& q)` | 逐关节 clip 进各自限位（按链单位） |
| `step_to_joint_unit` | `VecX<ChainT::link_num, Scalar> step_to_joint_unit(const ChainT&, const VecT& step)` | 把「每 rad」的关节增量换算成链单位（`DEG` 时转动关节乘 `180/π`） |

> 因为 `tr/jacob/ik` 是**自由函数模板**、以链为第一个参数，算法与模型解耦；它们被 `RoboChain` 的虚接口
> 转发调用（见 §8.10）。

### 9.2 替换算法的三种方式

**方式 1：派生 `RoboChain` 并覆写虚函数**（推荐，改动最小）

```cpp
#include "robospace/robokinematic.hpp"
namespace rbs = robospace;

// arm6Links()（以及 arm / q / rrp / qr）见 §2.4 的公共前置

// 用一个「纯平移」模型替换整条链的正运动学
class ScaledFkChain : public rbs::RoboChain<6, 6, double, rbs::AngleUnit::DEG> {
public:
    ScaledFkChain() { create("scaled", arm6Links()); }

    using rbs::RoboChain<6, 6, double, rbs::AngleUnit::DEG>::tr; // 保留无参缓存 getter

    rbs::MatX<4, 4, double> tr(const rbs::VecX<6, double>& q, const int, const int) const override
    {
        if(!initialized()) {
            throw std::logic_error("RoboChain: links are not initialized");
        }
        rbs::MatX<4, 4, double> T = rbs::MatX<4, 4, double>::Identity();
        T(0, 3) = q(0);
        return T;
    }
    // 需要一并替换模型时，同样覆写 jacob(...)；pinvjacob/ik 会随之使用新 jacob
};
```

实测输出：

```text
overridden fk position = 5.000e+00 0.000e+00 0.000e+00
cached tr() position   = 5.000e+00 0.000e+00 0.000e+00
note: jacob() keeps the analytic MDH model unless it is overridden too
```

要点与坑：

- 覆写带参 `tr` 会**遮蔽**无参缓存 getter `tr()`，必须在派生类里 `using Base::tr;`。
- 覆写 `tr` 改变 `fk` 与缓存，但**不改变 `jacob`**；要真正换运动学模型，必须同时覆写 `jacob`。
- 两个 `ik` 重载**互相独立**（一个不会委托另一个），可按需分别覆写。

**方式 2：替换 / 扩展 `kinematic_impl` 的实现**

把 `robokinematic.hpp` 中 `kinematic_impl::tr/jacob/ik` 的定义换成你自己的（或在其它 TU 里特化），
保持与 `robochain.hpp` 里的**声明签名一致**。这样所有 `RoboChain` 实例的默认行为都会改变。适合「整体
换算法、不动模型」的场景。

**方式 3：完全自行组合**

忽略两者，直接用 `robomath.hpp`（姿态换算、`pinv`、`rank`）与 `robotensor.hpp`（`kron`/`vecmat`）加上
`RoboChain` 的**公开访问器**（`links()`、`joints()`、`dh_terms()`/`dh_matrix()`、`tr()` 缓存）拼出自己的算法。
`kinematic_impl` 的工具函数 `task_error/clamp_joints/step_to_joint_unit` 也是可复用的参考实现。

---

## 10. 数学工具（`robomath.hpp`）

命名空间 `robospace`；内部辅助在 `robospace::detail`。

### 10.1 常量

```cpp
template<typename T = double> constexpr T kPi = T(3.141592653589793238462643383279502884L);
```

库内自定义 π（不依赖 POSIX 的 `M_PI`）。实测 `kPi<double> = 3.1415926535897931`。

### 10.2 角度与数值工具

| 函数 | 签名 | 返回 | 说明 |
| --- | --- | --- | --- |
| `deg2rad` | `template<typename T> constexpr T deg2rad(T deg)` | `T` | 标量角度制 → 弧度制 |
| `deg2rad` | `template<int N = DYNAMIC, typename T = double> VecX<N,T> deg2rad(const VecX<N,T>& deg)` | `VecX<N,T>` | 向量逐元素 |
| `rad2deg` | `template<typename T> constexpr T rad2deg(T rad)` | `T` | 标量弧度制 → 角度制 |
| `rad2deg` | `template<int N = DYNAMIC, typename T = double> VecX<N,T> rad2deg(const VecX<N,T>& rad)` | `VecX<N,T>` | 向量逐元素 |
| `fmod` | `template<typename T> T fmod(T x, T y)` | `T` | `std::fmod`，结果符号随 `x` |
| `in_range` | `template<typename T> bool in_range(T x, const VecX<2,T>& lim)` | `bool` | **闭区间**判断 `lim(0) ≤ x ≤ lim(1)` |
| `clip` | `template<typename T> T clip(T x, const VecX<2,T>& lim)` | `T` | 把 `x` 夹进 `[lim(0), lim(1)]` |

实测：`deg2rad(180) = 3.1415926535897931`，`rad2deg(π) = 180`，`clip(5,[0,3]) = 3`，
`in_range(2,[0,3]) = true`，`fmod(370,360) = 10`。

### 10.3 欧拉角约定（务必读）

- 输入/输出向量**恒为 $[r_x, r_y, r_z]$**：`eul(0)` 始终是**绕 x 轴**的角、`eul(1)` 绕 y、`eul(2)` 绕 z——
  **与 `order` 无关**。
- `order` **只决定三次初等旋转的施加顺序**：

$$
R = A(\text{order}[0],\, e_{\text{order}[0]})\;A(\text{order}[1],\, e_{\text{order}[1]})\;A(\text{order}[2],\, e_{\text{order}[2]})
$$

例如 `order = "ZYX"` 给出 $R = R_z(r_z)\,R_y(r_y)\,R_x(r_x)$。

- **支持且仅支持** 6 种顺序：`ZYX`（默认）、`XYZ`、`XZY`、`YXZ`、`YZX`、`ZXY`；大小写不敏感。
- 非法顺序 → `std::invalid_argument("Invalid euler angle order: " + order)`。

6 种顺序的施加次序：

| `order` | 施加次序（先 → 后） | $R$ 表达式 |
| --- | --- | --- |
| `ZYX`（默认） | z → y → x | $R_z(r_z)R_y(r_y)R_x(r_x)$ |
| `XYZ` | x → y → z | $R_x(r_x)R_y(r_y)R_z(r_z)$ |
| `XZY` | x → z → y | $R_x(r_x)R_z(r_z)R_y(r_y)$ |
| `YXZ` | y → x → z | $R_y(r_y)R_x(r_x)R_z(r_z)$ |
| `YZX` | y → z → x | $R_y(r_y)R_z(r_z)R_x(r_x)$ |
| `ZXY` | z → x → y | $R_z(r_z)R_x(r_x)R_y(r_y)$ |

**`eul2rot` 与 `rot2eul` 对以上 6 种顺序互为逆**。实测往返误差（`eul = [20,-30,40]°`）：

```text
order ZYX: max|eul - rot2eul(eul2rot(eul))| = 3.553e-15
order XYZ: max|eul - rot2eul(eul2rot(eul))| = 7.105e-15
order XZY: max|eul - rot2eul(eul2rot(eul))| = 3.553e-15
order YXZ: max|eul - rot2eul(eul2rot(eul))| = 7.105e-15
order YZX: max|eul - rot2eul(eul2rot(eul))| = 3.553e-15
order ZXY: max|eul - rot2eul(eul2rot(eul))| = 3.553e-15
```

**万向节死锁**：双精度下由 `eul2rot` 生成的矩阵仍能被 `rot2eul` 精确反解（实测 6 种顺序无异常），
因为 Eigen 的 `canonicalEulerAngles` 内部处理了奇异；只有**精确奇异**的矩阵才退化为解集，
此时返回的分支满足 $\lvert\text{中间角}\rvert \le 90°$。详见 `doc/01`。

### 10.4 姿态表示互转

| 函数 | 签名 | 返回 | 说明 |
| --- | --- | --- | --- |
| `eul2rot` | `template<typename T = double, AngleUnit UNIT = DEG> MatX<3,3,T> eul2rot(const VecX<3,T>& eul, const std::string& order = "ZYX")` | `MatX<3,3,T>` | 欧拉角 → 旋转矩阵 |
| `rot2eul` | `template<typename T = double, AngleUnit UNIT = DEG> VecX<3,T> rot2eul(const MatX<3,3,T>& R, const std::string& order = "ZYX")` | `VecX<3,T>` | `eul2rot` 的逆 |
| `tform2trvec` | `template<typename T = double, AngleUnit UNIT = DEG> VecX<6,T> tform2trvec(const MatX<4,4,T>& T, const std::string& order = "ZYX")` | `VecX<6,T>` | 齐次变换 → 位姿 $[x,y,z,r_x,r_y,r_z]$ |
| `trvec2tform` | `template<typename T = double, AngleUnit UNIT = DEG> MatX<4,4,T> trvec2tform(const VecX<6,T>& p, const std::string& order = "ZYX")` | `MatX<4,4,T>` | `tform2trvec` 的逆 |

`UNIT` 决定**角度参数/返回值的单位**；非法 `order` → `invalid_argument`。实测位姿往返误差为 `3.553e-15`（$[10,20,30,20,-30,40]$）。

### 10.5 四元数

| 函数 | 签名 | 返回 | 说明 |
| --- | --- | --- | --- |
| `quat2rot` | `template<typename T = double> MatX<3,3,T> quat2rot(const Eigen::Quaternion<T>& q)` | `MatX<3,3,T>` | **入参自动归一化** |
| `rot2quat` | `template<typename T = double> Eigen::Quaternion<T> rot2quat(const MatX<3,3,T>& R)` | `Eigen::Quaternion<T>` | `R` 须正交且 $\det = +1$；返回单位四元数 |
| `eul2quat` | `template<typename T = double, AngleUnit UNIT = DEG> Eigen::Quaternion<T> eul2quat(const VecX<3,T>& eul, const std::string& order = "ZYX")` | `Quaternion<T>` | 欧拉角 → 四元数 |
| `quat2eul` | `template<typename T = double, AngleUnit UNIT = DEG> VecX<3,T> quat2eul(const Eigen::Quaternion<T>& q, const std::string& order = "ZYX")` | `VecX<3,T>` | 四元数 → 欧拉角 |

注意：`eul2quat`/`quat2eul` 的 `UNIT` 是**角度**的单位；四元数本身无单位。实测
`quat2rot(rot2quat(R)) - R` 最大误差 `1.110e-16`，`quat2eul(rot2quat(eul2rot(eul,"ZYX")),"ZYX") = [20,-30,40]°`。

### 10.6 `itform`（刚体逆）与 `rank`

| 函数 | 签名 | 返回 | 说明 |
| --- | --- | --- | --- |
| `itform` | `template<typename T = double> MatX<4,4,T> itform(const MatX<4,4,T>& tform)` | `MatX<4,4,T>` | 利用旋转正交性的**刚体逆**：$T=[R\;t]\Rightarrow T^{-1}=[R^{\mathsf T},\,-R^{\mathsf T}t]$ |
| `rank` | `template<typename Derived> int rank(const Eigen::MatrixBase<Derived>& mat)` | `int` | 基于 `FullPivLU`；接受任意矩阵表达式（内部先求值成具体矩阵） |

`itform` 比通用 `Matrix::inverse()` 快（无需 LU/分解）。实测量级：本机 `-O2` 下约 **4.6×**（与
`doc/05-线性代数工具.md` 报告的约 3.9× 同量级，随机器/编译选项浮动）。

`itform(T)*T` 与单位阵的误差**随平移量 $|t|$ 线性增长**（实测 `5.551e-17`（纯旋转，$t=0$）、
`3.553e-15`（$|t| = 106$ mm）、`2.842e-14`（$|t| = 600$ mm））：因为 $t'=-R^{\mathsf T}t$ 与 $R^{\mathsf T}t$
在回乘时相消，抵消误差与 $|t|$ 成正比，这是该公式本身的性质，不是实现缺陷。

`rank` 与 SVD 判秩的差异（阈值语义）见 `doc/05`。实测奇异矩阵

$$
A=\begin{bmatrix}1&2&3\\4&5&6\\7&8&9\end{bmatrix}
$$

`rank(A) = 2`。

### 10.7 `pinv`（Moore–Penrose 伪逆）

```cpp
template<typename T = double, typename Derived>
MatX<Derived::ColsAtCompileTime, Derived::RowsAtCompileTime, T>
pinv(const Eigen::MatrixBase<Derived>& mat,
     T eps = std::numeric_limits<T>::epsilon());
```

基于 SVD：$A=U\Sigma V^{\mathsf T}\Rightarrow A^{+}=V\Sigma^{+}U^{\mathsf T}$，其中奇异值大于容差 $t$ 的取倒数，
其余取 0。**容差是相对的**：

$$
t \;=\; \varepsilon \cdot \max(m, n) \cdot \sigma_{\max}
$$

- `eps` 为**相对容差因子**，默认机器 epsilon（`double` 约 `2.22e-16`）。
- **零矩阵**：$\sigma_{\max}=0\Rightarrow t=0$，伪逆为零矩阵（实测 `pinv(zero)` 最大元 `0`）。
- 返回类型维数**转置**：$A$ 为 $m\times n$ 时 $A^{+}$ 为 $n\times m$（实测 `pinv(3x2) -> 2x3`）。
- 空输入（0 元素）直接返回默认构造的矩阵（固定尺寸时内容未初始化）。

**选 `eps` 指南**：秩亏或近奇异时，默认 epsilon 容差可能把噪声奇异值当成真实自由度而放大。
此时请**显式给较大的 `eps`**（如 `1e-9`、`1e-6`），让小于 `eps·max(m,n)·σmax` 的奇异值归零；
`jacob` 在奇异位形附近同理——`pinvjacob(q, eps)` 可直接传你需要的容差。选型表见 `doc/05`。

实测：`max|A·A⁺·A − A| = 3.553e-15`（对上面那个秩亏的 3×3）。

---

## 11. 张量工具（`robotensor.hpp`）

命名空间 `robospace`。两函数返回值均为**动态尺寸**矩阵，标量类型由 Eigen 二元运算提升决定。

### 11.1 `kron`

```cpp
template<typename DerivedA, typename DerivedB>
auto kron(const Eigen::MatrixBase<DerivedA>& A, const Eigen::MatrixBase<DerivedB>& B)
        -> Eigen::Matrix<Scalar, Dynamic, Dynamic>;
```

Kronecker 积：$C=A\otimes B$，为 $(mp)\times(nq)$ 矩阵，其 $(i,j)$ 块为 $A(i,j)\cdot B$
（$A$ 为 $m\times n$，$B$ 为 $p\times q$）。

```cpp
const rbs::MatX<2, 2, double> A = (rbs::MatX<2, 2, double>() << 1, 2, 3, 4).finished();
const rbs::MatX<4, 4, double> K = rbs::kron(A, rbs::MatX<2, 2, double>::Identity());
```

实测：

```text
kron(A, I2) =
1.000e+00 0.000e+00 2.000e+00 0.000e+00
0.000e+00 1.000e+00 0.000e+00 2.000e+00
3.000e+00 0.000e+00 4.000e+00 0.000e+00
0.000e+00 3.000e+00 0.000e+00 4.000e+00
kron dims = 4x4
```

### 11.2 `vecmat`（$AX=YB$ 的约束矩阵）

```cpp
template<typename DerivedA, typename DerivedB>
auto vecmat(const Eigen::MatrixBase<DerivedA>& Ai, const Eigen::MatrixBase<DerivedB>& Bi);
```

**维数核对**（与源码逐行一致）：设 $A_i$ 为 $m\times n$、$B_i$ 为 $p\times q$，未知量 $X$ 为 $n\times q$、
$Y$ 为 $m\times p$。用列堆叠 $\mathrm{vec}(\cdot)$ 与恒等式
$\mathrm{vec}(AX)=(I\otimes A)\mathrm{vec}(X)$、$\mathrm{vec}(YB)=(B^{\mathsf T}\otimes I)\mathrm{vec}(Y)$，
把 $A_iX=YB_i$ 化为齐次线性方程组：

$$
M z = 0,\qquad z=\begin{bmatrix}\mathrm{vec}(X)\\ \mathrm{vec}(Y)\end{bmatrix},\qquad
M=\Big[\;I_q\otimes A_i\;\;,\;\;-\big(B_i^{\mathsf T}\otimes I_m\big)\;\Big]
$$

**返回**：$M$，尺寸 $(m q)\times(n q + m p)$。观测列数取 $q = B_i.\text{cols}()$。

实测：`vecmat(3x3, 3x3)` 维数为 **9 × 18**，与公式 $(3\cdot3)\times(3\cdot3+3\cdot3)$ 一致。

### 11.3 $AX=YB$ 完整用法（SVD 零空间）

思路：对 $k$ 组观测把各自的 $M_i$ **按行堆叠**成一个大矩阵，其零空间即包含 $[\mathrm{vec}(X);\mathrm{vec}(Y)]$；
观测足够多时零空间降为 1 维，取最小奇异值对应的右奇异向量、再按列堆叠还原 $X$、$Y$。解在**尺度**（旋转情形
还有符号）上有自由度，归一化时必须用「未知量已知的范数」：本例 $X,Y$ 是 $3\times3$ 旋转矩阵，其 Frobenius
范数恒为 $\sqrt 3$，所以要乘 $\sqrt 3$——只把块归一化到范数 1 得到的是 $X/\sqrt 3$，**不是** $X$。

```cpp
#include "robospace/robotensor.hpp"
#include "robospace/robomath.hpp"

const auto X = rbs::eul2rot<double, rbs::AngleUnit::DEG>(rbs::VecX<3, double>(20.0, -30.0, 40.0));
const auto Y = rbs::eul2rot<double, rbs::AngleUnit::DEG>(rbs::VecX<3, double>(-15.0, 25.0, -35.0));

std::vector<rbs::MatX<3, 3, double>> Bs;
for(int k = 0; k < 6; ++k) {
    Bs.push_back(rbs::eul2rot<double, rbs::AngleUnit::DEG>(
            rbs::VecX<3, double>(10.0 * (k + 1), -7.0 * (k + 1), 12.0 * (k + 1))));   // 6 组运动
}

rbs::MatX<> Mstack(9 * static_cast<int>(Bs.size()), 18);                            // 54 x 18
for(std::size_t k = 0; k < Bs.size(); ++k) {
    const rbs::MatX<3, 3, double> Ak = Y * Bs[k] * X.transpose();                   // 旋转: X^-1 = X^T
    Mstack.middleRows(9 * static_cast<int>(k), 9) = rbs::vecmat(Ak, Bs[k]);
}

Eigen::JacobiSVD<rbs::MatX<>> svd(Mstack, Eigen::ComputeFullV);
const rbs::VecX<> z = svd.matrixV().col(17);                                        // 最小奇异值方向
rbs::MatX<3, 3, double> Xs = Eigen::Map<const rbs::MatX<3, 3, double>>(z.head(9).data());
rbs::MatX<3, 3, double> Ys = Eigen::Map<const rbs::MatX<3, 3, double>>(z.tail(9).data());

// normalise back to rotations: |R|_F = sqrt(3) for a 3x3 rotation
const double sgn = (Xs.cwiseProduct(X).sum() < 0.0) ? -1.0 : 1.0;                   // 符号；实际标定用 det=+1 等约定
Xs *= sgn * std::sqrt(3.0) / Xs.norm();
Ys *= sgn * std::sqrt(3.0) / Ys.norm();
```

实测：

```text
stacked M dims = 54x18, rank = 17, nullspace dim = 1
smallest singular value = 3.674e-16, next = 8.769e-02   (ratio 2.4e+14: single null direction, solution trustworthy)
raw |Xs|_F = 0.707107 = sqrt(3)/sqrt(6)                (z is a unit vector, the true solution has norm sqrt(6))
recovered X error = 7.216e-16, Y error = 8.882e-16, det(Xs) - 1 = -1.110e-16
residual max|A0*Xs - Ys*B0| = 8.049e-16
```

> 这里的残差用**还原出来的** $X_s,Y_s$ 计算（$A_0=YB_0X^{\mathsf T}$），才有校验意义：若改用真值 $X$，
> 因为 $X^{\mathsf T}X=I$，残差会恒等于 0，什么也证明不了。

**注意事项**：

- 需要**至少 2 组独立运动**；若 $B_i$ 之间运动退化（例如绕同轴），零空间维数 > 1，最小奇异向量不唯一，
  解不可信——**务必检查「次小奇异值 / 最小奇异值」的比值**（实测健康情形为 `8.769e-02 / 3.674e-16`）。
- `vecmat` 以 `B.cols()` 作为观测列数 $q$，**非方阵时**要保证 $A$（$m\times n$）、$B$（$p\times q$）
  满足 $AX=YB$ 的维数一致性。
- 求得的 $X$、$Y$ 只确定到**尺度**（旋转情形还有符号），要还原物理量请在归一化后再乘以已知模长/定点。
- 数学背景（Kronecker 与 vec 恒等式、零空间求解）见 `doc/05-线性代数工具.md`。

---

## 12. 占位与规划模块

> **本章全部为「尚未实现」，仅有接口预留或头文件占位。请勿在生产代码中依赖。**

### 12.1 `robodynamic.hpp`（动力学，尚未实现）

文件顶部注明 **STATUS: placeholder**：没有任何动力学算法，仅保留位置并记录**规划中的 API**，以保证将来加入
动力学时不改动运动学层。规划草案（**当前编译期并不存在**，仅为注释）：

```cpp
template<int TASK_DIM, int LINK_NUM, typename FP = double, AngleUnit UNIT = AngleUnit::DEG>
class RoboDynamics {
public:
    RoboDynamics(const RoboChain<TASK_DIM, LINK_NUM, FP, UNIT>& chain,
                 const std::vector<RoboInertia<FP>>& inertia);

    MatX<LINK_NUM, LINK_NUM, FP> mass(const VecX<LINK_NUM, FP>& q) const;                    // 质量矩阵
    VecX<LINK_NUM, FP> gravity(const VecX<LINK_NUM, FP>& q) const;                           // 重力项
    VecX<LINK_NUM, FP> coriolis(const VecX<LINK_NUM, FP>& q,
                                const VecX<LINK_NUM, FP>& qd) const;                         // 科氏/离心
    VecX<LINK_NUM, FP> torque(const VecX<LINK_NUM, FP>& q,                                   // 逆动力学
                              const VecX<LINK_NUM, FP>& qd,
                              const VecX<LINK_NUM, FP>& qdd) const;
    VecX<LINK_NUM, FP> forward(const VecX<LINK_NUM, FP>& q,                                  // 正动力学
                               const VecX<LINK_NUM, FP>& qd,
                               const VecX<LINK_NUM, FP>& tau) const;
};
```

规划算法：递归牛顿-欧拉（RNEA，$O(n)$）、质量矩阵用 CRBA 或 n 次 RNEA、正动力学由质量矩阵 + 递推、
辨识用回归形式 $\tau=Y(q,\dot q,\ddot q)\theta$。命名空间 `robospace` 内当前**为空**（无任何可用符号）。

### 12.2 `robointerp.hpp`（轨迹插值，尚未实现）

命名空间 `robospace` 内**为空**。规划中的关节空间/笛卡尔空间轨迹规划尚未实现。

### 12.3 `RoboSpace`（模型层空派生占位）

```cpp
template<int TASK_DIM, int LINK_NUM, typename FP = double, AngleUnit UNIT = AngleUnit::DEG>
class RoboSpace : public RoboChain<TASK_DIM, LINK_NUM, FP, UNIT> {
public:
    RoboSpace() = default;
    ~RoboSpace() = default;
};
```

它**派生自 `RoboChain` 但未添加任何成员**，只是为「机器人模型」保留一个遵循 `ChainTopology` 标签的入口
点。当前用 `RoboChain` 与用 `RoboSpace` 等价（`topology` 仍为 `SERIAL`、接口一致）。

### 12.4 `RoboClosedChain`（闭链/并联，仅注释预留）

闭链**尚未实现**，仅以注释形式在 `robochain.hpp` 末尾预留了接口族。规划中的形态：

```cpp
// 注意：以下仅为规划，代码中并不存在
template<int TASK_DIM, int NUM_BRANCH, int MAX_JOINT_PER_BRANCH,
         typename FP = double, AngleUnit UNIT = AngleUnit::DEG>
class RoboClosedChain;
```

与 `RoboChain` 的规划差异：

- 模型持有**多条串联支链**，关节以 `(支链下标, 关节下标)` 寻址，而非扁平下标；
- 关节分为**主动/被动**（计划新增 `JointRole` 标签），被动关节由闭环约束决定；
- `fk()` 变为**隐式问题**：求解被动关节使各支链在平台位姿上一致（计划复用阻尼最小二乘与支链雅可比）；
- `ik()` 只对**主动关节**求解，平台雅可比用隐函数定理由支链雅可比得到；
- `topology` 静态成员报告 `ChainTopology::CLOSED`（沿用 `RoboChain::topology` 的静态标签形式）。

**通用用户代码应基于 `Model::topology` 分支**（或直接使用所需的具体类），而不要假设扁平关节索引。

---

## 13. 异常参考表

全部为 `throw` 标准库异常，头文件 `<stdexcept>`。消息文本与源码逐字一致（`<...>` 为运行时拼接的数值）。

| 抛出点 | 异常类型 | 触发条件 | 消息文本 |
| --- | --- | --- | --- |
| `RoboLink::create` / 构造函数 | `std::invalid_argument` | `qlim(0) > qlim(1)` | `qlim: lower bound must not be greater than upper bound` |
| `RoboLink::qlim(lim, unit)` | `std::invalid_argument` | 换算后 `lim(0) > lim(1)` | 同上 |
| `RoboLink::q(v, unit)` | `std::invalid_argument` | `v` 不在 `qlim_` 内 | `joint value is out of qlim range` |
| `form_sdh` | `std::invalid_argument` | `sdh` 为空 | `standard DH table must not be empty` |
| `form_sdh` | `std::invalid_argument` | `types.size() != sdh.size()` | `joint type count must match the standard DH table size` |
| `form_sdh` | `std::invalid_argument` | `qlim.size() != sdh.size()` | `joint limit count must match the standard DH table size` |
| `RoboChain::create` / 构造函数 | `std::invalid_argument` | `links.size() != LINK_NUM` | `links size must be equal to LINK_NUM` |
| `RoboChain::check_init`（被 `tr`/`fk`/`jacob`/`ik`/`joints`/`offsets` 调用） | `std::logic_error` | 未初始化 | `RoboChain: links are not initialized` |
| `RoboChain::check_joints`（被 `fk`/`jacob`/`joints(q)`/`ik` 调用） | `std::invalid_argument` | 某关节越限 | `q(<i>) is out of range [<lo>, <hi>], got <v>`（`<lo>/<hi>/<v>` 经 `std::to_string` 保留 6 位小数） |
| `kinematic_impl::tr`（经 `RoboChain::tr`） | `std::invalid_argument` | `j_start < 0 \|\| j_end > LINK_NUM \|\| j_start >= j_end` | `j_start and j_end must be valid indices` |
| `kinematic_impl::ik` | `std::invalid_argument` | `tol <= 0` | `tol must be positive` |
| `kinematic_impl::ik` | `std::invalid_argument` | `max_iter <= 0` | `max_iter must be positive` |
| `kinematic_impl::ik` | `std::runtime_error` | 迭代未收敛 | `Inverse kinematics failed to converge, error norm: <残差>` |
| `robomath::detail::euler_order_axes`（经全部欧拉接口） | `std::invalid_argument` | `order` 不在 6 种之内 | `Invalid euler angle order: <order>` |

**异常分层提示**：`std::invalid_argument` 派生自 `std::logic_error`，而 `std::runtime_error` 与
`std::logic_error` 并列（都直接派生自 `std::exception`）。因此 `catch(std::invalid_argument)` 要写在
`catch(std::logic_error)` **之前**（见 §3.5）。实测消息样例：

```text
joints(450...) -> invalid_argument: q(0) is out of range [-360.000000, 360.000000], got 450.000000
tr(q, 3, 3) -> invalid_argument: j_start and j_end must be valid indices
uninitialised joints() -> logic_error: RoboChain: links are not initialized
RoboChain(name, 1 link) -> invalid_argument: links size must be equal to LINK_NUM
q(450) -> invalid_argument: joint value is out of qlim range
qlim({90,-90}) -> invalid_argument: qlim: lower bound must not be greater than upper bound
eul2rot(order="ABC") -> invalid_argument: Invalid euler angle order: ABC
unreachable target (2000, 2000, 2000) -> runtime_error: Inverse kinematics failed to converge, error norm: 2678.071499
tol <= 0 -> invalid_argument: tol must be positive
```

---

## 14. 单位与量纲总表

### 14.1 按物理量

| 物理量 | 单位 | 出现位置 |
| --- | --- | --- |
| 长度 | **mm** | `RoboLink::a()/d()`，移动关节的 `offset/qlim/q`，位姿 `x/y/z`，雅可比线速度行，`kMaxTranslationStep` |
| 角度 | **`UNIT`**（DEG/RAD） | `RoboLink::alpha()/theta()`，转动关节的 `offset/qlim/q`，位姿 `rx/ry/rz` |
| 内部存储 | rad（角度）/ mm（长度） | `RoboLink` 私有成员 `alpha_/theta_/offset_/qlim_/q_` |
| 关节向量 | 混合 | 转动分量 `UNIT`、移动分量 mm（`joints()`/`ik` 返回、`fk/jacob/tr` 入参） |
| 关节速度 $\dot q$ | rad/s（转动）/ mm/s（移动） | 雅可比的定义假设（$J$ 把 $\dot q$ 映射到 `[v(mm/s); ω(rad/s)]`） |
| 任务误差 $\lVert e\rVert$ | mm 与 rad 混合 | `ik` 的 `tol` 与之同量纲（6 维任务下混合） |

### 14.2 按接口 / 参数

| 接口 | 参数 / 返回 | 单位 / 量纲 |
| --- | --- | --- |
| `RoboLink(...)` | `alpha`, `theta`, `offset`(转动) | `UNIT` |
| | `a`, `d`, `offset`(移动) | mm |
| | `qlim`(转动) / `qlim`(移动) | `UNIT` / mm |
| `RoboLink::alpha/theta/offset/qlim/q` | 同上（移动量忽略 `unit`） | `UNIT` / mm |
| `form_sdh` | `sdh.a` mm，`sdh.d` mm，`sdh.alpha/theta` `UNIT` | — |
| | `qlim` | `UNIT`(转动)/mm(移动) |
| | `base_bias`,`tool_bias` | 无单位（mm 平移、`UNIT` 里的角在矩阵内为 rad） |
| `RoboChain::tr/fk/jacob/ik/pinvjacob` | `q` | 转动 `UNIT` / 移动 mm |
| `RoboChain::fk` | 返回 `CPt<FP>` | $[x,y,z]$ mm；$[r_x,r_y,r_z]$ `UNIT` |
| `RoboChain::jacob` | 返回 | 线速度行 mm/rad（转动）/ mm/mm（移动）；角速度行 1（转动）/ 0（移动） |
| `RoboChain::ik` | `pt` | $[x,y,z]$ mm；$[r_x,\dots]$ `UNIT` |
| | `tol` | 任务误差 2-范数（混合 mm/rad） |
| `RoboChain::offsets` | | `UNIT`(转动)/mm(移动) |
| `kMaxRotationStep` | | rad（`0.5`） |
| `kMaxTranslationStep` | | mm（`50`） |
| `robomath` 角度类函数 | `UNIT` 模板参数 | 输入/输出角度单位 |
| `robomath::itform/pinv/rank/kron/vecmat` | | 无单位（数值线性代数） |
| `robotensor::vecmat` | `vecmat(Ai,Bi)` | 无单位（维数见 §11.2） |

---

## 15. 常见用法模式（Cookbook）

> 以下片段均来自本文验证程序（公共前置见 §2.4），补上该前置即可直接编译。凡输出均为实测。

### 15.1 初始化与限位自检

```cpp
std::vector<rbs::RoboLink<double>> links = arm6Links();
rbs::RoboChain<6, 6, double, rbs::AngleUnit::DEG> arm("arm6", links);
if(!arm.initialized()) { throw std::runtime_error("model not set up"); }

// 写一组关节前先确认在限位内（越限会抛 invalid_argument）
const rbs::VecX<6, double> q = { 10.0, -20.0, 30.0, -40.0, 50.0, -60.0 };
arm.joints(q);
std::cout << arm.joints().transpose() << "\n";
// 实测: 10.0000 -20.0000 30.0000 -40.0000 50.0000 -60.0000
```

### 15.2 正运动学与子链变换

```cpp
const rbs::CPt<double> pose = arm.fk(q, /*settr=*/true);   // 写缓存
const rbs::MatX<4, 4, double> T06 = arm.tr(q, 0, 6);       // 完整链
const rbs::MatX<4, 4, double> T03 = arm.tr(q, 0, 3);       // 前 3 关节子链，不写缓存
std::cout << T03.block<3, 1>(0, 3).transpose() << " mm\n";
// 实测: 101.0472 17.8174 381.9078 mm
```

### 15.3 雅可比与伪逆

```cpp
const rbs::MatX<6, 6, double> J  = arm.jacob(q, /*settr=*/true);
const rbs::MatX<6, 6, double> Jp = arm.pinvjacob(q);       // = pinv(J)
std::cout << rbs::rank(J) << "\n";                          // 实测 6
std::cout << (J * Jp - rbs::MatX<6, 6, double>::Identity()).cwiseAbs().maxCoeff() << "\n";  // 8.898e-14
// 近奇异位形可显式放宽容差:
// const auto Jp2 = arm.pinvjacob(q, 1e-9);
```

### 15.4 逆运动学

```cpp
// (a) 6 维位姿任务，显式初值
const rbs::VecX<6, double> q_sol = arm.ik(pose, rbs::VecX<6, double>::Zero(), 1e-9, 2000);

// (b) 位置任务（TASK_DIM = 3）：目标只有 [x,y,z]
rbs::VecX<3, double> target_xyz = rrp.fk(qr).head<3>();
const rbs::VecX<3, double> q_pos = rrp.ik(target_xyz, rbs::VecX<3, double>::Zero(), 1e-9, 2000);

// (c) 以当前关节状态为初值，并把解回写
rrp.joints(qr);
const rbs::VecX<3, double> q_set = rrp.ik(target_xyz, 1e-9, 2000, /*setj=*/true);
// 实测 setj 后: joints() == ik() -> true
```

**多解与冗余**：IK 是局部解，多解机型会返回「离初值最近的解」（实测 3R 位置臂从零初值解出
`q1 = -10.687`，而真值是 `q1 = 30`，末端位置却一致）。冗余机器人返回**最小范数解**，不支持零空间代价。

### 15.5 工具点与锁死连杆

```cpp
// 在 3R 臂末尾追加一个 qlim = {0,0} 的锁死连杆，把工具点挪到别处（不增加自由度）
// arm3rLinks(): 见 demo/demo_models.h 中 iiwa3 的真实子链（KUKA iiwa 7 R800 的前 3 关节）
std::vector<rbs::RoboLink<double>> links = arm3rLinks();
links.push_back({ "T", 0.0, /*a=*/100.0, 0.0, 0.0, 0.0, { 0.0, 0.0 }, rbs::JointType::REVOLUTE });

rbs::RoboChain<3, 4, double> chain("arm3-tool", links);
const rbs::VecX<4, double> q4 = { 35.0, -50.0, 20.0, 0.0 };
std::cout << chain.jacob(q4).col(3).transpose() << "\n";   // 实测: 恒为 0 列
// 锁死关节的 q 只能保持 0（qlim=[0,0]），它只提供固定的工具变换
```

**要点**：锁死连杆**不能增加位置自由度**；若链条本身退化（`rank(J) < TASK_DIM`），追加锁死连杆也救不回来，
要把**有效连杆的偏置方向**改对（把 `d` 偏置改成 `a` 偏置），详见 `demo/demo_iiwa7.cpp` 与 `doc/02`。

### 15.6 接入标准 DH 机型

```cpp
// 1) 填表 -> 2) form_sdh 转换 -> 3) 用转换后的 MDH 链做 FK/IK
rbs::MatX<4, 4, double> tool_bias = rbs::MatX<4, 4, double>::Identity();
const auto mdl = rbs::form_sdh<double, rbs::AngleUnit::DEG>(table, types, qlim, nullptr, &tool_bias);   // 表见 §7.4
rbs::RoboChain<6, 6, double, rbs::AngleUnit::DEG> arm("puma560_stdh", mdl);

// 与标准 DH 定义对比时: T_sdh(q) = I * chain.tr(q) * tool_bias
const rbs::MatX<4, 4, double> T_mdh_tool = arm.tr(q) * tool_bias;
```

完整走查与「12 项自检清单」见 `doc/07-示例程序与Demo使用说明.md`。

### 15.7 替换算法

派生并覆写虚函数（§9.2 方式 1）；要点：`using Base::tr;`、覆写 `tr` 会改 `fk` 但**不改 `jacob`**、
两个 `ik` 重载可独立覆写。整体换算法可用方式 2（替换 `kinematic_impl`），或方式 3（用 `robomath` +
`robotensor` + 模型访问器自行组合）。

### 15.8 异常处理与健壮调用

```cpp
try {
    const auto qi = arm.ik(target, q0, 1e-9, 2000);
    // 用 qi
} catch(const std::invalid_argument &e) {   // 具体异常在前
    // 参数/初值非法：修代码
} catch(const std::logic_error &e) {
    // 状态非法：先 create
} catch(const std::runtime_error &e) {
    // 未收敛：改初值 / 放宽 tol / 判可达性 / 换 UNIT
}
```

---

## 16. 快速索引

### 16.1 按接口一句话查

| 接口 | 头文件 | 一句话说明 |
| --- | --- | --- |
| `AngleUnit` | `robotype.h` | 角度单位枚举 `DEG`/`RAD` |
| `ChainTopology` | `robotype.h` | 链拓扑枚举 `SERIAL`/`CLOSED`（后者预留） |
| `DYNAMIC` | `robotype.h` | 动态维数标记 `-1` |
| `CPt` | `robotype.h` | 6 维笛卡尔位姿向量别名 |
| `JPt<N>` | `robotype.h` | N 维关节向量别名 |
| `VecX<N,T>` | `robotype.h` | 通用向量别名 |
| `MatX<R,C,T>` | `robotype.h` | 通用矩阵别名 |
| `kPi<T>` | `robomath.hpp` | 库内 π 常量 |
| `deg2rad` / `rad2deg` | `robomath.hpp` | 角度/弧度换算（标量与向量重载） |
| `fmod` / `in_range` / `clip` | `robomath.hpp` | 取模 / 闭区间判断 / 夹取 |
| `eul2rot` / `rot2eul` | `robomath.hpp` | 欧拉角 ↔ 旋转矩阵（6 种顺序互逆） |
| `tform2trvec` / `trvec2tform` | `robomath.hpp` | 齐次变换 ↔ 位姿向量 |
| `quat2rot` / `rot2quat` | `robomath.hpp` | 四元数 ↔ 旋转矩阵 |
| `eul2quat` / `quat2eul` | `robomath.hpp` | 欧拉角 ↔ 四元数 |
| `itform` | `robomath.hpp` | 刚体齐次逆（$[R^{\mathsf T},-R^{\mathsf T}t]$） |
| `rank` | `robomath.hpp` | 矩阵秩（FullPivLU） |
| `pinv` | `robomath.hpp` | Moore–Penrose 伪逆（SVD，相对容差） |
| `JointType` | `robolink.hpp` | 关节类型 `REVOLUTE`/`PRISMATIC` |
| `RoboLink` | `robolink.hpp` | 单连杆（DH 常量 + 关节状态 + 限位） |
| `StandardDhLink` | `robolink.hpp` | 标准 DH 表的一行 |
| `form_sdh` | `robolink.hpp` | 标准 DH 表 → MDH 连杆（含 base/tool 补偿） |
| `RoboChain` | `robochain.hpp` | 机器人模型 + 状态 + 算法接口 + 缓存 |
| `RoboSpace` | `robochain.hpp` | `RoboChain` 的空派生占位 |
| `RoboChain::topology/task_dim/link_num/unit/Scalar` | `robochain.hpp` | 编译期特征 |
| `RoboChain::kMaxRotationStep/kMaxTranslationStep` | `robochain.hpp` | IK 信赖域上限（0.5 rad / 50 mm） |
| `RoboChain::create` / `initialized` / `name` / `links` | `robochain.hpp` | 生命周期与查询 |
| `RoboChain::joints(q)` / `joints()` | `robochain.hpp` | 写 / 读关节状态 |
| `RoboChain::offsets(v)` / `offsets()` | `robochain.hpp` | 写 / 读零位偏移 |
| `RoboChain::tr(q, j0, j1)` | `robochain.hpp` | 子链齐次变换（不校验限位） |
| `RoboChain::tr()` | `robochain.hpp` | 读取变换缓存 |
| `RoboChain::fk` | `robochain.hpp` | 正运动学（返回 6 维位姿） |
| `RoboChain::jacob` | `robochain.hpp` | 几何雅可比（世界系 $[J_v;J_w]$） |
| `RoboChain::pinvjacob` | `robochain.hpp` | 雅可比伪逆 |
| `RoboChain::ik`（两个重载） | `robochain.hpp` | 逆运动学（阻尼最小二乘） |
| `RoboChain::dh_terms` / `dh_matrix` | `robochain.hpp` | 高级：单关节的 θ/d 与单段矩阵 |
| `RoboChain::check_init` / `check_joints` | `robochain.hpp` | 高级：状态/限位校验 |
| `kinematic_impl::tr/jacob/ik` | `robokinematic.hpp` | 算法层的自由函数模板实现 |
| `kinematic_impl::task_error/clamp_joints/step_to_joint_unit` | `robokinematic.hpp` | 算法内部工具 |
| `kron` | `robotensor.hpp` | Kronecker 积 |
| `vecmat` | `robotensor.hpp` | $AX=YB$ 约束矩阵（含维数公式） |

### 16.2 头文件 → 内容

| 头文件 | 内容概述 |
| --- | --- |
| `robospace/robotype.h` | 枚举、`DYNAMIC`、四个别名 |
| `robospace/robomath.hpp` | 常量、角度/数值工具、欧拉/四元数/齐次互转、`itform`、`rank`、`pinv` |
| `robospace/robolink.hpp` | `JointType`、`RoboLink`、`StandardDhLink`、`form_sdh` |
| `robospace/robochain.hpp` | `RoboChain`（核心）、`RoboSpace`、`kinematic_impl` 声明、闭链预留注释 |
| `robospace/robokinematic.hpp` | `kinematic_impl` 的定义与内部工具 |
| `robospace/robotensor.hpp` | `kron`、`vecmat` |
| `robospace/robodynamic.hpp` | 动力学占位（未实现） |
| `robospace/robointerp.hpp` | 插值占位（未实现） |
| `robospace/robospace.h` | 聚合 include |

---

## 17. 相关文档

| 文档 | 与本文的分工 |
| --- | --- |
| [doc/01-位姿表示与坐标变换.md](01-位姿表示与坐标变换.md) | 姿态表示（旋转矩阵/欧拉角/四元数/齐次变换）的**数学定义与证明**；本文只在 §10 给接口契约 |
| [doc/02-改进DH参数与正运动学.md](02-改进DH参数与正运动学.md) | MDH 参数推导、「末端原点在末关节轴上」定理与推论；本文 §3.3/§8.8 只引用结论 |
| [doc/03-雅可比矩阵.md](03-雅可比矩阵.md) | 雅可比的两条推导路线、量纲分析与奇异位形；本文给 `jacob` 的**签名与返回维数** |
| [doc/04-逆运动学数值方法.md](04-逆运动学数值方法.md) | 阻尼最小二乘、信赖域、线搜索、$\lambda$ 自适应、tol 选型；本文给 `ik` 的**接口与异常** |
| [doc/05-线性代数工具.md](05-线性代数工具.md) | SVD/伪逆/相对容差/Kronecker 与 $AX=YB$ 的数学推导；本文给 `pinv`/`kron`/`vecmat` 的**用法** |
| [doc/06-数值实现与工程约定.md](06-数值实现与工程约定.md) | 分层架构、单位表、异常表、精度与线程安全、20 条陷阱；与本文 §3/§13/§14 互为详略 |
| [doc/07-示例程序与Demo使用说明.md](07-示例程序与Demo使用说明.md) | 构建运行、五个 demo 逐段详解、MuJoCo 可视化、接入自有机器人的走查与自检清单 |
| [doc/08-标准DH到改进DH的转换.md](08-标准DH到改进DH的转换.md) | 两套 DH 的坐标系差异与 $T_{sdh}=B\cdot T_{mdh}\cdot E$ 的完整推导与数值验证；本文 §7 给接口契约 |
| [README.md](../README.md) | 项目总览、模块组成、安装配置、已知限制与后续规划 |
| `demo/` | 可直接运行的真实机型示例：`demo_ur5`、`demo_iiwa7`、`demo_puma560`、`demo_scara`、`demo_cartesian` |
