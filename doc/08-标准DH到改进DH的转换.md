# 08 标准 DH 到改进 DH 的转换

本文给出「标准 DH（Denavit-Hartenberg 原版）参数表 → 本库使用的改进 DH（Craig）参数表」的**精确**转换关系，
包括完整推导、参数映射、基座/末端补偿，以及数值验证数据。对应的接口为 `robospace/robolink.hpp` 中的
`StandardDhLink` / `form_sdh()`，例程为 `demo/demo_puma560.cpp`（PUMA 560）与 `demo/demo_ur5.cpp`（UR5），单元测试为
`test/robolink_stdh_test.cpp`。

结论先行（细节见第 3、4 节）：

$$
\boxed{\,T_{sdh}(q) = B \cdot T_{mdh}(q) \cdot E\,},\qquad
B = I,\qquad E = R_x(\alpha_n)\,D_x(a_n)
$$

即：**改进 DH 第 $i$ 行的 $(\alpha, a)$ 取标准 DH 第 $i-1$ 行的 $(\alpha, a)$，第 1 行取 $(0,0)$；
$\theta_i, d_i$ 原地不动；基座补偿恒为单位矩阵，末端补偿为第 $n$ 行的公垂线块 $R_x(\alpha_n)D_x(a_n)$。**

---

## 1. 两套约定对照

| 项目 | 标准 DH（Standard） | 改进 DH（Modified / Craig，本库） |
| --- | --- | --- |
| 相邻变换 | ${}^{i-1}T_i = R_z(\theta_i)D_z(d_i)D_x(a_i)R_x(\alpha_i)$ | ${}^{i-1}T_i = R_x(\alpha_{i-1})D_x(a_{i-1})R_z(\theta_i)D_z(d_i)$ |
| 「公垂线块」位置 | $D_x(a_i)R_x(\alpha_i)$ 在**关节块之后**，与本行关节变量 **同一行** | $R_x(\alpha_{i-1})D_x(a_{i-1})$ 在**关节块之前**，下标比关节变量小 1 |
| 表格行数 | $n$ 行（每行含 $\theta_i,d_i,a_i,\alpha_i$ 四个参数） | $n$ 行（第 $i$ 行含 $\alpha_{i-1},a_{i-1},\theta_i,d_i$） |
| $z_i$ 轴 | 关节 $i+1$ 的轴线 | 关节 $i+1$ 的轴线 |
| $x_i$ 轴 | $z_{i-1}$ 与 $z_i$ 的公垂线 | $z_{i-1}$ 与 $z_i$ 的公垂线 |
| 基座 $\{0\}$ | 通常需要额外约定（“第 0 连杆”/工具行） | 直接就是参考坐标系 |
| 常见来源 | 教科书原始定义、部分工业机器人手册、UR 官方文档 | Craig 教材、本库、`demo/*` |

两者**本质区别不在几何，而在「公垂线块挂在哪个关节上」**：
标准 DH 把「从 $z_{i-1}$ 到 $z_i$ 的公垂线」记在第 $i$ 行（与关节 $i$ 的变量同行）；
改进 DH 把同一段公垂线记为 $(\alpha_{i-1}, a_{i-1})$，挂在第 $i$ 个变换的**左侧**。
因此转换在数学上就是「公垂线块整体后移一行」+ 补齐首尾。

---

## 2. 坐标系差异图解

```mermaid
flowchart LR
    subgraph S["标准 DH：公垂线块与关节变量同行"]
        direction LR
        s0["基座 0"] --> s1["Z1 = Rz(theta1)Dz(d1)"] --> s2["X1 = Dx(a1)Rx(alpha1)"] --> s3["Z2"] --> s4["X2"] --> s5["..."] --> s6["Zn"] --> s7["Xn = 工具块"]
    end
    subgraph M["改进 DH：公垂线块整体左移一行"]
        direction LR
        m0["X0 = Rx(0)Dx(0) = I"] --> m1["Z1"] --> m2["X1 = Rx(alpha1)Dx(a1)"] --> m3["Z2"] --> m4["..."] --> m5["Zn"] --> m6["Xn = 末端补偿 E"]
    end
    S --> M
```

```mermaid
flowchart TD
    a["标准 DH 链：Z1 X1 Z2 X2 ... Zn Xn"] --> b["利用同轴可交换性 X_i = Dx(ai)Rx(alphai) = Rx(alphai)Dx(ai)"]
    b --> c["左侧补入单位块 X0 = I：I Z1 X1 Z2 ... Xn"]
    c --> d["按改进 DH 的空位重新配对：X0 Z1 X1 Z2 ... X(n-1) Zn"]
    d --> e["多出的 Xn 无法左移（Rx 与 Rz 不可交换）"]
    e --> f["结果：T_sdh = T_mdh · Xn，即 base_bias = I，tool_bias = Rx(alphan)Dx(an)"]
```

标准 DH 的第 $i$ 行把「$z_{i-1}\to z_i$ 的公垂线」$\{a_i,\alpha_i\}$ 与关节 $i$ 的变量 $\theta_i$（或 $d_i$）放在一起；
改进 DH 中同一段公垂线的下标是 $i-1$，出现在第 $i$ 个变换的最左边。除此之外两套约定的 $z$、$x$ 轴定义完全相同，
所以除了「整体错位一行」以外不需要任何几何重排。

---

## 3. 完整推导

### 3.1 把两种链写成「块」的乘积

记两个常量块

$$
Z_i = R_z(\theta_i)D_z(d_i)\quad(\text{含关节变量}),\qquad
X_i = D_x(a_i)R_x(\alpha_i) = R_x(\alpha_i)D_x(a_i)\quad(\text{公垂线块，常量})
$$

- 最后一步等号成立，是因为 $R_x$ 与 $D_x$ 都是绕/沿**同一条 $x$ 轴**的基本变换，二者严格可交换
  （$R_z$ 与 $D_z$ 同理）。这条交换性正是整个转换能够成立的关键。

于是标准 DH 的整链为

$$
T_{sdh} = Z_1X_1Z_2X_2\cdots Z_nX_n \tag{1}
$$

改进 DH 的整链（记 $X'_j = R_x(\alpha'_j)D_x(a'_j)$，$Z'_j = R_z(\theta'_j)D_z(d'_j)$）为

$$
T_{mdh} = X'_0Z'_1X'_1Z'_2\cdots X'_{n-1}Z'_n \tag{2}
$$

即改进 DH 在 $n$ 个关节块前后各有 $n$ 个（共 $n+1$ 个）公垂线空位，其中第 1 个是 $X'_0$。

### 3.2 逐块匹配

把 (1) 式最左侧补入一个单位块 $X'_0 = I$：

$$
T_{sdh} = \underbrace{I}_{X'_0}\,Z_1\,X_1\,Z_2\,X_2\cdots Z_n\,X_n
$$

再把 (2) 式的空位按位置对齐，取

$$
Z'_i = Z_i\ (i=1\dots n),\qquad X'_i = X_i\ (i=1\dots n-1),\qquad X'_0 = I
$$

得到

$$
T_{sdh} = \underbrace{X'_0Z'_1X'_1Z'_2\cdots X'_{n-1}Z'_n}_{T_{mdh}}\cdot X_n
= T_{mdh}\cdot X_n \tag{3}
$$

(1) 式共有 $2n$ 个块，而改进 DH 的对称形式只提供 $n$ 个关节块与 $n$ 个公垂线块，最后多出的 $X_n$ 无法再向左移动
（$R_x/D_x$ 与 $R_z/D_z$ 作用于不同轴，不可交换），只能留在最右端，即**末端补偿**。

### 3.3 为什么补偿不能在基座侧

假设存在常矩阵 $B$ 使 $T_{sdh} = B\,T_{mdh}$，由 (3) 式

$$
B = T_{sdh}T_{mdh}^{-1} = T_{mdh}X_nT_{mdh}^{-1}
$$

是 $X_n$ 的**相似变换**：只要 $X_n \ne I$，它就随位形 $q$ 变化（见第 5 节实测：跨位形的最大偏差约 $10^3$ 量级），
不可能是一个常数。所以正确关系只能是右乘 $E$，不存在「把补偿搬到基座」的等价写法。

---

## 4. 参数映射与补偿

### 4.1 映射表

标准 DH 表（第 1 行在前，共 $n$ 行）$\to$ 改进 DH 表：

| 改进 DH 行 $i$ | $\alpha'_{i-1}$ | $a'_{i-1}$ | $\theta'_i$ | $d'_i$ |
| --- | --- | --- | --- | --- |
| $i=1$ | $0$ | $0$ | $\theta_1$ | $d_1$ |
| $2 \le i \le n$ | $\alpha_{i-1}$ | $a_{i-1}$ | $\theta_i$ | $d_i$ |

用源码的语言（0 基下标，`sdh[i]` 为第 $i+1$ 行）：

```
mdh[i].alpha = (i == 0) ? 0 : sdh[i-1].alpha
mdh[i].a     = (i == 0) ? 0 : sdh[i-1].a
mdh[i].theta = sdh[i].theta
mdh[i].d     = sdh[i].d
```

要点：

- **关节变量顺序不变**：标准 DH 第 $i$ 行的关节变量与改进 DH 第 $i$ 行的关节变量是同一个 $q_i$，
  因此关节类型、限位数组可以原样下行，不需要重排；
- **$\theta$ 常量的语义一致**：`StandardDhLink::theta` 与 `RoboLink` 一样是 $\theta_i$ 的**常量部分**
  （转动关节实际用到的是 $q_i + \theta_i^{\text{const}} + \text{offset}$）。若原表把零位偏置单独列出，
  放进 `theta` 字段即可，库会在 `dh_terms()` 中自动叠加；
- **$d$ 同理**：移动关节实际用到 $q_i + d_i^{\text{const}} + \text{offset}$。

### 4.2 补偿

| 补偿 | 表达式 | 说明 |
| --- | --- | --- |
| `base_bias` $B$ | $I_{4\times4}$ | 对任何标准 DH 表恒成立（若外部还有安装偏置，调用方自行左乘） |
| `tool_bias` $E$ | $R_x(\alpha_n)D_x(a_n) = D_x(a_n)R_x(\alpha_n)$ | **末行** $(a_n,\alpha_n)$ 构成的常量变换，必须右乘到 `chain.tr(q)` 之后 |

$$
E=\begin{bmatrix}
1 & 0 & 0 & a_n\\
0 & \cos\alpha_n & -\sin\alpha_n & 0\\
0 & \sin\alpha_n & \cos\alpha_n & 0\\
0 & 0 & 0 & 1
\end{bmatrix}
$$

配套用法（`form_sdh()` 的注释与此一致）：

```cpp
std::vector<rbs::RoboLink<double>> links =
        rbs::form_sdh<double, rbs::AngleUnit::DEG>(table, types, qlim, &base_bias, &tool_bias);
rbs::RoboChain<6, 6, double, rbs::AngleUnit::DEG> chain("puma560", links);

// 标准 DH 模型的末端变换：
Eigen::Matrix4d T_sdh = base_bias * chain.tr(q) * tool_bias;   // = I * tr * E
// 若只关心改进 DH 自身的末端坐标系（例如做改进 DH 概念的 IK），直接用 chain.tr(q)
```

当**末行满足 $a_n = 0$ 且 $\alpha_n = 0$** 时 $E = I$，两套模型给出完全相同的末端变换
（PUMA560、UR5 都属于这种情况）。否则 $E$ 不可省略，忽略它的误差量级约为 $|a_n|$（见 5.2 与 5.3）。

---

## 5. 数值验证

验证方法：用 Eigen 独立实现标准 DH 链 $T_{sdh}=\prod_i R_z(\theta_i)D_z(d_i)D_x(a_i)R_x(\alpha_i)$（不依赖任何记忆的公式），
再用本库 `form_sdh()` 生成改进 DH 链，检查残差 $\max|T_{sdh} - B\,T_{mdh}E|$；
同时用「逐位形解出的补偿 $E_k=T_{mdh}(q_k)^{-1}T_{sdh}(q_k)$ 在位形间的散布」判断常量补偿是否存在。
所有实验程序位于 `/tmp`（临时脚本，未入库），最终结论已固化为单元测试 `test/robolink_stdh_test.cpp`。

### 5.1 随机机型 / 常量补偿的存在性

- 200 组随机机型（$n=3\dots7$，转动与移动关节随机混合，$a,d\in[-500,500]$ mm，$\alpha\in[-3,3]$ rad）
  × 每组 20 个随机关节量：$\max|T_{sdh} - T_{mdh}E| = 9.1\times10^{-13}$，即**机器精度量级**，关系是精确恒等式；
- 同一组数据中，$E_k$ 在位形间的散布为 $4.5\times10^{-13}\sim6.8\times10^{-13}$（常量，验证成立）；
- 而左侧补偿 $B_k = T_{sdh}(q_k)T_{mdh}(q_k)^{-1}$ 的位形间散布为 $2.9\times10^2\sim3.1\times10^3$，
  证明**不存在**常量基座补偿（与 3.3 的推导一致）；
- 作为反例，另外两种「想当然」的映射被证伪：
  - 「$(\alpha,a)$ 不移动下标」（改进 DH 第 $i$ 行直接用 $\alpha_i,a_i$）：常量补偿的散布约 $1.7\times10^3\sim3.0\times10^3$；
  - 「$\alpha$ 取负并错位一行、$a$ 原地不动」：散布约 $2.2\times10^3\sim4.3\times10^3$。

### 5.2 真实机器人：PUMA560

标准 DH 参数表（长度 mm，角度 deg；Robotics Toolbox / Unimation 公开值）：

| $i$ | $\theta_i$ | $d_i$ | $a_i$ | $\alpha_i$ | 关节 |
| --- | --- | --- | --- | --- | --- |
| 1 | $q_1$ | 0 | 0 | $90°$ | 转动 |
| 2 | $q_2$ | 0 | 431.8 | $0°$ | 转动 |
| 3 | $q_3$ | 150.05 | 20.3 | $-90°$ | 转动 |
| 4 | $q_4$ | 431.8 | 0 | $90°$ | 转动 |
| 5 | $q_5$ | 0 | 0 | $-90°$ | 转动 |
| 6 | $q_6$ | 0 | 0 | $0°$ | 转动 |

转换得到（`form_sdh()` 输出，$\theta$ 常量均为 0）：

| $i$ | $\alpha_{i-1}$ | $a_{i-1}$ | $d_i$ |
| --- | --- | --- | --- |
| 1 | $0°$ | 0 | 0 |
| 2 | $90°$ | 0 | 0 |
| 3 | $0°$ | 431.8 | 150.05 |
| 4 | $-90°$ | 20.3 | 431.8 |
| 5 | $90°$ | 0 | 0 |
| 6 | $-90°$ | 0 | 0 |

末行 $a_6=\alpha_6=0 \Rightarrow E=I$。
16 组随机关节量（$|\theta|\le175°$）上，$\max|T_{sdh}-T_{mdh}| = 1.14\times10^{-13}$（单位测试记录值 $1.1\times10^{-13}$）。

### 5.3 含移动关节 + 非零末行：SCARA 型 4 自由度（R,R,P,R）

| $i$ | $\theta_i$ | $d_i$ | $a_i$ | $\alpha_i$ | 关节 |
| --- | --- | --- | --- | --- | --- |
| 1 | $q_1$ | 100 | 200 | $0°$ | 转动 |
| 2 | $q_2$ | 0 | 150 | $180°$ | 转动 |
| 3 | $0$ | $q_3$ | 0 | $0°$ | **移动** |
| 4 | $q_4$ | 50 | 30 | $20°$（倾斜工具） | 转动 |

转换后末行 $a_4=30$ mm、$\alpha_4=20°$，因此 $E=R_x(20°)D_x(30\ \text{mm})\ne I$。
16 组随机关节量（含移动关节 $q_3\in[5,295]$ mm）：

| 用法 | 残差 |
| --- | --- |
| $B\,T_{mdh}E$（正确） | $2.8\times10^{-14}$ |
| $B\,T_{mdh}$（漏掉 $E$） | $3.0\times10^{1}$ mm |
| 位姿通道 `trvec2tform(fk(q)) * E` 与 $T_{sdh}$ 对比（$q=\{30,-40,120,25\}$） | $2.2\times10^{-16}$ |

### 5.4 UR5（弧度制，double）

UR 官方发布的是标准 DH 表（长度换算为 mm，角度用弧度）：$a=[0,-425,-392.25,0,0,0]$，
$d=[89.159,0,0,109.15,94.65,82.3]$，$\alpha=[+\pi/2,0,0,+\pi/2,-\pi/2,0]$。
末行 $a_6=\alpha_6=0 \Rightarrow E=I$；$q\in[-\pi,\pi]^6$ 的 16 组随机位形：$\max|T_{sdh}-T_{mdh}|=1.14\times10^{-13}$。
（`UNIT = AngleUnit::RAD` 时 $\theta,\alpha$ 按弧度直接存储，见 5.5。）

### 5.5 精度与单位

| 配置 | 位形数 | 最大残差 | 容差 |
| --- | --- | --- | --- |
| PUMA560，double，DEG | 16 | $1.1\times10^{-13}$ | $10^{-9}$ |
| SCARA RRP+R，double，DEG（含移动关节、$E\ne I$） | 16 | $2.8\times10^{-14}$ | $10^{-9}$ |
| UR5，double，RAD | 16 | $1.1\times10^{-13}$ | $10^{-9}$ |
| 3R 教学臂，**float**，DEG | 16 | $2.4\times10^{-5}$ | $10^{-3}$ |

残差都是「绝对量」，单位 mm：double 下即为机器精度；float 下的 $2.4\times10^{-5}$ 与
float 相对精度 $1.2\times10^{-7}$ 乘以臂长量级（约 150 mm）一致，属正常范围。

---

## 6. API 与例程

### 6.1 接口

```cpp
template<typename FP = double>
struct StandardDhLink {
    FP theta{0}; // θ_i 的常量部分（转动关节的实际 θ = q + theta + offset），单位 UNIT
    FP d{0};     // d_i 的常量部分（移动关节的实际 d = q + d + offset），单位 mm
    FP a{0};     // 公垂线长度，单位 mm
    FP alpha{0}; // 扭角，单位 UNIT
};

template<typename FP = double, AngleUnit UNIT = AngleUnit::DEG>
auto form_sdh(
        const std::vector<StandardDhLink<FP>> &sdh,
        const std::vector<JointType> &types,
        const std::vector<VecX<2, FP>> &qlim,
        MatX<4, 4, FP> *base_bias = nullptr,
        MatX<4, 4, FP> *tool_bias = nullptr)
        -> std::vector<RoboLink<FP, UNIT>>;
```

- 三个输入数组长度必须一致且非空，否则抛 `std::invalid_argument`；非法限位由 `RoboLink` 构造函数抛出同样的异常；
- 返回的连杆命名为 `L1…Ln`，关节类型/限位与输入一一对应；
- 两个输出指针可选：`base_bias` 恒为单位矩阵（保留给带安装偏置的调用方），`tool_bias` 为 $E=R_x(\alpha_n)D_x(a_n)$。

### 6.2 与 `RoboChain` 的配套用法

```cpp
#include "robospace/robokinematic.hpp"

const std::vector<rbs::StandardDhLink<double>> table = {
    { 0.0, 0.0,    0.0,  90.0 },   // theta, d, a, alpha（度 / mm）
    { 0.0, 0.0,  431.8,   0.0 },
    { 0.0, 150.05, 20.3, -90.0 },
    { 0.0, 431.8,  0.0,  90.0 },
    { 0.0, 0.0,    0.0, -90.0 },
    { 0.0, 0.0,    0.0,   0.0 },
};
const std::vector<rbs::JointType> types(6, rbs::JointType::REVOLUTE);
const std::vector<rbs::VecX<2, double>> qlim(6, rbs::VecX<2, double>{ -180.0, 180.0 });

rbs::MatX<4, 4, double> base_bias, tool_bias;
auto links = rbs::form_sdh<double, rbs::AngleUnit::DEG>(table, types, qlim, &base_bias, &tool_bias);
rbs::RoboChain<6, 6, double, rbs::AngleUnit::DEG> chain("puma560", links);

rbs::VecX<6, double> q = { 30.0, -40.0, 50.0, -30.0, 60.0, 20.0 };
Eigen::Matrix4d T_stdh = base_bias * chain.tr(q) * tool_bias;  // 与标准 DH 定义完全一致
rbs::PoseVec<double> pose = chain.fk(q);                           // 改进 DH 模型的末端位姿
```

### 6.3 例程

`demo/demo_puma560.cpp`（构建目标 `demo_puma560`）依次演示：

1. 打印 PUMA560 的标准 DH 参数表 → 转换后的改进 DH 参数表 + 补偿；
2. 同一关节量下两套建模的 $T_{sdh}$、$T_{mdh}$ 与残差（实测 $7.1\times10^{-15}$）；
3. 给末行补一个 $a_6=30$ mm、$\alpha_6=20°$ 的倾斜工具，对比「用 $E$」与「漏 $E$」的残差
   （$7.1\times10^{-15}$ vs $2.7\times10^{1}$）；
4. 用转换后的改进 DH 模型做一次 IK 往返（目标由 FK 生成），位姿残差 $1.0\times10^{-10}$。

---

## 7. 适用条件与已知限制

1. **适用**：任何用标准 DH 描述的**开链串联**机器人，每行一个关节变量，行序为 $1\ldots n$。
   转动/移动关节均适用（推导只用到块的位置关系，与关节类型无关），$\alpha$ 取 $0/±90°/180°$ 或任意值均可。
2. **末端补偿**：末行满足 $a_n=\alpha_n=0$ 时 $E=I$；否则必须右乘 $E$。
   若原表额外接了一段「工具行」，两种处理都可以：
   - 把工具行当作第 $n+1$ 行一起传入，则 $E=R_x(\alpha_{n+1})D_x(a_{n+1})$；
   - 或按本库惯例把工具行写成 `qlim = {0, 0}` 的锁定关节（见 `doc/07` §2.2）。
3. **基座补偿**：恒为 $I$，不存在等价的「基座侧」写法（见 3.3 的证明与 5.1 的实测）。
   若机器人在外部还有安装偏置（例如装在导轨/立柱上），请在 `base_bias` 之外自行左乘。
4. **单位**：长度固定 mm；角度由 `UNIT` 决定，默认度。`StandardDhLink` 的 `alpha/theta` 与 `qlim`（转动关节）都按 `UNIT` 解释。
5. **不改变关节顺序与关节类型**：转换只搬动 $(\alpha,a)$，$q_i$ 的下标不变。
6. **奇异/退化构型无关**：转换是纯代数恒等式（$R_x$ 与 $D_x$ 同轴可交换），
   与是否接近奇异无关；$\alpha=0/180°$、$a=0$、$z$ 轴平行等退化情形也照样成立。
7. **精度**：double 下残差为机器精度（绝对量约 $10^{-13}$ mm）；float 下约 $10^{-5}$ mm，与其相对精度一致。
8. **不涉及**闭链/并联机构、非 DH 模型（PoE、URDF 关节树）之间的换算。

---

## 8. 常见问题

**Q1：为什么我转换出来的改进 DH 表和 Robotics Toolbox 里现成的 `Puma560`（MDH）表逐项不一样？**
因为那是**另一套坐标系分配**下的改进 DH 模型，而不是对同一组连杆坐标系做「下标平移」的结果。
实测：把 Toolbox 的 MDH 表与本表的标准 DH 表放在一起，$B_q=T_{sdh}(q)T_{toolbox}^{-1}(q)$ 在位形间的散布约 $9.8\times10^2$，
即二者之间**不存在**固定变换关系，它们是描述同一段几何的两种不同连杆坐标系方案。
由此可以推出一条实用判据：**转换是否正确的唯一标准是 FK 是否严格一致**（本库用 $T_{sdh}=B\,T_{mdh}E$ 逐位形验证到 $10^{-13}$），
而不是与某张现成的 MDH 表逐项对齐。

**Q2：参数下标到底往哪个方向平移？**
$(\alpha,a)$ **向后**平移一位（改进 DH 第 $i$ 行取标准 DH 第 $i-1$ 行），首行补 $(0,0)$，末行多出的 $(\alpha_n,a_n)$ 变成末端补偿 $E$。
反方向的平移（第 $i$ 行取第 $i+1$ 行）在数学上不成立：它要求把 $R_x(\alpha)D_x(a)$ 从 $R_z(\theta)D_z(d)$ 的**右边**搬到**左边**，
而这两组变换不可交换。

**Q3：能不能不乘 $E$，直接把 $E$ 塞进最后一个连杆？**
不行。最后一个连杆的 $(\alpha_{n-1},a_{n-1})$ 位于 $R_z(\theta_n)D_z(d_n)$ 之**前**，
而 $E$ 需要出现在最后一个关节块之**后**；$R_z(\theta_n)D_z(d_n)R_x(\alpha_n)D_x(a_n)$ 无法写成单个改进 DH 连杆的形式。

**Q4：$\theta_i$ 的常量偏置、`offset` 怎么处理？**
`StandardDhLink::theta` 是 $\theta_i$ 的常量部分，`StandardDhLink::d` 是 $d_i$ 的常量部分，
语义与 `RoboLink` 完全一致：转动关节 $\theta = q+\theta^{\text{const}}+\text{offset}$，移动关节 $d=q+d^{\text{const}}+\text{offset}$。
原表若单独给零位偏置，放进 `theta`（或 `d`）即可；转换函数把 `offset` 置 0。

**Q5：转换结果可以用来做 IK/雅可比吗？**
可以。`form_sdh()` 返回的就是标准 `RoboLink` 列表，直接喂给 `RoboChain` 即可。
注意此时 `chain.tr(q)` 给出的是**改进 DH 的末端坐标系**，要得到标准 DH 的末端位姿需要再右乘 `tool_bias`
（`demo_puma560.cpp` 第 4 节即按此做点到点 IK）。
