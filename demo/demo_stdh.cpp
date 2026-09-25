/**
 * @file demo_stdh.cpp
 * @brief Teaching example: convert a robot published with the STANDARD (original) DH
 *        convention into this library's modified DH (Craig) chain, then use the converted
 *        model for FK and IK.
 *
 *        Standard DH:  T(i-1, i) = Rz(theta_i) * Dz(d_i) * Dx(a_i) * Rx(alpha_i)
 *        Modified DH:  T(i-1, i) = Rx(alpha) * Dx(a) * Rz(theta) * Dz(d)
 *
 *        The conversion (see robospace/robolink.hpp and doc/08-标准DH到改进DH的转换.md) is an
 *        exact index shift of the (a, alpha) pair plus a constant TOOL compensation:
 *            modified row i:  alpha'_(i-1) = (i == 1) ? 0 : alpha_(i-1)
 *                             a'_(i-1)     = (i == 1) ? 0 : a_(i-1)
 *                             theta'_i     = theta_i,  d'_i = d_i
 *            T_sdh(q) = base_bias * chain.tr(q) * tool_bias,  base_bias = I,
 *            tool_bias = Rx(alpha_n) * Dx(a_n)
 *
 *        Sample robot: PUMA560 (standard DH table from the Robotics Toolbox), lengths in mm,
 *        angles in deg. Its last row has a_6 = alpha_6 = 0, so the tool bias is the identity;
 *        section [2] also shows a biased case (a tool tilted by 20 deg at 30 mm).
 *
 *        Sections:
 *          1. standard DH table -> converted modified DH table + the base/tool compensation
 *          2. FK of the modified chain against the standard DH definition (residual printed)
 *          3. a last row with a_n != 0 / alpha_n != 0: the tool bias is mandatory
 *          4. IK round trip on the converted model (target pose taken from its own FK)
 */

#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "robospace/robokinematic.hpp"
#include "robospace/robomath.hpp"

namespace rbs = robospace;
using rbs::AngleUnit;
using rbs::JointType;

namespace {

// ---------------------------------------------------------------------------------------
// Independent standard DH implementation (Eigen only), used as the ground truth here
// ---------------------------------------------------------------------------------------
Eigen::Matrix4d rx(double t)
{
    Eigen::Matrix4d m = Eigen::Matrix4d::Identity();
    m.block<3, 3>(0, 0) = Eigen::AngleAxisd(t, Eigen::Vector3d::UnitX()).toRotationMatrix();
    return m;
}

Eigen::Matrix4d rz(double t)
{
    Eigen::Matrix4d m = Eigen::Matrix4d::Identity();
    m.block<3, 3>(0, 0) = Eigen::AngleAxisd(t, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    return m;
}

Eigen::Matrix4d dx(double a)
{
    Eigen::Matrix4d m = Eigen::Matrix4d::Identity();
    m(0, 3) = a;
    return m;
}

Eigen::Matrix4d dz(double d)
{
    Eigen::Matrix4d m = Eigen::Matrix4d::Identity();
    m(2, 3) = d;
    return m;
}

// T_sdh = prod Rz(theta) Dz(d) Dx(a) Rx(alpha); angles in radians, lengths in mm
Eigen::Matrix4d sdhFk(const std::vector<rbs::StandardDhLink<double>> &table,
                      const std::vector<JointType> &types,
                      const rbs::VecX<6, double> &q_deg)
{
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    for(std::size_t i = 0; i < table.size(); ++i) {
        const double q = rbs::deg2rad<double>(q_deg(static_cast<int>(i)));
        const double theta = (types[i] == JointType::REVOLUTE) ? rbs::deg2rad<double>(table[i].theta) + q
                                                              : rbs::deg2rad<double>(table[i].theta);
        const double d = (types[i] == JointType::PRISMATIC) ? table[i].d + q : table[i].d;
        T = T * rz(theta) * dz(d) * dx(table[i].a) * rx(rbs::deg2rad<double>(table[i].alpha));
    }
    return T;
}

// PUMA560 standard DH table (Robotics Toolbox values): theta(deg), d(mm), a(mm), alpha(deg)
std::vector<rbs::StandardDhLink<double>> puma560Table()
{
    return {
        { 0.0, 0.0, 0.0, 90.0 },      //
        { 0.0, 0.0, 431.8, 0.0 },     //
        { 0.0, 150.05, 20.3, -90.0 }, //
        { 0.0, 431.8, 0.0, 90.0 },    //
        { 0.0, 0.0, 0.0, -90.0 },     //
        { 0.0, 0.0, 0.0, 0.0 },       //
    };
}

void printTable(const std::vector<rbs::StandardDhLink<double>> &table, const std::vector<JointType> &types)
{
    std::cout << std::setw(4) << "i" << std::setw(12) << "theta(deg)" << std::setw(12) << "d(mm)" << std::setw(12)
              << "a(mm)" << std::setw(12) << "alpha(deg)" << std::setw(12) << "type" << "\n";
    for(std::size_t i = 0; i < table.size(); ++i) {
        std::cout << std::setw(4) << (i + 1) << std::setw(12) << std::fixed << std::setprecision(3) << table[i].theta
                  << std::setw(12) << table[i].d << std::setw(12) << table[i].a << std::setw(12) << table[i].alpha
                  << std::setw(12) << (types[i] == JointType::REVOLUTE ? "REVOLUTE" : "PRISMATIC") << "\n";
    }
}

void printLinks(const std::vector<rbs::RoboLink<double>> &links)
{
    std::cout << std::setw(4) << "i" << std::setw(8) << "name" << std::setw(12) << "alpha(deg)" << std::setw(12)
              << "a(mm)" << std::setw(12) << "d(mm)" << std::setw(12) << "theta(deg)" << std::setw(12) << "type"
              << "\n";
    for(std::size_t i = 0; i < links.size(); ++i) {
        const rbs::RoboLink<double> &l = links[i];
        std::cout << std::setw(4) << (i + 1) << std::setw(8) << l.name() << std::setw(12) << std::fixed
                  << std::setprecision(3) << l.alpha() << std::setw(12) << l.a() << std::setw(12) << l.d()
                  << std::setw(12) << l.theta() << std::setw(12)
                  << (l.jtype() == JointType::REVOLUTE ? "REVOLUTE" : "PRISMATIC") << "\n";
    }
}

void printMat(const char *label, const Eigen::Matrix4d &T)
{
    std::cout << label << "\n" << std::fixed << std::setprecision(4) << T << "\n";
}

} // namespace

int main()
{
    std::cout << "================ 标准 DH -> 改进 DH 转换 (demo_stdh) ================\n";
    std::cout << "标准 DH:  T(i-1,i) = Rz(theta)Dz(d)Dx(a)Rx(alpha)\n";
    std::cout << "改进 DH:  T(i-1,i) = Rx(alpha)Dx(a)Rz(theta)Dz(d)  (本库约定)\n";
    std::cout << "关系:     T_sdh(q) = base_bias * chain.tr(q) * tool_bias\n\n";

    const auto table = puma560Table();
    const std::vector<JointType> types(6, JointType::REVOLUTE);
    const std::vector<rbs::VecX<2, double>> qlim(6, rbs::VecX<2, double>{ -180.0, 180.0 });

    /* ---------- 1. 参数表与转换结果 ---------- */
    std::cout << "[1] 样本机器人 PUMA560 的标准 DH 参数表（长度 mm，角度 deg）\n";
    printTable(table, types);
    std::cout << "\n";

    Eigen::Matrix4d base_bias = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d tool_bias = Eigen::Matrix4d::Identity();
    std::vector<rbs::RoboLink<double>> links =
            rbs::form_sdh<double, AngleUnit::DEG>(table, types, qlim, &base_bias, &tool_bias);

    std::cout << "    转换得到的改进 DH 参数表：(a, alpha) 下标整体后移一行，theta / d 留在本行\n";
    printLinks(links);
    std::cout << "\n    基座补偿 base_bias = I；末端补偿 tool_bias = Rx(alpha_6)Dx(a_6)\n";
    std::cout << "    last row: a_6 = " << table[5].a << " mm, alpha_6 = " << table[5].alpha
              << " deg -> tool_bias = I\n\n";

    const rbs::VecX<6, double> q = { 30.0, -40.0, 50.0, -30.0, 60.0, 20.0 };
    rbs::RoboChain<6, 6, double, AngleUnit::DEG> chain("puma560_stdh", links);

    const Eigen::Matrix4d T_sdh = sdhFk(table, types, q);
    const Eigen::Matrix4d T_mdh = base_bias * chain.tr(q) * tool_bias;

    std::cout << "[2] 两套建模的正运动学对比，关节角 q = [";
    for(int i = 0; i < 6; ++i) {
        std::cout << q(i) << (i < 5 ? ", " : "");
    }
    std::cout << "] deg\n";
    printMat("    标准 DH 链 T_sdh:", T_sdh);
    printMat("    改进 DH 链 T_mdh (base*tr*tool):", T_mdh);
    std::cout << "    最大残差 max|T_sdh - T_mdh| = " << std::scientific << std::setprecision(3)
              << (T_sdh - T_mdh).cwiseAbs().maxCoeff() << " (机器精度量级)\n\n";

    /* ---------- 3. 末端补偿不可省略的情形 ---------- */
    std::cout << "[3] 末端补偿为何必须：给 PUMA560 的末行加一个倾斜工具 a_6 = 30 mm, alpha_6 = 20 deg\n";
    auto tool_table = table;
    tool_table[5].a = 30.0;
    tool_table[5].alpha = 20.0;
    Eigen::Matrix4d tool_bias2 = Eigen::Matrix4d::Identity();
    std::vector<rbs::RoboLink<double>> links2 =
            rbs::form_sdh<double, AngleUnit::DEG>(tool_table, types, qlim, nullptr, &tool_bias2);
    rbs::RoboChain<6, 6, double, AngleUnit::DEG> chain2("puma560_tool", links2);
    const Eigen::Matrix4d T_sdh2 = sdhFk(tool_table, types, q);
    const Eigen::Matrix4d T_mdh2 = chain2.tr(q);
    std::cout << "    使用 tool_bias 后残差 = " << std::scientific << std::setprecision(3)
              << (T_sdh2 - T_mdh2 * tool_bias2).cwiseAbs().maxCoeff() << "\n";
    std::cout << "    忽略 tool_bias 时的残差 = " << (T_sdh2 - T_mdh2).cwiseAbs().maxCoeff()
              << "（约等于 a_6 = 30 mm，因此 6 自由度位姿会明显偏差）\n\n";

    /* ---------- 4. IK 往返 ---------- */
    std::cout << "[4] 用转换后的改进 DH 模型做一次 IK 往返（目标由 FK 生成）\n";
    const rbs::CPt<double> target = chain.fk(q, false, "ZYX");
    std::cout << "    目标位姿 [x,y,z,rx,ry,rz] = ";
    for(int i = 0; i < 6; ++i) {
        std::cout << std::setw(11) << std::fixed << std::setprecision(3) << target(i);
    }
    std::cout << "\n";
    try {
        const rbs::VecX<6, double> q0 = rbs::VecX<6, double>::Zero();
        const rbs::VecX<6, double> qi = chain.ik(target, q0, 1e-9, 3000, "ZYX");
        std::cout << "    IK 解 q = ";
        for(int i = 0; i < 6; ++i) {
            std::cout << std::setw(11) << std::fixed << std::setprecision(3) << qi(i);
        }
        std::cout << " deg\n";
        const rbs::CPt<double> pose_i = chain.fk(qi);
        const Eigen::Matrix4d T_i = rbs::trvec2tform<double, AngleUnit::DEG>(pose_i) * tool_bias;
        std::cout << "    IK 解与标准 DH 链目标的位姿残差 max|T_sdh(q) - T_sdh(q_ik)| = " << std::scientific
                  << std::setprecision(3) << (T_sdh - T_i).cwiseAbs().maxCoeff() << "\n";
        std::cout << "    说明：IK 为局部数值解法，解可能与原 q 不同（关节空间有多解），但末端位姿一致\n";
    } catch(const std::exception &e) {
        std::cout << "    #! IK 求解失败: " << e.what() << "\n";
    }

    // MuJoCo visualisation of exactly the models shown above (see demo/mujoco/README.md)
    std::cout << "\n本示例机型的 MuJoCo 可视化：bash demo/run_mujoco.sh --demo demo_stdh\n";

    std::cout << "\n================ demo_stdh 结束 ================\n";
    return 0;
}
