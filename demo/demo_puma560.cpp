/**
 * @file demo_puma560.cpp
 * @brief Real robot example: Unimation PUMA 560, the classic 6-axis industrial arm, plus its
 *        tool-compensated variant.
 *
 *        Section [1] covers the standard DH -> modified DH conversion (the PUMA 560 table is
 *        published in STANDARD DH, so form_sdh() is what turns it into this library's convention),
 *        section [2] is the point-to-point transfer with initial pose, desired pose and the motion
 *        process, and section [3] shows how a NON-TRIVIAL standard DH tool row becomes a locked tool
 *        link in the modified DH chain.
 *
 *        Lengths mm, angles deg, ZYX euler order.
 *
 *        Run:  ./build/demo_puma560
 *        View: uv run demo/run_demo.py --demo demo_puma560
 */

#include <cmath>
#include <iomanip>
#include <iostream>
#include <vector>

#include "demo_models.h"
#include "demo_runner.h"
#include "robospace/robokinematic.hpp"

namespace rbs = robospace;
using demo::AngleUnit;
using demo::JointType;

int main()
{
    /* ================================================================ 1. PUMA 560 */
    const demo::Spec &spec = demo::puma560_spec();
    const std::vector<rbs::StandardDhLink<double>> table = demo::puma560_table();
    const std::vector<rbs::RoboLink<double>> links = demo::puma560_links();
    rbs::RoboChain<6, 6, double, AngleUnit::DEG> puma(spec.id, links);
    const rbs::VecX<6, double> q_init = demo::to_vec<6>(spec.q_init);

    std::cout << "================ Unimation PUMA 560 (demo_puma560) ================\n";
    demo::print_provenance(spec, links.size(), 6);

    demo::rule("1] 标准 DH 表 -> 改进 DH（form_sdh）");
    std::cout << "  发布表为标准 DH；注意关节限位是不对称的（见下表 qlim 列），\n"
              << "  教材里常见的「home 位姿 q2 = -90 deg」在真实 PUMA 560 上超出 [-45, 225] 限位。\n";
    const std::vector<rbs::VecX<2, double>> qlim = demo::puma560_qlim();
    std::cout << std::setw(4) << "i" << std::setw(12) << "theta(deg)" << std::setw(11) << "d(mm)"
              << std::setw(11) << "a(mm)" << std::setw(12) << "alpha(deg)" << std::setw(22) << "qlim(deg)"
              << "\n";
    for(std::size_t i = 0; i < table.size(); ++i) {
        std::cout << std::setw(4) << (i + 1) << std::setw(12) << std::fixed << std::setprecision(2)
                  << table[i].theta << std::setw(11) << table[i].d << std::setw(11) << table[i].a
                  << std::setw(12) << table[i].alpha << std::setw(12) << qlim[i](0) << std::setw(10)
                  << qlim[i](1) << "\n";
    }
    rbs::MatX<4, 4, double> base_bias = rbs::MatX<4, 4, double>::Identity();
    rbs::MatX<4, 4, double> tool_bias = rbs::MatX<4, 4, double>::Identity();
    (void)rbs::form_sdh<double, AngleUnit::DEG>(table, std::vector<JointType>(6, JointType::REVOLUTE), qlim,
                                                &base_bias, &tool_bias);
    std::cout << "  form_sdh 补偿   : |base_bias - I| = " << std::scientific << std::setprecision(3)
              << (base_bias - rbs::MatX<4, 4, double>::Identity()).cwiseAbs().maxCoeff()
              << ", |tool_bias - I| = "
              << (tool_bias - rbs::MatX<4, 4, double>::Identity()).cwiseAbs().maxCoeff() << std::defaultfloat
              << "（末行 a6 = alpha6 = 0 -> 转换后与标准 DH 模型完全等价）\n";

    std::cout << "\n  转换后的改进 DH 表：\n";
    demo::print_link_table(links);

    demo::rule("2] 初始位姿 -> 工具路径 -> 运动过程");
    const rbs::PoseVec<double> zero_pose = puma.fk(rbs::VecX<6, double>::Zero(), false, "ZYX");
    std::cout << "  零位（所有关节角 0）腕心位置参考：\n";
    demo::print_pose("    零位位姿      :", zero_pose);
    demo::MotionStats<6> st = demo::run_point_to_point(puma, spec, q_init, 10, 1e-9);
    demo::print_motion_summary<6, 6>(st);

    /* ================================================================ 3. tool row -> locked link */
    const demo::Spec &spec_tool = demo::puma560_tool_spec();
    const std::vector<rbs::RoboLink<double>> links_tool = demo::puma560_tool_links();
    rbs::RoboChain<6, 7, double, AngleUnit::DEG> tool_chain(spec_tool.id, links_tool);
    const rbs::VecX<7, double> q7_init = demo::to_vec<7>(spec_tool.q_init);

    demo::rule("3] 非平凡工具行（a6 = 30mm, alpha6 = 20deg）-> 锁死工具连杆");
    demo::print_provenance(spec_tool, links_tool.size(), 6);
    demo::print_link_table(links_tool);
    const rbs::MatX<4, 4, double> E = rbs::MatX<4, 4, double>::Identity();
    {
        const double a6 = 30.0, al6 = rbs::deg2rad(20.0);
        rbs::MatX<4, 4, double> Rx = rbs::MatX<4, 4, double>::Identity();
        Rx.block<3, 3>(0, 0) = rbs::eul2rot<double, AngleUnit::DEG>(rbs::VecX<3, double>(20.0, 0.0, 0.0), "ZYX");
        rbs::MatX<4, 4, double> Dx = rbs::MatX<4, 4, double>::Identity();
        Dx(0, 3) = a6;
        (void)al6;
        const rbs::MatX<4, 4, double> E_calc = Rx * Dx;
        const double dev = (tool_chain.tr(q7_init) - puma.tr(q_init) * E_calc).cwiseAbs().maxCoeff();
        std::cout << "  等价性核验：第 7 关节锁死(=0) 时 max|T(0,7) - T(0,6)*Rx(20deg)*Dx(30mm)| = "
                  << std::scientific << std::setprecision(3) << dev << std::defaultfloat
                  << "（锁死连杆 == 标准 DH 的末端补偿 E）\n";
    }
    const rbs::MatX<6, 7, double> J7 = tool_chain.jacob(q7_init);
    std::cout << "  锁死关节的雅可比列：位置行 max = " << std::scientific << std::setprecision(3)
              << J7.block<3, 1>(0, 6).cwiseAbs().maxCoeff() << "，角速度行范数 = "
              << J7.block<3, 1>(3, 6).norm() << std::defaultfloat
              << "\n  注：位置行恒为 0 是「末端原点落在末关节轴线上」定理的结论（与是否锁死无关）；\n"
              << "      锁死只保证该关节在任何运动中都不动。rank(J) = " << rbs::rank(J7) << "（7 列 6 秩）。\n";

    demo::rule("4] 带工具的 PUMA560：初始位姿 -> 工具路径 -> 运动过程");
    demo::MotionStats<7> st_tool = demo::run_point_to_point(tool_chain, spec_tool, q7_init, 10, 1e-9);
    demo::print_motion_summary<7, 6>(st_tool);

    std::cout << "\n本示例机型的 MuJoCo 可视化：uv run demo/run_demo.py --demo demo_puma560\n";
    std::cout << "\n================ demo_puma560 结束 ================\n";
    return 0;
}
