/**
 * @file demo_iiwa7.cpp
 * @brief Real robot example: KUKA LBR iiwa 7 R800, a 7-axis collaborative arm.
 *
 *        Two models are presented, both from the SAME published iiwa table:
 *          A. the complete 7-joint arm - a redundant manipulator (7 joints, 6-D pose task), shown as
 *             a point-to-point transfer with its initial pose, desired pose and motion process;
 *          B. its FIRST THREE joints - a real 3R position arm whose position Jacobian has rank 2, so
 *             the tool point is confined to a sphere and no arbitrary Cartesian target exists. This is
 *             an honest way to demonstrate the rank deficiency using a real robot instead of an
 *             invented teaching model (no industrial 3R robot with published DH parameters exists).
 *
 *        Modified DH as published (no conversion needed), lengths mm, angles deg, ZYX euler order.
 *
 *        Run:  ./build/demo_iiwa7
 *        View: uv run demo/run_demo.py --demo demo_iiwa7
 */

#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <vector>

#include "demo_models.h"
#include "demo_runner.h"
#include "robospace/robokinematic.hpp"

namespace rbs = robospace;
using demo::AngleUnit;
using demo::JointType;

int main()
{
    /* ================================================================ A. full 7-joint arm */
    const demo::Spec &spec = demo::iiwa7_spec();
    const std::vector<rbs::RoboLink<double>> links = demo::iiwa7_links();
    rbs::RoboChain<6, 7, double, AngleUnit::DEG> iiwa(spec.id, links);
    const rbs::VecX<7, double> q_init = demo::to_vec<7>(spec.q_init);

    std::cout << "================ KUKA LBR iiwa 7 R800 (demo_iiwa7) ================\n";
    demo::print_provenance(spec, links.size(), 6);

    demo::rule("A1] 改进 DH 参数表（文献原表，无需转换）");
    demo::print_link_table(links);
    std::cout << "  注：d7 = 126 mm 是到法兰的偏置；正是它使零位法兰高度 340+400+400+126 = 1266 mm\n"
              << "      与 KUKA 公布的尺寸 A = 1266 mm 精确相符。\n";

    const rbs::PoseVec<double> home = iiwa.fk(rbs::VecX<7, double>::Zero(), false, "ZYX");
    std::cout << "\n  零位自检（所有关节角为 0）：\n";
    demo::print_pose("    末端法兰位姿  :", home);
    std::cout << "    与 KUKA 公布的尺寸 A = 1266 mm 偏差 = " << std::scientific << std::setprecision(3)
              << std::abs(home(2) - 1266.0) << std::defaultfloat << " mm\n";

    demo::rule("A2] 初始位姿 -> 工具路径 -> 运动过程");
    demo::MotionStats<7> st = demo::run_point_to_point(iiwa, spec, q_init, 10, 1e-9);
    demo::print_motion_summary<7, 6>(st);

    demo::rule("A3] 冗余性：7 关节 / 6 维任务");
    const rbs::MatX<6, 7, double> J = iiwa.jacob(q_init);
    std::cout << "  rank(J) = " << rbs::rank(J) << " < 7，说明存在 1 维零空间（自运动）\n";
    const rbs::MatX<7, 6, double> Jp = iiwa.pinvjacob(q_init);
    const rbs::MatX<7, 7, double> N = rbs::MatX<7, 7, double>::Identity() - Jp * J;
    std::cout << "  零空间投影算子 ||I - J+ J|| = " << std::scientific << std::setprecision(3) << N.norm()
              << std::defaultfloat << "（不为 0 -> 冗余自由度的量化证据）\n";

    /* ================================================================ B. first three joints */
    const demo::Spec &spec3 = demo::iiwa3_spec();
    const std::vector<rbs::RoboLink<double>> links3 = demo::iiwa3_links();
    rbs::RoboChain<3, 3, double, AngleUnit::DEG> iiwa3(spec3.id, links3);
    const rbs::VecX<3, double> q3_init = demo::to_vec<3>(spec3.q_init);

    demo::rule("B1] 同一台机器人的前 3 个关节：位置秩退化为 2");
    demo::print_provenance(spec3, links3.size(), 3);
    const rbs::MatX<3, 3, double> J3 = iiwa3.jacob(q3_init);
    std::cout << "  rank(J) = " << rbs::rank(J3) << "（3 个转动关节做位置任务，秩只有 2）\n";
    std::cout << "  第 3 关节的位置雅可比列 = " << std::scientific << std::setprecision(3)
              << J3.col(2).cwiseAbs().maxCoeff() << std::defaultfloat
              << "（恒为 0：该表所有 a 都为 0，末端原点落在关节 3 的轴线上）\n";

    // the invariant: the tool point keeps a constant distance to frame {2}'s origin
    const rbs::MatX<4, 4, double> T2 = iiwa3.tr(q3_init, 0, 2);
    const rbs::VecX<3, double> centre = T2.block<3, 1>(0, 3);
    double r_min = std::numeric_limits<double>::max(), r_max = 0.0;
    for(int a = -170; a <= 170; a += 17) {
        for(int b = -170; b <= 170; b += 17) {
            const rbs::VecX<3, double> qq = { static_cast<double>(a), 40.0, static_cast<double>(b) };
            const double r = (iiwa3.fk(qq, false, "ZYX").head<3>() - centre).norm();
            r_min = std::min(r_min, r);
            r_max = std::max(r_max, r);
        }
    }
    std::cout << "  末端点到 frame{2} 原点的距离：扫描 21x21 组关节角，范围 = " << std::fixed
              << std::setprecision(6) << r_min << " ~ " << r_max << " mm（恒定 -> 末端锁在球面上）\n"
              << std::defaultfloat;
    std::cout << "  结论：3 维位置任务的工作空间只有 2 维，对任意笛卡尔目标位姿做 IK 必然失败，\n"
              << "        因此本机型只做关节空间演示（JSON 中 motion = joint_space）。\n";

    demo::rule("B2] 关节空间运动过程（无笛卡尔目标）");
    const int samples = 60;
    double worst_sphere = 0.0;
    rbs::VecX<3, double> q = q3_init;
    for(int k = 0; k < samples; ++k) {
        const double s = static_cast<double>(k) / (samples - 1);
        const double phi = 2.0 * rbs::kPi<double> * s;
        q = { 60.0 * std::sin(phi), 40.0 + 30.0 * std::sin(phi), -30.0 + 50.0 * std::sin(2.0 * phi) };
        const double r = (iiwa3.fk(q, false, "ZYX").head<3>() - centre).norm();
        worst_sphere = std::max(worst_sphere, std::abs(r - r_min));
        if(k % 10 == 0 || k == samples - 1) {
            const rbs::PoseVec<double> p = iiwa3.fk(q, false, "ZYX");
            std::cout << "    路点 " << std::setw(3) << k << "/" << (samples - 1) << "  s=" << std::fixed
                      << std::setprecision(2) << s << "  q =";
            for(int i = 0; i < 3; ++i) {
                std::cout << std::setw(9) << std::setprecision(2) << q(i);
            }
            std::cout << "   末端位置 " << std::setw(9) << std::setprecision(2) << p(0) << std::setw(9) << p(1)
                      << std::setw(9) << p(2) << " mm   |p - c| = " << std::setprecision(6)
                      << (p.head<3>() - centre).norm() << "\n";
        }
    }
    std::cout << std::defaultfloat << "    全程 |p - frame{2} 原点| 与 400 mm 的最大偏差 = " << std::scientific
              << std::setprecision(3) << worst_sphere << " mm（球面约束始终成立）\n" << std::defaultfloat;

    std::cout << "\n本示例机型的 MuJoCo 可视化：uv run demo/run_demo.py --demo demo_iiwa7\n";
    std::cout << "（7 关节臂播放运动过程并标注初始位姿 / 路径终点；前 3 关节子链展示球面约束）\n";
    std::cout << "\n================ demo_iiwa7 结束 ================\n";
    return 0;
}
