/**
 * @file demo_cartesian.cpp
 * @brief Real robot example: a three-axis cartesian / gantry robot (three PRISMATIC joints).
 *
 *        This is the third real machine family after the articulated arm (UR5 / PUMA 560) and the
 *        SCARA, and it is the cleanest illustration of what makes a cartesian robot special: its
 *        Jacobian is CONSTANT and ORTHOGONAL, independent of the configuration, so the tool point
 *        moves by exactly the same amount as the joints (up to a fixed axis permutation).
 *
 *        Note on the model: no manufacturer publishes a DH table for a gantry, so the DH STRUCTURE is
 *        the standard orthogonal construction while the STROKES come from the Yamaha XY-X / MXYx
 *        catalogue (X 1000 mm, Y 700 mm, Z 200 mm of travel). Under modified DH the first joint axis
 *        is necessarily +-z0, so J comes out as a permutation matrix rather than the identity; the
 *        links are named after the world axis each one moves.
 *
 *        Lengths mm, angles deg. Position task, TASK_DIM = 3.
 *
 *        Run:  ./build/demo_cartesian
 *        View: uv run demo/run_demo.py --demo demo_cartesian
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
    const demo::Spec &spec = demo::cartesian3_spec();
    const std::vector<rbs::RoboLink<double>> links = demo::cartesian3_links();
    rbs::RoboChain<3, 3, double, AngleUnit::DEG> gantry(spec.id, links);
    const rbs::VecX<3, double> q_init = demo::to_vec<3>(spec.q_init);

    std::cout << "================ 三轴直角坐标机器人 (demo_cartesian) ================\n";
    demo::print_provenance(spec, links.size(), 3);
    std::cout << "  说明：直角坐标机型没有厂商公开的 DH 表，因此 DH 结构取标准正交构型，\n"
              << "        行程取自 Yamaha XY-X / MXYx 官方目录（X 1000 / Y 700 / Z 200 mm）。\n";
    std::cout << "        另注：三行 alpha 全为 0 的「直角坐标 DH 表」会把三个轴压到同一条直线上，是错误的。\n";

    demo::rule("1] 改进 DH 表（注意 alpha = 0, -90, +90 的正交构型）");
    demo::print_link_table(links);
    std::cout << "  MDH 下第一个关节轴必然是 +-z0（绕 x 的扭转只能把 z 映射到 +-y），\n"
              << "  所以本构型的三个关节分别沿世界 z / y / x 轴移动，连杆按所移动的世界轴命名。\n";

    demo::rule("2] 雅可比是常数正交（置换）矩阵");
    const rbs::MatX<3, 3, double> J = gantry.jacob(q_init);
    std::cout << "  J(初始位姿) =\n";
    for(int r = 0; r < 3; ++r) {
        std::cout << "      " << std::setw(9) << std::fixed << std::setprecision(3) << J(r, 0) << std::setw(9)
                  << J(r, 1) << std::setw(9) << J(r, 2) << "\n";
    }
    std::cout << std::defaultfloat;
    double jdev = 0.0;
    for(int a = 0; a <= 200; a += 40) {
        const rbs::VecX<3, double> qq = { static_cast<double>(a), 300.0, 700.0 };
        jdev = std::max(jdev, (gantry.jacob(qq) - J).cwiseAbs().maxCoeff());
    }
    std::cout << "  rank(J) = " << rbs::rank(J) << "，|J^T J - I| = " << std::scientific << std::setprecision(3)
              << (J.transpose() * J - rbs::MatX<3, 3, double>::Identity()).cwiseAbs().maxCoeff()
              << std::defaultfloat << "\n";
    std::cout << "  J 在不同位形下的最大变化 = " << std::scientific << std::setprecision(3) << jdev
              << std::defaultfloat << " -> J 与位形无关，这正是直角坐标机器人的定义性质\n";

    demo::rule("3] 初始位姿 -> 工具路径 -> 运动过程（位置任务，TASK_DIM = 3）");
    demo::MotionStats<3> st = demo::run_point_to_point(gantry, spec, q_init, 10, 1e-12);
    demo::print_motion_summary<3, 3>(st);

    std::cout << "  说明：J 为常数置换矩阵，线性映射精确可逆，因此 IK 一步收敛、残差为机器精度。\n";

    std::cout << "\n本示例机型的 MuJoCo 可视化：uv run demo/run_demo.py --demo demo_cartesian\n";
    std::cout << "\n================ demo_cartesian 结束 ================\n";
    return 0;
}
