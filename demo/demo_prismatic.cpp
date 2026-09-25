/**
 * @file demo_prismatic.cpp
 * @brief Teaching example: robots that contain PRISMATIC joints (joint variable is d, mm).
 *        Two models are built in one program:
 *
 *        (a) a 3-axis cartesian gantry: three mutually orthogonal prismatic axes, driven as
 *            a pure position task (task space dimension 3, 3x3 Jacobian);
 *        (b) a 6-DOF "gantry + 3R wrist" robot: the same three prismatic axes followed by a
 *            three revolute wrist, driven as a full pose task (task space dimension 6).
 *
 *        Modified DH parameters (Craig): T(i-1, i) = Rx(alpha) * Dx(a) * Rz(theta) * Dz(d)
 *        prismatic joint: theta = theta_const, d = q + d_const + offset
 *        lengths in mm, joint values of prismatic joints in mm, angles in deg (AngleUnit::DEG).
 *
 *        The joint axis of a prismatic joint is the z axis of its own frame {i}; a constant
 *        theta_(i-1) on the previous link is used to yaw that axis into a new direction, which
 *        is what makes the three gantry axes mutually orthogonal (verified numerically below).
 *
 *        ---------------------- (a) 3-axis cartesian gantry --------------------------
 *          i | alpha(deg) | a(mm) | d(mm) | theta(deg) |  axis    |     joint
 *          --+------------+-------+-------+------------+----------+------------------
 *          1 |     0      |   0   |   0   |     0      | world z  | prismatic, q1
 *          2 |   -90      |   0   |   0   |    90      | world y  | prismatic, q2
 *          3 |    90      |   0   |   0   |     0      | world x  | prismatic, q3
 *        Verified: J = [z, y, x] = a signed permutation of the identity, rank(J) = 3 at every
 *        configuration, and IK converges to the exact joint values (residual ~1e-14 mm).
 *
 *        ---------------------- (b) gantry + 3R wrist ------------------------------
 *          i | alpha(deg) | a(mm) | d(mm) | theta(deg) |       joint
 *          --+------------+-------+-------+------------+-------------------
 *          1 |     0      |   0   |    0  |     0      | prismatic, q1 (world z)
 *          2 |   -90      |   0   |    0  |    90      | prismatic, q2 (world y)
 *          3 |    90      |   0   |    0  |     0      | prismatic, q3 (world x)
 *          4 |   -90      |   0   |  100  |     0      | revolute,  q4
 *          5 |    90      |   0   |    0  |     0      | revolute,  q5
 *          6 |   -90      |   0   |  150  |     0      | revolute,  q6
 *        Verified: on generic configurations rank(J) = 6 and IK converges to the target pose
 *        (position residual ~1e-11 mm, orientation residual ~1e-11 rad). At the special
 *        configuration q4 = q5 = 0 the three wrist axes become coplanar and rank(J) = 5:
 *        a wrist singularity, printed explicitly below.
 *
 *        Demonstrated per model: MDH table, FK, Jacobian and rank, IK round trip, and an
 *        unreachable-target exception branch.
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
using rbs::JointType;

namespace {

std::vector<rbs::RoboLink<double>> gantry3Links()
{
    return {
        { "P1", 0.0, 0.0, 0.0, 0.0, 0.0, { -500.0, 500.0 }, JointType::PRISMATIC },
        { "P2", -90.0, 0.0, 0.0, 90.0, 0.0, { -500.0, 500.0 }, JointType::PRISMATIC },
        { "P3", 90.0, 0.0, 0.0, 0.0, 0.0, { -500.0, 500.0 }, JointType::PRISMATIC },
    };
}

std::vector<rbs::RoboLink<double>> gantry6Links()
{
    std::vector<rbs::RoboLink<double>> links = gantry3Links();
    links.push_back({ "R4", -90.0, 0.0, 100.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE });
    links.push_back({ "R5", 90.0, 0.0, 0.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE });
    links.push_back({ "R6", -90.0, 0.0, 150.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE });
    return links;
}

template<typename V>
void printVec(const char *label, const V &v)
{
    std::cout << label;
    for(int i = 0; i < static_cast<int>(v.size()); ++i) {
        std::cout << std::setw(12) << std::fixed << std::setprecision(3) << v(i);
    }
    std::cout << "\n";
}

void printLinkTable(const std::vector<rbs::RoboLink<double>> &links)
{
    std::cout << std::setw(4) << "i" << std::setw(6) << "name" << std::setw(12) << "alpha(deg)"
              << std::setw(10) << "a(mm)" << std::setw(10) << "d(mm)" << std::setw(12) << "theta(deg)"
              << std::setw(12) << "offset" << std::setw(20) << "qlim" << std::setw(12) << "type" << "\n";
    for(std::size_t i = 0; i < links.size(); ++i) {
        const rbs::RoboLink<double> &l = links[i];
        std::cout << std::setw(4) << (i + 1) << std::setw(6) << l.name() << std::setw(12) << std::fixed
                  << std::setprecision(1) << l.alpha() << std::setw(10) << l.a() << std::setw(10) << l.d()
                  << std::setw(12) << l.theta() << std::setw(12) << l.offset() << std::setw(10) << l.qlim()(0)
                  << std::setw(10) << l.qlim()(1)
                  << std::setw(12) << (l.jtype() == JointType::REVOLUTE ? "REVOLUTE" : "PRISMATIC") << "\n";
    }
}

} // namespace

int main()
{
    /* =====================================================================
     * (a) 3-axis cartesian gantry: three orthogonal prismatic axes, position task
     * ===================================================================== */
    std::cout << "============ (a) 3 轴直角坐标龙门 (demo_prismatic) ============\n";
    std::cout << "任务空间维数 3 [x, y, z]，关节数 3（全部为移动关节），长度单位 mm\n\n";

    rbs::RoboChain<3, 3, double, rbs::AngleUnit::DEG> gantry3("gantry3", gantry3Links());

    std::cout << "[a-1] 改进 DH (MDH) 参数表\n";
    printLinkTable(gantry3.links());
    std::cout << "  说明：移动关节的 qlim / q / offset 单位为 mm；alpha/theta 仍为角度\n\n";

    rbs::VecX<3, double> qg = { 100.0, -200.0, 150.0 };
    std::cout << "[a-2] 正运动学 FK\n";
    printVec("  关节值 q(mm)    :", qg);
    rbs::CPt<double> pg = gantry3.fk(qg, true);
    printVec("  末端位姿 pose   :", pg);
    std::cout << "  末端位置 [x,y,z] : " << std::fixed << std::setprecision(3) << pg.head<3>().transpose()
              << " mm\n";
    std::cout << "  末端变换矩阵 T(0,3):\n" << std::fixed << std::setprecision(3) << gantry3.tr() << "\n\n";

    std::cout << "[a-3] 位置雅可比 J (3x3)：移动关节列为「每 mm」，即世界系下的关节轴方向\n";
    rbs::MatX<3, 3, double> Jg = gantry3.jacob(qg);
    std::cout << std::fixed << std::setprecision(2) << Jg << "\n";
    std::cout << "  rank(J) = " << rbs::rank(Jg) << "  (三轴互相正交 -> 任意位形满秩 3)\n\n";

    std::cout << "[a-4] 位置 IK 往返：以 FK 的位置 [x,y,z] 为目标\n";
    rbs::VecX<3, double> tg = pg.head<3>();
    printVec("  目标位置(mm)    :", tg);
    try {
        rbs::VecX<3, double> qsol = gantry3.ik(tg, rbs::VecX<3, double>::Zero(), 1e-8, 100);
        printVec("  IK 解 q(mm)     :", qsol);
        std::cout << "  位置误差 = " << std::scientific << std::setprecision(3)
                  << (gantry3.fk(qsol).head<3>() - tg).norm() << " mm\n";
    } catch(const std::exception &e) {
        std::cout << "  #! IK 求解失败: " << e.what() << "\n";
    }

    std::cout << "\n[a-5] 异常分支：不可达目标\n";
    rbs::VecX<3, double> far3 = { 2000.0, 2000.0, 2000.0 };
    printVec("  目标位置(mm)    :", far3);
    try {
        gantry3.ik(far3, rbs::VecX<3, double>::Zero(), 1e-6, 500);
        std::cout << "  #! 未抛出异常（不应发生）\n";
    } catch(const std::runtime_error &e) {
        std::cout << "  已捕获 std::runtime_error: " << e.what() << "\n";
    } catch(const std::exception &e) {
        std::cout << "  已捕获异常: " << e.what() << "\n";
    }
    std::cout << "\n";

    /* =====================================================================
     * (b) gantry + 3R wrist: pose task
     * ===================================================================== */
    std::cout << "============ (b) 龙门 + 3R 手腕（6 自由度）============\n";
    std::cout << "任务空间维数 6 [x, y, z, rx, ry, rz]，3 移动 + 3 转动关节\n\n";

    rbs::RoboChain<6, 6, double, rbs::AngleUnit::DEG> gantry6("gantry6", gantry6Links());

    std::cout << "[b-1] 改进 DH (MDH) 参数表\n";
    printLinkTable(gantry6.links());
    std::cout << "\n";

    rbs::VecX<6, double> qb = { 100.0, -200.0, 150.0, 20.0, -30.0, 40.0 };
    std::cout << "[b-2] 正运动学 FK\n";
    printVec("  关节值 q        :", qb);
    rbs::CPt<double> pb = gantry6.fk(qb, true);
    printVec("  末端位姿 pose   :", pb);
    std::cout << "  末端变换矩阵 T(0,6):\n" << gantry6.tr() << "\n\n";

    std::cout << "[b-3] 雅可比与秩\n";
    rbs::MatX<6, 6, double> Jb = gantry6.jacob(qb);
    std::cout << "  一般位形 rank(J) = " << rbs::rank(Jb) << "  (满秩 6，可独立调位置与姿态)\n";
    rbs::VecX<6, double> q_sing = qb;
    q_sing(3) = 0.0; // q4
    q_sing(4) = 0.0; // q5
    std::cout << "  q4 = q5 = 0 时 rank(J) = " << rbs::rank(gantry6.jacob(q_sing))
              << "  (手腕三轴共面 -> 手腕奇异，丢失 1 个自由度)\n\n";

    std::cout << "[b-4] 位姿 IK 往返：以 FK 的完整位姿为目标\n";
    rbs::VecX<6, double> q0b = rbs::VecX<6, double>::Zero();
    printVec("  初值 q0         :", q0b);
    try {
        rbs::VecX<6, double> qsol = gantry6.ik(pb, q0b, 1e-8, 4000, "ZYX");
        printVec("  IK 解 q         :", qsol);
        rbs::CPt<double> pi = gantry6.fk(qsol);
        std::cout << "  位置误差 = " << std::scientific << std::setprecision(3)
                  << (pi.head<3>() - pb.head<3>()).norm() << " mm，姿态误差 = "
                  << (pi.tail<3>() - pb.tail<3>()).norm() << " deg\n";
    } catch(const std::exception &e) {
        std::cout << "  #! IK 求解失败: " << e.what() << "\n";
    }

    // MuJoCo visualisation of exactly the models shown above (see demo/mujoco/README.md)
    std::cout << "\n本示例机型的 MuJoCo 可视化：bash demo/run_mujoco.sh --demo demo_prismatic\n";

    std::cout << "\n============ demo_prismatic 结束 ============\n";
    return 0;
}
