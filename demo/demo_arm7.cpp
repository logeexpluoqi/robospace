/**
 * @file demo_arm7.cpp
 * @brief Teaching example: a 7-DOF redundant arm doing a full pose task (task space
 *        dimension 6). With LINK_NUM = 7 > TASK_DIM = 6 the arm has one degree of
 *        redundancy: at a generic configuration rank(J) = 6 and the null space of J
 *        has dimension 7 - 6 = 1, so infinitely many joint vectors reach the same pose.
 *
 *        The structure is an S-R-S (spherical shoulder - revolute elbow - spherical wrist)
 *        arm built from the alternating twist pattern 90 / -90 deg. This is exactly the
 *        XBot-style topology used by the interactive demo, with the joint offsets retuned.
 *
 *        Modified DH parameters (Craig): T(i-1, i) = Rx(alpha) * Dx(a) * Rz(theta) * Dz(d)
 *        revolute joint: theta = q + theta_const + offset, d = d_const
 *        lengths in mm, angles in deg (AngleUnit::DEG), task space dimension = 6.
 *
 *          i | alpha(deg) | a(mm) | d(mm) | theta(deg) | offset |       joint
 *          --+------------+-------+-------+------------+--------+-------------------
 *          1 |     0      |   0   |  150  |     0      |   0    | revolute, q1
 *          2 |    90      |   0   |    0  |     0      |   0    | revolute, q2
 *          3 |   -90      |   0   |  400  |     0      |   0    | revolute, q3
 *          4 |    90      |   0   |    0  |     0      |   0    | revolute, q4
 *          5 |   -90      |   0   |  100  |     0      |   0    | revolute, q5
 *          6 |    90      |   0   |    0  |     0      |   0    | revolute, q6
 *          7 |   -90      |   0   |  100  |     0      |   0    | revolute, q7
 *
 *        NOTE on d5: the originally suggested d5 = 0 makes the q5/q7 wrist axes coplanar,
 *        which leaves rank(J) = 5 on generic configurations (no 6-D pose can be tracked).
 *        Setting d5 = 100 (verified numerically: minimum rank 6 over 400 random
 *        configurations) restores a full rank 6 Jacobian while keeping the S-R-S layout.
 *
 *        Demonstrated sections:
 *          1. forward kinematics and the rank / null space dimension of the Jacobian
 *          2. redundancy: two different initial guesses converge to the SAME end pose
 *             through DIFFERENT joint solutions
 *          3. exception branch: an unreachable target throws std::runtime_error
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

// MDH parameters of the redundant S-R-S arm (see the table in the file header)
std::vector<rbs::RoboLink<double>> armLinks()
{
    return {
        { "L1", 0.0, 0.0, 150.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
        { "L2", 90.0, 0.0, 0.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
        { "L3", -90.0, 0.0, 400.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
        { "L4", 90.0, 0.0, 0.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
        { "L5", -90.0, 0.0, 100.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
        { "L6", 90.0, 0.0, 0.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
        { "L7", -90.0, 0.0, 100.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
    };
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
    // task space dimension 6, 7 joints -> one degree of redundancy
    rbs::RoboChain<6, 7, double, rbs::AngleUnit::DEG> arm7("arm7", armLinks());

    std::cout << "============ 7 自由度冗余机械臂 (demo_arm7) ============\n";
    std::cout << "任务空间维数 6，关节数 7（S-R-S 构型），角度单位 deg，长度单位 mm\n";
    std::cout << "冗余度 = LINK_NUM - TASK_DIM = 1\n\n";

    /* ---------- 1. MDH 参数表 ---------- */
    std::cout << "[1] 改进 DH (MDH) 参数表: T(i-1,i) = Rx(alpha)*Dx(a)*Rz(theta)*Dz(d)\n";
    printLinkTable(arm7.links());
    std::cout << "\n";

    /* ---------- 2. 正运动学与雅可比秩 ---------- */
    rbs::VecX<7, double> q_true = { 20.0, -30.0, 40.0, -20.0, 50.0, 30.0, 10.0 };
    std::cout << "[2] 正运动学与雅可比秩\n";
    printVec("  关节角 q(deg)   :", q_true);
    rbs::CPt<double> pose = arm7.fk(q_true, true, "ZYX");
    printVec("  末端位姿 pose   :", pose);

    rbs::MatX<6, 7, double> J = arm7.jacob(q_true);
    const int r = rbs::rank(J);
    std::cout << "  rank(J) = " << r << "，零空间维数 = LINK_NUM - rank(J) = " << (7 - r) << "\n";
    std::cout << "  -> 冗余：同一末端位姿可由无穷多组关节角实现\n\n";

    /* ---------- 3. 冗余性演示：不同初值 -> 不同关节解 ---------- */
    std::cout << "[3] 冗余性：以同一末端位姿为目标，用两个不同初值求解 IK\n";
    rbs::VecX<7, double> q0a = rbs::VecX<7, double>::Zero();
    rbs::VecX<7, double> q0b = { 40.0, 20.0, -30.0, 25.0, -20.0, -40.0, 15.0 };
    printVec("  目标 pose       :", pose);
    printVec("  初值 A(deg)     :", q0a);
    printVec("  初值 B(deg)     :", q0b);

    rbs::VecX<7, double> solA, solB;
    bool okA = false, okB = false;
    try {
        solA = arm7.ik(pose, q0a, 1e-8, 4000, "ZYX");
        okA = true;
        printVec("  解 A(deg)       :", solA);
    } catch(const std::exception &e) {
        std::cout << "  #! 初值 A 求解失败: " << e.what() << "\n";
    }
    try {
        solB = arm7.ik(pose, q0b, 1e-8, 4000, "ZYX");
        okB = true;
        printVec("  解 B(deg)       :", solB);
    } catch(const std::exception &e) {
        std::cout << "  #! 初值 B 求解失败: " << e.what() << "\n";
    }

    if(okA && okB) {
        rbs::CPt<double> pa = arm7.fk(solA);
        rbs::CPt<double> pb = arm7.fk(solB);
        std::cout << std::scientific << std::setprecision(3);
        std::cout << "  解 A 位置误差 = " << (pa.head<3>() - pose.head<3>()).norm() << " mm，姿态误差 = "
                  << (pa.tail<3>() - pose.tail<3>()).norm() << " deg\n";
        std::cout << "  解 B 位置误差 = " << (pb.head<3>() - pose.head<3>()).norm() << " mm，姿态误差 = "
                  << (pb.tail<3>() - pose.tail<3>()).norm() << " deg\n";
        std::cout << "  两组关节解之差 ‖q_A - q_B‖ = " << (solA - solB).norm() << " deg  (对应同一末端位姿)\n";
    }
    std::cout << "\n";

    /* ---------- 4. 异常分支：不可达目标 ---------- */
    std::cout << "[4] 异常分支：给出一个不可达目标\n";
    rbs::CPt<double> far = { 5000.0, 5000.0, 5000.0, 0.0, 0.0, 0.0 };
    printVec("  目标 pose       :", far);
    try {
        arm7.ik(far, rbs::VecX<7, double>::Zero(), 1e-6, 2000, "ZYX");
        std::cout << "  #! 未抛出异常（不应发生）\n";
    } catch(const std::runtime_error &e) {
        std::cout << "  已捕获 std::runtime_error: " << e.what() << "\n";
        std::cout << "  说明：冗余只能改变零空间内的关节角，无法弥补工作空间不足\n";
    } catch(const std::exception &e) {
        std::cout << "  已捕获异常: " << e.what() << "\n";
    }

    // MuJoCo visualisation of exactly the models shown above (see demo/mujoco/README.md)
    std::cout << "\n本示例机型的 MuJoCo 可视化：bash demo/run_mujoco.sh --demo demo_arm7\n";

    std::cout << "\n============ demo_arm7 结束 ============\n";
    return 0;
}
