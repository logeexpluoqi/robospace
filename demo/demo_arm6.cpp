/**
 * @file demo_arm6.cpp
 * @brief Teaching example: a 6R articulated arm (6 revolute joints) for full pose tasks.
 *        This is the classic 6-DOF industrial arm topology: a 3R positioning arm followed
 *        by a 3R wrist, so a generic pose task has a full rank 6 Jacobian.
 *
 *        Modified DH parameters (Craig): T(i-1, i) = Rx(alpha) * Dx(a) * Rz(theta) * Dz(d)
 *        revolute joint: theta = q + theta_const + offset, d = d_const
 *        lengths in mm, angles in deg (AngleUnit::DEG), task space dimension = 6.
 *
 *          i | alpha(deg) | a(mm) | d(mm) | theta(deg) | offset |       joint
 *          --+------------+-------+-------+------------+--------+-------------------
 *          1 |     0      |   0   |  100  |     0      |   0    | revolute, q1
 *          2 |    90      |   0   |    0  |     0      |   0    | revolute, q2
 *          3 |   -90      |   0   |  300  |     0      |   0    | revolute, q3
 *          4 |    90      |   0   |    0  |     0      |   0    | revolute, q4
 *          5 |   -90      |   0   |  250  |     0      |   0    | revolute, q5
 *          6 |    90      |   0   |    0  |     0      |   0    | revolute, q6
 *
 *        Demonstrated sections:
 *          1. forward kinematics: pose [x, y, z, rx, ry, rz] and the homogeneous transform
 *          2. geometric Jacobian and its rank
 *          3. inverse kinematics round trip (the FK pose is used as the target)
 *          4. exception branch: an unreachable target throws std::runtime_error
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

// MDH parameters of the arm (see the table in the file header)
std::vector<rbs::RoboLink<double>> armLinks()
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

// Pretty print a joint/pose vector on one line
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
    // task space dimension 6: [x, y, z, rx, ry, rz]; 6 joints
    rbs::RoboChain<6, 6, double, rbs::AngleUnit::DEG> arm6("arm6", armLinks());

    std::cout << "================ 6R 机械臂 (demo_arm6) ================\n";
    std::cout << "任务空间维数 6 [x, y, z, rx, ry, rz]，关节数 6，角度单位 deg，长度单位 mm\n\n";

    /* ---------- 1. MDH 参数表 ---------- */
    std::cout << "[1] 改进 DH (MDH) 参数表: T(i-1,i) = Rx(alpha)*Dx(a)*Rz(theta)*Dz(d)\n";
    printLinkTable(arm6.links());
    std::cout << "\n";

    /* ---------- 2. 正运动学 ---------- */
    rbs::VecX<6, double> q = { 20.0, -30.0, 40.0, -20.0, 50.0, 30.0 };
    std::cout << "[2] 正运动学 FK\n";
    printVec("  关节角 q(deg)   :", q);
    // settr = true caches the homogeneous transform into arm6.tr()
    rbs::CPt<double> pose = arm6.fk(q, true, "ZYX");
    printVec("  末端位姿 pose   :", pose);
    std::cout << "  末端变换矩阵 T(0,6):\n" << std::fixed << std::setprecision(3) << arm6.tr() << "\n\n";

    /* ---------- 3. 雅可比与秩 ---------- */
    std::cout << "[3] 几何雅可比 J (6x6)，转动关节列为「每弧度」\n";
    rbs::MatX<6, 6, double> J = arm6.jacob(q);
    std::cout << std::fixed << std::setprecision(2) << J << "\n";
    std::cout << "  rank(J) = " << rbs::rank(J) << "  (一般位形下满秩 6，末端可实现 6 维任意微小运动)\n\n";

    /* ---------- 4. 逆运动学往返 ---------- */
    std::cout << "[4] 逆运动学 IK 往返：以上面 FK 的位姿为目标\n";
    rbs::VecX<6, double> q0 = rbs::VecX<6, double>::Zero();
    printVec("  初值 q0(deg)    :", q0);
    try {
        rbs::VecX<6, double> qi = arm6.ik(pose, q0, 1e-8, 4000, "ZYX");
        printVec("  IK 解 q(deg)    :", qi);
        rbs::CPt<double> pose_i = arm6.fk(qi);
        const double pos_err = (pose_i.head<3>() - pose.head<3>()).norm();
        const double ang_err = (pose_i.tail<3>() - pose.tail<3>()).norm();
        std::cout << "  位置误差 = " << std::scientific << std::setprecision(3) << pos_err << " mm"
                  << "，姿态误差 = " << ang_err << " deg\n";
    } catch(const std::exception &e) {
        std::cout << "  #! IK 求解失败: " << e.what() << "\n";
    }
    std::cout << "\n";

    /* ---------- 5. 异常分支：不可达目标 ---------- */
    std::cout << "[5] 异常分支：给出一个远超工作空间的不可达目标\n";
    rbs::CPt<double> far = { 3000.0, 3000.0, 3000.0, 0.0, 0.0, 0.0 };
    printVec("  目标 pose       :", far);
    try {
        arm6.ik(far, q0, 1e-6, 2000, "ZYX");
        std::cout << "  #! 未抛出异常（不应发生）\n";
    } catch(const std::runtime_error &e) {
        std::cout << "  已捕获 std::runtime_error: " << e.what() << "\n";
        std::cout << "  说明：IK 为局部数值解法，不可达 / 被限位阻挡时抛出运行时异常\n";
    } catch(const std::exception &e) {
        std::cout << "  已捕获异常: " << e.what() << "\n";
    }

    // MuJoCo visualisation of exactly the models shown above (see demo/mujoco/README.md)
    std::cout << "\n本示例机型的 MuJoCo 可视化：bash demo/run_mujoco.sh --demo demo_arm6\n";

    std::cout << "\n================ demo_arm6 结束 ================\n";
    return 0;
}
