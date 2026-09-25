/**
 * @file demo_arm3.cpp
 * @brief Teaching example: 3-DOF POSITION tasks (task space dimension 3, i.e. only
 *        [x, y, z]). Three models are built in one program to explain how the modified DH
 *        convention fixes the position Jacobian of the last joint:
 *
 *        (A) 3R arm (three revolute joints) - the parameters produce rank(J) = 2;
 *        (B) RRP arm (SCARA-like: two revolute + one prismatic) - a full rank 3 positioner;
 *        (C) the "tool link" modelling pattern: a locked revolute joint with qlim = {0, 0}
 *            is appended to give the tool point a fixed offset from the last joint axis.
 *
 *        Modified DH parameters (Craig): T(i-1, i) = Rx(alpha) * Dx(a) * Rz(theta) * Dz(d)
 *        revolute joint:  theta = q + theta_const + offset, d = d_const
 *        prismatic joint: theta = theta_const,            d = q + d_const + offset
 *        lengths in mm, angles in deg (AngleUnit::DEG).
 *
 *        KEY PROPERTY (used by every model below):
 *        the origin of the end frame always lies ON the axis of the last joint, at a distance
 *        d_last from the axis origin, hence the linear column of a LAST REVOLUTE joint is
 *        identically zero:
 *            p_end - p_(last) = d_last * z_(last)   =>   z_(last) x (p_end - p_(last)) = 0.
 *        A revolute joint can therefore never move the tool point through its own axis, and an
 *        all-revolute n-joint arm has rank(J) <= n - 1 for a position task.
 *        If the tool point must sit somewhere else (gripper length etc.), append a tool link
 *        and lock it with qlim = {0, 0}; the tool link itself is again a last revolute joint,
 *        so its own column is zero, and the offsets it introduces are constant.
 *
 *        ---------------------- (A) 3R arm -------------------------------------------
 *          i | alpha(deg) | a(mm) | d(mm) | theta(deg) |  joint
 *          --+------------+-------+-------+------------+---------
 *          1 |     0      |   0   |  100  |     0      | revolute q1
 *          2 |    90      |   0   |    0  |     0      | revolute q2
 *          3 |   -90      |   0   |  300  |     0      | revolute q3
 *        Measured: rank(J) = 2 at EVERY configuration, the third column is identically 0,
 *        and the tool point stays on a sphere of radius 300 mm centred at (0, 0, 100):
 *        |p_end - (0,0,100)| equals the d(3) offset, 300 mm, and is invariant (see the q3
 *        invariance check below). Note that appending a locked tool offset along the same
 *        axis (the (C1) case, d = 100 mm) enlarges that radius to 400 mm.
 *
 *        ---------------------- (B) RRP (SCARA-like) arm ------------------------------
 *          i | alpha(deg) | a(mm) | d(mm) | theta(deg) | qlim      |  joint
 *          --+------------+-------+-------+------------+-----------+----------------------
 *          1 |     0      |   0   |  100  |     0      | +-180 deg | revolute q1
 *          2 |     0      |  300  |    0  |     0      | +-180 deg | revolute q2
 *          3 |     0      |  250  |    0  |     0      | 0..500 mm | prismatic q3
 *        All z axes are parallel, so q1/q2 rotate in the horizontal plane and the prismatic
 *        joint moves along z: p_end = (300 cos q1 + 250 cos(q1+q2),
 *                                        300 sin q1 + 250 sin(q1+q2),
 *                                        100 + q3).
 *        Measured: rank(J) = 3 on generic configurations (the prismatic column is the world
 *        z axis, (0, 0, 1)), and position IK converges from a zero initial guess with a
 *        position error below 1e-10 mm.
 *
 *        ---------------------- (C) tool link pattern ---------------------------------
 *        A locked rigid link can never ADD a positional degree of freedom; it only re-places
 *        the tool point. Two tool offsets are appended to the 3R arm and compared:
 *        (C1) tool (alpha 0, a 0, d 100): the offset lies ALONG the joint 3 axis, the third
 *             column stays exactly 0 and rank(J) = 2;
 *        (C2) tool (alpha 0, a 100, d 0): the offset is PERPENDICULAR to the joint 3 axis, the
 *             third column becomes non-zero (|column| = 100 mm/rad = a) but rank(J) is still 2,
 *             because this geometry keeps the tool point on a sphere of radius
 *             sqrt(300^2 + 100^2) = 316.2278 mm centred at (0, 0, 100) (measured below).
 *        (C3) the tool link DOES restore full rank once the chain itself is not degenerate:
 *             giving the THIRD link a perpendicular offset (a = 300 mm instead of d = 300 mm)
 *             and appending the locked tool link (a = 100 mm) yields RoboChain<3, 4> with
 *             rank(J) = 3 on generic configurations (the locked 4th column is exactly zero)
 *             and position IK converging from a zero initial guess with a position error
 *             below 1e-10 mm.
 *
 *        Every model also demonstrates the exception branch: an unreachable target throws
 *        std::runtime_error, which is caught and reported.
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

// (A) 3R arm: alpha = {0, 90, -90} deg, d = {100, 0, 300} mm, a = 0
std::vector<rbs::RoboLink<double>> arm3rLinks()
{
    return {
        { "L1", 0.0, 0.0, 100.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
        { "L2", 90.0, 0.0, 0.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
        { "L3", -90.0, 0.0, 300.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
    };
}

// (B) RRP (SCARA-like) arm: alpha = {0, 0, 0} deg, a = {0, 300, 250} mm, d = {100, 0, 0} mm
std::vector<rbs::RoboLink<double>> rrpLinks()
{
    return {
        { "L1", 0.0, 0.0, 100.0, 0.0, 0.0, { -180.0, 180.0 }, JointType::REVOLUTE },
        { "L2", 0.0, 300.0, 0.0, 0.0, 0.0, { -180.0, 180.0 }, JointType::REVOLUTE },
        { "L3", 0.0, 250.0, 0.0, 0.0, 0.0, { 0.0, 500.0 }, JointType::PRISMATIC },
    };
}

// Locked tool link (qlim = {0, 0}): only its DH constants survive, they are the fixed tool
// transform. A `d` offset shifts the tool point ALONG the last joint axis, an `a` offset
// shifts it PERPENDICULAR to that axis.
rbs::RoboLink<double> toolLinkAxis()
{
    return { "T", 0.0, 0.0, 100.0, 0.0, 0.0, { 0.0, 0.0 }, JointType::REVOLUTE };
}

rbs::RoboLink<double> toolLinkPerp()
{
    return { "T", 0.0, 100.0, 0.0, 0.0, 0.0, { 0.0, 0.0 }, JointType::REVOLUTE };
}

// 3R arm whose THIRD link uses a perpendicular offset (a = 300 mm instead of d = 300 mm).
// This breaks the "tool point on a sphere" relation of arm3rLinks(), so the chain itself can
// reach rank 3 once a tool link places the tool point off the last joint axis.
std::vector<rbs::RoboLink<double>> arm3rOffsetLinks()
{
    return {
        { "L1", 0.0, 0.0, 100.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
        { "L2", 90.0, 0.0, 0.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
        { "L3", -90.0, 300.0, 0.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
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
    /* =====================================================================
     * (A) 3R arm: a 3-DOF position task, but the position Jacobian has rank 2
     * ===================================================================== */
    std::cout << "=================== (A) 3R 位置控制臂 ===================\n";
    std::cout << "任务空间维数 3 [x, y, z]，关节数 3，角度单位 deg，长度单位 mm\n";
    std::cout << "FK 始终返回完整 6 维位姿，但本机型的 jacob/ik 只约束位置\n\n";

    rbs::RoboChain<3, 3, double, rbs::AngleUnit::DEG> arm3("arm3", arm3rLinks());

    std::cout << "[A-1] 改进 DH (MDH) 参数表: T(i-1,i) = Rx(alpha)*Dx(a)*Rz(theta)*Dz(d)\n";
    printLinkTable(arm3.links());
    std::cout << "\n";

    rbs::VecX<3, double> q = { 20.0, -30.0, 40.0 };
    std::cout << "[A-2] 正运动学 FK\n";
    printVec("  关节角 q(deg)   :", q);
    rbs::CPt<double> pose = arm3.fk(q, true, "ZYX");
    printVec("  末端位姿 pose   :", pose);
    std::cout << "  末端位置 [x,y,z] : " << std::fixed << std::setprecision(3) << pose.head<3>().transpose()
              << " mm\n";

    // q3 rotates about an axis that passes through the tool point: the position does not move
    rbs::VecX<3, double> q_other = q;
    q_other(2) = -110.0;
    rbs::CPt<double> pose_other = arm3.fk(q_other);
    std::cout << "  仅把 q3 改为 -110 度后的位置: " << pose_other.head<3>().transpose()
              << " mm （与上面完全相同）\n\n";

    std::cout << "[A-3] 位置雅可比 J (3x3)，转动关节列为「每弧度」\n";
    rbs::MatX<3, 3, double> J3 = arm3.jacob(q);
    std::cout << std::fixed << std::setprecision(2) << J3 << "\n";
    std::cout << "  rank(J) = " << rbs::rank(J3) << "  (第 3 列恒为 0)\n";
    std::cout << "  说明：末端原点落在最后一个关节的轴线上，故该关节位置列恒为 0；\n";
    std::cout << "        三个转动关节的位置秩最多为 3-1 = 2，末端只能在一个曲面上定位\n\n";

    std::cout << "[A-4] 位置 IK 往返：以 FK 的位置 [x,y,z] 为目标\n";
    rbs::VecX<3, double> target = pose.head<3>();
    printVec("  目标位置(mm)    :", target);
    try {
        rbs::VecX<3, double> qi = arm3.ik(target, rbs::VecX<3, double>::Zero(), 1e-8, 4000);
        printVec("  IK 解 q(deg)    :", qi);
        std::cout << "  位置误差 = " << std::scientific << std::setprecision(3)
                  << (arm3.fk(qi).head<3>() - target).norm() << " mm\n";
        std::cout << "  注意 q3 保持初值 0：其雅可比列为零，迭代中不会被更新\n";
    } catch(const std::exception &e) {
        std::cout << "  #! IK 求解失败: " << e.what() << "\n";
    }
    std::cout << "\n";

    /* =====================================================================
     * (B) RRP (SCARA-like) arm: a genuine rank 3 position robot
     * ===================================================================== */
    std::cout << "================ (B) RRP（SCARA 式）位置机器人 ================\n";
    std::cout << "任务空间维数 3 [x, y, z]，2 转动 + 1 移动关节\n\n";

    rbs::RoboChain<3, 3, double, rbs::AngleUnit::DEG> rrp("rrp", rrpLinks());

    std::cout << "[B-1] 改进 DH (MDH) 参数表\n";
    printLinkTable(rrp.links());
    std::cout << "  说明：移动关节的 qlim / q / offset 单位为 mm；alpha/theta 仍为角度\n\n";

    rbs::VecX<3, double> qr = { 30.0, -45.0, 120.0 };
    std::cout << "[B-2] 正运动学 FK\n";
    printVec("  关节值 q        :", qr);
    std::cout << "  （q1,q2 单位 deg，q3 单位 mm）\n";
    rbs::CPt<double> pr = rrp.fk(qr, true);
    printVec("  末端位姿 pose   :", pr);
    std::cout << "  末端位置 [x,y,z] : " << pr.head<3>().transpose() << " mm\n\n";

    std::cout << "[B-3] 位置雅可比 J (3x3)\n";
    rbs::MatX<3, 3, double> Jr = rrp.jacob(qr);
    std::cout << std::fixed << std::setprecision(2) << Jr << "\n";
    printVec("  移动关节(第 3 列)     :", Jr.col(2));
    std::cout << "  移动关节轴线为单位列向量 (0, 0, 1)，即世界 z 轴：\n";
    std::cout << "  q3 每增加 1 mm，末端沿世界 z 正向平移 1 mm（供参考：q3 由 120 起）\n";
    std::cout << "  rank(J) = " << rbs::rank(Jr) << "  (一般位形满秩 3；q2 = 0 手臂伸直时为奇异位形)\n\n";

    std::cout << "[B-4] 位置 IK 往返：以 FK 的位置 [x,y,z] 为目标\n";
    rbs::VecX<3, double> target_r = pr.head<3>();
    printVec("  目标位置(mm)    :", target_r);
    printVec("  初值 q0         :", rbs::VecX<3, double>::Zero());
    try {
        rbs::VecX<3, double> qi = rrp.ik(target_r, rbs::VecX<3, double>::Zero(), 1e-8, 4000);
        printVec("  IK 解 q         :", qi);
        std::cout << "  位置误差 = " << std::scientific << std::setprecision(3)
                  << (rrp.fk(qi).head<3>() - target_r).norm() << " mm\n";
    } catch(const std::exception &e) {
        std::cout << "  #! IK 求解失败: " << e.what() << "\n";
    }
    std::cout << "\n";

    /* =====================================================================
     * (C) tool link pattern: a locked revolute joint (qlim = {0, 0})
     * ===================================================================== */
    std::cout << "================ (C) 工具连杆建模（qlim = {0,0} 锁死）================\n";
    std::cout << "工具点若需偏离最后一个关节的轴线（如夹爪长度），应追加一个「工具连杆」，\n";
    std::cout << "并用 qlim = {0, 0} 把它的关节锁死（模型从 3 关节变为 4 关节）。\n";
    std::cout << "注意：锁死的刚性连杆本身无法增加自由度，它只能把工具点挪到别的位置\n\n";

    const rbs::VecX<3, double> center(0.0, 0.0, 100.0);

    // (C-1) two tool offsets on the degenerate 3R arm: the rank stays 2 for both
    std::cout << "[C-1] 在 (A) 的 3R 臂上追加工具连杆：RoboChain<3, 4>\n";
    {
        const rbs::VecX<4, double> q4 = { 20.0, -30.0, 40.0, 0.0 };

        std::vector<rbs::RoboLink<double>> links_d = arm3rLinks();
        links_d.push_back(toolLinkAxis());
        rbs::RoboChain<3, 4, double> chain_d("arm3-tool-d", links_d);
        const rbs::MatX<3, 4, double> Jd = chain_d.jacob(q4);
        std::cout << "  工具 T = (alpha 0, a 0, d 100)：偏置沿关节 3 的轴线\n";
        printVec("    第 3 列        :", Jd.col(2));
        std::cout << "    rank(J) = " << rbs::rank(Jd) << "   （工具点仍在该轴线上，第 3 列恒为 0）\n";

        std::vector<rbs::RoboLink<double>> links_a = arm3rLinks();
        links_a.push_back(toolLinkPerp());
        rbs::RoboChain<3, 4, double> chain_a("arm3-tool-a", links_a);
        const rbs::MatX<3, 4, double> Ja = chain_a.jacob(q4);
        std::cout << "  工具 T = (alpha 0, a 100, d 0)：偏置垂直于关节 3 的轴线\n";
        printVec("    第 3 列        :", Ja.col(2));
        std::cout << "    |第 3 列| = " << std::fixed << std::setprecision(3) << Ja.col(2).norm()
                  << " mm/rad（a = 100，列已非零）\n";
        std::cout << "    rank(J) = " << rbs::rank(Ja) << "   （工具点始终落在半径 316.2278 mm 的球面上，仍秩 2）\n";
        rbs::VecX<4, double> qc = q4;
        for(double a : { 0.0, 55.0, 110.0, 170.0 }) {
            qc(2) = a;
            const rbs::CPt<double> pc = chain_a.fk(qc);
            std::cout << "      q3 = " << std::setw(6) << std::fixed << std::setprecision(1) << a
                      << " 度 -> |p_end - (0,0,100)| = " << std::setprecision(4)
                      << (pc.head<3>() - center).norm() << " mm\n";
        }
        std::cout << "    结论：该 3R 臂的末端位置只由 q1,q2 决定（位置工作面是 2 维曲面），\n";
        std::cout << "          追加锁死工具连杆无法改变它的秩\n";
    }
    std::cout << "\n";

    // (C-2) fix the chain (third link a = 300) then append the tool link: rank 3
    std::cout << "[C-2] 修正链路：把第 3 连杆的 d = 300 改为 a = 300（沿轴线偏置 -> 垂距），\n";
    std::cout << "      再追加锁死工具连杆 (a = 100)：RoboChain<3, 4>\n";
    {
        std::vector<rbs::RoboLink<double>> links = arm3rOffsetLinks();
        links.push_back(toolLinkPerp());
        rbs::RoboChain<3, 4, double> chain("arm3-tool-rank3", links);
        printLinkTable(chain.links());

        const rbs::VecX<4, double> q4 = { 35.0, -50.0, 20.0, 0.0 };
        const rbs::MatX<3, 4, double> J = chain.jacob(q4);
        printVec("    第 3 列（有效关节）:", J.col(2));
        printVec("    第 4 列（锁死关节）:", J.col(3));
        std::cout << "    rank(J) = " << rbs::rank(J) << "   （一般位形满秩 3；锁死的第 4 列恒为 0）\n";

        const rbs::CPt<double> p = chain.fk(q4);
        rbs::VecX<3, double> target_t = p.head<3>();
        printVec("    工具点位置(mm)    :", target_t);
        try {
            const rbs::VecX<4, double> qi = chain.ik(target_t, rbs::VecX<4, double>::Zero(), 1e-8, 4000);
            printVec("    IK 解 q          :", qi);
            std::cout << "    位置误差 = " << std::scientific << std::setprecision(3)
                      << (chain.fk(qi).head<3>() - target_t).norm() << " mm\n";
            std::cout << "    锁死关节 q4 保持 0（限位为 [0, 0]，其雅可比列也为零）\n";
        } catch(const std::exception &e) {
            std::cout << "    #! IK 求解失败: " << e.what() << "\n";
        }
    }
    std::cout << "\n";

    /* ---------- (D) exception branch ---------- */
    std::cout << "[D] 异常分支：给出一个不可达的位置目标（以 (B) 的 RRP 臂为例）\n";
    rbs::VecX<3, double> far = { 2000.0, 2000.0, 2000.0 };
    printVec("  目标位置(mm)    :", far);
    try {
        rrp.ik(far, rbs::VecX<3, double>::Zero(), 1e-6, 2000);
        std::cout << "  #! 未抛出异常（不应发生）\n";
    } catch(const std::runtime_error &e) {
        std::cout << "  已捕获 std::runtime_error: " << e.what() << "\n";
        std::cout << "  说明：不可达目标使迭代无法把误差降到 tol 以下，抛出运行时异常\n";
    } catch(const std::exception &e) {
        std::cout << "  已捕获异常: " << e.what() << "\n";
    }

    // MuJoCo visualisation of exactly the models shown above (see demo/mujoco/README.md)
    std::cout << "\n本示例机型的 MuJoCo 可视化：bash demo/run_mujoco.sh --demo demo_arm3\n";

    std::cout << "\n=================== demo_arm3 结束 ===================\n";
    return 0;
}
