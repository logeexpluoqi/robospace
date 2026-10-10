/**
 * @file demo_ur5.cpp
 * @brief Real robot example: Universal Robots UR5, a 6-axis industrial arm.
 *
 *        This demo is a POINT-TO-POINT transfer, which is what an industrial arm actually does:
 *          1. the model and the provenance of its parameters;
 *          2. the INITIAL pose, i.e. fk(q_init) of the initial joint configuration;
 *          3. the DESIRED pose of the transfer;
 *          4. the MOTION PROCESS: the Cartesian straight line between them, discretised into
 *             waypoints and solved waypoint by waypoint with ik(), tracing the residuals;
 *          5. the result and the exception branch for an unreachable target.
 *
 *        The model and the motion are defined once in demo_models.h / demo_runner.h, so the rendered
 *        MuJoCo animation shows exactly the transfer printed here.
 *
 *        UR5 modified DH (after form_sdh): T(i-1, i) = Rx(alpha) * Dx(a) * Rz(theta) * Dz(d)
 *        Task space dimension 6: [x, y, z, rx, ry, rz], lengths mm, angles deg, ZYX euler order.
 *
 *        Run:  ./build/demo_ur5
 *        View: uv run demo/run_demo.py --demo demo_ur5
 */

#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>

#include "demo_models.h"
#include "demo_runner.h"
#include "robospace/robokinematic.hpp"

namespace rbs = robospace;
using demo::AngleUnit;
using demo::JointType;

int main()
{
    const demo::Spec &spec = demo::ur5_spec();
    const std::vector<rbs::RoboLink<double>> links = demo::ur5_links();
    rbs::RoboChain<6, 6, double, AngleUnit::DEG> ur5(spec.id, links);
    const rbs::VecX<6, double> q_init = demo::to_vec<6>(spec.q_init);

    std::cout << "================ Universal Robots UR5 (demo_ur5) ================\n";
    demo::print_provenance(spec, links.size(), 6);

    /* ------------------------------------------------ 1. standard DH -> modified DH */
    demo::rule("1] 标准 DH 表 -> 改进 DH（form_sdh）");
    std::cout << "  发布表为标准 DH：T(i-1,i) = Rz(theta)*Dz(d)*Dx(a)*Rx(alpha)\n";
    const std::vector<rbs::StandardDhLink<double>> table = demo::ur5_table();
    std::cout << std::setw(4) << "i" << std::setw(12) << "theta(deg)" << std::setw(11) << "d(mm)"
              << std::setw(12) << "a(mm)" << std::setw(12) << "alpha(deg)" << "\n";
    for(std::size_t i = 0; i < table.size(); ++i) {
        std::cout << std::setw(4) << (i + 1) << std::setw(12) << std::fixed << std::setprecision(2)
                  << table[i].theta << std::setw(11) << table[i].d << std::setw(12) << table[i].a
                  << std::setw(12) << table[i].alpha << "\n";
    }
    rbs::MatX<4, 4, double> base_bias = rbs::MatX<4, 4, double>::Identity();
    rbs::MatX<4, 4, double> tool_bias = rbs::MatX<4, 4, double>::Identity();
    const std::vector<rbs::RoboLink<double>> links_check =
            rbs::form_sdh<double, AngleUnit::DEG>(table, std::vector<JointType>(6, JointType::REVOLUTE),
                                                  std::vector<rbs::VecX<2, double>>(6, { -360.0, 360.0 }),
                                                  &base_bias, &tool_bias);
    std::cout << "  form_sdh 补偿   : |base_bias - I| = " << std::scientific << std::setprecision(3)
              << (base_bias - rbs::MatX<4, 4, double>::Identity()).cwiseAbs().maxCoeff()
              << ", |tool_bias - I| = "
              << (tool_bias - rbs::MatX<4, 4, double>::Identity()).cwiseAbs().maxCoeff() << std::defaultfloat
              << "（末行 a6 = alpha6 = 0，故补偿为单位阵：转换后的 MDH 链与标准 DH 模型完全等价）\n";

    std::cout << "\n  转换后的改进 DH 表（(a, alpha) 整体后移一行）：\n";
    demo::print_link_table(links);

    /* ------------------------------------------------ 2. initial -> desired -> motion */
    demo::rule("2] 初始位姿 -> 工具路径 -> 运动过程");
    demo::MotionStats<6> st = demo::run_point_to_point(ur5, spec, q_init, 10, 1e-9);
    demo::print_motion_summary<6, 6>(st);

    /* ------------------------------------------------ 3. Jacobian along the transfer */
    demo::rule("3] 运动过程中的雅可比与秩");
    const rbs::MatX<6, 6, double> J_init = ur5.jacob(q_init);
    const rbs::MatX<6, 6, double> J_final = ur5.jacob(st.q_final);
    std::cout << "  rank(J) 初始位姿 = " << rbs::rank(J_init) << "，到位位姿 = " << rbs::rank(J_final)
              << "（一般位形下满秩 6 -> 6 维位姿任务可解）\n";
    std::cout << "  J 的条件数（奇异值比）初始 = " << std::scientific << std::setprecision(3)
              << (J_init.norm() / rbs::pinv(J_init).norm()) << "，到位 = " << (J_final.norm() / rbs::pinv(J_final).norm())
              << std::defaultfloat << "\n";

    /* ------------------------------------------------ 4. exception branch */
    demo::rule("4] 异常分支：远超工作空间的不可达目标");
    const rbs::PoseVec<double> far = { 3000.0, 3000.0, 3000.0, 0.0, 0.0, 0.0 };
    demo::print_pose("  目标 pose       :", far);
    try {
        (void)ur5.ik(far, q_init, 1e-6, 2000, "ZYX");
        std::cout << "  #! 未抛出异常（不应发生）\n";
    } catch(const std::runtime_error &e) {
        std::cout << "  已捕获 std::runtime_error: " << e.what() << "\n";
        std::cout << "  说明：IK 为局部数值解法，不可达 / 被限位阻挡时抛出运行时异常\n";
    }

    std::cout << "\n本示例机型的 MuJoCo 可视化：uv run demo/run_demo.py --demo demo_ur5\n";
    std::cout << "（动画会显示初始位姿与路径终点标记，并播放上面的运动过程）\n";
    std::cout << "\n================ demo_ur5 结束 ================\n";
    return 0;
}
