/**
 * @file demo_scara.cpp
 * @brief Real robot example: AdeptOne SCARA (R-R-P-R) - the real-machine case for a 3-D position task
 *        with a PRISMATIC joint.
 *
 *        Two properties of a real SCARA are demonstrated:
 *          1. the point-to-point transfer of the tool point with initial pose, desired pose and the
 *             traced motion process (position task, TASK_DIM = 3);
 *          2. the 4th (tool roll) joint does NOT contribute to the tool POSITION: its position Jacobian
 *             column is identically zero, so a 4-joint position task has rank 3 and ik() returns the
 *             minimum-norm solution over the redundant set.
 *
 *        Lengths mm, angles deg. The joint LIMITS used here are typical comparable-SCARA values, not
 *        AdeptOne factory data - see the provenance block printed by the program.
 *
 *        Run:  ./build/demo_scara
 *        View: uv run demo/run_demo.py --demo demo_scara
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
    const demo::Spec &spec = demo::adeptone_spec();
    const std::vector<rbs::StandardDhLink<double>> table = demo::adeptone_table();
    const std::vector<rbs::RoboLink<double>> links = demo::adeptone_links();
    rbs::RoboChain<3, 4, double, AngleUnit::DEG> scara(spec.id, links);
    const rbs::VecX<4, double> q_init = demo::to_vec<4>(spec.q_init);

    std::cout << "================ AdeptOne SCARA, R-R-P-R (demo_scara) ================\n";
    demo::print_provenance(spec, links.size(), 3);
    std::cout << "  限位说明        : 原厂 AdeptOne 限位未能确认（原厂手册无法提取），下表限位取自同类 SCARA\n"
              << "                    （Epson LS6-B / Adept 550：J1 +-132、J2 +-150、Z 200mm、J4 +-360），\n"
              << "                    属建模选择，不是 AdeptOne 原厂数据。\n";

    demo::rule("1] 标准 DH 表 -> 改进 DH（form_sdh）");
    const std::vector<JointType> types = { JointType::REVOLUTE, JointType::REVOLUTE, JointType::PRISMATIC,
                                           JointType::REVOLUTE };
    const std::vector<rbs::VecX<2, double>> qlim = {
        { -132.0, 132.0 }, { -150.0, 150.0 }, { 0.0, 200.0 }, { -360.0, 360.0 },
    };
    std::cout << std::setw(4) << "i" << std::setw(12) << "theta(deg)" << std::setw(11) << "d(mm)"
              << std::setw(11) << "a(mm)" << std::setw(12) << "alpha(deg)" << std::setw(12) << "type" << "\n";
    for(std::size_t i = 0; i < table.size(); ++i) {
        std::cout << std::setw(4) << (i + 1) << std::setw(12) << std::fixed << std::setprecision(2)
                  << table[i].theta << std::setw(11) << table[i].d << std::setw(11) << table[i].a
                  << std::setw(12) << table[i].alpha << std::setw(12)
                  << (types[i] == JointType::REVOLUTE ? "REVOLUTE" : "PRISMATIC") << "\n";
    }
    std::cout << "  第 3 行是移动关节：d3 即关节变量（Z 轴行程 0~200 mm 见限位）。\n";

    std::cout << "\n  转换后的改进 DH 表（注意 alpha 后移一行，第 2 行 alpha = 180 deg）：\n";
    demo::print_link_table(links);

    demo::rule("2] 零位自检：a1 + a2 = 800 mm");
    const rbs::VecX<4, double> q_zero(0.0, 0.0, 100.0, 90.0); // documented zero position
    const rbs::PoseVec<double> p_zero = scara.fk(q_zero, false, "ZYX");
    demo::print_pose("  零位工具点    :", p_zero);
    std::cout << "  水平半径 |xy| = " << std::fixed << std::setprecision(3)
              << std::hypot(p_zero(0), p_zero(1)) << " mm，a1 + a2 = 425 + 375 = 800 mm，\n"
              << "  与 AdeptOne 公开臂展 ~800 mm 一致；Z 高度 = " << p_zero(2) << " mm。\n"
              << std::defaultfloat;

    demo::rule("3] 第 4 关节（工具滚转）不影响末端位置");
    const rbs::MatX<3, 4, double> J = scara.jacob(q_init);
    std::cout << "  rank(J) = " << rbs::rank(J) << "（4 列 3 秩）\n";
    std::cout << "  第 4 列（J4 工具滚转）范数 = " << std::scientific << std::setprecision(3)
              << J.col(3).norm() << std::defaultfloat
              << " -> 该关节对末端位置没有任何贡献（恒为 0 列）\n";
    std::cout << "  第 3 列（Z 轴移动关节）=";
    for(int r = 0; r < 3; ++r) {
        std::cout << std::setw(9) << std::fixed << std::setprecision(3) << J(r, 2);
    }
    std::cout << "  -> 纯竖直方向单位列，移动关节直接平移末端\n" << std::defaultfloat;

    demo::rule("4] 初始位姿 -> 工具路径 -> 运动过程（位置任务，TASK_DIM = 3）");
    demo::MotionStats<4> st = demo::run_point_to_point(scara, spec, q_init, 10, 1e-9);
    demo::print_motion_summary<4, 3>(st);

    std::cout << "  说明：位置任务下 ik() 对 4 个关节求最小范数解；J4 的位置列恒为 0，\n"
              << "        因此它不参与末端位置，解出的 J4 基本不变，末端点严格落在路径上。\n";

    std::cout << "\n本示例机型的 MuJoCo 可视化：uv run demo/run_demo.py --demo demo_scara\n";
    std::cout << "\n================ demo_scara 结束 ================\n";
    return 0;
}
