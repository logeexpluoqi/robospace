/**
 * @file mj_export.cpp
 * @brief Export the library's OWN modified DH models and inverse kinematics trajectories to a
 *        JSON file consumed by demo/mujoco/render_demo.py.
 *
 *        The visualisation must show what robospace itself computes, so nothing is re-modelled on
 *        the Python side: this program writes, for every robot,
 *          - `links`      : the modified DH table (alpha, a, d, theta, offset, qlim, joint type),
 *          - `trajectory` : a joint trajectory, either obtained by solving a CARTESIAN path with
 *                           ik() or generated directly in JOINT space (see `motion` below),
 *          - `fk_pose`    : the fk() pose of every joint sample, used by MuJoCo as the cross-check
 *                           ground truth.
 *        The Python renderer turns `links` into an MJCF scene and compares MuJoCo's forward
 *        kinematics against `fk_pose`.
 *
 *        Modified DH parameters (Craig): T(i-1, i) = Rx(alpha) * Dx(a) * Rz(theta) * Dz(d)
 *        revolute joint:  theta = q + theta_const + offset, d = d_const
 *        prismatic joint: theta = theta_const,            d = q + d_const + offset
 *        lengths in mm, angles in deg (AngleUnit::DEG).
 *
 *        Robots covered - one entry per model demonstrated by the five demo programs, so that
 *        "the robots a demo shows" can be visualised as a group (see the `demo` field and the
 *        top level `demos` map; both are used by render_demo.py's --demo / --list):
 *
 *          demo            | robot id      | model definition copied verbatim from
 *          ----------------+---------------+----------------------------------------------
 *          demo_arm6       | arm6          | demo_arm6.cpp  armLinks()    (6R, pose task)
 *          demo_arm3       | arm3_3r       | demo_arm3.cpp  arm3rLinks()  (3R, JOINT-SPACE demo)
 *          demo_arm3       | arm3_rrp      | demo_arm3.cpp  rrpLinks()    (RRP / SCARA, position)
 *          demo_arm3       | arm3_tool     | demo_arm3.cpp  arm3rOffsetLinks()+toolLinkPerp()
 *          demo_prismatic  | gantry3       | demo_prismatic.cpp gantry3Links() (3 prismatic)
 *          demo_prismatic  | gantry6       | demo_prismatic.cpp gantry6Links() (gantry+3R wrist)
 *          demo_arm7       | arm7          | demo_arm7.cpp  armLinks()    (7-DOF S-R-S, pose)
 *          demo_stdh       | puma560       | demo_stdh.cpp  puma560Table() converted by form_sdh()
 *          demo_stdh       | puma560_tool  | demo_stdh.cpp section [3], tool row + locked link
 *
 *        `motion` distinguishes how the trajectory was produced:
 *          - "ik"           : a Cartesian path was tracked with ik(); the residuals are stored
 *                             in `ik_residual` and printed on stderr;
 *          - "joint_space"  : the trajectory is a joint-space motion, `ik_residual` is null
 *                             (no Cartesian target exists). Used by arm3_3r, whose position
 *                             Jacobian has rank 2 - the tool point is stuck on a sphere, so a
 *                             generic 3-D Cartesian path cannot be tracked.
 *
 *        Usage: mj_export [--out PATH]     (default build/mj_export.json)
 */

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "robospace/robospace.h"

namespace rbs = robospace;
using rbs::AngleUnit;
using rbs::JointType;
using nlohmann::json;

namespace {

// Number of path samples written per robot (kept inside the 60..120 range).
constexpr int kSamples = 90;

/* ---------------------------------------------------------------- model definitions ---- */
/* Every function below is a verbatim copy of the model used by the matching demo program. */

// demo_arm6.cpp : 6R articulated arm (3R positioner + 3R wrist), pose task
std::vector<rbs::RoboLink<double>> arm6_links()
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

// demo_arm3.cpp (A) : plain 3R position arm - the position Jacobian has rank 2, because the
// origin of the end frame lies ON the last joint axis, so its linear column is identically
// zero and the tool point stays on a sphere (radius 300 mm centred at (0, 0, d1)).
std::vector<rbs::RoboLink<double>> arm3_3r_links()
{
    return {
        { "L1", 0.0, 0.0, 100.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
        { "L2", 90.0, 0.0, 0.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
        { "L3", -90.0, 0.0, 300.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
    };
}

// demo_arm3.cpp (B) : RRP (SCARA-like) position robot, rank 3
std::vector<rbs::RoboLink<double>> arm3_rrp_links()
{
    return {
        { "L1", 0.0, 0.0, 100.0, 0.0, 0.0, { -180.0, 180.0 }, JointType::REVOLUTE },
        { "L2", 0.0, 300.0, 0.0, 0.0, 0.0, { -180.0, 180.0 }, JointType::REVOLUTE },
        { "L3", 0.0, 250.0, 0.0, 0.0, 0.0, { 0.0, 500.0 }, JointType::PRISMATIC },
    };
}

// demo_arm3.cpp (C2) : the third link uses a PERPENDICULAR offset (a = 300 instead of
// d = 300) and a LOCKED tool link (qlim = {0, 0}, a = 100) is appended. The chain itself then
// reaches rank 3 and the locked joint contributes an exactly zero Jacobian column.
std::vector<rbs::RoboLink<double>> arm3_tool_links()
{
    return {
        { "L1", 0.0, 0.0, 100.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
        { "L2", 90.0, 0.0, 0.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
        { "L3", -90.0, 300.0, 0.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE },
        { "T", 0.0, 100.0, 0.0, 0.0, 0.0, { 0.0, 0.0 }, JointType::REVOLUTE },
    };
}

// demo_prismatic.cpp (a) : 3-axis cartesian gantry, three orthogonal prismatic axes
std::vector<rbs::RoboLink<double>> gantry3_links()
{
    return {
        { "P1", 0.0, 0.0, 0.0, 0.0, 0.0, { -500.0, 500.0 }, JointType::PRISMATIC },
        { "P2", -90.0, 0.0, 0.0, 90.0, 0.0, { -500.0, 500.0 }, JointType::PRISMATIC },
        { "P3", 90.0, 0.0, 0.0, 0.0, 0.0, { -500.0, 500.0 }, JointType::PRISMATIC },
    };
}

// demo_prismatic.cpp (b) : the same gantry followed by a 3R wrist, full pose task
std::vector<rbs::RoboLink<double>> gantry6_links()
{
    std::vector<rbs::RoboLink<double>> links = gantry3_links();
    links.push_back({ "R4", -90.0, 0.0, 100.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE });
    links.push_back({ "R5", 90.0, 0.0, 0.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE });
    links.push_back({ "R6", -90.0, 0.0, 150.0, 0.0, 0.0, { -360.0, 360.0 }, JointType::REVOLUTE });
    return links;
}

// demo_arm7.cpp : 7-DOF redundant S-R-S arm, pose task
std::vector<rbs::RoboLink<double>> arm7_links()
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

// demo_stdh.cpp : PUMA560 standard DH table (Robotics Toolbox values)
std::vector<rbs::StandardDhLink<double>> puma560_table()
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

// demo_stdh.cpp section [3] : the same table with a TILTED tool row (a_6 = 30 mm, alpha_6 = 20 deg)
std::vector<rbs::StandardDhLink<double>> puma560_tool_table()
{
    std::vector<rbs::StandardDhLink<double>> table = puma560_table();
    table[5].a = 30.0;
    table[5].alpha = 20.0;
    return table;
}

/* ------------------------------------------------------------------------ helpers ---- */

json link_to_json(const rbs::RoboLink<double> &l)
{
    const rbs::VecX<2, double> lim = l.qlim(AngleUnit::DEG);
    return json{
        { "name", l.name() },
        { "type", l.jtype() == JointType::REVOLUTE ? "revolute" : "prismatic" },
        { "alpha", l.alpha(AngleUnit::DEG) },
        { "a", l.a() },
        { "d", l.d() },
        { "theta", l.theta(AngleUnit::DEG) },
        { "offset", l.offset(AngleUnit::DEG) },
        { "qlim", { lim(0), lim(1) } },
    };
}

json links_to_json(const std::vector<rbs::RoboLink<double>> &links)
{
    json jlinks = json::array();
    for(const rbs::RoboLink<double> &l : links) {
        jlinks.push_back(link_to_json(l));
    }
    return jlinks;
}

// angle (deg) between two rotations, via the Frobenius metric ||Ra - Rb||_F = 2*sqrt(2)*sin(a/2)
// (the acos((trace-1)/2) formula floors at ~1e-6 deg because the trace of a near-identity
// rotation is 3 only to within ~1e-15)
double rotation_angle_deg(const rbs::MatX<3, 3, double> &Ra, const rbs::MatX<3, 3, double> &Rb)
{
    const double s = std::clamp((Ra - Rb).norm() / (2.0 * std::sqrt(2.0)), -1.0, 1.0);
    return 2.0 * std::asin(s) * 180.0 / M_PI;
}

/**
 * @brief Build the JSON entry of one robot: MDH table + IK trajectory + FK ground truth
 *
 * @tparam ChainT RoboChain<...> type
 * @param name robot name used by the JSON and by the renderer
 * @param demo demo program this model is copied from (demo_arm6 / demo_arm3 / ...)
 * @param chain the chain to solve (its links are exported verbatim)
 * @param q_nom nominal joint configuration, the trajectory is centred on its fk() pose
 * @param path_kind short machine readable path tag
 * @param path_desc human readable path description (printed and stored)
 * @param target_gen maps a normalised path parameter s in [0, 1] and the nominal pose to a
 *                   task space target, so the path length is independent of the robot
 */
template<typename ChainT, typename TargetFn>
json export_robot(const std::string &name,
                  const std::string &demo,
                  ChainT &chain,
                  const rbs::VecX<ChainT::link_num, double> &q_nom,
                  const std::string &path_kind,
                  const std::string &path_desc,
                  const TargetFn &target_gen)
{
    constexpr int N = ChainT::link_num;
    constexpr int D = ChainT::task_dim;
    using VecN = rbs::VecX<N, double>;
    using VecD = rbs::VecX<D, double>;

    // clamp the nominal configuration into the joint limits before using it
    VecN q_start = q_nom;
    for(int i = 0; i < N; ++i) {
        const rbs::VecX<2, double> lim = chain.links()[i].qlim(AngleUnit::DEG);
        q_start(i) = std::max(lim(0), std::min(lim(1), q_start(i)));
    }
    const rbs::CPt<double> pose_nom = chain.fk(q_start, false, "ZYX");

    // ---------------- MDH table ----------------
    const json jlinks = links_to_json(chain.links());

    // ---------------- IK trajectory ----------------
    constexpr double tol = 1e-9;
    constexpr int max_iter = 8000;

    json jtraj = json::array();
    json jfk = json::array();
    json jpos_res = json::array();
    json jang_res = json::array();

    double max_pos = 0.0, max_ang = 0.0;
    int fallback_used = 0;

    VecN q_guess = q_start;
    for(int k = 0; k < kSamples; ++k) {
        const double s = (kSamples == 1) ? 0.0 : static_cast<double>(k) / static_cast<double>(kSamples - 1);
        const VecD pt = target_gen(s, pose_nom);

        VecN qi;
        bool ok = false;
        std::string last_err;
        try {
            qi = chain.ik(pt, q_guess, tol, max_iter, "ZYX");
            ok = true;
        } catch(const std::exception &e) {
            last_err = e.what();
        }

        if(!ok) {
            // fallback initial guesses: the nominal configuration, then the zero configuration
            const std::vector<VecN> fallbacks{ q_start, VecN::Zero() };
            for(const VecN &g : fallbacks) {
                try {
                    qi = chain.ik(pt, g, tol, max_iter, "ZYX");
                    ok = true;
                    ++fallback_used;
                    break;
                } catch(const std::exception &) {
                }
            }
        }
        if(!ok) {
            throw std::runtime_error("robot '" + name + "' IK failed at sample " + std::to_string(k) +
                                     " (path " + path_desc + "): " + last_err);
        }

        const rbs::CPt<double> pf = chain.fk(qi, false, "ZYX");

        jtraj.push_back(std::vector<double>(qi.data(), qi.data() + N));
        jfk.push_back(std::vector<double>(pf.data(), pf.data() + 6));

        const double perr = (pf.head<3>() - pt.template head<3>()).norm();
        double aerr = 0.0;
        if constexpr(D == 6) {
            const rbs::VecX<3, double> eul_t = pt.template tail<3>();
            const rbs::VecX<3, double> eul_c = pf.tail<3>();
            aerr = rotation_angle_deg(rbs::eul2rot<double, AngleUnit::DEG>(eul_t, "ZYX"),
                                      rbs::eul2rot<double, AngleUnit::DEG>(eul_c, "ZYX"));
        }
        jpos_res.push_back(perr);
        jang_res.push_back(aerr);
        max_pos = std::max(max_pos, perr);
        max_ang = std::max(max_ang, aerr);

        q_guess = qi; // continuation: warm start the next sample with the current solution
    }

    // report the residual statistics on stderr so a build log keeps the IK quality
    std::cerr << "  [IK] " << std::left << std::setw(12) << name << std::right << " 样本 " << kSamples
              << "，最大位置残差 = " << std::scientific << std::setprecision(3) << max_pos << " mm";
    if constexpr(D == 6) {
        std::cerr << "，最大姿态残差 = " << max_ang << " deg";
    }
    std::cerr << std::defaultfloat << "，回退初值次数 = " << fallback_used << "\n";

    return json{
        { "name", name },
        { "demo", demo },
        { "motion", "ik" },
        { "task_dim", D },
        { "joint_count", N },
        { "unit", "deg" },
        { "length_unit", "mm" },
        { "path", { { "kind", path_kind }, { "description", path_desc }, { "samples", kSamples } } },
        { "links", jlinks },
        { "trajectory", jtraj },
        { "fk_pose", jfk },
        { "ik_residual", { { "pos_max_mm", max_pos },
                           { "ang_max_deg", max_ang },
                           { "fallback_count", fallback_used },
                           { "pos_mm", jpos_res },
                           { "ang_deg", jang_res } } },
    };
}

/**
 * @brief Build the JSON entry of a robot animated in JOINT space (no Cartesian IK target)
 *
 *        Used by arm3_3r: its position Jacobian has rank 2 (the last joint can never move the
 *        tool point, whose distance to the base axis is therefore fixed), so asking ik() for a
 *        generic 3-D Cartesian path would fail point after point. The trajectory is generated
 *        directly in joint space instead and `ik_residual` is reported as JSON null - an honest
 *        "no IK target" marker rather than a fabricated residual.
 *
 * @tparam ChainT RoboChain<...> type
 * @param traj_gen maps a normalised parameter s in [0, 1] to a joint vector (deg / mm)
 */
template<typename ChainT, typename TrajFn>
json export_joint_robot(const std::string &name,
                        const std::string &demo,
                        ChainT &chain,
                        const std::string &path_desc,
                        const std::string &note,
                        const TrajFn &traj_gen)
{
    constexpr int N = ChainT::link_num;
    using VecN = rbs::VecX<N, double>;

    const json jlinks = links_to_json(chain.links());

    json jtraj = json::array();
    json jfk = json::array();

    VecN q_min, q_max;
    for(int i = 0; i < N; ++i) {
        const rbs::VecX<2, double> lim = chain.links()[i].qlim(AngleUnit::DEG);
        q_min(i) = lim(0);
        q_max(i) = lim(1);
    }

    for(int k = 0; k < kSamples; ++k) {
        const double s = (kSamples == 1) ? 0.0 : static_cast<double>(k) / static_cast<double>(kSamples - 1);
        VecN q = traj_gen(s);
        for(int i = 0; i < N; ++i) {
            q(i) = std::max(q_min(i), std::min(q_max(i), q(i)));
        }
        const rbs::CPt<double> pf = chain.fk(q, false, "ZYX");
        jtraj.push_back(std::vector<double>(q.data(), q.data() + N));
        jfk.push_back(std::vector<double>(pf.data(), pf.data() + 6));
    }

    std::cerr << "  [JS] " << std::left << std::setw(12) << name << std::right
              << " 关节空间演示（无 IK 目标），样本 " << kSamples << "，ik_residual = null\n";

    return json{
        { "name", name },
        { "demo", demo },
        { "motion", "joint_space" },
        { "task_dim", ChainT::task_dim },
        { "joint_count", N },
        { "unit", "deg" },
        { "length_unit", "mm" },
        { "path", { { "kind", "joint_swing" }, { "description", path_desc }, { "samples", kSamples } } },
        { "note", note },
        { "links", jlinks },
        { "trajectory", jtraj },
        { "fk_pose", jfk },
        { "ik_residual", nullptr },
    };
}

void print_usage(const char *exe)
{
    std::cout << "用法: " << exe << " [--out PATH]\n"
              << "  把 demo/ 下 5 个示例程序演示到的 9 种机器人模型的改进 DH 模型与轨迹导出为\n"
              << "  JSON（供 demo/mujoco 渲染并用 MuJoCo 正运动学交叉验证）。\n"
              << "  --out PATH   输出 JSON 路径，默认 build/mj_export.json（相对仓库根）\n"
              << "  -h, --help   显示本帮助\n"
              << "  robot id 与 demo 的对应关系见本文件头部注释，也见 JSON 的 demos 字段。\n";
}

} // namespace

int main(int argc, char **argv)
{
    std::string out_path = "build/mj_export.json";
    for(int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if(arg == "--out") {
            if(i + 1 >= argc) {
                std::cerr << "错误: --out 需要一个路径参数\n";
                return 2;
            }
            out_path = argv[++i];
        } else if(arg == "-h" || arg == "--help") {
            print_usage(argv[0]);
            return 0;
        } else {
            std::cerr << "错误: 未知参数 '" << arg << "'\n";
            print_usage(argv[0]);
            return 2;
        }
    }

    std::cout << "================ robospace -> MuJoCo 模型/轨迹导出 (mj_export) ================\n";
    std::cout << "改进 DH: T(i-1,i) = Rx(alpha)*Dx(a)*Rz(theta)*Dz(d)；长度 mm，角度 deg\n";
    std::cout << "每个机器人导出 " << kSamples << " 个采样点（笛卡尔路径经 ik() 求解，或关节空间直接生成）\n";
    std::cout << "IK 残差统计见下方 stderr；关节空间机型标注 [JS]：\n";

    json robots = json::array();
    std::map<std::string, std::vector<std::string>> demo_map;

    auto add = [&](const json &jr, const std::string &demo, const std::string &name) {
        robots.push_back(jr);
        demo_map[demo].push_back(name);
    };

    try {
        /* ---------------- demo_arm6: arm6 (6R, pose task) ---------------- */
        {
            rbs::RoboChain<6, 6, double, AngleUnit::DEG> chain("arm6", arm6_links());
            // nominal configuration picked by a workspace-margin search (best translation margin)
            const rbs::VecX<6, double> q_nom = { -105.0, 105.0, 135.0, -75.0, 15.0, -150.0 };
            auto target = [](double s, const rbs::CPt<double> &nom) {
                const double phi = 2.0 * M_PI * s;
                rbs::VecX<6, double> pt;
                pt(0) = nom(0) + 60.0 * std::cos(phi);
                pt(1) = nom(1) + 60.0 * std::sin(phi);
                pt(2) = nom(2) + 18.0 * std::sin(2.0 * phi);
                pt(3) = nom(3) + 10.0 * std::sin(2.0 * phi);
                pt(4) = nom(4) + 10.0 * std::sin(2.0 * phi);
                pt(5) = nom(5) + 10.0 * std::sin(2.0 * phi);
                return pt;
            };
            add(export_robot("arm6", "demo_arm6", chain, q_nom, "circle",
                             "末端走半径 60mm 的圆，叠加小幅螺旋(z)与姿态摆动", target),
                "demo_arm6", "arm6");
        }

        /* ---------------- demo_arm3 (A): arm3_3r - joint-space demo ---------------- */
        {
            rbs::RoboChain<3, 3, double, AngleUnit::DEG> chain("arm3_3r", arm3_3r_links());

            const std::string note =
                    "关节空间演示（无 IK 目标）：位置雅可比秩为 2（末端原点落在最后一个关节的轴线"
                    "上，该关节的位置列恒为零），末端点被约束在球面上，无法跟踪任意 3 维笛卡尔路"
                    "径，故轨迹直接由关节空间生成，ik_residual 为 null。";
            auto traj = [](double s) {
                const double phi = 2.0 * M_PI * s;
                rbs::VecX<3, double> q;
                q(0) = 360.0 * s;              // q1: one full turn (qlim +-360 deg)
                q(1) = 50.0 * std::sin(phi);   // q2: +-50 deg swing
                q(2) = 70.0 * std::sin(phi);   // q3: +-70 deg swing (moves NO end point position)
                return q;
            };
            const json jr = export_joint_robot("arm3_3r", "demo_arm3", chain,
                                               "q1 整周回转 + q2/q3 周期性摆动（关节空间，无 IK 目标）",
                                               note, traj);

            // measured invariants: rank(J) and the sphere the tool point is locked to
            const rbs::VecX<3, double> q_check = { 30.0, -30.0, 40.0 };
            const int rank = rbs::rank(chain.jacob(q_check));
            const rbs::VecX<3, double> center(0.0, 0.0, chain.links()[0].d());
            double r_min = std::numeric_limits<double>::max(), r_max = 0.0;
            for(const json &fk : jr["fk_pose"]) {
                const rbs::VecX<3, double> p(fk[0].get<double>(), fk[1].get<double>(), fk[2].get<double>());
                const double r = (p - center).norm();
                r_min = std::min(r_min, r);
                r_max = std::max(r_max, r);
            }
            std::cout << "  [JS] " << std::left << std::setw(12) << "arm3_3r" << std::right
                      << " rank(J) = " << rank << "（一般位形）；轨迹上 |p_end - (0,0,"
                      << chain.links()[0].d() << ")| = " << std::fixed << std::setprecision(6)
                      << r_min << " ~ " << r_max << " mm（末端只能在球面上 -> 位置工作面 2 维）\n"
                      << std::defaultfloat;

            add(jr, "demo_arm3", "arm3_3r");
        }

        /* ---------------- demo_arm3 (B): arm3_rrp (RRP, position task) ---------------- */
        {
            rbs::RoboChain<3, 3, double, AngleUnit::DEG> chain("arm3_rrp", arm3_rrp_links());
            const rbs::VecX<3, double> q_nom = { 30.0, -45.0, 150.0 };
            auto target = [](double s, const rbs::CPt<double> &) {
                const double phi = 2.0 * M_PI * s;
                rbs::VecX<3, double> pt;
                pt(0) = 300.0 + 100.0 * std::cos(phi);
                pt(1) = 150.0 + 100.0 * std::sin(phi);
                pt(2) = 250.0 + 40.0 * std::sin(2.0 * phi);
                return pt;
            };
            add(export_robot("arm3_rrp", "demo_arm3", chain, q_nom, "circle",
                             "位置任务：末端在半径 100mm 的圆上运动，z 小幅起伏", target),
                "demo_arm3", "arm3_rrp");
        }

        /* ---------------- demo_arm3 (C2): arm3_tool (rank 3 + locked tool link) ---------------- */
        {
            rbs::RoboChain<3, 4, double, AngleUnit::DEG> chain("arm3_tool", arm3_tool_links());
            // The workspace of this chain is a spherical shell around (0, 0, d1): the tool distance
            // to that centre is r = sqrt(1e5 + 6e4*cos q3), i.e. 200..400 mm. The nominal
            // configuration is placed at r ~ 300 mm (the middle of the shell, ~100 mm of radial
            // margin on both sides) so the 70 mm path stays far from the 200/400 mm boundaries.
            // The 4th joint (tool link) is locked by qlim = {0, 0} and stays 0 forever.
            const rbs::VecX<4, double> q_nom = { 30.0, -30.0, 100.0, 0.0 };
            auto target = [](double s, const rbs::CPt<double> &nom) {
                const double phi = 2.0 * M_PI * s;
                rbs::VecX<3, double> pt;
                pt(0) = nom(0) + 70.0 * std::cos(phi);
                pt(1) = nom(1) + 70.0 * std::sin(phi);
                pt(2) = nom(2) + 30.0 * std::sin(2.0 * phi);
                return pt;
            };
            add(export_robot("arm3_tool", "demo_arm3", chain, q_nom, "circle",
                             "位置任务：偏置工具点走半径 70mm 的圆，第 4 关节（工具）锁死", target),
                "demo_arm3", "arm3_tool");
        }

        /* ---------------- demo_prismatic (a): gantry3 (3 prismatic, position task) ---------------- */
        {
            rbs::RoboChain<3, 3, double, AngleUnit::DEG> chain("gantry3", gantry3_links());
            const rbs::VecX<3, double> q_nom = { 100.0, -200.0, 150.0 };
            auto target = [](double s, const rbs::CPt<double> &nom) {
                const double phi = 2.0 * M_PI * s;
                rbs::VecX<3, double> pt;
                pt(0) = nom(0) + 80.0 * std::cos(phi);
                pt(1) = nom(1) + 80.0 * std::sin(phi);
                pt(2) = nom(2) + 60.0 * std::sin(2.0 * phi);
                return pt;
            };
            add(export_robot("gantry3", "demo_prismatic", chain, q_nom, "helix",
                             "直角坐标龙门：末端走半径 80mm 的螺旋（圆 + z 起伏）", target),
                "demo_prismatic", "gantry3");
        }

        /* ---------------- demo_prismatic (b): gantry6 (gantry + 3R wrist, pose task) ---------------- */
        {
            rbs::RoboChain<6, 6, double, AngleUnit::DEG> chain("gantry6", gantry6_links());
            const rbs::VecX<6, double> q_nom = { 100.0, -200.0, 150.0, 20.0, -30.0, 40.0 };
            auto target = [](double s, const rbs::CPt<double> &nom) {
                const double phi = 2.0 * M_PI * s;
                rbs::VecX<6, double> pt;
                pt(0) = nom(0) + 80.0 * std::cos(phi);
                pt(1) = nom(1) + 80.0 * std::sin(phi);
                pt(2) = nom(2) + 28.0 * std::sin(2.0 * phi);
                pt(3) = nom(3) + 10.0 * std::sin(2.0 * phi);
                pt(4) = nom(4) + 10.0 * std::sin(2.0 * phi);
                pt(5) = nom(5) + 10.0 * std::sin(2.0 * phi);
                return pt;
            };
            add(export_robot("gantry6", "demo_prismatic", chain, q_nom, "circle",
                             "龙门 + 3R 手腕：末端走半径 80mm 的圆并带姿态摆动", target),
                "demo_prismatic", "gantry6");
        }

        /* ---------------- demo_arm7: arm7 (7-DOF redundant, pose task) ---------------- */
        {
            rbs::RoboChain<6, 7, double, AngleUnit::DEG> chain("arm7", arm7_links());
            // nominal configuration picked by a workspace-margin search
            const rbs::VecX<7, double> q_nom = { -150.0, 120.0, -15.0, 105.0, 15.0, -105.0, -45.0 };
            auto target = [](double s, const rbs::CPt<double> &nom) {
                const double phi = 2.0 * M_PI * s;
                rbs::VecX<6, double> pt;
                pt(0) = nom(0) + 80.0 * std::cos(phi);
                pt(1) = nom(1) + 80.0 * std::sin(phi);
                pt(2) = nom(2) + 28.0 * std::sin(2.0 * phi);
                pt(3) = nom(3) + 12.0 * std::sin(2.0 * phi);
                pt(4) = nom(4) + 12.0 * std::sin(2.0 * phi);
                pt(5) = nom(5) + 12.0 * std::sin(2.0 * phi);
                return pt;
            };
            add(export_robot("arm7", "demo_arm7", chain, q_nom, "circle",
                             "7 自由度冗余臂：末端走半径 80mm 的圆并带姿态摆动", target),
                "demo_arm7", "arm7");
        }

        /* ---------------- demo_stdh: puma560 (standard DH -> MDH via form_sdh) ---------------- */
        {
            const std::vector<rbs::StandardDhLink<double>> table = puma560_table();
            const std::vector<JointType> types(6, JointType::REVOLUTE);
            const std::vector<rbs::VecX<2, double>> qlim(6, rbs::VecX<2, double>{ -160.0, 160.0 });
            rbs::MatX<4, 4, double> base_bias = rbs::MatX<4, 4, double>::Identity();
            rbs::MatX<4, 4, double> tool_bias = rbs::MatX<4, 4, double>::Identity();
            const std::vector<rbs::RoboLink<double>> links =
                    rbs::form_sdh<double, AngleUnit::DEG>(table, types, qlim, &base_bias, &tool_bias);

            rbs::RoboChain<6, 6, double, AngleUnit::DEG> chain("puma560", links);
            const rbs::VecX<6, double> q_nom = { 20.0, -30.0, 50.0, -20.0, 40.0, 15.0 };
            auto target = [](double s, const rbs::CPt<double> &nom) {
                const double phi = 2.0 * M_PI * s;
                rbs::VecX<6, double> pt;
                pt(0) = nom(0) + 90.0 * std::cos(phi);
                pt(1) = nom(1) + 90.0 * std::sin(phi);
                pt(2) = nom(2) + 30.0 * std::sin(2.0 * phi);
                pt(3) = nom(3) + 12.0 * std::sin(2.0 * phi);
                pt(4) = nom(4) + 12.0 * std::sin(2.0 * phi);
                pt(5) = nom(5) + 12.0 * std::sin(2.0 * phi);
                return pt;
            };
            add(export_robot("puma560", "demo_stdh", chain, q_nom, "circle",
                             "标准 DH 表经 form_sdh 转换：末端走半径 90mm 的圆", target),
                "demo_stdh", "puma560");

            // the exported MDH chain alone reproduces the standard DH model only when the tool
            // bias is the identity; assert it so the JSON contract (links + trajectory) is exact
            const double tool_dev = (tool_bias - rbs::MatX<4, 4, double>::Identity()).cwiseAbs().maxCoeff();
            const double base_dev = (base_bias - rbs::MatX<4, 4, double>::Identity()).cwiseAbs().maxCoeff();
            std::cout << "  [DH] " << std::left << std::setw(12) << "puma560" << std::right
                      << " 标准DH->改进DH 补偿: |base_bias - I| = " << std::scientific
                      << std::setprecision(3) << base_dev << ", |tool_bias - I| = " << tool_dev
                      << std::defaultfloat << "（为 I 时 JSON 中的 links 即等价模型）\n";
            if(tool_dev > 1e-12 || base_dev > 1e-12) {
                std::cerr << "  [警告] puma560 的补偿非单位阵，JSON 未包含 base/tool bias 时不等价\n";
            }
        }

        /* ---------------- demo_stdh: puma560_tool (tool row -> locked tool link) ---------------- */
        {
            const std::vector<rbs::StandardDhLink<double>> tool_table = puma560_tool_table();
            const std::vector<JointType> types(6, JointType::REVOLUTE);
            const std::vector<rbs::VecX<2, double>> qlim(6, rbs::VecX<2, double>{ -160.0, 160.0 });
            rbs::MatX<4, 4, double> tool_bias = rbs::MatX<4, 4, double>::Identity();
            std::vector<rbs::RoboLink<double>> links =
                    rbs::form_sdh<double, AngleUnit::DEG>(tool_table, types, qlim, nullptr, &tool_bias);
            // the tool bias Rx(alpha_6)*Dx(a_6) of the standard DH table is exactly the modified DH
            // transform of one extra link with theta = d = 0 and qlim = {0, 0}: appending it as a
            // LOCKED tool link makes the 7-link chain equal to the tool-compensated 6-link model.
            links.push_back({ "T", tool_table[5].alpha, tool_table[5].a, 0.0, 0.0, 0.0,
                              { 0.0, 0.0 }, JointType::REVOLUTE });

            rbs::RoboChain<6, 7, double, AngleUnit::DEG> chain("puma560_tool", links);
            const rbs::VecX<7, double> q_nom = { 20.0, -30.0, 50.0, -20.0, 40.0, 15.0, 0.0 };
            auto target = [](double s, const rbs::CPt<double> &nom) {
                const double phi = 2.0 * M_PI * s;
                rbs::VecX<6, double> pt;
                pt(0) = nom(0) + 80.0 * std::cos(phi);
                pt(1) = nom(1) + 80.0 * std::sin(phi);
                pt(2) = nom(2) + 28.0 * std::sin(2.0 * phi);
                pt(3) = nom(3) + 12.0 * std::sin(2.0 * phi);
                pt(4) = nom(4) + 12.0 * std::sin(2.0 * phi);
                pt(5) = nom(5) + 12.0 * std::sin(2.0 * phi);
                return pt;
            };
            add(export_robot("puma560_tool", "demo_stdh", chain, q_nom, "circle",
                             "PUMA560 + 工具行：偏置工具点走半径 80mm 的圆，第 7 关节（工具）锁死",
                             target),
                "demo_stdh", "puma560_tool");

            // assert that the locked tool link reproduces the tool bias of the standard DH model
            const std::vector<rbs::RoboLink<double>> links6(links.begin(), links.begin() + 6);
            rbs::RoboChain<6, 6, double, AngleUnit::DEG> base("puma560_tool_base", links6);
            const rbs::VecX<6, double> q6 = { 20.0, -30.0, 50.0, -20.0, 40.0, 15.0 };
            const rbs::VecX<7, double> q7 = { q6(0), q6(1), q6(2), q6(3), q6(4), q6(5), 0.0 };
            const rbs::MatX<4, 4, double> T7 = chain.tr(q7);
            const rbs::MatX<4, 4, double> T6_tool = base.tr(q6) * tool_bias;
            const double dev = (T7 - T6_tool).cwiseAbs().maxCoeff();
            std::cout << "  [DH] " << std::left << std::setw(12) << "puma560_tool" << std::right
                      << " 第 7 关节锁死(=0)时 max|T(0,7) - T(0,6)*tool_bias| = " << std::scientific
                      << std::setprecision(3) << dev << std::defaultfloat
                      << "（锁死工具连杆等价于标准 DH 的工具补偿）\n";
            if(dev > 1e-12) {
                std::cerr << "  [警告] puma560_tool 的锁死工具连杆与 tool_bias 不等价\n";
            }
        }
    } catch(const std::exception &e) {
        std::cerr << "导出失败: " << e.what() << "\n";
        return 1;
    }

    // ---------------- write the JSON ----------------
    json jdemos = json::object();
    for(const auto &entry : demo_map) {
        jdemos[entry.first] = entry.second;
    }

    json doc{
        { "version", 2 },
        { "generator", "mj_export (robospace)" },
        { "length_unit", "mm" },
        { "angle_unit", "deg" },
        { "robots", robots },
        { "demos", jdemos },
    };

    try {
        const std::filesystem::path p(out_path);
        if(p.has_parent_path()) {
            std::filesystem::create_directories(p.parent_path());
        }
        std::ofstream ofs(p);
        if(!ofs) {
            std::cerr << "错误: 无法写入文件 " << out_path << "\n";
            return 1;
        }
        ofs << doc.dump(2) << "\n";
    } catch(const std::exception &e) {
        std::cerr << "错误: 写 JSON 失败: " << e.what() << "\n";
        return 1;
    }

    std::cout << "\n已导出 " << robots.size() << " 个机器人 -> " << out_path << "\n";
    std::cout << "demo 分组:\n";
    for(const auto &entry : demo_map) {
        std::cout << "  " << std::left << std::setw(16) << entry.first << std::right << " :";
        for(const std::string &n : entry.second) {
            std::cout << " " << n;
        }
        std::cout << "\n";
    }
    std::cout << "================ mj_export 结束 ================\n";
    return 0;
}
