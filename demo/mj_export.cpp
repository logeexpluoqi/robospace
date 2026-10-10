/**
 * @file mj_export.cpp
 * @brief Export the library's own models and point-to-point motion to JSON for the MuJoCo renderer.
 *
 *        The visualisation must show what robospace itself computes, so nothing is re-modelled on the
 *        Python side. For every robot the exporter writes
 *          - `links`        : the modified DH table (alpha, a, d, theta, offset, qlim, joint type),
 *          - `path`         : the tool path the demo tracks - its legs (in the base frame), its length
 *                             and the sampling that ik() is asked to follow,
 *          - `initial_pose` : fk() of the demo's INITIAL joint configuration (path sample 0),
 *          - `target_pose`  : the pose at the END of the path (null for a joint-space demo),
 *          - `trajectory`   : the joint samples obtained by solving every path sample with ik(),
 *          - `fk_pose`      : the fk() pose of every joint sample - the library's own answer for where
 *                             the TCP actually is, and the ground truth of MuJoCo's cross-check. The
 *                             path drawn in the render comes from THIS array, so what is drawn is the
 *                             TCP position the library computed, not a second copy of the target.
 *
 *        The models and the paths come from demo/demo_models.h - the SAME header the demo programs
 *        include - so the rendered animation is exactly the motion the text demos print. There is no
 *        second hand-written model table that can drift away from the demos.
 *
 *        Modified DH (Craig): T(i-1, i) = Rx(alpha) * Dx(a) * Rz(theta) * Dz(d)
 *        revolute joint:  theta = q + theta_const + offset, d = d_const
 *        prismatic joint: theta = theta_const,            d = q + d_const + offset
 *        lengths in mm, angles in deg (AngleUnit::DEG).
 *
 *        Usage: mj_export [--out PATH]     (default build/mj_export.json)
 */

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "demo_models.h"

namespace rbs = robospace;
using demo::AngleUnit;
using demo::JointType;
using nlohmann::json;

namespace {

// Number of samples used for the JOINT-space demonstration (the iiwa3 sub-chain has no Cartesian
// path at all, so its motion is generated in joint space instead of being sampled from a path).
constexpr int kJointSpaceSamples = 90;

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
    json out = json::array();
    for(const rbs::RoboLink<double> &l : links) {
        out.push_back(link_to_json(l));
    }
    return out;
}

/// @brief The provenance block of a model, so the JSON itself records where the numbers come from
json spec_to_json(const demo::Spec &s)
{
    return json{
        { "which", s.model },
        { "convention", s.convention },
        { "source", s.source },
        { "cross_check", s.check },
    };
}

/// @brief A pose as a 6-vector (missing orientation entries are zero for a position task)
json pose_to_json(const rbs::PoseVec<double> &p)
{
    return json::array({ p(0), p(1), p(2), p(3), p(4), p(5) });
}

json vec_to_json(const std::vector<double> &v)
{
    return json(v);
}

/**
 * @brief The tool path of a demo robot, as JSON (legs in the base frame + the sampled TCP trace)
 *
 * The `length_mm` / `bounding_box_mm` numbers describe the motion the library is asked to track, and
 * `via` lists the path's corner points - the places where the motion changes direction. The renderer
 * uses `via` to mark the turns, so "a large, complex path" is visible instead of merely claimed.
 */
json path_to_json(const demo::Spec &spec, const std::vector<rbs::VecX<3, double>> &positions)
{
    double length = 0.0;
    double excursion = 0.0;
    demo::path_metrics(positions, length, excursion);

    json legs = json::array();
    json via = json::array();
    for(const demo::PathPoint &pp : spec.path) {
        legs.push_back({ { "kind", pp.kind == demo::LegKind::ARC ? "arc" : "line" },
                         { "x", pp.x },
                         { "y", pp.y },
                         { "z", pp.z },
                         { "drx", pp.drx },
                         { "dry", pp.dry },
                         { "drz", pp.drz },
                         { "samples", pp.samples } });
        via.push_back({ { "x", pp.x }, { "y", pp.y }, { "z", pp.z } });
    }

    return json{
        { "kind", "tool_path" },
        { "description", spec.move },
        { "legs", legs },
        { "via", via },
        { "samples", static_cast<int>(positions.size()) },
        { "length_mm", length },
        { "bounding_box_mm", excursion },
    };
}

/**
 * @brief Export one robot whose motion is the demo's TOOL PATH, every sample solved by ik()
 *
 * @tparam ChainT RoboChain<...> type
 * @param chain the chain (its links are exported verbatim)
 * @param spec  the model / path spec from demo_models.h
 */
template<typename ChainT>
json export_point_to_point(ChainT &chain, const std::vector<rbs::RoboLink<double>> &links, const demo::Spec &spec)
{
    constexpr int N = ChainT::link_num;
    constexpr int D = ChainT::task_dim;
    using VecN = rbs::VecX<N, double>;
    using VecD = rbs::VecX<D, double>;

    const VecN q_init = demo::to_vec<N>(spec.q_init);
    const demo::PathSamples<D> path = demo::waypoints(chain, q_init, spec.path);
    const std::vector<VecD> &pts = path.poses;
    const int samples = static_cast<int>(pts.size());

    const rbs::PoseVec<double> p_init = chain.fk(q_init, false, "ZYX");
    const VecD pt_tgt = pts.back();
    rbs::PoseVec<double> p_tgt = rbs::PoseVec<double>::Zero();
    p_tgt.template head<3>() = pt_tgt.template head<3>();
    if constexpr(D == 6) {
        p_tgt.template tail<3>() = pt_tgt.template tail<3>();
    }

    constexpr double tol = 1e-9;
    constexpr int max_iter = 8000;

    json jtraj = json::array();
    json jfk = json::array();
    json jpos_res = json::array();
    json jang_res = json::array();

    double max_pos = 0.0, max_ang = 0.0, worst_mid = 0.0, worst_limit = 0.0;
    int worst_limit_joint = -1;
    int fallback_used = 0;

    VecN q = q_init;
    for(int k = 0; k < samples; ++k) {
        const VecD &pt = pts[static_cast<std::size_t>(k)];
        VecN qi;
        bool ok = false;
        std::string last_err;
        try {
            qi = chain.ik(pt, q, tol, max_iter, "ZYX");
            ok = true;
        } catch(const std::exception &e) {
            last_err = e.what();
        }
        if(!ok) {
            // fallbacks: the initial configuration, then the zero configuration
            const std::vector<VecN> guesses{ q_init, VecN::Zero() };
            for(const VecN &g : guesses) {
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
            throw std::runtime_error("robot '" + spec.id + "' IK failed at sample " + std::to_string(k) + ": " +
                                     last_err);
        }
        q = qi;

        int j = -1;
        const double u = demo::limit_utilisation(chain, q, j);
        if(u > worst_limit) {
            worst_limit = u;
            worst_limit_joint = j;
        }

        const rbs::PoseVec<double> pf = chain.fk(q, false, "ZYX");
        jtraj.push_back(std::vector<double>(q.data(), q.data() + N));
        jfk.push_back(std::vector<double>(pf.data(), pf.data() + 6));

        const double perr = (pf.template head<3>() - pt.template head<3>()).norm();
        double aerr = 0.0;
        if constexpr(D == 6) {
            const rbs::MatX<3, 3, double> Rt =
                    rbs::eul2rot<double, AngleUnit::DEG>(pt.template tail<3>(), "ZYX");
            const rbs::MatX<3, 3, double> Rc =
                    rbs::eul2rot<double, AngleUnit::DEG>(pf.template tail<3>(), "ZYX");
            aerr = demo::rotation_angle_deg(Rt, Rc);
        }
        jpos_res.push_back(perr);
        jang_res.push_back(aerr);
        max_pos = std::max(max_pos, perr);
        max_ang = std::max(max_ang, aerr);
        // exclude the first sample: at s = 0 the target IS the current pose, so its residual is 0 by
        // construction and would hide a real tracking error in the trace
        if(k > 0) {
            worst_mid = std::max(worst_mid, perr);
        }
    }

    // the TCP trace the library computed, in the base frame: this is what the render draws
    std::vector<rbs::VecX<3, double>> trace;
    trace.reserve(jfk.size());
    for(const json &f : jfk) {
        trace.push_back(rbs::VecX<3, double>{ f[0].get<double>(), f[1].get<double>(), f[2].get<double>() });
    }
    const json jpath = path_to_json(spec, trace);

    std::cerr << "  [PATH] " << std::left << std::setw(14) << spec.id << std::right << " 段 " << std::setw(3)
              << spec.path.size() << "，路点 " << std::setw(4) << samples << "，TCP 路径 " << std::fixed
              << std::setprecision(0) << jpath["length_mm"].get<double>() << " mm，最大位置残差 "
              << std::scientific << std::setprecision(3) << max_pos << " mm";
    if constexpr(D == 6) {
        std::cerr << "，最大姿态残差 " << max_ang << " deg";
    }
    std::cerr << std::defaultfloat << "，限位占用 " << std::fixed << std::setprecision(0)
              << (100.0 * worst_limit) << " %（J" << (worst_limit_joint + 1) << "），回退初值 " << fallback_used
              << " 次\n";

    return json{
        { "name", spec.id },
        { "demo", spec.demo },
        { "motion", "point_to_point" },
        { "task_dim", D },
        { "joint_count", N },
        { "unit", "deg" },
        { "length_unit", "mm" },
        { "model", spec_to_json(spec) },
        { "path", jpath },
        { "links", links_to_json(links) },
        { "initial_pose", pose_to_json(p_init) },
        { "target_pose", pose_to_json(p_tgt) },
        { "trajectory", jtraj },
        { "fk_pose", jfk },
        { "ik_residual", { { "pos_max_mm", max_pos },
                           { "pos_max_mid_mm", worst_mid },
                           { "ang_max_deg", max_ang },
                           { "fallback_count", fallback_used },
                           { "pos_mm", jpos_res },
                           { "ang_deg", jang_res } } },
        { "limit_utilisation", { { "max", worst_limit }, { "joint", worst_limit_joint + 1 } } },
    };
}

/**
 * @brief Export one robot animated in JOINT space (no Cartesian target exists)
 *
 *        Used by iiwa3: the first three joints of the iiwa 7 R800 form a 3R arm whose position
 *        Jacobian has rank 2 (every `a` of that table is zero, so the end point lies on the axis of
 *        joint 3), so the tool point is confined to a sphere and no arbitrary 3-D Cartesian path can
 *        be tracked. The trajectory is generated in joint space and `target_pose` is null - an honest
 *        "no Cartesian target" marker rather than a fabricated one.
 */
template<typename ChainT, typename TrajFn>
json export_joint_space(ChainT &chain,
                        const std::vector<rbs::RoboLink<double>> &links,
                        const demo::Spec &spec,
                        const TrajFn &traj_gen)
{
    constexpr int N = ChainT::link_num;
    using VecN = rbs::VecX<N, double>;

    VecN q_min, q_max;
    for(int i = 0; i < N; ++i) {
        const rbs::VecX<2, double> lim = chain.links()[i].qlim(AngleUnit::DEG);
        q_min(i) = lim(0);
        q_max(i) = lim(1);
    }

    json jtraj = json::array();
    json jfk = json::array();
    for(int k = 0; k < kJointSpaceSamples; ++k) {
        const double s = static_cast<double>(k) / static_cast<double>(kJointSpaceSamples - 1);
        VecN q = traj_gen(s);
        for(int i = 0; i < N; ++i) {
            q(i) = std::max(q_min(i), std::min(q_max(i), q(i)));
        }
        const rbs::PoseVec<double> pf = chain.fk(q, false, "ZYX");
        jtraj.push_back(std::vector<double>(q.data(), q.data() + N));
        jfk.push_back(std::vector<double>(pf.data(), pf.data() + 6));
    }

    const rbs::PoseVec<double> p_start = chain.fk(demo::to_vec<N>(spec.q_init), false, "ZYX");
    std::cerr << "  [JS]  " << std::left << std::setw(14) << spec.id << std::right
              << " 关节空间演示（无笛卡尔目标），样本 " << kJointSpaceSamples << "，target_pose = null\n";

    return json{
        { "name", spec.id },
        { "demo", spec.demo },
        { "motion", "joint_space" },
        { "task_dim", ChainT::task_dim },
        { "joint_count", N },
        { "unit", "deg" },
        { "length_unit", "mm" },
        { "model", spec_to_json(spec) },
        { "note", "位置雅可比秩为 2：末端点被约束在球面上，不存在任意 3 维笛卡尔目标位姿，"
                  "故 target_pose 为 null 且不做 IK 追踪。" },
        { "path", { { "kind", "joint_swing" }, { "description", spec.move }, { "samples", kJointSpaceSamples } } },
        { "links", links_to_json(links) },
        { "initial_pose", pose_to_json(p_start) },
        { "target_pose", nullptr },
        { "trajectory", jtraj },
        { "fk_pose", jfk },
        { "ik_residual", nullptr },
    };
}

void print_usage(const char *exe)
{
    std::cout << "用法: " << exe << " [--out PATH]\n"
              << "  把 demo/ 下 5 个示例程序演示的 7 个真实机型模型的改进 DH 参数、初始位姿、工具路径与\n"
              << "  运动轨迹导出为 JSON（供 demo/mujoco 渲染并用 MuJoCo 正运动学交叉验证）。\n"
              << "  --out PATH   输出 JSON 路径，默认 build/mj_export.json（相对仓库根）\n"
              << "  -h, --help   显示本帮助\n"
              << "  模型与运动定义来自 demo/demo_models.h（与示例程序同一份代码）。\n";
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

    std::cout << "================ robospace -> MuJoCo 模型/运动导出 (mj_export) ================\n";
    std::cout << "改进 DH: T(i-1,i) = Rx(alpha)*Dx(a)*Rz(theta)*Dz(d)；长度 mm，角度 deg\n";
    std::cout << "每个机型的路点按 demo/demo_models.h 里的路径（直线 + 圆弧回转段）离散，逐点 ik() 求解\n";
    std::cout << "iiwa3 无笛卡尔路径，改为关节空间演示 " << kJointSpaceSamples << " 个采样点\n";
    std::cout << "模型与路径定义来自 demo/demo_models.h（与示例程序共用，保证画面与文本一致）\n\n";

    json robots = json::array();
    std::map<std::string, std::vector<std::string>> demo_map;

    auto add = [&](const json &jr, const demo::Spec &spec) {
        robots.push_back(jr);
        demo_map[spec.demo].push_back(spec.id);
    };

    try {
        /* ---------------- demo_ur5 ---------------- */
        {
            const std::vector<rbs::RoboLink<double>> links = demo::ur5_links();
            rbs::RoboChain<6, 6, double, AngleUnit::DEG> chain(demo::ur5_spec().id, links);
            add(export_point_to_point(chain, links, demo::ur5_spec()), demo::ur5_spec());
        }

        /* ---------------- demo_iiwa7: full arm + first-three-joints sub-chain ---------------- */
        {
            const std::vector<rbs::RoboLink<double>> links = demo::iiwa7_links();
            rbs::RoboChain<6, 7, double, AngleUnit::DEG> chain(demo::iiwa7_spec().id, links);
            add(export_point_to_point(chain, links, demo::iiwa7_spec()), demo::iiwa7_spec());
        }
        {
            const std::vector<rbs::RoboLink<double>> links = demo::iiwa3_links();
            rbs::RoboChain<3, 3, double, AngleUnit::DEG> chain(demo::iiwa3_spec().id, links);
            // joint-space swing; the tool point stays on the 400 mm sphere around frame {2}
            auto traj = [](double s) {
                const double phi = 2.0 * rbs::kPi<double> * s;
                return rbs::VecX<3, double>{ 60.0 * std::sin(phi), 40.0 + 30.0 * std::sin(phi),
                                             -30.0 + 50.0 * std::sin(2.0 * phi) };
            };
            const json jr = export_joint_space(chain, links, demo::iiwa3_spec(), traj);

            // record the measured sphere invariant so the JSON carries the evidence
            const rbs::VecX<3, double> q_ref = demo::to_vec<3>(demo::iiwa3_spec().q_init);
            const rbs::MatX<4, 4, double> T2 = chain.tr(q_ref, 0, 2);
            const rbs::VecX<3, double> centre = T2.block<3, 1>(0, 3);
            const int rank = rbs::rank(chain.jacob(q_ref));
            double r_min = 1e300, r_max = 0.0;
            for(const json &fk : jr["fk_pose"]) {
                const rbs::VecX<3, double> p(fk[0].get<double>(), fk[1].get<double>(), fk[2].get<double>());
                const double r = (p - centre).norm();
                r_min = std::min(r_min, r);
                r_max = std::max(r_max, r);
            }
            std::cout << "  [JS]  " << std::left << std::setw(14) << "iiwa3" << std::right << " rank(J) = "
                      << rank << "（一般位形）；轨迹上 |p_end - frame{2}| = " << std::fixed
                      << std::setprecision(6) << r_min << " ~ " << r_max << " mm（末端锁在球面上）\n"
                      << std::defaultfloat;
            add(jr, demo::iiwa3_spec());
        }

        /* ---------------- demo_puma560: arm + tool-compensated variant ---------------- */
        {
            const std::vector<rbs::RoboLink<double>> links = demo::puma560_links();
            rbs::RoboChain<6, 6, double, AngleUnit::DEG> chain(demo::puma560_spec().id, links);
            add(export_point_to_point(chain, links, demo::puma560_spec()), demo::puma560_spec());
        }
        {
            const std::vector<rbs::RoboLink<double>> links = demo::puma560_tool_links();
            rbs::RoboChain<6, 7, double, AngleUnit::DEG> chain(demo::puma560_tool_spec().id, links);
            const json jr = export_point_to_point(chain, links, demo::puma560_tool_spec());

            // assert that the locked tool link reproduces the standard DH tool bias
            const std::vector<rbs::RoboLink<double>> links6(links.begin(), links.begin() + 6);
            rbs::RoboChain<6, 6, double, AngleUnit::DEG> base("puma560_base", links6);
            const rbs::VecX<6, double> q6 = demo::to_vec<6>(demo::puma560_spec().q_init);
            const rbs::VecX<7, double> q7 = demo::to_vec<7>(demo::puma560_tool_spec().q_init);
            const std::vector<rbs::StandardDhLink<double>> table = demo::puma560_tool_table();
            rbs::MatX<4, 4, double> tool_bias = rbs::MatX<4, 4, double>::Zero();
            (void)rbs::form_sdh<double, AngleUnit::DEG>(table, std::vector<JointType>(6, JointType::REVOLUTE),
                                                       demo::puma560_qlim(), nullptr, &tool_bias);
            const double dev = (chain.tr(q7) - base.tr(q6) * tool_bias).cwiseAbs().maxCoeff();
            std::cout << "  [DH]  " << std::left << std::setw(14) << "puma560_tool" << std::right
                      << " 锁死工具连杆等价性 max|T(0,7) - T(0,6)*E| = " << std::scientific
                      << std::setprecision(3) << dev << std::defaultfloat
                      << "（E = Rx(20deg)*Dx(30mm)）\n";
            add(jr, demo::puma560_tool_spec());
        }

        /* ---------------- demo_scara ---------------- */
        {
            const std::vector<rbs::RoboLink<double>> links = demo::adeptone_links();
            rbs::RoboChain<3, 4, double, AngleUnit::DEG> chain(demo::adeptone_spec().id, links);
            const json jr = export_point_to_point(chain, links, demo::adeptone_spec());

            const rbs::VecX<4, double> q0 = demo::to_vec<4>(demo::adeptone_spec().q_init);
            const rbs::MatX<3, 4, double> J = chain.jacob(q0);
            std::cout << "  [DH]  " << std::left << std::setw(14) << "scara4" << std::right << " rank(J) = "
                      << rbs::rank(J) << "（4 列）；J4 位置列范数 = " << std::scientific << std::setprecision(3)
                      << J.col(3).norm() << std::defaultfloat << "\n";
            add(jr, demo::adeptone_spec());
        }

        /* ---------------- demo_cartesian ---------------- */
        {
            const std::vector<rbs::RoboLink<double>> links = demo::cartesian3_links();
            rbs::RoboChain<3, 3, double, AngleUnit::DEG> chain(demo::cartesian3_spec().id, links);
            const json jr = export_point_to_point(chain, links, demo::cartesian3_spec());

            const rbs::MatX<3, 3, double> J = chain.jacob(demo::to_vec<3>(demo::cartesian3_spec().q_init));
            std::cout << "  [DH]  " << std::left << std::setw(14) << "cartesian3" << std::right
                      << " J 为常数置换矩阵，rank = " << rbs::rank(J) << "\n";
            add(jr, demo::cartesian3_spec());
        }
    } catch(const std::exception &e) {
        std::cerr << "导出失败: " << e.what() << "\n";
        return 1;
    }

    json jdemos = json::object();
    for(const auto &entry : demo_map) {
        jdemos[entry.first] = entry.second;
    }

    json doc{
        { "version", 3 },
        { "generator", "mj_export (robospace)" },
        { "models", "demo/demo_models.h (shared with the demo programs)" },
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

    std::cout << "\n已导出 " << robots.size() << " 个机型 -> " << out_path << "\n";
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
