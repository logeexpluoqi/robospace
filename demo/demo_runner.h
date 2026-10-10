/**
 * @file demo_runner.h
 * @brief Shared presentation helpers and the point-to-point motion runner used by every demo program.
 *
 * Keeping the runner here means all five demos present the same three things in the same way:
 *   1. the INITIAL pose, i.e. fk(q_init);
 *   2. the DESIRED pose of the transfer;
 *   3. the MOTION PROCESS - a straight-line Cartesian move discretised into waypoints, each solved by
 *      ik(), with the per-waypoint residual traced so the convergence is visible rather than claimed.
 */

#ifndef _DEMO_RUNNER_H_
#define _DEMO_RUNNER_H_

#include <algorithm>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "demo_models.h"

namespace demo {

    /* ===================================================================== printing ============= */

    inline void rule(const char *title)
    {
        std::cout << "\n[" << title << "]\n";
    }

    inline void print_link_table(const std::vector<rbs::RoboLink<double>> &links)
    {
        std::cout << std::setw(4) << "i" << std::setw(6) << "name" << std::setw(12) << "alpha(deg)"
                  << std::setw(11) << "a(mm)" << std::setw(11) << "d(mm)" << std::setw(12) << "theta(deg)"
                  << std::setw(10) << "offset" << std::setw(20) << "qlim" << std::setw(12) << "type" << "\n";
        for(std::size_t i = 0; i < links.size(); ++i) {
            const rbs::RoboLink<double> &l = links[i];
            const rbs::VecX<2, double> lim = l.qlim(AngleUnit::DEG);
            std::cout << std::setw(4) << (i + 1) << std::setw(6) << l.name() << std::setw(12) << std::fixed
                      << std::setprecision(2) << l.alpha(AngleUnit::DEG) << std::setw(11) << l.a()
                      << std::setw(11) << l.d() << std::setw(12) << l.theta(AngleUnit::DEG) << std::setw(10)
                      << l.offset(AngleUnit::DEG) << std::setw(10) << lim(0) << std::setw(10) << lim(1)
                      << std::setw(12)
                      << (l.jtype() == JointType::REVOLUTE ? "REVOLUTE" : "PRISMATIC") << "\n";
        }
    }

    template<typename V>
    void print_vec(const char *label, const V &v, const int width = 11)
    {
        std::cout << label;
        for(int i = 0; i < static_cast<int>(v.size()); ++i) {
            std::cout << std::setw(width) << std::fixed << std::setprecision(3) << v(i);
        }
        std::cout << "\n";
    }

    inline void print_pose(const char *label, const rbs::PoseVec<double> &p)
    {
        std::cout << label << " 位置 " << std::setw(10) << std::fixed << std::setprecision(3) << p(0)
                  << std::setw(10) << p(1) << std::setw(10) << p(2) << " mm  |  姿态 " << std::setw(9) << p(3)
                  << std::setw(9) << p(4) << std::setw(9) << p(5) << " deg\n";
    }

    /// @brief Print the provenance block of a model so a reader can trace every number
    inline void print_provenance(const Spec &s, const std::size_t link_num, const int task_dim)
    {
        std::cout << "  机型            : " << s.model << "\n";
        std::cout << "  关节数 / 任务维数: " << link_num << " / " << task_dim << "\n";
        std::cout << "  DH 约定         : " << s.convention << "\n";
        std::cout << "  参数来源        : " << s.source << "\n";
        std::cout << "  外部核验        : " << s.check << "\n";
    }

    /* ===================================================================== the runner ============ */

    /// @brief Outcome of tracking a Cartesian tool path
    template<int N>
    struct MotionStats {
        int samples = 0;             ///< number of path samples (>= 2)
        int legs = 0;                ///< number of path legs
        int failed = 0;              ///< samples whose ik() did not converge
        double path_length_mm = 0.0; ///< length of the Cartesian path the TCP has to follow
        double excursion_mm = 0.0;   ///< size of the bounding box of the path (mm)
        double worst_pos_mm = 0.0;   ///< worst position residual over the converged samples
        double worst_ang_deg = 0.0;  ///< worst orientation residual (0 for a position task)
        double worst_limit = 0.0;    ///< largest joint-limit utilisation over the motion (1 = at a limit)
        int worst_limit_joint = -1;  ///< which joint was closest to its limit (0 based)
        rbs::VecX<N, double> q_final = rbs::VecX<N, double>::Zero();
        rbs::PoseVec<double> pose_final = rbs::PoseVec<double>::Zero();
    };

    /**
     * @brief Track a Cartesian tool path: initial pose -> every waypoint of the path -> final pose
     *
     * The path itself is plain data (demo::Path); the MOTION is produced here entirely by the
     * library: every waypoint is solved with ik(), warm-started from the previous solution
     * (continuation), and the trace prints the joint values plus the position / orientation residual,
     * so the tracking is observable rather than claimed. The summary also reports how much of each
     * joint's range the path actually used - the evidence that the path is large but still feasible.
     *
     * @param chain        the robot
     * @param spec         the model spec (holds the path and the printed description)
     * @param q_init       INITIAL joint configuration (sample 0 of the path)
     * @param trace_every  print one trace line every N samples (1 = all)
     * @param tol          ik() convergence tolerance
     */
    template<typename ChainT>
    MotionStats<ChainT::link_num> run_point_to_point(ChainT &chain,
                                                     const Spec &spec,
                                                     const rbs::VecX<ChainT::link_num, double> &q_init,
                                                     const int trace_every = 10,
                                                     const double tol = 1e-9)
    {
        constexpr int N = ChainT::link_num;
        constexpr int D = ChainT::task_dim;
        using VecN = rbs::VecX<N, double>;

        MotionStats<N> st;
        st.legs = static_cast<int>(spec.path.size());

        const rbs::PoseVec<double> p_init = chain.fk(q_init, false, "ZYX");

        std::cout << "  运动描述        : " << spec.move << "\n";
        print_pose("  初始位姿        :", p_init);
        print_vec("  初始关节角 q_init:", q_init);

        if(spec.motion != "point_to_point" || spec.path.empty()) {
            std::cout << "  本机型没有笛卡尔路径（" << spec.motion << "），见下方专门章节\n";
            st.q_final = q_init;
            st.pose_final = p_init;
            return st;
        }

        // ---- the path is library data; the samples below are what ik() has to track ----------------
        const PathSamples<D> path = waypoints(chain, q_init, spec.path);
        const std::vector<rbs::VecX<D, double>> &pts = path.poses;
        st.samples = static_cast<int>(pts.size());

        const rbs::VecX<D, double> pt_tgt = pts.back();
        rbs::PoseVec<double> pose_tgt = rbs::PoseVec<double>::Zero();
        pose_tgt.template head<3>() = pt_tgt.template head<3>();
        if constexpr(D == 6) {
            pose_tgt.template tail<3>() = pt_tgt.template tail<3>();
        }

        int arc = 0;
        for(const PathPoint &pp : spec.path) {
            if(pp.kind == LegKind::ARC) {
                ++arc;
            }
        }

        path_metrics(pts, st.path_length_mm, st.excursion_mm);
        std::cout << "  路径            : " << spec.path.size() << " 段（其中圆弧回转段 " << arc << " 段），共 "
                  << st.samples << " 个路点\n";
        std::cout << "  TCP 路径长度    : " << std::fixed << std::setprecision(1) << st.path_length_mm
                  << " mm，包围盒对角 " << st.excursion_mm << " mm\n";
        print_pose("  路径终点位姿    :", pose_tgt);

        std::cout << "\n  运动过程（逐路点 ik()，热启动；每 " << trace_every << " 点打印一行）：\n";

        VecN q = q_init;
        int last_leg = 0;
        LegKind last_kind = LegKind::LINE;
        for(int k = 0; k < st.samples; ++k) {
            const rbs::VecX<D, double> &pt = pts[static_cast<std::size_t>(k)];
            const int leg = path.leg[static_cast<std::size_t>(k)];
            if(leg != last_leg) {
                last_leg = leg;
                const LegKind kind = spec.path[static_cast<std::size_t>(leg) - 1].kind;
                // the arc legs are many small segments: only announce a CHANGE of motion kind
                if(kind != last_kind || leg == 1) {
                    std::cout << "    -- " << (kind == LegKind::ARC ? "进入圆弧回转段" : "进入直线段")
                              << "（第 " << leg << " 段起） --\n";
                    last_kind = kind;
                }
            }
            VecN qi;
            bool ok = true;
            try {
                qi = chain.ik(pt, q, tol, 4000, "ZYX");
            } catch(const std::exception &) {
                ok = false;
                ++st.failed;
            }
            if(!ok) {
                // say WHY it stopped: which joint is already closest to its limit at the last good
                // configuration (the usual reason a Cartesian target becomes unreachable)
                int j = -1;
                const double u = limit_utilisation(chain, q, j);
                std::cout << "      （未收敛：上一个解的 J" << (j + 1) << " 已用掉 "
                          << std::fixed << std::setprecision(0) << (100.0 * u) << " % 的行程）\n";
                (void)u;
            }
            if(ok) {
                q = qi;
            }

            // joint-limit utilisation: 1.0 means the joint sits exactly on one of its limits
            int j = -1;
            const double u = limit_utilisation(chain, q, j);
            if(u > st.worst_limit) {
                st.worst_limit = u;
                st.worst_limit_joint = j;
            }

            const rbs::PoseVec<double> pf = chain.fk(q, false, "ZYX");
            const double perr = (pf.template head<3>() - pt.template head<3>()).norm();
            double aerr = 0.0;
            if constexpr(D == 6) {
                const rbs::MatX<3, 3, double> Rt =
                        rbs::eul2rot<double, AngleUnit::DEG>(pt.template tail<3>(), "ZYX");
                const rbs::MatX<3, 3, double> Rc =
                        rbs::eul2rot<double, AngleUnit::DEG>(pf.template tail<3>(), "ZYX");
                aerr = rotation_angle_deg(Rt, Rc);
            }
            if(ok) {
                st.worst_pos_mm = std::max(st.worst_pos_mm, perr);
                st.worst_ang_deg = std::max(st.worst_ang_deg, aerr);
            }

            const bool trace = (trace_every <= 1) || (k % trace_every == 0) || (k == st.samples - 1);
            if(trace) {
                const double s = static_cast<double>(k) / static_cast<double>(st.samples - 1);
                std::cout << "    路点 " << std::setw(3) << k << "/" << std::setw(3) << (st.samples - 1)
                          << "  s=" << std::fixed << std::setprecision(2) << s << "  位置误差 " << std::scientific
                          << std::setprecision(2) << perr << " mm";
                if constexpr(D == 6) {
                    std::cout << "  姿态误差 " << aerr << " deg";
                }
                std::cout << std::defaultfloat << "  " << (ok ? "" : " (未收敛)") << "\n";
            }
        }

        st.q_final = q;
        st.pose_final = chain.fk(q, false, "ZYX");
        return st;
    }

    /// @brief Print the summary of a path tracking run
    template<int N, int D>
    void print_motion_summary(const MotionStats<N> &st)
    {
        std::cout << "\n  运动结果：\n";
        print_vec("    到位关节角 q  :", st.q_final);
        print_pose("    到位位姿      :", st.pose_final);
        std::cout << "    运动范数      : TCP 路径 " << std::fixed << std::setprecision(1) << st.path_length_mm
                  << " mm（包围盒对角 " << st.excursion_mm << " mm）\n";
        std::cout << "    最大位置残差  : " << std::scientific << std::setprecision(3) << st.worst_pos_mm
                  << " mm\n";
        if constexpr(D == 6) {
            std::cout << "    最大姿态残差  : " << std::scientific << std::setprecision(3) << st.worst_ang_deg
                      << " deg\n";
        }
        std::cout << std::defaultfloat << "    未收敛路点    : " << st.failed << " / " << st.samples << "\n";
        if(st.worst_limit_joint >= 0) {
            std::cout << "    关节限位占用  : 最大 " << std::fixed << std::setprecision(1)
                      << (100.0 * st.worst_limit) << " %（J" << (st.worst_limit_joint + 1)
                      << "，100 % 即为顶到限位）\n";
        }
    }

} // namespace demo

#endif // _DEMO_RUNNER_H_
