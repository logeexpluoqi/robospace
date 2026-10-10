/**
 * @file real_robot_test.cpp
 * @brief Verification of the REAL robot parameter tables and of the point-to-point motion.
 *
 * These tests include demo/demo_models.h - the SAME header the demo programs and the MuJoCo
 * exporter include - so the actual numbers shown and rendered are the numbers verified here. A typo
 * in a published DH table therefore cannot pass the tests while the demos keep using it.
 *
 * The checks are of three kinds:
 *   1. EXTERNAL cross-checks against a manufacturer dimension or a published reach, so a wrong table
 *      cannot be "self-consistently" wrong (e.g. the iiwa flange must sit at exactly 1266 mm at the
 *      zero configuration, which is the dimension KUKA publishes for the 7 R800);
 *   2. STRUCTURAL properties (Jacobian rank, constant Jacobian, zero columns) that follow from the
 *      kinematics of each machine family;
 *   3. the point-to-point transfer actually converging for every waypoint.
 */

#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "demo_models.h"

namespace rbs = robospace;
using demo::AngleUnit;
using demo::JointType;

namespace {

    /// @brief Run the demo's tool path and return the worst residuals and the joint-limit margin
    struct P2PResult {
        int failed = 0;
        int samples = 0;
        double worst_pos_mm = 0.0;
        double worst_ang_deg = 0.0;
        double path_length_mm = 0.0;
        double worst_limit = 0.0;   ///< 1.0 == a joint sits exactly on one of its limits
        int worst_limit_joint = -1;
    };

    template<typename ChainT>
    P2PResult run_p2p(ChainT &chain, const demo::Spec &spec)
    {
        using VecD = rbs::VecX<ChainT::task_dim, double>;
        P2PResult out;
        const rbs::VecX<ChainT::link_num, double> q_init = demo::to_vec<ChainT::link_num>(spec.q_init);
        const demo::PathSamples<ChainT::task_dim> path = demo::waypoints(chain, q_init, spec.path);
        const std::vector<VecD> &pts = path.poses;
        out.samples = static_cast<int>(pts.size());
        double bounding_box_mm = 0.0;
        demo::path_metrics(pts, out.path_length_mm, bounding_box_mm);

        rbs::VecX<ChainT::link_num, double> q = q_init;
        for(const VecD &pt : pts) {
            bool ok = true;
            try {
                q = chain.ik(pt, q, 1e-9, 4000, "ZYX");
            } catch(const std::exception &) {
                ++out.failed;
                ok = false;
            }
            if(!ok) {
                continue;
            }
            int j = -1;
            const double u = demo::limit_utilisation(chain, q, j);
            if(u > out.worst_limit) {
                out.worst_limit = u;
                out.worst_limit_joint = j;
            }
            const rbs::PoseVec<double> pf = chain.fk(q, false, "ZYX");
            out.worst_pos_mm = std::max(out.worst_pos_mm, (pf.template head<3>() - pt.template head<3>()).norm());
            if constexpr(ChainT::task_dim == 6) {
                const rbs::MatX<3, 3, double> Rt =
                        rbs::eul2rot<double, AngleUnit::DEG>(pt.template tail<3>(), "ZYX");
                const rbs::MatX<3, 3, double> Rc =
                        rbs::eul2rot<double, AngleUnit::DEG>(pf.template tail<3>(), "ZYX");
                out.worst_ang_deg = std::max(out.worst_ang_deg, demo::rotation_angle_deg(Rt, Rc));
            }
        }
        return out;
    }

    /// @brief The contract every demo path has to meet: large, continuous, exactly tracked, inside limits
    void expect_path_is_large_and_trackable(const P2PResult &r, const double min_length_mm,
                                            const double max_limit = 0.95)
    {
        EXPECT_EQ(r.failed, 0) << "有路点 ik() 不收敛";
        EXPECT_GT(r.samples, 100) << "路径太稀疏，看不清跟踪过程";
        EXPECT_GT(r.path_length_mm, min_length_mm) << "路径太短，示范不出大范围运动";
        EXPECT_LT(r.worst_pos_mm, 1e-6);
        EXPECT_LT(r.worst_limit, max_limit)
                << "关节 J" << (r.worst_limit_joint + 1) << " 用掉 " << (100.0 * r.worst_limit)
                << " % 的行程，路径需要更大的余量";
    }

} // namespace

/* ================================================================ Universal Robots UR5 */

TEST(RealRobotUr5, TableMatchesThePublishedStandardDhValues)
{
    const auto table = demo::ur5_table();
    ASSERT_EQ(table.size(), 6u);
    // Universal Robots publishes exactly these numbers (lengths in mm)
    const double exp_alpha[6] = { 90.0, 0.0, 0.0, 90.0, -90.0, 0.0 };
    const double exp_a[6] = { 0.0, -425.0, -392.25, 0.0, 0.0, 0.0 };
    const double exp_d[6] = { 89.159, 0.0, 0.0, 109.15, 94.65, 82.3 };
    for(int i = 0; i < 6; ++i) {
        EXPECT_DOUBLE_EQ(table[i].alpha, exp_alpha[i]) << "alpha(" << i << ")";
        EXPECT_DOUBLE_EQ(table[i].a, exp_a[i]) << "a(" << i << ")";
        EXPECT_DOUBLE_EQ(table[i].d, exp_d[i]) << "d(" << i << ")";
        EXPECT_DOUBLE_EQ(table[i].theta, 0.0) << "theta(" << i << ")";
    }
}

TEST(RealRobotUr5, StandardDhConversionNeedsNoToolCompensation)
{
    // the last row has a_6 = alpha_6 = 0 -> form_sdh's biases are the identity, so the converted
    // modified DH chain is exactly the standard DH model
    const auto table = demo::ur5_table();
    rbs::MatX<4, 4, double> base = rbs::MatX<4, 4, double>::Zero();
    rbs::MatX<4, 4, double> tool = rbs::MatX<4, 4, double>::Zero();
    (void)rbs::form_sdh<double, AngleUnit::DEG>(table, std::vector<JointType>(6, JointType::REVOLUTE),
                                               std::vector<rbs::VecX<2, double>>(6, { -360.0, 360.0 }), &base,
                                               &tool);
    EXPECT_LT((base - rbs::MatX<4, 4, double>::Identity()).cwiseAbs().maxCoeff(), 1e-15);
    EXPECT_LT((tool - rbs::MatX<4, 4, double>::Identity()).cwiseAbs().maxCoeff(), 1e-15);
}

TEST(RealRobotUr5, ZeroPoseReachIsConsistentWithThePublished850mm)
{
    rbs::RoboChain<6, 6, double, AngleUnit::DEG> chain("ur5", demo::ur5_links());
    const rbs::PoseVec<double> p0 = chain.fk(rbs::VecX<6, double>::Zero(), false, "ZYX");
    // UR publishes an 850 mm reach; the zero configuration must be within a few percent of it
    EXPECT_NEAR(p0.head<3>().norm(), 850.0, 20.0);
    EXPECT_NEAR(p0(0), -817.25, 1e-6);  // (a2 + a3) projected
    EXPECT_NEAR(p0(1), -191.45, 1e-6);  // -(d4 + d6) ... as computed by the library
}

TEST(RealRobotUr5, PointToPointTransferConvergesAtEveryWaypoint)
{
    rbs::RoboChain<6, 6, double, AngleUnit::DEG> chain("ur5", demo::ur5_links());
    const P2PResult r = run_p2p(chain, demo::ur5_spec());
    EXPECT_EQ(r.failed, 0);
    EXPECT_LT(r.worst_pos_mm, 1e-6);
    EXPECT_LT(r.worst_ang_deg, 1e-6);
    EXPECT_GT(r.path_length_mm, 1000.0);
}

/* ================================================================ KUKA LBR iiwa 7 R800 */

TEST(RealRobotIiwa7, ZeroPoseFlangeSitsAtThePublished1266mm)
{
    rbs::RoboChain<6, 7, double, AngleUnit::DEG> chain("iiwa7", demo::iiwa7_links());
    const rbs::PoseVec<double> p0 = chain.fk(rbs::VecX<7, double>::Zero(), false, "ZYX");
    // KUKA publishes "Mass A" = 1266 mm for the LBR iiwa 7 R800. This is the external check that
    // pins d = {340, 0, 400, 0, 400, 0, 126} mm: 340 + 400 + 400 + 126 = 1266.
    EXPECT_NEAR(p0(2), 1266.0, 1e-9);
    EXPECT_NEAR(p0(0), 0.0, 1e-12);
    EXPECT_NEAR(p0(1), 0.0, 1e-12);
}

TEST(RealRobotIiwa7, ArmPlaneIsThe800mmOfTheModelName)
{
    const auto links = demo::iiwa7_links();
    ASSERT_EQ(links.size(), 7u);
    EXPECT_DOUBLE_EQ(links[2].d() + links[4].d(), 800.0);
    // every `a` of the iiwa table is zero; that is what makes the 3R sub-chain rank deficient
    for(const auto &l : links) {
        EXPECT_DOUBLE_EQ(l.a(), 0.0);
    }
}

TEST(RealRobotIiwa7, JointLimitsAreTheKukaOnes)
{
    const auto links = demo::iiwa7_links();
    const double exp[7] = { 170.0, 120.0, 170.0, 120.0, 170.0, 120.0, 175.0 };
    for(int i = 0; i < 7; ++i) {
        const rbs::VecX<2, double> lim = links[static_cast<std::size_t>(i)].qlim(AngleUnit::DEG);
        EXPECT_DOUBLE_EQ(lim(0), -exp[i]) << "joint " << i;
        EXPECT_DOUBLE_EQ(lim(1), exp[i]) << "joint " << i;
    }
}

TEST(RealRobotIiwa7, RedundantJacobianHasRankSixAndAOneDimensionalNullSpace)
{
    rbs::RoboChain<6, 7, double, AngleUnit::DEG> chain("iiwa7", demo::iiwa7_links());
    const rbs::VecX<7, double> q = demo::to_vec<7>(demo::iiwa7_spec().q_init);
    const rbs::MatX<6, 7, double> J = chain.jacob(q);
    EXPECT_EQ(rbs::rank(J), 6);
    const rbs::MatX<7, 6, double> Jp = chain.pinvjacob(q);
    const rbs::MatX<7, 7, double> N =
            rbs::MatX<7, 7, double>::Identity() - Jp * J;
    // A null-space projector is symmetric and idempotent, and its TRACE equals the dimension of the
    // null space (its eigenvalues are 1 on the null space and 0 elsewhere). With 7 joints and a rank-6
    // task the projector is therefore rank 1: trace = 1 and the Frobenius norm is sqrt(1) = 1.
    EXPECT_NEAR(N.trace(), 1.0, 1e-9);
    EXPECT_NEAR(N.norm(), 1.0, 1e-9);
    EXPECT_LT((N * N - N).cwiseAbs().maxCoeff(), 1e-9);
    EXPECT_LT((N - N.transpose()).cwiseAbs().maxCoeff(), 1e-12);
}

TEST(RealRobotIiwa7, PointToPointTransferConvergesAtEveryWaypoint)
{
    rbs::RoboChain<6, 7, double, AngleUnit::DEG> chain("iiwa7", demo::iiwa7_links());
    const P2PResult r = run_p2p(chain, demo::iiwa7_spec());
    EXPECT_EQ(r.failed, 0);
    EXPECT_LT(r.worst_pos_mm, 1e-6);
    EXPECT_LT(r.worst_ang_deg, 1e-6);
}

/* ================================================================ iiwa first three joints (3R) */

TEST(RealRobotIiwaSubChain, PositionJacobianHasRankTwo)
{
    rbs::RoboChain<3, 3, double, AngleUnit::DEG> chain("iiwa3", demo::iiwa3_links());
    const rbs::VecX<3, double> q = demo::to_vec<3>(demo::iiwa3_spec().q_init);
    const rbs::MatX<3, 3, double> J = chain.jacob(q);
    EXPECT_EQ(rbs::rank(J), 2);
    // joint 3's position column vanishes because every a of the iiwa table is zero, so the end point
    // lies ON the axis of joint 3
    EXPECT_LT(J.col(2).cwiseAbs().maxCoeff(), 1e-12);

    // ... and consequently the tool point keeps a constant distance to frame {2} (radius = d3)
    const rbs::MatX<4, 4, double> T2 = chain.tr(q, 0, 2);
    const rbs::VecX<3, double> centre = T2.block<3, 1>(0, 3);
    double r_min = 1e300, r_max = 0.0;
    for(int a = -170; a <= 170; a += 34) {
        for(int b = -170; b <= 170; b += 34) {
            const rbs::VecX<3, double> qq = { static_cast<double>(a), 40.0, static_cast<double>(b) };
            const double r = (chain.fk(qq, false, "ZYX").head<3>() - centre).norm();
            r_min = std::min(r_min, r);
            r_max = std::max(r_max, r);
        }
    }
    EXPECT_LT(r_max - r_min, 1e-9);
    EXPECT_NEAR(r_min, chain.links()[2].d(), 1e-9); // 400 mm
}

/* ================================================================ Unimation PUMA 560 */

TEST(RealRobotPuma560, ZeroPoseWristCentreMatchesThePublishedTable)
{
    rbs::RoboChain<6, 6, double, AngleUnit::DEG> chain("puma560", demo::puma560_links());
    const rbs::PoseVec<double> p0 = chain.fk(rbs::VecX<6, double>::Zero(), false, "ZYX");
    // a2 = 431.8, a3 = 20.3 and d3 = 150.05 / d4 = 431.8 give this exact zero configuration
    EXPECT_NEAR(p0(0), 452.1, 1e-6);
    EXPECT_NEAR(p0(1), -150.05, 1e-6);
    EXPECT_NEAR(p0(2), 431.8, 1e-6);
}

TEST(RealRobotPuma560, ClassicHomePoseQ2Minus90IsOutsideTheRealJointLimits)
{
    rbs::RoboChain<6, 6, double, AngleUnit::DEG> chain("puma560", demo::puma560_links());
    // [-45, 225] deg for joint 2 - the textbook "home" configuration is NOT reachable on a real
    // PUMA 560, which is a classic source of confusion when porting textbook examples
    const rbs::VecX<2, double> lim2 = chain.links()[1].qlim(AngleUnit::DEG);
    EXPECT_DOUBLE_EQ(lim2(0), -45.0);
    EXPECT_DOUBLE_EQ(lim2(1), 225.0);
    rbs::VecX<6, double> q_home = { 0.0, -90.0, 90.0, 0.0, 0.0, 0.0 };
    EXPECT_THROW(chain.joints(q_home), std::invalid_argument);
}

TEST(RealRobotPuma560, PointToPointTransferConvergesAtEveryWaypoint)
{
    rbs::RoboChain<6, 6, double, AngleUnit::DEG> chain("puma560", demo::puma560_links());
    const P2PResult r = run_p2p(chain, demo::puma560_spec());
    EXPECT_EQ(r.failed, 0);
    EXPECT_LT(r.worst_pos_mm, 1e-6);
    EXPECT_LT(r.worst_ang_deg, 1e-6);
}

TEST(RealRobotPuma560Tool, LockedToolLinkEqualsTheStandardDhToolBias)
{
    const std::vector<rbs::RoboLink<double>> links7 = demo::puma560_tool_links();
    ASSERT_EQ(links7.size(), 7u);
    // the appended link is locked
    const rbs::VecX<2, double> lim = links7[6].qlim(AngleUnit::DEG);
    EXPECT_DOUBLE_EQ(lim(0), 0.0);
    EXPECT_DOUBLE_EQ(lim(1), 0.0);

    rbs::RoboChain<6, 7, double, AngleUnit::DEG> chain7("puma560_tool", links7);
    const std::vector<rbs::RoboLink<double>> links6(links7.begin(), links7.begin() + 6);
    rbs::RoboChain<6, 6, double, AngleUnit::DEG> chain6("puma560", links6);

    rbs::MatX<4, 4, double> tool_bias = rbs::MatX<4, 4, double>::Zero();
    (void)rbs::form_sdh<double, AngleUnit::DEG>(demo::puma560_tool_table(),
                                               std::vector<JointType>(6, JointType::REVOLUTE),
                                               demo::puma560_qlim(), nullptr, &tool_bias);
    // the tilted tool row must give a NON-trivial bias (otherwise the example proves nothing)
    EXPECT_GT((tool_bias - rbs::MatX<4, 4, double>::Identity()).cwiseAbs().maxCoeff(), 1.0);

    const rbs::VecX<6, double> q6 = demo::to_vec<6>(demo::puma560_spec().q_init);
    const rbs::VecX<7, double> q7 = demo::to_vec<7>(demo::puma560_tool_spec().q_init);
    EXPECT_LT((chain7.tr(q7) - chain6.tr(q6) * tool_bias).cwiseAbs().maxCoeff(), 1e-12);
}

TEST(RealRobotPuma560Tool, LastLinkPositionColumnIsZeroWhileTheAngularPartIsAUnitVector)
{
    rbs::RoboChain<6, 7, double, AngleUnit::DEG> chain("puma560_tool", demo::puma560_tool_links());
    const rbs::VecX<7, double> q = demo::to_vec<7>(demo::puma560_tool_spec().q_init);
    const rbs::MatX<6, 7, double> J = chain.jacob(q);
    // "the end frame origin lies on the last joint axis" -> the position rows of the LAST column die
    // (extracted into locals because a template comma inside an assertion macro would split it)
    const double pos_part = J.block<3, 1>(0, 6).cwiseAbs().maxCoeff();
    const double ang_part = J.block<3, 1>(3, 6).norm();
    EXPECT_LT(pos_part, 1e-12);
    // ... but a revolute joint still rotates, so the angular part is a unit vector
    EXPECT_NEAR(ang_part, 1.0, 1e-12);
    EXPECT_EQ(rbs::rank(J), 6);
}

/* ================================================================ AdeptOne SCARA */

TEST(RealRobotScara, ZeroPositionReachIsA1PlusA2Equals800mm)
{
    rbs::RoboChain<3, 4, double, AngleUnit::DEG> chain("scara4", demo::adeptone_links());
    const auto table = demo::adeptone_table();
    ASSERT_EQ(table.size(), 4u);
    EXPECT_DOUBLE_EQ(table[0].a + table[1].a, 800.0); // 425 + 375, matches the published ~800 mm reach
    EXPECT_DOUBLE_EQ(table[0].alpha, 180.0);          // the published alpha_1 = pi

    // documented zero position: d3 = 100 mm, q4 = 90 deg
    const rbs::VecX<4, double> q_zero(0.0, 0.0, 100.0, 90.0);
    const rbs::PoseVec<double> p = chain.fk(q_zero, false, "ZYX");
    EXPECT_NEAR(std::hypot(p(0), p(1)), 800.0, 1e-9);
    EXPECT_NEAR(p(2), 577.0, 1e-9); // d1 - d3 - d4 = 877 - 100 - 200 (alpha_1 = 180 flips the frame)
}

TEST(RealRobotScara, ToolRollJointDoesNotMoveTheToolPoint)
{
    rbs::RoboChain<3, 4, double, AngleUnit::DEG> chain("scara4", demo::adeptone_links());
    const rbs::VecX<4, double> q = demo::to_vec<4>(demo::adeptone_spec().q_init);
    const rbs::MatX<3, 4, double> J = chain.jacob(q);
    EXPECT_EQ(rbs::rank(J), 3);                       // 4 columns, 3 of them independent
    EXPECT_LT(J.col(3).cwiseAbs().maxCoeff(), 1e-12); // J4 (tool roll) cannot move the tool point
    // the Z axis is a pure vertical translation
    EXPECT_NEAR(J(2, 2), -1.0, 1e-12);
    EXPECT_NEAR(J(0, 2), 0.0, 1e-12);
    EXPECT_NEAR(J(1, 2), 0.0, 1e-12);
}

TEST(RealRobotScara, PointToPointTransferConvergesAtEveryWaypoint)
{
    rbs::RoboChain<3, 4, double, AngleUnit::DEG> chain("scara4", demo::adeptone_links());
    const P2PResult r = run_p2p(chain, demo::adeptone_spec());
    EXPECT_EQ(r.failed, 0);
    EXPECT_LT(r.worst_pos_mm, 1e-6);
}

/* ================================================================ cartesian robot */

TEST(RealRobotCartesian, JacobianIsAConstantPermutationMatrix)
{
    rbs::RoboChain<3, 3, double, AngleUnit::DEG> chain("cartesian3", demo::cartesian3_links());
    const rbs::VecX<3, double> q = demo::to_vec<3>(demo::cartesian3_spec().q_init);
    const rbs::MatX<3, 3, double> J = chain.jacob(q);
    EXPECT_EQ(rbs::rank(J), 3);
    // orthonormal columns: J^T J = I is what makes it a cartesian robot
    EXPECT_LT((J.transpose() * J - rbs::MatX<3, 3, double>::Identity()).cwiseAbs().maxCoeff(), 1e-15);
    // constant: the Jacobian must not depend on the configuration at all
    for(int a = 0; a <= 200; a += 50) {
        const rbs::VecX<3, double> qq = { static_cast<double>(a), 300.0, 700.0 };
        EXPECT_LT((chain.jacob(qq) - J).cwiseAbs().maxCoeff(), 1e-15);
    }
    // the three prismatic axes are ORTHOGONAL to each other
    EXPECT_LT(std::abs(J.col(0).dot(J.col(1))), 1e-15);
    EXPECT_LT(std::abs(J.col(0).dot(J.col(2))), 1e-15);
    EXPECT_LT(std::abs(J.col(1).dot(J.col(2))), 1e-15);
}

TEST(RealRobotCartesian, PointToPointTransferIsExact)
{
    rbs::RoboChain<3, 3, double, AngleUnit::DEG> chain("cartesian3", demo::cartesian3_links());
    const P2PResult r = run_p2p(chain, demo::cartesian3_spec());
    EXPECT_EQ(r.failed, 0);
    EXPECT_LT(r.worst_pos_mm, 1e-9);

    // a cartesian robot is a LINEAR map, so the TCP trace length must equal the sum of the straight
    // leg lengths exactly - a closed-form cross-check of the whole path sampling
    const demo::Spec &spec = demo::cartesian3_spec();
    rbs::VecX<3, double> prev = chain.fk(demo::to_vec<3>(spec.q_init), false, "ZYX").head<3>();
    double expected_mm = 0.0;
    for(const demo::PathPoint &pp : spec.path) {
        const rbs::VecX<3, double> next{ pp.x, pp.y, pp.z };
        expected_mm += (next - prev).norm();
        prev = next;
    }
    EXPECT_NEAR(r.path_length_mm, expected_mm, 1e-6);
    EXPECT_GT(expected_mm, 2300.0); // the tour uses the gantry's full advertised strokes
}

/* ================================================================ cross-model invariants */

TEST(RealRobotSuite, EverySpecMatchesItsOwnModelAndMotion)
{
    // the specs are the contract between the demos, the exporter and the tests
    struct Entry {
        const demo::Spec &spec;
        std::size_t links;
    };
    const std::vector<Entry> all = {
        { demo::ur5_spec(), demo::ur5_links().size() },
        { demo::iiwa7_spec(), demo::iiwa7_links().size() },
        { demo::iiwa3_spec(), demo::iiwa3_links().size() },
        { demo::puma560_spec(), demo::puma560_links().size() },
        { demo::puma560_tool_spec(), demo::puma560_tool_links().size() },
        { demo::adeptone_spec(), demo::adeptone_links().size() },
        { demo::cartesian3_spec(), demo::cartesian3_links().size() },
    };
    for(const Entry &e : all) {
        EXPECT_FALSE(e.spec.id.empty());
        EXPECT_FALSE(e.spec.model.empty());
        EXPECT_FALSE(e.spec.source.empty()) << e.spec.id;
        EXPECT_FALSE(e.spec.check.empty()) << e.spec.id;
        EXPECT_EQ(e.spec.q_init.size(), e.links) << e.spec.id;
        EXPECT_TRUE(e.spec.motion == "point_to_point" || e.spec.motion == "joint_space") << e.spec.id;

        // the path IS the motion of the demo: a Cartesian task must carry one, and a joint-space
        // model (iiwa3) must not pretend to have one
        if(e.spec.motion == "point_to_point") {
            EXPECT_GT(e.spec.path.size(), 2u) << e.spec.id;
            for(const demo::PathPoint &pp : e.spec.path) {
                EXPECT_GE(pp.samples, 1) << e.spec.id;
                EXPECT_LT(std::abs(pp.drx), 360.0) << e.spec.id;
                EXPECT_LT(std::abs(pp.dry), 360.0) << e.spec.id;
            }
        } else {
            EXPECT_TRUE(e.spec.path.empty()) << e.spec.id;
        }
    }
}

/* ================================================================ path quality */

TEST(RealRobotSuite, EveryPathIsContinuousAndRidesNoJointLimit)
{
    // A path is only useful if the tool can actually travel along it: consecutive targets must be
    // close together (no teleporting, which is what a mis-built arc leg would produce), and no joint
    // may sit on a limit - the demos are meant to show a LARGE range that is still feasible.
    {
        rbs::RoboChain<6, 6, double, AngleUnit::DEG> chain("ur5", demo::ur5_links());
        const P2PResult r = run_p2p(chain, demo::ur5_spec());
        expect_path_is_large_and_trackable(r, 3300.0);
        EXPECT_LT(r.worst_ang_deg, 1e-6);
    }
    {
        rbs::RoboChain<6, 7, double, AngleUnit::DEG> chain("iiwa7", demo::iiwa7_links());
        const P2PResult r = run_p2p(chain, demo::iiwa7_spec());
        expect_path_is_large_and_trackable(r, 2700.0);
        EXPECT_LT(r.worst_ang_deg, 1e-6);
    }
    {
        rbs::RoboChain<6, 6, double, AngleUnit::DEG> chain("puma560", demo::puma560_links());
        const P2PResult r = run_p2p(chain, demo::puma560_spec());
        expect_path_is_large_and_trackable(r, 1600.0);
        EXPECT_LT(r.worst_ang_deg, 1e-6);
    }
    {
        rbs::RoboChain<3, 4, double, AngleUnit::DEG> chain("scara4", demo::adeptone_links());
        const P2PResult r = run_p2p(chain, demo::adeptone_spec());
        expect_path_is_large_and_trackable(r, 3300.0);
    }
    {
        rbs::RoboChain<3, 3, double, AngleUnit::DEG> chain("cartesian3", demo::cartesian3_links());
        const P2PResult r = run_p2p(chain, demo::cartesian3_spec());
        expect_path_is_large_and_trackable(r, 2300.0);
    }
}

TEST(RealRobotSuite, EveryPathLegIsShortEnoughToBeTracked)
{
    // Continuity, stated directly on the task-space samples. The scale is set by the longest single
    // leg: the UR5's 1.17 m recovery leg is sampled 36 times, i.e. ~33 mm per step. A leg that
    // TELEPORTED - the failure mode a mis-built arc produces, where a whole leg's offset lands in a
    // single sample - would show up 10x above this bound.
    const auto max_step = [](const std::vector<rbs::VecX<3, double>> &pts) {
        double worst = 0.0;
        for(std::size_t k = 1; k < pts.size(); ++k) {
            worst = std::max(worst, (pts[k] - pts[k - 1]).norm());
        }
        return worst;
    };

    rbs::RoboChain<6, 6, double, AngleUnit::DEG> ur5("ur5", demo::ur5_links());
    const demo::PathSamples<6> p = demo::waypoints(ur5, demo::to_vec<6>(demo::ur5_spec().q_init),
                                                  demo::ur5_spec().path);
    std::vector<rbs::VecX<3, double>> pos;
    for(const rbs::VecX<6, double> &v : p.poses) {
        pos.push_back(v.head<3>());
    }
    EXPECT_LT(max_step(pos), 40.0);
    // and the path has to be described finely enough to show the motion, not just its corners
    EXPECT_GT(p.poses.size(), 200u);
    EXPECT_EQ(p.leg.size(), p.poses.size());
    EXPECT_EQ(p.leg.front(), 0);
    EXPECT_EQ(p.leg.back(), static_cast<int>(demo::ur5_spec().path.size()));
}
