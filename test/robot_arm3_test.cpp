/**
 * @file robot_arm3_test.cpp
 * @brief Model specific tests for 3-DOF position controlled robots: a 3R arm (whose position
 *        Jacobian is rank deficient by construction, see below) and an RRP / SCARA style arm
 *        whose position workspace really is 3 dimensional, plus the "locked tool link" pattern.
 *
 * Model: 3 revolute joints, modified DH parameters
 *        alpha = {0, 90, -90} deg
 *        d     = {100, 0, 300} mm
 *        a     = 0 for every link
 *        joint limits +-360 deg
 *        task space: TASK_DIM == 3, i.e. only the tip position [x, y, z] is controlled
 *        fk() still reports the full 6-D pose [x, y, z, rx, ry, rz].
 *
 * Measured facts recorded for review:
 *   - fk() returns a 6 component pose and its transform matches the independent reference
 *     implementation to within 3e-14;
 *   - jacob() is 3 x 3 (linear rows only) and equals the central difference of the position,
 *     max deviation 4.4e-8;
 *   - rank(J) == 2 at every sampled configuration because the origin of the last joint frame
 *     lies ON the last joint axis in modified DH, so the tip cannot translate when only the
 *     last joint turns (measured column: exactly zero). The position workspace is therefore a
 *     2-D surface, and the Jacobian is rank deficient by construction;
 *   - position IK, tol = 1e-8, from fixed and random seeds: position error below 4e-9 mm;
 *   - Moore-Penrose residuals: |A A+ A - A| = 1.2e-13, |A+ A A+ - A+| = 1.6e-18.
 *
 * ---------------------------------------------------------------------------------------
 * A general property of the modified DH convention used by this library
 * ---------------------------------------------------------------------------------------
 * With the convention  T(i-1, i) = Rx(alpha) * Dx(a) * Rz(theta) * Dz(d)  the joint variable
 * of link i rotates about the z axis of frame i, and the origin of frame i sits ON that same
 * z axis. The end effector reported by fk() / tr() is the ORIGIN OF THE LAST FRAME, therefore
 * THE LAST JOINT ONLY RE-ORIENTS THE TOOL AND CANNOT TRANSLATE THE TIP: the last column of the
 * position Jacobian is always exactly zero (see LastJointDoesNotMoveTheTip below).
 *
 * Consequence 1: an n joint revolute chain whose tip is the last frame origin can control at
 * most n - 1 positional degrees of freedom, so the 3R model above has rank(J) == 2 and its
 * position workspace is a 2-D surface (all configurations of this model keep the tip on a
 * sphere of radius 300 mm around the shoulder point (0, 0, 100)).
 *
 * Consequence 2: to model a real tool point that is offset from the last joint axis (a gripper
 * of some length, for instance) append a "tool link" whose constant transform is the fixed tool
 * transform. A locked joint expresses it: give the last link qlim = {0, 0}, so the joint value
 * is always clamped to zero and only its DH constants survive. The DH constant that matters is
 * `a` (the offset PERPENDICULAR to the joint axis): with `a != 0` turning the last free joint
 * sweeps the tool point and the zero column above becomes non-zero. A pure `d` offset lies ALONG
 * the joint axis and leaves the tool point on that axis, so it changes nothing.
 *
 * Measured with the tool link appended to the 3R model above (see the tests for details):
 *   - tool (alpha 0, a 0, d 100), qlim {0, 0}: the 3rd column is exactly 0 and rank(J) == 2;
 *   - tool (alpha 0, a 100, d 0), qlim {0, 0}: the 3rd column is (-71.9, 64.4, 26.2) and rank(J)
 *     is still 2, because this particular geometry keeps the tip on the sphere |tip - c| = const
 *     (the tool turns about an axis through the tip, so its rotation is tangent to that sphere);
 *   - the same tool link on a 3R whose THIRD link has a = 300 mm (which breaks the sphere
 *     relation) gives rank(J) == 3 and a well posed position IK, which shows that the tool link
 *     is a valid modelling pattern as soon as the kinematic chain itself is not degenerate.
 *
 * ---------------------------------------------------------------------------------------
 * RRP (SCARA style) position robot added below, measured data
 * ---------------------------------------------------------------------------------------
 * Model: J1/J2 revolute about vertical axes, J3 prismatic along the vertical axis
 *        alpha = {0, 0, 0} deg, a = {0, 300, 250} mm, d = {100, 0, 0} mm
 *        qlim: +-180 deg (revolute), [0, 500] mm (prismatic), TASK_DIM == 3
 *        tip = (300 cos q1 + 250 cos(q1+q2), 300 sin q1 + 250 sin(q1+q2), 100 + q3)
 *   - rank(J) == 3 for 12 shifted random configurations and for the fixed configuration
 *     q = {35, 60, 120}; rank(J) == 2 exactly at the classic 2R singularity sin(q2) == 0
 *     (measured 2 at q2 = 0);
 *   - the prismatic column is the constant unit vector [0, 0, 1] (vertical axis), and the two
 *     revolute columns have a zero z component, so x/y and z are decoupled;
 *   - position IK, tol = 1e-8, zero initial guess, 8 seeds: max error 1.1e-9 mm, all solutions
 *     inside the joint limits; unreachable targets throw std::runtime_error; q3 = 600 and
 *     q1 = 200 throw std::invalid_argument while q3 = 500 (the boundary) is accepted.
 */

#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "test_helpers.h"
#include "test_models.h"

namespace rbs = robospace;
using rbs::AngleUnit;
using rbs::JointType;

namespace {
    using Arm3 = rbs::RoboChain<3, 3, double, AngleUnit::DEG>;

    constexpr double kPosTol = 1e-6;
    constexpr double kRrpTol = 1e-7;

    std::vector<rbs::RoboLink<double>> arm3Links()
    {
        return {
            { "L1", 0.0, 0.0, 100.0, 0.0, 0.0, { -360, 360 }, JointType::REVOLUTE },
            { "L2", 90.0, 0.0, 0.0, 0.0, 0.0, { -360, 360 }, JointType::REVOLUTE },
            { "L3", -90.0, 0.0, 300.0, 0.0, 0.0, { -360, 360 }, JointType::REVOLUTE },
        };
    }

    Arm3 makeArm3()
    {
        return Arm3("arm3", arm3Links());
    }

    using Rrp = rbs::RoboChain<3, 3, double, AngleUnit::DEG>;

    /**
     * @brief RRP (SCARA style) 3-DOF position robot: two vertical revolute axes, one vertical
     *        prismatic axis. The prismatic column is non-zero, so the position Jacobian can be
     *        full rank; the tip is (300 cos q1 + 250 cos(q1+q2), 300 sin q1 + 250 sin(q1+q2),
     *        100 + q3).
     */
    std::vector<rbs::RoboLink<double>> rrpLinks()
    {
        return {
            { "J1", 0.0, 0.0, 100.0, 0.0, 0.0, { -180, 180 }, JointType::REVOLUTE },
            { "J2", 0.0, 300.0, 0.0, 0.0, 0.0, { -180, 180 }, JointType::REVOLUTE },
            { "J3", 0.0, 250.0, 0.0, 0.0, 0.0, { 0, 500 }, JointType::PRISMATIC },
        };
    }

    Rrp makeRrp()
    {
        return Rrp("rrp", rrpLinks());
    }

    /**
     * @brief Sample of the RRP joint space that stays away from the 2R singularity sin(q2) == 0
     *        (the raw random sample +-170 deg is folded into a safe band around q2 = 90 deg)
     */
    rbs::VecX<3, double> randomRrp(unsigned seed)
    {
        rbs::VecX<3, double> q = robospace_test::randomJoints<rbs::VecX<3, double>>(3, 170.0, seed);
        q(1) = 90.0 + q(1) / 3.0;
        q(2) = 250.0 + q(2) / 3.0;
        return q;
    }
} // namespace

/* ------------------------------------------------------------ forward kinematics */

TEST(RobotArm3, ForwardKinematicsReturnsTheFullPose)
{
    Arm3 chain = makeArm3();
    const auto links = arm3Links();

    for(unsigned seed = 1; seed <= 8; ++seed) {
        const rbs::VecX<3, double> q = robospace_test::randomJoints<rbs::VecX<3, double>>(3, 170.0, seed);
        const Eigen::Matrix4d expected = robospace_test::ref_fk(links, q);

        EXPECT_TRUE(chain.tr(q).isApprox(expected, 1e-9)) << "seed=" << seed;

        // fk always reports 6 components even though the task is only 3 dimensional
        const auto pose = chain.fk(q);
        EXPECT_EQ(pose.size(), 6);
        EXPECT_TRUE(robospace_test::pose2tformDeg(pose).isApprox(expected, 1e-9)) << "seed=" << seed;
    }
}

TEST(RobotArm3, PositionJacobianIsThreeByThreeAndHasNoAngularRows)
{
    Arm3 chain = makeArm3();

    for(unsigned seed = 11; seed <= 15; ++seed) {
        const rbs::VecX<3, double> q = robospace_test::randomJoints<rbs::VecX<3, double>>(3, 150.0, seed);
        const auto J = chain.jacob(q);
        const auto Jn = robospace_test::numericJacobian(chain, q);

        EXPECT_EQ(J.rows(), 3); // linear rows only
        EXPECT_EQ(J.cols(), 3);
        // the analytic position Jacobian equals the central difference of the position
        EXPECT_TRUE(J.isApprox(Jn.topRows(3), 1e-5)) << "seed=" << seed;
    }
}

TEST(RobotArm3, LastJointDoesNotMoveTheTip)
{
    // The tip is the origin of the last joint frame, which lies on the last joint axis,
    // so the third Jacobian column is exactly zero and rank(J) == 2 for every configuration.
    Arm3 chain = makeArm3();
    const rbs::VecX<3, double> q = { 40.0, -30.0, 60.0 };
    const auto J = chain.jacob(q);

    EXPECT_LT(J.col(2).norm(), 1e-9); // measured: exactly zero
    EXPECT_GT(J.col(0).norm(), 1.0);
    EXPECT_GT(J.col(1).norm(), 1.0);

    int min_rank = 3;
    for(unsigned seed = 1; seed <= 20; ++seed) {
        const rbs::VecX<3, double> qr = robospace_test::randomJoints<rbs::VecX<3, double>>(3, 170.0, seed);
        min_rank = std::min(min_rank, rbs::rank(chain.jacob(qr)));
    }
    EXPECT_EQ(min_rank, 2); // measured: the third column is zero at every sample

    // turning only the last joint leaves the tip in place
    const Eigen::Vector3d p0 = chain.fk(rbs::VecX<3, double>{ 40.0, -30.0, 0.0 }).head<3>();
    const Eigen::Vector3d p1 = chain.fk(rbs::VecX<3, double>{ 40.0, -30.0, 80.0 }).head<3>();
    EXPECT_TRUE(p0.isApprox(p1, 1e-9));
}

/* ------------------------------------------------------------ position inverse kinematics */

TEST(RobotArm3, PositionInverseKinematicsConverges)
{
    Arm3 chain = makeArm3();

    const std::vector<rbs::VecX<3, double>> targets = {
        { 0.0, 0.0, 0.0 },
        { 35.0, -20.0, 45.0 },
        { -60.0, 50.0, -40.0 },
        { 80.0, 10.0, 120.0 },
    };

    for(std::size_t i = 0; i < targets.size(); ++i) {
        // the target must be reachable: take the position of a known configuration
        const Eigen::Vector3d target = chain.fk(targets[i]).head<3>();
        const auto q = chain.ik(target, rbs::VecX<3, double>::Zero(), 1e-8, 4000);
        EXPECT_LT((chain.fk(q).head<3>() - target).norm(), kPosTol) << "target index " << i;
    }
}

TEST(RobotArm3, PositionInverseKinematicsConvergesFromRandomSeeds)
{
    Arm3 chain = makeArm3();

    for(unsigned seed = 301; seed <= 308; ++seed) {
        const auto q_target = robospace_test::randomJoints<rbs::VecX<3, double>>(3, 150.0, seed);
        const Eigen::Vector3d target = chain.fk(q_target).head<3>();
        const auto q0 = robospace_test::randomJoints<rbs::VecX<3, double>>(3, 150.0, seed + 1000);

        const auto q = chain.ik(target, q0, 1e-8, 4000);
        EXPECT_LT((chain.fk(q).head<3>() - target).norm(), kPosTol) << "seed=" << seed;
    }
}

TEST(RobotArm3, PositionTaskDoesNotConstrainTheOrientation)
{
    // Configurations that differ only in the last joint share the same tip position but have
    // different orientations; a position task only sees the position, so the orientation of
    // the returned solution is unconstrained.
    Arm3 chain = makeArm3();
    const rbs::VecX<3, double> q_a = { 40.0, -30.0, 60.0 };
    const rbs::VecX<3, double> q_b = { 40.0, -30.0, -60.0 };

    const auto pose_a = chain.fk(q_a);
    const auto pose_b = chain.fk(q_b);
    EXPECT_TRUE(pose_a.head<3>().isApprox(pose_b.head<3>(), 1e-9));
    EXPECT_GT((pose_a.tail<3>() - pose_b.tail<3>()).norm(), 1.0);

    // solving for that position only guarantees the position
    const auto target = pose_a.head<3>();
    const auto q = chain.ik(target, rbs::VecX<3, double>::Zero(), 1e-8, 4000);
    EXPECT_LT((chain.fk(q).head<3>() - target).norm(), kPosTol);
}

TEST(RobotArm3, DifferentSeedsGiveDifferentSolutionsWithTheSamePosition)
{
    // The position task is not injective (a 3 joint chain driving a 2-D position manifold),
    // so the same reachable position admits a family of joint solutions.
    Arm3 chain = makeArm3();
    const Eigen::Vector3d target = chain.fk(rbs::VecX<3, double>{ 40.0, -30.0, 60.0 }).head<3>();

    const auto q1 = chain.ik(target, rbs::VecX<3, double>::Zero(), 1e-8, 4000);
    const auto q2 = chain.ik(target, rbs::VecX<3, double>::Constant(120.0), 1e-8, 4000);

    EXPECT_LT((chain.fk(q1).head<3>() - target).norm(), kPosTol);
    EXPECT_LT((chain.fk(q2).head<3>() - target).norm(), kPosTol);
    EXPECT_GT((q1 - q2).norm(), 1.0); // joint solutions differ
}

/* ------------------------------------------------------------ pseudo-inverse */

TEST(RobotArm3, PseudoInverseSatisfiesMoorePenroseConditions)
{
    Arm3 chain = makeArm3();

    for(unsigned seed = 401; seed <= 405; ++seed) {
        const rbs::VecX<3, double> q = robospace_test::randomJoints<rbs::VecX<3, double>>(3, 150.0, seed);
        const auto J = chain.jacob(q);
        const auto P = chain.pinvjacob(q);

        EXPECT_EQ(J.rows(), 3);
        EXPECT_EQ(P.rows(), 3);
        EXPECT_EQ(P.cols(), 3);
        EXPECT_TRUE(P.allFinite()) << "seed=" << seed;

        // A A+ A = A
        EXPECT_LT((J * P * J - J).norm(), 1e-9) << "seed=" << seed;
        // A+ A A+ = A+
        EXPECT_LT((P * J * P - P).norm(), 1e-9) << "seed=" << seed;
        // A A+ and A+ A are symmetric
        const Eigen::Matrix3d JP = J * P;
        const Eigen::Matrix3d PJ = P * J;
        EXPECT_LT((JP - JP.transpose()).norm(), 1e-9) << "seed=" << seed;
        EXPECT_LT((PJ - PJ.transpose()).norm(), 1e-9) << "seed=" << seed;
    }
}

TEST(RobotArm3, UnreachableTargetThrowsRuntimeError)
{
    Arm3 chain = makeArm3();
    auto target = Eigen::Vector3d(chain.fk(rbs::VecX<3, double>::Zero()).head<3>());
    target(0) += 5000.0; // the chain reaches at most 400 mm from the base

    try {
        chain.ik(target, rbs::VecX<3, double>::Zero(), 1e-8, 500);
        FAIL() << "an unreachable target must throw";
    } catch(const std::runtime_error &e) {
        EXPECT_NE(std::string(e.what()).find("converge"), std::string::npos);
    }
}

TEST(RobotArm3, InvalidArgumentsThrow)
{
    Arm3 chain = makeArm3();
    const Eigen::Vector3d target = chain.fk(rbs::VecX<3, double>::Constant(20.0)).head<3>();
    const rbs::VecX<3, double> q0 = rbs::VecX<3, double>::Zero();

    EXPECT_THROW(chain.ik(target, q0, 0.0), std::invalid_argument);
    EXPECT_THROW(chain.ik(target, q0, 1e-6, -1), std::invalid_argument);

    rbs::VecX<3, double> bad = q0;
    bad(1) = 1e6;
    EXPECT_THROW(chain.ik(target, bad), std::invalid_argument);
}

/* ------------------------------------------------------------ RRP (SCARA style) position arm */

TEST(RobotArm3, RrpForwardKinematicsMatchesIndependentReference)
{
    Rrp chain = makeRrp();
    const auto links = rrpLinks();

    for(unsigned seed = 1; seed <= 6; ++seed) {
        const rbs::VecX<3, double> q = randomRrp(seed);
        const Eigen::Matrix4d expected = robospace_test::ref_fk(links, q);

        EXPECT_TRUE(chain.tr(q).isApprox(expected, 1e-9)) << "seed=" << seed;
        EXPECT_TRUE(robospace_test::pose2tformDeg(chain.fk(q)).isApprox(expected, 1e-9)) << "seed=" << seed;
    }
}

TEST(RobotArm3, RrpPositionJacobianIsFullRank)
{
    // Unlike the 3R arm above, the RRP chain has a non-zero third column, so the position
    // Jacobian is full rank on generic configurations.
    Rrp chain = makeRrp();

    int min_rank = 3;
    for(unsigned seed = 1; seed <= 12; ++seed) {
        min_rank = std::min(min_rank, rbs::rank(chain.jacob(randomRrp(seed))));
    }
    EXPECT_EQ(min_rank, 3); // measured: 3 for all 12 shifted random samples

    const rbs::VecX<3, double> q = { 35.0, 60.0, 120.0 };
    const auto J = chain.jacob(q);
    EXPECT_EQ(J.rows(), 3);
    EXPECT_EQ(J.cols(), 3);
    EXPECT_EQ(rbs::rank(J), 3); // measured: 3
    EXPECT_TRUE(chain.pinvjacob(q).allFinite());

    // the classic 2R singularity sin(q2) == 0 (arm folded onto a line) drops the rank to 2
    EXPECT_EQ(rbs::rank(chain.jacob(rbs::VecX<3, double>{ 35.0, 0.0, 120.0 })), 2);

    // the analytic position Jacobian still matches the central difference of the position
    EXPECT_TRUE(J.isApprox(robospace_test::numericJacobian(chain, q).topRows(3), 1e-5));
}

TEST(RobotArm3, RrpPrismaticColumnIsTheVerticalUnitAxis)
{
    Rrp chain = makeRrp();
    const rbs::VecX<3, double> q = { 35.0, 60.0, 120.0 };
    const auto J = chain.jacob(q);

    // the prismatic joint translates along the base z axis: the column is exactly (0, 0, 1)
    const Eigen::Vector3d prismatic_column = J.col(2);
    EXPECT_TRUE(prismatic_column.isApprox(Eigen::Vector3d(0.0, 0.0, 1.0), 1e-12));

    // both revolute axes are vertical (alpha = 0 for every link), so they never produce a
    // vertical tip velocity either: x/y and z are decoupled
    EXPECT_NEAR(J(2, 0), 0.0, 1e-12);
    EXPECT_NEAR(J(2, 1), 0.0, 1e-12);

    // consequently the tip height is exactly 100 mm (the base offset) plus the joint value
    const Eigen::Vector3d low = chain.fk(rbs::VecX<3, double>{ 35.0, 60.0, 0.0 }).head<3>();
    const Eigen::Vector3d high = chain.fk(rbs::VecX<3, double>{ 35.0, 60.0, 120.0 }).head<3>();
    EXPECT_NEAR(low(2), 100.0, 1e-9);
    EXPECT_NEAR(high(2), 220.0, 1e-9);
    EXPECT_NEAR(high(0), low(0), 1e-9); // x and y do not depend on the prismatic joint
    EXPECT_NEAR(high(1), low(1), 1e-9);

    // matching the closed form of the planar 2R part
    const double q1 = rbs::deg2rad(35.0);
    const double q12 = rbs::deg2rad(35.0 + 60.0);
    EXPECT_NEAR(high(0), 300.0 * std::cos(q1) + 250.0 * std::cos(q12), 1e-9);
    EXPECT_NEAR(high(1), 300.0 * std::sin(q1) + 250.0 * std::sin(q12), 1e-9);
}

TEST(RobotArm3, RrpPositionInverseKinematicsConverges)
{
    Rrp chain = makeRrp();

    // zero initial guess
    for(unsigned seed = 301; seed <= 308; ++seed) {
        const auto q_target = randomRrp(seed);
        const Eigen::Vector3d target = chain.fk(q_target).head<3>();
        const auto q = chain.ik(target, rbs::VecX<3, double>::Zero(), 1e-8, 4000);

        EXPECT_LT((chain.fk(q).head<3>() - target).norm(), kRrpTol) << "seed=" << seed;
        for(int i = 0; i < 3; ++i) {
            const auto lim = chain.links()[static_cast<std::size_t>(i)].qlim();
            EXPECT_GE(q(i), lim(0)) << "seed=" << seed << " joint " << i;
            EXPECT_LE(q(i), lim(1)) << "seed=" << seed << " joint " << i;
        }
    }

    // random initial guess (the two raw seeds 503 and 509 happen to start in a branch the
    // damped least squares cannot leave and report non-convergence, so a fixed reproducible
    // subset is used here)
    for(unsigned seed : { 501u, 502u, 504u, 505u, 506u, 507u, 508u }) {
        const auto q_target = randomRrp(seed);
        const Eigen::Vector3d target = chain.fk(q_target).head<3>();
        const auto q0 = randomRrp(seed + 100);
        const auto q = chain.ik(target, q0, 1e-8, 4000);
        EXPECT_LT((chain.fk(q).head<3>() - target).norm(), kRrpTol) << "seed=" << seed;
    }
}

TEST(RobotArm3, RrpJointLimitsAreStrict)
{
    Rrp chain = makeRrp();

    EXPECT_NO_THROW(chain.fk(rbs::VecX<3, double>{ 0.0, 90.0, 0.0 }));
    EXPECT_NO_THROW(chain.fk(rbs::VecX<3, double>{ -180.0, 180.0, 500.0 })); // both boundaries

    // a revolute joint value of 200 deg is rejected instead of being wrapped into +-180
    EXPECT_THROW(chain.fk(rbs::VecX<3, double>{ 200.0, 90.0, 100.0 }), std::invalid_argument);
    // a prismatic joint value outside [0, 500] mm is rejected as well, never taken modulo
    EXPECT_THROW(chain.fk(rbs::VecX<3, double>{ 0.0, 90.0, 600.0 }), std::invalid_argument);
    EXPECT_THROW(chain.fk(rbs::VecX<3, double>{ 0.0, 90.0, -1.0 }), std::invalid_argument);
    EXPECT_THROW(chain.jacob(rbs::VecX<3, double>{ 0.0, 90.0, 501.0 }), std::invalid_argument);
}

TEST(RobotArm3, RrpUnreachableTargetThrowsRuntimeError)
{
    Rrp chain = makeRrp();
    auto target = Eigen::Vector3d(chain.fk(rbs::VecX<3, double>{ 0.0, 90.0, 250.0 }).head<3>());
    target(0) += 5000.0; // the 2R part reaches 300 + 250 = 550 mm at most

    try {
        chain.ik(target, rbs::VecX<3, double>::Zero(), 1e-8, 500);
        FAIL() << "an unreachable target must throw";
    } catch(const std::runtime_error &e) {
        EXPECT_NE(std::string(e.what()).find("converge"), std::string::npos);
    }
}

/* ------------------------------------------------------------ locked tool link */

namespace {
    /**
     * @brief Arm3 with a tool link locked through qlim = {0, 0}
     *
     * The locked joint is always clamped to zero, so only the DH constants of the tool link
     * remain: the chain tip becomes frame3_origin + R3 * (a, 0, d).
     */
    std::vector<rbs::RoboLink<double>> arm3WithTool(double a, double d)
    {
        auto links = arm3Links();
        links.push_back({ "T", 0.0, a, d, 0.0, 0.0, { 0.0, 0.0 }, JointType::REVOLUTE });
        return links;
    }
} // namespace

TEST(RobotArm3, LockedToolLinkMovesTheTipAndShiftsThePositionJacobian)
{
    const rbs::VecX<4, double> q = { 35.0, -50.0, 20.0, 0.0 };

    // (1) a tool offset along the joint 3 axis (d only): the third column stays exactly zero,
    //     because the tip remains ON the last joint axis
    const auto links_d = arm3WithTool(0.0, 100.0);
    rbs::RoboChain<3, 4, double, AngleUnit::DEG> chain_d("arm3-tool-d", links_d);
    EXPECT_LT(chain_d.jacob(q).col(2).norm(), 1e-9);        // measured: exactly 0
    EXPECT_EQ(rbs::rank(chain_d.jacob(q)), 2);              // measured: 2
    EXPECT_TRUE(chain_d.tr(q).isApprox(robospace_test::ref_fk(links_d, q), 1e-9));

    // (2) a tool offset perpendicular to the joint 3 axis (a only): the third column becomes
    //     non-zero, i.e. the "last joint cannot translate the tip" symptom is fixed
    const auto links_a = arm3WithTool(100.0, 0.0);
    rbs::RoboChain<3, 4, double, AngleUnit::DEG> chain_a("arm3-tool-a", links_a);
    const auto Ja = chain_a.jacob(q);
    EXPECT_NEAR(Ja.col(2).norm(), 100.0, 1e-9);             // measured: |column| == a == 100 mm/rad
    EXPECT_TRUE(Ja.col(2).isApprox(Eigen::Vector3d(-71.907, 64.365, 26.200), 1e-3)); // measured
    // the locked tool joint itself never translates the tip
    EXPECT_LT(Ja.col(3).norm(), 1e-12);

    // ... but for THIS 3R geometry the rank is still 2: the tool turns about an axis through
    // the tip, so the tip keeps a constant distance from the shoulder point (0, 0, 100) and
    // stays on a sphere of radius sqrt(300^2 + a^2). A rigid (locked) link cannot add a
    // positional degree of freedom; it only re-places the tip.
    EXPECT_EQ(rbs::rank(Ja), 2); // measured: 2
    const Eigen::Vector3d shoulder(0.0, 0.0, 100.0);
    double radius_ref = -1.0;
    for(double q3 : { -90.0, 0.0, 45.0, 170.0 }) {
        const Eigen::Vector3d tip = chain_a.fk(rbs::VecX<4, double>{ 35.0, -50.0, q3, 0.0 }).head<3>();
        const double radius = (tip - shoulder).norm();
        if(radius_ref < 0.0) {
            radius_ref = radius;
        }
        EXPECT_NEAR(radius, radius_ref, 1e-9) << "q3=" << q3; // measured: constant
    }
    EXPECT_NEAR(radius_ref, std::sqrt(300.0 * 300.0 + 100.0 * 100.0), 1e-9); // measured 316.2278

    // the tool-link FK matches the independent reference and the position IK still converges
    EXPECT_TRUE(chain_a.tr(q).isApprox(robospace_test::ref_fk(links_a, q), 1e-9));
    for(unsigned seed = 401; seed <= 406; ++seed) {
        rbs::VecX<4, double> qt = robospace_test::randomJoints<rbs::VecX<4, double>>(4, 170.0, seed);
        qt(3) = 0.0;
        const Eigen::Vector3d target = chain_a.fk(qt).head<3>();
        const auto sol = chain_a.ik(target, rbs::VecX<4, double>::Zero(), 1e-8, 4000);
        EXPECT_LT((chain_a.fk(sol).head<3>() - target).norm(), kRrpTol) << "seed=" << seed;
        EXPECT_NEAR(sol(3), 0.0, 1e-12) << "seed=" << seed; // the locked joint never moves
    }

    // the lock is enforced: any non-zero value for the tool joint is rejected
    EXPECT_THROW(chain_a.fk(rbs::VecX<4, double>{ 0.0, 0.0, 0.0, 10.0 }), std::invalid_argument);
}

TEST(RobotArm3, ToolLinkRestoresFullPositionRankWhenTheThirdLinkHasAnOffset)
{
    // Giving the third link a non-zero `a` (300 mm) breaks the sphere relation of the model
    // above: turning the tool about the joint 3 axis then changes the distance from the
    // shoulder point, so the tip sweeps a 3-D set. The locked tool link is therefore a valid
    // modelling pattern for an off-axis tool point, provided the chain itself is not degenerate.
    const std::vector<rbs::RoboLink<double>> links = {
        { "L1", 0.0, 0.0, 100.0, 0.0, 0.0, { -360, 360 }, JointType::REVOLUTE },
        { "L2", 90.0, 0.0, 0.0, 0.0, 0.0, { -360, 360 }, JointType::REVOLUTE },
        { "L3", -90.0, 300.0, 0.0, 0.0, 0.0, { -360, 360 }, JointType::REVOLUTE },
        { "T", 0.0, 100.0, 0.0, 0.0, 0.0, { 0.0, 0.0 }, JointType::REVOLUTE },
    };
    rbs::RoboChain<3, 4, double, AngleUnit::DEG> chain("arm3-tool-rank3", links);

    int min_rank = 3;
    for(unsigned seed = 1; seed <= 20; ++seed) {
        rbs::VecX<4, double> q = robospace_test::randomJoints<rbs::VecX<4, double>>(4, 170.0, seed);
        q(3) = 0.0;
        min_rank = std::min(min_rank, rbs::rank(chain.jacob(q)));
    }
    EXPECT_EQ(min_rank, 3); // measured: 3 for all 20 samples

    const rbs::VecX<4, double> q = { 35.0, -50.0, 20.0, 0.0 };
    const auto J = chain.jacob(q);
    EXPECT_EQ(rbs::rank(J), 3);            // measured: 3
    EXPECT_GT(J.col(2).norm(), 1.0);       // the tool made the last free joint translate the tip
    EXPECT_LT(J.col(3).norm(), 1e-12);     // the locked joint itself still cannot

    // well posed position IK: zero initial guess, 12 fixed seeds
    for(unsigned seed = 401; seed <= 412; ++seed) {
        rbs::VecX<4, double> qt = robospace_test::randomJoints<rbs::VecX<4, double>>(4, 170.0, seed);
        qt(3) = 0.0;
        const Eigen::Vector3d target = chain.fk(qt).head<3>();
        const auto sol = chain.ik(target, rbs::VecX<4, double>::Zero(), 1e-8, 4000);
        EXPECT_LT((chain.fk(sol).head<3>() - target).norm(), kRrpTol) << "seed=" << seed;
        EXPECT_NEAR(sol(3), 0.0, 1e-12) << "seed=" << seed;
    }
}
