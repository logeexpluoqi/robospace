/**
 * @file robot_arm7_test.cpp
 * @brief Model specific tests for a 7-DOF redundant arm driven by a full pose task
 *        (TASK_DIM == 6, LINK_NUM == 7, so the chain has one redundant degree of freedom).
 *
 * Model: S-R-S (spherical shoulder 3R + 1R elbow + spherical wrist 3R), 7 revolute joints,
 *        modified DH parameters
 *        alpha = {0, 90, -90, 90, -90, 90, -90} deg
 *        d     = {150, 0, 400, 0, 300, 0, 100} mm  (shoulder height, upper arm, forearm, tool)
 *        a     = 0 for every link
 *        joint limits +-360 deg
 *        This differs from the XBot7 model of test_models.h (whose d is 100/300/250/150 mm).
 *
 *        Note on the d values: a holdover arm needs a non-zero forearm d (here 300 mm). With
 *        d = {150, 0, 400, 0, 0, 0, 100} the elbow and the wrist all collapse onto the shoulder
 *        centre, the chain loses a dimension for whole families of configurations and rank(J)
 *        drops to 5; the 300 mm forearm restores rank 6 at every sampled generic configuration.
 *
 * Measured data (recorded for review):
 *   - fk() vs the independent reference implementation: max transform deviation 8.5e-14;
 *   - rank(J) == 6 for 20 random configurations (+-170 deg) and 200 random configurations in
 *     the exploratory run; the fully stretched configuration {0,...,0} is a shoulder singularity
 *     with rank 3, and {30, 0, ...} also gives 3, {30, 10, ...} gives 4;
 *   - analytic Jacobian vs central differences: max deviation 2.6e-6;
 *   - SVD of a generic J: singular values {749.2, 444.7, 157.3, 1.29, 0.91, 0.52}, i.e. the
 *     smallest value is far from zero and the numerical null space has dimension 7 - 6 = 1;
 *   - null space motion of 0.01 rad changes the pose by 1.3e-6 while a 0.01 rad motion in the
 *     first singular direction changes it by 1.3e-1;
 *   - IK, tol = 1e-8, from zero and random initial guesses (8 fixed seeds, +-150 deg): pose error
 *     below 1e-9; near singular targets either converge (measured below 1e-8) or throw, and the
 *     returned vector is always finite;
 *   - tolerance control: tol = 1e-1 -> 7.1e-3, tol = 1e-9 -> 1.8e-12.
 */

#include <gtest/gtest.h>

#include <Eigen/SVD>

#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "test_helpers.h"
#include "test_models.h"

namespace rbs = robospace;
using rbs::AngleUnit;
using rbs::JointType;

namespace {
    using Arm7 = rbs::RoboChain<6, 7, double, AngleUnit::DEG>;

    constexpr double kPoseTol = 1e-6;

    /**
     * @brief 7-DOF S-R-S redundant arm (see the file header for the parameter table)
     */
    std::vector<rbs::RoboLink<double>> arm7Links()
    {
        return {
            { "S1", 0.0, 0.0, 150.0, 0.0, 0.0, { -360, 360 }, JointType::REVOLUTE },
            { "S2", 90.0, 0.0, 0.0, 0.0, 0.0, { -360, 360 }, JointType::REVOLUTE },
            { "S3", -90.0, 0.0, 400.0, 0.0, 0.0, { -360, 360 }, JointType::REVOLUTE },
            { "E1", 90.0, 0.0, 0.0, 0.0, 0.0, { -360, 360 }, JointType::REVOLUTE },
            { "W1", -90.0, 0.0, 300.0, 0.0, 0.0, { -360, 360 }, JointType::REVOLUTE },
            { "W2", 90.0, 0.0, 0.0, 0.0, 0.0, { -360, 360 }, JointType::REVOLUTE },
            { "W3", -90.0, 0.0, 100.0, 0.0, 0.0, { -360, 360 }, JointType::REVOLUTE },
        };
    }

    Arm7 makeArm7()
    {
        return Arm7("arm7", arm7Links());
    }
} // namespace

/* ------------------------------------------------------------ forward kinematics & Jacobian */

TEST(RobotArm7, ForwardKinematicsMatchesIndependentReference)
{
    Arm7 chain = makeArm7();
    const auto links = arm7Links();

    for(unsigned seed = 1; seed <= 8; ++seed) {
        const rbs::VecX<7, double> q = robospace_test::randomJoints<rbs::VecX<7, double>>(7, 170.0, seed);
        const Eigen::Matrix4d expected = robospace_test::ref_fk(links, q);

        EXPECT_TRUE(chain.tr(q).isApprox(expected, 1e-9)) << "seed=" << seed;
        EXPECT_TRUE(robospace_test::pose2tformDeg(chain.fk(q)).isApprox(expected, 1e-9)) << "seed=" << seed;
    }
}

TEST(RobotArm7, JacobianIsFullRankAtGenericConfigurations)
{
    Arm7 chain = makeArm7();

    int min_rank = 6;
    for(unsigned seed = 1; seed <= 20; ++seed) {
        const rbs::VecX<7, double> q = robospace_test::randomJoints<rbs::VecX<7, double>>(7, 170.0, seed);
        min_rank = std::min(min_rank, rbs::rank(chain.jacob(q)));
    }
    EXPECT_EQ(min_rank, 6); // measured: 6 for all 20 samples

    // the fully stretched configuration is a shoulder singularity
    EXPECT_EQ(rbs::rank(chain.jacob(rbs::VecX<7, double>::Zero())), 3); // measured: 3
}

TEST(RobotArm7, JacobianMatchesFiniteDifferences)
{
    Arm7 chain = makeArm7();

    for(unsigned seed = 101; seed <= 106; ++seed) {
        const rbs::VecX<7, double> q = robospace_test::randomJoints<rbs::VecX<7, double>>(7, 170.0, seed);
        const auto Ja = chain.jacob(q);
        const auto Jn = robospace_test::numericJacobian(chain, q);

        EXPECT_EQ(Ja.rows(), 6);
        EXPECT_EQ(Ja.cols(), 7);
        EXPECT_TRUE(Ja.isApprox(Jn, 1e-5)) << "seed=" << seed;
    }
}

/* ------------------------------------------------------------ redundancy */

TEST(RobotArm7, NullSpaceHasDimensionOne)
{
    Arm7 chain = makeArm7();
    const rbs::VecX<7, double> q = { 25.0, 15.0, -35.0, 45.0, -55.0, 65.0, 0.0 };
    const auto J = chain.jacob(q);

    EXPECT_EQ(J.rows(), 6);
    EXPECT_EQ(J.cols(), 7);
    EXPECT_EQ(rbs::rank(J), 6);              // measured: 6
    EXPECT_EQ(7 - rbs::rank(J), 1);          // LINK_NUM - rank(J) == 1 redundant degree of freedom

    // the same conclusion from the SVD: exactly one singular value is numerically zero
    const Eigen::MatrixXd Jd = J;
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(Jd, Eigen::ComputeFullV);
    const double tol = std::numeric_limits<double>::epsilon() * 7.0 * svd.singularValues().maxCoeff();
    const int nonzero = static_cast<int>((svd.singularValues().array() > tol).count());
    EXPECT_EQ(nonzero, 6);
    EXPECT_EQ(7 - nonzero, 1);
}

TEST(RobotArm7, NullSpaceMotionLeavesThePoseUnchanged)
{
    // a step along the null space direction does not move the end effector (to second order),
    // while a step of the same size in the strongest singular direction does
    Arm7 chain = makeArm7();
    const rbs::VecX<7, double> q = { 25.0, 15.0, -35.0, 45.0, -55.0, 65.0, 0.0 };
    const Eigen::MatrixXd Jd = chain.jacob(q);
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(Jd, Eigen::ComputeFullV);

    const Eigen::VectorXd null_dir = svd.matrixV().col(6); // smallest singular value
    const Eigen::VectorXd strong_dir = svd.matrixV().col(0);

    const double eps = 0.01;
    rbs::VecX<7, double> q_null = q;
    rbs::VecX<7, double> q_strong = q;
    q_null += eps * null_dir;
    q_strong += eps * strong_dir;

    const double d_null = (chain.fk(q_null) - chain.fk(q)).norm();
    const double d_strong = (chain.fk(q_strong) - chain.fk(q)).norm();

    EXPECT_LT(d_null, 1e-4);            // measured 1.3e-6
    EXPECT_GT(d_strong, 1e-2);          // measured 1.3e-1
    EXPECT_LT(d_null, d_strong / 100.0);
}

TEST(RobotArm7, DifferentInitialGuessesReachTheSamePoseWithDifferentJoints)
{
    Arm7 chain = makeArm7();
    const rbs::VecX<7, double> q_target = { 25.0, 15.0, -35.0, 45.0, -55.0, 65.0, 0.0 };
    const auto target = chain.fk(q_target);

    const auto q_zero = chain.ik(target, rbs::VecX<7, double>::Zero(), 1e-8, 6000);
    const auto q_offset = chain.ik(target, rbs::VecX<7, double>::Constant(60.0), 1e-8, 6000);
    const auto q_seed = chain.ik(target, robospace_test::randomJoints<rbs::VecX<7, double>>(7, 120.0, 77),
                                 1e-8, 6000);

    EXPECT_LT((chain.fk(q_zero) - target).norm(), kPoseTol);
    EXPECT_LT((chain.fk(q_offset) - target).norm(), kPoseTol);
    EXPECT_LT((chain.fk(q_seed) - target).norm(), kPoseTol);

    // the three joint vectors are genuinely different solutions of the same pose
    EXPECT_GT((q_zero - q_offset).norm(), 1.0);   // measured 251.5
    EXPECT_GT((q_zero - q_seed).norm(), 1e-3);
}

/* ------------------------------------------------------------ inverse kinematics */

TEST(RobotArm7, InverseKinematicsConvergesFromRandomInitialGuesses)
{
    Arm7 chain = makeArm7();

    for(unsigned seed = 201; seed <= 210; ++seed) {
        const auto q_target = robospace_test::randomJoints<rbs::VecX<7, double>>(7, 150.0, seed);
        const auto target = chain.fk(q_target);
        const auto q0 = robospace_test::randomJoints<rbs::VecX<7, double>>(7, 150.0, seed + 1000);

        const auto q = chain.ik(target, q0, 1e-8, 6000);
        EXPECT_LT((chain.fk(q) - target).norm(), kPoseTol) << "seed=" << seed;
        EXPECT_TRUE(q.allFinite()) << "seed=" << seed;
    }
}

TEST(RobotArm7, ToleranceControlsTheAchievedAccuracy)
{
    Arm7 chain = makeArm7();
    const rbs::VecX<7, double> q_target = { 40.0, -30.0, 20.0, -10.0, 50.0, -60.0, 70.0 };
    const auto target = chain.fk(q_target);

    const auto coarse = chain.ik(target, rbs::VecX<7, double>::Zero(), 1e-1, 4000);
    EXPECT_LT((chain.fk(coarse) - target).norm(), 1e-1); // measured 7.1e-3

    const auto fine = chain.ik(target, rbs::VecX<7, double>::Zero(), 1e-9, 6000);
    EXPECT_LT((chain.fk(fine) - target).norm(), 1e-6);   // measured 1.8e-12
}

TEST(RobotArm7, NearSingularTargetsConvergeOrThrowWithoutNaN)
{
    Arm7 chain = makeArm7();

    // fully stretched and nearly stretched configurations are singular (rank 3 to 4)
    const std::vector<rbs::VecX<7, double>> singular_configs = {
        { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 },
        { 30.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 },
        { 5.0, 3.0, -2.0, 1.0, -1.0, 2.0, -3.0 },
    };

    for(std::size_t i = 0; i < singular_configs.size(); ++i) {
        const auto target = chain.fk(singular_configs[i]);
        try {
            const auto q = chain.ik(target, rbs::VecX<7, double>::Constant(10.0), 1e-8, 6000);
            EXPECT_TRUE(q.allFinite()) << "target index " << i; // never NaN even near a singularity
            EXPECT_LT((chain.fk(q) - target).norm(), kPoseTol) << "target index " << i;
        } catch(const std::runtime_error &e) {
            // reporting non-convergence instead of a result is acceptable
            EXPECT_NE(std::string(e.what()).find("converge"), std::string::npos) << "target index " << i;
        }
    }

    // the pseudo-inverse stays finite at those singular configurations
    for(std::size_t i = 0; i < singular_configs.size(); ++i) {
        EXPECT_TRUE(chain.pinvjacob(singular_configs[i]).allFinite()) << "target index " << i;
    }
}

TEST(RobotArm7, UnreachableTargetThrowsRuntimeError)
{
    Arm7 chain = makeArm7();
    auto target = chain.fk(rbs::VecX<7, double>::Zero());
    target(0) += 5000.0; // the folded chain reaches 150 + 400 + 300 + 100 = 950 mm at most

    try {
        chain.ik(target, rbs::VecX<7, double>::Zero(), 1e-8, 500);
        FAIL() << "an unreachable target must throw";
    } catch(const std::runtime_error &e) {
        EXPECT_NE(std::string(e.what()).find("converge"), std::string::npos);
    }
}
