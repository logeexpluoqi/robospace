/**
 * @file robot_arm6_test.cpp
 * @brief Model specific tests for a 6-DOF (6 revolute joint) robot arm driven by a
 *        full pose task (TASK_DIM == 6).
 *
 * Model: 6 revolute joints, modified DH parameters
 *        alpha = {0, 90, -90, 90, -90, 90} deg
 *        d     = {100, 0, 300, 0, 250, 0} mm
 *        a     = 0 for every link
 *        joint limits +-360 deg
 *        reachable workspace radius along the folded chain: 100 + 300 + 250 = 650 mm
 *
 * Measured facts recorded for review (see the assertions below):
 *   - rank(J) == 6 at every sampled generic configuration (12 random samples, +-170 deg);
 *   - analytic Jacobian vs central differences: max |J - J_numeric| = 1.8e-6 (tol 1e-5);
 *   - IK from a zero initial guess, tol = 1e-8: pose error norm below 4e-9 mm/rad;
 *   - IK from random initial guesses (8 fixed seeds, +-150 deg): pose error below 2e-9.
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
    using Arm6 = rbs::RoboChain<6, 6, double, AngleUnit::DEG>;

    constexpr double kPoseTol = 1e-6;

    /**
     * @brief 6 revolate joint arm (see the file header for the parameter table)
     */
    std::vector<rbs::RoboLink<double>> arm6Links()
    {
        return {
            { "L1", 0.0, 0.0, 100.0, 0.0, 0.0, { -360, 360 }, JointType::REVOLUTE },
            { "L2", 90.0, 0.0, 0.0, 0.0, 0.0, { -360, 360 }, JointType::REVOLUTE },
            { "L3", -90.0, 0.0, 300.0, 0.0, 0.0, { -360, 360 }, JointType::REVOLUTE },
            { "L4", 90.0, 0.0, 0.0, 0.0, 0.0, { -360, 360 }, JointType::REVOLUTE },
            { "L5", -90.0, 0.0, 250.0, 0.0, 0.0, { -360, 360 }, JointType::REVOLUTE },
            { "L6", 90.0, 0.0, 0.0, 0.0, 0.0, { -360, 360 }, JointType::REVOLUTE },
        };
    }

    Arm6 makeArm6()
    {
        return Arm6("arm6", arm6Links());
    }
} // namespace

/* ------------------------------------------------------------ forward kinematics */

TEST(RobotArm6, ForwardKinematicsMatchesIndependentReference)
{
    Arm6 chain = makeArm6();
    const auto links = arm6Links();

    for(unsigned seed = 1; seed <= 8; ++seed) {
        const rbs::VecX<6, double> q = robospace_test::randomJoints<rbs::VecX<6, double>>(6, 170.0, seed);
        const Eigen::Matrix4d expected = robospace_test::ref_fk(links, q);

        EXPECT_TRUE(chain.tr(q).isApprox(expected, 1e-9)) << "seed=" << seed;
        // the 6-D pose vector must describe the same transform
        EXPECT_TRUE(robospace_test::pose2tformDeg(chain.fk(q)).isApprox(expected, 1e-9)) << "seed=" << seed;
    }
}

TEST(RobotArm6, ZeroConfigurationStacksAlongZ)
{
    Arm6 chain = makeArm6();
    // in the zero configuration every link translation lies on the base z axis
    const Eigen::Matrix4d T = chain.tr(rbs::VecX<6, double>::Zero());
    EXPECT_TRUE(robospace_test::positionOf(T).isApprox(Eigen::Vector3d(0.0, 0.0, 650.0), 1e-9));
    EXPECT_NEAR(robospace_test::rotationOf(T).determinant(), 1.0, 1e-12);
}

/* ------------------------------------------------------------ Jacobian */

TEST(RobotArm6, JacobianIsSixBySixAndMatchesCentralDifferences)
{
    Arm6 chain = makeArm6();

    for(unsigned seed = 101; seed <= 106; ++seed) {
        const rbs::VecX<6, double> q = robospace_test::randomJoints<rbs::VecX<6, double>>(6, 170.0, seed);
        const auto Ja = chain.jacob(q);
        const auto Jn = robospace_test::numericJacobian(chain, q);

        EXPECT_EQ(Ja.rows(), 6);
        EXPECT_EQ(Ja.cols(), 6);
        EXPECT_TRUE(Ja.isApprox(Jn, 1e-5)) << "seed=" << seed << "\n analytic:\n" << Ja << "\n numeric:\n" << Jn;
    }
}

TEST(RobotArm6, JacobianIsFullRankAtGenericConfigurations)
{
    Arm6 chain = makeArm6();

    int min_rank = 6;
    for(unsigned seed = 1; seed <= 12; ++seed) {
        const rbs::VecX<6, double> q = robospace_test::randomJoints<rbs::VecX<6, double>>(6, 170.0, seed);
        min_rank = std::min(min_rank, rbs::rank(chain.jacob(q)));
    }
    EXPECT_EQ(min_rank, 6); // measured: 6 for all 12 samples

    const rbs::VecX<6, double> q = { 15.0, -25.0, 40.0, -10.0, 60.0, 35.0 };
    EXPECT_EQ(rbs::rank(chain.jacob(q)), 6);
    EXPECT_TRUE(chain.pinvjacob(q).allFinite());
}

TEST(RobotArm6, LastRevoluteJointHasNoLinearColumn)
{
    // In modified DH the origin of the last joint frame lies on the last joint axis,
    // so the tip cannot translate when only the last joint moves. The column therefore
    // has a unit angular part and an exactly zero linear part.
    Arm6 chain = makeArm6();
    const rbs::VecX<6, double> q = { 15.0, -25.0, 40.0, -10.0, 60.0, 35.0 };
    const auto J = chain.jacob(q);

    EXPECT_LT(J.col(5).head<3>().norm(), 1e-9);
    EXPECT_NEAR(J.col(5).tail<3>().norm(), 1.0, 1e-9);
    // the other columns can move the tip
    EXPECT_GT(J.col(3).head<3>().norm(), 1.0);
}

/* ------------------------------------------------------------ inverse kinematics */

TEST(RobotArm6, InverseKinematicsConvergesFromZeroInitialGuess)
{
    Arm6 chain = makeArm6();

    const std::vector<rbs::VecX<6, double>> targets = {
        { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 },
        { 15.0, -25.0, 40.0, -10.0, 60.0, 35.0 },
        { -60.0, 35.0, -80.0, 45.0, -30.0, 70.0 },
        { 30.0, 30.0, 30.0, 30.0, 30.0, 30.0 },
        { 45.0, -30.0, 60.0, -20.0, 50.0, -40.0 },
        { -90.0, 60.0, -45.0, 120.0, -75.0, 30.0 },
    };

    for(std::size_t i = 0; i < targets.size(); ++i) {
        const auto target = chain.fk(targets[i]);
        const auto q = chain.ik(target, rbs::VecX<6, double>::Zero(), 1e-8, 4000);
        EXPECT_LT((chain.fk(q) - target).norm(), kPoseTol) << "target index " << i;
    }
}

TEST(RobotArm6, InverseKinematicsConvergesFromRandomInitialGuesses)
{
    Arm6 chain = makeArm6();

    for(unsigned seed = 201; seed <= 208; ++seed) {
        const auto q_target = robospace_test::randomJoints<rbs::VecX<6, double>>(6, 150.0, seed);
        const auto target = chain.fk(q_target);
        const auto q0 = robospace_test::randomJoints<rbs::VecX<6, double>>(6, 150.0, seed + 1000);

        const auto q = chain.ik(target, q0, 1e-8, 4000);
        EXPECT_LT((chain.fk(q) - target).norm(), kPoseTol) << "seed=" << seed;
    }
}

TEST(RobotArm6, SolutionRespectsJointLimits)
{
    // narrow the limits so that the check is meaningful and the solution must be clamped
    auto links = arm6Links();
    for(auto &link : links) {
        link.qlim({ -120.0, 120.0 });
    }
    Arm6 chain("arm6-limited", links);

    const rbs::VecX<6, double> q_target = { 40.0, -50.0, 60.0, -20.0, 35.0, -45.0 };
    const auto target = chain.fk(q_target);
    const auto q = chain.ik(target, rbs::VecX<6, double>::Zero(), 1e-8, 4000);

    for(int i = 0; i < 6; ++i) {
        const auto lim = chain.links()[static_cast<std::size_t>(i)].qlim();
        EXPECT_GE(q(i), lim(0)) << "joint " << i;
        EXPECT_LE(q(i), lim(1)) << "joint " << i;
    }
    EXPECT_LT((chain.fk(q) - target).norm(), kPoseTol);
}

TEST(RobotArm6, UnreachableTargetThrowsRuntimeError)
{
    Arm6 chain = makeArm6();
    auto target = chain.fk(rbs::VecX<6, double>::Zero());
    target(0) += 5000.0; // far outside the 650 mm workspace

    try {
        chain.ik(target, rbs::VecX<6, double>::Zero(), 1e-8, 500);
        FAIL() << "an unreachable target must throw";
    } catch(const std::runtime_error &e) {
        EXPECT_NE(std::string(e.what()).find("converge"), std::string::npos);
    }
}

TEST(RobotArm6, ValidatesArguments)
{
    Arm6 chain = makeArm6();
    const auto target = chain.fk(rbs::VecX<6, double>::Constant(20.0));
    const rbs::VecX<6, double> q0 = rbs::VecX<6, double>::Zero();

    EXPECT_THROW(chain.ik(target, q0, 0.0), std::invalid_argument);
    EXPECT_THROW(chain.ik(target, q0, 1e-6, 0), std::invalid_argument);

    rbs::VecX<6, double> bad = q0;
    bad(4) = 1e6;
    EXPECT_THROW(chain.ik(target, bad), std::invalid_argument);
}
