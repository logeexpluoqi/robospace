/**
 * @file ik_test.cpp
 * @brief Inverse kinematics tests: convergence on reachable targets, redundancy,
 *        joint limit constraints, argument validation, failure modes and the
 *        dimensional consistency of the task error.
 */

#include <gmock/gmock.h>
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
    using Chain7 = robospace_test::Chain7;

    constexpr double kTol = 1e-6;

    Chain7 makeChain()
    {
        return Chain7("xbot", robospace_test::xbot7Links());
    }

    // target pose -> joint solution -> pose error
    double solveAndMeasure(Chain7 &chain, const rbs::VecX<7, double> &q_target, double tol, int max_iter)
    {
        const auto target = chain.fk(q_target);
        const auto q = chain.ik(target, rbs::VecX<7, double>::Zero(), tol, max_iter);
        return (chain.fk(q) - target).norm();
    }
} // namespace

/* ------------------------------------------------------------ convergence */

TEST(InverseKinematics, ConvergesForReachableTargets)
{
    Chain7 chain = makeChain();

    const std::vector<rbs::VecX<7, double>> targets = {
        { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 },
        { 15.0, -25.0, 40.0, -10.0, 60.0, 35.0, -5.0 },
        { -60.0, 35.0, -80.0, 45.0, -30.0, 70.0, 20.0 },
        { 30.0, 30.0, 30.0, 30.0, 30.0, 30.0, 30.0 },
        { 120.0, -150.0, 90.0, 170.0, -60.0, 45.0, 100.0 }, // large orientation error
        { 179.0, -179.0, 179.0, 179.0, -179.0, 179.0, -179.0 },
    };

    for(std::size_t i = 0; i < targets.size(); ++i) {
        EXPECT_LT(solveAndMeasure(chain, targets[i], 1e-8, 4000), kTol) << "target index " << i;
    }
}

TEST(InverseKinematics, ConvergesFromRandomInitialGuesses)
{
    Chain7 chain = makeChain();

    for(unsigned seed = 201; seed <= 208; ++seed) {
        const auto q_target = robospace_test::randomJoints<rbs::VecX<7, double>>(7, 150.0, seed);
        const auto target = chain.fk(q_target);
        const auto q0 = robospace_test::randomJoints<rbs::VecX<7, double>>(7, 150.0, seed + 1000);

        const auto q = chain.ik(target, q0, 1e-8, 4000);
        EXPECT_LT((chain.fk(q) - target).norm(), kTol) << "seed=" << seed;
    }
}

TEST(InverseKinematics, ConvergesWithRadianUnitChain)
{
    std::vector<rbs::RoboLink<double, AngleUnit::RAD>> links;
    for(const auto &l : robospace_test::xbot7Links()) {
        links.push_back({ l.name(), l.alpha(AngleUnit::DEG), l.a(), l.d(), l.theta(AngleUnit::DEG),
                          l.offset(AngleUnit::DEG), l.qlim(AngleUnit::DEG), l.jtype() });
    }
    rbs::RoboChain<6, 7, double, AngleUnit::RAD> chain("rad", links);

    rbs::VecX<7, double> q_target = rbs::deg2rad<7, double>(
            rbs::VecX<7, double>{ 20.0, -30.0, 45.0, -60.0, 75.0, -90.0, 15.0 });
    const auto target = chain.fk(q_target);
    const auto q = chain.ik(target, rbs::VecX<7, double>::Zero(), 1e-8, 4000);
    EXPECT_LT((chain.fk(q) - target).norm(), kTol);
    // the solution must respect the limits
    for(int i = 0; i < 7; ++i) {
        EXPECT_GE(q(i), chain.links()[static_cast<std::size_t>(i)].qlim()(0));
        EXPECT_LE(q(i), chain.links()[static_cast<std::size_t>(i)].qlim()(1));
    }

    // joint state and offset access on a radian chain
    chain.joints(q);
    EXPECT_TRUE(chain.joints().isApprox(q, 1e-12));
    chain.offsets(rbs::VecX<7, double>::Constant(rbs::deg2rad(5.0)));
    EXPECT_NEAR(chain.offsets()(0), rbs::deg2rad(5.0), 1e-12);
    EXPECT_NEAR(chain.links()[0].offset(AngleUnit::DEG), 5.0, 1e-9);
}

TEST(InverseKinematics, SolutionRespectsJointLimits)
{
    auto links = robospace_test::xbot7Links();
    for(auto &l : links) {
        l.qlim({ -60.0, 60.0 });
    }
    Chain7 chain("limited", links);

    const rbs::VecX<7, double> q_target = { 30.0, -20.0, 40.0, -10.0, 25.0, -35.0, 15.0 };
    const auto target = chain.fk(q_target);
    const auto q = chain.ik(target, rbs::VecX<7, double>::Zero(), 1e-8, 4000);

    for(int i = 0; i < 7; ++i) {
        EXPECT_GE(q(i), -60.0) << "joint " << i;
        EXPECT_LE(q(i), 60.0) << "joint " << i;
    }
    EXPECT_LT((chain.fk(q) - target).norm(), kTol);
}

TEST(InverseKinematics, RedundantRobotFindsSomeSolutionNotNecessarilyTheSeed)
{
    // 7 joints for a 6-D pose: the solution is not unique, only the pose must match
    Chain7 chain = makeChain();
    const rbs::VecX<7, double> q_target = { 25.0, 15.0, -35.0, 45.0, -55.0, 65.0, -75.0 };
    const auto target = chain.fk(q_target);
    const auto q = chain.ik(target, rbs::VecX<7, double>::Zero(), 1e-8, 4000);
    EXPECT_LT((chain.fk(q) - target).norm(), kTol);
    EXPECT_GT((q - q_target).norm(), 0.0); // in general different from the configuration used to build the target
}

TEST(InverseKinematics, RespectsTargetEulerOrder)
{
    Chain7 chain = makeChain();
    const rbs::VecX<7, double> q_target = { 10.0, -20.0, 30.0, -40.0, 50.0, -60.0, 70.0 };

    for(const char *order : { "ZYX", "XYZ", "YXZ", "YZX", "XZY", "ZXY" }) {
        const auto target = chain.fk(q_target, false, order);
        const auto q = chain.ik(target, rbs::VecX<7, double>::Zero(), 1e-8, 4000, order);
        EXPECT_LT((chain.fk(q, false, order) - target).norm(), kTol) << "order=" << order;
    }
}

/* ------------------------------------------------------------ failure modes */

TEST(InverseKinematics, UnreachableTargetThrowsRuntimeError)
{
    Chain7 chain = makeChain();
    auto target = chain.fk(rbs::VecX<7, double>::Zero());
    target(0) += 5000.0; // far outside the workspace

    try {
        chain.ik(target, rbs::VecX<7, double>::Zero(), 1e-8, 500);
        FAIL() << "an unreachable target must throw";
    } catch(const std::runtime_error &e) {
        EXPECT_THAT(std::string(e.what()), ::testing::HasSubstr("converge"));
        EXPECT_THAT(std::string(e.what()), ::testing::HasSubstr("error norm"));
    }
}

TEST(InverseKinematics, TargetBlockedByJointLimitsThrows)
{
    auto links = robospace_test::xbot7Links();
    for(auto &l : links) {
        l.qlim({ -1.0, 1.0 }); // very narrow range of motion
    }
    Chain7 chain("tiny", links);

    auto target = chain.fk(rbs::VecX<7, double>::Zero());
    target(0) += 100.0;
    EXPECT_THROW(chain.ik(target, rbs::VecX<7, double>::Zero(), 1e-10, 500), std::runtime_error);
}

TEST(InverseKinematics, SingleJointStallsAgainstItsLimit)
{
    // A single joint rotating about z. The target pose comes from a model with the same
    // structure but wider limits (30 deg) while the limited model only allows +-1 deg:
    // once the joint saturates the error cannot decrease, and the iteration must report
    // non-convergence instead of spinning until max_iter
    const std::vector<rbs::RoboLink<double>> wide = {
        { "J1", 0.0, 0.0, 100.0, 0.0, 0.0, { -180.0, 180.0 }, JointType::REVOLUTE },
    };
    rbs::RoboChain<6, 1, double, AngleUnit::DEG> reference("wide", wide);
    const auto target = reference.fk(rbs::VecX<1, double>{ 30.0 });

    const std::vector<rbs::RoboLink<double>> narrow = {
        { "J1", 0.0, 0.0, 100.0, 0.0, 0.0, { -1.0, 1.0 }, JointType::REVOLUTE },
    };
    rbs::RoboChain<6, 1, double, AngleUnit::DEG> chain("narrow", narrow);

    try {
        chain.ik(target, rbs::VecX<1, double>::Zero(), 1e-9, 500);
        FAIL() << "a joint limit must cause a failure";
    } catch(const std::runtime_error &e) {
        EXPECT_THAT(std::string(e.what()), ::testing::HasSubstr("converge"));
    }
    // the target lies outside the reachable set, so the error cannot vanish
    EXPECT_GT((reference.fk(chain.joints()) - target).norm(), 0.1);
}

TEST(InverseKinematics, InsufficientIterationsThrows)
{
    Chain7 chain = makeChain();
    const rbs::VecX<7, double> q_target = { 60.0, -60.0, 60.0, -60.0, 60.0, -60.0, 60.0 };
    const auto target = chain.fk(q_target);
    EXPECT_THROW(chain.ik(target, rbs::VecX<7, double>::Zero(), 1e-12, 1), std::runtime_error);
}

TEST(InverseKinematics, ValidatesArguments)
{
    Chain7 chain = makeChain();
    const auto target = chain.fk(rbs::VecX<7, double>::Zero());
    const rbs::VecX<7, double> q0 = rbs::VecX<7, double>::Zero();

    EXPECT_THROW(chain.ik(target, q0, 0.0), std::invalid_argument);
    EXPECT_THROW(chain.ik(target, q0, -1e-6), std::invalid_argument);
    EXPECT_THROW(chain.ik(target, q0, 1e-6, 0), std::invalid_argument);
    EXPECT_THROW(chain.ik(target, q0, 1e-6, -5), std::invalid_argument);

    rbs::VecX<7, double> bad_q0 = q0;
    bad_q0(2) = 1e6;
    EXPECT_THROW(chain.ik(target, bad_q0), std::invalid_argument);
}

/* ------------------------------------------------------------ state write-back & tolerance */

TEST(InverseKinematics, SetJointFlagWritesStateBack)
{
    Chain7 chain = makeChain();
    const rbs::VecX<7, double> q_target = { 12.0, -24.0, 36.0, -48.0, 60.0, -72.0, 84.0 };
    const auto target = chain.fk(q_target);

    const auto before = chain.joints();
    const auto q = chain.ik(target, 1e-8, 4000); // setj defaults to false
    EXPECT_TRUE(chain.joints().isApprox(before, 0.0));
    EXPECT_LT((chain.fk(q) - target).norm(), kTol);

    const auto q2 = chain.ik(target, 1e-8, 4000, true); // setj = true
    EXPECT_TRUE(chain.joints().isApprox(q2, 1e-12));

    // re-solving from the current state must barely move
    const auto q3 = chain.ik(target, 1e-10, 100);
    EXPECT_LT((q3 - q2).norm(), 1e-4);
}

TEST(InverseKinematics, ToleranceControlsAccuracy)
{
    Chain7 chain = makeChain();
    const rbs::VecX<7, double> q_target = { 40.0, -30.0, 20.0, -10.0, 50.0, -60.0, 70.0 };
    const auto target = chain.fk(q_target);

    const auto coarse = chain.ik(target, rbs::VecX<7, double>::Zero(), 1e-1, 4000);
    EXPECT_LT((chain.fk(coarse) - target).norm(), 1e-1);

    const auto fine = chain.ik(target, rbs::VecX<7, double>::Zero(), 1e-9, 4000);
    EXPECT_LT((chain.fk(fine) - target).norm(), 1e-6);
}

TEST(InverseKinematics, NearSingularTargetStillConverges)
{
    Chain7 chain = makeChain();
    // wrist joints near zero and a nearly stretched arm: close to a singularity
    const rbs::VecX<7, double> q_target = { 30.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
    const auto target = chain.fk(q_target);
    const auto q = chain.ik(target, rbs::VecX<7, double>::Zero(), 1e-8, 6000);
    EXPECT_LT((chain.fk(q) - target).norm(), kTol);
    EXPECT_TRUE(q.allFinite());
}

TEST(InverseKinematics, ErrorVectorMixesMillimetresAndRadians)
{
    // position error in mm and orientation error in rad share one norm: a tolerance of
    // 1e-6 forces both parts to be tiny
    Chain7 chain = makeChain();
    const rbs::VecX<7, double> q_target = { 5.0, -5.0, 5.0, -5.0, 5.0, -5.0, 5.0 };
    const auto target = chain.fk(q_target);
    const auto q = chain.ik(target, rbs::VecX<7, double>::Zero(), 1e-9, 4000);

    const auto T_target = rbs::trvec2tform<double, AngleUnit::DEG>(target);
    const auto T_sol = rbs::trvec2tform<double, AngleUnit::DEG>(chain.fk(q));
    EXPECT_LT((robospace_test::positionOf(T_target) - robospace_test::positionOf(T_sol)).norm(), 1e-5);
    EXPECT_LT((robospace_test::rotationOf(T_target) - robospace_test::rotationOf(T_sol)).norm(), 1e-7);
}
