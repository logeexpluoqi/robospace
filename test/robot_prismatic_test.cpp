/**
 * @file robot_prismatic_test.cpp
 * @brief Model specific tests for robots with prismatic (translating) joints:
 *        (a) a 3 axis cartesian gantry (3 prismatic joints, TASK_DIM == 3);
 *        (b) a 6-DOF "gantry + 3R wrist" (3 prismatic + 3 revolute joints, TASK_DIM == 6).
 *
 * ---------------------------------------------------------------------------------------
 * Final parameter tables (validated numerically, see the measured data below)
 * ---------------------------------------------------------------------------------------
 * (a) GantryG3P, task = position [x, y, z]
 *     name | alpha | a | d | theta | offset | qlim       | type
 *     P1   |   0   | 0 | 0 |   0   |   0    | [-500,500] | PRISMATIC
 *     P2   |  90   | 0 | 0 |  90   |   0    | [-500,500] | PRISMATIC
 *     P3   |  90   | 0 | 0 |   0   |   0    | [-500,500] | PRISMATIC
 *     The three translation axes come out as z, -y and x of the base frame, i.e. mutually
 *     orthogonal. Note that a non-zero constant theta on P2 is REQUIRED: the direction of a
 *     prismatic axis only depends on the accumulated Rx(alpha) / Rz(theta) rotations, and a
 *     chain of pure Rx(alpha) rotations keeps every axis in the {z, y} plane, which caps the
 *     rank at 2. With alpha = {0, 90, -90} (the naive choice) the measured rank is 2 and the
 *     third column duplicates the first one.
 *
 * (b) GantryG3R, task = full pose [x, y, z, rx, ry, rz]
 *     name | alpha | a | d   | theta | offset | qlim       | type
 *     P1   |   0   | 0 | 0   |   0   |   0    | [-500,500] | PRISMATIC
 *     P2   |  90   | 0 | 0   |  90   |   0    | [-500,500] | PRISMATIC
 *     P3   |  90   | 0 | 0   |   0   |   0    | [-500,500] | PRISMATIC
 *     R1   |   0   | 0 | 100 |   0   |   0    | [-360,360] | REVOLUTE
 *     R2   |  90   | 0 | 0   |   0   |   0    | [-360,360] | REVOLUTE
 *     R3   | -90   | 0 | 200 |   0   |   0    | [-360,360] | REVOLUTE
 *
 * ---------------------------------------------------------------------------------------
 * Measured data (recorded for review)
 * ---------------------------------------------------------------------------------------
 * (a) rank(J) == 3 at every sampled configuration; J is CONSTANT (|J(q1) - J(q2)| == 0) and
 *     orthonormal (|J^T J - I| = 1.5e-16); position IK from a zero guess: max error 1e-12 mm.
 * (b) rank(J) == 6 at generic configurations; prismatic columns have |Jv| == 1 and Jw == 0,
 *     revolute columns have |Jw| == 1 (|Jv| = 141.4 / 200.0 / 0.0 for R1 / R2 / R3 at
 *     q = {100, 20, -30, 25, 45, -60}); pose IK from a zero guess, 8 seeds: max error 6e-11.
 *     As for any wrist, the revolute axes are dependent when the middle wrist joint sits at a
 *     multiple of 180 deg (rank 5 there); the tests below use generic configurations.
 * (c) offset semantics: adding an offset o to every prismatic link makes the zero-joint pose
 *     equal to the original pose at q = o, and raising d by c equals shifting q by c
 *     (both differences measured as exactly 0).
 * (d) limits: for qlim = [0, 500], q = 400 and q = 500 are accepted while q = 600 and q = -1
 *     throw std::invalid_argument; no angle wrapping is applied (a revolute joint limited to
 *     +-180 rejects 200 instead of folding it back).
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
    using Gantry3P = rbs::RoboChain<3, 3, double, AngleUnit::DEG>;
    using Gantry3R = rbs::RoboChain<6, 6, double, AngleUnit::DEG>;

    constexpr double kPoseTol = 1e-6;

    std::vector<rbs::RoboLink<double>> gantryLinks()
    {
        return {
            { "P1", 0.0, 0.0, 0.0, 0.0, 0.0, { -500, 500 }, JointType::PRISMATIC },
            { "P2", 90.0, 0.0, 0.0, 90.0, 0.0, { -500, 500 }, JointType::PRISMATIC },
            { "P3", 90.0, 0.0, 0.0, 0.0, 0.0, { -500, 500 }, JointType::PRISMATIC },
        };
    }

    std::vector<rbs::RoboLink<double>> gantry3rLinks()
    {
        return {
            { "P1", 0.0, 0.0, 0.0, 0.0, 0.0, { -500, 500 }, JointType::PRISMATIC },
            { "P2", 90.0, 0.0, 0.0, 90.0, 0.0, { -500, 500 }, JointType::PRISMATIC },
            { "P3", 90.0, 0.0, 0.0, 0.0, 0.0, { -500, 500 }, JointType::PRISMATIC },
            { "R1", 0.0, 0.0, 100.0, 0.0, 0.0, { -360, 360 }, JointType::REVOLUTE },
            { "R2", 90.0, 0.0, 0.0, 0.0, 0.0, { -360, 360 }, JointType::REVOLUTE },
            { "R3", -90.0, 0.0, 200.0, 0.0, 0.0, { -360, 360 }, JointType::REVOLUTE },
        };
    }

    Gantry3P makeGantry3P()
    {
        return Gantry3P("gantry3p", gantryLinks());
    }

    Gantry3R makeGantry3R()
    {
        return Gantry3R("gantry3r", gantry3rLinks());
    }
} // namespace

/* ------------------------------------------------------------ (a) cartesian gantry */

TEST(RobotPrismatic, GantryForwardKinematicsMatchesIndependentReference)
{
    Gantry3P chain = makeGantry3P();
    const auto links = gantryLinks();

    for(unsigned seed = 1; seed <= 6; ++seed) {
        const rbs::VecX<3, double> q = robospace_test::randomJoints<rbs::VecX<3, double>>(3, 400.0, seed);
        const Eigen::Matrix4d expected = robospace_test::ref_fk(links, q);

        EXPECT_TRUE(chain.tr(q).isApprox(expected, 1e-9)) << "seed=" << seed;
        EXPECT_TRUE(robospace_test::pose2tformDeg(chain.fk(q)).isApprox(expected, 1e-9)) << "seed=" << seed;
    }
}

TEST(RobotPrismatic, GantryJacobianIsConstantAndOrthonormal)
{
    Gantry3P chain = makeGantry3P();

    const rbs::VecX<3, double> qa = { 10.0, 20.0, 30.0 };
    const rbs::VecX<3, double> qb = { -100.0, 400.0, -200.0 };
    const auto Ja = chain.jacob(qa);
    const auto Jb = chain.jacob(qb);

    EXPECT_EQ(Ja.rows(), 3);
    EXPECT_EQ(Ja.cols(), 3);

    // pure translation: the three columns are the (constant) unit translation axes
    for(int i = 0; i < 3; ++i) {
        EXPECT_NEAR(Ja.col(i).norm(), 1.0, 1e-12) << "column " << i;
    }
    // ... and they are mutually orthogonal, so J^T J is the identity
    EXPECT_LT((Ja.transpose() * Ja - Eigen::Matrix3d::Identity()).norm(), 1e-12);
    // the gantry Jacobian does not depend on the configuration
    EXPECT_TRUE(Ja.isApprox(Jb, 1e-12));

    EXPECT_EQ(rbs::rank(Ja), 3); // measured: 3
    EXPECT_TRUE(chain.pinvjacob(qb).allFinite());
}

TEST(RobotPrismatic, GantryJacobianMatchesFiniteDifferences)
{
    Gantry3P chain = makeGantry3P();

    for(unsigned seed = 11; seed <= 13; ++seed) {
        const rbs::VecX<3, double> q = robospace_test::randomJoints<rbs::VecX<3, double>>(3, 400.0, seed);
        const auto Jn = robospace_test::numericJacobian(chain, q);
        // the prismatic columns are per mm, so the numeric derivative matches directly
        EXPECT_TRUE(chain.jacob(q).isApprox(Jn.topRows(3), 1e-6)) << "seed=" << seed;
        // no angular velocity is produced by a prismatic joint
        EXPECT_LT(Jn.bottomRows(3).norm(), 1e-6) << "seed=" << seed;
    }
}

TEST(RobotPrismatic, GantryJointValueIsAMillimetreTranslation)
{
    Gantry3P chain = makeGantry3P();

    const Eigen::Vector3d p0 = chain.fk(rbs::VecX<3, double>::Zero()).head<3>();
    EXPECT_LT(p0.norm(), 1e-9); // the zero configuration puts the tip at the base origin

    const Eigen::Vector3d p1 = chain.fk(rbs::VecX<3, double>{ 100.0, 0.0, 0.0 }).head<3>();
    const Eigen::Vector3d p2 = chain.fk(rbs::VecX<3, double>{ 0.0, 100.0, 0.0 }).head<3>();
    const Eigen::Vector3d p3 = chain.fk(rbs::VecX<3, double>{ 0.0, 0.0, 100.0 }).head<3>();

    // measured axes: q1 -> +z, q2 -> -y, q3 -> +x, one millimetre per unit
    EXPECT_TRUE((p1 - p0).isApprox(Eigen::Vector3d(0.0, 0.0, 100.0), 1e-9));
    EXPECT_TRUE((p2 - p0).isApprox(Eigen::Vector3d(0.0, -100.0, 0.0), 1e-9));
    EXPECT_TRUE((p3 - p0).isApprox(Eigen::Vector3d(100.0, 0.0, 0.0), 1e-9));
}

TEST(RobotPrismatic, GantryPositionInverseKinematicsConverges)
{
    Gantry3P chain = makeGantry3P();

    for(unsigned seed = 301; seed <= 306; ++seed) {
        const auto q_target = robospace_test::randomJoints<rbs::VecX<3, double>>(3, 400.0, seed);
        const Eigen::Vector3d target = chain.fk(q_target).head<3>();
        const auto q0 = robospace_test::randomJoints<rbs::VecX<3, double>>(3, 400.0, seed + 1000);

        const auto q = chain.ik(target, q0, 1e-8, 4000);
        EXPECT_LT((chain.fk(q).head<3>() - target).norm(), kPoseTol) << "seed=" << seed;

        for(int i = 0; i < 3; ++i) {
            const auto lim = chain.links()[static_cast<std::size_t>(i)].qlim();
            EXPECT_GE(q(i), lim(0)) << "joint " << i;
            EXPECT_LE(q(i), lim(1)) << "joint " << i;
        }
    }
}

/* ------------------------------------------------------------ (b) gantry + 3R wrist */

TEST(RobotPrismatic, Gantry3RJacobianColumnsSplitByJointType)
{
    Gantry3R chain = makeGantry3R();
    const rbs::VecX<6, double> q = { 100.0, 20.0, -30.0, 25.0, 45.0, -60.0 };
    const auto J = chain.jacob(q);

    // prismatic columns: unit linear part along the axis, no angular part
    for(int i = 0; i < 3; ++i) {
        EXPECT_NEAR(J.block(0, i, 3, 1).norm(), 1.0, 1e-9) << "column " << i;
        EXPECT_LT(J.block(3, i, 3, 1).norm(), 1e-9) << "column " << i;
    }
    // revolute columns: unit angular part, and a non-zero linear part except for the last joint
    for(int i = 3; i < 6; ++i) {
        EXPECT_NEAR(J.block(3, i, 3, 1).norm(), 1.0, 1e-9) << "column " << i;
    }
    EXPECT_GT(J.block(0, 3, 3, 1).norm(), 1.0); // measured 141.4
    EXPECT_GT(J.block(0, 4, 3, 1).norm(), 1.0); // measured 200.0
    // the last revolute joint turns about an axis through the tip, so it cannot translate it
    EXPECT_LT(J.block(0, 5, 3, 1).norm(), 1e-9);

    EXPECT_EQ(rbs::rank(J), 6); // measured: 6
}

TEST(RobotPrismatic, Gantry3RJacobianIsFullRankAtGenericConfigurations)
{
    Gantry3R chain = makeGantry3R();

    int min_rank = 6;
    for(unsigned seed = 1; seed <= 20; ++seed) {
        rbs::VecX<6, double> q = robospace_test::randomJoints<rbs::VecX<6, double>>(6, 150.0, seed);
        for(int i = 0; i < 3; ++i) {
            q(i) *= 2.0; // keep the prismatic samples inside +-300 mm
        }
        min_rank = std::min(min_rank, rbs::rank(chain.jacob(q)));
    }
    EXPECT_EQ(min_rank, 6); // measured: 6 for all 20 samples

    // the wrist loses one degree of freedom when the middle wrist joint is at a multiple of
    // 180 deg (a generic wrist singularity); the Jacobian stays finite there
    const rbs::VecX<6, double> singular = { 100.0, 20.0, -30.0, 25.0, 0.0, -60.0 };
    EXPECT_EQ(rbs::rank(chain.jacob(singular)), 5);
    EXPECT_TRUE(chain.jacob(singular).allFinite());
    EXPECT_TRUE(chain.pinvjacob(singular).allFinite());
}

TEST(RobotPrismatic, Gantry3RJacobianMatchesFiniteDifferences)
{
    Gantry3R chain = makeGantry3R();

    for(unsigned seed = 21; seed <= 24; ++seed) {
        rbs::VecX<6, double> q = robospace_test::randomJoints<rbs::VecX<6, double>>(6, 150.0, seed);
        for(int i = 0; i < 3; ++i) {
            q(i) *= 2.0;
        }
        const auto Ja = chain.jacob(q);
        const auto Jn = robospace_test::numericJacobian(chain, q);
        EXPECT_TRUE(Ja.isApprox(Jn, 1e-5)) << "seed=" << seed;
    }
}

TEST(RobotPrismatic, Gantry3RPoseInverseKinematicsConverges)
{
    Gantry3R chain = makeGantry3R();

    for(unsigned seed = 401; seed <= 408; ++seed) {
        rbs::VecX<6, double> q_target = robospace_test::randomJoints<rbs::VecX<6, double>>(6, 150.0, seed);
        for(int i = 0; i < 3; ++i) {
            q_target(i) *= 2.0;
        }
        const auto target = chain.fk(q_target);

        const auto q_zero = chain.ik(target, rbs::VecX<6, double>::Zero(), 1e-8, 6000);
        EXPECT_LT((chain.fk(q_zero) - target).norm(), kPoseTol) << "seed=" << seed;

        const auto q_rand = chain.ik(target, rbs::VecX<6, double>::Constant(30.0), 1e-8, 6000);
        EXPECT_LT((chain.fk(q_rand) - target).norm(), kPoseTol) << "seed=" << seed;

        for(int i = 0; i < 6; ++i) {
            const auto lim = chain.links()[static_cast<std::size_t>(i)].qlim();
            EXPECT_GE(q_zero(i), lim(0)) << "joint " << i;
            EXPECT_LE(q_zero(i), lim(1)) << "joint " << i;
        }
    }
}

/* ------------------------------------------------------------ prismatic d / offset semantics */

TEST(RobotPrismatic, OffsetAndDConstantShiftThePrismaticJointValue)
{
    Gantry3P reference = makeGantry3P();

    // a zero offset on a prismatic link adds to the joint value: the zero-joint pose of the
    // shifted model equals the original pose at q = offset
    auto shifted = gantryLinks();
    for(auto &link : shifted) {
        link.offset(17.0);
    }
    Gantry3P with_offset("gantry-offset", shifted);
    EXPECT_TRUE(with_offset.tr(rbs::VecX<3, double>::Zero()).isApprox(
                        reference.tr(rbs::VecX<3, double>::Constant(17.0)), 1e-12));
    // offsets and joint values compensate each other
    EXPECT_TRUE(with_offset.tr(rbs::VecX<3, double>::Constant(23.0)).isApprox(
                        reference.tr(rbs::VecX<3, double>::Constant(40.0)), 1e-12));

    // the DH d constant of a prismatic link is also a pure translation bias along the axis
    auto longer = gantryLinks();
    longer[0].create("P1", 0.0, 0.0, 50.0, 0.0, 0.0, { -1000, 1000 }, JointType::PRISMATIC);
    Gantry3P with_d("gantry-d", longer);
    EXPECT_TRUE(with_d.tr(rbs::VecX<3, double>::Zero()).isApprox(
                        reference.tr(rbs::VecX<3, double>{ 50.0, 0.0, 0.0 }), 1e-12));
}

TEST(RobotPrismatic, PrismaticLimitsAreStrictAndNeverWrapped)
{
    auto links = gantryLinks();
    for(auto &link : links) {
        link.qlim({ 0.0, 500.0 });
    }
    Gantry3P chain("gantry-limited", links);

    // in range values are accepted, including the boundaries
    EXPECT_NO_THROW(chain.fk(rbs::VecX<3, double>{ 400.0, 250.0, 0.0 }));
    EXPECT_NO_THROW(chain.fk(rbs::VecX<3, double>{ 0.0, 500.0, 500.0 }));

    // a prismatic joint value is a length, it is never folded back modulo anything
    EXPECT_THROW(chain.fk(rbs::VecX<3, double>{ 600.0, 0.0, 0.0 }), std::invalid_argument);
    EXPECT_THROW(chain.fk(rbs::VecX<3, double>{ -1.0, 0.0, 0.0 }), std::invalid_argument);
    EXPECT_THROW(chain.jacob(rbs::VecX<3, double>{ 0.0, 501.0, 0.0 }), std::invalid_argument);
    EXPECT_THROW(chain.ik(rbs::VecX<3, double>{ 0.0, 0.0, 0.0 }, rbs::VecX<3, double>{ 600.0, 0.0, 0.0 }),
                 std::invalid_argument);

    // revolute joints are strict too: no angle wrapping is applied
    const std::vector<rbs::RoboLink<double>> revolute = {
        { "R1", 0.0, 0.0, 100.0, 0.0, 0.0, { -180, 180 }, JointType::REVOLUTE },
    };
    rbs::RoboChain<3, 1, double, AngleUnit::DEG> rchain("revolute", revolute);
    EXPECT_THROW(rchain.fk(rbs::VecX<1, double>{ 200.0 }), std::invalid_argument);
    EXPECT_NO_THROW(rchain.fk(rbs::VecX<1, double>{ -180.0 }));
}
