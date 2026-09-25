/**
 * @file kinematics_test.cpp
 * @brief Numerical correctness tests for kinematics: comparison against closed form
 *        solutions and an independent reference implementation, finite-difference
 *        verification of the Jacobian, singularities and unit consistency.
 */

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "test_helpers.h"
#include "test_models.h"

namespace rbs = robospace;
using rbs::AngleUnit;
using rbs::JointType;

namespace {
    constexpr double kTol = 1e-9;

    /**
     * @brief Planar 3R arm (equivalent to a classic 2R planar arm under modified DH)
     *
     * links[0]: alpha=0, a=0   -> only establishes the z axis of the attitude
     * links[1]: alpha=0, a=L1  -> length of the first segment
     * links[2]: alpha=0, a=L2  -> length of the second segment
     * closed form tip position: p = (L1 cos q1 + L2 cos(q1+q2), L1 sin q1 + L2 sin(q1+q2), 0)
     */
    constexpr double kL1 = 100.0;
    constexpr double kL2 = 50.0;

    std::vector<rbs::RoboLink<double>> planarLinks()
    {
        return {
            { "P0", 0.0, 0.0, 0.0, 0.0, 0.0, { -360, 360 }, JointType::REVOLUTE },
            { "P1", 0.0, kL1, 0.0, 0.0, 0.0, { -360, 360 }, JointType::REVOLUTE },
            { "P2", 0.0, kL2, 0.0, 0.0, 0.0, { -360, 360 }, JointType::REVOLUTE },
        };
    }

    using PlanarChain = rbs::RoboChain<6, 3, double, AngleUnit::DEG>;
} // namespace

/* ------------------------------------------------------------ closed form comparison */

TEST(Kinematics, PlanarArmMatchesAnalyticSolution)
{
    PlanarChain chain("planar", planarLinks());

    for(double q1 : { 0.0, 30.0, -75.0, 120.0 }) {
        for(double q2 : { 0.0, 40.0, -110.0 }) {
            rbs::VecX<3, double> q = { q1, q2, 0.0 };
            const double r1 = rbs::deg2rad(q1);
            const double r12 = rbs::deg2rad(q1 + q2);

            const Eigen::Vector3d expect(kL1 * std::cos(r1) + kL2 * std::cos(r12),
                                         kL1 * std::sin(r1) + kL2 * std::sin(r12), 0.0);
            auto pose = chain.fk(q);
            EXPECT_TRUE(pose.head<3>().isApprox(expect, kTol)) << "q=(" << q1 << "," << q2 << ")";
            // the attitude is a rotation of q1+q2 about z
            EXPECT_NEAR(pose(5), std::fmod(q1 + q2 + 540.0, 360.0) - 180.0, 1e-9);
        }
    }
}

TEST(Kinematics, PlanarArmAnalyticJacobian)
{
    PlanarChain chain("planar", planarLinks());
    rbs::VecX<3, double> q = { 35.0, -50.0, 0.0 };
    const double r1 = rbs::deg2rad(35.0);
    const double r12 = rbs::deg2rad(-15.0);

    Eigen::Matrix<double, 6, 3> expect = Eigen::Matrix<double, 6, 3>::Zero();
    expect(0, 0) = -kL1 * std::sin(r1) - kL2 * std::sin(r12);
    expect(1, 0) = kL1 * std::cos(r1) + kL2 * std::cos(r12);
    expect(0, 1) = -kL2 * std::sin(r12);
    expect(1, 1) = kL2 * std::cos(r12);
    expect(2, 2) = 0.0; // the tip height does not depend on joint 3
    expect(5, 0) = 1.0; // all three joints contribute directly to the angular velocity about z
    expect(5, 1) = 1.0;
    expect(5, 2) = 1.0;

    EXPECT_TRUE(chain.jacob(q).isApprox(expect, 1e-9));
}

TEST(Kinematics, PlanarArmSingularityAtFullyExtended)
{
    PlanarChain chain("planar", planarLinks());
    rbs::VecX<3, double> outstretched = { 20.0, 0.0, 0.0 };
    // joint 2 and the tip are collinear here, losing one in-plane degree of freedom
    EXPECT_EQ(rbs::rank(chain.jacob(outstretched)), 2);
    EXPECT_TRUE(chain.jacob(outstretched).allFinite());
    // the pseudo-inverse stays finite at the singularity
    EXPECT_TRUE(chain.pinvjacob(outstretched).allFinite());

    rbs::VecX<3, double> generic = { 20.0, 40.0, 0.0 };
    EXPECT_EQ(rbs::rank(chain.jacob(generic)), 3);
}

TEST(Kinematics, PrismaticJointTranslatesAlongZAndHasUnitAxis)
{
    std::vector<rbs::RoboLink<double>> links;
    for(int i = 0; i < 6; ++i) {
        links.push_back({ "P", 0.0, 0.0, 0.0, 0.0, 0.0, { 0, 100 }, JointType::PRISMATIC });
    }
    rbs::RoboChain<6, 6, double, AngleUnit::DEG> chain("prismatic", links);

    rbs::VecX<6, double> q = rbs::VecX<6, double>::Zero();
    q(0) = 10.0;
    q(1) = 25.0;
    auto pose = chain.fk(q);
    EXPECT_TRUE(pose.head<3>().isApprox(Eigen::Vector3d(0, 0, 35.0), kTol));
    EXPECT_TRUE(pose.tail<3>().isApprox(Eigen::Vector3d::Zero(), kTol));

    auto J = chain.jacob(q);
    for(int i = 0; i < 6; ++i) {
        Eigen::Matrix<double, 6, 1> expect = Eigen::Matrix<double, 6, 1>::Zero();
        expect(2) = 1.0; // unit translation along z, no angular velocity
        EXPECT_TRUE(J.col(i).isApprox(expect, kTol)) << "column " << i;
    }
}

TEST(Kinematics, PrismaticJacobianColumnIsUnitAxisAnywhere)
{
    std::vector<rbs::RoboLink<double>> links = {
        { "R", 0.0, 0.0, 50.0, 0.0, 0.0, { -180, 180 }, JointType::REVOLUTE },
        { "P", 90.0, 0.0, 0.0, 0.0, 0.0, { 0, 200 }, JointType::PRISMATIC },
    };
    rbs::RoboChain<6, 2, double, AngleUnit::DEG> chain("mixed", links);
    rbs::VecX<2, double> q = { 45.0, 30.0 };
    auto J = chain.jacob(q);

    // prismatic column: unit linear part, zero angular part
    EXPECT_NEAR(J.col(1).head<3>().norm(), 1.0, kTol);
    EXPECT_TRUE(J.col(1).tail<3>().isApprox(Eigen::Vector3d::Zero(), kTol));
    // revolute column: unit angular part
    EXPECT_NEAR(J.col(0).tail<3>().norm(), 1.0, kTol);
}

/* ------------------------------------------------------------ independent reference comparison */

TEST(Kinematics, MatchesIndependentReferenceImplementation)
{
    robospace_test::Chain7 chain("xbot", robospace_test::xbot7Links());
    const auto links = robospace_test::xbot7Links();

    for(unsigned seed = 1; seed <= 8; ++seed) {
        rbs::VecX<7, double> q = robospace_test::randomJoints<rbs::VecX<7, double>>(7, 170.0, seed);
        const Eigen::Matrix4d expect = robospace_test::ref_fk(links, q);
        EXPECT_TRUE(chain.tr(q).isApprox(expect, 1e-9)) << "seed=" << seed;
        // the pose vector agrees with the transform matrix
        EXPECT_TRUE(robospace_test::pose2tformDeg(chain.fk(q)).isApprox(expect, 1e-9)) << "seed=" << seed;
    }
}

TEST(Kinematics, IdentityConfigurationIsAnalytic)
{
    robospace_test::Chain7 chain("xbot", robospace_test::xbot7Links());
    rbs::VecX<7, double> q = rbs::VecX<7, double>::Zero();
    auto T = chain.tr(q);
    // in the zero pose the links stack along z: 100+300+250+150
    EXPECT_TRUE(robospace_test::positionOf(T).isApprox(Eigen::Vector3d(0, 0, 800.0), 1e-9));
    EXPECT_NEAR(robospace_test::rotationOf(T).determinant(), 1.0, 1e-12);
}

TEST(Kinematics, OffsetsAndDhConstantsShiftTheSolution)
{
    auto links = robospace_test::xbot7Links();
    robospace_test::Chain7 reference("ref", links);

    // the zero offset adds to the joint values: with offset o the zero-joint pose equals
    // the original model at q = o
    auto shifted = links;
    for(auto &link : shifted) {
        link.offset(13.0);
    }
    robospace_test::Chain7 with_offset("off", shifted);
    EXPECT_TRUE(with_offset.tr(rbs::VecX<7, double>::Zero()).isApprox(reference.tr(rbs::VecX<7, double>::Constant(13.0)), 1e-9));
    // offsets and joint values can compensate each other
    EXPECT_TRUE(with_offset.tr(rbs::VecX<7, double>::Constant(7.0)).isApprox(reference.tr(rbs::VecX<7, double>::Constant(20.0)), 1e-9));
}

/* ------------------------------------------------------------ numerical Jacobian check */

TEST(Kinematics, JacobianMatchesFiniteDifferencesForXBot7)
{
    robospace_test::Chain7 chain("xbot", robospace_test::xbot7Links());

    for(unsigned seed = 101; seed <= 106; ++seed) {
        rbs::VecX<7, double> q = robospace_test::randomJoints<rbs::VecX<7, double>>(7, 170.0, seed);
        const auto Jn = robospace_test::numericJacobian(chain, q);
        const auto Ja = chain.jacob(q);
        EXPECT_TRUE(Ja.isApprox(Jn, 1e-5)) << "seed=" << seed << "\n analytic:\n"
                                           << Ja << "\n numeric:\n"
                                           << Jn;
    }
}

TEST(Kinematics, JacobianMatchesFiniteDifferencesForPlanarArm)
{
    PlanarChain chain("planar", planarLinks());
    for(unsigned seed = 11; seed <= 13; ++seed) {
        rbs::VecX<3, double> q = robospace_test::randomJoints<rbs::VecX<3, double>>(3, 150.0, seed);
        EXPECT_TRUE(chain.jacob(q).isApprox(robospace_test::numericJacobian(chain, q), 1e-5)) << "seed=" << seed;
    }
}

TEST(Kinematics, JacobianMatchesFiniteDifferencesForPrismaticJoints)
{
    std::vector<rbs::RoboLink<double>> links = {
        { "R1", 90.0, 0.0, 80.0, 0.0, 0.0, { -180, 180 }, JointType::REVOLUTE },
        { "P1", 0.0, 0.0, 0.0, 0.0, 0.0, { 0, 300 }, JointType::PRISMATIC },
        { "R2", -90.0, 0.0, 120.0, 0.0, 0.0, { -180, 180 }, JointType::REVOLUTE },
        { "P2", 0.0, 0.0, 0.0, 0.0, 0.0, { 0, 300 }, JointType::PRISMATIC },
    };
    rbs::RoboChain<6, 4, double, AngleUnit::DEG> chain("mixed", links);

    for(unsigned seed = 21; seed <= 24; ++seed) {
        rbs::VecX<4, double> q = robospace_test::randomJoints<rbs::VecX<4, double>>(4, 150.0, seed);
        q(1) = 90.0 + q(1) / 3.0; // the prismatic limits are [0,300], shift the sample into the valid range
        q(3) = 90.0 + q(3) / 3.0;
        EXPECT_TRUE(chain.jacob(q).isApprox(robospace_test::numericJacobian(chain, q), 1e-5)) << "seed=" << seed;
    }
}

TEST(Kinematics, JacobianIsThePoseDerivativeNotEulerRateDerivative)
{
    // the angular part of the Jacobian is the geometric angular velocity in the world
    // frame whereas fk returns euler angle rates; the two only coincide at specific
    // poses, so this test pins the geometric convention described in doc/03
    robospace_test::Chain7 chain("xbot", robospace_test::xbot7Links());
    rbs::VecX<7, double> q = { 15.0, -25.0, 40.0, -10.0, 60.0, 35.0, -5.0 };

    const double h = 1e-5;
    for(int i = 0; i < 7; ++i) {
        rbs::VecX<7, double> qp = q, qm = q;
        qp(i) += h;
        qm(i) -= h;
        Eigen::Vector3d euler_rate = (chain.fk(qp).tail<3>() - chain.fk(qm).tail<3>()) / (2 * h);
        euler_rate *= M_PI / 180.0; // deg/deg -> rad/rad
        const Eigen::Vector3d omega = chain.jacob(q).col(i).tail<3>();
        // at least one joint must show a difference, proving the definitions differ
        if((euler_rate - omega).norm() > 1e-3) {
            SUCCEED();
            return;
        }
    }
    ADD_FAILURE() << "euler rates and geometric angular velocity agree on every joint; "
                          "the Jacobian may have been changed to the analytic form";
}

/* ------------------------------------------------------------ unit consistency */

TEST(Kinematics, DegreeAndRadianChainsAgree)
{
    std::vector<rbs::RoboLink<double, AngleUnit::RAD>> links_rad = {
        { "L1", 0.0, 0.0, 100.0, 0.0, 0.0, { -M_PI, M_PI }, JointType::REVOLUTE },
        { "L2", M_PI / 2, 0.0, 0.0, 0.0, 0.0, { -M_PI, M_PI }, JointType::REVOLUTE },
        { "L3", -M_PI / 2, 0.0, 300.0, 0.0, 0.0, { -M_PI, M_PI }, JointType::REVOLUTE },
    };
    std::vector<rbs::RoboLink<double, AngleUnit::DEG>> links_deg = {
        { "L1", 0.0, 0.0, 100.0, 0.0, 0.0, { -180, 180 }, JointType::REVOLUTE },
        { "L2", 90.0, 0.0, 0.0, 0.0, 0.0, { -180, 180 }, JointType::REVOLUTE },
        { "L3", -90.0, 0.0, 300.0, 0.0, 0.0, { -180, 180 }, JointType::REVOLUTE },
    };
    rbs::RoboChain<6, 3, double, AngleUnit::RAD> chain_rad("rad", links_rad);
    rbs::RoboChain<6, 3, double, AngleUnit::DEG> chain_deg("deg", links_deg);

    rbs::VecX<3, double> q_deg = { 30.0, -45.0, 60.0 };
    rbs::VecX<3, double> q_rad = rbs::deg2rad<3, double>(q_deg);

    EXPECT_TRUE(chain_rad.tr(q_rad).isApprox(chain_deg.tr(q_deg), 1e-9));
    EXPECT_TRUE(chain_rad.jacob(q_rad).isApprox(chain_deg.jacob(q_deg), 1e-9));
    // the attitude part of fk uses each chain's UNIT: radians for the RAD chain, degrees
    // for the DEG chain
    const auto pose_rad = chain_rad.fk(q_rad);
    const auto pose_deg = chain_deg.fk(q_deg);
    EXPECT_TRUE(pose_rad.head<3>().isApprox(pose_deg.head<3>(), 1e-9));
    EXPECT_TRUE(pose_rad.tail<3>().isApprox(robospace_test::deg2rad3(pose_deg.tail<3>()), 1e-9));
    EXPECT_TRUE(chain_rad.joints().isApprox(robospace_test::deg2rad3(chain_deg.joints()), 1e-12));
}

TEST(Kinematics, FloatPrecisionChainSmokeTest)
{
    std::vector<rbs::RoboLink<float>> links = {
        { "L1", 0.0f, 0.0f, 100.0f, 0.0f, 0.0f, { -180.0f, 180.0f }, JointType::REVOLUTE },
        { "L2", 90.0f, 0.0f, 0.0f, 0.0f, 0.0f, { -180.0f, 180.0f }, JointType::REVOLUTE },
        { "L3", -90.0f, 0.0f, 300.0f, 0.0f, 0.0f, { -180.0f, 180.0f }, JointType::REVOLUTE },
    };
    rbs::RoboChain<6, 3, float, AngleUnit::DEG> chain("single", links);
    rbs::VecX<3, float> q = { 10.0f, 20.0f, 30.0f };

    auto pose = chain.fk(q);
    EXPECT_TRUE(pose.allFinite());
    EXPECT_TRUE(chain.jacob(q).allFinite());
    EXPECT_TRUE(chain.tr(q).allFinite());

    // joint state and offset access with single precision
    chain.joints(q);
    EXPECT_TRUE(chain.joints().isApprox(q, 1e-5f));
    chain.offsets(rbs::VecX<3, float>::Constant(3.0f));
    EXPECT_NEAR(chain.offsets()(0), 3.0f, 1e-6f);
    EXPECT_TRUE(chain.ik(pose, q, 1e-4f, 2000).allFinite());
    // compare against the double precision model
    std::vector<rbs::RoboLink<double>> links_d = {
        { "L1", 0.0, 0.0, 100.0, 0.0, 0.0, { -180, 180 }, JointType::REVOLUTE },
        { "L2", 90.0, 0.0, 0.0, 0.0, 0.0, { -180, 180 }, JointType::REVOLUTE },
        { "L3", -90.0, 0.0, 300.0, 0.0, 0.0, { -180, 180 }, JointType::REVOLUTE },
    };
    rbs::RoboChain<6, 3, double, AngleUnit::DEG> chain_d("double", links_d);
    auto pose_d = chain_d.fk(rbs::VecX<3, double>{ 10.0, 20.0, 30.0 });
    for(int i = 0; i < 6; ++i) {
        EXPECT_NEAR(pose(i), static_cast<float>(pose_d(i)), 1e-2f) << "component " << i;
    }
}

/* ------------------------------------------------------------ transform caching */

TEST(Kinematics, SetTrCachesTransformConsistently)
{
    robospace_test::Chain7 chain("xbot", robospace_test::xbot7Links());
    rbs::VecX<7, double> q = { 5.0, 10.0, 15.0, 20.0, 25.0, 30.0, 35.0 };

    EXPECT_TRUE(chain.tr().isApprox(Eigen::Matrix4d::Identity(), 0.0)); // the cache starts as identity
    chain.fk(q, true);
    EXPECT_TRUE(chain.tr().isApprox(chain.tr(q), 1e-12));

    rbs::VecX<7, double> q2 = { -5.0, -10.0, -15.0, -20.0, -25.0, -30.0, -35.0 };
    EXPECT_TRUE(chain.jacob(q2, true).allFinite());
    EXPECT_TRUE(chain.tr().isApprox(chain.tr(q2), 1e-12));
}
