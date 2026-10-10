/**
 * @file robokinematic_test.cpp
 * @brief Unit tests for robokinematic.hpp: construction and lifecycle, transform and
 *        forward kinematics API contracts, Jacobian shape and pseudo-inverse,
 *        joint state management, error handling, and virtual dispatch (gmock).
 */

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "robospace/robospace.h"
#include "test_helpers.h"
#include "test_models.h"

namespace rbs = robospace;
using rbs::AngleUnit;
using rbs::JointType;
using ::testing::AtLeast;
using ::testing::HasSubstr;
using ::testing::_;
using robospace_test::tform2poseDeg;

namespace {
    using Chain7 = robospace_test::Chain7;

    Chain7 makeChain()
    {
        return Chain7("xbot", robospace_test::xbot7Links());
    }
} // namespace

/* ------------------------------------------------------------ construction & lifecycle */

TEST(RoboChainLifecycle, ConstructionValidatesLinkCount)
{
    auto links = robospace_test::xbot7Links();
    EXPECT_TRUE(Chain7("xbot", links).initialized());

    std::vector<rbs::RoboLink<double>> too_few(links.begin(), links.end() - 1);
    EXPECT_THROW(Chain7("bad", too_few), std::invalid_argument);

    auto too_many = links;
    too_many.push_back(links.front());
    EXPECT_THROW(Chain7("bad", too_many), std::invalid_argument);

    EXPECT_THROW(Chain7("bad", {}), std::invalid_argument);
}

TEST(RoboChainLifecycle, AccessorsExposeConfiguration)
{
    auto chain = makeChain();
    EXPECT_EQ(chain.name(), "xbot");
    ASSERT_EQ(chain.links().size(), 7u);
    EXPECT_EQ(chain.links()[0].name(), "L1");
    EXPECT_EQ(chain.links()[6].name(), "L7");
    EXPECT_DOUBLE_EQ(chain.links()[2].d(), 300.0);
    EXPECT_TRUE(chain.tr().isApprox(Eigen::Matrix4d::Identity(), 0.0));
}

TEST(RoboChainLifecycle, CreateResetsConfigurationAndCache)
{
    Chain7 chain;
    EXPECT_FALSE(chain.initialized());
    chain.create("first", robospace_test::xbot7Links());
    EXPECT_TRUE(chain.initialized());
    EXPECT_EQ(chain.name(), "first");

    rbs::VecX<7, double> q = rbs::VecX<7, double>::Zero();
    chain.fk(q, true);
    EXPECT_FALSE(chain.tr().isApprox(Eigen::Matrix4d::Identity(), 1e-6));

    chain.create("second", robospace_test::xbot7Links());
    EXPECT_EQ(chain.name(), "second");
    EXPECT_TRUE(chain.tr().isApprox(Eigen::Matrix4d::Identity(), 0.0)); // the cache was reset
    EXPECT_THROW(chain.create("bad", {}), std::invalid_argument);
}

TEST(RoboChainLifecycle, UninitialisedChainThrowsInsteadOfCrashing)
{
    Chain7 chain;
    rbs::VecX<7, double> q = rbs::VecX<7, double>::Zero();
    rbs::PoseVec<double> pt = rbs::PoseVec<double>::Zero();

    EXPECT_THROW(chain.tr(q), std::logic_error);
    EXPECT_THROW(chain.fk(q), std::logic_error);
    EXPECT_THROW(chain.jacob(q), std::logic_error);
    EXPECT_THROW(chain.pinvjacob(q), std::logic_error);
    EXPECT_THROW(chain.joints(), std::logic_error);
    EXPECT_THROW(chain.joints(q), std::logic_error);
    EXPECT_THROW(chain.offsets(), std::logic_error);
    EXPECT_THROW(chain.offsets(q), std::logic_error);
    EXPECT_THROW(chain.ik(pt, q), std::logic_error);
    EXPECT_THROW(chain.ik(pt, q, 1e-6, 10), std::logic_error);
}

/* ------------------------------------------------------------ tr / fk contract */

TEST(RoboChainTransform, SubChainRanges)
{
    Chain7 chain = makeChain();
    rbs::VecX<7, double> q = { 12.0, -34.0, 56.0, -78.0, 90.0, -11.0, 22.0 };

    EXPECT_TRUE(chain.tr(q, 0, 7).isApprox(chain.tr(q), 1e-12));
    // chained sub-ranges equal the full range
    EXPECT_TRUE((chain.tr(q, 0, 3) * chain.tr(q, 3, 7)).isApprox(chain.tr(q, 0, 7), 1e-12));
    EXPECT_TRUE((chain.tr(q, 0, 1) * chain.tr(q, 1, 2) * chain.tr(q, 2, 7)).isApprox(chain.tr(q, 0, 7), 1e-12));
    // a single range equals the modified DH transform of that link (built independently)
    const auto &l0 = chain.links()[0];
    Eigen::Matrix4d A = Eigen::Matrix4d::Identity();
    A.block<3, 3>(0, 0) = Eigen::AngleAxisd(l0.alpha(AngleUnit::RAD), Eigen::Vector3d::UnitX()).toRotationMatrix();
    A.block<3, 1>(0, 3) = Eigen::Vector3d(l0.a(), 0.0, 0.0);
    Eigen::Matrix4d B = Eigen::Matrix4d::Identity();
    B.block<3, 3>(0, 0) = Eigen::AngleAxisd(
                                  rbs::deg2rad(q(0) + l0.theta() + l0.offset()), Eigen::Vector3d::UnitZ())
                                  .toRotationMatrix();
    B.block<3, 1>(0, 3) = Eigen::Vector3d(0.0, 0.0, l0.d());
    EXPECT_TRUE(chain.tr(q, 0, 1).isApprox(A * B, 1e-12));
}

TEST(RoboChainTransform, InvalidSubChainRangeThrows)
{
    Chain7 chain = makeChain();
    rbs::VecX<7, double> q = rbs::VecX<7, double>::Zero();
    EXPECT_THROW(chain.tr(q, -1, 3), std::invalid_argument);
    EXPECT_THROW(chain.tr(q, 0, 8), std::invalid_argument);
    EXPECT_THROW(chain.tr(q, 3, 3), std::invalid_argument);
    EXPECT_THROW(chain.tr(q, 5, 2), std::invalid_argument);
    EXPECT_THROW(chain.tr(q, 7, 7), std::invalid_argument);
}

TEST(RoboChainForward, PoseVectorMatchesTransform)
{
    Chain7 chain = makeChain();
    rbs::VecX<7, double> q = { 30.0, -60.0, 90.0, 120.0, -150.0, 180.0, -210.0 };
    const auto T = chain.tr(q);

    for(const char *order : { "ZYX", "XYZ", "YZX", "ZXY" }) {
        EXPECT_TRUE(chain.fk(q, false, order)
                            .isApprox(rbs::tform2trvec<double, AngleUnit::DEG>(T, order), 1e-12))
                << "order=" << order;
    }
}

TEST(RoboChainForward, OutOfRangeJointsThrowWithIndex)
{
    auto links = robospace_test::xbot7Links();
    for(auto &l : links) {
        l.qlim({ -45.0, 45.0 });
    }
    Chain7 chain("limited", links);

    rbs::VecX<7, double> q = rbs::VecX<7, double>::Zero();
    q(3) = 45.5;
    try {
        chain.fk(q);
        FAIL() << "expected std::invalid_argument";
    } catch(const std::invalid_argument &e) {
        EXPECT_THAT(std::string(e.what()), HasSubstr("q(3)"));
        EXPECT_THAT(std::string(e.what()), HasSubstr("out of range"));
    }

    q(3) = 0.0;
    q(6) = -46.0;
    EXPECT_THROW(chain.jacob(q), std::invalid_argument);
    EXPECT_THROW(chain.joints(q), std::invalid_argument);
    EXPECT_THROW(chain.ik(rbs::PoseVec<double>::Zero(), q), std::invalid_argument);

    // boundary values are valid
    q(6) = 45.0;
    EXPECT_NO_THROW(chain.fk(q));
    EXPECT_NO_THROW(chain.jacob(q));
}

TEST(RoboChainForward, InvalidEulerOrderPropagates)
{
    Chain7 chain = makeChain();
    EXPECT_THROW(chain.fk(rbs::VecX<7, double>::Zero(), false, "BAD"), std::invalid_argument);
}

/* ------------------------------------------------------------ Jacobian */

TEST(RoboChainJacobian, ShapeAndFiniteness)
{
    Chain7 chain = makeChain();
    rbs::VecX<7, double> q = { 5.0, 15.0, 25.0, 35.0, 45.0, 55.0, 65.0 };
    auto J = chain.jacob(q);
    EXPECT_EQ(J.rows(), 6);
    EXPECT_EQ(J.cols(), 7);
    EXPECT_TRUE(J.allFinite());
    // full rank at a generic configuration
    EXPECT_EQ(rbs::rank(chain.jacob(q)), 6);
    // the zero pose stacks all links along z so several joint axes coincide: a genuine
    // singular configuration where the rank drops to 3
    EXPECT_EQ(rbs::rank(chain.jacob(rbs::VecX<7, double>::Zero())), 3);
}

TEST(RoboChainJacobian, PseudoInverseIsMoorePenrose)
{
    Chain7 chain = makeChain();
    rbs::VecX<7, double> q = { 11.0, -22.0, 33.0, -44.0, 55.0, -66.0, 77.0 };
    auto J = chain.jacob(q);
    auto P = chain.pinvjacob(q);
    ASSERT_EQ(P.rows(), 7);
    ASSERT_EQ(P.cols(), 6);

    EXPECT_TRUE((J * P * J).isApprox(J, 1e-9));
    EXPECT_TRUE((P * J * P).isApprox(P, 1e-9));
    EXPECT_TRUE((J * P).isApprox((J * P).transpose(), 1e-9));

    // custom tolerance path
    auto Ploose = chain.pinvjacob(q, 1e-3);
    EXPECT_TRUE(Ploose.allFinite());
    // settr is forwarded
    EXPECT_TRUE(chain.pinvjacob(q, 1e-12, true).isApprox(P, 1e-9));
    EXPECT_TRUE(chain.tr().isApprox(chain.tr(q), 1e-12));
}

/* ------------------------------------------------------------ joint state management */

TEST(RoboChainState, JointsRoundTrip)
{
    Chain7 chain = makeChain();
    EXPECT_TRUE(chain.joints().isApprox(rbs::VecX<7, double>::Zero(), 0.0));

    rbs::VecX<7, double> q = { 1.0, -2.0, 3.0, -4.0, 5.0, -6.0, 7.0 };
    chain.joints(q);
    EXPECT_TRUE(chain.joints().isApprox(q, 1e-12));

    // state and forward kinematics are decoupled: an explicit q ignores the stored state
    Chain7 fresh = makeChain();
    const rbs::VecX<7, double> other = { -7.0, 6.0, -5.0, 4.0, -3.0, 2.0, -1.0 };
    EXPECT_TRUE(chain.fk(other).isApprox(fresh.fk(other), 1e-12));
    EXPECT_TRUE(chain.tr(other).isApprox(fresh.tr(other), 1e-12));
    EXPECT_TRUE(chain.fk(other).isApprox(tform2poseDeg(chain.tr(other)), 1e-12));
}

TEST(RoboChainState, OffsetsRoundTripAndAffectKinematics)
{
    Chain7 chain = makeChain();
    EXPECT_TRUE(chain.offsets().isApprox(rbs::VecX<7, double>::Zero(), 0.0));

    rbs::VecX<7, double> off = { 5.0, 10.0, 15.0, 20.0, 25.0, 30.0, 35.0 };
    chain.offsets(off);
    EXPECT_TRUE(chain.offsets().isApprox(off, 1e-12));

    // offsets add to the joint values: with offset `off` the zero-joint pose equals the
    // original model evaluated at q = off
    Chain7 reference = makeChain();
    EXPECT_TRUE(chain.tr(rbs::VecX<7, double>::Zero()).isApprox(reference.tr(off), 1e-9));
}

TEST(RoboChainState, SettingJointsClampsNothingButRejectsOutOfRange)
{
    auto links = robospace_test::xbot7Links();
    for(auto &l : links) {
        l.qlim({ 0.0, 100.0 });
    }
    Chain7 chain("limited", links);

    rbs::VecX<7, double> q = rbs::VecX<7, double>::Constant(50.0);
    EXPECT_NO_THROW(chain.joints(q));
    EXPECT_TRUE(chain.joints().isApprox(q, 1e-12));

    q(0) = -1.0;
    EXPECT_THROW(chain.joints(q), std::invalid_argument);
    EXPECT_DOUBLE_EQ(chain.joints()(0), 50.0); // the state is unchanged on failure

    q(0) = 50.0;
    q(6) = 101.0;
    EXPECT_THROW(chain.joints(q), std::invalid_argument);
}

/* ------------------------------------------------------------ virtual dispatch */

namespace {
    /**
     * @brief Test double: replaces tr/jacob with observable mocks that delegate to the
     *        base class implementation by default
     */
    using Vec7 = rbs::VecX<7, double>;
    using Mat44 = rbs::MatX<4, 4, double>;
    using Mat67 = rbs::MatX<6, 7, double>;

    class MockChain : public Chain7 {
    public:
        MockChain() { Chain7::create("mock", robospace_test::xbot7Links()); }

        using Chain7::tr; // keep the base class tr() cache getter overload visible

        MOCK_METHOD(Mat44, tr, (const Vec7 &, int, int), (const, override));
        MOCK_METHOD(Mat67, jacob, (const Vec7 &, bool), (override));

        Mat44 base_tr(const Vec7 &q, int js, int je) const { return Chain7::tr(q, js, je); }
        Mat67 base_jacob(const Vec7 &q, bool settr) { return Chain7::jacob(q, settr); }
    };
} // namespace

TEST(RoboChainVirtual, ForwardKinematicsDispatchesThroughVirtualTransform)
{
    MockChain mock;
    Chain7 reference("ref", robospace_test::xbot7Links());
    rbs::VecX<7, double> q = { 9.0, 8.0, 7.0, 6.0, 5.0, 4.0, 3.0 };

    EXPECT_CALL(mock, tr(_, _, _)).Times(AtLeast(1)).WillRepeatedly(::testing::Invoke(&mock, &MockChain::base_tr));
    const auto pose = mock.fk(q);
    EXPECT_TRUE(pose.isApprox(reference.fk(q), 1e-12));
}

TEST(RoboChainVirtual, InverseKinematicsDispatchesThroughVirtualJacobian)
{
    MockChain mock;
    Chain7 reference("ref", robospace_test::xbot7Links());
    rbs::VecX<7, double> q_target = { 12.0, -18.0, 25.0, -30.0, 40.0, -50.0, 60.0 };
    const auto target = reference.fk(q_target);

    EXPECT_CALL(mock, tr(_, _, _)).Times(AtLeast(1)).WillRepeatedly(::testing::Invoke(&mock, &MockChain::base_tr));
    EXPECT_CALL(mock, jacob(_, _)).Times(AtLeast(1)).WillRepeatedly(::testing::Invoke(&mock, &MockChain::base_jacob));

    const auto q = mock.ik(target, rbs::VecX<7, double>::Zero(), 1e-8, 2000);
    EXPECT_LT((reference.fk(q) - target).norm(), 1e-6);
}

TEST(RoboChainVirtual, SubclassCanReplaceKinematicModel)
{
    // a subclass may replace the kinematic model through tr/jacob; fk dispatches virtually
    class TranslatingChain : public Chain7 {
    public:
        TranslatingChain() { Chain7::create("t", robospace_test::xbot7Links()); }
        rbs::MatX<4, 4, double> tr(const rbs::VecX<7, double> &q, int, int) const override
        {
            rbs::MatX<4, 4, double> T = rbs::MatX<4, 4, double>::Identity();
            T.block<3, 1>(0, 3) = Eigen::Vector3d(q(0), q(1), q(2));
            return T;
        }
    };

    TranslatingChain chain;
    rbs::VecX<7, double> q = { 1.0, 2.0, 3.0, 0.0, 0.0, 0.0, 0.0 };
    auto pose = chain.fk(q);
    EXPECT_TRUE(pose.head<3>().isApprox(Eigen::Vector3d(1, 2, 3), 1e-12));
    EXPECT_TRUE(pose.tail<3>().isApprox(Eigen::Vector3d::Zero(), 1e-12));
}

namespace {
    /**
     * @brief Test double: replaces fk itself with an observable gmock, so that the
     *        replacement is verified through the base class interface
     */
    class MockFkChain : public Chain7 {
    public:
        MockFkChain() { Chain7::create("mock-fk", robospace_test::xbot7Links()); }

        MOCK_METHOD(rbs::PoseVec<double>, fk, (const Vec7 &, bool, const std::string &), (override));
    };

    /**
     * @brief Test double: replaces the whole IK algorithm with a fixed joint solution
     */
    class FixedIkChain : public Chain7 {
    public:
        FixedIkChain() { Chain7::create("fixed-ik", robospace_test::xbot7Links()); }

        using Chain7::ik; // keep the "current joint state as initial guess" overload visible

        rbs::VecX<7, double> ik(const rbs::VecX<6, double> &,
                                const rbs::JointVec<7, double> &,
                                double,
                                int,
                                const std::string &) override
        {
            ++calls;
            rbs::VecX<7, double> q;
            for(int i = 0; i < 7; ++i) {
                q(i) = 5.0 * (i + 1);
            }
            return q;
        }

        int calls{ 0 };
    };
} // namespace

TEST(RoboChainVirtual, SubclassCanReplaceForwardKinematicsWithGmock)
{
    // fk is virtual, so a derived class can replace the forward kinematics algorithm;
    // calls through the base class interface must reach the replacement
    MockFkChain mock;
    rbs::PoseVec<double> fixed = rbs::PoseVec<double>::Zero();
    fixed(0) = 11.0;
    fixed(5) = -22.0;
    EXPECT_CALL(mock, fk(_, _, _)).Times(1).WillOnce(::testing::Return(fixed));

    Chain7 *base = &mock;
    const rbs::PoseVec<double> pose = base->fk(rbs::VecX<7, double>::Zero());
    EXPECT_TRUE(pose.isApprox(fixed, 0.0));
}

TEST(RoboChainVirtual, SubclassCanReplaceInverseKinematics)
{
    // the whole IK algorithm can be swapped by a derived class: both public overloads
    // (explicit initial guess, and current joint state + optional write back) must use it
    FixedIkChain chain;
    rbs::VecX<7, double> solution;
    for(int i = 0; i < 7; ++i) {
        solution(i) = 5.0 * (i + 1);
    }

    const rbs::VecX<6, double> pt = rbs::VecX<6, double>::Zero();
    const rbs::VecX<7, double> q0 = rbs::VecX<7, double>::Zero();

    Chain7 *base = &chain;
    EXPECT_TRUE(base->ik(pt, q0, 1e-6, 200).isApprox(solution, 0.0));
    EXPECT_EQ(chain.calls, 1);

    chain.ik(pt, 1e-6, 200, /*setj=*/true);
    EXPECT_EQ(chain.calls, 2);
    // the joint state round trip converts deg <-> rad, hence the tolerance
    EXPECT_TRUE(chain.joints().isApprox(solution, 1e-12));
}

/* ------------------------------------------------------------ derived types */

TEST(RoboChainTypes, RoboSpaceIsAUsableChain)
{
    robospace::RoboSpace<6, 7, double, AngleUnit::DEG> space;
    space.create("space", robospace_test::xbot7Links());
    rbs::VecX<7, double> q = { 10.0, 20.0, 30.0, 40.0, 50.0, 60.0, 70.0 };
    EXPECT_TRUE(space.fk(q).allFinite());
    EXPECT_TRUE(space.tr(q).allFinite());

    // polymorphic use
    Chain7 *base = &space;
    EXPECT_TRUE(base->fk(q).allFinite());
}

TEST(RoboChainTypes, TypeAliasesMatchEigen)
{
    static_assert(std::is_same_v<rbs::PoseVec<double>, Eigen::Matrix<double, 6, 1>>);
    static_assert(std::is_same_v<rbs::JointVec<7, double>, Eigen::Matrix<double, 7, 1>>);
    static_assert(std::is_same_v<rbs::VecX<3, float>, Eigen::Matrix<float, 3, 1>>);
    static_assert(std::is_same_v<rbs::MatX<4, 4, double>, Eigen::Matrix<double, 4, 4>>);
    static_assert(rbs::DYNAMIC == Eigen::Dynamic);
    SUCCEED();
}
