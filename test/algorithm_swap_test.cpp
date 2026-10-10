/**
 * @file algorithm_swap_test.cpp
 * @brief Incremental replacement / layering tests for the virtual algorithm interfaces
 *        (tr / fk / jacob / pinvjacob / ik). The tests here are intentionally DIFFERENT from
 *        the two virtual dispatch cases in robokinematic_test.cpp: they pin the call COUNTS
 *        and the cache policy, i.e. which implementation writes the transform cache.
 *
 * Model: Chain7 = RoboChain<6, 7> over the XBot7 links of test_models.h (all limits +-360 deg),
 *        so every configuration used below is inside the limits.
 *
 * ---------------------------------------------------------------------------------------
 * Cache policy - both entry points write the cache through the VIRTUAL tr()
 * ---------------------------------------------------------------------------------------
 * robochain.hpp implements:
 *     fk(q, settr)       : T = tr(q, 0, n)                       (VIRTUAL tr, so an override is honoured)
 *                          if(settr) T_ = T
 *     jacob(q, settr)    : J = kinematic_impl::jacob(*this, q)   (free function, NOT routed through tr)
 *                          if(settr) T_ = tr(q, 0, n)            (VIRTUAL tr again)
 *     ik(...)            : error and line search go through the VIRTUAL tr / jacob, and the
 *                          characteristic length reads the cache written by jacob(q, true)
 *
 * Therefore, when a derived class overrides ONLY tr():
 *   - fk() follows the override, and so does the transform that jacob(q, true) caches, so the
 *     cache can never hold two contradictory transforms depending on the entry point;
 *   - the Jacobian VALUES still come from the analytic modified DH algorithm, because jacob()
 *     calls the kinematic_impl free function directly.
 * Both behaviours are asserted below (TrOverrideDrivesFk...) so the layering is pinned: replacing
 * tr alone changes fk but NOT the Jacobian values, hence not the IK search direction either.
 *
 * Measured facts used by the assertions:
 *   - fk() calls the virtual tr() exactly once per invocation;
 *   - ik() calls the virtual jacob() with settr == true (it uses the cached transform for the
 *     characteristic length of the 6-D pose task);
 *   - pinvjacob() is implemented as pinv(jacob(q, settr)), so overriding jacob() alone replaces
 *     its result as well.
 */

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "test_helpers.h"
#include "test_models.h"

namespace rbs = robospace;
using rbs::AngleUnit;
using ::testing::_;
using ::testing::AtLeast;
using ::testing::Return;

namespace {

    using Base = robospace_test::Chain7;
    using Vec7 = rbs::VecX<7, double>;
    using Mat44 = rbs::MatX<4, 4, double>;
    using Mat67 = rbs::MatX<6, 7, double>;

    /**
     * @brief Replaces the whole model by a pure translation of the first three joint values
     */
    class TranslatingChain : public Base {
    public:
        TranslatingChain() { Base::create("translating", robospace_test::xbot7Links()); }

        using Base::tr; // keep the base class tr() cache getter visible

        Mat44 tr(const Vec7 &q, int, int) const override
        {
            Mat44 T = Mat44::Identity();
            T.block<3, 1>(0, 3) = Eigen::Vector3d(q(0), q(1), q(2));
            return T;
        }
    };

    /**
     * @brief Observable test double: tr / jacob replaced by gmock mocks that delegate to the
     *        base class implementation by default
     */
    class MockChain : public Base {
    public:
        MockChain() { Base::create("mock", robospace_test::xbot7Links()); }

        using Base::tr;

        MOCK_METHOD(Mat44, tr, (const Vec7 &, int, int), (const, override));
        MOCK_METHOD(Mat67, jacob, (const Vec7 &, bool), (override));

        Mat44 base_tr(const Vec7 &q, int js, int je) const { return Base::tr(q, js, je); }
        Mat67 base_jacob(const Vec7 &q, bool settr) { return Base::jacob(q, settr); }
    };

    /**
     * @brief Replaces BOTH ik overloads independently so that the dispatch of each can be counted
     */
    class CountingIkChain : public Base {
    public:
        CountingIkChain() { Base::create("counting", robospace_test::xbot7Links()); }

        using Base::ik; // keep the base overloads visible for the non-overridden paths

        Vec7 ik(const rbs::VecX<6, double> &,
                const rbs::JointVec<7, double> &,
                double,
                int,
                const std::string &) override
        {
            ++explicit_calls;
            Vec7 q;
            q.setConstant(3.0);
            return q;
        }

        Vec7 ik(const rbs::VecX<6, double> &, double, int, bool setj, const std::string &) override
        {
            ++state_calls;
            Vec7 q;
            q.setConstant(4.0);
            if(setj) {
                Base::joints(q);
            }
            return q;
        }

        int explicit_calls{ 0 };
        int state_calls{ 0 };
    };

    Mat67 deterministicJacobian()
    {
        Mat67 M;
        for(int i = 0; i < 6; ++i) {
            for(int j = 0; j < 7; ++j) {
                M(i, j) = std::sin(0.7 * (i + 1) + 0.3 * (j + 1));
            }
        }
        return M;
    }

} // namespace

/* ================================================================ tr override & the cache */

TEST(AlgorithmSwap, TrOverrideDrivesFkAndTheCachedTransformOfJacob)
{
    TranslatingChain chain;
    Base reference("reference", robospace_test::xbot7Links());

    const Vec7 q = { 1.0, 2.0, 3.0, 0.0, 0.0, 0.0, 0.0 };

    // fk goes through the virtual tr, so the replacement is honoured
    const auto pose = chain.fk(q);
    EXPECT_TRUE(pose.head<3>().isApprox(Eigen::Vector3d(1.0, 2.0, 3.0), 1e-12));
    EXPECT_TRUE(pose.tail<3>().isApprox(Eigen::Vector3d::Zero(), 1e-12));

    // the override ignores the sub-range indices (it is called with the full range by fk)
    EXPECT_TRUE(chain.tr(q, 0, 7).isApprox(chain.tr(q, 0, 3), 1e-12));

    // ... and fk's cache holds the overridden transform
    chain.fk(q, true);
    EXPECT_TRUE(chain.tr().isApprox(chain.tr(q, 0, 7), 1e-12));
    EXPECT_FALSE(chain.tr().isApprox(reference.tr(q), 1e-9));

    // The Jacobian VALUES come from the analytic modified DH algorithm, which is NOT routed
    // through the virtual tr(); replacing the model therefore requires overriding jacob() too.
    const Mat67 J = chain.jacob(q, true);
    EXPECT_TRUE(J.isApprox(reference.jacob(q), 1e-12));

    // The CACHED transform, however, always comes from the virtual tr(), so fk() and jacob()
    // can never leave two contradictory transforms in the cache.
    EXPECT_TRUE(chain.tr().isApprox(chain.tr(q, 0, 7), 1e-12));
    EXPECT_FALSE(chain.tr().isApprox(reference.tr(q), 1e-9));

    // fk() re-caches the same override, second call included
    chain.fk(q, true);
    EXPECT_TRUE(chain.tr().isApprox(chain.tr(q, 0, 7), 1e-12));
}

TEST(AlgorithmSwap, ForwardKinematicsCallsTheVirtualTransformExactlyOnce)
{
    MockChain mock;
    Base reference("reference", robospace_test::xbot7Links());
    const Vec7 q = { 9.0, 8.0, 7.0, 6.0, 5.0, 4.0, 3.0 };

    EXPECT_CALL(mock, tr(_, _, _)).Times(1).WillOnce(::testing::Invoke(&mock, &MockChain::base_tr));
    const auto pose = mock.fk(q);
    EXPECT_TRUE(pose.isApprox(reference.fk(q), 1e-12));

    // the same holds for the full range and for a proper sub range
    EXPECT_CALL(mock, tr(_, _, _)).Times(1).WillOnce(::testing::Invoke(&mock, &MockChain::base_tr));
    EXPECT_TRUE(mock.tr(q, 0, 3).allFinite());
}

TEST(AlgorithmSwap, InverseKinematicsAsksTheVirtualJacobianForTheCachedTransform)
{
    // ik() uses jacob(q, settr = true): the cache it reads afterwards (the characteristic length
    // of the 6-D task) is the one written by that very call
    MockChain mock;
    Base reference("reference", robospace_test::xbot7Links());
    const Vec7 q_target = { 12.0, -18.0, 25.0, -30.0, 40.0, -50.0, 60.0 };
    const auto target = reference.fk(q_target);

    EXPECT_CALL(mock, tr(_, _, _)).Times(AtLeast(1)).WillRepeatedly(::testing::Invoke(&mock, &MockChain::base_tr));
    EXPECT_CALL(mock, jacob(_, true)).Times(AtLeast(1)).WillRepeatedly(::testing::Invoke(&mock, &MockChain::base_jacob));

    const auto q = mock.ik(target, Vec7::Zero(), 1e-8, 2000);
    EXPECT_LT((reference.fk(q) - target).norm(), 1e-6);
}

TEST(AlgorithmSwap, PseudoInverseDispatchesThroughTheVirtualJacobian)
{
    MockChain mock;
    const Vec7 q = { 3.0, -4.0, 5.0, -6.0, 7.0, -8.0, 9.0 };
    const Mat67 M = deterministicJacobian();

    EXPECT_CALL(mock, jacob(_, _)).Times(1).WillOnce(Return(M));
    const rbs::MatX<7, 6, double> P = mock.pinvjacob(q);

    EXPECT_TRUE(P.isApprox(rbs::pinv<double>(M), 1e-9));
    EXPECT_TRUE(P.allFinite());
}

/* ================================================================ ik override & dispatch */

TEST(AlgorithmSwap, BothInverseKinematicsOverloadsAreIndependentlyReplaceable)
{
    CountingIkChain chain;
    Base *base = &chain;

    const rbs::VecX<6, double> pt = rbs::VecX<6, double>::Zero();
    const Vec7 q0 = Vec7::Zero();

    // the explicit-initial-guess overload
    const Vec7 a = base->ik(pt, q0, 1e-6, 200);
    EXPECT_TRUE(a.isApprox(Vec7::Constant(3.0), 0.0));
    EXPECT_EQ(chain.explicit_calls, 1);
    EXPECT_EQ(chain.state_calls, 0);

    // the "current joint state as initial guess" overload is replaced independently
    const Vec7 before = chain.joints();
    const Vec7 b = base->ik(pt, 1e-6, 200, /*setj=*/false);
    EXPECT_TRUE(b.isApprox(Vec7::Constant(4.0), 0.0));
    EXPECT_EQ(chain.state_calls, 1);
    EXPECT_EQ(chain.explicit_calls, 1); // unchanged: no delegation to the other overload
    EXPECT_TRUE(chain.joints().isApprox(before, 0.0));

    // setj = true writes the replacement's solution back into the joint state
    base->ik(pt, 1e-6, 200, /*setj=*/true);
    EXPECT_EQ(chain.state_calls, 2);
    EXPECT_TRUE(chain.joints().isApprox(Vec7::Constant(4.0), 1e-12));
}

TEST(AlgorithmSwap, IkOverrideIsReachedThroughTheBaseClassInterface)
{
    CountingIkChain chain;
    // calling through a base reference (not a pointer) must dispatch virtually as well
    Base &base = chain;
    base.ik(rbs::VecX<6, double>::Zero(), Vec7::Zero(), 1e-6, 100);
    EXPECT_EQ(chain.explicit_calls, 1);
    EXPECT_EQ(chain.state_calls, 0);
}
