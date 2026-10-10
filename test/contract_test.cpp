/**
 * @file contract_test.cpp
 * @brief Exception and API-contract matrix: every public entry point is exercised at its
 *        boundary so that the documented exception TYPE and MESSAGE remain stable.
 *
 *        The library documents three failure classes and this file pins all of them:
 *          - std::logic_error        -> the chain was never configured (initialised() == false)
 *          - std::invalid_argument   -> wrong link count, invalid qlim, out of range joint value,
 *                                       invalid euler order, non positive tol / max_iter
 *          - std::runtime_error      -> the IK iteration did not converge (the message carries
 *                                       the residual norm)
 *
 *        Model: Chain7 = RoboChain<6, 7> over the XBot7 links of test_models.h (limits +-360 deg),
 *        plus a "narrow" variant whose limits are +-45 deg so that the range checks are tight.
 *
 *        Recorded behaviours that are NOT errors (asserted here on purpose):
 *          - tr() uses the joint values as given and does NOT validate the joint limits
 *            (documented in robochain.hpp: only fk / jacob / ik validate them);
 *          - offsets() performs no range validation either (it only requires an initialised
 *            chain), so an offset larger than the joint limit is accepted;
 *          - a position task (TASK_DIM == 3) ignores the euler `order` argument, so ik() does
 *            not validate it there (it is still validated for TASK_DIM == 6);
 *          - a failed joints(q) leaves the stored joint state untouched (validation happens
 *            before any write).
 *
 *        Measured boundary facts used by the assertions below:
 *          - qlim = [-45, 45] deg: q = +-45 is accepted, q = 45 + 1e-9 is rejected;
 *          - the out of range message is "q(<index>) is out of range [<min>, <max>], got <value>";
 *          - an unreachable target with max_iter = 500 reports "... to converge, error norm: N".
 */

#include <gtest/gtest.h>

#include <string>
#include <typeinfo>
#include <vector>

#include "test_helpers.h"
#include "test_models.h"

namespace rbs = robospace;
using rbs::AngleUnit;
using rbs::JointType;

namespace {

    using Chain7 = robospace_test::Chain7;
    using Vec7 = rbs::VecX<7, double>;

    /**
     * @brief Run `fn`, require the exact exception type Ex and a keyword inside its message
     */
    template<typename Ex, typename Fn>
    void expectThrows(Fn fn, const std::string &keyword, const std::string &context)
    {
        bool threw = false;
        try {
            fn();
        } catch(const std::exception &e) {
            threw = true;
            // exact type match: std::invalid_argument derives from std::logic_error, so a plain
            // catch(const Ex &) would accept a more derived exception
            EXPECT_EQ(std::string(typeid(e).name()), std::string(typeid(Ex).name()))
                    << context << ": unexpected exception type, message: " << e.what();
            EXPECT_NE(std::string(e.what()).find(keyword), std::string::npos)
                    << context << ": message does not contain \"" << keyword << "\": " << e.what();
        } catch(...) {
            threw = true;
            ADD_FAILURE() << context << ": thrown object is not derived from std::exception";
        }
        if(!threw) {
            ADD_FAILURE() << context << ": expected an exception, none was thrown";
        }
    }

    std::vector<rbs::RoboLink<double>> narrowLinks(double limit)
    {
        auto links = robospace_test::xbot7Links();
        for(auto &l : links) {
            l.qlim({ -limit, limit });
        }
        return links;
    }

} // namespace

/* ================================================================ uninitialised chain */

TEST(ContractUninitialised, EveryEntryPointThrowsLogicError)
{
    Chain7 chain; // default constructed: no links
    ASSERT_FALSE(chain.initialized());

    const Vec7 q = Vec7::Zero();
    const rbs::PoseVec<double> pt = rbs::PoseVec<double>::Zero();

    expectThrows<std::logic_error>([&] { (void)chain.tr(q); }, "not initialized", "tr(q)");
    expectThrows<std::logic_error>([&] { (void)chain.fk(q); }, "not initialized", "fk(q)");
    expectThrows<std::logic_error>([&] { (void)chain.jacob(q); }, "not initialized", "jacob(q)");
    expectThrows<std::logic_error>([&] { (void)chain.pinvjacob(q); }, "not initialized", "pinvjacob(q)");
    expectThrows<std::logic_error>([&] { (void)chain.joints(); }, "not initialized", "joints()");
    expectThrows<std::logic_error>([&] { chain.joints(q); }, "not initialized", "joints(q)");
    expectThrows<std::logic_error>([&] { (void)chain.offsets(); }, "not initialized", "offsets()");
    expectThrows<std::logic_error>([&] { chain.offsets(q); }, "not initialized", "offsets(q)");
    expectThrows<std::logic_error>([&] { (void)chain.ik(pt, q); }, "not initialized", "ik(pt, q0)");
    expectThrows<std::logic_error>([&] { (void)chain.ik(pt, q, 1e-6, 100); }, "not initialized",
                                   "ik(pt, q0, tol, max_iter)");
    expectThrows<std::logic_error>([&] { (void)chain.ik(pt, 1e-6, 100); }, "not initialized", "ik(pt, tol, max_iter)");

    // the initialisation check runs before the index check, so a bad index is still a logic_error
    expectThrows<std::logic_error>([&] { (void)chain.tr(q, -1, 3); }, "not initialized", "tr(q, -1, 3)");
}

/* ================================================================ link count */

TEST(ContractLinkCount, ConstructionAndCreateRejectAnyCountOtherThanLinkNum)
{
    const auto links = robospace_test::xbot7Links();
    const std::vector<rbs::RoboLink<double>> zero;
    const std::vector<rbs::RoboLink<double>> fewer(links.begin(), links.end() - 1);
    std::vector<rbs::RoboLink<double>> more = links;
    more.push_back(links.front());

    expectThrows<std::invalid_argument>([&] { (void)Chain7("bad", zero); }, "links size", "constructor, 0 links");
    expectThrows<std::invalid_argument>([&] { (void)Chain7("bad", fewer); }, "links size", "constructor, 6 links");
    expectThrows<std::invalid_argument>([&] { (void)Chain7("bad", more); }, "links size", "constructor, 8 links");

    Chain7 chain;
    expectThrows<std::invalid_argument>([&] { chain.create("bad", zero); }, "links size", "create, 0 links");
    expectThrows<std::invalid_argument>([&] { chain.create("bad", fewer); }, "links size", "create, 6 links");
    EXPECT_FALSE(chain.initialized());

    // a failed create leaves the previous configuration (name / links / cache) untouched
    Chain7 configured("configured", links);
    const Vec7 q = Vec7::Constant(12.0);
    configured.fk(q, true);
    const rbs::MatX<4, 4, double> cached = configured.tr();
    EXPECT_FALSE(cached.isApprox(Eigen::Matrix4d::Identity(), 1e-6));

    expectThrows<std::invalid_argument>([&] { configured.create("broken", fewer); }, "links size", "failed create");
    EXPECT_EQ(configured.name(), "configured");
    EXPECT_EQ(configured.links().size(), 7u);
    EXPECT_TRUE(configured.tr().isApprox(cached, 0.0)); // the cache survived the failed create

    // create() with a valid list resets the cached transform
    configured.create("again", links);
    EXPECT_TRUE(configured.tr().isApprox(Eigen::Matrix4d::Identity(), 0.0));
}

/* ================================================================ qlim */

TEST(ContractQlim, ReversedLimitsAreRejectedOnConstructionAndOnTheSetter)
{
    // construction path
    expectThrows<std::invalid_argument>(
            [] { (void)rbs::RoboLink<double>("r", 0.0, 0.0, 0.0, 0.0, 0.0, { 90.0, -90.0 }, JointType::REVOLUTE); },
            "qlim", "revolute link constructor");
    expectThrows<std::invalid_argument>(
            [] { (void)rbs::RoboLink<double>("p", 0.0, 0.0, 0.0, 0.0, 0.0, { 50.0, 0.0 }, JointType::PRISMATIC); },
            "qlim", "prismatic link constructor");

    rbs::RoboLink<double> link("r", 0.0, 0.0, 0.0, 0.0, 0.0, { -90.0, 90.0 }, JointType::REVOLUTE);

    // create() path
    expectThrows<std::invalid_argument>(
            [&] { link.create("r", 0.0, 0.0, 0.0, 0.0, 0.0, { 1.0, -1.0 }, JointType::REVOLUTE); },
            "qlim", "link create()");

    // setter path - the previous limits must survive the rejected update
    expectThrows<std::invalid_argument>([&] { link.qlim({ 90.0, -90.0 }); }, "qlim", "link qlim() setter");
    EXPECT_NEAR(link.qlim()(0), -90.0, 1e-12);
    EXPECT_NEAR(link.qlim()(1), 90.0, 1e-12);

    // a valid, degenerate limit is accepted
    EXPECT_NO_THROW(link.qlim({ 0.0, 0.0 }));
}

/* ================================================================ joint limits */

TEST(ContractJointLimits, OutOfRangeValueIsRejectedWithTheJointIndex)
{
    Chain7 chain("narrow", narrowLinks(45.0));

    Vec7 q = Vec7::Zero();
    q(3) = 45.5;

    expectThrows<std::invalid_argument>([&] { (void)chain.fk(q); }, "q(3)", "fk");
    expectThrows<std::invalid_argument>([&] { (void)chain.fk(q); }, "out of range", "fk (range wording)");
    expectThrows<std::invalid_argument>([&] { (void)chain.fk(q); }, "got", "fk (value wording)");
    expectThrows<std::invalid_argument>([&] { (void)chain.jacob(q); }, "q(3)", "jacob");
    expectThrows<std::invalid_argument>([&] { chain.joints(q); }, "q(3)", "joints(q)");
    expectThrows<std::invalid_argument>([&] { (void)chain.pinvjacob(q); }, "q(3)", "pinvjacob");
    expectThrows<std::invalid_argument>([&] { (void)chain.ik(rbs::PoseVec<double>::Zero(), q); }, "q(3)", "ik initial guess");

    // the boundary itself is legal for every entry point that validates
    Vec7 edge = Vec7::Zero();
    edge(0) = 45.0;
    edge(6) = -45.0;
    EXPECT_NO_THROW((void)chain.fk(edge));
    EXPECT_NO_THROW((void)chain.jacob(edge));
    EXPECT_NO_THROW(chain.joints(edge));
    EXPECT_NO_THROW(chain.offsets(edge));

    // one ULP beyond the boundary is rejected (no tolerance, no angle wrapping)
    Vec7 over = Vec7::Zero();
    over(0) = 45.0 + 1e-9;
    expectThrows<std::invalid_argument>([&] { (void)chain.fk(over); }, "q(0)", "upper bound + 1e-9");

    Vec7 under = Vec7::Zero();
    under(6) = -45.0 - 1e-9;
    expectThrows<std::invalid_argument>([&] { (void)chain.fk(under); }, "q(6)", "lower bound - 1e-9");
}

/* ================================================================ euler order */

TEST(ContractEulerOrder, InvalidOrderIsRejectedEverywhereItIsUsed)
{
    const auto eul = rbs::VecX<3, double>::Zero();
    const auto pose = rbs::VecX<6, double>::Zero();
    const Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
    const Eigen::Matrix4d T = Eigen::Matrix4d::Identity();

    const std::string bad = "BAD";

    expectThrows<std::invalid_argument>([&] { (void)rbs::eul2rot<double, AngleUnit::DEG>(eul, bad); },
                                        "Invalid euler", "eul2rot");
    expectThrows<std::invalid_argument>([&] { (void)rbs::rot2eul<double, AngleUnit::DEG>(R, bad); },
                                        "Invalid euler", "rot2eul");
    expectThrows<std::invalid_argument>([&] { (void)rbs::tform2trvec<double, AngleUnit::DEG>(T, bad); },
                                        "Invalid euler", "tform2trvec");
    expectThrows<std::invalid_argument>([&] { (void)rbs::trvec2tform<double, AngleUnit::DEG>(pose, bad); },
                                        "Invalid euler", "trvec2tform");

    // fk always converts the transform to a pose, so the order is validated for any TASK_DIM
    Chain7 chain("xbot", robospace_test::xbot7Links());
    expectThrows<std::invalid_argument>([&] { (void)chain.fk(Vec7::Zero(), false, bad); }, "Invalid euler", "fk order");

    // ik validates the order for a 6-D pose task ...
    const rbs::VecX<6, double> pt = rbs::VecX<6, double>::Zero();
    expectThrows<std::invalid_argument>(
            [&] { (void)chain.ik(pt, Vec7::Zero(), 1e-6, 100, bad); }, "Invalid euler", "ik order (TASK_DIM 6)");

    // ... but a position task (TASK_DIM == 3) never evaluates it, so no exception is raised here
    rbs::RoboChain<3, 7, double, AngleUnit::DEG> position_chain("xbot-pos", robospace_test::xbot7Links());
    const Vec7 q_ref = Vec7::Constant(5.0);
    const rbs::VecX<3, double> target3 = position_chain.fk(q_ref).head<3>();
    // the initial guess already solves the target, so the solver returns before the iteration
    EXPECT_NO_THROW((void)position_chain.ik(target3, q_ref, 1e-6, 200, bad));
}

/* ================================================================ ik arguments and failure */

TEST(ContractIkArguments, NonPositiveToleranceAndIterationBudgetAreRejected)
{
    Chain7 chain("xbot", robospace_test::xbot7Links());
    const auto target = chain.fk(Vec7::Zero());
    const Vec7 q0 = Vec7::Zero();

    expectThrows<std::invalid_argument>([&] { (void)chain.ik(target, q0, 0.0); }, "tol", "tol == 0");
    expectThrows<std::invalid_argument>([&] { (void)chain.ik(target, q0, -1e-6); }, "tol", "tol < 0");
    expectThrows<std::invalid_argument>([&] { (void)chain.ik(target, q0, 1e-6, 0); }, "max_iter", "max_iter == 0");
    expectThrows<std::invalid_argument>([&] { (void)chain.ik(target, q0, 1e-6, -5); }, "max_iter", "max_iter < 0");
}

TEST(ContractIkFailure, UnreachableTargetThrowsRuntimeErrorWithTheResidual)
{
    Chain7 chain("xbot", robospace_test::xbot7Links());
    auto target = chain.fk(Vec7::Zero());
    target(0) += 5000.0; // the workspace is far smaller than 5000 mm

    expectThrows<std::runtime_error>(
            [&] { (void)chain.ik(target, Vec7::Zero(), 1e-8, 500); }, "converge", "unreachable target");
    expectThrows<std::runtime_error>(
            [&] { (void)chain.ik(target, Vec7::Zero(), 1e-8, 500); }, "error norm", "residual in the message");
}

TEST(ContractIkFailure, SingleJointStalledAgainstItsLimitReportsNonConvergence)
{
    // same structure as the reference, but the movable joint is clamped to +-1 deg while the
    // target comes from a 30 deg rotation: the joint saturates and the error cannot decrease
    const std::vector<rbs::RoboLink<double>> wide = {
        { "J1", 0.0, 0.0, 100.0, 0.0, 0.0, { -180.0, 180.0 }, JointType::REVOLUTE },
    };
    rbs::RoboChain<6, 1, double, AngleUnit::DEG> reference("wide", wide);
    const auto target = reference.fk(rbs::VecX<1, double>{ 30.0 });

    const std::vector<rbs::RoboLink<double>> narrow = {
        { "J1", 0.0, 0.0, 100.0, 0.0, 0.0, { -1.0, 1.0 }, JointType::REVOLUTE },
    };
    rbs::RoboChain<6, 1, double, AngleUnit::DEG> chain("narrow", narrow);

    expectThrows<std::runtime_error>(
            [&] { (void)chain.ik(target, rbs::VecX<1, double>::Zero(), 1e-9, 500); }, "converge", "stalled joint");
}

TEST(ContractIkFailure, FailedIkDoesNotWriteTheJointStateBack)
{
    Chain7 chain("xbot", robospace_test::xbot7Links());
    chain.joints(Vec7::Constant(11.0));
    const Vec7 before = chain.joints();

    auto target = chain.fk(Vec7::Zero());
    target(0) += 5000.0;

    // setj = true: the write back happens only after a successful solve
    EXPECT_THROW(chain.ik(target, 1e-8, 500, true), std::runtime_error);
    EXPECT_TRUE(chain.joints().isApprox(before, 0.0));
}

/* ================================================================ tr index contract */

TEST(ContractTransform, InvalidSubChainIndicesAreRejected)
{
    Chain7 chain("xbot", robospace_test::xbot7Links());
    const Vec7 q = Vec7::Zero();

    expectThrows<std::invalid_argument>([&] { (void)chain.tr(q, -1, 3); }, "j_start and j_end", "negative start");
    expectThrows<std::invalid_argument>([&] { (void)chain.tr(q, 0, 8); }, "j_start and j_end", "end > LINK_NUM");
    expectThrows<std::invalid_argument>([&] { (void)chain.tr(q, 3, 3); }, "j_start and j_end", "start == end");
    expectThrows<std::invalid_argument>([&] { (void)chain.tr(q, 5, 2); }, "j_start and j_end", "start > end");
    expectThrows<std::invalid_argument>([&] { (void)chain.tr(q, 7, 7); }, "j_start and j_end", "start == end == n");
    expectThrows<std::invalid_argument>([&] { (void)chain.tr(q, 8, 9); }, "j_start and j_end", "start > n");

    // the full range and every proper sub range are valid
    EXPECT_NO_THROW((void)chain.tr(q, 0, 7));
    EXPECT_NO_THROW((void)chain.tr(q, 0, 1));
    EXPECT_NO_THROW((void)chain.tr(q, 6, 7));
    EXPECT_TRUE(chain.tr(q, 6, 7).allFinite());
}

TEST(ContractTransform, TrDoesNotValidateJointLimitsWhileFkJacobAndIkDo)
{
    // documented contract: tr() uses the joint values as given (it is the low level transform
    // helper), so an out of range value silently produces a transform instead of throwing;
    // fk / jacob / joints / ik validate the limits instead
    Chain7 chain("narrow", narrowLinks(45.0));

    Vec7 wild = Vec7::Constant(1000.0);
    EXPECT_NO_THROW((void)chain.tr(wild));
    EXPECT_TRUE(chain.tr(wild).allFinite());

    expectThrows<std::invalid_argument>([&] { (void)chain.fk(wild); }, "out of range", "fk validates");
    expectThrows<std::invalid_argument>([&] { (void)chain.jacob(wild); }, "out of range", "jacob validates");
    expectThrows<std::invalid_argument>([&] { chain.joints(wild); }, "out of range", "joints validates");
    expectThrows<std::invalid_argument>([&] { (void)chain.ik(rbs::PoseVec<double>::Zero(), wild); },
                                        "out of range", "ik validates the initial guess");
}

/* ================================================================ joint state */

TEST(ContractJointState, FailedJointsWriteLeavesTheStateUnchanged)
{
    Chain7 chain("narrow", narrowLinks(45.0));

    Vec7 good = Vec7::Constant(10.0);
    chain.joints(good);
    EXPECT_TRUE(chain.joints().isApprox(good, 1e-12));

    // the *last* joint is out of range: validation precedes the write, so earlier joints
    // must not be updated either
    Vec7 bad = good;
    bad(6) = 90.0;
    expectThrows<std::invalid_argument>([&] { chain.joints(bad); }, "q(6)", "last joint out of range");
    EXPECT_TRUE(chain.joints().isApprox(good, 0.0));

    // the *first* joint is out of range as well
    Vec7 bad_first = good;
    bad_first(0) = -90.0;
    expectThrows<std::invalid_argument>([&] { chain.joints(bad_first); }, "q(0)", "first joint out of range");
    EXPECT_TRUE(chain.joints().isApprox(good, 0.0));
}

TEST(ContractJointState, OffsetsAreNotRangeValidatedAndDoNotTouchTheJointState)
{
    // offsets() only requires an initialised chain: the offset is a modelling constant, its
    // value is not compared against qlim
    Chain7 chain("narrow", narrowLinks(45.0));
    const Vec7 q = Vec7::Constant(7.0);
    chain.joints(q);

    const Vec7 big_offset = Vec7::Constant(100.0); // larger than the +-45 deg limit
    EXPECT_NO_THROW(chain.offsets(big_offset));
    EXPECT_TRUE(chain.offsets().isApprox(big_offset, 1e-12));
    EXPECT_TRUE(chain.joints().isApprox(q, 1e-12)); // setting offsets does not change the state

    // the offset shifts the joint variable: the zero-joint pose of the offset model equals
    // the original (wide limit) model evaluated at q = offset
    Chain7 reference("wide", robospace_test::xbot7Links());
    EXPECT_TRUE(chain.tr(Vec7::Zero()).isApprox(reference.tr(big_offset), 1e-9));
}

TEST(ContractJointState, JointsRoundTripIsExactForCentredValues)
{
    // the state is stored in radians and returned in UNIT, so a deg -> rad -> deg round trip
    // is not bit exact in general; at 45 deg it happens to be exact (see precision_test.cpp for
    // the recorded 8 ULP deviation at 15 deg), which is why state comparisons must use a
    // tolerance of at least 1e-12 instead of an exact comparison
    Chain7 chain("wide", robospace_test::xbot7Links());
    const Vec7 q = Vec7::Constant(45.0);
    chain.joints(q);
    EXPECT_NEAR(chain.joints()(0), 45.0, 1e-12);
}
