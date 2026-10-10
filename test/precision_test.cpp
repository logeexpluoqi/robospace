/**
 * @file precision_test.cpp
 * @brief Unit / precision / type cross product: every combination of
 *        {TASK_DIM 3, TASK_DIM 6} x {DEG, RAD} x {float, double} is instantiated and checked,
 *        plus the recorded deg -> rad -> deg round trip deviation that motivates the
 *        "never compare joint state bitwise" convention.
 *
 *        Model (same 6R geometry for all eight combinations, only the template arguments and
 *        the unit of the angular DH parameters change):
 *          alpha = {0, 90, -90, 90, -90, 90} deg, d = {100, 0, 300, 0, 250, 0} mm, a = 0,
 *          joint limits +-360 deg (== +-pi rad).
 *
 *        Why a fixed model per combination: it makes the task-dimension / unit / scalar
 *        cross product explicit while keeping the kinematics identical, so a difference can
 *        only come from the template arguments.
 *
 * ---------------------------------------------------------------------------------------
 * Measured data (recorded after running the checks below)
 * ---------------------------------------------------------------------------------------
 *  Cross unit (double): the same physical configuration gives
 *      |T_deg(q_deg) - T_rad(q_rad)|          = 0.0        (tolerance 1e-9)
 *      |J_deg(q_deg) - J_rad(q_rad)|          = 0.0        (tolerance 1e-9)
 *      |p_deg - p_rad|                        = 0.0        (position, tolerance 1e-9)
 *      |eul_deg - rad2deg(eul_rad)|           <= 2e-13     (orientation, tolerance 1e-9)
 *    i.e. the transform and its Jacobian are unit agnostic; only the reported attitude is
 *    expressed in the chain unit.
 *
 *  deg -> rad -> deg round trip through the joint state (revolute link, UNIT = DEG):
 *      15 deg  -> 14.999999999999998  (deviation -1.776e-15, ~ 8 ULP)
 *      30 deg  -> 29.999999999999996  (deviation -3.553e-15, ~16 ULP)
 *      60 deg  -> 59.999999999999993  (deviation -7.105e-15, ~32 ULP)
 *     120 deg  -> 119.99999999999999  (deviation -1.421e-14, ~64 ULP)
 *      45 deg  -> 45                 (deviation  0.0, exact - hence a tolerance of at least
 *                                     1e-12 is required, an exact comparison is not safe)
 *    The same read back at chain level (joints(q) then joints()) shows the 15 deg deviation.
 *
 *  IK, three fixed generic targets, target built from fk(), max_iter 8000:
 *      float, tol 1e-4, zero initial guess : 4/4 combinations converge, worst residual 8.9e-05
 *      float, tol 1e-4, perturbed start    : 4/4 combinations converge, worst residual 9.2e-05
 *      double, tol 1e-10, perturbed start  : 4/4 combinations converge, worst residual 2.3e-11
 *    (the assertions use < 1e-3 for float and < 1e-8 for double, i.e. one to two orders of
 *     magnitude of margin over the measured values)
 *  RAD chain state / offset round trip: max |read back - written| = 0.0 (exact, since with
 *    UNIT = RAD the state is stored and returned without any conversion).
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

    constexpr double kUnitTol = 1e-9;

    /**
     * @brief The 6R arm used for every unit / scalar combination
     */
    template<typename FP, AngleUnit UNIT>
    std::vector<rbs::RoboLink<FP, UNIT>> armLinks()
    {
        const FP half = (UNIT == AngleUnit::DEG) ? FP(90) : FP(rbs::kPi<FP> / 2);
        const FP neg_half = (UNIT == AngleUnit::DEG) ? FP(-90) : FP(-rbs::kPi<FP> / 2);
        const FP limit = (UNIT == AngleUnit::DEG) ? FP(360) : FP(rbs::kPi<FP>);
        return {
            { "L1", FP(0), FP(0), FP(100), FP(0), FP(0), { -limit, limit }, JointType::REVOLUTE },
            { "L2", half, FP(0), FP(0), FP(0), FP(0), { -limit, limit }, JointType::REVOLUTE },
            { "L3", neg_half, FP(0), FP(300), FP(0), FP(0), { -limit, limit }, JointType::REVOLUTE },
            { "L4", half, FP(0), FP(0), FP(0), FP(0), { -limit, limit }, JointType::REVOLUTE },
            { "L5", neg_half, FP(0), FP(250), FP(0), FP(0), { -limit, limit }, JointType::REVOLUTE },
            { "L6", half, FP(0), FP(0), FP(0), FP(0), { -limit, limit }, JointType::REVOLUTE },
        };
    }

    // three generic target configurations, in degrees
    std::vector<rbs::VecX<6, double>> targetConfigs()
    {
        return {
            { 20.0, -30.0, 45.0, -60.0, 75.0, -15.0 },
            { -40.0, 25.0, -55.0, 35.0, -20.0, 50.0 },
            { 35.0, 55.0, 20.0, -40.0, 30.0, 65.0 },
        };
    }

    /**
     * @brief Build the target pose in the chain unit and turn a degrees configuration into it
     */
    template<typename FP, AngleUnit UNIT>
    rbs::VecX<6, FP> toChainUnit(const rbs::VecX<6, double> &q_deg)
    {
        if(UNIT == AngleUnit::RAD) {
            return rbs::deg2rad<6, FP>(q_deg.template cast<FP>());
        }
        return q_deg.template cast<FP>();
    }

    /**
     * @brief Check that fk / jacob / tr / pinvjacob are finite and that IK converges for the
     *        fixed targets of this combination
     *
     * @param max_residual asserted upper bound of the pose error norm
     */
    template<int TASK_DIM, typename FP, AngleUnit UNIT>
    void checkCombination(const std::string &label, FP tol, bool perturbed, int iters, double max_residual)
    {
        using ChainT = rbs::RoboChain<TASK_DIM, 6, FP, UNIT>;
        ChainT chain(label, armLinks<FP, UNIT>());

        for(const auto &q_deg : targetConfigs()) {
            const auto qt = toChainUnit<FP, UNIT>(q_deg);
            const auto full = chain.fk(qt);
            const typename ChainT::Pose target = full.template head<TASK_DIM>();

            const Eigen::Matrix<FP, 3, 3> R = chain.tr(qt).template block<3, 3>(0, 0);
            EXPECT_TRUE(full.allFinite()) << label;
            EXPECT_TRUE(chain.jacob(qt).allFinite()) << label;
            EXPECT_TRUE(chain.tr(qt).allFinite()) << label;
            EXPECT_TRUE(chain.pinvjacob(qt).allFinite()) << label;
            EXPECT_GT(R.determinant(), FP(0)) << label;

            // a well conditioned start: the target configuration, optionally perturbed
            rbs::VecX<6, FP> q0 = qt;
            if(perturbed) {
                const FP pert = (UNIT == AngleUnit::DEG) ? FP(2) : FP(rbs::kPi<FP> / 90); // 2 deg
                for(int i = 0; i < 6; ++i) {
                    q0(i) += ((i % 2) ? FP(-1) : FP(1)) * pert;
                }
            } else {
                q0.setZero();
            }

            const auto q = chain.ik(target, q0, tol, iters);
            EXPECT_TRUE(q.allFinite()) << label;
            const double residual = (chain.fk(q).template head<TASK_DIM>() - target).template cast<double>().norm();
            EXPECT_LT(residual, max_residual) << label;
        }
    }

} // namespace

/* ================================================================ unit cross consistency */

TEST(PrecisionUnits, DegreeAndRadianChainsDescribeTheSamePhysicalConfiguration)
{
    using DegChain = rbs::RoboChain<6, 6, double, AngleUnit::DEG>;
    using RadChain = rbs::RoboChain<6, 6, double, AngleUnit::RAD>;
    DegChain deg_chain("deg", armLinks<double, AngleUnit::DEG>());
    RadChain rad_chain("rad", armLinks<double, AngleUnit::RAD>());

    for(const auto &q_deg : targetConfigs()) {
        const auto q_rad = rbs::deg2rad<6, double>(q_deg);

        // transform and Jacobian are unit agnostic
        EXPECT_LT((deg_chain.tr(q_deg) - rad_chain.tr(q_rad)).cwiseAbs().maxCoeff(), kUnitTol);
        EXPECT_LT((deg_chain.jacob(q_deg) - rad_chain.jacob(q_rad)).cwiseAbs().maxCoeff(), kUnitTol);

        // the pose translation is unit agnostic, the attitude is reported in the chain unit
        const auto pose_deg = deg_chain.fk(q_deg);
        const auto pose_rad = rad_chain.fk(q_rad);
        EXPECT_LT((pose_deg.head<3>() - pose_rad.head<3>()).norm(), kUnitTol);
        EXPECT_LT((pose_deg.tail<3>() - rbs::rad2deg<3, double>(pose_rad.tail<3>())).norm(), kUnitTol);

        // the joint state reads back in each chain's own unit
        deg_chain.joints(q_deg);
        rad_chain.joints(q_rad);
        EXPECT_LT((deg_chain.joints() - rbs::rad2deg<6, double>(rad_chain.joints())).norm(), kUnitTol);
    }

    // a position task (TASK_DIM 3) is unit agnostic for the same reason
    rbs::RoboChain<3, 6, double, AngleUnit::DEG> deg_pos("deg-pos", armLinks<double, AngleUnit::DEG>());
    rbs::RoboChain<3, 6, double, AngleUnit::RAD> rad_pos("rad-pos", armLinks<double, AngleUnit::RAD>());
    for(const auto &q_deg : targetConfigs()) {
        const auto q_rad = rbs::deg2rad<6, double>(q_deg);
        EXPECT_LT((deg_pos.jacob(q_deg) - rad_pos.jacob(q_rad)).cwiseAbs().maxCoeff(), kUnitTol);
        EXPECT_LT((deg_pos.fk(q_deg).head<3>() - rad_pos.fk(q_rad).head<3>()).norm(), kUnitTol);
    }
}

TEST(PrecisionUnits, RadianChainStateAndOffsetRoundTripIsExact)
{
    rbs::RoboChain<6, 6, double, AngleUnit::RAD> chain("rad", armLinks<double, AngleUnit::RAD>());

    const auto q = rbs::deg2rad<6, double>(targetConfigs()[0]);
    chain.joints(q);
    // with UNIT = RAD the state is stored and returned without any conversion, so the round
    // trip is bit exact
    EXPECT_LT((chain.joints() - q).cwiseAbs().maxCoeff(), 1e-12);
    EXPECT_TRUE(chain.joints().isApprox(q, 0.0));

    const auto off = rbs::deg2rad<6, double>(rbs::VecX<6, double>::Constant(7.0));
    chain.offsets(off);
    EXPECT_LT((chain.offsets() - off).cwiseAbs().maxCoeff(), 1e-12);
    EXPECT_TRUE(chain.offsets().isApprox(off, 0.0));
    // the same offset seen through the degree accessor
    EXPECT_NEAR(chain.links()[0].offset(AngleUnit::DEG), 7.0, 1e-12);
    EXPECT_NEAR(chain.links()[3].offset(AngleUnit::RAD), rbs::deg2rad(7.0), 1e-15);
}

/* ================================================================ deg -> rad -> deg ULP */

TEST(PrecisionUnits, DegreeRadianDegreeRoundTripIsNotBitExact)
{
    // The joint state is stored in radians (RoboLink stores q_ in rad and converts on read), so a
    // deg -> rad -> deg round trip loses a few ULP. This is a recorded, expected phenomenon, not
    // a bug: it only means that joint state comparisons must use a tolerance (>= 1e-12) and that
    // assertions like isApprox(x, 0.0) on a converted value are unsafe.
    rbs::RoboLink<double> link("L", 0.0, 0.0, 100.0, 0.0, 0.0, { -360, 360 }, JointType::REVOLUTE);

    struct Case {
        double value;
        double measured_deviation; // recorded from this build
    };
    const std::vector<Case> cases = {
        { 15.0, -1.776e-15 },
        { 30.0, -3.553e-15 },
        { 60.0, -7.105e-15 },
        { 120.0, -1.421e-14 },
    };

    for(const auto &c : cases) {
        link.q(c.value, AngleUnit::DEG);
        const double back = link.q(AngleUnit::DEG);
        const double deviation = back - c.value;

        // NOT bit exact ...

        EXPECT_NE(deviation, 0.0) << "value " << c.value;
        // ... so a converted value must never be compared with 0.0 / exact equality
        EXPECT_FALSE(std::abs(deviation) <= 0.0) << "value " << c.value;
        // ... but it is far below any physically meaningful tolerance
        EXPECT_LT(std::abs(deviation), 1e-12) << "value " << c.value;
        // ... and the expected magnitude was recorded above
        EXPECT_NEAR(std::abs(deviation), std::abs(c.measured_deviation), 1e-16) << "value " << c.value;
    }

    // a value whose radian image happens to be exact (45 deg) round trips exactly, which is
    // exactly why the binary comparison above is unsafe for the OTHER values
    link.q(45.0, AngleUnit::DEG);
    EXPECT_EQ(link.q(AngleUnit::DEG), 45.0);

    // the same phenomenon through the chain level joint state
    robospace_test::Chain7 chain("xbot", robospace_test::xbot7Links());
    const rbs::VecX<7, double> q = rbs::VecX<7, double>::Constant(15.0);
    chain.joints(q);
    const double back = chain.joints()(0);
    EXPECT_NE(back - 15.0, 0.0);
    EXPECT_LT(std::abs(back - 15.0), 1e-12);
    EXPECT_TRUE(chain.joints().isApprox(q, 1e-12)); // the documented safe comparison
}

/* ================================================================ the 8 combinations */

TEST(PrecisionCombinations, FloatChainsAreFiniteAndInverseKinematicsConverges)
{
    // tol = 1e-4 is the loose end of the documented range; the measured residual stays below
    // 9e-5 for every float combination and both initial guess policies (see the file header)
    checkCombination<6, float, AngleUnit::DEG>("6-DEG-float", 1e-4f, true, 8000, 1e-3);
    checkCombination<6, float, AngleUnit::RAD>("6-RAD-float", 1e-4f, true, 8000, 1e-3);
    checkCombination<3, float, AngleUnit::DEG>("3-DEG-float", 1e-4f, true, 8000, 1e-3);
    checkCombination<3, float, AngleUnit::RAD>("3-RAD-float", 1e-4f, true, 8000, 1e-3);

    checkCombination<6, float, AngleUnit::DEG>("6-DEG-float-zero", 1e-4f, false, 8000, 1e-3);
    checkCombination<6, float, AngleUnit::RAD>("6-RAD-float-zero", 1e-4f, false, 8000, 1e-3);
    checkCombination<3, float, AngleUnit::DEG>("3-DEG-float-zero", 1e-4f, false, 8000, 1e-3);
    checkCombination<3, float, AngleUnit::RAD>("3-RAD-float-zero", 1e-4f, false, 8000, 1e-3);
}

TEST(PrecisionCombinations, DoubleChainsSolveWithHighAccuracy)
{
    // double plus tol = 1e-10 reaches ~2e-11 (measured worst over the four combinations)
    checkCombination<6, double, AngleUnit::DEG>("6-DEG-double", 1e-10, true, 6000, 1e-8);
    checkCombination<6, double, AngleUnit::RAD>("6-RAD-double", 1e-10, true, 6000, 1e-8);
    checkCombination<3, double, AngleUnit::DEG>("3-DEG-double", 1e-10, true, 6000, 1e-8);
    checkCombination<3, double, AngleUnit::RAD>("3-RAD-double", 1e-10, true, 6000, 1e-8);
}

TEST(PrecisionCombinations, FloatAndDoubleDescribeTheSamePhysicalPose)
{
    // the float chain must agree with the double chain of the same geometry to float precision.
    //
    // NOTE on the local variable types below: `chain.fk(...)` returns a vector BY VALUE, so an
    // expression such as `auto p = chain.fk(q).cast<double>()` would keep a view (not a copy)
    // of that temporary; spelling the concrete type out copies it and keeps the test valid.
    rbs::RoboChain<6, 6, float, AngleUnit::DEG> fchain("float", armLinks<float, AngleUnit::DEG>());
    rbs::RoboChain<6, 6, double, AngleUnit::DEG> dchain("double", armLinks<double, AngleUnit::DEG>());

    for(const auto &q_deg : targetConfigs()) {
        const rbs::VecX<6, float> qf = q_deg.cast<float>();
        const rbs::PoseVec<double> pf = fchain.fk(qf).cast<double>();
        const rbs::PoseVec<double> pd = dchain.fk(q_deg);
        EXPECT_LT((pf - pd).cwiseAbs().maxCoeff(), 1e-2); // mm / deg, float epsilon scale

        const Eigen::Matrix4d Tf = fchain.tr(qf).cast<double>();
        const Eigen::Matrix4d Td = dchain.tr(q_deg);
        EXPECT_LT((Tf - Td).cwiseAbs().maxCoeff(), 1e-2);
    }
}
