/**
 * @file sweep_test.cpp
 * @brief Parameterised batch sweeps over several robot models with FIXED seeds: forward
 *        kinematics against the independent reference, the analytic Jacobian against central
 *        differences, the sub-chain multiplicativity of tr(), and batch inverse kinematics
 *        success rates.
 *
 *        Every sample is reproducible: the joint values come from
 *        robospace_test::randomJoints() (an LCG seeded with an explicit constant), so the
 *        numbers printed below are stable across runs, compilers and optimisation levels.
 *
 * Models under sweep (>= 4 different kinematic structures, task dimension 3 and 6):
 *   Arm6    : 6R,      TASK_DIM 6, N = 6, alpha = {0,90,-90,90,-90,90} deg, d = {100,0,300,0,250,0} mm
 *   Arm7    : 7R,      TASK_DIM 6, N = 7, alpha = {0,90,-90,90,-90,90,-90} deg,
 *                                       d = {150,0,400,0,300,0,100} mm
 *   Rrp     : RRP,     TASK_DIM 3, N = 3, alpha = 0, a = {0,300,250} mm, d = {100,0,0} mm
 *   Gantry3P: PPP,     TASK_DIM 3, N = 3, axis directions z / -y / x
 *   Gantry3R: PPP+3R,  TASK_DIM 6, N = 6
 * The parameter tables are repeated here so that this file stays self contained; they are the
 * ones already used by the model specific suites (robot_arm6/7, robot_prismatic, robot_arm3).
 *
 * ---------------------------------------------------------------------------------------
 * Measured data (50 samples per model, central difference step h = 1e-5)
 * ---------------------------------------------------------------------------------------
 *   model     | max |tr - ref_fk| | max |Jv - Jv_num| | max |Jw - Jw_num| | max sub-chain dev
 *   Arm6      |      8.5e-14      |      4.6e-07      |      8.7e-08      |     1.1e-13
 *   Arm7      |      1.1e-13      |      6.2e-07      |      8.7e-08      |     2.3e-13
 *   Rrp       |      5.7e-14      |      4.2e-07      |         (n/a)     |     5.7e-14
 *   Gantry3P  |      0.0          |      2.5e-09      |         (n/a)     |     2.8e-14
 *   Gantry3R  |      5.7e-14      |      3.9e-07      |      8.7e-08      |     5.7e-14
 * (values are the max over all 50 samples; the linear part of the numeric derivative saturates
 *  around 5e-7 because the central difference step h = 1e-5 deg is already at the rounding
 *  limit of a transform with entries of a few hundred mm; the angular part carries an O(h)
 *  asymmetry of the reference helper of about 0.5 * h_rad, which is 8.7e-8 for h = 1e-5 deg.)
 *
 * ---------------------------------------------------------------------------------------
 * Measured IK batch data (24 samples per model, tol = 1e-8, max_iter = 6000,
 * target built from a random configuration, random initial guess, both inside the limits)
 * ---------------------------------------------------------------------------------------
 *   model     | target seeds  | guess seeds   | success | worst residual (norm)
 *   Arm6      | 5001 .. 5024  | 6001 .. 6024  |  23/24  | 4.3e-09  (seed 5003 does not converge)
 *   Arm7      | 7001 .. 7024  | 8001 .. 8024  |  24/24  | 3.9e-09
 *   Rrp       | 51001..51024  | 52001..52024  |  24/24  | 1.2e-09
 *   Gantry3P  | 53001..53024  | 54001..54024  |  24/24  | 3.8e-09
 *   Gantry3R  | 55001..55024  | 56001..56024  |  24/24  | 1.8e-08
 * A sample that does not converge must throw std::runtime_error (the catch below asserts the
 * exception type implicitly - only runtime_error is caught - and its "converge" message).
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "test_helpers.h"
#include "test_models.h"

namespace rbs = robospace;
using rbs::AngleUnit;
using rbs::JointType;

namespace {

    /* ------------------------------------------------------------------ models */

    using Arm6 = rbs::RoboChain<6, 6, double, AngleUnit::DEG>;
    using Arm7 = rbs::RoboChain<6, 7, double, AngleUnit::DEG>;
    using Rrp = rbs::RoboChain<3, 3, double, AngleUnit::DEG>;
    using Gantry3P = rbs::RoboChain<3, 3, double, AngleUnit::DEG>;
    using Gantry3R = rbs::RoboChain<6, 6, double, AngleUnit::DEG>;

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

    std::vector<rbs::RoboLink<double>> rrpLinks()
    {
        return {
            { "J1", 0.0, 0.0, 100.0, 0.0, 0.0, { -180, 180 }, JointType::REVOLUTE },
            { "J2", 0.0, 300.0, 0.0, 0.0, 0.0, { -180, 180 }, JointType::REVOLUTE },
            { "J3", 0.0, 250.0, 0.0, 0.0, 0.0, { 0, 500 }, JointType::PRISMATIC },
        };
    }

    std::vector<rbs::RoboLink<double>> gantry3pLinks()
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

    /* ------------------------------------------------------------------ samplers (fixed seeds) */

    // revolute-only arm, +-150 deg
    template<int N>
    rbs::VecX<N, double> armSample(unsigned seed)
    {
        return robospace_test::randomJoints<rbs::VecX<N, double>>(N, 150.0, seed);
    }

    // RRP: revolute joints +-170 deg (limits +-180), prismatic folded into [193, 307] mm
    rbs::VecX<3, double> rrpSample(unsigned seed)
    {
        rbs::VecX<3, double> q = robospace_test::randomJoints<rbs::VecX<3, double>>(3, 170.0, seed);
        q(1) = 90.0 + q(1) / 3.0;
        q(2) = 250.0 + q(2) / 3.0;
        return q;
    }

    rbs::VecX<3, double> gantry3pSample(unsigned seed)
    {
        return robospace_test::randomJoints<rbs::VecX<3, double>>(3, 400.0, seed);
    }

    // PPP + 3R: prismatic joints scaled to +-300 mm
    rbs::VecX<6, double> gantry3rSample(unsigned seed)
    {
        rbs::VecX<6, double> q = robospace_test::randomJoints<rbs::VecX<6, double>>(6, 150.0, seed);
        for(int i = 0; i < 3; ++i) {
            q(i) *= 2.0;
        }
        return q;
    }

    /* ------------------------------------------------------------------ generic sweep */

    template<typename ChainT>
    struct SweepStats {
        double fk_dev{ 0.0 };
        double jac_lin_dev{ 0.0 };
        double jac_ang_dev{ 0.0 };
        double tr_split_dev{ 0.0 };
    };

    template<typename ChainT, typename Sampler>
    SweepStats<ChainT> runSweep(ChainT &chain,
                               const std::vector<rbs::RoboLink<double>> &links,
                               int samples,
                               Sampler sampler,
                               double h = 1e-5)
    {
        using VecT = typename ChainT::JointVector;
        constexpr int N = ChainT::link_num;
        constexpr int TASK = ChainT::task_dim;

        SweepStats<ChainT> s;
        for(int k = 0; k < samples; ++k) {
            const VecT q = sampler(static_cast<unsigned>(k) + 1u);

            // (1) forward kinematics vs the independent reference implementation
            const Eigen::Matrix4d T = chain.tr(q);
            s.fk_dev = std::max(s.fk_dev, (T - robospace_test::ref_fk(links, q)).cwiseAbs().maxCoeff());

            // (2) analytic Jacobian vs central differences, linear and angular rows separately
            const Eigen::MatrixXd J = chain.jacob(q);
            const Eigen::MatrixXd Jn = robospace_test::numericJacobian(chain, q, h);
            s.jac_lin_dev = std::max(s.jac_lin_dev, (J.topRows(3) - Jn.topRows(3)).cwiseAbs().maxCoeff());
            if constexpr(TASK == 6) {
                s.jac_ang_dev =
                        std::max(s.jac_ang_dev, (J.bottomRows(3) - Jn.bottomRows(3)).cwiseAbs().maxCoeff());
            }

            // (3) sub-chain multiplicativity: T(0,k) T(k,n) == T(0,n)
            const int split = 1 + (k % (N - 1));
            s.tr_split_dev = std::max(
                    s.tr_split_dev,
                    (chain.tr(q, 0, split) * chain.tr(q, split, N) - chain.tr(q, 0, N)).cwiseAbs().maxCoeff());
        }
        return s;
    }

    template<typename ChainT>
    struct IkStats {
        int ok{ 0 };
        int failed{ 0 };
        double worst{ 0.0 };
        std::string failed_seeds;
    };

    template<typename ChainT, typename Sampler>
    IkStats<ChainT> runIk(ChainT &chain,
                          double tol,
                          int iters,
                          int samples,
                          unsigned target_seed0,
                          unsigned guess_seed0,
                          Sampler sampler)
    {
        constexpr int TASK = ChainT::task_dim;

        IkStats<ChainT> s;
        for(int k = 0; k < samples; ++k) {
            const unsigned target_seed = target_seed0 + static_cast<unsigned>(k);
            const unsigned guess_seed = guess_seed0 + static_cast<unsigned>(k);

            const auto qt = sampler(target_seed);
            const auto full = chain.fk(qt);
            const typename ChainT::Pose target = full.template head<TASK>();
            const auto q0 = sampler(guess_seed);

            try {
                const auto q = chain.ik(target, q0, tol, iters);
                const double res = (chain.fk(q).template head<TASK>() - target).norm();
                s.worst = std::max(s.worst, res);
                ++s.ok;
            } catch(const std::runtime_error &e) {
                // a non-converging sample must be reported as a runtime_error naming convergence
                EXPECT_NE(std::string(e.what()).find("converge"), std::string::npos)
                        << "target seed=" << target_seed << ": " << e.what();
                s.failed_seeds += std::to_string(target_seed) + " ";
                ++s.failed;
            }
        }
        return s;
    }

    constexpr int kSweepSamples = 50;
    constexpr int kIkSamples = 24;

} // namespace

/* ================================================================ Jacobian / FK sweeps */

TEST(SweepArm6, ForwardKinematicsJacobianAndSubChainsOver50Samples)
{
    Arm6 chain("arm6", arm6Links());
    const auto s = runSweep<Arm6>(chain, arm6Links(), kSweepSamples, armSample<6>);

    EXPECT_LT(s.fk_dev, 1e-9);         // measured 8.5e-14
    EXPECT_LT(s.jac_lin_dev, 1e-4);    // measured 4.6e-07
    EXPECT_LT(s.jac_ang_dev, 1e-6);    // measured 8.7e-08
    EXPECT_LT(s.tr_split_dev, 1e-9);   // measured 1.1e-13
}

TEST(SweepArm7, ForwardKinematicsJacobianAndSubChainsOver50Samples)
{
    Arm7 chain("arm7", arm7Links());
    const auto s = runSweep<Arm7>(chain, arm7Links(), kSweepSamples, armSample<7>);

    EXPECT_LT(s.fk_dev, 1e-9);         // measured 1.1e-13
    EXPECT_LT(s.jac_lin_dev, 1e-4);    // measured 6.2e-07
    EXPECT_LT(s.jac_ang_dev, 1e-6);    // measured 8.7e-08
    EXPECT_LT(s.tr_split_dev, 1e-9);   // measured 2.3e-13
}

TEST(SweepRrp, ForwardKinematicsJacobianAndSubChainsOver50Samples)
{
    Rrp chain("rrp", rrpLinks());
    const auto s = runSweep<Rrp>(chain, rrpLinks(), kSweepSamples, rrpSample);

    EXPECT_LT(s.fk_dev, 1e-9);         // measured 5.7e-14
    EXPECT_LT(s.jac_lin_dev, 1e-4);    // measured 4.2e-07
    EXPECT_EQ(s.jac_ang_dev, 0.0);     // a position task exposes the linear rows only
    EXPECT_LT(s.tr_split_dev, 1e-9);   // measured 5.7e-14
}

TEST(SweepGantry3P, ForwardKinematicsJacobianAndSubChainsOver50Samples)
{
    Gantry3P chain("gantry3p", gantry3pLinks());
    const auto s = runSweep<Gantry3P>(chain, gantry3pLinks(), kSweepSamples, gantry3pSample);

    EXPECT_LT(s.fk_dev, 1e-9);         // measured exactly 0 (pure translations)
    EXPECT_LT(s.jac_lin_dev, 1e-4);    // measured 2.5e-09
    EXPECT_EQ(s.jac_ang_dev, 0.0);
    EXPECT_LT(s.tr_split_dev, 1e-9);   // measured 2.8e-14
}

TEST(SweepGantry3R, ForwardKinematicsJacobianAndSubChainsOver50Samples)
{
    Gantry3R chain("gantry3r", gantry3rLinks());
    const auto s = runSweep<Gantry3R>(chain, gantry3rLinks(), kSweepSamples, gantry3rSample);

    EXPECT_LT(s.fk_dev, 1e-9);         // measured 5.7e-14
    EXPECT_LT(s.jac_lin_dev, 1e-4);    // measured 3.9e-07
    EXPECT_LT(s.jac_ang_dev, 1e-6);    // measured 8.7e-08
    EXPECT_LT(s.tr_split_dev, 1e-9);   // measured 5.7e-14
}

/* ================================================================ IK batch sweeps */

TEST(SweepIkArm6, BatchSuccessRateAndWorstResidual)
{
    Arm6 chain("arm6", arm6Links());
    const auto s = runIk<Arm6>(chain, 1e-8, 6000, kIkSamples, 5001u, 6001u, armSample<6>);

    EXPECT_EQ(s.ok + s.failed, kIkSamples);
    EXPECT_GE(s.ok, 23);          // measured 23/24 (seed 5003 does not converge)
    EXPECT_LT(s.worst, 1e-6);     // measured 4.3e-09
}

TEST(SweepIkArm7, BatchSuccessRateAndWorstResidual)
{
    Arm7 chain("arm7", arm7Links());
    const auto s = runIk<Arm7>(chain, 1e-8, 6000, kIkSamples, 7001u, 8001u, armSample<7>);

    EXPECT_EQ(s.ok + s.failed, kIkSamples);
    EXPECT_GE(s.ok, 24);          // measured 24/24
    EXPECT_LT(s.worst, 1e-6);     // measured 3.9e-09
}

TEST(SweepIkRrp, BatchSuccessRateAndWorstResidual)
{
    Rrp chain("rrp", rrpLinks());
    const auto s = runIk<Rrp>(chain, 1e-8, 6000, kIkSamples, 51001u, 52001u, rrpSample);

    EXPECT_EQ(s.ok + s.failed, kIkSamples);
    EXPECT_GE(s.ok, 24);          // measured 24/24
    EXPECT_LT(s.worst, 1e-6);     // measured 1.2e-09
}

TEST(SweepIkGantry3P, BatchSuccessRateAndWorstResidual)
{
    Gantry3P chain("gantry3p", gantry3pLinks());
    const auto s = runIk<Gantry3P>(chain, 1e-8, 6000, kIkSamples, 53001u, 54001u, gantry3pSample);

    EXPECT_EQ(s.ok + s.failed, kIkSamples);
    EXPECT_GE(s.ok, 24);          // measured 24/24
    EXPECT_LT(s.worst, 1e-6);     // measured 3.8e-09
}

TEST(SweepIkGantry3R, BatchSuccessRateAndWorstResidual)
{
    Gantry3R chain("gantry3r", gantry3rLinks());
    const auto s = runIk<Gantry3R>(chain, 1e-8, 6000, kIkSamples, 55001u, 56001u, gantry3rSample);

    EXPECT_EQ(s.ok + s.failed, kIkSamples);
    EXPECT_GE(s.ok, 24);          // measured 24/24
    EXPECT_LT(s.worst, 1e-6);     // measured 1.8e-08
}

TEST(SweepIk, IkSolutionsRespectTheJointLimits)
{
    // the sweep above only checks the pose; make the limit constraint explicit on one batch
    Arm7 chain("arm7", arm7Links());
    for(int k = 0; k < kIkSamples; ++k) {
        const auto qt = armSample<7>(7001u + static_cast<unsigned>(k));
        const auto target = chain.fk(qt);
        const auto q0 = armSample<7>(8001u + static_cast<unsigned>(k));
        try {
            const auto q = chain.ik(target, q0, 1e-8, 6000);
            for(int i = 0; i < 7; ++i) {
                const auto lim = chain.links()[static_cast<std::size_t>(i)].qlim();
                EXPECT_GE(q(i), lim(0)) << "seed=" << (7001 + k) << " joint " << i;
                EXPECT_LE(q(i), lim(1)) << "seed=" << (7001 + k) << " joint " << i;
            }
        } catch(const std::runtime_error &) {
            // non-convergence is exercised by the batch tests above
        }
    }
}
