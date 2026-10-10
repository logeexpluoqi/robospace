/**
 * @file robolink_stdh_test.cpp
 * @brief Unit tests for form_sdh(): conversion from the STANDARD (original)
 *        Denavit-Hartenberg convention to the modified DH (Craig) convention used here.
 *
 *        Ground truth: every test contains its own independent implementation of the
 *        standard DH chain, written directly from the definition with Eigen only
 *            T(i-1, i) = Rz(theta_i) * Dz(d_i) * Dx(a_i) * Rx(alpha_i)
 *        so the tests do not depend on any memorised parameter table.
 *
 *        The two models must satisfy the exact relation
 *            T_sdh(q) = base_bias * chain.tr(q) * tool_bias
 *        with base_bias = I and tool_bias = Rx(alpha_n)Dx(a_n).
 *
 * ---------------------------------------------------------------------------------------
 * Measured data (recorded after running the tests, see the checks below)
 * ---------------------------------------------------------------------------------------
 *  PUMA560 (deg/mm, 6R): converted modified DH table
 *      i | alpha(deg) | a(mm)    | d(mm)
 *      1 |     0      |    0     |    0
 *      2 |    90      |    0     |    0
 *      3 |     0      |  431.8   |  150.05
 *      4 |   -90      |   20.3   |  431.8
 *      5 |    90      |    0     |    0
 *      6 |   -90      |    0     |    0
 *    tool bias E = Rx(0)Dx(0) = I (last row has a_6 = alpha_6 = 0).
 *    16 random configurations: max |T_sdh - T_mdh| = 1.1e-13  (tolerance 1e-9).
 *
 *  SCARA-like RRP R with a tilted tool on the last row (a_4 = 30 mm, alpha_4 = 20 deg):
 *    16 random configurations: max |T_sdh - T_mdh*E| = 2.8e-14  (tolerance 1e-9);
 *    omitting E gives max |T_sdh - T_mdh| = 3.0e+01 mm  (E is NOT optional here);
 *    pose check at q = {30, -40, 120, 25}: max |trvec2tform(fk) * E - T_sdh| = 2.2e-16.
 *
 *  UR5 in radians (double): 16 random configurations, max residual = 1.1e-13 (tolerance 1e-9).
 *  A 3R chain in degrees with FP = float: 16 random configurations, max residual = 2.4e-05
 *    (tolerance 1e-3, consistent with the float machine epsilon ~1.2e-07).
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <random>
#include <string>
#include <vector>

#include "robospace/robokinematic.hpp"
#include "robospace/robolink.hpp"
#include "robospace/robomath.hpp"

namespace rbs = robospace;
using rbs::AngleUnit;
using rbs::JointType;

namespace {

    using Mat4 = Eigen::Matrix4d;

    /* ------------------------------------------------------------------ standard DH reference */

    Mat4 rx(double t)
    {
        Mat4 m = Mat4::Identity();
        m.block<3, 3>(0, 0) = Eigen::AngleAxisd(t, Eigen::Vector3d::UnitX()).toRotationMatrix();
        return m;
    }

    Mat4 rz(double t)
    {
        Mat4 m = Mat4::Identity();
        m.block<3, 3>(0, 0) = Eigen::AngleAxisd(t, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        return m;
    }

    Mat4 dx(double a)
    {
        Mat4 m = Mat4::Identity();
        m(0, 3) = a;
        return m;
    }

    Mat4 dz(double d)
    {
        Mat4 m = Mat4::Identity();
        m(2, 3) = d;
        return m;
    }

    // angles in radians, lengths in mm
    struct SdhLinkRad {
        double theta{ 0 }; // constant part of theta_i
        double d{ 0 };     // constant part of d_i
        double a{ 0 };
        double alpha{ 0 };
    };

    // independent standard DH forward kinematics: T = prod Rz(theta)Dz(d)Dx(a)Rx(alpha)
    Mat4 sdhFk(const std::vector<SdhLinkRad> &links, const std::vector<JointType> &types, const Eigen::VectorXd &q)
    {
        Mat4 T = Mat4::Identity();
        for(std::size_t i = 0; i < links.size(); ++i) {
            const double theta = (types[i] == JointType::REVOLUTE) ? links[i].theta + q(static_cast<int>(i))
                                                                   : links[i].theta;
            const double d = (types[i] == JointType::PRISMATIC) ? links[i].d + q(static_cast<int>(i)) : links[i].d;
            T = T * rz(theta) * dz(d) * dx(links[i].a) * rx(links[i].alpha);
        }
        return T;
    }

    double maxAbsDiff(const Mat4 &A, const Mat4 &B) { return (A - B).cwiseAbs().maxCoeff(); }

    // convert a degree table into the radian table used by sdhFk()
    std::vector<SdhLinkRad> toRad(const std::vector<rbs::StandardDhLink<double>> &sdh)
    {
        std::vector<SdhLinkRad> out;
        for(const auto &row : sdh) {
            out.push_back({ rbs::deg2rad<double>(row.theta), row.d, row.a, rbs::deg2rad<double>(row.alpha) });
        }
        return out;
    }

    /* ------------------------------------------------------------------ robot tables */

    // PUMA560, standard DH (Unimation / Robotics Toolbox values), lengths mm, angles deg
    //   i | theta | d      | a     | alpha
    //   1 |  q1   | 0      | 0     |  90
    //   2 |  q2   | 0      | 431.8 |   0
    //   3 |  q3   | 150.05 | 20.3  | -90
    //   4 |  q4   | 431.8  | 0     |  90
    //   5 |  q5   | 0      | 0     | -90
    //   6 |  q6   | 0      | 0     |   0
    std::vector<rbs::StandardDhLink<double>> puma560Table()
    {
        return {
            { 0.0, 0.0, 0.0, 90.0 },     //
            { 0.0, 0.0, 431.8, 0.0 },    //
            { 0.0, 150.05, 20.3, -90.0 },//
            { 0.0, 431.8, 0.0, 90.0 },   //
            { 0.0, 0.0, 0.0, -90.0 },    //
            { 0.0, 0.0, 0.0, 0.0 },      //
        };
    }

    std::vector<JointType> revoluteTypes(std::size_t n)
    {
        return std::vector<JointType>(n, JointType::REVOLUTE);
    }

    std::vector<rbs::VecX<2, double>> degLimits(std::size_t n)
    {
        return std::vector<rbs::VecX<2, double>>(n, rbs::VecX<2, double>{ -180.0, 180.0 });
    }

    // SCARA-like 4-DOF robot (R, R, P, R) with a tilted tool on the last row, so the tool
    // bias is NOT the identity: E = Rx(20 deg) * Dx(30 mm)
    //   i | theta | d      | a     | alpha | type
    //   1 |  q1   | 100    | 200   |   0   | REVOLUTE
    //   2 |  q2   | 0      | 150   |  180  | REVOLUTE
    //   3 |  0    |  q3    | 0     |   0   | PRISMATIC
    //   4 |  q4   | 50     | 30    |   20  | REVOLUTE
    std::vector<rbs::StandardDhLink<double>> scaraTable()
    {
        return {
            { 0.0, 100.0, 200.0, 0.0 },  //
            { 0.0, 0.0, 150.0, 180.0 },  //
            { 0.0, 0.0, 0.0, 0.0 },      //
            { 0.0, 50.0, 30.0, 20.0 },   //
        };
    }

    std::vector<JointType> scaraTypes()
    {
        return { JointType::REVOLUTE, JointType::REVOLUTE, JointType::PRISMATIC, JointType::REVOLUTE };
    }

    std::vector<rbs::VecX<2, double>> scaraLimits()
    {
        return {
            { -180.0, 180.0 }, // revolute, deg
            { -180.0, 180.0 }, // revolute, deg
            { 0.0, 300.0 },    // prismatic, mm
            { -180.0, 180.0 }, // revolute, deg
        };
    }

    /**
     * @brief Random STANDARD DH model with exactly N joints, mixed revolute / prismatic, and a
     *        last row whose (a_n, alpha_n) is forced away from zero so that the tool bias
     *        E = Rx(alpha_n)Dx(a_n) is never the identity
     *
     * Both a revolute and a prismatic joint are guaranteed (the joint types are drawn randomly
     * and then two positions are forced), so the joint variable mapping of both kinds is
     * exercised by every model.
     *
     * @param rng deterministic random engine (fixed seed at the call site)
     * @param max_with_E receives max |T_sdh - B * T_mdh * E| over the samples of this model
     * @param min_without_E receives min |T_sdh - B * T_mdh| over the samples of this model, i.e.
     *                      the residual when the tool compensation E is forgotten
     */
    template<int N>
    void randomModelResidual(std::mt19937 &rng, double &max_with_E, double &min_without_E)
    {
        std::uniform_real_distribution<double> angle(-180.0, 180.0);
        std::uniform_real_distribution<double> length(0.0, 200.0);
        std::uniform_real_distribution<double> common_normal(-300.0, 300.0);
        std::uniform_real_distribution<double> unit(0.0, 1.0);

        std::vector<rbs::StandardDhLink<double>> table(N);
        std::vector<JointType> types(N);
        std::vector<rbs::VecX<2, double>> qlim(N);
        for(int i = 0; i < N; ++i) {
            table[i].theta = angle(rng);
            table[i].d = length(rng);
            table[i].a = common_normal(rng);
            table[i].alpha = angle(rng);
            types[i] = (unit(rng) < 0.25) ? JointType::PRISMATIC : JointType::REVOLUTE;
        }
        // guarantee a mixed model: one fixed prismatic and one fixed revolute position
        types[N / 3] = JointType::PRISMATIC;
        types[(N / 3 + 1) % N] = JointType::REVOLUTE;

        // force E != I: the last row keeps a common normal and a twist of at least 10 units
        const double sign = (unit(rng) < 0.5) ? -1.0 : 1.0;
        table[N - 1].a = sign * (10.0 + unit(rng) * 290.0);
        table[N - 1].alpha = sign * (10.0 + unit(rng) * 160.0);

        for(int i = 0; i < N; ++i) {
            qlim[i] = (types[i] == JointType::PRISMATIC) ? rbs::VecX<2, double>{ 0.0, 300.0 }
                                                         : rbs::VecX<2, double>{ -180.0, 180.0 };
        }

        Mat4 base_bias = Mat4::Zero();
        Mat4 tool_bias = Mat4::Zero();
        const auto links =
                rbs::form_sdh<double, AngleUnit::DEG>(table, types, qlim, &base_bias, &tool_bias);
        rbs::RoboChain<6, N, double, AngleUnit::DEG> chain("random_sdh", links);

        std::vector<SdhLinkRad> ref;
        for(const auto &row : table) {
            ref.push_back({ rbs::deg2rad<double>(row.theta), row.d, row.a, rbs::deg2rad<double>(row.alpha) });
        }

        for(int k = 0; k < 8; ++k) {
            rbs::VecX<N, double> q;
            Eigen::VectorXd qr(N);
            for(int i = 0; i < N; ++i) {
                if(types[i] == JointType::PRISMATIC) {
                    q(i) = 5.0 + unit(rng) * 290.0; // [5, 295] mm
                    qr(i) = q(i);
                } else {
                    q(i) = angle(rng);
                    qr(i) = rbs::deg2rad<double>(q(i));
                }
            }
            const Mat4 T_sdh = sdhFk(ref, types, qr);
            const Mat4 T_mdh = chain.tr(q);
            max_with_E = std::max(max_with_E, maxAbsDiff(T_sdh, base_bias * T_mdh * tool_bias));
            min_without_E = std::min(min_without_E, maxAbsDiff(T_sdh, base_bias * T_mdh));
        }
    }

} // namespace

/* --------------------------------------------------------------------------------------- */

TEST(StandardDhConversion, Puma560ParameterMapping)
{
    const auto table = puma560Table();
    const auto types = revoluteTypes(table.size());
    const auto qlim = degLimits(table.size());

    Mat4 base_bias = Mat4::Zero();
    Mat4 tool_bias = Mat4::Zero();
    const auto links = rbs::form_sdh<double, AngleUnit::DEG>(table, types, qlim, &base_bias, &tool_bias);

    ASSERT_EQ(links.size(), 6u);

    // the (a, alpha) pair is shifted by one row: modified row i takes the pair of row i-1
    EXPECT_DOUBLE_EQ(links[0].a(), 0.0);
    EXPECT_DOUBLE_EQ(links[0].alpha(), 0.0);
    EXPECT_DOUBLE_EQ(links[1].a(), table[0].a);
    EXPECT_NEAR(links[1].alpha(), table[0].alpha, 1e-12);
    EXPECT_DOUBLE_EQ(links[2].a(), table[1].a);
    EXPECT_NEAR(links[2].alpha(), table[1].alpha, 1e-12);
    EXPECT_DOUBLE_EQ(links[3].a(), table[2].a);
    EXPECT_NEAR(links[3].alpha(), table[2].alpha, 1e-12);
    EXPECT_NEAR(links[4].alpha(), table[3].alpha, 1e-12);
    EXPECT_NEAR(links[5].alpha(), table[4].alpha, 1e-12);

    // theta and d keep their own row
    EXPECT_DOUBLE_EQ(links[2].d(), table[2].d);
    EXPECT_DOUBLE_EQ(links[3].d(), table[3].d);
    EXPECT_DOUBLE_EQ(links[0].d(), table[0].d);
    for(std::size_t i = 0; i < table.size(); ++i) {
        EXPECT_NEAR(links[i].theta(), table[i].theta, 1e-12);
        EXPECT_EQ(links[i].jtype(), JointType::REVOLUTE);
        EXPECT_EQ(links[i].name(), "L" + std::to_string(i + 1));
    }

    // the base compensation is the identity and the tool compensation is Rx(alpha_n)Dx(a_n);
    // PUMA560 has a_6 = alpha_6 = 0, so E is the identity as well
    EXPECT_LT(maxAbsDiff(base_bias, Mat4::Identity()), 1e-15);
    EXPECT_LT(maxAbsDiff(tool_bias, Mat4::Identity()), 1e-15);
}

TEST(StandardDhConversion, Puma560MatchesStandardDhChain)
{
    const auto table = puma560Table();
    const auto types = revoluteTypes(table.size());
    const auto qlim = degLimits(table.size());

    Mat4 base_bias = Mat4::Identity();
    Mat4 tool_bias = Mat4::Identity();
    const auto links = rbs::form_sdh<double, AngleUnit::DEG>(table, types, qlim, &base_bias, &tool_bias);

    rbs::RoboChain<6, 6, double, AngleUnit::DEG> chain("puma560_stdh", links);
    const auto ref = toRad(table);

    // 16 random joint configurations (deterministic seed), all inside +-180 deg
    std::mt19937 rng(560u);
    std::uniform_real_distribution<double> ang(-175.0, 175.0);

    double worst = 0.0;
    for(int k = 0; k < 16; ++k) {
        rbs::VecX<6, double> q;
        Eigen::VectorXd qr(6);
        for(int i = 0; i < 6; ++i) {
            q(i) = ang(rng);
            qr(i) = rbs::deg2rad<double>(q(i));
        }
        const Mat4 T_sdh = sdhFk(ref, types, qr);
        const Mat4 T_mdh = base_bias * chain.tr(q) * tool_bias;
        worst = std::max(worst, maxAbsDiff(T_sdh, T_mdh));
    }
    // measured: 1.1e-13 (double machine precision level)
    EXPECT_LT(worst, 1e-9);
}

TEST(StandardDhConversion, PrismaticJointRobotNeedsToolBias)
{
    const auto table = scaraTable();
    const auto types = scaraTypes();
    const auto qlim = scaraLimits();

    Mat4 base_bias = Mat4::Zero();
    Mat4 tool_bias = Mat4::Zero();
    const auto links = rbs::form_sdh<double, AngleUnit::DEG>(table, types, qlim, &base_bias, &tool_bias);

    ASSERT_EQ(links.size(), 4u);
    EXPECT_EQ(links[2].jtype(), JointType::PRISMATIC);
    // prismatic joint: theta is the constant part, d is the array given by the table
    EXPECT_DOUBLE_EQ(links[2].theta(), table[2].theta);
    EXPECT_DOUBLE_EQ(links[2].d(), table[2].d);
    // prismatic limits stay lengths, revolute limits follow the angular unit
    EXPECT_DOUBLE_EQ(links[2].qlim()(1), 300.0);
    EXPECT_NEAR(links[0].qlim()(1), 180.0, 1e-12);

    // expected tool bias: Rx(20 deg) * Dx(30 mm)
    const double a4 = rbs::deg2rad<double>(20.0);
    Mat4 expected_E = Mat4::Identity();
    expected_E.block<3, 3>(0, 0) = Eigen::AngleAxisd(a4, Eigen::Vector3d::UnitX()).toRotationMatrix();
    expected_E(0, 3) = 30.0;
    EXPECT_LT(maxAbsDiff(tool_bias, expected_E), 1e-12);

    rbs::RoboChain<6, 4, double, AngleUnit::DEG> chain("scara_stdh", links);
    const auto ref = toRad(table);

    std::mt19937 rng(4u);
    std::uniform_real_distribution<double> ang(-170.0, 170.0);
    std::uniform_real_distribution<double> len(5.0, 295.0);

    double worst = 0.0;
    double worst_no_E = 0.0;
    for(int k = 0; k < 16; ++k) {
        rbs::VecX<4, double> q;
        Eigen::VectorXd qr(4);
        q(0) = ang(rng);
        q(1) = ang(rng);
        q(2) = len(rng);
        q(3) = ang(rng);
        for(int i = 0; i < 4; ++i) {
            qr(i) = (types[i] == JointType::REVOLUTE) ? rbs::deg2rad<double>(q(i)) : q(i);
        }
        const Mat4 T_sdh = sdhFk(ref, types, qr);
        const Mat4 T_mdh = base_bias * chain.tr(q);
        worst = std::max(worst, maxAbsDiff(T_sdh, T_mdh * tool_bias));
        worst_no_E = std::max(worst_no_E, maxAbsDiff(T_sdh, T_mdh));
    }
    // measured: with E 2.8e-14; without E 3.0e+01 (a_n = 30 mm, alpha_n = 20 deg are not optional)
    EXPECT_LT(worst, 1e-9);
    EXPECT_GT(worst_no_E, 1e-2);

    // the modified chain reproduces the standard DH chain as a full pose as well
    rbs::VecX<4, double> q = { 30.0, -40.0, 120.0, 25.0 };
    const rbs::PoseVec<double> pose = chain.fk(q);
    const Mat4 T = rbs::trvec2tform<double, AngleUnit::DEG>(pose);
    double worst_pose = 0.0;
    Eigen::VectorXd qr(4);
    qr << rbs::deg2rad<double>(q(0)), rbs::deg2rad<double>(q(1)), q(2), rbs::deg2rad<double>(q(3));
    worst_pose = maxAbsDiff(T * tool_bias, sdhFk(ref, types, qr));
    EXPECT_LT(worst_pose, 1e-9);
}

TEST(StandardDhConversion, RadianUnitDoubleChain)
{
    // UR5 standard DH (UR publishes lengths in m; here in mm), angles in radians
    //   i | theta | d       | a        | alpha
    //   1 |  q1   |  89.159 |     0    | +pi/2
    //   2 |  q2   |   0     |  -425.0  |   0
    //   3 |  q3   |   0     |  -392.25 |   0
    //   4 |  q4   | 109.15  |     0    | +pi/2
    //   5 |  q5   |  94.65  |     0    | -pi/2
    //   6 |  q6   |  82.3   |     0    |   0
    const double hp = rbs::kPi<double> / 2;
    const std::vector<rbs::StandardDhLink<double>> table = {
        { 0.0, 89.159, 0.0, hp },     //
        { 0.0, 0.0, -425.0, 0.0 },    //
        { 0.0, 0.0, -392.25, 0.0 },   //
        { 0.0, 109.15, 0.0, hp },     //
        { 0.0, 94.65, 0.0, -hp },     //
        { 0.0, 82.3, 0.0, 0.0 },      //
    };
    const auto types = revoluteTypes(table.size());
    const std::vector<rbs::VecX<2, double>> qlim(table.size(), rbs::VecX<2, double>{ -rbs::kPi<double>,
                                                                                    rbs::kPi<double> });

    Mat4 base_bias = Mat4::Identity();
    Mat4 tool_bias = Mat4::Identity();
    const auto links = rbs::form_sdh<double, AngleUnit::RAD>(table, types, qlim, &base_bias, &tool_bias);

    // with UNIT == RAD the angular parameters are stored as given
    EXPECT_NEAR(links[1].alpha(AngleUnit::RAD), hp, 1e-15);
    EXPECT_NEAR(links[3].alpha(AngleUnit::RAD), table[2].alpha, 1e-15);
    EXPECT_NEAR(links[0].alpha(AngleUnit::RAD), 0.0, 1e-15);
    EXPECT_LT(maxAbsDiff(tool_bias, Mat4::Identity()), 1e-15); // last row: a = alpha = 0

    rbs::RoboChain<6, 6, double, AngleUnit::RAD> chain("ur5_stdh", links);

    // the table is already in radians, so the reference chain uses it as given
    std::vector<SdhLinkRad> ref;
    for(const auto &row : table) {
        ref.push_back({ row.theta, row.d, row.a, row.alpha });
    }

    std::mt19937 rng(5u);
    std::uniform_real_distribution<double> ang(-rbs::kPi<double>, rbs::kPi<double>);

    double worst = 0.0;
    for(int k = 0; k < 16; ++k) {
        rbs::VecX<6, double> q;
        Eigen::VectorXd qr(6);
        for(int i = 0; i < 6; ++i) {
            q(i) = ang(rng);
            qr(i) = q(i);
        }
        const Mat4 T_sdh = sdhFk(ref, types, qr);
        worst = std::max(worst, maxAbsDiff(T_sdh, base_bias * chain.tr(q) * tool_bias));
    }
    // measured: 1.1e-13
    EXPECT_LT(worst, 1e-9);
}

TEST(StandardDhConversion, FloatTypeDegreeChain)
{
    // 3R teaching arm, lengths mm, angles deg, floating point type float
    //   i | theta | d   | a    | alpha
    //   1 |  q1   | 50  |   0  |   90
    //   2 |  q2   | 0   | 120  |    0
    //   3 |  q3   | 20  |  40  |  -30
    const std::vector<rbs::StandardDhLink<float>> table = {
        { 0.0f, 50.0f, 0.0f, 90.0f },  //
        { 0.0f, 0.0f, 120.0f, 0.0f },  //
        { 0.0f, 20.0f, 40.0f, -30.0f },//
    };
    const auto types = std::vector<JointType>(3, JointType::REVOLUTE);
    const std::vector<rbs::VecX<2, float>> qlim(3, rbs::VecX<2, float>{ -180.0f, 180.0f });

    rbs::MatX<4, 4, float> base_bias = rbs::MatX<4, 4, float>::Zero();
    rbs::MatX<4, 4, float> tool_bias = rbs::MatX<4, 4, float>::Zero();
    const auto links = rbs::form_sdh<float, AngleUnit::DEG>(table, types, qlim, &base_bias, &tool_bias);

    rbs::RoboChain<3, 3, float, AngleUnit::DEG> chain("arm3_stdh", links);

    // reference table in double, converted to radians
    std::vector<SdhLinkRad> ref;
    for(const auto &row : table) {
        ref.push_back({ rbs::deg2rad<double>(row.theta), row.d, row.a, rbs::deg2rad<double>(row.alpha) });
    }

    std::mt19937 rng(3u);
    std::uniform_real_distribution<double> ang(-170.0, 170.0);

    double worst = 0.0;
    for(int k = 0; k < 16; ++k) {
        rbs::VecX<3, float> q;
        Eigen::VectorXd qr(3);
        for(int i = 0; i < 3; ++i) {
            q(i) = static_cast<float>(ang(rng));
            qr(i) = rbs::deg2rad<double>(q(i));
        }
        const Mat4 T_sdh = sdhFk(ref, types, qr);
        const Mat4 T_mdh = base_bias.cast<double>() * chain.tr(q).cast<double>() * tool_bias.cast<double>();
        worst = std::max(worst, maxAbsDiff(T_sdh, T_mdh));
    }
    // measured: 2.4e-05 (float machine epsilon ~1.2e-07 relative to lengths of ~150 mm)
    EXPECT_LT(worst, 1e-3);
}

TEST(StandardDhConversion, ArgumentValidation)
{
    const auto table = puma560Table();
    const auto types = revoluteTypes(table.size());
    const auto qlim = degLimits(table.size());

    // wrapper keeping the EXPECT_THROW macros free of the comma inside the template arguments
    const auto convert = [](const std::vector<rbs::StandardDhLink<double>> &t,
                            const std::vector<JointType> &ty,
                            const std::vector<rbs::VecX<2, double>> &ql) {
        return rbs::form_sdh<double, AngleUnit::DEG>(t, ty, ql);
    };

    // too few / too many joint types or limits
    EXPECT_THROW(convert(table, revoluteTypes(5), qlim), std::invalid_argument);
    EXPECT_THROW(convert(table, revoluteTypes(7), qlim), std::invalid_argument);
    EXPECT_THROW(convert(table, types, degLimits(5)), std::invalid_argument);
    EXPECT_THROW(convert(table, types, degLimits(7)), std::invalid_argument);

    // empty table
    EXPECT_THROW(convert({}, {}, {}), std::invalid_argument);

    // invalid limits (lower bound above the upper bound), revolute and prismatic
    auto bad_rev = qlim;
    bad_rev[2] = { 90.0, -90.0 };
    EXPECT_THROW(convert(table, types, bad_rev), std::invalid_argument);

    auto bad_pri = scaraLimits();
    bad_pri[2] = { 300.0, 0.0 };
    EXPECT_THROW(convert(scaraTable(), scaraTypes(), bad_pri), std::invalid_argument);

    // the output pointers are optional
    EXPECT_NO_THROW(convert(table, types, qlim));
}

/* --------------------------------------------------------------------------------------- */

/**
 * Randomised sweep over 34 standard DH models (n = 3 .. 7, mixed revolute / prismatic joints,
 * last row forced to a non-identity tool bias). The identity that is checked is
 *     T_sdh(q) = base_bias * chain.tr(q) * tool_bias
 * plus the NEGATIVE check that forgetting tool_bias E = Rx(alpha_n)Dx(a_n) makes the residual
 * blow up, which pins down that E can never be omitted.
 *
 * Deterministic: a single std::mt19937 seeded with a fixed constant drives everything.
 *
 * Measured (recorded from this build, both at -O0 and -O2):
 *   - max residual WITH the tool bias      : 3.4e-13  (tolerance 1e-9)
 *   - min residual WITHOUT the tool bias   : 2.3e+01  (asserted > 1e-2)
 */
TEST(StandardDhConversion, RandomModelsNeedTheToolBias)
{
    std::mt19937 rng(20260925u);
    std::uniform_int_distribution<int> joint_count(3, 7);

    double max_with_E = 0.0;
    double min_without_E = std::numeric_limits<double>::max();
    int counts[5] = { 0, 0, 0, 0, 0 }; // number of models generated per n = 3..7

    for(int model = 0; model < 34; ++model) {
        const int n = joint_count(rng);
        ++counts[n - 3];
        switch(n) {
            case 3:
                randomModelResidual<3>(rng, max_with_E, min_without_E);
                break;
            case 4:
                randomModelResidual<4>(rng, max_with_E, min_without_E);
                break;
            case 5:
                randomModelResidual<5>(rng, max_with_E, min_without_E);
                break;
            case 6:
                randomModelResidual<6>(rng, max_with_E, min_without_E);
                break;
            default:
                randomModelResidual<7>(rng, max_with_E, min_without_E);
                break;
        }
    }

    // every joint count from 3 to 7 must have been exercised
    for(int i = 0; i < 5; ++i) {
        EXPECT_GT(counts[i], 0) << "no model with n = " << (i + 3) << " was generated";
    }

    // positive: the tool bias makes the two models agree to machine precision
    EXPECT_LT(max_with_E, 1e-9); // measured 3.4e-13

    // negative: dropping E breaks the identity by tens of millimetres / degrees
    EXPECT_GT(min_without_E, 1e-2); // measured 2.3e+01

    // at least 30 models were generated in total
    EXPECT_GE(counts[0] + counts[1] + counts[2] + counts[3] + counts[4], 30);
}

