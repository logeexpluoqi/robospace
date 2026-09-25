/**
 * @file robolink_test.cpp
 * @brief Unit tests for robolink.hpp: DH parameter access, unit conversion,
 *        joint state and limits, argument validation.
 */

#include <gtest/gtest.h>

#include <string>

#include "robospace/robolink.hpp"

namespace rbs = robospace;
using rbs::AngleUnit;
using rbs::JointType;
using rbs::RoboLink;

namespace {
    constexpr double kTol = 1e-12;

    // revolute joint: alpha=90deg, a=10mm, d=100mm, theta=0, offset=0, qlim=[-90,90]deg
    RoboLink<double> makeRevolute()
    {
        return RoboLink<double>("rev", 90.0, 10.0, 100.0, 0.0, 0.0, { -90.0, 90.0 }, JointType::REVOLUTE);
    }

    // prismatic joint: alpha=0, a=0, d=25mm, theta=0, offset=0, qlim=[0,50]mm
    RoboLink<double> makePrismatic()
    {
        return RoboLink<double>("pri", 0.0, 0.0, 25.0, 0.0, 0.0, { 0.0, 50.0 }, JointType::PRISMATIC);
    }
} // namespace

TEST(RoboLinkConst, DefaultConstructedLinkIsNeutral)
{
    RoboLink<double> link;
    EXPECT_EQ(link.name(), "");
    EXPECT_EQ(link.jtype(), JointType::REVOLUTE);
    EXPECT_DOUBLE_EQ(link.q(), 0.0);
    EXPECT_DOUBLE_EQ(link.a(), 0.0);
    EXPECT_DOUBLE_EQ(link.d(), 0.0);
    EXPECT_DOUBLE_EQ(link.alpha(), 0.0);
    EXPECT_DOUBLE_EQ(link.theta(), 0.0);
    EXPECT_DOUBLE_EQ(link.offset(), 0.0);
}

TEST(RoboLinkConst, StoresDhParameters)
{
    auto link = makeRevolute();
    EXPECT_EQ(link.name(), "rev");
    EXPECT_EQ(link.jtype(), JointType::REVOLUTE);
    EXPECT_DOUBLE_EQ(link.a(), 10.0);
    EXPECT_DOUBLE_EQ(link.d(), 100.0);
    EXPECT_NEAR(link.alpha(), 90.0, kTol);
    EXPECT_NEAR(link.alpha(AngleUnit::RAD), M_PI / 2, kTol);
    EXPECT_DOUBLE_EQ(link.theta(), 0.0);
}

TEST(RoboLinkConst, RadianAngularParametersStoredAsProvided)
{
    RoboLink<double, AngleUnit::RAD> link("r", M_PI / 2, 5.0, 20.0, M_PI / 4, M_PI / 8, { -M_PI, M_PI },
                                          JointType::REVOLUTE);
    EXPECT_NEAR(link.alpha(AngleUnit::RAD), M_PI / 2, kTol);
    EXPECT_NEAR(link.alpha(), M_PI / 2, kTol); // with UNIT == RAD the default unit is already radian
    EXPECT_NEAR(link.theta(AngleUnit::RAD), M_PI / 4, kTol);
    EXPECT_NEAR(link.offset(AngleUnit::RAD), M_PI / 8, kTol);
    EXPECT_NEAR(link.alpha(AngleUnit::DEG), 90.0, 1e-9);
    EXPECT_NEAR(link.offset(AngleUnit::DEG), 22.5, 1e-9);
}

TEST(RoboLinkUnit, RevoluteOffsetAndLimitAreAngles)
{
    auto link = makeRevolute();
    EXPECT_NEAR(link.offset(), 0.0, kTol);
    EXPECT_NEAR(link.qlim()(0), -90.0, kTol);
    EXPECT_NEAR(link.qlim()(1), 90.0, kTol);
    // radian view
    EXPECT_NEAR(link.qlim(AngleUnit::RAD)(0), -M_PI / 2, kTol);
    EXPECT_NEAR(link.qlim(AngleUnit::RAD)(1), M_PI / 2, kTol);

    link.offset(30.0, AngleUnit::DEG);
    EXPECT_NEAR(link.offset(AngleUnit::DEG), 30.0, kTol);
    EXPECT_NEAR(link.offset(AngleUnit::RAD), M_PI / 6, kTol);

    link.offset(M_PI / 3, AngleUnit::RAD);
    EXPECT_NEAR(link.offset(AngleUnit::DEG), 60.0, 1e-9);
}

TEST(RoboLinkUnit, PrismaticOffsetAndLimitAreLengths)
{
    auto link = makePrismatic();
    EXPECT_EQ(link.jtype(), JointType::PRISMATIC);
    EXPECT_DOUBLE_EQ(link.qlim()(0), 0.0);
    EXPECT_DOUBLE_EQ(link.qlim()(1), 50.0);
    EXPECT_DOUBLE_EQ(link.qlim(AngleUnit::RAD)(1), 50.0); // lengths do not depend on the angular unit

    link.offset(7.5);
    EXPECT_DOUBLE_EQ(link.offset(), 7.5);
    EXPECT_DOUBLE_EQ(link.offset(AngleUnit::RAD), 7.5);
}

TEST(RoboLinkState, InitialStateIsClampedIntoRange)
{
    // when qlim lies entirely in the positive half axis the initial state is the
    // in-range value closest to 0, not 0 itself
    RoboLink<double> link("p", 0.0, 0.0, 0.0, 0.0, 0.0, { 100.0, 500.0 }, JointType::PRISMATIC);
    EXPECT_DOUBLE_EQ(link.q(), 100.0);

    RoboLink<double> centered = makeRevolute();
    EXPECT_DOUBLE_EQ(centered.q(), 0.0);
}

TEST(RoboLinkState, SetAndGetJointState)
{
    auto link = makeRevolute();
    link.q(45.0, AngleUnit::DEG);
    EXPECT_NEAR(link.q(AngleUnit::DEG), 45.0, kTol);
    EXPECT_NEAR(link.q(AngleUnit::RAD), M_PI / 4, kTol);

    link.q(-M_PI / 2, AngleUnit::RAD);
    EXPECT_NEAR(link.q(AngleUnit::DEG), -90.0, 1e-9);
    EXPECT_NEAR(link.q(), -90.0, 1e-9); // UNIT defaults to DEG
}

TEST(RoboLinkState, OutOfRangeStateThrows)
{
    auto link = makeRevolute();
    EXPECT_THROW(link.q(90.5), std::invalid_argument);
    EXPECT_THROW(link.q(-90.5), std::invalid_argument);
    // the default unit follows the UNIT template argument (DEG here), so radians must be
    // declared explicitly
    EXPECT_NO_THROW(link.q(M_PI, rbs::AngleUnit::DEG));
    EXPECT_THROW(link.q(M_PI, rbs::AngleUnit::RAD), std::invalid_argument);
    EXPECT_NO_THROW(link.q(90.0));
    EXPECT_NO_THROW(link.q(-90.0));

    auto pri = makePrismatic();
    EXPECT_THROW(pri.q(50.1), std::invalid_argument);
    EXPECT_THROW(pri.q(-0.1), std::invalid_argument);
    EXPECT_NO_THROW(pri.q(50.0));
}

TEST(RoboLinkState, SettingLimitReclampsState)
{
    RoboLink<double> link = makeRevolute();
    link.q(80.0);
    link.qlim({ -10.0, 10.0 });
    EXPECT_NEAR(link.q(), 10.0, kTol); // the state is clamped to the new upper bound
    EXPECT_NEAR(link.qlim()(1), 10.0, kTol);

    link.qlim({ -180.0, 180.0 }, AngleUnit::DEG);
    EXPECT_NEAR(link.qlim(AngleUnit::RAD)(1), M_PI, kTol);
}

TEST(RoboLinkState, InvalidLimitThrows)
{
    auto link = makeRevolute();
    EXPECT_THROW(link.qlim({ 90.0, -90.0 }), std::invalid_argument);
    EXPECT_THROW(RoboLink<double>("x", 0.0, 0.0, 0.0, 0.0, 0.0, { 1.0, -1.0 }, JointType::REVOLUTE),
                 std::invalid_argument);
    EXPECT_THROW(RoboLink<double>("x", 0.0, 0.0, 0.0, 0.0, 0.0, { 1.0, -1.0 }, JointType::PRISMATIC),
                 std::invalid_argument);
}

TEST(RoboLinkState, JointTypeIsMutable)
{
    auto link = makeRevolute();
    link.jtype(JointType::PRISMATIC);
    EXPECT_EQ(link.jtype(), JointType::PRISMATIC);
    // after switching to a prismatic joint, offset/qlim are treated as lengths
    link.offset(3.0);
    EXPECT_DOUBLE_EQ(link.offset(), 3.0);
}

TEST(RoboLinkState, CreateResetsAllParameters)
{
    RoboLink<double> link;
    link.create("new", 0.0, 1.0, 2.0, 3.0, 4.0, { -5.0, 5.0 }, JointType::REVOLUTE);
    EXPECT_EQ(link.name(), "new");
    EXPECT_DOUBLE_EQ(link.a(), 1.0);
    EXPECT_DOUBLE_EQ(link.d(), 2.0);
    EXPECT_NEAR(link.theta(), 3.0, kTol);
    EXPECT_NEAR(link.offset(), 4.0, kTol);
    EXPECT_NEAR(link.qlim()(0), -5.0, kTol);
    EXPECT_NEAR(link.qlim()(1), 5.0, kTol);
    EXPECT_DOUBLE_EQ(link.q(), 0.0);

    // re-construction: the state is clamped to the new limits
    link.create("again", 0.0, 0.0, 0.0, 0.0, 0.0, { 2.0, 8.0 }, JointType::PRISMATIC);
    EXPECT_EQ(link.name(), "again");
    EXPECT_EQ(link.jtype(), JointType::PRISMATIC);
    EXPECT_DOUBLE_EQ(link.q(), 2.0);
}

TEST(RoboLinkState, ConstAngleAccessorKeepsDhConstantsIntact)
{
    // changing the joint state must not corrupt the DH constants
    auto link = makeRevolute();
    const double before_d = link.d();
    const double before_alpha = link.alpha();
    const double before_a = link.a();
    link.q(60.0);
    EXPECT_DOUBLE_EQ(link.d(), before_d);
    EXPECT_DOUBLE_EQ(link.alpha(), before_alpha);
    EXPECT_DOUBLE_EQ(link.a(), before_a);
    EXPECT_NEAR(link.q(), 60.0, kTol);
}
