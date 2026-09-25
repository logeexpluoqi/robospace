/**
 * @file robomath_test.cpp
 * @brief Unit tests for robomath.hpp: angle conversion, euler/rotation matrix,
 *        quaternion and homogeneous transform conversions, matrix rank and the
 *        Moore-Penrose pseudo-inverse.
 */

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "robospace/robomath.hpp"
#include "test_helpers.h"

namespace rbs = robospace;
using robospace_test::deg2rad2;
using robospace_test::deg2rad3;
using robospace_test::eul2quatDeg;
using robospace_test::eul2rotDeg;
using robospace_test::eul2rotRad;
using robospace_test::identity3;
using robospace_test::identity4;
using robospace_test::pose2tformDeg;
using robospace_test::pose2tformRad;
using robospace_test::positionOf;
using robospace_test::quat2eulDeg;
using robospace_test::quat2eulRad;
using robospace_test::rad2deg3;
using robospace_test::rot2eulDeg;
using robospace_test::rot2eulRad;
using robospace_test::eul2quatRad;
using robospace_test::rotationOf;
using robospace_test::tform2poseDeg;
using robospace_test::tform2poseRad;
using robospace_test::v2;
using robospace_test::v3;
using robospace_test::v6;
using robospace_test::zero3;

namespace {
    constexpr double kTol = 1e-12;

    const std::vector<std::string> kOrders = { "ZYX", "XYZ", "YXZ", "YZX", "XZY", "ZXY" };

    rbs::VecX<3, double> sampleEuler()
    {
        return v3(10.0, 20.0, 30.0);
    }

    rbs::VecX<6, double> samplePose()
    {
        return v6(1.0, -2.0, 3.0, 10.0, 20.0, 30.0);
    }

    Eigen::Vector3d axisOf(int idx)
    {
        Eigen::Vector3d a = Eigen::Vector3d::Zero();
        a(idx) = 1.0;
        return a;
    }
} // namespace

/* ------------------------------------------------------------------ angle & numeric utils */

TEST(RoboMathAngle, ScalarConversion)
{
    EXPECT_NEAR(rbs::deg2rad(180.0), rbs::kPi<double>, kTol);
    EXPECT_NEAR(rbs::deg2rad(90.0), rbs::kPi<double> / 2, kTol);
    EXPECT_NEAR(rbs::deg2rad(0.0), 0.0, kTol);
    EXPECT_NEAR(rbs::rad2deg(rbs::kPi<double>), 180.0, kTol);
    EXPECT_NEAR(rbs::rad2deg(0.0), 0.0, kTol);
    EXPECT_NEAR(rbs::rad2deg(rbs::deg2rad(-37.5)), -37.5, kTol);
    EXPECT_NEAR(rbs::deg2rad<float>(180.0f), rbs::kPi<float>, 1e-6f);
}

TEST(RoboMathAngle, VectorConversion)
{
    const rbs::VecX<3, double> deg = v3(0.0, 90.0, -180.0);
    const auto rad = deg2rad3(deg);
    EXPECT_TRUE(rad.isApprox(v3(0.0, M_PI / 2, -M_PI), kTol));
    EXPECT_TRUE(rad2deg3(rad).isApprox(deg, kTol));

    const rbs::VecX<2, double> lim = v2(-90.0, 90.0);
    EXPECT_TRUE(deg2rad2(lim).isApprox(v2(-M_PI / 2, M_PI / 2), kTol));
}

TEST(RoboMathNumeric, FmodSignFollowsDividend)
{
    EXPECT_DOUBLE_EQ(rbs::fmod(370.0, 360.0), 10.0);
    EXPECT_DOUBLE_EQ(rbs::fmod(-370.0, 360.0), -10.0);
    EXPECT_DOUBLE_EQ(rbs::fmod(0.0, 360.0), 0.0);
}

TEST(RoboMathNumeric, InRangeIsInclusive)
{
    const rbs::VecX<2, double> lim = v2(-90.0, 90.0);
    EXPECT_TRUE(rbs::in_range(0.0, lim));
    EXPECT_TRUE(rbs::in_range(-90.0, lim));
    EXPECT_TRUE(rbs::in_range(90.0, lim));
    EXPECT_FALSE(rbs::in_range(-90.0001, lim));
    EXPECT_FALSE(rbs::in_range(90.0001, lim));
}

TEST(RoboMathNumeric, ClipSaturatesAtBounds)
{
    const rbs::VecX<2, double> lim = v2(0.0, 10.0);
    EXPECT_DOUBLE_EQ(rbs::clip(-5.0, lim), 0.0);
    EXPECT_DOUBLE_EQ(rbs::clip(5.0, lim), 5.0);
    EXPECT_DOUBLE_EQ(rbs::clip(15.0, lim), 10.0);
}

/* ------------------------------------------------------------------ euler angles <-> rotation matrix */

TEST(RoboMathEuler, OrderStringIsCaseInsensitive)
{
    const auto eul = sampleEuler();
    for(const auto &upper : kOrders) {
        std::string lower = upper;
        for(auto &c : lower) {
            c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        }
        EXPECT_TRUE(eul2rotDeg(eul, upper).isApprox(eul2rotDeg(eul, lower), kTol)) << "order=" << upper;
        EXPECT_TRUE(rot2eulDeg(eul2rotDeg(eul, upper), upper).isApprox(rot2eulDeg(eul2rotDeg(eul, upper), lower), kTol))
                << "order=" << upper;
    }
}

TEST(RoboMathEuler, InvalidOrderThrows)
{
    const auto eul = sampleEuler();
    EXPECT_THROW(eul2rotDeg(eul, "ABC"), std::invalid_argument);
    EXPECT_THROW(eul2rotDeg(eul, ""), std::invalid_argument);
    EXPECT_THROW(eul2rotDeg(eul, "ZZY"), std::invalid_argument);
    EXPECT_THROW(rot2eulDeg(identity3(), "ZYY"), std::invalid_argument);
    EXPECT_THROW(tform2poseDeg(identity4(), "QWERTY"), std::invalid_argument);
    EXPECT_THROW(pose2tformDeg(samplePose(), "XYZ1"), std::invalid_argument);
}

TEST(RoboMathEuler, EulerToRotationMatchesAxisSequence)
{
    const auto eul = sampleEuler();
    for(const auto &order : kOrders) {
        // R = A(order[0]) A(order[1]) A(order[2]), where A(k) rotates about the matching axis
        auto expect = identity3();
        for(char c : order) {
            const int axis = (c == 'X') ? 0 : (c == 'Y') ? 1 : 2;
            const double rad = rbs::deg2rad(eul(axis));
            expect = expect * Eigen::AngleAxisd(rad, axisOf(axis)).toRotationMatrix();
        }
        EXPECT_TRUE(eul2rotDeg(eul, order).isApprox(expect, kTol)) << "order=" << order;
    }
}

TEST(RoboMathEuler, KnownRotations)
{
    Eigen::Matrix3d expect;
    expect << 0, -1, 0, 1, 0, 0, 0, 0, 1;
    EXPECT_TRUE(eul2rotDeg(v3(0.0, 0.0, 90.0)).isApprox(expect, kTol));

    expect << 1, 0, 0, 0, 0, -1, 0, 1, 0;
    EXPECT_TRUE(eul2rotDeg(v3(90.0, 0.0, 0.0)).isApprox(expect, kTol));

    EXPECT_TRUE(eul2rotDeg(zero3()).isApprox(Eigen::Matrix3d::Identity(), kTol));
}

TEST(RoboMathEuler, RoundTripAllOrdersDegAndRad)
{
    const auto eul = sampleEuler();
    for(const auto &order : kOrders) {
        const auto R = eul2rotDeg(eul, order);
        // the rotation matrix is orthonormal with determinant +1
        EXPECT_TRUE((R.transpose() * R).isApprox(Eigen::Matrix3d::Identity(), kTol)) << "order=" << order;
        EXPECT_NEAR(R.determinant(), 1.0, kTol) << "order=" << order;

        const auto back = rot2eulDeg(R, order);
        EXPECT_TRUE(back.isApprox(eul, 1e-9)) << "order=" << order;
        EXPECT_TRUE(eul2rotDeg(back, order).isApprox(R, 1e-9)) << "order=" << order;

        // the radian path must agree with the degree path
        EXPECT_TRUE(eul2rotRad(deg2rad3(eul), order).isApprox(R, kTol)) << "order=" << order;
        EXPECT_TRUE(rot2eulRad(R, order).isApprox(deg2rad3(eul), 1e-9)) << "order=" << order;
    }
}

TEST(RoboMathEuler, GimbalLockRemainsConsistent)
{
    // ZYX order with a middle angle of +-90 deg is singular: the angles are not unique,
    // but the original rotation must still be reproducible
    for(double pitch : { 90.0, -90.0 }) {
        const auto R = eul2rotDeg(v3(15.0, pitch, 25.0));
        const auto back = rot2eulDeg(R);
        EXPECT_TRUE(eul2rotDeg(back).isApprox(R, 1e-9)) << "pitch=" << pitch;
    }
}

TEST(RoboMathEuler, EquivalentAngleRepresentationGivesSameRotation)
{
    // euler angles differing by 360 deg describe the same rotation
    EXPECT_TRUE(eul2rotDeg(v3(10.0, 20.0, 30.0)).isApprox(eul2rotDeg(v3(370.0, 380.0, -330.0)), 1e-9));
}

/* ------------------------------------------------------------------ transform <-> pose vector */

TEST(RoboMathTform, TformStructure)
{
    const auto T = pose2tformDeg(samplePose());
    EXPECT_TRUE(T.row(3).isApprox(Eigen::RowVector4d(0, 0, 0, 1), kTol));
    EXPECT_TRUE(positionOf(T).isApprox(v3(1.0, -2.0, 3.0), kTol));
    EXPECT_NEAR(rotationOf(T).determinant(), 1.0, kTol);
}

TEST(RoboMathTform, RoundTripAllOrders)
{
    const auto pose = samplePose();
    for(const auto &order : kOrders) {
        const auto T = pose2tformDeg(pose, order);
        EXPECT_TRUE(tform2poseDeg(T, order).isApprox(pose, 1e-9)) << "order=" << order;

        const auto T2 = pose2tformDeg(tform2poseDeg(T, order), order);
        EXPECT_TRUE(T2.isApprox(T, 1e-9)) << "order=" << order;
    }
}

TEST(RoboMathTform, RadianPathMatchesDegreePath)
{
    rbs::VecX<6, double> pose_rad = samplePose();
    pose_rad.tail<3>() = deg2rad3(pose_rad.tail<3>());

    const auto T_deg = pose2tformDeg(samplePose());
    const auto T_rad = pose2tformRad(pose_rad);
    EXPECT_TRUE(T_rad.isApprox(T_deg, kTol));
    EXPECT_TRUE(tform2poseRad(T_rad).isApprox(pose_rad, 1e-9));
}

TEST(RoboMathTform, InverseOfRigidTransform)
{
    const auto T = pose2tformDeg(samplePose());
    const auto Ti = rbs::itform(T);
    EXPECT_TRUE((T * Ti).isApprox(Eigen::Matrix4d::Identity(), kTol));
    EXPECT_TRUE((Ti * T).isApprox(Eigen::Matrix4d::Identity(), kTol));
    EXPECT_TRUE(Ti.isApprox(T.inverse(), 1e-9));

    // inverse of a pure translation
    const auto Tp = pose2tformDeg(v6(5.0, 0.0, 0.0, 0.0, 0.0, 0.0));
    EXPECT_TRUE(rbs::itform(Tp).isApprox(pose2tformDeg(v6(-5.0, 0.0, 0.0, 0.0, 0.0, 0.0)), kTol));
}

/* ------------------------------------------------------------------ quaternion */

TEST(RoboMathQuaternion, IdentityAndKnownRotation)
{
    const Eigen::Quaterniond identity(1.0, 0.0, 0.0, 0.0);
    EXPECT_TRUE(rbs::quat2rot<double>(identity).isApprox(Eigen::Matrix3d::Identity(), kTol));
    EXPECT_TRUE(quat2eulDeg(identity).isApprox(zero3(), kTol));

    const Eigen::Quaterniond qz(Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitZ()));
    const auto ez = quat2eulDeg(qz);
    EXPECT_NEAR(ez(2), 90.0, 1e-9);
    EXPECT_NEAR(ez(0), 0.0, 1e-9);
    EXPECT_NEAR(ez(1), 0.0, 1e-9);
}

TEST(RoboMathQuaternion, RoundTrips)
{
    const Eigen::Quaterniond q(Eigen::AngleAxisd(0.7, Eigen::Vector3d(1.0, -2.0, 3.0).normalized()));
    EXPECT_NEAR(std::abs(eul2quatDeg(quat2eulDeg(q)).dot(q)), 1.0, kTol);

    const auto R = rbs::quat2rot<double>(q);
    EXPECT_TRUE(R.isApprox(q.toRotationMatrix(), kTol));
    EXPECT_NEAR(std::abs(rbs::rot2quat<double>(R).dot(q)), 1.0, kTol);

    const auto eul0 = sampleEuler();
    for(const auto &order : kOrders) {
        const auto qq = eul2quatDeg(eul0, order);
        EXPECT_TRUE(quat2eulDeg(qq, order).isApprox(eul0, 1e-9)) << "order=" << order;
    }
}

TEST(RoboMathQuaternion, NonUnitQuaternionIsNormalised)
{
    const Eigen::Quaterniond q(Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitX()));
    Eigen::Quaterniond scaled = q;
    scaled.coeffs() *= 7.5;
    EXPECT_TRUE(rbs::quat2rot<double>(scaled).isApprox(rbs::quat2rot<double>(q), kTol));
    EXPECT_TRUE(quat2eulDeg(scaled).isApprox(quat2eulDeg(q), kTol));
}

TEST(RoboMathQuaternion, NegativeQuaternionRepresentsSameRotation)
{
    const Eigen::Quaterniond q(Eigen::AngleAxisd(1.1, Eigen::Vector3d::UnitY()));
    const Eigen::Quaterniond minus(-q.w(), -q.x(), -q.y(), -q.z());
    EXPECT_TRUE(rbs::quat2rot<double>(minus).isApprox(rbs::quat2rot<double>(q), kTol));
}

TEST(RoboMathQuaternion, RadianUnitPath)
{
    const Eigen::Quaterniond q(Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitZ()));
    const auto e_rad = quat2eulRad(q);
    const auto e_deg = quat2eulDeg(q);
    EXPECT_TRUE(deg2rad3(e_deg).isApprox(e_rad, 1e-9));
    EXPECT_NEAR(std::abs(eul2quatRad(e_rad).dot(q)), 1.0, 1e-9);
}

/* ------------------------------------------------------------------ rank & pseudo-inverse */

TEST(RoboMathLinearAlgebra, RankOfTypicalMatrices)
{
    EXPECT_EQ(rbs::rank(Eigen::Matrix3d::Identity()), 3);
    EXPECT_EQ(rbs::rank(Eigen::MatrixXd::Zero(3, 4)), 0);

    Eigen::Matrix3d deficient;
    deficient << 1, 2, 3, 2, 4, 6, 3, 6, 9;
    EXPECT_EQ(rbs::rank(deficient), 1);
    EXPECT_EQ(rbs::rank(Eigen::MatrixXd::Random(3, 5)), 3);
    EXPECT_EQ(rbs::rank(Eigen::MatrixXd::Random(5, 3)), 3);

    const Eigen::VectorXd u = Eigen::VectorXd::Random(4);
    const Eigen::VectorXd v = Eigen::VectorXd::Random(5);
    EXPECT_EQ(rbs::rank(u * v.transpose()), 1);
}

TEST(RoboMathLinearAlgebra, PseudoInverseSatisfiesMoorePenrose)
{
    std::vector<Eigen::MatrixXd> cases;
    cases.push_back(Eigen::MatrixXd::Random(4, 3)); // tall matrix
    cases.push_back(Eigen::MatrixXd::Random(3, 4)); // wide matrix
    cases.push_back(Eigen::MatrixXd::Random(5, 5)); // square matrix
    Eigen::MatrixXd singular(3, 3);
    singular << 1, 2, 3, 2, 4, 6, 3, 6, 9;
    cases.push_back(singular); // rank deficient

    for(std::size_t i = 0; i < cases.size(); ++i) {
        const auto &A = cases[i];
        const Eigen::MatrixXd P = rbs::pinv(A);
        EXPECT_EQ(P.rows(), A.cols()) << "case " << i;
        EXPECT_EQ(P.cols(), A.rows()) << "case " << i;
        EXPECT_TRUE(P.allFinite()) << "case " << i;
        EXPECT_TRUE((A * P * A).isApprox(A, 1e-9)) << "case " << i;      // A P A = A
        EXPECT_TRUE((P * A * P).isApprox(P, 1e-9)) << "case " << i;      // P A P = P
        EXPECT_TRUE((A * P).isApprox((A * P).transpose(), 1e-9)) << "case " << i;
        EXPECT_TRUE((P * A).isApprox((P * A).transpose(), 1e-9)) << "case " << i;
    }
}

TEST(RoboMathLinearAlgebra, PseudoInverseOfZeroAndEmpty)
{
    EXPECT_TRUE(rbs::pinv(Eigen::MatrixXd::Zero(3, 3)).isApprox(Eigen::MatrixXd::Zero(3, 3), kTol));
    const Eigen::MatrixXd Pe = rbs::pinv(Eigen::MatrixXd(0, 0));
    EXPECT_EQ(Pe.rows(), 0);
    EXPECT_EQ(Pe.cols(), 0);
}

TEST(RoboMathLinearAlgebra, PseudoInverseOfInvertibleMatrixEqualsInverse)
{
    Eigen::Matrix3d A;
    A << 4, 1, 2, 0, 3, 1, 1, 0, 5;
    EXPECT_TRUE(rbs::pinv(A).isApprox(A.inverse(), 1e-9));
}

TEST(RoboMathLinearAlgebra, PseudoInverseToleranceRejectsTinySingularValues)
{
    Eigen::Matrix2d A = Eigen::Matrix2d::Identity();
    A(1, 1) = 1e-10;

    const Eigen::Matrix2d loose = rbs::pinv<double>(A, 1e-6);
    EXPECT_NEAR(loose(0, 0), 1.0, 1e-9);
    EXPECT_NEAR(loose(1, 1), 0.0, 1e-12);

    const Eigen::Matrix2d tight = rbs::pinv<double>(A, 1e-15);
    EXPECT_NEAR(tight(1, 1), 1e10, 1e-3);
}

TEST(RoboMathLinearAlgebra, PseudoInverseFloatInstantiation)
{
    const Eigen::MatrixXf A = Eigen::MatrixXf::Random(3, 2);
    const Eigen::MatrixXf P = rbs::pinv<float>(A);
    EXPECT_EQ(P.rows(), 2);
    EXPECT_EQ(P.cols(), 3);
    EXPECT_TRUE((A * P * A).isApprox(A, 1e-3f));
}
