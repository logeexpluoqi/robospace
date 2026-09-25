/**
 * @file robotensor_test.cpp
 * @brief Unit tests for robotensor.hpp: Kronecker product and the constraint
 *        matrix construction for AX = YB.
 */

#include <gtest/gtest.h>

#include <vector>

#include "robospace/robotensor.hpp"

namespace rbs = robospace;

namespace {
    constexpr double kTol = 1e-12;

    // reference implementation: Kronecker product straight from the definition
    Eigen::MatrixXd refKron(const Eigen::MatrixXd &A, const Eigen::MatrixXd &B)
    {
        Eigen::MatrixXd Y(A.rows() * B.rows(), A.cols() * B.cols());
        for(Eigen::Index i = 0; i < A.rows(); ++i) {
            for(Eigen::Index j = 0; j < A.cols(); ++j) {
                Y.block(i * B.rows(), j * B.cols(), B.rows(), B.cols()) = A(i, j) * B;
            }
        }
        return Y;
    }
} // namespace

TEST(RoboTensorKron, MatchesDefinitionForSquareOperands)
{
    Eigen::Matrix2d A;
    A << 1, 2, 3, 4;
    Eigen::Matrix3d B = Eigen::Matrix3d::Identity() * 2.0;
    EXPECT_TRUE(rbs::kron(A, B).isApprox(refKron(A, B), kTol));
}

TEST(RoboTensorKron, DimensionFollowsOuterProduct)
{
    Eigen::MatrixXd A = Eigen::MatrixXd::Random(2, 3);
    Eigen::MatrixXd B = Eigen::MatrixXd::Random(4, 5);
    auto K = rbs::kron(A, B);
    EXPECT_EQ(K.rows(), 8);
    EXPECT_EQ(K.cols(), 15);
    EXPECT_TRUE(K.isApprox(refKron(A, B), kTol));
}

TEST(RoboTensorKron, ScalarsAndVectors)
{
    Eigen::MatrixXd a(1, 1);
    a << 3.0;
    Eigen::Vector2d v(1.0, -2.0);
    EXPECT_TRUE(rbs::kron(a, v).isApprox(3.0 * v, kTol));
    EXPECT_TRUE(rbs::kron(v, a).isApprox(3.0 * v, kTol));
}

TEST(RoboTensorKron, IdentityPropertyGivesBlockDiagonal)
{
    Eigen::MatrixXd A = Eigen::MatrixXd::Random(2, 2);
    Eigen::MatrixXd I = Eigen::MatrixXd::Identity(3, 3);
    auto K = rbs::kron(I, A);
    EXPECT_EQ(K.rows(), 6);
    EXPECT_TRUE(K.isApprox(refKron(I, A), kTol));
}

TEST(RoboTensorKron, SinglePrecisionOperandsStaySinglePrecision)
{
    const Eigen::Matrix2f Af = Eigen::Matrix2f::Identity();
    const Eigen::Matrix2f Bf = Eigen::Matrix2f::Identity() * 2.0f;
    const auto K = rbs::kron(Af, Bf);
    static_assert(std::is_same_v<typename std::decay_t<decltype(K)>::Scalar, float>);
    EXPECT_EQ(K.rows(), 4);
    EXPECT_NEAR(K(0, 0), 2.0, 1e-6);
}

/* ------------------------------------------------------------------ vecmat */

TEST(RoboTensorVecmat, SquareOperandsGiveHomogeneousConstraint)
{
    Eigen::Matrix3d A, B, X;
    A << 1, 2, 3, 4, 5, 6, 7, 8, 10;
    B << 2, 0, 1, 0, 1, 0, 1, 0, 3;
    X << 1, 0, 0, 0, 2, 0, 0, 0, 3;
    const Eigen::Matrix3d Y = A * X * B.inverse(); // makes A X = Y B hold

    auto M = rbs::vecmat(A, B);
    ASSERT_EQ(M.rows(), 9);
    ASSERT_EQ(M.cols(), 18);

    Eigen::VectorXd z(18);
    Eigen::Map<Eigen::Matrix3d>(z.data(), 3, 3) = X;
    Eigen::Map<Eigen::Matrix3d>(z.data() + 9, 3, 3) = Y;
    EXPECT_LT((M * z).norm(), 1e-9);
}

TEST(RoboTensorVecmat, NonSquareOperandsHaveCorrectShape)
{
    Eigen::MatrixXd A = Eigen::MatrixXd::Random(3, 4); // m=3, n=4
    Eigen::MatrixXd B = Eigen::MatrixXd::Random(2, 5); // p=2, q=5
    auto M = rbs::vecmat(A, B);
    // (m*q) x (n*q + m*p)
    EXPECT_EQ(M.rows(), 15);
    EXPECT_EQ(M.cols(), 26);
}

TEST(RoboTensorVecmat, NonSquareSolutionLiesInNullSpace)
{
    Eigen::MatrixXd A = Eigen::MatrixXd::Random(3, 4);
    Eigen::MatrixXd B = Eigen::MatrixXd::Random(2, 5);
    Eigen::MatrixXd Y = Eigen::MatrixXd::Random(3, 2);
    // with X = A^+ Y B we get A X = A A^+ Y B = Y B (A has full row rank)
    Eigen::MatrixXd X = A.completeOrthogonalDecomposition().pseudoInverse() * Y * B;
    ASSERT_LT((A * X - Y * B).cwiseAbs().maxCoeff(), 1e-9);

    auto M = rbs::vecmat(A, B);
    Eigen::VectorXd z(4 * 5 + 3 * 2);
    Eigen::Map<Eigen::MatrixXd>(z.data(), 4, 5) = X;
    Eigen::Map<Eigen::MatrixXd>(z.data() + 20, 3, 2) = Y;
    EXPECT_LT((M * z).norm(), 1e-9);
}

TEST(RoboTensorVecmat, ColumnMajorVectorisationOrder)
{
    // explicitly check the column-stacking convention of vec on a small example
    Eigen::MatrixXd A = Eigen::MatrixXd::Random(2, 2);
    Eigen::MatrixXd B = Eigen::MatrixXd::Random(2, 2);
    Eigen::MatrixXd X = Eigen::MatrixXd::Random(2, 2);
    Eigen::MatrixXd Y = A * X * B.inverse();

    auto M = rbs::vecmat(A, B);
    std::vector<double> zdata(8);
    Eigen::Map<Eigen::MatrixXd>(zdata.data(), 2, 2) = X;
    Eigen::Map<Eigen::MatrixXd>(zdata.data() + 4, 2, 2) = Y;
    Eigen::Map<Eigen::VectorXd> z(zdata.data(), 8);
    EXPECT_LT((M * z).norm(), 1e-9);

    // with a row-major ordering the constraint no longer holds, so the column-stacking
    // convention cannot be swapped
    std::vector<double> bad = { X(0, 0), X(0, 1), X(1, 0), X(1, 1), Y(0, 0), Y(0, 1), Y(1, 0), Y(1, 1) };
    Eigen::Map<Eigen::VectorXd> z_bad(bad.data(), 8);
    EXPECT_GT((M * z_bad).norm(), 1e-6);
}

TEST(RoboTensorVecmat, ExtractSolutionFromNullSpaceViaSvd)
{
    // end-to-end usage: build M from pose observations, extract the null space vector,
    // restore X and Y, and verify A X = Y B
    Eigen::MatrixXd A = Eigen::MatrixXd::Random(3, 3);
    Eigen::MatrixXd B = Eigen::MatrixXd::Random(3, 3);
    Eigen::MatrixXd X = Eigen::MatrixXd::Random(3, 3);
    Eigen::MatrixXd Y = A * X * B.inverse();

    auto M = rbs::vecmat(A, B);
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(M, Eigen::ComputeFullV);
    Eigen::VectorXd z = svd.matrixV().col(M.cols() - 1); // null space direction of the smallest singular value

    Eigen::MatrixXd Xe = Eigen::Map<const Eigen::MatrixXd>(z.data(), 3, 3);
    Eigen::MatrixXd Ye = Eigen::Map<const Eigen::MatrixXd>(z.data() + 9, 3, 3);
    ASSERT_GT(Xe.norm() * Ye.norm(), 0.0);

    // the null space vector is proportional to the true solution, so A Xe and Ye B share
    // the same ratio
    Eigen::MatrixXd lhs = A * Xe;
    Eigen::MatrixXd rhs = Ye * B;
    EXPECT_LT((lhs - rhs).cwiseAbs().maxCoeff(), 1e-9);
}
