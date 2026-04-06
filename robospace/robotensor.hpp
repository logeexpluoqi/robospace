/**
 * Author: luoqi
 * Created Date: 2025-11-27 00:39:4
 * Last Modified: 2026-04-06 21:52:53
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2025 <*****>
 * Description:
 */

#ifndef _ROBOTENSOR_HPP_
#define _ROBOTENSOR_HPP_

#include "robotype.h"

namespace robospace {

    /**
     * @brief Kronecker product of two matrices
     *
     * @param A input m x n Matrix
     * @param B input p x q Matrix
     * @return m*p x n*q Matrix
     */
    template<typename DerivedA, typename DerivedB>
    Eigen::Matrix<typename DerivedA::Scalar, Eigen::Dynamic, Eigen::Dynamic> kron(const Eigen::MatrixBase<DerivedA> &A,
                                                                                  const Eigen::MatrixBase<DerivedB> &B)
    {
        using Scalar = typename DerivedA::Scalar;
        int rows = A.rows() * B.rows();
        int cols = A.cols() * B.cols();
        Eigen::Matrix<Scalar, Eigen::Dynamic, Eigen::Dynamic> Y(rows, cols);

        for(int i = 0; i < A.rows(); ++i) {
            for(int j = 0; j < A.cols(); ++j) {
                int block_row = i * B.rows();
                int block_col = j * B.cols();
                Y.block(block_row, block_col, B.rows(), B.cols()) = A(i, j) * B;
            }
        }
        return Y;
    }

    /**
     * @brief generate M matrix for solving Ai * X = Y * Bi, (i >= 2)
     *        Form: M z = 0, where z = [vec(X); vec(Y)]
     *        Mi = [ kron(I_a, Ai),  -kron(Bi^T, I_b) ]
     *
     * @param Ai input m x n matrix expression
     * @param Bi input p x q matrix expression
     * @return Mi, a (m*p) x (n*q*2) matrix
     */
    template<typename DerivedA, typename DerivedB>
    auto vecmat(const Eigen::MatrixBase<DerivedA> &Ai, const Eigen::MatrixBase<DerivedB> &Bi)
    {
        using Scalar =
                typename Eigen::ScalarBinaryOpTraits<typename DerivedA::Scalar, typename DerivedB::Scalar>::ReturnType;

        const Eigen::Index arows = Ai.rows();
        const Eigen::Index acols = Ai.cols();
        const Eigen::Index brows = Bi.rows();
        const Eigen::Index bcols = Bi.cols();

        Eigen::Matrix<Scalar, Eigen::Dynamic, Eigen::Dynamic> Mi(arows * brows, acols * bcols * 2);

        auto Ia = Eigen::Matrix<Scalar, Eigen::Dynamic, Eigen::Dynamic>::Identity(arows, arows);
        auto Ib = Eigen::Matrix<Scalar, Eigen::Dynamic, Eigen::Dynamic>::Identity(brows, brows);

        Mi << kron(Ia, Ai.template cast<Scalar>()), -kron(Bi.transpose().template cast<Scalar>(), Ib);

        return Mi;
    }

} // namespace robospace

#endif
