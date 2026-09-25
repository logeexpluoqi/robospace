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
     * The result C = A (x) B is an (m*p) x (n*q) matrix whose (i,j) block is A(i,j) * B.
     * The scalar type follows Eigen's binary operator promotion of the operands.
     *
     * @param A input m x n matrix
     * @param B input p x q matrix
     * @return m*p x n*q matrix
     */
    template<typename DerivedA, typename DerivedB>
    auto kron(const Eigen::MatrixBase<DerivedA> &A, const Eigen::MatrixBase<DerivedB> &B)
            -> Eigen::Matrix<typename Eigen::ScalarBinaryOpTraits<typename DerivedA::Scalar,
                                                                  typename DerivedB::Scalar>::ReturnType,
                             Eigen::Dynamic,
                             Eigen::Dynamic>
    {
        using Scalar =
                typename Eigen::ScalarBinaryOpTraits<typename DerivedA::Scalar, typename DerivedB::Scalar>::ReturnType;
        const auto Ac = A.template cast<Scalar>();
        const auto Bc = B.template cast<Scalar>();

        Eigen::Matrix<Scalar, Eigen::Dynamic, Eigen::Dynamic> Y(Ac.rows() * Bc.rows(), Ac.cols() * Bc.cols());
        for(Eigen::Index i = 0; i < Ac.rows(); ++i) {
            for(Eigen::Index j = 0; j < Ac.cols(); ++j) {
                Y.block(i * Bc.rows(), j * Bc.cols(), Bc.rows(), Bc.cols()) = Ac(i, j) * Bc;
            }
        }
        return Y;
    }

    /**
     * @brief Build the constraint matrix for solving Ai * X = Y * Bi (i >= 2)
     *
     * With Ai of size m x n and Bi of size p x q, the unknowns are X (n x q) and
     * Y (m x p). Vectorising both sides with the column-stacking operator vec(.)
     * using vec(A X) = (I (x) A) vec(X) and vec(Y B) = (B^T (x) I) vec(Y) yields the
     * homogeneous linear system
     *     M z = 0,  z = [vec(X); vec(Y)]
     * where
     *     M = [ (I_q (x) A) , -(B^T (x) I_m) ]
     * of size (m*q) x (n*q + m*p). The number of observation columns is q = Bi.cols().
     *
     * @param Ai input m x n matrix
     * @param Bi input p x q matrix
     * @return M of size (m*q) x (n*q + m*p)
     */
    template<typename DerivedA, typename DerivedB>
    auto vecmat(const Eigen::MatrixBase<DerivedA> &Ai, const Eigen::MatrixBase<DerivedB> &Bi)
    {
        using Scalar =
                typename Eigen::ScalarBinaryOpTraits<typename DerivedA::Scalar, typename DerivedB::Scalar>::ReturnType;

        const Eigen::Index arows = Ai.rows(); // m
        const Eigen::Index acols = Ai.cols(); // n
        const Eigen::Index brows = Bi.rows(); // p
        const Eigen::Index bcols = Bi.cols(); // q

        Eigen::Matrix<Scalar, Eigen::Dynamic, Eigen::Dynamic> Mi(arows * bcols, acols * bcols + arows * brows);

        // first block: I_q (x) A acting on vec(X)
        auto Iq = Eigen::Matrix<Scalar, Eigen::Dynamic, Eigen::Dynamic>::Identity(bcols, bcols);
        // second block: B^T (x) I_m acting on vec(Y)
        auto Im = Eigen::Matrix<Scalar, Eigen::Dynamic, Eigen::Dynamic>::Identity(arows, arows);

        Mi << kron(Iq, Ai.template cast<Scalar>()), -kron(Bi.transpose().template cast<Scalar>(), Im);

        return Mi;
    }

} // namespace robospace

#endif
