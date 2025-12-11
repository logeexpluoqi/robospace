/**
 * Author: luoqi
 * Created Date: 2025-11-27 00:39:4
 * Last Modified: 2025-12-11 19:01:26
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2025 <*****>
 * Description:
 */

#ifndef _ROBOMAT_HPP_
#define _ROBOMAT_HPP_

#include "robotype.h"

namespace robospace {
    
    /**
     * @brief Kronecker product of two matrices
     * 
     * @param A input m x n Matrix
     * @param B input p x q Matrix
     * @return m*p x n*q Matrix
     */
    template<typename DerivedA, typename DerivedB> Matrix<typename DerivedA::Scalar, Dynamic, Dynamic>
    kron(const MatrixBase<DerivedA> &A, const MatrixBase<DerivedB> &B)
    {
        using Scalar = typename DerivedA::Scalar;
        int rows = A.rows() * B.rows();
        int cols = A.cols() * B.cols();
        Matrix<Scalar, Dynamic, Dynamic> Y(rows, cols);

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
     * @brief generate M matrix for solving Ai * X = Y * Bi, (i >= 2), Ai, Bi, X, Y are matrices
     * Mz = 0
     * M = [M1; M2; ...]
     * z = [vec(X); vec(Y)]
     * Mi = [kron(I, Ai), -kron(Bi.transpose(), Ib)] [vec(X)l vec(Y)]
     * 
     * @param Ai input m x n Matrix
     * @param Bi input p x q Matrix
     * @return Mi, m*p x n*q Matrix
     */
    template<typename FP = double>
    MatX<XDIM, XDIM, FP> mat2vec(MatX<XDIM, XDIM, FP> Ai, MatX<XDIM, XDIM, FP> Bi)
    {
        auto arows = Ai.rows();
        auto acols = Ai.cols();
        auto brows = Bi.rows();
        auto bcols = Bi.cols();
        
        MatX<XDIM, XDIM, FP> Mi(arows * brows, acols * bcols * 2);
        MatX<XDIM, XDIM, FP> Ia = MatX<XDIM, XDIM, FP>::Identity(arows, arows);
        MatX<XDIM, XDIM, FP> Ib = MatX<XDIM, XDIM, FP>::Identity(brows, brows);

        Mi << kron(Ia, Ai), -kron(Bi.transpose(), Ib);
        return Mi;
    }

} // namespace robospace

#endif
