/**
 * Author: luoqi
 * Created Date: 2025-11-27 00:39:4
 * Last Modified: 2025-12-09 18:13:0
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2025 <*****>
 * Description:
 */

#ifndef _ROBOMAT_HPP_
#define _ROBOMAT_HPP_

#include "robotype.h"

namespace robospace {
    
    template<typename DerivedA, typename DerivedB> Matrix<typename DerivedA::Scalar, Dynamic, Dynamic>
    kron(const MatrixBase<DerivedA> &A, const MatrixBase<DerivedB> &B)
    {
        using Scalar = typename DerivedA::Scalar;
        int rows = A.rows() * B.rows();
        int cols = A.cols() * B.cols();
        Matrix<Scalar, Dynamic, Dynamic> result(rows, cols);

        for(int i = 0; i < A.rows(); ++i) {
            for(int j = 0; j < A.cols(); ++j) {
                int block_row = i * B.rows();
                int block_col = j * B.cols();
                result.block(block_row, block_col, B.rows(), B.cols()) = A(i, j) * B;
            }
        }
        return result;
    }

} // namespace robospace

#endif
