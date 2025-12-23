/**
 * Author: luoqi
 * Created Date: 2025-12-04 23:31:36
 * Last Modified: 2025-12-23 22:12:27
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2025 <*****>
 * Description:
 */

#ifndef _ROBOTYPE_H_
#define _ROBOTYPE_H_

#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace robospace {
    enum class AngleUnit {
        DEG,
        RAD
    };

    using namespace Eigen;

    const int DYNAMIC = -1; // dynamic dimension

    template <typename FP = double>
    using CPt = Vector<FP, 6>; // <x, y, z, rx, ry, rz>, point in cartesian space 

    template <int N, typename FP = double>
    using JPt = Vector<FP, N>; // joint point in joint space

    template <int N = DYNAMIC, typename FP = double>
    using VecX = Vector<FP, N>;

    template <int ROWS = DYNAMIC, int COLS = DYNAMIC, typename FP = double>
    using MatX = Matrix<FP, ROWS, COLS>;

} // namespace robospace

#endif
