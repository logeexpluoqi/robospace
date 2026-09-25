/**
 * Author: luoqi
 * Created Date: 2025-12-04 23:31:36
 * Last Modified: 2026-04-06 21:52:43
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

    /**
     * @brief Kinematic topology of a robot model
     *
     * RoboChain models an open (serial) chain and reports `SERIAL`. Closed / parallel
     * mechanisms form a separate model family (a dedicated class with branches and a
     * loop-closure solver); the tag exists so that generic user code can distinguish
     * the two families without relying on class names.
     */
    enum class ChainTopology {
        SERIAL, // open chain: one path from base to end effector
        CLOSED, // closed / parallel chain: reserved, not implemented yet
    };

    const int DYNAMIC = -1; // dynamic dimension

    template<typename FP = double>
    using CPt = Eigen::Vector<FP, 6>; // <x, y, z, rx, ry, rz>, point in cartesian space

    template<int N, typename FP = double>
    using JPt = Eigen::Vector<FP, N>; // joint point in joint space

    template<int N = DYNAMIC, typename FP = double>
    using VecX = Eigen::Vector<FP, N>;

    template<int ROWS = DYNAMIC, int COLS = DYNAMIC, typename FP = double>
    using MatX = Eigen::Matrix<FP, ROWS, COLS>;

} // namespace robospace

#endif
