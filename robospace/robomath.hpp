/**
 * Author: luoqi
 * Created Date: 2025-12-05 00:43:23
 * Last Modified: 2025-12-09 00:28:12
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2025 <*****>
 * Description:
 */

#ifndef _ROBOMATH_HPP_
#define _ROBOMATH_HPP_

#include <Eigen/Dense>
#include "robotype.h"

namespace robospace {

    template<typename T>
    T deg2rad(T deg) {
        return deg * M_PI / 180.0;
    }

    template<typename T>
    T rad2deg(T rad) {
        return rad * 180.0 / M_PI;
    }

} // namespace robospace

#endif
