/**
 * Author: luoqi
 * Created Date: 2025-12-04 23:31:36
 * Last Modified: 2025-12-05 00:36:25
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2025 <*****>
 * Description:
 */

#ifndef _ROBOTYPE_H_
#define _ROBOTYPE_H_

#include <Eigen/Dense>

namespace robospace {
    using namespace Eigen;
    
    template <typename FP = double>
    using CPt = Vector<FP, 6>; // <x, y, z, rx, ry, rz>, point in cartesian space 

} // namespace robospace

#endif
