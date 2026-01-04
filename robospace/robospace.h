/**
 * Author: luoqi
 * Created Date: 2025-11-27 00:38:54
 * Last Modified: 2026-01-04 23:50:27
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2025 <*****>
 * Description:
 */

#ifndef _ROBOSPACE_H_
#define _ROBOSPACE_H_

#include "robolink.hpp"
#include "robotensor.hpp"
#include "robochain.hpp"
#include "robomath.hpp"
#include "robotype.h"

namespace robospace {
    template <int DOF, int LINK_NUM, typename FP = double, AngleUnit UNIT = AngleUnit::DEG>
    class RoboSpace : public RoboChain<DOF, LINK_NUM, FP, UNIT> {
    public: 
        RoboSpace() = default;
        ~RoboSpace() = default;
        
    };

} // namespace robospace

#endif
