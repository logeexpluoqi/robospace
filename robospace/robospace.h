/**
 * Author: luoqi
 * Created Date: 2025-11-27 00:38:54
 * Last Modified: 2026-09-25 00:00:00
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2025 <*****>
 * Description: robospace AGGREGATION header.
 *
 *              This header only aggregates the public interfaces of the library: it pulls in
 *              every module header and defines nothing itself.
 *
 *                - robotype.h      : base types and aliases (AngleUnit, CPt/JPt/VecX/MatX, DYNAMIC)
 *                - robomath.hpp    : pose representation and numerical linear algebra
 *                - robolink.hpp    : single link model (joint type, modified DH parameters, state, limits)
 *                - robochain.hpp   : CORE - robot definition and algorithm interfaces (RoboChain, RoboSpace)
 *                - robokinematic.hpp : ALGORITHMS - forward kinematics, Jacobian, damped least-squares IK
 *                - robodynamic.hpp : dynamics (placeholder, see the file header)
 *                - robotensor.hpp  : tensor / calibration helpers
 *                - robointerp.hpp  : trajectory interpolation (placeholder, not implemented yet)
 *
 *              Include this header for convenience, or include the module you need directly
 *              (e.g. robospace/robokinematic.hpp for kinematics only).
 */

#ifndef _ROBOSPACE_H_
#define _ROBOSPACE_H_

#include "robotype.h"
#include "robomath.hpp"
#include "robolink.hpp"
#include "robochain.hpp"       // core: robot model + algorithm interfaces
#include "robokinematic.hpp"   // algorithms: fk / jacob / pinvjacob / ik
#include "robodynamic.hpp"     // dynamics (placeholder, see the file header)
#include "robotensor.hpp"
#include "robointerp.hpp"

#endif
