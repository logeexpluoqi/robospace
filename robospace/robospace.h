/**
 * Author: luoqi
 * Created Date: 2025-11-27 00:38:54
 * Last Modified: 2026-10-13 21:29:4
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2025 <*****>
 * Description: robospace AGGREGATION header.
 *
 *              This header aggregates the public interfaces of the whole library: it includes
 *              every module header and defines nothing by itself. Include it for full access,
 *              or include the module you need directly (e.g. robospace/robochain.hpp for the
 *              robot model together with its default kinematics).
 */

#ifndef _ROBOSPACE_H_
#define _ROBOSPACE_H_

#include "robotype.h"        // base types and aliases
#include "robomath.hpp"      // pose representation and numerical linear algebra
#include "robolink.hpp"      // single link model (joint type, modified DH parameters)
#include "robochain.hpp"     // CORE: robot model + default kinematics (tr / fk / jacob / ik)
#include "robodynamic.hpp"   // dynamics (placeholder, no interface yet)
#include "robotensor.hpp"    // tensor and calibration helpers

/*
 * ============================================================================
 *  Public interface index
 * ============================================================================
 *  Navigation aid only: the authoritative signatures, default arguments, units and
 *  exception contracts live in the module headers. Every public name lives in the
 *  first-level `robospace` namespace; the `detail` namespaces are internal.
 *
 *  Each module is split into  Types / Classes / Functions  so a name is quick to
 *  locate. In a class, a getter/setter pair shares one entry, and an entry marked
 *  [virtual] can be overridden in a derived class to replace the default algorithm.
 *
 * ----------------------------------------------------------------------------
 *  [robotype.h]  base types and aliases
 * ----------------------------------------------------------------------------
 *   Types
 *     AngleUnit                               { DEG, RAD }, angular unit selector
 *     ChainTopo                               { SERIAL, CLOSED }, kinematic topology tag
 *     DYNAMIC                                 -1, marker for a runtime-sized dimension
 *
 *   Aliases
 *     PoseVec<FP>                             Eigen::Vector<FP, 6>, pose [x, y, z, rx, ry, rz]
 *     JointVec<N, FP>                         Eigen::Vector<FP, N>, joint configuration
 *     VecX<N, FP>                             Eigen::Vector<FP, N>
 *     MatX<R, C, FP>                          Eigen::Matrix<FP, R, C>
 *
 * ----------------------------------------------------------------------------
 *  [robomath.hpp]  pose representation and numerical linear algebra
 * ----------------------------------------------------------------------------
 *   Constants
 *     kPi<T>                                  pi constant, templated on the scalar type
 *
 *   Functions
 *     deg2rad(deg)                            degrees -> radians (scalar and vector overloads)
 *     rad2deg(rad)                            radians -> degrees (scalar and vector overloads)
 *     fmod(x, y)                              floating point modulo, the sign follows x
 *     in_range(x, lim)                        closed-interval containment test
 *     clip(x, lim)                            clamp a value into [min, max]
 *     eul2rot<T, UNIT>(eul, order)            euler angles -> rotation matrix
 *     rot2eul<T, UNIT>(R, order)              rotation matrix -> euler angles (inverse)
 *     tform2trvec<T, UNIT>(T, order)          homogeneous transform -> pose vector
 *     trvec2tform<T, UNIT>(p, order)          pose vector -> homogeneous transform
 *     quat2rot(q)                             quaternion -> rotation matrix
 *     rot2quat(R)                             rotation matrix -> unit quaternion
 *     quat2eul<T, UNIT>(q, order)             quaternion -> euler angles
 *     eul2quat<T, UNIT>(eul, order)           euler angles -> quaternion
 *     itform(T)                               inverse of a rigid homogeneous transform
 *     rank(mat)                               matrix rank (full-pivot LU)
 *     pinv<T>(mat, eps)                       Moore-Penrose pseudo-inverse (SVD)
 *
 * ----------------------------------------------------------------------------
 *  [robolink.hpp]  single link: joint type and modified DH parameters
 * ----------------------------------------------------------------------------
 *   Types
 *     JointType                               { REVOLUTE, PRISMATIC }, joint variable is theta / d
 *     StandardDhLink<FP>                      one row of a STANDARD DH table: theta, d, a, alpha
 *
 *   Classes
 *     RoboLink<FP, UNIT>                      one link under the modified DH (Craig) convention
 *       The DH constants are read-only after construction; the joint state is
 *       read/written through q(). Members:
 *       create(...)                           build / reset the link from its DH parameters
 *       name()                                link name
 *       alpha(unit)                           DH alpha (twist about x(i-1))
 *       a()                                   DH a (common normal length, mm)
 *       d()                                   DH d (mm), independent of the joint state
 *       theta(unit)                           DH theta constant part, independent of the joint state
 *       offset() / offset(v)                  joint zero offset (get / set)
 *       qlim() / qlim(lim)                    joint limits (get / set)
 *       q() / q(v)                            joint state (get / set, range checked)
 *       jtype() / jtype(t)                    joint type (get / set)
 *
 *   Functions
 *     form_sdh(sdh, types, qlim, ...)         convert a STANDARD DH chain into modified DH links
 *
 * ----------------------------------------------------------------------------
 *  [robochain.hpp]  core: serial robot model + default kinematics
 * ----------------------------------------------------------------------------
 *   Classes
 *     RoboChain<...>                          serial open-chain robot model and its default kinematics
 *       Template: RoboChain<TASK_DIM, LINK_NUM, FP = double, UNIT = AngleUnit::DEG>
 *       Traits  : topology, task_dim, link_num, unit, Scalar, JointVector, Pose,
 *                 kMaxRotationStep, kMaxTranslationStep   (compile-time model traits)
 *       Members:
 *       create(name, links)                   build / reset the model (links.size() must equal LINK_NUM)
 *       initialized()                         true once the link list is configured
 *       tr(q, j_start, j_end)                 homogeneous transform T(j_start, j_end)   [virtual]
 *       fk(q, settr, order)                   forward kinematics: 6-D pose from joint values   [virtual]
 *       jacob(q, settr)                       geometric Jacobian, world frame [Jv ; Jw]   [virtual]
 *       pinvjacob(q, eps, settr)              pseudo-inverse of the Jacobian   [virtual]
 *       ik(pt, q0, tol, max_iter, order)      damped least-squares IK from an initial guess   [virtual]
 *       ik(pt, tol, max_iter, setj, order)    damped least-squares IK from the joint state   [virtual]
 *       joints() / joints(q)                  joint state (get / set)
 *       offsets() / offsets(o)                joint zero offsets (get / set)
 *       name()                                robot name
 *       links()                               link list
 *       tr()                                  transform most recently cached through settr
 *       dh_terms(i, qi, theta, d)             DH theta / d of link i   (advanced, algorithm layer)
 *       dh_matrix(link, theta, d)             single-link DH transform   (advanced, algorithm layer)
 *       check_init() / check_joints(q)        validation helpers   (advanced)
 *
 *       The [virtual] entries forward to the default algorithms in the internal
 *       `robospace::detail` layer; override them to replace an algorithm.
 *
 *     RoboSpace<...>                          placeholder deriving from RoboChain, adds nothing yet
 *
 *   Note
 *     Closed / parallel chains are not implemented; a separate RoboClosedChain
 *     family is reserved (see the comment at the end of robochain.hpp).
 *
 * ----------------------------------------------------------------------------
 *  [robodynamic.hpp]  dynamics
 * ----------------------------------------------------------------------------
 *   Placeholder
 *     No public interface yet; a RoboDynamics API is planned (see the file header).
 *
 * ----------------------------------------------------------------------------
 *  [robotensor.hpp]  tensor and calibration helpers
 * ----------------------------------------------------------------------------
 *   Functions
 *     kron(A, B)                              Kronecker product A (x) B
 *     vecmat(Ai, Bi)                          constraint matrix for Ai * X = Y * Bi (hand-eye)
 *
 * ============================================================================
 *  Layer rule
 * ============================================================================
 *  robospace.h defines nothing; it only re-exposes the interfaces above. Modules
 *  are listed in dependency order: a module may include only the modules listed
 *  before it, never the ones after it.
 */

#endif
