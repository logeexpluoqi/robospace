/**
 * Author: luoqi
 * Created Date: 2025-11-27 00:39:34
 * Last Modified: 2026-10-10 22:06:37
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2025 <*****>
 * Description: robospace ALGORITHM header: kinematics and inverse kinematics.
 *
 *              This header implements the default kinematic algorithms for the robot model
 *              defined in robochain.hpp:
 *                - forward kinematics tr() / fk()      (modified DH chain accumulation);
 *                - geometric Jacobian jacob()          (world frame, [Jv ; Jw]);
 *                - damped least-squares inverse kinematics ik() with backtracking line search;
 *                - the internal helpers of those algorithms: task_error(), clamp_joints(),
 *                  step_to_joint_unit().
 *              Everything lives in `robospace::kinematic_impl` as free function templates that
 *              take the chain as their first argument, so the algorithms are decoupled from the
 *              model and can be replaced or extended.
 *
 *              The model itself (links, joint limits, joint state, topology, transform cache)
 *              is defined in robochain.hpp; robospace.h aggregates both.
 *
 *              Algorithms can be replaced in three ways:
 *                1. derive from RoboChain and override the virtual tr / fk / jacob / pinvjacob / ik;
 *                2. replace or add an implementation of the `kinematic_impl` templates right here
 *                   (keep the declarations in robochain.hpp in sync when a signature changes);
 *                3. ignore both and compose your own algorithm from the primitives in
 *                   robomath.hpp / robotensor.hpp plus the RoboChain model accessors
 *                   (links(), joints(), the public dh_terms() / dh_matrix() helpers).
 *
 *              NOTE: RoboChain only DECLARES the `kinematic_impl` templates, so a translation unit
 *              that includes robochain.hpp alone compiles and can define / construct a robot model
 *              and read/write its state. The definitions below are instantiated at their call site,
 *              so a program that calls tr / fk / jacob / pinvjacob / ik - and also a program that
 *              merely constructs a RoboChain and links, because the dispatch table of the
 *              polymorphic class points at the forwarding bodies - must include this header in one
 *              of its translation units to provide those definitions.
 *
 *              Unit conventions (see also robochain.hpp):
 *                - angular unit of the joint values q follows the UNIT template argument (DEG by default);
 *                - lengths are always in mm;
 *                - Jacobian columns are per radian for revolute joints and per mm for prismatic ones,
 *                  i.e. J maps q_dot (rad or mm) to [linear velocity (mm/s); angular velocity (rad/s)];
 *                - the pose vector is [x, y, z, rx, ry, rz] with the same angular unit UNIT.
 */

#ifndef _ROBOKINEMATIC_HPP_
#define _ROBOKINEMATIC_HPP_

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

#include "robochain.hpp"
#include "robomath.hpp"
#include "robotype.h"

namespace robospace {
    namespace kinematic_impl {

        /**
         * @brief Task space error from the end effector transform
         *
         * TASK_DIM == 6: [position (mm); rotation vector (rad)]; TASK_DIM == 3: position only.
         *
         * The orientation error is the log map (axis-angle) of R_target * R_cur^T: its direction is the
         * equivalent rotation axis in the world frame and its norm the equivalent angle, which is most
         *
         * @param chain model (used for its compile-time task dimension)
         * @param T current end effector transform T(0, n)
         * @param p_target target position [x, y, z]
         * @param R_target target orientation (ignored by a position task)
         */
        template<typename ChainT>
        auto task_error(const ChainT &,
                        const MatX<4, 4, typename ChainT::Scalar> &T,
                        const VecX<3, typename ChainT::Scalar> &p_target,
                        const MatX<3, 3, typename ChainT::Scalar> &R_target)
                -> VecX<ChainT::task_dim, typename ChainT::Scalar>
        {
            using FP = typename ChainT::Scalar;
            constexpr int TASK_DIM = ChainT::task_dim;

            VecX<TASK_DIM, FP> err;
            err.template head<3>() = p_target - T.template block<3, 1>(0, 3);

            if constexpr(TASK_DIM == 6) {
                const MatX<3, 3, FP> R_err = R_target * T.template block<3, 3>(0, 0).transpose();
                const Eigen::AngleAxis<FP> aa(R_err);
                err.template tail<3>() = aa.angle() * aa.axis();
            } else {
                (void)R_target; // a position task ignores the target orientation
            }
            return err;
        }

        /**
         * @brief Clamp each joint value into its own limits
         *
         * @param chain model providing the per-joint limits (in the chain angular unit)
         * @param q joint vector (expression types are accepted)
         */
        template<typename ChainT, typename VecT>
        auto clamp_joints(const ChainT &chain, const VecT &q) -> VecX<ChainT::link_num, typename ChainT::Scalar>
        {
            using FP = typename ChainT::Scalar;
            constexpr int LINK_NUM = ChainT::link_num;

            VecX<LINK_NUM, FP> qc;
            for(int i = 0; i < LINK_NUM; i++) {
                qc(i) = clip<FP>(q(i), chain.links()[i].qlim());
            }
            return qc;
        }

        /**
         * @brief Convert a joint increment from per radian / per mm into joint state units (UNIT / mm)
         */
        template<typename ChainT, typename VecT>
        auto step_to_joint_unit(const ChainT &chain,
                                const VecT &step) -> VecX<ChainT::link_num, typename ChainT::Scalar>
        {
            using FP = typename ChainT::Scalar;
            constexpr int LINK_NUM = ChainT::link_num;

            VecX<LINK_NUM, FP> s = step;
            if(ChainT::unit == AngleUnit::DEG) {
                for(int i = 0; i < LINK_NUM; i++) {
                    if(chain.links()[i].jtype() == JointType::REVOLUTE) {
                        s(i) = rad2deg<FP>(step(i));
                    }
                }
            }
            return s;
        }

        /**
         * @brief Homogeneous transform T(j_start, j_end) from the modified DH parameters
         *
         * Accumulates T = T(j_start, j_start+1) * ... * T(j_end-1, j_end). The joint values are
         * used as given: joint limits are NOT validated here (fk / jacob / ik validate them).
         *
         * @throw std::logic_error if the links are not initialised
         * @throw std::invalid_argument if the index range is invalid
         */
        template<typename ChainT, typename VecT>
        auto tr(const ChainT &chain, const VecT &q, const int j_start, const int j_end)
                -> MatX<4, 4, typename ChainT::Scalar>
        {
            using FP = typename ChainT::Scalar;
            constexpr int LINK_NUM = ChainT::link_num;

            chain.check_init();
            if(j_start < 0 || j_end > LINK_NUM || j_start >= j_end) {
                throw std::invalid_argument("j_start and j_end must be valid indices");
            }

            MatX<4, 4, FP> T = MatX<4, 4, FP>::Identity();
            for(int i = j_start; i < j_end; i++) {
                FP theta = 0, d = 0;
                chain.dh_terms(i, q(i), theta, d);
                T = T * chain.dh_matrix(chain.links()[i], theta, d);
            }
            return T;
        }

        /**
         * @brief Geometric Jacobian matrix
         *
         * Returns the task space Jacobian expressed in the world frame:
         *     J = [ Jv ; Jw ], Jv is the linear part (mm per joint unit), Jw the angular part (rad per joint unit)
         * revolute joint i: Jv = z(i-1) x (p_e - p(i-1)), Jw = z(i-1)
         * prismatic joint i: Jv = z(i-1), Jw = 0
         * where z(i-1) and p(i-1) are the z axis and origin of the joint axis frame in the world frame.
         *
         * @throw std::logic_error if the links are not initialised
         * @throw std::invalid_argument if a joint value is out of range
         */
        template<typename ChainT, typename VecT>
        auto jacob(const ChainT &chain,
                   const VecT &q) -> MatX<ChainT::task_dim, ChainT::link_num, typename ChainT::Scalar>
        {
            using FP = typename ChainT::Scalar;
            constexpr int TASK_DIM = ChainT::task_dim;
            constexpr int LINK_NUM = ChainT::link_num;

            chain.check_joints(q);

            MatX<TASK_DIM, LINK_NUM, FP> J = MatX<TASK_DIM, LINK_NUM, FP>::Zero();

            // transforms of each joint frame relative to the base frame {0}: T0_i[i] is T(0, i)
            MatX<4, 4, FP> T0_i[LINK_NUM + 1];
            T0_i[0] = MatX<4, 4, FP>::Identity();
            for(int i = 0; i < LINK_NUM; i++) {
                FP theta = 0, d = 0;
                chain.dh_terms(i, q(i), theta, d);
                T0_i[i + 1] = T0_i[i] * chain.dh_matrix(chain.links()[i], theta, d);
            }

            const VecX<3, FP> pe = T0_i[LINK_NUM].template block<3, 1>(0, 3);

            for(int i = 0; i < LINK_NUM; i++) {
                // joint axis frame: rotate about x by alpha and translate along x by a, starting
                // from {i}; its z axis is the joint axis and its origin lies on that axis
                const FP alpha = chain.links()[i].alpha(AngleUnit::RAD);
                const FP a = chain.links()[i].a();

                MatX<4, 4, FP> rotx_alpha = MatX<4, 4, FP>::Identity();
                rotx_alpha.template block<3, 3>(0, 0) =
                        Eigen::AngleAxis<FP>(alpha, VecX<3, FP>::UnitX()).toRotationMatrix();

                MatX<4, 4, FP> trans_x = MatX<4, 4, FP>::Identity();
                trans_x.template block<3, 1>(0, 3) = VecX<3, FP>(a, FP(0), FP(0));

                const MatX<4, 4, FP> T_axis = T0_i[i] * rotx_alpha * trans_x;
                const VecX<3, FP> pi = T_axis.template block<3, 1>(0, 3); // joint axis origin
                const VecX<3, FP> zi = T_axis.template block<3, 1>(0, 2); // joint axis direction (unit)

                if(chain.links()[i].jtype() == JointType::REVOLUTE) {
                    J.template block<3, 1>(0, i) = zi.cross(pe - pi);
                    if constexpr(TASK_DIM == 6) {
                        J.template block<3, 1>(3, i) = zi;
                    }
                } else {
                    J.template block<3, 1>(0, i) = zi;
                    if constexpr(TASK_DIM == 6) {
                        J.template block<3, 1>(3, i) = VecX<3, FP>::Zero();
                    }
                }
            }

            return J;
        }

        /**
         * @brief Inverse kinematics: damped least squares with backtracking line search
         *
         * Solves for joint values that drive the end effector pose towards the target. Each iteration:
         *  1. the task error is [position error (mm); orientation rotation vector error (rad)] for
         *        TASK_DIM == 6, or the position error alone for TASK_DIM == 3; the orientation part is
         *        the log map (axis-angle) of R_target * R_cur^T;
         *  2. the linear rows of J scale as mm/rad while the angular rows are dimensionless, a gap of
         *        up to several hundred. Both the angular rows and the angular error are scaled by a
         *        characteristic length (distance from base to end effector) so that the least squares
         *        problem stays well conditioned;
         *  3. steps follow the damped least-squares direction (J^T J + lambda*max(diag(J^T J))I)^-1 J^T e,
         *        the damping keeping the direction bounded and joint speeds finite near singularities;
         *  4. the step length is set by a backtracking line search: only steps that reduce the error
         *        are accepted, otherwise the length is halved; if even a tiny step fails the damping is
         *        increased and the direction recomputed, and a repeated failure is reported as a local
         *        minimum / precision limit.
         *
         * The forward model and the Jacobian are taken through the virtual tr() / jacob() of the
         * chain, so a derived class that replaces them also replaces the model used here.
         *
         * @param chain model (non-const: the iteration caches the end effector transform through
         *              the non-const jacob(q, settr = true), exactly as the pre-split member did)
         * @param pt target in task space: [x, y, z] for TASK_DIM == 3, or
         *           [x, y, z, rx, ry, rz] for TASK_DIM == 6 (angular unit UNIT)
         * @param q0 initial guess
         * @param tol convergence tolerance on the 2-norm of the task error vector
         * @param max_iter maximum number of iterations
         * @param order euler angle order of the target pose
         * @return VecT joint solution, angular unit UNIT
         * @throw std::logic_error if the links are not initialised
         * @throw std::invalid_argument if an argument is invalid or the initial guess is out of range
         * @throw std::runtime_error if the iteration does not converge
         */
        template<typename ChainT, typename VecT, typename PoseT>
        VecT ik(ChainT &chain,
                const PoseT &pt,
                const VecT &q0,
                const typename ChainT::Scalar tol,
                const int max_iter,
                const std::string &order)
        {
            using FP = typename ChainT::Scalar;
            constexpr int TASK_DIM = ChainT::task_dim;
            constexpr int LINK_NUM = ChainT::link_num;

            chain.check_init();
            chain.check_joints(q0);
            if(tol <= FP(0)) {
                throw std::invalid_argument("tol must be positive");
            }
            if(max_iter <= 0) {
                throw std::invalid_argument("max_iter must be positive");
            }

            const VecX<3, FP> p_target = pt.template head<3>();

            // R_target only matters for a 6-D pose task; a position task passes the
            // identity, which task_error() ignores. Consequently `order` is only
            // evaluated (and validated) for TASK_DIM == 6.
            MatX<3, 3, FP> R_target = MatX<3, 3, FP>::Identity();
            if constexpr(TASK_DIM == 6) {
                R_target = eul2rot<FP, ChainT::unit>(pt.template tail<3>(), order);
            } else {
                (void)order;
            }

            VecX<LINK_NUM, FP> q = q0;
            VecX<TASK_DIM, FP> err = task_error(chain, chain.tr(q, 0, LINK_NUM), p_target, R_target);

            FP lambda = FP(1e-6); // relative damping factor acting on max(diag(J^T J))

            for(int iter = 0; iter < max_iter; iter++) {
                if(err.norm() < tol) {
                    return q;
                }

                // settr = true also caches the end effector transform in T_, avoiding a repeated forward pass
                const MatX<TASK_DIM, LINK_NUM, FP> J = chain.jacob(q, true);

                MatX<TASK_DIM, LINK_NUM, FP> Js = J;
                VecX<TASK_DIM, FP> es = err;

                // For a 6-D pose task the linear rows scale as mm/rad while the angular
                // rows are dimensionless; both the angular rows and the angular error are
                // therefore scaled by the characteristic length (base-to-end distance) to
                // keep the least squares problem well conditioned. A pure position task
                // needs no such scaling.
                if constexpr(TASK_DIM == 6) {
                    const MatX<4, 4, FP> T = chain.tr();
                    const FP lever = std::max(FP(1), T.template block<3, 1>(0, 3).norm());
                    Js.template bottomRows<3>() *= lever;
                    es.template tail<3>() = err.template tail<3>() * lever;
                }

                const MatX<LINK_NUM, LINK_NUM, FP> JtJ = Js.transpose() * Js;
                const FP scale = JtJ.diagonal().cwiseAbs().maxCoeff();
                const VecX<LINK_NUM, FP> Jte = Js.transpose() * es;

                bool step_found = false;
                for(int damp_trial = 0; damp_trial < 12; damp_trial++) {
                    const FP damp =
                            lambda * scale + std::numeric_limits<FP>::epsilon() * std::numeric_limits<FP>::epsilon();
                    const MatX<LINK_NUM, LINK_NUM, FP> A = JtJ + damp * MatX<LINK_NUM, LINK_NUM, FP>::Identity();

                    VecX<LINK_NUM, FP> step = A.ldlt().solve(Jte);
                    if(!step.allFinite()) {
                        lambda *= FP(10);
                        continue;
                    }

                    // trust region: limit the joint increment per iteration. For large errors or near
                    // singularities the least-squares solution may suggest steps of thousands of degrees,
                    // which invalidates the linearisation, so each joint type is capped (0.5 rad / 50 mm)
                    FP max_ratio = FP(0);
                    for(int i = 0; i < LINK_NUM; i++) {
                        const FP cap = (chain.links()[i].jtype() == JointType::REVOLUTE) ? ChainT::kMaxRotationStep
                                                                                         : ChainT::kMaxTranslationStep;
                        max_ratio = std::max(max_ratio, std::abs(step(i)) / cap);
                    }
                    if(max_ratio > FP(1)) {
                        step /= max_ratio;
                    }

                    // convert the step from per radian / per mm into joint state units
                    step = step_to_joint_unit(chain, step);

                    // backtracking line search: only accept a step that strictly decreases the error
                    FP alpha = FP(1);
                    for(int back = 0; back < 24; back++) {
                        const VecX<LINK_NUM, FP> q_try = clamp_joints(chain, q + alpha * step);
                        const VecX<TASK_DIM, FP> err_try =
                                task_error(chain, chain.tr(q_try, 0, LINK_NUM), p_target, R_target);
                        if(err_try.norm() < err.norm()) {
                            q = q_try;
                            err = err_try;
                            step_found = true;
                            break;
                        }
                        alpha *= FP(0.5);
                    }

                    if(step_found) {
                        lambda = std::max(lambda * FP(0.3), FP(1e-10)); // weaken the damping after a successful step
                        break;
                    }

                    lambda *= FP(10); // the direction failed, increase damping and recompute it
                    if(lambda > FP(1e10)) {
                        break;
                    }
                }

                if(!step_found) {
                    break; // local minimum or precision limit: report non-convergence
                }
            }

            throw std::runtime_error("Inverse kinematics failed to converge, error norm: " +
                                     std::to_string(err.norm()));
        }

    } // namespace kinematic_impl
} // namespace robospace

#endif
