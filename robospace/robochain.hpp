/**
 * Author: luoqi
 * Created Date: 2025-11-27 00:39:34
 * Last Modified: 2026-10-10 22:09:8
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2025 <*****>
 * Description: robospace CORE header: robot definition.
 *
 *              This header defines the robot itself: the modified DH links and joints
 *              (RoboLink: DH constants, joint limits, joint state), the chain topology,
 *              the transform cache and the kinematic ALGORITHM INTERFACES. It does NOT
 *              contain any kinematic algorithm implementation; the default forward
 *              kinematics, geometric Jacobian and damped least-squares IK are implemented
 *              in robokinematic.hpp, and robospace.h aggregates every public interface.
 *
 *              Layering:
 *                - robochain.hpp     -> model definition + algorithm interfaces (core)
 *                - robokinematic.hpp -> default algorithm implementations
 *                - robospace.h       -> aggregation only
 *
 *              Unit conventions (shared with the algorithm layer):
 *                - the angular unit of the joint values q follows the UNIT template argument (DEG by default);
 *                - lengths are always in mm;
 *                - Jacobian columns are per radian for revolute joints and per mm for prismatic ones,
 *                  i.e. J maps q_dot (rad or mm) to [linear velocity (mm/s); angular velocity (rad/s)];
 *                - the pose vector is [x, y, z, rx, ry, rz] with the same angular unit UNIT.
 *
 *              Algorithm interfaces and their substitution:
 *                - tr / fk / jacob / pinvjacob / ik are virtual, so a derived class that overrides
 *                  them replaces the algorithm without touching this header;
 *                - the inline bodies below only implement the interface and the cache policy and
 *                  forward to the `kinematic_impl` function templates, which are declared here and
 *                  defined in robokinematic.hpp. A translation unit that includes only this header
 *                  still compiles and can define / construct a robot, read/write the joint state and
 *                  offsets, inspect the topology, links and DH primitives and read the cached
 *                  transform (it never references an algorithm body directly);
 *                - the `kinematic_impl` templates are instantiated at the call site, so a program
 *                  that CALLS tr / fk / jacob / pinvjacob / ik must include robokinematic.hpp in one
 *                  of its translation units to provide those definitions. The same holds for a
 *                  program that merely constructs a RoboChain and links: the compiler emits the
 *                  dispatch table of the polymorphic class, which points at the forwarding bodies.
 */

#ifndef _ROBOCHAIN_HPP_
#define _ROBOCHAIN_HPP_

#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "robotype.h"
#include "robolink.hpp"
#include "robomath.hpp"

namespace robospace {

    /**
     * @brief Default algorithm implementations (declared only)
     *
     * The default forward kinematics / geometric Jacobian / damped least-squares IK are free
     * function templates so that they can be replaced or extended independently of the model.
     * They are declared here (so that the forwarding bodies of RoboChain can reference them)
     * and defined in robokinematic.hpp, together with their internal helpers.
     */
    namespace kinematic_impl {
        /**
         * @brief Homogeneous transform T(j_start, j_end) from the modified DH parameters
         */
        template<typename ChainT, typename VecT>
        auto tr(const ChainT &chain, const VecT &q, int j_start, int j_end) -> MatX<4, 4, typename ChainT::Scalar>;

        /**
         * @brief Geometric Jacobian in the world frame, [Jv ; Jw]
         */
        template<typename ChainT, typename VecT>
        auto jacob(const ChainT &chain, const VecT &q)
                -> MatX<ChainT::task_dim, ChainT::link_num, typename ChainT::Scalar>;

        /**
         * @brief Damped least-squares inverse kinematics with backtracking line search
         *
         * @note the chain is taken by non-const reference because the iteration caches the end
         *       effector transform through the non-const jacob(q, settr = true).
         */
        template<typename ChainT, typename VecT, typename PoseT>
        VecT ik(ChainT &chain,
                const PoseT &pt,
                const VecT &q0,
                typename ChainT::Scalar tol,
                int max_iter,
                const std::string &order);
    } // namespace kinematic_impl

    /**
     * @brief Serial (open chain) robot kinematics
     *
     * fk() always reports the full 6-D pose, while jacob() / ik() operate on the task
     * space selected by TASK_DIM, so the same class covers full pose robots (6) and
     * position controlled robots (3) without changing the modelling code.
     *
     * @tparam TASK_DIM task space dimension: 3 = position task [x, y, z],
     *                  6 = pose task [x, y, z, rx, ry, rz]
     * @tparam LINK_NUM number of joints/links; a redundant robot has TASK_DIM < LINK_NUM
     * @tparam FP floating point type
     * @tparam UNIT angular unit of the joint values, DEG by default
     */
    template<int TASK_DIM, int LINK_NUM, typename FP = double, AngleUnit UNIT = AngleUnit::DEG>
    class RoboChain {
        static_assert(LINK_NUM > 0, "LINK_NUM must be greater than 0");
        static_assert(TASK_DIM == 3 || TASK_DIM == 6,
                      "TASK_DIM must be 3 (position task [x, y, z]) or 6 (pose task [x, y, z, rx, ry, rz])");

    public:
        // Topology tag. This class models an OPEN (serial) chain only; closed / parallel
        // mechanisms are a separate model family with a different API (see the notes at
        // the end of this header), so the two never share ambiguous semantics.
        static constexpr ChainTopo topology = ChainTopo::SERIAL;

        // compile-time model traits, also used by the algorithm layer (kinematic_impl)
        static constexpr int task_dim = TASK_DIM;
        static constexpr int link_num = LINK_NUM;
        static constexpr AngleUnit unit = UNIT;
        using Scalar = FP;
        using JointVector = VecX<LINK_NUM, FP>;
        using Pose = VecX<TASK_DIM, FP>;

        // trust region cap per IK iteration: 0.5 rad for revolute, 50 mm for prismatic joints
        static constexpr FP kMaxRotationStep = FP(0.5);
        static constexpr FP kMaxTranslationStep = FP(50);

    public:
        RoboChain() = default;
        virtual ~RoboChain() = default;

        /**
         * @brief Construct a kinematics chain
         *
         * @param name robot name
         * @param links link list, its size must equal LINK_NUM
         * @throw std::invalid_argument if the link count does not match
         */
        RoboChain(const std::string &name, const std::vector<RoboLink<FP, UNIT>> &links) { create(name, links); }

        /**
         * @brief Construct / reset the kinematics chain
         *
         * @param name robot name
         * @param links link list, its size must equal LINK_NUM
         * @throw std::invalid_argument if the link count does not match
         */
        void create(const std::string &name, const std::vector<RoboLink<FP, UNIT>> &links)
        {
            if(links.size() != static_cast<size_t>(LINK_NUM)) {
                throw std::invalid_argument("links size must be equal to LINK_NUM");
            }
            name_ = name;
            links_ = links;
            T_ = MatX<4, 4, FP>::Identity();
        }

        /**
         * @brief Whether the link configuration has been set up
         */
        bool initialized() const { return links_.size() == static_cast<size_t>(LINK_NUM); }

        /* ------------------------------------------------------------------ algorithms
         * Interface only: the bodies below forward to the default implementations in
         * kinematic_impl (declared above) and manage the transform cache. Override them in a
         * derived class, or replace the kinematic_impl implementations, to swap the algorithm.
         */

        /**
         * @brief Homogeneous transform from joint space to task space
         *
         * Accumulates the link transforms from j_start to j_end (exclusive), i.e.
         * T = T(j_start, j_start+1) * ... * T(j_end-1, j_end).
         *
         * @param q joint vector, [q1, q2, ..., qn]
         * @param j_start first joint index, 0 by default
         * @param j_end last joint index (exclusive), LINK_NUM by default
         * @return MatX<4, 4, FP> homogeneous transform matrix
         * @note this is the low level transform helper: the joint values are used as
         *       given and joint limits are NOT validated here (fk / jacob / ik do
         *       validate them), so out of range values silently produce a transform.
         * @throw std::logic_error if the links are not initialised
         * @throw std::invalid_argument if the index range is invalid
         */
        virtual MatX<4, 4, FP> tr(const VecX<LINK_NUM, FP> &q,
                                  const int j_start = 0,
                                  const int j_end = LINK_NUM) const
        {
            return kinematic_impl::tr(*this, q, j_start, j_end);
        }

        /**
         * @brief Forward kinematics: end effector pose from joint values
         *
         * @param q joint vector, [q1, q2, ..., qn]
         * @param settr cache the transform of this configuration into tr(), false by default
         * @param order euler angle order, "ZYX" by default
         * @return PoseVec<FP> end effector pose, [x, y, z, rx, ry, rz], angular unit UNIT
         * @throw std::logic_error if the links are not initialised
         * @throw std::invalid_argument if a joint value is out of range or the euler order is invalid
         * @note the transform is taken through the virtual tr(), so a derived class that replaces
         *       the transform (or tr itself) also replaces the transform used here.
         */
        virtual PoseVec<FP> fk(const VecX<LINK_NUM, FP> &q, const bool settr = false, const std::string &order = "ZYX")
        {
            check_joints(q);
            const MatX<4, 4, FP> T = tr(q, 0, LINK_NUM);
            if(settr) {
                T_ = T;
            }
            return tform2trvec<FP, UNIT>(T, order);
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
         * @param q joint vector, [q1, q2, ..., qn]
         * @param settr cache the transform of this configuration into tr(), false by default
         * @return MatX<TASK_DIM, LINK_NUM, FP> Jacobian matrix (linear rows only for TASK_DIM == 3)
         * @note the Jacobian itself is produced by the analytic MDH algorithm (it is NOT routed
         *       through the virtual tr()), so a derived class that replaces the kinematic model
         *       must override jacob() as well when it overrides tr(). The cached transform,
         *       however, always comes from the virtual tr() so fk() and jacob() agree.
         * @throw std::logic_error if the links are not initialised
         * @throw std::invalid_argument if a joint value is out of range
         */
        virtual MatX<TASK_DIM, LINK_NUM, FP> jacob(const VecX<LINK_NUM, FP> &q, const bool settr = false)
        {
            check_joints(q);

            const MatX<TASK_DIM, LINK_NUM, FP> J = kinematic_impl::jacob(*this, q);
            if(settr) {
                // go through the virtual tr() so that the cache matches what fk() would
                // store: a derived class that replaces tr() must not end up with two
                // different cached transforms depending on which entry point was used
                T_ = tr(q, 0, LINK_NUM);
            }
            return J;
        }

        /**
         * @brief Pseudo-inverse of the Jacobian matrix
         *
         * @param q joint vector, [q1, q2, ..., qn]
         * @param eps relative tolerance factor of the pseudo-inverse, machine epsilon by default
         * @param settr cache the transform of this configuration into tr(), false by default
         * @return MatX<LINK_NUM, TASK_DIM, FP> pseudo-inverse Jacobian
         */
        virtual MatX<LINK_NUM, TASK_DIM, FP> pinvjacob(const VecX<LINK_NUM, FP> &q,
                                                      const FP eps = std::numeric_limits<FP>::epsilon(),
                                                      const bool settr = false)
        {
            return pinv<FP>(jacob(q, settr), eps);
        }

        /**
         * @brief Inverse kinematics: damped least squares with backtracking line search
         *
         * Solves for joint values that drive the end effector pose towards the target. Each iteration:
         *  1. the task error is [position error (mm); orientation rotation vector error (rad)] for
         *        TASK_DIM == 6, or the position error alone for TASK_DIM == 3; the orientation part is
         *        the log map (axis-angle) of R_target * R_cur^T, which avoids
         *  2. the linear rows of J scale as mm/rad while the angular rows are dimensionless, a gap of
         *        up to several hundred. Both the angular rows and the angular error are scaled by a
         *        characteristic length (distance from base to end effector) so that the least squares
         *  3. steps follow the damped least-squares direction (J^T J + lambda*max(diag(J^T J))I)^-1 J^T e,
         *        the damping keeping the direction bounded and joint speeds finite near singularities;
         *  4. the step length is set by a backtracking line search: only steps that reduce the error
         *        are accepted, otherwise the length is halved; if even a tiny step fails the damping is
         *        increased and the direction recomputed, and a repeated failure is reported as a local
         *
         * @param pt target in task space: [x, y, z] for TASK_DIM == 3, or
         *           [x, y, z, rx, ry, rz] for TASK_DIM == 6 (angular unit UNIT)
         * @param q0 initial guess
         * @param tol convergence tolerance on the 2-norm of the task error vector, 1e-6 by default
         * @param max_iter maximum number of iterations, 1000 by default
         * @param order euler angle order of the target pose, "ZYX" by default
         * @return VecX<LINK_NUM, FP> joint solution, angular unit UNIT
         * @throw std::logic_error if the links are not initialised
         * @throw std::invalid_argument if an argument is invalid or the initial guess is out of range
         * @throw std::runtime_error if the iteration does not converge
         */
        virtual VecX<LINK_NUM, FP> ik(const VecX<TASK_DIM, FP> &pt,
                                      const JointVec<LINK_NUM, FP> &q0,
                                      const FP tol = FP(1e-6),
                                      const int max_iter = 1000,
                                      const std::string &order = "ZYX")
        {
            return kinematic_impl::ik(*this, pt, q0, tol, max_iter, order);
        }

        /**
         * @brief Inverse kinematics starting from the current joint state
         *
         * @param pt target in task space: [x, y, z] for TASK_DIM == 3, or
         *           [x, y, z, rx, ry, rz] for TASK_DIM == 6 (angular unit UNIT)
         * @param tol convergence tolerance, 1e-6 by default
         * @param max_iter maximum number of iterations, 1000 by default
         * @param setj write the solution back into the joint state, false by default
         * @param order euler angle order of the target pose, "ZYX" by default
         * @return VecX<LINK_NUM, FP> joint solution, angular unit UNIT
         */
        virtual VecX<LINK_NUM, FP> ik(const VecX<TASK_DIM, FP> &pt,
                                      const FP tol = FP(1e-6),
                                      const int max_iter = 1000,
                                      const bool setj = false,
                                      const std::string &order = "ZYX")
        {
            const VecX<LINK_NUM, FP> q0 = joints();
            const VecX<LINK_NUM, FP> q = ik(pt, q0, tol, max_iter, order);
            if(setj) {
                joints(q);
            }
            return q;
        }

        /* ------------------------------------------------------------------ model state */

        /**
         * @brief Set the joint state
         *
         * @param q joint vector, [q1, q2, ..., qn], angular unit UNIT
         * @throw std::logic_error if the links are not initialised
         * @throw std::invalid_argument if a joint value is out of range
         */
        void joints(const VecX<LINK_NUM, FP> &q)
        {
            check_joints(q);
            for(int i = 0; i < LINK_NUM; i++) {
                links_[i].q(q(i), UNIT);
            }
        }

        /**
         * @brief Read the joint state
         *
         * @return JointVec<LINK_NUM, FP> joint vector, [q1, q2, ..., qn], angular unit UNIT
         * @throw std::logic_error if the links are not initialised
         */
        JointVec<LINK_NUM, FP> joints() const
        {
            check_init();
            JointVec<LINK_NUM, FP> q;
            for(int i = 0; i < LINK_NUM; i++) {
                q(i) = links_[i].q(UNIT);
            }
            return q;
        }

        /**
         * @brief Set the joint zero offsets
         *
         * @param offset offset vector, [o1, ..., on]; unit UNIT for revolute joints, mm for prismatic ones
         * @throw std::logic_error if the links are not initialised
         */
        void offsets(const VecX<LINK_NUM, FP> &offset)
        {
            check_init();
            for(int i = 0; i < LINK_NUM; i++) {
                links_[i].offset(offset(i), UNIT);
            }
        }

        /**
         * @brief Read the joint zero offsets
         *
         * @return VecX<LINK_NUM, FP> offset vector; unit UNIT for revolute joints, mm for prismatic ones
         * @throw std::logic_error if the links are not initialised
         */
        VecX<LINK_NUM, FP> offsets() const
        {
            check_init();
            VecX<LINK_NUM, FP> offset;
            for(int i = 0; i < LINK_NUM; i++) {
                offset(i) = links_[i].offset(UNIT);
            }
            return offset;
        }

        /**
         * @brief Robot name
         */
        const std::string &name() const { return name_; }

        /**
         * @brief Link list
         */
        const std::vector<RoboLink<FP, UNIT>> &links() const { return links_; }

        /**
         * @brief Homogeneous transform most recently cached through settr
         */
        const MatX<4, 4, FP> &tr() const { return T_; }

        /* ------------------------------------------------------------------ advanced interface
         * Model primitives exposed for the algorithm layer (robokinematic.hpp) and for
         * externally supplied algorithms. They are low level: no validation beyond the
         * documented exceptions is performed.
         */

        /**
         * @brief DH joint variable and offset of link i (internal units: rad / mm)
         *
         * revolute joint:  theta = q + theta_const + offset, d = d_const
         * prismatic joint: theta = theta_const, d = q + d_const + offset
         */
        void dh_terms(const int i, const FP qi, FP &theta, FP &d) const
        {
            const RoboLink<FP, UNIT> &link = links_[i];
            if(link.jtype() == JointType::REVOLUTE) {
                const FP qr = (UNIT == AngleUnit::DEG) ? deg2rad<FP>(qi) : qi;
                theta = qr + link.theta(AngleUnit::RAD) + link.offset(AngleUnit::RAD);
                d = link.d();
            } else {
                theta = link.theta(AngleUnit::RAD);
                d = qi + link.d() + link.offset();
            }
        }

        /**
         * @brief Single link modified DH transform Rx(alpha) * Dx(a) * Rz(theta) * Dz(d)
         */
        MatX<4, 4, FP> dh_matrix(const RoboLink<FP, UNIT> &link, const FP theta, const FP d) const
        {
            const FP alpha = link.alpha(AngleUnit::RAD);
            const FP a = link.a();
            const FP st = std::sin(theta), ct = std::cos(theta);
            const FP sa = std::sin(alpha), ca = std::cos(alpha);

            MatX<4, 4, FP> Ti;
            Ti << ct, -st, 0, a, //
                    st * ca, ct * ca, -sa, -sa * d, //
                    st * sa, ct * sa, ca, ca * d, //
                    0, 0, 0, 1;
            return Ti;
        }

        /**
         * @brief Validate that the links have been configured
         * @throw std::logic_error if they have not
         */
        void check_init() const
        {
            if(!initialized()) {
                throw std::logic_error("RoboChain: links are not initialized");
            }
        }

        /**
         * @brief Validate that the joint values are inside their limits
         * @throw std::logic_error if the links are not initialised
         * @throw std::invalid_argument if a value is out of range (message includes the joint index)
         */
        void check_joints(const VecX<LINK_NUM, FP> &q) const
        {
            check_init();
            for(int i = 0; i < LINK_NUM; i++) {
                const VecX<2, FP> lim = links_[i].qlim(UNIT);
                if(!in_range<FP>(q(i), lim)) {
                    throw std::invalid_argument("q(" + std::to_string(i) + ") is out of range [" +
                                                std::to_string(lim(0)) + ", " + std::to_string(lim(1)) +
                                                "], got " + std::to_string(q(i)));
                }
            }
        }

    private:
        std::string name_;
        std::vector<RoboLink<FP, UNIT>> links_;
        MatX<4, 4, FP> T_{ MatX<4, 4, FP>::Identity() };
    };

    /**
     * @brief Reserved model-layer extension point
     *
     * RoboSpace is the model layer placeholder: it derives from RoboChain and adds nothing yet.
     * It exists so that robot models can be given a dedicated entry point that follows the
     * ChainTopo tag without changing RoboChain itself.
     */
    template<int TASK_DIM, int LINK_NUM, typename FP = double, AngleUnit UNIT = AngleUnit::DEG>
    class RoboSpace : public RoboChain<TASK_DIM, LINK_NUM, FP, UNIT> {
    public:
        RoboSpace() = default;
        ~RoboSpace() = default;
    };

    /*
     * ----------------------------------------------------------------------------
     * Reserved: closed / parallel chain support
     * ----------------------------------------------------------------------------
     * Closed mechanisms are NOT implemented yet. Their API will be a separate class
     * family, so that adding it can never change the meaning of anything above:
     *
     *   template<int TASK_DIM, int NUM_BRANCH, int MAX_JOINT_PER_BRANCH,
     *            typename FP = double, AngleUnit UNIT = AngleUnit::DEG>
     *   class RoboClosedChain;
     *
     * The intended differences with respect to RoboChain are:
     *   - the model holds several serial branches instead of a single link list, so a
     *     joint is addressed by (branch index, joint index) rather than by a flat index;
     *   - joints are split into actuated and passive ones (see ChainTopo and the
     *     planned JointRole tag), because the passive joints are determined by the
     *     loop closure constraint rather than commanded directly;
     *   - fk() becomes an implicit problem: the passive joints are solved so that all
     *     branches agree on the platform pose, reusing the damped least squares solver
     *     and the branch Jacobians implemented in robokinematic.hpp;
     *   - ik() solves for the actuated joints only, using the platform Jacobian obtained
     *     from the branch Jacobians through the implicit function theorem;
     *   - topology() reports ChainTopo::CLOSED.
     *
     * Generic user code should therefore switch on `Model::topology` (or use the
     * concrete class it needs) instead of assuming a flat joint indexing scheme.
     * ----------------------------------------------------------------------------
     */

} // namespace robospace

#endif
