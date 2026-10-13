/**
 * Author: luoqi
 * Created Date: 2025-11-27 00:39:34
 * Last Modified: 2026-10-13 21:35:41
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2025 <*****>
 * Description: robospace CORE header: robot model and kinematics.
 *
 *              This header defines the robot model AND its default kinematic algorithms, so a
 *              translation unit that includes only this header can build a robot and call
 *              tr / fk / jacob / pinvjacob / ik directly on the object:
 *                - model      : the modified DH links and joints (RoboLink: DH constants, joint
 *                               limits, joint state), the chain topology, the transform cache
 *                               and the joint state accessors;
 *                - algorithms : the default forward kinematics, geometric Jacobian and damped
 *                               least-squares inverse kinematics, implemented as free function
 *                               templates in `robospace::detail` (declared before the class and
 *                               defined at the end of this header).
 *
 *              Public / internal split:
 *                - every interface a user calls lives in the FIRST-LEVEL `robospace` namespace
 *                  (RoboLink, RoboChain, RoboSpace, form_sdh, the math / tensor helpers);
 *                - `robospace::detail` holds the algorithm internals ONLY. It is a private
 *                  implementation layer whose signatures may change without notice, so user
 *                  code must not depend on it; algorithm replacement is a public operation and
 *                  goes through the virtual members below.
 *
 *              Unit conventions (shared with the algorithm layer):
 *                - the angular unit of the joint values q follows the UNIT template argument (DEG by default);
 *                - lengths are always in mm;
 *                - Jacobian columns are per radian for revolute joints and per mm for prismatic ones,
 *                  i.e. J maps q_dot (rad or mm) to [linear velocity (mm/s); angular velocity (rad/s)];
 *                - the pose vector is [x, y, z, rx, ry, rz] with the same angular unit UNIT.
 *
 *              Algorithm substitution:
 *                - tr / fk / jacob / pinvjacob / ik are virtual, so a derived class that overrides
 *                  them replaces the algorithm without touching this header;
 *                - the inline bodies only implement the interface and the cache policy and forward
 *                  to the `detail` function templates defined at the end of this header; the
 *                  `detail` templates are instantiated at the call site, so a translation unit
 *                  that includes this header has every definition it needs.
 */

#ifndef _ROBOCHAIN_HPP_
#define _ROBOCHAIN_HPP_

#include <algorithm>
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
     * @brief Internal algorithm implementations (declarations only)
     *
     * `detail` is the private implementation layer of this header: the default forward kinematics
     * / geometric Jacobian / damped least-squares IK are free function templates kept out of the
     * public API. They are declared here (so the forwarding bodies of RoboChain can reference them)
     * and defined at the end of this header, together with their internal helpers.
     *
     * Do NOT call these functions from user code; use the RoboChain members instead. Their
     * signatures are an implementation detail and may change without notice.
     */
    namespace detail {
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
    } // namespace detail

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

        // compile-time model traits, also used by the internal algorithm layer (`detail`)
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
         * Interface only: the bodies below forward to the default implementations in `detail`
         * (declared above, defined at the end of this header) and manage the transform cache.
         * Override them in a derived class to swap the algorithm.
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
            return detail::tr(*this, q, j_start, j_end);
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

            const MatX<TASK_DIM, LINK_NUM, FP> J = detail::jacob(*this, q);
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
            return detail::ik(*this, pt, q0, tol, max_iter, order);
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
         * Model primitives exposed for the internal algorithm layer (`detail`) and for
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

    /* ==================================================================== algorithms
     * Definitions of the default kinematic algorithms declared above. They live in the internal
     * `detail` namespace: user code calls the RoboChain members (tr / fk / jacob / pinvjacob /
     * ik) instead of these free functions, and replaces an algorithm by overriding those members
     * in a derived class. The model is reached only through its public accessors
     * (links(), dh_terms(), dh_matrix(), check_init(), check_joints()), so the algorithms stay
     * decoupled from the model.
     */
    namespace detail {

        /**
         * @brief Task space error from the end effector transform
         *
         * TASK_DIM == 6: [position (mm); rotation vector (rad)]; TASK_DIM == 3: position only.
         *
         * The orientation error is the log map (axis-angle) of R_target * R_cur^T: its direction
         * is the equivalent rotation axis in the world frame and its norm the equivalent angle,
         * which is the most convenient form for the least-squares step of ik().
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
         *              the non-const jacob(q, settr = true), as the member ik() does)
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

    } // namespace detail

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
     *     and the branch Jacobians implemented in this header;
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
