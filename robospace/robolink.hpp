/**
 * Author: luoqi
 * Created Date: 2025-11-27 00:39:17
 * Last Modified: 2026-09-24 00:00:00
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2025 <*****>
 * Description: RoboLink definition using Craig's modified DH convention,
 *              describing the homogeneous transform between adjacent joint
 *              frames {i-1} -> {i}:
 *                  T(i-1, i) = Rx(alpha) * Dx(a) * Rz(theta) * Dz(d)
 *
 *              alpha/a/d/theta are the DH parameters; the joint variable is
 *              theta for a revolute joint and d for a prismatic joint.
 *              The class stores DH constants and joint state separately:
 *              DH constants are read-only after construction, while the joint
 *              state is read/written through q()/q(v), so neither overwrites
 *              the other.
 */

#ifndef _ROBOLINK_HPP_
#define _ROBOLINK_HPP_

#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include "robotype.h"
#include "robomath.hpp"

namespace robospace {

    /**
     * @brief Joint type
     */
    enum class JointType {
        REVOLUTE,  // revolute joint, joint variable is theta (an angle)
        PRISMATIC, // prismatic joint, joint variable is d (a length)
    };

    /**
     * @brief Link class
     *
     * @tparam FP floating point type
     * @tparam UNIT unit of the angular arguments (alpha/theta/offset/qlim), DEG by default
     */
    template<typename FP = double, AngleUnit UNIT = AngleUnit::DEG>
    class RoboLink {
    public:
        RoboLink() = default;
        virtual ~RoboLink() = default;

        /**
         * @brief Construct a link
         *
         * @param name link name
         * @param alpha rotation from z(i-1) to z(i) about x(i-1), unit: UNIT
         * @param a translation from z(i-1) to z(i) along x(i-1), unit: mm
         * @param d translation from x(i-1) to x(i) along z(i), unit: mm
         *              for a prismatic joint this acts as a zero-position offset
         *              added to the joint variable
         * @param theta rotation from x(i-1) to x(i) about z(i), unit: UNIT
         *              for a revolute joint this acts as a zero-position offset
         *              added to the joint variable
         * @param offset joint zero offset, unit: UNIT (revolute) / mm (prismatic)
         * @param qlim joint limits, [min, max], unit: UNIT (revolute) / mm (prismatic)
         * @param type joint type
         * @throw std::invalid_argument if qlim lower bound exceeds the upper bound
         */
        RoboLink(std::string name, FP alpha, FP a, FP d, FP theta, FP offset, VecX<2, FP> qlim, JointType type)
        {
            create(name, alpha, a, d, theta, offset, qlim, type);
        }

        /**
         * @brief Construct / reset the link parameters
         *
         * @see RoboLink(std::string, FP, FP, FP, FP, FP, VecX<2, FP>, JointType)
         */
        void create(const std::string &name,
                    FP alpha,
                    FP a,
                    FP d,
                    FP theta,
                    FP offset,
                    const VecX<2, FP> &qlim,
                    JointType type)
        {
            if(qlim(0) > qlim(1)) {
                throw std::invalid_argument("qlim: lower bound must not be greater than upper bound");
            }

            name_ = name;
            jtype_ = type;
            a_ = a;
            alpha_ = (UNIT == AngleUnit::DEG) ? deg2rad<FP>(alpha) : alpha;
            theta_ = (UNIT == AngleUnit::DEG) ? deg2rad<FP>(theta) : theta;
            d_ = d;

            if(type == JointType::REVOLUTE) {
                offset_ = (UNIT == AngleUnit::DEG) ? deg2rad<FP>(offset) : offset;
                qlim_ = (UNIT == AngleUnit::DEG) ? deg2rad<2, FP>(qlim) : qlim;
            } else {
                offset_ = offset;
                qlim_ = qlim;
            }

            // initialise the joint state to the in-limit value nearest to 0
            q_ = clip(FP(0), qlim_);
        }

    private:
        std::string name_{ "" };                  // link name
        FP alpha_{ 0 };                           // DH alpha, constant, internal unit: rad
        FP a_{ 0 };                               // DH a, constant, unit: mm
        FP d_{ 0 };                               // DH d, constant, unit: mm
        FP theta_{ 0 };                           // DH theta, constant, internal unit: rad
        FP offset_{ 0 };                          // joint zero offset, rad (revolute) / mm (prismatic)
        VecX<2, FP> qlim_{ VecX<2, FP>::Zero() }; // joint limits, rad (revolute) / mm (prismatic)
        JointType jtype_{ JointType::REVOLUTE };
        FP q_{ 0 };                               // joint state, internal unit: rad (revolute) / mm (prismatic)

    public:
        /**
         * @brief Link name
         */
        const std::string &name() const { return name_; }

        /**
         * @brief DH alpha (twist about x(i-1))
         *
         * @param unit unit of the returned value, matches the UNIT template argument by default
         */
        FP alpha(AngleUnit unit = UNIT) const { return (unit == AngleUnit::DEG) ? rad2deg<FP>(alpha_) : alpha_; }

        /**
         * @brief DH a (common normal length, unit: mm)
         */
        FP a() const { return a_; }

        /**
         * @brief DH d (unit: mm), independent of the joint state
         */
        FP d() const { return d_; }

        /**
         * @brief DH theta (unit given by `unit`), independent of the joint state
         *
         * @note this is only the CONSTANT part of theta_i: for a revolute joint the joint
         *       variable is added to it when the transform is evaluated (see dh_terms), so a
         *       non-zero value (e.g. a table converted by form_sdh) is normal. Use q() to read
         *       the joint angle.
         */
        FP theta(AngleUnit unit = UNIT) const { return (unit == AngleUnit::DEG) ? rad2deg<FP>(theta_) : theta_; }

        /**
         * @brief Joint zero offset
         *
         * @param unit angular unit for a revolute joint; always mm for a prismatic joint
         */
        FP offset(AngleUnit unit = UNIT) const
        {
            return (jtype_ == JointType::REVOLUTE) ? ((unit == AngleUnit::DEG) ? rad2deg<FP>(offset_) : offset_)
                                                   : offset_;
        }

        /**
         * @brief Set the joint zero offset
         *
         * @param offset offset value, unit: `unit` for a revolute joint, mm for a prismatic joint
         * @param unit angular unit of a revolute joint
         */
        void offset(FP offset, AngleUnit unit = UNIT)
        {
            if(jtype_ == JointType::REVOLUTE) {
                offset_ = (unit == AngleUnit::DEG) ? deg2rad<FP>(offset) : offset;
            } else {
                offset_ = offset;
            }
        }

        /**
         * @brief Joint limits
         *
         * @param unit angular unit for a revolute joint; always mm for a prismatic joint
         */
        VecX<2, FP> qlim(AngleUnit unit = UNIT) const
        {
            return (jtype_ == JointType::REVOLUTE) ? ((unit == AngleUnit::DEG) ? rad2deg<2, FP>(qlim_) : qlim_)
                                                   : qlim_;
        }

        /**
         * @brief Set the joint limits
         *
         * @param qlim limits, [min, max]; unit: `unit` for a revolute joint, mm for a prismatic joint
         * @param unit angular unit of a revolute joint
         * @throw std::invalid_argument if the lower bound exceeds the upper bound
         */
        void qlim(const VecX<2, FP> &qlim, AngleUnit unit = UNIT)
        {
            VecX<2, FP> lim = (jtype_ == JointType::REVOLUTE) && (unit == AngleUnit::DEG) ? deg2rad<2, FP>(qlim) : qlim;
            if(lim(0) > lim(1)) {
                throw std::invalid_argument("qlim: lower bound must not be greater than upper bound");
            }
            qlim_ = lim;
            q_ = clip(q_, qlim_);
        }

        /**
         * @brief Joint state
         *
         * @param unit angular unit for a revolute joint; always mm for a prismatic joint
         */
        FP q(AngleUnit unit = UNIT) const { return (jtype_ == JointType::REVOLUTE) ? ((unit == AngleUnit::DEG) ? rad2deg<FP>(q_) : q_) : q_; }

        /**
         * @brief Set the joint state
         *
         * @param q joint value, unit: `unit` for a revolute joint, mm for a prismatic joint
         * @param unit angular unit of a revolute joint
         * @throw std::invalid_argument if the value is outside the joint limits
         */
        void q(FP q, AngleUnit unit = UNIT)
        {
            FP v = ((jtype_ == JointType::REVOLUTE) && (unit == AngleUnit::DEG)) ? deg2rad<FP>(q) : q;
            if(!in_range(v, qlim_)) {
                throw std::invalid_argument("joint value is out of qlim range");
            }
            q_ = v;
        }

        /**
         * @brief Joint type
         */
        JointType jtype() const { return jtype_; }

        /**
         * @brief Set the joint type
         */
        void jtype(JointType type) { jtype_ = type; }
    };

    /**
     * @brief Link of a chain described with the STANDARD (original) Denavit-Hartenberg
     *        convention, used as the input of form_sdh()
     *
     *        Standard DH places the transform from frame {i-1} to frame {i} in the order
     *            T(i-1, i) = Rz(theta_i) * Dz(d_i) * Dx(a_i) * Rx(alpha_i)
     *        i.e. the a_i / alpha_i of row i describe the common normal from z(i-1) to z(i)
     *        and belong to the SAME row as the joint variable (all four parameters sit in
     *        one table row, one row per joint).
     *
     *        Fields follow the semantics of RoboLink, so a table is written exactly as it
     *        is published:
     *          - theta is the CONSTANT part of theta_i (unit UNIT); for a revolute joint the
     *            joint variable q_i is added to it;
     *          - d is the CONSTANT part of d_i (unit mm); for a prismatic joint q_i is added
     *            to it;
     *          - a (unit mm) and alpha (unit UNIT) are the standard DH common-normal length
     *            and twist of the row.
     *
     * @tparam FP floating point type
     */
    template<typename FP = double>
    struct StandardDhLink {
        FP theta{ 0 }; // constant part of theta_i, unit given by the UNIT template argument
        FP d{ 0 };     // constant part of d_i, unit: mm
        FP a{ 0 };     // common normal length, unit: mm
        FP alpha{ 0 }; // twist, unit given by the UNIT template argument
    };

    /**
     * @brief Convert a STANDARD DH chain into this library's modified DH (Craig) chain
     *
     * Derivation (see doc/08-标准DH到改进DH的转换.md for the full proof). Both conventions
     * describe the same product of elementary transforms, only grouped differently. Since
     * the elementary transforms along one axis commute, Rx(alpha) * Dx(a) = Dx(a) * Rx(alpha),
     * and the standard DH product
     *
     *     T_sdh = Rz(th_1)Dz(d_1)X_1 * Rz(th_2)Dz(d_2)X_2 * ... * Rz(th_n)Dz(d_n)X_n,
     *     X_i = Dx(a_i)Rx(alpha_i) = Rx(alpha_i)Dx(a_i)
     *
     * can be regrouped into the modified DH form with X blocks carrying the PREVIOUS row's
     * (a, alpha):
     *
     *     T_sdh = [Rx(0)Dx(0)] * Rz(th_1)Dz(d_1) * [Rx(alpha_1)Dx(a_1)]Rz(th_2)Dz(d_2) * ...
     *                      ... * [X_{n-1}]Rz(th_n)Dz(d_n) * X_n
     *
     * Hence the mapping is a pure index shift of the (a, alpha) pair plus one FINAL
     * compensation; the joint variables keep their indices:
     *
     *     modified row i: alpha'_(i-1) = (i == 1) ? 0 : alpha_(i-1)
     *                     a'_(i-1)     = (i == 1) ? 0 : a_(i-1)
     *                     theta'_i     = theta_i
     *                     d'_i         = d_i
     *     base bias    B = Identity
     *     tool bias    E = Rx(alpha_n) * Dx(a_n) = Dx(a_n) * Rx(alpha_n)
     *
     * and the two models are related by
     *
     *     T_sdh(q) = (*base_bias) * chain.tr(q) * (*tool_bias)
     *
     * which is an exact identity (verified numerically to ~1e-13, i.e. machine precision).
     * Note that NO constant base bias can make T_sdh = B * T_mdh hold: post-multiplying by
     * E^{-1} cannot be moved to the left of the joint transforms, so the compensation is
     * necessarily on the TOOL side.
     *
     * @tparam FP floating point type, must match the RoboLink / RoboChain instantiation
     * @tparam UNIT angular unit of theta/alpha (and of qlim for revolute joints), DEG by default
     * @param sdh standard DH table, one entry per joint (row 1 first)
     * @param types joint types, one per row; the joint variable of row i is the variable of
     *              the returned modified DH link i
     * @param qlim joint limits, one per row; unit UNIT for a revolute joint, mm for a prismatic one
     * @param base_bias optional output, receives the base compensation (the identity for a plain
     *                  standard DH table; it is provided so that a caller can chain it with a
     *                  mount transform, see the relation above)
     * @param tool_bias optional output, receives E = Rx(alpha_n)Dx(a_n), the constant transform
     *                  that MUST be applied on the right of chain.tr(q) to reproduce the standard
     *                  DH tool frame. It equals the identity when the last row has a_n == 0 and
     *                  alpha_n == 0 (true for e.g. PUMA560, UR5)
     * @return std::vector<RoboLink<FP, UNIT>> modified DH links, named "L1" ... "Ln"
     * @throw std::invalid_argument if the table is empty or the three arrays have different sizes
     *                              (an invalid qlim makes the RoboLink constructor throw as well)
     */
    template<typename FP = double, AngleUnit UNIT = AngleUnit::DEG>
    std::vector<RoboLink<FP, UNIT>> form_sdh(const std::vector<StandardDhLink<FP>> &sdh,
                                                        const std::vector<JointType> &types,
                                                        const std::vector<VecX<2, FP>> &qlim,
                                                        MatX<4, 4, FP> *base_bias = nullptr,
                                                        MatX<4, 4, FP> *tool_bias = nullptr)
    {
        if(sdh.empty()) {
            throw std::invalid_argument("standard DH table must not be empty");
        }
        if(types.size() != sdh.size()) {
            throw std::invalid_argument("joint type count must match the standard DH table size");
        }
        if(qlim.size() != sdh.size()) {
            throw std::invalid_argument("joint limit count must match the standard DH table size");
        }

        std::vector<RoboLink<FP, UNIT>> links;
        links.reserve(sdh.size());
        for(std::size_t i = 0; i < sdh.size(); ++i) {
            // the (a, alpha) pair of row i-1 becomes the pair of modified link i;
            // the first row has no predecessor, so its pair is zero
            const FP alpha = (i == 0) ? FP(0) : sdh[i - 1].alpha;
            const FP a = (i == 0) ? FP(0) : sdh[i - 1].a;
            links.emplace_back("L" + std::to_string(i + 1), alpha, a, sdh[i].d, sdh[i].theta, FP(0), qlim[i],
                               types[i]);
        }

        if(base_bias != nullptr) {
            *base_bias = MatX<4, 4, FP>::Identity();
        }
        if(tool_bias != nullptr) {
            const FP alpha_n = (UNIT == AngleUnit::DEG) ? deg2rad<FP>(sdh.back().alpha) : sdh.back().alpha;
            const FP s = std::sin(alpha_n), c = std::cos(alpha_n);
            MatX<4, 4, FP> E = MatX<4, 4, FP>::Identity();
            E << FP(1), FP(0), FP(0), sdh.back().a, //
                    FP(0), c, -s, FP(0), //
                    FP(0), s, c, FP(0), //
                    FP(0), FP(0), FP(0), FP(1);
            *tool_bias = E;
        }
        return links;
    }

} // namespace robospace

#endif
