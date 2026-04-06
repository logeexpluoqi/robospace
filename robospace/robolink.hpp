/**
 * Author: luoqi
 * Created Date: 2025-11-27 00:39:17
 * Last Modified: 2026-04-06 21:53:12
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2025 <*****>
 * Description:
 */

#ifndef _ROBOLINK_HPP_
#define _ROBOLINK_HPP_

#include <string>
#include "robotype.h"
#include "robomath.hpp"

namespace robospace {

    enum class JointType {
        REVOLUTE,  // revolute joint
        PRISMATIC, // prismatic joint, offset along d axis
    };

    /**
     * @brief RoboLink class
     *
     * @tparam FP floating point type
     */
    template<typename FP = double, AngleUnit UNIT = AngleUnit::DEG>
    class RoboLink {
    public:
        RoboLink() = default;
        virtual ~RoboLink() = default;

        /**
         * @brief Construct a new Robo Link object
         *
         * @param name link name
         * @param alpha the angle of rotation from zi axis to zi+1 axis around the xi axis, unit: UNIT
         * @param a the distance along the xi axis, moving from zi axis to zi+1 axis, unit: mm
         * @param d the distance along the zi axis, moving from xi-1 axis to xi axis, unit: mm
         * @param theta rotate the angle from xi-1 axis to xi axis around the zi axis, unit: UNIT
         * @param offset joint offset, unit: UNIT(for revolute joint), mm(for prismatic joint)
         * @param qlim joint limit, unit: UNIT(for revolute joint), mm(for prismatic joint)
         * @param type link type
         */
        RoboLink(std::string name, FP alpha, FP a, FP d, FP theta, FP offset, VecX<2, FP> qlim, JointType type) :
            name_(name), d_(d), a_(a), jtype_(type)
        {
            theta_ = (UNIT == AngleUnit::DEG) ? deg2rad(theta) : theta;
            alpha_ = (UNIT == AngleUnit::DEG) ? deg2rad(alpha) : alpha;
            if(type == JointType::REVOLUTE) {
                offset_ = (UNIT == AngleUnit::DEG) ? deg2rad(offset) : offset;
                qlim_ = (UNIT == AngleUnit::DEG) ? VecX<2, FP>(deg2rad(qlim)) : qlim;
            } else {
                offset_ = offset;
                qlim_ = qlim;
            }
        }

        void create(const char *name, FP alpha, FP a, FP d, FP theta, FP offset, VecX<2, FP> qlim, JointType type)
        {
            name_ = name;
            theta_ = (UNIT == AngleUnit::DEG) ? deg2rad(theta) : theta;
            d_ = d;
            a_ = a;
            alpha_ = (UNIT == AngleUnit::DEG) ? deg2rad(alpha) : alpha;
            if(type == JointType::REVOLUTE) {
                offset_ = (UNIT == AngleUnit::DEG) ? deg2rad(offset) : offset;
                qlim_ = (UNIT == AngleUnit::DEG) ? VecX<2, FP>(deg2rad(qlim)) : qlim;
            } else {
                offset_ = offset;
                qlim_ = qlim;
            }
            jtype_ = type;
        }

    private:
        std::string name_{ "" }; // link name
        FP alpha_;               // link twist of previous link, unit: rad
        FP a_;                   // link length of previous link, unit: mm
        FP d_;                   // joint offset (for revolute joint), unit: mm
        FP theta_;               // joint angle, unit: rad
        FP offset_;              // joint offset, unit: rad(for revolute joint), mm(for prismatic joint)
        VecX<2, FP> qlim_;       // joint limit, unit: rad(for revolute joint), mm(for prismatic joint)
        JointType jtype_;        // link type

    public:
        std::string name() const { return name_; }

        FP theta(AngleUnit unit = UNIT) const { return (unit == AngleUnit::DEG) ? rad2deg<FP>(theta_) : theta_; }
        void theta(FP theta, AngleUnit unit = UNIT) { theta_ = (unit == AngleUnit::DEG) ? deg2rad<FP>(theta) : theta; }

        FP d() const { return d_; }
        void d(FP d) { d_ = d; }

        FP a() const { return a_; }
        void a(FP a) { a_ = a; }

        FP alpha(AngleUnit unit = UNIT) const { return (unit == AngleUnit::DEG) ? rad2deg<FP>(alpha_) : alpha_; }
        void alpha(FP alpha, AngleUnit unit = UNIT) { alpha_ = (unit == AngleUnit::DEG) ? deg2rad<FP>(alpha) : alpha; }

        FP offset(AngleUnit unit = UNIT) const
        {
            return (jtype_ == JointType::REVOLUTE) ? (unit == AngleUnit::DEG) ? rad2deg<FP>(offset_) : offset_
                                                   : offset_;
        }
        void offset(FP offset, AngleUnit unit = UNIT)
        {
            offset_ =
                    (jtype_ == JointType::REVOLUTE) ? (unit == AngleUnit::DEG) ? deg2rad<FP>(offset) : offset : offset;
        }

        VecX<2, FP> qlim(AngleUnit unit = UNIT) const
        {
            return (jtype_ == JointType::REVOLUTE)
                           ? (unit == AngleUnit::DEG) ? VecX<2, FP>(rad2deg<2, FP>(qlim_)) : qlim_
                           : qlim_;
        }
        void qlim(VecX<2, FP> qlim, AngleUnit unit = UNIT)
        {
            qlim_ = (jtype_ == JointType::REVOLUTE)
                            ? (unit == AngleUnit::DEG) ? VecX<2, FP>(deg2rad<2, FP>(qlim)) : qlim
                            : qlim;
        }

        JointType jtype() const { return jtype_; }
        void jtype(JointType type) { jtype_ = type; }
    };

} // namespace robospace

#endif
