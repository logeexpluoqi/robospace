/**
 * Author: luoqi
 * Created Date: 2025-11-27 00:39:17
 * Last Modified: 2025-12-05 00:21:12
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2025 <*****>
 * Description:
 */

#ifndef _ROBOLINK_HPP_
#define _ROBOLINK_HPP_

#include <string>
#include "robotype.h"

namespace robospace {

    enum class JointType {
        REVOLUTE,
        PRISMATIC
    };

    template <typename FP = double>
    class RoboLink {
    public:
        RoboLink() = default;
        ~RoboLink() = default;

        RoboLink(std::string name,
            FP theta, FP d, FP a, FP alpha,
            FP offset,
            Vector<FP, 2> qlim,
            JointType type) :
            name_(name), theta_(theta), d_(d), a_(a), alpha_(alpha), offset_(offset), jtype_(type), qlim_(qlim)
        {
        }

        void create(const char *name, FP theta, FP d, FP a, FP alpha, FP offset, Vector<FP, 2> qlim, JointType type)
        {
            name_ = name;
            theta_ = theta;
            d_ = d;
            a_ = a;
            alpha_ = alpha;
            offset_ = offset;
            qlim_ = qlim;
            jtype_ = type;
        }

    private:
        std::string name_{ "" }; // link name
        FP theta_;            // joint angle
        FP d_;                // link offset (for revolute joint)
        FP a_;                // link length
        FP alpha_;            // link twist
        FP offset_;           // joint offset
        Vector<FP, 2> qlim_;  // joint limit
        JointType jtype_;       // link type

    public:
        std::string name() const { return name_; }
        FP theta() const { return theta_; }
        FP d() const { return d_; }
        FP a() const { return a_; }
        FP alpha() const { return alpha_; }
        FP offset() const { return offset_; }
        Vector<FP, 2> qlim() const { return qlim_; }
        JointType jtype() const { return jtype_; }
    };

} // namespace robospace

#endif
