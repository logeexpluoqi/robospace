/**
 * Author: luoqi
 * Created Date: 2025-11-27 00:39:17
 * Last Modified: 2025-12-09 00:38:21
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

    /**
     * @brief RoboLink class
     *
     * @tparam FP floating point type
     */
    template <typename FP = double>
    class RoboLink {
    public:
        RoboLink() = default;
        ~RoboLink() = default;

        /**
         * @brief Construct a new Robo Link object
         * 
         * @param name link name
         * @param theta joint angle, unit: degree
         * @param d link offset, unit: mm
         * @param a_i1 link length, unit: mm
         * @param alpha_i1 link twist, unit: degree
         * @param offset joint offset, unit: degree(for revolute joint), mm(for prismatic joint)
         * @param qlim joint limit, unit: degree(for revolute joint), mm(for prismatic joint)
         * @param type link type
         */
        RoboLink(std::string name,
            FP theta, FP d, FP a_i1, FP alpha_i1,
            FP offset,
            VecX<2, FP> qlim,
            JointType type) :
            name_(name), theta_(theta), d_(d), a_i1_(a_i1), alpha_i1_(alpha_i1), offset_(offset), jtype_(type), qlim_(qlim)
        {
        }

        void create(const char *name, FP theta, FP d, FP a, FP alpha, FP offset, VecX<2, FP> qlim, JointType type)
        {
            name_ = name;
            theta_ = theta;
            d_ = d;
            a_i1_ = a;
            alpha_i1_ = alpha;
            offset_ = offset;
            qlim_ = qlim;
            jtype_ = type;
        }

    private:
        std::string name_{ "" };    // link name
        FP theta_;                  // joint angle
        FP d_;                      // link offset (for revolute joint)
        FP a_i1_;                   // link length
        FP alpha_i1_;               // link twist
        FP offset_;                 // joint offset
        VecX<2, FP> qlim_;        // joint limit
        JointType jtype_;           // link type

    public:
        std::string name() const { return name_; }
        FP theta() const { return theta_; }
        FP d() const { return d_; }
        FP a_i1() const { return a_i1_; }
        FP alpha_i1() const { return alpha_i1_; }
        FP offset() const { return offset_; }
        VecX<2, FP> qlim() const { return qlim_; }
        JointType jtype() const { return jtype_; }
    };

} // namespace robospace

#endif
