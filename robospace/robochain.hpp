/**
 * Author: luoqi
 * Created Date: 2025-11-27 00:39:34
 * Last Modified: 2025-12-11 17:09:29
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2025 <*****>
 * Description:
 */

#ifndef _ROBOCHAIN_HPP_
#define _ROBOCHAIN_HPP_

#include <vector>
#include "robotype.h"
#include "robolink.hpp"
#include "robomath.hpp"

namespace robospace {
    /**
     * @brief RoboChain class
     *
     * @tparam LINK_NUM link number of links in the chain
     * @tparam FP floating point type
     */
    template <int LINK_NUM, typename FP = double>
    class RoboChain {
    public:
        RoboChain() = default;
        ~RoboChain() = default;

        RoboChain(const char *name, const std::vector<RoboLink<FP>> &links) : name_(name)
        {
            if(LINK_NUM <= 0) {
                throw std::invalid_argument("LINK_NUM must be greater than 0");
            }
            if(links.size() != LINK_NUM) {
                throw std::invalid_argument("links size must be equal to LINK_NUM");
            }
            links_ = links;
        }

        void create(const char *name, const std::vector<RoboLink<FP>> &links)
        {
            name_ = name;
            if(links.size() != LINK_NUM) {
                throw std::invalid_argument("links size must be equal to LINK_NUM");
            }
        }

        /**
         * Forward kinematics
         * @param q joint angle vector, [q1, q2, ..., qn]
         * @return CPt<FP> end effector position, [x, y, z, rx, ry, rz]
         * @note The end effector position is in the world frame
         */
        virtual CPt<FP> fk(const VecX<LINK_NUM, FP> &q)
        {
            for(int i = 0; i < LINK_NUM; i++) {
                if(links_[i].jtype() == JointType::REVOLUTE) {
                    links_[i].theta(q(i));
                } else {
                    links_[i].d(q(i));
                }
            }
            MatX<4, 4, FP> T = MatX<4, 4, FP>::Identity();
            MatX<4, 4, FP> Ti_i1;
            for(auto &link : links_) {
                FP alpha = deg2rad(link.alpha()), a = link.a(), d = link.d(), theta = deg2rad(link.theta());

                if(link.jtype() == JointType::REVOLUTE) {
                    theta = deg2rad(link.theta() + link.offset());
                } else {
                    d = link.d() + link.offset();
                }

                Ti_i1 <<
                    cos(theta), -sin(theta), 0, a,
                    sin(theta) *cos(alpha), cos(theta) *cos(alpha), -sin(alpha), -sin(alpha) * d,
                    sin(theta) *sin(alpha), cos(theta) *sin(alpha), cos(alpha), cos(alpha) *d,
                    0, 0, 0, 1;
                T = T * Ti_i1;
            }
            T_ = T;
            return t2p(T, "XYZ");
        }

        virtual VecX<LINK_NUM, FP> ik(const CPt<FP> &pt)
        {
            VecX<LINK_NUM, FP> q;
            return q;
        }

        virtual VecX<3, FP> jacobian(const VecX<LINK_NUM, FP> &q)
        {
            VecX<3, FP> jaco;

            return jaco;
        }

        JPt<LINK_NUM, FP> joints() const
        {
            JPt<LINK_NUM, FP> q;
            for(int i = 0; i < LINK_NUM; i++) {
                if(links_[i].jtype() == JointType::REVOLUTE) {
                    q(i) = links_[i].theta();
                } else {
                    q(i) = links_[i].d();
                }
            }
            return q;
        }

        VecX<LINK_NUM, FP> offsets() const
        {
            VecX<LINK_NUM, FP> offset;
            for(int i = 0; i < LINK_NUM; i++) {
                offset(i) = links_[i].offset();
            }
            return offset;
        }

    private:
        std::string name_;
        std::vector<RoboLink<FP>> links_;
        MatX<4, 4, FP> T_ = MatX<4, 4, FP>::Identity();

    public:
        const std::string &name() const { return name_; }
        const std::vector<RoboLink<FP>> &links() const { return links_; }
        const MatX<4, 4, FP> &tform() const { return T_; }
    };

} // namespace robospace

#endif
