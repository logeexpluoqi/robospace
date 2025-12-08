/**
 * Author: luoqi
 * Created Date: 2025-11-27 00:39:34
 * Last Modified: 2025-12-09 00:40:13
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
        }

        void create(const char *name, const std::vector<RoboLink<FP>> &links)
        {
            name_ = name;
            if(links.size() != LINK_NUM) {
                throw std::invalid_argument("links size must be equal to LINK_NUM");
            }
        }

        virtual CPt<FP> fk(const VecX<LINK_NUM, FP> &q)
        {
            MatX<4, 4, FP> T = MatX<4, 4, FP>::Identity();
            MatX<4, 4, FP> Ti_i1;
            for(auto &link : links_) {
                auto alpha_i1 = deg2rad(link.alpha_i1());
                auto a_i1 = link.a_i1();
                auto d = link.d();
                auto theta = deg2rad(link.theta());

                Ti_i1 <<
                    cos(theta), -sin(theta), 0, a_i1,
                    sin(theta) *cos(alpha_i1), cos(theta) *cos(alpha_i1), -sin(alpha_i1), -sin(alpha_i1) * d,
                    sin(theta) *sin(alpha_i1), cos(theta) *sin(alpha_i1), cos(alpha_i1), cos(alpha_i1) *d,
                    0, 0, 0, 1;
                T = T * Ti_i1;
            }
            T_ = T;
            CPt<FP> pt;
            return pt;
        }

        virtual VecX<LINK_NUM, FP> ik(const CPt<FP> &pt)
        {
            VecX<LINK_NUM, FP> q;
            return q;
        }


    private:
        std::string name_;
        std::vector<RoboLink<FP>> links_;
        MatX<4, 4, FP> T_ = MatX<4, 4, FP>::Identity();

    public:
        const std::string &name() const { return name_; }
        const std::vector<RoboLink<FP>> &links() const { return links_; }

    };


} // namespace robospace

#endif
