/**
 * Author: luoqi
 * Created Date: 2025-11-27 00:39:34
 * Last Modified: 2025-12-05 00:38:45
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2025 <*****>
 * Description:
 */

#ifndef _ROBOCHAIN_HPP_
#define _ROBOCHAIN_HPP_

#include <vector>
#include "robotype.h"
#include "robolink.hpp"

namespace robospace {
    template <typename FP = double>
    class RoboChain {
    public:
        RoboChain() = default;
        ~RoboChain() = default;

        RoboChain(const char *name) : name_(name) {}

        void create(const char *name)
        {
            name_ = name;
        }

        void add_link(const RoboLink<FP> &link)
        {
            links_.push_back(link);
        }

        void add_links(const std::vector<RoboLink<FP>> &links)
        {
            links_ = links;
        }

        virtual CPt fk(const Vector<FP> &q)
        {
            
        }

        
    private:
        std::string name_;
        std::vector<RoboLink<FP>> links_;

    public:
        const std::string &name() const { return name_; }
        const std::vector<RoboLink<FP>> &links() const { return links_; }
    
    };


} // namespace robospace

#endif
