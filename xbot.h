/**
 * Author: luoqi
 * Created Date: 2025-12-12 13:54:40
 * Last Modified: 2025-12-12 14:29:50
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2025 <*****>
 * Description:
 */

#ifndef _XBOT_H_
#define _XBOT_H_

#include <string>
#include "robospace/robolink.hpp"
#include "robospace/robochain.hpp"

class XBot7 : public robospace::RoboChain<7> {
public:
    XBot7() = default;
    XBot7(const std::string &name, const std::vector<robospace::RoboLink<double>> &links);

    ~XBot7() = default;

    void init(const std::string &name, const std::vector<robospace::RoboLink<double>> &links);

    robospace::MatX<robospace::DYNAMIC, 7, double> jacobian(const robospace::VecX<7, double> &q) override;
};

/**
 * @brief XBot7 instance
 * 
 */
class XBot7Inst {
public:
    static XBot7 &inst()
    {
        static XBot7 xbot;
        return xbot;
    }
private:
    XBot7Inst() = default;
    ~XBot7Inst() = default;
    XBot7Inst(const XBot7Inst &) = delete;
    XBot7Inst &operator=(const XBot7Inst &) = delete;
};

#endif
