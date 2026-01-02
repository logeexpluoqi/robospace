/**
 * Author: luoqi
 * Created Date: 2025-12-12 13:54:49
 * Last Modified: 2026-01-03 00:01:56
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2025 <*****>
 * Description:
 */

#include "xbot.h"

using namespace robospace;

XBot7::XBot7(const std::string &name, const std::vector<RoboLink<double>> &links) : RoboChain<6, 7>(name, links)
{
}

void XBot7::init(const std::string &name, const std::vector<RoboLink<double>> &links)
{
    create(name, links);
}

// VecX<7, double> XBot7::ik(const CPt<double> &p, double eps, int max_iter, const std::string &order)
// {
//     VecX<7, double> q;
//     return q;
// }

