/**
 * Author: luoqi
 * Created Date: 2025-12-18 00:53:24
 * Last Modified: 2026-01-03 01:21:42
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2025 <*****>
 * Description:
 */

#include <iostream>
#include "xbot.h"
#include "robospace/robospace.h"
#include "utils/cmdmgr.hpp"

static QShell &cli = QShellObj::obj();
static XBot7 &xbot = XBot7Inst::inst();

namespace rbs = robospace;

static int cmd_jacob(int argc, char **argv)
{
    if(argc == 1) {
        auto q = xbot.joints();
        auto jaco = xbot.jacob(q);
        std::cout << "jacob: \r\n" << jaco << std::endl;
        auto rank = rbs::rank(jaco);
        cli.println("rank: %d", rank);
        auto pinv = rbs::pinv(jaco);
        std::cout << "pinv: \r\n" << pinv << std::endl;
    } else if(argc == 3) {
        auto qn = std::stoi(argv[1]) - 1;
        if(qn < 0 || qn > 6) {
            cli.println("qn out of range");
            return 0;
        }
        auto angle = std::stod(argv[2]);
        rbs::JPt<7> q = xbot.joints();

        q(qn) = angle;
        auto jaco = xbot.jacob(q);
        std::cout << "jacob: \r\n" << jaco << std::endl;
        auto rank = rbs::rank(jaco);
        cli.println("rank: %d", rank);
        auto pinv = rbs::pinv(jaco);
        std::cout << "pinv: \r\n" << pinv << std::endl;

    } else if(argc == 8) {
        auto jaco = xbot.jacob({ std::stod(argv[1]), std::stod(argv[2]), std::stod(argv[3]), std::stod(argv[4]), std::stod(argv[5]), std::stod(argv[6]), std::stod(argv[7]) });
        std::cout << "jacob: \r\n" << jaco << std::endl;
        auto rank = rbs::rank(jaco);
        cli.println("rank: %d", rank);
        auto pinv = rbs::pinv(jaco, 1e-6);
        std::cout << "pinv: \r\n" << pinv << std::endl;
    } else {
        cli.println(" jacob <1-7> <q>");
    }
    return 0;
}
CMD_EXPORT("jacob", cmd_jacob, "jacob <q1> <q2> <q3> <q4> <q5> <q6> <q7>");

static int cmd_vq2ve(int argc, char **argv)
{
    if(argc == 3) {
        rbs::VecX<7> vq = rbs::VecX<7>::Zero();
        int qn = std::stoi(argv[1]);
        if(qn < 1 || qn > 7) {
            return -1;
        }
        vq(qn - 1) = std::stod(argv[2]);
        std::cout << "vq(" << qn << ") = " << vq(qn - 1) << std::endl;
        std::cout << (xbot.jacob(xbot.joints()) * vq).transpose() << std::endl;
    } else if(argc == 8) {
        rbs::VecX<7> vq = rbs::VecX<7>::Zero();
        for(int i = 1; i < 8; i++) {
            vq(i - 1) = std::stod(argv[i]);
        }
        std::cout << "vq: " << vq.transpose() << std::endl;
        std::cout << (xbot.jacob(xbot.joints()) * vq).transpose() << std::endl;
    } else {
        return -1;
    }
    return 0;
}
CMD_EXPORT("vq2ve", cmd_vq2ve, "[<vq1, ..., vqn>]/[<qn> <vqn>], joint space velocity to euclidean space velocity");
