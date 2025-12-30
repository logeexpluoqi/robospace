/**
 * Author: luoqi
 * Created Date: 2025-12-18 00:53:24
 * Last Modified: 2025-12-31 00:36:6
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
    if(argc == 3) {
        auto qn = std::stoi(argv[1]) - 1;
        if(qn < 0 || qn > 6) {
            cli.println("qn out of range");
            return 0;
        }
        auto angle = std::stod(argv[2]);
        rbs::JPt<7> q = xbot.joints();

        q(qn) = angle;
        auto jaco = xbot.jacobian(q);
        std::cout << "jacob: \r\n" << jaco << std::endl;
        auto rank = rbs::rank(jaco);
        cli.println(" rank: %d", rank);

    } else if(argc == 8) {
        auto jaco = xbot.jacobian({ std::stod(argv[1]), std::stod(argv[2]), std::stod(argv[3]), std::stod(argv[4]), std::stod(argv[5]), std::stod(argv[6]), std::stod(argv[7]) });
        std::cout << "jacob: \r\n" << jaco << std::endl;
        auto rank = rbs::rank(jaco);
        cli.println(" rank: %d", rank);
    } else {
        cli.println(" jacob <1-7> <q>");
    }
    return 0;
}

CMD_EXPORT("jacob", cmd_jacob, "jacob <q1> <q2> <q3> <q4> <q5> <q6> <q7>");

static int cmd_jacofk(int argc, char **argv)
{
    if(argc == 3) {
        auto qn = std::stoi(argv[1]) - 1;
        if(qn < 0 || qn > 6) {
            cli.println("qn out of range");
            return 0;
        }
        auto angle = std::stod(argv[2]);
        rbs::JPt<7> q = xbot.joints();

        q(qn) = angle;
        auto jaco = xbot.jacobian(q, true);
        std::cout << "jaco: \r\n" << jaco << std::endl;
        auto T = xbot.tform();
        auto pose = rbs::tform2trvec(T);
        cli.println(" jaco: %10.3f, %10.3f, %10.3f, %10.3f, %10.3f, %10.3f",
            pose(0), pose(1), pose(2), pose(3), pose(4), pose(5));

    } else if(argc == 8) {
        auto jaco = xbot.jacobian({ std::stod(argv[1]), std::stod(argv[2]), std::stod(argv[3]), std::stod(argv[4]), std::stod(argv[5]), std::stod(argv[6]), std::stod(argv[7]) }, true);
        std::cout << "jaco: \r\n" << jaco << std::endl;
        auto T = xbot.tform();
        auto pose = rbs::tform2trvec(T);
        cli.println(" pose: %10.3f, %10.3f, %10.3f, %10.3f, %10.3f, %10.3f",
            pose(0), pose(1), pose(2), pose(3), pose(4), pose(5));
    } else {
        cli.println(" jacobfk <1-7> <q>");
    }
    return 0;
}

CMD_EXPORT("jacobfk", cmd_jacofk, "<qn> <1-7> Jacobian Forward Kinematics");
