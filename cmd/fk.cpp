/**
 * Author: luoqi
 * Created Date: 2025-12-12 14:42:44
 * Last Modified: 2026-01-04 22:37:44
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

static int cmd_fk(int argc, char **argv)
{
    if(argc == 1) {
        auto q = xbot.joints();
        std::cout << " joints: " << q.transpose() << std::endl;
        std::cout << " pose: " << xbot.fk(q).transpose() << std::endl;
    } else if(argc == 3) {
        auto qn = std::stoi(argv[1]) - 1;
        if(qn < 0 || qn > 6) {
            cli.println("qn out of range");
            return 0;
        }
        auto angle = std::stod(argv[2]);
        rbs::JPt<7> q = xbot.joints();

        q(qn) = angle;
        auto pose = xbot.fk(q, true);
        std::cout << " pose: " << pose.transpose() << std::endl;

    } else if(argc == 8) {
        auto pose = xbot.fk({ std::stod(argv[1]), std::stod(argv[2]), std::stod(argv[3]), std::stod(argv[4]), std::stod(argv[5]), std::stod(argv[6]), std::stod(argv[7]) }, true);
        std::cout << "tr:\r\n" << xbot.tr() << std::endl;
        std::cout << "pose: " << pose.transpose() << std::endl;
    } else {
        cli.println(" fk <q1 q2 q3 q4 q5 q6 q7>");
        cli.println(" fk <qn> <1-7>");
    }
    return 0;
}

CMD_EXPORT("fk", cmd_fk, "<q1 q2 q3 q4 q5 q6 q7> Forward Kinematics");

