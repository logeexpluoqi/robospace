/**
 * Author: luoqi
 * Created Date: 2026-01-01 16:26:34
 * Last Modified: 2026-01-04 10:44:11
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2026 <*****>
 * Description:
 */

#include <iostream>
#include "xbot.h"
#include "robospace/robospace.h"
#include "utils/cmdmgr.hpp"

static QShell &cli = QShellObj::obj();
static XBot7 &xbot = XBot7Inst::inst();

namespace rbs = robospace;

static int cmd_ik(int argc, char **argv)
{
    if(argc != 7) {
        std::cout << "Usage: ik <x y z rx ry rz>" << std::endl;
        return -1;
    }
    rbs::CPt p = { std::stod(argv[1]), std::stod(argv[2]), std::stod(argv[3]), std::stod(argv[4]), std::stod(argv[5]), std::stod(argv[6]) };

    try {
        auto q = xbot.ik(p, 1e-6, 3000);
        cli.println(" q: %.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f",
            q(0), q(1), q(2), q(3), q(4), q(5), q(6));
        
        auto p_new = xbot.fk(q, false);

        cli.println(" p_new: %.3f, %.3f, %.3f, %.3f, %.3f, %.3f",
            p_new(0), p_new(1), p_new(2), p_new(3), p_new(4), p_new(5));
    } catch(std::exception &e) {
        cli.println(" #! %s", e.what());
    }

    return 0;
}

CMD_EXPORT("ik", cmd_ik, "Inverse kinematics <x y z rx ry rz>");
