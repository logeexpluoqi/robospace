/**
 * Author: luoqi
 * Created Date: 2026-01-01 16:26:34
 * Last Modified: 2026-01-01 16:57:22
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
    if (argc != 7)
    {
        std::cout << "Usage: ik <x y z rx ry rz>" << std::endl;
        return -1;
    }
    rbs::CPt p = {std::stod(argv[1]), std::stod(argv[2]), std::stod(argv[3]), std::stod(argv[4]), std::stod(argv[5]), std::stod(argv[6])};

    auto q = xbot.ik(p);

    cli.println(" q: %.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f",
        q(0), q(1), q(2), q(3), q(4), q(5), q(6));

    return 0;
}

CMD_EXPORT("ik", cmd_ik, "Inverse kinematics <x y z rx ry rz>");
