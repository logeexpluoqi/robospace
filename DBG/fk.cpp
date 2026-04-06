/**
 * Author: luoqi
 * Created Date: 2025-12-12 14:42:44
 * Last Modified: 2026-04-07 00:19:22
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2025 <*****>
 * Description:
 */

#include <iostream>
#include "dev/xbot.h"
#include "robospace/robospace.h"
#include "utils/cmdmgr.hpp"
#include "ctx.h"

static DbgCtx &ctx = DbgCtx::get();

namespace rbs = robospace;

static int cmd_fk(int argc, char **argv)
{
    if(argc == 1) {
        auto q = ctx.xbot->joints();
        std::cout << " joints: " << q.transpose() << std::endl;
        std::cout << " pose: " << ctx.xbot->fk(q).transpose() << std::endl;
    } else if(argc == 3) {
        auto qn = std::stoi(argv[1]) - 1;
        if(qn < 0 || qn > 6) {
            CmdMgr::cli->println("qn out of range");
            return 0;
        }
        auto angle = std::stod(argv[2]);
        rbs::JPt<7> q = ctx.xbot->joints();

        q(qn) = angle;
        auto pose = ctx.xbot->fk(q, true);
        std::cout << " pose: " << pose.transpose() << std::endl;

    } else if(argc == 8) {
        auto pose = ctx.xbot->fk({ std::stod(argv[1]), std::stod(argv[2]), std::stod(argv[3]), std::stod(argv[4]),
                                   std::stod(argv[5]), std::stod(argv[6]), std::stod(argv[7]) },
                                 true);
        std::cout << "tr:\r\n" << ctx.xbot->tr() << std::endl;
        std::cout << "pose: " << pose.transpose() << std::endl;
    } else {
        CmdMgr::cli->println(" fk <q1 q2 q3 q4 q5 q6 q7>");
        CmdMgr::cli->println(" fk <qn> <1-7>");
    }
    return 0;
}

CMD_REGIST("fk", cmd_fk, "<q1 q2 q3 q4 q5 q6 q7> Forward Kinematics");
