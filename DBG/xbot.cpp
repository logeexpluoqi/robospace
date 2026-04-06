/**
 * Author: luoqi
 * Created Date: 2025-12-12 14:40:8
 * Last Modified: 2026-04-07 00:18:48
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2025 <*****>
 * Description:
 */

#include <iostream>
#include "dev/xbot.h"
#include "utils/cmdmgr.hpp"
#include "ctx.h"

static DbgCtx &ctx = DbgCtx::get();

namespace rbs = robospace;

static int args_tform(int argc, char **argv)
{
    std::cout << "tform: \r\n" << ctx.xbot->tr() << std::endl;
    return 0;
}

static int cmd_jset(int argc, char **argv)
{
    if(argc == 1) {
        CmdMgr::cli->println("Usage: jset <q1> <q2> <q3> <q4> <q5> <q6> <q7>");
        return 1;
    }
    rbs::JPt<7> q;
    for(int i = 0; i < 7; i++) {
        q(i) = std::stod(argv[i + 1]);
    }
    ctx.xbot->joints(q);
    std::cout << " joints set: " << ctx.xbot->joints().transpose() << std::endl;
    return 0;
}

static QShell::ArgsTable table[] = {
    { "tform", args_tform, "Transformation Matrix" },
    { "jset", cmd_jset, "Set Joint Angles" },
};

static int cmd_xbot(int argc, char **argv)
{
    if(argc == 1) {
        CmdMgr::cli->println("xbot     alpha         a         d           theta      offset    qlim_min    qlim_max");
        for(auto &link : ctx.xbot->links()) {
            CmdMgr::cli->println("%s: %10.3f, %10.3f, %10.3f, %10.3f, %10.3f, %10.3f, %10.3f", link.name().c_str(),
                                 link.alpha(), link.a(), link.d(), link.theta(), link.offset(), link.qlim()(0),
                                 link.qlim()(1));
        }

        rbs::JPt<7> q = ctx.xbot->joints();
        rbs::VecX<7> offset = ctx.xbot->offsets();
        CmdMgr::cli->println("\r\n-q: %10.3f, %10.3f, %10.3f, %10.3f, %10.3f, %10.3f, %10.3f", q(0), q(1), q(2), q(3),
                             q(4), q(5), q(6));
        rbs::VecX<6> pose = ctx.xbot->fk(q);
        CmdMgr::cli->println("-x: %10.3f, %10.3f, %10.3f, %10.3f, %10.3f, %10.3f", pose(0), pose(1), pose(2), pose(3),
                             pose(4), pose(5));
        return 0;
    }
    CMD_ARGS_TRICK(argc, argv, table);
}

CMD_REGIST("xbot", cmd_xbot, "xbot");
