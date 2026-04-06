/**
 * Author: luoqi
 * Created Date: 2025-11-27 00:42:42
 * Last Modified: 2026-04-06 23:59:59
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2025 <*****>
 * Description:
 */

#include "qshell/qshell.h"
#include "utils/autocrlf.hpp"
#include "utils/cmdmgr.hpp"
#include "DBG/ctx.h"
#include "robospace/robolink.hpp"
#include "dev/xbot.h"

namespace rbs = robospace;

std::vector<rbs::RoboLink<double>> links = {
    /* name, alpha(i-1), a(i-1), d, theta, offset, qlim, type */
    { "L1", 0.0, 0.0, 100.0, 0.0, 0.0, { -360, 360 }, rbs::JointType::REVOLUTE },
    { "L2", 90.0, 0.0, 0.0, 0.0, 0.0, { -360, 360 }, rbs::JointType::REVOLUTE },
    { "L3", -90.0, 0.0, 300.0, 0.0, 0.0, { -360, 360 }, rbs::JointType::REVOLUTE },
    { "L4", 90.0, 0.0, 0.0, 0.0, 0.0, { -360, 360 }, rbs::JointType::REVOLUTE },
    { "L5", -90.0, 0.0, 250.0, 0.0, 0.0, { -360, 360 }, rbs::JointType::REVOLUTE },
    { "L6", 90.0, 0.0, 0.0, 0.0, 0.0, { -360, 360 }, rbs::JointType::REVOLUTE },
    { "L7", -90.0, 0.0, 150.0, 0.0, 0.0, { -360, 360 }, rbs::JointType::REVOLUTE }
};

int main(int argc, char **argv)
{
#if __linux__
    AutoCRLF auto_crlf;
#endif
    XBot7 xbot;
    xbot.init("xbot", links);

    QShell cli(std::printf, nullptr);

#ifdef USE_CMDDBG
    DbgCtx &dbg_ctx = DbgCtx::get();
    dbg_ctx.xbot = &xbot;
#endif

    CmdMgr::init(cli);
    cli.title();
    cli.exec();
    return 0;
}
