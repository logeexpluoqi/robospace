/**
 * Author: luoqi
 * Created Date: 2026-01-02 14:03:38
 * Last Modified: 2026-04-07 00:18:43
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2026 <*****>
 * Description:
 */

#include <iostream>
#include <string>
#include "robospace/robospace.h"
#include "utils/cmdmgr.hpp"
#include "ctx.h"

static DbgCtx &ctx = DbgCtx::get();
namespace rbs = robospace;

static int args_e2r(int argc, char **argv)
{
    if((argc != 4) && (argc != 5)) {
        CmdMgr::cli->println("Usage: rbs e2r rx ry rz [order]");
    }
    rbs::VecX<3, double> eul = {
        std::stod(argv[1]),
        std::stod(argv[2]),
        std::stod(argv[3]),
    };
    rbs::MatX<3, 3, double> R = rbs::MatX<3, 3, double>::Zero();
    if(argc == 5) {
        std::string order = std::string(argv[4]);
        R = rbs::eul2rot<double, rbs::AngleUnit::DEG>(eul, order);
    } else {
        R = rbs::eul2rot<double, rbs::AngleUnit::DEG>(eul);
    }
    std::cout << "RotM:\r\n" << R << std::endl;
    return 0;
}

static int args_trv2tr(int argc, char **argv)
{
    if(argc != 7) {
        CmdMgr::cli->println("Usage: rbs trv2tr x y z rx ry rz\n");
    }
    rbs::CPt trv = {
        std::stod(argv[1]), std::stod(argv[2]), std::stod(argv[3]),
        std::stod(argv[4]), std::stod(argv[5]), std::stod(argv[6]),
    };
    auto tr = rbs::trvec2tform<double, rbs::AngleUnit::DEG>(trv);
    std::cout << " tr:\r\n" << tr << std::endl;
    return 0;
}

static int args_fmod(int argc, char **argv)
{
    if(argc != 3) {
        CmdMgr::cli->println("Usage: rbs fmod x y");
    }
    double x = std::stod(argv[1]);
    double y = std::stod(argv[2]);
    double z = rbs::fmod<double>(x, y);
    std::cout << " fmod(" << x << ", " << y << ") = " << z << std::endl;
    return 0;
}

static QShell::ArgsTable table[] = {
    { "e2r", args_e2r, "Convert euler angles to rotation matrix" },
    { "trv2tr", args_trv2tr, "Convert a translation vector to a transform matrix" },
    { "fmod", args_fmod, "Modulus of a floating point number" },
};

static int cmd_rbs(int argc, char **argv)
{
    if(argc == 1) {
        CmdMgr::cli->args_help(table, sizeof(table));
        return 0;
    }
    CMD_ARGS_TRICK(argc, argv, table);
}
CMD_REGIST("rbs", cmd_rbs, "Robospace test command");
