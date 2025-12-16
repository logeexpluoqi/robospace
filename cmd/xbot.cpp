/**
 * Author: luoqi
 * Created Date: 2025-12-12 14:40:8
 * Last Modified: 2025-12-17 00:35:9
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

static int args_tform(int argc, char **argv)
{
    std::cout << "tform: \r\n" << xbot.se3() << std::endl;
    return 0;
}

static int args_jacob(int argc, char **argv)
{
    std::cout << "jacob: \r\n" << xbot.jacobian(xbot.joints()) << std::endl;
    return 0;
}

static int args_vq2ve(int argc, char **argv)
{
    if(argc == 3) {
        rbs::VecX<7> vq = rbs::VecX<7>::Zero();
        int qn = std::stoi(argv[1]);
        if(qn < 1 || qn > 7) {
            return -1;
        }
        vq(qn - 1) = std::stod(argv[2]);
        std::cout << "vq(" << qn << ") = " << vq(qn - 1) << std::endl;
        std::cout << (xbot.jacobian(xbot.joints()) * vq).transpose() << std::endl;
    } else if(argc == 8) {
        rbs::VecX<7> vq = rbs::VecX<7>::Zero();
        for(int i = 1; i < 8; i++) {
            vq(i - 1) = std::stod(argv[i]);
        }
        std::cout << "vq: " << vq.transpose() << std::endl;
        std::cout << (xbot.jacobian(xbot.joints()) * vq).transpose() << std::endl;
    } else {
        return -1;
    }
    return 0;
}

static int args_ve2vq(int argc, char **argv)
{
    // if(argc == 3) {
    //     rbs::VecX<6> ve = rbs::VecX<6>::Zero();
    //     int qn = std::stoi(argv[1]);
    //     if(qn < 1 || qn > 7) {
    //         return -1;
    //     }
    //     ve(qn - 1) = std::stod(argv[2]);
    //     std::cout << "ve(" << qn << ") = " << ve(qn - 1) << std::endl;
    //     std::cout << (xbot.jacobian(xbot.joints()).inverse() * ve).transpose() << std::endl;
    // } else if(argc == 8) {
    //     rbs::VecX<6> ve = rbs::VecX<6>::Zero();
    //     for(int i = 1; i < 8; i++) {
    //         ve(i - 1) = std::stod(argv[i]);
    //     }
    //     std::cout << "ve: " << ve.transpose() << std::endl;
    //     std::cout << (xbot.jacobian(xbot.joints()).inverse() * ve).transpose() << std::endl;
    // } else {
    //     return -1;
    // }

    return 0;
}

static QShell::ArgsTable table[] = {
    {"tform", args_tform, "Transformation Matrix"},
    {"jacob", args_jacob, "Jacobian Matrix"},
    {"vq2ve", args_vq2ve, "[<vq1, ..., vqn>], [<qn> <vqn>], joint space velocity to euclidean space velocity"},
    {"ve2vq", args_ve2vq, "[<ve1, ..., ven>], [<qn> <ven>], euclidean space velocity to joint space velocity"},
};

static int cmd_xbot(int argc, char **argv)
{
    if(argc == 1) {
        cli.println("xbot     alpha         a         d           theta      offset    qlim_min    qlim_max");
        for(auto &link : xbot.links()) {
            cli.println("%s: %10.3f, %10.3f, %10.3f, %10.3f, %10.3f, %10.3f, %10.3f",
                link.name().c_str(),
                link.alpha(),
                link.a(),
                link.d(),
                link.theta(),
                link.offset(),
                link.qlim()(0),
                link.qlim()(1));
        }

        rbs::JPt<7> q = xbot.joints();
        rbs::VecX<7> offset = xbot.offsets();
        cli.println("\r\n-q: %10.3f, %10.3f, %10.3f, %10.3f, %10.3f, %10.3f, %10.3f",
            q(0), q(1), q(2), q(3), q(4), q(5), q(6));
        rbs::VecX<6> pose = xbot.fk(q);
        cli.println("-x: %10.3f, %10.3f, %10.3f, %10.3f, %10.3f, %10.3f",
            pose(0), pose(1), pose(2), pose(3), pose(4), pose(5));
        return 0;
    }
    ARGS_TABLE_EXEC(cli, argc, argv, table);
}

CMD_EXPORT("xbot", cmd_xbot, "xbot");
