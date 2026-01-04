/**
 * Author: luoqi
 * Created Date: 2026-01-01 16:26:34
 * Last Modified: 2026-01-04 22:48:27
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
    if(argc == 1) {
        auto q = xbot.joints();
        auto fk = xbot.fk(q, false);
        auto ik = xbot.ik(fk, 1e-6, 3000);

        std::cout << " q: " << q.transpose() << std::endl;
        std::cout << " fk: " << fk.transpose() << std::endl;
        std::cout << " ik: " << ik.transpose() << std::endl;

        return 0;
    } else if(argc == 7) {
        rbs::CPt p = { std::stod(argv[1]), std::stod(argv[2]), std::stod(argv[3]), std::stod(argv[4]), std::stod(argv[5]), std::stod(argv[6]) };

        try {
            auto q = xbot.ik(p, 1e-3, 5000);
            std::cout << " q: " << q.transpose() << std::endl;

            auto p_new = xbot.fk(q, false);

            std::cout << " p: " << p_new.transpose() << std::endl;
        } catch(std::exception &e) {
            cli.println(" #! %s", e.what());
        }
    } else if(argc == 3){
        auto q = xbot.joints();
        auto fk = xbot.fk(q, false);
        auto axis = std::string(argv[1]);
        auto val = std::stod(argv[2]);
        if(axis == "x") {
            fk(0) = val;
        } else if(axis == "y") {
            fk(1) = val;
        } else if(axis == "z") {
            fk(2) = val;
        } else if(axis == "rx") {
            fk(3) = val;
        } else if(axis == "ry") {
            fk(4) = val;
        } else if(axis == "rz") {
            fk(5) = val;
        } else {
            cli.println(" #! axis not found");
            return 0;
        }

        try {
            std::cout << " p: " << fk.transpose() << std::endl;
            auto q = xbot.ik(fk, 1e-3, 5000);
            std::cout << " q: " << q.transpose() << std::endl;
        } catch(std::exception &e) {
            cli.println(" #! %s", e.what());
        }
    } else {
        cli.println("Usage: ik <x y z rx ry rz>");
        cli.println("       <x/y/z/rx/ry/rz> <val>");
    }

    return 0;
}

CMD_EXPORT("ik", cmd_ik, "Inverse kinematics <x y z rx ry rz>");
