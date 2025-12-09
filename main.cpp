/**
 * Author: luoqi
 * Created Date: 2025-11-27 00:42:42
 * Last Modified: 2025-12-10 00:37:3
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2025 <*****>
 * Description:
 */

#include "qshell/qshell.h"
#include "utils/autocrlf.hpp"
#include "cmd/cmd.hpp"
#include "robospace/robochain.hpp"
#include "robospace/robolink.hpp"

static QShell &cli = QShellObj::obj();

namespace xbot = robospace;

std::vector<xbot::RoboLink<double>> links = {
    /* name, alpha, a, d, theta, offset, qlim, type */
    {"L1", 0.0, 0.0, 223.4, 0.0, 0.0, {-360, 360}, xbot::JointType::REVOLUTE},
    {"L2", 90.0, 0.0, 0.0, 0.0, -90.0, {-180, 180}, xbot::JointType::REVOLUTE},
    {"L3", 0.0, -280, 0.0, 0.0, 0.0, {-156, 156}, xbot::JointType::REVOLUTE},
    {"L4", 0.0, -225, 117.5, 0.0, -90.0, {-360, 360}, xbot::JointType::REVOLUTE},
    {"L5", 90.0, 0.0, 120, 0.0, 0.0, {-360, 360}, xbot::JointType::REVOLUTE},
    {"L6", -90.0, 0.0, 88.0, 0.0, 0.0, {-360, 360}, xbot::JointType::REVOLUTE},
};
static xbot::RoboChain<6> chain("chain", links);

static int cmd_fk(int argc, char **argv)
{
    if(argc != 7) {
        cli.println(" Usage: fk <q1 q2 q3 q4 q5 q6>");
        return 0;
    }
    auto pose = chain.fk({ std::stod(argv[1]), std::stod(argv[2]), std::stod(argv[3]), std::stod(argv[4]), std::stod(argv[5]), std::stod(argv[6]) });
    cli.println(" pose: %10.3f, %10.3f, %10.3f, %10.3f, %10.3f, %10.3f",
        pose(0), pose(1), pose(2), pose(3), pose(4), pose(5));
    return 0;
}
CMD_EXPORT("fk", cmd_fk, "<q1 q2 q3 q4 q5 q6> Forward Kinematics");

static int args_se3(int argc, char **argv)
{
    std::cout << "se3: \r\n" << chain.se3() << std::endl;
    return 0;
}

static QShell::ArgsTable table[] = {
    {"se3", args_se3, "SE3 Transform"},
};

static int cmd_xbot(int argc, char **argv)
{
    if(argc == 1) {
        cli.println("xbot     alpha         a         d           theta      offset    qlim_min    qlim_max");
        for(auto &link : chain.links()) {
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

        xbot::JPt<6> q = { chain.links()[0].theta(),
                            chain.links()[1].theta(),
                            chain.links()[2].theta(),
                            chain.links()[3].theta(),
                            chain.links()[4].theta(),
                            chain.links()[5].theta() };
        xbot::VecX<6> offset = { chain.links()[0].offset(), 
                                 chain.links()[1].offset(), 
                                 chain.links()[2].offset(), 
                                 chain.links()[3].offset(), 
                                 chain.links()[4].offset(), 
                                 chain.links()[5].offset() };
        cli.println(" q: %10.3f, %10.3f, %10.3f, %10.3f, %10.3f, %10.3f",
            q(0), q(1), q(2), q(3), q(4), q(5));
        auto pose = chain.fk(q);
        cli.println(" x: %10.3f, %10.3f, %10.3f, %10.3f, %10.3f, %10.3f",
            pose(0), pose(1), pose(2), pose(3), pose(4), pose(5));
        return 0;
    }
    ARGS_TABLE_EXEC(cli, argc, argv, table);
}
CMD_EXPORT("xbot", cmd_xbot, "xbot");

int main(int argc, char **argv)
{
    StreamAutoCRLF auto_crlf;
    Commands::init();
    cli.exec();
    return 0;
}

