/**
 * Author: luoqi
 * Created Date: 2025-11-27 00:42:42
 * Last Modified: 2025-12-11 11:43:26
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
    /* name, alpha(i-1), a(i-1), d, theta, offset, qlim, type */
    {"L1",   0.0, 0.0, 100.0, 0.0, 0.0, {-360, 360}, xbot::JointType::REVOLUTE},
    {"L2",  90.0, 0.0,   0.0, 0.0, 0.0, {-360, 360}, xbot::JointType::REVOLUTE},
    {"L3", -90.0, 0.0, 300.0, 0.0, 0.0, {-360, 360}, xbot::JointType::REVOLUTE},
    {"L4",  90.0, 0.0,   0.0, 0.0, 0.0, {-360, 360}, xbot::JointType::REVOLUTE},
    {"L5", -90.0, 0.0, 250.0, 0.0, 0.0, {-360, 360}, xbot::JointType::REVOLUTE},
    {"L6",  90.0, 0.0,   0.0, 0.0, 0.0, {-360, 360}, xbot::JointType::REVOLUTE},
    {"L7", -90.0, 0.0, 150.0, 0.0, 0.0, {-360, 360}, xbot::JointType::REVOLUTE}
};
static xbot::RoboChain<7> chain("chain", links);

static int cmd_fk(int argc, char **argv)
{
    if(argc == 3) {
        auto qn = std::stoi(argv[1]) - 1;
        if(qn < 0 || qn > 6) {
            cli.println("qn out of range");
            return 0;
        }
        auto angle = std::stod(argv[2]);
        xbot::JPt<7> q = chain.joints();

        q(qn) = angle;
        auto pose = chain.fk(q);
        cli.println(" pose: %10.3f, %10.3f, %10.3f, %10.3f, %10.3f, %10.3f",
            pose(0), pose(1), pose(2), pose(3), pose(4), pose(5));

    } else if(argc == 8) {
        auto pose = chain.fk({ std::stod(argv[1]), std::stod(argv[2]), std::stod(argv[3]), std::stod(argv[4]), std::stod(argv[5]), std::stod(argv[6]), std::stod(argv[7]) });
        cli.println(" pose: %10.3f, %10.3f, %10.3f, %10.3f, %10.3f, %10.3f",
            pose(0), pose(1), pose(2), pose(3), pose(4), pose(5));
    } else {
        cli.println(" fk <q1 q2 q3 q4 q5 q6 q7>");
        cli.println(" fk <qn> <1-7>");
    }
    return 0;
}
CMD_EXPORT("fk", cmd_fk, "<q1 q2 q3 q4 q5 q6 q7> Forward Kinematics");

static int args_tform(int argc, char **argv)
{
    std::cout << "tform: \r\n" << chain.tform() << std::endl;
    return 0;
}

static QShell::ArgsTable table[] = {
    {"tform", args_tform, "Transformation Matrix"},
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

        xbot::JPt<7> q = chain.joints();
        xbot::VecX<7> offset = chain.offsets();
        cli.println("\r\n-q: %10.3f, %10.3f, %10.3f, %10.3f, %10.3f, %10.3f, %10.3f",
            q(0), q(1), q(2), q(3), q(4), q(5), q(6));
        xbot::VecX<6> pose = chain.fk(q);
        cli.println("-x: %10.3f, %10.3f, %10.3f, %10.3f, %10.3f, %10.3f",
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
