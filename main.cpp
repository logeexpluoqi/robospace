/**
 * Author: luoqi
 * Created Date: 2025-11-27 00:42:42
 * Last Modified: 2025-12-09 00:00:32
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

std::vector<robospace::RoboLink<double>> links = {
    {"L1", 0.0, 0.0, 0.0, 0.0, 0.0, robospace::VecX<2, double>({-M_PI, M_PI}), robospace::JointType::REVOLUTE},
    {"L2", 0.0, 0.0, 0.0, 0.0, 0.0, robospace::VecX<2, double>({-M_PI, M_PI}), robospace::JointType::REVOLUTE},
    {"L3", 0.0, 0.0, 0.0, 0.0, 0.0, robospace::VecX<2, double>({-M_PI, M_PI}), robospace::JointType::REVOLUTE},
    {"L4", 0.0, 0.0, 0.0, 0.0, 0.0, robospace::VecX<2, double>({-M_PI, M_PI}), robospace::JointType::REVOLUTE},
    {"L5", 0.0, 0.0, 0.0, 0.0, 0.0, robospace::VecX<2, double>({-M_PI, M_PI}), robospace::JointType::REVOLUTE},
    {"L6", 0.0, 0.0, 0.0, 0.0, 0.0, robospace::VecX<2, double>({-M_PI, M_PI}), robospace::JointType::REVOLUTE},
    {"L7", 0.0, 0.0, 0.0, 0.0, 0.0, robospace::VecX<2, double>({-M_PI, M_PI}), robospace::JointType::REVOLUTE}
};
static robospace::RoboChain<7> chain("chain", links);

int main(int argc, char **argv)
{
    StreamAutoCRLF auto_crlf;
    Commands::init();
    cli.exec();   
    return 0;
}

