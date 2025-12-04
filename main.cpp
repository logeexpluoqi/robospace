/**
 * Author: luoqi
 * Created Date: 2025-11-27 00:42:42
 * Last Modified: 2025-12-05 00:27:54
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2025 <*****>
 * Description:
 */

#include "qshell/qshell.h"
#include "utils/autocrlf.hpp"
#include "cmd/cmd.hpp"
#include "robospace/robochain.hpp"

static QShell &cli = QShellObj::obj();

namespace rbt = robospace;

static rbt::RoboChain chain("chain");

int main(int argc, char **argv)
{
    StreamAutoCRLF auto_crlf;
    Commands::init();
    cli.exec();   
    return 0;
}

