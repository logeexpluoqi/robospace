/**
 * Author: luoqi
 * Created Date: 2025-11-27 00:42:42
 * Last Modified: 2025-12-01 18:39:37
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2025 <*****>
 * Description:
 */

#include "qshell/qshell.h"
#include "utils/autocrlf.hpp"

static QShell &cli = QShellObj::obj();

int main(int argc, char **argv)
{
    StreamAutoCRLF auto_crlf;
    Commands::init();
    cli.exec();   
    return 0;
}

