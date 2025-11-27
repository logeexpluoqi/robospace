/**
 * Author: luoqi
 * Created Date: 2025-11-27 00:42:42
 * Last Modified: 2025-11-27 13:47:15
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2025 <*****>
 * Description:
 */

#include <qshell/qshell.h>

static QShell &cli = QShellObj::obj();

int main(int argc, char **argv)
{
    cli.exec();   
    return 0;
}

