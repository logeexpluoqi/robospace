/**
 * Author: luoqi
 * Created Date: 2026-04-03 15:29:32
 * Last Modified: 2026-04-06 23:30:43
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2026 <*****>
 * Description:
 */

#pragma once

class XBot7;

class DbgCtx {
public:
    XBot7 *xbot{ nullptr };

    static DbgCtx &get()
    {
        static DbgCtx ctx;
        return ctx;
    }
    DbgCtx(const DbgCtx &) = delete;
    DbgCtx &operator=(const DbgCtx &) = delete;

private:
    DbgCtx() = default;
};
