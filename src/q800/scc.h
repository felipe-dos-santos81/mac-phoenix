/* Ported to MacPhoenix in 2026 from QEMU 11.1, hw/char/escc.c, whose notice is: */
/*
 * QEMU ESCC (Z8030/Z8530/Z85C30/SCC/ESCC) serial port emulation
 *
 * Copyright (c) 2003-2005 Fabrice Bellard
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
 * THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 */
#pragma once
#include "defs.h"

namespace q800 {

/* Serial: an 8530 with nothing plugged in. */
class Scc
{
public:
    explicit Scc(Line irq) : irq_(std::move(irq)) { for(auto &c : ch_) c.r[0] |= 4; }
    u32 read(u32 a);
    void write(u32 a, u8 v);

private:
    struct Channel { u8 w[16] = {}, r[16] = {}; int reg = 0; u8 rx = 0; bool rxint = false, txint = false, rxsvc = false, txsvc = false; } ch_[2];
    Line irq_;
    bool on_ = false;
    void reset(Channel &c, bool hard);
    void update();
    void set(Channel &c, bool rx);
    void clear(Channel &c, bool rx);
};

}  // namespace q800
