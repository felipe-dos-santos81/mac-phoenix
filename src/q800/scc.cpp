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
#include "scc.h"

namespace q800 {

void Scc::reset(Channel &c, bool hard)
{
    c.reg = 0;
    c.rx = 0;
    c.rxint = c.txint = c.rxsvc = c.txsvc = false;
    c.w[0] = 0;
    c.w[1] &= 0x24;
    c.w[3] &= ~1;
    c.w[4] |= 4;
    c.w[5] &= 0x61;
    c.w[9] &= ~0x20;
    c.w[10] &= 0x60;
    c.w[14] = (c.w[14] & 0xc3) | 0x20;
    c.w[15] = 0xf8;
    c.r[0] = (c.r[0] & 0xb8) | 0x44;
    c.r[1] = (c.r[1] & 1) | 6;
    c.r[3] = 0;
    c.r[10] &= 0x40;
    if(hard)
    {
        c.w[9] = (c.w[9] & 3) | 0xc0;
        c.w[10] = 0;
        c.w[11] = 8;
        c.w[14] = (c.w[14] & 0xc0) | 0x30;
    }
}

void Scc::update()
{
    bool on = false;
    for(auto &c : ch_)
    {
        int mode = c.w[1] & 0x18;
        on |= ((c.w[1] & 2) && c.txint) || ((mode == 8 || mode == 0x10) && c.rxint);
    }
    if(on != on_) { on_ = on; irq_(on); }
}

/* Channel A is ch_[1]; the pending bits live in its RR3, the modified
 * vector in channel B's RR2. */
void Scc::set(Channel &c, bool rx)
{
    bool a = &c == &ch_[1], hi = c.w[9] & 0x10;
    if(rx)
    {
        c.rxint = c.rxsvc = true;
        ch_[1].r[3] |= a ? 0x20 : 4;
        ch_[0].r[2] = a ? (hi ? 0x30 : 0x0c) : (hi ? 0x20 : 4);
    }
    else
    {
        c.txint = true;
        if(c.rxsvc) return;
        c.txsvc = true;
        ch_[0].r[2] = a ? (hi ? 0x10 : 8) : 0;
        if(c.w[1] & 2) ch_[1].r[3] |= a ? 0x10 : 2;
    }
    update();
}

void Scc::clear(Channel &c, bool rx)
{
    bool a = &c == &ch_[1];
    (rx ? c.rxint : c.txint) = false;
    (rx ? c.rxsvc : c.txsvc) = false;
    ch_[0].r[2] = c.w[9] & 0x10 ? 0x60 : 6;
    ch_[1].r[3] &= ~(rx ? (a ? 0x20 : 4) : (a ? 0x10 : 2));
    if(rx ? c.txint : c.rxint) set(c, !rx);
    update();
}

u32 Scc::read(u32 a)
{
    Channel &c = ch_[a >> 1 & 1];
    if(a & 4)
    {
        c.r[0] &= ~1;
        clear(c, true);
        return c.rx;
    }
    u8 v = c.r[c.reg];
    c.reg = 0;
    return v;
}

void Scc::write(u32 a, u8 v)
{
    Channel &c = ch_[a >> 1 & 1];
    if(a & 4)
    {
        c.txint = false;
        update();
        if((c.w[5] & 8) && (c.w[14] & 0x10)) { c.r[0] |= 1; c.rx = v; set(c, true); }   /* loopback */
        c.r[0] |= 4;
        c.r[1] |= 1;
        set(c, false);
        return;
    }
    int reg = c.reg, next = 0;
    switch(reg)
    {
        case 0:
            next = v & 7;
            if((v & 0x38) == 0x08) next |= 8;
            if((v & 0x38) == 0x28) clear(c, false);
            if((v & 0x38) == 0x38)
            {
                if(c.rxsvc) { c.rxsvc = false; if(c.txint) set(c, false); }
                else c.txsvc = false;
                update();
            }
            break;
        case 9:
            c.w[9] = v & 0x3f;
            if(v >> 6 == 1) { reset(ch_[0], false); update(); return; }
            if(v >> 6 == 2) { reset(ch_[1], false); update(); return; }
            if(v >> 6 == 3) { reset(ch_[0], true); reset(ch_[1], true); update(); return; }
            break;
        default:
            c.w[reg] = v;
            if(reg == 3 && (v & 0x10)) c.r[0] |= 0x10;
            if(reg == 4) c.r[1] |= 1;
            if(reg == 12 || reg == 13) c.r[reg] = v;
            break;
    }
    c.reg = next;
}

}  // namespace q800
