/* Ported to MacPhoenix in 2026 from QEMU 11.1, hw/misc/mos6522.c, whose notice is: */
/*
 * QEMU MOS6522 VIA emulation
 *
 * Copyright (c) 2004-2007 Fabrice Bellard
 * Copyright (c) 2007 Jocelyn Mayer
 * Copyright (c) 2018 Mark Cave-Ayland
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

enum { CA2 = 0, CA1 = 1, SR = 2, CB2 = 3, CB1 = 4, T2 = 5, T1 = 6 };   /* IFR bits */
enum { rB, rA, rDIRB, rDIRA, rT1CL, rT1CH, rT1LL, rT1LH, rT2CL, rT2CH, rSR, rACR, rPCR, rIFR, rIER, rANH };

struct Via
{
    static const i64 FREQ = 783360;
    u8 a = 0, b = 0, dira = 0, dirb = 0xff, sr = 0, acr = 0, pcr = 0, ifr = 0, ier = 0, lines = 0;
    struct Timer { u32 latch = 0xffff, counter = 0xffff; i64 load = 0, next = NEVER; } t[2];

    bool irq() const { return ifr & ier & 0x7f; }

    u32 count(int i, i64 now) const
    {
        const Timer &ti = t[i];
        i64 d = muldiv(now - ti.load, FREQ, SECOND);
        if(i == 1 || d <= (i64)ti.counter + 1)
            return (u32)(ti.counter - d) & 0xffff;
        return (u32)(ti.latch - (d - (ti.counter + 1)) % (ti.latch + 2)) & 0xffff;
    }
    void update(int i, i64 from, i64 now)
    {
        Timer &ti = t[i];
        i64 d = muldiv(now - ti.load, FREQ, SECOND), n;
        u32 c = d <= (i64)ti.counter + 1 ? (u32)(ti.counter - d) & 0xffff
                                         : (u32)(ti.latch - (d - (ti.counter + 1)) % (ti.latch + 2)) & 0xffff;
        n = c == 0xffff ? d + ti.latch + 1 : c == 0 ? d + ti.latch + 2 : d + c;
        ti.next = std::max(muldiv(n, SECOND, FREQ) + ti.load, from + 1);
    }
    i64 due() const   /* when a timer interrupt must be raised */
    {
        i64 when = NEVER;
        if((ier & 1 << T1) && (acr & 0xc0) == 0x40) when = t[0].next;
        if(ier & 1 << T2) when = std::min(when, t[1].next);
        return when;
    }
    void expire(i64 now)
    {
        for(int i = 0; i < 2; i++)
            if(now >= t[i].next)
            {
                update(i, now, now);
                ifr |= i ? 1 << T2 : 1 << T1;
            }
    }
    /* An edge-triggered input (or the shift register's interrupt). */
    void line(int n, bool level)
    {
        bool last = lines >> n & 1;
        if(n == SR) { ifr |= 1 << SR; return; }
        if(level == last) return;
        bool positive = n == CA2 ? pcr & 4 : n == CA1 ? pcr & 1 : n == CB2 ? pcr & 0x40 : pcr & 0x10;
        if(level == positive) ifr |= 1 << n;
        lines = level ? lines | 1 << n : lines & ~(1 << n);
    }
    u32 read(int reg, i64 now)
    {
        expire(now);
        switch(reg)
        {
            case rB: ack_b(); return b;
            case rA: case rANH: ack_a(); return a;
            case rDIRB: return dirb;
            case rDIRA: return dira;
            case rT1CL: ifr &= ~(1 << T1); return count(0, now) & 0xff;
            case rT1CH: return count(0, now) >> 8;
            case rT1LL: return t[0].latch & 0xff;
            case rT1LH: return t[0].latch >> 8;
            case rT2CL: ifr &= ~(1 << T2); return count(1, now) & 0xff;
            case rT2CH: return count(1, now) >> 8;
            case rSR: ifr &= ~(1 << SR); return sr;
            case rACR: return acr;
            case rPCR: return pcr;
            case rIFR: return ifr | (irq() ? 0x80 : 0);
            default: return ier | 0x80;
        }
    }
    void write(int reg, u8 v, i64 now)
    {
        switch(reg)
        {
            case rB: b = (b & ~dirb) | (v & dirb); ack_b(); break;
            case rA: case rANH: a = (a & ~dira) | (v & dira); ack_a(); break;
            case rDIRB: dirb = v; break;
            case rDIRA: dira = v; break;
            case rT1CL: case rT1LL: t[0].latch = (t[0].latch & 0xff00) | v; update(0, now, now); break;
            case rT1CH:
                t[0].latch = (t[0].latch & 0xff) | v << 8;
                ifr &= ~(1 << T1);
                load(0, now);
                break;
            case rT1LH:
                t[0].latch = (t[0].latch & 0xff) | v << 8;
                ifr &= ~(1 << T1);
                update(0, now, now);
                break;
            case rT2CL: t[1].latch = (t[1].latch & 0xff00) | v; break;
            case rT2CH:
                t[1].latch = (t[1].latch & 0xff) | v << 8;
                ifr &= ~(1 << T2);
                load(1, now);
                break;
            case rSR: sr = v; break;
            case rACR: acr = v; update(0, now, now); break;
            case rPCR: pcr = v; break;
            case rIFR: ifr &= ~v; break;
            case rIER:
                if(v & 0x80) ier |= v & 0x7f; else ier &= ~v;
                update(0, now, now);
                update(1, now, now);
                break;
        }
    }

private:
    void ack_b() { if(!(pcr & 0x20)) ifr &= ~(1 << CB2); ifr &= ~(1 << CB1); }
    void ack_a() { if(!(pcr & 0x02)) ifr &= ~(1 << CA2); ifr &= ~(1 << CA1); }
    void load(int i, i64 now) { t[i].load = now; t[i].counter = t[i].latch; update(i, now, now); }
};

}  // namespace q800
