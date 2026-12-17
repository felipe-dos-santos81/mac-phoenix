/* Ported to MacPhoenix in 2026 from QEMU 11.1, hw/net/dp8393x.c, whose notice is: */
/*
 * QEMU NS SONIC DP8393x netcard
 *
 * Copyright (c) 2008-2009 Herve Poussineau
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License as
 * published by the Free Software Foundation; either version 2 of
 * the License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program; if not, see <http://www.gnu.org/licenses/>.
 */
#include "sonic.h"
#include <cstring>

namespace q800 {

Sonic::Sonic(Clock clock, Line irq, const GuestRam &ram, std::function<void(const u8 *, size_t)> send)
    : clock_(std::move(clock)), irq_(std::move(irq)), ram_(ram), send_(std::move(send))
{
    const u8 mac[6] = { 0x08, 0x00, 0x07, 0x12, 0x34, 0x56 };
    u8 sum = 0;
    for(int i = 0; i < 6; i++)
    {
        for(int bit = 0; bit < 8; bit++) if(mac[i] >> bit & 1) prom_[i] |= 0x80 >> bit;
        sum ^= prom_[i];
    }
    prom_[7] = 0xff - sum;
    reset();
}

void Sonic::run(i64 now)
{
    if(now < timer_) return;
    timer_ = NEVER;
    r_[WT0] = r_[WT1] = 0xffff;
    r_[ISR] |= 0x80;
    update();
}

void Sonic::reset()
{
    memset(r_, 0, sizeof r_);
    r_[CR] = 0x94;                                        /* RST | STP | RXDIS */
    r_[SIREV] = 6;                                        /* silicon revision */
    r_[EOBC] = 0x2f8;
    timer_ = NEVER;
    stalled_ = false;
    rx_.clear();
    update();
}

void Sonic::read_rra()
{
    u32 p = address(r_[URRA], r_[RRP]);
    r_[CRBA0] = get(p, 0);
    r_[CRBA1] = get(p, 1);
    r_[RBWC0] = get(p, 2);
    r_[RBWC1] = get(p, 3);
    r_[RRP] += wide() * 4;
    if(r_[RRP] == r_[REA]) r_[RRP] = r_[RSA];
    if(r_[RRP] == r_[RWP]) r_[ISR] |= 0x20;      /* that was the last one */
    stalled_ = false;
}

/* A frame without FCS from the network. False: no room for it yet. */
bool Sonic::receive(const u8 *p, size_t n, bool loopback)
{
    if(!(r_[CR] & 8) || n < 14) return true;              /* receiver off: lost, as on the wire */
    u16 &rcr = r_[RCR], type = 0;
    u16 dest[3];
    for(int k = 0; k < 3; k++) dest[k] = p[k * 2] | p[k * 2 + 1] << 8;
    bool broadcast = (dest[0] & dest[1] & dest[2]) == 0xffff, group = p[0] & 1;
    if((rcr & 0x1000) && !group) {}                          /* promiscuous */
    else if((rcr & 0x800) && group) type = 0x100;
    else if((rcr & 0x2000) && broadcast) type = 0x80;
    else
    {
        bool mine = false;
        for(int i = 0; i < 16; i++) mine |= (r_[CE] >> i & 1) && !memcmp(dest, cam_[i], 6);
        if(!mine) return true;
    }
    if(stalled_)
    {
        /* Goes on once buffers were added and RBE was acknowledged. */
        if((r_[ISR] & 0x20) || r_[RRP] == r_[RWP]) return false;
        read_rra();
        update();
    }

    u32 length = (u32)n + 4, padded = (length + wide() - 1) & ~(wide() - 1);
    u32 words = address(r_[RBWC1], r_[RBWC0]), at = address(r_[CRBA1], r_[CRBA0]);
    auto next_buffer = [&] { if(r_[RRP] == r_[RWP]) stalled_ = true; else read_rra(); };
    rcr &= ~0x1cf;                                           /* the previous packet's status */
    u8 *to = ram_.at(at, padded);
    if(padded > (i64)words * 2 || !to)
    {
        r_[ISR] |= 0x10;                                   /* RBAE */
        r_[RSC] = (r_[RSC] & 0xff00) + 0x100;
        next_buffer();
        update();
        return true;
    }
    auto descriptor = [&] { return address(r_[URDA], r_[CRDA] & 0xfffe); };
    if(r_[LLFA] & 1)                                     /* at the end of the list: has it grown? */
    {
        r_[LLFA] = get(descriptor(), 5);
        if(r_[LLFA] & 1) return false;
        put(descriptor(), 6, 0);
        r_[CRDA] = r_[LLFA];
    }

    u32 crc = ~0u;
    for(size_t i = 0; i < n; i++)
    {
        crc ^= p[i];
        for(int bit = 0; bit < 8; bit++) crc = crc >> 1 ^ (crc & 1 ? 0xedb88320 : 0);
    }
    crc = ~crc;
    memcpy(to, p, n);
    for(int i = 0; i < 4; i++) to[n + i] = crc >> i * 8;
    memset(to + length, 0xff, padded - length);
    r_[TRBA0] = at;
    r_[TRBA1] = at >> 16;
    at += padded;
    words -= padded / 2;
    r_[CRBA0] = at;
    r_[CRBA1] = at >> 16;
    r_[RBWC0] = words;
    r_[RBWC1] = words >> 16;
    bool last = words < r_[EOBC];
    rcr |= type | 1 | (last ? 0x40 : 0) | (loopback ? 2 : 0);

    u32 rd = descriptor();
    put(rd, 0, rcr);
    put(rd, 1, (u16)length);
    put(rd, 2, r_[TRBA0]);
    put(rd, 3, r_[TRBA1]);
    put(rd, 4, r_[RSC]);
    r_[LLFA] = get(rd, 5);
    if(r_[LLFA] & 1)
        r_[ISR] |= 0x40;                                   /* RDE: descriptors exhausted */
    else
    {
        put(rd, 6, 0);
        r_[CRDA] = r_[LLFA];
    }
    r_[ISR] |= 0x400;                                      /* PKTRX */
    r_[RSC] = (r_[RSC] & 0xff00) | ((r_[RSC] + 1) & 0xff);
    if(last)
    {
        r_[RSC] = (r_[RSC] & 0xff00) + 0x100;      /* a new buffer: next RBA number */
        next_buffer();
    }
    update();
    return true;
}

void Sonic::transmit(bool halt)
{
    for(int packets = 0; packets < 256; packets++)
    {
        r_[TTDA] = r_[CTDA];
        u32 td = address(r_[UTDA], r_[TTDA] & 0xfffe);
        r_[TCR] = get(td, 1) & 0xf000;
        if(r_[TCR] & 0x8000) r_[ISR] |= 0x800;       /* PINT */
        r_[TPS] = get(td, 2);
        r_[TFC] = get(td, 3);
        size_t size = 0;
        for(int i = 0; i < r_[TFC]; i++)
        {
            r_[TSA0] = get(td, 4 + 3 * i);
            r_[TSA1] = get(td, 5 + 3 * i);
            r_[TFS] = get(td, 6 + 3 * i);
            const u8 *p = ram_.at(address(r_[TSA1], r_[TSA0]), r_[TFS]);
            if(!p || size + r_[TFS] > sizeof frame_) { size = 0; break; }
            memcpy(frame_ + size, p, r_[TFS]);
            size += r_[TFS];
        }
        if((r_[TCR] & 0x2000) && size > 4) size -= 4;   /* it brought its own FCS */
        if(r_[RCR] & 0x600) receive(frame_, size, true);
        else if(size >= 14) send_(frame_, size);
        r_[TCR] |= 1;                                  /* PTX */
        put(td, 0, r_[TCR] & 0xfff);
        if(halt) break;                                 /* HTX */
        r_[CTDA] = get(td, 4 + 3 * r_[TFC]);
        if(r_[CTDA] & 1) break;
    }
}

void Sonic::load_cam()
{
    while(r_[CDC] & 0x1f)
    {
        u32 p = address(r_[URRA], r_[CDP]);
        int i = get(p, 0) & 15;
        for(int k = 0; k < 3; k++) cam_[i][k] = get(p, 1 + k);
        r_[CDC]--;
        r_[CDP] += wide() * 4;
    }
    r_[CE] = get(address(r_[URRA], r_[CDP]), 0);
}

void Sonic::command(u16 c)
{
    u16 &cr = r_[CR];
    if((cr & 0x80) && !(c & 0x80)) { cr &= ~0x80; return; }
    cr |= c & 0x3be;
    if(c & 0x02)                                             /* transmit */
    {
        transmit(c & 1);
        cr &= ~2;
        r_[ISR] |= 0x200;
    }
    if(c & 0x04) cr &= ~8;
    if(c & 0x08) cr &= ~4;
    if((c & 0x90) && timer_ != NEVER)                     /* the timer stops where it is */
    {
        u32 left = timer_left();
        r_[WT0] = left;
        r_[WT1] = left >> 16;
        timer_ = NEVER;
    }
    if(c & 0x10) cr &= ~0x20;
    else if(c & 0x20) { cr &= ~0x10; timer_ = clock_() + ((i64)r_[WT1] << 16 | r_[WT0]) * 200; }
    if(c & 0x80) { timer_ = NEVER; cr = (cr & ~0x30b) | 0x84; rx_.clear(); stalled_ = false; r_[LLFA] = 0; }
    if(c & 0x100) { read_rra(); cr &= ~0x100; }
    if(c & 0x200)
    {
        load_cam();
        cr &= ~0x200;
        r_[ISR] |= 0x1000;
    }
    update();
}

u32 Sonic::read(int reg)
{
    if(reg >= CAP2 && reg <= CAP0) return r_[CR] & 0x80 ? cam_[r_[CEP] & 15][CAP0 - reg] : 0;
    if((reg == WT0 || reg == WT1) && timer_ != NEVER)
    {
        u32 left = timer_left();
        return reg == WT0 ? left & 0xffff : left >> 16;
    }
    return r_[reg];
}

void Sonic::write(int reg, u16 v)
{
    switch(reg)
    {
        case CR: command(v); return;
        case CAP2: case CAP1: case CAP0: case SIREV: case MDT: return;
        case DCR: if(r_[CR] & 0x80) r_[DCR] = v & 0xbfff; return;
        case DCR2: if(r_[CR] & 0x80) r_[DCR2] = v & 0xf017; return;
        case RCR: r_[RCR] = v & 0xffe0; return;
        case TCR: r_[TCR] = v & 0xf000; return;
        case IMR: r_[IMR] = v & 0x7fff; update(); return;
        case ISR:
            v &= r_[ISR];
            r_[ISR] &= ~v;
            update();
            return;
        case RSA: case REA: case RRP: case RWP: r_[reg] = v & (wide() == 4 ? 0xfffc : 0xfffe); return;
        case CRCT: case FAET: case MPT: r_[reg] = ~v; return;
        default: r_[reg] = v;
    }
}

}  // namespace q800
