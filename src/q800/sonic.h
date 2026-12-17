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
#pragma once
#include "defs.h"
#include "frames.h"

namespace q800 {

/* Ethernet: SONIC (DP83932) and the PROM with its address. */
class Sonic
{
public:
    /* send: a frame for the network, without FCS. */
    Sonic(Clock clock, Line irq, const GuestRam &ram, std::function<void(const u8 *, size_t)> send);
    void reset();
    u32 read(int reg);
    void write(int reg, u16 v);
    u8 prom(u32 i) const { return i < sizeof prom_ ? prom_[i] : 0; }
    i64 due() const { return timer_; }
    void run(i64 now);

    /* A frame from the network, on its thread; taken by the machine's. */
    bool deliver(const u8 *p, size_t n) { return rx_.push(p, n); }
    bool waiting() const { return !rx_.empty(); }
    void drain() { while(!rx_.empty() && receive(rx_.data(), rx_.size(), false)) rx_.pop(); }

private:
    enum
    {
        CR = 0x00, DCR = 0x01, RCR = 0x02, TCR = 0x03, IMR = 0x04, ISR = 0x05, UTDA = 0x06, CTDA = 0x07,
        TPS = 0x08, TFC = 0x09, TSA0 = 0x0a, TSA1 = 0x0b, TFS = 0x0c, URDA = 0x0d, CRDA = 0x0e, CRBA0 = 0x0f,
        CRBA1 = 0x10, RBWC0 = 0x11, RBWC1 = 0x12, EOBC = 0x13, URRA = 0x14, RSA = 0x15, REA = 0x16,
        RRP = 0x17, RWP = 0x18, TRBA0 = 0x19, TRBA1 = 0x1a, LLFA = 0x1f, TTDA = 0x20, CEP = 0x21, CAP2 = 0x22,
        CAP1 = 0x23, CAP0 = 0x24, CE = 0x25, CDP = 0x26, CDC = 0x27, SIREV = 0x28, WT0 = 0x29, WT1 = 0x2a,
        RSC = 0x2b, CRCT = 0x2c, FAET = 0x2d, MPT = 0x2e, MDT = 0x2f, DCR2 = 0x3f
    };
    Clock clock_;
    Line irq_;
    const GuestRam &ram_;
    std::function<void(const u8 *, size_t)> send_;
    FrameRing rx_;
    u16 r_[64] = {};
    u16 cam_[16][3] = {};
    u8 prom_[8] = {};
    u8 frame_[FrameRing::SIZE];                              /* being sent */
    i64 timer_ = NEVER;
    bool on_ = false;
    bool stalled_ = false;                                   /* the last receive buffer is full */

    u32 wide() const { return r_[DCR] & 0x20 ? 4 : 2; }
    static u32 address(u16 high, u16 low) { return (u32)high << 16 | low; }
    /* Descriptors, in RAM only. A bad address reads as ones: end of list. */
    u16 get(u32 addr, int i) const
    {
        u32 n = wide();
        const u8 *p = ram_.at(addr + i * n, n);
        return p ? p[n - 2] << 8 | p[n - 1] : 0xffff;
    }
    void put(u32 addr, int i, u16 v)
    {
        u32 n = wide();
        if(u8 *p = ram_.at(addr + i * n, n)) { if(n == 4) p[0] = p[1] = 0; p[n - 2] = v >> 8; p[n - 1] = v; }
    }
    u32 timer_left() const { return (u32)(std::max<i64>(timer_ - clock_(), 0) / 200); }
    void update() { bool on = r_[IMR] & r_[ISR]; if(on != on_) { on_ = on; irq_(on); } }
    void command(u16 c);
    void transmit(bool halt);
    void load_cam();
    void read_rra();
    bool receive(const u8 *p, size_t n, bool loopback);
};

}  // namespace q800
