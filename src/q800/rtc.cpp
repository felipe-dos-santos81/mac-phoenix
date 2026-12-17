/* Ported to MacPhoenix in 2026 from QEMU 11.1, hw/misc/mac_via.c, whose notice is: */
/*
 * QEMU m68k Macintosh VIA device support
 *
 * Copyright (c) 2011-2018 Laurent Vivier
 * Copyright (c) 2018 Mark Cave-Ayland
 *
 * Some parts from hw/misc/macio/cuda.c
 *
 * Copyright (c) 2004-2007 Fabrice Bellard
 * Copyright (c) 2007 Jocelyn Mayer
 *
 * some parts from linux-2.6.29, arch/m68k/include/asm/mac_via.h
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 */
#include "rtc.h"
#include <ctime>

namespace q800 {

Rtc::Rtc(Clock clock, std::function<void(const u8 *)> save) : clock_(std::move(clock)), save_(std::move(save))
{
    time_t t = time(nullptr);
    struct tm local;
    localtime_r(&t, &local);
    offset_ = (u32)(t + local.tm_gmtoff + 2082844800LL - clock_() / SECOND);
}

/* Serial clock chip: commands are seconds (0-3), test, write protect, and
 * PRAM by address (20 bytes) or by sector and offset (256 bytes). */
void Rtc::update(u8 &b, u8 last, u8 dirb)
{
    enum { SECONDS = 0, TEST = 4, PROTECT = 5, ADDR = 16, SECTOR = 48 };
    if(b & 4) return;                                        /* not selected */
    if(!(dirb & 1))
    {
        if((last & 2) && !(b & 2) && in_n_)
        {
            b = (b & ~1) | in_ >> 7;
            in_ <<= 1;
            in_n_--;
        }
        return;
    }
    if(!(last & 2) && (b & 2))
    {
        out_ = out_ << 1 | (b & 1);
        out_n_++;
    }
    if(out_n_ != 8) return;
    out_n_ = 0;
    auto reply = [&](u8 v) { in_ = v; in_n_ = 8; };

    if(cmd_ < 0)
    {
        bool rd = out_ & 0x80;
        int v = out_ & 0x7f, cmd = -1;
        if((v & 0x78) == 0x38) cmd = SECTOR + (v & 7);
        else if((v & 3) == 1)
        {
            v >>= 2;
            if((v & 0x18) == 0) cmd = SECONDS + (v & 3);
            else if(v == 0x0c && !rd) cmd = TEST;
            else if(v == 0x0d && !rd) cmd = PROTECT;
            else if((v & 0x1c) == 0x08) cmd = ADDR + 0x10 + (v & 3);
            else if((v & 0x10) == 0x10) cmd = ADDR + (v & 15);
        }
        if(cmd < 0) return;
        if(rd && cmd < 4) reply((offset_ + (u32)(clock_() / SECOND)) >> (cmd * 8));
        else if(rd && cmd < SECTOR) reply(pram_[cmd - ADDR]);
        else if(rd) cmd_ = cmd | 0x80;
        else if(cmd == PROTECT || !protect_) cmd_ = cmd;
        return;
    }
    int cmd = cmd_ & 0x7f;
    if(alt_ < 0 && cmd >= SECTOR)
    {
        int addr = out_ >> 2 & 0x1f;
        if(cmd_ & 0x80) { reply(pram_[(cmd - SECTOR) * 32 + addr]); cmd_ = -1; }
        else alt_ = addr;
        return;
    }
    if(cmd >= SECTOR) pram_[(cmd - SECTOR) * 32 + alt_] = out_;
    else if(cmd >= ADDR) pram_[cmd - ADDR] = out_;
    else if(cmd == PROTECT) protect_ = out_ & 0x80;
    else if(cmd < 4)
    {
        /* Setting the clock: kept for this run; the host's clock rules. */
        u32 now = (u32)(clock_() / SECOND), t = offset_ + now;
        t = (t & ~(0xffu << (cmd * 8))) | (u32)out_ << (cmd * 8);
        offset_ = t - now;
    }
    if(cmd >= ADDR) save_(pram_);
    cmd_ = alt_ = -1;
}

}  // namespace q800
