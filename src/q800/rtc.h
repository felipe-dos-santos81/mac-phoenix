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
#pragma once
#include "defs.h"

namespace q800 {

/* The clock chip with its 256 bytes of parameter RAM, on port B of VIA 1. */
class Rtc
{
public:
    static const int PRAM_SIZE = 256;
    /* save: called with the PRAM after each change. */
    Rtc(Clock clock, std::function<void(const u8 *)> save);
    u8 *pram() { return pram_; }
    void update(u8 &b, u8 last, u8 dirb);                    /* port B was written; last: what it was */

private:
    Clock clock_;
    std::function<void(const u8 *)> save_;
    u8 pram_[PRAM_SIZE] = {};
    u32 offset_ = 0;
    u8 in_ = 0, out_ = 0;
    int in_n_ = 0, out_n_ = 0, cmd_ = -1, alt_ = -1;
    bool protect_ = false;
};

}  // namespace q800
