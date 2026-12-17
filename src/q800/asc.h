/* Ported to MacPhoenix in 2026 from QEMU 11.1, hw/audio/asc.c, whose notice is: */
/*
 * QEMU Apple Sound Chip emulation
 *
 * Apple Sound Chip (ASC) 344S0063
 * Enhanced Apple Sound Chip (EASC) 343S1063
 *
 * Copyright (c) 2012-2018 Laurent Vivier <laurent@vivier.eu>
 * Copyright (c) 2022 Mark Cave-Ayland <mark.cave-ayland@ilande.co.uk>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#pragma once
#include "defs.h"
#include <mutex>
#include <vector>

namespace q800 {

/* Sound: the Enhanced Apple Sound Chip. */
class Asc
{
public:
    Asc(Clock clock, Line irq) : clock_(std::move(clock)), irq_(std::move(irq)) { out_.reserve(OUT_MAX + 4096); }
    u32 read(u32 a);
    void write(u32 a, u8 v);
    i64 due() const { return due_; }                         /* when run() is wanted */
    void run(i64 now);
    int audio(u8 *out, int pairs);                           /* any thread; see Machine::audio() */

private:
    static const i64 HZ = 22257;
    static const size_t OUT_MAX = 22257;                     /* half a second of pairs */
    struct Channel
    {
        u8 fifo[0x400] = {}, ext[0x20] = {};
        u8 status = 0, xa_val = 0, xa_flags = 0;
        int cnt = 0, w = 0, r = 0, xa_cnt = -1;
        int16_t xa_last[2] = {};
        void reset() { w = r = cnt = 0; xa_cnt = -1; status = 0; }
    } ch_[2];
    Clock clock_;
    Line irq_;
    u8 r_[0x60] = {};
    i64 due_ = NEVER, empty_ = 0, last_ = 0;
    std::mutex mutex_;                                       /* out_ */
    std::vector<u8> out_;
    u8 get(Channel &c);
    int samples(u8 *out, int max, i64 now);
};

}  // namespace q800
