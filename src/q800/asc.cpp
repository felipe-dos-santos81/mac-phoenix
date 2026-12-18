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
#include "asc.h"
#include <cstring>

namespace q800 {

u8 Asc::get(Channel &f)
{
    u8 v = f.fifo[f.r];
    f.r = (f.r + 1) & 0x3ff;
    f.cnt--;
    f.status = f.cnt <= 0x1ff ? f.status | 1 : f.status & ~1;
    /* Half empty: time for more. Extended register 9 masks it with 1 (QEMU has it the other way round): the ROM
       sets 1 to keep the chip quiet and 0 to play, and so does A/UX, which got only the empty interrupt and
       left a gap at every refill. */
    if(f.cnt == 0x1ff && !(f.ext[9] & 1)) irq_(true);
    if(f.cnt == 0) { f.status |= 2; irq_(true); }
    return v;
}

int Asc::samples(u8 *out, int max, i64 now)
{
    int n = 0;
    if((r_[1] & 3) == 2)                                   /* four wavetable voices */
    {
        auto be = [&](int i) { return (u32)r_[i] << 24 | r_[i + 1] << 16 | r_[i + 2] << 8 | r_[i + 3]; };
        for(; n < max; n++)
        {
            u32 sum = 0;
            for(int c = 0; c < 4; c++)
            {
                int reg = 0x10 + c * 8;
                u32 phase = be(reg) + be(reg + 4);
                for(int i = 0; i < 4; i++) r_[reg + i] = phase >> (24 - i * 8);
                sum += ch_[c >> 1].fifo[0x200 * (c >> 1) + (phase >> 15 & 0x1ff)];
            }
            out[n * 2] = out[n * 2 + 1] = sum >> 2;
        }
        return n;
    }
    if((r_[1] & 3) != 1) return 0;
    for(; n < max; n++)
    {
        bool data = false, had[2] = {};
        for(int i = 0; i < 2; i++)
        {
            Channel &f = ch_[i];
            u8 v = 0x80;
            if((f.ext[8] & 0x83) == 0x82)                    /* CD-XA: 15 bytes to 28 samples */
            {
                if(f.cnt && f.xa_cnt == -1) { f.xa_flags = get(f); f.xa_cnt = 0; }
                if(f.cnt || (f.xa_cnt & 1))
                {
                    int filter = f.xa_flags >> 4 & 7;
                    int f0 = (int8_t)f.ext[0x10 + filter * 2 + 1], f1 = (int8_t)f.ext[0x10 + filter * 2];
                    int16_t d;
                    if(!(f.xa_cnt & 1)) { f.xa_val = get(f); d = (int16_t)((f.xa_val & 15) << 12); }
                    else d = (int16_t)((f.xa_val & 0xf0) << 8);
                    int t = (d >> (f.xa_flags & 15)) + ((f.xa_last[0] * f0 + f.xa_last[1] * f1 + 32) >> 6);
                    t = std::clamp(t, -32768, 32767);
                    v = (u8)(t / 256) ^ 0x80;
                    data = had[i] = true;
                    f.xa_last[1] = f.xa_last[0];
                    f.xa_last[0] = t;
                    if(++f.xa_cnt == 28) f.xa_cnt = -1;
                }
            }
            else if(f.cnt) { v = get(f); data = had[i] = true; }
            out[n * 2 + i] = v;
        }
        if(!data) break;
        /* One speaker: A/UX feeds only channel B for a mono sound. */
        if(had[0] != had[1]) out[n * 2 + !had[1]] = out[n * 2 + had[1]];
    }
    /* Mac OS leaves the engine running dry and waits for its interrupts. */
    if(!ch_[0].cnt && !ch_[1].cnt)
    {
        if(!empty_) empty_ = now;
        else if(now > empty_ + SECOND / HZ * 0x400)
        {
            ch_[0].status |= 3;
            ch_[1].status |= 3;
            empty_ = now;
            irq_(true);
        }
    }
    else
        empty_ = 0;
    return n;
}

/* The chip runs on the machine's clock; the host takes what is there. */
void Asc::run(i64 now)
{
    due_ = r_[1] & 3 ? now + 5000000 : NEVER;
    int due = (int)std::min<i64>(muldiv(now - last_, HZ, SECOND), 2048);
    if(due <= 0) return;
    last_ = now;
    u8 buf[4096];
    int n = samples(buf, due, now);
    int volume = r_[6] >> 5;
    for(int i = 0; i < n * 2; i++) buf[i] = 0x80 + (buf[i] - 0x80) * volume / 7;
    std::lock_guard<std::mutex> l(mutex_);
    if(out_.size() < OUT_MAX)
        out_.insert(out_.end(), buf, buf + n * 2);
}

int Asc::audio(uint8_t *out, int pairs)
{
    std::lock_guard<std::mutex> l(mutex_);
    int n = std::min(pairs, (int)out_.size() / 2);
    memcpy(out, out_.data(), (size_t)n * 2);
    out_.erase(out_.begin(), out_.begin() + n * 2);
    return n;
}

u32 Asc::read(u32 a)
{
    if(a < 0x800) return ch_[a >> 10].fifo[a & 0x3ff];
    if(a >= 0xf00 && a < 0xf40) return ch_[a >> 5 & 1].ext[a & 0x1f];
    if(a >= 0x860) return 0;
    if(a == 0x800) return 0xb0;                              /* EASC */
    if(a == 0x804)
    {
        u8 v = (ch_[0].status & 3) | (ch_[1].status & 3) << 2;
        ch_[0].status = ch_[1].status = 0;
        irq_(false);
        return v;
    }
    return r_[a - 0x800];
}

void Asc::write(u32 a, u8 v)
{
    auto clear = [&] { ch_[0].reset(); ch_[1].reset(); irq_(false); };
    if(a < 0x800)
    {
        Channel &f = ch_[a >> 10];
        if(r_[1] != 1) { f.fifo[a & 0x3ff] = v; return; }
        f.fifo[f.w] = v;
        f.w = (f.w + 1) & 0x3ff;
        f.cnt = std::min(f.cnt + 1, 0x400);
        f.status = f.cnt <= 0x1ff ? f.status | 1 : f.status & ~1;
        if(f.cnt == 0x3ff) { f.status |= 2; irq_(true); }
        return;
    }
    if(a >= 0xf00 && a < 0xf40) { ch_[a >> 5 & 1].ext[a & 0x1f] = v; return; }
    if(a >= 0x860) return;
    if(a == 0x801)
    {
        v &= 3;
        if(v != r_[1]) clear();
        last_ = clock_();
        due_ = v ? last_ + 5000000 : NEVER;
    }
    if(a == 0x803 && (v & 0x80)) clear();
    r_[a - 0x800] = v;
}

}  // namespace q800
