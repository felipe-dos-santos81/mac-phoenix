/* Ported to MacPhoenix in 2026 from QEMU 11.1, hw/block/swim.c, whose notice is: */
/*
 * QEMU Macintosh floppy disk controller emulator (SWIM)
 *
 * Copyright (c) 2014-2018 Laurent Vivier <laurent@vivier.eu>
 *
 * This work is licensed under the terms of the GNU GPL, version 2.  See
 * the COPYING file in the top-level directory.
 *
 * Only the basic support: it allows to switch from IWM (Integrated WOZ
 * Machine) mode to the SWIM mode and makes the linux driver happy.
 */
#pragma once
#include "defs.h"

namespace q800 {

/* Floppy controller with no drive. */
class Swim
{
public:
    u32 access(int reg, bool write, u8 v)
    {
        if(!ism_)
        {
            int latch = reg >> 1 & 7;
            latches_ = reg & 1 ? latches_ | 1 << latch : latches_ & ~(1 << latch);
            int r = (latches_ & 0xc0) >> 5 | (latches_ & 0x10) >> 4;
            if(!write) return r == 0 ? 0xff : 0;
            if(r == 6)                                           /* bit 6: 1, 0, 1, 1 switches to SWIM */
            {
                bool bit = v & 0x40;
                if(bit == (sw_ != 1)) sw_++;
                if(sw_ == 4) { ism_ = true; mode_ |= 0x40; sw_ = 0; }
            }
            return 0;
        }
        if(!write)
            switch(reg)
            {
                case 11: v = pram_[pram_idx_]; pram_idx_ = (pram_idx_ + 1) & 15; return v;
                case 12: return phase_;
                case 15: return 8;                               /* no drive: its sense lines float high */
                default: return 0;
            }
        switch(reg)
        {
            case 3: pram_[pram_idx_] = v; pram_idx_ = (pram_idx_ + 1) & 15; break;
            case 4: phase_ = v; break;
            case 6:
                mode_ &= ~v;
                pram_idx_ = 0;
                if(!(mode_ & 0x40)) { ism_ = false; latches_ = 0; }
                break;
            case 7: mode_ |= v; break;
        }
        return 0;
    }

private:
    bool ism_ = false;
    int sw_ = 0, pram_idx_ = 0;
    u8 latches_ = 0, phase_ = 0, mode_ = 0, pram_[16] = {};
};

}  // namespace q800
