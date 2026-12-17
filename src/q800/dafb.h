/* Ported to MacPhoenix in 2026 from QEMU 11.1, hw/display/macfb.c, whose notice is: */
/*
 * QEMU Motorola 680x0 Macintosh Video Card Emulation
 *                 Copyright (c) 2012-2018 Laurent Vivier
 *
 * some parts from QEMU G364 framebuffer Emulator.
 *                 Copyright (c) 2007-2011 Herve Poussineau
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 */
#pragma once
#include "defs.h"
#include "q800.h"
#include <atomic>

namespace q800 {

/* Video: DAFB, 640x480 and 800x600. */
class Dafb
{
public:
    static const u32 VRAM_SIZE = 0x400000;
    Dafb(Clock clock, Line irq);
    u32 read(u32 a);
    void write(u32 a, u32 v);
    i64 due() const { return vbl_; }
    void run(i64 now);
    bool frame(Frame &f);                                    /* any thread; see Machine::frame() */
    u8 *vram() { return vram_.data(); }
    int width() const;
    int height() const;
    int mode() const { return mode_; }

private:
    Clock clock_;
    Line irq_;
    std::vector<u8> vram_;
    u32 r_[0x400] = {};
    u8 palette_[768] = {};
    u32 palette_index_ = 0;
    i64 vbl_ = NEVER;
    std::atomic<int> mode_{8};
    std::vector<u8> shown_;
    u8 shown_palette_[768] = {};
    int shown_mode_ = -1;
    void update_irq() { irq_(r_[0x108 / 4] & r_[0x104 / 4]); }
};

}  // namespace q800
