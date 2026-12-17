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
/* Ported to MacPhoenix in 2026 from QEMU 11.1, hw/input/adb.c, whose notice is: */
/*
 * QEMU ADB support
 *
 * Copyright (c) 2004 Fabrice Bellard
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
/* Ported to MacPhoenix in 2026 from QEMU 11.1, hw/input/adb-kbd.c, whose notice is: */
/*
 * QEMU ADB keyboard support
 *
 * Copyright (c) 2004 Fabrice Bellard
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
/* Ported to MacPhoenix in 2026 from QEMU 11.1, hw/input/adb-mouse.c, whose notice is: */
/*
 * QEMU ADB mouse support
 *
 * Copyright (c) 2004 Fabrice Bellard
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
#include "pointer.h"
#include "via.h"

namespace q800 {

/* The ADB transceiver behind VIA 1, with a keyboard and a mouse. */
class Adb
{
public:
    Adb(Clock clock, Via &via, Pointer &pointer) : clock_(std::move(clock)), via_(via), pointer_(pointer), due_(clock_() + POLL) {}
    void key(int code, bool down) { if(keys_.size() < 128) keys_.push_back((code & 0x7f) | (down ? 0 : 0x80)); }
    /* The state lines (port B, bits 4-5) changed, shifting out or in. */
    void send(int state, u8 data);
    void receive(int state);
    i64 due() const { return due_; }
    void run(i64 now)
    {
        if(now < due_) return;
        due_ = now + POLL;
        if(!blocked_) autopoll();
    }

private:
    static const i64 POLL = SECOND / 50;
    Clock clock_;
    Via &via_;
    Pointer &pointer_;
    i64 due_;
    int keyboard_ = 2, mouse_ = 3, kbd_handler_ = 1, mouse_handler_ = 2, poll_index_ = 0;
    u8 in_[9] = {}, out_[16] = {};
    int in_size_ = 0, in_index_ = 0, out_index_ = 0;
    u8 autopoll_cmd_ = 0;
    u16 mask_ = 0xffff, pending_ = 0;
    bool blocked_ = false, timeout_ = false, pollreply_ = false;
    std::vector<u8> keys_;
    void ready() { via_.line(SR, true); }
    void unblock() { blocked_ = false; due_ = clock_() + POLL; }
    int request(u8 *obuf, const u8 *buf, int len);
    int device(bool mouse, u8 *obuf, const u8 *buf, int len);
    void autopoll();
};

}  // namespace q800
