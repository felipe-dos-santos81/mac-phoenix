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
#include "adb.h"

namespace q800 {

int Adb::device(bool mouse, u8 *obuf, const u8 *buf, int len)
{
    int &address = mouse ? mouse_ : keyboard_;
    int &handler = mouse ? mouse_handler_ : kbd_handler_;
    int reg = buf[0] & 3;
    if((buf[0] & 15) == 1)                                   /* flush */
    {
        if(mouse) pointer_.flush();
        else keys_.clear();
        return 0;
    }
    if((buf[0] & 12) == 8 && reg == 3 && len == 3)           /* listen r3 */
    {
        if(buf[2] == 0xff) return 0;                         /* self test */
        address = buf[1] & 15;
        if(buf[2] != 0xfe && buf[2] != 0xfd && buf[2] != 0 && buf[2] <= (mouse ? 2 : 3))
            handler = buf[2];
        return 0;
    }
    if((buf[0] & 12) != 12) return 0;
    switch(reg)                                              /* talk */
    {
        case 0:
            if(mouse) return pointer_.poll(obuf);
            if(keys_.empty()) return 0;
            obuf[0] = keys_.front();
            obuf[1] = (obuf[0] & 0x7f) == 0x7f ? obuf[0] : 0xff;   /* power is two bytes */
            keys_.erase(keys_.begin());
            return 2;
        case 2:
            if(mouse) return 0;
            obuf[0] = 0;
            obuf[1] = 7;
            return 2;
        case 3:
            obuf[0] = address;
            obuf[1] = handler;
            return 2;
    }
    return 0;
}

int Adb::request(u8 *obuf, const u8 *buf, int len)
{
    timeout_ = pollreply_ = false;
    if((buf[0] & 15) == 0)                                   /* bus reset */
    {
        keyboard_ = 2;
        mouse_ = 3;
        kbd_handler_ = 1;
        mouse_handler_ = 2;
        keys_.clear();
        return 0;
    }
    pending_ = (keys_.empty() ? 0 : 1 << keyboard_) | (pointer_.has_data() ? 1 << mouse_ : 0);
    int address = buf[0] >> 4, n = 0;
    if(address == keyboard_) n = device(false, obuf, buf, len);
    else if(address == mouse_) n = device(true, obuf, buf, len);
    if(!n) timeout_ = true;
    return n;
}

void Adb::autopoll()
{
    blocked_ = true;                                     /* until the reply has been read */
    if(in_size_ > 0 && in_index_ == 0)
        via_.sr = out_[0];                              /* an unread reply */
    else
    {
        in_index_ = out_index_ = 0;
        int n = 0;
        u8 cmd = 0;
        for(int i = 0; i < 2 && !n; i++)
        {
            int address = poll_index_ ? mouse_ : keyboard_;
            cmd = address << 4 | 12;
            if(mask_ >> address & 1) n = request(in_, &cmd, 1);
            if(!n) poll_index_ ^= 1;
        }
        if(n) pollreply_ = true;
        else
        {
            cmd = autopoll_cmd_;
            in_[0] = in_[1] = 0xff;
            n = 2;
        }
        via_.sr = cmd;
        in_size_ = n;
    }
    via_.b &= ~8;
    ready();
}

void Adb::send(int state, u8 data)
{
    if(state == 3)                                           /* idle */
    {
        via_.b |= 8;
        unblock();
        return;
    }
    if(state == 0)                                           /* new command */
    {
        blocked_ = true;
        if(pollreply_) via_.b &= ~8;                    /* an autopoll reply is waiting */
        else
        {
            via_.b |= 8;
            out_index_ = 0;
            out_[out_index_++] = data;
        }
    }
    else
    {
        via_.b |= 8;
        if(out_index_ < (int)sizeof out_) out_[out_index_++] = data;
    }
    ready();

    u8 cmd = out_[0];
    if(out_index_ != ((cmd & 12) == 8 && (cmd & 3) >= 2 ? 3 : 1)) return;
    in_size_ = request(in_, out_, out_index_);
    in_index_ = 0;
    if(timeout_)
    {
        in_[0] = in_[1] = 0xff;
        in_size_ = 2;
    }
    if((cmd & 12) == 12)
    {
        autopoll_cmd_ = cmd;
        mask_ = 1 << (cmd >> 4);
    }
}

void Adb::receive(int state)
{
    auto &b = via_.b;
    if(state == 0) { b |= 8; return; }
    if(state == 3) { b |= 8; unblock(); return; }
    bool low;                                                /* vADBInt asserted */
    u8 data = 0xff;
    int i = in_index_;
    if(i < 2) data = in_[i];
    if(i == 0) low = timeout_;
    else if(i == 1) low = pending_ & ~(1 << (autopoll_cmd_ >> 4));   /* service request */
    else if(i < in_size_) { data = in_[i]; low = false; }
    else
    {
        low = true;
        if(i == in_size_) data = timeout_ ? 0xff : 0;
        else { timeout_ = pollreply_ = false; unblock(); }
    }
    if(i <= in_size_ || i < 2) in_index_++;
    b = low ? b & ~8 : b | 8;
    via_.sr = data;
    ready();
}

}  // namespace q800
