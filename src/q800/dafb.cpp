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
#include "dafb.h"
#include <cstring>

namespace q800 {

struct Mode { u8 ctrl1, ctrl2; int depth, width, height, stride, offset; };
static const Mode MODES[] = {
    { 0x00, 0x1e, 1, 640, 480, 0x400, 0x1000 }, { 0x00, 0x0e, 2, 640, 480, 0x400, 0x1000 },
    { 0x00, 0x06, 4, 640, 480, 0x400, 0x1000 }, { 0x00, 0x02, 8, 640, 480, 0x400, 0x1000 },
    { 0x00, 0xff, 24, 640, 480, 0x1000, 0x1000 },
    { 0xd0, 0x0e, 1, 800, 600, 0x340, 0xe00 }, { 0xd0, 0x06, 2, 800, 600, 0x340, 0xe00 },
    { 0xd0, 0x02, 4, 800, 600, 0x340, 0xe00 }, { 0xd0, 0x00, 8, 800, 600, 0x340, 0xe00 },
    { 0x40, 0x00, 24, 800, 600, 0xd00, 0xe00 },
};

Dafb::Dafb(Clock clock, Line irq) : clock_(std::move(clock)), irq_(std::move(irq)), vram_(VRAM_SIZE)
{
    for(int i = 0; i < 256; i++) palette_[i * 3] = palette_[i * 3 + 1] = palette_[i * 3 + 2] = 255 - i;
    r_[2] = 0xd0;
    r_[3] = 0x700;
}

int Dafb::width() const { return MODES[mode_].width; }
int Dafb::height() const { return MODES[mode_].height; }

void Dafb::run(i64 now)
{
    if(now < vbl_) return;
    r_[0x108 / 4] |= 4;
    update_irq();
    vbl_ = (now + VBL_NS) / VBL_NS * VBL_NS;
}

u32 Dafb::read(u32 a)
{
    if(a == 0x1c)                                            /* monitor sense: VGA, 7/5 extended */
        return (~r_[7] & 6) ? (~r_[7] & 7) | 6 : 0;
    if(a >= 0x210 && a <= 0x213)
    {
        u8 v = palette_[palette_index_];
        palette_index_ = (palette_index_ + 1) % 768;
        return v;
    }
    return r_[a / 4];
}

void Dafb::write(u32 a, u32 v)
{
    if(a >= 0x210 && a <= 0x213)
    {
        palette_[palette_index_] = v;
        palette_index_ = (palette_index_ + 1) % 768;
        return;
    }
    switch(a)
    {
        case 0x104:
            r_[a / 4] = v;
            vbl_ = v & 4 ? (clock_() + VBL_NS) / VBL_NS * VBL_NS : NEVER;
            update_irq();
            return;
        case 0x10c: r_[0x108 / 4] &= ~4; update_irq(); return;
        case 0x200: palette_index_ = (v & 0xff) * 3; return;
    }
    r_[a / 4] = v;
    if(a >= 8 && a < 16 && v)
        for(int i = 0; i < (int)(sizeof MODES / sizeof *MODES); i++)
            if(MODES[i].ctrl1 == (r_[2] & 0xff) && MODES[i].ctrl2 == (r_[3] & 0xff)) { mode_ = i; break; }
}

bool Dafb::frame(Frame &f)
{
    const Mode &m = MODES[mode_];
    size_t bytes = (size_t)m.stride * m.height;
    const u8 *from = vram_.data() + m.offset;
    if(shown_mode_ == mode_ && shown_.size() == bytes && !memcmp(shown_.data(), from, bytes) &&
       !memcmp(shown_palette_, palette_, sizeof palette_))
        return false;
    shown_mode_ = mode_;
    shown_.assign(from, from + bytes);
    memcpy(shown_palette_, palette_, sizeof palette_);
    f.width = m.width;
    f.height = m.height;
    f.pixels.resize((size_t)m.width * m.height);
    u32 lut[256];
    for(int i = 0; i < 256; i++)
        lut[i] = 0xff000000 | shown_palette_[i * 3] << 16 | shown_palette_[i * 3 + 1] << 8 | shown_palette_[i * 3 + 2];
    u32 *out = f.pixels.data();
    for(int y = 0; y < m.height; y++)
    {
        const u8 *p = shown_.data() + (size_t)y * m.stride;
        for(int x = 0; x < m.width; x++)
            if(m.depth == 24) *out++ = 0xff000000 | p[x * 4 + 1] << 16 | p[x * 4 + 2] << 8 | p[x * 4 + 3];
            else
            {
                int per = 8 / m.depth;
                *out++ = lut[p[x / per] >> ((per - 1 - x % per) * m.depth) & ((1 << m.depth) - 1)];
            }
    }
    return true;
}

}  // namespace q800
