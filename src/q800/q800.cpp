/*
 * q800.cpp - the Quadra 800's board: address decoding, interrupts and time.
 * Each device has a file of its own; all of them run on the CPU's thread.
 * Input, the screen, sound and network frames cross to the host's threads.
 * Timers follow the host's clock and are looked at after each CPU slice; a
 * STOPped CPU sleeps until the next one is due.
 *
 * Copyright (C) 2026 MacPhoenix contributors.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
/* Ported to MacPhoenix in 2026 from QEMU 11.1, hw/m68k/q800.c, whose notice is: */
/*
 * QEMU Motorla 680x0 Macintosh hardware System Emulator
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
/* Ported to MacPhoenix in 2026 from QEMU 11.1, hw/m68k/q800-glue.c, whose notice is: */
/*
 * QEMU q800 logic GLUE (General Logic Unit)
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
/* Ported to MacPhoenix in 2026 from QEMU 11.1, hw/misc/djmemc.c, whose notice is: */
/*
 * djMEMC, macintosh memory and interrupt controller
 * (Quadra 610/650/800 & Centris 610/650)
 *
 *    https://mac68k.info/wiki/display/mac68k/djMEMC+Information
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
/* Ported to MacPhoenix in 2026 from QEMU 11.1, hw/misc/iosb.c, whose notice is: */
/*
 * QEMU IOSB emulation
 *
 * Copyright (c) 2019 Laurent Vivier
 * Copyright (c) 2022 Mark Cave-Ayland
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "adb.h"
#include "asc.h"
#include "cpu_core.h"
#include "dafb.h"
#include "defs.h"
#include "esp.h"
#include "net.h"
#include "pointer.h"
#include "q800.h"
#include "rtc.h"
#include "scc.h"
#include "sonic.h"
#include "swim.h"
#include "via.h"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <mutex>
#include <sys/mman.h>
#include <unistd.h>

namespace cpu {
std::unique_ptr<Core> create_mame_68k(const Config &, GuestMemory &, Host &);   /* src/cpu/mame */
}

namespace q800 {
namespace {

const u32 ROM_BASE = 0x40800000, ROM_SIZE = 0x100000;
const u32 VRAM_BASE = 0xf9000000, DAFB_BASE = 0xf9800000;
const u32 MACHINE_ID = 0xa55a2bad;

class Quadra final : public Machine, public cpu::GuestMemory::Io, public cpu::Host
{
public:
    explicit Quadra(const Options &o) : opt_(o) {}
    ~Quadra() override
    {
        net_.reset();                         /* its thread calls sonic_ */
        if(ram_.p) munmap(ram_.p, ram_.size);
    }

    bool init(std::string *error);

    void run() override
    {
        cpu::StopReason why = core_->run();
        fprintf(stderr, "q800: stopped, reason %d, %s\n", (int)why, status().c_str());
        esp_.sync();
    }
    void stop() override { core_->request_stop(); wake_.notify_all(); }

    /* ---- host side ---- */
    void key(int code, bool down) override { post({ Event::Key, code, down }); }
    void pointer(int x, int y) override { post({ Event::Move, x, y }); }
    void button(bool down) override { post({ Event::Button, 0, down }); }
    bool tracking() override { return pointer_.page() >= 0; }
    bool frame(Frame &f) override { return dafb_.frame(f); }
    int audio(uint8_t *out, int pairs) override { return asc_.audio(out, pairs); }
    std::string status() override;

    /* ---- cpu::Host ---- */
    OpResult host_op(cpu::Core &, u32, u32) override { return OpResult::Illegal; }
    void slice_end(cpu::Core &) override;
    /* The other devices are set up again by the ROM; the network card could
     * write into the next system's memory. */
    void reset_devices(cpu::Core &) override { sonic_.reset(); }

    /* ---- cpu::GuestMemory::Io ---- */
    u32 read(u32 addr, int size) override;
    void write(u32 addr, u32 value, int size) override;

private:
    Options opt_;
    cpu::GuestMemory memory_;
    std::unique_ptr<cpu::Core> core_;
    GuestRam ram_;
    std::vector<u8> rom_;

    /* ---- time ---- */
    const std::chrono::steady_clock::time_point start_ = std::chrono::steady_clock::now();
    i64 clock() const
    {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now() - start_).count() + SECOND;
    }
    const Clock time_ = [this] { return clock(); };
    i64 vbl60_ = clock() + VBL_NS, second_ = clock() + SECOND;
    std::atomic<u32> slices_{0}, stops_{0};
    void run_timers(i64 now);
    i64 next_event() const
    {
        return std::min({ vbl60_, second_, dafb_.due(), adb_.due(), asc_.due(), sonic_.due(), via1_.due(), via2_.due() });
    }

    /* ---- interrupts ---- */
    bool scc_irq_ = false, sonic_irq_ = false, asc_irq_ = false;
    int level_ = 0;
    bool classic() const { return via1_.b & 0x40; }          /* A/UX's routing, or the ROM's */
    void update_irq();
    void nubus_irq(int n, bool level);

    /* ---- devices ---- */
    Via via1_, via2_;
    u8 last_b_ = 0;
    int timer_hack_ = 0;
    u32 djmemc_[16] = {}, iosb_[7] = { 1 };
    Rtc rtc_{ time_, [this](const u8 *p) { save_pram(p); } };
    Dafb dafb_{ time_, [this](bool on) { nubus_irq(6, on); } };
    Pointer pointer_{ time_, ram_, dafb_ };
    Adb adb_{ time_, via1_, pointer_ };
    Esp esp_{ [this](bool on) { via2_.line(CB2, !on); update_irq(); },
              [this](bool on) { via2_.line(CA2, !on); update_irq(); }, opt_.verbose };
    Asc asc_{ time_, [this](bool on) { asc_irq_ = on; via2_.line(CB1, !on); update_irq(); } };
    Scc scc_{ [this](bool on) { scc_irq_ = on; update_irq(); } };
    Swim swim_;
    Sonic sonic_{ time_, [this](bool on) { sonic_irq_ = on; if(classic()) nubus_irq(0, on); else update_irq(); }, ram_,
                  [this](const u8 *p, size_t n) { if(net_) net_->send(p, n); } };
    std::unique_ptr<Net> net_;
    u32 via1_read(int reg);
    void via1_write(int reg, u8 v);
    void calibration_hack(int reg, u8 v);
    void save_pram(const u8 *pram);

    /* ---- from the host's threads ---- */
    struct Event { enum Kind { Key, Move, Button } kind; int a, b; };
    std::mutex mutex_;                                       /* events_; have_events_ is set under it */
    std::condition_variable wake_;
    std::vector<Event> events_;
    std::atomic<bool> have_events_{false};                   /* or frames for sonic_ */
    void post(Event e)
    {
        std::lock_guard<std::mutex> l(mutex_);
        if(e.kind == Event::Move && !events_.empty() && events_.back().kind == Event::Move)
            events_.back() = e;
        else
            events_.push_back(e);
        have_events_ = true;
        wake_.notify_all();
    }
    void post_frame(const u8 *p, size_t n)
    {
        if(!sonic_.deliver(p, n)) return;
        std::lock_guard<std::mutex> l(mutex_);
        have_events_ = true;
        wake_.notify_all();
    }
    void drain_events();

    u32 io_read(u32 a, int size);
    void io_write(u32 a, u32 v, int size);
    void fault(u32 addr, bool write)
    {
        if(opt_.verbose)
            fprintf(stderr, "q800: bus error %s %08x pc %08x\n", write ? "write" : "read", addr, core_->pc());
        core_->bus_error();
    }
};

static bool slurp(const std::string &path, std::vector<u8> &out)
{
    FILE *f = fopen(path.c_str(), "rb");
    if(!f) return false;
    u8 buf[65536];
    for(size_t n; (n = fread(buf, 1, sizeof buf, f)) > 0; ) out.insert(out.end(), buf, buf + n);
    fclose(f);
    return true;
}

bool Quadra::init(std::string *error)
{
    if(!slurp(opt_.rom, rom_) || rom_.size() != ROM_SIZE)
    {
        *error = "The Quadra 800 ROM (1 MB) could not be read: " + opt_.rom;
        return false;
    }
    std::vector<u8> pram;
    if(slurp(opt_.pram, pram))
        memcpy(rtc_.pram(), pram.data(), std::min<size_t>(pram.size(), Rtc::PRAM_SIZE));
    for(size_t i = 0; i < opt_.disks.size() && i < 6; i++)
        if(!esp_.disk((int)i + 1).open(opt_.disks[i], error)) return false;

    const u32 size = (u32)opt_.ram_mb << 20;
    void *p = mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANON, -1, 0);
    if(p == MAP_FAILED)
    {
        *error = "Not enough memory";
        return false;
    }
    ram_ = { (u8 *)p, size };
    memory_.map(0, ram_.size, ram_.p);
    memory_.map(0x40000000, ROM_SIZE, rom_.data());
    memory_.map(ROM_BASE, ROM_SIZE, rom_.data());
    memory_.map(VRAM_BASE, Dafb::VRAM_SIZE, dafb_.vram());
    memory_.set_tlb_read_only(0x40000000, 0x10000000);
    memory_.set_io(this);

    /* Reset vectors: the ROM's SSP, and its entry point where it lives. */
    memcpy(ram_.p, rom_.data(), 4);
    memory_.write32(4, ROM_BASE + memory_.read32(ROM_BASE + 4));

    via1_.a = 0;
    via1_.b = 0x3c;
    via1_.dirb = 0;
    via2_.dirb = 0;
    via2_.a = 0x7f;
    last_b_ = via1_.b;

    cpu::Config config;
    config.mmu = config.bus_errors = true;
    core_ = cpu::create_mame_68k(config, memory_, *this);
    core_->reset();
    if(opt_.network)
    {
        net_ = Net::create([this](const u8 *p, size_t n) { post_frame(p, n); }, opt_.forwards);
        if(!net_) fprintf(stderr, "q800: built without libslirp: no network\n");
    }
    return true;
}

/* ------------------------------------------------------------------ */
/* Time and interrupts                                                */
/* ------------------------------------------------------------------ */

void Quadra::slice_end(cpu::Core &core)
{
    slices_.fetch_add(1, std::memory_order_relaxed);
    i64 now = clock();
    if(have_events_) drain_events();
    if(sonic_.waiting()) sonic_.drain();
    if(now >= next_event()) run_timers(now);
    if(core.stopped() && level_ == 0)
    {
        i64 wait = next_event() - clock();
        if(wait > 20000)
        {
            stops_.fetch_add(1, std::memory_order_relaxed);
            std::unique_lock<std::mutex> l(mutex_);
            if(!have_events_)
                wake_.wait_for(l, std::chrono::nanoseconds(wait));
        }
        now = clock();
        if(now >= next_event()) run_timers(now);
    }
}

void Quadra::run_timers(i64 now)
{
    if(now >= vbl60_)
    {
        via1_.line(CA1, false);
        via1_.line(CA1, true);
        vbl60_ = (now + VBL_NS) / VBL_NS * VBL_NS;
    }
    if(now >= second_)
    {
        via1_.line(CA2, false);
        via1_.line(CA2, true);
        second_ = (now + SECOND) / SECOND * SECOND;
    }
    if(now >= via1_.due()) via1_.expire(now);
    if(now >= via2_.due()) via2_.expire(now);
    dafb_.run(now);
    adb_.run(now);
    if(now >= asc_.due()) asc_.run(now);
    sonic_.run(now);
    update_irq();
}

void Quadra::update_irq()
{
    int level;
    if(classic())
        level = scc_irq_ ? 4 : via2_.irq() ? 2 : via1_.irq() ? 1 : 0;
    else
        level = via1_.irq() ? 6 : asc_irq_ ? 5 : scc_irq_ ? 4 : sonic_irq_ ? 3 : via2_.irq() ? 2 : 0;
    if(level != level_)
    {
        level_ = level;
        core_->set_irq(level);
    }
}

/* Slot interrupts: port A of VIA 2, active low, and an edge on CA1 for each. */
void Quadra::nubus_irq(int n, bool level)
{
    bool was = !(via2_.a >> n & 1);
    if(level == was) return;
    if(level)
    {
        via2_.a &= ~(1 << n);
        via2_.line(CA1, true);
        via2_.line(CA1, false);
    }
    else
    {
        via2_.a |= 1 << n;
        if((via2_.a & 0x7f) == 0x7f) via2_.line(CA1, true);
    }
    update_irq();
}

void Quadra::drain_events()
{
    std::vector<Event> events;
    {
        std::lock_guard<std::mutex> l(mutex_);
        events.swap(events_);
        have_events_ = false;
    }
    for(const Event &e : events)
        switch(e.kind)
        {
            case Event::Key: adb_.key(e.a, e.b); break;
            case Event::Move: pointer_.move(e.a, e.b); break;
            case Event::Button: pointer_.button(e.b); break;
        }
}

/* ------------------------------------------------------------------ */
/* VIA 1: the timer calibration, the clock chip, ADB                  */
/* ------------------------------------------------------------------ */

/* The ROM and A/UX time loops against VIA timer 2 and overflow on a CPU this
 * fast. QEMU's answer: spot the ROM's sequence of writes and give it a real
 * Quadra 800's results times 3, then disturb timer 2 while A/UX calibrates. */
void Quadra::calibration_hack(int reg, u8 v)
{
    const u16 dbra = 0x2a00 * 3, sccb = 0x079d * 3;
    auto calibrated = [&] { return ram_.read16(0xd00) == dbra && ram_.read16(0xd02) == sccb; };
    bool reset = reg == rPCR && v == 0x22;
    switch(timer_hack_)
    {
        case 0: if(reset) timer_hack_ = 1; break;
        case 1: if(reg == rT2CL && v == 0x0c) timer_hack_ = calibrated() ? 0 : 2; break;
        case 2: if(reg == rT2CH && v == 0x03) timer_hack_ = calibrated() ? 0 : 3; break;
        case 3:
            if(reg == rIER && v == 0x20)
            {
                memory_.write16(0xd00, dbra);
                memory_.write16(0xd02, sccb);
                timer_hack_ = 4;
            }
            break;
        case 4:
            if(reset) timer_hack_ = 1;
            if(reg == rT2CL && v == 0xf0) timer_hack_ = 5;
            break;
        case 5:
            if(reg == rT2CH && v == 0x3c) timer_hack_ = 6;
            else if((reg == rIER && v == 0x20) || reg == rT2CH) timer_hack_ = 0;
            break;
        case 6: timer_hack_ = (reg == rIER && v == 0x20) || reg == rT2CH ? 7 : 0; break;
        case 7: if(reset) timer_hack_ = 1; break;
    }
}

u32 Quadra::via1_read(int reg)
{
    i64 now = clock();
    u32 v = via1_.read(reg, now);
    if(reg == rA || reg == rANH) v = (v & ~0x56) | 0x12;     /* Quadra 800 */
    if(reg == rT2CH && timer_hack_ == 6 && (now / 1000 & 1)) v += 5;
    update_irq();
    return v;
}

void Quadra::via1_write(int reg, u8 v)
{
    u8 old_sr = via1_.sr;
    calibration_hack(reg, v);
    via1_.write(reg, v, clock());
    int state = via1_.b >> 4 & 3, old = last_b_ >> 4 & 3;
    if(reg == rB)
    {
        rtc_.update(via1_.b, last_b_, via1_.dirb);
        if(state != old)
        {
            if(via1_.acr & 0x10) adb_.send(state, via1_.sr);
            else adb_.receive(state);
        }
        if((last_b_ ^ via1_.b) & 0x40) via1_.b |= 8;         /* interrupt routing changed */
        last_b_ = via1_.b;
    }
    else if(reg == rSR && old == 0 && state == 0 && (via1_.acr & 0x10) && old_sr == 0)
        adb_.send(state, via1_.sr);                           /* straight after a bus reset */
    update_irq();
}

void Quadra::save_pram(const u8 *pram)
{
    int fd = open(opt_.pram.c_str(), O_WRONLY | O_CREAT, 0644);
    if(fd < 0) return;
    if(pwrite(fd, pram, Rtc::PRAM_SIZE, 0) != Rtc::PRAM_SIZE)
        fprintf(stderr, "q800: cannot write %s\n", opt_.pram.c_str());
    close(fd);
}

/* ------------------------------------------------------------------ */
/* Address decoding                                                   */
/* ------------------------------------------------------------------ */

u32 Quadra::read(u32 addr, int size)
{
    if(addr < 0x40000000) return 0;                          /* RAM not fitted */
    if(addr >= 0x50000000 && addr < 0x54000000) return io_read(addr & 0x3ffff, size);
    if(addr >= 0x5ffffffc && addr <= 0x5fffffff)
        return MACHINE_ID >> ((4 - size - (addr & 3)) * 8) & (size == 4 ? ~0u : (1u << size * 8) - 1);
    if(addr >= DAFB_BASE && addr < DAFB_BASE + 0x1000) return dafb_.read(addr - DAFB_BASE);
    fault(addr, false);
    return ~0u;
}

void Quadra::write(u32 addr, u32 v, int size)
{
    if(addr < 0x40000000) return;
    if(addr >= 0x50000000 && addr < 0x54000000) { io_write(addr & 0x3ffff, v, size); return; }
    if(addr >= 0x5ffffffc && addr <= 0x5fffffff) return;
    if(addr >= DAFB_BASE && addr < DAFB_BASE + 0x1000) { dafb_.write(addr - DAFB_BASE, v); return; }
    fault(addr, true);
}

u32 Quadra::io_read(u32 a, int size)
{
    if(a < 0x2000) return via1_read(a >> 9 & 15);
    if(a < 0x4000)
    {
        int reg = a >> 9 & 15;
        u32 v = via2_.read(reg, clock());
        if(reg == rIFR) v = (v & ~1) | (~via2_.lines & 1);   /* DRQ is live, not latched */
        update_irq();
        return v;
    }
    if(a >= 0x8000 && a < 0x9000)
    {
        u32 v = 0;
        for(int i = 0; i < size; i++) v = v << 8 | sonic_.prom(a + i - 0x8000);
        return v;
    }
    if(a >= 0xa000 && a < 0xa100) return sonic_.read((a & 0xff) >> 2);
    if((a & ~0x27) == 0xc000) return scc_.read(a & 7);
    if(a >= 0xe000 && a < 0x10000)
    {
        u32 r = (a - 0xe000) >> 2, v = r < 14 ? djmemc_[r] : 0;
        return size == 4 ? v : v >> ((4 - size - (a & 3)) * 8) & ((1u << size * 8) - 1);
    }
    if(a >= 0x10000 && a < 0x10100) return esp_.read(a >> 4 & 15);
    if(a >= 0x10100 && a < 0x10104) return esp_.pdma_read(size);
    if(a >= 0x14000 && a < 0x16000)
    {
        u32 v = 0;
        for(int i = 0; i < size; i++) v = v << 8 | asc_.read(a + i - 0x14000);
        return v;
    }
    if(a >= 0x18000 && a < 0x1a000)
    {
        u32 r = a - 0x18000;
        return r % 0x100 == 0 && r < 0x700 ? iosb_[r >> 8] : 0;
    }
    if(a >= 0x1e000 && a < 0x20000) return swim_.access(a >> 9 & 15, false, 0);
    fault(0x50000000 + a, false);
    return ~0u;
}

void Quadra::io_write(u32 a, u32 v, int size)
{
    if(a < 0x2000) via1_write(a >> 9 & 15, v);
    else if(a < 0x4000)
    {
        int reg = a >> 9 & 15;
        via2_.write(reg, v, clock());
        if(reg == rB && (via2_.dirb & 4) && !(via2_.b & 4))  /* power off */
        {
            fprintf(stderr, "q800: powered off by the guest\n");
            core_->request_stop();
        }
        update_irq();
    }
    else if(a >= 0x8000 && a < 0x9000) {}
    else if(a >= 0xa000 && a < 0xa100) sonic_.write((a & 0xff) >> 2, v);
    else if((a & ~0x27) == 0xc000) scc_.write(a & 7, v);
    else if(a >= 0xe000 && a < 0x10000) { if(size == 4 && a < 0xe038) djmemc_[(a - 0xe000) >> 2] = v; }
    else if(a >= 0x10000 && a < 0x10100) esp_.write(a >> 4 & 15, v);
    else if(a >= 0x10100 && a < 0x10104) esp_.pdma_write(v, size);
    else if(a >= 0x14000 && a < 0x16000)
        for(int i = 0; i < size; i++) asc_.write(a + i - 0x14000, v >> ((size - 1 - i) * 8));
    else if(a >= 0x18000 && a < 0x1a000)
    {
        u32 r = a - 0x18000;
        if(r % 0x100 == 0 && r < 0x700) iosb_[r >> 8] = v;
    }
    else if(a >= 0x1e000 && a < 0x20000) swim_.access(a >> 9 & 15, true, v);
    else fault(0x50000000 + a, true);
}

std::string Quadra::status()
{
    char buf[200];
    snprintf(buf, sizeof buf, "pc %08x sr %04x level %d slices %u sleeps %u cursor page %lld mode %d hack %d",
             core_->pc(), core_->reg(cpu::m68k::SR), level_, slices_.exchange(0), stops_.exchange(0),
             (long long)pointer_.page(), dafb_.mode(), timer_hack_);
    return buf;
}

}  // namespace

std::unique_ptr<Machine> Machine::create(const Options &o, std::string *error)
{
    auto m = std::make_unique<Quadra>(o);
    if(!m->init(error)) return nullptr;
    return m;
}

}  // namespace q800
