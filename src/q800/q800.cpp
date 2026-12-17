/*
 * q800.cpp - the Quadra 800's devices and their wiring.
 *
 * Copyright (C) 2026 MacPhoenix contributors.
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Device behaviour is ported from QEMU 11.1 (hw/m68k/q800*.c, hw/misc/
 * mac_via.c, mos6522.c, djmemc.c, iosb.c, hw/scsi/esp.c, hw/display/macfb.c,
 * hw/input/adb*.c, hw/char/escc.c, hw/audio/asc.c, hw/block/swim.c, hw/net/
 * dp8393x.c): Copyright Laurent Vivier, Mark Cave-Ayland, Fabrice Bellard,
 * Jocelyn Mayer, Paul Brook, Artyom Tarasenko, Herve Poussineau and others;
 * GPL-2.0-or-later, LGPL or MIT per file.
 *
 * One thread runs the CPU and every device; input, screen and sound cross
 * to the host under io_mutex_. Timers follow the host's clock and are looked
 * at after each CPU slice; a STOPped CPU sleeps until the next one is due.
 */
#include "q800.h"
#include "net.h"
#include "cpu_core.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <fcntl.h>
#include <deque>
#include <mutex>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

namespace cpu {
std::unique_ptr<Core> create_mame_68k(const Config &, GuestMemory &, Host &);   /* src/cpu/mame */
}

namespace q800 {
namespace {

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef int64_t i64;

const i64 NEVER = INT64_MAX;
const i64 SECOND = 1000000000;
const i64 VBL_NS = 16625800;            /* 60.15 Hz */
const u32 ROM_BASE = 0x40800000, ROM_SIZE = 0x100000;
const u32 VRAM_BASE = 0xf9000000, VRAM_SIZE = 0x400000, DAFB_BASE = 0xf9800000;
const u32 MACHINE_ID = 0xa55a2bad;

i64 muldiv(i64 a, i64 b, i64 c) { return (i64)((__int128)a * b / c); }

struct Fifo
{
    u8 data[32];
    int cap, head = 0, used = 0;
    explicit Fifo(int c) : cap(c) {}
    int room() const { return cap - used; }
    void reset() { head = used = 0; }
    void push(u8 v) { if(used < cap) { data[(head + used) % cap] = v; used++; } }
    void push(const u8 *p, int n) { while(n-- > 0) push(*p++); }
    u8 pop() { if(!used) return 0; u8 v = data[head]; head = (head + 1) % cap; used--; return v; }
    int pop(u8 *p, int n) { n = std::min(n, used); for(int i = 0; i < n; i++) { u8 v = pop(); if(p) p[i] = v; } return n; }
    u8 peek(int i) const { return data[(head + i) % cap]; }
};

/* ------------------------------------------------------------------ */
/* 6522                                                               */
/* ------------------------------------------------------------------ */

enum { CA2 = 0, CA1 = 1, SR = 2, CB2 = 3, CB1 = 4, T2 = 5, T1 = 6 };   /* IFR bits */
enum { rB, rA, rDIRB, rDIRA, rT1CL, rT1CH, rT1LL, rT1LH, rT2CL, rT2CH, rSR, rACR, rPCR, rIFR, rIER, rANH };

struct Via
{
    static const i64 FREQ = 783360;
    u8 a = 0, b = 0, dira = 0, dirb = 0xff, sr = 0, acr = 0, pcr = 0, ifr = 0, ier = 0, lines = 0;
    struct Timer { u32 latch = 0xffff, counter = 0xffff; i64 load = 0, next = NEVER; } t[2];

    bool irq() const { return ifr & ier & 0x7f; }

    u32 count(int i, i64 now) const
    {
        const Timer &ti = t[i];
        i64 d = muldiv(now - ti.load, FREQ, SECOND);
        if(i == 1 || d <= (i64)ti.counter + 1)
            return (u32)(ti.counter - d) & 0xffff;
        return (u32)(ti.latch - (d - (ti.counter + 1)) % (ti.latch + 2)) & 0xffff;
    }
    void update(int i, i64 from, i64 now)
    {
        Timer &ti = t[i];
        i64 d = muldiv(now - ti.load, FREQ, SECOND), n;
        u32 c = d <= (i64)ti.counter + 1 ? (u32)(ti.counter - d) & 0xffff
                                         : (u32)(ti.latch - (d - (ti.counter + 1)) % (ti.latch + 2)) & 0xffff;
        n = c == 0xffff ? d + ti.latch + 1 : c == 0 ? d + ti.latch + 2 : d + c;
        ti.next = std::max(muldiv(n, SECOND, FREQ) + ti.load, from + 1);
    }
    i64 due() const   /* when a timer interrupt must be raised */
    {
        i64 when = NEVER;
        if((ier & 1 << T1) && (acr & 0xc0) == 0x40) when = t[0].next;
        if(ier & 1 << T2) when = std::min(when, t[1].next);
        return when;
    }
    void expire(i64 now)
    {
        for(int i = 0; i < 2; i++)
            if(now >= t[i].next)
            {
                update(i, now, now);
                ifr |= i ? 1 << T2 : 1 << T1;
            }
    }
    /* An edge-triggered input (or the shift register's interrupt). */
    void line(int n, bool level)
    {
        bool last = lines >> n & 1;
        if(n == SR) { ifr |= 1 << SR; return; }
        if(level == last) return;
        bool positive = n == CA2 ? pcr & 4 : n == CA1 ? pcr & 1 : n == CB2 ? pcr & 0x40 : pcr & 0x10;
        if(level == positive) ifr |= 1 << n;
        lines = level ? lines | 1 << n : lines & ~(1 << n);
    }
    u32 read(int reg, i64 now)
    {
        expire(now);
        switch(reg)
        {
            case rB: ack_b(); return b;
            case rA: case rANH: ack_a(); return a;
            case rDIRB: return dirb;
            case rDIRA: return dira;
            case rT1CL: ifr &= ~(1 << T1); return count(0, now) & 0xff;
            case rT1CH: return count(0, now) >> 8;
            case rT1LL: return t[0].latch & 0xff;
            case rT1LH: return t[0].latch >> 8;
            case rT2CL: ifr &= ~(1 << T2); return count(1, now) & 0xff;
            case rT2CH: return count(1, now) >> 8;
            case rSR: ifr &= ~(1 << SR); return sr;
            case rACR: return acr;
            case rPCR: return pcr;
            case rIFR: return ifr | (irq() ? 0x80 : 0);
            default: return ier | 0x80;
        }
    }
    void write(int reg, u8 v, i64 now)
    {
        switch(reg)
        {
            case rB: b = (b & ~dirb) | (v & dirb); ack_b(); break;
            case rA: case rANH: a = (a & ~dira) | (v & dira); ack_a(); break;
            case rDIRB: dirb = v; break;
            case rDIRA: dira = v; break;
            case rT1CL: case rT1LL: t[0].latch = (t[0].latch & 0xff00) | v; update(0, now, now); break;
            case rT1CH:
                t[0].latch = (t[0].latch & 0xff) | v << 8;
                ifr &= ~(1 << T1);
                load(0, now);
                break;
            case rT1LH:
                t[0].latch = (t[0].latch & 0xff) | v << 8;
                ifr &= ~(1 << T1);
                update(0, now, now);
                break;
            case rT2CL: t[1].latch = (t[1].latch & 0xff00) | v; break;
            case rT2CH:
                t[1].latch = (t[1].latch & 0xff) | v << 8;
                ifr &= ~(1 << T2);
                load(1, now);
                break;
            case rSR: sr = v; break;
            case rACR: acr = v; update(0, now, now); break;
            case rPCR: pcr = v; break;
            case rIFR: ifr &= ~v; break;
            case rIER:
                if(v & 0x80) ier |= v & 0x7f; else ier &= ~v;
                update(0, now, now);
                update(1, now, now);
                break;
        }
    }

private:
    void ack_b() { if(!(pcr & 0x20)) ifr &= ~(1 << CB2); ifr &= ~(1 << CB1); }
    void ack_a() { if(!(pcr & 0x02)) ifr &= ~(1 << CA2); ifr &= ~(1 << CA1); }
    void load(int i, i64 now) { t[i].load = now; t[i].counter = t[i].latch; update(i, now, now); }
};

/* ------------------------------------------------------------------ */
/* The machine                                                        */
/* ------------------------------------------------------------------ */

class Quadra final : public Machine, public cpu::GuestMemory::Io, public cpu::Host
{
public:
    explicit Quadra(const Options &o) : opt_(o) {}
    ~Quadra() override
    {
        net_.reset();                         /* its thread calls post_frame() */
        for(Disk &d : disks_) if(d.fd >= 0) { fsync(d.fd); close(d.fd); }
        if(ram_) munmap(ram_, ram_size_);
    }

    bool init(std::string *error);

    void run() override
    {
        cpu::StopReason why = core_->run();
        fprintf(stderr, "q800: stopped, reason %d, %s\n", (int)why, status().c_str());
        for(Disk &d : disks_) if(d.fd >= 0) fsync(d.fd);
    }
    void stop() override { core_->request_stop(); wake_.notify_all(); }

    /* ---- host side ---- */
    void key(int code, bool down) override { post({ Event::Key, code, down }); }
    void pointer(int x, int y) override { post({ Event::Move, x, y }); }
    void button(bool down) override { post({ Event::Button, 0, down }); }
    bool tracking() override { return mouse_.page >= 0; }
    bool frame(Frame &f) override;
    int audio(uint8_t *out, int pairs) override;
    std::string status() override;

    /* ---- cpu::Host ---- */
    OpResult host_op(cpu::Core &, u32, u32) override { return OpResult::Illegal; }
    void slice_end(cpu::Core &) override;
    void reset_devices(cpu::Core &) override;

    /* ---- cpu::GuestMemory::Io ---- */
    u32 read(u32 addr, int size) override;
    void write(u32 addr, u32 value, int size) override;

private:
    Options opt_;
    cpu::GuestMemory memory_;
    std::unique_ptr<cpu::Core> core_;
    u8 *ram_ = nullptr;
    u32 ram_size_ = 0;
    std::vector<u8> rom_, vram_;

    const std::chrono::steady_clock::time_point start_ = std::chrono::steady_clock::now();
    i64 clock() const
    {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now() - start_).count() + SECOND;
    }

    /* ---- time ---- */
    i64 vbl60_ = 0, second_ = 0, dafb_vbl_ = NEVER, adb_poll_ = NEVER, sound_ = NEVER, sonic_wt_ = NEVER;
    std::atomic<u32> slices_{0}, stops_{0};
    void run_timers(i64 now);
    i64 next_event() const;

    /* ---- interrupts ---- */
    bool scc_irq_ = false, sonic_irq_ = false, asc_irq_ = false;
    int level_ = 0;
    bool classic() const { return via1_.b & 0x40; }
    void update_irq();
    void nubus_irq(int n, bool level);

    /* ---- VIA 1: RTC, PRAM, ADB ---- */
    Via via1_, via2_;
    u8 last_b_ = 0;
    u8 pram_[256] = {};
    u32 rtc_offset_ = 0;
    u8 rtc_in_ = 0, rtc_out_ = 0;
    int rtc_in_n_ = 0, rtc_out_n_ = 0, rtc_cmd_ = -1, rtc_alt_ = -1;
    bool rtc_protect_ = false;
    int timer_hack_ = 0;
    u32 via1_read(int reg);
    void via1_write(int reg, u8 v);
    void calibration_hack(int reg, u8 v);
    void rtc_update();
    void pram_save();

    struct Adb
    {
        int keyboard = 2, mouse = 3, kbd_handler = 1, mouse_handler = 2, poll_index = 0;
        u8 in[9] = {}, out[16] = {};
        int in_size = 0, in_index = 0, out_index = 0;
        u8 autopoll_cmd = 0;
        u16 mask = 0xffff, pending = 0;
        bool blocked = false, timeout = false, pollreply = false;
        std::vector<u8> keys;
    } adb_;
    void adb_ready() { via1_.line(SR, true); }
    void adb_unblock() { adb_.blocked = false; adb_poll_ = clock() + 20000000; }
    int adb_request(u8 *obuf, const u8 *buf, int len);
    int adb_device(bool mouse, u8 *obuf, const u8 *buf, int len);
    void adb_autopoll();
    void adb_send(int state, u8 data);
    void adb_receive(int state);

    /* ---- pointer ---- */
    struct Mouse
    {
        int target_x = -1, target_y = -1;          /* where the host pointer is */
        bool buttons = false, last = false;
        std::vector<u8> queue;                     /* button states not sent yet */
        i64 page = -1, scan = 0, alive = 0;        /* Toolbox low memory */
        u32 ticks = 0;
        std::vector<std::pair<u32, u32>> candidates;
        int wait = 0, last_h = 0, last_v = 0, hold = 0;
        bool far = false;
        int est_x = -1, est_y = -1, home_x = 0, home_y = 0, dx = 0, dy = 0;  /* without it */
    } mouse_;
    void mouse_find();
    bool mouse_live();
    void mouse_lose() { mouse_.page = -1; mouse_.candidates.clear(); mouse_.scan = 0; mouse_.est_x = mouse_.est_y = -1; }
    void mouse_move(int x, int y);
    bool mouse_has_data();
    int mouse_poll(u8 *obuf);

    struct Event { enum Kind { Key, Move, Button } kind; int a, b; };
    std::mutex io_mutex_;
    std::condition_variable wake_;
    std::vector<Event> events_;
    std::atomic<bool> have_events_{false};
    void post(Event e)
    {
        std::lock_guard<std::mutex> l(io_mutex_);
        if(e.kind == Event::Move && !events_.empty() && events_.back().kind == Event::Move)
            events_.back() = e;
        else
            events_.push_back(e);
        have_events_ = true;
        wake_.notify_all();
    }
    void drain_events();
    std::unique_ptr<Net> net_;
    std::vector<std::vector<u8>> frames_;     /* from the network, under io_mutex_ */
    std::deque<std::vector<u8>> rx_;          /* the same, taken by the CPU's thread */
    void post_frame(const u8 *p, size_t n)
    {
        std::lock_guard<std::mutex> l(io_mutex_);
        if(frames_.size() >= 256) return;
        frames_.emplace_back(p, p + n);
        have_events_ = true;
        wake_.notify_all();
    }

    /* ---- SCSI ---- */
    struct Esp
    {
        u8 r[16] = {}, w[16] = {};
        Fifo fifo{16}, cmd{32};
        int cdb_offset = 0, lun = 0, ti_size = 0;
        bool dma = false, tchi = false, drq = false, initiator = false, data_ready = false;
        bool device = false, request = false;
        u8 status = 0;
        u8 *buf = nullptr;
        u32 len = 0;
    } esp_;
    struct Disk { int fd = -1; u32 blocks = 0; u8 sense[2] = {}; } disks_[8], *disk_ = disks_;   /* by SCSI ID; the selected one */
    struct Request { u8 cdb[16]; std::vector<u8> data; bool delivered, to_disk; u32 lba; } req_{};
    void esp_irq(bool on);
    void esp_drq(bool on);
    void esp_update_drq();
    void esp_phase(u8 p) { esp_.r[4] = (esp_.r[4] & ~7) | p; }
    u32 esp_tc() const { return esp_.r[0] | esp_.r[1] << 8 | esp_.r[14] << 16; }
    void esp_set_tc(u32 v);
    void esp_push(u8 v) { esp_.fifo.push(v); esp_update_drq(); }
    void esp_push(const u8 *p, int n) { esp_.fifo.push(p, n); esp_update_drq(); }
    int esp_pop(u8 *p, int n) { n = esp_.fifo.pop(p, n); esp_update_drq(); return n; }
    void esp_fifo_to_cmd(int max = 16);
    void esp_soft_reset();
    void esp_reset();
    bool esp_select();
    void esp_do_cmd();
    void esp_ti_check();
    void esp_do_dma();
    void esp_do_nodma();
    void esp_xfer() { if(esp_.dma) esp_do_dma(); else esp_do_nodma(); }
    void esp_complete(u8 status);
    void esp_transfer(u32 len);
    void esp_run(u8 cmd);
    u32 esp_read(int reg);
    void esp_write(int reg, u8 v);
    u32 esp_pdma_read(int size);
    void esp_pdma_write(u32 v, int size);
    int scsi_start(const u8 *cdb, int len);
    void scsi_continue();
    int scsi_fail(u8 key, u8 asc) { disk_->sense[0] = key; disk_->sense[1] = asc; esp_complete(2); return 0; }
    int mode_sense(std::vector<u8> &out);

    /* ---- video ---- */
    u32 dafb_[0x400] = {};
    u8 palette_[768] = {};
    u32 palette_index_ = 0;
    std::atomic<int> mode_{8};
    std::vector<u8> shown_;
    u8 shown_palette_[768] = {};
    int shown_mode_ = -1;
    u32 dafb_read(u32 a);
    void dafb_write(u32 a, u32 v);
    void dafb_update_irq() { nubus_irq(6, dafb_[0x108 / 4] & dafb_[0x104 / 4]); }

    /* ---- sound ---- */
    struct AscFifo
    {
        u8 fifo[0x400] = {}, ext[0x20] = {};
        u8 status = 0, xa_val = 0, xa_flags = 0;
        int cnt = 0, w = 0, r = 0, xa_cnt = -1;
        int16_t xa_last[2] = {};
        void reset() { w = r = cnt = 0; xa_cnt = -1; status = 0; }
    } asc_fifo_[2];
    u8 asc_[0x60] = {};
    i64 asc_empty_ = 0, asc_last_ = 0;
    std::vector<u8> sound_out_;
    void asc_irq(bool on);
    u8 asc_get(AscFifo &f);
    int asc_samples(u8 *out, int max, i64 now);
    void asc_run(i64 now);
    u32 asc_read(u32 a);
    void asc_write(u32 a, u8 v);

    /* ---- serial, floppy, Ethernet, the rest ---- */
    struct SccChannel { u8 w[16] = {}, r[16] = {}; int reg = 0; u8 rx = 0; bool rxint = false, txint = false, rxsvc = false, txsvc = false; } scc_[2];
    void scc_reset(SccChannel &c, bool hard);
    void scc_update();
    void scc_set(SccChannel &c, bool rx);
    void scc_clear(SccChannel &c, bool rx);
    u32 scc_read(u32 a);
    void scc_write(u32 a, u8 v);
    struct { bool ism = false; int sw = 0, pram_idx = 0; u8 latches = 0, phase = 0, mode = 0, pram[16] = {}; } swim_;
    u32 swim_access(int reg, bool write, u8 v);
    u16 sonic_[64] = {};
    u16 cam_[16][3] = {};
    u8 prom_[8] = {};
    u32 sonic_wide() const { return sonic_[1] & 0x20 ? 4 : 2; }
    /* Descriptors, in RAM only. A bad address reads as ones: end of list. */
    u16 sonic_get(u32 addr, int i)
    {
        u32 n = sonic_wide();
        const u8 *p = ram(addr + i * n, n);
        return p ? p[n - 2] << 8 | p[n - 1] : 0xffff;
    }
    void sonic_put(u32 addr, int i, u16 v)
    {
        u32 n = sonic_wide();
        if(u8 *p = ram(addr + i * n, n)) { if(n == 4) p[0] = p[1] = 0; p[n - 2] = v >> 8; p[n - 1] = v; }
    }
    u32 sonic_timer() const { return (u32)(std::max<i64>(sonic_wt_ - clock(), 0) / 200); }
    void sonic_reset();
    void sonic_update() { bool on = sonic_[4] & sonic_[5]; if(on != sonic_irq_) { sonic_irq_ = on; if(classic()) nubus_irq(0, on); else update_irq(); } }
    void sonic_command(u16 c);
    void sonic_read_rra();
    u32 sonic_read(int reg);
    void sonic_write(int reg, u16 v);
    bool sonic_stalled_ = false;              /* the last receive buffer is full */
    u8 *ram(u32 addr, size_t n) { return addr < ram_size_ && n <= ram_size_ - addr ? ram_ + addr : nullptr; }
    bool sonic_receive(const u8 *p, size_t n, bool loopback);
    void sonic_drain();
    u32 djmemc_[16] = {}, iosb_[7] = { 1 };

    u32 io_read(u32 a, int size);
    void io_write(u32 a, u32 v, int size);
    void fault(u32 addr, bool write)
    {
        if(opt_.verbose)
            fprintf(stderr, "q800: bus error %s %08x pc %08x\n", write ? "write" : "read", addr, core_->pc());
        core_->bus_error();
    }
    u16 ram16(u32 a) const { return a + 2 <= ram_size_ ? ram_[a] << 8 | ram_[a + 1] : 0; }
    u32 ram32(u32 a) const { return (u32)ram16(a) << 16 | ram16(a + 2); }
};

/* ------------------------------------------------------------------ */
/* Start                                                              */
/* ------------------------------------------------------------------ */

struct Mode { u8 ctrl1, ctrl2; int depth, width, height, stride, offset; };
const Mode MODES[] = {
    { 0x00, 0x1e, 1, 640, 480, 0x400, 0x1000 }, { 0x00, 0x0e, 2, 640, 480, 0x400, 0x1000 },
    { 0x00, 0x06, 4, 640, 480, 0x400, 0x1000 }, { 0x00, 0x02, 8, 640, 480, 0x400, 0x1000 },
    { 0x00, 0xff, 24, 640, 480, 0x1000, 0x1000 },
    { 0xd0, 0x0e, 1, 800, 600, 0x340, 0xe00 }, { 0xd0, 0x06, 2, 800, 600, 0x340, 0xe00 },
    { 0xd0, 0x02, 4, 800, 600, 0x340, 0xe00 }, { 0xd0, 0x00, 8, 800, 600, 0x340, 0xe00 },
    { 0x40, 0x00, 24, 800, 600, 0xd00, 0xe00 },
};

bool Quadra::init(std::string *error)
{
    auto slurp = [](const std::string &path, std::vector<u8> &out) {
        FILE *f = fopen(path.c_str(), "rb");
        if(!f) return false;
        u8 buf[65536];
        for(size_t n; (n = fread(buf, 1, sizeof buf, f)) > 0; ) out.insert(out.end(), buf, buf + n);
        fclose(f);
        return true;
    };
    if(!slurp(opt_.rom, rom_) || rom_.size() != ROM_SIZE)
    {
        *error = "The Quadra 800 ROM (1 MB) could not be read: " + opt_.rom;
        return false;
    }
    std::vector<u8> pram;
    if(slurp(opt_.pram, pram))
        memcpy(pram_, pram.data(), std::min<size_t>(pram.size(), sizeof pram_));
    for(size_t i = 0; i < opt_.disks.size() && i < 6; i++)
    {
        const std::string &path = opt_.disks[i];
        Disk &d = disks_[i + 1];
        d.fd = open(path.c_str(), O_RDWR);
        struct stat st;
        if(d.fd < 0 || fstat(d.fd, &st) || st.st_size < 512)
        {
            *error = "The disk image could not be opened for writing: " + path;
            return false;
        }
        /* Two machines on one disk would destroy its file system. */
        struct flock lock = {};
        lock.l_type = F_WRLCK;
        lock.l_whence = SEEK_SET;
        if(fcntl(d.fd, F_SETLK, &lock))
        {
            *error = "The disk image is in use by another copy of this application: " + path;
            return false;
        }
        d.blocks = (u32)(st.st_size / 512);
    }

    ram_size_ = (u32)opt_.ram_mb << 20;
    ram_ = (u8 *)mmap(nullptr, ram_size_, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANON, -1, 0);
    if(ram_ == MAP_FAILED)
    {
        ram_ = nullptr;
        *error = "Not enough memory";
        return false;
    }
    vram_.resize(VRAM_SIZE);
    memory_.map(0, ram_size_, ram_);
    memory_.map(0x40000000, ROM_SIZE, rom_.data());
    memory_.map(ROM_BASE, ROM_SIZE, rom_.data());
    memory_.map(VRAM_BASE, VRAM_SIZE, vram_.data());
    memory_.set_tlb_read_only(0x40000000, 0x10000000);
    memory_.set_io(this);

    /* Reset vectors: the ROM's SSP, and its entry point where it lives. */
    memcpy(ram_, rom_.data(), 4);
    memory_.write32(4, ROM_BASE + memory_.read32(ROM_BASE + 4));

    via1_.a = 0;
    via1_.b = 0x3c;
    via1_.dirb = 0;
    via2_.dirb = 0;
    via2_.a = 0x7f;
    last_b_ = via1_.b;
    for(int i = 0; i < 256; i++) palette_[i * 3] = palette_[i * 3 + 1] = palette_[i * 3 + 2] = 255 - i;
    dafb_[2] = 0xd0;
    dafb_[3] = 0x700;
    esp_reset();
    for(auto &c : scc_) c.r[0] |= 4;

    time_t t = time(nullptr);
    struct tm local;
    localtime_r(&t, &local);
    rtc_offset_ = (u32)(t + local.tm_gmtoff + 2082844800LL - clock() / SECOND);

    const u8 mac[6] = { 0x08, 0x00, 0x07, 0x12, 0x34, 0x56 };
    u8 sum = 0;
    for(int i = 0; i < 6; i++)
    {
        for(int bit = 0; bit < 8; bit++) if(mac[i] >> bit & 1) prom_[i] |= 0x80 >> bit;
        sum ^= prom_[i];
    }
    prom_[7] = 0xff - sum;
    sonic_reset();

    i64 now = clock();
    vbl60_ = now + VBL_NS;
    second_ = now + SECOND;
    adb_poll_ = now + 20000000;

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

/* The other devices are set up again by the ROM; the network card could
 * write into the next system's memory. */
void Quadra::reset_devices(cpu::Core &)
{
    sonic_reset();
}

void Quadra::slice_end(cpu::Core &core)
{
    slices_.fetch_add(1, std::memory_order_relaxed);
    i64 now = clock();
    if(have_events_) drain_events();
    if(!rx_.empty()) sonic_drain();
    if(now >= next_event()) run_timers(now);
    if(core.stopped() && level_ == 0)
    {
        i64 wait = next_event() - clock();
        if(wait > 20000)
        {
            stops_.fetch_add(1, std::memory_order_relaxed);
            std::unique_lock<std::mutex> l(io_mutex_);
            if(!have_events_)
                wake_.wait_for(l, std::chrono::nanoseconds(wait));
        }
        now = clock();
        if(now >= next_event()) run_timers(now);
    }
}

i64 Quadra::next_event() const
{
    return std::min({ vbl60_, second_, dafb_vbl_, adb_poll_, sound_, sonic_wt_, via1_.due(), via2_.due() });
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
    if(now >= dafb_vbl_)
    {
        dafb_[0x108 / 4] |= 4;
        dafb_update_irq();
        dafb_vbl_ = (now + VBL_NS) / VBL_NS * VBL_NS;
    }
    if(now >= adb_poll_)
    {
        adb_poll_ = now + 20000000;
        if(!adb_.blocked) adb_autopoll();
    }
    if(now >= sound_) asc_run(now);
    if(now >= sonic_wt_)
    {
        sonic_wt_ = NEVER;
        sonic_[0x29] = sonic_[0x2a] = 0xffff;
        sonic_[5] |= 0x80;
        sonic_update();
    }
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

/* ------------------------------------------------------------------ */
/* VIA 1: the timer calibration, clock chip, PRAM                     */
/* ------------------------------------------------------------------ */

/* The ROM and A/UX time loops against VIA timer 2 and overflow on a CPU this
 * fast. QEMU's answer: spot the ROM's sequence of writes and give it a real
 * Quadra 800's results times 3, then disturb timer 2 while A/UX calibrates. */
void Quadra::calibration_hack(int reg, u8 v)
{
    const u16 dbra = 0x2a00 * 3, sccb = 0x079d * 3;
    auto calibrated = [&] { return ram16(0xd00) == dbra && ram16(0xd02) == sccb; };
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
        rtc_update();
        if(state != old)
        {
            if(via1_.acr & 0x10) adb_send(state, via1_.sr);
            else adb_receive(state);
        }
        if((last_b_ ^ via1_.b) & 0x40) via1_.b |= 8;         /* interrupt routing changed */
        last_b_ = via1_.b;
    }
    else if(reg == rSR && old == 0 && state == 0 && (via1_.acr & 0x10) && old_sr == 0)
        adb_send(state, via1_.sr);                           /* straight after a bus reset */
    update_irq();
}

void Quadra::pram_save()
{
    int fd = open(opt_.pram.c_str(), O_WRONLY | O_CREAT, 0644);
    if(fd < 0) return;
    if(pwrite(fd, pram_, sizeof pram_, 0) != (ssize_t)sizeof pram_)
        fprintf(stderr, "q800: cannot write %s\n", opt_.pram.c_str());
    close(fd);
}

/* Serial clock chip: commands are seconds (0-3), test, write protect, and
 * PRAM by address (20 bytes) or by sector and offset (256 bytes). */
void Quadra::rtc_update()
{
    enum { SECONDS = 0, TEST = 4, PROTECT = 5, ADDR = 16, SECTOR = 48 };
    u8 b = via1_.b;
    if(b & 4) return;                                        /* not selected */
    if(!(via1_.dirb & 1))
    {
        if((last_b_ & 2) && !(b & 2) && rtc_in_n_)
        {
            via1_.b = (b & ~1) | rtc_in_ >> 7;
            rtc_in_ <<= 1;
            rtc_in_n_--;
        }
        return;
    }
    if(!(last_b_ & 2) && (b & 2))
    {
        rtc_out_ = rtc_out_ << 1 | (b & 1);
        rtc_out_n_++;
    }
    if(rtc_out_n_ != 8) return;
    rtc_out_n_ = 0;
    auto reply = [&](u8 v) { rtc_in_ = v; rtc_in_n_ = 8; };

    if(rtc_cmd_ < 0)
    {
        bool rd = rtc_out_ & 0x80;
        int v = rtc_out_ & 0x7f, cmd = -1;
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
        if(rd && cmd < 4) reply((rtc_offset_ + (u32)(clock() / SECOND)) >> (cmd * 8));
        else if(rd && cmd < SECTOR) reply(pram_[cmd - ADDR]);
        else if(rd) rtc_cmd_ = cmd | 0x80;
        else if(cmd == PROTECT || !rtc_protect_) rtc_cmd_ = cmd;
        return;
    }
    int cmd = rtc_cmd_ & 0x7f;
    if(rtc_alt_ < 0 && cmd >= SECTOR)
    {
        int addr = rtc_out_ >> 2 & 0x1f;
        if(rtc_cmd_ & 0x80) { reply(pram_[(cmd - SECTOR) * 32 + addr]); rtc_cmd_ = -1; }
        else rtc_alt_ = addr;
        return;
    }
    if(cmd >= SECTOR) pram_[(cmd - SECTOR) * 32 + rtc_alt_] = rtc_out_;
    else if(cmd >= ADDR) pram_[cmd - ADDR] = rtc_out_;
    else if(cmd == PROTECT) rtc_protect_ = rtc_out_ & 0x80;
    else if(cmd < 4)
    {
        /* Setting the clock: kept for this run; the host's clock rules. */
        u32 now = (u32)(clock() / SECOND), t = rtc_offset_ + now;
        t = (t & ~(0xffu << (cmd * 8))) | (u32)rtc_out_ << (cmd * 8);
        rtc_offset_ = t - now;
    }
    if(cmd >= ADDR) pram_save();
    rtc_cmd_ = rtc_alt_ = -1;
}

/* ------------------------------------------------------------------ */
/* ADB                                                                */
/* ------------------------------------------------------------------ */

int Quadra::adb_device(bool mouse, u8 *obuf, const u8 *buf, int len)
{
    int &address = mouse ? adb_.mouse : adb_.keyboard;
    int &handler = mouse ? adb_.mouse_handler : adb_.kbd_handler;
    int reg = buf[0] & 3;
    if((buf[0] & 15) == 1)                                   /* flush */
    {
        if(mouse) { mouse_.queue.clear(); mouse_.buttons = mouse_.last; mouse_.dx = mouse_.dy = mouse_.home_x = mouse_.home_y = 0; mouse_.est_x = mouse_.est_y = -1; }
        else adb_.keys.clear();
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
            if(mouse) return mouse_poll(obuf);
            if(adb_.keys.empty()) return 0;
            obuf[0] = adb_.keys.front();
            obuf[1] = (obuf[0] & 0x7f) == 0x7f ? obuf[0] : 0xff;   /* power is two bytes */
            adb_.keys.erase(adb_.keys.begin());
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

int Quadra::adb_request(u8 *obuf, const u8 *buf, int len)
{
    adb_.timeout = adb_.pollreply = false;
    if((buf[0] & 15) == 0)                                   /* bus reset */
    {
        adb_.keyboard = 2;
        adb_.mouse = 3;
        adb_.kbd_handler = 1;
        adb_.mouse_handler = 2;
        adb_.keys.clear();
        return 0;
    }
    adb_.pending = (adb_.keys.empty() ? 0 : 1 << adb_.keyboard) | (mouse_has_data() ? 1 << adb_.mouse : 0);
    int address = buf[0] >> 4, n = 0;
    if(address == adb_.keyboard) n = adb_device(false, obuf, buf, len);
    else if(address == adb_.mouse) n = adb_device(true, obuf, buf, len);
    if(!n) adb_.timeout = true;
    return n;
}

void Quadra::adb_autopoll()
{
    adb_.blocked = true;                                     /* until the reply has been read */
    if(adb_.in_size > 0 && adb_.in_index == 0)
        via1_.sr = adb_.out[0];                              /* an unread reply */
    else
    {
        adb_.in_index = adb_.out_index = 0;
        int n = 0;
        u8 cmd = 0;
        for(int i = 0; i < 2 && !n; i++)
        {
            int address = adb_.poll_index ? adb_.mouse : adb_.keyboard;
            cmd = address << 4 | 12;
            if(adb_.mask >> address & 1) n = adb_request(adb_.in, &cmd, 1);
            if(!n) adb_.poll_index ^= 1;
        }
        if(n) adb_.pollreply = true;
        else
        {
            cmd = adb_.autopoll_cmd;
            adb_.in[0] = adb_.in[1] = 0xff;
            n = 2;
        }
        via1_.sr = cmd;
        adb_.in_size = n;
    }
    via1_.b &= ~8;
    adb_ready();
}

void Quadra::adb_send(int state, u8 data)
{
    if(state == 3)                                           /* idle */
    {
        via1_.b |= 8;
        adb_unblock();
        return;
    }
    if(state == 0)                                           /* new command */
    {
        adb_.blocked = true;
        if(adb_.pollreply) via1_.b &= ~8;                    /* an autopoll reply is waiting */
        else
        {
            via1_.b |= 8;
            adb_.out_index = 0;
            adb_.out[adb_.out_index++] = data;
        }
    }
    else
    {
        via1_.b |= 8;
        if(adb_.out_index < (int)sizeof adb_.out) adb_.out[adb_.out_index++] = data;
    }
    adb_ready();

    u8 cmd = adb_.out[0];
    if(adb_.out_index != ((cmd & 12) == 8 && (cmd & 3) >= 2 ? 3 : 1)) return;
    adb_.in_size = adb_request(adb_.in, adb_.out, adb_.out_index);
    adb_.in_index = 0;
    if(adb_.timeout)
    {
        adb_.in[0] = adb_.in[1] = 0xff;
        adb_.in_size = 2;
    }
    if((cmd & 12) == 12)
    {
        adb_.autopoll_cmd = cmd;
        adb_.mask = 1 << (cmd >> 4);
    }
}

void Quadra::adb_receive(int state)
{
    auto &b = via1_.b;
    if(state == 0) { b |= 8; return; }
    if(state == 3) { b |= 8; adb_unblock(); return; }
    bool low;                                                /* vADBInt asserted */
    u8 data = 0xff;
    int i = adb_.in_index;
    if(i < 2) data = adb_.in[i];
    if(i == 0) low = adb_.timeout;
    else if(i == 1) low = adb_.pending & ~(1 << (adb_.autopoll_cmd >> 4));   /* service request */
    else if(i < adb_.in_size) { data = adb_.in[i]; low = false; }
    else
    {
        low = true;
        if(i == adb_.in_size) data = adb_.timeout ? 0xff : 0;
        else { adb_.timeout = adb_.pollreply = false; adb_unblock(); }
    }
    if(i <= adb_.in_size || i < 2) adb_.in_index++;
    b = low ? b & ~8 : b | 8;
    via1_.sr = data;
    adb_ready();
}

/* ------------------------------------------------------------------ */
/* An absolute pointer on a relative mouse                            */
/* ------------------------------------------------------------------ */

/*
 * The host pointer is never captured. While the Mac Toolbox runs, its cursor
 * position (MTemp) is in its low-memory page; every poll steers towards the
 * host pointer from there, so nothing drifts, and a click waits until the
 * cursor has arrived. Without a Toolbox the cursor is tracked blind and
 * pinned to an edge to synchronize. SCALE is relative units per pixel with
 * Mouse Tracking "Very Slow".
 */
const int MOUSE_SCALE = 119, MOUSE_STEP = 63, MOUSE_EDGE = 4;

static int clamp(int v, int lo, int hi) { return std::min(std::max(v, lo), hi); }

bool Quadra::mouse_live()
{
    /* Ticks stand still in the page of a Toolbox that is gone. */
    u32 t = ram32((u32)mouse_.page + 0x16a);
    i64 now = clock();
    if(t != mouse_.ticks) { mouse_.ticks = t; mouse_.alive = now; return true; }
    return now - mouse_.alive < SECOND;
}

void Quadra::mouse_find()
{
    const Mode &m = MODES[mode_];
    auto is_page = [&](u32 p) {
        return ram32(p + 0x2ae) == ROM_BASE && ram32(p + 0x834) == 0 &&
               ram16(p + 0x838) == m.height && ram16(p + 0x83a) == m.width;
    };
    i64 now = clock();
    if(mouse_.page >= 0)
    {
        if(is_page((u32)mouse_.page) && mouse_live()) return;
        mouse_lose();
    }
    if(now - mouse_.scan < SECOND / 10) return;
    for(auto &c : mouse_.candidates)
        if(is_page(c.first) && ram32(c.first + 0x16a) != c.second)
        {
            mouse_.page = c.first;
            mouse_.ticks = ram32(c.first + 0x16a);
            mouse_.alive = now;
            mouse_.wait = 0;
            return;
        }
    if(!mouse_.candidates.empty() && now - mouse_.scan < SECOND) return;
    mouse_.scan = now;
    mouse_.candidates.clear();
    for(u32 p = 0; p < ram_size_ && mouse_.candidates.size() < 8; p += 4096)
        if(is_page(p)) mouse_.candidates.push_back({ p, ram32(p + 0x16a) });
}

void Quadra::mouse_move(int x, int y)
{
    mouse_find();
    mouse_.target_x = x;
    mouse_.target_y = y;
    if(mouse_.page >= 0) { mouse_.home_x = mouse_.home_y = mouse_.dx = mouse_.dy = 0; return; }
    const Mode &m = MODES[mode_];
    auto axis = [](int target, int size, int &est, int &acc, int &home) {
        if(est < 0 || target < MOUSE_EDGE)
        {
            home = -((est < 0 ? size : est) + 64) * 4 / 3;
            acc = est = 0;
        }
        else if(target >= size - MOUSE_EDGE)
        {
            home = (size - 1 - est + 64) * 4 / 3;
            acc = 0;
            est = size - 1;
        }
        acc += target * MOUSE_SCALE / 100 - est * MOUSE_SCALE / 100;
        est = target;
    };
    axis(x, m.width, mouse_.est_x, mouse_.dx, mouse_.home_x);
    axis(y, m.height, mouse_.est_y, mouse_.dy, mouse_.home_y);
}

bool Quadra::mouse_has_data()
{
    Mouse &m = mouse_;
    if(m.page >= 0 && m.target_x >= 0 &&
       (ram16((u32)m.page + 0x828) != m.target_y || ram16((u32)m.page + 0x82a) != m.target_x))
        return true;
    return !m.queue.empty() || m.dx || m.dy || m.home_x || m.home_y;
}

int Quadra::mouse_poll(u8 *obuf)
{
    Mouse &m = mouse_;
    int dx = 0, dy = 0;
    while(!m.queue.empty() && m.queue[0] == m.last) m.queue.erase(m.queue.begin());
    bool button = m.queue.empty() ? m.buttons : m.queue[0];

    if(m.target_x >= 0 && m.page < 0) mouse_find();
    if(m.page >= 0 && !mouse_live()) mouse_lose();
    if(m.page >= 0 && m.target_x >= 0)
    {
        int v = (int16_t)ram16((u32)m.page + 0x828), h = (int16_t)ram16((u32)m.page + 0x82a);
        int ex = m.target_x - h, ey = m.target_y - v;
        m.far = abs(ex) + abs(ey) > 2;
        if(m.wait > 0 && h == m.last_h && v == m.last_v)
            m.wait--;                                        /* the last step is still on its way */
        else
        {
            dx = ex * MOUSE_SCALE / 100;
            dy = ey * MOUSE_SCALE / 100;
            if(ex && !dx) dx = ex > 0 ? 1 : -1;
            if(ey && !dy) dy = ey > 0 ? 1 : -1;
            int sum = abs(dx) + abs(dy);
            if(sum > MOUSE_STEP) { dx = dx * MOUSE_STEP / sum; dy = dy * MOUSE_STEP / sum; }
            m.wait = dx || dy ? 3 : 0;
            m.last_h = h;
            m.last_v = v;
        }
        if(button != m.last && m.far && m.hold < 50) { button = m.last; m.hold++; }
        else m.hold = 0;
    }
    else if(m.home_x || m.home_y)
    {
        dx = clamp(m.home_x, -63, 63);
        dy = clamp(m.home_y, -63, 63);
        m.home_x -= dx;
        m.home_y -= dy;
    }
    else
    {
        dx = m.dx;
        dy = m.dy;
        int sum = abs(dx) + abs(dy);
        if(sum > MOUSE_STEP) { dx = dx * MOUSE_STEP / sum; dy = dy * MOUSE_STEP / sum; }
        m.dx -= dx;
        m.dy -= dy;
    }
    if(button == m.last && !dx && !dy) return 0;
    m.last = button;
    if(!m.queue.empty() && m.queue[0] == button) m.queue.erase(m.queue.begin());
    obuf[0] = (dy & 0x7f) | (button ? 0 : 0x80);
    obuf[1] = (dx & 0x7f) | 0x80;
    return 2;
}

void Quadra::drain_events()
{
    std::vector<Event> events;
    {
        std::lock_guard<std::mutex> l(io_mutex_);
        events.swap(events_);
        for(auto &f : frames_) if(rx_.size() < 256) rx_.push_back(std::move(f));
        frames_.clear();
        have_events_ = false;
    }
    for(const Event &e : events)
        switch(e.kind)
        {
            case Event::Key:
                if(adb_.keys.size() < 128) adb_.keys.push_back((e.a & 0x7f) | (e.b ? 0 : 0x80));
                break;
            case Event::Move: mouse_move(e.a, e.b); break;
            case Event::Button:
                mouse_.buttons = e.b;
                if(mouse_.queue.size() < 4) mouse_.queue.push_back(e.b);
                else mouse_.queue.back() = e.b;
                break;
        }
}

/* ------------------------------------------------------------------ */
/* NCR 53C96 and its disk                                             */
/* ------------------------------------------------------------------ */

enum { DO_ = 0, DI = 1, CD = 2, ST = 3, MO = 6, MI = 7 };          /* phases, RSTAT bits 0-2 */
enum { FC = 0x08, BS = 0x10, DC = 0x20, RST = 0x80 };              /* RINTR */
enum { TI = 0x10, ICCS = 0x11, MSGACC = 0x12, PAD = 0x18, SEL = 0x41, SELATN = 0x42, SELATNS = 0x43, DMA = 0x80 };
enum { STAT_TC = 0x10, STAT_INT = 0x80 };

void Quadra::esp_irq(bool on)
{
    esp_.r[4] = on ? esp_.r[4] | STAT_INT : esp_.r[4] & ~STAT_INT;
    via2_.line(CB2, !on);
    update_irq();
}

void Quadra::esp_drq(bool on)
{
    esp_.drq = on;
    via2_.line(CA2, !on);
    update_irq();
}

void Quadra::esp_update_drq()
{
    int phase = esp_.r[4] & 7;
    if(phase == 4 || phase == 5) return;
    bool out = phase == MO || phase == CD || phase == DO_;
    bool on = esp_.dma && (out ? esp_.fifo.room() : esp_.fifo.used) >= 2;
    if(on != esp_.drq) esp_drq(on);
}

void Quadra::esp_set_tc(u32 v)
{
    if(esp_tc() && !v) esp_.r[4] |= STAT_TC;
    esp_.r[0] = v;
    esp_.r[1] = v >> 8;
    esp_.r[14] = v >> 16;
}

void Quadra::esp_fifo_to_cmd(int max)
{
    u8 buf[16];
    int n = esp_pop(buf, std::min(max, esp_.fifo.used));
    esp_.cmd.push(buf, std::min(n, esp_.cmd.room()));
}

void Quadra::esp_reset()
{
    memset(esp_.r, 0, sizeof esp_.r);
    memset(esp_.w, 0, sizeof esp_.w);
    esp_.tchi = esp_.dma = esp_.initiator = false;
    esp_.ti_size = 0;
    esp_.len = 0;
    esp_.fifo.reset();
    esp_.cmd.reset();
    esp_.r[8] = 7;
}

void Quadra::esp_soft_reset()
{
    via2_.line(CB2, true);
    via2_.line(CA2, true);
    esp_.drq = false;
    esp_reset();
    update_irq();
}

bool Quadra::esp_select()
{
    esp_.ti_size = 0;
    esp_.r[6] = 0;
    esp_.request = false;
    disk_ = &disks_[esp_.w[4] & 7];
    esp_.device = disk_->fd >= 0;
    if(!esp_.device)
    {
        esp_.r[4] = 0;
        esp_.initiator = false;
        esp_.r[5] = DC;
        esp_irq(true);
        return false;
    }
    esp_.initiator = true;
    return true;
}

static int cdb_length(u8 op) { return op < 0x20 ? 6 : op < 0x60 ? 10 : op >= 0xa0 && op < 0xc0 ? 12 : op >= 0x80 && op < 0xa0 ? 16 : 6; }

void Quadra::esp_do_cmd()
{
    /* Message bytes, then the command block. */
    if(esp_.cdb_offset)
    {
        esp_.lun = esp_.cmd.pop() & 7;
        esp_.cdb_offset--;
        esp_.cmd.pop(nullptr, std::min(esp_.cdb_offset, esp_.cmd.used));
        esp_.cdb_offset = 0;
    }
    u8 cdb[32] = {};
    int n = esp_.cmd.pop(cdb, esp_.cmd.used);
    if(!n || !esp_.device) return;
    esp_.cmd.reset();
    esp_.data_ready = false;
    esp_.request = true;
    int len = scsi_start(cdb, n);
    esp_.ti_size = len;
    if(len)
    {
        esp_phase(len > 0 ? DI : DO_);
        scsi_continue();
    }
}

void Quadra::esp_ti_check()
{
    if(esp_tc() == 0 && esp_.fifo.used < 2)
    {
        esp_.r[5] |= BS;
        esp_irq(true);
    }
}

void Quadra::esp_do_dma()
{
    Esp &s = esp_;
    u32 len = esp_tc();
    u8 cmd = s.r[3];
    switch(s.r[4] & 7)
    {
        case MO:
        {
            int before = s.cmd.used;
            esp_fifo_to_cmd();
            s.cdb_offset += s.cmd.used - before;
            if(cmd == (SELATN | DMA) && s.cmd.used >= 1)
            {
                esp_phase(CD);
                s.r[6] = 4;
                s.cdb_offset = 1;
                if(s.cmd.used > 1) esp_do_dma();
            }
            else if(cmd == (SELATNS | DMA) && s.cmd.used == 1)
            {
                s.r[6] = 1;
                s.cdb_offset = 1;
                s.r[5] |= BS | FC;
                esp_irq(true);
            }
            else if(cmd == (TI | DMA) && esp_tc() == 0)
            {
                esp_phase(CD);
                s.r[3] = 0;
                s.r[5] |= BS;
                esp_irq(true);
            }
            break;
        }
        case CD:
            esp_fifo_to_cmd();
            s.ti_size = 0;
            if(esp_tc() == 0) esp_do_cmd();
            break;
        case DO_:
            if(!s.request || (s.len == 0 && esp_tc())) return;
            if(cmd == (TI | DMA))
                len = esp_pop(s.buf, std::min(s.len, 16u));
            else if(cmd == (PAD | DMA))
            {
                len = std::min({ len, s.len, (u32)s.fifo.room() });
                memset(s.buf, 0, len);
            }
            else
                len = 0;
            s.buf += len;
            s.len -= len;
            s.ti_size += len;
            if(s.len == 0 && s.fifo.used < 2) { scsi_continue(); return; }
            esp_ti_check();
            break;
        case DI:
            if(!s.request || (s.len == 0 && esp_tc())) return;
            len = std::min({ len, s.len, (u32)s.fifo.room() });
            if(cmd == (TI | DMA) || cmd == (PAD | DMA))
            {
                const u8 *from = s.buf;
                s.buf += len;
                s.len -= len;
                s.ti_size -= len;
                if(cmd == (TI | DMA)) esp_push(from, len);
                esp_set_tc(esp_tc() - len);
            }
            if((s.len == 0 && s.ti_size == 0 && esp_tc()) || (s.len == 0 && s.fifo.used < 2)) { scsi_continue(); return; }
            esp_ti_check();
            break;
        case ST:
            if(cmd == (ICCS | DMA))
            {
                if(!len) break;
                esp_push(s.status);
                esp_set_tc(esp_tc() - 1);
                esp_phase(MI);
                if(esp_tc()) esp_do_dma();
            }
            else if(s.fifo.used < 2)
            {
                s.r[5] |= BS;
                esp_irq(true);
            }
            break;
        case MI:
            if(cmd == (ICCS | DMA) && len)
            {
                esp_push(0);
                esp_set_tc(esp_tc() - 1);
                s.r[5] |= FC;
                esp_irq(true);
            }
            break;
    }
}

void Quadra::esp_do_nodma()
{
    Esp &s = esp_;
    u8 cmd = s.r[3];
    switch(s.r[4] & 7)
    {
        case MO:
            if(cmd == SELATN)
            {
                esp_fifo_to_cmd();
                if(s.cmd.used >= 1)
                {
                    esp_phase(CD);
                    s.r[6] = 4;
                    s.cdb_offset = 1;
                    if(s.cmd.used > 1) esp_do_nodma();
                }
            }
            else if(cmd == SELATNS)
            {
                esp_fifo_to_cmd(1);
                if(s.cmd.used >= 1)
                {
                    s.r[6] = 1;
                    s.cdb_offset = 1;
                    s.r[5] |= BS | FC;
                    esp_irq(true);
                }
            }
            else if(cmd == TI)
            {
                esp_fifo_to_cmd();
                s.cdb_offset = s.cmd.used;
                esp_phase(CD);
                s.r[3] = 0;
                s.r[5] |= BS;
                esp_irq(true);
            }
            break;
        case CD:
        {
            int n = s.fifo.used;
            if(cmd == TI || cmd == (SEL | DMA) || cmd == (SELATN | DMA))
            {
                esp_fifo_to_cmd();
                bool ready = s.cmd.used > s.cdb_offset && s.cmd.used >= cdb_length(s.cmd.peek(s.cdb_offset));
                if(ready) esp_do_cmd();
                else if(cmd == TI && n) { s.r[5] |= BS; esp_irq(true); }
            }
            else if(cmd == SEL || cmd == SELATN)
            {
                esp_fifo_to_cmd();
                esp_do_cmd();
            }
            break;
        }
        case DI:
            if(!s.request || s.len == 0) return;
            if(!s.fifo.used)
            {
                u8 v = *s.buf++;
                s.len--;
                s.ti_size--;
                esp_push(v);
            }
            if(s.len == 0) { scsi_continue(); return; }
            if(cmd != TI) return;
            s.r[5] |= BS;
            esp_irq(true);
            break;
        case ST:
            if(cmd == ICCS)
            {
                esp_push(s.status);
                esp_phase(MI);
                esp_do_nodma();
            }
            break;
        case MI:
            if(cmd == ICCS)
            {
                esp_push(0);
                s.r[5] |= FC;
                esp_irq(true);
            }
            break;
    }
}

void Quadra::esp_complete(u8 status)
{
    Esp &s = esp_;
    s.len = 0;
    s.status = status;
    s.ti_size = 0;
    switch(s.r[3] & 0x7f)
    {
        case SEL: case SELATN: s.r[5] |= BS | FC; s.r[6] = 4; break;
        case TI: s.r[3] = 0; break;
    }
    esp_phase(ST);
    s.r[5] |= BS;
    s.request = s.device = false;
    esp_irq(true);
}

void Quadra::esp_transfer(u32 len)
{
    Esp &s = esp_;
    s.len = len;
    s.buf = req_.data.data();
    if(!s.data_ready)
    {
        s.data_ready = true;
        switch(s.r[3] & 0x7f)
        {
            case SEL: case SELATN: s.r[5] |= BS | FC; s.r[6] = 4; esp_irq(true); break;
            case SELATNS: s.r[5] |= BS; s.r[6] = 1; esp_irq(true); break;
            case TI: s.r[3] = 0; s.r[5] |= BS; esp_irq(true); break;
        }
    }
    if(s.r[3] == (TI | DMA)) { esp_ti_check(); esp_do_dma(); }
    else if(s.r[3] == TI) esp_do_nodma();
}

void Quadra::esp_run(u8 cmd)
{
    Esp &s = esp_;
    s.dma = cmd & DMA;
    if(s.dma)
    {
        u32 n = s.w[0] | s.w[1] << 8 | s.w[14] << 16;
        esp_set_tc(n ? n : 0x10000);
    }
    switch(cmd & 0x7f)
    {
        case 0x01: s.fifo.reset(); break;
        case 0x02: esp_soft_reset(); break;
        case 0x03:
            s.request = s.device = false;
            if(!(s.w[8] & 0x40)) { s.r[5] |= RST; esp_irq(true); }
            break;
        case TI:
            esp_xfer();
            if(!s.dma && (s.r[4] & 7) == DO_ && s.request && s.len)
            {
                u32 n = esp_pop(s.buf, std::min(s.len, 16u));
                s.buf += n;
                s.len -= n;
                s.ti_size += n;
                if(s.len == 0) { scsi_continue(); break; }
                s.r[5] |= BS;
                esp_irq(true);
            }
            break;
        case ICCS: case PAD: esp_xfer(); break;
        case MSGACC:
            s.initiator = false;
            s.r[5] |= DC;
            s.r[6] = s.r[7] = 0;
            esp_irq(true);
            break;
        case SEL:
            if(esp_select()) { esp_phase(CD); s.cdb_offset = 0; esp_xfer(); }
            break;
        case SELATN:
            if(esp_select()) { esp_phase(MO); esp_xfer(); }
            break;
        case SELATNS:
            if(esp_select()) { esp_phase(MO); s.cdb_offset = 0; esp_xfer(); }
            break;
        case 0x44: s.r[5] = 0; break;
        case 0x45: s.r[5] = 0; esp_irq(true); break;
    }
}

u32 Quadra::esp_read(int reg)
{
    Esp &s = esp_;
    switch(reg)
    {
        case 2: s.r[2] = s.fifo.pop(); esp_update_drq(); return s.r[2];
        case 5:
        {
            u8 v = s.r[5];
            s.r[5] = 0;
            esp_irq(false);
            s.r[4] &= STAT_TC | 7;
            return v;
        }
        case 7: return s.fifo.used;
        case 14: return s.tchi ? s.r[14] : 4;                /* chip id until written */
        default: return s.r[reg];
    }
}

void Quadra::esp_write(int reg, u8 v)
{
    Esp &s = esp_;
    switch(reg)
    {
        case 14: s.tchi = true; /* fall through */
        case 0: case 1: s.r[4] &= ~STAT_TC; break;
        case 2:
            if(s.fifo.room()) esp_push(v);
            esp_do_nodma();
            break;
        case 3:
        {
            s.r[3] = v;
            int group = v >> 4 & 7;
            if(group != 0 && group != (s.initiator ? 1 : 4)) { s.r[4] |= 0x40; esp_irq(true); }
            else esp_run(v);
            break;
        }
        case 8: case 11: case 12: case 13: case 15: s.r[reg] = v; break;
    }
    s.w[reg] = v;
}

u32 Quadra::esp_pdma_read(int size)
{
    if(size == 4) { u32 hi = esp_pdma_read(2); return hi << 16 | esp_pdma_read(2); }
    u32 v = 0;
    for(int i = 0; i < size; i++) { v = v << 8 | esp_.fifo.pop(); esp_update_drq(); }
    esp_do_dma();
    return v;
}

void Quadra::esp_pdma_write(u32 v, int size)
{
    if(size == 4) { esp_pdma_write(v >> 16, 2); esp_pdma_write(v & 0xffff, 2); return; }
    for(int i = size - 1; i >= 0; i--)
    {
        u32 tc = esp_tc();
        esp_push(v >> (i * 8));
        if(tc && esp_.drq) esp_set_tc(tc - 1);
    }
    esp_do_dma();
}

int Quadra::mode_sense(std::vector<u8> &out)
{
    const u8 *cdb = req_.cdb;
    bool six = cdb[0] == 0x1a;
    int page = cdb[2] & 0x3f, control = cdb[2] >> 6;
    if(control == 3) return -1;
    out.assign(six ? 4 : 8, 0);
    if(!(cdb[1] & 8))
    {
        out[six ? 3 : 7] = 8;
        u32 n = disk_->blocks > 0xffffff ? 0 : disk_->blocks;
        out.insert(out.end(), { 0, (u8)(n >> 16), (u8)(n >> 8), (u8)n, 0, 0, 2, 0 });
    }
    u32 heads = 16, sectors = 63, cyls = std::min(disk_->blocks / (heads * sectors), 0xffffu);
    bool found = false;
    auto add = [&](int p, std::vector<u8> body) {
        if(page != p && page != 0x3f) return;
        found = true;
        out.push_back(p);
        out.push_back(body.size());
        out.insert(out.end(), body.begin(), body.end());
    };
    u8 ff = control == 1 ? 0xff : 0;
    add(0, { ff, ff });                                      /* Apple HD SC Setup asks for it */
    add(1, { (u8)(control == 1 ? 0 : 0x80), 0, 0, 0, 0, 0, 0, 0, 0, 0 });
    std::vector<u8> geometry(0x16);
    if(control != 1)
    {
        geometry[1] = geometry[5] = geometry[8] = cyls >> 8;
        geometry[2] = geometry[6] = geometry[9] = cyls;
        geometry[3] = heads;
        geometry[11] = 200;
        geometry[12] = geometry[13] = geometry[14] = 0xff;
        geometry[18] = 5400 >> 8;
        geometry[19] = 5400 & 0xff;
    }
    add(4, geometry);
    std::vector<u8> caching(0x12);
    caching[0] = 4;
    add(8, caching);
    if(!found) return -1;
    if(six) out[0] = out.size() - 1;
    else { out[0] = (out.size() - 2) >> 8; out[1] = out.size() - 2; }
    return 0;
}

/* Bytes to the host (> 0), from it (< 0), or 0: finished already. */
int Quadra::scsi_start(const u8 *cdb, int)
{
    Request &q = req_;
    memcpy(q.cdb, cdb, sizeof q.cdb);
    q.data.clear();
    q.delivered = q.to_disk = false;
    if(opt_.verbose) fprintf(stderr, "q800: scsi %02x %02x %02x %02x %02x %02x lun %d\n", cdb[0], cdb[1], cdb[2], cdb[3], cdb[4], cdb[5], esp_.lun);
    u32 alloc = cdb[0] >= 0x20 ? cdb[7] << 8 | cdb[8] : cdb[4];
    auto give = [&](std::vector<u8> d, u32 max) {
        if(d.size() > max) d.resize(max);
        q.data = std::move(d);
        if(q.data.empty()) { esp_complete(0); return 0; }
        return (int)q.data.size();
    };
    if((esp_.lun || cdb[1] >> 5) && cdb[0] != 0x12 && cdb[0] != 0x03) return scsi_fail(5, 0x25);

    switch(cdb[0])
    {
        case 0x03:                                           /* request sense */
        {
            std::vector<u8> d(18);
            bool lun = esp_.lun || cdb[1] >> 5;
            d[0] = 0x70;
            d[2] = lun ? 5 : disk_->sense[0];
            d[7] = 10;
            d[12] = lun ? 0x25 : disk_->sense[1];
            disk_->sense[0] = disk_->sense[1] = 0;
            return give(d, alloc ? alloc : 4);
        }
        case 0x12:                                           /* inquiry */
        {
            if(cdb[1] & 1) return scsi_fail(5, 0x24);
            std::vector<u8> d(36);
            d[0] = esp_.lun || cdb[1] >> 5 ? 0x7f : 0;
            d[2] = 2;
            d[3] = 2;
            d[4] = 31;
            memcpy(&d[8], " SEAGATE          ST225N1.0 ", 28);
            return give(d, alloc);
        }
        case 0x1a: case 0x5a:                                /* mode sense */
        {
            std::vector<u8> d;
            if(mode_sense(d)) return scsi_fail(5, 0x24);
            return give(d, alloc);
        }
        case 0x15: case 0x55:                                /* mode select: accepted, ignored */
            q.data.resize(alloc);
            if(!alloc) break;
            return -(int)alloc;
        case 0x25:                                           /* read capacity */
        {
            u32 last = disk_->blocks - 1;
            return give({ (u8)(last >> 24), (u8)(last >> 16), (u8)(last >> 8), (u8)last, 0, 0, 2, 0 }, 8);
        }
        case 0x08: case 0x0a: case 0x28: case 0x2a: case 0x2e:
        {
            u32 n;
            if(cdb[0] < 0x20) { q.lba = (cdb[1] & 0x1f) << 16 | cdb[2] << 8 | cdb[3]; n = cdb[4] ? cdb[4] : 256; }
            else { q.lba = (u32)cdb[2] << 24 | cdb[3] << 16 | cdb[4] << 8 | cdb[5]; n = alloc; }
            if((uint64_t)q.lba + n > disk_->blocks) return scsi_fail(5, 0x21);
            if(!n) break;
            q.data.resize((size_t)n * 512);
            if(cdb[0] != 0x08 && cdb[0] != 0x28) { q.to_disk = true; return -(int)q.data.size(); }
            if(pread(disk_->fd, q.data.data(), q.data.size(), (off_t)q.lba * 512) != (ssize_t)q.data.size())
                return scsi_fail(3, 0x11);
            return (int)q.data.size();
        }
        case 0x35: fsync(disk_->fd); break;                   /* synchronize cache */
        case 0x00: case 0x01: case 0x04: case 0x0b: case 0x16: case 0x17:
        case 0x1b: case 0x1e: case 0x2b: case 0x2f:
            break;   /* ready, rezero, format, seek, reserve, release, start/stop, lock, verify */
        default:
            return scsi_fail(5, 0x20);
    }
    esp_complete(0);
    return 0;
}

void Quadra::scsi_continue()
{
    if(!esp_.request) return;
    if(!req_.delivered)
    {
        req_.delivered = true;
        esp_transfer((u32)req_.data.size());
        return;
    }
    if(req_.to_disk && pwrite(disk_->fd, req_.data.data(), req_.data.size(), (off_t)req_.lba * 512) != (ssize_t)req_.data.size())
    {
        scsi_fail(3, 0x0c);
        return;
    }
    esp_complete(0);
}

/* ------------------------------------------------------------------ */
/* Video                                                              */
/* ------------------------------------------------------------------ */

u32 Quadra::dafb_read(u32 a)
{
    if(a == 0x1c)                                            /* monitor sense: VGA, 7/5 extended */
        return (~dafb_[7] & 6) ? (~dafb_[7] & 7) | 6 : 0;
    if(a >= 0x210 && a <= 0x213)
    {
        u8 v = palette_[palette_index_];
        palette_index_ = (palette_index_ + 1) % 768;
        return v;
    }
    return dafb_[a / 4];
}

void Quadra::dafb_write(u32 a, u32 v)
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
            dafb_[a / 4] = v;
            dafb_vbl_ = v & 4 ? (clock() + VBL_NS) / VBL_NS * VBL_NS : NEVER;
            dafb_update_irq();
            return;
        case 0x10c: dafb_[0x108 / 4] &= ~4; dafb_update_irq(); return;
        case 0x200: palette_index_ = (v & 0xff) * 3; return;
    }
    dafb_[a / 4] = v;
    if(a >= 8 && a < 16 && v)
        for(int i = 0; i < (int)(sizeof MODES / sizeof *MODES); i++)
            if(MODES[i].ctrl1 == (dafb_[2] & 0xff) && MODES[i].ctrl2 == (dafb_[3] & 0xff)) { mode_ = i; break; }
}

bool Quadra::frame(Frame &f)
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

/* ------------------------------------------------------------------ */
/* Sound: the Enhanced Apple Sound Chip                               */
/* ------------------------------------------------------------------ */

const i64 ASC_HZ = 22257;

void Quadra::asc_irq(bool on)
{
    asc_irq_ = on;
    via2_.line(CB1, !on);
    update_irq();
}

u8 Quadra::asc_get(AscFifo &f)
{
    u8 v = f.fifo[f.r];
    f.r = (f.r + 1) & 0x3ff;
    f.cnt--;
    f.status = f.cnt <= 0x1ff ? f.status | 1 : f.status & ~1;
    if(f.cnt == 0x1ff && (f.ext[9] & 1)) asc_irq(true);
    if(f.cnt == 0) { f.status |= 2; asc_irq(true); }
    return v;
}

int Quadra::asc_samples(u8 *out, int max, i64 now)
{
    int n = 0;
    if((asc_[1] & 3) == 2)                                   /* four wavetable voices */
    {
        auto be = [&](int i) { return (u32)asc_[i] << 24 | asc_[i + 1] << 16 | asc_[i + 2] << 8 | asc_[i + 3]; };
        for(; n < max; n++)
        {
            u32 sum = 0;
            for(int c = 0; c < 4; c++)
            {
                int reg = 0x10 + c * 8;
                u32 phase = be(reg) + be(reg + 4);
                for(int i = 0; i < 4; i++) asc_[reg + i] = phase >> (24 - i * 8);
                sum += asc_fifo_[c >> 1].fifo[0x200 * (c >> 1) + (phase >> 15 & 0x1ff)];
            }
            out[n * 2] = out[n * 2 + 1] = sum >> 2;
        }
        return n;
    }
    if((asc_[1] & 3) != 1) return 0;
    for(; n < max; n++)
    {
        bool data = false, had[2] = {};
        for(int i = 0; i < 2; i++)
        {
            AscFifo &f = asc_fifo_[i];
            u8 v = 0x80;
            if((f.ext[8] & 0x83) == 0x82)                    /* CD-XA: 15 bytes to 28 samples */
            {
                if(f.cnt && f.xa_cnt == -1) { f.xa_flags = asc_get(f); f.xa_cnt = 0; }
                if(f.cnt || (f.xa_cnt & 1))
                {
                    int filter = f.xa_flags >> 4 & 7;
                    int f0 = (int8_t)f.ext[0x10 + filter * 2 + 1], f1 = (int8_t)f.ext[0x10 + filter * 2];
                    int16_t d;
                    if(!(f.xa_cnt & 1)) { f.xa_val = asc_get(f); d = (int16_t)((f.xa_val & 15) << 12); }
                    else d = (int16_t)((f.xa_val & 0xf0) << 8);
                    int t = (d >> (f.xa_flags & 15)) + ((f.xa_last[0] * f0 + f.xa_last[1] * f1 + 32) >> 6);
                    t = clamp(t, -32768, 32767);
                    v = (u8)(t / 256) ^ 0x80;
                    data = had[i] = true;
                    f.xa_last[1] = f.xa_last[0];
                    f.xa_last[0] = t;
                    if(++f.xa_cnt == 28) f.xa_cnt = -1;
                }
            }
            else if(f.cnt) { v = asc_get(f); data = had[i] = true; }
            out[n * 2 + i] = v;
        }
        if(!data) break;
        /* One speaker: A/UX feeds only channel B for a mono sound. */
        if(had[0] != had[1]) out[n * 2 + !had[1]] = out[n * 2 + had[1]];
    }
    /* Mac OS leaves the engine running dry and waits for its interrupts. */
    if(!asc_fifo_[0].cnt && !asc_fifo_[1].cnt)
    {
        if(!asc_empty_) asc_empty_ = now;
        else if(now > asc_empty_ + SECOND / ASC_HZ * 0x400)
        {
            asc_fifo_[0].status |= 3;
            asc_fifo_[1].status |= 3;
            asc_empty_ = now;
            asc_irq(true);
        }
    }
    else
        asc_empty_ = 0;
    return n;
}

/* The chip runs on the machine's clock; the host takes what is there. */
void Quadra::asc_run(i64 now)
{
    sound_ = asc_[1] & 3 ? now + 5000000 : NEVER;
    int due = (int)std::min<i64>(muldiv(now - asc_last_, ASC_HZ, SECOND), 2048);
    if(due <= 0) return;
    asc_last_ = now;
    u8 buf[4096];
    int n = asc_samples(buf, due, now);
    int volume = asc_[6] >> 5;
    for(int i = 0; i < n * 2; i++) buf[i] = 0x80 + (buf[i] - 0x80) * volume / 7;
    std::lock_guard<std::mutex> l(io_mutex_);
    if(sound_out_.size() < 22257)                            /* half a second at most */
        sound_out_.insert(sound_out_.end(), buf, buf + n * 2);
}

int Quadra::audio(uint8_t *out, int pairs)
{
    std::lock_guard<std::mutex> l(io_mutex_);
    int n = std::min(pairs, (int)sound_out_.size() / 2);
    memcpy(out, sound_out_.data(), (size_t)n * 2);
    sound_out_.erase(sound_out_.begin(), sound_out_.begin() + n * 2);
    return n;
}

u32 Quadra::asc_read(u32 a)
{
    if(a < 0x800) return asc_fifo_[a >> 10].fifo[a & 0x3ff];
    if(a >= 0xf00 && a < 0xf40) return asc_fifo_[a >> 5 & 1].ext[a & 0x1f];
    if(a >= 0x860) return 0;
    if(a == 0x800) return 0xb0;                              /* EASC */
    if(a == 0x804)
    {
        u8 v = (asc_fifo_[0].status & 3) | (asc_fifo_[1].status & 3) << 2;
        asc_fifo_[0].status = asc_fifo_[1].status = 0;
        asc_irq(false);
        return v;
    }
    return asc_[a - 0x800];
}

void Quadra::asc_write(u32 a, u8 v)
{
    auto clear = [&] { asc_fifo_[0].reset(); asc_fifo_[1].reset(); asc_irq(false); };
    if(a < 0x800)
    {
        AscFifo &f = asc_fifo_[a >> 10];
        if(asc_[1] != 1) { f.fifo[a & 0x3ff] = v; return; }
        f.fifo[f.w] = v;
        f.w = (f.w + 1) & 0x3ff;
        f.cnt = std::min(f.cnt + 1, 0x400);
        f.status = f.cnt <= 0x1ff ? f.status | 1 : f.status & ~1;
        if(f.cnt == 0x200 && (f.ext[9] & 1)) asc_irq(true);
        if(f.cnt == 0x3ff) { f.status |= 2; asc_irq(true); }
        return;
    }
    if(a >= 0xf00 && a < 0xf40) { asc_fifo_[a >> 5 & 1].ext[a & 0x1f] = v; return; }
    if(a >= 0x860) return;
    if(a == 0x801)
    {
        v &= 3;
        if(v != asc_[1]) clear();
        asc_last_ = clock();
        sound_ = v ? asc_last_ + 5000000 : NEVER;
    }
    if(a == 0x803 && (v & 0x80)) clear();
    asc_[a - 0x800] = v;
}

/* ------------------------------------------------------------------ */
/* Serial: an 8530 with nothing plugged in                            */
/* ------------------------------------------------------------------ */

void Quadra::scc_reset(SccChannel &c, bool hard)
{
    c.reg = 0;
    c.rx = 0;
    c.rxint = c.txint = c.rxsvc = c.txsvc = false;
    c.w[0] = 0;
    c.w[1] &= 0x24;
    c.w[3] &= ~1;
    c.w[4] |= 4;
    c.w[5] &= 0x61;
    c.w[9] &= ~0x20;
    c.w[10] &= 0x60;
    c.w[14] = (c.w[14] & 0xc3) | 0x20;
    c.w[15] = 0xf8;
    c.r[0] = (c.r[0] & 0xb8) | 0x44;
    c.r[1] = (c.r[1] & 1) | 6;
    c.r[3] = 0;
    c.r[10] &= 0x40;
    if(hard)
    {
        c.w[9] = (c.w[9] & 3) | 0xc0;
        c.w[10] = 0;
        c.w[11] = 8;
        c.w[14] = (c.w[14] & 0xc0) | 0x30;
    }
}

void Quadra::scc_update()
{
    bool on = false;
    for(auto &c : scc_)
    {
        int mode = c.w[1] & 0x18;
        on |= ((c.w[1] & 2) && c.txint) || ((mode == 8 || mode == 0x10) && c.rxint);
    }
    if(on != scc_irq_) { scc_irq_ = on; update_irq(); }
}

/* Channel A is scc_[1]; the pending bits live in its RR3, the modified
 * vector in channel B's RR2. */
void Quadra::scc_set(SccChannel &c, bool rx)
{
    bool a = &c == &scc_[1], hi = c.w[9] & 0x10;
    if(rx)
    {
        c.rxint = c.rxsvc = true;
        scc_[1].r[3] |= a ? 0x20 : 4;
        scc_[0].r[2] = a ? (hi ? 0x30 : 0x0c) : (hi ? 0x20 : 4);
    }
    else
    {
        c.txint = true;
        if(c.rxsvc) return;
        c.txsvc = true;
        scc_[0].r[2] = a ? (hi ? 0x10 : 8) : 0;
        if(c.w[1] & 2) scc_[1].r[3] |= a ? 0x10 : 2;
    }
    scc_update();
}

void Quadra::scc_clear(SccChannel &c, bool rx)
{
    bool a = &c == &scc_[1];
    (rx ? c.rxint : c.txint) = false;
    (rx ? c.rxsvc : c.txsvc) = false;
    scc_[0].r[2] = c.w[9] & 0x10 ? 0x60 : 6;
    scc_[1].r[3] &= ~(rx ? (a ? 0x20 : 4) : (a ? 0x10 : 2));
    if(rx ? c.txint : c.rxint) scc_set(c, !rx);
    scc_update();
}

u32 Quadra::scc_read(u32 a)
{
    SccChannel &c = scc_[a >> 1 & 1];
    if(a & 4)
    {
        c.r[0] &= ~1;
        scc_clear(c, true);
        return c.rx;
    }
    u8 v = c.r[c.reg];
    c.reg = 0;
    return v;
}

void Quadra::scc_write(u32 a, u8 v)
{
    SccChannel &c = scc_[a >> 1 & 1];
    if(a & 4)
    {
        c.txint = false;
        scc_update();
        if((c.w[5] & 8) && (c.w[14] & 0x10)) { c.r[0] |= 1; c.rx = v; scc_set(c, true); }   /* loopback */
        c.r[0] |= 4;
        c.r[1] |= 1;
        scc_set(c, false);
        return;
    }
    int reg = c.reg, next = 0;
    switch(reg)
    {
        case 0:
            next = v & 7;
            if((v & 0x38) == 0x08) next |= 8;
            if((v & 0x38) == 0x28) scc_clear(c, false);
            if((v & 0x38) == 0x38)
            {
                if(c.rxsvc) { c.rxsvc = false; if(c.txint) scc_set(c, false); }
                else c.txsvc = false;
                scc_update();
            }
            break;
        case 9:
            c.w[9] = v & 0x3f;
            if(v >> 6 == 1) { scc_reset(scc_[0], false); scc_update(); return; }
            if(v >> 6 == 2) { scc_reset(scc_[1], false); scc_update(); return; }
            if(v >> 6 == 3) { scc_reset(scc_[0], true); scc_reset(scc_[1], true); scc_update(); return; }
            break;
        default:
            c.w[reg] = v;
            if(reg == 3 && (v & 0x10)) c.r[0] |= 0x10;
            if(reg == 4) c.r[1] |= 1;
            if(reg == 12 || reg == 13) c.r[reg] = v;
            break;
    }
    c.reg = next;
}

/* ------------------------------------------------------------------ */
/* Floppy controller with no drive                                    */
/* ------------------------------------------------------------------ */

u32 Quadra::swim_access(int reg, bool write, u8 v)
{
    if(!swim_.ism)
    {
        int latch = reg >> 1 & 7;
        swim_.latches = reg & 1 ? swim_.latches | 1 << latch : swim_.latches & ~(1 << latch);
        int r = (swim_.latches & 0xc0) >> 5 | (swim_.latches & 0x10) >> 4;
        if(!write) return r == 0 ? 0xff : 0;
        if(r == 6)                                           /* bit 6: 1, 0, 1, 1 switches to SWIM */
        {
            bool bit = v & 0x40;
            if(bit == (swim_.sw != 1)) swim_.sw++;
            if(swim_.sw == 4) { swim_.ism = true; swim_.mode |= 0x40; swim_.sw = 0; }
        }
        return 0;
    }
    if(!write)
        switch(reg)
        {
            case 11: v = swim_.pram[swim_.pram_idx]; swim_.pram_idx = (swim_.pram_idx + 1) & 15; return v;
            case 12: return swim_.phase;
            case 15: return 8;                               /* no drive: its sense lines float high */
            default: return 0;
        }
    switch(reg)
    {
        case 3: swim_.pram[swim_.pram_idx] = v; swim_.pram_idx = (swim_.pram_idx + 1) & 15; break;
        case 4: swim_.phase = v; break;
        case 6:
            swim_.mode &= ~v;
            swim_.pram_idx = 0;
            if(!(swim_.mode & 0x40)) { swim_.ism = false; swim_.latches = 0; }
            break;
        case 7: swim_.mode |= v; break;
    }
    return 0;
}

/* ------------------------------------------------------------------ */
/* SONIC Ethernet (DP83932)                                           */
/* ------------------------------------------------------------------ */

void Quadra::sonic_reset()
{
    memset(sonic_, 0, sizeof sonic_);
    sonic_[0] = 0x94;                                        /* RST | STP | RXDIS */
    sonic_[0x28] = 6;                                        /* silicon revision */
    sonic_[0x13] = 0x2f8;                                    /* EOBC */
    sonic_wt_ = NEVER;
    sonic_stalled_ = false;
    rx_.clear();
    sonic_update();
}

void Quadra::sonic_read_rra()
{
    u32 p = (u32)sonic_[0x14] << 16 | sonic_[0x17];
    sonic_[0x0f] = sonic_get(p, 0);
    sonic_[0x10] = sonic_get(p, 1);
    sonic_[0x11] = sonic_get(p, 2);
    sonic_[0x12] = sonic_get(p, 3);
    sonic_[0x17] += sonic_wide() * 4;
    if(sonic_[0x17] == sonic_[0x16]) sonic_[0x17] = sonic_[0x15];
    if(sonic_[0x17] == sonic_[0x18]) sonic_[5] |= 0x20;      /* that was the last one */
    sonic_stalled_ = false;
}

/* A frame without FCS from the network. False: no room for it yet. */
bool Quadra::sonic_receive(const u8 *p, size_t n, bool loopback)
{
    if(!(sonic_[0] & 8) || n < 14) return true;              /* receiver off: lost, as on the wire */
    u16 &rcr = sonic_[2], type = 0;
    u16 dest[3];
    for(int k = 0; k < 3; k++) dest[k] = p[k * 2] | p[k * 2 + 1] << 8;
    bool broadcast = (dest[0] & dest[1] & dest[2]) == 0xffff, group = p[0] & 1;
    if((rcr & 0x1000) && !group) {}                          /* promiscuous */
    else if((rcr & 0x800) && group) type = 0x100;
    else if((rcr & 0x2000) && broadcast) type = 0x80;
    else
    {
        bool mine = false;
        for(int i = 0; i < 16; i++) mine |= (sonic_[0x25] >> i & 1) && !memcmp(dest, cam_[i], 6);
        if(!mine) return true;
    }
    if(sonic_stalled_)
    {
        /* Goes on once buffers were added and RBE was acknowledged. */
        if((sonic_[5] & 0x20) || sonic_[0x17] == sonic_[0x18]) return false;
        sonic_read_rra();
        sonic_update();
    }

    u32 wide = sonic_wide(), length = (u32)n + 4, padded = (length + wide - 1) & ~(wide - 1);
    u32 words = (u32)sonic_[0x12] << 16 | sonic_[0x11], at = (u32)sonic_[0x10] << 16 | sonic_[0x0f];
    auto next_buffer = [&] { if(sonic_[0x17] == sonic_[0x18]) sonic_stalled_ = true; else sonic_read_rra(); };
    rcr &= ~0x1cf;                                           /* the previous packet's status */
    u8 *to = ram(at, padded);
    if(padded > (i64)words * 2 || !to)
    {
        sonic_[5] |= 0x10;                                   /* RBAE */
        sonic_[0x2b] = (sonic_[0x2b] & 0xff00) + 0x100;
        next_buffer();
        sonic_update();
        return true;
    }
    auto descriptor = [&] { return (u32)sonic_[0x0d] << 16 | (sonic_[0x0e] & 0xfffe); };
    if(sonic_[0x1f] & 1)                                     /* at the end of the list: has it grown? */
    {
        sonic_[0x1f] = sonic_get(descriptor(), 5);
        if(sonic_[0x1f] & 1) return false;
        sonic_put(descriptor(), 6, 0);
        sonic_[0x0e] = sonic_[0x1f];
    }

    u32 crc = ~0u;
    for(size_t i = 0; i < n; i++)
    {
        crc ^= p[i];
        for(int bit = 0; bit < 8; bit++) crc = crc >> 1 ^ (crc & 1 ? 0xedb88320 : 0);
    }
    crc = ~crc;
    memcpy(to, p, n);
    for(int i = 0; i < 4; i++) to[n + i] = crc >> i * 8;
    memset(to + length, 0xff, padded - length);
    sonic_[0x19] = at;
    sonic_[0x1a] = at >> 16;
    at += padded;
    words -= padded / 2;
    sonic_[0x0f] = at;
    sonic_[0x10] = at >> 16;
    sonic_[0x11] = words;
    sonic_[0x12] = words >> 16;
    bool last = words < sonic_[0x13];
    rcr |= type | 1 | (last ? 0x40 : 0) | (loopback ? 2 : 0);

    u32 rd = descriptor();
    sonic_put(rd, 0, rcr);
    sonic_put(rd, 1, (u16)length);
    sonic_put(rd, 2, sonic_[0x19]);
    sonic_put(rd, 3, sonic_[0x1a]);
    sonic_put(rd, 4, sonic_[0x2b]);
    sonic_[0x1f] = sonic_get(rd, 5);
    if(sonic_[0x1f] & 1)
        sonic_[5] |= 0x40;                                   /* RDE: descriptors exhausted */
    else
    {
        sonic_put(rd, 6, 0);
        sonic_[0x0e] = sonic_[0x1f];
    }
    sonic_[5] |= 0x400;                                      /* PKTRX */
    sonic_[0x2b] = (sonic_[0x2b] & 0xff00) | ((sonic_[0x2b] + 1) & 0xff);
    if(last)
    {
        sonic_[0x2b] = (sonic_[0x2b] & 0xff00) + 0x100;      /* a new buffer: next RBA number */
        next_buffer();
    }
    sonic_update();
    return true;
}

void Quadra::sonic_drain()
{
    while(!rx_.empty() && sonic_receive(rx_.front().data(), rx_.front().size(), false)) rx_.pop_front();
}

void Quadra::sonic_command(u16 c)
{
    u16 &cr = sonic_[0];
    if((cr & 0x80) && !(c & 0x80)) { cr &= ~0x80; return; }
    cr |= c & 0x3be;
    if(c & 0x02)                                             /* transmit */
    {
        for(int packets = 0; packets < 256; packets++)
        {
            sonic_[0x20] = sonic_[7];
            u32 td = (u32)sonic_[6] << 16 | (sonic_[0x20] & 0xfffe);
            sonic_[3] = sonic_get(td, 1) & 0xf000;
            if(sonic_[3] & 0x8000) sonic_[5] |= 0x800;       /* PINT */
            sonic_[8] = sonic_get(td, 2);
            sonic_[9] = sonic_get(td, 3);
            std::vector<u8> frame;
            for(int i = 0; i < sonic_[9]; i++)
            {
                sonic_[0x0a] = sonic_get(td, 4 + 3 * i);
                sonic_[0x0b] = sonic_get(td, 5 + 3 * i);
                sonic_[0x0c] = sonic_get(td, 6 + 3 * i);
                const u8 *p = ram((u32)sonic_[0x0b] << 16 | sonic_[0x0a], sonic_[0x0c]);
                if(!p || frame.size() + sonic_[0x0c] > 1600) { frame.clear(); break; }
                frame.insert(frame.end(), p, p + sonic_[0x0c]);
            }
            if((sonic_[3] & 0x2000) && frame.size() > 4) frame.resize(frame.size() - 4);   /* it brought its own FCS */
            if(sonic_[2] & 0x600) sonic_receive(frame.data(), frame.size(), true);
            else if(net_ && frame.size() >= 14) net_->send(frame.data(), frame.size());
            sonic_[3] |= 1;                                  /* PTX */
            sonic_put(td, 0, sonic_[3] & 0xfff);
            if(c & 1) break;                                 /* HTX */
            sonic_[7] = sonic_get(td, 4 + 3 * sonic_[9]);
            if(sonic_[7] & 1) break;
        }
        cr &= ~2;
        sonic_[5] |= 0x200;
    }
    if(c & 0x04) cr &= ~8;
    if(c & 0x08) cr &= ~4;
    if((c & 0x90) && sonic_wt_ != NEVER)                     /* the timer stops where it is */
    {
        u32 left = sonic_timer();
        sonic_[0x29] = left;
        sonic_[0x2a] = left >> 16;
        sonic_wt_ = NEVER;
    }
    if(c & 0x10) cr &= ~0x20;
    else if(c & 0x20) { cr &= ~0x10; sonic_wt_ = clock() + ((i64)sonic_[0x2a] << 16 | sonic_[0x29]) * 200; }
    if(c & 0x80) { sonic_wt_ = NEVER; cr = (cr & ~0x30b) | 0x84; rx_.clear(); sonic_stalled_ = false; sonic_[0x1f] = 0; }
    if(c & 0x100) { sonic_read_rra(); cr &= ~0x100; }
    if(c & 0x200)
    {
        while(sonic_[0x27] & 0x1f)
        {
            u32 p = (u32)sonic_[0x14] << 16 | sonic_[0x26];
            int i = sonic_get(p, 0) & 15;
            for(int k = 0; k < 3; k++) cam_[i][k] = sonic_get(p, 1 + k);
            sonic_[0x27]--;
            sonic_[0x26] += sonic_wide() * 4;
        }
        sonic_[0x25] = sonic_get((u32)sonic_[0x14] << 16 | sonic_[0x26], 0);
        cr &= ~0x200;
        sonic_[5] |= 0x1000;
    }
    sonic_update();
}

u32 Quadra::sonic_read(int reg)
{
    if(reg >= 0x22 && reg <= 0x24) return sonic_[0] & 0x80 ? cam_[sonic_[0x21] & 15][0x24 - reg] : 0;
    if((reg == 0x29 || reg == 0x2a) && sonic_wt_ != NEVER)
    {
        u32 left = sonic_timer();
        return reg == 0x29 ? left & 0xffff : left >> 16;
    }
    return sonic_[reg];
}

void Quadra::sonic_write(int reg, u16 v)
{
    switch(reg)
    {
        case 0: sonic_command(v); return;
        case 0x22: case 0x23: case 0x24: case 0x28: case 0x2f: return;
        case 1: if(sonic_[0] & 0x80) sonic_[1] = v & 0xbfff; return;
        case 0x3f: if(sonic_[0] & 0x80) sonic_[0x3f] = v & 0xf017; return;
        case 2: sonic_[2] = v & 0xffe0; return;
        case 3: sonic_[3] = v & 0xf000; return;
        case 4: sonic_[4] = v & 0x7fff; sonic_update(); return;
        case 5:
            v &= sonic_[5];
            sonic_[5] &= ~v;
            sonic_update();
            return;
        case 0x15: case 0x16: case 0x17: case 0x18: sonic_[reg] = v & (sonic_wide() == 4 ? 0xfffc : 0xfffe); return;
        case 0x2c: case 0x2d: case 0x2e: sonic_[reg] = ~v; return;
        default: sonic_[reg] = v;
    }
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
    if(addr >= DAFB_BASE && addr < DAFB_BASE + 0x1000) return dafb_read(addr - DAFB_BASE);
    fault(addr, false);
    return ~0u;
}

void Quadra::write(u32 addr, u32 v, int size)
{
    if(addr < 0x40000000) return;
    if(addr >= 0x50000000 && addr < 0x54000000) { io_write(addr & 0x3ffff, v, size); return; }
    if(addr >= 0x5ffffffc && addr <= 0x5fffffff) return;
    if(addr >= DAFB_BASE && addr < DAFB_BASE + 0x1000) { dafb_write(addr - DAFB_BASE, v); return; }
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
        for(int i = 0; i < size; i++) v = v << 8 | (a + i - 0x8000 < 8 ? prom_[a + i - 0x8000] : 0);
        return v;
    }
    if(a >= 0xa000 && a < 0xa100) return sonic_read((a & 0xff) >> 2);
    if((a & ~0x27) == 0xc000) return scc_read(a & 7);
    if(a >= 0xe000 && a < 0x10000)
    {
        u32 r = (a - 0xe000) >> 2, v = r < 14 ? djmemc_[r] : 0;
        return size == 4 ? v : v >> ((4 - size - (a & 3)) * 8) & ((1u << size * 8) - 1);
    }
    if(a >= 0x10000 && a < 0x10100) return esp_read(a >> 4 & 15);
    if(a >= 0x10100 && a < 0x10104) return esp_pdma_read(size);
    if(a >= 0x14000 && a < 0x16000)
    {
        u32 v = 0;
        for(int i = 0; i < size; i++) v = v << 8 | asc_read(a + i - 0x14000);
        return v;
    }
    if(a >= 0x18000 && a < 0x1a000)
    {
        u32 r = a - 0x18000;
        return r % 0x100 == 0 && r < 0x700 ? iosb_[r >> 8] : 0;
    }
    if(a >= 0x1e000 && a < 0x20000) return swim_access(a >> 9 & 15, false, 0);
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
    else if(a >= 0xa000 && a < 0xa100) sonic_write((a & 0xff) >> 2, v);
    else if((a & ~0x27) == 0xc000) scc_write(a & 7, v);
    else if(a >= 0xe000 && a < 0x10000) { if(size == 4 && a < 0xe038) djmemc_[(a - 0xe000) >> 2] = v; }
    else if(a >= 0x10000 && a < 0x10100) esp_write(a >> 4 & 15, v);
    else if(a >= 0x10100 && a < 0x10104) esp_pdma_write(v, size);
    else if(a >= 0x14000 && a < 0x16000)
        for(int i = 0; i < size; i++) asc_write(a + i - 0x14000, v >> ((size - 1 - i) * 8));
    else if(a >= 0x18000 && a < 0x1a000)
    {
        u32 r = a - 0x18000;
        if(r % 0x100 == 0 && r < 0x700) iosb_[r >> 8] = v;
    }
    else if(a >= 0x1e000 && a < 0x20000) swim_access(a >> 9 & 15, true, v);
    else fault(0x50000000 + a, true);
}

std::string Quadra::status()
{
    char buf[200];
    snprintf(buf, sizeof buf, "pc %08x sr %04x level %d slices %u sleeps %u cursor page %lld mode %d hack %d",
             core_->pc(), core_->reg(cpu::m68k::SR), level_, slices_.exchange(0), stops_.exchange(0),
             (long long)mouse_.page, (int)mode_, timer_hack_);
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
