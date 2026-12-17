/* Ported to MacPhoenix in 2026 from QEMU 11.1, hw/scsi/esp.c, whose notice is: */
/*
 * QEMU ESP/NCR53C9x emulation
 *
 * Copyright (c) 2005-2006 Fabrice Bellard
 * Copyright (c) 2012 Herve Poussineau
 * Copyright (c) 2023 Mark Cave-Ayland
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
#include "scsi_disk.h"

namespace q800 {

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

/* NCR 53C96: the SCSI controller, with its disks by SCSI ID. */
class Esp
{
public:
    Esp(Line irq, Line drq, bool verbose) : irq_line_(std::move(irq)), drq_line_(std::move(drq)), verbose_(verbose) { reset(); }
    ScsiDisk &disk(int id) { return disks_[id]; }
    void sync() { for(ScsiDisk &d : disks_) d.sync(); }
    u32 read(int reg);
    void write(int reg, u8 v);
    u32 pdma_read(int size);                                 /* pseudo-DMA: the CPU moves the data */
    void pdma_write(u32 v, int size);

private:
    enum { TCLO = 0, TCMID = 1, FIFO = 2, CMD = 3, RSTAT = 4, WBUSID = 4, RINTR = 5, RSEQ = 6, RFLAGS = 7, CFG1 = 8, TCHI = 14 };
    u8 r_[16] = {}, w_[16] = {};
    Fifo fifo_{16}, cmd_{32};
    int cdb_offset_ = 0, lun_ = 0, ti_size_ = 0;
    bool dma_ = false, tchi_ = false, drq_ = false, initiator_ = false, data_ready_ = false;
    bool device_ = false, request_ = false, delivered_ = false;
    u8 status_ = 0;
    u8 *buf_ = nullptr;
    u32 len_ = 0;                                            /* left of the data at buf_ */
    u32 total_ = 0;
    ScsiDisk disks_[8], *disk_ = disks_;                     /* the selected one */
    Line irq_line_, drq_line_;
    bool verbose_;

    void irq(bool on);
    void drq(bool on) { drq_ = on; drq_line_(on); }
    void raise(u8 bits) { r_[RINTR] |= bits; irq(true); }
    void update_drq();
    int phase() const { return r_[RSTAT] & 7; }
    void phase(u8 p) { r_[RSTAT] = (r_[RSTAT] & ~7) | p; }
    u32 tc() const { return r_[TCLO] | r_[TCMID] << 8 | r_[TCHI] << 16; }
    void set_tc(u32 v);
    void push(u8 v) { fifo_.push(v); update_drq(); }
    void push(const u8 *p, int n) { fifo_.push(p, n); update_drq(); }
    int pop(u8 *p, int n) { n = fifo_.pop(p, n); update_drq(); return n; }
    void fifo_to_cmd(int max = 16);
    void reset();
    void soft_reset();
    bool select();
    void message_sent();
    void message_sent_stop();
    void message_done();
    void do_cmd();
    void ti_check();
    void do_dma();
    void do_nodma();
    void transfer() { if(dma_) do_dma(); else do_nodma(); }
    void data_taken(u32 n) { buf_ += n; len_ -= n; }
    void next_data();
    void complete(u8 status);
    void run(u8 cmd);
};

}  // namespace q800
