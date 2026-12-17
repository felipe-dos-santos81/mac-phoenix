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
#include "esp.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace q800 {

enum { DO_ = 0, DI = 1, CD = 2, ST = 3, MO = 6, MI = 7 };          /* phases, RSTAT bits 0-2 */
enum { FC = 0x08, BS = 0x10, DC = 0x20, RST = 0x80 };              /* RINTR */
enum { TI = 0x10, ICCS = 0x11, MSGACC = 0x12, PAD = 0x18, SEL = 0x41, SELATN = 0x42, SELATNS = 0x43, DMA = 0x80 };
enum { STAT_TC = 0x10, STAT_INT = 0x80 };

void Esp::irq(bool on)
{
    r_[RSTAT] = on ? r_[RSTAT] | STAT_INT : r_[RSTAT] & ~STAT_INT;
    irq_line_(on);
}

void Esp::update_drq()
{
    int p = phase();
    if(p == 4 || p == 5) return;
    bool out = p == MO || p == CD || p == DO_;
    bool on = dma_ && (out ? fifo_.room() : fifo_.used) >= 2;
    if(on != drq_) drq(on);
}

void Esp::set_tc(u32 v)
{
    if(tc() && !v) r_[RSTAT] |= STAT_TC;
    r_[TCLO] = v;
    r_[TCMID] = v >> 8;
    r_[TCHI] = v >> 16;
}

void Esp::fifo_to_cmd(int max)
{
    u8 buf[16];
    int n = pop(buf, std::min(max, fifo_.used));
    cmd_.push(buf, std::min(n, cmd_.room()));
}

void Esp::reset()
{
    memset(r_, 0, sizeof r_);
    memset(w_, 0, sizeof w_);
    tchi_ = dma_ = initiator_ = false;
    ti_size_ = 0;
    len_ = 0;
    fifo_.reset();
    cmd_.reset();
    r_[CFG1] = 7;
}

void Esp::soft_reset()
{
    irq(false);
    drq(false);
    reset();
}

bool Esp::select()
{
    ti_size_ = 0;
    r_[RSEQ] = 0;
    request_ = false;
    disk_ = &disks_[w_[WBUSID] & 7];
    device_ = disk_->present();
    if(!device_)
    {
        r_[RSTAT] = 0;
        initiator_ = false;
        r_[RINTR] = 0;
        raise(DC);
        return false;
    }
    initiator_ = true;
    return true;
}

static int cdb_length(u8 op) { return op < 0x20 ? 6 : op < 0x60 ? 10 : op >= 0xa0 && op < 0xc0 ? 12 : op >= 0x80 && op < 0xa0 ? 16 : 6; }

void Esp::do_cmd()
{
    /* Message bytes, then the command block. */
    if(cdb_offset_)
    {
        lun_ = cmd_.pop() & 7;
        cdb_offset_--;
        cmd_.pop(nullptr, std::min(cdb_offset_, cmd_.used));
        cdb_offset_ = 0;
    }
    u8 cdb[32] = {};
    int n = cmd_.pop(cdb, cmd_.used);
    if(!n || !device_) return;
    cmd_.reset();
    data_ready_ = false;
    request_ = true;
    if(verbose_)
        fprintf(stderr, "q800: scsi %02x %02x %02x %02x %02x %02x lun %d\n", cdb[0], cdb[1], cdb[2], cdb[3], cdb[4], cdb[5], lun_);
    ti_size_ = disk_->start(cdb, lun_);
    if(!ti_size_) { complete(disk_->status()); return; }
    delivered_ = false;
    total_ = abs(ti_size_);
    phase(ti_size_ > 0 ? DI : DO_);
    next_data();
}

void Esp::ti_check()
{
    if(tc() == 0 && fifo_.used < 2) raise(BS);
}

/* The identify message is out: the command block is next. */
void Esp::message_sent()
{
    phase(CD);
    r_[RSEQ] = 4;
    cdb_offset_ = 1;
    if(cmd_.used > 1) transfer();
}

/* Select with ATN and stop: the same, but the driver goes on by itself. */
void Esp::message_sent_stop()
{
    r_[RSEQ] = 1;
    cdb_offset_ = 1;
    raise(BS | FC);
}

void Esp::message_done()
{
    phase(CD);
    r_[CMD] = 0;
    raise(BS);
}

void Esp::do_dma()
{
    u32 len = tc();
    u8 cmd = r_[CMD];
    switch(phase())
    {
        case MO:
        {
            int before = cmd_.used;
            fifo_to_cmd();
            cdb_offset_ += cmd_.used - before;
            if(cmd == (SELATN | DMA) && cmd_.used >= 1) message_sent();
            else if(cmd == (SELATNS | DMA) && cmd_.used == 1) message_sent_stop();
            else if(cmd == (TI | DMA) && tc() == 0) message_done();
            break;
        }
        case CD:
            fifo_to_cmd();
            ti_size_ = 0;
            if(tc() == 0) do_cmd();
            break;
        case DO_:
            if(!request_ || (len_ == 0 && tc())) return;
            if(cmd == (TI | DMA))
                len = pop(buf_, std::min(len_, 16u));
            else if(cmd == (PAD | DMA))
            {
                len = std::min({ len, len_, (u32)fifo_.room() });
                memset(buf_, 0, len);
            }
            else
                len = 0;
            data_taken(len);
            ti_size_ += len;
            if(len_ == 0 && fifo_.used < 2) { next_data(); return; }
            ti_check();
            break;
        case DI:
            if(!request_ || (len_ == 0 && tc())) return;
            len = std::min({ len, len_, (u32)fifo_.room() });
            if(cmd == (TI | DMA) || cmd == (PAD | DMA))
            {
                const u8 *from = buf_;
                data_taken(len);
                ti_size_ -= len;
                if(cmd == (TI | DMA)) push(from, len);
                set_tc(tc() - len);
            }
            if((len_ == 0 && ti_size_ == 0 && tc()) || (len_ == 0 && fifo_.used < 2)) { next_data(); return; }
            ti_check();
            break;
        case ST:
            if(cmd == (ICCS | DMA))
            {
                if(!len) break;
                push(status_);
                set_tc(tc() - 1);
                phase(MI);
                if(tc()) do_dma();
            }
            else if(fifo_.used < 2) raise(BS);
            break;
        case MI:
            if(cmd == (ICCS | DMA) && len)
            {
                push(0);
                set_tc(tc() - 1);
                raise(FC);
            }
            break;
    }
}

void Esp::do_nodma()
{
    u8 cmd = r_[CMD];
    switch(phase())
    {
        case MO:
            if(cmd == SELATN)
            {
                fifo_to_cmd();
                if(cmd_.used >= 1) message_sent();
            }
            else if(cmd == SELATNS)
            {
                fifo_to_cmd(1);
                if(cmd_.used >= 1) message_sent_stop();
            }
            else if(cmd == TI)
            {
                fifo_to_cmd();
                cdb_offset_ = cmd_.used;
                message_done();
            }
            break;
        case CD:
        {
            int n = fifo_.used;
            if(cmd == TI || cmd == (SEL | DMA) || cmd == (SELATN | DMA))
            {
                fifo_to_cmd();
                bool ready = cmd_.used > cdb_offset_ && cmd_.used >= cdb_length(cmd_.peek(cdb_offset_));
                if(ready) do_cmd();
                else if(cmd == TI && n) raise(BS);
            }
            else if(cmd == SEL || cmd == SELATN)
            {
                fifo_to_cmd();
                do_cmd();
            }
            break;
        }
        case DI:
            if(!request_ || len_ == 0) return;
            if(!fifo_.used)
            {
                u8 v = *buf_;
                data_taken(1);
                ti_size_--;
                push(v);
            }
            if(len_ == 0) { next_data(); return; }
            if(cmd != TI) return;
            raise(BS);
            break;
        case ST:
            if(cmd == ICCS)
            {
                push(status_);
                phase(MI);
                do_nodma();
            }
            break;
        case MI:
            if(cmd == ICCS)
            {
                push(0);
                raise(FC);
            }
            break;
    }
}

void Esp::complete(u8 status)
{
    len_ = 0;
    status_ = status;
    ti_size_ = 0;
    switch(r_[CMD] & 0x7f)
    {
        case SEL: case SELATN: r_[RINTR] |= BS | FC; r_[RSEQ] = 4; break;
        case TI: r_[CMD] = 0; break;
    }
    phase(ST);
    request_ = device_ = false;
    raise(BS);
}

/* The command's data is ready, or all of it has moved. */
void Esp::next_data()
{
    if(!request_) return;
    if(delivered_)
    {
        disk_->finish();
        complete(disk_->status());
        return;
    }
    delivered_ = true;
    len_ = total_;
    buf_ = disk_->data();
    if(!data_ready_)
    {
        data_ready_ = true;
        switch(r_[CMD] & 0x7f)
        {
            case SEL: case SELATN: r_[RSEQ] = 4; raise(BS | FC); break;
            case SELATNS: r_[RSEQ] = 1; raise(BS); break;
            case TI: r_[CMD] = 0; raise(BS); break;
        }
    }
    if(r_[CMD] == (TI | DMA)) { ti_check(); do_dma(); }
    else if(r_[CMD] == TI) do_nodma();
}

void Esp::run(u8 cmd)
{
    dma_ = cmd & DMA;
    if(dma_)
    {
        u32 n = w_[TCLO] | w_[TCMID] << 8 | w_[TCHI] << 16;
        set_tc(n ? n : 0x10000);
    }
    switch(cmd & 0x7f)
    {
        case 0x01: fifo_.reset(); break;
        case 0x02: soft_reset(); break;
        case 0x03:
            request_ = device_ = false;
            if(!(w_[CFG1] & 0x40)) raise(RST);
            break;
        case TI:
            transfer();
            if(!dma_ && phase() == DO_ && request_ && len_)
            {
                u32 n = pop(buf_, std::min(len_, 16u));
                data_taken(n);
                ti_size_ += n;
                if(len_ == 0) { next_data(); break; }
                raise(BS);
            }
            break;
        case ICCS: case PAD: transfer(); break;
        case MSGACC:
            initiator_ = false;
            r_[RSEQ] = r_[RFLAGS] = 0;
            raise(DC);
            break;
        case SEL:
            if(select()) { phase(CD); cdb_offset_ = 0; transfer(); }
            break;
        case SELATN:
            if(select()) { phase(MO); transfer(); }
            break;
        case SELATNS:
            if(select()) { phase(MO); cdb_offset_ = 0; transfer(); }
            break;
        case 0x44: r_[RINTR] = 0; break;
        case 0x45: r_[RINTR] = 0; irq(true); break;
    }
}

u32 Esp::read(int reg)
{
    switch(reg)
    {
        case FIFO: r_[FIFO] = fifo_.pop(); update_drq(); return r_[FIFO];
        case RINTR:
        {
            u8 v = r_[RINTR];
            r_[RINTR] = 0;
            irq(false);
            r_[RSTAT] &= STAT_TC | 7;
            return v;
        }
        case RFLAGS: return fifo_.used;
        case TCHI: return tchi_ ? r_[TCHI] : 4;                /* chip id until written */
        default: return r_[reg];
    }
}

void Esp::write(int reg, u8 v)
{
    switch(reg)
    {
        case TCHI: tchi_ = true; /* fall through */
        case TCLO: case TCMID: r_[RSTAT] &= ~STAT_TC; break;
        case FIFO:
            if(fifo_.room()) push(v);
            do_nodma();
            break;
        case CMD:
        {
            r_[CMD] = v;
            int group = v >> 4 & 7;
            if(group != 0 && group != (initiator_ ? 1 : 4)) { r_[RSTAT] |= 0x40; irq(true); }
            else run(v);
            break;
        }
        case CFG1: case 11: case 12: case 13: case 15: r_[reg] = v; break;
    }
    w_[reg] = v;
}

u32 Esp::pdma_read(int size)
{
    if(size == 4) { u32 hi = pdma_read(2); return hi << 16 | pdma_read(2); }
    u32 v = 0;
    for(int i = 0; i < size; i++) { v = v << 8 | fifo_.pop(); update_drq(); }
    do_dma();
    return v;
}

void Esp::pdma_write(u32 v, int size)
{
    if(size == 4) { pdma_write(v >> 16, 2); pdma_write(v & 0xffff, 2); return; }
    for(int i = size - 1; i >= 0; i--)
    {
        u32 left = tc();
        push(v >> (i * 8));
        if(left && drq_) set_tc(left - 1);
    }
    do_dma();
}

}  // namespace q800
