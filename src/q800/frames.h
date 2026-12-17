/*
 * frames.h - Ethernet frames on their way from one thread to another.
 *
 * Copyright (C) 2026 MacPhoenix contributors.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#pragma once
#include "defs.h"
#include <atomic>
#include <cstring>
#include <vector>

namespace q800 {

/* A ring of fixed slots: no allocation and no lock on the CPU's thread. One
 * thread calls push(), one thread the rest. */
class FrameRing
{
public:
    static const u32 COUNT = 256, SIZE = 1600;
    bool push(const u8 *p, size_t n)                         /* false: full or too long, dropped */
    {
        u32 in = in_.load(std::memory_order_relaxed);
        if(n > SIZE || in - out_.load(std::memory_order_acquire) == COUNT) return false;
        Slot &s = slots_[in % COUNT];
        memcpy(s.data, p, s.size = (u32)n);
        in_.store(in + 1, std::memory_order_release);
        return true;
    }
    bool empty() const { return in_.load(std::memory_order_acquire) == out_.load(std::memory_order_relaxed); }
    const u8 *data() const { return slots_[out_ % COUNT].data; }     /* the oldest frame */
    size_t size() const { return slots_[out_ % COUNT].size; }
    void pop() { out_.store(out_ + 1, std::memory_order_release); }
    void clear() { while(!empty()) pop(); }

private:
    struct Slot { u32 size; u8 data[SIZE]; };
    std::vector<Slot> slots_{COUNT};
    std::atomic<u32> in_{0}, out_{0};
};

}  // namespace q800
