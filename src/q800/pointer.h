/*
 * pointer.h - an absolute pointer on a relative ADB mouse.
 *
 * Copyright (C) 2026 MacPhoenix contributors.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#pragma once
#include "dafb.h"
#include "defs.h"
#include <atomic>
#include <utility>
#include <vector>

namespace q800 {

class Pointer
{
public:
    Pointer(Clock clock, const GuestRam &ram, const Dafb &screen) : clock_(std::move(clock)), ram_(ram), screen_(screen) {}
    void move(int x, int y);                                 /* guest pixels */
    void button(bool down)
    {
        buttons_ = down;
        if(queue_.size() < 4) queue_.push_back(down);
        else queue_.back() = down;
    }
    i64 page() const { return page_; }                       /* Toolbox low memory, or -1; any thread */
    /* The mouse on the bus. poll: a Talk R0 reply, 0 or 2 bytes. */
    bool has_data();
    int poll(u8 *obuf);
    void flush();

private:
    static const u32 ROM_BASE = 0x40800000;                  /* the Toolbox's ROMBase */
    Clock clock_;
    const GuestRam &ram_;
    const Dafb &screen_;
    int target_x_ = -1, target_y_ = -1;                      /* where the host pointer is */
    bool buttons_ = false, last_ = false;
    std::vector<u8> queue_;                                  /* button states not sent yet */
    std::atomic<i64> page_{-1};
    i64 scan_ = 0, alive_ = 0;
    u32 ticks_ = 0;
    std::vector<std::pair<u32, u32>> candidates_;
    int wait_ = 0, last_h_ = 0, last_v_ = 0, hold_ = 0;
    bool far_ = false;
    int est_x_ = -1, est_y_ = -1, home_x_ = 0, home_y_ = 0, dx_ = 0, dy_ = 0;   /* without a Toolbox */
    void find();
    bool live();
    void lose() { page_ = -1; candidates_.clear(); scan_ = 0; est_x_ = est_y_ = -1; }
};

}  // namespace q800
