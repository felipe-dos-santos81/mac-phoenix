/*
 * pointer.cpp - see pointer.h.
 *
 * Copyright (C) 2026 MacPhoenix contributors.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "pointer.h"
#include <cstdlib>

namespace q800 {

/*
 * The host pointer is never captured. While the Mac Toolbox runs, its cursor
 * position (MTemp) is in its low-memory page; every poll steers towards the
 * host pointer from there, so nothing drifts, and a click waits until the
 * cursor has arrived. Without a Toolbox the cursor is tracked blind and
 * pinned to an edge to synchronize. SCALE is relative units per pixel with
 * Mouse Tracking "Very Slow".
 */
const int SCALE = 119, STEP = 63, EDGE = 4;

void Pointer::flush()
{
    queue_.clear();
    buttons_ = last_;
    dx_ = dy_ = home_x_ = home_y_ = 0;
    est_x_ = est_y_ = -1;
}

bool Pointer::live()
{
    /* Ticks stand still in the page of a Toolbox that is gone. */
    u32 t = ram_.read32((u32)page_ + 0x16a);
    i64 now = clock_();
    if(t != ticks_) { ticks_ = t; alive_ = now; return true; }
    return now - alive_ < SECOND;
}

void Pointer::find()
{
    auto is_page = [&](u32 p) {
        return ram_.read32(p + 0x2ae) == ROM_BASE && ram_.read32(p + 0x834) == 0 &&
               ram_.read16(p + 0x838) == screen_.height() && ram_.read16(p + 0x83a) == screen_.width();
    };
    i64 now = clock_();
    if(page_ >= 0)
    {
        if(is_page((u32)page_) && live()) return;
        lose();
    }
    if(now - scan_ < SECOND / 10) return;
    for(auto &c : candidates_)
        if(is_page(c.first) && ram_.read32(c.first + 0x16a) != c.second)
        {
            page_ = c.first;
            ticks_ = ram_.read32(c.first + 0x16a);
            alive_ = now;
            wait_ = 0;
            return;
        }
    if(!candidates_.empty() && now - scan_ < SECOND) return;
    scan_ = now;
    candidates_.clear();
    for(u32 p = 0; p < ram_.size && candidates_.size() < 8; p += 4096)
        if(is_page(p)) candidates_.push_back({ p, ram_.read32(p + 0x16a) });
}

void Pointer::move(int x, int y)
{
    find();
    target_x_ = x;
    target_y_ = y;
    if(page_ >= 0) { home_x_ = home_y_ = dx_ = dy_ = 0; return; }
    auto axis = [](int target, int size, int &est, int &acc, int &home) {
        if(est < 0 || target < EDGE)
        {
            home = -((est < 0 ? size : est) + 64) * 4 / 3;
            acc = est = 0;
        }
        else if(target >= size - EDGE)
        {
            home = (size - 1 - est + 64) * 4 / 3;
            acc = 0;
            est = size - 1;
        }
        acc += target * SCALE / 100 - est * SCALE / 100;
        est = target;
    };
    axis(x, screen_.width(), est_x_, dx_, home_x_);
    axis(y, screen_.height(), est_y_, dy_, home_y_);
}

bool Pointer::has_data()
{
    if(page_ >= 0 && target_x_ >= 0 &&
       (ram_.read16((u32)page_ + 0x828) != target_y_ || ram_.read16((u32)page_ + 0x82a) != target_x_))
        return true;
    return !queue_.empty() || dx_ || dy_ || home_x_ || home_y_;
}

int Pointer::poll(u8 *obuf)
{
    int dx = 0, dy = 0;
    while(!queue_.empty() && queue_[0] == last_) queue_.erase(queue_.begin());
    bool button = queue_.empty() ? buttons_ : queue_[0];

    if(target_x_ >= 0 && page_ < 0) find();
    if(page_ >= 0 && !live()) lose();
    if(page_ >= 0 && target_x_ >= 0)
    {
        int v = (int16_t)ram_.read16((u32)page_ + 0x828), h = (int16_t)ram_.read16((u32)page_ + 0x82a);
        int ex = target_x_ - h, ey = target_y_ - v;
        far_ = abs(ex) + abs(ey) > 2;
        if(wait_ > 0 && h == last_h_ && v == last_v_)
            wait_--;                                        /* the last step is still on its way */
        else
        {
            dx = ex * SCALE / 100;
            dy = ey * SCALE / 100;
            if(ex && !dx) dx = ex > 0 ? 1 : -1;
            if(ey && !dy) dy = ey > 0 ? 1 : -1;
            int sum = abs(dx) + abs(dy);
            if(sum > STEP) { dx = dx * STEP / sum; dy = dy * STEP / sum; }
            wait_ = dx || dy ? 3 : 0;
            last_h_ = h;
            last_v_ = v;
        }
        if(button != last_ && far_ && hold_ < 50) { button = last_; hold_++; }
        else hold_ = 0;
    }
    else if(home_x_ || home_y_)
    {
        dx = std::clamp(home_x_, -63, 63);
        dy = std::clamp(home_y_, -63, 63);
        home_x_ -= dx;
        home_y_ -= dy;
    }
    else
    {
        dx = dx_;
        dy = dy_;
        int sum = abs(dx) + abs(dy);
        if(sum > STEP) { dx = dx * STEP / sum; dy = dy * STEP / sum; }
        dx_ -= dx;
        dy_ -= dy;
    }
    if(button == last_ && !dx && !dy) return 0;
    last_ = button;
    if(!queue_.empty() && queue_[0] == button) queue_.erase(queue_.begin());
    obuf[0] = (dy & 0x7f) | (button ? 0 : 0x80);
    obuf[1] = (dx & 0x7f) | 0x80;
    return 2;
}

}  // namespace q800
