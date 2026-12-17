/*
 * defs.h - what the Quadra 800's devices share.
 *
 * Copyright (C) 2026 MacPhoenix contributors.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#pragma once
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <functional>

namespace q800 {

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef int64_t i64;

const i64 NEVER = INT64_MAX;
const i64 SECOND = 1000000000;
const i64 VBL_NS = 16625800;            /* 60.15 Hz */

typedef std::function<i64()> Clock;     /* the machine's time, in ns; never 0 */
typedef std::function<void(bool)> Line; /* an interrupt or request line */

inline i64 muldiv(i64 a, i64 b, i64 c) { return (i64)((__int128)a * b / c); }

/* The guest's RAM, for the devices that read and write it. */
struct GuestRam
{
    u8 *p = nullptr;
    u32 size = 0;
    u8 *at(u32 a, size_t n) const { return a < size && n <= size - a ? p + a : nullptr; }
    u16 read16(u32 a) const { const u8 *q = at(a, 2); return q ? q[0] << 8 | q[1] : 0; }
    u32 read32(u32 a) const { return (u32)read16(a) << 16 | read16(a + 2); }
};

}  // namespace q800
