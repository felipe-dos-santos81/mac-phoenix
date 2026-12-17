/*
 * net.h - user-mode network for the Quadra 800 (libslirp): 10.0.2.0/24, the
 * host at 10.0.2.2 and its DNS at 10.0.2.3. No privileges needed.
 *
 * Copyright (C) 2026 MacPhoenix contributors. GPL-2.0-or-later.
 */
#pragma once
#include "q800.h"
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <vector>

namespace q800 {

class Net
{
public:
    /* receive() gets Ethernet frames without FCS, on the network's thread. A
     * forwarded port that is taken is logged and left out. Null in a build
     * without libslirp. */
    static std::unique_ptr<Net> create(std::function<void(const uint8_t *, size_t)> receive,
                                       const std::vector<PortForward> &forwards);
    virtual ~Net() = default;
    virtual void send(const uint8_t *frame, size_t size) = 0;   /* any thread */
};

}  // namespace q800
