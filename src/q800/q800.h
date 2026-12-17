/*
 * q800.h - a Macintosh Quadra 800 for systems that drive the hardware
 * themselves (A/UX): the mame-68k 68040 with its MMU on, Apple's ROM
 * unpatched, and the board's devices. The ROM machine in src/core patches
 * the ROM and has no devices; this one shares only cpu::Core with it.
 *
 * Copyright (C) 2026 MacPhoenix contributors. GPL-2.0-or-later. The device
 * behaviour follows QEMU's q800 machine (each file names its origin).
 */
#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace q800 {

/* A TCP port of the host's 127.0.0.1 that leads to one of the guest's. */
struct PortForward { int host, guest; };

struct Options
{
    std::string rom, pram;         /* files; pram (256 bytes) is written back */
    std::vector<std::string> disks; /* raw images, SCSI IDs from 1 */
    int ram_mb = 128;
    bool network = false;          /* user mode; see net.h */
    std::vector<PortForward> forwards;
    bool verbose = false;
};

struct Frame
{
    int width = 0, height = 0;
    std::vector<uint32_t> pixels;  /* 0xffRRGGBB */
};

class Machine
{
public:
    /* Null and a message when a file is missing or wrong. */
    static std::unique_ptr<Machine> create(const Options &, std::string *error);
    virtual ~Machine() = default;

    /* Runs on the calling thread until the guest powers off or stop(). */
    virtual void run() = 0;
    virtual void stop() = 0;                        /* any thread */

    /* Input, any thread. key: ADB key code. pointer: guest pixels, absolute. */
    virtual void key(int adb_code, bool down) = 0;
    virtual void pointer(int x, int y) = 0;
    virtual void button(bool down) = 0;
    /* The guest's own cursor is following the host's (a Toolbox runs). */
    virtual bool tracking() = 0;

    /* The screen now; false when nothing changed since the last call. */
    virtual bool frame(Frame &) = 0;
    /* 22257 Hz unsigned 8-bit stereo; returns the sample pairs written. */
    virtual int audio(uint8_t *out, int pairs) = 0;
    virtual std::string status() = 0;               /* for tests: PC, SR, speed */
};

}  // namespace q800
