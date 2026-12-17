/* Ported to MacPhoenix in 2026 from QEMU 11.1, hw/scsi/scsi-disk.c, whose notice is: */
/*
 * SCSI Device emulation
 *
 * Copyright (c) 2006 CodeSourcery.
 * Based on code by Fabrice Bellard
 *
 * Written by Paul Brook
 * Modifications:
 *  2009-Dec-12 Artyom Tarasenko : implemented stamdard inquiry for the case
 *                                 when the allocation length of CDB is smaller
 *                                 than 36.
 *  2009-Oct-13 Artyom Tarasenko : implemented the block descriptor in the
 *                                 MODE SENSE response.
 *
 * This code is licensed under the LGPL.
 *
 * Note that this file only handles the SCSI architecture model and device
 * commands.  Emulation of interface/link layer protocols is handled by
 * the host adapter emulator.
 */
#include "scsi_disk.h"
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

namespace q800 {

ScsiDisk::~ScsiDisk()
{
    sync();
    if(fd_ >= 0) close(fd_);
}

void ScsiDisk::sync()
{
    if(fd_ >= 0) fsync(fd_);
}

bool ScsiDisk::open(const std::string &path, std::string *error)
{
    fd_ = ::open(path.c_str(), O_RDWR);
    struct stat st;
    if(fd_ < 0 || fstat(fd_, &st) || st.st_size < 512)
    {
        *error = "The disk image could not be opened for writing: " + path;
        return false;
    }
    /* Two machines on one disk would destroy its file system. */
    struct flock lock = {};
    lock.l_type = F_WRLCK;
    lock.l_whence = SEEK_SET;
    if(fcntl(fd_, F_SETLK, &lock))
    {
        *error = "The disk image is in use by another copy of this application: " + path;
        return false;
    }
    blocks_ = (u32)(st.st_size / 512);
    return true;
}

int ScsiDisk::give(const u8 *p, u32 n, u32 max)
{
    n = std::min(n, max);
    memcpy(room(n), p, n);
    return (int)n;
}

int ScsiDisk::mode_sense(const u8 *cdb, u32 max)
{
    bool six = cdb[0] == 0x1a;
    int page = cdb[2] & 0x3f, control = cdb[2] >> 6;
    if(control == 3) return fail(5, 0x24);
    u8 out[96] = {};
    u32 n = six ? 4 : 8;
    if(!(cdb[1] & 8))
    {
        out[n - 1] = 8;
        u32 count = blocks_ > 0xffffff ? 0 : blocks_;
        const u8 d[8] = { 0, (u8)(count >> 16), (u8)(count >> 8), (u8)count, 0, 0, 2, 0 };
        memcpy(out + n, d, 8);
        n += 8;
    }
    bool found = false;
    auto add = [&](int p, u8 size) -> u8 * {                 /* a page to fill in, or null */
        if(page != p && page != 0x3f) return nullptr;
        found = true;
        out[n] = p;
        out[n + 1] = size;
        n += 2 + size;
        return out + n - size;
    };
    if(u8 *p = add(0, 2)) p[0] = p[1] = control == 1 ? 0xff : 0;   /* Apple HD SC Setup asks for it */
    if(u8 *p = add(1, 10)) p[0] = control == 1 ? 0 : 0x80;
    if(u8 *p = add(4, 0x16); p && control != 1)
    {
        const u32 heads = 16, sectors = 63, cyls = std::min(blocks_ / (heads * sectors), 0xffffu);
        p[1] = p[5] = p[8] = cyls >> 8;
        p[2] = p[6] = p[9] = cyls;
        p[3] = heads;
        p[11] = 200;
        p[12] = p[13] = p[14] = 0xff;
        p[18] = 5400 >> 8;
        p[19] = 5400 & 0xff;
    }
    if(u8 *p = add(8, 0x12)) p[0] = 4;
    if(!found) return fail(5, 0x24);
    if(six) out[0] = n - 1;
    else { out[0] = (n - 2) >> 8; out[1] = n - 2; }
    return give(out, n, max);
}

int ScsiDisk::start(const u8 *cdb, int lun)
{
    to_disk_ = false;
    status_ = 0;
    size_ = 0;
    u32 alloc = cdb[0] >= 0x20 ? cdb[7] << 8 | cdb[8] : cdb[4];
    lun |= cdb[1] >> 5;
    if(lun && cdb[0] != 0x12 && cdb[0] != 0x03) return fail(5, 0x25);

    switch(cdb[0])
    {
        case 0x03:                                           /* request sense */
        {
            u8 d[18] = { 0x70 };
            d[2] = lun ? 5 : sense_[0];
            d[7] = 10;
            d[12] = lun ? 0x25 : sense_[1];
            sense_[0] = sense_[1] = 0;
            return give(d, sizeof d, alloc ? alloc : 4);
        }
        case 0x12:                                           /* inquiry */
        {
            if(cdb[1] & 1) return fail(5, 0x24);
            u8 d[36] = { (u8)(lun ? 0x7f : 0), 0, 2, 2, 31 };
            memcpy(&d[8], " SEAGATE          ST225N1.0 ", 28);
            return give(d, sizeof d, alloc);
        }
        case 0x1a: case 0x5a: return mode_sense(cdb, alloc);
        case 0x15: case 0x55:                                /* mode select: accepted, ignored */
            room(alloc);
            return -(int)alloc;
        case 0x25:                                           /* read capacity */
        {
            u32 last = blocks_ - 1;
            const u8 d[8] = { (u8)(last >> 24), (u8)(last >> 16), (u8)(last >> 8), (u8)last, 0, 0, 2, 0 };
            return give(d, 8, 8);
        }
        case 0x08: case 0x0a: case 0x28: case 0x2a: case 0x2e:
        {
            u32 n;
            if(cdb[0] < 0x20) { lba_ = (cdb[1] & 0x1f) << 16 | cdb[2] << 8 | cdb[3]; n = cdb[4] ? cdb[4] : 256; }
            else { lba_ = (u32)cdb[2] << 24 | cdb[3] << 16 | cdb[4] << 8 | cdb[5]; n = alloc; }
            if((uint64_t)lba_ + n > blocks_) return fail(5, 0x21);
            if(!n) return 0;
            room(n * 512);
            if(cdb[0] != 0x08 && cdb[0] != 0x28) { to_disk_ = true; return -(int)size_; }
            if(pread(fd_, data(), size_, (off_t)lba_ * 512) != (ssize_t)size_) return fail(3, 0x11);
            return (int)size_;
        }
        case 0x35: sync(); return 0;                         /* synchronize cache */
        case 0x00: case 0x01: case 0x04: case 0x0b: case 0x16: case 0x17:
        case 0x1b: case 0x1e: case 0x2b: case 0x2f:
            return 0;   /* ready, rezero, format, seek, reserve, release, start/stop, lock, verify */
        default:
            return fail(5, 0x20);
    }
}

void ScsiDisk::finish()
{
    if(to_disk_ && pwrite(fd_, data(), size_, (off_t)lba_ * 512) != (ssize_t)size_) fail(3, 0x0c);
}

}  // namespace q800
