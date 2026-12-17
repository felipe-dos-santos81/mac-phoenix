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
#pragma once
#include "defs.h"
#include <string>
#include <vector>

namespace q800 {

/* A SCSI hard disk on a raw image. */
class ScsiDisk
{
public:
    ScsiDisk() = default;
    ScsiDisk(const ScsiDisk &) = delete;
    ~ScsiDisk();
    bool open(const std::string &path, std::string *error);
    bool present() const { return fd_ >= 0; }
    void sync();

    /* Bytes for the host (> 0) or wanted from it (< 0), in data(); 0: finished, see status(). */
    int start(const u8 *cdb, int lun);
    u8 *data() { return data_.data(); }
    void finish();                                           /* all of them moved */
    u8 status() const { return status_; }

private:
    int fd_ = -1;
    u32 blocks_ = 0;
    u8 sense_[2] = {}, status_ = 0;                          /* sense: key, code */
    std::vector<u8> data_;                                   /* only grows */
    u32 size_ = 0, lba_ = 0;
    bool to_disk_ = false;
    u8 *room(u32 n) { if(data_.size() < n) data_.resize(n); size_ = n; return data_.data(); }
    int give(const u8 *p, u32 n, u32 max);
    int fail(u8 key, u8 code) { sense_[0] = key; sense_[1] = code; status_ = 2; return 0; }
    int mode_sense(const u8 *cdb, u32 max);
};

}  // namespace q800
