/* Copyright (c) 2026, youyoutech.
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef __NTN_UPGRADE_WIRE_H__
#define __NTN_UPGRADE_WIRE_H__

#include <stddef.h>
#include <stdint.h>

#define NUPG_VERSION        1U
#define NUPG_HEADER_SIZE   18U
#define NUPG_OVERHEAD      22U
#define NUPG_MAX_PAYLOAD 1024U
#define NUPG_MAX_FRAME   (NUPG_OVERHEAD + NUPG_MAX_PAYLOAD)

enum nupg_type
{
    NUPG_HELLO = 0x01,
    NUPG_BEGIN = 0x02,
    NUPG_GET_BACKUP = 0x03,
    NUPG_BLOCK_BEGIN = 0x04,
    NUPG_BLOCK_DATA = 0x05,
    NUPG_BLOCK_COMMIT = 0x06,
    NUPG_FINISH_CACHE = 0x07,
    NUPG_ABORT = 0x08,
    NUPG_INSTALL = 0x09,
    NUPG_PROBE = 0x0a,
    NUPG_SET_BAUD = 0x0b,
    NUPG_REUSE_CACHE = 0x0c,
    NUPG_ACK = 0x80,
    NUPG_ERROR = 0x81
};

struct nupg_frame
{
    uint8_t type;
    uint32_t session;
    uint32_t sequence;
    uint16_t payload_size;
    const uint8_t *payload;
};

/* Encode into separate caller-owned storage. Return zero on error. */
size_t nupg_encode(uint8_t *wire, size_t capacity, const struct nupg_frame *frame);

/* Decode exactly one complete frame. The payload view borrows the wire buffer. */
int nupg_decode(struct nupg_frame *frame, const uint8_t *wire, size_t size);
uint32_t nupg_crc32(const uint8_t *data, size_t size);

#endif /* __NTN_UPGRADE_WIRE_H__ */
