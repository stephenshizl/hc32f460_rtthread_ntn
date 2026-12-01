/* Copyright (c) 2026, youyoutech.
 * SPDX-License-Identifier: Apache-2.0
 */

#include "ntn_upgrade_wire.h"
#include <string.h>

static const uint8_t nupg_magic[4] = { 'N', 'U', 'P', 'G' };

static uint32_t get_be32(const uint8_t *data)
{
    return ((uint32_t)data[0] << 24) | ((uint32_t)data[1] << 16) |
           ((uint32_t)data[2] << 8) | data[3];
}

static void put_be32(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)(value >> 24);
    data[1] = (uint8_t)(value >> 16);
    data[2] = (uint8_t)(value >> 8);
    data[3] = (uint8_t)value;
}

static uint32_t nupg_crc32(const uint8_t *data, size_t size)
{
    uint32_t crc = 0xFFFFFFFFU;

    while (size-- > 0U)
    {
        unsigned int bit;

        crc ^= *data++;
        for (bit = 0U; bit < 8U; bit++)
        {
            crc = (crc >> 1) ^ ((crc & 1U) ? 0xEDB88320U : 0U);
        }
    }
    return ~crc;
}

size_t nupg_encode(uint8_t *wire, size_t capacity, const struct nupg_frame *frame)
{
    size_t crc_offset;

    if (wire == NULL || frame == NULL || frame->session == 0U ||
        frame->sequence == 0U || frame->payload_size > NUPG_MAX_PAYLOAD ||
        (frame->payload_size > 0U && frame->payload == NULL) ||
        capacity < NUPG_OVERHEAD + frame->payload_size)
    {
        return 0U;
    }

    memcpy(wire, nupg_magic, sizeof(nupg_magic));
    wire[4] = NUPG_VERSION;
    wire[5] = frame->type;
    wire[6] = 0U;
    wire[7] = 0U;
    put_be32(wire + 8U, frame->session);
    put_be32(wire + 12U, frame->sequence);
    wire[16] = (uint8_t)(frame->payload_size >> 8);
    wire[17] = (uint8_t)frame->payload_size;
    if (frame->payload_size > 0U)
    {
        memcpy(wire + NUPG_HEADER_SIZE, frame->payload, frame->payload_size);
    }
    crc_offset = NUPG_HEADER_SIZE + frame->payload_size;
    put_be32(wire + crc_offset, nupg_crc32(wire + sizeof(nupg_magic),
                                          crc_offset - sizeof(nupg_magic)));
    return NUPG_OVERHEAD + frame->payload_size;
}

int nupg_decode(struct nupg_frame *frame, const uint8_t *wire, size_t size)
{
    struct nupg_frame parsed;
    size_t crc_offset;

    if (frame == NULL || wire == NULL || size < NUPG_OVERHEAD ||
        size > NUPG_MAX_FRAME || memcmp(wire, nupg_magic, sizeof(nupg_magic)) != 0 ||
        wire[4] != NUPG_VERSION || wire[6] != 0U || wire[7] != 0U)
    {
        return -1;
    }

    parsed.type = wire[5];
    parsed.session = get_be32(wire + 8U);
    parsed.sequence = get_be32(wire + 12U);
    parsed.payload_size = ((uint16_t)wire[16] << 8) | wire[17];
    crc_offset = NUPG_HEADER_SIZE + parsed.payload_size;
    if (parsed.session == 0U || parsed.sequence == 0U ||
        size != NUPG_OVERHEAD + parsed.payload_size ||
        get_be32(wire + crc_offset) != nupg_crc32(wire + sizeof(nupg_magic),
                                                  crc_offset - sizeof(nupg_magic)))
    {
        return -1;
    }
    parsed.payload = wire + NUPG_HEADER_SIZE;
    *frame = parsed;
    return 0;
}
