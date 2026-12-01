/* Copyright (c) 2026, youyoutech. SPDX-License-Identifier: Apache-2.0 */
#include "ntn_upgrade_hash.h"
#include <string.h>

static const uint32_t sha256_constants[64] = {
    0x428a2f98U, 0x71374491U, 0xb5c0fbcfU, 0xe9b5dba5U, 0x3956c25bU, 0x59f111f1U, 0x923f82a4U, 0xab1c5ed5U,
    0xd807aa98U, 0x12835b01U, 0x243185beU, 0x550c7dc3U, 0x72be5d74U, 0x80deb1feU, 0x9bdc06a7U, 0xc19bf174U,
    0xe49b69c1U, 0xefbe4786U, 0x0fc19dc6U, 0x240ca1ccU, 0x2de92c6fU, 0x4a7484aaU, 0x5cb0a9dcU, 0x76f988daU,
    0x983e5152U, 0xa831c66dU, 0xb00327c8U, 0xbf597fc7U, 0xc6e00bf3U, 0xd5a79147U, 0x06ca6351U, 0x14292967U,
    0x27b70a85U, 0x2e1b2138U, 0x4d2c6dfcU, 0x53380d13U, 0x650a7354U, 0x766a0abbU, 0x81c2c92eU, 0x92722c85U,
    0xa2bfe8a1U, 0xa81a664bU, 0xc24b8b70U, 0xc76c51a3U, 0xd192e819U, 0xd6990624U, 0xf40e3585U, 0x106aa070U,
    0x19a4c116U, 0x1e376c08U, 0x2748774cU, 0x34b0bcb5U, 0x391c0cb3U, 0x4ed8aa4aU, 0x5b9cca4fU, 0x682e6ff3U,
    0x748f82eeU, 0x78a5636fU, 0x84c87814U, 0x8cc70208U, 0x90befffaU, 0xa4506cebU, 0xbef9a3f7U, 0xc67178f2U
};

static uint32_t rotate_right(uint32_t word, unsigned int shift)
{
    return (word >> shift) | (word << (32U - shift));
}

static void sha256_block(struct ntn_sha256 *hash)
{
    uint32_t words[64];
    uint32_t a = hash->state[0], b = hash->state[1], c = hash->state[2], d = hash->state[3];
    uint32_t e = hash->state[4], f = hash->state[5], g = hash->state[6], h = hash->state[7];
    unsigned int i;

    for (i = 0; i < 16U; ++i)
    {
        const uint8_t *p = hash->block + 4U * i;
        words[i] = ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
    }
    for (; i < 64U; ++i)
    {
        uint32_t x = words[i - 15U], y = words[i - 2U];
        uint32_t s0 = rotate_right(x, 7) ^ rotate_right(x, 18) ^ (x >> 3);
        uint32_t s1 = rotate_right(y, 17) ^ rotate_right(y, 19) ^ (y >> 10);
        words[i] = words[i - 16U] + s0 + words[i - 7U] + s1;
    }
    for (i = 0; i < 64U; ++i)
    {
        uint32_t t1 = h + (rotate_right(e, 6) ^ rotate_right(e, 11) ^ rotate_right(e, 25))
                    + ((e & f) ^ (~e & g)) + sha256_constants[i] + words[i];
        uint32_t t2 = (rotate_right(a, 2) ^ rotate_right(a, 13) ^ rotate_right(a, 22))
                    + ((a & b) ^ (a & c) ^ (b & c));
        h = g; g = f; f = e; e = d + t1;
        d = c; c = b; b = a; a = t1 + t2;
    }
    hash->state[0] += a; hash->state[1] += b; hash->state[2] += c; hash->state[3] += d;
    hash->state[4] += e; hash->state[5] += f; hash->state[6] += g; hash->state[7] += h;
}

void ntn_sha256_init(struct ntn_sha256 *hash)
{
    static const uint32_t initial[8] = {
        0x6a09e667U, 0xbb67ae85U, 0x3c6ef372U, 0xa54ff53aU,
        0x510e527fU, 0x9b05688cU, 0x1f83d9abU, 0x5be0cd19U
    };
    memcpy(hash->state, initial, sizeof(initial));
    hash->bytes = 0;
}

void ntn_sha256_update(struct ntn_sha256 *hash, const uint8_t *data, size_t length)
{
    while (length > 0U)
    {
        size_t used = (size_t)(hash->bytes % sizeof(hash->block));
        size_t space = sizeof(hash->block) - used;
        size_t count = length < space ? length : space;

        memcpy(hash->block + used, data, count);
        data += count;
        length -= count;
        hash->bytes += count;
        if (count == space)
            sha256_block(hash);
    }
}

void ntn_sha256_finish(struct ntn_sha256 *hash, uint8_t digest[32])
{
    uint8_t padding[64] = { 0x80 };
    uint8_t length[8];
    uint64_t bits = hash->bytes * 8U;
    size_t used = (size_t)(hash->bytes % sizeof(hash->block));
    size_t pad = used < 56U ? 56U - used : 120U - used;
    unsigned int i;

    for (i = 0; i < sizeof(length); ++i)
        length[7U - i] = (uint8_t)(bits >> (8U * i));
    ntn_sha256_update(hash, padding, pad);
    ntn_sha256_update(hash, length, sizeof(length));
    for (i = 0; i < 32U; ++i)
        digest[i] = (uint8_t)(hash->state[i / 4U] >> (24U - 8U * (i % 4U)));
}
