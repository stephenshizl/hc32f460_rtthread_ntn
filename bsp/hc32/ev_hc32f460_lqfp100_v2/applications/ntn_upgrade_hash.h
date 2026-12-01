/* Copyright (c) 2026, youyoutech. SPDX-License-Identifier: Apache-2.0 */
#ifndef __NTN_UPGRADE_HASH_H__
#define __NTN_UPGRADE_HASH_H__

#include <stddef.h>
#include <stdint.h>

struct ntn_sha256
{
    uint32_t state[8];
    uint64_t bytes;
    uint8_t block[64];
};

void ntn_sha256_init(struct ntn_sha256 *hash);
void ntn_sha256_update(struct ntn_sha256 *hash, const uint8_t *data, size_t length);
void ntn_sha256_finish(struct ntn_sha256 *hash, uint8_t digest[32]);

#endif
