/* Copyright (c) 2026, youyoutech. SPDX-License-Identifier: Apache-2.0 */
#ifndef __NTN_UPGRADE_INFLATE_H__
#define __NTN_UPGRADE_INFLATE_H__

#include <stddef.h>
#include <stdint.h>

#define NTN_INFLATE_HALF_WIN 16384U
#define NTN_INFLATE_WIN_SIZE 32768U
#define NTN_INFLATE_SECTOR    4096U

enum ntn_inflate_status
{
    NTN_INFLATE_OK = 0,
    NTN_INFLATE_DONE = 1,
    NTN_INFLATE_ERR = -1
};

struct ntn_huff
{
    uint16_t count[16];
    uint16_t symbols[288];
    uint16_t fast[256];
};

typedef int (*ntn_inflate_flush_fn)(void *ctx, uint32_t offset,
                                    const uint8_t *data, size_t length);

struct ntn_inflate
{
    uint8_t *win_lo;
    uint8_t *win_hi;
    uint32_t max_out;
    uint32_t total_out;
    uint32_t flushed_out;
    uint32_t win_pos;
    uint32_t sector_fill;

    uint32_t bitbuf;
    unsigned int bitcnt;
    unsigned int state;
    unsigned int bfinal;
    unsigned int done;

    uint32_t block_len;
    unsigned int hlit;
    unsigned int hdist;
    unsigned int hclen;
    unsigned int idx;
    unsigned int rep_sym;
    unsigned int sym;
    unsigned int match_len;
    unsigned int match_dist;
    unsigned int extra;

    unsigned int cur_len;
    uint32_t cur_code;
    uint32_t cur_first;
    unsigned int cur_index;

    struct ntn_huff lit_huff;
    struct ntn_huff dist_huff;
    uint8_t lengths[320];
};

void ntn_inflate_init(struct ntn_inflate *st, uint8_t *win_lo,
                      uint8_t *win_hi, uint32_t expected_total);
enum ntn_inflate_status ntn_inflate_push(struct ntn_inflate *st,
                                         const uint8_t *in, size_t in_len,
                                         ntn_inflate_flush_fn flush_cb, void *ctx);

#endif /* __NTN_UPGRADE_INFLATE_H__ */
