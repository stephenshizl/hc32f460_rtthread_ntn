/* Copyright (c) 2026, youyoutech. SPDX-License-Identifier: Apache-2.0 */
#include "ntn_upgrade_inflate.h"
#include <string.h>

static const uint8_t s_clen_order[19] = {
    16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15
};
static const uint16_t s_len_base[29] = {
    3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31,
    35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258
};
static const uint8_t s_len_extra[29] = {
    0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2,
    3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0
};
static const uint16_t s_dist_base[30] = {
    1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193,
    257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097, 6145,
    8193, 12289, 16385, 24577
};
static const uint8_t s_dist_extra[30] = {
    0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6,
    7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13
};

static uint8_t *win_addr(const struct ntn_inflate *st, uint32_t pos)
{
    uint32_t idx = pos & (NTN_INFLATE_WIN_SIZE - 1U);
    return (idx & NTN_INFLATE_HALF_WIN) ?
           &st->win_hi[idx & (NTN_INFLATE_HALF_WIN - 1U)] :
           &st->win_lo[idx & (NTN_INFLATE_HALF_WIN - 1U)];
}

static uint8_t reverse8(uint8_t v)
{
    v = (uint8_t)(((v & 0xf0U) >> 4) | ((v & 0x0fU) << 4));
    v = (uint8_t)(((v & 0xccU) >> 2) | ((v & 0x33U) << 2));
    return (uint8_t)(((v & 0xaaU) >> 1) | ((v & 0x55U) << 1));
}

static int build_huff(struct ntn_huff *h, const uint8_t *lengths, unsigned int num)
{
    uint16_t offs[16];
    uint32_t left = 1U;
    uint32_t code = 0U;
    unsigned int len, i;

    memset(h->count, 0, sizeof(h->count));
    memset(h->fast, 0, sizeof(h->fast));
    for (i = 0U; i < num; ++i)
    {
        if (lengths[i] > 15U)
            return -1;
        h->count[lengths[i]]++;
    }
    h->count[0] = 0U;

    for (len = 1U; len <= 15U; ++len)
    {
        left <<= 1;
        if (h->count[len] > left)
            return -1;
        left -= h->count[len];
    }

    offs[1] = 0U;
    for (len = 1U; len < 15U; ++len)
        offs[len + 1U] = (uint16_t)(offs[len] + h->count[len]);

    for (i = 0U; i < num; ++i)
    {
        if (lengths[i] != 0U)
            h->symbols[offs[lengths[i]]++] = (uint16_t)i;
    }

    /* Build 8-bit O(1) lookup table for short canonical codes. */
    i = 0U;
    for (len = 1U; len <= 8U; ++len)
    {
        unsigned int cnt = h->count[len];
        while (cnt-- > 0U)
        {
            uint16_t sym = h->symbols[i++];
            uint16_t entry = (uint16_t)((len << 12) | sym);
            uint32_t rev = (uint32_t)(reverse8((uint8_t)(code << (8U - len))));
            uint32_t step = 1U << len;
            uint32_t fill;

            for (fill = rev; fill < 256U; fill += step)
                h->fast[fill] = entry;
            code++;
        }
        code <<= 1;
    }
    return 0;
}

static void build_fixed_huff(struct ntn_inflate *st)
{
    unsigned int i;

    for (i = 0U; i < 144U; ++i) st->lengths[i] = 8U;
    for (; i < 256U; ++i) st->lengths[i] = 9U;
    for (; i < 280U; ++i) st->lengths[i] = 7U;
    for (; i < 288U; ++i) st->lengths[i] = 8U;
    (void)build_huff(&st->lit_huff, st->lengths, 288U);

    for (i = 0U; i < 32U; ++i) st->lengths[i] = 5U;
    (void)build_huff(&st->dist_huff, st->lengths, 32U);
}

static int decode_fast(struct ntn_inflate *st, const struct ntn_huff *h, unsigned int *out_sym)
{
    uint16_t fast = h->fast[st->bitbuf & 0xffU];
    uint32_t code = 0U, first = 0U;
    unsigned int index = 0U, len;

    if (fast != 0U)
    {
        len = fast >> 12;
        st->bitbuf >>= len;
        st->bitcnt -= len;
        *out_sym = fast & 0x0fffU;
        return 0;
    }

    for (len = 1U; len <= 15U; ++len)
    {
        unsigned int cnt = h->count[len];
        code |= (st->bitbuf >> (len - 1U)) & 1U;
        if (code - first < cnt)
        {
            st->bitbuf >>= len;
            st->bitcnt -= len;
            *out_sym = h->symbols[index + (code - first)];
            return 0;
        }
        index += cnt;
        first = (first + cnt) << 1;
        code <<= 1;
    }
    return -1;
}

static int emit_byte(struct ntn_inflate *st, uint8_t b,
                     ntn_inflate_flush_fn flush_cb, void *ctx)
{
    if (st->total_out >= st->max_out)
        return -1;
    *win_addr(st, st->win_pos) = b;
    st->win_pos = (st->win_pos + 1U) & (NTN_INFLATE_WIN_SIZE - 1U);
    st->total_out++;
    st->sector_fill++;
    if (st->sector_fill == NTN_INFLATE_SECTOR)
    {
        uint32_t base_pos = (st->win_pos - NTN_INFLATE_SECTOR) & (NTN_INFLATE_WIN_SIZE - 1U);
        if (flush_cb && flush_cb(ctx, st->flushed_out, win_addr(st, base_pos), NTN_INFLATE_SECTOR) != 0)
            return -1;
        st->flushed_out += NTN_INFLATE_SECTOR;
        st->sector_fill = 0U;
    }
    return 0;
}

static int flush_tail(struct ntn_inflate *st, ntn_inflate_flush_fn flush_cb, void *ctx)
{
    if (st->sector_fill > 0U)
    {
        uint32_t base_pos = (st->win_pos - st->sector_fill) & (NTN_INFLATE_WIN_SIZE - 1U);
        if (flush_cb && flush_cb(ctx, st->flushed_out, win_addr(st, base_pos), st->sector_fill) != 0)
            return -1;
        st->flushed_out += st->sector_fill;
        st->sector_fill = 0U;
    }
    return 0;
}

void ntn_inflate_init(struct ntn_inflate *st, uint8_t *win_lo,
                      uint8_t *win_hi, uint32_t expected_total)
{
    memset(st, 0, sizeof(*st));
    st->win_lo = win_lo;
    st->win_hi = win_hi;
    st->max_out = expected_total;
}

#define REFILL() \
    do { \
        while (st->bitcnt <= 24U && in_pos < in_len) { \
            st->bitbuf |= (uint32_t)in[in_pos++] << st->bitcnt; \
            st->bitcnt += 8U; \
        } \
    } while (0)

#define NEED_BITS(n, st_id) \
    do { \
        case (st_id): \
        while (st->bitcnt < (unsigned int)(n)) { \
            if (in_pos >= in_len) { \
                st->state = (st_id); \
                return NTN_INFLATE_OK; \
            } \
            st->bitbuf |= (uint32_t)in[in_pos++] << st->bitcnt; \
            st->bitcnt += 8U; \
        } \
    } while (0)

#define PEEK_BITS(n) (st->bitbuf & ((1UL << (n)) - 1UL))
#define DROP_BITS(n) do { st->bitbuf >>= (n); st->bitcnt -= (unsigned int)(n); } while (0)

#define DECODE_SYM(huff_ptr, st_id) \
    do { \
        REFILL(); \
        if (st->bitcnt >= 15U) { \
            if (decode_fast(st, (huff_ptr), &st->sym) != 0) return NTN_INFLATE_ERR; \
        } else { \
            uint16_t fast_e; \
            fast_e = (st->bitcnt >= 8U) ? (huff_ptr)->fast[st->bitbuf & 0xffU] : 0U; \
            if (fast_e != 0U && (unsigned int)(fast_e >> 12) <= st->bitcnt) { \
                DROP_BITS(fast_e >> 12); \
                st->sym = fast_e & 0x0fffU; \
            } else { \
                st->cur_len = 1U; \
                st->cur_code = 0U; \
                st->cur_first = 0U; \
                st->cur_index = 0U; \
                for (;;) { \
                    unsigned int cnt_l; \
                    if (st->cur_len > 15U) return NTN_INFLATE_ERR; \
                    case (st_id): \
                    if (st->bitcnt < 1U) { \
                        if (in_pos >= in_len) { \
                            st->state = (st_id); \
                            return NTN_INFLATE_OK; \
                        } \
                        st->bitbuf |= (uint32_t)in[in_pos++] << st->bitcnt; \
                        st->bitcnt += 8U; \
                    } \
                    st->cur_code |= PEEK_BITS(1U); \
                    DROP_BITS(1U); \
                    cnt_l = (huff_ptr)->count[st->cur_len]; \
                    if (st->cur_code - st->cur_first < cnt_l) { \
                        st->sym = (huff_ptr)->symbols[st->cur_index + (st->cur_code - st->cur_first)]; \
                        break; \
                    } \
                    st->cur_index += cnt_l; \
                    st->cur_first = (st->cur_first + cnt_l) << 1; \
                    st->cur_code <<= 1; \
                    st->cur_len++; \
                } \
            } \
        } \
    } while (0)

enum ntn_inflate_status ntn_inflate_push(struct ntn_inflate *st,
                                         const uint8_t *in, size_t in_len,
                                         ntn_inflate_flush_fn flush_cb, void *ctx)
{
    size_t in_pos = 0U;

    if (!st || !st->win_lo || !st->win_hi)
        return NTN_INFLATE_ERR;
    if (st->done)
        return in_len == 0U ? NTN_INFLATE_DONE : NTN_INFLATE_ERR;
    if (in_len == 0U)
        return NTN_INFLATE_OK;

    switch (st->state)
    {
    case 0:
        for (;;)
        {
            unsigned int btype;

            NEED_BITS(3U, 1);
            st->bfinal = (unsigned int)PEEK_BITS(1U);
            DROP_BITS(1U);
            btype = (unsigned int)PEEK_BITS(2U);
            DROP_BITS(2U);

            if (btype == 3U)
                return NTN_INFLATE_ERR;

            if (btype == 0U)
            {
                uint32_t nlen;
                DROP_BITS(st->bitcnt & 7U);
                NEED_BITS(16U, 2);
                st->block_len = PEEK_BITS(16U);
                DROP_BITS(16U);
                NEED_BITS(16U, 3);
                nlen = PEEK_BITS(16U);
                DROP_BITS(16U);
                if ((st->block_len ^ 0xffffU) != nlen)
                    return NTN_INFLATE_ERR;

                while (st->block_len > 0U)
                {
                    uint8_t b;
                    if (st->bitcnt >= 8U)
                    {
                        b = (uint8_t)PEEK_BITS(8U);
                        DROP_BITS(8U);
                    }
                    else
                    {
                        case 4:
                        if (in_pos >= in_len)
                        {
                            st->state = 4;
                            return NTN_INFLATE_OK;
                        }
                        b = in[in_pos++];
                    }
                    if (emit_byte(st, b, flush_cb, ctx) != 0)
                        return NTN_INFLATE_ERR;
                    st->block_len--;
                }
            }
            else
            {
                if (btype == 1U)
                {
                    build_fixed_huff(st);
                }
                else
                {
                    NEED_BITS(14U, 5);
                    st->hlit = (unsigned int)PEEK_BITS(5U) + 257U;
                    DROP_BITS(5U);
                    st->hdist = (unsigned int)PEEK_BITS(5U) + 1U;
                    DROP_BITS(5U);
                    st->hclen = (unsigned int)PEEK_BITS(4U) + 4U;
                    DROP_BITS(4U);
                    if (st->hlit > 286U || st->hdist > 30U)
                        return NTN_INFLATE_ERR;

                    memset(st->lengths, 0, 19U);
                    for (st->idx = 0U; st->idx < st->hclen; ++st->idx)
                    {
                        NEED_BITS(3U, 6);
                        st->lengths[s_clen_order[st->idx]] = (uint8_t)PEEK_BITS(3U);
                        DROP_BITS(3U);
                    }
                    if (build_huff(&st->lit_huff, st->lengths, 19U) != 0)
                        return NTN_INFLATE_ERR;

                    st->idx = 0U;
                    while (st->idx < st->hlit + st->hdist)
                    {
                        unsigned int rep;
                        uint8_t val;

                        rep = 0U;
                        val = 0U;

                        DECODE_SYM(&st->lit_huff, 7);
                        if (st->sym < 16U)
                        {
                            st->lengths[st->idx++] = (uint8_t)st->sym;
                            continue;
                        }
                        st->rep_sym = st->sym;
                        if (st->rep_sym == 16U)
                        {
                            if (st->idx == 0U)
                                return NTN_INFLATE_ERR;
                            NEED_BITS(2U, 8);
                            rep = 3U + (unsigned int)PEEK_BITS(2U);
                            DROP_BITS(2U);
                            val = st->lengths[st->idx - 1U];
                        }
                        else if (st->rep_sym == 17U)
                        {
                            NEED_BITS(3U, 9);
                            rep = 3U + (unsigned int)PEEK_BITS(3U);
                            DROP_BITS(3U);
                            val = 0U;
                        }
                        else if (st->rep_sym == 18U)
                        {
                            NEED_BITS(7U, 10);
                            rep = 11U + (unsigned int)PEEK_BITS(7U);
                            DROP_BITS(7U);
                            val = 0U;
                        }
                        else
                            return NTN_INFLATE_ERR;

                        if (st->idx + rep > st->hlit + st->hdist)
                            return NTN_INFLATE_ERR;
                        while (rep-- > 0U)
                            st->lengths[st->idx++] = val;
                    }

                    if (st->lengths[256] == 0U ||
                        build_huff(&st->lit_huff, st->lengths, st->hlit) != 0 ||
                        build_huff(&st->dist_huff, st->lengths + st->hlit, st->hdist) != 0)
                        return NTN_INFLATE_ERR;
                }

                for (;;)
                {
                    DECODE_SYM(&st->lit_huff, 11);
                    if (st->sym < 256U)
                    {
                        if (emit_byte(st, (uint8_t)st->sym, flush_cb, ctx) != 0)
                            return NTN_INFLATE_ERR;
                        continue;
                    }
                    if (st->sym == 256U)
                        break;
                    if (st->sym > 285U)
                        return NTN_INFLATE_ERR;

                    st->sym -= 257U;
                    st->match_len = s_len_base[st->sym];
                    st->extra = s_len_extra[st->sym];
                    if (st->extra > 0U)
                    {
                        NEED_BITS(st->extra, 12);
                        st->match_len += (unsigned int)PEEK_BITS(st->extra);
                        DROP_BITS(st->extra);
                    }

                    DECODE_SYM(&st->dist_huff, 13);
                    if (st->sym >= 30U)
                        return NTN_INFLATE_ERR;
                    st->match_dist = s_dist_base[st->sym];
                    st->extra = s_dist_extra[st->sym];
                    if (st->extra > 0U)
                    {
                        NEED_BITS(st->extra, 14);
                        st->match_dist += (unsigned int)PEEK_BITS(st->extra);
                        DROP_BITS(st->extra);
                    }

                    if (st->match_dist == 0U || st->match_dist > st->total_out ||
                        st->match_dist > NTN_INFLATE_WIN_SIZE)
                        return NTN_INFLATE_ERR;

                    while (st->match_len > 0U)
                    {
                        uint32_t src = (st->win_pos - st->match_dist) & (NTN_INFLATE_WIN_SIZE - 1U);
                        uint8_t b = *win_addr(st, src);
                        if (emit_byte(st, b, flush_cb, ctx) != 0)
                            return NTN_INFLATE_ERR;
                        st->match_len--;
                    }
                }
            }

            if (st->bfinal)
            {
                if (st->total_out != st->max_out || flush_tail(st, flush_cb, ctx) != 0)
                    return NTN_INFLATE_ERR;
                /* Remaining padding bits in the final byte must fit within <8 bits, no extra bytes. */
                if (in_pos != in_len || st->bitcnt >= 8U)
                    return NTN_INFLATE_ERR;
                st->done = 1U;
                return NTN_INFLATE_DONE;
            }
        }
    default:
        return NTN_INFLATE_ERR;
    }
}
