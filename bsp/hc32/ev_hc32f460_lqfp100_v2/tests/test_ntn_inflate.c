/* Copyright (c) 2026, youyoutech. SPDX-License-Identifier: Apache-2.0 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ntn_upgrade_inflate.h"

struct mem_sink
{
    uint8_t *buf;
    size_t cap;
    size_t used;
};

static int mem_emit(void *ctx, uint32_t offset, const uint8_t *data, size_t len)
{
    struct mem_sink *s = (struct mem_sink *)ctx;
    if ((size_t)offset != s->used || s->used + len > s->cap)
        return -1;
    memcpy(s->buf + offset, data, len);
    s->used += len;
    return 0;
}

int main(int argc, char **argv)
{
    size_t chunk_sz, raw_len, in_len = 0, cap = 65536, pos = 0;
    uint8_t *in_buf, *out_buf;
    uint8_t win_lo[NTN_INFLATE_HALF_WIN], win_hi[NTN_INFLATE_HALF_WIN];
    struct ntn_inflate st;
    struct mem_sink sink;
    int rc = NTN_INFLATE_OK;

    if (argc < 4)
        return 2;
    chunk_sz = (size_t)strtoul(argv[1], NULL, 10);
    raw_len = (size_t)strtoul(argv[2], NULL, 10);

    FILE *fp = fopen(argv[3], "rb");
    if (!fp)
        return 3;
    in_buf = (uint8_t *)malloc(cap);
    if (!in_buf)
    {
        fclose(fp);
        return 4;
    }
    for (;;)
    {
        size_t n;
        if (in_len == cap)
        {
            uint8_t *nb;
            cap *= 2U;
            nb = (uint8_t *)realloc(in_buf, cap);
            if (!nb)
            {
                free(in_buf);
                fclose(fp);
                return 4;
            }
            in_buf = nb;
        }
        n = fread(in_buf + in_len, 1U, cap - in_len, fp);
        if (n == 0U)
            break;
        in_len += n;
    }
    fclose(fp);

    out_buf = (uint8_t *)malloc(raw_len + 1U);
    if (!out_buf)
    {
        free(in_buf);
        return 4;
    }
    sink.buf = out_buf;
    sink.cap = raw_len;
    sink.used = 0U;

    ntn_inflate_init(&st, win_lo, win_hi, (uint32_t)raw_len);
    while (pos < in_len)
    {
        size_t step = in_len - pos;
        if (chunk_sz > 0U && step > chunk_sz)
            step = chunk_sz;
        rc = ntn_inflate_push(&st, in_buf + pos, step, mem_emit, &sink);
        if (rc == NTN_INFLATE_ERR)
        {
            free(out_buf);
            free(in_buf);
            return 5;
        }
        pos += step;
        if (rc == NTN_INFLATE_DONE)
            break;
    }
    if (rc != NTN_INFLATE_DONE || pos != in_len || sink.used != raw_len)
    {
        free(out_buf);
        free(in_buf);
        return 6;
    }
    if (argc >= 5)
    {
        FILE *out = fopen(argv[4], "wb");
        if (!out || fwrite(out_buf, 1U, sink.used, out) != sink.used)
        {
            if (out) fclose(out);
            free(out_buf);
            free(in_buf);
            return 7;
        }
        fclose(out);
    }
    free(out_buf);
    free(in_buf);
    return 0;
}
