/* Copyright (c) 2026, youyoutech. */
/* SPDX-License-Identifier: Apache-2.0 */
#ifndef CTRL2_WIRE_H
#define CTRL2_WIRE_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CTRL2_SYNC_1               0xAAU
#define CTRL2_SYNC_2               0x55U
#define CTRL2_VERSION              0x02U
#define CTRL2_MAX_PAYLOAD          2048U
#define CTRL2_FRAME_OVERHEAD       10U
#define CTRL2_MAX_FRAME_SIZE       (CTRL2_MAX_PAYLOAD + CTRL2_FRAME_OVERHEAD)
#define CTRL2_RX_BUFFER_SIZE       4096U

#define CTRL2_TYPE_LOCAL_REQUEST   0x01U
#define CTRL2_TYPE_LOCAL_FINAL     0x02U
#define CTRL2_TYPE_NTN_REQUEST     0x03U
#define CTRL2_TYPE_NTN_FRAGMENT    0x04U
#define CTRL2_TYPE_NTN_ASYNC       0x05U
#define CTRL2_TYPE_EVENT           0x06U
#define CTRL2_TYPE_NTN_FINAL       0x07U
#define CTRL2_TYPE_LOCAL_PENDING   0x08U
#define CTRL2_TYPE_RAW_DATA_REQ    0x09U
#define CTRL2_TYPE_RAW_DATA_ACK    0x0AU
#define CTRL2_TYPE_OTA_REQ         0x0BU
#define CTRL2_TYPE_OTA_RESP        0x0CU
#define CTRL2_TYPE_NTN_OTA_REQ     0x0DU
#define CTRL2_TYPE_NTN_OTA_RESP    0x0EU

static __inline uint16_t ctrl2_crc16_ccitt(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFU;
    size_t i;
    for (i = 0U; i < len; i++) {
        uint8_t bit;
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (bit = 0U; bit < 8U; bit++) {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U)
                                  : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static __inline size_t ctrl2_encode_frame(uint8_t type, uint16_t request_id,
                                          const void *payload, uint16_t payload_len,
                                          uint8_t *out, size_t out_cap)
{
    size_t total = CTRL2_FRAME_OVERHEAD + payload_len;
    uint16_t crc;
    if (out == NULL || payload_len > CTRL2_MAX_PAYLOAD ||
        (payload_len > 0U && payload == NULL) || out_cap < total) {
        return 0U;
    }
    out[0] = CTRL2_SYNC_1;
    out[1] = CTRL2_SYNC_2;
    out[2] = CTRL2_VERSION;
    out[3] = type;
    out[4] = (uint8_t)(request_id >> 8);
    out[5] = (uint8_t)(request_id & 0xFFU);
    out[6] = (uint8_t)(payload_len >> 8);
    out[7] = (uint8_t)(payload_len & 0xFFU);
    if (payload_len > 0U) {
        memcpy(&out[8], payload, payload_len);
    }
    crc = ctrl2_crc16_ccitt(&out[2], 6U + payload_len);
    out[8U + payload_len] = (uint8_t)(crc >> 8);
    out[9U + payload_len] = (uint8_t)(crc & 0xFFU);
    return total;
}

static __inline void ctrl2_encode_raw_ack_payload(uint8_t status, uint8_t error,
                                                  uint16_t accepted_len,
                                                  uint8_t out[4])
{
    out[0] = status;
    out[1] = error;
    out[2] = (uint8_t)(accepted_len >> 8);
    out[3] = (uint8_t)(accepted_len & 0xFFU);
}

static __inline int ctrl2_decode_raw_ack_payload(const uint8_t *in, size_t len,
                                                 uint8_t *out_status,
                                                 uint8_t *out_error,
                                                 uint16_t *out_accepted_len)
{
    if (in == NULL || len != 4U) {
        return 0;
    }
    if (out_status) *out_status = in[0];
    if (out_error) *out_error = in[1];
    if (out_accepted_len) {
        *out_accepted_len = (uint16_t)(((uint16_t)in[2] << 8) | in[3]);
    }
    return 1;
}

typedef void (*ctrl2_frame_cb_t)(void *user, const uint8_t *frame, uint16_t payload_len);

typedef struct {
    uint8_t  buf[CTRL2_RX_BUFFER_SIZE];
    size_t   len;
    uint32_t frames;
    uint32_t crc_errors;
    uint32_t proto_errors;
} ctrl2_stream_t;

static __inline void ctrl2_stream_reset(ctrl2_stream_t *st)
{
    if (st != NULL) {
        st->len = 0U;
    }
}

static __inline void ctrl2_stream_drop_prefix(ctrl2_stream_t *st, size_t count)
{
    if (count >= st->len) {
        st->len = 0U;
        return;
    }
    memmove(st->buf, &st->buf[count], st->len - count);
    st->len -= count;
}

static __inline void ctrl2_stream_parse(ctrl2_stream_t *st, ctrl2_frame_cb_t cb, void *user)
{
    while (st->len >= 2U) {
        size_t sync = 0U;
        uint16_t payload_len;
        size_t frame_len;
        uint16_t expected_crc;
        uint16_t actual_crc;
        while (sync + 1U < st->len &&
               !(st->buf[sync] == CTRL2_SYNC_1 && st->buf[sync + 1U] == CTRL2_SYNC_2)) {
            sync++;
        }
        if (sync > 0U) {
            ctrl2_stream_drop_prefix(st, sync);
        }
        if (st->len < CTRL2_FRAME_OVERHEAD) {
            return;
        }
        if (st->buf[2] != CTRL2_VERSION) {
            ctrl2_stream_drop_prefix(st, 1U);
            st->proto_errors++;
            continue;
        }
        payload_len = (uint16_t)(((uint16_t)st->buf[6] << 8) | st->buf[7]);
        if (payload_len > CTRL2_MAX_PAYLOAD) {
            ctrl2_stream_drop_prefix(st, 1U);
            st->proto_errors++;
            continue;
        }
        frame_len = CTRL2_FRAME_OVERHEAD + payload_len;
        if (st->len < frame_len) {
            return;
        }
        expected_crc = (uint16_t)(((uint16_t)st->buf[8U + payload_len] << 8) |
                                  st->buf[9U + payload_len]);
        actual_crc = ctrl2_crc16_ccitt(&st->buf[2], 6U + payload_len);
        if (expected_crc != actual_crc) {
            st->crc_errors++;
            ctrl2_stream_drop_prefix(st, 1U);
            continue;
        }
        st->frames++;
        if (cb != NULL) {
            cb(user, st->buf, payload_len);
        }
        ctrl2_stream_drop_prefix(st, frame_len);
    }
}

static __inline void ctrl2_stream_feed(ctrl2_stream_t *st, const uint8_t *chunk, size_t count,
                                       ctrl2_frame_cb_t cb, void *user)
{
    if (st == NULL || chunk == NULL || count == 0U) {
        return;
    }
    if (count > sizeof(st->buf) - st->len) {
        st->len = 0U;
        st->proto_errors++;
    }
    if (count <= sizeof(st->buf) - st->len) {
        memcpy(&st->buf[st->len], chunk, count);
        st->len += count;
        ctrl2_stream_parse(st, cb, user);
    }
}

#ifdef __cplusplus
}
#endif

#endif /* CTRL2_WIRE_H */
