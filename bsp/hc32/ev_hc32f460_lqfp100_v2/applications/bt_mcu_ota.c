/* Copyright (c) 2026, youyoutech. */
/* SPDX-License-Identifier: Apache-2.0 */
#include "bt_mcu_ota.h"

#include <stdio.h>
#include <string.h>

static uint32_t read_be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) |
           ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8)  |
           (uint32_t)p[3];
}

static void write_be32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)((v >> 24) & 0xFFU);
    p[1] = (uint8_t)((v >> 16) & 0xFFU);
    p[2] = (uint8_t)((v >> 8)  & 0xFFU);
    p[3] = (uint8_t)(v & 0xFFU);
}

static size_t encode_resp_hdr(uint8_t *out, size_t cap,
                              uint8_t op, uint8_t err, uint8_t state,
                              uint32_t session_id, uint32_t next_off, uint32_t total_size)
{
    if (out == NULL || cap < BT_OTA_RESP_HDR_LEN) {
        return 0U;
    }
    out[0] = op;
    out[1] = (err == BT_OTA_ERR_OK) ? 0U : 1U;
    out[2] = err;
    out[3] = state;
    write_be32(&out[4], session_id);
    write_be32(&out[8], next_off);
    write_be32(&out[12], total_size);
    return BT_OTA_RESP_HDR_LEN;
}

static int bridge_identity_valid(uint32_t boot_id, uint16_t conn_seq, uint8_t sync_seq)
{
    (void)sync_seq;
    return (boot_id != 0U && conn_seq != 0U) ? 1 : 0;
}

static int owner_matches(const bt_mcu_ota_ctx_t *ctx,
                         uint32_t boot_id, uint16_t conn_seq, uint8_t sync_seq)
{
    return bridge_identity_valid(boot_id, conn_seq, sync_seq) &&
           ctx->owner_boot_id == boot_id &&
           ctx->owner_conn_seq == conn_seq &&
           ctx->owner_sync_seq == sync_seq;
}

static void release_excl(bt_mcu_ota_ctx_t *ctx)
{
    if (ctx->exclusive_held) {
        ctx->exclusive_held = 0U;
        if (ctx->ops != NULL && ctx->ops->release_exclusive != NULL) {
            ctx->ops->release_exclusive(ctx->user);
        }
    }
}

static void clear_session(bt_mcu_ota_ctx_t *ctx)
{
    ctx->in_op = 0U;
    ctx->erasing = 0U;
    ctx->state = BT_OTA_STATE_IDLE;
    ctx->owner_boot_id = 0U;
    ctx->owner_conn_seq = 0U;
    ctx->owner_sync_seq = 0U;
    ctx->session_id = 0U;
    ctx->total_size = 0U;
    ctx->received = 0U;
    ctx->last_chunk_off = 0U;
    ctx->last_chunk_len = 0U;
    memset(ctx->expected_sha256, 0, sizeof(ctx->expected_sha256));
    memset(ctx->expected_build_id, 0, sizeof(ctx->expected_build_id));
    release_excl(ctx);
}

static int expire_if_idle(bt_mcu_ota_ctx_t *ctx)
{
    uint32_t now;
    /* Never expire while an erase, write, verify, or abort operation is actively executing. */
    if (ctx->in_op != 0U || ctx->erasing != 0U) {
        return 0;
    }
    /* Expire only uncommitted upload/failed states; preserve committed READY_TO_REBOOT. */
    if (ctx->state != BT_OTA_STATE_RECEIVING && ctx->state != BT_OTA_STATE_FAILED) {
        return 0;
    }
    if (ctx->ops == NULL || ctx->ops->now_ms == NULL) {
        return 0;
    }
    now = ctx->ops->now_ms(ctx->user);
    if ((uint32_t)(now - ctx->last_activity_ms) >= BT_OTA_IDLE_TIMEOUT_MS) {
        clear_session(ctx);
        return 1;
    }
    return 0;
}

int bt_mcu_ota_tick(bt_mcu_ota_ctx_t *ctx)
{
    if (ctx == NULL) {
        return 0;
    }
    return expire_if_idle(ctx);
}

static void touch_activity(bt_mcu_ota_ctx_t *ctx)
{
    if (ctx->ops != NULL && ctx->ops->now_ms != NULL) {
        ctx->last_activity_ms = ctx->ops->now_ms(ctx->user);
    }
}

static uint32_t get_max_pkg_size(const bt_mcu_ota_ctx_t *ctx)
{
    char build_hex[33];
    char uid_hex[25];
    uint32_t layout = 1U, abi = 2U, max_sz = BT_OTA_PACKAGE_MAX_DEFAULT;
    if (ctx->ops != NULL && ctx->ops->get_identity != NULL) {
        build_hex[0] = '\0';
        uid_hex[0] = '\0';
        ctx->ops->get_identity(ctx->user, build_hex, uid_hex, &layout, &abi, &max_sz);
    }
    return (max_sz > 0U) ? max_sz : BT_OTA_PACKAGE_MAX_DEFAULT;
}

void bt_mcu_ota_init(bt_mcu_ota_ctx_t *ctx, const bt_mcu_ota_ops_t *ops, void *user)
{
    if (ctx == NULL) {
        return;
    }
    memset(ctx, 0, sizeof(*ctx));
    ctx->ops = ops;
    ctx->user = user;
    ctx->next_session_id = 1U;
}

int bt_mcu_ota_is_active(const bt_mcu_ota_ctx_t *ctx)
{
    if (ctx == NULL) {
        return 0;
    }
    return ctx->in_op != 0U ||
           ctx->erasing != 0U ||
           ctx->exclusive_held != 0U ||
           ctx->state == BT_OTA_STATE_RECEIVING ||
           ctx->state == BT_OTA_STATE_VERIFYING ||
           ctx->state == BT_OTA_STATE_READY_TO_REBOOT ||
           ctx->state == BT_OTA_STATE_REBOOTING;
}

static size_t handle_status(bt_mcu_ota_ctx_t *ctx, uint8_t *out, size_t cap)
{
    char build_hex[33];
    char uid_hex[25];
    uint32_t layout = 1U, boot_abi = 2U, max_size = BT_OTA_PACKAGE_MAX_DEFAULT;
    int supported = (ctx->ops && ctx->ops->is_supported) ? ctx->ops->is_supported(ctx->user) : 0;
    int storage_ok = (ctx->ops && ctx->ops->storage_ready) ? ctx->ops->storage_ready(ctx->user) : 0;
    int confirmed = (ctx->ops && ctx->ops->is_confirmed) ? ctx->ops->is_confirmed(ctx->user) : 0;
    int voltage_ok = (ctx->ops && ctx->ops->voltage_ok) ? ctx->ops->voltage_ok(ctx->user) : 0;
    size_t hdr_len;
    int n;

    build_hex[0] = '\0';
    uid_hex[0] = '\0';
    if (ctx->ops && ctx->ops->get_identity) {
        ctx->ops->get_identity(ctx->user, build_hex, uid_hex, &layout, &boot_abi, &max_size);
    }

    hdr_len = encode_resp_hdr(out, cap, BT_OTA_OP_STATUS, BT_OTA_ERR_OK, ctx->state,
                              ctx->session_id, ctx->received, ctx->total_size);
    if (hdr_len == 0U || cap <= hdr_len) {
        return hdr_len;
    }
    n = snprintf((char *)&out[hdr_len], cap - hdr_len,
                 "{\"supported\":%s,\"target\":1,\"storage_ready\":%s,\"confirmed\":%s,"
                 "\"voltage_ok\":%s,\"layout\":%lu,\"boot_abi\":%lu,\"max_size\":%lu,"
                 "\"chunk_size\":%u,\"last_error\":%u,\"build\":\"%s\",\"uid\":\"%s\"}",
                 supported ? "true" : "false",
                 storage_ok ? "true" : "false",
                 confirmed ? "true" : "false",
                 voltage_ok ? "true" : "false",
                 (unsigned long)layout,
                 (unsigned long)boot_abi,
                 (unsigned long)max_size,
                 (unsigned)BT_OTA_CHUNK_MAX,
                 (unsigned)ctx->last_error,
                 build_hex,
                 uid_hex);
    if (n <= 0) {
        return hdr_len;
    }
    if ((size_t)n >= cap - hdr_len) {
        return cap - 1U;
    }
    return hdr_len + (size_t)n;
}

static size_t handle_begin(bt_mcu_ota_ctx_t *ctx,
                           uint32_t req_boot_id, uint16_t req_conn_seq, uint8_t req_sync_seq,
                           const uint8_t *req, size_t req_len,
                           uint8_t *out, size_t cap)
{
    uint32_t total_size;
    uint32_t max_size;
    uint8_t low_power = 0U;

    if (req_len != BT_OTA_BEGIN_REQ_LEN || req[1] != BT_OTA_TARGET_MCU) {
        return encode_resp_hdr(out, cap, BT_OTA_OP_BEGIN, BT_OTA_ERR_FORMAT,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    if (!bridge_identity_valid(req_boot_id, req_conn_seq, req_sync_seq)) {
        return encode_resp_hdr(out, cap, BT_OTA_OP_BEGIN, BT_OTA_ERR_SESSION,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    if (ctx->ops == NULL || ctx->ops->is_supported == NULL || !ctx->ops->is_supported(ctx->user)) {
        return encode_resp_hdr(out, cap, BT_OTA_OP_BEGIN, BT_OTA_ERR_STATE,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    total_size = read_be32(&req[4]);
    max_size = get_max_pkg_size(ctx);
    if (total_size < BT_OTA_PACKAGE_MIN || total_size > max_size) {
        return encode_resp_hdr(out, cap, BT_OTA_OP_BEGIN, BT_OTA_ERR_FORMAT,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    if (ctx->erasing || ctx->exclusive_held ||
        ctx->state == BT_OTA_STATE_VERIFYING ||
        ctx->state == BT_OTA_STATE_READY_TO_REBOOT ||
        ctx->state == BT_OTA_STATE_REBOOTING ||
        ctx->state == BT_OTA_STATE_RECEIVING) {
        return encode_resp_hdr(out, cap, BT_OTA_OP_BEGIN, BT_OTA_ERR_BUSY,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    if (ctx->ops->is_busy_external && ctx->ops->is_busy_external(ctx->user)) {
        return encode_resp_hdr(out, cap, BT_OTA_OP_BEGIN, BT_OTA_ERR_BUSY,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    if (ctx->ops->storage_ready == NULL || !ctx->ops->storage_ready(ctx->user)) {
        return encode_resp_hdr(out, cap, BT_OTA_OP_BEGIN, BT_OTA_ERR_STORAGE,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    if (ctx->ops->is_confirmed == NULL || !ctx->ops->is_confirmed(ctx->user)) {
        return encode_resp_hdr(out, cap, BT_OTA_OP_BEGIN, BT_OTA_ERR_NOT_CONFIRMED,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    if (ctx->ops->voltage_ok == NULL || !ctx->ops->voltage_ok(ctx->user)) {
        return encode_resp_hdr(out, cap, BT_OTA_OP_BEGIN, BT_OTA_ERR_LOW_POWER,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    /* Claim shared upgrade exclusivity BEFORE erasing secondary slot so active()==1 during erase. */
    if (ctx->ops->acquire_exclusive != NULL && !ctx->ops->acquire_exclusive(ctx->user)) {
        return encode_resp_hdr(out, cap, BT_OTA_OP_BEGIN, BT_OTA_ERR_BUSY,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    ctx->exclusive_held = 1U;
    ctx->erasing = 1U;
    ctx->in_op = 1U;
    touch_activity(ctx);
    if (ctx->ops->feed_wdt) {
        ctx->ops->feed_wdt(ctx->user);
    }
    if (ctx->ops->erase_secondary == NULL || ctx->ops->erase_secondary(ctx->user, &low_power) != 0) {
        uint8_t err = low_power ? BT_OTA_ERR_LOW_POWER : BT_OTA_ERR_STORAGE;
        ctx->last_error = err;
        clear_session(ctx);
        ctx->state = BT_OTA_STATE_FAILED;
        touch_activity(ctx);
        return encode_resp_hdr(out, cap, BT_OTA_OP_BEGIN, err,
                               ctx->state, 0U, 0U, 0U);
    }

    ctx->in_op = 0U;
    ctx->erasing = 0U;
    ctx->session_id = (ctx->next_session_id == 0U) ? 1U : ctx->next_session_id;
    ctx->next_session_id = (ctx->session_id == 0xFFFFFFFFUL) ? 1U : (ctx->session_id + 1U);
    ctx->owner_boot_id = req_boot_id;
    ctx->owner_conn_seq = req_conn_seq;
    ctx->owner_sync_seq = req_sync_seq;
    ctx->total_size = total_size;
    ctx->received = 0U;
    ctx->last_chunk_off = 0U;
    ctx->last_chunk_len = 0U;
    ctx->last_error = BT_OTA_ERR_OK;
    memcpy(ctx->expected_sha256, &req[8], 32U);
    memcpy(ctx->expected_build_id, &req[40], 16U);
    ctx->state = BT_OTA_STATE_RECEIVING;
    touch_activity(ctx);
    if (ctx->ops->feed_wdt) {
        ctx->ops->feed_wdt(ctx->user);
    }
    return encode_resp_hdr(out, cap, BT_OTA_OP_BEGIN, BT_OTA_ERR_OK,
                           ctx->state, ctx->session_id, ctx->received, ctx->total_size);
}

static size_t handle_data(bt_mcu_ota_ctx_t *ctx,
                          uint32_t req_boot_id, uint16_t req_conn_seq, uint8_t req_sync_seq,
                          const uint8_t *req, size_t req_len,
                          uint8_t *out, size_t cap)
{
    uint32_t sid;
    uint32_t offset;
    size_t data_len;
    const uint8_t *data;
    uint8_t low_power = 0U;

    if (req_len <= BT_OTA_DATA_HDR_LEN || req[1] != BT_OTA_TARGET_MCU) {
        return encode_resp_hdr(out, cap, BT_OTA_OP_DATA, BT_OTA_ERR_FORMAT,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    data_len = req_len - BT_OTA_DATA_HDR_LEN;
    if (data_len > BT_OTA_CHUNK_MAX) {
        return encode_resp_hdr(out, cap, BT_OTA_OP_DATA, BT_OTA_ERR_FORMAT,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    if (ctx->state != BT_OTA_STATE_RECEIVING) {
        return encode_resp_hdr(out, cap, BT_OTA_OP_DATA, BT_OTA_ERR_STATE,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    sid = read_be32(&req[4]);
    offset = read_be32(&req[8]);
    data = &req[BT_OTA_DATA_HDR_LEN];
    if (sid != ctx->session_id || !owner_matches(ctx, req_boot_id, req_conn_seq, req_sync_seq)) {
        return encode_resp_hdr(out, cap, BT_OTA_OP_DATA, BT_OTA_ERR_SESSION,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    if (ctx->ops->is_busy_external && ctx->ops->is_busy_external(ctx->user)) {
        return encode_resp_hdr(out, cap, BT_OTA_OP_DATA, BT_OTA_ERR_BUSY,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }

    /* Idempotent retry of exact previous chunk if ACK was lost over Bluetooth. */
    if (ctx->last_chunk_len > 0U &&
        offset == ctx->last_chunk_off &&
        data_len == ctx->last_chunk_len &&
        ctx->ops->read_secondary != NULL) {
        uint8_t check[64];
        size_t pos = 0U;
        int match = 1;
        touch_activity(ctx);
        ctx->in_op = 1U;
        while (pos < data_len) {
            size_t step = (data_len - pos > sizeof(check)) ? sizeof(check) : (data_len - pos);
            if (ctx->ops->read_secondary(ctx->user, offset + (uint32_t)pos, check, (uint32_t)step) != 0 ||
                memcmp(check, &data[pos], step) != 0) {
                match = 0;
                break;
            }
            pos += step;
        }
        ctx->in_op = 0U;
        if (match) {
            touch_activity(ctx);
            return encode_resp_hdr(out, cap, BT_OTA_OP_DATA, BT_OTA_ERR_OK,
                                   ctx->state, ctx->session_id, ctx->received, ctx->total_size);
        }
    }

    if (offset != ctx->received) {
        return encode_resp_hdr(out, cap, BT_OTA_OP_DATA, BT_OTA_ERR_OFFSET,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    if (data_len > (size_t)(ctx->total_size - ctx->received)) {
        return encode_resp_hdr(out, cap, BT_OTA_OP_DATA, BT_OTA_ERR_FORMAT,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    if (ctx->ops->voltage_ok == NULL || !ctx->ops->voltage_ok(ctx->user)) {
        ctx->last_error = BT_OTA_ERR_LOW_POWER;
        return encode_resp_hdr(out, cap, BT_OTA_OP_DATA, BT_OTA_ERR_LOW_POWER,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    /* Refresh activity and guard against timeout expiration BEFORE Flash write begins. */
    touch_activity(ctx);
    ctx->in_op = 1U;
    if (ctx->ops->write_secondary == NULL ||
        ctx->ops->write_secondary(ctx->user, offset, data, (uint32_t)data_len, &low_power) != 0) {
        uint8_t err = low_power ? BT_OTA_ERR_LOW_POWER : BT_OTA_ERR_STORAGE;
        ctx->in_op = 0U;
        ctx->last_error = err;
        release_excl(ctx);
        ctx->state = BT_OTA_STATE_FAILED;
        touch_activity(ctx);
        return encode_resp_hdr(out, cap, BT_OTA_OP_DATA, err,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    ctx->in_op = 0U;
    ctx->last_chunk_off = offset;
    ctx->last_chunk_len = (uint16_t)data_len;
    ctx->received += (uint32_t)data_len;
    touch_activity(ctx);
    return encode_resp_hdr(out, cap, BT_OTA_OP_DATA, BT_OTA_ERR_OK,
                           ctx->state, ctx->session_id, ctx->received, ctx->total_size);
}

static size_t handle_finish(bt_mcu_ota_ctx_t *ctx,
                            uint32_t req_boot_id, uint16_t req_conn_seq, uint8_t req_sync_seq,
                            const uint8_t *req, size_t req_len,
                            uint8_t *out, size_t cap)
{
    uint32_t sid;
    uint8_t err;

    if (req_len != BT_OTA_CTRL_REQ_LEN || req[1] != BT_OTA_TARGET_MCU) {
        return encode_resp_hdr(out, cap, BT_OTA_OP_FINISH, BT_OTA_ERR_FORMAT,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    if (ctx->state != BT_OTA_STATE_RECEIVING) {
        return encode_resp_hdr(out, cap, BT_OTA_OP_FINISH, BT_OTA_ERR_STATE,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    sid = read_be32(&req[4]);
    if (sid != ctx->session_id || !owner_matches(ctx, req_boot_id, req_conn_seq, req_sync_seq)) {
        return encode_resp_hdr(out, cap, BT_OTA_OP_FINISH, BT_OTA_ERR_SESSION,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    if (ctx->received != ctx->total_size) {
        return encode_resp_hdr(out, cap, BT_OTA_OP_FINISH, BT_OTA_ERR_STATE,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    if (ctx->ops->is_busy_external && ctx->ops->is_busy_external(ctx->user)) {
        return encode_resp_hdr(out, cap, BT_OTA_OP_FINISH, BT_OTA_ERR_BUSY,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    if (ctx->ops->voltage_ok == NULL || !ctx->ops->voltage_ok(ctx->user)) {
        ctx->last_error = BT_OTA_ERR_LOW_POWER;
        return encode_resp_hdr(out, cap, BT_OTA_OP_FINISH, BT_OTA_ERR_LOW_POWER,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    if (ctx->ops->verify_and_stage == NULL) {
        ctx->last_error = BT_OTA_ERR_STATE;
        release_excl(ctx);
        ctx->state = BT_OTA_STATE_FAILED;
        touch_activity(ctx);
        return encode_resp_hdr(out, cap, BT_OTA_OP_FINISH, BT_OTA_ERR_STATE,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }

    touch_activity(ctx);
    ctx->in_op = 1U;
    ctx->state = BT_OTA_STATE_VERIFYING;
    if (ctx->ops->feed_wdt) {
        ctx->ops->feed_wdt(ctx->user);
    }
    err = ctx->ops->verify_and_stage(ctx->user, ctx->total_size,
                                     ctx->expected_sha256, ctx->expected_build_id);
    if (ctx->ops->feed_wdt) {
        ctx->ops->feed_wdt(ctx->user);
    }
    ctx->in_op = 0U;
    ctx->last_error = err;
    if (err != BT_OTA_ERR_OK) {
        release_excl(ctx);
        ctx->state = BT_OTA_STATE_FAILED;
        touch_activity(ctx);
        return encode_resp_hdr(out, cap, BT_OTA_OP_FINISH, err,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    ctx->state = BT_OTA_STATE_READY_TO_REBOOT;
    touch_activity(ctx);
    return encode_resp_hdr(out, cap, BT_OTA_OP_FINISH, BT_OTA_ERR_OK,
                           ctx->state, ctx->session_id, ctx->received, ctx->total_size);
}

static size_t handle_abort(bt_mcu_ota_ctx_t *ctx,
                           uint32_t req_boot_id, uint16_t req_conn_seq, uint8_t req_sync_seq,
                           const uint8_t *req, size_t req_len,
                           uint8_t *out, size_t cap)
{
    uint32_t sid;
    if (req_len != BT_OTA_CTRL_REQ_LEN || req[1] != BT_OTA_TARGET_MCU) {
        return encode_resp_hdr(out, cap, BT_OTA_OP_ABORT, BT_OTA_ERR_FORMAT,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    if (!bridge_identity_valid(req_boot_id, req_conn_seq, req_sync_seq)) {
        return encode_resp_hdr(out, cap, BT_OTA_OP_ABORT, BT_OTA_ERR_SESSION,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    if (ctx->state == BT_OTA_STATE_VERIFYING || ctx->state == BT_OTA_STATE_REBOOTING) {
        return encode_resp_hdr(out, cap, BT_OTA_OP_ABORT, BT_OTA_ERR_BUSY,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    if (ctx->state == BT_OTA_STATE_IDLE) {
        return encode_resp_hdr(out, cap, BT_OTA_OP_ABORT, BT_OTA_ERR_OK,
                               BT_OTA_STATE_IDLE, 0U, 0U, 0U);
    }
    sid = read_be32(&req[4]);
    /* Allow sid==0 to force-reset a stale or abandoned session after reconnect. */
    if (sid != 0U && sid != ctx->session_id) {
        return encode_resp_hdr(out, cap, BT_OTA_OP_ABORT, BT_OTA_ERR_SESSION,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    /* If READY_TO_REBOOT (boot_set_pending already wrote trailer), erase secondary slot to undo pending mark. */
    if (ctx->state == BT_OTA_STATE_READY_TO_REBOOT && ctx->ops && ctx->ops->erase_secondary) {
        uint8_t lp = 0U;
        int rc;
        touch_activity(ctx);
        ctx->in_op = 1U;
        rc = ctx->ops->erase_secondary(ctx->user, &lp);
        ctx->in_op = 0U;
        if (rc != 0) {
            uint8_t err = lp ? BT_OTA_ERR_LOW_POWER : BT_OTA_ERR_STORAGE;
            return encode_resp_hdr(out, cap, BT_OTA_OP_ABORT, err,
                                   ctx->state, ctx->session_id, ctx->received, ctx->total_size);
        }
    }
    clear_session(ctx);
    ctx->last_error = BT_OTA_ERR_OK;
    return encode_resp_hdr(out, cap, BT_OTA_OP_ABORT, BT_OTA_ERR_OK,
                           BT_OTA_STATE_IDLE, 0U, 0U, 0U);
}

static size_t handle_reboot(bt_mcu_ota_ctx_t *ctx,
                            uint32_t req_boot_id, uint16_t req_conn_seq, uint8_t req_sync_seq,
                            const uint8_t *req, size_t req_len,
                            uint8_t *out, size_t cap,
                            uint8_t *out_trigger_reboot)
{
    uint32_t sid;
    if (req_len != BT_OTA_CTRL_REQ_LEN || req[1] != BT_OTA_TARGET_MCU) {
        return encode_resp_hdr(out, cap, BT_OTA_OP_REBOOT, BT_OTA_ERR_FORMAT,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    if (ctx->state != BT_OTA_STATE_READY_TO_REBOOT) {
        return encode_resp_hdr(out, cap, BT_OTA_OP_REBOOT, BT_OTA_ERR_STATE,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    sid = read_be32(&req[4]);
    if (sid != ctx->session_id || !owner_matches(ctx, req_boot_id, req_conn_seq, req_sync_seq)) {
        return encode_resp_hdr(out, cap, BT_OTA_OP_REBOOT, BT_OTA_ERR_SESSION,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    if (ctx->ops && ctx->ops->is_busy_external && ctx->ops->is_busy_external(ctx->user)) {
        return encode_resp_hdr(out, cap, BT_OTA_OP_REBOOT, BT_OTA_ERR_BUSY,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    if (ctx->ops && ctx->ops->voltage_ok && !ctx->ops->voltage_ok(ctx->user)) {
        return encode_resp_hdr(out, cap, BT_OTA_OP_REBOOT, BT_OTA_ERR_LOW_POWER,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    ctx->state = BT_OTA_STATE_REBOOTING;
    if (out_trigger_reboot) {
        *out_trigger_reboot = 1U;
    }
    return encode_resp_hdr(out, cap, BT_OTA_OP_REBOOT, BT_OTA_ERR_OK,
                           ctx->state, ctx->session_id, ctx->received, ctx->total_size);
}

size_t bt_mcu_ota_handle_frame(bt_mcu_ota_ctx_t *ctx,
                               uint32_t req_boot_id, uint16_t req_conn_seq, uint8_t req_sync_seq,
                               const uint8_t *req, size_t req_len,
                               uint8_t *resp_out, size_t resp_cap,
                               uint8_t *out_trigger_reboot)
{
    uint8_t op;
    if (out_trigger_reboot) {
        *out_trigger_reboot = 0U;
    }
    if (ctx == NULL || resp_out == NULL || resp_cap < BT_OTA_RESP_HDR_LEN) {
        return 0U;
    }
    expire_if_idle(ctx);
    if (req == NULL || req_len < 1U) {
        return encode_resp_hdr(resp_out, resp_cap, 0U, BT_OTA_ERR_FORMAT,
                               ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
    op = req[0];
    switch (op) {
        case BT_OTA_OP_STATUS:
            return handle_status(ctx, resp_out, resp_cap);
        case BT_OTA_OP_BEGIN:
            return handle_begin(ctx, req_boot_id, req_conn_seq, req_sync_seq,
                                req, req_len, resp_out, resp_cap);
        case BT_OTA_OP_DATA:
            return handle_data(ctx, req_boot_id, req_conn_seq, req_sync_seq,
                               req, req_len, resp_out, resp_cap);
        case BT_OTA_OP_FINISH:
            return handle_finish(ctx, req_boot_id, req_conn_seq, req_sync_seq,
                                 req, req_len, resp_out, resp_cap);
        case BT_OTA_OP_ABORT:
            return handle_abort(ctx, req_boot_id, req_conn_seq, req_sync_seq,
                                req, req_len, resp_out, resp_cap);
        case BT_OTA_OP_REBOOT:
            return handle_reboot(ctx, req_boot_id, req_conn_seq, req_sync_seq,
                                 req, req_len, resp_out, resp_cap, out_trigger_reboot);
        default:
            return encode_resp_hdr(resp_out, resp_cap, op, BT_OTA_ERR_FORMAT,
                                   ctx->state, ctx->session_id, ctx->received, ctx->total_size);
    }
}

#ifdef __RTTHREAD__
#include <rtthread.h>
#include "app_flash.h"
#include "app_telemetry.h"
#include "ntn_upgrade.h"
#include "param_manager.h"
#include "raw_uplink.h"
#include "task_wdt.h"
#include "mcu_local_cmd.h"
#ifdef NTN_OTA_APP
#include "ota_app.h"
#include "ota_layout.h"
#include "ota_power.h"
#include "ota_watchdog.h"
#include "flash_map_backend/flash_map_backend.h"
#endif

static bt_mcu_ota_ctx_t s_bt_ota_ctx;
static rt_bool_t s_bt_ota_inited = RT_FALSE;

static int tgt_is_supported(void *user)
{
    RT_UNUSED(user);
#if defined(NTN_OTA_APP) && defined(NTN_OTA_APP_VERIFY)
    return 1;
#else
    return 0;
#endif
}

static int tgt_storage_ready(void *user)
{
    RT_UNUSED(user);
    return (app_flash_get_partition("download") != RT_NULL &&
            app_flash_get_partition("ota_scratch") != RT_NULL) ? 1 : 0;
}

static int tgt_is_confirmed(void *user)
{
    RT_UNUSED(user);
#ifdef NTN_OTA_APP
    return ntn_ota_is_confirmed() ? 1 : 0;
#else
    return 0;
#endif
}

static int tgt_voltage_ok(void *user)
{
    RT_UNUSED(user);
#ifdef NTN_OTA_APP
    return ntn_ota_voltage_ok() ? 1 : 0;
#else
    return 0;
#endif
}

static int tgt_is_busy_external(void *user)
{
    rt_uint16_t q_blocks = 0U, q_build = 0U;
    RT_UNUSED(user);
    if (ntn_upgrade_running() || ntn_upgrade_pc_active() ||
        ntn_upgrade_bt_active() || ntn_upgrade_recovery_pending()) {
        return 1;
    }
    if (!mcu_local_cmd_baud_probe_is_idle() || app_telemetry_pc_config_active()) {
        return 1;
    }
    if (param_get_work_mode() != PARAM_MODE_AT_PASSTHROUGH) {
        return 1;
    }
    raw_uplink_get_queue_depth(&q_blocks, &q_build);
    if (q_build > 0U) {
        return 1;
    }
    if (!s_bt_ota_ctx.exclusive_held && app_flash_op_is_busy()) {
        return 1;
    }
    return 0;
}

static int tgt_acquire_exclusive(void *user)
{
    RT_UNUSED(user);
    return app_flash_op_try_acquire() ? 1 : 0;
}

static void tgt_release_exclusive(void *user)
{
    RT_UNUSED(user);
    app_flash_op_release();
}

static void tgt_feed_wdt(void *user);

static int tgt_erase_secondary(void *user, uint8_t *out_low_power)
{
    RT_UNUSED(user);
#ifdef NTN_OTA_APP
    const struct flash_area *area = NULL;
    uint32_t off = 0U;
    int rc = 0;
    ntn_ota_clear_power_fault();
    if (flash_area_open(FLASH_AREA_IMAGE_SECONDARY(0), &area) != 0) {
        return -1;
    }
    /* Erase in 64 KiB / 4 KiB chunks so software task watchdog ("ble") and hardware SWDT
     * are both fed continuously and other RT-Thread tasks can run during long NOR erase. */
    while (off < NTN_OTA_SLOT_SIZE) {
        uint32_t rem = NTN_OTA_SLOT_SIZE - off;
        uint32_t step = ((off & 0xFFFFUL) == 0UL && rem >= 0x10000UL) ? 0x10000UL : NTN_OTA_NOR_SECTOR;
        rc = flash_area_erase(area, off, step);
        if (rc != 0) {
            break;
        }
        off += step;
        tgt_feed_wdt(user);
        rt_thread_yield();
    }
    flash_area_close(area);
    if (rc != 0 && out_low_power && ntn_ota_last_power_fault()) {
        *out_low_power = 1U;
    }
    return rc;
#else
    RT_UNUSED(out_low_power);
    return -1;
#endif
}

static int tgt_write_secondary(void *user, uint32_t offset, const uint8_t *data,
                               uint32_t len, uint8_t *out_low_power)
{
    RT_UNUSED(user);
#ifdef NTN_OTA_APP
    const struct flash_area *area = NULL;
    int rc;
    ntn_ota_clear_power_fault();
    if (flash_area_open(FLASH_AREA_IMAGE_SECONDARY(0), &area) != 0) {
        return -1;
    }
    rc = flash_area_write(area, offset, data, len);
    flash_area_close(area);
    if (rc != 0 && out_low_power && ntn_ota_last_power_fault()) {
        *out_low_power = 1U;
    }
    return rc;
#else
    RT_UNUSED(offset);
    RT_UNUSED(data);
    RT_UNUSED(len);
    RT_UNUSED(out_low_power);
    return -1;
#endif
}

static int tgt_read_secondary(void *user, uint32_t offset, uint8_t *dst, uint32_t len)
{
    RT_UNUSED(user);
#ifdef NTN_OTA_APP
    const struct flash_area *area = NULL;
    int rc;
    if (flash_area_open(FLASH_AREA_IMAGE_SECONDARY(0), &area) != 0) {
        return -1;
    }
    rc = flash_area_read(area, offset, dst, len);
    flash_area_close(area);
    return rc;
#else
    RT_UNUSED(offset);
    RT_UNUSED(dst);
    RT_UNUSED(len);
    return -1;
#endif
}

static uint8_t tgt_verify_and_stage(void *user, uint32_t total_size,
                                    const uint8_t expected_sha256[32],
                                    const uint8_t expected_build_id[16])
{
    RT_UNUSED(user);
#if defined(NTN_OTA_APP) && defined(NTN_OTA_APP_VERIFY)
    int rc = ntn_ota_bt_verify_and_stage(total_size, expected_sha256, expected_build_id);
    if (rc == 0) return BT_OTA_ERR_OK;
    if (rc == -2) return BT_OTA_ERR_LOW_POWER;
    if (rc == -3) return BT_OTA_ERR_COMMIT;
    if (rc == -4) return BT_OTA_ERR_STORAGE;
    return BT_OTA_ERR_BAD_IMAGE;
#else
    RT_UNUSED(total_size);
    RT_UNUSED(expected_sha256);
    RT_UNUSED(expected_build_id);
    return BT_OTA_ERR_STATE;
#endif
}

static void tgt_get_identity(void *user, char build_hex[33], char uid_hex[25],
                             uint32_t *out_layout, uint32_t *out_boot_abi,
                             uint32_t *out_max_size)
{
    RT_UNUSED(user);
    build_hex[0] = '\0';
    uid_hex[0] = '\0';
    mcu_local_get_uid_hex(uid_hex, 25U);
#ifdef NTN_OTA_APP
    ntn_ota_get_build_id(build_hex);
    if (out_layout) *out_layout = NTN_OTA_LAYOUT_ID;
    if (out_boot_abi) *out_boot_abi = NTN_OTA_BOOT_ABI;
    if (out_max_size) *out_max_size = NTN_OTA_PACKAGE_MAX;
#else
    if (out_layout) *out_layout = 0U;
    if (out_boot_abi) *out_boot_abi = 0U;
    if (out_max_size) *out_max_size = 0U;
#endif
}

static uint32_t tgt_now_ms(void *user)
{
    RT_UNUSED(user);
    return (uint32_t)((rt_uint64_t)rt_tick_get() * 1000ULL / RT_TICK_PER_SECOND);
}

static void tgt_feed_wdt(void *user)
{
    RT_UNUSED(user);
    task_wdt_heartbeat_by_name("ble");
#ifdef NTN_OTA_APP
    ntn_ota_feed_watchdog();
#endif
}

static const bt_mcu_ota_ops_t s_tgt_ops = {
    tgt_is_supported,
    tgt_storage_ready,
    tgt_is_confirmed,
    tgt_voltage_ok,
    tgt_is_busy_external,
    tgt_erase_secondary,
    tgt_write_secondary,
    tgt_read_secondary,
    tgt_verify_and_stage,
    tgt_get_identity,
    tgt_now_ms,
    tgt_feed_wdt,
    tgt_acquire_exclusive,
    tgt_release_exclusive
};

void bt_mcu_ota_target_init(void)
{
    if (!s_bt_ota_inited) {
        bt_mcu_ota_init(&s_bt_ota_ctx, &s_tgt_ops, RT_NULL);
        s_bt_ota_inited = RT_TRUE;
    }
}

void bt_mcu_ota_target_tick(void)
{
    if (s_bt_ota_inited) {
        (void)bt_mcu_ota_tick(&s_bt_ota_ctx);
    }
}

int bt_mcu_ota_target_is_active(void)
{
    /* Strictly read-only query; idle timeout reclamation is owned solely by ble_rx_thread_entry. */
    if (!s_bt_ota_inited) return 0;
    return bt_mcu_ota_is_active(&s_bt_ota_ctx);
}

size_t bt_mcu_ota_target_handle(uint32_t req_boot_id, uint16_t req_conn_seq, uint8_t req_sync_seq,
                                const uint8_t *req, size_t req_len,
                                uint8_t *resp_out, size_t resp_cap,
                                uint8_t *out_trigger_reboot)
{
    bt_mcu_ota_target_init();
    return bt_mcu_ota_handle_frame(&s_bt_ota_ctx, req_boot_id, req_conn_seq, req_sync_seq,
                                   req, req_len, resp_out, resp_cap, out_trigger_reboot);
}
#endif /* __RTTHREAD__ */
