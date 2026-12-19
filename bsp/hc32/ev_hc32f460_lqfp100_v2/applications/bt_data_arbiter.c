/* Copyright (c) 2026, youyoutech. */
/* SPDX-License-Identifier: Apache-2.0 */
#include "bt_data_arbiter.h"
#include <string.h>

static int rx_snap_is_clean(const bt_data_rx_drain_snap_t *s)
{
    if (s == NULL) {
        return 0;
    }
    return (s->hw_pos == s->last_published_pos) &&
           (s->sr_rxne == 0U) &&
           (s->sw_fifo_len == 0U) &&
           (s->rx_stage_busy == 0U) &&
           (s->maint_active == 0U) &&
           (s->maint_has_escape == 0U) &&
           (s->maint_skip_next_lf == 0U) &&
           (s->raw_build_len == 0U);
}

static void clear_pending_switch(bt_data_arb_t *arb)
{
    arb->switch_state = BT_SWITCH_IDLE;
    arb->switch_target = arb->effective_src;
    arb->switch_req_src_epoch = 0U;
    arb->switch_seq0 = 0U;
    arb->switch_deadline_ms = 0U;
    arb->switch_trailing_raw_seen = 0U;
}

static void invalidate_challenge(bt_data_arb_t *arb)
{
    arb->chal_valid = 0U;
    arb->chal_kind = 0U;
    arb->chal_nonce = 0U;
    arb->chal_src_epoch = 0U;
    arb->chal_expire_ms = 0U;
}

void bt_data_arb_init(bt_data_arb_t *arb, uint8_t work_mode, const uint8_t uid_raw[12],
                      uint32_t queue_cap)
{
    memset(arb, 0, sizeof(*arb));
    arb->work_mode = work_mode;
    arb->effective_src = BT_DATA_SRC_RS232;
    arb->src_epoch = 1U;
    arb->history_queue_cap = queue_cap ? queue_cap : 32U;
    if (uid_raw != NULL) {
        memcpy(arb->uid_raw, uid_raw, 12U);
    }
}

void bt_data_arb_set_verifier(bt_data_arb_t *arb, bt_data_ticket_verify_fn fn, void *user)
{
    if (arb == NULL) {
        return;
    }
    arb->verify_ticket = fn;
    arb->verify_user = user;
}

void bt_data_arb_revoke_auth(bt_data_arb_t *arb)
{
    if (arb == NULL) {
        return;
    }
    arb->auth_valid = 0U;
    arb->auth_boot_id = 0U;
    arb->auth_conn_seq = 0U;
    arb->auth_src_epoch = 0U;
    arb->auth_expire_ms = 0U;
    invalidate_challenge(arb);
}

static void commit_switch(bt_data_arb_t *arb, bt_data_src_t target, uint32_t hw_pos)
{
    arb->effective_src = target;
    arb->src_epoch += 1U;
    /* Switching source NEVER grants Bluetooth write permission automatically. */
    bt_data_arb_revoke_auth(arb);
    arb->commit_hw_pos = hw_pos;
    arb->commit_hw_pos_valid = 1U;
    arb->commit_cnt += 1U;
    clear_pending_switch(arb);
}

bt_switch_result_t bt_data_arb_request_switch(bt_data_arb_t *arb,
                                              bt_cmd_channel_t ch,
                                              bt_data_src_t target,
                                              const bt_data_rx_drain_snap_t *snap,
                                              uint32_t now_ms,
                                              uint32_t timeout_ms)
{
    if (arb == NULL || (target != BT_DATA_SRC_RS232 && target != BT_DATA_SRC_SPP)) {
        return BT_SWITCH_RES_INVALID;
    }
    if (arb->work_mode != 1U) {
        return BT_SWITCH_RES_INVALID;
    }
    if (arb->switch_state != BT_SWITCH_IDLE) {
        return BT_SWITCH_RES_BUSY;
    }
    if (target == arb->effective_src) {
        return BT_SWITCH_RES_APPLIED;
    }

    if (ch == BT_CMD_CH_RS232) {
        /* Protected RS232 maintenance session: register async exit-commit transaction. */
        arb->switch_state = BT_SWITCH_PENDING_EXIT_MAINT;
        arb->switch_target = target;
        arb->switch_req_src_epoch = arb->src_epoch;
        arb->switch_seq0 = snap ? snap->rx_activity_seq : 0U;
        arb->switch_deadline_ms = now_ms + (timeout_ms ? timeout_ms : 60000U);
        arb->switch_trailing_raw_seen = 0U;
        return BT_SWITCH_RES_PENDING_EXIT_MAINT;
    }

    /* BLE management channel: synchronous 5-layer drain check required. */
    if (!rx_snap_is_clean(snap)) {
        return BT_SWITCH_RES_BUSY;
    }
    commit_switch(arb, target, snap->hw_pos);
    return BT_SWITCH_RES_APPLIED;
}

void bt_data_arb_on_rs232_raw(bt_data_arb_t *arb, size_t len)
{
    if (arb == NULL || len == 0U) {
        return;
    }
    if (arb->work_mode != 1U) {
        return;
    }
    /* Any ordinary business byte arriving BEFORE T_commit belongs to old source & cancels switch. */
    if (arb->switch_state != BT_SWITCH_IDLE) {
        arb->switch_trailing_raw_seen = 1U;
    }
    if (arb->effective_src == BT_DATA_SRC_RS232) {
        arb->rs232_enqueued_bytes += (uint32_t)len;
    } else {
        arb->rs232_ignored_bytes += (uint32_t)len;
    }
}

bt_handoff_result_t bt_data_arb_on_rx_handoff(bt_data_arb_t *arb,
                                              const bt_data_rx_drain_snap_t *snap,
                                              uint32_t now_ms)
{
    if (arb == NULL || snap == NULL) {
        return BT_HANDOFF_NOOP;
    }
    if (arb->switch_state == BT_SWITCH_IDLE) {
        return BT_HANDOFF_NOOP;
    }
    if (arb->work_mode != 1U || arb->src_epoch != arb->switch_req_src_epoch) {
        arb->cancel_cnt += 1U;
        clear_pending_switch(arb);
        return BT_HANDOFF_CANCELLED_DIRTY;
    }
    if ((int32_t)(now_ms - arb->switch_deadline_ms) >= 0) {
        arb->cancel_cnt += 1U;
        clear_pending_switch(arb);
        return BT_HANDOFF_CANCELLED_DIRTY;
    }
    if (arb->switch_trailing_raw_seen) {
        arb->cancel_cnt += 1U;
        clear_pending_switch(arb);
        return BT_HANDOFF_CANCELLED_DIRTY;
    }
    if (snap->maint_active || snap->maint_has_escape || snap->maint_skip_next_lf) {
        /* Still exiting maintenance or waiting bounded CR-only LF window. */
        return BT_HANDOFF_DEFERRED_EXIT;
    }
    if (arb->switch_state == BT_SWITCH_PENDING_EXIT_MAINT) {
        arb->switch_state = BT_SWITCH_ARMED;
    }
    /* At T_commit: verify all 5 drain layers AND no unpublished DMA byte. */
    if (!rx_snap_is_clean(snap)) {
        arb->cancel_cnt += 1U;
        clear_pending_switch(arb);
        return BT_HANDOFF_CANCELLED_DIRTY;
    }
    commit_switch(arb, arb->switch_target, snap->hw_pos);
    return BT_HANDOFF_COMMITTED;
}

void bt_data_arb_on_bridge_sync(bt_data_arb_t *arb,
                                uint32_t boot_id, uint16_t conn_seq,
                                uint8_t *out_ack_flags,
                                uint32_t *out_ack_boot_id,
                                uint16_t *out_ack_conn_seq)
{
    if (arb == NULL) {
        return;
    }
    if (boot_id == 0U) {
        arb->bridge.sync_ok = 0U;
        bt_data_arb_revoke_auth(arb);
        if (out_ack_flags) *out_ack_flags = 0x01U; /* REQUEST_SYNC */
        if (out_ack_boot_id) *out_ack_boot_id = 0U;
        if (out_ack_conn_seq) *out_ack_conn_seq = 0U;
        return;
    }
    if (arb->bridge.bridge_boot_id != boot_id || arb->bridge.conn_seq != conn_seq) {
        bt_data_arb_revoke_auth(arb);
        arb->rx_stream_len = 0U;
        arb->stale_tx_cancelled += 1U;
    }
    arb->bridge.bridge_boot_id = boot_id;
    arb->bridge.conn_seq = conn_seq;
    arb->bridge.sync_ok = 1U;
    if (out_ack_flags) *out_ack_flags = 0x02U; /* SYNC_OK */
    if (out_ack_boot_id) *out_ack_boot_id = boot_id;
    if (out_ack_conn_seq) *out_ack_conn_seq = conn_seq;
}

void bt_data_arb_on_bridge_data_id(bt_data_arb_t *arb, uint16_t id,
                                   uint8_t *out_accept, uint8_t *out_req_resync)
{
    if (arb == NULL) {
        if (out_accept) *out_accept = 0U;
        if (out_req_resync) *out_req_resync = 0U;
        return;
    }
    if (id == 0U) {
        /* Legacy bridge (no epoch protocol): allow read-only queries, never authorize BT RAW writes. */
        if (arb->bridge.sync_ok) {
            arb->bridge.sync_ok = 0U;
            bt_data_arb_revoke_auth(arb);
        }
        if (out_accept) *out_accept = 1U;
        if (out_req_resync) *out_req_resync = 0U;
        return;
    }
    if (!arb->bridge.sync_ok || arb->bridge.bridge_boot_id == 0U) {
        /* MCU rebooted while bridge kept SPP open: drop slice & request BRIDGE_SYNC. */
        bt_data_arb_revoke_auth(arb);
        arb->rx_stream_len = 0U;
        arb->stale_rx_dropped += 1U;
        if (out_accept) *out_accept = 0U;
        if (out_req_resync) *out_req_resync = 1U;
        return;
    }
    if (id != arb->bridge.conn_seq) {
        /* Connection changed even if SYNC/CONN_STATE was lost: revoke immediately & drop partial frame. */
        bt_data_arb_revoke_auth(arb);
        arb->rx_stream_len = 0U;
        arb->bridge.conn_seq = id;
        arb->stale_rx_dropped += 1U;
        if (out_accept) *out_accept = 1U;
        if (out_req_resync) *out_req_resync = 1U;
        return;
    }
    if (out_accept) *out_accept = 1U;
    if (out_req_resync) *out_req_resync = 0U;
}

void bt_data_arb_on_spp_disconnect(bt_data_arb_t *arb)
{
    if (arb == NULL) {
        return;
    }
    /* Spec rule: SPP disconnect revokes authorization & clears partial stream, RETAINS SPP source! */
    bt_data_arb_revoke_auth(arb);
    arb->bridge.conn_seq = 0U;
    arb->rx_stream_len = 0U;
}

int bt_data_arb_issue_challenge(bt_data_arb_t *arb, bt_cmd_channel_t ch,
                                uint8_t kind, uint64_t nonce, uint32_t now_ms,
                                uint32_t *out_src_epoch, uint8_t *out_err)
{
    if (arb == NULL || ch != BT_CMD_CH_BLE || kind != UA01_KIND_BT_RAW_DATA) {
        if (out_err) *out_err = BT_DATA_ERR_FORMAT;
        return -1;
    }
    if (!arb->bridge.sync_ok || arb->bridge.bridge_boot_id == 0U || arb->bridge.conn_seq == 0U) {
        if (out_err) *out_err = BT_DATA_ERR_LEGACY_BRIDGE;
        return -1;
    }
    if (arb->work_mode != 1U || arb->effective_src != BT_DATA_SRC_SPP || arb->switch_state != BT_SWITCH_IDLE) {
        if (out_err) *out_err = BT_DATA_ERR_UNAUTHORIZED;
        return -1;
    }
    arb->chal_valid = 1U;
    arb->chal_kind = kind;
    arb->chal_nonce = nonce;
    arb->chal_src_epoch = arb->src_epoch;
    arb->chal_expire_ms = now_ms + UA01_CHAL_TIMEOUT_MS;
    if (out_src_epoch) *out_src_epoch = arb->src_epoch;
    if (out_err) *out_err = BT_DATA_ERR_OK;
    return 0;
}

int bt_data_arb_submit_ticket(bt_data_arb_t *arb, bt_cmd_channel_t ch,
                              const uint8_t ticket[UA01_TICKET_LEN],
                              uint32_t now_ms, uint8_t *out_err)
{
    uint64_t nonce;
    uint32_t expected_epoch;
    uint32_t lease_s = 0U;
    int ok;

    if (arb == NULL || ch != BT_CMD_CH_BLE || ticket == NULL) {
        if (out_err) *out_err = BT_DATA_ERR_FORMAT;
        return -1;
    }
    if (!arb->bridge.sync_ok || arb->bridge.bridge_boot_id == 0U || arb->bridge.conn_seq == 0U) {
        if (out_err) *out_err = BT_DATA_ERR_LEGACY_BRIDGE;
        return -1;
    }
    if (!arb->chal_valid || (int32_t)(now_ms - arb->chal_expire_ms) >= 0) {
        invalidate_challenge(arb);
        if (out_err) *out_err = BT_DATA_ERR_UNAUTHORIZED;
        return -1;
    }
    nonce = arb->chal_nonce;
    expected_epoch = arb->chal_src_epoch;
    /* Single-use nonce destroyed immediately on submission. */
    invalidate_challenge(arb);

    if (arb->work_mode != 1U || arb->effective_src != BT_DATA_SRC_SPP ||
        arb->src_epoch != expected_epoch || arb->switch_state != BT_SWITCH_IDLE) {
        if (out_err) *out_err = BT_DATA_ERR_UNAUTHORIZED;
        return -1;
    }
    if (arb->verify_ticket == NULL) {
        if (out_err) *out_err = BT_DATA_ERR_UNAUTHORIZED;
        return -1;
    }
    ok = arb->verify_ticket(arb->verify_user, ticket, arb->uid_raw,
                            nonce, UA01_KIND_BT_RAW_DATA, expected_epoch, &lease_s);
    if (!ok || lease_s == 0U) {
        if (out_err) *out_err = BT_DATA_ERR_UNAUTHORIZED;
        return -1;
    }
    arb->auth_valid = 1U;
    arb->auth_boot_id = arb->bridge.bridge_boot_id;
    arb->auth_conn_seq = arb->bridge.conn_seq;
    arb->auth_src_epoch = arb->src_epoch;
    arb->auth_expire_ms = now_ms + lease_s * 1000U;
    if (out_err) *out_err = BT_DATA_ERR_OK;
    return 0;
}

int bt_data_arb_is_bt_authorized_for(const bt_data_arb_t *arb,
                                     uint32_t boot_id, uint16_t conn_seq,
                                     uint32_t now_ms)
{
    if (arb == NULL || !arb->auth_valid || !arb->bridge.sync_ok) {
        return 0;
    }
    if (arb->work_mode != 1U || arb->effective_src != BT_DATA_SRC_SPP) {
        return 0;
    }
    if (arb->auth_boot_id != boot_id || arb->auth_conn_seq != conn_seq ||
        arb->auth_src_epoch != arb->src_epoch) {
        return 0;
    }
    if ((int32_t)(now_ms - arb->auth_expire_ms) >= 0) {
        return 0;
    }
    return 1;
}

uint8_t bt_data_arb_on_bt_raw_packet(bt_data_arb_t *arb,
                                     uint32_t boot_id, uint16_t conn_seq,
                                     size_t len, uint32_t now_ms)
{
    if (arb == NULL || len == 0U || len > BT_DATA_RAW_MAX_PAYLOAD) {
        return BT_DATA_ERR_FORMAT;
    }
    if (arb->switch_state != BT_SWITCH_IDLE) {
        arb->bt_rejected_busy += 1U;
        return BT_DATA_ERR_BUSY;
    }
    if (!bt_data_arb_is_bt_authorized_for(arb, boot_id, conn_seq, now_ms)) {
        arb->bt_rejected_unauth += 1U;
        return BT_DATA_ERR_UNAUTHORIZED;
    }
    if (arb->history_queue_blocks >= arb->history_queue_cap) {
        arb->bt_rejected_full += 1U;
        return BT_DATA_ERR_QUEUE_FULL;
    }
    arb->history_queue_blocks += 1U;
    arb->bt_enqueued_packets += 1U;
    return BT_DATA_ERR_OK;
}

int bt_data_arb_can_emit_tx_reply(const bt_data_arb_t *arb,
                                  uint32_t req_boot_id, uint16_t req_conn_seq)
{
    if (arb == NULL || !arb->bridge.sync_ok) {
        return 0;
    }
    if (arb->bridge.bridge_boot_id != req_boot_id || arb->bridge.conn_seq != req_conn_seq) {
        return 0;
    }
    return 1;
}

void bt_data_arb_on_mode_change(bt_data_arb_t *arb, uint8_t new_mode)
{
    if (arb == NULL) {
        return;
    }
    arb->work_mode = new_mode;
    /* S5a: any mode transition resets temporary source to RS232, clears pending switch & revokes auth. */
    arb->effective_src = BT_DATA_SRC_RS232;
    arb->src_epoch += 1U;
    clear_pending_switch(arb);
    bt_data_arb_revoke_auth(arb);
    /* Preserve history_queue_blocks! Never clear historical queue on mode/source transitions. */
}

void bt_data_arb_on_reset(bt_data_arb_t *arb)
{
    uint8_t uid[12];
    uint32_t cap;
    if (arb == NULL) {
        return;
    }
    memcpy(uid, arb->uid_raw, 12U);
    cap = arb->history_queue_cap;
    bt_data_arb_init(arb, 1U, uid, cap);
}
