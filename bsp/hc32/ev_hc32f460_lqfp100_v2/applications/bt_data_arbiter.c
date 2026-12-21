/* Copyright (c) 2026, youyoutech. */
/* SPDX-License-Identifier: Apache-2.0 */
#include "bt_data_arbiter.h"
#include "ntn_link.h"
#include <string.h>

static void set_sw_state(bt_data_arb_t *arb, bt_switch_state_t st)
{
    arb->flags = (uint16_t)((arb->flags & (uint16_t)(0xFFFFU ^ BT_ARB_F_SW_STATE_MASK)) |
                            (((uint16_t)st << BT_ARB_F_SW_STATE_SHIFT) & BT_ARB_F_SW_STATE_MASK));
}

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
    set_sw_state(arb, BT_SWITCH_IDLE);
    arb->flags &= (uint16_t)(0xFFFFU ^ (BT_ARB_F_SW_TARGET_SPP | BT_ARB_F_SW_TRAILING_RAW | BT_ARB_F_SW_REQ_BLE));
    arb->switch_req_epoch = 0U;
    arb->switch_deadline_ms = 0U;
}

void bt_data_arb_init(bt_data_arb_t *arb, uint8_t work_mode)
{
    if (arb == NULL) {
        return;
    }
    memset(arb, 0, sizeof(*arb));
    if (work_mode == 1U) {
        arb->flags |= BT_ARB_F_WORK_MODE1;
    }
    /* Allow legacy v1.0 bridge (id=0, no BRIDGE_SYNC) read-only/existing CTRL2 traffic
     * strictly until the first valid V2 BRIDGE_SYNC arrives, which latches PEER_V2_LATCHED
     * and permanently clears COMPAT_LEGACY_RX. */
    arb->flags |= BT_ARB_F_COMPAT_LEGACY_RX;
    arb->src_epoch = 1U;
}

void bt_data_arb_set_legacy_compat(bt_data_arb_t *arb, uint8_t allow_legacy_id0)
{
    if (arb == NULL) {
        return;
    }
    if (allow_legacy_id0 && !bt_data_arb_peer_v2(arb)) {
        arb->flags |= BT_ARB_F_COMPAT_LEGACY_RX;
    } else {
        arb->flags &= (uint16_t)(0xFFFFU ^ BT_ARB_F_COMPAT_LEGACY_RX);
    }
}

void bt_data_arb_cancel_switch(bt_data_arb_t *arb, bt_data_arb_stats_t *stats)
{
    if (arb == NULL) {
        return;
    }
    if (bt_data_arb_switch_state(arb) != BT_SWITCH_IDLE) {
        if (stats) {
            stats->cancel_cnt += 1U;
        }
        clear_pending_switch(arb);
    }
}

/* SOLE commit point -- called ONLY from bt_data_arb_on_rx_handoff() on rs232_rx thread. */
static void commit_switch_locked(bt_data_arb_t *arb, bt_data_src_t target,
                                 bt_data_arb_stats_t *stats)
{
    if (target == BT_DATA_SRC_SPP) {
        arb->flags |= BT_ARB_F_EFF_SPP;
    } else {
        arb->flags &= (uint16_t)(0xFFFFU ^ BT_ARB_F_EFF_SPP);
    }
    arb->src_epoch += 1U;
    if (arb->src_epoch == 0U) {
        arb->src_epoch = 1U;
    }
    if (stats) {
        stats->commit_cnt += 1U;
    }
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
    if (!bt_data_arb_work_mode(arb)) {
        return BT_SWITCH_RES_INVALID;
    }
    if (bt_data_arb_switch_state(arb) != BT_SWITCH_IDLE) {
        return BT_SWITCH_RES_BUSY;
    }
    if (target == bt_data_arb_effective_src(arb)) {
        return BT_SWITCH_RES_APPLIED;
    }

    arb->switch_req_epoch = arb->src_epoch;
    arb->switch_deadline_ms = now_ms + (timeout_ms ? timeout_ms : 60000U);
    arb->flags &= (uint16_t)(0xFFFFU ^ (BT_ARB_F_SW_TARGET_SPP | BT_ARB_F_SW_TRAILING_RAW | BT_ARB_F_SW_REQ_BLE));
    if (target == BT_DATA_SRC_SPP) {
        arb->flags |= BT_ARB_F_SW_TARGET_SPP;
    }

    if (ch == BT_CMD_CH_RS232) {
        /* Protected RS232 maintenance session: register async exit-commit transaction. */
        set_sw_state(arb, BT_SWITCH_PENDING_EXIT_MAINT);
        return BT_SWITCH_RES_PENDING_EXIT_MAINT;
    }

    /* BLE request does NOT commit synchronously: pre-check drain snapshot, then arm
     * for rs232_rx handoff and return BT_SWITCH_RES_ARMED_WAIT_RX. */
    if (!rx_snap_is_clean(snap)) {
        clear_pending_switch(arb);
        return BT_SWITCH_RES_BUSY;
    }
    arb->flags |= BT_ARB_F_SW_REQ_BLE;
    set_sw_state(arb, BT_SWITCH_ARMED);
    return BT_SWITCH_RES_ARMED_WAIT_RX;
}

int bt_data_arb_on_rs232_raw(bt_data_arb_t *arb, size_t len, bt_data_arb_stats_t *stats)
{
    if (arb == NULL || len == 0U || !bt_data_arb_work_mode(arb)) {
        return 0;
    }
    /* Any ordinary business byte arriving BEFORE T_commit belongs to old source & cancels switch. */
    if (bt_data_arb_switch_state(arb) != BT_SWITCH_IDLE) {
        arb->flags |= BT_ARB_F_SW_TRAILING_RAW;
    }
    if (bt_data_arb_effective_src(arb) == BT_DATA_SRC_RS232) {
        if (stats) {
            stats->rs232_enqueued_bytes += (uint32_t)len;
        }
        return 1;
    }
    if (stats) {
        stats->rs232_ignored_bytes += (uint32_t)len;
    }
    return 0;
}

bt_handoff_result_t bt_data_arb_on_rx_handoff(bt_data_arb_t *arb,
                                              const bt_data_rx_drain_snap_t *snap,
                                              uint32_t now_ms,
                                              bt_data_arb_stats_t *stats)
{
    bt_switch_state_t sw_state;
    if (arb == NULL || snap == NULL) {
        return BT_HANDOFF_NOOP;
    }
    sw_state = bt_data_arb_switch_state(arb);
    if (sw_state == BT_SWITCH_IDLE) {
        return BT_HANDOFF_NOOP;
    }
    if (!bt_data_arb_work_mode(arb) || arb->src_epoch != arb->switch_req_epoch) {
        if (stats) stats->cancel_cnt += 1U;
        clear_pending_switch(arb);
        return BT_HANDOFF_CANCELLED_DIRTY;
    }
    if ((int32_t)(now_ms - arb->switch_deadline_ms) >= 0) {
        if (stats) stats->cancel_cnt += 1U;
        clear_pending_switch(arb);
        return BT_HANDOFF_CANCELLED_DIRTY;
    }
    if (arb->flags & BT_ARB_F_SW_TRAILING_RAW) {
        if (stats) stats->cancel_cnt += 1U;
        clear_pending_switch(arb);
        return BT_HANDOFF_CANCELLED_DIRTY;
    }
    if (sw_state == BT_SWITCH_PENDING_EXIT_MAINT &&
        (snap->maint_active || snap->maint_has_escape || snap->maint_skip_next_lf)) {
        /* Still exiting maintenance or waiting bounded CR-only LF window. */
        return BT_HANDOFF_DEFERRED_EXIT;
    }
    if (sw_state == BT_SWITCH_PENDING_EXIT_MAINT) {
        set_sw_state(arb, BT_SWITCH_ARMED);
    }
    /* At T_commit: verify all 5 drain layers AND zero unpublished DMA bytes. */
    if (!rx_snap_is_clean(snap)) {
        if (stats) stats->cancel_cnt += 1U;
        clear_pending_switch(arb);
        return BT_HANDOFF_CANCELLED_DIRTY;
    }
    commit_switch_locked(arb, bt_data_arb_switch_target(arb), stats);
    return BT_HANDOFF_COMMITTED;
}

void bt_data_arb_on_bridge_sync(bt_data_arb_t *arb,
                                uint8_t in_flags,
                                uint32_t boot_id, uint16_t conn_seq, uint8_t sync_seq,
                                uint8_t *out_ack_flags,
                                uint32_t *out_ack_boot_id,
                                uint16_t *out_ack_conn_seq,
                                uint8_t *out_ack_sync_seq,
                                uint8_t *out_clear_stream,
                                bt_data_arb_stats_t *stats)
{
    uint8_t is_open;
    uint8_t is_reset;
    uint8_t same_tx;
    if (out_clear_stream) {
        *out_clear_stream = 0U;
    }
    if (arb == NULL) {
        return;
    }
    if (boot_id == 0U || sync_seq == 0U) {
        arb->flags &= (uint16_t)(0xFFFFU ^ BT_ARB_F_BRIDGE_SYNC_OK);
        if (out_clear_stream) *out_clear_stream = 1U;
        if (stats) {
            stats->stream_resets += 1U;
            stats->stale_tx_cancelled += 1U;
        }
        if (out_ack_flags) *out_ack_flags = (uint8_t)(NTNL_ACK_FLAG_REQUEST_SYNC | NTNL_ACK_FLAG_PROTO_V2);
        if (out_ack_boot_id) *out_ack_boot_id = 0U;
        if (out_ack_conn_seq) *out_ack_conn_seq = 0U;
        if (out_ack_sync_seq) *out_ack_sync_seq = 0U;
        return;
    }

    /* Latch V2 protocol capability permanently once any valid BRIDGE_SYNC arrives. */
    arb->flags |= BT_ARB_F_PEER_V2_LATCHED;
    arb->flags &= (uint16_t)(0xFFFFU ^ BT_ARB_F_COMPAT_LEGACY_RX);

    is_open = ((in_flags & NTNL_SYNC_FLAG_CONN_OPEN) && conn_seq != 0U) ? 1U : 0U;
    is_reset = (in_flags & NTNL_SYNC_FLAG_RESET_STREAM) ? 1U : 0U;
    same_tx = (arb->bridge_boot_id == boot_id &&
               arb->conn_seq == conn_seq &&
               arb->sync_seq == sync_seq) ? 1U : 0U;

    if (!is_open) {
        /* Bridge reports RFCOMM closed: close sync gate, clear CTRL2 stream, retain effective_src! */
        arb->bridge_boot_id = boot_id;
        arb->conn_seq = 0U;
        arb->sync_seq = sync_seq;
        arb->flags &= (uint16_t)(0xFFFFU ^ BT_ARB_F_BRIDGE_SYNC_OK);
        if (out_clear_stream) *out_clear_stream = 1U;
        if (stats) {
            stats->stream_resets += 1U;
            stats->stale_tx_cancelled += 1U;
        }
        if (out_ack_flags) *out_ack_flags = (uint8_t)(NTNL_ACK_FLAG_SYNC_OK | NTNL_ACK_FLAG_PROTO_V2);
        if (out_ack_boot_id) *out_ack_boot_id = boot_id;
        if (out_ack_conn_seq) *out_ack_conn_seq = 0U;
        if (out_ack_sync_seq) *out_ack_sync_seq = sync_seq;
        return;
    }

    /* Distinguish benign retransmit (same boot/conn/sync_seq, already synced, no RESET_STREAM)
     * from a fresh open/resync/overflow event, which MUST reset CTRL2 stream and invalidate
     * any stale TX replies tied to the previous transaction. */
    if (!same_tx || is_reset || !bt_data_arb_sync_ok(arb)) {
        if (out_clear_stream) *out_clear_stream = 1U;
        if (stats) {
            stats->stream_resets += 1U;
            stats->stale_tx_cancelled += 1U;
        }
    }

    arb->bridge_boot_id = boot_id;
    arb->conn_seq = conn_seq;
    arb->sync_seq = sync_seq;
    arb->flags |= BT_ARB_F_BRIDGE_SYNC_OK;

    if (out_ack_flags) {
        *out_ack_flags = (uint8_t)(NTNL_ACK_FLAG_SYNC_OK | NTNL_ACK_FLAG_CONN_OPEN | NTNL_ACK_FLAG_PROTO_V2);
    }
    if (out_ack_boot_id) *out_ack_boot_id = boot_id;
    if (out_ack_conn_seq) *out_ack_conn_seq = conn_seq;
    if (out_ack_sync_seq) *out_ack_sync_seq = sync_seq;
}

void bt_data_arb_on_bridge_data_id(bt_data_arb_t *arb, uint16_t id,
                                   uint8_t *out_accept, uint8_t *out_req_resync,
                                   uint8_t *out_clear_stream,
                                   bt_data_arb_stats_t *stats)
{
    if (out_accept) *out_accept = 0U;
    if (out_req_resync) *out_req_resync = 0U;
    if (out_clear_stream) *out_clear_stream = 0U;
    if (arb == NULL) {
        return;
    }
    if (id == 0U) {
        /* Once V2 peer is latched, id=0 is ALWAYS rejected even while awaiting resync. */
        if (!bt_data_arb_peer_v2(arb) && (arb->flags & BT_ARB_F_COMPAT_LEGACY_RX)) {
            if (out_accept) *out_accept = 1U;
            return;
        }
        arb->flags &= (uint16_t)(0xFFFFU ^ BT_ARB_F_BRIDGE_SYNC_OK);
        if (stats) {
            stats->stale_rx_dropped += 1U;
            stats->stream_resets += 1U;
        }
        if (out_clear_stream) *out_clear_stream = 1U;
        if (out_req_resync) *out_req_resync = 1U;
        return;
    }
    if (!bt_data_arb_sync_ok(arb) || arb->bridge_boot_id == 0U || arb->conn_seq == 0U) {
        if (stats) {
            stats->stale_rx_dropped += 1U;
            stats->stream_resets += 1U;
        }
        if (out_clear_stream) *out_clear_stream = 1U;
        if (out_req_resync) *out_req_resync = 1U;
        return;
    }
    if (id != arb->conn_seq) {
        /* Mismatched DATA.id is DROPPED, NEVER overwrites conn_seq, closes gate,
         * clears CTRL2 stream, and requests formal BRIDGE_SYNC. */
        arb->flags &= (uint16_t)(0xFFFFU ^ BT_ARB_F_BRIDGE_SYNC_OK);
        if (stats) {
            stats->stale_rx_dropped += 1U;
            stats->stream_resets += 1U;
        }
        if (out_clear_stream) *out_clear_stream = 1U;
        if (out_req_resync) *out_req_resync = 1U;
        return;
    }
    if (out_accept) *out_accept = 1U;
}

void bt_data_arb_on_spp_disconnect(bt_data_arb_t *arb, uint8_t *out_clear_stream,
                                   bt_data_arb_stats_t *stats)
{
    if (out_clear_stream) {
        *out_clear_stream = 0U;
    }
    if (arb == NULL) {
        return;
    }
    /* V3.0: Disconnect pauses BT reception, closes sync gate & clears stream; RETAINS SPP source. */
    arb->conn_seq = 0U;
    arb->flags &= (uint16_t)(0xFFFFU ^ BT_ARB_F_BRIDGE_SYNC_OK);
    if (out_clear_stream) {
        *out_clear_stream = 1U;
    }
    if (stats) {
        stats->stream_resets += 1U;
        stats->stale_tx_cancelled += 1U;
    }
}

int bt_data_arb_is_bt_tx_ready_for(const bt_data_arb_t *arb,
                                   uint32_t boot_id, uint16_t conn_seq,
                                   uint8_t sync_seq)
{
    if (arb == NULL || !bt_data_arb_sync_ok(arb) ||
        arb->bridge_boot_id == 0U || arb->conn_seq == 0U) {
        return 0;
    }
    if (!bt_data_arb_work_mode(arb) || bt_data_arb_effective_src(arb) != BT_DATA_SRC_SPP) {
        return 0;
    }
    if (arb->bridge_boot_id != boot_id ||
        arb->conn_seq != conn_seq ||
        arb->sync_seq != sync_seq) {
        return 0;
    }
    return 1;
}

uint8_t bt_data_arb_check_bt_raw_enqueue(bt_data_arb_t *arb,
                                         uint32_t boot_id, uint16_t conn_seq,
                                         uint8_t sync_seq,
                                         uint32_t expected_src_epoch,
                                         size_t len,
                                         uint8_t endpoint_configured,
                                         uint16_t real_queued_blocks,
                                         uint16_t real_build_len,
                                         bt_data_arb_stats_t *stats)
{
    if (arb == NULL || len == 0U) {
        return BT_DATA_ERR_FORMAT;
    }
    if (len > BT_DATA_RAW_MAX_PAYLOAD) {
        return BT_DATA_ERR_TOO_LONG;
    }
    if (!bt_data_arb_work_mode(arb)) {
        return BT_DATA_ERR_WRONG_MODE;
    }
    if (!bt_data_arb_sync_ok(arb) || arb->bridge_boot_id == 0U || arb->conn_seq == 0U) {
        if (stats) stats->bt_rejected_src += 1U;
        return BT_DATA_ERR_LEGACY_BRIDGE;
    }
    if (bt_data_arb_switch_state(arb) != BT_SWITCH_IDLE) {
        if (stats) stats->bt_rejected_busy += 1U;
        return BT_DATA_ERR_BUSY;
    }
    if (expected_src_epoch != 0U && arb->src_epoch != expected_src_epoch) {
        /* Blocks in-flight SPP packets permitted before a reverse switch. */
        if (stats) stats->bt_rejected_src += 1U;
        return BT_DATA_ERR_NOT_ACTIVE_SRC;
    }
    if (!bt_data_arb_is_bt_tx_ready_for(arb, boot_id, conn_seq, sync_seq)) {
        if (stats) stats->bt_rejected_src += 1U;
        return BT_DATA_ERR_NOT_ACTIVE_SRC;
    }
    if (!endpoint_configured) {
        return BT_DATA_ERR_NO_ENDPOINT;
    }
    if (real_build_len > 0U) {
        /* Never seal an in-progress RS232 partial block; return BUSY (6). */
        if (stats) stats->bt_rejected_busy += 1U;
        return BT_DATA_ERR_BUSY;
    }
    if (real_queued_blocks >= BT_DATA_BT_QUEUE_LIMIT) {
        /* >= 31 blocks reserves the 32nd RAM slot for RS232; return QUEUE_FULL (7). */
        if (stats) stats->bt_rejected_full += 1U;
        return BT_DATA_ERR_QUEUE_FULL;
    }
    return BT_DATA_ERR_OK;
}

int bt_data_arb_can_emit_tx_reply(const bt_data_arb_t *arb,
                                  uint32_t req_boot_id, uint16_t req_conn_seq,
                                  uint8_t req_sync_seq)
{
    if (arb == NULL) {
        return 0;
    }
    if (!bt_data_arb_peer_v2(arb) && !bt_data_arb_sync_ok(arb) &&
        (arb->flags & BT_ARB_F_COMPAT_LEGACY_RX)) {
        return (req_boot_id == 0U && req_conn_seq == 0U && req_sync_seq == 0U) ? 1 : 0;
    }
    if (!bt_data_arb_sync_ok(arb) || req_conn_seq == 0U) {
        return 0;
    }
    if (arb->bridge_boot_id != req_boot_id ||
        arb->conn_seq != req_conn_seq ||
        arb->sync_seq != req_sync_seq) {
        return 0;
    }
    return 1;
}

void bt_data_arb_on_mode_change(bt_data_arb_t *arb, uint8_t new_mode,
                                bt_data_arb_stats_t *stats)
{
    if (arb == NULL) {
        return;
    }
    if (new_mode == 1U) {
        arb->flags |= BT_ARB_F_WORK_MODE1;
    } else {
        arb->flags &= (uint16_t)(0xFFFFU ^ BT_ARB_F_WORK_MODE1);
    }
    /* V3.0: Any mode transition resets temporary source to RS232 and clears pending switch. */
    arb->flags &= (uint16_t)(0xFFFFU ^ BT_ARB_F_EFF_SPP);
    arb->src_epoch += 1U;
    if (arb->src_epoch == 0U) {
        arb->src_epoch = 1U;
    }
    clear_pending_switch(arb);
    (void)stats;
}

void bt_data_arb_on_reset(bt_data_arb_t *arb, uint8_t work_mode)
{
    bt_data_arb_init(arb, work_mode);
}
