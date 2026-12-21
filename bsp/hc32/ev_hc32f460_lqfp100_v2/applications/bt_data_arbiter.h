/* Copyright (c) 2026, youyoutech. */
/* SPDX-License-Identifier: Apache-2.0 */
#ifndef BT_DATA_ARBITER_H
#define BT_DATA_ARBITER_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* CTRL2 0x09/0x0A raw data uplink error codes (V3.0). */
#define BT_DATA_ERR_OK             0U
#define BT_DATA_ERR_FORMAT         1U
#define BT_DATA_ERR_NOT_ACTIVE_SRC 2U  /* SPP not active source or mismatched session/epoch */
#define BT_DATA_ERR_WRONG_MODE     5U
#define BT_DATA_ERR_BUSY           6U  /* Switch in progress or RS232 partial build_len > 0 */
#define BT_DATA_ERR_QUEUE_FULL     7U  /* >= 31 blocks queued (reserves 32nd slot for RS232) */
#define BT_DATA_ERR_LEGACY_BRIDGE  10U /* Bridge not V2-synced */
#define BT_DATA_ERR_NO_ENDPOINT    11U
#define BT_DATA_ERR_TOO_LONG       21U

#define BT_DATA_RAW_MAX_PAYLOAD    256U
#define BT_DATA_BT_QUEUE_LIMIT     31U /* Reserve 1 of 32 RAM queue blocks for RS232. */

typedef enum {
    BT_DATA_SRC_RS232 = 0,
    BT_DATA_SRC_SPP   = 1
} bt_data_src_t;

typedef enum {
    BT_SWITCH_IDLE = 0,
    BT_SWITCH_PENDING_EXIT_MAINT = 1,
    BT_SWITCH_ARMED = 2
} bt_switch_state_t;

typedef enum {
    BT_CMD_CH_RS232 = 0,
    BT_CMD_CH_BLE   = 1
} bt_cmd_channel_t;

typedef enum {
    BT_SWITCH_RES_APPLIED = 0,
    BT_SWITCH_RES_PENDING_EXIT_MAINT = 1,
    BT_SWITCH_RES_ARMED_WAIT_RX = 2,
    BT_SWITCH_RES_BUSY = 3,
    BT_SWITCH_RES_CANCELLED = 4,
    BT_SWITCH_RES_INVALID = 5
} bt_switch_result_t;

typedef enum {
    BT_HANDOFF_NOOP = 0,
    BT_HANDOFF_COMMITTED = 1,
    BT_HANDOFF_CANCELLED_DIRTY = 2,
    BT_HANDOFF_DEFERRED_EXIT = 3
} bt_handoff_result_t;

/* Compact bitfield layout inside bt_data_arb_t.flags (16 bits). */
#define BT_ARB_F_WORK_MODE1       (1U << 0)
#define BT_ARB_F_EFF_SPP          (1U << 1)
#define BT_ARB_F_SW_STATE_MASK    (3U << 2)
#define BT_ARB_F_SW_STATE_SHIFT   2U
#define BT_ARB_F_SW_TARGET_SPP    (1U << 4)
#define BT_ARB_F_SW_TRAILING_RAW  (1U << 5)
#define BT_ARB_F_BRIDGE_SYNC_OK   (1U << 6)
#define BT_ARB_F_PEER_V2_LATCHED  (1U << 7)
#define BT_ARB_F_COMPAT_LEGACY_RX (1U << 8) /* Enabled before first V2 sync; cleared permanently on V2 sync. */
#define BT_ARB_F_SW_REQ_BLE       (1U << 9)

/* 5-layer RX drain snapshot supplied by pc_rs232 + pc_maint + raw_uplink + drv_usart. */
typedef struct {
    uint32_t hw_pos;              /* Live DMA2 ring write progress */
    uint32_t last_published_pos;  /* Last software-published DMA ring read position */
    uint32_t sw_fifo_len;         /* Software RX FIFO live unread bytes */
    uint32_t raw_build_len;       /* raw_uplink s_build_len */
    uint32_t rx_activity_seq;     /* Atomic counter incremented on RX progress */
    uint8_t  sr_rxne;             /* UART SR.RXNE live hardware flag */
    uint8_t  rx_stage_busy;       /* rs232_rx thread in read/dispatch fence */
    uint8_t  maint_active;        /* pc_maint_active() */
    uint8_t  maint_has_escape;    /* pc_maint_has_escape_candidate() */
    uint8_t  maint_skip_next_lf;  /* pc_maint_exit_lf_pending() */
} bt_data_rx_drain_snap_t;

/* Optional external diagnostic counters (kept separate from 24 B core state). */
typedef struct {
    uint32_t commit_cnt;
    uint32_t cancel_cnt;
    uint32_t rs232_enqueued_bytes;
    uint32_t rs232_ignored_bytes;
    uint32_t bt_enqueued_packets;
    uint32_t bt_rejected_src;
    uint32_t bt_rejected_busy;
    uint32_t bt_rejected_full;
    uint32_t stale_rx_dropped;
    uint32_t stale_tx_cancelled;
    uint32_t stream_resets;
} bt_data_arb_stats_t;

/* Compact V3.0 core arbiter state: 24 bytes (<= 64 B static RAM increment target).
 * Contains ZERO duplicate queue counters, ZERO cached UID copies, ZERO callback pointers. */
typedef struct {
    uint32_t bridge_boot_id;     /* 0..3   */
    uint32_t src_epoch;          /* 4..7   */
    uint32_t switch_req_epoch;   /* 8..11  */
    uint32_t switch_deadline_ms; /* 12..15 */
    uint16_t conn_seq;           /* 16..17 */
    uint16_t flags;              /* 18..19 */
    uint8_t  sync_seq;           /* 20     */
    uint8_t  reserved[3];        /* 21..23 */
} bt_data_arb_t;

/* Compile-time guard: core arbiter state MUST remain <= 64 bytes. */
typedef char bt_data_arb_size_check_t[(sizeof(bt_data_arb_t) <= 64U) ? 1 : -1];

/* Inline state accessors. */
static __inline uint8_t bt_data_arb_work_mode(const bt_data_arb_t *a)
{
    return (a && (a->flags & BT_ARB_F_WORK_MODE1)) ? 1U : 0U;
}
static __inline bt_data_src_t bt_data_arb_effective_src(const bt_data_arb_t *a)
{
    return (a && (a->flags & BT_ARB_F_EFF_SPP)) ? BT_DATA_SRC_SPP : BT_DATA_SRC_RS232;
}
static __inline bt_switch_state_t bt_data_arb_switch_state(const bt_data_arb_t *a)
{
    return a ? (bt_switch_state_t)((a->flags & BT_ARB_F_SW_STATE_MASK) >> BT_ARB_F_SW_STATE_SHIFT)
             : BT_SWITCH_IDLE;
}
static __inline bt_data_src_t bt_data_arb_switch_target(const bt_data_arb_t *a)
{
    return (a && (a->flags & BT_ARB_F_SW_TARGET_SPP)) ? BT_DATA_SRC_SPP : BT_DATA_SRC_RS232;
}
static __inline uint8_t bt_data_arb_sync_ok(const bt_data_arb_t *a)
{
    return (a && (a->flags & BT_ARB_F_BRIDGE_SYNC_OK)) ? 1U : 0U;
}
static __inline uint8_t bt_data_arb_peer_v2(const bt_data_arb_t *a)
{
    return (a && (a->flags & BT_ARB_F_PEER_V2_LATCHED)) ? 1U : 0U;
}

void bt_data_arb_init(bt_data_arb_t *arb, uint8_t work_mode);
void bt_data_arb_set_legacy_compat(bt_data_arb_t *arb, uint8_t allow_legacy_id0);
void bt_data_arb_cancel_switch(bt_data_arb_t *arb, bt_data_arb_stats_t *stats);

/* Switch request entry (from RS232 protected maintenance or BLE CTRL2 0x01).
 * Neither channel commits synchronously; rs232_rx is the SOLE executor of commit_switch
 * via bt_data_arb_on_rx_handoff(). */
bt_switch_result_t bt_data_arb_request_switch(bt_data_arb_t *arb,
                                              bt_cmd_channel_t ch,
                                              bt_data_src_t target,
                                              const bt_data_rx_drain_snap_t *snap,
                                              uint32_t now_ms,
                                              uint32_t timeout_ms);

/* Notification when maint_raw emits ordinary business bytes (returns 1 if RS232 should enqueue). */
int bt_data_arb_on_rs232_raw(bt_data_arb_t *arb, size_t len, bt_data_arb_stats_t *stats);

/* Unified handoff executed EXCLUSIVELY by rs232_rx (including frame_len == 0 software wakeup). */
bt_handoff_result_t bt_data_arb_on_rx_handoff(bt_data_arb_t *arb,
                                              const bt_data_rx_drain_snap_t *snap,
                                              uint32_t now_ms,
                                              bt_data_arb_stats_t *stats);

/* Bridge lifecycle (NTNL_BRIDGE_SYNC / NTNL_DATA.id / SPP disconnect).
 * *out_clear_stream is set to 1 whenever caller MUST clear real CTRL2 RX buffer (s_rx_length = 0). */
void bt_data_arb_on_bridge_sync(bt_data_arb_t *arb,
                                uint8_t in_flags,
                                uint32_t boot_id, uint16_t conn_seq, uint8_t sync_seq,
                                uint8_t *out_ack_flags,
                                uint32_t *out_ack_boot_id,
                                uint16_t *out_ack_conn_seq,
                                uint8_t *out_ack_sync_seq,
                                uint8_t *out_clear_stream,
                                bt_data_arb_stats_t *stats);

void bt_data_arb_on_bridge_data_id(bt_data_arb_t *arb, uint16_t id,
                                   uint8_t *out_accept, uint8_t *out_req_resync,
                                   uint8_t *out_clear_stream,
                                   bt_data_arb_stats_t *stats);

void bt_data_arb_on_spp_disconnect(bt_data_arb_t *arb, uint8_t *out_clear_stream,
                                   bt_data_arb_stats_t *stats);

/* V3.0: Check whether a synced SPP session is currently eligible to send business raw data.
 * When SPP is selected, disconnect pauses reception and retains SPP; once a new valid
 * connection completes V2 bridge sync, it may send business data directly. */
int bt_data_arb_is_bt_tx_ready_for(const bt_data_arb_t *arb,
                                   uint32_t boot_id, uint16_t conn_seq,
                                   uint8_t sync_seq);

/* Pure admission check before/inside real raw_uplink enqueue lock.
 * Checks format (len), mode, bridge sync, switch busy, active SPP source & session match,
 * endpoint configured, rs232 partial build_len (6), and real queued_blocks < 31 (7). */
uint8_t bt_data_arb_check_bt_raw_enqueue(bt_data_arb_t *arb,
                                         uint32_t boot_id, uint16_t conn_seq,
                                         uint8_t sync_seq,
                                         uint32_t expected_src_epoch,
                                         size_t len,
                                         uint8_t endpoint_configured,
                                         uint16_t real_queued_blocks,
                                         uint16_t real_build_len,
                                         bt_data_arb_stats_t *stats);

/* Downlink async TX work-item guard (drops stale replies on boot/conn/sync change). */
int bt_data_arb_can_emit_tx_reply(const bt_data_arb_t *arb,
                                  uint32_t req_boot_id, uint16_t req_conn_seq,
                                  uint8_t req_sync_seq);

/* Mode change / NV reset / reboot handler (resets temporary source to RS232, retains queue). */
void bt_data_arb_on_mode_change(bt_data_arb_t *arb, uint8_t new_mode,
                                bt_data_arb_stats_t *stats);
void bt_data_arb_on_reset(bt_data_arb_t *arb, uint8_t work_mode);

#ifdef __cplusplus
}
#endif

#endif /* BT_DATA_ARBITER_H */
