/* Copyright (c) 2026, youyoutech. */
/* SPDX-License-Identifier: Apache-2.0 */
#ifndef BT_DATA_ARBITER_H
#define BT_DATA_ARBITER_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Shared UA01 ticket layout (140 B, reused across D=kind 3 and U0/U1/U2=kind 1/2). */
#define UA01_MAGIC_0           'U'
#define UA01_MAGIC_1           'A'
#define UA01_MAGIC_2           '0'
#define UA01_MAGIC_3           '1'
#define UA01_TICKET_LEN        140U
#define UA01_KIND_MCU_OTA      1U
#define UA01_KIND_NTN_OTA      2U
#define UA01_KIND_BT_RAW_DATA  3U
#define UA01_CHAL_TIMEOUT_MS   60000U

/* CTRL2 raw data uplink errors (matches V2.2.2 spec). */
#define BT_DATA_ERR_OK             0U
#define BT_DATA_ERR_FORMAT         1U
#define BT_DATA_ERR_UNAUTHORIZED   2U
#define BT_DATA_ERR_BUSY           6U
#define BT_DATA_ERR_LEGACY_BRIDGE  10U
#define BT_DATA_ERR_QUEUE_FULL     11U

#define BT_DATA_RAW_MAX_PAYLOAD    256U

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
    BT_SWITCH_RES_BUSY = 2,
    BT_SWITCH_RES_CANCELLED = 3,
    BT_SWITCH_RES_INVALID = 4
} bt_switch_result_t;

typedef enum {
    BT_HANDOFF_NOOP = 0,
    BT_HANDOFF_COMMITTED = 1,
    BT_HANDOFF_CANCELLED_DIRTY = 2,
    BT_HANDOFF_DEFERRED_EXIT = 3
} bt_handoff_result_t;

/* 5-layer RX drain snapshot supplied by pc_rs232 + pc_maint + raw_uplink + drv_usart. */
typedef struct {
    uint32_t hw_pos;              /* Live DMA2 ring write progress */
    uint32_t last_published_pos;  /* Last software-published DMA ring read position */
    uint8_t  sr_rxne;             /* UART SR.RXNE live hardware flag */
    uint32_t sw_fifo_len;         /* Software RX FIFO live unread bytes */
    uint8_t  rx_stage_busy;       /* rs232_rx thread in read/dispatch fence */
    uint8_t  maint_active;        /* pc_maint_active() */
    uint8_t  maint_has_escape;    /* pc_maint_has_escape_candidate() */
    uint8_t  maint_skip_next_lf;  /* pc_maint_exit_lf_pending() */
    uint32_t raw_build_len;       /* raw_uplink s_build_len */
    uint32_t rx_activity_seq;     /* Atomic counter incremented on RX progress */
} bt_data_rx_drain_snap_t;

typedef struct {
    uint32_t bridge_boot_id;
    uint16_t conn_seq;
    uint8_t  sync_ok;
} bt_bridge_link_state_t;

typedef int (*bt_data_ticket_verify_fn)(void *user,
                                        const uint8_t ticket[UA01_TICKET_LEN],
                                        const uint8_t uid_raw[12],
                                        uint64_t expected_nonce,
                                        uint8_t expected_kind,
                                        uint32_t expected_src_epoch,
                                        uint32_t *out_lease_s);

typedef struct {
    /* Persistent/configured mode mirrored from param_manager (default 1 in tests or set explicitly). */
    uint8_t work_mode;
    bt_data_src_t effective_src;
    uint32_t src_epoch;

    /* Pending switch request (at most one active transaction). */
    bt_switch_state_t switch_state;
    bt_data_src_t switch_target;
    uint32_t switch_req_src_epoch;
    uint32_t switch_seq0;
    uint32_t switch_deadline_ms;
    uint8_t  switch_trailing_raw_seen;
    uint32_t commit_hw_pos;
    uint8_t  commit_hw_pos_valid;

    /* Bridge sync & connection ownership. */
    bt_bridge_link_state_t bridge;

    /* Single-use UA01 challenge & bound authorization record. */
    uint8_t  uid_raw[12];
    uint8_t  chal_valid;
    uint8_t  chal_kind;
    uint64_t chal_nonce;
    uint32_t chal_src_epoch;
    uint32_t chal_expire_ms;

    uint8_t  auth_valid;
    uint32_t auth_boot_id;
    uint16_t auth_conn_seq;
    uint32_t auth_src_epoch;
    uint32_t auth_expire_ms;

    /* Optional external verifier hook (offline fixture injects deterministic verifier). */
    bt_data_ticket_verify_fn verify_ticket;
    void *verify_user;

    /* Observable counters for S2a/S2b/S3/S4a/S5a verification. */
    uint32_t commit_cnt;
    uint32_t cancel_cnt;
    uint32_t rs232_enqueued_bytes;
    uint32_t rs232_ignored_bytes;
    uint32_t bt_enqueued_packets;
    uint32_t bt_rejected_unauth;
    uint32_t bt_rejected_busy;
    uint32_t bt_rejected_full;
    uint32_t stale_rx_dropped;
    uint32_t stale_tx_cancelled;
    uint32_t history_queue_blocks;
    uint32_t history_queue_cap;
    uint32_t rx_stream_len; /* Simulated CTRL2 reassembly partial length */
} bt_data_arb_t;

void bt_data_arb_init(bt_data_arb_t *arb, uint8_t work_mode, const uint8_t uid_raw[12],
                      uint32_t queue_cap);
void bt_data_arb_set_verifier(bt_data_arb_t *arb, bt_data_ticket_verify_fn fn, void *user);
void bt_data_arb_revoke_auth(bt_data_arb_t *arb);

/* Switch request entry (from RS232 protected maintenance or BLE CTRL2 0x01). */
bt_switch_result_t bt_data_arb_request_switch(bt_data_arb_t *arb,
                                              bt_cmd_channel_t ch,
                                              bt_data_src_t target,
                                              const bt_data_rx_drain_snap_t *snap,
                                              uint32_t now_ms,
                                              uint32_t timeout_ms);

/* Notification when maint_raw emits ordinary business bytes while switch is pending. */
void bt_data_arb_on_rs232_raw(bt_data_arb_t *arb, size_t len);

/* Unified handoff executed exclusively by rs232_rx (including frame_len == 0 software wakeup). */
bt_handoff_result_t bt_data_arb_on_rx_handoff(bt_data_arb_t *arb,
                                              const bt_data_rx_drain_snap_t *snap,
                                              uint32_t now_ms);

/* Bridge lifecycle (NTNL_BRIDGE_SYNC / NTNL_DATA.id / SPP disconnect). */
void bt_data_arb_on_bridge_sync(bt_data_arb_t *arb,
                                uint32_t boot_id, uint16_t conn_seq,
                                uint8_t *out_ack_flags,
                                uint32_t *out_ack_boot_id,
                                uint16_t *out_ack_conn_seq);
void bt_data_arb_on_bridge_data_id(bt_data_arb_t *arb, uint16_t id,
                                   uint8_t *out_accept, uint8_t *out_req_resync);
void bt_data_arb_on_spp_disconnect(bt_data_arb_t *arb);

/* UA01 challenge-response authorization (target_kind = 3). */
int bt_data_arb_issue_challenge(bt_data_arb_t *arb, bt_cmd_channel_t ch,
                                uint8_t kind, uint64_t nonce, uint32_t now_ms,
                                uint32_t *out_src_epoch, uint8_t *out_err);
int bt_data_arb_submit_ticket(bt_data_arb_t *arb, bt_cmd_channel_t ch,
                              const uint8_t ticket[UA01_TICKET_LEN],
                              uint32_t now_ms, uint8_t *out_err);
int bt_data_arb_is_bt_authorized_for(const bt_data_arb_t *arb,
                                     uint32_t boot_id, uint16_t conn_seq,
                                     uint32_t now_ms);

/* Business uplink packet gate (CTRL2 0x09 -> 0x0A local enqueue status). */
uint8_t bt_data_arb_on_bt_raw_packet(bt_data_arb_t *arb,
                                     uint32_t boot_id, uint16_t conn_seq,
                                     size_t len, uint32_t now_ms);

/* Downlink async TX work-item guard (drops stale replies on epoch/boot change). */
int bt_data_arb_can_emit_tx_reply(const bt_data_arb_t *arb,
                                  uint32_t req_boot_id, uint16_t req_conn_seq);

/* Mode change / NV reset / reboot handler (S5a). */
void bt_data_arb_on_mode_change(bt_data_arb_t *arb, uint8_t new_mode);
void bt_data_arb_on_reset(bt_data_arb_t *arb);

#ifdef __cplusplus
}
#endif

#endif /* BT_DATA_ARBITER_H */
