/* Copyright (c) 2026, youyoutech. */
/* SPDX-License-Identifier: Apache-2.0 */
#ifndef BT_MCU_OTA_H
#define BT_MCU_OTA_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BT_OTA_TARGET_MCU          1U
#define BT_OTA_CHUNK_MAX           512U
#define BT_OTA_RESP_HDR_LEN        16U
#define BT_OTA_BEGIN_REQ_LEN       56U
#define BT_OTA_DATA_HDR_LEN        12U
#define BT_OTA_CTRL_REQ_LEN        8U
#define BT_OTA_IDLE_TIMEOUT_MS     60000UL
#define BT_OTA_PACKAGE_MIN         0x840UL
#define BT_OTA_PACKAGE_MAX_DEFAULT 0x5C000UL

typedef enum {
    BT_OTA_OP_STATUS = 0x01U,
    BT_OTA_OP_BEGIN  = 0x02U,
    BT_OTA_OP_DATA   = 0x03U,
    BT_OTA_OP_FINISH = 0x04U,
    BT_OTA_OP_ABORT  = 0x05U,
    BT_OTA_OP_REBOOT = 0x06U
} bt_ota_op_t;

typedef enum {
    BT_OTA_ERR_OK            = 0U,
    BT_OTA_ERR_FORMAT        = 1U,
    BT_OTA_ERR_NOT_CONFIRMED = 2U,
    BT_OTA_ERR_STORAGE       = 3U,
    BT_OTA_ERR_BAD_IMAGE     = 4U,
    BT_OTA_ERR_LOW_POWER     = 5U,
    BT_OTA_ERR_BUSY          = 6U,
    BT_OTA_ERR_SESSION       = 7U,
    BT_OTA_ERR_OFFSET        = 8U,
    BT_OTA_ERR_STATE         = 9U,
    BT_OTA_ERR_COMMIT        = 10U
} bt_ota_err_t;

typedef enum {
    BT_OTA_STATE_IDLE            = 0U,
    BT_OTA_STATE_RECEIVING       = 1U,
    BT_OTA_STATE_VERIFYING       = 2U,
    BT_OTA_STATE_READY_TO_REBOOT = 3U,
    BT_OTA_STATE_REBOOTING       = 4U,
    BT_OTA_STATE_FAILED          = 5U
} bt_ota_state_t;

typedef struct {
    int      (*is_supported)(void *user);
    int      (*storage_ready)(void *user);
    int      (*is_confirmed)(void *user);
    int      (*voltage_ok)(void *user);
    int      (*is_busy_external)(void *user);
    int      (*erase_secondary)(void *user, uint8_t *out_low_power);
    int      (*write_secondary)(void *user, uint32_t offset, const uint8_t *data,
                                uint32_t len, uint8_t *out_low_power);
    int      (*read_secondary)(void *user, uint32_t offset, uint8_t *dst, uint32_t len);
    uint8_t  (*verify_and_stage)(void *user, uint32_t total_size,
                                 const uint8_t expected_sha256[32],
                                 const uint8_t expected_build_id[16]);
    void     (*get_identity)(void *user, char build_hex[33], char uid_hex[25],
                             uint32_t *out_layout, uint32_t *out_boot_abi,
                             uint32_t *out_max_size);
    uint32_t (*now_ms)(void *user);
    void     (*feed_wdt)(void *user);
    int      (*acquire_exclusive)(void *user);
    void     (*release_exclusive)(void *user);
} bt_mcu_ota_ops_t;

typedef struct {
    const bt_mcu_ota_ops_t *ops;
    void     *user;
    uint8_t   state;
    uint8_t   owner_sync_seq;
    uint16_t  owner_conn_seq;
    uint32_t  owner_boot_id;
    uint32_t  session_id;
    uint32_t  next_session_id;
    uint32_t  total_size;
    uint32_t  received;
    uint32_t  last_chunk_off;
    uint16_t  last_chunk_len;
    uint8_t   last_error;
    uint8_t   exclusive_held;
    uint8_t   erasing;
    uint8_t   in_op;
    uint8_t   reserved[2];
    uint32_t  last_activity_ms;
    uint8_t   expected_sha256[32];
    uint8_t   expected_build_id[16];
} bt_mcu_ota_ctx_t;

void bt_mcu_ota_init(bt_mcu_ota_ctx_t *ctx, const bt_mcu_ota_ops_t *ops, void *user);

/* Periodic idle timeout housekeeping (reclaims uncommitted RECEIVING sessions
 * after 60 s even if no new OTA frames arrive, preserving committed READY_TO_REBOOT).
 * Returns 1 if an expired session was reclaimed, 0 otherwise. */
int bt_mcu_ota_tick(bt_mcu_ota_ctx_t *ctx);

/* Returns 1 if an MCU Bluetooth OTA erase, upload, verify, or reboot transition is active. */
int bt_mcu_ota_is_active(const bt_mcu_ota_ctx_t *ctx);

/* Processes one CTRL2 0x0B payload and writes CTRL2 0x0C response into resp_out.
 * Returns response payload length (>0), or 0 only if resp_out/resp_cap invalid.
 * Sets *out_trigger_reboot = 1 strictly after OTA_OP_REBOOT succeeds. */
size_t bt_mcu_ota_handle_frame(bt_mcu_ota_ctx_t *ctx,
                               uint32_t req_boot_id, uint16_t req_conn_seq, uint8_t req_sync_seq,
                               const uint8_t *req, size_t req_len,
                               uint8_t *resp_out, size_t resp_cap,
                               uint8_t *out_trigger_reboot);

/* Production target singleton adapters (implemented in bt_mcu_ota.c under RT-Thread). */
void bt_mcu_ota_target_init(void);
void bt_mcu_ota_target_tick(void);
int bt_mcu_ota_target_is_active(void);
size_t bt_mcu_ota_target_handle(uint32_t req_boot_id, uint16_t req_conn_seq, uint8_t req_sync_seq,
                                const uint8_t *req, size_t req_len,
                                uint8_t *resp_out, size_t resp_cap,
                                uint8_t *out_trigger_reboot);

#ifdef __cplusplus
}
#endif

#endif /* BT_MCU_OTA_H */
