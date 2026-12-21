/* SPDX-License-Identifier: Apache-2.0 */

#ifndef __APP_TELEMETRY_H__
#define __APP_TELEMETRY_H__

#include <rtthread.h>
#include "bt_data_arbiter.h"

/* Retained only for the P2 Modbus adapter build; V3 P0 does not transmit it. */
#define NTAP_MSG_TYPE_MODBUS_DATA  0x04U

int app_telemetry_init(void);
void app_telemetry_set_mode(rt_uint8_t mode);
void app_telemetry_on_work_mode_updated(rt_uint8_t new_mode);
/* Read-only diagnostic indicator; avoid taking router mutex inside AT callbacks. */
rt_bool_t app_telemetry_pc_config_active(void);
/* Discard partial buffered command fragment while preserving Mode 1 maintenance session. */
void app_telemetry_discard_maint_partial(void);

/* Mode 1 input source arbitration & bridge lifecycle hooks (youyoutech). */
bt_switch_result_t app_telemetry_request_src_switch(bt_cmd_channel_t ch, bt_data_src_t target,
                                                    rt_uint32_t wait_ms,
                                                    bt_data_src_t *out_effective,
                                                    rt_uint32_t *out_epoch);
void app_telemetry_get_src_status(bt_data_src_t *out_effective, rt_uint32_t *out_epoch,
                                  bt_switch_state_t *out_sw_state,
                                  rt_bool_t *out_sync_ok, rt_bool_t *out_bt_tx_ready,
                                  rt_uint32_t req_boot_id, rt_uint16_t req_conn_seq,
                                  rt_uint8_t req_sync_seq,
                                  bt_data_arb_stats_t *out_stats);
void app_telemetry_on_bridge_sync(rt_uint8_t in_flags, rt_uint32_t boot_id,
                                  rt_uint16_t conn_seq, rt_uint8_t sync_seq,
                                  rt_uint8_t *out_ack_flags, rt_uint32_t *out_ack_boot_id,
                                  rt_uint16_t *out_ack_conn_seq, rt_uint8_t *out_ack_sync_seq,
                                  rt_uint8_t *out_clear_stream);
void app_telemetry_on_bridge_data_id(rt_uint16_t id, rt_uint8_t *out_accept,
                                     rt_uint8_t *out_req_resync, rt_uint8_t *out_clear_stream);
void app_telemetry_get_bridge_session(rt_uint32_t *out_boot_id, rt_uint16_t *out_conn_seq,
                                      rt_uint8_t *out_sync_seq, rt_bool_t *out_sync_ok);
rt_bool_t app_telemetry_can_emit_bt_tx(rt_uint32_t req_boot_id, rt_uint16_t req_conn_seq,
                                       rt_uint8_t req_sync_seq);

/* CTRL2 0x09 whole-packet admission & enqueue into real raw_uplink queue. */
rt_uint8_t app_telemetry_enqueue_bt_raw(rt_uint32_t boot_id, rt_uint16_t conn_seq,
                                        rt_uint8_t sync_seq,
                                        const rt_uint8_t *data, rt_size_t len,
                                        rt_uint16_t *out_accepted_len);

#endif /* __APP_TELEMETRY_H__ */
