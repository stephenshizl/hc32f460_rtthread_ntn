/* SPDX-License-Identifier: Apache-2.0 */

#ifndef __RAW_UPLINK_H__
#define __RAW_UPLINK_H__

#include <rtthread.h>

typedef struct
{
    rt_uint32_t input_bytes;
    rt_uint32_t modem_accepted_bytes;
    rt_uint32_t rejected_bytes;
    rt_uint32_t rejected_blocks;
    rt_uint32_t send_failures;
    rt_uint32_t unknown_results;
    rt_uint32_t flash_persisted_bytes;
    rt_uint32_t flash_write_failures;
    rt_uint32_t held_endpoint_blocks;
    rt_uint32_t generated_bytes;
    rt_uint32_t generated_rejected_blocks;
    rt_uint16_t queued_blocks;
    rt_uint16_t building_bytes;
    rt_uint32_t queued_bytes;
} raw_uplink_stats_t;

int raw_uplink_init(void);
rt_err_t raw_uplink_input(const rt_uint8_t *data, rt_size_t len);
rt_err_t raw_uplink_enqueue_generated(const rt_uint8_t *data, rt_size_t len);
void raw_uplink_get_queue_depth(rt_uint16_t *out_blocks, rt_uint16_t *out_build_len);
/* Admit one whole Bluetooth raw packet (1..256 B) with caller-supplied lock-safe check hook.
 * Returns BT_DATA_ERR_* (0=OK, 2=unauth, 5=wrong mode, 6=busy/RS232 partial, 7=queue>=31, 11=no endpoint). */
typedef rt_uint8_t (*raw_bt_admit_fn)(void *ctx, rt_size_t len, rt_uint8_t endpoint_valid,
                                      rt_uint16_t queued_blocks, rt_uint16_t build_len);
rt_uint8_t raw_uplink_enqueue_bt_packet(const rt_uint8_t *data, rt_size_t len,
                                        raw_bt_admit_fn admit_fn, void *admit_ctx,
                                        rt_uint16_t *out_accepted_len);
void raw_uplink_get_stats(raw_uplink_stats_t *out_stats);
rt_err_t raw_uplink_clear(void);

#endif /* __RAW_UPLINK_H__ */
