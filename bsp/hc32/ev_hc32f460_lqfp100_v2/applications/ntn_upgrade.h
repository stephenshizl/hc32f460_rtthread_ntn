/* Copyright (c) 2026, youyoutech. SPDX-License-Identifier: Apache-2.0 */
#ifndef __NTN_UPGRADE_H__
#define __NTN_UPGRADE_H__

#include <rtthread.h>

rt_bool_t ntn_upgrade_available(void);
rt_bool_t ntn_upgrade_recovery_pending(void);
rt_bool_t ntn_upgrade_running(void);
rt_bool_t ntn_upgrade_pc_active(void);
rt_bool_t ntn_upgrade_bt_active(void);
void ntn_upgrade_bt_tick(void);
rt_size_t ntn_upgrade_bt_handle(rt_uint32_t boot_id, rt_uint16_t conn_seq,
                                rt_uint8_t sync_seq,
                                const rt_uint8_t *wire, rt_size_t wire_len,
                                rt_uint8_t *reply_out, rt_size_t reply_cap);
rt_bool_t ntn_upgrade_pc_input(const rt_uint8_t *data, rt_size_t len);
void ntn_upgrade_pc_reset_rx(void);
void ntn_upgrade_pc_enter(void);
void ntn_upgrade_lock(void);
void ntn_upgrade_unlock(void);

#endif
