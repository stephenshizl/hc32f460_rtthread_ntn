/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * The historical file name is retained in the MDK project, but V3 turns this
 * module into the single PC-port router. Legacy automatic telemetry and
 * top-level Modbus modes are intentionally disabled by the V3 requirements.
 */

#include "app_telemetry.h"
#include "ntn_link.h"
#include "param_manager.h"
#include "ntn_ms150.h"
#include "ntn_upgrade.h"
#include "pc_rs232.h"
#include "raw_uplink.h"
#include "mcu_local_cmd.h"
#include "pc_maint_core.h"
#include "app_flash.h"
#include <rthw.h>
#include <string.h>
#include <stdlib.h>

#ifdef DBG_TAG
#undef DBG_TAG
#endif
#define DBG_TAG "app.router"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

static rt_bool_t s_router_initialized;
static pc_maint_ctx_t s_pc_maint;
static struct rt_mutex s_maint_lock;
static struct rt_mutex s_arb_lock;
static bt_data_arb_t s_arb;
static bt_data_arb_stats_t s_arb_stats;
static rt_thread_t s_maint_thread;
static rt_bool_t s_maint_allow_exit;

static rt_uint32_t maint_now_ms(void)
{
    return (rt_uint32_t)(((rt_uint64_t)rt_tick_get() * 1000U) / RT_TICK_PER_SECOND);
}

static rt_bool_t maint_enabled(void)
{
    const param_config_t *cfg = param_get_active();
    return cfg->work_mode == PARAM_MODE_RAW_UPLINK && cfg->pc_cfg_enabled;
}

static void fill_sw_drain_snap_locked(bt_data_rx_drain_snap_t *snap)
{
    rt_uint16_t q_blocks = 0U;
    rt_uint16_t q_build = 0U;

    rt_memset(snap, 0, sizeof(*snap));
    snap->maint_active = (rt_uint8_t)pc_maint_active(&s_pc_maint);
    snap->maint_has_escape = (rt_uint8_t)pc_maint_has_escape_candidate(&s_pc_maint);
    snap->maint_skip_next_lf = (rt_uint8_t)pc_maint_exit_lf_pending(&s_pc_maint);
    raw_uplink_get_queue_depth(&q_blocks, &q_build);
    snap->raw_build_len = q_build;
}

static void sample_hw_drain_snap(bt_data_rx_drain_snap_t *snap, rt_uint8_t assume_rx_idle)
{
    pc_rs232_rx_drain_t drv;

    if (pc_rs232_get_rx_drain_state(&drv) && drv.valid)
    {
        snap->hw_pos = drv.hw_pos;
        snap->last_published_pos = drv.last_published_pos;
        snap->sw_fifo_len = drv.sw_fifo_len;
        snap->sr_rxne = drv.sr_rxne;
        snap->rx_stage_busy = assume_rx_idle ? 0U : drv.rx_stage_busy;
        snap->rx_activity_seq = drv.rx_activity_seq;
    }
    else
    {
        /* Driver live state unavailable: report dirty mismatch to prevent blind switch. */
        snap->hw_pos = 1U;
        snap->last_published_pos = 0U;
        snap->rx_stage_busy = 1U;
    }
}

/* Executed EXCLUSIVELY on rs232_rx thread (including 0-byte software wakeups). */
static void router_rx_handoff(void)
{
    bt_data_rx_drain_snap_t snap;
    rt_bool_t need_check;
    rt_base_t level;

    if (!s_router_initialized)
    {
        return;
    }
    rt_mutex_take(&s_arb_lock, RT_WAITING_FOREVER);
    need_check = (bt_data_arb_switch_state(&s_arb) != BT_SWITCH_IDLE) ? RT_TRUE : RT_FALSE;
    rt_mutex_release(&s_arb_lock);
    if (!need_check)
    {
        return;
    }
    /* Lock order: L1 (s_maint_lock) -> L2 (raw_uplink s_lock) -> L3 (s_arb_lock).
     * Complete all potentially blocking reads BEFORE the final hardware DMA/FIFO/RXNE sample. */
    if (rt_mutex_take(&s_maint_lock, rt_tick_from_millisecond(20U)) != RT_EOK)
    {
        return;
    }
    fill_sw_drain_snap_locked(&snap);
    rt_mutex_take(&s_arb_lock, RT_WAITING_FOREVER);
    /* Atomic handoff boundary: sample live DMA/FIFO/RXNE and commit/cancel in one short section. */
    level = rt_hw_interrupt_disable();
    sample_hw_drain_snap(&snap, 1U);
    (void)bt_data_arb_on_rx_handoff(&s_arb, &snap, maint_now_ms(), &s_arb_stats);
    rt_hw_interrupt_enable(level);
    rt_mutex_release(&s_arb_lock);
    rt_mutex_release(&s_maint_lock);
}

static void maint_raw(void *user, const uint8_t *data, size_t len)
{
    int allow_rs232;
    RT_UNUSED(user);
    if (!mcu_local_cmd_baud_probe_is_idle())
    {
        return;
    }
    rt_mutex_take(&s_arb_lock, RT_WAITING_FOREVER);
    allow_rs232 = bt_data_arb_on_rs232_raw(&s_arb, len, &s_arb_stats);
    rt_mutex_release(&s_arb_lock);
    if (allow_rs232)
    {
        (void)raw_uplink_input(data, (rt_size_t)len);
    }
}

static int maint_can_exit(void *user)
{
    RT_UNUSED(user);
    return (s_maint_allow_exit && mcu_local_cmd_baud_probe_is_idle()) ? 1 : 0;
}

static void maint_local_command(void *user, const uint8_t *data, size_t len)
{
    char response[2048];
    mcu_cmd_action_t action;
    RT_UNUSED(user);
    s_maint_allow_exit = RT_FALSE;
    if (!mcu_local_cmd_execute(data, (rt_size_t)len, response,
                               sizeof(response), &action))
    {
        pc_rs232_send_str("\r\n+MCUERROR:18\r\nERROR\r\n");
        return;
    }
    if (action.type == MCU_CMD_ACTION_EXIT_PC_CONFIG)
        s_maint_allow_exit = RT_TRUE;
    if (action.type == MCU_CMD_ACTION_BAUD_PROBE_ENTER ||
        action.type == MCU_CMD_ACTION_BAUD_PROBE_RESTORE)
    {
        mcu_local_cmd_apply_baud_probe(&action, response, sizeof(response));
        return;
    }
    if (action.type == MCU_CMD_ACTION_NTN_UPGRADE)
        ntn_upgrade_pc_enter();
    pc_rs232_send_str(response);
    mcu_local_cmd_apply_reboot(&action);
    if (action.type != MCU_CMD_ACTION_APPLY_RS232_BAUD) return;
    /* PENDING is sent at old baud; TX has 500 ms to drain before switching. */
    rt_thread_mdelay(500U);
    mcu_local_cmd_complete_baud(action.value, RT_TRUE, response, sizeof(response));
    pc_rs232_send_str(response);
}

static const pc_maint_callbacks_t s_maint_callbacks = {
    maint_raw, maint_local_command, RT_NULL
};

static void maint_watch_thread(void *parameter)
{
    RT_UNUSED(parameter);
    for (;;)
    {
        rt_bool_t wake_rx = RT_FALSE;
        rt_thread_mdelay(20U);
        /* Run baud-probe deadline reversion outside s_maint_lock (V1.2 N03). */
        mcu_local_cmd_baud_probe_poll();
        if (rt_mutex_take(&s_maint_lock, 0) == RT_EOK)
        {
            int lf_before = pc_maint_exit_lf_pending(&s_pc_maint);
            pc_maint_poll(&s_pc_maint, maint_now_ms(), maint_enabled(),
                          &s_maint_callbacks);
            if (lf_before && !pc_maint_exit_lf_pending(&s_pc_maint))
            {
                wake_rx = RT_TRUE;
            }
            rt_mutex_release(&s_maint_lock);
        }
        rt_mutex_take(&s_arb_lock, RT_WAITING_FOREVER);
        if (bt_data_arb_switch_state(&s_arb) != BT_SWITCH_IDLE)
        {
            wake_rx = RT_TRUE;
        }
        rt_mutex_release(&s_arb_lock);
        if (wake_rx)
        {
            pc_rs232_request_handoff_wakeup();
        }
    }
}

static void terminal_rs232_rx(const rt_uint8_t *data, rt_size_t len)
{
    rt_uint8_t mode;
    if (data == RT_NULL || len == 0U)
    {
        return;
    }
    if (ntn_upgrade_pc_input(data, len))
        return;
    mode = param_get_work_mode();
    if (mode == PARAM_MODE_AT_PASSTHROUGH)
    {
        ntn_bridge_process_pc_data(data, len);
    }
    else if (mode == PARAM_MODE_RAW_UPLINK)
    {
        rt_mutex_take(&s_maint_lock, RT_WAITING_FOREVER);
        pc_maint_input(&s_pc_maint, data, len, maint_now_ms(),
                       maint_enabled(), &s_maint_callbacks);
        rt_mutex_release(&s_maint_lock);
    }
}

int app_telemetry_init(void)
{
    if (s_router_initialized)
    {
        return RT_EOK;
    }
    pc_maint_init(&s_pc_maint);
    pc_maint_set_exit_guard(&s_pc_maint, maint_can_exit, RT_NULL);
    rt_mutex_init(&s_maint_lock, "mpc_esc", RT_IPC_FLAG_PRIO);
    rt_mutex_init(&s_arb_lock, "marb_d", RT_IPC_FLAG_PRIO);
    rt_memset(&s_arb_stats, 0, sizeof(s_arb_stats));
    bt_data_arb_init(&s_arb, param_get_work_mode());
    s_maint_thread = rt_thread_create("pcmaint", maint_watch_thread, RT_NULL,
                                      2048U, 18U, 10U);
    if (s_maint_thread == RT_NULL) return -RT_ERROR;
    rt_thread_startup(s_maint_thread);
    pc_rs232_set_rx_handler(terminal_rs232_rx);
    pc_rs232_set_handoff_handler(router_rx_handoff);
    ntn_bridge_set(param_get_work_mode() == PARAM_MODE_AT_PASSTHROUGH);
    s_router_initialized = RT_TRUE;
    LOG_I("V3 PC router: mode0 AT, mode1 RAW with guarded +++ maintenance");
    return RT_EOK;
}
INIT_APP_EXPORT(app_telemetry_init);

rt_bool_t app_telemetry_pc_config_active(void)
{
    return (s_router_initialized && pc_maint_active(&s_pc_maint)) ?
           RT_TRUE : RT_FALSE;
}

void app_telemetry_discard_maint_partial(void)
{
    if (!s_router_initialized)
    {
        return;
    }
    if (rt_mutex_take(&s_maint_lock, rt_tick_from_millisecond(50U)) == RT_EOK)
    {
        pc_maint_discard_partial(&s_pc_maint, maint_now_ms());
        rt_mutex_release(&s_maint_lock);
    }
}

void app_telemetry_on_work_mode_updated(rt_uint8_t new_mode)
{
    if (!s_router_initialized)
    {
        return;
    }
    rt_mutex_take(&s_arb_lock, RT_WAITING_FOREVER);
    bt_data_arb_on_mode_change(&s_arb, new_mode, &s_arb_stats);
    rt_mutex_release(&s_arb_lock);
}

void app_telemetry_set_mode(rt_uint8_t mode)
{
    if (param_set_work_mode(mode, PARAM_SAVE_REQUIRED) == RT_EOK)
    {
        app_telemetry_on_work_mode_updated(mode);
        ntn_bridge_set(mode == PARAM_MODE_AT_PASSTHROUGH);
        if (mode == PARAM_MODE_RAW_UPLINK)
        {
            ntn_service_request_reconnect();
        }
    }
}

bt_switch_result_t app_telemetry_request_src_switch(bt_cmd_channel_t ch, bt_data_src_t target,
                                                    rt_uint32_t wait_ms,
                                                    bt_data_src_t *out_effective,
                                                    rt_uint32_t *out_epoch)
{
    bt_data_rx_drain_snap_t snap;
    bt_switch_result_t res;
    rt_uint32_t start_epoch;

    if (!s_router_initialized)
    {
        return BT_SWITCH_RES_BUSY;
    }
    if (app_flash_op_is_busy() || ntn_upgrade_running() || ntn_upgrade_pc_active() ||
        !mcu_local_cmd_baud_probe_is_idle())
    {
        return BT_SWITCH_RES_BUSY;
    }
    rt_memset(&snap, 0, sizeof(snap));
    if (ch == BT_CMD_CH_BLE)
    {
        if (rt_mutex_take(&s_maint_lock, 0) != RT_EOK)
        {
            return BT_SWITCH_RES_BUSY;
        }
        fill_sw_drain_snap_locked(&snap);
        sample_hw_drain_snap(&snap, 0U);
        rt_mutex_release(&s_maint_lock);
    }

    rt_mutex_take(&s_arb_lock, RT_WAITING_FOREVER);
    start_epoch = s_arb.src_epoch;
    res = bt_data_arb_request_switch(&s_arb, ch, target, &snap, maint_now_ms(), 60000U);
    if (out_effective) *out_effective = bt_data_arb_effective_src(&s_arb);
    if (out_epoch) *out_epoch = s_arb.src_epoch;
    rt_mutex_release(&s_arb_lock);

    if (res == BT_SWITCH_RES_ARMED_WAIT_RX)
    {
        rt_tick_t deadline = rt_tick_get() + rt_tick_from_millisecond(wait_ms ? wait_ms : 500U);
        pc_rs232_request_handoff_wakeup();
        while ((rt_int32_t)(rt_tick_get() - deadline) < 0)
        {
            bt_switch_state_t sw;
            bt_data_src_t eff;
            rt_uint32_t ep;
            rt_mutex_take(&s_arb_lock, RT_WAITING_FOREVER);
            sw = bt_data_arb_switch_state(&s_arb);
            eff = bt_data_arb_effective_src(&s_arb);
            ep = s_arb.src_epoch;
            rt_mutex_release(&s_arb_lock);
            if (sw == BT_SWITCH_IDLE)
            {
                if (out_effective) *out_effective = eff;
                if (out_epoch) *out_epoch = ep;
                return (eff == target && ep != start_epoch) ?
                       BT_SWITCH_RES_APPLIED : BT_SWITCH_RES_CANCELLED;
            }
            rt_thread_mdelay(5U);
        }
        /* R3: Cancel armed switch on timeout so it can never commit late after returning BUSY. */
        rt_mutex_take(&s_arb_lock, RT_WAITING_FOREVER);
        if (bt_data_arb_switch_state(&s_arb) == BT_SWITCH_IDLE)
        {
            bt_data_src_t eff = bt_data_arb_effective_src(&s_arb);
            rt_uint32_t ep = s_arb.src_epoch;
            rt_mutex_release(&s_arb_lock);
            if (out_effective) *out_effective = eff;
            if (out_epoch) *out_epoch = ep;
            return (eff == target && ep != start_epoch) ?
                   BT_SWITCH_RES_APPLIED : BT_SWITCH_RES_CANCELLED;
        }
        bt_data_arb_cancel_switch(&s_arb, &s_arb_stats);
        if (out_effective) *out_effective = bt_data_arb_effective_src(&s_arb);
        if (out_epoch) *out_epoch = s_arb.src_epoch;
        rt_mutex_release(&s_arb_lock);
        return BT_SWITCH_RES_BUSY;
    }
    else if (res == BT_SWITCH_RES_PENDING_EXIT_MAINT)
    {
        pc_rs232_request_handoff_wakeup();
    }
    return res;
}

void app_telemetry_get_src_status(bt_data_src_t *out_effective, rt_uint32_t *out_epoch,
                                  bt_switch_state_t *out_sw_state,
                                  rt_bool_t *out_sync_ok, rt_bool_t *out_bt_tx_ready,
                                  rt_uint32_t req_boot_id, rt_uint16_t req_conn_seq,
                                  rt_uint8_t req_sync_seq,
                                  bt_data_arb_stats_t *out_stats)
{
    if (!s_router_initialized)
    {
        if (out_effective) *out_effective = BT_DATA_SRC_RS232;
        if (out_epoch) *out_epoch = 0U;
        if (out_sw_state) *out_sw_state = BT_SWITCH_IDLE;
        if (out_sync_ok) *out_sync_ok = RT_FALSE;
        if (out_bt_tx_ready) *out_bt_tx_ready = RT_FALSE;
        return;
    }
    rt_mutex_take(&s_arb_lock, RT_WAITING_FOREVER);
    if (out_effective) *out_effective = bt_data_arb_effective_src(&s_arb);
    if (out_epoch) *out_epoch = s_arb.src_epoch;
    if (out_sw_state) *out_sw_state = bt_data_arb_switch_state(&s_arb);
    if (out_sync_ok) *out_sync_ok = bt_data_arb_sync_ok(&s_arb) ? RT_TRUE : RT_FALSE;
    if (out_bt_tx_ready)
    {
        *out_bt_tx_ready = (req_conn_seq != 0U &&
                            bt_data_arb_is_bt_tx_ready_for(&s_arb, req_boot_id, req_conn_seq,
                                                           req_sync_seq))
                           ? RT_TRUE : RT_FALSE;
    }
    if (out_stats) *out_stats = s_arb_stats;
    rt_mutex_release(&s_arb_lock);
}

void app_telemetry_on_bridge_sync(rt_uint8_t in_flags, rt_uint32_t boot_id,
                                  rt_uint16_t conn_seq, rt_uint8_t sync_seq,
                                  rt_uint8_t *out_ack_flags, rt_uint32_t *out_ack_boot_id,
                                  rt_uint16_t *out_ack_conn_seq, rt_uint8_t *out_ack_sync_seq,
                                  rt_uint8_t *out_clear_stream)
{
    if (!s_router_initialized)
    {
        if (out_ack_flags) *out_ack_flags = (rt_uint8_t)(NTNL_ACK_FLAG_REQUEST_SYNC | NTNL_ACK_FLAG_PROTO_V2);
        if (out_ack_boot_id) *out_ack_boot_id = 0U;
        if (out_ack_conn_seq) *out_ack_conn_seq = 0U;
        if (out_ack_sync_seq) *out_ack_sync_seq = 0U;
        if (out_clear_stream) *out_clear_stream = 1U;
        return;
    }
    rt_mutex_take(&s_arb_lock, RT_WAITING_FOREVER);
    bt_data_arb_on_bridge_sync(&s_arb, in_flags, boot_id, conn_seq, sync_seq,
                               out_ack_flags, out_ack_boot_id, out_ack_conn_seq,
                               out_ack_sync_seq, out_clear_stream, &s_arb_stats);
    rt_mutex_release(&s_arb_lock);
}

void app_telemetry_on_bridge_data_id(rt_uint16_t id, rt_uint8_t *out_accept,
                                     rt_uint8_t *out_req_resync, rt_uint8_t *out_clear_stream)
{
    if (!s_router_initialized)
    {
        if (out_accept) *out_accept = 0U;
        if (out_req_resync) *out_req_resync = 1U;
        if (out_clear_stream) *out_clear_stream = 1U;
        return;
    }
    rt_mutex_take(&s_arb_lock, RT_WAITING_FOREVER);
    bt_data_arb_on_bridge_data_id(&s_arb, id, out_accept, out_req_resync,
                                  out_clear_stream, &s_arb_stats);
    rt_mutex_release(&s_arb_lock);
}

void app_telemetry_get_bridge_session(rt_uint32_t *out_boot_id, rt_uint16_t *out_conn_seq,
                                      rt_uint8_t *out_sync_seq, rt_bool_t *out_sync_ok)
{
    if (!s_router_initialized)
    {
        if (out_boot_id) *out_boot_id = 0U;
        if (out_conn_seq) *out_conn_seq = 0U;
        if (out_sync_seq) *out_sync_seq = 0U;
        if (out_sync_ok) *out_sync_ok = RT_FALSE;
        return;
    }
    rt_mutex_take(&s_arb_lock, RT_WAITING_FOREVER);
    if (out_boot_id) *out_boot_id = s_arb.bridge_boot_id;
    if (out_conn_seq) *out_conn_seq = s_arb.conn_seq;
    if (out_sync_seq) *out_sync_seq = s_arb.sync_seq;
    if (out_sync_ok) *out_sync_ok = bt_data_arb_sync_ok(&s_arb) ? RT_TRUE : RT_FALSE;
    rt_mutex_release(&s_arb_lock);
}

rt_bool_t app_telemetry_can_emit_bt_tx(rt_uint32_t req_boot_id, rt_uint16_t req_conn_seq,
                                       rt_uint8_t req_sync_seq)
{
    rt_bool_t ok;
    if (!s_router_initialized)
    {
        return RT_FALSE;
    }
    rt_mutex_take(&s_arb_lock, RT_WAITING_FOREVER);
    ok = bt_data_arb_can_emit_tx_reply(&s_arb, req_boot_id, req_conn_seq, req_sync_seq)
         ? RT_TRUE : RT_FALSE;
    rt_mutex_release(&s_arb_lock);
    return ok;
}

typedef struct
{
    rt_uint32_t boot_id;
    rt_uint16_t conn_seq;
    rt_uint8_t  sync_seq;
    rt_uint32_t expected_src_epoch;
} bt_admit_ctx_t;

static rt_uint8_t bt_admit_under_queue_lock(void *raw_ctx, rt_size_t len,
                                            rt_uint8_t endpoint_valid,
                                            rt_uint16_t queued_blocks,
                                            rt_uint16_t build_len)
{
    const bt_admit_ctx_t *actx = (const bt_admit_ctx_t *)raw_ctx;
    rt_uint8_t err;
    /* Lock order: caller holds L2 (raw_uplink s_lock), we take L3 (s_arb_lock). */
    rt_mutex_take(&s_arb_lock, RT_WAITING_FOREVER);
    err = bt_data_arb_check_bt_raw_enqueue(&s_arb, actx->boot_id, actx->conn_seq,
                                           actx->sync_seq, actx->expected_src_epoch,
                                           len, endpoint_valid, queued_blocks,
                                           build_len, &s_arb_stats);
    if (err == BT_DATA_ERR_OK)
    {
        s_arb_stats.bt_enqueued_packets += 1U;
    }
    rt_mutex_release(&s_arb_lock);
    return err;
}

rt_uint8_t app_telemetry_enqueue_bt_raw(rt_uint32_t boot_id, rt_uint16_t conn_seq,
                                        rt_uint8_t sync_seq,
                                        const rt_uint8_t *data, rt_size_t len,
                                        rt_uint16_t *out_accepted_len)
{
    bt_admit_ctx_t actx;
    if (!s_router_initialized)
    {
        if (out_accepted_len) *out_accepted_len = 0U;
        return BT_DATA_ERR_BUSY;
    }
    rt_mutex_take(&s_arb_lock, RT_WAITING_FOREVER);
    actx.boot_id = boot_id;
    actx.conn_seq = conn_seq;
    actx.sync_seq = sync_seq;
    actx.expected_src_epoch = s_arb.src_epoch;
    rt_mutex_release(&s_arb_lock);
    return raw_uplink_enqueue_bt_packet(data, len, bt_admit_under_queue_lock,
                                        &actx, out_accepted_len);
}

static void terminal_mode(int argc, char **argv)
{
    int mode;
    if (argc != 2)
    {
        rt_kprintf("Usage: terminal_mode <0:AT|1:RAW>\n");
        return;
    }
    mode = atoi(argv[1]);
    if (mode < 0 || mode > 1)
    {
        rt_kprintf("Invalid mode\n");
        return;
    }
    app_telemetry_set_mode((rt_uint8_t)mode);
    rt_kprintf("mode=%u\n", param_get_work_mode());
}
MSH_CMD_EXPORT(terminal_mode, set V3 work mode 0 AT or 1 RAW);
