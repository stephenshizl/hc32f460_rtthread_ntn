/*
 * Copyright (c) 2026, youyoutech.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-10-14     Stephen      First version: MS150 Iridium NTN modem driver & PC transparent bridge
 */

#include "ntn_ms150.h"
#include "hw_power.h"
#include "pc_rs232.h"
#include "param_manager.h"
#include "mcu_local_cmd.h"
#include "gnss_um220.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include "task_wdt.h"
#include "ntn_upgrade.h"
#include "drv_usart.h"
#include <rthw.h>

#define DBG_TAG "ntn.ms150"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

#define NTN_THREAD_STACK_SZ     2048
#define NTN_THREAD_PRIO         10
#define NTN_AT_LINE_MAX_SZ      2048U
#define NTN_AT_INTERBYTE_MS     2000U
#define NTN_AT_WHOLE_LINE_MS    30000U
#define NTN_SERVICE_STACK_SZ    7168U
#define NTN_SERVICE_THREAD_PRIO 17U
#define NTN_RX_LINE_MAX_SZ      1472U
#define NTN_RX_QUERY_PERIOD_MS  5000U
#define NTN_LOCATION_MAX_AGE_MS 5000U
#define NTN_LOCATION_HORIZONTAL_M 500.0
#define NTN_LOCATION_VERTICAL_MM 100000L
#define NTN_LOCATION_CONFIRMATIONS 3U
#define NTN_LOCATION_SAMPLE_MS 1000U

typedef struct
{
    long latitude_mdeg;
    long longitude_mdeg;
    long altitude_mm;
} ntn_location_t;

typedef struct
{
    rt_bool_t valid;
    ntn_location_t location;
    unsigned int mismatched;
} ntn_profile_t;

enum
{
    NTN_PROFILE_CLEAN,
    NTN_PROFILE_DIRTY,
    NTN_PROFILE_VERIFY
};

static rt_device_t              _ntn_dev           = RT_NULL;
static struct rt_semaphore      _sem_rx;
static struct rt_semaphore      _sem_resp;
static struct rt_semaphore      _sem_awake;
static struct rt_mutex          _mutex_cmd;
static struct rt_mutex          _mutex_resp;
static struct rt_mutex          _mutex_tx;
static struct rt_mutex          _mutex_at_line;
static rt_thread_t              _rx_thread         = RT_NULL;
static rt_thread_t              _service_thread    = RT_NULL;

static ntn_stats_t              _stats;
static rt_bool_t                _bridge_active     = RT_FALSE;
static rt_bool_t                _inited            = RT_FALSE;

/* AT Command Transaction Management */
static volatile rt_bool_t       _cmd_waiting       = RT_FALSE;
static volatile rt_err_t        _cmd_status        = RT_EOK;
static char                    *_cur_resp_buf      = RT_NULL;
static rt_size_t                _cur_resp_sz       = 0;
static rt_size_t                _cur_resp_idx      = 0;
static rt_bool_t                _cmd_final_received;
static rt_bool_t                _cmd_resp_truncated;
static rt_bool_t                _cmd_expect_reboot;
static char                     _result_line[64];
static rt_size_t                _result_line_len;
static rt_bool_t                _result_line_overflow;

/* V3 mode-0 AT line assembly. Buffer holds content; CR is added on transmit. */
static rt_uint8_t               _at_line_buf[NTN_AT_LINE_MAX_SZ];
static rt_size_t                _at_line_len       = 0;
static rt_bool_t                _at_discarding     = RT_FALSE;
static rt_bool_t                _at_skip_next_lf   = RT_FALSE;
static rt_tick_t                _at_line_start_tick;
static rt_tick_t                _at_last_byte_tick;
static volatile rt_bool_t       _at_timeout_pending;
static rt_timer_t               _at_timeout_timer  = RT_NULL;
static char                     _local_response[2048];
static struct rt_mutex          _service_lock;
static ntn_service_status_t     _service_status;
static rt_tick_t                _service_next_retry;
static rt_uint8_t               _service_fail_count;
static rt_uint32_t              _service_active_key;
static volatile rt_uint32_t     _ntn_power_gen;
static rt_uint32_t              _service_active_gen;
static rt_uint32_t              _service_active_boot_gen = 1U;
typedef enum
{
    NTN_RDY_NONE = 0,
    NTN_RDY_POWER_ON,
    NTN_RDY_LEO_MKRB,
    NTN_RDY_PROFILE_MKRB
} ntn_rdy_reason_t;
static volatile rt_uint32_t     _ntn_boot_gen = 1U;
static volatile ntn_rdy_reason_t _ntn_expect_rdy_reason = NTN_RDY_NONE;
static volatile rt_tick_t       _ntn_expect_rdy_deadline = 0U;
static volatile rt_uint32_t     _service_leo_confirmed_gen = 0U;
static volatile rt_uint32_t     _service_ready_boot_gen = 0U;
static volatile rt_uint32_t     _service_ready_pwr_gen = 0U;
static volatile rt_uint32_t     _service_ready_cfg_key = 0U;
static volatile rt_bool_t       _service_send_ready_flag = RT_FALSE;

/* Pure-RAM helpers for IRQ-safe critical sections (never block or access Flash). */
static void ntn_arm_expected_rdy(ntn_rdy_reason_t reason, rt_uint32_t window_ms)
{
    rt_base_t level = rt_hw_interrupt_disable();
    _ntn_expect_rdy_reason = reason;
    _ntn_expect_rdy_deadline = rt_tick_get() + rt_tick_from_millisecond(window_ms);
    rt_hw_interrupt_enable(level);
}

static void ntn_clear_expected_rdy(void)
{
    rt_base_t level = rt_hw_interrupt_disable();
    _ntn_expect_rdy_reason = NTN_RDY_NONE;
    _ntn_expect_rdy_deadline = 0U;
    rt_hw_interrupt_enable(level);
}

static void ntn_clear_expected_rdy_if(ntn_rdy_reason_t reason)
{
    rt_base_t level = rt_hw_interrupt_disable();
    if (_ntn_expect_rdy_reason == reason)
    {
        _ntn_expect_rdy_reason = NTN_RDY_NONE;
        _ntn_expect_rdy_deadline = 0U;
    }
    rt_hw_interrupt_enable(level);
}

static void ntn_handle_rdy_generation_lockfree(rt_bool_t *out_expected, rt_uint32_t *out_new_gen)
{
    rt_base_t level = rt_hw_interrupt_disable();
    rt_tick_t now = rt_tick_get();
    rt_bool_t expected = (_ntn_expect_rdy_reason != NTN_RDY_NONE &&
                          (rt_int32_t)(now - _ntn_expect_rdy_deadline) < 0) ? RT_TRUE : RT_FALSE;
    _ntn_expect_rdy_reason = NTN_RDY_NONE;
    _ntn_expect_rdy_deadline = 0U;
    _ntn_boot_gen++;
    if (_ntn_boot_gen == 0U) _ntn_boot_gen = 1U;
    _service_ready_boot_gen = 0U;
    _service_ready_pwr_gen = 0U;
    _service_ready_cfg_key = 0U;
    _service_send_ready_flag = RT_FALSE;
    if (!expected)
    {
        _service_leo_confirmed_gen = 0U;
    }
    if (out_expected) *out_expected = expected;
    if (out_new_gen) *out_new_gen = _ntn_boot_gen;
    rt_hw_interrupt_enable(level);
}

static void ntn_snapshot_gens(rt_uint32_t *out_boot_gen, rt_uint32_t *out_pwr_gen)
{
    rt_base_t level = rt_hw_interrupt_disable();
    if (out_boot_gen) *out_boot_gen = _ntn_boot_gen;
    if (out_pwr_gen) *out_pwr_gen = _ntn_power_gen;
    rt_hw_interrupt_enable(level);
}

static void service_on_modem_rdy(rt_bool_t expected, rt_uint32_t new_boot_gen);
static struct rt_mutex          _downlink_lock;
static ntn_downlink_t           _last_downlink;
static rt_uint32_t              _downlink_count;
static rt_uint32_t              _downlink_parse_errors;
static rt_uint8_t               _rx_line[NTN_RX_LINE_MAX_SZ];
static rt_size_t                _rx_line_len;
static rt_bool_t                _rx_query_requested;
static rt_tick_t                _rx_next_query_tick;
static ntn_location_t           _ntn_applied_location;
static ntn_location_t           _ntn_written_location;
static rt_bool_t                _ntn_verify_location;
static rt_uint8_t               _ntn_profile_state;
static rt_tick_t                _ntn_location_sample_tick;
static rt_uint8_t               _ntn_horizontal_count;
static rt_uint8_t               _ntn_vertical_count;
static volatile rt_uint32_t     _ntn_boot_count;
static volatile rt_bool_t       _cmd_recovery_required;
static volatile rt_bool_t       _debug_locked;
static volatile rt_tick_t       _debug_lock_deadline;
static volatile rt_bool_t       _pc_command_active;
static volatile rt_bool_t       _modem_sleeping;
static volatile rt_tick_t       _pc_command_deadline;
static ntn_raw_rx_handler_t     _raw_rx_handler;
static volatile rt_bool_t _identity_query_active;
static ntn_downlink_handler_t   _downlink_handler;
static volatile rt_bool_t _upgrade_uart;
static volatile rt_size_t _upgrade_wait_len;
static rt_uint32_t _upgrade_baud = NTN_DEFAULT_BAUDRATE;
static struct rt_ringbuffer _upgrade_ring;
static rt_uint8_t _upgrade_buf[1024] __attribute__((aligned(4)));
static rt_uint16_t _upgrade_dma_tail;
static struct rt_semaphore _upgrade_rx;
static rt_bool_t _upgrade_rx_overrun;

static int ntn_hex_value(char ch)
{
    if (ch >= '0' && ch <= '9') return ch - '0';
    if (ch >= 'A' && ch <= 'F') return ch - 'A' + 10;
    if (ch >= 'a' && ch <= 'f') return ch - 'a' + 10;
    return -1;
}

static void ntn_publish_receive_line(const rt_uint8_t *line, rt_size_t line_len)
{
    static const char prefix[] = "+MKRECEIVE:";
    const char *p;
    char *end;
    unsigned long socket_id;
    unsigned long data_len;
    rt_size_t hex_len;
    rt_size_t i;
    ntn_downlink_t event;

    if (line_len < sizeof(prefix) - 1U ||
        rt_memcmp(line, prefix, sizeof(prefix) - 1U) != 0)
    {
        return;
    }
    p = (const char *)line + sizeof(prefix) - 1U;
    socket_id = strtoul(p, &end, 10);
    if (end == p || *end != ',') goto parse_error;
    p = end + 1;
    data_len = strtoul(p, &end, 10);
    if (end == p || socket_id < 1U || socket_id > 5U ||
        data_len > NTN_DOWNLINK_MAX_LEN) goto parse_error;
    if (*end == '\0')
    {
        if (data_len > 0U) _rx_query_requested = RT_TRUE;
        return;
    }
    if (*end != ',') goto parse_error;
    p = end + 1;
    hex_len = rt_strlen(p);
    if (hex_len != data_len * 2U) goto parse_error;

    rt_mutex_take(&_downlink_lock, RT_WAITING_FOREVER);
    for (i = 0U; i < data_len; i++)
    {
        int high = ntn_hex_value(p[i * 2U]);
        int low = ntn_hex_value(p[i * 2U + 1U]);
        if (high < 0 || low < 0)
        {
            rt_mutex_release(&_downlink_lock);
            goto parse_error;
        }
        _last_downlink.data[i] = (rt_uint8_t)((high << 4) | low);
    }
    _last_downlink.valid = RT_TRUE;
    _last_downlink.socket_id = (rt_uint8_t)socket_id;
    _last_downlink.data_len = (rt_uint16_t)data_len;
    _last_downlink.sequence++;
    _last_downlink.received_tick = rt_tick_get();
    _downlink_count++;
    event = _last_downlink;
    rt_mutex_release(&_downlink_lock);
    LOG_I("NTN downlink received: socket=%u len=%u seq=%u",
          socket_id, data_len, _last_downlink.sequence);
    if (_downlink_handler != RT_NULL)
    {
        _downlink_handler(&event);
    }
    return;

parse_error:
    _downlink_parse_errors++;
    LOG_W("Invalid +MKRECEIVE line discarded (len=%u)", line_len);
}

/* Called by the RX thread only; the PC bridge still receives the original bytes. */
static void ntn_command_receive(const rt_uint8_t *data, rt_size_t length)
{
    rt_bool_t rdy_seen = RT_FALSE;
    rt_bool_t rdy_expected = RT_FALSE;
    rt_uint32_t rdy_new_gen = _ntn_boot_gen;

    rt_mutex_take(&_mutex_resp, RT_WAITING_FOREVER);
    for (rt_size_t i = 0U; i < length; i++)
    {
        char ch = (char)data[i];
        if (_cmd_waiting && _cur_resp_buf != RT_NULL)
        {
            if (_cur_resp_idx + 1U < _cur_resp_sz)
            {
                _cur_resp_buf[_cur_resp_idx++] = ch;
                _cur_resp_buf[_cur_resp_idx] = '\0';
            }
            else
            {
                _cmd_resp_truncated = RT_TRUE;
            }
        }
        if (ch == '\r' || ch == '\n')
        {
            rt_bool_t success;
            rt_bool_t failure;
            rt_bool_t rdy_abort = RT_FALSE;
            _result_line[_result_line_len] = '\0';
            if (!_result_line_overflow && rt_strcmp(_result_line, "ENTER DEEPSLEEP") == 0)
            {
                _modem_sleeping = RT_TRUE;
                _pc_command_active = RT_FALSE;
                LOG_W("MS150 entered DeepSleep; MCU PA15 reads %s",
                      rt_pin_read(NTN_WAKEUP_PIN) ? "HIGH" : "LOW");
            }
            else if (!_result_line_overflow &&
                     (rt_strcmp(_result_line, "EXIT DEEPSLEEP") == 0 || rt_strcmp(_result_line, "RDY") == 0))
            {
                _modem_sleeping = RT_FALSE;
                _pc_command_active = RT_FALSE;
                rt_sem_release(&_sem_awake);
            }
            success = (!_result_line_overflow &&
                       rt_strcmp(_result_line, "OK") == 0);
            failure = ((!_result_line_overflow && rt_strcmp(_result_line, "ERROR") == 0) ||
                       rt_strncmp(_result_line, "+CME ERROR:", 11U) == 0 ||
                       rt_strncmp(_result_line, "+CMS ERROR:", 11U) == 0);
            if (!_result_line_overflow && rt_strcmp(_result_line, "RDY") == 0)
            {
                _ntn_boot_count++;
                ntn_handle_rdy_generation_lockfree(&rdy_expected, &rdy_new_gen);
                rdy_seen = RT_TRUE;
                if (!_cmd_waiting)
                {
                    _cmd_recovery_required = RT_FALSE;
                }
                else if (_cmd_expect_reboot)
                {
                    success = RT_TRUE;
                }
                else
                {
                    /* Unexpected modem reboot during an ordinary AT command aborts wait immediately. */
                    _cmd_status = -RT_EIO;
                    _cmd_final_received = RT_TRUE;
                    _cmd_waiting = RT_FALSE;
                    _cmd_expect_reboot = RT_FALSE;
                    _cmd_recovery_required = RT_FALSE;
                    _pc_command_active = RT_FALSE;
                    rdy_abort = RT_TRUE;
                    rt_sem_release(&_sem_resp);
                }
            }
            if (!_result_line_overflow && rt_strcmp(_result_line, "REBOOTING") == 0)
            {
                _pc_command_active = RT_FALSE;
                if (_cmd_expect_reboot) success = RT_TRUE;
            }
            if (!rdy_abort && (success || failure))
            {
                _pc_command_active = RT_FALSE;
                /* A late final result is drained, never assigned to a new command. */
                _cmd_recovery_required = RT_FALSE;
                if (_cmd_waiting)
                {
                    _cmd_status = failure ? -RT_ERROR :
                                  (_cmd_resp_truncated ? -RT_EFULL : RT_EOK);
                    _cmd_final_received = RT_TRUE;
                    _cmd_waiting = RT_FALSE;
                    _cmd_expect_reboot = RT_FALSE;
                    rt_sem_release(&_sem_resp);
                }
            }
            _result_line_len = 0U;
            _result_line_overflow = RT_FALSE;
        }
        else if (_result_line_len < sizeof(_result_line) - 1U)
        {
            _result_line[_result_line_len++] = ch;
        }
        else
        {
            _result_line_overflow = RT_TRUE;
        }
    }
    rt_mutex_release(&_mutex_resp);

    if (rdy_seen)
    {
        service_on_modem_rdy(rdy_expected, rdy_new_gen);
    }
}

static void ntn_rx_line_feed(rt_uint8_t ch)
{
    if (ch == '\r' || ch == '\n')
    {
        if (_rx_line_len > 0U)
        {
            _rx_line[_rx_line_len] = '\0';
            ntn_publish_receive_line(_rx_line, _rx_line_len);
            _rx_line_len = 0U;
        }
        return;
    }
    if (_rx_line_len < sizeof(_rx_line) - 1U)
    {
        _rx_line[_rx_line_len++] = ch;
    }
    else
    {
        _rx_line_len = 0U;
        _downlink_parse_errors++;
    }
}

static rt_size_t ntn_uart_write(const void *data, rt_size_t len)
{
    rt_size_t sent = 0U;
    if (!_inited || _ntn_dev == RT_NULL || data == RT_NULL || len == 0U)
    {
        return 0U;
    }
    if (rt_mutex_take(&_mutex_tx, RT_WAITING_FOREVER) == RT_EOK)
    {
        rt_tick_t start = rt_tick_get();
        while (sent < len)
        {
            rt_size_t n = rt_device_write(_ntn_dev, 0,
                                           (const rt_uint8_t *)data + sent,
                                           len - sent);
            sent += n;
            if (n == 0U)
            {
                if ((rt_tick_get() - start) >= rt_tick_from_millisecond(5000U)) break;
                rt_thread_mdelay(1U);
            }
        }
        _stats.tx_bytes += sent;
        rt_mutex_release(&_mutex_tx);
    }
    return sent;
}

static void at_line_reset_locked(void)
{
    _at_line_len = 0U;
    _at_discarding = RT_FALSE;
    _at_line_start_tick = 0U;
}

void ntn_at_line_discard_partial(void)
{
    if (!_inited)
    {
        return;
    }
    rt_mutex_take(&_mutex_at_line, RT_WAITING_FOREVER);
    at_line_reset_locked();
    _at_skip_next_lf = RT_FALSE;
    rt_mutex_release(&_mutex_at_line);
}

static void local_action_apply(const mcu_cmd_action_t *action)
{
    char final_response[96];

    if (action->type != MCU_CMD_ACTION_APPLY_RS232_BAUD)
    {
        return;
    }
    /* The pending response is written at the old rate before this delay. */
    rt_thread_mdelay(500U);
    mcu_local_cmd_complete_baud(action->value, RT_TRUE, final_response, sizeof(final_response));
    pc_rs232_send_str(final_response);
}

static void ntn_prepare_pc_uart(void)
{
    /* PC is the AT client: wake before its first TX, never replay its command. */
    hw_ntn_wakeup_set(RT_FALSE);
    if (_modem_sleeping)
    {
        while (rt_sem_trytake(&_sem_awake) == RT_EOK);
        /* Establish a falling edge even when the cached output was already LOW. */
        hw_ntn_wakeup_pulse(20U, RT_FALSE);
        if (_modem_sleeping &&
            rt_sem_take(&_sem_awake, rt_tick_from_millisecond(3000U)) != RT_EOK)
        {
            LOG_W("No wake-ready URC within 3 s; forwarding PC command once");
        }
        /* EXIT DEEPSLEEP precedes the AT receiver becoming ready on this
         * MS150 firmware. Settle once before TX; never replay the user AT. */
        rt_thread_mdelay(200U);
    }
}

static void at_line_dispatch(const rt_uint8_t *line, rt_size_t line_len)
{
    mcu_cmd_action_t action;

    if (line_len == 0U)
    {
        return;
    }
    if (mcu_local_cmd_execute(line, line_len, _local_response,
                              sizeof(_local_response), &action))
    {
        if (action.type == MCU_CMD_ACTION_BAUD_PROBE_ENTER ||
            action.type == MCU_CMD_ACTION_BAUD_PROBE_RESTORE)
        {
            mcu_local_cmd_apply_baud_probe(&action, _local_response,
                                           sizeof(_local_response));
            return;
        }
        if (action.type == MCU_CMD_ACTION_NTN_UPGRADE)
            ntn_upgrade_pc_enter();
        pc_rs232_send_str(_local_response);
        mcu_local_cmd_apply_reboot(&action);
        local_action_apply(&action);
        return;
    }

    if (!mcu_local_cmd_baud_probe_is_idle())
    {
        pc_rs232_send_str("\r\n+MCUERROR:6\r\nERROR\r\n");
        return;
    }

    /* Serialize mode-0 PC commands with the Bluetooth debug lock and service. */
    if (rt_mutex_take(&_mutex_cmd, 0) != RT_EOK)
    {
        pc_rs232_send_str("\r\n+MCUERROR:6\r\nERROR\r\n");
        return;
    }
    if (!hw_power_ntn_get())
    {
        rt_mutex_release(&_mutex_cmd);
        pc_rs232_send_str("\r\n+MCUERROR:5\r\nERROR\r\n");
        return;
    }
    if (_upgrade_uart || ntn_upgrade_recovery_pending() || ntn_debug_lock_is_held())
    {
        rt_mutex_release(&_mutex_cmd);
        pc_rs232_send_str("\r\n+MCUERROR:6\r\nERROR\r\n");
        return;
    }
    /* An outstanding PC command reserves against other clients, not against
     * the same PC sending its own next command or manually retrying. */
    ntn_prepare_pc_uart();
    _pc_command_active = RT_TRUE;
    _pc_command_deadline = rt_tick_get() + rt_tick_from_millisecond(60000U);
    if (ntn_uart_write(line, line_len) == line_len && ntn_uart_write("\r", 1U) == 1U)
        _stats.at_cmds_sent++;
    else
        _pc_command_active = RT_FALSE;
    rt_mutex_release(&_mutex_cmd);
}

static void at_line_timeout_entry(void *parameter)
{
    RT_UNUSED(parameter);
    /* Hard timer context: defer mutexes and RS232 writes to the RX thread. */
    _at_timeout_pending = RT_TRUE;
    rt_sem_release(&_sem_rx);
}

static void at_line_timeout_process(void)
{
    rt_bool_t timed_out = RT_FALSE;

    if (!_at_timeout_pending) return;
    _at_timeout_pending = RT_FALSE;
    if (rt_mutex_take(&_mutex_at_line, RT_WAITING_FOREVER) == RT_EOK)
    {
        if ((_at_line_len > 0U || _at_discarding) &&
            (rt_tick_get() - _at_last_byte_tick) >= rt_tick_from_millisecond(NTN_AT_INTERBYTE_MS))
        {
            at_line_reset_locked();
            timed_out = RT_TRUE;
        }
        rt_mutex_release(&_mutex_at_line);
    }
    if (timed_out)
    {
        LOG_W("Mode-0 AT line timed out and was discarded");
        pc_rs232_send_str("\r\n+MCUERROR:12\r\nERROR\r\n");
    }
}

void ntn_bridge_process_pc_data(const rt_uint8_t *data, rt_size_t len)
{
    if (!_bridge_active || !_ntn_dev || !data || len == 0U ||
        param_get_work_mode() != PARAM_MODE_AT_PASSTHROUGH)
    {
        return;
    }

    if (ntn_debug_lock_is_held())
    {
        pc_rs232_send_str("\r\n+MCUERROR:6\r\nERROR\r\n");
        return;
    }

    _stats.bridge_pc_rx += len;

    for (rt_size_t i = 0U; i < len; i++)
    {
        rt_uint8_t ch = data[i];
        rt_bool_t complete = RT_FALSE;
        rt_bool_t overflow = RT_FALSE;
        rt_bool_t whole_timeout = RT_FALSE;
        rt_size_t complete_len = 0U;
        rt_tick_t now = rt_tick_get();

        rt_mutex_take(&_mutex_at_line, RT_WAITING_FOREVER);
        _at_last_byte_tick = now;

        if (_at_skip_next_lf)
        {
            _at_skip_next_lf = RT_FALSE;
            if (ch == '\n')
            {
                rt_mutex_release(&_mutex_at_line);
                continue;
            }
        }

        if (_at_discarding)
        {
            if (ch == '\r')
            {
                at_line_reset_locked();
                _at_skip_next_lf = RT_TRUE;
            }
            rt_mutex_release(&_mutex_at_line);
            continue;
        }

        if (_at_line_len > 0U &&
            (now - _at_line_start_tick) > rt_tick_from_millisecond(NTN_AT_WHOLE_LINE_MS))
        {
            at_line_reset_locked();
            whole_timeout = RT_TRUE;
        }

        if (!whole_timeout && ch == '\r')
        {
            complete_len = _at_line_len;
            complete = (complete_len > 0U) ? RT_TRUE : RT_FALSE;
            _at_line_len = 0U;
            _at_line_start_tick = 0U;
            _at_skip_next_lf = RT_TRUE;
        }
        else if (!whole_timeout)
        {
            if (_at_line_len == 0U)
            {
                _at_line_start_tick = now;
            }
            if (_at_line_len < (sizeof(_at_line_buf) - 1U))
            {
                _at_line_buf[_at_line_len++] = ch;
            }
            else
            {
                _at_discarding = RT_TRUE;
                _at_line_len = 0U;
                overflow = RT_TRUE;
            }
        }
        rt_mutex_release(&_mutex_at_line);

        if (_at_timeout_timer != RT_NULL)
        {
            rt_timer_stop(_at_timeout_timer);
            if (!complete && !whole_timeout)
            {
                rt_timer_start(_at_timeout_timer);
            }
        }
        if (whole_timeout)
        {
            pc_rs232_send_str("\r\n+MCUERROR:12\r\nERROR\r\n");
        }
        else if (overflow)
        {
            pc_rs232_send_str("\r\n+MCUERROR:21\r\nERROR\r\n");
        }
        else if (complete)
        {
            at_line_dispatch(_at_line_buf, complete_len);
        }
    }
}

static rt_err_t ntn_uart_rx_ind(rt_device_t dev, rt_size_t size)
{
    RT_UNUSED(dev);
    if (_upgrade_uart)
    {
        rt_size_t want = _upgrade_wait_len;
        if (want != 0U && size >= want)
        {
            _upgrade_wait_len = 0U;
            rt_sem_release(&_upgrade_rx);
        }
        return RT_EOK;
    }
    rt_sem_release(&_sem_rx);
    return RT_EOK;
}

static rt_bool_t ntn_upgrade_route_rx(const rt_uint8_t *data, rt_size_t length)
{
    rt_base_t level;

    if (!_upgrade_uart)
        return RT_FALSE;
    level = rt_hw_interrupt_disable();
    if (rt_ringbuffer_put(&_upgrade_ring, data, length) != length)
        _upgrade_rx_overrun = RT_TRUE;
    rt_hw_interrupt_enable(level);
    rt_sem_release(&_upgrade_rx);
    return RT_TRUE;
}

static void ntn_rx_thread_entry(void *parameter)
{
    rt_uint8_t rx_buf[256];
    RT_UNUSED(parameter);

    LOG_I("NTN MS150 receiver thread running...");

    while (1)
    {
        rt_size_t read_bytes;
        while (!_upgrade_uart && (read_bytes = rt_device_read(_ntn_dev, 0, rx_buf, sizeof(rx_buf))) > 0)
        {
            rt_bool_t command_waiting = _cmd_waiting;
            rt_bool_t identity_receiving = _identity_query_active;
            _stats.rx_bytes += read_bytes;
            if (ntn_upgrade_route_rx(rx_buf, read_bytes))
                continue;
            ntn_command_receive(rx_buf, read_bytes);

            for (rt_size_t i = 0U; i < read_bytes; i++)
            {
                ntn_rx_line_feed(rx_buf[i]);
            }

            if (_raw_rx_handler != RT_NULL && !identity_receiving)
            {
                _raw_rx_handler(rx_buf, read_bytes, command_waiting);
            }

            /* 1. If bridge mode is active, forward bytes to PC RS232 port */
            if (!identity_receiving && _bridge_active && param_get_work_mode() == PARAM_MODE_AT_PASSTHROUGH &&
                !ntn_upgrade_pc_active() && !ntn_debug_lock_is_held() &&
                mcu_local_cmd_baud_probe_is_idle())
            {
                pc_rs232_send(rx_buf, read_bytes);
                _stats.bridge_ntn_to_pc += read_bytes;
            }

        }

        at_line_timeout_process();
        rt_sem_take(&_sem_rx, rt_tick_from_millisecond(5000));
        task_wdt_heartbeat_by_name("ntn");
    }
}

static void service_on_modem_rdy(rt_bool_t expected, rt_uint32_t new_boot_gen)
{
    rt_mutex_take(&_service_lock, RT_WAITING_FOREVER);
    _service_status.send_ready = RT_FALSE;
    _service_status.reg_status = NTN_REG_UNKNOWN;
    _service_status.boot_gen = new_boot_gen;
    if (!expected || _service_status.leo_state == NTN_LEO_READY)
    {
        _service_status.leo_state = NTN_LEO_UNCHECKED;
        if (!expected) _service_status.leo_error = -RT_EIO;
    }
    if (_service_status.state == NTN_SERVICE_READY)
    {
        _service_status.state = NTN_SERVICE_BACKOFF;
        _service_status.last_error = -RT_EIO;
    }
    rt_mutex_release(&_service_lock);
}

static void service_set_leo_status(ntn_leo_state_t leo_state, rt_err_t leo_error)
{
    rt_mutex_take(&_service_lock, RT_WAITING_FOREVER);
    _service_status.leo_state = leo_state;
    _service_status.leo_error = leo_error;
    _service_status.boot_gen = _ntn_boot_gen;
    rt_mutex_release(&_service_lock);
}

static void service_set_state(ntn_service_state_t state, rt_err_t error)
{
    rt_base_t level;
    if (state != NTN_SERVICE_READY)
    {
        level = rt_hw_interrupt_disable();
        _service_ready_boot_gen = 0U;
        _service_send_ready_flag = RT_FALSE;
        rt_hw_interrupt_enable(level);
    }
    rt_mutex_take(&_service_lock, RT_WAITING_FOREVER);
    _service_status.state = state;
    _service_status.last_error = error;
    if (state == NTN_SERVICE_WAIT_GNSS) _service_status.reg_status = NTN_REG_UNKNOWN;
    _service_status.send_ready = (state == NTN_SERVICE_READY) ? RT_TRUE : RT_FALSE;
    _service_status.boot_gen = _ntn_boot_gen;
    rt_mutex_release(&_service_lock);
}

static ntn_reg_status_t service_parse_cereg(const char *response)
{
    const char *p = rt_strstr(response, "+CEREG:");
    long first;
    long second = -1;
    char *end;

    if (p == RT_NULL)
    {
        return NTN_REG_UNKNOWN;
    }
    p += 7;
    while (*p == ' ')
    {
        p++;
    }
    first = strtol(p, &end, 10);
    if (*end == ',')
    {
        second = strtol(end + 1, &end, 10);
    }
    if (second >= 0 && second <= 5)
    {
        return (ntn_reg_status_t)second;
    }
    if (first >= 0 && first <= 5)
    {
        return (ntn_reg_status_t)first;
    }
    return NTN_REG_UNKNOWN;
}

static rt_bool_t service_host_is_domain(const char *host)
{
    while (*host != '\0')
    {
        if ((*host >= 'A' && *host <= 'Z') || (*host >= 'a' && *host <= 'z'))
        {
            return RT_TRUE;
        }
        host++;
    }
    return RT_FALSE;
}

static rt_uint32_t service_hash_bytes(rt_uint32_t hash, const void *data, rt_size_t len)
{
    const rt_uint8_t *p = (const rt_uint8_t *)data;
    rt_size_t i;
    for (i = 0U; i < len; i++) hash = (hash ^ p[i]) * 16777619UL;
    return hash;
}

static rt_uint32_t service_config_key(const param_config_t *cfg)
{
    rt_uint32_t hash = 2166136261UL;
    hash = service_hash_bytes(hash, cfg->host, rt_strlen(cfg->host));
    hash = service_hash_bytes(hash, &cfg->remote_port, sizeof(cfg->remote_port));
    hash = service_hash_bytes(hash, &cfg->local_port, sizeof(cfg->local_port));
    hash = service_hash_bytes(hash, &cfg->rx_mode, sizeof(cfg->rx_mode));
    hash = service_hash_bytes(hash, &cfg->dns_mode, sizeof(cfg->dns_mode));
    hash = service_hash_bytes(hash, cfg->dns_primary, rt_strlen(cfg->dns_primary));
    hash = service_hash_bytes(hash, cfg->dns_secondary, rt_strlen(cfg->dns_secondary));
    return hash;
}

static rt_err_t ntn_exec_cmd_gen2(const char *cmd, char *resp_buf, rt_size_t buf_sz,
                                  rt_uint32_t timeout_ms, rt_bool_t check_pwr_gen,
                                  rt_uint32_t expected_pwr_gen, rt_bool_t check_boot_gen,
                                  rt_uint32_t expected_boot_gen);

static rt_err_t service_exec(const char *command, char *response,
                             rt_size_t response_size, rt_uint32_t timeout_ms)
{
    rt_err_t result = -RT_EBUSY;
    rt_uint8_t attempt;
    rt_uint8_t attempts = (rt_strstr(command, "?") != RT_NULL ||
                           rt_strncmp(command, "AT+MKRECEIVE=", 13U) == 0) ? 3U : 1U;
    for (attempt = 0U; attempt < attempts; attempt++)
    {
        if (!hw_power_ntn_get() || _service_active_gen != _ntn_power_gen ||
            _service_active_boot_gen != _ntn_boot_gen)
        {
            return -RT_EBUSY;
        }
        result = ntn_exec_cmd_gen2(command, response, response_size, timeout_ms,
                                   RT_TRUE, _service_active_gen,
                                   RT_TRUE, _service_active_boot_gen);
        if (result != -RT_ETIMEOUT) break;
    }
    if (result != RT_EOK)
    {
        LOG_W("NTN service command failed: %s (%d)", command, result);
    }
    return result;
}

static const struct
{
    const char *query;
    const char *prefix;
    const char *expected;
    const char *setting;
} _ntn_profile_settings[] =
{
    {"AT+CGDCONT?", "+CGDCONT:0,", "\"IP\",\"\"", "AT+CGDCONT=0,\"IP\",\"\""},
    {"AT+MKBAND?", "+MKBAND:", "249", "AT+MKBAND=249"},
    {"AT+MKEARFCN?", "+MKEARFCN:", "1,1,196702", "AT+MKEARFCN=1,1,196702"}
};

/* Extract a complete result line while accepting spaces around AT fields. */
static rt_bool_t service_read_fields(const char *response, const char *prefix,
                                     char *fields, rt_size_t size)
{
    while (*response != '\0')
    {
        char line[96];
        rt_size_t len = 0U;
        rt_bool_t quoted = RT_FALSE;
        rt_size_t prefix_len = rt_strlen(prefix);

        while (*response != '\0' && *response != '\r' && *response != '\n')
        {
            char ch = *response++;
            if (ch == '"') quoted = !quoted;
            if ((ch != ' ' && ch != '\t') || quoted)
            {
                if (len < sizeof(line) - 1U) line[len] = ch;
                len++;
            }
        }
        while (*response == '\r' || *response == '\n') response++;
        if (len < prefix_len || rt_memcmp(line, prefix, prefix_len) != 0) continue;
        if (len >= sizeof(line) || len - prefix_len >= size) return RT_FALSE;
        rt_memcpy(fields, line + prefix_len, len - prefix_len);
        fields[len - prefix_len] = '\0';
        return RT_TRUE;
    }
    return RT_FALSE;
}

static rt_err_t service_read_profile(ntn_profile_t *profile, char *response, rt_size_t size)
{
    char fields[64];
    char extra;
    int type;
    rt_size_t i;
    rt_err_t result = service_exec("AT+LOCATION?", response, size, 5000U);
    if (result != RT_EOK) return result;
    if (!service_read_fields(response, "+LOCATION:", fields, sizeof(fields)) ||
        sscanf(fields, "%d,%ld,%ld,%ld%c", &type, &profile->location.latitude_mdeg,
               &profile->location.longitude_mdeg, &profile->location.altitude_mm, &extra) != 4 ||
        (type != 0 && type != 1))
    {
        LOG_W("Invalid MS150 LOCATION readback");
        return -RT_ERROR;
    }
    profile->valid = type == 0 &&
                     profile->location.latitude_mdeg >= -90000L &&
                     profile->location.latitude_mdeg <= 90000L &&
                     profile->location.longitude_mdeg >= -180000L &&
                     profile->location.longitude_mdeg <= 180000L &&
                     profile->location.altitude_mm >= -1000000L &&
                     profile->location.altitude_mm <= 6386985L;

    profile->mismatched = 0U;
    for (i = 0U; i < sizeof(_ntn_profile_settings) / sizeof(_ntn_profile_settings[0]); i++)
    {
        rt_bool_t found;
        result = service_exec(_ntn_profile_settings[i].query, response, size, 5000U);
        if (result != RT_EOK) return result;
        found = service_read_fields(response, _ntn_profile_settings[i].prefix, fields, sizeof(fields));
        if (!found && i != 0U)
        {
            LOG_W("Missing MS150 readback for %s", _ntn_profile_settings[i].query);
            return -RT_ERROR;
        }
        if (found && rt_strcmp(fields, _ntn_profile_settings[i].expected) == 0) continue;
        /* MS150 can omit the empty APN field in the CID 0 readback. */
        if (found && i == 0U && rt_strcmp(fields, "\"IP\"") == 0) continue;
        profile->mismatched |= 1U << i;
    }
    return RT_EOK;
}

static rt_bool_t service_get_gnss(gnss_data_t *fix)
{
    return gnss_get_data(fix) && fix->last_update_tick != 0U &&
           (rt_tick_get() - fix->last_update_tick) <= rt_tick_from_millisecond(NTN_LOCATION_MAX_AGE_MS) &&
           fix->altitude_valid &&
           fix->latitude_e7 >= -900000000 && fix->latitude_e7 <= 900000000 &&
           fix->longitude_e7 >= -1800000000 && fix->longitude_e7 <= 1800000000 &&
           fix->altitude_mm >= -1000000 && fix->altitude_mm <= 6386985;
}

static rt_bool_t service_location_moved(const ntn_location_t *reference, const gnss_data_t *fix)
{
    /* Compare unrounded GNSS to the stored point using the haversine threshold. */
    const double radians = 0.017453292519943295;
    const double radius = 6371000.0;
    double lat = fix->latitude_e7 / 10000000.0 * radians;
    double ref_lat = reference->latitude_mdeg / 1000.0 * radians;
    double lon_delta = (fix->longitude_e7 / 10000000.0 - reference->longitude_mdeg / 1000.0) * radians;
    double lat_half = sin((lat - ref_lat) / 2.0);
    double lon_half = sin(lon_delta / 2.0);
    double limit = sin(NTN_LOCATION_HORIZONTAL_M / (2.0 * radius));

    if (fix->last_update_tick != _ntn_location_sample_tick)
    {
        _ntn_location_sample_tick = fix->last_update_tick;
        if (lat_half * lat_half + cos(lat) * cos(ref_lat) * lon_half * lon_half >= limit * limit)
        {
            if (_ntn_horizontal_count < NTN_LOCATION_CONFIRMATIONS) _ntn_horizontal_count++;
        }
        else _ntn_horizontal_count = 0U;

        if (labs(fix->altitude_mm - reference->altitude_mm) >= NTN_LOCATION_VERTICAL_MM)
        {
            if (_ntn_vertical_count < NTN_LOCATION_CONFIRMATIONS) _ntn_vertical_count++;
        }
        else _ntn_vertical_count = 0U;
    }
    return _ntn_horizontal_count >= NTN_LOCATION_CONFIRMATIONS ||
           _ntn_vertical_count >= NTN_LOCATION_CONFIRMATIONS;
}

static rt_bool_t service_same_location(const ntn_location_t *a, const ntn_location_t *b)
{
    return a->latitude_mdeg == b->latitude_mdeg && a->longitude_mdeg == b->longitude_mdeg &&
           a->altitude_mm == b->altitude_mm;
}

static rt_err_t service_write_location(const gnss_data_t *fix, ntn_location_t *location)
{
    char command[64];
    char response[128];

    location->latitude_mdeg = (fix->latitude_e7 + (fix->latitude_e7 >= 0 ? 5000 : -5000)) / 10000;
    location->longitude_mdeg = (fix->longitude_e7 + (fix->longitude_e7 >= 0 ? 5000 : -5000)) / 10000;
    location->altitude_mm = fix->altitude_mm;
    rt_snprintf(command, sizeof(command), "AT+LOCATION=0,%d,%d,%d",
                (int)location->latitude_mdeg, (int)location->longitude_mdeg, (int)location->altitude_mm);
    return ntn_exec_cmd_gen2(command, response, sizeof(response), 5000U,
                             RT_TRUE, _service_active_gen,
                             RT_TRUE, _service_active_boot_gen);
}

static rt_err_t service_ensure_leo_mode1(char *response, rt_size_t size)
{
    rt_uint32_t gen_before;
    rt_uint32_t pwr_before;
    rt_base_t level;
    rt_err_t result;
    rt_bool_t confirmed;

    ntn_snapshot_gens(&gen_before, &pwr_before);
    level = rt_hw_interrupt_disable();
    confirmed = (_service_leo_confirmed_gen == gen_before &&
                 gen_before == _service_active_boot_gen &&
                 pwr_before == _service_active_gen) ? RT_TRUE : RT_FALSE;
    rt_hw_interrupt_enable(level);
    if (confirmed)
    {
        service_set_leo_status(NTN_LEO_READY, RT_EOK);
        return RT_EOK;
    }

    service_set_state(NTN_SERVICE_PROBING, RT_EOK);
    service_set_leo_status(NTN_LEO_VERIFYING, RT_EOK);

    result = service_exec("AT", response, size, 5000U);
    if (result != RT_EOK)
    {
        service_set_leo_status(NTN_LEO_FAILED, result);
        return result;
    }
    ntn_clear_expected_rdy_if(NTN_RDY_POWER_ON);

    result = service_exec("ATE0", response, size, 5000U);
    if (result == RT_EOK) result = service_exec("AT+CMEE=1", response, size, 5000U);
    if (result != RT_EOK)
    {
        service_set_leo_status(NTN_LEO_FAILED, result);
        return result;
    }

    ntn_snapshot_gens(&gen_before, &pwr_before);
    if (pwr_before != _service_active_gen || gen_before != _service_active_boot_gen ||
        !hw_power_ntn_get())
    {
        service_set_leo_status(NTN_LEO_FAILED, -RT_EBUSY);
        return -RT_EBUSY;
    }

    result = ntn_exec_cmd_gen2("AT+MKNVRW=426,1", response, size, 5000U,
                               RT_TRUE, pwr_before, RT_TRUE, gen_before);
    confirmed = RT_FALSE;
    if (result == RT_EOK && hw_power_ntn_get())
    {
        level = rt_hw_interrupt_disable();
        if (_ntn_boot_gen == gen_before && _ntn_power_gen == pwr_before)
        {
            _service_leo_confirmed_gen = gen_before;
            confirmed = RT_TRUE;
        }
        rt_hw_interrupt_enable(level);
    }
    if (!confirmed)
    {
        if (result == RT_EOK) result = -RT_EIO;
        service_set_leo_status(NTN_LEO_FAILED, result);
        return result;
    }
    service_set_leo_status(NTN_LEO_READY, RT_EOK);
    return RT_EOK;
}

static rt_err_t service_reboot_profile(char *response, rt_size_t size)
{
    rt_uint32_t boot_before;
    rt_uint32_t pwr_before;
    rt_err_t result;
    unsigned int attempt;

    ntn_snapshot_gens(&boot_before, &pwr_before);
    ntn_arm_expected_rdy(NTN_RDY_PROFILE_MKRB, 10000U);
    result = service_exec("AT+MKRB", response, size, 10000U);
    if (result != RT_EOK && result != -RT_ETIMEOUT)
    {
        ntn_clear_expected_rdy_if(NTN_RDY_PROFILE_MKRB);
        return result;
    }

    /* A lost acknowledgement must not cause another reboot before checking RDY. */
    _ntn_profile_state = NTN_PROFILE_VERIFY;
    for (attempt = 0U; attempt < 20U && _ntn_boot_gen == boot_before &&
         _ntn_power_gen == pwr_before; attempt++)
    {
        rt_thread_mdelay(250U);
    }
    if (_ntn_power_gen != pwr_before || !hw_power_ntn_get())
    {
        ntn_clear_expected_rdy_if(NTN_RDY_PROFILE_MKRB);
        return -RT_EBUSY;
    }
    if (_ntn_boot_gen == boot_before)
    {
        /* Missed RDY after MKRB: invalidate previous boot-gen LEO confirmation so Mode 1 is re-applied. */
        rt_base_t level = rt_hw_interrupt_disable();
        _service_leo_confirmed_gen = 0U;
        _service_ready_boot_gen = 0U;
        _service_ready_pwr_gen = 0U;
        _service_ready_cfg_key = 0U;
        _service_send_ready_flag = RT_FALSE;
        rt_hw_interrupt_enable(level);
        service_set_leo_status(NTN_LEO_UNCHECKED, -RT_ETIMEOUT);
    }
    _service_active_boot_gen = _ntn_boot_gen;
    result = service_exec("AT", response, size, 5000U);
    ntn_clear_expected_rdy_if(NTN_RDY_PROFILE_MKRB);
    return result;
}

static rt_err_t service_prepare_profile(char *response, rt_size_t size)
{
    ntn_profile_t profile;
    gnss_data_t fix;
    rt_size_t i;
    rt_bool_t write_location;
    rt_err_t result = service_read_profile(&profile, response, size);
    if (result != RT_EOK) return result;

    if (_ntn_profile_state == NTN_PROFILE_VERIFY)
    {
        if (profile.mismatched != 0U || !profile.valid ||
            (_ntn_verify_location && !service_same_location(&profile.location, &_ntn_written_location)))
        {
            LOG_W("MS150 configuration verification failed (PDP/band/frequency mask=0x%x)", profile.mismatched);
            return -RT_ERROR;
        }
        _ntn_profile_state = NTN_PROFILE_CLEAN;
        _ntn_verify_location = RT_FALSE;
    }

    service_set_state(NTN_SERVICE_WAIT_GNSS, RT_EOK);
    if (!service_get_gnss(&fix))
    {
        _ntn_horizontal_count = 0U;
        _ntn_vertical_count = 0U;
        return -RT_EEMPTY;
    }
    if (!service_same_location(&profile.location, &_ntn_applied_location))
    {
        _ntn_applied_location = profile.location;
        _ntn_horizontal_count = 0U;
        _ntn_vertical_count = 0U;
        _ntn_location_sample_tick = 0U;
    }
    write_location = !profile.valid || service_location_moved(&profile.location, &fix);
    if (!write_location && (_ntn_horizontal_count != 0U || _ntn_vertical_count != 0U))
        return -RT_EEMPTY;

    if (write_location)
    {
        ntn_location_t requested;
        _ntn_profile_state = NTN_PROFILE_DIRTY;
        result = service_write_location(&fix, &requested);
        if (result != RT_EOK) return result;
        _ntn_written_location = requested;
        _ntn_verify_location = RT_TRUE;
    }
    for (i = 0U; i < sizeof(_ntn_profile_settings) / sizeof(_ntn_profile_settings[0]); i++)
    {
        if ((profile.mismatched & (1U << i)) == 0U) continue;
        _ntn_profile_state = NTN_PROFILE_DIRTY;
        result = service_exec(_ntn_profile_settings[i].setting, response, size, 5000U);
        if (result != RT_EOK) return result;
    }

    if (_ntn_profile_state == NTN_PROFILE_DIRTY)
    {
        if (!_ntn_verify_location) _ntn_written_location = profile.location;
        _ntn_verify_location = RT_TRUE;
        result = service_reboot_profile(response, size);
        /* Re-enter through the probe and verify before the first CEREG query. */
        return result == RT_EOK ? -RT_EEMPTY : result;
    }
    return RT_EOK;
}

static rt_err_t service_prepare_socket(void)
{
    param_config_t cfg;
    char command[420];
    char response[NTN_RESP_BUF_MAX_SZ];
    ntn_reg_status_t reg;
    rt_err_t result;

    param_get_snapshot(&cfg);
    if (cfg.work_mode != PARAM_MODE_RAW_UPLINK || cfg.transfer_mode != PARAM_TRANSFER_RAW)
    {
        return -RT_EINVAL;
    }
    if (cfg.host[0] == '\0' || cfg.remote_port == 0U)
    {
        return -RT_ENOSYS;
    }

    service_set_state(NTN_SERVICE_PROBING, RT_EOK);
    result = service_exec("AT", response, sizeof(response), 5000U);
    if (result != RT_EOK) return result;
    result = service_exec("ATE0", response, sizeof(response), 5000U);
    if (result != RT_EOK) return result;
    result = service_exec("AT+CMEE=1", response, sizeof(response), 5000U);
    if (result != RT_EOK) return result;
    result = service_exec("AT+CPIN?", response, sizeof(response), 5000U);
    if (result != RT_EOK || rt_strstr(response, "READY") == RT_NULL)
    {
        return (result == RT_EOK) ? -RT_ERROR : result;
    }

    result = service_prepare_profile(response, sizeof(response));
    if (result != RT_EOK) return result;

    /* Hard gate: verify Mode 1 LEO is confirmed on the active modem boot gen before CEREG. */
    result = service_ensure_leo_mode1(response, sizeof(response));
    if (result != RT_EOK) return result;

    service_set_state(NTN_SERVICE_REGISTERING, RT_EOK);
    result = service_exec("AT+CEREG=1", response, sizeof(response), 5000U);
    if (result != RT_EOK) return result;
    result = service_exec("AT+CEREG?", response, sizeof(response), 5000U);
    if (result != RT_EOK) return result;
    reg = service_parse_cereg(response);
    rt_mutex_take(&_service_lock, RT_WAITING_FOREVER);
    _service_status.reg_status = reg;
    rt_mutex_release(&_service_lock);
    if (reg != NTN_REG_HOME && reg != NTN_REG_ROAMING)
    {
        return reg == NTN_REG_SEARCHING ? -RT_EEMPTY : -RT_EBUSY;
    }

    result = service_exec("AT+CGATT=1", response, sizeof(response), 180000U);
    if (result != RT_EOK) return result;
    result = service_exec("AT+CGACT=1,0", response, sizeof(response), 180000U);
    if (result != RT_EOK) return result;

    result = service_exec("AT+MKDATTYPE=1", response, sizeof(response), 5000U);
    if (result != RT_EOK) return result;
    result = service_exec("AT+MKDATTYPE?", response, sizeof(response), 5000U);
    if (result != RT_EOK || rt_strstr(response, "+MKDATTYPE:1") == RT_NULL)
    {
        return (result == RT_EOK) ? -RT_ERROR : result;
    }

    if (service_host_is_domain(cfg.host))
    {
        if (cfg.dns_mode == 0U)
        {
            rt_snprintf(command, sizeof(command), "AT+MKDNS=0");
        }
        else if (cfg.dns_mode == 2U)
        {
            if (cfg.dns_primary[0] == '\0') return -RT_EINVAL;
            if (cfg.dns_secondary[0] != '\0')
                rt_snprintf(command, sizeof(command), "AT+MKDNS=2,%s,%s", cfg.dns_primary, cfg.dns_secondary);
            else
                rt_snprintf(command, sizeof(command), "AT+MKDNS=2,%s", cfg.dns_primary);
        }
        else if (cfg.dns_primary[0] == '\0')
        {
            rt_snprintf(command, sizeof(command), "AT+MKDNS=1");
        }
        else if (cfg.dns_secondary[0] != '\0')
        {
            rt_snprintf(command, sizeof(command), "AT+MKDNS=1,%s,%s", cfg.dns_primary, cfg.dns_secondary);
        }
        else
        {
            rt_snprintf(command, sizeof(command), "AT+MKDNS=1,%s", cfg.dns_primary);
        }
        result = service_exec(command, response, sizeof(response), 5000U);
        if (result != RT_EOK) return result;
    }

    service_set_state(NTN_SERVICE_OPENING, RT_EOK);
    (void)ntn_exec_cmd_gen2("AT+MKCLOSE=1", response, sizeof(response), 5000U,
                            RT_TRUE, _service_active_gen,
                            RT_TRUE, _service_active_boot_gen);
    rt_snprintf(command, sizeof(command), "AT+MKOPEN=1,2,%s,%u,%u,%u",
                cfg.host, cfg.remote_port, cfg.local_port, cfg.rx_mode);
    result = service_exec(command, response, sizeof(response), 60000U);
    if (result != RT_EOK) return result;
    return RT_EOK;
}

static rt_uint32_t service_retry_delay_ms(rt_uint8_t fail_count)
{
    if (fail_count <= 1U) return 5000U;
    if (fail_count == 2U) return 15000U;
    if (fail_count == 3U) return 60000U;
    return 300000U;
}

static void ntn_service_thread_entry(void *parameter)
{
    RT_UNUSED(parameter);
    while (1)
    {
        rt_err_t result;
        param_config_t cfg;
        param_get_snapshot(&cfg);

        if (_upgrade_uart || ntn_upgrade_running() || ntn_upgrade_recovery_pending() ||
            ntn_debug_lock_is_held())
        {
            rt_thread_mdelay(100U);
            continue;
        }
        if (!hw_power_ntn_get())
        {
            _service_fail_count = 0U;
            service_set_state(NTN_SERVICE_DISABLED, -RT_EIO);
            rt_thread_mdelay(100U);
            continue;
        }

        if (cfg.work_mode != PARAM_MODE_RAW_UPLINK)
        {
            _service_fail_count = 0U;
            service_set_state(NTN_SERVICE_DISABLED, RT_EOK);
            rt_thread_mdelay(1000U);
            continue;
        }
        if (_service_leo_confirmed_gen != _ntn_boot_gen)
        {
            char leo_resp[256];
            if ((rt_int32_t)(rt_tick_get() - _service_next_retry) < 0)
            {
                rt_thread_mdelay(500U);
                continue;
            }
            ntn_snapshot_gens(&_service_active_boot_gen, &_service_active_gen);
            result = service_ensure_leo_mode1(leo_resp, sizeof(leo_resp));
            if (result != RT_EOK)
            {
                rt_mutex_take(&_service_lock, RT_WAITING_FOREVER);
                if (hw_power_ntn_get() && _service_active_gen == _ntn_power_gen)
                {
                    rt_uint32_t delay;
                    if (_service_fail_count < 4U) _service_fail_count++;
                    delay = service_retry_delay_ms(_service_fail_count);
                    _service_next_retry = rt_tick_get() + rt_tick_from_millisecond(delay);
                    _service_status.state = NTN_SERVICE_BACKOFF;
                    _service_status.last_error = result;
                    _service_status.send_ready = RT_FALSE;
                }
                rt_mutex_release(&_service_lock);
                rt_thread_mdelay(100U);
                continue;
            }
        }
        if (cfg.host[0] == '\0' || cfg.remote_port == 0U)
        {
            service_set_state(NTN_SERVICE_NOT_CONFIGURED, -RT_ENOSYS);
            rt_thread_mdelay(1000U);
            continue;
        }
        if (_service_status.send_ready)
        {
            if (service_config_key(&cfg) != _service_active_key ||
                _service_ready_pwr_gen != _ntn_power_gen ||
                _service_ready_boot_gen != _ntn_boot_gen ||
                _service_leo_confirmed_gen != _ntn_boot_gen)
            {
                ntn_service_request_reconnect();
                continue;
            }
            if (cfg.rx_mode == PARAM_RX_QUERY &&
                (_rx_query_requested ||
                 (rt_int32_t)(rt_tick_get() - _rx_next_query_tick) >= 0))
            {
                char response[NTN_RESP_BUF_MAX_SZ];
                _rx_query_requested = RT_FALSE;
                _rx_next_query_tick = rt_tick_get() +
                    rt_tick_from_millisecond(NTN_RX_QUERY_PERIOD_MS);
                ntn_snapshot_gens(&_service_active_boot_gen, &_service_active_gen);
                (void)service_exec("AT+MKRECEIVE=1", response,
                                   sizeof(response), 10000U);
            }
            {
                gnss_data_t fix;
                if (!service_get_gnss(&fix))
                {
                    _ntn_horizontal_count = 0U;
                    _ntn_vertical_count = 0U;
                }
                else if (service_location_moved(&_ntn_applied_location, &fix))
                {
                    char response[128];
                    ntn_service_request_reconnect();
                    (void)service_exec("AT+MKCLOSE=1", response, sizeof(response), 5000U);
                    continue;
                }
            }
            rt_thread_mdelay(NTN_LOCATION_SAMPLE_MS);
            continue;
        }
        if ((rt_int32_t)(rt_tick_get() - _service_next_retry) < 0)
        {
            rt_thread_mdelay(500U);
            continue;
        }

        ntn_snapshot_gens(&_service_active_boot_gen, &_service_active_gen);
        result = service_prepare_socket();
        if (result == RT_EOK)
        {
            param_config_t live_cfg;
            rt_uint32_t prep_key = service_config_key(&cfg);
            rt_uint32_t live_key;
            rt_bool_t ready_ok = RT_FALSE;
            rt_base_t level;
            ntn_clear_expected_rdy();
            param_get_snapshot(&live_cfg);
            live_key = service_config_key(&live_cfg);
            rt_mutex_take(&_service_lock, RT_WAITING_FOREVER);
            level = rt_hw_interrupt_disable();
            if (live_cfg.work_mode == PARAM_MODE_RAW_UPLINK &&
                live_cfg.transfer_mode == PARAM_TRANSFER_RAW &&
                live_cfg.host[0] != '\0' && live_cfg.remote_port != 0U &&
                live_key == prep_key &&
                _service_active_gen == _ntn_power_gen &&
                _service_active_boot_gen == _ntn_boot_gen &&
                _service_leo_confirmed_gen == _service_active_boot_gen)
            {
                _service_ready_boot_gen = _service_active_boot_gen;
                _service_ready_pwr_gen = _service_active_gen;
                _service_ready_cfg_key = prep_key;
                _service_send_ready_flag = RT_TRUE;
                ready_ok = RT_TRUE;
            }
            rt_hw_interrupt_enable(level);
            if (ready_ok && hw_power_ntn_get())
            {
                _service_fail_count = 0U;
                _service_active_key = prep_key;
                _service_status.state = NTN_SERVICE_READY;
                _service_status.last_error = RT_EOK;
                _service_status.send_ready = RT_TRUE;
                _service_status.leo_state = NTN_LEO_READY;
                _service_status.leo_error = RT_EOK;
                _service_status.boot_gen = _service_active_boot_gen;
            }
            else
            {
                level = rt_hw_interrupt_disable();
                _service_ready_boot_gen = 0U;
                _service_ready_pwr_gen = 0U;
                _service_ready_cfg_key = 0U;
                _service_send_ready_flag = RT_FALSE;
                rt_hw_interrupt_enable(level);
                _service_status.send_ready = RT_FALSE;
                ready_ok = RT_FALSE;
            }
            rt_mutex_release(&_service_lock);
            if (ready_ok)
            {
                LOG_I("NTN UDP socket 1 ready for %s:%u", cfg.host, cfg.remote_port);
            }
        }
        else if (result == -RT_EEMPTY)
        {
            rt_thread_mdelay(NTN_LOCATION_SAMPLE_MS);
        }
        else
        {
            rt_mutex_take(&_service_lock, RT_WAITING_FOREVER);
            if (hw_power_ntn_get() && _service_active_gen == _ntn_power_gen)
            {
                rt_uint32_t delay;
                if (_service_fail_count < 4U) _service_fail_count++;
                delay = service_retry_delay_ms(_service_fail_count);
                _service_next_retry = rt_tick_get() + rt_tick_from_millisecond(delay);
                _service_status.reconnect_count++;
                _service_status.state = NTN_SERVICE_BACKOFF;
                _service_status.last_error = result;
                _service_status.send_ready = RT_FALSE;
                rt_mutex_release(&_service_lock);
                LOG_W("NTN setup failed (%d), retry in %u ms", result, delay);
            }
            else
            {
                rt_mutex_release(&_service_lock);
            }
        }
    }
}

int ntn_ms150_init(void)
{
    struct serial_configure cfg = RT_SERIAL_CONFIG_DEFAULT;

    if (_inited)
    {
        return RT_EOK;
    }

    LOG_I("Initializing MS150 NTN Modem on %s (PB4-TX, PB5-RX @ 115200 8N1)...", NTN_UART_NAME);

    /* 3. Find serial device */
    _ntn_dev = rt_device_find(NTN_UART_NAME);
    if (!_ntn_dev)
    {
        LOG_E("Cannot find NTN serial device: %s", NTN_UART_NAME);
        return -RT_ERROR;
    }

    /* 4. Configure baudrate 115200 8N1 */
    cfg.baud_rate = NTN_DEFAULT_BAUDRATE;
    cfg.data_bits = DATA_BITS_8;
    cfg.stop_bits = STOP_BITS_1;
    cfg.parity    = PARITY_NONE;
    if (rt_device_control(_ntn_dev, RT_DEVICE_CTRL_CONFIG, &cfg) != RT_EOK)
    {
        LOG_E("Failed to configure %s parameters", NTN_UART_NAME);
        return -RT_ERROR;
    }

    /* 5. Open device with interrupt RX */
    if (rt_device_open(_ntn_dev, RT_DEVICE_OFLAG_RDWR | RT_DEVICE_FLAG_INT_RX) != RT_EOK)
    {
        LOG_E("Failed to open %s with INT_RX", NTN_UART_NAME);
        return -RT_ERROR;
    }

    /* 6. Initialize synchronization primitives */
    rt_memset(&_stats, 0, sizeof(_stats));
    rt_sem_init(&_sem_rx, "sntn_rx", 0, RT_IPC_FLAG_PRIO);
    rt_sem_init(&_sem_resp, "sntn_rsp", 0, RT_IPC_FLAG_PRIO);
    rt_sem_init(&_sem_awake, "sntn_wak", 0, RT_IPC_FLAG_PRIO);
    rt_sem_init(&_upgrade_rx, "upgrx", 0, RT_IPC_FLAG_PRIO);
    rt_ringbuffer_init(&_upgrade_ring, _upgrade_buf, sizeof(_upgrade_buf));
    rt_mutex_init(&_mutex_cmd, "mntn_cmd", RT_IPC_FLAG_PRIO);
    rt_mutex_init(&_mutex_resp, "mntn_rsp", RT_IPC_FLAG_PRIO);
    rt_mutex_init(&_mutex_tx, "mntn_tx", RT_IPC_FLAG_PRIO);
    rt_mutex_init(&_mutex_at_line, "mat_line", RT_IPC_FLAG_PRIO);
    rt_mutex_init(&_service_lock, "mntn_svc", RT_IPC_FLAG_PRIO);
    rt_mutex_init(&_downlink_lock, "mntn_down", RT_IPC_FLAG_PRIO);
    rt_memset(&_service_status, 0, sizeof(_service_status));
    rt_memset(&_last_downlink, 0, sizeof(_last_downlink));
    _service_status.state = NTN_SERVICE_DISABLED;
    _service_status.reg_status = NTN_REG_UNKNOWN;
    _rx_next_query_tick = rt_tick_get() + rt_tick_from_millisecond(NTN_RX_QUERY_PERIOD_MS);

    /* 7. Set receive callback */
    rt_device_set_rx_indicate(_ntn_dev, ntn_uart_rx_ind);

    /* 8. Create receiver thread */
    _rx_thread = rt_thread_create("ntn_rx",
                                  ntn_rx_thread_entry,
                                  RT_NULL,
                                  NTN_THREAD_STACK_SZ,
                                  NTN_THREAD_PRIO,
                                  10);
    if (!_rx_thread)
    {
        LOG_E("Failed to create ntn_rx thread");
        return -RT_ERROR;
    }
    rt_thread_startup(_rx_thread);

    /* 9. Create AT line assembly timeout timer */
    _at_timeout_timer = rt_timer_create("at_to",
                                        at_line_timeout_entry,
                                        RT_NULL,
                                         rt_tick_from_millisecond(NTN_AT_INTERBYTE_MS),
                                        RT_TIMER_FLAG_ONE_SHOT);

    _inited = RT_TRUE;
    _bridge_active = RT_TRUE;
    _ntn_boot_gen = 1U;
    _service_status.boot_gen = _ntn_boot_gen;
    if (!ntn_upgrade_recovery_pending())
    {
        ntn_arm_expected_rdy(NTN_RDY_POWER_ON, 10000U);
        hw_ntn_start_mode(RT_FALSE);
    }
    _service_thread = rt_thread_create("ntn_svc", ntn_service_thread_entry,
                                       RT_NULL, NTN_SERVICE_STACK_SZ,
                                       NTN_SERVICE_THREAD_PRIO, 20U);
    if (_service_thread == RT_NULL)
    {
        LOG_E("Failed to create NTN service thread");
        return -RT_ERROR;
    }
    rt_thread_startup(_service_thread);
    LOG_I("MS150 NTN Modem ready: %s @ 115200 8N1", NTN_UART_NAME);

    return RT_EOK;
}
INIT_ENV_EXPORT(ntn_ms150_init);

static rt_err_t ntn_power_set_internal(rt_bool_t on, rt_int32_t lock_timeout_ms,
                                         rt_bool_t check_cmd_busy)
{
    rt_bool_t was_on;
    if (_inited)
    {
        rt_err_t lock_ret = (lock_timeout_ms < 0) ?
                            rt_mutex_take(&_mutex_cmd, RT_WAITING_FOREVER) :
                            rt_mutex_take(&_mutex_cmd, rt_tick_from_millisecond((rt_uint32_t)lock_timeout_ms));
        if (lock_ret != RT_EOK)
        {
            return -RT_EBUSY;
        }
        ntn_upgrade_lock();
        if (_upgrade_uart || ntn_upgrade_running() || ntn_upgrade_recovery_pending() ||
            (check_cmd_busy && ((_pc_command_active && (rt_int32_t)(rt_tick_get() - _pc_command_deadline) < 0) ||
                                _cmd_waiting || ntn_debug_lock_is_held())))
        {
            ntn_upgrade_unlock();
            rt_mutex_release(&_mutex_cmd);
            return -RT_EBUSY;
        }
    }
    else
    {
        ntn_upgrade_lock();
        if (ntn_upgrade_running() || ntn_upgrade_recovery_pending())
        {
            ntn_upgrade_unlock();
            return -RT_EBUSY;
        }
    }

    was_on = hw_power_ntn_get();
    if (on && was_on)
    {
        ntn_upgrade_unlock();
        if (_inited) rt_mutex_release(&_mutex_cmd);
        return RT_EOK;
    }
    {
        rt_base_t level = rt_hw_interrupt_disable();
        _ntn_power_gen++;
        if (!on || !was_on)
        {
            _ntn_expect_rdy_reason = NTN_RDY_NONE;
            _ntn_expect_rdy_deadline = 0U;
            _service_leo_confirmed_gen = 0U;
            _service_ready_boot_gen = 0U;
            _service_ready_pwr_gen = 0U;
            _service_ready_cfg_key = 0U;
            _service_send_ready_flag = RT_FALSE;
            if (on && !was_on)
            {
                _ntn_boot_gen++;
                if (_ntn_boot_gen == 0U) _ntn_boot_gen = 1U;
            }
        }
        rt_hw_interrupt_enable(level);
    }
    hw_power_ntn_set(on);
    if (on && !was_on)
    {
        ntn_arm_expected_rdy(NTN_RDY_POWER_ON, 10000U);
    }
    if (_inited)
    {
        if (!on || !was_on)
        {
            rt_mutex_take(&_mutex_resp, RT_WAITING_FOREVER);
            _cmd_recovery_required = RT_FALSE;
            _cmd_expect_reboot = RT_FALSE;
            _pc_command_active = RT_FALSE;
            _modem_sleeping = RT_FALSE;
            _result_line_len = 0U;
            _result_line_overflow = RT_FALSE;
            rt_mutex_release(&_mutex_resp);

            rt_mutex_take(&_service_lock, RT_WAITING_FOREVER);
            _service_fail_count = 0U;
            _service_next_retry = rt_tick_get();
            _service_status.send_ready = RT_FALSE;
            _service_status.reg_status = NTN_REG_UNKNOWN;
            _service_status.state = NTN_SERVICE_DISABLED;
            _service_status.last_error = on ? RT_EOK : -RT_EIO;
            _service_status.leo_state = NTN_LEO_UNCHECKED;
            _service_status.leo_error = on ? RT_EOK : -RT_EIO;
            _service_status.boot_gen = _ntn_boot_gen;
            rt_mutex_release(&_service_lock);
        }
        ntn_upgrade_unlock();
        rt_mutex_release(&_mutex_cmd);
    }
    else
    {
        ntn_upgrade_unlock();
    }
    return RT_EOK;
}

rt_err_t ntn_power_set_checked(rt_bool_t on)
{
    return ntn_power_set_internal(on, 50, RT_TRUE);
}

void ntn_power_set(rt_bool_t on)
{
    (void)ntn_power_set_internal(on, -1, RT_FALSE);
}

void ntn_reset(rt_uint32_t pulse_ms)
{
    if (_inited) rt_mutex_take(&_mutex_cmd, RT_WAITING_FOREVER);
    if (_upgrade_uart || ntn_upgrade_recovery_pending())
    {
        if (_inited) rt_mutex_release(&_mutex_cmd);
        return;
    }
    {
        rt_base_t level = rt_hw_interrupt_disable();
        _ntn_boot_gen++;
        if (_ntn_boot_gen == 0U) _ntn_boot_gen = 1U;
        _service_leo_confirmed_gen = 0U;
        _service_ready_boot_gen = 0U;
        _service_ready_pwr_gen = 0U;
        _service_ready_cfg_key = 0U;
        _service_send_ready_flag = RT_FALSE;
        rt_hw_interrupt_enable(level);
    }
    ntn_arm_expected_rdy(NTN_RDY_POWER_ON, 10000U);
    hw_ntn_wakeup_set(RT_FALSE);
    hw_reset_ntn(pulse_ms);
    if (_inited)
    {
        rt_mutex_take(&_mutex_resp, RT_WAITING_FOREVER);
        _cmd_recovery_required = RT_FALSE;
        _cmd_expect_reboot = RT_FALSE;
        _pc_command_active = RT_FALSE;
        _modem_sleeping = RT_FALSE;
        _result_line_len = 0U;
        _result_line_overflow = RT_FALSE;
        rt_mutex_release(&_mutex_resp);

        rt_mutex_take(&_service_lock, RT_WAITING_FOREVER);
        _service_fail_count = 0U;
        _service_next_retry = rt_tick_get();
        _service_status.send_ready = RT_FALSE;
        _service_status.reg_status = NTN_REG_UNKNOWN;
        _service_status.leo_state = NTN_LEO_UNCHECKED;
        _service_status.boot_gen = _ntn_boot_gen;
        if (_service_status.state == NTN_SERVICE_READY)
        {
            _service_status.state = NTN_SERVICE_BACKOFF;
            _service_status.last_error = -RT_EIO;
        }
        rt_mutex_release(&_service_lock);
        rt_mutex_release(&_mutex_cmd);
    }
}

static rt_err_t ntn_exec_cmd_locked(const char *cmd, char *resp_buf,
                                    rt_size_t buf_sz, rt_uint32_t timeout_ms)
{
    rt_err_t err = RT_EOK;

    /* RX and the caller must not access a detached response buffer concurrently. */
    rt_mutex_take(&_mutex_resp, RT_WAITING_FOREVER);
    while (rt_sem_trytake(&_sem_resp) == RT_EOK);
    _cur_resp_buf = resp_buf;
    _cur_resp_sz  = buf_sz;
    _cur_resp_idx = 0;
    if (resp_buf && buf_sz > 0)
    {
        resp_buf[0] = '\0';
    }
    _cmd_status  = -RT_ETIMEOUT;
    _cmd_final_received = RT_FALSE;
    _cmd_resp_truncated = RT_FALSE;
    _cmd_expect_reboot = (rt_strcmp(cmd, "AT+MKRB") == 0 || rt_strcmp(cmd, "at+mkrb") == 0);
    _cmd_waiting = RT_TRUE;
    rt_mutex_release(&_mutex_resp);

    /* Write command */
    rt_size_t len = rt_strlen(cmd);
    if (ntn_uart_write(cmd, len) != len ||
        (len > 0U && cmd[len - 1U] != '\r' &&
         ntn_uart_write("\r", 1U) != 1U))
    {
        rt_mutex_take(&_mutex_resp, RT_WAITING_FOREVER);
        _cmd_waiting = RT_FALSE;
        _cur_resp_buf = RT_NULL;
        _cmd_recovery_required = RT_TRUE;
        rt_mutex_release(&_mutex_resp);
        return -RT_ERROR;
    }
    _stats.at_cmds_sent++;

    /* Wait for response completion */
    (void)rt_sem_take(&_sem_resp, rt_tick_from_millisecond(timeout_ms));
    rt_mutex_take(&_mutex_resp, RT_WAITING_FOREVER);
    if (_cmd_final_received)
    {
        err = _cmd_status;
        if (err == RT_EOK)
        {
            _stats.at_cmds_ok++;
        }
        else
        {
            _stats.at_cmds_err++;
        }
    }
    else
    {
        err = -RT_ETIMEOUT;
        _cmd_recovery_required = RT_TRUE;
        _stats.at_cmds_err++;
    }

    _cmd_waiting  = RT_FALSE;
    _cmd_expect_reboot = RT_FALSE;
    _cur_resp_buf = RT_NULL;
    rt_mutex_release(&_mutex_resp);
    return err;
}

static rt_err_t ntn_command_recover_locked(void)
{
    rt_tick_t deadline = rt_tick_get() + rt_tick_from_millisecond(3000U);

    /* No new probe may consume the previous command's delayed OK/ERROR. */
    while (_cmd_recovery_required)
    {
        if ((rt_int32_t)(rt_tick_get() - deadline) >= 0)
        {
            LOG_W("Previous AT result still unknown; wait for its final response or use ntn_reset");
            return -RT_ETIMEOUT;
        }
        rt_thread_mdelay(20U);
    }
    return RT_EOK;
}

static rt_err_t ntn_exec_cmd_internal(const char *cmd, char *resp_buf,
                                       rt_size_t buf_sz, rt_uint32_t timeout_ms,
                                       rt_bool_t debug_request,
                                       rt_bool_t check_pwr_gen,
                                       rt_uint32_t expected_pwr_gen,
                                       rt_bool_t check_boot_gen,
                                       rt_uint32_t expected_boot_gen)
{
    rt_err_t result;
    rt_uint32_t lock_timeout = timeout_ms + 22000U;

    if (resp_buf != RT_NULL && buf_sz > 0U) resp_buf[0] = '\0';
    if (!_inited || !_ntn_dev || cmd == RT_NULL || cmd[0] == '\0' ||
        (resp_buf != RT_NULL && buf_sz == 0U) || timeout_ms == 0U) return -RT_EINVAL;
    if (rt_mutex_take(&_mutex_cmd, rt_tick_from_millisecond(lock_timeout)) != RT_EOK)
        return -RT_EBUSY;
    /* Re-check under the command mutex, closing the auto-service/debug race. */
    if (!hw_power_ntn_get() ||
        (check_pwr_gen && expected_pwr_gen != _ntn_power_gen) ||
        (check_boot_gen && expected_boot_gen != _ntn_boot_gen) ||
        _upgrade_uart || ntn_upgrade_running() || ntn_upgrade_recovery_pending() ||
        (!debug_request && ntn_debug_lock_is_held()) ||
        (debug_request && !ntn_debug_lock_is_held()) || _pc_command_active)
    {
        rt_mutex_release(&_mutex_cmd);
        return -RT_EBUSY;
    }
    if (_cmd_recovery_required)
    {
        result = ntn_command_recover_locked();
        if (result != RT_EOK)
        {
            rt_mutex_release(&_mutex_cmd);
            return result;
        }
        if (!hw_power_ntn_get() ||
            (check_pwr_gen && expected_pwr_gen != _ntn_power_gen) ||
            (check_boot_gen && expected_boot_gen != _ntn_boot_gen))
        {
            rt_mutex_release(&_mutex_cmd);
            return -RT_EBUSY;
        }
    }
    /* Bluetooth debug and the automatic service need the same sleep/wake
     * handshake as PC commands. Keep recovery ahead of wakeup so an unknown
     * previous result can never trigger a new probe or duplicate command. */
    ntn_prepare_pc_uart();
    if (!hw_power_ntn_get() ||
        (check_pwr_gen && expected_pwr_gen != _ntn_power_gen) ||
        (check_boot_gen && expected_boot_gen != _ntn_boot_gen))
    {
        rt_mutex_release(&_mutex_cmd);
        return -RT_EBUSY;
    }
    result = ntn_exec_cmd_locked(cmd, resp_buf, buf_sz, timeout_ms);
    rt_mutex_release(&_mutex_cmd);
    return result;
}

static rt_err_t ntn_exec_cmd_gen2(const char *cmd, char *resp_buf, rt_size_t buf_sz,
                                  rt_uint32_t timeout_ms, rt_bool_t check_pwr_gen,
                                  rt_uint32_t expected_pwr_gen, rt_bool_t check_boot_gen,
                                  rt_uint32_t expected_boot_gen)
{
    return ntn_exec_cmd_internal(cmd, resp_buf, buf_sz, timeout_ms, RT_FALSE,
                                 check_pwr_gen, expected_pwr_gen,
                                 check_boot_gen, expected_boot_gen);
}

rt_err_t ntn_exec_cmd(const char *cmd, char *resp_buf, rt_size_t buf_sz,
                      rt_uint32_t timeout_ms)
{
    return ntn_exec_cmd_internal(cmd, resp_buf, buf_sz, timeout_ms, RT_FALSE,
                                 RT_FALSE, 0U, RT_FALSE, 0U);
}

rt_err_t ntn_debug_exec_cmd(const char *cmd, char *resp_buf, rt_size_t buf_sz,
                            rt_uint32_t timeout_ms)
{
    return ntn_exec_cmd_internal(cmd, resp_buf, buf_sz, timeout_ms, RT_TRUE,
                                 RT_FALSE, 0U, RT_FALSE, 0U);
}

rt_err_t ntn_identity_query(const char *cmd,char *response,rt_size_t capacity)
{
    rt_err_t result;
    if (!_inited || !_ntn_dev || !response || capacity<64U ||
        (rt_strcmp(cmd,"AT+CGSN=0") && rt_strcmp(cmd,"AT+CGSN=1"))) return -RT_EINVAL;
    if (rt_mutex_take(&_mutex_cmd,0)!=RT_EOK) return -RT_EBUSY;
    if (_upgrade_uart || ntn_upgrade_recovery_pending() || ntn_debug_lock_is_held() || _pc_command_active || _cmd_waiting ||
        _cmd_recovery_required || _at_line_len || _at_discarding) {
        rt_mutex_release(&_mutex_cmd);return -RT_EBUSY;
    }
    response[0]=0;_identity_query_active=RT_TRUE;
    ntn_prepare_pc_uart();
    result=ntn_exec_cmd_locked(cmd,response,capacity,1200U);
    _identity_query_active=RT_FALSE;
    rt_mutex_release(&_mutex_cmd);return result;
}

rt_size_t ntn_send_raw(const void *data, rt_size_t len)
{
    if (_upgrade_uart || ntn_upgrade_recovery_pending())
        return 0U;
    return ntn_uart_write(data, len);
}

static void extract_at_val(const char *resp, const char *prefix, char *out_val, rt_size_t max_len)
{
    const char *p = rt_strstr(resp, prefix);
    if (p && out_val && max_len > 0)
    {
        p += rt_strlen(prefix);
        while (*p == ' ' || *p == ':') p++;
        rt_size_t i = 0;
        while (*p && *p != '\r' && *p != '\n' && i < max_len - 1)
        {
            out_val[i++] = *p++;
        }
        out_val[i] = '\0';
    }
}

rt_err_t ntn_get_info(ntn_modem_info_t *out_info)
{
    char buf[NTN_RESP_BUF_MAX_SZ];

    if (!out_info)
    {
        return -RT_ERROR;
    }
    rt_memset(out_info, 0, sizeof(ntn_modem_info_t));

    /* Query Manufacturer */
    if (ntn_exec_cmd("AT+CGMI", buf, sizeof(buf), 1000) == RT_EOK)
    {
        extract_at_val(buf, "+CGMI", out_info->vendor, sizeof(out_info->vendor));
    }
    /* Query Model */
    if (ntn_exec_cmd("AT+CGMM", buf, sizeof(buf), 1000) == RT_EOK)
    {
        extract_at_val(buf, "+CGMM", out_info->model, sizeof(out_info->model));
    }
    /* Query Firmware Revision */
    if (ntn_exec_cmd("AT+CGMR", buf, sizeof(buf), 1000) == RT_EOK)
    {
        extract_at_val(buf, "+CGMR", out_info->fw_version, sizeof(out_info->fw_version));
    }
    /* Query IMEI */
    if (ntn_exec_cmd("AT+CGSN=1", buf, sizeof(buf), 1000) == RT_EOK)
    {
        extract_at_val(buf, "+CGSN", out_info->imei, sizeof(out_info->imei));
    }
    /* Query SN */
    if (ntn_exec_cmd("AT+CGSN=0", buf, sizeof(buf), 1000) == RT_EOK)
    {
        extract_at_val(buf, "+CGSN", out_info->sn, sizeof(out_info->sn));
    }
    /* Query ICCID */
    if (ntn_exec_cmd("AT+ICCID", buf, sizeof(buf), 1000) == RT_EOK)
    {
        extract_at_val(buf, "+ICCID", out_info->iccid, sizeof(out_info->iccid));
    }
    /* Query IMSI */
    if (ntn_exec_cmd("AT+CIMI", buf, sizeof(buf), 1000) == RT_EOK)
    {
        extract_at_val(buf, "+CIMI", out_info->imsi, sizeof(out_info->imsi));
    }

    return RT_EOK;
}

rt_err_t ntn_get_signal(ntn_signal_t *out_sig)
{
    char buf[NTN_RESP_BUF_MAX_SZ];

    if (!out_sig)
    {
        return -RT_ERROR;
    }

    /* Query Network Registration (AT+CEREG?) */
    if (ntn_exec_cmd("AT+CEREG?", buf, sizeof(buf), 1000) == RT_EOK)
    {
        const char *p = rt_strstr(buf, "+CEREG:");
        if (p)
        {
            p += 7;
            while (*p == ' ') p++;
            int n = 0, stat = 0;
            if (sscanf(p, "%d,%d", &n, &stat) >= 1)
            {
                out_sig->reg_status = (ntn_reg_status_t)stat;
            }
        }
    }

    /* Query Signal Quality (AT+CSQ) */
    if (ntn_exec_cmd("AT+CSQ", buf, sizeof(buf), 1000) == RT_EOK)
    {
        const char *p = rt_strstr(buf, "+CSQ:");
        if (p)
        {
            p += 5;
            while (*p == ' ') p++;
            int rssi = 99, ber = 99;
            if (sscanf(p, "%d,%d", &rssi, &ber) >= 1)
            {
                out_sig->rssi = (rt_uint8_t)rssi;
                out_sig->ber  = (rt_uint8_t)ber;
            }
        }
    }

    out_sig->last_check_tick = rt_tick_get();
    return RT_EOK;
}

rt_err_t ntn_sync_gnss_location(void)
{
    gnss_data_t gnss;
    ntn_location_t location;
    rt_err_t err;

    if (!service_get_gnss(&gnss))
    {
        LOG_W("Cannot sync location: GNSS fix not valid");
        return -RT_ERROR;
    }

    err = service_write_location(&gnss, &location);
    if (err == RT_EOK)
    {
        LOG_I("GNSS location sync SUCCESS");
    }
    else
    {
        LOG_W("GNSS location sync failed (code %d)", err);
    }

    return err;
}

void ntn_bridge_set(rt_bool_t enable)
{
    if (enable)
    {
        _bridge_active = RT_TRUE;
        rt_mutex_take(&_mutex_at_line, RT_WAITING_FOREVER);
        at_line_reset_locked();
        rt_mutex_release(&_mutex_at_line);
        LOG_I("Mode-0 AT line service enabled");
    }
    else
    {
        _bridge_active = RT_FALSE;
        rt_mutex_take(&_mutex_at_line, RT_WAITING_FOREVER);
        at_line_reset_locked();
        rt_mutex_release(&_mutex_at_line);
        if (_at_timeout_timer)
        {
            rt_timer_stop(_at_timeout_timer);
        }
        LOG_I("Mode-0 AT line service disabled");
    }
}

rt_bool_t ntn_bridge_is_enabled(void)
{
    return _bridge_active;
}

rt_err_t ntn_send_udp_hex(rt_uint8_t socket_id, const char *hex_payload)
{
    char cmd[560];
    char resp[128];
    rt_size_t hex_len;

    if (!hex_payload || socket_id < 1U || socket_id > 5U)
    {
        return -RT_EINVAL;
    }
    hex_len = rt_strlen(hex_payload);
    if (hex_len == 0U || hex_len > 512U || (hex_len & 1U) != 0U)
    {
        return -RT_EINVAL;
    }

    rt_snprintf(cmd, sizeof(cmd), "AT+MKUDPSEND=%u,%s,0", socket_id, hex_payload);
    return ntn_exec_cmd(cmd, resp, sizeof(resp), 60000U);
}

rt_bool_t ntn_service_is_send_ready(void)
{
    param_config_t live_cfg;
    rt_uint32_t live_key;
    rt_base_t level;
    rt_bool_t ram_ready;

    if (!hw_power_ntn_get() || _upgrade_uart || ntn_upgrade_running() ||
        ntn_upgrade_recovery_pending() || ntn_debug_lock_is_held())
    {
        return RT_FALSE;
    }
    param_get_snapshot(&live_cfg);
    if (live_cfg.work_mode != PARAM_MODE_RAW_UPLINK ||
        live_cfg.transfer_mode != PARAM_TRANSFER_RAW ||
        live_cfg.host[0] == '\0' || live_cfg.remote_port == 0U)
    {
        return RT_FALSE;
    }
    live_key = service_config_key(&live_cfg);
    level = rt_hw_interrupt_disable();
    ram_ready = (_service_send_ready_flag &&
                 _service_ready_cfg_key != 0U &&
                 _service_ready_cfg_key == live_key &&
                 _service_ready_pwr_gen == _ntn_power_gen &&
                 _service_ready_boot_gen != 0U &&
                 _service_ready_boot_gen == _ntn_boot_gen &&
                 _service_leo_confirmed_gen == _ntn_boot_gen) ? RT_TRUE : RT_FALSE;
    rt_hw_interrupt_enable(level);
    return ram_ready;
}

rt_err_t ntn_debug_lock_acquire(void)
{
    rt_tick_t now;
    /* Refuse (rather than steal) an in-flight PC or automatic AT transaction. */
    if (rt_mutex_take(&_mutex_cmd, 0) != RT_EOK) return -RT_EBUSY;
    now = rt_tick_get();
    if (_upgrade_uart || ntn_upgrade_recovery_pending() ||
        (_pc_command_active &&
         (rt_int32_t)(now - _pc_command_deadline) < 0) || _cmd_waiting ||
        _at_line_len != 0U || _at_discarding)
    {
        rt_mutex_release(&_mutex_cmd);
        return -RT_EBUSY;
    }
    _debug_locked = RT_TRUE;
    _debug_lock_deadline = now + rt_tick_from_millisecond(60000U);
    rt_mutex_release(&_mutex_cmd);
    return RT_EOK;
}

void ntn_debug_lock_release(void)
{
    _debug_locked = RT_FALSE;
    _debug_lock_deadline = 0U;
}

rt_bool_t ntn_debug_lock_is_held(void)
{
    if (_debug_locked &&
        (rt_int32_t)(rt_tick_get() - _debug_lock_deadline) >= 0)
    {
        ntn_debug_lock_release();
    }
    if (_pc_command_active &&
        (rt_int32_t)(rt_tick_get() - _pc_command_deadline) >= 0)
    {
        rt_mutex_take(&_mutex_resp, RT_WAITING_FOREVER);
        if (_pc_command_active)
        {
            _pc_command_active = RT_FALSE;
            /* PC owns response matching and retries. Do not poison the separate
             * synchronous transaction recovery state when its reservation ends. */
        }
        rt_mutex_release(&_mutex_resp);
    }
    return _debug_locked;
}

static volatile rt_uint32_t _upgrade_dma_op_fail = 0U;

static rt_err_t upgrade_dma_rx_start(void)
{
    stc_dma_init_t dma_init;
    stc_dma_llp_init_t llp_init;
    rt_uint8_t drain[64];

    USART_FuncCmd(CM_USART3, USART_INT_RX, DISABLE);
    if (_ntn_dev != RT_NULL)
    {
        while (rt_device_read(_ntn_dev, 0, drain, sizeof(drain)) > 0U) {}
    }
    if (SET == USART_GetStatus(CM_USART3, USART_FLAG_RX_FULL))
    {
        (void)USART_ReadData(CM_USART3);
    }
    USART_ClearStatus(CM_USART3, USART_FLAG_PARITY_ERR | USART_FLAG_FRAME_ERR | USART_FLAG_OVERRUN);

    FCG_Fcg0PeriphClockCmd(FCG0_PERIPH_DMA1 | FCG0_PERIPH_AOS, ENABLE);
    if (hc32_dma_ch_cmd_serialized(CM_DMA1, DMA_CH2, DISABLE) != LL_OK)
    {
        _upgrade_dma_op_fail++;
        _upgrade_rx_overrun = RT_TRUE;
        return -RT_EBUSY;
    }
    DMA_ClearTransCompleteStatus(CM_DMA1, DMA_FLAG_TC_CH2 | DMA_FLAG_BTC_CH2);

    (void)DMA_StructInit(&dma_init);
    dma_init.u32IntEn = DMA_INT_DISABLE;
    dma_init.u32SrcAddr = (uint32_t)(&CM_USART3->RDR);
    dma_init.u32DestAddr = (uint32_t)_upgrade_buf;
    dma_init.u32DataWidth = DMA_DATAWIDTH_8BIT;
    dma_init.u32BlockSize = 1UL;
    dma_init.u32TransCount = sizeof(_upgrade_buf);
    dma_init.u32SrcAddrInc = DMA_SRC_ADDR_FIX;
    dma_init.u32DestAddrInc = DMA_DEST_ADDR_INC;
    if (DMA_Init(CM_DMA1, DMA_CH2, &dma_init) != LL_OK)
    {
        _upgrade_dma_op_fail++;
        _upgrade_rx_overrun = RT_TRUE;
        return -RT_ERROR;
    }

    (void)DMA_LlpStructInit(&llp_init);
    llp_init.u32State = DMA_LLP_DISABLE;
    if (DMA_LlpInit(CM_DMA1, DMA_CH2, &llp_init) != LL_OK)
    {
        _upgrade_dma_op_fail++;
        _upgrade_rx_overrun = RT_TRUE;
        return -RT_ERROR;
    }

    AOS_SetTriggerEventSrc(AOS_DMA1_2, EVT_SRC_USART3_RI);
    DMA_Cmd(CM_DMA1, ENABLE);
    if (hc32_dma_ch_cmd_serialized(CM_DMA1, DMA_CH2, ENABLE) != LL_OK)
    {
        _upgrade_dma_op_fail++;
        _upgrade_rx_overrun = RT_TRUE;
        return -RT_EBUSY;
    }
    _upgrade_dma_tail = 0U;
    _upgrade_rx_overrun = RT_FALSE;
    return RT_EOK;
}

static rt_err_t upgrade_dma_rx_stop(void)
{
    int32_t ret = hc32_dma_ch_cmd_serialized(CM_DMA1, DMA_CH2, DISABLE);
    if (ret != LL_OK)
    {
        _upgrade_dma_op_fail++;
        return -RT_EBUSY;
    }
    if (SET == USART_GetStatus(CM_USART3, USART_FLAG_RX_FULL))
    {
        (void)USART_ReadData(CM_USART3);
    }
    USART_ClearStatus(CM_USART3, USART_FLAG_PARITY_ERR | USART_FLAG_FRAME_ERR | USART_FLAG_OVERRUN);
    USART_FuncCmd(CM_USART3, USART_INT_RX, ENABLE);
    return RT_EOK;
}

rt_err_t ntn_upgrade_uart_acquire(void)
{
    rt_err_t res;

    if (!_inited || rt_mutex_take(&_mutex_cmd, 0) != RT_EOK)
        return -RT_EBUSY;
    if (_upgrade_uart || ntn_debug_lock_is_held() || _cmd_waiting || _pc_command_active)
    {
        rt_mutex_release(&_mutex_cmd);
        return -RT_EBUSY;
    }
    _upgrade_uart = RT_TRUE;
    res = upgrade_dma_rx_start();
    if (res != RT_EOK)
    {
        _upgrade_uart = RT_FALSE;
        USART_FuncCmd(CM_USART3, USART_INT_RX, ENABLE);
        rt_mutex_release(&_mutex_cmd);
        return res;
    }
    rt_mutex_release(&_mutex_cmd);
    return RT_EOK;
}

void ntn_upgrade_uart_release(void)
{
    if (_upgrade_baud != NTN_DEFAULT_BAUDRATE)
    {
        (void)ntn_upgrade_uart_set_baud(NTN_DEFAULT_BAUDRATE);
    }
    if (upgrade_dma_rx_stop() != RT_EOK)
    {
        LOG_W("UART3 DMA1 CH2 stop returned busy/error during release");
    }
    rt_mutex_take(&_mutex_cmd, RT_WAITING_FOREVER);
    _cmd_recovery_required = RT_FALSE;
    _modem_sleeping = RT_FALSE;
    _rx_line_len = 0U;
    _upgrade_uart = RT_FALSE;
    rt_mutex_release(&_mutex_cmd);
    rt_sem_release(&_sem_rx);
    ntn_service_request_reconnect();
}

void ntn_upgrade_uart_flush(void)
{
    if (_upgrade_uart)
    {
        (void)upgrade_dma_rx_start();
    }
}

rt_err_t ntn_upgrade_uart_set_baud(rt_uint32_t baud_rate)
{
    struct serial_configure cfg = RT_SERIAL_CONFIG_DEFAULT;

    if (!_inited || _ntn_dev == RT_NULL || !_upgrade_uart)
        return -RT_ERROR;
    cfg.baud_rate = baud_rate;
    cfg.data_bits = DATA_BITS_8;
    cfg.stop_bits = STOP_BITS_1;
    cfg.parity = PARITY_NONE;
    if (rt_device_control(_ntn_dev, RT_DEVICE_CTRL_CONFIG, &cfg) != RT_EOK)
        return -RT_ERROR;
    _upgrade_baud = baud_rate;
    return upgrade_dma_rx_start();
}

rt_size_t ntn_upgrade_uart_write(const void *data, rt_size_t len)
{
    rt_tick_t start;
    rt_uint32_t baud = _upgrade_baud != 0U ? _upgrade_baud : NTN_DEFAULT_BAUDRATE;
    rt_uint32_t timeout_ms = 200U + (rt_uint32_t)(((rt_uint64_t)len * 12000ULL) / baud);
    rt_size_t sent;
    unsigned int spin;

    if (!_upgrade_uart)
        return 0U;
    sent = ntn_uart_write(data, len);
    for (spin = 0U; spin < 8000U; ++spin)
    {
        if (USART_GetStatus(CM_USART3, USART_FLAG_TX_CPLT) == SET)
            return sent;
    }
    start = rt_tick_get();
    while (USART_GetStatus(CM_USART3, USART_FLAG_TX_CPLT) == RESET)
    {
        if (rt_tick_get() - start >= rt_tick_from_millisecond(timeout_ms))
            return 0U;
        rt_thread_mdelay(1U);
    }
    return sent;
}

rt_bool_t ntn_upgrade_uart_overrun(void)
{
    return _upgrade_rx_overrun;
}

#include "ntn_upgrade_dma_rx.inc"

void ntn_set_raw_rx_handler(ntn_raw_rx_handler_t handler)
{
    _raw_rx_handler = handler;
}

void ntn_set_downlink_handler(ntn_downlink_handler_t handler)
{
    _downlink_handler = handler;
}

void ntn_service_request_reconnect(void)
{
    if (!_inited)
    {
        return;
    }
    _service_next_retry = rt_tick_get() + rt_tick_from_millisecond(5000U);
    service_set_state(NTN_SERVICE_BACKOFF, -RT_ERROR);
}

void ntn_service_get_status(ntn_service_status_t *out_status)
{
    if (out_status == RT_NULL)
    {
        return;
    }
    rt_mutex_take(&_service_lock, RT_WAITING_FOREVER);
    *out_status = _service_status;
    rt_mutex_release(&_service_lock);
    rt_mutex_take(&_downlink_lock, RT_WAITING_FOREVER);
    out_status->downlink_count = _downlink_count;
    out_status->downlink_parse_errors = _downlink_parse_errors;
    rt_mutex_release(&_downlink_lock);
}

rt_bool_t ntn_service_get_last_downlink(ntn_downlink_t *out_downlink)
{
    rt_bool_t valid;
    if (out_downlink == RT_NULL || !_inited)
    {
        return RT_FALSE;
    }
    rt_mutex_take(&_downlink_lock, RT_WAITING_FOREVER);
    *out_downlink = _last_downlink;
    valid = _last_downlink.valid;
    rt_mutex_release(&_downlink_lock);
    return valid;
}

rt_err_t ntn_service_send_raw(const rt_uint8_t *payload, rt_size_t len)
{
    char command[560];
    char response[NTN_RESP_BUF_MAX_SZ];
    static const char hex[] = "0123456789ABCDEF";
    rt_size_t i;
    rt_size_t pos;
    rt_err_t result;
    rt_uint32_t tx_boot_gen;
    rt_uint32_t tx_pwr_gen;
    rt_base_t level;
    rt_bool_t same_gen;

    if (payload == RT_NULL || len == 0U || len > 256U)
    {
        return -RT_EINVAL;
    }
    if (!_inited || rt_mutex_take(&_mutex_cmd, rt_tick_from_millisecond(82000U)) != RT_EOK)
    {
        return -RT_EBUSY;
    }
    if (!ntn_service_is_send_ready())
    {
        rt_mutex_release(&_mutex_cmd);
        return -RT_EBUSY;
    }
    ntn_snapshot_gens(&tx_boot_gen, &tx_pwr_gen);
    level = rt_hw_interrupt_disable();
    same_gen = (_service_send_ready_flag &&
                _service_ready_pwr_gen == tx_pwr_gen &&
                _service_ready_boot_gen == tx_boot_gen &&
                _service_leo_confirmed_gen == tx_boot_gen) ? RT_TRUE : RT_FALSE;
    rt_hw_interrupt_enable(level);
    if (!same_gen)
    {
        rt_mutex_release(&_mutex_cmd);
        return -RT_EBUSY;
    }

    pos = (rt_size_t)rt_snprintf(command, sizeof(command), "AT+MKUDPSEND=1,");
    for (i = 0U; i < len; i++)
    {
        command[pos++] = hex[payload[i] >> 4];
        command[pos++] = hex[payload[i] & 0x0FU];
    }
    command[pos++] = ',';
    command[pos++] = '0';
    command[pos] = '\0';

    result = ntn_exec_cmd_gen2(command, response, sizeof(response), 60000U,
                               RT_TRUE, tx_pwr_gen, RT_TRUE, tx_boot_gen);
    level = rt_hw_interrupt_disable();
    same_gen = (_ntn_boot_gen == tx_boot_gen && _ntn_power_gen == tx_pwr_gen) ? RT_TRUE : RT_FALSE;
    rt_hw_interrupt_enable(level);
    if (result == RT_EOK && !same_gen)
    {
        result = -RT_EIO;
    }

    rt_mutex_take(&_service_lock, RT_WAITING_FOREVER);
    if (result == RT_EOK)
    {
        _service_status.modem_accepted_count++;
    }
    else if (result == -RT_ETIMEOUT)
    {
        _service_status.unknown_result_count++;
    }
    rt_mutex_release(&_service_lock);
    if (result != RT_EOK)
    {
        _service_next_retry = rt_tick_get() + rt_tick_from_millisecond(5000U);
        service_set_state(NTN_SERVICE_BACKOFF, result);
    }
    rt_mutex_release(&_mutex_cmd);
    return result;
}

void ntn_get_stats(ntn_stats_t *out_stats)
{
    if (out_stats)
    {
        rt_memcpy(out_stats, &_stats, sizeof(ntn_stats_t));
    }
}

/* ------------------- FinSH / MSH Commands ------------------- */
#ifdef RT_USING_FINSH
#include <finsh.h>

static int ntn_status(int argc, char **argv)
{
    ntn_signal_t sig;
    rt_memset(&sig, 0, sizeof(sig));
    ntn_get_signal(&sig);

    const char *reg_str = "Unknown";
    switch (sig.reg_status)
    {
        case NTN_REG_NOT_REGISTERED: reg_str = "Not Registered (Idle)"; break;
        case NTN_REG_HOME:           reg_str = "Registered (Home Network)"; break;
        case NTN_REG_SEARCHING:      reg_str = "Searching Satellite Network..."; break;
        case NTN_REG_DENIED:         reg_str = "Registration Denied"; break;
        case NTN_REG_UNKNOWN:        reg_str = "No Satellite Coverage"; break;
        case NTN_REG_ROAMING:        reg_str = "Registered (Roaming)"; break;
    }

    rt_kprintf("\r\n================ MS150 NTN Modem Status ================\r\n");
    rt_kprintf(" Port           : %s (PB4-TX, PB5-RX @ 115200 8N1)\r\n", NTN_UART_NAME);
    rt_kprintf(" Bridge Mode    : %s\r\n", _bridge_active ? "ENABLED (PC uart1 <-> MS150)" : "DISABLED");
    rt_kprintf(" NTN Core Power : %s (PB15)\r\n", hw_power_ntn_get() ? "ON" : "OFF");
    rt_kprintf(" RF PA Power    : %s (PB0)\r\n", rt_pin_read(PA_PWREN_PIN) ? "ON" : "OFF");
    rt_kprintf(" NTN_STATUS Pin : %s (PB3)\r\n", hw_ntn_status_get() ? "HIGH (Active)" : "LOW (Inactive)");
    rt_kprintf(" Registration   : %d (%s)\r\n", sig.reg_status, reg_str);
    rt_kprintf(" Signal (CSQ)   : RSSI=%d, BER=%d\r\n", sig.rssi, sig.ber);
    rt_kprintf("---------------- Statistics -----------------\r\n");
    rt_kprintf(" TX Total Bytes : %u\r\n", _stats.tx_bytes);
    rt_kprintf(" RX Total Bytes : %u\r\n", _stats.rx_bytes);
    rt_kprintf(" AT Commands    : Total=%u, OK=%u, Err=%u\r\n",
               _stats.at_cmds_sent, _stats.at_cmds_ok, _stats.at_cmds_err);
    rt_kprintf(" Bridge Traffic : PC->NTN: %u bytes, NTN->PC: %u bytes\r\n",
               _stats.bridge_pc_rx, _stats.bridge_ntn_to_pc);
    rt_kprintf("========================================================\r\n\r\n");

    return 0;
}
MSH_CMD_EXPORT(ntn_status, display MS150 Iridium NTN modem status and signal metrics);

static int ntn_at(int argc, char **argv)
{
    char resp[NTN_RESP_BUF_MAX_SZ] = {0};

    if (argc < 2)
    {
        rt_kprintf("Usage: ntn_at <AT command string>\r\n");
        rt_kprintf("Examples:\r\n");
        rt_kprintf("  ntn_at ATI\r\n");
        rt_kprintf("  ntn_at AT+CSQ\r\n");
        rt_kprintf("  ntn_at AT+CEREG?\r\n");
        rt_kprintf("  ntn_at AT+MKCELLINFO\r\n");
        return -1;
    }

    rt_kprintf("[AT TX] %s\r\n", argv[1]);
    rt_err_t err = ntn_exec_cmd(argv[1], resp, sizeof(resp), 3000);
    if (err == RT_EOK)
    {
        rt_kprintf("[AT RX] (OK):\r\n%s\r\n", resp);
    }
    else if (err == -RT_ETIMEOUT)
    {
        rt_kprintf("[AT RX] (TIMEOUT):\r\n%s\r\n", resp);
        rt_kprintf("[AT] Result unknown; command was not resent. Wait for the final response or use ntn_reset.\r\n");
    }
    else
    {
        rt_kprintf("[AT RX] (ERROR %d):\r\n%s\r\n", err, resp);
    }

    return 0;
}
MSH_CMD_EXPORT(ntn_at, execute raw AT command on MS150 modem);

static int ntn_bridge(int argc, char **argv)
{
    if (argc < 2)
    {
        rt_kprintf("Usage: ntn_bridge <on|off>\r\n");
        rt_kprintf("Current state: %s\r\n", _bridge_active ? "ON" : "OFF");
        return -1;
    }

    if (rt_strcmp(argv[1], "on") == 0)
    {
        ntn_bridge_set(RT_TRUE);
    }
    else if (rt_strcmp(argv[1], "off") == 0)
    {
        ntn_bridge_set(RT_FALSE);
    }
    else
    {
        rt_kprintf("Unknown parameter: %s, use 'on' or 'off'\r\n", argv[1]);
        return -1;
    }

    return 0;
}
MSH_CMD_EXPORT(ntn_bridge, toggle PC RS232 <-> NTN MS150 transparent bridge);

static int ntn_power(int argc, char **argv)
{
    if (argc < 2)
    {
        rt_kprintf("Usage: ntn_power <on|off>\r\n");
        return -1;
    }

    if (rt_strcmp(argv[1], "on") == 0)
    {
        ntn_power_set(RT_TRUE);
        rt_kprintf("NTN modem & PA power ENABLED\r\n");
    }
    else if (rt_strcmp(argv[1], "off") == 0)
    {
        ntn_power_set(RT_FALSE);
        rt_kprintf("NTN modem & PA power DISABLED\r\n");
    }
    else
    {
        rt_kprintf("Unknown parameter: %s, use 'on' or 'off'\r\n", argv[1]);
        return -1;
    }

    return 0;
}
MSH_CMD_EXPORT(ntn_power, control MS150 modem power supply);

static int ntn_reset_cmd(int argc, char **argv)
{
    rt_kprintf("Triggering MS150 NTN hardware reset (PA8 high pulse 200ms)...\r\n");
    ntn_reset(200);
    rt_kprintf("Reset complete.\r\n");
    return 0;
}
MSH_CMD_EXPORT_ALIAS(ntn_reset_cmd, ntn_reset, hardware reset MS150 modem);

static int ntn_loc_sync(int argc, char **argv)
{
    return (int)ntn_sync_gnss_location();
}
MSH_CMD_EXPORT(ntn_loc_sync, synchronize current GNSS location to MS150);

static int ntn_udp_send(int argc, char **argv)
{
    if (argc < 2)
    {
        rt_kprintf("Usage: ntn_udp_send <hex_payload> [socket_id]\r\n");
        rt_kprintf("Example: ntn_udp_send 0031323334 1\r\n");
        return -1;
    }

    rt_uint8_t sock = 1;
    if (argc >= 3)
    {
        sock = (rt_uint8_t)atoi(argv[2]);
    }

    rt_err_t err = ntn_send_udp_hex(sock, argv[1]);
    rt_kprintf("ntn_send_udp_hex returned: %d\r\n", err);
    return (int)err;
}
MSH_CMD_EXPORT(ntn_udp_send, send hex payload via UDP socket over satellite);

#endif /* RT_USING_FINSH */
