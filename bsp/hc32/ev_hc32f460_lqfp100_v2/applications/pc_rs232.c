/*
 * Copyright (c) 2026, youyoutech.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-10-13     Stephen      First version: PC RS232 Driver with idle frame detection
 */

#include "pc_rs232.h"
#include "param_manager.h"
#include "ntn_upgrade.h"
#include "board.h"
#include "drv_usart.h"
#include <stdlib.h>
#include "task_wdt.h"

#define DBG_TAG "pc.rs232"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

/* This thread also executes local AT commands and synchronous NV saves.
 * ARMCC reports >2 KB for mode-0 saves and >5 KB through the mode-1
 * maintenance callback (including its response buffer). Reserve headroom
 * for indirect FAL/SFUD/SPI calls and the RTOS context frame.
 */
#define RS232_THREAD_STACK_SZ   8192
#define RS232_THREAD_PRIO       9

static rt_device_t            _serial_dev       = RT_NULL;
static struct rt_semaphore    _sem_rx;
static struct rt_mutex        _mutex_tx;
static struct rt_mutex        _mutex_hw_op;
static rt_thread_t            _rx_thread        = RT_NULL;

static rt_uint8_t             _rx_frame_buf[RS232_RX_FRAME_MAX_SZ];
static pc_rs232_rx_handler_t  _rx_handler       = RT_NULL;
static pc_rs232_handoff_handler_t _handoff_handler = RT_NULL;
static rt_bool_t              _loopback_enabled = RT_FALSE;
static rt_bool_t              _inited           = RT_FALSE;

static rt_uint32_t            _current_baud     = RS232_DEFAULT_BAUDRATE;
static volatile rt_uint32_t   _rx_flush_gen     = 0;
static volatile rt_uint32_t   _rx_activity_seq  = 0;
static volatile rt_uint8_t    _rx_stage_busy    = 0;
static volatile rt_uint32_t   _stat_rx_frames   = 0;
static volatile rt_uint32_t   _stat_rx_bytes    = 0;
static volatile rt_uint32_t   _stat_tx_frames   = 0;
static volatile rt_uint32_t   _stat_tx_bytes    = 0;
static volatile rt_uint32_t   _stat_max_tx_ms   = 0;
static volatile rt_uint32_t   _stat_max_hb_ms   = 0;
static volatile rt_tick_t     _last_hb_tick     = 0;
static volatile rt_tick_t     _last_activity_tick;

static void rs232_heartbeat(void)
{
    rt_tick_t now = rt_tick_get();
    if (_last_hb_tick != 0U)
    {
        rt_uint32_t gap_ms = (rt_uint32_t)(((rt_uint64_t)(now - _last_hb_tick) * 1000U) / RT_TICK_PER_SECOND);
        if (gap_ms > _stat_max_hb_ms)
        {
            _stat_max_hb_ms = gap_ms;
        }
    }
    _last_hb_tick = now;
    task_wdt_heartbeat_by_name("rs232");
}

static void rs232_dispatch_chunk(rt_size_t frame_len)
{
    if (frame_len == 0U)
    {
        return;
    }

    _stat_rx_frames++;
    _stat_rx_bytes += frame_len;
    _last_activity_tick = rt_tick_get();
    if (_loopback_enabled)
    {
        rt_tick_t tx_t0 = rt_tick_get();
        pc_rs232_send(_rx_frame_buf, frame_len);
        rt_uint32_t tx_ms = (rt_uint32_t)(((rt_uint64_t)(rt_tick_get() - tx_t0) * 1000U) / RT_TICK_PER_SECOND);
        if (tx_ms > _stat_max_tx_ms)
        {
            _stat_max_tx_ms = tx_ms;
        }
    }
    if (_rx_handler != RT_NULL)
    {
        _rx_handler(_rx_frame_buf, frame_len);
    }
}

/**
 * @brief Serial RX interrupt indication callback
 */
static rt_err_t rs232_rx_ind(rt_device_t dev, rt_size_t size)
{
    RT_UNUSED(dev);
    RT_UNUSED(size);

    _rx_activity_seq++;
    /* Release semaphore to wake up RX frame assembling thread */
    rt_sem_release(&_sem_rx);
    return RT_EOK;
}

/**
 * @brief Receiver thread with inter-character idle timeout framing
 */
static void rs232_rx_thread_entry(void *parameter)
{
    rt_uint32_t last_flush_gen = _rx_flush_gen;
    RT_UNUSED(parameter);

    while (1)
    {
        /* Block until the first byte of a new frame arrives or 5s heartbeat timeout */
        if (rt_sem_take(&_sem_rx, rt_tick_from_millisecond(5000)) != RT_EOK)
        {
            rs232_heartbeat();
            if (_handoff_handler != RT_NULL)
            {
                _rx_stage_busy = 0U;
                _handoff_handler();
            }
            continue;
        }
        rs232_heartbeat();
        _rx_stage_busy = 1U;

        /* Single atomic generation snapshot drives comparison, reset, and read baseline. */
        rt_uint32_t flush_gen = _rx_flush_gen;
        if (flush_gen != last_flush_gen)
        {
            last_flush_gen = flush_gen;
            ntn_upgrade_pc_reset_rx();
        }

        rt_size_t frame_len = 0;
        rt_uint32_t batch_chunks = 0U;

        while (1)
        {
            rt_size_t n;
            /* Drain available bytes in bounded batches so sustained overload never starves WDT/peers. */
            while ((n = rt_device_read(_serial_dev, 0,
                                       &_rx_frame_buf[frame_len],
                                       sizeof(_rx_frame_buf) - frame_len)) > 0U)
            {
                rt_uint32_t cur_gen = _rx_flush_gen;
                if (cur_gen != flush_gen)
                {
                    frame_len = 0U;
                    flush_gen = cur_gen;
                    last_flush_gen = cur_gen;
                    ntn_upgrade_pc_reset_rx();
                    continue;
                }
                frame_len += n;
                _rx_activity_seq++;
                if (frame_len == sizeof(_rx_frame_buf))
                {
                    if (_rx_flush_gen != flush_gen)
                    {
                        frame_len = 0U;
                        flush_gen = _rx_flush_gen;
                        last_flush_gen = flush_gen;
                        ntn_upgrade_pc_reset_rx();
                        continue;
                    }
                    rs232_dispatch_chunk(frame_len);
                    frame_len = 0U;
                    rs232_heartbeat();
                    if (++batch_chunks >= 4U)
                    {
                        break;
                    }
                }
            }

            if (batch_chunks >= 4U)
            {
                /* Sleep 5 ms so lower-priority peers (ble/ntn/gnss/raw_tx/ntnupg/idle)
                 * and their task_wdt heartbeats always run under sustained RS232 overload.
                 * At 256000 bps, 5 ms = ~128 B (~3% of the 4096 B DMA2 ring). */
                rt_sem_release(&_sem_rx);
                rt_thread_mdelay(5U);
                break;
            }

            /* Length-prefixed binary NUPG frames do not use 20 ms idle framing. */
            if (ntn_upgrade_pc_active())
            {
                break;
            }

            /* Wait for next incoming byte with idle timeout (20ms) */
            if (rt_sem_take(&_sem_rx, rt_tick_from_millisecond(RS232_IDLE_TIMEOUT_MS)) != RT_EOK)
            {
                /* Idle timeout expired! Inter-character gap reached -> Frame complete! */
                break;
            }
            {
                rt_uint32_t cur_gen = _rx_flush_gen;
                if (cur_gen != flush_gen)
                {
                    frame_len = 0U;
                    flush_gen = cur_gen;
                    last_flush_gen = cur_gen;
                    ntn_upgrade_pc_reset_rx();
                }
            }
        }

        {
            rt_uint32_t cur_gen = _rx_flush_gen;
            if (cur_gen != flush_gen)
            {
                frame_len = 0U;
                last_flush_gen = cur_gen;
                ntn_upgrade_pc_reset_rx();
            }
        }
        if (frame_len > 0)
        {
            rs232_dispatch_chunk(frame_len);
            rs232_heartbeat();
        }
        /* Sole switch-commit handoff boundary on rs232_rx (including 0-byte software wakeups). */
        _rx_stage_busy = 0U;
        if (_handoff_handler != RT_NULL)
        {
            _handoff_handler();
        }
    }
}

#ifdef BSP_UART1_RX_USING_DMA
#define RS232_RX_OPEN_FLAG  RT_DEVICE_FLAG_DMA_RX
#else
#define RS232_RX_OPEN_FLAG  RT_DEVICE_FLAG_INT_RX
#endif

static void pc_rs232_on_dma_ovf(void)
{
    /* Discard any partial AT/NUPG frame immediately after a DMA ring overflow/reset. */
    _rx_flush_gen++;
    if (_inited)
    {
        rt_sem_release(&_sem_rx);
    }
}

/**
 * @brief Initialize PC RS232 serial interface (19200 8N1, idle timeout framing)
 */
int pc_rs232_init(void)
{
    struct serial_configure cfg = RT_SERIAL_CONFIG_DEFAULT;

    if (_inited)
    {
        return RT_EOK;
    }

    LOG_I("Initializing PC RS232 interface on %s (PA0-RX, PA1-TX)...", RS232_UART_NAME);

    /* 1. Find device */
    _serial_dev = rt_device_find(RS232_UART_NAME);
    if (!_serial_dev)
    {
        LOG_E("Cannot find serial device: %s", RS232_UART_NAME);
        return -RT_ERROR;
    }

    /* 2. Apply the validated schema-3 saved baudrate, otherwise safe default.
     * Keep _current_baud = 0 until open() confirms RX is genuinely active. */
    _current_baud = 0U;
    cfg.baud_rate = param_get_rs232_baud();
    cfg.data_bits = DATA_BITS_8;
    cfg.stop_bits = STOP_BITS_1;
    cfg.parity    = PARITY_NONE;
    _last_activity_tick = rt_tick_get();

    /* 3. Config + open with bounded quarantine cleanup retry in the same init call. */
    {
        rt_err_t open_ret = -RT_ERROR;
        rt_uint32_t attempt;
        for (attempt = 0U; attempt < 2U; attempt++)
        {
            rt_err_t cfg_ret = rt_device_control(_serial_dev, RT_DEVICE_CTRL_CONFIG, &cfg);
            if (cfg_ret != RT_EOK)
            {
                if (cfg_ret == -RT_EBUSY && attempt == 0U && rt_device_close(_serial_dev) == RT_EOK)
                {
                    continue;
                }
                LOG_E("Failed to configure %s parameters (ret=%d)", RS232_UART_NAME, cfg_ret);
                return cfg_ret;
            }
            open_ret = rt_device_open(_serial_dev, RT_DEVICE_OFLAG_RDWR | RS232_RX_OPEN_FLAG);
            if (open_ret == RT_EOK)
            {
#ifdef BSP_UART1_RX_USING_DMA
                hc32_uart_rx_diag_t chk;
                if (!hc32_uart_get_rx_diag(RS232_UART_NAME, &chk) || !chk.dma_active || chk.dma_quarantined)
                {
                    open_ret = -RT_ERROR;
                    if (rt_device_close(_serial_dev) == RT_EOK && attempt == 0U)
                    {
                        continue;
                    }
                    LOG_E("PC RS232 DMA RX not active after open");
                    return open_ret;
                }
#endif
                break;
            }
            if (open_ret == -RT_EBUSY)
            {
                if (rt_device_close(_serial_dev) == RT_EOK && attempt == 0U)
                {
                    continue;
                }
            }
            LOG_E("Failed to open %s (flag=0x%x, ret=%d)", RS232_UART_NAME, (unsigned int)RS232_RX_OPEN_FLAG, open_ret);
            return open_ret;
        }
        if (open_ret != RT_EOK)
        {
            return open_ret;
        }
    }
    hc32_uart_register_ovf_cb(RS232_UART_NAME, pc_rs232_on_dma_ovf);

    /* 4. Initialize synchronization primitives */
    rt_sem_init(&_sem_rx, "s232_rx", 0, RT_IPC_FLAG_PRIO);
    rt_mutex_init(&_mutex_tx, "m232_tx", RT_IPC_FLAG_PRIO);
    rt_mutex_init(&_mutex_hw_op, "m232_hw", RT_IPC_FLAG_PRIO);

    /* 5. Set receive indication callback */
    rt_device_set_rx_indicate(_serial_dev, rs232_rx_ind);

    /* 6. Create receiver and idle-timeout framing thread */
    _rx_thread = rt_thread_create("rs232_rx",
                                  rs232_rx_thread_entry,
                                  RT_NULL,
                                  RS232_THREAD_STACK_SZ,
                                  RS232_THREAD_PRIO,
                                  10);
    if (!_rx_thread)
    {
        rt_err_t close_ret;

        LOG_E("Failed to create rs232_rx thread");
        rt_device_set_rx_indicate(_serial_dev, RT_NULL);
        hc32_uart_register_ovf_cb(RS232_UART_NAME, RT_NULL);
        close_ret = rt_device_close(_serial_dev);
        rt_sem_detach(&_sem_rx);
        rt_mutex_detach(&_mutex_tx);
        rt_mutex_detach(&_mutex_hw_op);
        _current_baud = 0U;
        _inited = RT_FALSE;
        return (close_ret == -RT_EBUSY) ? -RT_EBUSY : -RT_ERROR;
    }
    rt_thread_startup(_rx_thread);

    _current_baud = cfg.baud_rate;
    _inited = RT_TRUE;
    LOG_I("PC RS232 ready: %u/8N1, driver chunk idle: %dms",
          _current_baud, RS232_IDLE_TIMEOUT_MS);

    return RT_EOK;
}
INIT_ENV_EXPORT(pc_rs232_init);

/**
 * @brief Register upper-layer frame receive callback
 */
void pc_rs232_set_rx_handler(pc_rs232_rx_handler_t handler)
{
    _rx_handler = handler;
}

void pc_rs232_set_handoff_handler(pc_rs232_handoff_handler_t handler)
{
    _handoff_handler = handler;
}

void pc_rs232_request_handoff_wakeup(void)
{
    if (_inited)
    {
        /* Wake rs232_rx without touching _rx_activity_seq or discarding RX data. */
        rt_sem_release(&_sem_rx);
    }
}

rt_bool_t pc_rs232_get_rx_drain_state(pc_rs232_rx_drain_t *out)
{
    hc32_uart_rx_live_t live;
    if (out == RT_NULL)
    {
        return RT_FALSE;
    }
    rt_memset(out, 0, sizeof(*out));
    if (!_inited || _serial_dev == RT_NULL)
    {
        return RT_FALSE;
    }
    if (!hc32_uart_get_rx_live_state(RS232_UART_NAME, &live) || !live.valid)
    {
        return RT_FALSE;
    }
    out->hw_pos = live.hw_pos;
    out->last_published_pos = live.last_published_pos;
    out->sw_fifo_len = live.sw_fifo_len;
    out->sr_rxne = live.sr_rxne;
    out->rx_stage_busy = _rx_stage_busy;
    out->rx_activity_seq = _rx_activity_seq;
    out->valid = 1U;
    return RT_TRUE;
}

/**
 * @brief Send raw buffer to PC over RS232
 */
rt_size_t pc_rs232_send(const void *buf, rt_size_t len)
{
    rt_size_t sent = 0;

    if (!_inited || !_serial_dev || !buf || len == 0)
    {
        return 0;
    }

    if (rt_mutex_take(&_mutex_tx, rt_tick_from_millisecond(500U)) == RT_EOK)
    {
        const rt_uint8_t *bytes = (const rt_uint8_t *)buf;
        if (len > 2U && bytes[0] == '\r' && bytes[1] == '\n' && bytes[2] == '+')
        {
            rt_size_t head = rt_device_write(_serial_dev, 0, bytes, 2U);
            (void)pc_rs232_wait_tx_complete(20U);
            rt_thread_mdelay(1U);
            sent = head + rt_device_write(_serial_dev, 0, bytes + 2U, len - 2U);
        }
        else
        {
            sent = rt_device_write(_serial_dev, 0, buf, len);
        }
        if (sent > 0)
        {
            _last_activity_tick = rt_tick_get();
            _stat_tx_frames++;
            _stat_tx_bytes += sent;
        }
        rt_mutex_release(&_mutex_tx);
    }

    return sent;
}

/**
 * @brief Send null-terminated string to PC over RS232
 */
rt_size_t pc_rs232_send_str(const char *str)
{
    if (!str)
    {
        return 0;
    }
    return pc_rs232_send(str, rt_strlen(str));
}

static rt_err_t pc_rs232_set_baudrate_locked(rt_uint32_t baud_rate)
{
    static rt_bool_t s_reopen_needed = RT_FALSE;
    struct serial_configure cfg = RT_SERIAL_CONFIG_DEFAULT;

    if (!_inited || !_serial_dev || !param_baud_is_valid(baud_rate))
    {
        return -RT_ERROR;
    }

    cfg.baud_rate = baud_rate;
    cfg.data_bits = DATA_BITS_8;
    cfg.stop_bits = STOP_BITS_1;
    cfg.parity    = PARITY_NONE;

    /* Only use in-place reconfigure while the serial device remains open and healthy.
     * Once quarantined or closed for recovery, complete cleanup -> config -> open -> rx_ready
     * within this single call so the first recoverable request succeeds immediately. */
    if (!s_reopen_needed)
    {
        if (rt_device_control(_serial_dev, RT_DEVICE_CTRL_CONFIG, &cfg) == RT_EOK)
        {
#ifdef BSP_UART1_RX_USING_DMA
            hc32_uart_rx_diag_t chk;
            if (!hc32_uart_get_rx_diag(RS232_UART_NAME, &chk) || !chk.dma_active || chk.dma_quarantined)
            {
                LOG_E("PC RS232 DMA RX not active after reconfigure to %u bps; falling back to reopen", baud_rate);
            }
            else
            {
                _current_baud = baud_rate;
                LOG_I("PC RS232 baudrate updated to: %u bps", baud_rate);
                return RT_EOK;
            }
#else
            _current_baud = baud_rate;
            LOG_I("PC RS232 baudrate updated to: %u bps", baud_rate);
            return RT_EOK;
#endif
        }
        /* Do not proceed to reopen fallback unless close confirmed DMA RX stopped safely. */
        if (rt_device_close(_serial_dev) != RT_EOK)
        {
            s_reopen_needed = RT_TRUE;
            LOG_E("PC RS232 close failed during baudrate recovery (%u bps); keeping ownership", baud_rate);
            return -RT_EBUSY;
        }
        s_reopen_needed = RT_TRUE;
    }
    else if ((_serial_dev->open_flag & (RT_DEVICE_OFLAG_QUARANTINE | RT_DEVICE_OFLAG_OPEN)) != 0U)
    {
        /* Prior failure left device quarantined or open: confirm stop/cleanup BEFORE config/open. */
        if (rt_device_close(_serial_dev) != RT_EOK)
        {
            LOG_E("PC RS232 quarantine cleanup failed before reopen (%u bps)", baud_rate);
            return -RT_EBUSY;
        }
    }

    {
        rt_err_t cfg_ret = rt_device_control(_serial_dev, RT_DEVICE_CTRL_CONFIG, &cfg);
        rt_err_t open_ret = (cfg_ret == RT_EOK)
                            ? rt_device_open(_serial_dev, RT_DEVICE_OFLAG_RDWR | RS232_RX_OPEN_FLAG)
                            : cfg_ret;
        if (open_ret == RT_EOK)
        {
#ifdef BSP_UART1_RX_USING_DMA
            hc32_uart_rx_diag_t chk;
            if (!hc32_uart_get_rx_diag(RS232_UART_NAME, &chk) || !chk.dma_active || chk.dma_quarantined)
            {
                (void)rt_device_close(_serial_dev);
                s_reopen_needed = RT_TRUE;
                LOG_E("PC RS232 DMA RX not active after reopen at %u bps", baud_rate);
                return -RT_ERROR;
            }
#endif
            hc32_uart_register_ovf_cb(RS232_UART_NAME, pc_rs232_on_dma_ovf);
            rt_device_set_rx_indicate(_serial_dev, rs232_rx_ind);
            s_reopen_needed = RT_FALSE;
            _current_baud = baud_rate;
            LOG_W("PC RS232 recovered baudrate %u bps via DeInit cycle", baud_rate);
            return RT_EOK;
        }
        /* Retry cleanup if reopen left the device quarantined with DMA stop unconfirmed. */
        if (open_ret == -RT_EBUSY)
        {
            (void)rt_device_close(_serial_dev);
        }
        s_reopen_needed = RT_TRUE;
        LOG_E("Failed to update baudrate to %u bps (ret=%d)", baud_rate, open_ret);
        return (open_ret == -RT_EBUSY) ? -RT_EBUSY : -RT_ERROR;
    }
}

/**
 * @brief Set RS232 baudrate dynamically
 */
rt_err_t pc_rs232_set_baudrate(rt_uint32_t baud_rate)
{
    rt_err_t result;

    if (!_inited || !_serial_dev || !param_baud_is_valid(baud_rate))
    {
        return -RT_ERROR;
    }
    if (rt_mutex_take(&_mutex_hw_op, rt_tick_from_millisecond(2000U)) != RT_EOK)
    {
        return -RT_EBUSY;
    }
    if (rt_mutex_take(&_mutex_tx, rt_tick_from_millisecond(500U)) != RT_EOK)
    {
        rt_mutex_release(&_mutex_hw_op);
        return -RT_EBUSY;
    }
    result = pc_rs232_set_baudrate_locked(baud_rate);
    rt_mutex_release(&_mutex_tx);
    rt_mutex_release(&_mutex_hw_op);
    return result;
}

void pc_rs232_flush_rx(void)
{
    rt_uint8_t discard[64];
    rt_uint32_t cap;

    if (!_inited || !_serial_dev)
    {
        return;
    }
    _rx_flush_gen++;
    for (cap = 0U; cap < 64U && rt_device_read(_serial_dev, 0, discard, sizeof(discard)) > 0U; cap++)
    {
    }
    /* Latch any pending FE/PE/ORE before clearing status flags so errors are never masked. */
    hc32_uart_latch_rx_err(RS232_UART_NAME);
    for (cap = 0U; cap < 64U && rt_sem_trytake(&_sem_rx) == RT_EOK; cap++)
    {
    }
}

rt_err_t pc_rs232_send_and_reconfig_guarded(const void *buf, rt_size_t len,
                                            rt_uint32_t new_baud, rt_uint32_t orig_baud,
                                            rt_uint32_t tx_wait_ms,
                                            pc_rs232_reconfig_guard_t pre_switch_guard,
                                            void *guard_ctx,
                                            rt_bool_t *out_written, rt_bool_t *out_reconfigured,
                                            rt_bool_t *out_reconfig_attempted, rt_bool_t *out_reverted)
{
    rt_err_t result = RT_EOK;
    rt_size_t sent = 0;

    if (out_written) *out_written = RT_FALSE;
    if (out_reconfigured) *out_reconfigured = RT_FALSE;
    if (out_reconfig_attempted) *out_reconfig_attempted = RT_FALSE;
    if (out_reverted) *out_reverted = RT_FALSE;
    if (!_inited || !_serial_dev || !param_baud_is_valid(new_baud))
    {
        return -RT_EINVAL;
    }
    if (rt_mutex_take(&_mutex_hw_op, rt_tick_from_millisecond(200U)) != RT_EOK)
    {
        return -RT_EBUSY;
    }
    if (rt_mutex_take(&_mutex_tx, rt_tick_from_millisecond(500U)) != RT_EOK)
    {
        rt_mutex_release(&_mutex_hw_op);
        return -RT_EBUSY;
    }

    if (pre_switch_guard != RT_NULL && !pre_switch_guard(guard_ctx))
    {
        rt_mutex_release(&_mutex_tx);
        rt_mutex_release(&_mutex_hw_op);
        return -RT_ETIMEOUT;
    }

    if (buf != RT_NULL && len > 0U)
    {
        const rt_uint8_t *bytes = (const rt_uint8_t *)buf;
        if (len > 2U && bytes[0] == '\r' && bytes[1] == '\n' && bytes[2] == '+')
        {
            volatile rt_uint32_t idle_spin;
            rt_size_t head = rt_device_write(_serial_dev, 0, bytes, 2U);
            (void)pc_rs232_wait_tx_complete(20U);
            for (idle_spin = 0U; idle_spin < 45000U; ++idle_spin)
            {
            }
            sent = head + rt_device_write(_serial_dev, 0, bytes + 2U, len - 2U);
        }
        else
        {
            sent = rt_device_write(_serial_dev, 0, buf, len);
        }
        if (sent > 0U)
        {
            _last_activity_tick = rt_tick_get();
            _stat_tx_frames++;
            _stat_tx_bytes += sent;
        }
        if (sent != len)
        {
            result = -RT_EIO;
        }
        else
        {
            if (out_written) *out_written = RT_TRUE;
            if (!pc_rs232_wait_tx_complete(tx_wait_ms > 0U ? tx_wait_ms : 200U))
            {
                result = -RT_ETIMEOUT;
            }
        }
    }

    if (result == RT_EOK)
    {
        rt_thread_mdelay(2U);
        pc_rs232_flush_rx();
        if (pre_switch_guard != RT_NULL && !pre_switch_guard(guard_ctx))
        {
            result = -RT_ETIMEOUT;
        }
        else
        {
            if (out_reconfig_attempted) *out_reconfig_attempted = RT_TRUE;
            if (pc_rs232_set_baudrate_locked(new_baud) == RT_EOK)
            {
                pc_rs232_flush_rx();
                if (out_reconfigured) *out_reconfigured = RT_TRUE;
            }
            else
            {
                result = -RT_ERROR;
                if (param_baud_is_valid(orig_baud) && orig_baud != new_baud)
                {
                    if (pc_rs232_set_baudrate_locked(orig_baud) == RT_EOK)
                    {
                        pc_rs232_flush_rx();
                        if (out_reverted) *out_reverted = RT_TRUE;
                    }
                }
            }
        }
    }

    rt_mutex_release(&_mutex_tx);
    rt_mutex_release(&_mutex_hw_op);
    return result;
}

rt_err_t pc_rs232_send_and_reconfig_ex(const void *buf, rt_size_t len,
                                       rt_uint32_t new_baud, rt_uint32_t orig_baud,
                                       rt_uint32_t tx_wait_ms,
                                       rt_bool_t *out_written, rt_bool_t *out_reconfigured,
                                       rt_bool_t *out_reconfig_attempted, rt_bool_t *out_reverted)
{
    return pc_rs232_send_and_reconfig_guarded(buf, len, new_baud, orig_baud, tx_wait_ms,
                                              RT_NULL, RT_NULL, out_written, out_reconfigured,
                                              out_reconfig_attempted, out_reverted);
}

rt_err_t pc_rs232_send_and_reconfig(const void *buf, rt_size_t len,
                                    rt_uint32_t new_baud, rt_uint32_t tx_wait_ms,
                                    rt_bool_t *out_written, rt_bool_t *out_reconfigured)
{
    return pc_rs232_send_and_reconfig_ex(buf, len, new_baud, 0U, tx_wait_ms,
                                         out_written, out_reconfigured, RT_NULL, RT_NULL);
}

rt_uint32_t pc_rs232_get_baudrate(void)
{
    return _current_baud;
}

rt_bool_t pc_rs232_is_idle(rt_uint32_t quiet_ms)
{
    return ((rt_tick_get() - _last_activity_tick) >=
            rt_tick_from_millisecond(quiet_ms)) ? RT_TRUE : RT_FALSE;
}

rt_bool_t pc_rs232_wait_tx_complete(rt_uint32_t timeout_ms)
{
    rt_tick_t start;
    unsigned int spin;

    if (!_inited || !_serial_dev)
    {
        return RT_FALSE;
    }
    for (spin = 0U; spin < 8000U; ++spin)
    {
        if (USART_GetStatus(CM_USART1, USART_FLAG_TX_CPLT) == SET)
        {
            return RT_TRUE;
        }
    }
    start = rt_tick_get();
    while (USART_GetStatus(CM_USART1, USART_FLAG_TX_CPLT) == RESET)
    {
        if ((rt_tick_get() - start) >= rt_tick_from_millisecond(timeout_ms))
        {
            return RT_FALSE;
        }
        rt_thread_mdelay(1);
    }
    return RT_TRUE;
}

void pc_rs232_set_loopback(rt_bool_t enable)
{
    _loopback_enabled = enable;
    LOG_I("PC RS232 loopback echo mode: %s", enable ? "ENABLED" : "DISABLED");
}

rt_bool_t pc_rs232_is_rx_ready(void)
{
    if (!_inited || _serial_dev == RT_NULL)
    {
        return RT_FALSE;
    }
    if (!(_serial_dev->open_flag & RT_DEVICE_OFLAG_OPEN) ||
        (_serial_dev->open_flag & RT_DEVICE_OFLAG_QUARANTINE))
    {
        return RT_FALSE;
    }
#ifdef BSP_UART1_RX_USING_DMA
    {
        hc32_uart_rx_diag_t raw;
        if (!hc32_uart_get_rx_diag(RS232_UART_NAME, &raw) ||
            !raw.dma_active || raw.dma_quarantined)
        {
            return RT_FALSE;
        }
    }
#endif
    return RT_TRUE;
}

rt_bool_t pc_rs232_get_rx_diag(pc_rs232_rx_diag_t *out)
{
    hc32_uart_rx_diag_t raw;
    rt_uint32_t attempt;

    if (out == RT_NULL)
    {
        return RT_FALSE;
    }
    rt_memset(out, 0, sizeof(*out));
    for (attempt = 0U; attempt < 3U; attempt++)
    {
        rt_bool_t inited_before = _inited;
        rt_device_t dev_before = _serial_dev;
        rt_uint16_t flag_before = (dev_before != RT_NULL) ? dev_before->open_flag : 0U;
        rt_bool_t got = hc32_uart_get_rx_diag(RS232_UART_NAME, &raw);
        rt_bool_t inited_after = _inited;
        rt_device_t dev_after = _serial_dev;
        rt_uint16_t flag_after = (dev_after != RT_NULL) ? dev_after->open_flag : 0U;

        if (!got)
        {
            out->valid = RT_FALSE;
            return RT_FALSE;
        }
        /* Re-sample if device flags or init state shifted while capturing driver snapshot. */
        if (inited_before != inited_after || dev_before != dev_after || flag_before != flag_after)
        {
            continue;
        }
        out->fe = raw.fe;
        out->pe = raw.pe;
        out->ore = raw.ore;
        out->dma_ovf = raw.dma_ovf;
        out->dma_err = raw.dma_req_err + raw.dma_trn_err + raw.dma_cursor_err;
        out->dma_op_fail = raw.dma_op_fail;
        out->published = raw.published;
        out->max_backlog = raw.max_backlog;
        out->epoch = raw.epoch;
        out->dma_active = raw.dma_active;
        out->dma_quarantined = raw.dma_quarantined;
#ifdef BSP_UART1_RX_USING_DMA
        out->rx_ready = (inited_after && dev_after != RT_NULL &&
                         (flag_after & RT_DEVICE_OFLAG_OPEN) &&
                         !(flag_after & RT_DEVICE_OFLAG_QUARANTINE) &&
                         raw.dma_active && !raw.dma_quarantined)
                        ? RT_TRUE : RT_FALSE;
#else
        out->rx_ready = (inited_after && dev_after != RT_NULL &&
                         (flag_after & RT_DEVICE_OFLAG_OPEN) &&
                         !(flag_after & RT_DEVICE_OFLAG_QUARANTINE))
                        ? RT_TRUE : RT_FALSE;
#endif
        out->total = out->fe + out->pe + out->ore + out->dma_ovf + out->dma_err;
        out->valid = RT_TRUE;
        return RT_TRUE;
    }
    out->valid = RT_FALSE;
    out->rx_ready = RT_FALSE;
    return RT_FALSE;
}

rt_bool_t pc_rs232_get_rx_err_counts(pc_rs232_rx_err_counts_t *out)
{
    pc_rs232_rx_diag_t diag;

    if (out == RT_NULL)
    {
        return RT_FALSE;
    }
    if (!pc_rs232_get_rx_diag(&diag))
    {
        out->fe = 0U;
        out->pe = 0U;
        out->ore = 0U;
        out->total = 0U;
        return RT_FALSE;
    }
    out->fe = diag.fe;
    out->pe = diag.pe;
    out->ore = diag.ore;
    out->total = diag.total;
    return RT_TRUE;
}

/* ==================== FinSH / MSH Commands ==================== */

#if defined(RT_USING_FINSH)

static int rs232_status(int argc, char **argv)
{
    RT_UNUSED(argc);
    RT_UNUSED(argv);

    rt_kprintf("\r\n+-------------------------------------------------------------+\r\n");
    rt_kprintf("|              PC RS232 Serial Port (uart1) Status            |\r\n");
    rt_kprintf("+-----------------------------------+-------------------------+\r\n");
    rt_kprintf("| Parameter / Item                  | Current Value           |\r\n");
    rt_kprintf("+-----------------------------------+-------------------------+\r\n");
    rt_kprintf("| Device Name                       | %-23s |\r\n", RS232_UART_NAME);
    rt_kprintf("| Hardware Pins                     | PA0(RX), PA1(TX)        |\r\n");
    rt_kprintf("| Baudrate & Format                 | %u bps, 8N1        |\r\n", _current_baud);
    rt_kprintf("| Framing Mechanism                 | Inter-char Idle (%d ms)  |\r\n", RS232_IDLE_TIMEOUT_MS);
    rt_kprintf("| Loopback Echo Test Mode           | %-23s |\r\n", _loopback_enabled ? "ENABLED" : "DISABLED");
    rt_kprintf("| Rx Frames Count                   | %-23u |\r\n", _stat_rx_frames);
    rt_kprintf("| Rx Bytes Count                    | %-23u |\r\n", _stat_rx_bytes);
    rt_kprintf("| Tx Frames Count                   | %-23u |\r\n", _stat_tx_frames);
    rt_kprintf("| Tx Bytes Count                    | %-23u |\r\n", _stat_tx_bytes);
    rt_kprintf("+-----------------------------------+-------------------------+\r\n\r\n");

    return 0;
}
MSH_CMD_EXPORT(rs232_status, display PC RS232 uart1 status and statistics);

static int rs232_send(int argc, char **argv)
{
    if (argc < 2)
    {
        rt_kprintf("Usage: rs232_send <message_string>\r\n");
        return -1;
    }

    rt_size_t len = rt_strlen(argv[1]);
    rt_size_t sent = pc_rs232_send(argv[1], len);
    /* Also send CRLF */
    pc_rs232_send("\r\n", 2);

    rt_kprintf("[RS232] Sent %d bytes to PC: \"%s\"\r\n", sent, argv[1]);
    return 0;
}
MSH_CMD_EXPORT(rs232_send, send a test string to PC over RS232 uart1);

static int rs232_baud(int argc, char **argv)
{
    if (argc < 2)
    {
        rt_kprintf("Usage: rs232_baud <9600|19200|38400|57600|115200|128000|256000>\r\n");
        return -1;
    }

    rt_uint32_t baud = (rt_uint32_t)atoi(argv[1]);
    if (!param_baud_is_valid(baud))
    {
        rt_kprintf("Invalid baudrate: %s\r\n", argv[1]);
        return -1;
    }

    if (pc_rs232_set_baudrate(baud) == RT_EOK)
    {
        rt_kprintf("[RS232] Baudrate set to %u bps successfully\r\n", baud);
    }
    else
    {
        rt_kprintf("[RS232] Failed to set baudrate to %u bps\r\n", baud);
    }

    return 0;
}
MSH_CMD_EXPORT(rs232_baud, dynamically set PC RS232 uart1 baudrate);

static int rs232_echo(int argc, char **argv)
{
    if (argc < 2)
    {
        rt_kprintf("Usage: rs232_echo <on|off>\r\n");
        return -1;
    }

    if (rt_strcmp(argv[1], "on") == 0)
    {
        pc_rs232_set_loopback(RT_TRUE);
        rt_kprintf("[RS232] Loopback echo mode enabled. PC data will be reflected back.\r\n");
    }
    else if (rt_strcmp(argv[1], "off") == 0)
    {
        pc_rs232_set_loopback(RT_FALSE);
        rt_kprintf("[RS232] Loopback echo mode disabled.\r\n");
    }
    else
    {
        rt_kprintf("Unknown parameter: %s, use 'on' or 'off'\r\n", argv[1]);
        return -1;
    }

    return 0;
}
MSH_CMD_EXPORT(rs232_echo, toggle PC RS232 loopback echo mode <on|off>);

#endif /* RT_USING_FINSH */
