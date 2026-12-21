/*
 * Copyright (c) 2026, youyoutech.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-10-13     Stephen      First version: PC RS232 Driver with idle frame detection
 */

#ifndef __PC_RS232_H__
#define __PC_RS232_H__

#include <rtthread.h>
#include <rtdevice.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RS232_UART_NAME         "uart1"         /* HC32F460 USART1: PA0(RX), PA1(TX) */
#define RS232_DEFAULT_BAUDRATE  BAUD_RATE_19200 /* Schema-3 safe default */
#define RS232_RX_FRAME_MAX_SZ   1024            /* Maximum frame buffer size */
#define RS232_IDLE_TIMEOUT_MS   20              /* Inter-character idle timeout for framing (ms) */

/**
 * @brief Frame receive callback function prototype
 * @param frame Pointer to the complete received frame data
 * @param size  Length of the received frame in bytes
 */
typedef void (*pc_rs232_rx_handler_t)(const rt_uint8_t *frame, rt_size_t size);
typedef void (*pc_rs232_handoff_handler_t)(void);

typedef struct
{
    rt_uint32_t hw_pos;
    rt_uint32_t last_published_pos;
    rt_uint32_t sw_fifo_len;
    rt_uint32_t rx_activity_seq;
    rt_uint8_t  sr_rxne;
    rt_uint8_t  rx_stage_busy;
    rt_uint8_t  valid;
} pc_rs232_rx_drain_t;

/**
 * @brief Initialize PC RS232 serial interface (19200 8N1, idle timeout framing)
 * @return RT_EOK on success, negative error code on failure
 */
int pc_rs232_init(void);

/**
 * @brief Register upper-layer byte-chunk receive callback
 * @param handler Callback function pointer
 */
void pc_rs232_set_rx_handler(pc_rs232_rx_handler_t handler);
void pc_rs232_set_handoff_handler(pc_rs232_handoff_handler_t handler);
void pc_rs232_request_handoff_wakeup(void);
rt_bool_t pc_rs232_get_rx_drain_state(pc_rs232_rx_drain_t *out);

/**
 * @brief Send raw buffer to PC over RS232
 * @param buf Data buffer pointer
 * @param len Data length in bytes
 * @return Bytes actually sent
 */
rt_size_t pc_rs232_send(const void *buf, rt_size_t len);

/**
 * @brief Send null-terminated string to PC over RS232
 * @param str String pointer
 * @return Bytes actually sent
 */
rt_size_t pc_rs232_send_str(const char *str);

/**
 * @brief Set RS232 baudrate dynamically
 * @param baud_rate Supported rates: 9600, 19200, 38400, 57600, 115200, 128000, 256000
 * @return RT_EOK on success, -RT_ERROR on failure
 */
rt_err_t pc_rs232_set_baudrate(rt_uint32_t baud_rate);

/**
 * @brief Get current RS232 baudrate
 */
rt_uint32_t pc_rs232_get_baudrate(void);
typedef struct
{
    rt_uint32_t fe;
    rt_uint32_t pe;
    rt_uint32_t ore;
    rt_uint32_t total;
} pc_rs232_rx_err_counts_t;
typedef struct
{
    rt_uint32_t fe;
    rt_uint32_t pe;
    rt_uint32_t ore;
    rt_uint32_t dma_ovf;
    rt_uint32_t dma_err;
    rt_uint32_t dma_op_fail;
    rt_uint32_t published;
    rt_uint32_t max_backlog;
    rt_uint32_t epoch;
    rt_uint32_t total;
    rt_bool_t dma_active;
    rt_bool_t dma_quarantined;
    rt_bool_t rx_ready;
    rt_bool_t valid;
} pc_rs232_rx_diag_t;
rt_bool_t pc_rs232_is_rx_ready(void);
rt_bool_t pc_rs232_get_rx_err_counts(pc_rs232_rx_err_counts_t *out);
rt_bool_t pc_rs232_get_rx_diag(pc_rs232_rx_diag_t *out);
rt_bool_t pc_rs232_is_idle(rt_uint32_t quiet_ms);
rt_bool_t pc_rs232_wait_tx_complete(rt_uint32_t timeout_ms);
void pc_rs232_flush_rx(void);
typedef rt_bool_t (*pc_rs232_reconfig_guard_t)(void *ctx);
rt_err_t pc_rs232_send_and_reconfig(const void *buf, rt_size_t len,
                                    rt_uint32_t new_baud, rt_uint32_t tx_wait_ms,
                                    rt_bool_t *out_written, rt_bool_t *out_reconfigured);
rt_err_t pc_rs232_send_and_reconfig_ex(const void *buf, rt_size_t len,
                                       rt_uint32_t new_baud, rt_uint32_t orig_baud,
                                       rt_uint32_t tx_wait_ms,
                                       rt_bool_t *out_written, rt_bool_t *out_reconfigured,
                                       rt_bool_t *out_reconfig_attempted, rt_bool_t *out_reverted);
rt_err_t pc_rs232_send_and_reconfig_guarded(const void *buf, rt_size_t len,
                                            rt_uint32_t new_baud, rt_uint32_t orig_baud,
                                            rt_uint32_t tx_wait_ms,
                                            pc_rs232_reconfig_guard_t pre_switch_guard,
                                            void *guard_ctx,
                                            rt_bool_t *out_written, rt_bool_t *out_reconfigured,
                                            rt_bool_t *out_reconfig_attempted, rt_bool_t *out_reverted);

/**
 * @brief Enable or disable loopback echo test mode
 * @param enable RT_TRUE to echo back received frames to PC
 */
void pc_rs232_set_loopback(rt_bool_t enable);

#ifdef __cplusplus
}
#endif

#endif /* __PC_RS232_H__ */
