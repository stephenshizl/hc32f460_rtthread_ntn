/*
 * Copyright (C) 2022-2024, Xiaohua Semiconductor Co., Ltd.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2022-04-28     CDT          first version
 */

#ifndef __DRV_USART_H__
#define __DRV_USART_H__

/*******************************************************************************
 * Include files
 ******************************************************************************/
#include <rtthread.h>
#include "rtdevice.h"
#include "drv_irq.h"
#include "drv_dma.h"

/* C binding of definitions if building with C++ compiler */
#ifdef __cplusplus
extern "C" {
#endif

/*******************************************************************************
 * Global type definitions ('typedef')
 ******************************************************************************/
struct hc32_uart_irq_config
{
    struct hc32_irq_config irq_config;
    func_ptr_t irq_callback;
};

/* HC32 config Rx timeout */
struct hc32_uart_rxto
{
    CM_TMR0_TypeDef *TMR0_Instance;
    rt_uint32_t channel;
    rt_uint32_t clock;
    rt_size_t timeout_bits;
#if defined(HC32F460) || defined(HC32F4A0) || defined(HC32F4A2) || defined(HC32F4A8) || defined(HC32F467)
    struct hc32_irq_config irq_config;
    func_ptr_t irq_callback;
#endif
};

/* HC32 config uart class */
struct hc32_uart_config
{
    const char *name;
    CM_USART_TypeDef *Instance;
    rt_uint32_t clock;
#if defined(HC32F460) || defined(HC32F4A0) || defined(HC32F4A2) || defined(HC32F4A8) || defined(HC32F467)
    struct hc32_uart_irq_config rxerr_irq;
    struct hc32_uart_irq_config rx_irq;
    struct hc32_uart_irq_config tx_irq;
#elif defined(HC32F448) || defined(HC32F472) || defined(HC32F334)
    IRQn_Type irq_num;
    en_int_src_t rxerr_int_src;
    en_int_src_t tx_int_src;
    en_int_src_t rx_int_src;
#ifdef RT_SERIAL_USING_DMA
    en_int_src_t rxto_int_src;
#endif
#endif

#ifdef RT_SERIAL_USING_DMA
#ifndef HC32_UART_RX_LLP_MAX
#define HC32_UART_RX_LLP_MAX 8U
#endif
    struct hc32_uart_rxto *rx_timeout;
    stc_dma_llp_descriptor_t llp_desc[HC32_UART_RX_LLP_MAX];
    struct dma_config *dma_rx;
    struct hc32_uart_irq_config *tc_irq;
    struct dma_config *dma_tx;
#endif
};

/* HC32 uart driver class */
struct hc32_uart
{
    struct hc32_uart_config *config;
#ifdef RT_SERIAL_USING_DMA
    rt_size_t dma_rx_remaining_cnt;
    rt_uint32_t dma_rx_llp_cnt;
    rt_uint32_t dma_rx_desc_sz;
    rt_uint32_t dma_rx_last_offset;
    rt_uint16_t dma_rx_last_tc_cnt;
    rt_bool_t dma_rx_hw_cnt_ok;
    rt_uint32_t dma_rx_baud;
    rt_tick_t dma_rx_last_pub_tick;
    volatile rt_uint32_t dma_rx_published;
    volatile rt_uint32_t dma_rx_max_backlog;
    volatile rt_uint32_t dma_rx_ovf;
    volatile rt_uint32_t dma_rx_req_err;
    volatile rt_uint32_t dma_rx_trn_err;
    volatile rt_uint32_t dma_rx_cursor_err;
    volatile rt_uint32_t dma_rx_op_fail;
    volatile rt_bool_t dma_rx_active;
    volatile rt_bool_t dma_rx_quarantined;
    volatile rt_bool_t dma_rx_reset_pending;
    void (*ovf_cb)(void);
#endif
    rt_uint16_t uart_dma_flag;
    volatile rt_uint32_t rx_epoch;
    volatile rt_uint32_t rx_err_fe;
    volatile rt_uint32_t rx_err_pe;
    volatile rt_uint32_t rx_err_ore;
    struct rt_serial_device serial;
};

typedef struct
{
    rt_uint32_t fe;
    rt_uint32_t pe;
    rt_uint32_t ore;
    rt_uint32_t dma_ovf;
    rt_uint32_t dma_req_err;
    rt_uint32_t dma_trn_err;
    rt_uint32_t dma_cursor_err;
    rt_uint32_t dma_op_fail;
    rt_uint32_t published;
    rt_uint32_t max_backlog;
    rt_uint32_t epoch;
    rt_bool_t dma_active;
    rt_bool_t dma_quarantined;
} hc32_uart_rx_diag_t;

/*******************************************************************************
 * Global pre-processor symbols/macros ('#define')
 ******************************************************************************/

/*******************************************************************************
 * Global variable definitions ('extern')
 ******************************************************************************/

/*******************************************************************************
 * Global function prototypes (definition in C source)
 ******************************************************************************/
int rt_hw_usart_init(void);
rt_bool_t hc32_uart_get_rx_err_counts(const char *name, rt_uint32_t *fe,
                                      rt_uint32_t *pe, rt_uint32_t *ore);
typedef struct
{
    rt_uint32_t hw_pos;
    rt_uint32_t last_published_pos;
    rt_uint32_t sw_fifo_len;
    rt_uint8_t  sr_rxne;
    rt_bool_t   valid;
} hc32_uart_rx_live_t;

rt_bool_t hc32_uart_get_rx_diag(const char *name, hc32_uart_rx_diag_t *out);
rt_bool_t hc32_uart_get_rx_live_state(const char *name, hc32_uart_rx_live_t *out);
void hc32_uart_latch_rx_err(const char *name);
void hc32_uart_register_ovf_cb(const char *name, void (*cb)(void));
int32_t hc32_dma_ch_cmd_serialized(CM_DMA_TypeDef *DMAx, uint8_t ch, en_functional_state_t state);

#ifdef __cplusplus
}
#endif

#endif /* __DRV_USART_H__ */

/*******************************************************************************
 * EOF (not truncated)
 ******************************************************************************/
