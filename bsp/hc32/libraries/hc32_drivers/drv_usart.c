/*
 * Copyright (C) 2022-2024, Xiaohua Semiconductor Co., Ltd.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date             Author      Notes
 * 2022-04-28       CDT         first version
 * 2023-10-09       CDT         support HC32F448
 * 2024-04-15       CDT         support HC32F472
 * 2025-07-16       CDT         Support HC32F334
 * 2026-05-27       CDT         Support HC32F4A2
 * 2026-06-03       CDT         support HC32F467
 */

/*******************************************************************************
 * Include files
 ******************************************************************************/
#include <rtdevice.h>
#include <rthw.h>


#ifdef RT_USING_SERIAL

#if defined(BSP_USING_UART1) || defined(BSP_USING_UART2) || defined(BSP_USING_UART3) || \
    defined(BSP_USING_UART4) || defined(BSP_USING_UART5) || defined(BSP_USING_UART6) || \
    defined(BSP_USING_UART7) || defined(BSP_USING_UART8) || defined(BSP_USING_UART9) || \
    defined(BSP_USING_UART10)

#include "drv_usart.h"
#include "board_config.h"

/*******************************************************************************
 * Local type definitions ('typedef')
 ******************************************************************************/

/*******************************************************************************
 * Local pre-processor symbols/macros ('#define')
 ******************************************************************************/
#define DMA_CH_REG(reg_base, ch) \
    (*(volatile uint32_t *)((uint32_t)(&(reg_base)) + ((ch) * 0x40UL)))

#define DMA_TRANS_SET_CNT(unit, ch) \
    (READ_REG32(DMA_CH_REG((unit)->DTCTL0, (ch))) >> DMA_DTCTL_CNT_POS)

#define DMA_TRANS_CNT(unit, ch) \
    (READ_REG32(DMA_CH_REG((unit)->MONDTCTL0, (ch))) >> DMA_DTCTL_CNT_POS)

#define DMA_MON_DEST_ADDR(unit, ch) \
    (READ_REG32(DMA_CH_REG((unit)->MONDAR0, (ch))))

#define DMA_ERR_REQ_FLAG(ch) \
    ((uint32_t)DMA_FLAG_REQ_ERR_CH0 << (ch))

#define DMA_ERR_TRN_FLAG(ch) \
    ((uint32_t)DMA_FLAG_TRANS_ERR_CH0 << (ch))

#define DMA_TC_FLAG(ch) \
    ((uint32_t)DMA_FLAG_TC_CH0 << (ch))

#define DMA_BTC_FLAG(ch) \
    ((uint32_t)DMA_FLAG_BTC_CH0 << (ch))

#define UART_BAUDRATE_ERR_MAX (0.025F)

#if defined(HC32F460)
#define FCG_USART_CLK FCG_Fcg1PeriphClockCmd
#elif defined(HC32F4A0) || defined(HC32F4A2) || defined(HC32F448) || defined(HC32F472) || \
    defined(HC32F4A8) || defined(HC32F334) || defined(HC32F467)
#define FCG_USART_CLK FCG_Fcg3PeriphClockCmd
#endif

#define FCG_TMR0_CLK FCG_Fcg2PeriphClockCmd
#define FCG_DMA_CLK  FCG_Fcg0PeriphClockCmd
#if defined(HC32F460) || defined(HC32F4A0) || defined(HC32F4A2) || defined(HC32F472) || \
    defined(HC32F467)
#define USART_MAX_CLK_DIV USART_CLK_DIV64
#elif defined(HC32F448) || defined(HC32F4A8) || defined(HC32F334)
#define USART_MAX_CLK_DIV USART_CLK_DIV1024
#endif

/*******************************************************************************
 * Global variable definitions (declared in header file with 'extern')
 ******************************************************************************/
extern rt_err_t rt_hw_board_uart_init(CM_USART_TypeDef *USARTx);

/*******************************************************************************
 * Local function prototypes ('static')
 ******************************************************************************/
#ifdef RT_SERIAL_USING_DMA
static rt_err_t hc32_dma_config(struct rt_serial_device *serial, rt_ubase_t flag);
static rt_err_t hc32_uart_dma_rx_stop_locked(struct hc32_uart *uart);
static struct rt_mutex s_dma_ch_cmd_lock;
static rt_bool_t s_dma_ch_cmd_lock_ready = RT_FALSE;

int32_t hc32_dma_ch_cmd_serialized(CM_DMA_TypeDef *DMAx, uint8_t ch, en_functional_state_t state)
{
    int32_t ret;
    rt_bool_t locked = RT_FALSE;
    rt_bool_t expect_on = (state == ENABLE) ? RT_TRUE : RT_FALSE;
    uint32_t mask = 1UL << ch;

    if (DMAx == RT_NULL)
    {
        return LL_ERR_INVD_PARAM;
    }
    if (rt_interrupt_get_nest() == 0U && rt_thread_self() != RT_NULL && s_dma_ch_cmd_lock_ready)
    {
        if (rt_mutex_take(&s_dma_ch_cmd_lock, rt_tick_from_millisecond(50U)) != RT_EOK)
        {
            return LL_ERR_TIMEOUT;
        }
        locked = RT_TRUE;
    }
    ret = DMA_ChCmd(DMAx, ch, state);
    if (ret == LL_OK)
    {
        rt_bool_t is_on = ((DMAx->CHEN & mask) != 0UL) ? RT_TRUE : RT_FALSE;
        if (is_on != expect_on)
        {
            ret = LL_ERR;
        }
    }
    if (locked)
    {
        rt_mutex_release(&s_dma_ch_cmd_lock);
    }
    return ret;
}
#else
int32_t hc32_dma_ch_cmd_serialized(CM_DMA_TypeDef *DMAx, uint8_t ch, en_functional_state_t state)
{
    int32_t ret = DMA_ChCmd(DMAx, ch, state);
    if (ret == LL_OK)
    {
        rt_bool_t is_on = ((DMAx->CHEN & (1UL << ch)) != 0UL) ? RT_TRUE : RT_FALSE;
        if (is_on != ((state == ENABLE) ? RT_TRUE : RT_FALSE))
        {
            ret = LL_ERR;
        }
    }
    return ret;
}
#endif

/*******************************************************************************
 * Local variable definitions ('static')
 ******************************************************************************/
enum
{
#ifdef BSP_USING_UART1
    UART1_INDEX,
#endif
#ifdef BSP_USING_UART2
    UART2_INDEX,
#endif
#ifdef BSP_USING_UART3
    UART3_INDEX,
#endif
#ifdef BSP_USING_UART4
    UART4_INDEX,
#endif
#ifdef BSP_USING_UART5
    UART5_INDEX,
#endif
#ifdef BSP_USING_UART6
    UART6_INDEX,
#endif
#ifdef BSP_USING_UART7
    UART7_INDEX,
#endif
#ifdef BSP_USING_UART8
    UART8_INDEX,
#endif
#ifdef BSP_USING_UART9
    UART9_INDEX,
#endif
#ifdef BSP_USING_UART10
    UART10_INDEX,
#endif
};

static struct hc32_uart_config uart_config[] = {
#ifdef BSP_USING_UART1
    UART1_CONFIG,
#endif
#ifdef BSP_USING_UART2
    UART2_CONFIG,
#endif
#ifdef BSP_USING_UART3
    UART3_CONFIG,
#endif
#ifdef BSP_USING_UART4
    UART4_CONFIG,
#endif
#ifdef BSP_USING_UART5
    UART5_CONFIG,
#endif
#ifdef BSP_USING_UART6
    UART6_CONFIG,
#endif
#ifdef BSP_USING_UART7
    UART7_CONFIG,
#endif
#ifdef BSP_USING_UART8
    UART8_CONFIG,
#endif
#ifdef BSP_USING_UART9
    UART9_CONFIG,
#endif
#ifdef BSP_USING_UART10
    UART10_CONFIG,
#endif
};

static struct hc32_uart uart_obj[sizeof(uart_config) / sizeof(uart_config[0])] = { 0 };

/*******************************************************************************
 * Function implementation - global ('extern') and local ('static')
 ******************************************************************************/
static rt_err_t hc32_configure(struct rt_serial_device *serial, struct serial_configure *cfg)
{
    struct hc32_uart *uart;
    stc_usart_uart_init_t uart_init;

    RT_ASSERT(RT_NULL != cfg);
    RT_ASSERT(RT_NULL != serial);

    uart = rt_container_of(serial, struct hc32_uart, serial);
#ifdef RT_SERIAL_USING_DMA
    if (uart->dma_rx_quarantined)
    {
        return -RT_EBUSY;
    }
#endif
    USART_UART_StructInit(&uart_init);
    uart_init.u32OverSampleBit = USART_OVER_SAMPLE_8BIT;
    uart_init.u32Baudrate = cfg->baud_rate;
    uart_init.u32ClockSrc = USART_CLK_SRC_INTERNCLK;
#if defined(HC32F4A0) || defined(HC32F4A2) || defined(HC32F467)
    if ((CM_USART1 == uart->config->Instance) || (CM_USART2 == uart->config->Instance) ||
        (CM_USART6 == uart->config->Instance) || (CM_USART7 == uart->config->Instance))
#elif defined(HC32F460) || defined(HC32F334)
    if ((CM_USART1 == uart->config->Instance) || (CM_USART2 == uart->config->Instance) ||
        (CM_USART3 == uart->config->Instance) || (CM_USART4 == uart->config->Instance))
#elif defined(HC32F448) || defined(HC32F472)
    if ((CM_USART1 == uart->config->Instance) || (CM_USART2 == uart->config->Instance) ||
        (CM_USART4 == uart->config->Instance) || (CM_USART5 == uart->config->Instance))
#endif
    {
        uart_init.u32CKOutput = USART_CK_OUTPUT_ENABLE;
    }

    switch (cfg->data_bits)
    {
    case DATA_BITS_8:
        uart_init.u32DataWidth = USART_DATA_WIDTH_8BIT;
        break;
    case DATA_BITS_9:
        uart_init.u32DataWidth = USART_DATA_WIDTH_9BIT;
        break;
    default:
        uart_init.u32DataWidth = USART_DATA_WIDTH_8BIT;
        break;
    }

    switch (cfg->stop_bits)
    {
    case STOP_BITS_1:
        uart_init.u32StopBit = USART_STOPBIT_1BIT;
        break;
    case STOP_BITS_2:
        uart_init.u32StopBit = USART_STOPBIT_2BIT;
        break;
    default:
        uart_init.u32StopBit = USART_STOPBIT_1BIT;
        break;
    }

    switch (cfg->parity)
    {
    case PARITY_NONE:
        uart_init.u32Parity = USART_PARITY_NONE;
        break;
    case PARITY_EVEN:
        uart_init.u32Parity = USART_PARITY_EVEN;
        break;
    case PARITY_ODD:
        uart_init.u32Parity = USART_PARITY_ODD;
        break;
    default:
        uart_init.u32Parity = USART_PARITY_NONE;
        break;
    }

    if (BIT_ORDER_LSB == cfg->bit_order)
    {
        uart_init.u32FirstBit = USART_FIRST_BIT_LSB;
    }
    else
    {
        uart_init.u32FirstBit = USART_FIRST_BIT_MSB;
    }
#if defined(HC32F4A0) || defined(HC32F4A2) || defined(HC32F448) || defined(HC32F472) || defined(HC32F4A8) || \
    defined(HC32F334) || defined(HC32F467)
    switch (cfg->flowcontrol)
    {
    case RT_SERIAL_FLOWCONTROL_NONE:
        uart_init.u32HWFlowControl = USART_HW_FLOWCTRL_NONE;
        break;
    case RT_SERIAL_FLOWCONTROL_CTSRTS:
        uart_init.u32HWFlowControl = USART_HW_FLOWCTRL_RTS_CTS;
        break;
    default:
        uart_init.u32HWFlowControl = USART_HW_FLOWCTRL_NONE;
        break;
    }
#endif

#ifdef RT_SERIAL_USING_DMA
    rt_bool_t was_dma_rx_open = ((serial->parent.open_flag & RT_DEVICE_OFLAG_OPEN) &&
                                 (serial->parent.open_flag & RT_DEVICE_FLAG_DMA_RX))
                                ? RT_TRUE : RT_FALSE;
    if (was_dma_rx_open)
    {
        if (hc32_uart_dma_rx_stop_locked(uart) != RT_EOK)
        {
            return -RT_EBUSY;
        }
        hc32_uart_latch_rx_err(uart->config->name);
        {
            struct rt_serial_rx_fifo *rx_fifo = (struct rt_serial_rx_fifo *)serial->serial_rx;
            if (rx_fifo != RT_NULL)
            {
                rt_base_t lvl = rt_hw_interrupt_disable();
                rx_fifo->get_index = 0U;
                rx_fifo->put_index = 0U;
                rx_fifo->is_full = RT_FALSE;
                rt_hw_interrupt_enable(lvl);
            }
        }
        uart->rx_epoch++;
    }
    if (!(serial->parent.open_flag & RT_DEVICE_OFLAG_OPEN))
    {
        uart->dma_rx_remaining_cnt = (serial->config.bufsz <= 1UL) ? serial->config.bufsz : serial->config.bufsz / 2;
    }
#endif
    /* Enable USART clock */
    FCG_USART_CLK(uart->config->clock, ENABLE);
    if (RT_EOK != rt_hw_board_uart_init(uart->config->Instance))
    {
        return -RT_ERROR;
    }
    /* Configure UART */
    uint32_t u32Div;
    float32_t f32Error;
    int32_t i32Ret = LL_ERR;
    USART_DeInit(uart->config->Instance);
    USART_UART_Init(uart->config->Instance, &uart_init, NULL);
    for (u32Div = 0UL; u32Div <= USART_MAX_CLK_DIV; u32Div++)
    {
#if defined(HC32F448) || defined(HC32F4A8) || defined(HC32F334)
        if (u32Div == (USART_CLK_DIV64 + 1U))
        {
            u32Div = USART_CLK_DIV128;
        }
#endif
        USART_SetClockDiv(uart->config->Instance, u32Div);
        if ((LL_OK == USART_SetBaudrate(uart->config->Instance, uart_init.u32Baudrate, &f32Error)) &&
            ((-UART_BAUDRATE_ERR_MAX <= f32Error) && (f32Error <= UART_BAUDRATE_ERR_MAX)))
        {
            i32Ret = LL_OK;
            break;
        }
    }
    if (i32Ret != LL_OK)
    {
        return -RT_ERROR;
    }

    /* Enable error interrupt */
#if defined(HC32F460) || defined(HC32F4A0) || defined(HC32F4A2) || defined(HC32F4A8) || defined(HC32F467)
    NVIC_EnableIRQ(uart->config->rxerr_irq.irq_config.irq_num);
#elif defined(HC32F448) || defined(HC32F472) || defined(HC32F334)
    INTC_IntSrcCmd(uart->config->tx_int_src, ENABLE);
    INTC_IntSrcCmd(uart->config->rx_int_src, DISABLE);
    INTC_IntSrcCmd(uart->config->rxerr_int_src, ENABLE);
    NVIC_EnableIRQ(uart->config->irq_num);
#endif
    USART_FuncCmd(uart->config->Instance, USART_TX | USART_RX | USART_INT_RX, ENABLE);

#ifdef RT_SERIAL_USING_DMA
    if (was_dma_rx_open)
    {
        /* Keep CPU RX IRQ disabled under DMA RX; RI event routes through AOS to DMA. */
        NVIC_DisableIRQ(uart->config->rx_irq.irq_config.irq_num);
        if (hc32_dma_config(serial, RT_DEVICE_FLAG_DMA_RX) != RT_EOK)
        {
            return -RT_ERROR;
        }
    }
#endif

    return RT_EOK;
}

static rt_err_t hc32_control(struct rt_serial_device *serial, int cmd, void *arg)
{
    struct hc32_uart *uart;
    rt_ubase_t ctrl_arg = (rt_ubase_t)arg;

    RT_ASSERT(RT_NULL != serial);
    uart = rt_container_of(serial, struct hc32_uart, serial);
    RT_ASSERT(RT_NULL != uart->config->Instance);

    switch (cmd)
    {
    /* Disable interrupt */
    case RT_DEVICE_CTRL_CLR_INT:
        if (RT_DEVICE_FLAG_INT_RX == ctrl_arg)
        {
#if defined(HC32F460) || defined(HC32F4A0) || defined(HC32F4A2) || defined(HC32F4A8) || defined(HC32F467)
            NVIC_DisableIRQ(uart->config->rx_irq.irq_config.irq_num);
            INTC_IrqSignOut(uart->config->rx_irq.irq_config.irq_num);
#elif defined(HC32F448) || defined(HC32F472) || defined(HC32F334)
            INTC_IntSrcCmd(uart->config->rx_int_src, DISABLE);
#endif
        }
        else if (RT_DEVICE_FLAG_INT_TX == ctrl_arg)
        {
#if defined(HC32F460) || defined(HC32F4A0) || defined(HC32F4A2) || defined(HC32F4A8) || defined(HC32F467)
            NVIC_DisableIRQ(uart->config->tx_irq.irq_config.irq_num);
            USART_FuncCmd(uart->config->Instance, USART_INT_TX_EMPTY, DISABLE);
            INTC_IrqSignOut(uart->config->tx_irq.irq_config.irq_num);
#elif defined(HC32F448) || defined(HC32F472) || defined(HC32F334)
            USART_FuncCmd(uart->config->Instance, USART_INT_TX_EMPTY, DISABLE);
#endif
        }
#ifdef RT_SERIAL_USING_DMA
        else if (RT_DEVICE_FLAG_DMA_RX == ctrl_arg)
        {
            return hc32_uart_dma_rx_stop_locked(uart);
        }
        else if (RT_DEVICE_FLAG_DMA_TX == ctrl_arg)
        {
            USART_FuncCmd(uart->config->Instance, USART_INT_TX_CPLT, DISABLE);
            NVIC_DisableIRQ(uart->config->dma_tx->irq_config.irq_num);
        }
#endif
        break;
    /* Enable interrupt */
    case RT_DEVICE_CTRL_SET_INT:
#if defined(HC32F460) || defined(HC32F4A0) || defined(HC32F4A2) || defined(HC32F4A8) || defined(HC32F467)
        if (RT_DEVICE_FLAG_INT_RX == ctrl_arg)
        {
            hc32_install_irq_handler(&uart->config->rx_irq.irq_config, uart->config->rx_irq.irq_callback, RT_TRUE);
            USART_FuncCmd(uart->config->Instance, USART_INT_RX, ENABLE);
        }
        else if (RT_DEVICE_FLAG_INT_TX == ctrl_arg)
        {
            INTC_IrqSignOut(uart->config->tx_irq.irq_config.irq_num);
            hc32_install_irq_handler(&uart->config->tx_irq.irq_config, uart->config->tx_irq.irq_callback, RT_TRUE);
            USART_FuncCmd(uart->config->Instance, USART_TX, DISABLE);
            USART_FuncCmd(uart->config->Instance, USART_TX | USART_INT_TX_EMPTY, ENABLE);
        }
#elif defined(HC32F448) || defined(HC32F472) || defined(HC32F334)
        /* NVIC config */
        if (RT_DEVICE_FLAG_INT_RX == ctrl_arg)
        {
            /* intsrc enable */
            INTC_IntSrcCmd(uart->config->rx_int_src, ENABLE);
            USART_FuncCmd(uart->config->Instance, USART_INT_RX, ENABLE);
        }
        else if (RT_DEVICE_FLAG_INT_TX == ctrl_arg)
        {
            USART_FuncCmd(uart->config->Instance, USART_TX | USART_INT_TX_EMPTY, ENABLE);
        }
#endif
        break;
#ifdef RT_SERIAL_USING_DMA
    case RT_DEVICE_CTRL_CONFIG:
        return hc32_dma_config(serial, ctrl_arg);
#endif
    case RT_DEVICE_CTRL_CLOSE:
        USART_DeInit(uart->config->Instance);
        break;
    }

    return RT_EOK;
}

static int hc32_putc(struct rt_serial_device *serial, char c)
{
    struct hc32_uart *uart;

    RT_ASSERT(RT_NULL != serial);
    uart = rt_container_of(serial, struct hc32_uart, serial);
    RT_ASSERT(RT_NULL != uart->config->Instance);

    if (serial->parent.open_flag & RT_DEVICE_FLAG_INT_TX)
    {
        if (USART_GetStatus(uart->config->Instance, USART_FLAG_TX_EMPTY) != SET)
        {
            return -1;
        }
    }
    else
    {
        /* Polling mode: bounded wait so a stalled peripheral cannot hang TX indefinitely. */
        rt_uint32_t timeout = 2000000U;
        while (USART_GetStatus(uart->config->Instance, USART_FLAG_TX_EMPTY) != SET)
        {
            if (--timeout == 0U)
            {
                return -1;
            }
        }
    }
    USART_WriteData(uart->config->Instance, c);

    return 1;
}

static int hc32_getc(struct rt_serial_device *serial)
{
    int ch = -1;
    struct hc32_uart *uart;

    RT_ASSERT(RT_NULL != serial);

    uart = rt_container_of(serial, struct hc32_uart, serial);
    RT_ASSERT(RT_NULL != uart->config->Instance);
    if (SET == USART_GetStatus(uart->config->Instance, USART_FLAG_RX_FULL))
    {
        ch = (rt_uint8_t)USART_ReadData(uart->config->Instance);
    }

    return ch;
}

static rt_ssize_t hc32_dma_transmit(struct rt_serial_device *serial,
                                    rt_uint8_t *buf,
                                    rt_size_t size,
                                    int direction)
{
#ifdef RT_SERIAL_USING_DMA
    struct hc32_uart *uart;
    struct dma_config *uart_dma;

    RT_ASSERT(RT_NULL != serial);
    RT_ASSERT(RT_NULL != buf);

    if (0 == size)
    {
        return 0;
    }

    uart = rt_container_of(serial, struct hc32_uart, serial);
    if (RT_SERIAL_DMA_TX == direction)
    {
        uart_dma = uart->config->dma_tx;
        if (RESET == USART_GetStatus(uart->config->Instance, USART_FLAG_TX_CPLT))
        {
            RT_ASSERT(0);
        }
        DMA_SetSrcAddr(uart_dma->Instance, uart_dma->channel, (uint32_t)buf);
        DMA_SetTransCount(uart_dma->Instance, uart_dma->channel, size);
        DMA_ChCmd(uart_dma->Instance, uart_dma->channel, ENABLE);
        USART_FuncCmd(uart->config->Instance, USART_TX, ENABLE);
        USART_FuncCmd(uart->config->Instance, USART_INT_TX_CPLT, ENABLE);
        return size;
    }
#endif

    return 0;
}

static void hc32_uart_rx_irq_handler(struct hc32_uart *uart)
{
    RT_ASSERT(RT_NULL != uart);

    rt_hw_serial_isr(&uart->serial, RT_SERIAL_EVENT_RX_IND);
}

static void hc32_uart_tx_irq_handler(struct hc32_uart *uart)
{
    RT_ASSERT(RT_NULL != uart);

    if (uart->serial.parent.open_flag & RT_DEVICE_FLAG_INT_TX)
    {
        rt_hw_serial_isr(&uart->serial, RT_SERIAL_EVENT_TX_DONE);
    }
}

static void hc32_uart_latch_err_locked(struct hc32_uart *uart, rt_bool_t allow_rdr_read)
{
    rt_bool_t has_err = RT_FALSE;

    if (SET == USART_GetStatus(uart->config->Instance, USART_FLAG_FRAME_ERR))
    {
        uart->rx_err_fe++;
        has_err = RT_TRUE;
    }
    if (SET == USART_GetStatus(uart->config->Instance, USART_FLAG_PARITY_ERR))
    {
        uart->rx_err_pe++;
        has_err = RT_TRUE;
    }
    if (SET == USART_GetStatus(uart->config->Instance, USART_FLAG_OVERRUN))
    {
        uart->rx_err_ore++;
        has_err = RT_TRUE;
    }
    if (has_err && allow_rdr_read)
    {
        USART_ReadData(uart->config->Instance);
    }
    USART_ClearStatus(uart->config->Instance, (USART_FLAG_PARITY_ERR | USART_FLAG_FRAME_ERR | USART_FLAG_OVERRUN));
}

static void hc32_uart_rxerr_irq_handler(struct hc32_uart *uart)
{
    rt_bool_t dma_active = RT_FALSE;

    RT_ASSERT(RT_NULL != uart);
    RT_ASSERT(RT_NULL != uart->config->Instance);
#ifdef RT_SERIAL_USING_DMA
    dma_active = (uart->dma_rx_active || uart->dma_rx_quarantined) ? RT_TRUE : RT_FALSE;
#endif
    /* Under DMA RX, never steal a valid byte from RDR inside the error ISR. */
    hc32_uart_latch_err_locked(uart, dma_active ? RT_FALSE : RT_TRUE);
}

static struct hc32_uart *hc32_uart_find(const char *name)
{
    rt_size_t i;

    if (name == RT_NULL)
    {
        return RT_NULL;
    }
    for (i = 0U; i < sizeof(uart_obj) / sizeof(uart_obj[0]); i++)
    {
        if (uart_obj[i].config != RT_NULL &&
            uart_obj[i].config->name != RT_NULL &&
            rt_strcmp(uart_obj[i].config->name, name) == 0)
        {
            return &uart_obj[i];
        }
    }
    return RT_NULL;
}

rt_bool_t hc32_uart_get_rx_err_counts(const char *name, rt_uint32_t *fe,
                                      rt_uint32_t *pe, rt_uint32_t *ore)
{
    struct hc32_uart *uart = hc32_uart_find(name);
    rt_base_t level;

    if (uart == RT_NULL)
    {
        return RT_FALSE;
    }
    level = rt_hw_interrupt_disable();
    if (fe != RT_NULL) *fe = uart->rx_err_fe;
    if (pe != RT_NULL) *pe = uart->rx_err_pe;
    if (ore != RT_NULL) *ore = uart->rx_err_ore;
    rt_hw_interrupt_enable(level);
    return RT_TRUE;
}

rt_bool_t hc32_uart_get_rx_diag(const char *name, hc32_uart_rx_diag_t *out)
{
    struct hc32_uart *uart = hc32_uart_find(name);
    rt_base_t level;

    if (uart == RT_NULL || out == RT_NULL)
    {
        return RT_FALSE;
    }
    level = rt_hw_interrupt_disable();
    out->fe = uart->rx_err_fe;
    out->pe = uart->rx_err_pe;
    out->ore = uart->rx_err_ore;
#ifdef RT_SERIAL_USING_DMA
    out->dma_ovf = uart->dma_rx_ovf;
    out->dma_req_err = uart->dma_rx_req_err;
    out->dma_trn_err = uart->dma_rx_trn_err;
    out->dma_cursor_err = uart->dma_rx_cursor_err;
    out->dma_op_fail = uart->dma_rx_op_fail;
    out->published = uart->dma_rx_published;
    out->max_backlog = uart->dma_rx_max_backlog;
    out->dma_active = (uart->dma_rx_active && !uart->dma_rx_quarantined) ? RT_TRUE : RT_FALSE;
    out->dma_quarantined = uart->dma_rx_quarantined;
#else
    out->dma_ovf = 0U;
    out->dma_req_err = 0U;
    out->dma_trn_err = 0U;
    out->dma_cursor_err = 0U;
    out->dma_op_fail = 0U;
    out->published = 0U;
    out->max_backlog = 0U;
    out->dma_active = RT_FALSE;
    out->dma_quarantined = RT_FALSE;
#endif
    out->epoch = uart->rx_epoch;
    rt_hw_interrupt_enable(level);
    return RT_TRUE;
}

rt_bool_t hc32_uart_get_rx_live_state(const char *name, hc32_uart_rx_live_t *out)
{
    struct hc32_uart *uart = hc32_uart_find(name);
    struct rt_serial_rx_fifo *rx_fifo;
    rt_uint32_t bufsz;
    rt_base_t level;

    if (out == RT_NULL)
    {
        return RT_FALSE;
    }
    rt_memset(out, 0, sizeof(*out));
    if (uart == RT_NULL || uart->config->Instance == RT_NULL)
    {
        return RT_FALSE;
    }
    level = rt_hw_interrupt_disable();
    rx_fifo = (struct rt_serial_rx_fifo *)uart->serial.serial_rx;
    bufsz = uart->serial.config.bufsz;
    if (rx_fifo != RT_NULL && bufsz > 0U)
    {
        if (rx_fifo->is_full)
        {
            out->sw_fifo_len = bufsz;
        }
        else if (rx_fifo->put_index >= rx_fifo->get_index)
        {
            out->sw_fifo_len = (rt_uint32_t)(rx_fifo->put_index - rx_fifo->get_index);
        }
        else
        {
            out->sw_fifo_len = bufsz - (rt_uint32_t)(rx_fifo->get_index - rx_fifo->put_index);
        }
    }
    out->sr_rxne = (USART_GetStatus(uart->config->Instance, USART_FLAG_RX_FULL) == SET) ? 1U : 0U;
#ifdef RT_SERIAL_USING_DMA
    if (uart->dma_rx_active && !uart->dma_rx_quarantined &&
        uart->config->dma_rx != RT_NULL && uart->config->dma_rx->Instance != RT_NULL &&
        rx_fifo != RT_NULL && bufsz > 0U)
    {
        rt_uint32_t buf_start = (rt_uint32_t)rx_fifo->buffer;
        rt_uint32_t addr = DMA_MON_DEST_ADDR(uart->config->dma_rx->Instance, uart->config->dma_rx->channel);
        out->last_published_pos = uart->dma_rx_last_offset;
        if (addr == buf_start + bufsz)
        {
            out->hw_pos = 0U;
        }
        else if (addr >= buf_start && addr < buf_start + bufsz)
        {
            out->hw_pos = addr - buf_start;
        }
        else
        {
            /* Cursor outside buffer: report dirty mismatch so switch never commits blindly. */
            out->hw_pos = (out->last_published_pos + 1U) % bufsz;
        }
#if defined(HC32F460) && defined(BSP_UART1_RX_USING_DMA)
        if (uart->dma_rx_hw_cnt_ok &&
            uart->config->dma_rx->Instance == CM_DMA2 &&
            uart->config->dma_rx->channel == DMA_CH0)
        {
            rt_uint16_t hw_tc = READ_REG16(CM_TMRA_1->CNTER);
            if (hw_tc != uart->dma_rx_last_tc_cnt && out->hw_pos == out->last_published_pos)
            {
                /* Full-ring wraparound: force dirty mismatch when TC count moved! */
                out->hw_pos = (out->last_published_pos + 1U) % bufsz;
            }
        }
#endif
    }
#endif
    out->valid = RT_TRUE;
    rt_hw_interrupt_enable(level);
    return RT_TRUE;
}

void hc32_uart_latch_rx_err(const char *name)
{
    struct hc32_uart *uart = hc32_uart_find(name);
    rt_base_t level;
    rt_bool_t dma_active = RT_FALSE;

    if (uart == RT_NULL || uart->config->Instance == RT_NULL)
    {
        return;
    }
    level = rt_hw_interrupt_disable();
#ifdef RT_SERIAL_USING_DMA
    dma_active = (uart->dma_rx_active || uart->dma_rx_quarantined) ? RT_TRUE : RT_FALSE;
#endif
    hc32_uart_latch_err_locked(uart, dma_active ? RT_FALSE : RT_TRUE);
    rt_hw_interrupt_enable(level);
}

void hc32_uart_register_ovf_cb(const char *name, void (*cb)(void))
{
    struct hc32_uart *uart = hc32_uart_find(name);
#ifdef RT_SERIAL_USING_DMA
    if (uart != RT_NULL)
    {
        uart->ovf_cb = cb;
    }
#else
    RT_UNUSED(uart);
    RT_UNUSED(cb);
#endif
}

#ifdef RT_SERIAL_USING_DMA
static void hc32_uart_rx_timeout(struct rt_serial_device *serial)
{
    struct hc32_uart *uart;
    CM_TMR0_TypeDef *TMR0_Instance;
    uint8_t ch;
    uint32_t rtb;
    uint32_t alpha;
    uint32_t ckdiv;
    uint32_t cmp_val;
    stc_tmr0_init_t stcTmr0Init;

    RT_ASSERT(RT_NULL != serial);
    uart = rt_container_of(serial, struct hc32_uart, serial);
    RT_ASSERT(RT_NULL != uart->config->Instance);

    TMR0_Instance = uart->config->rx_timeout->TMR0_Instance;
    ch = uart->config->rx_timeout->channel;
    rtb = uart->config->rx_timeout->timeout_bits;
#if defined(HC32F460) || defined(HC32F334)
    if ((CM_USART1 == uart->config->Instance) || (CM_USART3 == uart->config->Instance))
    {
        RT_ASSERT(TMR0_CH_A == ch);
    }
    else if ((CM_USART2 == uart->config->Instance) || (CM_USART4 == uart->config->Instance))
    {
        RT_ASSERT(TMR0_CH_B == ch);
    }
#elif defined(HC32F4A0) || defined(HC32F4A2) || defined(HC32F467)
    if ((CM_USART1 == uart->config->Instance) || (CM_USART6 == uart->config->Instance))
    {
        RT_ASSERT(TMR0_CH_A == ch);
    }
    else if ((CM_USART2 == uart->config->Instance) || (CM_USART7 == uart->config->Instance))
    {
        RT_ASSERT(TMR0_CH_B == ch);
    }
#elif defined(HC32F448) || defined(HC32F472)
    if ((CM_USART1 == uart->config->Instance) || (CM_USART4 == uart->config->Instance))
    {
        RT_ASSERT(TMR0_CH_A == ch);
    }
    else if ((CM_USART2 == uart->config->Instance) || (CM_USART5 == uart->config->Instance))
    {
        RT_ASSERT(TMR0_CH_B == ch);
    }
#elif defined(HC32F4A8)
    if ((CM_USART1 == uart->config->Instance) || (CM_USART3 == uart->config->Instance) || (CM_USART5 == uart->config->Instance) ||
        (CM_USART6 == uart->config->Instance) || (CM_USART9 == uart->config->Instance))
    {
        RT_ASSERT(TMR0_CH_A == ch);
    }
    else if ((CM_USART2 == uart->config->Instance) || (CM_USART4 == uart->config->Instance) || (CM_USART7 == uart->config->Instance) ||
             (CM_USART8 == uart->config->Instance) || (CM_USART10 == uart->config->Instance))
    {
        RT_ASSERT(TMR0_CH_B == ch);
    }
#endif

#if defined(HC32F4A8)
    if ((CM_TMR0_4 == uart->config->rx_timeout->TMR0_Instance) || (CM_TMR0_5 == uart->config->rx_timeout->TMR0_Instance))
    {
        FCG_Fcg3PeriphClockCmd(uart->config->rx_timeout->clock, ENABLE);
    }
    else
    {
        FCG_TMR0_CLK(uart->config->rx_timeout->clock, ENABLE);
    }
#elif defined(HC32F460) || defined(HC32F4A0) || defined(HC32F4A2) || defined(HC32F448) || defined(HC32F472) || defined(HC32F334) || \
    defined(HC32F467)
    FCG_TMR0_CLK(uart->config->rx_timeout->clock, ENABLE);
#endif

    /* TIMER0 basetimer function initialize */
    TMR0_SetCountValue(TMR0_Instance, ch, 0U);
    TMR0_StructInit(&stcTmr0Init);
    stcTmr0Init.u32ClockDiv = TMR0_CLK_DIV1;
    stcTmr0Init.u32ClockSrc = TMR0_CLK_SRC_XTAL32;
    if (TMR0_CLK_DIV1 == stcTmr0Init.u32ClockDiv)
    {
        alpha = 7UL;
    }
    else if (TMR0_CLK_DIV2 == stcTmr0Init.u32ClockDiv)
    {
        alpha = 5UL;
    }
    else if ((TMR0_CLK_DIV4 == stcTmr0Init.u32ClockDiv) ||
             (TMR0_CLK_DIV8 == stcTmr0Init.u32ClockDiv) ||
             (TMR0_CLK_DIV16 == stcTmr0Init.u32ClockDiv))
    {
        alpha = 3UL;
    }
    else
    {
        alpha = 2UL;
    }
    /* TMR0_CMPA<B>R calculation formula: CMPA<B>R = (RTB / (2 ^ CKDIVA<B>)) - alpha */
    ckdiv = 1UL << (stcTmr0Init.u32ClockDiv >> TMR0_BCONR_CKDIVA_POS);
    cmp_val = ((rtb + ckdiv - 1UL) / ckdiv) - alpha;
    DDL_ASSERT(cmp_val <= 0xFFFFUL);
    stcTmr0Init.u16CompareValue = (uint16_t)(cmp_val);
    TMR0_Init(TMR0_Instance, ch, &stcTmr0Init);
    TMR0_HWStartCondCmd(TMR0_Instance, ch, ENABLE);
    TMR0_HWClearCondCmd(TMR0_Instance, ch, ENABLE);
    /* Clear compare flag */
    TMR0_ClearStatus(TMR0_Instance, (uint32_t)(0x1UL << (ch * TMR0_STFLR_CMFB_POS)));

#if defined(HC32F460) || defined(HC32F4A0) || defined(HC32F4A2) || defined(HC32F4A8) || defined(HC32F467)
    NVIC_EnableIRQ(uart->config->rx_timeout->irq_config.irq_num);
#endif
    USART_ClearStatus(uart->config->Instance, USART_FLAG_RX_TIMEOUT);
    USART_FuncCmd(uart->config->Instance, (USART_RX_TIMEOUT | USART_INT_RX_TIMEOUT), ENABLE);
}

static rt_err_t hc32_uart_dma_rx_stop_locked(struct hc32_uart *uart)
{
    struct dma_config *uart_dma;
    int32_t ll_ret;
    rt_uint32_t req_flag, trn_flag;
    rt_bool_t req_err, trn_err;

    RT_ASSERT(RT_NULL != uart);
    if (uart->config->dma_rx == RT_NULL || uart->config->dma_rx->Instance == RT_NULL)
    {
        uart->dma_rx_active = RT_FALSE;
        uart->dma_rx_quarantined = RT_FALSE;
        uart->dma_rx_hw_cnt_ok = RT_FALSE;
        return RT_EOK;
    }
    uart_dma = uart->config->dma_rx;
    /* Stop RX/RTO request sources and notifications before attempting channel disable. */
    USART_FuncCmd(uart->config->Instance, (USART_RX | USART_INT_RX), DISABLE);
    if (uart->config->rx_timeout != RT_NULL && uart->config->rx_timeout->TMR0_Instance != RT_NULL)
    {
        USART_FuncCmd(uart->config->Instance, (USART_RX_TIMEOUT | USART_INT_RX_TIMEOUT), DISABLE);
        NVIC_DisableIRQ(uart->config->rx_timeout->irq_config.irq_num);
        TMR0_Stop(uart->config->rx_timeout->TMR0_Instance, uart->config->rx_timeout->channel);
        USART_ClearStatus(uart->config->Instance, USART_FLAG_RX_TIMEOUT);
        NVIC_ClearPendingIRQ(uart->config->rx_timeout->irq_config.irq_num);
    }
    NVIC_DisableIRQ(uart_dma->irq_config.irq_num);
    ll_ret = hc32_dma_ch_cmd_serialized(uart_dma->Instance, uart_dma->channel, DISABLE);
    if (ll_ret != LL_OK || ((uart_dma->Instance->CHEN & (1UL << uart_dma->channel)) != 0UL))
    {
        /* DMA could not be confirmed stopped: keep RX/RTO requests and DMA IRQs disabled,
         * mark quarantined (not active), and retain buffer ownership + fault counts. */
        uart->dma_rx_active = RT_FALSE;
        uart->dma_rx_hw_cnt_ok = RT_FALSE;
        uart->dma_rx_quarantined = RT_TRUE;
        uart->dma_rx_op_fail++;
        return -RT_EBUSY;
    }
    if (uart->config->rx_timeout != RT_NULL && uart->config->rx_timeout->TMR0_Instance != RT_NULL)
    {
        USART_FuncCmd(uart->config->Instance, (USART_RX_TIMEOUT | USART_INT_RX_TIMEOUT), DISABLE);
        TMR0_Stop(uart->config->rx_timeout->TMR0_Instance, uart->config->rx_timeout->channel);
        USART_ClearStatus(uart->config->Instance, USART_FLAG_RX_TIMEOUT);
        NVIC_ClearPendingIRQ(uart->config->rx_timeout->irq_config.irq_num);
    }
#if defined(HC32F460) && defined(BSP_UART1_RX_USING_DMA)
    if (uart_dma->Instance == CM_DMA2 && uart_dma->channel == DMA_CH0)
    {
        CLR_REG8_BIT(CM_TMRA_1->BCSTRL, TMRA_BCSTRL_START);
        WRITE_REG16(CM_TMRA_1->HCUPR, 0U);
        WRITE_REG16(CM_TMRA_1->CNTER, 0U);
    }
#endif
    USART_FuncCmd(uart->config->Instance, USART_INT_RX, DISABLE);
    /* Latch any pending DMA error flags before clearing them so diagnostics are never lost. */
    req_flag = DMA_ERR_REQ_FLAG(uart_dma->channel);
    trn_flag = DMA_ERR_TRN_FLAG(uart_dma->channel);
    req_err = (SET == DMA_GetErrStatus(uart_dma->Instance, req_flag)) ? RT_TRUE : RT_FALSE;
    trn_err = (SET == DMA_GetErrStatus(uart_dma->Instance, trn_flag)) ? RT_TRUE : RT_FALSE;
    if (req_err) uart->dma_rx_req_err++;
    if (trn_err) uart->dma_rx_trn_err++;
    DMA_ClearTransCompleteStatus(uart_dma->Instance, DMA_TC_FLAG(uart_dma->channel) | DMA_BTC_FLAG(uart_dma->channel));
    DMA_ClearErrStatus(uart_dma->Instance, req_flag | trn_flag);
    NVIC_ClearPendingIRQ(uart_dma->irq_config.irq_num);
    uart->dma_rx_hw_cnt_ok = RT_FALSE;
    uart->dma_rx_quarantined = RT_FALSE;
    uart->dma_rx_active = RT_FALSE;
    return RT_EOK;
}

static rt_err_t hc32_dma_config(struct rt_serial_device *serial, rt_ubase_t flag)
{
    rt_uint32_t bufsz;
    rt_uint32_t desc_sz;
    rt_uint32_t desc_cnt;
    rt_uint32_t i;
    struct hc32_uart *uart;
    stc_dma_init_t dma_init;
    struct dma_config *uart_dma;

    RT_ASSERT(RT_NULL != serial);
    RT_ASSERT(RT_NULL == ((serial->config.bufsz) & ((RT_ALIGN_SIZE)-1)));

    uart = rt_container_of(serial, struct hc32_uart, serial);
    RT_ASSERT(RT_NULL != uart->config->Instance);
    if (RT_DEVICE_FLAG_DMA_RX == flag)
    {
        stc_dma_llp_init_t llp_init;
        struct rt_serial_rx_fifo *rx_fifo = (struct rt_serial_rx_fifo *)serial->serial_rx;

        if (uart->dma_rx_quarantined)
        {
            return -RT_EBUSY;
        }
        RT_ASSERT(RT_NULL != uart->config->rx_timeout->TMR0_Instance);
        RT_ASSERT(RT_NULL != uart->config->dma_rx->Instance);
        RT_ASSERT(RT_NULL != rx_fifo);

        bufsz = serial->config.bufsz;
        if (bufsz >= 4096UL && (bufsz % 512UL) == 0UL && (bufsz / 512UL) <= HC32_UART_RX_LLP_MAX)
        {
            desc_sz = 512UL;
            desc_cnt = bufsz / 512UL;
        }
        else if (bufsz >= 2UL)
        {
            desc_sz = bufsz / 2UL;
            desc_cnt = 2UL;
        }
        else
        {
            desc_sz = bufsz;
            desc_cnt = 1UL;
        }

#if defined(HC32F448) || defined(HC32F472) || defined(HC32F334)
        INTC_IntSrcCmd(uart->config->rx_int_src, DISABLE);
#endif

        uart_dma = uart->config->dma_rx;
        /* Keep CPU RX IRQ disabled so only AOS triggers DMA; never compete on RDR. */
        NVIC_DisableIRQ(uart->config->rx_irq.irq_config.irq_num);
        FCG_DMA_CLK(uart_dma->clock, ENABLE);
        if (hc32_dma_ch_cmd_serialized(uart_dma->Instance, uart_dma->channel, DISABLE) != LL_OK)
        {
            uart->dma_rx_op_fail++;
            return -RT_EBUSY;
        }
        DMA_ClearTransCompleteStatus(uart_dma->Instance, DMA_TC_FLAG(uart_dma->channel) | DMA_BTC_FLAG(uart_dma->channel));
        DMA_ClearErrStatus(uart_dma->Instance, DMA_ERR_REQ_FLAG(uart_dma->channel) | DMA_ERR_TRN_FLAG(uart_dma->channel));

        /* Initialize circular multi-descriptor LLP ring (8 x 512 B for 4096 B FIFO). */
        DMA_StructInit(&dma_init);
        dma_init.u32IntEn = DMA_INT_ENABLE;
        dma_init.u32SrcAddr = (uint32_t)(&uart->config->Instance->RDR);
        dma_init.u32DestAddr = (uint32_t)rx_fifo->buffer;
        dma_init.u32DataWidth = DMA_DATAWIDTH_8BIT;
        dma_init.u32BlockSize = 1UL;
        dma_init.u32TransCount = desc_sz;
        dma_init.u32SrcAddrInc = DMA_SRC_ADDR_FIX;
        dma_init.u32DestAddrInc = DMA_DEST_ADDR_INC;
        if (DMA_Init(uart_dma->Instance, uart_dma->channel, &dma_init) != LL_OK)
        {
            uart->dma_rx_op_fail++;
            return -RT_ERROR;
        }

        llp_init.u32State = DMA_LLP_ENABLE;
        llp_init.u32Mode = DMA_LLP_WAIT;
        llp_init.u32Addr = (uint32_t)&uart->config->llp_desc[0U];
        if (DMA_LlpInit(uart_dma->Instance, uart_dma->channel, &llp_init) != LL_OK)
        {
            uart->dma_rx_op_fail++;
            return -RT_ERROR;
        }

        for (i = 0U; i < desc_cnt; i++)
        {
            rt_uint32_t next_idx = (i + 1U) % desc_cnt;
            uart->config->llp_desc[i].SARx = dma_init.u32SrcAddr;
            uart->config->llp_desc[i].DARx = dma_init.u32DestAddr + (next_idx * desc_sz);
            uart->config->llp_desc[i].DTCTLx = (desc_sz << DMA_DTCTL_CNT_POS) |
                                                (dma_init.u32BlockSize << DMA_DTCTL_BLKSIZE_POS);
            uart->config->llp_desc[i].LLPx = (uint32_t)&uart->config->llp_desc[next_idx];
            uart->config->llp_desc[i].CHCTLx = (dma_init.u32SrcAddrInc | dma_init.u32DestAddrInc |
                                                dma_init.u32DataWidth | llp_init.u32State |
                                                llp_init.u32Mode | dma_init.u32IntEn);
        }

        uart->dma_rx_llp_cnt = desc_cnt;
        uart->dma_rx_desc_sz = desc_sz;
        uart->dma_rx_last_offset = 0U;
        uart->dma_rx_last_tc_cnt = 0U;
        uart->dma_rx_hw_cnt_ok = RT_FALSE;
        uart->dma_rx_remaining_cnt = desc_sz;
        uart->dma_rx_baud = serial->config.baud_rate;
        uart->dma_rx_last_pub_tick = rt_tick_get();
        uart->dma_rx_reset_pending = RT_FALSE;

#if defined(HC32F460) && defined(BSP_UART1_RX_USING_DMA)
        if (uart_dma->Instance == CM_DMA2 && uart_dma->channel == DMA_CH0)
        {
            /* Hardware TC0 pulse counter on CM_TMRA_1 distinguishes +512 B from +4608 B
             * even when CPU interrupts are fully masked and the line was idle before the burst. */
            FCG_Fcg2PeriphClockCmd(FCG2_PERIPH_TMRA_1, ENABLE);
            WRITE_REG8(CM_TMRA_1->BCSTRL, 0U);
            WRITE_REG8(CM_TMRA_1->BCSTRH, 0U);
            WRITE_REG16(CM_TMRA_1->CNTER, 0U);
            WRITE_REG16(CM_TMRA_1->PERAR, 0xFFFFU);
            WRITE_REG16(CM_TMRA_1->HCONR, 0U);
            WRITE_REG16(CM_TMRA_1->HCDOR, 0U);
            WRITE_REG16(CM_TMRA_1->HCUPR, TMRA_HCUPR_HCUP10);
            AOS_SetTriggerEventSrc(AOS_TMRA_0, EVT_SRC_DMA2_TC0);
            WRITE_REG8(CM_TMRA_1->BCSTRL, TMRA_BCSTRL_DIR | TMRA_BCSTRL_START);
            uart->dma_rx_last_tc_cnt = READ_REG16(CM_TMRA_1->CNTER);
            uart->dma_rx_hw_cnt_ok = RT_TRUE;
        }
#endif

        /* Keep RX and RXNE requests disabled until DMA2 CH0 + AOS are confirmed armed,
         * so no byte can latch RXNE=1 in the mutex-wait/config window before CHEN==1. */
        USART_FuncCmd(uart->config->Instance, (USART_RX | USART_INT_RX), DISABLE);
        /* Initialization uart rx timeout for short-packet DMA publication */
        hc32_uart_rx_timeout(serial);

        NVIC_ClearPendingIRQ(uart_dma->irq_config.irq_num);
        NVIC_EnableIRQ(uart_dma->irq_config.irq_num);
        DMA_Cmd(uart_dma->Instance, ENABLE);
        AOS_SetTriggerEventSrc(uart_dma->trigger_select, uart_dma->trigger_event);
        if (hc32_dma_ch_cmd_serialized(uart_dma->Instance, uart_dma->channel, ENABLE) != LL_OK)
        {
            int32_t dis_ret;
            rt_bool_t ch_stopped;

            /* Stop USART DMA request source and notifications before attempting channel disable. */
            USART_FuncCmd(uart->config->Instance, (USART_RX | USART_INT_RX), DISABLE);
            NVIC_DisableIRQ(uart_dma->irq_config.irq_num);
            if (uart->config->rx_timeout != RT_NULL && uart->config->rx_timeout->TMR0_Instance != RT_NULL)
            {
                USART_FuncCmd(uart->config->Instance, (USART_RX_TIMEOUT | USART_INT_RX_TIMEOUT), DISABLE);
                NVIC_DisableIRQ(uart->config->rx_timeout->irq_config.irq_num);
                TMR0_Stop(uart->config->rx_timeout->TMR0_Instance, uart->config->rx_timeout->channel);
            }
#if defined(HC32F460) && defined(BSP_UART1_RX_USING_DMA)
            if (uart_dma->Instance == CM_DMA2 && uart_dma->channel == DMA_CH0)
            {
                CLR_REG8_BIT(CM_TMRA_1->BCSTRL, TMRA_BCSTRL_START);
                WRITE_REG16(CM_TMRA_1->HCUPR, 0U);
                WRITE_REG16(CM_TMRA_1->CNTER, 0U);
            }
#endif
            dis_ret = hc32_dma_ch_cmd_serialized(uart_dma->Instance, uart_dma->channel, DISABLE);
            ch_stopped = ((uart_dma->Instance->CHEN & (1UL << uart_dma->channel)) == 0UL) ? RT_TRUE : RT_FALSE;
            uart->dma_rx_op_fail++;
            uart->dma_rx_hw_cnt_ok = RT_FALSE;
            uart->dma_rx_active = RT_FALSE;
            if (dis_ret != LL_OK || !ch_stopped)
            {
                /* Channel could not be confirmed stopped: mark quarantined (not active) so upper layer retains FIFO. */
                uart->dma_rx_quarantined = RT_TRUE;
                return -RT_EBUSY;
            }
            uart->dma_rx_quarantined = RT_FALSE;
            return -RT_ERROR;
        }
        /* DMA channel is now armed (CHEN==1); clear any residual error/RDR bytes while RX is off,
         * then enable RX + RXNE together so the first arriving byte triggers a clean rising edge. */
        USART_ClearStatus(uart->config->Instance,
                          USART_FLAG_PARITY_ERR | USART_FLAG_FRAME_ERR | USART_FLAG_OVERRUN);
        for (i = 0U; i < 4U && USART_GetStatus(uart->config->Instance, USART_FLAG_RX_FULL) == SET; i++)
        {
            (void)USART_ReadData(uart->config->Instance);
        }
        uart->dma_rx_quarantined = RT_FALSE;
        uart->dma_rx_active = RT_TRUE;
        USART_FuncCmd(uart->config->Instance, (USART_RX | USART_INT_RX), ENABLE);
        return RT_EOK;
    }
    else if (RT_DEVICE_FLAG_DMA_TX == flag)
    {
        RT_ASSERT(RT_NULL != uart->config->dma_tx->Instance);

        uart_dma = uart->config->dma_tx;
        /* Enable DMA clock */
        FCG_DMA_CLK(uart_dma->clock, ENABLE);
        if (hc32_dma_ch_cmd_serialized(uart_dma->Instance, uart_dma->channel, DISABLE) != LL_OK)
        {
            return -RT_EBUSY;
        }

        /* Initialize DMA */
        DMA_StructInit(&dma_init);
        dma_init.u32IntEn = DMA_INT_DISABLE;
        dma_init.u32SrcAddr = 0UL;
        dma_init.u32DestAddr = (uint32_t)(&uart->config->Instance->TDR);
        dma_init.u32DataWidth = DMA_DATAWIDTH_8BIT;
        dma_init.u32BlockSize = 1UL;
        dma_init.u32TransCount = 0UL;
        dma_init.u32SrcAddrInc = DMA_SRC_ADDR_INC;
        dma_init.u32DestAddrInc = DMA_DEST_ADDR_FIX;
        DMA_Init(uart_dma->Instance, uart_dma->channel, &dma_init);

        /* Enable DMA module */
        DMA_Cmd(uart_dma->Instance, ENABLE);
        AOS_SetTriggerEventSrc(uart_dma->trigger_select, uart_dma->trigger_event);
        USART_FuncCmd(uart->config->Instance, (USART_TX | USART_INT_TX_EMPTY | USART_INT_TX_CPLT), DISABLE);
        NVIC_EnableIRQ(uart->config->tc_irq->irq_config.irq_num);
        return RT_EOK;
    }
    return -RT_EINVAL;
}

#if defined(BSP_UART1_RX_USING_DMA) || defined(BSP_UART2_RX_USING_DMA) || defined(BSP_UART3_RX_USING_DMA) || \
    defined(BSP_UART4_RX_USING_DMA) || defined(BSP_UART5_RX_USING_DMA) || defined(BSP_UART6_RX_USING_DMA) || \
    defined(BSP_UART7_RX_USING_DMA) || defined(BSP_UART8_RX_USING_DMA) || defined(BSP_UART9_RX_USING_DMA) || \
    defined(BSP_UART10_RX_USING_DMA)
static void hc32_uart_dma_rx_publish(struct hc32_uart *uart, rt_bool_t from_tc)
{
    rt_base_t level;
    struct rt_serial_device *serial;
    struct rt_serial_rx_fifo *rx_fifo;
    struct dma_config *uart_dma;
    rt_uint32_t bufsz, desc_sz, last_off, hw_off, delta_mod, dist_next, unread;
    rt_uint32_t buf_start, addr1, addr2;
    rt_uint32_t tc_flag, btc_flag, req_flag, trn_flag;
    rt_bool_t tc_latched, req_err, trn_err, cursor_err, crossed_desc;
    rt_bool_t wrapped_zero, wrapped_short, fifo_ovf, time_ambig, hw_cnt_used, hw_cnt_ovf;
    rt_uint16_t hw_tc_cnt = 0U, hw_tc1 = 0U, hw_tc2 = 0U, desc_delta = 0U;
    rt_int32_t exact_signed = 0;
    rt_uint32_t retry;
    rt_uint32_t elapsed_ms, ring_wire_ms;
    rt_tick_t now;
    void (*ovf_cb)(void) = RT_NULL;

    RT_ASSERT(RT_NULL != uart);
    RT_ASSERT(RT_NULL != uart->config->dma_rx);
    serial = &uart->serial;
    rx_fifo = (struct rt_serial_rx_fifo *)serial->serial_rx;
    if (rx_fifo == RT_NULL || !uart->dma_rx_active || uart->dma_rx_quarantined)
    {
        uart_dma = uart->config->dma_rx;
        if (uart_dma != RT_NULL && uart_dma->Instance != RT_NULL)
        {
            DMA_ClearTransCompleteStatus(uart_dma->Instance,
                                         DMA_TC_FLAG(uart_dma->channel) | DMA_BTC_FLAG(uart_dma->channel));
        }
        return;
    }

    uart_dma = uart->config->dma_rx;
    tc_flag = DMA_TC_FLAG(uart_dma->channel);
    btc_flag = DMA_BTC_FLAG(uart_dma->channel);
    req_flag = DMA_ERR_REQ_FLAG(uart_dma->channel);
    trn_flag = DMA_ERR_TRN_FLAG(uart_dma->channel);

    level = rt_hw_interrupt_disable();
    bufsz = serial->config.bufsz;
    desc_sz = (uart->dma_rx_desc_sz > 0U) ? uart->dma_rx_desc_sz : bufsz;
    buf_start = (rt_uint32_t)rx_fifo->buffer;
    last_off = uart->dma_rx_last_offset;

    req_err = (SET == DMA_GetErrStatus(uart_dma->Instance, req_flag)) ? RT_TRUE : RT_FALSE;
    trn_err = (SET == DMA_GetErrStatus(uart_dma->Instance, trn_flag)) ? RT_TRUE : RT_FALSE;
    if (req_err || trn_err)
    {
        DMA_ClearErrStatus(uart_dma->Instance, (req_err ? req_flag : 0U) | (trn_err ? trn_flag : 0U));
        if (req_err) uart->dma_rx_req_err++;
        if (trn_err) uart->dma_rx_trn_err++;
    }

    hw_cnt_used = RT_FALSE;
#if defined(HC32F460) && defined(BSP_UART1_RX_USING_DMA)
    if (uart->dma_rx_hw_cnt_ok && uart_dma->Instance == CM_DMA2 && uart_dma->channel == DMA_CH0)
    {
        hw_cnt_used = RT_TRUE;
    }
#endif

    tc_latched = from_tc ? RT_TRUE : RT_FALSE;
    addr1 = 0U;
    addr2 = 0U;
    for (retry = 0U; retry < 8U; retry++)
    {
        if (hw_cnt_used)
        {
#if defined(HC32F460) && defined(BSP_UART1_RX_USING_DMA)
            hw_tc1 = READ_REG16(CM_TMRA_1->CNTER);
#endif
        }
        addr1 = DMA_MON_DEST_ADDR(uart_dma->Instance, uart_dma->channel);
        if (!tc_latched && (SET == DMA_GetTransCompleteStatus(uart_dma->Instance, tc_flag)))
        {
            tc_latched = RT_TRUE;
        }
        if (tc_latched)
        {
            DMA_ClearTransCompleteStatus(uart_dma->Instance, tc_flag | btc_flag);
            if (!from_tc)
            {
                /* RTO already drained this TC0 boundary; clear stale pending NVIC bit too. */
                NVIC_ClearPendingIRQ(uart_dma->irq_config.irq_num);
            }
        }
        addr2 = DMA_MON_DEST_ADDR(uart_dma->Instance, uart_dma->channel);
        if (hw_cnt_used)
        {
#if defined(HC32F460) && defined(BSP_UART1_RX_USING_DMA)
            hw_tc2 = READ_REG16(CM_TMRA_1->CNTER);
#endif
        }
        if (addr1 == addr2 && (!hw_cnt_used || hw_tc1 == hw_tc2))
        {
            hw_tc_cnt = hw_tc2;
            break;
        }
        if (!tc_latched && (SET == DMA_GetTransCompleteStatus(uart_dma->Instance, tc_flag)))
        {
            tc_latched = RT_TRUE;
            DMA_ClearTransCompleteStatus(uart_dma->Instance, tc_flag | btc_flag);
        }
        hw_tc_cnt = hw_tc2;
    }

    cursor_err = RT_FALSE;
    if (addr2 == buf_start + bufsz)
    {
        hw_off = 0U;
    }
    else if (addr2 >= buf_start && addr2 < buf_start + bufsz)
    {
        hw_off = addr2 - buf_start;
    }
    else
    {
        hw_off = last_off;
        cursor_err = RT_TRUE;
        uart->dma_rx_cursor_err++;
    }

    now = rt_tick_get();
    delta_mod = (hw_off >= last_off) ? (hw_off - last_off) : (bufsz - last_off + hw_off);
    dist_next = desc_sz - (last_off % desc_sz);
    crossed_desc = (delta_mod >= dist_next) ? RT_TRUE : RT_FALSE;

    if (rx_fifo->is_full)
    {
        unread = bufsz;
    }
    else if (rx_fifo->put_index >= rx_fifo->get_index)
    {
        unread = (rt_uint32_t)(rx_fifo->put_index - rx_fifo->get_index);
    }
    else
    {
        unread = bufsz - (rt_uint32_t)(rx_fifo->get_index - rx_fifo->put_index);
    }

    hw_cnt_ovf = RT_FALSE;
    if (hw_cnt_used)
    {
        rt_uint32_t last_rem = last_off % desc_sz;
        rt_uint32_t hw_rem = hw_off % desc_sz;
        desc_delta = (rt_uint16_t)(hw_tc_cnt - uart->dma_rx_last_tc_cnt);
        exact_signed = (rt_int32_t)((rt_uint32_t)desc_delta * desc_sz) +
                       (rt_int32_t)hw_rem - (rt_int32_t)last_rem;
        if (exact_signed < 0 ||
            (((rt_uint32_t)exact_signed % bufsz) != delta_mod) ||
            (unread + (rt_uint32_t)exact_signed >= bufsz))
        {
            hw_cnt_ovf = RT_TRUE;
        }
        /* With CM_TMRA_1 counting every real DMA2_TC0 pulse, a stale pending TC ISR with
         * desc_delta == 0 and exact_signed == 0 is harmless (already published by RTO). */
        wrapped_zero = RT_FALSE;
        wrapped_short = RT_FALSE;
        fifo_ovf = (exact_signed >= 0 && (unread + (rt_uint32_t)exact_signed >= bufsz)) ? RT_TRUE : RT_FALSE;
        time_ambig = RT_FALSE;
    }
    else
    {
        elapsed_ms = (rt_uint32_t)(((rt_uint64_t)(now - uart->dma_rx_last_pub_tick) * 1000U) / RT_TICK_PER_SECOND);
        ring_wire_ms = (uart->dma_rx_baud > 0U)
                       ? (rt_uint32_t)(((rt_uint64_t)bufsz * 10U * 1000U) / uart->dma_rx_baud)
                       : 160U;
        wrapped_zero = (tc_latched && delta_mod == 0U) ? RT_TRUE : RT_FALSE;
        wrapped_short = (tc_latched && !crossed_desc) ? RT_TRUE : RT_FALSE;
        fifo_ovf = (unread + delta_mod >= bufsz) ? RT_TRUE : RT_FALSE;
        time_ambig = (tc_latched && unread > 0U && elapsed_ms >= ring_wire_ms) ? RT_TRUE : RT_FALSE;
    }

    if (req_err || trn_err || cursor_err || hw_cnt_ovf || wrapped_zero || wrapped_short || fifo_ovf || time_ambig)
    {
        if (hw_cnt_ovf || wrapped_zero || wrapped_short || fifo_ovf || time_ambig)
        {
            uart->dma_rx_ovf++;
        }
        /* Keep RT-Thread Serial V1 rx_fifo indices aligned with DMA hardware write offset
         * so the next fresh frame is read from the exact bytes DMA writes next. */
        rx_fifo->get_index = (rt_uint16_t)hw_off;
        rx_fifo->put_index = (rt_uint16_t)hw_off;
        rx_fifo->is_full = RT_FALSE;
        uart->dma_rx_last_offset = hw_off;
        if (hw_cnt_used)
        {
            uart->dma_rx_last_tc_cnt = hw_tc_cnt;
        }
        uart->dma_rx_last_pub_tick = now;
        uart->rx_epoch++;
        ovf_cb = uart->ovf_cb;
        rt_hw_interrupt_enable(level);
        if (ovf_cb != RT_NULL)
        {
            ovf_cb();
        }
        return;
    }

    if (delta_mod > 0U)
    {
        rt_uint32_t backlog = unread + delta_mod;
        if (backlog > uart->dma_rx_max_backlog)
        {
            uart->dma_rx_max_backlog = backlog;
        }
        uart->dma_rx_last_offset = hw_off;
        if (hw_cnt_used)
        {
            uart->dma_rx_last_tc_cnt = hw_tc_cnt;
        }
        uart->dma_rx_published += delta_mod;
        uart->dma_rx_last_pub_tick = now;
        rt_hw_serial_isr(serial, RT_SERIAL_EVENT_RX_DMADONE | ((int)delta_mod << 8));
    }
    else
    {
        if (hw_cnt_used)
        {
            uart->dma_rx_last_tc_cnt = hw_tc_cnt;
        }
        uart->dma_rx_last_pub_tick = now;
    }
    rt_hw_interrupt_enable(level);
}

static void hc32_uart_dma_rx_irq_handler(struct hc32_uart *uart)
{
    hc32_uart_dma_rx_publish(uart, RT_TRUE);
}

static void hc32_uart_rxto_irq_handler(struct hc32_uart *uart)
{
    hc32_uart_dma_rx_publish(uart, RT_FALSE);
    TMR0_Stop(uart->config->rx_timeout->TMR0_Instance, uart->config->rx_timeout->channel);
    USART_ClearStatus(uart->config->Instance, USART_FLAG_RX_TIMEOUT);
}
#endif

#if defined(BSP_UART1_TX_USING_DMA) || defined(BSP_UART2_TX_USING_DMA) || defined(BSP_UART3_TX_USING_DMA) || \
    defined(BSP_UART4_TX_USING_DMA) || defined(BSP_UART5_TX_USING_DMA) || defined(BSP_UART6_TX_USING_DMA) || \
    defined(BSP_UART7_TX_USING_DMA) || defined(BSP_UART8_TX_USING_DMA) || defined(BSP_UART9_TX_USING_DMA) || \
    defined(BSP_UART10_TX_USING_DMA)
static void hc32_uart_tc_irq_handler(struct hc32_uart *uart)
{
    RT_ASSERT(uart != RT_NULL);

    DMA_ClearTransCompleteStatus(uart->config->dma_tx->Instance, (DMA_FLAG_TC_CH0 | DMA_FLAG_BTC_CH0) << uart->config->dma_tx->channel);
    USART_FuncCmd(uart->config->Instance, (USART_TX | USART_INT_TX_CPLT), DISABLE);
    if (uart->serial.parent.open_flag & RT_DEVICE_FLAG_DMA_TX)
    {
        rt_hw_serial_isr(&uart->serial, RT_SERIAL_EVENT_TX_DMADONE);
    }
}
#endif
#endif

#if defined(HC32F448) || defined(HC32F472) || defined(HC32F334)
static void hc32_usart_handler(struct hc32_uart *uart)
{
    RT_ASSERT(RT_NULL != uart);

#if defined(RT_SERIAL_USING_DMA)
    if ((SET == USART_GetStatus(uart->config->Instance, USART_FLAG_RX_TIMEOUT)) &&
        (ENABLE == USART_GetFuncState(uart->config->Instance, USART_RX_TIMEOUT)) &&
        (ENABLE == INTC_GetIntSrcState(uart->config->rxto_int_src)))
    {
#if defined(BSP_UART1_RX_USING_DMA) || defined(BSP_UART2_RX_USING_DMA) || defined(BSP_UART3_RX_USING_DMA) || \
    defined(BSP_UART4_RX_USING_DMA) || defined(BSP_UART5_RX_USING_DMA)
        hc32_uart_rxto_irq_handler(uart);
#endif
    }
#endif

    if ((SET == USART_GetStatus(uart->config->Instance, USART_FLAG_RX_FULL)) &&
        (ENABLE == USART_GetFuncState(uart->config->Instance, USART_INT_RX)) &&
        (ENABLE == INTC_GetIntSrcState(uart->config->rx_int_src)))
    {
        hc32_uart_rx_irq_handler(uart);
    }

    if ((SET == USART_GetStatus(uart->config->Instance, USART_FLAG_TX_EMPTY)) &&
        (ENABLE == USART_GetFuncState(uart->config->Instance, USART_INT_TX_EMPTY)) &&
        (ENABLE == INTC_GetIntSrcState(uart->config->tx_int_src)))
    {
        hc32_uart_tx_irq_handler(uart);
    }

    if ((SET == USART_GetStatus(uart->config->Instance, (USART_FLAG_OVERRUN |
                                                         USART_FLAG_FRAME_ERR | USART_FLAG_PARITY_ERR))) &&
        (ENABLE == USART_GetFuncState(uart->config->Instance, USART_INT_RX)) &&
        (ENABLE == INTC_GetIntSrcState(uart->config->rxerr_int_src)))
    {
        hc32_uart_rxerr_irq_handler(uart);
    }
}
#endif

#if defined(BSP_USING_UART1)
#if defined(HC32F460) || defined(HC32F4A0) || defined(HC32F4A2) || defined(HC32F4A8) || defined(HC32F467)
static void hc32_uart1_rx_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_rx_irq_handler(&uart_obj[UART1_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

static void hc32_uart1_tx_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_tx_irq_handler(&uart_obj[UART1_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

static void hc32_uart1_rxerr_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_rxerr_irq_handler(&uart_obj[UART1_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}
#endif

#if defined(RT_SERIAL_USING_DMA)
#if defined(BSP_UART1_TX_USING_DMA)
static void hc32_uart1_tc_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_tc_irq_handler(&uart_obj[UART1_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

#if defined(HC32F448) || defined(HC32F472) || defined(HC32F334)
void USART1_TxComplete_Handler(void)
{
    hc32_uart1_tc_irq_handler();
}
#endif
#endif /* BSP_UART1_TX_USING_DMA */

#if defined(BSP_UART1_RX_USING_DMA)
#if defined(HC32F460) || defined(HC32F4A0) || defined(HC32F4A2) || defined(HC32F4A8) || defined(HC32F467)
static void hc32_uart1_rxto_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_rxto_irq_handler(&uart_obj[UART1_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}
#endif

static void hc32_uart1_dma_rx_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_dma_rx_irq_handler(&uart_obj[UART1_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}
#endif /* BSP_UART1_RX_USING_DMA */
#endif /* RT_SERIAL_USING_DMA */

#if defined(HC32F448) || defined(HC32F472) || defined(HC32F334)
void USART1_Handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_usart_handler(&uart_obj[UART1_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}
#endif
#endif /* BSP_USING_UART1 */

#if defined(BSP_USING_UART2)
#if defined(HC32F460) || defined(HC32F4A0) || defined(HC32F4A2) || defined(HC32F4A8) || defined(HC32F467)
static void hc32_uart2_rx_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_rx_irq_handler(&uart_obj[UART2_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

static void hc32_uart2_tx_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_tx_irq_handler(&uart_obj[UART2_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

static void hc32_uart2_rxerr_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_rxerr_irq_handler(&uart_obj[UART2_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}
#endif

#if defined(RT_SERIAL_USING_DMA)
#if defined(BSP_UART2_TX_USING_DMA)
static void hc32_uart2_tc_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_tc_irq_handler(&uart_obj[UART2_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

#if defined(HC32F448) || defined(HC32F472) || defined(HC32F334)
void USART2_TxComplete_Handler(void)
{
    hc32_uart2_tc_irq_handler();
}
#endif
#endif /* BSP_UART2_TX_USING_DMA */

#if defined(BSP_UART2_RX_USING_DMA)
#if defined(HC32F460) || defined(HC32F4A0) || defined(HC32F4A2) || defined(HC32F4A8) || defined(HC32F467)
static void hc32_uart2_rxto_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_rxto_irq_handler(&uart_obj[UART2_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}
#endif

static void hc32_uart2_dma_rx_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_dma_rx_irq_handler(&uart_obj[UART2_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}
#endif /* BSP_UART2_RX_USING_DMA */
#endif /* RT_SERIAL_USING_DMA */

#if defined(HC32F448) || defined(HC32F472) || defined(HC32F334)
void USART2_Handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_usart_handler(&uart_obj[UART2_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}
#endif
#endif /* BSP_USING_UART2 */

#if defined(BSP_USING_UART3)
#if defined(HC32F460) || defined(HC32F4A0) || defined(HC32F4A2) || defined(HC32F4A8) || defined(HC32F467)
static void hc32_uart3_rx_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_rx_irq_handler(&uart_obj[UART3_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

static void hc32_uart3_tx_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_tx_irq_handler(&uart_obj[UART3_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

static void hc32_uart3_rxerr_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_rxerr_irq_handler(&uart_obj[UART3_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

#if defined(RT_SERIAL_USING_DMA)
#if defined(BSP_UART3_TX_USING_DMA)
static void hc32_uart3_tc_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_tc_irq_handler(&uart_obj[UART3_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}
#endif /* BSP_UART3_TX_USING_DMA */

#if defined(BSP_UART3_RX_USING_DMA)
static void hc32_uart3_rxto_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_rxto_irq_handler(&uart_obj[UART3_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

static void hc32_uart3_dma_rx_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_dma_rx_irq_handler(&uart_obj[UART3_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}
#endif /* BSP_UART3_RX_USING_DMA */
#endif /* RT_SERIAL_USING_DMA */
#endif /* HC32F460, HC32F4A0, HC32F4A2, HC32F4A8, HC32F467 */

#if defined(HC32F448) || defined(HC32F472) || defined(HC32F334)
void USART3_Handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_usart_handler(&uart_obj[UART3_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}
#endif
#endif /* BSP_USING_UART3 */

#if defined(BSP_USING_UART4)
#if defined(HC32F460) || defined(HC32F4A0) || defined(HC32F4A2) || defined(HC32F4A8) || defined(HC32F467)
static void hc32_uart4_rx_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_rx_irq_handler(&uart_obj[UART4_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

static void hc32_uart4_tx_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_tx_irq_handler(&uart_obj[UART4_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

static void hc32_uart4_rxerr_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_rxerr_irq_handler(&uart_obj[UART4_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}
#endif

#if defined(RT_SERIAL_USING_DMA)
#if defined(BSP_UART4_TX_USING_DMA)
static void hc32_uart4_tc_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_tc_irq_handler(&uart_obj[UART4_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

#if defined(HC32F448) || defined(HC32F472) || defined(HC32F334)
void USART4_TxComplete_Handler(void)
{
    hc32_uart4_tc_irq_handler();
}
#endif
#endif /* BSP_UART4_TX_USING_DMA */

#if defined(BSP_UART4_RX_USING_DMA)
#if defined(HC32F460) || defined(HC32F4A8)
static void hc32_uart4_rxto_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_rxto_irq_handler(&uart_obj[UART4_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}
#endif

static void hc32_uart4_dma_rx_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_dma_rx_irq_handler(&uart_obj[UART4_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}
#endif /* BSP_UART4_RX_USING_DMA */
#endif /* RT_SERIAL_USING_DMA */

#if defined(HC32F448) || defined(HC32F472) || defined(HC32F334)
void USART4_Handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_usart_handler(&uart_obj[UART4_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}
#endif
#endif /* BSP_USING_UART4 */

#if defined(BSP_USING_UART5)
#if defined(HC32F4A0) || defined(HC32F4A2) || defined(HC32F4A8) || defined(HC32F467)
static void hc32_uart5_rx_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_rx_irq_handler(&uart_obj[UART5_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

static void hc32_uart5_tx_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_tx_irq_handler(&uart_obj[UART5_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

static void hc32_uart5_rxerr_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_rxerr_irq_handler(&uart_obj[UART5_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}
#endif

#if defined(RT_SERIAL_USING_DMA)
#if defined(BSP_UART5_TX_USING_DMA)
static void hc32_uart5_tc_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_tc_irq_handler(&uart_obj[UART5_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

#if defined(HC32F448) || defined(HC32F472)
void USART5_TxComplete_Handler(void)
{
    hc32_uart5_tc_irq_handler();
}
#endif
#endif /* BSP_UART5_TX_USING_DMA */

#if defined(BSP_UART5_RX_USING_DMA)
#if defined(HC32F4A8)
static void hc32_uart5_rxto_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_rxto_irq_handler(&uart_obj[UART5_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}
#endif

static void hc32_uart5_dma_rx_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_dma_rx_irq_handler(&uart_obj[UART5_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}
#endif /* BSP_UART5_RX_USING_DMA */
#endif /* RT_SERIAL_USING_DMA */

#if defined(HC32F448) || defined(HC32F472)
void USART5_Handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_usart_handler(&uart_obj[UART5_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}
#endif
#endif /* BSP_USING_UART5 */

#if defined(BSP_USING_UART6)
#if defined(HC32F4A0) || defined(HC32F4A2) || defined(HC32F4A8) || defined(HC32F467)
static void hc32_uart6_rx_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_rx_irq_handler(&uart_obj[UART6_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

static void hc32_uart6_tx_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_tx_irq_handler(&uart_obj[UART6_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

static void hc32_uart6_rxerr_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_rxerr_irq_handler(&uart_obj[UART6_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

#if defined(RT_SERIAL_USING_DMA)
#if defined(BSP_UART6_TX_USING_DMA)
static void hc32_uart6_tc_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_tc_irq_handler(&uart_obj[UART6_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}
#endif /* BSP_UART6_TX_USING_DMA */

#if defined(BSP_UART6_RX_USING_DMA)
static void hc32_uart6_rxto_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_rxto_irq_handler(&uart_obj[UART6_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

static void hc32_uart6_dma_rx_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_dma_rx_irq_handler(&uart_obj[UART6_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}
#endif /* BSP_UART6_RX_USING_DMA */
#endif /* RT_SERIAL_USING_DMA */
#endif /* HC32F4A0, HC32F4A2, HC32F4A8, HC32F467 */

#if defined(HC32F448) || defined(HC32F472)
void USART6_Handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_usart_handler(&uart_obj[UART6_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}
#endif
#endif /* BSP_USING_UART6 */

#if defined(BSP_USING_UART7)
static void hc32_uart7_rx_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_rx_irq_handler(&uart_obj[UART7_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

static void hc32_uart7_tx_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_tx_irq_handler(&uart_obj[UART7_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

static void hc32_uart7_rxerr_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_rxerr_irq_handler(&uart_obj[UART7_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

#if defined(RT_SERIAL_USING_DMA)
#if defined(BSP_UART7_TX_USING_DMA)
static void hc32_uart7_tc_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_tc_irq_handler(&uart_obj[UART7_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}
#endif /* BSP_UART7_TX_USING_DMA */

#if defined(BSP_UART7_RX_USING_DMA)
static void hc32_uart7_rxto_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_rxto_irq_handler(&uart_obj[UART7_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

static void hc32_uart7_dma_rx_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_dma_rx_irq_handler(&uart_obj[UART7_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}
#endif /* BSP_UART7_RX_USING_DMA */
#endif /* RT_SERIAL_USING_DMA */
#endif /* BSP_USING_UART7 */

#if defined(BSP_USING_UART8)
static void hc32_uart8_rx_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_rx_irq_handler(&uart_obj[UART8_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

static void hc32_uart8_tx_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_tx_irq_handler(&uart_obj[UART8_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

static void hc32_uart8_rxerr_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_rxerr_irq_handler(&uart_obj[UART8_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

#if defined(RT_SERIAL_USING_DMA)
#if defined(BSP_UART8_TX_USING_DMA)
static void hc32_uart8_tc_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_tc_irq_handler(&uart_obj[UART8_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}
#endif /* BSP_UART8_TX_USING_DMA */

#if defined(BSP_UART8_RX_USING_DMA)
static void hc32_uart8_rxto_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_rxto_irq_handler(&uart_obj[UART8_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

static void hc32_uart8_dma_rx_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_dma_rx_irq_handler(&uart_obj[UART8_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}
#endif /* BSP_UART8_RX_USING_DMA */
#endif /* RT_SERIAL_USING_DMA */
#endif /* BSP_USING_UART8 */

#if defined(BSP_USING_UART9)
static void hc32_uart9_rx_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_rx_irq_handler(&uart_obj[UART9_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

static void hc32_uart9_tx_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_tx_irq_handler(&uart_obj[UART9_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

static void hc32_uart9_rxerr_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_rxerr_irq_handler(&uart_obj[UART9_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

#if defined(RT_SERIAL_USING_DMA)
#if defined(BSP_UART9_TX_USING_DMA)
static void hc32_uart9_tc_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_tc_irq_handler(&uart_obj[UART9_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}
#endif /* BSP_UART9_TX_USING_DMA */

#if defined(BSP_UART9_RX_USING_DMA)
static void hc32_uart9_rxto_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_rxto_irq_handler(&uart_obj[UART9_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

static void hc32_uart9_dma_rx_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_dma_rx_irq_handler(&uart_obj[UART9_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}
#endif /* BSP_UART9_RX_USING_DMA */
#endif /* RT_SERIAL_USING_DMA */
#endif /* BSP_USING_UART9 */

#if defined(BSP_USING_UART10)
static void hc32_uart10_rx_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_rx_irq_handler(&uart_obj[UART10_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

static void hc32_uart10_tx_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_tx_irq_handler(&uart_obj[UART10_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

static void hc32_uart10_rxerr_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_rxerr_irq_handler(&uart_obj[UART10_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

#if defined(RT_SERIAL_USING_DMA)
#if defined(BSP_UART10_TX_USING_DMA)
static void hc32_uart10_tc_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_tc_irq_handler(&uart_obj[UART10_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}
#endif /* BSP_UART10_TX_USING_DMA */

#if defined(BSP_UART10_RX_USING_DMA)
static void hc32_uart10_rxto_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_rxto_irq_handler(&uart_obj[UART10_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}

static void hc32_uart10_dma_rx_irq_handler(void)
{
    /* enter interrupt */
    rt_interrupt_enter();

    hc32_uart_dma_rx_irq_handler(&uart_obj[UART10_INDEX]);

    /* leave interrupt */
    rt_interrupt_leave();
}
#endif /* BSP_UART10_RX_USING_DMA */
#endif /* RT_SERIAL_USING_DMA */
#endif /* BSP_USING_UART10 */

/**
  * @brief  This function gets dma witch uart used infomation include unit,
  *         channel, interrupt etc.
  * @param  None
  * @retval None
  */
static void hc32_uart_get_dma_info(void)
{
#ifdef BSP_USING_UART1
    uart_obj[UART1_INDEX].uart_dma_flag = 0;
#ifdef BSP_UART1_RX_USING_DMA
    uart_obj[UART1_INDEX].uart_dma_flag |= RT_DEVICE_FLAG_DMA_RX;
    static struct dma_config uart1_dma_rx = UART1_DMA_RX_CONFIG;
    static struct hc32_uart_rxto uart1_rx_timeout = UART1_RXTO_CONFIG;
    uart1_dma_rx.irq_callback = hc32_uart1_dma_rx_irq_handler;
#if defined(HC32F460) || defined(HC32F4A0) || defined(HC32F4A2) || defined(HC32F4A8) || defined(HC32F467)
    uart1_rx_timeout.irq_callback = hc32_uart1_rxto_irq_handler;
#endif
    uart_config[UART1_INDEX].rx_timeout = &uart1_rx_timeout;
    uart_config[UART1_INDEX].dma_rx = &uart1_dma_rx;
#endif
#ifdef BSP_UART1_TX_USING_DMA
    uart_obj[UART1_INDEX].uart_dma_flag |= RT_DEVICE_FLAG_DMA_TX;
    static struct dma_config uart1_dma_tx = UART1_DMA_TX_CONFIG;
    uart_config[UART1_INDEX].dma_tx = &uart1_dma_tx;
    static struct hc32_uart_irq_config uart1_tc_irq = UART1_TX_CPLT_CONFIG;
    uart1_tc_irq.irq_callback = hc32_uart1_tc_irq_handler;
    uart_config[UART1_INDEX].tc_irq = &uart1_tc_irq;
#endif
#endif

#ifdef BSP_USING_UART2
    uart_obj[UART2_INDEX].uart_dma_flag = 0;
#ifdef BSP_UART2_RX_USING_DMA
    uart_obj[UART2_INDEX].uart_dma_flag |= RT_DEVICE_FLAG_DMA_RX;
    static struct dma_config uart2_dma_rx = UART2_DMA_RX_CONFIG;
    static struct hc32_uart_rxto uart2_rx_timeout = UART2_RXTO_CONFIG;
    uart2_dma_rx.irq_callback = hc32_uart2_dma_rx_irq_handler;
#if defined(HC32F460) || defined(HC32F4A0) || defined(HC32F4A2) || defined(HC32F4A8) || defined(HC32F467)
    uart2_rx_timeout.irq_callback = hc32_uart2_rxto_irq_handler;
#endif
    uart_config[UART2_INDEX].rx_timeout = &uart2_rx_timeout;
    uart_config[UART2_INDEX].dma_rx = &uart2_dma_rx;
#endif
#ifdef BSP_UART2_TX_USING_DMA
    uart_obj[UART2_INDEX].uart_dma_flag |= RT_DEVICE_FLAG_DMA_TX;
    static struct dma_config uart2_dma_tx = UART2_DMA_TX_CONFIG;
    uart_config[UART2_INDEX].dma_tx = &uart2_dma_tx;
    static struct hc32_uart_irq_config uart2_tc_irq = UART2_TX_CPLT_CONFIG;
    uart2_tc_irq.irq_callback = hc32_uart2_tc_irq_handler;
    uart_config[UART2_INDEX].tc_irq = &uart2_tc_irq;
#endif
#endif

#ifdef BSP_USING_UART3
    uart_obj[UART3_INDEX].uart_dma_flag = 0;
#ifdef BSP_UART3_RX_USING_DMA
    uart_obj[UART3_INDEX].uart_dma_flag |= RT_DEVICE_FLAG_DMA_RX;
    static struct dma_config uart3_dma_rx = UART3_DMA_RX_CONFIG;
    static struct hc32_uart_rxto uart3_rx_timeout = UART3_RXTO_CONFIG;
    uart3_dma_rx.irq_callback = hc32_uart3_dma_rx_irq_handler;
    uart3_rx_timeout.irq_callback = hc32_uart3_rxto_irq_handler;
    uart_config[UART3_INDEX].rx_timeout = &uart3_rx_timeout;
    uart_config[UART3_INDEX].dma_rx = &uart3_dma_rx;
#endif
#ifdef BSP_UART3_TX_USING_DMA
    uart_obj[UART3_INDEX].uart_dma_flag |= RT_DEVICE_FLAG_DMA_TX;
    static struct dma_config uart3_dma_tx = UART3_DMA_TX_CONFIG;
    uart_config[UART3_INDEX].dma_tx = &uart3_dma_tx;
    static struct hc32_uart_irq_config uart3_tc_irq = UART3_TX_CPLT_CONFIG;
    uart3_tc_irq.irq_callback = hc32_uart3_tc_irq_handler;
    uart_config[UART3_INDEX].tc_irq = &uart3_tc_irq;
#endif
#endif

#ifdef BSP_USING_UART4
    uart_obj[UART4_INDEX].uart_dma_flag = 0;
#ifdef BSP_UART4_RX_USING_DMA
    uart_obj[UART4_INDEX].uart_dma_flag |= RT_DEVICE_FLAG_DMA_RX;
    static struct dma_config uart4_dma_rx = UART4_DMA_RX_CONFIG;
    static struct hc32_uart_rxto uart4_rx_timeout = UART4_RXTO_CONFIG;
    uart4_dma_rx.irq_callback = hc32_uart4_dma_rx_irq_handler;
#if defined(HC32F460) || defined(HC32F4A8)
    uart4_rx_timeout.irq_callback = hc32_uart4_rxto_irq_handler;
#endif
    uart_config[UART4_INDEX].rx_timeout = &uart4_rx_timeout;
    uart_config[UART4_INDEX].dma_rx = &uart4_dma_rx;
#endif
#ifdef BSP_UART4_TX_USING_DMA
    uart_obj[UART4_INDEX].uart_dma_flag |= RT_DEVICE_FLAG_DMA_TX;
    static struct dma_config uart4_dma_tx = UART4_DMA_TX_CONFIG;
    uart_config[UART4_INDEX].dma_tx = &uart4_dma_tx;
    static struct hc32_uart_irq_config uart4_tc_irq = UART4_TX_CPLT_CONFIG;
    uart4_tc_irq.irq_callback = hc32_uart4_tc_irq_handler;
    uart_config[UART4_INDEX].tc_irq = &uart4_tc_irq;
#endif
#endif

#ifdef BSP_USING_UART5
    uart_obj[UART5_INDEX].uart_dma_flag = 0;
#ifdef BSP_UART5_RX_USING_DMA
    uart_obj[UART5_INDEX].uart_dma_flag |= RT_DEVICE_FLAG_DMA_RX;
    static struct dma_config uart5_dma_rx = UART5_DMA_RX_CONFIG;
    static struct hc32_uart_rxto uart5_rx_timeout = UART5_RXTO_CONFIG;
    uart5_dma_rx.irq_callback = hc32_uart5_dma_rx_irq_handler;
#if defined(HC32F4A8)
    uart5_rx_timeout.irq_callback = hc32_uart5_rxto_irq_handler;
#endif
    uart_config[UART5_INDEX].rx_timeout = &uart5_rx_timeout;
    uart_config[UART5_INDEX].dma_rx = &uart5_dma_rx;
#endif
#ifdef BSP_UART5_TX_USING_DMA
    uart_obj[UART5_INDEX].uart_dma_flag |= RT_DEVICE_FLAG_DMA_TX;
    static struct dma_config uart5_dma_tx = UART5_DMA_TX_CONFIG;
    uart_config[UART5_INDEX].dma_tx = &uart5_dma_tx;
    static struct hc32_uart_irq_config uart5_tc_irq = UART5_TX_CPLT_CONFIG;
    uart5_tc_irq.irq_callback = hc32_uart5_tc_irq_handler;
    uart_config[UART5_INDEX].tc_irq = &uart5_tc_irq;
#endif
#endif

#ifdef BSP_USING_UART6
    uart_obj[UART6_INDEX].uart_dma_flag = 0;
#ifdef BSP_UART6_RX_USING_DMA
    uart_obj[UART6_INDEX].uart_dma_flag |= RT_DEVICE_FLAG_DMA_RX;
    static struct dma_config uart6_dma_rx = UART6_DMA_RX_CONFIG;
    static struct hc32_uart_rxto uart6_rx_timeout = UART6_RXTO_CONFIG;
    uart6_dma_rx.irq_callback = hc32_uart6_dma_rx_irq_handler;
    uart6_rx_timeout.irq_callback = hc32_uart6_rxto_irq_handler;
    uart_config[UART6_INDEX].rx_timeout = &uart6_rx_timeout;
    uart_config[UART6_INDEX].dma_rx = &uart6_dma_rx;
#endif
#ifdef BSP_UART6_TX_USING_DMA
    uart_obj[UART6_INDEX].uart_dma_flag |= RT_DEVICE_FLAG_DMA_TX;
    static struct dma_config uart6_dma_tx = UART6_DMA_TX_CONFIG;
    uart_config[UART6_INDEX].dma_tx = &uart6_dma_tx;
    static struct hc32_uart_irq_config uart6_tc_irq = UART6_TX_CPLT_CONFIG;
    uart6_tc_irq.irq_callback = hc32_uart6_tc_irq_handler;
    uart_config[UART6_INDEX].tc_irq = &uart6_tc_irq;
#endif
#endif

#ifdef BSP_USING_UART7
    uart_obj[UART7_INDEX].uart_dma_flag = 0;
#ifdef BSP_UART7_RX_USING_DMA
    uart_obj[UART7_INDEX].uart_dma_flag |= RT_DEVICE_FLAG_DMA_RX;
    static struct dma_config uart7_dma_rx = UART7_DMA_RX_CONFIG;
    static struct hc32_uart_rxto uart7_rx_timeout = UART7_RXTO_CONFIG;
    uart7_dma_rx.irq_callback = hc32_uart7_dma_rx_irq_handler;
    uart7_rx_timeout.irq_callback = hc32_uart7_rxto_irq_handler;
    uart_config[UART7_INDEX].rx_timeout = &uart7_rx_timeout;
    uart_config[UART7_INDEX].dma_rx = &uart7_dma_rx;
#endif
#ifdef BSP_UART7_TX_USING_DMA
    uart_obj[UART7_INDEX].uart_dma_flag |= RT_DEVICE_FLAG_DMA_TX;
    static struct dma_config uart7_dma_tx = UART7_DMA_TX_CONFIG;
    uart_config[UART7_INDEX].dma_tx = &uart7_dma_tx;
    static struct hc32_uart_irq_config uart7_tc_irq = UART7_TX_CPLT_CONFIG;
    uart7_tc_irq.irq_callback = hc32_uart7_tc_irq_handler;
    uart_config[UART7_INDEX].tc_irq = &uart7_tc_irq;
#endif
#endif

#ifdef BSP_USING_UART8
    uart_obj[UART8_INDEX].uart_dma_flag = 0;
#ifdef BSP_UART8_RX_USING_DMA
    uart_obj[UART8_INDEX].uart_dma_flag |= RT_DEVICE_FLAG_DMA_RX;
    static struct dma_config uart8_dma_rx = UART8_DMA_RX_CONFIG;
    static struct hc32_uart_rxto uart8_rx_timeout = UART8_RXTO_CONFIG;
    uart8_dma_rx.irq_callback = hc32_uart8_dma_rx_irq_handler;
    uart8_rx_timeout.irq_callback = hc32_uart8_rxto_irq_handler;
    uart_config[UART8_INDEX].rx_timeout = &uart8_rx_timeout;
    uart_config[UART8_INDEX].dma_rx = &uart8_dma_rx;
#endif
#ifdef BSP_UART8_TX_USING_DMA
    uart_obj[UART8_INDEX].uart_dma_flag |= RT_DEVICE_FLAG_DMA_TX;
    static struct dma_config uart8_dma_tx = UART8_DMA_TX_CONFIG;
    uart_config[UART8_INDEX].dma_tx = &uart8_dma_tx;
    static struct hc32_uart_irq_config uart8_tc_irq = UART8_TX_CPLT_CONFIG;
    uart8_tc_irq.irq_callback = hc32_uart8_tc_irq_handler;
    uart_config[UART8_INDEX].tc_irq = &uart8_tc_irq;
#endif
#endif

#ifdef BSP_USING_UART9
    uart_obj[UART9_INDEX].uart_dma_flag = 0;
#ifdef BSP_UART9_RX_USING_DMA
    uart_obj[UART9_INDEX].uart_dma_flag |= RT_DEVICE_FLAG_DMA_RX;
    static struct dma_config uart9_dma_rx = UART9_DMA_RX_CONFIG;
    static struct hc32_uart_rxto uart9_rx_timeout = UART9_RXTO_CONFIG;
    uart9_dma_rx.irq_callback = hc32_uart9_dma_rx_irq_handler;
    uart9_rx_timeout.irq_callback = hc32_uart9_rxto_irq_handler;
    uart_config[UART9_INDEX].rx_timeout = &uart9_rx_timeout;
    uart_config[UART9_INDEX].dma_rx = &uart9_dma_rx;
#endif
#ifdef BSP_UART9_TX_USING_DMA
    uart_obj[UART9_INDEX].uart_dma_flag |= RT_DEVICE_FLAG_DMA_TX;
    static struct dma_config uart9_dma_tx = UART9_DMA_TX_CONFIG;
    uart_config[UART9_INDEX].dma_tx = &uart9_dma_tx;
    static struct hc32_uart_irq_config uart9_tc_irq = UART9_TX_CPLT_CONFIG;
    uart9_tc_irq.irq_callback = hc32_uart9_tc_irq_handler;
    uart_config[UART9_INDEX].tc_irq = &uart9_tc_irq;
#endif
#endif

#ifdef BSP_USING_UART10
    uart_obj[UART10_INDEX].uart_dma_flag = 0;
#ifdef BSP_UART10_RX_USING_DMA
    uart_obj[UART10_INDEX].uart_dma_flag |= RT_DEVICE_FLAG_DMA_RX;
    static struct dma_config uart10_dma_rx = UART10_DMA_RX_CONFIG;
    static struct hc32_uart_rxto uart10_rx_timeout = UART10_RXTO_CONFIG;
    uart10_dma_rx.irq_callback = hc32_uart10_dma_rx_irq_handler;
    uart10_rx_timeout.irq_callback = hc32_uart10_rxto_irq_handler;
    uart_config[UART10_INDEX].rx_timeout = &uart10_rx_timeout;
    uart_config[UART10_INDEX].dma_rx = &uart10_dma_rx;
#endif
#ifdef BSP_UART10_TX_USING_DMA
    uart_obj[UART10_INDEX].uart_dma_flag |= RT_DEVICE_FLAG_DMA_TX;
    static struct dma_config uart10_dma_tx = UART10_DMA_TX_CONFIG;
    uart_config[UART10_INDEX].dma_tx = &uart10_dma_tx;
    static struct hc32_uart_irq_config uart10_tc_irq = UART10_TX_CPLT_CONFIG;
    uart10_tc_irq.irq_callback = hc32_uart10_tc_irq_handler;
    uart_config[UART10_INDEX].tc_irq = &uart10_tc_irq;
#endif
#endif
}

#if defined(HC32F460) || defined(HC32F4A0) || defined(HC32F4A2) || defined(HC32F4A8) || defined(HC32F467)
/**
  * @brief  This function gets uart irq handle.
  * @param  None
  * @retval None
  */
static void hc32_get_uart_callback(void)
{
#ifdef BSP_USING_UART1
    uart_config[UART1_INDEX].rxerr_irq.irq_callback = hc32_uart1_rxerr_irq_handler;
    uart_config[UART1_INDEX].rx_irq.irq_callback = hc32_uart1_rx_irq_handler;
    uart_config[UART1_INDEX].tx_irq.irq_callback = hc32_uart1_tx_irq_handler;
#endif
#ifdef BSP_USING_UART2
    uart_config[UART2_INDEX].rxerr_irq.irq_callback = hc32_uart2_rxerr_irq_handler;
    uart_config[UART2_INDEX].rx_irq.irq_callback = hc32_uart2_rx_irq_handler;
    uart_config[UART2_INDEX].tx_irq.irq_callback = hc32_uart2_tx_irq_handler;
#endif
#ifdef BSP_USING_UART3
    uart_config[UART3_INDEX].rxerr_irq.irq_callback = hc32_uart3_rxerr_irq_handler;
    uart_config[UART3_INDEX].rx_irq.irq_callback = hc32_uart3_rx_irq_handler;
    uart_config[UART3_INDEX].tx_irq.irq_callback = hc32_uart3_tx_irq_handler;
#endif
#ifdef BSP_USING_UART4
    uart_config[UART4_INDEX].rxerr_irq.irq_callback = hc32_uart4_rxerr_irq_handler;
    uart_config[UART4_INDEX].rx_irq.irq_callback = hc32_uart4_rx_irq_handler;
    uart_config[UART4_INDEX].tx_irq.irq_callback = hc32_uart4_tx_irq_handler;
#endif
#ifdef BSP_USING_UART5
    uart_config[UART5_INDEX].rxerr_irq.irq_callback = hc32_uart5_rxerr_irq_handler;
    uart_config[UART5_INDEX].rx_irq.irq_callback = hc32_uart5_rx_irq_handler;
    uart_config[UART5_INDEX].tx_irq.irq_callback = hc32_uart5_tx_irq_handler;
#endif
#ifdef BSP_USING_UART6
    uart_config[UART6_INDEX].rxerr_irq.irq_callback = hc32_uart6_rxerr_irq_handler;
    uart_config[UART6_INDEX].rx_irq.irq_callback = hc32_uart6_rx_irq_handler;
    uart_config[UART6_INDEX].tx_irq.irq_callback = hc32_uart6_tx_irq_handler;
#endif
#ifdef BSP_USING_UART7
    uart_config[UART7_INDEX].rxerr_irq.irq_callback = hc32_uart7_rxerr_irq_handler;
    uart_config[UART7_INDEX].rx_irq.irq_callback = hc32_uart7_rx_irq_handler;
    uart_config[UART7_INDEX].tx_irq.irq_callback = hc32_uart7_tx_irq_handler;
#endif
#ifdef BSP_USING_UART8
    uart_config[UART8_INDEX].rxerr_irq.irq_callback = hc32_uart8_rxerr_irq_handler;
    uart_config[UART8_INDEX].rx_irq.irq_callback = hc32_uart8_rx_irq_handler;
    uart_config[UART8_INDEX].tx_irq.irq_callback = hc32_uart8_tx_irq_handler;
#endif
#ifdef BSP_USING_UART9
    uart_config[UART9_INDEX].rxerr_irq.irq_callback = hc32_uart9_rxerr_irq_handler;
    uart_config[UART9_INDEX].rx_irq.irq_callback = hc32_uart9_rx_irq_handler;
    uart_config[UART9_INDEX].tx_irq.irq_callback = hc32_uart9_tx_irq_handler;
#endif
#ifdef BSP_USING_UART10
    uart_config[UART10_INDEX].rxerr_irq.irq_callback = hc32_uart10_rxerr_irq_handler;
    uart_config[UART10_INDEX].rx_irq.irq_callback = hc32_uart10_rx_irq_handler;
    uart_config[UART10_INDEX].tx_irq.irq_callback = hc32_uart10_tx_irq_handler;
#endif
}
#endif

static const struct rt_uart_ops hc32_uart_ops = {
    .configure = hc32_configure,
    .control = hc32_control,
    .putc = hc32_putc,
    .getc = hc32_getc,
    .dma_transmit = hc32_dma_transmit
};

int rt_hw_usart_init(void)
{
    rt_err_t result = RT_EOK;
    rt_size_t obj_num = sizeof(uart_obj) / sizeof(struct hc32_uart);
    struct serial_configure config = RT_SERIAL_CONFIG_DEFAULT;

    hc32_uart_get_dma_info();
#ifdef RT_SERIAL_USING_DMA
    if (!s_dma_ch_cmd_lock_ready)
    {
        rt_mutex_init(&s_dma_ch_cmd_lock, "dmach_lk", RT_IPC_FLAG_PRIO);
        s_dma_ch_cmd_lock_ready = RT_TRUE;
    }
#endif
#if defined(HC32F460) || defined(HC32F4A0) || defined(HC32F4A2) || defined(HC32F4A8) || defined(HC32F467)
    hc32_get_uart_callback();
#endif
    for (int i = 0; i < obj_num; i++)
    {
        /* init UART object */
        uart_obj[i].serial.ops = &hc32_uart_ops;
        uart_obj[i].serial.config = config;
        uart_obj[i].config = &uart_config[i];
#if defined(HC32F460) || defined(HC32F4A0) || defined(HC32F4A2) || defined(HC32F4A8) || defined(HC32F467)
        /* register the handle */
        hc32_install_irq_handler(&uart_config[i].rxerr_irq.irq_config, uart_config[i].rxerr_irq.irq_callback, RT_FALSE);
#endif
#ifdef RT_SERIAL_USING_DMA
        if (uart_obj[i].uart_dma_flag & RT_DEVICE_FLAG_DMA_RX)
        {
            hc32_install_irq_handler(&uart_config[i].dma_rx->irq_config, uart_config[i].dma_rx->irq_callback, RT_FALSE);
#if defined(HC32F460) || defined(HC32F4A0) || defined(HC32F4A2) || defined(HC32F4A8) || defined(HC32F467)
            hc32_install_irq_handler(&uart_config[i].rx_timeout->irq_config, uart_config[i].rx_timeout->irq_callback, RT_FALSE);
#endif
        }
        if (uart_obj[i].uart_dma_flag & RT_DEVICE_FLAG_DMA_TX)
        {
            hc32_install_irq_handler(&uart_config[i].tc_irq->irq_config, uart_config[i].tc_irq->irq_callback, RT_FALSE);
        }
#endif
        /* register UART device */
        result = rt_hw_serial_register(&uart_obj[i].serial,
                                       uart_obj[i].config->name,
                                       (RT_DEVICE_FLAG_RDWR |
                                        RT_DEVICE_FLAG_INT_RX |
                                        RT_DEVICE_FLAG_INT_TX |
                                        uart_obj[i].uart_dma_flag),
                                       &uart_obj[i]);
        RT_ASSERT(result == RT_EOK);
    }

    return result;
}

#endif

#endif /* RT_USING_SERIAL */

/*******************************************************************************
 * EOF (not truncated)
 ******************************************************************************/
