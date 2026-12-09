#include <assert.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define DMA_BUF_SIZE 1024U

typedef uint32_t rt_uint32_t;
typedef uint16_t rt_uint16_t;
typedef uint8_t rt_uint8_t;
typedef size_t rt_size_t;
typedef uint32_t rt_tick_t;
typedef int rt_bool_t;
#define RT_TRUE 1
#define RT_FALSE 0
#define RT_NULL NULL

typedef enum { RESET = 0, SET = 1 } en_flag_status_t;

#define CM_USART3 ((void *)0x1)
#define CM_DMA1   ((void *)0x2)
#define DMA_CH2   2U
#define DISABLE   0U
#define ENABLE    1U

#define USART_FLAG_OVERRUN     0x01U
#define USART_FLAG_FRAME_ERR   0x02U
#define USART_FLAG_PARITY_ERR  0x04U
#define USART_FLAG_RX_FULL     0x08U
#define DMA_FLAG_TC_CH2        0x01U
#define DMA_FLAG_BTC_CH2       0x02U

static int s_dummy_dev = 1;
static void *_ntn_dev = &s_dummy_dev;
static volatile rt_bool_t _upgrade_uart = RT_TRUE;
static rt_uint32_t _upgrade_baud = 1500000U;
static rt_uint8_t _upgrade_buf[DMA_BUF_SIZE];
static rt_uint16_t _upgrade_dma_tail;
static rt_bool_t _upgrade_rx_overrun;

static rt_uint32_t s_dma_dest_offset;
static rt_uint32_t s_dma_rem;
static rt_bool_t s_dma_en;
static rt_bool_t s_dma_tc;
static rt_bool_t s_usart_rx_full;
static rt_uint8_t s_usart_rdr;
static rt_uint32_t s_usart_err_flags;
static rt_uint32_t s_tick_ms;
static rt_uint32_t s_poll_step_ms = 1U;
static rt_uint32_t s_inject_err_on_dma_poll = 0U;

typedef struct {
    const rt_uint8_t *bytes;
    rt_size_t len;
    rt_size_t pos;
    rt_uint32_t deliver_at_ms;
} sim_stream_t;

static sim_stream_t s_stream;

static void sim_push_bytes(const rt_uint8_t *data, rt_size_t len)
{
    rt_size_t i;
    for (i = 0U; i < len; ++i)
    {
        if (s_dma_en && s_dma_rem > 0U && s_dma_dest_offset < DMA_BUF_SIZE)
        {
            _upgrade_buf[s_dma_dest_offset++] = data[i];
            s_dma_rem--;
            if (s_dma_rem == 0U)
                s_dma_tc = RT_TRUE;
        }
        else
        {
            if (s_usart_rx_full)
                s_usart_err_flags |= USART_FLAG_OVERRUN;
            s_usart_rdr = data[i];
            s_usart_rx_full = RT_TRUE;
        }
    }
}

static void sim_reset(void)
{
    memset(_upgrade_buf, 0, sizeof(_upgrade_buf));
    _upgrade_dma_tail = 0U;
    _upgrade_rx_overrun = RT_FALSE;
    s_dma_dest_offset = 0U;
    s_dma_rem = DMA_BUF_SIZE;
    s_dma_en = RT_TRUE;
    s_dma_tc = RT_FALSE;
    s_usart_rx_full = RT_FALSE;
    s_usart_rdr = 0U;
    s_usart_err_flags = 0U;
    s_tick_ms = 0U;
    s_poll_step_ms = 1U;
    s_inject_err_on_dma_poll = 0U;
    memset(&s_stream, 0, sizeof(s_stream));
}

/* HC32 LL & RT-Thread stubs for ntn_upgrade_dma_rx.inc */
static rt_tick_t rt_tick_get(void) { return s_tick_ms; }
static rt_tick_t rt_tick_from_millisecond(rt_uint32_t ms) { return ms; }
static void rt_thread_mdelay(rt_uint32_t ms)
{
    (void)ms;
    s_tick_ms += s_poll_step_ms;
    if (s_stream.bytes != NULL && s_stream.pos < s_stream.len && s_tick_ms >= s_stream.deliver_at_ms)
    {
        sim_push_bytes(s_stream.bytes + s_stream.pos, s_stream.len - s_stream.pos);
        s_stream.pos = s_stream.len;
    }
}
static void rt_kprintf(const char *fmt, ...) { (void)fmt; }

static en_flag_status_t USART_GetStatus(void *u, rt_uint32_t flag)
{
    (void)u;
    if (flag == USART_FLAG_RX_FULL)
        return s_usart_rx_full ? SET : RESET;
    return (s_usart_err_flags & flag) ? SET : RESET;
}
static rt_uint8_t USART_ReadData(void *u)
{
    (void)u;
    s_usart_rx_full = RT_FALSE;
    return s_usart_rdr;
}
static void USART_ClearStatus(void *u, rt_uint32_t flags)
{
    (void)u;
    s_usart_err_flags &= ~flags;
}
static rt_uint32_t DMA_GetTransCount(void *d, rt_uint8_t ch)
{
    (void)d;
    (void)ch;
    /* Simulates hardware byte + FE/ORE/PE arriving right after initial USART_GetStatus */
    if (s_inject_err_on_dma_poll != 0U)
    {
        s_usart_err_flags |= s_inject_err_on_dma_poll;
        s_inject_err_on_dma_poll = 0U;
    }
    if (s_stream.bytes != NULL && s_stream.pos < s_stream.len && s_tick_ms >= s_stream.deliver_at_ms)
    {
        sim_push_bytes(s_stream.bytes + s_stream.pos, s_stream.len - s_stream.pos);
        s_stream.pos = s_stream.len;
    }
    return s_dma_rem;
}
static en_flag_status_t DMA_GetTransCompleteStatus(void *d, rt_uint32_t flag)
{
    (void)d;
    (void)flag;
    return s_dma_tc ? SET : RESET;
}
static void DMA_ClearTransCompleteStatus(void *d, rt_uint32_t flag)
{
    (void)d;
    (void)flag;
    s_dma_tc = RT_FALSE;
}
static void DMA_ChCmd(void *d, rt_uint8_t ch, rt_uint32_t cmd)
{
    (void)d;
    (void)ch;
    s_dma_en = (cmd == ENABLE);
}
static int DMA_SetDestAddr(void *d, rt_uint8_t ch, rt_uint32_t addr)
{
    (void)d;
    (void)ch;
    s_dma_dest_offset = (rt_uint32_t)(addr - (rt_uint32_t)(uintptr_t)_upgrade_buf);
    return 0;
}
static int DMA_SetTransCount(void *d, rt_uint8_t ch, rt_uint16_t cnt)
{
    (void)d;
    (void)ch;
    s_dma_rem = cnt;
    return 0;
}

/* Compile the exact production function */
#include "ntn_upgrade_dma_rx.inc"

int main(void)
{
    rt_uint8_t out[2048];
    rt_uint8_t payload[2048];
    rt_size_t i;

    for (i = 0U; i < sizeof(payload); ++i)
        payload[i] = (rt_uint8_t)((i * 37U + 11U) & 0xFFU);

    /* 1. 32 B response with 6 ms poll interval after 1,000 B consumed & re-armed */
    sim_reset();
    sim_push_bytes(payload, 1000U);
    assert(ntn_upgrade_uart_read(out, 1000U, 100U) == 1000U);
    assert(!_upgrade_rx_overrun);
    assert(_upgrade_dma_tail == 0U);
    s_poll_step_ms = 6U;
    s_stream.bytes = payload + 1000U;
    s_stream.len = 32U;
    s_stream.pos = 0U;
    s_stream.deliver_at_ms = s_tick_ms + 6U;
    assert(ntn_upgrade_uart_read(out + 1000U, 32U, 100U) == 32U);
    assert(!_upgrade_rx_overrun);
    assert(memcmp(out, payload, 1032U) == 0);

    /* 2. 1,280 B received before first poll in 1,024 B buffer -> overflow */
    sim_reset();
    sim_push_bytes(payload, 1280U);
    assert(ntn_upgrade_uart_read(out, 256U, 100U) == 0U);
    assert(_upgrade_rx_overrun == RT_TRUE);

    /* 3. Slow erase ACK (2,950 ms within 3,000 ms timeout) */
    sim_reset();
    s_poll_step_ms = 10U;
    payload[0] = 0x06U;
    s_stream.bytes = payload;
    s_stream.len = 1U;
    s_stream.pos = 0U;
    s_stream.deliver_at_ms = 2950U;
    assert(ntn_upgrade_uart_read(out, 1U, 3000U) == 1U);
    assert(out[0] == 0x06U);
    assert(!_upgrade_rx_overrun);

    /* 4. Employee 1 race repro: FE/ORE/PE arrives AFTER initial USART check while 0x06 ACK lands */
    {
        static const rt_uint32_t err_cases[] = {
            USART_FLAG_FRAME_ERR, USART_FLAG_OVERRUN, USART_FLAG_PARITY_ERR
        };
        for (i = 0U; i < 3U; ++i)
        {
            rt_uint8_t ack = 0x06U;
            sim_reset();
            sim_push_bytes(&ack, 1U);
            s_inject_err_on_dma_poll = err_cases[i];
            assert(ntn_upgrade_uart_read(out, 1U, 50U) == 0U);
            assert(_upgrade_rx_overrun == RT_TRUE);
            /* Latch persists until explicit flush/start */
            assert(ntn_upgrade_uart_read(out, 1U, 50U) == 0U);
            assert(_upgrade_rx_overrun == RT_TRUE);
        }
    }

    /* 5. Continuous stream > 1,024 B (1,600 B read in 16 B chunks with auto-rearm) */
    sim_reset();
    for (i = 0U; i < sizeof(payload); ++i)
        payload[i] = (rt_uint8_t)((i * 19U + 3U) & 0xFFU);
    for (i = 0U; i < 1600U; i += 16U)
    {
        sim_push_bytes(payload + i, 16U);
        assert(ntn_upgrade_uart_read(out + i, 16U, 50U) == 16U);
        assert(!_upgrade_rx_overrun);
    }
    assert(memcmp(out, payload, 1600U) == 0);

    printf("PASS: test_ntn_dma_ring (production ntn_upgrade_uart_read, 5 suites incl. post-check FE/ORE/PE)\n");
    return 0;
}
