#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define DMA_BUF_SIZE 1024U

typedef uint32_t rt_uint32_t;
typedef uint16_t rt_uint16_t;
typedef uint8_t rt_uint8_t;
typedef size_t rt_size_t;
typedef int rt_bool_t;
#define RT_TRUE 1
#define RT_FALSE 0

/* Simulated hardware registers & DMA state matching ntn_ms150.c */
static rt_uint8_t s_dma_buf[DMA_BUF_SIZE];
static rt_uint16_t s_dma_tail;
static rt_bool_t s_rx_overrun;
static rt_uint32_t s_dma_dest_offset;
static rt_uint32_t s_dma_rem;
static rt_bool_t s_dma_en;
static rt_bool_t s_dma_tc;

static rt_bool_t s_usart_rx_full;
static rt_uint8_t s_usart_rdr;
static rt_bool_t s_usart_ore;
static rt_bool_t s_usart_fe;
static rt_bool_t s_usart_pe;
static rt_uint32_t s_tick_ms;

/* Simulated timed UART stream */
typedef struct {
    const rt_uint8_t *bytes;
    rt_size_t len;
    rt_size_t pos;
    rt_uint32_t deliver_at_ms;
} sim_stream_t;

static sim_stream_t s_stream;

static void sim_reset(void)
{
    memset(s_dma_buf, 0, sizeof(s_dma_buf));
    s_dma_tail = 0U;
    s_rx_overrun = RT_FALSE;
    s_dma_dest_offset = 0U;
    s_dma_rem = DMA_BUF_SIZE;
    s_dma_en = RT_TRUE;
    s_dma_tc = RT_FALSE;
    s_usart_rx_full = RT_FALSE;
    s_usart_rdr = 0U;
    s_usart_ore = RT_FALSE;
    s_usart_fe = RT_FALSE;
    s_usart_pe = RT_FALSE;
    s_tick_ms = 0U;
    memset(&s_stream, 0, sizeof(s_stream));
}

static void sim_push_bytes(const rt_uint8_t *data, rt_size_t len)
{
    rt_size_t i;
    for (i = 0U; i < len; ++i)
    {
        if (s_dma_en && s_dma_rem > 0U && s_dma_dest_offset < DMA_BUF_SIZE)
        {
            s_dma_buf[s_dma_dest_offset++] = data[i];
            s_dma_rem--;
            if (s_dma_rem == 0U)
                s_dma_tc = RT_TRUE;
        }
        else
        {
            if (s_usart_rx_full)
                s_usart_ore = RT_TRUE;
            s_usart_rdr = data[i];
            s_usart_rx_full = RT_TRUE;
        }
    }
}

static void sim_poll_step(void)
{
    if (s_stream.bytes != NULL && s_stream.pos < s_stream.len && s_tick_ms >= s_stream.deliver_at_ms)
    {
        sim_push_bytes(s_stream.bytes + s_stream.pos, s_stream.len - s_stream.pos);
        s_stream.pos = s_stream.len;
    }
}

/* Exact mirror of ntn_ms150.c ntn_upgrade_uart_read() logic */
static rt_size_t dut_uart_read(void *data, rt_size_t len, rt_uint32_t timeout_ms, rt_uint32_t poll_step_ms)
{
    rt_size_t done = 0U;
    rt_uint32_t start = s_tick_ms;

    if (len == 0U)
        return 0U;

    while (done < len)
    {
        rt_uint32_t rem;
        rt_uint16_t head;
        rt_bool_t tc;
        rt_uint32_t now, elapsed;

        sim_poll_step();

        if (s_usart_ore || s_usart_fe || s_usart_pe)
        {
            if (s_usart_rx_full)
                s_usart_rx_full = RT_FALSE;
            s_usart_ore = RT_FALSE;
            s_usart_fe = RT_FALSE;
            s_usart_pe = RT_FALSE;
            s_rx_overrun = RT_TRUE;
            return 0U;
        }

        rem = s_dma_rem;
        head = (rem > DMA_BUF_SIZE) ? 0U : (rt_uint16_t)(DMA_BUF_SIZE - rem);
        tc = s_dma_tc;
        now = s_tick_ms;

        if ((tc || rem == 0U) && s_usart_rx_full)
        {
            s_usart_rx_full = RT_FALSE;
            s_dma_tc = RT_FALSE;
            s_rx_overrun = RT_TRUE;
            return 0U;
        }
        if (s_rx_overrun)
            return 0U;

        if (head > s_dma_tail)
        {
            rt_size_t avail = (rt_size_t)(head - s_dma_tail);
            rt_size_t chunk = avail > (len - done) ? (len - done) : avail;

            memcpy((rt_uint8_t *)data + done, s_dma_buf + s_dma_tail, chunk);
            s_dma_tail = (rt_uint16_t)(s_dma_tail + chunk);
            done += chunk;
        }

        if (s_dma_tail == head && head >= DMA_BUF_SIZE / 2U)
        {
            s_dma_en = RT_FALSE;
            if (s_dma_rem == rem && !s_usart_rx_full)
            {
                s_dma_tc = RT_FALSE;
                s_dma_dest_offset = 0U;
                s_dma_rem = DMA_BUF_SIZE;
                s_dma_tail = 0U;
            }
            s_dma_en = RT_TRUE;
        }

        if (done >= len)
            break;

        elapsed = now - start;
        if (elapsed >= timeout_ms)
            break;
        s_tick_ms += poll_step_ms;
    }
    return done;
}

int main(void)
{
    rt_uint8_t out[2048];
    rt_uint8_t payload[2048];
    rt_size_t i;

    for (i = 0U; i < sizeof(payload); ++i)
        payload[i] = (rt_uint8_t)((i * 37U + 11U) & 0xFFU);

    /* 1. Employee 1 counterexample (a): 32 B response with 6 ms poll interval,
     * including crossing past 1,024 B total stream after prior 1,000 B consumed */
    sim_reset();
    sim_push_bytes(payload, 1000U);
    assert(dut_uart_read(out, 1000U, 100U, 1U) == 1000U);
    assert(!s_rx_overrun);
    assert(s_dma_tail == 0U);
    s_stream.bytes = payload + 1000U;
    s_stream.len = 32U;
    s_stream.pos = 0U;
    s_stream.deliver_at_ms = s_tick_ms + 6U;
    assert(dut_uart_read(out + 1000U, 32U, 100U, 6U) == 32U);
    assert(!s_rx_overrun);
    assert(memcmp(out, payload, 1032U) == 0);

    /* 2. Employee 1 counterexample (b): 1,280 B received before first poll in 1,024 B buffer */
    sim_reset();
    sim_push_bytes(payload, 1280U);
    assert(dut_uart_read(out, 256U, 100U, 1U) == 0U);
    assert(s_rx_overrun == RT_TRUE);

    /* 3. Slow erase ACK (2,950 ms within 3,000 ms timeout) */
    sim_reset();
    payload[0] = 0x06U;
    s_stream.bytes = payload;
    s_stream.len = 1U;
    s_stream.pos = 0U;
    s_stream.deliver_at_ms = 2950U;
    assert(dut_uart_read(out, 1U, 3000U, 10U) == 1U);
    assert(out[0] == 0x06U);
    assert(!s_rx_overrun);

    /* 4. UART frame/parity/overrun error detection */
    sim_reset();
    s_usart_fe = RT_TRUE;
    assert(dut_uart_read(out, 1U, 50U, 1U) == 0U);
    assert(s_rx_overrun == RT_TRUE);

    /* 5. Continuous stream > 1,024 B (1,600 B read in 16 B chunks with auto-rearm) */
    sim_reset();
    for (i = 0U; i < sizeof(payload); ++i)
        payload[i] = (rt_uint8_t)((i * 19U + 3U) & 0xFFU);
    for (i = 0U; i < 1600U; i += 16U)
    {
        sim_push_bytes(payload + i, 16U);
        assert(dut_uart_read(out + i, 16U, 50U, 1U) == 16U);
        assert(!s_rx_overrun);
    }
    assert(memcmp(out, payload, 1600U) == 0);

    printf("PASS: test_ntn_dma_ring (5 scenarios)\n");
    return 0;
}
