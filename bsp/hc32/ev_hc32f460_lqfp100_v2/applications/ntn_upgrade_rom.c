/* Copyright (c) 2026, youyoutech. SPDX-License-Identifier: Apache-2.0 */
#include "ntn_upgrade_rom.h"
#include "ntn_ms150.h"
#include "hw_power.h"
#include <string.h>

static rt_uint32_t s_rom_baud = 115200U;
static rt_tick_t s_header_tick;
static rt_bool_t s_gap_pending;
static enum ntn_rom_status s_last_status = NTN_ROM_OK;

enum ntn_rom_status ntn_rom_last_status(void)
{
    return s_last_status;
}

static rt_uint8_t rom_xor(rt_uint8_t value, const rt_uint8_t *data, rt_size_t length)
{
    while (length-- > 0U)
        value ^= *data++;
    return value;
}

static void rom_put_be32(rt_uint8_t *p, rt_uint32_t value)
{
    p[0] = (rt_uint8_t)(value >> 24);
    p[1] = (rt_uint8_t)(value >> 16);
    p[2] = (rt_uint8_t)(value >> 8);
    p[3] = (rt_uint8_t)value;
}

static rt_bool_t rom_send(const rt_uint8_t *data, rt_size_t length)
{
    if (ntn_upgrade_uart_write(data, length) != length)
    {
        s_last_status = NTN_ROM_ERR_UART;
        return RT_FALSE;
    }
    s_last_status = NTN_ROM_OK;
    return RT_TRUE;
}

static rt_bool_t rom_ack(rt_uint32_t timeout_ms)
{
    rt_uint8_t reply;
    rt_size_t got = ntn_upgrade_uart_read(&reply, 1U, timeout_ms);

    if (ntn_upgrade_uart_overrun())
    {
        s_last_status = NTN_ROM_ERR_UART;
        return RT_FALSE;
    }
    if (got != 1U)
    {
        s_last_status = NTN_ROM_ERR_TIMEOUT;
        return RT_FALSE;
    }
    if (reply != 0x06U)
    {
        s_last_status = NTN_ROM_ERR_PROTO;
        return RT_FALSE;
    }
    s_last_status = NTN_ROM_OK;
    return RT_TRUE;
}

static rt_bool_t rom_unlock(const rt_uint8_t command[10], const char echo[24])
{
    rt_uint8_t response[24];
    ntn_upgrade_uart_flush();
    return rom_send(command, 10U) &&
           ntn_upgrade_uart_read(response, sizeof(response), 1000U) == sizeof(response) &&
           memcmp(response, echo, sizeof(response)) == 0;
}

rt_bool_t ntn_rom_open(rt_bool_t unlock)
{
    static const rt_uint8_t sync[] = {0xc0, 0x3f};
    static const rt_uint8_t init[] = {0x46, 0xb9};
    static const rt_uint8_t unlock1[] = {0x57,0x56,0x80,0x00,0x18,0x06,0x00,0x00,0x01,0x61};
    static const rt_uint8_t unlock2[] = {0x57,0x56,0x80,0x00,0x24,0x00,0x00,0x02,0x00,0x58};
    rt_tick_t started;
    rt_uint8_t byte, version_minor;
    unsigned int sync_count = 0U;

    if (ntn_upgrade_uart_set_baud(115200U) != RT_EOK)
        return RT_FALSE;
    s_rom_baud = 115200U;
    ntn_upgrade_uart_flush();
    hw_ntn_start_mode(RT_TRUE);
    started = rt_tick_get();
    while (rt_tick_get() - started < rt_tick_from_millisecond(4000U))
    {
        if (ntn_upgrade_uart_read(&byte, 1U, 150U) != 1U)
            continue;
        sync_count = byte == 'U' ? sync_count + 1U : 0U;
        if (sync_count == 3U)
            break;
    }
    if (sync_count != 3U || !rom_send(sync, sizeof(sync)))
        return RT_FALSE;

    started = rt_tick_get();
    do
    {
        if (rt_tick_get() - started >= rt_tick_from_millisecond(1000U) ||
            ntn_upgrade_uart_read(&byte, 1U, 100U) != 1U)
            return RT_FALSE;
    } while (byte == 'U');
    if (byte < 5U || ntn_upgrade_uart_read(&version_minor, 1U, 100U) != 1U ||
        !rom_send(init, sizeof(init)) || !rom_ack(1000U))
        return RT_FALSE;

    return !unlock || (rom_unlock(unlock1, "\r\n56800018 <== 06000001\xf9") &&
                       rom_unlock(unlock2, "\r\n56800024 <== 00000200\xf9"));
}

rt_bool_t ntn_rom_set_baud(rt_uint32_t baud_rate)
{
    static const struct { rt_uint32_t baud; rt_uint8_t index; } table[] = {
        {1500000U, 0x09U},
        {921600U,  0x07U},
        {460800U,  0x06U},
        {230400U,  0x05U},
        {115200U,  0x04U}
    };
    static const rt_uint8_t clk_cfg[] = {0x55U, 0xaaU};
    rt_uint8_t set_cmd[3] = {0x50U, 0U, 0U};
    rt_size_t i;

    if (s_rom_baud == baud_rate)
        return RT_TRUE;
    for (i = 0U; i < sizeof(table) / sizeof(table[0]); ++i)
    {
        if (table[i].baud == baud_rate)
            break;
    }
    if (i == sizeof(table) / sizeof(table[0]))
        return RT_FALSE;

    ntn_upgrade_uart_flush();
    if (!rom_send(clk_cfg, sizeof(clk_cfg)) || !rom_ack(1000U))
        return RT_FALSE;
    set_cmd[1] = table[i].index;
    set_cmd[2] = rom_xor(0xffU, set_cmd, 2U);
    ntn_upgrade_uart_flush();
    if (!rom_send(set_cmd, sizeof(set_cmd)) || !rom_ack(1000U))
        return RT_FALSE;

    rt_thread_mdelay(250U);
    if (ntn_upgrade_uart_set_baud(baud_rate) != RT_EOK)
        return RT_FALSE;
    s_rom_baud = baud_rate;
    return RT_TRUE;
}

rt_bool_t ntn_rom_erase(rt_uint32_t address, rt_uint32_t sector_size)
{
    rt_uint8_t frame[6];
    if ((sector_size != NTN_ROM_SECTOR && sector_size != NTN_ROM_BLOCK_64K) || address % sector_size != 0U)
        return RT_FALSE;
    frame[0] = sector_size == NTN_ROM_BLOCK_64K ? 0xd8U : 0x20U;
    rom_put_be32(frame + 1, address);
    frame[5] = rom_xor(0xffU, frame, 5U);
    ntn_upgrade_uart_flush();
    return rom_send(frame, sizeof(frame)) && rom_ack(3000U);
}

rt_bool_t ntn_rom_read(rt_uint32_t address, rt_uint8_t page[NTN_ROM_PAGE])
{
    rt_uint8_t frame[6] = {0xebU};
    rt_size_t got;

    if (address % NTN_ROM_PAGE != 0U)
    {
        s_last_status = NTN_ROM_ERR_PROTO;
        return RT_FALSE;
    }
    rom_put_be32(frame + 1, address);
    frame[5] = rom_xor(0xffU, frame, 5U);
    ntn_upgrade_uart_flush();
    if (!rom_send(frame, sizeof(frame)))
        return RT_FALSE;
    got = ntn_upgrade_uart_read(page, NTN_ROM_PAGE, 80U);
    if (ntn_upgrade_uart_overrun())
    {
        s_last_status = NTN_ROM_ERR_UART;
        return RT_FALSE;
    }
    if (got != NTN_ROM_PAGE)
    {
        s_last_status = NTN_ROM_ERR_TIMEOUT;
        return RT_FALSE;
    }
    s_last_status = NTN_ROM_OK;
    return RT_TRUE;
}

rt_bool_t ntn_rom_write_begin(rt_uint32_t address, rt_size_t total_length, rt_uint8_t *checksum)
{
    rt_uint8_t header[9];
    rt_size_t header_len;

    if (!checksum || address % NTN_ROM_PAGE != 0U || total_length == 0U || total_length > NTN_ROM_BLOCK_64K)
        return RT_FALSE;
    if (total_length == NTN_ROM_BLOCK_64K)
    {
        header[0] = 0x79U;
        rom_put_be32(header + 1, address);
        header_len = 5U;
    }
    else
    {
        header[0] = 0x7aU;
        rom_put_be32(header + 1, address);
        rom_put_be32(header + 5, (rt_uint32_t)total_length);
        header_len = 9U;
    }
    *checksum = rom_xor(0xffU, header, header_len);
    ntn_upgrade_uart_flush();
    if (!rom_send(header, header_len))
        return RT_FALSE;
    s_header_tick = rt_tick_get();
    s_gap_pending = RT_TRUE;
    return RT_TRUE;
}

rt_bool_t ntn_rom_write_data(const rt_uint8_t *data, rt_size_t length, rt_uint8_t *checksum)
{
    if (!data || !checksum || length == 0U)
        return RT_FALSE;
    if (s_gap_pending)
    {
        rt_tick_t required = rt_tick_from_millisecond(31U);
        rt_tick_t elapsed = rt_tick_get() - s_header_tick;
        if (elapsed < required)
            rt_thread_delay(required - elapsed);
        s_gap_pending = RT_FALSE;
    }
    *checksum = rom_xor(*checksum, data, length);
    return rom_send(data, length);
}

rt_bool_t ntn_rom_write_end(rt_uint8_t checksum)
{
    s_gap_pending = RT_FALSE;
    return rom_send(&checksum, 1U) && rom_ack(3000U);
}

rt_bool_t ntn_rom_write(rt_uint32_t address, const rt_uint8_t *data, rt_size_t length)
{
    rt_uint8_t checksum = 0U;

    return ntn_rom_write_begin(address, length, &checksum) &&
           ntn_rom_write_data(data, length, &checksum) &&
           ntn_rom_write_end(checksum);
}

rt_bool_t ntn_rom_write_page(rt_uint8_t opcode, rt_uint32_t address, const rt_uint8_t page[NTN_ROM_PAGE])
{
    rt_uint8_t frame[262];

    if ((opcode != 0x02U && opcode != 0x32U) || address % NTN_ROM_PAGE != 0U)
        return RT_FALSE;
    frame[0] = opcode;
    rom_put_be32(frame + 1, address);
    memcpy(frame + 5, page, NTN_ROM_PAGE);
    frame[261] = rom_xor(0xffU, frame, 261U);
    ntn_upgrade_uart_flush();
    return rom_send(frame, sizeof(frame)) && rom_ack(3000U);
}

static void rom_wait_rdy_banner(rt_uint32_t max_wait_ms)
{
    char line[32];
    rt_size_t used = 0U;
    rt_tick_t started = rt_tick_get();
    rt_uint8_t byte;

    while (rt_tick_get() - started < rt_tick_from_millisecond(max_wait_ms))
    {
        if (ntn_upgrade_uart_read(&byte, 1U, 100U) != 1U)
            continue;
        if (byte == '\r' || byte == '\n')
        {
            line[used] = '\0';
            if (strcmp(line, "RDY") == 0)
            {
                rt_thread_mdelay(120U);
                return;
            }
            used = 0U;
        }
        else if (used + 1U < sizeof(line) && byte >= 32U && byte <= 126U)
        {
            line[used++] = (char)byte;
        }
        else
        {
            used = 0U;
        }
    }
}

rt_bool_t ntn_rom_verify_boot(const char *expected_version)
{
    static const rt_uint8_t command[] = "AT+CGMR\r";
    unsigned int attempt;

    if (s_rom_baud != 115200U)
    {
        (void)ntn_rom_set_baud(115200U);
        (void)ntn_upgrade_uart_set_baud(115200U);
        s_rom_baud = 115200U;
    }
    ntn_upgrade_uart_flush();
    hw_ntn_start_mode(RT_FALSE);
    rom_wait_rdy_banner(1800U);
    for (attempt = 0; attempt < 5U; ++attempt)
    {
        char line[160];
        rt_size_t used = 0U;
        rt_bool_t version = RT_FALSE;
        rt_bool_t truncated = RT_FALSE;
        rt_tick_t started = rt_tick_get();
        rt_uint8_t byte;

        ntn_upgrade_uart_flush();
        if (!rom_send(command, sizeof(command) - 1U))
            return RT_FALSE;
        while (rt_tick_get() - started < rt_tick_from_millisecond(1400U))
        {
            if (ntn_upgrade_uart_read(&byte, 1U, 200U) != 1U)
                continue;
            if (byte == '\r' || byte == '\n')
            {
                line[used] = '\0';
                if (!truncated && strcmp(line, "OK") == 0 && version)
                    return RT_TRUE;
                if (!truncated && strncmp(line, "firmware:", 9U) == 0 && line[9] != '\0')
                    version = expected_version[0] == '\0' || strcmp(line + 9, expected_version) == 0;
                used = 0U;
                truncated = RT_FALSE;
            }
            else if (used + 1U < sizeof(line) && byte >= 32U && byte <= 126U)
                line[used++] = (char)byte;
            else
                truncated = RT_TRUE;
        }
        rt_thread_mdelay(400U);
    }
    return RT_FALSE;
}
