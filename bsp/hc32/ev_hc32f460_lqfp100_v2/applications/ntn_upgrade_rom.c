/* Copyright (c) 2026, youyoutech. SPDX-License-Identifier: Apache-2.0 */
#include "ntn_upgrade_rom.h"
#include "ntn_ms150.h"
#include "hw_power.h"
#include <string.h>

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
    return ntn_upgrade_uart_write(data, length) == length;
}

static rt_bool_t rom_ack(rt_uint32_t timeout_ms)
{
    rt_uint8_t reply;
    return ntn_upgrade_uart_read(&reply, 1U, timeout_ms) == 1U && reply == 0x06U;
}

static rt_bool_t rom_unlock(const rt_uint8_t command[10], const char echo[24])
{
    rt_uint8_t response[24];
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
    if (byte != 5U || ntn_upgrade_uart_read(&version_minor, 1U, 100U) != 1U ||
        version_minor != 0U || !rom_send(init, sizeof(init)) || !rom_ack(1000U))
        return RT_FALSE;

    return !unlock || (rom_unlock(unlock1, "\r\n56800018 <== 06000001\xf9") &&
                       rom_unlock(unlock2, "\r\n56800024 <== 00000200\xf9"));
}

rt_bool_t ntn_rom_erase(rt_uint32_t address, rt_uint32_t sector_size)
{
    rt_uint8_t frame[6];
    if ((sector_size != NTN_ROM_SECTOR && sector_size != 65536U) || address % sector_size != 0U)
        return RT_FALSE;
    frame[0] = sector_size == 65536U ? 0xd8U : 0x20U;
    rom_put_be32(frame + 1, address);
    frame[5] = rom_xor(0xffU, frame, 5U);
    return rom_send(frame, sizeof(frame)) && rom_ack(3000U);
}

rt_bool_t ntn_rom_read(rt_uint32_t address, rt_uint8_t page[NTN_ROM_PAGE])
{
    rt_uint8_t frame[6] = {0xebU};

    if (address % NTN_ROM_PAGE != 0U)
        return RT_FALSE;
    rom_put_be32(frame + 1, address);
    frame[5] = rom_xor(0xffU, frame, 5U);
    return rom_send(frame, sizeof(frame)) &&
           ntn_upgrade_uart_read(page, NTN_ROM_PAGE, 1000U) == NTN_ROM_PAGE;
}

rt_bool_t ntn_rom_write(rt_uint32_t address, const rt_uint8_t *data, rt_size_t length)
{
    rt_uint8_t frame[9] = {0x7aU};
    rt_uint8_t checksum;

    if (address % NTN_ROM_PAGE != 0U || length == 0U || length > NTN_ROM_SECTOR)
        return RT_FALSE;
    rom_put_be32(frame + 1, address);
    rom_put_be32(frame + 5, length);
    checksum = rom_xor(rom_xor(0xffU, frame, sizeof(frame)), data, length);
    if (!rom_send(frame, sizeof(frame)))
        return RT_FALSE;
    /* The UART write waits for hardware TX complete before the gap starts. */
    rt_thread_mdelay(30U);
    return rom_send(data, length) && rom_send(&checksum, 1U) && rom_ack(3000U);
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
    return rom_send(frame, sizeof(frame)) && rom_ack(3000U);
}

rt_bool_t ntn_rom_verify_boot(const char *expected_version)
{
    static const rt_uint8_t command[] = "AT+CGMR\r";
    unsigned int attempt;

    hw_ntn_start_mode(RT_FALSE);
    rt_thread_mdelay(1800U);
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
        rt_thread_mdelay(500U);
    }
    return RT_FALSE;
}
