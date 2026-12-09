/* Copyright (c) 2026, youyoutech. SPDX-License-Identifier: Apache-2.0 */
#ifndef __NTN_UPGRADE_ROM_H__
#define __NTN_UPGRADE_ROM_H__

#include <rtthread.h>

#define NTN_ROM_PAGE       256U
#define NTN_ROM_SECTOR    4096U
#define NTN_ROM_BLOCK_64K 65536U

enum ntn_rom_status
{
    NTN_ROM_OK = 0,
    NTN_ROM_ERR_UART = 1,
    NTN_ROM_ERR_TIMEOUT = 2,
    NTN_ROM_ERR_PROTO = 3
};

enum ntn_rom_status ntn_rom_last_status(void);
rt_bool_t ntn_rom_open(rt_bool_t unlock);
rt_bool_t ntn_rom_set_baud(rt_uint32_t baud_rate);
rt_bool_t ntn_rom_erase(rt_uint32_t address, rt_uint32_t sector_size);
rt_bool_t ntn_rom_read(rt_uint32_t address, rt_uint8_t page[NTN_ROM_PAGE]);
rt_bool_t ntn_rom_write_begin(rt_uint32_t address, rt_size_t total_length, rt_uint8_t *checksum);
rt_bool_t ntn_rom_write_data(const rt_uint8_t *data, rt_size_t length, rt_uint8_t *checksum);
rt_bool_t ntn_rom_write_end(rt_uint8_t checksum);
rt_bool_t ntn_rom_write(rt_uint32_t address, const rt_uint8_t *data, rt_size_t length);
rt_bool_t ntn_rom_write_page(rt_uint8_t opcode, rt_uint32_t address, const rt_uint8_t page[NTN_ROM_PAGE]);
rt_bool_t ntn_rom_verify_boot(const char *expected_version);

#endif
