static enum upgrade_error rom_fail_error(enum upgrade_error comm_err)
{
    return ntn_rom_last_status() == NTN_ROM_ERR_PROTO ? UPG_ROM : comm_err;
}

static enum upgrade_error erase_range(rt_uint32_t address, rt_uint32_t length)
{
    while (length != 0U)
    {
        rt_uint32_t step = (address % NTN_ROM_BLOCK_64K == 0U && length >= NTN_ROM_BLOCK_64K) ?
                           NTN_ROM_BLOCK_64K : NTN_ROM_SECTOR;
        if (!power_ok()) return UPG_STORAGE;
        if (!ntn_rom_erase(address, step)) return rom_fail_error(UPG_ERASE);
        address += step;
        length -= step;
        beat();
    }
    return UPG_OK;
}

static enum upgrade_error verify_or_repair_sector(rt_uint32_t sec_addr,
                                                  const rt_uint8_t expected[NTN_ROM_SECTOR],
                                                  rt_bool_t force_rewrite)
{
    unsigned int repair;
    enum upgrade_error last_err = UPG_COMPARE;

    for (repair = 0U; repair < 3U; ++repair)
    {
        rt_size_t page_off;
        rt_bool_t matched = !force_rewrite;

        if (force_rewrite || repair > 0U)
        {
            beat();
            ntn_upgrade_uart_flush();
            if (!power_ok()) return UPG_STORAGE;
            if (!ntn_rom_erase(sec_addr, NTN_ROM_SECTOR)) return rom_fail_error(UPG_ERASE);
            if (!ntn_rom_write(sec_addr, expected, NTN_ROM_SECTOR))
                return rom_fail_error(UPG_WRITE);
            matched = RT_TRUE;
            force_rewrite = RT_FALSE;
        }

        for (page_off = 0U; page_off < NTN_ROM_SECTOR; page_off += NTN_ROM_PAGE)
        {
            rt_uint32_t page_addr = sec_addr + (rt_uint32_t)page_off;

            if (!ntn_rom_read(page_addr, s_page))
                return rom_fail_error(UPG_READ);
            if (memcmp(s_page, expected + page_off, NTN_ROM_PAGE) == 0)
                continue;

            memcpy(s_first_page, s_page, NTN_ROM_PAGE);
            if (!ntn_rom_read(page_addr, s_page))
                return rom_fail_error(UPG_READ);
            if (memcmp(s_page, expected + page_off, NTN_ROM_PAGE) == 0)
                continue;
            if (memcmp(s_page, s_first_page, NTN_ROM_PAGE) != 0)
                return UPG_READ;

            last_err = UPG_COMPARE;
            matched = RT_FALSE;
            break;
        }
        beat();
        if (matched)
            return UPG_OK;
    }
    return last_err;
}
