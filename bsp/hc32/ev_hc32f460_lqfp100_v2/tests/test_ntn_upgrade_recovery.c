#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define NTN_ROM_PAGE      256U
#define NTN_ROM_SECTOR    4096U
#define NTN_ROM_BLOCK_64K 65536U

typedef uint32_t rt_uint32_t;
typedef uint8_t rt_uint8_t;
typedef size_t rt_size_t;
typedef int rt_bool_t;
#define RT_TRUE 1
#define RT_FALSE 0

enum upgrade_error {
    UPG_OK, UPG_REQUEST, UPG_BUSY, UPG_STORAGE, UPG_IMAGE, UPG_UART,
    UPG_ROM, UPG_LAYOUT, UPG_READ, UPG_ERASE, UPG_WRITE, UPG_COMPARE,
    UPG_START, UPG_BACKUP, UPG_VERSION, UPG_NOMEM
};

enum ntn_rom_status {
    NTN_ROM_OK = 0,
    NTN_ROM_ERR_UART = 1,
    NTN_ROM_ERR_TIMEOUT = 2,
    NTN_ROM_ERR_PROTO = 3
};

static rt_uint8_t s_page[NTN_ROM_PAGE];
static rt_uint8_t s_first_page[NTN_ROM_PAGE];

static rt_bool_t s_power = RT_TRUE;
static enum ntn_rom_status s_last_status = NTN_ROM_OK;
static unsigned int s_erase_calls = 0U;
static unsigned int s_write_calls = 0U;
static unsigned int s_read_calls = 0U;
static unsigned int s_flush_calls = 0U;

typedef struct {
    rt_bool_t ok;
    enum ntn_rom_status status;
    rt_uint8_t fill_byte;
    rt_bool_t use_expected;
} read_step_t;

static read_step_t s_read_plan[64];
static unsigned int s_read_plan_len = 0U;
static unsigned int s_read_plan_idx = 0U;
static rt_uint8_t s_expected_sector[NTN_ROM_SECTOR];
static rt_bool_t s_erase_fail = RT_FALSE;
static enum ntn_rom_status s_erase_fail_status = NTN_ROM_ERR_TIMEOUT;

static rt_bool_t power_ok(void) { return s_power; }
static void beat(void) {}
static void ntn_upgrade_uart_flush(void) { s_flush_calls++; }
static enum ntn_rom_status ntn_rom_last_status(void) { return s_last_status; }

static rt_bool_t ntn_rom_erase(rt_uint32_t address, rt_uint32_t sector_size)
{
    (void)address;
    (void)sector_size;
    s_erase_calls++;
    if (s_erase_fail)
    {
        s_last_status = s_erase_fail_status;
        return RT_FALSE;
    }
    s_last_status = NTN_ROM_OK;
    return RT_TRUE;
}

static rt_bool_t ntn_rom_write(rt_uint32_t address, const rt_uint8_t *data, rt_size_t length)
{
    (void)address;
    (void)data;
    (void)length;
    s_write_calls++;
    s_last_status = NTN_ROM_OK;
    return RT_TRUE;
}

static rt_bool_t ntn_rom_read(rt_uint32_t address, rt_uint8_t page[NTN_ROM_PAGE])
{
    rt_uint32_t page_off = address % NTN_ROM_SECTOR;
    s_read_calls++;
    if (s_read_plan_idx < s_read_plan_len)
    {
        read_step_t st = s_read_plan[s_read_plan_idx++];
        s_last_status = st.status;
        if (!st.ok)
            return RT_FALSE;
        if (st.use_expected)
            memcpy(page, s_expected_sector + page_off, NTN_ROM_PAGE);
        else
            memset(page, st.fill_byte, NTN_ROM_PAGE);
        return RT_TRUE;
    }
    s_last_status = NTN_ROM_OK;
    memcpy(page, s_expected_sector + page_off, NTN_ROM_PAGE);
    return RT_TRUE;
}

#include "ntn_upgrade_sector.inc"

static void reset_env(void)
{
    rt_size_t i;
    s_power = RT_TRUE;
    s_last_status = NTN_ROM_OK;
    s_erase_calls = 0U;
    s_write_calls = 0U;
    s_read_calls = 0U;
    s_flush_calls = 0U;
    s_read_plan_len = 0U;
    s_read_plan_idx = 0U;
    s_erase_fail = RT_FALSE;
    s_erase_fail_status = NTN_ROM_ERR_TIMEOUT;
    for (i = 0U; i < NTN_ROM_SECTOR; ++i)
        s_expected_sector[i] = (rt_uint8_t)(i & 0xFFU);
}

int main(void)
{
    enum upgrade_error err;

    /* 1. First read timeout -> immediate UPG_READ, zero erase/write */
    reset_env();
    s_read_plan[0] = (read_step_t){ RT_FALSE, NTN_ROM_ERR_TIMEOUT, 0x00U, RT_FALSE };
    s_read_plan[1] = (read_step_t){ RT_TRUE, NTN_ROM_OK, 0xAAU, RT_FALSE };
    s_read_plan_len = 2U;
    err = verify_or_repair_sector(0x028000U, s_expected_sector, RT_FALSE);
    assert(err == UPG_READ);
    assert(s_read_calls == 1U);
    assert(s_erase_calls == 0U);
    assert(s_write_calls == 0U);

    /* 2. Stable mismatch (two identical wrong 256 B reads) -> bounded sector repair, then full verify */
    reset_env();
    s_read_plan[0] = (read_step_t){ RT_TRUE, NTN_ROM_OK, 0xAAU, RT_FALSE };
    s_read_plan[1] = (read_step_t){ RT_TRUE, NTN_ROM_OK, 0xAAU, RT_FALSE };
    s_read_plan_len = 2U;
    err = verify_or_repair_sector(0x028000U, s_expected_sector, RT_FALSE);
    assert(err == UPG_OK);
    assert(s_erase_calls == 1U);
    assert(s_write_calls == 1U);
    assert(s_read_calls == 2U + (NTN_ROM_SECTOR / NTN_ROM_PAGE));

    /* 3. Unstable readback (two different wrong 256 B reads) -> immediate UPG_READ, zero erase/write */
    reset_env();
    s_read_plan[0] = (read_step_t){ RT_TRUE, NTN_ROM_OK, 0xAAU, RT_FALSE };
    s_read_plan[1] = (read_step_t){ RT_TRUE, NTN_ROM_OK, 0x55U, RT_FALSE };
    s_read_plan_len = 2U;
    err = verify_or_repair_sector(0x028000U, s_expected_sector, RT_FALSE);
    assert(err == UPG_READ);
    assert(s_read_calls == 2U);
    assert(s_erase_calls == 0U);
    assert(s_write_calls == 0U);

    /* 4. First read wrong, second read matches expected -> no erase/write, continues & passes */
    reset_env();
    s_read_plan[0] = (read_step_t){ RT_TRUE, NTN_ROM_OK, 0xAAU, RT_FALSE };
    s_read_plan[1] = (read_step_t){ RT_TRUE, NTN_ROM_OK, 0x00U, RT_TRUE };
    s_read_plan_len = 2U;
    err = verify_or_repair_sector(0x028000U, s_expected_sector, RT_FALSE);
    assert(err == UPG_OK);
    assert(s_erase_calls == 0U);
    assert(s_write_calls == 0U);

    /* 5. Explicit protocol rejection (NTN_ROM_ERR_PROTO) -> UPG_ROM (never triggers baud downshift) */
    reset_env();
    s_read_plan[0] = (read_step_t){ RT_FALSE, NTN_ROM_ERR_PROTO, 0x00U, RT_FALSE };
    s_read_plan_len = 1U;
    err = verify_or_repair_sector(0x028000U, s_expected_sector, RT_FALSE);
    assert(err == UPG_ROM);
    assert(s_erase_calls == 0U);
    assert(s_write_calls == 0U);

    reset_env();
    s_erase_fail = RT_TRUE;
    s_erase_fail_status = NTN_ROM_ERR_PROTO;
    err = erase_range(0x028000U, NTN_ROM_SECTOR);
    assert(err == UPG_ROM);

    reset_env();
    s_erase_fail = RT_TRUE;
    s_erase_fail_status = NTN_ROM_ERR_TIMEOUT;
    err = erase_range(0x028000U, NTN_ROM_SECTOR);
    assert(err == UPG_ERASE);

    printf("PASS: test_ntn_upgrade_recovery (production ntn_upgrade_sector.inc, 7 scenarios)\n");
    return 0;
}
