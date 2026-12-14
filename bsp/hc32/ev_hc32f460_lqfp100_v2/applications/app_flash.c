/*
 * Copyright (c) 2026, youyoutech.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-10-14     Stephen      Stage 4: External QSPI Flash & FAL initialization
 */

#include "app_flash.h"
#include <drv_qspi.h>
#include <dev_spi_flash_sfud.h>
#include <fal.h>
#include "board_config.h"
#include "ntn_stage_layout.h"
#include <rthw.h>

#ifdef DBG_TAG
#undef DBG_TAG
#endif
#define DBG_TAG "app.flash"
#define DBG_LVL DBG_INFO
#ifdef NTN_OTA_BL2
#define DBG_ENABLE
#endif
#include <rtdbg.h>

#ifndef FAL_USING_NOR_FLASH_DEV_NAME
#define FAL_USING_NOR_FLASH_DEV_NAME "norflash0"
#endif

#define QSPI_BUS_NAME   "qspi1"
#define QSPI_DEV_NAME   "qspi10"

static rt_bool_t s_flash_init_ok = RT_FALSE;
static rt_size_t s_ntn_stage_capacity;
static rt_bool_t s_jedec_valid = RT_FALSE;
static rt_uint8_t s_jedec_id[3];
static volatile rt_bool_t s_flash_op_busy = RT_FALSE;
static rt_bool_t s_last_test_ran = RT_FALSE;
static app_flash_rw_test_t s_last_test_result;

static rt_bool_t flash_ntn_stage_valid(sfud_flash_t flash);

#define NTN_STAGE_EXPECTED(name, offset, size) { name, offset, size },
static const struct
{
    const char *name;
    long offset;
    rt_size_t size;
} ntn_stage_parts[] = { NTN_STAGE_PARTITIONS(NTN_STAGE_EXPECTED) };
#undef NTN_STAGE_EXPECTED

static rt_err_t flash_check_jedec_id(void)
{
    struct rt_qspi_device *device = (struct rt_qspi_device *)rt_device_find(QSPI_DEV_NAME);
    struct rt_qspi_configuration config = {0};
    const rt_uint8_t command = 0x9F;
    rt_uint8_t id[3] = {0};
    rt_err_t result;

    if (device == RT_NULL)
    {
        return -RT_ERROR;
    }
    /* Use single-line SPI at 10 MHz to diagnose the bus before SFUD probing. */
    config.parent.mode = RT_SPI_MODE_0 | RT_SPI_MSB;
    config.parent.data_width = 8;
    config.parent.max_hz = 10000000;
    config.medium_size = 8UL * 1024UL * 1024UL;
    config.qspi_dl_width = 1;
    result = rt_qspi_configure(device, &config);
    if (result != RT_EOK)
    {
        LOG_E("QSPI diagnostic configuration failed (%d)", result);
        return result;
    }
    if (rt_qspi_send_then_recv(device, &command, 1, id, sizeof(id)) != sizeof(id))
    {
        LOG_E("QSPI JEDEC ID transfer failed");
        return -RT_EIO;
    }
    if (!(id[0] == 0x00U && id[1] == 0x00U && id[2] == 0x00U) &&
        !(id[0] == 0xFFU && id[1] == 0xFFU && id[2] == 0xFFU))
    {
        s_jedec_id[0] = id[0];
        s_jedec_id[1] = id[1];
        s_jedec_id[2] = id[2];
        s_jedec_valid = RT_TRUE;
    }
    LOG_I("Flash JEDEC ID: %02X %02X %02X (expected BY25Q64ES: 68 40 17)",
          id[0], id[1], id[2]);
    if (id[0] != 0x68 || id[1] != 0x40 || id[2] != 0x17)
    {
        LOG_E("Unexpected Flash ID; check VCC, CS, CLK, IO0/IO1 and HOLD/WP levels");
        return -RT_ERROR;
    }
    return RT_EOK;
}

const struct fal_partition *app_flash_get_partition(const char *part_name)
{
    if (!s_flash_init_ok || part_name == RT_NULL)
    {
        return RT_NULL;
    }
    return fal_partition_find(part_name);
}

rt_size_t app_flash_ntn_stage_capacity(void)
{
    return s_flash_init_ok ? s_ntn_stage_capacity : 0U;
}

void app_flash_get_info(app_flash_info_t *info)
{
    sfud_flash_t sfud_dev;

    if (info == RT_NULL)
    {
        return;
    }
    rt_memset(info, 0, sizeof(*info));
    info->fal_ready = s_flash_init_ok;

    sfud_dev = rt_device_find(FAL_USING_NOR_FLASH_DEV_NAME) != RT_NULL ?
               rt_sfud_flash_find_by_dev_name(FAL_USING_NOR_FLASH_DEV_NAME) : RT_NULL;
    if (sfud_dev != RT_NULL)
    {
        info->sfud_ready = RT_TRUE;
        info->size_known = (sfud_dev->chip.capacity > 0U) ? RT_TRUE : RT_FALSE;
        info->mf_id = sfud_dev->chip.mf_id;
        info->type_id = sfud_dev->chip.type_id;
        info->cap_id = sfud_dev->chip.capacity_id;
        info->size_bytes = sfud_dev->chip.capacity;
        info->sector_bytes = sfud_dev->chip.erase_gran;
        if (sfud_dev->chip.name != RT_NULL && sfud_dev->chip.name[0] != '\0')
        {
            rt_strncpy(info->chip_name, sfud_dev->chip.name, sizeof(info->chip_name) - 1U);
        }
        else if (info->mf_id == 0x68U && info->type_id == 0x40U && info->cap_id == 0x17U)
        {
            rt_strncpy(info->chip_name, "BY25Q64ES", sizeof(info->chip_name) - 1U);
        }
        else
        {
            rt_strncpy(info->chip_name, "UNKNOWN", sizeof(info->chip_name) - 1U);
        }
        info->chip_name[sizeof(info->chip_name) - 1U] = '\0';
        return;
    }

    if (s_jedec_valid)
    {
        info->mf_id = s_jedec_id[0];
        info->type_id = s_jedec_id[1];
        info->cap_id = s_jedec_id[2];
        rt_strncpy(info->chip_name, "UNKNOWN", sizeof(info->chip_name) - 1U);
        info->chip_name[sizeof(info->chip_name) - 1U] = '\0';
    }
}

rt_bool_t app_flash_op_try_acquire(void)
{
    rt_base_t level = rt_hw_interrupt_disable();
    if (s_flash_op_busy)
    {
        rt_hw_interrupt_enable(level);
        return RT_FALSE;
    }
    s_flash_op_busy = RT_TRUE;
    rt_hw_interrupt_enable(level);
    return RT_TRUE;
}

void app_flash_op_release(void)
{
    rt_base_t level = rt_hw_interrupt_disable();
    s_flash_op_busy = RT_FALSE;
    rt_hw_interrupt_enable(level);
}

rt_bool_t app_flash_op_is_busy(void)
{
    return s_flash_op_busy;
}

void app_flash_get_last_test(app_flash_rw_test_t *out, rt_bool_t *out_ran)
{
    rt_base_t level = rt_hw_interrupt_disable();
    if (out != RT_NULL)
    {
        *out = s_last_test_result;
    }
    if (out_ran != RT_NULL)
    {
        *out_ran = s_last_test_ran;
    }
    rt_hw_interrupt_enable(level);
}

static rt_bool_t flash_spare_contract_ok(const struct fal_partition *part)
{
    sfud_flash_t sfud_dev;

    if (part == RT_NULL ||
        part->offset != 0x00519000L ||
        part->len != 0x002E7000UL ||
        rt_strcmp(part->flash_name, FAL_USING_NOR_FLASH_DEV_NAME) != 0)
    {
        return RT_FALSE;
    }
    sfud_dev = rt_device_find(FAL_USING_NOR_FLASH_DEV_NAME) != RT_NULL ?
               rt_sfud_flash_find_by_dev_name(FAL_USING_NOR_FLASH_DEV_NAME) : RT_NULL;
    return flash_ntn_stage_valid(sfud_dev);
}

static rt_uint32_t flash_hash64(const rt_uint8_t *buf)
{
    rt_uint32_t h = 2166136261UL;
    rt_size_t i;
    for (i = 0U; i < 64U; i++)
    {
        h ^= (rt_uint32_t)buf[i];
        h *= 16777619UL;
    }
    return h;
}

rt_err_t app_flash_test_spare_top64(app_flash_rw_test_t *out)
{
    const struct fal_partition *part;
    rt_uint8_t pat[64];
    rt_uint8_t rb[64];
    rt_uint32_t sec_off;
    rt_uint32_t chunk_off;
    rt_uint32_t neighbor_before;
    rt_tick_t t0;
    rt_uint8_t seed;
    rt_size_t i;
    int ret;

    if (out == RT_NULL)
    {
        return -RT_EINVAL;
    }
    rt_memset(out, 0, sizeof(*out));
    out->stage = "INIT";
    t0 = rt_tick_get();

    part = app_flash_get_partition("ntn_spare");
    if (!flash_spare_contract_ok(part))
    {
        out->stage = "GEOMETRY_GUARD";
        out->err_code = -RT_ENOSYS;
        goto __test_done;
    }

    sec_off = (rt_uint32_t)(part->len - NTN_STAGE_SECTOR_SIZE);
    out->part_offset = sec_off;
    out->phys_addr = (rt_uint32_t)part->offset + sec_off;
    out->verify_bytes = (rt_uint32_t)sizeof(pat);
    if (sec_off != 0x002E6000UL || out->phys_addr != 0x007FF000UL || sec_off < 64U)
    {
        out->stage = "GEOMETRY_GUARD";
        out->err_code = -RT_EINVAL;
        goto __test_done;
    }

    rt_memset(rb, 0x00, sizeof(rb));
    ret = fal_partition_read(part, (long)(sec_off - 64U), rb, sizeof(rb));
    if (ret != (int)sizeof(rb))
    {
        out->stage = "NEIGHBOR_READ";
        out->err_code = (ret < 0) ? ret : -RT_EIO;
        goto __test_done;
    }
    neighbor_before = flash_hash64(rb);

    ret = fal_partition_erase(part, (long)sec_off, NTN_STAGE_SECTOR_SIZE);
    if (ret < 0)
    {
        out->stage = "ERASE";
        out->err_code = ret;
        goto __test_done;
    }

    for (chunk_off = 0U; chunk_off < NTN_STAGE_SECTOR_SIZE; chunk_off += (rt_uint32_t)sizeof(rb))
    {
        rt_memset(rb, 0x00, sizeof(rb));
        ret = fal_partition_read(part, (long)(sec_off + chunk_off), rb, sizeof(rb));
        if (ret != (int)sizeof(rb))
        {
            out->stage = "ERASE_READ";
            out->err_code = (ret < 0) ? ret : -RT_EIO;
            goto __test_done;
        }
        for (i = 0U; i < sizeof(rb); i++)
        {
            if (rb[i] != 0xFFU)
            {
                out->stage = "ERASE_BLANK";
                out->err_code = -RT_EIO;
                goto __test_done;
            }
        }
    }

    seed = (rt_uint8_t)((t0 & 0xFFU) ^ 0x5CU);
    if (seed == 0U || seed == 0xFFU)
    {
        seed = 0x3AU;
    }
    for (i = 0U; i < sizeof(pat); i++)
    {
        pat[i] = (rt_uint8_t)((((i & 1U) != 0U) ? 0x5AU : 0xA5U) ^
                              (rt_uint8_t)(i * 3U) ^ seed);
    }

    ret = fal_partition_write(part, (long)sec_off, pat, sizeof(pat));
    if (ret != (int)sizeof(pat))
    {
        out->stage = "WRITE";
        out->err_code = (ret < 0) ? ret : -RT_EIO;
        (void)fal_partition_erase(part, (long)sec_off, NTN_STAGE_SECTOR_SIZE);
        goto __test_done;
    }

    rt_memset(rb, 0x00, sizeof(rb));
    ret = fal_partition_read(part, (long)sec_off, rb, sizeof(rb));
    if (ret != (int)sizeof(rb) || rt_memcmp(pat, rb, sizeof(pat)) != 0)
    {
        out->stage = "VERIFY";
        out->err_code = (ret < 0) ? ret : -RT_EIO;
        (void)fal_partition_erase(part, (long)sec_off, NTN_STAGE_SECTOR_SIZE);
        goto __test_done;
    }

    ret = fal_partition_erase(part, (long)sec_off, NTN_STAGE_SECTOR_SIZE);
    if (ret < 0)
    {
        out->stage = "CLEANUP";
        out->err_code = ret;
        goto __test_done;
    }

    for (chunk_off = 0U; chunk_off < NTN_STAGE_SECTOR_SIZE; chunk_off += (rt_uint32_t)sizeof(rb))
    {
        rt_memset(rb, 0x00, sizeof(rb));
        ret = fal_partition_read(part, (long)(sec_off + chunk_off), rb, sizeof(rb));
        if (ret != (int)sizeof(rb))
        {
            out->stage = "CLEANUP_READ";
            out->err_code = (ret < 0) ? ret : -RT_EIO;
            goto __test_done;
        }
        for (i = 0U; i < sizeof(rb); i++)
        {
            if (rb[i] != 0xFFU)
            {
                out->stage = "CLEANUP_BLANK";
                out->err_code = -RT_EIO;
                goto __test_done;
            }
        }
    }
    out->blank_bytes = (rt_uint32_t)NTN_STAGE_SECTOR_SIZE;

    rt_memset(rb, 0x00, sizeof(rb));
    ret = fal_partition_read(part, (long)(sec_off - 64U), rb, sizeof(rb));
    if (ret != (int)sizeof(rb) || flash_hash64(rb) != neighbor_before)
    {
        out->stage = "NEIGHBOR64_CHECK";
        out->err_code = (ret < 0) ? ret : -RT_EIO;
        goto __test_done;
    }
    out->neighbor64_ok = RT_TRUE;
    out->ok = RT_TRUE;
    out->stage = "DONE";
    out->err_code = 0;

__test_done:
    out->elapsed_ms = (rt_uint32_t)(((rt_uint64_t)(rt_tick_get() - t0) * 1000U) /
                                    RT_TICK_PER_SECOND);
    {
        rt_base_t level = rt_hw_interrupt_disable();
        s_last_test_result = *out;
        s_last_test_ran = RT_TRUE;
        rt_hw_interrupt_enable(level);
    }
    return out->ok ? RT_EOK : -RT_EIO;
}

static rt_bool_t flash_ntn_stage_valid(sfud_flash_t flash)
{
    rt_size_t i;
    const struct fal_flash_dev *dev = fal_flash_device_find(FAL_USING_NOR_FLASH_DEV_NAME);

    if (flash == RT_NULL || flash->chip.mf_id != 0x68U ||
        flash->chip.type_id != 0x40U || flash->chip.capacity_id != 0x17U ||
        flash->chip.capacity != NTN_STAGE_NOR_SIZE ||
        flash->chip.erase_gran != NTN_STAGE_SECTOR_SIZE || dev == RT_NULL ||
        dev->len != NTN_STAGE_NOR_SIZE || dev->blk_size != NTN_STAGE_SECTOR_SIZE)
    {
        return RT_FALSE;
    }

    for (i = 0U; i < sizeof(ntn_stage_parts) / sizeof(ntn_stage_parts[0]); i++)
    {
        const struct fal_partition *part = fal_partition_find(ntn_stage_parts[i].name);

        if (part == RT_NULL || part->offset != ntn_stage_parts[i].offset ||
            part->len != ntn_stage_parts[i].size ||
            rt_strcmp(part->flash_name, FAL_USING_NOR_FLASH_DEV_NAME) != 0)
        {
            return RT_FALSE;
        }
    }
    return RT_TRUE;
}

int app_flash_init(void)
{
    if (s_flash_init_ok)
    {
        return RT_EOK;
    }

    LOG_I("Initializing External QSPI NOR Flash (BY25Q64ES 8 MiB, JEDEC 68 40 17)...");

    /* 1. Attach QSPI device to QSPI bus with hardware CS pin PB1 */
    if (rt_device_find(QSPI_DEV_NAME) == RT_NULL)
    {
        rt_err_t ret = rt_hw_qspi_bus_attach_device(QSPI_BUS_NAME, QSPI_DEV_NAME, FLASH_CS_PIN, 1, RT_NULL, RT_NULL);
        if (ret != RT_EOK)
        {
            LOG_E("Failed to attach %s to %s (err=%d)", QSPI_DEV_NAME, QSPI_BUS_NAME, ret);
            return ret;
        }
        LOG_D("Attached %s to %s successfully.", QSPI_DEV_NAME, QSPI_BUS_NAME);
    }

    /* 2. Probe Flash via SFUD (Serial Flash Universal Driver) */
    sfud_flash_t sfud_dev = rt_device_find(FAL_USING_NOR_FLASH_DEV_NAME) != RT_NULL ?
                           rt_sfud_flash_find_by_dev_name(FAL_USING_NOR_FLASH_DEV_NAME) : RT_NULL;
    if (sfud_dev == RT_NULL)
    {
        rt_err_t ret = flash_check_jedec_id();
        if (ret != RT_EOK)
        {
            return ret;
        }
        rt_spi_flash_device_t flash_dev = rt_sfud_flash_probe(FAL_USING_NOR_FLASH_DEV_NAME, QSPI_DEV_NAME);
        if (flash_dev == RT_NULL)
        {
            LOG_E("SFUD flash probe failed on %s!", QSPI_DEV_NAME);
            return -RT_ERROR;
        }
        sfud_dev = rt_sfud_flash_find_by_dev_name(FAL_USING_NOR_FLASH_DEV_NAME);
    }

    if (sfud_dev != RT_NULL)
    {
        LOG_I("SFUD probed successfully: Chip=%s, Capacity=%d KB, EraseGran=%d B",
              sfud_dev->chip.name ? sfud_dev->chip.name : "BY25Q64ES (SFDP)",
              sfud_dev->chip.capacity / 1024,
              sfud_dev->chip.erase_gran);
    }

    /* 3. Initialize FAL (Flash Abstraction Layer) */
    if (fal_init() <= 0)
    {
        LOG_E("FAL partition initialization failed");
        return -RT_ERROR;
    }

    if (flash_ntn_stage_valid(sfud_dev))
    {
        s_ntn_stage_capacity = NTN_STAGE_CACHE_SIZE;
    }
    s_flash_init_ok = RT_TRUE;
    LOG_I("FAL partitions initialized successfully.");
    return RT_EOK;
}
/* QSPI bus is registered during board init; probe Flash before config consumers. */
INIT_DEVICE_EXPORT(app_flash_init);

/* MSH Diagnostics */
static void flash_info(int argc, char **argv)
{
    app_flash_init();

    sfud_flash_t sfud_dev = rt_device_find(FAL_USING_NOR_FLASH_DEV_NAME) != RT_NULL ?
                           rt_sfud_flash_find_by_dev_name(FAL_USING_NOR_FLASH_DEV_NAME) : RT_NULL;
    rt_kprintf("\n================= Flash & FAL Status =================\n");
    if (sfud_dev != RT_NULL)
    {
        rt_kprintf(" Flash Device  : %s\n", FAL_USING_NOR_FLASH_DEV_NAME);
        rt_kprintf(" Chip Name     : %s\n", sfud_dev->chip.name ? sfud_dev->chip.name : "BY25Q64ES (SFDP)");
        rt_kprintf(" JEDEC ID      : %02X %02X %02X\n", sfud_dev->chip.mf_id,
                   sfud_dev->chip.type_id, sfud_dev->chip.capacity_id);
        rt_kprintf(" Total Size    : %d KB (%d MB)\n", sfud_dev->chip.capacity / 1024, sfud_dev->chip.capacity / (1024 * 1024));
        rt_kprintf(" Sector Size   : %d Bytes\n", sfud_dev->chip.erase_gran);
    }
    else
    {
        rt_kprintf(" Flash Device  : NOT PROBED\n");
    }

    rt_kprintf("\n FAL Partition Table:\n");
    rt_kprintf(" -------------------------------------------------------------\n");
    rt_kprintf(" | %-14s | %-12s | %-10s | %-10s |\n", "Name", "Flash Dev", "Offset", "Length");
    rt_kprintf(" -------------------------------------------------------------\n");

    rt_size_t part_count = 0U;
    const struct fal_partition *parts = s_flash_init_ok ? fal_get_partition_table(&part_count) : RT_NULL;
    for (rt_size_t i = 0; parts != RT_NULL && i < part_count; i++)
    {
        const struct fal_partition *p = &parts[i];
        rt_kprintf(" | %-16s | %-12s | 0x%08X | 0x%08X (%4d KB) |\n",
                   p->name, p->flash_name, (unsigned int)p->offset,
                   (unsigned int)p->len, (unsigned int)(p->len / 1024U));
    }
    rt_kprintf(" =============================================================\n\n");
}
MSH_CMD_EXPORT(flash_info, Display external Flash chip info and FAL partition table);

static void flash_bench(int argc, char **argv)
{
    const char *part_name = "download";
    if (argc > 1)
    {
        part_name = argv[1];
    }

    if (rt_strncmp(part_name, "ntn_", 4U) == 0)
    {
        rt_kprintf("Flash benchmark cannot use NTN upgrade partitions.\n");
        return;
    }

    const struct fal_partition *part = fal_partition_find(part_name);
    if (part == RT_NULL)
    {
        rt_kprintf("Partition '%s' not found!\n", part_name);
        return;
    }

    rt_kprintf("Running Flash Benchmark on partition '%s' (size=%d KB)...\n", part->name, part->len / 1024);

    #define BENCH_BUF_SZ 4096
    rt_uint8_t *w_buf = (rt_uint8_t *)rt_malloc(BENCH_BUF_SZ);
    rt_uint8_t *r_buf = (rt_uint8_t *)rt_malloc(BENCH_BUF_SZ);
    if (!w_buf || !r_buf)
    {
        rt_kprintf("Out of memory for bench buffer!\n");
        if (w_buf) rt_free(w_buf);
        if (r_buf) rt_free(r_buf);
        return;
    }

    for (int i = 0; i < BENCH_BUF_SZ; i++)
    {
        w_buf[i] = (rt_uint8_t)(i ^ 0xA5);
    }

    rt_tick_t t0 = 0, t_erase = 0, t_write = 0, t_read = 0;
    int ret = 0;

    /* 1. Erase */
    t0 = rt_tick_get();
    ret = fal_partition_erase(part, 0, BENCH_BUF_SZ);
    t_erase = rt_tick_get() - t0;
    if (ret < 0)
    {
        rt_kprintf("Erase failed: %d\n", ret);
        goto __bench_exit;
    }

    /* 2. Write */
    t0 = rt_tick_get();
    ret = fal_partition_write(part, 0, w_buf, BENCH_BUF_SZ);
    t_write = rt_tick_get() - t0;
    if (ret < 0)
    {
        rt_kprintf("Write failed: %d\n", ret);
        goto __bench_exit;
    }

    /* 3. Read */
    t0 = rt_tick_get();
    ret = fal_partition_read(part, 0, r_buf, BENCH_BUF_SZ);
    t_read = rt_tick_get() - t0;
    if (ret < 0)
    {
        rt_kprintf("Read failed: %d\n", ret);
        goto __bench_exit;
    }

    /* 4. Verify */
    if (rt_memcmp(w_buf, r_buf, BENCH_BUF_SZ) == 0)
    {
        rt_kprintf("Benchmark PASSED!\n");
        rt_kprintf(" Erase 4KB: %d ms\n", t_erase * (1000 / RT_TICK_PER_SECOND));
        rt_kprintf(" Write 4KB: %d ms\n", t_write * (1000 / RT_TICK_PER_SECOND));
        rt_kprintf(" Read  4KB: %d ms\n", t_read  * (1000 / RT_TICK_PER_SECOND));
    }
    else
    {
        rt_kprintf("Data verification FAILED!\n");
    }

__bench_exit:
    rt_free(w_buf);
    rt_free(r_buf);
}
MSH_CMD_EXPORT(flash_bench, Test Flash erase/write/read on FAL partition: flash_bench [part_name]);
