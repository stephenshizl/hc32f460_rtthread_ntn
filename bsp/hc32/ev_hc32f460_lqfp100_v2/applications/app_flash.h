/*
 * Copyright (c) 2026, youyoutech.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-10-14     Stephen      Stage 4: External QSPI Flash & FAL initialization
 */

#ifndef __APP_FLASH_H__
#define __APP_FLASH_H__

#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>
#include <fal.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize QSPI Flash bus, attach device, probe SFUD, and init FAL
 * @return RT_EOK on success, negative error code on failure
 */
int app_flash_init(void);

/**
 * @brief Get FAL partition handle by name
 * @param part_name Partition name ("download", "factory", "kvdb", "store_forward", "app")
 * @return Partition pointer or RT_NULL if not found
 */
const struct fal_partition *app_flash_get_partition(const char *part_name);

/* Bytes available for NTN staging, or zero if NOR geometry or layout is invalid. */
rt_size_t app_flash_ntn_stage_capacity(void);

typedef struct
{
    rt_bool_t sfud_ready;
    rt_bool_t fal_ready;
    rt_bool_t size_known;
    char chip_name[32];
    rt_uint8_t mf_id;
    rt_uint8_t type_id;
    rt_uint8_t cap_id;
    rt_uint32_t size_bytes;
    rt_uint32_t sector_bytes;
} app_flash_info_t;

/**
 * @brief Query external NOR Flash chip model, JEDEC ID, capacity, and FAL readiness
 */
void app_flash_get_info(app_flash_info_t *info);

typedef struct
{
    rt_bool_t ok;
    rt_bool_t neighbor64_ok;
    const char *stage;
    rt_uint32_t part_offset;
    rt_uint32_t phys_addr;
    rt_uint32_t verify_bytes;
    rt_uint32_t blank_bytes;
    rt_uint32_t elapsed_ms;
    rt_int32_t err_code;
} app_flash_rw_test_t;

rt_bool_t app_flash_op_try_acquire(void);
void app_flash_op_release(void);
rt_bool_t app_flash_op_is_busy(void);
void app_flash_get_last_test(app_flash_rw_test_t *out, rt_bool_t *out_ran);

/**
 * @brief Non-destructive 64-byte erase/write/read/cleanup verification on top sector of ntn_spare
 */
rt_err_t app_flash_test_spare_top64(app_flash_rw_test_t *out);

#ifdef __cplusplus
}
#endif

#endif /* __APP_FLASH_H__ */
