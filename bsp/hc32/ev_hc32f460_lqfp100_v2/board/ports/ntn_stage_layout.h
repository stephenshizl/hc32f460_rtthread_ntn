/* Copyright (c) 2026, youyoutech.
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef __NTN_STAGE_LAYOUT_H__
#define __NTN_STAGE_LAYOUT_H__

#define NTN_STAGE_NOR_SIZE     0x800000UL
#define NTN_STAGE_SECTOR_SIZE  0x001000UL
#define NTN_STAGE_CACHE_SIZE   0x2FF000UL

/* Offsets are in the HC32 external NOR. MS150 uses a separate address space. */
#define NTN_STAGE_PARTITIONS(ENTRY) \
    ENTRY("ntn_meta_a",       0x212000UL, NTN_STAGE_SECTOR_SIZE) \
    ENTRY("ntn_meta_b",       0x213000UL, NTN_STAGE_SECTOR_SIZE) \
    ENTRY("ntn_fw_cache",     0x214000UL, NTN_STAGE_CACHE_SIZE) \
    ENTRY("ntn_nv_work",      0x513000UL, NTN_STAGE_SECTOR_SIZE) \
    ENTRY("ntn_table_backup", 0x514000UL, NTN_STAGE_SECTOR_SIZE) \
    ENTRY("ntn_progress",     0x515000UL, 0x004000UL) \
    ENTRY("ntn_spare",        0x519000UL, 0x2E7000UL)

#endif /* __NTN_STAGE_LAYOUT_H__ */
