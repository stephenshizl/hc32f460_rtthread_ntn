/* Copyright (c) 2026, youyoutech. SPDX-License-Identifier: Apache-2.0 */
#ifndef __NTN_UPGRADE_STORE_H__
#define __NTN_UPGRADE_STORE_H__

#include <rtthread.h>

#define NTN_CA034_E31_SIZE    2509271U
#define NTN_CA034_DSP_SIZE      74519U
#define NTN_CA034_BOOT_SIZE    122622U
#define NTN_CA034_NV_SIZE         512U
#define NTN_CA034_NV_OFFSET    (NTN_CA034_E31_SIZE + NTN_CA034_DSP_SIZE + NTN_CA034_BOOT_SIZE)
#define NTN_NV_BACKUP_OFFSET   0x2fc000U
#define NTN_NV_BACKUP_SIZE     0x003000U
#define NTN_SELECT_E31        0x01U
#define NTN_SELECT_DSP        0x02U
#define NTN_SELECT_BOOT       0x04U
#define NTN_SELECT_NV         0x08U
#define NTN_DYNAMIC_PROFILE   0x20U
#define NTN_PROFILE_DEFLATE   0x40U
#define NTN_COMPONENT_COUNT   4U
#define NTN_VERSION_SIZE      32U
#define NTN_MANIFEST_SIZE     (NTN_COMPONENT_COUNT * (4U + 32U) + NTN_VERSION_SIZE)
#define NTN_E31_PART_SIZE     0x380000U
#define NTN_DSP_PART_SIZE     0x060000U
#define NTN_BOOT_PART_SIZE    0x020000U

enum ntn_stage_state
{
    NTN_STAGE_IDLE,
    NTN_STAGE_RECEIVING,
    NTN_STAGE_READY,
    NTN_STAGE_INSTALLING,
    NTN_STAGE_TABLE,
    NTN_STAGE_VERIFYING,
    NTN_STAGE_COMPLETE,
    NTN_STAGE_INVALID
};

struct ntn_stage_manifest
{
    rt_uint32_t sizes[NTN_COMPONENT_COUNT];
    rt_uint8_t hashes[NTN_COMPONENT_COUNT][32];
    char version[NTN_VERSION_SIZE];
};

struct ntn_stage_record
{
    rt_uint32_t magic, generation, state, profile, table_crc, nv_crc, stamp;
    struct ntn_stage_manifest manifest;
    rt_uint8_t reserved[220U - NTN_MANIFEST_SIZE];
    rt_uint32_t crc, commit;
};

rt_bool_t ntn_stage_load(void);
const struct ntn_stage_record *ntn_stage_current(void);
rt_bool_t ntn_stage_save(enum ntn_stage_state state, rt_uint32_t profile,
                         rt_uint32_t table_crc, rt_uint32_t nv_crc, rt_uint32_t stamp);
rt_bool_t ntn_stage_begin(rt_uint32_t profile, const struct ntn_stage_manifest *manifest);
rt_bool_t ntn_stage_invalidate(void);
rt_bool_t ntn_stage_matches_manifest(rt_uint32_t profile, const struct ntn_stage_manifest *manifest);
rt_bool_t ntn_stage_manifest_valid(rt_uint32_t profile, const struct ntn_stage_manifest *manifest);
rt_uint32_t ntn_stage_image_size(const struct ntn_stage_record *record);
rt_uint32_t ntn_stage_profile_mask(rt_uint32_t profile);
rt_uint32_t ntn_stage_install_size(const struct ntn_stage_record *record);
rt_uint32_t ntn_stage_component_size(const struct ntn_stage_record *record, unsigned int component);
rt_uint32_t ntn_stage_component_offset(const struct ntn_stage_record *record, unsigned int component);
rt_bool_t ntn_stage_receive(rt_uint32_t offset, const rt_uint8_t *data, rt_size_t length);
rt_bool_t ntn_stage_read(rt_uint32_t offset, rt_uint8_t *data, rt_size_t length);
rt_bool_t ntn_stage_check_image(const struct ntn_stage_record *record);
rt_bool_t ntn_stage_check_image_ex(const struct ntn_stage_record *record, rt_bool_t *io_err);
rt_bool_t ntn_stage_backup(rt_bool_t table, rt_uint32_t offset, const rt_uint8_t *data);
rt_bool_t ntn_stage_read_backup(rt_bool_t table, rt_uint32_t offset, rt_uint8_t *data);

#endif
