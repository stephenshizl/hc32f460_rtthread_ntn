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

struct ntn_stage_record
{
    rt_uint32_t magic, generation, state, profile, table_crc, nv_crc, stamp;
    rt_uint8_t reserved[220];
    rt_uint32_t crc, commit;
};

rt_bool_t ntn_stage_load(void);
const struct ntn_stage_record *ntn_stage_current(void);
rt_bool_t ntn_stage_save(enum ntn_stage_state state, rt_uint32_t profile,
                         rt_uint32_t table_crc, rt_uint32_t nv_crc, rt_uint32_t stamp);
rt_uint32_t ntn_stage_image_size(rt_uint32_t profile);
rt_uint32_t ntn_stage_profile_mask(rt_uint32_t profile);
rt_uint32_t ntn_stage_install_size(rt_uint32_t profile);
rt_bool_t ntn_stage_receive(rt_uint32_t offset, const rt_uint8_t *data, rt_size_t length);
rt_bool_t ntn_stage_read(rt_uint32_t offset, rt_uint8_t *data, rt_size_t length);
rt_bool_t ntn_stage_check_image(rt_uint32_t profile);
rt_bool_t ntn_stage_backup(rt_bool_t table, rt_uint32_t offset, const rt_uint8_t *data);
rt_bool_t ntn_stage_read_backup(rt_bool_t table, rt_uint32_t offset, rt_uint8_t *data);

#endif
