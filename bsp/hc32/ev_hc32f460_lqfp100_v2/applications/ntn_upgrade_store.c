/* Copyright (c) 2026, youyoutech. SPDX-License-Identifier: Apache-2.0 */
#include "ntn_upgrade_store.h"
#include "ntn_upgrade_rom.h"
#include "ntn_upgrade_wire.h"
#include "ntn_upgrade_hash.h"
#include "app_flash.h"
#include "task_wdt.h"
#include <stddef.h>
#include <string.h>

#define META_MAGIC    0x314d544eU
#define META_COMMIT   0x54494d43U

typedef char ntn_stage_record_layout[(sizeof(struct ntn_stage_record) == 256U &&
    sizeof(struct ntn_stage_manifest) == NTN_MANIFEST_SIZE &&
    offsetof(struct ntn_stage_record, crc) == 248U &&
    offsetof(struct ntn_stage_record, commit) == 252U) ? 1 : -1];

static const char *const meta_names[] = {"ntn_meta_a", "ntn_meta_b"};
static struct ntn_stage_record s_record;
static rt_bool_t s_loaded;
static unsigned int s_slot;
static rt_uint32_t s_erased_until;
static rt_bool_t s_linear_erase;
static rt_uint8_t s_compare[1024];
static const rt_uint32_t legacy_sizes[NTN_COMPONENT_COUNT] = {
    NTN_CA034_E31_SIZE, NTN_CA034_DSP_SIZE, NTN_CA034_BOOT_SIZE, NTN_CA034_NV_SIZE
};

rt_uint32_t ntn_stage_profile_mask(rt_uint32_t profile)
{
    if (profile == 0U) return NTN_SELECT_E31 | NTN_SELECT_DSP | NTN_SELECT_BOOT;
    if (profile == 1U) return NTN_SELECT_E31 | NTN_SELECT_DSP | NTN_SELECT_BOOT | NTN_SELECT_NV;
    if (((profile & ~0x0fU) == 0x10U || (profile & ~0x0fU) == NTN_DYNAMIC_PROFILE) &&
        (profile & 0x0fU) != 0U)
        return profile & 0x0fU;
    return 0U;
}

rt_bool_t ntn_stage_manifest_valid(rt_uint32_t profile, const struct ntn_stage_manifest *manifest)
{
    static const rt_uint32_t limits[NTN_COMPONENT_COUNT] = {
        NTN_E31_PART_SIZE, NTN_DSP_PART_SIZE, NTN_BOOT_PART_SIZE, NTN_CA034_NV_SIZE
    };
    rt_uint32_t mask = ntn_stage_profile_mask(profile);
    rt_uint32_t total = 0U;
    unsigned int i;

    if ((profile & ~0x0fU) != NTN_DYNAMIC_PROFILE || mask == 0U || !manifest)
        return RT_FALSE;
    for (i = 0U; i < NTN_COMPONENT_COUNT; ++i)
    {
        rt_uint32_t size = manifest->sizes[i];

        if ((mask & (1U << i)) ? (size == 0U || size > limits[i]) : (size != 0U))
            return RT_FALSE;
        total += size;
    }
    if (total > NTN_NV_BACKUP_OFFSET ||
        ((mask & NTN_SELECT_NV) && manifest->sizes[3] != NTN_CA034_NV_SIZE))
        return RT_FALSE;
    for (i = 0U; i < NTN_VERSION_SIZE && manifest->version[i] != '\0'; ++i)
    {
        char ch = manifest->version[i];
        if (!(ch >= 'A' && ch <= 'Z') && !(ch >= '0' && ch <= '9') && ch != '_')
            return RT_FALSE;
    }
    return i < NTN_VERSION_SIZE &&
           ((mask & (NTN_SELECT_E31 | NTN_SELECT_DSP)) ? i > 0U : i == 0U);
}

rt_uint32_t ntn_stage_component_size(const struct ntn_stage_record *record, unsigned int component)
{
    if (record->profile >= NTN_DYNAMIC_PROFILE)
        return record->manifest.sizes[component];
    return legacy_sizes[component];
}

rt_uint32_t ntn_stage_component_offset(const struct ntn_stage_record *record, unsigned int component)
{
    rt_uint32_t offset = 0U;
    unsigned int i;

    for (i = 0U; i < component; ++i)
        offset += ntn_stage_component_size(record, i);
    return offset;
}

rt_uint32_t ntn_stage_install_size(const struct ntn_stage_record *record)
{
    rt_uint32_t mask = ntn_stage_profile_mask(record->profile);
    rt_uint32_t total = 0U;
    unsigned int i;

    for (i = 0U; i < NTN_COMPONENT_COUNT; ++i)
        if (mask & (1U << i))
            total += ntn_stage_component_size(record, i);
    return total;
}

static rt_bool_t erased(const void *data, rt_size_t length)
{
    const rt_uint8_t *bytes = data;
    while (length-- != 0U)
        if (*bytes++ != 0xffU) return RT_FALSE;
    return RT_TRUE;
}

static rt_bool_t meta_valid(const struct ntn_stage_record *record)
{
    if (record->magic != META_MAGIC || record->commit != META_COMMIT || record->generation == 0U ||
        nupg_crc32((const rt_uint8_t *)record, offsetof(struct ntn_stage_record, crc)) != record->crc)
        return RT_FALSE;
    if (record->state == NTN_STAGE_IDLE)
        return record->profile == 0U;
    return ntn_stage_profile_mask(record->profile) != 0U &&
           (record->profile < NTN_DYNAMIC_PROFILE ||
            ntn_stage_manifest_valid(record->profile, &record->manifest)) &&
           record->state >= NTN_STAGE_RECEIVING && record->state <= NTN_STAGE_COMPLETE;
}

rt_bool_t ntn_stage_load(void)
{
    unsigned int i;
    rt_bool_t all_blank = RT_TRUE;

    if (s_loaded)
        return s_record.state != NTN_STAGE_INVALID;
    if (app_flash_ntn_stage_capacity() == 0U)
        return RT_FALSE;
    for (i = 0U; i < 2U; ++i)
    {
        struct ntn_stage_record record;
        const struct fal_partition *part = app_flash_get_partition(meta_names[i]);

        if (!part || fal_partition_read(part, 0, (rt_uint8_t *)&record, sizeof(record)) != sizeof(record))
        {
            all_blank = RT_FALSE;
            continue;
        }
        if (!erased(&record, sizeof(record)))
            all_blank = RT_FALSE;
        if (meta_valid(&record) && record.generation > s_record.generation)
        {
            s_record = record;
            s_slot = i;
        }
    }
    if (!all_blank && s_record.generation == 0U)
        s_record.state = NTN_STAGE_INVALID;
    s_loaded = RT_TRUE;
    return s_record.state != NTN_STAGE_INVALID;
}

const struct ntn_stage_record *ntn_stage_current(void)
{
    return &s_record;
}

static rt_bool_t save_record(enum ntn_stage_state state, rt_uint32_t profile,
                             rt_uint32_t table_crc, rt_uint32_t nv_crc, rt_uint32_t stamp,
                             const struct ntn_stage_manifest *manifest)
{
    struct ntn_stage_record record = {0};
    struct ntn_stage_record verify;
    unsigned int slot = s_slot ^ 1U;
    const struct fal_partition *part = app_flash_get_partition(meta_names[slot]);
    const rt_size_t body = offsetof(struct ntn_stage_record, commit);

    if (!s_loaded || !part || s_record.state == NTN_STAGE_INVALID || s_record.generation == UINT32_MAX)
        return RT_FALSE;
    record.magic = META_MAGIC;
    record.generation = s_record.generation + 1U;
    record.state = state;
    record.profile = profile;
    record.table_crc = table_crc;
    record.nv_crc = nv_crc;
    record.stamp = stamp;
    if (manifest)
        record.manifest = *manifest;
    record.crc = nupg_crc32((const rt_uint8_t *)&record, offsetof(struct ntn_stage_record, crc));
    record.commit = META_COMMIT;
    if (fal_partition_erase(part, 0U, NTN_ROM_SECTOR) != NTN_ROM_SECTOR ||
        fal_partition_write(part, 0U, (const rt_uint8_t *)&record, body) != body ||
        fal_partition_read(part, 0U, (rt_uint8_t *)&verify, body) != body ||
        memcmp(&record, &verify, body) != 0 ||
        fal_partition_write(part, body, (const rt_uint8_t *)&record.commit, sizeof(record.commit)) != sizeof(record.commit) ||
        fal_partition_read(part, 0U, (rt_uint8_t *)&verify, sizeof(verify)) != sizeof(verify) ||
        memcmp(&record, &verify, sizeof(record)) != 0)
        return RT_FALSE;
    s_record = record;
    s_slot = slot;
    return RT_TRUE;
}

rt_bool_t ntn_stage_save(enum ntn_stage_state state, rt_uint32_t profile,
                         rt_uint32_t table_crc, rt_uint32_t nv_crc, rt_uint32_t stamp)
{
    return save_record(state, profile, table_crc, nv_crc, stamp,
                       profile >= NTN_DYNAMIC_PROFILE ? &s_record.manifest : RT_NULL);
}

rt_bool_t ntn_stage_begin(rt_uint32_t profile, const struct ntn_stage_manifest *manifest)
{
    if (profile >= NTN_DYNAMIC_PROFILE && !ntn_stage_manifest_valid(profile, manifest))
        return RT_FALSE;
    if (!save_record(NTN_STAGE_RECEIVING, profile, 0U, 0U, 0U, manifest))
        return RT_FALSE;
    s_erased_until = 0U;
    s_linear_erase = RT_TRUE;
    return RT_TRUE;
}

rt_bool_t ntn_stage_invalidate(void)
{
    return save_record(NTN_STAGE_IDLE, 0U, 0U, 0U, 0U, RT_NULL);
}

rt_bool_t ntn_stage_matches_manifest(rt_uint32_t profile, const struct ntn_stage_manifest *manifest)
{
    if (!ntn_stage_load() || !manifest || !ntn_stage_manifest_valid(profile, manifest))
        return RT_FALSE;
    return (s_record.state == NTN_STAGE_READY || s_record.state == NTN_STAGE_COMPLETE) &&
           s_record.profile == profile &&
           memcmp(&s_record.manifest, manifest, sizeof(*manifest)) == 0;
}

rt_uint32_t ntn_stage_image_size(const struct ntn_stage_record *record)
{
    rt_uint32_t mask = ntn_stage_profile_mask(record->profile);

    if (record->profile >= NTN_DYNAMIC_PROFILE)
        return ntn_stage_install_size(record);
    return mask ? NTN_CA034_NV_OFFSET + ((mask & NTN_SELECT_NV) ? NTN_CA034_NV_SIZE : 0U) : 0U;
}

rt_bool_t ntn_stage_read(rt_uint32_t offset, rt_uint8_t *data, rt_size_t length)
{
    const struct fal_partition *part = app_flash_get_partition("ntn_fw_cache");
    return part && offset <= NTN_NV_BACKUP_OFFSET && length <= NTN_NV_BACKUP_OFFSET - offset &&
           fal_partition_read(part, offset, data, length) == length;
}

rt_bool_t ntn_stage_receive(rt_uint32_t offset, const rt_uint8_t *data, rt_size_t length)
{
    const struct fal_partition *part = app_flash_get_partition("ntn_fw_cache");

    if (!part || length == 0U || length > NTN_ROM_SECTOR || offset > NTN_NV_BACKUP_OFFSET ||
        length > NTN_NV_BACKUP_OFFSET - offset)
        return RT_FALSE;

    if (s_linear_erase && offset <= s_erased_until)
    {
        rt_uint32_t target = offset + (rt_uint32_t)length;
        while (s_erased_until < target)
        {
            rt_uint32_t abs_addr = (rt_uint32_t)part->offset + s_erased_until;
            rt_uint32_t step = NTN_ROM_SECTOR;

            if ((abs_addr % NTN_ROM_BLOCK_64K) == 0U &&
                s_erased_until + NTN_ROM_BLOCK_64K <= NTN_NV_BACKUP_OFFSET)
            {
                step = NTN_ROM_BLOCK_64K;
            }
            if (fal_partition_erase(part, s_erased_until, step) != (int)step)
                return RT_FALSE;
            s_erased_until += step;
        }
        if (fal_partition_write(part, offset, data, length) != (int)length)
            return RT_FALSE;
    }
    else
    {
        rt_size_t done = 0U;
        s_linear_erase = RT_FALSE;
        while (done < length)
        {
            rt_uint32_t at = offset + (rt_uint32_t)done;
            rt_size_t within = at % NTN_ROM_SECTOR;
            rt_size_t size = NTN_ROM_SECTOR - within;

            if (size > length - done) size = length - done;
            if ((within == 0U && fal_partition_erase(part, at, NTN_ROM_SECTOR) != NTN_ROM_SECTOR) ||
                fal_partition_write(part, at, data + done, size) != (int)size)
                return RT_FALSE;
            done += size;
        }
    }
    {
        rt_size_t verified = 0U;
        while (verified < length)
        {
            rt_size_t chunk = length - verified;
            if (chunk > sizeof(s_compare))
                chunk = sizeof(s_compare);
            if (!ntn_stage_read(offset + (rt_uint32_t)verified, s_compare, chunk) ||
                memcmp(s_compare, data + verified, chunk) != 0)
                return RT_FALSE;
            verified += chunk;
        }
    }
    return RT_TRUE;
}

static rt_bool_t check_nv_page(const rt_uint8_t *data)
{
    rt_uint8_t crc = 0xffU;
    unsigned int i;

    for (i = 0U; i < NTN_CA034_NV_SIZE; ++i)
    {
        if (i >= 423U && data[i] != 0U)
            return RT_FALSE;
        crc ^= data[i];
    }
    return crc == 0U;
}

rt_bool_t ntn_stage_check_image(const struct ntn_stage_record *record)
{
    return ntn_stage_check_image_ex(record, RT_NULL);
}

rt_bool_t ntn_stage_check_image_ex(const struct ntn_stage_record *record, rt_bool_t *io_err)
{
    static const rt_uint8_t hashes[2][32] = {
        {0x83,0xbc,0x87,0x2f,0x82,0xa0,0x64,0xae,0xde,0x61,0x58,0x3a,0x85,0xb9,0x16,0x47,
         0x54,0x6b,0xa0,0xaf,0xe1,0xb2,0xde,0x49,0x0c,0x43,0x5d,0x84,0xaa,0x3c,0xb6,0xc1},
        {0x08,0x02,0x28,0xe7,0xcd,0xd4,0xd2,0x61,0x3a,0x50,0x18,0xce,0x47,0x4e,0x5a,0x76,
         0xf2,0x74,0x7d,0x99,0x3f,0x9f,0x89,0x5b,0xf2,0x82,0xf1,0x24,0x1d,0xfb,0x0a,0xc3}
    };
    static const rt_uint8_t component_hashes[4][32] = {
        {0x02,0x0a,0x16,0x24,0x10,0x06,0xc5,0xb7,0x26,0x7f,0xc8,0x51,0x43,0x5d,0x7b,0x10,
         0xf1,0xdd,0xef,0x5c,0xcd,0x8a,0x0c,0xa0,0xe1,0xf5,0x0e,0xf6,0xb7,0x74,0x72,0xb0},
        {0x33,0x6c,0x1e,0x45,0x0f,0xab,0xe1,0x4c,0x9b,0xa3,0x44,0xf3,0x0f,0x75,0x1b,0xbf,
         0x4e,0x76,0xb8,0x85,0x93,0xc7,0x9a,0x8b,0x9e,0x71,0x06,0xf1,0xfe,0x4d,0xd2,0xa7},
        {0xcd,0xe2,0x34,0x23,0xdd,0x56,0x35,0x7b,0xd3,0x48,0x8c,0xe3,0xca,0xb9,0xdb,0x56,
         0x63,0x7d,0x77,0xff,0x92,0xe6,0x14,0x0d,0x1b,0x88,0x35,0x17,0x04,0xc5,0x7f,0xad},
        {0xbd,0x2b,0x65,0xdc,0xca,0xf6,0xac,0x77,0x37,0x09,0x93,0x24,0x42,0xa5,0xa3,0xe3,
         0x69,0x22,0x5b,0x09,0xe7,0x18,0xb9,0x5c,0x63,0x20,0x51,0x43,0xf6,0xc7,0xea,0xb5}
    };
    struct ntn_sha256 hash;
    rt_uint8_t digest[32];
    rt_uint32_t profile = record->profile;
    rt_uint32_t size = ntn_stage_image_size(record);
    rt_uint32_t offset, i;

    if (io_err)
        *io_err = RT_FALSE;
    if (size == 0U || (profile >= NTN_DYNAMIC_PROFILE &&
        !ntn_stage_manifest_valid(profile, &record->manifest)))
        return RT_FALSE;
    if (profile > 1U)
    {
        rt_uint32_t mask = ntn_stage_profile_mask(profile);

        for (i = 0U; i < NTN_COMPONENT_COUNT; ++i)
        {
            if (mask & (1U << i))
            {
                rt_uint32_t component_size = ntn_stage_component_size(record, i);
                rt_uint32_t base = ntn_stage_component_offset(record, i);
                const rt_uint8_t *expected = profile >= NTN_DYNAMIC_PROFILE ?
                    record->manifest.hashes[i] : component_hashes[i];
                rt_bool_t scan_version = profile >= NTN_DYNAMIC_PROFILE && i == 0U;
                rt_bool_t version_found = !scan_version;
                rt_size_t matched = 0U;
                const char *version = record->manifest.version;
                rt_size_t version_size = scan_version ? strlen(version) : 0U;

                ntn_sha256_init(&hash);
                for (offset = 0U; offset < component_size; )
                {
                    rt_size_t count = component_size - offset;
                    if (count > sizeof(s_compare)) count = sizeof(s_compare);
                    if (!ntn_stage_read(base + offset, s_compare, count))
                    {
                        if (io_err) *io_err = RT_TRUE;
                        return RT_FALSE;
                    }
                    if (profile >= NTN_DYNAMIC_PROFILE && offset == 0U)
                    {
                        if (i == 1U && (count < 4U || memcmp(s_compare, "DSP0", 4U) != 0))
                            return RT_FALSE;
                        if (i == 3U && !check_nv_page(s_compare))
                            return RT_FALSE;
                    }
                    if (!version_found)
                    {
                        rt_size_t j;

                        for (j = 0U; j < count; ++j)
                        {
                            char ch = (char)s_compare[j];

                            if (ch == version[matched])
                                ++matched;
                            else
                                matched = ch == version[0] ? 1U : 0U;
                            if (matched == version_size)
                            {
                                version_found = RT_TRUE;
                                break;
                            }
                        }
                    }
                    ntn_sha256_update(&hash, s_compare, count);
                    offset += count;
                    if ((offset & 0xffffU) == 0U)
                    {
                        task_wdt_heartbeat_by_name("ntnupg");
                    }
                }
                ntn_sha256_finish(&hash, digest);
                if (!version_found || memcmp(digest, expected, sizeof(digest)) != 0) return RT_FALSE;
            }
        }
        return RT_TRUE;
    }
    ntn_sha256_init(&hash);
    for (offset = 0U; offset < size; )
    {
        rt_size_t count = size - offset;
        if (count > sizeof(s_compare)) count = sizeof(s_compare);
        if (!ntn_stage_read(offset, s_compare, count))
        {
            if (io_err) *io_err = RT_TRUE;
            return RT_FALSE;
        }
        ntn_sha256_update(&hash, s_compare, count);
        offset += count;
        if ((offset & 0xffffU) == 0U)
        {
            task_wdt_heartbeat_by_name("ntnupg");
        }
    }
    ntn_sha256_finish(&hash, digest);
    return memcmp(digest, hashes[profile], sizeof(digest)) == 0;
}

static const struct fal_partition *backup_part(rt_bool_t table, rt_uint32_t *offset)
{
    if (*offset % NTN_ROM_SECTOR != 0U)
        return RT_NULL;
    if (table && *offset == 0U)
        return app_flash_get_partition("ntn_table_backup");
    if (!table && *offset < NTN_NV_BACKUP_SIZE)
    {
        *offset += NTN_NV_BACKUP_OFFSET;
        return app_flash_get_partition("ntn_fw_cache");
    }
    return RT_NULL;
}

rt_bool_t ntn_stage_backup(rt_bool_t table, rt_uint32_t offset, const rt_uint8_t *data)
{
    const struct fal_partition *part = backup_part(table, &offset);
    rt_size_t i;

    if (!part || fal_partition_erase(part, offset, NTN_ROM_SECTOR) != NTN_ROM_SECTOR ||
        fal_partition_write(part, offset, data, NTN_ROM_SECTOR) != NTN_ROM_SECTOR)
        return RT_FALSE;
    for (i = 0U; i < NTN_ROM_SECTOR; i += sizeof(s_compare))
        if (fal_partition_read(part, offset + i, s_compare, sizeof(s_compare)) != sizeof(s_compare) ||
            memcmp(s_compare, data + i, sizeof(s_compare)) != 0)
            return RT_FALSE;
    return RT_TRUE;
}

rt_bool_t ntn_stage_read_backup(rt_bool_t table, rt_uint32_t offset, rt_uint8_t *data)
{
    const struct fal_partition *part = backup_part(table, &offset);
    return part && fal_partition_read(part, offset, data, NTN_ROM_SECTOR) == NTN_ROM_SECTOR;
}
