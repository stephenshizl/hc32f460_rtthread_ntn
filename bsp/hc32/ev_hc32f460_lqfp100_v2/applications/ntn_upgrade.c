/* Copyright (c) 2026, youyoutech. SPDX-License-Identifier: Apache-2.0 */
#include "ntn_upgrade.h"
#include "ntn_upgrade_inflate.h"
#include "ntn_upgrade_rom.h"
#include "ntn_upgrade_store.h"
#include "ntn_upgrade_wire.h"
#include "app_flash.h"
#include "app_telemetry.h"
#include "bt_mcu_ota.h"
#include "hw_power.h"
#include "mcu_local_cmd.h"
#include "ntn_ms150.h"
#include "param_manager.h"
#include "pc_rs232.h"
#include "raw_uplink.h"
#include "task_wdt.h"
#include <string.h>
#ifdef NTN_OTA_APP
#include "ota_app.h"
#include "ota_power.h"
#endif

enum upgrade_job { JOB_NONE, JOB_PROBE, JOB_HASH, JOB_INSTALL };
enum upgrade_phase { PHASE_IDLE, PHASE_PROBE, PHASE_CACHE, PHASE_E31, PHASE_DSP,
                     PHASE_BOOT, PHASE_NV, PHASE_TABLE, PHASE_START };
enum upgrade_error { UPG_OK, UPG_REQUEST, UPG_BUSY, UPG_STORAGE, UPG_IMAGE, UPG_UART,
                     UPG_ROM, UPG_LAYOUT, UPG_READ, UPG_ERASE, UPG_WRITE, UPG_COMPARE,
                     UPG_START, UPG_BACKUP, UPG_VERSION, UPG_NOMEM };

#define E31_ADDRESS     0x028000U
#define DSP_ADDRESS     0x3a8000U
#define BOOT_ADDRESS    0x008000U
#define NV_ADDRESS      0x4c4000U
#define SESSION_MS      12000U
#define BT_SESSION_MS   60000U
#define BAUD_PROBE_MS   2500U
#define HISTORY_SLOTS   4U
#define BLOCK_SLICE_SZ  (NTN_INFLATE_HALF_WIN - NTN_ROM_SECTOR)
#define NTN_BT_PROFILE_E31_DSP (NTN_DYNAMIC_PROFILE | NTN_SELECT_E31 | NTN_SELECT_DSP)

enum upg_channel { UPG_CHAN_NONE = 0, UPG_CHAN_PC = 1, UPG_CHAN_BT = 2 };

struct reply_slot
{
    rt_uint32_t sequence;
    rt_uint32_t wire_crc;
    rt_size_t wire_len;
    rt_size_t reply_size;
    rt_uint8_t reply[NUPG_OVERHEAD + 16U];
};

static struct rt_semaphore s_work;
static rt_bool_t s_worker_ready;
static volatile enum upgrade_job s_job;
static struct rt_mutex s_upg_lock;
static rt_bool_t s_upg_lock_inited = RT_FALSE;

void ntn_upgrade_lock(void)
{
    if (s_upg_lock_inited)
    {
        rt_mutex_take(&s_upg_lock, RT_WAITING_FOREVER);
    }
}

void ntn_upgrade_unlock(void)
{
    if (s_upg_lock_inited)
    {
        rt_mutex_release(&s_upg_lock);
    }
}
static volatile enum upgrade_phase s_phase;
static volatile enum upgrade_error s_error;
static volatile rt_uint32_t s_progress, s_total;
static rt_uint32_t s_received, s_wire_received;
static rt_uint16_t s_last_data_seq;
static rt_uint8_t s_work_pool[NTN_INFLATE_HALF_WIN];
#define s_block (s_work_pool)
#define s_table (s_work_pool + BLOCK_SLICE_SZ)
static rt_uint8_t *s_win_hi;
static struct ntn_inflate s_inflate;
static rt_uint8_t s_page[NTN_ROM_PAGE];
static rt_uint8_t s_first_page[NTN_ROM_PAGE];

static volatile rt_bool_t s_pc_open;
static volatile rt_bool_t s_bt_open;
static volatile enum upg_channel s_active_chan;
static volatile rt_bool_t s_pc_in_op;
static volatile rt_bool_t s_bt_in_op;
static rt_bool_t s_receiving, s_receiving_deflate;
static volatile rt_tick_t s_pc_activity;
static volatile rt_tick_t s_bt_activity;
static rt_uint32_t s_bt_boot_id;
static rt_uint16_t s_bt_conn_seq;
static rt_uint8_t s_bt_sync_seq;
static volatile rt_uint32_t s_bt_verified_gen;
static volatile rt_bool_t s_bt_hash_owner_valid;
static rt_bool_t s_upg_excl_held;
static rt_uint32_t s_session, s_sequence;
static rt_uint32_t s_entry_baud;
static rt_uint32_t s_pending_baud;
static rt_uint32_t s_baud_probe_seq;
static volatile rt_bool_t s_baud_boosted, s_baud_probe_pending;
static volatile rt_tick_t s_baud_probe_tick;
static rt_size_t s_rx_len;
static unsigned int s_history_head;
static rt_uint8_t s_rx[NUPG_MAX_FRAME];
static struct reply_slot s_history[HISTORY_SLOTS];

static rt_uint32_t get_u32(const rt_uint8_t *p, rt_bool_t little)
{
    if (little)
        return ((rt_uint32_t)p[3] << 24) | ((rt_uint32_t)p[2] << 16) | ((rt_uint32_t)p[1] << 8) | p[0];
    return ((rt_uint32_t)p[0] << 24) | ((rt_uint32_t)p[1] << 16) | ((rt_uint32_t)p[2] << 8) | p[3];
}

static void put_u32(rt_uint8_t *p, rt_uint32_t value, rt_bool_t little)
{
    unsigned int i;
    for (i = 0U; i < 4U; ++i)
        p[little ? i : 3U - i] = (rt_uint8_t)(value >> (8U * i));
}

static void release_deflate_window(void)
{
    if (s_win_hi != RT_NULL)
    {
        rt_free(s_win_hi);
        s_win_hi = RT_NULL;
    }
    s_receiving_deflate = RT_FALSE;
}

static void restore_pc_baud(void)
{
    rt_uint32_t target = s_entry_baud != 0U ? s_entry_baud : param_get_rs232_baud();

    s_baud_probe_pending = RT_FALSE;
    if (s_baud_boosted)
    {
        (void)pc_rs232_wait_tx_complete(100U);
        if (pc_rs232_get_baudrate() != target)
            (void)pc_rs232_set_baudrate(target);
        s_baud_boosted = RT_FALSE;
    }
}

static rt_bool_t pending(rt_uint32_t state)
{
    return (state >= NTN_STAGE_INSTALLING && state <= NTN_STAGE_VERIFYING) ||
            state == NTN_STAGE_INVALID;
}

rt_bool_t ntn_upgrade_recovery_pending(void)
{
    ntn_stage_load();
    return pending(ntn_stage_current()->state);
}

rt_bool_t ntn_upgrade_running(void)
{
    return s_job != JOB_NONE;
}

rt_bool_t ntn_upgrade_available(void)
{
    return s_worker_ready && ntn_stage_load();
}

static rt_bool_t upg_acquire_excl_locked(void)
{
    if (s_upg_excl_held)
        return RT_TRUE;
    if (!app_flash_op_try_acquire())
        return RT_FALSE;
    s_upg_excl_held = RT_TRUE;
    return RT_TRUE;
}

static void upg_release_excl_if_idle_locked(void)
{
    if (s_upg_excl_held && !s_receiving && s_job == JOB_NONE)
    {
        s_upg_excl_held = RT_FALSE;
        app_flash_op_release();
    }
}

static rt_bool_t upg_acquire_excl(void)
{
    rt_bool_t ok;
    ntn_upgrade_lock();
    ok = upg_acquire_excl_locked();
    ntn_upgrade_unlock();
    return ok;
}

static void upg_release_excl_if_idle(void)
{
    ntn_upgrade_lock();
    upg_release_excl_if_idle_locked();
    ntn_upgrade_unlock();
}

static rt_bool_t close_pc_session_locked(void)
{
    rt_bool_t need_restore = s_baud_boosted || s_baud_probe_pending;
    s_pc_open = RT_FALSE;
    s_baud_probe_pending = RT_FALSE;
    s_rx_len = 0U;
    if (s_active_chan == UPG_CHAN_PC)
    {
        s_receiving = RT_FALSE;
        release_deflate_window();
        s_session = 0U;
        s_sequence = 0U;
        s_active_chan = UPG_CHAN_NONE;
        upg_release_excl_if_idle_locked();
    }
    return need_restore;
}

static void close_bt_session_locked(void)
{
    s_bt_open = RT_FALSE;
    s_bt_boot_id = 0U;
    s_bt_conn_seq = 0U;
    s_bt_sync_seq = 0U;
    s_bt_verified_gen = 0U;
    s_bt_hash_owner_valid = RT_FALSE;
    if (s_active_chan == UPG_CHAN_BT)
    {
        s_receiving = RT_FALSE;
        release_deflate_window();
        s_session = 0U;
        s_sequence = 0U;
        s_active_chan = UPG_CHAN_NONE;
        upg_release_excl_if_idle_locked();
    }
}

static rt_bool_t pc_session_live(void)
{
    if (!s_pc_open || s_active_chan != UPG_CHAN_PC)
        return RT_FALSE;
    if (s_pc_in_op || s_job != JOB_NONE)
        return RT_TRUE;
    return (rt_tick_get() - s_pc_activity) < rt_tick_from_millisecond(SESSION_MS)
           ? RT_TRUE : RT_FALSE;
}

static rt_bool_t expire_pc_if_idle_locked(void)
{
    if (s_pc_open && !s_pc_in_op && s_job == JOB_NONE &&
        (rt_tick_get() - s_pc_activity) >= rt_tick_from_millisecond(SESSION_MS))
    {
        return close_pc_session_locked();
    }
    return RT_FALSE;
}

static void expire_bt_if_idle_locked(void)
{
    if (s_bt_open && !s_bt_in_op && s_job == JOB_NONE &&
        (rt_tick_get() - s_bt_activity) >= rt_tick_from_millisecond(BT_SESSION_MS))
    {
        close_bt_session_locked();
    }
}

rt_bool_t ntn_upgrade_pc_active(void)
{
    return pc_session_live();
}

void ntn_upgrade_bt_tick(void)
{
    if (!s_bt_open)
        return;
    ntn_upgrade_lock();
    expire_bt_if_idle_locked();
    ntn_upgrade_unlock();
}

rt_bool_t ntn_upgrade_bt_active(void)
{
    /* Strictly read-only query; expiration runs atomically under s_upg_lock. */
    if (s_bt_in_op)
        return RT_TRUE;
    if (s_bt_open && s_active_chan == UPG_CHAN_BT &&
        (s_receiving || s_job != JOB_NONE || s_upg_excl_held))
        return RT_TRUE;
    if (!s_pc_open && s_upg_excl_held && s_job != JOB_NONE)
        return RT_TRUE;
    return RT_FALSE;
}

static rt_bool_t power_ok(void)
{
#ifdef NTN_OTA_APP
    return ntn_ota_is_confirmed() && ntn_ota_voltage_ok();
#else
    return RT_TRUE;
#endif
}

static rt_bool_t table_valid(const rt_uint8_t *data)
{
    static const struct { rt_uint8_t offset; rt_uint32_t value; } required[] = {
        {0x00,0x9e353f7cU}, {0x04,0x61cac083U}, {0x08,100U}, {0x0c,BOOT_ADDRESS},
        {0x10,0x2000U}, {0x14,8U}, {0x18,256U}, {0x1c,4U},
        {0x70,E31_ADDRESS}, {0x74,0x380000U}, {0x78,0x80000U},
        {0x7c,DSP_ADDRESS}, {0x80,0x60000U}, {0x84,0U},
        {0xc4,NV_ADDRESS}, {0xc8,0x3000U}
    };
    rt_size_t i;

    for (i = 0U; i < sizeof(required) / sizeof(required[0]); ++i)
        if (get_u32(data + required[i].offset, RT_TRUE) != required[i].value)
            return RT_FALSE;
    return RT_TRUE;
}

static void beat(void)
{
    task_wdt_heartbeat_by_name("ntnupg");
}

static rt_bool_t read_page_retry(rt_uint32_t address, rt_uint8_t page[NTN_ROM_PAGE])
{
    unsigned int attempt;

    for (attempt = 0U; attempt < 3U; ++attempt)
    {
        if (attempt > 0U)
            ntn_upgrade_uart_flush();
        if (ntn_rom_read(address, page))
            return RT_TRUE;
    }
    return RT_FALSE;
}

static rt_bool_t read_sector(rt_uint32_t address, rt_uint8_t *data)
{
    rt_size_t offset;
    for (offset = 0U; offset < NTN_ROM_SECTOR; offset += NTN_ROM_PAGE)
    {
        if (!read_page_retry(address + (rt_uint32_t)offset, data + offset)) return RT_FALSE;
        beat();
    }
    return RT_TRUE;
}

static enum upgrade_error preflight(rt_bool_t require_live_table)
{
    unsigned int p;

    if (!ntn_rom_read(0U, require_live_table ? s_table : s_page))
        return UPG_READ;
    if (require_live_table && !table_valid(s_table))
        return UPG_LAYOUT;
    for (p = 0U; p < 16U; ++p)
    {
        if (!ntn_rom_read(E31_ADDRESS + p * NTN_ROM_PAGE, s_block + p * NTN_ROM_PAGE))
            return UPG_READ;
    }
    for (p = 0U; p < 16U; ++p)
    {
        if (!ntn_rom_read(E31_ADDRESS + p * NTN_ROM_PAGE, s_page))
            return UPG_READ;
        if (memcmp(s_block + p * NTN_ROM_PAGE, s_page, NTN_ROM_PAGE) != 0)
            return UPG_COMPARE;
    }
    if (require_live_table && memcmp(s_table, s_block, NTN_ROM_PAGE) == 0)
        return UPG_COMPARE;
    return UPG_OK;
}

static enum upgrade_error open_rom_auto_baud_from(rt_bool_t unlock, rt_bool_t require_live_table,
                                                 rt_size_t start_tier, rt_size_t *out_tier)
{
    static const rt_uint32_t tiers[] = { 1500000U, 921600U, 460800U, 230400U, 115200U };
    enum upgrade_error last_err = UPG_ROM;
    rt_size_t i;

    for (i = start_tier; i < sizeof(tiers) / sizeof(tiers[0]); ++i)
    {
        beat();
        if (!ntn_rom_open(unlock))
        {
            last_err = UPG_ROM;
            continue;
        }
        if (tiers[i] != 115200U && !ntn_rom_set_baud(tiers[i]))
        {
            last_err = UPG_ROM;
            continue;
        }
        last_err = preflight(require_live_table);
        if (last_err == UPG_OK)
        {
            if (out_tier) *out_tier = i;
            return UPG_OK;
        }
        if (require_live_table && tiers[i] == 115200U && last_err == UPG_LAYOUT)
            return UPG_LAYOUT;
    }
    return last_err;
}

static enum upgrade_error open_rom_auto_baud(rt_bool_t unlock, rt_bool_t require_live_table)
{
    return open_rom_auto_baud_from(unlock, require_live_table, 0U, RT_NULL);
}

static rt_uint32_t mix_backup_crc(rt_uint32_t crc, const rt_uint8_t *data)
{
    return ((crc << 1) | (crc >> 31)) ^ nupg_crc32(data, NTN_ROM_SECTOR);
}

static rt_bool_t backup_before_install(struct ntn_stage_record *record)
{
    rt_uint32_t offset;

    if (!read_sector(0U, s_table) || !table_valid(s_table) ||
        !ntn_stage_backup(RT_TRUE, 0U, s_table))
        return RT_FALSE;
    record->table_crc = nupg_crc32(s_table, NTN_ROM_SECTOR);
    record->stamp = get_u32(s_table + 0xe8U, RT_TRUE);
    if (record->stamp == UINT32_MAX)
        return RT_FALSE;
    record->stamp++;
    record->nv_crc = 0U;
    if (ntn_stage_profile_mask(record->profile) & NTN_SELECT_NV)
    {
        for (offset = 0U; offset < NTN_NV_BACKUP_SIZE; offset += NTN_ROM_SECTOR)
        {
            if (!read_sector(NV_ADDRESS + offset, s_block) ||
                !ntn_stage_backup(RT_FALSE, offset, s_block))
                return RT_FALSE;
            record->nv_crc = mix_backup_crc(record->nv_crc, s_block);
        }
    }
    return RT_TRUE;
}

static rt_bool_t load_backups(const struct ntn_stage_record *record)
{
    rt_uint32_t offset, crc = 0U;

    if (!ntn_stage_read_backup(RT_TRUE, 0U, s_table) || !table_valid(s_table) ||
        nupg_crc32(s_table, NTN_ROM_SECTOR) != record->table_crc)
        return RT_FALSE;
    if (ntn_stage_profile_mask(record->profile) & NTN_SELECT_NV)
    {
        for (offset = 0U; offset < NTN_NV_BACKUP_SIZE; offset += NTN_ROM_SECTOR)
        {
            if (!ntn_stage_read_backup(RT_FALSE, offset, s_block))
                return RT_FALSE;
            crc = mix_backup_crc(crc, s_block);
        }
    }
    return crc == record->nv_crc;
}

static rt_bool_t save_phase(enum ntn_stage_state phase, const struct ntn_stage_record *record)
{
    return power_ok() && ntn_stage_save(phase, record->profile, record->table_crc,
                                         record->nv_crc, record->stamp);
}

#include "ntn_upgrade_sector.inc"

static enum upgrade_error verify_erased_page(rt_uint32_t page_addr)
{
    rt_size_t i;

    if (!ntn_rom_read(page_addr, s_page))
        return rom_fail_error(UPG_READ);
    for (i = 0U; i < NTN_ROM_PAGE; ++i)
    {
        if (s_page[i] != 0xffU)
            return UPG_COMPARE;
    }
    return UPG_OK;
}

static enum upgrade_error program_image(rt_uint32_t address, rt_uint32_t cache,
                                        rt_uint32_t length, rt_uint32_t erase_length)
{
    rt_uint32_t offset;
    rt_uint32_t write_span = (length + NTN_ROM_SECTOR - 1U) & ~(NTN_ROM_SECTOR - 1U);
    enum upgrade_error result = erase_range(address, erase_length);

    if (result != UPG_OK)
        return result;

    for (offset = 0U; offset < length; offset += BLOCK_SLICE_SZ)
    {
        rt_uint32_t chunk_data = length - offset;
        rt_uint32_t chunk_span, sec;
        rt_bool_t burst_ok;

        if (chunk_data > BLOCK_SLICE_SZ)
            chunk_data = BLOCK_SLICE_SZ;
        chunk_span = (chunk_data + NTN_ROM_SECTOR - 1U) & ~(NTN_ROM_SECTOR - 1U);

        /* Pre-load the entire 12 KiB slice into RAM before sending 0x7A so the
         * UART payload burst has zero mid-frame QSPI NOR stalls and zero re-reads. */
        if (!power_ok() || !ntn_stage_read(cache + offset, s_block, chunk_data))
            return UPG_STORAGE;
        if (chunk_span > chunk_data)
            memset(s_block + chunk_data, 0xff, chunk_span - chunk_data);

        burst_ok = ntn_rom_write(address + offset, s_block, chunk_data);
        beat();
        if (!burst_ok)
            return rom_fail_error(UPG_WRITE);

        for (sec = 0U; sec < chunk_span; sec += NTN_ROM_SECTOR)
        {
            rt_uint32_t sec_off = offset + sec;
            rt_uint32_t sec_bytes = sec_off < length ? length - sec_off : 0U;

            if (sec_bytes > NTN_ROM_SECTOR)
                sec_bytes = NTN_ROM_SECTOR;
            result = verify_or_repair_sector(address + sec_off, s_block + sec, RT_FALSE);
            if (result != UPG_OK)
                return result;
            s_progress += sec_bytes;
        }
    }

    if (erase_length > write_span)
    {
        result = verify_erased_page(address + write_span);
        if (result != UPG_OK)
            return result;
        result = verify_erased_page(address + erase_length - NTN_ROM_PAGE);
        if (result != UPG_OK)
            return result;
    }
    return UPG_OK;
}

static enum upgrade_error program_nv(rt_uint32_t cache)
{
    rt_size_t copy, offset;
    enum upgrade_error result = erase_range(NV_ADDRESS, NTN_NV_BACKUP_SIZE);

    if (result != UPG_OK)
        return result;
    if (!ntn_stage_read(cache, s_block, NTN_CA034_NV_SIZE))
        return UPG_STORAGE;
    for (copy = 0U; copy <= 0x2000U; copy += 0x2000U)
        for (offset = 0U; offset < NTN_CA034_NV_SIZE; offset += NTN_ROM_PAGE)
            if (!ntn_rom_write_page(0x02U, NV_ADDRESS + (rt_uint32_t)(copy + offset), s_block + offset))
                return rom_fail_error(UPG_WRITE);
    memset(s_block + NTN_CA034_NV_SIZE, 0xff, NTN_ROM_PAGE);
    for (offset = 0U; offset < NTN_NV_BACKUP_SIZE; offset += NTN_ROM_PAGE)
    {
        rt_size_t within = offset % 0x2000U;
        const rt_uint8_t *expected = s_block + (within < NTN_CA034_NV_SIZE ? within : NTN_CA034_NV_SIZE);
        if (!ntn_rom_read(NV_ADDRESS + (rt_uint32_t)offset, s_page)) return rom_fail_error(UPG_READ);
        if (memcmp(s_page, expected, NTN_ROM_PAGE) != 0) return UPG_COMPARE;
        beat();
    }
    s_progress += NTN_CA034_NV_SIZE;
    return UPG_OK;
}

static enum upgrade_error program_table(rt_uint32_t stamp)
{
    rt_size_t offset;
    enum upgrade_error result = erase_range(0U, NTN_ROM_SECTOR);

    if (result != UPG_OK)
        return result;
    put_u32(s_table + 0xe8U, stamp, RT_TRUE);
    for (offset = 0U; offset < NTN_ROM_SECTOR; offset += NTN_ROM_PAGE)
    {
        rt_size_t i;
        for (i = 0U; i < NTN_ROM_PAGE && s_table[offset + i] == 0xffU; ++i) {}
        if (i != NTN_ROM_PAGE && !ntn_rom_write_page(0x32U, (rt_uint32_t)offset, s_table + offset))
            return rom_fail_error(UPG_WRITE);
        if (!ntn_rom_read((rt_uint32_t)offset, s_page)) return rom_fail_error(UPG_READ);
        if (memcmp(s_page, s_table + offset, NTN_ROM_PAGE) != 0) return UPG_COMPARE;
        beat();
    }
    return UPG_OK;
}

static enum upgrade_error install(struct ntn_stage_record record)
{
    static const rt_uint32_t addresses[] = { E31_ADDRESS, DSP_ADDRESS, BOOT_ADDRESS };
    static const enum upgrade_phase phases[] = { PHASE_E31, PHASE_DSP, PHASE_BOOT };
    enum upgrade_error result;
    rt_uint32_t mask = ntn_stage_profile_mask(record.profile);
    rt_bool_t dynamic = record.profile >= NTN_DYNAMIC_PROFILE;
    const char *version = dynamic ? record.manifest.version : "V00_R005_CA034";
    rt_bool_t partial = dynamic ?
        (mask & (NTN_SELECT_E31 | NTN_SELECT_DSP)) != (NTN_SELECT_E31 | NTN_SELECT_DSP) :
        record.profile > 1U;
    unsigned int i;
    rt_size_t tier_idx = 0U;
    rt_bool_t resuming = pending(record.state);

    s_phase = PHASE_PROBE;
    if (!resuming && partial && !ntn_rom_verify_boot(version))
        return dynamic ? UPG_VERSION : UPG_START;
    if (resuming && !load_backups(&record))
        return UPG_BACKUP;
    result = open_rom_auto_baud_from(RT_TRUE, !resuming, 0U, &tier_idx);
    if (result != UPG_OK)
        return result;
    if (!resuming && !backup_before_install(&record))
        return UPG_BACKUP;

    for (;;)
    {
        s_progress = 0U;
        if (!save_phase(NTN_STAGE_INSTALLING, &record)) return UPG_STORAGE;
        result = UPG_OK;
        for (i = 0U; i < sizeof(addresses) / sizeof(addresses[0]); ++i)
        {
            rt_uint32_t size, erase_size;

            if (!(mask & (1U << i)))
                continue;
            size = ntn_stage_component_size(&record, i);
            erase_size = i == 1U ? NTN_DSP_PART_SIZE :
                (size + NTN_ROM_SECTOR - 1U) & ~(NTN_ROM_SECTOR - 1U);
            s_phase = phases[i];
            result = program_image(addresses[i], ntn_stage_component_offset(&record, i), size, erase_size);
            if (result != UPG_OK) break;
        }
        if (result == UPG_OK && (mask & NTN_SELECT_NV))
        {
            s_phase = PHASE_NV;
            result = program_nv(ntn_stage_component_offset(&record, 3U));
        }
        if (result == UPG_OK)
        {
            s_phase = PHASE_TABLE;
            if (!save_phase(NTN_STAGE_TABLE, &record)) return UPG_STORAGE;
            result = program_table(record.stamp);
        }
        if (result == UPG_OK)
            break;
        if ((result != UPG_READ && result != UPG_WRITE && result != UPG_ERASE) ||
            tier_idx + 1U >= 5U)
            return result;
        s_phase = PHASE_PROBE;
        result = open_rom_auto_baud_from(RT_TRUE, RT_FALSE, tier_idx + 1U, &tier_idx);
        if (result != UPG_OK)
            return result;
    }
    s_phase = PHASE_START;
    if (!save_phase(NTN_STAGE_VERIFYING, &record)) return UPG_STORAGE;
    if (!ntn_rom_verify_boot(version)) return UPG_START;
    return save_phase(NTN_STAGE_COMPLETE, &record) ? UPG_OK : UPG_STORAGE;
}

static enum upgrade_error run_job(enum upgrade_job job)
{
    struct ntn_stage_record record = *ntn_stage_current();
    enum upgrade_error result;

    if (job != JOB_PROBE)
    {
        rt_bool_t io_err = RT_FALSE;

        if (!power_ok())
            return UPG_STORAGE;
        s_phase = PHASE_CACHE;
        if (!ntn_stage_check_image_ex(&record, &io_err))
        {
            if (io_err)
                return UPG_STORAGE;
            if (record.state == NTN_STAGE_READY || record.state == NTN_STAGE_COMPLETE)
            {
                if (!power_ok() || !ntn_stage_invalidate())
                    return UPG_STORAGE;
            }
            return UPG_IMAGE;
        }
        if (job == JOB_HASH)
        {
            s_progress = ntn_stage_image_size(&record);
            s_total = s_progress;
            return save_phase(NTN_STAGE_READY, &record) ? UPG_OK : UPG_STORAGE;
        }
    }
    if (!power_ok())
        return UPG_STORAGE;
    if (ntn_upgrade_uart_acquire() != RT_EOK)
        return UPG_UART;
    if (job == JOB_PROBE)
    {
        s_phase = PHASE_PROBE;
        result = open_rom_auto_baud(RT_FALSE, RT_TRUE);
        (void)ntn_rom_set_baud(115200U);
        if (!ntn_upgrade_recovery_pending())
            hw_ntn_start_mode(RT_FALSE);
        else
            hw_power_ntn_set(RT_FALSE);
    }
    else
    {
        result = install(record);
        if (result != UPG_OK)
        {
            if (ntn_upgrade_recovery_pending())
                hw_power_ntn_set(RT_FALSE);
            else
                hw_ntn_start_mode(RT_FALSE);
        }
    }
    ntn_upgrade_uart_release();
    return result;
}

static void check_session_housekeeping(void)
{
    rt_bool_t need_restore_baud = RT_FALSE;

    ntn_upgrade_lock();
    expire_bt_if_idle_locked();
    if (s_pc_open && s_active_chan == UPG_CHAN_PC && !s_pc_in_op)
    {
        if (s_baud_probe_pending &&
            (rt_tick_get() - s_baud_probe_tick) >= rt_tick_from_millisecond(BAUD_PROBE_MS))
        {
            s_rx_len = 0U;
            s_baud_probe_pending = RT_FALSE;
            need_restore_baud = RT_TRUE;
        }
        if (expire_pc_if_idle_locked())
            need_restore_baud = RT_TRUE;
    }
    ntn_upgrade_unlock();

    if (need_restore_baud)
        restore_pc_baud();
}

static void upgrade_worker(void *parameter)
{
    RT_UNUSED(parameter);
    for (;;)
    {
        beat();
        check_session_housekeeping();
        if (rt_sem_take(&s_work, rt_tick_from_millisecond(250U)) == RT_EOK)
        {
            enum upgrade_job done_job = s_job;
            s_error = run_job(done_job);
            ntn_upgrade_lock();
            if (done_job == JOB_HASH)
            {
                if (s_error == UPG_OK && ntn_stage_current()->state == NTN_STAGE_READY &&
                    s_bt_hash_owner_valid && s_bt_open && s_active_chan == UPG_CHAN_BT)
                    s_bt_verified_gen = ntn_stage_current()->generation;
                else
                    s_bt_verified_gen = 0U;
                s_bt_hash_owner_valid = RT_FALSE;
            }
            else if (done_job == JOB_INSTALL)
            {
                s_bt_verified_gen = 0U;
            }
            if (s_pc_open && s_active_chan == UPG_CHAN_PC)
                s_pc_activity = rt_tick_get();
            if (s_bt_open && s_active_chan == UPG_CHAN_BT)
                s_bt_activity = rt_tick_get();
            s_job = JOB_NONE;
            upg_release_excl_if_idle_locked();
            ntn_upgrade_unlock();
        }
    }
}

static int ntn_upgrade_init(void)
{
    rt_thread_t worker;

    rt_mutex_init(&s_upg_lock, "mupg_lk", RT_IPC_FLAG_PRIO);
    s_upg_lock_inited = RT_TRUE;
    if (!ntn_stage_load()) return RT_EOK;
    rt_sem_init(&s_work, "ntnwork", 0U, RT_IPC_FLAG_FIFO);
    worker = rt_thread_create("ntnupg", upgrade_worker, RT_NULL, 4096U, 16U, 10U);
    if (!worker) return -RT_ENOMEM;
    task_wdt_register("ntnupg", 30U);
    s_worker_ready = RT_TRUE;
    rt_thread_startup(worker);
    return RT_EOK;
}
INIT_APP_EXPORT(ntn_upgrade_init);

void ntn_upgrade_pc_enter(void)
{
    ntn_upgrade_lock();
    expire_bt_if_idle_locked();
    if (s_bt_in_op ||
        (s_bt_open && s_active_chan == UPG_CHAN_BT && (s_receiving || s_upg_excl_held)) ||
        s_job != JOB_NONE || bt_mcu_ota_target_is_active())
    {
        ntn_upgrade_unlock();
        return;
    }
    if (s_bt_open)
        close_bt_session_locked();
    release_deflate_window();
    s_active_chan = UPG_CHAN_PC;
    s_pending_baud = 0U;
    s_rx_len = 0U;
    s_history_head = 0U;
    memset(s_history, 0, sizeof(s_history));
    s_session = s_sequence = 0U;
    s_last_data_seq = 0U;
    s_receiving = RT_FALSE;
    s_pc_activity = rt_tick_get();
    s_pc_open = RT_TRUE;
    ntn_upgrade_unlock();

    restore_pc_baud();
    s_entry_baud = pc_rs232_get_baudrate();
}

static void begin_job(enum upgrade_job job, rt_bool_t from_bt)
{
    ntn_upgrade_lock();
    s_progress = 0U;
    s_total = job == JOB_INSTALL ? ntn_stage_install_size(ntn_stage_current()) :
              (job == JOB_HASH ? ntn_stage_image_size(ntn_stage_current()) : 0U);
    s_error = UPG_OK;
    s_bt_hash_owner_valid = (job == JOB_HASH && from_bt &&
                             s_bt_open && s_active_chan == UPG_CHAN_BT) ? RT_TRUE : RT_FALSE;
    s_job = job;
    ntn_upgrade_unlock();
    rt_sem_release(&s_work);
}

static int on_inflate_flush(void *ctx, uint32_t offset, const uint8_t *data, size_t length)
{
    RT_UNUSED(ctx);
    if (offset != s_received || !power_ok() || !ntn_stage_receive(offset, data, length))
        return -1;
    s_received += (rt_uint32_t)length;
    s_progress = s_received;
    return 0;
}

static rt_bool_t parse_manifest_payload(const struct nupg_frame *frame,
                                        rt_uint32_t *stored_profile,
                                        rt_bool_t *compressed,
                                        struct ntn_stage_manifest *manifest)
{
    rt_uint32_t wire_profile;
    rt_uint32_t base_profile;
    unsigned int i;

    if (frame->payload_size < 1U)
        return RT_FALSE;
    wire_profile = frame->payload[0];
    *compressed = (wire_profile & NTN_PROFILE_DEFLATE) != 0U;
    base_profile = wire_profile & ~NTN_PROFILE_DEFLATE;

    if (ntn_stage_profile_mask(base_profile) == 0U)
        return RT_FALSE;
    if (*compressed && base_profile < NTN_DYNAMIC_PROFILE)
        return RT_FALSE;
    if (base_profile >= NTN_DYNAMIC_PROFILE)
    {
        if (frame->payload_size != 1U + NTN_MANIFEST_SIZE)
            return RT_FALSE;
        for (i = 0U; i < NTN_COMPONENT_COUNT; ++i)
            manifest->sizes[i] = get_u32(frame->payload + 1U + 4U * i, RT_FALSE);
        memcpy(manifest->hashes, frame->payload + 1U + sizeof(manifest->sizes), sizeof(manifest->hashes));
        memcpy(manifest->version, frame->payload + 1U + sizeof(manifest->sizes) + sizeof(manifest->hashes),
               sizeof(manifest->version));
        if (!ntn_stage_manifest_valid(base_profile, manifest))
            return RT_FALSE;
    }
    else if (frame->payload_size != 1U)
        return RT_FALSE;

    *stored_profile = base_profile;
    return RT_TRUE;
}

static rt_bool_t bt_write_env_ok(void)
{
    rt_uint16_t q_blocks = 0U, q_build = 0U;
    if (bt_mcu_ota_target_is_active() || !mcu_local_cmd_baud_probe_is_idle() ||
        app_telemetry_pc_config_active())
        return RT_FALSE;
    if (param_get_work_mode() != PARAM_MODE_AT_PASSTHROUGH)
        return RT_FALSE;
    raw_uplink_get_queue_depth(&q_blocks, &q_build);
    if (q_build > 0U)
        return RT_FALSE;
    return RT_TRUE;
}

static enum upgrade_error execute(const struct nupg_frame *frame, rt_bool_t from_bt)
{
    const struct ntn_stage_record *record = ntn_stage_current();
    rt_uint32_t offset, total = ntn_stage_image_size(record);
    rt_size_t length = frame->payload_size;

    if (frame->type == NUPG_HELLO)
        return length == 0U ? UPG_OK : UPG_REQUEST;
    if (frame->type == NUPG_ABORT)
    {
        if (length != 0U)
            return UPG_REQUEST;
        /* Never falsely ACK ABORT while a background JOB_INSTALL / JOB_HASH is running. */
        if (s_job != JOB_NONE)
            return UPG_BUSY;
        return UPG_OK;
    }
    if (s_job != JOB_NONE || bt_mcu_ota_target_is_active())
        return UPG_BUSY;
    if (frame->type == NUPG_SET_BAUD)
    {
        rt_uint32_t baud;
        if (from_bt || length != 4U)
            return UPG_REQUEST;
        baud = get_u32(frame->payload, RT_FALSE);
        if (!param_baud_is_valid(baud))
            return UPG_REQUEST;
        s_pending_baud = baud;
        return UPG_OK;
    }
    if (from_bt && !bt_write_env_ok())
        return UPG_BUSY;
    if (frame->type == NUPG_PROBE && length == 0U && !pending(record->state))
    {
        if (!upg_acquire_excl())
            return UPG_BUSY;
        begin_job(JOB_PROBE, from_bt);
        return UPG_OK;
    }
    if (frame->type == NUPG_INSTALL && length == 0U && !s_receiving &&
        (record->state == NTN_STAGE_READY ||
         (pending(record->state) && record->state != NTN_STAGE_INVALID)))
    {
        if (from_bt && record->state == NTN_STAGE_READY &&
            (s_bt_verified_gen == 0U || s_bt_verified_gen != record->generation))
            return UPG_REQUEST;
        if (!power_ok())
            return UPG_STORAGE;
        if (!upg_acquire_excl())
            return UPG_BUSY;
        release_deflate_window();
        begin_job(JOB_INSTALL, from_bt);
        return UPG_OK;
    }
    if (pending(record->state))
        return UPG_BUSY;
    if (frame->type == NUPG_REUSE_CACHE)
    {
        rt_uint32_t stored_profile;
        rt_bool_t compressed;
        struct ntn_stage_manifest manifest;

        s_bt_verified_gen = 0U;
        if (!parse_manifest_payload(frame, &stored_profile, &compressed, &manifest) ||
            stored_profile < NTN_DYNAMIC_PROFILE ||
            (from_bt && (compressed || stored_profile != NTN_BT_PROFILE_E31_DSP)))
            return UPG_REQUEST;
        if (!power_ok())
            return UPG_STORAGE;
        if (!ntn_stage_matches_manifest(stored_profile, &manifest))
            return UPG_IMAGE;
        if (!upg_acquire_excl())
            return UPG_BUSY;
        s_receiving = RT_FALSE;
        release_deflate_window();
        s_phase = PHASE_CACHE;
        begin_job(JOB_HASH, from_bt);
        return UPG_OK;
    }
    if (frame->type == NUPG_BEGIN && length > 0U)
    {
        rt_uint32_t stored_profile;
        rt_bool_t compressed;
        struct ntn_stage_manifest manifest;
        const struct ntn_stage_manifest *image = RT_NULL;

        s_bt_verified_gen = 0U;
        release_deflate_window();
        s_receiving = RT_FALSE;
        upg_release_excl_if_idle();
        if (!parse_manifest_payload(frame, &stored_profile, &compressed, &manifest))
            return UPG_REQUEST;
        if (from_bt && (compressed || stored_profile != NTN_BT_PROFILE_E31_DSP))
            return UPG_REQUEST;
        if (!upg_acquire_excl())
            return UPG_BUSY;
        if (stored_profile >= NTN_DYNAMIC_PROFILE)
            image = &manifest;
        if (compressed)
        {
            s_win_hi = (rt_uint8_t *)rt_malloc(NTN_INFLATE_HALF_WIN);
            if (s_win_hi == RT_NULL)
            {
                upg_release_excl_if_idle();
                return UPG_NOMEM;
            }
        }
        if (!power_ok() || !ntn_stage_begin(stored_profile, image))
        {
            release_deflate_window();
            upg_release_excl_if_idle();
            return UPG_STORAGE;
        }
        s_error = UPG_OK;
        s_phase = PHASE_CACHE;
        s_received = 0U;
        s_wire_received = 0U;
        s_last_data_seq = 0U;
        s_receiving = RT_TRUE;
        s_receiving_deflate = compressed;
        s_progress = 0U;
        s_total = ntn_stage_image_size(ntn_stage_current());
        if (compressed)
            ntn_inflate_init(&s_inflate, s_work_pool, s_win_hi, s_total);
        return UPG_OK;
    }
    if (record->state != NTN_STAGE_RECEIVING || !s_receiving)
        return UPG_REQUEST;
    if (frame->type == NUPG_BLOCK_DATA && length > 4U)
    {
        offset = get_u32(frame->payload, RT_FALSE);
        length -= 4U;
        if (s_receiving_deflate)
        {
            enum ntn_inflate_status rc;
            if (offset != s_wire_received || s_inflate.done)
                return UPG_REQUEST;
            rc = ntn_inflate_push(&s_inflate, frame->payload + 4U, length,
                                  on_inflate_flush, RT_NULL);
            if (rc == NTN_INFLATE_ERR)
            {
                s_receiving = RT_FALSE;
                release_deflate_window();
                upg_release_excl_if_idle();
                return UPG_IMAGE;
            }
            s_wire_received += (rt_uint32_t)length;
            s_last_data_seq = (rt_uint16_t)(frame->sequence & 0xffffU);
            return UPG_OK;
        }
        if (offset != s_received || length > total - s_received)
            return UPG_REQUEST;
        if (!power_ok() || !ntn_stage_receive(offset, frame->payload + 4U, length))
        {
            s_receiving = RT_FALSE;
            upg_release_excl_if_idle();
            return UPG_STORAGE;
        }
        s_received += (rt_uint32_t)length;
        s_wire_received = s_received;
        s_progress = s_received;
        s_last_data_seq = (rt_uint16_t)(frame->sequence & 0xffffU);
        return UPG_OK;
    }
    if (frame->type == NUPG_FINISH_CACHE && length == 0U && s_received == total &&
        (!s_receiving_deflate || s_inflate.done))
    {
        s_receiving = RT_FALSE;
        release_deflate_window();
        begin_job(JOB_HASH, from_bt);
        return UPG_OK;
    }
    return UPG_REQUEST;
}

static void handle_frame(void)
{
    struct nupg_frame request, reply;
    struct reply_slot *slot;
    rt_uint8_t payload[16] = {0};
    rt_uint32_t wire_crc;
    enum upgrade_error error;
    unsigned int i;

    if (nupg_decode(&request, s_rx, s_rx_len) != 0)
        return;
    if (s_session == 0U && request.type == NUPG_HELLO && request.sequence == 1U)
        s_session = request.session;
    if (s_session != request.session)
        return;
    if (s_baud_probe_pending && request.sequence >= s_baud_probe_seq + 2U)
        s_baud_probe_pending = RT_FALSE;

    wire_crc = get_u32(s_rx + s_rx_len - 4U, RT_FALSE);
    if (request.sequence <= s_sequence)
    {
        for (i = 0U; i < HISTORY_SLOTS; ++i)
        {
            if (s_history[i].sequence == request.sequence &&
                s_history[i].wire_len == s_rx_len &&
                s_history[i].wire_crc == wire_crc)
            {
                pc_rs232_send(s_history[i].reply, s_history[i].reply_size);
                return;
            }
        }
        if (request.type != NUPG_HELLO || request.payload_size != 0U)
            return;
    }
    if (request.sequence != s_sequence + 1U &&
        (request.type != NUPG_HELLO || request.payload_size != 0U))
        return;

    s_pending_baud = 0U;
    error = execute(&request, RT_FALSE);
    payload[0] = ntn_stage_current()->state;
    payload[1] = s_job != JOB_NONE;
    payload[2] = s_phase;
    payload[3] = error == UPG_OK ? s_error : error;
    payload[4] = ntn_stage_current()->profile;
    payload[5] = s_receiving_deflate ? 1U : 0U;
    payload[6] = (rt_uint8_t)(s_last_data_seq >> 8);
    payload[7] = (rt_uint8_t)s_last_data_seq;
    put_u32(payload + 8, s_progress, RT_FALSE);
    put_u32(payload + 12, s_total, RT_FALSE);
    reply.type = error == UPG_OK ? NUPG_ACK : NUPG_ERROR;
    reply.session = s_session;
    reply.sequence = request.sequence;
    reply.payload = payload;
    reply.payload_size = sizeof(payload);

    if (request.sequence != s_sequence + 1U)
    {
        rt_uint8_t status_reply[NUPG_OVERHEAD + 16U];
        rt_size_t status_len = nupg_encode(status_reply, sizeof(status_reply), &reply);
        pc_rs232_send(status_reply, status_len);
        return;
    }

    slot = &s_history[s_history_head];
    if (error == UPG_OK && s_pending_baud != 0U)
    {
        rt_uint8_t ack_wire[NUPG_OVERHEAD + 16U];
        rt_size_t ack_len = nupg_encode(ack_wire, sizeof(ack_wire), &reply);
        rt_size_t ack_sent = pc_rs232_send(ack_wire, ack_len);
        rt_bool_t ack_drained = (ack_sent == ack_len) && pc_rs232_wait_tx_complete(100U);
        if (ack_drained && pc_rs232_set_baudrate(s_pending_baud) == RT_EOK)
        {
            if (s_pending_baud != s_entry_baud)
            {
                s_baud_boosted = RT_TRUE;
                s_baud_probe_seq = request.sequence;
                s_baud_probe_tick = rt_tick_get();
                s_baud_probe_pending = RT_TRUE;
            }
            else
            {
                s_baud_boosted = RT_FALSE;
                s_baud_probe_pending = RT_FALSE;
            }
            memcpy(slot->reply, ack_wire, ack_len);
            slot->reply_size = ack_len;
        }
        else
        {
            /* Never cache an ACK for a baud switch that failed TX drain or hardware reconfig. */
            s_baud_boosted = RT_FALSE;
            s_baud_probe_pending = RT_FALSE;
            s_error = UPG_UART;
            payload[3] = UPG_UART;
            reply.type = NUPG_ERROR;
            slot->reply_size = nupg_encode(slot->reply, sizeof(slot->reply), &reply);
        }
        s_history_head = (s_history_head + 1U) % HISTORY_SLOTS;
        slot->sequence = request.sequence;
        slot->wire_len = s_rx_len;
        slot->wire_crc = wire_crc;
        s_sequence = request.sequence;
        s_pending_baud = 0U;
    }
    else
    {
        s_history_head = (s_history_head + 1U) % HISTORY_SLOTS;
        slot->reply_size = nupg_encode(slot->reply, sizeof(slot->reply), &reply);
        slot->sequence = request.sequence;
        slot->wire_len = s_rx_len;
        slot->wire_crc = wire_crc;
        s_sequence = request.sequence;
        (void)pc_rs232_send(slot->reply, slot->reply_size);
    }
    if (error == UPG_OK && request.type == NUPG_ABORT)
    {
        rt_bool_t need_restore;
        ntn_upgrade_lock();
        need_restore = close_pc_session_locked();
        ntn_upgrade_unlock();
        if (need_restore)
            restore_pc_baud();
    }
}

static rt_size_t encode_nupg_status_reply(rt_uint32_t session, rt_uint32_t sequence,
                                          enum upgrade_error error,
                                          rt_uint8_t *out, rt_size_t cap)
{
    struct nupg_frame reply;
    rt_uint8_t payload[16] = {0};

    payload[0] = ntn_stage_current()->state;
    payload[1] = s_job != JOB_NONE;
    payload[2] = s_phase;
    payload[3] = error == UPG_OK ? s_error : error;
    payload[4] = ntn_stage_current()->profile;
    payload[5] = s_receiving_deflate ? 1U : 0U;
    payload[6] = (rt_uint8_t)(s_last_data_seq >> 8);
    payload[7] = (rt_uint8_t)s_last_data_seq;
    put_u32(payload + 8, s_progress, RT_FALSE);
    put_u32(payload + 12, s_total, RT_FALSE);
    reply.type = error == UPG_OK ? NUPG_ACK : NUPG_ERROR;
    reply.session = session;
    reply.sequence = sequence;
    reply.payload = payload;
    reply.payload_size = sizeof(payload);
    return nupg_encode(out, cap, &reply);
}

rt_size_t ntn_upgrade_bt_handle(rt_uint32_t boot_id, rt_uint16_t conn_seq,
                                rt_uint8_t sync_seq,
                                const rt_uint8_t *wire, rt_size_t wire_len,
                                rt_uint8_t *reply_out, rt_size_t reply_cap)
{
    struct nupg_frame request;
    struct reply_slot *slot;
    rt_uint32_t wire_crc;
    enum upgrade_error error;
    unsigned int i;
    rt_size_t out_len = 0U;
    rt_bool_t need_restore_baud = RT_FALSE;
    rt_bool_t bridge_ok = (boot_id != 0U && conn_seq != 0U) ? RT_TRUE : RT_FALSE;

    if (wire == RT_NULL || reply_out == RT_NULL || reply_cap < NUPG_OVERHEAD + 16U)
        return 0U;
    if (!ntn_upgrade_available())
        return 0U;
    if (nupg_decode(&request, wire, wire_len) != 0)
        return 0U;

    wire_crc = get_u32(wire + wire_len - 4U, RT_FALSE);

    /* Atomically reconcile expired PC/BT sessions and claim BT channel ownership under s_upg_lock. */
    ntn_upgrade_lock();
    need_restore_baud = expire_pc_if_idle_locked();
    expire_bt_if_idle_locked();

    /* Reject Bluetooth NUPG if wired RS232 NTN upgrade session is still live. */
    if (s_pc_open || s_pc_in_op)
    {
        ntn_upgrade_unlock();
        if (need_restore_baud)
            restore_pc_baud();
        return encode_nupg_status_reply(request.session, request.sequence, UPG_BUSY,
                                        reply_out, reply_cap);
    }

    /* Never let a Bluetooth NUPG handshake disturb an active MCU Bluetooth OTA session. */
    if (bt_mcu_ota_target_is_active())
    {
        ntn_upgrade_unlock();
        if (need_restore_baud)
            restore_pc_baud();
        if (request.type == NUPG_HELLO && request.payload_size == 0U)
            return encode_nupg_status_reply(request.session, request.sequence, UPG_OK,
                                            reply_out, reply_cap);
        return encode_nupg_status_reply(request.session, request.sequence, UPG_BUSY,
                                        reply_out, reply_cap);
    }

    /* Unsynced / legacy bridge may still read-only query HELLO status, never mutate state. */
    if (!bridge_ok)
    {
        ntn_upgrade_unlock();
        if (need_restore_baud)
            restore_pc_baud();
        if (request.type == NUPG_HELLO && request.payload_size == 0U)
            return encode_nupg_status_reply(request.session, request.sequence, UPG_OK,
                                            reply_out, reply_cap);
        return encode_nupg_status_reply(request.session, request.sequence, UPG_REQUEST,
                                        reply_out, reply_cap);
    }

    /* Fresh HELLO (seq=1) opens or re-attaches a Bluetooth NUPG session.
     * On reconnect after disconnect, abort uncommitted RECEIVING upload so new session
     * starts cleanly from scratch, while preserving any in-flight JOB_INSTALL/JOB_HASH. */
    if (request.type == NUPG_HELLO && request.sequence == 1U && request.payload_size == 0U)
    {
        rt_bool_t owner_changed = (!s_bt_open || s_active_chan != UPG_CHAN_BT ||
                                   s_bt_boot_id != boot_id ||
                                   s_bt_conn_seq != conn_seq || s_bt_sync_seq != sync_seq ||
                                   s_session != request.session);
        if (owner_changed)
        {
            if (s_receiving)
            {
                s_receiving = RT_FALSE;
                release_deflate_window();
                upg_release_excl_if_idle_locked();
            }
            s_bt_verified_gen = 0U;
            s_bt_hash_owner_valid = RT_FALSE;
            s_history_head = 0U;
            memset(s_history, 0, sizeof(s_history));
            s_session = request.session;
            s_sequence = 0U;
            s_last_data_seq = 0U;
            s_bt_boot_id = boot_id;
            s_bt_conn_seq = conn_seq;
            s_bt_sync_seq = sync_seq;
            s_active_chan = UPG_CHAN_BT;
            s_bt_open = RT_TRUE;
        }
    }

    if (!s_bt_open || s_active_chan != UPG_CHAN_BT || s_session != request.session ||
        s_bt_boot_id != boot_id || s_bt_conn_seq != conn_seq || s_bt_sync_seq != sync_seq)
    {
        ntn_upgrade_unlock();
        if (need_restore_baud)
            restore_pc_baud();
        if (request.type == NUPG_HELLO && request.payload_size == 0U)
            return encode_nupg_status_reply(request.session, request.sequence, UPG_OK,
                                            reply_out, reply_cap);
        return encode_nupg_status_reply(request.session, request.sequence, UPG_BUSY,
                                        reply_out, reply_cap);
    }

    s_bt_activity = rt_tick_get();

    /* Idempotent replay for exact retried frame sequence over Bluetooth. */
    if (request.sequence <= s_sequence)
    {
        for (i = 0U; i < HISTORY_SLOTS; ++i)
        {
            if (s_history[i].sequence == request.sequence &&
                s_history[i].wire_len == wire_len &&
                s_history[i].wire_crc == wire_crc)
            {
                if (s_history[i].reply_size <= reply_cap)
                {
                    out_len = s_history[i].reply_size;
                    memcpy(reply_out, s_history[i].reply, out_len);
                }
                ntn_upgrade_unlock();
                if (need_restore_baud)
                    restore_pc_baud();
                return out_len;
            }
        }
        if (request.type != NUPG_HELLO || request.payload_size != 0U)
        {
            ntn_upgrade_unlock();
            if (need_restore_baud)
                restore_pc_baud();
            return encode_nupg_status_reply(request.session, request.sequence, UPG_REQUEST,
                                            reply_out, reply_cap);
        }
    }
    if (request.sequence != s_sequence + 1U &&
        (request.type != NUPG_HELLO || request.payload_size != 0U))
    {
        ntn_upgrade_unlock();
        if (need_restore_baud)
            restore_pc_baud();
        return encode_nupg_status_reply(request.session, request.sequence, UPG_REQUEST,
                                        reply_out, reply_cap);
    }

    /* Mark in-flight operation before releasing s_upg_lock so housekeeping / PC_ENTER cannot evict BT. */
    s_bt_in_op = RT_TRUE;
    ntn_upgrade_unlock();

    if (need_restore_baud)
        restore_pc_baud();

    error = execute(&request, RT_TRUE);

    ntn_upgrade_lock();
    out_len = encode_nupg_status_reply(s_session, request.sequence, error, reply_out, reply_cap);
    if (request.sequence == s_sequence + 1U && out_len > 0U && out_len <= sizeof(slot->reply))
    {
        slot = &s_history[s_history_head];
        s_history_head = (s_history_head + 1U) % HISTORY_SLOTS;
        memcpy(slot->reply, reply_out, out_len);
        slot->reply_size = out_len;
        slot->sequence = request.sequence;
        slot->wire_len = wire_len;
        slot->wire_crc = wire_crc;
        s_sequence = request.sequence;
    }
    if (error == UPG_OK && request.type == NUPG_ABORT)
    {
        close_bt_session_locked();
    }
    s_bt_activity = rt_tick_get();
    s_bt_in_op = RT_FALSE;
    ntn_upgrade_unlock();
    return out_len;
}

void ntn_upgrade_pc_reset_rx(void)
{
    /* Drop only an in-progress partial wire frame; preserve committed session/seq/offset. */
    s_rx_len = 0U;
    s_pc_activity = rt_tick_get();
}

rt_bool_t ntn_upgrade_pc_input(const rt_uint8_t *data, rt_size_t len)
{
    static const rt_uint8_t magic[] = "NUPG";
    rt_size_t i;

    ntn_upgrade_lock();
    if (!pc_session_live())
    {
        ntn_upgrade_unlock();
        return RT_FALSE;
    }
    if (s_rx_len != 0U && rt_tick_get() - s_pc_activity >= rt_tick_from_millisecond(500U))
        s_rx_len = 0U;
    s_pc_activity = rt_tick_get();
    s_pc_in_op = RT_TRUE;
    ntn_upgrade_unlock();

    for (i = 0U; i < len && s_pc_open; ++i)
    {
        if (s_rx_len < 4U && data[i] != magic[s_rx_len])
        {
            s_rx_len = 0U;
            if (data[i] != magic[0]) continue;
        }
        s_rx[s_rx_len++] = data[i];
        if (s_rx_len >= NUPG_HEADER_SIZE)
        {
            rt_size_t size = ((rt_size_t)s_rx[16] << 8) | s_rx[17];
            if (size > NUPG_MAX_PAYLOAD || s_rx[4] != NUPG_VERSION)
                s_rx_len = 0U;
            else if (s_rx_len == NUPG_OVERHEAD + size)
            {
                handle_frame();
                s_rx_len = 0U;
                /* Refresh activity after handle_frame() so a slow NOR erase never ages out trailing bytes. */
                s_pc_activity = rt_tick_get();
            }
        }
    }
    ntn_upgrade_lock();
    s_pc_in_op = RT_FALSE;
    ntn_upgrade_unlock();
    return RT_TRUE;
}
