/* Copyright (c) 2026, youyoutech. SPDX-License-Identifier: Apache-2.0 */
#include "ntn_upgrade.h"
#include "ntn_upgrade_rom.h"
#include "ntn_upgrade_store.h"
#include "ntn_upgrade_wire.h"
#include "app_flash.h"
#include "hw_power.h"
#include "ntn_ms150.h"
#include "pc_rs232.h"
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
                     UPG_START, UPG_BACKUP, UPG_VERSION };

#define E31_ADDRESS   0x028000U
#define DSP_ADDRESS   0x3a8000U
#define BOOT_ADDRESS  0x008000U
#define NV_ADDRESS    0x4c4000U
#define SESSION_MS    12000U

static struct rt_semaphore s_work;
static rt_bool_t s_worker_ready;
static volatile enum upgrade_job s_job;
static volatile enum upgrade_phase s_phase;
static volatile enum upgrade_error s_error;
static volatile rt_uint32_t s_progress, s_total;
static rt_uint32_t s_received;
static rt_uint8_t s_block[NTN_ROM_SECTOR], s_table[NTN_ROM_SECTOR], s_page[NTN_ROM_PAGE];

static volatile rt_bool_t s_pc_open;
static rt_bool_t s_receiving;
static rt_tick_t s_pc_activity;
static rt_uint32_t s_session, s_sequence;
static rt_size_t s_rx_len, s_last_size, s_reply_size;
static rt_uint8_t s_rx[NUPG_MAX_FRAME], s_last[NUPG_MAX_FRAME], s_reply[NUPG_OVERHEAD + 16U];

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

rt_bool_t ntn_upgrade_pc_active(void)
{
    return s_pc_open && rt_tick_get() - s_pc_activity < rt_tick_from_millisecond(SESSION_MS);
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

static rt_bool_t read_sector(rt_uint32_t address, rt_uint8_t *data)
{
    rt_size_t offset;
    for (offset = 0U; offset < NTN_ROM_SECTOR; offset += NTN_ROM_PAGE)
    {
        if (!ntn_rom_read(address + offset, data + offset)) return RT_FALSE;
        beat();
    }
    return RT_TRUE;
}

static enum upgrade_error preflight(void)
{
    if (!ntn_rom_read(0U, s_table))
        return UPG_READ;
    if (!table_valid(s_table))
        return UPG_LAYOUT;
    if (!ntn_rom_read(E31_ADDRESS, s_block) || !ntn_rom_read(E31_ADDRESS, s_page))
        return UPG_READ;
    if (memcmp(s_block, s_page, NTN_ROM_PAGE) != 0 ||
        memcmp(s_table, s_page, NTN_ROM_PAGE) == 0)
        return UPG_COMPARE;
    return UPG_OK;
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
    record->table_crc = nupg_crc32(s_table, sizeof(s_table));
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
        nupg_crc32(s_table, sizeof(s_table)) != record->table_crc)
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

static enum upgrade_error erase_range(rt_uint32_t address, rt_uint32_t length)
{
    while (length != 0U)
    {
        rt_uint32_t step = address % 65536U == 0U && length >= 65536U ? 65536U : NTN_ROM_SECTOR;
        if (!power_ok()) return UPG_STORAGE;
        if (!ntn_rom_erase(address, step)) return UPG_ERASE;
        address += step;
        length -= step;
        beat();
    }
    return UPG_OK;
}

static enum upgrade_error program_image(rt_uint32_t address, rt_uint32_t cache,
                                        rt_uint32_t length, rt_uint32_t erase_length)
{
    rt_uint32_t offset;
    enum upgrade_error result = erase_range(address, erase_length);

    if (result != UPG_OK)
        return result;
    for (offset = 0U; offset < erase_length; offset += NTN_ROM_SECTOR)
    {
        rt_size_t data_size = offset < length ? length - offset : 0U;
        rt_size_t page_offset;

        if (data_size > NTN_ROM_SECTOR) data_size = NTN_ROM_SECTOR;
        memset(s_block, 0xff, sizeof(s_block));
        if (data_size > 0U)
        {
            if (!power_ok()) return UPG_STORAGE;
            if (!ntn_stage_read(cache + offset, s_block, data_size)) return UPG_STORAGE;
            if (!ntn_rom_write(address + offset, s_block, data_size)) return UPG_WRITE;
        }
        for (page_offset = 0U; page_offset < NTN_ROM_SECTOR; page_offset += NTN_ROM_PAGE)
        {
            if (!ntn_rom_read(address + offset + page_offset, s_page)) return UPG_READ;
            if (memcmp(s_page, s_block + page_offset, NTN_ROM_PAGE) != 0) return UPG_COMPARE;
            beat();
        }
        s_progress += data_size;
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
            if (!ntn_rom_write_page(0x02U, NV_ADDRESS + copy + offset, s_block + offset))
                return UPG_WRITE;
    memset(s_block + NTN_CA034_NV_SIZE, 0xff, NTN_ROM_PAGE);
    for (offset = 0U; offset < NTN_NV_BACKUP_SIZE; offset += NTN_ROM_PAGE)
    {
        rt_size_t within = offset % 0x2000U;
        const rt_uint8_t *expected = s_block + (within < NTN_CA034_NV_SIZE ? within : NTN_CA034_NV_SIZE);
        if (!ntn_rom_read(NV_ADDRESS + offset, s_page)) return UPG_READ;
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
        if (i != NTN_ROM_PAGE && !ntn_rom_write_page(0x32U, offset, s_table + offset))
            return UPG_WRITE;
        if (!ntn_rom_read(offset, s_page)) return UPG_READ;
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

    s_phase = PHASE_PROBE;
    if (!pending(record.state) && partial && !ntn_rom_verify_boot(version))
        return dynamic ? UPG_VERSION : UPG_START;
    if (!ntn_rom_open(RT_TRUE))
        return UPG_ROM;
    if (!pending(record.state))
    {
        result = preflight();
        if (result != UPG_OK) return result;
        if (!backup_before_install(&record)) return UPG_BACKUP;
    }
    else if (!load_backups(&record))
        return UPG_BACKUP;

    if (!save_phase(NTN_STAGE_INSTALLING, &record)) return UPG_STORAGE;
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
        if (result != UPG_OK) return result;
    }
    if (mask & NTN_SELECT_NV)
    {
        s_phase = PHASE_NV;
        result = program_nv(ntn_stage_component_offset(&record, 3U));
        if (result != UPG_OK) return result;
    }

    s_phase = PHASE_TABLE;
    if (!save_phase(NTN_STAGE_TABLE, &record)) return UPG_STORAGE;
    result = program_table(record.stamp);
    if (result != UPG_OK) return result;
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
        s_phase = PHASE_CACHE;
        if (!ntn_stage_check_image(&record))
            return UPG_IMAGE;
        if (job == JOB_HASH)
            return save_phase(NTN_STAGE_READY, &record) ? UPG_OK : UPG_STORAGE;
    }
    if (!power_ok())
        return UPG_STORAGE;
    if (ntn_upgrade_uart_acquire() != RT_EOK)
        return UPG_UART;
    if (job == JOB_PROBE)
    {
        s_phase = PHASE_PROBE;
        result = ntn_rom_open(RT_FALSE) ? preflight() : UPG_ROM;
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

static void upgrade_worker(void *parameter)
{
    RT_UNUSED(parameter);
    for (;;)
    {
        beat();
        if (rt_sem_take(&s_work, rt_tick_from_millisecond(1000U)) == RT_EOK)
        {
            s_error = run_job(s_job);
            s_job = JOB_NONE;
        }
    }
}

static int ntn_upgrade_init(void)
{
    rt_thread_t worker;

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
    s_rx_len = s_last_size = s_reply_size = 0U;
    s_session = s_sequence = 0U;
    s_receiving = RT_FALSE;
    s_pc_activity = rt_tick_get();
    s_pc_open = RT_TRUE;
}

static void begin_job(enum upgrade_job job)
{
    s_progress = 0U;
    s_total = job == JOB_INSTALL ? ntn_stage_install_size(ntn_stage_current()) : 0U;
    s_error = UPG_OK;
    s_job = job;
    rt_sem_release(&s_work);
}

static enum upgrade_error execute(const struct nupg_frame *frame)
{
    const struct ntn_stage_record *record = ntn_stage_current();
    rt_uint32_t offset, total = ntn_stage_image_size(record);
    rt_size_t length = frame->payload_size;

    if (frame->type == NUPG_HELLO || frame->type == NUPG_ABORT)
        return length == 0U ? UPG_OK : UPG_REQUEST;
    if (s_job != JOB_NONE)
        return UPG_BUSY;
    if (frame->type == NUPG_PROBE && length == 0U && !pending(record->state))
    {
        begin_job(JOB_PROBE);
        return UPG_OK;
    }
    if (frame->type == NUPG_INSTALL && length == 0U &&
        (record->state == NTN_STAGE_READY ||
         (pending(record->state) && record->state != NTN_STAGE_INVALID)))
    {
        begin_job(JOB_INSTALL);
        return UPG_OK;
    }
    if (pending(record->state))
        return UPG_BUSY;
    if (frame->type == NUPG_BEGIN && length > 0U)
    {
        rt_uint32_t profile = frame->payload[0];
        struct ntn_stage_manifest manifest;
        const struct ntn_stage_manifest *image = RT_NULL;
        unsigned int i;

        if (ntn_stage_profile_mask(profile) == 0U)
            return UPG_REQUEST;
        if (profile >= NTN_DYNAMIC_PROFILE)
        {
            if (length != 1U + NTN_MANIFEST_SIZE)
                return UPG_REQUEST;
            for (i = 0U; i < NTN_COMPONENT_COUNT; ++i)
                manifest.sizes[i] = get_u32(frame->payload + 1U + 4U * i, RT_FALSE);
            memcpy(manifest.hashes, frame->payload + 1U + sizeof(manifest.sizes), sizeof(manifest.hashes));
            memcpy(manifest.version, frame->payload + 1U + sizeof(manifest.sizes) + sizeof(manifest.hashes),
                   sizeof(manifest.version));
            if (!ntn_stage_manifest_valid(profile, &manifest))
                return UPG_REQUEST;
            image = &manifest;
        }
        else if (length != 1U)
            return UPG_REQUEST;
        if (!power_ok() || !ntn_stage_begin(profile, image))
            return UPG_STORAGE;
        s_error = UPG_OK;
        s_phase = PHASE_CACHE;
        s_received = 0U;
        s_receiving = RT_TRUE;
        s_progress = 0U;
        s_total = ntn_stage_image_size(ntn_stage_current());
        return UPG_OK;
    }
    if (record->state != NTN_STAGE_RECEIVING || !s_receiving)
        return UPG_REQUEST;
    if (frame->type == NUPG_BLOCK_DATA && length > 4U)
    {
        offset = get_u32(frame->payload, RT_FALSE);
        length -= 4U;
        if (offset != s_received || length > total - s_received)
            return UPG_REQUEST;
        if (!power_ok() || !ntn_stage_receive(offset, frame->payload + 4U, length))
            return UPG_STORAGE;
        s_received += length;
        s_progress = s_received;
        return UPG_OK;
    }
    if (frame->type == NUPG_FINISH_CACHE && length == 0U && s_received == total)
    {
        s_receiving = RT_FALSE;
        begin_job(JOB_HASH);
        return UPG_OK;
    }
    return UPG_REQUEST;
}

static void handle_frame(void)
{
    struct nupg_frame request, reply;
    rt_uint8_t payload[16] = {0};
    enum upgrade_error error;

    if (nupg_decode(&request, s_rx, s_rx_len) != 0)
        return;
    if (s_session == 0U && request.type == NUPG_HELLO && request.sequence == 1U)
        s_session = request.session;
    if (s_session != request.session)
        return;
    if (request.sequence == s_sequence)
    {
        if (s_last_size == s_rx_len && memcmp(s_rx, s_last, s_rx_len) == 0)
            pc_rs232_send(s_reply, s_reply_size);
        return;
    }
    if (request.sequence != s_sequence + 1U)
        return;

    error = execute(&request);
    payload[0] = ntn_stage_current()->state;
    payload[1] = s_job != JOB_NONE;
    payload[2] = s_phase;
    payload[3] = error == UPG_OK ? s_error : error;
    payload[4] = ntn_stage_current()->profile;
    put_u32(payload + 8, s_progress, RT_FALSE);
    put_u32(payload + 12, s_total, RT_FALSE);
    reply.type = error == UPG_OK ? NUPG_ACK : NUPG_ERROR;
    reply.session = s_session;
    reply.sequence = request.sequence;
    reply.payload = payload;
    reply.payload_size = sizeof(payload);
    s_reply_size = nupg_encode(s_reply, sizeof(s_reply), &reply);
    s_sequence = request.sequence;
    s_last_size = s_rx_len;
    memcpy(s_last, s_rx, s_rx_len);
    pc_rs232_send(s_reply, s_reply_size);
    if (error == UPG_OK && request.type == NUPG_ABORT)
        s_pc_open = RT_FALSE;
}

rt_bool_t ntn_upgrade_pc_input(const rt_uint8_t *data, rt_size_t len)
{
    static const rt_uint8_t magic[] = "NUPG";
    rt_size_t i;

    if (!ntn_upgrade_pc_active())
        return RT_FALSE;
    if (s_rx_len != 0U && rt_tick_get() - s_pc_activity >= rt_tick_from_millisecond(500U))
        s_rx_len = 0U;
    s_pc_activity = rt_tick_get();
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
            }
        }
    }
    return RT_TRUE;
}
