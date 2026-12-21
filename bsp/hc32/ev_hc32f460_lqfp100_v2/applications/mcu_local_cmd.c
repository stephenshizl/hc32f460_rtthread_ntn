/* SPDX-License-Identifier: Apache-2.0 */

#include "mcu_local_cmd.h"
#include "bt_mcu_ota.h"
#include "bt_identity.h"
#include "app_telemetry.h"
#include "app_flash.h"
#include "param_manager.h"
#include "pc_rs232.h"
#include "raw_uplink.h"
#include "ntn_ms150.h"
#include "ntn_upgrade.h"
#include "store_forward.h"
#include "gnss_um220.h"
#include "loc2_report.h"
#include "hw_power.h"
#include <rthw.h>
#include <stdlib.h>
#include <string.h>
#ifdef NTN_OTA_APP
#include "ota_app.h"
#include "ota_mailbox.h"
#endif

#define MCU_CMD_COPY_MAX  384U

static rt_uint32_t s_boot_id;
static rt_uint32_t s_confirm_nonce;
static rt_tick_t s_confirm_expiry;
static rt_uint8_t s_confirm_action;
static char s_factory_round[24];

#define MCU_CONFIRM_NONE       0U
#define MCU_CONFIRM_NVCLR      1U
#define MCU_CONFIRM_QUEUECLR   2U

static void cmd_error(char *out, rt_size_t out_size, int code)
{
    rt_snprintf(out, out_size, "\r\n+MCUERROR:%d\r\nERROR\r\n", code);
}

static rt_bool_t parse_u32(const char *text, rt_uint32_t *value)
{
    char *end;
    unsigned long parsed;
    if (text == RT_NULL || *text == '\0')
    {
        return RT_FALSE;
    }
    parsed = strtoul(text, &end, 10);
    if (*end != '\0')
    {
        return RT_FALSE;
    }
    *value = (rt_uint32_t)parsed;
    return RT_TRUE;
}

static rt_bool_t cmd_is_query(const char *cmd, const char *name)
{
    rt_size_t name_len = rt_strlen(name);
    if (rt_strncmp(cmd, name, name_len) != 0)
    {
        return RT_FALSE;
    }
    return (cmd[name_len] == '\0' ||
            (cmd[name_len] == '?' && cmd[name_len + 1U] == '\0')) ? RT_TRUE : RT_FALSE;
}

static const char *cmd_set_value(const char *cmd, const char *name)
{
    rt_size_t name_len = rt_strlen(name);
    if (rt_strncmp(cmd, name, name_len) == 0 && cmd[name_len] == '=')
    {
        return &cmd[name_len + 1U];
    }
    return RT_NULL;
}

static void read_mcu_uid_hex(char out_hex[25])
{
    stc_efm_unique_id_t uid;
    rt_memset(&uid, 0, sizeof(uid));
    EFM_GetUID(&uid);
    rt_snprintf(out_hex, 25U, "%08X%08X%08X",
                (unsigned int)uid.u32UniqueID0,
                (unsigned int)uid.u32UniqueID1,
                (unsigned int)uid.u32UniqueID2);
}

static rt_bool_t handle_round_token(const char *cmd, char *out, rt_size_t out_size,
                                    mcu_cmd_channel_t channel)
{
    const char *value;
    rt_size_t len;
    rt_size_t i;

    if (cmd_is_query(cmd, "AT+MCURND"))
    {
        rt_snprintf(out, out_size,
                    "\r\n+MCURND:{\"round\":\"%s\"}\r\nOK\r\n",
                    s_factory_round);
        return RT_TRUE;
    }
    value = cmd_set_value(cmd, "AT+MCURND");
    if (value == RT_NULL)
    {
        return RT_FALSE;
    }
    if (channel != MCU_CMD_CHANNEL_RS232)
    {
        cmd_error(out, out_size, 5);
        return RT_TRUE;
    }
    len = rt_strlen(value);
    if (len >= sizeof(s_factory_round))
    {
        cmd_error(out, out_size, 1);
        return RT_TRUE;
    }
    for (i = 0U; i < len; i++)
    {
        char ch = value[i];
        if (!((ch >= '0' && ch <= '9') || (ch >= 'A' && ch <= 'Z') ||
              (ch >= 'a' && ch <= 'z') || ch == '-' || ch == '_'))
        {
            cmd_error(out, out_size, 1);
            return RT_TRUE;
        }
    }
    if (len == 3U && rt_strcmp(value, "CLR") == 0)
    {
        s_factory_round[0] = '\0';
    }
    else
    {
        rt_memcpy(s_factory_round, value, len);
        s_factory_round[len] = '\0';
    }
    rt_snprintf(out, out_size,
                "\r\n+MCURND:{\"round\":\"%s\"}\r\nOK\r\n",
                s_factory_round);
    return RT_TRUE;
}

static void ensure_boot_id_initialized(void)
{
    if (s_boot_id == 0U)
    {
        stc_efm_unique_id_t uid;
        rt_uint32_t h = (rt_uint32_t)rt_tick_get() ^ 0xA55A1357U;
        rt_memset(&uid, 0, sizeof(uid));
        EFM_GetUID(&uid);
        h ^= (rt_uint32_t)uid.u32UniqueID0 * 2654435761U;
        h ^= ((rt_uint32_t)uid.u32UniqueID1 << 7) ^ ((rt_uint32_t)uid.u32UniqueID1 >> 25);
        h ^= (rt_uint32_t)uid.u32UniqueID2 * 2246822519U;
        if (h == 0U) h = 1U;
        s_boot_id = h;
    }
}

void mcu_local_get_uid_hex(char *out, rt_size_t out_size)
{
    char uid_hex[25];
    if (out == RT_NULL || out_size == 0U) return;
    read_mcu_uid_hex(uid_hex);
    rt_strncpy(out, uid_hex, out_size - 1U);
    out[out_size - 1U] = '\0';
}

static rt_bool_t handle_identity(const char *cmd, char *out, rt_size_t out_size)
{
    param_config_t cfg;
    char uid_hex[25];
    if (!(cmd_is_query(cmd, "AT+MCUHELLO") || cmd_is_query(cmd, "AT+MCUVER")))
    {
        return RT_FALSE;
    }
    ensure_boot_id_initialized();
    read_mcu_uid_hex(uid_hex);
    param_get_snapshot(&cfg);
    rt_snprintf(out, out_size,
                "\r\n+MCUVER:{\"boot_id\":%u,\"uid\":\"%s\",\"fw\":\"%s\",\"hw\":\"%s\","
                "\"srs\":\"3.0\",\"ctrl\":2,\"build\":\"%s %s\","
                "\"auth_required\":false}\r\nOK\r\n",
                s_boot_id, uid_hex, cfg.dev_sw_ver, cfg.dev_hw_ver, __DATE__, __TIME__);
    return RT_TRUE;
}

static rt_bool_t handle_capability(const char *cmd, char *out, rt_size_t out_size)
{
    if (!cmd_is_query(cmd, "AT+MCUCAP"))
    {
        return RT_FALSE;
    }
    rt_snprintf(out, out_size,
                "\r\n+MCUCAP:{\"udp\":true,\"domain\":true,\"rx_query\":true,"
                "\"rx_push\":true,\"rx_push_verified\":false,"
                "\"downlink_to_rs232\":false,\"factory_v2\":true,\"baud_probe\":1,\"link_chk\":1,"
                "\"rx_error_counters\":true,\"bt_data_src\":true,\"bt_raw_req\":9,\"bt_raw_ack\":10,"
                "\"bt_queue_limit\":31,\"bt_ntn_ota\":%s,\"bt_ntn_req\":13,\"bt_ntn_resp\":14,"
#ifdef NTN_OTA_APP
                "\"upgrade\":true,"
#ifdef NTN_OTA_APP_VERIFY
                "\"bt_mcu_ota\":true,\"bt_ota_req\":11,\"bt_ota_resp\":12,\"bt_ota_chunk\":512,"
#else
                "\"bt_mcu_ota\":false,"
#endif
                "\"ota_storage_ready\":%s,\"ota_layout\":%u,\"boot_abi\":%u,\"recovery_baud\":19200,"
                "\"ota_max\":%u,\"raw_max\":256}\r\nOK\r\n",
                ntn_upgrade_available() ? "true" : "false",
                app_flash_get_partition("download") && app_flash_get_partition("ota_scratch") ? "true" : "false",
                NTN_OTA_LAYOUT_ID, NTN_OTA_BOOT_ABI, NTN_OTA_PACKAGE_MAX);
#else
                "\"upgrade\":false,\"bt_mcu_ota\":false,\"raw_max\":256}\r\nOK\r\n",
                ntn_upgrade_available() ? "true" : "false");
#endif
    return RT_TRUE;
}

static const char *persisted_text(rt_bool_t persisted)
{
    return persisted ? "true" : "false";
}

static rt_bool_t s_baud_change_pending;

typedef enum
{
    PROBE_IDLE = 0,
    PROBE_RESERVED,
    PROBE_SWITCHING,
    PROBE_ACTIVE,
    PROBE_REVERTING,
    PROBE_REVERT_FAILED
} mcu_probe_state_t;

static mcu_probe_state_t s_probe_state = PROBE_IDLE;
static char s_probe_sid[12];
static rt_uint32_t s_probe_txn_seq = 1U;
static rt_uint32_t s_probe_orig_eff;
static rt_uint32_t s_probe_orig_saved;
static rt_uint32_t s_probe_target;
static rt_uint32_t s_probe_idle_ms;
static rt_tick_t s_probe_idle_deadline;
static rt_tick_t s_probe_total_deadline;
static rt_uint32_t s_probe_expected_seq;
static rt_uint32_t s_probe_frames_ok;
static rt_uint32_t s_probe_reverts;
static rt_uint32_t s_probe_base_rx_err;
static char s_probe_err[32] = "NONE";
static volatile rt_bool_t s_probe_hw_busy = RT_FALSE;
static volatile rt_bool_t s_probe_hw_cancel = RT_FALSE;
static rt_uint32_t s_probe_revert_pending_seq = 0U;
static rt_tick_t s_probe_revert_pending_tick = 0U;
static rt_tick_t s_probe_revert_fail_tick = 0U;
static rt_uint8_t s_probe_revert_retry_cnt = 0U;
static rt_bool_t s_probe_reopen_required = RT_FALSE;

typedef struct
{
    mcu_probe_state_t expected_state;
    rt_uint32_t txn_seq;
    char sid[12];
} probe_guard_ctx_t;

static rt_bool_t probe_state_is_open_guard(const mcu_probe_state_t st)
{
    return (st == PROBE_RESERVED || st == PROBE_SWITCHING || st == PROBE_ACTIVE)
           ? RT_TRUE : RT_FALSE;
}

static const char *probe_state_name(mcu_probe_state_t state)
{
    switch (state)
    {
    case PROBE_RESERVED: return "RESERVED";
    case PROBE_SWITCHING: return "SWITCHING";
    case PROBE_ACTIVE: return "ACTIVE";
    case PROBE_REVERTING: return "REVERTING";
    case PROBE_REVERT_FAILED: return "REVERT_FAILED";
    default: return "IDLE";
    }
}

static int probe_hex_nibble(char ch)
{
    if (ch >= '0' && ch <= '9') return ch - '0';
    if (ch >= 'A' && ch <= 'F') return ch - 'A' + 10;
    if (ch >= 'a' && ch <= 'f') return ch - 'a' + 10;
    return -1;
}

static rt_bool_t probe_parse_hex_u32(const char *s, rt_size_t exact_len, rt_uint32_t *out)
{
    rt_uint32_t v = 0U;
    rt_size_t i;
    if (s == RT_NULL || rt_strlen(s) != exact_len) return RT_FALSE;
    for (i = 0U; i < exact_len; i++)
    {
        int nib = probe_hex_nibble(s[i]);
        if (nib < 0) return RT_FALSE;
        v = (v << 4) | (rt_uint32_t)nib;
    }
    *out = v;
    return RT_TRUE;
}

static rt_bool_t probe_normalize_sid(const char *s, char out[12])
{
    static const char hex[] = "0123456789ABCDEF";
    rt_size_t i;
    if (s == RT_NULL || rt_strlen(s) != 8U) return RT_FALSE;
    for (i = 0U; i < 8U; i++)
    {
        int nib = probe_hex_nibble(s[i]);
        if (nib < 0) return RT_FALSE;
        out[i] = hex[nib];
    }
    out[8] = '\0';
    return RT_TRUE;
}

static rt_uint32_t probe_crc32_ieee(const rt_uint8_t *data, rt_size_t len)
{
    rt_uint32_t crc = 0xFFFFFFFFUL;
    rt_size_t i;
    for (i = 0U; i < len; i++)
    {
        int bit;
        crc ^= (rt_uint32_t)data[i];
        for (bit = 0; bit < 8; bit++)
        {
            crc = (crc & 1UL) ? ((crc >> 1) ^ 0xEDB88320UL) : (crc >> 1);
        }
    }
    return crc ^ 0xFFFFFFFFUL;
}

static void probe_discard_parsers(void)
{
    app_telemetry_discard_maint_partial();
    ntn_at_line_discard_partial();
}

static rt_bool_t probe_expired_locked(rt_tick_t now)
{
    return ((rt_int32_t)(now - s_probe_idle_deadline) >= 0 ||
            (rt_int32_t)(now - s_probe_total_deadline) >= 0) ? RT_TRUE : RT_FALSE;
}

static rt_tick_t probe_cap_idle_deadline(rt_tick_t now, rt_uint32_t idle_ms,
                                         rt_tick_t total_deadline)
{
    rt_tick_t dl = now + rt_tick_from_millisecond(idle_ms);
    if ((rt_int32_t)(dl - total_deadline) > 0) dl = total_deadline;
    return dl;
}

rt_bool_t mcu_local_cmd_baud_probe_is_idle(void)
{
    rt_base_t level = rt_hw_interrupt_disable();
    rt_bool_t idle = (s_probe_state == PROBE_IDLE) ? RT_TRUE : RT_FALSE;
    rt_hw_interrupt_enable(level);
    return idle;
}

rt_bool_t mcu_local_cmd_baud_probe_is_active(void)
{
    rt_base_t level = rt_hw_interrupt_disable();
    rt_bool_t active = (s_probe_state == PROBE_ACTIVE) ? RT_TRUE : RT_FALSE;
    rt_hw_interrupt_enable(level);
    return active;
}

static rt_bool_t handle_mode(const char *cmd, char *out, rt_size_t out_size)
{
    const char *value = cmd_set_value(cmd, "AT+MCUMODE");
    param_config_t cfg;
    rt_uint32_t mode;
    rt_uint8_t boot_mode = PARAM_MODE_AT_PASSTHROUGH;
    rt_bool_t flash_valid = RT_FALSE;
    param_save_policy_t policy = PARAM_SAVE_BEST_EFFORT;
    char mode_buf[16];
    const char *comma;
    rt_err_t result;

    if (cmd_is_query(cmd, "AT+MCUMODE") || cmd_is_query(cmd, "AT+SETWORKMODE"))
    {
        param_get_snapshot(&cfg);
        param_get_boot_work_mode(&boot_mode, &flash_valid);
        rt_snprintf(out, out_size,
                    "\r\n+MCUMODE:{\"saved\":%u,\"effective\":%u,\"revision\":%u,"
                    "\"persisted\":%s,\"flash_valid\":%s}\r\nOK\r\n",
                    (unsigned int)boot_mode, (unsigned int)cfg.work_mode, cfg.revision,
                    persisted_text(param_has_persisted_config()),
                    persisted_text(flash_valid));
        return RT_TRUE;
    }
    if (value == RT_NULL)
    {
        value = cmd_set_value(cmd, "AT+SETWORKMODE");
    }
    if (value == RT_NULL)
    {
        return RT_FALSE;
    }
    comma = rt_strstr(value, ",");
    if (comma != RT_NULL)
    {
        rt_size_t prefix_len = (rt_size_t)(comma - value);
        if (prefix_len == 0U || prefix_len >= sizeof(mode_buf) ||
            rt_strcmp(comma + 1U, "RAM") != 0)
        {
            cmd_error(out, out_size, 1);
            return RT_TRUE;
        }
        rt_memcpy(mode_buf, value, prefix_len);
        mode_buf[prefix_len] = '\0';
        value = mode_buf;
        policy = PARAM_SAVE_RAM_ONLY;
    }
    if (!parse_u32(value, &mode) || mode > 1U)
    {
        cmd_error(out, out_size, 1);
        return RT_TRUE;
    }
    result = param_set_work_mode((rt_uint8_t)mode, policy);
    if (result < 0)
    {
        cmd_error(out, out_size, 3);
        return RT_TRUE;
    }
    app_telemetry_on_work_mode_updated((rt_uint8_t)mode);
    ntn_bridge_set((rt_uint8_t)mode == PARAM_MODE_AT_PASSTHROUGH);
    if ((rt_uint8_t)mode == PARAM_MODE_RAW_UPLINK)
    {
        ntn_service_request_reconnect();
    }
    param_get_snapshot(&cfg);
    param_get_boot_work_mode(&boot_mode, &flash_valid);
    rt_snprintf(out, out_size,
                "\r\n+MCUAPPLY:{\"state\":\"APPLIED\",\"rev\":%u,\"mode\":%u,"
                "\"saved\":%u,\"persisted\":%s,\"volatile\":%s}\r\nOK\r\n",
                cfg.revision, cfg.work_mode, (unsigned int)boot_mode,
                persisted_text(result == RT_EOK && policy != PARAM_SAVE_RAM_ONLY),
                persisted_text(policy == PARAM_SAVE_RAM_ONLY || result != RT_EOK));
    return RT_TRUE;
}

static rt_bool_t handle_transfer_mode(const char *cmd, char *out, rt_size_t out_size)
{
    const char *value = cmd_set_value(cmd, "AT+MCUTRANSFERMODE");
    rt_uint32_t mode;
    if (cmd_is_query(cmd, "AT+MCUTRANSFERMODE"))
    {
        rt_snprintf(out, out_size,
                    "\r\n+MCUTRANSFERMODE:{\"saved\":0,\"effective\":0,\"name\":\"RAW\"}\r\nOK\r\n");
        return RT_TRUE;
    }
    if (value == RT_NULL)
    {
        return RT_FALSE;
    }
    if (!parse_u32(value, &mode))
    {
        cmd_error(out, out_size, 1);
    }
    else if (mode != 0U)
    {
        cmd_error(out, out_size, 2);
    }
    else
    {
        rt_snprintf(out, out_size,
                    "\r\n+MCUAPPLY:{\"state\":\"APPLIED\",\"transfermode\":0}\r\nOK\r\n");
    }
    return RT_TRUE;
}

static rt_bool_t handle_host(const char *cmd, char *out, rt_size_t out_size)
{
    const char *value = cmd_set_value(cmd, "AT+MCUHOST");
    param_config_t cfg;
    rt_err_t result;
    if (cmd_is_query(cmd, "AT+MCUHOST") || cmd_is_query(cmd, "AT+MCUIP"))
    {
        param_get_snapshot(&cfg);
        rt_snprintf(out, out_size,
                    "\r\n+MCUHOST:{\"host\":\"%s\",\"configured\":%s,"
                    "\"remote_port\":%u,\"endpoint_id\":\"%08X\","
                    "\"revision\":%u}\r\nOK\r\n",
                    cfg.host, param_endpoint_is_configured() ? "true" : "false",
                    cfg.remote_port, param_get_endpoint_identity(), cfg.revision);
        return RT_TRUE;
    }
    if (value == RT_NULL)
    {
        value = cmd_set_value(cmd, "AT+MCUIP");
    }
    if (value == RT_NULL)
    {
        return RT_FALSE;
    }
    result = param_set_host(value, PARAM_SAVE_BEST_EFFORT);
    if (result < 0)
    {
        cmd_error(out, out_size, (result == -RT_EINVAL) ? 1 : 3);
    }
    else
    {
        param_get_snapshot(&cfg);
        rt_snprintf(out, out_size,
                    "\r\n+MCUAPPLY:{\"state\":\"APPLIED\",\"rev\":%u,"
                    "\"host\":\"%s\",\"persisted\":%s}\r\nOK\r\n", cfg.revision, cfg.host, persisted_text(result == RT_EOK));
    }
    return RT_TRUE;
}

static rt_bool_t handle_port(const char *cmd, char *out, rt_size_t out_size)
{
    const char *value = cmd_set_value(cmd, "AT+MCUPORT");
    param_config_t cfg;
    rt_uint32_t remote_port;
    rt_uint32_t local_port;
    char *comma;
    char copy[24];

    if (cmd_is_query(cmd, "AT+MCUPORT"))
    {
        param_get_snapshot(&cfg);
        rt_snprintf(out, out_size,
                    "\r\n+MCUPORT:{\"remote\":%u,\"local\":%u,\"revision\":%u}\r\nOK\r\n",
                    cfg.remote_port, cfg.local_port, cfg.revision);
        return RT_TRUE;
    }
    if (value == RT_NULL)
    {
        return RT_FALSE;
    }
    if (rt_strlen(value) >= sizeof(copy))
    {
        cmd_error(out, out_size, 1);
        return RT_TRUE;
    }
    rt_strncpy(copy, value, sizeof(copy) - 1U);
    copy[sizeof(copy) - 1U] = '\0';
    comma = strchr(copy, ',');
    if (comma == RT_NULL)
    {
        cmd_error(out, out_size, 1);
        return RT_TRUE;
    }
    *comma = '\0';
    if (!parse_u32(copy, &remote_port) || !parse_u32(comma + 1, &local_port) ||
        remote_port == 0U || remote_port > 65535U || local_port > 65535U)
    {
        cmd_error(out, out_size, 1);
        return RT_TRUE;
    }
    rt_err_t result = param_set_ports((rt_uint16_t)remote_port, (rt_uint16_t)local_port, PARAM_SAVE_BEST_EFFORT);
    if (result < 0)
    {
        cmd_error(out, out_size, 3);
    }
    else
    {
        param_get_snapshot(&cfg);
        rt_snprintf(out, out_size,
                    "\r\n+MCUAPPLY:{\"state\":\"APPLIED\",\"rev\":%u,"
                    "\"remote\":%u,\"local\":%u,\"persisted\":%s}\r\nOK\r\n",
                    cfg.revision, cfg.remote_port, cfg.local_port, persisted_text(result == RT_EOK));
    }
    return RT_TRUE;
}

void mcu_local_cmd_complete_baud(rt_uint32_t baud, rt_bool_t port_ready,
                                 char *out, rt_size_t out_size)
{
    rt_err_t result;
    rt_base_t level;

    if (!port_ready)
    {
        cmd_error(out, out_size, 6U);
    }
    else if (baud == pc_rs232_get_baudrate() && !pc_rs232_is_rx_ready())
    {
        /* Refuse to persist or report APPLIED when RX is closed/quarantined. */
        cmd_error(out, out_size, 3U);
    }
    else if (baud != pc_rs232_get_baudrate() && pc_rs232_set_baudrate(baud) != RT_EOK)
    {
        cmd_error(out, out_size, 3U);
    }
    else if (!pc_rs232_is_rx_ready())
    {
        cmd_error(out, out_size, 3U);
    }
    else
    {
        result = param_set_rs232_baud(baud, PARAM_SAVE_BEST_EFFORT);
        rt_snprintf(out, out_size,
                    "\r\n+MCUAPPLY:{\"state\":\"APPLIED\",\"baud\":%u,\"persisted\":%s}\r\nOK\r\n",
                    baud, persisted_text(result == RT_EOK));
    }
    level = rt_hw_interrupt_disable();
    s_baud_change_pending = RT_FALSE;
    rt_hw_interrupt_enable(level);
}

static rt_bool_t handle_baud(const char *cmd, char *out, rt_size_t out_size,
                             mcu_cmd_action_t *action)
{
    const char *value = cmd_set_value(cmd, "AT+MCURS232");
    rt_uint32_t baud;
    rt_base_t level;
    char copy[40];
    char *suffix;

    if (cmd_is_query(cmd, "AT+MCURS232") || cmd_is_query(cmd, "AT+MCUBAUD"))
    {
        rt_snprintf(out, out_size,
                    "\r\n+MCURS232:{\"saved_baud\":%u,\"effective_baud\":%u,"
                    "\"format\":\"8N1\",\"persisted\":%s}\r\nOK\r\n",
                    param_get_rs232_baud(), pc_rs232_get_baudrate(),
                    persisted_text(param_has_persisted_config()));
        return RT_TRUE;
    }
    if (value == RT_NULL)
    {
        value = cmd_set_value(cmd, "AT+MCUBAUD");
    }
    if (value == RT_NULL)
    {
        return RT_FALSE;
    }
    if (rt_strlen(value) >= sizeof(copy))
    {
        cmd_error(out, out_size, 1);
        return RT_TRUE;
    }
    rt_strncpy(copy, value, sizeof(copy) - 1U);
    copy[sizeof(copy) - 1U] = '\0';
    suffix = strchr(copy, ',');
    if (suffix != RT_NULL)
    {
        *suffix++ = '\0';
        if (rt_strcmp(suffix, "8,N,1") != 0)
        {
            cmd_error(out, out_size, 1);
            return RT_TRUE;
        }
    }
    if (!parse_u32(copy, &baud) || !param_baud_is_valid(baud))
    {
        cmd_error(out, out_size, 1);
        return RT_TRUE;
    }
    if (ntn_upgrade_pc_active())
    {
        cmd_error(out, out_size, 6);
        return RT_TRUE;
    }
    level = rt_hw_interrupt_disable();
    if (s_baud_change_pending || s_probe_state != PROBE_IDLE)
    {
        rt_hw_interrupt_enable(level);
        cmd_error(out, out_size, 6);
        return RT_TRUE;
    }
    s_baud_change_pending = RT_TRUE;
    rt_hw_interrupt_enable(level);
    if (baud == pc_rs232_get_baudrate())
    {
        mcu_local_cmd_complete_baud(baud, RT_TRUE, out, out_size);
    }
    else
    {
        action->type = MCU_CMD_ACTION_APPLY_RS232_BAUD;
        action->value = baud;
        rt_snprintf(out, out_size,
                    "\r\n+MCUPENDING:{\"action\":\"RS232_BAUD\",\"baud\":%u}\r\n", baud);
    }
    return RT_TRUE;
}

static rt_bool_t handle_raw_pack(const char *cmd, char *out, rt_size_t out_size)
{
    const char *value = cmd_set_value(cmd, "AT+MCURAWPACK");
    param_config_t cfg;
    rt_uint32_t gap;
    rt_uint32_t block;
    rt_uint32_t wait;
    char copy[48];
    char *p1;
    char *p2;

    if (cmd_is_query(cmd, "AT+MCURAWPACK"))
    {
        param_get_snapshot(&cfg);
        rt_snprintf(out, out_size,
                    "\r\n+MCURAWPACK:{\"gap_ms\":%u,\"block_len\":%u,"
                    "\"wait_ms\":%u}\r\nOK\r\n",
                    cfg.raw_gap_ms, cfg.raw_block_len, cfg.raw_wait_ms);
        return RT_TRUE;
    }
    if (value == RT_NULL)
    {
        return RT_FALSE;
    }
    if (rt_strlen(value) >= sizeof(copy))
    {
        cmd_error(out, out_size, 1);
        return RT_TRUE;
    }
    rt_strncpy(copy, value, sizeof(copy) - 1U);
    copy[sizeof(copy) - 1U] = '\0';
    p1 = strchr(copy, ',');
    p2 = (p1 != RT_NULL) ? strchr(p1 + 1, ',') : RT_NULL;
    if (p1 == RT_NULL || p2 == RT_NULL)
    {
        cmd_error(out, out_size, 1);
        return RT_TRUE;
    }
    *p1++ = '\0';
    *p2++ = '\0';
    if (!parse_u32(copy, &gap) || !parse_u32(p1, &block) || !parse_u32(p2, &wait) ||
        gap > 65535U || block > 65535U || wait > 65535U ||
        param_set_raw_pack((rt_uint16_t)gap, (rt_uint16_t)block,
                           (rt_uint16_t)wait, RT_TRUE) != RT_EOK)
    {
        cmd_error(out, out_size, 1);
    }
    else
    {
        rt_snprintf(out, out_size,
                    "\r\n+MCUAPPLY:{\"state\":\"APPLIED\",\"raw_pack\":true}\r\nOK\r\n");
    }
    return RT_TRUE;
}

static rt_bool_t handle_text_setting(const char *cmd, char *out, rt_size_t out_size)
{
    const char *value;
    param_config_t cfg;
    rt_err_t result;

    if (cmd_is_query(cmd, "AT+MCUAPN"))
    {
        param_get_snapshot(&cfg);
        rt_snprintf(out, out_size, "\r\n+MCUAPN:{\"apn\":\"%s\"}\r\nOK\r\n", cfg.ntn_apn);
        return RT_TRUE;
    }
    value = cmd_set_value(cmd, "AT+MCUAPN");
    if (value != RT_NULL)
    {
        result = param_set_apn(value, PARAM_SAVE_BEST_EFFORT);
        if (result < 0) cmd_error(out, out_size, (result == -RT_EINVAL) ? 1 : 3);
        else rt_snprintf(out, out_size, "\r\n+MCUAPPLY:{\"state\":\"APPLIED\",\"apn\":true,\"persisted\":%s}\r\nOK\r\n", persisted_text(result == RT_EOK));
        return RT_TRUE;
    }

    if (cmd_is_query(cmd, "AT+MCUSN"))
    {
        rt_snprintf(out, out_size, "\r\n+MCUSN:{\"sn\":\"%s\"}\r\nOK\r\n", param_get_dev_sn());
        return RT_TRUE;
    }
    value = cmd_set_value(cmd, "AT+MCUSN");
    if (value != RT_NULL)
    {
        result = param_set_dev_sn(value, RT_TRUE);
        if (result==RT_EOK) bt_identity_sn_changed();
        if (result != RT_EOK) cmd_error(out, out_size, (result == -RT_EINVAL) ? 1 : 3);
        else rt_snprintf(out, out_size, "\r\n+MCUAPPLY:{\"state\":\"APPLIED\",\"sn\":true}\r\nOK\r\n");
        return RT_TRUE;
    }
    return RT_FALSE;
}

static rt_bool_t handle_dns(const char *cmd, char *out, rt_size_t out_size)
{
    const char *value = cmd_set_value(cmd, "AT+MCUDNS");
    param_config_t cfg;
    rt_uint32_t mode;
    char copy[48];
    char *primary;
    char *secondary;
    char *comma;

    if (cmd_is_query(cmd, "AT+MCUDNS"))
    {
        param_get_snapshot(&cfg);
        rt_snprintf(out, out_size,
                    "\r\n+MCUDNS:{\"mode\":%u,\"primary\":\"%s\"," 
                    "\"secondary\":\"%s\"}\r\nOK\r\n",
                    cfg.dns_mode, cfg.dns_primary, cfg.dns_secondary);
        return RT_TRUE;
    }
    if (value == RT_NULL)
    {
        return RT_FALSE;
    }
    if (rt_strlen(value) >= sizeof(copy))
    {
        cmd_error(out, out_size, 1);
        return RT_TRUE;
    }
    rt_strncpy(copy, value, sizeof(copy) - 1U);
    copy[sizeof(copy) - 1U] = '\0';
    comma = strchr(copy, ',');
    if (comma != RT_NULL)
    {
        *comma++ = '\0';
    }
    if (!parse_u32(copy, &mode) || mode > 2U)
    {
        cmd_error(out, out_size, 1);
        return RT_TRUE;
    }
    primary = (comma != RT_NULL) ? comma : (char *)"";
    comma = strchr(primary, ',');
    if (comma != RT_NULL)
    {
        *comma++ = '\0';
        secondary = comma;
    }
    else
    {
        secondary = (char *)"";
    }
    rt_err_t result = param_set_dns((rt_uint8_t)mode, primary, secondary, PARAM_SAVE_BEST_EFFORT);
    if (result < 0)
    {
        cmd_error(out, out_size, 1);
    }
    else
    {
        rt_snprintf(out, out_size,
                    "\r\n+MCUAPPLY:{\"state\":\"APPLIED\",\"dns\":true,\"persisted\":%s}\r\nOK\r\n",
                    persisted_text(result == RT_EOK));
    }
    return RT_TRUE;
}

static rt_bool_t handle_rx_mode(const char *cmd, char *out, rt_size_t out_size)
{
    const char *value = cmd_set_value(cmd, "AT+MCURXMODE");
    param_config_t cfg;
    rt_uint32_t mode;

    if (cmd_is_query(cmd, "AT+MCURXMODE"))
    {
        ntn_service_status_t status;
        param_get_snapshot(&cfg);
        ntn_service_get_status(&status);
        rt_snprintf(out, out_size,
                    "\r\n+MCURXMODE:{\"saved\":%u,\"effective\":%d,"
                    "\"name\":\"%s\",\"push_verified\":false}\r\nOK\r\n",
                    cfg.rx_mode, status.send_ready ? (int)cfg.rx_mode : -1,
                    cfg.rx_mode == PARAM_RX_QUERY ? "QUERY" : "URC");
        return RT_TRUE;
    }
    if (value == RT_NULL)
    {
        return RT_FALSE;
    }
    if (!parse_u32(value, &mode) || mode > PARAM_RX_URC_PUSH)
    {
        cmd_error(out, out_size, 1);
    }
    else if (mode == PARAM_RX_URC_PUSH)
    {
        /* Exact push URC syntax has not yet been verified on the target MS150. */
        cmd_error(out, out_size, 2);
    }
    else
    {
        rt_err_t result = param_set_rx_mode((rt_uint8_t)mode, PARAM_SAVE_BEST_EFFORT);
        if (result < 0)
        {
            cmd_error(out, out_size, 3);
            return RT_TRUE;
        }
        rt_snprintf(out, out_size,
                    "\r\n+MCUAPPLY:{\"state\":\"APPLIED\",\"rx_mode\":%u,\"persisted\":%s}\r\nOK\r\n",
                    mode, persisted_text(result == RT_EOK));
    }
    return RT_TRUE;
}

static rt_bool_t handle_downlink(const char *cmd, char *out, rt_size_t out_size)
{
    ntn_downlink_t downlink;
    static const char hex[] = "0123456789ABCDEF";
    rt_size_t pos;
    rt_size_t i;

    if (!cmd_is_query(cmd, "AT+MCUDOWN"))
    {
        return RT_FALSE;
    }
    if (!ntn_service_get_last_downlink(&downlink))
    {
        rt_snprintf(out, out_size,
                    "\r\n+MCUDOWN:{\"valid\":false}\r\nOK\r\n");
        return RT_TRUE;
    }
    pos = (rt_size_t)rt_snprintf(out, out_size,
                                 "\r\n+MCUDOWN:{\"valid\":true,\"seq\":%u,"
                                 "\"socket_id\":%u,\"data_len\":%u,\"data_hex\":\"",
                                 downlink.sequence, downlink.socket_id,
                                 downlink.data_len);
    for (i = 0U; i < downlink.data_len && pos + 2U < out_size; i++)
    {
        out[pos++] = hex[downlink.data[i] >> 4];
        out[pos++] = hex[downlink.data[i] & 0x0FU];
    }
    if (pos + 12U < out_size)
    {
        rt_strncpy(&out[pos], "\"}\r\nOK\r\n", out_size - pos - 1U);
        out[out_size - 1U] = '\0';
    }
    else
    {
        cmd_error(out, out_size, 21);
    }
    return RT_TRUE;
}

static rt_bool_t handle_gnss_time(const char *cmd, char *out, rt_size_t out_size,
                                  mcu_cmd_channel_t channel)
{
    gnss_data_t data;
    gnss_stats_t stats;
    gnss_probe_result_t probe;
    const char *sub_arg;
    rt_bool_t fixed;
    rt_uint32_t age_ms;

    sub_arg = cmd_set_value(cmd, "AT+MCUGNSS");
    if (sub_arg != RT_NULL)
    {
        rt_err_t pres;
        if (rt_strcmp(sub_arg, "PROBE") != 0)
        {
            cmd_error(out, out_size, 1);
            return RT_TRUE;
        }
        if (channel != MCU_CMD_CHANNEL_RS232)
        {
            cmd_error(out, out_size, 5);
            return RT_TRUE;
        }
        pres = gnss_probe_uart(&probe, 1500U);
        if (pres == -RT_EBUSY)
        {
            cmd_error(out, out_size, 6);
            return RT_TRUE;
        }
        rt_snprintf(out, out_size,
                    "\r\n+MCUGNSSPROBE:{\"ok\":%s,\"stage\":\"%s\","
                    "\"rtt_ms\":%u,\"reply\":\"%s\"}\r\nOK\r\n",
                    probe.ok ? "true" : "false",
                    probe.stage != RT_NULL ? probe.stage : "UNKNOWN",
                    (unsigned int)probe.rtt_ms,
                    probe.reply);
        return RT_TRUE;
    }

    if (!(cmd_is_query(cmd, "AT+MCUGNSS") ||
          cmd_is_query(cmd, "AT+MCULOCATION") ||
          cmd_is_query(cmd, "AT+MCUTIME")))
    {
        return RT_FALSE;
    }
    fixed = gnss_get_data(&data);
    age_ms = data.last_update_tick == 0U ? 0xFFFFFFFFUL :
        (rt_uint32_t)(((rt_uint64_t)(rt_tick_get() - data.last_update_tick) * 1000U) /
                      RT_TICK_PER_SECOND);
    if (cmd_is_query(cmd, "AT+MCUTIME"))
    {
        if (data.time_valid)
        {
            rt_uint32_t time_age_ms = (rt_uint32_t)
                (((rt_uint64_t)(rt_tick_get() - data.time_update_tick) * 1000U) /
                 RT_TICK_PER_SECOND);
            rt_snprintf(out, out_size,
                        "\r\n+MCUTIME:1,%04u-%02u-%02uT%02u:%02u:%02uZ,GNSS,%u\r\nOK\r\n",
                        data.year, data.month, data.day,
                        data.hour, data.minute, data.second, time_age_ms);
        }
        else
        {
            rt_snprintf(out, out_size, "\r\n+MCUTIME:0,,GNSS,4294967295\r\nOK\r\n");
        }
        return RT_TRUE;
    }
    gnss_get_stats(&stats);
    rt_snprintf(out, out_size,
                "\r\n+MCUGNSS:{\"configured\":%s,"
                "\"constellations\":\"GPS+BDS+GAL+SBAS+QZSS\","
                "\"valid\":%s,\"age_ms\":%u,"
                "\"lat_e7\":%d,\"lon_e7\":%d,\"alt_mm\":%d,"
                "\"alt_valid\":%s,\"speed_cm_s\":%u,\"sats\":%u,"
                "\"fix_quality\":%u,\"rx_bytes\":%u,\"sentences\":%u,"
                "\"nmea_ok\":%u,\"rmc_ok\":%u,\"gga_ok\":%u,"
                "\"crc_err\":%u,\"fmt_err\":%u}\r\nOK\r\n",
                gnss_is_configured() ? "true" : "false",
                (fixed && age_ms <= 5000U) ? "true" : "false", age_ms,
                data.latitude_e7, data.longitude_e7, data.altitude_mm,
                data.altitude_valid ? "true" : "false", data.speed_cm_s,
                data.sats_used, data.fix_quality,
                (unsigned int)stats.bytes, (unsigned int)stats.sentences,
                (unsigned int)stats.nmea_ok, (unsigned int)stats.rmc_ok,
                (unsigned int)stats.gga_ok, (unsigned int)stats.checksum_error,
                (unsigned int)stats.format_error);
    return RT_TRUE;
}

static rt_bool_t handle_fixed_mode_settings(const char *cmd, char *out, rt_size_t out_size)
{
    const char *value;
    rt_uint32_t setting;
    param_config_t cfg;

    if (cmd_is_query(cmd, "AT+MCUDATAMODE"))
    {
        rt_snprintf(out, out_size,
                    "\r\n+MCUDATAMODE:{\"saved\":1,\"effective\":1,\"name\":\"HEX\"}\r\nOK\r\n");
        return RT_TRUE;
    }
    value = cmd_set_value(cmd, "AT+MCUDATAMODE");
    if (value != RT_NULL)
    {
        if (!parse_u32(value, &setting) || setting != 1U) cmd_error(out, out_size, 1);
        else rt_snprintf(out, out_size,
                         "\r\n+MCUAPPLY:{\"state\":\"APPLIED\",\"data_mode\":1}\r\nOK\r\n");
        return RT_TRUE;
    }
    if (cmd_is_query(cmd, "AT+MCUNTNLOC"))
    {
        param_get_snapshot(&cfg);
        rt_snprintf(out, out_size,
                    "\r\n+MCUNTNLOC:{\"enabled\":%u}\r\nOK\r\n",
                    cfg.ntn_location_enabled);
        return RT_TRUE;
    }
    value = cmd_set_value(cmd, "AT+MCUNTNLOC");
    if (value == RT_NULL) return RT_FALSE;
    if (!parse_u32(value, &setting) || setting > 1U ||
        param_set_ntn_location_enabled(setting ? RT_TRUE : RT_FALSE, RT_TRUE) != RT_EOK)
    {
        cmd_error(out, out_size, 1);
    }
    else
    {
        rt_snprintf(out, out_size,
                    "\r\n+MCUAPPLY:{\"state\":\"APPLIED\",\"ntn_location\":%u}\r\nOK\r\n",
                    setting);
    }
    return RT_TRUE;
}

static rt_bool_t handle_report_settings(const char *cmd, char *out, rt_size_t out_size)
{
    const char *value;
    param_config_t cfg;
    rt_uint32_t enabled;
    rt_uint32_t period;
    char copy[32];
    char *comma;
    rt_err_t result;

    if (cmd_is_query(cmd, "AT+MCUASSET") || cmd_is_query(cmd, "AT+MCULOCREPORT"))
    {
        rt_bool_t asset = cmd_is_query(cmd, "AT+MCUASSET");
        param_get_snapshot(&cfg);
        rt_snprintf(out, out_size,
                    "\r\n+%s:{\"enabled\":%u,\"period_s\":%u}\r\nOK\r\n",
                    asset ? "MCUASSET" : "MCULOCREPORT",
                    asset ? cfg.asset_report_enabled : cfg.location_report_enabled,
                    asset ? cfg.report_interval_s : cfg.location_interval_s);
        return RT_TRUE;
    }
    value = cmd_set_value(cmd, "AT+MCUASSET");
    if (value == RT_NULL) value = cmd_set_value(cmd, "AT+MCULOCREPORT");
    if (value != RT_NULL)
    {
        rt_bool_t asset = (rt_strncmp(cmd, "AT+MCUASSET=", 12U) == 0) ? RT_TRUE : RT_FALSE;
        if (rt_strlen(value) >= sizeof(copy))
        {
            cmd_error(out, out_size, 1);
            return RT_TRUE;
        }
        rt_strncpy(copy, value, sizeof(copy) - 1U);
        copy[sizeof(copy) - 1U] = '\0';
        comma = strchr(copy, ',');
        if (comma == RT_NULL)
        {
            cmd_error(out, out_size, 1);
            return RT_TRUE;
        }
        *comma++ = '\0';
        if (!parse_u32(copy, &enabled) || enabled > 1U ||
            !parse_u32(comma, &period))
        {
            cmd_error(out, out_size, 1);
            return RT_TRUE;
        }
        result = asset ? param_set_asset_report(enabled ? RT_TRUE : RT_FALSE, period, RT_TRUE) :
                         param_set_location_report(enabled ? RT_TRUE : RT_FALSE, period, RT_TRUE);
        if (result != RT_EOK) cmd_error(out, out_size, result == -RT_EINVAL ? 1 : 3);
        else rt_snprintf(out, out_size,
                         "\r\n+MCUAPPLY:{\"state\":\"APPLIED\",\"report\":\"%s\"}\r\nOK\r\n",
                         asset ? "ASSET" : "LOCATION");
        return RT_TRUE;
    }
    if (cmd_is_query(cmd, "AT+MCUASSETLOC"))
    {
        param_get_snapshot(&cfg);
        rt_snprintf(out, out_size,
                    "\r\n+MCUASSETLOC:{\"enabled\":%u}\r\nOK\r\n",
                    cfg.asset_location_enabled);
        return RT_TRUE;
    }
    value = cmd_set_value(cmd, "AT+MCUASSETLOC");
    if (value != RT_NULL)
    {
        if (!parse_u32(value, &enabled) || enabled > 1U ||
            param_set_asset_location(enabled ? RT_TRUE : RT_FALSE, RT_TRUE) != RT_EOK)
            cmd_error(out, out_size, 1);
        else rt_snprintf(out, out_size,
                         "\r\n+MCUAPPLY:{\"state\":\"APPLIED\",\"asset_location\":%u}\r\nOK\r\n",
                         enabled);
        return RT_TRUE;
    }
    value = cmd_set_value(cmd, "AT+MCUREPORTNOW");
    if (value != RT_NULL)
    {
        if (!parse_u32(value, &enabled) || enabled > 1U)
        {
            cmd_error(out, out_size, 1);
            return RT_TRUE;
        }
        result = loc2_report_now(enabled == 0U ? LOC2_TYPE_ASSET : LOC2_TYPE_LOCATION);
        if (result == RT_EOK)
            rt_snprintf(out, out_size,
                        "\r\n+MCUREPORTNOW:{\"state\":\"ENQUEUED\",\"type\":%u}\r\nOK\r\n",
                        enabled);
        else if (result == -RT_EEMPTY) cmd_error(out, out_size, 9);
        else if (result == -RT_ENOSYS) cmd_error(out, out_size, 11);
        else if (result == -RT_EFULL) cmd_error(out, out_size, 7);
        else if (result == -RT_EIO) cmd_error(out, out_size, 8);
        else cmd_error(out, out_size, 5);
        return RT_TRUE;
    }
    return RT_FALSE;
}

static rt_bool_t handle_status(const char *cmd, char *out, rt_size_t out_size)
{
    raw_uplink_stats_t raw;
    ntn_service_status_t ntn;
    sf_stats_t flash;
    param_config_t cfg;
    gnss_data_t gnss;
    rt_bool_t gnss_fixed;
    rt_uint32_t gnss_age_ms;

    rt_bool_t selftest = cmd_is_query(cmd, "AT+MCUSELFTEST");
    rt_bool_t bt_leo = cmd_is_query(cmd, "AT+MCUBTLEO");
    if (!(selftest || bt_leo || cmd_is_query(cmd, "AT+MCUSTAT") || cmd_is_query(cmd, "AT+MCUQUEUE")))
    {
        return RT_FALSE;
    }
    ntn_service_get_status(&ntn);
    store_forward_get_stats(&flash);
    param_get_snapshot(&cfg);
    if (bt_leo)
    {
        rt_snprintf(out, out_size,
                    "\r\n+MCUBTLEO:{\"leo_state\":%u,\"leo_error\":%d,"
                    "\"boot_gen\":%u,\"mode\":%u,\"registered\":%u}\r\nOK\r\n",
                    (unsigned int)ntn.leo_state, (int)ntn.leo_error,
                    (unsigned int)ntn.boot_gen, (unsigned int)cfg.work_mode,
                    (unsigned int)ntn.reg_status);
        return RT_TRUE;
    }
    gnss_fixed = gnss_get_data(&gnss);
    gnss_age_ms = gnss.last_update_tick == 0U ? 0xFFFFFFFFUL :
        (rt_uint32_t)(((rt_uint64_t)(rt_tick_get() - gnss.last_update_tick) * 1000U) /
                      RT_TICK_PER_SECOND);
    if (selftest)
    {
        rt_snprintf(out, out_size,
                    "\r\n+MCUSELFTEST:{\"sn\":\"%s\",\"nor_ready\":%s,"
                    "\"queue_ready\":%s,\"config_saved\":%s,"
                    "\"gnss_valid\":%s,\"registered\":%u,\"ntn_error\":%d}\r\nOK\r\n",
                    cfg.dev_sn, app_flash_get_partition("kvdb") ? "true" : "false",
                    store_forward_is_ready() && !flash.storage_fault ? "true" : "false",
                    param_has_persisted_config() ? "true" : "false",
                    gnss_fixed && gnss_age_ms <= 5000U ? "true" : "false",
                    ntn.reg_status, ntn.last_error);
        return RT_TRUE;
    }
    raw_uplink_get_stats(&raw);
    rt_snprintf(out, out_size,
                "\r\n+MCUSTAT:{\"mode\":%u,\"ntn_state\":%u,\"registered\":%u,"
                "\"socket_open\":%s,\"host\":\"%s\",\"rx_mode\":%u,"
                "\"leo_state\":%u,\"leo_error\":%d,\"boot_gen\":%u,"
                "\"rx_push_verified\":false,\"delivery_policy\":\"MODEM_ACCEPTED\","
                "\"last_error\":%d,\"ram_blocks\":%u,"
                "\"ram_bytes\":%u,\"building_bytes\":%u,\"input_bytes\":%u,"
                "\"accepted_bytes\":%u,\"rejected_bytes\":%u,"
                "\"rejected_blocks\":%u,\"modem_accepted_blocks\":%u,"
                "\"unknown_attempts\":%u,\"uart_overrun\":0,"
                "\"flash_pending\":%u,\"flash_used\":%u,\"flash_usable\":%u,"
                "\"storage_fault\":%s,\"history_unavailable\":%s,"
                "\"held_endpoint\":%u,\"downlink_count\":%u,"
                "\"downlink_parse_errors\":%u,\"gnss_valid\":%s,"
                "\"time_valid\":%s,\"sleep_state\":\"IDLE_ONLY\"}\r\nOK\r\n",
                cfg.work_mode, ntn.state, ntn.reg_status,
                ntn.send_ready ? "true" : "false", cfg.host, cfg.rx_mode,
                (unsigned int)ntn.leo_state, (int)ntn.leo_error, (unsigned int)ntn.boot_gen,
                ntn.last_error,
                raw.queued_blocks, raw.queued_bytes, raw.building_bytes,
                raw.input_bytes, raw.modem_accepted_bytes, raw.rejected_bytes,
                raw.rejected_blocks, ntn.modem_accepted_count,
                ntn.unknown_result_count,
                flash.total_pending, flash.used_slots, flash.usable_slots,
                flash.storage_fault ? "true" : "false",
                flash.history_unavailable ? "true" : "false",
                raw.held_endpoint_blocks, ntn.downlink_count,
                ntn.downlink_parse_errors,
                (gnss_fixed && gnss_age_ms <= 5000U) ? "true" : "false",
                gnss.time_valid ? "true" : "false");
    return RT_TRUE;
}

static rt_bool_t handle_control_session(const char *cmd, char *out,
                                        rt_size_t out_size,
                                        mcu_cmd_action_t *action)
{
    const char *value;
    rt_uint32_t enabled;
    param_config_t cfg;

    if (cmd_is_query(cmd, "AT+MCUCFG"))
    {
        param_get_snapshot(&cfg);
        rt_snprintf(out, out_size,
                    "\r\n+MCUCFG:{\"pc_entry_enabled\":%u,\"active\":%s}\r\nOK\r\n",
                    cfg.pc_cfg_enabled,
                    app_telemetry_pc_config_active() ? "true" : "false");
        return RT_TRUE;
    }
    value = cmd_set_value(cmd, "AT+MCUCFG");
    if (value != RT_NULL)
    {
        if (!parse_u32(value, &enabled) || enabled > 1U)
        {
            cmd_error(out, out_size, 1);
        }
        else if (!mcu_local_cmd_baud_probe_is_idle())
        {
            cmd_error(out, out_size, 6);
        }
        else if (param_get_work_mode() != PARAM_MODE_RAW_UPLINK)
        {
            cmd_error(out, out_size, 5);
        }
        else
        {
            action->type = enabled ? MCU_CMD_ACTION_ENTER_PC_CONFIG :
                                     MCU_CMD_ACTION_EXIT_PC_CONFIG;
            rt_snprintf(out, out_size,
                        "\r\n+MCUAPPLY:{\"state\":\"APPLIED\",\"pc_config\":%s}\r\nOK\r\n",
                        enabled ? "true" : "false");
        }
        return RT_TRUE;
    }

    if (cmd_is_query(cmd, "AT+MCUPCCFG"))
    {
        param_get_snapshot(&cfg);
        rt_snprintf(out, out_size,
                    "\r\n+MCUPCCFG:{\"enabled\":%u}\r\nOK\r\n",
                    cfg.pc_cfg_enabled);
        return RT_TRUE;
    }
    value = cmd_set_value(cmd, "AT+MCUPCCFG");
    if (value == RT_NULL) return RT_FALSE;
    if (!parse_u32(value, &enabled) || enabled > 1U)
    {
        cmd_error(out, out_size, 1);
    }
    else if (param_set_pc_cfg_enabled(enabled ? RT_TRUE : RT_FALSE,
                                      RT_TRUE) != RT_EOK)
    {
        cmd_error(out, out_size, 3);
    }
    else
    {
        rt_snprintf(out, out_size,
                    "\r\n+MCUAPPLY:{\"state\":\"APPLIED\",\"pc_entry_enabled\":%s}\r\nOK\r\n",
                    enabled ? "true" : "false");
    }
    return RT_TRUE;
}

static rt_bool_t handle_ntn_lock(const char *cmd, char *out, rt_size_t out_size)
{
    const char *value = cmd_set_value(cmd, "AT+MCUNTNLOCK");
    rt_uint32_t enabled;
    rt_err_t result;

    if (cmd_is_query(cmd, "AT+MCUNTNLOCK"))
    {
        rt_snprintf(out, out_size,
                    "\r\n+MCUNTNLOCK:{\"locked\":%s,\"idle_timeout_ms\":60000}\r\nOK\r\n",
                    ntn_debug_lock_is_held() ? "true" : "false");
        return RT_TRUE;
    }
    if (value == RT_NULL) return RT_FALSE;
    if (!parse_u32(value, &enabled) || enabled > 1U)
    {
        cmd_error(out, out_size, 1);
        return RT_TRUE;
    }
    if (enabled)
    {
        result = ntn_debug_lock_acquire();
        if (result != RT_EOK)
        {
            cmd_error(out, out_size, 6);
            return RT_TRUE;
        }
    }
    else
    {
        ntn_debug_lock_release();
    }
    rt_snprintf(out, out_size,
                "\r\n+MCUAPPLY:{\"state\":\"APPLIED\",\"ntn_lock\":%s}\r\nOK\r\n",
                enabled ? "true" : "false");
    return RT_TRUE;
}

static rt_uint32_t confirm_new_nonce(rt_uint8_t action)
{
    ensure_boot_id_initialized();
    s_confirm_nonce = (s_confirm_nonce + 0x1021U) ^ rt_tick_get() ^ s_boot_id;
    if (s_confirm_nonce == 0U) s_confirm_nonce = 1U;
    s_confirm_action = action;
    s_confirm_expiry = rt_tick_get() + rt_tick_from_millisecond(10000U);
    return s_confirm_nonce;
}

static rt_bool_t handle_destructive(const char *cmd, char *out, rt_size_t out_size)
{
    const char *value;
    const char *comma;
    rt_uint32_t nonce;
    rt_uint8_t requested_action;
    rt_err_t result;

    if (rt_strcmp(cmd, "AT+MCUNVCLR") == 0 || rt_strcmp(cmd, "AT+NVCLR") == 0)
    {
        nonce = confirm_new_nonce(MCU_CONFIRM_NVCLR);
        rt_snprintf(out, out_size,
                    "\r\n+MCUCONFIRMREQ:{\"action\":\"NVCLR\",\"nonce\":%u,\"expires_ms\":10000}\r\n+MCUERROR:14\r\nERROR\r\n",
                    nonce);
        return RT_TRUE;
    }
    if (rt_strcmp(cmd, "AT+MCUQUEUECLR") == 0)
    {
        nonce = confirm_new_nonce(MCU_CONFIRM_QUEUECLR);
        rt_snprintf(out, out_size,
                    "\r\n+MCUCONFIRMREQ:{\"action\":\"QUEUECLR\",\"nonce\":%u,\"expires_ms\":10000}\r\n+MCUERROR:14\r\nERROR\r\n",
                    nonce);
        return RT_TRUE;
    }
    value = cmd_set_value(cmd, "AT+MCUCONFIRM");
    if (value == RT_NULL) return RT_FALSE;
    comma = strchr(value, ',');
    if (comma == RT_NULL)
    {
        cmd_error(out, out_size, 1);
        return RT_TRUE;
    }
    if ((rt_size_t)(comma - value) == 5U && rt_strncmp(value, "NVCLR", 5U) == 0)
        requested_action = MCU_CONFIRM_NVCLR;
    else if ((rt_size_t)(comma - value) == 8U &&
             rt_strncmp(value, "QUEUECLR", 8U) == 0)
        requested_action = MCU_CONFIRM_QUEUECLR;
    else
    {
        cmd_error(out, out_size, 1);
        return RT_TRUE;
    }
    if (!parse_u32(comma + 1, &nonce) || nonce != s_confirm_nonce ||
        requested_action != s_confirm_action ||
        (rt_int32_t)(rt_tick_get() - s_confirm_expiry) >= 0)
    {
        s_confirm_action = MCU_CONFIRM_NONE;
        cmd_error(out, out_size, 14);
        return RT_TRUE;
    }
    s_confirm_action = MCU_CONFIRM_NONE;
    result = (requested_action == MCU_CONFIRM_NVCLR) ?
             param_reset_operational() : raw_uplink_clear();
    if (result != RT_EOK)
    {
        cmd_error(out, out_size, (result == -RT_EIO) ? 8 : 3);
    }
    else
    {
        if (requested_action == MCU_CONFIRM_NVCLR)
        {
            app_telemetry_on_work_mode_updated(param_get_work_mode());
        }
        rt_snprintf(out, out_size,
                    "\r\n+MCUAPPLY:{\"state\":\"APPLIED\",\"action\":\"%s\"}\r\nOK\r\n",
                    requested_action == MCU_CONFIRM_NVCLR ? "NVCLR" : "QUEUECLR");
    }
    return RT_TRUE;
}

static rt_bool_t handle_power_stub(const char *cmd, char *out, rt_size_t out_size)
{
    const char *value = cmd_set_value(cmd, "AT+MCUPM");
    rt_uint32_t enabled;
    if (cmd_is_query(cmd, "AT+MCUPM"))
    {
        rt_snprintf(out, out_size,
                    "\r\n+MCUPM:{\"enabled\":false,\"sleep_state\":\"IDLE_ONLY\",\"deep_sleep_supported\":false}\r\nOK\r\n");
        return RT_TRUE;
    }
    if (value != RT_NULL)
    {
        if (!parse_u32(value, &enabled) || enabled > 1U) cmd_error(out, out_size, 1);
        else if (enabled) cmd_error(out, out_size, 2);
        else rt_snprintf(out, out_size,
                         "\r\n+MCUAPPLY:{\"state\":\"APPLIED\",\"pm\":false}\r\nOK\r\n");
        return RT_TRUE;
    }
    if (rt_strcmp(cmd, "AT+MCUNTNWAKE") == 0)
    {
        cmd_error(out, out_size, 2);
        return RT_TRUE;
    }
    return RT_FALSE;
}

static rt_bool_t handle_flash_info(const char *cmd, char *out, rt_size_t out_size)
{
    app_flash_info_t info;
    rt_bool_t has_jedec;

    if (cmd_is_query(cmd, "AT+MCUFLASH"))
    {
        app_flash_get_info(&info);
        has_jedec = (info.sfud_ready || info.chip_name[0] != '\0') ? RT_TRUE : RT_FALSE;
        if (has_jedec)
        {
            rt_snprintf(out, out_size,
                        "\r\n+MCUFLASH:{\"sfud_ready\":%s,\"fal_ready\":%s,"
                        "\"dev\":\"norflash0\",\"chip\":\"%s\","
                        "\"jedec\":\"%02X%02X%02X\",\"mf_id\":\"0x%02X\","
                        "\"type_id\":\"0x%02X\",\"cap_id\":\"0x%02X\","
                        "\"size_known\":%s,\"size_bytes\":%u,\"size_kb\":%u,"
                        "\"size_mb\":%u,\"sector_bytes\":%u}\r\nOK\r\n",
                        info.sfud_ready ? "true" : "false",
                        info.fal_ready ? "true" : "false",
                        info.chip_name,
                        info.mf_id, info.type_id, info.cap_id,
                        info.mf_id, info.type_id, info.cap_id,
                        info.size_known ? "true" : "false",
                        (unsigned int)info.size_bytes,
                        (unsigned int)(info.size_bytes / 1024U),
                        (unsigned int)(info.size_bytes / (1024U * 1024U)),
                        (unsigned int)info.sector_bytes);
        }
        else
        {
            rt_snprintf(out, out_size,
                        "\r\n+MCUFLASH:{\"sfud_ready\":false,\"fal_ready\":%s,"
                        "\"dev\":\"norflash0\",\"chip\":\"\","
                        "\"jedec\":\"\",\"mf_id\":\"0x00\","
                        "\"type_id\":\"0x00\",\"cap_id\":\"0x00\","
                        "\"size_known\":false,\"size_bytes\":0,\"size_kb\":0,"
                        "\"size_mb\":0,\"sector_bytes\":0}\r\nOK\r\n",
                        info.fal_ready ? "true" : "false");
        }
        return RT_TRUE;
    }
    if (cmd_set_value(cmd, "AT+MCUFLASH") != RT_NULL)
    {
        cmd_error(out, out_size, 2);
        return RT_TRUE;
    }
    return RT_FALSE;
}

static rt_bool_t handle_flash_test(const char *cmd, char *out, rt_size_t out_size,
                                   mcu_cmd_channel_t channel)
{
    app_flash_rw_test_t test;
    const char *value;

    if (cmd_is_query(cmd, "AT+MCUFLASHTEST"))
    {
        rt_bool_t ran = RT_FALSE;
        app_flash_get_last_test(&test, &ran);
        if (!ran)
        {
            rt_snprintf(out, out_size,
                        "\r\n+MCUFLASHTEST:{\"ran\":false,\"ok\":false,\"part\":\"ntn_spare\","
                        "\"stage\":\"IDLE\"}\r\nOK\r\n");
            return RT_TRUE;
        }
        rt_snprintf(out, out_size,
                    "\r\n+MCUFLASHTEST:{\"ran\":true,\"ok\":%s,\"part\":\"ntn_spare\","
                    "\"offset\":%u,\"phys_addr\":\"0x%06X\","
                    "\"verify_bytes\":%u,\"blank_bytes\":%u,"
                    "\"neighbor64_ok\":%s,\"stage\":\"%s\",\"err\":%d,"
                    "\"elapsed_ms\":%u}\r\nOK\r\n",
                    test.ok ? "true" : "false",
                    (unsigned int)test.part_offset,
                    (unsigned int)test.phys_addr,
                    (unsigned int)test.verify_bytes,
                    (unsigned int)test.blank_bytes,
                    test.neighbor64_ok ? "true" : "false",
                    test.stage != RT_NULL ? test.stage : "UNKNOWN",
                    (int)test.err_code,
                    (unsigned int)test.elapsed_ms);
        return RT_TRUE;
    }

    value = cmd_set_value(cmd, "AT+MCUFLASHTEST");
    if (value != RT_NULL)
    {
        if (rt_strcmp(value, "RUN") != 0)
        {
            cmd_error(out, out_size, 1);
            return RT_TRUE;
        }
        if (channel != MCU_CMD_CHANNEL_RS232 ||
            param_get_work_mode() != PARAM_MODE_AT_PASSTHROUGH ||
            s_factory_round[0] == '\0')
        {
            cmd_error(out, out_size, 5);
            return RT_TRUE;
        }
        if (!app_flash_op_try_acquire())
        {
            cmd_error(out, out_size, 6);
            return RT_TRUE;
        }
        if (ntn_upgrade_running() || ntn_upgrade_pc_active() ||
            ntn_upgrade_bt_active() || ntn_upgrade_recovery_pending())
        {
            app_flash_op_release();
            cmd_error(out, out_size, 6);
            return RT_TRUE;
        }
        (void)app_flash_test_spare_top64(&test);
        app_flash_op_release();
        rt_snprintf(out, out_size,
                    "\r\n+MCUFLASHTEST:{\"ran\":true,\"ok\":%s,\"part\":\"ntn_spare\","
                    "\"offset\":%u,\"phys_addr\":\"0x%06X\","
                    "\"verify_bytes\":%u,\"blank_bytes\":%u,"
                    "\"neighbor64_ok\":%s,\"stage\":\"%s\",\"err\":%d,"
                    "\"elapsed_ms\":%u}\r\nOK\r\n",
                    test.ok ? "true" : "false",
                    (unsigned int)test.part_offset,
                    (unsigned int)test.phys_addr,
                    (unsigned int)test.verify_bytes,
                    (unsigned int)test.blank_bytes,
                    test.neighbor64_ok ? "true" : "false",
                    test.stage != RT_NULL ? test.stage : "UNKNOWN",
                    (int)test.err_code,
                    (unsigned int)test.elapsed_ms);
        return RT_TRUE;
    }
    return RT_FALSE;
}

static rt_bool_t handle_module_power(const char *cmd, char *out, rt_size_t out_size,
                                     mcu_cmd_channel_t channel)
{
    const char *value = cmd_set_value(cmd, "AT+MCUPWR");
    const char *comma;
    rt_size_t mod_len;
    rt_uint32_t state;
    rt_bool_t on;
    rt_err_t res = RT_EOK;
    char mod_name[8];

    if (cmd_is_query(cmd, "AT+MCUPWR"))
    {
        rt_snprintf(out, out_size,
                    "\r\n+MCUPWR:{\"bt\":%u,\"gps\":%u,\"ntn\":%u,"
                    "\"ntn_pa\":%u,\"ntn_status\":%u,\"persisted\":false}\r\nOK\r\n",
                    hw_power_bt_get() ? 1U : 0U,
                    hw_power_rnss_get() ? 1U : 0U,
                    hw_power_ntn_get() ? 1U : 0U,
                    rt_pin_read(PA_PWREN_PIN) ? 1U : 0U,
                    hw_ntn_status_get() ? 1U : 0U);
        return RT_TRUE;
    }
    if (value == RT_NULL)
    {
        return RT_FALSE;
    }
    if (channel == MCU_CMD_CHANNEL_BLE)
    {
        cmd_error(out, out_size, 5);
        return RT_TRUE;
    }
    comma = rt_strstr(value, ",");
    if (comma == RT_NULL || comma == value)
    {
        cmd_error(out, out_size, 1);
        return RT_TRUE;
    }
    mod_len = (rt_size_t)(comma - value);
    if (mod_len >= sizeof(mod_name))
    {
        cmd_error(out, out_size, 1);
        return RT_TRUE;
    }
    rt_memcpy(mod_name, value, mod_len);
    mod_name[mod_len] = '\0';
    {
        const char *state_str = comma + 1U;
        if (!((state_str[0] == '0' || state_str[0] == '1') && state_str[1] == '\0'))
        {
            cmd_error(out, out_size, 1);
            return RT_TRUE;
        }
        state = (rt_uint32_t)(state_str[0] - '0');
    }
    on = (state != 0U) ? RT_TRUE : RT_FALSE;

    if (rt_strcmp(mod_name, "BT") == 0)
    {
        hw_power_bt_set(on);
    }
    else if (rt_strcmp(mod_name, "GPS") == 0)
    {
        res = gnss_power_set(on);
    }
    else if (rt_strcmp(mod_name, "NTN") == 0)
    {
        res = ntn_power_set_checked(on);
    }
    else
    {
        cmd_error(out, out_size, 1);
        return RT_TRUE;
    }

    if (res == -RT_EBUSY)
    {
        cmd_error(out, out_size, 6);
        return RT_TRUE;
    }
    if (res != RT_EOK)
    {
        cmd_error(out, out_size, 3);
        return RT_TRUE;
    }

    rt_snprintf(out, out_size,
                "\r\n+MCUAPPLY:{\"state\":\"APPLIED\",\"module\":\"%s\","
                "\"power\":%u,\"bt\":%u,\"gps\":%u,\"ntn\":%u,"
                "\"persisted\":false}\r\nOK\r\n",
                mod_name, state,
                hw_power_bt_get() ? 1U : 0U,
                hw_power_rnss_get() ? 1U : 0U,
                hw_power_ntn_get() ? 1U : 0U);
    return RT_TRUE;
}

static rt_bool_t handle_reboot(const char *cmd, char *out, rt_size_t out_size,
                               mcu_cmd_action_t *action, mcu_cmd_channel_t channel)
{
#ifdef NTN_OTA_APP
    if (cmd_is_query(cmd, "AT+MCUOTASTAT"))
    {
        char build_id[33];
        ntn_ota_get_build_id(build_id);
        rt_snprintf(out, out_size, "\r\n+MCUOTASTAT:{\"build\":\"%s\",\"confirmed\":%s}\r\nOK\r\n",
                    build_id, ntn_ota_is_confirmed() ? "true" : "false");
        return RT_TRUE;
    }
    if (rt_strcmp(cmd, "AT+MCUOTA=BOOT") == 0)
    {
        if (channel != MCU_CMD_CHANNEL_RS232)
        {
            cmd_error(out, out_size, 5);
            return RT_TRUE;
        }
        if (app_flash_op_is_busy() || ntn_upgrade_running() ||
            ntn_upgrade_recovery_pending() || ntn_upgrade_pc_active() ||
            ntn_upgrade_bt_active() || bt_mcu_ota_target_is_active() ||
            !mcu_local_cmd_baud_probe_is_idle())
        {
            cmd_error(out, out_size, 6);
            return RT_TRUE;
        }
        if (!app_flash_get_partition("download") || !app_flash_get_partition("ota_scratch"))
        {
            cmd_error(out, out_size, 8);
            return RT_TRUE;
        }
        if (!ntn_ota_is_confirmed())
        {
            cmd_error(out, out_size, 2);
            return RT_TRUE;
        }
        action->type = MCU_CMD_ACTION_OTA_BOOT;
        rt_snprintf(out, out_size, "\r\n+MCUOTA:{\"state\":\"REBOOTING\"}\r\nOK\r\n");
        return RT_TRUE;
    }
#endif
    if (rt_strcmp(cmd, "AT+MCUREBOOT") != 0) return RT_FALSE;
    if (app_flash_op_is_busy() || ntn_upgrade_running() ||
        ntn_upgrade_bt_active() || bt_mcu_ota_target_is_active() ||
        !mcu_local_cmd_baud_probe_is_idle())
    {
        cmd_error(out, out_size, 6);
        return RT_TRUE;
    }
    action->type = MCU_CMD_ACTION_REBOOT;
    rt_snprintf(out, out_size,
                "\r\n+MCUREBOOT:{\"state\":\"REBOOTING\",\"delay_ms\":500}\r\nOK\r\n");
    return RT_TRUE;
}

void mcu_local_cmd_apply_reboot(const mcu_cmd_action_t *action)
{
    if (action != RT_NULL && (action->type == MCU_CMD_ACTION_REBOOT ||
                              action->type == MCU_CMD_ACTION_OTA_BOOT))
    {
        /* Let the response drain even at the minimum supported 9600 baud. */
        rt_thread_mdelay(500U);
#ifdef NTN_OTA_APP
        if (action->type == MCU_CMD_ACTION_OTA_BOOT)
            ntn_ota_request_boot();
#endif
        rt_hw_cpu_reset();
    }
}

static rt_bool_t probe_parse_token_u32(const char *start, const char *end,
                                       rt_uint32_t *out)
{
    char buf[16];
    rt_size_t len = (rt_size_t)(end - start);
    if (len == 0U || len >= sizeof(buf)) return RT_FALSE;
    rt_memcpy(buf, start, len);
    buf[len] = '\0';
    return parse_u32(buf, out);
}

static rt_bool_t probe_parse_token_sid(const char *start, const char *end, char out[12])
{
    char buf[12];
    rt_size_t len = (rt_size_t)(end - start);
    if (len != 8U) return RT_FALSE;
    rt_memcpy(buf, start, 8U);
    buf[8] = '\0';
    return probe_normalize_sid(buf, out);
}

static rt_bool_t handle_baud_probe(const char *cmd, char *out, rt_size_t out_size,
                                   mcu_cmd_action_t *action,
                                   mcu_cmd_channel_t channel)
{
    const char *value;
    char sid[12];
    rt_base_t level;

    if (cmd_is_query(cmd, "AT+MCUBAUDPROBE"))
    {
        mcu_probe_state_t st;
        rt_uint32_t orig_eff;
        rt_uint32_t orig_saved;
        rt_uint32_t cur_baud;
        rt_uint32_t target;
        rt_uint32_t exp_seq;
        rt_uint32_t ok_frames;
        rt_uint32_t reverts;
        rt_uint32_t base_rx_err;
        pc_rs232_rx_diag_t rx_diag;
        rt_bool_t diag_ok;
        char err_copy[32];

        level = rt_hw_interrupt_disable();
        st = s_probe_state;
        rt_strncpy(sid, s_probe_sid[0] ? s_probe_sid : "00000000", sizeof(sid) - 1U);
        sid[sizeof(sid) - 1U] = '\0';
        orig_eff = s_probe_orig_eff ? s_probe_orig_eff : pc_rs232_get_baudrate();
        orig_saved = s_probe_orig_saved ? s_probe_orig_saved : param_get_rs232_baud();
        target = s_probe_target;
        exp_seq = s_probe_expected_seq;
        ok_frames = s_probe_frames_ok;
        reverts = s_probe_reverts;
        base_rx_err = s_probe_base_rx_err;
        rt_strncpy(err_copy, s_probe_err, sizeof(err_copy) - 1U);
        err_copy[sizeof(err_copy) - 1U] = '\0';
        rt_hw_interrupt_enable(level);
        cur_baud = pc_rs232_get_baudrate();
        diag_ok = (pc_rs232_get_rx_diag(&rx_diag) && rx_diag.rx_ready) ? RT_TRUE : RT_FALSE;
        rt_snprintf(out, out_size,
                    "\r\n+MCUBAUDPROBE:{\"ver\":1,\"state\":\"%s\",\"sid\":\"%s\","
                    "\"orig_eff\":%u,\"orig_saved\":%u,\"cur\":%u,\"target\":%u,"
                    "\"expected_seq\":%u,\"ok_frames\":%u,\"reverts\":%u,"
                    "\"rx_fe\":%u,\"rx_pe\":%u,\"rx_ore\":%u,"
                    "\"dma_ovf\":%u,\"dma_err\":%u,\"rx_epoch\":%u,"
                    "\"rx_err\":%u,\"base_rx_err\":%u,\"rx_diag_ok\":%s,"
                    "\"err\":\"%s\"}\r\nOK\r\n",
                    probe_state_name(st), sid, orig_eff, orig_saved, cur_baud,
                    target, exp_seq, ok_frames, reverts,
                    rx_diag.fe, rx_diag.pe, rx_diag.ore,
                    rx_diag.dma_ovf, rx_diag.dma_err, rx_diag.epoch,
                    rx_diag.total, base_rx_err, diag_ok ? "true" : "false", err_copy);
        return RT_TRUE;
    }

    value = cmd_set_value(cmd, "AT+MCUBAUDPROBE");
    if (value == RT_NULL) return RT_FALSE;
    if (channel != MCU_CMD_CHANNEL_RS232)
    {
        /* Allow BLE emergency ABORT only when RS232 failed to reopen so host can still rescue. */
        if (channel == MCU_CMD_CHANNEL_BLE &&
            rt_strncmp(value, "ABORT", 5U) == 0 &&
            (value[5] == '\0' || value[5] == ','))
        {
            rt_bool_t allow_ble_rescue;
            level = rt_hw_interrupt_disable();
            allow_ble_rescue = (s_probe_state == PROBE_REVERT_FAILED) ? RT_TRUE : RT_FALSE;
            rt_hw_interrupt_enable(level);
            if (!allow_ble_rescue)
            {
                cmd_error(out, out_size, 5);
                return RT_TRUE;
            }
        }
        else
        {
            cmd_error(out, out_size, 5);
            return RT_TRUE;
        }
    }

    if (rt_strncmp(value, "ABORT", 5U) == 0 &&
        (value[5] == '\0' || value[5] == ','))
    {
        rt_uint32_t orig_eff;
        rt_uint32_t reverts;
        if (value[5] == ',' && !probe_normalize_sid(value + 6, sid))
        {
            cmd_error(out, out_size, 1);
            return RT_TRUE;
        }
        level = rt_hw_interrupt_disable();
        if (s_probe_state == PROBE_IDLE)
        {
            rt_uint32_t cur_baud = pc_rs232_get_baudrate();
            reverts = s_probe_reverts;
            s_probe_sid[0] = '\0';
            s_probe_orig_eff = 0U;
            rt_hw_interrupt_enable(level);
            rt_snprintf(out, out_size,
                        "\r\n+MCUBAUDPROBE:{\"ver\":1,\"state\":\"IDLE\","
                        "\"reason\":\"ALREADY_IDLE\",\"baud\":%u,\"reverts\":%u}\r\nOK\r\n",
                        cur_baud, reverts);
            return RT_TRUE;
        }
        if (s_probe_state == PROBE_REVERTING)
        {
            rt_hw_interrupt_enable(level);
            cmd_error(out, out_size, 6);
            return RT_TRUE;
        }
        if (value[5] == ',' && (s_probe_sid[0] == '\0' || rt_strcmp(s_probe_sid, sid) != 0))
        {
            rt_hw_interrupt_enable(level);
            cmd_error(out, out_size, 6);
            return RT_TRUE;
        }
        orig_eff = s_probe_orig_eff ? s_probe_orig_eff : pc_rs232_get_baudrate();
        s_probe_txn_seq++;
        if (s_probe_hw_busy)
        {
            s_probe_hw_cancel = RT_TRUE;
        }
        if (s_probe_hw_busy || s_probe_reopen_required || pc_rs232_get_baudrate() != orig_eff ||
            s_probe_state == PROBE_REVERT_FAILED)
        {
            if (s_probe_state == PROBE_REVERT_FAILED)
            {
                s_probe_reopen_required = RT_TRUE;
            }
            s_probe_state = PROBE_REVERTING;
            s_probe_revert_retry_cnt = 0U;
            if (channel == MCU_CMD_CHANNEL_RS232)
            {
                s_probe_revert_pending_seq = s_probe_txn_seq;
                s_probe_revert_pending_tick = rt_tick_get();
            }
            else
            {
                /* BLE response does not run apply_baud_probe; let poll() execute hardware restore. */
                s_probe_revert_pending_seq = 0U;
                s_probe_revert_pending_tick = 0U;
            }
            action->type = MCU_CMD_ACTION_BAUD_PROBE_RESTORE;
            action->value = orig_eff;
            action->txn_seq = s_probe_txn_seq;
            rt_strncpy(action->sid, s_probe_sid, sizeof(action->sid) - 1U);
            action->sid[sizeof(action->sid) - 1U] = '\0';
            rt_hw_interrupt_enable(level);
            rt_snprintf(out, out_size,
                        "\r\n+MCUBAUDPROBE:{\"ver\":1,\"state\":\"RESTORING\",\"sid\":\"%s\",\"baud\":%u}\r\nOK\r\n",
                        action->sid, orig_eff);
            return RT_TRUE;
        }
        s_probe_state = PROBE_IDLE;
        s_probe_sid[0] = '\0';
        s_probe_orig_eff = 0U;
        rt_strncpy(s_probe_err, "ABORTED", sizeof(s_probe_err) - 1U);
        rt_hw_interrupt_enable(level);
        rt_snprintf(out, out_size,
                    "\r\n+MCUBAUDPROBE:{\"ver\":1,\"state\":\"IDLE\",\"reason\":\"ABORTED\",\"baud\":%u}\r\nOK\r\n",
                    orig_eff);
        return RT_TRUE;
    }

    if (rt_strncmp(value, "RESTORE,", 8U) == 0)
    {
        rt_uint32_t orig_eff;
        rt_uint32_t reverts;
        if (!probe_normalize_sid(value + 8, sid))
        {
            cmd_error(out, out_size, 1);
            return RT_TRUE;
        }
        level = rt_hw_interrupt_disable();
        if (s_probe_state == PROBE_IDLE)
        {
            reverts = s_probe_reverts;
            rt_hw_interrupt_enable(level);
            rt_snprintf(out, out_size,
                        "\r\n+MCUBAUDPROBE:{\"ver\":1,\"state\":\"IDLE\","
                        "\"reason\":\"ALREADY_IDLE\",\"baud\":%u,\"reverts\":%u}\r\nOK\r\n",
                        pc_rs232_get_baudrate(), reverts);
            return RT_TRUE;
        }
        if (s_probe_state != PROBE_ACTIVE || rt_strcmp(s_probe_sid, sid) != 0)
        {
            rt_hw_interrupt_enable(level);
            cmd_error(out, out_size, 6);
            return RT_TRUE;
        }
        orig_eff = s_probe_orig_eff;
        s_probe_txn_seq++;
        if (orig_eff == pc_rs232_get_baudrate())
        {
            s_probe_state = PROBE_IDLE;
            s_probe_sid[0] = '\0';
            s_probe_orig_eff = 0U;
            rt_strncpy(s_probe_err, "NONE", sizeof(s_probe_err) - 1U);
            rt_hw_interrupt_enable(level);
            rt_snprintf(out, out_size,
                        "\r\n+MCUBAUDPROBE:{\"ver\":1,\"state\":\"IDLE\","
                        "\"sid\":\"%s\",\"baud\":%u,\"reason\":\"RESTORED\"}\r\nOK\r\n",
                        sid, orig_eff);
            return RT_TRUE;
        }
        s_probe_state = PROBE_REVERTING;
        s_probe_revert_pending_seq = s_probe_txn_seq;
        s_probe_revert_pending_tick = rt_tick_get();
        action->type = MCU_CMD_ACTION_BAUD_PROBE_RESTORE;
        action->value = orig_eff;
        action->txn_seq = s_probe_txn_seq;
        rt_strncpy(action->sid, sid, sizeof(action->sid) - 1U);
        action->sid[sizeof(action->sid) - 1U] = '\0';
        rt_hw_interrupt_enable(level);
        rt_snprintf(out, out_size,
                    "\r\n+MCUBAUDPROBE:{\"ver\":1,\"state\":\"RESTORING\","
                    "\"sid\":\"%s\",\"baud\":%u}\r\nOK\r\n",
                    sid, orig_eff);
        return RT_TRUE;
    }

    if (rt_strncmp(value, "START,", 6U) == 0 || rt_strncmp(value, "ENTER,", 6U) == 0)
    {
        rt_bool_t is_enter = (rt_strncmp(value, "ENTER,", 6U) == 0) ? RT_TRUE : RT_FALSE;
        const char *p = value + 6;
        const char *c1 = strchr(p, ',');
        const char *c2 = (c1 != RT_NULL) ? strchr(c1 + 1, ',') : RT_NULL;
        const char *c3 = (is_enter && c2 != RT_NULL) ? strchr(c2 + 1, ',') : RT_NULL;
        rt_uint32_t target_baud = pc_rs232_get_baudrate();
        rt_uint32_t idle_ms = 0U;
        rt_uint32_t total_ms = 0U;
        rt_uint32_t orig_eff;
        rt_uint32_t orig_saved;

        if (c1 == RT_NULL || c2 == RT_NULL || (is_enter && c3 == RT_NULL) ||
            !probe_parse_token_sid(p, c1, sid))
        {
            cmd_error(out, out_size, 1);
            return RT_TRUE;
        }
        if (is_enter)
        {
            if (!probe_parse_token_u32(c1 + 1, c2, &target_baud) ||
                !param_baud_is_valid(target_baud) ||
                !probe_parse_token_u32(c2 + 1, c3, &idle_ms) ||
                !parse_u32(c3 + 1, &total_ms))
            {
                cmd_error(out, out_size, 1);
                return RT_TRUE;
            }
        }
        else
        {
            if (!probe_parse_token_u32(c1 + 1, c2, &idle_ms) ||
                !parse_u32(c2 + 1, &total_ms))
            {
                cmd_error(out, out_size, 1);
                return RT_TRUE;
            }
        }
        if (idle_ms < 200U || idle_ms > 10000U || total_ms < idle_ms || total_ms > 300000U)
        {
            cmd_error(out, out_size, 1);
            return RT_TRUE;
        }
        if (ntn_upgrade_pc_active() || app_flash_op_is_busy())
        {
            cmd_error(out, out_size, 6);
            return RT_TRUE;
        }

        orig_eff = pc_rs232_get_baudrate();
        orig_saved = param_get_rs232_baud();
        level = rt_hw_interrupt_disable();
        if (s_baud_change_pending || s_probe_state != PROBE_IDLE)
        {
            rt_hw_interrupt_enable(level);
            cmd_error(out, out_size, 6);
            return RT_TRUE;
        }
        {
            rt_tick_t now = rt_tick_get();
            pc_rs232_rx_diag_t base_diag;
            if (!pc_rs232_get_rx_diag(&base_diag) || !base_diag.rx_ready)
            {
                rt_hw_interrupt_enable(level);
                cmd_error(out, out_size, 3);
                return RT_TRUE;
            }
            s_probe_txn_seq++;
            rt_strncpy(s_probe_sid, sid, sizeof(s_probe_sid) - 1U);
            s_probe_sid[sizeof(s_probe_sid) - 1U] = '\0';
            s_probe_orig_eff = orig_eff;
            s_probe_orig_saved = orig_saved;
            s_probe_target = is_enter ? target_baud : orig_eff;
            s_probe_idle_ms = idle_ms;
            s_probe_total_deadline = now + rt_tick_from_millisecond(total_ms);
            s_probe_idle_deadline = probe_cap_idle_deadline(now, idle_ms, s_probe_total_deadline);
            s_probe_expected_seq = 1U;
            s_probe_frames_ok = 0U;
            s_probe_base_rx_err = base_diag.total;
            rt_strncpy(s_probe_err, "NONE", sizeof(s_probe_err) - 1U);

            if (!is_enter || target_baud == orig_eff)
            {
                s_probe_state = PROBE_ACTIVE;
                rt_hw_interrupt_enable(level);
                rt_snprintf(out, out_size,
                            "\r\n+MCUBAUDPROBE:{\"ver\":1,\"state\":\"ACTIVE\",\"sid\":\"%s\","
                            "\"orig_eff\":%u,\"orig_saved\":%u,\"target\":%u,"
                            "\"idle_ms\":%u,\"total_ms\":%u}\r\nOK\r\n",
                            sid, orig_eff, orig_saved, target_baud, idle_ms, total_ms);
                return RT_TRUE;
            }

            s_probe_state = PROBE_SWITCHING;
            action->type = MCU_CMD_ACTION_BAUD_PROBE_ENTER;
            action->value = target_baud;
            action->txn_seq = s_probe_txn_seq;
            rt_strncpy(action->sid, sid, sizeof(action->sid) - 1U);
            action->sid[sizeof(action->sid) - 1U] = '\0';
        }
        rt_hw_interrupt_enable(level);
        rt_snprintf(out, out_size,
                    "\r\n+MCUBAUDPROBE:{\"ver\":1,\"state\":\"SWITCHING\",\"sid\":\"%s\","
                    "\"orig_eff\":%u,\"orig_saved\":%u,\"target\":%u,"
                    "\"idle_ms\":%u,\"total_ms\":%u}\r\nOK\r\n",
                    sid, orig_eff, orig_saved, target_baud, idle_ms, total_ms);
        return RT_TRUE;
    }

    cmd_error(out, out_size, 1);
    return RT_TRUE;
}

static rt_bool_t handle_link_chk(const char *cmd, char *out, rt_size_t out_size,
                                 mcu_cmd_channel_t channel)
{
    static const char hex[] = "0123456789ABCDEF";
    const char *value = cmd_set_value(cmd, "AT+MCULINKCHK");
    const char *c1;
    const char *c2;
    const char *c3;
    const char *payload_hex;
    char sid[12];
    char crc_str[10];
    rt_uint32_t seq = 0U;
    rt_uint32_t expected_crc = 0U;
    rt_uint32_t rx_crc;
    rt_size_t hex_len;
    rt_size_t dec_len;
    rt_size_t i;
    rt_uint8_t decoded[128];
    rt_base_t level;
    rt_tick_t now;
    rt_bool_t state_ok;
    rt_uint32_t cur_exp_seq;

    if (value == RT_NULL) return RT_FALSE;
    if (channel != MCU_CMD_CHANNEL_RS232)
    {
        cmd_error(out, out_size, 5);
        return RT_TRUE;
    }
    c1 = strchr(value, ',');
    c2 = (c1 != RT_NULL) ? strchr(c1 + 1, ',') : RT_NULL;
    c3 = (c2 != RT_NULL) ? strchr(c2 + 1, ',') : RT_NULL;
    if (c1 == RT_NULL || c2 == RT_NULL || c3 == RT_NULL ||
        !probe_parse_token_sid(value, c1, sid) ||
        !probe_parse_token_u32(c1 + 1, c2, &seq) || seq == 0U ||
        (rt_size_t)(c3 - (c2 + 1)) != 8U)
    {
        cmd_error(out, out_size, 1);
        return RT_TRUE;
    }
    rt_memcpy(crc_str, c2 + 1, 8U);
    crc_str[8] = '\0';
    if (!probe_parse_hex_u32(crc_str, 8U, &expected_crc))
    {
        cmd_error(out, out_size, 1);
        return RT_TRUE;
    }
    payload_hex = c3 + 1;
    hex_len = rt_strlen(payload_hex);
    if (hex_len < 2U || (hex_len % 2U) != 0U || hex_len > sizeof(decoded) * 2U)
    {
        cmd_error(out, out_size, 1);
        return RT_TRUE;
    }
    dec_len = hex_len / 2U;
    for (i = 0U; i < dec_len; i++)
    {
        int hi = probe_hex_nibble(payload_hex[i * 2U]);
        int lo = probe_hex_nibble(payload_hex[i * 2U + 1U]);
        if (hi < 0 || lo < 0)
        {
            cmd_error(out, out_size, 1);
            return RT_TRUE;
        }
        decoded[i] = (rt_uint8_t)((hi << 4) | lo);
    }

    now = rt_tick_get();
    level = rt_hw_interrupt_disable();
    state_ok = (s_probe_state == PROBE_ACTIVE && rt_strcmp(s_probe_sid, sid) == 0 &&
                !probe_expired_locked(now)) ? RT_TRUE : RT_FALSE;
    cur_exp_seq = s_probe_expected_seq;
    rt_hw_interrupt_enable(level);

    if (!state_ok)
    {
        cmd_error(out, out_size, 6);
        return RT_TRUE;
    }
    if (seq != cur_exp_seq)
    {
        rt_snprintf(out, out_size,
                    "\r\n+MCULINKCHK:{\"sid\":\"%s\",\"seq\":%u,\"len\":%u,"
                    "\"ul_ok\":false,\"reason\":\"SEQ_MISMATCH\",\"expected_seq\":%u}\r\nOK\r\n",
                    sid, seq, (unsigned int)dec_len, cur_exp_seq);
        return RT_TRUE;
    }

    rx_crc = probe_crc32_ieee(decoded, dec_len);
    if (rx_crc != expected_crc)
    {
        rt_snprintf(out, out_size,
                    "\r\n+MCULINKCHK:{\"sid\":\"%s\",\"seq\":%u,\"len\":%u,"
                    "\"ul_ok\":false,\"rx_crc\":\"%08X\"}\r\nOK\r\n",
                    sid, seq, (unsigned int)dec_len, rx_crc);
        return RT_TRUE;
    }

    now = rt_tick_get();
    level = rt_hw_interrupt_disable();
    state_ok = (s_probe_state == PROBE_ACTIVE && rt_strcmp(s_probe_sid, sid) == 0 &&
                s_probe_expected_seq == seq && !probe_expired_locked(now)) ? RT_TRUE : RT_FALSE;
    if (state_ok)
    {
        s_probe_expected_seq++;
        s_probe_frames_ok++;
        s_probe_idle_deadline = probe_cap_idle_deadline(now, s_probe_idle_ms, s_probe_total_deadline);
    }
    rt_hw_interrupt_enable(level);

    if (!state_ok)
    {
        cmd_error(out, out_size, 6);
        return RT_TRUE;
    }

    {
        pc_rs232_rx_diag_t rx_diag;
        rt_bool_t diag_ok;
        rt_uint32_t rx_err_delta;
        int n;
        rt_size_t pos;

        diag_ok = (pc_rs232_get_rx_diag(&rx_diag) && rx_diag.rx_ready) ? RT_TRUE : RT_FALSE;
        rx_err_delta = (!diag_ok) ? 1U :
                       ((rx_diag.total >= s_probe_base_rx_err)
                        ? (rx_diag.total - s_probe_base_rx_err)
                        : (0xFFFFFFFFU - s_probe_base_rx_err + rx_diag.total + 1U));
        n = rt_snprintf(out, out_size,
                        "\r\n+MCULINKCHK:{\"sid\":\"%s\",\"seq\":%u,\"len\":%u,"
                        "\"ul_ok\":true,\"rx_crc\":\"%08X\",\"rx_err\":%u,"
                        "\"dma_ovf\":%u,\"rx_diag_ok\":%s,\"inv\":\"",
                        sid, seq, (unsigned int)dec_len, rx_crc, rx_err_delta,
                        rx_diag.dma_ovf, diag_ok ? "true" : "false");
        pos = (n > 0) ? (rt_size_t)n : 0U;
        if (pos + dec_len * 2U + 16U <= out_size)
        {
            for (i = 0U; i < dec_len; i++)
            {
                rt_uint8_t inv_b = (rt_uint8_t)(decoded[i] ^ 0xFFU);
                out[pos++] = hex[inv_b >> 4];
                out[pos++] = hex[inv_b & 0x0FU];
            }
            rt_snprintf(out + pos, out_size - pos, "\"}\r\nOK\r\n");
        }
        else
        {
            cmd_error(out, out_size, 7);
        }
    }
    return RT_TRUE;
}

static rt_bool_t probe_pre_switch_guard(void *raw_ctx)
{
    const probe_guard_ctx_t *g = (const probe_guard_ctx_t *)raw_ctx;
    rt_base_t level;
    rt_bool_t ok;
    rt_tick_t now = rt_tick_get();

    if (g == RT_NULL) return RT_FALSE;
    level = rt_hw_interrupt_disable();
    ok = (!s_probe_hw_cancel &&
          s_probe_state == g->expected_state &&
          s_probe_txn_seq == g->txn_seq &&
          rt_strcmp(s_probe_sid, g->sid) == 0 &&
          (g->expected_state == PROBE_REVERTING ||
           !probe_expired_locked(now))) ? RT_TRUE : RT_FALSE;
    rt_hw_interrupt_enable(level);
    return ok;
}

void mcu_local_cmd_apply_baud_probe(const mcu_cmd_action_t *action,
                                    char *response, rt_size_t response_size)
{
    rt_base_t level;
    mcu_probe_state_t expected_state;
    rt_uint32_t orig_eff;
    rt_uint32_t idle_ms;
    rt_bool_t valid_claim;
    rt_bool_t cancelled;
    rt_bool_t written = RT_FALSE;
    rt_bool_t reconfigured = RT_FALSE;
    rt_bool_t reconfig_attempted = RT_FALSE;
    rt_bool_t reverted = RT_FALSE;
    rt_err_t rc;
    rt_uint32_t wire_ms;
    rt_size_t resp_len;
    probe_guard_ctx_t gctx;

    RT_UNUSED(response_size);
    if (action == RT_NULL ||
        (action->type != MCU_CMD_ACTION_BAUD_PROBE_ENTER &&
         action->type != MCU_CMD_ACTION_BAUD_PROBE_RESTORE))
    {
        return;
    }

    expected_state = (action->type == MCU_CMD_ACTION_BAUD_PROBE_ENTER) ?
                     PROBE_SWITCHING : PROBE_REVERTING;
    level = rt_hw_interrupt_disable();
    valid_claim = (!s_probe_hw_busy &&
                   s_probe_state == expected_state &&
                   s_probe_txn_seq == action->txn_seq &&
                   rt_strcmp(s_probe_sid, action->sid) == 0 &&
                   (action->type == MCU_CMD_ACTION_BAUD_PROBE_RESTORE ||
                    !probe_expired_locked(rt_tick_get()))) ? RT_TRUE : RT_FALSE;
    if (!valid_claim)
    {
        rt_hw_interrupt_enable(level);
        return;
    }
    s_probe_hw_busy = RT_TRUE;
    s_probe_hw_cancel = RT_FALSE;
    if (action->type == MCU_CMD_ACTION_BAUD_PROBE_RESTORE &&
        s_probe_revert_pending_seq == action->txn_seq)
    {
        s_probe_revert_pending_seq = 0U;
    }
    orig_eff = s_probe_orig_eff;
    idle_ms = s_probe_idle_ms;
    rt_hw_interrupt_enable(level);

    gctx.expected_state = expected_state;
    gctx.txn_seq = action->txn_seq;
    rt_strncpy(gctx.sid, action->sid, sizeof(gctx.sid) - 1U);
    gctx.sid[sizeof(gctx.sid) - 1U] = '\0';

    resp_len = (response != RT_NULL) ? rt_strlen(response) : 0U;
    wire_ms = (resp_len * 10000U) / (pc_rs232_get_baudrate() ? pc_rs232_get_baudrate() : 9600U) + 150U;
    if (wire_ms < 200U) wire_ms = 200U;

    rc = pc_rs232_send_and_reconfig_guarded(response, resp_len, action->value, orig_eff, wire_ms,
                                            probe_pre_switch_guard, &gctx,
                                            &written, &reconfigured, &reconfig_attempted, &reverted);
    probe_discard_parsers();

    level = rt_hw_interrupt_disable();
    cancelled = (s_probe_hw_cancel ||
                 s_probe_state != expected_state ||
                 s_probe_txn_seq != action->txn_seq ||
                 rt_strcmp(s_probe_sid, action->sid) != 0) ? RT_TRUE : RT_FALSE;
    if (cancelled)
    {
        if (!reconfig_attempted)
        {
            if (s_probe_state == PROBE_REVERTING && rt_strcmp(s_probe_sid, action->sid) == 0)
            {
                s_probe_state = PROBE_IDLE;
                s_probe_sid[0] = '\0';
                s_probe_orig_eff = 0U;
            }
            s_probe_hw_busy = RT_FALSE;
            s_probe_hw_cancel = RT_FALSE;
            rt_hw_interrupt_enable(level);
            return;
        }
        /* Hardware was touched before/during cancel: owner MUST restore orig_eff first. */
        rt_hw_interrupt_enable(level);
        if (!reverted && param_baud_is_valid(orig_eff))
        {
            reverted = (pc_rs232_set_baudrate(orig_eff) == RT_EOK) ? RT_TRUE : RT_FALSE;
            pc_rs232_flush_rx();
            probe_discard_parsers();
        }
        level = rt_hw_interrupt_disable();
        if (s_probe_state == PROBE_REVERTING && rt_strcmp(s_probe_sid, action->sid) == 0)
        {
            if (reverted)
            {
                s_probe_state = PROBE_IDLE;
                s_probe_sid[0] = '\0';
                s_probe_orig_eff = 0U;
            }
            else
            {
                s_probe_state = PROBE_REVERT_FAILED;
                s_probe_reopen_required = RT_TRUE;
                s_probe_revert_fail_tick = rt_tick_get();
                s_probe_revert_retry_cnt = 0U;
                rt_strncpy(s_probe_err, "REVERT_FAIL", sizeof(s_probe_err) - 1U);
            }
        }
        s_probe_hw_busy = RT_FALSE;
        s_probe_hw_cancel = RT_FALSE;
        rt_hw_interrupt_enable(level);
        return;
    }

    if (action->type == MCU_CMD_ACTION_BAUD_PROBE_ENTER)
    {
        if (rc == RT_EOK && reconfigured)
        {
            rt_tick_t now = rt_tick_get();
            s_probe_state = PROBE_ACTIVE;
            s_probe_idle_deadline = probe_cap_idle_deadline(now, idle_ms, s_probe_total_deadline);
            s_probe_hw_busy = RT_FALSE;
            rt_hw_interrupt_enable(level);
            return;
        }
        if (!reconfig_attempted)
        {
            s_probe_state = PROBE_IDLE;
            s_probe_sid[0] = '\0';
            s_probe_orig_eff = 0U;
            rt_strncpy(s_probe_err, rc == -RT_ETIMEOUT ? "TX_TIMEOUT" : "TX_FAIL",
                       sizeof(s_probe_err) - 1U);
            s_probe_hw_busy = RT_FALSE;
            rt_hw_interrupt_enable(level);
            return;
        }
        rt_hw_interrupt_enable(level);
        if (!reverted && param_baud_is_valid(orig_eff))
        {
            reverted = (pc_rs232_set_baudrate(orig_eff) == RT_EOK) ? RT_TRUE : RT_FALSE;
            pc_rs232_flush_rx();
            probe_discard_parsers();
        }
        level = rt_hw_interrupt_disable();
        if (s_probe_state == PROBE_SWITCHING && s_probe_txn_seq == action->txn_seq &&
            rt_strcmp(s_probe_sid, action->sid) == 0)
        {
            s_probe_reverts++;
            if (reverted)
            {
                s_probe_state = PROBE_IDLE;
                s_probe_sid[0] = '\0';
                s_probe_orig_eff = 0U;
                rt_strncpy(s_probe_err, "SWITCH_REVERTED", sizeof(s_probe_err) - 1U);
            }
            else
            {
                s_probe_state = PROBE_REVERT_FAILED;
                s_probe_reopen_required = RT_TRUE;
                s_probe_revert_fail_tick = rt_tick_get();
                s_probe_revert_retry_cnt = 0U;
                rt_strncpy(s_probe_err, "REVERT_FAIL", sizeof(s_probe_err) - 1U);
            }
        }
        s_probe_hw_busy = RT_FALSE;
        rt_hw_interrupt_enable(level);
        return;
    }

    /* PROBE_REVERTING completion path */
    if (rc == RT_EOK && reconfigured)
    {
        s_probe_state = PROBE_IDLE;
        s_probe_sid[0] = '\0';
        s_probe_orig_eff = 0U;
        s_probe_reopen_required = RT_FALSE;
        rt_strncpy(s_probe_err, "NONE", sizeof(s_probe_err) - 1U);
        s_probe_hw_busy = RT_FALSE;
        rt_hw_interrupt_enable(level);
        return;
    }
    rt_hw_interrupt_enable(level);

    /* Emergency hardware recovery back to orig_eff if restore failed or TX errored. */
    if (!reconfig_attempted || !reconfigured)
    {
        rt_bool_t r_ok = RT_FALSE;
        rt_err_t r_rc = pc_rs232_send_and_reconfig_guarded(RT_NULL, 0U, orig_eff, 0U, 200U,
                                                            RT_NULL, RT_NULL,
                                                            RT_NULL, &r_ok, RT_NULL, RT_NULL);
        reconfigured = (r_rc == RT_EOK && r_ok) ? RT_TRUE : RT_FALSE;
        if (!reconfigured && r_rc == -RT_EBUSY)
        {
            reconfigured = (pc_rs232_set_baudrate(orig_eff) == RT_EOK) ? RT_TRUE : RT_FALSE;
        }
        pc_rs232_flush_rx();
        probe_discard_parsers();
    }
    level = rt_hw_interrupt_disable();
    if (s_probe_txn_seq == action->txn_seq && rt_strcmp(s_probe_sid, action->sid) == 0)
    {
        if (reconfigured)
        {
            const char *err_reason = "NONE";
            if (!written)
            {
                err_reason = "RESTORE_TX_FAIL";
            }
            else if (!reconfig_attempted && rc == -RT_ETIMEOUT)
            {
                err_reason = "RESTORE_TX_DRAIN_TIMEOUT";
            }
            else
            {
                err_reason = "RESTORE_RECONF_RECOVERED";
            }
            s_probe_state = PROBE_IDLE;
            s_probe_sid[0] = '\0';
            s_probe_orig_eff = 0U;
            s_probe_reopen_required = RT_FALSE;
            s_probe_revert_retry_cnt = 0U;
            rt_strncpy(s_probe_err, err_reason, sizeof(s_probe_err) - 1U);
            s_probe_err[sizeof(s_probe_err) - 1U] = '\0';
        }
        else
        {
            s_probe_state = PROBE_REVERT_FAILED;
            s_probe_reopen_required = RT_TRUE;
            s_probe_revert_fail_tick = rt_tick_get();
            s_probe_revert_retry_cnt = 0U;
            rt_strncpy(s_probe_err, "REVERT_FAIL", sizeof(s_probe_err) - 1U);
        }
    }
    s_probe_hw_busy = RT_FALSE;
    rt_hw_interrupt_enable(level);
}

void mcu_local_cmd_baud_probe_poll(void)
{
    rt_base_t level;
    rt_bool_t need_revert = RT_FALSE;
    rt_bool_t is_failed_retry = RT_FALSE;
    rt_uint32_t orig_eff = 0U;
    rt_uint32_t claim_seq = 0U;
    char sid[12];
    const char *reason = "IDLE_TIMEOUT";
    rt_tick_t now = rt_tick_get();

    level = rt_hw_interrupt_disable();
    if (probe_state_is_open_guard(s_probe_state) && probe_expired_locked(now))
    {
        reason = ((rt_int32_t)(now - s_probe_total_deadline) >= 0) ?
                 "TOTAL_TIMEOUT" : "IDLE_TIMEOUT";
        s_probe_state = PROBE_REVERTING;
        s_probe_txn_seq++;
        s_probe_revert_pending_seq = 0U;
        s_probe_reverts++;
        rt_strncpy(s_probe_err, reason, sizeof(s_probe_err) - 1U);
        if (s_probe_hw_busy)
        {
            s_probe_hw_cancel = RT_TRUE;
            rt_hw_interrupt_enable(level);
            return;
        }
        s_probe_hw_busy = RT_TRUE;
        claim_seq = s_probe_txn_seq;
        orig_eff = s_probe_orig_eff;
        rt_strncpy(sid, s_probe_sid, sizeof(sid) - 1U);
        sid[sizeof(sid) - 1U] = '\0';
        need_revert = RT_TRUE;
    }
    else if (s_probe_state == PROBE_REVERTING && !s_probe_hw_busy)
    {
        /* Give queued RESTORE response action up to 500 ms to transmit OK before poll takes over. */
        if (s_probe_revert_pending_seq == s_probe_txn_seq &&
            (rt_int32_t)(now - s_probe_revert_pending_tick) < (rt_int32_t)rt_tick_from_millisecond(500U))
        {
            rt_hw_interrupt_enable(level);
            return;
        }
        if (s_probe_revert_pending_seq == s_probe_txn_seq)
        {
            s_probe_revert_pending_seq = 0U;
            rt_strncpy(s_probe_err, "RESTORE_TAKEOVER", sizeof(s_probe_err) - 1U);
        }
        s_probe_hw_busy = RT_TRUE;
        claim_seq = s_probe_txn_seq;
        orig_eff = s_probe_orig_eff;
        rt_strncpy(sid, s_probe_sid, sizeof(sid) - 1U);
        sid[sizeof(sid) - 1U] = '\0';
        need_revert = RT_TRUE;
    }
    else if (s_probe_state == PROBE_REVERT_FAILED && !s_probe_hw_busy &&
             s_probe_revert_retry_cnt < 5U &&
             (rt_int32_t)(now - s_probe_revert_fail_tick) >= (rt_int32_t)rt_tick_from_millisecond(1000U))
    {
        /* Bounded autonomous hardware reopen retries while closed-port revert remains locked. */
        s_probe_hw_busy = RT_TRUE;
        s_probe_revert_retry_cnt++;
        s_probe_revert_fail_tick = now;
        claim_seq = s_probe_txn_seq;
        orig_eff = s_probe_orig_eff;
        rt_strncpy(sid, s_probe_sid, sizeof(sid) - 1U);
        sid[sizeof(sid) - 1U] = '\0';
        need_revert = RT_TRUE;
        is_failed_retry = RT_TRUE;
    }
    rt_hw_interrupt_enable(level);
    if (!need_revert) return;

    {
        rt_bool_t hw_ok = RT_TRUE;
        if (is_failed_retry || s_probe_reopen_required || (param_baud_is_valid(orig_eff) && pc_rs232_get_baudrate() != orig_eff))
        {
            rt_bool_t reconf = RT_FALSE;
            rt_err_t rc = pc_rs232_send_and_reconfig_guarded(RT_NULL, 0U, orig_eff, 0U, 200U,
                                                             RT_NULL, RT_NULL,
                                                             RT_NULL, &reconf, RT_NULL, RT_NULL);
            if (rc == RT_EOK && reconf)
            {
                hw_ok = RT_TRUE;
            }
            else if (rc == -RT_EBUSY)
            {
                hw_ok = (pc_rs232_set_baudrate(orig_eff) == RT_EOK) ? RT_TRUE : RT_FALSE;
            }
            else
            {
                hw_ok = RT_FALSE;
            }
        }
        pc_rs232_flush_rx();
        probe_discard_parsers();

        level = rt_hw_interrupt_disable();
        if (is_failed_retry)
        {
            if (s_probe_state == PROBE_REVERT_FAILED && s_probe_txn_seq == claim_seq &&
                rt_strcmp(s_probe_sid, sid) == 0 && hw_ok)
            {
                s_probe_state = PROBE_IDLE;
                s_probe_sid[0] = '\0';
                s_probe_orig_eff = 0U;
                s_probe_reopen_required = RT_FALSE;
                s_probe_revert_retry_cnt = 0U;
                rt_strncpy(s_probe_err, "REVERT_RECOVERED", sizeof(s_probe_err) - 1U);
            }
        }
        else if (s_probe_state == PROBE_REVERTING && s_probe_txn_seq == claim_seq &&
                 rt_strcmp(s_probe_sid, sid) == 0)
        {
            if (hw_ok)
            {
                s_probe_state = PROBE_IDLE;
                s_probe_sid[0] = '\0';
                s_probe_orig_eff = 0U;
                s_probe_reopen_required = RT_FALSE;
                s_probe_revert_retry_cnt = 0U;
            }
            else
            {
                s_probe_state = PROBE_REVERT_FAILED;
                s_probe_reopen_required = RT_TRUE;
                s_probe_revert_fail_tick = rt_tick_get();
                s_probe_revert_retry_cnt = 0U;
                rt_strncpy(s_probe_err, "REVERT_FAIL", sizeof(s_probe_err) - 1U);
            }
        }
        s_probe_hw_busy = RT_FALSE;
        rt_hw_interrupt_enable(level);
    }
}

static rt_bool_t handle_bt_data_src(const char *cmd, char *out, rt_size_t out_size,
                                    mcu_cmd_channel_t channel)
{
    const char *value;
    bt_cmd_channel_t arb_ch = (channel == MCU_CMD_CHANNEL_BLE) ? BT_CMD_CH_BLE : BT_CMD_CH_RS232;

    if (cmd_is_query(cmd, "AT+MCUDATASRC"))
    {
        bt_data_src_t eff = BT_DATA_SRC_RS232;
        rt_uint32_t ep = 0U, boot_id = 0U;
        bt_switch_state_t sw = BT_SWITCH_IDLE;
        rt_bool_t sync_ok = RT_FALSE, bt_tx_ready = RT_FALSE;
        rt_uint16_t conn_seq = 0U;
        rt_uint8_t sync_seq = 0U;
        bt_data_arb_stats_t st;
        rt_memset(&st, 0, sizeof(st));
        if (channel == MCU_CMD_CHANNEL_BLE)
        {
            app_telemetry_get_bridge_session(&boot_id, &conn_seq, &sync_seq, &sync_ok);
        }
        app_telemetry_get_src_status(&eff, &ep, &sw, &sync_ok, &bt_tx_ready,
                                     boot_id, conn_seq, sync_seq, &st);
        rt_snprintf(out, out_size,
                    "\r\n+MCUDATASRC:{\"effective\":\"%s\",\"src_epoch\":%u,"
                    "\"busy\":%s,\"bridge_sync\":%s,\"bt_tx_ready\":%s,"
                    "\"rs232_ignored\":%u,\"bt_enqueued\":%u,"
                    "\"bt_rej_src\":%u,\"bt_rej_busy\":%u,"
                    "\"bt_rej_full\":%u,\"queue_limit\":31}\r\nOK\r\n",
                    (eff == BT_DATA_SRC_SPP) ? "SPP" : "RS232",
                    (unsigned int)ep,
                    (sw != BT_SWITCH_IDLE) ? "true" : "false",
                    sync_ok ? "true" : "false",
                    (channel == MCU_CMD_CHANNEL_BLE && bt_tx_ready) ? "true" : "false",
                    (unsigned int)st.rs232_ignored_bytes,
                    (unsigned int)st.bt_enqueued_packets,
                    (unsigned int)st.bt_rejected_src,
                    (unsigned int)st.bt_rejected_busy,
                    (unsigned int)st.bt_rejected_full);
        return RT_TRUE;
    }

    value = cmd_set_value(cmd, "AT+MCUDATASRC");
    if (value != RT_NULL)
    {
        bt_data_src_t target;
        bt_data_src_t eff = BT_DATA_SRC_RS232;
        rt_uint32_t ep = 0U;
        bt_switch_result_t r;
        if (rt_strcmp(value, "RS232,RAM") == 0)
        {
            target = BT_DATA_SRC_RS232;
        }
        else if (rt_strcmp(value, "SPP,RAM") == 0)
        {
            param_config_t cfg;
            rt_uint16_t q_blocks = 0U, q_build = 0U;
            param_get_snapshot(&cfg);
            raw_uplink_get_queue_depth(&q_blocks, &q_build);
            if (!cfg.pc_cfg_enabled && (q_blocks > 0U || q_build > 0U))
            {
                cmd_error(out, out_size, 5);
                return RT_TRUE;
            }
            target = BT_DATA_SRC_SPP;
        }
        else
        {
            cmd_error(out, out_size, 1);
            return RT_TRUE;
        }
        if (param_get_work_mode() != PARAM_MODE_RAW_UPLINK)
        {
            cmd_error(out, out_size, 5);
            return RT_TRUE;
        }
        if (channel == MCU_CMD_CHANNEL_BLE)
        {
            rt_uint32_t boot_id = 0U;
            rt_uint16_t conn_seq = 0U;
            rt_uint8_t sync_seq = 0U;
            rt_bool_t sync_ok = RT_FALSE;
            app_telemetry_get_bridge_session(&boot_id, &conn_seq, &sync_seq, &sync_ok);
            if (!sync_ok || conn_seq == 0U)
            {
                cmd_error(out, out_size, BT_DATA_ERR_LEGACY_BRIDGE);
                return RT_TRUE;
            }
        }
        r = app_telemetry_request_src_switch(arb_ch, target, 500U, &eff, &ep);
        if (r == BT_SWITCH_RES_APPLIED)
        {
            rt_snprintf(out, out_size,
                        "\r\n+MCUDATASRC:{\"state\":\"APPLIED\",\"effective\":\"%s\","
                        "\"src_epoch\":%u,\"persisted\":false}\r\nOK\r\n",
                        (eff == BT_DATA_SRC_SPP) ? "SPP" : "RS232", (unsigned int)ep);
        }
        else if (r == BT_SWITCH_RES_PENDING_EXIT_MAINT)
        {
            rt_snprintf(out, out_size,
                        "\r\n+MCUDATASRC:{\"state\":\"PENDING_EXIT_MAINT\",\"target\":\"%s\","
                        "\"src_epoch\":%u}\r\nOK\r\n",
                        (target == BT_DATA_SRC_SPP) ? "SPP" : "RS232", (unsigned int)ep);
        }
        else
        {
            cmd_error(out, out_size, (r == BT_SWITCH_RES_INVALID) ? 5 : 6);
        }
        return RT_TRUE;
    }

    return RT_FALSE;
}

static rt_bool_t cmd_is_diag_allowed(const char *cmd)
{
    if (cmd_is_query(cmd, "AT+MCUBAUDPROBE") ||
        rt_strncmp(cmd, "AT+MCUBAUDPROBE=RESTORE,", 24U) == 0 ||
        rt_strncmp(cmd, "AT+MCUBAUDPROBE=ABORT", 21U) == 0 ||
        rt_strncmp(cmd, "AT+MCULINKCHK=", 14U) == 0)
    {
        return RT_TRUE;
    }
    return (cmd_is_query(cmd, "AT+MCUVER") ||
            cmd_is_query(cmd, "AT+MCUHELLO") ||
            cmd_is_query(cmd, "AT+MCUCAP") ||
            cmd_is_query(cmd, "AT+MCURS232") ||
            cmd_is_query(cmd, "AT+MCUBAUD") ||
            cmd_is_query(cmd, "AT+MCUMODE") ||
            cmd_is_query(cmd, "AT+MCUDATASRC") ||
            cmd_is_query(cmd, "AT+SETWORKMODE") ||
            cmd_is_query(cmd, "AT+MCUCFG") ||
            cmd_is_query(cmd, "AT+MCUSTAT") ||
            cmd_is_query(cmd, "AT+MCUBTLEO") ||
            cmd_is_query(cmd, "AT+MCUSELFTEST") ||
            cmd_is_query(cmd, "AT+MCUOTASTAT") ||
            cmd_is_query(cmd, "AT+MCUNTNUPG") ||
            cmd_is_query(cmd, "AT+MCUBTIDENT") ||
            cmd_is_query(cmd, "AT+MCUID") ||
            cmd_is_query(cmd, "AT+MCUPCCFG") ||
            cmd_is_query(cmd, "AT+MCUNTNLOCK")) ? RT_TRUE : RT_FALSE;
}

rt_bool_t mcu_local_cmd_execute_ex(const rt_uint8_t *line, rt_size_t line_len,
                                   char *response, rt_size_t response_size,
                                   mcu_cmd_action_t *action,
                                   mcu_cmd_channel_t channel)
{
    char cmd[MCU_CMD_COPY_MAX];

    if (line == RT_NULL || response == RT_NULL || response_size == 0U || action == RT_NULL)
    {
        return RT_FALSE;
    }
    action->type = MCU_CMD_ACTION_NONE;
    action->value = 0U;
    action->sid[0] = '\0';
    action->txn_seq = 0U;
    response[0] = '\0';
    if (channel == MCU_CMD_CHANNEL_RS232 && line_len > 6U &&
        !(line[0] == 'A' && line[1] == 'T' && line[2] == '+'))
    {
        rt_size_t skip = 0U;
        while (skip < line_len && skip < 16U)
        {
            rt_uint8_t g = line[skip];
            if ((g >= '0' && g <= '9') || (g >= 'A' && g <= 'Z') || (g >= 'a' && g <= 'z'))
            {
                break;
            }
            skip++;
        }
        if (skip > 0U && (line_len - skip) >= 6U &&
            (memcmp(line + skip, "AT+MCU", 6U) == 0 ||
             ((line_len - skip) >= 14U && memcmp(line + skip, "AT+SETWORKMODE", 14U) == 0)))
        {
            line += skip;
            line_len -= skip;
        }
    }
    if (line_len == 0U || line_len >= sizeof(cmd))
    {
        return RT_FALSE;
    }
    rt_memcpy(cmd, line, line_len);
    cmd[line_len] = '\0';

    if ((!mcu_local_cmd_baud_probe_is_idle() || bt_mcu_ota_target_is_active() ||
         ntn_upgrade_bt_active()) &&
        !cmd_is_diag_allowed(cmd))
    {
        cmd_error(response, response_size, 6);
        return RT_TRUE;
    }

    if (bt_identity_command_ch(cmd, response, response_size,
                               channel == MCU_CMD_CHANNEL_BLE ? 1 : 0) ||
        handle_reboot(cmd, response, response_size, action, channel) ||
        handle_round_token(cmd, response, response_size, channel) ||
        handle_identity(cmd, response, response_size) ||
        handle_capability(cmd, response, response_size) ||
        handle_mode(cmd, response, response_size) ||
        handle_bt_data_src(cmd, response, response_size, channel) ||
        handle_transfer_mode(cmd, response, response_size) ||
        handle_host(cmd, response, response_size) ||
        handle_port(cmd, response, response_size) ||
        handle_baud(cmd, response, response_size, action) ||
        handle_baud_probe(cmd, response, response_size, action, channel) ||
        handle_link_chk(cmd, response, response_size, channel) ||
        handle_raw_pack(cmd, response, response_size) ||
        handle_dns(cmd, response, response_size) ||
        handle_rx_mode(cmd, response, response_size) ||
        handle_downlink(cmd, response, response_size) ||
        handle_gnss_time(cmd, response, response_size, channel) ||
        handle_fixed_mode_settings(cmd, response, response_size) ||
        handle_report_settings(cmd, response, response_size) ||
        handle_status(cmd, response, response_size) ||
        handle_text_setting(cmd, response, response_size) ||
        handle_control_session(cmd, response, response_size, action) ||
        handle_ntn_lock(cmd, response, response_size) ||
        handle_destructive(cmd, response, response_size) ||
        handle_power_stub(cmd, response, response_size) ||
        handle_flash_info(cmd, response, response_size) ||
        handle_flash_test(cmd, response, response_size, channel) ||
        handle_module_power(cmd, response, response_size, channel))
    {
        return RT_TRUE;
    }
    if (cmd_is_query(cmd, "AT+MCUUPG"))
    {
#ifdef NTN_OTA_APP
        rt_snprintf(response, response_size,
                    "\r\n+MCUUPG:{\"supported\":true,\"channels\":[\"PC_FULL\"],"
                    "\"planned\":[\"NTN_DIFF\",\"ANDROID_DIFF\",\"ANDROID_FULL\",\"PC_DIFF\"],"
                    "\"proto\":\"ymodem-1k\",\"ota_layout\":%u,\"boot_abi\":%u,"
                    "\"recovery_baud\":19200,\"ota_max\":%u}\r\nOK\r\n",
                    NTN_OTA_LAYOUT_ID, NTN_OTA_BOOT_ABI, NTN_OTA_PACKAGE_MAX);
#else
        rt_snprintf(response, response_size,
                    "\r\n+MCUUPG:{\"supported\":false,\"planned\":["
                    "\"NTN_DIFF\",\"ANDROID_DIFF\",\"ANDROID_FULL\","
                    "\"PC_DIFF\",\"PC_FULL\"]}\r\nOK\r\n");
#endif
        return RT_TRUE;
    }
    if (cmd_is_query(cmd, "AT+MCUNTNUPG"))
    {
        const rt_size_t capacity = app_flash_ntn_stage_capacity();

        rt_snprintf(response, response_size,
                    "\r\n+MCUNTNUPG:{\"target\":\"ST1000\",\"supported\":%s,\"wire\":4,"
                    "\"max_baud\":256000,\"deflate\":true,\"window\":2,"
                    "\"bt_ntn_ota\":%s,\"bt_ntn_req\":13,\"bt_ntn_resp\":14,"
                    "\"storage_ready\":%s,\"cache_bytes\":%u,\"recovery\":%s}\r\nOK\r\n",
                    ntn_upgrade_available() ? "true" : "false",
                    ntn_upgrade_available() ? "true" : "false",
                    capacity > 0U ? "true" : "false", (unsigned int)capacity,
                    ntn_upgrade_recovery_pending() ? "true" : "false");
        return RT_TRUE;
    }
    if (rt_strcmp(cmd, "AT+MCUNTNUPG=ENTER") == 0)
    {
        if (app_flash_op_is_busy() || bt_mcu_ota_target_is_active() ||
            ntn_upgrade_bt_active() || !mcu_local_cmd_baud_probe_is_idle())
        {
            cmd_error(response, response_size, 6);
        }
        else if (ntn_upgrade_available())
        {
            action->type = MCU_CMD_ACTION_NTN_UPGRADE;
            rt_snprintf(response, response_size, "\r\n+MCUNTNUPG:READY,1\r\nOK\r\n");
        }
        else
            cmd_error(response, response_size, 8);
        return RT_TRUE;
    }
    return RT_FALSE;
}

rt_bool_t mcu_local_cmd_execute(const rt_uint8_t *line, rt_size_t line_len,
                                char *response, rt_size_t response_size,
                                mcu_cmd_action_t *action)
{
    return mcu_local_cmd_execute_ex(line, line_len, response, response_size,
                                    action, MCU_CMD_CHANNEL_RS232);
}
