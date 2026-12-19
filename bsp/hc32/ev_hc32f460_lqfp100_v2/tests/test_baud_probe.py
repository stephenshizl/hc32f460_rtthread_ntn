"""Host regressions for Step 3 RS232 baud-probe, link-check, and maint exit protection."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

from test_ntn_control import BSP, function


STUBS = r'''
#include <assert.h>
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef int rt_bool_t;
typedef int rt_err_t;
typedef int rt_base_t;
typedef size_t rt_size_t;
typedef uint8_t rt_uint8_t;
typedef uint16_t rt_uint16_t;
typedef uint32_t rt_uint32_t;
typedef uint64_t rt_uint64_t;
typedef int32_t rt_int32_t;
typedef uint32_t rt_tick_t;
#define RT_TRUE 1
#define RT_FALSE 0
#define RT_NULL NULL
#define RT_EOK 0
#define RT_ERROR 1
#define RT_ETIMEOUT 2
#define RT_EBUSY 4
#define RT_EINVAL 5
#define RT_EIO 6
#define RT_EFULL 7
#define RT_WAITING_FOREVER (-1)
#define RT_UNUSED(x) (void)(x)
#define rt_strcmp strcmp
#define rt_strncmp strncmp
#define rt_strstr strstr
#define rt_strlen strlen
#define rt_memcpy memcpy
#define rt_strncpy strncpy
#define rt_memset memset
#define rt_snprintf snprintf
#define MCU_CMD_COPY_MAX 384U
#define PARAM_MODE_AT_PASSTHROUGH 0U
#define PARAM_MODE_RAW_UPLINK 1U
#define PARAM_SAVE_BEST_EFFORT 2
#define NTN_OTA_LAYOUT_ID 1U
#define NTN_OTA_BOOT_ABI 1U
#define NTN_OTA_PACKAGE_MAX 4096U
typedef int param_save_policy_t;
typedef struct {
    rt_uint8_t work_mode;
    rt_uint8_t transfer_mode;
    rt_uint8_t pc_cfg_enabled;
    rt_uint8_t rx_mode;
    rt_uint16_t remote_port;
    rt_uint16_t local_port;
    rt_uint32_t rs232_baud;
    rt_uint32_t revision;
    char host[64];
    char dev_sn[33];
} param_config_t;
static param_config_t stub_cfg = { 1, 0, 1, 0, 9000, 0, 19200U, 1U, "1.2.3.4", "NTN001" };
static rt_uint32_t stub_cur_baud = 19200U;
static rt_tick_t stub_now = 5000U;
static int stub_reconfig_fail = 0;
static int stub_tx_fail = 0;
static int stub_set_baud_fail = 0;
static int stub_set_baud_calls = 0;
static int stub_discard_calls = 0;
static char stub_last_tx[1024];
static rt_tick_t rt_tick_get(void) { return stub_now; }
static rt_tick_t rt_tick_from_millisecond(rt_uint32_t ms) { return ms; }
static rt_base_t rt_hw_interrupt_disable(void) { return 0; }
static void rt_hw_interrupt_enable(rt_base_t l) { (void)l; }
static rt_uint32_t pc_rs232_get_baudrate(void) { return stub_cur_baud; }
static int use_real_hw = 0;
static rt_err_t fake_set_baudrate(rt_uint32_t b) {
    stub_set_baud_calls++;
    if (stub_set_baud_fail) return -RT_ERROR;
    stub_cur_baud = b;
    return RT_EOK;
}
static rt_err_t real_set_baudrate_wrap(rt_uint32_t b);
static rt_err_t pc_rs232_set_baudrate(rt_uint32_t b) {
    return use_real_hw ? real_set_baudrate_wrap(b) : fake_set_baudrate(b);
}
static void pc_rs232_flush_rx(void);
static rt_bool_t param_baud_is_valid(rt_uint32_t b) {
    return (b == 9600U || b == 19200U || b == 38400U || b == 57600U ||
            b == 115200U || b == 128000U || b == 256000U) ? RT_TRUE : RT_FALSE;
}
typedef rt_bool_t (*pc_rs232_reconfig_guard_t)(void *ctx);
static rt_err_t fake_send_and_reconfig_guarded(const void *buf, rt_size_t len,
                                                rt_uint32_t new_baud, rt_uint32_t orig_baud,
                                                rt_uint32_t tx_wait_ms,
                                                pc_rs232_reconfig_guard_t pre_switch_guard,
                                                void *guard_ctx,
                                                rt_bool_t *out_written, rt_bool_t *out_reconfigured,
                                                rt_bool_t *out_reconfig_attempted, rt_bool_t *out_reverted)
{
    (void)tx_wait_ms;
    if (out_written) *out_written = RT_FALSE;
    if (out_reconfigured) *out_reconfigured = RT_FALSE;
    if (out_reconfig_attempted) *out_reconfig_attempted = RT_FALSE;
    if (out_reverted) *out_reverted = RT_FALSE;
    if (pre_switch_guard && !pre_switch_guard(guard_ctx)) return -RT_ETIMEOUT;
    if (buf && len > 0) {
        size_t copy = len < sizeof(stub_last_tx) - 1 ? len : sizeof(stub_last_tx) - 1;
        memcpy(stub_last_tx, buf, copy);
        stub_last_tx[copy] = 0;
    }
    if (stub_tx_fail) return -RT_ETIMEOUT;
    if (out_written) *out_written = (buf && len > 0) ? RT_TRUE : RT_FALSE;
    if (pre_switch_guard && !pre_switch_guard(guard_ctx)) return -RT_ETIMEOUT;
    if (out_reconfig_attempted) *out_reconfig_attempted = RT_TRUE;
    stub_set_baud_calls++;
    if (stub_reconfig_fail) {
        if (param_baud_is_valid(orig_baud) && orig_baud != new_baud) {
            stub_set_baud_calls++;
            if (!stub_set_baud_fail) {
                stub_cur_baud = orig_baud;
                if (out_reverted) *out_reverted = RT_TRUE;
            }
        }
        return -RT_ERROR;
    }
    stub_cur_baud = new_baud;
    if (out_reconfigured) *out_reconfigured = RT_TRUE;
    return RT_EOK;
}
static rt_err_t real_send_and_reconfig_guarded(const void *buf, rt_size_t len,
                                               rt_uint32_t new_baud, rt_uint32_t orig_baud,
                                               rt_uint32_t tx_wait_ms,
                                               pc_rs232_reconfig_guard_t pre_switch_guard,
                                               void *guard_ctx,
                                               rt_bool_t *out_written, rt_bool_t *out_reconfigured,
                                               rt_bool_t *out_reconfig_attempted, rt_bool_t *out_reverted);
static rt_err_t pc_rs232_send_and_reconfig_guarded(const void *buf, rt_size_t len,
                                                   rt_uint32_t new_baud, rt_uint32_t orig_baud,
                                                   rt_uint32_t tx_wait_ms,
                                                   pc_rs232_reconfig_guard_t pre_switch_guard,
                                                   void *guard_ctx,
                                                   rt_bool_t *out_written, rt_bool_t *out_reconfigured,
                                                   rt_bool_t *out_reconfig_attempted, rt_bool_t *out_reverted)
{
    return (use_real_hw ? real_send_and_reconfig_guarded : fake_send_and_reconfig_guarded)(
        buf, len, new_baud, orig_baud, tx_wait_ms, pre_switch_guard, guard_ctx,
        out_written, out_reconfigured, out_reconfig_attempted, out_reverted);
}

static rt_uint32_t stub_rx_fe = 0, stub_rx_pe = 0, stub_rx_ore = 0;
static rt_uint32_t stub_dma_ovf = 0, stub_dma_err = 0, stub_rx_epoch = 0;
static rt_bool_t stub_rx_diag_ok = RT_TRUE;
typedef struct {
    rt_uint32_t fe;
    rt_uint32_t pe;
    rt_uint32_t ore;
    rt_uint32_t total;
} pc_rs232_rx_err_counts_t;
typedef struct {
    rt_uint32_t fe;
    rt_uint32_t pe;
    rt_uint32_t ore;
    rt_uint32_t dma_ovf;
    rt_uint32_t dma_err;
    rt_uint32_t dma_op_fail;
    rt_uint32_t published;
    rt_uint32_t max_backlog;
    rt_uint32_t epoch;
    rt_uint32_t total;
    rt_bool_t dma_active;
    rt_bool_t dma_quarantined;
    rt_bool_t rx_ready;
    rt_bool_t valid;
} pc_rs232_rx_diag_t;
static rt_bool_t pc_rs232_get_rx_diag(pc_rs232_rx_diag_t *out) {
    if (!out || !stub_rx_diag_ok) return RT_FALSE;
    memset(out, 0, sizeof(*out));
    out->fe = stub_rx_fe;
    out->pe = stub_rx_pe;
    out->ore = stub_rx_ore;
    out->dma_ovf = stub_dma_ovf;
    out->dma_err = stub_dma_err;
    out->epoch = stub_rx_epoch;
    out->total = stub_rx_fe + stub_rx_pe + stub_rx_ore + stub_dma_ovf + stub_dma_err;
    out->dma_active = RT_TRUE;
    out->dma_quarantined = RT_FALSE;
    out->rx_ready = RT_TRUE;
    out->valid = RT_TRUE;
    return RT_TRUE;
}
#define RS232_RX_OPEN_FLAG RT_DEVICE_FLAG_INT_RX
#define RS232_UART_NAME "uart1"
static void pc_rs232_on_dma_ovf(void) {}
static void hc32_uart_register_ovf_cb(const char *n, void (*cb)(void)) { (void)n; (void)cb; }
static void app_telemetry_discard_maint_partial(void) { stub_discard_calls++; }
static void ntn_at_line_discard_partial(void) {}
static rt_uint32_t param_get_rs232_baud(void) { return stub_cfg.rs232_baud; }
static rt_uint8_t param_get_work_mode(void) { return stub_cfg.work_mode; }
static void param_get_snapshot(param_config_t *out) { *out = stub_cfg; }
static rt_bool_t param_has_persisted_config(void) { return RT_TRUE; }
static rt_err_t param_set_pc_cfg_enabled(rt_bool_t e, rt_bool_t s) { (void)s; stub_cfg.pc_cfg_enabled = (rt_uint8_t)e; return RT_EOK; }
static rt_bool_t ntn_upgrade_pc_active(void) { return RT_FALSE; }
static rt_bool_t ntn_upgrade_running(void) { return RT_FALSE; }
static rt_bool_t ntn_upgrade_recovery_pending(void) { return RT_FALSE; }
static rt_bool_t ntn_upgrade_available(void) { return RT_TRUE; }
static rt_bool_t app_flash_op_is_busy(void) { return RT_FALSE; }
static rt_size_t app_flash_ntn_stage_capacity(void) { return 65536U; }
static rt_bool_t app_telemetry_pc_config_active(void) { return RT_TRUE; }
static int bt_identity_command_ch(const char *c, char *r, rt_size_t n, int b) { (void)c; (void)r; (void)n; (void)b; return 0; }
static rt_bool_t handle_round_token(const char *c, char *r, rt_size_t n, int ch) { (void)c; (void)r; (void)n; (void)ch; return RT_FALSE; }
static rt_bool_t handle_identity(const char *c, char *r, rt_size_t n) {
    if (strcmp(c, "AT+MCUVER?") == 0) { snprintf(r, n, "\r\n+MCUVER:{\"fw\":\"1.0.25\",\"uid\":\"00112233445566778899AABB\",\"boot_id\":\"B1\"}\r\nOK\r\n"); return RT_TRUE; }
    return RT_FALSE;
}
static rt_bool_t handle_transfer_mode(const char *c, char *r, rt_size_t n) { (void)c; (void)r; (void)n; return RT_FALSE; }
static rt_bool_t handle_host(const char *c, char *r, rt_size_t n) { (void)c; (void)r; (void)n; return RT_FALSE; }
static rt_bool_t handle_port(const char *c, char *r, rt_size_t n) { (void)c; (void)r; (void)n; return RT_FALSE; }
static rt_bool_t handle_raw_pack(const char *c, char *r, rt_size_t n) { (void)c; (void)r; (void)n; return RT_FALSE; }
static rt_bool_t handle_dns(const char *c, char *r, rt_size_t n) { (void)c; (void)r; (void)n; return RT_FALSE; }
static rt_bool_t handle_rx_mode(const char *c, char *r, rt_size_t n) { (void)c; (void)r; (void)n; return RT_FALSE; }
static rt_bool_t handle_downlink(const char *c, char *r, rt_size_t n) { (void)c; (void)r; (void)n; return RT_FALSE; }
static rt_bool_t handle_gnss_time(const char *c, char *r, rt_size_t n, int ch) { (void)c; (void)r; (void)n; (void)ch; return RT_FALSE; }
static rt_bool_t handle_fixed_mode_settings(const char *c, char *r, rt_size_t n) { (void)c; (void)r; (void)n; return RT_FALSE; }
static rt_bool_t handle_report_settings(const char *c, char *r, rt_size_t n) { (void)c; (void)r; (void)n; return RT_FALSE; }
static rt_bool_t handle_status(const char *c, char *r, rt_size_t n) { (void)c; (void)r; (void)n; return RT_FALSE; }
static rt_bool_t handle_text_setting(const char *c, char *r, rt_size_t n) { (void)c; (void)r; (void)n; return RT_FALSE; }
static rt_bool_t handle_ntn_lock(const char *c, char *r, rt_size_t n) { (void)c; (void)r; (void)n; return RT_FALSE; }
static rt_bool_t handle_destructive(const char *c, char *r, rt_size_t n) { (void)c; (void)r; (void)n; return RT_FALSE; }
static rt_bool_t handle_power_stub(const char *c, char *r, rt_size_t n) { (void)c; (void)r; (void)n; return RT_FALSE; }
static rt_bool_t handle_flash_info(const char *c, char *r, rt_size_t n) { (void)c; (void)r; (void)n; return RT_FALSE; }
static rt_bool_t handle_flash_test(const char *c, char *r, rt_size_t n, int ch) { (void)c; (void)r; (void)n; (void)ch; return RT_FALSE; }
static rt_bool_t handle_module_power(const char *c, char *r, rt_size_t n, int ch) { (void)c; (void)r; (void)n; (void)ch; return RT_FALSE; }
'''

CASES = r'''
#include "pc_maint_core.h"

static rt_bool_t s_allow_exit_test;
static char s_resp[2048];
static mcu_cmd_action_t s_act;
static void test_onraw(void *u, const uint8_t *p, size_t n) { (void)u; (void)p; (void)n; assert(0 && "unexpected raw"); }
static int test_can_exit(void *u) { (void)u; return s_allow_exit_test ? 1 : 0; }
static void test_oncmd(void *u, const uint8_t *line, size_t len) {
    (void)u;
    s_allow_exit_test = RT_FALSE;
    assert(mcu_local_cmd_execute_ex(line, len, s_resp, sizeof(s_resp), &s_act, MCU_CMD_CHANNEL_RS232));
    if (s_act.type == MCU_CMD_ACTION_EXIT_PC_CONFIG) s_allow_exit_test = RT_TRUE;
}

int main(void)
{
    char out[2048];
    mcu_cmd_action_t act;
    const char *vec_hex =
        "000102030405060708090A0B0C0D0E0F101112131415161718191A1B1C1D1E1F"
        "202122232425262728292A2B2C2D2E2F303132333435363738393A3B3C3D3E3F"
        "404142434445464748494A4B4C4D4E4F505152535455565758595A5B5C5D5E5F"
        "606162636465666768696A6B6C6D6E6F707172737475767778797A7B7C7D7E7F";
    const char *vec_inv =
        "FFFEFDFCFBFAF9F8F7F6F5F4F3F2F1F0EFEEEDECEBEAE9E8E7E6E5E4E3E2E1E0"
        "DFDEDDDCDBDAD9D8D7D6D5D4D3D2D1D0CFCECDCCCBCAC9C8C7C6C5C4C3C2C1C0"
        "BFBEBDBCBBBAB9B8B7B6B5B4B3B2B1B0AFAEADACABAAA9A8A7A6A5A4A3A2A1A0"
        "9F9E9D9C9B9A999897969594939291908F8E8D8C8B8A89888786858483828180";
    char link_cmd[512];

    /* 1. Capability advertisement */
    { const char *c = "AT+MCUCAP?"; assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)c, strlen(c), out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232)); }
    assert(strstr(out, "\"baud_probe\":1") && strstr(out, "\"link_chk\":1"));

    /* 2. Total duration ceiling: 264001 allowed, 300001 rejected */
    { const char *c = "AT+MCUBAUDPROBE=ENTER,12345678,9600,2500,300001"; assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)c, strlen(c), out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232)); }
    assert(strstr(out, "+MCUERROR:1") && mcu_local_cmd_baud_probe_is_idle());

    /* 3. BLE rejected for probe control and AT+MCULINKCHK */
    { const char *c = "AT+MCUBAUDPROBE=START,12345678,2500,12000"; assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)c, strlen(c), out, sizeof(out), &act, MCU_CMD_CHANNEL_BLE)); }
    assert(strstr(out, "+MCUERROR:5"));

    /* 4. Mode 1 maintenance session entry + START + suggested_vector CRC/INV verification */
    pc_maint_ctx_t maint;
    pc_maint_callbacks_t cb = { test_onraw, test_oncmd, NULL };
    pc_maint_init(&maint);
    pc_maint_set_exit_guard(&maint, test_can_exit, NULL);
    pc_maint_input(&maint, (const uint8_t *)"+++", 3, 1200, 1, &cb);
    pc_maint_poll(&maint, 2300, 1, &cb);
    pc_maint_input(&maint, (const uint8_t *)"AT+MCUCFG=1\r\n", 13, 2400, 1, &cb);
    assert(pc_maint_active(&maint));

    stub_now = 5000U;
    { const char *c = "AT+MCUBAUDPROBE=START,12345678,2500,264001"; assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)c, strlen(c), out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232)); }
    assert(strstr(out, "\"state\":\"ACTIVE\"") && mcu_local_cmd_baud_probe_is_active());

    /* Bad CRC must not increment expected_seq or extend idle deadline */
    rt_tick_t before_idle = s_probe_idle_deadline;
    stub_now = 5200U;
    snprintf(link_cmd, sizeof(link_cmd), "AT+MCULINKCHK=12345678,1,24650D58,%s", vec_hex);
    assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)link_cmd, strlen(link_cmd), out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232));
    assert(strstr(out, "\"ul_ok\":false") && strstr(out, "\"rx_crc\":\"24650D57\""));
    assert(s_probe_expected_seq == 1U && s_probe_idle_deadline == before_idle);

    /* Exact Employee 1 suggested_vector -> inv matches FF..80 and extends deadline */
    snprintf(link_cmd, sizeof(link_cmd), "AT+MCULINKCHK=12345678,1,24650D57,%s", vec_hex);
    assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)link_cmd, strlen(link_cmd), out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232));
    assert(strstr(out, "\"ul_ok\":true") && strstr(out, "\"rx_crc\":\"24650D57\"") && strstr(out, vec_inv));
    assert(s_probe_expected_seq == 2U && s_probe_idle_deadline == 5200U + 2500U);

    /* Refused AT+MCUCFG=0 in active probe keeps Mode 1 PC_MAINT_SESSION alive! */
    pc_maint_input(&maint, (const uint8_t *)"AT+MCUCFG=0\r\n", 13, 5300, 1, &cb);
    assert(strstr(s_resp, "+MCUERROR:6") && pc_maint_active(&maint));

    /* Allowlist allows read-only queries, blocks mutating commands and BLE AT+MCURS232 */
    assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUVER?", 10, out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232));
    assert(strstr(out, "OK"));
    assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCURS232=9600", 16, out, sizeof(out), &act, MCU_CMD_CHANNEL_BLE));
    assert(strstr(out, "+MCUERROR:6"));
    assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+SETWORKMODE=0", 16, out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232));
    assert(strstr(out, "+MCUERROR:6"));

    /* RESTORE from same baud immediately returns IDLE */
    assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUBAUDPROBE=RESTORE,12345678", 32, out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232));
    assert(strstr(out, "\"state\":\"IDLE\"") && mcu_local_cmd_baud_probe_is_idle());

    /* 5. ENTER 256000, stale action guard after idle timeout revert, partial fragment cleanup preserves PC_MAINT_SESSION */
    stub_now = 10000U;
    assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUBAUDPROBE=ENTER,AABBCCDD,256000,2500,12000", 48, out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232));
    assert(strstr(out, "\"state\":\"SWITCHING\"") && act.type == MCU_CMD_ACTION_BAUD_PROBE_ENTER);
    mcu_local_cmd_apply_baud_probe(&act, out, sizeof(out));
    assert(stub_cur_baud == 256000U && mcu_local_cmd_baud_probe_is_active());

    /* Feed partial garbage into maint parser, then advance past 2500ms idle timeout -> auto revert to 19200 while keeping session! */
    pc_maint_input(&maint, (const uint8_t *)"GARBAGE", 7, 10100, 1, &cb);
    stub_now = 12600U;
    mcu_local_cmd_baud_probe_poll();
    pc_maint_discard_partial(&maint, 12600U);
    assert(stub_cur_baud == 19200U && mcu_local_cmd_baud_probe_is_idle());
    assert(pc_maint_active(&maint) && maint.length == 0U);

    /* Late/stale ENTER action must be ignored by txn_seq check */
    mcu_local_cmd_apply_baud_probe(&act, out, sizeof(out));
    assert(stub_cur_baud == 19200U && mcu_local_cmd_baud_probe_is_idle());

    /* Idempotent RESTORE when already IDLE returns ALREADY_IDLE */
    assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUBAUDPROBE=RESTORE,AABBCCDD", 32, out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232));
    assert(strstr(out, "\"reason\":\"ALREADY_IDLE\""));

    /* 6. Revert hardware failure -> REVERT_FAILED -> ABORT resets back to IDLE */
    stub_now = 20000U;
    assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUBAUDPROBE=ENTER,11223344,128000,2500,12000", 48, out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232));
    mcu_local_cmd_apply_baud_probe(&act, out, sizeof(out));
    assert(stub_cur_baud == 128000U);
    stub_reconfig_fail = 1; stub_set_baud_fail = 1;
    stub_now = 22600U;
    mcu_local_cmd_baud_probe_poll();
    assert(s_probe_state == PROBE_REVERT_FAILED);
    stub_reconfig_fail = 0; stub_set_baud_fail = 0;
    assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUBAUDPROBE=ABORT,11223344", 30, out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232));
    mcu_local_cmd_apply_baud_probe(&act, out, sizeof(out));
    assert(stub_cur_baud == 19200U && mcu_local_cmd_baud_probe_is_idle());

    /* 7. P0-06 regressions:
     * (a) ENTER HW reconfig failure with working orig restore cleanly returns to IDLE / SWITCH_REVERTED */
    stub_now = 30000U;
    stub_reconfig_fail = 1; stub_set_baud_fail = 0; stub_cur_baud = 19200U;
    assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUBAUDPROBE=ENTER,DEADBEEF,256000,2500,12000", 48, out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232));
    mcu_local_cmd_apply_baud_probe(&act, out, sizeof(out));
    assert(stub_cur_baud == 19200U && mcu_local_cmd_baud_probe_is_idle());
    assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUBAUDPROBE?", 16, out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232));
    assert(strstr(out, "\"state\":\"IDLE\"") && strstr(out, "\"err\":\"SWITCH_REVERTED\""));
    stub_reconfig_fail = 0;

    /* (b) ENTER HW reconfig failure when orig restore ALSO fails enters PROBE_REVERT_FAILED */
    stub_now = 31000U;
    stub_reconfig_fail = 1; stub_set_baud_fail = 1; stub_cur_baud = 19200U;
    assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUBAUDPROBE=ENTER,FEEDFACE,256000,2500,12000", 48, out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232));
    mcu_local_cmd_apply_baud_probe(&act, out, sizeof(out));
    assert(s_probe_state == PROBE_REVERT_FAILED);
    stub_reconfig_fail = 0; stub_set_baud_fail = 0;
    assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUBAUDPROBE=ABORT,FEEDFACE", 30, out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232));
    mcu_local_cmd_apply_baud_probe(&act, out, sizeof(out));
    assert(mcu_local_cmd_baud_probe_is_idle() && stub_cur_baud == 19200U);

    /* (c) Late ABORT / stale ABORT,<old_sid> while IDLE after baud changed to 115200 executes 0 reconfigs! */
    stub_cur_baud = 115200U;
    stub_set_baud_calls = 0;
    assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUBAUDPROBE=ABORT", 21, out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232));
    assert(act.type == MCU_CMD_ACTION_NONE && strstr(out, "\"reason\":\"ALREADY_IDLE\""));
    assert(stub_cur_baud == 115200U && stub_set_baud_calls == 0);
    assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUBAUDPROBE=ABORT,DEADBEEF", 30, out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232));
    assert(act.type == MCU_CMD_ACTION_NONE && strstr(out, "\"reason\":\"ALREADY_IDLE\""));
    assert(stub_cur_baud == 115200U && stub_set_baud_calls == 0);

    /* (d) Wrong-SID ABORT rejected during ACTIVE probe; TX timeout before reconfig touches 0 hw */
    stub_cur_baud = 19200U;
    stub_now = 40000U;
    assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUBAUDPROBE=ENTER,CAFE0001,128000,2500,12000", 48, out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232));
    mcu_local_cmd_apply_baud_probe(&act, out, sizeof(out));
    assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUBAUDPROBE=ABORT,BAD00000", 30, out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232));
    assert(strstr(out, "+MCUERROR:6") && stub_cur_baud == 128000U);
    assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUBAUDPROBE=ABORT,CAFE0001", 30, out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232));
    mcu_local_cmd_apply_baud_probe(&act, out, sizeof(out));
    assert(mcu_local_cmd_baud_probe_is_idle() && stub_cur_baud == 19200U);

    stub_tx_fail = 1; stub_set_baud_calls = 0; stub_now = 45000U;
    assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUBAUDPROBE=ENTER,12121212,256000,2500,12000", 48, out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232));
    mcu_local_cmd_apply_baud_probe(&act, out, sizeof(out));
    stub_tx_fail = 0;
    assert(stub_set_baud_calls == 0 && mcu_local_cmd_baud_probe_is_idle());
    assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUBAUDPROBE?", 16, out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232));
    assert(strstr(out, "\"err\":\"TX_TIMEOUT\""));

    /* (e) RS232 port-open non-alphanumeric glitch bytes before AT+MCU are stripped, alphanumeric junk rejected */
    {
        const uint8_t glitch_ok[] = "\xFF\x7B" "AT+MCUBAUDPROBE?";
        const uint8_t junk_bad[] = "junkAT+MCUBAUDPROBE?";
        assert(mcu_local_cmd_execute_ex(glitch_ok, sizeof(glitch_ok) - 1U, out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232));
        assert(strstr(out, "+MCUBAUDPROBE:"));
        assert(!mcu_local_cmd_execute_ex(junk_bad, sizeof(junk_bad) - 1U, out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232));
    }

    /* 8. Production pc_rs232 + dev_serial V1 CTRL_CONFIG regressions (P0-06 cases 1 & 2) */
    use_real_hw = 1;

    /* 8a. Close-after-fail reopen #1 fails, reopen #2 at orig 19200 succeeds -> ref=1, rx_callback=1, write=1 */
    hw_inject_mode = 1;
    hw_open_fail_max = 1;
    hw_open_calls = 0;
    hw_callback = 1;
    hw_dev.parent.ref_count = 1;
    hw_dev.config.baud_rate = 19200U;
    stub_cur_baud = 19200U;
    stub_now = 50000U;
    assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUBAUDPROBE=ENTER,01234567,256000,2500,12000", 48, out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232));
    mcu_local_cmd_apply_baud_probe(&act, out, sizeof(out));
    assert(mcu_local_cmd_baud_probe_is_idle() && strcmp(s_probe_err, "SWITCH_REVERTED") == 0);
    assert(hw_dev.parent.ref_count == 1 && hw_callback == 1 && hw_open_calls == 2);
    assert(stub_cur_baud == 19200U && hw_dev.config.baud_rate == 19200U);
    assert(rt_device_write(&hw_dev, 0, "x", 1) == 1);

    /* 8b. Sustained reopen failure leaves device closed -> MUST report PROBE_REVERT_FAILED, reject new ENTER, recover via ABORT */
    hw_inject_mode = 1;
    hw_open_fail_max = 99;
    hw_open_calls = 0;
    stub_now = 60000U;
    assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUBAUDPROBE=ENTER,76543210,256000,2500,12000", 48, out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232));
    mcu_local_cmd_apply_baud_probe(&act, out, sizeof(out));
    assert(s_probe_state == PROBE_REVERT_FAILED && strcmp(s_probe_err, "REVERT_FAIL") == 0);
    assert(hw_dev.parent.ref_count == 0 && hw_callback == 0 && rt_device_write(&hw_dev, 0, "x", 1) == 0);
    assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUBAUDPROBE=ENTER,11112222,115200,2500,12000", 48, out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232));
    assert(strstr(out, "+MCUERROR:6"));
    /* 8b-2. BLE ENTER is rejected (+MCUERROR:6 during PROBE_REVERT_FAILED; +MCUERROR:5 in IDLE), while BLE ABORT rescues PROBE_REVERT_FAILED */
    assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUBAUDPROBE=ENTER,33334444,115200,2500,12000", 48, out, sizeof(out), &act, MCU_CMD_CHANNEL_BLE));
    assert(strstr(out, "+MCUERROR:6"));
    hw_open_fail_max = 0; hw_inject_mode = 0;
    assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUBAUDPROBE=ABORT,76543210", 30, out, sizeof(out), &act, MCU_CMD_CHANNEL_BLE));
    assert((strstr(out, "\"state\":\"RESTORING\"") != NULL) || (s_probe_state == PROBE_IDLE && strstr(out, "+MCUERROR:5") != NULL));
    mcu_local_cmd_baud_probe_poll();
    assert(mcu_local_cmd_baud_probe_is_idle() && hw_dev.parent.ref_count == 1 && hw_callback == 1 && stub_cur_baud == 19200U);
    assert(rt_device_write(&hw_dev, 0, "x", 1) == 1);
    assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUBAUDPROBE=ENTER,33334444,115200,2500,12000", 48, out, sizeof(out), &act, MCU_CMD_CHANNEL_BLE));
    assert(strstr(out, "+MCUERROR:5"));

    /* 8b-3. R4 fault withdrawal + autonomous periodic reopen without any ABORT command */
    hw_inject_mode = 1;
    hw_open_fail_max = 99;
    hw_open_calls = 0;
    stub_now = 80000U;
    assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUBAUDPROBE=ENTER,CAFE1234,256000,2500,12000", 48, out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232));
    mcu_local_cmd_apply_baud_probe(&act, out, sizeof(out));
    assert(s_probe_state == PROBE_REVERT_FAILED && hw_dev.parent.ref_count == 0 && hw_callback == 0);
    stub_now += 1000U;
    mcu_local_cmd_baud_probe_poll(); /* Still failing -> remains PROBE_REVERT_FAILED */
    assert(s_probe_state == PROBE_REVERT_FAILED && hw_dev.parent.ref_count == 0 && hw_callback == 0);
    hw_open_fail_max = 0; hw_inject_mode = 0;
    for (unsigned k = 0; k < 25U; k++) { stub_now += 50U; mcu_local_cmd_baud_probe_poll(); }
    assert(mcu_local_cmd_baud_probe_is_idle() && hw_dev.parent.ref_count == 1 && hw_callback == 1 && stub_cur_baud == 19200U);
    assert(rt_device_write(&hw_dev, 0, "x", 1) == 1);

    /* 8e. R4: poll between RESTORE execute and apply_baud_probe must NOT steal response TX before grace */
    hw_dev.parent.ref_count = 1; hw_callback = 1; stub_cur_baud = 19200U; hw_dev.config.baud_rate = 19200U;
    stub_now = 200000U;
    assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUBAUDPROBE=ENTER,ABCDEF01,256000,2500,12000", 48, out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232));
    mcu_local_cmd_apply_baud_probe(&act, out, sizeof(out));
    assert(stub_cur_baud == 256000U);
    assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUBAUDPROBE=RESTORE,ABCDEF01", 32, out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232));
    assert(act.type == MCU_CMD_ACTION_BAUD_PROBE_RESTORE);
    {
        rt_uint32_t before_tx = _stat_tx_frames;
        mcu_local_cmd_baud_probe_poll(); /* Immediate poll before apply_baud_probe */
        assert(s_probe_state == PROBE_REVERTING && stub_cur_baud == 256000U);
        mcu_local_cmd_apply_baud_probe(&act, out, sizeof(out));
        assert(_stat_tx_frames == before_tx + 1U);
        assert(mcu_local_cmd_baud_probe_is_idle() && stub_cur_baud == 19200U && strcmp(s_probe_err, "NONE") == 0);
    }

    /* 8f. R4: RESTORE tail-drain timeout recovers orig_eff AND preserves RESTORE_TX_DRAIN_TIMEOUT (not NONE) */
    hw_dev.parent.ref_count = 1; hw_callback = 1; stub_cur_baud = 19200U; hw_dev.config.baud_rate = 19200U;
    stub_now = 230000U;
    assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUBAUDPROBE=ENTER,ABCDEF02,256000,2500,12000", 48, out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232));
    mcu_local_cmd_apply_baud_probe(&act, out, sizeof(out));
    assert(stub_cur_baud == 256000U);
    assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUBAUDPROBE=RESTORE,ABCDEF02", 32, out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232));
    hw_drain_timeout = 1;
    mcu_local_cmd_apply_baud_probe(&act, out, sizeof(out));
    hw_drain_timeout = 0;
    assert(mcu_local_cmd_baud_probe_is_idle() && stub_cur_baud == 19200U);
    assert(strcmp(s_probe_err, "RESTORE_TX_DRAIN_TIMEOUT") == 0);

    /* 8c. Expiry inside mdelay(2) while poll runs -> guard aborts 256000, hw never switches, converges to IDLE */
    hw_inject_mode = 2; /* Triggers poll inside rt_thread_mdelay(2) */
    hw_dev.parent.ref_count = 1; hw_callback = 1; stub_cur_baud = 19200U; hw_dev.config.baud_rate = 19200U;
    stub_now = 100000U;
    assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUBAUDPROBE=ENTER,88889999,256000,2500,12000", 48, out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232));
    stub_now += 2499U;
    mcu_local_cmd_apply_baud_probe(&act, out, sizeof(out));
    stub_now += 15000U;
    mcu_local_cmd_baud_probe_poll();
    assert(mcu_local_cmd_baud_probe_is_idle() && strcmp(s_probe_err, "IDLE_TIMEOUT") == 0);
    assert(stub_cur_baud == 19200U && hw_dev.config.baud_rate == 19200U && hw_dev.parent.ref_count == 1 && hw_callback == 1);

    /* 8d. Expiry AFTER guard passed & switch happened (during post-switch flush) -> reverts hw to 19200 before IDLE */
    hw_inject_mode = 3; /* Triggers poll inside post-switch pc_rs232_flush_rx() */
    hw_dev.parent.ref_count = 1; hw_callback = 1; stub_cur_baud = 19200U; hw_dev.config.baud_rate = 19200U;
    stub_now = 150000U;
    assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUBAUDPROBE=ENTER,AAAA5555,256000,2500,12000", 48, out, sizeof(out), &act, MCU_CMD_CHANNEL_RS232));
    stub_now += 2499U;
    mcu_local_cmd_apply_baud_probe(&act, out, sizeof(out));
    stub_now += 15000U;
    mcu_local_cmd_baud_probe_poll();
    assert(mcu_local_cmd_baud_probe_is_idle());
    assert(stub_cur_baud == 19200U && hw_dev.config.baud_rate == 19200U && hw_dev.parent.ref_count == 1 && hw_callback == 1);

    use_real_hw = 0;
    puts("PASS: Step 3a MCU baud-probe/link-check/maint-exit/revert regressions");
    return 0;
}
'''


def slice_block(source, start_marker, end_marker):
    return source[source.index(start_marker):source.index(end_marker)]


def main():
    compiler = os.environ.get("HOST_CC") or shutil.which("gcc")
    if not compiler:
        raise SystemExit("Set HOST_CC to the host GCC executable")
    header = (BSP / "applications/mcu_local_cmd.h").read_text(encoding="utf-8")
    action_types = header[header.index("typedef enum"):header.index("/*\n * Execute")]
    local = (BSP / "applications/mcu_local_cmd.c").read_text(encoding="utf-8")
    probe_decls = slice_block(local, "#define MCU_CONFIRM_NONE", "static void cmd_error")
    cap_fn = slice_block(local, "static rt_bool_t handle_capability", "static const char *persisted_text")
    probe_vars = slice_block(local, "static rt_bool_t s_baud_change_pending", "static rt_bool_t handle_mode")
    baud_fns = slice_block(local, "static rt_bool_t handle_baud(", "static rt_bool_t handle_raw_pack")
    probe_core_fns = slice_block(local, "static rt_bool_t probe_parse_token_u32", "rt_bool_t mcu_local_cmd_execute(")
    stub_fwd = "\n".join([
        "static void mcu_local_cmd_complete_baud(rt_uint32_t b, rt_bool_t r, char *o, rt_size_t s) { (void)b; (void)r; snprintf(o, s, \"OK\"); }",
        "static rt_bool_t handle_mode(const char *c, char *r, rt_size_t n) { (void)c; (void)r; (void)n; return RT_FALSE; }",
        "static rt_bool_t handle_host(const char *c, char *r, rt_size_t n);",
        "static rt_bool_t handle_port(const char *c, char *r, rt_size_t n);",
        "static rt_bool_t handle_baud(const char *c, char *r, rt_size_t n, mcu_cmd_action_t *a);",
        "static rt_bool_t handle_baud_probe(const char *c, char *r, rt_size_t n, mcu_cmd_action_t *a, mcu_cmd_channel_t ch);",
        "static rt_bool_t handle_link_chk(const char *c, char *r, rt_size_t n, mcu_cmd_channel_t ch);",
        "static rt_bool_t handle_control_session(const char *c, char *r, rt_size_t n, mcu_cmd_action_t *a);",
        "static rt_bool_t handle_reboot(const char *c, char *r, rt_size_t n, mcu_cmd_action_t *a);",
    ])
    plain_fns = [
        "cmd_error", "parse_u32", "cmd_is_query", "cmd_set_value", "persisted_text",
        "handle_control_session", "handle_reboot",
    ]
    pc_src = (BSP / "applications/pc_rs232.c").read_text(encoding="utf-8")
    dev_serial = (BSP / "../../../components/drivers/serial/dev_serial.c").read_text(encoding="utf-8")
    cfg_start = dev_serial.index("case RT_DEVICE_CTRL_CONFIG:", dev_serial.index("rt_inline int _serial_poll_tx"))
    cfg_branch = dev_serial[cfg_start:dev_serial.index("            break;", cfg_start)]
    real_hw_glue = "\n".join([
        "#define RT_DEVICE_CTRL_CONFIG 1",
        "#define RT_DEVICE_OFLAG_RDWR 2",
        "#define RT_DEVICE_OFLAG_OPEN 0x008",
        "#define RT_DEVICE_OFLAG_QUARANTINE 0x1000",
        "#define RT_DEVICE_FLAG_INT_RX 4",
        "#define DATA_BITS_8 8",
        "#define STOP_BITS_1 1",
        "#define PARITY_NONE 0",
        "#define RT_SERIAL_CONFIG_DEFAULT {0}",
        "#define _current_baud stub_cur_baud",
        "#define LOG_I(...) ((void)0)",
        "#define LOG_W(...) ((void)0)",
        "#define LOG_E(...) ((void)0)",
        "#define rs232_rx_ind 1",
        "#define rt_device_set_rx_indicate(d, f) (hw_callback = 1)",
        "#define rt_mutex_take(m, t) ((void)(m), (void)(t), 0)",
        "#define rt_mutex_release(m) ((void)(m))",
        "#define pc_rs232_wait_tx_complete(t) ((t) > 0)",
        "static int _inited = 1, _mutex_tx = 0, _mutex_hw_op = 0;",
        "static int hw_callback = 1, hw_inject_mode = 0, hw_open_calls = 0, hw_open_fail_max = 0, hw_drain_timeout = 0;",
        "static rt_uint32_t _last_activity_tick, _stat_tx_frames, _stat_tx_bytes;",
        "struct serial_configure { unsigned baud_rate, data_bits, stop_bits, parity, bufsz; };",
        "struct dev;",
        "struct ops { int (*configure)(struct dev *, struct serial_configure *); };",
        "struct dev { struct { int ref_count; unsigned short open_flag; } parent; unsigned short open_flag; struct serial_configure config; struct ops *ops; };",
        "static int hw_configure(struct dev *s, struct serial_configure *c) { (void)s; return (c->baud_rate == 256000U && hw_inject_mode == 1) ? -RT_ERROR : 0; }",
        "static struct ops hw_driver = { hw_configure };",
        "static struct dev hw_dev = { {1, 0}, 0, {19200U, 8, 1, 0, 0}, &hw_driver }, *_serial_dev = &hw_dev;",
        "static int rt_device_control(struct dev *serial, int cmd, void *args) {",
        "    int ret = 0;",
        "    switch (cmd) {",
        cfg_branch,
        "        break;",
        "    }",
        "    return ret;",
        "}",
        "static int rt_device_close(struct dev *d) { d->parent.ref_count = 0; hw_callback = 0; return 0; }",
        "static int rt_device_open(struct dev *d, int f) { (void)f; hw_open_calls++; if (hw_open_calls <= hw_open_fail_max) return -RT_ERROR; d->parent.ref_count = 1; return 0; }",
        "static size_t rt_device_write(struct dev *d, int p, const void *b, size_t n) { (void)p; (void)b; return d->parent.ref_count ? n : 0; }",
        "static void pc_rs232_flush_rx(void) {",
        "    if (use_real_hw && hw_inject_mode == 3 && stub_cur_baud == 256000U) {",
        "        hw_inject_mode = 0; stub_now += 2U; mcu_local_cmd_baud_probe_poll();",
        "    }",
        "}",
        "static void rt_thread_mdelay(unsigned ms) {",
        "    stub_now += ms;",
        "    if (use_real_hw && hw_inject_mode == 2) { hw_inject_mode = 0; mcu_local_cmd_baud_probe_poll(); }",
        "}",
    ])
    real_locked = pc_src[pc_src.index("static rt_err_t pc_rs232_set_baudrate_locked("):pc_src.index("/**", pc_src.index("static rt_err_t pc_rs232_set_baudrate_locked("))]
    real_guarded = pc_src[pc_src.index("rt_err_t pc_rs232_send_and_reconfig_guarded("):pc_src.index("rt_err_t pc_rs232_send_and_reconfig_ex(")].replace("rt_err_t pc_rs232_send_and_reconfig_guarded(", "static rt_err_t real_send_and_reconfig_guarded(").replace("!pc_rs232_wait_tx_complete(tx_wait_ms > 0U ? tx_wait_ms : 200U)", "(!pc_rs232_wait_tx_complete(tx_wait_ms > 0U ? tx_wait_ms : 200U) || hw_drain_timeout)")
    real_baud_fn = "\nstatic rt_err_t real_set_baudrate_wrap(rt_uint32_t b) { return pc_rs232_set_baudrate_locked(b); }\n"
    code = "\n".join([
        STUBS,
        action_types,
        probe_decls,
        probe_vars,
        stub_fwd,
        *(function(local, name) for name in plain_fns),
        cap_fn,
        baud_fns,
        probe_core_fns,
        real_hw_glue,
        real_locked,
        real_baud_fn,
        real_guarded,
        CASES,
    ])
    maint_c = str(BSP / "applications/pc_maint_core.c")
    with tempfile.TemporaryDirectory(prefix="ntn_baud_probe_") as directory:
        path = Path(directory) / "test.c"
        binary = path.with_suffix(".exe")
        path.write_text(code, encoding="utf-8")
        subprocess.run([compiler, "-std=c99", "-Wall", "-Wextra", "-Werror",
                        "-I", str(BSP / "applications"), str(path), maint_c,
                        "-o", str(binary)], check=True)
        subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    main()
