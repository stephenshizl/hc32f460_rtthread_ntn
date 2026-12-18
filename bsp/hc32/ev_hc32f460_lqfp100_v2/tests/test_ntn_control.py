"""Host regressions for the production NTN control functions (Python + GCC)."""
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

BSP = Path(__file__).resolve().parents[1]


def function(source, name):
    match = re.search(r"(?m)^(?:static\s+)?(?:const\s+)?\w+(?:\s+\*|\s*\*|\s)+" + name +
                      r"\([^;{]*\)\s*\{", source)
    if not match:
        raise AssertionError(f"Missing production function: {name}")
    depth = 1
    pos = match.end()
    while depth:
        depth += (source[pos] == "{") - (source[pos] == "}")
        pos += 1
    return source[match.start():pos]


NTN_FUNCTIONS = [
    "ntn_arm_expected_rdy", "ntn_clear_expected_rdy", "ntn_clear_expected_rdy_if",
    "ntn_handle_rdy_generation_lockfree", "ntn_snapshot_gens",
    "service_on_modem_rdy", "service_set_leo_status", "service_set_state",
    "ntn_command_receive", "ntn_debug_lock_release", "ntn_debug_lock_is_held",
    "ntn_prepare_pc_uart", "at_line_dispatch", "ntn_rx_thread_entry",
    "at_line_reset_locked", "at_line_timeout_entry",
    "at_line_timeout_process", "ntn_exec_cmd_locked", "ntn_command_recover_locked",
    "ntn_exec_cmd_internal", "ntn_exec_cmd_gen2", "ntn_exec_cmd", "ntn_debug_exec_cmd",
    "service_hash_bytes", "service_config_key",
    "service_exec", "service_reboot_profile", "service_ensure_leo_mode1", "ntn_service_is_send_ready", "ntn_at",
    "ntn_power_set_internal", "ntn_power_set_checked",
]
POWER_FUNCTIONS = ["ntn_power_on", "hw_reset_ntn", "hw_ntn_start_mode", "hw_power_ntn_set",
                   "hw_ntn_wakeup_set", "hw_ntn_wakeup_pulse", "power_wakeup_ntn"]

STUBS = r'''
#include <assert.h>
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <setjmp.h>
typedef int rt_bool_t;
typedef int rt_err_t;
typedef size_t rt_size_t;
typedef uint8_t rt_uint8_t;
typedef uint16_t rt_uint16_t;
typedef uint64_t rt_uint64_t;
typedef int32_t rt_int32_t;
typedef uint32_t rt_tick_t;
static void *_at_timeout_timer = NULL;
static void rt_timer_stop(void *t) { (void)t; }
static int _identity_query_active;
static rt_bool_t _upgrade_uart, upgrade_busy, recovery_pending;
static rt_bool_t ntn_upgrade_running(void) { return upgrade_busy; }
static rt_bool_t ntn_upgrade_recovery_pending(void) { return recovery_pending; }
static rt_bool_t ntn_upgrade_pc_active(void) { return 0; }
static void ntn_upgrade_pc_enter(void) {}
static void ntn_upgrade_lock(void) {}
static void ntn_upgrade_unlock(void) {}
static rt_bool_t ntn_upgrade_route_rx(const rt_uint8_t *bytes, rt_size_t length)
{ (void)bytes; (void)length; return _upgrade_uart; }
#define RT_TRUE 1
#define RT_FALSE 0
#define RT_NULL NULL
#define RT_EOK 0
#define RT_ERROR 1
#define RT_ETIMEOUT 2
#define RT_EFULL 3
#define RT_EBUSY 4
#define RT_EINVAL 5
#define RT_EIO 6
#define RT_WAITING_FOREVER -1
#define RT_UNUSED(x) (void)(x)
#define LOG_I(...) ((void)0)
#define LOG_W(...) ((void)0)
#define rt_strcmp strcmp
#define rt_strncmp strncmp
#define rt_strstr strstr
#define rt_strlen strlen
#define rt_memcpy memcpy
#define rt_kprintf printf
#define rt_snprintf snprintf
#define NTN_RESP_BUF_MAX_SZ 1536
#define NTN_AT_INTERBYTE_MS 2000U
#define NTN_BOOT_PIN 0
#define NTN_WAKEUP_PIN 1
#define NTN_RST_PIN 2
#define NTN_PWR_EN_PIN 3
#define PA_PWREN_PIN 4
#define RNSS_PWR_EN_PIN 5
#define BT_PWR_EN_PIN 6
#define PIN_LOW 0
#define PIN_HIGH 1
#define PIN_MODE_OUTPUT 1
#define PARAM_MODE_AT_PASSTHROUGH 0
#define PARAM_MODE_RAW_UPLINK 1
#define PARAM_TRANSFER_RAW 0
#define PARAM_SAVE_RAM_ONLY 0
#define PARAM_SAVE_REQUIRED 1
#define PARAM_SAVE_BEST_EFFORT 2
#define PARAM_APPLIED_VOLATILE 1
typedef int param_save_policy_t;
typedef int rt_base_t;
#define RT_ENOSYS 7
#define RT_TICK_PER_SECOND 1000U
#define NTN_STAGE_SECTOR_SIZE 0x1000UL
#define rt_memset memset
#define rt_memcmp memcmp
static int _mutex_cmd, _mutex_resp, _mutex_at_line, _service_lock;
enum { NTN_REG_UNKNOWN = 0 };
typedef enum { NTN_SERVICE_DISABLED = 0, NTN_SERVICE_PROBING = 2, NTN_SERVICE_READY = 5, NTN_SERVICE_BACKOFF = 6, NTN_SERVICE_WAIT_GNSS = 7 } ntn_service_state_t;
typedef enum {
    NTN_LEO_UNCHECKED = 0,
    NTN_LEO_VERIFYING,
    NTN_LEO_READY,
    NTN_LEO_REBOOTING,
    NTN_LEO_FAILED
} ntn_leo_state_t;
typedef enum {
    NTN_RDY_NONE = 0,
    NTN_RDY_POWER_ON,
    NTN_RDY_LEO_MKRB,
    NTN_RDY_PROFILE_MKRB
} ntn_rdy_reason_t;
static struct {
    int send_ready, reg_status, state, last_error;
    ntn_leo_state_t leo_state;
    rt_int32_t leo_error;
    rt_uint32_t boot_gen;
} _service_status;
static rt_uint8_t _service_fail_count;
static rt_tick_t _service_next_retry;
static volatile rt_uint32_t _ntn_boot_gen = 1U;
static volatile ntn_rdy_reason_t _ntn_expect_rdy_reason = NTN_RDY_NONE;
static volatile rt_tick_t _ntn_expect_rdy_deadline = 0U;
static volatile rt_uint32_t _service_leo_confirmed_gen = 0U;
static volatile rt_uint32_t _service_ready_boot_gen = 0U;
static volatile rt_uint32_t _service_ready_pwr_gen = 0U;
static volatile rt_uint32_t _service_ready_cfg_key = 0U;
static volatile rt_bool_t _service_send_ready_flag = RT_FALSE;
static enum { NTN_PROFILE_DIRTY = 0, NTN_PROFILE_VERIFY = 1 } _ntn_profile_state = NTN_PROFILE_DIRTY;
static rt_uint32_t _service_active_gen = 0U;
static rt_uint32_t _service_active_boot_gen = 1U;
static rt_err_t ntn_exec_cmd_gen2(const char *, char *, rt_size_t, rt_uint32_t, rt_bool_t, rt_uint32_t, rt_bool_t, rt_uint32_t);
struct semaphore { int count; };
static struct semaphore _sem_resp, _sem_rx, _sem_awake;
static struct { unsigned at_cmds_sent, at_cmds_ok, at_cmds_err, rx_bytes, bridge_ntn_to_pc; } _stats;
static rt_bool_t _inited = RT_TRUE, _cmd_waiting, _cmd_final_received;
static rt_uint32_t _ntn_boot_count;
static rt_bool_t _cmd_resp_truncated, _cmd_expect_reboot, _result_line_overflow;
static rt_bool_t _cmd_recovery_required, _pc_command_active, _at_discarding;
static rt_bool_t _at_timeout_pending, _ntn_power_state = RT_TRUE, _bt_power_state = RT_TRUE, _rnss_power_state = RT_TRUE;
static rt_bool_t _debug_locked;
static rt_uint32_t _ntn_power_gen;
static int bt_pwr_calls, gps_pwr_calls, ntn_pwr_calls;
static rt_bool_t hw_power_ntn_get(void) { return _ntn_power_state; }
static rt_bool_t hw_power_bt_get(void) { return _bt_power_state; }
static rt_bool_t hw_power_rnss_get(void) { return _rnss_power_state; }
static void hw_power_bt_set(rt_bool_t on) { bt_pwr_calls++; _bt_power_state = on; }
static int hw_ntn_status_get(void) { return _ntn_power_state; }
static rt_err_t gnss_power_set(rt_bool_t on) { gps_pwr_calls++; _rnss_power_state = on; return RT_EOK; }
static rt_err_t ntn_power_set_checked(rt_bool_t on);
void hw_power_ntn_set(rt_bool_t on);
typedef struct {
    rt_bool_t sfud_ready, fal_ready, size_known;
    char chip_name[32];
    rt_uint8_t mf_id, type_id, cap_id;
    rt_uint32_t size_bytes, sector_bytes;
} app_flash_info_t;
static app_flash_info_t stub_flash_info = { 1, 1, 1, "BY25Q64ES", 0x68, 0x40, 0x17, 8388608U, 4096U };
static void app_flash_get_info(app_flash_info_t *info) { *info = stub_flash_info; }
typedef struct {
    rt_bool_t ok;
    rt_bool_t neighbor64_ok;
    const char *stage;
    rt_uint32_t part_offset, phys_addr, verify_bytes, blank_bytes, elapsed_ms;
    rt_int32_t err_code;
} app_flash_rw_test_t;
struct fal_partition { const char *name; const char *flash_name; long offset; size_t len; };
static struct fal_partition stub_spare_part = { "ntn_spare", "norflash0", 0x519000L, 0x2E7000U };
static rt_uint8_t stub_spare_top_sector[4096];
static rt_uint8_t stub_neighbor64[64];
static int stub_flash_wp_fault, stub_spare_missing, stub_geometry_bad, stub_erase_calls, stub_write_calls;
static volatile rt_bool_t s_flash_op_busy = RT_FALSE;
static rt_bool_t s_last_test_ran = RT_FALSE;
static app_flash_rw_test_t s_last_test_result;
static char s_factory_round[24];
static rt_base_t rt_hw_interrupt_disable(void) { return 0; }
static void rt_hw_interrupt_enable(rt_base_t l) { (void)l; }
static rt_bool_t flash_spare_contract_ok(const struct fal_partition *part) {
    return (part != NULL && !stub_geometry_bad &&
            part->offset == 0x519000L && part->len == 0x2E7000U &&
            strcmp(part->flash_name, "norflash0") == 0) ? RT_TRUE : RT_FALSE;
}
static const struct fal_partition *app_flash_get_partition(const char *name) {
    if (!stub_spare_missing && strcmp(name, "ntn_spare") == 0) return &stub_spare_part;
    return NULL;
}
static int fal_partition_erase(const struct fal_partition *p, long addr, size_t size) {
    assert(p == &stub_spare_part && addr == 0x2E6000L && size == 4096U);
    stub_erase_calls++;
    if (stub_flash_wp_fault == 1) return 0; /* Simulate WP pin stuck low: erase is a no-op */
    memset(stub_spare_top_sector, 0xFF, sizeof(stub_spare_top_sector));
    if (stub_flash_wp_fault == 3 && stub_erase_calls >= 2) {
        stub_spare_top_sector[4095] = 0x7FU; /* Simulate tail byte 4095 failing cleanup erase */
    }
    if (stub_flash_wp_fault == 4 && stub_erase_calls >= 2) {
        stub_neighbor64[63] ^= 0x01U; /* Simulate neighbor 64B disturbance */
    }
    return (int)size;
}
static int fal_partition_write(const struct fal_partition *p, long addr, const rt_uint8_t *buf, size_t size) {
    assert(p == &stub_spare_part && addr == 0x2E6000L && size <= 4096U);
    stub_write_calls++;
    if (stub_flash_wp_fault == 2) return (int)size; /* Simulate program ignored due to WP */
    for (size_t i = 0; i < size; i++) stub_spare_top_sector[i] &= buf[i];
    return (int)size;
}
static int fal_partition_read(const struct fal_partition *p, long addr, rt_uint8_t *buf, size_t size) {
    assert(p == &stub_spare_part);
    if (addr == (0x2E6000L - 64L)) {
        assert(size == 64U);
        memcpy(buf, stub_neighbor64, 64U);
        return 64;
    }
    assert(addr >= 0x2E6000L && (size_t)(addr - 0x2E6000L) + size <= 4096U);
    memcpy(buf, stub_spare_top_sector + (addr - 0x2E6000L), size);
    return (int)size;
}
rt_bool_t app_flash_op_try_acquire(void);
void app_flash_op_release(void);
rt_bool_t app_flash_op_is_busy(void);
void app_flash_get_last_test(app_flash_rw_test_t *out, rt_bool_t *out_ran);
rt_err_t app_flash_test_spare_top64(app_flash_rw_test_t *out);
typedef struct {
    rt_uint8_t work_mode;
    rt_uint8_t transfer_mode;
    rt_uint16_t remote_port;
    rt_uint16_t local_port;
    rt_uint8_t rx_mode;
    rt_uint8_t dns_mode;
    rt_uint32_t revision;
    char host[64];
    char dns_primary[64];
    char dns_secondary[64];
} param_config_t;
static rt_uint8_t stub_work_mode = PARAM_MODE_AT_PASSTHROUGH;
static rt_uint8_t stub_transfer_mode = PARAM_TRANSFER_RAW;
static rt_uint16_t stub_remote_port = 9000U;
static char stub_host[64] = "1.2.3.4";
static rt_uint8_t stub_boot_mode = PARAM_MODE_AT_PASSTHROUGH;
static rt_bool_t stub_persisted = RT_TRUE, stub_flash_valid = RT_TRUE;
static int stub_save_fail;
static rt_uint32_t stub_param_rev = 1U;
static int stub_reconnect_calls;
static void param_get_snapshot(param_config_t *cfg) {
    memset(cfg, 0, sizeof(*cfg));
    cfg->work_mode = stub_work_mode;
    cfg->transfer_mode = stub_transfer_mode;
    cfg->remote_port = stub_remote_port;
    snprintf(cfg->host, sizeof(cfg->host), "%s", stub_host);
    cfg->revision = stub_param_rev;
}
static rt_bool_t param_has_persisted_config(void) { return stub_persisted; }
static void param_get_boot_work_mode(rt_uint8_t *out_mode, rt_bool_t *out_valid) {
    if (out_mode) *out_mode = stub_boot_mode;
    if (out_valid) *out_valid = stub_flash_valid;
}
static rt_err_t param_set_work_mode(rt_uint8_t mode, int policy) {
    stub_work_mode = mode;
    if (policy == PARAM_SAVE_RAM_ONLY) { stub_persisted = RT_FALSE; return RT_EOK; }
    if (stub_save_fail) { stub_persisted = RT_FALSE; return PARAM_APPLIED_VOLATILE; }
    stub_boot_mode = mode; stub_persisted = RT_TRUE; stub_flash_valid = RT_TRUE; stub_param_rev++;
    return RT_EOK;
}
static void ntn_service_request_reconnect(void) { stub_reconnect_calls++; }
void ntn_bridge_set(rt_bool_t enable);
static rt_bool_t _modem_sleeping, _debug_locked, _bridge_active = 1;
static rt_tick_t _debug_lock_deadline, _pc_command_deadline;
static void (*_raw_rx_handler)(const rt_uint8_t *, rt_size_t, rt_bool_t);
static void *_ntn_dev = (void *)1;
static char *_cur_resp_buf, _result_line[64];
static rt_size_t _cur_resp_sz, _cur_resp_idx, _result_line_len, _at_line_len;
static rt_tick_t _at_line_start_tick, _at_last_byte_tick, now, late_at;
static rt_err_t _cmd_status;
static int isr, reply, sent_commands, late_pending, pc_writes, reset_writes;
static int pins[8], writes[16], write_count, boot_at_reset;
static unsigned write_times[16];
static int wake_response, reject_cmd_lock, rx_test;
static char uart_tx[2048], pc_rx[2048], last_pc_error[128], _local_response[2048];
static size_t uart_tx_len, pc_rx_len, rx_pos;
static const char *rx_source;
static jmp_buf rx_done;
/* Production action types are inserted before this stub block. */
static int cpu_resets, rtt_reset;
static char s_command[384], s_local_response[2048];
#define CTRL2_TYPE_LOCAL_FINAL 1
static rt_bool_t handle_reboot(const char *, char *, rt_size_t, mcu_cmd_action_t *);
static rt_bool_t handle_round_token(const char *, char *, rt_size_t, mcu_cmd_channel_t);
static rt_bool_t handle_mode(const char *, char *, rt_size_t);
static rt_bool_t handle_flash_info(const char *, char *, rt_size_t);
static rt_bool_t handle_flash_test(const char *, char *, rt_size_t, mcu_cmd_channel_t);
static rt_bool_t handle_module_power(const char *, char *, rt_size_t, mcu_cmd_channel_t);
static rt_bool_t gnss_extract_query_reply(const char *, const char *, char *, rt_size_t);
rt_bool_t gnss_parse_cfgsys_probe_resp(const char *, char *, rt_size_t);
void mcu_local_cmd_apply_reboot(const mcu_cmd_action_t *);
static int mcu_local_cmd_execute_ex(const rt_uint8_t *s, rt_size_t n, char *r,
                                    rt_size_t size, mcu_cmd_action_t *action,
                                    mcu_cmd_channel_t channel) {
    char command[384];
    if (n >= sizeof(command)) return 0;
    memcpy(command, s, n); command[n] = 0;
    action->type = MCU_CMD_ACTION_NONE;
    return handle_reboot(command, r, size, action) ||
           handle_round_token(command, r, size, channel) ||
           handle_mode(command, r, size) ||
           handle_flash_info(command, r, size) ||
           handle_flash_test(command, r, size, channel) ||
           handle_module_power(command, r, size, channel);
}
static int mcu_local_cmd_execute(const rt_uint8_t *s, rt_size_t n, char *r,
                                rt_size_t size, mcu_cmd_action_t *action) {
    return mcu_local_cmd_execute_ex(s, n, r, size, action, MCU_CMD_CHANNEL_RS232);
}
static void mcu_local_cmd_complete_baud(rt_uint32_t baud, rt_bool_t ready, char *out, rt_size_t size)
{ (void)baud; (void)ready; (void)out; (void)size; }
static rt_bool_t mcu_local_cmd_baud_probe_is_idle(void) { return RT_TRUE; }
static void mcu_local_cmd_apply_baud_probe(const mcu_cmd_action_t *action, char *response, rt_size_t size)
{ (void)action; (void)response; (void)size; }
static rt_bool_t s_maint_allow_exit;
static void rt_hw_cpu_reset(void) {
    assert(!isr && now == 500);
    if (!rtt_reset) {
        assert(pc_writes == 1);
        assert(strstr(last_pc_error, "REBOOTING") && strstr(last_pc_error, "OK"));
    }
    cpu_resets++;
}
static void local_action_apply(const mcu_cmd_action_t *action) { (void)action; }
static void at_line_timeout_process(void);
void hw_ntn_wakeup_set(rt_bool_t);
void hw_ntn_wakeup_pulse(rt_uint32_t, rt_bool_t);
static void ntn_command_receive(const rt_uint8_t *, rt_size_t);
static void feed(const char *s) { ntn_command_receive((const rt_uint8_t *)s, strlen(s)); }
static rt_tick_t rt_tick_get(void) { return now; }
static rt_tick_t rt_tick_from_millisecond(rt_uint32_t ms) { return ms; }
static int rt_mutex_take(void *m, int timeout) {
    (void)timeout; assert(!isr);
    return (m == &_mutex_cmd && reject_cmd_lock) ? -RT_EBUSY : 0;
}
static void rt_mutex_release(void *m) { (void)m; assert(!isr); }
static void rt_sem_release(struct semaphore *s) { s->count++; }
static int rt_sem_trytake(struct semaphore *s) {
    if (!s->count) return -RT_ETIMEOUT;
    s->count--; return 0;
}
static int rt_sem_take(struct semaphore *s, rt_tick_t timeout) {
    if (rx_test && s == &_sem_rx) longjmp(rx_done, 1);
    if (s == &_sem_awake) {
        if (wake_response) { now += 700; feed("\r\nEXIT DEEPSLEEP\r\n"); }
        if (s->count) { s->count--; return 0; }
        now += timeout; return -RT_ETIMEOUT;
    }
    if (reply == 1) feed("\r\nOK\r\n");
    if (reply == 2) feed("\r\nBOOK\r\n");
    if (reply == 3) feed("\r\n+CME ERROR: 10\r\n");
    if (reply == 4) feed("\r\nREBOOTING\r\n");
    if (reply == 5) feed("\r\nManufacturer:Mlink-tech Corporation\r\nModel:MS150\r\nVersion:V00_R005_CA033\r\nIMEI:862130042600001\r\nAdditional modem information\r\nOK\r\n");
    if (reply == 6) { now += 20; feed("\r\nRDY\r\n"); }
    if (s->count) { s->count--; return 0; }
    now += timeout; return -RT_ETIMEOUT;
}
static void rt_thread_mdelay(unsigned ms) {
    assert(!isr); now += ms;
    if (late_pending && now >= late_at) { late_pending = 0; feed("\r\nOK\r\n"); }
}
static rt_size_t ntn_uart_write(const void *data, rt_size_t len) {
    assert(uart_tx_len + len < sizeof(uart_tx));
    memcpy(uart_tx + uart_tx_len, data, len); uart_tx_len += len;
    uart_tx[uart_tx_len] = 0;
    if (len > 1) sent_commands++;
    return len;
}
static void pc_rs232_send_str(const char *s) {
    assert(!isr); pc_writes++;
    snprintf(last_pc_error, sizeof(last_pc_error), "%s", s);
}
static void ctrl2_send_text(rt_uint8_t type, rt_uint16_t request_id, const char *text) {
    assert(type == CTRL2_TYPE_LOCAL_FINAL && request_id == 1);
    pc_rs232_send_str(text); /* Capture the final response before CPU reset. */
}
static void ctrl2_apply_baud(rt_uint16_t id, const mcu_cmd_action_t *action) {
    (void)id; (void)action; assert(0);
}
static void pc_rs232_send(const void *data, rt_size_t len) {
    assert(pc_rx_len + len < sizeof(pc_rx));
    memcpy(pc_rx + pc_rx_len, data, len); pc_rx_len += len; pc_rx[pc_rx_len] = 0;
}
static rt_size_t rt_device_read(void *dev, int pos, void *data, rt_size_t count) {
    size_t remaining = strlen(rx_source) - rx_pos;
    (void)dev; (void)pos;
    if (remaining > count) remaining = count;
    memcpy(data, rx_source + rx_pos, remaining); rx_pos += remaining;
    return remaining;
}
static void ntn_rx_line_feed(rt_uint8_t ch) { (void)ch; }
static int param_get_work_mode(void) { return stub_work_mode; }
static void task_wdt_heartbeat_by_name(const char *name) { (void)name; }
static void rt_pin_mode(int pin, int mode) { (void)pin; (void)mode; assert(!isr); }
static void rt_pin_write(int pin, int level) {
    pins[pin] = level;
    if (pin == NTN_RST_PIN) { reset_writes++; boot_at_reset = pins[NTN_BOOT_PIN]; }
    if (pin == NTN_WAKEUP_PIN) {
        assert(write_count < 16);
        writes[write_count] = level; write_times[write_count++] = now;
    }
}
static int rt_pin_read(int pin) { return pins[pin]; }
static void reset_state(void) {
    _cmd_waiting = _cmd_final_received = _cmd_resp_truncated = _cmd_expect_reboot = 0;
    _cmd_recovery_required = _pc_command_active = _result_line_overflow = 0;
    _cur_resp_buf = NULL; _cur_resp_sz = _cur_resp_idx = _result_line_len = 0;
    _sem_resp.count = _sem_rx.count = 0;
    _sem_awake.count = _modem_sleeping = _debug_locked = 0;
    _pc_command_deadline = _debug_lock_deadline = 0;
    now = reply = sent_commands = late_pending = pc_writes = 0;
    write_count = reset_writes = 0;
    cpu_resets = rtt_reset = 0;
    wake_response = reject_cmd_lock = rx_test = 0;
    _upgrade_uart = upgrade_busy = recovery_pending = 0;
    _ntn_power_state = _bt_power_state = _rnss_power_state = 1;
    bt_pwr_calls = gps_pwr_calls = ntn_pwr_calls = 0;
    _service_next_retry = 0; _service_fail_count = 0;
    memset(&_service_status, 0, sizeof(_service_status));
    uart_tx_len = pc_rx_len = rx_pos = 0;
    uart_tx[0] = pc_rx[0] = last_pc_error[0] = 0;
}
'''

CASES = r'''
int main(void) {
    char response[80];
    /* Both PC modes acknowledge before delay/reset; nothing reaches MS150. */
    reset_state();
    at_line_dispatch((const rt_uint8_t *)"AT+MCUREBOOT", 12);
    assert(cpu_resets == 1 && now == 500 && sent_commands == 0);
    reset_state();
    maint_local_command(NULL, (const uint8_t *)"AT+MCUREBOOT", 12);
    assert(cpu_resets == 1 && now == 500 && sent_commands == 0);
    reset_state();
    ctrl2_handle_local(1, (const rt_uint8_t *)"AT+MCUREBOOT\r\n", 14);
    assert(cpu_resets == 1 && now == 500 && sent_commands == 0);
    reset_state();
    ctrl2_handle_local(1, (const rt_uint8_t *)"AT+MCUREBOOT\r", 13);
    assert(cpu_resets == 0 && strstr(last_pc_error, "MCUERROR:1"));
    reset_state(); rtt_reset = 1;
    assert(sys_reboot(2, NULL) == -RT_EINVAL && cpu_resets == 0 && now == 0);
    assert(sys_reboot(1, NULL) == RT_EOK && cpu_resets == 1 && now == 500);
    reset_state(); {
        mcu_cmd_action_t action = { .type = MCU_CMD_ACTION_NONE };
        assert(!handle_reboot("AT+MCUREBOOT?", response, sizeof(response), &action));
        assert(!handle_reboot("AT+MCUREBOOT=1", response, sizeof(response), &action));
        mcu_local_cmd_apply_reboot(&action);
        mcu_local_cmd_apply_reboot(NULL);
        assert(cpu_resets == 0 && now == 0);
    }
    reset_state(); reply = 1;
    assert(ntn_exec_cmd("AT", response, sizeof(response), 3000) == RT_EOK);
    assert(strstr(response, "OK") && sent_commands == 1);

    /* Automatic and Bluetooth AT clients must wake a sleeping modem before TX. */
    reset_state(); feed("\r\nENTER DEEPSLEEP\r\n"); wake_response = 1; reply = 1;
    assert(ntn_exec_cmd("ATI", response, sizeof(response), 3000) == RT_EOK);
    if (_modem_sleeping || sent_commands != 1 || pins[NTN_WAKEUP_PIN] != PIN_LOW) { fprintf(stderr, "FAIL: automatic client did not wake modem before TX\n"); return 42; }
    reset_state(); feed("\r\nENTER DEEPSLEEP\r\n"); wake_response = 1; reply = 1; _debug_locked = 1; _debug_lock_deadline = 60000;
    assert(ntn_exec_cmd_internal("ATI", response, sizeof(response), 3000, RT_TRUE, RT_FALSE, 0U, RT_FALSE, 0U) == RT_EOK);
    if (_modem_sleeping || sent_commands != 1 || strcmp(uart_tx, "ATI\r")) { fprintf(stderr, "FAIL: debug client did not wake modem before TX\n"); return 42; }
    /* Unknown-result protection still forbids a new wake/probe/command. */
    reset_state(); _cmd_recovery_required = 1; _modem_sleeping = 1; _debug_locked = 1; _debug_lock_deadline = 60000;
    assert(ntn_exec_cmd_internal("ATI", response, sizeof(response), 3000, RT_TRUE, RT_FALSE, 0U, RT_FALSE, 0U) == -RT_ETIMEOUT);
    assert(sent_commands == 0 && write_count == 0);

    /* Streaming debug callers must preserve a long response's terminal OK. */
    reset_state(); reply = 5; _debug_locked = 1; _debug_lock_deadline = 60000;
    assert(ntn_debug_exec_cmd("ATI", NULL, 0, 3000) == RT_EOK);
    assert(_cmd_final_received && !_cmd_resp_truncated);

    /* A payload ending in OK is not a terminal result. */
    reset_state(); reply = 2;
    assert(ntn_exec_cmd("ATI", response, sizeof(response), 3000) == -RT_ETIMEOUT);
    assert(_cmd_recovery_required);
    /* No new command is put on the wire while the previous result is unknown. */
    reply = 1; strcpy(response, "stale banner");
    assert(ntn_exec_cmd("ATI", response, sizeof(response), 3000) == -RT_ETIMEOUT);
    assert(response[0] == 0 && sent_commands == 1);

    /* A delayed final result drains the old transaction before the next TX. */
    late_pending = 1; late_at = now + 400;
    assert(ntn_exec_cmd("ATI", response, sizeof(response), 3000) == RT_EOK);
    assert(!late_pending && sent_commands == 2 && !_cmd_recovery_required);

    reset_state(); reply = 3;
    assert(ntn_exec_cmd("AT", response, sizeof(response), 3000) == -RT_ERROR);
    assert(!_cmd_recovery_required);
    reset_state(); reply = 1;
    assert(ntn_exec_cmd("AT", NULL, 0, 3000) == RT_EOK);
    assert(ntn_exec_cmd("AT", response, 2, 3000) == -RT_EFULL);
    assert(!_cmd_recovery_required);

    /* Terminal lines may be split across arbitrary UART chunks. */
    reset_state(); _cmd_waiting = 1; _cur_resp_buf = response; _cur_resp_sz = sizeof(response);
    feed("\r\nO"); assert(!_cmd_final_received);
    feed("K\r\n"); assert(_cmd_final_received && _cmd_status == RT_EOK);
    reset_state(); feed("EXIT DEEPSLEEP\r\n"); assert(!_cmd_final_received);
    reset_state(); _cmd_recovery_required = 1;
    feed("RDY\r\n");
    assert(!_cmd_final_received && !_cmd_recovery_required && _ntn_boot_count == 1U);
    reset_state(); _cmd_waiting = 1;
    feed("RDY\r\n");
    /* Unexpected RDY during ordinary AT wait now aborts immediately with -RT_EIO (N01/V1.2). */
    assert(_cmd_final_received && _cmd_status == -RT_EIO && !_cmd_waiting && _ntn_boot_count == 2U);
    reset_state(); reply = 4;
    assert(ntn_exec_cmd("AT+MKRB", response, sizeof(response), 3000) == RT_EOK);

    /* Side-effecting shell commands must not be transmitted twice on timeout. */
    reset_state(); { char *args[] = {"ntn_at", "AT+MKUDPSEND=1,01,0"}; ntn_at(2, args); }
    assert(sent_commands == 1);
    reset_state(); _pc_command_active = 1; _pc_command_deadline = 60000;
    assert(ntn_exec_cmd("ATI", response, sizeof(response), 3000) == -RT_EBUSY);
    assert(sent_commands == 0);

    /* PC manual retries are not blocked by its own unfinished transaction. */
    reset_state();
    at_line_dispatch((const rt_uint8_t *)"AT+CGMI", 7);
    assert(_pc_command_active && sent_commands == 1 && pc_writes == 0);
    at_line_dispatch((const rt_uint8_t *)"AT+CGMI", 7);
    assert(sent_commands == 2 && pc_writes == 0);
    assert(!strcmp(uart_tx, "AT+CGMI\rAT+CGMI\r"));
    now = 60001;
    assert(!ntn_debug_lock_is_held() && !_cmd_recovery_required);
    at_line_dispatch((const rt_uint8_t *)"AT+CGMI", 7);
    assert(sent_commands == 3 && pc_writes == 0);

    /* Reproduce ENTER DEEPSLEEP -> PC TX -> EXIT -> PC manual retry. */
    reset_state(); feed("\r\nENTER DEEPSLEEP\r\n");
    assert(_modem_sleeping);
    wake_response = 1;
    at_line_dispatch((const rt_uint8_t *)"AT+CGMI", 7);
    assert(!_modem_sleeping && now >= 700 && pins[NTN_WAKEUP_PIN] == PIN_LOW);
    assert(sent_commands == 1 && pc_writes == 0 && !strcmp(uart_tx, "AT+CGMI\r"));
    feed("\r\nEXIT DEEPSLEEP\r\n");
    at_line_dispatch((const rt_uint8_t *)"AT+CGMI", 7);
    assert(sent_commands == 2 && pc_writes == 0);

    /* Missing ready URC does not permanently reject the user's next attempt. */
    reset_state(); feed("\r\nENTER DEEPSLEEP\r\n");
    at_line_dispatch((const rt_uint8_t *)"AT+CGMI", 7);
    assert(sent_commands == 1 && pc_writes == 0);
    feed("\r\nRDY\r\n"); assert(!_pc_command_active && !_modem_sleeping);

    /* Genuine other-client ownership still returns BUSY to PC. */
    reset_state(); reject_cmd_lock = 1;
    at_line_dispatch((const rt_uint8_t *)"AT+CGMI", 7);
    assert(sent_commands == 0 && strstr(last_pc_error, "+MCUERROR:6"));

    /* Exercise the actual RX loop: modem URCs and responses stay byte-exact on PC. */
    reset_state(); rx_source = "\r\nCopyright (c) 2025 MLINK.\r\nRDY\r\nENTER DEEPSLEEP\r\nEXIT DEEPSLEEP\r\nAT+CGMI\r\nMlink-tech Corporation\r\nOK\r\n";
    rx_test = 1;
    if (setjmp(rx_done) == 0) ntn_rx_thread_entry(NULL);
    rx_test = 0;
    assert(pc_rx_len == strlen(rx_source) && !memcmp(pc_rx, rx_source, pc_rx_len));

    /* Hard timer callback must never take a mutex or write to a UART. */
    reset_state(); _at_line_len = 3; _at_last_byte_tick = 0; now = 2000;
    isr = 1; at_line_timeout_entry(NULL); isr = 0;
    assert(_at_timeout_pending && _sem_rx.count == 1 && pc_writes == 0);
    at_line_timeout_process(); assert(_at_line_len == 0 && pc_writes == 1);
    _at_line_len = 4; _at_last_byte_tick = now; _at_timeout_pending = 1;
    at_line_timeout_process(); assert(_at_line_len == 4 && pc_writes == 1);

    reset_state(); pins[NTN_WAKEUP_PIN] = PIN_LOW;
    hw_ntn_wakeup_pulse(200, RT_TRUE);
    assert(write_count == 3 && writes[0] == 1 && writes[1] == 0 && writes[2] == 1);
    assert(write_times[1] - write_times[0] == 10 && write_times[2] - write_times[1] == 200);
    reset_state(); pins[NTN_WAKEUP_PIN] = PIN_HIGH;
    hw_ntn_wakeup_pulse(200, RT_FALSE);
    assert(write_count == 3 && writes[0] == 0 && writes[1] == 1 && writes[2] == 0);
    reset_state(); _ntn_power_state = 1;
    hw_power_ntn_set(1); assert(reset_writes == 0 && pins[NTN_WAKEUP_PIN] == 0);
    hw_ntn_start_mode(1); assert(reset_writes == 2 && boot_at_reset == PIN_HIGH);
    hw_ntn_start_mode(0); assert(reset_writes == 4 && boot_at_reset == PIN_LOW);
    reset_state(); { char *args[] = {"power_wakeup_ntn", "pulse_low", "-1"};
        assert(power_wakeup_ntn(3, args) == -RT_EINVAL && write_count == 0); }

    /* New AT+MCUFLASH and AT+MCUPWR regressions (mode 0, mode 1, BLE, strict state, off passthrough). */
    reset_state();
    {
        char big_resp[512];
        mcu_cmd_action_t act;
        const char *mods[] = {"BT", "GPS", "NTN"};
        const char *bad_cmds[] = {"AT+MCUPWR=BT,00", "AT+MCUPWR=NTN, 0", "AT+MCUPWR=GPS,-0", "AT+MCUPWR=WIFI,1"};
        assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUFLASH?", strlen("AT+MCUFLASH?"), big_resp, sizeof(big_resp), &act, MCU_CMD_CHANNEL_RS232));
        assert(strstr(big_resp, "\"jedec\":\"684017\"") && strstr(big_resp, "\"size_bytes\":8388608"));
        assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUPWR?", strlen("AT+MCUPWR?"), big_resp, sizeof(big_resp), &act, MCU_CMD_CHANNEL_BLE));
        assert(strstr(big_resp, "\"bt\":1,\"gps\":1,\"ntn\":1"));
        /* R04: BLE rejects all 3 modules for both 0 and 1 with +MCUERROR:5 and ERROR, zero side effects; RS232 accepts all. */
        for (int m = 0; m < 3; m++) {
            for (int st = 0; st <= 1; st++) {
                char cmd[32];
                snprintf(cmd, sizeof(cmd), "AT+MCUPWR=%s,%d", mods[m], st);
                int prev_bt = bt_pwr_calls, prev_gps = gps_pwr_calls, prev_ntn = ntn_pwr_calls;
                rt_bool_t exp_bt = _bt_power_state, exp_gps = _rnss_power_state, exp_ntn = _ntn_power_state;
                assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)cmd, strlen(cmd), big_resp, sizeof(big_resp), &act, MCU_CMD_CHANNEL_BLE));
                assert(strstr(big_resp, "+MCUERROR:5") && strstr(big_resp, "\r\nERROR\r\n"));
                assert(_bt_power_state == exp_bt && _rnss_power_state == exp_gps && _ntn_power_state == exp_ntn);
                assert(bt_pwr_calls == prev_bt && gps_pwr_calls == prev_gps && ntn_pwr_calls == prev_ntn);
                assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)cmd, strlen(cmd), big_resp, sizeof(big_resp), &act, MCU_CMD_CHANNEL_RS232));
                assert(strstr(big_resp, "+MCUAPPLY:") && strstr(big_resp, "\r\nOK\r\n"));
            }
        }
        for (int b = 0; b < 4; b++) {
            assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)bad_cmds[b], strlen(bad_cmds[b]), big_resp, sizeof(big_resp), &act, MCU_CMD_CHANNEL_RS232));
            assert(strstr(big_resp, "+MCUERROR:1") && strstr(big_resp, "\r\nERROR\r\n"));
        }
        assert(!mcu_local_cmd_execute_ex((const rt_uint8_t *)"at+mcupwr?", strlen("at+mcupwr?"), big_resp, sizeof(big_resp), &act, MCU_CMD_CHANNEL_RS232));
    }
    /* R03: Production ntn_power_set_checked() OFF->ON at 0x7FFFFFFF / 0x80000000 / 0xFFFFFFF0. */
    {
        rt_tick_t ticks[] = { 1000U, 0x7FFFFFFFUL, 0x80000000UL, 0xFFFFFFF0UL };
        for (int i = 0; i < 4; i++) {
            reset_state();
            now = ticks[i];
            _service_next_retry = now - 60000U;
            assert(ntn_power_set_checked(RT_FALSE) == RT_EOK && _ntn_power_state == 0);
            now += 100U;
            assert(ntn_power_set_checked(RT_TRUE) == RT_EOK && _ntn_power_state == 1);
            /* Must be immediately ready (if _service_next_retry were 0U, this fails at 0x80000000UL). */
            assert((rt_int32_t)(now - _service_next_retry) >= 0);
            /* Verify normal short backoff after failure still blocks until expiry. */
            _service_next_retry = now + 5000U;
            assert((rt_int32_t)(now - _service_next_retry) < 0);
            assert((rt_int32_t)((now + 5000U) - _service_next_retry) >= 0);
        }
    }
    /* Mode 0 passthrough when NTN is powered off must fail immediately without _pc_command_active. */
    reset_state();
    at_line_dispatch((const rt_uint8_t *)"AT+MCUPWR=NTN,0", 15);
    assert(_ntn_power_state == 0 && strstr(last_pc_error, "APPLIED"));
    at_line_dispatch((const rt_uint8_t *)"AT", 2);
    assert(sent_commands == 0 && !_pc_command_active && strstr(last_pc_error, "+MCUERROR:5"));
    at_line_dispatch((const rt_uint8_t *)"AT+MCUPWR=NTN,1", 15);
    assert(_ntn_power_state == 1 && strstr(last_pc_error, "APPLIED"));

    /* Factory Mode 1 -> Mode 0 switch, persistence separation, and RAM-only temporary switch. */
    reset_state();
    stub_work_mode = PARAM_MODE_RAW_UPLINK;
    stub_boot_mode = PARAM_MODE_RAW_UPLINK;
    stub_persisted = RT_TRUE;
    stub_save_fail = 0;
    _bridge_active = RT_FALSE;
    maint_local_command(NULL, (const uint8_t *)"AT+MCUMODE=0,RAM", 16);
    assert(stub_work_mode == PARAM_MODE_AT_PASSTHROUGH && _bridge_active == RT_TRUE);
    assert(strstr(last_pc_error, "\"mode\":0") && strstr(last_pc_error, "\"saved\":1") && strstr(last_pc_error, "\"persisted\":false"));
    stub_save_fail = 1;
    maint_local_command(NULL, (const uint8_t *)"AT+MCUMODE=0", 12);
    assert(strstr(last_pc_error, "\"saved\":1") && strstr(last_pc_error, "\"persisted\":false"));
    maint_local_command(NULL, (const uint8_t *)"AT+MCUMODE?", 11);
    assert(strstr(last_pc_error, "\"saved\":1") && strstr(last_pc_error, "\"effective\":0") && strstr(last_pc_error, "\"persisted\":false"));
    stub_save_fail = 0;
    maint_local_command(NULL, (const uint8_t *)"AT+MCUMODE=0", 12);
    assert(strstr(last_pc_error, "\"saved\":0") && strstr(last_pc_error, "\"persisted\":true"));

    /* Factory AT+MCURND, read-only AT+MCUFLASHTEST?, Mode-0/RS232/round/mutex/geometry guards, and 4096B cleanup. */
    reset_state();
    {
        char flash_resp[384], gnss_reply[48];
        mcu_cmd_action_t act;
        memset(stub_spare_top_sector, 0x12, sizeof(stub_spare_top_sector));
        memset(stub_neighbor64, 0xA6, sizeof(stub_neighbor64));
        stub_flash_wp_fault = 0; stub_spare_missing = 0; stub_geometry_bad = 0;
        stub_erase_calls = 0; stub_write_calls = 0;
        s_factory_round[0] = '\0'; s_last_test_ran = RT_FALSE; s_flash_op_busy = RT_FALSE;
        stub_work_mode = PARAM_MODE_AT_PASSTHROUGH;
        now = 1234U;

        /* 1. Query AT+MCUFLASHTEST? and bare AT+MCUFLASHTEST MUST be pure read-only (0 erase, 0 write) */
        assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUFLASHTEST?", 16, flash_resp, sizeof(flash_resp), &act, MCU_CMD_CHANNEL_RS232));
        assert(strstr(flash_resp, "\"ran\":false") && stub_erase_calls == 0 && stub_write_calls == 0);
        assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUFLASHTEST", 15, flash_resp, sizeof(flash_resp), &act, MCU_CMD_CHANNEL_RS232));
        assert(strstr(flash_resp, "\"ran\":false") && stub_erase_calls == 0 && stub_write_calls == 0);

        /* 2. AT+MCUFLASHTEST=RUN without active AT+MCURND session, or on BLE, or in Mode 1 MUST be rejected with +MCUERROR:5 and 0 erase */
        assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUFLASHTEST=RUN", 19, flash_resp, sizeof(flash_resp), &act, MCU_CMD_CHANNEL_RS232));
        assert(strstr(flash_resp, "+MCUERROR:5") && stub_erase_calls == 0);
        assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCURND=R1-8F3A", 17, flash_resp, sizeof(flash_resp), &act, MCU_CMD_CHANNEL_BLE));
        assert(strstr(flash_resp, "+MCUERROR:5"));
        assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCURND=R1-8F3A", 17, flash_resp, sizeof(flash_resp), &act, MCU_CMD_CHANNEL_RS232));
        assert(strstr(flash_resp, "\"round\":\"R1-8F3A\""));
        assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUFLASHTEST=RUN", 19, flash_resp, sizeof(flash_resp), &act, MCU_CMD_CHANNEL_BLE));
        assert(strstr(flash_resp, "+MCUERROR:5") && stub_erase_calls == 0);
        stub_work_mode = PARAM_MODE_RAW_UPLINK;
        assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUFLASHTEST=RUN", 19, flash_resp, sizeof(flash_resp), &act, MCU_CMD_CHANNEL_RS232));
        assert(strstr(flash_resp, "+MCUERROR:5") && stub_erase_calls == 0);
        stub_work_mode = PARAM_MODE_AT_PASSTHROUGH;

        /* 3. Geometry/layout mismatch must abort at GEOMETRY_GUARD with 0 erase */
        stub_geometry_bad = 1;
        assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUFLASHTEST=RUN", 19, flash_resp, sizeof(flash_resp), &act, MCU_CMD_CHANNEL_RS232));
        assert(strstr(flash_resp, "\"ok\":false") && strstr(flash_resp, "\"stage\":\"GEOMETRY_GUARD\"") && stub_erase_calls == 0);
        stub_geometry_bad = 0;

        /* 4. Normal Mode 0 RS232 RUN: erases, writes 64B, verifies, cleans up all 4096B to 0xFF, preserves neighbor 64B */
        assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUFLASHTEST=RUN", 19, flash_resp, sizeof(flash_resp), &act, MCU_CMD_CHANNEL_RS232));
        assert(strstr(flash_resp, "\"ok\":true") && strstr(flash_resp, "\"phys_addr\":\"0x7FF000\"") &&
               strstr(flash_resp, "\"verify_bytes\":64") && strstr(flash_resp, "\"blank_bytes\":4096") &&
               strstr(flash_resp, "\"neighbor64_ok\":true"));
        for (int i = 0; i < 4096; i++) assert(stub_spare_top_sector[i] == 0xFFU);
        {
            int prev_erases = stub_erase_calls;
            assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUFLASHTEST?", 16, flash_resp, sizeof(flash_resp), &act, MCU_CMD_CHANNEL_RS232));
            assert(strstr(flash_resp, "\"ran\":true") && strstr(flash_resp, "\"ok\":true") && stub_erase_calls == prev_erases);
        }

        /* 5. WP stuck low (ERASE_BLANK), write ignore (VERIFY), byte 4095 tail-erase failure (CLEANUP_BLANK), neighbor64 disturbance */
        memset(stub_spare_top_sector, 0x12, 64);
        stub_flash_wp_fault = 1;
        assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUFLASHTEST=RUN", 19, flash_resp, sizeof(flash_resp), &act, MCU_CMD_CHANNEL_RS232));
        assert(strstr(flash_resp, "\"ok\":false") && strstr(flash_resp, "\"stage\":\"ERASE_BLANK\""));

        memset(stub_spare_top_sector, 0xFF, sizeof(stub_spare_top_sector));
        stub_flash_wp_fault = 2;
        assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUFLASHTEST=RUN", 19, flash_resp, sizeof(flash_resp), &act, MCU_CMD_CHANNEL_RS232));
        assert(strstr(flash_resp, "\"ok\":false") && strstr(flash_resp, "\"stage\":\"VERIFY\""));

        stub_erase_calls = 0;
        stub_flash_wp_fault = 3;
        assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUFLASHTEST=RUN", 19, flash_resp, sizeof(flash_resp), &act, MCU_CMD_CHANNEL_RS232));
        assert(strstr(flash_resp, "\"ok\":false") && strstr(flash_resp, "\"stage\":\"CLEANUP_BLANK\""));

        stub_erase_calls = 0;
        stub_flash_wp_fault = 4;
        assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUFLASHTEST=RUN", 19, flash_resp, sizeof(flash_resp), &act, MCU_CMD_CHANNEL_RS232));
        assert(strstr(flash_resp, "\"ok\":false") && strstr(flash_resp, "\"stage\":\"NEIGHBOR64_CHECK\""));
        stub_flash_wp_fault = 0;

        /* 6. Operation lock / upgrade busy mutual exclusion */
        upgrade_busy = 1;
        assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUFLASHTEST=RUN", 19, flash_resp, sizeof(flash_resp), &act, MCU_CMD_CHANNEL_RS232));
        assert(strstr(flash_resp, "+MCUERROR:6"));
        upgrade_busy = 0;
        assert(app_flash_op_try_acquire() == RT_TRUE);
        assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUFLASHTEST=RUN", 19, flash_resp, sizeof(flash_resp), &act, MCU_CMD_CHANNEL_RS232));
        assert(strstr(flash_resp, "+MCUERROR:6"));
        assert(mcu_local_cmd_execute_ex((const rt_uint8_t *)"AT+MCUREBOOT", 12, flash_resp, sizeof(flash_resp), &act, MCU_CMD_CHANNEL_RS232));
        assert(strstr(flash_resp, "+MCUERROR:6"));
        app_flash_op_release();

        /* 7. GNSS NPL query/probe response parser: accepts data with or without $OK, rejects echoed request / $OK-only / empty data */
        assert(gnss_parse_cfgsys_probe_resp("$CFGSYS,h11*52\r\n$OK\r\n", gnss_reply, sizeof(gnss_reply)) == RT_TRUE);
        assert(strcmp(gnss_reply, "h11") == 0);
        assert(gnss_parse_cfgsys_probe_resp("$CFGSYS,h11*52\r\n", gnss_reply, sizeof(gnss_reply)) == RT_TRUE);
        assert(strcmp(gnss_reply, "h11") == 0);
        assert(gnss_extract_query_reply("$PDTINFO,UM220,G1B1,V4.1*55\r\n", "$PDTINFO", gnss_reply, sizeof(gnss_reply)) == RT_TRUE);
        assert(strcmp(gnss_reply, "UM220,G1B1,V4.1") == 0);
        assert(gnss_parse_cfgsys_probe_resp("$CFGSYS*1B\r\n", gnss_reply, sizeof(gnss_reply)) == RT_FALSE);
        assert(gnss_parse_cfgsys_probe_resp("$CFGSYS*1B\r\n$OK\r\n", gnss_reply, sizeof(gnss_reply)) == RT_FALSE);
        assert(gnss_parse_cfgsys_probe_resp("$OK\r\n", gnss_reply, sizeof(gnss_reply)) == RT_FALSE);
        assert(gnss_parse_cfgsys_probe_resp("$CFGSYS,\r\n$OK\r\n", gnss_reply, sizeof(gnss_reply)) == RT_FALSE);
    }

    /* 8. Step 2: Mode 1 LEO (AT+MKNVRW=426,1), bounded RDY tokens, and unexpected RDY aborts */
    {
        char leo_resp[256];
        rt_uint32_t g0;
        _upgrade_uart = 0; upgrade_busy = 0; recovery_pending = 0;
        _debug_locked = 0; _pc_command_active = 0; _modem_sleeping = 0;
        _ntn_power_state = RT_TRUE;
        _cmd_recovery_required = 0; _cmd_waiting = 0; _cmd_expect_reboot = 0;
        _service_leo_confirmed_gen = 0U; _service_ready_boot_gen = 0U; _service_send_ready_flag = RT_FALSE;
        _ntn_expect_rdy_reason = NTN_RDY_NONE; _ntn_expect_rdy_deadline = 0U;
        now = 20000U;
        ntn_arm_expected_rdy(NTN_RDY_POWER_ON, 10000U);
        ntn_snapshot_gens(&_service_active_boot_gen, &_service_active_gen);
        g0 = _service_active_boot_gen;
        uart_tx_len = 0U; reply = 1;
        assert(service_ensure_leo_mode1(leo_resp, sizeof(leo_resp)) == RT_EOK);
        assert(_service_leo_confirmed_gen == g0 && _service_status.leo_state == NTN_LEO_READY);
        assert(strstr(uart_tx, "AT+MKNVRW=426,1\r") != NULL);
        assert(_ntn_expect_rdy_reason == NTN_RDY_NONE); /* cold-boot RDY token cleared once AT probed */

        /* Second call on same boot generation is a RAM no-op (zero AT commands). */
        uart_tx_len = 0U;
        assert(service_ensure_leo_mode1(leo_resp, sizeof(leo_resp)) == RT_EOK);
        assert(uart_tx_len == 0U);

        /* Calling ntn_clear_expected_rdy revokes armed token immediately. */
        ntn_arm_expected_rdy(NTN_RDY_POWER_ON, 10000U);
        assert(_ntn_expect_rdy_reason == NTN_RDY_POWER_ON);
        ntn_clear_expected_rdy();
        assert(_ntn_expect_rdy_reason == NTN_RDY_NONE && _ntn_expect_rdy_deadline == 0U);

        /* Publish ready state, then verify expired cold-boot RDY window still counts as unexpected RDY. */
        service_set_state(NTN_SERVICE_READY, RT_EOK);
        stub_work_mode = PARAM_MODE_RAW_UPLINK;
        stub_transfer_mode = PARAM_TRANSFER_RAW;
        stub_remote_port = 9000U;
        snprintf(stub_host, sizeof(stub_host), "1.2.3.4");
        {
            param_config_t tmp_cfg;
            param_get_snapshot(&tmp_cfg);
            _service_ready_cfg_key = service_config_key(&tmp_cfg);
        }
        _service_ready_pwr_gen = _ntn_power_gen;
        _service_ready_boot_gen = g0;
        _service_send_ready_flag = RT_TRUE;
        assert(ntn_service_is_send_ready() == RT_TRUE);

        /* P0-07 READY guards: changing work_mode or config key invalidates ntn_service_is_send_ready() immediately. */
        stub_work_mode = PARAM_MODE_AT_PASSTHROUGH;
        assert(ntn_service_is_send_ready() == RT_FALSE);
        stub_work_mode = PARAM_MODE_RAW_UPLINK;
        stub_remote_port = 9001U;
        assert(ntn_service_is_send_ready() == RT_FALSE);
        stub_remote_port = 9000U;
        assert(ntn_service_is_send_ready() == RT_TRUE);

        /* Repeated ntn_power_set_checked(RT_TRUE) while already ON is idempotent (no spurious power_gen churn). */
        {
            rt_uint32_t pwr_before = _ntn_power_gen;
            assert(ntn_power_set_checked(RT_TRUE) == RT_EOK && _ntn_power_gen == pwr_before && ntn_service_is_send_ready() == RT_TRUE);
        }

        /* MKRB + missed RDY (boot_gen unchanged, AT answers OK): invalidates old LEO confirm and re-issues MKNVRW=426,1! */
        _service_leo_confirmed_gen = g0;
        reply = 1;
        assert(service_reboot_profile(leo_resp, sizeof(leo_resp)) == RT_EOK);
        assert(_ntn_boot_gen == g0 && _service_leo_confirmed_gen == 0U && _service_ready_boot_gen == 0U);
        assert(_service_status.leo_state == NTN_LEO_UNCHECKED);
        sent_commands = 0;
        assert(service_ensure_leo_mode1(leo_resp, sizeof(leo_resp)) == RT_EOK);
        assert(sent_commands >= 1 && _service_leo_confirmed_gen == _ntn_boot_gen);
        service_set_state(NTN_SERVICE_READY, RT_EOK);
        {
            param_config_t tmp_cfg;
            param_get_snapshot(&tmp_cfg);
            _service_ready_cfg_key = service_config_key(&tmp_cfg);
        }
        _service_ready_boot_gen = g0;
        _service_ready_pwr_gen = _ntn_power_gen;
        _service_send_ready_flag = RT_TRUE;
        assert(ntn_service_is_send_ready() == RT_TRUE);

        ntn_arm_expected_rdy(NTN_RDY_POWER_ON, 1000U);
        now += 1500U; /* Window expired! */
        feed("\r\nRDY\r\n");
        assert(_ntn_boot_gen == g0 + 1U);
        assert(_service_leo_confirmed_gen == 0U);
        assert(_service_ready_boot_gen == 0U && !_service_send_ready_flag);
        assert(ntn_service_is_send_ready() == RT_FALSE);
        assert(_service_status.state == NTN_SERVICE_BACKOFF && _service_status.leo_state == NTN_LEO_UNCHECKED);

        /* Expected MKRB RDY is consumed once; immediate follow-up RDY is unexpected. */
        ntn_arm_expected_rdy(NTN_RDY_LEO_MKRB, 5000U);
        _service_leo_confirmed_gen = _ntn_boot_gen;
        feed("\r\nRDY\r\n");
        assert(_ntn_expect_rdy_reason == NTN_RDY_NONE);
        assert(_ntn_boot_gen == g0 + 2U);
        assert(_service_leo_confirmed_gen != _ntn_boot_gen); /* New boot requires fresh MKNVRW */

        /* Unexpected RDY arriving mid-flight during AT+MKNVRW=426,1 aborts wait immediately with -RT_EIO. */
        ntn_snapshot_gens(&_service_active_boot_gen, &_service_active_gen);
        reply = 6;
        assert(ntn_exec_cmd_gen2("AT+MKNVRW=426,1", leo_resp, sizeof(leo_resp), 5000U,
                                 RT_TRUE, _service_active_gen, RT_TRUE, _service_active_boot_gen) == -RT_EIO);
        assert(_ntn_boot_gen == g0 + 3U && _service_leo_confirmed_gen == 0U);
        reply = 1;
    }

    puts("NTN control regressions passed");
    return 0;
}
'''


def main():
    compiler = os.environ.get("HOST_CC") or shutil.which("gcc")
    if not compiler:
        raise SystemExit("Set HOST_CC to the host GCC executable")
    ntn = (BSP / "applications/ntn_ms150.c").read_text(encoding="utf-8")
    power = (BSP / "applications/hw_power.c").read_text(encoding="utf-8")
    local = (BSP / "applications/mcu_local_cmd.c").read_text(encoding="utf-8")
    router = (BSP / "applications/app_telemetry.c").read_text(encoding="utf-8")
    ble = (BSP / "applications/ble_uart.c").read_text(encoding="utf-8")
    main_source = (BSP / "applications/main.c").read_text(encoding="utf-8")
    header = (BSP / "applications/mcu_local_cmd.h").read_text(encoding="utf-8")
    action_types = header[header.index("typedef enum"):header.index("/*\n * Execute")]
    NTN_FUNCTIONS_EXT = NTN_FUNCTIONS + ["ntn_bridge_set"]
    flash_source = (BSP / "applications/app_flash.c").read_text(encoding="utf-8")
    gnss_source = (BSP / "applications/gnss_um220.c").read_text(encoding="utf-8")
    code = "#include <stdint.h>\ntypedef uint32_t rt_uint32_t;\n" + action_types + STUBS
    for fn in ("app_flash_op_try_acquire", "app_flash_op_release", "app_flash_op_is_busy",
               "app_flash_get_last_test", "flash_hash64", "app_flash_test_spare_top64"):
        code += function(flash_source, fn)
    code += function(gnss_source, "gnss_extract_query_reply") + function(gnss_source, "gnss_parse_cfgsys_probe_resp")
    code += function(local, "cmd_error") + function(local, "parse_u32") + function(local, "cmd_is_query") + function(local, "cmd_set_value") + function(local, "persisted_text") + function(local, "handle_round_token") + function(local, "handle_mode") + function(local, "handle_flash_info") + function(local, "handle_flash_test") + function(local, "handle_module_power") + function(local, "handle_reboot") + function(local, "mcu_local_cmd_apply_reboot")
    code += function(router, "maint_local_command")
    code += "\n".join(function(ble, n) for n in (
        "ctrl2_trim_line", "ctrl2_is_printable", "ctrl2_handle_local"))
    code += function(main_source, "sys_reboot")
    code += "\n".join(function(ntn, n) for n in NTN_FUNCTIONS_EXT)
    code += "\n" + "\n".join(function(power, n) for n in POWER_FUNCTIONS) + CASES
    with tempfile.TemporaryDirectory(prefix="ntn_control_") as directory:
        source = Path(directory) / "test.c"
        binary = Path(directory) / ("test.exe" if os.name == "nt" else "test")
        source.write_text(code, encoding="utf-8")
        subprocess.run([compiler, "-std=c99", "-Wall", "-Wextra", "-Werror",
                        str(source), "-o", str(binary)], check=True)
        subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    main()
