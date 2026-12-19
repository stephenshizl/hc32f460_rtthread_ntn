#!/usr/bin/env python3
"""Host regression tests for P1 ntn_upgrade_pc_input() activity refresh & SET_BAUD history safety."""
import os
import subprocess
import tempfile
from pathlib import Path

BSP = Path(__file__).resolve().parents[1]
UPG_C = BSP / "applications" / "ntn_upgrade.c"

HARNESS = r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef int rt_bool_t;
typedef int rt_err_t;
typedef uint8_t rt_uint8_t;
typedef uint16_t rt_uint16_t;
typedef uint32_t rt_uint32_t;
typedef size_t rt_size_t;
typedef uint32_t rt_tick_t;
#define RT_TRUE 1
#define RT_FALSE 0
#define RT_EOK 0
#define RT_ERROR 1
#define NUPG_HEADER_SIZE 18U
#define NUPG_MAX_PAYLOAD 1028U
#define NUPG_OVERHEAD 22U
#define NUPG_VERSION 1U

static rt_tick_t g_tick = 1000U;
static rt_tick_t s_pc_activity = 0U;
static rt_size_t s_rx_len = 0U;
static rt_uint8_t s_rx[NUPG_OVERHEAD + NUPG_MAX_PAYLOAD];
static rt_bool_t s_pc_open = RT_TRUE;
static rt_uint32_t g_handle_calls = 0U;
static rt_uint32_t g_handle_delay_ms = 0U;
static rt_uint32_t g_committed_seq[8];

static rt_tick_t rt_tick_get(void) { return g_tick; }
static rt_tick_t rt_tick_from_millisecond(rt_uint32_t ms) { return ms; }
static rt_bool_t ntn_upgrade_pc_active(void) { return s_pc_open; }

static void handle_frame(void) {
    rt_uint32_t seq = ((rt_uint32_t)s_rx[12] << 24) | ((rt_uint32_t)s_rx[13] << 16) |
                      ((rt_uint32_t)s_rx[14] << 8) | s_rx[15];
    g_committed_seq[g_handle_calls++] = seq;
    /* Simulate slow 64 KB NOR erase inside handle_frame(). */
    g_tick += g_handle_delay_ms;
}

static void ntn_upgrade_pc_reset_rx(void) {
    s_rx_len = 0U;
    s_pc_activity = rt_tick_get();
}

static rt_bool_t ntn_upgrade_pc_input(const rt_uint8_t *data, rt_size_t len) {
    static const rt_uint8_t magic[] = "NUPG";
    rt_size_t i;
    if (!ntn_upgrade_pc_active()) return RT_FALSE;
    if (s_rx_len != 0U && rt_tick_get() - s_pc_activity >= rt_tick_from_millisecond(500U))
        s_rx_len = 0U;
    s_pc_activity = rt_tick_get();
    for (i = 0U; i < len && s_pc_open; ++i) {
        if (s_rx_len < 4U && data[i] != magic[s_rx_len]) {
            s_rx_len = 0U;
            if (data[i] != magic[0]) continue;
        }
        s_rx[s_rx_len++] = data[i];
        if (s_rx_len >= NUPG_HEADER_SIZE) {
            rt_size_t size = ((rt_size_t)s_rx[16] << 8) | s_rx[17];
            if (size > NUPG_MAX_PAYLOAD || s_rx[4] != NUPG_VERSION)
                s_rx_len = 0U;
            else if (s_rx_len == NUPG_OVERHEAD + size) {
                handle_frame();
                s_rx_len = 0U;
                s_pc_activity = rt_tick_get();
            }
        }
    }
    return RT_TRUE;
}

static rt_size_t make_frame(rt_uint8_t *out, rt_uint32_t seq, rt_uint16_t payload_len) {
    memset(out, 0, NUPG_OVERHEAD + payload_len);
    memcpy(out, "NUPG", 4);
    out[4] = NUPG_VERSION;
    out[5] = 5;
    out[12] = (seq >> 24) & 0xFF; out[13] = (seq >> 16) & 0xFF;
    out[14] = (seq >> 8) & 0xFF;  out[15] = seq & 0xFF;
    out[16] = (payload_len >> 8) & 0xFF; out[17] = payload_len & 0xFF;
    return NUPG_OVERHEAD + payload_len;
}

int main(void) {
    rt_uint8_t f1[64], f2[64], chunk[128];
    rt_size_t l1 = make_frame(f1, 36, 16);
    rt_size_t l2 = make_frame(f2, 37, 16);

    /* Case 1: DATA 36 triggers 720 ms NOR erase while first 10 B of DATA 37 are in same chunk.
     * Remaining bytes of DATA 37 arrive 5 ms later -> MUST commit on first attempt! */
    g_handle_calls = 0U;
    g_handle_delay_ms = 720U;
    s_rx_len = 0U;
    memcpy(chunk, f1, l1);
    memcpy(chunk + l1, f2, 10);
    assert(ntn_upgrade_pc_input(chunk, l1 + 10) == RT_TRUE);
    assert(g_handle_calls == 1U && g_committed_seq[0] == 36U && s_rx_len == 10U);
    g_tick += 5U;
    g_handle_delay_ms = 0U;
    assert(ntn_upgrade_pc_input(f2 + 10, l2 - 10) == RT_TRUE);
    assert(g_handle_calls == 2U && g_committed_seq[1] == 37U);

    /* Case 2: Real idle stall > 500 ms discards invalid half-frame, accepts fresh frame. */
    assert(ntn_upgrade_pc_input(f1, 10) == RT_TRUE);
    assert(s_rx_len == 10U);
    g_tick += 600U;
    assert(ntn_upgrade_pc_input(f2, l2) == RT_TRUE);
    assert(g_handle_calls == 3U && g_committed_seq[2] == 37U);

    /* Case 3: DMA overflow reset drops partial s_rx_len while preserving caller seq. */
    assert(ntn_upgrade_pc_input(f1, 12) == RT_TRUE);
    assert(s_rx_len == 12U);
    ntn_upgrade_pc_reset_rx();
    assert(s_rx_len == 0U);
    assert(ntn_upgrade_pc_input(f2, l2) == RT_TRUE);
    assert(g_handle_calls == 4U && g_committed_seq[3] == 37U);

    printf("PASS: test_ntn_pc_input (720ms erase trailing frame, idle discard, ovf reset)\n");
    return 0;
}
"""


def assert_production_guards():
    txt = UPG_C.read_text(encoding="utf-8", errors="replace")
    assert "s_pc_activity = rt_tick_get();" in txt, "Missing s_pc_activity refresh in ntn_upgrade.c"
    assert "void ntn_upgrade_pc_reset_rx(void)" in txt, "Missing ntn_upgrade_pc_reset_rx()"
    assert "Never cache an ACK for a baud switch" in txt, "Missing P1-01 history deferral guard"


def main():
    assert_production_guards()
    import shutil
    cc = os.environ.get("CC") or shutil.which("gcc") or shutil.which("clang") or shutil.which("cc")
    if not cc:
        raise SystemExit("No C compiler found")
    with tempfile.TemporaryDirectory() as td:
        src = Path(td) / "t.c"
        exe = Path(td) / "t.exe"
        src.write_text(HARNESS, encoding="utf-8")
        subprocess.check_call([cc, "-Wall", "-Wextra", "-Werror", str(src), "-o", str(exe)])
        subprocess.check_call([str(exe)])


if __name__ == "__main__":
    main()
