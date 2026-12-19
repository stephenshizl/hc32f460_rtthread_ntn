#!/usr/bin/env python3
"""Host regression tests executing production device.c and dev_serial.c DMA RX lifecycle code."""
import os
import re
import shutil
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
RTDEF_H = ROOT / "include" / "rtdef.h"
DEVICE_C = ROOT / "components" / "drivers" / "core" / "device.c"
SERIAL_C = ROOT / "components" / "drivers" / "serial" / "dev_serial.c"
BSP = Path(__file__).resolve().parents[1]
DRV_USART_H = ROOT / "bsp" / "hc32" / "libraries" / "hc32_drivers" / "drv_usart.h"
DRV_USART_C = ROOT / "bsp" / "hc32" / "libraries" / "hc32_drivers" / "drv_usart.c"
PC_RS232_C = BSP / "applications" / "pc_rs232.c"
MCU_CMD_C = BSP / "applications" / "mcu_local_cmd.c"


def extract_c_function(text: str, signature_prefix: str) -> str:
    idx = text.find(signature_prefix)
    if idx < 0:
        raise AssertionError(f"Function not found: {signature_prefix}")
    brace_start = text.find("{", idx)
    depth = 0
    for i in range(brace_start, len(text)):
        if text[i] == "{":
            depth += 1
        elif text[i] == "}":
            depth -= 1
            if depth == 0:
                return text[idx:i + 1]
    raise AssertionError(f"Unclosed brace in: {signature_prefix}")


def build_harness() -> str:
    dev_txt = DEVICE_C.read_text(encoding="utf-8", errors="replace").replace("\r\n", "\n")
    ser_txt = SERIAL_C.read_text(encoding="utf-8", errors="replace").replace("\r\n", "\n")

    fn_dev_open = extract_c_function(dev_txt, "rt_err_t rt_device_open(rt_device_t dev, rt_uint16_t oflag)")
    fn_dev_close = extract_c_function(dev_txt, "rt_err_t rt_device_close(rt_device_t dev)")
    fn_ser_open = extract_c_function(ser_txt, "static rt_err_t rt_serial_open(struct rt_device *dev, rt_uint16_t oflag)")
    fn_ser_close = extract_c_function(ser_txt, "static rt_err_t rt_serial_close(struct rt_device *dev)")
    fn_ser_read = extract_c_function(
        ser_txt,
        "static rt_ssize_t rt_serial_read(struct rt_device *dev,",
    )
    fn_ser_ctrl = extract_c_function(
        ser_txt,
        "static rt_err_t rt_serial_control(struct rt_device *dev,",
    )
    # Strip POSIX termios block from rt_serial_control only if needed (RT_USING_POSIX_STDIO not defined).
    # Note: RT_SERIAL_USING_DMA IS defined in the harness.

    prefix = r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define RT_SERIAL_USING_DMA
#define RT_NAME_MAX 16
#define RT_EOK 0
#define RT_ERROR 1
#define RT_ETIMEOUT 2
#define RT_EFULL 3
#define RT_EEMPTY 4
#define RT_ENOMEM 5
#define RT_ENOSYS 6
#define RT_EBUSY 7
#define RT_EIO 8
#define RT_EINTR 9
#define RT_EINVAL 10

#define RT_TRUE 1
#define RT_FALSE 0
#define RT_NULL NULL

#define RT_DEVICE_FLAG_RDWR        0x003
#define RT_DEVICE_FLAG_STANDALONE  0x008
#define RT_DEVICE_FLAG_ACTIVATED   0x010
#define RT_DEVICE_FLAG_SUSPENDED   0x020
#define RT_DEVICE_FLAG_STREAM      0x040
#define RT_DEVICE_FLAG_INT_RX      0x100
#define RT_DEVICE_FLAG_DMA_RX      0x200
#define RT_DEVICE_FLAG_INT_TX      0x400
#define RT_DEVICE_FLAG_DMA_TX      0x800
#define RT_DEVICE_OFLAG_CLOSE      0x000
#define RT_DEVICE_OFLAG_RDWR       0x003
#define RT_DEVICE_OFLAG_OPEN       0x008
#define RT_DEVICE_OFLAG_MASK       0xf0f
#define RT_DEVICE_OFLAG_QUARANTINE 0x1000

#define RT_DEVICE_CTRL_RESUME        0x01
#define RT_DEVICE_CTRL_SUSPEND       0x02
#define RT_DEVICE_CTRL_CONFIG        0x03
#define RT_DEVICE_CTRL_CLOSE         0x04
#define RT_DEVICE_CTRL_SET_INT       0x10
#define RT_DEVICE_CTRL_CLR_INT       0x11
#define RT_DEVICE_CTRL_NOTIFY_SET    0x20
#define RT_DEVICE_CTRL_CONSOLE_OFLAG 0x21

#define rt_snprintf snprintf
#define RT_ASSERT(x) assert(x)
#define LOG_D(...) ((void)0)
#define LOG_E(...) ((void)0)
#define RTM_EXPORT(x)
#define RT_Object_Class_Device 1

typedef int rt_err_t;
typedef int rt_bool_t;
typedef unsigned char rt_uint8_t;
typedef unsigned short rt_uint16_t;
typedef unsigned int rt_uint32_t;
typedef unsigned long rt_ubase_t;
typedef long rt_off_t;
typedef size_t rt_size_t;
typedef ptrdiff_t rt_ssize_t;

struct rt_object {
    char name[RT_NAME_MAX];
};
struct rt_device_notify {
    void *dummy;
};
struct rt_data_queue {
    int dummy;
};
struct rt_completion {
    int dummy;
};
struct serial_configure {
    rt_uint32_t baud_rate;
    rt_uint32_t bufsz;
};
struct rt_serial_rx_fifo {
    rt_uint8_t *buffer;
    rt_uint16_t put_index, get_index;
    rt_bool_t is_full;
};
struct rt_serial_rx_dma {
    rt_bool_t activated;
};
struct rt_serial_tx_fifo {
    struct rt_completion completion;
};
struct rt_serial_tx_dma {
    rt_bool_t activated;
    struct rt_data_queue data_queue;
};
struct rt_serial_device;
struct rt_uart_ops {
    rt_err_t (*configure)(struct rt_serial_device *serial, struct serial_configure *cfg);
    rt_err_t (*control)(struct rt_serial_device *serial, int cmd, void *arg);
};
struct rt_device {
    struct rt_object parent;
    rt_uint16_t flag;
    rt_uint16_t open_flag;
    rt_uint8_t ref_count;
    rt_err_t (*init)(struct rt_device *dev);
    rt_err_t (*open)(struct rt_device *dev, rt_uint16_t oflag);
    rt_err_t (*close)(struct rt_device *dev);
};
typedef struct rt_device *rt_device_t;
struct rt_serial_device {
    struct rt_device parent;
    const struct rt_uart_ops *ops;
    struct serial_configure config;
    void *serial_rx;
    void *serial_tx;
    struct rt_device_notify rx_notify;
};

#define device_init  (dev->init)
#define device_open  (dev->open)
#define device_close (dev->close)

static int g_alloc_count = 0;
static int g_free_count = 0;
static void *g_last_freed = NULL;
static int g_cfg_calls = 0;
static int g_clr_calls = 0;
static int g_ctrl_close_calls = 0;
static int g_baud_cfg_calls = 0;
static int g_dma_rx_read_calls = 0;
static int g_init_calls = 0;

static int g_fail_open_err = 0;
static int g_fail_open_ebusy = 0;
static int g_fail_close_ebusy = 0;
static int g_dma_hw_running = 0;
static int g_drv_active = 0;
static int g_drv_quarantined = 0;

static int rt_object_get_type(struct rt_object *o) { (void)o; return RT_Object_Class_Device; }
static void *rt_malloc(size_t n) { g_alloc_count++; return calloc(1, n); }
static void rt_free(void *p) { g_free_count++; g_last_freed = p; free(p); }
static void *rt_memset(void *p, int v, size_t n) { return memset(p, v, n); }
static void *rt_memcpy(void *d, const void *s, size_t n) { return memcpy(d, s, n); }
static void rt_completion_init(struct rt_completion *c) { c->dummy = 0; }
static void rt_data_queue_init(struct rt_data_queue *q, int a, int b, void *c) { (void)q; (void)a; (void)b; (void)c; }
static void rt_data_queue_deinit(struct rt_data_queue *q) { (void)q; }
static rt_ssize_t _serial_int_rx(struct rt_serial_device *s, rt_uint8_t *b, rt_size_t n) { (void)s; (void)b; (void)n; return 0; }
static rt_ssize_t _serial_poll_rx(struct rt_serial_device *s, rt_uint8_t *b, rt_size_t n) { (void)s; (void)b; (void)n; return 0; }
static rt_ssize_t _serial_dma_rx(struct rt_serial_device *s, rt_uint8_t *b, rt_size_t n) {
    (void)b; (void)n;
    g_dma_rx_read_calls++;
    return (s->serial_rx && g_drv_active && !g_drv_quarantined) ? 1 : 0;
}

static rt_err_t mock_configure(struct rt_serial_device *s, struct serial_configure *cfg) {
    (void)s; (void)cfg;
    g_baud_cfg_calls++;
    if (g_drv_quarantined) return -RT_EBUSY;
    return RT_EOK;
}

static rt_err_t mock_control(struct rt_serial_device *s, int cmd, void *arg) {
    (void)s;
    rt_ubase_t a = (rt_ubase_t)arg;
    if (cmd == RT_DEVICE_CTRL_CONFIG && a == RT_DEVICE_FLAG_DMA_RX) {
        g_cfg_calls++;
        if (g_drv_quarantined) return -RT_EBUSY;
        if (g_fail_open_ebusy) {
            g_dma_hw_running = 1;
            g_drv_active = 0;
            g_drv_quarantined = 1;
            return -RT_EBUSY;
        }
        if (g_fail_open_err) {
            g_dma_hw_running = 0;
            g_drv_active = 0;
            g_drv_quarantined = 0;
            return -RT_ERROR;
        }
        g_dma_hw_running = 1;
        g_drv_active = 1;
        g_drv_quarantined = 0;
        return RT_EOK;
    }
    if (cmd == RT_DEVICE_CTRL_CLR_INT && a == RT_DEVICE_FLAG_DMA_RX) {
        g_clr_calls++;
        if (g_fail_close_ebusy) {
            g_dma_hw_running = 1;
            g_drv_active = 0;
            g_drv_quarantined = 1;
            return -RT_EBUSY;
        }
        g_dma_hw_running = 0;
        g_drv_active = 0;
        g_drv_quarantined = 0;
        return RT_EOK;
    }
    if (cmd == RT_DEVICE_CTRL_CLOSE) {
        g_ctrl_close_calls++;
        return RT_EOK;
    }
    return RT_EOK;
}

static rt_err_t mock_init(struct rt_device *dev) {
    (void)dev;
    g_init_calls++;
    return RT_EOK;
}
"""

    main_fn = r"""
int main(void) {
    const struct rt_uart_ops ops = { mock_configure, mock_control };
    struct rt_serial_device ser;
    struct serial_configure new_cfg = { 115200, 4096 };
    rt_uint8_t rxbuf[16];
    memset(&ser, 0, sizeof(ser));
    strncpy(ser.parent.parent.name, "uart1", RT_NAME_MAX - 1);
    ser.parent.flag = RT_DEVICE_FLAG_RDWR | RT_DEVICE_FLAG_DMA_RX;
    ser.parent.init = mock_init;
    ser.parent.open = rt_serial_open;
    ser.parent.close = rt_serial_close;
    ser.ops = &ops;
    ser.config.baud_rate = 256000;
    ser.config.bufsz = 4096;

    /* Path 1: First open fails with -RT_ERROR (DMA confirmed stopped): FIFO freed immediately. */
    g_fail_open_err = 1;
    assert(rt_device_open(&ser.parent, RT_DEVICE_OFLAG_RDWR | RT_DEVICE_FLAG_DMA_RX) == -RT_ERROR);
    assert(ser.parent.ref_count == 0);
    assert(ser.serial_rx == NULL);
    assert((ser.parent.open_flag & (RT_DEVICE_OFLAG_OPEN | RT_DEVICE_OFLAG_QUARANTINE | RT_DEVICE_FLAG_DMA_RX)) == 0);
    assert(g_alloc_count == 1 && g_free_count == 1);
    assert(g_cfg_calls == 1 && g_clr_calls == 0);

    /* Path 2: First open fails with -RT_EBUSY (stop unconfirmed): enter canonical quarantine. */
    g_fail_open_err = 0;
    g_fail_open_ebusy = 1;
    assert(rt_device_open(&ser.parent, RT_DEVICE_OFLAG_RDWR | RT_DEVICE_FLAG_DMA_RX) == -RT_EBUSY);
    void *q1 = ser.serial_rx;
    assert(q1 != NULL);
    assert(ser.parent.ref_count == 0);
    assert((ser.parent.open_flag & RT_DEVICE_OFLAG_OPEN) == 0);
    assert((ser.parent.open_flag & RT_DEVICE_OFLAG_QUARANTINE) != 0);
    assert((ser.parent.open_flag & RT_DEVICE_FLAG_DMA_RX) != 0);
    assert(g_alloc_count == 2 && g_free_count == 1);
    assert(g_cfg_calls == 2 && g_clr_calls == 0);
    assert(g_dma_hw_running == 1 && g_drv_active == 0 && g_drv_quarantined == 1);

    /* While quarantined: open(), control(CONFIG), and read() MUST NOT report fake success or touch DMA. */
    assert(rt_device_open(&ser.parent, RT_DEVICE_OFLAG_RDWR | RT_DEVICE_FLAG_DMA_RX) == -RT_EBUSY);
    assert(ser.parent.ref_count == 0 && g_cfg_calls == 2);
    assert(rt_serial_control(&ser.parent, RT_DEVICE_CTRL_CONFIG, &new_cfg) == -RT_EBUSY);
    assert(g_baud_cfg_calls == 0);
    assert(rt_serial_read(&ser.parent, 0, rxbuf, sizeof(rxbuf)) == 0);
    assert(g_dma_rx_read_calls == 0);

    /* Retry close while DMA STILL refuses to stop: reaches CLR_INT, retains FIFO and quarantine. */
    g_fail_close_ebusy = 1;
    assert(rt_device_close(&ser.parent) == -RT_EBUSY);
    assert(g_clr_calls == 1 && g_free_count == 1 && g_ctrl_close_calls == 0);
    assert(ser.serial_rx == q1);
    assert(ser.parent.ref_count == 0);
    assert((ser.parent.open_flag & RT_DEVICE_OFLAG_QUARANTINE) != 0);

    /* Retry close once DMA stops cleanly: frees q1 exactly once, clears quarantine and flags. */
    g_fail_open_ebusy = 0;
    g_fail_close_ebusy = 0;
    assert(rt_device_close(&ser.parent) == RT_EOK);
    assert(g_clr_calls == 2 && g_free_count == 2 && g_last_freed == q1 && g_ctrl_close_calls == 1);
    assert(ser.serial_rx == NULL);
    assert(ser.parent.ref_count == 0);
    assert(ser.parent.open_flag == RT_DEVICE_OFLAG_CLOSE);
    assert(g_dma_hw_running == 0 && g_drv_quarantined == 0);

    /* Reopen through production path: re-runs DMA config, RX works again! */
    assert(rt_device_open(&ser.parent, RT_DEVICE_OFLAG_RDWR | RT_DEVICE_FLAG_DMA_RX) == RT_EOK);
    void *f2 = ser.serial_rx;
    assert(f2 != NULL && ser.parent.ref_count == 1);
    assert((ser.parent.open_flag & RT_DEVICE_OFLAG_OPEN) != 0);
    assert((ser.parent.open_flag & RT_DEVICE_OFLAG_QUARANTINE) == 0);
    assert(g_cfg_calls == 3 && g_drv_active == 1 && g_dma_hw_running == 1);
    assert(rt_serial_read(&ser.parent, 0, rxbuf, sizeof(rxbuf)) == 1);

    /* Path 3: Close fails on already-open device -> canonical quarantine -> retry open/cfg rejected -> retry close -> reopen. */
    g_fail_close_ebusy = 1;
    assert(rt_device_close(&ser.parent) == -RT_EBUSY);
    assert(g_clr_calls == 3 && g_free_count == 2 && g_ctrl_close_calls == 1);
    assert(ser.serial_rx == f2);
    assert(ser.parent.ref_count == 0);
    assert((ser.parent.open_flag & RT_DEVICE_OFLAG_OPEN) == 0);
    assert((ser.parent.open_flag & RT_DEVICE_OFLAG_QUARANTINE) != 0);
    assert(rt_device_open(&ser.parent, RT_DEVICE_OFLAG_RDWR | RT_DEVICE_FLAG_DMA_RX) == -RT_EBUSY);
    assert(g_cfg_calls == 3 && ser.parent.ref_count == 0);
    assert(rt_serial_control(&ser.parent, RT_DEVICE_CTRL_CONFIG, &new_cfg) == -RT_EBUSY);
    assert(rt_serial_read(&ser.parent, 0, rxbuf, sizeof(rxbuf)) == 0);

    g_fail_close_ebusy = 0;
    assert(rt_device_close(&ser.parent) == RT_EOK);
    assert(g_clr_calls == 4 && g_free_count == 3 && g_last_freed == f2 && g_ctrl_close_calls == 2);
    assert(ser.serial_rx == NULL && ser.parent.ref_count == 0 && ser.parent.open_flag == RT_DEVICE_OFLAG_CLOSE);

    assert(rt_device_open(&ser.parent, RT_DEVICE_OFLAG_RDWR | RT_DEVICE_FLAG_DMA_RX) == RT_EOK);
    assert(ser.parent.ref_count == 1 && g_cfg_calls == 4 && g_drv_active == 1);
    assert(rt_device_close(&ser.parent) == RT_EOK);
    assert(g_alloc_count == g_free_count && ser.parent.ref_count == 0 && ser.parent.open_flag == RT_DEVICE_OFLAG_CLOSE);
    printf("PASS: test_serial_dma_lifecycle (production device.c + dev_serial.c extracted: open err, open EBUSY quarantine, retry close, close EBUSY, reopen)\n");
    return 0;
}
"""
    return "\n".join([prefix, fn_ser_open, fn_ser_close, fn_ser_read, fn_ser_ctrl, fn_dev_open, fn_dev_close, main_fn])


def assert_production_guards():
    rtdef_txt = RTDEF_H.read_text(encoding="utf-8", errors="replace")
    assert "RT_DEVICE_OFLAG_QUARANTINE" in rtdef_txt, "rtdef.h missing RT_DEVICE_OFLAG_QUARANTINE"
    drv_h = DRV_USART_H.read_text(encoding="utf-8", errors="replace")
    assert "dma_rx_quarantined" in drv_h, "drv_usart.h missing dma_rx_quarantined"
    drv_c = DRV_USART_C.read_text(encoding="utf-8", errors="replace")
    assert "uart->dma_rx_active && !uart->dma_rx_quarantined" in drv_c, "drv_usart.c diag dma_active ignores quarantine"
    assert "USART_FuncCmd(uart->config->Instance, (USART_RX | USART_INT_RX), DISABLE);" in drv_c, "drv_usart.c must disable RX/INT_RX before DMA arm"
    rs_txt = PC_RS232_C.read_text(encoding="utf-8", errors="replace")
    assert "if (open_ret == -RT_EBUSY)" in rs_txt, "pc_rs232.c init missing quarantine cleanup retry"
    assert "s_reopen_needed = RT_TRUE;" in rs_txt, "pc_rs232.c missing persistent s_reopen_needed on failure"
    assert "s_reopen_needed = (rt_device_close" not in rs_txt, "pc_rs232.c must not clear s_reopen_needed on close failure"
    assert "if (open_ret == -RT_EBUSY)" in rs_txt and "attempt < 2U" in rs_txt, "pc_rs232_init missing bounded retry"
    assert "dma_quarantined" in drv_h and "dma_quarantined" in drv_c, "drv_usart missing dma_quarantined diag"
    assert "USART_FuncCmd(uart->config->Instance, (USART_RX | USART_INT_RX), DISABLE);" in drv_c
    assert "NVIC_EnableIRQ(uart_dma->irq_config.irq_num);\n        }\n        if (orig_rto_irq_en" not in drv_c, "drv_usart stop fail must not re-enable IRQs"
    assert "DMA_ClearTransCompleteStatus(uart_dma->Instance," in drv_c
    cmd_txt = MCU_CMD_C.read_text(encoding="utf-8", errors="replace")
    assert "baud == pc_rs232_get_baudrate() && !pc_rs232_is_rx_ready()" in cmd_txt, "mcu_local_cmd missing same-baud RX ready guard"


def run_app_layer_test(cc: str):
    """Extract and execute production pc_rs232 + mcu_local_cmd_complete_baud + device.c + dev_serial.c."""
    dev_txt = DEVICE_C.read_text(encoding="utf-8", errors="replace").replace("\r\n", "\n")
    ser_txt = SERIAL_C.read_text(encoding="utf-8", errors="replace").replace("\r\n", "\n")
    rs_txt = PC_RS232_C.read_text(encoding="utf-8", errors="replace").replace("\r\n", "\n")
    cmd_txt = MCU_CMD_C.read_text(encoding="utf-8", errors="replace").replace("\r\n", "\n")

    fn_dev_open = extract_c_function(dev_txt, "rt_err_t rt_device_open(rt_device_t dev, rt_uint16_t oflag)")
    fn_dev_close = extract_c_function(dev_txt, "rt_err_t rt_device_close(rt_device_t dev)")
    fn_ser_open = extract_c_function(ser_txt, "static rt_err_t rt_serial_open(struct rt_device *dev, rt_uint16_t oflag)")
    fn_ser_close = extract_c_function(ser_txt, "static rt_err_t rt_serial_close(struct rt_device *dev)")
    fn_ser_ctrl = extract_c_function(ser_txt, "static rt_err_t rt_serial_control(struct rt_device *dev,")
    fn_rs_init = extract_c_function(rs_txt, "int pc_rs232_init(void)")
    fn_rs_set = extract_c_function(rs_txt, "static rt_err_t pc_rs232_set_baudrate_locked(rt_uint32_t baud_rate)")
    fn_rs_ready = extract_c_function(rs_txt, "rt_bool_t pc_rs232_is_rx_ready(void)")
    fn_rs_diag = extract_c_function(rs_txt, "rt_bool_t pc_rs232_get_rx_diag(pc_rs232_rx_diag_t *out)")
    fn_cmd_done = extract_c_function(cmd_txt, "void mcu_local_cmd_complete_baud(rt_uint32_t baud, rt_bool_t port_ready,")

    app_prefix = r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define RT_SERIAL_USING_DMA
#define BSP_UART1_RX_USING_DMA
#define RT_NAME_MAX 16
#define RT_EOK 0
#define RT_ERROR 1
#define RT_ENOSYS 6
#define RT_EBUSY 7
#define RT_EIO 8
#define RT_EINVAL 10
#define RT_TRUE 1
#define RT_FALSE 0
#define RT_NULL NULL
#define RT_IPC_FLAG_PRIO 0
#define RT_DEVICE_FLAG_RDWR 0x003
#define RT_DEVICE_FLAG_STANDALONE 0x008
#define RT_DEVICE_FLAG_ACTIVATED 0x010
#define RT_DEVICE_FLAG_SUSPENDED 0x020
#define RT_DEVICE_FLAG_STREAM 0x040
#define RT_DEVICE_FLAG_INT_RX 0x100
#define RT_DEVICE_FLAG_DMA_RX 0x200
#define RT_DEVICE_FLAG_INT_TX 0x400
#define RT_DEVICE_FLAG_DMA_TX 0x800
#define RT_DEVICE_OFLAG_CLOSE 0x000
#define RT_DEVICE_OFLAG_RDWR 0x003
#define RT_DEVICE_OFLAG_OPEN 0x008
#define RT_DEVICE_OFLAG_MASK 0xf0f
#define RT_DEVICE_OFLAG_QUARANTINE 0x1000
#define RT_DEVICE_CTRL_RESUME 0x01
#define RT_DEVICE_CTRL_SUSPEND 0x02
#define RT_DEVICE_CTRL_CONFIG 0x03
#define RT_DEVICE_CTRL_CLOSE 0x04
#define RT_DEVICE_CTRL_SET_INT 0x10
#define RT_DEVICE_CTRL_CLR_INT 0x11
#define RT_DEVICE_CTRL_NOTIFY_SET 0x20
#define RT_DEVICE_CTRL_CONSOLE_OFLAG 0x21
#define RT_SERIAL_CONFIG_DEFAULT { 19200, 4096, 8, 1, 0 }
#define DATA_BITS_8 8
#define STOP_BITS_1 1
#define PARITY_NONE 0
#define RS232_UART_NAME "uart1"
#define RS232_RX_OPEN_FLAG RT_DEVICE_FLAG_DMA_RX
#define RS232_THREAD_STACK_SZ 4096
#define RS232_THREAD_PRIO 9
#define RS232_IDLE_TIMEOUT_MS 20
#define PARAM_SAVE_BEST_EFFORT 0
#define rt_snprintf snprintf
#define RT_ASSERT(x) assert(x)
#define LOG_D(...) ((void)0)
#define LOG_I(...) ((void)0)
#define LOG_W(...) ((void)0)
#define LOG_E(...) ((void)0)
#define RTM_EXPORT(x)
#define RT_Object_Class_Device 1

typedef int rt_err_t;
typedef int rt_bool_t;
typedef int rt_base_t;
typedef unsigned char rt_uint8_t;
typedef unsigned short rt_uint16_t;
typedef unsigned int rt_uint32_t;
typedef unsigned long rt_ubase_t;
typedef rt_uint32_t rt_tick_t;
typedef size_t rt_size_t;
typedef void *rt_thread_t;

struct rt_object { char name[RT_NAME_MAX]; };
struct rt_device_notify { void *dummy; };
struct rt_data_queue { int dummy; };
struct rt_completion { int dummy; };
struct serial_configure { rt_uint32_t baud_rate, bufsz, data_bits, stop_bits, parity; };
struct rt_serial_rx_fifo { rt_uint8_t *buffer; rt_uint16_t put_index, get_index; rt_bool_t is_full; };
struct rt_serial_rx_dma { rt_bool_t activated; };
struct rt_serial_tx_fifo { struct rt_completion completion; };
struct rt_serial_tx_dma { rt_bool_t activated; struct rt_data_queue data_queue; };
struct rt_serial_device;
struct rt_uart_ops {
    rt_err_t (*configure)(struct rt_serial_device *serial, struct serial_configure *cfg);
    rt_err_t (*control)(struct rt_serial_device *serial, int cmd, void *arg);
};
struct rt_device {
    struct rt_object parent;
    rt_uint16_t flag, open_flag;
    rt_uint8_t ref_count;
    rt_err_t (*init)(struct rt_device *dev);
    rt_err_t (*open)(struct rt_device *dev, rt_uint16_t oflag);
    rt_err_t (*close)(struct rt_device *dev);
    rt_err_t (*control)(struct rt_device *dev, int cmd, void *arg);
};
typedef struct rt_device *rt_device_t;
struct rt_serial_device {
    struct rt_device parent;
    const struct rt_uart_ops *ops;
    struct serial_configure config;
    void *serial_rx, *serial_tx;
    struct rt_device_notify rx_notify;
};
typedef struct {
    rt_uint32_t fe, pe, ore, dma_ovf, dma_req_err, dma_trn_err, dma_cursor_err, dma_op_fail;
    rt_uint32_t published, max_backlog, epoch;
    rt_bool_t dma_active, dma_quarantined;
} hc32_uart_rx_diag_t;
typedef struct {
    rt_uint32_t fe, pe, ore, dma_ovf, dma_err, dma_op_fail, published, max_backlog, epoch, total;
    rt_bool_t dma_active, dma_quarantined, rx_ready, valid;
} pc_rs232_rx_diag_t;

#define device_init  (dev->init)
#define device_open  (dev->open)
#define device_close (dev->close)

static struct rt_serial_device g_ser;
static rt_device_t _serial_dev = NULL;
static rt_bool_t _inited = RT_FALSE;
static rt_uint32_t _current_baud = 0U;
static rt_tick_t _last_activity_tick = 0U;
static int _sem_rx = 0, _mutex_tx = 0, _mutex_hw_op = 0;
static rt_thread_t _rx_thread = NULL;
static rt_bool_t s_baud_change_pending = RT_FALSE;

static int g_open_calls = 0, g_close_calls = 0, g_cfg_calls = 0, g_clr_calls = 0;
static int g_save_calls = 0, g_rx_ind_calls = 0, g_ovf_cb_calls = 0;
static int g_sem_detach_calls = 0, g_mutex_detach_calls = 0, g_thread_create_calls = 0, g_thread_start_calls = 0, g_thread_fail_left = 0;
static void (*g_ovf_cb_ptr)(void) = NULL;
static rt_err_t (*g_rx_ind_cb_ptr)(rt_device_t, rt_size_t) = NULL;
static int g_fail_open_ebusy_left = 0;
static int g_fail_close_ebusy_left = 0;
static int g_fail_hw_cfg_left = 0;
static int g_close_ok_then_fail = 0;
static int g_drv_active = 0, g_drv_quarantined = 0;
static int g_diag_read_calls = 0, g_diag_flip_left = 0;
static rt_uint32_t g_saved_baud = 256000U;
static rt_uint32_t g_hist_ovf = 7U;

static int rt_object_get_type(struct rt_object *o) { (void)o; return RT_Object_Class_Device; }
static void *rt_malloc(size_t n) { return calloc(1, n); }
static void rt_free(void *p) { free(p); }
static void *rt_memset(void *p, int v, size_t n) { return memset(p, v, n); }
static void *rt_memcpy(void *d, const void *s, size_t n) { return memcpy(d, s, n); }
static void rt_completion_init(struct rt_completion *c) { c->dummy = 0; }
static void rt_data_queue_init(struct rt_data_queue *q, int a, int b, void *c) { (void)q;(void)a;(void)b;(void)c; }
static void rt_data_queue_deinit(struct rt_data_queue *q) { (void)q; }
static rt_tick_t rt_tick_get(void) { return 100U; }
static rt_base_t rt_hw_interrupt_disable(void) { return 0; }
static void rt_hw_interrupt_enable(rt_base_t l) { (void)l; }
static void rt_sem_init(int *s, const char *n, int v, int f) { (void)s;(void)n;(void)v;(void)f; }
static void rt_sem_detach(int *s) { (void)s; g_sem_detach_calls++; }
static void rt_mutex_init(int *m, const char *n, int f) { (void)m;(void)n;(void)f; }
static void rt_mutex_detach(int *m) { (void)m; g_mutex_detach_calls++; }
static rt_thread_t rt_thread_create(const char *n, void (*e)(void*), void *p, int sz, int pr, int t) {
    (void)n;(void)e;(void)p;(void)sz;(void)pr;(void)t;
    g_thread_create_calls++;
    if (g_thread_fail_left > 0) { g_thread_fail_left--; return NULL; }
    return (rt_thread_t)1;
}
static void rt_thread_startup(rt_thread_t t) { (void)t; g_thread_start_calls++; }
static void rs232_rx_thread_entry(void *p) { (void)p; }
static rt_err_t rs232_rx_ind(rt_device_t d, rt_size_t s) { (void)d;(void)s; return RT_EOK; }
static void pc_rs232_on_dma_ovf(void) {}
static void hc32_uart_register_ovf_cb(const char *n, void (*cb)(void)) { (void)n; g_ovf_cb_ptr = cb; g_ovf_cb_calls++; }
static void rt_device_set_rx_indicate(rt_device_t d, rt_err_t (*cb)(rt_device_t, rt_size_t)) { (void)d; g_rx_ind_cb_ptr = cb; g_rx_ind_calls++; }
static rt_device_t rt_device_find(const char *n) { return strcmp(n, "uart1") == 0 ? &g_ser.parent : NULL; }
static rt_uint32_t param_get_rs232_baud(void) { return g_saved_baud; }
static rt_bool_t param_baud_is_valid(rt_uint32_t b) { return b == 9600 || b == 19200 || b == 38400 || b == 57600 || b == 115200 || b == 128000 || b == 256000; }
static rt_err_t param_set_rs232_baud(rt_uint32_t b, int pol) { (void)pol; g_save_calls++; g_saved_baud = b; return RT_EOK; }
static const char *persisted_text(rt_bool_t ok) { return ok ? "true" : "false"; }
static void cmd_error(char *out, rt_size_t sz, unsigned code) { snprintf(out, sz, "\r\n+MCUERROR:%u\r\nERROR\r\n", code); }
static rt_uint32_t pc_rs232_get_baudrate(void) { return _current_baud; }
static rt_err_t pc_rs232_set_baudrate_locked(rt_uint32_t baud_rate);
static rt_err_t pc_rs232_set_baudrate(rt_uint32_t b) { return pc_rs232_set_baudrate_locked(b); }
static rt_err_t rt_device_control(rt_device_t d, int cmd, void *arg) { return d->control(d, cmd, arg); }
static rt_bool_t hc32_uart_get_rx_diag(const char *n, hc32_uart_rx_diag_t *out) {
    (void)n;
    g_diag_read_calls++;
    memset(out, 0, sizeof(*out));
    out->dma_ovf = g_hist_ovf;
    out->epoch = g_hist_ovf;
    out->dma_active = (g_drv_active && !g_drv_quarantined) ? RT_TRUE : RT_FALSE;
    out->dma_quarantined = g_drv_quarantined ? RT_TRUE : RT_FALSE;
    if (g_diag_flip_left > 0) {
        g_diag_flip_left--;
        g_ser.parent.open_flag ^= RT_DEVICE_OFLAG_QUARANTINE;
    }
    return RT_TRUE;
}
static rt_err_t mock_init(rt_device_t d) { (void)d; return RT_EOK; }
static rt_err_t mock_configure(struct rt_serial_device *s, struct serial_configure *c) {
    (void)s; (void)c;
    if (g_drv_quarantined) return -RT_EBUSY;
    if (g_fail_hw_cfg_left > 0) { g_fail_hw_cfg_left--; return -RT_ERROR; }
    return RT_EOK;
}
static rt_err_t mock_control(struct rt_serial_device *s, int cmd, void *arg) {
    (void)s;
    rt_ubase_t a = (rt_ubase_t)arg;
    if (cmd == RT_DEVICE_CTRL_CONFIG && a == RT_DEVICE_FLAG_DMA_RX) {
        g_cfg_calls++;
        if (g_drv_quarantined) return -RT_EBUSY;
        if (g_fail_open_ebusy_left > 0) {
            g_fail_open_ebusy_left--;
            g_drv_active = 0; g_drv_quarantined = 1;
            return -RT_EBUSY;
        }
        g_drv_active = 1; g_drv_quarantined = 0;
        return RT_EOK;
    }
    if (cmd == RT_DEVICE_CTRL_CLR_INT && a == RT_DEVICE_FLAG_DMA_RX) {
        g_clr_calls++;
        if (g_close_ok_then_fail > 0) {
            g_close_ok_then_fail--;
            g_drv_active = 0; g_drv_quarantined = 0;
            return RT_EOK;
        }
        if (g_fail_close_ebusy_left > 0) {
            g_fail_close_ebusy_left--;
            g_drv_active = 0; g_drv_quarantined = 1;
            return -RT_EBUSY;
        }
        g_drv_active = 0; g_drv_quarantined = 0;
        return RT_EOK;
    }
    return RT_EOK;
}
"""
    app_main = r"""
static const struct rt_uart_ops g_app_ops = { mock_configure, mock_control };
static void reset_ser(void) {
    memset(&g_ser, 0, sizeof(g_ser));
    strncpy(g_ser.parent.parent.name, "uart1", RT_NAME_MAX - 1);
    g_ser.parent.flag = RT_DEVICE_FLAG_RDWR | RT_DEVICE_FLAG_DMA_RX;
    g_ser.parent.init = mock_init;
    g_ser.parent.open = rt_serial_open;
    g_ser.parent.close = rt_serial_close;
    g_ser.parent.control = rt_serial_control;
    g_ser.ops = &g_app_ops;
    g_ser.config.baud_rate = 19200U;
    g_ser.config.bufsz = 4096U;
    _serial_dev = NULL; _inited = RT_FALSE; _current_baud = 0U;
    g_open_calls = g_close_calls = g_cfg_calls = g_clr_calls = g_save_calls = 0;
    g_sem_detach_calls = g_mutex_detach_calls = g_thread_create_calls = g_thread_start_calls = g_thread_fail_left = 0;
    g_ovf_cb_ptr = NULL; g_rx_ind_cb_ptr = NULL;
    g_fail_open_ebusy_left = g_fail_close_ebusy_left = g_fail_hw_cfg_left = g_close_ok_then_fail = 0;
    g_drv_active = g_drv_quarantined = g_diag_read_calls = g_diag_flip_left = 0;
}

int main(void) {
    pc_rs232_rx_diag_t diag;
    char out[256];

    /* A1. Startup first open returns -RT_EBUSY, close succeeds -> same pc_rs232_init() retries and succeeds! */
    reset_ser();
    g_fail_open_ebusy_left = 1;
    assert(pc_rs232_init() == RT_EOK);
    assert(_inited == RT_TRUE && _current_baud == 256000U);
    assert(pc_rs232_is_rx_ready() == RT_TRUE);
    assert(g_cfg_calls == 2 && g_clr_calls == 1 && g_ser.parent.ref_count == 1);

    /* A2. Startup open -RT_EBUSY AND close -RT_EBUSY -> returns -RT_EBUSY, _inited=0, _current_baud=0, RX not ready */
    reset_ser();
    g_fail_open_ebusy_left = 1;
    g_fail_close_ebusy_left = 1;
    assert(pc_rs232_init() == -RT_EBUSY);
    assert(_inited == RT_FALSE && _current_baud == 0U && pc_rs232_is_rx_ready() == RT_FALSE);
    assert(g_ser.serial_rx != NULL && (g_ser.parent.open_flag & RT_DEVICE_OFLAG_QUARANTINE) != 0);
    /* Cleanup for leak-free test */
    assert(rt_device_close(&g_ser.parent) == RT_EOK && g_ser.serial_rx == NULL);

    /* A3a. Close fails directly during baud recovery: cfg=1, clr=1, FIFO kept, save=0, same-baud rejected. */
    reset_ser();
    assert(pc_rs232_init() == RT_EOK);
    assert(_current_baud == 256000U && pc_rs232_is_rx_ready() == RT_TRUE);
    void *orig_fifo = g_ser.serial_rx;
    g_fail_hw_cfg_left = 1;
    g_fail_close_ebusy_left = 1;
    assert(pc_rs232_set_baudrate_locked(115200U) == -RT_EBUSY);
    assert(g_cfg_calls == 1 && g_clr_calls == 1 && g_ser.serial_rx == orig_fifo);
    assert(g_fail_close_ebusy_left == 0 && g_save_calls == 0);
    assert(pc_rs232_is_rx_ready() == RT_FALSE);
    assert(pc_rs232_get_rx_diag(&diag) == RT_TRUE);
    assert(diag.dma_ovf == g_hist_ovf && diag.dma_active == RT_FALSE && diag.dma_quarantined == RT_TRUE && diag.rx_ready == RT_FALSE);
    s_baud_change_pending = RT_TRUE;
    mcu_local_cmd_complete_baud(256000U, RT_TRUE, out, sizeof(out));
    assert(g_save_calls == 0 && strstr(out, "APPLIED") == NULL && strstr(out, "+MCUERROR:3") != NULL);
    assert(pc_rs232_set_baudrate_locked(115200U) == RT_EOK);
    assert(_current_baud == 115200U && pc_rs232_is_rx_ready() == RT_TRUE && g_ser.parent.ref_count == 1);
    assert(rt_device_close(&g_ser.parent) == RT_EOK);

    /* A3b. Close succeeds, reopen hits -RT_EBUSY, subsequent cleanup fails:
     *      cfg=2, clr=2, g_fail_open_ebusy_left==0, g_fail_close_ebusy_left==0, FIFO kept, save=0! */
    reset_ser();
    assert(pc_rs232_init() == RT_EOK);
    g_fail_hw_cfg_left = 1;
    g_close_ok_then_fail = 1;    /* 1st close succeeds */
    g_fail_open_ebusy_left = 1;  /* reopen fails -RT_EBUSY */
    g_fail_close_ebusy_left = 1; /* cleanup close fails -RT_EBUSY */
    assert(pc_rs232_set_baudrate_locked(115200U) == -RT_EBUSY);
    assert(g_cfg_calls == 2 && g_clr_calls == 2);
    assert(g_fail_open_ebusy_left == 0 && g_fail_close_ebusy_left == 0 && g_ser.serial_rx != NULL);
    assert(pc_rs232_is_rx_ready() == RT_FALSE);
    assert(pc_rs232_get_rx_diag(&diag) == RT_TRUE && diag.dma_quarantined == RT_TRUE && diag.rx_ready == RT_FALSE);
    s_baud_change_pending = RT_TRUE;
    mcu_local_cmd_complete_baud(256000U, RT_TRUE, out, sizeof(out));
    assert(g_save_calls == 0 && strstr(out, "APPLIED") == NULL && strstr(out, "+MCUERROR:3") != NULL);

    /* A4. Underlying DMA recovers -> VERY FIRST pc_rs232_set_baudrate_locked() completes cleanup+config+open+rx_ready! */
    assert(pc_rs232_set_baudrate_locked(115200U) == RT_EOK);
    assert(_current_baud == 115200U && pc_rs232_is_rx_ready() == RT_TRUE);
    assert(g_ser.parent.ref_count == 1 && (g_ser.parent.open_flag & RT_DEVICE_OFLAG_QUARANTINE) == 0);
    /* Verify single-snapshot retry when open_flag shifts once (must read 2 times, return valid + rx_ready=0) */
    g_diag_read_calls = 0;
    g_diag_flip_left = 1;
    assert(pc_rs232_get_rx_diag(&diag) == RT_TRUE && diag.valid == RT_TRUE && diag.rx_ready == RT_FALSE);
    assert(g_diag_read_calls == 2);
    /* Restore flipped flag in mock */
    g_ser.parent.open_flag ^= RT_DEVICE_OFLAG_QUARANTINE;
    /* Verify 3 consecutive flips fail cleanly (must read 3 times, return FALSE, valid=0, rx_ready=0) */
    g_diag_read_calls = 0;
    g_diag_flip_left = 3;
    assert(pc_rs232_get_rx_diag(&diag) == RT_FALSE && diag.valid == RT_FALSE && diag.rx_ready == RT_FALSE);
    assert(g_diag_read_calls == 3);
    /* Restore odd flip */
    g_ser.parent.open_flag ^= RT_DEVICE_OFLAG_QUARANTINE;
    assert(pc_rs232_get_rx_diag(&diag) == RT_TRUE && diag.rx_ready == RT_TRUE && diag.dma_active == RT_TRUE && diag.dma_quarantined == RT_FALSE);

    /* Same-baud command now succeeds! */
    s_baud_change_pending = RT_TRUE;
    mcu_local_cmd_complete_baud(115200U, RT_TRUE, out, sizeof(out));
    assert(g_save_calls == 1 && strstr(out, "\"state\":\"APPLIED\"") != NULL);
    assert(rt_device_close(&g_ser.parent) == RT_EOK);

    /* A5. rt_thread_create() failure revokes BOTH callbacks, cleans up sync primitives & device; retry leaves 1 ref & 1 thread! */
    reset_ser();
    g_thread_fail_left = 1;
    assert(pc_rs232_init() == -RT_ERROR);
    assert(_inited == RT_FALSE && _current_baud == 0U && g_ser.parent.ref_count == 0 && g_ser.serial_rx == NULL);
    assert(g_ovf_cb_ptr == NULL && g_rx_ind_cb_ptr == NULL);
    assert(g_sem_detach_calls == 1 && g_mutex_detach_calls == 2 && g_clr_calls == 1 && g_thread_start_calls == 0);
    assert(pc_rs232_init() == RT_EOK);
    assert(_inited == RT_TRUE && g_ser.parent.ref_count == 1 && g_thread_start_calls == 1 && pc_rs232_is_rx_ready() == RT_TRUE);
    assert(g_ovf_cb_ptr == pc_rs232_on_dma_ovf && g_rx_ind_cb_ptr == rs232_rx_ind);
    assert(rt_device_close(&g_ser.parent) == RT_EOK);

    /* A5b. rt_thread_create() failure + close returns -RT_EBUSY: no thread started, callbacks NULL, FIFO quarantined;
     *      retry pc_rs232_init() cleans up and succeeds with exactly 1 ref & 1 thread start! */
    reset_ser();
    g_thread_fail_left = 1;
    g_fail_close_ebusy_left = 1;
    assert(pc_rs232_init() == -RT_EBUSY);
    void *q_init = g_ser.serial_rx;
    assert(_inited == RT_FALSE && _current_baud == 0U && g_ser.parent.ref_count == 0 && q_init != NULL);
    assert((g_ser.parent.open_flag & RT_DEVICE_OFLAG_QUARANTINE) != 0);
    assert(g_ovf_cb_ptr == NULL && g_rx_ind_cb_ptr == NULL);
    assert(g_thread_create_calls == 1 && g_thread_start_calls == 0);
    assert(pc_rs232_init() == RT_EOK);
    assert(_inited == RT_TRUE && g_ser.parent.ref_count == 1 && g_thread_start_calls == 1 && pc_rs232_is_rx_ready() == RT_TRUE);
    assert(g_ovf_cb_ptr == pc_rs232_on_dma_ovf && g_rx_ind_cb_ptr == rs232_rx_ind);
    assert(rt_device_close(&g_ser.parent) == RT_EOK);
    printf("PASS: test_serial_dma_lifecycle app-layer (init retry, init EBUSY baud=0, A3a/A3b split, diag 2x/3x retry, A5/A5b cb revoke)\n");
    return 0;
}
"""
    src_txt = "\n".join([app_prefix, fn_ser_open, fn_ser_close, fn_ser_ctrl, fn_dev_open, fn_dev_close,
                         fn_rs_init, fn_rs_set, fn_rs_ready, fn_rs_diag, fn_cmd_done, app_main])
    with tempfile.TemporaryDirectory() as td:
        src = Path(td) / "t_app.c"
        exe = Path(td) / "t_app.exe"
        src.write_text(src_txt, encoding="utf-8")
        subprocess.check_call([cc, "-Wall", "-Wextra", "-Werror", "-Wno-unused-function", "-Wno-unused-parameter", str(src), "-o", str(exe)])
        subprocess.check_call([str(exe)])


def main():
    assert_production_guards()
    harness = build_harness()
    cc = os.environ.get("CC") or shutil.which("gcc") or shutil.which("clang") or shutil.which("cc")
    if not cc:
        raise SystemExit("No C compiler found")
    with tempfile.TemporaryDirectory() as td:
        src = Path(td) / "t.c"
        exe = Path(td) / "t.exe"
        src.write_text(harness, encoding="utf-8")
        subprocess.check_call([cc, "-Wall", "-Wextra", "-Werror", "-Wno-unused-function", "-Wno-unused-parameter", str(src), "-o", str(exe)])
        subprocess.check_call([str(exe)])
    run_app_layer_test(cc)


if __name__ == "__main__":
    main()
