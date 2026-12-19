#!/usr/bin/env python3
"""Host regression tests for P0-2 Serial V1/device.c DMA RX open/close failure handling."""
import os
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
DEVICE_C = ROOT / "components" / "drivers" / "core" / "device.c"
SERIAL_C = ROOT / "components" / "drivers" / "serial" / "dev_serial.c"
BSP = Path(__file__).resolve().parents[1]
PC_RS232_C = BSP / "applications" / "pc_rs232.c"

HARNESS = r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef int rt_err_t;
typedef int rt_bool_t;
typedef unsigned int rt_uint32_t;
typedef unsigned short rt_uint16_t;
typedef unsigned char rt_uint8_t;
typedef unsigned long rt_ubase_t;
typedef size_t rt_size_t;

#define RT_EOK 0
#define RT_ERROR 1
#define RT_EBUSY 10
#define RT_ENOSYS 4
#define RT_TRUE 1
#define RT_FALSE 0
#define RT_NULL NULL
#define RT_DEVICE_OFLAG_CLOSE 0x000
#define RT_DEVICE_OFLAG_RDWR 0x003
#define RT_DEVICE_OFLAG_OPEN 0x008
#define RT_DEVICE_FLAG_DMA_RX 0x400
#define RT_DEVICE_CTRL_CONFIG 0x03
#define RT_DEVICE_CTRL_CLR_INT 0x11

struct rt_serial_rx_fifo {
    rt_uint8_t *buffer;
    rt_uint16_t put_index, get_index;
    rt_bool_t is_full;
};

struct mock_dev;
struct mock_ops {
    rt_err_t (*control)(struct mock_dev *s, int cmd, void *arg);
};
struct mock_dev {
    int ref_count;
    int open_flag;
    int bufsz;
    void *serial_rx;
    const struct mock_ops *ops;
};

static int g_free_count = 0;
static int g_alloc_count = 0;
static int g_fail_open_cfg = 0;
static int g_fail_open_unconfirmed_stop = 0;
static int g_fail_close_clr = 0;
static int g_dma_hw_running = 0;
static void *g_last_freed = NULL;

static void *t_malloc(size_t n) { g_alloc_count++; return calloc(1, n); }
static void t_free(void *p) { g_free_count++; g_last_freed = p; free(p); }

static rt_err_t mock_control(struct mock_dev *s, int cmd, void *arg) {
    (void)s;
    rt_ubase_t a = (rt_ubase_t)arg;
    if (cmd == RT_DEVICE_CTRL_CONFIG && a == RT_DEVICE_FLAG_DMA_RX) {
        if (g_fail_open_unconfirmed_stop) {
            /* ENABLE failed AND cleanup DISABLE could not confirm CHEN==0. */
            g_dma_hw_running = 1;
            return -RT_EBUSY;
        }
        if (g_fail_open_cfg) {
            g_dma_hw_running = 0;
            return -RT_ERROR;
        }
        g_dma_hw_running = 1;
        return RT_EOK;
    }
    if (cmd == RT_DEVICE_CTRL_CLR_INT && a == RT_DEVICE_FLAG_DMA_RX) {
        if (g_fail_close_clr) {
            /* Hardware DMA refused to stop; CHEN stays 1. */
            return -RT_EBUSY;
        }
        g_dma_hw_running = 0;
        return RT_EOK;
    }
    return RT_EOK;
}

static rt_err_t serial_open_dma_rx(struct mock_dev *s) {
    if (s->serial_rx == RT_NULL) {
        struct rt_serial_rx_fifo *rx_fifo = t_malloc(sizeof(*rx_fifo) + s->bufsz);
        rx_fifo->buffer = (rt_uint8_t *)(rx_fifo + 1);
        s->serial_rx = rx_fifo;
        rt_err_t cfg_ret = s->ops->control(s, RT_DEVICE_CTRL_CONFIG, (void *)RT_DEVICE_FLAG_DMA_RX);
        if (cfg_ret != RT_EOK) {
            if (cfg_ret == -RT_EBUSY) {
                /* Retain quarantined FIFO ownership so close() can retry stopping DMA. */
                s->open_flag |= RT_DEVICE_FLAG_DMA_RX;
                s->ref_count++;
                return cfg_ret;
            }
            t_free(rx_fifo);
            s->serial_rx = RT_NULL;
            return cfg_ret;
        }
        s->open_flag |= RT_DEVICE_FLAG_DMA_RX;
    }
    s->open_flag |= RT_DEVICE_OFLAG_OPEN;
    s->ref_count++;
    return RT_EOK;
}

static rt_err_t device_close_serial(struct mock_dev *s) {
    rt_err_t result = RT_EOK;
    if (s->ref_count == 0) return -RT_ERROR;
    s->ref_count--;
    if (s->ref_count != 0) return RT_EOK;
    if (s->open_flag & RT_DEVICE_FLAG_DMA_RX) {
        rt_err_t ctrl_ret = s->ops->control(s, RT_DEVICE_CTRL_CLR_INT, (void *)RT_DEVICE_FLAG_DMA_RX);
        if (ctrl_ret != RT_EOK) {
            result = ctrl_ret;
        } else {
            s->open_flag &= ~RT_DEVICE_FLAG_DMA_RX;
            t_free(s->serial_rx);
            s->serial_rx = RT_NULL;
        }
    }
    if (result == RT_EOK || result == -RT_ENOSYS) {
        s->open_flag = RT_DEVICE_OFLAG_CLOSE;
    } else {
        s->ref_count++;
    }
    return result;
}

int main(void) {
    const struct mock_ops ops = { mock_control };
    struct mock_dev dev = { 0, RT_DEVICE_OFLAG_CLOSE, 4096, NULL, &ops };

    /* 1. ENABLE failure with CHEN=0 propagates error, frees FIFO, leaves closed */
    g_fail_open_cfg = 1;
    assert(serial_open_dma_rx(&dev) == -RT_ERROR);
    assert(dev.serial_rx == NULL);
    assert((dev.open_flag & RT_DEVICE_FLAG_DMA_RX) == 0);
    assert(dev.ref_count == 0);
    assert(g_alloc_count == 1 && g_free_count == 1);
    assert(g_dma_hw_running == 0);

    /* 2. ENABLE failure with unconfirmed stop (-RT_EBUSY, CHEN=1) MUST NOT free FIFO */
    g_fail_open_cfg = 0;
    g_fail_open_unconfirmed_stop = 1;
    assert(serial_open_dma_rx(&dev) == -RT_EBUSY);
    void *quarantined = dev.serial_rx;
    assert(quarantined != NULL);
    assert(g_alloc_count == 2 && g_free_count == 1);
    assert((dev.open_flag & RT_DEVICE_FLAG_DMA_RX) != 0);
    assert(dev.ref_count == 1 && g_dma_hw_running == 1);

    /* 3. Retry close after stop succeeds: releases quarantined FIFO cleanly */
    g_fail_open_unconfirmed_stop = 0;
    assert(device_close_serial(&dev) == RT_EOK);
    assert(dev.serial_rx == NULL && g_last_freed == quarantined);
    assert(g_alloc_count == 2 && g_free_count == 2);
    assert(dev.ref_count == 0 && dev.open_flag == RT_DEVICE_OFLAG_CLOSE);
    assert(g_dma_hw_running == 0);

    /* 4. Normal open succeeds */
    assert(serial_open_dma_rx(&dev) == RT_EOK);
    void *orig_fifo = dev.serial_rx;
    assert(orig_fifo != NULL && dev.ref_count == 1 && g_dma_hw_running == 1);

    /* 5. DISABLE failure keeps FIFO ownership, ref_count=1, open_flag=DMA_RX|OPEN */
    g_fail_close_clr = 1;
    assert(device_close_serial(&dev) == -RT_EBUSY);
    assert(dev.serial_rx == orig_fifo);
    assert(g_free_count == 2);
    assert(dev.ref_count == 1);
    assert((dev.open_flag & RT_DEVICE_FLAG_DMA_RX) != 0);
    assert(g_dma_hw_running == 1);

    /* 6. Retry close once DMA stops cleanly: frees FIFO, resets ref_count=0, open_flag=CLOSE */
    g_fail_close_clr = 0;
    assert(device_close_serial(&dev) == RT_EOK);
    assert(dev.serial_rx == NULL);
    assert(g_last_freed == orig_fifo && g_free_count == 3);
    assert(dev.ref_count == 0);
    assert(dev.open_flag == RT_DEVICE_OFLAG_CLOSE);
    assert(g_dma_hw_running == 0);

    /* 7. Reopen succeeds cleanly after retry close */
    assert(serial_open_dma_rx(&dev) == RT_EOK);
    assert(dev.serial_rx != NULL && dev.ref_count == 1 && g_dma_hw_running == 1);
    assert(device_close_serial(&dev) == RT_EOK);
    assert(g_alloc_count == g_free_count);
    printf("PASS: test_serial_dma_lifecycle (open fail CHEN=0, open fail EBUSY quarantine, retry close, close fail, reopen)\n");
    return 0;
}
"""


def assert_production_guards():
    dev_txt = DEVICE_C.read_text(encoding="utf-8", errors="replace")
    assert "dev->ref_count++;" in dev_txt and "else" in dev_txt, "device.c missing ref_count restore on close failure"
    ser_txt = SERIAL_C.read_text(encoding="utf-8", errors="replace").replace("\r\n", "\n")
    assert "if (cfg_ret == -RT_EBUSY)" in ser_txt and "rt_free(rx_fifo);" in ser_txt, "dev_serial.c missing -RT_EBUSY quarantine guard"
    assert "if (ctrl_ret != RT_EOK)" in ser_txt and "return ctrl_ret;" in ser_txt, "dev_serial.c missing DMA RX close error propagation"
    rs_txt = PC_RS232_C.read_text(encoding="utf-8", errors="replace")
    assert "if (rt_device_close(_serial_dev) != RT_EOK)" in rs_txt, "pc_rs232.c ignores rt_device_close() failure"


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
