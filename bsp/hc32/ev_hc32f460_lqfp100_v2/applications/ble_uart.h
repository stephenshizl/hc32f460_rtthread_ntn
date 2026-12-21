/* SPDX-License-Identifier: Apache-2.0 */
#ifndef __BLE_UART_H__
#define __BLE_UART_H__

#include "ctrl2_wire.h"
#include <rtthread.h>
#include <rtdevice.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BLE_UART_NAME              "uart4"
#define BLE_DEFAULT_BAUDRATE       BAUD_RATE_115200

rt_size_t ble_management_send(rt_uint8_t kind,rt_uint16_t id,const void *data,rt_uint16_t len);
int ble_uart_init(void);
rt_size_t ble_uart_send(const void *buf, rt_size_t len);
rt_size_t ble_ctrl2_send(rt_uint8_t type, rt_uint16_t request_id,
                         const void *payload, rt_uint16_t payload_len);

#ifdef __cplusplus
}
#endif
#endif
