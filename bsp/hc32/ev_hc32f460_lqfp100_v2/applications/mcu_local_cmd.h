/* SPDX-License-Identifier: Apache-2.0 */

#ifndef __MCU_LOCAL_CMD_H__
#define __MCU_LOCAL_CMD_H__

#include <rtthread.h>

typedef enum
{
    MCU_CMD_ACTION_NONE = 0,
    MCU_CMD_ACTION_APPLY_RS232_BAUD,
    MCU_CMD_ACTION_ENTER_PC_CONFIG,
    MCU_CMD_ACTION_EXIT_PC_CONFIG,
    MCU_CMD_ACTION_REBOOT,
    MCU_CMD_ACTION_OTA_BOOT,
    MCU_CMD_ACTION_NTN_UPGRADE,
    MCU_CMD_ACTION_BAUD_PROBE_ENTER,
    MCU_CMD_ACTION_BAUD_PROBE_RESTORE
} mcu_cmd_action_type_t;

typedef struct
{
    mcu_cmd_action_type_t type;
    rt_uint32_t value;
    char sid[12];
    rt_uint32_t txn_seq;
} mcu_cmd_action_t;

typedef enum
{
    MCU_CMD_CHANNEL_RS232 = 0,
    MCU_CMD_CHANNEL_BLE
} mcu_cmd_channel_t;

/*
 * Execute one CR-stripped AT line.
 * Return RT_TRUE only when the line exactly matches a registered local command.
 */
rt_bool_t mcu_local_cmd_execute(const rt_uint8_t *line, rt_size_t line_len,
                                char *response, rt_size_t response_size,
                                mcu_cmd_action_t *action);

rt_bool_t mcu_local_cmd_execute_ex(const rt_uint8_t *line, rt_size_t line_len,
                                   char *response, rt_size_t response_size,
                                   mcu_cmd_action_t *action,
                                   mcu_cmd_channel_t channel);

/* Finish an accepted baud change after flushing the old-rate response. */
void mcu_local_cmd_complete_baud(rt_uint32_t baud, rt_bool_t port_ready,
                                 char *out, rt_size_t out_size);

/* Call only after sending the command response, in thread context. */
void mcu_local_cmd_apply_reboot(const mcu_cmd_action_t *action);

/* Execute deferred RS232 baud-probe switch/restore and run periodic timeout poll. */
void mcu_local_cmd_apply_baud_probe(const mcu_cmd_action_t *action,
                                    char *response, rt_size_t response_size);
void mcu_local_cmd_baud_probe_poll(void);
rt_bool_t mcu_local_cmd_baud_probe_is_idle(void);
rt_bool_t mcu_local_cmd_baud_probe_is_active(void);
void mcu_local_get_uid_hex(char *out, rt_size_t out_size);

#endif /* __MCU_LOCAL_CMD_H__ */
