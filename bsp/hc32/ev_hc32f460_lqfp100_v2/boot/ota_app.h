/* SPDX-License-Identifier: Apache-2.0 */
#ifndef NTN_OTA_APP_H
#define NTN_OTA_APP_H

#include <stdbool.h>
#include <stdint.h>

bool ntn_ota_is_confirmed(void);
bool ntn_ota_confirm(void);
void ntn_ota_get_build_id(char out[33]);
int  ntn_ota_bt_verify_and_stage(uint32_t total_size,
                                 const uint8_t expected_sha256[32],
                                 const uint8_t expected_build_id[16]);
#endif
