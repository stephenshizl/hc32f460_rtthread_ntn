/* Copyright (c) 2026, youyoutech.
 * SPDX-License-Identifier: Apache-2.0
 */
#ifndef NTN_OTA_APP_VERIFY_COMPAT_H
#define NTN_OTA_APP_VERIFY_COMPAT_H
#include "ota_asn1_config.h"

#if defined(__CC_ARM) || (defined(_MSC_VER) && !defined(__clang__))
#ifndef _Static_assert
#define NTN_SA_JOIN2(a, b) a##b
#define NTN_SA_JOIN(a, b)  NTN_SA_JOIN2(a, b)
#define _Static_assert(cond, msg) \
    typedef char NTN_SA_JOIN(ntn_sa_, __LINE__)[(cond) ? 1 : -1]
#endif

#if defined(_MSC_VER) && !defined(__clang__)
#ifndef __attribute__
#define __attribute__(x)
#endif
#endif

/* Pre-include MCUboot's FIH header and replace only FIH_LABEL on compilers
 * that do not accept GNU %= inline assembly syntax, keeping third-party code untouched. */
#include "bootutil/fault_injection_hardening.h"
#undef FIH_LABEL
#define FIH_LABEL(str) do { } while (0)
#endif

#endif
