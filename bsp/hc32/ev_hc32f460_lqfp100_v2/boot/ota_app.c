/* Copyright (c) 2026, youyoutech.
 * SPDX-License-Identifier: Apache-2.0
 */
#include <stdint.h>
#include <string.h>
#include "ota_app.h"
#include "ota_layout.h"
#include "ota_build_id.h"
#include "flash_map_backend/flash_map_backend.h"

static const uint8_t build_id[] = NTN_OTA_BUILD_ID;
static const uint8_t boot_magic[16] =
{
    0x77, 0xc2, 0x95, 0xf3, 0x60, 0xd2, 0xef, 0x7f,
    0x35, 0x52, 0x50, 0x0f, 0x2c, 0xb6, 0x79, 0x80
};

void ntn_ota_get_build_id(char out[33])
{
    static const char hex[] = "0123456789abcdef";
    for (unsigned i = 0; i < sizeof(build_id); ++i)
    {
        out[2 * i] = hex[build_id[i] >> 4];
        out[2 * i + 1] = hex[build_id[i] & 15U];
    }
    out[32] = 0;
}

static int read_mark(const struct flash_area *area, uint32_t *word)
{
    uint8_t magic[sizeof(boot_magic)];
    return flash_area_read(area, NTN_OTA_SLOT_SIZE - sizeof(magic), magic, sizeof(magic)) ||
           memcmp(magic, boot_magic, sizeof(magic)) ||
           flash_area_read(area, NTN_OTA_IMAGE_OK_OFF, word, sizeof(*word));
}

bool ntn_ota_is_confirmed(void)
{
    const struct flash_area *area;
    uint32_t word;
    return !flash_area_open(FLASH_AREA_IMAGE_PRIMARY(0), &area) &&
           !read_mark(area, &word) && word == 0xFFFFFF01UL;
}

bool ntn_ota_confirm(void)
{
    const struct flash_area *area;
    uint32_t mark, copied;
    const uint32_t confirmed = 0xFFFFFF01UL;

    if (flash_area_open(FLASH_AREA_IMAGE_PRIMARY(0), &area) || read_mark(area, &mark))
        return false;
    if (mark == confirmed)
        return true;
    return mark == UINT32_MAX &&
           !flash_area_read(area, NTN_OTA_IMAGE_OK_OFF - 8U, &copied, sizeof(copied)) &&
           copied == 0xFFFFFF01UL &&
           !flash_area_write(area, NTN_OTA_IMAGE_OK_OFF, &confirmed, sizeof(confirmed)) &&
           ntn_ota_is_confirmed();
}

#ifdef NTN_OTA_APP_VERIFY
#include "ota_power.h"
#ifdef NTN_OTA_HOST_TEST
void ntn_ota_feed_watchdog(void);
#else
#include "ota_watchdog.h"
#ifdef __RTTHREAD__
#include <rtthread.h>
#include "task_wdt.h"
#endif
#endif
#include "bootutil/bootutil.h"
#include "bootutil/bootutil_public.h"
#include "bootutil/boot_public_hooks.h"
#include "bootutil/image.h"
#include "bootutil/fault_injection_hardening.h"
#include "bootutil_priv.h"
#include "tinycrypt/constants.h"
#include "tinycrypt/sha256.h"
#include "tinycrypt/ecc_platform_specific.h"

void ntn_ota_log_error(const char *format, ...)
{
    (void)format;
}

void ntn_ota_mcuboot_watchdog_feed(void)
{
#if defined(__RTTHREAD__) && !defined(NTN_OTA_HOST_TEST)
    task_wdt_heartbeat_by_name("ble");
    rt_thread_yield();
#endif
    ntn_ota_feed_watchdog();
}

int default_CSPRNG(uint8_t *dest, unsigned int size)
{
    (void)dest;
    (void)size;
    return 0;
}

uint32_t bootutil_max_image_size(struct boot_loader_state *state, const struct flash_area *fap)
{
    (void)state;
    (void)fap;
    return NTN_OTA_PACKAGE_MAX;
}

int boot_read_swap_state_primary_slot_hook(int image, struct boot_swap_state *state)
{
    (void)image;
    (void)state;
    return BOOT_HOOK_REGULAR;
}

fih_ret boot_fih_memequal(const void *s1, const void *s2, size_t n)
{
    const uint8_t *a = (const uint8_t *)s1;
    const uint8_t *b = (const uint8_t *)s2;
    uint8_t diff = 0U;

    for (size_t i = 0U; i < n; ++i) {
        diff |= (uint8_t)(a[i] ^ b[i]);
    }
    return (diff == 0U) ? FIH_SUCCESS : FIH_FAILURE;
}

static bool bt_ota_compatible(const struct flash_area *area,
                              const struct image_header *header,
                              const uint8_t expected_build_id[16])
{
    uint32_t descriptor[16];
    uint32_t vector[2];
    uint32_t entry;

    if (header->ih_magic != IMAGE_MAGIC || header->ih_hdr_size != NTN_OTA_HEADER_SIZE ||
        header->ih_flags != 0U || header->ih_img_size > NTN_OTA_APP_MAX ||
        header->ih_img_size < NTN_OTA_DESCRIPTOR_OFF + sizeof(descriptor) ||
        flash_area_read(area, NTN_OTA_HEADER_SIZE, vector, sizeof(vector)) ||
        flash_area_read(area, NTN_OTA_HEADER_SIZE + NTN_OTA_DESCRIPTOR_OFF,
                        descriptor, sizeof(descriptor))) {
        return false;
    }

    entry = vector[1] & ~1UL;
    if (memcmp(descriptor, "NTHC", 4U) != 0 || descriptor[1] != 0x00400001UL ||
        descriptor[2] != NTN_OTA_PRODUCT_ID || descriptor[3] != NTN_OTA_LAYOUT_ID ||
        descriptor[4] > NTN_OTA_HW_REV || NTN_OTA_HW_REV > descriptor[5] ||
        descriptor[6] != NTN_OTA_BOOT_ABI ||
        (vector[0] & 7U) != 0U || vector[0] <= 0x1FFF8018UL ||
        vector[0] > 0x20027000UL || (vector[1] & 1U) == 0U ||
        entry < NTN_OTA_APP_VECTOR || entry >= NTN_OTA_APP_VECTOR + header->ih_img_size) {
        return false;
    }
    if (expected_build_id != NULL && memcmp(&descriptor[7], expected_build_id, 16U) != 0) {
        return false;
    }
    return true;
}

static uint32_t bt_ota_image_extent(const struct flash_area *area,
                                    struct image_header *hdr,
                                    const uint8_t expected_build_id[16])
{
    struct image_tlv_info tlv;
    uint32_t off;

    if (flash_area_read(area, 0U, hdr, sizeof(*hdr)) ||
        !bt_ota_compatible(area, hdr, expected_build_id) ||
        hdr->ih_protect_tlv_size > NTN_OTA_TLV_MAX) {
        return 0U;
    }
    off = NTN_OTA_HEADER_SIZE + hdr->ih_img_size + hdr->ih_protect_tlv_size;
    if (off > NTN_OTA_PACKAGE_MAX ||
        flash_area_read(area, off, &tlv, sizeof(tlv)) ||
        tlv.it_magic != IMAGE_TLV_INFO_MAGIC || tlv.it_tlv_tot < sizeof(tlv) ||
        tlv.it_tlv_tot > NTN_OTA_TLV_MAX - hdr->ih_protect_tlv_size ||
        tlv.it_tlv_tot > NTN_OTA_PACKAGE_MAX - off) {
        return 0U;
    }
    return off + tlv.it_tlv_tot;
}

/* Return codes: 0=OK, -1=BAD_IMAGE, -2=LOW_POWER, -3=COMMIT, -4=STORAGE */
int ntn_ota_bt_verify_and_stage(uint32_t total_size,
                                const uint8_t expected_sha256[32],
                                const uint8_t expected_build_id[16])
{
    static uint8_t work[1024];
    const struct flash_area *area = NULL;
    struct image_header hdr;
    struct tc_sha256_state_struct sha;
    uint8_t digest[32];
    uint32_t extent;
    uint32_t off;
    FIH_DECLARE(fih_rc, FIH_FAILURE);

    if (!ntn_ota_voltage_ok()) {
        return -2;
    }
    if (flash_area_open(FLASH_AREA_IMAGE_SECONDARY(0), &area) != 0) {
        return -4;
    }
    extent = bt_ota_image_extent(area, &hdr, expected_build_id);
    if (extent == 0U || extent != total_size) {
        flash_area_close(area);
        return -1;
    }

    /* Full downloaded package SHA-256 verification against caller's expected digest. */
    if (tc_sha256_init(&sha) != TC_CRYPTO_SUCCESS) {
        flash_area_close(area);
        return -1;
    }
    for (off = 0U; off < total_size; ) {
        uint32_t chunk = (total_size - off > sizeof(work)) ? (uint32_t)sizeof(work) : (total_size - off);
        if (flash_area_read(area, off, work, chunk) != 0) {
            flash_area_close(area);
            return -4;
        }
        if (tc_sha256_update(&sha, work, chunk) != TC_CRYPTO_SUCCESS) {
            flash_area_close(area);
            return -1;
        }
        off += chunk;
        if ((off & 0x3FFFU) == 0U) {
            ntn_ota_mcuboot_watchdog_feed();
        }
    }
    if (tc_sha256_final(digest, &sha) != TC_CRYPTO_SUCCESS ||
        (expected_sha256 != NULL && memcmp(digest, expected_sha256, 32U) != 0)) {
        flash_area_close(area);
        return -1;
    }

    /* Official MCUboot 2.4.0 ECDSA P-256 image & TLV verification. */
    ntn_ota_mcuboot_watchdog_feed();
    FIH_CALL(bootutil_img_validate, fih_rc, NULL, &hdr, area, work, sizeof(work), NULL, 0, NULL);
    flash_area_close(area);
    if (!FIH_EQ(fih_rc, FIH_SUCCESS)) {
        return -1;
    }

    /* Official MCUboot public API: schedule one-time trial boot (permanent=0). */
    ntn_ota_clear_power_fault();
    if (!ntn_ota_voltage_ok()) {
        return -2;
    }
    if (boot_set_pending(0) != 0) {
        return ntn_ota_last_power_fault() ? -2 : -3;
    }
    return 0;
}
#else
int ntn_ota_bt_verify_and_stage(uint32_t total_size,
                                const uint8_t expected_sha256[32],
                                const uint8_t expected_build_id[16])
{
    (void)total_size;
    (void)expected_sha256;
    (void)expected_build_id;
    return -1;
}
#endif
