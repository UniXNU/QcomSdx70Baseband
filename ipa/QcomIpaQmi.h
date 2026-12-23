/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * SM8550 IPA v5.5 INIT_DRIVER (0x21) QMI message builder.
 * Uses dynamic hardware IPA_FLAVOR_0 / IPA_SHARED_MEM_SIZE validation,
 * modem_route_count = 11 (end index 10), SMEM 0x81d00000 item 497 (0xb000).
 */
#ifndef QCOM_IPA_QMI_H
#define QCOM_IPA_QMI_H

#include "coachz_ipa_qmi.h"
#include "QcomIpaV55.h"

#ifdef __cplusplus
extern "C" {
#endif

static inline size_t qcom_ipa_v55_init_request(uint8_t *out, size_t room, uint16_t txn,
                                               uint32_t flavor, uint32_t shared,
                                               uint32_t platform, uint32_t q6_bytes,
                                               uint32_t q6_pa)
{
    if (!out || !txn || !qcom_ipa_v55_flavor_valid(flavor, shared) ||
        platform != CI_PLATFORM_MSM_ANDROID ||
        q6_bytes != QCOM_IPA_V55_SMEM_SIZE || (q6_pa & 7u) ||
        q6_pa < QCOM_IPA_V55_SMEM_BASE ||
        q6_pa > QCOM_IPA_V55_SMEM_BASE + QCOM_IPA_V55_SMEM_WINDOW - q6_bytes)
        return 0;

    const uint32_t route_end = QCOM_IPA_V55_MODEM_ROUTE_COUNT - 1u; /* 10 */
    struct ci_buf b = { out, room, 0, 0 };
    ci_header(&b, CI_QMI_REQUEST, txn, CI_INIT_DRIVER);
    ci_tlv_u32(&b, 0x10, platform);
    ci_tlv_pair(&b, 0x11, QCOM_IPA_SRAM_MODEM_HEADER,
                QCOM_IPA_SRAM_MODEM_HEADER + QCOM_IPA_SRAM_MODEM_HEADER_SZ - 1u);
    ci_tlv_pair(&b, 0x12, QCOM_IPA_SRAM_V4_ROUTE, route_end);
    ci_tlv_pair(&b, 0x13, QCOM_IPA_SRAM_V6_ROUTE, route_end);
    ci_tlv_u32(&b, 0x14, QCOM_IPA_SRAM_V4_FILTER);
    ci_tlv_u32(&b, 0x15, QCOM_IPA_SRAM_V6_FILTER);
    ci_tlv_pair(&b, 0x16, QCOM_IPA_SRAM_MODEM, QCOM_IPA_SRAM_MODEM_SZ);
    ci_tlv_u32(&b, 0x17, QCOM_IPA_V55_EP_WAN_RX);
    ci_tlv_pair(&b, 0x19, QCOM_IPA_SRAM_MODEM_PROC_CTX,
                QCOM_IPA_SRAM_MODEM_PROC_CTX + QCOM_IPA_SRAM_MODEM_PROC_CTX_SZ - 1u);
    ci_tlv_pair(&b, 0x1b, QCOM_IPA_SRAM_V4_ROUTE_HASHED, route_end);
    ci_tlv_pair(&b, 0x1c, QCOM_IPA_SRAM_V6_ROUTE_HASHED, route_end);
    ci_tlv_u32(&b, 0x1d, QCOM_IPA_SRAM_V4_FILTER_HASHED);
    ci_tlv_u32(&b, 0x1e, QCOM_IPA_SRAM_V6_FILTER_HASHED);
    ci_tlv_u32(&b, 0x1f, QCOM_IPA_SRAM_STATS_QUOTA_MODEM);
    ci_tlv_u32(&b, 0x20, QCOM_IPA_SRAM_STATS_QUOTA_SZ);
    ci_tlv_u32(&b, 0x21, QCOM_IPA_SRAM_PDN_CONFIG + QCOM_IPA_SRAM_PDN_CONFIG_SZ);
    ci_tlv_u32(&b, 0x22, 0x18u);
    ci_u8(&b, 0x23); ci_u16(&b, 10);
    ci_u32(&b, QCOM_IPA_SRAM_STATS_FR); ci_u32(&b, 52u * 16u);
    ci_u8(&b, 128u); ci_u8(&b, 179u);
    ci_tlv_pair(&b, 0x24, 0u, q6_bytes);
    /* Peripheral statistics occupy the first 2 KiB of SMEM item 497. */
    ci_tlv_pair(&b, 0x25, q6_pa, 2048u);
    return ci_finish(&b);
}

#ifdef __cplusplus
}
#endif

#endif /* QCOM_IPA_QMI_H */
