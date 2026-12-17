/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Host unit tests for QcomSdx70Baseband protocol, dual-SIM, AP-IMS, queue bounds,
 * and 64-bit monotonic ms control-context deadline contracts. */
#include <stdio.h>
#include <string.h>

#include "coachz_bb_data.h"
#include "XiguaBasebandControlContext.h"
#include "XiguaBasebandQueueBounds.h"
#include "XiguaNasControlLifetime.h"
#include "XiguaNasPlmnName.h"
#include "XiguaNasImsPref.h"

static int failures;
#define CHECK(c) do { \
    if (!(c)) { \
        printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
        failures++; \
    } \
} while (0)

static void test_control_context_64bit(void)
{
    /* Recovery timer = 0 (unbounded session: deadline_ms == 0) must stay ready past 49.7 days */
    XiguaBasebandControlContext unbounded = { 1ull, 0ull, 1u };
    CHECK(xigua_baseband_control_context_ready(unbounded, 0ull));
    CHECK(xigua_baseband_control_context_ready(unbounded, (uint64_t)UINT32_MAX + 86400000ull));
    CHECK(xigua_baseband_control_context_has_margin(unbounded, (uint64_t)UINT32_MAX + 1000ull, 25000ull));

    /* Bounded session past UINT32_MAX must not fail due to 32-bit cap */
    XiguaBasebandControlContext long_session = { 2ull, (uint64_t)UINT32_MAX + 60000ull, 1u };
    CHECK(xigua_baseband_control_context_ready(long_session, (uint64_t)UINT32_MAX + 59999ull));
    CHECK(!xigua_baseband_control_context_ready(long_session, (uint64_t)UINT32_MAX + 60000ull));
    CHECK(xigua_baseband_control_context_has_margin(long_session, (uint64_t)UINT32_MAX + 30000ull, 25000ull));
    CHECK(!xigua_baseband_control_context_has_margin(long_session, (uint64_t)UINT32_MAX + 40000ull, 25000ull));

    /* Unadmitted or epoch 0 must fail */
    XiguaBasebandControlContext denied = { 3ull, 0ull, 0u };
    XiguaBasebandControlContext no_epoch = { 0ull, 0ull, 1u };
    CHECK(!xigua_baseband_control_context_ready(denied, 10ull));
    CHECK(!xigua_baseband_control_context_ready(no_epoch, 10ull));

    /* Saturation helper */
    CHECK(xigua_baseband_control_context_deadline_ms(5000ull, 0ull) == 0ull);
    CHECK(xigua_baseband_control_context_deadline_ms(5000ull, 1000ull) == 6000ull);
    CHECK(xigua_baseband_control_context_deadline_ms(UINT64_MAX - 5ull, 100ull) == UINT64_MAX);

    /* XiguaNasControlLifetime 64-bit parity */
    XiguaNasControlOwner nas_unbounded = { 1ull, 0ull, 1u, 1u, 1u };
    CHECK(xigua_nas_control_ready(nas_unbounded, (uint64_t)UINT32_MAX + 50000ull));
    XiguaNasControlOwner nas_bounded = { 1ull, (uint64_t)UINT32_MAX + 100ull, 1u, 1u, 1u };
    CHECK(xigua_nas_control_ready(nas_bounded, (uint64_t)UINT32_MAX + 99ull));
    CHECK(!xigua_nas_control_ready(nas_bounded, (uint64_t)UINT32_MAX + 100ull));

    if (!failures) printf("PASS XiguaBasebandControlContext (64-bit monotonic ms)\n");
}

static void test_queue_bounds(void)
{
    /* Normal host traffic reserves XBB_TX_CONTROL_SLOTS and XBB_TX_CONTROL_BYTES for control traffic */
    CHECK(xbb_tx_admit(0, 0, 100, 0) == XbbTxAccept);
    CHECK(xbb_tx_admit(0, 0, 0, 0) == XbbTxInvalid);
    CHECK(xbb_tx_admit(0, 0, XBB_TX_FRAME_MAX + 1u, 0) == XbbTxInvalid);
    CHECK(xbb_tx_admit(XBB_TX_LIMIT - XBB_TX_CONTROL_SLOTS, 0, 100, 0) == XbbTxFull);
    CHECK(xbb_tx_admit(XBB_TX_LIMIT - XBB_TX_CONTROL_SLOTS, 0, 100, 1) == XbbTxAccept);
    CHECK(xbb_tx_admit(XBB_TX_LIMIT, 0, 100, 1) == XbbTxFull);
    CHECK(xbb_tx_admit(1, XBB_TX_BYTES - XBB_TX_CONTROL_BYTES - 50u, 100u, 0) == XbbTxBytes);
    CHECK(xbb_tx_admit(1, XBB_TX_BYTES - XBB_TX_CONTROL_BYTES - 50u, 100u, 1) == XbbTxAccept);

    if (!failures) printf("PASS XiguaBasebandQueueBounds\n");
}

static void test_coachz_bb_data_dual_sim(void)
{
    uint8_t tlvs[CBD_ACTIVATION_DUAL_TLVS];
    uint8_t sdu[CBD_ACTIVATION_DUAL_TLVS + 16];
    const uint8_t iccid0[CBD_ICCID_BYTES] = { 0x89, 0x86, 0x00, 1, 2, 3, 4, 5, 6, 7 };
    const uint8_t imsi0[CBD_IMSI_BYTES]   = { 0x46, 0x00, 0x01, 2, 3, 4, 5, 0x6f };
    const uint8_t iccid1[CBD_ICCID_BYTES] = { 0x89, 0x86, 0x01, 9, 8, 7, 6, 5, 4, 3 };
    const uint8_t imsi1[CBD_IMSI_BYTES]   = { 0x46, 0x00, 0x11, 2, 3, 4, 5, 0x6f };
    uint32_t len = 0;

    /* Phase 1: activate baseband without 0x4f/0x50/0x51 */
    uint32_t t = cbd_activation_state_dual(tlvs, sizeof tlvs, 0, NULL, NULL, 0, NULL, NULL, 0, 0);
    CHECK(t == 28u);
    sdu[0] = 4; cbd_wr16(sdu + 1, 0); cbd_wr16(sdu + 3, CBD_BSP_ACTIVATION_REGISTER); cbd_wr16(sdu + 5, t);
    memcpy(sdu + 7, tlvs, t);
    CHECK(!cbd_find(sdu, 7 + t, 0x4f, &len));
    CHECK(!cbd_find(sdu, 7 + t, 0x50, &len));
    CHECK(!cbd_find(sdu, 7 + t, 0x51, &len));

    /* Slot-2-only SIM emits 0x4f (2) and 0x51 (3 = CBD_CARD_PROVISIONED), omits 0x50 */
    t = cbd_activation_state_dual(tlvs, sizeof tlvs, 0, NULL, NULL, 1, iccid1, imsi1, 0, 0);
    cbd_wr16(sdu + 5, t);
    memcpy(sdu + 7, tlvs, t);
    CHECK(cbd_find(sdu, 7 + t, 0x4f, &len) && *cbd_find(sdu, 7 + t, 0x4f, &len) == CBD_PROVISIONED);
    CHECK(!cbd_find(sdu, 7 + t, 0x50, &len));
    CHECK(cbd_find(sdu, 7 + t, 0x51, &len) && *cbd_find(sdu, 7 + t, 0x51, &len) == CBD_CARD_PROVISIONED);

    /* Both SIMs active */
    t = cbd_activation_state_dual(tlvs, sizeof tlvs, 1, iccid0, imsi0, 1, iccid1, imsi1, 0, 1);
    cbd_wr16(sdu + 5, t);
    memcpy(sdu + 7, tlvs, t);
    CHECK(cbd_find(sdu, 7 + t, 0x50, &len) && *cbd_find(sdu, 7 + t, 0x50, &len) == CBD_CARD_PROVISIONED);
    CHECK(cbd_find(sdu, 7 + t, 0x51, &len) && *cbd_find(sdu, 7 + t, 0x51, &len) == CBD_CARD_PROVISIONED);
    CHECK(cbd_find(sdu, 7 + t, 0x42, &len) && len == CBD_ICCID_BYTES);
    CHECK(cbd_find(sdu, 7 + t, 0x46, &len) && len == CBD_ICCID_BYTES);

    /* UIM slot mapping */
    const uint8_t req_s0[] = { 0, 1, 0, 0x20, 0, 5, 0, 1, 2, 0, 4, 0 };
    const uint8_t req_s1[] = { 0, 2, 0, 0x20, 0, 5, 0, 1, 2, 0, 5, 0 };
    CHECK(cbd_uim_read_slot(req_s0, sizeof req_s0) == 0);
    CHECK(cbd_uim_read_slot(req_s1, sizeof req_s1) == 1);

    /* cbd_format_ready */
    struct cbd_setup st;
    memset(&st, 0, sizeof st);
    st.step = CBD_DONE;
    st.llp = CBD_LLP_RAW_IP;
    st.ul_dap = CBD_DAP_QMAPV4;
    st.dl_dap = CBD_DAP_QMAPV4;
    CHECK(cbd_format_ready(&st));
    st.dpm_error = 1;
    CHECK(!cbd_format_ready(&st));

    if (!failures) printf("PASS coachz_bb_data (dual-SIM & format readiness)\n");
}

static void test_nas_plmn_name(void)
{
    uint8_t ind[128] = { 4, 0, 0, 0x4e, 0, 0, 0 };
    uint32_t w = 7;
    const uint8_t srv_ok[3] = { 2, 2, 0 };
    w += cbd_tlv(ind + w, sizeof ind - w, 0x4c, srv_ok, 3);
    uint8_t nr[26] = { 0 };
    nr[19] = 1; memcpy(nr + 20, "310410", 6);
    w += cbd_tlv(ind + w, sizeof ind - w, 0x4d, nr, sizeof nr);
    cbd_wr16(ind + 5, w - 7);

    uint16_t mcc = 0, mnc = 0; uint8_t pcs = 0;
    CHECK(xigua_nas_extract_plmn(ind, w, &mcc, &mnc, &pcs));
    CHECK(mcc == 310u && mnc == 410u && pcs == 1u);

    uint8_t req[32];
    CHECK(xigua_nas_build_plmn_name_req(77, mcc, mnc, pcs, req, sizeof req) == 26u);
    CHECK(req[0] == 0u && cbd_rd16(req + 1) == 77u && cbd_rd16(req + 3) == 0x0044u && req[21] == 1u);

    uint8_t ptlv[48];
    unsigned pt = 0;
    ptlv[pt++] = 0; ptlv[pt++] = 4; memcpy(ptlv + pt, "AT&T", 4); pt += 4;
    ptlv[pt++] = 0; ptlv[pt++] = 0; ptlv[pt++] = 0; ptlv[pt++] = 4; memcpy(ptlv + pt, "AT&T", 4); pt += 4;
    ptlv[pt++] = 0; ptlv[pt++] = 0; ptlv[pt++] = 0; ptlv[pt++] = 4; memcpy(ptlv + pt, "AT&T", 4); pt += 4;
    uint8_t resp[96] = { 2, 77, 0, 0x44, 0, 0, 0 };
    const uint8_t ok[4] = { 0, 0, 0, 0 };
    uint32_t rw = 7;
    rw += cbd_tlv(resp + rw, sizeof resp - rw, 0x02, ok, 4);
    rw += cbd_tlv(resp + rw, sizeof resp - rw, 0x10, ptlv, pt);
    cbd_wr16(resp + 5, rw - 7);

    uint8_t op[96];
    XiguaNasPlmnNameParts parts;
    const unsigned olen = xigua_nas_build_opname_ind_from_plmn_resp(resp, rw, op, sizeof op, &parts);
    CHECK(olen > 7u && op[0] == 4u && cbd_rd16(op + 3) == 0x0040u);
    CHECK(parts.spn_len == 4u && parts.long_len == 4u && parts.short_len == 4u);

    if (!failures) printf("PASS XiguaNasPlmnName (0x0044 -> 0x0040)\n");
}

static void test_nas_ims_pref(void)
{
    struct XiguaNasImsPrefState st;
    memset(&st, 0, sizeof st);
    uint8_t sdu[64] = { 4, 0, 0, 0x4e, 0, 0, 0 };
    uint32_t w = 7;
    const uint8_t srv[3] = { 2, 2, 0 };
    const uint8_t vops0 = 0, vops1 = 1;
    w += cbd_tlv(sdu + w, sizeof sdu - w, XIGUA_NAS_TLV_NR_STATUS_IND, srv, 3);
    w += cbd_tlv(sdu + w, sizeof sdu - w, XIGUA_NAS_TLV_NR_VOPS_IND, &vops0, 1);
    w += cbd_tlv(sdu + w, sizeof sdu - w, XIGUA_NAS_TLV_NR_VOPS_3GPP_IND, &vops1, 1);
    cbd_wr16(sdu + 5, w - 7);

    CHECK(xigua_nas_ims_pref_promote_nr_vops(sdu, w) == 1);
    CHECK(xigua_nas_ims_pref_observe_sysinfo(&st, sdu, w) == 1);
    CHECK(st.valid && st.radio_if == XIGUA_NAS_RAT_NR5G && st.mask == XIGUA_IMS_MASK_VOICE_SMS);

    uint8_t ind[32];
    CHECK(xigua_nas_ims_pref_build_ind(st.radio_if, st.mask, ind, sizeof ind) == 19u);
    CHECK(cbd_rd16(ind + 3) == XIGUA_NAS_IMS_PREF_IND);

    /* VoNR 0x010b, UAC 0x1007, CallState 0x00a1 -> 0x00e4, DAD 0x5561, WDS fail -> 0x0022 */
    const uint8_t vonr[14] = { 0, 1, 0, 0x0b, 0x01, 7, 0, 1, 4, 0, 1, 0, 0, 0 };
    uint32_t vonr_val = 0;
    CHECK(xigua_nas_vonr_request_valid(vonr, sizeof vonr, &vonr_val) && vonr_val == 1u);
    uint8_t uac[8];
    CHECK(xigua_nas_uac_encode_status_tlv(XIGUA_NAS_UAC_STATUS_ALLOWED, uac, sizeof uac) == 7u);
    uint8_t uac_ind[64];
    CHECK(xigua_nas_build_uac_call_ind(XIGUA_NAS_UAC_STATUS_ALLOWED, 1ull, XIGUA_NAS_RAT_NR5G, 0u, uac_ind, sizeof uac_ind) == 36u);

    const uint8_t ip6[16] = { 0x20, 0x01, 0x0d, 0xb8, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1 };
    uint8_t dad[32];
    CHECK(xigua_wds_build_dad_complete_ind(ip6, 64, dad, sizeof dad) == 27u);

    uint8_t wds_err[48] = { 2, 3, 0, 0x20, 0, 0, 0 };
    const uint8_t ce[4] = { 1, 0, 0x0e, 0 };
    const uint8_t v11[4] = { 6, 0, 51, 0 };
    uint32_t ww = 7;
    ww += cbd_tlv(wds_err + ww, sizeof wds_err - ww, 0x02, ce, 4);
    ww += cbd_tlv(wds_err + ww, sizeof wds_err - ww, 0x11, v11, 4);
    cbd_wr16(wds_err + 5, ww - 7);
    uint8_t wds_ind[48];
    CHECK(xigua_wds_build_start_fail_status_ind(wds_err, ww, 6u, wds_ind, sizeof wds_ind) > 7u);
    CHECK(cbd_rd16(wds_ind + 3) == 0x0022u);

    if (!failures) printf("PASS XiguaNasImsPref (AP-IMS, VoNR, UAC, WDS fail, DAD)\n");
}

int main(void)
{
    test_control_context_64bit();
    test_queue_bounds();
    test_coachz_bb_data_dual_sim();
    test_nas_plmn_name();
    test_nas_ims_pref();
    return failures ? 1 : 0;
}
