/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Comprehensive host unit tests for QcomSdx70Baseband under C11 and C++17
 * with AddressSanitizer and UndefinedBehaviorSanitizer.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../include/QcomSdx70Baseband.h"
#include "../ipa/ArmSmmu4KContext.h"
#include "../ipa/QcomIpaConfig.h"
#include "../ipa/QcomIpaFilter.h"
#include "../ipa/QcomIpaRule.h"
#include "../ipa/QcomIpaTables.h"
#include "../ipa/QcomIpaPublish.h"
#include "../ipa/QcomIpaNotify.h"
#include "../ipa/QcomIpaStats.h"
#include "../ipa/QcomIpaWan.h"
#include "../transport/QcomSdx70Pas.h"
#include "../transport/QcomSdx70Assign.h"
#include "../transport/QcomSdx70LowMeta.h"
#include "../transport/QcomGlink.h"
#include "../transport/QcomQrtr.h"
#include "../transport/QcomServReg.h"
#include "../transport/QcomRmtfs.h"
#include "../transport/QcomTftp.h"
#include "../commcenter/coachz_bb_sahara.h"
#include "../commcenter/XiguaModemUimPolicy.h"

#ifdef __cplusplus
#include "../ims/QcomModemWdsSession.h"
#include "../ims/XiguaImsDcmActivation.h"
#include "../ims/XiguaVoiceCallState.h"
#include "../ims/QcomNativeCall.h"
#include "../ims/QcomRingback.h"
#include "../commcenter/MarbleSimSlots.h"
#include "../commcenter/MarblePdc.h"
#endif

static int failures;
#define CHECK(c) do { \
    if (!(c)) { \
        printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
        failures++; \
    } \
} while (0)

/* ------------------------------------------------------------------ 1. 64-bit deadlines */
static void test_control_context_64bit(void)
{
    XiguaBasebandControlContext unbounded = { 1ull, 0ull, 1u };
    CHECK(xigua_baseband_control_context_ready(unbounded, 0ull));
    CHECK(xigua_baseband_control_context_ready(unbounded, (uint64_t)UINT32_MAX + 86400000ull));
    CHECK(xigua_baseband_control_context_has_margin(unbounded, (uint64_t)UINT32_MAX + 1000ull, 25000ull));

    XiguaBasebandControlContext long_session = { 2ull, (uint64_t)UINT32_MAX + 60000ull, 1u };
    CHECK(xigua_baseband_control_context_ready(long_session, (uint64_t)UINT32_MAX + 59999ull));
    CHECK(!xigua_baseband_control_context_ready(long_session, (uint64_t)UINT32_MAX + 60000ull));
    CHECK(xigua_baseband_control_context_has_margin(long_session, (uint64_t)UINT32_MAX + 30000ull, 25000ull));
    CHECK(!xigua_baseband_control_context_has_margin(long_session, (uint64_t)UINT32_MAX + 40000ull, 25000ull));

    XiguaBasebandControlContext denied = { 3ull, 0ull, 0u };
    XiguaBasebandControlContext no_epoch = { 0ull, 0ull, 1u };
    CHECK(!xigua_baseband_control_context_ready(denied, 10ull));
    CHECK(!xigua_baseband_control_context_ready(no_epoch, 10ull));

    CHECK(xigua_baseband_control_context_deadline_ms(5000ull, 0ull) == 0ull);
    CHECK(xigua_baseband_control_context_deadline_ms(5000ull, 1000ull) == 6000ull);
    CHECK(xigua_baseband_control_context_deadline_ms(UINT64_MAX - 5ull, 100ull) == UINT64_MAX);

    XiguaNasControlOwner nas_unbounded = { 1ull, 0ull, 1u, 1u, 1u };
    CHECK(xigua_nas_control_ready(nas_unbounded, (uint64_t)UINT32_MAX + 50000ull));
    XiguaNasControlOwner nas_bounded = { 1ull, (uint64_t)UINT32_MAX + 100ull, 1u, 1u, 1u };
    CHECK(xigua_nas_control_ready(nas_bounded, (uint64_t)UINT32_MAX + 99ull));
    CHECK(!xigua_nas_control_ready(nas_bounded, (uint64_t)UINT32_MAX + 100ull));

    if (!failures) printf("PASS XiguaBasebandControlContext (64-bit monotonic ms)\n");
}

/* ------------------------------------------------------------------ 2. Queue bounds & dual-SIM */
static void test_queue_and_dual_sim(void)
{
    CHECK(CBS_CHIP_ID == 0x001FE0E1u);
    CHECK(xbb_tx_admit(0, 0, 100, 0) == XbbTxAccept);
    CHECK(xbb_tx_admit(0, 0, 0, 0) == XbbTxInvalid);
    CHECK(xbb_tx_admit(0, 0, XBB_TX_FRAME_MAX + 1u, 0) == XbbTxInvalid);
    CHECK(xbb_tx_admit(XBB_TX_LIMIT - XBB_TX_CONTROL_SLOTS, 0, 100, 0) == XbbTxFull);
    CHECK(xbb_tx_admit(XBB_TX_LIMIT - XBB_TX_CONTROL_SLOTS, 0, 100, 1) == XbbTxAccept);

    uint8_t tlvs[CBD_ACTIVATION_DUAL_TLVS];
    uint8_t sdu[CBD_ACTIVATION_DUAL_TLVS + 16];
    const uint8_t iccid0[CBD_ICCID_BYTES] = { 0x89, 0x86, 0x00, 1, 2, 3, 4, 5, 6, 7 };
    const uint8_t imsi0[CBD_IMSI_BYTES]   = { 0x46, 0x00, 0x01, 2, 3, 4, 5, 0x6f };
    const uint8_t iccid1[CBD_ICCID_BYTES] = { 0x89, 0x86, 0x01, 9, 8, 7, 6, 5, 4, 3 };
    const uint8_t imsi1[CBD_IMSI_BYTES]   = { 0x46, 0x00, 0x11, 2, 3, 4, 5, 0x6f };
    uint32_t len = 0;

    uint32_t t = cbd_activation_state_dual(tlvs, sizeof tlvs, 0, NULL, NULL, 1, iccid1, imsi1, 0, 0);
    sdu[0] = 4; cbd_wr16(sdu + 1, 0); cbd_wr16(sdu + 3, CBD_BSP_ACTIVATION_REGISTER); cbd_wr16(sdu + 5, t);
    memcpy(sdu + 7, tlvs, t);
    CHECK(cbd_find(sdu, 7 + t, 0x4f, &len) && *cbd_find(sdu, 7 + t, 0x4f, &len) == CBD_PROVISIONED);
    CHECK(!cbd_find(sdu, 7 + t, 0x50, &len));
    CHECK(cbd_find(sdu, 7 + t, 0x51, &len) && *cbd_find(sdu, 7 + t, 0x51, &len) == CBD_CARD_PROVISIONED);

    t = cbd_activation_state_dual(tlvs, sizeof tlvs, 1, iccid0, imsi0, 1, iccid1, imsi1, 0, 1);
    cbd_wr16(sdu + 5, t);
    memcpy(sdu + 7, tlvs, t);
    CHECK(cbd_find(sdu, 7 + t, 0x50, &len) && *cbd_find(sdu, 7 + t, 0x50, &len) == CBD_CARD_PROVISIONED);
    CHECK(cbd_find(sdu, 7 + t, 0x51, &len) && *cbd_find(sdu, 7 + t, 0x51, &len) == CBD_CARD_PROVISIONED);

    if (!failures) printf("PASS QueueBounds + Dual-SIM BSP Activation\n");
}

/* ------------------------------------------------------------------ 3. SM8550 IPA v5.5 */
static void test_ipa_v55(void)
{
    /* Verify SM8550 IPA v5.5 constants and exact 6 src / 7 dst resource group words */
    CHECK(QCOM_IPA_V55_REG_BASE == 0x03f40000ull);
    CHECK(QCOM_IPA_V55_SHARED_BASE == 0x03f50000ull);
    CHECK(QCOM_IPA_V55_GSI_BASE == 0x03e04000ull);
    CHECK(QCOM_IPA_V55_IMEM_ADDR == 0x14688000u && QCOM_IPA_V55_IMEM_SIZE == 0x2000u);
    CHECK(QCOM_IPA_V55_SMEM_BASE == 0x81d00000u && QCOM_IPA_V55_SMEM_ITEM == 497u && QCOM_IPA_V55_SMEM_SIZE == 0xb000u);
    CHECK(QCOM_IPA_V55_SID_AP == 0x04a0u && QCOM_IPA_V55_SID_UC == 0x04a2u);
    CHECK(QCOM_IPA_V55_MODEM_ROUTE_COUNT == 11u);
    CHECK(QCOM_IPA_V55_SRC_GROUP_COUNT == 6u && QCOM_IPA_V55_DST_GROUP_COUNT == 7u);

    /* Exact packed resource limits from Linux ipa_data-v5.5.c */
    CHECK(qcom_ipa_v55_rsrc_src[0][0] == 0x0a040903u); /* PKT_CONTEXTS UL(3,9) DL(4,10) */
    CHECK(qcom_ipa_v55_rsrc_src[0][2] == 0x3f003f01u); /* PKT_CONTEXTS URLLC(1,63) U_RX_QC(0,63) */
    CHECK(qcom_ipa_v55_rsrc_src[1][0] == 0x0c0c0909u); /* DESC_LISTS UL(9,9) DL(12,12) */
    CHECK(qcom_ipa_v55_rsrc_src[2][0] == 0x18180909u); /* DESC_BUFF UL(9,9) DL(24,24) */
    CHECK(qcom_ipa_v55_rsrc_src[4][0] == 0x10101616u); /* ACK_ENTRIES UL(22,22) DL(16,16) */
    CHECK(qcom_ipa_v55_rsrc_dst[0][0] == 0x05050606u); /* DATA_SECTORS UL(6,6) DL(5,5) */
    CHECK(qcom_ipa_v55_rsrc_dst[0][3] == 0x00002727u); /* DATA_SECTORS DRB_IP(39,39) */
    CHECK(qcom_ipa_v55_rsrc_dst[1][0] == 0x03000300u); /* DPS_DMARS UL(0,3) DL(0,3) */

    /* Dynamic IPA_FLAVOR_0 validation (must accept SM8550 flavor, reject 0 / all-ones / tiny pipes) */
    const uint32_t sm8550_flavor = 0x10181024u;
    const uint32_t sm8550_shared = 0x00000a00u; /* 0xa00 * 8 = 0x5000 */
    CHECK(qcom_ipa_v55_flavor_valid(sm8550_flavor, sm8550_shared));
    CHECK(!qcom_ipa_v55_flavor_valid(0u, sm8550_shared));
    CHECK(!qcom_ipa_v55_flavor_valid(0xffffffffu, sm8550_shared));
    CHECK(!qcom_ipa_v55_flavor_valid(sm8550_flavor, 0x0100u));

    /* SRAM canaries including 0x29b8 and 0x2cd0 */
    uint32_t *sram = (uint32_t *)calloc(QCOM_IPA_V55_SHARED_SIZE / 4u, 4u);
    CHECK(sram != NULL);
    CHECK(qcom_ipa_v55_sram_guards(sram, QCOM_IPA_V55_SHARED_SIZE, sm8550_flavor, sm8550_shared, 1) == 0);
    CHECK(qcom_ipa_v55_sram_guards(sram, QCOM_IPA_V55_SHARED_SIZE, sm8550_flavor, sm8550_shared, 0) == 0);
    sram[QCOM_IPA_SRAM_STATS_FR / 4u - 1u] = 0x12345678u;
    CHECK(qcom_ipa_v55_sram_guards(sram, QCOM_IPA_V55_SHARED_SIZE, sm8550_flavor, sm8550_shared, 0) > 0);
    free(sram);

    /* GSI 3.0 EE0 rings: CMD_TX(12,14), LAN_RX(13,16), WAN_TX(11,2), WAN_RX(1,23) */
    struct QcomGsiRing rings[4];
    for (unsigned i = 0; i < 4u; ++i)
        CHECK(qcom_gsi_ring(&rings[i], i, 32u, 32u, MwArena) == 0);
    CHECK(rings[0].channel == 12u && rings[0].endpoint == 14u && rings[0].tx == 1u);
    CHECK(rings[1].channel == 13u && rings[1].endpoint == 16u && rings[1].tx == 0u);
    CHECK(rings[2].channel == 11u && rings[2].endpoint == 2u  && rings[2].tx == 1u);
    CHECK(rings[3].channel == 1u  && rings[3].endpoint == 23u && rings[3].tx == 0u);

    /* IPA v5.5 INIT_DRIVER QMI message TLVs */
    uint8_t qmi[256];
    const size_t n = qcom_ipa_v55_init_request(qmi, sizeof(qmi), 1u, sm8550_flavor, sm8550_shared,
                                               CI_PLATFORM_MSM_ANDROID, QCOM_IPA_V55_SMEM_SIZE,
                                               QCOM_IPA_V55_SMEM_BASE + 0x10000u);
    CHECK(n == 189u);
    struct ci_msg m;
    CHECK(ci_parse(qmi, n, &m) && m.id == CI_INIT_DRIVER && m.type == CI_QMI_REQUEST);
    uint16_t tlen = 0;
    const uint8_t *v4r = ci_find(&m, 0x12u, &tlen);
    CHECK(v4r && tlen == 8u && ci_le32(v4r) == QCOM_IPA_SRAM_V4_ROUTE && ci_le32(v4r + 4) == 10u);
    const uint8_t *q6s = ci_find(&m, 0x24u, &tlen);
    CHECK(q6s && tlen == 8u && ci_le32(q6s + 4) == QCOM_IPA_V55_SMEM_SIZE);
    const uint8_t *q6p = ci_find(&m, 0x25u, &tlen);
    CHECK(q6p && tlen == 8u && ci_le32(q6p) == QCOM_IPA_V55_SMEM_BASE + 0x10000u && ci_le32(q6p + 4) == 2048u);

    /* Peripheral stats init */
    uint32_t stats[512];
    memset(stats, 0, sizeof(stats));
    CHECK(marble_ipa_stats_init(stats, sizeof(stats)) == 0);
    CHECK(stats[0] == 12u);

    if (!failures) printf("PASS SM8550 IPA v5.5 (resources, guards, GSI 3.0, QMI 0x31)\n");
}

/* ------------------------------------------------------------------ 4. APPS SMMU 4K (SID 0x4a0) */
struct FakeSmmu {
    uint32_t regs[0x40000 / 4u];
    unsigned lock_count, unlock_count;
};
static uint32_t fake_smmu_rd(void *ctx, uint32_t off) {
    struct FakeSmmu *s = (struct FakeSmmu *)ctx;
    return off < sizeof(s->regs) ? s->regs[off / 4u] : 0u;
}
static void fake_smmu_wr(void *ctx, uint32_t off, uint32_t val) {
    struct FakeSmmu *s = (struct FakeSmmu *)ctx;
    if (off < sizeof(s->regs)) s->regs[off / 4u] = val;
}
static bool fake_smmu_lock(void *ctx) { ((struct FakeSmmu *)ctx)->lock_count++; return true; }
static void fake_smmu_unlock(void *ctx) { ((struct FakeSmmu *)ctx)->unlock_count++; }

static void test_smmu_4k_sid_0x4a0(void)
{
    /* Verify high-DRAM fuxi PA (0x8c0004000+) works with 36-bit and 40-bit OAS */
    ArmSmmu4KRange ranges[3];
    const uint64_t fuxi_pa = 0x8d4000000ull; /* 36-bit high DRAM on 12 GB SM8550 */
    CHECK(qcom_ipa_v55_ap_ranges(ranges, QCOM_IPA_V55_SID_AP, 36u, fuxi_pa, MwArena, 0x10000u, QCOM_IPA_V55_SMEM_SIZE) == 0);
    CHECK(ranges[0].iova == QCOM_IPA_V55_IMEM_ADDR && ranges[0].physical == QCOM_IPA_V55_IMEM_ADDR && ranges[0].bytes == 0x2000u);
    CHECK(ranges[1].iova == 0x20000000u && ranges[1].physical == fuxi_pa && ranges[1].bytes == MwArena);
    CHECK(ranges[2].iova == QCOM_IPA_V55_SMEM_BASE + 0x10000u && ranges[2].bytes == QCOM_IPA_V55_SMEM_SIZE);

    /* Reject uC SID 0x4a2 and reject PA >= (1 << 36) under 36-bit OAS, allow under 40-bit OAS */
    ArmSmmu4KRange ranges40[3];
    CHECK(qcom_ipa_v55_ap_ranges(ranges40, QCOM_IPA_V55_SID_UC, 36u, fuxi_pa, MwArena, 0x10000u, QCOM_IPA_V55_SMEM_SIZE) != 0);
    CHECK(qcom_ipa_v55_ap_ranges(ranges40, QCOM_IPA_V55_SID_AP, 36u, 0x1000000000ull, MwArena, 0x10000u, QCOM_IPA_V55_SMEM_SIZE) != 0);
    CHECK(qcom_ipa_v55_ap_ranges(ranges40, QCOM_IPA_V55_SID_AP, 40u, 0x1000000000ull, MwArena, 0x10000u, QCOM_IPA_V55_SMEM_SIZE) == 0);

    /* Build real 4 KiB SMMU stage-1 page tables for both 36-bit fuxi high-DRAM PA and 40-bit PA */
    const size_t pt_pages = 16u;
    uint64_t *pt_mem = (uint64_t *)calloc(pt_pages * 512u, sizeof(uint64_t));
    CHECK(pt_mem != NULL);
    ArmSmmu4KConfig cfg = { 32u, 36u, fuxi_pa + MwArena, (size_t)(MwArena / 4096u) + 32u };
    ArmSmmu4KResult res;
    memset(&res, 0, sizeof(res));
    CHECK(ArmSmmu4KBuild(&cfg, ranges, 3u, pt_mem, pt_pages, &res) == ArmSmmu4KSuccess);
    CHECK(res.table_pages > 0u && res.table_pages <= pt_pages && res.leaf_pages == (MwArena + 0x2000u + QCOM_IPA_V55_SMEM_SIZE) / 4096u);

    ArmSmmu4KConfig cfg40 = { 32u, 40u, 0x1000000000ull + MwArena, (size_t)(MwArena / 4096u) + 32u };
    CHECK(ArmSmmu4KBuild(&cfg40, ranges40, 3u, pt_mem, pt_pages, &res) == ArmSmmu4KSuccess);
    CHECK(res.table_pages > 0u && res.table_pages <= pt_pages);

    /* Test APPS SMMU dynamic context bank picker + lock serialization + uC 0x4a2 rejection */
    struct FakeSmmu *fs = (struct FakeSmmu *)calloc(1, sizeof(*fs));
    CHECK(fs != NULL);
    fs->regs[0x00 / 4u] = (1u << 10);                        /* SCR0: USFCFG=1, CLIENTPD=0 */
    fs->regs[0x20 / 4u] = (1u << 30) | (1u << 27) | 16u;     /* IDR0: S1TS, SMS, 16 SMRs */
    fs->regs[0x24 / 4u] = (3u << 28) | 8u;                   /* IDR1: 16 pages, 8 CBs */
    fs->regs[0x28 / 4u] = (1u << 12) | (2u << 4) | 2u;       /* IDR2: PTFSv8_4KB, OAS=40b, IAS=40b */
    CHECK(qcom_apps_smmu_oas_bits(fs->regs[0x28 / 4u]) == 40u);

    struct qcom_apps_smmu_io io = { fs, fake_smmu_rd, fake_smmu_wr, fake_smmu_lock, fake_smmu_unlock };
    struct qcom_apps_smmu_domain dom;
    const uint16_t bad_uc = QCOM_IPA_V55_SID_UC;
    CHECK(qcom_apps_smmu_pick(&io, &bad_uc, NULL, 1u, &dom) < 0);

    const uint16_t good_ap = QCOM_IPA_V55_SID_AP;
    CHECK(qcom_apps_smmu_pick(&io, &good_ap, NULL, 1u, &dom) == 0);
    CHECK(dom.bank == 1u && dom.asid == 1u && fs->lock_count == 1u && fs->unlock_count == 1u);
    CHECK(qcom_apps_smmu_route(&io, &dom) == 0 && dom.routed);
    CHECK(fs->lock_count == 2u && fs->unlock_count == 2u);
    CHECK(fs->regs[0x800 / 4u] == ((1u << 31) | QCOM_IPA_V55_SID_AP));
    qcom_apps_smmu_unroute(&io, &dom);
    CHECK(!dom.routed && fs->lock_count == 3u && fs->unlock_count == 3u);

    free(fs);
    free(pt_mem);
    if (!failures) printf("PASS APPS SMMU 4K (SID 0x4a0, uC 0x4a2 guard, 36/40-bit PA, lock)\n");
}

/* ------------------------------------------------------------------ 5. QMAPv5 mux split */
static void test_qmap_mux_split(void)
{
    uint8_t ip4[20];
    memset(ip4, 0, sizeof(ip4));
    ip4[0] = 0x45; ip4[3] = 20;
    CHECK(qm_ip_packet_family(ip4, sizeof(ip4)) == 4u);

    uint8_t ip6[48];
    memset(ip6, 0, sizeof(ip6));
    ip6[0] = 0x60; ip6[5] = 8;
    CHECK(qm_ip_packet_family(ip6, sizeof(ip6)) == 6u);

    /* Ordinary TX accepts mux 1..4 only (rejects mux 0, 5, 6) */
    uint8_t qmap[128];
    CHECK(qm_qmap_encode(0, ip4, sizeof(ip4), qmap, sizeof(qmap)) == 0u);
    CHECK(qm_qmap_encode(5, ip6, sizeof(ip6), qmap, sizeof(qmap)) == 0u);
    CHECK(qm_qmap_encode(6, ip6, sizeof(ip6), qmap, sizeof(qmap)) == 0u);
    const size_t enc = qm_qmap_encode(1, ip4, sizeof(ip4), qmap, sizeof(qmap));
    CHECK(enc == 24u);

    /* Aggregated RX with mux 1 (pdp_ip0) + mux 5 (IMS SIM 1) + mux 6 (IMS SIM 2) */
    uint8_t agg[256];
    size_t pos = 0;
    memcpy(agg + pos, qmap, enc); pos += enc;
    pos += cim_egress(agg + pos, (uint32_t)(sizeof(agg) - pos), ip6, sizeof(ip6), 5u, 0u);
    pos += cim_egress(agg + pos, (uint32_t)(sizeof(agg) - pos), ip6, sizeof(ip6), 6u, 0u);

    size_t off = 0;
    struct QmQmapFrame f;
    CHECK(qm_qmap_next(agg, pos, &off, &f) == 0 && f.mux == 1u && f.family == 4u && f.bytes == 20u);
    CHECK(qm_qmap_next(agg, pos, &off, &f) == 0 && f.mux == 5u && f.family == 6u && f.bytes == 48u);
    CHECK(qm_qmap_next(agg, pos, &off, &f) == 0 && f.mux == 6u && f.family == 6u && f.bytes == 48u);
    CHECK(qm_qmap_next(agg, pos, &off, &f) == QmQmapDone);

    if (!failures) printf("PASS QMAPv5 Framing & Mux Split (1..4 PDP vs 5..6 IMS)\n");
}

/* ------------------------------------------------------------------ 6. SM8550 Transport */
struct FakeRmtfsCtx { uint8_t disk[4096]; uint8_t shared[4096]; };
static int fake_rmtfs_open(void *c, const char *p, uint32_t *fid, uint32_t *sec) {
    (void)c;
    if (strcmp(p, "/boot/modem_fs1") != 0) return -1;
    *fid = 1u; *sec = 8u; return 0;
}
static int fake_rmtfs_read(void *c, uint32_t fid, uint32_t sec, uint32_t cnt, uint64_t pa, void *va) {
    struct FakeRmtfsCtx *r = (struct FakeRmtfsCtx *)c;
    (void)pa;
    if (fid != 1u || sec + cnt > 8u || !va) return -1;
    memcpy(va, r->disk + sec * 512u, cnt * 512u);
    return 0;
}

static void test_sm8550_transport(void)
{
    /* PAS order: 0x26 DTB -> 4 MPSS -> 0x0f IPA */
    CHECK(fuxi_modem_pas_id(FuxiModemPasImageDtb) == 0x26u);
    CHECK(fuxi_modem_pas_id(FuxiModemPasImageModem) == 4u);
    CHECK(fuxi_modem_pas_id(FuxiModemPasImageIpa) == 0x0fu);
    CHECK(QCOM_SDX70_IPCRTR_INTENT_SIZE == 17408u && QCOM_SDX70_IPCRTR_INTENT_COUNT == 10u);
    CHECK(QCOM_SDX70_TX_QUEUE_SLOTS == 64u && QRTR_MAX_PACKET == 17408u);

    /* Low-meta 0x81480000 non-overlap with all SM8550 reserved regions */
    for (unsigned i = 0; i < FUXI_MODEM_LOW_META_FORBIDDEN_COUNT; ++i) {
        struct FuxiModemLowMetaRange r = fuxi_modem_low_meta_forbidden(i);
        CHECK(!fuxi_modem_low_meta_overlaps(FUXI_MODEM_LOW_META_BASE, FUXI_MODEM_LOW_META_SPAN, r.base, r.size));
    }

    /* MP_ASSIGN 2-owner HLOS + MSS_MSA for RMTFS 0x9c900000 */
    uint8_t blk[256];
    memset(blk, 0, sizeof(blk));
    const uint32_t src[1] = { FUXI_MODEM_VMID_HLOS };
    const uint32_t dst[2] = { FUXI_MODEM_VMID_HLOS, FUXI_MODEM_VMID_MSS_MSA };
    const uint32_t prm[2] = { FUXI_MODEM_PERM_RW, FUXI_MODEM_PERM_RW };
    fuxi_modem_assign_write_block_many(blk, QCOM_RMTFS_DEFAULT_PHYS, QCOM_RMTFS_DEFAULT_SIZE, src, 1u, dst, prm, 2u);
    CHECK(blk[0] == FUXI_MODEM_VMID_HLOS);
    CHECK(blk[fuxi_modem_assign_perm_offset(1u, 2u) + 24u] == FUXI_MODEM_VMID_MSS_MSA);

    /* ServReg Locator GET_DOMAIN_LIST for gps/gps_service */
    uint8_t sr_req[32] = { 0, 1, 0, 0x21, 0, 16, 0, 1, 13, 0 };
    memcpy(sr_req + 10, "gps/gps_service", 15);
    sr_req[5] = 18; sr_req[8] = 15;
    uint8_t sr_rsp[256];
    uint32_t sr_len = 0, sr_found = 0;
    CHECK(qcom_servreg_serve(sr_req, 25u, sr_rsp, sizeof(sr_rsp), &sr_len, &sr_found) == 1);
    CHECK(sr_found == 1u && sr_len > 20u);

    /* RMTFS OPEN + ALLOC_BUFF */
    struct FakeRmtfsCtx rctx;
    memset(&rctx, 0, sizeof(rctx));
    rctx.disk[0] = 0x5au;
    struct qcom_sdx70_rmtfs_ops rops;
    memset(&rops, 0, sizeof(rops));
    rops.context = &rctx;
    rops.shared_phys = QCOM_RMTFS_DEFAULT_PHYS;
    rops.shared_size = sizeof(rctx.shared);
    rops.shared_virt = rctx.shared;
    rops.open_file = fake_rmtfs_open;
    rops.read_sectors = fake_rmtfs_read;
    struct qcom_rmtfs_state rst;
    qcom_rmtfs_init(&rst, &rops);
    uint8_t ropen[32] = { 0, 1, 0, 1, 0, 18, 0, 1, 15, 0 };
    memcpy(ropen + 10, "/boot/modem_fs1", 15);
    uint8_t rrsp[128];
    CHECK(qcom_rmtfs_serve(&rst, ropen, 25u, rrsp, sizeof(rrsp)) > 14u && rst.opens == 1u);

    /* TFTP path sanitization & traversal rejection */
    char rel[64];
    int rw = 0;
    CHECK(qcom_tftp_sanitize_path("/readonly/image/modem_pr/mcfg.mbn", rel, sizeof(rel), &rw) == 1);
    CHECK(rw == 0 && strcmp(rel, "image/modem_pr/mcfg.mbn") == 0);
    CHECK(qcom_tftp_sanitize_path("/readwrite/nv/item", rel, sizeof(rel), &rw) == 1 && rw == 1);
    CHECK(qcom_tftp_sanitize_path("/readonly/../etc/passwd", rel, sizeof(rel), &rw) == 0);
    CHECK(qcom_tftp_sanitize_path("/other/file", rel, sizeof(rel), &rw) == 0);

    if (!failures) printf("PASS SM8550 Transport (PAS, MP_ASSIGN, LowMeta, ServReg, RMTFS, TFTP)\n");
}

/* ------------------------------------------------------------------ 7. NAS PLMN & AP-IMS */
static void test_nas_plmn_and_ims_pref(void)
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

    const uint8_t ip6[16] = { 0x20, 0x01, 0x0d, 0xb8, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1 };
    uint8_t dad[32];
    CHECK(xigua_wds_build_dad_complete_ind(ip6, 64, dad, sizeof dad) == 27u);

    /* NAS 0x00a1 IMS call state parser */
    uint8_t cs[32] = { 0, 1, 0, 0xa1, 0x00, 0, 0 };
    uint32_t cw = 7;
    const uint8_t cstatus[4] = { 1, 0, 0, 0 };
    const uint8_t ctype[8] = { 1, 0, 0, 0, 0, 0, 0, 0 };
    cw += cbd_tlv(cs + cw, sizeof cs - cw, 0x01, cstatus, 4);
    cw += cbd_tlv(cs + cw, sizeof cs - cw, 0x10, ctype, 8);
    cbd_wr16(cs + 5, cw - 7);
    uint32_t out_st = 0; uint64_t out_ty = 0;
    CHECK(xigua_nas_call_state_parse(cs, cw, &out_st, &out_ty) && out_st == 1u && out_ty == 1ull);

    if (!failures) printf("PASS NAS PLMN (0x0044->0x0040), AP-IMS, DAD, NAS 0x00a1\n");
}

#ifdef __cplusplus
/* ------------------------------------------------------------------ 8. C++ IMS VerifyStop, DSDS, Voice Lease */
static void test_ims_verify_stop_and_dsds_and_voice(void)
{
    /* A. IMS STOP NO_EFFECT (error 26) -> QmWdsSessionVerifyStop -> disconnected release */
    QmWdsSession s = {};
    QmWdsConfig cfg = {};
    cfg.subscription = 1; cfg.endpoint_type = 4; cfg.interface_number = 1;
    cfg.mux_id = 5; cfg.ip_family = 6; cfg.technology_preference = 1;
    cfg.call_type_present = 1; cfg.call_type = 1; cfg.profile_index = 2;
    CHECK(qm_wds_session_begin(&s, &cfg, 10ull, 0x4311u, 3u, 0x100u, 1u, 100u) == 0);
    CHECK(qm_wds_session_require_connected(&s) == 0);

    /* Fast-forward into Active state with handle */
    s.phase = QmWdsSessionActive; s.handle = 0x12345678u; s.ready = true; s.started = true;
    s.bound = 1u; s.connection = 2u; s.pending = false;
    CHECK(qm_wds_session_stop(&s, 10ull, 1u, 200u) == 0 && s.phase == QmWdsSessionStop);
    uint8_t req[64];
    CHECK(qm_wds_session_next(&s, 10ull, 1u, 200u, req, sizeof(req)) > 7u);
    qm_wds_session_sent(&s, 10ull, 1u, 0, 200u);

    /* Modem replies STOP with QMI_ERR_NO_EFFECT (26) -> must enter QmWdsSessionVerifyStop! */
    uint8_t no_eff[14] = { 2, (uint8_t)s.transaction, (uint8_t)(s.transaction >> 8),
                           0x21, 0, 7, 0, 2, 4, 0, 1, 0, 26, 0 };
    CHECK(qm_wds_session_receive(&s, 10ull, 1u, 0x4311u, 3u, 0x100u, no_eff, sizeof(no_eff), 250u) == 0);
    CHECK(s.phase == QmWdsSessionVerifyStop && s.handle == 0x12345678u && !s.uncertain && !s.stopped);

    /* Issue VerifyStop readback via mwds_verify_stop() */
    bool sent_status = false;
    CHECK(mwds_verify_stop(s, 10ull, true, 260u, [&](const uint8_t *p, unsigned n) -> int {
        sent_status = (n == 7u && cbd_rd16(p + 3) == QmWdsStatus);
        return 0;
    }));
    CHECK(sent_status && s.pending && s.message == QmWdsStatus);

    /* Modem confirms packet status = 1 (disconnected) -> handle cleanly retired */
    uint8_t disc[18] = { 2, (uint8_t)s.transaction, (uint8_t)(s.transaction >> 8),
                         0x22, 0, 11, 0, 2, 4, 0, 0, 0, 0, 0, 1, 1, 0, 1 };
    CHECK(qm_wds_session_receive(&s, 10ull, 1u, 0x4311u, 3u, 0x100u, disc, sizeof(disc), 300u) == 0);
    CHECK(s.phase == QmWdsSessionClosed && s.stopped && s.handle == 0u && !s.uncertain);

    /* Also test SIM 2 IMS config on mux 6 */
    QmWdsSession s2 = {};
    cfg.subscription = 2; cfg.mux_id = 6;
    CHECK(qm_wds_session_begin(&s2, &cfg, 10ull, 0x4312u, 3u, 0x100u, 1u, 100u) == 0);

    /* B. DSDS SIM slots (0x2f + 0x47), secondary-only SIM bringup */
    QmStatus u = {};
    u.cards = 2;
    u.provisioning_index[0] = 0xffffu;
    u.provisioning_index[2] = 0x0100u; /* slot 1, app 0 -> GW sub 2 */
    u.card_state[0] = 0; /* empty */
    u.card_state[1] = 1; u.application_count[1] = 1;
    u.application_type[1][0] = 2; u.application_state[1][0] = 7; /* USIM READY */
    const MarbleSimCards cards = msCards(u);
    CHECK(cards.readyMask == 2u);
    MarbleSockets socks = {};
    socks.count = 2;
    socks.slot[0] = { 1, 0, 0 }; /* physically absent */
    socks.slot[1] = { 2, 1, 2 }; /* present, active, logical 2 */
    CHECK(msRoute(socks, cards, 0) == 0u);
    CHECK(msRoute(socks, cards, 1) == 0x202u);
    volatile int32_t uim_diag[11] = { 1, 0, 1, 0, 1, 0, -1, -1, 1, 2, 7 };
    CHECK(msSecondaryOnly(socks, cards, uim_diag, true));

    /* C. Voice call dual-confirmation lease + early media + duplex VSID + ringback */
    CHECK(qcom_sdx70_vsid_for_sub(0) == 0x11c05000u);
    CHECK(qcom_sdx70_vsid_for_sub(1) == 0x11dc5000u);

    marble_call::NativeCall nc = {};
    uint8_t dial[16] = { 0, 7, 0, 0x20, 0, 9, 0, 1, 6, 0, '1', '0', '0', '8', '6', 0 };
    CHECK(nc.request(1ull, 0x101u, 0u, 1u, dial, sizeof(dial), 1000u, 0u));
    uint8_t dial_rsp[18] = { 2, 7, 0, 0x20, 0, 11, 0, 2, 4, 0, 0, 0, 0, 0, 0x10, 1, 0, 1 };
    CHECK(nc.response(0u, 1u, dial_rsp, sizeof(dial_rsp), 1100u) && nc.acknowledged && nc.id == 1u);

    /* Outgoing alerting (state 5) -> early media downlink authorized */
    XiguaVoiceCall board = { 1u, 1u, 5u, 1u, 0u };
    XiguaVoiceCall host  = { 1u, 1u, 5u, 1u, 0u };
    CHECK(nc.downlink(board, host, true));

    /* Connected duplex (state 3) -> full call grant authorized */
    board.state = 3u; host.state = 3u;
    CHECK(nc.select(board, host, true) && nc.connected);

    /* Terminal state (state 8 = END) -> withdraws call cleanly */
    board.state = 8u;
    CHECK(!nc.select(board, host, true) && !nc.connected && !nc.operation);

    /* Local ringback generator produces non-zero tone during burst and silence after 1 s */
    marble_voice::Ringback rb;
    int64_t energy = 0;
    for (unsigned i = 0; i < 4000u; ++i) {
        int32_t smp = rb.sample();
        energy += smp >= 0 ? smp : -smp;
    }
    CHECK(energy > 0);
    rb.frame = 100000u;
    CHECK(rb.sample() == 0);

    if (!failures) printf("PASS C++ IMS VerifyStop, DSDS SimSlots, Voice Lease & Ringback\n");
}
#endif

int main(void)
{
    test_control_context_64bit();
    test_queue_and_dual_sim();
    test_ipa_v55();
    test_smmu_4k_sid_0x4a0();
    test_qmap_mux_split();
    test_sm8550_transport();
    test_nas_plmn_and_ims_pref();
#ifdef __cplusplus
    test_ims_verify_stop_and_dsds_and_voice();
#endif
    return failures ? 1 : 0;
}
