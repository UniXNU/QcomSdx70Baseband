/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Qualcomm SM8550 (SDX70) unified MPSS cold-boot, IPA v5.5 + GSI 3.0 + APPS SMMU
 * 4 KiB engine, GLINK/QRTR transport (17408 B x 10 intents, 64-slot TX queue),
 * ServReg, RMTFS, TFTP, GNSS LOC (0x10), dual-SIM IMS DCM (mux 5 & 6), SIM slot
 * hotplug monitor, and CommCenter bridge worker.
 */
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOService.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>
#include <libkern/c++/OSMetaClass.h>
#include <mach/kmod.h>
#include <sys/errno.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "../include/QcomSdx70Baseband.h"
#include "QcomScm.h"
#include "QcomSdx70Pas.h"
#include "QcomSdx70Assign.h"
#include "QcomSdx70LowMeta.h"
#include "QcomMdt.h"
#include "QcomSmem.h"
#include "QcomSmp2p.h"
#include "QcomQmp.h"
#include "QcomRpmh.h"
#include "QcomGlink.h"
#include "QcomQrtr.h"
#include "QcomServReg.h"
#include "QcomRmtfs.h"
#include "QcomTftp.h"

#include "../ipa/ArmSmmu4K.h"
#include "../ipa/ArmSmmu4KContext.h"
#include "../ipa/ArmSmmu4KProgram.h"
#include "../ipa/QcomIpaV55.h"
#include "../ipa/QcomIpaSmmu.h"
#include "../ipa/QcomIpaQmi.h"
#include "../ipa/QcomIpaConfig.h"
#include "../ipa/QcomIpaFilter.h"
#include "../ipa/QcomIpaRule.h"
#include "../ipa/QcomIpaTables.h"
#include "../ipa/QcomIpaPublish.h"
#include "../ipa/QcomIpaNotify.h"
#include "../ipa/QcomIpaStats.h"
#include "../ipa/QcomIpaWan.h"

#include "../commcenter/QcomBaseband.h"
#include "../commcenter/QcomModem.h"
#include "../commcenter/QcomModemQrtr.h"
#include "../commcenter/QcomModemRadio.h"
#include "../commcenter/XiguaBasebandTx.h"
#include "../commcenter/XiguaModemUimPolicy.h"
#include "../commcenter/MarbleSimSlots.h"
#include "../commcenter/MarbleRadioStatus.h"
#include "../commcenter/MarbleCellularService.h"
#include "../ims/XiguaImsDcmActivation.h"

#ifndef QCOM_QRTR_DATA
#define QCOM_QRTR_DATA           QRTR_TYPE_DATA
#define QCOM_QRTR_NEW_SERVER     QRTR_TYPE_NEW_SERVER
#define QCOM_QRTR_DEL_SERVER     QRTR_TYPE_DEL_SERVER
#define QCOM_QRTR_DEL_CLIENT     QRTR_TYPE_DEL_CLIENT
#define QCOM_QRTR_PORT_CTRL      QRTR_PORT_CTRL
#define QCOM_QRTR_NODE_BROADCAST QRTR_NODE_BCAST
#endif

extern "C" {
extern kmod_info_t g_kernel_kmod_info __attribute__((weak));
void coachz_baseband_static_init(void);
void xigua_baseband_control_context(uint64_t epoch, unsigned admitted, uint64_t deadline_ms);
void xigua_commcenter_set_sim_source(unsigned source);
void marble_carrier_slot(uint64_t epoch, unsigned sub, unsigned route,
                         uint64_t cookie, const uint8_t *ef, bool inserted) __attribute__((weak));

/* Shared C-linkage telemetry and runtime state arrays exported for coachz_baseband.cpp */
volatile uint32_t native_xigua_abp[24];
volatile int32_t native_xigua_auto[8];
volatile uint32_t native_xigua_data[24];
volatile uint32_t native_xigua_dds[24];
volatile int32_t native_xigua_ims[36] = { 1 };
volatile int32_t native_xigua_link[32];
volatile int32_t native_xigua_lte[8];
volatile int32_t native_xigua_nas[16];
volatile int32_t native_xigua_nas2[16] = { 1 };
volatile int32_t native_xigua_nas_routes[2][12];
volatile int32_t native_xigua_packets[20];
volatile int32_t native_xigua_pref[8];
volatile int32_t native_xigua_recheck[20];
volatile int32_t native_xigua_reinsert[20];
volatile int32_t native_xigua_service[28];
volatile uint32_t native_xigua_timers[16] = { 1 };
volatile int32_t native_xigua_uim[12];
volatile int32_t native_xigua_voice[40];
volatile int32_t native_xigua_voice2[40];
volatile uint32_t native_xigua_voice_events[12];
volatile uint32_t native_xigua_voice_events2[12];
volatile uint32_t native_xigua_wan[32];
volatile int32_t native_xigua_wds[32] = { 1, 1 };
volatile int32_t native_radio_status[4][8];
volatile uint64_t marble_system_sleep[24];
}

namespace {

/* SM8550 hardware constants */
constexpr uint64_t kSmemBase        = QCOM_IPA_V55_SMEM_BASE;
constexpr uint64_t kSmemSize        = QCOM_IPA_V55_SMEM_WINDOW;
constexpr uint64_t kTcsrMutexBase   = 0x01f43000ull;
constexpr uint64_t kAossQmpBase     = 0x0c300000ull;
constexpr uint64_t kIpccAppsBase    = 0x00408000ull;
constexpr uint64_t kMpssDtbBase     = 0x9b000000ull;
constexpr uint64_t kMpssDtbSize     = 0x00080000ull;
constexpr uint64_t kMpssImageBase   = 0x8a800000ull;
constexpr uint64_t kMpssImageSize   = 0x10800000ull;
constexpr uint64_t kIpaFwBase       = 0x9b080000ull;
constexpr uint64_t kIpaFwSize       = 0x0001a000ull;
constexpr uint32_t kIpccClientMpss  = 2u;
constexpr uint32_t kIpccSigGlink    = 0u;
constexpr uint32_t kIpccSigSmp2p    = 2u;
constexpr uint32_t kSmemHostMpss    = 1u;
constexpr uint32_t kGlinkDescItem   = 478u;
constexpr uint32_t kGlinkTxItem     = 479u;
constexpr uint32_t kGlinkRxItem     = 480u;
constexpr uint32_t kSmp2pInItem     = 0x1b3u;
constexpr uint32_t kSmp2pOutItem    = 0x1acu;

constexpr uint32_t kLocalNode       = QCOM_SDX70_QRTR_LOCAL_NODE;
constexpr uint32_t kLocatorPort     = QCOM_SDX70_PORT_SERVLOC;
constexpr uint32_t kRmtfsPort       = QCOM_SDX70_PORT_RMTFS;
constexpr uint32_t kTftpPort        = QCOM_SDX70_PORT_TFTP;
constexpr uint32_t kTftpAltPort     = QCOM_SDX70_PORT_TFTP_ALT;
constexpr uint32_t kIpaHostPort     = QCOM_SDX70_PORT_IPA_HOST;
constexpr uint32_t kImsDcmPort      = QCOM_SDX70_PORT_IMS_DCM;
constexpr uint32_t kIpaClientPort   = QCOM_SDX70_PORT_IPA_CLIENT;
constexpr uint32_t kGnssLocPort     = QCOM_SDX70_PORT_GNSS_LOC;
constexpr uint32_t kRadioPort       = 0x4200u;

constexpr uint32_t kEvSend          = 1u << 0;
constexpr uint32_t kEvRx            = 1u << 1;
constexpr uint32_t kFatal           = 1u << 31;

struct MmioWindow {
    IOMemoryMap *map;
    volatile uint8_t *va;
    uint64_t pa, size;
};

static bool mapWindow(MmioWindow &w, uint64_t pa, uint64_t size,
                      IOOptionBits opts = kIOMapInhibitCache)
{
    if (w.va && w.pa == pa && w.size >= size) return true;
    IODeviceMemory *mem = IODeviceMemory::withRange(pa, size);
    if (!mem) return false;
    IOMemoryMap *m = mem->map(opts);
    mem->release();
    if (!m) return false;
    w.map = m;
    w.va = reinterpret_cast<volatile uint8_t *>(m->getVirtualAddress());
    w.pa = pa;
    w.size = size;
    return w.va != nullptr;
}

static inline uint32_t rd(const MmioWindow &w, uint32_t off)
{
    return *reinterpret_cast<volatile uint32_t *>(w.va + off);
}

static inline void wr(const MmioWindow &w, uint32_t off, uint32_t val)
{
    *reinterpret_cast<volatile uint32_t *>(w.va + off) = val;
    __asm__ volatile("dsb sy" ::: "memory");
}

static inline void cleanToPoc(const void *ptr, size_t len)
{
    uintptr_t p = reinterpret_cast<uintptr_t>(ptr) & ~uintptr_t(63);
    const uintptr_t end = reinterpret_cast<uintptr_t>(ptr) + len;
    for (; p < end; p += 64)
        __asm__ volatile("dc civac, %0" :: "r"(p) : "memory");
    __asm__ volatile("dsb sy" ::: "memory");
}

static uint64_t mft_ms64()
{
    uint64_t ticks = 0, ns = 0;
    clock_get_uptime(&ticks);
    absolutetime_to_nanoseconds(ticks, &ns);
    return ns / 1000000ull;
}

static uint32_t mft_ms()
{
    return static_cast<uint32_t>(mft_ms64());
}

/* Telemetry & state shared with WAN / IMS / SIM / CommCenter includes */
static qcom_sdx70_config gCfg;
static qcom_sdx70_gnss_callbacks gGnssCb;
static IOLock *gTxLock;
static bool gStarted, gBasebandConfigured, gBasebandClassesInited;
static bool xiguaOwner = true, xiguaAdmitted = false;
static uint64_t xiguaEpoch = 1;
static uint32_t gRemoteNode = QCOM_QRTR_NODE_BROADCAST;
static uint32_t gSlave = 0;
static uint32_t gWakeFlags = 0;

static MmioWindow gSmemW, gIpccW, gRscW, gQmpW, ipaConfig, ipaGsi, ipaSmmu;
static QcomGlink gGlink;
static QcomGlinkChannel *gIpcrtrCh;
static uint8_t *gIpcrtrIntents;
static struct qrtr_state gQrtr;
static struct qcom_rmtfs_state gRmtfs;
static struct qcom_tftp_state gTftp;
static struct ci_handshake gIpaHs;
static struct MarbleFilterCache ipaFilters;
static struct QcomGsiRing ipaRings[4];
static struct qcom_apps_smmu_domain ipaSmmuDom;

struct IpaDmaState {
    IOBufferMemoryDescriptor *owner;
    ArmSmmu4KConfig config;
    ArmSmmu4KRange ranges[3];
    ArmSmmu4KResult tables;
    ArmSmmu4KContextImage image;
    uint8_t request[256];
};
static IpaDmaState ipaDma;

struct RadioPeer { uint32_t node, port; uint16_t txn; bool waiting; };
static RadioPeer radioPeers[4]; /* 0=DMS, 1=UIM, 2=NAS, 3=WDS */

/* Bounded 64-slot TX queue for GLINK IPCRTR */
struct TxEntry {
    uint32_t type, local, node, port, len;
    uint8_t data[QCOM_SDX70_IPCRTR_INTENT_SIZE];
};
static TxEntry *gTxQueue;
static TxEntry gTxScratch; /* Avoid ~17.4 KiB stack frame when flushTxQueue inlines into mpssWorkerMain. */
static uint32_t gTxHead, gTxCount;

/* Status telemetry arrays expected by shared WAN / IMS / SIM / Reinsert logic */
static volatile int32_t native_ipa_dma[12];
static volatile int32_t native_ipa_gsi[8];
static volatile int32_t native_ipa_ap[16];
static volatile int32_t native_ipa_notify[12];
static volatile int32_t native_ipa_publish[12];
static volatile int32_t native_ipa_domain[12];
static volatile int32_t native_ipa_init[20];
static volatile int32_t native_ipa_host[12];
static volatile int32_t native_xigua_dcm[8] = { 1 };
static volatile int32_t native_xigua_sim_slots[48] = { 1 };
static volatile int32_t native_xigua_ingress[12];
static volatile int32_t native_xigua_ims_excluded;

static void (*gDataReceiver)(uint32_t mux, const uint8_t *ip, uint32_t len, uint32_t ip_version);
static MarbleCellConfig gCellConfig;
static volatile uint32_t gSimSource;
static volatile uint64_t gVoiceDemand;
static volatile bool gVoiceOccupied;

static void wake(uint32_t bits)
{
    __atomic_fetch_or(&gWakeFlags, bits, __ATOMIC_RELEASE);
}

static void ipccRingGlink(void *)
{
    if (!gIpccW.va) return;
    /* IPCC_REG_SEND_ID: client << 16 | signal */
    wr(gIpccW, 0x0cu, (kIpccClientMpss << 16) | kIpccSigGlink);
}

static int qrtrEmit(uint32_t type, uint32_t local, uint32_t node, uint32_t port,
                    const uint8_t *body, uint32_t len)
{
    if (!gTxQueue || !gTxLock || len > QCOM_SDX70_IPCRTR_INTENT_SIZE)
        return EMSGSIZE;
    IOLockLock(gTxLock);
    if (gTxCount >= QCOM_SDX70_TX_QUEUE_SLOTS) {
        IOLockUnlock(gTxLock);
        return EAGAIN;
    }
    TxEntry &e = gTxQueue[(gTxHead + gTxCount) % QCOM_SDX70_TX_QUEUE_SLOTS];
    e.type = type; e.local = local; e.node = node; e.port = port; e.len = len;
    if (len && body) memcpy(e.data, body, len);
    gTxCount++;
    IOLockUnlock(gTxLock);
    wake(kEvSend);
    return 0;
}

static void basebandQrtrSend(uint32_t local, uint32_t node, uint32_t port,
                             const void *msg, uint32_t len)
{
    (void)qrtrEmit(QCOM_QRTR_DATA, local, node, port,
                   static_cast<const uint8_t *>(msg), len);
}

static void basebandQrtrDelClient(uint32_t local)
{
    uint8_t ctrl[20] = {};
    ctrl[0] = QCOM_QRTR_DEL_CLIENT;
    ctrl[4] = uint8_t(kLocalNode);
    ctrl[8] = uint8_t(local); ctrl[9] = uint8_t(local >> 8);
    ctrl[10] = uint8_t(local >> 16); ctrl[11] = uint8_t(local >> 24);
    (void)qrtrEmit(QCOM_QRTR_DEL_CLIENT, QCOM_QRTR_PORT_CTRL,
                   QCOM_QRTR_NODE_BROADCAST, QCOM_QRTR_PORT_CTRL, ctrl, sizeof(ctrl));
}

static bool smmuLockBridge(void *) { return gCfg.smmu.lock ? gCfg.smmu.lock(gCfg.smmu.context) : true; }
static void smmuUnlockBridge(void *) { if (gCfg.smmu.unlock) gCfg.smmu.unlock(gCfg.smmu.context); }
static uint32_t smmuReadBridge(void *, uint32_t off) { return rd(ipaSmmu, off); }
static void smmuWriteBridge(void *, uint32_t off, uint32_t val) { wr(ipaSmmu, off, val); }

static int observeIpaAp()
{
    if (!ipaSmmu.va || !ipaSmmuDom.routed) return 0;
    const unsigned cb = (ipaSmmuDom.pages + ipaSmmuDom.bank) * 4096u;
    const uint32_t fsr = rd(ipaSmmu, cb + 0x58u);
    if (fsr & 0xc00001feu) {
        native_ipa_ap[11] = int32_t(fsr);
        native_ipa_ap[12] = -EIO;
        return -EIO;
    }
    return 0;
}

static void queryRadio(bool) {}

#include "../commcenter/MarbleSimSlots.inc"
#include "../commcenter/MarbleReinsert.inc"
#include "../ims/QcomImsBearer.inc"
#include "../ipa/QcomIpaWan.inc"

/* Program exact SM8550 IPA v5.5 6-src / 7-dst resource group registers */
static int ipaProgramResourcesV55()
{
    if (!ipaConfig.va) return -EINVAL;
    wr(ipaConfig, QCOM_IPA_REG_QSB_MAX_WRITES, QCOM_IPA_V55_QSB_MAX_WRITES);
    wr(ipaConfig, QCOM_IPA_REG_QSB_MAX_READS, QCOM_IPA_V55_QSB_MAX_READS);

    for (unsigned t = 0; t < QCOM_IPA_V55_SRC_RSRC_TYPES; ++t) {
        for (unsigned w = 0; w < QCOM_IPA_V55_SRC_RSRC_WORDS; ++w) {
            const uint32_t off = QCOM_IPA_REG_SRC_RSRC_BASE + t * 0x20u + w * 4u;
            const uint32_t val = qcom_ipa_v55_rsrc_src[t][w];
            wr(ipaConfig, off, val);
            if (rd(ipaConfig, off) != val) return -EIO;
        }
    }
    for (unsigned t = 0; t < QCOM_IPA_V55_DST_RSRC_TYPES; ++t) {
        for (unsigned w = 0; w < QCOM_IPA_V55_DST_RSRC_WORDS; ++w) {
            const uint32_t off = QCOM_IPA_REG_DST_RSRC_BASE + t * 0x20u + w * 4u;
            const uint32_t val = qcom_ipa_v55_rsrc_dst[t][w];
            wr(ipaConfig, off, val);
            if (rd(ipaConfig, off) != val) return -EIO;
        }
    }
    return 0;
}

/* Activate APPS SMMU 4 KiB stage-1 context bank for SM8550 IPA AP SID 0x4a0 ONLY */
static int ipaActivateSmmuV55(uint32_t smem_item_off, uint32_t smem_item_size)
{
    if (!mapWindow(ipaSmmu, QCOM_APPS_SMMU_BASE, QCOM_APPS_SMMU_SIZE))
        return -EIO;
    const qcom_apps_smmu_io io = { nullptr, smmuReadBridge, smmuWriteBridge,
                                   smmuLockBridge, smmuUnlockBridge };
    const uint16_t sid = QCOM_IPA_V55_SID_AP;
    int rc = qcom_apps_smmu_pick(&io, &sid, nullptr, 1u, &ipaSmmuDom);
    if (rc) return rc;

    const unsigned hw_oas = qcom_apps_smmu_oas_bits(ipaSmmuDom.id2);
    const unsigned out_bits = gCfg.smmu_output_bits ? gCfg.smmu_output_bits : (hw_oas >= 40u ? 40u : 36u);
    const uint32_t arena = gCfg.enable_wan ? uint32_t(MwArena) : 0x40000u;
    const uint32_t pt_pages = (arena / 4096u) + 16u;
    const uint32_t total = arena + pt_pages * 4096u;

    ipaDma.owner = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, kIODirectionInOut | kIOMemoryPhysicallyContiguous,
        total, (UINT64_C(1) << out_bits) - 1ull);
    if (!ipaDma.owner) return -ENOMEM;

    const uint64_t pa = ipaDma.owner->getPhysicalAddress();
    auto *va = static_cast<uint8_t *>(ipaDma.owner->getBytesNoCopy());
    if (!va || qcom_ipa_v55_ap_ranges(ipaDma.ranges, QCOM_IPA_V55_SID_AP, out_bits,
                                      pa, arena, smem_item_off, smem_item_size))
        return -EINVAL;

    memset(va, 0, total);
    ipaDma.config = { 32u, out_bits, pa + arena, pt_pages };
    rc = ArmSmmu4KBuild(&ipaDma.config, ipaDma.ranges, 3u,
                        reinterpret_cast<uint64_t *>(va + arena), pt_pages, &ipaDma.tables);
    if (rc) return rc;
    cleanToPoc(va + arena, pt_pages * 4096u);

    ArmSmmu4KContextConfig ctx = {};
    ctx.lower = &ipaDma.config;
    ctx.lower_tables = &ipaDma.tables;
    ctx.id0 = ipaSmmuDom.id0;
    ctx.id2 = ipaSmmuDom.id2;
    ctx.asid = ipaSmmuDom.asid;
    rc = ArmSmmu4KEncodeContext(&ctx, &ipaDma.image);
    if (rc) return rc;

    /* Program context bank registers and route SID 0x4a0 (never 0x4a2 uC) */
    const unsigned cb = (ipaSmmuDom.pages + ipaSmmuDom.bank) * 4096u;
    if (io.lock && !io.lock(io.context)) return -EBUSY;
    wr(ipaSmmu, 0x1000u + ipaSmmuDom.bank * 4u, ipaDma.image.cbar);
    wr(ipaSmmu, 0x1800u + ipaSmmuDom.bank * 4u, ipaDma.image.cba2r);
    wr(ipaSmmu, cb + 0x20u, uint32_t(ipaDma.image.ttbr0));
    wr(ipaSmmu, cb + 0x24u, uint32_t(ipaDma.image.ttbr0 >> 32));
    wr(ipaSmmu, cb + 0x30u, ipaDma.image.tcr);
    wr(ipaSmmu, cb + 0x34u, ipaDma.image.tcr2);
    wr(ipaSmmu, cb + 0x38u, ipaDma.image.mair0);
    wr(ipaSmmu, cb + 0x3cu, ipaDma.image.mair1);
    wr(ipaSmmu, cb + 0x00u, ipaDma.image.sctlr);
    if (io.unlock) io.unlock(io.context);

    rc = qcom_apps_smmu_route(&io, &ipaSmmuDom);
    if (rc) return rc;

    native_ipa_dma[0] = 4;
    native_ipa_dma[6] = int32_t(arena);
    native_ipa_ap[0] = 6;
    return 0;
}

/* Bring up IPA v5.5 MMIO, SRAM canaries, resource groups, GSI 3.0 rings, and INIT_DRIVER request */
static int ipaBringUpV55()
{
    if (!mapWindow(ipaConfig, QCOM_IPA_V55_REG_BASE, QCOM_IPA_V55_REG_SIZE + QCOM_IPA_V55_SHARED_SIZE) ||
        !mapWindow(ipaGsi, QCOM_IPA_V55_GSI_BASE, QCOM_IPA_V55_GSI_SIZE))
        return -EIO;

    const uint32_t flavor = rd(ipaConfig, QCOM_IPA_REG_FLAVOR_0);
    const uint32_t shared = rd(ipaConfig, QCOM_IPA_REG_SHARED_MEM_SIZE);
    if (!qcom_ipa_v55_flavor_valid(flavor, shared)) return -ENODEV;

    auto *ram = reinterpret_cast<volatile uint32_t *>(ipaConfig.va + QCOM_IPA_V55_REG_SIZE);
    if (qcom_ipa_v55_sram_guards(ram, QCOM_IPA_V55_SHARED_SIZE, flavor, shared, 1))
        return -EIO;
    if (ipaProgramResourcesV55())
        return -EIO;

    /* Initialize GSI 3.0 EE0 ring metadata (CMD_TX, LAN_RX, WAN_TX, WAN_RX) */
    for (unsigned i = 0; i < 4u; ++i) {
        if (qcom_gsi_ring(&ipaRings[i], i, 32u, 32u, uint32_t(native_ipa_dma[6])))
            return -EINVAL;
    }
    native_ipa_gsi[0] = 3;

    const uint32_t smem_off = uint32_t(native_ipa_domain[3]);
    const uint32_t smem_sz = uint32_t(native_ipa_domain[4]);
    auto *stats = reinterpret_cast<volatile uint32_t *>(gSmemW.va + smem_off);
    (void)marble_ipa_stats_init(stats, smem_sz);

    const size_t n = qcom_ipa_v55_init_request(
        ipaDma.request, sizeof(ipaDma.request), 1u, flavor, shared,
        CI_PLATFORM_MSM_ANDROID, smem_sz, uint32_t(kSmemBase) + smem_off);
    if (!n) return -EINVAL;
    native_ipa_dma[4] = int32_t(n);
    native_ipa_init[0] = 3;
    return 0;
}

static void ensureBasebandConfigured()
{
    if (gBasebandConfigured || !coachz_baseband_enabled()) return;
    if (!gBasebandClassesInited) {
        void *handle = OSMetaClass::preModLoad(&g_kernel_kmod_info ? g_kernel_kmod_info.name : "QcomSdx70Baseband");
        qcom_sdx70_baseband_static_init();
        if (OSMetaClass::postModLoad(handle) != KERN_SUCCESS) return;
        gBasebandClassesInited = true;
    }
    xigua_commcenter_set_sim_source(0); /* 1:1 DSDS slot mapping */
    coachz_baseband_configure(basebandQrtrSend, basebandQrtrDelClient);
    gBasebandConfigured = true;
}

static int qrtrLinkSend(void *, uint32_t, uint32_t, uint32_t, const void *pkt, uint32_t len)
{
    if (!gIpcrtrCh) return -1;
    return qcom_glink_send(&gGlink, gIpcrtrCh, pkt, len) == QcomGlinkOk ? 0 : -1;
}

static int tftpSendBridge(void *, uint32_t local, uint32_t node, uint32_t port,
                          const uint8_t *data, uint32_t len)
{
    return qrtrEmit(QCOM_QRTR_DATA, local, node, port, data, len);
}

static void onQrtrServer(void *, uint32_t svc, uint32_t inst, uint32_t node, uint32_t port)
{
    if (gRemoteNode == QCOM_QRTR_NODE_BROADCAST && node && node != kLocalNode)
        gRemoteNode = node;

    /* Unified GNSS LOC (0x10) hook on the same modem QRTR worker */
    if (svc == QCOM_SDX70_SVC_LOC && gGnssCb.on_loc_server)
        gGnssCb.on_loc_server(gGnssCb.context, inst, node, port, port != 0u);

    if (ci_is_modem_service(svc, inst) && port) {
        native_ipa_host[1] = int32_t(port);
        if (native_ipa_init[0] == 3 && native_ipa_dma[4] > 0) {
            if (!qrtrEmit(QCOM_QRTR_DATA, kIpaClientPort, node, port,
                          ipaDma.request, uint32_t(native_ipa_dma[4])))
                native_ipa_init[0] = 4;
        }
    }

    ensureBasebandConfigured();
    if (gBasebandConfigured) {
        if (port) coachz_baseband_new_server(svc, inst, node, port);
        else coachz_baseband_del_server(svc, node, port);
    }
}

static void handleIpaHost(uint32_t src_node, uint32_t src_port, const uint8_t *body, uint32_t len)
{
    struct ci_msg m;
    if (!ci_parse(body, len, &m)) return;
    uint8_t rsp[512];
    if (m.id == CI_INDICATION_REGISTER) {
        const size_t n = ci_success_rsp(rsp, sizeof(rsp), m.txn, m.id);
        if (n && !qrtrEmit(QCOM_QRTR_DATA, kIpaHostPort, src_node, src_port, rsp, uint32_t(n))) {
            ci_on_indication_register_answered(&gIpaHs);
        }
    } else if (m.id == CI_DRIVER_INIT_COMPLETE) {
        const size_t n = ci_success_rsp(rsp, sizeof(rsp), m.txn, m.id);
        if (n && !qrtrEmit(QCOM_QRTR_DATA, kIpaHostPort, src_node, src_port, rsp, uint32_t(n))) {
            ci_on_driver_init_complete_answered(&gIpaHs);
        }
    } else if (m.id == 0x23u) {
        if (!marble_stage_filters(&ipaFilters, &m)) {
            const size_t n = marble_filter_reply(&ipaFilters, m.txn, rsp, sizeof(rsp));
            if (n) (void)qrtrEmit(QCOM_QRTR_DATA, kIpaHostPort, src_node, src_port, rsp, uint32_t(n));
        }
    } else if (m.id == 0x27u) {
        struct MarbleIpaConfig cfg;
        if (!marble_ipa_config(&m, &cfg)) {
            const size_t n = ci_success_rsp(rsp, sizeof(rsp), m.txn, m.id);
            if (n) (void)qrtrEmit(QCOM_QRTR_DATA, kIpaHostPort, src_node, src_port, rsp, uint32_t(n));
        }
    }
    const struct ci_step step = ci_ready_step(&gIpaHs);
    if (step.send_init_complete) {
        const size_t n = ci_init_complete_ind(rsp, sizeof(rsp), 1u);
        if (n && !qrtrEmit(QCOM_QRTR_DATA, kIpaHostPort, src_node, src_port, rsp, uint32_t(n))) {
            ci_indication_sent(&gIpaHs);
            (void)ci_ready_step(&gIpaHs);
        }
    }
}

static void onQrtrData(void *, uint32_t dst_port, uint32_t src_node, uint32_t src_port,
                       const void *body_v, uint32_t len)
{
    const auto *body = static_cast<const uint8_t *>(body_v);
    if (dst_port == kLocatorPort) {
        uint8_t out[512];
        uint32_t out_len = 0, found = 0;
        if (qcom_servreg_serve(body, len, out, sizeof(out), &out_len, &found))
            (void)qrtrEmit(QCOM_QRTR_DATA, kLocatorPort, src_node, src_port, out, out_len);
        return;
    }
    if (dst_port == kRmtfsPort) {
        uint8_t out[128];
        const uint32_t out_len = qcom_rmtfs_serve(&gRmtfs, body, len, out, sizeof(out));
        if (out_len) (void)qrtrEmit(QCOM_QRTR_DATA, kRmtfsPort, src_node, src_port, out, out_len);
        return;
    }
    if (dst_port == kTftpPort || dst_port == kTftpAltPort ||
        (dst_port >= QCOM_TFTP_TRANSFER_PORT_BASE &&
         dst_port < QCOM_TFTP_TRANSFER_PORT_BASE + QCOM_TFTP_TRANSFER_SLOTS)) {
        qcom_tftp_receive(&gTftp, dst_port, src_node, src_port, body, len);
        return;
    }
    if (dst_port == kIpaHostPort) {
        handleIpaHost(src_node, src_port, body, len);
        return;
    }
    if (dst_port == kIpaClientPort) {
        struct ci_msg m;
        struct ci_init_driver_rsp dr = {};
        if (ci_parse(body, len, &m) && ci_init_driver_rsp_parse(&m, &dr) && dr.ok) {
            ci_on_init_driver_success(&gIpaHs);
            native_ipa_init[0] = 5;
        }
        return;
    }
    if (dst_port == kImsDcmPort) {
        QmQrtrQmiMessage m = {};
        if (marbleQmiView(body, len, m))
            (void)qcomIms::request(src_node, src_port, m);
        return;
    }
    if (dst_port >= qcomIms::firstPort && dst_port <= qcomIms::lastPort) {
        qcomIms::receive(dst_port, src_node, src_port, body, len);
        return;
    }
    if (dst_port == kGnssLocPort) {
        if (gGnssCb.on_loc_data)
            gGnssCb.on_loc_data(gGnssCb.context, src_node, src_port, body, len);
        return;
    }
    if (dst_port == kSimPort) {
        msReply(src_node, src_port, body, len);
        mrPhysical();
        return;
    }
    if (dst_port == kReinsertPort) {
        mrReply(src_node, src_port, body, len);
        return;
    }
    if (gBasebandConfigured)
        (void)coachz_baseband_qrtr(dst_port, src_node, src_port, body, len);
}

static void onQrtrLookup(void *, uint32_t svc, uint32_t, uint32_t node)
{
    if (!svc || svc == QCOM_SERVREG_SERVICE)
        qrtr_send_new_server(&gQrtr, node, QCOM_SERVREG_SERVICE, QCOM_SERVREG_VERSION, QCOM_SERVREG_INSTANCE, kLocatorPort);
    if (!svc || svc == QCOM_RMTFS_SERVICE)
        qrtr_send_new_server(&gQrtr, node, QCOM_RMTFS_SERVICE, QCOM_RMTFS_VERSION, QCOM_RMTFS_INSTANCE, kRmtfsPort);
    if (!svc || svc == QCOM_TFTP_SERVICE) {
        qrtr_send_new_server(&gQrtr, node, QCOM_TFTP_SERVICE, QCOM_TFTP_VERSION, 0u, kTftpPort);
        qrtr_send_new_server(&gQrtr, node, QCOM_TFTP_SERVICE, QCOM_TFTP_VERSION_ALT, 0u, kTftpAltPort);
    }
    if (!svc || svc == CI_IPA_SERVICE)
        qrtr_send_new_server(&gQrtr, node, CI_IPA_SERVICE, CI_IPA_VERSION, CI_HOST_INSTANCE, kIpaHostPort);
    if (!svc || svc == QCOM_SDX70_SVC_IMS_DCM)
        qrtr_send_new_server(&gQrtr, node, QCOM_SDX70_SVC_IMS_DCM, 1u, 0u, kImsDcmPort);
}

static void onGlinkState(void *, QcomGlinkChannel *, int up)
{
    if (!up) return;
    qrtr_init(&gQrtr, kLocalNode, qrtrLinkSend, onQrtrServer, nullptr);
    qrtr_set_data_handler(&gQrtr, onQrtrData);
    qrtr_set_lookup_handler(&gQrtr, onQrtrLookup);
}

static void onGlinkRx(void *, QcomGlinkChannel *, const uint8_t *data, uint32_t len)
{
    qrtr_receive(&gQrtr, data, len);
}

static void flushTxQueue()
{
    while (gTxQueue && gTxLock) {
        IOLockLock(gTxLock);
        if (!gTxCount) { IOLockUnlock(gTxLock); break; }
        gTxScratch = gTxQueue[gTxHead];
        IOLockUnlock(gTxLock);
        int rc = (gTxScratch.type == QCOM_QRTR_DATA)
            ? qrtr_send_data(&gQrtr, gTxScratch.local, gTxScratch.node, gTxScratch.port, gTxScratch.data, gTxScratch.len)
            : qrtr_send_from(&gQrtr, gTxScratch.local, gTxScratch.node, gTxScratch.port, gTxScratch.type, gTxScratch.data, gTxScratch.len);
        if (rc != 0) break;
        IOLockLock(gTxLock);
        gTxHead = (gTxHead + 1u) % QCOM_SDX70_TX_QUEUE_SLOTS;
        gTxCount--;
        IOLockUnlock(gTxLock);
    }
}

static void mpssWorkerMain(void *, wait_result_t)
{
    /* 1. Map SMEM + IPCC + AOP QMP and initialize host services */
    if (!mapWindow(gSmemW, kSmemBase, kSmemSize, kIOMapWriteCombineCache) ||
        !mapWindow(gIpccW, kIpccAppsBase, 0x10000u) ||
        !mapWindow(gQmpW, kAossQmpBase, 0x1000u))
        return;

    qcom_rmtfs_init(&gRmtfs, &gCfg.rmtfs);
    qcom_tftp_init(&gTftp, &gCfg.tftp, tftpSendBridge, nullptr);
    ci_setup(&gIpaHs);
    native_xigua_ims2[0] = gCfg.enable_ims_sim2 ? 1 : 0;
    native_xigua_wan[0] = gCfg.enable_wan ? 1 : 0;

    /* 2. Locate SMEM item 497 (0xb000) and activate APPS SMMU 4K (SID 0x4a0) + IPA v5.5 */
    const QcomSmem smem = { gSmemW.va, uint32_t(kSmemSize) };
    QcomSmemPartition mpssPart = {}, globalPart = {};
    uint32_t ipa_smem_off = 0, ipa_smem_size = 0;
    if (qcom_smem_partition(&smem, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &globalPart) == QcomSmemOk &&
        qcom_smem_find(&smem, &globalPart, QCOM_IPA_V55_SMEM_ITEM, &ipa_smem_off, &ipa_smem_size) == QcomSmemOk &&
        ipa_smem_size == QCOM_IPA_V55_SMEM_SIZE) {
        native_ipa_domain[3] = int32_t(ipa_smem_off);
        native_ipa_domain[4] = int32_t(ipa_smem_size);
        if (!ipaActivateSmmuV55(ipa_smem_off, ipa_smem_size))
            (void)ipaBringUpV55();
    }

    /* 3. Open upgraded GLINK IPCRTR (17408 B x 10 intents) */
    gIpcrtrIntents = static_cast<uint8_t *>(
        IOMallocData(QCOM_SDX70_IPCRTR_INTENT_SIZE * QCOM_SDX70_IPCRTR_INTENT_COUNT));
    gTxQueue = static_cast<TxEntry *>(IOMallocData(sizeof(TxEntry) * QCOM_SDX70_TX_QUEUE_SLOTS));
    if (!gIpcrtrIntents || !gTxQueue) return;

    uint32_t desc_off = 0, desc_sz = 0, tx_off = 0, tx_sz = 0, rx_off = 0, rx_sz = 0;
    if (qcom_smem_partition(&smem, QCOM_SMEM_HOST_APPS, kSmemHostMpss, &mpssPart) == QcomSmemOk &&
        qcom_smem_find(&smem, &mpssPart, kGlinkDescItem, &desc_off, &desc_sz) == QcomSmemOk &&
        qcom_smem_find(&smem, &mpssPart, kGlinkTxItem, &tx_off, &tx_sz) == QcomSmemOk && tx_sz) {
        const bool has_rx = qcom_smem_find(&smem, &mpssPart, kGlinkRxItem, &rx_off, &rx_sz) == QcomSmemOk;
        auto *desc = reinterpret_cast<volatile uint32_t *>(gSmemW.va + desc_off);
        auto *tx_buf = gSmemW.va + tx_off;
        auto *rx_buf = has_rx ? (gSmemW.va + rx_off) : nullptr;
        QcomGlinkFifo txf = { &desc[1], &desc[0], tx_buf, tx_sz };
        QcomGlinkFifo rxf = { &desc[3], &desc[2], rx_buf, has_rx ? rx_sz : 0u };
        qcom_glink_init(&gGlink, txf, rxf, ipccRingGlink, nullptr);
        static const QcomGlinkClient client = { onGlinkState, onGlinkRx };
        gIpcrtrCh = qcom_glink_channel(&gGlink, "IPCRTR",
                                       QCOM_SDX70_IPCRTR_INTENT_SIZE,
                                       QCOM_SDX70_IPCRTR_INTENT_COUNT,
                                       gIpcrtrIntents, &client, nullptr, 1);
    }

    /* 4. Main unified worker loop (GLINK + QRTR + IPA WAN + IMS DCM + SIM + CommCenter) */
    for (;;) {
        (void)qcom_glink_poll(&gGlink);
        (void)qrtr_flush_hello_reply(&gQrtr);
        flushTxQueue();
        msPoll();
        mrPoll();
        qcomIms::poll();
        mwPoll();
        if (gBasebandConfigured) coachz_baseband_poll();
        IOSleep(2);
    }
}

} // namespace

extern "C" void coachz_modem_data_receiver(void (*receiver)(uint32_t, const uint8_t *, uint32_t, uint32_t))
{
    gDataReceiver = receiver;
}

extern "C" void fuxi_modem_ipcc_id(uint32_t id)
{
    if ((id >> 16) == kIpccClientMpss) {
        wake((id & 0xffffu) == kIpccSigSmp2p ? 2u : 1u);
    }
}

extern "C" void marble_cell_config_set(const MarbleCellConfig *value)
{
    const uint32_t next = gCellConfig.generation + 1u;
    gCellConfig = value ? *value : MarbleCellConfig{};
    gCellConfig.generation = next;
    native_xigua_service[1] = (int32_t)gCellConfig.active;
    native_xigua_service[2] = (int32_t)next;
}

extern "C" void marble_voice_demand(uint64_t demand)
{
    __atomic_store_n(&gVoiceDemand, demand, __ATOMIC_RELEASE);
}

extern "C" void marble_voice_occupied(bool occupied)
{
    __atomic_store_n(&gVoiceOccupied, occupied, __ATOMIC_RELEASE);
}

extern "C" void xigua_commcenter_set_sim_source(unsigned source)
{
    __atomic_store_n(&gSimSource, source, __ATOMIC_RELEASE);
}

extern "C" void qcom_sdx70_set_gnss_callbacks(const struct qcom_sdx70_gnss_callbacks *cb)
{
    if (cb) gGnssCb = *cb;
    else gGnssCb = {};
}

extern "C" int qcom_sdx70_gnss_send_loc(uint32_t dst_node, uint32_t dst_port,
                                        const uint8_t *body, uint32_t length)
{
    if (!body || !length) return EINVAL;
    return qrtrEmit(QCOM_QRTR_DATA, kGnssLocPort, dst_node, dst_port, body, length);
}

extern "C" int qcom_sdx70_start(const struct qcom_sdx70_config *cfg)
{
    if (!cfg) return EINVAL;
    if (gStarted) return EALREADY;
    gCfg = *cfg;
    qcom_sdx70_set_voice_callbacks(&cfg->voice);
    qcom_sdx70_set_gnss_callbacks(&cfg->gnss);
    gTxLock = IOLockAlloc();
    if (!gTxLock) return ENOMEM;
    gStarted = true;

    thread_t worker = nullptr;
    if (kernel_thread_start(mpssWorkerMain, nullptr, &worker) != KERN_SUCCESS) {
        gStarted = false;
        return EIO;
    }
    thread_deallocate(worker);
    return 0;
}
