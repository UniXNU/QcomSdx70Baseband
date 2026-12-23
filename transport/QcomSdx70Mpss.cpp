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
#define QCOM_QRTR_HELLO_CMD      QRTR_TYPE_HELLO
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
volatile int32_t native_sdx70_boot_stats[16];
}

namespace {

/* SM8550 hardware constants */
constexpr uint64_t kSmemBase        = QCOM_IPA_V55_SMEM_BASE;
constexpr uint64_t kSmemSize        = QCOM_IPA_V55_SMEM_WINDOW;
constexpr uint64_t kTcsrMutexBase   = 0x01f43000ull;
constexpr uint64_t kAossQmpBase     = 0x0c300000ull;
constexpr uint64_t kAossQmpSize     = 0x00000400ull;
constexpr uint64_t kIpccAppsBase    = 0x00408000ull;
constexpr uint64_t kMpssDtbBase     = 0x9b000000ull;
constexpr uint64_t kMpssDtbSize     = 0x00080000ull;
constexpr uint64_t kMpssImageBase   = 0x8a800000ull;
constexpr uint64_t kMpssImageSize   = 0x10800000ull;
constexpr uint64_t kIpaFwBase       = 0x9b080000ull;
constexpr uint64_t kIpaFwSize       = 0x00010000ull;
constexpr uint32_t kGlinkFifoBytes  = 0x00004000u;
constexpr uint32_t kMdtChunkBytes   = 256u * 1024u;
constexpr uint32_t kRscTcsIndex     = 2u;
constexpr uint32_t kIpccClientMpss  = 2u;
constexpr uint32_t kIpccSigGlink    = 0u;
constexpr uint32_t kIpccSigSmp2p    = 2u;
constexpr uint32_t kSmemHostMpss    = 1u;
constexpr uint32_t kGlinkDescItem   = 478u;
constexpr uint32_t kGlinkTxItem     = 479u;
constexpr uint32_t kGlinkRxItem     = 480u;
constexpr uint32_t kSmp2pInItem     = 0x1b3u;
constexpr uint32_t kSmp2pOutItem    = 0x1acu;
constexpr uint32_t kSmp2pFatal      = 1u << 0;
constexpr uint32_t kSmp2pReady      = 1u << 1;
constexpr const char *kModemLoadMsg = "{class: image, res: load_state, name: modem, val: on}";

enum BootStage : int32_t {
    kBsMapped     = 1,
    kBsAssigned   = 2,
    kBsRails      = 3,
    kBsSmp2pIpcc  = 4,
    kBsDtbLoaded  = 5,
    kBsQmp        = 6,
    kBsDtbReset   = 7,
    kBsModemReset = 8,
    kBsReady      = 9,
    kBsIpaFw      = 10,
    kBsGlinkUp    = 11,
};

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

static MmioWindow gSmemW, gMutexW, gIpccW, gRscW, gQmpW, gLowMetaW, ipaConfig, ipaGsi, ipaSmmu;
static QcomSmp2p gSmp2p;
static QcomQmp gQmp;
static QcomGlink gGlink;
static QcomGlinkChannel *gIpcrtrCh;
static volatile uint32_t gGlinkUp;
static uint8_t gLookupSent;
static uint32_t gAnnouncedHellos;
static uint64_t gLookupAtMs;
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
    wr(gIpccW, QCOM_IPCC_SEND, qcom_ipcc_id(kIpccClientMpss, kIpccSigGlink));
}

static void kickSmp2p()
{
    if (!gIpccW.va) return;
    wr(gIpccW, QCOM_IPCC_SEND, qcom_ipcc_id(kIpccClientMpss, kIpccSigSmp2p));
}

static void kickAop(void *)
{
    if (!gIpccW.va) return;
    wr(gIpccW, QCOM_IPCC_SEND, qcom_ipcc_id(QCOM_IPCC_CLIENT_AOP, QCOM_IPCC_SIGNAL_GLINK_QMP));
}

/* Strictly aligned volatile stores for Device-GRE write-combine DRAM outside 0x8c0000000. */
static void copyToDevice(volatile uint8_t *dst, const uint8_t *src, size_t len)
{
    for (; len && (reinterpret_cast<uintptr_t>(dst) & 7u); --len) *dst++ = *src++;
    for (; len >= 8u; len -= 8u, dst += 8u, src += 8u) {
        uint64_t w = 0;
        memcpy(&w, src, sizeof(w));
        *reinterpret_cast<volatile uint64_t *>(dst) = w;
    }
    for (; len; --len) *dst++ = *src++;
}

static void zeroDevice(volatile uint8_t *dst, size_t len)
{
    for (; len && (reinterpret_cast<uintptr_t>(dst) & 7u); --len) *dst++ = 0;
    for (; len >= 8u; len -= 8u, dst += 8u)
        *reinterpret_cast<volatile uint64_t *>(dst) = 0;
    for (; len; --len) *dst++ = 0;
}

struct ScmResult { int64_t x0; uint64_t x1; };

static ScmResult smcCall(uint32_t svc, uint32_t cmd, uint32_t arginfo,
                         uint64_t a, uint64_t b, uint64_t c, uint64_t d)
{
    ScmResult res = { -1, 0 };
    for (unsigned busy = 0; busy < 20u; ++busy) {
        uint64_t fn = qcom_scm_fn(svc, cmd), session = 0;
        unsigned resumes = 0;
        for (;;) {
            register uint64_t x0 __asm__("x0") = fn;
            register uint64_t x1 __asm__("x1") = arginfo;
            register uint64_t x2 __asm__("x2") = a;
            register uint64_t x3 __asm__("x3") = b;
            register uint64_t x4 __asm__("x4") = c;
            register uint64_t x5 __asm__("x5") = d;
            register uint64_t x6 __asm__("x6") = session;
            register uint64_t x7 __asm__("x7") = 0;
            __asm__ volatile("smc #0"
                             : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3),
                               "+r"(x4), "+r"(x5), "+r"(x6), "+r"(x7)
                             :: "x8", "x9", "x10", "x11", "x12", "x13",
                                "x14", "x15", "x16", "x17", "memory");
            res = { static_cast<int64_t>(x0), x1 };
            if (res.x0 != QCOM_SCM_INTERRUPTED || ++resumes > 100000u) break;
            fn = QCOM_SCM_INTERRUPTED;
            session = x6;
        }
        if (res.x0 != QCOM_SCM_V2_EBUSY) break;
        IOSleep(30);
    }
    return res;
}

static bool lockSmem()
{
    if (!gMutexW.va) return false;
    for (unsigned i = 0; i < 1000u; ++i) {
        wr(gMutexW, 0, 1u);
        if (rd(gMutexW, 0) == 1u) return true;
        IODelay(10);
    }
    return false;
}

static void unlockSmem()
{
    if (gMutexW.va) wr(gMutexW, 0, 0u);
}

static int allocSmemItem(const QcomSmem *smem, const QcomSmemPartition *part,
                         uint16_t item, uint32_t size)
{
    if (!lockSmem()) return -EBUSY;
    const int rc = qcom_smem_alloc(smem, part, item, size);
    unlockSmem();
    return (rc == QcomSmemExists) ? 0 : rc;
}

static int assignRegion(uint64_t mem_addr, uint64_t mem_size,
                        const uint32_t *src_vmids, unsigned src_count,
                        const uint32_t *dst_vmids, const uint32_t *dst_perms, unsigned dst_count,
                        int32_t *out_x0)
{
    const uint64_t block_bytes = fuxi_modem_assign_block_size(src_count, dst_count);
    const uint64_t total = block_bytes + FUXI_MODEM_ASSIGN_EXT_SIZE;
    if (total > 4096u) return -EINVAL;
    IOBufferMemoryDescriptor *buf = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, kIODirectionInOut | kIOMemoryPhysicallyContiguous,
        4096u, 0xfffffffffffff000ull);
    if (!buf || buf->prepare() != kIOReturnSuccess) {
        if (buf) buf->release();
        return -ENOMEM;
    }
    auto *va = static_cast<uint8_t *>(buf->getBytesNoCopy());
    const uint64_t base = buf->getPhysicalSegment(0, nullptr, kIOMemoryMapperNone);
    if (!va || !base) {
        buf->complete();
        buf->release();
        return -EIO;
    }
    memset(va, 0, 4096u);
    fuxi_modem_assign_write_block_many(va, mem_addr, mem_size,
                                       src_vmids, src_count, dst_vmids, dst_perms, dst_count);
    const uint64_t map_phys = base + fuxi_modem_assign_mem_map_offset(src_count);
    const uint64_t dst_phys = base + fuxi_modem_assign_perm_offset(src_count, dst_count);
    fuxi_modem_assign_write_ext(va + block_bytes,
                                uint64_t(src_count) * FUXI_MODEM_ASSIGN_SRC_ENTRY,
                                dst_phys,
                                uint64_t(dst_count) * FUXI_MODEM_ASSIGN_PERM_SIZE);
    cleanToPoc(va, size_t(total));
    const ScmResult r = smcCall(FUXI_MODEM_MP_SVC, FUXI_MODEM_MP_ASSIGN, fuxi_modem_assign_arginfo(),
                                map_phys, FUXI_MODEM_ASSIGN_MEM_MAP_SIZE, base, base + block_bytes);
    buf->complete();
    buf->release();
    if (out_x0) *out_x0 = int32_t(r.x0);
    return fuxi_modem_scm_ok(r.x0, r.x1) ? 0 : -EACCES;
}

static bool sendRscActive(const QcomRscLayout *layout, const uint32_t *addrs,
                          const uint32_t *vals, unsigned count)
{
    QcomRpmhWrite writes[16];
    const unsigned n = qcom_rpmh_active_request(layout, kRscTcsIndex, addrs, vals, count, writes, 16u);
    if (!n) return false;
    const uint32_t en = rd(gRscW, QCOM_SDX70_RSC_TCS_OFFSET) | (1u << kRscTcsIndex);
    wr(gRscW, QCOM_SDX70_RSC_TCS_OFFSET, en);
    for (unsigned i = 0; i < n; ++i)
        wr(gRscW, QCOM_SDX70_RSC_TCS_OFFSET + writes[i].offset, writes[i].value);
    const uint64_t deadline = mft_ms64() + 100ull;
    bool done = false;
    while (mft_ms64() < deadline) {
        if (rd(gRscW, QCOM_SDX70_RSC_TCS_OFFSET + layout->irq_status) & (1u << kRscTcsIndex)) {
            done = true;
            break;
        }
        IOSleep(1);
    }
    const unsigned fin = qcom_rpmh_finish(layout, kRscTcsIndex, writes, 16u);
    for (unsigned i = 0; i < fin; ++i)
        wr(gRscW, QCOM_SDX70_RSC_TCS_OFFSET + writes[i].offset, writes[i].value);
    return done;
}

static int voteModemRailsAndIpa()
{
    MmioWindow cmdDbW = {};
    if (!mapWindow(cmdDbW, QCOM_SDX70_CMD_DB_BASE, QCOM_SDX70_CMD_DB_SIZE, kIOMapWriteCombineCache))
        return -ENOMEM;
    auto *copy = static_cast<uint8_t *>(IOMallocData(QCOM_SDX70_CMD_DB_SIZE));
    if (!copy) return -ENOMEM;
    for (uint32_t i = 0; i < QCOM_SDX70_CMD_DB_SIZE; i += 4u) {
        const uint32_t v = rd(cmdDbW, i);
        memcpy(copy + i, &v, 4u);
    }
    const uint32_t drv_id = qcom_sdx70_rsc_drv_id(rd(gRscW, 0));
    const QcomRscLayout layout = qcom_rsc_layout(drv_id);

    QcomRpmhResource cx = {}, mss = {}, cn0 = {}, mc0 = {}, ip0 = {};
    int rc = 0;
    if (qcom_cmd_db_find(copy, QCOM_SDX70_CMD_DB_SIZE, "cx.lvl", &cx) || !cx.level_count) {
        rc = -ENOENT;
    } else {
        uint32_t addrs[2] = { cx.address, 0 };
        uint32_t vals[2]  = { cx.level_count - 1u, 0 };
        unsigned count = 1u;
        if (!qcom_cmd_db_find(copy, QCOM_SDX70_CMD_DB_SIZE, "mss.lvl", &mss) && mss.level_count) {
            addrs[1] = mss.address;
            vals[1] = mss.level_count - 1u;
            count = 2u;
        }
        (void)sendRscActive(&layout, addrs, vals, count);
    }
    if (!rc &&
        !qcom_cmd_db_find(copy, QCOM_SDX70_CMD_DB_SIZE, "CN0", &cn0) &&
        !qcom_cmd_db_find(copy, QCOM_SDX70_CMD_DB_SIZE, "MC0", &mc0) &&
        !qcom_cmd_db_find(copy, QCOM_SDX70_CMD_DB_SIZE, "IP0", &ip0)) {
        const uint32_t addrs[3] = { cn0.address, mc0.address, ip0.address };
        const uint32_t vals[3]  = { QCOM_SDX70_BCM_CN0_VOTE, QCOM_SDX70_BCM_MC0_VOTE, QCOM_SDX70_BCM_IP0_VOTE };
        if (!sendRscActive(&layout, addrs, vals, 3u))
            IOLog("[sdx70] IPA BCM vote timed out\n");
    }
    IOFreeData(copy, QCOM_SDX70_CMD_DB_SIZE);
    if (cmdDbW.map) cmdDbW.map->release();
    return rc;
}

struct SplitMdt {
    uint8_t mdt[16384];
    size_t mdt_len;
    QcomMdtSplit split;
    QcomMdtImage img;
    const char *stem;
};
static SplitMdt gDtbImg, gModemImg, gIpaImg;
static uint8_t *gMdtBounce;

static int splitReadPiece(void *ctx, unsigned piece, uint64_t offset, void *to, size_t len)
{
    auto *s = static_cast<SplitMdt *>(ctx);
    if (piece == 0u) {
        if (offset > s->mdt_len || len > s->mdt_len - offset) return -EINVAL;
        memcpy(to, s->mdt + offset, len);
        return 0;
    }
    char name[64];
    snprintf(name, sizeof(name), "%s.b%02u", s->stem, piece);
    if (gCfg.fw.read_range)
        return gCfg.fw.read_range(gCfg.fw.context, name, offset, to, len);
    return -ENOTSUP;
}

static int splitReadJoined(void *ctx, uint64_t offset, void *to, size_t len)
{
    auto *s = static_cast<SplitMdt *>(ctx);
    return qcom_mdt_split_read(&s->split, splitReadPiece, s, offset, to, len);
}

static int openSplitMdt(SplitMdt &out, const char *stem)
{
    memset(&out, 0, sizeof(out));
    out.stem = stem;
    if (!gCfg.fw.read_file) return -ENOTSUP;
    char name[64];
    snprintf(name, sizeof(name), "%s.mdt", stem);
    int rc = gCfg.fw.read_file(gCfg.fw.context, name, out.mdt, sizeof(out.mdt), &out.mdt_len);
    if (rc || !out.mdt_len) return rc ? rc : -ENOENT;
    rc = qcom_mdt_split(&out.split, out.mdt, out.mdt_len);
    if (rc) return rc;
    rc = qcom_mdt_parse(&out.img, out.split.size, splitReadJoined, &out);
    if (rc) return rc;
    return 0;
}

static int authMdtHeader(const SplitMdt &s, uint32_t pas, uint64_t base, unsigned which, int32_t *init_x0)
{
    const uint64_t bytes = qcom_mdt_metadata_size(&s.img);
    if (!bytes || !fuxi_modem_low_meta_fits(which, bytes) || bytes > s.mdt_len)
        return -EINVAL;
    if (!gLowMetaW.va && !mapWindow(gLowMetaW, FUXI_MODEM_LOW_META_BASE, FUXI_MODEM_LOW_META_SPAN, kIOMapWriteCombineCache))
        return -ENOMEM;
    volatile uint8_t *va = gLowMetaW.va + fuxi_modem_low_meta_offset(which);
    const uint64_t occupied = fuxi_modem_low_meta_occupied(bytes);
    zeroDevice(va, size_t(occupied));
    copyToDevice(va, s.mdt, size_t(bytes));
    cleanToPoc(const_cast<const uint8_t *>(va), size_t(occupied));
    const uint64_t phys = FUXI_MODEM_LOW_META_BASE + fuxi_modem_low_meta_offset(which);
    unsigned steps[FuxiModemPasStepCount];
    const unsigned n = fuxi_modem_pas_header_steps(s.img.relocatable ? 1 : 0, steps, FuxiModemPasStepCount);
    for (unsigned i = 0; i < n; ++i) {
        ScmResult r = { -1, 0 };
        if (steps[i] == FuxiModemPasInitImage) {
            r = smcCall(QCOM_SCM_SVC_PIL, fuxi_modem_pas_command(steps[i]), fuxi_modem_pas_arginfo(steps[i]),
                        pas, phys, 0, 0);
            if (init_x0) *init_x0 = int32_t(r.x0);
        } else if (steps[i] == FuxiModemPasMemSetup) {
            r = smcCall(QCOM_SCM_SVC_PIL, fuxi_modem_pas_command(steps[i]), fuxi_modem_pas_arginfo(steps[i]),
                        pas, base, qcom_mdt_span(&s.img), 0);
        }
        if (!fuxi_modem_scm_ok(r.x0, r.x1)) {
            IOLog("[sdx70] pas %u step %u failed x0=%lld x1=%llu\n", pas, steps[i], (long long)r.x0, (unsigned long long)r.x1);
            return -EACCES;
        }
    }
    return 0;
}

static int loadMdtSegments(const SplitMdt &s, uint64_t base, uint64_t region_size)
{
    if (!gMdtBounce) gMdtBounce = static_cast<uint8_t *>(IOMallocData(kMdtChunkBytes));
    if (!gMdtBounce) return -ENOMEM;
    MmioWindow regW = {};
    if (!mapWindow(regW, base, region_size, kIOMapWriteCombineCache)) return -ENOMEM;
    int rc = 0;
    for (unsigned i = 0; !rc && i < s.img.count; ++i) {
        const QcomMdtSegment &seg = s.img.segment[i];
        if (!seg.load) continue;
        uint64_t off = 0;
        if (qcom_mdt_place(&s.img, i, base, region_size, &off)) { rc = -ERANGE; break; }
        volatile uint8_t *dst = regW.va + off;
        char bname[64];
        snprintf(bname, sizeof(bname), "%s.b%02u", s.stem, i);
        for (uint64_t done = 0; !rc && done < seg.file_size;) {
            const size_t chunk = (seg.file_size - done < kMdtChunkBytes) ? size_t(seg.file_size - done) : kMdtChunkBytes;
            if (gCfg.fw.read_range)
                rc = gCfg.fw.read_range(gCfg.fw.context, bname, done, gMdtBounce, chunk);
            else
                rc = -ENOTSUP;
            if (!rc) copyToDevice(dst + done, gMdtBounce, chunk);
            done += chunk;
        }
        if (!rc && seg.memory_size > seg.file_size)
            zeroDevice(dst + seg.file_size, size_t(seg.memory_size - seg.file_size));
    }
    __asm__ volatile("dsb sy" ::: "memory");
    if (regW.map) regW.map->release();
    return rc;
}

static int resetMdtPas(uint32_t pas, int32_t *out_x0)
{
    const ScmResult r = smcCall(QCOM_SCM_SVC_PIL, fuxi_modem_pas_command(fuxi_modem_pas_reset_step),
                                fuxi_modem_pas_arginfo(fuxi_modem_pas_reset_step), pas, 0, 0, 0);
    if (out_x0) *out_x0 = int32_t(r.x0);
    if (!fuxi_modem_scm_ok(r.x0, r.x1)) {
        IOLog("[sdx70] pas %u auth_and_reset failed x0=%lld x1=%llu\n", pas, (long long)r.x0, (unsigned long long)r.x1);
        return -EACCES;
    }
    return 0;
}

static int openAndSendQmpLoadState()
{
    qcom_qmp_init(&gQmp, reinterpret_cast<volatile uint32_t *>(gQmpW.va), kAossQmpSize, kickAop, nullptr);
    for (unsigned phase = 0; phase < 8u; ++phase) {
        if (qcom_qmp_step(&gQmp) == QcomQmpOpen || gQmp.state < 0) break;
        const uint64_t deadline = mft_ms64() + 1000ull;
        while (gQmp.state != QcomQmpOpen && gQmp.state >= 0 && mft_ms64() < deadline) {
            (void)qcom_qmp_step(&gQmp);
            IOSleep(10);
        }
    }
    native_sdx70_boot_stats[9] = gQmp.state;
    if (gQmp.state != QcomQmpOpen) {
        qcom_qmp_abandon(&gQmp);
        return -ETIMEDOUT;
    }
    if (qcom_qmp_send(&gQmp, kModemLoadMsg) != QcomQmpSending) {
        qcom_qmp_abandon(&gQmp);
        return -EIO;
    }
    const uint64_t deadline = mft_ms64() + 1000ull;
    while (gQmp.state == QcomQmpSending && mft_ms64() < deadline) {
        (void)qcom_qmp_step(&gQmp);
        IOSleep(10);
    }
    native_sdx70_boot_stats[9] = gQmp.state;
    if (gQmp.state != QcomQmpOpen) {
        qcom_qmp_abandon(&gQmp);
        return -ETIMEDOUT;
    }
    return 0;
}

static int waitSmp2pReady(const QcomSmem *smem, const QcomSmemPartition *mpssPart)
{
    const uint64_t deadline = mft_ms64() + 15000ull;
    while (mft_ms64() < deadline) {
        if (!gSmp2p.in) {
            uint32_t in_off = 0, in_sz = 0;
            if (qcom_smem_find(smem, mpssPart, kSmp2pInItem, &in_off, &in_sz) == QcomSmemOk && in_sz)
                gSmp2p.in = reinterpret_cast<volatile uint32_t *>(gSmemW.va + in_off);
        }
        if (gSmp2p.in) {
            uint32_t val = 0, changed = 0;
            if (qcom_smp2p_service(&gSmp2p, "slave-kernel", &val, &changed)) kickSmp2p();
            native_sdx70_boot_stats[10] = int32_t(val);
            if (val & kSmp2pFatal) return -EIO;
            if (val & kSmp2pReady) return 0;
        }
        IOSleep(10);
    }
    return -ETIMEDOUT;
}

static int coldBootMpssAndIpa(const QcomSmem *smem, const QcomSmemPartition *mpssPart)
{
    /* 1. Assign mpss_dsm_region@0xd4d00000 (HLOS -> MSS_MSA RW) and RMTFS@0x9c900000 (HLOS + MSS_MSA RW; no NAV on SM8550). */
    const uint32_t src_hlos = FUXI_MODEM_VMID_HLOS;
    const uint32_t dsm_dst = FUXI_MODEM_VMID_MSS_MSA;
    const uint32_t rw = FUXI_MODEM_PERM_RW;
    int32_t x0 = 0;
    int rc = assignRegion(FUXI_MODEM_DSM_BASE, FUXI_MODEM_DSM_SIZE, &src_hlos, 1u, &dsm_dst, &rw, 1u, &x0);
    native_sdx70_boot_stats[2] = x0;
    if (rc) IOLog("[sdx70] DSM assign refused rc=%d x0=%d\n", rc, x0);

    if (gCfg.rmtfs.shared_phys && gCfg.rmtfs.shared_size) {
        const uint32_t rmt_dst[2] = { FUXI_MODEM_VMID_HLOS, FUXI_MODEM_VMID_MSS_MSA };
        const uint32_t rmt_perm[2] = { FUXI_MODEM_PERM_RW, FUXI_MODEM_PERM_RW };
        rc = assignRegion(gCfg.rmtfs.shared_phys, gCfg.rmtfs.shared_size, &src_hlos, 1u, rmt_dst, rmt_perm, 2u, &x0);
        native_sdx70_boot_stats[3] = x0;
        if (rc) IOLog("[sdx70] RMTFS assign refused rc=%d x0=%d\n", rc, x0);
    }
    native_sdx70_boot_stats[0] = kBsAssigned;

    /* 2. Vote RPMh proxy rails (cx.lvl, mss.lvl) and IPA BCMs (CN0, MC0, IP0). */
    rc = voteModemRailsAndIpa();
    if (rc) return rc;
    native_sdx70_boot_stats[0] = kBsRails;

    /* 3. Allocate & publish SMP2P outbound item 0x1ac ("master-kernel") and enable IPCC signals. */
    rc = allocSmemItem(smem, mpssPart, kSmp2pOutItem, QCOM_SMP2P_ITEM_BYTES);
    if (rc) return rc;
    uint32_t out_off = 0, out_sz = 0;
    if (qcom_smem_find(smem, mpssPart, kSmp2pOutItem, &out_off, &out_sz) != QcomSmemOk || !out_sz)
        return -ENOENT;
    qcom_smp2p_init_out(&gSmp2p, reinterpret_cast<volatile uint32_t *>(gSmemW.va + out_off), 0u, kSmemHostMpss);
    if (qcom_smp2p_add_entry(&gSmp2p, "master-kernel") < 0) return -EINVAL;
    wr(gIpccW, QCOM_IPCC_RECV_ENABLE, qcom_ipcc_id(kIpccClientMpss, kIpccSigSmp2p));
    wr(gIpccW, QCOM_IPCC_RECV_ENABLE, qcom_ipcc_id(kIpccClientMpss, kIpccSigGlink));
    wr(gIpccW, QCOM_IPCC_RECV_ENABLE, qcom_ipcc_id(QCOM_IPCC_CLIENT_AOP, QCOM_IPCC_SIGNAL_GLINK_QMP));
    kickSmp2p();
    native_sdx70_boot_stats[0] = kBsSmp2pIpcc;

    /* 4. Load modem_dtb (PAS 0x26) header + segments before QMP load_state (Linux order). */
    const uint32_t pasDtb = fuxi_modem_pas_id(FuxiModemPasImageDtb);
    const uint32_t pasModem = fuxi_modem_pas_id(FuxiModemPasImageModem);
    const uint32_t pasIpa = fuxi_modem_pas_id(FuxiModemPasImageIpa);
    (void)smcCall(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_SHUTDOWN, qcom_scm_args(1, 0, 0, 0), pasModem, 0, 0, 0);
    (void)smcCall(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_SHUTDOWN, qcom_scm_args(1, 0, 0, 0), pasDtb, 0, 0, 0);

    rc = openSplitMdt(gDtbImg, "modem_dtb");
    if (!rc) rc = openSplitMdt(gModemImg, "modem");
    if (rc) return rc;
    int32_t tmp_x0 = 0;
    rc = authMdtHeader(gDtbImg, pasDtb, kMpssDtbBase, FuxiModemLowMetaDtb, &tmp_x0);
    native_sdx70_boot_stats[4] = tmp_x0;
    if (!rc) rc = loadMdtSegments(gDtbImg, kMpssDtbBase, kMpssDtbSize);
    if (rc) return rc;
    native_sdx70_boot_stats[0] = kBsDtbLoaded;

    /* 5. Open AOSS QMP and send load_state: modem BEFORE AUTH_AND_RESET. */
    rc = openAndSendQmpLoadState();
    if (rc) return rc;
    native_sdx70_boot_stats[0] = kBsQmp;

    /* 6. AUTH_AND_RESET DTB (0x26), then load + AUTH_AND_RESET modem (4). */
    rc = resetMdtPas(pasDtb, &tmp_x0);
    native_sdx70_boot_stats[5] = tmp_x0;
    if (rc) return rc;
    native_sdx70_boot_stats[0] = kBsDtbReset;

    rc = authMdtHeader(gModemImg, pasModem, kMpssImageBase, FuxiModemLowMetaImage, &tmp_x0);
    native_sdx70_boot_stats[6] = tmp_x0;
    if (!rc) rc = loadMdtSegments(gModemImg, kMpssImageBase, kMpssImageSize);
    if (!rc) rc = resetMdtPas(pasModem, &tmp_x0);
    native_sdx70_boot_stats[7] = tmp_x0;
    if (rc) return rc;
    native_sdx70_boot_stats[0] = kBsModemReset;

    /* 7. Wait for MPSS SMP2P slave-kernel ready bit. */
    rc = waitSmp2pReady(smem, mpssPart);
    if (rc) return rc;
    native_sdx70_boot_stats[0] = kBsReady;
    IOLog("[sdx70] MPSS ready (smp2p=%#x)\n", (unsigned)native_sdx70_boot_stats[10]);

    /* 8. Load & AUTH_AND_RESET IPA firmware (PAS 0x0f -> 0x9b080000, 0x10000 B). */
    (void)smcCall(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_SHUTDOWN, qcom_scm_args(1, 0, 0, 0), pasIpa, 0, 0, 0);
    if (!openSplitMdt(gIpaImg, "ipa_fws") &&
        !authMdtHeader(gIpaImg, pasIpa, kIpaFwBase, FuxiModemLowMetaIpa, &tmp_x0) &&
        !loadMdtSegments(gIpaImg, kIpaFwBase, kIpaFwSize) &&
        !resetMdtPas(pasIpa, &tmp_x0)) {
        native_sdx70_boot_stats[8] = tmp_x0;
        native_sdx70_boot_stats[0] = kBsIpaFw;
    } else {
        native_sdx70_boot_stats[8] = tmp_x0 ? tmp_x0 : -1;
        IOLog("[sdx70] IPA firmware load skipped/failed (x0=%d)\n", tmp_x0);
    }
    return 0;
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

static void sendInitialQrtrHello()
{
    uint8_t body[QRTR_CTRL_LEN] = {};
    body[0] = QCOM_QRTR_HELLO_CMD;
    body[4] = uint8_t(kLocalNode);
    body[8] = uint8_t(QCOM_QRTR_PORT_CTRL);
    body[9] = uint8_t(QCOM_QRTR_PORT_CTRL >> 8);
    body[10] = uint8_t(QCOM_QRTR_PORT_CTRL >> 16);
    body[11] = uint8_t(QCOM_QRTR_PORT_CTRL >> 24);
    (void)qrtr_send(&gQrtr, QCOM_QRTR_NODE_BROADCAST, QCOM_QRTR_PORT_CTRL,
                    QRTR_TYPE_HELLO, body, sizeof(body));
}

static void onGlinkState(void *, QcomGlinkChannel *, int up)
{
    if (!up) return;
    __atomic_store_n(&gGlinkUp, 1u, __ATOMIC_RELEASE);
    native_sdx70_boot_stats[0] = kBsGlinkUp;
    native_sdx70_boot_stats[11] = 1;
    qrtr_init(&gQrtr, kLocalNode, qrtrLinkSend, onQrtrServer, nullptr);
    qrtr_set_data_handler(&gQrtr, onQrtrData);
    qrtr_set_lookup_handler(&gQrtr, onQrtrLookup);
    sendInitialQrtrHello();
    ensureBasebandConfigured();
    native_sdx70_boot_stats[15] = gBasebandConfigured ? 1 : 0;
    IOLog("[sdx70] GLINK IPCRTR up (bb=%d hello=%d)\n", gBasebandConfigured ? 1 : 0, gQrtr.hello_sent);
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
    thread_set_thread_name(current_thread(), "sdx70-mpss");

    /* 1. Map SMEM + TCSR mutex + IPCC + AOP QMP + RSC and initialize host services */
    if (!mapWindow(gSmemW, kSmemBase, kSmemSize, kIOMapWriteCombineCache) ||
        !mapWindow(gMutexW, kTcsrMutexBase, 0x1000u) ||
        !mapWindow(gIpccW, kIpccAppsBase, 0x10000u) ||
        !mapWindow(gQmpW, kAossQmpBase, kAossQmpSize) ||
        !mapWindow(gRscW, QCOM_SDX70_RSC_DRV2_BASE, 0x10000u)) {
        native_sdx70_boot_stats[1] = -ENOMEM;
        native_sdx70_boot_stats[0] = -1;
        return;
    }
    native_sdx70_boot_stats[0] = kBsMapped;

    qcom_rmtfs_init(&gRmtfs, &gCfg.rmtfs);
    qcom_tftp_init(&gTftp, &gCfg.tftp, tftpSendBridge, nullptr);
    ci_setup(&gIpaHs);
    native_xigua_ims2[0] = gCfg.enable_ims_sim2 ? 1 : 0;
    native_xigua_wan[0] = gCfg.enable_wan ? 1 : 0;

    const QcomSmem smem = { gSmemW.va, uint32_t(kSmemSize) };
    QcomSmemPartition mpssPart = {}, globalPart = {};
    if (qcom_smem_partition(&smem, QCOM_SMEM_HOST_APPS, kSmemHostMpss, &mpssPart) != QcomSmemOk) {
        native_sdx70_boot_stats[1] = -ENOENT;
        native_sdx70_boot_stats[0] = -2;
        return;
    }

    /* 2. Cold-boot SM8550 MPSS (DSM/RMTFS assign, RPMh/BCM votes, SMP2P/IPCC, DTB, QMP, MPSS, IPA fw) */
    const int boot_rc = coldBootMpssAndIpa(&smem, &mpssPart);
    if (boot_rc) {
        native_sdx70_boot_stats[1] = boot_rc;
        if (native_sdx70_boot_stats[0] > 0) native_sdx70_boot_stats[0] = -native_sdx70_boot_stats[0];
        IOLog("[sdx70] MPSS cold boot stopped at stage=%d rc=%d\n",
              (int)native_sdx70_boot_stats[0], boot_rc);
        return;
    }

    /* 3. Verify GSI_STATUS before touching IPA v5.5 MMIO, then bring up APPS SMMU 4K (SID 0x4a0) + IPA v5.5 */
    uint32_t gsi_status = 0;
    if (native_sdx70_boot_stats[0] >= kBsIpaFw &&
        mapWindow(ipaGsi, QCOM_IPA_V55_GSI_BASE, QCOM_IPA_V55_GSI_SIZE)) {
        gsi_status = rd(ipaGsi, QcomGsiStatus);
        native_sdx70_boot_stats[14] = int32_t(gsi_status);
    }
    uint32_t ipa_smem_off = 0, ipa_smem_size = 0;
    if ((gsi_status & 1u) &&
        qcom_smem_partition(&smem, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &globalPart) == QcomSmemOk &&
        qcom_smem_find(&smem, &globalPart, QCOM_IPA_V55_SMEM_ITEM, &ipa_smem_off, &ipa_smem_size) == QcomSmemOk &&
        ipa_smem_size == QCOM_IPA_V55_SMEM_SIZE) {
        native_ipa_domain[3] = int32_t(ipa_smem_off);
        native_ipa_domain[4] = int32_t(ipa_smem_size);
        if (!ipaActivateSmmuV55(ipa_smem_off, ipa_smem_size))
            (void)ipaBringUpV55();
    }
    native_sdx70_boot_stats[13] = native_ipa_init[0];

    /* 4. Ensure GLINK items 478/479 exist, wait for modem RX FIFO 480, and open IPCRTR (17408 B x 10 intents) */
    gIpcrtrIntents = static_cast<uint8_t *>(
        IOMallocData(QCOM_SDX70_IPCRTR_INTENT_SIZE * QCOM_SDX70_IPCRTR_INTENT_COUNT));
    gTxQueue = static_cast<TxEntry *>(IOMallocData(sizeof(TxEntry) * QCOM_SDX70_TX_QUEUE_SLOTS));
    if (!gIpcrtrIntents || !gTxQueue) return;

    (void)allocSmemItem(&smem, &mpssPart, kGlinkDescItem, 32u);
    (void)allocSmemItem(&smem, &mpssPart, kGlinkTxItem, kGlinkFifoBytes);
    uint32_t desc_off = 0, desc_sz = 0, tx_off = 0, tx_sz = 0, rx_off = 0, rx_sz = 0;
    const uint64_t rx_deadline = mft_ms64() + 5000ull;
    while (mft_ms64() < rx_deadline) {
        if (qcom_smem_find(&smem, &mpssPart, kGlinkRxItem, &rx_off, &rx_sz) == QcomSmemOk && rx_sz)
            break;
        IOSleep(10);
    }
    if (qcom_smem_find(&smem, &mpssPart, kGlinkDescItem, &desc_off, &desc_sz) == QcomSmemOk &&
        qcom_smem_find(&smem, &mpssPart, kGlinkTxItem, &tx_off, &tx_sz) == QcomSmemOk && tx_sz) {
        const bool has_rx = (qcom_smem_find(&smem, &mpssPart, kGlinkRxItem, &rx_off, &rx_sz) == QcomSmemOk && rx_sz);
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

    /* 5. Main unified worker loop (GLINK + QRTR + IPA WAN + IMS DCM + SIM + CommCenter) */
    for (;;) {
        (void)qcom_glink_poll(&gGlink);
        if (__atomic_load_n(&gGlinkUp, __ATOMIC_ACQUIRE)) {
            if (!gQrtr.hello_sent) sendInitialQrtrHello();
            if (gQrtr.hello_reply_owed) (void)qrtr_flush_hello_reply(&gQrtr);
            if (gQrtr.hello_sent && gQrtr.hello_received && gQrtr.hellos != gAnnouncedHellos) {
                const uint32_t dst = gQrtr.remote_node_known ? gQrtr.remote_node : QCOM_QRTR_NODE_BROADCAST;
                onQrtrLookup(nullptr, 0u, 0u, dst);
                gAnnouncedHellos = gQrtr.hellos;
            }
            if (gQrtr.hello_sent && gQrtr.hello_received &&
                (!gLookupSent || (gQrtr.servers == 0 && gLookupSent < 3u && mft_ms64() - gLookupAtMs > 2000ull))) {
                (void)qrtr_send_lookup(&gQrtr, 0u, 0u, 0u);
                gLookupSent++;
                gLookupAtMs = mft_ms64();
            }
            native_sdx70_boot_stats[12] = int32_t(gQrtr.servers);
            native_sdx70_boot_stats[13] = native_ipa_init[0];
            native_sdx70_boot_stats[15] = gBasebandConfigured ? 1 : 0;
        }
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
