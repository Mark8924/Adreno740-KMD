/*
 * disp.c - WDDM 2.4 Display & 120 Hz Dual-DSI Scanout Engine for Xiaomi Pad 6S Pro (Adreno 740)
 *
 * Owns VidPN Source 0 / Target 0 (3048x2032 @ 120 Hz Dual-DSI IPS panel via
 * MDP_VIG0+VIG1 zero-copy direct scanout + dual KTZ8866A/B I2C backlight).
 * Supports both Direct Flip (DxgkDdiSetVidPnSourceAddress -> DispScanoutWork) and
 * Blt/Dirty-Rect Present (DxgkDdiPresent -> EngThread Blt/Fill -> DispPresentRects),
 * plus a 120 Hz periodic VSync timer notifying DXGK_INTERRUPT_CRTC_VSYNC.
 */
#include "adreno740.h"
#include "dp.h"

#include "../mdp_scanout.h"
#define SHENG_FB_PA_DEFAULT   0xB8000000ULL
#define SHENG_FB_WIDTH        3048u
#define SHENG_FB_HEIGHT       2032u
#define SHENG_FB_PITCH        (SHENG_FB_WIDTH * 4u)

#define SHENG_PA_DISP_CC      0x0AF00000ULL
#define SHENG_SZ_DISP_CC      0x10000u
#define SHENG_CC_CORE_BCR     0x8000u
#define SHENG_CC_MDP_CBCR     0x800Cu
#define SHENG_CC_ESC0_CBCR    0x8038u
#define SHENG_CC_AHB_CBCR     0x80A4u
#define SHENG_CC_CORE_GDSCR   0x9000u
#define SHENG_CC_CFG_GDSCR    0x9004u

#define SHENG_DBV_MIN         0x0008u
#define SHENG_DBV_MAX         0x07FFu

static DXGKRNL_INTERFACE        g_DispDxgk;
static DXGK_DISPLAY_INFORMATION g_PostInfo;
static PVOID                    g_FbVa = NULL;
static PUCHAR                   g_ShadowVa = NULL;
static BOOLEAN                  g_ShadowDirty = TRUE;
static SIZE_T                   g_FbBytes = 0;
static KMUTEX                   g_ScanLock;
static BOOLEAN                  g_ScanLockInit = FALSE;
static KMUTEX                   g_BacklightLock;
static BOOLEAN                  g_BacklightLockInit = FALSE;
static KSPIN_LOCK               g_VsyncLock;
static KSPIN_LOCK               g_DirectFlipLock;
static BOOLEAN                  g_DispStarted = FALSE;
static BOOLEAN                  g_TimerResSet = FALSE;
static volatile LONG            g_VsyncEnabled = 0;
static volatile LONG            g_TargetHz = 120;
static volatile LONG            g_BrightnessPct = 73; /* Matches mainline ktz8866.c DEFAULT_BRIGHTNESS=1500/2047 */
static BOOLEAN                  g_LutActive = FALSE;
static BOOLEAN                  g_LastScanRgba = FALSE;
static ULONG                    g_LutR[256];
static ULONG                    g_LutG[256];
static ULONG                    g_LutB[256];
static ULONG                    g_LutRowBuf[4096];
static UINT                     g_HwPanelHz = 0;
static ULONG                    g_ScanCount = 0;
static ULONG                    g_ScanWinCount = 0;
static ULONGLONG                g_ScanUsSum = 0;
static ULONG                    g_ScanUsMax = 0;
static ULONGLONG                g_ScanRowsSum = 0;
static volatile LONG            g_FlipCount = 0;
static volatile LONG            g_LastCommittedFlipSeq = 0;
static A740_ALLOCATION * volatile g_FlipAlloc = NULL;
static PHYSICAL_ADDRESS         g_FlipAddr = {0};
static PHYSICAL_ADDRESS         g_CommittedFlipAddr = {0};
static volatile LONG            g_DirectFlipBusy = 0;
static PEX_TIMER                g_VsyncTimer = NULL;
static volatile LONGLONG        g_LastVsyncQpc = 0;
static KEVENT                   g_BrightKick;
static KEVENT                   g_BrightStop;
static PKTHREAD                 g_BrightThread = NULL;
static volatile LONG            g_TargetDbv = -1;
static volatile LONG            g_AppliedDbv = -1;
static KEVENT                   g_ScanKickEvent;
static KEVENT                   g_ScanStopEvent;
static PKTHREAD                 g_ScanThread = NULL;
static volatile LONG            g_ScanPending = 0;
static KDPC                     g_ScanDpc;
static volatile UCHAR          *g_MdpVa = NULL;
static volatile UCHAR          *g_DispCcVa = NULL;
static volatile UCHAR          *g_AppsSmmuVa = NULL;
static ULONG                    g_MdssSmmuCbOff = 0u;
static ULONG                    g_MdssSmmuSlotCnt = 0u;
static ULONG                    g_MdssSmmuSlots[8];
static ULONG                    g_MdssSmmuOrigS2cr[8];
static BOOLEAN                  g_MdssSmmuAllocatedSmr[8];
static BOOLEAN                  g_MdssSmmuAttempted = FALSE;
static BOOLEAN                  g_MdssSmmuActive = FALSE;
static ULONG                    g_DirectFlipCount = 0;
static ULONGLONG                g_LastDirectPa = 0;
static BOOLEAN                  g_ZeroCopyHwVerified = FALSE;

#define PA_APPS_SMMU            0x15000000ULL
#define SZ_APPS_SMMU            0x00100000u
static ULONG                    g_LeftSsppOff = DPU_SSPP_VIG0_OFFSET;
static ULONG                    g_RightSsppOff = DPU_SSPP_VIG1_OFFSET;
static ULONG                    g_ActiveCtlOff = DPU_CTL0_OFFSET;
static ULONG                    g_ActiveFlushMask = DPU_FLUSH_DUAL_VIG;
static BOOLEAN                  g_RightUsesSrcXy = FALSE;
static BOOLEAN                  g_IntfTimingValid = FALSE;
static ULONG                    g_IntfVtotal = 2198u;
static volatile LONG            g_DisplayBlank = 0;
static volatile LONG            g_MpoActive = 0;

/* Mainline Linux dpu_hw_intf.c verified SM8550 DPU 9.0 INTF register offsets */
#define DPU_INTF_TIMING_EN          0x000u
#define DPU_INTF_HSYNC_CTL          0x008u
#define DPU_INTF_VSYNC_PERIOD_F0    0x00Cu
#define DPU_INTF_FRAME_LINE_CNT_EN  0x0A8u
#define DPU_INTF_FRAME_COUNT_REG    0x0ACu
#define DPU_INTF_LINE_COUNT_REG     0x0B0u

static VOID DispHwSetRefreshHz(UINT Hz);
static volatile LONG            g_MpoPlaneCount = 0;
static volatile ULONGLONG       g_MpoPresentIds[4] = { 0, 0, 0, 0 };
static volatile ULONG           g_MpoLayerIds[4] = { 0, 1, 2, 3 };

/* Mainline Linux ktz8866.c BACKLIGHT_SCALE_LINEAR mapping (100..2047):
 * Xiaomi Pad 6S Pro ABL already configures dual KTZ8866A/B in hardware exponential mode
 * (BL_CFG1 bit 3 BLED_MAP=0), so 11-bit DBV is perceptually linear — passing linear
 * 100..2047 prevents double-exponential collapse across the left half of the slider
 * (0% = 100 dim-readable, 50% = 1074, boot default 73% = 1521 ~ DEFAULT_BRIGHTNESS 1500, 100% = 2047). */
static const USHORT g_PctToDbv[101] = {
     100u,  119u,  139u,  158u,  178u,  197u,  217u,  236u,  256u,  275u,
     295u,  314u,  334u,  353u,  373u,  392u,  412u,  431u,  450u,  470u,
     489u,  509u,  528u,  548u,  567u,  587u,  606u,  626u,  645u,  665u,
     684u,  704u,  723u,  743u,  762u,  781u,  801u,  820u,  840u,  859u,
     879u,  898u,  918u,  937u,  957u,  976u,  996u, 1015u, 1035u, 1054u,
    1074u, 1093u, 1112u, 1132u, 1151u, 1171u, 1190u, 1210u, 1229u, 1249u,
    1268u, 1288u, 1307u, 1327u, 1346u, 1366u, 1385u, 1405u, 1424u, 1443u,
    1463u, 1482u, 1502u, 1521u, 1541u, 1560u, 1580u, 1599u, 1619u, 1638u,
    1658u, 1677u, 1697u, 1716u, 1736u, 1755u, 1774u, 1794u, 1813u, 1833u,
    1852u, 1872u, 1891u, 1911u, 1930u, 1950u, 1969u, 1989u, 2008u, 2028u,
    2047u
};

static __inline ULONG MmioR32(volatile UCHAR *Base, ULONG Off)
{
    ULONG v;
    __dmb(_ARM64_BARRIER_SY);
    v = *(volatile ULONG *)(Base + Off);
    __dmb(_ARM64_BARRIER_SY);
    return v;
}

static __inline VOID MmioW32(volatile UCHAR *Base, ULONG Off, ULONG Val)
{
    __dmb(_ARM64_BARRIER_SY);
    *(volatile ULONG *)(Base + Off) = Val;
    __dmb(_ARM64_BARRIER_SY);
}

static BOOLEAN IsG116GateOpen(volatile UCHAR *Cc, BOOLEAN RequireEsc0)
{
    ULONG coreBcr  = MmioR32(Cc, SHENG_CC_CORE_BCR);
    ULONG mdpCbcr  = MmioR32(Cc, SHENG_CC_MDP_CBCR);
    ULONG ahbCbcr  = MmioR32(Cc, SHENG_CC_AHB_CBCR);
    ULONG gdscr    = MmioR32(Cc, SHENG_CC_CORE_GDSCR);
    ULONG cfgGdscr = MmioR32(Cc, SHENG_CC_CFG_GDSCR);

    if ((coreBcr & 1u) != 0u ||
        (mdpCbcr & 0x80000001u) != 1u ||
        (ahbCbcr & 0x80000001u) != 1u ||
        (gdscr & 0x80000007u) != 0x80000000u ||
        (cfgGdscr & 0x00018000u) != 0x00010000u) {
        LogPrint("disp: G116Gate CLOSED (bcr=%08x mdp=%08x ahb=%08x gdsc=%08x cfg=%08x)\n",
                 coreBcr, mdpCbcr, ahbCbcr, gdscr, cfgGdscr);
        return FALSE;
    }
    if (RequireEsc0) {
        ULONG escCbcr = MmioR32(Cc, SHENG_CC_ESC0_CBCR);
        if ((escCbcr & 0x80000001u) != 1u) {
            LogPrint("disp: ESC0 gate CLOSED (esc0=%08x)\n", escCbcr);
            return FALSE;
        }
    }
    return TRUE;
}

static BOOLEAN IsG116GateOpenQuiet(volatile UCHAR *Cc)
{
    ULONG coreBcr  = MmioR32(Cc, SHENG_CC_CORE_BCR);
    ULONG mdpCbcr  = MmioR32(Cc, SHENG_CC_MDP_CBCR);
    ULONG ahbCbcr  = MmioR32(Cc, SHENG_CC_AHB_CBCR);
    ULONG gdscr    = MmioR32(Cc, SHENG_CC_CORE_GDSCR);
    ULONG cfgGdscr = MmioR32(Cc, SHENG_CC_CFG_GDSCR);

    return ((coreBcr & 1u) == 0u &&
            (mdpCbcr & 0x80000001u) == 1u &&
            (ahbCbcr & 0x80000001u) == 1u &&
            (gdscr & 0x80000007u) == 0x80000000u &&
            (cfgGdscr & 0x00018000u) == 0x00010000u) ? TRUE : FALSE;
}

static VOID DispRevertToSplashFbEx(BOOLEAN WaitLatch, BOOLEAN CheckFlipSeq, LONG ExpectedFlipSeq)
{
    BOOLEAN reverted = FALSE;
    if (g_MdpVa != NULL && g_LastDirectPa != 0ULL && g_DispCcVa != NULL && IsG116GateOpen(g_DispCcVa, FALSE)) {
        ULONG fbPa = (ULONG)g_PostInfo.PhysicAddress.QuadPart;
        ULONG rightPa = g_RightUsesSrcXy ? fbPa : (fbPa + mdp_compute_dual_dsi_right_offset(g_PostInfo.Width, 4u));
        while (InterlockedCompareExchange(&g_DirectFlipBusy, 1, 0) != 0) {
            KeStallExecutionProcessor(1u);
        }
        if (g_LastDirectPa != 0ULL &&
            (!CheckFlipSeq || (ExpectedFlipSeq - g_LastCommittedFlipSeq) > 0)) {
            MmioW32(g_MdpVa, g_LeftSsppOff + DPU_SSPP_SRC0_ADDR, fbPa);
            MmioW32(g_MdpVa, g_LeftSsppOff + DPU_SSPP_SRC_YSTRIDE0, g_PostInfo.Pitch);
            MmioW32(g_MdpVa, g_RightSsppOff + DPU_SSPP_SRC0_ADDR, rightPa);
            MmioW32(g_MdpVa, g_RightSsppOff + DPU_SSPP_SRC_YSTRIDE0, g_PostInfo.Pitch);
            MmioW32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH, g_ActiveFlushMask);
            g_LastDirectPa = 0ULL;
            if (CheckFlipSeq) {
                g_LastCommittedFlipSeq = ExpectedFlipSeq;
            } else {
                g_ShadowDirty = TRUE;
            }
            reverted = TRUE;
        }
        InterlockedExchange(&g_DirectFlipBusy, 0);
        /* Wait >1 VSync (8.33 ms @ 120 Hz) so DPU9 latches splash FB before caller frees/unmaps old BO */
        if (WaitLatch && reverted && KeGetCurrentIrql() == PASSIVE_LEVEL) {
            LARGE_INTEGER latchDelay;
            latchDelay.QuadPart = -100000LL; /* 10 ms */
            KeDelayExecutionThread(KernelMode, FALSE, &latchDelay);
        }
    }
}

static VOID DispRevertToSplashFb(VOID)
{
    DispRevertToSplashFbEx(TRUE, FALSE, 0);
}

static VOID DispRestoreMdssSmmu(VOID)
{
    DispRevertToSplashFb();
    if (g_AppsSmmuVa != NULL && g_MdssSmmuSlotCnt > 0u) {
        for (ULONG i = 0u; i < g_MdssSmmuSlotCnt; i++) {
            ULONG slot = g_MdssSmmuSlots[i];
            if (g_MdssSmmuAllocatedSmr[i]) {
                MmioW32(g_AppsSmmuVa, 0x0800u + 4u * slot, 0u);
            }
            MmioW32(g_AppsSmmuVa, 0x0C00u + 4u * slot, g_MdssSmmuOrigS2cr[i]);
        }
        if (g_MdssSmmuCbOff != 0u) {
            MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x000u, 0u);
        }
        MmioW32(g_AppsSmmuVa, 0x0070u, 0u); /* TLBGSYNC */
        for (ULONG n = 0u; n < 100000u; n++) {
            if ((MmioR32(g_AppsSmmuVa, 0x0074u) & 1u) == 0u) break;
        }
        g_MdssSmmuSlotCnt = 0u;
        g_MdssSmmuCbOff = 0u;
    }
    if (g_AppsSmmuVa != NULL) {
        MmUnmapIoSpace((PVOID)g_AppsSmmuVa, SZ_APPS_SMMU);
        g_AppsSmmuVa = NULL;
    }
    g_MdssSmmuActive = FALSE;
}

/* Mainline sm8550.dtsi: mdss@ae00000 { iommus = <&apps_smmu 0x1c00 0x2>; }
 * Atomically switch MDSS SIDs (0x1c00/0x1c02) from ABL's splash-only CB (0xB8000000 only)
 * to a dedicated M=0 coherent identity bypass CB (same proven G735 profile as PCIe0/ADSP/CAMSS)
 * so 0xB8000000 stays 1:1 glitch-free AND DPU9 can zero-copy direct-scanout any <4GB primary BO. */
static BOOLEAN DispSetupMdssSmmuBypass(VOID)
{
    PHYSICAL_ADDRESS smmuPa;
    ULONG idr0, idr1, numSmr, numCb, pgSize, numPage, cbBase;
    ULONG cbUsedMask[4] = { 0, 0, 0, 0 };
    ULONG freeSlot = 0xFFFFFFFFu;
    ULONG cbIdx = 0xFFFFFFFFu;

    g_MdssSmmuSlotCnt = 0u;
    g_MdssSmmuCbOff = 0u;

    smmuPa.QuadPart = (LONGLONG)PA_APPS_SMMU;
    g_AppsSmmuVa = (volatile UCHAR *)MmMapIoSpaceEx(smmuPa, SZ_APPS_SMMU, PAGE_READWRITE | PAGE_NOCACHE);
    if (g_AppsSmmuVa == NULL) {
        LogPrint("disp: MDSS SMMU map 0x15000000 failed\n");
        return FALSE;
    }

    idr0 = MmioR32(g_AppsSmmuVa, 0x020u);
    idr1 = MmioR32(g_AppsSmmuVa, 0x024u);
    if (idr0 == 0u || idr0 == 0xFFFFFFFFu || (idr0 & (1u << 30)) == 0u) {
        LogPrint("disp: MDSS SMMU bad idr0=0x%x idr1=0x%x\n", idr0, idr1);
        DispRestoreMdssSmmu();
        return FALSE;
    }

    numSmr  = idr0 & 0xFFu;
    numCb   = idr1 & 0xFFu;
    pgSize  = (idr1 & (1u << 31)) ? 0x10000u : 0x1000u;
    numPage = 1u << (((idr1 >> 28) & 7u) + 1u);
    cbBase  = numPage * pgSize;
    if (numSmr == 0u || numSmr > 128u || numCb < 4u || numCb > 128u || cbBase + pgSize > SZ_APPS_SMMU) {
        LogPrint("disp: MDSS SMMU geom unsupported smr=%u cb=%u pg=0x%x\n", numSmr, numCb, pgSize);
        DispRestoreMdssSmmu();
        return FALSE;
    }

    for (ULONG i = 0u; i < numSmr; i++) {
        ULONG smr  = MmioR32(g_AppsSmmuVa, 0x0800u + 4u * i);
        ULONG s2cr = MmioR32(g_AppsSmmuVa, 0x0C00u + 4u * i);
        if ((smr & 0x80000000u) != 0u) {
            ULONG id   = smr & 0x7FFFu;
            ULONG mask = (smr >> 16) & 0x7FFFu;
            if (((s2cr >> 16) & 3u) == 0u) {
                ULONG cb = s2cr & 0xFFu;
                if (cb < 128u) cbUsedMask[cb >> 5] |= (1u << (cb & 31u));
            }
            /* Match mainline sm8550.dtsi MDSS SID 0x1c00 mask 0x2 (0x1c00 / 0x1c02) */
            if (((0x1c00u ^ id) & ~(mask | 0x0002u)) == 0u || ((0x1c02u ^ id) & ~mask) == 0u) {
                LogPrint("disp: MDSS SMMU found ABL SMR[%u]=0x%08x S2CR=0x%08x (id=0x%x mask=0x%x)\n",
                         i, smr, s2cr, id, mask);
                if (g_MdssSmmuSlotCnt < 8u) {
                    g_MdssSmmuSlots[g_MdssSmmuSlotCnt] = i;
                    g_MdssSmmuOrigS2cr[g_MdssSmmuSlotCnt] = s2cr;
                    g_MdssSmmuAllocatedSmr[g_MdssSmmuSlotCnt] = FALSE;
                    g_MdssSmmuSlotCnt++;
                }
            }
        } else if (freeSlot == 0xFFFFFFFFu && smr == 0u) {
            freeSlot = i;
        }
    }

    /* Pick a clean inactive Context Bank (never touch hardware ACTLR == 3) */
    for (ULONG cb = 1u; cb < numCb; cb++) {
        if ((cbUsedMask[cb >> 5] & (1u << (cb & 31u))) != 0u) continue;
        if (cbBase + (cb + 1u) * pgSize > SZ_APPS_SMMU) break;
        ULONG off   = cbBase + cb * pgSize;
        ULONG sctlr = MmioR32(g_AppsSmmuVa, off + 0x00u);
        ULONG actlr = MmioR32(g_AppsSmmuVa, off + 0x04u);
        ULONG fsr   = MmioR32(g_AppsSmmuVa, off + 0x58u);
        ULONG cbar  = MmioR32(g_AppsSmmuVa, pgSize + 4u * cb);
        ULONG cba2r = MmioR32(g_AppsSmmuVa, pgSize + 0x800u + 4u * cb);
        if ((sctlr & 0x61u) == 0u && actlr == 3u && (fsr & ~0x400u) == 0u && cbar == 0u && cba2r == 0u) {
            cbIdx = cb;
            break;
        }
    }
    if (cbIdx == 0xFFFFFFFFu || (g_MdssSmmuSlotCnt == 0u && freeSlot == 0xFFFFFFFFu)) {
        LogPrint("disp: MDSS SMMU no free CB/slot (cb=%u slots=%u free=%u)\n", cbIdx, g_MdssSmmuSlotCnt, freeSlot);
        DispRestoreMdssSmmu();
        return FALSE;
    }

    /* Log ABL's original MDSS CB state before switching so we have full telemetry */
    if (g_MdssSmmuSlotCnt > 0u) {
        ULONG ablCb = g_MdssSmmuOrigS2cr[0] & 0xFFu;
        ULONG ablOff = cbBase + ablCb * pgSize;
        if (ablOff + 0x60u <= SZ_APPS_SMMU) {
            LogPrint("disp: MDSS ABL CB%u cbar=0x%x cba2r=0x%x sctlr=0x%x actlr=0x%x fsr=0x%x\n",
                     ablCb,
                     MmioR32(g_AppsSmmuVa, pgSize + 4u * ablCb),
                     MmioR32(g_AppsSmmuVa, pgSize + 0x800u + 4u * ablCb),
                     MmioR32(g_AppsSmmuVa, ablOff + 0x00u),
                     MmioR32(g_AppsSmmuVa, ablOff + 0x04u),
                     MmioR32(g_AppsSmmuVa, ablOff + 0x58u));
        }
    }

    /* Configure dedicated M=0 coherent identity bypass CB (unique VMID=cbIdx, matching ShengPlatformSecLib) */
    g_MdssSmmuCbOff = cbBase + cbIdx * pgSize;
    MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x00u, 0u);               /* SCTLR = 0 */
    MmioW32(g_AppsSmmuVa, pgSize + 0x800u + 4u * cbIdx, 1u);          /* CBA2R = AArch64 */
    MmioW32(g_AppsSmmuVa, pgSize + 4u * cbIdx, 0x0001F300u | (cbIdx & 0xFFu)); /* CBAR = S1+S2-bypass WB-RWA + unique VMID */
    MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x10u, 0x00000060u);      /* TCR2 = TBI1|TBI0 */
    MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x20u, 0u);
    MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x24u, 0u);
    MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x28u, 0u);
    MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x2Cu, 0u);
    MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x30u, 0x80A000A0u);      /* TCR = 4K walks disabled */
    MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x34u, 0u);
    MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x38u, 0u);
    MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x3Cu, 0u);
    MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x00u, 0x0A5F00E0u);      /* SCTLR = coherent M=0 identity */
    MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x58u, 0xFFFFFFFFu);      /* clear stale CB_FSR before switching S2CR */
    KeMemoryBarrier();

    if (g_MdssSmmuSlotCnt > 0u) {
        /* Atomically switch existing ABL MDSS S2CRs to our M=0 identity CB (SMR stays VALID!) */
        for (ULONG i = 0u; i < g_MdssSmmuSlotCnt; i++) {
            MmioW32(g_AppsSmmuVa, 0x0C00u + 4u * g_MdssSmmuSlots[i], cbIdx);
        }
    } else {
        g_MdssSmmuSlots[0] = freeSlot;
        g_MdssSmmuOrigS2cr[0] = MmioR32(g_AppsSmmuVa, 0x0C00u + 4u * freeSlot);
        g_MdssSmmuAllocatedSmr[0] = TRUE;
        g_MdssSmmuSlotCnt = 1u;
        MmioW32(g_AppsSmmuVa, 0x0C00u + 4u * freeSlot, cbIdx);
        KeMemoryBarrier();
        MmioW32(g_AppsSmmuVa, 0x0800u + 4u * freeSlot, 0x80021C00u); /* VALID | mask 0x2 | SID 0x1c00 */
    }
    KeMemoryBarrier();

    /* Global TLB invalidate + sync */
    MmioW32(g_AppsSmmuVa, 0x007Cu, 0u); /* TLBIALLNSNH */
    MmioW32(g_AppsSmmuVa, 0x0070u, 0u); /* TLBGSYNC */
    for (ULONG n = 0u; n < 100000u; n++) {
        if ((MmioR32(g_AppsSmmuVa, 0x0074u) & 1u) == 0u) break;
    }

    {
        ULONG gfsr  = MmioR32(g_AppsSmmuVa, 0x048u);
        ULONG cbFsr = MmioR32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x58u);
        LogPrint("disp: MDSS SMMU identity bypass ACTIVE cb=%u slots=%u gfsr=0x%x cbFsr=0x%x\n",
                 cbIdx, g_MdssSmmuSlotCnt, gfsr, cbFsr);
        if ((cbFsr & ~0x400u) != 0u) {
            DispRestoreMdssSmmu();
            return FALSE;
        }
    }
    g_MdssSmmuActive = TRUE;
    return TRUE;
}

static BOOLEAN ShengI2cWriteReg(volatile UCHAR *Se, UCHAR Addr, UCHAR Reg, UCHAR Val, ULONG *OutStat)
{
    ULONG proto = (MmioR32(Se, 0x0068u) >> 8) & 0xFFu;
    ULONG ifDis = MmioR32(Se, 0x0064u);
    ULONG st = 0;

    if (OutStat != NULL) *OutStat = 0;
    if (proto != 3u || (ifDis & 1u) != 0u) {
        if (OutStat != NULL) *OutStat = 0xDEAD0000u | (proto << 8) | (ifDis & 0xFFu);
        return FALSE;
    }
    if ((MmioR32(Se, 0x0048u) & 1u) == 0u) {
        MmioW32(Se, 0x0048u, (2u << 4) | 1u);
    }
    if (MmioR32(Se, 0x0278u) == 0u) {
        MmioW32(Se, 0x0278u, (5u << 20) | (11u << 10) | 22u);
    }
    /* Standard 2-byte I2C register write {Reg, Val} matching GeniI2c.c + mainline ktz8866.c */
    MmioW32(Se, 0x0258u, 0u);
    MmioW32(Se, 0x0260u, 0x0007F8FEu);
    MmioW32(Se, 0x0264u, 0x000FFEFEu);
    MmioW32(Se, 0x0254u, 0u);
    MmioW32(Se, 0x080Cu, 0u);
    MmioW32(Se, 0x0618u, 0xFFFFFFFFu);
    MmioW32(Se, 0x026Cu, 2u);
    MmioW32(Se, 0x0600u, (1u << 27) | ((ULONG)Addr << 9));
    MmioW32(Se, 0x0700u, (ULONG)Reg | ((ULONG)Val << 8));
    for (ULONG poll = 0; poll < 500u; poll++) {
        st = MmioR32(Se, 0x0610u);
        if ((st & 0x7E0Fu) != 0u) {
            MmioW32(Se, 0x0618u, st);
            break;
        }
        KeStallExecutionProcessor(10u);
    }
    if (OutStat != NULL) *OutStat = st;
    if ((st & 0x7E0Fu) == 0u) {
        MmioW32(Se, 0x0604u, (1u << 2)); /* CANCEL */
        KeStallExecutionProcessor(50u);
        MmioW32(Se, 0x0618u, 0xFFFFFFFFu);
        return FALSE;
    }
    return ((st & 1u) != 0u && (st & 0x7E0Eu) == 0u) ? TRUE : FALSE;
}

static BOOLEAN DispHwSetDbv(USHORT Dbv)
{
    /* Xiaomi Pad 6S Pro (sheng) dual KTZ8866A/B backlight ICs:
     *   - KTZ8866A @ 0x11 on i2c1     (QUP1 SE1, 0x00A84000)
     *   - KTZ8866B @ 0x11 on i2c_hub2 (QUP0 SE2, 0x00988000)
     * Matches mainline Linux drivers/video/backlight/ktz8866.c:
     *   reg 0x04 = BL_BRT_LSB (bits 2:0), reg 0x05 = BL_BRT_MSB (bits 10:3),
     *   reg 0x08 = BL_EN (bit 6 = BL_EN_BIT, bits 4:0 = 5 current sinks 0x1F). */
    static const ULONGLONG kSePa[2] = { 0x00A84000ULL, 0x00988000ULL };
    static const ULONG kHalt[8] = { 0x23294u, 0x23284u, 0x2327Cu, 0x23280u, 0x1813Cu, 0x23140u, 0x23144u, 0x1703Cu };
    const ULONG kVoteBits = (1u << 18) | (1u << 19) | (1u << 20) | (1u << 21) | (1u << 23) | (1u << 7) | (1u << 8) | (1u << 12);
    PHYSICAL_ADDRESS pa;
    volatile UCHAR *gcc = NULL;
    BOOLEAN ok = FALSE;
    ULONG stChip[2] = { 0, 0 };
    ULONG i, level = (Dbv > 2047u) ? 2047u : (ULONG)Dbv;
    UCHAR lsb = (UCHAR)(level & 0x07u);
    UCHAR msb = (UCHAR)((level >> 3) & 0xFFu);
    UCHAR blEn = (level > 0u) ? 0x5Fu : 0x1Fu;

    if (KeGetCurrentIrql() != PASSIVE_LEVEL) return FALSE;
    KeWaitForSingleObject(&g_BacklightLock, Executive, KernelMode, FALSE, NULL);

    pa.QuadPart = 0x00100000LL;
    gcc = (volatile UCHAR *)MmMapIoSpaceEx(pa, 0x60000u, PAGE_READWRITE | PAGE_NOCACHE);
    if (gcc != NULL) {
        MmioW32(gcc, 0x52008u, MmioR32(gcc, 0x52008u) | kVoteBits);
        BOOLEAN clksOk = FALSE;
        for (ULONG t = 0; t < 500u && !clksOk; t++) {
            clksOk = TRUE;
            for (i = 0; i < 8u; i++) {
                ULONG v = MmioR32(gcc, kHalt[i]);
                if ((v & 0x80000000u) && !(v & 2u)) { clksOk = FALSE; break; }
            }
            if (!clksOk) KeStallExecutionProcessor(10u);
        }
        if (clksOk) {
            static BOOLEAN s_KtzInitDone = FALSE;
            ok = TRUE;
            for (i = 0; i < 2u; i++) {
                PHYSICAL_ADDRESS spa; spa.QuadPart = (LONGLONG)kSePa[i];
                volatile UCHAR *se = (volatile UCHAR *)MmMapIoSpaceEx(spa, 0x4000u, PAGE_READWRITE | PAGE_NOCACHE);
                if (se == NULL) { ok = FALSE; continue; }
                if (!s_KtzInitDone) {
                    /* Mainline sm8550-xiaomi-sheng.dts KTZ8866A/B init registers for smooth dimming */
                    (void)ShengI2cWriteReg(se, 0x11u, 0x03u, 0xCDu, &stChip[i]); /* BL_CFG2 */
                    (void)ShengI2cWriteReg(se, 0x11u, 0x14u, 0x44u, &stChip[i]); /* BL_DIMMING */
                }
                BOOLEAN w1, w2, w3;
                if (level == 0u) {
                    w1 = ShengI2cWriteReg(se, 0x11u, 0x08u, blEn, &stChip[i]);
                    w2 = ShengI2cWriteReg(se, 0x11u, 0x04u, 0u, &stChip[i]);
                    w3 = ShengI2cWriteReg(se, 0x11u, 0x05u, 0u, &stChip[i]);
                } else {
                    w1 = ShengI2cWriteReg(se, 0x11u, 0x04u, lsb, &stChip[i]);
                    w2 = ShengI2cWriteReg(se, 0x11u, 0x05u, msb, &stChip[i]);
                    w3 = ShengI2cWriteReg(se, 0x11u, 0x08u, blEn, &stChip[i]);
                }
                if (!(w1 && w2 && w3)) ok = FALSE;
                MmUnmapIoSpace((PVOID)se, 0x4000u);
            }
            if (ok) s_KtzInitDone = TRUE;
        }
        MmUnmapIoSpace((PVOID)gcc, 0x60000u);
    }
    KeReleaseMutex(&g_BacklightLock, FALSE);
    LogPrint("disp: sheng KTZ8866 backlight level=%u blEn=0x%02x ok=%u stA=0x%x stB=0x%x\n",
             level, (ULONG)blEn, ok ? 1u : 0u, stChip[0], stChip[1]);
    return ok;
}

static KSTART_ROUTINE DispBrightThread;
static VOID DispBrightThread(PVOID Ctx)
{
    PVOID objs[2] = { &g_BrightKick, &g_BrightStop };
    NTSTATUS st;

    UNREFERENCED_PARAMETER(Ctx);
    for (;;) {
        st = KeWaitForMultipleObjects(2, objs, WaitAny, Executive, KernelMode, FALSE, NULL, NULL);
        if (st == STATUS_WAIT_1) {
            break;
        }
        for (;;) {
            LONG target = InterlockedCompareExchange(&g_TargetDbv, 0, 0);
            LONG applied = InterlockedCompareExchange(&g_AppliedDbv, 0, 0);
            if (!g_DispStarted || target < 0 || target == applied) {
                break;
            }
            if (DispHwSetDbv((USHORT)target)) {
                InterlockedExchange(&g_AppliedDbv, target);
            } else {
                break;
            }
        }
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static VOID DispKickScanout(VOID)
{
    if (!g_DispStarted) {
        return;
    }
    InterlockedExchange(&g_ScanPending, 1);
    if (g_ScanThread != NULL) {
        KeSetEvent(&g_ScanKickEvent, IO_VIDEO_INCREMENT, FALSE);
    } else {
        EngKickScanout();
    }
}

static KSTART_ROUTINE DispScanThread;
static VOID DispScanThread(PVOID Ctx)
{
    PVOID objs[2] = { &g_ScanKickEvent, &g_ScanStopEvent };
    NTSTATUS st;

    UNREFERENCED_PARAMETER(Ctx);
    KeSetPriorityThread(KeGetCurrentThread(), HIGH_PRIORITY);
    for (;;) {
        st = KeWaitForMultipleObjects(2u, objs, WaitAny, Executive, KernelMode, FALSE, NULL, NULL);
        if (st == STATUS_WAIT_1) {
            break;
        }
        while (InterlockedExchange(&g_ScanPending, 0) != 0) {
            if (!g_DispStarted) {
                break;
            }
            DispScanoutWork();
        }
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static KDEFERRED_ROUTINE ScanDpc;
static VOID ScanDpc(PKDPC Dpc, PVOID Ctx, PVOID Arg1, PVOID Arg2)
{
    UNREFERENCED_PARAMETER(Dpc);
    UNREFERENCED_PARAMETER(Ctx);
    UNREFERENCED_PARAMETER(Arg1);
    UNREFERENCED_PARAMETER(Arg2);

    if (g_DispStarted) {
        DispKickScanout();
    }
}

static BOOLEAN VsyncNotifyRoutine(PVOID Ctx)
{
    DXGKARGCB_NOTIFY_INTERRUPT_DATA d;
    DXGK_MULTIPLANE_OVERLAY_VSYNC_INFO2 mpoInfo[4];
    UNREFERENCED_PARAMETER(Ctx);

    if (!g_DispStarted || g_DispDxgk.DeviceHandle == NULL) {
        return FALSE;
    }
    InterlockedExchange64(&g_LastVsyncQpc, KeQueryPerformanceCounter(NULL).QuadPart);
    RtlZeroMemory(&d, sizeof(d));
    if (InterlockedCompareExchange(&g_MpoActive, 0, 0) != 0) {
        LONG cnt = InterlockedCompareExchange(&g_MpoPlaneCount, 0, 0);
        if (cnt < 1) cnt = 1;
        if (cnt > 4) cnt = 4;
        RtlZeroMemory(mpoInfo, sizeof(mpoInfo));
        for (LONG i = 0; i < cnt; i++) {
            mpoInfo[i].LayerIndex = (DWORD)g_MpoLayerIds[i];
            mpoInfo[i].PresentId = g_MpoPresentIds[i];
            mpoInfo[i].Flags.Value = 0u;
        }
        d.InterruptType = DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY2;
        d.CrtcVsyncWithMultiPlaneOverlay2.VidPnTargetId = 0;
        d.CrtcVsyncWithMultiPlaneOverlay2.PhysicalAdapterMask = 1u;
        d.CrtcVsyncWithMultiPlaneOverlay2.MultiPlaneOverlayVsyncInfoCount = (UINT)cnt;
        d.CrtcVsyncWithMultiPlaneOverlay2.pMultiPlaneOverlayVsyncInfo = mpoInfo;
        d.CrtcVsyncWithMultiPlaneOverlay2.GpuFrequency = 19200000ULL;
        d.CrtcVsyncWithMultiPlaneOverlay2.GpuClockCounter = HwReady() ? HwTimestamp() : (ULONGLONG)g_LastVsyncQpc;
    } else {
        d.InterruptType = DXGK_INTERRUPT_CRTC_VSYNC;
        d.CrtcVsync.VidPnTargetId = 0;
        d.CrtcVsync.PhysicalAddress = (g_CommittedFlipAddr.QuadPart != 0) ? g_CommittedFlipAddr : g_FlipAddr;
    }
    g_DispDxgk.DxgkCbNotifyInterrupt(g_DispDxgk.DeviceHandle, &d);
    g_DispDxgk.DxgkCbQueueDpc(g_DispDxgk.DeviceHandle);
    return TRUE;
}

static LONGLONG DispComputeNextVsyncDelay100ns(LONG Hz)
{
    LONGLONG basePeriod = (Hz >= 100) ? 83333LL : 166667LL; /* exact 120.000 Hz / 60.000 Hz */

    if (g_IntfTimingValid && g_MdpVa != NULL && g_DispCcVa != NULL &&
        InterlockedCompareExchange(&g_DisplayBlank, 0, 0) == 0 &&
        IsG116GateOpen(g_DispCcVa, FALSE)) {
        ULONG vtotal = g_IntfVtotal;
        ULONG vAct = g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT;
        if (vtotal > vAct && vtotal <= 6000u) {
            ULONG curLine = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_LINE_COUNT_REG);
            if (curLine < vtotal) {
                ULONG linesRem = (curLine < vAct) ? (vAct - curLine) : (vtotal - curLine + vAct);
                if (linesRem < (vtotal / 8u)) {
                    linesRem += vtotal;
                }
                LONGLONG delay = ((LONGLONG)linesRem * basePeriod) / (LONGLONG)vtotal;
                if (delay < (basePeriod / 2LL)) delay = basePeriod / 2LL;
                if (delay > ((basePeriod * 3LL) / 2LL)) delay = (basePeriod * 3LL) / 2LL;
                return delay;
            }
        }
    }
    return basePeriod;
}

static EXT_CALLBACK VsyncTimerCb;
static VOID VsyncTimerCb(PEX_TIMER Timer, PVOID Ctx)
{
    BOOLEAN ret = FALSE;
    KIRQL irql;
    UNREFERENCED_PARAMETER(Timer);
    UNREFERENCED_PARAMETER(Ctx);

    if (!g_DispStarted || InterlockedCompareExchange(&g_VsyncEnabled, 0, 0) == 0) {
        return;
    }
    if (g_DispDxgk.DxgkCbSynchronizeExecution != NULL) {
        (void)g_DispDxgk.DxgkCbSynchronizeExecution(
            g_DispDxgk.DeviceHandle, VsyncNotifyRoutine, NULL, 0, &ret);
    }
    /* Re-arm one-shot high-res timer phase-locked to hardware DPU9 INTF_1 VBlank */
    KeAcquireSpinLock(&g_VsyncLock, &irql);
    if (g_DispStarted && g_VsyncTimer != NULL && InterlockedCompareExchange(&g_VsyncEnabled, 0, 0) != 0) {
        EXT_SET_PARAMETERS params;
        LONG hz = InterlockedCompareExchange(&g_TargetHz, 0, 0);
        LONGLONG delay100ns = DispComputeNextVsyncDelay100ns(hz);
        ExInitializeSetTimerParameters(&params);
        params.NoWakeTolerance = 0;
        (void)ExSetTimer(g_VsyncTimer, -delay100ns, 0, &params);
    }
    KeReleaseSpinLock(&g_VsyncLock, irql);
}

static volatile LONG g_DispLowPower = 0;
static PVOID g_DispPowerCbReg = NULL;
/* GUID_CONSOLE_DISPLAY_STATE = {6fe69556-704a-47a0-8f24-c28d936fda47} */
static const GUID kDispGuidConsoleDisplayState = {
    0x6fe69556u, 0x704au, 0x47a0u,
    { 0x8fu, 0x24u, 0xc2u, 0x8du, 0x93u, 0x6fu, 0xdau, 0x47u }
};
static NTSTATUS DispConsoleDisplayCb(LPCGUID SettingGuid, PVOID Value, ULONG ValueLength, PVOID Context);

NTSTATUS DispStart(PDXGKRNL_INTERFACE Dxgk)
{
    NTSTATUS st;

    if (Dxgk == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    RtlCopyMemory(&g_DispDxgk, Dxgk, sizeof(g_DispDxgk));
    if (!g_ScanLockInit) {
        KeInitializeMutex(&g_ScanLock, 0);
        g_ScanLockInit = TRUE;
    }
    if (!g_BacklightLockInit) {
        KeInitializeMutex(&g_BacklightLock, 0);
        g_BacklightLockInit = TRUE;
    }
    KeInitializeSpinLock(&g_VsyncLock);
    KeInitializeSpinLock(&g_DirectFlipLock);
    g_LutActive = FALSE;
    RtlZeroMemory(&g_PostInfo, sizeof(g_PostInfo));

    if (g_DispDxgk.DxgkCbAcquirePostDisplayOwnership != NULL) {
        st = g_DispDxgk.DxgkCbAcquirePostDisplayOwnership(g_DispDxgk.DeviceHandle, &g_PostInfo);
        LogPrint("disp: AcquirePostDisplayOwnership -> %08x (%ux%u pitch=%u pa=0x%llx fmt=%u)\n",
                 st, g_PostInfo.Width, g_PostInfo.Height, g_PostInfo.Pitch,
                 (ULONGLONG)g_PostInfo.PhysicAddress.QuadPart, g_PostInfo.ColorFormat);
    }
    if (g_PostInfo.Width == 0 || g_PostInfo.Height == 0) {
        g_PostInfo.Width = SHENG_FB_WIDTH;
        g_PostInfo.Height = SHENG_FB_HEIGHT;
    }
    if (g_PostInfo.Pitch < g_PostInfo.Width * 4u) {
        g_PostInfo.Pitch = g_PostInfo.Width * 4u;
    }
    if (g_PostInfo.ColorFormat == D3DDDIFMT_UNKNOWN) {
        g_PostInfo.ColorFormat = D3DDDIFMT_X8R8G8B8;
    }
    if (g_PostInfo.PhysicAddress.QuadPart == 0) {
        g_PostInfo.PhysicAddress.QuadPart = (LONGLONG)SHENG_FB_PA_DEFAULT;
    }
    if (g_PostInfo.PhysicAddress.QuadPart != (LONGLONG)SHENG_FB_PA_DEFAULT) {
        LogPrint("disp: WARNING post FB pa=0x%llx != expected 0x%llx\n",
                 (ULONGLONG)g_PostInfo.PhysicAddress.QuadPart, (ULONGLONG)SHENG_FB_PA_DEFAULT);
    }
    g_PostInfo.TargetId = 0;
    g_PostInfo.AcpiId = 0;

    g_FbBytes = (SIZE_T)g_PostInfo.Pitch * (SIZE_T)g_PostInfo.Height;
    g_FbVa = MmMapIoSpaceEx(g_PostInfo.PhysicAddress, g_FbBytes, PAGE_READWRITE | PAGE_WRITECOMBINE);
    if (g_FbVa == NULL) {
        LogPrint("disp: MmMapIoSpaceEx(0x%llx, %llu) failed!\n",
                 (ULONGLONG)g_PostInfo.PhysicAddress.QuadPart, (ULONGLONG)g_FbBytes);
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    g_ShadowVa = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, g_FbBytes, A740_POOL_TAG);
    g_ShadowDirty = TRUE;
    {
        PHYSICAL_ADDRESS mdpPa, ccPa;
        mdpPa.QuadPart = (LONGLONG)MDP_BASE_PA;
        ccPa.QuadPart  = (LONGLONG)DISP_CC_BASE_PA;
        g_MdpVa    = (volatile UCHAR *)MmMapIoSpaceEx(mdpPa, MDP_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
        g_DispCcVa = (volatile UCHAR *)MmMapIoSpaceEx(ccPa, DISP_CC_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
        g_DirectFlipCount = 0;
        g_LastDirectPa = 0;
        g_ZeroCopyHwVerified = FALSE;
        /* Auto-discover exact active DPU 9.0 SSPP pipes & CTL_n carrying ABL splash FB
         * (mainline dpu_9_0_sm8550.h, dpu_hw_ctl.c CTL_FETCH_PIPE_ACTIVE=0x0FC,
         * dpu_hw_sspp.c SRC_SIZE=0x00, SRC_XY=0x08, SRC0_ADDR=0x14, MULTIRECT=0x170) */
        if (g_MdpVa != NULL && g_DispCcVa != NULL && IsG116GateOpen(g_DispCcVa, FALSE)) {
            static const ULONG kPipeOff[8] = {
                DPU_SSPP_VIG0_OFFSET, DPU_SSPP_VIG0_OFFSET + DPU_SSPP_STRIDE,
                DPU_SSPP_VIG0_OFFSET + 2u * DPU_SSPP_STRIDE, DPU_SSPP_VIG0_OFFSET + 3u * DPU_SSPP_STRIDE,
                DPU_SSPP_DMA0_OFFSET, DPU_SSPP_DMA0_OFFSET + DPU_SSPP_STRIDE,
                DPU_SSPP_DMA0_OFFSET + 2u * DPU_SSPP_STRIDE, DPU_SSPP_DMA0_OFFSET + 3u * DPU_SSPP_STRIDE
            };
            static const ULONG kPipeFlush[8] = {
                DPU_FLUSH_VIG0, DPU_FLUSH_VIG1, DPU_FLUSH_VIG2, DPU_FLUSH_VIG3,
                DPU_FLUSH_DMA0, DPU_FLUSH_DMA1, DPU_FLUSH_DMA2, DPU_FLUSH_DMA3
            };
            ULONG fbPa = (ULONG)g_PostInfo.PhysicAddress.QuadPart;
            ULONG rightFbPa = fbPa + mdp_compute_dual_dsi_right_offset(g_PostInfo.Width, 4u);
            ULONG leftOff = 0, rightOff = 0, flushMask = 0, ctlOff = 0, fetchAct = 0;
            BOOLEAN rightUsesSrcXy = FALSE;
            for (ULONG c = 0; c < DPU_CTL_COUNT; c++) {
                ULONG off = DPU_CTL0_OFFSET + c * DPU_CTL_STRIDE;
                if (MmioR32(g_MdpVa, off + DPU_CTL_INTF_ACTIVE) != 0u) {
                    ctlOff = off;
                    fetchAct = MmioR32(g_MdpVa, off + 0x0FCu); /* CTL_FETCH_PIPE_ACTIVE */
                    break;
                }
            }
            for (ULONG p = 0; p < 8u; p++) {
                ULONG a = MmioR32(g_MdpVa, kPipeOff[p] + DPU_SSPP_SRC0_ADDR);
                ULONG sz = MmioR32(g_MdpVa, kPipeOff[p] + 0x00u);   /* SSPP_SRC_SIZE */
                ULONG xy = MmioR32(g_MdpVa, kPipeOff[p] + 0x08u);   /* SSPP_SRC_XY */
                ULONG mr = MmioR32(g_MdpVa, kPipeOff[p] + 0x170u);  /* SSPP_MULTIRECT_OPMODE */
                if (a != 0u) {
                    LogPrint("disp: DPU9 pipe[%u]@0x%x src0=0x%x sz=0x%x xy=0x%x mr=0x%x\n",
                             p, kPipeOff[p], a, sz, xy, mr);
                }
                if (a == fbPa && leftOff == 0) {
                    leftOff = kPipeOff[p];
                    flushMask |= kPipeFlush[p];
                } else if (a == rightFbPa && rightOff == 0) {
                    rightOff = kPipeOff[p];
                    flushMask |= kPipeFlush[p];
                } else if (a == fbPa && leftOff != 0 && rightOff == 0) {
                    /* Dual-DSI right half using same base PA + SSPP_SRC_XY horizontal offset */
                    rightOff = kPipeOff[p];
                    rightUsesSrcXy = TRUE;
                    flushMask |= kPipeFlush[p];
                }
            }
            if (leftOff != 0 && rightOff != 0 && ctlOff != 0) {
                g_LeftSsppOff = leftOff;
                g_RightSsppOff = rightOff;
                g_ActiveCtlOff = ctlOff;
                g_ActiveFlushMask = flushMask;
                g_RightUsesSrcXy = rightUsesSrcXy;
                /* Keep ABL's MDSS SMMU CB intact during boot/splash; defer M=0 identity switch
                 * until the first contiguous <4GB GPU primary BO flip in DispTryZeroCopyDirectScanout. */
                g_ZeroCopyHwVerified = TRUE;
                g_MdssSmmuAttempted = FALSE;
                g_MdssSmmuActive = FALSE;
                LogPrint("disp: DPU9 pipes discovered left=0x%x right=0x%x xyMode=%u ctl=0x%x fetch=0x%x zeroCopy=deferred\n",
                         leftOff, rightOff, rightUsesSrcXy ? 1u : 0u, ctlOff, fetchAct);
            } else {
                LogPrint("disp: DPU9 probe fb=0x%x/0x%x -> left=0x%x right=0x%x xyMode=%u ctl=0x%x fetch=0x%x (using safe copy)\n",
                         fbPa, rightFbPa, leftOff, rightOff, rightUsesSrcXy ? 1u : 0u, ctlOff, fetchAct);
            }
            /* Probe live DPU9 INTF_1 (DSI0) timing engine for hardware VSync PLL + 120Hz verification */
            {
                ULONG en = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_TIMING_EN);
                ULONG hsync = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_HSYNC_CTL);
                ULONG vper = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_VSYNC_PERIOD_F0);
                ULONG htotal = (hsync >> 16) & 0xFFFFu;
                ULONG vtotal = (htotal >= 500u && htotal <= 8000u) ? (vper / htotal) : 0u;
                if ((en & 1u) != 0u && vtotal > SHENG_FB_HEIGHT && vtotal <= 6000u) {
                    MmioW32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_LINE_CNT_EN, 1u);
                    ULONG lcnt = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_LINE_COUNT_REG);
                    ULONG fcnt = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG);
                    g_IntfVtotal = vtotal;
                    g_IntfTimingValid = TRUE;
                    LogPrint("disp: DPU9 INTF1 LIVE en=%u htotal=%u vtotal=%u line=%u frame=%u (PLL active)\n",
                             en, htotal, vtotal, lcnt, fcnt);
                    if (vtotal >= 4250u && vtotal <= 4550u) {
                        /* Panel booted at 60 Hz — switch immediately to native 120 Hz! */
                        DispHwSetRefreshHz(120u);
                    }
                } else {
                    g_IntfTimingValid = FALSE;
                    LogPrint("disp: DPU9 INTF1 probe en=%u hsync=0x%x vper=0x%x htotal=%u vtotal=%u\n",
                             en, hsync, vper, htotal, vtotal);
                }
            }
        }
        LogPrint("disp: sheng zero-copy MDP direct scanout mapped mdp=%p cc=%p verified=%u\n",
                 g_MdpVa, g_DispCcVa, g_ZeroCopyHwVerified ? 1u : 0u);
    }

    g_FlipAlloc = NULL;
    g_FlipAddr.QuadPart = 0;
    g_MpoActive = 0;
    g_MpoPlaneCount = 0;
    g_VsyncEnabled = 0;
    g_TargetHz = 120;
    g_HwPanelHz = 0;
    g_ScanCount = 0;
    g_ScanWinCount = 0;
    g_ScanUsSum = 0;
    g_ScanUsMax = 0;
    g_ScanRowsSum = 0;
    g_FlipCount = 0;
    g_LastCommittedFlipSeq = 0;
    g_LastVsyncQpc = 0;
    g_TargetDbv = -1;
    g_AppliedDbv = -1;
    g_ScanPending = 0;

    g_VsyncTimer = ExAllocateTimer(VsyncTimerCb, NULL, EX_TIMER_HIGH_RESOLUTION);
    if (g_VsyncTimer == NULL) {
        LogPrint("disp: ExAllocateTimer(EX_TIMER_HIGH_RESOLUTION) failed!\n");
        if (g_ShadowVa != NULL) {
            ExFreePoolWithTag(g_ShadowVa, A740_POOL_TAG);
            g_ShadowVa = NULL;
        }
        MmUnmapIoSpace(g_FbVa, g_FbBytes);
        g_FbVa = NULL;
        g_FbBytes = 0;
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    KeInitializeDpc(&g_ScanDpc, ScanDpc, NULL);
    g_DispStarted = TRUE;

    if (!g_TimerResSet) {
        ULONG actualRes = ExSetTimerResolution(5000u, TRUE);
        g_TimerResSet = TRUE;
        LogPrint("disp: ExSetTimerResolution(5000, TRUE) -> %u (100ns)\n", actualRes);
    }

    {
        HANDLE th = NULL;
        KeInitializeEvent(&g_ScanKickEvent, SynchronizationEvent, FALSE);
        KeInitializeEvent(&g_ScanStopEvent, NotificationEvent, FALSE);
        if (NT_SUCCESS(PsCreateSystemThread(&th, THREAD_ALL_ACCESS, NULL, NULL, NULL, DispScanThread, NULL))) {
            if (!NT_SUCCESS(ObReferenceObjectByHandle(th, SYNCHRONIZE, *PsThreadType, KernelMode,
                                                      (PVOID *)&g_ScanThread, NULL))) {
                g_ScanThread = NULL;
                KeSetEvent(&g_ScanStopEvent, IO_NO_INCREMENT, FALSE);
            }
            ZwClose(th);
        }
    }

    {
        HANDLE th = NULL;
        KeInitializeEvent(&g_BrightKick, SynchronizationEvent, FALSE);
        KeInitializeEvent(&g_BrightStop, NotificationEvent, FALSE);
        if (NT_SUCCESS(PsCreateSystemThread(&th, THREAD_ALL_ACCESS, NULL, NULL, NULL, DispBrightThread, NULL))) {
            if (!NT_SUCCESS(ObReferenceObjectByHandle(th, SYNCHRONIZE, *PsThreadType, KernelMode,
                                                      (PVOID *)&g_BrightThread, NULL))) {
                g_BrightThread = NULL;
                KeSetEvent(&g_BrightStop, IO_NO_INCREMENT, FALSE);
            }
            ZwClose(th);
        }
    }

    g_HwPanelHz = 120u;
    DpInitAndProbe();

    InterlockedExchange(&g_DispLowPower, 0);
    if (g_DispPowerCbReg == NULL) {
        NTSTATUS pst = PoRegisterPowerSettingCallback(
            NULL, &kDispGuidConsoleDisplayState, DispConsoleDisplayCb, NULL, &g_DispPowerCbReg);
        LogPrint("disp: PoRegisterPowerSettingCallback(CONSOLE_DISPLAY_STATE) -> 0x%08x\n", pst);
    }

    LogPrint("disp: started %ux%u @ %uHz (fb=0x%llx->%p shadow=%p bytes=%llu hiResVsync=1 scanThread=%u brightAsync=1 dp=target1)\n",
             g_PostInfo.Width, g_PostInfo.Height,
             g_HwPanelHz ? g_HwPanelHz : 120u,
             (ULONGLONG)g_PostInfo.PhysicAddress.QuadPart, g_FbVa, g_ShadowVa, (ULONGLONG)g_FbBytes,
             (g_ScanThread != NULL) ? 1u : 0u);
    return STATUS_SUCCESS;
}

VOID DispStop(VOID)
{
    KIRQL irql;
    PEX_TIMER vt = NULL;

    if (!g_DispStarted) {
        return;
    }
    if (g_DispPowerCbReg != NULL) {
        (void)PoUnregisterPowerSettingCallback(g_DispPowerCbReg);
        g_DispPowerCbReg = NULL;
    }
    DpStop();
    KeAcquireSpinLock(&g_VsyncLock, &irql);
    g_DispStarted = FALSE;
    InterlockedExchange(&g_VsyncEnabled, 0);
    vt = g_VsyncTimer;
    g_VsyncTimer = NULL;
    if (vt != NULL) {
        (void)ExCancelTimer(vt, NULL);
    }
    KeReleaseSpinLock(&g_VsyncLock, irql);

    if (vt != NULL) {
        (void)ExDeleteTimer(vt, TRUE, TRUE, NULL);
    }

    KeFlushQueuedDpcs();

    if (g_ScanThread != NULL) {
        KeSetEvent(&g_ScanStopEvent, IO_NO_INCREMENT, FALSE);
        KeWaitForSingleObject(g_ScanThread, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(g_ScanThread);
        g_ScanThread = NULL;
    }

    if (g_BrightThread != NULL) {
        KeSetEvent(&g_BrightStop, IO_NO_INCREMENT, FALSE);
        KeWaitForSingleObject(g_BrightThread, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(g_BrightThread);
        g_BrightThread = NULL;
    }

    /* Final DPC barrier after all display threads have exited so g_ScanDpc can never survive unload. */
    KeFlushQueuedDpcs();

    if (g_TimerResSet) {
        (void)ExSetTimerResolution(0u, FALSE);
        g_TimerResSet = FALSE;
    }

    if (g_BacklightLockInit) {
        KeWaitForSingleObject(&g_BacklightLock, Executive, KernelMode, FALSE, NULL);
        KeReleaseMutex(&g_BacklightLock, FALSE);
    }

    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    g_FlipAlloc = NULL;
    g_LutActive = FALSE;
    if (g_ShadowVa != NULL) {
        ExFreePoolWithTag(g_ShadowVa, A740_POOL_TAG);
        g_ShadowVa = NULL;
    }
    if (g_FbVa != NULL) {
        MmUnmapIoSpace(g_FbVa, g_FbBytes);
        g_FbVa = NULL;
        g_FbBytes = 0;
    }
    DispRestoreMdssSmmu();
    if (g_MdpVa != NULL) {
        MmUnmapIoSpace((PVOID)g_MdpVa, MDP_SIZE);
        g_MdpVa = NULL;
    }
    if (g_DispCcVa != NULL) {
        MmUnmapIoSpace((PVOID)g_DispCcVa, DISP_CC_SIZE);
        g_DispCcVa = NULL;
    }
    KeReleaseMutex(&g_ScanLock, FALSE);
    LogPrint("disp: stopped\n");
}

VOID DispGetPostInfo(DXGK_DISPLAY_INFORMATION *Info)
{
    if (Info != NULL) {
        *Info = g_PostInfo;
    }
}

VOID DispAllocDestroyed(A740_ALLOCATION *Al)
{
    if (!g_DispStarted || Al == NULL) {
        return;
    }
    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    if (g_FlipAlloc == Al) {
        DispRevertToSplashFb();
        g_FlipAlloc = NULL;
    }
    KeReleaseMutex(&g_ScanLock, FALSE);
}

VOID DispScanoutLock(VOID)
{
    if (g_ScanLockInit && KeGetCurrentIrql() == PASSIVE_LEVEL) {
        KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    }
}

VOID DispScanoutUnlock(VOID)
{
    if (g_ScanLockInit && KeGetCurrentIrql() == PASSIVE_LEVEL) {
        KeReleaseMutex(&g_ScanLock, FALSE);
    }
}

VOID DispVsyncEnable(BOOLEAN Enable)
{
    KIRQL irql;

    if (!g_DispStarted) {
        return;
    }
    KeAcquireSpinLock(&g_VsyncLock, &irql);
    if (g_DispStarted && g_VsyncTimer != NULL) {
        InterlockedExchange(&g_VsyncEnabled, Enable ? 1 : 0);
        if (Enable) {
            EXT_SET_PARAMETERS params;
            LONG hz = InterlockedCompareExchange(&g_TargetHz, 0, 0);
            LONGLONG delay100ns = DispComputeNextVsyncDelay100ns(hz);
            ExInitializeSetTimerParameters(&params);
            params.NoWakeTolerance = 0;
            (void)ExSetTimer(g_VsyncTimer, -delay100ns, 0, &params);
        } else {
            (void)ExCancelTimer(g_VsyncTimer, NULL);
        }
    }
    KeReleaseSpinLock(&g_VsyncLock, irql);
}

static VOID CopyRowWithLut(ULONG *Dst, const ULONG *Src, ULONG Pixels)
{
    ULONG i = 0;

    if (Pixels <= 4096u) {
        for (; i + 4u <= Pixels; i += 4u) {
            ULONG p0 = Src[i], p1 = Src[i + 1u], p2 = Src[i + 2u], p3 = Src[i + 3u];
            g_LutRowBuf[i]      = 0xFF000000u | g_LutR[(p0 >> 16) & 0xFFu] | g_LutG[(p0 >> 8) & 0xFFu] | g_LutB[p0 & 0xFFu];
            g_LutRowBuf[i + 1u] = 0xFF000000u | g_LutR[(p1 >> 16) & 0xFFu] | g_LutG[(p1 >> 8) & 0xFFu] | g_LutB[p1 & 0xFFu];
            g_LutRowBuf[i + 2u] = 0xFF000000u | g_LutR[(p2 >> 16) & 0xFFu] | g_LutG[(p2 >> 8) & 0xFFu] | g_LutB[p2 & 0xFFu];
            g_LutRowBuf[i + 3u] = 0xFF000000u | g_LutR[(p3 >> 16) & 0xFFu] | g_LutG[(p3 >> 8) & 0xFFu] | g_LutB[p3 & 0xFFu];
        }
        for (; i < Pixels; i++) {
            ULONG p = Src[i];
            g_LutRowBuf[i] = 0xFF000000u | g_LutR[(p >> 16) & 0xFFu] | g_LutG[(p >> 8) & 0xFFu] | g_LutB[p & 0xFFu];
        }
        RtlCopyMemory(Dst, g_LutRowBuf, (SIZE_T)Pixels * 4u);
        return;
    }

    for (; i + 4u <= Pixels; i += 4u) {
        ULONG p0 = Src[i], p1 = Src[i + 1u], p2 = Src[i + 2u], p3 = Src[i + 3u];
        Dst[i]      = 0xFF000000u | g_LutR[(p0 >> 16) & 0xFFu] | g_LutG[(p0 >> 8) & 0xFFu] | g_LutB[p0 & 0xFFu];
        Dst[i + 1u] = 0xFF000000u | g_LutR[(p1 >> 16) & 0xFFu] | g_LutG[(p1 >> 8) & 0xFFu] | g_LutB[p1 & 0xFFu];
        Dst[i + 2u] = 0xFF000000u | g_LutR[(p2 >> 16) & 0xFFu] | g_LutG[(p2 >> 8) & 0xFFu] | g_LutB[p2 & 0xFFu];
        Dst[i + 3u] = 0xFF000000u | g_LutR[(p3 >> 16) & 0xFFu] | g_LutG[(p3 >> 8) & 0xFFu] | g_LutB[p3 & 0xFFu];
    }
    for (; i < Pixels; i++) {
        ULONG p = Src[i];
        Dst[i] = 0xFF000000u | g_LutR[(p >> 16) & 0xFFu] | g_LutG[(p >> 8) & 0xFFu] | g_LutB[p & 0xFFu];
    }
}

static VOID CopyRowRgbaToBgra(ULONG *Dst, const ULONG *Src, ULONG Pixels)
{
    ULONG i = 0;

    if (Pixels <= 4096u) {
        for (; i + 4u <= Pixels; i += 4u) {
            ULONG p0 = Src[i], p1 = Src[i + 1u], p2 = Src[i + 2u], p3 = Src[i + 3u];
            g_LutRowBuf[i]      = (p0 & 0xFF00FF00u) | ((p0 & 0x00FF0000u) >> 16) | ((p0 & 0x000000FFu) << 16);
            g_LutRowBuf[i + 1u] = (p1 & 0xFF00FF00u) | ((p1 & 0x00FF0000u) >> 16) | ((p1 & 0x000000FFu) << 16);
            g_LutRowBuf[i + 2u] = (p2 & 0xFF00FF00u) | ((p2 & 0x00FF0000u) >> 16) | ((p2 & 0x000000FFu) << 16);
            g_LutRowBuf[i + 3u] = (p3 & 0xFF00FF00u) | ((p3 & 0x00FF0000u) >> 16) | ((p3 & 0x000000FFu) << 16);
        }
        for (; i < Pixels; i++) {
            ULONG p = Src[i];
            g_LutRowBuf[i] = (p & 0xFF00FF00u) | ((p & 0x00FF0000u) >> 16) | ((p & 0x000000FFu) << 16);
        }
        RtlCopyMemory(Dst, g_LutRowBuf, (SIZE_T)Pixels * 4u);
        return;
    }

    for (; i + 4u <= Pixels; i += 4u) {
        ULONG p0 = Src[i], p1 = Src[i + 1u], p2 = Src[i + 2u], p3 = Src[i + 3u];
        Dst[i]      = (p0 & 0xFF00FF00u) | ((p0 & 0x00FF0000u) >> 16) | ((p0 & 0x000000FFu) << 16);
        Dst[i + 1u] = (p1 & 0xFF00FF00u) | ((p1 & 0x00FF0000u) >> 16) | ((p1 & 0x000000FFu) << 16);
        Dst[i + 2u] = (p2 & 0xFF00FF00u) | ((p2 & 0x00FF0000u) >> 16) | ((p2 & 0x000000FFu) << 16);
        Dst[i + 3u] = (p3 & 0xFF00FF00u) | ((p3 & 0x00FF0000u) >> 16) | ((p3 & 0x000000FFu) << 16);
    }
    for (; i < Pixels; i++) {
        ULONG p = Src[i];
        Dst[i] = (p & 0xFF00FF00u) | ((p & 0x00FF0000u) >> 16) | ((p & 0x000000FFu) << 16);
    }
}

static VOID CopyRowRgbaWithLut(ULONG *Dst, const ULONG *Src, ULONG Pixels)
{
    ULONG i = 0;

    if (Pixels <= 4096u) {
        for (; i + 4u <= Pixels; i += 4u) {
            ULONG p0 = Src[i], p1 = Src[i + 1u], p2 = Src[i + 2u], p3 = Src[i + 3u];
            g_LutRowBuf[i]      = 0xFF000000u | g_LutR[p0 & 0xFFu] | g_LutG[(p0 >> 8) & 0xFFu] | g_LutB[(p0 >> 16) & 0xFFu];
            g_LutRowBuf[i + 1u] = 0xFF000000u | g_LutR[p1 & 0xFFu] | g_LutG[(p1 >> 8) & 0xFFu] | g_LutB[(p1 >> 16) & 0xFFu];
            g_LutRowBuf[i + 2u] = 0xFF000000u | g_LutR[p2 & 0xFFu] | g_LutG[(p2 >> 8) & 0xFFu] | g_LutB[(p2 >> 16) & 0xFFu];
            g_LutRowBuf[i + 3u] = 0xFF000000u | g_LutR[p3 & 0xFFu] | g_LutG[(p3 >> 8) & 0xFFu] | g_LutB[(p3 >> 16) & 0xFFu];
        }
        for (; i < Pixels; i++) {
            ULONG p = Src[i];
            g_LutRowBuf[i] = 0xFF000000u | g_LutR[p & 0xFFu] | g_LutG[(p >> 8) & 0xFFu] | g_LutB[(p >> 16) & 0xFFu];
        }
        RtlCopyMemory(Dst, g_LutRowBuf, (SIZE_T)Pixels * 4u);
        return;
    }

    for (; i + 4u <= Pixels; i += 4u) {
        ULONG p0 = Src[i], p1 = Src[i + 1u], p2 = Src[i + 2u], p3 = Src[i + 3u];
        Dst[i]      = 0xFF000000u | g_LutR[p0 & 0xFFu] | g_LutG[(p0 >> 8) & 0xFFu] | g_LutB[(p0 >> 16) & 0xFFu];
        Dst[i + 1u] = 0xFF000000u | g_LutR[p1 & 0xFFu] | g_LutG[(p1 >> 8) & 0xFFu] | g_LutB[(p1 >> 16) & 0xFFu];
        Dst[i + 2u] = 0xFF000000u | g_LutR[p2 & 0xFFu] | g_LutG[(p2 >> 8) & 0xFFu] | g_LutB[(p2 >> 16) & 0xFFu];
        Dst[i + 3u] = 0xFF000000u | g_LutR[p3 & 0xFFu] | g_LutG[(p3 >> 8) & 0xFFu] | g_LutB[(p3 >> 16) & 0xFFu];
    }
    for (; i < Pixels; i++) {
        ULONG p = Src[i];
        Dst[i] = 0xFF000000u | g_LutR[p & 0xFFu] | g_LutG[(p >> 8) & 0xFFu] | g_LutB[(p >> 16) & 0xFFu];
    }
}

VOID DispPresentRects(A740_ALLOCATION *Dst, const UCHAR *DstPixels, const RECT *Rects, ULONG Count)
{
    ULONG i;
    ULONG dstPitch;

    if (!g_DispStarted || g_FbVa == NULL || Dst == NULL || DstPixels == NULL || Rects == NULL || Count == 0) {
        return;
    }
    if (Dst != g_FlipAlloc && !(Dst->Desc.flags & TOPAZGPU_ALLOC_F_PRIMARY)) {
        return;
    }

    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    if (g_FbVa != NULL) {
        g_FlipAlloc = Dst;
        dstPitch = Dst->Desc.pitch ? Dst->Desc.pitch : g_PostInfo.Pitch;
        if (dstPitch >= 4u) {
            LONG maxW = (LONG)g_PostInfo.Width;
            LONG maxH = (LONG)g_PostInfo.Height;
            LONG pitchW = (LONG)(dstPitch / 4u);
            LONG sizeH = (LONG)(Dst->Size / dstPitch);
            if (Dst->Desc.width != 0 && (LONG)Dst->Desc.width < maxW) maxW = (LONG)Dst->Desc.width;
            if (Dst->Desc.height != 0 && (LONG)Dst->Desc.height < maxH) maxH = (LONG)Dst->Desc.height;
            if (pitchW < maxW) maxW = pitchW;
            if (sizeH < maxH) maxH = sizeH;

            for (i = 0; i < Count; i++) {
                RECT r = Rects[i];
                LONGLONG w;

                if (r.left < 0) r.left = 0;
                if (r.top < 0) r.top = 0;
                if (r.right > maxW) r.right = maxW;
                if (r.bottom > maxH) r.bottom = maxH;
                /* 64-bit: e.g. left = 1, right = INT32_MIN overflowed to a huge positive width */
                w = (LONGLONG)r.right - (LONGLONG)r.left;
                if (w <= 0 || r.bottom <= r.top) {
                    continue;
                }
                {
                    LONG y;
                    SIZE_T rectBytes = (SIZE_T)w * 4u;
                    BOOLEAN isRgba = (Dst->Desc.format == 32u);
                    if (isRgba != g_LastScanRgba) {
                        g_ShadowDirty = TRUE;
                        g_LastScanRgba = isRgba;
                    }
                    if (g_ShadowVa != NULL) {
                        for (y = r.top; y < r.bottom; y++) {
                            RtlCopyMemory(g_ShadowVa + (SIZE_T)y * g_PostInfo.Pitch + (SIZE_T)r.left * 4u,
                                          DstPixels + (SIZE_T)y * dstPitch + (SIZE_T)r.left * 4u,
                                          rectBytes);
                        }
                    }
                    if (isRgba) {
                        if (!g_LutActive) {
                            for (y = r.top; y < r.bottom; y++) {
                                CopyRowRgbaToBgra((PULONG)((PUCHAR)g_FbVa + (SIZE_T)y * g_PostInfo.Pitch + (SIZE_T)r.left * 4u),
                                                  (const ULONG *)(DstPixels + (SIZE_T)y * dstPitch + (SIZE_T)r.left * 4u),
                                                  (ULONG)w);
                            }
                        } else {
                            for (y = r.top; y < r.bottom; y++) {
                                CopyRowRgbaWithLut((PULONG)((PUCHAR)g_FbVa + (SIZE_T)y * g_PostInfo.Pitch + (SIZE_T)r.left * 4u),
                                                   (const ULONG *)(DstPixels + (SIZE_T)y * dstPitch + (SIZE_T)r.left * 4u),
                                                   (ULONG)w);
                            }
                        }
                    } else if (!g_LutActive) {
                        for (y = r.top; y < r.bottom; y++) {
                            RtlCopyMemory((PUCHAR)g_FbVa + (SIZE_T)y * g_PostInfo.Pitch + (SIZE_T)r.left * 4u,
                                          DstPixels + (SIZE_T)y * dstPitch + (SIZE_T)r.left * 4u,
                                          rectBytes);
                        }
                    } else {
                        for (y = r.top; y < r.bottom; y++) {
                            CopyRowWithLut((PULONG)((PUCHAR)g_FbVa + (SIZE_T)y * g_PostInfo.Pitch + (SIZE_T)r.left * 4u),
                                           (const ULONG *)(DstPixels + (SIZE_T)y * dstPitch + (SIZE_T)r.left * 4u),
                                           (ULONG)w);
                        }
                    }
                }
            }
        }
    }
    KeReleaseMutex(&g_ScanLock, FALSE);
}

static BOOLEAN DispComputeDirectScanoutPa(ULONGLONG MdlBasePa, ULONGLONG BoSize, BOOLEAN HasBo,
                                          ULONG BoOffset, ULONG SrcPitch, ULONG CopyH,
                                          ULONGLONG *OutBasePa, ULONGLONG *OutEndOff)
{
    ULONGLONG boOff = (ULONGLONG)BoOffset;
    ULONGLONG copyBytes = (ULONGLONG)SrcPitch * (ULONGLONG)CopyH;
    ULONGLONG endOff = boOff + copyBytes;

    if (copyBytes == 0ULL || endOff < boOff) {
        return FALSE;
    }
    if (HasBo) {
        if (endOff > BoSize) {
            return FALSE;
        }
    } else if (boOff != 0ULL) {
        return FALSE;
    }
    if (MdlBasePa == 0ULL || MdlBasePa > 0xFFFFFFFFULL ||
        boOff > (0xFFFFFFFFULL - MdlBasePa)) {
        return FALSE;
    }
    if (copyBytes > (0xFFFFFFFFULL - (MdlBasePa + boOff))) {
        return FALSE;
    }
    *OutBasePa = MdlBasePa + boOff;
    if (OutEndOff != NULL) {
        *OutEndOff = endOff;
    }
    return TRUE;
}

static BOOLEAN DispTryZeroCopyDirectScanout(A740_ALLOCATION *Al, ULONG SrcPitch, ULONG CopyW, ULONG CopyH,
                                            LONG ExpectedFlipSeq)
{
    PMDL mdl;
    PPFN_NUMBER pfns;
    SIZE_T pageCount, i;
    ULONGLONG basePa, rightPa, endOff;
    BOOLEAN knownContig = FALSE;
    ULONG flipNum;

    if (!g_ZeroCopyHwVerified || g_MdpVa == NULL || g_DispCcVa == NULL || g_LutActive || Al == NULL ||
        Al->Desc.format == 32u) {
        return FALSE;
    }
    if (Al->Bo != NULL) {
        if (Al->Bo->Mdl == NULL) {
            return FALSE;
        }
        mdl = Al->Bo->Mdl;
        knownContig = Al->Bo->Contiguous;
    } else {
        if (Al->Desc.bo_offset != 0u) {
            return FALSE;
        }
        mdl = Al->ApMdl;
    }
    if (mdl == NULL || CopyW < 2u || CopyH == 0u) {
        return FALSE;
    }
    pfns = MmGetMdlPfnArray(mdl);
    if (pfns == NULL) {
        return FALSE;
    }
    if (!DispComputeDirectScanoutPa(((ULONGLONG)pfns[0]) << PAGE_SHIFT,
                                    Al->Bo != NULL ? (ULONGLONG)Al->Bo->Size : 0ULL,
                                    (BOOLEAN)(Al->Bo != NULL),
                                    Al->Desc.bo_offset, SrcPitch, CopyH,
                                    &basePa, &endOff)) {
        return FALSE;
    }
    if (endOff > (ULONGLONG)MmGetMdlByteCount(mdl)) {
        return FALSE;
    }
    pageCount = ADDRESS_AND_SIZE_TO_SPAN_PAGES(MmGetMdlVirtualAddress(mdl), (SIZE_T)endOff);
    if (pageCount == 0u) {
        return FALSE;
    }
    if (!knownContig) {
        for (i = 1u; i < pageCount; i++) {
            if (pfns[i] != pfns[i - 1u] + 1u) {
                return FALSE; /* non-contiguous pages: fall back safely to dirty-row copy */
            }
        }
    }
    if (!IsG116GateOpen(g_DispCcVa, FALSE)) {
        return FALSE;
    }
    if (!g_MdssSmmuActive) {
        if (g_MdssSmmuAttempted) {
            return FALSE;
        }
        g_MdssSmmuAttempted = TRUE;
        if (!DispSetupMdssSmmuBypass()) {
            g_ZeroCopyHwVerified = FALSE;
            return FALSE;
        }
    }
    rightPa = g_RightUsesSrcXy ? basePa : (basePa + (ULONGLONG)mdp_compute_dual_dsi_right_offset(CopyW, 4u));
    while (InterlockedCompareExchange(&g_DirectFlipBusy, 1, 0) != 0) {
        KeStallExecutionProcessor(1u);
    }
    if ((ExpectedFlipSeq - g_LastCommittedFlipSeq) <= 0) {
        InterlockedExchange(&g_DirectFlipBusy, 0);
        return TRUE; /* Already superseded by a newer committed flip; do not flip backwards */
    }
    if (basePa != g_LastDirectPa) {
        MmioW32(g_MdpVa, g_LeftSsppOff + DPU_SSPP_SRC0_ADDR, (ULONG)basePa);
        MmioW32(g_MdpVa, g_LeftSsppOff + DPU_SSPP_SRC_YSTRIDE0, SrcPitch);
        MmioW32(g_MdpVa, g_RightSsppOff + DPU_SSPP_SRC0_ADDR, (ULONG)rightPa);
        MmioW32(g_MdpVa, g_RightSsppOff + DPU_SSPP_SRC_YSTRIDE0, SrcPitch);
        MmioW32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH, g_ActiveFlushMask);
    }
    g_DirectFlipCount++;
    flipNum = g_DirectFlipCount;
    g_LastDirectPa = basePa;
    g_LastCommittedFlipSeq = ExpectedFlipSeq;
    InterlockedExchange(&g_DirectFlipBusy, 0);

    if (flipNum == 1u && g_AppsSmmuVa != NULL && g_MdssSmmuCbOff != 0u) {
        KeStallExecutionProcessor(500u);
        ULONG cbFsr = MmioR32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x58u);
        if ((cbFsr & ~0x400u) != 0u) {
            DispRestoreMdssSmmu();
            g_ZeroCopyHwVerified = FALSE;
            LogPrint("disp: ZERO-COPY SMMU fault cbFsr=0x%x -> restored ABL CB & reverted to 0x%x WC scanout\n",
                     cbFsr, (ULONG)g_PostInfo.PhysicAddress.QuadPart);
            return FALSE;
        }
    }
    if (flipNum == 1u || (flipNum % 241u) == 0u) {
        LogPrint("disp: ZERO-COPY MDP direct flip #%u vig0=0x%llx vig1=0x%llx (%ux%u pitch=%u)\n",
                 flipNum, basePa, rightPa, CopyW, CopyH, SrcPitch);
    }
    return TRUE;
}

/* Lock-free ANY-IRQL (including DIRQL!) immediate zero-copy DPU9 flip fast-path: eliminates the
 * 3-hop DIRQL->DPC->Thread->Mutex latency so 120 Hz DWM flips latch directly into MDP VIG0/VIG1! */
static BOOLEAN DispTryImmediateDirectFlip(A740_ALLOCATION *Al, PHYSICAL_ADDRESS PrimaryAddr, LONG FlipSeq)
{
    ULONG srcPitch, pitchW, sizeH, copyW, copyH;
    PPFN_NUMBER pfns;
    ULONGLONG basePa, rightPa;
    ULONG flipNum;

    if (!g_DispStarted || !g_ZeroCopyHwVerified || !g_MdssSmmuActive || g_LutActive ||
        g_MdpVa == NULL || g_DispCcVa == NULL ||
        InterlockedCompareExchange(&g_DisplayBlank, 0, 0) != 0 ||
        Al == NULL || Al->Desc.format == 32u || Al->Bo == NULL || !Al->Bo->Contiguous || Al->Bo->Mdl == NULL) {
        return FALSE;
    }
    if (Al->Bo->LastFence != 0u && !HwIsFenceDonePublic(Al->Bo->LastFence)) {
        return FALSE; /* GPU still rendering this buffer: let DispScanThread wait cleanly */
    }
    srcPitch = Al->Desc.pitch ? Al->Desc.pitch : g_PostInfo.Pitch;
    if (srcPitch < 4u) {
        return FALSE;
    }
    pitchW = srcPitch / 4u;
    sizeH = (ULONG)(Al->Size / srcPitch);
    copyW = g_PostInfo.Width;
    copyH = g_PostInfo.Height;
    if (Al->Desc.width != 0 && Al->Desc.width < copyW) copyW = Al->Desc.width;
    if (Al->Desc.height != 0 && Al->Desc.height < copyH) copyH = Al->Desc.height;
    if (pitchW < copyW) copyW = pitchW;
    if (sizeH < copyH) copyH = sizeH;
    if (copyW < 2u || copyH == 0u) {
        return FALSE;
    }
    pfns = MmGetMdlPfnArray(Al->Bo->Mdl);
    if (pfns == NULL) {
        return FALSE;
    }
    if (!DispComputeDirectScanoutPa(((ULONGLONG)pfns[0]) << PAGE_SHIFT,
                                    (ULONGLONG)Al->Bo->Size,
                                    TRUE,
                                    Al->Desc.bo_offset, srcPitch, copyH,
                                    &basePa, NULL)) {
        return FALSE;
    }
    if (!IsG116GateOpenQuiet(g_DispCcVa)) {
        return FALSE;
    }
    /* Non-blocking atomic try-lock: safe at DIRQL (never spins against lower-IRQL holder!) */
    if (InterlockedCompareExchange(&g_DirectFlipBusy, 1, 0) != 0) {
        return FALSE;
    }
    if ((FlipSeq - g_LastCommittedFlipSeq) <= 0) {
        InterlockedExchange(&g_DirectFlipBusy, 0);
        return TRUE;
    }
    rightPa = g_RightUsesSrcXy ? basePa : (basePa + (ULONGLONG)mdp_compute_dual_dsi_right_offset(copyW, 4u));
    if (basePa != g_LastDirectPa) {
        MmioW32(g_MdpVa, g_LeftSsppOff + DPU_SSPP_SRC0_ADDR, (ULONG)basePa);
        MmioW32(g_MdpVa, g_LeftSsppOff + DPU_SSPP_SRC_YSTRIDE0, srcPitch);
        MmioW32(g_MdpVa, g_RightSsppOff + DPU_SSPP_SRC0_ADDR, (ULONG)rightPa);
        MmioW32(g_MdpVa, g_RightSsppOff + DPU_SSPP_SRC_YSTRIDE0, srcPitch);
        MmioW32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH, g_ActiveFlushMask);
    }
    g_DirectFlipCount++;
    flipNum = g_DirectFlipCount;
    g_LastDirectPa = basePa;
    g_LastCommittedFlipSeq = FlipSeq;
    g_CommittedFlipAddr = PrimaryAddr;
    g_ScanCount++;
    g_ShadowDirty = TRUE;
    InterlockedExchange(&g_DirectFlipBusy, 0);

    if (KeGetCurrentIrql() == PASSIVE_LEVEL && (flipNum == 1u || (flipNum % 241u) == 0u)) {
        LogPrint("disp: ZERO-COPY MDP direct flip #%u vig0=0x%llx vig1=0x%llx (%ux%u pitch=%u)\n",
                 flipNum, basePa, rightPa, copyW, copyH, srcPitch);
    }
    return TRUE;
}

VOID DispScanoutWork(VOID)
{
    A740_ALLOCATION *al;
    PHYSICAL_ADDRESS addr;
    PUCHAR src;
    PMDL tmpMdl = NULL;
    ULONG srcPitch, copyW, copyH;

    if (!g_DispStarted || g_FbVa == NULL || InterlockedCompareExchange(&g_DisplayBlank, 0, 0) != 0) {
        return;
    }

    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    LONG startFlip = InterlockedCompareExchange(&g_FlipCount, 0, 0);
    al = (A740_ALLOCATION *)InterlockedCompareExchangePointer((PVOID volatile *)&g_FlipAlloc, NULL, NULL);
    addr = g_FlipAddr;
    if (al != NULL && g_FbVa != NULL) {
        if (al->Bo != NULL && al->Bo->LastFence != 0u) {
            (void)HwWaitFenceEx(al->Bo->LastFence, 200u, FALSE);
        }
        /* Only skip if a NEWER flip has ALREADY been committed to DPU9 (never drop just because
         * a newer flip is queued/still rendering, which would cause starvation under load). */
        if ((startFlip - InterlockedCompareExchange(&g_LastCommittedFlipSeq, 0, 0)) <= 0) {
            KeReleaseMutex(&g_ScanLock, FALSE);
            return;
        }
        srcPitch = al->Desc.pitch ? al->Desc.pitch : g_PostInfo.Pitch;
        if (srcPitch >= 4u) {
            ULONG pitchW = srcPitch / 4u;
            ULONG sizeH = (ULONG)(al->Size / srcPitch);
            copyW = g_PostInfo.Width;
            copyH = g_PostInfo.Height;
            if (al->Desc.width != 0 && al->Desc.width < copyW) copyW = al->Desc.width;
            if (al->Desc.height != 0 && al->Desc.height < copyH) copyH = al->Desc.height;
            if (pitchW < copyW) copyW = pitchW;
            if (sizeH < copyH) copyH = sizeH;
            if (copyW > 0u && copyH > 0u && DispTryZeroCopyDirectScanout(al, srcPitch, copyW, copyH, startFlip)) {
                g_CommittedFlipAddr = addr;
                g_ScanCount++;
                g_ShadowDirty = TRUE;
                KeReleaseMutex(&g_ScanLock, FALSE);
                return;
            }
        }
        src = AllocPixels(al);
        if (src == NULL && addr.QuadPart != 0) {
            src = (PUCHAR)GartMapVa((ULONGLONG)addr.QuadPart, al->Size, &tmpMdl);
        }
        if (src != NULL) {
            srcPitch = al->Desc.pitch ? al->Desc.pitch : g_PostInfo.Pitch;
            if (srcPitch >= 4u) {
                ULONG pitchW = srcPitch / 4u;
                ULONG sizeH = (ULONG)(al->Size / srcPitch);
                copyW = g_PostInfo.Width;
                copyH = g_PostInfo.Height;
                if (al->Desc.width != 0 && al->Desc.width < copyW) copyW = al->Desc.width;
                if (al->Desc.height != 0 && al->Desc.height < copyH) copyH = al->Desc.height;
                if (pitchW < copyW) copyW = pitchW;
                if (sizeH < copyH) copyH = sizeH;

                if (copyW > 0u && copyH > 0u) {
                    LARGE_INTEGER freq = {0}, t0, t1;
                    ULONG us = 0, row, dirtyRows = 0;
                    BOOLEAN needRevert = (BOOLEAN)(g_LastDirectPa != 0ULL);
                    BOOLEAN forceAll = (BOOLEAN)(g_ShadowDirty || needRevert);
                    BOOLEAN isRgba = (al->Desc.format == 32u);
                    SIZE_T rowBytes = (SIZE_T)copyW * 4u;

                    if (isRgba != g_LastScanRgba) {
                        forceAll = TRUE;
                        g_LastScanRgba = isRgba;
                    }
                    g_ShadowDirty = FALSE;
                    t0 = KeQueryPerformanceCounter(&freq);
                    for (row = 0; row < copyH; row++) {
                        const UCHAR *srcRow = src + (SIZE_T)row * srcPitch;
                        PUCHAR fbRow = (PUCHAR)g_FbVa + (SIZE_T)row * g_PostInfo.Pitch;
                        if (g_ShadowVa != NULL) {
                            PUCHAR shRow = g_ShadowVa + (SIZE_T)row * g_PostInfo.Pitch;
                            if (!forceAll && RtlCompareMemory(shRow, srcRow, rowBytes) == rowBytes) {
                                continue;
                            }
                            RtlCopyMemory(shRow, srcRow, rowBytes);
                        }
                        dirtyRows++;
                        if (isRgba) {
                            if (!g_LutActive) {
                                CopyRowRgbaToBgra((PULONG)fbRow, (const ULONG *)srcRow, copyW);
                            } else {
                                CopyRowRgbaWithLut((PULONG)fbRow, (const ULONG *)srcRow, copyW);
                            }
                        } else if (!g_LutActive) {
                            RtlCopyMemory(fbRow, srcRow, rowBytes);
                        } else {
                            CopyRowWithLut((PULONG)fbRow, (const ULONG *)srcRow, copyW);
                        }
                    }
                    t1 = KeQueryPerformanceCounter(NULL);
                    /* Flip DPU9 back to splash FB ONLY AFTER the full new frame is written to WC
                     * memory (and only if g_FlipCount has not advanced from startFlip, preventing
                     * ABA wrap-around on a 3-buffer swapchain from flashing an older frame). */
                    if (g_LastDirectPa != 0ULL) {
                        KeMemoryBarrier();
                        DispRevertToSplashFbEx(FALSE, TRUE, startFlip);
                    }
                    g_CommittedFlipAddr = addr;
                    g_ScanCount++;
                    g_ScanWinCount++;
                    g_ScanRowsSum += dirtyRows;
                    if (freq.QuadPart > 0) {
                        us = (ULONG)(((ULONGLONG)(t1.QuadPart - t0.QuadPart) * 1000000ULL) / (ULONGLONG)freq.QuadPart);
                        g_ScanUsSum += us;
                        if (us > g_ScanUsMax) {
                            g_ScanUsMax = us;
                        }
                    }
                    if (g_ScanCount == 1u || g_ScanCount == 10u ||
                        ((g_ScanCount % 120u) == 0u && g_ScanCount <= 3600u) ||
                        ((g_ScanCount % 600u) == 0u)) {
                        volatile ULONG *fb = (volatile ULONG *)g_FbVa;
                        SIZE_T stridePx = g_PostInfo.Pitch / 4u;
                        SIZE_T totalPx = g_FbBytes / 4u;
                        SIZE_T midIdx = (SIZE_T)(copyH / 2u) * stridePx + (SIZE_T)(copyW / 2u);
                        SIZE_T botIdx = (SIZE_T)(copyH > 8u ? (copyH - 8u) : 0u) * stridePx + (SIZE_T)(copyW / 2u);
                        ULONG p0 = (totalPx > 0u) ? fb[0] : 0u;
                        ULONG p1 = (midIdx < totalPx) ? fb[midIdx] : 0u;
                        ULONG p2 = (botIdx < totalPx) ? fb[botIdx] : 0u;
                        ULONG avg = (g_ScanWinCount > 0u) ? (ULONG)(g_ScanUsSum / g_ScanWinCount) : us;
                        ULONG avgRows = (g_ScanWinCount > 0u) ? (ULONG)(g_ScanRowsSum / g_ScanWinCount) : dirtyRows;
                        ULONG flips = (ULONG)InterlockedCompareExchange(&g_FlipCount, 0, 0);
                        LogPrint("disp: scanout #%u flips=%u last=%u us avg=%u us max=%u us rows=%u/%u (%ux%u pitch=%u->%u bo=%u px=%08x/%08x/%08x)\n",
                                 g_ScanCount, flips, us, avg, g_ScanUsMax, avgRows, copyH, copyW, copyH,
                                 srcPitch, g_PostInfo.Pitch, (al->Bo != NULL) ? 1u : 0u, p0, p1, p2);
                        g_ScanWinCount = 0;
                        g_ScanUsSum = 0;
                        g_ScanUsMax = 0;
                        g_ScanRowsSum = 0;
                    }
                }
            }
            if (tmpMdl != NULL) {
                GartUnmapVa(src, tmpMdl);
            }
        }
    }
    KeReleaseMutex(&g_ScanLock, FALSE);
}

VOID DispSystemDisplayEnable(VOID)
{
    /* Called at HIGH_LEVEL during Windows BugCheck (DxgkDdiSystemDisplayEnable) with other CPUs
     * halted: never block on any mutex/spinlock, and revert MDP VIG0/VIG1 from zero-copy direct
     * scanout back to the GOP splash framebuffer (0xb8000000) so the BSOD screen is visible! */
    g_ZeroCopyHwVerified = FALSE;
    InterlockedExchange(&g_DisplayBlank, 0);
    if (g_MdpVa != NULL && g_DispCcVa != NULL && IsG116GateOpenQuiet(g_DispCcVa)) {
        ULONG fbPa = (ULONG)g_PostInfo.PhysicAddress.QuadPart;
        ULONG rightPa = g_RightUsesSrcXy ? fbPa : (fbPa + mdp_compute_dual_dsi_right_offset(g_PostInfo.Width, 4u));
        MmioW32(g_MdpVa, g_LeftSsppOff + DPU_SSPP_SRC0_ADDR, fbPa);
        MmioW32(g_MdpVa, g_LeftSsppOff + DPU_SSPP_SRC_YSTRIDE0, g_PostInfo.Pitch);
        MmioW32(g_MdpVa, g_RightSsppOff + DPU_SSPP_SRC0_ADDR, rightPa);
        MmioW32(g_MdpVa, g_RightSsppOff + DPU_SSPP_SRC_YSTRIDE0, g_PostInfo.Pitch);
        MmioW32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH, g_ActiveFlushMask);
        g_LastDirectPa = 0ULL;
        g_ShadowDirty = TRUE;
        KeMemoryBarrier();
    }
}

VOID DispSystemWrite(PVOID Src, UINT W, UINT H, UINT Stride, UINT X, UINT Y)
{
    UINT row, copyW, copyH;

    if (g_FbVa == NULL || Src == NULL || X >= g_PostInfo.Width || Y >= g_PostInfo.Height) {
        return;
    }
    if (g_LastDirectPa != 0ULL) {
        DispSystemDisplayEnable();
    }
    g_ShadowDirty = TRUE;
    copyW = (X + W > g_PostInfo.Width) ? (g_PostInfo.Width - X) : W;
    copyH = (Y + H > g_PostInfo.Height) ? (g_PostInfo.Height - Y) : H;
    for (row = 0; row < copyH; row++) {
        RtlCopyMemory((PUCHAR)g_FbVa + (SIZE_T)(Y + row) * g_PostInfo.Pitch + (SIZE_T)X * 4u,
                      (const UCHAR *)Src + (SIZE_T)row * Stride,
                      (SIZE_T)copyW * 4u);
    }
    KeMemoryBarrier();
}

NTSTATUS DispSetSourceAddress(const DXGKARG_SETVIDPNSOURCEADDRESS *A)
{
    static ULONG flipLog = 0;

    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    LONG flipSeq = InterlockedIncrement(&g_FlipCount);
    g_FlipAddr = A->PrimaryAddress;
    if (A->hAllocation != NULL) {
        InterlockedExchangePointer((PVOID volatile *)&g_FlipAlloc, A->hAllocation);
    }
    if (KeGetCurrentIrql() == PASSIVE_LEVEL && ++flipLog <= 16) {
        LogPrint("disp: SetVidPnSourceAddress alloc=%p addr=0x%llx flags=0x%x irql=%u\n",
                 A->hAllocation, (ULONGLONG)A->PrimaryAddress.QuadPart,
                 A->Flags.Value, KeGetCurrentIrql());
    }
    if (DispTryImmediateDirectFlip((A740_ALLOCATION *)A->hAllocation, A->PrimaryAddress, flipSeq)) {
        return STATUS_SUCCESS;
    }
    if (!g_DispStarted) {
        return STATUS_SUCCESS;
    }
    if (KeGetCurrentIrql() <= DISPATCH_LEVEL) {
        DispKickScanout();
    } else {
        KeInsertQueueDpc(&g_ScanDpc, NULL, NULL);
    }
    return STATUS_SUCCESS;
}

static volatile LONG g_VsyncSuspended = 0;

static VOID DispEnterLowPower(VOID)
{
    KIRQL irql;
    if (InterlockedExchange(&g_DispLowPower, 1) != 0) {
        return;
    }
    KeAcquireSpinLock(&g_VsyncLock, &irql);
    if (InterlockedCompareExchange(&g_VsyncEnabled, 0, 0) != 0) {
        InterlockedExchange(&g_VsyncSuspended, 1);
        InterlockedExchange(&g_VsyncEnabled, 0);
    }
    if (g_VsyncTimer != NULL) {
        (VOID)ExCancelTimer(g_VsyncTimer, NULL);
    }
    KeReleaseSpinLock(&g_VsyncLock, irql);
    if (KeGetCurrentIrql() == PASSIVE_LEVEL && g_TimerResSet) {
        (VOID)ExSetTimerResolution(5000u, FALSE);
        g_TimerResSet = FALSE;
        LogPrint("disp: S0ix low-power: VSync paused, timer res released, GPU->F2\n");
    }
    EngNotifyFState(2u);
}

static VOID DispExitLowPower(VOID)
{
    if (InterlockedExchange(&g_DispLowPower, 0) == 0) {
        return;
    }
    EngNotifyFState(0u);
    if (KeGetCurrentIrql() == PASSIVE_LEVEL && !g_TimerResSet) {
        (VOID)ExSetTimerResolution(5000u, TRUE);
        g_TimerResSet = TRUE;
        LogPrint("disp: S0ix resume: GPU->F0, timer res restored\n");
    }
    if (InterlockedExchange(&g_VsyncSuspended, 0) != 0) {
        DispVsyncEnable(TRUE);
    }
}

static NTSTATUS DispConsoleDisplayCb(LPCGUID SettingGuid, PVOID Value, ULONG ValueLength, PVOID Context)
{
    UNREFERENCED_PARAMETER(SettingGuid);
    UNREFERENCED_PARAMETER(Context);
    if (!g_DispStarted || Value == NULL || ValueLength < sizeof(ULONG)) {
        return STATUS_SUCCESS;
    }
    ULONG st = *(const ULONG *)Value;
    if (st == 0u) {
        LogPrint("disp: ConsoleDisplay OFF -> entering low power\n");
        DispEnterLowPower();
    } else {
        LogPrint("disp: ConsoleDisplay ON(%u) -> exiting low power\n", st);
        DispExitLowPower();
    }
    return STATUS_SUCCESS;
}

NTSTATUS DispSetPowerState(ULONG Uid, DEVICE_POWER_STATE Ps)
{
    LogPrint("disp: SetPowerState uid=0x%x ps=%u\n", Uid, (ULONG)Ps);
    if (Uid == 0u || Uid == DISPLAY_ADAPTER_HW_ID) {
        if (Ps != PowerDeviceD0) {
            InterlockedExchange(&g_DisplayBlank, 1);
            InterlockedExchange(&g_TargetDbv, 0);
            if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
                (VOID)DispHwSetDbv(0u);
                InterlockedExchange(&g_AppliedDbv, 0);
                if (g_ScanLockInit && g_FbVa != NULL && g_FbBytes > 0u) {
                    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
                    RtlZeroMemory(g_FbVa, g_FbBytes);
                    g_ShadowDirty = TRUE;
                    KeReleaseMutex(&g_ScanLock, FALSE);
                }
            } else if (g_BrightThread != NULL) {
                KeSetEvent(&g_BrightKick, IO_NO_INCREMENT, FALSE);
            }
            DispEnterLowPower();
        } else {
            LONG pct = InterlockedCompareExchange(&g_BrightnessPct, 0, 0);
            if (pct < 0) pct = 0;
            if (pct > 100) pct = 100;
            USHORT dbv = g_PctToDbv[pct];
            DispExitLowPower();
            InterlockedExchange(&g_DisplayBlank, 0);
            InterlockedExchange(&g_TargetDbv, (LONG)dbv);
            g_ShadowDirty = TRUE;
            DispKickScanout();
            if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
                (VOID)DispHwSetDbv(dbv);
                InterlockedExchange(&g_AppliedDbv, (LONG)dbv);
            } else if (g_BrightThread != NULL) {
                KeSetEvent(&g_BrightKick, IO_NO_INCREMENT, FALSE);
            }
        }
    }
    return STATUS_SUCCESS;
}

NTSTATUS DispSetVisibility(const DXGKARG_SETVIDPNSOURCEVISIBILITY *A)
{
    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    LogPrint("disp: SetVidPnSourceVisibility src=%u vis=%u\n", A->VidPnSourceId, A->Visible);
    if (!A->Visible) {
        InterlockedExchange(&g_DisplayBlank, 1);
        InterlockedExchange(&g_TargetDbv, 0);
        if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
            (VOID)DispHwSetDbv(0u);
            InterlockedExchange(&g_AppliedDbv, 0);
            if (g_ScanLockInit && g_FbVa != NULL && g_FbBytes > 0u) {
                KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
                RtlZeroMemory(g_FbVa, g_FbBytes);
                g_ShadowDirty = TRUE;
                KeReleaseMutex(&g_ScanLock, FALSE);
            }
        } else if (g_BrightThread != NULL) {
            KeSetEvent(&g_BrightKick, IO_NO_INCREMENT, FALSE);
        }
        /* Do NOT call DispEnterLowPower() here: SetVidPnSourceVisibility(0) fires during normal boot mode switches! */
    } else {
        DispExitLowPower();
        LONG pct = InterlockedCompareExchange(&g_BrightnessPct, 0, 0);
        if (pct < 0) pct = 0;
        if (pct > 100) pct = 100;
        USHORT dbv = g_PctToDbv[pct];
        InterlockedExchange(&g_DisplayBlank, 0);
        InterlockedExchange(&g_TargetDbv, (LONG)dbv);
        g_ShadowDirty = TRUE;
        DispKickScanout();
        if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
            (VOID)DispHwSetDbv(dbv);
            InterlockedExchange(&g_AppliedDbv, (LONG)dbv);
        } else if (g_BrightThread != NULL) {
            KeSetEvent(&g_BrightKick, IO_NO_INCREMENT, FALSE);
        }
    }
    return STATUS_SUCCESS;
}

static NTSTATUS DispApplyGammaRamp(const D3DKMDT_GAMMA_RAMP *Ramp, BOOLEAN Kick)
{
    static ULONG grLog = 0;
    NTSTATUS st = STATUS_SUCCESS;
    BOOLEAN prevActive = FALSE;
    BOOLEAN active = FALSE;
    ULONG r255 = 0xFFu, g255 = 0xFFu, b255 = 0xFFu;

    if (!g_ScanLockInit) {
        return STATUS_SUCCESS;
    }

    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    prevActive = g_LutActive;
    if (Ramp == NULL || Ramp->Type == D3DDDI_GAMMARAMP_DEFAULT || Ramp->Type == D3DDDI_GAMMARAMP_UNINITIALIZED) {
        g_LutActive = FALSE;
        if (prevActive) {
            g_ShadowDirty = TRUE;
        }
    } else if (Ramp->Type == D3DDDI_GAMMARAMP_RGB256x3x16) {
        const D3DDDI_GAMMA_RAMP_RGB256x3x16 *tbl = Ramp->Data.pRgb256x3x16;
        if (tbl == NULL || Ramp->DataSize < sizeof(*tbl)) {
            st = STATUS_INVALID_PARAMETER;
        } else {
            ULONG i;
            BOOLEAN isIdentity = TRUE;
            for (i = 0; i < 256u; i++) {
                ULONG r8 = (ULONG)(tbl->Red[i] >> 8);
                ULONG g8 = (ULONG)(tbl->Green[i] >> 8);
                ULONG b8 = (ULONG)(tbl->Blue[i] >> 8);
                g_LutR[i] = r8 << 16;
                g_LutG[i] = g8 << 8;
                g_LutB[i] = b8;
                if (r8 != i || g8 != i || b8 != i) {
                    isIdentity = FALSE;
                }
            }
            g_LutActive = !isIdentity;
            g_ShadowDirty = TRUE;
        }
    } else {
        st = STATUS_NOT_SUPPORTED;
    }
    active = g_LutActive;
    if (active) {
        r255 = g_LutR[255] >> 16;
        g255 = g_LutG[255] >> 8;
        b255 = g_LutB[255];
    }
    KeReleaseMutex(&g_ScanLock, FALSE);

    if (NT_SUCCESS(st) && ((active != prevActive) || grLog < 8u) && grLog < 64u) {
        grLog++;
        LogPrint("disp: GammaRamp type=%u active=%u r255=0x%02x g255=0x%02x b255=0x%02x\n",
                 Ramp ? (ULONG)Ramp->Type : 0u, active ? 1u : 0u,
                 r255, g255, b255);
    }
    if (NT_SUCCESS(st) && Kick && g_DispStarted) {
        DispKickScanout();
    }
    return st;
}

NTSTATUS DispUpdateActiveVidPnPresentPath(const DXGKARG_UPDATEACTIVEVIDPNPRESENTPATH *A)
{
    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    return DispApplyGammaRamp(&A->VidPnPresentPathInfo.GammaRamp, TRUE);
}

static UINT QueryVidPnHz(PDXGKRNL_INTERFACE Dxgk, D3DKMDT_HVIDPN VidPn)
{
    const DXGK_VIDPN_INTERFACE *vidpnIf = NULL;
    D3DKMDT_HVIDPNTOPOLOGY topo = NULL;
    const DXGK_VIDPNTOPOLOGY_INTERFACE *topoIf = NULL;
    const D3DKMDT_VIDPN_PRESENT_PATH *path = NULL;
    D3DKMDT_HVIDPNTARGETMODESET tset = NULL;
    const DXGK_VIDPNTARGETMODESET_INTERFACE *tsetIf = NULL;
    const D3DKMDT_VIDPN_TARGET_MODE *tmode = NULL;
    UINT hz = 120u;

    if (Dxgk == NULL || Dxgk->DxgkCbQueryVidPnInterface == NULL || VidPn == NULL) {
        return hz;
    }
    if (!NT_SUCCESS(Dxgk->DxgkCbQueryVidPnInterface(VidPn, DXGK_VIDPN_INTERFACE_VERSION_V1, &vidpnIf)) || vidpnIf == NULL) {
        return hz;
    }
    if (!NT_SUCCESS(vidpnIf->pfnGetTopology(VidPn, &topo, &topoIf)) || topoIf == NULL) {
        return hz;
    }
    if (!NT_SUCCESS(topoIf->pfnAcquireFirstPathInfo(topo, &path)) || path == NULL) {
        return hz;
    }
    if (path->GammaRamp.Type != D3DDDI_GAMMARAMP_UNINITIALIZED) {
        (VOID)DispApplyGammaRamp(&path->GammaRamp, FALSE);
    }
    if (NT_SUCCESS(vidpnIf->pfnAcquireTargetModeSet(VidPn, path->VidPnTargetId, &tset, &tsetIf)) && tsetIf != NULL) {
        if (NT_SUCCESS(tsetIf->pfnAcquirePinnedModeInfo(tset, &tmode)) && tmode != NULL) {
            UINT num = tmode->VideoSignalInfo.VSyncFreq.Numerator;
            UINT den = tmode->VideoSignalInfo.VSyncFreq.Denominator;
            hz = den ? (num / den) : 120u;
            tsetIf->pfnReleaseModeInfo(tset, tmode);
        }
        vidpnIf->pfnReleaseTargetModeSet(VidPn, tset);
    }
    topoIf->pfnReleasePathInfo(topo, path);
    return hz;
}


/*
 * Seamless hardware 60Hz / 120Hz DPU1 INTF VSYNC period switching for Xiaomi Pad 6S Pro (NT36532E).
 * Matches mainline Linux panel-novatek-nt36532e.c (ianchb a309e4ec):
 *   - 120 Hz: htotal = 3048+894+4+92 = 4038 (2019/DSI), vtotal = 2032+26+2+138 = 2198 (vfp=26)
 *   -  60 Hz: same pixel clock & DCS 0xB2=0x91/0xB3=0x40, vtotal = 2032+2224+2+138 = 4396 (vfp=2224)
 * Strictly validates live DPU INTF_1 (0x35000) / INTF_2 (0x36000) timing engine state before updating.
 */
static VOID DispHwSetRefreshHz(UINT Hz)
{
    static const ULONG kIntfOff[2] = { DPU_INTF1_OFFSET, DPU_INTF2_OFFSET }; /* SM8550 DPU9.0 INTF_1 / INTF_2 (DSI0/DSI1) */
    ULONG activeCnt = 0;
    ULONG newVtotal = (Hz == 60u) ? 4396u : 2198u;

    if (g_MdpVa == NULL || (Hz != 60u && Hz != 120u)) {
        return;
    }
    for (ULONG i = 0; i < 2u; i++) {
        ULONG base = kIntfOff[i];
        ULONG en = MmioR32(g_MdpVa, base + DPU_INTF_TIMING_EN);          /* INTF_TIMING_ENGINE_EN (0x000) */
        if ((en & 1u) == 0u) continue;
        ULONG hline = MmioR32(g_MdpVa, base + DPU_INTF_HSYNC_CTL);       /* INTF_HSYNC_CTL (0x008): [31:16]=htotal */
        ULONG htotal = (hline >> 16) & 0xFFFFu;
        ULONG vper = MmioR32(g_MdpVa, base + DPU_INTF_VSYNC_PERIOD_F0);  /* INTF_VSYNC_PERIOD_F0 (0x00C) */
        if (htotal < 500u || htotal > 8000u) continue;
        ULONG curVtotal = vper / htotal;
        /* Only touch if live hardware matches NT36532E active geometry (~2198 or ~4396 lines) */
        if ((curVtotal >= 2100u && curVtotal <= 2300u) || (curVtotal >= 4250u && curVtotal <= 4550u)) {
            MmioW32(g_MdpVa, base + DPU_INTF_VSYNC_PERIOD_F0, newVtotal * htotal);
            activeCnt++;
        }
    }
    if (activeCnt > 0u) {
        g_IntfVtotal = newVtotal;
        /* Trigger active DPU CTL flush (bit 31 = INTF active) */
        MmioW32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH, (1u << 31));
        LogPrint("disp: HW seamless refresh switch -> %u Hz (vtotal=%u intf_updated=%u ctl=0x%x)\n",
                 Hz, newVtotal, activeCnt, g_ActiveCtlOff);
    }
}

NTSTATUS DispCommitVidPn(PDXGKRNL_INTERFACE Dxgk, const DXGKARG_COMMITVIDPN *A)
{
    UINT hz;

    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    hz = QueryVidPnHz(Dxgk, A->hFunctionalVidPn);
    LogPrint("disp: CommitVidPn src=%u prim=%p pwr=(%u,%u) hz=%u\n",
             A->AffectedVidPnSourceId, A->hPrimaryAllocation,
             A->Flags.PathPowerTransition, A->Flags.PathPoweredOff, hz);
    if (hz == 60u || hz == 120u) {
        LONG prev = InterlockedExchange(&g_TargetHz, (LONG)hz);
        if (prev != (LONG)hz && InterlockedCompareExchange(&g_VsyncEnabled, 0, 0) != 0) {
            DispVsyncEnable(TRUE);
        }
        if (prev != (LONG)hz) {
            DispHwSetRefreshHz(hz);
        }
        g_HwPanelHz = hz;
    }
    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    g_FlipAlloc = (A740_ALLOCATION *)A->hPrimaryAllocation;
    g_ShadowDirty = TRUE;
    KeReleaseMutex(&g_ScanLock, FALSE);
    if (A->hPrimaryAllocation != NULL) {
        DispKickScanout();
    }
    return STATUS_SUCCESS;
}

static VOID FillVideoSignal(D3DKMDT_VIDEO_SIGNAL_INFO *V, UINT Hz)
{
    UINT w = g_PostInfo.Width ? g_PostInfo.Width : SHENG_FB_WIDTH;
    UINT h = g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT;
    UINT hTotal = w + 120u;
    UINT vTotal = h + 60u;

    RtlZeroMemory(V, sizeof(*V));
    V->VideoStandard = D3DKMDT_VSS_OTHER;
    V->TotalSize.cx = hTotal;
    V->TotalSize.cy = vTotal;
    V->ActiveSize.cx = w;
    V->ActiveSize.cy = h;
    V->VSyncFreq.Numerator = Hz;
    V->VSyncFreq.Denominator = 1;
    V->HSyncFreq.Numerator = vTotal * Hz;
    V->HSyncFreq.Denominator = 1;
    V->PixelRate = (SIZE_T)hTotal * (SIZE_T)vTotal * (SIZE_T)Hz;
    V->ScanLineOrdering = D3DDDI_VSSLO_PROGRESSIVE;
}

static NTSTATUS AddSourceModes(const DXGK_VIDPN_INTERFACE *VidPnIf, D3DKMDT_HVIDPN VidPn,
                               D3DDDI_VIDEO_PRESENT_SOURCE_ID SrcId)
{
    D3DKMDT_HVIDPNSOURCEMODESET hSet = NULL;
    const DXGK_VIDPNSOURCEMODESET_INTERFACE *setIf = NULL;
    const D3DKMDT_VIDPN_SOURCE_MODE *pinned = NULL;
    NTSTATUS st;
    static const D3DDDIFORMAT kFmts[2] = { D3DDDIFMT_A8R8G8B8, D3DDDIFMT_X8R8G8B8 };
    ULONG i;

    st = VidPnIf->pfnAcquireSourceModeSet(VidPn, SrcId, &hSet, &setIf);
    if (!NT_SUCCESS(st)) {
        return st;
    }
    st = setIf->pfnAcquirePinnedModeInfo(hSet, &pinned);
    if (NT_SUCCESS(st) && pinned != NULL) {
        setIf->pfnReleaseModeInfo(hSet, pinned);
        VidPnIf->pfnReleaseSourceModeSet(VidPn, hSet);
        return STATUS_SUCCESS;
    }
    VidPnIf->pfnReleaseSourceModeSet(VidPn, hSet);

    st = VidPnIf->pfnCreateNewSourceModeSet(VidPn, SrcId, &hSet, &setIf);
    if (!NT_SUCCESS(st)) {
        return st;
    }
    for (i = 0; i < 2; i++) {
        D3DKMDT_VIDPN_SOURCE_MODE *m = NULL;
        st = setIf->pfnCreateNewModeInfo(hSet, &m);
        if (!NT_SUCCESS(st) || m == NULL) {
            VidPnIf->pfnReleaseSourceModeSet(VidPn, hSet);
            return NT_SUCCESS(st) ? STATUS_NO_MEMORY : st;
        }
        m->Type = D3DKMDT_RMT_GRAPHICS;
        m->Format.Graphics.PrimSurfSize.cx = g_PostInfo.Width ? g_PostInfo.Width : SHENG_FB_WIDTH;
        m->Format.Graphics.PrimSurfSize.cy = g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT;
        m->Format.Graphics.VisibleRegionSize = m->Format.Graphics.PrimSurfSize;
        m->Format.Graphics.Stride = g_PostInfo.Pitch ? g_PostInfo.Pitch : SHENG_FB_PITCH;
        m->Format.Graphics.PixelFormat = kFmts[i];
        m->Format.Graphics.ColorBasis = D3DKMDT_CB_SRGB;
        m->Format.Graphics.PixelValueAccessMode = D3DKMDT_PVAM_DIRECT;
        st = setIf->pfnAddMode(hSet, m);
        if (!NT_SUCCESS(st) && st != STATUS_GRAPHICS_MODE_ALREADY_IN_MODESET) {
            setIf->pfnReleaseModeInfo(hSet, m);
            VidPnIf->pfnReleaseSourceModeSet(VidPn, hSet);
            return st;
        }
    }
    st = VidPnIf->pfnAssignSourceModeSet(VidPn, SrcId, hSet);
    if (!NT_SUCCESS(st)) {
        VidPnIf->pfnReleaseSourceModeSet(VidPn, hSet);
    }
    return st;
}

static NTSTATUS AddTargetModes(const DXGK_VIDPN_INTERFACE *VidPnIf, D3DKMDT_HVIDPN VidPn,
                               D3DDDI_VIDEO_PRESENT_TARGET_ID TgtId)
{
    D3DKMDT_HVIDPNTARGETMODESET hSet = NULL;
    const DXGK_VIDPNTARGETMODESET_INTERFACE *setIf = NULL;
    const D3DKMDT_VIDPN_TARGET_MODE *pinned = NULL;
    NTSTATUS st;
    static const UINT kHz[2] = { 120u, 60u };
    ULONG i;

    st = VidPnIf->pfnAcquireTargetModeSet(VidPn, TgtId, &hSet, &setIf);
    if (!NT_SUCCESS(st)) {
        return st;
    }
    st = setIf->pfnAcquirePinnedModeInfo(hSet, &pinned);
    if (NT_SUCCESS(st) && pinned != NULL) {
        setIf->pfnReleaseModeInfo(hSet, pinned);
        VidPnIf->pfnReleaseTargetModeSet(VidPn, hSet);
        return STATUS_SUCCESS;
    }
    VidPnIf->pfnReleaseTargetModeSet(VidPn, hSet);

    st = VidPnIf->pfnCreateNewTargetModeSet(VidPn, TgtId, &hSet, &setIf);
    if (!NT_SUCCESS(st)) {
        return st;
    }
    for (i = 0; i < 2; i++) {
        D3DKMDT_VIDPN_TARGET_MODE *m = NULL;
        st = setIf->pfnCreateNewModeInfo(hSet, &m);
        if (!NT_SUCCESS(st) || m == NULL) {
            VidPnIf->pfnReleaseTargetModeSet(VidPn, hSet);
            return NT_SUCCESS(st) ? STATUS_NO_MEMORY : st;
        }
        FillVideoSignal(&m->VideoSignalInfo, kHz[i]);
        m->Preference = (i == 0) ? D3DKMDT_MP_PREFERRED : D3DKMDT_MP_NOTPREFERRED;
        st = setIf->pfnAddMode(hSet, m);
        if (!NT_SUCCESS(st) && st != STATUS_GRAPHICS_MODE_ALREADY_IN_MODESET) {
            setIf->pfnReleaseModeInfo(hSet, m);
            VidPnIf->pfnReleaseTargetModeSet(VidPn, hSet);
            return st;
        }
    }
    st = VidPnIf->pfnAssignTargetModeSet(VidPn, TgtId, hSet);
    if (!NT_SUCCESS(st)) {
        VidPnIf->pfnReleaseTargetModeSet(VidPn, hSet);
    }
    return st;
}

NTSTATUS DispEnumCofuncModality(PDXGKRNL_INTERFACE Dxgk, const DXGKARG_ENUMVIDPNCOFUNCMODALITY *A)
{
    const DXGK_VIDPN_INTERFACE *vidpnIf = NULL;
    D3DKMDT_HVIDPNTOPOLOGY topo = NULL;
    const DXGK_VIDPNTOPOLOGY_INTERFACE *topoIf = NULL;
    const D3DKMDT_VIDPN_PRESENT_PATH *path = NULL;
    const D3DKMDT_VIDPN_PRESENT_PATH *nextPath = NULL;
    NTSTATUS st;

    if (Dxgk == NULL || A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    st = Dxgk->DxgkCbQueryVidPnInterface(A->hConstrainingVidPn, DXGK_VIDPN_INTERFACE_VERSION_V1, &vidpnIf);
    if (!NT_SUCCESS(st) || vidpnIf == NULL) {
        return st;
    }
    st = vidpnIf->pfnGetTopology(A->hConstrainingVidPn, &topo, &topoIf);
    if (!NT_SUCCESS(st) || topoIf == NULL) {
        return st;
    }
    st = topoIf->pfnAcquireFirstPathInfo(topo, &path);
    if (st == STATUS_GRAPHICS_DATASET_IS_EMPTY) {
        return STATUS_SUCCESS;
    }
    if (!NT_SUCCESS(st)) {
        return st;
    }

    while (path != NULL) {
        if (A->EnumPivotType != D3DKMDT_EPT_VIDPNSOURCE || A->EnumPivot.VidPnSourceId != path->VidPnSourceId) {
            st = AddSourceModes(vidpnIf, A->hConstrainingVidPn, path->VidPnSourceId);
            if (!NT_SUCCESS(st)) {
                topoIf->pfnReleasePathInfo(topo, path);
                return st;
            }
        }
        if (A->EnumPivotType != D3DKMDT_EPT_VIDPNTARGET || A->EnumPivot.VidPnTargetId != path->VidPnTargetId) {
            st = AddTargetModes(vidpnIf, A->hConstrainingVidPn, path->VidPnTargetId);
            if (!NT_SUCCESS(st)) {
                topoIf->pfnReleasePathInfo(topo, path);
                return st;
            }
        }
        {
            D3DKMDT_VIDPN_PRESENT_PATH p = *path;
            BOOLEAN changed = FALSE;
            if ((A->EnumPivotType != D3DKMDT_EPT_SCALING ||
                 A->EnumPivot.VidPnSourceId != path->VidPnSourceId ||
                 A->EnumPivot.VidPnTargetId != path->VidPnTargetId) &&
                path->ContentTransformation.Scaling == D3DKMDT_VPPS_UNPINNED) {
                RtlZeroMemory(&p.ContentTransformation.ScalingSupport, sizeof(p.ContentTransformation.ScalingSupport));
                p.ContentTransformation.ScalingSupport.Identity = 1;
                changed = TRUE;
            }
            if ((A->EnumPivotType != D3DKMDT_EPT_ROTATION ||
                 A->EnumPivot.VidPnSourceId != path->VidPnSourceId ||
                 A->EnumPivot.VidPnTargetId != path->VidPnTargetId) &&
                path->ContentTransformation.Rotation == D3DKMDT_VPPR_UNPINNED) {
                RtlZeroMemory(&p.ContentTransformation.RotationSupport, sizeof(p.ContentTransformation.RotationSupport));
                p.ContentTransformation.RotationSupport.Identity = 1;
                p.ContentTransformation.RotationSupport.Offset0 = 1;
                changed = TRUE;
            }
            if (changed) {
                st = topoIf->pfnUpdatePathSupportInfo(topo, &p);
                if (!NT_SUCCESS(st)) {
                    topoIf->pfnReleasePathInfo(topo, path);
                    return st;
                }
            }
        }

        nextPath = NULL;
        st = topoIf->pfnAcquireNextPathInfo(topo, path, &nextPath);
        topoIf->pfnReleasePathInfo(topo, path);
        if (st == STATUS_GRAPHICS_NO_MORE_ELEMENTS_IN_DATASET) {
            break;
        }
        if (!NT_SUCCESS(st)) {
            return st;
        }
        path = nextPath;
    }
    return STATUS_SUCCESS;
}

NTSTATUS DispRecommendMonitorModes(const DXGKARG_RECOMMENDMONITORMODES *A)
{
    const DXGK_MONITORSOURCEMODESET_INTERFACE *ifm;
    static const UINT kHz[2] = { 120u, 60u };
    ULONG i;
    NTSTATUS st;

    if (A == NULL || A->pMonitorSourceModeSetInterface == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    ifm = A->pMonitorSourceModeSetInterface;
    for (i = 0; i < 2; i++) {
        D3DKMDT_MONITOR_SOURCE_MODE *m = NULL;
        st = ifm->pfnCreateNewModeInfo(A->hMonitorSourceModeSet, &m);
        if (!NT_SUCCESS(st) || m == NULL) {
            return NT_SUCCESS(st) ? STATUS_NO_MEMORY : st;
        }
        FillVideoSignal(&m->VideoSignalInfo, kHz[i]);
        m->ColorBasis = D3DKMDT_CB_SRGB;
        m->ColorCoeffDynamicRanges.FirstChannel = 8;
        m->ColorCoeffDynamicRanges.SecondChannel = 8;
        m->ColorCoeffDynamicRanges.ThirdChannel = 8;
        m->ColorCoeffDynamicRanges.FourthChannel = 0;
        m->Origin = D3DKMDT_MCO_DRIVER;
        m->Preference = (i == 0) ? D3DKMDT_MP_PREFERRED : D3DKMDT_MP_NOTPREFERRED;
        st = ifm->pfnAddMode(A->hMonitorSourceModeSet, m);
        if (!NT_SUCCESS(st) && st != STATUS_GRAPHICS_MODE_ALREADY_IN_MODESET) {
            ifm->pfnReleaseModeInfo(A->hMonitorSourceModeSet, m);
            return st;
        }
    }
    return STATUS_SUCCESS;
}

NTSTATUS DispQueryChildRelations(PDXGK_CHILD_DESCRIPTOR Rel, ULONG Size)
{
    LogPrint("disp: QueryChildRelations rel=%p size=%u (need=%u)\n",
             Rel, Size, (ULONG)(3 * sizeof(DXGK_CHILD_DESCRIPTOR)));
    if (Rel == NULL || Size < 3 * sizeof(DXGK_CHILD_DESCRIPTOR)) {
        return STATUS_BUFFER_TOO_SMALL;
    }
    RtlZeroMemory(Rel, Size);
    /* Child 0: Internal 12.4" Dual-DSI Panel (3048x2032 @ 120Hz) */
    Rel[0].ChildDeviceType = TypeVideoOutput;
    Rel[0].ChildCapabilities.Type.VideoOutput.InterfaceTechnology = D3DKMDT_VOT_INTERNAL;
    Rel[0].ChildCapabilities.Type.VideoOutput.MonitorOrientationAwareness = D3DKMDT_MOA_NONE;
    Rel[0].ChildCapabilities.Type.VideoOutput.SupportsSdtvModes = FALSE;
    Rel[0].ChildCapabilities.HpdAwareness = HpdAwarenessAlwaysConnected;
    Rel[0].AcpiUid = 0;
    Rel[0].ChildUid = 0;

    /* Child 1: External USB-C DisplayPort Alt-Mode Output (SM8550 DP 0x0AE90000 + PS5169) */
    Rel[1].ChildDeviceType = TypeVideoOutput;
    Rel[1].ChildCapabilities.Type.VideoOutput.InterfaceTechnology = D3DKMDT_VOT_DISPLAYPORT_EXTERNAL;
    Rel[1].ChildCapabilities.Type.VideoOutput.MonitorOrientationAwareness = D3DKMDT_MOA_NONE;
    Rel[1].ChildCapabilities.Type.VideoOutput.SupportsSdtvModes = FALSE;
    Rel[1].ChildCapabilities.HpdAwareness = HpdAwarenessInterruptible;
    Rel[1].AcpiUid = 1;
    Rel[1].ChildUid = 1;
    return STATUS_SUCCESS;
}

NTSTATUS DispQueryChildStatus(PDXGK_CHILD_STATUS St)
{
    if (St == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    LogPrint("disp: QueryChildStatus uid=%u type=%u\n", St->ChildUid, St->Type);
    if (St->ChildUid > 1u) {
        return STATUS_INVALID_PARAMETER;
    }
    switch (St->Type) {
    case StatusConnection:
        St->HotPlug.Connected = (St->ChildUid == 0u) ? TRUE : DpIsConnected();
        return STATUS_SUCCESS;
    case StatusRotation:
        St->Rotation.Angle = 0;
        return STATUS_SUCCESS;
    case StatusMiracastConnection:
        St->Miracast.Connected = FALSE;
        return STATUS_SUCCESS;
    default:
        return STATUS_NOT_SUPPORTED;
    }
}

/* Synthesize valid 128-byte EDID 1.3 for Xiaomi Pad 6S Pro 12.4" (3048x2032 @ 120 Hz) or live DP EDID */
NTSTATUS DispQueryDeviceDescriptor(ULONG Uid, PDXGK_DEVICE_DESCRIPTOR Desc)
{
    UCHAR edid[128];
    UINT sum = 0, i;

    LogPrint("disp: QueryDeviceDescriptor uid=%u off=%u len=%u\n",
             Uid, Desc ? Desc->DescriptorOffset : 0, Desc ? Desc->DescriptorLength : 0);
    if (Uid > 1u || Desc == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (Uid == 1u) {
        UCHAR fullEdid[256];
        ULONG dpLen = 0;
        if (Desc->DescriptorOffset != 0u && Desc->DescriptorOffset != 128u) {
            return STATUS_MONITOR_NO_MORE_DESCRIPTOR_DATA;
        }
        if (Desc->DescriptorBuffer == NULL || Desc->DescriptorLength < 128u) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        if (!DpGetEdid(fullEdid, sizeof(fullEdid), &dpLen) || dpLen < 128u) {
            return STATUS_MONITOR_NO_DESCRIPTOR;
        }
        if (Desc->DescriptorOffset >= dpLen) {
            return STATUS_MONITOR_NO_MORE_DESCRIPTOR_DATA;
        }
        ULONG avail = dpLen - Desc->DescriptorOffset;
        ULONG copyLen = (avail < Desc->DescriptorLength) ? avail : Desc->DescriptorLength;
        RtlCopyMemory(Desc->DescriptorBuffer, fullEdid + Desc->DescriptorOffset, copyLen);
        return STATUS_SUCCESS;
    }
    if (Desc->DescriptorOffset != 0) {
        return STATUS_MONITOR_NO_MORE_DESCRIPTOR_DATA;
    }
    if (Desc->DescriptorLength < sizeof(edid) || Desc->DescriptorBuffer == NULL) {
        return STATUS_BUFFER_TOO_SMALL;
    }

    RtlZeroMemory(edid, sizeof(edid));
    /* Header */
    edid[0] = 0x00; edid[1] = 0xFF; edid[2] = 0xFF; edid[3] = 0xFF;
    edid[4] = 0xFF; edid[5] = 0xFF; edid[6] = 0xFF; edid[7] = 0x00;
    /* Mfg "XMI" (0x61A9), Product 0x6500 (sheng), Serial 1, Week 1, Year 2024 (34) */
    edid[8]  = 0x61; edid[9]  = 0xA9;
    edid[10] = 0x00; edid[11] = 0x65;
    edid[12] = 0x01; edid[16] = 0x01; edid[17] = 34;
    /* EDID 1.3, Digital 8-bit, 26x17 cm (12.4" 3:2), Gamma 2.20, RGB444 + Preferred DTD */
    edid[18] = 0x01; edid[19] = 0x03;
    edid[20] = 0x80; edid[21] = 26; edid[22] = 17; edid[23] = 0x78; edid[24] = 0x0A;
    /* Standard sRGB chromaticity */
    edid[25] = 0xEE; edid[26] = 0x91; edid[27] = 0xA3; edid[28] = 0x54;
    edid[29] = 0x4C; edid[30] = 0x99; edid[31] = 0x26; edid[32] = 0x0F;
    edid[33] = 0x50; edid[34] = 0x54;

    /* Detailed Timing Descriptor 1 (bytes 54..71): 3048x2032 @ 120.00 Hz (clamped 16-bit pclk 655.35 MHz max in EDID 1.3;
     * HActive=3048=0xBE8, HBlank=120=0x078, VActive=2032=0x7F0, VBlank=60=0x03C, 261x174 mm = 0x105 x 0x0AE) */
    edid[54] = 0xFF; edid[55] = 0xFF;
    edid[56] = 0xE8; edid[57] = 0x78; edid[58] = 0xB0;
    edid[59] = 0xF0; edid[60] = 0x3C; edid[61] = 0x70;
    edid[62] = 40;   edid[63] = 40;   edid[64] = (10 << 4) | 10; edid[65] = 0x00;
    edid[66] = 0x05; edid[67] = 0xAE; edid[68] = 0x10;
    edid[69] = 0;    edid[70] = 0;    edid[71] = 0x1E;

    /* Detailed Timing Descriptor 2 (bytes 72..89): 3048x2032 @ 60.00 Hz (pclk = 397.81 MHz -> 39781 = 0x9B65) */
    RtlCopyMemory(&edid[72], &edid[54], 18);
    edid[72] = 0x65; edid[73] = 0x9B;

    /* Monitor Name Descriptor (bytes 90..107): "Xiaomi Pad 6S" */
    edid[93] = 0xFC;
    RtlCopyMemory(&edid[95], "Xiaomi Pad 6S", 13);

    /* Unused descriptor 4 (bytes 108..125): dummy text */
    edid[111] = 0x10;

    for (i = 0; i < 127; i++) {
        sum += edid[i];
    }
    edid[127] = (UCHAR)((256u - (sum & 0xFFu)) & 0xFFu);

    RtlCopyMemory(Desc->DescriptorBuffer, edid, sizeof(edid));
    return STATUS_SUCCESS;
}

NTSTATUS DispGetScanLine(DXGKARG_GETSCANLINE *A)
{
    LARGE_INTEGER freq = {0}, now;
    ULONGLONG tpf;
    LONG hz;

    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (g_IntfTimingValid && g_MdpVa != NULL && g_DispCcVa != NULL &&
        InterlockedCompareExchange(&g_DisplayBlank, 0, 0) == 0 &&
        IsG116GateOpen(g_DispCcVa, FALSE)) {
        UINT vAct = g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT;
        ULONG curLine = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_LINE_COUNT_REG);
        if (curLine < g_IntfVtotal) {
            A->InVerticalBlank = (curLine >= vAct) ? TRUE : FALSE;
            A->ScanLine = (curLine < vAct) ? curLine : 0u;
            return STATUS_SUCCESS;
        }
    }
    hz = InterlockedCompareExchange(&g_TargetHz, 0, 0);
    if (hz < 30) {
        hz = 120;
    }
    now = KeQueryPerformanceCounter(&freq);
    tpf = (freq.QuadPart > 0) ? ((ULONGLONG)freq.QuadPart / (ULONGLONG)hz) : 0ULL;
    if (tpf > 0ULL) {
        LONGLONG lastV = InterlockedCompareExchange64(&g_LastVsyncQpc, 0, 0);
        ULONGLONG elapsed = (lastV > 0 && now.QuadPart >= lastV)
                          ? (ULONGLONG)(now.QuadPart - lastV)
                          : (ULONGLONG)now.QuadPart;
        UINT vAct = g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT;
        UINT line = (UINT)(((elapsed % tpf) * (ULONGLONG)(vAct + 60u)) / tpf);
        A->InVerticalBlank = (line >= vAct) ? TRUE : FALSE;
        A->ScanLine = (line < vAct) ? line : 0u;
    } else {
        A->InVerticalBlank = FALSE;
        A->ScanLine = 0;
    }
    return STATUS_SUCCESS;
}

static const GUID A740_GUID_BRIGHTNESS =
    { 0xFDE5BBA4u, 0xB3F9u, 0x46FBu, { 0xBDu, 0xAAu, 0x07u, 0x28u, 0xCEu, 0x31u, 0x00u, 0xB4u } };
static const GUID A740_GUID_BRIGHTNESS_2 =
    { 0x148A3C98u, 0x0ECDu, 0x465Au, { 0xB6u, 0x34u, 0xB0u, 0x5Fu, 0x19u, 0x5Fu, 0x77u, 0x39u } };

static BOOLEAN GuidEq(const GUID *A, const GUID *B)
{
    return (A != NULL && B != NULL && RtlCompareMemory(A, B, sizeof(*A)) == sizeof(*A)) ? TRUE : FALSE;
}

static VOID DispBrightnessRef(PVOID Context)
{
    UNREFERENCED_PARAMETER(Context);
}

static VOID DispBrightnessDeref(PVOID Context)
{
    UNREFERENCED_PARAMETER(Context);
}

static NTSTATUS DispGetPossibleBrightness(PVOID Context, ULONG BufferSize, PUCHAR LevelCount,
                                          PUCHAR BrightnessLevels)
{
    ULONG i;

    UNREFERENCED_PARAMETER(Context);
    if (LevelCount == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    *LevelCount = 101u;
    if (BufferSize < 101u || BrightnessLevels == NULL) {
        return STATUS_BUFFER_TOO_SMALL;
    }
    for (i = 0; i < 101u; i++) {
        BrightnessLevels[i] = (UCHAR)i;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS DispSetBrightness(PVOID Context, UCHAR Brightness)
{
    static ULONG sbLog = 0;
    USHORT dbv;

    UNREFERENCED_PARAMETER(Context);
    if (Brightness > 100u) {
        Brightness = 100u;
    }
    InterlockedExchange(&g_BrightnessPct, (LONG)Brightness);
    dbv = g_PctToDbv[Brightness];
    if (++sbLog <= 64u) {
        LogPrint("disp: SetBrightness pct=%u -> dbv=0x%03x\n", (ULONG)Brightness, dbv);
    }
    /* Do not wake backlight while display is blanked / powered off */
    if (InterlockedCompareExchange(&g_DisplayBlank, 0, 0) != 0) {
        return STATUS_SUCCESS;
    }
    InterlockedExchange(&g_TargetDbv, (LONG)dbv);
    if (g_BrightThread != NULL) {
        KeSetEvent(&g_BrightKick, IO_NO_INCREMENT, FALSE);
    } else if (DispHwSetDbv(dbv)) {
        InterlockedExchange(&g_AppliedDbv, (LONG)dbv);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS DispGetBrightness(PVOID Context, PUCHAR Brightness)
{
    UNREFERENCED_PARAMETER(Context);
    if (Brightness == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    *Brightness = (UCHAR)InterlockedCompareExchange(&g_BrightnessPct, 0, 0);
    return STATUS_SUCCESS;
}

static NTSTATUS DispGetBrightnessCaps(PVOID Context, DXGK_BRIGHTNESS_CAPS *BrightnessCaps)
{
    UNREFERENCED_PARAMETER(Context);
    if (BrightnessCaps == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    BrightnessCaps->Value = 0;
    BrightnessCaps->SmoothBrightness = 1;
    return STATUS_SUCCESS;
}

static NTSTATUS DispSetBrightnessState(PVOID Context, DXGK_BRIGHTNESS_STATE *BrightnessState)
{
    UNREFERENCED_PARAMETER(Context);
    UNREFERENCED_PARAMETER(BrightnessState);
    return STATUS_SUCCESS;
}

static NTSTATUS DispSetBacklightOptimization(PVOID Context, DXGK_BACKLIGHT_OPTIMIZATION_LEVEL OptimizationLevel)
{
    UNREFERENCED_PARAMETER(Context);
    UNREFERENCED_PARAMETER(OptimizationLevel);
    return STATUS_SUCCESS;
}

static NTSTATUS DispGetBacklightReduction(PVOID Context, DXGK_BACKLIGHT_INFO *BacklightInfo)
{
    LONG pct;
    ULONG i;

    UNREFERENCED_PARAMETER(Context);
    if (BacklightInfo == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    pct = InterlockedCompareExchange(&g_BrightnessPct, 0, 0);
    BacklightInfo->BacklightUsersetting = (USHORT)pct;
    BacklightInfo->BacklightEffective = (USHORT)pct;
    for (i = 0; i < 256u; i++) {
        USHORT v = (USHORT)((i * 65535u) / 255u);
        BacklightInfo->GammaRamp.Red[i] = v;
        BacklightInfo->GammaRamp.Green[i] = v;
        BacklightInfo->GammaRamp.Blue[i] = v;
    }
    return STATUS_SUCCESS;
}

NTSTATUS DispQueryInterface(PVOID Ctx, PQUERY_INTERFACE Qi)
{
    if (Qi == NULL || Qi->InterfaceType == NULL || Qi->Interface == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (GuidEq(Qi->InterfaceType, &A740_GUID_BRIGHTNESS_2)) {
        DXGK_BRIGHTNESS_INTERFACE_2 *b2 = (DXGK_BRIGHTNESS_INTERFACE_2 *)Qi->Interface;
        if (Qi->Version != DXGK_BRIGHTNESS_INTERFACE_VERSION_2 || Qi->Size < sizeof(*b2)) {
            return STATUS_NOT_SUPPORTED;
        }
        b2->Size = sizeof(*b2);
        b2->Version = DXGK_BRIGHTNESS_INTERFACE_VERSION_2;
        b2->Context = Ctx;
        b2->InterfaceReference = DispBrightnessRef;
        b2->InterfaceDereference = DispBrightnessDeref;
        b2->GetPossibleBrightness = DispGetPossibleBrightness;
        b2->SetBrightness = DispSetBrightness;
        b2->GetBrightness = DispGetBrightness;
        b2->GetBrightnessCaps = DispGetBrightnessCaps;
        b2->SetBrightnessState = DispSetBrightnessState;
        b2->SetBacklightOptimization = DispSetBacklightOptimization;
        b2->GetBacklightReduction = DispGetBacklightReduction;
        LogPrint("disp: QueryInterface BRIGHTNESS_2 uid=0x%x -> OK\n", Qi->DeviceUid);
        return STATUS_SUCCESS;
    }
    if (GuidEq(Qi->InterfaceType, &A740_GUID_BRIGHTNESS)) {
        DXGK_BRIGHTNESS_INTERFACE *b1 = (DXGK_BRIGHTNESS_INTERFACE *)Qi->Interface;
        if (Qi->Version != DXGK_BRIGHTNESS_INTERFACE_VERSION_1 || Qi->Size < sizeof(*b1)) {
            return STATUS_NOT_SUPPORTED;
        }
        b1->Size = sizeof(*b1);
        b1->Version = DXGK_BRIGHTNESS_INTERFACE_VERSION_1;
        b1->Context = Ctx;
        b1->InterfaceReference = DispBrightnessRef;
        b1->InterfaceDereference = DispBrightnessDeref;
        b1->GetPossibleBrightness = DispGetPossibleBrightness;
        b1->SetBrightness = DispSetBrightness;
        b1->GetBrightness = DispGetBrightness;
        LogPrint("disp: QueryInterface BRIGHTNESS_1 uid=0x%x -> OK\n", Qi->DeviceUid);
        return STATUS_SUCCESS;
    }
    LogPrint("disp: QueryInterface unsupported size=%u ver=%u uid=0x%x\n", Qi->Size, Qi->Version, Qi->DeviceUid);
    return STATUS_NOT_SUPPORTED;
}

/*
 * DPU 9.0 Multi-Plane Overlay (MPO3) Support (drm/msm/disp/dpu1 SM8550: 4 SSPP pairs,
 * 2 YUV VIG pairs + 2 RGB DMA pairs, QSEED4 8x upscale / 0.25x downscale).
 */
static volatile LONG g_MpoFlipCount = 0;

NTSTATUS DispGetMultiPlaneOverlayCaps(DXGKARG_GETMULTIPLANEOVERLAYCAPS *A)
{
    static ULONG mpoCapsLog = 0;
    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    A->MaxPlanes = 4u;
    A->MaxRGBPlanes = 4u;
    A->MaxYUVPlanes = 2u;
    A->OverlayCaps.Value = 0u;
    A->OverlayCaps.VerticalFlip = 1u;
    A->OverlayCaps.HorizontalFlip = 1u;
    A->OverlayCaps.StretchRGB = 1u;
    A->OverlayCaps.StretchYUV = 1u;
    A->OverlayCaps.BilinearFilter = 1u;
    A->OverlayCaps.Immediate = 1u;
    A->MaxStretchFactor = 8.0f;
    A->MaxShrinkFactor = 0.25f;
    if (++mpoCapsLog <= 8u) {
        LogPrint("disp: GetMultiPlaneOverlayCaps src=%u -> MaxPlanes=%u RGB=%u YUV=%u caps=0x%x\n",
                 A->VidPnSourceId, A->MaxPlanes, A->MaxRGBPlanes, A->MaxYUVPlanes, A->OverlayCaps.Value);
    }
    return STATUS_SUCCESS;
}

NTSTATUS DispGetPostCompositionCaps(DXGKARG_GETPOSTCOMPOSITIONCAPS *A)
{
    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    A->MaxStretchFactor = 1.0f;
    A->MaxShrinkFactor = 1.0f;
    return STATUS_SUCCESS;
}

NTSTATUS DispCheckMultiPlaneOverlaySupport3(DXGKARG_CHECKMULTIPLANEOVERLAYSUPPORT3 *A)
{
    ULONG i;
    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    A->Supported = FALSE;
    A->ReturnInfo.Value = 0u;
    if (A->PlaneCount == 0u || A->PlaneCount > 4u || A->ppPlanes == NULL || A->PostCompositionCount > 0u) {
        return STATUS_SUCCESS;
    }
    for (i = 0; i < A->PlaneCount; i++) {
        const DXGK_MULTIPLANE_OVERLAY_PLANE_WITH_SOURCE2 *p = A->ppPlanes[i];
        A740_ALLOCATION *al;
        LONG srcW, srcH, dstW, dstH;
        ULONG fmt = 0u;

        if (p == NULL) {
            A->ReturnInfo.FailingPlane = i;
            return STATUS_SUCCESS;
        }
        al = (A740_ALLOCATION *)p->hAllocation;
        if (al != NULL) {
            fmt = al->Desc.format;
        }
        srcW = p->PlaneAttributes.SrcRect.right - p->PlaneAttributes.SrcRect.left;
        srcH = p->PlaneAttributes.SrcRect.bottom - p->PlaneAttributes.SrcRect.top;
        dstW = p->PlaneAttributes.DstRect.right - p->PlaneAttributes.DstRect.left;
        dstH = p->PlaneAttributes.DstRect.bottom - p->PlaneAttributes.DstRect.top;
        if (!A740DpuValidateMpoPlane(srcW, srcH, dstW, dstH, (ULONG)p->PlaneAttributes.Rotation, fmt)) {
            A->ReturnInfo.FailingPlane = i;
            return STATUS_SUCCESS;
        }
    }
    A->Supported = TRUE;
    return STATUS_SUCCESS;
}

NTSTATUS DispSetVidPnSourceAddressWithMultiPlaneOverlay3(DXGKARG_SETVIDPNSOURCEADDRESSWITHMULTIPLANEOVERLAY3 *A)
{
    A740_ALLOCATION *primaryAlloc = NULL;
    PHYSICAL_ADDRESS primaryAddr = { 0 };
    ULONG i, enabledCount = 0u;

    if (A == NULL || A->ppPlanes == NULL || A->PlaneCount == 0u) {
        return STATUS_INVALID_PARAMETER;
    }
    A->OutputFlags.Value = 0u;

    for (i = 0; i < A->PlaneCount; i++) {
        DXGK_MULTIPLANE_OVERLAY_PLANE3 *p = A->ppPlanes[i];
        if (p == NULL) continue;
        p->OutputFlags.Value = 0u;
        if (!p->InputFlags.Enabled) continue;
        if (enabledCount < 4u) {
            g_MpoLayerIds[enabledCount] = p->LayerIndex;
            g_MpoPresentIds[enabledCount] = p->PresentId;
        }
        enabledCount++;
        if (p->ContextCount > 0u && p->ppContextData != NULL && p->ppContextData[0] != NULL) {
            if (primaryAlloc == NULL || p->LayerIndex == 0u) {
                primaryAlloc = (A740_ALLOCATION *)p->ppContextData[0]->hAllocation;
                primaryAddr = p->ppContextData[0]->SegmentAddress;
            }
        }
    }
    if (enabledCount > 0u) {
        InterlockedExchange(&g_MpoPlaneCount, (LONG)(enabledCount > 4u ? 4u : enabledCount));
        InterlockedExchange(&g_MpoActive, 1);
    }

    if (primaryAlloc != NULL) {
        LONG mpoFlips = InterlockedIncrement(&g_MpoFlipCount);
        LONG flipSeq = InterlockedIncrement(&g_FlipCount);
        g_FlipAddr = primaryAddr;
        InterlockedExchangePointer((PVOID volatile *)&g_FlipAlloc, primaryAlloc);
        if (KeGetCurrentIrql() == PASSIVE_LEVEL && (mpoFlips <= 8 || (mpoFlips % 240) == 0)) {
            LogPrint("disp: MPO3 flip #%ld planes=%u/%u alloc=%p addr=0x%llx\n",
                     mpoFlips, enabledCount, A->PlaneCount, primaryAlloc, (ULONGLONG)primaryAddr.QuadPart);
        }
        if (DispTryImmediateDirectFlip(primaryAlloc, primaryAddr, flipSeq)) {
            return STATUS_SUCCESS;
        }
        if (!g_DispStarted) {
            return STATUS_SUCCESS;
        }
        if (KeGetCurrentIrql() <= DISPATCH_LEVEL) {
            DispKickScanout();
        } else {
            KeInsertQueueDpc(&g_ScanDpc, NULL, NULL);
        }
    }
    return STATUS_SUCCESS;
}
