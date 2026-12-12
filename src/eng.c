/*
 * eng.c - Async WDDM 2.4 Paging, Blt/Fill & 120 Hz Scanout Worker Engine (Adreno 740 KMD)
 * Genuine hardware fence synchronization (zero artificial busy-sleep hacks).
 */
#include "adreno740.h"
#include "eng_blt_fast.h"

typedef struct _ENG_ITEM {
    LIST_ENTRY    Link;
    LARGE_INTEGER SubmitQpc;
    ULONG         NodeOrdinal;
    ULONG         Fence;
    ULONG         HwFence;
    ULONG         OwnerPid;
    ULONG         Bytes;
    ULONG         Prio;
    BOOLEAN       IsPaging;
    BOOLEAN       IsPreempt;
    BOOLEAN       IsStatic;
    BOOLEAN       IsCritical;
    UCHAR         Cmds[1];
} ENG_ITEM;

static LIST_ENTRY       g_NodeQueues[A740_NUM_NODES];
static ULONG            g_NodeHighPrioCount[A740_NUM_NODES];
static KSPIN_LOCK       g_QueueLock;
static KEVENT           g_Kick;
static KEVENT           g_Stop;
static KEVENT           g_PerfWake;
static KEVENT           g_PerfTimerEvent;
static PEX_TIMER        g_PerfTimer = NULL;
static PKTHREAD         g_Thread = NULL;

#define ENG_BLT_HELPERS 3u
typedef struct _ENG_BLT_JOB {
    PUCHAR       DstBase;
    const UCHAR *SrcBase;
    ULONG        DstPitch;
    ULONG        SrcPitch;
    ULONG        TotalBands;
    LONGLONG     Left;
    LONGLONG     Dx;
    LONGLONG     Dy;
    LONGLONG     Width;
    LONGLONG     Top;
    LONGLONG     Bottom;
    BOOLEAN      SwapRb;
    BOOLEAN      ForceOpaque;
} ENG_BLT_JOB;
static KEVENT           g_BltStop;
static KEVENT           g_BltKick[ENG_BLT_HELPERS];
static KEVENT           g_BltDone[ENG_BLT_HELPERS];
static PKTHREAD         g_BltWorkers[ENG_BLT_HELPERS];
static ULONG            g_BltWorkerCount = 0u;
static ENG_BLT_JOB      g_BltJob;

static EXT_CALLBACK EngPerfTimerCb;
static VOID EngPerfTimerCb(PEX_TIMER Timer, PVOID Context)
{
    UNREFERENCED_PARAMETER(Timer);
    UNREFERENCED_PARAMETER(Context);
    KeSetEvent(&g_PerfTimerEvent, IO_NO_INCREMENT, FALSE);
}
static A740_FENCE_DONE  g_Done = NULL;
static PVOID            g_DoneCtx = NULL;
static volatile LONG    g_ScanKick = 0;
static volatile LONG    g_FStatePending = -1;
static volatile LONG    g_AbortStall = 0;
static volatile LONG    g_QueueDepth = 0;
static volatile LONG    g_RealWorkPending = 0;
static LONGLONG         g_PerfLastDoneQpc = 0LL;
static ENG_ITEM         g_PreemptSlots[8];
static ENG_ITEM         g_RenderSlots[32];

static ENG_ITEM *DequeueHighestPrioLocked(VOID)
{
    ULONG bestNode = A740_NUM_NODES;
    ULONG bestPrio = 0xFFFFFFFFu;

    /* Schedule across WDDM nodes by priority while strictly preserving FIFO
     * submission order WITHIN each NodeOrdinal. WDDM dxgmms2 requires
     * SubmissionFenceId completions on a given node to be strictly monotonic;
     * executing a high-priority Flip/ContextSwitch packet ahead of an earlier
     * 3D packet on the same node causes BugCheck 0x119 (1, INVALID_FENCE_ID).
     * Priority inheritance boosts a node whose queue contains any Prio==0 or
     * Preempt item so its FIFO head drains ahead of lower-priority nodes. */
    for (ULONG n = 0; n < A740_NUM_NODES; n++) {
        if (IsListEmpty(&g_NodeQueues[n])) {
            continue;
        }
        ENG_ITEM *head = CONTAINING_RECORD(g_NodeQueues[n].Flink, ENG_ITEM, Link);
        ULONG effPrio;
        if (head->IsPreempt) {
            effPrio = 0u;
        } else if (g_NodeHighPrioCount[n] > 0u) {
            effPrio = 1u;
        } else {
            effPrio = head->Prio + 2u;
        }
        if (effPrio < bestPrio) {
            bestPrio = effPrio;
            bestNode = n;
        }
    }
    if (bestNode >= A740_NUM_NODES) {
        return NULL;
    }
    ENG_ITEM *it = CONTAINING_RECORD(RemoveHeadList(&g_NodeQueues[bestNode]), ENG_ITEM, Link);
    if ((it->IsPreempt || it->Prio == 0u) && g_NodeHighPrioCount[bestNode] > 0u) {
        g_NodeHighPrioCount[bestNode]--;
    }
    return it;
}

static BOOLEAN AllQueuesEmptyLocked(VOID)
{
    for (ULONG n = 0; n < A740_NUM_NODES; n++) {
        if (!IsListEmpty(&g_NodeQueues[n])) {
            return FALSE;
        }
    }
    return TRUE;
}

static VOID PurgeNodeNonPreemptLocked(ULONG Node, PLIST_ENTRY ToFree)
{
    PLIST_ENTRY cur = g_NodeQueues[Node].Flink;
    while (cur != &g_NodeQueues[Node]) {
        PLIST_ENTRY next = cur->Flink;
        ENG_ITEM *q = CONTAINING_RECORD(cur, ENG_ITEM, Link);
        if (!q->IsPreempt) {
            RemoveEntryList(cur);
            InterlockedDecrement(&g_QueueDepth);
            if (q->IsPaging || q->Bytes != 0u || q->Prio == 0u) {
                if (InterlockedDecrement(&g_RealWorkPending) < 0) {
                    InterlockedExchange(&g_RealWorkPending, 0);
                }
            }
            if (q->Prio == 0u && g_NodeHighPrioCount[Node] > 0u) {
                g_NodeHighPrioCount[Node]--;
            }
            if (q->IsStatic) {
                q->IsStatic = FALSE;
            } else {
                InsertTailList(ToFree, &q->Link);
            }
        }
        cur = next;
    }
}

static VOID FreePurgedList(PLIST_ENTRY ToFree)
{
    while (!IsListEmpty(ToFree)) {
        ENG_ITEM *q = CONTAINING_RECORD(RemoveHeadList(ToFree), ENG_ITEM, Link);
        ExFreePoolWithTag(q, A740_POOL_TAG);
    }
}

static PUCHAR View(A740_ALLOCATION *Al, ULONG Seg, ULONGLONG Addr, PMDL *Tmp)
{
    PUCHAR p = AllocPixels(Al);

    *Tmp = NULL;
    if (p == NULL && Al != NULL && Seg == 1u) {
        p = (PUCHAR)GartMapVa(Addr, Al->Size, Tmp);
    }
    return p;
}

static BOOLEAN IsRgba32Format(ULONG Fmt)
{
    return (BOOLEAN)(Fmt == D3DDDIFMT_A8B8G8R8 || Fmt == D3DDDIFMT_X8B8G8R8);
}

static BOOLEAN IsBgra32Format(ULONG Fmt)
{
    return (BOOLEAN)(Fmt == 0u || Fmt == D3DDDIFMT_A8R8G8B8 || Fmt == D3DDDIFMT_X8R8G8B8);
}

static VOID EngBltCopyBand(const ENG_BLT_JOB *Job, LONGLONG Y0, LONGLONG Y1)
{
    for (LONGLONG y = Y0; y < Y1; y++) {
        PUCHAR dstRow = Job->DstBase + (SIZE_T)y * Job->DstPitch + (SIZE_T)Job->Left * 4u;
        const UCHAR *srcRow = Job->SrcBase + (SIZE_T)(y + Job->Dy) * Job->SrcPitch + (SIZE_T)(Job->Left + Job->Dx) * 4u;
        a740_blt_row_fast((uint32_t *)dstRow, (const uint32_t *)srcRow,
                          Job->Width, Job->SwapRb ? 1 : 0, Job->ForceOpaque ? 1 : 0);
    }
}

static KSTART_ROUTINE EngBltWorkerThread;
static VOID EngBltWorkerThread(PVOID Ctx)
{
    ULONG idx = (ULONG)(ULONG_PTR)Ctx;
    PVOID objs[2] = { &g_BltKick[idx], &g_BltStop };
    NTSTATUS st;

    KeSetPriorityThread(KeGetCurrentThread(), LOW_REALTIME_PRIORITY);
    if (KeQueryActiveProcessorCountEx(ALL_PROCESSOR_GROUPS) >= 8u) {
        KeSetSystemAffinityThreadEx((KAFFINITY)0xF8u); /* SM8550 Gold (A715/A710) + Prime (X3) */
    }
    for (;;) {
        st = KeWaitForMultipleObjects(2u, objs, WaitAny, Executive, KernelMode, FALSE, NULL, NULL);
        if (st == STATUS_WAIT_1) {
            break;
        }
        int64_t y0 = 0, y1 = 0;
        a740_blt_band_range(g_BltJob.Top, g_BltJob.Bottom, idx + 1u, g_BltJob.TotalBands, &y0, &y1);
        EngBltCopyBand(&g_BltJob, (LONGLONG)y0, (LONGLONG)y1);
        KeSetEvent(&g_BltDone[idx], IO_VIDEO_INCREMENT, FALSE);
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static VOID Blt(const A740_CMD *C)
{
    PMDL ms = NULL, md = NULL;
    PUCHAR s, d;
    ULONG i, n = C->NumRects ? C->NumRects : 1u;
    LONGLONG dx = (LONGLONG)C->SrcRect.left - (LONGLONG)C->DstRect.left;
    LONGLONG dy = (LONGLONG)C->SrcRect.top - (LONGLONG)C->DstRect.top;
    BOOLEAN swapRb;
    BOOLEAN forceOpaque;
    BOOLEAN sameAlloc;

    if (C->Src == NULL || C->Dst == NULL) {
        return;
    }
    if (C->Src->Bo != NULL) {
        ULONG waitFence = MsmBoMaxInFlightFence(C->Src->Bo);
        if (waitFence != 0u && !HwIsFenceDonePublic(waitFence)) {
            (void)HwWaitFenceEx(waitFence, 250u, FALSE);
        }
    }
    s = View(C->Src, C->SrcSeg, C->SrcAddr, &ms);
    d = View(C->Dst, C->DstSeg, C->DstAddr, &md);
    if (s == NULL || d == NULL || C->Src->Desc.pitch < 4u || C->Dst->Desc.pitch < 4u) {
        GartUnmapVa(s, ms);
        GartUnmapVa(d, md);
        return;
    }
    swapRb = (BOOLEAN)((IsRgba32Format(C->Src->Desc.format) && IsBgra32Format(C->Dst->Desc.format)) ||
                       (IsBgra32Format(C->Src->Desc.format) && IsRgba32Format(C->Dst->Desc.format)));
    forceOpaque = (BOOLEAN)(C->Dst->Desc.format == D3DDDIFMT_X8R8G8B8 ||
                            C->Dst->Desc.format == D3DDDIFMT_X8B8G8R8);
    sameAlloc = (BOOLEAN)(C->Src == C->Dst ||
                          (C->Src->Bo != NULL && C->Src->Bo == C->Dst->Bo));
    {
        LONG dstMaxW = (LONG)C->Dst->Desc.width;
        LONG dstMaxH = (LONG)C->Dst->Desc.height;
        LONG srcMaxW = (LONG)C->Src->Desc.width;
        LONG srcMaxH = (LONG)C->Src->Desc.height;
        LONG dstPitchW = (LONG)(C->Dst->Desc.pitch / 4u);
        LONG srcPitchW = (LONG)(C->Src->Desc.pitch / 4u);
        LONG dstSizeH = (LONG)(C->Dst->Size / C->Dst->Desc.pitch);
        LONG srcSizeH = (LONG)(C->Src->Size / C->Src->Desc.pitch);
        if (dstPitchW < dstMaxW) dstMaxW = dstPitchW;
        if (srcPitchW < srcMaxW) srcMaxW = srcPitchW;
        if (dstSizeH < dstMaxH) dstMaxH = dstSizeH;
        if (srcSizeH < srcMaxH) srcMaxH = srcSizeH;

        for (i = 0; i < n; i++) {
            const RECT *rr = C->NumRects ? &C->Rects[i] : &C->DstRect;
            LONGLONG left = rr->left, top = rr->top, right = rr->right, bottom = rr->bottom;
            LONGLONG w, h;

            if (left < 0) left = 0;
            if (top < 0) top = 0;
            if (right > dstMaxW) right = dstMaxW;
            if (bottom > dstMaxH) bottom = dstMaxH;
            if (left + dx < 0) left = -dx;
            if (top + dy < 0) top = -dy;
            if (right + dx > srcMaxW) right = srcMaxW - dx;
            if (bottom + dy > srcMaxH) bottom = srcMaxH - dy;
            w = right - left;
            h = bottom - top;
            if (w <= 0 || h <= 0) {
                continue;
            }
            if (sameAlloc && dx == 0 && dy == 0 && !swapRb && !forceOpaque) {
                continue;
            }
            if (!sameAlloc && g_BltWorkerCount > 0u &&
                h >= A740_BLT_PARALLEL_MIN_ROWS &&
                w * h >= A740_BLT_PARALLEL_MIN_PIXELS) {
                PVOID doneObjs[ENG_BLT_HELPERS];
                ULONG k;
                int64_t y0 = 0, y1 = 0;

                g_BltJob.DstBase = d;
                g_BltJob.SrcBase = s;
                g_BltJob.DstPitch = C->Dst->Desc.pitch;
                g_BltJob.SrcPitch = C->Src->Desc.pitch;
                g_BltJob.TotalBands = g_BltWorkerCount + 1u;
                g_BltJob.Left = left;
                g_BltJob.Dx = dx;
                g_BltJob.Dy = dy;
                g_BltJob.Width = w;
                g_BltJob.Top = top;
                g_BltJob.Bottom = bottom;
                g_BltJob.SwapRb = swapRb;
                g_BltJob.ForceOpaque = forceOpaque;
                KeMemoryBarrier();
                for (k = 0u; k < g_BltWorkerCount; k++) {
                    doneObjs[k] = &g_BltDone[k];
                    KeResetEvent(&g_BltDone[k]);
                    KeSetEvent(&g_BltKick[k], IO_VIDEO_INCREMENT, FALSE);
                }
                a740_blt_band_range(top, bottom, 0u, g_BltWorkerCount + 1u, &y0, &y1);
                EngBltCopyBand(&g_BltJob, (LONGLONG)y0, (LONGLONG)y1);
                (void)KeWaitForMultipleObjects(g_BltWorkerCount, doneObjs, WaitAll,
                                               Executive, KernelMode, FALSE, NULL, NULL);
            } else if (sameAlloc && dy < 0) {
                for (LONGLONG y = bottom - 1; y >= top; y--) {
                    PUCHAR dstRow = d + (SIZE_T)y * C->Dst->Desc.pitch + (SIZE_T)left * 4u;
                    const UCHAR *srcRow = s + (SIZE_T)(y + dy) * C->Src->Desc.pitch + (SIZE_T)(left + dx) * 4u;
                    a740_blt_row_fast((uint32_t *)dstRow, (const uint32_t *)srcRow,
                                      w, swapRb ? 1 : 0, forceOpaque ? 1 : 0);
                }
            } else if (sameAlloc && dy == 0 && dx < 0) {
                const ULONG or32 = forceOpaque ? 0xFF000000u : 0u;
                for (LONGLONG y = top; y < bottom; y++) {
                    PULONG dstRow = (PULONG)(d + (SIZE_T)y * C->Dst->Desc.pitch + (SIZE_T)left * 4u);
                    const ULONG *srcRow = (const ULONG *)(s + (SIZE_T)y * C->Src->Desc.pitch + (SIZE_T)(left + dx) * 4u);
                    for (LONGLONG x = w - 1; x >= 0; x--) {
                        dstRow[x] = a740_blt_swizzle_px(srcRow[x], swapRb ? 1 : 0, or32);
                    }
                }
            } else {
                for (LONGLONG y = top; y < bottom; y++) {
                    PUCHAR dstRow = d + (SIZE_T)y * C->Dst->Desc.pitch + (SIZE_T)left * 4u;
                    const UCHAR *srcRow = s + (SIZE_T)(y + dy) * C->Src->Desc.pitch + (SIZE_T)(left + dx) * 4u;
                    a740_blt_row_fast((uint32_t *)dstRow, (const uint32_t *)srcRow,
                                      w, swapRb ? 1 : 0, forceOpaque ? 1 : 0);
                }
            }
        }
    }
    DispPresentRects(C->Dst, d, C->NumRects ? C->Rects : &C->DstRect, n);
    GartUnmapVa(s, ms);
    GartUnmapVa(d, md);
}

static VOID Fill(const A740_CMD *C)
{
    PMDL md = NULL;
    PUCHAR d;
    ULONG i, n = C->NumRects ? C->NumRects : 1u;

    if (C->Dst == NULL) {
        return;
    }
    d = View(C->Dst, C->DstSeg, C->DstAddr, &md);
    if (d == NULL || C->Dst->Desc.pitch < 4u) {
        GartUnmapVa(d, md);
        return;
    }
    {
        LONG dstMaxW = (LONG)C->Dst->Desc.width;
        LONG dstMaxH = (LONG)C->Dst->Desc.height;
        LONG dstPitchW = (LONG)(C->Dst->Desc.pitch / 4u);
        LONG dstSizeH = (LONG)(C->Dst->Size / C->Dst->Desc.pitch);
        if (dstPitchW < dstMaxW) dstMaxW = dstPitchW;
        if (dstSizeH < dstMaxH) dstMaxH = dstSizeH;

        for (i = 0; i < n; i++) {
            RECT r = C->NumRects ? C->Rects[i] : C->DstRect;
            if (r.left < 0) r.left = 0;
            if (r.top < 0) r.top = 0;
            if (r.right > dstMaxW) r.right = dstMaxW;
            if (r.bottom > dstMaxH) r.bottom = dstMaxH;
            for (LONG y = r.top; y < r.bottom; y++) {
                PULONG row = (PULONG)(d + (SIZE_T)y * C->Dst->Desc.pitch);
                for (LONG x = r.left; x < r.right; x++) {
                    row[x] = C->Color;
                }
            }
        }
    }
    DispPresentRects(C->Dst, d, C->NumRects ? C->Rects : &C->DstRect, n);
    GartUnmapVa(d, md);
}

static VOID PagingFill(const A740_CMD *C)
{
    PULONG d = (PULONG)AllocPixels(C->Dst);
    SIZE_T i, n = C->Bytes / 4u;

    if (d == NULL || C->Dst == NULL) {
        return;
    }
    if (n * 4u > C->Dst->Size) {
        n = C->Dst->Size / 4u;
    }
    for (i = 0; i < n; i++) {
        d[i] = C->Color;
    }
}

static VOID Execute(const ENG_ITEM *It)
{
    ULONG off;

    for (off = 0; off + sizeof(A740_CMD) <= It->Bytes; off += (ULONG)sizeof(A740_CMD)) {
        const A740_CMD *c = (const A740_CMD *)(It->Cmds + off);
        switch (c->Op) {
        case A740_CMD_BLT:
            Blt(c);
            break;
        case A740_CMD_FILL:
            Fill(c);
            break;
        case A740_CMD_PG_FILL:
            PagingFill(c);
            break;
        default:
            break;
        }
    }
}

static KSTART_ROUTINE EngThread;
static VOID EngThread(PVOID Ctx)
{
    PVOID objs[2] = { &g_Kick, &g_Stop };
    KIRQL irql;
    NTSTATUS st;

    UNREFERENCED_PARAMETER(Ctx);
    KeSetPriorityThread(KeGetCurrentThread(), LOW_REALTIME_PRIORITY);
    if (KeQueryActiveProcessorCountEx(ALL_PROCESSOR_GROUPS) >= 8u) {
        KeSetSystemAffinityThreadEx((KAFFINITY)0xF8u); /* SM8550 Gold (A715/A710) + Prime (X3) */
    }
    for (;;) {
        st = KeWaitForMultipleObjects(2, objs, WaitAny, Executive, KernelMode, FALSE, NULL, NULL);
        for (;;) {
            ENG_ITEM *it = NULL;
            KeAcquireSpinLock(&g_QueueLock, &irql);
            it = DequeueHighestPrioLocked();
            if (it != NULL) {
                InterlockedDecrement(&g_QueueDepth);
            }
            KeReleaseSpinLock(&g_QueueLock, irql);
            if (it == NULL) {
                break;
            }
            if (it->IsPreempt) {
                ULONG fence = it->Fence;
                ULONG node = it->NodeOrdinal;
                BOOLEAN wasStatic = it->IsStatic;
                HwTriggerPreempt(0u);
                KeAcquireSpinLock(&g_QueueLock, &irql);
                if (wasStatic) {
                    it->IsStatic = FALSE;
                }
                if (InterlockedDecrement(&g_RealWorkPending) <= 0) {
                    InterlockedExchange(&g_RealWorkPending, 0);
                    InterlockedExchange(&g_AbortStall, 0);
                } else if (AllQueuesEmptyLocked()) {
                    InterlockedExchange(&g_AbortStall, 0);
                }
                KeReleaseSpinLock(&g_QueueLock, irql);
                if (!wasStatic) {
                    ExFreePoolWithTag(it, A740_POOL_TAG);
                }
                g_Done(g_DoneCtx, node, fence, TRUE);
                continue;
            }
            BOOLEAN isRealWork = (BOOLEAN)(it->IsPaging || it->Bytes != 0u || it->Prio == 0u);
            Execute(it);
            if (isRealWork) {
                if (InterlockedDecrement(&g_RealWorkPending) <= 0) {
                    InterlockedExchange(&g_RealWorkPending, 0);
                    InterlockedExchange(&g_AbortStall, 0);
                }
            }
            /* Synchronize on genuine in-flight Adreno 740 hardware fence via GIC_SPI 300 IRQ
             * and account exact per-PID GMU hardware GPU busy cycles (plus orphan non-D3D11
             * Vulkan/OpenGL/D3D12 busy cycles) on Node 0 (3D) telemetry submits for Task Manager.
             * Any real Blt/Flip/Paging/Scanout/Preempt immediately wakes g_PerfWake (<5 us) and
             * refunds any unspent microseconds so zero GPU busy time is lost under high-FPS Flip. */
            if (!isRealWork &&
                InterlockedCompareExchange(&g_RealWorkPending, 0, 0) == 0 &&
                InterlockedCompareExchange(&g_ScanKick, 0, 0) == 0 &&
                InterlockedCompareExchange(&g_QueueDepth, 0, 0) == 0) {
                /* High-resolution closed-loop GMU busy-cycle pacing for Task Manager Node 0:
                 *   1. Never sleep while another Node 0 item is already queued (g_QueueDepth > 0)
                 *      so concurrent D3D11/DWM/browser submissions cannot back up behind telemetry.
                 *   2. Cap each pacing slice at 3000 us and coalesce <400 us slivers.
                 *   3. Use EX_TIMER_HIGH_RESOLUTION and strictly debit any timer oversleep
                 *      (actualUs > remUs) via HwDebitPidBusyUs() so DXGK Node 0 utilization
                 *      tracks real GMU busyCycles 1:1 instead of inflating on coarse timer ticks. */
                LARGE_INTEGER freq = { 0 };
                LARGE_INTEGER now = KeQueryPerformanceCounter(&freq);
                ULONG budgetUs = HwTakePidBusyUs(it->OwnerPid, it->IsCritical, 3000u);
                if (budgetUs > 0u && freq.QuadPart > 0) {
                    LONGLONG activeStart = (g_PerfLastDoneQpc > it->SubmitQpc.QuadPart)
                        ? g_PerfLastDoneQpc : it->SubmitQpc.QuadPart;
                    ULONGLONG countedUs = (now.QuadPart > activeStart)
                        ? (((ULONGLONG)(now.QuadPart - activeStart) * 1000000ULL) / (ULONGLONG)freq.QuadPart)
                        : 0ULL;
                    if ((ULONGLONG)budgetUs > countedUs) {
                        ULONGLONG remUs = (ULONGLONG)budgetUs - countedUs;
                        if (remUs < 400ULL) {
                            HwRefundPidBusyUs(it->OwnerPid, (ULONG)remUs);
                        } else {
                            BOOLEAN canWait = FALSE;
                            KeAcquireSpinLock(&g_QueueLock, &irql);
                            if (InterlockedCompareExchange(&g_RealWorkPending, 0, 0) == 0 &&
                                InterlockedCompareExchange(&g_ScanKick, 0, 0) == 0 &&
                                InterlockedCompareExchange(&g_QueueDepth, 0, 0) == 0) {
                                KeResetEvent(&g_PerfWake);
                                canWait = TRUE;
                            }
                            KeReleaseSpinLock(&g_QueueLock, irql);
                            if (canWait) {
                                LARGE_INTEGER waitStart = KeQueryPerformanceCounter(NULL);
                                if (g_PerfTimer != NULL) {
                                    EXT_SET_PARAMETERS tp;
                                    ExInitializeSetTimerParameters(&tp);
                                    tp.NoWakeTolerance = 0;
                                    KeResetEvent(&g_PerfTimerEvent);
                                    ExSetTimer(g_PerfTimer, -((LONGLONG)remUs * 10LL), 0LL, &tp);
                                    PVOID waitObjs[3] = { &g_Stop, &g_PerfWake, &g_PerfTimerEvent };
                                    (void)KeWaitForMultipleObjects(3, waitObjs, WaitAny, Executive, KernelMode, FALSE, NULL, NULL);
                                    (void)ExCancelTimer(g_PerfTimer, NULL);
                                } else {
                                    PVOID waitObjs[2] = { &g_Stop, &g_PerfWake };
                                    LARGE_INTEGER delay;
                                    delay.QuadPart = -((LONGLONG)remUs * 10LL);
                                    (void)KeWaitForMultipleObjects(2, waitObjs, WaitAny, Executive, KernelMode, FALSE, &delay, NULL);
                                }
                                LARGE_INTEGER waitEnd = KeQueryPerformanceCounter(NULL);
                                ULONGLONG actualUs = (waitEnd.QuadPart > waitStart.QuadPart)
                                    ? (((ULONGLONG)(waitEnd.QuadPart - waitStart.QuadPart) * 1000000ULL) / (ULONGLONG)freq.QuadPart)
                                    : 0ULL;
                                if (actualUs + 50ULL < remUs) {
                                    HwRefundPidBusyUs(it->OwnerPid, (ULONG)(remUs - actualUs));
                                } else if (actualUs > remUs + 50ULL) {
                                    ULONGLONG ov = actualUs - remUs;
                                    if (ov > 60000ULL) ov = 60000ULL;
                                    HwDebitPidBusyUs(it->OwnerPid, (ULONG)ov);
                                }
                            } else {
                                HwRefundPidBusyUs(it->OwnerPid, (ULONG)remUs);
                            }
                        }
                    }
                }
                g_PerfLastDoneQpc = KeQueryPerformanceCounter(NULL).QuadPart;
            }
            g_Done(g_DoneCtx, it->NodeOrdinal, it->Fence, FALSE);
            if (it->IsStatic) {
                KeAcquireSpinLock(&g_QueueLock, &irql);
                it->IsStatic = FALSE;
                KeReleaseSpinLock(&g_QueueLock, irql);
            } else {
                ExFreePoolWithTag(it, A740_POOL_TAG);
            }
        }
        if (InterlockedExchange(&g_ScanKick, 0)) {
            DispScanoutWork();
        }
        {
            LONG targetF = InterlockedExchange(&g_FStatePending, -1);
            if (targetF >= 0) {
                (void)HwSetPowerFState((UINT)targetF);
            }
        }
        if (st == STATUS_WAIT_1) {
            break;
        }
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

NTSTATUS EngStart(A740_FENCE_DONE Done, PVOID Ctx)
{
    HANDLE th = NULL;
    NTSTATUS st;

    if (g_Thread != NULL) {
        return STATUS_SUCCESS;
    }
    for (ULONG n = 0; n < A740_NUM_NODES; n++) {
        InitializeListHead(&g_NodeQueues[n]);
        g_NodeHighPrioCount[n] = 0u;
    }
    KeInitializeSpinLock(&g_QueueLock);
    KeInitializeEvent(&g_Kick, SynchronizationEvent, FALSE);
    KeInitializeEvent(&g_Stop, NotificationEvent, FALSE);
    KeInitializeEvent(&g_PerfWake, NotificationEvent, FALSE);
    KeInitializeEvent(&g_PerfTimerEvent, NotificationEvent, FALSE);
    if (g_PerfTimer == NULL) {
        /* EX_TIMER_HIGH_RESOLUTION and EX_TIMER_NO_WAKE are mutually exclusive per WDK
         * ExAllocateTimer documentation (combining both fails with NULL or bugchecks). */
        g_PerfTimer = ExAllocateTimer(EngPerfTimerCb, NULL, EX_TIMER_HIGH_RESOLUTION);
        if (g_PerfTimer == NULL) {
            LogPrint("eng: ExAllocateTimer(EX_TIMER_HIGH_RESOLUTION) failed\n");
        }
    }
    g_Done = Done;
    g_DoneCtx = Ctx;
    g_ScanKick = 0;
    g_FStatePending = -1;
    g_AbortStall = 0;
    g_QueueDepth = 0;
    g_RealWorkPending = 0;
    g_PerfLastDoneQpc = KeQueryPerformanceCounter(NULL).QuadPart;
    RtlZeroMemory(g_PreemptSlots, sizeof(g_PreemptSlots));
    RtlZeroMemory(g_RenderSlots, sizeof(g_RenderSlots));
    KeInitializeEvent(&g_BltStop, NotificationEvent, FALSE);
    g_BltWorkerCount = 0u;
    for (ULONG k = 0u; k < ENG_BLT_HELPERS; k++) {
        HANDLE wth = NULL;
        PKTHREAD wobj = NULL;
        g_BltWorkers[k] = NULL;
        KeInitializeEvent(&g_BltKick[k], SynchronizationEvent, FALSE);
        KeInitializeEvent(&g_BltDone[k], SynchronizationEvent, FALSE);
        if (!NT_SUCCESS(PsCreateSystemThread(&wth, THREAD_ALL_ACCESS, NULL, NULL, NULL,
                                             EngBltWorkerThread, (PVOID)(ULONG_PTR)k))) {
            break;
        }
        if (NT_SUCCESS(ObReferenceObjectByHandle(wth, SYNCHRONIZE, *PsThreadType, KernelMode,
                                                 (PVOID *)&wobj, NULL))) {
            g_BltWorkers[k] = wobj;
            g_BltWorkerCount = k + 1u;
        }
        ZwClose(wth);
        if (g_BltWorkers[k] == NULL) {
            break;
        }
    }
    st = PsCreateSystemThread(&th, THREAD_ALL_ACCESS, NULL, NULL, NULL, EngThread, NULL);
    if (!NT_SUCCESS(st)) {
        KeSetEvent(&g_BltStop, IO_NO_INCREMENT, FALSE);
        for (ULONG k = 0u; k < g_BltWorkerCount; k++) {
            if (g_BltWorkers[k] != NULL) {
                KeWaitForSingleObject(g_BltWorkers[k], Executive, KernelMode, FALSE, NULL);
                ObDereferenceObject(g_BltWorkers[k]);
                g_BltWorkers[k] = NULL;
            }
        }
        g_BltWorkerCount = 0u;
        if (g_PerfTimer != NULL) {
            ExDeleteTimer(g_PerfTimer, TRUE, TRUE, NULL);
            g_PerfTimer = NULL;
        }
        return st;
    }
    st = ObReferenceObjectByHandle(th, SYNCHRONIZE, *PsThreadType, KernelMode, (PVOID *)&g_Thread, NULL);
    ZwClose(th);
    if (!NT_SUCCESS(st)) {
        g_Thread = NULL;
    }
    return st;
}

VOID EngStop(VOID)
{
    if (g_Thread == NULL) {
        return;
    }
    InterlockedExchange(&g_AbortStall, 1);
    KeSetEvent(&g_PerfWake, IO_NO_INCREMENT, FALSE);
    KeSetEvent(&g_Stop, IO_NO_INCREMENT, FALSE);
    KeWaitForSingleObject(g_Thread, Executive, KernelMode, FALSE, NULL);
    ObDereferenceObject(g_Thread);
    g_Thread = NULL;
    /* EngThread has exited so no further Blt jobs can be dispatched; now stop Blt helpers cleanly. */
    KeSetEvent(&g_BltStop, IO_NO_INCREMENT, FALSE);
    for (ULONG k = 0u; k < g_BltWorkerCount; k++) {
        if (g_BltWorkers[k] != NULL) {
            KeWaitForSingleObject(g_BltWorkers[k], Executive, KernelMode, FALSE, NULL);
            ObDereferenceObject(g_BltWorkers[k]);
            g_BltWorkers[k] = NULL;
        }
    }
    g_BltWorkerCount = 0u;
    if (g_PerfTimer != NULL) {
        ExDeleteTimer(g_PerfTimer, TRUE, TRUE, NULL);
        g_PerfTimer = NULL;
    }
    for (ULONG n = 0; n < A740_NUM_NODES; n++) {
        while (!IsListEmpty(&g_NodeQueues[n])) {
            ENG_ITEM *it = CONTAINING_RECORD(RemoveHeadList(&g_NodeQueues[n]), ENG_ITEM, Link);
            if (it->IsStatic) {
                it->IsStatic = FALSE;
            } else {
                ExFreePoolWithTag(it, A740_POOL_TAG);
            }
        }
        g_NodeHighPrioCount[n] = 0u;
    }
    g_QueueDepth = 0;
    g_RealWorkPending = 0;
    g_AbortStall = 0;
    g_FStatePending = -1;
}

NTSTATUS EngSubmitNodePrioEx(ULONG NodeOrdinal, const VOID *Cmds, ULONG Bytes, ULONG Fence,
                             BOOLEAN IsPaging, ULONG Prio, ULONG OwnerPid, BOOLEAN IsCritical)
{
    ENG_ITEM *it = NULL;
    KIRQL irql;
    ULONG node = (NodeOrdinal < A740_NUM_NODES) ? NodeOrdinal : 0u;
    ULONG ring = A740SchedClampPrio(IsPaging ? 0u : Prio);
    BOOLEAN isRealWork = (BOOLEAN)(IsPaging || Bytes != 0u || ring == 0u);
    ULONG hwFence = (!IsPaging && Bytes == 0u)
        ? (OwnerPid ? HwLastSubmittedFenceForPid(OwnerPid) : HwRingLastSubmittedFence(ring))
        : 0u;
    LARGE_INTEGER subQpc = KeQueryPerformanceCounter(NULL);

    if (g_Thread == NULL) {
        return STATUS_DEVICE_NOT_READY;
    }
    if (isRealWork) {
        InterlockedExchange(&g_AbortStall, 1);
    }
    if (Bytes == 0u) {
        KeAcquireSpinLock(&g_QueueLock, &irql);
        for (ULONG i = 0; i < RTL_NUMBER_OF(g_RenderSlots); i++) {
            if (!g_RenderSlots[i].IsStatic) {
                it = &g_RenderSlots[i];
                it->IsStatic = TRUE;
                break;
            }
        }
        if (it != NULL) {
            it->SubmitQpc = subQpc;
            it->NodeOrdinal = node;
            it->Fence = Fence;
            it->HwFence = hwFence;
            it->OwnerPid = OwnerPid;
            it->Bytes = 0u;
            it->Prio = ring;
            it->IsPaging = IsPaging;
            it->IsPreempt = FALSE;
            it->IsCritical = IsCritical;
            InsertTailList(&g_NodeQueues[node], &it->Link);
            if (ring == 0u) {
                g_NodeHighPrioCount[node]++;
            }
            InterlockedIncrement(&g_QueueDepth);
            if (isRealWork) {
                InterlockedIncrement(&g_RealWorkPending);
                KeSetEvent(&g_PerfWake, IO_NO_INCREMENT, FALSE);
            }
            KeReleaseSpinLock(&g_QueueLock, irql);
            KeSetEvent(&g_Kick, IO_NO_INCREMENT, FALSE);
            return STATUS_SUCCESS;
        }
        KeReleaseSpinLock(&g_QueueLock, irql);
    }
    it = (ENG_ITEM *)ExAllocatePool2(POOL_FLAG_NON_PAGED,
                                     FIELD_OFFSET(ENG_ITEM, Cmds) + (SIZE_T)Bytes + 1u,
                                     A740_POOL_TAG);
    if (it == NULL) {
        return STATUS_NO_MEMORY;
    }
    it->SubmitQpc = subQpc;
    it->NodeOrdinal = node;
    it->Fence = Fence;
    it->HwFence = hwFence;
    it->OwnerPid = OwnerPid;
    it->Bytes = Bytes;
    it->Prio = ring;
    it->IsPaging = IsPaging;
    it->IsPreempt = FALSE;
    it->IsStatic = FALSE;
    it->IsCritical = IsCritical;
    if (Bytes != 0u && Cmds != NULL) {
        RtlCopyMemory(it->Cmds, Cmds, Bytes);
    }
    KeAcquireSpinLock(&g_QueueLock, &irql);
    InsertTailList(&g_NodeQueues[node], &it->Link);
    if (ring == 0u) {
        g_NodeHighPrioCount[node]++;
    }
    InterlockedIncrement(&g_QueueDepth);
    if (isRealWork) {
        InterlockedIncrement(&g_RealWorkPending);
        KeSetEvent(&g_PerfWake, IO_NO_INCREMENT, FALSE);
    }
    KeReleaseSpinLock(&g_QueueLock, irql);
    KeSetEvent(&g_Kick, IO_NO_INCREMENT, FALSE);
    return STATUS_SUCCESS;
}

NTSTATUS EngSubmitNodePrio(ULONG NodeOrdinal, const VOID *Cmds, ULONG Bytes, ULONG Fence, BOOLEAN IsPaging, ULONG Prio)
{
    return EngSubmitNodePrioEx(NodeOrdinal, Cmds, Bytes, Fence, IsPaging, Prio, 0u, FALSE);
}

NTSTATUS EngSubmit(const VOID *Cmds, ULONG Bytes, ULONG Fence, BOOLEAN IsPaging)
{
    return EngSubmitNodePrio(IsPaging ? A740_NODE_PAGING : A740_NODE_3D, Cmds, Bytes, Fence, IsPaging, IsPaging ? 0u : 2u);
}

NTSTATUS EngPreemptNode(ULONG NodeOrdinal, ULONG PreemptFence)
{
    ENG_ITEM *it = NULL;
    KIRQL irql;
    ULONG node = (NodeOrdinal < A740_NUM_NODES) ? NodeOrdinal : 0u;
    LIST_ENTRY toFree;

    if (g_Thread == NULL) {
        return STATUS_DEVICE_NOT_READY;
    }
    InitializeListHead(&toFree);
    InterlockedExchange(&g_AbortStall, 1);
    KeAcquireSpinLock(&g_QueueLock, &irql);
    for (ULONG i = 0; i < RTL_NUMBER_OF(g_PreemptSlots); i++) {
        if (!g_PreemptSlots[i].IsStatic) {
            it = &g_PreemptSlots[i];
            it->IsStatic = TRUE;
            break;
        }
    }
    if (it != NULL) {
        /* WDDM preemption cancels all unstarted DMA packets on this node prior to
         * signaling DXGK_INTERRUPT_DMA_PREEMPTED(LastCompletedFenceId). Leaving
         * older queued packets behind would later report DMA_COMPLETED for fences
         * dxgmms2 already preempted/re-submitted -> BugCheck 0x119(1). */
        PurgeNodeNonPreemptLocked(node, &toFree);
        it->NodeOrdinal = node;
        it->Fence = PreemptFence;
        it->Bytes = 0;
        it->Prio = 0u;
        it->IsPaging = TRUE;
        it->IsPreempt = TRUE;
        InsertTailList(&g_NodeQueues[node], &it->Link);
        g_NodeHighPrioCount[node]++;
        InterlockedIncrement(&g_QueueDepth);
        InterlockedIncrement(&g_RealWorkPending);
        KeSetEvent(&g_PerfWake, IO_NO_INCREMENT, FALSE);
        KeReleaseSpinLock(&g_QueueLock, irql);
        FreePurgedList(&toFree);
        KeSetEvent(&g_Kick, IO_NO_INCREMENT, FALSE);
        return STATUS_SUCCESS;
    }
    KeReleaseSpinLock(&g_QueueLock, irql);

    it = (ENG_ITEM *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*it), A740_POOL_TAG);
    if (it == NULL) {
        return STATUS_NO_MEMORY;
    }
    it->NodeOrdinal = node;
    it->Fence = PreemptFence;
    it->Bytes = 0;
    it->Prio = 0u;
    it->IsPaging = TRUE;
    it->IsPreempt = TRUE;
    it->IsStatic = FALSE;
    KeAcquireSpinLock(&g_QueueLock, &irql);
    PurgeNodeNonPreemptLocked(node, &toFree);
    InsertTailList(&g_NodeQueues[node], &it->Link);
    g_NodeHighPrioCount[node]++;
    InterlockedIncrement(&g_QueueDepth);
    InterlockedIncrement(&g_RealWorkPending);
    KeSetEvent(&g_PerfWake, IO_NO_INCREMENT, FALSE);
    KeReleaseSpinLock(&g_QueueLock, irql);
    FreePurgedList(&toFree);
    KeSetEvent(&g_Kick, IO_NO_INCREMENT, FALSE);
    return STATUS_SUCCESS;
}

VOID EngPurgeNode(ULONG NodeOrdinal)
{
    KIRQL irql;
    LIST_ENTRY toFree;

    if (g_Thread == NULL) {
        return;
    }
    InitializeListHead(&toFree);
    InterlockedExchange(&g_AbortStall, 1);
    KeAcquireSpinLock(&g_QueueLock, &irql);
    if (NodeOrdinal < A740_NUM_NODES) {
        PurgeNodeNonPreemptLocked(NodeOrdinal, &toFree);
    } else {
        for (ULONG n = 0; n < A740_NUM_NODES; n++) {
            PurgeNodeNonPreemptLocked(n, &toFree);
        }
    }
    KeReleaseSpinLock(&g_QueueLock, irql);
    FreePurgedList(&toFree);
}

VOID EngKickScanout(VOID)
{
    if (g_Thread != NULL) {
        InterlockedExchange(&g_ScanKick, 1);
        KeSetEvent(&g_PerfWake, IO_NO_INCREMENT, FALSE);
        KeSetEvent(&g_Kick, IO_NO_INCREMENT, FALSE);
    }
}

VOID EngNotifyFState(UINT FState)
{
    if (g_Thread != NULL) {
        InterlockedExchange(&g_FStatePending, (LONG)FState);
        KeSetEvent(&g_Kick, IO_NO_INCREMENT, FALSE);
    }
}
