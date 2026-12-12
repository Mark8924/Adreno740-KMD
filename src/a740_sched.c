/*
 * a740_sched.c - Adreno 740 Multi-Priority Ring Scheduler, Preemption & DPU1 MPO Validation
 */
#include "a740_sched.h"

uint32_t A740SchedClampPrio(uint32_t prio)
{
    return (prio < A740_NR_RINGS) ? prio : (A740_NR_RINGS - 1u);
}

void A740SchedInit(A740_SCHED_STATE *s)
{
    uint32_t i;
    if (!s) return;
    for (i = 0; i < A740_NR_RINGS; i++) {
        s->rings[i].ring_id = i;
        s->rings[i].submitted_fence = 0u;
        s->rings[i].completed_fence = 0u;
        s->rings[i].pending_count = 0u;
        s->rings[i].preempt_out_count = 0u;
        s->rings[i].preempt_in_count = 0u;
        s->rings[i].submit_total = 0ULL;
    }
    s->cur_ring = 0u;
    s->next_ring = 0u;
    s->preempt_state = A740_PREEMPT_NONE;
    s->preempt_total = 0u;
    s->preempt_faults = 0u;
    s->active_fstate = 0u;
    s->ifpc_transitions = 0u;
}

void A740PreemptRecordInit(A740_PREEMPT_RECORD *rec,
                           uint64_t rbase_iova,
                           uint64_t rptr_iova,
                           uint64_t bv_rptr_iova,
                           uint64_t save_data_iova)
{
    (void)save_data_iova;
    if (!rec) return;
    rec->magic = A740_PREEMPT_MAGIC;
    rec->info = 0u;
    rec->err_no = 0u;
    rec->data = 0u;
    rec->cntl = A740_RB_CNTL_DEFAULT; /* Exact mainline a6xx_preempt_hw_init: MSM_GPU_RB_CNTL_DEFAULT */
    rec->rptr = 0u;
    rec->wptr = 0u;
    rec->_pad0 = 0u;
    rec->rptr_addr = rptr_iova;
    rec->rbase = rbase_iova;
    rec->counter = 0ULL;
    rec->bv_rptr_addr = bv_rptr_iova;
}

void A740PreemptSmmuInfoInit(A740_CP_SMMU_INFO *info,
                             uint64_t ttbr0_pa,
                             uint32_t context_idr)
{
    if (!info) return;
    info->magic = A740_SMMU_INFO_MAGIC;
    info->_pad4 = 0u;
    info->ttbr0 = ttbr0_pa;
    info->asid = 0xDECAFBADu;
    info->context_idr = context_idr;
    info->context_bank = 0u;
}

/* Exact mainline a6xx_preempt.c: preempt_prepare_postamble() (11 dwords) */
uint32_t A740BuildPreemptPostamble(uint32_t *out_dw, uint32_t cap_dw)
{
    uint32_t n = 0u;
    if (!out_dw || cap_dw < 11u) return 0u;
    out_dw[n++] = A740Pm4Type7(A740_CP_REG_RMW, 3u);
    out_dw[n++] = REG_A7XX_RBBM_PERFCTR_SRAM_INIT_CMD;
    out_dw[n++] = 0u;
    out_dw[n++] = 1u;
    out_dw[n++] = A740Pm4Type7(A740_CP_WAIT_REG_MEM, 6u);
    out_dw[n++] = 0x3u; /* WRITE_EQ, register poll */
    out_dw[n++] = REG_A7XX_RBBM_PERFCTR_SRAM_INIT_STATUS;
    out_dw[n++] = 0u;
    out_dw[n++] = 1u;
    out_dw[n++] = 1u;
    out_dw[n++] = 0u;
    return n;
}

/* Exact mainline a6xx_gpu.c: a6xx_emit_set_pseudo_reg() (17 dwords) */
uint32_t A740EmitSetPseudoReg(uint32_t *out_dw,
                              uint32_t cap_dw,
                              uint64_t preempt_rec_iova,
                              uint64_t postamble_iova,
                              uint32_t postamble_dwords)
{
    uint32_t n = 0u;
    if (!out_dw || cap_dw < 17u) return 0u;
    out_dw[n++] = A740Pm4Type7(A740_CP_SET_PSEUDO_REG, 12u);
    out_dw[n++] = A740_PSEUDO_SMMU_INFO;
    out_dw[n++] = 0u;
    out_dw[n++] = 0u;
    out_dw[n++] = A740_PSEUDO_NON_SECURE_SAVE_ADDR;
    out_dw[n++] = (uint32_t)preempt_rec_iova;
    out_dw[n++] = (uint32_t)(preempt_rec_iova >> 32);
    out_dw[n++] = A740_PSEUDO_NON_PRIV_SAVE_ADDR;
    out_dw[n++] = 0u;
    out_dw[n++] = 0u;
    out_dw[n++] = A740_PSEUDO_COUNTER;
    out_dw[n++] = 0u;
    out_dw[n++] = 0u;

    out_dw[n++] = A740Pm4Type7(A740_CP_SET_AMBLE, 3u);
    out_dw[n++] = (uint32_t)postamble_iova;
    out_dw[n++] = (uint32_t)(postamble_iova >> 32);
    out_dw[n++] = (postamble_dwords & 0xFFFFFu) | A740_AMBLE_TYPE_KMD;
    return n;
}

void A740SchedOnSubmit(A740_SCHED_STATE *s, uint32_t prio, uint32_t fence)
{
    uint32_t r;
    if (!s) return;
    r = A740SchedClampPrio(prio);
    s->rings[r].submitted_fence = fence;
    s->rings[r].pending_count++;
    s->rings[r].submit_total++;
}

void A740SchedOnComplete(A740_SCHED_STATE *s, uint32_t prio, uint32_t fence)
{
    uint32_t r;
    if (!s) return;
    r = A740SchedClampPrio(prio);
    s->rings[r].completed_fence = fence;
    if (s->rings[r].pending_count > 0u) {
        s->rings[r].pending_count--;
    }
}

uint32_t A740SchedPickNextRing(const A740_SCHED_STATE *s)
{
    uint32_t i;
    if (!s) return 0u;
    for (i = 0; i < A740_NR_RINGS; i++) {
        if (s->rings[i].pending_count > 0u) {
            return i;
        }
    }
    return s->cur_ring;
}

int A740SchedBeginPreempt(A740_SCHED_STATE *s, uint32_t target_ring)
{
    uint32_t r;
    if (!s) return -1;
    r = A740SchedClampPrio(target_ring);
    if (s->preempt_state != A740_PREEMPT_NONE) {
        return 0; /* Preemption already in flight */
    }
    if (r == s->cur_ring) {
        return 0; /* Already on target ring */
    }
    s->next_ring = r;
    s->preempt_state = A740_PREEMPT_TRIGGERED;
    return 1;
}

int A740SchedMarkPending(A740_SCHED_STATE *s)
{
    if (!s || s->preempt_state != A740_PREEMPT_TRIGGERED) {
        return -1;
    }
    s->preempt_state = A740_PREEMPT_PENDING;
    return 0;
}

int A740SchedCompletePreempt(A740_SCHED_STATE *s)
{
    if (!s) return -1;
    if (s->preempt_state != A740_PREEMPT_TRIGGERED &&
        s->preempt_state != A740_PREEMPT_PENDING) {
        return -1;
    }
    if (s->cur_ring < A740_NR_RINGS) {
        s->rings[s->cur_ring].preempt_out_count++;
    }
    s->cur_ring = A740SchedClampPrio(s->next_ring);
    s->rings[s->cur_ring].preempt_in_count++;
    s->preempt_total++;
    s->preempt_state = A740_PREEMPT_NONE;
    return 0;
}

void A740SchedFaultPreempt(A740_SCHED_STATE *s)
{
    if (!s) return;
    s->preempt_state = A740_PREEMPT_FAULTED;
    s->preempt_faults++;
}

int A740PreemptCanSwitchCurRing(int need_progress,
                                uint32_t entry_rptr,
                                uint32_t entry_done,
                                uint32_t cur_rptr,
                                uint32_t cur_wptr,
                                uint32_t cur_done,
                                uint32_t min_dwords,
                                uint32_t ring_mask)
{
    uint32_t cur_r, cur_w, advanced;

    if (!need_progress) {
        return 1;
    }
    if (cur_done != entry_done) {
        return 1;
    }
    cur_r = cur_rptr & ring_mask;
    cur_w = cur_wptr & ring_mask;
    if (cur_r == cur_w) {
        return 1;
    }
    advanced = (cur_r - (entry_rptr & ring_mask)) & ring_mask;
    return (advanced >= min_dwords) ? 1 : 0;
}

int A740PreemptIsBvYieldHazard(const uint32_t *ring_dw,
                               uint32_t br_rptr,
                               uint32_t bv_rptr,
                               uint32_t hw_wptr,
                               uint32_t ring_mask)
{
    uint32_t br, bv, wp, yield_hdr;
    uint32_t bv_ahead, rem, scan, i;

    if (!ring_dw || ring_mask == 0u) {
        return 0;
    }
    br = br_rptr & ring_mask;
    bv = bv_rptr & ring_mask;
    wp = hw_wptr & ring_mask;
    yield_hdr = A740Pm4Type7(A740_CP_CONTEXT_SWITCH_YIELD, 4u);

    if (br == wp) {
        /* BR is parked at hw_wptr; ensure BV has also caught up to hw_wptr if active. */
        if (bv != wp && bv != 0u && ((wp - bv) & ring_mask) <= 64u) {
            return 1;
        }
        return 0;
    }

    /* 1. BV has already stepped ahead of BR across a CP_CONTEXT_SWITCH_YIELD packet:
     *    triggering STOP=1 now lets BR yield & swap CP_RB_BASE while BV fetches from the
     *    new ring at the old offset (CP_OPCODE_ERROR_BV 0x2000). */
    bv_ahead = (bv - br) & ring_mask;
    if (bv_ahead > 0u && bv_ahead <= 64u) {
        for (i = 0u; i < bv_ahead; i++) {
            if (ring_dw[(br + i) & ring_mask] == yield_hdr) {
                return 1;
            }
        }
    }

    /* 2. BR is within 24 dwords approaching a NON-TERMINAL CP_CONTEXT_SWITCH_YIELD
     *    (another submit is already flushed past yield_end != hw_wptr), where an async
     *    STOP=1 can land right between BV and BR crossing YIELD. */
    rem = (wp - br) & ring_mask;
    scan = (rem < 24u) ? rem : 24u;
    for (i = 0u; i < scan; i++) {
        if (ring_dw[(br + i) & ring_mask] == yield_hdr) {
            uint32_t yield_end = (br + i + 5u) & ring_mask;
            if (yield_end != wp) {
                return 1;
            }
        }
    }

    /* 3. BR just exited CP_CONTEXT_SWITCH_YIELD into the first 2 dwords of the next submit's
     *    CP_THREAD_CONTROL(SYNC|BR) header (e.g. br == yield_end while wp > br). */
    for (i = 5u; i <= 7u; i++) {
        if (ring_dw[(br - i) & ring_mask] == yield_hdr) {
            return 1;
        }
    }

    return 0;
}

int A740PreemptIsHwAlreadyOnNextRing(uint64_t hw_rbase,
                                     uint64_t next_rbase,
                                     uint32_t ctx_cntl,
                                     uint32_t rec_err,
                                     uint32_t hw_rptr,
                                     uint32_t hw_wptr,
                                     uint32_t rec_next_rptr,
                                     uint32_t rbbm_status,
                                     uint64_t elapsed_ms,
                                     uint32_t ring_mask)
{
    uint32_t r, w, rec_r;

    if (hw_rbase == 0ULL || hw_rbase != next_rbase) {
        return 0;
    }
    if ((ctx_cntl & A7XX_CP_CTX_SW_CNTL_STOP) == 0u ||
        (ctx_cntl & 0x2u) != 0u || rec_err != 0u) {
        return 0;
    }
    r = hw_rptr & ring_mask;
    w = hw_wptr & ring_mask;
    rec_r = rec_next_rptr & ring_mask;
    /* NEVER clear STOP=0 while GPU is still busy or within the first 2 ms of a switch:
     * A740 SQE prefetches 1-2 dwords on next_ring (advancing CP_RB_RPTR past rec[next]->rptr)
     * BEFORE SMMU_INFO (TTBR0) and BV restore finish. Clearing STOP mid-switch aborts TTBR0/BV
     * restore and triggers CP_OPCODE_ERROR. Require BOTH elapsed_ms >= 2 ms (100x normal 20 us
     * switch) AND GPU completely idle ((rbbm_status & ~1u) == 0u) on next_ring. */
    if (elapsed_ms >= 2ULL && (rbbm_status & ~1u) == 0u && (r != rec_r || r == w)) {
        return 1;
    }
    return 0;
}

void A740IfpcFStateToOpp(uint32_t fstate, uint32_t *out_gpu_lvl, uint32_t *out_bw_lvl, uint64_t *out_freq_hz)
{
    uint32_t gl = 9u, bl = 9u;
    uint64_t hz = 680000000ULL;

    if (fstate == 1u) {
        /* F1: IFPC Light Idle (401 MHz OPP5, BW level 3) */
        gl = 5u; bl = 3u; hz = 401000000ULL;
    } else if (fstate >= 2u) {
        /* F2: Deep Idle / GX Power Collapse (124.8 MHz OPP1, BW level 1) */
        gl = 1u; bl = 1u; hz = 124800000ULL;
    }
    if (out_gpu_lvl) *out_gpu_lvl = gl;
    if (out_bw_lvl)  *out_bw_lvl  = bl;
    if (out_freq_hz) *out_freq_hz = hz;
}

/* D3DDDIFORMAT numeric constants (from d3dukmdt.h) so this stays host-testable */
#define A740_D3DFMT_A8R8G8B8   21u
#define A740_D3DFMT_X8R8G8B8   22u
#define A740_D3DFMT_A8B8G8R8   32u
#define A740_D3DFMT_X8B8G8R8   33u
#define A740_D3DFMT_A2B10G10R10 31u
#define A740_D3DFMT_NV12       0x3231564Eu /* MAKEFOURCC('N','V','1','2') */

int A740DpuValidateMpoPlane(int32_t src_w, int32_t src_h,
                            int32_t dst_w, int32_t dst_h,
                            uint32_t rotation,
                            uint32_t d3d_format)
{
    if (src_w <= 0 || src_h <= 0 || dst_w <= 0 || dst_h <= 0) {
        return 0;
    }
    /* SM8550 DPU 9.0 max SSPP fetch width (dual-SSPP supports up to 8192) */
    if (src_w > 8192 || src_h > 8192 || dst_w > 8192 || dst_h > 8192) {
        return 0;
    }
    /* Only identity rotation (1 == D3DDDI_ROTATION_IDENTITY) on direct scanout pipes */
    if (rotation != 1u) {
        return 0;
    }
    /* QSEED4 scaling range: max 8x upscale, max 4x downscale (0.25x shrink) */
    if ((int64_t)dst_w > (int64_t)src_w * 8 || (int64_t)dst_h > (int64_t)src_h * 8) {
        return 0;
    }
    if ((int64_t)dst_w * 4 < (int64_t)src_w || (int64_t)dst_h * 4 < (int64_t)src_h) {
        return 0;
    }
    switch (d3d_format) {
    case 0u: /* unknown/default X8R8G8B8 */
    case A740_D3DFMT_A8R8G8B8:
    case A740_D3DFMT_X8R8G8B8:
    case A740_D3DFMT_A8B8G8R8:
    case A740_D3DFMT_X8B8G8R8:
    case A740_D3DFMT_A2B10G10R10:
    case A740_D3DFMT_NV12:
        return 1;
    default:
        return 0;
    }
}

/* ===== P4: Per-Process GpuMmu Virtual Address Isolation & CP_SMMU_TABLE_UPDATE ===== */

uint32_t A740Pm4Parity(uint32_t v)
{
    uint32_t x = v ^ (v >> 4) ^ (v >> 8) ^ (v >> 12) ^
                 (v >> 16) ^ (v >> 20) ^ (v >> 24) ^ (v >> 28);
    return (0x9669u >> (x & 0xFu)) & 1u;
}

uint32_t A740Pm4Type7(uint32_t opcode, uint32_t count)
{
    uint32_t op = opcode & 0x7Fu;
    uint32_t cnt = count & 0x7FFFu;
    return 0x70000000u | cnt | (A740Pm4Parity(cnt) << 15) |
           (op << 16) | (A740Pm4Parity(op) << 23);
}

uint64_t A740BuildArm64Pte(uint64_t phys_addr,
                           uint32_t wddm_level,
                           int valid,
                           int zero_pte,
                           int read_only,
                           int no_execute,
                           int cache_coherent)
{
    uint64_t attr;

    if (!valid || zero_pte) {
        return 0ULL;
    }
    if ((phys_addr & A740_PT_PAGE_MASK) != 0ULL || phys_addr >= A740_PA_LIMIT) {
        return 0ULL;
    }
    if (wddm_level > 0u) {
        /* WDDM level 1 (L2) or level 2 (L1 root): ARMv8 next-level table descriptor */
        return (phys_addr & A740_PTE_PA_MASK) | A740_PTE_VALID_TABLE;
    }
    /* WDDM level 0 (ARMv8 L3 leaf 4 KiB page descriptor) */
    if (cache_coherent) {
        attr = read_only ? A740_PTE_ATTR_RO_WB : A740_PTE_ATTR_RW_WB;
    } else {
        attr = read_only ? A740_PTE_ATTR_RO_NC : A740_PTE_ATTR_RW_NC;
    }
    if (!no_execute) {
        attr &= ~A740_PTE_UXN_PXN_MASK;
    }
    return (phys_addr & A740_PTE_PA_MASK) | attr;
}

uint32_t A740EmitSmmuTableUpdate(uint32_t *out_dw,
                                 uint32_t cap_dw,
                                 uint64_t ttbr0_pa,
                                 uint16_t asid,
                                 uint32_t context_bank,
                                 uint64_t fence_va,
                                 uint32_t prev_seqno,
                                 uint64_t memptr_ttbr0_va,
                                 uint32_t ctx_seqno)
{
    uint32_t need = 22u;
    uint32_t n = 0u;
    uint32_t ttbr_lo, ttbr_hi;

    if (!out_dw || ttbr0_pa == 0ULL ||
        (ttbr0_pa & A740_PT_PAGE_MASK) != 0ULL ||
        ttbr0_pa >= A740_PA_LIMIT) {
        return 0u;
    }
    if (fence_va != 0ULL) {
        need += 5u;
    }
    if (memptr_ttbr0_va != 0ULL) {
        need += 6u;
    }
    if (cap_dw < need) {
        return 0u;
    }

    ttbr_lo = (uint32_t)(ttbr0_pa & 0xFFFFFFFFULL);
    ttbr_hi = (uint32_t)((ttbr0_pa >> 32) & 0xFFFFULL);

    /* Mainline a6xx_set_pagetable() for ADRENO_7XX_GEN1 (Adreno 740) */
    if (fence_va != 0ULL) {
        out_dw[n++] = A740Pm4Type7(A740_CP_WAIT_TIMESTAMP, 4u);
        out_dw[n++] = 0u;
        out_dw[n++] = (uint32_t)(fence_va & 0xFFFFFFFFULL);
        out_dw[n++] = (uint32_t)(fence_va >> 32);
        out_dw[n++] = prev_seqno;
    }

    out_dw[n++] = A740Pm4Type7(A740_CP_THREAD_CONTROL, 1u);
    out_dw[n++] = A740_CP_THREAD_SYNC | A740_CP_THREAD_BOTH;

    out_dw[n++] = A740Pm4Type7(A740_CP_RESET_CONTEXT_STATE, 1u);
    out_dw[n++] = A740_CP_RESET_CTX_ALL;

    out_dw[n++] = A740Pm4Type7(A740_CP_THREAD_CONTROL, 1u);
    out_dw[n++] = A740_CP_THREAD_SYNC | A740_CP_THREAD_BOTH;

    out_dw[n++] = A740Pm4Type7(A740_CP_EVENT_WRITE, 1u);
    out_dw[n++] = A740_EVENT_LRZ_FLUSH_INVALIDATE;

    out_dw[n++] = A740Pm4Type7(A740_CP_THREAD_CONTROL, 1u);
    out_dw[n++] = A740_CP_THREAD_SYNC | A740_CP_THREAD_BR;

    /* Mainline a6xx_set_pagetable(): drain all in-flight UCHE/GMEM accesses before switching TTBR0 */
    out_dw[n++] = A740Pm4Type7(A740_CP_WAIT_FOR_IDLE, 0u);

    /* CP_SMMU_TABLE_UPDATE (0x53): TTBR0_LO, TTBR0_HI[15:0] | ASID[31:16], CONTEXTIDR=0, CB */
    out_dw[n++] = A740Pm4Type7(A740_CP_SMMU_TABLE_UPDATE, 4u);
    out_dw[n++] = ttbr_lo;
    out_dw[n++] = ttbr_hi | (((uint32_t)asid) << 16);
    out_dw[n++] = 0u;
    out_dw[n++] = context_bank;

    if (memptr_ttbr0_va != 0ULL) {
        out_dw[n++] = A740Pm4Type7(A740_CP_MEM_WRITE, 5u);
        out_dw[n++] = (uint32_t)(memptr_ttbr0_va & 0xFFFFFFFFULL);
        out_dw[n++] = (uint32_t)(memptr_ttbr0_va >> 32);
        out_dw[n++] = ttbr_lo;
        out_dw[n++] = ttbr_hi | (((uint32_t)asid) << 16);
        out_dw[n++] = ctx_seqno;
    }

    out_dw[n++] = A740Pm4Type7(A740_CP_THREAD_CONTROL, 1u);
    out_dw[n++] = A740_CP_THREAD_SYNC | A740_CP_THREAD_BR;

    out_dw[n++] = A740Pm4Type7(A740_CP_EVENT_WRITE, 1u);
    out_dw[n++] = A740_EVENT_CACHE_INVALIDATE;

    /* Mainline a6xx_set_pagetable(): barrier ME + PFP/SQE so subsequent IB1/IB2 fetches
     * can NEVER prefetch through stale UCHE/SMMU lines from the previous ASID! */
    out_dw[n++] = A740Pm4Type7(A740_CP_WAIT_FOR_IDLE, 0u);
    out_dw[n++] = A740Pm4Type7(A740_CP_WAIT_FOR_ME, 0u);

    return n;
}

void A740AsidPoolInit(A740_ASID_POOL *pool)
{
    uint32_t i;
    if (!pool) return;
    for (i = 0u; i < 4u; i++) {
        pool->bitmap[i] = 0ULL;
    }
    /* Reserve ASIDs 0..15 (0=global, 1=kernel CB0, 2=GMU CB2, 3..15=system reserved) */
    pool->bitmap[0] = 0x0000FFFFULL;
    pool->active_count = 0u;
}

uint16_t A740AsidAlloc(A740_ASID_POOL *pool)
{
    uint32_t asid;
    if (!pool) return 0u;
    for (asid = A740_ASID_MIN; asid <= A740_ASID_MAX; asid++) {
        uint32_t word = asid >> 6;
        uint64_t mask = 1ULL << (asid & 63u);
        if ((pool->bitmap[word] & mask) == 0ULL) {
            pool->bitmap[word] |= mask;
            pool->active_count++;
            return (uint16_t)asid;
        }
    }
    return 0u;
}

void A740AsidFree(A740_ASID_POOL *pool, uint16_t asid)
{
    uint32_t word;
    uint64_t mask;
    if (!pool || asid < A740_ASID_MIN || asid > A740_ASID_MAX) return;
    word = ((uint32_t)asid) >> 6;
    mask = 1ULL << (asid & 63u);
    if ((pool->bitmap[word] & mask) != 0ULL) {
        pool->bitmap[word] &= ~mask;
        if (pool->active_count > 0u) {
            pool->active_count--;
        }
    }
}

void A740VmInit(A740_VM_SPACE *vm, uint16_t asid, uint64_t ttbr0_pa)
{
    uint32_t i;
    if (!vm) return;
    vm->asid = asid;
    vm->reserved0 = 0u;
    vm->tlb_generation = 1u;
    vm->ttbr0_pa = ttbr0_pa;
    vm->range_count = 0u;
    vm->switch_count = 0u;
    vm->mapped_bytes = 0ULL;
    for (i = 0u; i < A740_VM_MAX_RANGES; i++) {
        vm->ranges[i].va = 0ULL;
        vm->ranges[i].pa = 0ULL;
        vm->ranges[i].size = 0ULL;
        vm->ranges[i].flags = 0u;
        vm->ranges[i].valid = 0u;
    }
}

static int a740_vm_find_free_slot(const A740_VM_SPACE *vm)
{
    uint32_t i;
    for (i = 0u; i < A740_VM_MAX_RANGES; i++) {
        if (!vm->ranges[i].valid) {
            return (int)i;
        }
    }
    return -1;
}

int A740VmUnmapRange(A740_VM_SPACE *vm, uint64_t va, uint64_t size)
{
    uint64_t end;
    uint32_t i;

    if (!vm || size == 0ULL || (va & A740_PT_PAGE_MASK) != 0ULL ||
        (size & A740_PT_PAGE_MASK) != 0ULL || va >= A740_VA_LIMIT ||
        size > A740_VA_LIMIT - va) {
        return -1;
    }
    end = va + size;

    for (i = 0u; i < A740_VM_MAX_RANGES; i++) {
        A740_VM_RANGE *r = &vm->ranges[i];
        uint64_t r_end;
        if (!r->valid) continue;
        r_end = r->va + r->size;
        if (r_end <= va || r->va >= end) {
            continue; /* Disjoint */
        }
        if (va <= r->va && end >= r_end) {
            /* Fully covered -> remove */
            vm->mapped_bytes -= r->size;
            r->valid = 0u;
            r->size = 0ULL;
            if (vm->range_count > 0u) vm->range_count--;
        } else if (va <= r->va && end < r_end) {
            /* Trim prefix */
            uint64_t cut = end - r->va;
            r->va = end;
            r->pa += cut;
            r->size -= cut;
            vm->mapped_bytes -= cut;
        } else if (va > r->va && end >= r_end) {
            /* Trim suffix */
            uint64_t cut = r_end - va;
            r->size -= cut;
            vm->mapped_bytes -= cut;
        } else {
            /* Split in middle: keep prefix in r, move suffix to free slot */
            int slot = a740_vm_find_free_slot(vm);
            uint64_t prefix_sz = va - r->va;
            uint64_t suffix_sz = r_end - end;
            uint64_t suffix_off = end - r->va;
            if (slot >= 0) {
                A740_VM_RANGE *tail = &vm->ranges[slot];
                tail->va = end;
                tail->pa = r->pa + suffix_off;
                tail->size = suffix_sz;
                tail->flags = r->flags;
                tail->valid = 1u;
                vm->range_count++;
                r->size = prefix_sz;
                vm->mapped_bytes -= (end - va);
            } else {
                /* Table full: drop suffix cleanly to keep state consistent */
                vm->mapped_bytes -= (r->size - prefix_sz);
                r->size = prefix_sz;
            }
        }
    }
    return 0;
}

int A740VmMapRange(A740_VM_SPACE *vm, uint64_t va, uint64_t pa, uint64_t size, uint32_t flags)
{
    uint32_t i;
    int slot;

    if (!vm || size == 0ULL ||
        (va & A740_PT_PAGE_MASK) != 0ULL ||
        (pa & A740_PT_PAGE_MASK) != 0ULL ||
        (size & A740_PT_PAGE_MASK) != 0ULL ||
        va >= A740_VA_LIMIT || size > A740_VA_LIMIT - va ||
        pa >= A740_PA_LIMIT || size > A740_PA_LIMIT - pa) {
        return -1;
    }

    /* Replace any overlapping mapping first */
    if (A740VmUnmapRange(vm, va, size) != 0) {
        return -1;
    }

    /* Coalesce with immediately preceding or following contiguous range if flags match */
    for (i = 0u; i < A740_VM_MAX_RANGES; i++) {
        A740_VM_RANGE *r = &vm->ranges[i];
        if (!r->valid || r->flags != flags) continue;
        if (r->va + r->size == va && r->pa + r->size == pa) {
            r->size += size;
            vm->mapped_bytes += size;
            return 0;
        }
        if (va + size == r->va && pa + size == r->pa) {
            r->va = va;
            r->pa = pa;
            r->size += size;
            vm->mapped_bytes += size;
            return 0;
        }
    }

    slot = a740_vm_find_free_slot(vm);
    if (slot < 0) {
        return -2;
    }
    vm->ranges[slot].va = va;
    vm->ranges[slot].pa = pa;
    vm->ranges[slot].size = size;
    vm->ranges[slot].flags = flags;
    vm->ranges[slot].valid = 1u;
    vm->range_count++;
    vm->mapped_bytes += size;
    return 0;
}

int A740VmResolveVa(const A740_VM_SPACE *vm, uint64_t va, uint64_t *out_pa, uint32_t *out_flags)
{
    uint32_t i;
    if (!vm || va >= A740_VA_LIMIT) {
        return -1;
    }
    for (i = 0u; i < A740_VM_MAX_RANGES; i++) {
        const A740_VM_RANGE *r = &vm->ranges[i];
        if (!r->valid) continue;
        if (va >= r->va && (va - r->va) < r->size) {
            if (out_pa) {
                *out_pa = r->pa + (va - r->va);
            }
            if (out_flags) {
                *out_flags = r->flags;
            }
            return 0;
        }
    }
    return -1;
}

void A740VmFlushTlb(A740_VM_SPACE *vm)
{
    if (!vm) return;
    vm->tlb_generation++;
    if (vm->tlb_generation == 0u) {
        vm->tlb_generation = 1u;
    }
}

int A740PtWalk3Level(const uint64_t *root_l1,
                     uint64_t gpu_va,
                     A740_PT_PA_TO_PTR pa_to_ptr,
                     void *ctx,
                     uint64_t *out_pa,
                     uint64_t *out_pte)
{
    uint64_t l1e, l2e, l3e;
    const uint64_t *l2, *l3;

    if (!root_l1 || !pa_to_ptr || gpu_va >= A740_VA_LIMIT) {
        return -1;
    }
    l1e = root_l1[A740PtL1Index(gpu_va)];
    if ((l1e & 0x3ULL) != A740_PTE_VALID_TABLE) {
        return -1;
    }
    l2 = pa_to_ptr(l1e & A740_PTE_PA_MASK, ctx);
    if (!l2) {
        return -1;
    }
    l2e = l2[A740PtL2Index(gpu_va)];
    if ((l2e & 0x3ULL) != A740_PTE_VALID_TABLE) {
        return -1;
    }
    l3 = pa_to_ptr(l2e & A740_PTE_PA_MASK, ctx);
    if (!l3) {
        return -1;
    }
    l3e = l3[A740PtL3Index(gpu_va)];
    if ((l3e & 0x3ULL) != 0x3ULL) {
        return -1;
    }
    if (out_pa) {
        *out_pa = (l3e & A740_PTE_PA_MASK) | (gpu_va & A740_PT_PAGE_MASK);
    }
    if (out_pte) {
        *out_pte = l3e;
    }
    return 0;
}

/* Exact Linux mainline arm_smmu_lpae_tcr() + qcom_adreno_smmu_set_ttbr0_cfg() split TCR builder */
uint32_t A740BuildSplitSmmuTcr(uint32_t ias_bits, int coherent_walk)
{
    uint32_t tsz;
    uint32_t sh   = coherent_walk ? 3u : 2u; /* ISH vs OSH */
    uint32_t rgn  = coherent_walk ? 1u : 0u; /* WBWA vs NC */
    uint32_t tcr0, tcr1;

    if (ias_bits < 32u || ias_bits > 48u) {
        ias_bits = 39u;
    }
    tsz = 64u - ias_bits;
    /* TTBR0: TG0=0 (4KB), SH0, ORGN0, IRGN0, EPD0=0, T0SZ */
    tcr0 = (0u << 14) | (sh << 12) | (rgn << 10) | (rgn << 8) | (tsz & 0x3Fu);
    /* TTBR1: TG1=2 (4KB), SH1, ORGN1, IRGN1, EPD1=0, A1=0 (TTBR0 defines ASID), T1SZ */
    tcr1 = ((2u << 14) | (sh << 12) | (rgn << 10) | (rgn << 8) | (tsz & 0x3Fu)) << 16;
    return tcr1 | tcr0;
}

/* Exact Linux mainline a6xx_gpu.c: a6xx_fault_block() + a6xx_uche_fault_block() for A7xx (Adreno 740) */
const char *A740DecodeFaultBlock(uint32_t fsynr1_mid, uint32_t uche_client_pf)
{
    static const char *const uche_clients_a7xx[16] = {
        "BR_VFD", "BR_SP", "BR_VSC", "BR_VPC",
        "BR_HLSQ", "BR_PC", "BR_LRZ", "BR_TP",
        "BV_VFD", "BV_SP", "BV_VSC", "BV_VPC",
        "BV_HLSQ", "BV_PC", "BV_LRZ", "BV_TP",
    };
    static const char *const uche_clients_lpac_a7xx[8] = {
        "-", "LPAC_SP", "-", "-",
        "LPAC_HLSQ", "-", "-", "LPAC_TP",
    };
    uint32_t mid = fsynr1_mid & 0xFFu;
    uint32_t client = uche_client_pf & 0x7Fu;

    if (mid == 0u) return "CP";
    if (mid == 4u) return "CCU";
    if (mid == 5u) return "Flag cache";
    if (mid == 6u) return "CDP Prefetch";
    if (mid == 7u) return "GMU";
    if (mid == 3u) {
        return (client < 16u) ? uche_clients_a7xx[client] : "UCHE";
    }
    if (mid == 8u) {
        return (client < 8u) ? uche_clients_lpac_a7xx[client] : "UCHE_LPAC";
    }
    if (mid == 2u) return "UCHE_LPAC";
    if (mid == 1u) return "UCHE";
    return "UNKNOWN";
}

/* Exact mainline drivers/gpu/drm/msm/msm_gpu_devfreq.c:335 msm_devfreq_active() heuristic:
 * boost 2x when waking from deep idle OR when returning from an idle gap >= polling_ms
 * while clocked below mid-high OPP (< 4, i.e. < 475 MHz) so first 120 Hz UI frames never
 * crawl at 220 MHz waiting for the next 50 ms devfreq polling window. */
int A740DcvsShouldWakeBoost(int gpu_inactive, uint32_t cur_opp_idx,
                            uint64_t idle_gap_ms, uint32_t poll_ms)
{
    if (gpu_inactive != 0) {
        return 1;
    }
    if (cur_opp_idx < 4u && poll_ms > 0u && idle_gap_ms >= (uint64_t)poll_ms) {
        return 1;
    }
    return 0;
}

uint64_t A740DcvsWakeBoostMinHz(uint64_t base_opp_hz, uint64_t min_floor_hz)
{
    uint64_t boosted = base_opp_hz * 2ULL;
    return (boosted >= min_floor_hz) ? boosted : min_floor_hz;
}

uint32_t A740MapHashBucket(uint64_t proc_key, uint64_t user_va, uint32_t bucket_mask)
{
    uint64_t h = (user_va >> 12) ^ ((proc_key >> 4) * 0x9E3779B97F4A7C15ULL);
    h ^= h >> 30;
    h *= 0xBF58476D1CE4E5B9ULL;
    h ^= h >> 27;
    h *= 0x94D049BB133111EBULL;
    h ^= h >> 31;
    return (uint32_t)h & bucket_mask;
}

/* Exact mainline include/soc/qcom/tcs.h BCM_TCS_CMD(commit, valid, vote_x, vote_y) */
uint32_t A740BcmTcsCmd(int commit, int valid, uint32_t vote_x, uint32_t vote_y)
{
    uint32_t vx = (vote_x > A740_BCM_TCS_VOTE_MASK) ? A740_BCM_TCS_VOTE_MASK : vote_x;
    uint32_t vy = (vote_y > A740_BCM_TCS_VOTE_MASK) ? A740_BCM_TCS_VOTE_MASK : vote_y;
    return (commit ? A740_BCM_TCS_COMMIT_BIT : 0u) |
           (valid  ? A740_BCM_TCS_VALID_BIT  : 0u) |
           (vx << A740_BCM_TCS_VOTE_X_SHIFT) | vy;
}

/* Exact mainline a6xx_gmu.c:1700-1707 peak bandwidth -> 14-bit BCM vote conversion */
uint32_t A740BcmComputeVote(uint32_t bw_kbps, uint32_t buswidth,
                            uint32_t bcm_unit, uint16_t bcm_width)
{
    uint64_t peak;
    if (bw_kbps == 0u || buswidth == 0u || bcm_unit == 0u || bcm_width == 0u) {
        return 0u;
    }
    peak = ((uint64_t)bw_kbps * (uint64_t)bcm_width) / (uint64_t)buswidth;
    peak = (peak * 1000ULL) / (uint64_t)bcm_unit;
    if (peak < 1ULL) {
        peak = 1ULL;
    } else if (peak > (uint64_t)A740_BCM_TCS_VOTE_MASK) {
        peak = (uint64_t)A740_BCM_TCS_VOTE_MASK;
    }
    return (uint32_t)peak;
}

/* Exact mainline a6xx_gmu.c:1667-1714 + a7xx_catalog.c A740 BCMs (SH0=16, MC0=4, ACV fixed):
 * On A7xx GMU, SH0 and MC0 MUST vote on BOTH vote_x (AB, [27:14]) and vote_y (IB, [13:0]);
 * ACV is fixed and votes perfmode=BIT(3) ONLY when bw_kbps >= 16500000. */
void A740BuildDdrBwEntry(uint32_t bw_kbps,
                         uint32_t sh0_unit, uint16_t sh0_width, uint8_t sh0_vcd,
                         uint32_t mc0_unit, uint16_t mc0_width, uint8_t mc0_vcd,
                         uint8_t acv_vcd,
                         uint32_t out_cmds[3])
{
    int commit0 = (sh0_vcd != mc0_vcd) ? 1 : 0;
    int commit1 = (mc0_vcd != acv_vcd) ? 1 : 0;
    int commit2 = 1; /* last BCM always commits */

    if (bw_kbps == 0u) {
        out_cmds[0] = A740BcmTcsCmd(commit0, 0, 0u, 0u);
        out_cmds[1] = A740BcmTcsCmd(commit1, 0, 0u, 0u);
        out_cmds[2] = A740BcmTcsCmd(commit2, 0, 0u, 0u);
        return;
    }
    {
        uint32_t v_sh0 = A740BcmComputeVote(bw_kbps, 16u, sh0_unit, sh0_width);
        uint32_t v_mc0 = A740BcmComputeVote(bw_kbps,  4u, mc0_unit, mc0_width);
        uint32_t perf  = (bw_kbps >= A740_SM8550_ACV_PERFMODE_BW_KBPS) ? A740_SM8550_ACV_PERFMODE_BIT : 0u;
        out_cmds[0] = A740BcmTcsCmd(commit0, 1, v_sh0, v_sh0);
        out_cmds[1] = A740BcmTcsCmd(commit1, 1, v_mc0, v_mc0);
        out_cmds[2] = A740BcmTcsCmd(commit2, 1, 0u, perf);
    }
}

/* Exact mainline arch/arm64/boot/dts/qcom/sm8550.dtsi gpu_opp_table qcom,opp-acd-level words
 * ordered ascending to match PERF_TBL levels 2..9 (220..680 MHz); level 0 (0 kHz) and level 1
 * (124.8 MHz idle) have ACD disabled, so enable_by_level = 0x000003FC (bits 2..9). */
void A740BuildSm8550AcdPayload(uint32_t out_pay[A740_HFI_ACD_PAYLOAD_DWORDS])
{
    static const uint32_t kSm8550AcdLevels[8] = {
        0xC02F5FFDu, /* PERF_TBL[2] = 220 MHz */
        0xE02D5FFDu, /* PERF_TBL[3] = 295 MHz */
        0xE02B5FFDu, /* PERF_TBL[4] = 348 MHz */
        0xC02A5FFDu, /* PERF_TBL[5] = 401 MHz */
        0xE0285FFDu, /* PERF_TBL[6] = 475 MHz */
        0xE0285FFDu, /* PERF_TBL[7] = 550 MHz */
        0xA82F5FFDu, /* PERF_TBL[8] = 615 MHz */
        0x882E5FFDu, /* PERF_TBL[9] = 680 MHz */
    };
    for (uint32_t i = 0u; i < A740_HFI_ACD_PAYLOAD_DWORDS; i++) {
        out_pay[i] = 0u;
    }
    out_pay[0] = 1u;          /* version = 1 */
    out_pay[1] = 0x000003FCu; /* enable_by_level: bits 2..9 (220..680 MHz) */
    out_pay[2] = 1u;          /* stride = 1 */
    out_pay[3] = 8u;          /* num_levels = 8 */
    for (uint32_t i = 0u; i < 8u; i++) {
        out_pay[4u + i] = kSm8550AcdLevels[i];
    }
}

void A740GpuThermalReset(A740_GPU_THERMAL_STATE *st)
{
    if (!st) return;
    st->prev_peak_mc = 20000;
    st->last_step_ms = 0ULL;
    st->cool_state = 0u;
    st->init = 0u;
    st->trip0_active = 0u;
    st->trip1_active = 0u;
    st->reserved0 = 0u;
}

/* Smooth SM8550 GPU thermal governor (upstream sm8550.dtsi trip0=85C passive, trip1=90C hot):
 *  - Rate-limited to A740_THERMAL_PASSIVE_POLL_MS (100 ms) so GPU wake-boost events cannot
 *    advance cooling state faster than real die thermal inertia.
 *  - Operates on aggregated peak across gpuss-0..7 with a +-0.5C trend deadband so +-0.1C
 *    TSENS2 ADC quantization noise cannot 1-way ratchet cooling straight to 220 MHz at 86C.
 *  - Below trip1 (85C..90C): steps gently up to cool=4 (401 MHz) only when genuinely rising,
 *    holding equilibrium OPP when flat, and stepping cleanly back down below 83C.
 *  - At/above trip1 (>=90C): full thermal safety protection up to cool=7 (220 MHz) even
 *    when steady.
 * Returns 1 if passive thermal monitoring is active, 0 otherwise. */
int A740GpuThermalStep(A740_GPU_THERMAL_STATE *st, int32_t peak_mc,
                       uint64_t now_ms, uint32_t *out_cool_state)
{
    if (!st) {
        if (out_cool_state) *out_cool_state = 0u;
        return 0;
    }

    if (!st->init) {
        st->init = 1u;
        st->prev_peak_mc = peak_mc;
        st->last_step_ms = now_ms;
        if (peak_mc >= A740_GPU_TRIP0_MC) {
            st->trip0_active = 1u;
            st->cool_state = 1u;
        }
        if (peak_mc >= A740_GPU_TRIP1_MC) {
            st->trip1_active = 1u;
        }
        if (out_cool_state) *out_cool_state = st->cool_state;
        return (st->trip0_active || st->cool_state > 0u) ? 1 : 0;
    }

    /* Update trip hysteresis immediately on every tick (cheap, no oscillation),
     * but only step cooling levels once per A740_THERMAL_PASSIVE_POLL_MS! */
    if (!st->trip0_active) {
        if (peak_mc >= A740_GPU_TRIP0_MC) st->trip0_active = 1u;
    } else if (peak_mc < (A740_GPU_TRIP0_MC - A740_GPU_TRIP_HYST_MC)) {
        st->trip0_active = 0u;
    }

    if (!st->trip1_active) {
        if (peak_mc >= A740_GPU_TRIP1_MC) st->trip1_active = 1u;
    } else if (peak_mc < (A740_GPU_TRIP1_MC - A740_GPU_TRIP_HYST_MC)) {
        st->trip1_active = 0u;
    }

    if (now_ms >= st->last_step_ms &&
        (now_ms - st->last_step_ms) < (uint64_t)A740_THERMAL_PASSIVE_POLL_MS) {
        if (out_cool_state) *out_cool_state = st->cool_state;
        return (st->trip0_active || st->cool_state > 0u) ? 1 : 0;
    }

    int32_t delta_mc = peak_mc - st->prev_peak_mc;
    st->prev_peak_mc = peak_mc;
    st->last_step_ms = now_ms;

    uint32_t c = st->cool_state;
    if (st->trip1_active) {
        /* >= 90C hot trip: full safety throttling down to 220 MHz even if flat */
        if (delta_mc >= -A740_GPU_TREND_DEADBAND_MC) {
            if (c < A740_GPU_MAX_COOL_STATE) c++;
        } else {
            if (c > 1u) c--;
        }
    } else if (st->trip0_active) {
        /* 85C..90C passive trip: hold equilibrium OPP when flat, step gently when rising */
        if (c == 0u) {
            c = 1u;
        } else if (delta_mc >= A740_GPU_TREND_DEADBAND_MC) {
            if (c < A740_GPU_TRIP0_MAX_COOL) c++;
        } else if (delta_mc <= -A740_GPU_TREND_DEADBAND_MC) {
            if (c > 1u) c--;
        } else if (c > A740_GPU_TRIP0_MAX_COOL) {
            /* Dropped back below trip1 (< 88C): relax gently toward passive equilibrium */
            c--;
        }
    } else {
        /* Below 83C: step smoothly back down to full 680 MHz */
        if (c > 0u) c--;
    }

    st->cool_state = c;
    if (out_cool_state) *out_cool_state = c;
    return (st->trip0_active || st->cool_state > 0u) ? 1 : 0;
}

uint32_t A740DcvsComputeWaitMs(int hw_ready, int hw_wedged, uint32_t active_fstate,
                               int gpu_inactive, uint32_t gpu_cool_state, int wake_boost_pending)
{
    if (!hw_ready || hw_wedged) {
        /* Never tight-spin on a pending wake boost while hardware is unavailable/wedged. */
        return A740_DCVS_WAIT_INFINITE;
    }
    if (wake_boost_pending != 0) {
        return 0u;
    }
    if (active_fstate != 0u || gpu_inactive != 0) {
        /* If GPU is cooling down from thermal throttling while healthy, check every 500 ms until cool=0;
         * otherwise sleep indefinitely (0 Hz wakeups) until next submission or F0 resume wakes g_DcvsWakeEvent! */
        if (gpu_cool_state > 0u) {
            return A740_DCVS_COOLDOWN_POLL_MS;
        }
        return A740_DCVS_WAIT_INFINITE;
    }
    return A740_DEVFREQ_POLL_MS;
}

uint64_t A740GicPickHealRouter(uint64_t cur_router, uint64_t cur_mpidr)
{
    (void)cur_router;
    (void)cur_mpidr;
    return 0ULL;
}

int A740HangcheckShouldExtend(uint32_t prev_done_fence, uint32_t cur_done_fence,
                              uint32_t prev_rptr, uint32_t cur_rptr,
                              uint64_t prev_ib1_base, uint64_t cur_ib1_base,
                              uint32_t prev_ib1_rem, uint32_t cur_ib1_rem,
                              uint64_t prev_busy_cycles, uint64_t cur_busy_cycles,
                              uint32_t rbbm_status, uint32_t rbbm_int0, uint32_t cp_int,
                              uint32_t retries_used)
{
    if (retries_used >= A740_HANGCHECK_PROGRESS_RETRIES) {
        return 0;
    }
    if (cp_int != 0u || (rbbm_int0 & A740_RBBM_INT_0_FAULT_MASK) != 0u) {
        return 0;
    }
    if (cur_done_fence != prev_done_fence) {
        return 1;
    }
    if (cur_rptr != prev_rptr || cur_ib1_base != prev_ib1_base || cur_ib1_rem != prev_ib1_rem) {
        return 1;
    }
    if ((rbbm_status & A740_RBBM_STATUS_SHADER_ACTIVE_MASK) != 0u &&
        cur_busy_cycles > prev_busy_cycles) {
        return 1;
    }
    return 0;
}
