#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../src/a740_sched.h"
#include "../mdp_scanout.h"

/* Minimal doubly-linked list matching Windows LIST_ENTRY for ASan/UBSan verification */
typedef struct _HLIST {
    struct _HLIST *Flink;
    struct _HLIST *Blink;
} HLIST;

static void hl_init(HLIST *h) { h->Flink = h; h->Blink = h; }
static int  hl_empty(const HLIST *h) { return h->Flink == h; }
static void hl_insert_tail(HLIST *h, HLIST *e) {
    HLIST *b = h->Blink;
    e->Flink = h;
    e->Blink = b;
    b->Flink = e;
    h->Blink = e;
}
static void hl_remove(HLIST *e) {
    HLIST *f = e->Flink;
    HLIST *b = e->Blink;
    b->Flink = f;
    f->Blink = b;
    e->Flink = e->Blink = NULL;
}

#define HRECORD(ptr, type, field) ((type *)((char *)(ptr) - __builtin_offsetof(type, field)))

static void test_dcvs_wake_boost_policy(void) {
    /* Verify responsive 120 Hz DCVS tuning constants */
    assert(A740_DEVFREQ_POLL_MS == 20u);
    assert(A740_INACTIVE_PERIOD_MS == 600u);
    assert(A740_DFSO_UPTHRESHOLD == 28ULL);
    assert(A740_DFSO_DOWNDIFFERENTIAL == 10ULL);
    assert(A740_DCVS_WAKE_BOOST_OPP_IDX == 4u);
    assert(A740_DCVS_WAKE_BOOST_MS == 120u);
    assert(A740_ASID_TABLE_SIZE == 1280u);

    /* Deep idle (gpu_inactive=1) always boosts regardless of OPP or gap */
    assert(A740DcvsShouldWakeBoost(1, 0u, 0ULL, A740_DEVFREQ_POLL_MS) == 1);
    assert(A740DcvsShouldWakeBoost(1, 5u, 0ULL, A740_DEVFREQ_POLL_MS) == 1);
    assert(A740DcvsShouldWakeBoost(1, 9u, 0ULL, A740_DEVFREQ_POLL_MS) == 1);

    /* Active GPU at low OPP (< 4, i.e. 220..401 MHz) after idle gap >= poll_ms (20 ms):
     * e.g., desktop blinking cursor prevented 600ms deep-idle, then user drags Mica window -> BOOST! */
    assert(A740DcvsShouldWakeBoost(0, 0u, 20ULL, A740_DEVFREQ_POLL_MS) == 1);
    assert(A740DcvsShouldWakeBoost(0, 1u, 120ULL, A740_DEVFREQ_POLL_MS) == 1);
    assert(A740DcvsShouldWakeBoost(0, 3u, 25ULL, A740_DEVFREQ_POLL_MS) == 1);

    /* Continuous 120 Hz frames (8 ms gap < 20 ms poll_ms) at low OPP -> NO spurious wake-boost */
    assert(A740DcvsShouldWakeBoost(0, 0u, 8ULL, A740_DEVFREQ_POLL_MS) == 0);
    assert(A740DcvsShouldWakeBoost(0, 2u, 19ULL, A740_DEVFREQ_POLL_MS) == 0);

    /* Already at mid-high OPP (>= 4, >= 475 MHz) -> NO redundant wake-boost */
    assert(A740DcvsShouldWakeBoost(0, 4u, 200ULL, A740_DEVFREQ_POLL_MS) == 0);
    assert(A740DcvsShouldWakeBoost(0, 9u, 200ULL, A740_DEVFREQ_POLL_MS) == 0);

    /* Zero poll_ms guard */
    assert(A740DcvsShouldWakeBoost(0, 0u, 100ULL, 0u) == 0);

    /* 2x boost frequency floor check (OPP4 = 475 MHz floor) */
    assert(A740DcvsWakeBoostMinHz(220000000ULL, 475000000ULL) == 475000000ULL);
    assert(A740DcvsWakeBoostMinHz(295000000ULL, 475000000ULL) == 590000000ULL);
    assert(A740DcvsWakeBoostMinHz(401000000ULL, 475000000ULL) == 802000000ULL);
    assert(A740DcvsWakeBoostMinHz(0ULL, 475000000ULL) == 475000000ULL);

    /* DCVS idle / screen-off zero-wakeup sleep policy */
    assert(A740DcvsComputeWaitMs(1, 0, 0u, 0, 0u, 0) == A740_DEVFREQ_POLL_MS);        /* Active F0 rendering -> 20 ms */
    assert(A740DcvsComputeWaitMs(1, 0, 0u, 1, 0u, 0) == A740_DCVS_WAIT_INFINITE);     /* Idle GPU, cool -> 0 Hz sleep */
    assert(A740DcvsComputeWaitMs(1, 0, 2u, 0, 0u, 0) == A740_DCVS_WAIT_INFINITE);     /* Screen-off F2, cool -> 0 Hz sleep */
    assert(A740DcvsComputeWaitMs(1, 0, 0u, 1, 3u, 0) == A740_DCVS_COOLDOWN_POLL_MS);  /* Idle GPU, still hot -> 500 ms cooldown */
    assert(A740DcvsComputeWaitMs(1, 0, 2u, 1, 2u, 0) == A740_DCVS_COOLDOWN_POLL_MS);  /* F2, still hot -> 500 ms cooldown */
    assert(A740DcvsComputeWaitMs(1, 0, 0u, 1, 0u, 1) == 0u);                          /* Pending wake-boost -> immediate re-tick */
    assert(A740DcvsComputeWaitMs(0, 0, 0u, 0, 3u, 0) == A740_DCVS_WAIT_INFINITE);     /* HW not ready -> 0 Hz sleep */
    assert(A740DcvsComputeWaitMs(1, 1, 0u, 0, 3u, 0) == A740_DCVS_WAIT_INFINITE);     /* HW wedged -> 0 Hz sleep */
    assert(A740DcvsComputeWaitMs(0, 0, 0u, 0, 0u, 1) == A740_DCVS_WAIT_INFINITE);     /* Pending wake-boost while HW not ready -> never tight-spin */
    assert(A740DcvsComputeWaitMs(1, 1, 0u, 0, 0u, 1) == A740_DCVS_WAIT_INFINITE);     /* Pending wake-boost while HW wedged -> never tight-spin */

    printf("[PASS] test_dcvs_wake_boost_policy\n");
}

static void test_map_hash_bucket_distribution(void) {
    const uint32_t buckets = 1024u;
    const uint32_t mask = buckets - 1u;
    uint32_t counts[1024];
    memset(counts, 0, sizeof(counts));

    /* 4096 realistic page-aligned 64KB-strided user VAs across 4 processes */
    for (uint64_t p = 0; p < 4; p++) {
        uint64_t proc = 0xFFFFFA8001000000ULL + p * 0x1000ULL;
        for (uint64_t i = 0; i < 1024; i++) {
            uint64_t va = 0x0000018000000000ULL + i * 0x10000ULL;
            uint32_t b = A740MapHashBucket(proc, va, mask);
            assert(b < buckets);
            counts[b]++;
        }
    }

    uint32_t occupied = 0u, max_chain = 0u;
    for (uint32_t i = 0; i < buckets; i++) {
        if (counts[i] > 0u) occupied++;
        if (counts[i] > max_chain) max_chain = counts[i];
    }
    assert(occupied >= 900u);   /* Strong uniform spread across 1024 buckets */
    assert(max_chain <= 16u);   /* O(1) short chains (expected mean 4.0) */

    /* Same VA in different processes should rarely collide */
    uint32_t diff_cnt = 0u;
    for (uint64_t i = 0; i < 64; i++) {
        uint64_t va = 0x0000020000000000ULL + i * 0x1000ULL;
        uint32_t b1 = A740MapHashBucket(0xFFFFFA8001001000ULL, va, mask);
        uint32_t b2 = A740MapHashBucket(0xFFFFFA8002002000ULL, va, mask);
        if (b1 != b2) diff_cnt++;
    }
    assert(diff_cnt >= 60u);

    printf("[PASS] test_map_hash_bucket_distribution (occupied=%u/1024, max_chain=%u)\n",
           occupied, max_chain);
}

/* Verify BO_OWN multi-list (g_Owns + bo->Owners + dev->OwnedBos) + g_MapHash[1024] invariants */
typedef struct _SIM_DEV { HLIST OwnedBos; } SIM_DEV;
typedef struct _SIM_BO  { uint32_t Handle; int Refs; HLIST Owners; HLIST Maps; } SIM_BO;
typedef struct _SIM_OWN { HLIST Link; HLIST BoLink; HLIST DevLink; SIM_DEV *Dev; SIM_BO *Bo; uint64_t Proc; } SIM_OWN;
typedef struct _SIM_MAP { HLIST Link; HLIST HashLink; SIM_BO *Bo; uint64_t Proc; uint64_t Va; } SIM_MAP;

static void test_bo_own_and_map_hash_lifecycle(void) {
    HLIST g_Owns;
    HLIST g_MapHash[1024];
    hl_init(&g_Owns);
    for (uint32_t i = 0; i < 1024u; i++) hl_init(&g_MapHash[i]);

    SIM_DEV dev1, dev2;
    hl_init(&dev1.OwnedBos);
    hl_init(&dev2.OwnedBos);

    SIM_BO bos[64];
    for (uint32_t i = 0; i < 64u; i++) {
        bos[i].Handle = i + 1u;
        bos[i].Refs = 0;
        hl_init(&bos[i].Owners);
        hl_init(&bos[i].Maps);
    }

    /* OwnAdd on dev1 (all 64) and shared on dev2 (even BOs) + Mmap on every BO */
    for (uint32_t i = 0; i < 64u; i++) {
        SIM_OWN *o1 = (SIM_OWN *)calloc(1, sizeof(*o1));
        assert(o1 != NULL);
        o1->Dev = &dev1; o1->Bo = &bos[i]; o1->Proc = 0x1000ULL;
        hl_insert_tail(&g_Owns, &o1->Link);
        hl_insert_tail(&bos[i].Owners, &o1->BoLink);
        hl_insert_tail(&dev1.OwnedBos, &o1->DevLink);
        bos[i].Refs++;

        if ((i & 1u) == 0u) {
            SIM_OWN *o2 = (SIM_OWN *)calloc(1, sizeof(*o2));
            assert(o2 != NULL);
            o2->Dev = &dev2; o2->Bo = &bos[i]; o2->Proc = 0x2000ULL;
            hl_insert_tail(&g_Owns, &o2->Link);
            hl_insert_tail(&bos[i].Owners, &o2->BoLink);
            hl_insert_tail(&dev2.OwnedBos, &o2->DevLink);
            bos[i].Refs++;
        }

        SIM_MAP *m = (SIM_MAP *)calloc(1, sizeof(*m));
        assert(m != NULL);
        m->Bo = &bos[i]; m->Proc = 0x1000ULL; m->Va = 0x70000000ULL + (uint64_t)i * 0x10000ULL;
        uint32_t b = A740MapHashBucket(m->Proc, m->Va, 1023u);
        hl_insert_tail(&bos[i].Maps, &m->Link);
        hl_insert_tail(&g_MapHash[b], &m->HashLink);
    }

    /* O(1) Munmap lookup for odd BOs */
    for (uint32_t i = 1u; i < 64u; i += 2u) {
        uint64_t va = 0x70000000ULL + (uint64_t)i * 0x10000ULL;
        uint32_t b = A740MapHashBucket(0x1000ULL, va, 1023u);
        SIM_MAP *hit = NULL;
        for (HLIST *e = g_MapHash[b].Flink; e != &g_MapHash[b]; e = e->Flink) {
            SIM_MAP *m = HRECORD(e, SIM_MAP, HashLink);
            if (m->Proc == 0x1000ULL && m->Va == va) {
                hit = m;
                break;
            }
        }
        assert(hit != NULL && hit->Bo == &bos[i]);
        hl_remove(&hit->Link);
        hl_remove(&hit->HashLink);
        free(hit);
        assert(hl_empty(&bos[i].Maps));
    }

    /* O(K) MsmReleaseOwner(dev1): drains dev1.OwnedBos only */
    uint32_t dev1_cnt = 0u;
    while (!hl_empty(&dev1.OwnedBos)) {
        SIM_OWN *o = HRECORD(dev1.OwnedBos.Flink, SIM_OWN, DevLink);
        hl_remove(&o->Link);
        hl_remove(&o->BoLink);
        hl_remove(&o->DevLink);
        o->Bo->Refs--;
        free(o);
        dev1_cnt++;
    }
    assert(dev1_cnt == 64u);
    assert(hl_empty(&dev1.OwnedBos));
    /* Even BOs still have Refs==1 owned by dev2; odd BOs have Refs==0 and empty Owners */
    for (uint32_t i = 0; i < 64u; i++) {
        if ((i & 1u) == 0u) {
            assert(bos[i].Refs == 1 && !hl_empty(&bos[i].Owners));
        } else {
            assert(bos[i].Refs == 0 && hl_empty(&bos[i].Owners));
        }
    }

    /* MsmCleanup drains remaining g_Owns + remaining bo->Maps */
    while (!hl_empty(&g_Owns)) {
        SIM_OWN *o = HRECORD(g_Owns.Flink, SIM_OWN, Link);
        hl_remove(&o->Link);
        hl_remove(&o->BoLink);
        hl_remove(&o->DevLink);
        o->Bo->Refs--;
        free(o);
    }
    assert(hl_empty(&dev2.OwnedBos));
    for (uint32_t i = 0; i < 64u; i++) {
        assert(bos[i].Refs == 0 && hl_empty(&bos[i].Owners));
        while (!hl_empty(&bos[i].Maps)) {
            SIM_MAP *m = HRECORD(bos[i].Maps.Flink, SIM_MAP, Link);
            hl_remove(&m->Link);
            hl_remove(&m->HashLink);
            free(m);
        }
    }
    for (uint32_t b = 0; b < 1024u; b++) {
        assert(hl_empty(&g_MapHash[b]));
    }

    printf("[PASS] test_bo_own_and_map_hash_lifecycle\n");
}

/* Verify Submit() Phase 2b + Phase 3 coalescing with duplicate BOs & concurrent Submit/GEM_CLOSE */
typedef struct {
    int      Refs;
    uint32_t SubmitPins;
    uint32_t LastFence;
    int      Freed;
} SimSubmitBo;

static void test_submit_phase2b_coalesce_edge_cases(void) {
    /* Case 1: Normal hot path (Refs > 1) -> deferredCount == 0 -> Phase 3 skipped entirely! */
    SimSubmitBo a = { .Refs = 1, .SubmitPins = 0, .LastFence = 0, .Freed = 0 };
    SimSubmitBo b = { .Refs = 1, .SubmitPins = 0, .LastFence = 0, .Freed = 0 };
    SimSubmitBo *pinned[4];
    uint32_t pinnedCount = 0u;
    int pinsDropped = 0;

    /* Phase 1 */
    a.Refs++; a.SubmitPins++; pinned[pinnedCount++] = &a;
    b.Refs++; b.SubmitPins++; pinned[pinnedCount++] = &b;

    /* Phase 2b */
    uint32_t deferred = 0u;
    for (uint32_t i = 0; i < pinnedCount; i++) {
        pinned[i]->LastFence = 42u;
        if (pinned[i]->SubmitPins > 0u) pinned[i]->SubmitPins--;
        if (pinned[i]->Refs > 1) pinned[i]->Refs--;
        else pinned[deferred++] = pinned[i];
    }
    pinnedCount = deferred;
    pinsDropped = 1;
    assert(pinnedCount == 0u); /* Phase 3 skipped! */
    assert(a.Refs == 1 && a.SubmitPins == 0u && a.LastFence == 42u);
    assert(b.Refs == 1 && b.SubmitPins == 0u && b.LastFence == 42u);

    /* Case 2: Duplicate BO in submit->bos[] + concurrent GEM_CLOSE + concurrent 2nd Submit! */
    SimSubmitBo dup = { .Refs = 1, .SubmitPins = 0, .LastFence = 0, .Freed = 0 };
    pinnedCount = 0u;
    pinsDropped = 0;
    /* Phase 1: same BO pinned twice */
    dup.Refs++; dup.SubmitPins++; pinned[pinnedCount++] = &dup;
    dup.Refs++; dup.SubmitPins++; pinned[pinnedCount++] = &dup;
    assert(dup.Refs == 3 && dup.SubmitPins == 2u);

    /* Concurrent GEM_CLOSE while HwSubmitPrioEx is running */
    dup.Refs--;
    assert(dup.Refs == 2);

    /* Phase 2b */
    deferred = 0u;
    for (uint32_t i = 0; i < pinnedCount; i++) {
        pinned[i]->LastFence = 99u;
        if (pinned[i]->SubmitPins > 0u) pinned[i]->SubmitPins--;
        if (pinned[i]->Refs > 1) pinned[i]->Refs--;
        else pinned[deferred++] = pinned[i];
    }
    pinnedCount = deferred;
    pinsDropped = 1;
    /* Exactly 1 deferred ref retained; both SubmitPins already dropped; LastFence already stamped! */
    assert(pinnedCount == 1u && pinned[0] == &dup);
    assert(dup.Refs == 1 && dup.SubmitPins == 0u && dup.LastFence == 99u);

    /* Concurrent 2nd Submit pins `dup` between Phase 2b and Phase 3 */
    dup.Refs++; dup.SubmitPins++;
    assert(dup.Refs == 2 && dup.SubmitPins == 1u);

    /* Phase 3 (unpin:) for 1st Submit: MUST NOT decrement 2nd Submit's SubmitPins! */
    for (uint32_t i = 0; i < pinnedCount; i++) {
        if (!pinsDropped && pinned[i]->SubmitPins > 0u) {
            pinned[i]->SubmitPins--;
        }
        if (--pinned[i]->Refs == 0) {
            pinned[i]->Freed = 1;
        }
    }
    assert(dup.Refs == 1 && dup.SubmitPins == 1u && dup.Freed == 0);

    printf("[PASS] test_submit_phase2b_coalesce_edge_cases\n");
}

#include "a740_llcc.h"

typedef struct {
    uint32_t version;
    uint32_t status0;
    uint32_t attr0[32];
    uint32_t attr1[32];
    uint32_t attr2[32];
    uint32_t act_ctrl[32];
    uint32_t act_clear[32];
    uint32_t status[32];
    uint32_t wrsc_en;
    uint32_t wrsc_cache_en;
    int      attr_writes;
    int      act_triggers[32];
    int      act_clears[32];
} MockLlcc;

static uint32_t mock_llcc_rd0(void *c, uint32_t off) {
    MockLlcc *m = (MockLlcc *)c;
    if (off == LLCC_COMMON_STATUS0) return m->status0;
    return 0u;
}
static uint32_t mock_llcc_rdbc(void *c, uint32_t off) {
    MockLlcc *m = (MockLlcc *)c;
    if (off == LLCC_COMMON_HW_INFO) return m->version;
    if (off == LLCC_TRP_WRSC_EN) return m->wrsc_en;
    if (off == LLCC_TRP_WRSC_CACHEABLE_EN) return m->wrsc_cache_en;
    for (uint32_t s = 0; s < 32u; s++) {
        if (off == LLCC_TRP_STATUSn(s)) return m->status[s];
        if (off == LLCC_TRP_ATTR0_CFGn(s)) return m->attr0[s];
        if (off == LLCC_TRP_ATTR1_CFGn(s)) return m->attr1[s];
        if (off == LLCC_TRP_ATTR2_CFGn(s)) return m->attr2[s];
    }
    return 0u;
}
static uint32_t mock_llcc_rdand(void *c, uint32_t off) {
    return mock_llcc_rdbc(c, off);
}
static void mock_llcc_wrbc(void *c, uint32_t off, uint32_t val) {
    MockLlcc *m = (MockLlcc *)c;
    if (off == LLCC_TRP_WRSC_EN) { m->wrsc_en = val; m->attr_writes++; return; }
    if (off == LLCC_TRP_WRSC_CACHEABLE_EN) { m->wrsc_cache_en = val; m->attr_writes++; return; }
    for (uint32_t s = 0; s < 32u; s++) {
        if (off == LLCC_TRP_ATTR0_CFGn(s)) { m->attr0[s] = val; m->attr_writes++; return; }
        if (off == LLCC_TRP_ATTR1_CFGn(s)) { m->attr1[s] = val; m->attr_writes++; return; }
        if (off == LLCC_TRP_ATTR2_CFGn(s)) { m->attr2[s] = val; m->attr_writes++; return; }
        if (off == LLCC_TRP_ACT_CTRLn(s)) {
            m->act_ctrl[s] = val;
            if ((val & LLCC_ACT_CTRL_ACT_TRIG) && (val & LLCC_ACT_CTRL_OPCODE_ACTIVATE)) {
                m->act_triggers[s]++;
                m->status[s] = LLCC_STATUS_ACT_COMPLETE | 1u; /* active, DEACTIVATE cleared */
            }
            return;
        }
        if (off == LLCC_TRP_ACT_CLEARn(s)) {
            m->act_clear[s] = val;
            if (val & LLCC_ACT_CLEAR) {
                m->act_clears[s]++;
                m->status[s] &= ~LLCC_STATUS_ACT_COMPLETE;
            }
            return;
        }
    }
}

static void test_sm8550_llcc_activation(void) {
    /* Verify exact mainline a7xx_llc_activate GBIF_SCACHE constants */
    assert(A740LlcGbifCntl0(SM8550_LLCC_SLICE_GPU) == 0x00002500u);
    assert(A740LlcGbifCntl1(SM8550_LLCC_SLICE_GPU) == 0x1294A529u);

    /* Case 1: XBL pre-programmed ATTRs (must NOT write ATTR registers, must activate slices 9 & 11) */
    MockLlcc m1;
    memset(&m1, 0, sizeof(m1));
    m1.version = 0x04010000u;
    m1.status0 = (4u << LLCC_LB_CNT_SHIFT);
    m1.attr1[9] = 0x30600010u; m1.attr2[9] = 0x00FFFFFFu; m1.status[9] = LLCC_STATUS_DEACTIVATE;
    m1.attr1[11] = 0x08000018u; m1.attr2[11] = 0x00FFFFFFu; m1.status[11] = LLCC_STATUS_DEACTIVATE;
    A740_LLCC_OPS ops1 = { &m1, mock_llcc_rd0, mock_llcc_rdbc, mock_llcc_wrbc, mock_llcc_rdand, NULL };
    A740_LLCC_STATE st1;
    memset(&st1, 0, sizeof(st1));
    assert(A740LlcInitAndActivate(&ops1, &st1) == 1);
    assert(st1.NumBanks == 4u && st1.GpuProgrammed == 0 && st1.HtwProgrammed == 0);
    assert(st1.GpuActive == 1 && st1.HtwActive == 1);
    assert(m1.attr_writes == 0);
    assert(m1.act_triggers[9] == 1 && m1.act_clears[9] == 1);
    assert(m1.act_triggers[11] == 1 && m1.act_clears[11] == 1);

    /* Case 2: Uninitialized SCT (ATTR1/2 == 0) -> programs exact SM8550 3096 KiB / 512 KiB config */
    MockLlcc m2;
    memset(&m2, 0, sizeof(m2));
    m2.version = 0x04010000u;
    m2.status0 = (4u << LLCC_LB_CNT_SHIFT);
    m2.status[9] = LLCC_STATUS_DEACTIVATE;
    m2.status[11] = LLCC_STATUS_DEACTIVATE;
    A740_LLCC_OPS ops2 = { &m2, mock_llcc_rd0, mock_llcc_rdbc, mock_llcc_wrbc, mock_llcc_rdand, NULL };
    A740_LLCC_STATE st2;
    memset(&st2, 0, sizeof(st2));
    assert(A740LlcInitAndActivate(&ops2, &st2) == 1);
    assert(st2.GpuProgrammed == 1 && st2.HtwProgrammed == 1);
    assert(m2.attr1[9] == 0x30600010u && m2.attr2[9] == 0x00FFFFFFu);
    assert(m2.attr1[11] == 0x08000018u && m2.attr2[11] == 0x00FFFFFFu);
    assert((m2.wrsc_en & (1u << 9)) != 0u && (m2.wrsc_cache_en & (1u << 9)) != 0u);
    assert((m2.wrsc_en & (1u << 11)) == 0u);

    /* Case 3: Dead/unclocked 0xFFFFFFFF MMIO -> safe bailout with zero writes */
    MockLlcc m3;
    memset(&m3, 0, sizeof(m3));
    m3.version = 0xFFFFFFFFu;
    m3.status0 = 0xFFFFFFFFu;
    A740_LLCC_OPS ops3 = { &m3, mock_llcc_rd0, mock_llcc_rdbc, mock_llcc_wrbc, mock_llcc_rdand, NULL };
    A740_LLCC_STATE st3;
    memset(&st3, 0, sizeof(st3));
    assert(A740LlcInitAndActivate(&ops3, &st3) == 0);
    assert(m3.attr_writes == 0 && m3.act_triggers[9] == 0);

    printf("[PASS] test_sm8550_llcc_activation\n");
}

static void test_gmu_bw_tbl_vote_x_and_acd(void) {
    /* 1. Verify BCM_TCS_CMD bitfield packing & 14-bit saturation (mainline tcs.h) */
    assert(A740BcmTcsCmd(1, 0, 0u, 0u) == 0x40000000u);
    assert(A740BcmTcsCmd(1, 1, 0u, 8u) == 0x60000008u);
    assert(A740BcmTcsCmd(1, 1, 0x3FFFu, 0x3FFFu) == 0x6FFFFFFFu);
    assert(A740BcmTcsCmd(1, 1, 0x5555u, 0x5555u) == 0x6FFFFFFFu); /* clamped, never overflows into VALID/COMMIT */
    assert(A740BcmTcsCmd(0, 1, 123u, 456u) == (0x20000000u | (123u << 14) | 456u));

    /* 2. Verify all 10 SM8550 DDR BW levels populate BOTH vote_x (AB) & vote_y (IB) on A740 */
    static const uint32_t kBwKbps[10] = {
        0u, 2136718u, 3000000u, 6074218u, 6671875u,
        8171875u, 10687500u, 12449218u, 14398437u, 16500000u
    };
    static const uint32_t kExpVote[10] = {
        0u, 2034u, 2857u, 5784u, 6354u, 7782u, 10178u, 11856u, 13712u, 15714u
    };
    for (uint32_t i = 0u; i < 10u; i++) {
        uint32_t cmds[3];
        A740BuildDdrBwEntry(kBwKbps[i], 1050000u, 16u, 0u, 1050000u, 4u, 1u, 2u, cmds);
        if (i == 0u) {
            assert(cmds[0] == 0x40000000u && cmds[1] == 0x40000000u && cmds[2] == 0x40000000u);
        } else {
            uint32_t expShMc = 0x60000000u | (kExpVote[i] << 14) | kExpVote[i];
            assert(cmds[0] == expShMc);
            assert(cmds[1] == expShMc);
            assert(((cmds[0] >> 14) & 0x3FFFu) == kExpVote[i]); /* vote_x populated */
            assert((cmds[0] & 0x3FFFu) == kExpVote[i]);         /* vote_y populated */
            /* ACV perfmode=BIT(3) ONLY on level 9 (16500000 kBps) */
            assert(cmds[2] == ((i == 9u) ? 0x60000008u : 0x60000000u));
        }
    }

    /* 3. Verify independent SH0 vs MC0 buswidth scaling when cmd_db reports different aux ratios */
    {
        uint32_t cmds[3];
        /* SH0: width=8/buswidth=16 (0.5x), MC0: width=4/buswidth=4 (1.0x), same VCD on SH0/MC0 -> commit0=0 */
        A740BuildDdrBwEntry(6074218u, 1050000u, 8u, 5u, 1050000u, 4u, 5u, 6u, cmds);
        assert((cmds[0] & A740_BCM_TCS_COMMIT_BIT) == 0u);
        assert((cmds[1] & A740_BCM_TCS_COMMIT_BIT) != 0u);
        assert(((cmds[0] >> 14) & 0x3FFFu) == 2892u && (cmds[0] & 0x3FFFu) == 2892u);
        assert(((cmds[1] >> 14) & 0x3FFFu) == 5784u && (cmds[1] & 0x3FFFu) == 5784u);
    }

    /* 4. Verify mainline sm8550.dtsi HFI_H2F_MSG_ACD (msg 7) & HFI_FEATURE_ACD (12) payload */
    assert(A740_HFI_H2F_MSG_ACD == 7u);
    assert(A740_HFI_H2F_MSG_FEATURE_CTRL == 11u);
    assert(A740_HFI_FEATURE_ACD == 12u);
    {
        uint32_t pay[A740_HFI_ACD_PAYLOAD_DWORDS];
        A740BuildSm8550AcdPayload(pay);
        assert(pay[0] == 1u);          /* version */
        assert(pay[1] == 0x000003FCu); /* enable_by_level: PERF_TBL bits 2..9 */
        assert(pay[2] == 1u);          /* stride */
        assert(pay[3] == 8u);          /* num_levels */
        assert(pay[4]  == 0xC02F5FFDu); /* 220 MHz */
        assert(pay[5]  == 0xE02D5FFDu); /* 295 MHz */
        assert(pay[6]  == 0xE02B5FFDu); /* 348 MHz */
        assert(pay[7]  == 0xC02A5FFDu); /* 401 MHz */
        assert(pay[8]  == 0xE0285FFDu); /* 475 MHz */
        assert(pay[9]  == 0xE0285FFDu); /* 550 MHz */
        assert(pay[10] == 0xA82F5FFDu); /* 615 MHz */
        assert(pay[11] == 0x882E5FFDu); /* 680 MHz */
        for (uint32_t i = 12u; i < A740_HFI_ACD_PAYLOAD_DWORDS; i++) {
            assert(pay[i] == 0u);
        }
    }

    printf("[PASS] test_gmu_bw_tbl_vote_x_and_acd\n");
}

static void test_dpu9_sspp_unpack_pattern(void) {
    /* Mainline dpu_hw_sspp.c:32 SSPP_SRC_UNPACK_PATTERN == 0x34 */
    assert(DPU_SSPP_SRC_UNPACK_PATTERN == 0x0034u);
    /* C0_G_Y=0, C1_B_Cb=1, C2_R_Cr=2, C3_ALPHA=3 */
    assert(DPU_SSPP_UNPACK_BGRA == 0x03020001u); /* [B,G,R,A] */
    assert(DPU_SSPP_UNPACK_RGBA == 0x03010002u); /* [R,G,B,A] */

    /* RGBA (32) and RGBX (33) swap R and B while preserving G (byte 1) and A (byte 3) */
    assert(mdp_sspp_unpack_for_format(32u, 0x03020001u) == 0x03010002u);
    assert(mdp_sspp_unpack_for_format(33u, 0x03020001u) == 0x03010002u);

    /* BGRA (21) / BGRX (22) / default (0) restore ABL's original unpack register verbatim */
    assert(mdp_sspp_unpack_for_format(21u, 0x03020001u) == 0x03020001u);
    assert(mdp_sspp_unpack_for_format(22u, 0x03020001u) == 0x03020001u);
    assert(mdp_sspp_unpack_for_format(0u,  0x03020001u) == 0x03020001u);
    assert(mdp_sspp_unpack_for_format(21u, 0x00020001u) == 0x00020001u); /* preserves custom ABL orig */
    assert(mdp_sspp_unpack_for_format(21u, 0u)          == 0x03020001u); /* fallback if orig=0 */

    printf("[PASS] test_dpu9_sspp_unpack_pattern\n");
}

static void test_preempt_entry_progress_guard(void) {
    const uint32_t mask = 8191u; /* 8192-dword ring */

    /* 1. When need_progress == 0, switching is always allowed */
    assert(A740PreemptCanSwitchCurRing(0, 0x0b44u, 61468u, 0x0b44u, 0x0baau, 61468u,
                                       A740_PREEMPT_MIN_DW_SMMU, mask) == 1);

    /* 2. Exact Crash #3 scenario (0->2->0 at 0 dwords executed on RING[2]): MUST defer! */
    assert(A740PreemptCanSwitchCurRing(1, 0x0b44u, 61468u, 0x0b44u, 0x0baau, 61468u,
                                       A740_PREEMPT_MIN_DW_SMMU, mask) == 0);
    /* Still inside CP_SMMU_TABLE_UPDATE + CP_SET_PSEUDO_REG (< 54 dw): MUST defer! */
    assert(A740PreemptCanSwitchCurRing(1, 0x0b44u, 61468u, 0x0b44u + 35u, 0x0baau, 61468u,
                                       A740_PREEMPT_MIN_DW_SMMU, mask) == 0);
    assert(A740PreemptCanSwitchCurRing(1, 0x0b44u, 61468u, 0x0b44u + 53u, 0x0baau, 61468u,
                                       A740_PREEMPT_MIN_DW_SMMU, mask) == 0);
    /* Past CP_SET_PSEUDO_REG (inside IB1 at +60 dw): ALLOWED! */
    assert(A740PreemptCanSwitchCurRing(1, 0x0b44u, 61468u, 0x0b44u + 54u, 0x0baau, 61468u,
                                       A740_PREEMPT_MIN_DW_SMMU, mask) == 1);
    assert(A740PreemptCanSwitchCurRing(1, 0x0b44u, 61468u, 0x0b44u + 60u, 0x0baau, 61468u,
                                       A740_PREEMPT_MIN_DW_SMMU, mask) == 1);

    /* 3. Plain submit without CP_SMMU_TABLE_UPDATE (IB1 starts at +27 dw >= 20 dw) */
    assert(A740PreemptCanSwitchCurRing(1, 0x137du, 61470u, 0x137du, 0x13beu, 61470u,
                                       A740_PREEMPT_MIN_DW_PLAIN, mask) == 0);
    assert(A740PreemptCanSwitchCurRing(1, 0x137du, 61470u, 0x137du + 19u, 0x13beu, 61470u,
                                       A740_PREEMPT_MIN_DW_PLAIN, mask) == 0);
    assert(A740PreemptCanSwitchCurRing(1, 0x137du, 61470u, 0x137du + 20u, 0x13beu, 61470u,
                                       A740_PREEMPT_MIN_DW_PLAIN, mask) == 1);

    /* 4. Ring wrap-around across 8192-dword boundary */
    assert(A740PreemptCanSwitchCurRing(1, 8180u, 100u, 8185u, 40u, 100u,
                                       A740_PREEMPT_MIN_DW_PLAIN, mask) == 0);
    assert(A740PreemptCanSwitchCurRing(1, 8180u, 100u, 8u, 40u, 100u,
                                       A740_PREEMPT_MIN_DW_PLAIN, mask) == 1); /* 12 + 8 = 20 dw */

    /* 5. Fence completed (cur_done != entry_done) OR ring drained (cur_rptr == cur_wptr) -> ALLOWED */
    assert(A740PreemptCanSwitchCurRing(1, 0x0b44u, 61468u, 0x0b44u, 0x0baau, 61471u,
                                       A740_PREEMPT_MIN_DW_SMMU, mask) == 1);
    assert(A740PreemptCanSwitchCurRing(1, 0x0b44u, 61468u, 0x0b44u, 0x0b44u, 61468u,
                                       A740_PREEMPT_MIN_DW_SMMU, mask) == 1);

    /* 6. A740 stuck STOP=1 detector: exact Crash #4 (hwRbBase==Ring0, rptr=0x37a != rec.r=0x318, cntl=1) */
    {
        const uint64_t r0 = 0x0001ff8000200000ULL;
        const uint64_t r2 = 0x0001ff8000210000ULL;
        /* Still on outgoing Ring 2 -> must NOT clear STOP */
        assert(A740PreemptIsHwAlreadyOnNextRing(r2, r0, 0x1u, 0u, 0x1191u, 0x11f7u, 0x318u, 0x800005u, 10ULL, mask) == 0);
        /* Mid-switch on Ring 0 at t=0ms (even if SQE prefetched 2 dw past rec.r while GPU is busy!) -> MUST NOT clear STOP */
        assert(A740PreemptIsHwAlreadyOnNextRing(r0, r0, 0x1u, 0u, 0x318u, 0x37au, 0x318u, 0x800005u, 0ULL, mask) == 0);
        assert(A740PreemptIsHwAlreadyOnNextRing(r0, r0, 0x1u, 0u, 0x1ac1u, 0x1b21u, 0x1abfu, 0x800005u, 0ULL, mask) == 0);
        assert(A740PreemptIsHwAlreadyOnNextRing(r0, r0, 0x1u, 0u, 0x1ac1u, 0x1b21u, 0x1abfu, 0x800005u, 5ULL, mask) == 0);
        assert(A740PreemptIsHwAlreadyOnNextRing(r0, r0, 0x1u, 0u, 0x37au, 0x37au, 0x318u, 0x1u, 0ULL, mask) == 0);
        /* Exact Crash #4: Ring 0 already executed 0x318->0x37a and parked IDLE for >= 2ms -> MUST clear STOP */
        assert(A740PreemptIsHwAlreadyOnNextRing(r0, r0, 0x1u, 0u, 0x37au, 0x37au, 0x318u, 0x1u, 2ULL, mask) == 1);
        /* Ring 0 idle at rptr==wptr for >= 2ms -> MUST clear STOP */
        assert(A740PreemptIsHwAlreadyOnNextRing(r0, r0, 0x1u, 0u, 0x318u, 0x318u, 0x318u, 0x1u, 2ULL, mask) == 1);
        /* Fault bit (0x2) or rec_err != 0 -> must NOT clear STOP */
        assert(A740PreemptIsHwAlreadyOnNextRing(r0, r0, 0x3u, 0u, 0x37au, 0x37au, 0x318u, 0x1u, 10ULL, mask) == 0);
        assert(A740PreemptIsHwAlreadyOnNextRing(r0, r0, 0x1u, 1u, 0x37au, 0x37au, 0x318u, 0x1u, 10ULL, mask) == 0);
    }

    /* 7. SM8550 GIC-600 SPI 300 self-heal router policy (always anchor to boot CPU0) */
    assert(A740GicPickHealRouter(0ULL, 0x81000400ULL) == 0ULL);          /* Never bounce off CPU0 */
    assert(A740GicPickHealRouter(0ULL, 0x81000000ULL) == 0ULL);          /* Stay on CPU0 */
    assert(A740GicPickHealRouter(0x00000400ULL, 0x81000600ULL) == 0ULL); /* Drifted -> restore CPU0 */
    assert(A740GicPickHealRouter(0x000000AB00000700ULL, 0ULL) == 0ULL);  /* Remote affinity -> restore CPU0 */

    /* 8. A740 BR/BV yield-crossing hazard detector (prevents CP_OPCODE_ERROR_BV 0x2000) */
    {
        static uint32_t ring[8192];
        const uint32_t yieldHdr = A740Pm4Type7(A740_CP_CONTEXT_SWITCH_YIELD, 4u);
        memset(ring, 0, sizeof(ring));
        /* Replay exact v1.4.0 crash layout on RING[2]:
         * [04e5..04e9] = CP_CONTEXT_SWITCH_YIELD (ends at 0x04ea)
         * [04ea..054b] = next submit (CP_THREAD_CONTROL SYNC|BR at 0x04ea..0x04eb) */
        ring[0x04e5u] = yieldHdr;
        ring[0x04eau] = A740Pm4Type7(A740_CP_THREAD_CONTROL, 1u);
        ring[0x04ebu] = A740_CP_THREAD_SYNC | A740_CP_THREAD_BR;

        /* (a) Exact crash point: BR at 0x04ea, BV at 0x04eb, wptr at 0x054c -> MUST defer */
        assert(A740PreemptIsBvYieldHazard(ring, 0x04eau, 0x04ebu, 0x054cu, mask) == 1);
        /* (b) BV already crossed YIELD ahead of BR (BR at 0x04e3, BV at 0x04ea) -> MUST defer */
        assert(A740PreemptIsBvYieldHazard(ring, 0x04e3u, 0x04eau, 0x054cu, mask) == 1);
        /* (c) BR approaching NON-TERMINAL YIELD (within 24 dw, wptr 0x054c != 0x04ea) -> MUST defer */
        assert(A740PreemptIsBvYieldHazard(ring, 0x04d8u, 0x04d8u, 0x054cu, mask) == 1);
        /* (d) BR approaching TERMINAL YIELD (wptr == yield_end == 0x04ea) -> SAFE */
        assert(A740PreemptIsBvYieldHazard(ring, 0x04d8u, 0x04d8u, 0x04eau, mask) == 0);
        /* (e) Ring completely idle at wptr (br == bv == wp == 0x04ea) -> SAFE */
        assert(A740PreemptIsBvYieldHazard(ring, 0x04eau, 0x04eau, 0x04eau, mask) == 0);
        /* (f) BR parked at wptr while BV still catching up -> MUST defer */
        assert(A740PreemptIsBvYieldHazard(ring, 0x04eau, 0x04e6u, 0x04eau, mask) == 1);
        /* (g) BR & BV inside IB1 far from YIELD (>24 dw away) -> SAFE */
        assert(A740PreemptIsBvYieldHazard(ring, 0x04b0u, 0x04b4u, 0x054cu, mask) == 0);
        /* (h) BR & BV cleanly past submit header (0x04f5, >7 dw past YIELD) -> SAFE */
        assert(A740PreemptIsBvYieldHazard(ring, 0x04f5u, 0x04f5u, 0x054cu, mask) == 0);

        /* (i) Wrap-around across 8191 -> 0 boundary */
        memset(ring, 0, sizeof(ring));
        ring[8190u] = yieldHdr; /* yield_end = (8190 + 5) & 8191 = 3 */
        assert(A740PreemptIsBvYieldHazard(ring, 8188u, 4u, 60u, mask) == 1);  /* BV crossed wrapped YIELD */
        assert(A740PreemptIsBvYieldHazard(ring, 8180u, 8180u, 60u, mask) == 1); /* Non-terminal wrapped YIELD */
        assert(A740PreemptIsBvYieldHazard(ring, 8180u, 8180u, 3u, mask) == 0);  /* Terminal wrapped YIELD */
        assert(A740PreemptIsBvYieldHazard(ring, 3u, 4u, 60u, mask) == 1);      /* Just exited wrapped YIELD */
    }

    printf("[PASS] test_preempt_entry_progress_guard\n");
}

static void test_mainline_hangcheck_progress_policy(void) {
    /* 1. Exact VolumeShaderBM long-draw scenario: rptr/ib1 constant while SP/TP/RB active
     *    (status=0x00e704e7) and busyCycles advancing -> grant up to 3 progress retries */
    assert(A740HangcheckShouldExtend(11825u, 11825u, 0xe8du, 0xe8du, 0xb280000ULL, 0xb280000ULL,
                                     0u, 0u, 100000ULL, 9600000ULL, 0x00e704e7u, 0u, 0u, 0u) == 1);
    assert(A740HangcheckShouldExtend(11825u, 11825u, 0xe8du, 0xe8du, 0xb280000ULL, 0xb280000ULL,
                                     0u, 0u, 9600000ULL, 19200000ULL, 0x00e704e7u, 0u, 0u, 2u) == 1);
    /* Retry cap enforced (retries_used == 3 == DRM_MSM_HANGCHECK_PROGRESS_RETRIES) -> recover */
    assert(A740HangcheckShouldExtend(11825u, 11825u, 0xe8du, 0xe8du, 0xb280000ULL, 0xb280000ULL,
                                     0u, 0u, 19200000ULL, 28800000ULL, 0x00e704e7u, 0u, 0u, 3u) == 0);

    /* 2. Linux mainline a6xx_progress() CP progress: rptr / ib1_base / ib1_rem / done_fence */
    assert(A740HangcheckShouldExtend(100u, 101u, 0x10u, 0x10u, 0x1000ULL, 0x1000ULL, 0u, 0u, 0ULL, 0ULL, 0u, 0u, 0u, 0u) == 1);
    assert(A740HangcheckShouldExtend(100u, 100u, 0x10u, 0x20u, 0x1000ULL, 0x1000ULL, 0u, 0u, 0ULL, 0ULL, 0u, 0u, 0u, 0u) == 1);
    assert(A740HangcheckShouldExtend(100u, 100u, 0x10u, 0x10u, 0x1000ULL, 0x2000ULL, 0u, 0u, 0ULL, 0ULL, 0u, 0u, 0u, 0u) == 1);
    assert(A740HangcheckShouldExtend(100u, 100u, 0x10u, 0x10u, 0x1000ULL, 0x1000ULL, 64u, 32u, 0ULL, 0ULL, 0u, 0u, 0u, 0u) == 1);

    /* 3. Truly hung GPU (no CP progress, busyCycles stalled) -> immediate recovery (0 extra delay) */
    assert(A740HangcheckShouldExtend(100u, 100u, 0x10u, 0x10u, 0x1000ULL, 0x1000ULL, 0u, 0u, 5000ULL, 5000ULL, 0x00e704e7u, 0u, 0u, 0u) == 0);
    /* Idle shader status with busyCycles drift -> no extend */
    assert(A740HangcheckShouldExtend(100u, 100u, 0x10u, 0x10u, 0x1000ULL, 0x1000ULL, 0u, 0u, 5000ULL, 6000ULL, 0u, 0u, 0u, 0u) == 0);

    /* 4. Hardware fault bit set -> NEVER extend, recover immediately even if counters moved */
    assert(A740HangcheckShouldExtend(100u, 101u, 0x10u, 0x20u, 0x1000ULL, 0x2000ULL, 64u, 32u, 5000ULL, 9000ULL, 0x00e704e7u, (1u << 4), 0u, 0u) == 0);
    assert(A740HangcheckShouldExtend(100u, 101u, 0x10u, 0x20u, 0x1000ULL, 0x2000ULL, 64u, 32u, 5000ULL, 9000ULL, 0x00e704e7u, 0u, 0x2000u, 0u) == 0);

    assert(A740_CROSS_RING_SYNC_TIMEOUT_MS == 2000u);
    printf("[PASS] test_mainline_hangcheck_progress_policy\n");
}

#include "msm_validate.h"

static void test_mem_stats_escape_validation(void) {
    struct topazgpu_escape esc;
    memset(&esc, 0, sizeof(esc));
    assert(sizeof(struct topazgpu_mem_stats) == 32u);
    esc.magic = TOPAZGPU_ESC_MAGIC;
    esc.nr = TOPAZGPU_NR_GET_MEM_STATS;
    esc.size = (unsigned)sizeof(struct topazgpu_mem_stats);
    assert(MsmValidateEscape(&esc) == 0);
    esc.size = (unsigned)sizeof(struct topazgpu_mem_stats) - 1u;
    assert(MsmValidateEscape(&esc) == -22);
    printf("[PASS] test_mem_stats_escape_validation\n");
}

int main(void) {
    test_dcvs_wake_boost_policy();
    test_map_hash_bucket_distribution();
    test_bo_own_and_map_hash_lifecycle();
    test_submit_phase2b_coalesce_edge_cases();
    test_sm8550_llcc_activation();
    test_gmu_bw_tbl_vote_x_and_acd();
    test_dpu9_sspp_unpack_pattern();
    test_preempt_entry_progress_guard();
    test_mainline_hangcheck_progress_policy();
    test_mem_stats_escape_validation();
    printf("ALL 10 mainline_perf + LLCC + GMU BW/ACD + SSPP + PREEMPT + HANGCHECK + MEM_STATS HOST SUITES PASSED!\n");
    return 0;
}
