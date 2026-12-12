/*
 * eng_blt_fast.h - Pure ARM64 NEON 64-byte burst row Blt & band partition helpers
 * Shared between Adreno740 KMD (src/eng.c) and host ASan/UBSan verification tests.
 */
#pragma once

#include <stdint.h>

#define A740_BLT_PARALLEL_MIN_PIXELS  65536LL  /* 256 x 256 */
#define A740_BLT_PARALLEL_MIN_ROWS    16LL
#define A740_BLT_MAX_BANDS            4u

static inline void a740_blt_band_range(
    int64_t top,
    int64_t bottom,
    uint32_t band_idx,
    uint32_t total_bands,
    int64_t *out_y0,
    int64_t *out_y1)
{
    int64_t rows = (bottom > top) ? (bottom - top) : 0;
    if (total_bands == 0u || band_idx >= total_bands || rows <= 0) {
        *out_y0 = top;
        *out_y1 = top;
        return;
    }
    *out_y0 = top + (rows * (int64_t)band_idx) / (int64_t)total_bands;
    *out_y1 = top + (rows * (int64_t)(band_idx + 1u)) / (int64_t)total_bands;
}

static inline uint32_t a740_blt_swizzle_px(uint32_t px, int swap_rb, uint32_t or32)
{
    if (swap_rb) {
        return ((px & 0xFF00FF00u) | ((px & 0x00FF0000u) >> 16) | ((px & 0x000000FFu) << 16)) | or32;
    }
    return px | or32;
}

/*
 * BltRowFast: copies Count 32-bit pixels from Src to Dst with optional R/B channel swap
 * and optional opaque alpha (0xFF000000) OR.
 *
 * On ARM64, uses 16-byte-source-aligned 64-byte (4 x 128-bit ldp/stp q) NEON bursts so
 * Normal-NC (MmWriteCombined) scanout/presentable BO reads issue full 64-byte AXI bursts
 * instead of 8-byte scalar loads (~8-10x per-core speedup on WC, ~35-50x with 4 big cores).
 * Uses only caller-saved volatile registers v0..v5.
 *
 * Precondition: Dst and Src do not overlap in a direction where forward copy corrupts Src.
 */
static inline void a740_blt_row_fast(
    uint32_t *Dst,
    const uint32_t *Src,
    int64_t Count,
    int SwapRb,
    int ForceOpaque)
{
    int64_t x = 0;
    const uint32_t or32 = ForceOpaque ? 0xFF000000u : 0u;

    if (Count <= 0) {
        return;
    }

#if defined(__aarch64__) && (defined(__clang__) || defined(__GNUC__))
    static const unsigned char kRbSwapTbl[16] __attribute__((aligned(16))) = {
        2u, 1u, 0u, 3u,  6u, 5u, 4u, 7u,
        10u, 9u, 8u, 11u, 14u, 13u, 12u, 15u
    };
    static const uint32_t kOpaqueMask[4] __attribute__((aligned(16))) = {
        0xFF000000u, 0xFF000000u, 0xFF000000u, 0xFF000000u
    };

    /* Align Src to 16-byte boundary (0..3 pixels) when 4-byte aligned to avoid
     * splitting Normal-NC 64-byte AXI read bursts across cacheline boundaries. */
    if ((((uintptr_t)Src) & 3u) == 0u) {
        while (x < Count && ((((uintptr_t)(Src + x)) & 15u) != 0u)) {
            Dst[x] = a740_blt_swizzle_px(Src[x], SwapRb, or32);
            x++;
        }
    }

    int64_t rem = Count - x;
    if (rem >= 16) {
        const uint32_t *sp = Src + x;
        uint32_t *dp = Dst + x;
        int64_t blocks = rem >> 4; /* 16 pixels = 64 bytes per iteration */
        x += blocks << 4;
        if (!SwapRb && !ForceOpaque) {
            __asm__ volatile (
                "1:\n\t"
                "ldp q0, q1, [%[s]], #32\n\t"
                "ldp q2, q3, [%[s]], #32\n\t"
                "stp q0, q1, [%[d]], #32\n\t"
                "stp q2, q3, [%[d]], #32\n\t"
                "subs %[n], %[n], #1\n\t"
                "b.ne 1b\n\t"
                : [s] "+r"(sp), [d] "+r"(dp), [n] "+r"(blocks)
                :
                : "v0", "v1", "v2", "v3", "cc", "memory"
            );
        } else if (!SwapRb && ForceOpaque) {
            __asm__ volatile (
                "ldr q5, [%[om]]\n\t"
                "1:\n\t"
                "ldp q0, q1, [%[s]], #32\n\t"
                "ldp q2, q3, [%[s]], #32\n\t"
                "orr v0.16b, v0.16b, v5.16b\n\t"
                "orr v1.16b, v1.16b, v5.16b\n\t"
                "orr v2.16b, v2.16b, v5.16b\n\t"
                "orr v3.16b, v3.16b, v5.16b\n\t"
                "stp q0, q1, [%[d]], #32\n\t"
                "stp q2, q3, [%[d]], #32\n\t"
                "subs %[n], %[n], #1\n\t"
                "b.ne 1b\n\t"
                : [s] "+r"(sp), [d] "+r"(dp), [n] "+r"(blocks)
                : [om] "r"(kOpaqueMask)
                : "v0", "v1", "v2", "v3", "v5", "cc", "memory"
            );
        } else if (SwapRb && !ForceOpaque) {
            __asm__ volatile (
                "ldr q4, [%[tb]]\n\t"
                "1:\n\t"
                "ldp q0, q1, [%[s]], #32\n\t"
                "ldp q2, q3, [%[s]], #32\n\t"
                "tbl v0.16b, {v0.16b}, v4.16b\n\t"
                "tbl v1.16b, {v1.16b}, v4.16b\n\t"
                "tbl v2.16b, {v2.16b}, v4.16b\n\t"
                "tbl v3.16b, {v3.16b}, v4.16b\n\t"
                "stp q0, q1, [%[d]], #32\n\t"
                "stp q2, q3, [%[d]], #32\n\t"
                "subs %[n], %[n], #1\n\t"
                "b.ne 1b\n\t"
                : [s] "+r"(sp), [d] "+r"(dp), [n] "+r"(blocks)
                : [tb] "r"(kRbSwapTbl)
                : "v0", "v1", "v2", "v3", "v4", "cc", "memory"
            );
        } else {
            __asm__ volatile (
                "ldr q4, [%[tb]]\n\t"
                "ldr q5, [%[om]]\n\t"
                "1:\n\t"
                "ldp q0, q1, [%[s]], #32\n\t"
                "ldp q2, q3, [%[s]], #32\n\t"
                "tbl v0.16b, {v0.16b}, v4.16b\n\t"
                "tbl v1.16b, {v1.16b}, v4.16b\n\t"
                "tbl v2.16b, {v2.16b}, v4.16b\n\t"
                "tbl v3.16b, {v3.16b}, v4.16b\n\t"
                "orr v0.16b, v0.16b, v5.16b\n\t"
                "orr v1.16b, v1.16b, v5.16b\n\t"
                "orr v2.16b, v2.16b, v5.16b\n\t"
                "orr v3.16b, v3.16b, v5.16b\n\t"
                "stp q0, q1, [%[d]], #32\n\t"
                "stp q2, q3, [%[d]], #32\n\t"
                "subs %[n], %[n], #1\n\t"
                "b.ne 1b\n\t"
                : [s] "+r"(sp), [d] "+r"(dp), [n] "+r"(blocks)
                : [tb] "r"(kRbSwapTbl), [om] "r"(kOpaqueMask)
                : "v0", "v1", "v2", "v3", "v4", "v5", "cc", "memory"
            );
        }
    }

    rem = Count - x;
    if (rem >= 4) {
        const uint32_t *sp = Src + x;
        uint32_t *dp = Dst + x;
        int64_t quads = rem >> 2; /* 4 pixels = 16 bytes per iteration */
        x += quads << 2;
        if (!SwapRb && !ForceOpaque) {
            __asm__ volatile (
                "1:\n\t"
                "ldr q0, [%[s]], #16\n\t"
                "str q0, [%[d]], #16\n\t"
                "subs %[n], %[n], #1\n\t"
                "b.ne 1b\n\t"
                : [s] "+r"(sp), [d] "+r"(dp), [n] "+r"(quads)
                :
                : "v0", "cc", "memory"
            );
        } else if (!SwapRb && ForceOpaque) {
            __asm__ volatile (
                "ldr q5, [%[om]]\n\t"
                "1:\n\t"
                "ldr q0, [%[s]], #16\n\t"
                "orr v0.16b, v0.16b, v5.16b\n\t"
                "str q0, [%[d]], #16\n\t"
                "subs %[n], %[n], #1\n\t"
                "b.ne 1b\n\t"
                : [s] "+r"(sp), [d] "+r"(dp), [n] "+r"(quads)
                : [om] "r"(kOpaqueMask)
                : "v0", "v5", "cc", "memory"
            );
        } else if (SwapRb && !ForceOpaque) {
            __asm__ volatile (
                "ldr q4, [%[tb]]\n\t"
                "1:\n\t"
                "ldr q0, [%[s]], #16\n\t"
                "tbl v0.16b, {v0.16b}, v4.16b\n\t"
                "str q0, [%[d]], #16\n\t"
                "subs %[n], %[n], #1\n\t"
                "b.ne 1b\n\t"
                : [s] "+r"(sp), [d] "+r"(dp), [n] "+r"(quads)
                : [tb] "r"(kRbSwapTbl)
                : "v0", "v4", "cc", "memory"
            );
        } else {
            __asm__ volatile (
                "ldr q4, [%[tb]]\n\t"
                "ldr q5, [%[om]]\n\t"
                "1:\n\t"
                "ldr q0, [%[s]], #16\n\t"
                "tbl v0.16b, {v0.16b}, v4.16b\n\t"
                "orr v0.16b, v0.16b, v5.16b\n\t"
                "str q0, [%[d]], #16\n\t"
                "subs %[n], %[n], #1\n\t"
                "b.ne 1b\n\t"
                : [s] "+r"(sp), [d] "+r"(dp), [n] "+r"(quads)
                : [tb] "r"(kRbSwapTbl), [om] "r"(kOpaqueMask)
                : "v0", "v4", "v5", "cc", "memory"
            );
        }
    }

    for (; x < Count; x++) {
        Dst[x] = a740_blt_swizzle_px(Src[x], SwapRb, or32);
    }
#else
    /* Portable 64-bit SWAR fallback for non-ARM64 host builds */
    const uint64_t or64 = ForceOpaque ? 0xFF000000FF000000ULL : 0ULL;
    if ((((uintptr_t)Dst) & 7u) != 0u) {
        Dst[0] = a740_blt_swizzle_px(Src[0], SwapRb, or32);
        x = 1;
    }
    if (SwapRb) {
        const uint64_t rMask = 0x000000FF000000FFULL;
        const uint64_t bMask = 0x00FF000000FF0000ULL;
        const uint64_t gaMask = 0xFF00FF00FF00FF00ULL;
        for (; x + 2 <= Count; x += 2) {
            uint64_t v = *(const uint64_t *)(Src + x);
            *(uint64_t *)(Dst + x) = ((v & rMask) << 16) | ((v & bMask) >> 16) | (v & gaMask) | or64;
        }
    } else {
        for (; x + 2 <= Count; x += 2) {
            *(uint64_t *)(Dst + x) = *(const uint64_t *)(Src + x) | or64;
        }
    }
    for (; x < Count; x++) {
        Dst[x] = a740_blt_swizzle_px(Src[x], SwapRb, or32);
    }
#endif
}
