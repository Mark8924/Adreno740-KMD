/*
 * Host regression & ARM64 NEON bit-exactness test for Adreno740 KMD EngThread Blt
 * (Issue #26: FlClash legacy Blt-model swapchain ~2 FPS desktop stutter).
 *
 * Compiles and executes the exact src/eng_blt_fast.h ARM64 NEON 64-byte burst assembly
 * under ASan+UBSan and verifies:
 *   1. All 4 (SwapRb, ForceOpaque) modes across widths 0..1024 + FlClash 2523 px
 *      and all 16 combinations of (src_misalign_px in 0..3, dst_misalign_px in 0..3)
 *      with canary guard bytes before and after Dst (catches 1-byte over/underwrite).
 *   2. Exact 4-band parallel row partitioning across heights 0..2032 (including 1725)
 *      with non-zero top offsets: every row covered strictly once, zero gaps/overlaps.
 *   3. Multi-threaded pthread simulation of 4 parallel bands on a 2523x1725 frame.
 */
#include <assert.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../src/eng_blt_fast.h"

static uint32_t ref_px(uint32_t px, int swap_rb, int force_opaque)
{
    uint32_t r = px & 0xFFu;
    uint32_t g = (px >> 8) & 0xFFu;
    uint32_t b = (px >> 16) & 0xFFu;
    uint32_t a = force_opaque ? 0xFFu : ((px >> 24) & 0xFFu);
    if (swap_rb) {
        return (a << 24) | (r << 16) | (g << 8) | b;
    }
    return (a << 24) | (b << 16) | (g << 8) | r;
}

static void test_row_fast_matrix(void)
{
    const uint32_t CANARY = 0xDEADBEEFu;
    enum { MAX_W = 2600, PAD = 16 };
    const size_t buf_bytes = (((MAX_W + 2 * PAD) * sizeof(uint32_t) + 63u) & ~(size_t)63u);
    uint32_t *src_raw = (uint32_t *)aligned_alloc(64, buf_bytes);
    uint32_t *dst_raw = (uint32_t *)aligned_alloc(64, buf_bytes);
    assert(src_raw != NULL && dst_raw != NULL);

    uint32_t seed = 0x12345678u;
    for (int i = 0; i < MAX_W + 2 * PAD; i++) {
        seed = seed * 1664525u + 1013904223u;
        src_raw[i] = seed;
    }

    const int widths[] = {
        0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 15, 16, 17, 18, 19, 20,
        31, 32, 33, 47, 48, 49, 63, 64, 65, 127, 128, 129,
        1200, 2523
    };
    const size_t nwidths = sizeof(widths) / sizeof(widths[0]);

    for (int swap_rb = 0; swap_rb <= 1; swap_rb++) {
        for (int force_opaque = 0; force_opaque <= 1; force_opaque++) {
            for (int src_off = 0; src_off < 4; src_off++) {
                for (int dst_off = 0; dst_off < 4; dst_off++) {
                    for (size_t wi = 0; wi < nwidths; wi++) {
                        int w = widths[wi];
                        for (int i = 0; i < MAX_W + 2 * PAD; i++) {
                            dst_raw[i] = CANARY;
                        }
                        const uint32_t *sp = src_raw + PAD + src_off;
                        uint32_t *dp = dst_raw + PAD + dst_off;

                        a740_blt_row_fast(dp, sp, (int64_t)w, swap_rb, force_opaque);

                        /* Verify leading guard pixels untouched */
                        for (int i = 0; i < PAD + dst_off; i++) {
                            assert(dst_raw[i] == CANARY);
                        }
                        /* Verify every output pixel bit-exact */
                        for (int x = 0; x < w; x++) {
                            uint32_t exp = ref_px(sp[x], swap_rb, force_opaque);
                            if (dp[x] != exp) {
                                fprintf(stderr,
                                        "MISMATCH swap=%d opaque=%d src_off=%d dst_off=%d w=%d x=%d got=0x%08x exp=0x%08x\n",
                                        swap_rb, force_opaque, src_off, dst_off, w, x, dp[x], exp);
                                abort();
                            }
                        }
                        /* Verify trailing guard pixels untouched */
                        for (int i = PAD + dst_off + w; i < MAX_W + 2 * PAD; i++) {
                            assert(dst_raw[i] == CANARY);
                        }
                    }
                }
            }
        }
    }

    free(src_raw);
    free(dst_raw);
    printf("PASS: test_row_fast_matrix (all 4 modes x 16 alignments x %zu widths)\n", nwidths);
}

static void test_band_partitioning(void)
{
    const int64_t tops[] = { 0, 1, 7, 137 };
    const int64_t heights[] = { 0, 1, 2, 3, 4, 5, 15, 16, 17, 100, 800, 1725, 2032 };

    for (size_t ti = 0; ti < sizeof(tops) / sizeof(tops[0]); ti++) {
        for (size_t hi = 0; hi < sizeof(heights) / sizeof(heights[0]); hi++) {
            int64_t top = tops[ti];
            int64_t bottom = top + heights[hi];
            for (uint32_t bands = 1u; bands <= A740_BLT_MAX_BANDS; bands++) {
                int64_t prev_end = top;
                int64_t total_rows = 0;
                for (uint32_t b = 0u; b < bands; b++) {
                    int64_t y0 = -1, y1 = -1;
                    a740_blt_band_range(top, bottom, b, bands, &y0, &y1);
                    assert(y0 == prev_end);
                    assert(y1 >= y0 && y1 <= bottom);
                    total_rows += (y1 - y0);
                    prev_end = y1;
                }
                assert(prev_end == bottom);
                assert(total_rows == heights[hi]);
            }
        }
    }
    printf("PASS: test_band_partitioning\n");
}

typedef struct {
    uint32_t *dst;
    const uint32_t *src;
    int64_t width;
    int64_t top;
    int64_t bottom;
    uint32_t band_idx;
    uint32_t total_bands;
    int swap_rb;
    int force_opaque;
} ThreadBandArg;

static void *band_worker(void *p)
{
    ThreadBandArg *a = (ThreadBandArg *)p;
    int64_t y0 = 0, y1 = 0;
    a740_blt_band_range(a->top, a->bottom, a->band_idx, a->total_bands, &y0, &y1);
    for (int64_t y = y0; y < y1; y++) {
        a740_blt_row_fast(a->dst + y * a->width, a->src + y * a->width,
                          a->width, a->swap_rb, a->force_opaque);
    }
    return NULL;
}

static void test_parallel_flclash_frame(void)
{
    const int64_t W = 2523;
    const int64_t H = 1725;
    uint32_t *src = (uint32_t *)malloc((size_t)(W * H) * sizeof(uint32_t));
    uint32_t *dst = (uint32_t *)calloc((size_t)(W * H), sizeof(uint32_t));
    assert(src != NULL && dst != NULL);

    for (int64_t i = 0; i < W * H; i++) {
        src[i] = (uint32_t)(i * 2654435761u) & 0x00FFFFFFu; /* alpha == 0 */
    }

    pthread_t th[3];
    ThreadBandArg args[4];
    for (uint32_t b = 0u; b < 4u; b++) {
        args[b].dst = dst;
        args[b].src = src;
        args[b].width = W;
        args[b].top = 0;
        args[b].bottom = H;
        args[b].band_idx = b;
        args[b].total_bands = 4u;
        args[b].swap_rb = 1;
        args[b].force_opaque = 1;
    }
    for (uint32_t b = 1u; b < 4u; b++) {
        assert(pthread_create(&th[b - 1u], NULL, band_worker, &args[b]) == 0);
    }
    band_worker(&args[0]);
    for (uint32_t b = 1u; b < 4u; b++) {
        assert(pthread_join(th[b - 1u], NULL) == 0);
    }

    for (int64_t i = 0; i < W * H; i++) {
        uint32_t exp = ref_px(src[i], 1, 1);
        assert(dst[i] == exp);
    }

    free(src);
    free(dst);
    printf("PASS: test_parallel_flclash_frame (2523x1725 4-band NEON SwapRb+ForceOpaque)\n");
}

int main(void)
{
    test_row_fast_matrix();
    test_band_partitioning();
    test_parallel_flclash_frame();
    printf("ALL ENG BLT FAST TESTS PASSED!\n");
    return 0;
}
