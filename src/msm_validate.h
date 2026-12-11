/* Escape and submit input validation for Adreno 740 KMD */
#pragma once

#include "msm_drm_k.h"
#include "adreno740_escape.h"

#define A740_SUBMIT_MAX_BOS  65536u
#define A740_SUBMIT_MAX_CMDS 512u
#define A740_VMBIND_MAX_OPS  16384u

/* Protected GPU memory headroom tiers so heavy 3D apps can never starve dwm.exe ringbuffers:
 * - Critical processes (dwm.exe, csrss.exe, winlogon.exe, LogonUI.exe, kernel) get full maxBytes.
 * - Non-critical large BOs (> 4 MiB) & memory-hog medium BOs hit OOM at (maxBytes - 128 MiB).
 * - Non-critical small/ringbuffer BOs hit OOM at (maxBytes - 96 MiB), preserving 96 MiB
 *   exclusively for critical system/compositor processes (a 3K 120Hz triple-buffered swapchain is 72 MiB). */
#define A740_BO_RESERVE_BYTES       (128ULL * 1024ULL * 1024ULL)
#define A740_BO_CRIT_RESERVE_BYTES  (96ULL * 1024ULL * 1024ULL)
#define A740_BO_SMALL_LIMIT_BYTES   (4ULL * 1024ULL * 1024ULL)
#define A740_BO_TINY_LIMIT_BYTES    (256ULL * 1024ULL)

static __inline __u64 MsmEffectiveBoCap(__u64 maxBytes, __u64 reqBytes, int isCritical, __u64 procLiveBytes)
{
    __u64 reserve;
    __u64 critReserve;
    __u64 softCap;
    __u64 smallCap;

    if (isCritical || maxBytes == 0ULL) {
        return maxBytes;
    }

    reserve = A740_BO_RESERVE_BYTES;
    if (reserve > maxBytes / 4ULL) {
        reserve = maxBytes / 4ULL;
    }
    critReserve = A740_BO_CRIT_RESERVE_BYTES;
    if (critReserve > reserve / 2ULL) {
        critReserve = reserve / 2ULL;
    }

    softCap = maxBytes - reserve;
    smallCap = maxBytes - critReserve;

    if (reqBytes > A740_BO_SMALL_LIMIT_BYTES) {
        return softCap;
    }
    /* Small BOs (<= 4 MiB): non-hog processes and tiny ringbuffer BOs (<= 256 KiB) can use up to
     * smallCap (still leaving 128 MiB exclusively for critical compositor/system processes). */
    if (reqBytes <= A740_BO_TINY_LIMIT_BYTES || procLiveBytes < (softCap / 2ULL)) {
        return smallCap;
    }
    return softCap;
}

static __inline int MsmValidateEscape(const struct topazgpu_escape *e)
{
    unsigned need;

    if (!e || e->magic != TOPAZGPU_ESC_MAGIC || e->size > TOPAZGPU_ESC_MAX_DATA) {
        return -22;
    }

#define OP(n, t) case n: need = (unsigned)sizeof(struct t); break
    switch (e->nr) {
    OP(TOPAZGPU_NR_VERSION, topazgpu_version);
    OP(TOPAZGPU_NR_MMAP, topazgpu_mmap);
    OP(TOPAZGPU_NR_MUNMAP, topazgpu_mmap);
    OP(TOPAZGPU_NR_GEM_BY_IOVA, topazgpu_gem_by_iova);
    case TOPAZGPU_NR_SCANOUT_HINT:
        need = (unsigned)sizeof(unsigned int);
        break;
    OP(TOPAZGPU_NR_WAIT_SCANOUT_IDLE, topazgpu_wait_scanout_idle);
    OP(TOPAZGPU_NR_GET_MEM_STATS, topazgpu_mem_stats);
    OP(TOPAZGPU_NR_GEM_CLOSE, drm_gem_close);
    OP(TOPAZGPU_NR_GEM_FLINK, drm_gem_flink);
    OP(TOPAZGPU_NR_GEM_OPEN, drm_gem_open);
    OP(TOPAZGPU_NR_GET_CAP, drm_get_cap);
    OP(TOPAZGPU_NR_SYNCOBJ_CREATE, drm_syncobj_create);
    OP(TOPAZGPU_NR_SYNCOBJ_DESTROY, drm_syncobj_destroy);
    OP(TOPAZGPU_NR_SYNCOBJ_HANDLE_TO_FD, drm_syncobj_handle);
    OP(TOPAZGPU_NR_SYNCOBJ_FD_TO_HANDLE, drm_syncobj_handle);
    case TOPAZGPU_NR_SYNCOBJ_WAIT:
        /* Accept both 32-byte legacy drm_syncobj_wait and 40-byte +deadline_nsec layout */
        need = 32u;
        break;
    OP(TOPAZGPU_NR_SYNCOBJ_RESET, drm_syncobj_array);
    OP(TOPAZGPU_NR_SYNCOBJ_SIGNAL, drm_syncobj_array);
    case TOPAZGPU_NR_SYNCOBJ_TIMELINE_WAIT:
        /* Accept both 40-byte legacy drm_syncobj_timeline_wait and 48-byte +deadline_nsec layout */
        need = 40u;
        break;
    OP(TOPAZGPU_NR_SYNCOBJ_QUERY, drm_syncobj_timeline_array);
    OP(TOPAZGPU_NR_SYNCOBJ_TRANSFER, drm_syncobj_transfer);
    OP(TOPAZGPU_NR_SYNCOBJ_TIMELINE_SIGNAL, drm_syncobj_timeline_array);
    OP(DRM_COMMAND_BASE + DRM_MSM_GET_PARAM, drm_msm_param);
    OP(DRM_COMMAND_BASE + DRM_MSM_SET_PARAM, drm_msm_param);
    OP(DRM_COMMAND_BASE + DRM_MSM_GEM_NEW, drm_msm_gem_new);
    OP(DRM_COMMAND_BASE + DRM_MSM_GEM_INFO, drm_msm_gem_info);
    OP(DRM_COMMAND_BASE + DRM_MSM_GEM_CPU_PREP, drm_msm_gem_cpu_prep);
    OP(DRM_COMMAND_BASE + DRM_MSM_GEM_CPU_FINI, drm_msm_gem_cpu_fini);
    OP(DRM_COMMAND_BASE + DRM_MSM_GEM_MADVISE, drm_msm_gem_madvise);
    OP(DRM_COMMAND_BASE + DRM_MSM_GEM_SUBMIT, drm_msm_gem_submit);
    OP(DRM_COMMAND_BASE + DRM_MSM_WAIT_FENCE, drm_msm_wait_fence);
    OP(DRM_COMMAND_BASE + DRM_MSM_SUBMITQUEUE_NEW, drm_msm_submitqueue);
    case DRM_COMMAND_BASE + DRM_MSM_SUBMITQUEUE_CLOSE:
        need = (unsigned)sizeof(__u32);
        break;
    OP(DRM_COMMAND_BASE + DRM_MSM_SUBMITQUEUE_QUERY, drm_msm_submitqueue_query);
    OP(DRM_COMMAND_BASE + DRM_MSM_VM_BIND, drm_msm_vm_bind);
    default:
        return -38;
    }
#undef OP

    return e->size < need ? -22 : 0;
}

static __inline int MsmUserRange(__u64 address, __u64 bytes, __u64 exclusive_limit)
{
    /* 4-byte alignment (instead of 8) supports both 64-bit ARM64/ARM64X and 32-bit i686 WOW64 UMDs */
    return address && bytes && !(address & 3u) &&
           address < exclusive_limit && bytes <= exclusive_limit - address;
}

static __inline int MsmValidateSubmit(const struct drm_msm_gem_submit *a, __u64 limit,
                                      __u64 *bo_bytes, __u64 *cmd_bytes)
{
    __u32 allowed_flags = MSM_PIPE_3D0 | MSM_SUBMIT_NO_IMPLICIT |
                          MSM_SUBMIT_SYNCOBJ_IN | MSM_SUBMIT_SYNCOBJ_OUT;

    if (a->nr_bos > A740_SUBMIT_MAX_BOS || a->nr_cmds > A740_SUBMIT_MAX_CMDS || a->pad) {
        return -22;
    }
    if ((a->flags & ~allowed_flags) != 0 || (a->flags & 0xffu) != MSM_PIPE_3D0 ||
        a->queueid > 64u) {
        return -38;
    }
    if (a->nr_in_syncobjs > 64u || a->nr_out_syncobjs > 64u) {
        return -22;
    }
    if ((a->nr_in_syncobjs || a->nr_out_syncobjs) &&
        a->syncobj_stride < sizeof(struct drm_msm_gem_submit_syncobj)) {
        return -22;
    }
    if (a->nr_in_syncobjs && !MsmUserRange(a->in_syncobjs, (__u64)a->nr_in_syncobjs * a->syncobj_stride, limit)) {
        return -14;
    }
    if (a->nr_out_syncobjs && !MsmUserRange(a->out_syncobjs, (__u64)a->nr_out_syncobjs * a->syncobj_stride, limit)) {
        return -14;
    }
    if (a->nr_cmds == 0u) {
        /* Syncobj-only submit (e.g. Vulkan empty vkQueueSubmit signaling a fence/semaphore) */
        if (a->nr_bos != 0u) {
            return -22;
        }
        *bo_bytes = 0ULL;
        *cmd_bytes = 0ULL;
        return 0;
    }
    if (a->nr_bos == 0u) {
        return -22;
    }
    *bo_bytes = (__u64)a->nr_bos * sizeof(struct drm_msm_gem_submit_bo);
    *cmd_bytes = (__u64)a->nr_cmds * sizeof(struct drm_msm_gem_submit_cmd);
    if (!MsmUserRange(a->bos, *bo_bytes, limit) || !MsmUserRange(a->cmds, *cmd_bytes, limit)) {
        return -14;
    }
    return 0;
}

static __inline int MsmValidateSubmitBo(const struct drm_msm_gem_submit_bo *b)
{
    __u32 allowed = MSM_SUBMIT_BO_READ | MSM_SUBMIT_BO_WRITE |
                    MSM_SUBMIT_BO_DUMP | MSM_SUBMIT_BO_NO_IMPLICIT;
    return (!b->handle || (b->flags & ~allowed)) ? -22 : 0;
}

static __inline int MsmValidateSubmitCmd(const struct drm_msm_gem_submit_cmd *c,
                                       __u32 nr_bos, __u64 size, __u64 iova)
{
    if ((c->type != MSM_SUBMIT_CMD_BUF &&
         c->type != MSM_SUBMIT_CMD_IB_TARGET_BUF &&
         c->type != MSM_SUBMIT_CMD_CTX_RESTORE_BUF) ||
        c->nr_relocs != 0u) {
        return -38;
    }
    if (c->pad || c->submit_idx >= nr_bos || !c->size || (c->size & 3u) ||
        (c->submit_offset & 3u) || (iova & 3u) || c->submit_offset > size ||
        c->size > size - c->submit_offset || iova + size < iova) {
        return -22;
    }
    return 0;
}

static __inline int MsmValidateVmBind(const struct drm_msm_vm_bind *a, __u64 limit, __u64 *op_bytes)
{
    if (!a || !op_bytes) {
        return -22;
    }
    if (a->flags != 0u || a->pad != 0u || a->nr_ops > A740_VMBIND_MAX_OPS ||
        a->nr_in_syncobjs > 64u || a->nr_out_syncobjs > 64u) {
        return -22;
    }
    if ((a->nr_in_syncobjs || a->nr_out_syncobjs) &&
        a->syncobj_stride < sizeof(struct drm_msm_gem_submit_syncobj)) {
        return -22;
    }
    if (a->nr_in_syncobjs && !MsmUserRange(a->in_syncobjs, (__u64)a->nr_in_syncobjs * a->syncobj_stride, limit)) {
        return -14;
    }
    if (a->nr_out_syncobjs && !MsmUserRange(a->out_syncobjs, (__u64)a->nr_out_syncobjs * a->syncobj_stride, limit)) {
        return -14;
    }
    if (a->nr_ops == 0u) {
        *op_bytes = 0ULL;
        return 0;
    }
    *op_bytes = (__u64)a->nr_ops * sizeof(struct drm_msm_vm_bind_op);
    if (!MsmUserRange(a->ops, *op_bytes, limit)) {
        return -14;
    }
    return 0;
}
