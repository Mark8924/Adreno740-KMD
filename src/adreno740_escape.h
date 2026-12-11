/*
 * Escape protocol between Mesa Freedreno/Turnip WDDM UMD and Adreno 740 KMD.
 * Wire-compatible with the Mesa Freedreno WDDM escape ABI.
 */
#ifndef ADRENO740_ESCAPE_H
#define ADRENO740_ESCAPE_H

#define TOPAZGPU_ESC_MAGIC    0x55504754u /* 'TGPU' */
#define TOPAZGPU_ESC_MAX_DATA 1024

#define TOPAZGPU_NR_GEM_CLOSE               0x09
#define TOPAZGPU_NR_GEM_FLINK               0x0a
#define TOPAZGPU_NR_GEM_OPEN                0x0b
#define TOPAZGPU_NR_GET_CAP                 0x0c
#define TOPAZGPU_NR_SYNCOBJ_CREATE          0xbf
#define TOPAZGPU_NR_SYNCOBJ_DESTROY         0xc0
#define TOPAZGPU_NR_SYNCOBJ_HANDLE_TO_FD    0xc1
#define TOPAZGPU_NR_SYNCOBJ_FD_TO_HANDLE    0xc2
#define TOPAZGPU_NR_SYNCOBJ_WAIT            0xc3
#define TOPAZGPU_NR_SYNCOBJ_RESET           0xc4
#define TOPAZGPU_NR_SYNCOBJ_SIGNAL          0xc5
#define TOPAZGPU_NR_SYNCOBJ_TIMELINE_WAIT   0xca
#define TOPAZGPU_NR_SYNCOBJ_QUERY           0xcb
#define TOPAZGPU_NR_SYNCOBJ_TRANSFER        0xcc
#define TOPAZGPU_NR_SYNCOBJ_TIMELINE_SIGNAL 0xcd
#define TOPAZGPU_NR_VERSION                 0x1000
#define TOPAZGPU_NR_MMAP                    0x1001
#define TOPAZGPU_NR_MUNMAP                  0x1002
#define TOPAZGPU_NR_GEM_BY_IOVA             0x1003
#define TOPAZGPU_NR_SCANOUT_HINT            0x1004
#define TOPAZGPU_NR_WAIT_SCANOUT_IDLE       0x1005
#define TOPAZGPU_NR_GET_MEM_STATS           0x1006

struct topazgpu_wait_scanout_idle {
    unsigned handle;
    unsigned timeout_ms;
};

struct topazgpu_mem_stats {
    unsigned long long bo_bytes;
    unsigned long long dontneed_bytes;
    unsigned long long max_bo_bytes;
    unsigned int bo_count;
    unsigned int reserved;
};

struct topazgpu_version {
    int major, minor, patch;
    char name[16];
};

struct topazgpu_mmap {
    unsigned long long offset;
    unsigned long long size;
    unsigned long long addr;
};

struct topazgpu_gem_by_iova {
    unsigned long long iova;
    unsigned handle;
    unsigned offset;
};

struct topazgpu_escape {
    unsigned magic;
    unsigned nr;
    unsigned size;
    int ret;
    unsigned char data[TOPAZGPU_ESC_MAX_DATA];
};

#define TOPAZGPU_ALLOC_MAGIC         0x41475054u /* 'TPGA' */
#define TOPAZGPU_ALLOC_UMD           0
#define TOPAZGPU_ALLOC_SHAREDPRIMARY 1
#define TOPAZGPU_ALLOC_SHADOW        2
#define TOPAZGPU_ALLOC_STAGING       3
#define TOPAZGPU_ALLOC_GDI           4
#define TOPAZGPU_ALLOC_SYSMEM        5
#define TOPAZGPU_ALLOC_F_PRIMARY     0x1
#define TOPAZGPU_ALLOC_F_D3D12       0x2
#define TOPAZGPU_ALLOC_F_PRESENT     0x4

struct topazgpu_alloc {
    unsigned magic;
    unsigned kind;
    unsigned width, height, pitch;
    unsigned format;
    unsigned bo;
    unsigned bo_offset;
    unsigned size;
    unsigned vidpn;
    unsigned flags;
    unsigned reserved[5];
};

#endif
