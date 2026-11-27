/*
 * a7r3_platform_r3_v310.c — Instruction-Verified Split-OS Adapter for ILCE-7RM3 v3.10
 *
 * Compiles cleanly for CXD90045 ("Astra") ARMv7 Thumb-2 (`thumbv7-none-eabi
 * -mcpu=cortex-a9 -ffreestanding -fno-builtin`) as well as host 64-bit C11
 * verification tests, with zero external / libgcc symbol dependencies.
 *
 * License: MIT License (100% Clean-Room)
 */

#include "../include/a7r3_platform_r3_v310.h"

/* ============================================================================
 * Resident Cave Sections (Placed deterministically by `linker/a7r3_liro_cave.ld`)
 *   0x647EC000 (PA 0x047EC000): g_a7r3_cave_header      (64 B)
 *   0x647EC040 (PA 0x047EC040): g_a7r3_shared_ring_ctrl (128 B = 2 x 64B cache lines)
 *   0x647ED000 (PA 0x047ED000): g_a7r3_cave_recorder & g_a7r3_cave_ctx (4KB aligned)
 * ============================================================================ */

#if (defined(__GNUC__) || defined(__clang__)) && defined(__ELF__)
#define A7R3_SEC_HEADER    __attribute__((section(".a7r3_header"), used, aligned(64)))
#define A7R3_SEC_RING_CTRL __attribute__((section(".a7r3_ring_ctrl"), used, aligned(64)))
#define A7R3_SEC_STATE     __attribute__((section(".a7r3_state"), used))
#elif defined(__GNUC__) || defined(__clang__)
#define A7R3_SEC_HEADER    __attribute__((used, aligned(64)))
#define A7R3_SEC_RING_CTRL __attribute__((used, aligned(64)))
#define A7R3_SEC_STATE     __attribute__((used))
#else
#define A7R3_SEC_HEADER
#define A7R3_SEC_RING_CTRL
#define A7R3_SEC_STATE
#endif

A7R3_SEC_RING_CTRL A7R3CrawRingCtrl    g_a7r3_shared_ring_ctrl;
A7R3_SEC_STATE     A7R3CrawRecorder    g_a7r3_cave_recorder;
A7R3_SEC_STATE     A7R3R3V310TargetCtx g_a7r3_cave_ctx;
A7R3_SEC_STATE     static volatile uintptr_t *g_a7r3_hooked_slot_ptr;
A7R3_SEC_STATE     static volatile uintptr_t  g_a7r3_hooked_orig_fn;

A7R3_SEC_HEADER const A7R3CaveResidentHeader g_a7r3_cave_header = {
    .magic            = A7R3_CAVE_HEADER_MAGIC,
    .abi_version      = 2U,
    .cave_vma_base    = (uint32_t)A7R3_AVCAM_VMA_CAVE_START,
    .ring_ctrl_pa     = (uint32_t)A7R3_AVCAM_PA_RING_CTRL,
    .ring_ctrl_vma    = (uint32_t)A7R3_AVCAM_VMA_RING_CTRL,
#if defined(__arm__) && defined(__ELF__)
    .isr_irq0f_vma    = (uint32_t)(uintptr_t)&a7r3_r3v310_dfe_irq0f_isr,
    .tick_entry_vma   = (uint32_t)(uintptr_t)&a7r3_r3v310_cave_periodic_tick,
    .hook_wrapper_vma = (uint32_t)(uintptr_t)&a7r3_r3v310_hooked_slot_passthrough,
    .boot_default_vma = (uint32_t)(uintptr_t)&a7r3_r3v310_cave_boot_and_hook_default,
#else
    .isr_irq0f_vma    = 0U,
    .tick_entry_vma   = 0U,
    .hook_wrapper_vma = 0U,
    .boot_default_vma = 0U,
#endif
    .default_slot_vma = (uint32_t)A7R3_VMA_LIRO_TICK_SLOT_YCPIN,
    .default_orig_vma = (uint32_t)A7R3_VMA_LIRO_TICK_ORIG_YCPIN,
    .reserved_pad     = { 0U }
};

/* ============================================================================
 * Minimal Freestanding Helpers & ARMv7 Heterogeneous Cache Maintenance
 * ============================================================================ */

static void v310_memzero(void *dst, size_t n) {
    uint8_t *p = (uint8_t *)dst;
    for (size_t i = 0; i < n; ++i) {
        p[i] = 0U;
    }
}

static void v310_memcpy(void *dst, const void *src, size_t n) {
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    for (size_t i = 0; i < n; ++i) {
        d[i] = s[i];
    }
}

static uint32_t v310_udivmod32(uint32_t num, uint32_t den, uint32_t *out_rem) {
    if (den == 0U) {
        if (out_rem) *out_rem = 0U;
        return 0U;
    }
    uint32_t quot = 0U, rem = 0U;
    for (int bit = 31; bit >= 0; --bit) {
        rem = (rem << 1) | ((num >> bit) & 1U);
        if (rem >= den) {
            rem  -= den;
            quot |= (1UL << bit);
        }
    }
    if (out_rem) *out_rem = rem;
    return quot;
}

static size_t v310_append_str(char *dst, size_t cap, size_t pos, const char *s) {
    if (!s || cap == 0U || pos >= cap - 1U) return pos;
    while (*s != '\0' && pos < cap - 1U) {
        dst[pos++] = *s++;
    }
    dst[pos] = '\0';
    return pos;
}

static size_t v310_append_u32_pad(char *dst, size_t cap, size_t pos, uint32_t val, uint32_t width) {
    char tmp[12];
    uint32_t len = 0U;
    if (val == 0U) {
        tmp[len++] = '0';
    } else {
        while (val > 0U && len < sizeof(tmp)) {
            uint32_t rem = 0U;
            val = v310_udivmod32(val, 10U, &rem);
            tmp[len++] = (char)('0' + rem);
        }
    }
    while (len < width && len < sizeof(tmp)) tmp[len++] = '0';
    while (len > 0U && pos + 1U < cap) dst[pos++] = tmp[--len];
    if (cap > 0U) dst[pos < cap ? pos : cap - 1U] = '\0';
    return pos;
}

#if defined(__GNUC__) || defined(__clang__)
#define V310_LOAD_ACQ(ptr)       __atomic_load_n((ptr), __ATOMIC_ACQUIRE)
#define V310_STORE_REL(ptr, val) __atomic_store_n((ptr), (val), __ATOMIC_RELEASE)
#else
#define V310_LOAD_ACQ(ptr)       (*(ptr))
#define V310_STORE_REL(ptr, val) (*(ptr) = (val))
#endif

/* Clean Producer Cache Line 0 (+0x00..+0x3F) & Invalidate Consumer Cache Line 1 (+0x40..+0x7F)
 * across BOTH Cortex-A9 L1 `cpu_cache` AND outer ARM PL310 L2 `outer_cache` via `/kmod/liro.ko`'s
 * verified `cache_flush_range` (`0x635E4945`) & `cache_inv_range` (`0x635E4961`)!
 * Crucial when `im.elf` maps `/dev/mem` (`PA 0x047EC040`) with `O_SYNC` uncached. */
#if defined(__arm__) && !defined(__linux__)
static uint32_t v310_ctrl_phys_addr(const A7R3CrawRingCtrl *ctrl) {
    if (ctrl == &g_a7r3_shared_ring_ctrl) {
        return (uint32_t)A7R3_AVCAM_PA_RING_CTRL;
    }
    const a7r3_liro_virt_to_phys_fn va_to_pa =
        (a7r3_liro_virt_to_phys_fn)(uintptr_t)A7R3_VMA_LIRO_VA_TO_PHYS;
    return va_to_pa((const void *)ctrl);
}
#endif

static void v310_sync_producer_cacheline(const A7R3CrawRingCtrl *ctrl) {
#if defined(__arm__) && !defined(__linux__)
    uint32_t pa_cl0 = v310_ctrl_phys_addr(ctrl);
    if (pa_cl0 != 0U) {
        const a7r3_liro_cache_op_fn flush_fn =
            (a7r3_liro_cache_op_fn)(uintptr_t)A7R3_VMA_LIRO_CACHE_FLUSH;
        __asm__ volatile("dsb sy" ::: "memory");
        flush_fn(pa_cl0, 64U);
        __asm__ volatile("dsb sy" ::: "memory");
    }
#else
    (void)ctrl;
#endif
}

static void v310_invalidate_consumer_cacheline(const A7R3CrawRingCtrl *ctrl) {
#if defined(__arm__) && !defined(__linux__)
    uint32_t pa_cl0 = v310_ctrl_phys_addr(ctrl);
    if (pa_cl0 != 0U) {
        const a7r3_liro_cache_op_fn inv_fn =
            (a7r3_liro_cache_op_fn)(uintptr_t)A7R3_VMA_LIRO_CACHE_INV;
        __asm__ volatile("dsb sy" ::: "memory");
        inv_fn(pa_cl0 + 64U, 64U);
        __asm__ volatile("dsb sy" ::: "memory");
    }
#else
    (void)ctrl;
#endif
}

/* Boot-time full 128B flush + Line-1 invalidation after `v310_memzero`: ensures zero dirty
 * bytes remain in `LIRO` L1/PL310 for Consumer Line 1 (`+0x40..+0x7F`) so natural cache eviction
 * can NEVER overwrite `im.elf`'s `O_SYNC` uncached `host_cmd` writes in physical DDR0! */
static void v310_init_flush_both_cachelines(const A7R3CrawRingCtrl *ctrl) {
#if defined(__arm__) && !defined(__linux__)
    uint32_t pa_cl0 = v310_ctrl_phys_addr(ctrl);
    if (pa_cl0 != 0U) {
        const a7r3_liro_cache_op_fn flush_fn =
            (a7r3_liro_cache_op_fn)(uintptr_t)A7R3_VMA_LIRO_CACHE_FLUSH;
        const a7r3_liro_cache_op_fn inv_fn =
            (a7r3_liro_cache_op_fn)(uintptr_t)A7R3_VMA_LIRO_CACHE_INV;
        __asm__ volatile("dsb sy" ::: "memory");
        flush_fn(pa_cl0, 128U);
        inv_fn(pa_cl0 + 64U, 64U);
        __asm__ volatile("dsb sy" ::: "memory");
    }
#else
    (void)ctrl;
#endif
}

/* ============================================================================
 * 1. LIRO Kernel-Space Memory (`DmmAlloc` 5-arg Non-Blocking ABI) & CamAif/CamRdc
 * ============================================================================ */

/* Verified 240 MiB / 200 MiB / 150 MiB `:uc` candidate pool IDs from `DmmConfig.bin` */
static const uint16_t k_r3v310_dmm_pool_candidates[] = {
    A7R3_DMM_RAW_POOL_ID,    /* 0x0321: 240.00 MiB (rec 0x45C) */
    A7R3_DMM_RAW_POOL_ALT_0, /* 0x02BC: 240.00 MiB (rec 0x3D1) */
    A7R3_DMM_RAW_POOL_ALT_1, /* 0x0342: 240.00 MiB (rec 0x483) */
    A7R3_DMM_RAW_POOL_ALT_2, /* 0x0336: 240.00 MiB (rec 0x474) */
    A7R3_DMM_RAW_POOL_ALT_3, /* 0x036E: 200.00 MiB (rec 0x4B0) */
    A7R3_DMM_RAW_POOL_ALT_4  /* 0x0372: 150.00 MiB (rec 0x4B4) */
};

/* Populate default hardware VMA symbol table when running on real `LIRO` (`av-cam.bin`) */
static void r3v310_get_liro_syms(const A7R3R3V310TargetCtx *tc, A7R3LiroKernelSymtab *out) {
    if (tc && tc->has_custom_liro_syms) {
        v310_memcpy(out, &tc->liro_syms, sizeof(*out));
        return;
    }
    out->dmm_alloc           = (a7r3_liro_dmm_alloc_fn)(uintptr_t)A7R3_VMA_LIRO_DMM_ALLOC;
    out->dmm_free            = (a7r3_liro_dmm_free_fn)(uintptr_t)A7R3_VMA_LIRO_DMM_FREE;
    out->phys_to_noncache    = (a7r3_liro_phys_to_virt_fn)(uintptr_t)A7R3_VMA_LIRO_PHYS_TO_NONCACHE;
    out->phys_to_va          = (a7r3_liro_phys_to_virt_fn)(uintptr_t)A7R3_VMA_LIRO_PHYS_TO_VA;
    out->phys_to_cache       = (a7r3_liro_phys_to_virt_fn)(uintptr_t)A7R3_VMA_LIRO_PHYS_TO_CACHE;
    out->camrdc_setup        = (a7r3_camrdc_setup_fn)(uintptr_t)A7R3_VMA_CAMRDC0_SETUP;
    out->build_transfer_ring = (a7r3_build_transfer_ring_fn)(uintptr_t)A7R3_VMA_BUILD_TRANSFER_RING;
    out->subdma_set_window   = (a7r3_aif_subdma_set_window_fn)(uintptr_t)A7R3_VMA_AIF_SUBDMA_SET_WINDOW;
    out->subdma_set_trig     = (a7r3_aif_subdma_set_trig_fn)(uintptr_t)A7R3_VMA_AIF_SUBDMA_SET_TRIG;
    out->subdma_set_thresh   = (a7r3_aif_subdma_set_thresh_fn)(uintptr_t)A7R3_VMA_AIF_SUBDMA_SET_THRESH;
    out->subdma_get_cur      = (a7r3_aif_subdma_get_cur_fn)(uintptr_t)A7R3_VMA_AIF_SUBDMA_GET_CUR;
    out->camaif_start        = (a7r3_camaif_method_void_fn)(uintptr_t)A7R3_VMA_CAMAIF_START;
    out->camaif_stop_trig    = (a7r3_camaif_method_void_fn)(uintptr_t)A7R3_VMA_CAMAIF_STOP_TRIG_MASK;
    out->camaif_stop         = (a7r3_camaif_method_void_fn)(uintptr_t)A7R3_VMA_CAMAIF_STOP;
    out->trig_irq_en         = (a7r3_dfecore_irq_ctl_fn)(uintptr_t)A7R3_VMA_CAMAIF_TRIG_IRQ_EN;
    out->trig_irq_mask       = (a7r3_dfecore_irq_ctl_fn)(uintptr_t)A7R3_VMA_CAMAIF_TRIG_IRQ_MASK;
    out->query_sensor_geom   = NULL;
    out->query_lpcm_ring     = NULL;
}

static void r3v310_extract_camaif_children(const A7R3R3V310TargetCtx *tc,
                                           void *camaif_this,
                                           void **out_sub_dma,
                                           void **out_cam_rdc0) {
    *out_sub_dma  = NULL;
    *out_cam_rdc0 = NULL;
    if (!camaif_this) {
        return;
    }
#if UINTPTR_MAX > 0xFFFFFFFFUL
    if (tc && tc->has_custom_liro_syms) {
        A7R3HostSimCamAif *sim = (A7R3HostSimCamAif *)camaif_this;
        *out_sub_dma  = (void *)sim->sub_dma;
        *out_cam_rdc0 = sim->cam_rdc0;
        return;
    }
#else
    (void)tc;
#endif
    uint8_t *aif_bytes = (uint8_t *)camaif_this;
    v310_memcpy(out_sub_dma,  aif_bytes + 0x0CU, sizeof(void *));
    v310_memcpy(out_cam_rdc0, aif_bytes + 0x10U, sizeof(void *));
}

static uint32_t r3v310_try_alloc_single_pool(A7R3R3V310TargetCtx *tc,
                                             uint16_t pool_id,
                                             uint32_t bytes,
                                             uint32_t align,
                                             void **out_cpu_ptr) {
    A7R3LiroKernelSymtab syms;
    r3v310_get_liro_syms(tc, &syms);

    /*
     * SAFETY CRITICAL: Pass `timeout = A7R3_DMM_TMO_POLL_NONBLOCK (0)` — NEVER `-1` (`TMO_FEVR`)!
     * `kemco.txt` enables `wdt.timeout=500` (500ms hardware watchdog).
     * Try `size = bytes` first (sub-allocatable pool); if rejected, immediately try `size = 0U`
     * (whole fixed `DmmConfig.bin` record allocation, matching `0x31CDC2` & `0x31DF8A`!).
     */
    const uint32_t req_sizes[2] = { bytes, 0U };
    for (uint32_t attempt = 0U; attempt < 2U; ++attempt) {
        v310_memzero(&tc->active_dmm_blk, sizeof(tc->active_dmm_blk));
        tc->active_dmm_blk.blk_handle = A7R3_DMM_INVALID_HANDLE;

        int32_t err = syms.dmm_alloc((uint32_t)pool_id, req_sizes[attempt], 1U,
                                     A7R3_DMM_TMO_POLL_NONBLOCK, &tc->active_dmm_blk);
        if (err != 0 || tc->active_dmm_blk.blk_handle == A7R3_DMM_INVALID_HANDLE) {
            continue;
        }

        /* `err == 0`: DMM allocated `blk_handle`! ANY validation failure MUST call
         * `DmmFree(blk_handle, 0)` (`0x63D2601B`) so fragmented/undersized blocks NEVER leak! */
        uint32_t pa        = tc->active_dmm_blk.phys_addr; /* Verified @ +0x10 (`0x31CDEC`) */
        uint32_t ext0_size = tc->active_dmm_blk.byte_size; /* Verified @ +0x14 (`0x31CDF4`) */

        if (tc->active_dmm_blk.num_extents < 1U || pa == 0U ||
            ext0_size < bytes || pa > (0xFFFFFFFFUL - bytes) ||
            (pa & (align - 1U)) != 0U) {
            (void)syms.dmm_free((uint32_t)tc->active_dmm_blk.blk_handle, 0U);
            continue;
        }

        /* Resolve kernel VA: `:uc` noncache (`0x635E497D`) -> `arch_phys_to_va` (`0x635E49D1`)
         * -> cached (`0x635E4999`, which returns NULL on `:uc` pools!). */
        void *va = syms.phys_to_noncache ? syms.phys_to_noncache(pa) : NULL;
        if (!va && syms.phys_to_va) {
            va = syms.phys_to_va(pa);
        }
        if (!va && syms.phys_to_cache) {
            va = syms.phys_to_cache(pa);
        }
        if (!va) {
            (void)syms.dmm_free((uint32_t)tc->active_dmm_blk.blk_handle, 0U);
            continue;
        }

        tc->dmm_allocated     = true;
        tc->active_pool_id    = pool_id;
        tc->active_ring_pa    = pa;
        tc->active_ring_va    = (uint8_t *)va;
        tc->active_ring_bytes = ext0_size;
        *out_cpu_ptr          = va;
        return pa;
    }

    v310_memzero(&tc->active_dmm_blk, sizeof(tc->active_dmm_blk));
    return 0U;
}

static void r3v310_free_ring_uc(void *ctx, uint32_t phys_addr, void *cpu_ptr, uint32_t bytes);

static uint32_t r3v310_alloc_ring_uc(void *ctx, uint16_t pool_id, uint32_t bytes,
                                     uint32_t align, void **out_cpu_ptr) {
    A7R3R3V310TargetCtx *tc = (A7R3R3V310TargetCtx *)ctx;
    if (!tc || tc->dma_quarantined || !out_cpu_ptr || bytes == 0U || align == 0U ||
        (align & (align - 1U)) != 0U) {
        return 0U;
    }
    if (tc->dmm_allocated) {
        /* Defensive leak guard: never orphan an existing DMM block on unexpected re-alloc */
        r3v310_free_ring_uc(tc, tc->active_ring_pa, tc->active_ring_va, tc->active_ring_bytes);
    }
    *out_cpu_ptr          = NULL;
    tc->dmm_allocated     = false;
    tc->active_pool_id    = 0U;
    tc->active_ring_pa    = 0U;
    tc->active_ring_va    = NULL;
    tc->active_ring_bytes = 0U;

    uint32_t pa = r3v310_try_alloc_single_pool(tc, pool_id, bytes, align, out_cpu_ptr);
    if (pa != 0U) {
        return pa;
    }

    /* When called with primary RAW pool ID, automatically probe all verified 240/200/150 MiB
     * `:uc` candidate pools from `DmmConfig.bin` non-blockingly (`TMO_POL = 0`)! */
    if (pool_id == A7R3_DMM_RAW_POOL_ID) {
        const size_t n_cand = sizeof(k_r3v310_dmm_pool_candidates) /
                              sizeof(k_r3v310_dmm_pool_candidates[0]);
        for (size_t i = 0U; i < n_cand; ++i) {
            uint16_t cand = k_r3v310_dmm_pool_candidates[i];
            if (cand == pool_id) {
                continue;
            }
            pa = r3v310_try_alloc_single_pool(tc, cand, bytes, align, out_cpu_ptr);
            if (pa != 0U) {
                return pa;
            }
        }
    }
    return 0U;
}

static void r3v310_free_ring_uc(void *ctx, uint32_t phys_addr, void *cpu_ptr, uint32_t bytes) {
    A7R3R3V310TargetCtx *tc = (A7R3R3V310TargetCtx *)ctx;
    (void)phys_addr;
    (void)cpu_ptr;
    (void)bytes;
    if (!tc || !tc->dmm_allocated || tc->dma_quarantined) {
        return;
    }
    /* Verified @ `0x31CEFA..0x31CF06`: real `DmmFree` (`0x63D2601B`) takes `(blk_handle, 0)`! */
    A7R3LiroKernelSymtab syms;
    r3v310_get_liro_syms(tc, &syms);
    (void)syms.dmm_free((uint32_t)tc->active_dmm_blk.blk_handle, 0U);
    v310_memzero(&tc->active_dmm_blk, sizeof(tc->active_dmm_blk));
    tc->dmm_allocated     = false;
    tc->active_pool_id    = 0U;
    tc->active_ring_pa    = 0U;
    tc->active_ring_va    = NULL;
    tc->active_ring_bytes = 0U;
}

/* Safe no-op: real hardware programs CamRdc & SubDMA strictly via verified C++ methods below! */
static void r3v310_mmio_noop(void *ctx, uint32_t mmio_addr, uint32_t value) {
    (void)ctx;
    (void)mmio_addr;
    (void)value;
}

/* Instruction-verified Port 5 `CamRdc0` + `AifSubDma` VSYNC-Exact 3D Ring Setup
 * (`0x1D07D8..0x1D0876`, `0x1D55E4`, `0x70A42A`, `0x7093AC`, `0x7092B0`, `0x70947E`):
 *
 *   CRITICAL HARDWARE INVARIANT:
 *   Port 5 sensor readout pushes `sensor_w * sensor_h` bytes on EVERY VSYNC (`0x63E02DDC`:
 *   `2656 * 1542 = 4,095,552 B`; `0x63E0C518`: `4032 * 2277 = 9,180,864 B`), and neither
 *   `CamRdc0` nor `AifSubDma` drops trailing sensor lines. Programming `1536` lines directly
 *   would spill 6 residual lines (`15,936 B`) per frame into the next slot (vertical rolling!).
 *   Instead, we program `CamRdc0` + `AifSubDma` for full `sensor_w x sensor_h` VSYNC frames
 *   and set `win.frame_step_bytes = slot_bytes - raw_bytes` (`+448 B` @ 2.6K -> `4,096,000 B`
 *   = `1000 * 4096 B` per slot; `+2,368 B` @ 4K -> `9,183,232 B` = `2242 * 4096 B` per slot),
 *   locking EVERY slot to an exact 4096-byte ADMA2 page boundary with zero vertical drift! */
static int r3v310_program_port5_ring(const A7R3R3V310TargetCtx *tc,
                                     void *camaif_this,
                                     const A7R3CrawPresetDesc *preset,
                                     uint32_t ring_pa,
                                     uint32_t ring_frames) {
    if (!camaif_this || !preset || ring_pa == 0U || ring_frames < 2U ||
        (ring_pa & (A7R3_PAGE_ALIGN_BYTES - 1U)) != 0U) {
        return -1;
    }

    const uint32_t sw         = (uint32_t)preset->sensor_w;
    const uint32_t sh         = (uint32_t)preset->sensor_h;
    const uint32_t raw_bytes  = sw * sh;
    const uint32_t slot_bytes = A7R3_HW_SLOT_BYTES(sw, sh);
    const uint32_t pad_bytes  = slot_bytes - raw_bytes;

    /* `0x1CED80` requires all 3D DMA byte steps to be exact multiples of 8 bytes (`& 7 == 0`) */
    if (sw == 0U || sh == 0U || (sw & 0x1FU) != 0U || (pad_bytes & 0x7U) != 0U ||
        slot_bytes == 0U || slot_bytes > (0xFFFFFFFFUL / ring_frames) ||
        ring_pa > (0xFFFFFFFFUL - (slot_bytes * ring_frames))) {
        return -1;
    }

    A7R3LiroKernelSymtab syms;
    r3v310_get_liro_syms(tc, &syms);

    void *sub_dma  = NULL;
    void *cam_rdc0 = NULL;
    r3v310_extract_camaif_children(tc, camaif_this, &sub_dma, &cam_rdc0);
    if (!sub_dma) {
        return -2;
    }

    /* Step 1: Program CamRdc0 for full VSYNC (`encType=2`, `sensor_w x sensor_h`) */
    if (cam_rdc0) {
        A7R3CamRdcSetupParam rdc_cfg;
        v310_memzero(&rdc_cfg, sizeof(rdc_cfg));
        rdc_cfg.enc_type     = A7R3_CRAW_ENC_TYPE;
        rdc_cfg.width_px     = sw;
        rdc_cfg.height_lines = sh;
        syms.camrdc_setup(cam_rdc0, &rdc_cfg);
    }

    /* Step 2: Build 40-byte 3D ring descriptor (`0x70A42A`) + 4KB page-aligned inter-frame pad */
    A7R3AifRingWindow win;
    v310_memzero(&win, sizeof(win));

    int32_t ok = syms.build_transfer_ring(camaif_this,
                                          ring_pa,     /* r1: base physical address (4KB aligned) */
                                          sw,          /* r2: line stride bytes (1B/px) */
                                          0U,          /* r3: x_off_bytes */
                                          sw,          /* [sp+0x00]: active line_bytes */
                                          sh,          /* [sp+0x04]: full VSYNC height_lines */
                                          0U,          /* [sp+0x08]: v_step_minus1 (contiguous) */
                                          &win,        /* [sp+0x0C]: 40-byte output struct! */
                                          ring_frames, /* [sp+0x10]: 64 / 32 / 16 frames */
                                          0U);         /* [sp+0x14]: y_off_lines */
    if (ok != 1) {
        return -3;
    }

    /* Apply 4KB-slot tail pad (`+448` @ 2.6K, `+2368` @ 4K) & exact two's-complement wrap back to Slot 0 */
    win.frame_step_bytes     = pad_bytes;
    win.ring_wrap_step_bytes = 0U - (((ring_frames - 1U) * slot_bytes) + raw_bytes);
    win.outer_repeat_minus_1 = A7R3_CAMAIF_OUTER_REPEAT_INF;

    /* Step 3: Commit 3D ring window, trigger (`0, 1`), and FIFO thresholds (`0, 0`) (`0x1D083E..0x1D0872`) */
    syms.subdma_set_window(sub_dma, &win);
    syms.subdma_set_trig(sub_dma, 0U, 1U);
    syms.subdma_set_thresh(sub_dma, 0U, 0U);
    return 0;
}

static int r3v310_camaif_setup_ring(void *ctx, uint8_t drive_mode, uint32_t ring_pa,
                                    uint32_t frame_bytes, uint32_t ring_frames,
                                    uint16_t outer_repeat) {
    A7R3R3V310TargetCtx *tc = (A7R3R3V310TargetCtx *)ctx;
    (void)outer_repeat;
    if (!tc || !tc->camaif_port5_this) {
        return -1;
    }
    /* Match preset strictly from `(drive_mode, frame_bytes)` or 4KB-padded hardware `slot_bytes` */
    const A7R3CrawPresetDesc *matched = NULL;
    for (uint32_t i = 0U; i < (uint32_t)A7R3_PRESET_COUNT; ++i) {
        const A7R3CrawPresetDesc *p = a7r3_craw_get_preset((A7R3CrawPresetId)i);
        if (p && p->drive_mode == drive_mode &&
            (p->frame_bytes == frame_bytes ||
             A7R3_HW_SLOT_BYTES(p->sensor_w, p->sensor_h) == frame_bytes)) {
            matched = p;
            break;
        }
    }
    if (!matched) {
        return -1;
    }
    return r3v310_program_port5_ring(tc, tc->camaif_port5_this, matched, ring_pa, ring_frames);
}

static void r3v310_camaif_enable_irq(void *ctx, uint8_t dfe_irq_num) {
    A7R3R3V310TargetCtx *tc = (A7R3R3V310TargetCtx *)ctx;
    A7R3LiroKernelSymtab syms;
    r3v310_get_liro_syms(tc, &syms);
    if (syms.trig_irq_en) {
        syms.trig_irq_en((uint32_t)dfe_irq_num);
    }
}

static int r3v310_camaif_start(void *ctx) {
    A7R3R3V310TargetCtx *tc = (A7R3R3V310TargetCtx *)ctx;
    if (!tc || !tc->camaif_port5_this) {
        return -1;
    }
    A7R3LiroKernelSymtab syms;
    r3v310_get_liro_syms(tc, &syms);
    syms.camaif_start(tc->camaif_port5_this);
    return 0;
}

static void r3v310_camaif_stop(void *ctx) {
    A7R3R3V310TargetCtx *tc = (A7R3R3V310TargetCtx *)ctx;
    if (!tc || !tc->camaif_port5_this) {
        return;
    }
    A7R3LiroKernelSymtab syms;
    r3v310_get_liro_syms(tc, &syms);
    syms.camaif_stop_trig(tc->camaif_port5_this);
    syms.camaif_stop(tc->camaif_port5_this);
#if UINTPTR_MAX > 0xFFFFFFFFUL
    if (tc->has_custom_liro_syms) {
        ((A7R3HostSimCamAif *)tc->camaif_port5_this)->started_flag = 0U;
        return;
    }
#endif
    ((uint8_t *)tc->camaif_port5_this)[0x14] = 0U;
}

static void r3v310_camaif_mask_irq(void *ctx, uint8_t dfe_irq_num) {
    A7R3R3V310TargetCtx *tc = (A7R3R3V310TargetCtx *)ctx;
    A7R3LiroKernelSymtab syms;
    r3v310_get_liro_syms(tc, &syms);
    if (syms.trig_irq_mask) {
        syms.trig_irq_mask((uint32_t)dfe_irq_num);
    }
}

/* ============================================================================
 * 2. Dedicated Split-OS Domain A: `LIRO` Kernel Producer (`av-cam.bin`)
 * ============================================================================ */

A7R3Status a7r3_check_v310_preflight_words(uint32_t camaif_vptr,
                                           uint8_t camaif_port_id,
                                           const void *sub_dma_ptr,
                                           const uint32_t vtbl_words[5],
                                           const uint16_t port5_desc_words[5]) {
    if (!sub_dma_ptr || !vtbl_words || !port5_desc_words) {
        return A7R3_ERR_INVALID_ARG;
    }
    if (camaif_vptr != (uint32_t)A7R3_VMA_CAMAIF_VTABLE ||
        camaif_port_id != A7R3_CAMAIF_PORT5_ID) {
        return A7R3_ERR_FW_MISMATCH;
    }
    if (vtbl_words[0] != (uint32_t)A7R3_VMA_CAMAIF_START ||
        vtbl_words[1] != (uint32_t)A7R3_VMA_CAMAIF_STOP_TRIG_MASK ||
        vtbl_words[2] != (uint32_t)A7R3_VMA_CAMAIF_STOP ||
        vtbl_words[3] != (uint32_t)A7R3_VMA_CAMAIF_NOP_SLOT3 ||
        vtbl_words[4] != (uint32_t)A7R3_VMA_CAMAIF_PREPARE_CTX) {
        return A7R3_ERR_FW_MISMATCH;
    }
    if (port5_desc_words[0] != 2656U || port5_desc_words[1] != 0U ||
        port5_desc_words[2] != 0U    || port5_desc_words[3] != 2656U ||
        port5_desc_words[4] != 1542U) {
        return A7R3_ERR_FW_MISMATCH;
    }
    return A7R3_OK;
}

static A7R3Status r3v310_verify_boot_v310_rom(const void *camaif_port5_this) {
    if (!camaif_port5_this) {
        return A7R3_ERR_INVALID_ARG;
    }
#if defined(__arm__) && !defined(__linux__)
    const uint32_t *vtbl = (const uint32_t *)(uintptr_t)A7R3_VMA_CAMAIF_VTABLE;
    const uint16_t *desc = (const uint16_t *)(uintptr_t)A7R3_VMA_PORT5_DESC_26K;
    uint32_t got_inst    = 0U;
    v310_memcpy(&got_inst, (const void *)(uintptr_t)A7R3_VMA_CAMAIF_PORT5_GOT, sizeof(uint32_t));
    if (got_inst != (uint32_t)A7R3_VMA_CAMAIF_PORT5_INST) {
        return A7R3_ERR_FW_MISMATCH;
    }
    const uint8_t *obj = (const uint8_t *)camaif_port5_this;
    uint32_t vptr      = 0U;
    v310_memcpy(&vptr, obj + 0x00U, sizeof(uint32_t));
    if (vptr == 0U &&
        (uintptr_t)camaif_port5_this == (uintptr_t)A7R3_VMA_CAMAIF_PORT5_INST) {
        /* Early `ORIL` boot before `DFECore::GetInstance` (`0x63791C6D`) constructed `0x641FDC3C`:
         * still validate all 5 `.rodata` vtable slots & Port 5 sensor geometry words! */
        int dummy_subdma = 1;
        return a7r3_check_v310_preflight_words((uint32_t)A7R3_VMA_CAMAIF_VTABLE,
                                               A7R3_CAMAIF_PORT5_ID,
                                               &dummy_subdma, vtbl, desc);
    }
    void *sub_dma = NULL;
    v310_memcpy(&sub_dma, obj + 0x0CU, sizeof(void *));
    return a7r3_check_v310_preflight_words(vptr, obj[0x08U], sub_dma, vtbl, desc);
#else
    (void)camaif_port5_this;
    return A7R3_OK;
#endif
}

static A7R3Status r3v310_verify_live_v310_hw(const void *camaif_port5_this) {
    if (!camaif_port5_this) {
        return A7R3_ERR_INVALID_ARG;
    }
#if defined(__arm__) && !defined(__linux__)
    const uint8_t *obj = (const uint8_t *)camaif_port5_this;
    uint32_t vptr      = 0U;
    void    *sub_dma   = NULL;
    v310_memcpy(&vptr,    obj + 0x00U, sizeof(uint32_t));
    v310_memcpy(&sub_dma, obj + 0x0CU, sizeof(void *));
    uint8_t port_id = obj[0x08U];
    if (vptr != (uint32_t)A7R3_VMA_CAMAIF_VTABLE) {
        return A7R3_ERR_FW_MISMATCH;
    }
    const uint32_t *vtbl = (const uint32_t *)(uintptr_t)A7R3_VMA_CAMAIF_VTABLE;
    const uint16_t *desc = (const uint16_t *)(uintptr_t)A7R3_VMA_PORT5_DESC_26K;
    return a7r3_check_v310_preflight_words(vptr, port_id, sub_dma, vtbl, desc);
#else
    (void)camaif_port5_this;
    return A7R3_OK;
#endif
}

uint32_t a7r3_calc_hw_ring_delta(uint32_t cur_pa,
                                 uint32_t ring_pa,
                                 uint32_t slot_bytes,
                                 uint32_t raw_bytes,
                                 uint32_t ring_frames,
                                 uint32_t *inout_last_slot) {
    if (!inout_last_slot || ring_pa == 0U || slot_bytes == 0U ||
        raw_bytes == 0U || raw_bytes > slot_bytes || ring_frames < 2U ||
        (ring_frames & (ring_frames - 1U)) != 0U || cur_pa < ring_pa) {
        return 0U;
    }
    const uint32_t ring_mask = ring_frames - 1U;
    if (slot_bytes > (0xFFFFFFFFUL / ring_frames)) {
        return 0U;
    }
    const uint32_t ring_span = slot_bytes * ring_frames;
    if (ring_pa > (0xFFFFFFFFUL - ring_span)) {
        return 0U;
    }
    const uint32_t rel       = cur_pa - ring_pa;
    if (rel > ring_span) {
        return 0U;
    }

    uint32_t hw_slot = 0U;
    if (rel < ring_span) {
        uint32_t rem_in_slot = 0U;
        hw_slot = v310_udivmod32(rel, slot_bytes, &rem_in_slot);
        if (rem_in_slot >= raw_bytes) {
            /* All `raw_bytes` of `hw_slot` are committed to DDR (pointer sits in tail pad) */
            hw_slot = (hw_slot + 1U) & ring_mask;
        }
    }

    uint32_t prev_slot = (*inout_last_slot) & ring_mask;
    uint32_t delta     = (hw_slot - prev_slot) & ring_mask;
    *inout_last_slot   = hw_slot;
    return delta;
}

A7R3CrawPresetId a7r3_adapt_preset_to_sensor_geom(A7R3CrawPresetId requested,
                                                  uint16_t live_sw,
                                                  uint16_t live_sh) {
    const A7R3CrawPresetDesc *req_p = a7r3_craw_get_preset(requested);
    if (!req_p) {
        return (A7R3CrawPresetId)A7R3_PRESET_COUNT;
    }
    if (live_sw == 0U || live_sh == 0U ||
        (req_p->sensor_w == live_sw && req_p->sensor_h == live_sh)) {
        return requested;
    }
    if (live_sw == 4032U && live_sh == 2277U) {
        return A7R3_PRESET_37K_SCOPE_24P;
    }
    if (live_sw == 2656U && live_sh == 1542U) {
        return A7R3_PRESET_26K_16_9_24P;
    }
    if (live_sw == 2656U && live_sh == 1022U) {
        return A7R3_PRESET_25K_HFR_120P;
    }
    return (A7R3CrawPresetId)A7R3_PRESET_COUNT;
}

bool a7r3_is_valid_avcam_vma(uint32_t vma, uint32_t min_bytes, uint32_t align_bytes) {
    if (align_bytes == 0U || (align_bytes & (align_bytes - 1U)) != 0U ||
        (vma & (align_bytes - 1U)) != 0U) {
        return false;
    }
    const uint32_t lo = (uint32_t)A7R3_AVCAM_VMA_BASE;
    const uint32_t hi = (uint32_t)A7R3_AVCAM_VMA_TAIL;
    if (min_bytes > (hi - lo) || vma < lo || vma > (hi - min_bytes)) {
        return false;
    }
    return true;
}

bool a7r3_normalize_lpcm_ring_addr(uint32_t base_val,
                                   uint32_t raw_ring_bytes,
                                   uint32_t wp_raw,
                                   a7r3_liro_virt_to_phys_fn opt_va_to_pa,
                                   uint32_t *out_ring_pa,
                                   uint32_t *out_ring_bytes,
                                   uint32_t *out_wp_off) {
    if (out_ring_pa)    *out_ring_pa    = 0U;
    if (out_ring_bytes) *out_ring_bytes = 0U;
    if (out_wp_off)     *out_wp_off     = 0U;

    const uint32_t ring_sz = raw_ring_bytes & ~(A7R3_AUDIO_BLOCK_ALIGN - 1U);
    if (base_val == 0U || ring_sz < A7R3_AUDIO_BLOCK_ALIGN || ring_sz > (16U * 1024U * 1024U)) {
        return false;
    }

    /* Instruction-verified @ `0x63C060E4..0x63C060EE` & `kemco.txt`:
     *   - `WriteLpcm0` (`+0x28`) stores `DmmBlock.phys_addr` directly:
     *       DDR0 PA: `[0x00100000 .. 0x40000000 - ring_sz]`
     *       DDR1 PA: `[0x80000000 .. 0x90000000 - ring_sz]` (MUST NEVER pass to `va_to_pa`!)
     *   - Only translate via `opt_va_to_pa` if `base_val` lies in the non-overlapping DDR0
     *     kernel virtual window `[0x60100000 .. 0x80000000)`! */
    uint32_t ring_pa = 0U;
    bool was_va      = false;
    if (base_val >= (uint32_t)A7R3_DDR0_PA_MIN &&
        base_val <= ((uint32_t)A7R3_DDR0_PA_LIMIT - ring_sz)) {
        ring_pa = base_val;
    } else if (base_val >= (uint32_t)A7R3_DDR1_UC_PA_BASE &&
               base_val <= ((uint32_t)A7R3_DDR1_UC_PA_LIMIT - ring_sz)) {
        ring_pa = base_val;
    } else if (opt_va_to_pa != NULL &&
               base_val >= (uint32_t)A7R3_LIRO_VA_DDR0_MIN &&
               base_val <= ((uint32_t)A7R3_LIRO_VA_DDR0_LIMIT - ring_sz)) {
        ring_pa = opt_va_to_pa((const void *)(uintptr_t)base_val);
        was_va  = true;
    } else {
        return false;
    }

    const bool pa_in_ddr0 = (ring_pa >= (uint32_t)A7R3_DDR0_PA_MIN &&
                             ring_pa <= ((uint32_t)A7R3_DDR0_PA_LIMIT - ring_sz));
    const bool pa_in_ddr1 = (ring_pa >= (uint32_t)A7R3_DDR1_UC_PA_BASE &&
                             ring_pa <= ((uint32_t)A7R3_DDR1_UC_PA_LIMIT - ring_sz));
    if ((!pa_in_ddr0 && !pa_in_ddr1) || (ring_pa & (A7R3_AUDIO_BLOCK_ALIGN - 1U)) != 0U) {
        return false;
    }

    uint32_t rel_wp = wp_raw;
    if (was_va && wp_raw >= base_val && (wp_raw - base_val) < ring_sz) {
        rel_wp = wp_raw - base_val;
    } else if (wp_raw >= ring_pa && (wp_raw - ring_pa) < ring_sz) {
        rel_wp = wp_raw - ring_pa;
    }
    uint32_t wp_mod = 0U;
    (void)v310_udivmod32(rel_wp, ring_sz, &wp_mod);
    wp_mod &= ~(A7R3_AUDIO_BLOCK_ALIGN - 1U);

    if (out_ring_pa)    *out_ring_pa    = ring_pa;
    if (out_ring_bytes) *out_ring_bytes = ring_sz;
    if (out_wp_off)     *out_wp_off     = wp_mod;
    return true;
}

static bool r3v310_read_live_sensor_geom(const A7R3R3V310TargetCtx *liro_ctx,
                                         uint16_t *out_sw,
                                         uint16_t *out_sh) {
    *out_sw = 0U;
    *out_sh = 0U;
    if (!liro_ctx) {
        return false;
    }
    if (liro_ctx->has_custom_liro_syms) {
        if (liro_ctx->liro_syms.query_sensor_geom) {
            return liro_ctx->liro_syms.query_sensor_geom(out_sw, out_sh);
        }
        return false;
    }
#if defined(__arm__) && !defined(__linux__)
    /* Instruction-verified @ `0x63791C6C`, `0x63793600`, `0x6379679A -> 0x63CCED7A`, `0x63CD03F2`:
     *   `dfe = *(0x6472B3C8)` (`0x641FD4C4`); `mode_row = *(dfe + 0x14)` (`LookupModeRow(dfe+0x10)`);
     *   `port5_desc = LookupPortDesc(camaif_port5, mode_row)` -> `[+6]=sw, [+8]=sh`!
     *   Every pointer is range- & alignment-checked against `av-cam.bin` BEFORE dereference! */
    const uint8_t *dfe_inst = NULL;
    v310_memcpy(&dfe_inst, (const void *)(uintptr_t)A7R3_VMA_DFECORE_GOT, sizeof(void *));
    if (!dfe_inst || !liro_ctx->camaif_port5_this ||
        !a7r3_is_valid_avcam_vma((uint32_t)(uintptr_t)dfe_inst, 0x2CU, 4U)) {
        return false;
    }
    const void *mode_row = NULL;
    v310_memcpy(&mode_row, dfe_inst + 0x14U, sizeof(void *));
    if (!mode_row || !a7r3_is_valid_avcam_vma((uint32_t)(uintptr_t)mode_row, 0x7CU, 4U)) {
        return false;
    }
    const a7r3_camaif_lookup_desc_fn lookup_fn =
        (a7r3_camaif_lookup_desc_fn)(uintptr_t)A7R3_VMA_CAMAIF_LOOKUP_DESC;
    const uint16_t *desc = lookup_fn(liro_ctx->camaif_port5_this, mode_row);
    if (!desc || !a7r3_is_valid_avcam_vma((uint32_t)(uintptr_t)desc, 0x20U, 2U)) {
        return false;
    }
    *out_sw = desc[3];
    *out_sh = desc[4];
    return (*out_sw != 0U && *out_sh != 0U);
#else
    return false;
#endif
}

static bool r3v310_sync_live_lpcm_ring(A7R3R3V310TargetCtx *liro_ctx, A7R3CrawRingCtrl *ctrl) {
    if (!liro_ctx || !ctrl) {
        return false;
    }
    uint32_t raw_base = 0U, raw_sz = 0U, wp_raw = 0U;
    a7r3_liro_virt_to_phys_fn va_to_pa = NULL;
    bool got_live = false;

    if (liro_ctx->has_custom_liro_syms) {
        if (liro_ctx->liro_syms.query_lpcm_ring) {
            got_live = liro_ctx->liro_syms.query_lpcm_ring(&raw_base, &raw_sz, &wp_raw);
        }
    } else {
#if defined(__arm__) && !defined(__linux__)
        /* Instruction-verified @ `0x635F2A5E..0x635F2A70`, `0x63606288`, `0x63C01B0A`, `0x63C060AC`:
          *   `mgr = GetLpcmMgr(1)` (`0x641A3514`); if `[mgr + 0x1C] == 3`,
          *   `QueryLpcmStatus(mgr, scratch104)` copies `mgr + 0x20` (`+0x08=DmmBlock.phys_addr,
          *   +0x0C=byte_size, +0x10=live_wp, +0x1C=valid`) with zero heap/stack pressure! */
        const a7r3_lpcm_get_mgr_fn get_mgr =
            (a7r3_lpcm_get_mgr_fn)(uintptr_t)A7R3_VMA_LPCM_GET_MGR;
        const a7r3_lpcm_query_status_fn query_st =
            (a7r3_lpcm_query_status_fn)(uintptr_t)A7R3_VMA_LPCM_QUERY_STATUS;
        va_to_pa = (a7r3_liro_virt_to_phys_fn)(uintptr_t)A7R3_VMA_LIRO_VA_TO_PHYS;
        uint8_t *mgr = (uint8_t *)get_mgr(1U);
        if (mgr && a7r3_is_valid_avcam_vma((uint32_t)(uintptr_t)mgr, 0x88U, 4U) &&
            mgr[0x1CU] == 3U) {
            v310_memzero(liro_ctx->lpcm_status_scratch, 104U);
            if (query_st(mgr, liro_ctx->lpcm_status_scratch) == 0 &&
                liro_ctx->lpcm_status_scratch[0x1CU] != 0U) {
                v310_memcpy(&raw_base, liro_ctx->lpcm_status_scratch + 0x08U, 4U);
                v310_memcpy(&raw_sz,   liro_ctx->lpcm_status_scratch + 0x0CU, 4U);
                v310_memcpy(&wp_raw,   liro_ctx->lpcm_status_scratch + 0x10U, 4U);
                got_live = true;
            }
        }
#endif
    }

    uint32_t ring_pa = 0U, ring_sz = 0U, wp_mod = 0U;
    if (!got_live || !a7r3_normalize_lpcm_ring_addr(raw_base, raw_sz, wp_raw, va_to_pa,
                                                    &ring_pa, &ring_sz, &wp_mod)) {
        return false;
    }

    V310_STORE_REL(&ctrl->lpcm_phys_base,  ring_pa);
    V310_STORE_REL(&ctrl->lpcm_ring_bytes, ring_sz);
    V310_STORE_REL(&ctrl->lpcm_write_off,  wp_mod);
    return true;
}

A7R3Status a7r3_liro_producer_init(A7R3R3V310TargetCtx *liro_ctx, void *camaif_port5_this) {
    if (!liro_ctx) {
        return A7R3_ERR_INVALID_ARG;
    }
    if (liro_ctx->dmm_allocated || liro_ctx->dma_quarantined) {
        return A7R3_ERR_BAD_STATE;
    }
#if defined(__arm__) && !defined(__linux__)
    if (!camaif_port5_this) {
        camaif_port5_this = (void *)(uintptr_t)A7R3_VMA_CAMAIF_PORT5_INST;
    }
#endif
    if (!camaif_port5_this) {
        return A7R3_ERR_INVALID_ARG;
    }
    /* Hard pre-flight model/firmware verification BEFORE touching any state! */
    A7R3Status pf = r3v310_verify_boot_v310_rom(camaif_port5_this);
    if (pf != A7R3_OK) {
        return pf;
    }
    A7R3LiroKernelSymtab saved_syms;
    v310_memcpy(&saved_syms, &liro_ctx->liro_syms, sizeof(saved_syms));
    bool had_custom                 = liro_ctx->has_custom_liro_syms;
    v310_memzero(liro_ctx, sizeof(*liro_ctx));
    liro_ctx->camaif_port5_this    = camaif_port5_this;
    v310_memcpy(&liro_ctx->liro_syms, &saved_syms, sizeof(saved_syms));
    liro_ctx->has_custom_liro_syms = had_custom;

    v310_memzero(&g_a7r3_shared_ring_ctrl, sizeof(g_a7r3_shared_ring_ctrl));
    g_a7r3_shared_ring_ctrl.magic       = A7R3_RING_CTRL_MAGIC;
    g_a7r3_shared_ring_ctrl.state       = (uint32_t)A7R3_REC_ARMED;
    g_a7r3_shared_ring_ctrl.preset_id   = (uint32_t)A7R3_PRESET_26K_16_9_24P;
    g_a7r3_shared_ring_ctrl.frame_bytes = A7R3_CRAW_HW_SLOT_26K_BYTES;
    g_a7r3_shared_ring_ctrl.ring_frames = A7R3_CRAW_RING_FRAMES_COMPACT;
    v310_init_flush_both_cachelines(&g_a7r3_shared_ring_ctrl);
    return A7R3_OK;
}

A7R3Status a7r3_liro_producer_bind_symtab(A7R3R3V310TargetCtx *liro_ctx,
                                          const A7R3LiroKernelSymtab *syms) {
    if (!liro_ctx) {
        return A7R3_ERR_INVALID_ARG;
    }
    if (!syms) {
        v310_memzero(&liro_ctx->liro_syms, sizeof(liro_ctx->liro_syms));
        liro_ctx->has_custom_liro_syms = false;
        return A7R3_OK;
    }
    if (!syms->dmm_alloc || !syms->dmm_free || !syms->camrdc_setup ||
        !syms->build_transfer_ring || !syms->subdma_set_window ||
        !syms->subdma_set_trig || !syms->subdma_set_thresh ||
        !syms->subdma_get_cur || !syms->camaif_start ||
        !syms->camaif_stop_trig || !syms->camaif_stop) {
        return A7R3_ERR_INVALID_ARG;
    }
    v310_memcpy(&liro_ctx->liro_syms, syms, sizeof(liro_ctx->liro_syms));
    liro_ctx->has_custom_liro_syms = true;
    return A7R3_OK;
}

A7R3Status a7r3_liro_producer_start(A7R3R3V310TargetCtx *liro_ctx,
                                    A7R3CrawRingCtrl *ctrl,
                                    A7R3CrawPresetId preset_id,
                                    uint32_t preferred_ring_frames) {
    const A7R3CrawPresetDesc *preset = a7r3_craw_get_preset(preset_id);
    if (!liro_ctx || !ctrl || !preset || !liro_ctx->camaif_port5_this) {
        return A7R3_ERR_INVALID_ARG;
    }
    /* Re-entrancy & Fail-Closed Quarantine guard: never double-allocate DMM or restart
     * if a prior stop left hardware DMA unsettled (`dma_quarantined == true`)! */
    uint32_t cur_st = V310_LOAD_ACQ(&ctrl->state);
    if (liro_ctx->dmm_allocated || liro_ctx->dma_quarantined ||
        (cur_st != (uint32_t)A7R3_REC_ARMED &&
         cur_st != (uint32_t)A7R3_REC_IDLE &&
         cur_st != (uint32_t)A7R3_REC_ERROR)) {
        return A7R3_ERR_BAD_STATE;
    }
    A7R3Status pf = r3v310_verify_live_v310_hw(liro_ctx->camaif_port5_this);
    if (pf != A7R3_OK) {
        V310_STORE_REL(&ctrl->last_hw_err, (int32_t)pf);
        V310_STORE_REL(&ctrl->state, (uint32_t)A7R3_REC_ERROR);
        v310_sync_producer_cacheline(ctrl);
        return pf;
    }

    V310_STORE_REL(&ctrl->state, (uint32_t)A7R3_REC_STARTING);
    v310_sync_producer_cacheline(ctrl);

    /* Query live `DFECore` Port 5 sensor geometry (`2656x1542` / `2656x1022` / `4032x2277`)
     * and auto-adapt `preset_id` so VSYNC DMA slots NEVER overflow or underflow! */
    uint16_t live_sw = 0U, live_sh = 0U;
    if (r3v310_read_live_sensor_geom(liro_ctx, &live_sw, &live_sh)) {
        V310_STORE_REL(&ctrl->live_sensor_wh, ((uint32_t)live_sh << 16) | (uint32_t)live_sw);
        A7R3CrawPresetId adapted = a7r3_adapt_preset_to_sensor_geom(preset_id, live_sw, live_sh);
        if ((uint32_t)adapted >= (uint32_t)A7R3_PRESET_COUNT) {
            V310_STORE_REL(&ctrl->last_hw_err, -9);
            V310_STORE_REL(&ctrl->state, (uint32_t)A7R3_REC_ERROR);
            v310_sync_producer_cacheline(ctrl);
            return A7R3_ERR_HW_START;
        }
        preset_id = adapted;
        preset    = a7r3_craw_get_preset(preset_id);
    }

    /* Refresh live `WriteLpcm0` (`0x641A3514`) ring base/size/WP BEFORE latching Frame-0 audio!
     * If live `WriteLpcm0` query is active on hardware (or custom hook) and reports audio OFF
     * (e.g. S&Q mode), clear stale Clip-1 `lpcm_phys_base`/`lpcm_ring_bytes` so no empty 44B
     * zombie `.WAV` is created on Clip 2! */
    const bool has_live_lpcm_probe = (!liro_ctx->has_custom_liro_syms ||
                                      liro_ctx->liro_syms.query_lpcm_ring != NULL);
    if (!r3v310_sync_live_lpcm_ring(liro_ctx, ctrl) && has_live_lpcm_probe) {
        V310_STORE_REL(&ctrl->lpcm_phys_base,  0U);
        V310_STORE_REL(&ctrl->lpcm_ring_bytes, 0U);
        V310_STORE_REL(&ctrl->lpcm_write_off,  0U);
        V310_STORE_REL(&ctrl->lpcm_start_off,  0U);
    }

    /* Allocate full 4KB-page-aligned VSYNC slot size (`4,096,000 B` @ 2.6K, `9,183,232 B` @ 4K)
     * across 240/200/150 MiB `:uc` pools with automatic `64 -> 32 -> 16` frame step-down! */
    const uint32_t raw_bytes  = (uint32_t)preset->sensor_w * (uint32_t)preset->sensor_h;
    const uint32_t slot_bytes = A7R3_HW_SLOT_BYTES(preset->sensor_w, preset->sensor_h);
    uint32_t try_frames = (preferred_ring_frames >= A7R3_CRAW_RING_FRAMES_MIN &&
                           preferred_ring_frames <= A7R3_CRAW_RING_FRAMES_MAX &&
                           (preferred_ring_frames & (preferred_ring_frames - 1U)) == 0U &&
                           (preferred_ring_frames % A7R3_CRAW_BATCH_FRAMES) == 0U)
                              ? preferred_ring_frames
                              : A7R3_CRAW_RING_FRAMES_COMPACT;
    uint32_t pa = 0U;
    void    *va = NULL;
    while (try_frames >= A7R3_CRAW_RING_FRAMES_MIN) {
        pa = r3v310_alloc_ring_uc(liro_ctx, A7R3_DMM_RAW_POOL_ID,
                                  slot_bytes * try_frames,
                                  A7R3_PAGE_ALIGN_BYTES, &va);
        if (pa != 0U && va != NULL) {
            break;
        }
        try_frames >>= 1U;
    }

    if (pa == 0U) {
        V310_STORE_REL(&ctrl->last_hw_err, -3);
        V310_STORE_REL(&ctrl->state, (uint32_t)A7R3_REC_ERROR);
        v310_sync_producer_cacheline(ctrl);
        return A7R3_ERR_NO_MEM;
    }

    liro_ctx->active_raw_bytes = raw_bytes;
    liro_ctx->last_hw_slot     = 0U;

    uint32_t disk_fbytes = slot_bytes;
    a7r3_calc_preset_sg_crop(preset, slot_bytes, NULL, &disk_fbytes, NULL, NULL);

    V310_STORE_REL(&ctrl->preset_id,      (uint32_t)preset_id);
    V310_STORE_REL(&ctrl->ring_phys_base, pa);
    V310_STORE_REL(&ctrl->frame_bytes,    slot_bytes);
    V310_STORE_REL(&ctrl->ring_frames,    try_frames);
    V310_STORE_REL(&ctrl->active_pool_id, (uint32_t)liro_ctx->active_pool_id);
    V310_STORE_REL(&ctrl->safe_max_frames,
                   v310_udivmod32((uint32_t)(A7R3_SAFE_MAX_CLIP_BYTES - A7R3_CRAW_HEADER_BYTES),
                                  disk_fbytes, NULL));
    uint32_t cur_lpcm_wp = V310_LOAD_ACQ(&ctrl->lpcm_write_off) & ~(A7R3_AUDIO_BLOCK_ALIGN - 1U);
    V310_STORE_REL(&ctrl->lpcm_start_off, cur_lpcm_wp | 1U);
    V310_STORE_REL(&ctrl->write_seq,      0U);
    V310_STORE_REL(&ctrl->last_hw_err,    0);

    int hw_rc = r3v310_program_port5_ring(liro_ctx, liro_ctx->camaif_port5_this,
                                          preset, pa, try_frames);
    if (hw_rc != 0) {
        r3v310_free_ring_uc(liro_ctx, pa, va, slot_bytes * try_frames);
        V310_STORE_REL(&ctrl->ring_phys_base, 0U);
        V310_STORE_REL(&ctrl->active_pool_id, 0U);
        V310_STORE_REL(&ctrl->last_hw_err, hw_rc);
        V310_STORE_REL(&ctrl->state, (uint32_t)A7R3_REC_ERROR);
        v310_sync_producer_cacheline(ctrl);
        return A7R3_ERR_HW_START;
    }

    /* `CamAif::Start` (`0x63CD0371`) internally enables `0xFC0A0000` event & kicks SubDma+CamRdc0.
     * Publish `A7R3_REC_RUNNING` AFTER all Producer Line 0 fields & hardware registers are ready! */
    (void)r3v310_camaif_start(liro_ctx);
    V310_STORE_REL(&ctrl->state, (uint32_t)A7R3_REC_RUNNING);
    v310_sync_producer_cacheline(ctrl);
    return A7R3_OK;
}

uint32_t a7r3_liro_producer_sync_dma(A7R3R3V310TargetCtx *liro_ctx, A7R3CrawRingCtrl *ctrl) {
    if (!liro_ctx || !ctrl || !liro_ctx->camaif_port5_this) {
        return 0U;
    }
    uint32_t ring_pa = V310_LOAD_ACQ(&ctrl->ring_phys_base);
    if (ring_pa == 0U) {
        return 0U;
    }

    A7R3LiroKernelSymtab syms;
    r3v310_get_liro_syms(liro_ctx, &syms);

    void *sub_dma    = NULL;
    void *unused_rdc = NULL;
    r3v310_extract_camaif_children(liro_ctx, liro_ctx->camaif_port5_this, &sub_dma, &unused_rdc);
    if (!sub_dma || !syms.subdma_get_cur) {
        return 0U;
    }

    /* Call Sony's verified 1-arg `AifSubDma::GetCurAddr(subdma_this)` (`0x63CCF4AB` @ `0x7094AA`),
     * which internally loads `*(sub_dma + 0x04)` (`0xFC098000`) via `0x70902C` & `sub_dma[0x08]`
     * and reads `[0xFC098200 + ch*0x80 + 0x10]` cleanly with zero manual struct offset guesswork! */
    uint32_t cur_pa = syms.subdma_get_cur(sub_dma);

    uint32_t hb = V310_LOAD_ACQ(&ctrl->isr_heartbeat);
    V310_STORE_REL(&ctrl->isr_heartbeat, hb + 1U);

    uint32_t fbytes = V310_LOAD_ACQ(&ctrl->frame_bytes);
    uint32_t rframes = V310_LOAD_ACQ(&ctrl->ring_frames);
    uint32_t raw_b = (liro_ctx->active_raw_bytes != 0U) ? liro_ctx->active_raw_bytes : fbytes;
    uint32_t delta = a7r3_calc_hw_ring_delta(cur_pa, ring_pa,
                                             fbytes, raw_b,
                                             rframes, &liro_ctx->last_hw_slot);
    bool lpcm_updated = r3v310_sync_live_lpcm_ring(liro_ctx, ctrl);
    if (delta > 0U) {
        uint32_t w = V310_LOAD_ACQ(&ctrl->write_seq);
        V310_STORE_REL(&ctrl->write_seq, w + delta);
    }
    if (delta > 0U || lpcm_updated) {
        v310_sync_producer_cacheline(ctrl);
    }
    return delta;
}

static uint32_t r3v310_read_live_cur_pa(const A7R3R3V310TargetCtx *liro_ctx, bool *out_valid) {
    if (out_valid) {
        *out_valid = false;
    }
    if (!liro_ctx || !liro_ctx->camaif_port5_this) {
        return 0U;
    }
    A7R3LiroKernelSymtab syms;
    r3v310_get_liro_syms(liro_ctx, &syms);

    void *sub_dma    = NULL;
    void *unused_rdc = NULL;
    r3v310_extract_camaif_children(liro_ctx, liro_ctx->camaif_port5_this, &sub_dma, &unused_rdc);
    if (!sub_dma || !syms.subdma_get_cur) {
        return 0U;
    }
    if (out_valid) {
        *out_valid = true;
    }
    return syms.subdma_get_cur(sub_dma);
}

void a7r3_liro_producer_stop_dma(A7R3R3V310TargetCtx *liro_ctx, A7R3CrawRingCtrl *ctrl) {
    if (!liro_ctx || !ctrl || liro_ctx->dma_quarantined ||
        V310_LOAD_ACQ(&ctrl->state) == (uint32_t)A7R3_REC_QUARANTINED) {
        return;
    }
    r3v310_camaif_mask_irq(liro_ctx, A7R3_DFE_IRQ_PORT5_RDCW0);
    r3v310_camaif_stop(liro_ctx);
    /* Snapshot any final frame that finished draining right as `CamAif::Stop` idled */
    (void)a7r3_liro_producer_sync_dma(liro_ctx, ctrl);

    /* Fail-Closed Witness #1: verify `AifSubDma::GetCurAddr` has genuinely stopped advancing! */
    bool ok0 = false, ok1 = false;
    uint32_t cur0 = r3v310_read_live_cur_pa(liro_ctx, &ok0);
#if defined(__arm__)
    __asm__ volatile("dsb sy" ::: "memory");
#else
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
#endif
    uint32_t cur1 = r3v310_read_live_cur_pa(liro_ctx, &ok1);
    liro_ctx->stop_settled_cur_pa = cur1;
    if (ok0 && ok1 && cur0 != cur1) {
        liro_ctx->dma_quarantined = true;
        V310_STORE_REL(&ctrl->last_hw_err, -70);
    }

    V310_STORE_REL(&ctrl->state, (uint32_t)A7R3_REC_STOPPING);
    v310_sync_producer_cacheline(ctrl);
}

void a7r3_liro_producer_release_ring(A7R3R3V310TargetCtx *liro_ctx, A7R3CrawRingCtrl *ctrl) {
    if (!liro_ctx || !ctrl) {
        return;
    }
    if (liro_ctx->dma_quarantined ||
        V310_LOAD_ACQ(&ctrl->state) == (uint32_t)A7R3_REC_QUARANTINED) {
        liro_ctx->dma_quarantined = true;
        V310_STORE_REL(&ctrl->last_hw_err, -70);
        V310_STORE_REL(&ctrl->state, (uint32_t)A7R3_REC_QUARANTINED);
        v310_sync_producer_cacheline(ctrl);
        return;
    }
    /* Never release DMM while Linux consumer is still opening or draining ADMA2 batches! */
    if (a7r3_liro_producer_is_consumer_busy(ctrl)) {
        return;
    }
    if (liro_ctx->dmm_allocated) {
        /* Fail-Closed Witness #2: prove `CurAddr` has NOT moved since `stop_dma`!
         * If hardware DMA is still writing to physical RAM, retain the DMM lease until
         * cold power-off (`QUARANTINED`) rather than risking UAF memory corruption! */
        bool cur_ok = false;
        uint32_t cur_now = r3v310_read_live_cur_pa(liro_ctx, &cur_ok);
        if (cur_ok && liro_ctx->stop_settled_cur_pa != 0U &&
            cur_now != liro_ctx->stop_settled_cur_pa) {
            liro_ctx->dma_quarantined = true;
            V310_STORE_REL(&ctrl->last_hw_err, -70);
            V310_STORE_REL(&ctrl->state, (uint32_t)A7R3_REC_QUARANTINED);
            v310_sync_producer_cacheline(ctrl);
            return;
        }
        r3v310_free_ring_uc(liro_ctx, V310_LOAD_ACQ(&ctrl->ring_phys_base),
                            liro_ctx->active_ring_va, liro_ctx->active_ring_bytes);
    }
    liro_ctx->stop_settled_cur_pa = 0U;
    V310_STORE_REL(&ctrl->ring_phys_base, 0U);
    V310_STORE_REL(&ctrl->active_pool_id, 0U);
    V310_STORE_REL(&ctrl->state, (uint32_t)A7R3_REC_ARMED);
    v310_sync_producer_cacheline(ctrl);
}

void a7r3_liro_producer_on_standby_inact(A7R3R3V310TargetCtx *liro_ctx, A7R3CrawRingCtrl *ctrl) {
    if (!liro_ctx || !ctrl) {
        return;
    }
    uint32_t st = V310_LOAD_ACQ(&ctrl->state);
    if (st == (uint32_t)A7R3_REC_QUARANTINED || liro_ctx->dma_quarantined) {
        return;
    }
    if (st == (uint32_t)A7R3_REC_RUNNING || st == (uint32_t)A7R3_REC_STARTING) {
        a7r3_liro_producer_stop_dma(liro_ctx, ctrl);
    }
    if (liro_ctx->dmm_allocated && !a7r3_liro_producer_is_consumer_busy(ctrl)) {
        a7r3_liro_producer_release_ring(liro_ctx, ctrl);
    }
    if (!liro_ctx->dma_quarantined && !liro_ctx->dmm_allocated &&
        (V310_LOAD_ACQ(&ctrl->state) != (uint32_t)A7R3_REC_IDLE ||
         V310_LOAD_ACQ(&ctrl->ring_phys_base) != 0U ||
         V310_LOAD_ACQ(&ctrl->active_pool_id) != 0U)) {
        V310_STORE_REL(&ctrl->ring_phys_base, 0U);
        V310_STORE_REL(&ctrl->active_pool_id, 0U);
        V310_STORE_REL(&ctrl->state, (uint32_t)A7R3_REC_IDLE);
        v310_sync_producer_cacheline(ctrl);
    }
}

void a7r3_liro_producer_tick(A7R3R3V310TargetCtx *liro_ctx, A7R3CrawRingCtrl *ctrl) {
    if (!liro_ctx || !ctrl) {
        return;
    }
    uint32_t st = V310_LOAD_ACQ(&ctrl->state);
    if (st == (uint32_t)A7R3_REC_QUARANTINED) {
        return;
    }

    A7R3HostCmd cmd = a7r3_liro_producer_poll_cmd(ctrl);
    if (cmd != A7R3_CMD_START_REC) {
        liro_ctx->start_cmd_latched = false;
    }
    if (cmd == A7R3_CMD_STANDBY_INACT) {
        a7r3_liro_producer_on_standby_inact(liro_ctx, ctrl);
        return;
    }

    if (st == (uint32_t)A7R3_REC_RUNNING) {
        if (cmd == A7R3_CMD_STOP_REC || cmd == A7R3_CMD_DISARM) {
            a7r3_liro_producer_stop_dma(liro_ctx, ctrl);
        } else {
            (void)a7r3_liro_producer_sync_dma(liro_ctx, ctrl);
        }
        return;
    }

    if (st == (uint32_t)A7R3_REC_STOPPING) {
        if (!a7r3_liro_producer_is_consumer_busy(ctrl)) {
            a7r3_liro_producer_release_ring(liro_ctx, ctrl);
        }
        return;
    }

    if (st == (uint32_t)A7R3_REC_IDLE ||
        st == (uint32_t)A7R3_REC_ARMED ||
        st == (uint32_t)A7R3_REC_ERROR) {
        if (cmd == A7R3_CMD_DISARM && st != (uint32_t)A7R3_REC_IDLE) {
            V310_STORE_REL(&ctrl->state, (uint32_t)A7R3_REC_IDLE);
            v310_sync_producer_cacheline(ctrl);
        } else if (cmd == A7R3_CMD_ARM &&
                   (st == (uint32_t)A7R3_REC_IDLE || st == (uint32_t)A7R3_REC_ERROR)) {
            V310_STORE_REL(&ctrl->last_hw_err, 0);
            V310_STORE_REL(&ctrl->state, (uint32_t)A7R3_REC_ARMED);
            v310_sync_producer_cacheline(ctrl);
        } else if (cmd == A7R3_CMD_START_REC &&
                   !liro_ctx->dmm_allocated &&
                   !liro_ctx->start_cmd_latched) {
            /* Edge-latched so a `DmmAlloc` `NO_MEM` failure NEVER causes a 60Hz retry storm! */
            liro_ctx->start_cmd_latched = true;
            A7R3CrawPresetId req_p = (A7R3CrawPresetId)V310_LOAD_ACQ(&ctrl->req_preset_id);
            uint32_t req_rf        = V310_LOAD_ACQ(&ctrl->req_ring_frames);
            A7R3Status start_rc    = a7r3_liro_producer_start(liro_ctx, ctrl, req_p, req_rf);
            if (start_rc != A7R3_OK) {
                uint32_t post_st = V310_LOAD_ACQ(&ctrl->state);
                if (post_st != (uint32_t)A7R3_REC_ERROR &&
                    post_st != (uint32_t)A7R3_REC_QUARANTINED) {
                    V310_STORE_REL(&ctrl->last_hw_err, (int32_t)start_rc);
                    V310_STORE_REL(&ctrl->state, (uint32_t)A7R3_REC_ERROR);
                    v310_sync_producer_cacheline(ctrl);
                }
            }
        }
    }
}

void a7r3_r3v310_cave_periodic_tick(void) {
    a7r3_liro_producer_tick(&g_a7r3_cave_ctx, &g_a7r3_shared_ring_ctrl);
}

static void v310_flush_slot_cacheline(const volatile uintptr_t *slot_va) {
#if defined(__arm__) && !defined(__linux__)
    const a7r3_liro_virt_to_phys_fn va_to_pa =
        (a7r3_liro_virt_to_phys_fn)(uintptr_t)A7R3_VMA_LIRO_VA_TO_PHYS;
    const a7r3_liro_cache_op_fn flush_fn =
        (a7r3_liro_cache_op_fn)(uintptr_t)A7R3_VMA_LIRO_CACHE_FLUSH;
    uint32_t pa = va_to_pa((const void *)slot_va);
    if (pa != 0U) {
        __asm__ volatile("dsb sy" ::: "memory");
        flush_fn(pa & ~63UL, 64U);
        __asm__ volatile("dsb sy" ::: "memory");
    }
#else
    (void)slot_va;
#endif
}

#if defined(__arm__) && defined(A7R3_FREESTANDING_BUILD) && !defined(__PIC__) && !defined(__pic__)
static __attribute__((used, noinline)) uintptr_t v310_tick_and_fetch_orig(void) {
    a7r3_r3v310_cave_periodic_tick();
    return V310_LOAD_ACQ(&g_a7r3_hooked_orig_fn);
}

/* True zero-frame ARMv7 Thumb-2 tail-call trampoline:
 * Pushes 6 regs (24B -> exact 8B AAPCS stack alignment), runs `cave_periodic_tick()`,
 * restores exact entry `r0..r3`, `r4`, `sp`, and `lr`, and jumps via `bx r12` so
 * 5th+ stack arguments AND 64-bit `r0:r1` return values pass through 100% intact! */
__attribute__((naked))
uintptr_t a7r3_r3v310_hooked_slot_passthrough(__attribute__((unused)) uintptr_t a0,
                                              __attribute__((unused)) uintptr_t a1,
                                              __attribute__((unused)) uintptr_t a2,
                                              __attribute__((unused)) uintptr_t a3) {
    __asm__ volatile(
        "push {r0, r1, r2, r3, r4, lr}\n\t"
        "bl v310_tick_and_fetch_orig\n\t"
        "mov r12, r0\n\t"
        "cmp r12, #0\n\t"
        "beq 1f\n\t"
        "pop {r0, r1, r2, r3, r4, lr}\n\t"
        "bx r12\n\t"
        "1:\n\t"
        "pop {r0, r1, r2, r3, r4, lr}\n\t"
        "movs r0, #0\n\t"
        "bx lr\n\t"
    );
}
#else
uintptr_t a7r3_r3v310_hooked_slot_passthrough(uintptr_t a0, uintptr_t a1,
                                              uintptr_t a2, uintptr_t a3) {
    a7r3_r3v310_cave_periodic_tick();
    uintptr_t orig = V310_LOAD_ACQ(&g_a7r3_hooked_orig_fn);
    if (orig == 0U) {
        return 0U;
    }
    const a7r3_generic_4arg_fn fn = (a7r3_generic_4arg_fn)orig;
    return fn(a0, a1, a2, a3);
}
#endif

A7R3Status a7r3_liro_install_verified_tick_slot(volatile uintptr_t *writable_fn_slot,
                                                uintptr_t expected_orig_fn) {
    if (!writable_fn_slot || (uintptr_t)writable_fn_slot & (sizeof(uintptr_t) - 1U)) {
        return A7R3_ERR_ALIGNMENT;
    }
#if defined(__arm__) && !defined(__linux__)
    /* On real `LIRO`, enforce writable `.data`/`.got`/cave bounds (`0x6466E500..0x648C5FFC`),
     * strictly forbidding any write into read-only `.text` (`0x635C6000..0x6466E4FF`)! */
    uintptr_t va = (uintptr_t)writable_fn_slot;
    if (va < (uintptr_t)A7R3_AVCAM_VMA_DATA || va >= (uintptr_t)A7R3_AVCAM_VMA_LIMIT) {
        return A7R3_ERR_INVALID_ARG;
    }
#endif
    if (g_a7r3_hooked_slot_ptr != NULL) {
        return A7R3_ERR_BAD_STATE;
    }
    uintptr_t cur_fn = V310_LOAD_ACQ(writable_fn_slot);
    if (cur_fn == 0U || cur_fn == (uintptr_t)&a7r3_r3v310_hooked_slot_passthrough) {
        return A7R3_ERR_INVALID_ARG;
    }
    /* Target-Pointer Fuse: verify stock function pointer matches BEFORE modifying slot! */
    if (expected_orig_fn != 0U && cur_fn != expected_orig_fn) {
        return A7R3_ERR_FW_MISMATCH;
    }
    V310_STORE_REL(&g_a7r3_hooked_orig_fn, cur_fn);
    g_a7r3_hooked_slot_ptr = writable_fn_slot;
    V310_STORE_REL(writable_fn_slot, (uintptr_t)&a7r3_r3v310_hooked_slot_passthrough);
    v310_flush_slot_cacheline(writable_fn_slot);
    return A7R3_OK;
}

A7R3Status a7r3_liro_install_tick_slot(volatile uintptr_t *writable_fn_slot) {
    return a7r3_liro_install_verified_tick_slot(writable_fn_slot, 0U);
}

A7R3Status a7r3_liro_install_default_v310_tick_slot(void) {
#if defined(__arm__) && !defined(__linux__)
    volatile uintptr_t *slot = (volatile uintptr_t *)(uintptr_t)A7R3_VMA_LIRO_TICK_SLOT_YCPIN;
    return a7r3_liro_install_verified_tick_slot(slot, (uintptr_t)A7R3_VMA_LIRO_TICK_ORIG_YCPIN);
#else
    return A7R3_ERR_BAD_STATE;
#endif
}

A7R3Status a7r3_liro_uninstall_tick_slot(void) {
    volatile uintptr_t *slot = g_a7r3_hooked_slot_ptr;
    uintptr_t orig           = V310_LOAD_ACQ(&g_a7r3_hooked_orig_fn);
    if (!slot || orig == 0U) {
        return A7R3_ERR_BAD_STATE;
    }
    if (V310_LOAD_ACQ(slot) == (uintptr_t)&a7r3_r3v310_hooked_slot_passthrough) {
        V310_STORE_REL(slot, orig);
        v310_flush_slot_cacheline(slot);
    }
    g_a7r3_hooked_slot_ptr = NULL;
    V310_STORE_REL(&g_a7r3_hooked_orig_fn, 0U);
    return A7R3_OK;
}

A7R3Status a7r3_liro_stage2_dmm_loopback(A7R3R3V310TargetCtx *liro_ctx,
                                         uint32_t test_frames_26k,
                                         A7R3Stage2DmmReport *out_report) {
    if (out_report) {
        v310_memzero(out_report, sizeof(*out_report));
    }
    if (!liro_ctx || liro_ctx->dmm_allocated || liro_ctx->dma_quarantined) {
        return A7R3_ERR_BAD_STATE;
    }
    if (!liro_ctx->has_custom_liro_syms && liro_ctx->camaif_port5_this != NULL) {
        A7R3Status pf = r3v310_verify_boot_v310_rom(liro_ctx->camaif_port5_this);
        if (pf != A7R3_OK) {
            return pf;
        }
    }
    uint32_t nf = (test_frames_26k >= 16U && test_frames_26k <= 64U) ? test_frames_26k : 32U;
    uint32_t req_bytes = nf * A7R3_CRAW_HW_SLOT_26K_BYTES;
    void *cpu_va = NULL;
    uint32_t pa = r3v310_alloc_ring_uc(liro_ctx, A7R3_DMM_RAW_POOL_ID,
                                       req_bytes, A7R3_PAGE_ALIGN_BYTES, &cpu_va);
    if (pa == 0U || cpu_va == NULL) {
        return A7R3_ERR_NO_MEM;
    }
    if (out_report) {
        out_report->winning_pool_id = liro_ctx->active_pool_id;
        out_report->blk_handle      = liro_ctx->active_dmm_blk.blk_handle;
        out_report->phys_addr       = pa;
        out_report->allocated_bytes = liro_ctx->active_ring_bytes;
        out_report->requested_bytes = req_bytes;
    }
    /* Immediately return the `:uc` block via `DmmFree(blk_handle, 0)` (`0x63D2601B`)! */
    r3v310_free_ring_uc(liro_ctx, pa, cpu_va, liro_ctx->active_ring_bytes);
    return A7R3_OK;
}

A7R3HostCmd a7r3_liro_producer_poll_cmd(A7R3CrawRingCtrl *ctrl) {
    if (!ctrl) {
        return A7R3_CMD_NONE;
    }
    v310_invalidate_consumer_cacheline(ctrl);
    return (A7R3HostCmd)V310_LOAD_ACQ(&ctrl->host_cmd);
}

A7R3RecState a7r3_liro_producer_poll_consumer_ack(A7R3CrawRingCtrl *ctrl) {
    if (!ctrl) {
        return A7R3_REC_IDLE;
    }
    v310_invalidate_consumer_cacheline(ctrl);
    return (A7R3RecState)V310_LOAD_ACQ(&ctrl->consumer_ack_st);
}

bool a7r3_liro_producer_is_consumer_busy(A7R3CrawRingCtrl *ctrl) {
    A7R3RecState ack = a7r3_liro_producer_poll_consumer_ack(ctrl);
    return (ack == A7R3_REC_STARTING || ack == A7R3_REC_RUNNING);
}

/* Hardware ISR handler for Port 5 `DFE_INT 0x0F` */
void a7r3_r3v310_dfe_irq0f_isr(void) {
    volatile uint32_t *int_clr = (volatile uint32_t *)(uintptr_t)A7R3_MMIO_DFE_INT_CLEAR;
    *int_clr = (1UL << A7R3_DFE_IRQ_PORT5_RDCW0);

    uint32_t hb = V310_LOAD_ACQ(&g_a7r3_shared_ring_ctrl.isr_heartbeat);
    V310_STORE_REL(&g_a7r3_shared_ring_ctrl.isr_heartbeat, hb + 1U);

    if (V310_LOAD_ACQ(&g_a7r3_shared_ring_ctrl.state) == (uint32_t)A7R3_REC_RUNNING) {
        uint32_t w = V310_LOAD_ACQ(&g_a7r3_shared_ring_ctrl.write_seq);
        V310_STORE_REL(&g_a7r3_shared_ring_ctrl.write_seq, w + 1U);
        v310_sync_producer_cacheline(&g_a7r3_shared_ring_ctrl);
    }
}

/* ============================================================================
 * 3. Dedicated Split-OS Domain B: `Linux im.elf` Userland ADMA2 Consumer
 *    Writes directly from `ctrl->ring_phys_base` using `mcmn_buf_SetDirectFileArea`!
 * ============================================================================ */

void a7r3_calc_preset_sg_crop(const A7R3CrawPresetDesc *preset,
                              uint32_t hw_slot_bytes,
                              uint32_t *out_slot_off_bytes,
                              uint32_t *out_disk_frame_bytes,
                              uint16_t *out_hdr_raw_lines,
                              uint16_t *out_hdr_crop_y) {
    uint32_t slot_off   = 0U;
    uint32_t disk_bytes = preset ? preset->frame_bytes : hw_slot_bytes;
    uint16_t raw_lines  = 0U;
    uint16_t crop_y     = 0U;

    if (preset) {
        uint32_t eff_slot = (hw_slot_bytes != 0U) ? hw_slot_bytes : preset->frame_bytes;
        uint32_t full_slot = A7R3_HW_SLOT_BYTES(preset->sensor_w, preset->sensor_h);
        if (eff_slot >= full_slot && eff_slot > preset->frame_bytes) {
            /* Check if `4032x2277` 4K VSYNC slot can be zero-copy scatter-gather vertically
             * cropped to an exact `4096B`-aligned band (`4032 == 63 * 64`, so any `sg_y`
             * multiple of `64` lines lands on an exact `4096B` physical page & even `RGGB` row!):
             *   - `3.7K Scope (3680x1536)`: `sg_y = 384`, `disk_bytes = 6,193,152` (`-32.6%` SD BW!)
             *   - `3.2K 16:9  (3200x1792)`: `sg_y = 256`, `disk_bytes = 7,225,344` (`-21.3%` SD BW!) */
            uint32_t band_bytes = (uint32_t)preset->sensor_w * (uint32_t)preset->out_h;
            uint32_t center_y   = (uint32_t)(preset->sensor_h - preset->out_h) >> 1U;
            uint32_t sg_y       = (center_y + 32U) & ~63U;
            if (preset->sensor_w == 4032U &&
                (sg_y + (uint32_t)preset->out_h) <= (uint32_t)preset->sensor_h &&
                (band_bytes & (A7R3_PAGE_ALIGN_BYTES - 1U)) == 0U) {
                slot_off   = sg_y * 4032U;
                disk_bytes = band_bytes;
                raw_lines  = preset->out_h;
                crop_y     = 0U;
            } else {
                slot_off   = 0U;
                disk_bytes = eff_slot;
                raw_lines  = preset->sensor_h;
                crop_y     = (uint16_t)(((preset->sensor_h > preset->out_h)
                                             ? (((uint32_t)preset->sensor_h - (uint32_t)preset->out_h) >> 1U)
                                             : 0U) & ~1U);
            }
        } else {
            disk_bytes = eff_slot;
        }
    }

    if (out_slot_off_bytes)   *out_slot_off_bytes   = slot_off;
    if (out_disk_frame_bytes) *out_disk_frame_bytes = disk_bytes;
    if (out_hdr_raw_lines)    *out_hdr_raw_lines    = raw_lines;
    if (out_hdr_crop_y)       *out_hdr_crop_y       = crop_y;
}

static int32_t v310_write_phys_adma2_areas(const A7R3InfraFsysSymtab *fsys,
                                           void *hndl,
                                           const A7R3FsysDirectArea *areas,
                                           uint32_t area_cnt,
                                           uint32_t total_bytes) {
    if (!fsys || !hndl || !areas || area_cnt == 0U || area_cnt > A7R3_MCMN_MAX_DIRECT_AREAS ||
        !fsys->fsys_write || !fsys->set_direct_area || !fsys->clear_direct_area) {
        return -1;
    }
    if (total_bytes == 0U || total_bytes > A7R3_MCMN_MAX_DIRECT_BYTES ||
        (total_bytes & (A7R3_PAGE_ALIGN_BYTES - 1U)) != 0U) {
        return -1;
    }

    void    *direct_va  = NULL;
    uint32_t direct_len = 0U;
    /* Verified `libInfraMediaCommon.so @ 0xA0EC..0xA2FC` (`cmp.w r9, #0x8`):
     * r0 = total_bytes, r1 = align_bytes (4096), r2 = areas, r3 = area_cnt (1..8) */
    int32_t rc = fsys->set_direct_area(total_bytes, A7R3_PAGE_ALIGN_BYTES,
                                       areas, area_cnt, &direct_va, &direct_len);
    if (rc != 0 || direct_va == NULL || direct_len != total_bytes) {
        return -1;
    }
    int32_t nw = fsys->fsys_write(hndl, direct_va, direct_len);
    fsys->clear_direct_area(direct_va);
    return nw;
}

static int32_t v310_write_phys_adma2(const A7R3InfraFsysSymtab *fsys,
                                     void *hndl,
                                     uint32_t phys_addr,
                                     uint32_t bytes) {
    if ((phys_addr & (A7R3_PAGE_ALIGN_BYTES - 1U)) != 0U) {
        return -1;
    }
    A7R3FsysDirectArea area;
    area.phys_addr = phys_addr;
    area.size      = bytes;
    return v310_write_phys_adma2_areas(fsys, hndl, &area, 1U, bytes);
}

/* Build 1..8 coalesced `A7R3FsysDirectArea` scatter-gather extents for `frame_cnt` (`<= 8`)
 * ring frames (handling BOTH 4K vertical band crop AND ring wrap-around in ONE `Fsys_Write`!) */
static int32_t v310_write_slots_adma2_sg(const A7R3InfraFsysSymtab *fsys,
                                         void *hndl,
                                         uint32_t ring_pa,
                                         uint32_t ring_mask,
                                         uint32_t hw_slot_bytes,
                                         uint32_t slot_off_bytes,
                                         uint32_t disk_frame_bytes,
                                         uint32_t start_seq,
                                         uint32_t frame_cnt) {
    if (frame_cnt == 0U || frame_cnt > A7R3_MCMN_MAX_DIRECT_AREAS ||
        (slot_off_bytes & (A7R3_PAGE_ALIGN_BYTES - 1U)) != 0U ||
        (disk_frame_bytes & (A7R3_PAGE_ALIGN_BYTES - 1U)) != 0U) {
        return -1;
    }
    A7R3FsysDirectArea areas[A7R3_MCMN_MAX_DIRECT_AREAS];
    uint32_t area_cnt    = 0U;
    uint32_t total_bytes = 0U;

    for (uint32_t i = 0U; i < frame_cnt; ++i) {
        uint32_t slot  = (start_seq + i) & ring_mask;
        uint32_t slice = ring_pa + (slot * hw_slot_bytes) + slot_off_bytes;
        if ((slice & (A7R3_PAGE_ALIGN_BYTES - 1U)) != 0U) {
            return -1;
        }
        if (area_cnt > 0U &&
            (areas[area_cnt - 1U].phys_addr + areas[area_cnt - 1U].size) == slice) {
            areas[area_cnt - 1U].size += disk_frame_bytes;
        } else {
            areas[area_cnt].phys_addr = slice;
            areas[area_cnt].size      = disk_frame_bytes;
            area_cnt++;
        }
        total_bytes += disk_frame_bytes;
    }
    return v310_write_phys_adma2_areas(fsys, hndl, areas, area_cnt, total_bytes);
}

static void v310_fill_craw_hdr(A7R3CrawHeaderV1 *hdr,
                               const A7R3CrawPresetDesc *preset,
                               uint32_t hw_slot_bytes,
                               const A7R3ClipCameraMeta *meta,
                               bool has_wav,
                               uint32_t total_frames,
                               uint32_t seg_idx,
                               uint32_t first_frame_idx) {
    uint32_t disk_fbytes = 0U;
    uint16_t raw_lines   = 0U;
    uint16_t crop_y      = 0U;
    a7r3_calc_preset_sg_crop(preset, hw_slot_bytes, NULL, &disk_fbytes, &raw_lines, &crop_y);

    v310_memzero(hdr, sizeof(*hdr));
    v310_memcpy(hdr->magic, "A7R3CRAW", 8U);
    hdr->version        = 1U;
    hdr->enc_type       = A7R3_CRAW_ENC_TYPE;
    hdr->width          = preset->out_w;
    hdr->height         = preset->out_h;
    hdr->frame_bytes    = disk_fbytes;
    hdr->fps_num        = preset->fps_num;
    hdr->fps_den        = preset->fps_den;
    hdr->iso            = meta->iso;
    hdr->shutter_den    = meta->shutter_den;
    for (int i = 0; i < 4; ++i) {
        hdr->y_knots_7010[i] = meta->y_knots_7010[i];
        hdr->black_level[i]  = meta->black_level[i];
        hdr->wb_rggb[i]      = meta->wb_rggb[i];
    }
    hdr->white_level     = meta->white_level;
    hdr->audio_rate_hz   = has_wav ? A7R3_AUDIO_SAMPLE_RATE : 0U;
    hdr->audio_channels  = has_wav ? A7R3_AUDIO_CHANNELS    : 0U;
    hdr->audio_bits      = has_wav ? A7R3_AUDIO_BITS        : 0U;
    hdr->total_frames    = total_frames;
    hdr->segment_index   = seg_idx;
    hdr->first_frame_idx = first_frame_idx;

    if (raw_lines > 0U && disk_fbytes > preset->frame_bytes) {
        hdr->pitch_bytes  = preset->sensor_w;
        hdr->raw_lines    = raw_lines;
        hdr->crop_x_px    = preset->lcut_px;
        hdr->crop_y_lines = crop_y;
    }
}

static void v310_fill_wav_hdr44(A7R3WavHeader44 *wh, uint32_t data_bytes) {
    v310_memzero(wh, sizeof(*wh));
    v310_memcpy(wh->riff_id, "RIFF", 4U);
    wh->riff_size       = (data_bytes <= (0xFFFFFFFFUL - 36UL)) ? (36U + data_bytes) : 0xFFFFFFFFUL;
    v310_memcpy(wh->wave_id, "WAVE", 4U);
    v310_memcpy(wh->fmt_id,  "fmt ", 4U);
    wh->fmt_size        = 16U;
    wh->audio_format    = 1U;
    wh->num_channels    = A7R3_AUDIO_CHANNELS;
    wh->sample_rate     = A7R3_AUDIO_SAMPLE_RATE;
    wh->byte_rate       = A7R3_AUDIO_BYTE_RATE;
    wh->block_align     = A7R3_AUDIO_BLOCK_ALIGN;
    wh->bits_per_sample = A7R3_AUDIO_BITS;
    v310_memcpy(wh->data_id, "data", 4U);
    wh->data_bytes      = data_bytes;
}

/* Flush active `.CRW` handle (binding PrFILE2 thread context) and drop ALL `16 KiB` PrFILE2
 * data cache pages (`[vol + 0x705c]`) via `pf2_sync(drv, 1) -> PFCACHE_FreeAllCaches(vol)`!
 * Prevents `PFCACHE_WriteDataNumSectorAndFreeIfNeeded` (`0x327E0`) from executing
 * `pf_memcpy(cache_page, direct_token_0x00000001 + off, len)` -> instant `SIGSEGV`! */
static void v310_consumer_drop_prfile_cache(const A7R3LinuxConsumer *cons) {
    if (!cons) {
        return;
    }
    if (cons->craw_hndl && cons->fsys.fsys_flush) {
        (void)cons->fsys.fsys_flush(cons->craw_hndl);
    }
    if (cons->wav_hndl && cons->fsys.fsys_flush) {
        (void)cons->fsys.fsys_flush(cons->wav_hndl);
    }
    /* `PFVOL_GetVolumeFromDrvChar` (`0x4C07C`) strictly accepts `'A'..'F'` (`cmp r0, #5`)! */
    if (cons->fsys.pf2_sync &&
        cons->media_dir[0] >= 'A' && cons->media_dir[0] <= 'F' &&
        cons->media_dir[1] == ':') {
        (void)cons->fsys.pf2_sync((int32_t)(uint8_t)cons->media_dir[0], 1);
    }
}

static A7R3Status v310_write_lpcm_staged(A7R3LinuxConsumer *cons,
                                         uint32_t ring_off,
                                         uint32_t bytes,
                                         uint32_t ring_sz,
                                         uint32_t *inout_wav_total,
                                         uint32_t *inout_wrote_b) {
    uint32_t rem = bytes;
    uint32_t off = ring_off;
    while (rem > 0U) {
        uint32_t step = (rem > (uint32_t)sizeof(cons->lpcm_stage_buf))
                            ? (uint32_t)sizeof(cons->lpcm_stage_buf)
                            : rem;
        const uint8_t *src_p = cons->lpcm_user_va + off;
        if ((((uintptr_t)src_p) & 3U) == 0U && (step & 3U) == 0U) {
            const volatile uint32_t *sv = (const volatile uint32_t *)src_p;
            uint32_t *dv                = (uint32_t *)(void *)cons->lpcm_stage_buf;
            uint32_t nw32               = step >> 2U;
            for (uint32_t i = 0U; i < nw32; ++i) {
                dv[i] = sv[i];
            }
        } else {
            const volatile uint8_t *sb = (const volatile uint8_t *)src_p;
            for (uint32_t i = 0U; i < step; ++i) {
                cons->lpcm_stage_buf[i] = sb[i];
            }
        }
        if (cons->fsys.fsys_write(cons->wav_hndl, cons->lpcm_stage_buf, step) != (int32_t)step) {
            return A7R3_ERR_IO_WRITE;
        }
        off += step;
        rem -= step;
        *inout_wav_total += step;
        *inout_wrote_b   += step;
        V310_STORE_REL(&cons->shared_ctrl->lpcm_read_off, (off >= ring_sz) ? 0U : off);
        V310_STORE_REL(&cons->shared_ctrl->wav_data_bytes, *inout_wav_total);
    }
    return A7R3_OK;
}

static A7R3Status v310_consumer_drain_lpcm(A7R3LinuxConsumer *cons) {
    A7R3CrawRingCtrl *ctrl = cons->shared_ctrl;
    const uint32_t ring_sz = cons->active_lpcm_bytes;
    const uint32_t cur_pa  = ctrl ? V310_LOAD_ACQ(&ctrl->lpcm_phys_base) : 0U;
    const uint32_t cur_sz  = (ctrl ? V310_LOAD_ACQ(&ctrl->lpcm_ring_bytes) : 0U) &
                             ~(A7R3_AUDIO_BLOCK_ALIGN - 1U);
    if (!cons->wav_hndl || !cons->lpcm_user_va || ring_sz < A7R3_AUDIO_BLOCK_ALIGN ||
        cur_sz != ring_sz || (cons->active_lpcm_pa != 0U && cur_pa != cons->active_lpcm_pa)) {
        return A7R3_OK;
    }
    uint32_t wp = 0U, rp = 0U;
    (void)v310_udivmod32(V310_LOAD_ACQ(&ctrl->lpcm_write_off), ring_sz, &wp);
    (void)v310_udivmod32(V310_LOAD_ACQ(&ctrl->lpcm_read_off),  ring_sz, &rp);
    wp &= ~(A7R3_AUDIO_BLOCK_ALIGN - 1U);
    rp &= ~(A7R3_AUDIO_BLOCK_ALIGN - 1U);
    if (wp == rp) {
        return A7R3_OK;
    }
    uint32_t cur_wav = V310_LOAD_ACQ(&ctrl->wav_data_bytes);
    /* Prevent 32-bit RIFF WAVE `data_bytes` wrap-around past 4 GiB (~6.2 hours @ 48kHz stereo) */
    const uint32_t kMaxWavBytes = 0xFFFF0000UL;
    if (cur_wav >= kMaxWavBytes) {
        V310_STORE_REL(&ctrl->lpcm_read_off, wp);
        return A7R3_OK;
    }
    uint32_t max_add = (kMaxWavBytes - cur_wav) & ~(A7R3_AUDIO_BLOCK_ALIGN - 1U);
    uint32_t wrote_b = 0U;

    if (wp > rp) {
        uint32_t chunk = wp - rp;
        if (chunk > max_add) chunk = max_add;
        if (v310_write_lpcm_staged(cons, rp, chunk, ring_sz, &cur_wav, &wrote_b) != A7R3_OK) {
            return A7R3_ERR_IO_WRITE;
        }
    } else {
        uint32_t tail_b = ring_sz - rp;
        uint32_t w1     = (tail_b > max_add) ? max_add : tail_b;
        if (v310_write_lpcm_staged(cons, rp, w1, ring_sz, &cur_wav, &wrote_b) != A7R3_OK) {
            return A7R3_ERR_IO_WRITE;
        }
        uint32_t rem_add = max_add - w1;
        uint32_t w2      = (wp > rem_add) ? rem_add : wp;
        if (v310_write_lpcm_staged(cons, 0U, w2, ring_sz, &cur_wav, &wrote_b) != A7R3_OK) {
            return A7R3_ERR_IO_WRITE;
        }
    }
    V310_STORE_REL(&ctrl->lpcm_read_off, wp);
    /* On small-cluster (`< 16 KiB`) FAT32 SD cards, a sub-sector `.WAV` write (`PFSEC_WriteData`)
     * populates a `16 KiB` PrFILE2 data cache page that can overlap a neighbor `.CRW` cluster!
     * Drop the PrFILE2 data cache immediately so the next `ADMA2` direct token never hits `pf_memcpy`! */
    if (wrote_b > 0U && cons->sd_cluster_bytes > 0U && cons->sd_cluster_bytes < 16384U) {
        v310_consumer_drop_prfile_cache(cons);
    }
    return A7R3_OK;
}

static uint32_t v310_clamp_8dot3_clip_idx(uint32_t clip_idx) {
    if (clip_idx == 0U) {
        return 1U;
    }
    if (clip_idx > 99999U) {
        uint32_t rem = 0U;
        (void)v310_udivmod32(clip_idx - 1U, 99999U, &rem);
        return 1U + rem;
    }
    return clip_idx;
}

static void v310_build_seg_craw_path(char *out, size_t cap,
                                     const char *media_dir,
                                     uint32_t clip_idx,
                                     uint32_t seg_idx) {
    const uint32_t c_idx = v310_clamp_8dot3_clip_idx(clip_idx);
    size_t p = v310_append_str(out, cap, 0U, media_dir);
    if (p > 0U && out[p - 1U] != '/') {
        p = v310_append_str(out, cap, p, "/");
    }
    p = v310_append_str(out, cap, p, "MOV");
    p = v310_append_u32_pad(out, cap, p, c_idx, 5U);
    if (seg_idx == 0U) {
        (void)v310_append_str(out, cap, p, A7R3_CRAW_FILE_EXT);
    } else {
        /* Strict `8.3` spanned extension: `.C01` .. `.C99` (`fsys_CreatePathInfo` compliant!) */
        uint32_t s_idx = (seg_idx <= 99U) ? seg_idx : 99U;
        p = v310_append_str(out, cap, p, ".C");
        (void)v310_append_u32_pad(out, cap, p, s_idx, 2U);
    }
}

bool a7r3_calc_fsys_space_bytes(const A7R3FsysFreeSpace *fs,
                                uint64_t *out_free_bytes,
                                uint64_t *out_total_bytes) {
    if (out_free_bytes)  *out_free_bytes  = 0ULL;
    if (out_total_bytes) *out_total_bytes = 0ULL;
    if (!fs || fs->bytes_per_sector == 0U || fs->sectors_per_cluster == 0U ||
        fs->total_clusters == 0U) {
        return false;
    }
    /* Guard 32-bit `cluster_bytes` against corrupt `bps * spc` overflow without `__aeabi_uidiv`,
     * then compute 64-bit byte totals via ARMv7 `umull` (matching `fsysDepLog_FreeSpaceInfo @ 0x28B14`)! */
    if (fs->bytes_per_sector > v310_udivmod32(0xFFFFFFFFUL, fs->sectors_per_cluster, NULL)) {
        return false;
    }
    uint32_t cluster_bytes = fs->bytes_per_sector * fs->sectors_per_cluster;
    if (out_free_bytes) {
        *out_free_bytes = (uint64_t)cluster_bytes * (uint64_t)fs->free_clusters;
    }
    if (out_total_bytes) {
        *out_total_bytes = (uint64_t)cluster_bytes * (uint64_t)fs->total_clusters;
    }
    return true;
}

static bool v310_has_sd_free_reserve(A7R3LinuxConsumer *cons) {
    if (!cons->fsys.get_free_space || cons->media_dir[0] < 'A' ||
        cons->media_dir[0] > 'Z' || cons->media_dir[1] != ':') {
        return true;
    }
    _Alignas(8) A7R3FsysFreeSpace info;
    v310_memzero(&info, sizeof(info));
    if (cons->fsys.get_free_space((int32_t)(uint8_t)cons->media_dir[0], &info) != 0) {
        return true;
    }
    uint64_t free_b  = 0ULL;
    uint64_t total_b = 0ULL;
    if (!a7r3_calc_fsys_space_bytes(&info, &free_b, &total_b)) {
        return true;
    }
    cons->sd_cluster_bytes = info.bytes_per_sector * info.sectors_per_cluster;
    return free_b >= A7R3_SD_MIN_FREE_RESERVE_BYTES;
}

static void v310_consumer_patch_and_close_craw_seg(A7R3LinuxConsumer *cons,
                                                   const A7R3CrawPresetDesc *preset,
                                                   uint32_t hw_slot_bytes,
                                                   bool has_wav) {
    if (!cons->craw_hndl) {
        return;
    }
    if (preset && cons->fsys.fsys_seek &&
        (cons->seg_written_frames > 0U || (cons->wav_hndl != NULL && !has_wav))) {
        /* Explicit 8B alignment required by `Fsys_Seek @ 0x18F0E: strd r10, r11, [r5]`! */
        _Alignas(8) int64_t new_pos = 0;
        v310_fill_craw_hdr(&cons->hdr_page, preset, hw_slot_bytes,
                           &cons->cam_meta, has_wav,
                           cons->seg_written_frames, cons->seg_index, cons->seg_first_frame);
        if (cons->fsys.fsys_seek(cons->craw_hndl, 0, 0, &new_pos) == 0) {
            (void)cons->fsys.fsys_write(cons->craw_hndl, &cons->hdr_page, A7R3_CRAW_HEADER_BYTES);
        }
    }
    if (cons->fsys.fsys_flush) {
        (void)cons->fsys.fsys_flush(cons->craw_hndl);
    }
    (void)cons->fsys.fsys_close(cons->craw_hndl);
    cons->craw_hndl = NULL;
}

static void v310_consumer_patch_and_close_files(A7R3LinuxConsumer *cons) {
    A7R3CrawRingCtrl *ctrl = cons->shared_ctrl;
    const A7R3CrawPresetDesc *preset =
        ctrl ? a7r3_craw_get_preset((A7R3CrawPresetId)V310_LOAD_ACQ(&ctrl->preset_id)) : NULL;
    uint32_t hw_slot  = ctrl ? V310_LOAD_ACQ(&ctrl->frame_bytes) : 0U;
    uint32_t wav_b    = ctrl ? V310_LOAD_ACQ(&ctrl->wav_data_bytes) : 0U;
    bool     has_wav  = (cons->wav_hndl != NULL) && (wav_b >= A7R3_AUDIO_BLOCK_ALIGN);

    v310_consumer_patch_and_close_craw_seg(cons, preset, hw_slot, has_wav);

    if (cons->wav_hndl) {
        if (cons->fsys.fsys_seek) {
            _Alignas(8) int64_t new_pos = 0;
            A7R3WavHeader44 wh;
            v310_fill_wav_hdr44(&wh, wav_b);
            if (cons->fsys.fsys_seek(cons->wav_hndl, 0, 0, &new_pos) == 0) {
                (void)cons->fsys.fsys_write(cons->wav_hndl, &wh, sizeof(wh));
            }
        }
        if (cons->fsys.fsys_flush) {
            (void)cons->fsys.fsys_flush(cons->wav_hndl);
        }
        (void)cons->fsys.fsys_close(cons->wav_hndl);
        cons->wav_hndl          = NULL;
    }
    cons->active_lpcm_pa    = 0U;
    cons->active_lpcm_bytes = 0U;
}

static A7R3Status v310_consumer_rollover_segment(A7R3LinuxConsumer *cons,
                                                 const A7R3CrawPresetDesc *preset,
                                                 uint32_t hw_slot_bytes) {
    A7R3CrawRingCtrl *ctrl = cons->shared_ctrl;
    v310_consumer_patch_and_close_craw_seg(cons, preset, hw_slot_bytes, (cons->wav_hndl != NULL));

    uint32_t next_seg   = cons->seg_index + 1U;
    uint32_t next_first = V310_LOAD_ACQ(&ctrl->written_frames);
    uint32_t clip_idx   = V310_LOAD_ACQ(&ctrl->clip_index);

    v310_build_seg_craw_path(cons->craw_path, sizeof(cons->craw_path),
                             cons->media_dir, clip_idx, next_seg);
    if (cons->fsys.fsys_open(cons->craw_path, &cons->craw_hndl, A7R3_FSYS_OPEN_MODE_CREATE_RW) != 0 ||
        !cons->craw_hndl) {
        cons->craw_hndl = NULL;
        return A7R3_ERR_IO_OPEN;
    }
    cons->seg_index          = next_seg;
    cons->seg_first_frame    = next_first;
    cons->seg_written_frames = 0U;

    v310_fill_craw_hdr(&cons->hdr_page, preset, hw_slot_bytes,
                       &cons->cam_meta, (cons->wav_hndl != NULL),
                       0U, next_seg, next_first);
    if (cons->fsys.fsys_write(cons->craw_hndl, &cons->hdr_page, A7R3_CRAW_HEADER_BYTES) !=
        (int32_t)A7R3_CRAW_HEADER_BYTES) {
        (void)cons->fsys.fsys_close(cons->craw_hndl);
        cons->craw_hndl = NULL;
        return A7R3_ERR_IO_WRITE;
    }
    v310_consumer_drop_prfile_cache(cons);
    return A7R3_OK;
}

static bool v310_starts_with(const char *s, const char *pfx) {
    if (!s || !pfx) return false;
    while (*pfx != '\0') {
        if (*s++ != *pfx++) return false;
    }
    return true;
}

static bool v310_match_dir_prefix(const char *path, const char *dir_pfx) {
    if (!v310_starts_with(path, dir_pfx)) return false;
    size_t n = 0U;
    while (dir_pfx[n] != '\0') ++n;
    return (path[n] == '\0' || path[n] == '/');
}

static bool v310_has_dotdot_segment(const char *p) {
    for (size_t i = 0U; p[i] != '\0'; ++i) {
        if (p[i] == '.' && p[i + 1U] == '.' &&
            (i == 0U || p[i - 1U] == '/' || p[i - 1U] == ':' || p[i - 1U] == '\\') &&
            (p[i + 2U] == '\0' || p[i + 2U] == '/' || p[i + 2U] == '\\')) {
            return true;
        }
    }
    return false;
}

static const char *v310_skip_redundant_root_slashes(const char *p) {
    if (!p || p[0] != '/') {
        return p;
    }
    /* Collapse `"///tmp"` or `"/./tmp"` to `"/tmp"` so POSIX slash/dot aliases NEVER bypass checks! */
    while (p[0] == '/') {
        if (p[1] == '/') {
            ++p;
        } else if (p[1] == '.' && (p[2] == '/' || p[2] == '\0')) {
            p += (p[2] == '/') ? 2 : 1;
        } else {
            break;
        }
    }
    return p;
}

bool a7r3_is_forbidden_camera_flash_path(const char *path) {
    if (!path || path[0] == '\0' || v310_has_dotdot_segment(path)) {
        return true;
    }
    const char *norm = v310_skip_redundant_root_slashes(path);
    /* `/tmp_bt` is pure `tmpfs` RAM on ILCE-7RM3 v3.10 — explicitly allowed! */
    if (v310_match_dir_prefix(norm, A7R3_PURE_RAM_TMPFS_DIR)) {
        return false;
    }
    /* `/tmp` (`nflasha2`), `/usr` (`nflasha15`), `/etc`, `/system`, `/setting`, `/dev/nflash*`
     * all reside on persistent camera NAND flash and MUST NEVER be written! */
    if (v310_starts_with(norm, "/dev/nflash") ||
        v310_match_dir_prefix(norm, "/tmp") ||
        v310_match_dir_prefix(norm, "/usr") ||
        v310_match_dir_prefix(norm, "/etc") ||
        v310_match_dir_prefix(norm, "/system") ||
        v310_match_dir_prefix(norm, "/setting")) {
        return true;
    }
    return false;
}

static bool v310_is_drive_root_path(const char *p) {
    return (p != NULL && p[0] >= 'A' && p[0] <= 'Z' && p[1] == ':' &&
            (p[2] == '\0' || (p[2] == '/' && p[3] == '\0')));
}

static bool v310_is_drive_ready(const A7R3LinuxConsumer *cons) {
    if (!cons || !cons->fsys.get_free_space || !v310_is_drive_root_path(cons->media_dir)) {
        return true;
    }
    _Alignas(8) A7R3FsysFreeSpace info;
    v310_memzero(&info, sizeof(info));
    if (cons->fsys.get_free_space((int32_t)(uint8_t)cons->media_dir[0], &info) != 0) {
        return false;
    }
    uint64_t free_b = 0ULL;
    if (!a7r3_calc_fsys_space_bytes(&info, &free_b, NULL)) {
        return false;
    }
    return free_b >= A7R3_SD_MIN_FREE_RESERVE_BYTES;
}

A7R3Status a7r3_linux_consumer_resolve_sd_drive(A7R3LinuxConsumer *cons,
                                                char out_drive_root[8]) {
    if (!cons) {
        return A7R3_ERR_INVALID_ARG;
    }
    int32_t chosen           = -1;
    int32_t first_mounted_dl = -1;

    /* 1. Primary path: query `Fsys_GetDriveLetter` (`libObj.so @ 0x1581B8`) for Slot 1 UHS-II
     *    (`/dev/mmca1`, `/dev/mmca`) then Slot 2 (`/dev/mmcb1`, `/dev/mmcb`). */
    if (cons->fsys.get_drive_letter) {
        const char *const k_devs[4] = {
            A7R3_FSYS_SLOT1_PART,
            A7R3_FSYS_SLOT1_MOUNT,
            A7R3_FSYS_SLOT2_PART,
            A7R3_FSYS_SLOT2_MOUNT
        };
        for (uint32_t i = 0U; i < 4U; ++i) {
            int32_t dl = cons->fsys.get_drive_letter(k_devs[i]);
            if (dl >= 'A' && dl <= 'Z') {
                if (first_mounted_dl < 0) {
                    first_mounted_dl = dl;
                }
                if (cons->fsys.get_free_space != NULL) {
                    _Alignas(8) A7R3FsysFreeSpace info;
                    v310_memzero(&info, sizeof(info));
                    if (cons->fsys.get_free_space(dl, &info) == 0) {
                        uint64_t free_b = 0ULL;
                        if (a7r3_calc_fsys_space_bytes(&info, &free_b, NULL) &&
                            free_b < A7R3_SD_MIN_FREE_RESERVE_BYTES) {
                            continue;
                        }
                    }
                }
                chosen = dl;
                break;
            }
        }
        if (chosen < 0 && first_mounted_dl >= 'A') {
            chosen = first_mounted_dl;
        }
    }

    /* 2. Fallback path: scan `'A'..'Z'` via `Fsys_GetFreeSpace(drv, info40)` (`libObj @ 0x158764`)
     *    and select the mounted removable drive with the largest free/total capacity! */
    if (chosen < 0 && cons->fsys.get_free_space) {
        uint64_t best_free  = 0ULL;
        uint64_t best_total = 0ULL;
        for (int32_t dl = 'A'; dl <= 'Z'; ++dl) {
            _Alignas(8) A7R3FsysFreeSpace info;
            v310_memzero(&info, sizeof(info));
            if (cons->fsys.get_free_space(dl, &info) == 0) {
                uint64_t free_b  = 0ULL;
                uint64_t total_b = 0ULL;
                (void)a7r3_calc_fsys_space_bytes(&info, &free_b, &total_b);
                if (chosen < 0 || free_b > best_free ||
                    (free_b == best_free && total_b > best_total)) {
                    chosen     = dl;
                    best_free  = free_b;
                    best_total = total_b;
                }
            }
        }
    }

    if (chosen < 'A' || chosen > 'Z') {
        return A7R3_ERR_IO_OPEN;
    }
    cons->media_dir[0] = (char)chosen;
    cons->media_dir[1] = ':';
    cons->media_dir[2] = '\0';
    if (out_drive_root) {
        out_drive_root[0] = (char)chosen;
        out_drive_root[1] = ':';
        out_drive_root[2] = '\0';
    }
    return A7R3_OK;
}

A7R3Status a7r3_linux_consumer_init(A7R3LinuxConsumer *cons,
                                    A7R3CrawRingCtrl *mapped_ctrl,
                                    const A7R3InfraFsysSymtab *fsys_syms,
                                    const char *media_dir) {
    if (!cons || !mapped_ctrl || !fsys_syms || !fsys_syms->fsys_open ||
        !fsys_syms->fsys_write || !fsys_syms->fsys_close ||
        !fsys_syms->set_direct_area || !fsys_syms->clear_direct_area) {
        return A7R3_ERR_INVALID_ARG;
    }
    const char *dir = (media_dir && media_dir[0] != '\0') ? media_dir : A7R3_FSYS_SLOT1_MOUNT;
    /* Always forbid `/dev/nflash*` (including `///dev/nflash*`), `".."`, and path truncation!
     * Forbid ALL camera NAND flash paths on ARM! */
    const char *norm_dir = v310_skip_redundant_root_slashes(dir);
    size_t dir_len = 0U;
    while (dir[dir_len] != '\0') {
        ++dir_len;
    }
    if (dir_len >= sizeof(cons->media_dir) ||
        v310_has_dotdot_segment(dir) || v310_starts_with(norm_dir, "/dev/nflash")) {
        return A7R3_ERR_INVALID_ARG;
    }
#if defined(__arm__)
    if (a7r3_is_forbidden_camera_flash_path(dir)) {
        return A7R3_ERR_INVALID_ARG;
    }
#endif

    v310_memzero(cons, sizeof(*cons));
    cons->shared_ctrl = mapped_ctrl;
    cons->fsys        = *fsys_syms;
    a7r3_craw_default_camera_meta(&cons->cam_meta);

    (void)v310_append_str(cons->media_dir, sizeof(cons->media_dir), 0U, dir);
    if (v310_starts_with(cons->media_dir, "/dev/mmc")) {
        (void)a7r3_linux_consumer_resolve_sd_drive(cons, NULL);
    }
    return A7R3_OK;
}

A7R3Status a7r3_linux_consumer_attach_lpcm(A7R3LinuxConsumer *cons,
                                           const void *lpcm_user_va) {
    if (!cons) {
        return A7R3_ERR_INVALID_ARG;
    }
    cons->lpcm_user_va = (const uint8_t *)lpcm_user_va;
    return A7R3_OK;
}

void a7r3_linux_consumer_set_spanning(A7R3LinuxConsumer *cons, bool enable) {
    if (cons) {
        cons->enable_spanning = enable;
    }
}

static void v310_post_stop_unless_standby(A7R3CrawRingCtrl *ctrl) {
    if (ctrl && V310_LOAD_ACQ(&ctrl->host_cmd) != (uint32_t)A7R3_CMD_STANDBY_INACT) {
        V310_STORE_REL(&ctrl->host_cmd, (uint32_t)A7R3_CMD_STOP_REC);
    }
}

A7R3Status a7r3_linux_consumer_open_clip(A7R3LinuxConsumer *cons,
                                         const A7R3ClipCameraMeta *meta) {
    if (!cons || !cons->shared_ctrl) {
        return A7R3_ERR_INVALID_ARG;
    }
    if (cons->craw_hndl != NULL || cons->wav_hndl != NULL) {
        return A7R3_ERR_BAD_STATE;
    }
    A7R3CrawRingCtrl *ctrl = cons->shared_ctrl;
    /* Verify magic & acquire-synchronize with `LIRO` producer's `A7R3_REC_RUNNING`! */
    if (V310_LOAD_ACQ(&ctrl->magic) != A7R3_RING_CTRL_MAGIC ||
        V310_LOAD_ACQ(&ctrl->state) != (uint32_t)A7R3_REC_RUNNING) {
        return A7R3_ERR_BAD_STATE;
    }
    uint32_t ring_pa    = V310_LOAD_ACQ(&ctrl->ring_phys_base);
    uint32_t ring_n     = V310_LOAD_ACQ(&ctrl->ring_frames);
    uint32_t fbytes     = V310_LOAD_ACQ(&ctrl->frame_bytes);
    uint32_t lpcm_bytes = V310_LOAD_ACQ(&ctrl->lpcm_ring_bytes) & ~(A7R3_AUDIO_BLOCK_ALIGN - 1U);
    const A7R3CrawPresetDesc *preset =
        a7r3_craw_get_preset((A7R3CrawPresetId)V310_LOAD_ACQ(&ctrl->preset_id));
    if (!preset || ring_pa == 0U ||
        ring_n < A7R3_CRAW_RING_FRAMES_MIN || ring_n > A7R3_CRAW_RING_FRAMES_MAX ||
        (ring_n & (ring_n - 1U)) != 0U || (ring_n % A7R3_CRAW_BATCH_FRAMES) != 0U ||
        fbytes < preset->frame_bytes || fbytes > 0x01000000UL ||
        (fbytes & (A7R3_PAGE_ALIGN_BYTES - 1U)) != 0U ||
        ring_pa > (0xFFFFFFFFUL - (ring_n * fbytes))) {
        return A7R3_ERR_BAD_STATE;
    }
    if (meta) {
        cons->cam_meta = *meta;
    } else {
        /* Apply optional live ISO / Shutter / RGGB WB posted on Consumer Cache Line 1! */
        uint32_t l_iso = V310_LOAD_ACQ(&ctrl->live_iso);
        uint32_t l_sh  = V310_LOAD_ACQ(&ctrl->live_shutter_den);
        uint32_t l_rg  = V310_LOAD_ACQ(&ctrl->live_wb_rg);
        uint32_t l_gb  = V310_LOAD_ACQ(&ctrl->live_wb_gb);
        if (l_iso != 0U) cons->cam_meta.iso = l_iso;
        if (l_sh != 0U)  cons->cam_meta.shutter_den = l_sh;
        if (l_rg != 0U && l_gb != 0U) {
            cons->cam_meta.wb_rggb[0] = (int16_t)(l_rg & 0xFFFFU);
            cons->cam_meta.wb_rggb[1] = (int16_t)((l_rg >> 16) & 0xFFFFU);
            cons->cam_meta.wb_rggb[2] = (int16_t)(l_gb & 0xFFFFU);
            cons->cam_meta.wb_rggb[3] = (int16_t)((l_gb >> 16) & 0xFFFFU);
        }
    }

    /* Claim `A7R3_REC_STARTING` on Consumer Line 1 BEFORE blocking inside exFAT `Fsys_Open`,
     * then Dekker-recheck `ctrl->state == RUNNING` so a rapid double-tap STOP during `Fsys_Open`
     * can NEVER race `a7r3_liro_producer_release_ring` (`DmmFree`) against file creation! */
    V310_STORE_REL(&ctrl->consumer_ack_st, (uint32_t)A7R3_REC_STARTING);
    if (V310_LOAD_ACQ(&ctrl->state) != (uint32_t)A7R3_REC_RUNNING) {
        V310_STORE_REL(&ctrl->consumer_ack_st, (uint32_t)A7R3_REC_ARMED);
        return A7R3_ERR_BAD_STATE;
    }

    /* Re-resolve dynamic `'A:'..'Z:'` SD drive letter at clip open if card was swapped or filled! */
    if (v310_starts_with(cons->media_dir, "/dev/mmc") ||
        (v310_is_drive_root_path(cons->media_dir) && !v310_is_drive_ready(cons))) {
        (void)a7r3_linux_consumer_resolve_sd_drive(cons, NULL);
    }

    uint32_t prev_clip = V310_LOAD_ACQ(&ctrl->clip_index);
    uint32_t next_clip = (prev_clip >= 99999U) ? 1U : (prev_clip + 1U);
    cons->seg_index          = 0U;
    cons->seg_first_frame    = 0U;
    cons->seg_written_frames = 0U;
    v310_build_seg_craw_path(cons->craw_path, sizeof(cons->craw_path),
                             cons->media_dir, next_clip, 0U);

    size_t pw = v310_append_str(cons->wav_path, sizeof(cons->wav_path), 0U, cons->media_dir);
    if (pw > 0U && cons->wav_path[pw - 1U] != '/') {
        pw = v310_append_str(cons->wav_path, sizeof(cons->wav_path), pw, "/");
    }
    pw = v310_append_str(cons->wav_path, sizeof(cons->wav_path), pw, "MOV");
    pw = v310_append_u32_pad(cons->wav_path, sizeof(cons->wav_path), pw, next_clip, 5U);
    (void)v310_append_str(cons->wav_path, sizeof(cons->wav_path), pw, A7R3_WAV_FILE_EXT);

    const bool want_wav = cons->cam_meta.record_wav_sync &&
                          (cons->lpcm_user_va != NULL) &&
                          (lpcm_bytes >= A7R3_AUDIO_BLOCK_ALIGN);

    cons->active_lpcm_pa    = want_wav ? V310_LOAD_ACQ(&ctrl->lpcm_phys_base) : 0U;
    cons->active_lpcm_bytes = want_wav ? lpcm_bytes : 0U;
    cons->craw_hndl = NULL;
    cons->wav_hndl  = NULL;
    /* Refuse to create empty 4KB/44B stub files if the SD card already has `< 64 MiB` free! */
    if (!v310_has_sd_free_reserve(cons) ||
        cons->fsys.fsys_open(cons->craw_path, &cons->craw_hndl, A7R3_FSYS_OPEN_MODE_CREATE_RW) != 0 ||
        !cons->craw_hndl) {
        cons->craw_hndl         = NULL;
        cons->active_lpcm_pa    = 0U;
        cons->active_lpcm_bytes = 0U;
        /* Signal LIRO producer to halt CamAif & release DMM ring if SD card is full/missing/locked! */
        V310_STORE_REL(&ctrl->io_error_count,  V310_LOAD_ACQ(&ctrl->io_error_count) + 1U);
        V310_STORE_REL(&ctrl->consumer_ack_st, (uint32_t)A7R3_REC_ERROR);
        v310_post_stop_unless_standby(ctrl);
        return A7R3_ERR_IO_OPEN;
    }

    v310_fill_craw_hdr(&cons->hdr_page, preset, fbytes, &cons->cam_meta, want_wav, 0U, 0U, 0U);
    if (cons->fsys.fsys_write(cons->craw_hndl, &cons->hdr_page, A7R3_CRAW_HEADER_BYTES) !=
        (int32_t)A7R3_CRAW_HEADER_BYTES) {
        (void)cons->fsys.fsys_close(cons->craw_hndl);
        cons->craw_hndl         = NULL;
        cons->active_lpcm_pa    = 0U;
        cons->active_lpcm_bytes = 0U;
        V310_STORE_REL(&ctrl->io_error_count,  V310_LOAD_ACQ(&ctrl->io_error_count) + 1U);
        V310_STORE_REL(&ctrl->consumer_ack_st, (uint32_t)A7R3_REC_ERROR);
        v310_post_stop_unless_standby(ctrl);
        return A7R3_ERR_IO_WRITE;
    }

    if (want_wav) {
        if (cons->fsys.fsys_open(cons->wav_path, &cons->wav_hndl, A7R3_FSYS_OPEN_MODE_CREATE_RW) != 0 ||
            !cons->wav_hndl) {
            (void)cons->fsys.fsys_close(cons->craw_hndl);
            cons->craw_hndl         = NULL;
            cons->wav_hndl          = NULL;
            cons->active_lpcm_pa    = 0U;
            cons->active_lpcm_bytes = 0U;
            V310_STORE_REL(&ctrl->io_error_count,  V310_LOAD_ACQ(&ctrl->io_error_count) + 1U);
            V310_STORE_REL(&ctrl->consumer_ack_st, (uint32_t)A7R3_REC_ERROR);
            v310_post_stop_unless_standby(ctrl);
            return A7R3_ERR_IO_OPEN;
        }
        A7R3WavHeader44 wh;
        v310_fill_wav_hdr44(&wh, 0U);
        if (cons->fsys.fsys_write(cons->wav_hndl, &wh, sizeof(wh)) != (int32_t)sizeof(wh)) {
            (void)cons->fsys.fsys_close(cons->wav_hndl);
            (void)cons->fsys.fsys_close(cons->craw_hndl);
            cons->wav_hndl          = NULL;
            cons->craw_hndl         = NULL;
            cons->active_lpcm_pa    = 0U;
            cons->active_lpcm_bytes = 0U;
            V310_STORE_REL(&ctrl->io_error_count,  V310_LOAD_ACQ(&ctrl->io_error_count) + 1U);
            V310_STORE_REL(&ctrl->consumer_ack_st, (uint32_t)A7R3_REC_ERROR);
            v310_post_stop_unless_standby(ctrl);
            return A7R3_ERR_IO_WRITE;
        }
        /* Lock `.WAV` start to exact Frame-0 `lpcm_start_off` captured by `LIRO` at `CamAif::Start`
         * so exFAT `Fsys_Open` latency (5-15 ms) NEVER drops initial Frame-0 audio samples! */
        uint32_t raw_start = V310_LOAD_ACQ(&ctrl->lpcm_start_off);
        uint32_t raw_off   = ((raw_start & 1U) != 0U)
                                 ? (raw_start & ~(A7R3_AUDIO_BLOCK_ALIGN - 1U))
                                 : V310_LOAD_ACQ(&ctrl->lpcm_write_off);
        uint32_t init_wp   = 0U;
        (void)v310_udivmod32(raw_off, lpcm_bytes, &init_wp);
        V310_STORE_REL(&ctrl->lpcm_read_off, init_wp & ~(A7R3_AUDIO_BLOCK_ALIGN - 1U));
    }

    /* Flush headers & free ALL resident `16 KiB` PrFILE2 data cache pages (`pf2_sync(drv, 1)`)
     * BEFORE the first synthetic direct-IO token (`0x00000001`) enters `Fsys_Write`! */
    v310_consumer_drop_prfile_cache(cons);

    /* Reset ONLY Consumer Cache Line 1 (+0x40..+0x7F)!
     * Clear ONLY `CMD_START_REC` so any `CMD_STOP_REC`, `CMD_DISARM`, or power-switch
     * `CMD_STANDBY_INACT` arriving during slow exFAT `Fsys_Open` is NEVER lost! */
    if (V310_LOAD_ACQ(&ctrl->host_cmd) == (uint32_t)A7R3_CMD_START_REC &&
        V310_LOAD_ACQ(&ctrl->state) == (uint32_t)A7R3_REC_RUNNING) {
        V310_STORE_REL(&ctrl->host_cmd, (uint32_t)A7R3_CMD_NONE);
    }
    V310_STORE_REL(&ctrl->read_seq,         0U);
    V310_STORE_REL(&ctrl->written_frames,   0U);
    V310_STORE_REL(&ctrl->dropped_frames,   0U);
    V310_STORE_REL(&ctrl->wav_data_bytes,   0U);
    V310_STORE_REL(&ctrl->auto_stopped_max, 0U);
    V310_STORE_REL(&ctrl->clip_index,       next_clip);
    V310_STORE_REL(&ctrl->consumer_ack_st,  (uint32_t)A7R3_REC_RUNNING);
    return A7R3_OK;
}

A7R3Status a7r3_linux_consumer_step(A7R3LinuxConsumer *cons, uint32_t *out_flushed) {
    if (out_flushed) {
        *out_flushed = 0U;
    }
    if (!cons || !cons->shared_ctrl || !cons->craw_hndl) {
        return A7R3_ERR_INVALID_ARG;
    }
    A7R3CrawRingCtrl *ctrl = cons->shared_ctrl;
    const uint32_t ring_n    = V310_LOAD_ACQ(&ctrl->ring_frames);
    const uint32_t ring_mask = ring_n - 1U;
    const uint32_t fbytes    = V310_LOAD_ACQ(&ctrl->frame_bytes);
    const uint32_t ring_pa   = V310_LOAD_ACQ(&ctrl->ring_phys_base);
    const uint32_t batch_n   = A7R3_CRAW_BATCH_FRAMES;
    const A7R3CrawPresetDesc *preset =
        a7r3_craw_get_preset((A7R3CrawPresetId)V310_LOAD_ACQ(&ctrl->preset_id));
    if (!preset || ring_pa == 0U || ring_n < A7R3_CRAW_RING_FRAMES_MIN ||
        ring_n > A7R3_CRAW_RING_FRAMES_MAX || (ring_n & ring_mask) != 0U ||
        fbytes == 0U || fbytes > 0x01000000UL ||
        (fbytes & (A7R3_PAGE_ALIGN_BYTES - 1U)) != 0U ||
        ring_pa > (0xFFFFFFFFUL - (ring_n * fbytes))) {
        return A7R3_ERR_BAD_STATE;
    }
    uint32_t slot_off    = 0U;
    uint32_t disk_fbytes = fbytes;
    a7r3_calc_preset_sg_crop(preset, fbytes, &slot_off, &disk_fbytes, NULL, NULL);
    const uint32_t max_f = V310_LOAD_ACQ(&ctrl->safe_max_frames);

    uint32_t w = V310_LOAD_ACQ(&ctrl->write_seq);
    uint32_t r = V310_LOAD_ACQ(&ctrl->read_seq);
    uint32_t flushed = 0U;

    if ((w - r) > ring_n) {
        uint32_t excess  = (w - r) - (ring_n - batch_n);
        uint32_t skipped = ((excess >> 3U) + (((excess & 7U) != 0U) ? 1U : 0U)) << 3U;
        r += skipped;
        V310_STORE_REL(&ctrl->read_seq, r);
        V310_STORE_REL(&ctrl->dropped_frames, V310_LOAD_ACQ(&ctrl->dropped_frames) + skipped);
    }

    while ((w - r) >= batch_n) {
        uint32_t cur_wf = V310_LOAD_ACQ(&ctrl->written_frames);
        uint32_t chunk_n = batch_n;

        if (max_f > 0U && (cons->seg_written_frames + chunk_n) > max_f) {
            if (!cons->enable_spanning ||
                (cons->seg_index + 1U) >= A7R3_MAX_SPANNED_SEGMENTS ||
                !v310_has_sd_free_reserve(cons)) {
                (void)v310_consumer_drain_lpcm(cons);
                V310_STORE_REL(&ctrl->auto_stopped_max, 1U);
                v310_post_stop_unless_standby(ctrl);
                if (out_flushed) *out_flushed = flushed;
                return A7R3_ERR_CLIP_LIMIT;
            }
            /* Seamless `.CRW -> .C01..C99` rollover: fill active segment to exact `max_f` first! */
            if (cons->seg_written_frames < max_f) {
                chunk_n = max_f - cons->seg_written_frames;
            } else {
                A7R3Status rrc = v310_consumer_rollover_segment(cons, preset, fbytes);
                if (rrc != A7R3_OK) {
                    V310_STORE_REL(&ctrl->io_error_count, V310_LOAD_ACQ(&ctrl->io_error_count) + 1U);
                    v310_post_stop_unless_standby(ctrl);
                    v310_consumer_patch_and_close_files(cons);
                    V310_STORE_REL(&ctrl->consumer_ack_st, (uint32_t)A7R3_REC_ERROR);
                    return rrc;
                }
                continue;
            }
        }

        uint32_t exp_bytes = chunk_n * disk_fbytes;
        if (v310_write_slots_adma2_sg(&cons->fsys, cons->craw_hndl,
                                      ring_pa, ring_mask, fbytes,
                                      slot_off, disk_fbytes, r, chunk_n) != (int32_t)exp_bytes) {
            /* Mid-clip SD fault salvage: patch recorded frame count & close cleanly! */
            V310_STORE_REL(&ctrl->io_error_count, V310_LOAD_ACQ(&ctrl->io_error_count) + 1U);
            v310_post_stop_unless_standby(ctrl);
            v310_consumer_patch_and_close_files(cons);
            V310_STORE_REL(&ctrl->consumer_ack_st, (uint32_t)A7R3_REC_ERROR);
            return A7R3_ERR_IO_WRITE;
        }

        r += chunk_n;
        flushed += chunk_n;
        cons->seg_written_frames += chunk_n;
        V310_STORE_REL(&ctrl->read_seq, r);
        V310_STORE_REL(&ctrl->written_frames, cur_wf + chunk_n);

        w = V310_LOAD_ACQ(&ctrl->write_seq);
        if ((w - r) > ring_n) {
            break;
        }
    }

    if (v310_consumer_drain_lpcm(cons) != A7R3_OK) {
        V310_STORE_REL(&ctrl->io_error_count, V310_LOAD_ACQ(&ctrl->io_error_count) + 1U);
        v310_post_stop_unless_standby(ctrl);
        v310_consumer_patch_and_close_files(cons);
        V310_STORE_REL(&ctrl->consumer_ack_st, (uint32_t)A7R3_REC_ERROR);
        return A7R3_ERR_IO_WRITE;
    }

    if (out_flushed) {
        *out_flushed = flushed;
    }
    return A7R3_OK;
}

A7R3Status a7r3_linux_consumer_close_clip(A7R3LinuxConsumer *cons) {
    if (!cons || !cons->shared_ctrl || !cons->craw_hndl) {
        return A7R3_ERR_INVALID_ARG;
    }
    A7R3CrawRingCtrl *ctrl = cons->shared_ctrl;
    /* SAFETY GUARD: Require `LIRO` producer to have halted `CamAif` DMA (`state == STOPPING`
     * or `ERROR`) BEFORE tail drain so active 3D DMA can NEVER race with final tail writes! */
    uint32_t prod_st = V310_LOAD_ACQ(&ctrl->state);
    if (prod_st != (uint32_t)A7R3_REC_STOPPING && prod_st != (uint32_t)A7R3_REC_ERROR) {
        return A7R3_ERR_BAD_STATE;
    }
    A7R3Status step_rc = a7r3_linux_consumer_step(cons, NULL);
    if (step_rc == A7R3_ERR_IO_WRITE || step_rc == A7R3_ERR_IO_OPEN) {
        return step_rc;
    }
    if (step_rc != A7R3_OK && step_rc != A7R3_ERR_CLIP_LIMIT) {
        v310_consumer_patch_and_close_files(cons);
        V310_STORE_REL(&ctrl->consumer_ack_st, (uint32_t)A7R3_REC_ERROR);
        return step_rc;
    }

    /* Drain remaining tail frames in strict chronological order after LIRO halted CamAif DMA */
    const uint32_t ring_n    = V310_LOAD_ACQ(&ctrl->ring_frames);
    const uint32_t ring_mask = ring_n - 1U;
    const uint32_t fbytes    = V310_LOAD_ACQ(&ctrl->frame_bytes);
    const uint32_t ring_pa   = V310_LOAD_ACQ(&ctrl->ring_phys_base);
    const uint32_t max_f     = V310_LOAD_ACQ(&ctrl->safe_max_frames);
    uint32_t w   = V310_LOAD_ACQ(&ctrl->write_seq);
    uint32_t r   = V310_LOAD_ACQ(&ctrl->read_seq);
    uint32_t rem = w - r;
    if (rem > ring_n) {
        uint32_t drop = rem - ring_n;
        r += drop;
        V310_STORE_REL(&ctrl->read_seq, r);
        V310_STORE_REL(&ctrl->dropped_frames, V310_LOAD_ACQ(&ctrl->dropped_frames) + drop);
        rem = ring_n;
    }
    const A7R3CrawPresetDesc *preset =
        a7r3_craw_get_preset((A7R3CrawPresetId)V310_LOAD_ACQ(&ctrl->preset_id));
    uint32_t slot_off    = 0U;
    uint32_t disk_fbytes = fbytes;
    a7r3_calc_preset_sg_crop(preset, fbytes, &slot_off, &disk_fbytes, NULL, NULL);

    uint32_t wf = V310_LOAD_ACQ(&ctrl->written_frames);
    if (max_f > 0U && (cons->seg_written_frames + rem) > max_f && !cons->enable_spanning) {
        rem = (max_f > cons->seg_written_frames) ? (max_f - cons->seg_written_frames) : 0U;
        V310_STORE_REL(&ctrl->auto_stopped_max, 1U);
    }

    bool tail_io_err = false;
    while (rem > 0U && ring_pa != 0U) {
        uint32_t chunk_n = (rem > A7R3_MCMN_MAX_DIRECT_AREAS) ? A7R3_MCMN_MAX_DIRECT_AREAS : rem;
        if (max_f > 0U && cons->enable_spanning && (cons->seg_written_frames + chunk_n) > max_f) {
            if (cons->seg_written_frames < max_f) {
                chunk_n = max_f - cons->seg_written_frames;
            } else if ((cons->seg_index + 1U) >= A7R3_MAX_SPANNED_SEGMENTS ||
                       !v310_has_sd_free_reserve(cons)) {
                V310_STORE_REL(&ctrl->auto_stopped_max, 1U);
                break;
            } else if (v310_consumer_rollover_segment(cons, preset, fbytes) == A7R3_OK) {
                continue;
            } else {
                tail_io_err = true;
                break;
            }
        }
        uint32_t exp_bytes = chunk_n * disk_fbytes;
        if (v310_write_slots_adma2_sg(&cons->fsys, cons->craw_hndl,
                                      ring_pa, ring_mask, fbytes,
                                      slot_off, disk_fbytes, r, chunk_n) != (int32_t)exp_bytes) {
            tail_io_err = true;
            break;
        }
        r   += chunk_n;
        wf  += chunk_n;
        rem -= chunk_n;
        cons->seg_written_frames += chunk_n;
        V310_STORE_REL(&ctrl->written_frames, wf);
        V310_STORE_REL(&ctrl->read_seq, r);
    }

    if (v310_consumer_drain_lpcm(cons) != A7R3_OK) {
        tail_io_err = true;
    }
    v310_consumer_patch_and_close_files(cons);
    if (V310_LOAD_ACQ(&ctrl->host_cmd) == (uint32_t)A7R3_CMD_STOP_REC) {
        V310_STORE_REL(&ctrl->host_cmd, (uint32_t)A7R3_CMD_NONE);
    }
    if (tail_io_err) {
        V310_STORE_REL(&ctrl->io_error_count, V310_LOAD_ACQ(&ctrl->io_error_count) + 1U);
        V310_STORE_REL(&ctrl->consumer_ack_st, (uint32_t)A7R3_REC_ERROR);
        return A7R3_ERR_IO_WRITE;
    }
    V310_STORE_REL(&ctrl->consumer_ack_st, (uint32_t)A7R3_REC_ARMED);
    return A7R3_OK;
}

void a7r3_linux_consumer_abort_salvage(A7R3LinuxConsumer *cons) {
    if (!cons) {
        return;
    }
    v310_consumer_patch_and_close_files(cons);
    if (cons->shared_ctrl) {
        V310_STORE_REL(&cons->shared_ctrl->consumer_ack_st, (uint32_t)A7R3_REC_ARMED);
    }
}

/* ============================================================================
 * 4. Unified `A7R3PlatformOps` Callbacks (Strict Upper-Bound Checked)
 * ============================================================================ */

static int r3v310_file_open_write(void *ctx, const char *path) {
    A7R3R3V310TargetCtx *tc = (A7R3R3V310TargetCtx *)ctx;
    if (!tc || !tc->fsys.fsys_open || !path) {
        return -1;
    }
    int slot = -1;
    for (uint32_t i = 0U; i < A7R3_MAX_FSYS_HANDLES; ++i) {
        if (tc->open_handles[i] == NULL) {
            slot = (int)i;
            break;
        }
    }
    if (slot < 0) {
        return -1;
    }

    void *hndl = NULL;
    if (tc->fsys.fsys_open(path, &hndl, A7R3_FSYS_OPEN_MODE_CREATE_RW) != 0 || hndl == NULL) {
        return -1;
    }
    tc->open_handles[slot] = hndl;
    return slot;
}

static int32_t r3v310_file_write_direct(void *ctx, int fd,
                                        const void *buf_4k_aligned, uint32_t bytes) {
    A7R3R3V310TargetCtx *tc = (A7R3R3V310TargetCtx *)ctx;
    if (!tc || fd < 0 || (uint32_t)fd >= A7R3_MAX_FSYS_HANDLES ||
        !tc->open_handles[fd] || !tc->fsys.fsys_write ||
        !buf_4k_aligned || bytes == 0U) {
        return -1;
    }
    if ((((uintptr_t)buf_4k_aligned) & (A7R3_PAGE_ALIGN_BYTES - 1U)) != 0U ||
        (bytes & (A7R3_PAGE_ALIGN_BYTES - 1U)) != 0U) {
        return -1;
    }

    void *hndl = tc->open_handles[fd];

    /* Strict lower AND upper bounds check `[active_ring_va .. active_ring_va + active_ring_bytes]`!
     * Ensures `hdr_page` (outside the DMM ring) NEVER triggers wild physical ADMA2 calculation! */
    if (tc->active_ring_va != NULL && tc->active_ring_bytes > 0U &&
        (uintptr_t)buf_4k_aligned >= (uintptr_t)tc->active_ring_va) {
        uintptr_t delta = (uintptr_t)buf_4k_aligned - (uintptr_t)tc->active_ring_va;
        if (delta < (uintptr_t)tc->active_ring_bytes &&
            (uintptr_t)bytes <= ((uintptr_t)tc->active_ring_bytes - delta)) {
            return v310_write_phys_adma2(&tc->fsys, hndl,
                                         tc->active_ring_pa + (uint32_t)delta, bytes);
        }
    }

    return tc->fsys.fsys_write(hndl, buf_4k_aligned, bytes);
}

static int32_t r3v310_file_write_stream(void *ctx, int fd, const void *buf, uint32_t bytes) {
    A7R3R3V310TargetCtx *tc = (A7R3R3V310TargetCtx *)ctx;
    if (!tc || fd < 0 || (uint32_t)fd >= A7R3_MAX_FSYS_HANDLES ||
        !tc->open_handles[fd] || !tc->fsys.fsys_write || !buf || bytes == 0U) {
        return -1;
    }
    return tc->fsys.fsys_write(tc->open_handles[fd], buf, bytes);
}

static int32_t r3v310_file_pwrite_header(void *ctx, int fd, uint32_t offset,
                                         const void *buf, uint32_t bytes) {
    A7R3R3V310TargetCtx *tc = (A7R3R3V310TargetCtx *)ctx;
    if (!tc || fd < 0 || (uint32_t)fd >= A7R3_MAX_FSYS_HANDLES ||
        !tc->open_handles[fd] || !tc->fsys.fsys_seek || !tc->fsys.fsys_write ||
        !buf || bytes == 0U) {
        return -1;
    }
    void *hndl = tc->open_handles[fd];
    _Alignas(8) int64_t new_pos = 0;
    if (tc->fsys.fsys_seek(hndl, (int64_t)offset, 0, &new_pos) != 0) {
        return -1;
    }
    int32_t nw = tc->fsys.fsys_write(hndl, buf, bytes);
    if (tc->fsys.fsys_flush) {
        (void)tc->fsys.fsys_flush(hndl);
    }
    return nw;
}

static void r3v310_file_close(void *ctx, int fd) {
    A7R3R3V310TargetCtx *tc = (A7R3R3V310TargetCtx *)ctx;
    if (!tc || fd < 0 || (uint32_t)fd >= A7R3_MAX_FSYS_HANDLES || !tc->open_handles[fd]) {
        return;
    }
    void *hndl = tc->open_handles[fd];
    if (tc->fsys.fsys_flush) {
        (void)tc->fsys.fsys_flush(hndl);
    }
    if (tc->fsys.fsys_close) {
        (void)tc->fsys.fsys_close(hndl);
    }
    tc->open_handles[fd] = NULL;
}

static void r3v310_fill_platform_ops(A7R3PlatformOps *out_ops, A7R3R3V310TargetCtx *target_ctx) {
    v310_memzero(out_ops, sizeof(*out_ops));
    out_ops->user_ctx           = target_ctx;
    out_ops->alloc_ring_uc      = r3v310_alloc_ring_uc;
    out_ops->free_ring_uc       = r3v310_free_ring_uc;
    out_ops->mmio_write32       = r3v310_mmio_noop;
    out_ops->camaif_setup_ring  = r3v310_camaif_setup_ring;
    out_ops->camaif_enable_irq  = r3v310_camaif_enable_irq;
    out_ops->camaif_start       = r3v310_camaif_start;
    out_ops->camaif_stop        = r3v310_camaif_stop;
    out_ops->camaif_mask_irq    = r3v310_camaif_mask_irq;
    out_ops->file_open_write    = r3v310_file_open_write;
    out_ops->file_write_direct  = r3v310_file_write_direct;
    out_ops->file_write_stream  = r3v310_file_write_stream;
    out_ops->file_pwrite_header = r3v310_file_pwrite_header;
    out_ops->file_close         = r3v310_file_close;
}

A7R3Status a7r3_r3v310_bind_platform(A7R3PlatformOps *out_ops,
                                     A7R3R3V310TargetCtx *target_ctx,
                                     void *camaif_port5_this,
                                     const A7R3InfraFsysSymtab *fsys_syms) {
    if (!out_ops || !target_ctx) {
        return A7R3_ERR_INVALID_ARG;
    }
    v310_memzero(target_ctx, sizeof(*target_ctx));
    target_ctx->camaif_port5_this = camaif_port5_this;
    if (fsys_syms) {
        target_ctx->fsys = *fsys_syms;
    }
    r3v310_fill_platform_ops(out_ops, target_ctx);
    return A7R3_OK;
}

A7R3Status a7r3_r3v310_cave_boot_init(void *camaif_port5_this,
                                      const A7R3InfraFsysSymtab *fsys_syms) {
    /* CRITICAL: NEVER swallow `A7R3_ERR_FW_MISMATCH` / `A7R3_ERR_INVALID_ARG`, and NEVER
     * zero `g_a7r3_cave_ctx` after `a7r3_liro_producer_init` resolved `0x641FDC3C`! */
    A7R3Status st = a7r3_liro_producer_init(&g_a7r3_cave_ctx, camaif_port5_this);
    if (st != A7R3_OK) {
        return st;
    }
    if (fsys_syms) {
        g_a7r3_cave_ctx.fsys = *fsys_syms;
    }
    A7R3PlatformOps ops;
    r3v310_fill_platform_ops(&ops, &g_a7r3_cave_ctx);
    return a7r3_craw_recorder_init(&g_a7r3_cave_recorder, &ops, A7R3_FSYS_SLOT1_MOUNT);
}

A7R3Status a7r3_r3v310_cave_boot_and_hook_default(void) {
    if (g_a7r3_hooked_slot_ptr != NULL) {
        return A7R3_OK;
    }
    /* Pass `NULL` so `a7r3_liro_producer_init` resolves `*(0x6472E928) -> 0x641FDC3C` on ARM
     * and runs the read-only `ILCE-7RM3 v3.10` preflight fuse BEFORE hooking `0x6467B0D8`! */
    A7R3Status st = a7r3_r3v310_cave_boot_init(NULL, NULL);
    if (st != A7R3_OK) {
        return st;
    }
    return a7r3_liro_install_default_v310_tick_slot();
}
