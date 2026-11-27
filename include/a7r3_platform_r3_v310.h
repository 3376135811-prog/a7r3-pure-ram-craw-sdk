/*
 * a7r3_platform_r3_v310.h — Instruction-Verified ILCE-7RM3 v3.10 Split-OS & HAL Layer
 *
 * Bridges the freestanding recorder protocol to the real heterogeneous CXD90045 ("Astra")
 * dual-execution-domain architecture of Sony α7R III Firmware v3.10:
 *
 *   1. Producer Domain (`LIRO` RTOS Kernel / `av-cam.bin`, VMA `0x647EC000`):
 *      - Non-blocking (`TMO_POL = 0`) `DmmAlloc(0x02B4)` (`0x63D260C9`) & `DmmFree(blk_handle, 0)` (`0x63D2601B`)
 *      - `CamRdc0::Setup` (`0x6379B5E5`), 10-arg `BuildTransferRingWindow` (`0x63CD042B`),
 *        `AifSubDma::SetWindow` (`0x63CCF3AD`), `CamAif::Start` (`0x63CD0371`),
 *        `CamAif::StopRequestAndMaskIrq` (`0x63CD031F`), `CamAif::Stop` (`0x63CD02AF`)
 *      - `DFE_INT 0x0F` (`0xFC0A0000`..`0xFC0A0024`) ISR & L1+PL310 L2 (`cache_flush_range` @ `0x635E4945`)
 *
 *   2. Consumer Domain (`Linux im.elf` Userland Thread):
 *      - Dynamic `dlsym` resolution of `/lib/libInfraFsys.so` & `/lib/libInfraMediaCommon.so`
 *      - Zero-copy physical `ADMA2` streaming directly from `ctrl->ring_phys_base` via
 *        `mcmn_buf_SetDirectFileArea(bytes, 4096, &area, 1, &direct_va, &direct_len)` ->
 *        `Fsys_Write` -> `mcmn_buf_ClearDirectFileArea` (zero `mmap` of 249 MiB ring needed!)
 *
 * License: MIT License (100% Clean-Room)
 */

#ifndef A7R3_PLATFORM_R3_V310_H
#define A7R3_PLATFORM_R3_V310_H

#include <stdbool.h>
#include <stdint.h>
#include "a7r3_craw_recorder.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 1. Instruction-Verified ARMv7 Thumb-2 AAPCS Function Pointer Typedefs
 * ============================================================================ */

/* LIRO DmmAlloc (0x63D260C9), DmmFree (0x63D2601B), L1+PL310 Cache & Address Translation
 * (Verified @ 0x76001A, 0x7600C8, 0x31CEFA..0x31CF06, and `/kmod/liro.ko` .init.data + 0x24): */
typedef int32_t  (*a7r3_liro_dmm_alloc_fn)(uint32_t pool_id, uint32_t size,
                                           uint32_t mode, int32_t timeout,
                                           A7R3LiroDmmBlock *out_blk);
typedef int32_t  (*a7r3_liro_dmm_free_fn)(uint32_t blk_handle, uint32_t mode_zero);
typedef void     (*a7r3_liro_cache_op_fn)(uint32_t phys_addr, uint32_t byte_size);
typedef void    *(*a7r3_liro_phys_to_virt_fn)(uint32_t phys_addr);
typedef uint32_t (*a7r3_liro_virt_to_phys_fn)(const void *virt_addr);
typedef void     (*a7r3_dfecore_irq_ctl_fn)(uint32_t dfe_irq_id);

/* Verified CamRdc0::Setup (0x6379B5E5 @ 0x1D55E4) */
typedef void     (*a7r3_camrdc_setup_fn)(void *camrdc_this,
                                         const A7R3CamRdcSetupParam *cfg);

/* Verified 10-argument `BuildTransferRingWindow` (0x63CD042B @ 0x70A42A):
 *   r0 = camaif_this (overwritten internally with out_win)
 *   r1 = ring_pa, r2 = stride_bytes, r3 = x_off_bytes,
 *   [sp+0x00] = line_bytes, [sp+0x04] = height_lines, [sp+0x08] = v_step_minus1 (0),
 *   [sp+0x0C] = out_win (40B output pointer!), [sp+0x10] = ring_frames, [sp+0x14] = y_off_lines */
typedef int32_t  (*a7r3_build_transfer_ring_fn)(void *camaif_this,
                                                uint32_t ring_pa,
                                                uint32_t stride_bytes,
                                                uint32_t x_off_bytes,
                                                uint32_t line_bytes,
                                                uint32_t height_lines,
                                                uint32_t v_step_minus1,
                                                A7R3AifRingWindow *out_win,
                                                uint32_t ring_frames,
                                                uint32_t y_off_lines);

/* Verified AifSubDma::GetCurAddr (0x63CCF4AB @ 0x7094AA), SetWindow (0x63CCF3AD), SetTrig & SetThresh */
typedef uint32_t (*a7r3_aif_subdma_get_cur_fn)(void *subdma_this);
typedef uint32_t (*a7r3_aif_subdma_get_cur_pa_fn)(void *mmio_base, uint32_t ch_idx);
typedef void     (*a7r3_aif_subdma_set_window_fn)(void *subdma_this,
                                                  const A7R3AifRingWindow *win);
typedef void     (*a7r3_aif_subdma_set_trig_fn)(void *subdma_this,
                                                uint32_t mode_a,
                                                uint32_t mode_b);
typedef void     (*a7r3_aif_subdma_set_thresh_fn)(void *subdma_this,
                                                  uint32_t thresh_a,
                                                  uint32_t thresh_b);

/* Verified DFECore::CamAif vtable methods (0x63CD0371 Start, 0x63CD031F StopTrig, 0x63CD02AF Stop) */
typedef void     (*a7r3_camaif_method_void_fn)(void *camaif_this);
typedef const uint16_t *(*a7r3_camaif_lookup_desc_fn)(void *camaif_this, const void *mode_row);

/* Verified WriteLpcm0 (`0x63606289(1) -> 0x641A3514`, `0x63C01B0B`) & optional host overrides */
typedef void    *(*a7r3_lpcm_get_mgr_fn)(uint32_t lpcm_ch_id);
typedef int32_t  (*a7r3_lpcm_query_status_fn)(void *lpcm_mgr, void *out_info104);
typedef bool     (*a7r3_query_sensor_geom_fn)(uint16_t *out_sensor_w, uint16_t *out_sensor_h);
typedef bool     (*a7r3_query_lpcm_ring_fn)(uint32_t *out_ring_pa,
                                            uint32_t *out_ring_bytes,
                                            uint32_t *out_wp_off);

/* Verified `/lib/libInfraFsys.so` & `/lib/libInfraMediaCommon.so` dynamic symbols:
 *   CRITICAL: Disassembly @ `0xA0E8` (`libInfraMediaCommon.so`) & `0x1CD4A` (`libInfraFsys.so`)
 *   proves `r0 = total_bytes`, `r1 = align_bytes (4096)`, `r2 = area_list`, `r3 = area_count (1)`! */
typedef int32_t  (*a7r3_fsys_open_fn)(const char *path, void **out_hndl, uint32_t mode);
typedef int32_t  (*a7r3_fsys_write_fn)(void *hndl, const void *buf, uint32_t bytes);
typedef int32_t  (*a7r3_fsys_seek_fn)(void *hndl, int64_t offset,
                                      int32_t whence, int64_t *out_new_pos);
typedef int32_t  (*a7r3_fsys_flush_fn)(void *hndl);
typedef int32_t  (*a7r3_fsys_close_fn)(void *hndl);
/* Instruction-verified @ `libObj.so 0x1581B8` & `0x158764`:
 *   - `Fsys_GetDriveLetter(dev_path)` returns ASCII `'A'..'Z'` (`0x41..0x5A`) for mounted `/dev/mmc*`!
 *   - `Fsys_GetFreeSpace(drive_letter, out_info40)` returns `0` when `'A'..'Z'` is mounted & ready! */
typedef int32_t  (*a7r3_fsys_get_drive_letter_fn)(const char *dev_path);
typedef int32_t  (*a7r3_fsys_get_free_space_fn)(int32_t drive_letter, void *out_info40);
/* Verified `libInfraFsys.so @ 0x2D38C` (`pf2_sync -> PFVOL_sync @ 0x4DB0C`):
 *   `pf2_sync(drv_char, 1)` flushes dirty FAT/data caches and calls `PFCACHE_FreeAllCaches(vol)`
 *   (`0x4DF8A -> 0x4E0A8`), guaranteeing zero resident `16 KiB` PrFILE2 data cache pages overlap
 *   subsequent `ADMA2` direct-token (`0x00000001`) writes in `PFCACHE_WriteDataNumSectorAndFreeIfNeeded`!
 *   Caller MUST restrict `drv_char` to `'A'..'F'` (`PFVOL_GetVolumeFromDrvChar @ 0x4C07C: cmp r0, #5`). */
typedef int32_t  (*a7r3_pf2_sync_fn)(int32_t drv_char, int32_t free_caches);
typedef int32_t  (*a7r3_mcmn_set_direct_area_fn)(uint32_t total_bytes,
                                                 uint32_t align_bytes,
                                                 const A7R3FsysDirectArea *area_list,
                                                 uint32_t area_count,
                                                 void **out_direct_buf,
                                                 uint32_t *out_direct_len);
typedef void     (*a7r3_mcmn_clear_direct_area_fn)(void *direct_buf);

/* Symbol table populated once in `im.elf` via `dlsym(RTLD_DEFAULT, ...)` */
typedef struct A7R3InfraFsysSymtab {
    a7r3_fsys_open_fn              fsys_open;
    a7r3_fsys_write_fn             fsys_write;
    a7r3_fsys_seek_fn              fsys_seek;
    a7r3_fsys_flush_fn             fsys_flush;
    a7r3_fsys_close_fn             fsys_close;
    a7r3_mcmn_set_direct_area_fn   set_direct_area;
    a7r3_mcmn_clear_direct_area_fn clear_direct_area;
    /* Optional dynamic PrFILE2 drive discovery & cache-drop (`NULL`-safe for host tests) */
    a7r3_fsys_get_drive_letter_fn  get_drive_letter;
    a7r3_fsys_get_free_space_fn    get_free_space;
    a7r3_pf2_sync_fn               pf2_sync;
} A7R3InfraFsysSymtab;

/* Optional `LIRO` kernel symbol override table (NULL on real ARMv7 hardware -> uses verified
 * `0x63xxxxxx` firmware VMAs; populated in Host HIL / TSan tests to execute the full producer!) */
typedef struct A7R3LiroKernelSymtab {
    a7r3_liro_dmm_alloc_fn          dmm_alloc;
    a7r3_liro_dmm_free_fn           dmm_free;
    a7r3_liro_phys_to_virt_fn       phys_to_noncache;
    a7r3_liro_phys_to_virt_fn       phys_to_va;
    a7r3_liro_phys_to_virt_fn       phys_to_cache;
    a7r3_camrdc_setup_fn            camrdc_setup;
    a7r3_build_transfer_ring_fn     build_transfer_ring;
    a7r3_aif_subdma_set_window_fn   subdma_set_window;
    a7r3_aif_subdma_set_trig_fn     subdma_set_trig;
    a7r3_aif_subdma_set_thresh_fn   subdma_set_thresh;
    a7r3_aif_subdma_get_cur_fn      subdma_get_cur;
    a7r3_camaif_method_void_fn      camaif_start;
    a7r3_camaif_method_void_fn      camaif_stop_trig;
    a7r3_camaif_method_void_fn      camaif_stop;
    a7r3_dfecore_irq_ctl_fn         trig_irq_en;
    a7r3_dfecore_irq_ctl_fn         trig_irq_mask;
    /* Optional live `DFECore` sensor geometry & `WriteLpcm0` hooks (`NULL`-safe) */
    a7r3_query_sensor_geom_fn       query_sensor_geom;
    a7r3_query_lpcm_ring_fn         query_lpcm_ring;
} A7R3LiroKernelSymtab;

/* Host 64-bit layout helper for simulating `DFECore::CamAif` + `AifSubDma` without 4B pointer overlap */
typedef struct A7R3HostSimSubDma {
    void *const *mmio_holder;
    uint8_t      ch_idx;
} A7R3HostSimSubDma;

typedef struct A7R3HostSimCamAif {
    uint32_t           vptr;
    uint8_t            port_id;
    uint8_t            started_flag;
    A7R3HostSimSubDma *sub_dma;
    void              *cam_rdc0;
} A7R3HostSimCamAif;

#define A7R3_MAX_FSYS_HANDLES 4U

typedef struct A7R3R3V310TargetCtx {
    /* Live runtime object pointer for `DFECore::CamAif` Port 5 (`0x641FDC3C` via GOT `0x6472E928`) */
    void                 *camaif_port5_this;

    /* Optional LIRO kernel dispatch table (`has_custom_liro_syms == false` -> hardware VMAs) */
    A7R3LiroKernelSymtab  liro_syms;
    bool                  has_custom_liro_syms;

    /* Active DMM block metadata (8B aligned for ARMv7 LDM/STM/STRD; `dmm_allocated` handles `blk_handle == 0`) */
    _Alignas(8) A7R3LiroDmmBlock active_dmm_blk;
    bool                  dmm_allocated;
    uint16_t              active_pool_id;
    uint32_t              active_ring_pa;
    uint8_t              *active_ring_va;
    uint32_t              active_ring_bytes;
    uint32_t              active_raw_bytes;
    uint32_t              last_hw_slot;
    uint32_t              stop_settled_cur_pa;
    bool                  dma_quarantined;
    bool                  start_cmd_latched;

    /* Scratch buffer for `QueryLpcmStatus` (`0x63C01B0B`, 104B) so ARMv7 kernel stack stays <96B! */
    _Alignas(8) uint8_t   lpcm_status_scratch[112];

    /* Bound `libInfraFsys.so` dispatch table & open file handle slots */
    A7R3InfraFsysSymtab   fsys;
    void                 *open_handles[A7R3_MAX_FSYS_HANDLES];
} A7R3R3V310TargetCtx;

/* ============================================================================
 * 2. Deterministic 64-Byte Cave Header (`PA 0x047EC000` / `VMA 0x647EC000`)
 *    Followed at +0x40 (`PA 0x047EC040`) by 128-Byte `g_a7r3_shared_ring_ctrl`!
 * ============================================================================ */

#define A7R3_CAVE_HEADER_MAGIC 0x32444F4D33523741ULL /* "A7R3MOD2" little-endian */

typedef struct A7R3CaveResidentHeader {
    uint64_t magic;              /* +0x00: "A7R3MOD2" */
    uint32_t abi_version;        /* +0x08: 2 (Cache-line isolated Split-OS ABI) */
    uint32_t cave_vma_base;      /* +0x0C: 0x647EC000 */
    uint32_t ring_ctrl_pa;       /* +0x10: 0x047EC040 */
    uint32_t ring_ctrl_vma;      /* +0x14: 0x647EC040 */
    uint32_t isr_irq0f_vma;      /* +0x18: Thumb VMA of a7r3_r3v310_dfe_irq0f_isr */
    uint32_t tick_entry_vma;     /* +0x1C: Thumb VMA of a7r3_r3v310_cave_periodic_tick */
    uint32_t hook_wrapper_vma;   /* +0x20: Thumb VMA of a7r3_r3v310_hooked_slot_passthrough */
    uint32_t boot_default_vma;   /* +0x24: Thumb VMA of a7r3_r3v310_cave_boot_and_hook_default */
    uint32_t default_slot_vma;   /* +0x28: 0x6467B0D8 (ProcMsgSendYcPin::Execute writable slot) */
    uint32_t default_orig_vma;   /* +0x2C: 0x63BFE933 (Expected stock v3.10 target pointer) */
    uint32_t reserved_pad[4];    /* +0x30..+0x3F: Exact 64-byte L1/L2 cache line */
} A7R3CaveResidentHeader;

#if defined(__STDC_VERSION__) && (__STDC_VERSION__ >= 201112L)
_Static_assert(sizeof(A7R3CaveResidentHeader) == 64,
               "A7R3CaveResidentHeader must be 64 bytes so RingCtrl lands at +0x40");
_Static_assert((offsetof(A7R3R3V310TargetCtx, active_dmm_blk) % 8U) == 0U,
               "active_dmm_blk must be 8-byte aligned for ARMv7 kernel DmmAlloc STM/STRD!");
#endif

extern const A7R3CaveResidentHeader g_a7r3_cave_header;
extern A7R3CrawRingCtrl             g_a7r3_shared_ring_ctrl;

/* ============================================================================
 * 3. Split-OS Safe Entry Points (LIRO Producer vs Linux `im.elf` Consumer)
 * ============================================================================ */

/* --- Domain A: `LIRO` Kernel Producer (`av-cam.bin`, VMA `0x647EC000`) --- */

/* Pure read-only fingerprint validator (rejects `ILCE-7RM3A v4.00` or non-`v3.10` firmware
 * BEFORE any register or memory write can execute!) */
A7R3Status a7r3_check_v310_preflight_words(uint32_t camaif_vptr,
                                           uint8_t camaif_port_id,
                                           const void *sub_dma_ptr,
                                           const uint32_t vtbl_words[5],
                                           const uint16_t port5_desc_words[5]);

/* Pure lock-free ring frame-completion calculator from `AifSubDma` live `CurAddr` PA */
uint32_t a7r3_calc_hw_ring_delta(uint32_t cur_pa,
                                 uint32_t ring_pa,
                                 uint32_t slot_bytes,
                                 uint32_t raw_bytes,
                                 uint32_t ring_frames,
                                 uint32_t *inout_last_slot);

/* Adapts `requested` preset to live `DFECore` Port 5 sensor geometry (`2656x1542`, `2656x1022`,
 * or `4032x2277`) so `CamRdc0` + `AifSubDma` NEVER overflow or underflow VSYNC slots!
 * Returns `(A7R3CrawPresetId)A7R3_PRESET_COUNT` if `(live_sw, live_sh)` is unsupported. */
A7R3CrawPresetId a7r3_adapt_preset_to_sensor_geom(A7R3CrawPresetId requested,
                                                  uint16_t live_sw,
                                                  uint16_t live_sh);

/* Validates that `vma` is aligned to `align_bytes` and `[vma .. vma + min_bytes)` lies strictly
 * inside `av-cam.bin`'s mapped image (`[0x635C6000 .. 0x647EB100)`), preventing Kernel Data Aborts
 * when inspecting live `DFECore` / `Port 5` descriptor pointers! */
bool a7r3_is_valid_avcam_vma(uint32_t vma, uint32_t min_bytes, uint32_t align_bytes);

/* Normalizes `WriteLpcm0` (`0x641A3514` / `0x63C060AC`) ring base & write pointer:
 * Preserves DDR0 (`0x00100000..0x3FFFFFFF`) and DDR1 (`0x80000000..0x8FFFFFFF`) physical addresses
 * directly without passing DDR1 PAs (`>= 0x80000000`) into `arch_va_to_phys`! */
bool a7r3_normalize_lpcm_ring_addr(uint32_t base_val,
                                   uint32_t raw_ring_bytes,
                                   uint32_t wp_raw,
                                   a7r3_liro_virt_to_phys_fn opt_va_to_pa,
                                   uint32_t *out_ring_pa,
                                   uint32_t *out_ring_bytes,
                                   uint32_t *out_wp_off);

A7R3Status a7r3_liro_producer_init(A7R3R3V310TargetCtx *liro_ctx, void *camaif_port5_this);

/* Optional: bind custom `LIRO` kernel callbacks for Host HIL / TSan verification */
A7R3Status a7r3_liro_producer_bind_symtab(A7R3R3V310TargetCtx *liro_ctx,
                                          const A7R3LiroKernelSymtab *syms);

/* Non-blocking (`TMO_POL=0`) DMM allocation (with 64->32->16 step-down) + CamRdc0/CamAif start */
A7R3Status a7r3_liro_producer_start(A7R3R3V310TargetCtx *liro_ctx,
                                    A7R3CrawRingCtrl *ctrl,
                                    A7R3CrawPresetId preset_id,
                                    uint32_t preferred_ring_frames);

/* IRQ-free hardware `AifSubDma::GetCurAddr` (`0x63CCF4AB`) poller: updates `ctrl->write_seq`
 * with ZERO CPU IRQ vector patching and ZERO spinlock contention! */
uint32_t a7r3_liro_producer_sync_dma(A7R3R3V310TargetCtx *liro_ctx, A7R3CrawRingCtrl *ctrl);

/* Stops CamAif/CamRdc cleanly, snapshots final `CurAddr` frame count, and sets STOPPING */
void a7r3_liro_producer_stop_dma(A7R3R3V310TargetCtx *liro_ctx, A7R3CrawRingCtrl *ctrl);

/* Releases Dmm `:uc` pool ONLY if DMA settled & consumer idle; otherwise enters QUARANTINED! */
void a7r3_liro_producer_release_ring(A7R3R3V310TargetCtx *liro_ctx, A7R3CrawRingCtrl *ctrl);

/* Handles physical power-switch suspend (`INACT`): halts DMA & clears stale pre-WBI DMM state */
void a7r3_liro_producer_on_standby_inact(A7R3R3V310TargetCtx *liro_ctx, A7R3CrawRingCtrl *ctrl);

/* Single-call O(1) cooperative state-machine tick for zero-`.text` GOT/vtable hooking in `LIRO` */
void a7r3_liro_producer_tick(A7R3R3V310TargetCtx *liro_ctx, A7R3CrawRingCtrl *ctrl);
void a7r3_r3v310_cave_periodic_tick(void);

/* Reversible zero-`.text` writable `.got` / `vtable` slot chain helper:
 * Atomically redirects `*writable_fn_slot` through `a7r3_r3v310_hooked_slot_passthrough`,
 * which runs one `tick` and transparently forwards `(r0..r3)` + stack args to original fn!
 * `a7r3_liro_install_verified_tick_slot` also enforces `*writable_fn_slot == expected_orig_fn`
 * BEFORE writing a single byte, preventing any mis-hook on non-`v3.10` firmware! */
typedef uintptr_t (*a7r3_generic_4arg_fn)(uintptr_t a0, uintptr_t a1, uintptr_t a2, uintptr_t a3);
uintptr_t  a7r3_r3v310_hooked_slot_passthrough(uintptr_t a0, uintptr_t a1,
                                               uintptr_t a2, uintptr_t a3);
A7R3Status a7r3_liro_install_verified_tick_slot(volatile uintptr_t *writable_fn_slot,
                                                uintptr_t expected_orig_fn);
A7R3Status a7r3_liro_install_tick_slot(volatile uintptr_t *writable_fn_slot);
A7R3Status a7r3_liro_install_default_v310_tick_slot(void);
A7R3Status a7r3_liro_uninstall_tick_slot(void);
A7R3Status a7r3_r3v310_cave_boot_and_hook_default(void);

/* Stage 2 Bring-Up Self-Test (`docs/09` Section 4):
 * Non-blocking (`TMO_POL=0`) `DmmConfig` `:uc` pool alloc + immediate `DmmFree` (`0x63D2601B`)
 * loopback without touching `CamAif` or `CamRdc0` hardware DMA! */
typedef struct A7R3Stage2DmmReport {
    uint16_t winning_pool_id;
    uint16_t blk_handle;
    uint32_t phys_addr;
    uint32_t allocated_bytes;
    uint32_t requested_bytes;
} A7R3Stage2DmmReport;

A7R3Status a7r3_liro_stage2_dmm_loopback(A7R3R3V310TargetCtx *liro_ctx,
                                         uint32_t test_frames_26k,
                                         A7R3Stage2DmmReport *out_report);

/* Invalidates L1 + PL310 L2 on Consumer Cache Line 1 (+0x40..+0x7F) and reads `host_cmd` / `consumer_ack_st` */
A7R3HostCmd  a7r3_liro_producer_poll_cmd(A7R3CrawRingCtrl *ctrl);
A7R3RecState a7r3_liro_producer_poll_consumer_ack(A7R3CrawRingCtrl *ctrl);
bool         a7r3_liro_producer_is_consumer_busy(A7R3CrawRingCtrl *ctrl);

/* Hardware ISR entry point for Port 5 `DFE_INT 0x0F` (clears 0xFC0A0018 & bumps write_seq) */
void a7r3_r3v310_dfe_irq0f_isr(void);

/* Computes zero-copy scatter-gather `ADMA2` vertical crop parameters for a hardware VSYNC slot.
 * On `4032x2277` 4K slots (`9,183,232 B`), trims unused top/bottom sensor lines at a 64-line
 * (`4096B` page-aligned, even `RGGB`!) offset so `3.7K Scope` writes `6,193,152 B/f` (`148.5 MB/s`,
 * `-32.6%`) and `3.2K 16:9` writes `7,225,344 B/f` (`173.2 MB/s`, `-21.3%`) with ZERO CPU copy! */
void a7r3_calc_preset_sg_crop(const A7R3CrawPresetDesc *preset,
                              uint32_t hw_slot_bytes,
                              uint32_t *out_slot_off_bytes,
                              uint32_t *out_disk_frame_bytes,
                              uint16_t *out_hdr_raw_lines,
                              uint16_t *out_hdr_crop_y);

/* --- Domain B: `Linux im.elf` Userland Consumer (`libInfraFsys.so` ADMA2 Writer) --- */
typedef struct A7R3LinuxConsumer {
    A7R3CrawRingCtrl   *shared_ctrl;      /* Mapped pointer to PA 0x047EC040 */
    A7R3InfraFsysSymtab fsys;             /* Resolved via dlsym(RTLD_DEFAULT, ...) */
    A7R3ClipCameraMeta  cam_meta;         /* Clip ISO/WB/7010 metadata */
    const uint8_t      *lpcm_user_va;     /* Optional userland VA of ProISP LPCM ring */
    void               *craw_hndl;        /* Active Fsys_Open handle for .CRW/.Cxx (8.3) */
    void               *wav_hndl;         /* Active Fsys_Open handle for .WAV (8.3) */
    bool                enable_spanning;  /* True => roll `.CRW -> .C01..C99` at `safe_max_frames` */
    uint32_t            seg_index;        /* Current segment index (`0` = `.CRW`, `1..99` = `.Cxx`) */
    uint32_t            seg_first_frame;  /* Global clip frame index at start of active segment */
    uint32_t            seg_written_frames;/* Frames written into active `.CRW/.Cxx` segment */
    uint32_t            sd_cluster_bytes; /* Cached SD cluster size from `Fsys_GetFreeSpace` (0 if unknown) */
    uint32_t            active_lpcm_pa;   /* Snapshot of `lpcm_phys_base` at `open_clip` */
    uint32_t            active_lpcm_bytes;/* Snapshot of `lpcm_ring_bytes` at `open_clip` */
    char                media_dir[224];   /* Dynamic PrFILE2 drive ("A:".."Z:") or host dir */
    char                craw_path[256];
    char                wav_path[256];
    _Alignas(8) uint8_t lpcm_stage_buf[4096]; /* Normal RAM staging buffer for O_SYNC /dev/mem audio */
    _Alignas(4096) A7R3CrawHeaderV1 hdr_page;
} A7R3LinuxConsumer;

/* Returns true if `path` targets camera NAND flash (`/dev/nflash*`, `/usr`, `/etc`, `/system`,
 * `/setting`, or `/tmp` (`nflasha2`) — while explicitly allowing `/tmp_bt` `tmpfs` RAM!) */
bool a7r3_is_forbidden_camera_flash_path(const char *path);

A7R3Status a7r3_linux_consumer_init(A7R3LinuxConsumer *cons,
                                    A7R3CrawRingCtrl *mapped_ctrl,
                                    const A7R3InfraFsysSymtab *fsys_syms,
                                    const char *media_dir);

/* Dynamically resolves removable SD card drive (`"A:"`..`"Z:"`) via `Fsys_GetDriveLetter`
 * (`libObj.so @ 0x1581B8`) with `'A'..'Z'` `Fsys_GetFreeSpace` fallback! */
A7R3Status a7r3_linux_consumer_resolve_sd_drive(A7R3LinuxConsumer *cons,
                                                char out_drive_root[8]);

/* Computes exact 64-bit free & total bytes from `Fsys_GetFreeSpace` (`FSYS_FREE_SPACE` 40B struct
 * verified @ `libInfraFsys.so 0x28ACC` & `0x1499C`: `(bytes_per_sector * sectors_per_cluster) * free_clusters`)
 * using pure 32x32->64 `umull` math (zero `__aeabi_uidiv` / `__aeabi_lmul` on ARMv7!).
 * Returns false if geometry fields are zero/unpopulated or overflow `uint32_t` cluster size. */
bool a7r3_calc_fsys_space_bytes(const A7R3FsysFreeSpace *fs,
                                uint64_t *out_free_bytes,
                                uint64_t *out_total_bytes);

/* Optional: attach userland-mapped CODEC A 48kHz stereo circular LPCM buffer for `.WAV` sync */
A7R3Status a7r3_linux_consumer_attach_lpcm(A7R3LinuxConsumer *cons,
                                           const void *lpcm_user_va);

/* Enable/disable gapless multi-segment `.CRW -> .C01..C99` spanning past 3.75 GiB */
void a7r3_linux_consumer_set_spanning(A7R3LinuxConsumer *cons, bool enable);

A7R3Status a7r3_linux_consumer_open_clip(A7R3LinuxConsumer *cons,
                                         const A7R3ClipCameraMeta *meta);

/* Streams ready 8-frame batches directly from `ctrl->ring_phys_base` via ADMA2! */
A7R3Status a7r3_linux_consumer_step(A7R3LinuxConsumer *cons, uint32_t *out_flushed);

/* Drains remaining 1..7 tail frames, patches headers, and flushes/closes SD files */
A7R3Status a7r3_linux_consumer_close_clip(A7R3LinuxConsumer *cons);

/* Emergency non-DMA file salvage: patches already-written frame/WAV counts and closes SD files
 * safely when `LIRO` entered `QUARANTINED` or became unresponsive during shutdown! */
void a7r3_linux_consumer_abort_salvage(A7R3LinuxConsumer *cons);

/* Unified HAL binder (retained for single-address-space test harnesses) */
A7R3Status a7r3_r3v310_bind_platform(A7R3PlatformOps *out_ops,
                                     A7R3R3V310TargetCtx *target_ctx,
                                     void *camaif_port5_this,
                                     const A7R3InfraFsysSymtab *fsys_syms);

A7R3Status a7r3_r3v310_cave_boot_init(void *camaif_port5_this,
                                      const A7R3InfraFsysSymtab *fsys_syms);

#ifdef __cplusplus
}
#endif

#endif /* A7R3_PLATFORM_R3_V310_H */
