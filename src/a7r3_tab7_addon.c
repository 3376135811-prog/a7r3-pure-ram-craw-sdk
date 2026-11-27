/*
 * a7r3_tab7_addon.c — Clean-Room Linux `im.elf` Consumer Worker & Tab 7 Page 2 Router
 *
 * Compiles cleanly both as:
 *   1. Host POSIX C11 library (macOS / Linux ASan, UBSan, and multi-threaded TSan tests)
 *   2. Freestanding ARMv7 PIC shared-library object (`-mcpu=cortex-a9 -mthumb -fPIC
 *      -mfloat-abi=soft -mfpu=none -mno-unaligned-access -Wl,-z,nocombreloc`) for
 *      Sony ILCE-7RM3 Firmware v3.10 (`glibc 2.11.2`, zero NEON, `<256B` stack frames).
 *
 * License: MIT License (100% Clean-Room)
 */

#if !defined(__arm__) || !defined(A7R3_FREESTANDING_BUILD)
#if defined(__APPLE__)
#define _DARWIN_C_SOURCE 1
#else
#define _GNU_SOURCE 1
#endif
#define _POSIX_C_SOURCE 200809L
#include <dlfcn.h>
#include <fcntl.h>
#include <pthread.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>
#endif

#include "../include/a7r3_tab7_addon.h"

#if defined(__GNUC__) || defined(__clang__)
#define TAB7_LOAD_ACQ(ptr)       __atomic_load_n((ptr), __ATOMIC_ACQUIRE)
#define TAB7_STORE_REL(ptr, val) __atomic_store_n((ptr), (val), __ATOMIC_RELEASE)
#else
#define TAB7_LOAD_ACQ(ptr)       (*(ptr))
#define TAB7_STORE_REL(ptr, val) (*(ptr) = (val))
#endif

/* Minimal freestanding helpers (zero libc string/math dependencies, zero NEON) */
static void tab7_memzero(void *dst, size_t n) {
    uint8_t *p = (uint8_t *)dst;
    for (size_t i = 0U; i < n; ++i) {
        p[i] = 0U;
    }
}

static uint32_t tab7_idx_to_ring_frames(uint32_t idx) {
    if (idx == 0U) return 64U;
    if (idx == 1U) return 32U;
    return 16U;
}

static uint32_t tab7_ring_frames_to_idx(uint32_t rf) {
    if (rf >= 64U) return 0U;
    if (rf >= 32U) return 1U;
    return 2U;
}

static void *tab7_mmap_phys(int fd, uint32_t page_aligned_pa, uint32_t len, int prot);
#if defined(__arm__) && defined(A7R3_FREESTANDING_BUILD)
extern int munmap(void *addr, size_t length);
#define A7R3_PROT_READ_EARLY    0x1
#define A7R3_MAP_FAILED_EARLY   ((void *)(intptr_t)(-1))
#else
#define A7R3_PROT_READ_EARLY    PROT_READ
#define A7R3_MAP_FAILED_EARLY   MAP_FAILED
#endif

/* ============================================================================
 * 1. Core Initialization & Single-Step Consumer State Machine
 * ============================================================================ */

A7R3Status a7r3_tab7_addon_init(A7R3Tab7Addon *addon,
                                A7R3CrawRingCtrl *mapped_ctrl,
                                const A7R3InfraFsysSymtab *fsys_syms,
                                const void *lpcm_user_va,
                                const char *media_dir) {
    if (!addon || !mapped_ctrl || !fsys_syms) {
        return A7R3_ERR_INVALID_ARG;
    }
    const char *target_dir = (media_dir && media_dir[0] != '\0')
                                 ? media_dir
                                 : A7R3_FSYS_SLOT1_MOUNT;
    /* Reject camera NAND flash paths (`/tmp` = `nflasha2`, `/usr`, `/etc`, `/dev/nflash*`)
     * on real ARM hardware while allowing `/tmp_bt` (`tmpfs` RAM) and SD drives! */
#if defined(__arm__)
    if (a7r3_is_forbidden_camera_flash_path(target_dir)) {
        return A7R3_ERR_INVALID_ARG;
    }
#endif

    tab7_memzero(addon, sizeof(*addon));
    addon->devmem_fd = -1;

    A7R3Status st = a7r3_linux_consumer_init(&addon->consumer, mapped_ctrl, fsys_syms, target_dir);
    if (st != A7R3_OK) {
        return st;
    }
    /* Enable seamless `.CRW -> .C01..C99` multi-segment spanning for unlimited-duration takes! */
    a7r3_linux_consumer_set_spanning(&addon->consumer, true);
    if (lpcm_user_va != NULL) {
        (void)a7r3_linux_consumer_attach_lpcm(&addon->consumer, lpcm_user_va);
    }

    addon->ctrl = mapped_ctrl;
    a7r3_craw_default_camera_meta(&addon->clip_meta);

    uint32_t cur_st = TAB7_LOAD_ACQ(&mapped_ctrl->state);
    uint32_t cur_p  = TAB7_LOAD_ACQ(&mapped_ctrl->preset_id);
    uint32_t cur_rf = TAB7_LOAD_ACQ(&mapped_ctrl->ring_frames);

    addon->enabled_ui       = (cur_st != (uint32_t)A7R3_REC_IDLE &&
                               cur_st != (uint32_t)A7R3_REC_QUARANTINED) ? 1U : 0U;
    addon->preset_idx       = (cur_p < (uint32_t)A7R3_PRESET_COUNT) ? cur_p : 0U;
    addon->ring_choice_idx  = tab7_ring_frames_to_idx(cur_rf ? cur_rf : 32U);
    addon->wav_sync_enabled = 1U;

    TAB7_STORE_REL(&mapped_ctrl->req_preset_id,   addon->preset_idx);
    TAB7_STORE_REL(&mapped_ctrl->req_ring_frames, tab7_idx_to_ring_frames(addon->ring_choice_idx));
    return A7R3_OK;
}

A7R3Status a7r3_tab7_addon_worker_step(A7R3Tab7Addon *addon, uint32_t *out_flushed_frames) {
    if (out_flushed_frames) {
        *out_flushed_frames = 0U;
    }
    if (!addon || !addon->ctrl) {
        return A7R3_ERR_INVALID_ARG;
    }

    A7R3CrawRingCtrl *ctrl = addon->ctrl;
    uint32_t prod_st       = TAB7_LOAD_ACQ(&ctrl->state);

    /* Fail-Closed Quarantine: salvage & close any open SD clip immediately so `pthread_join`
     * NEVER deadlocks on `addon->clip_open`, then refuse further SD or ring operations! */
    if (prod_st == (uint32_t)A7R3_REC_QUARANTINED) {
        if (TAB7_LOAD_ACQ(&addon->clip_open) != 0U) {
            a7r3_linux_consumer_abort_salvage(&addon->consumer);
            TAB7_STORE_REL(&addon->clip_open, 0U);
        }
        TAB7_STORE_REL(&addon->rec_requested, 0U);
        TAB7_STORE_REL(&addon->enabled_ui,    0U);
        return A7R3_ERR_BAD_STATE;
    }

    if (prod_st == (uint32_t)A7R3_REC_RUNNING) {
        if (TAB7_LOAD_ACQ(&addon->clip_open) == 0U && TAB7_LOAD_ACQ(&addon->rec_requested) != 0U) {
            /* Dynamically `mmap2` physical `WriteLpcm0` ring (`ctrl->lpcm_phys_base`) via `/dev/mem`
             * on real camera hardware (and re-map cleanly if `WriteLpcm0` moved between clips!). */
            if (addon->devmem_fd_valid != 0U && addon->devmem_fd >= 0) {
                uint32_t l_pa = TAB7_LOAD_ACQ(&ctrl->lpcm_phys_base);
                uint32_t l_sz = TAB7_LOAD_ACQ(&ctrl->lpcm_ring_bytes);
                if (l_pa != 0U && (l_pa & (A7R3_AUDIO_BLOCK_ALIGN - 1U)) == 0U &&
                    l_sz >= A7R3_AUDIO_BLOCK_ALIGN && l_sz <= (16U * 1024U * 1024U) &&
                    l_pa <= (0xFFFFFFFFUL - l_sz)) {
                    uint32_t page_pa  = l_pa & ~(A7R3_PAGE_ALIGN_BYTES - 1U);
                    uint32_t page_off = l_pa - page_pa;
                    uint32_t map_len  = (page_off + l_sz + (A7R3_PAGE_ALIGN_BYTES - 1U)) &
                                        ~(A7R3_PAGE_ALIGN_BYTES - 1U);
                    if (page_pa <= (0xFFFFFFFFUL - map_len) &&
                        (addon->mapped_lpcm_base == NULL ||
                         addon->mapped_lpcm_pa != l_pa ||
                         addon->mapped_lpcm_bytes != map_len)) {
                        if (addon->mapped_lpcm_base != NULL && addon->mapped_lpcm_bytes > 0U) {
                            (void)munmap(addon->mapped_lpcm_base, (size_t)addon->mapped_lpcm_bytes);
                            addon->mapped_lpcm_base  = NULL;
                            addon->mapped_lpcm_bytes = 0U;
                            addon->mapped_lpcm_pa    = 0U;
                            (void)a7r3_linux_consumer_attach_lpcm(&addon->consumer, NULL);
                        }
                        void *l_map = tab7_mmap_phys(addon->devmem_fd, page_pa,
                                                     map_len, A7R3_PROT_READ_EARLY);
                        if (l_map != A7R3_MAP_FAILED_EARLY && l_map != NULL) {
                            addon->mapped_lpcm_base  = l_map;
                            addon->mapped_lpcm_bytes = map_len;
                            addon->mapped_lpcm_pa    = l_pa;
                            (void)a7r3_linux_consumer_attach_lpcm(&addon->consumer,
                                                                  (const uint8_t *)l_map + page_off);
                        }
                    }
                } else if (addon->mapped_lpcm_base != NULL && addon->mapped_lpcm_bytes > 0U) {
                    /* `WriteLpcm0` disabled (e.g. S&Q mode) or unaligned: unmap stale Clip-1 audio! */
                    (void)munmap(addon->mapped_lpcm_base, (size_t)addon->mapped_lpcm_bytes);
                    addon->mapped_lpcm_base  = NULL;
                    addon->mapped_lpcm_bytes = 0U;
                    addon->mapped_lpcm_pa    = 0U;
                    (void)a7r3_linux_consumer_attach_lpcm(&addon->consumer, NULL);
                }
            }
            const bool wav_en = (TAB7_LOAD_ACQ(&addon->wav_sync_enabled) != 0U);
            A7R3Status oc;
            if (TAB7_LOAD_ACQ(&addon->has_custom_meta) != 0U) {
                A7R3ClipCameraMeta meta_snap = addon->clip_meta;
                meta_snap.record_wav_sync    = meta_snap.record_wav_sync && wav_en;
                oc = a7r3_linux_consumer_open_clip(&addon->consumer, &meta_snap);
            } else {
                /* Pass `NULL` so `open_clip` applies live `ctrl->live_iso` / `live_shutter_den` / `live_wb`! */
                a7r3_craw_default_camera_meta(&addon->consumer.cam_meta);
                addon->consumer.cam_meta.record_wav_sync = wav_en;
                oc = a7r3_linux_consumer_open_clip(&addon->consumer, NULL);
            }
            if (oc == A7R3_OK) {
                TAB7_STORE_REL(&addon->clip_open, 1U);
            } else {
                /* Ensure `LIRO` never remains stuck in `RUNNING` holding DMM if `open_clip`
                 * rejected early (e.g., `A7R3_ERR_BAD_STATE`) before posting `CMD_STOP_REC`! */
                if (TAB7_LOAD_ACQ(&ctrl->state) == (uint32_t)A7R3_REC_RUNNING &&
                    TAB7_LOAD_ACQ(&ctrl->host_cmd) != (uint32_t)A7R3_CMD_STANDBY_INACT) {
                    TAB7_STORE_REL(&ctrl->consumer_ack_st, (uint32_t)A7R3_REC_ERROR);
                    TAB7_STORE_REL(&ctrl->host_cmd,        (uint32_t)A7R3_CMD_STOP_REC);
                }
                TAB7_STORE_REL(&addon->rec_requested, 0U);
                return oc;
            }
        }
        if (TAB7_LOAD_ACQ(&addon->clip_open) != 0U) {
            A7R3Status sc = a7r3_linux_consumer_step(&addon->consumer, out_flushed_frames);
            if (sc == A7R3_ERR_IO_WRITE || sc == A7R3_ERR_IO_OPEN) {
                /* Mid-clip SD fault or `.C01` rollover open fault already salvaged & closed files */
                TAB7_STORE_REL(&addon->clip_open,     0U);
                TAB7_STORE_REL(&addon->rec_requested, 0U);
                return sc;
            }
            if (sc == A7R3_ERR_CLIP_LIMIT) {
                /* Hit 3.75 GiB safe ceiling; `step` posted `CMD_STOP_REC` -> wait for `STOPPING` */
                return A7R3_OK;
            }
            return sc;
        }
        return A7R3_OK;
    }

    if (prod_st == (uint32_t)A7R3_REC_STOPPING || prod_st == (uint32_t)A7R3_REC_ERROR) {
        if (TAB7_LOAD_ACQ(&addon->clip_open) != 0U) {
            A7R3Status cc = a7r3_linux_consumer_close_clip(&addon->consumer);
            TAB7_STORE_REL(&addon->clip_open,     0U);
            TAB7_STORE_REL(&addon->rec_requested, 0U);
            return cc;
        }
        if (prod_st == (uint32_t)A7R3_REC_STOPPING) {
            if (TAB7_LOAD_ACQ(&addon->rec_requested) != 0U) {
                TAB7_STORE_REL(&addon->rec_requested, 0U);
            }
            if (TAB7_LOAD_ACQ(&ctrl->host_cmd) == (uint32_t)A7R3_CMD_STOP_REC) {
                TAB7_STORE_REL(&ctrl->host_cmd, (uint32_t)A7R3_CMD_NONE);
            }
        }
        if (prod_st == (uint32_t)A7R3_REC_ERROR &&
            (TAB7_LOAD_ACQ(&addon->rec_requested) != 0U ||
             TAB7_LOAD_ACQ(&ctrl->host_cmd) == (uint32_t)A7R3_CMD_START_REC)) {
            /* `LIRO` rejected `CMD_START_REC` (`NO_MEM` / `HW_START` / `FW_MISMATCH`) before
             * `open_clip` ran: clear `CMD_START_REC` & `rec_requested` so UI unlocks cleanly! */
            if (TAB7_LOAD_ACQ(&ctrl->host_cmd) == (uint32_t)A7R3_CMD_START_REC) {
                TAB7_STORE_REL(&ctrl->host_cmd, (uint32_t)A7R3_CMD_NONE);
            }
            TAB7_STORE_REL(&addon->rec_requested, 0U);
            return A7R3_ERR_HW_START;
        }
    } else if (prod_st == (uint32_t)A7R3_REC_IDLE || prod_st == (uint32_t)A7R3_REC_ARMED) {
        if (TAB7_LOAD_ACQ(&addon->clip_open) != 0U) {
            /* Defensive salvage if `LIRO` unexpectedly reset to `IDLE`/`ARMED` while clip open */
            a7r3_linux_consumer_abort_salvage(&addon->consumer);
            TAB7_STORE_REL(&addon->clip_open,     0U);
            TAB7_STORE_REL(&addon->rec_requested, 0U);
        } else if (TAB7_LOAD_ACQ(&addon->rec_requested) != 0U &&
                   TAB7_LOAD_ACQ(&ctrl->host_cmd) != (uint32_t)A7R3_CMD_START_REC) {
            TAB7_STORE_REL(&addon->rec_requested, 0U);
        }
    }

    return A7R3_OK;
}

/* ============================================================================
 * 2. Native Tab 7 Page 2 (`proc_id 0x7F07..0x7F0A`) & Movie Button Router
 * ============================================================================ */

bool a7r3_tab7_owns_proc_id(uint32_t proc_id) {
    return (proc_id >= A7R3_TAB7_PROC_ENABLE && proc_id <= A7R3_TAB7_PROC_WAV_SYNC);
}

static bool tab7_is_busy_recording(const A7R3Tab7Addon *addon) {
    if (!addon || !addon->ctrl) return true;
    uint32_t st = TAB7_LOAD_ACQ(&addon->ctrl->state);
    return (st == (uint32_t)A7R3_REC_STARTING ||
            st == (uint32_t)A7R3_REC_RUNNING  ||
            st == (uint32_t)A7R3_REC_STOPPING ||
            st == (uint32_t)A7R3_REC_QUARANTINED ||
            TAB7_LOAD_ACQ(&addon->rec_requested) != 0U);
}

int32_t a7r3_tab7_is_grayout(const A7R3Tab7Addon *addon, uint32_t proc_id) {
    if (!addon || !addon->ctrl || !a7r3_tab7_owns_proc_id(proc_id)) {
        return 1;
    }
    if (tab7_is_busy_recording(addon)) {
        return 1; /* Lock all 4 Tab 7 items during active clip or Fail-Closed quarantine */
    }
    if (proc_id != A7R3_TAB7_PROC_ENABLE && TAB7_LOAD_ACQ(&addon->enabled_ui) == 0U) {
        return 1; /* Gray out Preset / Ring / WAV when master cRAW switch is OFF */
    }
    return 0;
}

int32_t a7r3_tab7_get_value(const A7R3Tab7Addon *addon, uint32_t proc_id) {
    if (!addon) return 0;
    switch (proc_id) {
        case A7R3_TAB7_PROC_ENABLE:      return (int32_t)TAB7_LOAD_ACQ(&addon->enabled_ui);
        case A7R3_TAB7_PROC_PRESET:      return (int32_t)TAB7_LOAD_ACQ(&addon->preset_idx);
        case A7R3_TAB7_PROC_RING_FRAMES: return (int32_t)TAB7_LOAD_ACQ(&addon->ring_choice_idx);
        case A7R3_TAB7_PROC_WAV_SYNC:    return (int32_t)TAB7_LOAD_ACQ(&addon->wav_sync_enabled);
        default:                         return 0;
    }
}

int32_t a7r3_tab7_set_value(A7R3Tab7Addon *addon, uint32_t proc_id, int32_t val) {
    if (!addon || !addon->ctrl || val < 0 || tab7_is_busy_recording(addon)) {
        return -1;
    }
    uint32_t uval = (uint32_t)val;
    switch (proc_id) {
        case A7R3_TAB7_PROC_ENABLE:
            if (uval > 1U) return -1;
            TAB7_STORE_REL(&addon->enabled_ui, uval);
            TAB7_STORE_REL(&addon->ctrl->host_cmd,
                           uval ? (uint32_t)A7R3_CMD_ARM : (uint32_t)A7R3_CMD_DISARM);
            return 0;

        case A7R3_TAB7_PROC_PRESET:
            if (uval >= (uint32_t)A7R3_PRESET_COUNT) return -1;
            TAB7_STORE_REL(&addon->preset_idx, uval);
            TAB7_STORE_REL(&addon->ctrl->req_preset_id, uval);
            return 0;

        case A7R3_TAB7_PROC_RING_FRAMES:
            if (uval > 2U) return -1;
            TAB7_STORE_REL(&addon->ring_choice_idx, uval);
            TAB7_STORE_REL(&addon->ctrl->req_ring_frames, tab7_idx_to_ring_frames(uval));
            return 0;

        case A7R3_TAB7_PROC_WAV_SYNC:
            if (uval > 1U) return -1;
            TAB7_STORE_REL(&addon->wav_sync_enabled, uval);
            return 0;

        default:
            return -1;
    }
}

static const A7R3Tab7ItemSpec k_tab7_page2_specs[A7R3_TAB7_PAGE2_ITEM_COUNT] = {
    {
        A7R3_TAB7_PROC_ENABLE,
        A7R3_TAB7_RES_ITEM_ENABLE,
        A7R3_TAB7_RES_GUIDE_ENABLE,
        2U,
        { A7R3_TAB7_RES_OPT_OFF, A7R3_TAB7_RES_OPT_ON, 0U, 0U, 0U, 0U }
    },
    {
        A7R3_TAB7_PROC_PRESET,
        A7R3_TAB7_RES_ITEM_PRESET,
        A7R3_TAB7_RES_GUIDE_PRESET,
        6U,
        {
            A7R3_TAB7_RES_OPT_26K_24P,
            A7R3_TAB7_RES_OPT_26K_25P,
            A7R3_TAB7_RES_OPT_26K_60P,
            A7R3_TAB7_RES_OPT_37K_24P,
            A7R3_TAB7_RES_OPT_32K_24P,
            A7R3_TAB7_RES_OPT_25K_120P
        }
    },
    {
        A7R3_TAB7_PROC_RING_FRAMES,
        A7R3_TAB7_RES_ITEM_RING,
        A7R3_TAB7_RES_GUIDE_RING,
        3U,
        { A7R3_TAB7_RES_OPT_RING_64, A7R3_TAB7_RES_OPT_RING_32, A7R3_TAB7_RES_OPT_RING_16, 0U, 0U, 0U }
    },
    {
        A7R3_TAB7_PROC_WAV_SYNC,
        A7R3_TAB7_RES_ITEM_WAV,
        A7R3_TAB7_RES_GUIDE_WAV,
        2U,
        { A7R3_TAB7_RES_OPT_OFF, A7R3_TAB7_RES_OPT_ON, 0U, 0U, 0U, 0U }
    }
};

const A7R3Tab7ItemSpec *a7r3_tab7_get_item_spec(uint32_t row_index) {
    if (row_index >= A7R3_TAB7_PAGE2_ITEM_COUNT) {
        return NULL;
    }
    return &k_tab7_page2_specs[row_index];
}

const A7R3Tab7ItemSpec *a7r3_tab7_find_item_spec(uint32_t proc_id) {
    for (uint32_t i = 0U; i < A7R3_TAB7_PAGE2_ITEM_COUNT; ++i) {
        if (k_tab7_page2_specs[i].proc_id == proc_id) {
            return &k_tab7_page2_specs[i];
        }
    }
    return NULL;
}

int32_t a7r3_tab7_cycle_value(A7R3Tab7Addon *addon, uint32_t proc_id, int32_t step_delta) {
    const A7R3Tab7ItemSpec *spec = a7r3_tab7_find_item_spec(proc_id);
    if (!addon || !spec || spec->option_count == 0U || a7r3_tab7_is_grayout(addon, proc_id) != 0) {
        return -1;
    }
    int32_t cur = a7r3_tab7_get_value(addon, proc_id);
    int32_t cnt = (int32_t)spec->option_count;
    int32_t step = (step_delta >= 0) ? 1 : -1;
    int32_t nxt = cur + ((step_delta == 0) ? 0 : step);
    if (nxt < 0) nxt = cnt - 1;
    if (nxt >= cnt) nxt = 0;
    if (a7r3_tab7_set_value(addon, proc_id, nxt) != 0) {
        return -1;
    }
    return nxt;
}

const char *a7r3_tab7_get_current_value_label(const A7R3Tab7Addon *addon, uint32_t proc_id) {
    const A7R3Tab7ItemSpec *spec = a7r3_tab7_find_item_spec(proc_id);
    if (!addon || !spec) {
        return NULL;
    }
    int32_t val = a7r3_tab7_get_value(addon, proc_id);
    if (val < 0 || (uint32_t)val >= spec->option_count) {
        return NULL;
    }
    return a7r3_tab7_get_utf8_label(spec->option_res_ids[(uint32_t)val]);
}

const char *a7r3_tab7_get_utf8_label(uint32_t synth_res_id) {
    switch (synth_res_id) {
        case A7R3_TAB7_RES_PAGE2_TITLE:  return "Pure-RAM RAW 视频扩展";
        case A7R3_TAB7_RES_ITEM_ENABLE:  return "Pure-RAM cRAW 视频录制";
        case A7R3_TAB7_RES_ITEM_PRESET:  return "传感器原生裁切规格";
        case A7R3_TAB7_RES_ITEM_RING:    return "DMM 环形缓冲帧数";
        case A7R3_TAB7_RES_ITEM_WAV:     return "48kHz WAV 同步伴音";
        case A7R3_TAB7_RES_OPT_OFF:      return "关";
        case A7R3_TAB7_RES_OPT_ON:       return "开 (待机)";
        case A7R3_TAB7_RES_OPT_26K_24P:  return "2.6K 16:9 23.98p";
        case A7R3_TAB7_RES_OPT_26K_25P:  return "2.6K 16:9 25.00p";
        case A7R3_TAB7_RES_OPT_26K_60P:  return "2.6K 宽银幕 59.94p";
        case A7R3_TAB7_RES_OPT_37K_24P:  return "3.7K 宽银幕 23.98p";
        case A7R3_TAB7_RES_OPT_32K_24P:  return "3.2K 16:9 23.98p";
        case A7R3_TAB7_RES_OPT_25K_120P: return "2.5K 升格 119.88p";
        case A7R3_TAB7_RES_OPT_RING_64:  return "64 帧 (249 MiB)";
        case A7R3_TAB7_RES_OPT_RING_32:  return "32 帧 (125 MiB)";
        case A7R3_TAB7_RES_OPT_RING_16:  return "16 帧 (62 MiB)";
        case A7R3_TAB7_RES_GUIDE_ENABLE: return "在纯内存中启用 12-bit cRAW 视频采集（抠电池即恢复出厂）。";
        case A7R3_TAB7_RES_GUIDE_PRESET: return "选择 4KB 扇区对齐的传感器无损裁切规格。";
        case A7R3_TAB7_RES_GUIDE_RING:   return "配置物理非缓存 DMM 环形缓冲池深度（空间不足时自动降级）。";
        case A7R3_TAB7_RES_GUIDE_WAV:    return "同步录制 48kHz 16-bit 立体声 MOVxxxxx.WAV 伴音文件。";
        default:                         return NULL;
    }
}

A7R3Status a7r3_tab7_on_movie_rec_button(A7R3Tab7Addon *addon, const A7R3ClipCameraMeta *meta) {
    if (!addon || !addon->ctrl) {
        return A7R3_ERR_INVALID_ARG;
    }
    uint32_t st = TAB7_LOAD_ACQ(&addon->ctrl->state);
    if (st == (uint32_t)A7R3_REC_QUARANTINED) {
        return A7R3_ERR_BAD_STATE;
    }

    /* If currently recording or starting, pressing MOVIE REC stops the clip!
     * Whenever `clip_open == 0` (even if `LIRO` already reached `STARTING`/`RUNNING`), clear
     * `rec_requested = 0` immediately so cancelling before `open_clip` NEVER locks out Tab 7! */
    if (st == (uint32_t)A7R3_REC_RUNNING || st == (uint32_t)A7R3_REC_STARTING ||
        TAB7_LOAD_ACQ(&addon->rec_requested) != 0U) {
        if (TAB7_LOAD_ACQ(&addon->clip_open) == 0U) {
            TAB7_STORE_REL(&addon->rec_requested, 0U);
        }
        TAB7_STORE_REL(&addon->ctrl->host_cmd, (uint32_t)A7R3_CMD_STOP_REC);
        return A7R3_OK;
    }

    if (TAB7_LOAD_ACQ(&addon->enabled_ui) == 0U || st == (uint32_t)A7R3_REC_STOPPING) {
        return A7R3_ERR_BAD_STATE;
    }

    if (meta) {
        addon->clip_meta = *meta;
        TAB7_STORE_REL(&addon->has_custom_meta, 1U);
    } else {
        a7r3_craw_default_camera_meta(&addon->clip_meta);
        TAB7_STORE_REL(&addon->has_custom_meta, 0U);
    }
    uint32_t p_idx = TAB7_LOAD_ACQ(&addon->preset_idx);
    uint32_t r_idx = TAB7_LOAD_ACQ(&addon->ring_choice_idx);
    TAB7_STORE_REL(&addon->ctrl->req_preset_id,   p_idx);
    TAB7_STORE_REL(&addon->ctrl->req_ring_frames, tab7_idx_to_ring_frames(r_idx));
    TAB7_STORE_REL(&addon->rec_requested,         1U);
    TAB7_STORE_REL(&addon->ctrl->host_cmd,        (uint32_t)A7R3_CMD_START_REC);
    return A7R3_OK;
}

void a7r3_tab7_on_power_inact(A7R3Tab7Addon *addon) {
    if (!addon || !addon->ctrl) {
        return;
    }
    /* Signal `LIRO` to stop DMA & release pre-suspend DMM handles (`dmm.ko` resets on WBI!) */
    TAB7_STORE_REL(&addon->enabled_ui,    0U);
    TAB7_STORE_REL(&addon->rec_requested, 0U);
    TAB7_STORE_REL(&addon->ctrl->host_cmd, (uint32_t)A7R3_CMD_STANDBY_INACT);
}

/* ============================================================================
 * 3. Runtime `pthread` Worker, `dlsym` Resolver & `/dev/mem` (`O_SYNC`) Mapper
 * ============================================================================ */

#if defined(__arm__) && defined(A7R3_FREESTANDING_BUILD)
/* Exact ARMv7 EABI `glibc 2.11.2` / `libdl` / `libpthread` prototypes so macOS/Windows
 * cross-builds need ZERO external ARM Linux header sysroot!
 * CRITICAL: Use `syscall(192, ..., page_pa >> 12)` (`__NR_mmap2`) instead of 32-bit `mmap(..., long)`
 * so physical addresses `>= 0x80000000` (`DDR1`) NEVER sign-extend `off_t` to negative! */
extern void *dlsym(void *handle, const char *symbol);
extern int   open(const char *pathname, int flags, ...);
extern int   read(int fd, void *buf, size_t count);
extern int   close(int fd);
extern long  syscall(long number, ...);
extern int   munmap(void *addr, size_t length);
extern int   usleep(unsigned int usec);
extern int   pthread_create(unsigned long *thread, const void *attr,
                            void *(*start_routine)(void *), void *arg);
extern int   pthread_join(unsigned long thread, void **retval);

#define A7R3_RTLD_DEFAULT       ((void *)0)
#define A7R3_O_RDONLY_SYNC      0x00101000  /* Verified ARM Linux O_RDONLY (0) | O_SYNC (0x101000) */
#define A7R3_O_RDWR_SYNC        0x00101002  /* Verified ARM Linux O_RDWR (2) | O_SYNC (0x101000) */
#define A7R3_PROT_READ          0x1
#define A7R3_PROT_RW            0x3
#define A7R3_MAP_SHARED         0x1
#define A7R3_MAP_FAILED         ((void *)(intptr_t)(-1))
#define A7R3_ARM_NR_MMAP2       192L

static void *tab7_mmap_phys(int fd, uint32_t page_aligned_pa, uint32_t len, int prot) {
    long rv = syscall(A7R3_ARM_NR_MMAP2, (void *)0, (size_t)len, prot,
                      A7R3_MAP_SHARED, fd, (unsigned long)(page_aligned_pa >> 12U));
    return (void *)(intptr_t)rv;
}
#else
#define A7R3_RTLD_DEFAULT       RTLD_DEFAULT
#if defined(O_SYNC)
#define A7R3_O_RDONLY_SYNC      (O_RDONLY | O_SYNC)
#define A7R3_O_RDWR_SYNC        (O_RDWR | O_SYNC)
#else
#define A7R3_O_RDONLY_SYNC      O_RDONLY
#define A7R3_O_RDWR_SYNC        O_RDWR
#endif
#define A7R3_PROT_READ          PROT_READ
#define A7R3_PROT_RW            (PROT_READ | PROT_WRITE)
#define A7R3_MAP_SHARED         MAP_SHARED
#define A7R3_MAP_FAILED         MAP_FAILED

static void *tab7_mmap_phys(int fd, uint32_t page_aligned_pa, uint32_t len, int prot) {
    return mmap(NULL, (size_t)len, prot, A7R3_MAP_SHARED, fd, (off_t)page_aligned_pa);
}
#endif

static void tab7_sleep_1ms(void) {
#if defined(__arm__) && defined(A7R3_FREESTANDING_BUILD)
    (void)usleep(1000U);
#else
    struct timespec ts = { 0, 1000000L };
    (void)nanosleep(&ts, NULL);
#endif
}

static void *tab7_worker_thread_entry(void *arg) {
    A7R3Tab7Addon *addon = (A7R3Tab7Addon *)arg;
    uint32_t stop_drain_ticks = 0U;
    while (TAB7_LOAD_ACQ(&addon->worker_stop_flag) == 0U ||
           TAB7_LOAD_ACQ(&addon->clip_open) != 0U) {
        uint32_t flushed = 0U;
        (void)a7r3_tab7_addon_worker_step(addon, &flushed);
        if (TAB7_LOAD_ACQ(&addon->worker_stop_flag) != 0U &&
            TAB7_LOAD_ACQ(&addon->clip_open) != 0U) {
            if (++stop_drain_ticks >= 500U) {
                /* Bounded 500ms shutdown guard: salvage & close SD handles so `pthread_join`
                 * can NEVER deadlock even if `LIRO` periodic tick was unhooked or halted! */
                a7r3_linux_consumer_abort_salvage(&addon->consumer);
                TAB7_STORE_REL(&addon->clip_open,     0U);
                TAB7_STORE_REL(&addon->rec_requested, 0U);
                break;
            }
        }
        if (flushed == 0U) {
            tab7_sleep_1ms();
        }
    }
    TAB7_STORE_REL(&addon->worker_running, 0U);
    return NULL;
}

A7R3Status a7r3_tab7_addon_start_worker(A7R3Tab7Addon *addon) {
    if (!addon || !addon->ctrl || TAB7_LOAD_ACQ(&addon->worker_running) != 0U ||
        addon->worker_thread_id != 0UL) {
        return A7R3_ERR_BAD_STATE;
    }
    TAB7_STORE_REL(&addon->worker_stop_flag, 0U);
    TAB7_STORE_REL(&addon->worker_running,   1U);

#if defined(__arm__) && defined(A7R3_FREESTANDING_BUILD)
    unsigned long tid = 0UL;
    if (pthread_create(&tid, NULL, tab7_worker_thread_entry, addon) != 0) {
        TAB7_STORE_REL(&addon->worker_running, 0U);
        return A7R3_ERR_HW_START;
    }
    addon->worker_thread_id = tid;
#else
    pthread_t tid;
    if (pthread_create(&tid, NULL, tab7_worker_thread_entry, addon) != 0) {
        TAB7_STORE_REL(&addon->worker_running, 0U);
        return A7R3_ERR_HW_START;
    }
    addon->worker_thread_id = (unsigned long)(uintptr_t)tid;
#endif
    return A7R3_OK;
}

A7R3Status a7r3_tab7_addon_stop_and_join(A7R3Tab7Addon *addon) {
    if (!addon) {
        return A7R3_ERR_INVALID_ARG;
    }
    if (addon->ctrl) {
        uint32_t st = TAB7_LOAD_ACQ(&addon->ctrl->state);
        if ((st == (uint32_t)A7R3_REC_RUNNING || st == (uint32_t)A7R3_REC_STARTING) &&
            TAB7_LOAD_ACQ(&addon->ctrl->host_cmd) != (uint32_t)A7R3_CMD_STANDBY_INACT) {
            TAB7_STORE_REL(&addon->ctrl->host_cmd, (uint32_t)A7R3_CMD_STOP_REC);
        }
    }
    TAB7_STORE_REL(&addon->worker_stop_flag, 1U);

    if (addon->worker_thread_id != 0UL) {
#if defined(__arm__) && defined(A7R3_FREESTANDING_BUILD)
        (void)pthread_join(addon->worker_thread_id, NULL);
#else
        (void)pthread_join((pthread_t)(uintptr_t)addon->worker_thread_id, NULL);
#endif
        addon->worker_thread_id = 0UL;
    }

    if (TAB7_LOAD_ACQ(&addon->clip_open) != 0U) {
        a7r3_linux_consumer_abort_salvage(&addon->consumer);
        TAB7_STORE_REL(&addon->clip_open,     0U);
        TAB7_STORE_REL(&addon->rec_requested, 0U);
    }

    if (addon->mapped_lpcm_base != NULL && addon->mapped_lpcm_bytes > 0U) {
        (void)munmap(addon->mapped_lpcm_base, (size_t)addon->mapped_lpcm_bytes);
        addon->mapped_lpcm_base      = NULL;
        addon->mapped_lpcm_bytes     = 0U;
        addon->mapped_lpcm_pa        = 0U;
        addon->consumer.lpcm_user_va = NULL;
    }
    if (addon->mapped_page_base != NULL && addon->mapped_page_bytes > 0U) {
        (void)munmap(addon->mapped_page_base, (size_t)addon->mapped_page_bytes);
        addon->mapped_page_base     = NULL;
        addon->mapped_page_bytes    = 0U;
        addon->ctrl                 = NULL;
        addon->consumer.shared_ctrl = NULL;
    }
    if (addon->devmem_fd_valid != 0U && addon->devmem_fd >= 0) {
        (void)close(addon->devmem_fd);
    }
    addon->devmem_fd_valid = 0U;
    addon->devmem_fd       = -1;
    return A7R3_OK;
}

static void *tab7_resolve_sym_ptr(const char *sym_name) {
    return dlsym(A7R3_RTLD_DEFAULT, sym_name);
}

#define TAB7_LOAD_FN(dst_fn, fn_type, name_str)                  \
    do {                                                         \
        void *raw_sym = tab7_resolve_sym_ptr(name_str);          \
        dst_fn        = (fn_type)(uintptr_t)raw_sym;             \
    } while (0)

A7R3Status a7r3_tab7_addon_resolve_camera_fsys(A7R3InfraFsysSymtab *out_syms) {
    if (!out_syms) {
        return A7R3_ERR_INVALID_ARG;
    }
    tab7_memzero(out_syms, sizeof(*out_syms));

    TAB7_LOAD_FN(out_syms->fsys_open,         a7r3_fsys_open_fn,             "Fsys_Open");
    TAB7_LOAD_FN(out_syms->fsys_write,        a7r3_fsys_write_fn,            "Fsys_Write");
    TAB7_LOAD_FN(out_syms->fsys_seek,         a7r3_fsys_seek_fn,             "Fsys_Seek");
    TAB7_LOAD_FN(out_syms->fsys_flush,        a7r3_fsys_flush_fn,            "Fsys_Flush");
    TAB7_LOAD_FN(out_syms->fsys_close,        a7r3_fsys_close_fn,            "Fsys_Close");
    TAB7_LOAD_FN(out_syms->set_direct_area,   a7r3_mcmn_set_direct_area_fn,  "mcmn_buf_SetDirectFileArea");
    TAB7_LOAD_FN(out_syms->clear_direct_area, a7r3_mcmn_clear_direct_area_fn,"mcmn_buf_ClearDirectFileArea");
    TAB7_LOAD_FN(out_syms->get_drive_letter,  a7r3_fsys_get_drive_letter_fn, "Fsys_GetDriveLetter");
    TAB7_LOAD_FN(out_syms->get_free_space,    a7r3_fsys_get_free_space_fn,   "Fsys_GetFreeSpace");
    TAB7_LOAD_FN(out_syms->pf2_sync,          a7r3_pf2_sync_fn,              "pf2_sync");

    if (!out_syms->fsys_open || !out_syms->fsys_write || !out_syms->fsys_close ||
        !out_syms->set_direct_area || !out_syms->clear_direct_area) {
        return A7R3_ERR_IO_OPEN;
    }
    return A7R3_OK;
}

/* `O_SYNC` `/dev/mem` Device-memory safe header verifier: reads magic & `ring_ctrl_pa`
 * strictly via aligned 32-bit `volatile uint32_t` loads (guaranteed zero `LDRD` coalescing!). */
static bool tab7_cave_hdr_magic_matches(const void *page) {
    if (!page) return false;
    const volatile uint32_t *w = (const volatile uint32_t *)page;
    uint32_t lo = w[0];
    uint32_t hi = w[1];
    return (lo == (uint32_t)(A7R3_CAVE_HEADER_MAGIC & 0xFFFFFFFFULL) &&
            hi == (uint32_t)(A7R3_CAVE_HEADER_MAGIC >> 32U));
}

A7R3Status a7r3_tab7_addon_init_camera_ram(A7R3Tab7Addon *addon) {
    if (!addon) {
        return A7R3_ERR_INVALID_ARG;
    }
    if (addon->mapped_page_base != NULL || addon->mapped_lpcm_base != NULL ||
        TAB7_LOAD_ACQ(&addon->worker_running) != 0U) {
        return A7R3_ERR_BAD_STATE;
    }
    A7R3InfraFsysSymtab fsys_syms;
    A7R3Status st = a7r3_tab7_addon_resolve_camera_fsys(&fsys_syms);
    if (st != A7R3_OK) {
        return st;
    }

    int fd = open("/dev/mem", A7R3_O_RDWR_SYNC);
    if (fd < 0) {
        return A7R3_ERR_IO_OPEN;
    }

    void *page = tab7_mmap_phys(fd, (uint32_t)A7R3_AVCAM_PA_CAVE_START,
                                A7R3_PAGE_ALIGN_BYTES, A7R3_PROT_RW);
    if (page == A7R3_MAP_FAILED || page == NULL) {
        (void)close(fd);
        return A7R3_ERR_IO_OPEN;
    }

    const volatile uint32_t *hdr_words = (const volatile uint32_t *)page;
    if (!tab7_cave_hdr_magic_matches(page) ||
        hdr_words[4] != (uint32_t)A7R3_AVCAM_PA_RING_CTRL) {
        (void)munmap(page, (size_t)A7R3_PAGE_ALIGN_BYTES);
        (void)close(fd);
        return A7R3_ERR_FW_MISMATCH;
    }

    A7R3CrawRingCtrl *ctrl = (A7R3CrawRingCtrl *)((uint8_t *)page + 0x40U);
    st = a7r3_tab7_addon_init(addon, ctrl, &fsys_syms, NULL, A7R3_FSYS_SLOT1_MOUNT);
    if (st != A7R3_OK) {
        (void)munmap(page, (size_t)A7R3_PAGE_ALIGN_BYTES);
        (void)close(fd);
        return st;
    }

    addon->devmem_fd         = fd;
    addon->devmem_fd_valid   = 1U;
    addon->mapped_page_base  = page;
    addon->mapped_page_bytes = A7R3_PAGE_ALIGN_BYTES;
    return A7R3_OK;
}

/* ============================================================================
 * 4. Staged Hardware Bring-Up Self-Tests (`docs/09` Section 4: Stage 0, 1, 3)
 * ============================================================================ */

static void tab7_copy_str(char *dst, size_t cap, const char *src) {
    if (!dst || cap == 0U) return;
    size_t i = 0U;
    if (src) {
        while (src[i] != '\0' && i + 1U < cap) {
            dst[i] = src[i];
            ++i;
        }
    }
    dst[i] = '\0';
}

A7R3Status a7r3_bringup_stage0_readonly_probe(const A7R3InfraFsysSymtab *fsys_syms,
                                              const void *optional_cave_page_ro,
                                              A7R3BringupStageReport *out_report) {
    if (out_report) {
        tab7_memzero(out_report, sizeof(*out_report));
        out_report->stage_executed = 0U;
    }
    if (!fsys_syms || !fsys_syms->fsys_open || !fsys_syms->fsys_write ||
        !fsys_syms->fsys_close || !fsys_syms->set_direct_area || !fsys_syms->clear_direct_area) {
        return A7R3_ERR_IO_OPEN;
    }
    if (out_report) {
        out_report->fsys_syms_ok = 1U;
    }

    /* Read-only SD drive probe via `Fsys_GetDriveLetter` / `Fsys_GetFreeSpace` (ZERO writes!) */
    int32_t drv = -1;
    if (fsys_syms->get_drive_letter) {
        const char *const k_devs[4] = {
            A7R3_FSYS_SLOT1_PART, A7R3_FSYS_SLOT1_MOUNT,
            A7R3_FSYS_SLOT2_PART, A7R3_FSYS_SLOT2_MOUNT
        };
        for (uint32_t i = 0U; i < 4U; ++i) {
            int32_t d = fsys_syms->get_drive_letter(k_devs[i]);
            if (d >= 'A' && d <= 'Z') {
                drv = d;
                break;
            }
        }
    }
    if (drv < 0 && fsys_syms->get_free_space) {
        for (int32_t d = 'A'; d <= 'Z'; ++d) {
            _Alignas(8) A7R3FsysFreeSpace info;
            tab7_memzero(&info, sizeof(info));
            if (fsys_syms->get_free_space(d, &info) == 0) {
                drv = d;
                break;
            }
        }
    }
    if (out_report && drv >= 'A' && drv <= 'Z') {
        out_report->sd_drive_root[0] = (char)drv;
        out_report->sd_drive_root[1] = ':';
        out_report->sd_drive_root[2] = '\0';
    }

    if (optional_cave_page_ro != NULL && out_report != NULL) {
        const volatile uint8_t *b = (const volatile uint8_t *)optional_cave_page_ro;
        bool all_zero = true;
        for (uint32_t i = 0U; i < 64U; ++i) {
            if (b[i] != 0U) {
                all_zero = false;
                break;
            }
        }
        out_report->cave_is_clean_zero = all_zero ? 1U : 0U;
        out_report->cave_magic_present = tab7_cave_hdr_magic_matches(optional_cave_page_ro) ? 1U : 0U;
    }
    return A7R3_OK;
}

static bool tab7_build_test4k_path(const char *media_dir, char *out_path, size_t cap) {
    tab7_memzero(out_path, cap);
    if (!media_dir || cap < 16U) return false;
    size_t n = 0U;
    while (media_dir[n] != '\0' && n < 48U) {
        out_path[n] = media_dir[n];
        ++n;
    }
    if (media_dir[n] != '\0') {
        return false;
    }
    if (n > 0U && out_path[n - 1U] != '/') {
        out_path[n++] = '/';
    }
    const char *k_leaf = "TEST4K.BIN"; /* Strict 8.3 short filename */
    for (size_t j = 0U; k_leaf[j] != '\0' && n + 1U < cap; ++j) {
        out_path[n++] = k_leaf[j];
    }
    out_path[n] = '\0';
    return true;
}

A7R3Status a7r3_bringup_stage1_sd_4k_check(A7R3Tab7Addon *addon,
                                           A7R3BringupStageReport *out_report) {
    if (out_report) {
        tab7_memzero(out_report, sizeof(*out_report));
        out_report->stage_executed = 1U;
    }
    if (!addon || TAB7_LOAD_ACQ(&addon->clip_open) != 0U ||
        (addon->ctrl != NULL && tab7_is_busy_recording(addon))) {
        return A7R3_ERR_BAD_STATE;
    }
    A7R3LinuxConsumer *cons = &addon->consumer;
    if (!cons->fsys.fsys_open || !cons->fsys.fsys_write || !cons->fsys.fsys_close) {
        return A7R3_ERR_INVALID_ARG;
    }
    if (cons->media_dir[0] == '\0') {
        tab7_copy_str(cons->media_dir, sizeof(cons->media_dir), A7R3_FSYS_SLOT1_MOUNT);
    }
    if (cons->media_dir[0] == '/' && cons->media_dir[1] == 'd' &&
        cons->media_dir[2] == 'e' && cons->media_dir[3] == 'v') {
        (void)a7r3_linux_consumer_resolve_sd_drive(cons, NULL);
    }
    if (a7r3_is_forbidden_camera_flash_path(cons->media_dir)) {
        return A7R3_ERR_INVALID_ARG;
    }

    char path[64];
    if (!tab7_build_test4k_path(cons->media_dir, path, sizeof(path))) {
        return A7R3_ERR_INVALID_ARG;
    }

    /* Reuse `addon->consumer.hdr_page` (4096B aligned) so stack stays < 128B! */
    uint8_t *sector = (uint8_t *)&cons->hdr_page;
    tab7_memzero(sector, A7R3_PAGE_ALIGN_BYTES);
    const char *k_sig = "A7R3STG1";
    for (uint32_t i = 0U; i < 8U; ++i) {
        sector[i] = (uint8_t)k_sig[i];
    }

    void *hndl = NULL;
    if (cons->fsys.fsys_open(path, &hndl, A7R3_FSYS_OPEN_MODE_CREATE_RW) != 0 || !hndl) {
        /* If cached drive letter went stale after Slot 1<->2 hot-swap, re-resolve once & retry */
        if (cons->media_dir[0] >= 'A' && cons->media_dir[0] <= 'Z' && cons->media_dir[1] == ':' &&
            a7r3_linux_consumer_resolve_sd_drive(cons, NULL) == A7R3_OK &&
            tab7_build_test4k_path(cons->media_dir, path, sizeof(path))) {
            hndl = NULL;
            (void)cons->fsys.fsys_open(path, &hndl, A7R3_FSYS_OPEN_MODE_CREATE_RW);
        }
        if (!hndl) {
            return A7R3_ERR_IO_OPEN;
        }
    }
    int32_t nw = cons->fsys.fsys_write(hndl, sector, A7R3_PAGE_ALIGN_BYTES);
    if (cons->fsys.fsys_flush) {
        (void)cons->fsys.fsys_flush(hndl);
    }
    (void)cons->fsys.fsys_close(hndl);
    if (nw != (int32_t)A7R3_PAGE_ALIGN_BYTES) {
        return A7R3_ERR_IO_WRITE;
    }

    if (out_report) {
        out_report->fsys_syms_ok = 1U;
        tab7_copy_str(out_report->sd_drive_root, sizeof(out_report->sd_drive_root), cons->media_dir);
        tab7_copy_str(out_report->test_file_path, sizeof(out_report->test_file_path), path);
    }
    return A7R3_OK;
}

A7R3Status a7r3_bringup_stage3_short_clip(A7R3Tab7Addon *addon,
                                          uint32_t target_frames,
                                          uint32_t timeout_ms,
                                          A7R3BringupStageReport *out_report) {
    if (out_report) {
        tab7_memzero(out_report, sizeof(*out_report));
        out_report->stage_executed = 3U;
    }
    if (!addon || !addon->ctrl || target_frames == 0U || timeout_ms == 0U) {
        return A7R3_ERR_INVALID_ARG;
    }
    if (TAB7_LOAD_ACQ(&addon->enabled_ui) == 0U) {
        if (a7r3_tab7_set_value(addon, A7R3_TAB7_PROC_ENABLE, 1) != 0) {
            return A7R3_ERR_BAD_STATE;
        }
    }
    /* Wait briefly for `LIRO` periodic tick to acknowledge `ARMED` */
    uint32_t waited = 0U;
    while (TAB7_LOAD_ACQ(&addon->ctrl->state) == (uint32_t)A7R3_REC_IDLE && waited < timeout_ms) {
        tab7_sleep_1ms();
        ++waited;
    }
    const uint32_t prev_clip_idx = TAB7_LOAD_ACQ(&addon->ctrl->clip_index);
    A7R3Status st = a7r3_tab7_on_movie_rec_button(addon, NULL);
    if (st != A7R3_OK) {
        return st;
    }

    const bool has_bg_worker = (TAB7_LOAD_ACQ(&addon->worker_running) != 0U);
    while (waited < timeout_ms) {
        if (!has_bg_worker) {
            A7R3Status wst = a7r3_tab7_addon_worker_step(addon, NULL);
            if (wst != A7R3_OK) {
                TAB7_STORE_REL(&addon->ctrl->host_cmd, (uint32_t)A7R3_CMD_STOP_REC);
                if (TAB7_LOAD_ACQ(&addon->clip_open) != 0U) {
                    a7r3_linux_consumer_abort_salvage(&addon->consumer);
                    TAB7_STORE_REL(&addon->clip_open, 0U);
                }
                TAB7_STORE_REL(&addon->rec_requested, 0U);
                return wst;
            }
        }
        uint32_t prod_st = TAB7_LOAD_ACQ(&addon->ctrl->state);
        if (prod_st == (uint32_t)A7R3_REC_QUARANTINED || prod_st == (uint32_t)A7R3_REC_ERROR) {
            if (!has_bg_worker && TAB7_LOAD_ACQ(&addon->clip_open) != 0U) {
                a7r3_linux_consumer_abort_salvage(&addon->consumer);
                TAB7_STORE_REL(&addon->clip_open, 0U);
            }
            if (TAB7_LOAD_ACQ(&addon->ctrl->host_cmd) == (uint32_t)A7R3_CMD_START_REC) {
                TAB7_STORE_REL(&addon->ctrl->host_cmd, (uint32_t)A7R3_CMD_NONE);
            }
            TAB7_STORE_REL(&addon->rec_requested, 0U);
            return A7R3_ERR_HW_START;
        }
        /* CRITICAL: Check `prod_st == RUNNING` AND `clip_index != prev_clip_idx` so:
         *   1. A 2nd consecutive Stage-3 run NEVER trips early on stale `write_seq`;
         *   2. Background `pthread` worker (`has_bg_worker`) finishes `open_clip` before stop! */
        if (prod_st == (uint32_t)A7R3_REC_RUNNING) {
            if (has_bg_worker && TAB7_LOAD_ACQ(&addon->clip_open) == 0U &&
                TAB7_LOAD_ACQ(&addon->rec_requested) == 0U) {
                return A7R3_ERR_IO_OPEN;
            }
            if (TAB7_LOAD_ACQ(&addon->ctrl->clip_index) != prev_clip_idx &&
                TAB7_LOAD_ACQ(&addon->ctrl->write_seq) >=
                    (target_frames + TAB7_LOAD_ACQ(&addon->ctrl->dropped_frames))) {
                break;
            }
        }
        tab7_sleep_1ms();
        ++waited;
    }

    /* Request clean stop (clearing `rec_requested` if `LIRO` never started) and wait for tail drain */
    uint32_t pre_stop_st = TAB7_LOAD_ACQ(&addon->ctrl->state);
    const bool need_stop_wait = (pre_stop_st == (uint32_t)A7R3_REC_RUNNING ||
                                 pre_stop_st == (uint32_t)A7R3_REC_STARTING ||
                                 pre_stop_st == (uint32_t)A7R3_REC_STOPPING ||
                                 TAB7_LOAD_ACQ(&addon->clip_open) != 0U);
    if (TAB7_LOAD_ACQ(&addon->clip_open) == 0U) {
        TAB7_STORE_REL(&addon->rec_requested, 0U);
    }
    TAB7_STORE_REL(&addon->ctrl->host_cmd, (uint32_t)A7R3_CMD_STOP_REC);
    uint32_t stop_waited = 0U;
    while (need_stop_wait && stop_waited < timeout_ms) {
        if (!has_bg_worker) {
            (void)a7r3_tab7_addon_worker_step(addon, NULL);
        }
        uint32_t prod_st = TAB7_LOAD_ACQ(&addon->ctrl->state);
        if (prod_st == (uint32_t)A7R3_REC_QUARANTINED) {
            if (!has_bg_worker && TAB7_LOAD_ACQ(&addon->clip_open) != 0U) {
                a7r3_linux_consumer_abort_salvage(&addon->consumer);
                TAB7_STORE_REL(&addon->clip_open, 0U);
            }
            TAB7_STORE_REL(&addon->rec_requested, 0U);
            return A7R3_ERR_HW_START;
        }
        if ((prod_st == (uint32_t)A7R3_REC_ARMED ||
             prod_st == (uint32_t)A7R3_REC_IDLE ||
             prod_st == (uint32_t)A7R3_REC_ERROR) &&
            TAB7_LOAD_ACQ(&addon->clip_open) == 0U) {
            break;
        }
        tab7_sleep_1ms();
        ++stop_waited;
    }
    /* Never leak open SD handles (`clip_open == 1`) or stale `rec_requested` after timeout! */
    if (!has_bg_worker && TAB7_LOAD_ACQ(&addon->clip_open) != 0U) {
        a7r3_linux_consumer_abort_salvage(&addon->consumer);
        TAB7_STORE_REL(&addon->clip_open,     0U);
        TAB7_STORE_REL(&addon->rec_requested, 0U);
    }
    if (TAB7_LOAD_ACQ(&addon->clip_open) == 0U &&
        TAB7_LOAD_ACQ(&addon->rec_requested) != 0U) {
        TAB7_STORE_REL(&addon->rec_requested, 0U);
    }

    if (out_report) {
        out_report->fsys_syms_ok   = 1U;
        out_report->active_pool_id = TAB7_LOAD_ACQ(&addon->ctrl->active_pool_id);
        out_report->written_frames = TAB7_LOAD_ACQ(&addon->ctrl->written_frames);
        out_report->dropped_frames = TAB7_LOAD_ACQ(&addon->ctrl->dropped_frames);
        out_report->wav_bytes      = TAB7_LOAD_ACQ(&addon->ctrl->wav_data_bytes);
        tab7_copy_str(out_report->sd_drive_root, sizeof(out_report->sd_drive_root), addon->consumer.media_dir);
        tab7_copy_str(out_report->test_file_path, sizeof(out_report->test_file_path), addon->consumer.craw_path);
    }
    return (TAB7_LOAD_ACQ(&addon->ctrl->clip_index) != prev_clip_idx &&
            TAB7_LOAD_ACQ(&addon->ctrl->written_frames) >= target_frames)
               ? A7R3_OK
               : A7R3_ERR_IO_WRITE;
}

/* ============================================================================
 * 5. Process-Local Singleton & Safe `im.elf` `/tmp_bt/craw_arm` Constructor
 * ============================================================================ */

static A7R3Tab7Addon g_a7r3_tab7_singleton;
static volatile uint32_t g_a7r3_singleton_ready;

A7R3Tab7Addon *a7r3_craw_addon_instance(void) {
    return &g_a7r3_tab7_singleton;
}

A7R3Status a7r3_craw_addon_boot_singleton(void) {
    if (TAB7_LOAD_ACQ(&g_a7r3_singleton_ready) != 0U ||
        TAB7_LOAD_ACQ(&g_a7r3_tab7_singleton.worker_running) != 0U) {
        return A7R3_OK;
    }
    if (g_a7r3_tab7_singleton.worker_thread_id != 0UL) {
        return A7R3_ERR_BAD_STATE;
    }
    A7R3Status st = a7r3_tab7_addon_init_camera_ram(&g_a7r3_tab7_singleton);
    if (st != A7R3_OK) {
        return st;
    }
    st = a7r3_tab7_addon_start_worker(&g_a7r3_tab7_singleton);
    if (st != A7R3_OK) {
        (void)a7r3_tab7_addon_stop_and_join(&g_a7r3_tab7_singleton);
        return st;
    }
    TAB7_STORE_REL(&g_a7r3_singleton_ready, 1U);
    return A7R3_OK;
}

A7R3Status a7r3_craw_addon_shutdown_singleton(void) {
    TAB7_STORE_REL(&g_a7r3_singleton_ready, 0U);
    return a7r3_tab7_addon_stop_and_join(&g_a7r3_tab7_singleton);
}

int32_t a7r3_craw_addon_tab7_owns(uint32_t proc_id) {
    return a7r3_tab7_owns_proc_id(proc_id) ? 1 : 0;
}

int32_t a7r3_craw_addon_tab7_get(uint32_t proc_id) {
    return a7r3_tab7_get_value(&g_a7r3_tab7_singleton, proc_id);
}

int32_t a7r3_craw_addon_tab7_set(uint32_t proc_id, int32_t val) {
    return a7r3_tab7_set_value(&g_a7r3_tab7_singleton, proc_id, val);
}

int32_t a7r3_craw_addon_tab7_cycle(uint32_t proc_id, int32_t step_delta) {
    return a7r3_tab7_cycle_value(&g_a7r3_tab7_singleton, proc_id, step_delta);
}

int32_t a7r3_craw_addon_tab7_gray(uint32_t proc_id) {
    return a7r3_tab7_is_grayout(&g_a7r3_tab7_singleton, proc_id);
}

const char *a7r3_craw_addon_tab7_label(uint32_t synth_res_id) {
    return a7r3_tab7_get_utf8_label(synth_res_id);
}

const char *a7r3_craw_addon_tab7_value_label(uint32_t proc_id) {
    return a7r3_tab7_get_current_value_label(&g_a7r3_tab7_singleton, proc_id);
}

static const A7R3SonyCmnMenuItem k_cmn_opts_off_on[2] = {
    { NULL, 0U, {0,0,0}, 0x7F0700U, 0U, A7R3_TAB7_RES_GUIDE_ENABLE, A7R3_TAB7_RES_OPT_OFF, 0U, 1U, 1U, 0U, 0U, "OFF" },
    { NULL, 0U, {0,0,0}, 0x7F0701U, 0U, A7R3_TAB7_RES_GUIDE_ENABLE, A7R3_TAB7_RES_OPT_ON,  0U, 1U, 1U, 0U, 1U, "ON"  }
};

static const A7R3SonyCmnMenuItem k_cmn_opts_preset[6] = {
    { NULL, 0U, {0,0,0}, 0x7F0800U, 0U, A7R3_TAB7_RES_GUIDE_PRESET, A7R3_TAB7_RES_OPT_26K_24P,  0U, 1U, 1U, 0U, 0U, "2.6K 16:9 23.98p" },
    { NULL, 0U, {0,0,0}, 0x7F0801U, 0U, A7R3_TAB7_RES_GUIDE_PRESET, A7R3_TAB7_RES_OPT_26K_25P,  0U, 1U, 1U, 0U, 1U, "2.6K 16:9 25.00p" },
    { NULL, 0U, {0,0,0}, 0x7F0802U, 0U, A7R3_TAB7_RES_GUIDE_PRESET, A7R3_TAB7_RES_OPT_26K_60P,  0U, 1U, 1U, 0U, 2U, "2.6K Scope 59.94p" },
    { NULL, 0U, {0,0,0}, 0x7F0803U, 0U, A7R3_TAB7_RES_GUIDE_PRESET, A7R3_TAB7_RES_OPT_37K_24P,  0U, 1U, 1U, 0U, 3U, "3.7K Scope 23.98p" },
    { NULL, 0U, {0,0,0}, 0x7F0804U, 0U, A7R3_TAB7_RES_GUIDE_PRESET, A7R3_TAB7_RES_OPT_32K_24P,  0U, 1U, 1U, 0U, 4U, "3.2K 16:9 23.98p" },
    { NULL, 0U, {0,0,0}, 0x7F0805U, 0U, A7R3_TAB7_RES_GUIDE_PRESET, A7R3_TAB7_RES_OPT_25K_120P, 0U, 1U, 1U, 0U, 5U, "2.5K HFR 119.88p" }
};

static const A7R3SonyCmnMenuItem k_cmn_opts_ring[3] = {
    { NULL, 0U, {0,0,0}, 0x7F0900U, 0U, A7R3_TAB7_RES_GUIDE_RING, A7R3_TAB7_RES_OPT_RING_64, 0U, 1U, 1U, 0U, 0U, "64f (249 MiB)" },
    { NULL, 0U, {0,0,0}, 0x7F0901U, 0U, A7R3_TAB7_RES_GUIDE_RING, A7R3_TAB7_RES_OPT_RING_32, 0U, 1U, 1U, 0U, 1U, "32f (125 MiB)" },
    { NULL, 0U, {0,0,0}, 0x7F0902U, 0U, A7R3_TAB7_RES_GUIDE_RING, A7R3_TAB7_RES_OPT_RING_16, 0U, 1U, 1U, 0U, 2U, "16f (62 MiB)"  }
};

static const A7R3SonyCmnMenuItem k_cmn_page2_rows[A7R3_TAB7_PAGE2_ITEM_COUNT] = {
    { k_cmn_opts_off_on, 2U, {0,0,0}, A7R3_TAB7_PROC_ENABLE,      A7R3_TAB7_RES_ITEM_ENABLE, A7R3_TAB7_RES_GUIDE_ENABLE, A7R3_TAB7_RES_ITEM_ENABLE, 0U, 2U, 2U, 0U, 2U, "cRAW Enable" },
    { k_cmn_opts_preset, 6U, {0,0,0}, A7R3_TAB7_PROC_PRESET,      A7R3_TAB7_RES_ITEM_PRESET, A7R3_TAB7_RES_GUIDE_PRESET, A7R3_TAB7_RES_ITEM_PRESET, 0U, 2U, 2U, 0U, 6U, "cRAW Preset" },
    { k_cmn_opts_ring,   3U, {0,0,0}, A7R3_TAB7_PROC_RING_FRAMES, A7R3_TAB7_RES_ITEM_RING,   A7R3_TAB7_RES_GUIDE_RING,   A7R3_TAB7_RES_ITEM_RING,   0U, 2U, 2U, 0U, 3U, "DMM Ring"    },
    { k_cmn_opts_off_on, 2U, {0,0,0}, A7R3_TAB7_PROC_WAV_SYNC,    A7R3_TAB7_RES_ITEM_WAV,    A7R3_TAB7_RES_GUIDE_WAV,    A7R3_TAB7_RES_ITEM_WAV,    0U, 2U, 2U, 0U, 2U, "48kHz WAV"   }
};

static const A7R3SonyCmnMenuItem k_cmn_page2_root = {
    k_cmn_page2_rows,
    A7R3_TAB7_PAGE2_ITEM_COUNT,
    { 0, 0, 0 },
    0x7F00U,
    A7R3_TAB7_RES_PAGE2_TITLE,
    A7R3_TAB7_RES_GUIDE_ENABLE,
    A7R3_TAB7_RES_PAGE2_TITLE,
    0U,
    0U,
    0U,
    0U,
    A7R3_TAB7_PAGE2_ITEM_COUNT,
    "Pure-RAM RAW Video"
};

const A7R3Tab7ItemSpec *a7r3_craw_addon_tab7_item_spec(uint32_t row_index) {
    return a7r3_tab7_get_item_spec(row_index);
}

const A7R3SonyCmnMenuItem *a7r3_craw_addon_sony_cmn_root(void) {
    return &k_cmn_page2_root;
}

A7R3Status a7r3_craw_addon_on_rec_key(const A7R3ClipCameraMeta *meta) {
    return a7r3_tab7_on_movie_rec_button(&g_a7r3_tab7_singleton, meta);
}

void a7r3_craw_addon_on_standby(void) {
    a7r3_tab7_on_power_inact(&g_a7r3_tab7_singleton);
}

A7R3Status a7r3_craw_addon_run_stage0(A7R3BringupStageReport *out_report) {
    A7R3InfraFsysSymtab syms;
    A7R3Status st = a7r3_tab7_addon_resolve_camera_fsys(&syms);
    if (st != A7R3_OK) {
        return st;
    }
    const void *ro_page  = g_a7r3_tab7_singleton.mapped_page_base;
    void       *tmp_page = NULL;
    int         tmp_fd   = -1;
    if (ro_page == NULL) {
        tmp_fd = open("/dev/mem", A7R3_O_RDONLY_SYNC);
        if (tmp_fd >= 0) {
            void *m = tab7_mmap_phys(tmp_fd, (uint32_t)A7R3_AVCAM_PA_CAVE_START,
                                     A7R3_PAGE_ALIGN_BYTES, A7R3_PROT_READ);
            if (m != A7R3_MAP_FAILED && m != NULL) {
                tmp_page = m;
                ro_page  = m;
            }
        }
    }
    A7R3Status rc = a7r3_bringup_stage0_readonly_probe(&syms, ro_page, out_report);
    if (tmp_page != NULL) {
        (void)munmap(tmp_page, (size_t)A7R3_PAGE_ALIGN_BYTES);
    }
    if (tmp_fd >= 0) {
        (void)close(tmp_fd);
    }
    return rc;
}

A7R3Status a7r3_craw_addon_run_stage1(A7R3BringupStageReport *out_report) {
    if (g_a7r3_tab7_singleton.consumer.fsys.fsys_open == NULL) {
        A7R3InfraFsysSymtab syms;
        A7R3Status st = a7r3_tab7_addon_resolve_camera_fsys(&syms);
        if (st != A7R3_OK) {
            return st;
        }
        g_a7r3_tab7_singleton.consumer.fsys = syms;
        if (g_a7r3_tab7_singleton.consumer.media_dir[0] == '\0') {
            tab7_copy_str(g_a7r3_tab7_singleton.consumer.media_dir,
                          sizeof(g_a7r3_tab7_singleton.consumer.media_dir),
                          A7R3_FSYS_SLOT1_MOUNT);
        }
    }
    return a7r3_bringup_stage1_sd_4k_check(&g_a7r3_tab7_singleton, out_report);
}

A7R3Status a7r3_craw_addon_run_stage3(uint32_t target_frames,
                                      uint32_t timeout_ms,
                                      A7R3BringupStageReport *out_report) {
    return a7r3_bringup_stage3_short_clip(&g_a7r3_tab7_singleton, target_frames,
                                          timeout_ms, out_report);
}

bool a7r3_is_im_elf_proc_identity(const char *cmdline_buf,
                                  size_t cmdline_len,
                                  const char *comm_buf) {
    /* 1. Authoritative check: `/proc/self/cmdline` `argv[0]` basename (immune to `prctl(PR_SET_NAME)`!) */
    if (cmdline_buf != NULL && cmdline_len > 0U && cmdline_buf[0] != '\0') {
        size_t end0 = 0U;
        while (end0 < cmdline_len && cmdline_buf[end0] != '\0') {
            ++end0;
        }
        size_t base = 0U;
        for (size_t i = 0U; i < end0; ++i) {
            if (cmdline_buf[i] == '/') {
                base = i + 1U;
            }
        }
        if ((end0 - base) == 6U &&
            cmdline_buf[base + 0U] == 'i' && cmdline_buf[base + 1U] == 'm' &&
            cmdline_buf[base + 2U] == '.' && cmdline_buf[base + 3U] == 'e' &&
            cmdline_buf[base + 4U] == 'l' && cmdline_buf[base + 5U] == 'f') {
            return true;
        }
        return false;
    }
    /* 2. Fallback when `cmdline` is unavailable: `/proc/self/comm` exact `"im.elf"` */
    if (comm_buf != NULL) {
        return (comm_buf[0] == 'i' && comm_buf[1] == 'm' && comm_buf[2] == '.' &&
                comm_buf[3] == 'e' && comm_buf[4] == 'l' && comm_buf[5] == 'f' &&
                (comm_buf[6] == '\n' || comm_buf[6] == '\0'));
    }
    return false;
}

#if defined(__arm__) && defined(A7R3_FREESTANDING_BUILD)
static bool tab7_is_running_inside_im_elf(void) {
    char cmdline[128];
    char comm[16];
    tab7_memzero(cmdline, sizeof(cmdline));
    tab7_memzero(comm, sizeof(comm));
    int n_cmd = 0;
    int fd_cmd = open("/proc/self/cmdline", 0 /* O_RDONLY */);
    if (fd_cmd >= 0) {
        n_cmd = read(fd_cmd, cmdline, sizeof(cmdline) - 1U);
        (void)close(fd_cmd);
        if (n_cmd < 0) n_cmd = 0;
    }
    int fd_comm = open("/proc/self/comm", 0 /* O_RDONLY */);
    if (fd_comm >= 0) {
        (void)read(fd_comm, comm, sizeof(comm) - 1U);
        (void)close(fd_comm);
    }
    return a7r3_is_im_elf_proc_identity(cmdline, (size_t)n_cmd, comm);
}

__attribute__((constructor, used))
static void a7r3_craw_ram_so_ctor(void) {
    /* Safety Gate 1: ONLY activate inside `im.elf` (ignore any forked helper process) */
    if (!tab7_is_running_inside_im_elf()) {
        return;
    }
    /* Safety Gate 2: Require explicit `/tmp_bt/craw_arm` gate file in `tmpfs` RAM! */
    int gate_fd = open(A7R3_PURE_RAM_GATE_FILE, 0 /* O_RDONLY */);
    if (gate_fd < 0) {
        return;
    }
    (void)close(gate_fd);
    (void)a7r3_craw_addon_boot_singleton();
}
#endif
