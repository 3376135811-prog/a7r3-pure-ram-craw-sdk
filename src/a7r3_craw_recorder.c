/*
 * a7r3_craw_recorder.c — Freestanding C11 In-Camera cRAW Recorder & Tab 7 Menu Core
 * Target: Sony α7R III (ILCE-7RM3 v3.10) LIRO SMP Kernel & Host HIL Simulator
 * License: MIT License (100% Clean-Room, zero hosted libc dependencies)
 */

#include "../include/a7r3_craw_recorder.h"

/* ============================================================================
 * Minimal Freestanding Memory & String Helpers (Zero libc / libgcc dependency)
 * ============================================================================ */

static void craw_memzero(void *dst, size_t n) {
    uint8_t *p = (uint8_t *)dst;
    for (size_t i = 0; i < n; ++i) {
        p[i] = 0;
    }
}

static void craw_memcpy(void *dst, const void *src, size_t n) {
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    for (size_t i = 0; i < n; ++i) {
        d[i] = s[i];
    }
}

static size_t craw_strlen(const char *s) {
    size_t n = 0;
    if (!s) {
        return 0;
    }
    while (s[n] != '\0') {
        ++n;
    }
    return n;
}

/* Zero-libgcc 32-bit unsigned divmod so ARMv7 Cortex-A9 needs zero __aeabi_uidiv! */
static uint32_t craw_udivmod32(uint32_t num, uint32_t den, uint32_t *out_rem) {
    if (den == 0U) {
        if (out_rem) {
            *out_rem = 0U;
        }
        return 0U;
    }
    uint32_t quot = 0U;
    uint32_t rem  = 0U;
    for (int bit = 31; bit >= 0; --bit) {
        rem = (rem << 1) | ((num >> bit) & 1U);
        if (rem >= den) {
            rem  -= den;
            quot |= (1UL << bit);
        }
    }
    if (out_rem) {
        *out_rem = rem;
    }
    return quot;
}

static size_t craw_append_str(char *dst, size_t cap, size_t pos, const char *s) {
    if (!s || cap == 0 || pos >= cap - 1) {
        return pos;
    }
    while (*s != '\0' && pos < cap - 1) {
        dst[pos++] = *s++;
    }
    dst[pos] = '\0';
    return pos;
}

static size_t craw_append_u32_pad(char *dst, size_t cap, size_t pos, uint32_t val, uint32_t width) {
    char tmp[12];
    uint32_t len = 0;
    if (val == 0) {
        tmp[len++] = '0';
    } else {
        while (val > 0 && len < sizeof(tmp)) {
            uint32_t rem = 0U;
            val = craw_udivmod32(val, 10U, &rem);
            tmp[len++] = (char)('0' + rem);
        }
    }
    while (len < width && len < sizeof(tmp)) {
        tmp[len++] = '0';
    }
    while (len > 0 && pos + 1 < cap) {
        dst[pos++] = tmp[--len];
    }
    if (cap > 0) {
        dst[pos < cap ? pos : cap - 1] = '\0';
    }
    return pos;
}

/* SMP-safe acquire/release helpers on GCC/Clang (ARMv7 dmb ish + arm64 ldapr/stlr) */
#if defined(__GNUC__) || defined(__clang__)
#define CRAW_LOAD_ACQ(ptr)       __atomic_load_n((ptr), __ATOMIC_ACQUIRE)
#define CRAW_STORE_REL(ptr, val) __atomic_store_n((ptr), (val), __ATOMIC_RELEASE)
#else
#define CRAW_LOAD_ACQ(ptr)       (*(ptr))
#define CRAW_STORE_REL(ptr, val) (*(ptr) = (val))
#endif

/* ============================================================================
 * Verified 4KB-Sector-Aligned Sensor & CamRdc Presets
 * ============================================================================ */

static const A7R3CrawPresetDesc k_a7r3_presets[A7R3_PRESET_COUNT] = {
    {
        /* 2656 * 1536 = 4,079,616 B = 996 * 4096 B (Main sweet-spot, UHS-II V60) */
        .preset_id   = (uint8_t)A7R3_PRESET_26K_16_9_24P,
        .drive_mode  = A7R3_DRIVEMODE_26K_NTSC,
        .sensor_w    = 2656U,
        .sensor_h    = 1542U,
        .lcut_px     = 0U,
        .rcut_px     = 0U,
        .out_w       = 2656U,
        .out_h       = 1536U,
        .frame_bytes = 4079616UL,
        .fps_num     = 24000UL,
        .fps_den     = 1001UL,
        .label       = "2.6K 16:9 23.98p"
    },
    {
        /* 2656 * 1536 = 4,079,616 B = 996 * 4096 B (PAL 25p, UHS-II V60) */
        .preset_id   = (uint8_t)A7R3_PRESET_26K_16_9_25P,
        .drive_mode  = A7R3_DRIVEMODE_26K_PAL,
        .sensor_w    = 2656U,
        .sensor_h    = 1542U,
        .lcut_px     = 0U,
        .rcut_px     = 0U,
        .out_w       = 2656U,
        .out_h       = 1536U,
        .frame_bytes = 4079616UL,
        .fps_num     = 25000UL,
        .fps_den     = 1000UL,
        .label       = "2.6K 16:9 25.00p"
    },
    {
        /* 2656 * 1024 = 2,719,744 B = 664 * 4096 B (High-speed 59.94p Scope, V90) */
        .preset_id   = (uint8_t)A7R3_PRESET_26K_SCOPE_60P,
        .drive_mode  = A7R3_DRIVEMODE_26K_NTSC,
        .sensor_w    = 2656U,
        .sensor_h    = 1542U,
        .lcut_px     = 0U,
        .rcut_px     = 0U,
        .out_w       = 2656U,
        .out_h       = 1024U,
        .frame_bytes = 2719744UL,
        .fps_num     = 60000UL,
        .fps_den     = 1001UL,
        .label       = "2.6K Scope 59.94p"
    },
    {
        /* 3680 * 1536 = 5,652,480 B = 1380 * 4096 B (3.7K 2.40:1 CinemaScope, V90)
         * lcut_px = 192 (6*32) & rcut_px = 160 (5*32): exact 32-byte ARW2 block boundaries! */
        .preset_id   = (uint8_t)A7R3_PRESET_37K_SCOPE_24P,
        .drive_mode  = A7R3_DRIVEMODE_4K_FULL,
        .sensor_w    = 4032U,
        .sensor_h    = 2277U,
        .lcut_px     = 192U,
        .rcut_px     = 160U,
        .out_w       = 3680U,
        .out_h       = 1536U,
        .frame_bytes = 5652480UL,
        .fps_num     = 24000UL,
        .fps_den     = 1001UL,
        .label       = "3.7K Scope 23.98p"
    },
    {
        /* 3200 * 1792 = 5,734,400 B = 1400 * 4096 B (3.2K 16:9 from 4K Full, V90)
         * lcut_px = 416 (13*32) & rcut_px = 416 (13*32): exact 32-byte ARW2 block boundaries! */
        .preset_id   = (uint8_t)A7R3_PRESET_32K_16_9_24P,
        .drive_mode  = A7R3_DRIVEMODE_4K_FULL,
        .sensor_w    = 4032U,
        .sensor_h    = 2277U,
        .lcut_px     = 416U,
        .rcut_px     = 416U,
        .out_w       = 3200U,
        .out_h       = 1792U,
        .frame_bytes = 5734400UL,
        .fps_num     = 24000UL,
        .fps_den     = 1001UL,
        .label       = "3.2K 16:9 23.98p"
    },
    {
        /* 2560 * 1016 = 2,600,960 B = 635 * 4096 B (Native 0x26 2656x1022 S&Q / 119.88p HFR)
         * lcut_px = 64 (2*32) & rcut_px = 32 (1*32): exact 32-byte ARW2 block boundaries! */
        .preset_id   = (uint8_t)A7R3_PRESET_25K_HFR_120P,
        .drive_mode  = A7R3_DRIVEMODE_26K_HFR,
        .sensor_w    = 2656U,
        .sensor_h    = 1022U,
        .lcut_px     = 64U,
        .rcut_px     = 32U,
        .out_w       = 2560U,
        .out_h       = 1016U,
        .frame_bytes = 2600960UL,
        .fps_num     = 120000UL,
        .fps_den     = 1001UL,
        .label       = "2.5K HFR 119.88p"
    }
};

const A7R3CrawPresetDesc *a7r3_craw_get_preset(A7R3CrawPresetId preset_id) {
    if ((uint32_t)preset_id >= (uint32_t)A7R3_PRESET_COUNT) {
        return NULL;
    }
    return &k_a7r3_presets[(uint32_t)preset_id];
}

void a7r3_craw_default_camera_meta(A7R3ClipCameraMeta *meta) {
    if (!meta) {
        return;
    }
    craw_memzero(meta, sizeof(*meta));
    meta->iso              = 800U;
    meta->shutter_den      = 48U;
    meta->y_knots_7010[0]  = 8000U;
    meta->y_knots_7010[1]  = 10400U;
    meta->y_knots_7010[2]  = 12900U;
    meta->y_knots_7010[3]  = 14100U;
    meta->black_level[0]   = 512U;
    meta->black_level[1]   = 512U;
    meta->black_level[2]   = 512U;
    meta->black_level[3]   = 512U;
    meta->white_level      = 16383U;
    meta->wb_rggb[0]       = 2500;
    meta->wb_rggb[1]       = 1024;
    meta->wb_rggb[2]       = 1024;
    meta->wb_rggb[3]       = 1660;
    meta->record_wav_sync  = true;
}

/* ============================================================================
 * Header Builders & Path Formatting
 * ============================================================================ */

static void build_craw_header_page(A7R3CrawHeaderV1 *hdr,
                                   const A7R3CrawPresetDesc *preset,
                                   const A7R3ClipCameraMeta *meta,
                                   uint32_t total_frames) {
    craw_memzero(hdr, sizeof(*hdr));
    craw_memcpy(hdr->magic, "A7R3CRAW", 8U);
    hdr->version        = 1U;
    hdr->enc_type       = A7R3_CRAW_ENC_TYPE;
    hdr->width          = preset->out_w;
    hdr->height         = preset->out_h;
    hdr->frame_bytes    = preset->frame_bytes;
    hdr->fps_num        = preset->fps_num;
    hdr->fps_den        = preset->fps_den;
    hdr->iso            = meta->iso;
    hdr->shutter_den    = meta->shutter_den;
    for (int i = 0; i < 4; ++i) {
        hdr->y_knots_7010[i] = meta->y_knots_7010[i];
        hdr->black_level[i]  = meta->black_level[i];
        hdr->wb_rggb[i]      = meta->wb_rggb[i];
    }
    hdr->white_level    = meta->white_level;
    hdr->audio_rate_hz  = meta->record_wav_sync ? A7R3_AUDIO_SAMPLE_RATE : 0U;
    hdr->audio_channels = meta->record_wav_sync ? A7R3_AUDIO_CHANNELS    : 0U;
    hdr->audio_bits     = meta->record_wav_sync ? A7R3_AUDIO_BITS        : 0U;
    hdr->total_frames   = total_frames;
}

static void build_wav_header_44(A7R3WavHeader44 *wh, uint32_t data_bytes) {
    craw_memzero(wh, sizeof(*wh));
    craw_memcpy(wh->riff_id, "RIFF", 4U);
    /* Guard 32-bit RIFF size against wrap if data_bytes approaches 0xFFFFFFDB */
    wh->riff_size       = (data_bytes <= (0xFFFFFFFFUL - 36UL)) ? (36U + data_bytes) : 0xFFFFFFFFUL;
    craw_memcpy(wh->wave_id, "WAVE", 4U);
    craw_memcpy(wh->fmt_id,  "fmt ", 4U);
    wh->fmt_size        = 16U;
    wh->audio_format    = 1U; /* Linear PCM */
    wh->num_channels    = A7R3_AUDIO_CHANNELS;
    wh->sample_rate     = A7R3_AUDIO_SAMPLE_RATE;
    wh->byte_rate       = A7R3_AUDIO_BYTE_RATE;
    wh->block_align     = A7R3_AUDIO_BLOCK_ALIGN;
    wh->bits_per_sample = A7R3_AUDIO_BITS;
    craw_memcpy(wh->data_id, "data", 4U);
    wh->data_bytes      = data_bytes;
}

static void build_clip_paths(A7R3CrawRecorder *rec, uint32_t clip_idx) {
    uint32_t c_idx = clip_idx;
    if (c_idx == 0U) {
        c_idx = 1U;
    } else if (c_idx > 99999U) {
        uint32_t rem = 0U;
        (void)craw_udivmod32(c_idx - 1U, 99999U, &rem);
        c_idx = 1U + rem;
    }
    size_t p = 0;
    rec->craw_path[0] = '\0';
    rec->wav_path[0]  = '\0';

    p = craw_append_str(rec->craw_path, sizeof(rec->craw_path), 0, rec->media_dir);
    if (p > 0 && rec->craw_path[p - 1] != '/') {
        p = craw_append_str(rec->craw_path, sizeof(rec->craw_path), p, "/");
    }
    p = craw_append_str(rec->craw_path, sizeof(rec->craw_path), p, "MOV");
    p = craw_append_u32_pad(rec->craw_path, sizeof(rec->craw_path), p, c_idx, 5U);
    (void)craw_append_str(rec->craw_path, sizeof(rec->craw_path), p, A7R3_CRAW_FILE_EXT);

    p = craw_append_str(rec->wav_path, sizeof(rec->wav_path), 0, rec->media_dir);
    if (p > 0 && rec->wav_path[p - 1] != '/') {
        p = craw_append_str(rec->wav_path, sizeof(rec->wav_path), p, "/");
    }
    p = craw_append_str(rec->wav_path, sizeof(rec->wav_path), p, "MOV");
    p = craw_append_u32_pad(rec->wav_path, sizeof(rec->wav_path), p, c_idx, 5U);
    (void)craw_append_str(rec->wav_path, sizeof(rec->wav_path), p, A7R3_WAV_FILE_EXT);
}

/* ============================================================================
 * Recorder Initialization & Tab 7 Menu Controls
 * ============================================================================ */

A7R3Status a7r3_craw_recorder_init(A7R3CrawRecorder *rec,
                                   const A7R3PlatformOps *ops,
                                   const char *media_dir) {
    if (!rec || !ops || !ops->alloc_ring_uc || !ops->free_ring_uc ||
        !ops->camaif_setup_ring || !ops->camaif_start || !ops->camaif_stop ||
        !ops->file_open_write || !ops->file_write_direct || !ops->file_close) {
        return A7R3_ERR_INVALID_ARG;
    }

    craw_memzero(rec, sizeof(*rec));
    rec->ops     = *ops;
    rec->craw_fd = -1;
    rec->wav_fd  = -1;

    const char *dir = (media_dir && media_dir[0] != '\0') ? media_dir : ".";
    if (craw_strlen(dir) >= sizeof(rec->media_dir)) {
        return A7R3_ERR_INVALID_ARG;
    }
    (void)craw_append_str(rec->media_dir, sizeof(rec->media_dir), 0, dir);

    a7r3_craw_default_camera_meta(&rec->cam_meta);

    rec->preferred_ring_frames = A7R3_CRAW_RING_FRAMES_DEFAULT;
    rec->ctrl.magic            = A7R3_RING_CTRL_MAGIC;
    rec->ctrl.state            = (uint32_t)A7R3_REC_IDLE;
    rec->ctrl.preset_id        = (uint32_t)A7R3_PRESET_26K_16_9_24P;
    rec->ctrl.frame_bytes      = k_a7r3_presets[0].frame_bytes;
    rec->ctrl.ring_frames      = A7R3_CRAW_RING_FRAMES_DEFAULT;
    rec->ctrl.clip_index       = 0U;
    return A7R3_OK;
}

A7R3Status a7r3_craw_attach_lpcm_ring(A7R3CrawRecorder *rec,
                                      uint32_t lpcm_phys_base,
                                      const void *lpcm_cpu_base,
                                      uint32_t lpcm_ring_bytes,
                                      uint32_t initial_write_off) {
    if (!rec || !lpcm_cpu_base || lpcm_ring_bytes < A7R3_AUDIO_BLOCK_ALIGN ||
        lpcm_ring_bytes > (16U * 1024U * 1024U) ||
        (lpcm_ring_bytes % A7R3_AUDIO_BLOCK_ALIGN) != 0U) {
        return A7R3_ERR_INVALID_ARG;
    }
    uint32_t st = CRAW_LOAD_ACQ(&rec->ctrl.state);
    if (st == (uint32_t)A7R3_REC_STARTING || st == (uint32_t)A7R3_REC_RUNNING ||
        st == (uint32_t)A7R3_REC_STOPPING || st == (uint32_t)A7R3_REC_QUARANTINED) {
        return A7R3_ERR_BAD_STATE;
    }
    uint32_t wrapped_off = 0U;
    (void)craw_udivmod32(initial_write_off, lpcm_ring_bytes, &wrapped_off);
    uint32_t aligned_off = wrapped_off & ~(A7R3_AUDIO_BLOCK_ALIGN - 1U);
    rec->lpcm_cpu_base        = (const uint8_t *)lpcm_cpu_base;
    rec->ctrl.lpcm_phys_base  = lpcm_phys_base;
    rec->ctrl.lpcm_ring_bytes = lpcm_ring_bytes;
    CRAW_STORE_REL(&rec->ctrl.lpcm_write_off, aligned_off);
    CRAW_STORE_REL(&rec->ctrl.lpcm_read_off,  aligned_off);
    return A7R3_OK;
}

A7R3Status a7r3_menu_set_enabled(A7R3CrawRecorder *rec, bool enabled) {
    if (!rec) {
        return A7R3_ERR_INVALID_ARG;
    }
    uint32_t st = CRAW_LOAD_ACQ(&rec->ctrl.state);
    if (st != (uint32_t)A7R3_REC_IDLE && st != (uint32_t)A7R3_REC_ARMED &&
        st != (uint32_t)A7R3_REC_ERROR) {
        return A7R3_ERR_BAD_STATE;
    }
    CRAW_STORE_REL(&rec->ctrl.state, enabled ? (uint32_t)A7R3_REC_ARMED : (uint32_t)A7R3_REC_IDLE);
    return A7R3_OK;
}

A7R3Status a7r3_menu_select_preset(A7R3CrawRecorder *rec, A7R3CrawPresetId preset_id) {
    const A7R3CrawPresetDesc *p = a7r3_craw_get_preset(preset_id);
    if (!rec || !p) {
        return A7R3_ERR_INVALID_ARG;
    }
    uint32_t st = CRAW_LOAD_ACQ(&rec->ctrl.state);
    if (st != (uint32_t)A7R3_REC_IDLE && st != (uint32_t)A7R3_REC_ARMED &&
        st != (uint32_t)A7R3_REC_ERROR) {
        return A7R3_ERR_BAD_STATE;
    }
    CRAW_STORE_REL(&rec->ctrl.preset_id,   (uint32_t)preset_id);
    CRAW_STORE_REL(&rec->ctrl.frame_bytes, p->frame_bytes);
    return A7R3_OK;
}

A7R3Status a7r3_menu_set_ring_frames(A7R3CrawRecorder *rec, uint32_t ring_frames) {
    if (!rec) {
        return A7R3_ERR_INVALID_ARG;
    }
    /* Enforce power-of-two in [16..64] and exact multiple of 8-frame batch
     * so `frame_bytes * ring_frames` can NEVER overflow uint32_t! */
    if (ring_frames < A7R3_CRAW_RING_FRAMES_MIN ||
        ring_frames > A7R3_CRAW_RING_FRAMES_MAX ||
        (ring_frames & (ring_frames - 1U)) != 0U ||
        (ring_frames % A7R3_CRAW_BATCH_FRAMES) != 0U) {
        return A7R3_ERR_INVALID_ARG;
    }
    uint32_t st = CRAW_LOAD_ACQ(&rec->ctrl.state);
    if (st != (uint32_t)A7R3_REC_IDLE && st != (uint32_t)A7R3_REC_ARMED &&
        st != (uint32_t)A7R3_REC_ERROR) {
        return A7R3_ERR_BAD_STATE;
    }
    rec->preferred_ring_frames = ring_frames;
    CRAW_STORE_REL(&rec->ctrl.ring_frames, ring_frames);
    return A7R3_OK;
}

size_t a7r3_craw_format_ctrl_osd_status(const A7R3CrawRingCtrl *ctrl, char *out_buf, size_t buf_cap) {
    if (!ctrl || !out_buf || buf_cap == 0U) {
        return 0U;
    }
    out_buf[0] = '\0';
    uint32_t pid      = CRAW_LOAD_ACQ(&ctrl->preset_id);
    const A7R3CrawPresetDesc *p = a7r3_craw_get_preset((A7R3CrawPresetId)pid);
    const char *label = p ? p->label : "UNKNOWN";
    uint32_t st       = CRAW_LOAD_ACQ(&ctrl->state);
    uint32_t written  = CRAW_LOAD_ACQ(&ctrl->written_frames);
    uint32_t dropped  = CRAW_LOAD_ACQ(&ctrl->dropped_frames);

    const char *st_str = "OFF";
    if (st == (uint32_t)A7R3_REC_ARMED)       st_str = "STBY";
    if (st == (uint32_t)A7R3_REC_STARTING)    st_str = "INIT";
    if (st == (uint32_t)A7R3_REC_RUNNING)     st_str = "REC";
    if (st == (uint32_t)A7R3_REC_STOPPING)    st_str = "SAVE";
    if (st == (uint32_t)A7R3_REC_ERROR)       st_str = "ERR";
    if (st == (uint32_t)A7R3_REC_QUARANTINED) st_str = "QUAR";

    uint32_t fps_approx = (p && p->fps_den > 0U)
                              ? craw_udivmod32(p->fps_num + (p->fps_den >> 1), p->fps_den, NULL)
                              : 24U;
    if (fps_approx == 0U) {
        fps_approx = 24U;
    }
    uint32_t total_secs = craw_udivmod32(written, fps_approx, NULL);
    uint32_t secs       = 0U;
    uint32_t mins       = craw_udivmod32(total_secs, 60U, &secs);

    size_t pos = 0U;
    pos = craw_append_str(out_buf, buf_cap, pos, "cRAW ");
    pos = craw_append_str(out_buf, buf_cap, pos, label);
    pos = craw_append_str(out_buf, buf_cap, pos, " | ");
    pos = craw_append_str(out_buf, buf_cap, pos, st_str);
    pos = craw_append_str(out_buf, buf_cap, pos, " ");
    pos = craw_append_u32_pad(out_buf, buf_cap, pos, mins, 2U);
    pos = craw_append_str(out_buf, buf_cap, pos, ":");
    pos = craw_append_u32_pad(out_buf, buf_cap, pos, secs, 2U);
    pos = craw_append_str(out_buf, buf_cap, pos, " (");
    pos = craw_append_u32_pad(out_buf, buf_cap, pos, written, 1U);
    pos = craw_append_str(out_buf, buf_cap, pos, "f) | DROP:");
    pos = craw_append_u32_pad(out_buf, buf_cap, pos, dropped, 1U);
    return pos;
}

size_t a7r3_menu_format_osd_status(const A7R3CrawRecorder *rec, char *out_buf, size_t buf_cap) {
    if (!rec) {
        if (out_buf && buf_cap > 0U) out_buf[0] = '\0';
        return 0U;
    }
    return a7r3_craw_format_ctrl_osd_status(&rec->ctrl, out_buf, buf_cap);
}

/* ============================================================================
 * Internal Hardware Setup, Salvage Patch & Audio Ring Drain
 * ============================================================================ */

static void program_camrdc_window(A7R3CrawRecorder *rec, const A7R3CrawPresetDesc *p) {
    if (!rec->ops.mmio_write32) {
        return;
    }
    const uint32_t base = (uint32_t)A7R3_MMIO_CAMRDC_DFE0;
    rec->ops.mmio_write32(rec->ops.user_ctx, base + A7R3_CAMRDC_REG_ENC_MODE, A7R3_CRAW_ENC_TYPE);
    rec->ops.mmio_write32(rec->ops.user_ctx, base + A7R3_CAMRDC_REG_IN_SIZE,
                          ((uint32_t)p->sensor_h << 16) | (uint32_t)p->sensor_w);
    rec->ops.mmio_write32(rec->ops.user_ctx, base + A7R3_CAMRDC_REG_HCROP,
                          ((uint32_t)p->rcut_px << 16) | (uint32_t)p->lcut_px);
    rec->ops.mmio_write32(rec->ops.user_ctx, base + A7R3_CAMRDC_REG_OUT_SIZE,
                          ((uint32_t)p->out_h << 16) | (uint32_t)p->out_w);
    rec->ops.mmio_write32(rec->ops.user_ctx, base + A7R3_CAMRDC_REG_STRIDE, (uint32_t)p->out_w);
}

static void patch_clip_headers(A7R3CrawRecorder *rec) {
    const A7R3CrawPresetDesc *preset = a7r3_craw_get_preset((A7R3CrawPresetId)rec->ctrl.preset_id);
    if (!rec->ops.file_pwrite_header || !preset) {
        return;
    }
    if (rec->craw_fd >= 0) {
        A7R3ClipCameraMeta eff_meta = rec->cam_meta;
        eff_meta.record_wav_sync    = (rec->wav_fd >= 0) &&
                                      (CRAW_LOAD_ACQ(&rec->ctrl.wav_data_bytes) >= A7R3_AUDIO_BLOCK_ALIGN);
        build_craw_header_page(&rec->hdr_page, preset, &eff_meta,
                               CRAW_LOAD_ACQ(&rec->ctrl.written_frames));
        (void)rec->ops.file_pwrite_header(rec->ops.user_ctx, rec->craw_fd, 0U,
                                          &rec->hdr_page, A7R3_CRAW_HEADER_BYTES);
    }
    if (rec->wav_fd >= 0) {
        A7R3WavHeader44 wh;
        build_wav_header_44(&wh, CRAW_LOAD_ACQ(&rec->ctrl.wav_data_bytes));
        (void)rec->ops.file_pwrite_header(rec->ops.user_ctx, rec->wav_fd, 0U,
                                          &wh, sizeof(wh));
    }
}

static void cleanup_open_resources(A7R3CrawRecorder *rec) {
    if (rec->craw_fd >= 0) {
        rec->ops.file_close(rec->ops.user_ctx, rec->craw_fd);
        rec->craw_fd = -1;
    }
    if (rec->wav_fd >= 0) {
        rec->ops.file_close(rec->ops.user_ctx, rec->wav_fd);
        rec->wav_fd = -1;
    }
    if (rec->ring_alloc_bytes != 0U || rec->ctrl.ring_phys_base != 0U || rec->ring_cpu_base != NULL) {
        rec->ops.free_ring_uc(rec->ops.user_ctx, rec->ctrl.ring_phys_base,
                              rec->ring_cpu_base, rec->ring_alloc_bytes);
        rec->ctrl.ring_phys_base = 0U;
        rec->ring_cpu_base       = NULL;
        rec->ring_alloc_bytes    = 0U;
    }
}

/* Emergency circuit breaker: halts DMA, salvages already-written frames by patching
 * headers before closing files, frees Dmm 0x02B4, and enters A7R3_REC_ERROR cleanly. */
static void emergency_salvage_and_abort(A7R3CrawRecorder *rec) {
    uint32_t errs = CRAW_LOAD_ACQ(&rec->ctrl.io_error_count) + 1U;
    CRAW_STORE_REL(&rec->ctrl.io_error_count, errs);

    if (rec->ops.camaif_mask_irq) {
        rec->ops.camaif_mask_irq(rec->ops.user_ctx, A7R3_DFE_IRQ_PORT5_RDCW0);
    }
    rec->ops.camaif_stop(rec->ops.user_ctx);

    if (CRAW_LOAD_ACQ(&rec->ctrl.written_frames) > 0U ||
        CRAW_LOAD_ACQ(&rec->ctrl.wav_data_bytes) > 0U) {
        patch_clip_headers(rec);
    }
    cleanup_open_resources(rec);
    CRAW_STORE_REL(&rec->ctrl.state, (uint32_t)A7R3_REC_ERROR);
}

static A7R3Status drain_lpcm_ring(A7R3CrawRecorder *rec) {
    if (rec->wav_fd < 0 || !rec->lpcm_cpu_base || !rec->ops.file_write_stream ||
        rec->ctrl.lpcm_ring_bytes == 0U) {
        return A7R3_OK;
    }

    const uint32_t ring_sz = rec->ctrl.lpcm_ring_bytes & ~(A7R3_AUDIO_BLOCK_ALIGN - 1U);
    if (ring_sz < A7R3_AUDIO_BLOCK_ALIGN) {
        return A7R3_OK;
    }
    uint32_t wp = 0U, rp = 0U;
    (void)craw_udivmod32(CRAW_LOAD_ACQ(&rec->ctrl.lpcm_write_off), ring_sz, &wp);
    (void)craw_udivmod32(CRAW_LOAD_ACQ(&rec->ctrl.lpcm_read_off),  ring_sz, &rp);
    wp &= ~(A7R3_AUDIO_BLOCK_ALIGN - 1U);
    rp &= ~(A7R3_AUDIO_BLOCK_ALIGN - 1U);

    if (wp == rp) {
        return A7R3_OK;
    }
    uint32_t cur_wav = CRAW_LOAD_ACQ(&rec->ctrl.wav_data_bytes);
    const uint32_t kMaxWavBytes = 0xFFFF0000UL;
    if (cur_wav >= kMaxWavBytes) {
        CRAW_STORE_REL(&rec->ctrl.lpcm_read_off, wp);
        return A7R3_OK;
    }
    uint32_t max_add = (kMaxWavBytes - cur_wav) & ~(A7R3_AUDIO_BLOCK_ALIGN - 1U);

    if (wp > rp) {
        uint32_t chunk = wp - rp;
        if (chunk > max_add) chunk = max_add;
        if (chunk > 0U) {
            int32_t nw = rec->ops.file_write_stream(rec->ops.user_ctx, rec->wav_fd,
                                                    rec->lpcm_cpu_base + rp, chunk);
            if (nw != (int32_t)chunk) {
                return A7R3_ERR_IO_WRITE;
            }
        }
        CRAW_STORE_REL(&rec->ctrl.wav_data_bytes, cur_wav + chunk);
    } else {
        /* Circular LPCM buffer wrapped around end -> 2 contiguous sub-writes */
        uint32_t tail_bytes = ring_sz - rp;
        uint32_t w1         = (tail_bytes > max_add) ? max_add : tail_bytes;
        if (w1 > 0U) {
            int32_t nw1 = rec->ops.file_write_stream(rec->ops.user_ctx, rec->wav_fd,
                                                     rec->lpcm_cpu_base + rp, w1);
            if (nw1 != (int32_t)w1) {
                return A7R3_ERR_IO_WRITE;
            }
            CRAW_STORE_REL(&rec->ctrl.lpcm_read_off, ((rp + w1) >= ring_sz) ? 0U : (rp + w1));
            CRAW_STORE_REL(&rec->ctrl.wav_data_bytes, cur_wav + w1);
        }
        uint32_t rem_add = max_add - w1;
        uint32_t w2      = (wp > rem_add) ? rem_add : wp;
        if (w2 > 0U) {
            int32_t nw2 = rec->ops.file_write_stream(rec->ops.user_ctx, rec->wav_fd,
                                                     rec->lpcm_cpu_base, w2);
            if (nw2 != (int32_t)w2) {
                return A7R3_ERR_IO_WRITE;
            }
            CRAW_STORE_REL(&rec->ctrl.wav_data_bytes, cur_wav + w1 + w2);
        }
    }

    CRAW_STORE_REL(&rec->ctrl.lpcm_read_off, wp);
    return A7R3_OK;
}

/* ============================================================================
 * Recorder Start / Interrupts / Batch Consumer / Stop Lifecycle
 * ============================================================================ */

A7R3Status a7r3_craw_on_rec_start(A7R3CrawRecorder *rec, const A7R3ClipCameraMeta *meta) {
    if (!rec) {
        return A7R3_ERR_INVALID_ARG;
    }
    if (CRAW_LOAD_ACQ(&rec->ctrl.state) != (uint32_t)A7R3_REC_ARMED) {
        return A7R3_ERR_BAD_STATE;
    }

    const A7R3CrawPresetDesc *preset = a7r3_craw_get_preset((A7R3CrawPresetId)rec->ctrl.preset_id);
    if (!preset || (preset->frame_bytes & (A7R3_PAGE_ALIGN_BYTES - 1U)) != 0U) {
        return A7R3_ERR_ALIGNMENT;
    }

    CRAW_STORE_REL(&rec->ctrl.state, (uint32_t)A7R3_REC_STARTING);

    if (meta) {
        rec->cam_meta = *meta;
    }

    /* 1. Allocate 4KB-aligned uncached ring buffer from DmmMemPool 0x02B4 with
     *    automatic graceful step-down (64 -> 32 -> 16 frames) for 242 MiB DDR1 :uc! */
    uint32_t try_frames = (rec->preferred_ring_frames >= A7R3_CRAW_RING_FRAMES_MIN &&
                           rec->preferred_ring_frames <= A7R3_CRAW_RING_FRAMES_MAX &&
                           (rec->preferred_ring_frames & (rec->preferred_ring_frames - 1U)) == 0U &&
                           (rec->preferred_ring_frames % A7R3_CRAW_BATCH_FRAMES) == 0U)
                              ? rec->preferred_ring_frames
                              : A7R3_CRAW_RING_FRAMES_DEFAULT;
    uint32_t phys       = 0U;
    void    *cpu_ptr    = NULL;
    uint32_t ring_bytes = 0U;

    while (try_frames >= A7R3_CRAW_RING_FRAMES_MIN) {
        ring_bytes = preset->frame_bytes * try_frames;
        cpu_ptr    = NULL;
        phys       = rec->ops.alloc_ring_uc(rec->ops.user_ctx, A7R3_DMM_RAW_POOL_ID,
                                            ring_bytes, A7R3_PAGE_ALIGN_BYTES, &cpu_ptr);
        if (phys != 0U && cpu_ptr != NULL &&
            phys <= (0xFFFFFFFFUL - ring_bytes) &&
            (phys & (A7R3_PAGE_ALIGN_BYTES - 1U)) == 0U &&
            (((uintptr_t)cpu_ptr) & (A7R3_PAGE_ALIGN_BYTES - 1U)) == 0U) {
            break;
        }
        if (phys != 0U || cpu_ptr != NULL) {
            rec->ops.free_ring_uc(rec->ops.user_ctx, phys, cpu_ptr, ring_bytes);
            phys    = 0U;
            cpu_ptr = NULL;
        }
        try_frames >>= 1U;
    }

    if (phys == 0U || !cpu_ptr) {
        CRAW_STORE_REL(&rec->ctrl.state, (uint32_t)A7R3_REC_ERROR);
        return A7R3_ERR_NO_MEM;
    }

    rec->ctrl.ring_phys_base  = phys;
    rec->ctrl.frame_bytes     = preset->frame_bytes;
    rec->ctrl.ring_frames     = try_frames;
    rec->ctrl.safe_max_frames = craw_udivmod32(
        (uint32_t)(A7R3_SAFE_MAX_CLIP_BYTES - A7R3_CRAW_HEADER_BYTES),
        preset->frame_bytes, NULL);
    rec->ring_cpu_base        = (uint8_t *)cpu_ptr;
    rec->ring_alloc_bytes     = ring_bytes;

    /* 2. Open MOVxxxxx.CRAW and write 4096-byte sector-aligned A7R3CRAW header */
    const uint32_t next_clip = (rec->ctrl.clip_index >= 99999U) ? 1U : (rec->ctrl.clip_index + 1U);
    build_clip_paths(rec, next_clip);

    rec->craw_fd = rec->ops.file_open_write(rec->ops.user_ctx, rec->craw_path);
    if (rec->craw_fd < 0) {
        cleanup_open_resources(rec);
        CRAW_STORE_REL(&rec->ctrl.state, (uint32_t)A7R3_REC_ERROR);
        return A7R3_ERR_IO_OPEN;
    }

    const uint32_t lpcm_sz = rec->ctrl.lpcm_ring_bytes & ~(A7R3_AUDIO_BLOCK_ALIGN - 1U);
    const bool want_wav    = rec->cam_meta.record_wav_sync &&
                             (rec->lpcm_cpu_base != NULL) &&
                             (rec->ops.file_write_stream != NULL) &&
                             (lpcm_sz >= A7R3_AUDIO_BLOCK_ALIGN);
    A7R3ClipCameraMeta eff_meta = rec->cam_meta;
    eff_meta.record_wav_sync    = want_wav;

    build_craw_header_page(&rec->hdr_page, preset, &eff_meta, 0U);
    if (rec->ops.file_write_direct(rec->ops.user_ctx, rec->craw_fd,
                                   &rec->hdr_page, A7R3_CRAW_HEADER_BYTES) !=
        (int32_t)A7R3_CRAW_HEADER_BYTES) {
        cleanup_open_resources(rec);
        CRAW_STORE_REL(&rec->ctrl.state, (uint32_t)A7R3_REC_ERROR);
        return A7R3_ERR_IO_WRITE;
    }

    /* 3. Optionally open companion MOVxxxxx.WAV and write initial 44-byte RIFF header */
    if (want_wav) {
        rec->wav_fd = rec->ops.file_open_write(rec->ops.user_ctx, rec->wav_path);
        if (rec->wav_fd < 0) {
            cleanup_open_resources(rec);
            CRAW_STORE_REL(&rec->ctrl.state, (uint32_t)A7R3_REC_ERROR);
            return A7R3_ERR_IO_OPEN;
        }
        A7R3WavHeader44 wh;
        build_wav_header_44(&wh, 0U);
        if (rec->ops.file_write_stream(rec->ops.user_ctx, rec->wav_fd, &wh, sizeof(wh)) !=
            (int32_t)sizeof(wh)) {
            cleanup_open_resources(rec);
            CRAW_STORE_REL(&rec->ctrl.state, (uint32_t)A7R3_REC_ERROR);
            return A7R3_ERR_IO_WRITE;
        }
        /* Synchronize LPCM read pointer to current live write pointer at frame 0 */
        uint32_t cur_wp = 0U;
        (void)craw_udivmod32(CRAW_LOAD_ACQ(&rec->ctrl.lpcm_write_off), lpcm_sz, &cur_wp);
        CRAW_STORE_REL(&rec->ctrl.lpcm_read_off, cur_wp & ~(A7R3_AUDIO_BLOCK_ALIGN - 1U));
    }

    /* 4. Reset SPSC ring sequence counters */
    CRAW_STORE_REL(&rec->ctrl.write_seq,        0U);
    CRAW_STORE_REL(&rec->ctrl.read_seq,         0U);
    CRAW_STORE_REL(&rec->ctrl.written_frames,   0U);
    CRAW_STORE_REL(&rec->ctrl.dropped_frames,   0U);
    CRAW_STORE_REL(&rec->ctrl.wav_data_bytes,   0U);
    CRAW_STORE_REL(&rec->ctrl.auto_stopped_max, 0U);
    rec->ctrl.clip_index = next_clip;

    /* 5. Configure CamRdc crop & encType=2, setup 3D ring DMA, and kick CamAif */
    program_camrdc_window(rec, preset);

    if (rec->ops.camaif_setup_ring(rec->ops.user_ctx, preset->drive_mode,
                                   rec->ctrl.ring_phys_base, preset->frame_bytes,
                                   rec->ctrl.ring_frames, A7R3_CAMAIF_OUTER_REPEAT_INF) != 0) {
        cleanup_open_resources(rec);
        CRAW_STORE_REL(&rec->ctrl.state, (uint32_t)A7R3_REC_ERROR);
        return A7R3_ERR_HW_START;
    }

    CRAW_STORE_REL(&rec->ctrl.state, (uint32_t)A7R3_REC_RUNNING);
    if (rec->ops.camaif_enable_irq) {
        rec->ops.camaif_enable_irq(rec->ops.user_ctx, A7R3_DFE_IRQ_PORT5_RDCW0);
    }
    if (rec->ops.camaif_start(rec->ops.user_ctx) != 0) {
        if (rec->ops.camaif_mask_irq) {
            rec->ops.camaif_mask_irq(rec->ops.user_ctx, A7R3_DFE_IRQ_PORT5_RDCW0);
        }
        cleanup_open_resources(rec);
        CRAW_STORE_REL(&rec->ctrl.state, (uint32_t)A7R3_REC_ERROR);
        return A7R3_ERR_HW_START;
    }

    return A7R3_OK;
}

void a7r3_craw_isr_frame_done(A7R3CrawRecorder *rec) {
    if (!rec) {
        return;
    }
    uint32_t hb = CRAW_LOAD_ACQ(&rec->ctrl.isr_heartbeat);
    CRAW_STORE_REL(&rec->ctrl.isr_heartbeat, hb + 1U);
    if (CRAW_LOAD_ACQ(&rec->ctrl.state) != (uint32_t)A7R3_REC_RUNNING) {
        return;
    }
    uint32_t w = CRAW_LOAD_ACQ(&rec->ctrl.write_seq);
    CRAW_STORE_REL(&rec->ctrl.write_seq, w + 1U);
}

void a7r3_craw_isr_audio_wp(A7R3CrawRecorder *rec, uint32_t new_lpcm_write_off) {
    if (!rec) {
        return;
    }
    const uint32_t ring_sz = rec->ctrl.lpcm_ring_bytes & ~(A7R3_AUDIO_BLOCK_ALIGN - 1U);
    if (ring_sz < A7R3_AUDIO_BLOCK_ALIGN) {
        return;
    }
    uint32_t wrapped = 0U;
    (void)craw_udivmod32(new_lpcm_write_off, ring_sz, &wrapped);
    uint32_t aligned = wrapped & ~(A7R3_AUDIO_BLOCK_ALIGN - 1U);
    CRAW_STORE_REL(&rec->ctrl.lpcm_write_off, aligned);
}

static A7R3Status craw_flush_batches_inner(A7R3CrawRecorder *rec,
                                           uint32_t st,
                                           uint32_t *out_flushed_frames) {
    if (out_flushed_frames) {
        *out_flushed_frames = 0U;
    }
    const uint32_t ring_n    = rec->ctrl.ring_frames;
    const uint32_t ring_mask = ring_n - 1U;
    const uint32_t fbytes    = rec->ctrl.frame_bytes;
    if (ring_n < A7R3_CRAW_RING_FRAMES_MIN || ring_n > A7R3_CRAW_RING_FRAMES_MAX ||
        (ring_n & ring_mask) != 0U || fbytes == 0U || !rec->ring_cpu_base) {
        return A7R3_ERR_BAD_STATE;
    }
    const uint32_t batch_n   = A7R3_CRAW_BATCH_FRAMES;
    const uint32_t batch_sz  = fbytes * batch_n;
    const uint32_t max_f     = rec->ctrl.safe_max_frames;

    uint32_t flushed_total = 0U;
    uint32_t w = CRAW_LOAD_ACQ(&rec->ctrl.write_seq);
    uint32_t r = CRAW_LOAD_ACQ(&rec->ctrl.read_seq);

    /*
     * Ring-overflow guard: if an extreme SD card stall caused autonomous 3D DMA
     * to lap `r` ((w - r) > ring_n), skip forward in 8-frame multiples so `r`
     * stays 8-frame batch aligned (preserving zero wrap-split!) and count drops.
     */
    if ((w - r) > ring_n) {
        uint32_t excess  = (w - r) - (ring_n - batch_n);
        uint32_t skip_b  = (excess >> 3U) + (((excess & 7U) != 0U) ? 1U : 0U);
        uint32_t skipped = skip_b << 3U;
        r += skipped;
        CRAW_STORE_REL(&rec->ctrl.read_seq, r);
        uint32_t drops = CRAW_LOAD_ACQ(&rec->ctrl.dropped_frames) + skipped;
        CRAW_STORE_REL(&rec->ctrl.dropped_frames, drops);
    }

    while ((w - r) >= batch_n) {
        /* 3.75 GiB safe clip ceiling guard (prevents 32-bit RIFF/FAT32 overflow) */
        uint32_t cur_wf = CRAW_LOAD_ACQ(&rec->ctrl.written_frames);
        if (max_f > 0U && (cur_wf + batch_n) > max_f) {
            if (st == (uint32_t)A7R3_REC_RUNNING) {
                (void)drain_lpcm_ring(rec);
                if (out_flushed_frames) {
                    *out_flushed_frames = flushed_total;
                }
                return A7R3_ERR_CLIP_LIMIT;
            }
            break;
        }

        uint32_t slot = r & ring_mask;
        const uint8_t *src = rec->ring_cpu_base + ((size_t)slot * (size_t)fbytes);
        int32_t nw = rec->ops.file_write_direct(rec->ops.user_ctx, rec->craw_fd, src, batch_sz);
        if (nw != (int32_t)batch_sz) {
            if (st == (uint32_t)A7R3_REC_RUNNING) {
                emergency_salvage_and_abort(rec);
            }
            return A7R3_ERR_IO_WRITE;
        }
        r += batch_n;
        flushed_total += batch_n;
        CRAW_STORE_REL(&rec->ctrl.read_seq, r);
        CRAW_STORE_REL(&rec->ctrl.written_frames, cur_wf + batch_n);

        w = CRAW_LOAD_ACQ(&rec->ctrl.write_seq);
        if ((w - r) > ring_n) {
            break;
        }
    }

    A7R3Status ast = drain_lpcm_ring(rec);
    if (ast != A7R3_OK && st == (uint32_t)A7R3_REC_RUNNING) {
        emergency_salvage_and_abort(rec);
        return ast;
    }
    if (out_flushed_frames) {
        *out_flushed_frames = flushed_total;
    }
    return ast;
}

A7R3Status a7r3_craw_writer_step(A7R3CrawRecorder *rec, uint32_t *out_flushed_frames) {
    if (out_flushed_frames) {
        *out_flushed_frames = 0U;
    }
    if (!rec) {
        return A7R3_ERR_INVALID_ARG;
    }
    uint32_t st = CRAW_LOAD_ACQ(&rec->ctrl.state);
    if (st != (uint32_t)A7R3_REC_RUNNING && st != (uint32_t)A7R3_REC_STOPPING) {
        return A7R3_ERR_BAD_STATE;
    }
    A7R3Status rc = craw_flush_batches_inner(rec, st, out_flushed_frames);
    if (rc == A7R3_ERR_CLIP_LIMIT && st == (uint32_t)A7R3_REC_RUNNING) {
        CRAW_STORE_REL(&rec->ctrl.auto_stopped_max, 1U);
        (void)a7r3_craw_on_rec_stop(rec);
    }
    return rc;
}

A7R3Status a7r3_craw_on_rec_stop(A7R3CrawRecorder *rec) {
    if (!rec) {
        return A7R3_ERR_INVALID_ARG;
    }
    if (CRAW_LOAD_ACQ(&rec->ctrl.state) != (uint32_t)A7R3_REC_RUNNING) {
        return A7R3_ERR_BAD_STATE;
    }

    /* 1. Transition to STOPPING, mask Port 5 IRQ (0x0F), and halt CamAif sub-DMA */
    CRAW_STORE_REL(&rec->ctrl.state, (uint32_t)A7R3_REC_STOPPING);
    if (rec->ops.camaif_mask_irq) {
        rec->ops.camaif_mask_irq(rec->ops.user_ctx, A7R3_DFE_IRQ_PORT5_RDCW0);
    }
    rec->ops.camaif_stop(rec->ops.user_ctx);

    /* 2. Flush any complete 8-frame batches first (via non-recursive inner helper -> 100% DAG!) */
    A7R3Status st = craw_flush_batches_inner(rec, (uint32_t)A7R3_REC_STOPPING, NULL);
    if (st != A7R3_OK) {
        CRAW_STORE_REL(&rec->ctrl.io_error_count, CRAW_LOAD_ACQ(&rec->ctrl.io_error_count) + 1U);
        patch_clip_headers(rec);
        cleanup_open_resources(rec);
        CRAW_STORE_REL(&rec->ctrl.state, (uint32_t)A7R3_REC_ERROR);
        return st;
    }

    /* 3. Drain remaining 1..7 tail frames in strict chronological order */
    uint32_t w   = CRAW_LOAD_ACQ(&rec->ctrl.write_seq);
    uint32_t r   = CRAW_LOAD_ACQ(&rec->ctrl.read_seq);
    uint32_t rem = w - r;
    if (rem > rec->ctrl.ring_frames) {
        /* Advance `r` past overwritten slots so tail frames stay strictly chronological! */
        uint32_t drop = rem - rec->ctrl.ring_frames;
        r += drop;
        CRAW_STORE_REL(&rec->ctrl.read_seq, r);
        CRAW_STORE_REL(&rec->ctrl.dropped_frames,
                       CRAW_LOAD_ACQ(&rec->ctrl.dropped_frames) + drop);
        rem = rec->ctrl.ring_frames;
    }
    uint32_t cur_wf = CRAW_LOAD_ACQ(&rec->ctrl.written_frames);
    if (rec->ctrl.safe_max_frames > 0U && (cur_wf + rem) > rec->ctrl.safe_max_frames) {
        rem = (rec->ctrl.safe_max_frames > cur_wf) ? (rec->ctrl.safe_max_frames - cur_wf) : 0U;
    }

    if (rem > 0U) {
        const uint32_t ring_n      = rec->ctrl.ring_frames;
        const uint32_t ring_mask   = ring_n - 1U;
        const uint32_t fbytes      = rec->ctrl.frame_bytes;
        uint32_t       slot        = r & ring_mask;
        uint32_t       first_n     = (slot + rem <= ring_n) ? rem : (ring_n - slot);
        uint32_t       first_bytes = first_n * fbytes;

        if (rec->ops.file_write_direct(rec->ops.user_ctx, rec->craw_fd,
                                       rec->ring_cpu_base + ((size_t)slot * (size_t)fbytes),
                                       first_bytes) != (int32_t)first_bytes) {
            CRAW_STORE_REL(&rec->ctrl.io_error_count, CRAW_LOAD_ACQ(&rec->ctrl.io_error_count) + 1U);
            patch_clip_headers(rec);
            cleanup_open_resources(rec);
            CRAW_STORE_REL(&rec->ctrl.state, (uint32_t)A7R3_REC_ERROR);
            return A7R3_ERR_IO_WRITE;
        }
        r += first_n;
        CRAW_STORE_REL(&rec->ctrl.written_frames, cur_wf + first_n);
        CRAW_STORE_REL(&rec->ctrl.read_seq, r);

        if (rem > first_n) {
            uint32_t wrap_n     = rem - first_n;
            uint32_t wrap_bytes = wrap_n * fbytes;
            if (rec->ops.file_write_direct(rec->ops.user_ctx, rec->craw_fd,
                                           rec->ring_cpu_base, wrap_bytes) != (int32_t)wrap_bytes) {
                CRAW_STORE_REL(&rec->ctrl.io_error_count, CRAW_LOAD_ACQ(&rec->ctrl.io_error_count) + 1U);
                patch_clip_headers(rec);
                cleanup_open_resources(rec);
                CRAW_STORE_REL(&rec->ctrl.state, (uint32_t)A7R3_REC_ERROR);
                return A7R3_ERR_IO_WRITE;
            }
            r += wrap_n;
            CRAW_STORE_REL(&rec->ctrl.written_frames, cur_wf + rem);
            CRAW_STORE_REL(&rec->ctrl.read_seq, r);
        }
    }

    /* 4. Drain final LPCM audio bytes */
    st = drain_lpcm_ring(rec);
    if (st != A7R3_OK) {
        CRAW_STORE_REL(&rec->ctrl.io_error_count, CRAW_LOAD_ACQ(&rec->ctrl.io_error_count) + 1U);
        patch_clip_headers(rec);
        cleanup_open_resources(rec);
        CRAW_STORE_REL(&rec->ctrl.state, (uint32_t)A7R3_REC_ERROR);
        return st;
    }

    /* 5. Patch final total_frames into MOVxxxxx.CRAW header & RIFF sizes into MOVxxxxx.WAV */
    patch_clip_headers(rec);

    /* 6. Close files, release Dmm 0x02B4 ring back to pool, and return to ARMED standby */
    cleanup_open_resources(rec);
    CRAW_STORE_REL(&rec->ctrl.state, (uint32_t)A7R3_REC_ARMED);
    return A7R3_OK;
}
