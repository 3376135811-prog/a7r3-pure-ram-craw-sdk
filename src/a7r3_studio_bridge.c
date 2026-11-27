/*
 * a7r3_studio_bridge.c — Native C11 Backend Bridge for A7R3 Virtual Camera Studio
 *
 * Connects the freestanding in-camera recorder engine (`src/a7r3_craw_recorder.c`) to:
 *   1. Real Sony compressed `.ARW` (`encType=2`) loading & calibrated sRGB LiveView rendering
 *   2. Zero-firmware fallback procedural scene encoder (packs genuine 32B ARW2 cRAW blocks!)
 *   3. Real-time hardware tick simulator with configurable SD card speed throttling (V90/V60/Slow)
 *   4. JSON/struct telemetry snapshot of all 64 DDR1 ring slots & CamRdc MMIO registers
 *
 * License: MIT License (100% Clean-Room)
 */

#define _POSIX_C_SOURCE 200809L

#include <fcntl.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "../include/a7r3_craw_recorder.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ============================================================================
 * Studio Context & Exported Telemetry Snapshot Struct (ctypes ABI)
 * ============================================================================ */

typedef struct A7R3StudioTelemetry {
    uint32_t state;                /* A7R3RecState (0=IDLE,1=ARMED,3=RUNNING...) */
    uint32_t preset_id;            /* 0..3 */
    uint32_t drive_mode;           /* 0x17 / 0x18 / 0x00 */
    uint32_t out_w;
    uint32_t out_h;
    uint32_t fps_num;
    uint32_t fps_den;
    uint32_t ring_frames;          /* 64 or 32 */
    uint32_t write_seq;
    uint32_t read_seq;
    uint32_t ring_occupancy;       /* write_seq - read_seq */
    uint32_t written_frames;
    uint32_t dropped_frames;
    uint32_t wav_samples;
    uint32_t clip_index;
    uint32_t adma2_calls;
    uint32_t align_errors;
    double   stream_rate_mb_s;     /* Required RAW + WAV MB/s */
    double   sd_speed_mb_s;        /* Configured virtual SD write limit MB/s */
    double   audio_peak_l_db;      /* Live L channel dBFS (-60..0) */
    double   audio_peak_r_db;      /* Live R channel dBFS (-60..0) */
    double   pan_norm_x;           /* Current EVF crop X center (0..1) */
    double   pan_norm_y;           /* Current EVF crop Y center (0..1) */
    double   crop_norm_w;          /* Crop width / donor width */
    double   crop_norm_h;          /* Crop height / donor height */

    /* Shadow CamRdc MMIO registers @ 0xFC098000 */
    uint32_t reg_enc_mode;
    uint32_t reg_in_size;
    uint32_t reg_hcrop;
    uint32_t reg_out_size;
    uint32_t reg_stride;

    /* Per-slot status for 64 ring cells: 0=free, 1=DMA_dirty(unread), 2=just_flushed, 3=write_head */
    uint8_t  slot_states[64];
    char     osd_line[96];
    char     last_craw_path[256];
    char     last_wav_path[256];
    char     scene_name[128];
} A7R3StudioTelemetry;

typedef struct StudioContext {
    A7R3CrawRecorder   rec;
    A7R3PlatformOps    ops;

    /* Simulated hardware registers & DMA buffers */
    uint32_t           reg_enc_mode;
    uint32_t           reg_in_size;
    uint32_t           reg_hcrop;
    uint32_t           reg_out_size;
    uint32_t           reg_stride;

    uint8_t           *ring_va;
    uint32_t           hw_dma_seq;
    bool               dma_running;
    bool               irq_enabled;

    uint8_t           *lpcm_ring;
    uint32_t           lpcm_ring_bytes;
    uint32_t           lpcm_hw_wp;
    uint64_t           audio_sample_cursor;
    double             last_peak_l_db;
    double             last_peak_r_db;

    /* Virtual SD bandwidth token bucket */
    double             sd_speed_mb_s;
    double             sd_credit_bytes;
    uint32_t           adma2_calls;
    uint32_t           align_errors;
    uint32_t           last_flushed_slot_mask_lo;
    uint32_t           last_flushed_slot_mask_hi;

    /* Loaded donor ARW or procedural scene (`encType=2` strip + BMP preview) */
    uint32_t           scene_w;
    uint32_t           scene_h;
    uint8_t           *scene_arw2_strip;
    A7R3ClipCameraMeta scene_meta;
    char               scene_name[128];

    uint8_t           *preview_bmp;
    size_t             preview_bmp_size;

    uint64_t           live_tick_count;
    double             audio_accum_samples;
    char               last_craw_path[256];
    char               last_wav_path[256];
} StudioContext;

static StudioContext g_studio;
static bool g_initialized = false;

/* ============================================================================
 * HAL Callbacks Bound to `src/a7r3_craw_recorder.c`
 * ============================================================================ */

static uint32_t studio_alloc_ring(void *ctx, uint16_t pool_id, uint32_t bytes,
                                  uint32_t align, void **out_cpu_ptr) {
    StudioContext *st = (StudioContext *)ctx;
    (void)pool_id;
    void *mem = NULL;
    if (posix_memalign(&mem, (size_t)align, (size_t)bytes) != 0 || !mem) {
        return 0U;
    }
    memset(mem, 0, (size_t)bytes);
    *out_cpu_ptr = mem;
    st->ring_va  = (uint8_t *)mem;
    return (uint32_t)A7R3_DDR1_UC_PA_BASE;
}

static void studio_free_ring(void *ctx, uint32_t pa, void *cpu_ptr, uint32_t bytes) {
    StudioContext *st = (StudioContext *)ctx;
    (void)pa;
    (void)bytes;
    free(cpu_ptr);
    st->ring_va = NULL;
}

static void studio_mmio_w32(void *ctx, uint32_t addr, uint32_t val) {
    StudioContext *st = (StudioContext *)ctx;
    uint32_t off = addr - (uint32_t)A7R3_MMIO_CAMRDC_DFE0;
    switch (off) {
        case A7R3_CAMRDC_REG_ENC_MODE: st->reg_enc_mode = val; break;
        case A7R3_CAMRDC_REG_IN_SIZE:  st->reg_in_size  = val; break;
        case A7R3_CAMRDC_REG_HCROP:    st->reg_hcrop    = val; break;
        case A7R3_CAMRDC_REG_OUT_SIZE: st->reg_out_size = val; break;
        case A7R3_CAMRDC_REG_STRIDE:   st->reg_stride   = val; break;
        default: break;
    }
}

static int studio_camaif_setup(void *ctx, uint8_t drive_mode, uint32_t ring_pa,
                               uint32_t frame_bytes, uint32_t ring_frames,
                               uint16_t outer_repeat) {
    StudioContext *st = (StudioContext *)ctx;
    (void)drive_mode;
    (void)ring_pa;
    (void)frame_bytes;
    (void)outer_repeat;
    if (ring_frames < 2U) {
        return -1;
    }
    st->hw_dma_seq = 0U;
    return 0;
}

static void studio_enable_irq(void *ctx, uint8_t irq) {
    StudioContext *st = (StudioContext *)ctx;
    if (irq == A7R3_DFE_IRQ_PORT5_RDCW0) st->irq_enabled = true;
}

static int studio_camaif_start(void *ctx) {
    StudioContext *st = (StudioContext *)ctx;
    st->dma_running = true;
    return 0;
}

static void studio_camaif_stop(void *ctx) {
    StudioContext *st = (StudioContext *)ctx;
    st->dma_running = false;
}

static void studio_mask_irq(void *ctx, uint8_t irq) {
    StudioContext *st = (StudioContext *)ctx;
    if (irq == A7R3_DFE_IRQ_PORT5_RDCW0) st->irq_enabled = false;
}

static int studio_file_open(void *ctx, const char *path) {
    (void)ctx;
    return open(path, O_CREAT | O_TRUNC | O_WRONLY, 0644);
}

static int32_t studio_file_write_direct(void *ctx, int fd, const void *buf, uint32_t bytes) {
    StudioContext *st = (StudioContext *)ctx;
    if ((((uintptr_t)buf) % 4096U) != 0U || (bytes % 4096U) != 0U) {
        st->align_errors++;
        return -1;
    }
    ssize_t nw = write(fd, buf, (size_t)bytes);
    if (nw == (ssize_t)bytes) {
        st->adma2_calls++;
    }
    return (int32_t)nw;
}

static int32_t studio_file_write_stream(void *ctx, int fd, const void *buf, uint32_t bytes) {
    (void)ctx;
    return (int32_t)write(fd, buf, (size_t)bytes);
}

static int32_t studio_file_pwrite_hdr(void *ctx, int fd, uint32_t off, const void *buf, uint32_t bytes) {
    (void)ctx;
    return (int32_t)pwrite(fd, buf, (size_t)bytes, (off_t)off);
}

static void studio_file_close(void *ctx, int fd) {
    (void)ctx;
    if (fd >= 0) close(fd);
}

/* ============================================================================
 * Sony ARW2 (`encType=2`) Codec & Calibrated ILCE-7RM3 sRGB Demosaic Preview
 * ============================================================================ */

static void build_11_to_14_lut(const uint16_t y_knots[4], uint16_t lut2048[2048]) {
    uint16_t sc[6];
    sc[0] = 0U;
    for (int i = 0; i < 4; ++i) sc[i + 1] = (y_knots[i] >> 2) & 0xFFFU;
    sc[5] = 4095U;

    uint32_t c4096[4096];
    c4096[0] = 0U;
    for (int i = 0; i < 5; ++i) {
        uint32_t step = 1U << i;
        for (uint32_t j = (uint32_t)sc[i] + 1U; j <= (uint32_t)sc[i + 1]; ++j) {
            c4096[j] = c4096[j - 1U] + step;
        }
    }
    for (int v = 0; v < 2048; ++v) {
        uint32_t lin = c4096[v << 1];
        lut2048[v] = (uint16_t)(lin > 16383U ? 16383U : lin);
    }
}

static void decode_arw2_row(const uint8_t *row_src, uint16_t *row_dst,
                            uint32_t width, const uint16_t *lut2048) {
    uint32_t blocks = width >> 5;
    for (uint32_t blk = 0; blk < blocks; ++blk) {
        const uint8_t *b32 = row_src + (blk << 5);
        uint16_t *out32    = row_dst + (blk << 5);
        for (int sub = 0; sub < 2; ++sub) {
            uint64_t lo = 0ULL, hi = 0ULL;
            memcpy(&lo, b32 + (sub << 4), 8U);
            memcpy(&hi, b32 + (sub << 4) + 8, 8U);

            int pmax = (int)(lo & 0x7FFULL);
            int pmin = (int)((lo >> 11) & 0x7FFULL);
            int imax = (int)((lo >> 22) & 0xFULL);
            int imin = (int)((lo >> 26) & 0xFULL);
            int shl  = 0;
            int diff = pmax - pmin;
            while (shl < 4 && (0x80 << shl) <= diff) shl++;

            int bitpos = 30;
            for (int i = 0; i < 16; ++i) {
                int v11;
                if (i == imax)      v11 = pmax;
                else if (i == imin) v11 = pmin;
                else {
                    uint32_t d = 0U;
                    if (bitpos <= 57)                     d = (uint32_t)((lo >> bitpos) & 0x7FULL);
                    else if (bitpos >= 64 && bitpos <= 121) d = (uint32_t)((hi >> (bitpos - 64)) & 0x7FULL);
                    else if (bitpos > 57 && bitpos < 64) {
                        int lb = 64 - bitpos;
                        d = (uint32_t)((lo >> bitpos) | (hi << lb)) & 0x7FU;
                    }
                    bitpos += 7;
                    v11 = pmin + ((int)d << shl);
                    if (v11 < 0)    v11 = 0;
                    if (v11 > 2047) v11 = 2047;
                }
                out32[(i << 1) + sub] = lut2048[v11];
            }
        }
    }
}

/* Pack 32 11-bit Bayer pixels into a genuine 32-byte Sony ARW2 `encType=2` hardware block */
static void encode_arw2_block32(const uint16_t in32_11bit[32], uint8_t out32[32]) {
    for (int sub = 0; sub < 2; ++sub) {
        int pmax = -1, pmin = 4096, imax = 0, imin = 0;
        for (int i = 0; i < 16; ++i) {
            int v = (int)(in32_11bit[(i << 1) + sub] & 0x7FFU);
            if (v > pmax) { pmax = v; imax = i; }
            if (v < pmin) { pmin = v; imin = i; }
        }
        if (imax == imin) {
            imin = (imax == 0) ? 1 : 0;
        }
        int shl = 0, diff = pmax - pmin;
        while (shl < 4 && (0x80 << shl) <= diff) shl++;

        uint64_t lo = ((uint64_t)(pmax & 0x7FF)) |
                      (((uint64_t)(pmin & 0x7FF)) << 11) |
                      (((uint64_t)(imax & 0xF))   << 22) |
                      (((uint64_t)(imin & 0xF))   << 26);
        uint64_t hi = 0ULL;
        int bitpos = 30;
        for (int i = 0; i < 16; ++i) {
            if (i == imax || i == imin) continue;
            int v = (int)(in32_11bit[(i << 1) + sub] & 0x7FFU);
            int d = (v - pmin + (shl > 0 ? (1 << (shl - 1)) : 0)) >> shl;
            if (d < 0)   d = 0;
            if (d > 127) d = 127;
            uint64_t du = (uint64_t)d & 0x7FULL;
            if (bitpos <= 57) {
                lo |= (du << bitpos);
            } else if (bitpos >= 64) {
                hi |= (du << (bitpos - 64));
            } else {
                int lb = 64 - bitpos;
                lo |= (du << bitpos);
                hi |= (du >> lb);
            }
            bitpos += 7;
        }
        memcpy(out32 + (sub << 4),     &lo, 8U);
        memcpy(out32 + (sub << 4) + 8, &hi, 8U);
    }
}

/* Compute exact white-balance-preserving CamRGB -> sRGB 3x3 matrix from ILCE-7RM3 ColorMatrix2 */
static void compute_cam_to_srgb_matrix(double out_m[3][3]) {
    const double cm2[3][3] = {
        {  0.5991, -0.1456, -0.0455 },
        { -0.4764,  1.2485,  0.2533 },
        { -0.0707,  0.1405,  0.6701 }
    };
    const double srgb_to_xyz[3][3] = {
        { 0.4124564, 0.3575761, 0.1804375 },
        { 0.2126729, 0.7151522, 0.0721750 },
        { 0.0193339, 0.1191920, 0.9503041 }
    };
    double srgb_to_cam[3][3];
    for (int r = 0; r < 3; ++r) {
        double rsum = 0.0;
        for (int c = 0; c < 3; ++c) {
            srgb_to_cam[r][c] = cm2[r][0] * srgb_to_xyz[0][c] +
                                cm2[r][1] * srgb_to_xyz[1][c] +
                                cm2[r][2] * srgb_to_xyz[2][c];
            rsum += srgb_to_cam[r][c];
        }
        for (int c = 0; c < 3; ++c) srgb_to_cam[r][c] /= rsum;
    }
    const double (*a)[3] = srgb_to_cam;
    double det = a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1]) -
                 a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0]) +
                 a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
    double inv_det = 1.0 / det;
    out_m[0][0] =  (a[1][1] * a[2][2] - a[1][2] * a[2][1]) * inv_det;
    out_m[0][1] = -(a[0][1] * a[2][2] - a[0][2] * a[2][1]) * inv_det;
    out_m[0][2] =  (a[0][1] * a[1][2] - a[0][2] * a[1][1]) * inv_det;
    out_m[1][0] = -(a[1][0] * a[2][2] - a[1][2] * a[2][0]) * inv_det;
    out_m[1][1] =  (a[0][0] * a[2][2] - a[0][2] * a[2][0]) * inv_det;
    out_m[1][2] = -(a[0][0] * a[1][2] - a[0][2] * a[1][0]) * inv_det;
    out_m[2][0] =  (a[1][0] * a[2][1] - a[1][1] * a[2][0]) * inv_det;
    out_m[2][1] = -(a[0][0] * a[2][1] - a[0][1] * a[2][0]) * inv_det;
    out_m[2][2] =  (a[0][0] * a[1][1] - a[0][1] * a[1][0]) * inv_det;
}

static uint8_t srgb_encode(double v) {
    if (v <= 0.0) return 0U;
    /* Smooth highlight filmic shoulder + standard sRGB transfer */
    v = (v * (1.0 + 0.15 * v)) / (1.0 + 0.55 * v);
    if (v > 1.0) v = 1.0;
    double g = (v <= 0.0031308) ? (12.92 * v) : (1.055 * pow(v, 1.0 / 2.4) - 0.055);
    int iv = (int)lrint(g * 255.0);
    return (uint8_t)(iv < 0 ? 0 : (iv > 255 ? 255 : iv));
}

/* Render a crisp 1/4-scale calibrated 24-bit BMP from `st->scene_arw2_strip` */
static void rebuild_preview_bmp(StudioContext *st) {
    free(st->preview_bmp);
    st->preview_bmp      = NULL;
    st->preview_bmp_size = 0U;

    /* 4x4 Bayer block -> 1 RGB pixel (e.g. 7968x5320 -> 1992x1330, or step=8 -> 996x665) */
    const uint32_t step = (st->scene_w >= 6000U) ? 8U : 4U;
    const uint32_t pw   = st->scene_w / step;
    const uint32_t ph   = st->scene_h / step;
    const uint32_t row_stride = ((pw * 3U) + 3U) & ~3U;
    const size_t bmp_sz = 54U + (size_t)row_stride * (size_t)ph;

    uint8_t *bmp = (uint8_t *)calloc(1U, bmp_sz);
    if (!bmp) return;

    /* Standard BITMAPFILEHEADER (14B) + BITMAPINFOHEADER (40B), top-down (height = -ph) */
    bmp[0] = 'B'; bmp[1] = 'M';
    uint32_t u32;
    u32 = (uint32_t)bmp_sz; memcpy(bmp + 2,  &u32, 4U);
    u32 = 54U;              memcpy(bmp + 10, &u32, 4U);
    u32 = 40U;              memcpy(bmp + 14, &u32, 4U);
    u32 = pw;               memcpy(bmp + 18, &u32, 4U);
    int32_t neg_h = -(int32_t)ph;
    memcpy(bmp + 22, &neg_h, 4U);
    uint16_t planes = 1U, bpp = 24U;
    memcpy(bmp + 26, &planes, 2U);
    memcpy(bmp + 28, &bpp,    2U);

    uint16_t lut2048[2048];
    build_11_to_14_lut(st->scene_meta.y_knots_7010, lut2048);

    double cmat[3][3];
    compute_cam_to_srgb_matrix(cmat);

    const double blk   = (double)st->scene_meta.black_level[0];
    const double scale = 1.85 / fmax(1.0, (double)st->scene_meta.white_level - blk);
    const double wb_r  = (double)st->scene_meta.wb_rggb[0] / fmax(1.0, (double)st->scene_meta.wb_rggb[1]);
    const double wb_b  = (double)st->scene_meta.wb_rggb[3] / fmax(1.0, (double)st->scene_meta.wb_rggb[1]);

    uint16_t *row0 = (uint16_t *)malloc((size_t)st->scene_w * sizeof(uint16_t));
    uint16_t *row1 = (uint16_t *)malloc((size_t)st->scene_w * sizeof(uint16_t));
    if (!row0 || !row1) {
        free(row0); free(row1); free(bmp);
        return;
    }

    for (uint32_t py = 0; py < ph; ++py) {
        uint32_t sy = (py * step) & ~1U;
        decode_arw2_row(st->scene_arw2_strip + (size_t)sy * st->scene_w, row0, st->scene_w, lut2048);
        decode_arw2_row(st->scene_arw2_strip + (size_t)(sy + 1U) * st->scene_w, row1, st->scene_w, lut2048);
        uint8_t *dst = bmp + 54U + (size_t)py * row_stride;

        for (uint32_t px = 0; px < pw; ++px) {
            uint32_t sx = (px * step) & ~1U;
            double r_lin = fmax(0.0, ((double)row0[sx]      - blk) * scale) * wb_r;
            double g_lin = fmax(0.0, (0.5 * ((double)row0[sx + 1U] + (double)row1[sx]) - blk) * scale);
            double b_lin = fmax(0.0, ((double)row1[sx + 1U] - blk) * scale) * wb_b;

            double sr = cmat[0][0] * r_lin + cmat[0][1] * g_lin + cmat[0][2] * b_lin;
            double sg = cmat[1][0] * r_lin + cmat[1][1] * g_lin + cmat[1][2] * b_lin;
            double sb = cmat[2][0] * r_lin + cmat[2][1] * g_lin + cmat[2][2] * b_lin;

            dst[px * 3U + 0U] = srgb_encode(sb);
            dst[px * 3U + 1U] = srgb_encode(sg);
            dst[px * 3U + 2U] = srgb_encode(sr);
        }
    }
    free(row0);
    free(row1);
    st->preview_bmp      = bmp;
    st->preview_bmp_size = bmp_sz;
}

/* Build an out-of-the-box 4032x2278 synthetic scene in real ARW2 `encType=2` format */
static void init_synthetic_arw2_scene(StudioContext *st) {
    free(st->scene_arw2_strip);
    st->scene_w = 4032U;
    st->scene_h = 2278U;
    st->scene_arw2_strip = (uint8_t *)malloc((size_t)st->scene_w * (size_t)st->scene_h);
    if (!st->scene_arw2_strip) {
        st->scene_w = 0U;
        st->scene_h = 0U;
        return;
    }
    a7r3_craw_default_camera_meta(&st->scene_meta);
    /* Neutral 1:1:1 WB for procedural scene */
    st->scene_meta.wb_rggb[0] = 1024;
    st->scene_meta.wb_rggb[1] = 1024;
    st->scene_meta.wb_rggb[2] = 1024;
    st->scene_meta.wb_rggb[3] = 1024;
    snprintf(st->scene_name, sizeof(st->scene_name), "Synthetic Cinema Test Chart (4032x2278 ARW2)");

    uint16_t blk32[32];
    const uint32_t blocks_per_row = st->scene_w >> 5;
    for (uint32_t y = 0; y < st->scene_h; ++y) {
        double ny = (double)y / (double)st->scene_h;
        bool even_y = ((y & 1U) == 0U);
        for (uint32_t b = 0; b < blocks_per_row; ++b) {
            for (uint32_t i = 0; i < 32U; ++i) {
                uint32_t x = (b << 5) + i;
                double nx = (double)x / (double)st->scene_w;
                /* Sunset horizon gradient + glowing bokeh spheres + color bars */
                double r = 0.06 + 0.55 * pow(fmax(0.0, 1.0 - fabs(ny - 0.54) * 2.4), 2.0);
                double g = 0.08 + 0.35 * (1.0 - ny) + 0.25 * exp(-pow((ny - 0.52) * 5.0, 2.0));
                double bl = 0.18 + 0.55 * pow(1.0 - ny, 1.4);

                /* Bokeh lights */
                for (int k = 0; k < 5; ++k) {
                    double cx = 0.20 + 0.15 * k;
                    double cy = 0.38 + 0.06 * sin(k * 1.7);
                    double d2 = pow((nx - cx) * 1.77, 2.0) + pow(ny - cy, 2.0);
                    if (d2 < 0.0045) {
                        r += (k & 1) ? 0.65 : 0.20;
                        g += 0.45;
                        bl += (k & 1) ? 0.15 : 0.70;
                    }
                }
                /* Bottom color chart patches */
                if (ny > 0.74 && ny < 0.88 && nx > 0.22 && nx < 0.78) {
                    int patch = (int)((nx - 0.22) / 0.0933) % 6;
                    r  = (patch == 0 || patch == 3 || patch == 4) ? 0.75 : 0.08;
                    g  = (patch == 1 || patch == 3 || patch == 5) ? 0.75 : 0.08;
                    bl = (patch == 2 || patch == 4 || patch == 5) ? 0.75 : 0.08;
                }

                double ch = even_y ? (((x & 1U) == 0U) ? r : g) : (((x & 1U) == 0U) ? g : bl);
                if (ch > 1.0) ch = 1.0;
                /* Map linear 0..1 into 11-bit companded domain (black=256, max=2040) */
                int v11 = 256 + (int)lrint(sqrt(ch) * 1650.0);
                if (v11 > 2047) v11 = 2047;
                blk32[i] = (uint16_t)v11;
            }
            encode_arw2_block32(blk32, st->scene_arw2_strip + (size_t)y * st->scene_w + (b << 5));
        }
    }
    rebuild_preview_bmp(st);
}

static uint16_t rd16(const uint8_t *p, size_t o) {
    return (uint16_t)p[o] | ((uint16_t)p[o + 1] << 8);
}

static uint32_t rd32(const uint8_t *p, size_t o) {
    return (uint32_t)p[o] | ((uint32_t)p[o + 1] << 8) |
           ((uint32_t)p[o + 2] << 16) | ((uint32_t)p[o + 3] << 24);
}

/* ============================================================================
 * Exported C API for Python `a7r3_virtual_camera_studio.py`
 * ============================================================================ */

int a7r3_studio_init(const char *out_dir) {
    if (!out_dir || out_dir[0] == '\0') {
        return -1;
    }
    if (g_initialized) {
        if (g_studio.rec.ctrl.state == (uint32_t)A7R3_REC_RUNNING) {
            (void)a7r3_craw_on_rec_stop(&g_studio.rec);
        }
        free(g_studio.ring_va);
        free(g_studio.scene_arw2_strip);
        free(g_studio.preview_bmp);
        free(g_studio.lpcm_ring);
    }
    memset(&g_studio, 0, sizeof(g_studio));
    mkdir(out_dir, 0755);

    g_studio.lpcm_ring_bytes = 65536U;
    g_studio.lpcm_ring       = (uint8_t *)calloc(1U, g_studio.lpcm_ring_bytes);
    if (!g_studio.lpcm_ring) {
        return -1;
    }
    g_studio.sd_speed_mb_s   = 250.0; /* Default UHS-II V90 */
    g_studio.last_peak_l_db  = -60.0;
    g_studio.last_peak_r_db  = -60.0;

    g_studio.ops.user_ctx           = &g_studio;
    g_studio.ops.alloc_ring_uc      = studio_alloc_ring;
    g_studio.ops.free_ring_uc       = studio_free_ring;
    g_studio.ops.mmio_write32       = studio_mmio_w32;
    g_studio.ops.camaif_setup_ring  = studio_camaif_setup;
    g_studio.ops.camaif_enable_irq  = studio_enable_irq;
    g_studio.ops.camaif_start       = studio_camaif_start;
    g_studio.ops.camaif_stop        = studio_camaif_stop;
    g_studio.ops.camaif_mask_irq    = studio_mask_irq;
    g_studio.ops.file_open_write    = studio_file_open;
    g_studio.ops.file_write_direct  = studio_file_write_direct;
    g_studio.ops.file_write_stream  = studio_file_write_stream;
    g_studio.ops.file_pwrite_header = studio_file_pwrite_hdr;
    g_studio.ops.file_close         = studio_file_close;

    if (a7r3_craw_recorder_init(&g_studio.rec, &g_studio.ops, out_dir) != A7R3_OK) {
        free(g_studio.lpcm_ring);
        g_studio.lpcm_ring = NULL;
        return -1;
    }
    a7r3_craw_attach_lpcm_ring(&g_studio.rec, 0x19000000UL,
                               g_studio.lpcm_ring, g_studio.lpcm_ring_bytes, 0U);
    a7r3_menu_set_enabled(&g_studio.rec, true);

    init_synthetic_arw2_scene(&g_studio);
    g_initialized = true;
    return 0;
}

int a7r3_studio_load_arw(const char *arw_path) {
    if (!g_initialized || !arw_path) return -1;
    if (g_studio.rec.ctrl.state == (uint32_t)A7R3_REC_STARTING ||
        g_studio.rec.ctrl.state == (uint32_t)A7R3_REC_RUNNING  ||
        g_studio.rec.ctrl.state == (uint32_t)A7R3_REC_STOPPING) {
        return -9; /* Never free/swap scene_arw2_strip while simulated DMA is active! */
    }
    FILE *fp = fopen(arw_path, "rb");
    if (!fp) return -2;

    const size_t HCAP = 1024U * 1024U;
    uint8_t *hdr = (uint8_t *)malloc(HCAP);
    if (!hdr) { fclose(fp); return -3; }
    size_t nr = fread(hdr, 1U, HCAP, fp);
    if (nr < 64U || hdr[0] != 'I' || hdr[1] != 'I' || hdr[2] != 0x2AU || hdr[3] != 0x00U) {
        free(hdr); fclose(fp); return -4;
    }

    uint32_t ifd0 = rd32(hdr, 4U);
    if (ifd0 < 8U || (size_t)ifd0 > nr - 2U) {
        free(hdr); fclose(fp); return -4;
    }
    uint16_t cnt0 = rd16(hdr, ifd0);
    if ((size_t)cnt0 * 12U > nr - 2U - (size_t)ifd0) {
        free(hdr); fclose(fp); return -4;
    }
    uint32_t sub = 0U;
    for (uint16_t i = 0; i < cnt0; ++i) {
        size_t e = (size_t)ifd0 + 2U + (size_t)i * 12U;
        if (rd16(hdr, e) == 0x014AU) {
            uint32_t cnt_sub = rd32(hdr, e + 4U);
            uint32_t vraw    = rd32(hdr, e + 8U);
            if (cnt_sub == 1U) {
                sub = vraw;
            } else if (cnt_sub > 1U && (size_t)vraw <= nr - 4U) {
                sub = rd32(hdr, vraw);
            }
            break;
        }
    }
    if (sub < 8U || (size_t)sub > nr - 2U) {
        free(hdr); fclose(fp); return -5;
    }

    uint32_t w = 0U, h = 0U, comp = 0U, soff = 0U, slen = 0U;
    A7R3ClipCameraMeta meta;
    a7r3_craw_default_camera_meta(&meta);

    uint16_t scnt = rd16(hdr, sub);
    if ((size_t)scnt * 12U > nr - 2U - (size_t)sub) {
        free(hdr); fclose(fp); return -5;
    }
    for (uint16_t i = 0; i < scnt; ++i) {
        size_t e     = (size_t)sub + 2U + (size_t)i * 12U;
        uint16_t tag = rd16(hdr, e);
        uint16_t typ = rd16(hdr, e + 2U);
        uint32_t cnt = rd32(hdr, e + 4U);
        uint32_t val = rd32(hdr, e + 8U);
        uint32_t sv  = (typ == 3U) ? (val & 0xFFFFU) : val;
        switch (tag) {
            case 0x0100U: w    = sv; break;
            case 0x0101U: h    = sv; break;
            case 0x0103U: comp = sv; break;
            case 0x0111U: soff = sv; break;
            case 0x0117U: slen = sv; break;
            case 0xC61DU: meta.white_level = sv; break;
            case 0x7010U:
                if (cnt >= 4U && val >= 8U && (size_t)val <= nr - 8U)
                    for (int k = 0; k < 4; ++k) meta.y_knots_7010[k] = rd16(hdr, (size_t)val + (size_t)k * 2U);
                break;
            case 0x7310U:
                if (cnt >= 4U && val >= 8U && (size_t)val <= nr - 8U)
                    for (int k = 0; k < 4; ++k) meta.black_level[k] = rd16(hdr, (size_t)val + (size_t)k * 2U);
                break;
            case 0x7313U:
                if (cnt >= 4U && val >= 8U && (size_t)val <= nr - 8U)
                    for (int k = 0; k < 4; ++k) meta.wb_rggb[k] = (int16_t)rd16(hdr, (size_t)val + (size_t)k * 2U);
                break;
            default: break;
        }
    }
    free(hdr);

    if (comp != 32767U || w < A7R3_CRAW_WIDTH || w > 16384U || (w % 32U) != 0U ||
        h < 1536U || h > 16384U || (h % 2U) != 0U ||
        soff > 0x7FFFFFFFUL ||
        slen < w * h || slen > (256UL * 1024UL * 1024UL)) {
        fclose(fp);
        return -6;
    }
    /* Sanitize corrupt/fuzzed ARW curve, black/white levels & WB gains before preview math */
    if (!(meta.y_knots_7010[0] > 0U &&
          meta.y_knots_7010[0] <= meta.y_knots_7010[1] &&
          meta.y_knots_7010[1] <= meta.y_knots_7010[2] &&
          meta.y_knots_7010[2] <= meta.y_knots_7010[3] &&
          meta.y_knots_7010[3] < 16380U)) {
        A7R3ClipCameraMeta def_m;
        a7r3_craw_default_camera_meta(&def_m);
        memcpy(meta.y_knots_7010, def_m.y_knots_7010, sizeof(meta.y_knots_7010));
    }
    for (int k = 0; k < 4; ++k) {
        if (meta.black_level[k] >= 16000U) meta.black_level[k] = 512U;
        if (meta.wb_rggb[k] <= 0)          meta.wb_rggb[k]     = 1024;
    }
    if (meta.white_level <= (uint32_t)meta.black_level[0] || meta.white_level > 65535U) {
        meta.white_level = 16383U;
    }

    uint8_t *strip = (uint8_t *)malloc(slen);
    if (!strip) { fclose(fp); return -7; }
    if (fseek(fp, (long)soff, SEEK_SET) != 0 || fread(strip, 1U, slen, fp) != slen) {
        free(strip); fclose(fp); return -8;
    }
    fclose(fp);

    free(g_studio.scene_arw2_strip);
    g_studio.scene_arw2_strip = strip;
    g_studio.scene_w          = w;
    g_studio.scene_h          = h;
    meta.record_wav_sync      = g_studio.rec.cam_meta.record_wav_sync;
    g_studio.scene_meta       = meta;
    g_studio.rec.cam_meta     = meta;

    const char *base = strrchr(arw_path, '/');
    base = base ? (base + 1) : arw_path;
    snprintf(g_studio.scene_name, sizeof(g_studio.scene_name), "%s (%ux%u Sony cRAW)", base, w, h);
    rebuild_preview_bmp(&g_studio);
    return 0;
}

const uint8_t *a7r3_studio_get_preview_bmp(size_t *out_size) {
    if (!g_initialized || !g_studio.preview_bmp) {
        if (out_size) *out_size = 0U;
        return NULL;
    }
    if (out_size) *out_size = g_studio.preview_bmp_size;
    return g_studio.preview_bmp;
}

int a7r3_studio_configure(int enabled, int preset_id, uint32_t ring_frames,
                          int wav_sync, double sd_speed_mb_s) {
    if (!g_initialized) return -1;
    if (sd_speed_mb_s >= 10.0 && sd_speed_mb_s <= 1000.0) {
        g_studio.sd_speed_mb_s = sd_speed_mb_s;
    }

    /* Only modify wav_sync / preset / ring / armed state when not actively recording */
    if (g_studio.rec.ctrl.state == (uint32_t)A7R3_REC_IDLE ||
        g_studio.rec.ctrl.state == (uint32_t)A7R3_REC_ARMED ||
        g_studio.rec.ctrl.state == (uint32_t)A7R3_REC_ERROR) {
        g_studio.scene_meta.record_wav_sync   = (wav_sync != 0);
        g_studio.rec.cam_meta.record_wav_sync = (wav_sync != 0);
        if (preset_id >= 0 && preset_id < (int)A7R3_PRESET_COUNT) {
            a7r3_menu_select_preset(&g_studio.rec, (A7R3CrawPresetId)preset_id);
        }
        if (ring_frames == 16U || ring_frames == 32U || ring_frames == 64U) {
            a7r3_menu_set_ring_frames(&g_studio.rec, ring_frames);
        }
        a7r3_menu_set_enabled(&g_studio.rec, enabled != 0);
    }
    return 0;
}

int a7r3_studio_rec_toggle(void) {
    if (!g_initialized) return -1;
    uint32_t st = g_studio.rec.ctrl.state;
    if (st == (uint32_t)A7R3_REC_RUNNING) {
        const bool had_wav = (g_studio.rec.wav_fd >= 0);
        int rc = (int)a7r3_craw_on_rec_stop(&g_studio.rec);
        snprintf(g_studio.last_craw_path, sizeof(g_studio.last_craw_path), "%s", g_studio.rec.craw_path);
        snprintf(g_studio.last_wav_path,  sizeof(g_studio.last_wav_path),  "%s",
                 had_wav ? g_studio.rec.wav_path : "");
        return rc;
    }
    if (st == (uint32_t)A7R3_REC_IDLE || st == (uint32_t)A7R3_REC_ERROR) {
        /* Auto-arm if user hits red MOVIE button in Studio */
        a7r3_menu_set_enabled(&g_studio.rec, true);
    }
    g_studio.adma2_calls               = 0U;
    g_studio.align_errors              = 0U;
    g_studio.audio_sample_cursor       = 0ULL;
    g_studio.audio_accum_samples       = 0.0;
    g_studio.sd_credit_bytes           = 0.0;
    g_studio.last_flushed_slot_mask_lo = 0U;
    g_studio.last_flushed_slot_mask_hi = 0U;
    int rc = (int)a7r3_craw_on_rec_start(&g_studio.rec, &g_studio.scene_meta);
    if (rc == 0) {
        snprintf(g_studio.last_craw_path, sizeof(g_studio.last_craw_path), "%s", g_studio.rec.craw_path);
        snprintf(g_studio.last_wav_path,  sizeof(g_studio.last_wav_path),  "%s",
                 (g_studio.rec.wav_fd >= 0) ? g_studio.rec.wav_path : "");
    }
    return rc;
}

/* Advance simulated camera by 1 sensor frame interval (called by Python ticker or test) */
int a7r3_studio_step_frame(void) {
    if (!g_initialized) return -1;
    g_studio.live_tick_count++;

    const A7R3CrawPresetDesc *p = a7r3_craw_get_preset((A7R3CrawPresetId)g_studio.rec.ctrl.preset_id);
    if (!p) return -1;

    const double dt = (double)p->fps_den / (double)p->fps_num;

    /* Smooth sinusoidal camera pan across the donor ARW scene */
    double phase = (double)g_studio.live_tick_count * dt * 0.55;
    double pan_u = 0.5 + 0.42 * sin(phase);
    double pan_v = 0.5 + 0.25 * cos(phase * 0.73);

    if (g_studio.rec.ctrl.state != (uint32_t)A7R3_REC_RUNNING || !g_studio.ring_va ||
        !g_studio.scene_arw2_strip || g_studio.scene_w == 0U || g_studio.scene_h == 0U) {
        /* Idle LiveView stereo mic ambient meter animation */
        g_studio.last_peak_l_db = -38.0 + 6.0 * sin(phase * 3.1);
        g_studio.last_peak_r_db = -39.0 + 6.0 * cos(phase * 2.7);
        return 0;
    }

    /* 1. Hardware CamRdc + CamAif 3D DMA writes 32-byte aligned crop into ring slot */
    uint32_t max_bx = (g_studio.scene_w > p->out_w) ? ((g_studio.scene_w - p->out_w) / 32U) : 0U;
    uint32_t max_y  = (g_studio.scene_h > p->out_h) ? ((g_studio.scene_h - p->out_h) & ~1U) : 0U;
    uint32_t x_off  = (uint32_t)lrint(pan_u * (double)max_bx) * 32U;
    uint32_t y_off  = ((uint32_t)lrint(pan_v * (double)max_y)) & ~1U;

    uint32_t slot   = g_studio.hw_dma_seq % g_studio.rec.ctrl.ring_frames;
    uint8_t *dst    = g_studio.ring_va + ((size_t)slot * (size_t)p->frame_bytes);
    uint32_t copy_w = (g_studio.scene_w < p->out_w) ? g_studio.scene_w : p->out_w;
    for (uint32_t r = 0; r < p->out_h; ++r) {
        uint32_t src_r = (y_off + r < g_studio.scene_h) ? (y_off + r) : (g_studio.scene_h - 1U);
        size_t s_off   = (size_t)src_r * (size_t)g_studio.scene_w + (size_t)x_off;
        uint8_t *d_row = dst + (size_t)r * (size_t)p->out_w;
        memcpy(d_row, g_studio.scene_arw2_strip + s_off, copy_w);
        if (copy_w < p->out_w) {
            memset(d_row + copy_w, 0, p->out_w - copy_w);
        }
    }
    g_studio.hw_dma_seq++;
    a7r3_craw_isr_frame_done(&g_studio.rec);

    /* 2. ProISP 48kHz stereo LPCM DMA ring (Frame 0 1kHz slate pip + studio mic signal) */
    g_studio.audio_accum_samples += dt * 48000.0;
    uint32_t nsamp = (uint32_t)lrint(g_studio.audio_accum_samples);
    g_studio.audio_accum_samples -= (double)nsamp;
    uint32_t pip_len = (uint32_t)lrint(dt * 48000.0);

    int32_t max_l = 1, max_r = 1;
    for (uint32_t i = 0; i < nsamp; ++i) {
        uint64_t idx = g_studio.audio_sample_cursor++;
        int16_t sl = 0, sr = 0;
        if (idx < (uint64_t)pip_len) {
            double env = sin(M_PI * (double)idx / (double)(pip_len > 1U ? pip_len - 1U : 1U));
            sl = sr = (int16_t)lrint(12000.0 * env * sin(2.0 * M_PI * 1000.0 * (double)idx / 48000.0));
        } else {
            double t = (double)idx / 48000.0;
            sl = (int16_t)lrint(1800.0 * sin(2.0 * M_PI * 220.0 * t) * (0.5 + 0.5 * sin(t * 5.0)));
            sr = (int16_t)lrint(1650.0 * sin(2.0 * M_PI * 330.0 * t) * (0.5 + 0.5 * cos(t * 4.3)));
        }
        if (abs(sl) > max_l) max_l = abs(sl);
        if (abs(sr) > max_r) max_r = abs(sr);

        uint32_t off = g_studio.lpcm_hw_wp;
        memcpy(g_studio.lpcm_ring + off,      &sl, 2U);
        memcpy(g_studio.lpcm_ring + off + 2U, &sr, 2U);
        g_studio.lpcm_hw_wp = (off + 4U) % g_studio.lpcm_ring_bytes;
    }
    a7r3_craw_isr_audio_wp(&g_studio.rec, g_studio.lpcm_hw_wp);
    g_studio.last_peak_l_db = 20.0 * log10((double)max_l / 32768.0);
    g_studio.last_peak_r_db = 20.0 * log10((double)max_r / 32768.0);

    /* 3. Token-bucket SD card speed limiter driving C11 `a7r3_craw_writer_step` */
    const double batch_bytes = (double)(p->frame_bytes * A7R3_CRAW_BATCH_FRAMES);
    g_studio.sd_credit_bytes += dt * g_studio.sd_speed_mb_s * 1000000.0;
    if (g_studio.sd_credit_bytes > batch_bytes * 2.0) {
        g_studio.sd_credit_bytes = batch_bytes * 2.0;
    }

    g_studio.last_flushed_slot_mask_lo = 0U;
    g_studio.last_flushed_slot_mask_hi = 0U;

    uint32_t r_before = g_studio.rec.ctrl.read_seq;
    if (g_studio.sd_credit_bytes >= batch_bytes) {
        uint32_t flushed = 0U;
        (void)a7r3_craw_writer_step(&g_studio.rec, &flushed);
        if (flushed > 0U) {
            double spent = (double)flushed * (double)p->frame_bytes;
            g_studio.sd_credit_bytes -= spent; /* Preserve negative bus-busy debt! */

            uint32_t mask = g_studio.rec.ctrl.ring_frames - 1U;
            for (uint32_t k = 0U; k < flushed && k < 16U; ++k) {
                uint32_t s = (r_before + k) & mask;
                if (s < 32U) g_studio.last_flushed_slot_mask_lo |= (1UL << s);
                else         g_studio.last_flushed_slot_mask_hi |= (1UL << (s - 32U));
            }
        }
    }
    return 0;
}

void a7r3_studio_get_telemetry(A7R3StudioTelemetry *out) {
    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (!g_initialized) return;

    const A7R3CrawPresetDesc *p = a7r3_craw_get_preset((A7R3CrawPresetId)g_studio.rec.ctrl.preset_id);
    out->state          = g_studio.rec.ctrl.state;
    out->preset_id      = g_studio.rec.ctrl.preset_id;
    out->drive_mode     = p ? p->drive_mode : 0x17U;
    out->out_w          = p ? p->out_w      : 2656U;
    out->out_h          = p ? p->out_h      : 1536U;
    out->fps_num        = p ? p->fps_num    : 24000U;
    out->fps_den        = p ? p->fps_den    : 1001U;
    out->ring_frames    = g_studio.rec.ctrl.ring_frames;
    out->write_seq      = g_studio.rec.ctrl.write_seq;
    out->read_seq       = g_studio.rec.ctrl.read_seq;
    out->ring_occupancy = out->write_seq - out->read_seq;
    out->written_frames = g_studio.rec.ctrl.written_frames;
    out->dropped_frames = g_studio.rec.ctrl.dropped_frames;
    out->wav_samples    = g_studio.rec.ctrl.wav_data_bytes / 4U;
    out->clip_index     = g_studio.rec.ctrl.clip_index;
    out->adma2_calls    = g_studio.adma2_calls;
    out->align_errors   = g_studio.align_errors;
    out->sd_speed_mb_s  = g_studio.sd_speed_mb_s;
    out->stream_rate_mb_s = p ? (((double)p->frame_bytes * (double)p->fps_num / (double)p->fps_den +
                                  (g_studio.rec.cam_meta.record_wav_sync ? 192000.0 : 0.0)) / 1000000.0)
                              : 98.0;
    out->audio_peak_l_db = g_studio.last_peak_l_db;
    out->audio_peak_r_db = g_studio.last_peak_r_db;

    double dt    = p ? ((double)p->fps_den / (double)p->fps_num) : (1001.0 / 24000.0);
    double phase = (double)g_studio.live_tick_count * dt * 0.55;
    out->crop_norm_w = (g_studio.scene_w > 0U) ? fmin(1.0, (double)out->out_w / (double)g_studio.scene_w) : 0.5;
    out->crop_norm_h = (g_studio.scene_h > 0U) ? fmin(1.0, (double)out->out_h / (double)g_studio.scene_h) : 0.5;
    out->pan_norm_x  = 0.5 + 0.42 * sin(phase) * (1.0 - out->crop_norm_w);
    out->pan_norm_y  = 0.5 + 0.25 * cos(phase * 0.73) * (1.0 - out->crop_norm_h);

    out->reg_enc_mode = g_studio.reg_enc_mode;
    out->reg_in_size  = g_studio.reg_in_size;
    out->reg_hcrop    = g_studio.reg_hcrop;
    out->reg_out_size = g_studio.reg_out_size;
    out->reg_stride   = g_studio.reg_stride;

    uint32_t rn   = out->ring_frames ? out->ring_frames : 64U;
    uint32_t mask = rn - 1U;
    for (uint32_t s = 0U; s < 64U; ++s) {
        if (s >= rn) {
            out->slot_states[s] = 255U; /* Disabled in 32-frame mode */
            continue;
        }
        bool flushed = (s < 32U) ? ((g_studio.last_flushed_slot_mask_lo & (1UL << s)) != 0U)
                                 : ((g_studio.last_flushed_slot_mask_hi & (1UL << (s - 32U))) != 0U);
        out->slot_states[s] = flushed ? 2U : 0U;
    }
    if (out->state == (uint32_t)A7R3_REC_RUNNING) {
        uint32_t occ = out->ring_occupancy > rn ? rn : out->ring_occupancy;
        for (uint32_t k = 0U; k < occ; ++k) {
            out->slot_states[(out->read_seq + k) & mask] = 1U; /* Unread DMA frame */
        }
        out->slot_states[out->write_seq & mask] = 3U; /* Active CamAif DMA write head */
    }

    a7r3_menu_format_osd_status(&g_studio.rec, out->osd_line, sizeof(out->osd_line));
    snprintf(out->last_craw_path, sizeof(out->last_craw_path), "%s",
             (out->state == (uint32_t)A7R3_REC_RUNNING) ? g_studio.rec.craw_path : g_studio.last_craw_path);
    snprintf(out->last_wav_path, sizeof(out->last_wav_path), "%s",
             (out->state == (uint32_t)A7R3_REC_RUNNING)
                 ? ((g_studio.rec.wav_fd >= 0) ? g_studio.rec.wav_path : "")
                 : g_studio.last_wav_path);
    snprintf(out->scene_name, sizeof(out->scene_name), "%s", g_studio.scene_name);
}
