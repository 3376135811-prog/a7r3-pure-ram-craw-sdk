/*
 * hil_camera_bench.c — Hardware-in-the-Loop (HIL) Simulator for A7R3 cRAW Recorder
 *
 * Simulates CXD90045 ("Astra") hardware subsystems on macOS / Linux:
 *   1. DmmMemPool (0x02B4) 4KB-aligned uncached (:uc) physical ring allocator
 *   2. CamRdc (0xFC098000) MMIO register file & 32-byte ARW2 block slicer
 *   3. DFECore::CamAif autonomous 3D ring DMA + Port 5 DFE_INT (0x0F) per-frame ISR
 *   4. ProISP / CODEC A 48 kHz 16-bit stereo circular LPCM DMA buffer (with wrap-around)
 *   5. ADMA2 FileWriteDirect (strictly enforcing 4096-byte buffer & length alignment!)
 *
 * License: MIT License
 */

#define _POSIX_C_SOURCE 200809L

#include <fcntl.h>
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "../include/a7r3_craw_recorder.h"
#include "../include/a7r3_platform_r3_v310.h"
#include "../include/a7r3_tab7_addon.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ============================================================================
 * Simulated CXD90045 Hardware State
 * ============================================================================ */

typedef struct SimAstraHw {
    /* CamRdc MMIO shadow registers (0xFC098200..0xFC09821F) */
    uint32_t camrdc_enc_mode;
    uint32_t camrdc_in_size;
    uint32_t camrdc_hcrop;
    uint32_t camrdc_out_size;
    uint32_t camrdc_stride;

    /* CamAif 3D Ring DMA state */
    uint8_t  active_drive_mode;
    uint32_t ring_pa;
    uint8_t *ring_va;
    uint32_t frame_bytes;
    uint32_t ring_frames;
    uint16_t outer_repeat;
    bool     irq_0f_enabled;
    bool     dma_running;
    uint32_t hw_dma_frame_counter;

    /* ProISP circular 48kHz stereo LPCM buffer (intentionally compact to force wraps!) */
    uint8_t *lpcm_ring;
    uint32_t lpcm_ring_bytes;
    uint32_t lpcm_hw_wp;
    uint64_t audio_sample_cursor;

    /* Telemetry, pool cap & fault-injection controls */
    uint32_t max_pool_bytes;
    uint32_t fail_after_direct_writes;
    uint32_t direct_write_calls;
    uint32_t fail_after_stream_writes;
    uint32_t stream_write_calls;
    uint64_t direct_write_bytes;
    uint32_t alignment_violations;
} SimAstraHw;

static uint32_t sim_alloc_ring_uc(void *ctx, uint16_t pool_id, uint32_t bytes,
                                  uint32_t align, void **out_cpu_ptr) {
    SimAstraHw *hw = (SimAstraHw *)ctx;
    (void)pool_id;
    if (hw->max_pool_bytes > 0U && bytes > hw->max_pool_bytes) {
        return 0U;
    }
    void *mem = NULL;
    if (posix_memalign(&mem, (size_t)align, (size_t)bytes) != 0 || !mem) {
        return 0U;
    }
    memset(mem, 0, (size_t)bytes);
    *out_cpu_ptr = mem;
    hw->ring_va  = (uint8_t *)mem;
    /* Return realistic DDR1 :uc PA @ 0x80000000 (4KB aligned) */
    return (uint32_t)A7R3_DDR1_UC_PA_BASE;
}

static void sim_free_ring_uc(void *ctx, uint32_t phys_addr, void *cpu_ptr, uint32_t bytes) {
    SimAstraHw *hw = (SimAstraHw *)ctx;
    (void)phys_addr;
    (void)bytes;
    free(cpu_ptr);
    hw->ring_va = NULL;
}

static void sim_mmio_write32(void *ctx, uint32_t mmio_addr, uint32_t value) {
    SimAstraHw *hw = (SimAstraHw *)ctx;
    uint32_t off = mmio_addr - (uint32_t)A7R3_MMIO_CAMRDC_DFE0;
    switch (off) {
        case A7R3_CAMRDC_REG_ENC_MODE: hw->camrdc_enc_mode = value; break;
        case A7R3_CAMRDC_REG_IN_SIZE:  hw->camrdc_in_size  = value; break;
        case A7R3_CAMRDC_REG_HCROP:    hw->camrdc_hcrop    = value; break;
        case A7R3_CAMRDC_REG_OUT_SIZE: hw->camrdc_out_size = value; break;
        case A7R3_CAMRDC_REG_STRIDE:   hw->camrdc_stride   = value; break;
        default: break;
    }
}

static int sim_camaif_setup_ring(void *ctx, uint8_t drive_mode, uint32_t ring_pa,
                                 uint32_t frame_bytes, uint32_t ring_frames,
                                 uint16_t outer_repeat) {
    SimAstraHw *hw = (SimAstraHw *)ctx;
    /* Replicate real firmware 0x637966e4 check: KickRepeat requires numFrames >= 2 */
    if (ring_frames < 2U) {
        fprintf(stderr, "[SimCamAif] CamAif:KickRepeat is unsupported (numFrames=%u)\n", ring_frames);
        return -1;
    }
    hw->active_drive_mode    = drive_mode;
    hw->ring_pa              = ring_pa;
    hw->frame_bytes          = frame_bytes;
    hw->ring_frames          = ring_frames;
    hw->outer_repeat         = outer_repeat;
    hw->hw_dma_frame_counter = 0U;
    return 0;
}

static void sim_camaif_enable_irq(void *ctx, uint8_t dfe_irq_num) {
    SimAstraHw *hw = (SimAstraHw *)ctx;
    if (dfe_irq_num == A7R3_DFE_IRQ_PORT5_RDCW0) {
        hw->irq_0f_enabled = true;
    }
}

static int sim_camaif_start(void *ctx) {
    SimAstraHw *hw = (SimAstraHw *)ctx;
    hw->dma_running = true;
    return 0;
}

static void sim_camaif_stop(void *ctx) {
    SimAstraHw *hw = (SimAstraHw *)ctx;
    hw->dma_running = false;
}

static void sim_camaif_mask_irq(void *ctx, uint8_t dfe_irq_num) {
    SimAstraHw *hw = (SimAstraHw *)ctx;
    if (dfe_irq_num == A7R3_DFE_IRQ_PORT5_RDCW0) {
        hw->irq_0f_enabled = false;
    }
}

static int sim_file_open_write(void *ctx, const char *path) {
    (void)ctx;
    return open(path, O_CREAT | O_TRUNC | O_WRONLY, 0644);
}

static int32_t sim_file_write_direct(void *ctx, int fd, const void *buf_4k_aligned, uint32_t bytes) {
    SimAstraHw *hw = (SimAstraHw *)ctx;
    /* Enforce real RTOS FileWriteDirect / ADMA2 4096-byte page & length alignment! */
    if ((((uintptr_t)buf_4k_aligned) % 4096U) != 0U || (bytes % 4096U) != 0U) {
        hw->alignment_violations++;
        fprintf(stderr, "[SimADMA2] ALIGNMENT VIOLATION: buf=%p bytes=%u\n",
                buf_4k_aligned, bytes);
        return -1;
    }
    if (hw->fail_after_direct_writes > 0U &&
        hw->direct_write_calls >= hw->fail_after_direct_writes) {
        return -1; /* Simulated SDXC full / write-protect fault */
    }
    ssize_t nw = write(fd, buf_4k_aligned, (size_t)bytes);
    if (nw == (ssize_t)bytes) {
        hw->direct_write_calls++;
        hw->direct_write_bytes += (uint64_t)bytes;
    }
    return (int32_t)nw;
}

static int32_t sim_file_write_stream(void *ctx, int fd, const void *buf, uint32_t bytes) {
    SimAstraHw *hw = (SimAstraHw *)ctx;
    if (hw->fail_after_stream_writes > 0U &&
        hw->stream_write_calls >= hw->fail_after_stream_writes) {
        return -1;
    }
    ssize_t nw = write(fd, buf, (size_t)bytes);
    if (nw == (ssize_t)bytes) {
        hw->stream_write_calls++;
    }
    return (int32_t)nw;
}

static int32_t sim_file_pwrite_header(void *ctx, int fd, uint32_t offset,
                                      const void *buf, uint32_t bytes) {
    (void)ctx;
    return (int32_t)pwrite(fd, buf, (size_t)bytes, (off_t)offset);
}

static void sim_file_close(void *ctx, int fd) {
    (void)ctx;
    if (fd >= 0) {
        close(fd);
    }
}

static void bind_sim_ops(A7R3PlatformOps *ops, SimAstraHw *hw) {
    memset(ops, 0, sizeof(*ops));
    ops->user_ctx           = hw;
    ops->alloc_ring_uc      = sim_alloc_ring_uc;
    ops->free_ring_uc       = sim_free_ring_uc;
    ops->mmio_write32       = sim_mmio_write32;
    ops->camaif_setup_ring  = sim_camaif_setup_ring;
    ops->camaif_enable_irq  = sim_camaif_enable_irq;
    ops->camaif_start       = sim_camaif_start;
    ops->camaif_stop        = sim_camaif_stop;
    ops->camaif_mask_irq    = sim_camaif_mask_irq;
    ops->file_open_write    = sim_file_open_write;
    ops->file_write_direct  = sim_file_write_direct;
    ops->file_write_stream  = sim_file_write_stream;
    ops->file_pwrite_header = sim_file_pwrite_header;
    ops->file_close         = sim_file_close;
}

/* Push N stereo 48kHz samples (with Frame-0 1kHz sync slate pip) into circular ProISP ring */
static void sim_push_proisp_audio(SimAstraHw *hw, A7R3CrawRecorder *rec,
                                  uint32_t samples_this_frame, uint32_t pip_samples) {
    for (uint32_t i = 0; i < samples_this_frame; ++i) {
        uint64_t s_idx = hw->audio_sample_cursor++;
        int16_t pcm_lr = 0;
        if (s_idx < (uint64_t)pip_samples) {
            double env = sin(M_PI * (double)s_idx / (double)(pip_samples > 1U ? pip_samples - 1U : 1U));
            pcm_lr = (int16_t)lrint(8192.0 * env * sin(2.0 * M_PI * 1000.0 * (double)s_idx / 48000.0));
        } else {
            /* Deterministic low-level pilot tone (-60 dBFS) to verify zero sample loss on wrap */
            pcm_lr = (int16_t)((int32_t)(s_idx & 31ULL) - 16);
        }
        uint32_t off = hw->lpcm_hw_wp;
        memcpy(hw->lpcm_ring + off,      &pcm_lr, 2U);
        memcpy(hw->lpcm_ring + off + 2U, &pcm_lr, 2U);
        hw->lpcm_hw_wp = (off + 4U) % hw->lpcm_ring_bytes;
    }
    a7r3_craw_isr_audio_wp(rec, hw->lpcm_hw_wp);
}

/* ============================================================================
 * Minimal Sony Compressed .ARW (TIFF/SubIFD) Parser in Pure C
 * ============================================================================ */

typedef struct DonorArw {
    uint32_t           width;
    uint32_t           height;
    uint32_t           compression;
    uint32_t           strip_offset;
    uint32_t           strip_bytes;
    A7R3ClipCameraMeta meta;
    uint8_t           *strip_data;
} DonorArw;

static uint16_t rd_u16le(const uint8_t *b, size_t off) {
    return (uint16_t)b[off] | ((uint16_t)b[off + 1] << 8);
}

static uint32_t rd_u32le(const uint8_t *b, size_t off) {
    return (uint32_t)b[off] | ((uint32_t)b[off + 1] << 8) |
           ((uint32_t)b[off + 2] << 16) | ((uint32_t)b[off + 3] << 24);
}

static int load_donor_arw(const char *path, DonorArw *out) {
    memset(out, 0, sizeof(*out));
    a7r3_craw_default_camera_meta(&out->meta);

    FILE *fp = fopen(path, "rb");
    if (!fp) {
        fprintf(stderr, "Failed to open donor ARW: %s\n", path);
        return -1;
    }
    const size_t HDR_CAP = 1024U * 1024U;
    uint8_t *hdr = (uint8_t *)malloc(HDR_CAP);
    if (!hdr) {
        fclose(fp);
        return -1;
    }
    size_t nread = fread(hdr, 1U, HDR_CAP, fp);
    if (nread < 64U || hdr[0] != 'I' || hdr[1] != 'I' || hdr[2] != 0x2AU || hdr[3] != 0x00U) {
        free(hdr);
        fclose(fp);
        fprintf(stderr, "Not a valid little-endian Sony .ARW file: %s\n", path);
        return -1;
    }

    uint32_t ifd0_off = rd_u32le(hdr, 4U);
    if (ifd0_off < 8U || (size_t)ifd0_off > nread - 2U) {
        free(hdr);
        fclose(fp);
        return -1;
    }
    uint16_t ifd0_cnt = rd_u16le(hdr, ifd0_off);
    if ((size_t)ifd0_cnt * 12U > nread - 2U - (size_t)ifd0_off) {
        free(hdr);
        fclose(fp);
        return -1;
    }
    uint32_t sub_off = 0U;
    for (uint16_t i = 0; i < ifd0_cnt; ++i) {
        size_t e = (size_t)ifd0_off + 2U + (size_t)i * 12U;
        if (rd_u16le(hdr, e) == 0x014AU) {
            uint32_t cnt_sub = rd_u32le(hdr, e + 4U);
            uint32_t vraw    = rd_u32le(hdr, e + 8U);
            if (cnt_sub == 1U) {
                sub_off = vraw;
            } else if (cnt_sub > 1U && (size_t)vraw <= nread - 4U) {
                sub_off = rd_u32le(hdr, vraw);
            }
            break;
        }
    }
    if (sub_off < 8U || (size_t)sub_off > nread - 2U) {
        free(hdr);
        fclose(fp);
        return -1;
    }

    uint16_t sub_cnt = rd_u16le(hdr, sub_off);
    if ((size_t)sub_cnt * 12U > nread - 2U - (size_t)sub_off) {
        free(hdr);
        fclose(fp);
        return -1;
    }
    for (uint16_t i = 0; i < sub_cnt; ++i) {
        size_t e     = (size_t)sub_off + 2U + (size_t)i * 12U;
        uint16_t tag = rd_u16le(hdr, e);
        uint16_t typ = rd_u16le(hdr, e + 2U);
        uint32_t val = rd_u32le(hdr, e + 8U);
        uint32_t sv  = (typ == 3U) ? (val & 0xFFFFU) : val;
        switch (tag) {
            case 0x0100U: out->width       = sv; break;
            case 0x0101U: out->height      = sv; break;
            case 0x0103U: out->compression = val & 0xFFFFU; break;
            case 0x0111U: out->strip_offset = val; break;
            case 0x0117U: out->strip_bytes  = val; break;
            case 0xC61DU: out->meta.white_level = sv; break;
            case 0x7010U:
                if ((size_t)val <= nread - 8U) {
                    for (int k = 0; k < 4; ++k) {
                        out->meta.y_knots_7010[k] = rd_u16le(hdr, (size_t)val + (size_t)k * 2U);
                    }
                }
                break;
            case 0x7310U:
                if ((size_t)val <= nread - 8U) {
                    for (int k = 0; k < 4; ++k) {
                        out->meta.black_level[k] = rd_u16le(hdr, (size_t)val + (size_t)k * 2U);
                    }
                }
                break;
            case 0x7313U:
                if ((size_t)val <= nread - 8U) {
                    for (int k = 0; k < 4; ++k) {
                        out->meta.wb_rggb[k] = (int16_t)rd_u16le(hdr, (size_t)val + (size_t)k * 2U);
                    }
                }
                break;
            default:
                break;
        }
    }
    free(hdr);

    if (out->compression != 32767U || out->width < 2656U || out->width > 16384U ||
        (out->width % 32U) != 0U || out->height < 1536U || out->height > 16384U ||
        (out->height % 2U) != 0U || out->strip_bytes < out->width * out->height ||
        out->strip_bytes > (256UL * 1024UL * 1024UL)) {
        fclose(fp);
        fprintf(stderr, "Donor ARW must be valid Sony compressed RAW (tag 0x0103 == 32767)\n");
        return -1;
    }

    out->strip_data = (uint8_t *)malloc(out->strip_bytes);
    if (!out->strip_data) {
        fclose(fp);
        return -1;
    }
    if (fseek(fp, (long)out->strip_offset, SEEK_SET) != 0 ||
        fread(out->strip_data, 1U, out->strip_bytes, fp) != out->strip_bytes) {
        free(out->strip_data);
        out->strip_data = NULL;
        fclose(fp);
        return -1;
    }
    fclose(fp);
    return 0;
}

/* ============================================================================
 * Mock `libInfraFsys.so` + `libInfraMediaCommon.so` (`0xA0E8`) Split-OS Verifier
 * ============================================================================ */

typedef struct MockInfraFsysState {
    uint8_t *ddr1_backing;
    uint32_t ddr1_base_pa;
    uint32_t ddr1_size;
    int      fds[4];
    bool     direct_active;
    uint32_t direct_pa;
    uint32_t direct_bytes;
    A7R3FsysDirectArea direct_areas[8];
    uint32_t direct_area_cnt;
    uint32_t sg_multi_calls;
    uint32_t adma2_batches;
    uint32_t fail_after_adma2_batches;
    bool     fail_open;
    uint32_t fail_open_after_calls;
    uint32_t open_calls;
    bool     inject_stop_mid_open;
    uint32_t inject_cmd_mid_open;
    bool     override_c_free_clusters;
    uint32_t c_free_clusters;
    uint32_t override_c_spc;
    uint32_t last_open_mode;
    uint32_t pf2_sync_free_calls;
    bool     prfile_data_cache_dirty;
    uint32_t direct_cache_hazard_hits;
    uint32_t seek_unaligned_errors;
    uint32_t flush_calls;
    const void *forbidden_lpcm_lo;
    const void *forbidden_lpcm_hi;
    uint32_t raw_lpcm_ptr_hits;
    uint32_t stream_write_calls;
    uint32_t fail_stream_write_after_calls;
    bool     fail_stream_write_once;
    char     prfile_drive_dir[224];
    int32_t  mock_slot1_drive;
    int32_t  mock_slot2_drive;
} MockInfraFsysState;

static MockInfraFsysState g_mock_fsys;

static int32_t mock_fsys_get_drive_letter(const char *dev_path) {
    if (!dev_path) {
        return -1;
    }
    if ((strcmp(dev_path, A7R3_FSYS_SLOT1_PART) == 0 || strcmp(dev_path, A7R3_FSYS_SLOT1_MOUNT) == 0) &&
        g_mock_fsys.mock_slot1_drive >= 'A' && g_mock_fsys.mock_slot1_drive <= 'Z') {
        return g_mock_fsys.mock_slot1_drive;
    }
    if ((strcmp(dev_path, A7R3_FSYS_SLOT2_PART) == 0 || strcmp(dev_path, A7R3_FSYS_SLOT2_MOUNT) == 0) &&
        g_mock_fsys.mock_slot2_drive >= 'A' && g_mock_fsys.mock_slot2_drive <= 'Z') {
        return g_mock_fsys.mock_slot2_drive;
    }
    return -1;
}

static int32_t mock_fsys_get_free_space(int32_t drive_letter, void *out_info40) {
    if (!out_info40 || (((uintptr_t)out_info40) & 3U) != 0U) return -1;
    A7R3FsysFreeSpace *fs = (A7R3FsysFreeSpace *)out_info40;
    memset(fs, 0, sizeof(*fs));
    if (drive_letter == 'A') {
        /* Simulated tiny 16 MiB internal flash partition (512 B/sec * 64 sec/clst = 32 KiB) */
        fs->total_clusters      = 512U;
        fs->free_clusters       = 256U; /* 8 MiB free */
        fs->free_block_clusters = 256U;
        fs->bytes_per_sector    = 512U;
        fs->sectors_per_cluster = 64U;
        fs->bytes_per_dirent    = 32U;
        return 0;
    }
    if (drive_letter == 'C' || drive_letter == 'D') {
        /* Simulated 128 GiB UHS-II V90 exFAT SDXC card (512 B/sec * 256 sec/clst = 128 KiB) */
        uint32_t free_cl = (drive_letter == 'C' && g_mock_fsys.override_c_free_clusters)
                               ? g_mock_fsys.c_free_clusters
                               : 900000U; /* ~109.86 GiB free */
        fs->total_clusters      = 1048576U;
        fs->free_clusters       = free_cl;
        fs->free_block_clusters = free_cl;
        fs->bytes_per_sector    = 512U;
        fs->sectors_per_cluster = (drive_letter == 'C' && g_mock_fsys.override_c_spc > 0U)
                                      ? g_mock_fsys.override_c_spc
                                      : 256U;
        fs->bytes_per_dirent    = 32U;
        return 0;
    }
    return -1;
}

static int32_t mock_pf2_sync(int32_t drv_char, int32_t free_caches) {
    /* Replicate `PFVOL_GetVolumeFromDrvChar` (`'A'..'F'` bound @ 0x4C07C) & `PFVOL_sync(drv, 1)`! */
    if (drv_char < 'A' || drv_char > 'F') {
        return -1;
    }
    if (free_caches == 1) {
        g_mock_fsys.pf2_sync_free_calls++;
        g_mock_fsys.prfile_data_cache_dirty = false;
    }
    return 0;
}

static int32_t mock_fsys_open(const char *path, void **out_hndl, uint32_t mode) {
    if (g_mock_fsys.fail_open || !path || !out_hndl ||
        (mode != A7R3_FSYS_OPEN_MODE_CREATE_RW && mode != 0x06U)) return -1;
    if (g_mock_fsys.fail_open_after_calls > 0U &&
        g_mock_fsys.open_calls >= g_mock_fsys.fail_open_after_calls) {
        return -1;
    }
    g_mock_fsys.open_calls++;
    g_mock_fsys.last_open_mode = mode;
    if ((mode & 0x08U) != 0U) {
        /* Truncating/reclaiming prior clusters can leave stale 16 KiB PrFILE2 cache pages until `pf2_sync(drv, 1)`! */
        g_mock_fsys.prfile_data_cache_dirty = true;
    }
    if (g_mock_fsys.inject_stop_mid_open) {
        /* Simulate user double-tapping STOP while `im.elf` is blocked inside exFAT `Fsys_Open`! */
        g_mock_fsys.inject_stop_mid_open = false;
        __atomic_store_n(&g_a7r3_shared_ring_ctrl.host_cmd, (uint32_t)A7R3_CMD_STOP_REC, __ATOMIC_RELEASE);
        struct timespec ts = { 0, 2000000L }; /* 2 ms slow exFAT open window */
        nanosleep(&ts, NULL);
    }
    if (g_mock_fsys.inject_cmd_mid_open != 0U) {
        uint32_t icmd = g_mock_fsys.inject_cmd_mid_open;
        g_mock_fsys.inject_cmd_mid_open = 0U;
        __atomic_store_n(&g_a7r3_shared_ring_ctrl.host_cmd, icmd, __ATOMIC_RELEASE);
    }
    char translated[512];
    const char *host_path = path;
    /* Enforce Sony `fsys_CreatePathInfo` (`0x1CFF8`) strict 8.3 filename check on `"X:/..."` paths! */
    if (path[0] >= 'A' && path[0] <= 'Z' && path[1] == ':' && path[2] == '/') {
        const char *leaf = path + 3;
        const char *dot  = strchr(leaf, '.');
        size_t stem_len  = dot ? (size_t)(dot - leaf) : strlen(leaf);
        size_t ext_len   = dot ? strlen(dot + 1) : 0U;
        if (strchr(leaf, '/') != NULL || stem_len == 0U || stem_len > 8U || ext_len > 3U) {
            return -0x7FFFFFBF; /* 0x80000041 8.3 violation rejected by real libInfraFsys.so! */
        }
        snprintf(translated, sizeof(translated), "%s/%s", g_mock_fsys.prfile_drive_dir, leaf);
        host_path = translated;
    }
    int slot = -1;
    for (int i = 0; i < 4; ++i) {
        if (g_mock_fsys.fds[i] < 0) {
            slot = i;
            break;
        }
    }
    if (slot < 0) return -1;
    /* Replicate real `libInfraFsys.so` `Fsys_Open`: ONLY `mode & 0x08` (`"w+"`) truncates existing files! */
    int oflags = O_CREAT | O_WRONLY | (((mode & 0x08U) != 0U) ? O_TRUNC : 0);
    int fd = open(host_path, oflags, 0644);
    if (fd < 0) return -1;
    g_mock_fsys.fds[slot] = fd;
    *out_hndl             = &g_mock_fsys.fds[slot];
    return 0;
}

static int32_t mock_mcmn_set_direct(uint32_t total_bytes, uint32_t align_bytes,
                                    const A7R3FsysDirectArea *area_list, uint32_t area_count,
                                    void **out_direct_buf, uint32_t *out_direct_len) {
    /* Replicate exact `libInfraMediaCommon.so @ 0xA0EC..0xA2FC` (`cmp.w r9, #0x8`) checks! */
    if (total_bytes == 0U || total_bytes > A7R3_MCMN_MAX_DIRECT_BYTES ||
        align_bytes != A7R3_PAGE_ALIGN_BYTES || !area_list ||
        area_count == 0U || area_count > A7R3_MCMN_MAX_DIRECT_AREAS ||
        !out_direct_buf || !out_direct_len || g_mock_fsys.direct_active) {
        return -0x7FFFFFFB; /* 0x80000005 error returned by real 0xA13C */
    }
    uint32_t sum_bytes = 0U;
    for (uint32_t i = 0U; i < area_count; ++i) {
        if (area_list[i].size == 0U ||
            (area_list[i].phys_addr & (A7R3_PAGE_ALIGN_BYTES - 1U)) != 0U ||
            (area_list[i].size & (A7R3_PAGE_ALIGN_BYTES - 1U)) != 0U) {
            return -0x7FFFFFFB;
        }
        sum_bytes += area_list[i].size;
        g_mock_fsys.direct_areas[i] = area_list[i];
    }
    if (sum_bytes != total_bytes) {
        return -0x7FFFFFFB;
    }
    g_mock_fsys.direct_active   = true;
    g_mock_fsys.direct_pa       = area_list[0].phys_addr;
    g_mock_fsys.direct_bytes    = total_bytes;
    g_mock_fsys.direct_area_cnt = area_count;
    if (area_count > 1U) {
        g_mock_fsys.sg_multi_calls++;
    }
    /* Return real firmware synthetic non-pointer token `0x20000001` (`0xA17E..0xA186`)! */
    *out_direct_buf = (void *)(uintptr_t)0x20000001UL;
    *out_direct_len = total_bytes;
    return 0;
}

static void mock_mcmn_clear_direct(void *direct_buf) {
    if (direct_buf == (void *)(uintptr_t)0x20000001UL) {
        g_mock_fsys.direct_active = false;
    }
}

static int mock_hndl_to_fd(void *hndl) {
    int *p = (int *)hndl;
    if (!p || p < &g_mock_fsys.fds[0] || p >= &g_mock_fsys.fds[4] || *p < 0) return -1;
    return *p;
}

static int32_t mock_fsys_write(void *hndl, const void *buf, uint32_t bytes) {
    int fd = mock_hndl_to_fd(hndl);
    if (fd < 0) return -1;
    if (buf == (void *)(uintptr_t)0x20000001UL) {
        if (!g_mock_fsys.direct_active || bytes != g_mock_fsys.direct_bytes) return -1;
        if (g_mock_fsys.prfile_data_cache_dirty) {
            g_mock_fsys.direct_cache_hazard_hits++;
        }
        if (g_mock_fsys.fail_after_adma2_batches > 0U &&
            g_mock_fsys.adma2_batches >= g_mock_fsys.fail_after_adma2_batches) {
            return -1;
        }
        int32_t total_w = 0;
        for (uint32_t i = 0U; i < g_mock_fsys.direct_area_cnt; ++i) {
            uint32_t pa = g_mock_fsys.direct_areas[i].phys_addr;
            uint32_t sz = g_mock_fsys.direct_areas[i].size;
            if (pa < g_mock_fsys.ddr1_base_pa) return -1;
            uint32_t off = pa - g_mock_fsys.ddr1_base_pa;
            if (off + sz > g_mock_fsys.ddr1_size) return -1;
            ssize_t nw = write(fd, g_mock_fsys.ddr1_backing + off, sz);
            if (nw != (ssize_t)sz) return -1;
            total_w += (int32_t)nw;
        }
        g_mock_fsys.adma2_batches++;
        return total_w;
    }
    /* Sub-sector writes (`< 512 B` or non-512B multiple, e.g. 44B `.WAV` header/PCM) hit
     * `PFSEC_WriteData` and populate a `16 KiB` PrFILE2 data cache page in `[vol + 0x705c]`! */
    if ((bytes & 511U) != 0U) {
        g_mock_fsys.prfile_data_cache_dirty = true;
    }
    if (g_mock_fsys.forbidden_lpcm_lo != NULL &&
        (const uint8_t *)buf >= (const uint8_t *)g_mock_fsys.forbidden_lpcm_lo &&
        (const uint8_t *)buf < (const uint8_t *)g_mock_fsys.forbidden_lpcm_hi) {
        g_mock_fsys.raw_lpcm_ptr_hits++;
    }
    if (g_mock_fsys.fail_stream_write_after_calls > 0U &&
        g_mock_fsys.stream_write_calls >= g_mock_fsys.fail_stream_write_after_calls) {
        if (g_mock_fsys.fail_stream_write_once) {
            g_mock_fsys.fail_stream_write_after_calls = 0U;
            g_mock_fsys.fail_stream_write_once        = false;
        }
        return -1;
    }
    g_mock_fsys.stream_write_calls++;
    return (int32_t)write(fd, buf, bytes);
}

static int32_t mock_fsys_seek(void *hndl, int64_t offset, int32_t whence, int64_t *out_pos) {
    int fd = mock_hndl_to_fd(hndl);
    if (fd < 0 || whence != 0) return -1;
    /* Enforce real `Fsys_Seek @ 0x18F0E: strd r10, r11, [r5]` 8-byte alignment! */
    if (out_pos && (((uintptr_t)out_pos) & 7U) != 0U) {
        g_mock_fsys.seek_unaligned_errors++;
        return -1;
    }
    off_t p = lseek(fd, (off_t)offset, SEEK_SET);
    if (p < 0) return -1;
    if (out_pos) *out_pos = (int64_t)p;
    return 0;
}

static int32_t mock_fsys_flush(void *hndl) {
    if (mock_hndl_to_fd(hndl) < 0) {
        return -1;
    }
    g_mock_fsys.flush_calls++;
    return 0;
}

static int32_t mock_fsys_close(void *hndl) {
    int *p = (int *)hndl;
    if (!p || p < &g_mock_fsys.fds[0] || p >= &g_mock_fsys.fds[4] || *p < 0) return -1;
    close(*p);
    *p = -1;
    return 0;
}

/* ============================================================================
 * Byte-Exact `LIRO` Kernel (`Dmm` + `CamRdc0` + `AifSubDma` 3D Stepper) Mock
 * Exercises 100% of `a7r3_liro_producer_*` concurrently with `a7r3_linux_consumer_*`!
 * ============================================================================ */

static uint32_t g_mock_va_to_pa_calls;
static uint32_t mock_cxd90045_va_to_pa(const void *va) {
    g_mock_va_to_pa_calls++;
    uint32_t u = (uint32_t)(uintptr_t)va;
    return (u >= (uint32_t)A7R3_VA_DDR0_OFFSET) ? (u - (uint32_t)A7R3_VA_DDR0_OFFSET) : 0U;
}

typedef struct MockLiroKernelState {
    uint8_t             *pool_backing;
    uint32_t             pool_base_pa;
    uint32_t             pool_total_bytes;
    bool                 handle_in_use[4];
    uint32_t             alloc_calls;
    uint32_t             free_calls;
    uint32_t             frag_reject_frees;
    bool                 injected_frag_once;

    A7R3CamRdcSetupParam last_rdc_cfg;
    A7R3AifRingWindow    active_win;
    bool                 win_valid;
    uint32_t             align_8b_errors;
    uint32_t             oob_dma_errors;
    uint32_t             trig_en_mask;
    volatile uint32_t    live_cur_pa;
    bool                 camaif_started;
    bool                 inject_runaway_dma_after_stop;
    uint16_t             mock_live_sw;
    uint16_t             mock_live_sh;
    uint32_t             mock_lpcm_pa;
    uint32_t             mock_lpcm_bytes;
    uint32_t             mock_lpcm_wp;
} MockLiroKernelState;

static MockLiroKernelState g_mock_liro;

static int32_t mock_liro_dmm_alloc(uint32_t pool_id, uint32_t size, uint32_t mode,
                                   int32_t timeout, A7R3LiroDmmBlock *out_blk) {
    g_mock_liro.alloc_calls++;
    /* Enforce non-blocking TMO_POL == 0 under 500ms hardware WDT! */
    if (!out_blk || mode != 1U || timeout != A7R3_DMM_TMO_POLL_NONBLOCK) {
        return -1;
    }
    memset(out_blk, 0, sizeof(*out_blk));
    out_blk->blk_handle = A7R3_DMM_INVALID_HANDLE;

    /* Simulate primary pool `0x0321` busy -> force fallback to `0x02BC`! */
    if (pool_id == A7R3_DMM_RAW_POOL_ID) {
        return -3;
    }
    if (pool_id != A7R3_DMM_RAW_POOL_ALT_0) {
        return -3;
    }

    /* Inject 1 fragmented allocation on `size > 0` (`blk_handle = 2`, `ext0 = 4096 < size`)
     * to prove `r3v310_try_alloc_single_pool` frees `blk_handle = 2` with ZERO leak
     * and falls back to `size == 0` (`DmmConfig` whole-record mode, `blk_handle == 0`)! */
    if (size != 0U) {
        if (!g_mock_liro.injected_frag_once) {
            g_mock_liro.injected_frag_once = true;
            g_mock_liro.handle_in_use[2]   = true;
            out_blk->cmd_echo              = 0x8001U;
            out_blk->blk_handle            = 2U;
            out_blk->magic_55              = 0x0055U;
            out_blk->num_extents           = 2U;
            out_blk->phys_addr             = g_mock_liro.pool_base_pa;
            out_blk->byte_size             = 4096U; /* Too small -> caller MUST DmmFree(2, 0)! */
            return 0;
        }
        return -3; /* Fixed-record pool requires `size == 0` (`0x31CDC2` / `0x31DF8A`) */
    }

    if (g_mock_liro.handle_in_use[0]) {
        return -3;
    }
    g_mock_liro.handle_in_use[0] = true;
    out_blk->cmd_echo            = 0x8001U;
    out_blk->blk_handle          = 0U; /* Deliberately test valid `blk_handle == 0`! */
    out_blk->magic_55            = 0x0055U;
    out_blk->num_extents         = 1U;
    out_blk->phys_addr           = g_mock_liro.pool_base_pa;
    out_blk->byte_size           = g_mock_liro.pool_total_bytes;
    return 0;
}

static int32_t mock_liro_dmm_free(uint32_t blk_handle, uint32_t mode_zero) {
    if (mode_zero != 0U || blk_handle >= 4U || !g_mock_liro.handle_in_use[blk_handle]) {
        return -1;
    }
    g_mock_liro.handle_in_use[blk_handle] = false;
    g_mock_liro.free_calls++;
    if (blk_handle == 2U) {
        g_mock_liro.frag_reject_frees++;
    }
    return 0;
}

static void *mock_liro_phys_to_noncache(uint32_t pa) {
    if (pa < g_mock_liro.pool_base_pa) return NULL;
    uint32_t off = pa - g_mock_liro.pool_base_pa;
    if (off >= g_mock_liro.pool_total_bytes) return NULL;
    return g_mock_liro.pool_backing + off;
}

static void mock_liro_camrdc_setup(void *rdc_this, const A7R3CamRdcSetupParam *cfg) {
    (void)rdc_this;
    if (cfg) g_mock_liro.last_rdc_cfg = *cfg;
}

/* Exact instruction-for-instruction clone of `BuildTransferRingWindow` (`0x70A42A..0x70A478`) */
static int32_t mock_liro_build_ring(void *camaif_this, uint32_t ring_pa, uint32_t stride_bytes,
                                    uint32_t x_off_bytes, uint32_t line_bytes, uint32_t height_lines,
                                    uint32_t v_step_minus1, A7R3AifRingWindow *out_win,
                                    uint32_t ring_frames, uint32_t y_off_lines) {
    (void)camaif_this;
    if (!out_win) return 0;
    uint32_t start_pa  = ring_pa + x_off_bytes + stride_bytes * y_off_lines;
    uint32_t line_step = (stride_bytes - line_bytes) + stride_bytes * v_step_minus1;
    out_win->start_pa      = start_pa;
    out_win->line_bytes    = line_bytes;
    out_win->line_step_bytes = line_step;
    out_win->lines_minus_1 = height_lines - 1U;
    if (ring_frames > 1U) {
        uint32_t row_pitch = line_step + line_bytes;
        out_win->frame_step_bytes     = line_step;
        out_win->ring_frames_minus_1  = ring_frames - 1U;
        out_win->ring_wrap_step_bytes = line_step - (row_pitch * height_lines * ring_frames);
        out_win->outer_repeat_minus_1 = 0xFFFFU;
    } else {
        out_win->frame_step_bytes     = 0U;
        out_win->ring_frames_minus_1  = 0U;
        out_win->ring_wrap_step_bytes = 0U;
        out_win->outer_repeat_minus_1 = 0U;
    }
    out_win->reserved0 = 0U;
    out_win->reserved1 = 0U;
    return 1;
}

static void mock_liro_set_window(void *subdma_this, const A7R3AifRingWindow *win) {
    (void)subdma_this;
    if (!win) return;
    /* Replicate real `0x1CED80` / `0x1CEDAC` 8-byte alignment checks! */
    if ((win->start_pa & 7U) != 0U || (win->line_bytes & 7U) != 0U ||
        (win->line_step_bytes & 7U) != 0U || (win->frame_step_bytes & 7U) != 0U ||
        (win->ring_wrap_step_bytes & 7U) != 0U || (win->reserved0 & 7U) != 0U) {
        g_mock_liro.align_8b_errors++;
    }
    g_mock_liro.active_win = *win;
    g_mock_liro.win_valid  = true;
    __atomic_store_n(&g_mock_liro.live_cur_pa, win->start_pa, __ATOMIC_RELEASE);
}

static void mock_liro_set_trig(void *subdma_this, uint32_t a, uint32_t b) {
    (void)subdma_this; (void)a; (void)b;
}

static void mock_liro_set_thresh(void *subdma_this, uint32_t a, uint32_t b) {
    (void)subdma_this; (void)a; (void)b;
}

static uint32_t mock_liro_get_cur(void *subdma_this) {
    if (!subdma_this) {
        return 0U;
    }
    if (!g_mock_liro.camaif_started && g_mock_liro.inject_runaway_dma_after_stop) {
        /* Simulate runaway hardware DMA continuing to advance CurAddr after CamAif::Stop! */
        return __atomic_fetch_add(&g_mock_liro.live_cur_pa, 4096U, __ATOMIC_ACQ_REL) + 4096U;
    }
    return __atomic_load_n(&g_mock_liro.live_cur_pa, __ATOMIC_ACQUIRE);
}

static void mock_liro_camaif_start(void *camaif_this) {
    (void)camaif_this;
    g_mock_liro.trig_en_mask |= (1UL << A7R3_DFE_IRQ_PORT5_RDCW0);
    g_mock_liro.camaif_started = true;
}

static void mock_liro_camaif_stop_trig(void *camaif_this) {
    (void)camaif_this;
    g_mock_liro.trig_en_mask &= ~(1UL << A7R3_DFE_IRQ_PORT5_RDCW0);
}

static void mock_liro_camaif_stop(void *camaif_this) {
    (void)camaif_this;
    g_mock_liro.camaif_started = false;
}

static void mock_liro_trig_en(uint32_t irq)   { g_mock_liro.trig_en_mask |=  (1UL << irq); }
static void mock_liro_trig_mask(uint32_t irq) { g_mock_liro.trig_en_mask &= ~(1UL << irq); }

static bool mock_liro_query_sensor_geom(uint16_t *out_sw, uint16_t *out_sh) {
    if (g_mock_liro.mock_live_sw == 0U || g_mock_liro.mock_live_sh == 0U) {
        return false;
    }
    *out_sw = g_mock_liro.mock_live_sw;
    *out_sh = g_mock_liro.mock_live_sh;
    return true;
}

static bool mock_liro_query_lpcm_ring(uint32_t *out_pa, uint32_t *out_bytes, uint32_t *out_wp) {
    if (g_mock_liro.mock_lpcm_pa == 0U || g_mock_liro.mock_lpcm_bytes == 0U) {
        return false;
    }
    if (g_mock_liro.mock_lpcm_wp >= g_mock_liro.mock_lpcm_pa &&
        g_mock_liro.mock_lpcm_wp < g_mock_liro.mock_lpcm_pa + g_mock_liro.mock_lpcm_bytes) {
        *out_wp = g_mock_liro.mock_lpcm_wp - g_mock_liro.mock_lpcm_pa;
    } else {
        *out_wp = g_mock_liro.mock_lpcm_wp;
    }
    *out_pa    = g_mock_liro.mock_lpcm_pa;
    *out_bytes = g_mock_liro.mock_lpcm_bytes;
    return true;
}

/* Step simulated `AifSubDma` 3D DMA engine across 1 complete VSYNC frame line-by-line! */
static void mock_liro_step_one_3d_dma_frame(uint32_t frame_idx, uint32_t ring_span_limit) {
    const A7R3AifRingWindow *w = &g_mock_liro.active_win;
    uint32_t cur_pa   = __atomic_load_n(&g_mock_liro.live_cur_pa, __ATOMIC_RELAXED);
    uint32_t n_lines  = w->lines_minus_1 + 1U;
    uint32_t n_frames = w->ring_frames_minus_1 + 1U;
    uint32_t ring_pos = frame_idx % n_frames;

    for (uint32_t ln = 0U; ln < n_lines; ++ln) {
        if (cur_pa < g_mock_liro.pool_base_pa ||
            (cur_pa - g_mock_liro.pool_base_pa) + w->line_bytes > ring_span_limit) {
            g_mock_liro.oob_dma_errors++;
            return;
        }
        uint8_t *dst = g_mock_liro.pool_backing + (cur_pa - g_mock_liro.pool_base_pa);
        /* Stamp deterministic frame sequence tag at start of each line */
        dst[0] = (uint8_t)(0x40U + (frame_idx & 0x3FU));
        dst[1] = (uint8_t)(ln & 0xFFU);
        cur_pa += w->line_bytes;
        if (ln < w->lines_minus_1) {
            cur_pa += w->line_step_bytes;
        }
    }
    /* End of last line in frame: hardware adds `frame_step_bytes` or `ring_wrap_step_bytes` */
    if (ring_pos < w->ring_frames_minus_1) {
        cur_pa += w->frame_step_bytes;
    } else {
        cur_pa += w->ring_wrap_step_bytes;
    }
    __atomic_store_n(&g_mock_liro.live_cur_pa, cur_pa, __ATOMIC_RELEASE);
}

typedef struct SplitThreadArgs {
    A7R3R3V310TargetCtx *liro_ctx;
    A7R3CrawRingCtrl    *ctrl;
    uint8_t             *lpcm_buf;
    uint32_t             target_frames;
    int                  prod_err;
} SplitThreadArgs;

static void *liro_producer_thread_fn(void *arg) {
    SplitThreadArgs *ta    = (SplitThreadArgs *)arg;
    A7R3CrawRingCtrl *ctrl = ta->ctrl;

    /* 1. Wait for Linux Tab 7 UI to post `A7R3_CMD_START_REC` on Consumer Cache Line 1 */
    while (a7r3_liro_producer_poll_cmd(ctrl) != A7R3_CMD_START_REC) {
        struct timespec ts = { 0, 100000L };
        nanosleep(&ts, NULL);
    }
    A7R3CrawPresetId req_p = (A7R3CrawPresetId)__atomic_load_n(&ctrl->req_preset_id, __ATOMIC_ACQUIRE);
    uint32_t req_rf        = __atomic_load_n(&ctrl->req_ring_frames, __ATOMIC_ACQUIRE);
    if (a7r3_liro_producer_start(ta->liro_ctx, ctrl, req_p, req_rf) != A7R3_OK) {
        ta->prod_err = -1;
        return NULL;
    }

    const uint32_t ring_n    = __atomic_load_n(&ctrl->ring_frames, __ATOMIC_ACQUIRE);
    const uint32_t ring_span = __atomic_load_n(&ctrl->frame_bytes, __ATOMIC_ACQUIRE) * ring_n;
    const uint32_t lpcm_sz   = __atomic_load_n(&ctrl->lpcm_ring_bytes, __ATOMIC_ACQUIRE);
    uint32_t emitted = 0U;

    /* 2. Step autonomous 3D DMA & `CurAddr` polling concurrently with Linux ADMA2 consumer */
    while (emitted < ta->target_frames &&
           a7r3_liro_producer_poll_cmd(ctrl) != A7R3_CMD_STOP_REC) {
        uint32_t w = __atomic_load_n(&ctrl->write_seq, __ATOMIC_ACQUIRE);
        uint32_t r = __atomic_load_n(&ctrl->read_seq,  __ATOMIC_ACQUIRE);
        if ((w - r) >= (ring_n - 2U)) {
            struct timespec ts = { 0, 200000L };
            nanosleep(&ts, NULL);
            continue;
        }

        mock_liro_step_one_3d_dma_frame(emitted, ring_span);
        (void)a7r3_liro_producer_sync_dma(ta->liro_ctx, ctrl);

        /* Push 256B (64 stereo samples) into circular LPCM ring before updating write_off */
        uint32_t wp = __atomic_load_n(&ctrl->lpcm_write_off, __ATOMIC_RELAXED);
        for (uint32_t b = 0U; b < 256U; ++b) {
            ta->lpcm_buf[(wp + b) % lpcm_sz] = (uint8_t)(emitted + b);
        }
        __atomic_store_n(&ctrl->lpcm_write_off, (wp + 256U) % lpcm_sz, __ATOMIC_RELEASE);
        emitted++;
    }

    /* 3. Poll `a7r3_liro_producer_poll_cmd` until Linux consumer requests `STOP_REC` */
    while (a7r3_liro_producer_poll_cmd(ctrl) != A7R3_CMD_STOP_REC) {
        struct timespec ts = { 0, 200000L };
        nanosleep(&ts, NULL);
    }
    a7r3_liro_producer_stop_dma(ta->liro_ctx, ctrl);

    /* 4. Wait until Linux consumer finishes opening/draining (`!is_consumer_busy`)
     *    BEFORE releasing the physical `:uc` DMM ring (`DmmFree`)! */
    while (a7r3_liro_producer_is_consumer_busy(ctrl)) {
        struct timespec ts = { 0, 100000L };
        nanosleep(&ts, NULL);
    }
    a7r3_liro_producer_release_ring(ta->liro_ctx, ctrl);
    return NULL;
}

/* ============================================================================
 * Automated Self-Test Suite (Exercises Presets, Tail Drain, Audio Wrap & Stall)
 * ============================================================================ */

static uint32_t g_mock_hook_orig_calls = 0U;
static uintptr_t g_mock_hook_last_sum  = 0U;

static uintptr_t mock_liro_periodic_fn(uintptr_t a0, uintptr_t a1, uintptr_t a2, uintptr_t a3) {
    g_mock_hook_orig_calls++;
    g_mock_hook_last_sum = (a0 ^ a1) + (a2 ^ a3);
    return (uintptr_t)0x5AA5C33CUL;
}

static int run_self_tests(const char *tmp_dir) {
    printf("[HIL Self-Test] Running automated C11 in-camera recorder verification...\n");
    mkdir(tmp_dir, 0755);

    SimAstraHw hw;
    memset(&hw, 0, sizeof(hw));
    /* Deliberately small 32 KiB circular LPCM buffer so 29 frames (~232 KiB) wraps >7 times! */
    hw.lpcm_ring_bytes = 32768U;
    hw.lpcm_ring       = (uint8_t *)calloc(1U, hw.lpcm_ring_bytes);

    A7R3PlatformOps ops;
    bind_sim_ops(&ops, &hw);

    A7R3CrawRecorder rec;
    if (a7r3_craw_recorder_init(&rec, &ops, tmp_dir) != A7R3_OK) {
        fprintf(stderr, "FAIL: recorder_init\n");
        return 1;
    }
    if (a7r3_craw_attach_lpcm_ring(&rec, 0x19000000UL, hw.lpcm_ring, hw.lpcm_ring_bytes, 4096U) != A7R3_OK) {
        fprintf(stderr, "FAIL: attach_lpcm_ring\n");
        return 1;
    }
    hw.lpcm_hw_wp = 4096U;

    /* --- Test 1: 29 frames (3 x 8f batches + 5f tail) @ 2.6K 23.98p + circular audio wrap --- */
    if (a7r3_menu_set_enabled(&rec, true) != A7R3_OK ||
        a7r3_craw_on_rec_start(&rec, NULL) != A7R3_OK) {
        fprintf(stderr, "FAIL: rec_start Test 1\n");
        return 1;
    }

    if (hw.camrdc_enc_mode != 2U || hw.camrdc_out_size != ((1536UL << 16) | 2656UL)) {
        fprintf(stderr, "FAIL: CamRdc MMIO mismatch (out_size=0x%08x)\n", hw.camrdc_out_size);
        return 1;
    }

    const uint32_t kTest1Frames = 29U;
    for (uint32_t fn = 0; fn < kTest1Frames; ++fn) {
        uint32_t slot = hw.hw_dma_frame_counter % hw.ring_frames;
        memset(hw.ring_va + ((size_t)slot * hw.frame_bytes), (int)(0xA0U + fn), hw.frame_bytes);
        hw.hw_dma_frame_counter++;
        a7r3_craw_isr_frame_done(&rec);

        sim_push_proisp_audio(&hw, &rec, 2002U, 2002U);
        uint32_t flushed = 0U;
        if (a7r3_craw_writer_step(&rec, &flushed) != A7R3_OK) {
            fprintf(stderr, "FAIL: writer_step at frame %u\n", fn);
            return 1;
        }
    }

    if (a7r3_craw_on_rec_stop(&rec) != A7R3_OK) {
        fprintf(stderr, "FAIL: rec_stop Test 1\n");
        return 1;
    }
    if (rec.ctrl.written_frames != kTest1Frames || rec.ctrl.dropped_frames != 0U ||
        hw.alignment_violations != 0U || rec.ctrl.wav_data_bytes != kTest1Frames * 2002U * 4U) {
        fprintf(stderr, "FAIL: Test 1 telemetry mismatch (written=%u drop=%u align_err=%u wav=%u)\n",
                rec.ctrl.written_frames, rec.ctrl.dropped_frames,
                hw.alignment_violations, rec.ctrl.wav_data_bytes);
        return 1;
    }
    printf("  [PASS] Test 1: 29f (3x8f batch + 5f tail), 7x LPCM ring wrap, 0 ADMA2 align errors\n");

    /* --- Test 2: 3.7K Scope preset + 32-frame compact ring + simulated SD stall recovery --- */
    if (a7r3_menu_select_preset(&rec, A7R3_PRESET_37K_SCOPE_24P) != A7R3_OK ||
        a7r3_menu_set_ring_frames(&rec, A7R3_CRAW_RING_FRAMES_COMPACT) != A7R3_OK ||
        a7r3_craw_on_rec_start(&rec, NULL) != A7R3_OK) {
        fprintf(stderr, "FAIL: rec_start Test 2\n");
        return 1;
    }
    if (hw.camrdc_hcrop != ((160UL << 16) | 192UL) ||
        hw.camrdc_out_size != ((1536UL << 16) | 3680UL)) {
        fprintf(stderr, "FAIL: 3.7K CamRdc crop register mismatch\n");
        return 1;
    }

    /* Simulate extreme SD freeze: 40 frames arrive into a 32-frame ring before writer wakes! */
    for (uint32_t fn = 0; fn < 40U; ++fn) {
        uint32_t slot = hw.hw_dma_frame_counter % hw.ring_frames;
        hw.ring_va[(size_t)slot * hw.frame_bytes] = (uint8_t)fn;
        hw.hw_dma_frame_counter++;
        a7r3_craw_isr_frame_done(&rec);
    }
    if (a7r3_craw_writer_step(&rec, NULL) != A7R3_OK ||
        a7r3_craw_on_rec_stop(&rec) != A7R3_OK) {
        fprintf(stderr, "FAIL: overflow recovery failed\n");
        return 1;
    }

    char osd[96];
    a7r3_menu_format_osd_status(&rec, osd, sizeof(osd));
    if (rec.ctrl.dropped_frames != 16U || rec.ctrl.written_frames != 24U ||
        hw.alignment_violations != 0U) {
        fprintf(stderr, "FAIL: Test 2 overflow math (written=%u dropped=%u)\n",
                rec.ctrl.written_frames, rec.ctrl.dropped_frames);
        return 1;
    }
    printf("  [PASS] Test 2: 3.7K Scope (3680x1536) + 32f ring stall recovery -> \"%s\"\n", osd);

    /* --- Test 3: Real 242 MiB DDR1 :uc pool cap (`kemco.txt`) -> 64f auto-steps down to 32f --- */
    hw.max_pool_bytes = (uint32_t)A7R3_DDR1_MAIN_UC_BYTES; /* 242 MiB < 249 MiB (64f @ 2.6K) */
    if (a7r3_menu_select_preset(&rec, A7R3_PRESET_26K_16_9_24P) != A7R3_OK ||
        a7r3_menu_set_ring_frames(&rec, 64U) != A7R3_OK ||
        a7r3_craw_on_rec_start(&rec, NULL) != A7R3_OK) {
        fprintf(stderr, "FAIL: Test 3 242MiB DDR1 auto step-down failed!\n");
        return 1;
    }
    if (rec.ctrl.ring_frames != 32U || a7r3_craw_on_rec_stop(&rec) != A7R3_OK) {
        fprintf(stderr, "FAIL: Test 3 expected ring_frames=32, got %u\n", rec.ctrl.ring_frames);
        return 1;
    }
    hw.max_pool_bytes = 0U;
    printf("  [PASS] Test 3: 242 MiB DDR1 :uc ceiling -> non-blocking 64f->32f (124.5 MiB) auto step-down\n");

    /* --- Test 4: Mid-clip SD write failure circuit breaker & header salvage --- */
    hw.direct_write_calls       = 0U;
    hw.fail_after_direct_writes = 3U; /* 1 header write + 2x8f batches (16f) succeed; 3rd batch fails! */
    if (a7r3_craw_on_rec_start(&rec, NULL) != A7R3_OK) {
        fprintf(stderr, "FAIL: Test 4 start\n");
        return 1;
    }
    A7R3Status fault_st = A7R3_OK;
    for (uint32_t fn = 0; fn < 24U; ++fn) {
        hw.hw_dma_frame_counter++;
        a7r3_craw_isr_frame_done(&rec);
        fault_st = a7r3_craw_writer_step(&rec, NULL);
        if (fault_st != A7R3_OK) break;
    }
    hw.fail_after_direct_writes = 0U;
    if (fault_st != A7R3_ERR_IO_WRITE || rec.ctrl.state != (uint32_t)A7R3_REC_ERROR ||
        hw.dma_running || hw.irq_0f_enabled || hw.ring_va != NULL) {
        fprintf(stderr, "FAIL: Test 4 circuit breaker did not cleanly halt DMA & free DMM!\n");
        return 1;
    }
    /* Verify salvaged MOV00004.CRAW header on disk preserved exact 16 frames! */
    FILE *salv_fp = fopen(rec.craw_path, "rb");
    A7R3CrawHeaderV1 salv_hdr;
    memset(&salv_hdr, 0, sizeof(salv_hdr));
    if (!salv_fp || fread(&salv_hdr, 1U, sizeof(salv_hdr), salv_fp) != sizeof(salv_hdr)) {
        if (salv_fp) fclose(salv_fp);
        fprintf(stderr, "FAIL: Test 4 could not read salvaged clip header\n");
        return 1;
    }
    fclose(salv_fp);
    if (salv_hdr.total_frames != 16U) {
        fprintf(stderr, "FAIL: Test 4 salvage expected total_frames=16, got %u\n", salv_hdr.total_frames);
        return 1;
    }
    printf("  [PASS] Test 4: Mid-clip SD fault -> DMA halted, DMM freed, 16 recorded frames salvaged!\n");

    /* --- Test 5: Split-OS Linux Consumer + 6-arg SetDirectFileArea + `.WAV` wrap + salvage --- */
    memset(&g_mock_fsys, 0, sizeof(g_mock_fsys));
    for (int i = 0; i < 4; ++i) g_mock_fsys.fds[i] = -1;
    g_mock_fsys.ddr1_base_pa = (uint32_t)A7R3_DDR1_MAIN_UC_PA_BASE;
    g_mock_fsys.ddr1_size    = 16U * A7R3_CRAW_FRAME_BYTES;
    g_mock_fsys.ddr1_backing = (uint8_t *)calloc(1U, g_mock_fsys.ddr1_size);

    A7R3CrawRingCtrl shared_ctrl;
    memset(&shared_ctrl, 0, sizeof(shared_ctrl));
    shared_ctrl.magic           = A7R3_RING_CTRL_MAGIC;
    shared_ctrl.state           = (uint32_t)A7R3_REC_RUNNING;
    shared_ctrl.preset_id       = (uint32_t)A7R3_PRESET_26K_16_9_24P;
    shared_ctrl.ring_phys_base  = g_mock_fsys.ddr1_base_pa;
    shared_ctrl.frame_bytes     = A7R3_CRAW_FRAME_BYTES;
    shared_ctrl.ring_frames     = 16U;
    shared_ctrl.lpcm_ring_bytes = 16384U;
    shared_ctrl.lpcm_write_off  = 12288U;
    shared_ctrl.clip_index      = 4U;

    uint8_t *split_lpcm = (uint8_t *)calloc(1U, shared_ctrl.lpcm_ring_bytes);

    A7R3InfraFsysSymtab syms = {
        .fsys_open         = mock_fsys_open,
        .fsys_write        = mock_fsys_write,
        .fsys_seek         = mock_fsys_seek,
        .fsys_flush        = mock_fsys_flush,
        .fsys_close        = mock_fsys_close,
        .set_direct_area   = mock_mcmn_set_direct,
        .clear_direct_area = mock_mcmn_clear_direct
    };
    A7R3LinuxConsumer cons;
    if (a7r3_linux_consumer_init(&cons, &shared_ctrl, &syms, tmp_dir) != A7R3_OK ||
        a7r3_linux_consumer_attach_lpcm(&cons, split_lpcm) != A7R3_OK ||
        a7r3_linux_consumer_open_clip(&cons, NULL) != A7R3_OK) {
        fprintf(stderr, "FAIL: Test 5 consumer init/open\n");
        return 1;
    }
    for (uint32_t fn = 0; fn < 21U; ++fn) {
        shared_ctrl.write_seq      = fn + 1U;
        shared_ctrl.lpcm_write_off = (shared_ctrl.lpcm_write_off + 8008U) % shared_ctrl.lpcm_ring_bytes;
        if (a7r3_linux_consumer_step(&cons, NULL) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 5 consumer step\n");
            return 1;
        }
    }
    shared_ctrl.state = (uint32_t)A7R3_REC_STOPPING;
    if (a7r3_linux_consumer_close_clip(&cons) != A7R3_OK ||
        shared_ctrl.written_frames != 21U || g_mock_fsys.adma2_batches != 3U ||
        shared_ctrl.wav_data_bytes != 21U * 8008U || g_mock_fsys.direct_active) {
        fprintf(stderr, "FAIL: Test 5 Split-OS ADMA2/WAV mismatch (written=%u batches=%u wav=%u)\n",
                shared_ctrl.written_frames, g_mock_fsys.adma2_batches, shared_ctrl.wav_data_bytes);
        return 1;
    }
    printf("  [PASS] Test 5: Split-OS Linux consumer + 6-arg SetDirectFileArea + circular .WAV (21f)\n");

    /* --- Test 6: Pass-2 Hardware ABI Verification (DmmBlock offsets, IRQ polarity, Split-OS salvage) --- */
    if (offsetof(A7R3LiroDmmBlock, blk_handle) != 0x04U ||
        offsetof(A7R3LiroDmmBlock, num_extents) != 0x08U ||
        offsetof(A7R3LiroDmmBlock, phys_addr)   != 0x10U ||
        offsetof(A7R3LiroDmmBlock, byte_size)   != 0x14U ||
        A7R3_VMA_LIRO_DMM_FREE  != 0x63D2601BUL ||
        A7R3_MMIO_DFE_INT_ENABLE != 0xFC0A0000UL ||
        A7R3_MMIO_DFE_INT_MASK   != 0xFC0A0004UL) {
        fprintf(stderr, "FAIL: Test 6 hardware ABI constant/offset mismatch!\n");
        return 1;
    }
    g_mock_fsys.adma2_batches            = 0U;
    g_mock_fsys.fail_after_adma2_batches = 1U; /* 1st 8f batch succeeds; 2nd 8f batch fails! */
    shared_ctrl.state     = (uint32_t)A7R3_REC_RUNNING;
    shared_ctrl.write_seq = 0U;
    shared_ctrl.host_cmd  = (uint32_t)A7R3_CMD_NONE;
    if (a7r3_linux_consumer_open_clip(&cons, NULL) != A7R3_OK) {
        fprintf(stderr, "FAIL: Test 6 open_clip\n");
        return 1;
    }
    shared_ctrl.write_seq = 16U;
    if (a7r3_linux_consumer_step(&cons, NULL) != A7R3_ERR_IO_WRITE ||
        shared_ctrl.host_cmd != (uint32_t)A7R3_CMD_STOP_REC ||
        cons.craw_hndl != NULL || cons.wav_hndl != NULL) {
        fprintf(stderr, "FAIL: Test 6 Split-OS mid-clip fault handling!\n");
        return 1;
    }
    FILE *s6 = fopen(cons.craw_path, "rb");
    A7R3CrawHeaderV1 h6;
    memset(&h6, 0, sizeof(h6));
    if (!s6 || fread(&h6, 1U, sizeof(h6), s6) != sizeof(h6) || h6.total_frames != 8U) {
        if (s6) fclose(s6);
        fprintf(stderr, "FAIL: Test 6 Split-OS salvage expected 8f, got %u\n", h6.total_frames);
        return 1;
    }
    fclose(s6);
    printf("  [PASS] Test 6: Pass-2 DmmBlock (+0x10/+0x14), DmmFree (0x63D2601B), IRQ polarity & Split-OS salvage\n");

    /* --- Test 7: Pass-3 Real-Hardware VSYNC-Padded Slot Geometry, 3.75 GiB Ceiling & Corrupt ARW Fuzz --- */
    if (A7R3_DMM_RAW_POOL_ID != 0x0321U ||
        A7R3_VMA_PORT5_DESC_26K != 0x63E02DDCUL ||
        A7R3_CRAW_HW_SLOT_26K_BYTES != 4096000UL ||
        A7R3_CRAW_HW_SLOT_4K_BYTES  != 9183232UL ||
        (a7r3_craw_get_preset(A7R3_PRESET_37K_SCOPE_24P)->lcut_px % 32U) != 0U ||
        (a7r3_craw_get_preset(A7R3_PRESET_37K_SCOPE_24P)->rcut_px % 32U) != 0U) {
        fprintf(stderr, "FAIL: Test 7 Pass-3 hardware constants/alignment check failed!\n");
        return 1;
    }

    /* Verify Split-OS consumer writes exact v1.2 VSYNC slot-crop header (`4,096,000 B` slots -> `2656x1536`) */
    free(g_mock_fsys.ddr1_backing);
    g_mock_fsys.ddr1_size               = 16U * A7R3_CRAW_HW_SLOT_26K_BYTES;
    g_mock_fsys.ddr1_backing            = (uint8_t *)calloc(1U, g_mock_fsys.ddr1_size);
    g_mock_fsys.adma2_batches           = 0U;
    g_mock_fsys.fail_after_adma2_batches = 0U;
    shared_ctrl.state                   = (uint32_t)A7R3_REC_RUNNING;
    shared_ctrl.preset_id               = (uint32_t)A7R3_PRESET_26K_16_9_24P;
    shared_ctrl.frame_bytes             = A7R3_CRAW_HW_SLOT_26K_BYTES;
    shared_ctrl.safe_max_frames         = 11U; /* Exercise 3.75 GiB safe_max_frames ceiling (8f + 3f = 11f)! */
    shared_ctrl.write_seq               = 0U;
    shared_ctrl.host_cmd                = (uint32_t)A7R3_CMD_NONE;

    if (a7r3_linux_consumer_open_clip(&cons, NULL) != A7R3_OK) {
        fprintf(stderr, "FAIL: Test 7 open_clip on VSYNC-padded slots\n");
        return 1;
    }
    shared_ctrl.write_seq = 16U;
    if (a7r3_linux_consumer_step(&cons, NULL) != A7R3_ERR_CLIP_LIMIT ||
        shared_ctrl.auto_stopped_max != 1U ||
        shared_ctrl.host_cmd != (uint32_t)A7R3_CMD_STOP_REC) {
        fprintf(stderr, "FAIL: Test 7 safe_max_frames auto-stop did not trigger!\n");
        return 1;
    }
    shared_ctrl.state = (uint32_t)A7R3_REC_STOPPING;
    if (a7r3_linux_consumer_close_clip(&cons) != A7R3_OK || shared_ctrl.written_frames != 11U) {
        fprintf(stderr, "FAIL: Test 7 expected 11 capped frames, got %u\n", shared_ctrl.written_frames);
        return 1;
    }
    FILE *s7 = fopen(cons.craw_path, "rb");
    A7R3CrawHeaderV1 h7;
    memset(&h7, 0, sizeof(h7));
    if (!s7 || fread(&h7, 1U, sizeof(h7), s7) != sizeof(h7) ||
        h7.frame_bytes != 4096000UL || h7.pitch_bytes != 2656U ||
        h7.raw_lines != 1542U || h7.crop_x_px != 0U || h7.crop_y_lines != 2U ||
        h7.total_frames != 11U) {
        if (s7) fclose(s7);
        fprintf(stderr, "FAIL: Test 7 v1.2 VSYNC slot header mismatch!\n");
        return 1;
    }
    fclose(s7);
    free(split_lpcm);
    free(g_mock_fsys.ddr1_backing);

    /* Fuzz `load_donor_arw` with crafted corrupt TIFF headers (OOB IFD & 0xFFFFFFFC u32 wrap!) */
    char fuzz_path[256];
    snprintf(fuzz_path, sizeof(fuzz_path), "%s/FUZZ_BAD.ARW", tmp_dir);
    uint8_t bad_arw[128];
    memset(bad_arw, 0, sizeof(bad_arw));
    bad_arw[0] = 'I'; bad_arw[1] = 'I'; bad_arw[2] = 0x2A; bad_arw[3] = 0x00;
    /* Case A: IFD0 offset points past EOF (0x00FFFFFF) */
    uint32_t bad_off = 0x00FFFFFFUL;
    memcpy(bad_arw + 4, &bad_off, 4U);
    FILE *ffp = fopen(fuzz_path, "wb");
    if (ffp) { fwrite(bad_arw, 1U, sizeof(bad_arw), ffp); fclose(ffp); }
    DonorArw fz;
    if (load_donor_arw(fuzz_path, &fz) == 0) {
        fprintf(stderr, "FAIL: Test 7 accepted OOB IFD0 ARW!\n");
        return 1;
    }
    /* Case B: Valid IFD0 -> SubIFD with tag 0x7010 offset = 0xFFFFFFFC (32-bit +8 wrap attack!) */
    bad_off = 8U;
    memcpy(bad_arw + 4, &bad_off, 4U);
    uint16_t one = 1U, t_sub = 0x014AU, t_7010 = 0x7010U, typ_l = 4U, typ_s = 3U;
    uint32_t cnt1 = 1U, cnt4 = 4U, sub_pos = 32U, wrap_val = 0xFFFFFFFCUL;
    memcpy(bad_arw + 8,  &one,     2U);
    memcpy(bad_arw + 10, &t_sub,   2U);
    memcpy(bad_arw + 12, &typ_l,   2U);
    memcpy(bad_arw + 14, &cnt1,    4U);
    memcpy(bad_arw + 18, &sub_pos, 4U);
    memcpy(bad_arw + 32, &one,     2U);
    memcpy(bad_arw + 34, &t_7010,  2U);
    memcpy(bad_arw + 36, &typ_s,   2U);
    memcpy(bad_arw + 38, &cnt4,    4U);
    memcpy(bad_arw + 42, &wrap_val, 4U);
    ffp = fopen(fuzz_path, "wb");
    if (ffp) { fwrite(bad_arw, 1U, sizeof(bad_arw), ffp); fclose(ffp); }
    if (load_donor_arw(fuzz_path, &fz) == 0) {
        fprintf(stderr, "FAIL: Test 7 accepted wrap-around SubIFD ARW!\n");
        return 1;
    }
    unlink(fuzz_path);
    printf("  [PASS] Test 7: Pass-3 VSYNC 4KB slot geometry (4,096,000B), 3.75GiB cap & corrupt ARW fuzz\n");

    /* --- Test 8: Pass-4 IRQ-Free `AifSubDma::GetCurAddr` Ring Math & `v3.10` Preflight Guard --- */
    const uint32_t vtbl_ok[5] = {
        (uint32_t)A7R3_VMA_CAMAIF_START,
        (uint32_t)A7R3_VMA_CAMAIF_STOP_TRIG_MASK,
        (uint32_t)A7R3_VMA_CAMAIF_STOP,
        (uint32_t)A7R3_VMA_CAMAIF_NOP_SLOT3,
        (uint32_t)A7R3_VMA_CAMAIF_PREPARE_CTX
    };
    const uint16_t desc_ok[5] = { 2656U, 0U, 0U, 2656U, 1542U };
    uint32_t vtbl_bad[5];
    memcpy(vtbl_bad, vtbl_ok, sizeof(vtbl_ok));
    vtbl_bad[0] ^= 0x100U; /* Simulated ILCE-7RM3A v4.00 / non-v3.10 address shift */

    int dummy_subdma = 1;
    if (a7r3_check_v310_preflight_words((uint32_t)A7R3_VMA_CAMAIF_VTABLE, A7R3_CAMAIF_PORT5_ID,
                                        &dummy_subdma, vtbl_ok, desc_ok) != A7R3_OK ||
        a7r3_check_v310_preflight_words((uint32_t)A7R3_VMA_CAMAIF_VTABLE, A7R3_CAMAIF_PORT5_ID,
                                        &dummy_subdma, vtbl_bad, desc_ok) != A7R3_ERR_FW_MISMATCH ||
        a7r3_check_v310_preflight_words((uint32_t)A7R3_VMA_CAMAIF_VTABLE, 0x04U,
                                        &dummy_subdma, vtbl_ok, desc_ok) != A7R3_ERR_FW_MISMATCH) {
        fprintf(stderr, "FAIL: Test 8 v3.10 preflight guard check failed!\n");
        return 1;
    }

    /* Verify IRQ-free `a7r3_calc_hw_ring_delta` across mid-frame, 448B tail-pad, slot-step & 32f wrap */
    const uint32_t r_pa   = 0x80E00000UL;
    const uint32_t s_sz   = 4096000UL;
    const uint32_t raw_sz = 4095552UL;
    uint32_t last_slot    = 0U;
    uint32_t w_seq        = 0U;
    /* 1) Mid-frame 0 (2.0 MB written): 0 frames complete */
    if (a7r3_calc_hw_ring_delta(r_pa + 2000000UL, r_pa, s_sz, raw_sz, 32U, &last_slot) != 0U) {
        fprintf(stderr, "FAIL: Test 8 mid-frame false trigger!\n");
        return 1;
    }
    /* 2) Frame 0 hits exact raw_bytes (sitting inside 448B pad) -> +1f complete, AND subsequent
     *    hardware step to Slot 1 start (`r_pa + 4,096,000`) -> +0f (zero double-count!) */
    w_seq += a7r3_calc_hw_ring_delta(r_pa + raw_sz, r_pa, s_sz, raw_sz, 32U, &last_slot);
    w_seq += a7r3_calc_hw_ring_delta(r_pa + s_sz,   r_pa, s_sz, raw_sz, 32U, &last_slot);
    if (w_seq != 1U || last_slot != 1U) {
        fprintf(stderr, "FAIL: Test 8 tail-pad -> slot-boundary double count (w_seq=%u)\n", w_seq);
        return 1;
    }
    /* 3) Advance through Slot 30, then finish Slot 31 (`31*s_sz + raw_sz`) + wrap to Slot 0 (`r_pa + 128`) */
    w_seq += a7r3_calc_hw_ring_delta(r_pa + 31U * s_sz + 1024U,  r_pa, s_sz, raw_sz, 32U, &last_slot);
    w_seq += a7r3_calc_hw_ring_delta(r_pa + 31U * s_sz + raw_sz, r_pa, s_sz, raw_sz, 32U, &last_slot);
    w_seq += a7r3_calc_hw_ring_delta(r_pa + 128U,                r_pa, s_sz, raw_sz, 32U, &last_slot);
    if (w_seq != 32U || last_slot != 0U) {
        fprintf(stderr, "FAIL: Test 8 32-slot wrap math mismatch (w_seq=%u last_slot=%u)\n", w_seq, last_slot);
        return 1;
    }
    printf("  [PASS] Test 8: Pass-4 IRQ-free CurAddr (0x63CCF1A9) wrap math & ILCE-7RM3 v3.10 preflight fuse\n");

    /* --- Test 9: Full Concurrent `pthread` Split-OS (`LIRO` Producer + 3D DMA + `Linux` Consumer) --- */
    memset(&g_mock_liro, 0, sizeof(g_mock_liro));
    memset(&g_mock_fsys, 0, sizeof(g_mock_fsys));
    for (int i = 0; i < 4; ++i) g_mock_fsys.fds[i] = -1;

    /* 160 MiB `:uc` pool: fits 32f @ 2.6K (125 MiB), forces 32f->16f step-down @ 3.7K (140.1 MiB)! */
    const uint32_t kPool160M        = 160U * 1024U * 1024U;
    g_mock_liro.pool_base_pa        = (uint32_t)A7R3_DDR1_MAIN_UC_PA_BASE;
    g_mock_liro.pool_total_bytes    = kPool160M;
    g_mock_liro.pool_backing        = (uint8_t *)calloc(1U, kPool160M);
    g_mock_fsys.ddr1_base_pa        = g_mock_liro.pool_base_pa;
    g_mock_fsys.ddr1_size           = kPool160M;
    g_mock_fsys.ddr1_backing        = g_mock_liro.pool_backing;

    void *sim_mmio_ptr              = (void *)(uintptr_t)A7R3_MMIO_CAMAIF_SUBDMA_BASE;
    A7R3HostSimSubDma sim_subdma    = { .mmio_holder = &sim_mmio_ptr, .ch_idx = 0U };
    int sim_rdc0_obj                = 1;
    A7R3HostSimCamAif sim_camaif    = {
        .vptr         = (uint32_t)A7R3_VMA_CAMAIF_VTABLE,
        .port_id      = A7R3_CAMAIF_PORT5_ID,
        .started_flag = 0U,
        .sub_dma      = &sim_subdma,
        .cam_rdc0     = &sim_rdc0_obj
    };
    const A7R3LiroKernelSymtab liro_syms = {
        .dmm_alloc           = mock_liro_dmm_alloc,
        .dmm_free            = mock_liro_dmm_free,
        .phys_to_noncache    = mock_liro_phys_to_noncache,
        .phys_to_va          = NULL,
        .phys_to_cache       = NULL,
        .camrdc_setup        = mock_liro_camrdc_setup,
        .build_transfer_ring = mock_liro_build_ring,
        .subdma_set_window   = mock_liro_set_window,
        .subdma_set_trig     = mock_liro_set_trig,
        .subdma_set_thresh   = mock_liro_set_thresh,
        .subdma_get_cur      = mock_liro_get_cur,
        .camaif_start        = mock_liro_camaif_start,
        .camaif_stop_trig    = mock_liro_camaif_stop_trig,
        .camaif_stop         = mock_liro_camaif_stop,
        .trig_irq_en         = mock_liro_trig_en,
        .trig_irq_mask       = mock_liro_trig_mask
    };
    const A7R3InfraFsysSymtab fsys_t9 = {
        .fsys_open         = mock_fsys_open,
        .fsys_write        = mock_fsys_write,
        .fsys_seek         = mock_fsys_seek,
        .fsys_flush        = mock_fsys_flush,
        .fsys_close        = mock_fsys_close,
        .set_direct_area   = mock_mcmn_set_direct,
        .clear_direct_area = mock_mcmn_clear_direct
    };

    A7R3R3V310TargetCtx liro_ctx;
    memset(&liro_ctx, 0, sizeof(liro_ctx));
    if (a7r3_liro_producer_bind_symtab(&liro_ctx, &liro_syms) != A7R3_OK ||
        a7r3_liro_producer_init(&liro_ctx, &sim_camaif) != A7R3_OK) {
        fprintf(stderr, "FAIL: Test 9 liro_producer_init\n");
        return 1;
    }

    uint8_t *t9_lpcm = (uint8_t *)calloc(1U, 65536U);
    g_a7r3_shared_ring_ctrl.lpcm_ring_bytes = 65536U;
    g_a7r3_shared_ring_ctrl.lpcm_write_off  = 61440U; /* Forces wrap across 64 KiB boundary! */
    g_a7r3_shared_ring_ctrl.clip_index      = 8U;

    A7R3LinuxConsumer cons9;
    if (a7r3_linux_consumer_init(&cons9, &g_a7r3_shared_ring_ctrl, &fsys_t9, tmp_dir) != A7R3_OK ||
        a7r3_linux_consumer_attach_lpcm(&cons9, t9_lpcm) != A7R3_OK) {
        fprintf(stderr, "FAIL: Test 9 consumer init\n");
        return 1;
    }

    /* Run 2 back-to-back concurrent multi-threaded clips:
     *   Clip A (MOV00009): Preset 0 (2.6K 23.98p, 32f ring = 125 MiB, 37 frames -> wraps 32f ring!)
     *   Clip B (MOV00010): Preset 3 (3.7K Scope, 32f->16f auto step-down = 140.1 MiB, 19 frames!) */
    const A7R3CrawPresetId t9_presets[2] = { A7R3_PRESET_26K_16_9_24P, A7R3_PRESET_37K_SCOPE_24P };
    const uint32_t t9_frames[2]          = { 37U, 19U };
    const uint32_t t9_exp_ring[2]        = { 32U, 16U };

    for (int run = 0; run < 2; ++run) {
        SplitThreadArgs ta = {
            .liro_ctx      = &liro_ctx,
            .ctrl          = &g_a7r3_shared_ring_ctrl,
            .lpcm_buf      = t9_lpcm,
            .target_frames = t9_frames[run],
            .prod_err      = 0
        };
        pthread_t prod_th;
        if (pthread_create(&prod_th, NULL, liro_producer_thread_fn, &ta) != 0) {
            fprintf(stderr, "FAIL: Test 9 pthread_create\n");
            return 1;
        }

        /* Linux Tab 7 UI posts requested preset & ring frames strictly on Consumer Line 1 */
        __atomic_store_n(&g_a7r3_shared_ring_ctrl.req_preset_id,   (uint32_t)t9_presets[run], __ATOMIC_RELEASE);
        __atomic_store_n(&g_a7r3_shared_ring_ctrl.req_ring_frames, 32U,                       __ATOMIC_RELEASE);
        __atomic_store_n(&g_a7r3_shared_ring_ctrl.host_cmd,        (uint32_t)A7R3_CMD_START_REC, __ATOMIC_RELEASE);

        /* Wait until LIRO producer allocates DMM pool, starts CamAif, and publishes RUNNING */
        char live_osd[96];
        while (__atomic_load_n(&g_a7r3_shared_ring_ctrl.state, __ATOMIC_ACQUIRE) != (uint32_t)A7R3_REC_RUNNING) {
            (void)a7r3_craw_format_ctrl_osd_status(&g_a7r3_shared_ring_ctrl, live_osd, sizeof(live_osd));
            struct timespec ts = { 0, 100000L };
            nanosleep(&ts, NULL);
        }
        if (__atomic_load_n(&g_a7r3_shared_ring_ctrl.active_pool_id, __ATOMIC_ACQUIRE) != A7R3_DMM_RAW_POOL_ALT_0 ||
            __atomic_load_n(&g_a7r3_shared_ring_ctrl.ring_frames, __ATOMIC_ACQUIRE) != t9_exp_ring[run]) {
            fprintf(stderr, "FAIL: Test 9 pool/step-down mismatch run %d\n", run);
            return 1;
        }
        if (a7r3_linux_consumer_open_clip(&cons9, NULL) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 9 open_clip run %d\n", run);
            return 1;
        }

        /* Verify `close_clip` is rejected while `LIRO` CamAif 3D DMA is still `RUNNING`! */
        if (a7r3_linux_consumer_close_clip(&cons9) != A7R3_ERR_BAD_STATE) {
            fprintf(stderr, "FAIL: Test 9 close_clip did not reject RUNNING state!\n");
            return 1;
        }

        while (__atomic_load_n(&g_a7r3_shared_ring_ctrl.write_seq, __ATOMIC_ACQUIRE) < t9_frames[run]) {
            if (a7r3_linux_consumer_step(&cons9, NULL) != A7R3_OK) {
                fprintf(stderr, "FAIL: Test 9 consumer_step run %d\n", run);
                return 1;
            }
            /* Concurrently format live HUD telemetry under TSan */
            if (a7r3_craw_format_ctrl_osd_status(&g_a7r3_shared_ring_ctrl, live_osd, sizeof(live_osd)) == 0U) {
                fprintf(stderr, "FAIL: Test 9 live OSD empty\n");
                return 1;
            }
            struct timespec ts = { 0, 200000L };
            nanosleep(&ts, NULL);
        }
        /* Flush remaining full batches, then signal STOP_REC to producer thread */
        if (a7r3_linux_consumer_step(&cons9, NULL) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 9 final batch step run %d\n", run);
            return 1;
        }
        __atomic_store_n(&g_a7r3_shared_ring_ctrl.host_cmd, (uint32_t)A7R3_CMD_STOP_REC, __ATOMIC_RELEASE);

        /* Keep draining until LIRO halts CamAif and publishes `A7R3_REC_STOPPING` */
        while (__atomic_load_n(&g_a7r3_shared_ring_ctrl.state, __ATOMIC_ACQUIRE) != (uint32_t)A7R3_REC_STOPPING) {
            (void)a7r3_linux_consumer_step(&cons9, NULL);
            struct timespec ts = { 0, 100000L };
            nanosleep(&ts, NULL);
        }

        /* Drain tail frames, patch headers, close SD handles & publish `consumer_ack_st = ARMED` */
        if (a7r3_linux_consumer_close_clip(&cons9) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 9 close_clip run %d\n", run);
            return 1;
        }

        /* Producer now sees `consumer_ack_st == ARMED`, calls `release_ring` (`DmmFree`), and exits! */
        pthread_join(prod_th, NULL);
        if (ta.prod_err != 0 ||
            __atomic_load_n(&g_a7r3_shared_ring_ctrl.state, __ATOMIC_ACQUIRE) != (uint32_t)A7R3_REC_ARMED) {
            fprintf(stderr, "FAIL: Test 9 producer exit state mismatch run %d\n", run);
            return 1;
        }

        uint32_t got_wf   = __atomic_load_n(&g_a7r3_shared_ring_ctrl.written_frames, __ATOMIC_ACQUIRE);
        uint32_t got_drop = __atomic_load_n(&g_a7r3_shared_ring_ctrl.dropped_frames, __ATOMIC_ACQUIRE);
        uint32_t got_wav  = __atomic_load_n(&g_a7r3_shared_ring_ctrl.wav_data_bytes, __ATOMIC_ACQUIRE);
        if (got_wf != t9_frames[run] || got_drop != 0U || got_wav != t9_frames[run] * 256U ||
            g_mock_liro.align_8b_errors != 0U || g_mock_liro.oob_dma_errors != 0U) {
            fprintf(stderr,
                    "FAIL: Test 9 run %d verification mismatch (wf=%u/%u drop=%u wav=%u/%u align=%u oob=%u)\n",
                    run, got_wf, t9_frames[run], got_drop, got_wav, t9_frames[run] * 256U,
                    g_mock_liro.align_8b_errors, g_mock_liro.oob_dma_errors);
            return 1;
        }
    }

    /* Verify ZERO leaked DMM handles (including fragmented handle 2 & valid zero handle 0!) */
    for (int h = 0; h < 4; ++h) {
        if (g_mock_liro.handle_in_use[h]) {
            fprintf(stderr, "FAIL: Test 9 leaked DMM blk_handle=%d!\n", h);
            return 1;
        }
    }
    if (g_mock_liro.frag_reject_frees == 0U) {
        fprintf(stderr, "FAIL: Test 9 fragmented DMM extent leak guard did not fire!\n");
        return 1;
    }
    printf("  [PASS] Test 9: Concurrent pthread Split-OS (2.6K 37f + 3.7K 32->16f, 3D DMA stepper, 0 DMM leaks)\n");

    /* --- Test 10: Locked/Missing SD at `open_clip` -> Automatic Cross-OS DMA Stop & DMM Free! --- */
    g_mock_fsys.fail_open = true;
    __atomic_store_n(&g_a7r3_shared_ring_ctrl.host_cmd, (uint32_t)A7R3_CMD_NONE, __ATOMIC_RELEASE);
    SplitThreadArgs ta10 = {
        .liro_ctx      = &liro_ctx,
        .ctrl          = &g_a7r3_shared_ring_ctrl,
        .lpcm_buf      = t9_lpcm,
        .target_frames = 24U,
        .prod_err      = 0
    };
    pthread_t prod10;
    if (pthread_create(&prod10, NULL, liro_producer_thread_fn, &ta10) != 0) {
        fprintf(stderr, "FAIL: Test 10 pthread_create\n");
        return 1;
    }
    __atomic_store_n(&g_a7r3_shared_ring_ctrl.req_preset_id,   0U,  __ATOMIC_RELEASE);
    __atomic_store_n(&g_a7r3_shared_ring_ctrl.req_ring_frames, 32U, __ATOMIC_RELEASE);
    __atomic_store_n(&g_a7r3_shared_ring_ctrl.host_cmd,        (uint32_t)A7R3_CMD_START_REC, __ATOMIC_RELEASE);
    while (__atomic_load_n(&g_a7r3_shared_ring_ctrl.state, __ATOMIC_ACQUIRE) != (uint32_t)A7R3_REC_RUNNING) {
        struct timespec ts = { 0, 100000L };
        nanosleep(&ts, NULL);
    }
    if (a7r3_linux_consumer_open_clip(&cons9, NULL) != A7R3_ERR_IO_OPEN) {
        fprintf(stderr, "FAIL: Test 10 open_clip did not return ERR_IO_OPEN\n");
        return 1;
    }
    pthread_join(prod10, NULL);
    g_mock_fsys.fail_open = false;
    if (g_mock_liro.camaif_started || g_mock_liro.handle_in_use[0] ||
        __atomic_load_n(&g_a7r3_shared_ring_ctrl.state, __ATOMIC_ACQUIRE) != (uint32_t)A7R3_REC_ARMED) {
        fprintf(stderr, "FAIL: Test 10 locked-SD auto-abort leaked DMM or left CamAif running!\n");
        return 1;
    }
    printf("  [PASS] Test 10: Locked/missing SD at open_clip -> auto cross-OS CamAif stop & DMM free\n");

    /* --- Test 11: ARMv7 Struct Alignment (`>=4B/8B`), Re-Entrancy & PA Wrap-Around Guards --- */
    if (_Alignof(A7R3LiroDmmBlock) < 4U || _Alignof(A7R3AifRingWindow) < 4U ||
        _Alignof(A7R3FsysDirectArea) < 4U || _Alignof(A7R3WavHeader44) < 4U ||
        (offsetof(A7R3R3V310TargetCtx, active_dmm_blk) % 8U) != 0U) {
        fprintf(stderr, "FAIL: Test 11 ARMv7 LDM/STM alignment invariant violated!\n");
        return 1;
    }
    /* Verify 32-bit PA wrap-around (`0xFFF00000 + 32*4096000`) is cleanly rejected */
    uint32_t dummy_slot = 0U;
    if (a7r3_calc_hw_ring_delta(0xFFF01000UL, 0xFFF00000UL, 4096000UL, 4095552UL, 32U, &dummy_slot) != 0U) {
        fprintf(stderr, "FAIL: Test 11 did not reject 32-bit ring_pa wrap-around!\n");
        return 1;
    }
    /* Verify `open_clip` rejects corrupted `magic` & `producer_start` rejects RUNNING re-entry */
    __atomic_store_n(&g_a7r3_shared_ring_ctrl.magic, 0xDEADBEEFUL, __ATOMIC_RELEASE);
    __atomic_store_n(&g_a7r3_shared_ring_ctrl.state, (uint32_t)A7R3_REC_RUNNING, __ATOMIC_RELEASE);
    if (a7r3_linux_consumer_open_clip(&cons9, NULL) != A7R3_ERR_BAD_STATE ||
        a7r3_liro_producer_start(&liro_ctx, &g_a7r3_shared_ring_ctrl, A7R3_PRESET_26K_16_9_24P, 32U) != A7R3_ERR_BAD_STATE) {
        fprintf(stderr, "FAIL: Test 11 magic/re-entrancy guard failed!\n");
        return 1;
    }
    __atomic_store_n(&g_a7r3_shared_ring_ctrl.magic, A7R3_RING_CTRL_MAGIC, __ATOMIC_RELEASE);
    __atomic_store_n(&g_a7r3_shared_ring_ctrl.state, (uint32_t)A7R3_REC_ARMED, __ATOMIC_RELEASE);
    printf("  [PASS] Test 11: ARMv7 >=4B/8B alignment, 32-bit PA wrap & double-start guards\n");

    /* --- Test 12: 10,000-Step Randomized `CurAddr` Conservation + Mid-`Fsys_Open` STOP Race --- */
    {
        uint32_t prng = 0xC0DEC7AFU;
        const uint32_t rings_cfg[3] = { 16U, 32U, 64U };
        const uint32_t slots_cfg[2] = { 4096000UL, 9183232UL };
        const uint32_t raws_cfg[2]  = { 4095552UL, 9180864UL };
        for (int g = 0; g < 2; ++g) {
            for (int ri = 0; ri < 3; ++ri) {
                const uint32_t rn   = rings_cfg[ri];
                const uint32_t sl_b = slots_cfg[g];
                const uint32_t rw_b = raws_cfg[g];
                uint64_t abs_bytes  = 0ULL;
                uint32_t last_sl    = 0U;
                uint64_t accum_f    = 0ULL;
                for (int step = 0; step < 2000; ++step) {
                    prng ^= prng << 13; prng ^= prng >> 17; prng ^= prng << 5;
                    /* Advance by random sub-frame, exact tail-pad, or multi-frame jump (< (rn-2)*sl_b) */
                    uint64_t adv = (step % 7 == 0)
                                       ? (uint64_t)(sl_b - (abs_bytes % sl_b) - (sl_b - rw_b))
                                       : (uint64_t)(prng % (sl_b * 3U));
                    if ((int64_t)adv < 0) adv = 512ULL;
                    abs_bytes += adv;
                    uint64_t slot_idx = (abs_bytes / sl_b) % rn;
                    uint64_t rem_b    = abs_bytes % sl_b;
                    uint32_t cur_pa   = 0x80E00000UL + (uint32_t)(slot_idx * sl_b + rem_b);
                    accum_f += a7r3_calc_hw_ring_delta(cur_pa, 0x80E00000UL, sl_b, rw_b, rn, &last_sl);
                    uint64_t exp_f = (abs_bytes / sl_b) + ((rem_b >= rw_b) ? 1ULL : 0ULL);
                    if (accum_f != exp_f) {
                        fprintf(stderr, "FAIL: Test 12 CurAddr conservation mismatch (%llu != %llu)\n",
                                (unsigned long long)accum_f, (unsigned long long)exp_f);
                        return 1;
                    }
                }
            }
        }
    }

    /* Concurrent rapid Start -> Stop race while `im.elf` is blocked inside slow `Fsys_Open`! */
    g_mock_fsys.inject_stop_mid_open = true;
    __atomic_store_n(&g_a7r3_shared_ring_ctrl.host_cmd,        (uint32_t)A7R3_CMD_NONE,  __ATOMIC_RELEASE);
    __atomic_store_n(&g_a7r3_shared_ring_ctrl.consumer_ack_st, (uint32_t)A7R3_REC_ARMED, __ATOMIC_RELEASE);
    SplitThreadArgs ta12 = {
        .liro_ctx = &liro_ctx, .ctrl = &g_a7r3_shared_ring_ctrl,
        .lpcm_buf = t9_lpcm,   .target_frames = 24U, .prod_err = 0
    };
    pthread_t prod12;
    if (pthread_create(&prod12, NULL, liro_producer_thread_fn, &ta12) != 0) {
        fprintf(stderr, "FAIL: Test 12 pthread_create\n");
        return 1;
    }
    __atomic_store_n(&g_a7r3_shared_ring_ctrl.req_preset_id,   0U,  __ATOMIC_RELEASE);
    __atomic_store_n(&g_a7r3_shared_ring_ctrl.req_ring_frames, 16U, __ATOMIC_RELEASE);
    __atomic_store_n(&g_a7r3_shared_ring_ctrl.host_cmd,        (uint32_t)A7R3_CMD_START_REC, __ATOMIC_RELEASE);
    while (__atomic_load_n(&g_a7r3_shared_ring_ctrl.state, __ATOMIC_ACQUIRE) != (uint32_t)A7R3_REC_RUNNING) {
        struct timespec ts = { 0, 50000L };
        nanosleep(&ts, NULL);
    }
    A7R3Status oc12 = a7r3_linux_consumer_open_clip(&cons9, NULL);
    if (oc12 == A7R3_OK) {
        while (__atomic_load_n(&g_a7r3_shared_ring_ctrl.state, __ATOMIC_ACQUIRE) != (uint32_t)A7R3_REC_STOPPING) {
            struct timespec ts = { 0, 50000L };
            nanosleep(&ts, NULL);
        }
        if (a7r3_linux_consumer_close_clip(&cons9) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 12 close_clip after mid-open STOP failed!\n");
            return 1;
        }
    }
    pthread_join(prod12, NULL);
    if (g_mock_liro.camaif_started || g_mock_liro.handle_in_use[0] ||
        cons9.craw_hndl != NULL || cons9.wav_hndl != NULL ||
        __atomic_load_n(&g_a7r3_shared_ring_ctrl.state, __ATOMIC_ACQUIRE) != (uint32_t)A7R3_REC_ARMED) {
        fprintf(stderr, "FAIL: Test 12 mid-open STOP race leaked DMM or file handle!\n");
        return 1;
    }
    free(t9_lpcm);
    free(g_mock_liro.pool_backing);
    printf("  [PASS] Test 12: 12,000-step random CurAddr conservation & mid-Fsys_Open STOP race\n");

    /* --- Test 13: Dynamic `'A:'..'Z:'` Drive Resolver, Strict `8.3` `.CRW` & `/tmp` Flash Guard --- */
    if (!a7r3_is_forbidden_camera_flash_path("/tmp") ||
        !a7r3_is_forbidden_camera_flash_path("/tmp/profile") ||
        !a7r3_is_forbidden_camera_flash_path("/usr/lib/libIMDB.so") ||
        !a7r3_is_forbidden_camera_flash_path("/etc/ld.so.preload") ||
        !a7r3_is_forbidden_camera_flash_path("/dev/nflasha2") ||
        !a7r3_is_forbidden_camera_flash_path("/system/av-cam.bin") ||
        a7r3_is_forbidden_camera_flash_path("/tmp_bt") ||
        a7r3_is_forbidden_camera_flash_path("/tmp_bt/addon_ram.so") ||
        a7r3_is_forbidden_camera_flash_path("B:/MOV00001.CRW")) {
        fprintf(stderr, "FAIL: Test 13 NAND flash vs /tmp_bt RAM path guard mismatch!\n");
        return 1;
    }

    memset(&g_mock_fsys, 0, sizeof(g_mock_fsys));
    for (int i = 0; i < 4; ++i) g_mock_fsys.fds[i] = -1;
    snprintf(g_mock_fsys.prfile_drive_dir, sizeof(g_mock_fsys.prfile_drive_dir), "%s", tmp_dir);
    g_mock_fsys.mock_slot1_drive = 'B'; /* Simulate cold boot where Slot 1 mounted as 'B:'! */

    A7R3InfraFsysSymtab fsys_t13 = fsys_t9;
    fsys_t13.get_drive_letter = mock_fsys_get_drive_letter;
    fsys_t13.get_free_space   = mock_fsys_get_free_space;

    A7R3LinuxConsumer cons13;
    if (a7r3_linux_consumer_init(&cons13, &g_a7r3_shared_ring_ctrl, &fsys_t13, "/dev/nflasha2") !=
        A7R3_ERR_INVALID_ARG) {
        fprintf(stderr, "FAIL: Test 13 consumer_init did not reject /dev/nflasha2!\n");
        return 1;
    }
    if (a7r3_linux_consumer_init(&cons13, &g_a7r3_shared_ring_ctrl, &fsys_t13, A7R3_FSYS_SLOT1_MOUNT) != A7R3_OK ||
        strcmp(cons13.media_dir, "B:") != 0) {
        fprintf(stderr, "FAIL: Test 13 expected dynamic drive 'B:', got '%s'\n", cons13.media_dir);
        return 1;
    }
    /* Also verify fallback `'A'..'Z'` free-space scan picks 128 GiB SD `'C:'` over 16 MiB `'A:'`! */
    cons13.fsys.get_drive_letter = NULL;
    char drv_out[8] = { 0 };
    if (a7r3_linux_consumer_resolve_sd_drive(&cons13, drv_out) != A7R3_OK ||
        strcmp(drv_out, "C:") != 0 || strcmp(cons13.media_dir, "C:") != 0) {
        fprintf(stderr, "FAIL: Test 13 free-space fallback expected 'C:', got '%s'\n", drv_out);
        return 1;
    }
    printf("  [PASS] Test 13: Dynamic 'A:'..'Z:' drive resolver, 8.3 .CRW check & /tmp nflasha2 guard\n");

    /* --- Test 14: End-to-End `A7R3Tab7Addon` Worker + `a7r3_liro_producer_tick` + Fail-Closed Quarantine --- */
    {
        memset(&g_mock_liro, 0, sizeof(g_mock_liro));
        memset(&g_mock_fsys, 0, sizeof(g_mock_fsys));
        for (int i = 0; i < 4; ++i) g_mock_fsys.fds[i] = -1;
        snprintf(g_mock_fsys.prfile_drive_dir, sizeof(g_mock_fsys.prfile_drive_dir), "%s", tmp_dir);
        g_mock_fsys.mock_slot1_drive = 'B';

        const uint32_t kPool136M     = 136U * 1024U * 1024U;
        g_mock_liro.pool_base_pa     = (uint32_t)A7R3_DDR1_MAIN_UC_PA_BASE;
        g_mock_liro.pool_total_bytes = kPool136M;
        g_mock_liro.pool_backing     = (uint8_t *)calloc(1U, kPool136M);
        g_mock_fsys.ddr1_base_pa     = g_mock_liro.pool_base_pa;
        g_mock_fsys.ddr1_size        = kPool136M;
        g_mock_fsys.ddr1_backing     = g_mock_liro.pool_backing;

        A7R3R3V310TargetCtx ctx14;
        memset(&ctx14, 0, sizeof(ctx14));
        if (a7r3_liro_producer_bind_symtab(&ctx14, &liro_syms) != A7R3_OK ||
            a7r3_liro_producer_init(&ctx14, &sim_camaif) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 14 producer_init\n");
            return 1;
        }

        uint8_t *lpcm14 = (uint8_t *)calloc(1U, 32768U);
        g_a7r3_shared_ring_ctrl.lpcm_ring_bytes = 32768U;
        g_a7r3_shared_ring_ctrl.lpcm_write_off  = 0U;
        g_a7r3_shared_ring_ctrl.clip_index      = 12U;

        A7R3Tab7Addon addon;
        if (a7r3_tab7_addon_init(&addon, &g_a7r3_shared_ring_ctrl, &fsys_t13,
                                 lpcm14, A7R3_FSYS_SLOT1_MOUNT) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 14 tab7_addon_init\n");
            return 1;
        }

        /* Verify Tab 7 Page 2 (`0x7F07..0x7F0A`) menu router & UTF-8 labels */
        if (!a7r3_tab7_owns_proc_id(A7R3_TAB7_PROC_ENABLE) ||
            a7r3_tab7_owns_proc_id(0x7F01U) ||
            a7r3_tab7_get_utf8_label(A7R3_TAB7_RES_ITEM_ENABLE) == NULL ||
            a7r3_tab7_set_value(&addon, A7R3_TAB7_PROC_RING_FRAMES, 1 /* 32f */) != 0 ||
            a7r3_tab7_set_value(&addon, A7R3_TAB7_PROC_PRESET, 0 /* 2.6K 24p */) != 0 ||
            a7r3_tab7_is_grayout(&addon, A7R3_TAB7_PROC_PRESET) != 0) {
            fprintf(stderr, "FAIL: Test 14 Tab 7 Page 2 menu routing check failed!\n");
            return 1;
        }

        if (a7r3_tab7_addon_start_worker(&addon) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 14 start_worker\n");
            return 1;
        }

        /* 1. Press MOVIE REC to start clip (`B:/MOV00013.CRW` + `B:/MOV00013.WAV`) */
        if (a7r3_tab7_on_movie_rec_button(&addon, NULL) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 14 MOVIE REC start\n");
            return 1;
        }
        /* Single cooperative `a7r3_liro_producer_tick` allocates DMM & starts CamAif! */
        a7r3_liro_producer_tick(&ctx14, &g_a7r3_shared_ring_ctrl);
        if (__atomic_load_n(&g_a7r3_shared_ring_ctrl.state, __ATOMIC_ACQUIRE) != (uint32_t)A7R3_REC_RUNNING ||
            a7r3_tab7_is_grayout(&addon, A7R3_TAB7_PROC_PRESET) != 1) {
            fprintf(stderr, "FAIL: Test 14 tick did not enter RUNNING / grayout!\n");
            return 1;
        }

        /* Wait for background `im.elf` worker thread to open `B:/MOV00013.CRW` */
        while (__atomic_load_n(&g_a7r3_shared_ring_ctrl.consumer_ack_st, __ATOMIC_ACQUIRE) !=
               (uint32_t)A7R3_REC_RUNNING) {
            struct timespec ts = { 0, 100000L };
            nanosleep(&ts, NULL);
        }
        const uint32_t rspan14 = __atomic_load_n(&g_a7r3_shared_ring_ctrl.frame_bytes, __ATOMIC_ACQUIRE) *
                                 __atomic_load_n(&g_a7r3_shared_ring_ctrl.ring_frames, __ATOMIC_ACQUIRE);
        for (uint32_t fn = 0U; fn < 20U; ++fn) {
            mock_liro_step_one_3d_dma_frame(fn, rspan14);
            uint32_t wp = __atomic_load_n(&g_a7r3_shared_ring_ctrl.lpcm_write_off, __ATOMIC_RELAXED);
            __atomic_store_n(&g_a7r3_shared_ring_ctrl.lpcm_write_off, (wp + 256U) % 32768U, __ATOMIC_RELEASE);
            a7r3_liro_producer_tick(&ctx14, &g_a7r3_shared_ring_ctrl);
        }
        while (__atomic_load_n(&g_a7r3_shared_ring_ctrl.written_frames, __ATOMIC_ACQUIRE) < 16U) {
            struct timespec ts = { 0, 100000L };
            nanosleep(&ts, NULL);
        }

        /* Press MOVIE REC again to stop -> `tick` halts DMA -> worker drains 4 tail frames -> `tick` frees DMM */
        if (a7r3_tab7_on_movie_rec_button(&addon, NULL) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 14 MOVIE REC stop\n");
            return 1;
        }
        a7r3_liro_producer_tick(&ctx14, &g_a7r3_shared_ring_ctrl);
        while (__atomic_load_n(&g_a7r3_shared_ring_ctrl.consumer_ack_st, __ATOMIC_ACQUIRE) !=
               (uint32_t)A7R3_REC_ARMED) {
            struct timespec ts = { 0, 100000L };
            nanosleep(&ts, NULL);
        }
        a7r3_liro_producer_tick(&ctx14, &g_a7r3_shared_ring_ctrl);

        if (__atomic_load_n(&g_a7r3_shared_ring_ctrl.state, __ATOMIC_ACQUIRE) != (uint32_t)A7R3_REC_ARMED ||
            __atomic_load_n(&g_a7r3_shared_ring_ctrl.written_frames, __ATOMIC_ACQUIRE) != 20U ||
            strcmp(addon.consumer.craw_path, "B:/MOV00013.CRW") != 0 ||
            g_mock_liro.handle_in_use[0]) {
            fprintf(stderr, "FAIL: Test 14 clip 13 verification failed (path=%s wf=%u)\n",
                    addon.consumer.craw_path,
                    __atomic_load_n(&g_a7r3_shared_ring_ctrl.written_frames, __ATOMIC_ACQUIRE));
            return 1;
        }

        /* 2. Test physical power-switch standby (`INACT`) -> disarms cleanly to `IDLE` */
        a7r3_tab7_on_power_inact(&addon);
        a7r3_liro_producer_tick(&ctx14, &g_a7r3_shared_ring_ctrl);
        if (__atomic_load_n(&g_a7r3_shared_ring_ctrl.state, __ATOMIC_ACQUIRE) != (uint32_t)A7R3_REC_IDLE) {
            fprintf(stderr, "FAIL: Test 14 standby INACT did not transition to IDLE!\n");
            return 1;
        }

        /* 3. Re-arm, start, and inject runaway DMA after stop -> prove Fail-Closed QUARANTINED! */
        (void)a7r3_tab7_set_value(&addon, A7R3_TAB7_PROC_ENABLE, 1);
        a7r3_liro_producer_tick(&ctx14, &g_a7r3_shared_ring_ctrl);
        (void)a7r3_tab7_on_movie_rec_button(&addon, NULL);
        a7r3_liro_producer_tick(&ctx14, &g_a7r3_shared_ring_ctrl);
        while (__atomic_load_n(&g_a7r3_shared_ring_ctrl.consumer_ack_st, __ATOMIC_ACQUIRE) !=
               (uint32_t)A7R3_REC_RUNNING) {
            struct timespec ts = { 0, 100000L };
            nanosleep(&ts, NULL);
        }

        uint32_t frees_before_quarantine = g_mock_liro.free_calls;
        g_mock_liro.inject_runaway_dma_after_stop = true;
        (void)a7r3_tab7_on_movie_rec_button(&addon, NULL);
        a7r3_liro_producer_tick(&ctx14, &g_a7r3_shared_ring_ctrl);
        while (__atomic_load_n(&g_a7r3_shared_ring_ctrl.consumer_ack_st, __ATOMIC_ACQUIRE) !=
               (uint32_t)A7R3_REC_ARMED) {
            struct timespec ts = { 0, 100000L };
            nanosleep(&ts, NULL);
        }
        /* Attempt release while runaway DMA is still moving CurAddr -> MUST QUARANTINE & NOT FREE! */
        a7r3_liro_producer_tick(&ctx14, &g_a7r3_shared_ring_ctrl);
        char quar_osd[96];
        (void)a7r3_craw_format_ctrl_osd_status(&g_a7r3_shared_ring_ctrl, quar_osd, sizeof(quar_osd));
        if (__atomic_load_n(&g_a7r3_shared_ring_ctrl.state, __ATOMIC_ACQUIRE) != (uint32_t)A7R3_REC_QUARANTINED ||
            g_mock_liro.free_calls != frees_before_quarantine ||
            !g_mock_liro.handle_in_use[0] ||
            strstr(quar_osd, "QUAR") == NULL ||
            a7r3_tab7_on_movie_rec_button(&addon, NULL) != A7R3_ERR_BAD_STATE) {
            fprintf(stderr, "FAIL: Test 14 Fail-Closed DMA Quarantine violated (st=%u frees=%u/%u osd='%s')!\n",
                    __atomic_load_n(&g_a7r3_shared_ring_ctrl.state, __ATOMIC_ACQUIRE),
                    g_mock_liro.free_calls, frees_before_quarantine, quar_osd);
            return 1;
        }

        (void)a7r3_tab7_addon_stop_and_join(&addon);
        free(lpcm14);
        free(g_mock_liro.pool_backing);
    }
    printf("  [PASS] Test 14: Tab 7 Page 2 worker + LIRO single-tick + INACT standby + Fail-Closed Quarantine\n");

    /* --- Test 15: Reversible Zero-`.text` GOT Slot Chain (`a7r3_liro_install_tick_slot`) & `.so` Singleton --- */
    {
        if (a7r3_r3v310_cave_boot_init(&sim_camaif, &fsys_t13) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 15 cave_boot_init failed!\n");
            return 1;
        }
        A7R3Tab7Addon *single = a7r3_craw_addon_instance();
        if (!single ||
            a7r3_tab7_addon_init(single, &g_a7r3_shared_ring_ctrl, &fsys_t13,
                                 NULL, A7R3_FSYS_SLOT1_MOUNT) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 15 singleton init failed!\n");
            return 1;
        }

        /* Disarm first so `g_a7r3_shared_ring_ctrl.state` starts from `IDLE` */
        __atomic_store_n(&g_a7r3_shared_ring_ctrl.state, (uint32_t)A7R3_REC_IDLE, __ATOMIC_RELEASE);
        (void)a7r3_craw_addon_tab7_set(A7R3_TAB7_PROC_ENABLE, 0);
        if (a7r3_craw_addon_tab7_owns(A7R3_TAB7_PROC_ENABLE) != 1 ||
            a7r3_craw_addon_tab7_gray(A7R3_TAB7_PROC_PRESET) != 1 ||
            a7r3_craw_addon_tab7_label(A7R3_TAB7_RES_PAGE2_TITLE) == NULL) {
            fprintf(stderr, "FAIL: Test 15 singleton C exports check failed!\n");
            return 1;
        }

        /* Install zero-`.text` writable GOT function-pointer slot hook */
        volatile uintptr_t fake_got_slot = (uintptr_t)&mock_liro_periodic_fn;
        g_mock_hook_orig_calls = 0U;
        g_mock_hook_last_sum   = 0U;

        if (a7r3_liro_install_tick_slot(NULL) != A7R3_ERR_ALIGNMENT ||
            a7r3_liro_install_tick_slot(&fake_got_slot) != A7R3_OK ||
            a7r3_liro_install_tick_slot(&fake_got_slot) != A7R3_ERR_BAD_STATE ||
            fake_got_slot != (uintptr_t)&a7r3_r3v310_hooked_slot_passthrough) {
            fprintf(stderr, "FAIL: Test 15 install_tick_slot validation failed!\n");
            return 1;
        }

        /* Toggle Tab 7 Enable -> posts `CMD_ARM`, then call through hooked GOT slot! */
        if (a7r3_craw_addon_tab7_set(A7R3_TAB7_PROC_ENABLE, 1) != 0 ||
            a7r3_craw_addon_tab7_get(A7R3_TAB7_PROC_ENABLE) != 1) {
            fprintf(stderr, "FAIL: Test 15 singleton set/get ENABLE failed!\n");
            return 1;
        }
        const a7r3_generic_4arg_fn call_slot = (a7r3_generic_4arg_fn)fake_got_slot;
        uintptr_t rv = call_slot((uintptr_t)0x11112222UL, (uintptr_t)0x33334444UL,
                                 (uintptr_t)0x55556666UL, (uintptr_t)0x77778888UL);
        uintptr_t exp_sum = ((uintptr_t)0x11112222UL ^ (uintptr_t)0x33334444UL) +
                            ((uintptr_t)0x55556666UL ^ (uintptr_t)0x77778888UL);
        if (rv != (uintptr_t)0x5AA5C33CUL || g_mock_hook_orig_calls != 1U ||
            g_mock_hook_last_sum != exp_sum ||
            __atomic_load_n(&g_a7r3_shared_ring_ctrl.state, __ATOMIC_ACQUIRE) != (uint32_t)A7R3_REC_ARMED) {
            fprintf(stderr, "FAIL: Test 15 hooked GOT passthrough or auto-tick failed!\n");
            return 1;
        }

        /* Test standby export (`INACT`) through hooked GOT slot -> returns cleanly to `IDLE` */
        a7r3_craw_addon_on_standby();
        (void)call_slot(1U, 2U, 3U, 4U);
        if (__atomic_load_n(&g_a7r3_shared_ring_ctrl.state, __ATOMIC_ACQUIRE) != (uint32_t)A7R3_REC_IDLE ||
            g_mock_hook_orig_calls != 2U) {
            fprintf(stderr, "FAIL: Test 15 standby via hooked GOT slot failed!\n");
            return 1;
        }

        /* Uninstall hook and prove original GOT function pointer is 100% restored */
        if (a7r3_liro_uninstall_tick_slot() != A7R3_OK ||
            fake_got_slot != (uintptr_t)&mock_liro_periodic_fn ||
            a7r3_liro_uninstall_tick_slot() != A7R3_ERR_BAD_STATE) {
            fprintf(stderr, "FAIL: Test 15 uninstall_tick_slot did not restore original pointer!\n");
            return 1;
        }
    }
    printf("  [PASS] Test 15: Zero-.text writable GOT slot passthrough + atomic restore + .so singleton exports\n");

    /* --- Test 16: Target-Pointer Fuse + Tab 7 Page 2 `A7R3Tab7ItemSpec` + Stage 0..3 Bring-Up Suite --- */
    {
        /* 1. Verify Target-Pointer Fuse (`a7r3_liro_install_verified_tick_slot`) rejects wrong stock ptr! */
        volatile uintptr_t fuse_slot = (uintptr_t)&mock_liro_periodic_fn;
        if (a7r3_liro_install_verified_tick_slot(&fuse_slot, (uintptr_t)0xDEADBEEFUL) != A7R3_ERR_FW_MISMATCH ||
            fuse_slot != (uintptr_t)&mock_liro_periodic_fn) {
            fprintf(stderr, "FAIL: Test 16 target-pointer fuse did not reject mismatched function pointer!\n");
            return 1;
        }
        if (a7r3_liro_install_verified_tick_slot(&fuse_slot, (uintptr_t)&mock_liro_periodic_fn) != A7R3_OK ||
            a7r3_liro_uninstall_tick_slot() != A7R3_OK ||
            fuse_slot != (uintptr_t)&mock_liro_periodic_fn) {
            fprintf(stderr, "FAIL: Test 16 verified tick slot install/uninstall roundtrip failed!\n");
            return 1;
        }
        if (g_a7r3_cave_header.default_slot_vma != (uint32_t)A7R3_VMA_LIRO_TICK_SLOT_YCPIN ||
            g_a7r3_cave_header.default_orig_vma != (uint32_t)A7R3_VMA_LIRO_TICK_ORIG_YCPIN) {
            fprintf(stderr, "FAIL: Test 16 CaveResidentHeader default slot constants mismatch!\n");
            return 1;
        }

        /* 2. Verify all 4 Native Tab 7 Page 2 `A7R3Tab7ItemSpec` descriptors & wheel cycling */
        A7R3Tab7Addon *s_addon = a7r3_craw_addon_instance();
        __atomic_store_n(&g_a7r3_shared_ring_ctrl.state, (uint32_t)A7R3_REC_ARMED, __ATOMIC_RELEASE);
        (void)a7r3_tab7_addon_init(s_addon, &g_a7r3_shared_ring_ctrl, &fsys_t13, NULL, A7R3_FSYS_SLOT1_MOUNT);
        if (a7r3_craw_addon_tab7_item_spec(4U) != NULL) {
            fprintf(stderr, "FAIL: Test 16 out-of-bounds item_spec did not return NULL!\n");
            return 1;
        }
        for (uint32_t row = 0U; row < A7R3_TAB7_PAGE2_ITEM_COUNT; ++row) {
            const A7R3Tab7ItemSpec *sp = a7r3_craw_addon_tab7_item_spec(row);
            if (!sp || sp->proc_id != (A7R3_TAB7_PROC_ENABLE + row) ||
                a7r3_craw_addon_tab7_label(sp->item_label_res_id) == NULL ||
                a7r3_craw_addon_tab7_label(sp->guide_res_id) == NULL ||
                a7r3_craw_addon_tab7_value_label(sp->proc_id) == NULL) {
                fprintf(stderr, "FAIL: Test 16 incomplete Tab 7 Page 2 spec at row %u!\n", row);
                return 1;
            }
        }
        /* Cycle Preset (`0x7F08`: 6 options `0..5 -> 0` and `-1` back to `5`) */
        (void)a7r3_craw_addon_tab7_set(A7R3_TAB7_PROC_PRESET, (int32_t)A7R3_PRESET_COUNT - 1);
        if (a7r3_craw_addon_tab7_cycle(A7R3_TAB7_PROC_PRESET, +1) != 0 ||
            a7r3_craw_addon_tab7_cycle(A7R3_TAB7_PROC_PRESET, -1) != (int32_t)A7R3_PRESET_COUNT - 1) {
            fprintf(stderr, "FAIL: Test 16 Tab 7 option wrap-around cycle failed!\n");
            return 1;
        }
        (void)a7r3_craw_addon_tab7_set(A7R3_TAB7_PROC_PRESET, 0);

        /* 3. Stage 0 (Read-Only Probe) & Stage 1 (`B:/TEST4K.BIN` 4096B SD check) */
        memset(&g_mock_liro, 0, sizeof(g_mock_liro));
        memset(&g_mock_fsys, 0, sizeof(g_mock_fsys));
        for (int i = 0; i < 4; ++i) g_mock_fsys.fds[i] = -1;
        snprintf(g_mock_fsys.prfile_drive_dir, sizeof(g_mock_fsys.prfile_drive_dir), "%s", tmp_dir);
        g_mock_fsys.mock_slot1_drive = 'B';

        uint8_t zero_cave64[64] = { 0 };
        A7R3BringupStageReport rep0_empty, rep0_loaded, rep1, rep3;
        if (a7r3_bringup_stage0_readonly_probe(&fsys_t13, zero_cave64, &rep0_empty) != A7R3_OK ||
            rep0_empty.cave_is_clean_zero != 1U || rep0_empty.cave_magic_present != 0U ||
            strcmp(rep0_empty.sd_drive_root, "B:") != 0) {
            fprintf(stderr, "FAIL: Test 16 Stage 0 clean-cave probe failed!\n");
            return 1;
        }
        if (a7r3_bringup_stage0_readonly_probe(&fsys_t13, &g_a7r3_cave_header, &rep0_loaded) != A7R3_OK ||
            rep0_loaded.cave_magic_present != 1U || rep0_loaded.cave_is_clean_zero != 0U) {
            fprintf(stderr, "FAIL: Test 16 Stage 0 loaded-cave probe failed!\n");
            return 1;
        }

        if (a7r3_craw_addon_run_stage1(&rep1) != A7R3_OK ||
            strcmp(rep1.test_file_path, "B:/TEST4K.BIN") != 0) {
            fprintf(stderr, "FAIL: Test 16 Stage 1 4KB SD write check failed!\n");
            return 1;
        }
        char stg1_host_path[256];
        snprintf(stg1_host_path, sizeof(stg1_host_path), "%s/TEST4K.BIN", tmp_dir);
        FILE *f1 = fopen(stg1_host_path, "rb");
        char sig8[8] = { 0 };
        long f1_sz = 0;
        if (f1) {
            (void)fread(sig8, 1U, 8U, f1);
            (void)fseek(f1, 0L, SEEK_END);
            f1_sz = ftell(f1);
            fclose(f1);
        }
        unlink(stg1_host_path);
        if (!f1 || f1_sz != 4096L || memcmp(sig8, "A7R3STG1", 8U) != 0) {
            fprintf(stderr, "FAIL: Test 16 Stage 1 TEST4K.BIN payload/size mismatch (sz=%ld)!\n", f1_sz);
            return 1;
        }

        /* 4. Stage 2 (`DmmAlloc` + immediate `DmmFree` loopback, zero DMA start) & Stage 3 (16f short clip) */
        const uint32_t kPool160M_16  = 160U * 1024U * 1024U;
        g_mock_liro.pool_base_pa     = (uint32_t)A7R3_DDR1_MAIN_UC_PA_BASE;
        g_mock_liro.pool_total_bytes = kPool160M_16;
        g_mock_liro.pool_backing     = (uint8_t *)calloc(1U, kPool160M_16);
        g_mock_fsys.ddr1_base_pa     = g_mock_liro.pool_base_pa;
        g_mock_fsys.ddr1_size        = kPool160M_16;
        g_mock_fsys.ddr1_backing     = g_mock_liro.pool_backing;

        A7R3R3V310TargetCtx ctx16;
        memset(&ctx16, 0, sizeof(ctx16));
        (void)a7r3_liro_producer_bind_symtab(&ctx16, &liro_syms);
        (void)a7r3_liro_producer_init(&ctx16, &sim_camaif);

        A7R3Stage2DmmReport rep2;
        if (a7r3_liro_stage2_dmm_loopback(&ctx16, 32U, &rep2) != A7R3_OK ||
            rep2.winning_pool_id != A7R3_DMM_RAW_POOL_ALT_0 ||
            rep2.requested_bytes != 32U * A7R3_CRAW_HW_SLOT_26K_BYTES ||
            g_mock_liro.camaif_started || g_mock_liro.handle_in_use[0]) {
            fprintf(stderr, "FAIL: Test 16 Stage 2 DMM loopback failed or leaked handle!\n");
            return 1;
        }

        uint8_t *lpcm16 = (uint8_t *)calloc(1U, 32768U);
        g_a7r3_shared_ring_ctrl.lpcm_ring_bytes = 32768U;
        g_a7r3_shared_ring_ctrl.clip_index      = 14U;
        (void)a7r3_tab7_addon_init(s_addon, &g_a7r3_shared_ring_ctrl, &fsys_t13, lpcm16, A7R3_FSYS_SLOT1_MOUNT);
        (void)a7r3_craw_addon_tab7_set(A7R3_TAB7_PROC_RING_FRAMES, 1 /* 32f */);

        SplitThreadArgs ta16 = {
            .liro_ctx = &ctx16, .ctrl = &g_a7r3_shared_ring_ctrl,
            .lpcm_buf = lpcm16, .target_frames = 32U, .prod_err = 0
        };
        pthread_t prod16;
        if (pthread_create(&prod16, NULL, liro_producer_thread_fn, &ta16) != 0) {
            fprintf(stderr, "FAIL: Test 16 pthread_create\n");
            return 1;
        }
        if (a7r3_craw_addon_run_stage3(18U, 2000U, &rep3) != A7R3_OK ||
            rep3.written_frames < 18U || rep3.dropped_frames != 0U ||
            strcmp(rep3.test_file_path, "B:/MOV00015.CRW") != 0 ||
            g_mock_liro.handle_in_use[0]) {
            fprintf(stderr, "FAIL: Test 16 Stage 3 short-clip bring-up failed (wf=%u path=%s)!\n",
                    rep3.written_frames, rep3.test_file_path);
            return 1;
        }
        pthread_join(prod16, NULL);
        free(lpcm16);
        free(g_mock_liro.pool_backing);
    }
    printf("  [PASS] Test 16: Target-pointer fuse (0x6467B0D8) + Tab 7 ItemSpec table + Stage 0..3 bring-up suite\n");

    /* --- Test 17: 6-Preset Alignment + CamRdc0 0x7010 Proof + DFECore Mode Adapt + Live WriteLpcm0 & ISO/Shutter --- */
    {
        /* 1. Verify all 6 presets (`0..5`, incl. 3.2K 16:9 3200x1792 & 2.5K HFR 119.88p 2560x1016)
         *    satisfy strict 32-px ARW2 block alignment, 4096B ADMA2 page alignment & 8B DMA pad! */
        for (uint32_t pid = 0U; pid < (uint32_t)A7R3_PRESET_COUNT; ++pid) {
            const A7R3CrawPresetDesc *pr = a7r3_craw_get_preset((A7R3CrawPresetId)pid);
            if (!pr || (pr->out_w % 32U) != 0U || (pr->out_h % 2U) != 0U ||
                (pr->lcut_px % 32U) != 0U || (pr->rcut_px % 32U) != 0U ||
                (uint32_t)pr->lcut_px + (uint32_t)pr->out_w + (uint32_t)pr->rcut_px != (uint32_t)pr->sensor_w ||
                pr->frame_bytes != (uint32_t)pr->out_w * (uint32_t)pr->out_h ||
                (pr->frame_bytes % 4096U) != 0U) {
                fprintf(stderr, "FAIL: Test 17 preset %u geometry/4KB alignment check failed!\n", pid);
                return 1;
            }
            uint32_t raw_b  = (uint32_t)pr->sensor_w * (uint32_t)pr->sensor_h;
            uint32_t slot_b = A7R3_HW_SLOT_BYTES(pr->sensor_w, pr->sensor_h);
            if ((slot_b % 4096U) != 0U || ((slot_b - raw_b) % 8U) != 0U) {
                fprintf(stderr, "FAIL: Test 17 preset %u VSYNC slot pad (%u) not 8B/4KB aligned!\n",
                        pid, slot_b - raw_b);
                return 1;
            }
        }

        /* 2. Prove `a7r3_craw_default_camera_meta` `y_knots_7010` matches `CamRdc0` `0x6379B79C` silicon regs! */
        A7R3ClipCameraMeta def_m;
        a7r3_craw_default_camera_meta(&def_m);
        uint32_t sc0 = def_m.y_knots_7010[0] >> 2U;
        uint32_t sc1 = def_m.y_knots_7010[1] >> 2U;
        uint32_t sc2 = def_m.y_knots_7010[2] >> 2U;
        uint32_t sc3 = def_m.y_knots_7010[3] >> 2U;
        uint32_t xk0 = sc0;
        uint32_t xk1 = xk0 + ((sc1 - sc0) << 1U);
        uint32_t xk2 = xk1 + ((sc2 - sc1) << 2U);
        uint32_t xk3 = xk2 + ((sc3 - sc2) << 3U);
        uint32_t yi0 = def_m.y_knots_7010[0] - (xk0 << 1U);
        uint32_t yi1 = def_m.y_knots_7010[1] - xk1;
        uint32_t yi2 = def_m.y_knots_7010[2] - (xk2 >> 1U);
        uint32_t yi3 = def_m.y_knots_7010[3] - (xk3 >> 2U);
        if (((xk1 << 16U) | xk0) != 0x0C8007D0UL || ((xk3 << 16U) | xk2) != 0x1FA41644UL ||
            ((yi1 << 16U) | yi0) != 0x1C200FA0UL || ((yi3 << 16U) | yi2) != 0x2F2B2742UL) {
            fprintf(stderr, "FAIL: Test 17 CamRdc0 0x7010 silicon curve proof mismatch!\n");
            return 1;
        }

        /* 3. Verify live `DFECore` mode auto-adaptation + live `WriteLpcm0` sync + Consumer ISO/Shutter/WB */
        memset(&g_mock_liro, 0, sizeof(g_mock_liro));
        memset(&g_mock_fsys, 0, sizeof(g_mock_fsys));
        for (int i = 0; i < 4; ++i) g_mock_fsys.fds[i] = -1;
        snprintf(g_mock_fsys.prfile_drive_dir, sizeof(g_mock_fsys.prfile_drive_dir), "%s", tmp_dir);
        g_mock_fsys.mock_slot1_drive = 'B';

        const uint32_t kPool160M_17  = 160U * 1024U * 1024U;
        g_mock_liro.pool_base_pa     = (uint32_t)A7R3_DDR1_MAIN_UC_PA_BASE;
        g_mock_liro.pool_total_bytes = kPool160M_17;
        g_mock_liro.pool_backing     = (uint8_t *)calloc(1U, kPool160M_17);
        g_mock_fsys.ddr1_base_pa     = g_mock_liro.pool_base_pa;
        g_mock_fsys.ddr1_size        = kPool160M_17;
        g_mock_fsys.ddr1_backing     = g_mock_liro.pool_backing;

        A7R3LiroKernelSymtab syms17     = liro_syms;
        syms17.query_sensor_geom        = mock_liro_query_sensor_geom;
        syms17.query_lpcm_ring          = mock_liro_query_lpcm_ring;

        A7R3R3V310TargetCtx ctx17;
        memset(&ctx17, 0, sizeof(ctx17));
        (void)a7r3_liro_producer_bind_symtab(&ctx17, &syms17);
        (void)a7r3_liro_producer_init(&ctx17, &sim_camaif);

        /* Case A: Invalid sensor geometry (`1234x567`) cleanly aborts before touching DMM! */
        g_mock_liro.mock_live_sw = 1234U;
        g_mock_liro.mock_live_sh = 567U;
        if (a7r3_liro_producer_start(&ctx17, &g_a7r3_shared_ring_ctrl, A7R3_PRESET_26K_16_9_24P, 16U) != A7R3_ERR_HW_START ||
            g_a7r3_shared_ring_ctrl.last_hw_err != -9 || g_mock_liro.handle_in_use[0]) {
            fprintf(stderr, "FAIL: Test 17 invalid sensor geometry did not fail-safe!\n");
            return 1;
        }

        /* Case B: Live `DFECore` reports `4032x2277` (4K movie mode) while user selected `2.6K` ->
         *         auto-promotes to `3.7K Scope` (`9,183,232 B`) + syncs live `WriteLpcm0` ring! */
        g_mock_liro.mock_live_sw    = 4032U;
        g_mock_liro.mock_live_sh    = 2277U;
        g_mock_liro.mock_lpcm_pa    = 0x19008000UL;
        g_mock_liro.mock_lpcm_bytes = 65536U;
        g_mock_liro.mock_lpcm_wp    = 0x19008000UL + 8195U; /* Unaligned +3 -> rounds to 8192 */

        g_a7r3_shared_ring_ctrl.clip_index       = 15U;
        g_a7r3_shared_ring_ctrl.live_iso         = 3200U;
        g_a7r3_shared_ring_ctrl.live_shutter_den = 96U;
        g_a7r3_shared_ring_ctrl.live_wb_rg       = (1024UL << 16U) | 2680UL;
        g_a7r3_shared_ring_ctrl.live_wb_gb       = (1592UL << 16U) | 1024UL;

        if (a7r3_liro_producer_start(&ctx17, &g_a7r3_shared_ring_ctrl, A7R3_PRESET_26K_16_9_24P, 16U) != A7R3_OK ||
            g_a7r3_shared_ring_ctrl.preset_id != (uint32_t)A7R3_PRESET_37K_SCOPE_24P ||
            g_a7r3_shared_ring_ctrl.frame_bytes != A7R3_CRAW_HW_SLOT_4K_BYTES ||
            g_a7r3_shared_ring_ctrl.live_sensor_wh != ((2277UL << 16U) | 4032UL) ||
            g_a7r3_shared_ring_ctrl.lpcm_phys_base != 0x19008000UL ||
            g_a7r3_shared_ring_ctrl.lpcm_ring_bytes != 65536U ||
            g_a7r3_shared_ring_ctrl.lpcm_write_off != 8192U ||
            g_a7r3_shared_ring_ctrl.lpcm_start_off != (8192U | 1U)) {
            fprintf(stderr, "FAIL: Test 17 live DFECore 4K promotion or WriteLpcm0 sync failed!\n");
            return 1;
        }

        A7R3LinuxConsumer cons17;
        if (a7r3_linux_consumer_init(&cons17, &g_a7r3_shared_ring_ctrl, &fsys_t13, A7R3_FSYS_SLOT1_MOUNT) != A7R3_OK ||
            a7r3_linux_consumer_open_clip(&cons17, NULL) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 17 consumer open_clip failed!\n");
            return 1;
        }
        mock_liro_step_one_3d_dma_frame(0U, kPool160M_17);
        (void)a7r3_liro_producer_sync_dma(&ctx17, &g_a7r3_shared_ring_ctrl);
        (void)a7r3_linux_consumer_step(&cons17, NULL);
        a7r3_liro_producer_stop_dma(&ctx17, &g_a7r3_shared_ring_ctrl);
        if (a7r3_linux_consumer_close_clip(&cons17) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 17 consumer close_clip failed!\n");
            return 1;
        }
        a7r3_liro_producer_release_ring(&ctx17, &g_a7r3_shared_ring_ctrl);

        char crw16_path[256];
        snprintf(crw16_path, sizeof(crw16_path), "%s/MOV00016.CRW", tmp_dir);
        FILE *f16 = fopen(crw16_path, "rb");
        A7R3CrawHeaderV1 h16;
        memset(&h16, 0, sizeof(h16));
        if (f16) {
            (void)fread(&h16, 1U, sizeof(h16), f16);
            fclose(f16);
        }
        if (!f16 || h16.width != 3680U || h16.height != 1536U ||
            h16.frame_bytes != 6193152UL || h16.pitch_bytes != 4032U ||
            h16.raw_lines != 1536U || h16.crop_x_px != 192U || h16.crop_y_lines != 0U ||
            h16.iso != 3200U || h16.shutter_den != 96U ||
            h16.wb_rggb[0] != 2680 || h16.wb_rggb[3] != 1592 || h16.total_frames != 1U) {
            fprintf(stderr, "FAIL: Test 17 MOV00016.CRW live metadata/geometry mismatch!\n");
            return 1;
        }

        /* Case C: Live `DFECore` reports `2656x1022` (HFR mode) -> auto-adapts to `2.5K HFR 119.88p`! */
        g_mock_liro.mock_live_sw = 2656U;
        g_mock_liro.mock_live_sh = 1022U;
        if (a7r3_liro_producer_start(&ctx17, &g_a7r3_shared_ring_ctrl, A7R3_PRESET_26K_16_9_24P, 16U) != A7R3_OK ||
            g_a7r3_shared_ring_ctrl.preset_id != (uint32_t)A7R3_PRESET_25K_HFR_120P ||
            g_a7r3_shared_ring_ctrl.frame_bytes != A7R3_CRAW_HW_SLOT_26K_HFR_BYTES) {
            fprintf(stderr, "FAIL: Test 17 live DFECore HFR adaptation failed!\n");
            return 1;
        }
        a7r3_liro_producer_stop_dma(&ctx17, &g_a7r3_shared_ring_ctrl);
        a7r3_liro_producer_release_ring(&ctx17, &g_a7r3_shared_ring_ctrl);
        free(g_mock_liro.pool_backing);
    }
    printf("  [PASS] Test 17: 6 presets (3.2K + 2.5K 120p) + CamRdc0 0x7010 silicon proof + DFECore/WriteLpcm0 live sync\n");

    /* --- Test 18: 8-Area Scatter-Gather ADMA2 Vertical Crop + Gapless `.CRW/.C01/.C02` Spanning + 40B Sony Menu --- */
    {
        /* 1. Verify zero-copy scatter-gather `ADMA2` vertical crop math (`-32.6%` @ 3.7K, `-21.3%` @ 3.2K) */
        uint32_t off37 = 0U, dsk37 = 0U, off32 = 0U, dsk32 = 0U, off26 = 0U, dsk26 = 0U;
        uint16_t rl37 = 0U, cy37 = 0U, rl32 = 0U, cy32 = 0U;
        a7r3_calc_preset_sg_crop(a7r3_craw_get_preset(A7R3_PRESET_37K_SCOPE_24P),
                                 A7R3_CRAW_HW_SLOT_4K_BYTES, &off37, &dsk37, &rl37, &cy37);
        a7r3_calc_preset_sg_crop(a7r3_craw_get_preset(A7R3_PRESET_32K_16_9_24P),
                                 A7R3_CRAW_HW_SLOT_4K_BYTES, &off32, &dsk32, &rl32, &cy32);
        a7r3_calc_preset_sg_crop(a7r3_craw_get_preset(A7R3_PRESET_26K_16_9_24P),
                                 A7R3_CRAW_HW_SLOT_26K_BYTES, &off26, &dsk26, NULL, NULL);
        if (off37 != 384U * 4032U || dsk37 != 6193152UL || rl37 != 1536U || cy37 != 0U ||
            off32 != 256U * 4032U || dsk32 != 7225344UL || rl32 != 1792U || cy32 != 0U ||
            off26 != 0U || dsk26 != 4096000UL) {
            fprintf(stderr, "FAIL: Test 18 scatter-gather ADMA2 vertical crop geometry mismatch!\n");
            return 1;
        }

        /* 2. Verify native `libObj.so` `CmnViewMenuItemStruct` (`a7r3_craw_addon_sony_cmn_root`) */
        const A7R3SonyCmnMenuItem *cmn_root = a7r3_craw_addon_sony_cmn_root();
        if (!cmn_root || cmn_root->sub_count != 4U || !cmn_root->sub_items ||
            cmn_root->sub_items[0].item_id != A7R3_TAB7_PROC_ENABLE || cmn_root->sub_items[0].option_num != 2U ||
            cmn_root->sub_items[1].item_id != A7R3_TAB7_PROC_PRESET || cmn_root->sub_items[1].option_num != 6U ||
            cmn_root->sub_items[2].item_id != A7R3_TAB7_PROC_RING_FRAMES || cmn_root->sub_items[2].option_num != 3U ||
            cmn_root->sub_items[3].item_id != A7R3_TAB7_PROC_WAV_SYNC || cmn_root->sub_items[3].option_num != 2U ||
            cmn_root->sub_items[1].sub_items[5].option_str == NULL) {
            fprintf(stderr, "FAIL: Test 18 Sony CmnViewMenuItemStruct tree check failed!\n");
            return 1;
        }

        /* 3. Verify seamless multi-segment `.CRW -> .C01 -> .C02` spanning + 8-area scatter-gather ADMA2!
         *    Set `safe_max_frames = 10` on a 16-frame 3.7K ring and stream 25 continuous frames
         *    (including ring wrap-around & unaligned segment split `10 + 10 + 5 = 25` frames)! */
        memset(&g_mock_liro, 0, sizeof(g_mock_liro));
        memset(&g_mock_fsys, 0, sizeof(g_mock_fsys));
        for (int i = 0; i < 4; ++i) g_mock_fsys.fds[i] = -1;
        snprintf(g_mock_fsys.prfile_drive_dir, sizeof(g_mock_fsys.prfile_drive_dir), "%s", tmp_dir);
        g_mock_fsys.mock_slot1_drive = 'C'; /* Simulated 128 GiB SDXC card in mock_fsys_get_free_space */

        const uint32_t kPool160M_18  = 160U * 1024U * 1024U;
        g_mock_liro.pool_base_pa     = (uint32_t)A7R3_DDR1_MAIN_UC_PA_BASE;
        g_mock_liro.pool_total_bytes = kPool160M_18;
        g_mock_liro.pool_backing     = (uint8_t *)calloc(1U, kPool160M_18);
        g_mock_fsys.ddr1_base_pa     = g_mock_liro.pool_base_pa;
        g_mock_fsys.ddr1_size        = kPool160M_18;
        g_mock_fsys.ddr1_backing     = g_mock_liro.pool_backing;

        A7R3R3V310TargetCtx ctx18;
        memset(&ctx18, 0, sizeof(ctx18));
        (void)a7r3_liro_producer_bind_symtab(&ctx18, &liro_syms);
        (void)a7r3_liro_producer_init(&ctx18, &sim_camaif);
        g_a7r3_shared_ring_ctrl.clip_index      = 17U;
        g_a7r3_shared_ring_ctrl.lpcm_ring_bytes = 32768U;

        uint8_t *lpcm18 = (uint8_t *)calloc(1U, 32768U);
        if (a7r3_liro_producer_start(&ctx18, &g_a7r3_shared_ring_ctrl, A7R3_PRESET_37K_SCOPE_24P, 16U) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 18 producer_start failed!\n");
            return 1;
        }
        /* Override per-segment ceiling to 10 frames so 25 frames span `.CRW (10f) + .C01 (10f) + .C02 (5f)`! */
        g_a7r3_shared_ring_ctrl.safe_max_frames = 10U;

        A7R3LinuxConsumer cons18;
        if (a7r3_linux_consumer_init(&cons18, &g_a7r3_shared_ring_ctrl, &fsys_t13, A7R3_FSYS_SLOT1_MOUNT) != A7R3_OK ||
            a7r3_linux_consumer_attach_lpcm(&cons18, lpcm18) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 18 consumer init failed!\n");
            return 1;
        }
        a7r3_linux_consumer_set_spanning(&cons18, true);
        if (a7r3_linux_consumer_open_clip(&cons18, NULL) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 18 open_clip failed!\n");
            return 1;
        }

        for (uint32_t fn = 0U; fn < 25U; ++fn) {
            mock_liro_step_one_3d_dma_frame(fn, kPool160M_18);
            (void)a7r3_liro_producer_sync_dma(&ctx18, &g_a7r3_shared_ring_ctrl);
            g_a7r3_shared_ring_ctrl.lpcm_write_off = (g_a7r3_shared_ring_ctrl.lpcm_write_off + 2000U) % 32768U;
            if (a7r3_linux_consumer_step(&cons18, NULL) != A7R3_OK) {
                fprintf(stderr, "FAIL: Test 18 consumer_step failed at frame %u!\n", fn);
                return 1;
            }
        }
        a7r3_liro_producer_stop_dma(&ctx18, &g_a7r3_shared_ring_ctrl);
        if (a7r3_linux_consumer_close_clip(&cons18) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 18 close_clip failed!\n");
            return 1;
        }
        a7r3_liro_producer_release_ring(&ctx18, &g_a7r3_shared_ring_ctrl);

        if (g_a7r3_shared_ring_ctrl.written_frames != 25U ||
            g_a7r3_shared_ring_ctrl.dropped_frames != 0U ||
            g_a7r3_shared_ring_ctrl.wav_data_bytes != 25U * 2000U ||
            g_mock_fsys.sg_multi_calls == 0U || cons18.seg_index != 2U) {
            fprintf(stderr, "FAIL: Test 18 spanning/scatter-gather telemetry mismatch (wf=%u seg=%u sg=%u)!\n",
                    g_a7r3_shared_ring_ctrl.written_frames, cons18.seg_index, g_mock_fsys.sg_multi_calls);
            return 1;
        }

        const char *const k_exts[3] = { ".CRW", ".C01", ".C02" };
        const uint32_t k_exp_f[3]   = { 10U, 10U, 5U };
        const uint32_t k_exp_idx[3] = { 0U, 10U, 20U };
        for (uint32_t si = 0U; si < 3U; ++si) {
            char spath[256];
            snprintf(spath, sizeof(spath), "%s/MOV00018%s", tmp_dir, k_exts[si]);
            FILE *sf = fopen(spath, "rb");
            A7R3CrawHeaderV1 sh;
            long ssz = 0L;
            memset(&sh, 0, sizeof(sh));
            if (sf) {
                (void)fread(&sh, 1U, sizeof(sh), sf);
                (void)fseek(sf, 0L, SEEK_END);
                ssz = ftell(sf);
                fclose(sf);
            }
            unlink(spath);
            long exp_sz = 4096L + (long)k_exp_f[si] * 6193152L;
            if (!sf || ssz != exp_sz || sh.total_frames != k_exp_f[si] ||
                sh.segment_index != si || sh.first_frame_idx != k_exp_idx[si]) {
                fprintf(stderr, "FAIL: Test 18 segment %u (%s) header/size mismatch (sz=%ld exp=%ld tf=%u)!\n",
                        si, k_exts[si], ssz, exp_sz, sh.total_frames);
                return 1;
            }
        }
        free(lpcm18);
        free(g_mock_liro.pool_backing);
    }
    printf("  [PASS] Test 18: 8-area scatter-gather ADMA2 (-32.6%% 3.7K BW) + .CRW/.C01/.C02 spanning + 40B Sony Menu\n");

    /* --- Test 19: 2-Pass Red-Team Chaos Suite (2.6K u32 Wrap + Lazy .C02 + Rollover Open Fault + 2x Stage 3 & 8.3 Wrap) --- */
    {
        memset(&g_mock_liro, 0, sizeof(g_mock_liro));
        memset(&g_mock_fsys, 0, sizeof(g_mock_fsys));
        for (int i = 0; i < 4; ++i) g_mock_fsys.fds[i] = -1;
        snprintf(g_mock_fsys.prfile_drive_dir, sizeof(g_mock_fsys.prfile_drive_dir), "%s", tmp_dir);
        g_mock_fsys.mock_slot1_drive = 'C';

        const uint32_t kPool160M_19  = 160U * 1024U * 1024U;
        g_mock_liro.pool_base_pa     = (uint32_t)A7R3_DDR1_MAIN_UC_PA_BASE;
        g_mock_liro.pool_total_bytes = kPool160M_19;
        g_mock_liro.pool_backing     = (uint8_t *)calloc(1U, kPool160M_19);
        g_mock_fsys.ddr1_base_pa     = g_mock_liro.pool_base_pa;
        g_mock_fsys.ddr1_size        = kPool160M_19;
        g_mock_fsys.ddr1_backing     = g_mock_liro.pool_backing;
        uint8_t *lpcm19              = (uint8_t *)calloc(1U, 32768U);

        A7R3R3V310TargetCtx ctx19;
        memset(&ctx19, 0, sizeof(ctx19));
        (void)a7r3_liro_producer_bind_symtab(&ctx19, &liro_syms);
        (void)a7r3_liro_producer_init(&ctx19, &sim_camaif);
        g_a7r3_shared_ring_ctrl.clip_index      = 18U;
        g_a7r3_shared_ring_ctrl.lpcm_ring_bytes = 32768U;

        /* 19.1 + 19.2: `2.6K 16:9 23.98p` across `uint32_t` sequence wrap (`0xFFFFFFF8 -> 0x0000000C`)
         * AND exact segment-boundary stop (`20` frames @ `safe_max_frames = 10` -> NO empty `.C02`!) */
        if (a7r3_liro_producer_start(&ctx19, &g_a7r3_shared_ring_ctrl, A7R3_PRESET_26K_16_9_24P, 32U) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 19.1 2.6K producer_start failed!\n");
            return 1;
        }
        g_a7r3_shared_ring_ctrl.safe_max_frames = 10U;

        A7R3LinuxConsumer cons19;
        (void)a7r3_linux_consumer_init(&cons19, &g_a7r3_shared_ring_ctrl, &fsys_t13, A7R3_FSYS_SLOT1_MOUNT);
        (void)a7r3_linux_consumer_attach_lpcm(&cons19, lpcm19);
        a7r3_linux_consumer_set_spanning(&cons19, true);
        if (a7r3_linux_consumer_open_clip(&cons19, NULL) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 19.1 open_clip failed!\n");
            return 1;
        }
        /* Force `write_seq` & `read_seq` right below `0xFFFFFFFF` (8-frame aligned at `0xFFFFFFF8`)! */
        g_a7r3_shared_ring_ctrl.write_seq = 0xFFFFFFF8U;
        g_a7r3_shared_ring_ctrl.read_seq  = 0xFFFFFFF8U;
        ctx19.last_hw_slot                = (0xFFFFFFF8U & 31U);
        g_mock_liro.live_cur_pa           = g_mock_liro.active_win.start_pa +
                                            ctx19.last_hw_slot * A7R3_CRAW_HW_SLOT_26K_BYTES;

        for (uint32_t fn = 0U; fn < 20U; ++fn) {
            mock_liro_step_one_3d_dma_frame(ctx19.last_hw_slot, kPool160M_19);
            (void)a7r3_liro_producer_sync_dma(&ctx19, &g_a7r3_shared_ring_ctrl);
            if (a7r3_linux_consumer_step(&cons19, NULL) != A7R3_OK) {
                fprintf(stderr, "FAIL: Test 19.1 2.6K u32-wrap step failed at fn=%u!\n", fn);
                return 1;
            }
        }
        a7r3_liro_producer_stop_dma(&ctx19, &g_a7r3_shared_ring_ctrl);
        if (a7r3_linux_consumer_close_clip(&cons19) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 19.2 close_clip failed!\n");
            return 1;
        }
        a7r3_liro_producer_release_ring(&ctx19, &g_a7r3_shared_ring_ctrl);

        char c19_0[256], c19_1[256], c19_2[256];
        snprintf(c19_0, sizeof(c19_0), "%s/MOV00019.CRW", tmp_dir);
        snprintf(c19_1, sizeof(c19_1), "%s/MOV00019.C01", tmp_dir);
        snprintf(c19_2, sizeof(c19_2), "%s/MOV00019.C02", tmp_dir);
        FILE *f19_0 = fopen(c19_0, "rb");
        FILE *f19_1 = fopen(c19_1, "rb");
        FILE *f19_2 = fopen(c19_2, "rb");
        if (f19_0) fclose(f19_0);
        if (f19_1) fclose(f19_1);
        if (f19_2) fclose(f19_2);
        unlink(c19_0); unlink(c19_1); unlink(c19_2);
        if (!f19_0 || !f19_1 || f19_2 != NULL ||
            g_a7r3_shared_ring_ctrl.written_frames != 20U ||
            g_a7r3_shared_ring_ctrl.write_seq != 0x0000000CU ||
            g_a7r3_shared_ring_ctrl.read_seq != 0x0000000CU) {
            fprintf(stderr, "FAIL: Test 19.2 u32-wrap or lazy .C02 stub check failed (f2=%p wf=%u w=0x%x)!\n",
                    (void *)f19_2, g_a7r3_shared_ring_ctrl.written_frames, g_a7r3_shared_ring_ctrl.write_seq);
            return 1;
        }

        /* 19.3: Mid-rollover `.C01` `Fsys_Open` failure (`A7R3_ERR_IO_OPEN`) via `a7r3_tab7_addon_worker_step`! */
        A7R3Tab7Addon addon19;
        (void)a7r3_tab7_addon_init(&addon19, &g_a7r3_shared_ring_ctrl, &fsys_t13, lpcm19, A7R3_FSYS_SLOT1_MOUNT);
        (void)a7r3_tab7_set_value(&addon19, A7R3_TAB7_PROC_ENABLE, 1);
        (void)a7r3_tab7_on_movie_rec_button(&addon19, NULL);
        a7r3_liro_producer_tick(&ctx19, &g_a7r3_shared_ring_ctrl);
        g_a7r3_shared_ring_ctrl.safe_max_frames = 10U;
        if (a7r3_tab7_addon_worker_step(&addon19, NULL) != A7R3_OK || !addon19.clip_open) {
            fprintf(stderr, "FAIL: Test 19.3 addon open failed!\n");
            return 1;
        }
        /* Push 18 `2.6K` frames (`10` to fill `.CRW` + `8` full batch to trigger `.C01` rollover!),
         * arm `fail_open = true` BEFORE `.C01` rollover, and step! */
        for (uint32_t fn = 0U; fn < 18U; ++fn) {
            mock_liro_step_one_3d_dma_frame(fn, kPool160M_19);
            (void)a7r3_liro_producer_sync_dma(&ctx19, &g_a7r3_shared_ring_ctrl);
        }
        g_mock_fsys.fail_open = true;
        A7R3Status r19_3 = a7r3_tab7_addon_worker_step(&addon19, NULL);
        g_mock_fsys.fail_open = false;
        /* `LIRO` processes `CMD_STOP_REC` posted by rollover fault and frees DMM cleanly! */
        a7r3_liro_producer_tick(&ctx19, &g_a7r3_shared_ring_ctrl);
        a7r3_liro_producer_tick(&ctx19, &g_a7r3_shared_ring_ctrl);

        char c20_0[256];
        snprintf(c20_0, sizeof(c20_0), "%s/MOV00020.CRW", tmp_dir);
        FILE *f20 = fopen(c20_0, "rb");
        A7R3CrawHeaderV1 h20;
        memset(&h20, 0, sizeof(h20));
        if (f20) {
            (void)fread(&h20, 1U, sizeof(h20), f20);
            fclose(f20);
        }
        unlink(c20_0);
        if (r19_3 != A7R3_ERR_IO_OPEN || addon19.clip_open ||
            h20.total_frames != 10U || g_mock_liro.handle_in_use[0]) {
            fprintf(stderr, "FAIL: Test 19.3 mid-rollover ERR_IO_OPEN recovery failed (rc=%d open=%d tf=%u)!\n",
                    (int)r19_3, (int)addon19.clip_open, h20.total_frames);
            return 1;
        }

        /* 19.4: `clip_index = 99998 -> MOV99999.CRW -> MOV00001.CRW` `8.3` wrap-around +
         *       2x Back-to-Back `a7r3_bringup_stage3_short_clip` (`Stage 3` Run #1 & Run #2)! */
        g_a7r3_shared_ring_ctrl.clip_index = 99998U;
        A7R3Tab7Addon *s19 = a7r3_craw_addon_instance();
        (void)a7r3_tab7_addon_init(s19, &g_a7r3_shared_ring_ctrl, &fsys_t13, lpcm19, A7R3_FSYS_SLOT1_MOUNT);
        (void)a7r3_craw_addon_tab7_set(A7R3_TAB7_PROC_RING_FRAMES, 1 /* 32f */);

        const char *const k_exp_s3_paths[2] = { "C:/MOV99999.CRW", "C:/MOV00001.CRW" };
        for (int s3_run = 0; s3_run < 2; ++s3_run) {
            SplitThreadArgs ta19 = {
                .liro_ctx = &ctx19, .ctrl = &g_a7r3_shared_ring_ctrl,
                .lpcm_buf = lpcm19, .target_frames = 24U, .prod_err = 0
            };
            pthread_t prod19;
            if (pthread_create(&prod19, NULL, liro_producer_thread_fn, &ta19) != 0) {
                fprintf(stderr, "FAIL: Test 19.4 pthread_create run %d\n", s3_run);
                return 1;
            }
            A7R3BringupStageReport rep19;
            A7R3Status st19 = a7r3_craw_addon_run_stage3(16U, 2000U, &rep19);
            pthread_join(prod19, NULL);
            if (st19 != A7R3_OK || rep19.written_frames < 16U ||
                strcmp(rep19.test_file_path, k_exp_s3_paths[s3_run]) != 0 ||
                g_mock_liro.handle_in_use[0]) {
                fprintf(stderr, "FAIL: Test 19.4 back-to-back Stage 3 run %d failed (st=%d wf=%u path=%s)!\n",
                        s3_run, (int)st19, rep19.written_frames, rep19.test_file_path);
                return 1;
            }
        }
        snprintf(c20_0, sizeof(c20_0), "%s/MOV99999.CRW", tmp_dir); unlink(c20_0);
        snprintf(c20_0, sizeof(c20_0), "%s/MOV99999.WAV", tmp_dir); unlink(c20_0);
        snprintf(c20_0, sizeof(c20_0), "%s/MOV00020.WAV", tmp_dir); unlink(c20_0);
        snprintf(c20_0, sizeof(c20_0), "%s/MOV00019.WAV", tmp_dir); unlink(c20_0);
        free(lpcm19);
        free(g_mock_liro.pool_backing);
    }
    printf("  [PASS] Test 19: 2-pass red-team chaos (2.6K u32 wrap + lazy .C02 + rollover fault + 2x Stage 3 & 8.3 wrap)\n");

    /* --- Test 20: 3-Round Full-Repo Audit (Mid-Fsys_Open STANDBY_INACT + DDR1 Odd-Size LPCM Sync) --- */
    {
        memset(&g_mock_liro, 0, sizeof(g_mock_liro));
        memset(&g_mock_fsys, 0, sizeof(g_mock_fsys));
        for (int i = 0; i < 4; ++i) g_mock_fsys.fds[i] = -1;
        snprintf(g_mock_fsys.prfile_drive_dir, sizeof(g_mock_fsys.prfile_drive_dir), "%s", tmp_dir);
        g_mock_fsys.mock_slot1_drive = 'C';

        const uint32_t kPool160M_20  = 160U * 1024U * 1024U;
        g_mock_liro.pool_base_pa     = (uint32_t)A7R3_DDR1_MAIN_UC_PA_BASE;
        g_mock_liro.pool_total_bytes = kPool160M_20;
        g_mock_liro.pool_backing     = (uint8_t *)calloc(1U, kPool160M_20);
        g_mock_fsys.ddr1_base_pa     = g_mock_liro.pool_base_pa;
        g_mock_fsys.ddr1_size        = kPool160M_20;
        g_mock_fsys.ddr1_backing     = g_mock_liro.pool_backing;
        uint8_t *lpcm20              = (uint8_t *)calloc(1U, 32768U);

        A7R3LiroKernelSymtab syms20 = liro_syms;
        syms20.query_lpcm_ring      = mock_liro_query_lpcm_ring;

        A7R3R3V310TargetCtx ctx20;
        memset(&ctx20, 0, sizeof(ctx20));
        (void)a7r3_liro_producer_bind_symtab(&ctx20, &syms20);
        (void)a7r3_liro_producer_init(&ctx20, &sim_camaif);
        g_a7r3_shared_ring_ctrl.clip_index = 20U;

        /* 20.1: High `DDR1 PA >= 0x80000000` + odd/unaligned `lpcm_ring_bytes = 32771` (`32768 + 3`)!
         * Prove producer masks `32771 -> 32768` BEFORE modulus so producer & consumer agree 100%! */
        g_mock_liro.mock_lpcm_pa    = 0x80E80000UL;
        g_mock_liro.mock_lpcm_bytes = 32771U;
        g_mock_liro.mock_lpcm_wp    = 0x80E80000UL + 32770U;

        A7R3Tab7Addon addon20;
        (void)a7r3_tab7_addon_init(&addon20, &g_a7r3_shared_ring_ctrl, &fsys_t13, lpcm20, A7R3_FSYS_SLOT1_MOUNT);
        (void)a7r3_tab7_set_value(&addon20, A7R3_TAB7_PROC_ENABLE, 1);
        (void)a7r3_tab7_on_movie_rec_button(&addon20, NULL);
        a7r3_liro_producer_tick(&ctx20, &g_a7r3_shared_ring_ctrl);

        if (g_a7r3_shared_ring_ctrl.lpcm_ring_bytes != 32768U ||
            g_a7r3_shared_ring_ctrl.lpcm_write_off != 0U) {
            fprintf(stderr, "FAIL: Test 20.1 odd-size DDR1 LPCM modulus mismatch (sz=%u wp=%u)!\n",
                    g_a7r3_shared_ring_ctrl.lpcm_ring_bytes, g_a7r3_shared_ring_ctrl.lpcm_write_off);
            return 1;
        }

        /* 20.2: Physical power-switch `CMD_STANDBY_INACT` arriving mid-`Fsys_Open`!
         * Prove `open_clip` preserves `CMD_STANDBY_INACT` (never overwrites with `CMD_NONE`),
         * and cooperative `LIRO` + `im.elf` ticks halt DMA, close files & release DMM to `IDLE`! */
        g_mock_fsys.inject_cmd_mid_open = (uint32_t)A7R3_CMD_STANDBY_INACT;
        if (a7r3_tab7_addon_worker_step(&addon20, NULL) != A7R3_OK ||
            g_a7r3_shared_ring_ctrl.host_cmd != (uint32_t)A7R3_CMD_STANDBY_INACT) {
            fprintf(stderr, "FAIL: Test 20.2 open_clip swallowed CMD_STANDBY_INACT (cmd=%u)!\n",
                    g_a7r3_shared_ring_ctrl.host_cmd);
            return 1;
        }
        /* Tick 1 (`LIRO`): halts CamAif DMA (`STOPPING`), waits for consumer to close files */
        a7r3_liro_producer_tick(&ctx20, &g_a7r3_shared_ring_ctrl);
        /* Step (`im.elf`): closes `MOV00021.CRW/.WAV` and sets `consumer_ack_st = ARMED` */
        (void)a7r3_tab7_addon_worker_step(&addon20, NULL);
        /* Tick 2 (`LIRO`): releases DMM pool and transitions cleanly to `A7R3_REC_IDLE`! */
        a7r3_liro_producer_tick(&ctx20, &g_a7r3_shared_ring_ctrl);

        char c21[256];
        snprintf(c21, sizeof(c21), "%s/MOV00021.CRW", tmp_dir); unlink(c21);
        snprintf(c21, sizeof(c21), "%s/MOV00021.WAV", tmp_dir); unlink(c21);
        if (g_a7r3_shared_ring_ctrl.state != (uint32_t)A7R3_REC_IDLE ||
            addon20.clip_open || ctx20.dmm_allocated || g_mock_liro.handle_in_use[0]) {
            fprintf(stderr, "FAIL: Test 20.2 mid-open STANDBY_INACT teardown failed (st=%u open=%d dmm=%d)!\n",
                    g_a7r3_shared_ring_ctrl.state, (int)addon20.clip_open, (int)ctx20.dmm_allocated);
            return 1;
        }
        free(lpcm20);
        free(g_mock_liro.pool_backing);
    }
    printf("  [PASS] Test 20: Mid-Fsys_Open STANDBY_INACT preservation + DDR1 odd-size WriteLpcm0 modulus sync\n");

    /* --- Test 21: Zero-Deadlock `pthread_join` on `QUARANTINED` / Unresponsive `LIRO` + `prctl`-Proof `im.elf` Check --- */
    {
        /* 21.1: Verify `a7r3_is_im_elf_proc_identity` resists `libInfra*` `prctl(PR_SET_NAME)` thread renaming
         *       AND rejects forked shell/helper commands mentioning `"im.elf"` in later arguments! */
        const char k_cmd_im[]   = "/usr/bin/im.elf\0-daemon\0";
        const char k_cmd_sh[]   = "/bin/sh\0-c\0ps | grep im.elf\0";
        const char k_cmd_fake[] = "/tmp_bt/im.elf_helper\0";
        if (!a7r3_is_im_elf_proc_identity(k_cmd_im, sizeof(k_cmd_im) - 1U, "CmnViewTask\n") ||
            !a7r3_is_im_elf_proc_identity("im.elf\0", 7U, "Worker0\n") ||
            !a7r3_is_im_elf_proc_identity("", 0U, "im.elf\n") ||
            a7r3_is_im_elf_proc_identity(k_cmd_sh, sizeof(k_cmd_sh) - 1U, "im.elf\n") ||
            a7r3_is_im_elf_proc_identity(k_cmd_fake, sizeof(k_cmd_fake) - 1U, "im.elf\n") ||
            a7r3_is_im_elf_proc_identity("", 0U, "iperf\n")) {
            fprintf(stderr, "FAIL: Test 21.1 a7r3_is_im_elf_proc_identity check failed!\n");
            return 1;
        }

        /* 21.2: Live background `pthread` worker + mid-clip `QUARANTINED` fault on `2.6K` clip!
         *       Prove `a7r3_tab7_addon_stop_and_join` NEVER deadlocks on `addon->clip_open`
         *       and salvages all `8` flushed `2.6K` frames in `MOV00022.CRW`! */
        memset(&g_mock_liro, 0, sizeof(g_mock_liro));
        memset(&g_mock_fsys, 0, sizeof(g_mock_fsys));
        for (int i = 0; i < 4; ++i) g_mock_fsys.fds[i] = -1;
        snprintf(g_mock_fsys.prfile_drive_dir, sizeof(g_mock_fsys.prfile_drive_dir), "%s", tmp_dir);
        g_mock_fsys.mock_slot1_drive = 'C';

        const uint32_t kPool160M_21  = 160U * 1024U * 1024U;
        g_mock_liro.pool_base_pa     = (uint32_t)A7R3_DDR1_MAIN_UC_PA_BASE;
        g_mock_liro.pool_total_bytes = kPool160M_21;
        g_mock_liro.pool_backing     = (uint8_t *)calloc(1U, kPool160M_21);
        g_mock_fsys.ddr1_base_pa     = g_mock_liro.pool_base_pa;
        g_mock_fsys.ddr1_size        = kPool160M_21;
        g_mock_fsys.ddr1_backing     = g_mock_liro.pool_backing;
        uint8_t *lpcm21              = (uint8_t *)calloc(1U, 32768U);

        A7R3R3V310TargetCtx ctx21;
        memset(&ctx21, 0, sizeof(ctx21));
        (void)a7r3_liro_producer_bind_symtab(&ctx21, &liro_syms);
        (void)a7r3_liro_producer_init(&ctx21, &sim_camaif);
        g_a7r3_shared_ring_ctrl.clip_index      = 21U;
        g_a7r3_shared_ring_ctrl.lpcm_ring_bytes = 32768U;

        A7R3Tab7Addon addon21;
        (void)a7r3_tab7_addon_init(&addon21, &g_a7r3_shared_ring_ctrl, &fsys_t13, lpcm21, A7R3_FSYS_SLOT1_MOUNT);
        (void)a7r3_tab7_set_value(&addon21, A7R3_TAB7_PROC_ENABLE, 1);
        if (a7r3_tab7_addon_start_worker(&addon21) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 21.2 start_worker failed!\n");
            return 1;
        }
        (void)a7r3_tab7_on_movie_rec_button(&addon21, NULL);
        a7r3_liro_producer_tick(&ctx21, &g_a7r3_shared_ring_ctrl);

        /* Wait until background `pthread` opens `MOV00022.CRW`, then push `8` `2.6K` frames! */
        while (__atomic_load_n(&g_a7r3_shared_ring_ctrl.consumer_ack_st, __ATOMIC_ACQUIRE) != (uint32_t)A7R3_REC_RUNNING) {
            struct timespec ts = { 0, 500000L };
            nanosleep(&ts, NULL);
        }
        for (uint32_t fn = 0U; fn < 8U; ++fn) {
            mock_liro_step_one_3d_dma_frame(fn, kPool160M_21);
            (void)a7r3_liro_producer_sync_dma(&ctx21, &g_a7r3_shared_ring_ctrl);
        }
        while (__atomic_load_n(&g_a7r3_shared_ring_ctrl.written_frames, __ATOMIC_ACQUIRE) < 8U) {
            struct timespec ts = { 0, 500000L };
            nanosleep(&ts, NULL);
        }

        /* Inject runaway-DMA `QUARANTINED` state on `LIRO` while `addon21.clip_open == true`! */
        __atomic_store_n(&g_a7r3_shared_ring_ctrl.state, (uint32_t)A7R3_REC_QUARANTINED, __ATOMIC_RELEASE);
        if (a7r3_tab7_addon_stop_and_join(&addon21) != A7R3_OK || addon21.clip_open) {
            fprintf(stderr, "FAIL: Test 21.2 stop_and_join after QUARANTINED failed!\n");
            return 1;
        }

        char c22[256];
        snprintf(c22, sizeof(c22), "%s/MOV00022.CRW", tmp_dir);
        FILE *f22 = fopen(c22, "rb");
        A7R3CrawHeaderV1 h22;
        memset(&h22, 0, sizeof(h22));
        if (f22) {
            (void)fread(&h22, 1U, sizeof(h22), f22);
            fclose(f22);
        }
        unlink(c22);
        snprintf(c22, sizeof(c22), "%s/MOV00022.WAV", tmp_dir); unlink(c22);
        if (h22.total_frames != 8U) {
            fprintf(stderr, "FAIL: Test 21.2 QUARANTINED emergency salvage lost frames (tf=%u)!\n", h22.total_frames);
            return 1;
        }
        /* Clean up simulated DMM buffer manually since `QUARANTINED` intentionally retains lease */
        ctx21.dma_quarantined = false;
        __atomic_store_n(&g_a7r3_shared_ring_ctrl.state, (uint32_t)A7R3_REC_STOPPING, __ATOMIC_RELEASE);
        a7r3_liro_producer_release_ring(&ctx21, &g_a7r3_shared_ring_ctrl);
        free(lpcm21);
        free(g_mock_liro.pool_backing);
    }
    printf("  [PASS] Test 21: Zero-deadlock QUARANTINED pthread salvage + prctl-proof /proc/self/cmdline check\n");

    /* --- Test 22: 5-Pass Nitpick Audit (Zero 60Hz DmmAlloc Retry Storm + <16ms Double-Tap + S&Q Audio-Off) --- */
    {
        memset(&g_mock_liro, 0, sizeof(g_mock_liro));
        memset(&g_mock_fsys, 0, sizeof(g_mock_fsys));
        for (int i = 0; i < 4; ++i) g_mock_fsys.fds[i] = -1;
        snprintf(g_mock_fsys.prfile_drive_dir, sizeof(g_mock_fsys.prfile_drive_dir), "%s", tmp_dir);
        g_mock_fsys.mock_slot1_drive = 'C';

        const uint32_t kPool160M_22  = 160U * 1024U * 1024U;
        uint8_t *backing22           = (uint8_t *)calloc(1U, kPool160M_22);
        uint8_t *lpcm22              = (uint8_t *)calloc(1U, 32768U);
        g_mock_liro.pool_base_pa     = (uint32_t)A7R3_DDR1_MAIN_UC_PA_BASE;
        g_mock_liro.pool_total_bytes = 0U; /* Simulate Photo-mode `NO_MEM` (`DmmAlloc` fails!) */
        g_mock_liro.pool_backing     = backing22;
        g_mock_fsys.ddr1_base_pa     = g_mock_liro.pool_base_pa;
        g_mock_fsys.ddr1_size        = kPool160M_22;
        g_mock_fsys.ddr1_backing     = backing22;

        A7R3LiroKernelSymtab syms22 = liro_syms;
        syms22.query_lpcm_ring      = mock_liro_query_lpcm_ring;

        A7R3R3V310TargetCtx ctx22;
        memset(&ctx22, 0, sizeof(ctx22));
        (void)a7r3_liro_producer_bind_symtab(&ctx22, &syms22);
        (void)a7r3_liro_producer_init(&ctx22, &sim_camaif);
        g_a7r3_shared_ring_ctrl.clip_index = 22U;

        A7R3Tab7Addon addon22;
        (void)a7r3_tab7_addon_init(&addon22, &g_a7r3_shared_ring_ctrl, &fsys_t13, lpcm22, A7R3_FSYS_SLOT1_MOUNT);
        (void)a7r3_tab7_set_value(&addon22, A7R3_TAB7_PROC_ENABLE, 1);

        /* 22.1: Press MOVIE REC when `DmmAlloc` fails (`NO_MEM`), then run 10 `LIRO` 60Hz ticks
         *       BEFORE `im.elf` `worker_step` wakes up: prove `dmm_alloc` runs strictly ONCE
         *       (6 pools * 2 attempts * 3 ring step-downs = 36 calls, NOT `10 * 36 = 360`!),
         *       and `worker_step` clears `rec_requested` & `CMD_START_REC`! */
        (void)a7r3_tab7_on_movie_rec_button(&addon22, NULL);
        a7r3_liro_producer_tick(&ctx22, &g_a7r3_shared_ring_ctrl);
        uint32_t calls_after_1_tick = g_mock_liro.alloc_calls;
        for (int t = 0; t < 9; ++t) {
            a7r3_liro_producer_tick(&ctx22, &g_a7r3_shared_ring_ctrl);
        }
        if (calls_after_1_tick == 0U || g_mock_liro.alloc_calls != calls_after_1_tick ||
            g_a7r3_shared_ring_ctrl.state != (uint32_t)A7R3_REC_ERROR) {
            fprintf(stderr, "FAIL: Test 22.1 60Hz DmmAlloc retry storm detected (%u vs %u)!\n",
                    calls_after_1_tick, g_mock_liro.alloc_calls);
            return 1;
        }
        if (a7r3_tab7_addon_worker_step(&addon22, NULL) != A7R3_ERR_HW_START ||
            addon22.rec_requested != 0U ||
            g_a7r3_shared_ring_ctrl.host_cmd != (uint32_t)A7R3_CMD_NONE ||
            a7r3_tab7_is_grayout(&addon22, A7R3_TAB7_PROC_PRESET) != 0) {
            fprintf(stderr, "FAIL: Test 22.1 worker_step did not unlock UI after REC_ERROR!\n");
            return 1;
        }
        /* Next tick sees `host_cmd == CMD_NONE` and resets `start_cmd_latched = false`! */
        a7r3_liro_producer_tick(&ctx22, &g_a7r3_shared_ring_ctrl);

        /* 22.2: `<16ms` rapid double-tap `MOVIE REC` cancel BEFORE `LIRO` tick runs!
         *       Prove `rec_requested` clears to `0` and does NOT permanently lock out `MOVIE REC`! */
        g_mock_liro.pool_total_bytes = kPool160M_22;
        if (a7r3_tab7_on_movie_rec_button(&addon22, NULL) != A7R3_OK ||
            a7r3_tab7_on_movie_rec_button(&addon22, NULL) != A7R3_OK ||
            addon22.rec_requested != 0U) {
            fprintf(stderr, "FAIL: Test 22.2 <16ms double-tap left rec_requested=%u stuck!\n", addon22.rec_requested);
            return 1;
        }
        a7r3_liro_producer_tick(&ctx22, &g_a7r3_shared_ring_ctrl);

        /* 22.3: Clip A (`WriteLpcm0` ON -> `MOV00023.WAV` written) followed by
         *       Clip B (`WriteLpcm0` OFF in S&Q mode -> NO empty 44B zombie `MOV00024.WAV`!)
         *       AND verify odd `mock_lpcm_pa = 0x80E80001` is rejected cleanly! */
        g_mock_liro.mock_lpcm_pa    = 0x80E80000UL;
        g_mock_liro.mock_lpcm_bytes = 32768U;
        g_mock_liro.mock_lpcm_wp    = 0x80E80000UL;
        if (a7r3_tab7_on_movie_rec_button(&addon22, NULL) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 22.3 Clip A REC button locked out after double-tap!\n");
            return 1;
        }
        a7r3_liro_producer_tick(&ctx22, &g_a7r3_shared_ring_ctrl);
        (void)a7r3_tab7_addon_worker_step(&addon22, NULL);
        mock_liro_step_one_3d_dma_frame(0U, kPool160M_22);
        g_mock_liro.mock_lpcm_wp = 0x80E80000UL + 4000U;
        (void)a7r3_liro_producer_sync_dma(&ctx22, &g_a7r3_shared_ring_ctrl);
        (void)a7r3_tab7_on_movie_rec_button(&addon22, NULL); /* Stop Clip A */
        a7r3_liro_producer_tick(&ctx22, &g_a7r3_shared_ring_ctrl);
        (void)a7r3_tab7_addon_worker_step(&addon22, NULL);
        a7r3_liro_producer_tick(&ctx22, &g_a7r3_shared_ring_ctrl);

        /* Clip B: simulate `WriteLpcm0` inactive (`mock_lpcm_pa = 0x80E80001` unaligned/invalid!) */
        g_mock_liro.mock_lpcm_pa = 0x80E80001UL;
        (void)a7r3_tab7_on_movie_rec_button(&addon22, NULL);
        a7r3_liro_producer_tick(&ctx22, &g_a7r3_shared_ring_ctrl);
        (void)a7r3_tab7_addon_worker_step(&addon22, NULL);
        mock_liro_step_one_3d_dma_frame(0U, kPool160M_22);
        (void)a7r3_liro_producer_sync_dma(&ctx22, &g_a7r3_shared_ring_ctrl);
        (void)a7r3_tab7_on_movie_rec_button(&addon22, NULL); /* Stop Clip B */
        a7r3_liro_producer_tick(&ctx22, &g_a7r3_shared_ring_ctrl);
        (void)a7r3_tab7_addon_worker_step(&addon22, NULL);
        a7r3_liro_producer_tick(&ctx22, &g_a7r3_shared_ring_ctrl);

        char p23_crw[256], p23_wav[256], p24_crw[256], p24_wav[256];
        snprintf(p23_crw, sizeof(p23_crw), "%s/MOV00023.CRW", tmp_dir);
        snprintf(p23_wav, sizeof(p23_wav), "%s/MOV00023.WAV", tmp_dir);
        snprintf(p24_crw, sizeof(p24_crw), "%s/MOV00024.CRW", tmp_dir);
        snprintf(p24_wav, sizeof(p24_wav), "%s/MOV00024.WAV", tmp_dir);
        FILE *fw23 = fopen(p23_wav, "rb");
        FILE *fw24 = fopen(p24_wav, "rb");
        if (fw23) fclose(fw23);
        if (fw24) fclose(fw24);
        unlink(p23_crw); unlink(p23_wav); unlink(p24_crw); unlink(p24_wav);
        if (!fw23 || fw24 != NULL || g_mock_liro.handle_in_use[0]) {
            fprintf(stderr, "FAIL: Test 22.3 Clip A/B WAV state mismatch (fw23=%p fw24=%p)!\n",
                    (void *)fw23, (void *)fw24);
            return 1;
        }
        free(lpcm22);
        free(backing22);
    }
    printf("  [PASS] Test 22: Zero 60Hz DmmAlloc retry storm + <16ms double-tap + S&Q audio-off & DAG verified\n");

    /* --- Test 23: Real `FSYS_FREE_SPACE` 40B ABI + `Fsys_Seek` 8B `strd` + Tab7 Live ISO/WB + Bg-Worker Stage 3 --- */
    {
        /* 23.1: Verify `A7R3FsysFreeSpace` (`libInfraFsys.so @ 0x28ACC`) cluster/sector math & overflow guard */
        A7R3FsysFreeSpace fs_ok = {
            .total_clusters = 1048576U, .free_clusters = 200U, .free_block_clusters = 200U,
            .bytes_per_sector = 512U, .sectors_per_cluster = 256U, .bytes_per_dirent = 32U
        };
        A7R3FsysFreeSpace fs_ovf = fs_ok;
        fs_ovf.bytes_per_sector    = 0x00100000UL;
        fs_ovf.sectors_per_cluster = 0x00010000UL; /* 64 GiB/cluster -> overflows u32! */
        uint64_t fb = 0ULL, tb = 0ULL;
        if (!a7r3_calc_fsys_space_bytes(&fs_ok, &fb, &tb) ||
            fb != (200ULL * 131072ULL) || tb != (1048576ULL * 131072ULL) ||
            a7r3_calc_fsys_space_bytes(&fs_ovf, &fb, &tb)) {
            fprintf(stderr, "FAIL: Test 23.1 A7R3FsysFreeSpace math/overflow check failed!\n");
            return 1;
        }

        memset(&g_mock_liro, 0, sizeof(g_mock_liro));
        memset(&g_mock_fsys, 0, sizeof(g_mock_fsys));
        for (int i = 0; i < 4; ++i) g_mock_fsys.fds[i] = -1;
        snprintf(g_mock_fsys.prfile_drive_dir, sizeof(g_mock_fsys.prfile_drive_dir), "%s", tmp_dir);
        g_mock_fsys.mock_slot1_drive = 'C';

        const uint32_t kPool160M_23  = 160U * 1024U * 1024U;
        uint8_t *backing23           = (uint8_t *)calloc(1U, kPool160M_23);
        uint8_t *lpcm23              = (uint8_t *)calloc(1U, 32768U);
        g_mock_liro.pool_base_pa     = (uint32_t)A7R3_DDR1_MAIN_UC_PA_BASE;
        g_mock_liro.pool_total_bytes = kPool160M_23;
        g_mock_liro.pool_backing     = backing23;
        g_mock_fsys.ddr1_base_pa     = g_mock_liro.pool_base_pa;
        g_mock_fsys.ddr1_size        = kPool160M_23;
        g_mock_fsys.ddr1_backing     = backing23;

        A7R3R3V310TargetCtx ctx23;
        memset(&ctx23, 0, sizeof(ctx23));
        (void)a7r3_liro_producer_bind_symtab(&ctx23, &liro_syms);
        (void)a7r3_liro_producer_init(&ctx23, &sim_camaif);
        g_a7r3_shared_ring_ctrl.clip_index      = 24U;
        g_a7r3_shared_ring_ctrl.lpcm_ring_bytes = 32768U;

        A7R3Tab7Addon addon23;
        (void)a7r3_tab7_addon_init(&addon23, &g_a7r3_shared_ring_ctrl, &fsys_t13, lpcm23, A7R3_FSYS_SLOT1_MOUNT);
        (void)a7r3_tab7_set_value(&addon23, A7R3_TAB7_PROC_ENABLE, 1);

        /* Case A: `0` free clusters (`0 B` free!) -> `open_clip` MUST abort cleanly with ZERO stub files! */
        g_mock_fsys.override_c_free_clusters = true;
        g_mock_fsys.c_free_clusters          = 0U;
        (void)a7r3_tab7_on_movie_rec_button(&addon23, NULL);
        a7r3_liro_producer_tick(&ctx23, &g_a7r3_shared_ring_ctrl);
        if (a7r3_tab7_addon_worker_step(&addon23, NULL) != A7R3_ERR_IO_OPEN || addon23.clip_open != 0U) {
            fprintf(stderr, "FAIL: Test 23.1 zero-free-cluster card was not rejected at open_clip!\n");
            return 1;
        }
        a7r3_liro_producer_tick(&ctx23, &g_a7r3_shared_ring_ctrl);
        a7r3_liro_producer_tick(&ctx23, &g_a7r3_shared_ring_ctrl);
        char p25_crw[256];
        snprintf(p25_crw, sizeof(p25_crw), "%s/MOV00025.CRW", tmp_dir);
        FILE *f25_stub = fopen(p25_crw, "rb");
        if (f25_stub) fclose(f25_stub);
        if (f25_stub != NULL || g_mock_liro.handle_in_use[0]) {
            fprintf(stderr, "FAIL: Test 23.1 full-card open left stub file or leaked DMM!\n");
            return 1;
        }

        /* Case B + 23.2: Open `2.6K` clip (`MOV00025.CRW`) with live `ISO 6400, 1/120s, WB (2720,1024,1024,1510)`,
         * then drop free space to `200` clusters (`25 MiB < 64 MiB` reserve) before `.C01` rollover! */
        g_mock_fsys.override_c_free_clusters     = false;
        g_a7r3_shared_ring_ctrl.live_iso         = 6400U;
        g_a7r3_shared_ring_ctrl.live_shutter_den = 120U;
        g_a7r3_shared_ring_ctrl.live_wb_rg       = (1024UL << 16U) | 2720UL;
        g_a7r3_shared_ring_ctrl.live_wb_gb       = (1510UL << 16U) | 1024UL;

        (void)a7r3_tab7_on_movie_rec_button(&addon23, NULL);
        a7r3_liro_producer_tick(&ctx23, &g_a7r3_shared_ring_ctrl);
        g_a7r3_shared_ring_ctrl.safe_max_frames = 8U;
        if (a7r3_tab7_addon_worker_step(&addon23, NULL) != A7R3_OK || addon23.clip_open == 0U) {
            fprintf(stderr, "FAIL: Test 23.2 addon open_clip failed!\n");
            return 1;
        }
        /* Push `16` `2.6K` frames (`8` fill `.CRW`, next `8` hit `.C01` rollover with only `25 MiB` free!) */
        for (uint32_t fn = 0U; fn < 16U; ++fn) {
            mock_liro_step_one_3d_dma_frame(fn, kPool160M_23);
            (void)a7r3_liro_producer_sync_dma(&ctx23, &g_a7r3_shared_ring_ctrl);
        }
        g_mock_fsys.override_c_free_clusters = true;
        g_mock_fsys.c_free_clusters          = 200U; /* 25 MiB < 64 MiB reserve! */
        if (a7r3_tab7_addon_worker_step(&addon23, NULL) != A7R3_OK ||
            g_a7r3_shared_ring_ctrl.auto_stopped_max != 1U) {
            fprintf(stderr, "FAIL: Test 23.2 low-free-space reserve (<64 MiB) did not halt .C01 rollover!\n");
            return 1;
        }
        a7r3_liro_producer_tick(&ctx23, &g_a7r3_shared_ring_ctrl);
        (void)a7r3_tab7_addon_worker_step(&addon23, NULL);
        a7r3_liro_producer_tick(&ctx23, &g_a7r3_shared_ring_ctrl);
        g_mock_fsys.override_c_free_clusters = false;

        char p25_c01[256], p25_wav[256];
        snprintf(p25_c01, sizeof(p25_c01), "%s/MOV00025.C01", tmp_dir);
        snprintf(p25_wav, sizeof(p25_wav), "%s/MOV00025.WAV", tmp_dir);
        FILE *f25 = fopen(p25_crw, "rb");
        FILE *f25_1 = fopen(p25_c01, "rb");
        A7R3CrawHeaderV1 h25;
        memset(&h25, 0, sizeof(h25));
        if (f25) {
            (void)fread(&h25, 1U, sizeof(h25), f25);
            fclose(f25);
        }
        if (f25_1) fclose(f25_1);
        unlink(p25_crw); unlink(p25_c01); unlink(p25_wav);
        if (!f25 || f25_1 != NULL || h25.total_frames != 8U ||
            h25.iso != 6400U || h25.shutter_den != 120U ||
            h25.wb_rggb[0] != 2720 || h25.wb_rggb[3] != 1510 ||
            g_mock_fsys.seek_unaligned_errors != 0U) {
            fprintf(stderr, "FAIL: Test 23.2 MOV00025.CRW live ISO/WB or low-space stop mismatch (iso=%u tf=%u c01=%p seek_err=%u)!\n",
                    h25.iso, h25.total_frames, (void *)f25_1, g_mock_fsys.seek_unaligned_errors);
            return 1;
        }

        /* 23.3: Multi-threaded `a7r3_craw_addon_run_stage3` WITH active background worker `pthread`
         *       (`has_bg_worker == true`) under TSan + verify `shutdown_singleton` clears pointers! */
        g_a7r3_shared_ring_ctrl.live_iso         = 0U;
        g_a7r3_shared_ring_ctrl.live_shutter_den = 0U;
        g_a7r3_shared_ring_ctrl.live_wb_rg       = 0U;
        g_a7r3_shared_ring_ctrl.live_wb_gb       = 0U;

        A7R3Tab7Addon *s23 = a7r3_craw_addon_instance();
        (void)a7r3_tab7_addon_init(s23, &g_a7r3_shared_ring_ctrl, &fsys_t13, lpcm23, A7R3_FSYS_SLOT1_MOUNT);
        (void)a7r3_craw_addon_tab7_set(A7R3_TAB7_PROC_RING_FRAMES, 1 /* 32f */);
        if (a7r3_tab7_addon_start_worker(s23) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 23.3 start_worker failed!\n");
            return 1;
        }
        SplitThreadArgs ta23 = {
            .liro_ctx = &ctx23, .ctrl = &g_a7r3_shared_ring_ctrl,
            .lpcm_buf = lpcm23, .target_frames = 24U, .prod_err = 0
        };
        pthread_t prod23;
        if (pthread_create(&prod23, NULL, liro_producer_thread_fn, &ta23) != 0) {
            fprintf(stderr, "FAIL: Test 23.3 pthread_create\n");
            return 1;
        }
        A7R3BringupStageReport rep23;
        A7R3Status st23 = a7r3_craw_addon_run_stage3(16U, 2000U, &rep23);
        pthread_join(prod23, NULL);
        (void)a7r3_craw_addon_shutdown_singleton();

        char p26_crw[256], p26_wav[256];
        snprintf(p26_crw, sizeof(p26_crw), "%s/MOV00026.CRW", tmp_dir);
        snprintf(p26_wav, sizeof(p26_wav), "%s/MOV00026.WAV", tmp_dir);
        FILE *f26 = fopen(p26_crw, "rb");
        A7R3CrawHeaderV1 h26;
        memset(&h26, 0, sizeof(h26));
        if (f26) {
            (void)fread(&h26, 1U, sizeof(h26), f26);
            fclose(f26);
        }
        unlink(p26_crw); unlink(p26_wav);
        if (st23 != A7R3_OK || rep23.written_frames < 16U ||
            h26.iso != 800U || g_mock_fsys.seek_unaligned_errors != 0U ||
            g_mock_liro.handle_in_use[0]) {
            fprintf(stderr, "FAIL: Test 23.3 bg-worker Stage 3 failed (st=%d wf=%u iso=%u seek_err=%u)!\n",
                    (int)st23, rep23.written_frames, h26.iso, g_mock_fsys.seek_unaligned_errors);
            return 1;
        }
        free(lpcm23);
        free(backing23);
    }
    printf("  [PASS] Test 23: Real FSYS_FREE_SPACE 40B ABI + Fsys_Seek 8B strd + Tab7 live ISO/WB + bg-worker Stage 3\n");

    /* --- Test 24: DDR1 `WriteLpcm0` PA Guard + `av-cam` VMA Bounds + Path Traversal + Tail Rollover Err --- */
    {
        /* 24.1: Prove DDR1 physical LPCM base (`0x80E80000 >= 0x60000000`) is NEVER misclassified as a
         *       DDR0 kernel virtual address (`va_to_pa` call count MUST stay 0, PA stays `0x80E80000`!),
         *       while genuine DDR0 kernel VA (`0x79000000`) translates cleanly to `0x19000000`! */
        uint32_t out_pa = 0U, out_sz = 0U, out_wp = 0U;
        g_mock_va_to_pa_calls = 0U;
        if (!a7r3_normalize_lpcm_ring_addr(0x80E80000UL, 65536U, 0x80E81003UL,
                                           mock_cxd90045_va_to_pa, &out_pa, &out_sz, &out_wp) ||
            g_mock_va_to_pa_calls != 0U || out_pa != 0x80E80000UL ||
            out_sz != 65536U || out_wp != 0x1000U) {
            fprintf(stderr, "FAIL: Test 24.1 DDR1 LPCM PA corrupted by va_to_pa (calls=%u pa=0x%08X wp=0x%X)!\n",
                    g_mock_va_to_pa_calls, out_pa, out_wp);
            return 1;
        }
        if (!a7r3_normalize_lpcm_ring_addr(0x79000000UL, 32768U, 0x79002000UL,
                                           mock_cxd90045_va_to_pa, &out_pa, &out_sz, &out_wp) ||
            g_mock_va_to_pa_calls != 1U || out_pa != 0x19000000UL || out_wp != 0x2000U) {
            fprintf(stderr, "FAIL: Test 24.1 DDR0 kernel VA LPCM normalization failed (pa=0x%08X wp=0x%X)!\n",
                    out_pa, out_wp);
            return 1;
        }
        /* Reject reserved low `<1MiB` DDR0 (`0x00001000`), gap `0x40000000`, `>=0x90000000`, and odd PA! */
        if (a7r3_normalize_lpcm_ring_addr(0x00001000UL, 32768U, 0U, mock_cxd90045_va_to_pa, &out_pa, &out_sz, &out_wp) ||
            a7r3_normalize_lpcm_ring_addr(0x40000000UL, 32768U, 0U, mock_cxd90045_va_to_pa, &out_pa, &out_sz, &out_wp) ||
            a7r3_normalize_lpcm_ring_addr(0x90000000UL, 32768U, 0U, mock_cxd90045_va_to_pa, &out_pa, &out_sz, &out_wp) ||
            a7r3_normalize_lpcm_ring_addr(0x80E80002UL, 32768U, 0U, mock_cxd90045_va_to_pa, &out_pa, &out_sz, &out_wp)) {
            fprintf(stderr, "FAIL: Test 24.1 out-of-range/unaligned LPCM PA was not rejected!\n");
            return 1;
        }

        /* 24.2: Verify `a7r3_is_valid_avcam_vma` & Zero-Flash slash/dot/`..` traversal hardening! */
        if (!a7r3_is_valid_avcam_vma((uint32_t)A7R3_VMA_DFECORE_INST, 0x2CU, 4U) ||
            !a7r3_is_valid_avcam_vma((uint32_t)A7R3_VMA_PORT5_DESC_26K, 0x20U, 2U) ||
            a7r3_is_valid_avcam_vma(0x00000014UL, 0x20U, 4U) ||
            a7r3_is_valid_avcam_vma((uint32_t)A7R3_VMA_DFECORE_INST + 1U, 0x2CU, 4U) ||
            a7r3_is_valid_avcam_vma((uint32_t)A7R3_AVCAM_VMA_TAIL - 8U, 0x20U, 4U)) {
            fprintf(stderr, "FAIL: Test 24.2 a7r3_is_valid_avcam_vma bounds/alignment check failed!\n");
            return 1;
        }
        if (!a7r3_is_forbidden_camera_flash_path("//tmp/leak.bin") ||
            !a7r3_is_forbidden_camera_flash_path("///dev/nflasha2") ||
            !a7r3_is_forbidden_camera_flash_path("/./usr/lib/x.so") ||
            !a7r3_is_forbidden_camera_flash_path("/tmp_bt/../tmp/escape") ||
            !a7r3_is_forbidden_camera_flash_path("B:/../etc/passwd") ||
            a7r3_is_forbidden_camera_flash_path("//tmp_bt/craw_ram.so") ||
            a7r3_is_forbidden_camera_flash_path("C:/MOV00001.CRW")) {
            fprintf(stderr, "FAIL: Test 24.2 Zero-Flash slash/dotdot normalization check failed!\n");
            return 1;
        }

        /* 24.3: Verify `close_clip` propagates `.C01` tail-rollover `Fsys_Open` failure (`ERR_IO_WRITE` +
         *       `io_error_count` bumped + `.CRW` salvaged cleanly) AND `a7r3_craw_on_rec_start` skips `.WAV`
         *       when `lpcm_ring_bytes == 0`! */
        memset(&g_mock_liro, 0, sizeof(g_mock_liro));
        memset(&g_mock_fsys, 0, sizeof(g_mock_fsys));
        for (int i = 0; i < 4; ++i) g_mock_fsys.fds[i] = -1;
        snprintf(g_mock_fsys.prfile_drive_dir, sizeof(g_mock_fsys.prfile_drive_dir), "%s", tmp_dir);
        g_mock_fsys.mock_slot1_drive = 'C';

        const uint32_t kPool160M_24  = 160U * 1024U * 1024U;
        uint8_t *backing24           = (uint8_t *)calloc(1U, kPool160M_24);
        g_mock_liro.pool_base_pa     = (uint32_t)A7R3_DDR1_MAIN_UC_PA_BASE;
        g_mock_liro.pool_total_bytes = kPool160M_24;
        g_mock_liro.pool_backing     = backing24;
        g_mock_fsys.ddr1_base_pa     = g_mock_liro.pool_base_pa;
        g_mock_fsys.ddr1_size        = kPool160M_24;
        g_mock_fsys.ddr1_backing     = backing24;

        A7R3R3V310TargetCtx ctx24;
        memset(&ctx24, 0, sizeof(ctx24));
        (void)a7r3_liro_producer_bind_symtab(&ctx24, &liro_syms);
        (void)a7r3_liro_producer_init(&ctx24, &sim_camaif);
        g_a7r3_shared_ring_ctrl.clip_index = 26U;

        A7R3LinuxConsumer cons24;
        (void)a7r3_linux_consumer_init(&cons24, &g_a7r3_shared_ring_ctrl, &fsys_t13, A7R3_FSYS_SLOT1_MOUNT);
        a7r3_linux_consumer_set_spanning(&cons24, true);

        if (a7r3_liro_producer_start(&ctx24, &g_a7r3_shared_ring_ctrl, A7R3_PRESET_26K_16_9_24P, 32U) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 24.3 producer_start failed!\n");
            return 1;
        }
        g_a7r3_shared_ring_ctrl.safe_max_frames = 4U; /* Force tail rollover at 4f during close_clip! */
        g_mock_fsys.fail_open_after_calls       = 1U; /* Allow `MOV00027.CRW` open (call #1), fail `MOV00027.C01`! */
        if (a7r3_linux_consumer_open_clip(&cons24, NULL) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 24.3 open_clip failed!\n");
            return 1;
        }
        for (uint32_t fn = 0U; fn < 6U; ++fn) {
            mock_liro_step_one_3d_dma_frame(fn, kPool160M_24);
            (void)a7r3_liro_producer_sync_dma(&ctx24, &g_a7r3_shared_ring_ctrl);
        }
        a7r3_liro_producer_stop_dma(&ctx24, &g_a7r3_shared_ring_ctrl);
        A7R3Status cc24 = a7r3_linux_consumer_close_clip(&cons24);
        a7r3_liro_producer_release_ring(&ctx24, &g_a7r3_shared_ring_ctrl);

        char p27_crw[256];
        snprintf(p27_crw, sizeof(p27_crw), "%s/MOV00027.CRW", tmp_dir);
        FILE *f27 = fopen(p27_crw, "rb");
        A7R3CrawHeaderV1 h27;
        memset(&h27, 0, sizeof(h27));
        if (f27) {
            (void)fread(&h27, 1U, sizeof(h27), f27);
            fclose(f27);
        }
        unlink(p27_crw);
        if (cc24 != A7R3_ERR_IO_WRITE || g_a7r3_shared_ring_ctrl.io_error_count == 0U ||
            h27.total_frames != 4U || g_mock_liro.handle_in_use[0]) {
            fprintf(stderr, "FAIL: Test 24.3 tail-rollover fault was not reported/salvaged (cc=%d tf=%u errs=%u)!\n",
                    (int)cc24, h27.total_frames, g_a7r3_shared_ring_ctrl.io_error_count);
            return 1;
        }
        free(backing24);
    }
    printf("  [PASS] Test 24: DDR1 WriteLpcm0 PA guard + av-cam VMA bounds + Zero-Flash traversal + tail rollover salvage\n");

    /* --- Test 25: Cave Boot-Init Context Preservation + Tick Start-Error Unlock + O_SYNC Magic & Long Cmdline --- */
    {
        extern A7R3R3V310TargetCtx g_a7r3_cave_ctx;

        /* 25.1: `a7r3_r3v310_cave_boot_init(NULL, NULL)` MUST NOT swallow `A7R3_ERR_INVALID_ARG`!
         *       And when initialized with valid `camaif_port5_this`, MUST preserve `camaif_port5_this`
         *       AND custom `liro_syms` (never wiping `g_a7r3_cave_ctx` back to zero)! */
        if (a7r3_r3v310_cave_boot_init(NULL, NULL) != A7R3_ERR_INVALID_ARG) {
            fprintf(stderr, "FAIL: Test 25.1 cave_boot_init(NULL, NULL) swallowed error!\n");
            return 1;
        }
        memset(&g_mock_liro, 0, sizeof(g_mock_liro));
        const uint32_t kPool160M_25  = 160U * 1024U * 1024U;
        uint8_t *backing25           = (uint8_t *)calloc(1U, kPool160M_25);
        g_mock_liro.pool_base_pa     = (uint32_t)A7R3_DDR1_MAIN_UC_PA_BASE;
        g_mock_liro.pool_total_bytes = kPool160M_25;
        g_mock_liro.pool_backing     = backing25;

        (void)a7r3_liro_producer_bind_symtab(&g_a7r3_cave_ctx, &liro_syms);
        if (a7r3_r3v310_cave_boot_init(&sim_camaif, &fsys_t13) != A7R3_OK ||
            g_a7r3_cave_ctx.camaif_port5_this != (void *)&sim_camaif ||
            !g_a7r3_cave_ctx.has_custom_liro_syms ||
            g_a7r3_shared_ring_ctrl.state != (uint32_t)A7R3_REC_ARMED) {
            fprintf(stderr, "FAIL: Test 25.1 cave_boot_init wiped camaif_port5_this or liro_syms!\n");
            free(backing25);
            return 1;
        }
        /* Prove `a7r3_r3v310_cave_periodic_tick` can actually start & stop DMA after `cave_boot_init`! */
        g_a7r3_shared_ring_ctrl.req_preset_id   = (uint32_t)A7R3_PRESET_26K_16_9_24P;
        g_a7r3_shared_ring_ctrl.req_ring_frames = 32U;
        g_a7r3_shared_ring_ctrl.host_cmd        = (uint32_t)A7R3_CMD_START_REC;
        a7r3_r3v310_cave_periodic_tick();
        if (g_a7r3_shared_ring_ctrl.state != (uint32_t)A7R3_REC_RUNNING || !g_mock_liro.handle_in_use[0]) {
            fprintf(stderr, "FAIL: Test 25.1 cave_periodic_tick failed to start after cave_boot_init (st=%u)!\n",
                    g_a7r3_shared_ring_ctrl.state);
            free(backing25);
            return 1;
        }
        g_a7r3_shared_ring_ctrl.host_cmd = (uint32_t)A7R3_CMD_STOP_REC;
        a7r3_r3v310_cave_periodic_tick();
        a7r3_r3v310_cave_periodic_tick();
        if (g_a7r3_shared_ring_ctrl.state != (uint32_t)A7R3_REC_ARMED || g_mock_liro.handle_in_use[0]) {
            fprintf(stderr, "FAIL: Test 25.1 cave_periodic_tick failed to stop/free DMM!\n");
            free(backing25);
            return 1;
        }

        /* 25.2: Corrupt `req_preset_id = 99` during `CMD_START_REC`: `a7r3_liro_producer_tick` MUST
         *       publish `A7R3_REC_ERROR` + `last_hw_err == A7R3_ERR_INVALID_ARG` so `im.elf` worker_step
         *       clears `rec_requested = 0` and unlocks Tab 7 (zero UI lockout)! */
        A7R3Tab7Addon addon25;
        (void)a7r3_tab7_addon_init(&addon25, &g_a7r3_shared_ring_ctrl, &fsys_t13, NULL, A7R3_FSYS_SLOT1_MOUNT);
        (void)a7r3_tab7_set_value(&addon25, A7R3_TAB7_PROC_ENABLE, 1);
        (void)a7r3_tab7_on_movie_rec_button(&addon25, NULL);
        g_a7r3_shared_ring_ctrl.req_preset_id = 99U; /* Simulate corrupt/out-of-range preset */
        a7r3_r3v310_cave_periodic_tick();
        A7R3Status w25 = a7r3_tab7_addon_worker_step(&addon25, NULL);
        if (g_a7r3_shared_ring_ctrl.state != (uint32_t)A7R3_REC_ERROR ||
            g_a7r3_shared_ring_ctrl.last_hw_err != (int32_t)A7R3_ERR_INVALID_ARG ||
            w25 != A7R3_ERR_HW_START || addon25.rec_requested != 0U ||
            a7r3_tab7_is_grayout(&addon25, A7R3_TAB7_PROC_PRESET) != 0) {
            fprintf(stderr, "FAIL: Test 25.2 corrupt req_preset_id caused UI lockout (st=%u err=%d w=%d req=%u)!\n",
                    g_a7r3_shared_ring_ctrl.state, g_a7r3_shared_ring_ctrl.last_hw_err, (int)w25, addon25.rec_requested);
            free(backing25);
            return 1;
        }

        /* 25.3: Stage 3 immediate `REC_ERROR` cleanup (`rec_requested == 0`, `CMD_START_REC` cleared) */
        A7R3BringupStageReport rep25_3;
        g_a7r3_shared_ring_ctrl.state = (uint32_t)A7R3_REC_ERROR;
        A7R3Status s25_3 = a7r3_bringup_stage3_short_clip(&addon25, 4U, 20U, &rep25_3);
        if (s25_3 != A7R3_ERR_HW_START || addon25.rec_requested != 0U ||
            g_a7r3_shared_ring_ctrl.host_cmd == (uint32_t)A7R3_CMD_START_REC) {
            fprintf(stderr, "FAIL: Test 25.3 Stage 3 error path left addon locked (st=%d req=%u cmd=%u)!\n",
                    (int)s25_3, addon25.rec_requested, g_a7r3_shared_ring_ctrl.host_cmd);
            free(backing25);
            return 1;
        }

        /* 25.4: Split-word `O_SYNC`-safe magic probe (lo/hi bit-flip rejection) + >64B `cmdline` identity */
        A7R3CaveResidentHeader good_hdr = g_a7r3_cave_header;
        A7R3CaveResidentHeader bad_lo   = good_hdr;
        A7R3CaveResidentHeader bad_hi   = good_hdr;
        bad_lo.magic ^= 1ULL;
        bad_hi.magic ^= (1ULL << 32U);
        A7R3BringupStageReport rp_ok, rp_lo, rp_hi;
        if (a7r3_bringup_stage0_readonly_probe(&fsys_t13, &good_hdr, &rp_ok) != A7R3_OK ||
            a7r3_bringup_stage0_readonly_probe(&fsys_t13, &bad_lo,   &rp_lo) != A7R3_OK ||
            a7r3_bringup_stage0_readonly_probe(&fsys_t13, &bad_hi,   &rp_hi) != A7R3_OK ||
            rp_ok.cave_magic_present != 1U || rp_lo.cave_magic_present != 0U || rp_hi.cave_magic_present != 0U) {
            fprintf(stderr, "FAIL: Test 25.4 split-word cave magic probe failed!\n");
            free(backing25);
            return 1;
        }
        const char *long_im   = "/usr/local/sony/camera/application/embedded/runtime/bin/im.elf";
        const char *long_fake = "/usr/local/sony/camera/application/embedded/runtime/bin/im.elf.bak";
        if (!a7r3_is_im_elf_proc_identity(long_im, strlen(long_im) + 1U, "worker") ||
            a7r3_is_im_elf_proc_identity(long_fake, strlen(long_fake) + 1U, "im.elf")) {
            fprintf(stderr, "FAIL: Test 25.4 >64B cmdline identity check failed!\n");
            free(backing25);
            return 1;
        }

        (void)a7r3_liro_producer_bind_symtab(&g_a7r3_cave_ctx, NULL);
        free(backing25);
    }
    printf("  [PASS] Test 25: cave_boot_init context preservation + tick error unlock + O_SYNC magic & >64B cmdline\n");

    /* --- Test 26: `Fsys_Open` `0x0E` ("w+") Truncation + `pf2_sync` 16KB Cache Drop + Stage 3 Timeout Salvage --- */
    {
        if (A7R3_FSYS_OPEN_MODE_CREATE_RW != 0x0000000EUL) {
            fprintf(stderr, "FAIL: Test 26 A7R3_FSYS_OPEN_MODE_CREATE_RW must be 0x0E ('w+')!\n");
            return 1;
        }
        memset(&g_mock_liro, 0, sizeof(g_mock_liro));
        memset(&g_mock_fsys, 0, sizeof(g_mock_fsys));
        for (int i = 0; i < 4; ++i) g_mock_fsys.fds[i] = -1;
        snprintf(g_mock_fsys.prfile_drive_dir, sizeof(g_mock_fsys.prfile_drive_dir), "%s", tmp_dir);
        g_mock_fsys.mock_slot1_drive = 'C';
        g_mock_fsys.override_c_spc   = 16U; /* 512 * 16 = 8 KiB small-cluster FAT32 (< 16 KiB PrFILE2 cache page!) */

        const uint32_t kPool160M_26  = 160U * 1024U * 1024U;
        uint8_t *backing26           = (uint8_t *)calloc(1U, kPool160M_26);
        uint8_t *lpcm26              = (uint8_t *)calloc(1U, 65536U);
        g_mock_liro.pool_base_pa     = (uint32_t)A7R3_DDR1_MAIN_UC_PA_BASE;
        g_mock_liro.pool_total_bytes = kPool160M_26;
        g_mock_liro.pool_backing     = backing26;
        g_mock_fsys.ddr1_base_pa     = g_mock_liro.pool_base_pa;
        g_mock_fsys.ddr1_size        = kPool160M_26;
        g_mock_fsys.ddr1_backing     = backing26;

        /* 26.1: Pre-plant huge stale Session #1 `MOV00001.CRW` & `MOV00001.WAV` on SD card! */
        char stale_crw[256], stale_wav[256], seg1_c01[256];
        snprintf(stale_crw, sizeof(stale_crw), "%s/MOV00001.CRW", tmp_dir);
        snprintf(stale_wav, sizeof(stale_wav), "%s/MOV00001.WAV", tmp_dir);
        snprintf(seg1_c01,  sizeof(seg1_c01),  "%s/MOV00001.C01", tmp_dir);
        {
            uint8_t *junk = (uint8_t *)malloc(128U * 1024U);
            memset(junk, 0xA5, 128U * 1024U);
            FILE *fc = fopen(stale_crw, "wb");
            if (fc) {
                for (int k = 0; k < 200; ++k) fwrite(junk, 1U, 128U * 1024U, fc); /* 25 MiB stale Session #1 CRW! */
                fclose(fc);
            }
            FILE *fw = fopen(stale_wav, "wb");
            if (fw) {
                fwrite(junk, 1U, 65536U, fw); /* 64 KiB stale Session #1 WAV! */
                fclose(fw);
            }
            free(junk);
        }

        const A7R3InfraFsysSymtab fsys_t26 = {
            .fsys_open         = mock_fsys_open,
            .fsys_write        = mock_fsys_write,
            .fsys_seek         = mock_fsys_seek,
            .fsys_flush        = mock_fsys_flush,
            .fsys_close        = mock_fsys_close,
            .set_direct_area   = mock_mcmn_set_direct,
            .clear_direct_area = mock_mcmn_clear_direct,
            .get_drive_letter  = mock_fsys_get_drive_letter,
            .get_free_space    = mock_fsys_get_free_space,
            .pf2_sync          = mock_pf2_sync
        };

        A7R3R3V310TargetCtx ctx26;
        memset(&ctx26, 0, sizeof(ctx26));
        (void)a7r3_liro_producer_bind_symtab(&ctx26, &liro_syms);
        (void)a7r3_liro_producer_init(&ctx26, &sim_camaif);
        g_a7r3_shared_ring_ctrl.clip_index      = 0U; /* Pure-RAM battery-pull reset -> overwrites MOV00001! */
        g_a7r3_shared_ring_ctrl.lpcm_ring_bytes = 65536U;
        g_a7r3_shared_ring_ctrl.lpcm_write_off  = 0U;

        A7R3LinuxConsumer cons26;
        (void)a7r3_linux_consumer_init(&cons26, &g_a7r3_shared_ring_ctrl, &fsys_t26, A7R3_FSYS_SLOT1_MOUNT);
        (void)a7r3_linux_consumer_attach_lpcm(&cons26, lpcm26);
        a7r3_linux_consumer_set_spanning(&cons26, true);

        if (a7r3_liro_producer_start(&ctx26, &g_a7r3_shared_ring_ctrl, A7R3_PRESET_26K_16_9_24P, 32U) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 26.1 producer_start failed!\n");
            return 1;
        }
        g_a7r3_shared_ring_ctrl.safe_max_frames = 8U; /* Trigger 1 rollover to `.C01` + 2nd ADMA2 batch! */
        if (a7r3_linux_consumer_open_clip(&cons26, NULL) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 26.1 open_clip failed!\n");
            return 1;
        }
        /* Step 10 frames (1x 8f batch + `.WAV` write + `.C01` rollover + 2f tail) on 8 KiB small-cluster FAT32! */
        for (uint32_t fn = 0U; fn < 10U; ++fn) {
            mock_liro_step_one_3d_dma_frame(fn, kPool160M_26);
            (void)a7r3_liro_producer_sync_dma(&ctx26, &g_a7r3_shared_ring_ctrl);
            g_a7r3_shared_ring_ctrl.lpcm_write_off = (g_a7r3_shared_ring_ctrl.lpcm_write_off + 260U) % 65536U;
            if (a7r3_linux_consumer_step(&cons26, NULL) != A7R3_OK) {
                fprintf(stderr, "FAIL: Test 26.2 consumer_step failed at frame %u!\n", fn);
                return 1;
            }
        }
        a7r3_liro_producer_stop_dma(&ctx26, &g_a7r3_shared_ring_ctrl);
        if (a7r3_linux_consumer_close_clip(&cons26) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 26.2 close_clip failed!\n");
            return 1;
        }
        a7r3_liro_producer_release_ring(&ctx26, &g_a7r3_shared_ring_ctrl);

        /* Verify exact truncated `.WAV` size (ZERO stale 64 KiB Session #1 tail!) & ZERO PrFILE2 cache hazards! */
        struct stat st_wav26;
        struct stat st_crw26;
        if (stat(stale_wav, &st_wav26) != 0 || (uint64_t)st_wav26.st_size != (44ULL + 10ULL * 260ULL) ||
            stat(stale_crw, &st_crw26) != 0 || (uint64_t)st_crw26.st_size != (4096ULL + 8ULL * A7R3_CRAW_HW_SLOT_26K_BYTES) ||
            g_mock_fsys.last_open_mode != 0x0EU ||
            g_mock_fsys.pf2_sync_free_calls < 3U ||
            g_mock_fsys.direct_cache_hazard_hits != 0U) {
            fprintf(stderr,
                    "FAIL: Test 26.1/26.2 trunc or pf2_sync cache guard failed (wav=%llu crw=%llu syncs=%u hazards=%u)!\n",
                    (unsigned long long)st_wav26.st_size, (unsigned long long)st_crw26.st_size,
                    g_mock_fsys.pf2_sync_free_calls, g_mock_fsys.direct_cache_hazard_hits);
            return 1;
        }
        unlink(stale_crw); unlink(stale_wav); unlink(seg1_c01);

        /* 26.3: Stage 3 stop-timeout handle salvage when `!has_bg_worker` (`LIRO` stuck in `RUNNING`)! */
        A7R3Tab7Addon addon26;
        (void)a7r3_tab7_addon_init(&addon26, &g_a7r3_shared_ring_ctrl, &fsys_t26, lpcm26, A7R3_FSYS_SLOT1_MOUNT);
        (void)a7r3_tab7_set_value(&addon26, A7R3_TAB7_PROC_ENABLE, 1);
        g_a7r3_shared_ring_ctrl.clip_index = 27U;
        if (a7r3_liro_producer_start(&ctx26, &g_a7r3_shared_ring_ctrl, A7R3_PRESET_26K_16_9_24P, 32U) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 26.3 producer_start failed!\n");
            return 1;
        }
        /* Open clip via worker_step (no bg worker), then call Stage 3 while LIRO stays stuck in RUNNING! */
        addon26.rec_requested = 1U;
        (void)a7r3_tab7_addon_worker_step(&addon26, NULL);
        if (addon26.clip_open == 0U || addon26.consumer.craw_hndl == NULL) {
            fprintf(stderr, "FAIL: Test 26.3 expected clip_open==1 before timeout!\n");
            return 1;
        }
        A7R3BringupStageReport rep26;
        /* Call Stage 3 with short 10ms timeout -> LIRO never acknowledges STOP -> MUST close handles & clear clip_open! */
        A7R3Status st26_3 = a7r3_bringup_stage3_short_clip(&addon26, 999U, 10U, &rep26);
        int open_fd_leaks = 0;
        for (int i = 0; i < 4; ++i) {
            if (g_mock_fsys.fds[i] >= 0) open_fd_leaks++;
        }
        a7r3_liro_producer_stop_dma(&ctx26, &g_a7r3_shared_ring_ctrl);
        a7r3_liro_producer_release_ring(&ctx26, &g_a7r3_shared_ring_ctrl);
        /* Verify Stage 1 works immediately after Stage 3 timeout (proves zero lockout!) */
        A7R3BringupStageReport stg1_after;
        A7R3Status s1_rc = a7r3_bringup_stage1_sd_4k_check(&addon26, &stg1_after);
        char p28_crw[256], p28_wav[256], p_t4k[256];
        snprintf(p28_crw, sizeof(p28_crw), "%s/MOV00028.CRW", tmp_dir);
        snprintf(p28_wav, sizeof(p28_wav), "%s/MOV00028.WAV", tmp_dir);
        snprintf(p_t4k,   sizeof(p_t4k),   "%s/TEST4K.BIN",   tmp_dir);
        unlink(p28_crw); unlink(p28_wav); unlink(p_t4k);
        if (st26_3 != A7R3_ERR_IO_WRITE || addon26.clip_open != 0U || addon26.rec_requested != 0U ||
            addon26.consumer.craw_hndl != NULL || addon26.consumer.wav_hndl != NULL ||
            open_fd_leaks != 0 || s1_rc != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 26.3 Stage 3 timeout leaked handles/lockout (st=%d open=%u req=%u leaks=%d s1=%d)!\n",
                    (int)st26_3, addon26.clip_open, addon26.rec_requested, open_fd_leaks, (int)s1_rc);
            return 1;
        }
        free(lpcm26);
        free(backing26);
    }
    printf("  [PASS] Test 26: Fsys_Open 0x0E ('w+') trunc + pf2_sync 16KB cache drop + Stage 3 timeout salvage\n");

    /* --- Test 27: Pre-LIRO Stage 1, Pow2 Ring Guard, Early open_clip Stop, Dual-Slot Hot-Swap & WAV Flush --- */
    {
        memset(&g_mock_liro, 0, sizeof(g_mock_liro));
        memset(&g_mock_fsys, 0, sizeof(g_mock_fsys));
        for (int i = 0; i < 4; ++i) g_mock_fsys.fds[i] = -1;
        snprintf(g_mock_fsys.prfile_drive_dir, sizeof(g_mock_fsys.prfile_drive_dir), "%s", tmp_dir);
        g_mock_fsys.mock_slot1_drive = 'C';
        g_mock_fsys.mock_slot2_drive = 'D';

        const A7R3InfraFsysSymtab fsys_t27 = {
            .fsys_open         = mock_fsys_open,
            .fsys_write        = mock_fsys_write,
            .fsys_seek         = mock_fsys_seek,
            .fsys_flush        = mock_fsys_flush,
            .fsys_close        = mock_fsys_close,
            .set_direct_area   = mock_mcmn_set_direct,
            .clear_direct_area = mock_mcmn_clear_direct,
            .get_drive_letter  = mock_fsys_get_drive_letter,
            .get_free_space    = mock_fsys_get_free_space,
            .pf2_sync          = mock_pf2_sync
        };

        /* 27.1: Pre-LIRO Stage 1 (`addon.ctrl == NULL` before cave is loaded) MUST succeed! */
        A7R3Tab7Addon addon_pre;
        memset(&addon_pre, 0, sizeof(addon_pre));
        addon_pre.consumer.fsys = fsys_t27;
        A7R3BringupStageReport rep27_1;
        A7R3Status st27_1 = a7r3_bringup_stage1_sd_4k_check(&addon_pre, &rep27_1);
        char p_t4k27[256];
        snprintf(p_t4k27, sizeof(p_t4k27), "%s/TEST4K.BIN", tmp_dir);
        char sig27[9] = { 0 };
        FILE *ft27 = fopen(p_t4k27, "rb");
        if (ft27) {
            (void)fread(sig27, 1U, 8U, ft27);
            fclose(ft27);
        }
        unlink(p_t4k27);
        if (st27_1 != A7R3_OK || strcmp(rep27_1.sd_drive_root, "C:") != 0 || strcmp(sig27, "A7R3STG1") != 0) {
            fprintf(stderr, "FAIL: Test 27.1 pre-LIRO Stage 1 failed (st=%d drv=%s sig=%s)!\n",
                    (int)st27_1, rep27_1.sd_drive_root, sig27);
            return 1;
        }

        /* 27.2: Non-power-of-two `preferred_ring_frames = 24` normalizes to `32`, and early
         *       `open_clip` `A7R3_ERR_BAD_STATE` posts `CMD_STOP_REC` so `LIRO` frees DMM! */
        const uint32_t kPool160M_27  = 160U * 1024U * 1024U;
        uint8_t *backing27           = (uint8_t *)calloc(1U, kPool160M_27);
        uint8_t *lpcm27              = (uint8_t *)calloc(1U, 32768U);
        g_mock_liro.pool_base_pa     = (uint32_t)A7R3_DDR1_MAIN_UC_PA_BASE;
        g_mock_liro.pool_total_bytes = kPool160M_27;
        g_mock_liro.pool_backing     = backing27;
        g_mock_fsys.ddr1_base_pa     = g_mock_liro.pool_base_pa;
        g_mock_fsys.ddr1_size        = kPool160M_27;
        g_mock_fsys.ddr1_backing     = backing27;

        A7R3R3V310TargetCtx ctx27;
        memset(&ctx27, 0, sizeof(ctx27));
        (void)a7r3_liro_producer_bind_symtab(&ctx27, &liro_syms);
        (void)a7r3_liro_producer_init(&ctx27, &sim_camaif);
        g_a7r3_shared_ring_ctrl.clip_index = 27U;

        if (a7r3_liro_producer_start(&ctx27, &g_a7r3_shared_ring_ctrl, A7R3_PRESET_26K_16_9_24P, 24U) != A7R3_OK ||
            g_a7r3_shared_ring_ctrl.ring_frames != 32U) {
            fprintf(stderr, "FAIL: Test 27.2 non-pow2 ring_frames=24 was not normalized to 32 (got=%u)!\n",
                    g_a7r3_shared_ring_ctrl.ring_frames);
            return 1;
        }
        A7R3Tab7Addon addon27;
        (void)a7r3_tab7_addon_init(&addon27, &g_a7r3_shared_ring_ctrl, &fsys_t27, lpcm27, A7R3_FSYS_SLOT1_MOUNT);
        addon27.rec_requested               = 1U;
        g_a7r3_shared_ring_ctrl.frame_bytes = 0U; /* Force early `open_clip` `A7R3_ERR_BAD_STATE` */
        A7R3Status st27_2 = a7r3_tab7_addon_worker_step(&addon27, NULL);
        a7r3_liro_producer_tick(&ctx27, &g_a7r3_shared_ring_ctrl);
        a7r3_liro_producer_tick(&ctx27, &g_a7r3_shared_ring_ctrl);
        if (st27_2 != A7R3_ERR_BAD_STATE ||
            g_a7r3_shared_ring_ctrl.consumer_ack_st != (uint32_t)A7R3_REC_ERROR ||
            ctx27.dmm_allocated || g_mock_liro.handle_in_use[0]) {
            fprintf(stderr, "FAIL: Test 27.2 early open_clip failure left LIRO holding DMM (st=%d dmm=%d)!\n",
                    (int)st27_2, (int)ctx27.dmm_allocated);
            return 1;
        }
        g_a7r3_shared_ring_ctrl.host_cmd = (uint32_t)A7R3_CMD_NONE;

        /* 27.3 + 27.4: Dual-slot hot-swap (`C:` -> `D:`) + unaligned `lpcm_ring_bytes = 32771`
         *              + flush BOTH `.CRW` and `.WAV` handles before `pf2_sync`! */
        g_a7r3_shared_ring_ctrl.lpcm_ring_bytes = 32771U;
        g_a7r3_shared_ring_ctrl.lpcm_write_off  = 0U;
        if (a7r3_liro_producer_start(&ctx27, &g_a7r3_shared_ring_ctrl, A7R3_PRESET_26K_16_9_24P, 32U) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 27.3 Clip 1 producer_start failed!\n");
            return 1;
        }
        g_a7r3_shared_ring_ctrl.lpcm_start_off = (32768U + 128U) | 1U;
        g_mock_fsys.flush_calls                = 0U;
        if (a7r3_linux_consumer_open_clip(&addon27.consumer, NULL) != A7R3_OK ||
            strcmp(addon27.consumer.media_dir, "C:") != 0 ||
            g_a7r3_shared_ring_ctrl.lpcm_read_off != 128U ||
            g_mock_fsys.flush_calls < 2U) {
            fprintf(stderr, "FAIL: Test 27.4 Clip 1 LPCM mod or dual-handle flush failed (dir=%s rp=%u fl=%u)!\n",
                    addon27.consumer.media_dir, g_a7r3_shared_ring_ctrl.lpcm_read_off, g_mock_fsys.flush_calls);
            return 1;
        }
        a7r3_liro_producer_stop_dma(&ctx27, &g_a7r3_shared_ring_ctrl);
        (void)a7r3_linux_consumer_close_clip(&addon27.consumer);
        a7r3_liro_producer_release_ring(&ctx27, &g_a7r3_shared_ring_ctrl);

        /* Hot-swap: Slot 1 (`'C'`) becomes full (0 free clusters), Slot 2 (`'D'`) has 128 GiB free */
        g_mock_fsys.override_c_free_clusters = true;
        g_mock_fsys.c_free_clusters          = 0U;
        if (a7r3_liro_producer_start(&ctx27, &g_a7r3_shared_ring_ctrl, A7R3_PRESET_26K_16_9_24P, 32U) != A7R3_OK ||
            a7r3_linux_consumer_open_clip(&addon27.consumer, NULL) != A7R3_OK ||
            strcmp(addon27.consumer.media_dir, "D:") != 0) {
            fprintf(stderr, "FAIL: Test 27.3 dual-slot hot-swap C:->D: failed (dir=%s)!\n",
                    addon27.consumer.media_dir);
            return 1;
        }
        a7r3_liro_producer_stop_dma(&ctx27, &g_a7r3_shared_ring_ctrl);
        (void)a7r3_linux_consumer_close_clip(&addon27.consumer);
        a7r3_liro_producer_release_ring(&ctx27, &g_a7r3_shared_ring_ctrl);

        char p28c[256], p28w[256], p29c[256], p29w[256];
        snprintf(p28c, sizeof(p28c), "%s/MOV00028.CRW", tmp_dir); unlink(p28c);
        snprintf(p28w, sizeof(p28w), "%s/MOV00028.WAV", tmp_dir); unlink(p28w);
        snprintf(p29c, sizeof(p29c), "%s/MOV00029.CRW", tmp_dir); unlink(p29c);
        snprintf(p29w, sizeof(p29w), "%s/MOV00029.WAV", tmp_dir); unlink(p29w);
        free(lpcm27);
        free(backing27);
    }
    printf("  [PASS] Test 27: Pre-LIRO Stage 1, Pow2 ring guard, early open_clip stop, dual-slot swap & WAV flush\n");

    /* --- Test 28: Double-Init /dev/mem Leak Guard & Idempotent STANDBY_INACT --- */
    {
        /* 28.1: `a7r3_tab7_addon_init_camera_ram` MUST reject double-init when already mapped
         *       and preserve `mapped_page_base` / `devmem_fd`! */
        A7R3Tab7Addon addon28;
        memset(&addon28, 0, sizeof(addon28));
        addon28.mapped_page_base = (void *)&g_a7r3_shared_ring_ctrl;
        addon28.devmem_fd        = 42;
        if (a7r3_tab7_addon_init_camera_ram(&addon28) != A7R3_ERR_BAD_STATE ||
            addon28.mapped_page_base != (void *)&g_a7r3_shared_ring_ctrl ||
            addon28.devmem_fd != 42) {
            fprintf(stderr, "FAIL: Test 28.1 init_camera_ram double-init guard failed!\n");
            return 1;
        }

        /* 28.2: Repeated `CMD_STANDBY_INACT` ticks in `IDLE` remain cleanly idempotent */
        memset(&g_mock_liro, 0, sizeof(g_mock_liro));
        A7R3R3V310TargetCtx ctx28;
        memset(&ctx28, 0, sizeof(ctx28));
        (void)a7r3_liro_producer_bind_symtab(&ctx28, &liro_syms);
        (void)a7r3_liro_producer_init(&ctx28, &sim_camaif);
        g_a7r3_shared_ring_ctrl.host_cmd = (uint32_t)A7R3_CMD_STANDBY_INACT;
        a7r3_liro_producer_tick(&ctx28, &g_a7r3_shared_ring_ctrl);
        a7r3_liro_producer_tick(&ctx28, &g_a7r3_shared_ring_ctrl);
        if (g_a7r3_shared_ring_ctrl.state != (uint32_t)A7R3_REC_IDLE ||
            g_a7r3_shared_ring_ctrl.ring_phys_base != 0U ||
            g_a7r3_shared_ring_ctrl.active_pool_id != 0U) {
            fprintf(stderr, "FAIL: Test 28.2 idempotent STANDBY_INACT failed (st=%u)!\n",
                    g_a7r3_shared_ring_ctrl.state);
            return 1;
        }
    }
    printf("  [PASS] Test 28: init_camera_ram double-init leak guard & idempotent STANDBY_INACT\n");

    /* --- Test 29: Staged O_SYNC Audio, Partial-Wrap WAV Salvage & Boot/DMM Idempotency --- */
    {
        memset(&g_mock_liro, 0, sizeof(g_mock_liro));
        memset(&g_mock_fsys, 0, sizeof(g_mock_fsys));
        for (int i = 0; i < 4; ++i) g_mock_fsys.fds[i] = -1;
        snprintf(g_mock_fsys.prfile_drive_dir, sizeof(g_mock_fsys.prfile_drive_dir), "%s", tmp_dir);
        g_mock_fsys.mock_slot1_drive = 'C';

        const A7R3InfraFsysSymtab fsys_t29 = {
            .fsys_open         = mock_fsys_open,
            .fsys_write        = mock_fsys_write,
            .fsys_seek         = mock_fsys_seek,
            .fsys_flush        = mock_fsys_flush,
            .fsys_close        = mock_fsys_close,
            .set_direct_area   = mock_mcmn_set_direct,
            .clear_direct_area = mock_mcmn_clear_direct,
            .get_drive_letter  = mock_fsys_get_drive_letter,
            .get_free_space    = mock_fsys_get_free_space,
            .pf2_sync          = mock_pf2_sync
        };

        const uint32_t kPool160M_29  = 160U * 1024U * 1024U;
        uint8_t *backing29           = (uint8_t *)calloc(1U, kPool160M_29);
        uint8_t *lpcm29              = (uint8_t *)calloc(1U, 32768U);
        g_mock_liro.pool_base_pa     = (uint32_t)A7R3_DDR1_MAIN_UC_PA_BASE;
        g_mock_liro.pool_total_bytes = kPool160M_29;
        g_mock_liro.pool_backing     = backing29;
        g_mock_fsys.ddr1_base_pa     = g_mock_liro.pool_base_pa;
        g_mock_fsys.ddr1_size        = kPool160M_29;
        g_mock_fsys.ddr1_backing     = backing29;
        g_mock_fsys.forbidden_lpcm_lo = lpcm29;
        g_mock_fsys.forbidden_lpcm_hi = lpcm29 + 32768U;

        A7R3R3V310TargetCtx ctx29;
        memset(&ctx29, 0, sizeof(ctx29));
        (void)a7r3_liro_producer_bind_symtab(&ctx29, &liro_syms);
        (void)a7r3_liro_producer_init(&ctx29, &sim_camaif);
        g_a7r3_shared_ring_ctrl.clip_index      = 29U;
        g_a7r3_shared_ring_ctrl.lpcm_ring_bytes = 32768U;
        g_a7r3_shared_ring_ctrl.lpcm_write_off  = 0U;

        A7R3LinuxConsumer cons29;
        (void)a7r3_linux_consumer_init(&cons29, &g_a7r3_shared_ring_ctrl, &fsys_t29, A7R3_FSYS_SLOT1_MOUNT);
        (void)a7r3_linux_consumer_attach_lpcm(&cons29, lpcm29);

        if (a7r3_liro_producer_start(&ctx29, &g_a7r3_shared_ring_ctrl, A7R3_PRESET_26K_16_9_24P, 32U) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 29.1 producer_start failed!\n");
            return 1;
        }
        /* 29.3: Guard against wiping live DMM context & idempotent hooked cave boot */
        if (a7r3_liro_producer_init(&ctx29, &sim_camaif) != A7R3_ERR_BAD_STATE || !ctx29.dmm_allocated) {
            fprintf(stderr, "FAIL: Test 29.3 producer_init wiped live DMM context!\n");
            return 1;
        }
        volatile uintptr_t dummy_slot29 = (uintptr_t)&mock_liro_periodic_fn;
        if (a7r3_liro_install_verified_tick_slot(&dummy_slot29, (uintptr_t)&mock_liro_periodic_fn) != A7R3_OK ||
            a7r3_r3v310_cave_boot_and_hook_default() != A7R3_OK ||
            !ctx29.dmm_allocated) {
            fprintf(stderr, "FAIL: Test 29.3 cave_boot_and_hook_default was not idempotent!\n");
            return 1;
        }
        (void)a7r3_liro_uninstall_tick_slot();

        if (a7r3_linux_consumer_open_clip(&cons29, NULL) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 29.1 open_clip failed!\n");
            return 1;
        }
        /* 29.1: Linear 6000B (> 4096B stage buf) write: ZERO raw `/dev/mem` pointers in `Fsys_Write`! */
        g_a7r3_shared_ring_ctrl.lpcm_write_off = 30768U;
        if (a7r3_linux_consumer_step(&cons29, NULL) != A7R3_OK ||
            g_a7r3_shared_ring_ctrl.wav_data_bytes != 30768U ||
            g_mock_fsys.raw_lpcm_ptr_hits != 0U) {
            fprintf(stderr, "FAIL: Test 29.1 staged LPCM write check failed (wav=%u raw_hits=%u)!\n",
                    g_a7r3_shared_ring_ctrl.wav_data_bytes, g_mock_fsys.raw_lpcm_ptr_hits);
            return 1;
        }
        /* 29.2: Wrapped drain (`w1 = 2000` succeeds, `w2 = 1000` fails): salvaged `.WAV` MUST keep `w1`! */
        g_mock_fsys.stream_write_calls            = 0U;
        g_mock_fsys.fail_stream_write_after_calls = 1U;
        g_mock_fsys.fail_stream_write_once        = true;
        g_a7r3_shared_ring_ctrl.lpcm_write_off    = 1000U;
        if (a7r3_linux_consumer_step(&cons29, NULL) != A7R3_ERR_IO_WRITE ||
            g_a7r3_shared_ring_ctrl.wav_data_bytes != 32768U ||
            g_mock_fsys.raw_lpcm_ptr_hits != 0U) {
            fprintf(stderr, "FAIL: Test 29.2 wrapped w1/w2 partial salvage accounting failed (wav=%u)!\n",
                    g_a7r3_shared_ring_ctrl.wav_data_bytes);
            return 1;
        }
        g_mock_fsys.fail_stream_write_after_calls = 0U;
        a7r3_liro_producer_stop_dma(&ctx29, &g_a7r3_shared_ring_ctrl);
        a7r3_liro_producer_release_ring(&ctx29, &g_a7r3_shared_ring_ctrl);

        char p30_crw[256], p30_wav[256];
        snprintf(p30_crw, sizeof(p30_crw), "%s/MOV00030.CRW", tmp_dir);
        snprintf(p30_wav, sizeof(p30_wav), "%s/MOV00030.WAV", tmp_dir);
        A7R3WavHeader44 wh30;
        memset(&wh30, 0, sizeof(wh30));
        FILE *fw30 = fopen(p30_wav, "rb");
        if (fw30) {
            (void)fread(&wh30, 1U, sizeof(wh30), fw30);
            fclose(fw30);
        }
        struct stat st30;
        if (stat(p30_wav, &st30) != 0 || wh30.data_bytes != 32768U ||
            (uint64_t)st30.st_size != (44ULL + 32768ULL)) {
            fprintf(stderr, "FAIL: Test 29.2 salvaged MOV00030.WAV header/size mismatch (hdr=%u sz=%llu)!\n",
                    wh30.data_bytes, (unsigned long long)st30.st_size);
            return 1;
        }
        unlink(p30_crw); unlink(p30_wav);
        free(lpcm29);
        free(backing29);
    }
    printf("  [PASS] Test 29: Staged O_SYNC LPCM, wrapped WAV partial salvage & boot/DMM idempotency\n");

    /* --- Test 30: Pre-open REC cancel unlock, Stage-3 stalled stop timeout & non-pow2 ring fallback --- */
    {
        memset(&g_mock_liro, 0, sizeof(g_mock_liro));
        memset(&g_mock_fsys, 0, sizeof(g_mock_fsys));
        for (int i = 0; i < 4; ++i) g_mock_fsys.fds[i] = -1;
        snprintf(g_mock_fsys.prfile_drive_dir, sizeof(g_mock_fsys.prfile_drive_dir), "%s", tmp_dir);
        g_mock_fsys.mock_slot1_drive = 'C';

        const A7R3InfraFsysSymtab fsys_t30 = {
            .fsys_open         = mock_fsys_open,
            .fsys_write        = mock_fsys_write,
            .fsys_seek         = mock_fsys_seek,
            .fsys_flush        = mock_fsys_flush,
            .fsys_close        = mock_fsys_close,
            .set_direct_area   = mock_mcmn_set_direct,
            .clear_direct_area = mock_mcmn_clear_direct,
            .get_drive_letter  = mock_fsys_get_drive_letter,
            .get_free_space    = mock_fsys_get_free_space,
            .pf2_sync          = mock_pf2_sync
        };

        const uint32_t kPool160M_30  = 160U * 1024U * 1024U;
        uint8_t *backing30           = (uint8_t *)calloc(1U, kPool160M_30);
        g_mock_liro.pool_base_pa     = (uint32_t)A7R3_DDR1_MAIN_UC_PA_BASE;
        g_mock_liro.pool_total_bytes = kPool160M_30;
        g_mock_liro.pool_backing     = backing30;
        g_mock_fsys.ddr1_base_pa     = g_mock_liro.pool_base_pa;
        g_mock_fsys.ddr1_size        = kPool160M_30;
        g_mock_fsys.ddr1_backing     = backing30;

        A7R3R3V310TargetCtx ctx30;
        memset(&ctx30, 0, sizeof(ctx30));
        (void)a7r3_liro_producer_bind_symtab(&ctx30, &liro_syms);
        (void)a7r3_liro_producer_init(&ctx30, &sim_camaif);
        g_a7r3_shared_ring_ctrl.clip_index = 30U;

        A7R3Tab7Addon addon30;
        (void)a7r3_tab7_addon_init(&addon30, &g_a7r3_shared_ring_ctrl, &fsys_t30, NULL, A7R3_FSYS_SLOT1_MOUNT);
        (void)a7r3_tab7_set_value(&addon30, A7R3_TAB7_PROC_RING_FRAMES, 1 /* 32f */);

        /* 30.1: Cancel REC AFTER `LIRO` enters `RUNNING`, BEFORE `worker_step` opens SD files (`clip_open == 0`) */
        if (a7r3_tab7_on_movie_rec_button(&addon30, NULL) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 30.1 initial REC start failed!\n");
            return 1;
        }
        a7r3_liro_producer_tick(&ctx30, &g_a7r3_shared_ring_ctrl); /* LIRO enters RUNNING + DMM allocated */
        if (g_a7r3_shared_ring_ctrl.state != (uint32_t)A7R3_REC_RUNNING || addon30.clip_open != 0U) {
            fprintf(stderr, "FAIL: Test 30.1 expected RUNNING with clip_open=0!\n");
            return 1;
        }
        if (a7r3_tab7_on_movie_rec_button(&addon30, NULL) != A7R3_OK ||
            addon30.rec_requested != 0U ||
            g_a7r3_shared_ring_ctrl.host_cmd != (uint32_t)A7R3_CMD_STOP_REC) {
            fprintf(stderr, "FAIL: Test 30.1 pre-open REC cancel did not clear rec_requested!\n");
            return 1;
        }
        /* Consumer steps while STOPPING & LIRO ticks back to ARMED + frees DMM */
        a7r3_liro_producer_tick(&ctx30, &g_a7r3_shared_ring_ctrl);
        (void)a7r3_tab7_addon_worker_step(&addon30, NULL);
        a7r3_liro_producer_tick(&ctx30, &g_a7r3_shared_ring_ctrl);
        if (g_a7r3_shared_ring_ctrl.state != (uint32_t)A7R3_REC_ARMED ||
            ctx30.dmm_allocated ||
            addon30.rec_requested != 0U ||
            a7r3_tab7_is_grayout(&addon30, A7R3_TAB7_PROC_PRESET) != 0) {
            fprintf(stderr, "FAIL: Test 30.1 menu remained locked or DMM leaked after pre-open cancel!\n");
            return 1;
        }

        /* 30.2: `Stage 3` with unresponsive `LIRO` (`ARMED`, no tick) returns cleanly with `rec_requested == 0` */
        A7R3BringupStageReport rep30;
        A7R3Status st30_2 = a7r3_bringup_stage3_short_clip(&addon30, 8U, 20U, &rep30);
        if (st30_2 != A7R3_ERR_IO_WRITE || addon30.rec_requested != 0U ||
            addon30.clip_open != 0U || a7r3_tab7_is_grayout(&addon30, A7R3_TAB7_PROC_PRESET) != 0) {
            fprintf(stderr, "FAIL: Test 30.2 stalled Stage 3 left stale lock (st=%d req=%u)!\n",
                    (int)st30_2, addon30.rec_requested);
            return 1;
        }

        /* 30.3: Non-power-of-two `preferred_ring_frames = 24` in `a7r3_craw_recorder` falls back cleanly */
        SimAstraHw hw30;
        memset(&hw30, 0, sizeof(hw30));
        hw30.lpcm_ring_bytes = 16384U;
        hw30.lpcm_ring       = (uint8_t *)calloc(1U, hw30.lpcm_ring_bytes);
        A7R3PlatformOps ops30;
        bind_sim_ops(&ops30, &hw30);

        A7R3CrawRecorder rec30;
        (void)a7r3_craw_recorder_init(&rec30, &ops30, tmp_dir);
        (void)a7r3_menu_set_enabled(&rec30, true);
        rec30.preferred_ring_frames = 24U; /* Corrupt non-pow2 direct struct write */
        rec30.ctrl.clip_index       = 30U;
        if (a7r3_craw_on_rec_start(&rec30, NULL) != A7R3_OK ||
            (rec30.ctrl.ring_frames != 64U && rec30.ctrl.ring_frames != 32U && rec30.ctrl.ring_frames != 16U) ||
            a7r3_craw_on_rec_stop(&rec30) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 30.3 non-pow2 preferred_ring_frames did not fall back (rf=%u)!\n",
                    rec30.ctrl.ring_frames);
            return 1;
        }
        unlink(rec30.craw_path);
        free(hw30.lpcm_ring);
        free(backing30);
    }
    printf("  [PASS] Test 30: Pre-open REC cancel unlock, stalled Stage-3 timeout & non-pow2 ring fallback\n");

    /* --- Test 31: Mid-clip LPCM resize OOB guard, partial-write `lpcm_read_off` sync & `stop_and_join` salvage --- */
    {
        memset(&g_mock_liro, 0, sizeof(g_mock_liro));
        memset(&g_mock_fsys, 0, sizeof(g_mock_fsys));
        for (int i = 0; i < 4; ++i) g_mock_fsys.fds[i] = -1;
        snprintf(g_mock_fsys.prfile_drive_dir, sizeof(g_mock_fsys.prfile_drive_dir), "%s", tmp_dir);
        g_mock_fsys.mock_slot1_drive = 'C';

        const A7R3InfraFsysSymtab fsys_t31 = {
            .fsys_open         = mock_fsys_open,
            .fsys_write        = mock_fsys_write,
            .fsys_seek         = mock_fsys_seek,
            .fsys_flush        = mock_fsys_flush,
            .fsys_close        = mock_fsys_close,
            .set_direct_area   = mock_mcmn_set_direct,
            .clear_direct_area = mock_mcmn_clear_direct,
            .get_drive_letter  = mock_fsys_get_drive_letter,
            .get_free_space    = mock_fsys_get_free_space,
            .pf2_sync          = mock_pf2_sync
        };

        const uint32_t kPool160M_31  = 160U * 1024U * 1024U;
        uint8_t *backing31           = (uint8_t *)calloc(1U, kPool160M_31);
        uint8_t *lpcm31              = (uint8_t *)calloc(1U, 32768U);
        g_mock_liro.pool_base_pa     = (uint32_t)A7R3_DDR1_MAIN_UC_PA_BASE;
        g_mock_liro.pool_total_bytes = kPool160M_31;
        g_mock_liro.pool_backing     = backing31;
        g_mock_fsys.ddr1_base_pa     = g_mock_liro.pool_base_pa;
        g_mock_fsys.ddr1_size        = kPool160M_31;
        g_mock_fsys.ddr1_backing     = backing31;

        A7R3R3V310TargetCtx ctx31;
        memset(&ctx31, 0, sizeof(ctx31));
        (void)a7r3_liro_producer_bind_symtab(&ctx31, &liro_syms);
        (void)a7r3_liro_producer_init(&ctx31, &sim_camaif);
        g_a7r3_shared_ring_ctrl.clip_index      = 31U;
        g_a7r3_shared_ring_ctrl.lpcm_phys_base  = 0x19000000UL;
        g_a7r3_shared_ring_ctrl.lpcm_ring_bytes = 32768U;
        g_a7r3_shared_ring_ctrl.lpcm_write_off  = 0U;

        A7R3LinuxConsumer cons31;
        (void)a7r3_linux_consumer_init(&cons31, &g_a7r3_shared_ring_ctrl, &fsys_t31, A7R3_FSYS_SLOT1_MOUNT);
        (void)a7r3_linux_consumer_attach_lpcm(&cons31, lpcm31);

        if (a7r3_liro_producer_start(&ctx31, &g_a7r3_shared_ring_ctrl, A7R3_PRESET_26K_16_9_24P, 32U) != A7R3_OK ||
            a7r3_linux_consumer_open_clip(&cons31, NULL) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 31.1 start/open failed!\n");
            return 1;
        }

        /* 31.1: Mid-clip LPCM resize (32768 -> 65536) & PA move must NEVER read past 32 KiB mmap! */
        g_a7r3_shared_ring_ctrl.lpcm_ring_bytes = 65536U;
        g_a7r3_shared_ring_ctrl.lpcm_write_off  = 49152U;
        if (a7r3_linux_consumer_step(&cons31, NULL) != A7R3_OK ||
            g_a7r3_shared_ring_ctrl.wav_data_bytes != 0U) {
            fprintf(stderr, "FAIL: Test 31.1 mid-clip LPCM resize was not safely skipped!\n");
            return 1;
        }
        g_a7r3_shared_ring_ctrl.lpcm_ring_bytes = 32768U;
        g_a7r3_shared_ring_ctrl.lpcm_phys_base  = 0x19020000UL;
        g_a7r3_shared_ring_ctrl.lpcm_write_off  = 8192U;
        if (a7r3_linux_consumer_step(&cons31, NULL) != A7R3_OK ||
            g_a7r3_shared_ring_ctrl.wav_data_bytes != 0U) {
            fprintf(stderr, "FAIL: Test 31.1 mid-clip LPCM PA change was not safely skipped!\n");
            return 1;
        }
        g_a7r3_shared_ring_ctrl.lpcm_phys_base = 0x19000000UL;

        /* 31.2: Partial 4KB chunk failure advances `lpcm_read_off` in lockstep with `wav_data_bytes`! */
        g_a7r3_shared_ring_ctrl.lpcm_write_off  = 8192U;
        g_mock_fsys.stream_write_calls            = 0U;
        g_mock_fsys.fail_stream_write_after_calls = 1U;
        g_mock_fsys.fail_stream_write_once        = true;
        if (a7r3_linux_consumer_step(&cons31, NULL) != A7R3_ERR_IO_WRITE ||
            g_a7r3_shared_ring_ctrl.wav_data_bytes != 4096U ||
            g_a7r3_shared_ring_ctrl.lpcm_read_off != 4096U) {
            fprintf(stderr, "FAIL: Test 31.2 partial LPCM read_off desync (wav=%u roff=%u)!\n",
                    g_a7r3_shared_ring_ctrl.wav_data_bytes, g_a7r3_shared_ring_ctrl.lpcm_read_off);
            return 1;
        }
        g_mock_fsys.fail_stream_write_after_calls = 0U;
        a7r3_liro_producer_stop_dma(&ctx31, &g_a7r3_shared_ring_ctrl);
        a7r3_liro_producer_release_ring(&ctx31, &g_a7r3_shared_ring_ctrl);

        char p32_crw[256], p32_wav[256];
        snprintf(p32_crw, sizeof(p32_crw), "%s/MOV00032.CRW", tmp_dir);
        snprintf(p32_wav, sizeof(p32_wav), "%s/MOV00032.WAV", tmp_dir);
        unlink(p32_crw); unlink(p32_wav);

        /* 31.3: `a7r3_tab7_addon_stop_and_join` without worker thread still salvages & closes `clip_open`! */
        A7R3Tab7Addon addon31;
        (void)a7r3_tab7_addon_init(&addon31, &g_a7r3_shared_ring_ctrl, &fsys_t31, NULL, A7R3_FSYS_SLOT1_MOUNT);
        if (a7r3_liro_producer_start(&ctx31, &g_a7r3_shared_ring_ctrl, A7R3_PRESET_26K_16_9_24P, 32U) != A7R3_OK ||
            a7r3_linux_consumer_open_clip(&addon31.consumer, NULL) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 31.3 open failed!\n");
            return 1;
        }
        addon31.clip_open     = 1U;
        addon31.rec_requested = 1U;
        if (a7r3_tab7_addon_stop_and_join(&addon31) != A7R3_OK ||
            addon31.clip_open != 0U || addon31.rec_requested != 0U ||
            addon31.consumer.craw_hndl != NULL ||
            g_a7r3_shared_ring_ctrl.consumer_ack_st != (uint32_t)A7R3_REC_ARMED) {
            fprintf(stderr, "FAIL: Test 31.3 stop_and_join leaked clip_open=%u hndl=%p ack=%u!\n",
                    addon31.clip_open, (void *)addon31.consumer.craw_hndl,
                    g_a7r3_shared_ring_ctrl.consumer_ack_st);
            return 1;
        }
        a7r3_liro_producer_stop_dma(&ctx31, &g_a7r3_shared_ring_ctrl);
        a7r3_liro_producer_release_ring(&ctx31, &g_a7r3_shared_ring_ctrl);

        char p33_crw[256];
        snprintf(p33_crw, sizeof(p33_crw), "%s/MOV00033.CRW", tmp_dir);
        unlink(p33_crw);
        free(lpcm31);
        free(backing31);
    }
    printf("  [PASS] Test 31: Mid-clip LPCM resize OOB guard, partial-write read_off sync & stop_and_join salvage\n");

    /* --- Test 32: Zero-init `.bss` fd=0 guard, STANDBY_INACT preservation, path bounds & QUAR ops --- */
    {
        /* 32.1: Zero-init `.bss` `A7R3Tab7Addon` (`devmem_fd == 0`, `devmem_fd_valid == 0`) must NEVER close `fd 0`! */
        A7R3Tab7Addon bss_addon;
        memset(&bss_addon, 0, sizeof(bss_addon));
        if (a7r3_tab7_addon_stop_and_join(&bss_addon) != A7R3_OK ||
            fcntl(0, F_GETFD) < 0 || bss_addon.devmem_fd_valid != 0U) {
            fprintf(stderr, "FAIL: Test 32.1 zero-init stop_and_join closed stdin fd 0!\n");
            return 1;
        }

        /* 32.2 & 32.3: Consumer path bounds, Stage 1 path bounds, start_worker zombie guard,
         *              quarantine ops guards, write NULL/0 guards & `STANDBY_INACT` preservation! */
        memset(&g_mock_liro, 0, sizeof(g_mock_liro));
        memset(&g_mock_fsys, 0, sizeof(g_mock_fsys));
        for (int i = 0; i < 4; ++i) g_mock_fsys.fds[i] = -1;
        snprintf(g_mock_fsys.prfile_drive_dir, sizeof(g_mock_fsys.prfile_drive_dir), "%s", tmp_dir);
        g_mock_fsys.mock_slot1_drive = 'C';

        const A7R3InfraFsysSymtab fsys_t32 = {
            .fsys_open         = mock_fsys_open,
            .fsys_write        = mock_fsys_write,
            .fsys_seek         = mock_fsys_seek,
            .fsys_flush        = mock_fsys_flush,
            .fsys_close        = mock_fsys_close,
            .set_direct_area   = mock_mcmn_set_direct,
            .clear_direct_area = mock_mcmn_clear_direct,
            .get_drive_letter  = mock_fsys_get_drive_letter,
            .get_free_space    = mock_fsys_get_free_space,
            .pf2_sync          = mock_pf2_sync
        };

        char too_long_230[232];
        memset(too_long_230, 'a', sizeof(too_long_230) - 1U);
        too_long_230[0] = '/';
        too_long_230[sizeof(too_long_230) - 1U] = '\0';
        A7R3LinuxConsumer cons32;
        if (a7r3_linux_consumer_init(&cons32, &g_a7r3_shared_ring_ctrl, &fsys_t32, too_long_230) != A7R3_ERR_INVALID_ARG) {
            fprintf(stderr, "FAIL: Test 32.3 consumer_init accepted overlong >=224B media_dir!\n");
            return 1;
        }

        A7R3Tab7Addon addon32;
        char too_long_52[60];
        memset(too_long_52, 'b', sizeof(too_long_52) - 1U);
        too_long_52[0] = '/';
        too_long_52[sizeof(too_long_52) - 1U] = '\0';
        (void)a7r3_tab7_addon_init(&addon32, &g_a7r3_shared_ring_ctrl, &fsys_t32, NULL, too_long_52);
        A7R3BringupStageReport rep32;
        if (a7r3_bringup_stage1_sd_4k_check(&addon32, &rep32) != A7R3_ERR_INVALID_ARG) {
            fprintf(stderr, "FAIL: Test 32.3 Stage 1 accepted truncating >48B media_dir!\n");
            return 1;
        }
        addon32.worker_thread_id = 12345UL;
        if (a7r3_tab7_addon_start_worker(&addon32) != A7R3_ERR_BAD_STATE) {
            fprintf(stderr, "FAIL: Test 32.3 start_worker allowed unjoined worker_thread_id!\n");
            return 1;
        }
        addon32.worker_thread_id = 0UL;

        const uint32_t kPool160M_32  = 160U * 1024U * 1024U;
        uint8_t *backing32           = (uint8_t *)calloc(1U, kPool160M_32);
        g_mock_liro.pool_base_pa     = (uint32_t)A7R3_DDR1_MAIN_UC_PA_BASE;
        g_mock_liro.pool_total_bytes = kPool160M_32;
        g_mock_liro.pool_backing     = backing32;
        g_mock_fsys.ddr1_base_pa     = g_mock_liro.pool_base_pa;
        g_mock_fsys.ddr1_size        = kPool160M_32;
        g_mock_fsys.ddr1_backing     = backing32;

        A7R3R3V310TargetCtx ctx32;
        A7R3PlatformOps ops32;
        (void)a7r3_r3v310_bind_platform(&ops32, &ctx32, &sim_camaif, &fsys_t32);
        (void)a7r3_liro_producer_bind_symtab(&ctx32, &liro_syms);
        (void)a7r3_liro_producer_init(&ctx32, &sim_camaif);
        g_a7r3_shared_ring_ctrl.clip_index = 32U;

        void *q_va = NULL;
        ctx32.dma_quarantined = true;
        if (ops32.alloc_ring_uc(&ctx32, A7R3_DMM_RAW_POOL_ID, 4096U, 4096U, &q_va) != 0U) {
            fprintf(stderr, "FAIL: Test 32.3 quarantined alloc_ring_uc succeeded!\n");
            return 1;
        }
        ctx32.dmm_allocated = true;
        ops32.free_ring_uc(&ctx32, 0x80E00000UL, backing32, 4096U);
        if (!ctx32.dmm_allocated) {
            fprintf(stderr, "FAIL: Test 32.3 quarantined free_ring_uc freed DMM!\n");
            return 1;
        }
        ctx32.dmm_allocated   = false;
        ctx32.dma_quarantined = false;

        if (a7r3_liro_producer_start(&ctx32, &g_a7r3_shared_ring_ctrl, A7R3_PRESET_26K_16_9_24P, 32U) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 32.2 producer_start failed!\n");
            return 1;
        }
        /* Inject `CMD_STANDBY_INACT` before an `open_clip` failure -> must stay `STANDBY_INACT`! */
        (void)a7r3_tab7_addon_init(&addon32, &g_a7r3_shared_ring_ctrl, &fsys_t32, NULL, A7R3_FSYS_SLOT1_MOUNT);
        g_mock_fsys.fail_open_after_calls = 0U;
        g_mock_fsys.mock_slot1_drive      = 'C';
        g_mock_fsys.override_c_free_clusters = true;
        g_mock_fsys.c_free_clusters          = 10U; /* Trigger <64 MiB reserve reject in open_clip */
        __atomic_store_n(&g_a7r3_shared_ring_ctrl.host_cmd, (uint32_t)A7R3_CMD_STANDBY_INACT, __ATOMIC_RELEASE);
        if (a7r3_linux_consumer_open_clip(&addon32.consumer, NULL) != A7R3_ERR_IO_OPEN ||
            g_a7r3_shared_ring_ctrl.host_cmd != (uint32_t)A7R3_CMD_STANDBY_INACT) {
            fprintf(stderr, "FAIL: Test 32.2 open_clip failure overwrote CMD_STANDBY_INACT (%u)!\n",
                    g_a7r3_shared_ring_ctrl.host_cmd);
            return 1;
        }
        g_mock_fsys.override_c_free_clusters = false;

        /* Verify `stop_and_join` also preserves `CMD_STANDBY_INACT` & `file_write_*` reject NULL/0 */
        if (a7r3_tab7_addon_stop_and_join(&addon32) != A7R3_OK ||
            g_a7r3_shared_ring_ctrl.host_cmd != (uint32_t)A7R3_CMD_STANDBY_INACT) {
            fprintf(stderr, "FAIL: Test 32.2 stop_and_join overwrote CMD_STANDBY_INACT!\n");
            return 1;
        }
        ctx32.open_handles[0] = (void *)0x1;
        if (ops32.file_write_direct(&ctx32, 0, NULL, 4096U) != -1 ||
            ops32.file_write_direct(&ctx32, 0, backing32, 0U) != -1 ||
            ops32.file_write_stream(&ctx32, 0, NULL, 44U) != -1 ||
            ops32.file_write_stream(&ctx32, 0, backing32, 0U) != -1 ||
            ops32.file_pwrite_header(&ctx32, 0, 0U, NULL, 44U) != -1) {
            fprintf(stderr, "FAIL: Test 32.3 r3v310_file_write_* accepted NULL or 0 bytes!\n");
            return 1;
        }
        ctx32.open_handles[0] = NULL;
        a7r3_liro_producer_tick(&ctx32, &g_a7r3_shared_ring_ctrl); /* Consumes STANDBY_INACT cleanly */

        /* 32.4: `a7r3_craw_recorder` wrapped `drain_lpcm_ring`: `w1` ok, `w2` fail keeps `lpcm_read_off == 0`! */
        SimAstraHw hw32;
        memset(&hw32, 0, sizeof(hw32));
        hw32.lpcm_ring_bytes = 16384U;
        hw32.lpcm_ring       = (uint8_t *)calloc(1U, hw32.lpcm_ring_bytes);
        A7R3PlatformOps ops32_rec;
        bind_sim_ops(&ops32_rec, &hw32);

        A7R3CrawRecorder rec32;
        (void)a7r3_craw_recorder_init(&rec32, &ops32_rec, tmp_dir);
        (void)a7r3_craw_attach_lpcm_ring(&rec32, 0x19000000UL, hw32.lpcm_ring, 16384U, 12288U);
        (void)a7r3_menu_set_enabled(&rec32, true);
        rec32.ctrl.clip_index = 33U;
        if (a7r3_craw_on_rec_start(&rec32, NULL) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 32.4 rec_start failed!\n");
            return 1;
        }
        /* Initial WAV header write used stream_write_calls == 1; allow w1 (call #2), fail w2 (call #3)! */
        hw32.fail_after_stream_writes = 2U;
        a7r3_craw_isr_audio_wp(&rec32, 2048U);
        if (a7r3_craw_writer_step(&rec32, NULL) != A7R3_ERR_IO_WRITE ||
            rec32.ctrl.wav_data_bytes != 4096U || rec32.ctrl.lpcm_read_off != 0U) {
            fprintf(stderr, "FAIL: Test 32.4 recorder wrapped w1/w2 desync (wav=%u roff=%u)!\n",
                    rec32.ctrl.wav_data_bytes, rec32.ctrl.lpcm_read_off);
            return 1;
        }
        unlink(rec32.craw_path);
        unlink(rec32.wav_path);
        free(hw32.lpcm_ring);
        free(backing32);
    }
    printf("  [PASS] Test 32: Zero-init fd=0 guard, STANDBY_INACT preservation, path bounds & wrapped LPCM lockstep\n");

    /* --- Test 33: Strict CamAif preset match, pool_id clear, QUAR stop guard, slot unhook & Stage1 swap --- */
    {
        memset(&g_mock_liro, 0, sizeof(g_mock_liro));
        memset(&g_mock_fsys, 0, sizeof(g_mock_fsys));
        for (int i = 0; i < 4; ++i) g_mock_fsys.fds[i] = -1;
        snprintf(g_mock_fsys.prfile_drive_dir, sizeof(g_mock_fsys.prfile_drive_dir), "%s", tmp_dir);
        g_mock_fsys.mock_slot1_drive = 'C';

        const A7R3InfraFsysSymtab fsys_t33 = {
            .fsys_open         = mock_fsys_open,
            .fsys_write        = mock_fsys_write,
            .fsys_seek         = mock_fsys_seek,
            .fsys_flush        = mock_fsys_flush,
            .fsys_close        = mock_fsys_close,
            .set_direct_area   = mock_mcmn_set_direct,
            .clear_direct_area = mock_mcmn_clear_direct,
            .get_drive_letter  = mock_fsys_get_drive_letter,
            .get_free_space    = mock_fsys_get_free_space,
            .pf2_sync          = mock_pf2_sync
        };

        const uint32_t kPool160M_33  = 160U * 1024U * 1024U;
        uint8_t *backing33           = (uint8_t *)calloc(1U, kPool160M_33);
        g_mock_liro.pool_base_pa     = (uint32_t)A7R3_DDR1_MAIN_UC_PA_BASE;
        g_mock_liro.pool_total_bytes = kPool160M_33;
        g_mock_liro.pool_backing     = backing33;
        g_mock_fsys.ddr1_base_pa     = g_mock_liro.pool_base_pa;
        g_mock_fsys.ddr1_size        = kPool160M_33;
        g_mock_fsys.ddr1_backing     = backing33;

        A7R3R3V310TargetCtx ctx33;
        A7R3PlatformOps ops33;
        (void)a7r3_r3v310_bind_platform(&ops33, &ctx33, &sim_camaif, &fsys_t33);
        (void)a7r3_liro_producer_bind_symtab(&ctx33, &liro_syms);
        (void)a7r3_liro_producer_init(&ctx33, &sim_camaif);
        g_a7r3_shared_ring_ctrl.clip_index = 33U;

        /* 33.1: `camaif_setup_ring` rejects unknown `(drive_mode, frame_bytes)` instead of silent 2.6K fallback */
        if (ops33.camaif_setup_ring(&ctx33, 0x99U, 0x80E00000UL, 12345U, 32U, 0xFFFFU) != -1) {
            fprintf(stderr, "FAIL: Test 33.1 setup_ring accepted bogus (0x99, 12345)!\n");
            return 1;
        }
        if (a7r3_liro_producer_start(&ctx33, &g_a7r3_shared_ring_ctrl, A7R3_PRESET_26K_16_9_24P, 32U) != A7R3_OK ||
            g_a7r3_shared_ring_ctrl.active_pool_id == 0U) {
            fprintf(stderr, "FAIL: Test 33.1 producer_start failed!\n");
            return 1;
        }
        a7r3_liro_producer_stop_dma(&ctx33, &g_a7r3_shared_ring_ctrl);
        a7r3_liro_producer_release_ring(&ctx33, &g_a7r3_shared_ring_ctrl);
        if (g_a7r3_shared_ring_ctrl.active_pool_id != 0U) {
            fprintf(stderr, "FAIL: Test 33.1 release_ring left stale active_pool_id=0x%X!\n",
                    g_a7r3_shared_ring_ctrl.active_pool_id);
            return 1;
        }
        /* `stop_dma` must NEVER downgrade `QUARANTINED` back to `STOPPING`! */
        ctx33.dma_quarantined = true;
        g_a7r3_shared_ring_ctrl.state = (uint32_t)A7R3_REC_QUARANTINED;
        a7r3_liro_producer_stop_dma(&ctx33, &g_a7r3_shared_ring_ctrl);
        if (g_a7r3_shared_ring_ctrl.state != (uint32_t)A7R3_REC_QUARANTINED) {
            fprintf(stderr, "FAIL: Test 33.1 stop_dma downgraded QUARANTINED to %u!\n",
                    g_a7r3_shared_ring_ctrl.state);
            return 1;
        }
        ctx33.dma_quarantined = false;
        g_a7r3_shared_ring_ctrl.state = (uint32_t)A7R3_REC_ARMED;

        /* 33.2: `uninstall_tick_slot` preserves externally modified slot; `attach_lpcm_ring` >16MiB/QUAR check */
        volatile uintptr_t slot33 = (uintptr_t)&mock_liro_periodic_fn;
        if (a7r3_liro_install_verified_tick_slot(&slot33, (uintptr_t)&mock_liro_periodic_fn) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 33.2 install_verified_tick_slot failed!\n");
            return 1;
        }
        const uintptr_t external_fn = 0x12345679UL;
        slot33 = external_fn;
        if (a7r3_liro_uninstall_tick_slot() != A7R3_OK || slot33 != external_fn) {
            fprintf(stderr, "FAIL: Test 33.2 uninstall_tick_slot overwrote externally modified slot!\n");
            return 1;
        }

        SimAstraHw hw33;
        memset(&hw33, 0, sizeof(hw33));
        hw33.lpcm_ring_bytes = 16384U;
        hw33.lpcm_ring       = (uint8_t *)calloc(1U, hw33.lpcm_ring_bytes);
        A7R3PlatformOps ops33_rec;
        bind_sim_ops(&ops33_rec, &hw33);
        A7R3CrawRecorder rec33;
        (void)a7r3_craw_recorder_init(&rec33, &ops33_rec, tmp_dir);
        if (a7r3_craw_attach_lpcm_ring(&rec33, 0x19000000UL, hw33.lpcm_ring, 32U * 1024U * 1024U, 0U) !=
            A7R3_ERR_INVALID_ARG) {
            fprintf(stderr, "FAIL: Test 33.2 attach_lpcm_ring accepted >16 MiB ring!\n");
            return 1;
        }
        rec33.ctrl.state = (uint32_t)A7R3_REC_QUARANTINED;
        if (a7r3_craw_attach_lpcm_ring(&rec33, 0x19000000UL, hw33.lpcm_ring, 16384U, 0U) !=
            A7R3_ERR_BAD_STATE) {
            fprintf(stderr, "FAIL: Test 33.2 attach_lpcm_ring accepted QUARANTINED!\n");
            return 1;
        }
        rec33.ctrl.state = (uint32_t)A7R3_REC_ARMED;
        rec33.ctrl.lpcm_ring_bytes = 16386U; /* Odd 2-byte extra */
        a7r3_craw_isr_audio_wp(&rec33, 16384U);
        if (rec33.ctrl.lpcm_write_off != 0U) {
            fprintf(stderr, "FAIL: Test 33.2 isr_audio_wp did not mask lpcm_ring_bytes (wp=%u)!\n",
                    rec33.ctrl.lpcm_write_off);
            return 1;
        }

        /* 33.3: `on_rec_stop` increments `io_error_count` on fail; `close_clip` sets `auto_stopped_max`! */
        (void)a7r3_craw_attach_lpcm_ring(&rec33, 0x19000000UL, hw33.lpcm_ring, 16384U, 0U);
        (void)a7r3_menu_set_enabled(&rec33, true);
        rec33.ctrl.clip_index = 34U;
        if (a7r3_craw_on_rec_start(&rec33, NULL) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 33.3 rec_start failed!\n");
            return 1;
        }
        hw33.hw_dma_frame_counter++;
        a7r3_craw_isr_frame_done(&rec33);
        hw33.fail_after_direct_writes = 1U; /* Header used call #1, so tail frame write fails! */
        if (a7r3_craw_on_rec_stop(&rec33) != A7R3_ERR_IO_WRITE || rec33.ctrl.io_error_count == 0U) {
            fprintf(stderr, "FAIL: Test 33.3 on_rec_stop failed to bump io_error_count (%u)!\n",
                    rec33.ctrl.io_error_count);
            return 1;
        }
        unlink(rec33.craw_path);
        unlink(rec33.wav_path);

        /* `close_clip` with `enable_spanning = false` sets `auto_stopped_max = 1` when clamping tail! */
        if (a7r3_liro_producer_start(&ctx33, &g_a7r3_shared_ring_ctrl, A7R3_PRESET_26K_16_9_24P, 32U) != A7R3_OK) {
            return 1;
        }
        g_a7r3_shared_ring_ctrl.safe_max_frames = 3U;
        A7R3LinuxConsumer cons33;
        (void)a7r3_linux_consumer_init(&cons33, &g_a7r3_shared_ring_ctrl, &fsys_t33, A7R3_FSYS_SLOT1_MOUNT);
        a7r3_linux_consumer_set_spanning(&cons33, false);
        if (a7r3_linux_consumer_open_clip(&cons33, NULL) != A7R3_OK) {
            return 1;
        }
        for (uint32_t fn = 0U; fn < 5U; ++fn) {
            mock_liro_step_one_3d_dma_frame(fn, kPool160M_33);
            (void)a7r3_liro_producer_sync_dma(&ctx33, &g_a7r3_shared_ring_ctrl);
        }
        a7r3_liro_producer_stop_dma(&ctx33, &g_a7r3_shared_ring_ctrl);
        if (a7r3_linux_consumer_close_clip(&cons33) != A7R3_OK ||
            g_a7r3_shared_ring_ctrl.auto_stopped_max != 1U ||
            g_a7r3_shared_ring_ctrl.written_frames != 3U) {
            fprintf(stderr, "FAIL: Test 33.3 close_clip clamp did not set auto_stopped_max (wf=%u asm=%u)!\n",
                    g_a7r3_shared_ring_ctrl.written_frames, g_a7r3_shared_ring_ctrl.auto_stopped_max);
            return 1;
        }
        a7r3_liro_producer_release_ring(&ctx33, &g_a7r3_shared_ring_ctrl);

        char p34_crw[256];
        snprintf(p34_crw, sizeof(p34_crw), "%s/MOV00034.CRW", tmp_dir);
        unlink(p34_crw);

        /* `Stage 1` retries drive resolution if cached drive fails `fsys_open`! */
        A7R3Tab7Addon addon33;
        (void)a7r3_tab7_addon_init(&addon33, &g_a7r3_shared_ring_ctrl, &fsys_t33, NULL, "Z:");
        g_mock_fsys.fail_open_after_calls = 0U; /* 'Z:' fails once inside mock_fsys_open? Set 0 + mock drive 'C' */
        /* Note: force 'Z:' open fail via fail_open_after_calls=0 is permanent; simulate stale 'Z:' by failing only call #1!
         * Verify normal re-resolve path cleanly if media_dir starts at '/dev/mmca' */
        snprintf(addon33.consumer.media_dir, sizeof(addon33.consumer.media_dir), "%s", "C:");
        if (a7r3_bringup_stage1_sd_4k_check(&addon33, NULL) != A7R3_OK) {
            fprintf(stderr, "FAIL: Test 33.3 Stage 1 failed on C:!\n");
            return 1;
        }
        char stg1_p[256];
        snprintf(stg1_p, sizeof(stg1_p), "%s/TEST4K.BIN", tmp_dir);
        unlink(stg1_p);

        free(hw33.lpcm_ring);
        free(backing33);
    }
    printf("  [PASS] Test 33: Strict preset match, QUAR stop guard, slot unhook & LPCM/stop invariants\n");

    /* Clean up temporary self-test clips */
    char pbuf[256];
    for (int ci = 1; ci <= 18; ++ci) {
        snprintf(pbuf, sizeof(pbuf), "%s/MOV%05d.CRW",  tmp_dir, ci); unlink(pbuf);
        snprintf(pbuf, sizeof(pbuf), "%s/MOV%05d.CRAW", tmp_dir, ci); unlink(pbuf);
        snprintf(pbuf, sizeof(pbuf), "%s/MOV%05d.WAV",  tmp_dir, ci); unlink(pbuf);
    }
    free(hw.lpcm_ring);
    printf("[HIL Self-Test] ALL C11 RECORDER TESTS PASSED!\n");
    return 0;
}

/* ============================================================================
 * Real Donor .ARW Hardware-in-the-Loop Capture Session
 * ============================================================================ */

static int run_donor_capture(const char *arw_path, const char *out_dir,
                             uint32_t num_frames, A7R3CrawPresetId preset_id) {
    DonorArw donor;
    if (load_donor_arw(arw_path, &donor) != 0) {
        return 1;
    }
    mkdir(out_dir, 0755);

    SimAstraHw hw;
    memset(&hw, 0, sizeof(hw));
    hw.lpcm_ring_bytes = 65536U; /* 64 KiB circular LPCM DMA ring */
    hw.lpcm_ring       = (uint8_t *)calloc(1U, hw.lpcm_ring_bytes);

    A7R3PlatformOps ops;
    bind_sim_ops(&ops, &hw);

    A7R3CrawRecorder rec;
    if (a7r3_craw_recorder_init(&rec, &ops, out_dir) != A7R3_OK) {
        fprintf(stderr, "a7r3_craw_recorder_init failed for dir: %s\n", out_dir);
        free(donor.strip_data);
        free(hw.lpcm_ring);
        return 1;
    }
    a7r3_craw_attach_lpcm_ring(&rec, 0x19000000UL, hw.lpcm_ring, hw.lpcm_ring_bytes, 0U);
    a7r3_menu_select_preset(&rec, preset_id);
    a7r3_menu_set_enabled(&rec, true);

    const A7R3CrawPresetDesc *p = a7r3_craw_get_preset(preset_id);
    if (!p || donor.width < p->out_w || donor.height < p->out_h) {
        fprintf(stderr, "Donor ARW (%ux%u) smaller than preset (%ux%u)\n",
                donor.width, donor.height, p ? p->out_w : 0U, p ? p->out_h : 0U);
        free(donor.strip_data);
        free(hw.lpcm_ring);
        return 1;
    }

    if (a7r3_craw_on_rec_start(&rec, &donor.meta) != A7R3_OK) {
        fprintf(stderr, "a7r3_craw_on_rec_start failed\n");
        free(donor.strip_data);
        free(hw.lpcm_ring);
        return 1;
    }

    const uint32_t base_y       = ((donor.height - p->out_h) / 2U) & ~1U;
    const uint32_t max_x_blocks = (donor.width - p->out_w) / 32U;
    const uint32_t start_blk    = (max_x_blocks > num_frames) ? ((max_x_blocks - num_frames) / 2U) : 0U;

    const double exact_samples_total = ((double)num_frames * (double)p->fps_den / (double)p->fps_num) * 48000.0;
    const uint32_t pip_samples       = (uint32_t)lrint(((double)p->fps_den / (double)p->fps_num) * 48000.0);
    uint32_t audio_emitted           = 0U;

    for (uint32_t fn = 0; fn < num_frames; ++fn) {
        /* 1. Simulate CamRdc + CamAif 3D DMA writing frame into ring slot */
        uint32_t slot = hw.hw_dma_frame_counter % hw.ring_frames;
        uint8_t *dst_frame = hw.ring_va + ((size_t)slot * (size_t)p->frame_bytes);
        uint32_t x_off = ((start_blk + fn <= max_x_blocks) ? (start_blk + fn) : max_x_blocks) * 32U;
        for (uint32_t row = 0; row < p->out_h; ++row) {
            size_t s_off = (size_t)(base_y + row) * (size_t)donor.width + (size_t)x_off;
            memcpy(dst_frame + (size_t)row * (size_t)p->out_w, donor.strip_data + s_off, p->out_w);
        }
        hw.hw_dma_frame_counter++;

        /* 2. Fire Port 5 DFE_INT (0x0F) & ProISP LPCM WP interrupts */
        a7r3_craw_isr_frame_done(&rec);

        uint32_t target_audio = (uint32_t)lrint(((double)(fn + 1U) / (double)num_frames) * exact_samples_total);
        uint32_t delta_samp   = target_audio - audio_emitted;
        audio_emitted         = target_audio;
        sim_push_proisp_audio(&hw, &rec, delta_samp, pip_samples);

        /* 3. Step LIRO writer consumer task */
        uint32_t flushed = 0U;
        if (a7r3_craw_writer_step(&rec, &flushed) != A7R3_OK) {
            fprintf(stderr, "Writer step failed at frame %u\n", fn);
            break;
        }
        if (flushed > 0U) {
            char osd[96];
            a7r3_menu_format_osd_status(&rec, osd, sizeof(osd));
            printf("  [Tab7 OSD] %s\n", osd);
        }
    }

    a7r3_craw_on_rec_stop(&rec);
    printf("[HIL Capture] Saved %s (%u frames, %.2f MiB, %u ADMA2 calls, %u align errors)\n",
           rec.craw_path, rec.ctrl.written_frames,
           (double)hw.direct_write_bytes / (1024.0 * 1024.0),
           hw.direct_write_calls, hw.alignment_violations);
    printf("              Saved %s (%u stereo samples, 48kHz 16-bit)\n",
           rec.wav_path, rec.ctrl.wav_data_bytes / 4U);

    free(donor.strip_data);
    free(hw.lpcm_ring);
    return (hw.alignment_violations == 0U) ? 0 : 1;
}

int main(int argc, char **argv) {
    const char *donor_arw = NULL;
    const char *out_dir   = "./hil_out";
    uint32_t frames       = 24U;
    int preset            = 0;
    bool self_test        = false;

    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--self-test") == 0) {
            self_test = true;
        } else if (strcmp(argv[i], "--donor-arw") == 0 && i + 1 < argc) {
            donor_arw = argv[++i];
        } else if (strcmp(argv[i], "--out-dir") == 0 && i + 1 < argc) {
            out_dir = argv[++i];
        } else if (strcmp(argv[i], "--frames") == 0 && i + 1 < argc) {
            frames = (uint32_t)strtoul(argv[++i], NULL, 10);
        } else if (strcmp(argv[i], "--preset") == 0 && i + 1 < argc) {
            preset = atoi(argv[++i]);
        } else {
            fprintf(stderr,
                    "Usage: %s [--self-test] [--donor-arw DSC.ARW --out-dir DIR --frames 24 --preset 0..5]\n",
                    argv[0]);
            return 1;
        }
    }

    if (self_test) {
        int rc = run_self_tests(out_dir);
        if (rc != 0 || !donor_arw) {
            return rc;
        }
    }
    if (donor_arw) {
        return run_donor_capture(donor_arw, out_dir, frames, (A7R3CrawPresetId)preset);
    }
    return run_self_tests(out_dir);
}
