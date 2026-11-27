/*
 * a7r3_craw_protocol.h — Shared Clean-Room ABI & Hardware Protocol Header
 * Target: Sony α7R III (ILCE-7RM3) Firmware v3.10 ("171H" / CXD90045 "Astra")
 * License: MIT License (Zero Sony proprietary code or firmware bytes)
 *
 * Defines the byte-exact 4096B `A7R3CRAW` v1 stream container header,
 * standard 48 kHz 16-bit 2ch Broadcast/RIFF `.WAV` header, 4KB-aligned
 * readout presets, cache-line-isolated SPSC ring-buffer control block, and
 * instruction-verified v3.10 interoperability addresses across LIRO (`av-cam.bin`),
 * `/lib/libInfraFsys.so`, and `/lib/libInfraMediaCommon.so`.
 */

#ifndef A7R3_CRAW_PROTOCOL_H
#define A7R3_CRAW_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 1. Verified ILCE-7RM3 v3.10 Memory & Hardware Interoperability Constants
 * ============================================================================ */

/* Linear kernel address translation (arch/arm/mach-cxd900x0/adrs_conv.c) */
#define A7R3_VA_DDR0_OFFSET            0x60000000UL
#define A7R3_VMA_TO_PA(vma)            ((uint32_t)((uint32_t)(vma) - A7R3_VA_DDR0_OFFSET))
#define A7R3_PA_TO_VMA(pa)             ((uint32_t)((uint32_t)(pa)  + A7R3_VA_DDR0_OFFSET))

/* LIRO (av-cam.bin) memory bounds from kemco.txt & ORIL header (+0xb8..+0xd4):
 * Cave starts on an exact 4096-byte page boundary (0x647EC000) so `_Alignas(4096)`
 * sections never introduce hidden linker padding! */
#define A7R3_AVCAM_VMA_BASE            0x635C6000UL  /* PA: 0x035C6000 */
#define A7R3_AVCAM_VMA_DATA            0x6466E500UL  /* PA: 0x0466E500 (size 0xB8FF8) */
#define A7R3_AVCAM_VMA_GOT             0x64727500UL  /* PA: 0x04727500 (writable GOT) */
#define A7R3_AVCAM_VMA_TAIL            0x647EB100UL  /* PA: 0x047EB100 (end of .bss)  */
#define A7R3_AVCAM_VMA_CAVE_START      0x647EC000UL  /* PA: 0x047EC000 (872.0 KiB page-aligned) */
#define A7R3_AVCAM_PA_CAVE_START       0x047EC000UL  /* 64B A7R3CaveResidentHeader    */
#define A7R3_AVCAM_VMA_RING_CTRL       0x647EC040UL  /* 128B A7R3CrawRingCtrl (+0x40) */
#define A7R3_AVCAM_PA_RING_CTRL        0x047EC040UL  /* Fixed PA of A7R3CrawRingCtrl  */
#define A7R3_AVCAM_VMA_LIMIT           0x648C5FFCUL  /* PA: 0x048C5FFC (memrsv limit) */

/* Uncached (:uc) DMA pools & hardware watchdog from `0800_appli/setting/kemco.txt`
 * and `0800_appli/setting/DmmConfig.bin` (`+0x0F190..+0x0F750` & `+0x10000` indirection):
 *   CRITICAL: Logical ID `0x02B4` (`rec 0x3C2`) is only 12.00 MiB (`0x00C00000` B)!
 *   The real 240.00 MiB (`0x0F000000` B) / 200.00 MiB (`0x0C800000` B) `:uc` logical IDs are
 *   `0x0321`, `0x02BC`, `0x0342`, `0x0336`, `0x036E`, and `0x0372`! */
#define A7R3_DDR0_PA_MIN               0x00100000UL  /* Above memrsv=1M@0 in `kemco.txt`                  */
#define A7R3_DDR0_PA_LIMIT             0x40000000UL  /* End of 1 GiB DDR0 (`mem=1G@0` in `kemco.txt`)     */
#define A7R3_DDR0_UC_PA_BASE           0x18800000UL  /* 632 MiB uncached DDR0 (memrsv=632M@0x18800000:uc) */
#define A7R3_DDR1_UC_PA_BASE           0x80000000UL  /* 256 MiB uncached DDR1 (14M + 242M@0x80e00000:uc)  */
#define A7R3_DDR1_UC_PA_LIMIT          0x90000000UL  /* End of 256 MiB DDR1 (`mem=256M@0x80000000@1`)     */
#define A7R3_LIRO_VA_DDR0_MIN          0x60100000UL  /* Kernel DDR0 linear VA start (< 0x80000000 DDR1!)  */
#define A7R3_LIRO_VA_DDR0_LIMIT        0x80000000UL  /* Upper bound of non-overlapping DDR0 kernel VA     */
#define A7R3_DDR1_MAIN_UC_PA_BASE      0x80E00000UL  /* 242 MiB main DDR1 :uc pool                        */
#define A7R3_DDR1_MAIN_UC_BYTES        0x0F200000UL  /* 253,755,392 B (why 64->32->16f step-down is vital)*/
#define A7R3_DMM_RAW_POOL_ID           0x0321U       /* 240.00 MiB primary :uc pool (`DmmConfig` rec 0x45C)*/
#define A7R3_DMM_RAW_POOL_ALT_0        0x02BCU       /* 240.00 MiB fallback :uc pool (`DmmConfig` rec 0x3D1)*/
#define A7R3_DMM_RAW_POOL_ALT_1        0x0342U       /* 240.00 MiB fallback :uc pool (`DmmConfig` rec 0x483)*/
#define A7R3_DMM_RAW_POOL_ALT_2        0x0336U       /* 240.00 MiB fallback :uc pool (`DmmConfig` rec 0x474)*/
#define A7R3_DMM_RAW_POOL_ALT_3        0x036EU       /* 200.00 MiB fallback :uc pool (`DmmConfig` rec 0x4B0)*/
#define A7R3_DMM_RAW_POOL_ALT_4        0x0372U       /* 150.00 MiB fallback :uc pool (`DmmConfig` rec 0x4B4)*/
#define A7R3_DMM_LEGACY_SMALL_POOL_ID  0x02B4U       /* 12.00 MiB fixed MemQue pool (`DmmConfig` rec 0x3C2)*/
#define A7R3_DMM_TMO_POLL_NONBLOCK     0             /* Non-blocking poll (safe under 500ms hardware WDT) */
#define A7R3_HW_WDT_TIMEOUT_MS         500U          /* `kemco.txt`: wdt.timeout=500, wdt.mode=1          */

/* Safe single-clip byte ceiling (3.75 GiB) preventing 32-bit RIFF WAV / FAT32 wrap */
#define A7R3_SAFE_MAX_CLIP_BYTES       0xF0000000UL  /* 4,026,531,840 B (~983f @ 2.6K, ~438f @ 4K slot) */

/* Front-end Sensor (IMX251) & Port 5 mode descriptors verified in `static-view.o` */
#define A7R3_DRIVEMODE_4K_FULL         0x00U         /* 4032x2277 @ 23.976/25/29.97p */
#define A7R3_DRIVEMODE_26K_NTSC        0x17U         /* 2656x1542 @ 23.976/29.97/59.94p */
#define A7R3_DRIVEMODE_26K_PAL         0x18U         /* 2656x1542 @ 25.00/50.00p */
#define A7R3_DRIVEMODE_26K_HFR         0x26U         /* 2656x1022 @ 59.94/119.88p */
#define A7R3_VMA_SGCPARAM_26K          0x646C5FF4UL  /* text_off 0x10FFFF4 */
#define A7R3_VMA_PORT5_DESC_26K        0x63E02DDCUL  /* 0x17 NTSC: 2656x1542, encType=2 */
#define A7R3_VMA_PORT5_DESC_26K_PAL    0x63E0569CUL  /* 0x18 PAL : 2656x1542, encType=2 */
#define A7R3_VMA_PORT5_DESC_26K_HFR    0x63E07C78UL  /* 0x26 HFR : 2656x1022, encType=2 */
#define A7R3_VMA_PORT5_DESC_4K_FULL    0x63E0C518UL  /* 0x00 4K  : 4032x2277, encType=2 */

/* Hardware MMIO bases verified by disassembly (`0x1CEC34..0x1CEC90` & `0x1CFE68..0x1CFF90`):
 *   - 0xFC080000: CamRdc hardware block (programmed via CamRdc0::Setup @ 0x6379B5E5)
 *   - 0xFC098000: CamAif Sub-DMA block 1 (Ports 9..12)
 *   - 0xFC0A9000: CamAif Sub-DMA block 3 (Port 5 `RdcW0` ch 0; programmed via 0x63CCF3AD)
 *   - 0xFC0A0000: DFE_INT hardware interrupt controller */
#define A7R3_MMIO_CAMRDC_HW_BASE       0xFC080000UL
#define A7R3_MMIO_CAMAIF_SUBDMA_BASE   0xFC098000UL
#define A7R3_MMIO_CAMAIF_PORT5_SUBDMA  0xFC0A9000UL

/* Logical window shadow register IDs used by Host HIL & Virtual Camera Studio */
#define A7R3_MMIO_CAMRDC_DFE0          0xFC098000UL
#define A7R3_CAMRDC_CH0_BASE_OFF       0x0200U
#define A7R3_CAMRDC_REG_ENC_MODE       0x0200U       /* Logical shadow: encType = 2 */
#define A7R3_CAMRDC_REG_IN_SIZE        0x0204U       /* Logical shadow: (sensor_h << 16) | sensor_w */
#define A7R3_CAMRDC_REG_HCROP          0x0208U       /* Logical shadow: (rcut << 16) | lcut */
#define A7R3_CAMRDC_REG_OUT_SIZE       0x020CU       /* Logical shadow: (out_h << 16) | out_w */
#define A7R3_CAMRDC_REG_STRIDE         0x0210U       /* Logical shadow: out_w bytes */

/* DFE hardware interrupt controller MMIO registers & spinlock-safe helpers
 * (Instruction-verified @ 0x1D0CB0..0x1D0DB6 & 0x70A9D0..0x70A9E2):
 *   - CamAif::Start    (0x70A370) -> 0x70A9D0 -> 0x1D0D14 writes (1U << irq) to 0xFC0A0000 (ENABLE)
 *   - CamAif::StopTrig (0x70A31E) -> 0x70A9DA -> 0x1D0D24 writes (1U << irq) to 0xFC0A0004 (MASK)
 *   - DFE_INT_ReadClear (0x70A9BC) reads 0xFC0A0020 (STATUS) & writes 0xFC0A0018 (CLEAR) */
#define A7R3_MMIO_DFE_INT_ENABLE       0xFC0A0000UL  /* Write (1U << irq) to enable event */
#define A7R3_MMIO_DFE_INT_MASK         0xFC0A0004UL  /* Write (1U << irq) to mask event   */
#define A7R3_MMIO_DFE_INT_CLEAR        0xFC0A0018UL  /* Write (1U << irq) to clear status */
#define A7R3_MMIO_DFE_INT_STATUS       0xFC0A0020UL  /* Pending DFE_INT bitmask           */
#define A7R3_MMIO_DFE_INT_CPU_EN       0xFC0A0024UL  /* CPU IRQ mask (lock 0x2A @ 0x70A938) */

/* Spinlock-safe DFECore IRQ helpers (lock 0x2A / 0x16 verified @ 0x1D0D34..0x1D0FA0) */
#define A7R3_VMA_DFECORE_ENABLE_IRQ    0x63796D35UL  /* 0x1D0D34: EnableIrq(irq_id)       */
#define A7R3_VMA_DFECORE_DISABLE_IRQ   0x63796D85UL  /* 0x1D0D84: DisableIrq(irq_id)      */
#define A7R3_VMA_DFECORE_SET_IRQ_CB    0x63796F3DUL  /* 0x1D0F3C: SetIrqCb(grp, fn_ptr)   */
#define A7R3_VMA_CAMAIF_TRIG_IRQ_EN    0x63CD09D1UL  /* 0x70A9D0: EventEnable(irq_id)     */
#define A7R3_VMA_CAMAIF_TRIG_IRQ_MASK  0x63CD09DBUL  /* 0x70A9DA: EventMask(irq_id)       */

/* Instruction-verified DFECore::CamAif (vtable @ 0x64691FD0) & CamRdc0 (vtable @ 0x64692378)
 * (Disassembled @ 0x1CBC6C, 0x1CD78E, 0x1CFE68..0x1D0016, 0x70A2AE..0x70A47A, and 0x1D55E4):
 *   - `0x7430` / `0x7C24` are GOT offsets from `0x647274F8` (`0x1CD64A` / `0x1D0004`):
 *     *(0x647274F8 + 0x7430) = *(0x6472E928) = 0x641FDC3C (Port 5 `DfeCamAif` static singleton!)
 *     *(0x647274F8 + 0x5D04) = *(0x6472D1FC) = 0x641FDD20 (Port 5 `AifSubDma` static singleton!)
 *     *(0x647274F8 + 0x7C24) = *(0x6472F11C) = 0x641FDC90 (`CamRdc0` static singleton!)
 *   - Constructed lazily on first LiveView/Movie entry by `DFECore::GetInstance` (`0x63791C6D`) */
#define A7R3_DFECORE_OFF_CAMAIF_PORT5  0x7430U       /* GOT offset: *(0x647274F8 + 0x7430)    */
#define A7R3_DFECORE_OFF_CAMRDC0       0x7C24U       /* GOT offset: *(0x647274F8 + 0x7C24)    */
#define A7R3_VMA_DFECORE_GET_INSTANCE  0x63791C6DUL  /* 0x1CBC6C: DFECore::GetInstance()      */
#define A7R3_VMA_DFECORE_GOT           0x6472B3C8UL  /* GOT slot holding 0x641FD4C4           */
#define A7R3_VMA_DFECORE_INST          0x641FD4C4UL  /* DFECore singleton ([+0x14]=mode_row)  */
#define A7R3_VMA_CAMAIF_PORT5_GOT      0x6472E928UL  /* GOT slot holding 0x641FDC3C           */
#define A7R3_VMA_CAMAIF_PORT5_INST     0x641FDC3CUL  /* PA 0x041FDC3C: Port 5 DfeCamAif*      */
#define A7R3_VMA_SUBDMA_PORT5_INST     0x641FDD20UL  /* PA 0x041FDD20: [camaif+0x0C] SubDma*  */
#define A7R3_VMA_CAMRDC0_INST          0x641FDC90UL  /* PA 0x041FDC90: [camaif+0x10] CamRdc0* */
#define A7R3_VMA_CAMAIF_VTABLE         0x64691FD0UL  /* PA: 0x04691FD0 */
#define A7R3_VMA_CAMAIF_START          0x63CD0371UL  /* slot 0 (+0x00, 0x70A370): Enable IRQ & Start SubDMA+CamRdc */
#define A7R3_VMA_CAMAIF_STOP_TRIG_MASK 0x63CD031FUL  /* slot 1 (+0x04, 0x70A31E): Stop trigger & Mask IRQ 0x0F     */
#define A7R3_VMA_CAMAIF_STOP           0x63CD02AFUL  /* slot 2 (+0x08, 0x70A2AE): Abort & wait SubDMA+CamRdc idle  */
#define A7R3_VMA_CAMAIF_NOP_SLOT3      0x63CCF015UL  /* slot 3 (+0x0C, 0x709014): `bx lr` no-op                    */
#define A7R3_VMA_CAMAIF_PREPARE_CTX    0x637966E5UL  /* slot 4 (+0x10, 0x1D06E4): 2-arg Prepare(this, mode_ctx)    */
#define A7R3_VMA_DFECAMAIF_SETUP       0x6379678DUL  /* 0x1D078C: Full 3-arg DfeCamAif::Setup(this, ctx, ring_cfg) */
#define A7R3_VMA_DFECORE_LOOKUP_MODEROW 0x63CCED7BUL /* 0x708D7A: `ldr r0,[r0,#4]; bx lr` on `dfe+0x10`            */
#define A7R3_VMA_CAMAIF_LOOKUP_DESC    0x63CD03F3UL  /* 0x70A3F2: LookupPortDesc(camaif, mode_row) -> [desc+6/+8]  */
#define A7R3_VMA_BUILD_TRANSFER_RING   0x63CD042BUL  /* 0x70A42A: 10-arg 40B A7R3AifRingWindow calculator          */
#define A7R3_VMA_AIF_SUBDMA_GET_CUR_PA 0x63CCF1A9UL  /* 0x7091A8: Inner GetCurPa(mmio_base, ch)                    */
#define A7R3_VMA_AIF_SUBDMA_GET_CUR    0x63CCF4ABUL  /* 0x7094AA: 1-arg AifSubDma::GetCurAddr(subdma_this)!        */
#define A7R3_VMA_AIF_SUBDMA_SET_WINDOW 0x63CCF3ADUL  /* 0x7093AC: Programs [camaif+0x0C] 3D ring registers */
#define A7R3_VMA_AIF_SUBDMA_SET_TRIG   0x63CCF2B1UL  /* 0x7092B0: Programs [camaif+0x0C] trigger mode (0, 1) */
#define A7R3_VMA_AIF_SUBDMA_SET_THRESH 0x63CCF47FUL  /* 0x70947E: Programs [camaif+0x0C] FIFO thresholds (0, 0) */
#define A7R3_VMA_CAMRDC0_SETUP         0x6379B5E5UL  /* 0x1D55E4: [camrdc_vtbl+0x28] Setup(rdc0, A7R3CamRdcSetup*) */
#define A7R3_VMA_CAMRDC0_CURVE_REGS    0x6379B79CUL  /* Exact silicon 0x7010 curve: 0x0C8007D0..0x2F2B2742         */
#define A7R3_CAMAIF_PORT5_ID           0x05U         /* Verified @ 0x70A334 (`[camaif+0x08] == 5` -> IRQ 0x0F) */
#define A7R3_DFE_IRQ_PORT5_RDCW0       0x0FU         /* Fired once per completed RAW frame */
#define A7R3_CAMAIF_OUTER_REPEAT_INF   0xFFFFU       /* Autonomous 65,535-loop 3D DMA (emitted by 0x70A460) */

/* Backwards-compatible aliases */
#define A7R3_VMA_CAMAIF_MASK_IRQ       A7R3_VMA_CAMAIF_STOP_TRIG_MASK
#define A7R3_VMA_SET_TRANSFER_RING     A7R3_VMA_BUILD_TRANSFER_RING

/* Verified LIRO kernel-side `/kmod/liro.ko` jump-table stubs (`[ORIL+0x14] + 0x24 + reloc`)
 * & DMM allocator symbols (`0x1E944..0x1E9E2`, `0x76001A`, `0x7600C8`, `0x31CDC0..0x31CF06`):
 *   - 0x635E4945 (`+0x2FC`): `cache_flush_range(pa, size)` -> L1 `cpu_cache` + outer PL310 `outer_cache`!
 *   - 0x635E4961 (`+0x300`): `cache_inv_range(pa, size)`   -> L1 `cpu_cache` + outer PL310 `outer_cache`!
 *   - 0x635E497D (`+0x304`): `arch_phys_to_noncache(pa)`   -> `:uc` kernel VA (primary for `0x02B4`)
 *   - 0x635E4999 (`+0x308`): `arch_phys_to_cache(pa)`      -> cached kernel VA (NULL on `:uc`!)
 *   - 0x635E49B5 (`+0x30C`): `arch_va_to_phys(va)`         -> universal kernel VA -> 32-bit PA
 *   - 0x635E49D1 (`+0x324`): `arch_phys_to_va(pa)`         -> universal 32-bit PA -> kernel VA
 *   - 0x63D2601B (`0x76001A`): True `DmmFree(blk_handle, 0)` (cmd `0x0004`; NOT `0x760168` pool query!) */
#define A7R3_VMA_LIRO_CACHE_FLUSH      0x635E4945UL  /* text_off 0x01E944 -> [r3+#0x2FC] */
#define A7R3_VMA_LIRO_CACHE_INV        0x635E4961UL  /* text_off 0x01E960 -> [r3+#0x300] */
#define A7R3_VMA_LIRO_PHYS_TO_NONCACHE 0x635E497DUL  /* text_off 0x01E97C -> [r3+#0x304] */
#define A7R3_VMA_LIRO_PHYS_TO_CACHE    0x635E4999UL  /* text_off 0x01E998 -> [r3+#0x308] */
#define A7R3_VMA_LIRO_VA_TO_PHYS       0x635E49B5UL  /* text_off 0x01E9B4 -> [r3+#0x30C] */
#define A7R3_VMA_LIRO_PHYS_TO_VA       0x635E49D1UL  /* text_off 0x01E9D0 -> [r3+#0x324] */
#define A7R3_VMA_LIRO_PHYS_TO_VIRT     A7R3_VMA_LIRO_PHYS_TO_VA
#define A7R3_VMA_LIRO_VIRT_TO_PHYS     A7R3_VMA_LIRO_VA_TO_PHYS
#define A7R3_VMA_LIRO_DMM_FREE         0x63D2601BUL  /* text_off 0x76001A: DmmFree(hndl, 0) */
#define A7R3_VMA_LIRO_DMM_ALLOC        0x63D260C9UL  /* text_off 0x7600C8 (5-arg ABI)       */
#define A7R3_DMM_INVALID_HANDLE        0xFFFFU       /* Sentinel checked @ 0x39638C         */
#define A7R3_VMA_SEQ_MOVIE_SETPARAM    0x63936DF9UL  /* Sequence_Movie REC setup (0x370DF8) */
#define A7R3_VMA_CODECA_START_LOG      0x63679A51UL  /* Reads [r6+4]=lpcm_start, [r6+8]=size */
#define A7R3_VMA_LPCM_GET_MGR          0x63606289UL  /* GetLpcmMgr(1) -> WriteLpcm0 0x641A3514 */
#define A7R3_VMA_LPCM_WRITE0_INST      0x641A3514UL  /* WriteLpcm0 ([+0x1C]==3, [+0x28]=PA, [+0x2C]=sz) */
#define A7R3_VMA_LPCM_QUERY_STATUS     0x63C01B0BUL  /* QueryLpcmStatus(mgr, info104) -> [+0x10]=live WP! */
#define A7R3_VMA_BUFFMGR_UNPACK_DMM    0x63C060ADUL  /* Unpacks DmmBlock.phys_addr (+0x10) -> info[+0x08] */

/* Instruction-verified writable `.data` / `.got` periodic `LIRO` task slots (`nflasha3.img`):
 *   1. `ProcMsgSendYcPin::Execute` (`vtbl 0x6467B0D0 + 0x08 = 0x6467B0D8` -> `0x63BFE933`):
 *      Dispatched on EVERY `SYNC0` LiveView/Movie YC frame (~24-60 Hz) inside normal `LIRO`
 *      `ProcMsg` worker task context (2-arg `(this, msg)`, interrupts enabled, zero spinlocks!).
 *   2. `VDF::VdfInputCmdUpdateCaptureTimingDispSysv::Execute` (`0x6468BCE0` -> `0x63C99037`):
 *      Secondary 2-arg display `Sysv` timing command slot in writable `.data`.
 *   3. `Sequence_Movie` `.got` state handler (`0x647284BC` -> `0x6393620D`):
 *      Tertiary writable `.got` slot inside `Sequence_Movie` task. */
#define A7R3_VMA_LIRO_TICK_SLOT_YCPIN     0x6467B0D8UL
#define A7R3_VMA_LIRO_TICK_ORIG_YCPIN     0x63BFE933UL
#define A7R3_VMA_LIRO_TICK_SLOT_DISPSYSV  0x6468BCE0UL
#define A7R3_VMA_LIRO_TICK_ORIG_DISPSYSV  0x63C99037UL
#define A7R3_VMA_LIRO_TICK_SLOT_SEQMOVIE  0x647284BCUL
#define A7R3_VMA_LIRO_TICK_ORIG_SEQMOVIE  0x6393620DUL

/* Verified Slot 1 / Slot 2 SDXC canonical device paths & PrFILE2 8.3 rules (`libObj.so @ 0x1581B8`):
 *   - High-level `Fsys_Open` calls `fsys_CreatePathInfo` (`0x1CFF8`), which strictly enforces
 *     8.3 short filenames (4-char `.CRAW` is rejected with `0x80000041`; 3-char `.CRW` passes!).
 *   - `Fsys_Mount` assigns `'A:'..'Z:'` dynamically at boot (`Fsys_GetDriveLetter("/dev/mmca")`).
 *   - `/tmp` on ILCE-7RM3 v3.10 is persistent NAND flash (`nflasha2`); ONLY `/tmp_bt` is `tmpfs` RAM! */
#define A7R3_FSYS_SLOT1_MOUNT          "/dev/mmca"
#define A7R3_FSYS_SLOT1_PART           "/dev/mmca1"
#define A7R3_FSYS_SLOT2_MOUNT          "/dev/mmcb"
#define A7R3_FSYS_SLOT2_PART           "/dev/mmcb1"
#define A7R3_PURE_RAM_TMPFS_DIR        "/tmp_bt"
#define A7R3_CRAW_FILE_EXT             ".CRW"        /* Strict 8.3 short extension for Fsys_Open */
#define A7R3_CRAW_LEGACY_EXT           ".CRAW"       /* Accepted by desktop unpacker for compat  */
#define A7R3_WAV_FILE_EXT              ".WAV"        /* Strict 8.3 companion 48kHz audio         */
/* Verified in `libInfraFsys.so` `Fsys_Open @ 0x1C1CA..0x1C500` & mode table `0x6C04C`:
 *   - `0x06` (`WRITE|CREATE`) opens existing files with `"r+"` (NO truncation -> leaves stale
 *     Session #1 bytes at EOF after a Pure-RAM battery-pull `clip_index=0` reset!).
 *   - `0x0E` (`WRITE|CREATE|TRUNC`) selects `mode_tbl[1] = "w+"` @ `0x1C4AA`, creating if
 *     missing AND truncating pre-existing clips cleanly to 0 bytes! */
#define A7R3_FSYS_OPEN_MODE_CREATE_RW  0x0000000EUL  /* WRITE(0x2)|CREATE(0x4)|TRUNC(0x8) -> "w+" */
#define A7R3_MCMN_MAX_DIRECT_BYTES     0x20000000UL  /* 512 MiB cap enforced @ libInfraMediaCommon 0xA0F8 */
#define A7R3_MCMN_MAX_DIRECT_AREAS     8U            /* Max scatter-gather extents @ 0xA152 (`cmp.w r9,#8`) */
#define A7R3_MAX_SPANNED_SEGMENTS      100U          /* `.CRW` (0) + `.C01`..`.C99` (1..99) = 375 GiB max take */
#define A7R3_SD_MIN_FREE_RESERVE_BYTES (64ULL * 1024ULL * 1024ULL) /* 64 MiB free-space guard on rollover */

/* ============================================================================
 * 2. Plan-A 2.6K / 3.7K 4KB-Sector-Aligned Stream Geometry & Presets
 * ============================================================================ */

#define A7R3_PAGE_ALIGN_BYTES          4096U
#define A7R3_HW_SLOT_BYTES(sw, sh)     ((((uint32_t)(sw) * (uint32_t)(sh)) + 4095U) & ~4095U)
#define A7R3_CRAW_WIDTH                2656U
#define A7R3_CRAW_HEIGHT               1536U         /* 996 * 4096 B exact page alignment */
#define A7R3_CRAW_ENC_TYPE             2U            /* 8 bit/px (1 Byte/px) Sony ARW2 */
#define A7R3_CRAW_FRAME_BYTES          (A7R3_CRAW_WIDTH * A7R3_CRAW_HEIGHT) /* 4,079,616 B */
#define A7R3_CRAW_HW_SLOT_26K_BYTES    A7R3_HW_SLOT_BYTES(2656U, 1542U)     /* 4,096,000 B (1000*4KB) */
#define A7R3_CRAW_HW_SLOT_26K_HFR_BYTES A7R3_HW_SLOT_BYTES(2656U, 1022U)    /* 2,715,648 B (663*4KB)  */
#define A7R3_CRAW_HW_SLOT_4K_BYTES     A7R3_HW_SLOT_BYTES(4032U, 2277U)     /* 9,183,232 B (2242*4KB) */
#define A7R3_CRAW_RING_FRAMES_MAX      64U           /* Upper cap preventing uint32_t overflow */
#define A7R3_CRAW_RING_FRAMES_DEFAULT  64U           /* 249.0 MiB (auto-steps down to 32f on 242M DDR1) */
#define A7R3_CRAW_RING_FRAMES_COMPACT  32U           /* 124.5 MiB ring (~1.33s @ 23.976p, fits 242M DDR1) */
#define A7R3_CRAW_RING_FRAMES_MIN      16U           /* 62.25 MiB emergency fallback ring */
#define A7R3_CRAW_BATCH_FRAMES         8U            /* 31.125 MiB per ADMA2 direct write */
#define A7R3_CRAW_HEADER_BYTES         4096U

#define A7R3_AUDIO_SAMPLE_RATE         48000U        /* Native ProISP / XAVC LPCM rate */
#define A7R3_AUDIO_CHANNELS            2U            /* Stereo interleaved L/R */
#define A7R3_AUDIO_BITS                16U           /* S16LE PCM (192,000 Bytes/sec) */
#define A7R3_AUDIO_BLOCK_ALIGN         4U            /* 2ch * 2B = 4 bytes/sample frame */
#define A7R3_AUDIO_BYTE_RATE           192000U

/* All 6 presets satisfy: (width % 32 == 0) && (height % 2 == 0) && ((width * height) % 4096 == 0) */
typedef enum A7R3CrawPresetId {
    A7R3_PRESET_26K_16_9_24P  = 0,  /* 2656x1536 @ 23.976p (0x17,  996*4096 B/f,  97.81 MB/s, V60) */
    A7R3_PRESET_26K_16_9_25P  = 1,  /* 2656x1536 @ 25.000p (0x18,  996*4096 B/f, 101.99 MB/s, V60) */
    A7R3_PRESET_26K_SCOPE_60P = 2,  /* 2656x1024 @ 59.940p (0x17,  664*4096 B/f, 163.02 MB/s, V90) */
    A7R3_PRESET_37K_SCOPE_24P = 3,  /* 3680x1536 @ 23.976p (0x00, 1380*4096 B/f, 135.52 MB/s, V90) */
    A7R3_PRESET_32K_16_9_24P  = 4,  /* 3200x1792 @ 23.976p (0x00, 1400*4096 B/f, 137.49 MB/s, V90) */
    A7R3_PRESET_25K_HFR_120P  = 5,  /* 2560x1016 @119.880p (0x26,  635*4096 B/f, 311.80 MB/s/S&Q)  */
    A7R3_PRESET_COUNT         = 6
} A7R3CrawPresetId;

typedef struct A7R3CrawPresetDesc {
    uint8_t     preset_id;
    uint8_t     drive_mode;     /* IMX251 SgcParam driveMode (0x17 / 0x18 / 0x00) */
    uint16_t    sensor_w;       /* Uncropped Port 5 input width */
    uint16_t    sensor_h;       /* Uncropped Port 5 input height */
    uint16_t    lcut_px;        /* Horizontal crop offset (multiple of 8) */
    uint16_t    rcut_px;        /* Right horizontal crop (multiple of 8) */
    uint16_t    out_w;          /* Cropped RAW width (multiple of 32) */
    uint16_t    out_h;          /* Cropped RAW height (even; out_w*out_h % 4096 == 0) */
    uint32_t    frame_bytes;    /* Exact bytes per frame (multiple of 4096) */
    uint32_t    fps_num;        /* 24000 / 25000 / 60000 */
    uint32_t    fps_den;        /* 1001  / 1000  / 1001 */
    const char *label;          /* Short human-readable label for Tab 7 Menu */
} A7R3CrawPresetDesc;

/* ============================================================================
 * 3. `A7R3CRAW` Header, WAV Header, CamRdc/Aif Descriptors & InfraFsys Structs
 *    IMPORTANT ARMv7 HARDWARE SAFETY INVARIANT:
 *    NEVER wrap these structs in `#pragma pack(1)`! Every field below sits on its
 *    exact natural 2B/4B boundary (verified by `_Static_assert` below), while
 *    preserving `_Alignof(...) >= 4` so stack/context instances passed to Sony
 *    `LIRO` kernel (`DmmAlloc`, `AifSubDma::SetWindow` `ldmia`) NEVER land on an
 *    odd byte address and trigger an ARMv7 `LDM`/`STM` Alignment Data Abort!
 * ============================================================================ */

typedef struct A7R3CrawHeaderV1 {
    char     magic[8];             /* +0x00: "A7R3CRAW" */
    uint32_t version;              /* +0x08: 1 */
    uint32_t enc_type;             /* +0x0C: 2 (Sony 8 bit/px ARW2 cRAW) */
    uint16_t width;                /* +0x10: 2656 (or 3680) */
    uint16_t height;               /* +0x12: 1536 (or 1024) */
    uint32_t frame_bytes;          /* +0x14: 4,079,616 (0x003E4000) */
    uint32_t fps_num;              /* +0x18: 24000 (or 25000 / 30000 / 60000) */
    uint32_t fps_den;              /* +0x1C: 1001  (or 1000) */
    uint32_t iso;                  /* +0x20: e.g. 400 / 800 / 3200 */
    uint32_t shutter_den;          /* +0x24: e.g. 48 / 50 (1/50s) */
    uint16_t y_knots_7010[4];      /* +0x28: SubIFD 0x7010 companding knots */
    uint16_t black_level[4];       /* +0x30: SubIFD 0x7310 RGGB black (512) */
    uint32_t white_level;          /* +0x38: SubIFD 0xC61D white clip (16383) */
    int16_t  wb_rggb[4];           /* +0x3C: SubIFD 0x7313 RGGB gains (1024=1.0) */
    /* v1.1 backwards-compatible sync-audio & clip tail metadata (+0x44..+0x4F) */
    uint32_t audio_rate_hz;        /* +0x44: 48000 (0 if no companion .WAV) */
    uint16_t audio_channels;       /* +0x48: 2 */
    uint16_t audio_bits;           /* +0x4A: 16 */
    uint32_t total_frames;         /* +0x4C: Recorded frame count (patched at stop) */
    /* v1.2 backwards-compatible VSYNC hardware slot geometry (+0x50..+0x57):
     *   - pitch_bytes == 0: tightly-packed `width x height` frames (Host HIL / Studio)
     *   - pitch_bytes  > 0: 4KB-padded Port 5 VSYNC slots (`frame_bytes` per slot);
     *     unpacker crops `width x height` at `(crop_x_px, crop_y_lines)` with stride `pitch_bytes` */
    uint16_t pitch_bytes;          /* +0x50: Row stride in bytes (0 => tightly packed `width`) */
    uint16_t raw_lines;            /* +0x52: Full VSYNC lines per slot (0 => `height`)         */
    uint16_t crop_x_px;            /* +0x54: Horizontal ARW2 crop offset (multiple of 32)      */
    uint16_t crop_y_lines;         /* +0x56: Vertical crop offset (even Bayer RGGB row)        */
    /* v1.3 backwards-compatible multi-segment spanning metadata (+0x58..+0x5F):
     *   - segment_index: 0 for `MOVxxxxx.CRW`, 1..99 for seamless `MOVxxxxx.C01`..`.C99`
     *   - first_frame_idx: 0-based global take frame index at start of this segment */
    uint32_t segment_index;        /* +0x58: 0 = `.CRW`, 1..99 = `.C01`..`.C99`                */
    uint32_t first_frame_idx;      /* +0x5C: Global take frame offset for SMPTE Timecode       */
    uint8_t  reserved[4000];       /* +0x60..0xFFF: Pad to exact 4096B sector                  */
} A7R3CrawHeaderV1;

/* Standard 44-byte RIFF WAVE header for companion MOVxxxxx.WAV */
typedef struct A7R3WavHeader44 {
    char     riff_id[4];           /* "RIFF" */
    uint32_t riff_size;            /* 36 + data_bytes */
    char     wave_id[4];           /* "WAVE" */
    char     fmt_id[4];            /* "fmt " */
    uint32_t fmt_size;             /* 16 */
    uint16_t audio_format;         /* 1 = PCM */
    uint16_t num_channels;         /* 2 */
    uint32_t sample_rate;          /* 48000 */
    uint32_t byte_rate;            /* 192000 */
    uint16_t block_align;          /* 4 */
    uint16_t bits_per_sample;      /* 16 */
    char     data_id[4];           /* "data" */
    uint32_t data_bytes;           /* Total PCM payload bytes */
} A7R3WavHeader44;

/* Verified `FSYS_DIRECT_AREA` entry (`libInfraMediaCommon.so` @ 0xA192..0xA198) */
typedef struct A7R3FsysDirectArea {
    uint32_t phys_addr;            /* +0x00: 32-bit DDR physical address (4KB aligned) */
    uint32_t size;                 /* +0x04: Byte length (4KB sector multiple) */
} A7R3FsysDirectArea;

/* Instruction-verified 40-byte `FSYS_FREE_SPACE` output of `Fsys_GetFreeSpace(drv, out40)`
 * (`libInfraFsys.so @ 0x1ABAC`, `IFSYS_Getfreespace @ 0x1499C`, `fsysDepLog_FreeSpaceInfo @ 0x28ACC`,
 *  and `libObj.so @ 0x158764`):
 *   - Free bytes  = (uint64_t)(bytes_per_sector * sectors_per_cluster) * free_clusters
 *   - Total bytes = (uint64_t)(bytes_per_sector * sectors_per_cluster) * total_clusters */
typedef struct A7R3FsysFreeSpace {
    uint32_t total_clusters;       /* +0x00: totalCluster     */
    uint32_t free_clusters;        /* +0x04: freeCluster      */
    uint32_t free_block_clusters;  /* +0x08: freeBlockCluster */
    uint32_t bytes_per_sector;     /* +0x0C: bytePerSector    */
    uint32_t sectors_per_cluster;  /* +0x10: sectorPerCluster */
    uint32_t bytes_per_dirent;     /* +0x14: bytesPerDirEnt   */
    uint32_t reserved[4];          /* +0x18..+0x27: zeroed @ 0x1AC0E..0x1AC1E */
} A7R3FsysFreeSpace;

/* Instruction-verified `DmmAlloc` (`0x63D260C9` -> inner `0x3961D0`) 0x70-byte reply block
 * (`0x39638A..0x3963D2`, `0x7600F8..0x760122`, and `RawMemManager_MemPool @ 0x31CDC0..0x31CE28`):
 *   - +0x00: cmd_echo    (0x8001)
 *   - +0x02: status      (0x0000 on success)
 *   - +0x04: blk_handle  (DMM handle passed as r0 to DmmFree @ 0x63D2601B; != 0xFFFF)
 *   - +0x06: magic_55    (0x0055)
 *   - +0x08: num_extents (number of scatter-gather extents; must be >= 1)
 *   - +0x10: phys_addr   (Extent 0 32-bit physical base address — read @ 0x31CDEC `[sp+0x1C]`)
 *   - +0x14: byte_size   (Extent 0 contiguous byte length       — read @ 0x31CDF4 `[sp+0x20]`) */
typedef struct A7R3LiroDmmBlock {
    uint16_t cmd_echo;             /* +0x00: 0x8001 reply command echo */
    uint16_t status;               /* +0x02: 0x0000 status */
    uint16_t blk_handle;           /* +0x04: Unit handle passed to DmmFree(blk_handle, 0) */
    uint16_t magic_55;             /* +0x06: 0x0055 protocol guard */
    uint16_t num_extents;          /* +0x08: Scatter-gather extent count */
    uint16_t attr_flags;           /* +0x0A: Pool attribute flags */
    uint32_t pool_info;            /* +0x0C: Internal pool descriptor word */
    uint32_t phys_addr;            /* +0x10: Extent[0] physical base address */
    uint32_t byte_size;            /* +0x14: Extent[0] contiguous byte length */
    uint8_t  reserved[88];         /* +0x18..0x6F: Extent[1..11] & pad to exact 0x70 bytes */
} A7R3LiroDmmBlock;

/* Verified 20-byte `CamRdc0::Setup` parameter block (`0x1D07D8..0x1D07F6` -> `0x1D55E4`) */
typedef struct A7R3CamRdcSetupParam {
    uint32_t enc_type;             /* +0x00: 2 = ARW2 8-bit/px cRAW */
    uint32_t width_px;             /* +0x04: e.g. 2656 or 3680 */
    uint32_t height_lines;         /* +0x08: e.g. 1536 or 1024 */
    uint32_t reserved0;            /* +0x0C: 0 */
    uint32_t reserved1;            /* +0x10: 0 */
} A7R3CamRdcSetupParam;

/* Verified 40-byte `AifSubDma` 3D Ring Window built by `0x63CD042B` & consumed by `0x63CCF3AD` */
typedef struct A7R3AifRingWindow {
    uint32_t start_pa;             /* +0x00: ring_pa + x_off + stride * y_off */
    uint32_t line_bytes;           /* +0x04: active bytes per line (8B aligned) */
    uint32_t line_step_bytes;      /* +0x08: inter-line jump (0 when contiguous) */
    uint32_t lines_minus_1;        /* +0x0C: out_h - 1 */
    uint32_t frame_step_bytes;     /* +0x10: inter-frame jump (0 when contiguous) */
    uint32_t ring_frames_minus_1;  /* +0x14: ring_frames - 1 */
    uint32_t ring_wrap_step_bytes; /* +0x18: negative wrap jump back to slot 0! */
    uint32_t outer_repeat_minus_1; /* +0x1C: 0xFFFF infinite autonomous wrap! */
    uint32_t reserved0;            /* +0x20: 0 */
    uint32_t reserved1;            /* +0x24: 0 */
} A7R3AifRingWindow;

/* ============================================================================
 * 4. Cache-Line-Isolated SPSC Ring Control Block (128B = 2 x 64B Cache Lines)
 *    Placed at deterministic PA 0x047EC040 / VMA 0x647EC040 inside LIRO cave.
 *
 *    - Cache Line 0 (+0x00..+0x3F): Written by Producer (`LIRO` kernel / ISR)
 *    - Cache Line 1 (+0x40..+0x7F): Written by Consumer (`Linux im.elf` writer)
 *    Prevents dirty cache-line false sharing across heterogeneous ARM clusters!
 * ============================================================================ */

#define A7R3_RING_CTRL_MAGIC         0x43524157UL  /* "CRAW" */

typedef enum A7R3RecState {
    A7R3_REC_IDLE        = 0,  /* Disabled in Tab 7 menu; factory XAVC movie active */
    A7R3_REC_ARMED       = 1,  /* Enabled in Tab 7 menu; waiting for MOVIE button */
    A7R3_REC_STARTING    = 2,  /* Allocating Dmm 0x0321 & writing 4KB A7R3CRAW header */
    A7R3_REC_RUNNING     = 3,  /* CamAif 0xffff 3D DMA active; consumer flushing 8f */
    A7R3_REC_STOPPING    = 4,  /* Draining remaining ring frames & patching WAV size */
    A7R3_REC_ERROR       = 5,  /* Allocation or media error; salvaged & clean abort */
    A7R3_REC_QUARANTINED = 6   /* Fail-Closed: DMA did not settle; DMM lease held until power-off! */
} A7R3RecState;

/* Host -> LIRO command mailbox values in `ctrl.host_cmd` (Cache Line 1) */
typedef enum A7R3HostCmd {
    A7R3_CMD_NONE          = 0,
    A7R3_CMD_ARM           = 1,
    A7R3_CMD_START_REC     = 2,
    A7R3_CMD_STOP_REC      = 3,
    A7R3_CMD_DISARM        = 4,
    A7R3_CMD_STANDBY_INACT = 5  /* Physical power-switch suspend (`INACT`): stop & release DMM! */
} A7R3HostCmd;

typedef struct A7R3CrawRingCtrl {
    /* --- Cache Line 0 (+0x00..+0x3F, 64 Bytes): Producer (`LIRO`) Owned ---
     * All fields marked `volatile` so `/dev/mem` (`O_SYNC` Device/Strongly-Ordered)
     * mappings in `im.elf` ALWAYS emit single aligned 32-bit `LDR`/`STR` instructions
     * and NEVER coalesce adjacent words into `LDRD`/`STRD`/`LDM`/`STM`! */
    volatile uint32_t magic;            /* +0x00: 0x43524157 ("CRAW") */
    volatile uint32_t state;            /* +0x04: A7R3RecState */
    volatile uint32_t preset_id;        /* +0x08: A7R3CrawPresetId */
    volatile uint32_t ring_phys_base;   /* +0x0C: Uncached PA from Dmm 0x0321 (4KB aligned) */
    volatile uint32_t frame_bytes;      /* +0x10: e.g. 4,096,000 (1000*4KB VSYNC slot) */
    volatile uint32_t ring_frames;      /* +0x14: 64, 32, or 16 (after auto step-down) */
    volatile uint32_t write_seq;        /* +0x18: Updated by CurAddr poller / ISR */
    volatile uint32_t lpcm_phys_base;   /* +0x1C: CODEC A audio_lpcm_start (+0x04) */
    volatile uint32_t lpcm_ring_bytes;  /* +0x20: CODEC A audio_lpcm_size  (+0x08) */
    volatile uint32_t lpcm_write_off;   /* +0x24: Updated via AUDIO_ENC_SET_LPCM_WP */
    volatile uint32_t safe_max_frames;  /* +0x28: 3.75 GiB safe auto-stop frame ceiling */
    volatile int32_t  last_hw_err;      /* +0x2C: Last LIRO DMM/CamAif status code */
    volatile uint32_t isr_heartbeat;    /* +0x30: Monotonic poller/ISR alive counter */
    volatile uint32_t active_pool_id;   /* +0x34: Winning DmmConfig pool ID (e.g. 0x0321) */
    volatile uint32_t lpcm_start_off;   /* +0x38: Frame-0 LPCM offset | 1 (Fsys_Open A/V sync!) */
    volatile uint32_t live_sensor_wh;   /* +0x3C: Live DFECore Port 5 `(sensor_h << 16) | sensor_w` */

    /* --- Cache Line 1 (+0x40..+0x7F, 64 Bytes): Consumer (`Linux`) Owned --- */
    volatile uint32_t host_cmd;         /* +0x40: A7R3HostCmd request from Tab 7 / im.elf */
    volatile uint32_t consumer_ack_st;  /* +0x44: Consumer state mirror */
    volatile uint32_t read_seq;         /* +0x48: Incremented by ADMA2 writer consumer */
    volatile uint32_t written_frames;   /* +0x4C: Total frames committed to SD in clip */
    volatile uint32_t dropped_frames;   /* +0x50: Skipped frames if SD stalled > ring_frames */
    volatile uint32_t lpcm_read_off;    /* +0x54: Flushed to companion MOVxxxxx.WAV */
    volatile uint32_t wav_data_bytes;   /* +0x58: Total PCM bytes committed in clip */
    volatile uint32_t clip_index;       /* +0x5C: Increments MOV00001.CRW / MOV00001.WAV */
    volatile uint32_t io_error_count;   /* +0x60: SD write / Fsys error counter */
    volatile uint32_t auto_stopped_max; /* +0x64: 1 if clip hit safe 3.75 GiB ceiling */
    volatile uint32_t req_preset_id;    /* +0x68: Tab 7 requested A7R3CrawPresetId (Line 1!) */
    volatile uint32_t req_ring_frames;  /* +0x6C: Tab 7 requested ring frames (64/32/16, Line 1!) */
    volatile uint32_t live_iso;         /* +0x70: Optional live camera ISO override (0 => default) */
    volatile uint32_t live_shutter_den; /* +0x74: Optional live shutter denominator (0 => default) */
    volatile uint32_t live_wb_rg;       /* +0x78: Optional live WB `(uint16_t)g0 << 16 | (uint16_t)r` */
    volatile uint32_t live_wb_gb;       /* +0x7C: Optional live WB `(uint16_t)b  << 16 | (uint16_t)g1` */
} A7R3CrawRingCtrl;

#if defined(__STDC_VERSION__) && (__STDC_VERSION__ >= 201112L)
_Static_assert(sizeof(A7R3CrawHeaderV1)     == 4096, "A7R3CrawHeaderV1 must be 4096 bytes");
_Static_assert(_Alignof(A7R3CrawHeaderV1)   >= 4,    "A7R3CrawHeaderV1 must be >=4B aligned");
_Static_assert(offsetof(A7R3CrawHeaderV1, pitch_bytes)   == 0x50, "pitch_bytes must be at +0x50");
_Static_assert(offsetof(A7R3CrawHeaderV1, segment_index) == 0x58, "segment_index must be at +0x58");
_Static_assert(sizeof(A7R3WavHeader44)      == 44,   "A7R3WavHeader44 must be 44 bytes");
_Static_assert(_Alignof(A7R3WavHeader44)    >= 4,    "A7R3WavHeader44 must be >=4B aligned");
_Static_assert(offsetof(A7R3WavHeader44, data_bytes) == 0x28, "WAV data_bytes must be at +0x28");
_Static_assert(sizeof(A7R3FsysDirectArea)   == 8,    "A7R3FsysDirectArea must be 8 bytes");
_Static_assert(_Alignof(A7R3FsysDirectArea) >= 4,    "A7R3FsysDirectArea must be >=4B aligned");
_Static_assert(sizeof(A7R3FsysFreeSpace)    == 40,   "A7R3FsysFreeSpace must be 40 bytes");
_Static_assert(_Alignof(A7R3FsysFreeSpace)  >= 4,    "A7R3FsysFreeSpace must be >=4B aligned");
_Static_assert(offsetof(A7R3FsysFreeSpace, total_clusters)      == 0x00, "total_clusters must be at +0x00");
_Static_assert(offsetof(A7R3FsysFreeSpace, free_clusters)       == 0x04, "free_clusters must be at +0x04");
_Static_assert(offsetof(A7R3FsysFreeSpace, free_block_clusters) == 0x08, "free_block_clusters must be at +0x08");
_Static_assert(offsetof(A7R3FsysFreeSpace, bytes_per_sector)    == 0x0C, "bytes_per_sector must be at +0x0C");
_Static_assert(offsetof(A7R3FsysFreeSpace, sectors_per_cluster) == 0x10, "sectors_per_cluster must be at +0x10");
_Static_assert(offsetof(A7R3FsysFreeSpace, bytes_per_dirent)    == 0x14, "bytes_per_dirent must be at +0x14");
_Static_assert(sizeof(A7R3LiroDmmBlock)     == 112,  "A7R3LiroDmmBlock must be 0x70 bytes");
_Static_assert(_Alignof(A7R3LiroDmmBlock)   >= 4,    "A7R3LiroDmmBlock must be >=4B aligned for ARMv7 STM!");
_Static_assert(offsetof(A7R3LiroDmmBlock, blk_handle)  == 0x04, "blk_handle must be at +0x04");
_Static_assert(offsetof(A7R3LiroDmmBlock, num_extents) == 0x08, "num_extents must be at +0x08");
_Static_assert(offsetof(A7R3LiroDmmBlock, phys_addr)   == 0x10, "phys_addr must be at +0x10");
_Static_assert(offsetof(A7R3LiroDmmBlock, byte_size)   == 0x14, "byte_size must be at +0x14");
_Static_assert(sizeof(A7R3CamRdcSetupParam) == 20,   "A7R3CamRdcSetupParam must be 20 bytes");
_Static_assert(_Alignof(A7R3CamRdcSetupParam) >= 4,  "A7R3CamRdcSetupParam must be >=4B aligned");
_Static_assert(sizeof(A7R3AifRingWindow)    == 40,   "A7R3AifRingWindow must be 40 bytes");
_Static_assert(_Alignof(A7R3AifRingWindow)  >= 4,    "A7R3AifRingWindow must be >=4B aligned for ARMv7 LDMIA!");
_Static_assert(sizeof(A7R3CrawRingCtrl)     == 128,  "A7R3CrawRingCtrl must be 128 bytes (2x64B)");
_Static_assert(_Alignof(A7R3CrawRingCtrl)   >= 4,    "A7R3CrawRingCtrl must be >=4B aligned");
_Static_assert(offsetof(A7R3CrawRingCtrl, host_cmd) == 64,
               "Consumer fields must start on second 64-byte cache line (+0x40)");
#endif

#ifdef __cplusplus
}
#endif

#endif /* A7R3_CRAW_PROTOCOL_H */
