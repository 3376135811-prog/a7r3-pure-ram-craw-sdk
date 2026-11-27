# Sony-A7R3-RAW-Video
### Pure-RAM `2.6K 12-bit RAW` Video + `48 kHz WAV` Sync Architecture & Clean-Room SDK for Sony α7R III (`ILCE-7RM3 v3.10`)

**[中文完整文档 -> README.md](README.md)** · **[Disclaimer / 免责声明 -> DISCLAIMER.md](DISCLAIMER.md)**

> [!CAUTION]
> **Verification Boundary & Hardware Risk Notice**: All code in this repository has been verified in **offline host simulations (`Test 1..33`, ASan/UBSan/TSan), bare-metal ARMv7 ELF/ABI audits, and native QEMU ARMv7 Linux (`armv7l`, GCC 14.2.0)** tests (`stage2_shm_loopback` and `offline_tab7_host`), and **has NOT yet been tested on physical Sony ILCE-7RM3 hardware**. This repository contains **zero** jailbreak exploits, Service Mode bypasses, `ptrace` injectors, or Sony firmware assets. Never perform first-time bring-up on a production camera — read **[DISCLAIMER.md](DISCLAIMER.md)** first.

> **Gen-2 Overview**:
> Following our Phase-1 proof that BIONZ X ("Astra") real-time video scalers (`RCH`/`RCV`) physically lack 10-bit DCE silicon, this standalone Gen-2 repository delivers the **Clean-Room Pure-RAM `2.6K 12-bit cRAW` + `48 kHz WAV` synchronous recording architecture, C11 core & `v3.10` HAL adapters (`include/a7r3_craw_protocol.h`), QEMU ARMv7 verification harness, Virtual Camera Studio, and `100+ fps` batch CinemaDNG SDK**:
> - **Pure-RAM Design & Explicit Unverified Boundaries**: Designed to touch **zero NAND partitions (`/dev/nflasha*`)** and **zero `.text` instructions** (writable `.got`/`vtable` pointers and volatile `/tmp_bt` RAM only). Physical memory ownership for `PA 0x047EC000`, platform `LIRO` loader interface, hardware cache maintenance, sustained DMA throughput, and long-take A/V drift remain to be validated on a **spare `ILCE-7RM3 v3.10` unit** before any daily-driver use.
> - **Desktop Experience & QEMU ARMv7 Loopback Ready Today**: Launch the interactive browser-based Virtual Camera Studio with your own `.ARW` photos, batch-unpack multi-segment clips to `.cinemadng`, or boot Alpine ARMv7 Linux under QEMU on macOS to verify the dual-process Stage 2 protocol loopback and `dlopen` Tab 7 **Page 3** teardown sequence.

---

## How Gen-2 (`Sony-A7R3-RAW-Video`) Differs from Flash Mods & Phase-1 Research

| Dimension | NAND Flash Patching (`av-cam.bin`) | Phase-1 Archive (`v1 Research`) | 🔥 Gen-2 (`Sony-A7R3-RAW-Video`) |
| :--- | :--- | :--- | :--- |
| **Safety & Reversibility** | Flashes `/dev/nflasha3`; collides with `WBI` hibernation (`warm.mode=2`) | Static feasibility notes only | **100% Pure-RAM + Zero-`.text`-Patch** (`.got` & `vtable` only); power-cycle resets |
| **Cross-Core Architecture** | Assumed isolated external RTOS chip | Kernel modules unanalyzed | **Proved `/kmod/liro.ko` (`Linux ITRON`) runs in the same ARMv7 SMP coherence domain** + `875.7 KiB` free cave |
| **SD Write Throughput** | Linux userland (non-NEON Cortex-A5 + slow IPC) bottlenecks far below 98 MB/s | Located `FileWriteDirect` symbol | **Lock-free SPSC in `LIRO` (`64` ring / `8` batch)**: `64 % 8 == 0` guarantees **zero wrap-split DMA writes** |
| **Synchronous Audio** | Silent RAW frames | Unmapped | **Taps `CODEC A` `48 kHz 16-bit 2ch` LPCM (`192 KB/s`) -> `MOV00001.WAV`**, auto-married in `.cinemadng` |
| **Developer SDK** | Scattered disassembly notes | 7 early reports + video-only unpacker | **Clean-Room C11 ABI (`include/a7r3_craw_protocol.h`) + `100+ fps` WAV+CinemaDNG tool + all 8 reports** |

---

## Five Core Gen-2 Architectural Breakthroughs

1. **Single-Kernel SMP `LIRO` (`liro.ko`) & Exact Physical Map ([Report 07](docs/07-R3-3.10-Linux-LIRO-IPC-Memory-Bridge.md))**:
   - `AV-CAM.BIN` executes as bound Linux `kernel_thread`s (`kliro_%d`) under `/kmod/liro.ko` (`Linux 3.0.27 SMP`), sharing SCU + `cache_l2x0` with `im.elf` (`PA = VMA - 0x60000000`).
   - Exact `"ORIL"` & `kemco.txt` audit proves **`875.7 KiB` of unused reserved RAM at `PA 0x047eb104 – 0x048c5ffc`**, backed by `632 MiB` DDR0 (`:uc` @ `0x18800000`) and up to `1 GiB` DDR1 (`:uc` @ `0x80000000`) managed by `/kmod/dmm.ko`.
2. **Zero-`.text`-Patch & Zero-IRQ Start/Stop Control ([Report 08](docs/08-R3-3.10-Sequence-Movie-and-WAV-Sync-Closure.md) & [09](docs/09-R3-3.10-Target-HAL-ABI-and-Linker-Closure.md))**:
   - Maps `DFECore::CamAif` (`vtable @ VMA 0x64691fd0`: `+0x00 = 0x63cd0371` starts autonomous `0xffff`-loop 3D DMA; `+0x04 = 0x63cd031f` masks trigger; `+0x08 = 0x63cd02af` waits sub-DMA idle), polls hardware `AifSubDma::GetCurAddr` (`0x63ccf4ab`) lock-free with zero CPU interrupt hooks, and enforces a read-only `ILCE-7RM3 v3.10` preflight fuse before touching any state.
3. **Zero-Split Lock-Free SPSC Ring & Crash-Resilient `A7R3CRAW` Container ([Report 06](docs/06-R3-3.10-2.6K-cRAW-Pipeline-Blueprint.md) & [08](docs/08-R3-3.10-Sequence-Movie-and-WAV-Sync-Closure.md))**:
   - Each `2656 × 1536` `encType=2` frame is **`4,079,616 B` (`996 × 4096 B`)**. With a 64-frame ring (`249 MiB`) and 8-frame (`31.125 MiB`) `FileWriteDirect` (`0x639149c8`) batches, `64 % 8 == 0` ensures every write starts on `{0, 8, ..., 56}` with **zero ring-boundary wrap splits**, while the `4096 B` `A7R3CRAW` header preserves recoverability even on abrupt power loss.
4. **Frame-Exact `48 kHz 16-bit 2ch .WAV` Audio Tap ([Report 08](docs/08-R3-3.10-Sequence-Movie-and-WAV-Sync-Closure.md))**:
   - `CODEC A` (`0x63679a50`) exposes interleaved stereo `48 kHz` LPCM (`192,000 B/s`) at `[start_param + 0x04]` (`audio_lpcm_start`), flushed alongside video into `MOV00001.WAV` and auto-bundled into `.cinemadng`.
5. **Bonus Silicon Finding — `8-bit 4:2:2` (`Profile 122`) Exists in Hardware**:
   - Auditing `Imola`'s 90-row H.264 table (`VMA 0x63e24ed0`) proves that while 10-bit is absent in silicon and 4K60p exceeds H.264 `Level 5.1` (`249 MP/s`), **`8-bit 4:2:2` (`Profile = 122`) IS natively supported in silicon** (gated in software at `CODEC V`), offering a lightweight companion track alongside `2.6K 24p/60p` and `3.7K` 12-bit cRAW!

---

## Quick Start: Test `100+ fps` CinemaDNG + `48 kHz WAV` Auto-Sync in DaVinci Resolve

Zero external Python packages required (`clang`/`gcc -O3` compiles the native C ARW2 decoder on the fly):

```bash
# 🔥 Interactive Web UI: Launch the 1:1 Sony α7R III Virtual Camera Studio (http://127.0.0.1:8773)
#    (Drag & drop any Sony .ARW photo for live EVF, 64-slot DMA ring X-ray, SD throttle & 1-click CinemaDNG!)
python3 tools/a7r3_virtual_camera_studio.py

# 1A. Build freestanding ARMv7 binaries, host HIL (Tests 1..33), dual-process Stage 2 SHM loopback & offline dlopen host
make all test
./build/hil_camera_bench \
  --donor-arw /path/to/DSC00001.ARW \
  --out-dir ./hil_out --frames 24

# 1B. Boot real 32-bit Alpine ARMv7 Linux (`armv7l`, GCC 14.2) under QEMU and run Stage 2 + dlopen host tests
make qemu-arm-test

# 2. Inspect a clip directory or unpack MOV00001.CRW + .C01..C99 + MOV00001.WAV into CinemaDNG (~100+ fps)
python3 tools/a7r3_26k_craw_unpacker.py inspect --input ./hil_out
python3 tools/a7r3_26k_craw_unpacker.py unpack \
  --input ./hil_out/MOV00001.CRW \
  --output-dir ./MOV00001.cinemadng
python3 tools/a7r3_26k_craw_unpacker.py batch --input ./hil_out --output-root ./cinemadng_out
```

Drag the **`MOV00001.cinemadng` folder** straight into DaVinci Resolve's Media Pool — Resolve automatically marries the stereo `.wav` track with full Camera RAW controls (`ColorMatrix1/2`, `AsShotNeutral`, `BlackLevel = 512`, `WhiteLevel = 16383`).

---

## Repository Structure

- **[`tools/a7r3_virtual_camera_studio.py`](tools/a7r3_virtual_camera_studio.py), [`tools/studio_ui.html`](tools/studio_ui.html) & [`src/a7r3_studio_bridge.c`](src/a7r3_studio_bridge.c)** — Interactive 1:1 Sony α7R III Virtual Camera Studio with real-time `.ARW` Bayer demosaic EVF, Tab 7 menu, live 64-slot `DDR1` ring-buffer X-ray, virtual SD speed throttle, and 1-click CinemaDNG export.
- **[`src/a7r3_craw_recorder.c`](src/a7r3_craw_recorder.c) & [`include/a7r3_craw_recorder.h`](include/a7r3_craw_recorder.h)** — Freestanding C11 (`-ffreestanding -fno-builtin`, zero libc and zero `libgcc` dependencies) in-camera recorder state machine, HAL (`A7R3PlatformOps`), and Tab 7 menu controller API.
- **[`src/a7r3_platform_r3_v310.c`](src/a7r3_platform_r3_v310.c), [`include/a7r3_platform_r3_v310.h`](include/a7r3_platform_r3_v310.h) & [`linker/a7r3_liro_cave.ld`](linker/a7r3_liro_cave.ld)** — Instruction-verified `ILCE-7RM3 v3.10` Split-OS hardware adapter isolating the `LIRO` kernel producer (`a7r3_liro_producer_tick`, read-only `v3.10` preflight fuse, non-blocking `TMO_POL=0` `DmmAlloc` across `240 MiB` `0x0321`/`0x02BC` `:uc` pools, 64->32->16f auto step-down, Fail-Closed `QUARANTINED` DMA stop witness, `INACT` standby reset, and L1+PL310 cache sync) from the `im.elf` userland consumer (dynamic `'A:'..'Z:'` `Fsys_GetDriveLetter` lookup + strict `8.3` `MOVxxxxx.CRW` zero-copy physical ADMA2 writes + `/tmp` NAND flash guard), page-aligned at `VMA 0x647EC000` (`PA 0x047EC000`, `RingCtrl @ PA 0x047EC040`).
- **[`src/a7r3_tab7_addon.c`](src/a7r3_tab7_addon.c), [`include/a7r3_tab7_addon.h`](include/a7r3_tab7_addon.h), [`tools/build_camera_artifacts.py`](tools/build_camera_artifacts.py) & [`tools/verify_v310_firmware.py`](tools/verify_v310_firmware.py)** — Clean-Room `im.elf` worker, dedicated Tab 7 **Page 3** (`A7R3_TAB7_CRAW_PAGE_INDEX = 3`, `proc_id 0x7F07..0x7F0A` `A7R3Tab7ItemSpec`, preserving existing Page 2 items for single-`.so` merges), `Stage 0–Stage 3` hardware bring-up self-tests, target-pointer-fused `ProcMsgSendYcPin::Execute` (`0x6467B0D8 -> 0x63BFE933`) zero-`.text` hook, standalone deterministic ARMv7 ELF32 linker (`a7r3_liro_cave_v310.bin` 36,296 B, `a7r3_craw_tab7_ram.so` 59,116 B with 94 exports, `DT_RELCOUNT == 0`, zero `TEXTREL`), and read-only `ILCE-7RM3 v3.10` firmware cross-verifier.
- **[`tests/hil_camera_bench.c`](tests/hil_camera_bench.c), [`tests/stage2_shm_loopback.c`](tests/stage2_shm_loopback.c), [`tests/offline_tab7_host.c`](tests/offline_tab7_host.c), [`tools/run_qemu_arm_tests.py`](tools/run_qemu_arm_tests.py) & [`Makefile`](Makefile)** — Offline + ARMv7 Linux verification suite: Host HIL `Test 1..33`, dual-process shared-memory Stage 2 protocol loopback (5 scenarios incl. stale rejection, bad length, peer exit timeout-to-IDLE, and dup-start idempotency), offline `dlopen` Page 3 host with no-`dlclose()` teardown check, and automated **QEMU ARMv7 Linux (`armv7l`, GCC 14.2.0)** runner.
- **[`include/a7r3_craw_protocol.h`](include/a7r3_craw_protocol.h)** — Clean-Room C11 hardware addresses, `A7R3CrawHeaderV1` (4096B), `A7R3WavHeader44` (44B), `A7R3FsysDirectArea`, and lock-free `A7R3CrawRingCtrl` ABI (`_Static_assert` verified).
- **[`tools/a7r3_26k_craw_unpacker.py`](tools/a7r3_26k_craw_unpacker.py)** — Cross-platform C-accelerated `A7R3CRAW` simulator, SD card `inspect` scanner, and resumable `batch` CinemaDNG + WAV unpacker (supports `.C01..C99` spanning & abrupt power-loss WAV salvage, `100+ fps` on Apple Silicon).
- **Gen-2 Architecture Blueprints**: [`docs/06`](docs/06-R3-3.10-2.6K-cRAW-Pipeline-Blueprint.md) (2.6K cRAW & 3D Ring DMA), [`docs/07`](docs/07-R3-3.10-Linux-LIRO-IPC-Memory-Bridge.md) (`LIRO` SMP Kernel & Memory Map), [`docs/08`](docs/08-R3-3.10-Sequence-Movie-and-WAV-Sync-Closure.md) (`Sequence_Movie` `.got`, `CamAif` Vtable & 48kHz WAV Sync), [`docs/09`](docs/09-R3-3.10-Target-HAL-ABI-and-Linker-Closure.md) (Target AAPCS Signatures, `libInfraFsys.so` `/dev/mmca` ADMA2 Direct Write & Linker Closure).
- **Phase-1 Silicon Audit Archive**: [`docs/01`](docs/01-R3-3.10-REC-0x36-closure.md) through [`docs/05`](docs/05-R3-3.10-Bonobo-DFE-and-RCCT-10bit-DCE.md) (Full instruction-level proof of BIONZ X 8-bit video scaler limits).

---

## Legal, Safety & Verification Notice

100% Clean-Room documentation and original MIT-licensed code ([LICENSE](LICENSE)) — **zero proprietary Sony firmware binaries, keys, Service Mode bypasses, `ptrace` injectors, or non-MIT third-party code**. Verified offline via Host HIL (`Test 1..33`, ASan/UBSan/TSan) and native QEMU ARMv7 Linux (`armv7l`) tests; **not yet verified on physical `ILCE-7RM3` hardware**. Read **[DISCLAIMER.md](DISCLAIMER.md)** before any real-camera experimentation.
