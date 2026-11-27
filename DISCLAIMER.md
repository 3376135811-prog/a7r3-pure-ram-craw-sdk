# 免责声明与安全合规说明 / Disclaimer & Safety Notice

> [!CAUTION]
> **使用前必读 / READ CAREFULLY BEFORE ANY REAL-HARDWARE TESTING**

---

## 中文声明

1. **实验性质与当前验证边界**
   - 本仓库所有代码、逆向分析、协议头与构建脚本目前**仅在主机仿真环境与虚拟化环境中完成验证**，包括：
     - macOS / Linux 主机 C11 硬件在环（HIL）仿真自检（`Test 1..33`，含 ASan / UBSan / TSan）；
     - 裸机 ARMv7 Thumb-2 编译检查、`a7r3_liro_cave_v310.bin` 与 `a7r3_craw_tab7_ram.so` ELF/ABI 审计；
     - 在 **macOS 与 QEMU ARMv7 Linux（`armv7l` / GCC 14.2.0）** 上原生验证的双进程共享内存 Stage 2 协议环回与离线 `dlopen` 动态库宿主模拟；
     - 电脑端虚拟相机工作台及 SD 卡无损批量解包成 CinemaDNG 工具。
   - 本项目**尚未在物理索尼 α7R III（ILCE-7RM3）真机上完成实机联调与长时间录制验证**。

2. **硬件风险与免责**
   - 尽管整体架构严格遵循 **100% 纯内存（Pure-RAM `/tmp_bt`）、零 Flash / NAND 写入、零 `.text` 代码段修改** 设计原则，但任何在相机硬件或底层内核上运行未验证代码的行为，仍可能因固件版本差异（非 `ILCE-7RM3 v3.10`）、内存映射冲突、异常断电、缓存一致性异常或操作失误而导致**相机死机、永久变砖、硬件损坏、拍摄数据丢失或官方保修失效**。
   - **切勿在日常主力机上进行首次真机写入测试。** 任何实机测试都应先在**同型号同固件（ILCE-7RM3 v3.10）备用测试机**上完成以下前置确认：恢复路径（拔电池/关机恢复原厂开机、菜单与原厂录制）实测、LIRO 物理内存归属与平台加载接口核实、真实缓存维护及长录稳定性测试。
   - 本软件按“原样”（AS IS）依据 [MIT License](LICENSE) 提供，不作任何明示或暗示的担保。使用、修改或测试本项目所产生的一切风险与损失均由使用者自行承担，作者与贡献者不承担任何责任。

3. **Clean-Room 开源合规声明**
   - 本仓库仅包含原创 Clean-Room C11/Python 代码、硬件协议头文件、仿真测试平台及个人逆向研究笔记。
   - 本仓库**不包含**任何受索尼版权保护的固件二进制文件、加密密钥、服务模式（Service Mode）绕过工具、越狱漏洞利用代码或 `ptrace` 进程注入工具。

---

## English Notice

1. **Experimental Status & Current Verification Boundary**
   - All code, reverse-engineering notes, protocol headers, and build tools in this repository have **only been verified in offline host simulators and virtualized environments** to date, including:
     - Host C11 Hardware-in-the-Loop (HIL) self-tests (`Test 1..33`, including ASan / UBSan / TSan);
     - Freestanding ARMv7 Thumb-2 build & ELF/ABI audits of `a7r3_liro_cave_v310.bin` and `a7r3_craw_tab7_ram.so`;
     - Dual-process POSIX shared-memory Stage 2 loopback (`tests/stage2_shm_loopback.c`) and offline `dlopen` Tab 7 Page 3 host simulation (`tests/offline_tab7_host.c`) compiled and executed natively on both **macOS and QEMU ARMv7 Linux (`armv7l`, GCC 14.2.0)**;
     - Desktop Virtual Camera Studio and batch `.cinemadng` unpacker (`tools/a7r3_26k_craw_unpacker.py`).
   - This project has **NOT yet been verified on physical Sony ILCE-7RM3 hardware**.

2. **Hardware Risk & No Warranty**
   - Although designed strictly for **100% Pure-RAM (`/tmp_bt`), zero flash/NAND writes, and zero `.text` patches**, executing unverified low-level code on camera hardware still carries real risk of **system hangs, permanent bricking, hardware damage, data loss, or voiding manufacturer warranty** due to firmware mismatches (non-`v3.10`), memory ownership conflicts, unexpected power loss, or cache-coherency errors.
   - **NEVER perform first-time bring-up or memory-write tests on a production/daily-driver camera.** Any future hardware bring-up must use a dedicated **spare `ILCE-7RM3 v3.10` body** only after validating recovery paths, confirming actual `LIRO` physical memory ownership and platform loader interfaces, verifying hardware cache maintenance, and stress-testing sustained sensor DMA and A/V clock drift.
   - THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, UNDER THE [MIT LICENSE](LICENSE). YOU ASSUME ALL RISK FOR ANY USE OR TESTING.

3. **Clean-Room MIT Compliance**
   - This repository contains **zero** proprietary Sony firmware binaries, keys, Service Mode bypasses, jailbreak exploits, or `ptrace` injection tools.
