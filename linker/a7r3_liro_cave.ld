/*
 * a7r3_liro_cave.ld — Deterministic Page-Aligned Pure-RAM Linker Script (ILCE-7RM3 v3.10)
 *
 * Places the freestanding C11 recorder engine + R3 v3.10 Split-OS HAL inside the
 * verified unused tail of the `LIRO` (`av-cam.bin`) kernel reservation:
 *   - `av-cam.bin` `.bss` tail      : VMA 0x647EB100 (PA 0x047EB100)
 *   - Page-aligned Cave Start       : VMA 0x647EC000 (PA 0x047EC000) -> 64B `A7R3CaveResidentHeader`
 *   - Shared `A7R3CrawRingCtrl`     : VMA 0x647EC040 (PA 0x047EC040) -> 128B (2x64B cache lines)
 *   - 4KB-aligned Recorder Instance : VMA 0x647ED000 (PA 0x047ED000)
 *   - Reservation upper limit       : VMA 0x648C5FFC (PA 0x048C5FFC, 872.0 KiB budget)
 */

OUTPUT_FORMAT("elf32-littlearm")
OUTPUT_ARCH(arm)
ENTRY(a7r3_r3v310_cave_boot_init)

MEMORY
{
    LIRO_CAVE (rwx) : ORIGIN = 0x647EC000, LENGTH = 0x000D9FFC
}

SECTIONS
{
    . = ORIGIN(LIRO_CAVE);

    /* 64-byte header @ VMA 0x647EC000 (PA 0x047EC000) */
    .a7r3_header ALIGN(64) :
    {
        KEEP(*(.a7r3_header))
    } > LIRO_CAVE

    /* 128-byte cache-line-isolated SPSC control block @ VMA 0x647EC040 (PA 0x047EC040) */
    .a7r3_ring_ctrl ALIGN(64) :
    {
        KEEP(*(.a7r3_ring_ctrl))
    } > LIRO_CAVE

    /* 4096-byte aligned state instances @ VMA 0x647ED000 */
    .a7r3_state ALIGN(4096) :
    {
        KEEP(*(.a7r3_state))
    } > LIRO_CAVE

    .text ALIGN(16) :
    {
        *(.text .text.*)
    } > LIRO_CAVE

    .rodata ALIGN(16) :
    {
        *(.rodata .rodata.*)
    } > LIRO_CAVE

    .data ALIGN(16) :
    {
        *(.data .data.*)
    } > LIRO_CAVE

    .bss ALIGN(4096) :
    {
        *(.bss .bss.* COMMON)
    } > LIRO_CAVE

    /DISCARD/ :
    {
        *(.ARM.exidx* .ARM.extab* .ARM.attributes* .llvm_addrsig* .comment .note*)
    }
}

ASSERT(ADDR(.a7r3_header)    == 0x647EC000, "ERROR: .a7r3_header drifted from VMA 0x647EC000!")
ASSERT(ADDR(.a7r3_ring_ctrl) == 0x647EC040, "ERROR: .a7r3_ring_ctrl drifted from VMA 0x647EC040!")
ASSERT(. <= 0x648C5FFC, "ERROR: Resident cRAW module exceeds LIRO 872.0 KiB RAM cave!")
