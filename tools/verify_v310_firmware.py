#!/usr/bin/env python3
"""
Clean-Room Read-Only Cross-Verifier Against Decoded ILCE-7RM3 v3.10 Firmware
============================================================================
Audits our compiled Pure-RAM camera artifacts (`build/a7r3_liro_cave_v310.bin`
and `build/a7r3_craw_tab7_ram.so`) and every hardware VMA / `dlsym` symbol in
`include/a7r3_craw_protocol.h` & `include/a7r3_tab7_addon.h` against a locally
decoded Sony `ILCE-7RM3 v3.10` firmware directory (`nflasha3.img` + `libObj.so`)
in strictly READ-ONLY mode.

- Contains ZERO copyrighted firmware bytes (only structural & symbol assertions).
- If `--allow-skip` is passed and no decoded firmware directory is present on the
  machine (e.g., CI or fresh clone), still audits the compiled `build/` artifacts
  and exits 0 with `[SKIP]` for the external firmware image checks.

License: MIT License (100% Clean-Room)
"""

from __future__ import annotations

import argparse
import os
import struct
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
BUILD_DIR = REPO_ROOT / "build"

ET_DYN = 3
EM_ARM = 40
PT_LOAD = 1
PT_DYNAMIC = 2
SHT_DYNSYM = 11

DT_NULL = 0
DT_NEEDED = 1
DT_PLTRELSZ = 2
DT_HASH = 4
DT_STRTAB = 5
DT_SYMTAB = 6
DT_STRSZ = 10
DT_SYMENT = 11
DT_REL = 17
DT_RELSZ = 18
DT_RELENT = 19
DT_PLTREL = 20
DT_TEXTREL = 22
DT_JMPREL = 23
DT_BIND_NOW = 24
DT_INIT_ARRAY = 25
DT_INIT_ARRAYSZ = 27
DT_RELCOUNT = 0x6FFFFFFA


def _read_cstr(blob: bytes, off: int) -> str:
    end = blob.find(b"\x00", off)
    return blob[off : (end if end >= 0 else len(blob))].decode("utf-8", errors="replace")


def parse_elf32_dynamic_info(elf_bytes: bytes) -> dict[str, object]:
    if len(elf_bytes) < 52 or elf_bytes[:4] != b"\x7fELF" or elf_bytes[4] != 1 or elf_bytes[5] != 1:
        raise ValueError("Not a valid 32-bit little-endian ELF binary")

    e_type, e_machine, _ev, _ee, e_phoff, e_shoff, e_flags, _ehs, e_phentsize, e_phnum, e_shentsize, e_shnum, _eshstr = (
        struct.unpack_from("<HHIIIIIHHHHHH", elf_bytes, 16)
    )
    assert e_machine == EM_ARM, f"Expected EM_ARM (40), got {e_machine}"

    loads: list[tuple[int, int, int, int, int, int]] = []
    dyn_off, dyn_sz = 0, 0
    for i in range(e_phnum):
        p_type, p_offset, p_vaddr, _paddr, p_filesz, p_memsz, p_flags, p_align = struct.unpack_from(
            "<8I", elf_bytes, e_phoff + i * e_phentsize
        )
        if p_type == PT_LOAD:
            loads.append((p_offset, p_vaddr, p_filesz, p_memsz, p_flags, p_align))
        elif p_type == PT_DYNAMIC:
            dyn_off, dyn_sz = p_offset, p_filesz

    def vma_to_foff(vma: int) -> int:
        for foff, vaddr, filesz, _memsz, _fl, _al in loads:
            if vaddr <= vma < vaddr + filesz:
                return foff + (vma - vaddr)
        raise ValueError(f"VMA {hex(vma)} not mapped in PT_LOAD")

    dyn_tags: list[tuple[int, int]] = []
    for pos in range(dyn_off, dyn_off + dyn_sz - 7, 8):
        d_tag, d_val = struct.unpack_from("<II", elf_bytes, pos)
        if d_tag == DT_NULL:
            break
        dyn_tags.append((d_tag, d_val))

    tag_map = {t: v for t, v in dyn_tags if t != DT_NEEDED}
    strtab_foff = vma_to_foff(tag_map[DT_STRTAB])
    dynstr = elf_bytes[strtab_foff : strtab_foff + tag_map[DT_STRSZ]]
    needed = [_read_cstr(dynstr, v) for t, v in dyn_tags if t == DT_NEEDED]

    # Collect `.dynsym` symbol names (via SHT_DYNSYM if present, else bounded by strtab)
    dynsym_foff = vma_to_foff(tag_map[DT_SYMTAB])
    dynsym_bytes_len = 0
    if e_shoff and e_shnum:
        for i in range(e_shnum):
            sh = struct.unpack_from("<10I", elf_bytes, e_shoff + i * e_shentsize)
            if sh[1] == SHT_DYNSYM:
                dynsym_foff, dynsym_bytes_len = sh[4], sh[5]
                break
    if dynsym_bytes_len == 0 and strtab_foff > dynsym_foff:
        dynsym_bytes_len = strtab_foff - dynsym_foff

    defined_syms: dict[str, int] = {}
    all_syms: set[str] = set()
    for pos in range(dynsym_foff, dynsym_foff + dynsym_bytes_len - 15, 16):
        st_name, st_value, _sz, _info, _other, st_shndx = struct.unpack_from("<IIIBBH", elf_bytes, pos)
        if st_name == 0:
            continue
        nm = _read_cstr(dynstr, st_name)
        all_syms.add(nm)
        if st_shndx != 0:
            defined_syms[nm] = st_value

    return {
        "e_type": e_type,
        "e_flags": e_flags,
        "loads": loads,
        "dyn_tags": dyn_tags,
        "tag_map": tag_map,
        "needed": needed,
        "defined_syms": defined_syms,
        "all_syms": all_syms,
        "vma_to_foff": vma_to_foff,
    }


def verify_built_artifacts(build_dir: Path) -> None:
    cave_bin_path = build_dir / "a7r3_liro_cave_v310.bin"
    so_path = build_dir / "a7r3_craw_tab7_ram.so"
    if not cave_bin_path.is_file() or not so_path.is_file():
        raise FileNotFoundError(
            f"Missing built camera artifacts in {build_dir}. Run `make camera-artifacts` first!"
        )

    # 1. Audit `a7r3_liro_cave_v310.bin`
    cave_raw = cave_bin_path.read_bytes()
    max_cave_bytes = 0x648C5FFC - 0x647EC000
    assert 0x1000 < len(cave_raw) <= max_cave_bytes, f"Invalid cave .bin size: {len(cave_raw)}"

    (
        magic,
        abi_ver,
        cave_base,
        ring_pa,
        ring_vma,
        isr_vma,
        tick_vma,
        hook_vma,
        boot_def_vma,
        def_slot_vma,
        def_orig_vma,
    ) = struct.unpack_from("<8s10I", cave_raw, 0)
    assert magic == b"A7R3MOD2" and abi_ver == 2, f"Bad cave header magic: {magic!r} v{abi_ver}"
    assert cave_base == 0x647EC000 and ring_pa == 0x047EC040 and ring_vma == 0x647EC040
    assert def_slot_vma == 0x6467B0D8 and def_orig_vma == 0x63BFE933
    assert cave_raw[0x40:0xC0] == b"\x00" * 128, (
        "RingCtrl (+0x40..+0xBF) in cave .bin must be clean zero at boot!"
    )
    for nm, fn_vma in (
        ("isr_irq0f_vma", isr_vma),
        ("tick_entry_vma", tick_vma),
        ("hook_wrapper_vma", hook_vma),
        ("boot_default_vma", boot_def_vma),
    ):
        assert (fn_vma & 1) == 1, f"{nm} ({hex(fn_vma)}) missing Thumb bit 0!"
        off = (fn_vma & ~1) - 0x647EC000
        assert 0x1000 <= off < len(cave_raw), f"{nm} ({hex(fn_vma)}) outside cave image!"

    # Verify naked ARMv7 Thumb-2 hook trampoline preserves 8B stack (`push {r0-r4,lr}` = 0xB51F) & tail-calls `bx r12` (0x4760)!
    hook_off = (hook_vma & ~1) - 0x647EC000
    hook_hws = struct.unpack_from("<14H", cave_raw, hook_off)
    assert hook_hws[0] == 0xB51F and 0x4760 in hook_hws, (
        f"Unexpected hook trampoline opcodes at {hex(hook_vma)}: {[hex(x) for x in hook_hws]}"
    )

    # 2. Audit `a7r3_craw_tab7_ram.so`
    so_raw = so_path.read_bytes()
    info = parse_elf32_dynamic_info(so_raw)
    assert info["e_type"] == ET_DYN
    loads = info["loads"]
    assert len(loads) == 2, f"Expected 2 PT_LOAD segments, got {len(loads)}"
    for foff, vaddr, _fsz, _msz, _fl, align in loads:
        assert align == 0x8000, f"Expected 32KB (0x8000) PT_LOAD align, got {hex(align)}"
        assert (foff % 0x8000) == (vaddr % 0x8000), f"Broken PT_LOAD congruence: foff={hex(foff)} vaddr={hex(vaddr)}"

    tmap = info["tag_map"]
    assert DT_RELCOUNT not in tmap, "FATAL: DT_RELCOUNT present in .so (crashes glibc 2.11.2 ld.so)!"
    assert DT_TEXTREL not in tmap, "FATAL: DT_TEXTREL present in .so!"
    assert DT_BIND_NOW in tmap, "Expected DT_BIND_NOW in .so for RTLD_NOW readiness!"
    assert tmap.get(DT_SYMENT) == 16 and tmap.get(DT_RELENT) == 8, "Unexpected DT_SYMENT/DT_RELENT in .so!"
    if DT_JMPREL in tmap:
        assert tmap.get(DT_PLTREL) == DT_REL, "Expected DT_PLTREL == DT_REL in .so!"
    assert tmap[DT_REL] + tmap[DT_RELSZ] == tmap[DT_JMPREL], (
        "FATAL: .rel.dyn and .rel.plt must be strictly contiguous for glibc 2.11.2 RTLD_NOW!"
    )
    assert tmap[DT_INIT_ARRAYSZ] == 4, "Expected 1 constructor in .init_array"
    init_foff = info["vma_to_foff"](tmap[DT_INIT_ARRAY])
    ctor_vma = struct.unpack_from("<I", so_raw, init_foff)[0]
    assert (ctor_vma & 1) == 1 and 0 < (ctor_vma & ~1) < loads[0][2], "Invalid Thumb constructor in .init_array"

    required_exports = [
        "a7r3_craw_addon_instance",
        "a7r3_craw_addon_boot_singleton",
        "a7r3_craw_addon_shutdown_singleton",
        "a7r3_craw_addon_tab7_owns",
        "a7r3_craw_addon_tab7_get",
        "a7r3_craw_addon_tab7_set",
        "a7r3_craw_addon_tab7_cycle",
        "a7r3_craw_addon_tab7_gray",
        "a7r3_craw_addon_tab7_label",
        "a7r3_craw_addon_tab7_value_label",
        "a7r3_craw_addon_tab7_item_spec",
        "a7r3_craw_addon_sony_cmn_root",
        "a7r3_craw_addon_on_rec_key",
        "a7r3_craw_addon_on_standby",
        "a7r3_craw_addon_run_stage0",
        "a7r3_craw_addon_run_stage1",
        "a7r3_craw_addon_run_stage3",
    ]
    defs = info["defined_syms"]
    for exp in required_exports:
        assert exp in defs and (defs[exp] & 1) == 1, f"Missing or non-Thumb export '{exp}' in .so!"

    # Verify SysV DT_HASH chain resolves EVERY exported symbol (exact glibc 2.11.2 dl-lookup.c check!)
    def sysv_hash(nm_b: bytes) -> int:
        h = 0
        for b in nm_b:
            h = ((h << 4) + b) & 0xFFFFFFFF
            g = h & 0xF0000000
            if g:
                h ^= g >> 24
            h &= ~g & 0xFFFFFFFF
        return h

    v2f = info["vma_to_foff"]
    h_off = v2f(tmap[DT_HASH])
    nbucket, nchain = struct.unpack_from("<II", so_raw, h_off)
    buckets = struct.unpack_from(f"<{nbucket}I", so_raw, h_off + 8)
    chains = struct.unpack_from(f"<{nchain}I", so_raw, h_off + 8 + 4 * nbucket)
    dynsym_foff = v2f(tmap[DT_SYMTAB])
    dynstr_foff = v2f(tmap[DT_STRTAB])
    dynstr_b = so_raw[dynstr_foff : dynstr_foff + tmap[DT_STRSZ]]
    for exp_nm, exp_vma in defs.items():
        idx = buckets[sysv_hash(exp_nm.encode("utf-8")) % nbucket]
        found = False
        steps = 0
        while idx != 0 and steps <= nchain:
            steps += 1
            st_nm, st_val = struct.unpack_from("<II", so_raw, dynsym_foff + idx * 16)
            if _read_cstr(dynstr_b, st_nm) == exp_nm:
                assert st_val == exp_vma
                found = True
                break
            idx = chains[idx]
        assert found, f"SysV DT_HASH failed to resolve '{exp_nm}'!"

    # Verify every `.rel.dyn` relocation target lies strictly inside writable PT_LOAD[1] AND
    # audit EVERY relocated `.rodata` string pointer (proving zero odd-VMA off-by-1 NUL corruption!)
    load1_vaddr, load1_filesz = loads[1][1], loads[1][2]
    reldyn_foff = v2f(tmap[DT_REL])
    e_shoff_s, _ef_s, _ehs_s, _eps_s, _epn_s, e_shentsize_s, e_shnum_s, e_shstrndx_s = struct.unpack_from(
        "<IIHHHHHH", so_raw, 32
    )
    so_shdrs = [
        struct.unpack_from("<10I", so_raw, e_shoff_s + i * e_shentsize_s) for i in range(e_shnum_s)
    ]
    shstr_s = so_raw[so_shdrs[e_shstrndx_s][4] : so_shdrs[e_shstrndx_s][4] + so_shdrs[e_shstrndx_s][5]]
    so_sec_map = {_read_cstr(shstr_s, sh[0]): sh for sh in so_shdrs}
    so_ro_lo = so_sec_map[".rodata"][3]
    so_ro_hi = so_ro_lo + so_sec_map[".rodata"][5]
    so_rel_strings: set[str] = set()
    for pos in range(reldyn_foff, reldyn_foff + tmap[DT_RELSZ], 8):
        r_off, r_info = struct.unpack_from("<II", so_raw, pos)
        assert load1_vaddr <= r_off <= load1_vaddr + load1_filesz - 4, (
            f".rel.dyn target {hex(r_off)} outside writable PT_LOAD[1]!"
        )
        if (r_info & 0xFF) == 23:  # R_ARM_RELATIVE
            target_vma = struct.unpack_from("<I", so_raw, v2f(r_off))[0]
            if so_ro_lo <= target_vma < so_ro_hi:
                s_val = _read_cstr(so_raw, v2f(target_vma))
                assert len(s_val) > 0, (
                    f"FATAL: Off-by-1 NUL-shifted .rodata string pointer at {hex(r_off)} -> {hex(target_vma)} in {so_path.name}!"
                )
                so_rel_strings.add(s_val)

    for req_str in (
        "/dev/mmca1",
        "/dev/mmca",
        "/dev/mmcb1",
        "/dev/mmcb",
        "Pure-RAM RAW Video",
        "cRAW Enable",
        "cRAW Preset",
        "DMM Ring",
        "48kHz WAV",
        "2.6K 16:9 23.98p",
        "64f (249 MiB)",
    ):
        assert req_str in so_rel_strings, (
            f"Missing or corrupted relocated string {req_str!r} in {so_path.name}!"
        )

    if DT_JMPREL in tmap and DT_PLTRELSZ in tmap:
        relplt_foff = v2f(tmap[DT_JMPREL])
        for pos in range(relplt_foff, relplt_foff + tmap[DT_PLTRELSZ], 8):
            r_off, r_info = struct.unpack_from("<II", so_raw, pos)
            assert (r_info & 0xFF) == 22, f"Expected R_ARM_JUMP_SLOT (22) in .rel.plt, got {r_info & 0xFF}!"
            assert load1_vaddr <= r_off <= load1_vaddr + load1_filesz - 4, (
                f".rel.plt target {hex(r_off)} outside writable PT_LOAD[1]!"
            )

    # Also verify relocated `.rodata` string pointers in `a7r3_liro_cave_v310.elf`!
    cave_elf_path = build_dir / "a7r3_liro_cave_v310.elf"
    if cave_elf_path.is_file():
        ce = cave_elf_path.read_bytes()
        ce_shoff, _cef, _cehs, _ceps, _cepn, ce_shent, ce_shnum, ce_shstr = struct.unpack_from(
            "<IIHHHHHH", ce, 32
        )
        ce_shdrs = [struct.unpack_from("<10I", ce, ce_shoff + i * ce_shent) for i in range(ce_shnum)]
        ce_shstr_b = ce[ce_shdrs[ce_shstr][4] : ce_shdrs[ce_shstr][4] + ce_shdrs[ce_shstr][5]]
        ce_sec = {_read_cstr(ce_shstr_b, sh[0]): sh for sh in ce_shdrs}
        cro_vma, cro_off, cro_sz = ce_sec[".rodata"][3], ce_sec[".rodata"][4], ce_sec[".rodata"][5]
        cave_rel_strings: set[str] = set()
        for i in range(0, cro_sz - 3, 4):
            w = struct.unpack_from("<I", ce, cro_off + i)[0]
            if cro_vma <= w < cro_vma + cro_sz:
                s_val = _read_cstr(ce, cro_off + (w - cro_vma))
                assert len(s_val) > 0, (
                    f"FATAL: Off-by-1 NUL-shifted .rodata string pointer at {hex(cro_vma + i)} -> {hex(w)} in {cave_elf_path.name}!"
                )
                cave_rel_strings.add(s_val)
        for req_str in (
            "/dev/mmca1",
            "/dev/mmca",
            "/dev/mmcb1",
            "/dev/mmcb",
            "2.6K 16:9 23.98p",
            "2.6K 16:9 25.00p",
            "2.6K Scope 59.94p",
            "3.7K Scope 23.98p",
            "3.2K 16:9 23.98p",
            "2.5K HFR 119.88p",
        ):
            assert req_str in cave_rel_strings, (
                f"Missing or corrupted relocated string {req_str!r} in {cave_elf_path.name}!"
            )

    print(
        f"  [PASS] Artifact Audit: {cave_bin_path.name} ({len(cave_raw):,} B) & "
        f"{so_path.name} ({len(so_raw):,} B, {len(defs)} exports, DT_RELCOUNT=0, contiguous REL, strings exact)"
    )


def verify_against_v310_firmware(fw_dir: Path) -> None:
    nflasha3 = fw_dir / "nflasha3.img"
    libobj = fw_dir / "libObj.so"
    if not nflasha3.is_file() or not libobj.is_file():
        raise FileNotFoundError(f"Expected nflasha3.img and libObj.so inside {fw_dir}")

    # 1. Read-only `nflasha3.img` (`av-cam.bin` / `LIRO`) verification
    nf = nflasha3.read_bytes()
    oril_pos = nf.find(b"ORIL")
    assert oril_pos >= 4, "ORIL magic not found in nflasha3.img"
    av_base = oril_pos - 4  # +0x00 is ARM reset branch, +0x04 is "ORIL"

    def read_u32(vma: int, count: int = 1) -> tuple[int, ...]:
        off = av_base + (vma - 0x635C6000)
        return struct.unpack_from(f"<{count}I", nf, off)

    def read_u16(vma: int, count: int = 1) -> tuple[int, ...]:
        off = av_base + (vma - 0x635C6000)
        return struct.unpack_from(f"<{count}H", nf, off)

    # Verify ORIL memory bounds (`+0xB8` data_vma, `+0xC8` bss_tail, `+0xD0` memrsv_limit)
    data_vma, data_sz = read_u32(0x635C60B8, 2)
    bss_tail, bss_tail_sz, memrsv_limit, _lim_sz = read_u32(0x635C60C8, 4)
    assert data_vma == 0x6466E500 and data_sz == 0x000B8FF8, f"ORIL data mismatch: {hex(data_vma)}"
    assert bss_tail + bss_tail_sz <= 0x647EC000, f"ORIL bss_tail {hex(bss_tail)} overlaps cave 0x647EC000!"
    assert memrsv_limit == 0x648C5FFC, f"ORIL memrsv_limit mismatch: {hex(memrsv_limit)}"

    # Verify DFECore::CamAif vtable @ 0x64691FD0 (5 slots checked by `a7r3_check_v310_preflight_words`)
    vtbl = read_u32(0x64691FD0, 5)
    expected_vtbl = (0x63CD0371, 0x63CD031F, 0x63CD02AF, 0x63CCF015, 0x637966E5)
    assert vtbl == expected_vtbl, f"CamAif vtable mismatch: {[hex(x) for x in vtbl]}"

    # Verify GOT static singletons (DFECore, Port 5 DfeCamAif, Port 5 AifSubDma, CamRdc0)
    assert read_u32(0x6472B3C8)[0] == 0x641FD4C4, "DFECore GOT mismatch"
    assert read_u32(0x6472E928)[0] == 0x641FDC3C, "Port 5 DfeCamAif GOT mismatch"
    assert read_u32(0x6472D1FC)[0] == 0x641FDD20, "Port 5 AifSubDma GOT mismatch"
    assert read_u32(0x6472F11C)[0] == 0x641FDC90, "CamRdc0 GOT mismatch"

    # Verify CamRdc0 silicon companding literal pool @ 0x6379B79C (`[mmio + 0xA8720..0xA872C]`)
    # and prove it is the exact zero-error forward transform of `y_knots_7010 = (8000, 10400, 12900, 14100)`!
    camrdc_curve = read_u32(0x6379B79C, 4)
    assert camrdc_curve == (0x0C8007D0, 0x1FA41644, 0x1C200FA0, 0x2F2B2742), (
        f"CamRdc0 curve literal pool mismatch: {[hex(x) for x in camrdc_curve]}"
    )
    y_knots = (8000, 10400, 12900, 14100)
    sc = [y >> 2 for y in y_knots]  # 12-bit input knots: [2000, 2600, 3225, 3525]
    x_knees = [sc[0]]
    for i in range(1, 4):
        x_knees.append(x_knees[-1] + ((sc[i] - sc[i - 1]) << i))
    y_intercepts = [y_knots[i] - (x_knees[i] << (1 - i) if i == 0 else (x_knees[i] >> (i - 1))) for i in range(4)]
    packed_expected = (
        (x_knees[1] << 16) | x_knees[0],
        (x_knees[3] << 16) | x_knees[2],
        (y_intercepts[1] << 16) | y_intercepts[0],
        (y_intercepts[3] << 16) | y_intercepts[2],
    )
    assert packed_expected == camrdc_curve, f"0x7010 algebraic mismatch: {packed_expected} != {camrdc_curve}"

    # Verify all 3 writable periodic LIRO task callback slots & their exact stock Thumb targets!
    verified_tick_slots = [
        ("ProcMsgSendYcPin::Execute (default)", 0x6467B0D8, 0x63BFE933),
        ("VdfInputCmdUpdateCaptureTimingDispSysv::Execute", 0x6468BCE0, 0x63C99037),
        ("Sequence_Movie GOT state handler", 0x647284BC, 0x6393620D),
    ]
    for sl_name, sl_vma, exp_fn in verified_tick_slots:
        assert 0x6466E500 <= sl_vma < 0x647EB100, f"{sl_name} not in writable .data/.got!"
        actual_fn = read_u32(sl_vma)[0]
        assert actual_fn == exp_fn, f"{sl_name} @ {hex(sl_vma)} mismatch: {hex(actual_fn)} != {hex(exp_fn)}"
        h0, h1 = read_u16(exp_fn & ~1, 2)
        assert (h0, h1) not in ((0, 0), (0xFFFF, 0xFFFF)), f"Empty target code at {hex(exp_fn)}"

    # Verify all 4 Port 5 sensor mode descriptors (`sensor_w, 0, 0, sensor_w, sensor_h`)
    expected_modes = [
        ("0x17 2.6K NTSC", 0x63E02DDC, (2656, 0, 0, 2656, 1542)),
        ("0x18 2.6K PAL",  0x63E0569C, (2656, 0, 0, 2656, 1542)),
        ("0x26 2.6K HFR",  0x63E07C78, (2656, 0, 0, 2656, 1022)),
        ("0x00 4K FULL",   0x63E0C518, (4032, 0, 0, 4032, 2277)),
    ]
    for label, vma, exp_geom in expected_modes:
        got_geom = read_u16(vma, 5)
        assert got_geom == exp_geom, f"Port 5 {label} @ {hex(vma)} mismatch: {got_geom} != {exp_geom}"

    # Verify every Thumb-2 / ARM function target in `a7r3_craw_protocol.h` points to non-zero code
    verified_fn_vmas = [
        0x635E4945,  # cache_flush_range
        0x635E4961,  # cache_inv_range
        0x635E497D,  # arch_phys_to_noncache
        0x635E4999,  # arch_phys_to_cache
        0x635E49B5,  # arch_va_to_phys
        0x635E49D1,  # arch_phys_to_va
        0x63D2601B,  # DmmFree
        0x63D260C9,  # DmmAlloc
        0x6379B5E5,  # CamRdc0::Setup
        0x63CD03F3,  # CamAif::LookupPortDesc
        0x63CD042B,  # BuildTransferRingWindow
        0x63CCF4AB,  # AifSubDma::GetCurAddr
        0x63CCF3AD,  # AifSubDma::SetWindow
        0x63CCF2B1,  # AifSubDma::SetTrig
        0x63CCF47F,  # AifSubDma::SetThresh
        0x63CD0371,  # CamAif::Start
        0x63CD031F,  # CamAif::StopTrig
        0x63CD02AF,  # CamAif::Stop
        0x63606289,  # GetLpcmMgr(1 -> 0x641A3514)
        0x63C01B0B,  # QueryLpcmStatus(mgr, out104)
        0x63C060AD,  # BuffMgr DmmBlock.phys_addr (+0x10) -> info[+0x08] unpacker
        0x63CCED7B,  # LookupModeRow(dfe+0x10) -> [dfe+0x14]
    ]
    for fvma in verified_fn_vmas:
        hw0, hw1 = read_u16(fvma & ~1, 2)
        assert (hw0, hw1) not in ((0, 0), (0xFFFF, 0xFFFF)), f"Empty code at VMA {hex(fvma)}!"

    # Verify `LookupModeRow @ 0x63CCED7A` (`ldr r0, [r0, #0x4]; bx lr`) &
    # `BuffMgr @ 0x63C060E4..0x63C060EE` (`add.w r1,r2,#0x10; add.w r5,r4,#0x8; ldm r1,{r0,r1}`)
    assert read_u16(0x63CCED7A, 2) == (0x6840, 0x4770), "LookupModeRow @ 0x63CCED7A opcode mismatch!"
    assert read_u16(0x63C060E4, 5) == (0xF102, 0x0110, 0xF104, 0x0508, 0xC903), (
        "BuffMgr DmmBlock.phys_addr unpacker @ 0x63C060E4 opcode mismatch!"
    )

    print(
        f"  [PASS] nflasha3.img (LIRO v3.10): ORIL cave [0x647EC000..0x648C5FFC) verified free, "
        f"CamRdc0 0x7010 silicon regs, 4 GOT singletons, 4 Port 5 modes & {len(verified_fn_vmas)} kernel VMAs exact!"
    )

    # 2. Read-only `libObj.so` (`im.elf` userland) dynamic symbol, SONAME & CmnViewMenuItemStruct verification
    libobj_raw = libobj.read_bytes()
    obj_info = parse_elf32_dynamic_info(libobj_raw)
    obj_syms = obj_info["all_syms"]
    obj_needed = set(obj_info["needed"])

    # Verify exact Thumb-2 instructions in `CmnViewMenuData` proving `sizeof(CmnViewMenuItemStruct) == 0x28`!
    obj_defs = obj_info["defined_syms"]
    cmn_checks = [
        ("_ZN15CmnViewMenuData5getIdEPK21CmnViewMenuItemStruct",           6,  0x6888),  # ldr r0, [r1, #0x8]
        ("_ZN15CmnViewMenuData11getExecTypeEPK21CmnViewMenuItemStruct",    6,  0x7F48),  # ldrb r0, [r1, #0x1d]
        ("_ZN15CmnViewMenuData12getOptionNumEPK21CmnViewMenuItemStruct",   6,  0x6A08),  # ldr r0, [r1, #0x20]
        ("_ZN15CmnViewMenuData15getOptionStringEPK21CmnViewMenuItemStructPPKc", 6, 0x6A4B),  # ldr r3, [r1, #0x24]
        ("_ZN15CmnViewMenuData10getSubItemEPK21CmnViewMenuItemStructiPPS0_", 18, 0x2228),  # movs r2, #0x28
    ]
    for cmn_sym, rel_off, exp_hw in cmn_checks:
        assert cmn_sym in obj_defs, f"Missing {cmn_sym} in libObj.so!"
        cmn_vma = (obj_defs[cmn_sym] & ~1) + rel_off
        foff = obj_info["vma_to_foff"](cmn_vma)
        got_hw = struct.unpack_from("<H", libobj_raw, foff)[0]
        assert got_hw == exp_hw, f"{cmn_sym}+{rel_off} @ {hex(cmn_vma)} mismatch: {hex(got_hw)} != {hex(exp_hw)}"

    required_dlsyms = [
        "Fsys_Open",
        "Fsys_Write",
        "Fsys_Seek",
        "Fsys_Flush",
        "Fsys_Close",
        "Fsys_GetDriveLetter",
        "Fsys_GetFreeSpace",
        "mcmn_buf_SetDirectFileArea",
        "mcmn_buf_ClearDirectFileArea",
        # All 9 libc / libdl / libpthread imports of `a7r3_craw_tab7_ram.so`:
        "dlsym",
        "open",
        "read",
        "close",
        "syscall",
        "munmap",
        "usleep",
        "pthread_create",
        "pthread_join",
    ]
    for sym in required_dlsyms:
        assert sym in obj_syms, f"Symbol '{sym}' NOT found in v3.10 libObj.so .dynsym!"

    for lib in ("libc.so.6", "libInfraFsys.so", "libInfraMediaCommon.so"):
        assert lib in obj_needed, f"DT_NEEDED '{lib}' NOT found in v3.10 libObj.so!"

    # Verify `libObj.so @ 0x15876A..0x158778` (`Fsys_GetFreeSpace` caller reading +0x00/+0x04/+0x08/+0x10)!
    fsp_foff = obj_info["vma_to_foff"](0x15876A)
    fsp_hws = struct.unpack_from("<8H", libobj_raw, fsp_foff)
    assert fsp_hws == (0x683B, 0x6023, 0x687B, 0x6063, 0x68BB, 0x60A3, 0x693B, 0x60E3), (
        f"libObj.so Fsys_GetFreeSpace struct copy mismatch: {[hex(x) for x in fsp_hws]}"
    )

    print(
        f"  [PASS] libObj.so (im.elf v3.10): All {len(required_dlsyms)} dlsym Fsys/Mcmn symbols "
        f"& global DT_NEEDED (libc.so.6, libInfraFsys.so, libInfraMediaCommon.so) verified!"
    )

    # 3. Optional read-only `firmware.tar -> nflasha15` (`libInfraFsys.so` & `libInfraMediaCommon.so`) check
    fw_tar = fw_dir / "firmware.tar"
    if fw_tar.is_file():
        import tarfile

        with tarfile.open(fw_tar, "r") as tf:
            ext2 = tf.extractfile("0700_part_image/dev/nflasha15").read()
        s_first_data_block, s_log_block_size = struct.unpack_from("<II", ext2, 1024 + 20)
        blk_sz = 1024 << s_log_block_size
        s_inodes_per_group = struct.unpack_from("<I", ext2, 1024 + 40)[0]
        s_inode_size = struct.unpack_from("<H", ext2, 1024 + 88)[0]
        gdt_off = (s_first_data_block + 1) * blk_sz

        def _ext2_read_inode(ino: int) -> bytes:
            grp = (ino - 1) // s_inodes_per_group
            idx = (ino - 1) % s_inodes_per_group
            bg_inode_table = struct.unpack_from("<I", ext2, gdt_off + grp * 32 + 8)[0]
            ioff = bg_inode_table * blk_sz + idx * s_inode_size
            i_size = struct.unpack_from("<I", ext2, ioff + 4)[0]
            i_block = struct.unpack_from("<15I", ext2, ioff + 40)
            blks = [b for b in i_block[:12] if b]
            if i_block[12]:
                blks.extend(b for b in struct.unpack_from(f"<{blk_sz // 4}I", ext2, i_block[12] * blk_sz) if b)
            if i_block[13]:
                for ib in struct.unpack_from(f"<{blk_sz // 4}I", ext2, i_block[13] * blk_sz):
                    if ib:
                        blks.extend(b for b in struct.unpack_from(f"<{blk_sz // 4}I", ext2, ib * blk_sz) if b)
            out = bytearray()
            for b in blks:
                out.extend(ext2[b * blk_sz : (b + 1) * blk_sz])
            return bytes(out[:i_size])

        def _ext2_lookup(dir_ino: int, target: str) -> int:
            raw_d = _ext2_read_inode(dir_ino)
            pos = 0
            while pos < len(raw_d):
                ino_e, rec_len, name_len, _ = struct.unpack_from("<IHBB", raw_d, pos)
                if rec_len == 0:
                    break
                if ino_e and raw_d[pos + 8 : pos + 8 + name_len].decode("latin1") == target:
                    return ino_e
                pos += rec_len
            raise FileNotFoundError(f"{target} not found in nflasha15")

        lib_ino = _ext2_lookup(2, "lib")
        fsys_so = _ext2_read_inode(_ext2_lookup(lib_ino, "libInfraFsys.so"))
        mcmn_so = _ext2_read_inode(_ext2_lookup(lib_ino, "libInfraMediaCommon.so"))
        fsys_info = parse_elf32_dynamic_info(fsys_so)
        mcmn_info = parse_elf32_dynamic_info(mcmn_so)

        # Verify `Fsys_Seek @ 0x18F0E: strd r10, r11, [r5]` (8B out_new_pos write)
        seek_foff = fsys_info["vma_to_foff"](0x18F0E)
        assert struct.unpack_from("<2H", fsys_so, seek_foff) == (0xE9C5, 0xAB00), "Fsys_Seek strd opcode mismatch"

        # Verify `fsysDepLog_FreeSpaceInfo @ 0x28AFE..0x28B22` (`FSYS_FREE_SPACE` +0x0C * +0x10 * +0x04 `umull`!)
        assert struct.unpack_from("<H", fsys_so, fsys_info["vma_to_foff"](0x28AFE))[0] == 0x68CB  # ldr r3, [r1, #0xc]
        assert struct.unpack_from("<H", fsys_so, fsys_info["vma_to_foff"](0x28B04))[0] == 0x690A  # ldr r2, [r1, #0x10]
        assert struct.unpack_from("<2H", fsys_so, fsys_info["vma_to_foff"](0x28B14)) == (0xFB02, 0xF803)  # mul r8, r2, r3
        assert struct.unpack_from("<2H", fsys_so, fsys_info["vma_to_foff"](0x28B20)) == (0xFBA8, 0x890E)  # umull r8, r9, r8, lr

        # Verify `Fsys_Open` `tbh` table @ `0x1C1CE`: `mode = 0x0E` (`r3 = 0x0C`) -> `0x1C4AA` (`"w+"`),
        # whereas `0x06` (`r3 = 0x04`) -> `0x1C5AA` (`"r+"` no-truncation)!
        tbh_foff = fsys_info["vma_to_foff"](0x1C1CE)
        tbh_04 = struct.unpack_from("<H", fsys_so, tbh_foff + 4 * 2)[0]
        tbh_0c = struct.unpack_from("<H", fsys_so, tbh_foff + 12 * 2)[0]
        assert 0x1C1CE + 2 * tbh_04 == 0x1C5AA, f"Fsys_Open case 0x04 target mismatch: {hex(0x1C1CE + 2 * tbh_04)}"
        assert 0x1C1CE + 2 * tbh_0c == 0x1C4AA, f"Fsys_Open case 0x0C target mismatch: {hex(0x1C1CE + 2 * tbh_0c)}"
        mode_tbl_foff = fsys_info["vma_to_foff"](0x6C04C)
        wplus_vma = struct.unpack_from("<I", fsys_so, mode_tbl_foff + 4)[0]
        assert _read_cstr(fsys_so, fsys_info["vma_to_foff"](wplus_vma)) == "w+", "Fsys_Open mode_tbl[1] != 'w+'"

        # Verify `pf2_sync` export (`0x2D38C`), `PFVOL_sync @ 0x4DF8A` (`cmp.w r9, #1` -> `PFCACHE_FreeAllCaches`),
        # and `PFVOL_GetVolumeFromDrvChar @ 0x4C07C` (`cmp r0, #5` -> valid drives `'A'..'F'`)!
        assert "pf2_sync" in fsys_info["defined_syms"], "Missing pf2_sync export in libInfraFsys.so!"
        assert struct.unpack_from("<2H", fsys_so, fsys_info["vma_to_foff"](0x4DF8A)) == (0xF1B9, 0x0F01), (
            "PFVOL_sync flag==1 FreeAllCaches branch opcode mismatch!"
        )
        assert struct.unpack_from("<H", fsys_so, fsys_info["vma_to_foff"](0x4C07C))[0] == 0x2805, (
            "PFVOL_GetVolumeFromDrvChar 'A'..'F' (cmp r0, #5) bound mismatch!"
        )

        # Verify `mcmn_buf_SetDirectFileArea @ 0xA0F8` (512 MiB cap) & `@ 0xA14E` (8-area scatter-gather limit)
        assert struct.unpack_from("<2H", mcmn_so, mcmn_info["vma_to_foff"](0xA0F8)) == (0xF1B0, 0x5F00)
        assert struct.unpack_from("<2H", mcmn_so, mcmn_info["vma_to_foff"](0xA14E)) == (0xF1B9, 0x0F08)
        print(
            "  [PASS] nflasha15 (libInfraFsys.so & libInfraMediaCommon.so): "
            "Fsys_Open 0x0E ('w+') trunc, pf2_sync FreeAllCaches, FSYS_FREE_SPACE 40B, Fsys_Seek strd & 8-area ADMA2 verified!"
        )


def main() -> None:
    ap = argparse.ArgumentParser(description="Read-only ILCE-7RM3 v3.10 firmware & artifact cross-verifier")
    ap.add_argument(
        "--fw-dir",
        type=Path,
        default=None,
        help="Path to decoded ILCE-7RM3 v3.10 dir containing nflasha3.img & libObj.so (or set A7R3_V310_DECODED_DIR)",
    )
    ap.add_argument("--build-dir", type=Path, default=BUILD_DIR, help="Artifact build dir (default: build/)")
    ap.add_argument("--allow-skip", action="store_true", help="Exit 0 if decoded firmware dir is not present")
    args = ap.parse_args()

    print("[v3.10 Cross-Verifier] Auditing Pure-RAM camera artifacts & hardware ABI...")
    verify_built_artifacts(args.build_dir)

    fw_dir = args.fw_dir
    if fw_dir is None:
        env_dir = os.environ.get("A7R3_V310_DECODED_DIR", "").strip()
        if env_dir:
            fw_dir = Path(env_dir)
        else:
            default_local = REPO_ROOT.parent / "Update_ILCE7RM3V310" / "r3-310-decoded"
            if default_local.is_dir():
                fw_dir = default_local

    if fw_dir is None or not fw_dir.is_dir():
        if args.allow_skip:
            print("  [SKIP] External decoded v3.10 firmware directory not found (pass --fw-dir to run ROM checks).")
            return
        print("ERROR: Decoded v3.10 firmware directory not found. Pass --fw-dir PATH.", file=sys.stderr)
        sys.exit(1)

    verify_against_v310_firmware(fw_dir)
    print("[v3.10 Cross-Verifier] ALL ARTIFACT & REAL FIRMWARE CHECKS PASSED!")


if __name__ == "__main__":
    main()
