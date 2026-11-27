#!/usr/bin/env python3
"""
Clean-Room ARMv7 Pure-RAM Artifact Builder & Deterministic ELF32 Linker
=======================================================================
Directly compiles and links the two final Pure-RAM (`Zero-Flash`) camera binaries
for Sony α7R III (`ILCE-7RM3`, Firmware `v3.10`) on ANY macOS / Linux / Windows host
equipped with `clang` and `python3` (zero external `ld.lld` / Homebrew required!):

  1. `build/a7r3_liro_cave_v310.elf` & `build/a7r3_liro_cave_v310.bin`:
     - Deterministic `ET_EXEC` linked at `VMA 0x647EC000` (`PA 0x047EC000`) matching
       `linker/a7r3_liro_cave.ld`:
         +0x0000 (`0x647EC000`): 64B `A7R3CaveResidentHeader` (`"A7R3MOD2"`)
         +0x0040 (`0x647EC040`): 128B `A7R3CrawRingCtrl` (2 x 64B isolated cache lines)
         +0x1000 (`0x647ED000`): 4KB-aligned `LIRO` state + Thumb-2 code + `.rodata`
     - Verifies size `<= 872.0 KiB`, zero undefined symbols, and zero `NEON/VFP/UDIV/LDREX`.

  2. `build/a7r3_craw_tab7_ram.so`:
     - Deterministic `ET_DYN` ARMv7 EABI5 shared library for `im.elf` (`/tmp_bt` `tmpfs`):
       - 32 KiB (`0x8000`) `PT_LOAD` alignment matching Sony `libObj.so`
       - SysV `DT_HASH` + `.dynsym` + `.dynstr` + Thumb-to-ARM interworking `.plt`
       - Strictly contiguous `.rel.dyn` + `.rel.plt` (`DT_REL + DT_RELSZ == DT_JMPREL`)
         AND `DT_RELCOUNT` omitted (`0`), preventing the `glibc 2.11.2` `ld-2.11.2.so`
         `RTLD_NOW` crash on real `ILCE-7RM3 v3.10` hardware!
       - Zero `TEXTREL` (all pointer tables relocated in `PT_LOAD[1]` RW segment)

License: MIT License (100% Clean-Room, zero firmware bytes, zero exploit/injection code)
"""

from __future__ import annotations

import argparse
import os
import shutil
import struct
import subprocess
import sys
import tempfile
from dataclasses import dataclass, field
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
BUILD_DIR = REPO_ROOT / "build"

# ELF32 & ARM EABI constants
ET_REL = 1
ET_EXEC = 2
ET_DYN = 3
EM_ARM = 40
EF_ARM_EABI_VER5 = 0x05000000

SHT_NULL = 0
SHT_PROGBITS = 1
SHT_SYMTAB = 2
SHT_STRTAB = 3
SHT_HASH = 5
SHT_DYNAMIC = 6
SHT_NOBITS = 8
SHT_REL = 9
SHT_DYNSYM = 11
SHT_INIT_ARRAY = 14

SHF_WRITE = 0x1
SHF_ALLOC = 0x2
SHF_EXECINSTR = 0x4

PT_LOAD = 1
PT_DYNAMIC = 2
PT_GNU_STACK = 0x6474E551

PF_X = 0x1
PF_W = 0x2
PF_R = 0x4

STB_LOCAL = 0
STB_GLOBAL = 1
STB_WEAK = 2

STT_NOTYPE = 0
STT_OBJECT = 1
STT_FUNC = 2
STT_SECTION = 3

SHN_UNDEF = 0
SHN_ABS = 0xFFF1
SHN_COMMON = 0xFFF2

# ARM ELF32 relocation types (ARM IHI 0044F)
R_ARM_NONE = 0
R_ARM_ABS32 = 2
R_ARM_REL32 = 3
R_ARM_THM_CALL = 10
R_ARM_GLOB_DAT = 21
R_ARM_JUMP_SLOT = 22
R_ARM_RELATIVE = 23
R_ARM_THM_JUMP24 = 30
R_ARM_TARGET1 = 38
R_ARM_PREL31 = 42
R_ARM_THM_MOVW_ABS_NC = 47
R_ARM_THM_MOVT_ABS = 48
R_ARM_GOT_PREL = 96

# Dynamic tags
DT_NULL = 0
DT_NEEDED = 1
DT_PLTRELSZ = 2
DT_PLTGOT = 3
DT_HASH = 4
DT_STRTAB = 5
DT_SYMTAB = 6
DT_STRSZ = 10
DT_SYMENT = 11
DT_SONAME = 14
DT_REL = 17
DT_RELSZ = 18
DT_RELENT = 19
DT_PLTREL = 20
DT_JMPREL = 23
DT_BIND_NOW = 24
DT_INIT_ARRAY = 25
DT_INIT_ARRAYSZ = 27
DT_RELCOUNT = 0x6FFFFFFA


def align_up(val: int, align: int) -> int:
    if align <= 1:
        return val
    return (val + align - 1) & ~(align - 1)


def sysv_elf_hash(name: bytes) -> int:
    h = 0
    for b in name:
        h = ((h << 4) + b) & 0xFFFFFFFF
        g = h & 0xF0000000
        if g:
            h ^= g >> 24
        h &= ~g & 0xFFFFFFFF
    return h


def find_llvm_tool(name: str) -> str | None:
    env_bin = os.environ.get("A7R3_LLVM_BIN", "").strip()
    search_dirs = [Path(env_bin)] if env_bin else []
    search_dirs.extend([Path("/opt/homebrew/opt/llvm/bin"), Path("/usr/local/opt/llvm/bin")])
    for d in search_dirs:
        cand = d / name
        if cand.is_file() and os.access(cand, os.X_OK):
            return str(cand)
    found = shutil.which(name)
    if found:
        return found
    if sys.platform == "darwin":
        proc = subprocess.run(["xcrun", "--find", name], capture_output=True, text=True, check=False)
        if proc.returncode == 0 and proc.stdout.strip():
            return proc.stdout.strip()
    return None


# ============================================================================
# 1. `DT_RELCOUNT` Inspector & Scrubber (`glibc 2.11.2` Safety Guard)
# ============================================================================

def inspect_elf32_dt_relcount(elf_bytes: bytes) -> tuple[bool, int]:
    if len(elf_bytes) < 52 or elf_bytes[:4] != b"\x7fELF":
        raise ValueError("Not a valid ELF32 binary")
    if elf_bytes[4] != 1 or elf_bytes[5] != 1:
        raise ValueError("Expected 32-bit little-endian ELF")
    _et, e_machine, _ev, _ee, e_phoff, _eso, _ef, _ehs, e_phentsize, e_phnum = struct.unpack_from(
        "<HHIIIIIHHH", elf_bytes, 16
    )
    if e_machine != EM_ARM:
        raise ValueError(f"Expected EM_ARM (40), got {e_machine}")

    for i in range(e_phnum):
        ph_off = e_phoff + i * e_phentsize
        if ph_off + 32 > len(elf_bytes):
            break
        p_type, p_offset, _v, _p, p_filesz = struct.unpack_from("<5I", elf_bytes, ph_off)
        if p_type == PT_DYNAMIC:
            end = min(len(elf_bytes), p_offset + p_filesz)
            for pos in range(p_offset, end - 7, 8):
                d_tag, d_val = struct.unpack_from("<II", elf_bytes, pos)
                if d_tag == DT_NULL:
                    break
                if d_tag == DT_RELCOUNT and d_val != 0:
                    return True, d_val
    return False, 0


def scrub_elf32_dt_relcount(elf_bytes: bytearray) -> int:
    if len(elf_bytes) < 52 or elf_bytes[:4] != b"\x7fELF" or elf_bytes[4] != 1 or elf_bytes[5] != 1:
        raise ValueError("Not a valid 32-bit little-endian ELF binary")
    e_phoff, _eso, _ef, _ehs, e_phentsize, e_phnum = struct.unpack_from("<IIIHHH", elf_bytes, 28)
    patched = 0
    for i in range(e_phnum):
        ph_off = e_phoff + i * e_phentsize
        if ph_off + 32 > len(elf_bytes):
            break
        p_type, p_offset, _v, _p, p_filesz = struct.unpack_from("<5I", elf_bytes, ph_off)
        if p_type == PT_DYNAMIC:
            end = min(len(elf_bytes), p_offset + p_filesz)
            for pos in range(p_offset, end - 7, 8):
                d_tag, d_val = struct.unpack_from("<II", elf_bytes, pos)
                if d_tag == DT_NULL:
                    break
                if d_tag == DT_RELCOUNT and d_val != 0:
                    struct.pack_into("<II", elf_bytes, pos, DT_RELCOUNT, 0)
                    patched += 1
    return patched


# ============================================================================
# 2. ELF32 `ET_REL` Parser & ARM IHI 0044F Relocation Patch Primitives
# ============================================================================

@dataclass
class ObjSection:
    idx: int
    name: str
    sh_type: int
    sh_flags: int
    sh_addralign: int
    data: bytearray
    size: int
    out_vma: int = 0
    kept: bool = False


@dataclass
class ObjSymbol:
    idx: int
    name: str
    st_value: int
    st_size: int
    st_bind: int
    st_type: int
    st_shndx: int


@dataclass
class ObjReloc:
    target_sec_idx: int
    r_offset: int
    r_type: int
    sym_idx: int


@dataclass
class ParsedObj:
    path: Path
    sections: list[ObjSection] = field(default_factory=list)
    symbols: list[ObjSymbol] = field(default_factory=list)
    relocs: list[ObjReloc] = field(default_factory=list)


def _read_cstr(blob: bytes, off: int) -> str:
    end = blob.find(b"\x00", off)
    return blob[off : (end if end >= 0 else len(blob))].decode("utf-8", errors="replace")


def parse_elf32_rel_obj(path: Path) -> ParsedObj:
    raw = path.read_bytes()
    if raw[:4] != b"\x7fELF" or raw[4] != 1 or raw[5] != 1:
        raise ValueError(f"{path}: Not a 32-bit little-endian ELF object")
    e_type, e_machine, _ev, _ee, _epo, e_shoff, _ef, _ehs, _eps, _epn, e_shentsize, e_shnum, e_shstrndx = (
        struct.unpack_from("<HHIIIIIHHHHHH", raw, 16)
    )
    if e_type != ET_REL or e_machine != EM_ARM:
        raise ValueError(f"{path}: Expected ET_REL EM_ARM")
    if e_shnum == 0 or e_shstrndx >= e_shnum or e_shoff + e_shnum * e_shentsize > len(raw):
        raise ValueError(f"{path}: Invalid ELF section header table")

    raw_shdrs = [
        struct.unpack_from("<10I", raw, e_shoff + i * e_shentsize) for i in range(e_shnum)
    ]
    shstr_off, shstr_sz = raw_shdrs[e_shstrndx][4], raw_shdrs[e_shstrndx][5]
    shstr = raw[shstr_off : shstr_off + shstr_sz]

    obj = ParsedObj(path=path)
    symtab_idx = -1
    for idx, sh in enumerate(raw_shdrs):
        sh_name, sh_type, sh_flags, _addr, sh_offset, sh_size, sh_link, sh_info, sh_addralign, _entsz = sh
        name = _read_cstr(shstr, sh_name)
        data = bytearray() if sh_type == SHT_NOBITS else bytearray(raw[sh_offset : sh_offset + sh_size])
        obj.sections.append(
            ObjSection(
                idx=idx,
                name=name,
                sh_type=sh_type,
                sh_flags=sh_flags,
                sh_addralign=max(1, sh_addralign),
                data=data,
                size=sh_size,
            )
        )
        if sh_type == SHT_SYMTAB:
            symtab_idx = idx

    if symtab_idx < 0:
        raise ValueError(f"{path}: Missing .symtab")

    sym_sh = raw_shdrs[symtab_idx]
    str_sh = raw_shdrs[sym_sh[6]]
    strtab = raw[str_sh[4] : str_sh[4] + str_sh[5]]
    sym_bytes = raw[sym_sh[4] : sym_sh[4] + sym_sh[5]]
    for s_idx in range(0, len(sym_bytes) // 16):
        st_name, st_value, st_size, st_info, _other, st_shndx = struct.unpack_from(
            "<IIIBBH", sym_bytes, s_idx * 16
        )
        obj.symbols.append(
            ObjSymbol(
                idx=s_idx,
                name=_read_cstr(strtab, st_name),
                st_value=st_value,
                st_size=st_size,
                st_bind=st_info >> 4,
                st_type=st_info & 0xF,
                st_shndx=st_shndx,
            )
        )

    for idx, sh in enumerate(raw_shdrs):
        if sh[1] == SHT_REL:
            target_sec = sh[7]
            r_bytes = raw[sh[4] : sh[4] + sh[5]]
            for pos in range(0, len(r_bytes), 8):
                r_offset, r_info = struct.unpack_from("<II", r_bytes, pos)
                obj.relocs.append(
                    ObjReloc(
                        target_sec_idx=target_sec,
                        r_offset=r_offset,
                        r_type=r_info & 0xFF,
                        sym_idx=r_info >> 8,
                    )
                )
    return obj


def _arm_sym_addr_t(S: int, st_type: int) -> tuple[int, int]:
    """ARM IHI 0044F: Bit 0 of S is Thumb bit T ONLY when the target is STT_FUNC!
    Data / `.rodata.str1.1` (`STT_OBJECT` / `STT_SECTION` / `STT_NOTYPE`) symbols
    frequently live at odd byte VMAs and MUST keep T = 0 and exact unmasked S."""
    if st_type == STT_FUNC and (S & 1):
        return (S & ~1), 1
    return S, 0


def _patch_thumb2_movw_movt(
    buf: bytearray, off: int, S: int, st_type: int, is_movt: bool
) -> None:
    hw1, hw2 = struct.unpack_from("<HH", buf, off)
    imm4 = hw1 & 0xF
    i_bit = (hw1 >> 10) & 1
    imm3 = (hw2 >> 12) & 0x7
    imm8 = hw2 & 0xFF
    addend = (imm4 << 12) | (i_bit << 11) | (imm3 << 8) | imm8
    if addend & 0x8000:
        addend -= 0x10000
    s_base, t_bit = _arm_sym_addr_t(S, st_type)
    if is_movt:
        full = (s_base + addend) & 0xFFFFFFFF
        val16 = (full >> 16) & 0xFFFF
    else:
        full = ((s_base + addend) | t_bit) & 0xFFFFFFFF
        val16 = full & 0xFFFF
    new_hw1 = (hw1 & 0xFBF0) | (((val16 >> 11) & 1) << 10) | ((val16 >> 12) & 0xF)
    new_hw2 = (hw2 & 0x8F00) | (((val16 >> 8) & 0x7) << 12) | (val16 & 0xFF)
    struct.pack_into("<HH", buf, off, new_hw1, new_hw2)


def _patch_thumb2_branch24(buf: bytearray, off: int, P: int, S_thumb: int, r_type: int) -> None:
    hw1, hw2 = struct.unpack_from("<HH", buf, off)
    s = (hw1 >> 10) & 1
    j1 = (hw2 >> 13) & 1
    j2 = (hw2 >> 11) & 1
    i1 = (~(j1 ^ s)) & 1
    i2 = (~(j2 ^ s)) & 1
    imm10 = hw1 & 0x3FF
    imm11 = hw2 & 0x7FF
    raw25 = (s << 24) | (i1 << 23) | (i2 << 22) | (imm10 << 12) | (imm11 << 1)
    addend = (raw25 - (1 << 25)) if s else raw25

    dest = (S_thumb & ~1) + addend
    assert (S_thumb & 1) == 1, f"Thumb BL/B.W target missing Thumb bit 0 at {hex(S_thumb)} (P={hex(P)})"
    rel = dest - P
    if rel < -(1 << 24) or rel >= (1 << 24) or (rel & 1):
        raise ValueError(f"Thumb-2 branch out of 16MB range or misaligned: P={hex(P)} dest={hex(dest)}")

    s_new = 1 if rel < 0 else 0
    uoff = rel & 0x1FFFFFF
    i1_n = (uoff >> 23) & 1
    i2_n = (uoff >> 22) & 1
    j1_n = (~(i1_n ^ s_new)) & 1
    j2_n = (~(i2_n ^ s_new)) & 1
    imm10_n = (uoff >> 12) & 0x3FF
    imm11_n = (uoff >> 1) & 0x7FF

    hw1_new = 0xF000 | (s_new << 10) | imm10_n
    if r_type == R_ARM_THM_JUMP24 and (hw2 & 0xD000) == 0x9000:
        hw2_base = 0x9000  # B.W
    else:
        hw2_base = 0xD000  # BL (Thumb target)
    hw2_new = hw2_base | (j1_n << 13) | (j2_n << 11) | imm11_n
    struct.pack_into("<HH", buf, off, hw1_new, hw2_new)


class StrTabBuilder:
    def __init__(self) -> None:
        self.buf = bytearray(b"\x00")
        self.offsets: dict[str, int] = {"": 0}

    def add(self, s: str) -> int:
        if s in self.offsets:
            return self.offsets[s]
        off = len(self.buf)
        self.buf.extend(s.encode("utf-8") + b"\x00")
        self.offsets[s] = off
        return off


# ============================================================================
# 3. Deterministic Linker Pass 1: `LIRO` Cave `ET_EXEC` (`.elf` + `.bin`)
# ============================================================================

def link_liro_cave(obj_paths: list[Path], out_elf: Path, out_bin: Path) -> dict[str, int]:
    objs = [parse_elf32_rel_obj(p) for p in obj_paths]

    # Classify sections into the exact deterministic layout of `linker/a7r3_liro_cave.ld`
    buckets: dict[str, list[tuple[ParsedObj, ObjSection]]] = {
        ".a7r3_header": [],
        ".a7r3_ring_ctrl": [],
        ".a7r3_state": [],
        ".text": [],
        ".rodata": [],
        ".data": [],
        ".bss": [],
    }
    for o in objs:
        for sec in o.sections:
            if sec.size == 0 or not (sec.sh_flags & SHF_ALLOC):
                continue
            if sec.name.startswith((".ARM.exidx", ".ARM.extab", ".note", ".comment", ".llvm_addrsig")):
                continue
            if sec.name == ".a7r3_header":
                buckets[".a7r3_header"].append((o, sec))
            elif sec.name == ".a7r3_ring_ctrl":
                buckets[".a7r3_ring_ctrl"].append((o, sec))
            elif sec.name == ".a7r3_state":
                buckets[".a7r3_state"].append((o, sec))
            elif sec.name == ".text" or sec.name.startswith(".text."):
                buckets[".text"].append((o, sec))
            elif sec.name == ".rodata" or sec.name.startswith(".rodata."):
                buckets[".rodata"].append((o, sec))
            elif sec.sh_type == SHT_NOBITS or sec.name == ".bss" or sec.name.startswith(".bss."):
                buckets[".bss"].append((o, sec))
            else:
                buckets[".data"].append((o, sec))

    origin = 0x647EC000
    limit = 0x648C5FFC
    cursor = origin
    out_sec_meta: list[tuple[str, int, int, int, int]] = []  # (name, sh_type, sh_flags, vma, size)

    section_aligns = [
        (".a7r3_header", 64, SHT_PROGBITS, SHF_ALLOC),
        (".a7r3_ring_ctrl", 64, SHT_PROGBITS, SHF_ALLOC | SHF_WRITE),
        (".a7r3_state", 4096, SHT_PROGBITS, SHF_ALLOC | SHF_WRITE),
        (".text", 16, SHT_PROGBITS, SHF_ALLOC | SHF_EXECINSTR),
        (".rodata", 16, SHT_PROGBITS, SHF_ALLOC),
        (".data", 16, SHT_PROGBITS, SHF_ALLOC | SHF_WRITE),
        (".bss", 4096, SHT_NOBITS, SHF_ALLOC | SHF_WRITE),
    ]

    for bname, balign, shtype, shflags in section_aligns:
        cursor = align_up(cursor, balign)
        sec_start = cursor
        for _o, sec in buckets[bname]:
            min_al = max(4, sec.sh_addralign) if bname == ".text" else sec.sh_addralign
            cursor = align_up(cursor, min_al)
            sec.out_vma = cursor
            sec.kept = True
            if sec.sh_type == SHT_NOBITS and shtype == SHT_PROGBITS:
                sec.data = bytearray(sec.size)
            cursor += sec.size
        out_sec_meta.append((bname, shtype, shflags, sec_start, cursor - sec_start))

    hdr_vma = out_sec_meta[0][3]
    ctrl_vma = out_sec_meta[1][3]
    assert hdr_vma == 0x647EC000, f".a7r3_header drifted to {hex(hdr_vma)}"
    assert ctrl_vma == 0x647EC040, f".a7r3_ring_ctrl drifted to {hex(ctrl_vma)}"
    assert cursor <= limit, f"Cave image end {hex(cursor)} exceeds {hex(limit)}!"

    # Build global symbol table across objects (reject duplicate non-weak STB_GLOBAL definitions)
    global_syms: dict[str, tuple[int, int, int]] = {}  # name -> (vma_with_thumb, size, st_type)
    global_binds: dict[str, int] = {}
    for o in objs:
        for sym in o.symbols:
            if sym.st_bind in (STB_GLOBAL, STB_WEAK) and sym.st_shndx != SHN_UNDEF:
                if sym.st_shndx == SHN_COMMON:
                    raise ValueError(f"Unexpected COMMON symbol {sym.name} (compile with -fno-common)")
                sec = o.sections[sym.st_shndx]
                if not sec.kept:
                    continue
                if sym.name in global_syms:
                    prev_bind = global_binds[sym.name]
                    if prev_bind == STB_GLOBAL and sym.st_bind == STB_GLOBAL:
                        raise ValueError(f"Duplicate global symbol '{sym.name}' in {o.path.name}")
                    if prev_bind == STB_GLOBAL and sym.st_bind == STB_WEAK:
                        continue
                vma = sec.out_vma + sym.st_value
                global_syms[sym.name] = (vma, sym.st_size, sym.st_type)
                global_binds[sym.name] = sym.st_bind

    def resolve_sym(o: ParsedObj, sym_idx: int) -> tuple[int, int]:
        sym = o.symbols[sym_idx]
        if sym.st_shndx == SHN_UNDEF:
            if sym.name not in global_syms:
                raise ValueError(f"{o.path.name}: Undefined symbol '{sym.name}' in LIRO cave!")
            vma, _sz, st_type = global_syms[sym.name]
            return vma, st_type
        if sym.st_shndx == SHN_ABS:
            return sym.st_value, sym.st_type
        sec = o.sections[sym.st_shndx]
        if sym.st_type == STT_SECTION:
            return sec.out_vma, STT_SECTION
        return sec.out_vma + sym.st_value, sym.st_type

    # Apply static ARMv7 relocations
    for o in objs:
        for rel in o.relocs:
            tsec = o.sections[rel.target_sec_idx]
            if not tsec.kept or rel.r_type in (R_ARM_NONE, R_ARM_PREL31):
                continue
            P = tsec.out_vma + rel.r_offset
            assert 0 <= rel.r_offset <= len(tsec.data) - 4, (
                f"Relocation offset {hex(rel.r_offset)} out of bounds in {o.path.name}:{tsec.name}"
            )
            S, st_type = resolve_sym(o, rel.sym_idx)
            s_base, t_bit = _arm_sym_addr_t(S, st_type)
            if rel.r_type in (R_ARM_ABS32, R_ARM_TARGET1):
                addend = struct.unpack_from("<i", tsec.data, rel.r_offset)[0]
                val = ((s_base + addend) | t_bit) & 0xFFFFFFFF
                struct.pack_into("<I", tsec.data, rel.r_offset, val)
            elif rel.r_type == R_ARM_REL32:
                addend = struct.unpack_from("<i", tsec.data, rel.r_offset)[0]
                val = (((s_base + addend) | t_bit) - P) & 0xFFFFFFFF
                struct.pack_into("<I", tsec.data, rel.r_offset, val)
            elif rel.r_type == R_ARM_THM_MOVW_ABS_NC:
                _patch_thumb2_movw_movt(tsec.data, rel.r_offset, S, st_type, is_movt=False)
            elif rel.r_type == R_ARM_THM_MOVT_ABS:
                _patch_thumb2_movw_movt(tsec.data, rel.r_offset, S, st_type, is_movt=True)
            elif rel.r_type in (R_ARM_THM_CALL, R_ARM_THM_JUMP24):
                _patch_thumb2_branch24(tsec.data, rel.r_offset, P, S, rel.r_type)
            else:
                raise ValueError(f"Unsupported static relocation type {rel.r_type} in {o.path.name}")

    # Assemble contiguous flat `.bin` image covering PROGBITS + zero-filled `.bss` (if any)
    bss_vma, bss_size = out_sec_meta[-1][3], out_sec_meta[-1][4]
    prog_end = max(
        (m[3] + m[4] for m in out_sec_meta if m[1] == SHT_PROGBITS and m[4] > 0),
        default=origin,
    )
    bin_end = max(prog_end, bss_vma + bss_size) if bss_size > 0 else prog_end
    flat_bin = bytearray(bin_end - origin)
    for bname, _t, _f, _v, _s in out_sec_meta:
        if _t != SHT_PROGBITS:
            continue
        for _o, sec in buckets[bname]:
            off = sec.out_vma - origin
            flat_bin[off : off + sec.size] = sec.data

    out_bin.write_bytes(flat_bin)

    # Emit clean `ET_EXEC` ELF32 with `.symtab` (preserving exact `$t`/`$d` mapping symbols!)
    entry_vma = global_syms["a7r3_r3v310_cave_boot_init"][0]
    file_off_load = 0x1000
    memsz_total = max(len(flat_bin), (bss_vma + bss_size) - origin)

    shstr = StrTabBuilder()
    strtab = StrTabBuilder()

    # Build `.symtab` (exact `.o` `$t`/`$d` mapping + local `STT_FUNC` symbols first, then GLOBAL symbols)
    sym_entries = [b"\x00" * 16]
    has_text_map = False
    for o in objs:
        for sym in o.symbols:
            if sym.st_bind == STB_LOCAL and sym.st_shndx < len(o.sections):
                sec = o.sections[sym.st_shndx]
                if not (sec.kept and (sec.sh_flags & SHF_EXECINSTR)):
                    continue
                if sym.name.startswith(("$t", "$d", "$a")):
                    m_lbl = sym.name[:2]
                    sym_entries.append(
                        struct.pack("<IIIBBH", strtab.add(m_lbl), sec.out_vma + sym.st_value, 0, 0, 0, 4)
                    )
                    has_text_map = True
                elif sym.st_type == STT_FUNC and sym.name:
                    sym_entries.append(
                        struct.pack("<IIIBBH", strtab.add(sym.name), sec.out_vma + sym.st_value, sym.st_size, STT_FUNC, 0, 4)
                    )
    if not has_text_map:
        text_vma = out_sec_meta[3][3]
        sym_entries.append(struct.pack("<IIIBBH", strtab.add("$t"), text_vma, 0, 0, 0, 4))
    first_global_sym = len(sym_entries)

    sec_name_to_shndx = {m[0]: i + 1 for i, m in enumerate(out_sec_meta)}
    for name in sorted(global_syms.keys()):
        svma, ssize, stype = global_syms[name]
        # Find owning output section index
        shndx = 4
        raw_addr = svma & ~1
        for m_i, (mname, _mt, _mf, mvma, msz) in enumerate(out_sec_meta):
            if msz > 0 and mvma <= raw_addr < mvma + msz:
                shndx = m_i + 1
                break
        noff = strtab.add(name)
        sym_entries.append(struct.pack("<IIIBBH", noff, svma, ssize, (STB_GLOBAL << 4) | stype, 0, shndx))

    symtab_blob = b"".join(sym_entries)

    elf_file = bytearray(file_off_load)
    elf_file.extend(flat_bin)

    symtab_off = align_up(len(elf_file), 4)
    elf_file.extend(b"\x00" * (symtab_off - len(elf_file)))
    elf_file.extend(symtab_blob)

    strtab_off = len(elf_file)
    elf_file.extend(strtab.buf)

    # Pre-register section names in `.shstrtab`
    sec_sh_names = [shstr.add(m[0]) for m in out_sec_meta]
    sh_symtab_name = shstr.add(".symtab")
    sh_strtab_name = shstr.add(".strtab")
    sh_shstr_name = shstr.add(".shstrtab")

    shstr_off = len(elf_file)
    elf_file.extend(shstr.buf)

    shoff = align_up(len(elf_file), 4)
    elf_file.extend(b"\x00" * (shoff - len(elf_file)))

    shdrs = [b"\x00" * 40]  # SHT_NULL
    for idx_m, (mname, mtype, mflags, mvma, msz) in enumerate(out_sec_meta):
        foff = file_off_load + (mvma - origin) if mtype == SHT_PROGBITS else file_off_load + len(flat_bin)
        align_v = 4096 if mname in (".a7r3_state", ".bss") else (64 if mname.startswith(".a7r3_") else 16)
        shdrs.append(struct.pack("<10I", sec_sh_names[idx_m], mtype, mflags, mvma, foff, msz, 0, 0, align_v, 0))

    sh_strtab_idx = len(shdrs) + 1
    shdrs.append(struct.pack("<10I", sh_symtab_name, SHT_SYMTAB, 0, 0, symtab_off, len(symtab_blob), sh_strtab_idx, first_global_sym, 4, 16))
    shdrs.append(struct.pack("<10I", sh_strtab_name, SHT_STRTAB, 0, 0, strtab_off, len(strtab.buf), 0, 0, 1, 0))
    sh_shstr_idx = len(shdrs)
    shdrs.append(struct.pack("<10I", sh_shstr_name, SHT_STRTAB, 0, 0, shstr_off, len(shstr.buf), 0, 0, 1, 0))

    elf_file.extend(b"".join(shdrs))

    # Write ELF32 header + 1 PT_LOAD program header (`paddr = 0x047EC000`)
    elf_file[0:16] = b"\x7fELF\x01\x01\x01\x00" + b"\x00" * 8
    struct.pack_into(
        "<HHIIIIIHHHHHH",
        elf_file,
        16,
        ET_EXEC,
        EM_ARM,
        1,
        entry_vma,
        52,
        shoff,
        EF_ARM_EABI_VER5,
        52,
        32,
        1,
        40,
        len(shdrs),
        sh_shstr_idx,
    )
    struct.pack_into(
        "<8I",
        elf_file,
        52,
        PT_LOAD,
        file_off_load,
        origin,
        origin - 0x60000000,  # PA = 0x047EC000
        len(flat_bin),
        memsz_total,
        PF_R | PF_W | PF_X,
        0x1000,
    )

    out_elf.write_bytes(elf_file)
    return {
        "bin_bytes": len(flat_bin),
        "memsz_bytes": memsz_total,
        "entry_vma": entry_vma,
    }


# ============================================================================
# 4. Deterministic Linker Pass 2: `im.elf` Pure-RAM `ET_DYN` Shared Object (`.so`)
# ============================================================================

def link_im_ram_so(obj_paths: list[Path], out_so: Path) -> dict[str, int]:
    objs = [parse_elf32_rel_obj(p) for p in obj_paths]

    # Separate pointer-free RX sections (`PT_LOAD[0]`) from RW / pointer-bearing sections (`PT_LOAD[1]`)
    # so `TEXTREL` is strictly 0!
    secs_With_abs_reloc: set[tuple[int, int]] = set()
    for o_i, o in enumerate(objs):
        for rel in o.relocs:
            if rel.r_type in (R_ARM_ABS32, R_ARM_TARGET1):
                secs_With_abs_reloc.add((o_i, rel.target_sec_idx))

    rx_text: list[tuple[ParsedObj, ObjSection]] = []
    rx_rostr: list[tuple[ParsedObj, ObjSection]] = []
    rw_init_arr: list[tuple[ParsedObj, ObjSection]] = []
    rw_relro: list[tuple[ParsedObj, ObjSection]] = []
    rw_data: list[tuple[ParsedObj, ObjSection]] = []
    rw_bss: list[tuple[ParsedObj, ObjSection]] = []

    for o_i, o in enumerate(objs):
        for sec in o.sections:
            if sec.size == 0 or not (sec.sh_flags & SHF_ALLOC):
                continue
            if sec.name.startswith((".ARM.exidx", ".ARM.extab", ".note", ".comment", ".llvm_addrsig")):
                continue
            if sec.sh_type == SHT_INIT_ARRAY or sec.name.startswith(".init_array"):
                rw_init_arr.append((o, sec))
            elif sec.sh_flags & SHF_EXECINSTR:
                rx_text.append((o, sec))
            elif sec.sh_type == SHT_NOBITS or sec.name == ".bss" or sec.name.startswith(".bss."):
                rw_bss.append((o, sec))
            elif not (sec.sh_flags & SHF_WRITE) and (o_i, sec.idx) not in secs_With_abs_reloc:
                rx_rostr.append((o, sec))
            elif not (sec.sh_flags & SHF_WRITE):
                rw_relro.append((o, sec))
            else:
                rw_data.append((o, sec))

    # Collect defined global symbols (names) & imported undefined symbols + GOT targets
    defined_names: set[str] = set()
    for o in objs:
        for sym in o.symbols:
            if sym.st_bind in (STB_GLOBAL, STB_WEAK) and sym.st_shndx != SHN_UNDEF:
                defined_names.add(sym.name)

    imported_funcs: list[str] = []
    got_keys: list[tuple[str, int, int]] = []  # ("ext", 0, name_idx) or ("sym", o_i, sym_idx)

    for o_i, o in enumerate(objs):
        for rel in o.relocs:
            tsec = o.sections[rel.target_sec_idx]
            if tsec.name.startswith((".ARM.exidx", ".ARM.extab")):
                continue
            sym = o.symbols[rel.sym_idx]
            if sym.st_shndx == SHN_UNDEF and sym.name not in defined_names:
                if rel.r_type in (R_ARM_THM_CALL, R_ARM_THM_JUMP24):
                    if sym.name not in imported_funcs:
                        imported_funcs.append(sym.name)
                elif rel.r_type == R_ARM_GOT_PREL:
                    key = ("ext", 0, sym.name)
                    if key not in got_keys:
                        got_keys.append(key)
                else:
                    raise ValueError(f"Unsupported external relocation {rel.r_type} on {sym.name}")
            elif rel.r_type == R_ARM_GOT_PREL:
                key = ("def", 0, sym.name) if sym.st_bind in (STB_GLOBAL, STB_WEAK) else ("def", o_i, f"{o_i}:{sym.idx}")
                if key not in got_keys:
                    got_keys.append(key)

    # Count `R_ARM_RELATIVE` entries needed in `.rel.dyn`:
    #   - Every `R_ARM_ABS32` / `R_ARM_TARGET1` in `rw_init_arr`, `rw_relro`, `rw_data`
    #   - Every `"def"` GOT entry in `got_keys`
    num_abs_relocs = sum(
        1
        for o in objs
        for rel in o.relocs
        if rel.r_type in (R_ARM_ABS32, R_ARM_TARGET1)
        and not o.sections[rel.target_sec_idx].name.startswith((".ARM.exidx", ".ARM.extab"))
    )
    num_rel_dyn = num_abs_relocs + len(got_keys)
    num_rel_plt = len(imported_funcs)

    # Build `.dynstr` & `.dynsym` (imported symbols first, then exported globals)
    dynstr = StrTabBuilder()
    needed_libs = ["libc.so.6", "libdl.so.2", "libpthread.so.0"]
    needed_offs = [dynstr.add(lib) for lib in needed_libs]
    soname_off = dynstr.add("a7r3_craw_tab7_ram.so")

    # Collect exported globals metadata placeholder (values filled once VMAs are assigned)
    exported_names = sorted(defined_names)
    dynsym_names: list[tuple[str, bool]] = []  # (name, is_import)
    for fn in imported_funcs:
        dynsym_names.append((fn, True))
    for k in got_keys:
        if k[0] == "ext" and (k[2], True) not in dynsym_names:
            dynsym_names.append((k[2], True))
    for ex in exported_names:
        dynsym_names.append((ex, False))

    dynsym_index: dict[str, int] = {}
    for idx_d, (nm, _imp) in enumerate(dynsym_names, start=1):
        dynstr.add(nm)
        dynsym_index[nm] = idx_d

    num_dynsyms = 1 + len(dynsym_names)  # +1 for STN_UNDEF
    nbucket = max(17, num_dynsyms)
    hash_size = (2 + nbucket + num_dynsyms) * 4
    dynsym_size = num_dynsyms * 16
    dynstr_size = len(dynstr.buf)
    reldyn_size = num_rel_dyn * 8
    relplt_size = num_rel_plt * 8
    plt_size = (20 + num_rel_plt * 16) if num_rel_plt > 0 else 0

    # Layout `PT_LOAD[0]` (`vaddr = 0x0`, `R-X`)
    phdr_off = 52
    num_phdrs = 4  # LOAD[0], LOAD[1], DYNAMIC, GNU_STACK
    cur = phdr_off + num_phdrs * 32

    hash_vma = align_up(cur, 4); cur = hash_vma + hash_size
    dynsym_vma = align_up(cur, 4); cur = dynsym_vma + dynsym_size
    dynstr_vma = cur; cur = dynstr_vma + dynstr_size
    # CRITICAL FOR `glibc 2.11.2`: `.rel.dyn` and `.rel.plt` are 100% CONTIGUOUS!
    reldyn_vma = align_up(cur, 4); cur = reldyn_vma + reldyn_size
    relplt_vma = cur; cur = relplt_vma + relplt_size
    assert reldyn_vma + reldyn_size == relplt_vma, "DT_REL + DT_RELSZ must equal DT_JMPREL!"

    plt_vma = align_up(cur, 4); cur = plt_vma + plt_size
    text_vma = align_up(cur, 16); cur = text_vma
    for _o, sec in rx_text:
        cur = align_up(cur, max(4, sec.sh_addralign))
        sec.out_vma = cur
        sec.kept = True
        cur += sec.size
    text_end = cur

    rostr_vma = align_up(cur, 4); cur = rostr_vma
    for _o, sec in rx_rostr:
        cur = align_up(cur, sec.sh_addralign)
        sec.out_vma = cur
        sec.kept = True
        cur += sec.size
    load0_filesz = cur

    # Layout `PT_LOAD[1]` (`RW-`, file offset page-aligned to 4KB, VMA congruent mod `0x8000`!)
    load1_foff = align_up(load0_filesz, 0x1000)
    load1_vma = load1_foff + 0x8000  # Exact `+0x8000` congruence matching Sony `libObj.so`!
    cur_vma = load1_vma

    init_arr_vma = align_up(cur_vma, 4); cur_vma = init_arr_vma
    for _o, sec in rw_init_arr:
        cur_vma = align_up(cur_vma, 4)
        sec.out_vma = cur_vma
        sec.kept = True
        cur_vma += sec.size
    init_arr_size = cur_vma - init_arr_vma

    relro_vma = align_up(cur_vma, 8); cur_vma = relro_vma
    for _o, sec in rw_relro:
        cur_vma = align_up(cur_vma, sec.sh_addralign)
        sec.out_vma = cur_vma
        sec.kept = True
        cur_vma += sec.size
    relro_end = cur_vma

    # Reserve `.dynamic` (up to 24 tags * 8B = 192B) & `.got` (`(3 + num_rel_plt + len(got_keys)) * 4`)
    dyn_entries_count = (
        len(needed_offs)
        + 1  # SONAME
        + (2 if init_arr_size > 0 else 0)  # INIT_ARRAY, INIT_ARRAYSZ
        + 5  # HASH, STRTAB, SYMTAB, STRSZ, SYMENT
        + (4 if num_rel_plt > 0 else 0)  # PLTGOT, PLTRELSZ, PLTREL, JMPREL
        + (3 if num_rel_dyn > 0 else 0)  # REL, RELSZ, RELENT
        + 2  # BIND_NOW, NULL
    )
    dynamic_vma = align_up(cur_vma, 4); cur_vma = dynamic_vma + dyn_entries_count * 8
    got_vma = align_up(cur_vma, 4)
    got_words = 3 + num_rel_plt + len(got_keys)
    cur_vma = got_vma + got_words * 4

    data_vma = align_up(cur_vma, 16); cur_vma = data_vma
    for _o, sec in rw_data:
        cur_vma = align_up(cur_vma, min(sec.sh_addralign, 4096))
        sec.out_vma = cur_vma
        sec.kept = True
        cur_vma += sec.size
    load1_filesz = cur_vma - load1_vma

    bss_vma = align_up(cur_vma, 16); cur_vma = bss_vma
    for _o, sec in rw_bss:
        cur_vma = align_up(cur_vma, min(sec.sh_addralign, 4096))
        sec.out_vma = cur_vma
        sec.kept = True
        cur_vma += sec.size
    load1_memsz = cur_vma - load1_vma

    # Resolve all defined global & local symbols now that every section has its final `out_vma`
    def_globals: dict[str, tuple[int, int, int]] = {}
    def_binds: dict[str, int] = {}
    local_defs: dict[str, int] = {}
    for o_i, o in enumerate(objs):
        for sym in o.symbols:
            if sym.st_shndx == SHN_COMMON:
                raise ValueError(f"Unexpected COMMON symbol {sym.name} in {o.path.name} (compile with -fno-common)")
            if sym.st_shndx in (SHN_UNDEF, SHN_ABS):
                continue
            sec = o.sections[sym.st_shndx]
            if not sec.kept:
                continue
            svma = sec.out_vma + sym.st_value
            local_defs[f"{o_i}:{sym.idx}"] = svma
            if sym.st_bind in (STB_GLOBAL, STB_WEAK):
                if sym.name in def_globals:
                    prev_bind = def_binds[sym.name]
                    if prev_bind == STB_GLOBAL and sym.st_bind == STB_GLOBAL:
                        raise ValueError(f"Duplicate global symbol '{sym.name}' in {o.path.name}")
                    if prev_bind == STB_GLOBAL and sym.st_bind == STB_WEAK:
                        continue
                def_globals[sym.name] = (svma, sym.st_size, sym.st_type)
                def_binds[sym.name] = sym.st_bind

    # Build `.got`, `.rel.dyn`, `.rel.plt`, and `.plt`
    got_buf = bytearray(got_words * 4)
    struct.pack_into("<III", got_buf, 0, dynamic_vma, 0, 0)

    rel_plt_entries: list[bytes] = []
    plt_buf = bytearray(plt_size)
    plt_thumb_entry: dict[str, int] = {}

    if num_rel_plt > 0:
        # PLT[0] lazy resolver header (20 bytes)
        d0 = got_vma - (plt_vma + 16)
        struct.pack_into(
            "<5I",
            plt_buf,
            0,
            0xE52DE004,  # str lr, [sp, #-4]!
            0xE59FE004,  # ldr lr, [pc, #4]
            0xE08FE00E,  # add lr, pc, lr
            0xE5BEF008,  # ldr pc, [lr, #8]!
            d0 & 0xFFFFFFFF,
        )
        for k_i, fn_name in enumerate(imported_funcs):
            slot_off = 20 + k_i * 16
            slot_vma = plt_vma + slot_off
            arm_vma = slot_vma + 4
            g_slot_vma = got_vma + (3 + k_i) * 4

            # Initialize GOT[3+k] to PLT[0] for lazy binding compatibility
            struct.pack_into("<I", got_buf, (3 + k_i) * 4, plt_vma)
            rel_plt_entries.append(
                struct.pack("<II", g_slot_vma, (dynsym_index[fn_name] << 8) | R_ARM_JUMP_SLOT)
            )

            # +0x00: Thumb-2 interworking veneer `bx pc; nop` (`0x4778, 0x46c0` — identical to `libObj.so`)
            struct.pack_into("<HH", plt_buf, slot_off, 0x4778, 0x46C0)
            delta = g_slot_vma - (arm_vma + 8)
            assert 0 <= delta < (1 << 28), f"PLT delta out of 28-bit positive range: {hex(delta)}"
            w0 = 0xE28FC600 | ((delta >> 20) & 0xFF)
            w1 = 0xE28CCA00 | ((delta >> 12) & 0xFF)
            w2 = 0xE5BCF000 | (delta & 0xFFF)
            struct.pack_into("<III", plt_buf, slot_off + 4, w0, w1, w2)
            plt_thumb_entry[fn_name] = slot_vma | 1

    rel_dyn_entries: list[bytes] = []
    got_key_vma: dict[tuple[str, int, str], int] = {}
    for g_i, key in enumerate(got_keys):
        g_idx = 3 + num_rel_plt + g_i
        g_slot_vma = got_vma + g_idx * 4
        got_key_vma[key] = g_slot_vma
        if key[0] == "ext":
            rel_dyn_entries.append(
                struct.pack("<II", g_slot_vma, (dynsym_index[key[2]] << 8) | R_ARM_GLOB_DAT)
            )
        else:
            target_vma = def_globals[key[2]][0] if key[2] in def_globals else local_defs[key[2]]
            struct.pack_into("<I", got_buf, g_idx * 4, target_vma)
            rel_dyn_entries.append(struct.pack("<II", g_slot_vma, R_ARM_RELATIVE))

    # Apply PIC relocations across all kept sections
    for o_i, o in enumerate(objs):
        for rel in o.relocs:
            tsec = o.sections[rel.target_sec_idx]
            if not tsec.kept or rel.r_type in (R_ARM_NONE, R_ARM_PREL31):
                continue
            P = tsec.out_vma + rel.r_offset
            assert 0 <= rel.r_offset <= len(tsec.data) - 4, (
                f"Relocation offset {hex(rel.r_offset)} out of bounds in {o.path.name}:{tsec.name}"
            )
            sym = o.symbols[rel.sym_idx]

            if rel.r_type == R_ARM_GOT_PREL:
                if sym.st_shndx == SHN_UNDEF and sym.name not in def_globals:
                    key = ("ext", 0, sym.name)
                else:
                    key = ("def", 0, sym.name) if sym.st_bind in (STB_GLOBAL, STB_WEAK) else ("def", o_i, f"{o_i}:{sym.idx}")
                addend = struct.unpack_from("<i", tsec.data, rel.r_offset)[0]
                val = (got_key_vma[key] + addend - P) & 0xFFFFFFFF
                struct.pack_into("<I", tsec.data, rel.r_offset, val)
                continue

            # Resolve target symbol VMA & st_type (internal or PLT)
            if sym.st_shndx == SHN_UNDEF:
                if sym.name in def_globals:
                    S = def_globals[sym.name][0]
                    st_type = def_globals[sym.name][2]
                elif sym.name in plt_thumb_entry:
                    S = plt_thumb_entry[sym.name]
                    st_type = STT_FUNC
                else:
                    raise ValueError(f"Unresolved symbol {sym.name}")
            elif sym.st_type == STT_SECTION:
                osec = o.sections[sym.st_shndx]
                S = osec.out_vma
                st_type = STT_SECTION
            else:
                S = o.sections[sym.st_shndx].out_vma + sym.st_value
                st_type = sym.st_type

            s_base, t_bit = _arm_sym_addr_t(S, st_type)
            if rel.r_type in (R_ARM_ABS32, R_ARM_TARGET1):
                assert P >= load1_vma, f"TEXTREL forbidden: R_ARM_ABS32 at {hex(P)} in R-X segment!"
                addend = struct.unpack_from("<i", tsec.data, rel.r_offset)[0]
                val = ((s_base + addend) | t_bit) & 0xFFFFFFFF
                struct.pack_into("<I", tsec.data, rel.r_offset, val)
                rel_dyn_entries.append(struct.pack("<II", P, R_ARM_RELATIVE))
            elif rel.r_type == R_ARM_REL32:
                addend = struct.unpack_from("<i", tsec.data, rel.r_offset)[0]
                val = (((s_base + addend) | t_bit) - P) & 0xFFFFFFFF
                struct.pack_into("<I", tsec.data, rel.r_offset, val)
            elif rel.r_type in (R_ARM_THM_CALL, R_ARM_THM_JUMP24):
                _patch_thumb2_branch24(tsec.data, rel.r_offset, P, S, rel.r_type)
            else:
                raise ValueError(f"Unexpected PIC relocation {rel.r_type} in {o.path.name}")

    assert len(rel_dyn_entries) == num_rel_dyn

    # Helper to map `.so` VMA to exact diagnostic section index in `sh_specs` (1-based):
    #   1:.hash 2:.dynsym 3:.dynstr 4:.rel.dyn 5:.rel.plt 6:.plt 7:.text 8:.rodata
    #   9:.init_array 10:.data.rel.ro 11:.dynamic 12:.got 13:.data 14:.bss
    def vma_to_so_shndx(vma_with_t: int) -> int:
        addr = vma_with_t & ~1
        if addr < rostr_vma:
            return 7  # .text
        if addr < load0_filesz:
            return 8  # .rodata
        if addr < dynamic_vma:
            return 10  # .data.rel.ro
        if addr >= bss_vma:
            return 14  # .bss
        return 13  # .data

    # Build `.dynsym` & SysV `.hash`
    dynsym_buf = bytearray(b"\x00" * 16)
    buckets_arr = [0] * nbucket
    chains_arr = [0] * num_dynsyms

    for sym_i, (nm, is_imp) in enumerate(dynsym_names, start=1):
        noff = dynstr.offsets[nm]
        if is_imp:
            svma, ssz, stype, shndx = 0, 0, STT_FUNC, SHN_UNDEF
        else:
            svma, ssz, stype = def_globals[nm]
            shndx = vma_to_so_shndx(svma)
        dynsym_buf.extend(
            struct.pack("<IIIBBH", noff, svma, ssz, (STB_GLOBAL << 4) | stype, 0, shndx)
        )
        b_idx = sysv_elf_hash(nm.encode("utf-8")) % nbucket
        chains_arr[sym_i] = buckets_arr[b_idx]
        buckets_arr[b_idx] = sym_i

    hash_buf = struct.pack(f"<II{nbucket}I{num_dynsyms}I", nbucket, num_dynsyms, *buckets_arr, *chains_arr)

    # Build `.dynamic` (strictly NO `DT_RELCOUNT`!)
    dyn_pairs: list[tuple[int, int]] = [(DT_NEEDED, off) for off in needed_offs]
    dyn_pairs.append((DT_SONAME, soname_off))
    if init_arr_size > 0:
        dyn_pairs.extend([(DT_INIT_ARRAY, init_arr_vma), (DT_INIT_ARRAYSZ, init_arr_size)])
    dyn_pairs.extend([
        (DT_HASH, hash_vma),
        (DT_STRTAB, dynstr_vma),
        (DT_SYMTAB, dynsym_vma),
        (DT_STRSZ, dynstr_size),
        (DT_SYMENT, 16),
    ])
    if num_rel_plt > 0:
        dyn_pairs.extend([
            (DT_PLTGOT, got_vma),
            (DT_PLTRELSZ, relplt_size),
            (DT_PLTREL, DT_REL),
            (DT_JMPREL, relplt_vma),
        ])
    if num_rel_dyn > 0:
        dyn_pairs.extend([
            (DT_REL, reldyn_vma),
            (DT_RELSZ, reldyn_size),
            (DT_RELENT, 8),
        ])
    dyn_pairs.extend([(DT_BIND_NOW, 0), (DT_NULL, 0)])
    assert len(dyn_pairs) == dyn_entries_count
    dyn_buf = b"".join(struct.pack("<II", t, v) for t, v in dyn_pairs)

    # Assemble final `.so` file image + section header table (so `llvm-objdump` / `nm` inspect cleanly!)
    so_buf = bytearray(load1_foff + load1_filesz)
    so_buf[hash_vma : hash_vma + hash_size] = hash_buf
    so_buf[dynsym_vma : dynsym_vma + dynsym_size] = dynsym_buf
    so_buf[dynstr_vma : dynstr_vma + dynstr_size] = dynstr.buf
    reldyn_blob = b"".join(rel_dyn_entries)
    relplt_blob = b"".join(rel_plt_entries)
    so_buf[reldyn_vma : reldyn_vma + reldyn_size] = reldyn_blob
    so_buf[relplt_vma : relplt_vma + relplt_size] = relplt_blob
    so_buf[plt_vma : plt_vma + plt_size] = plt_buf

    for _o, sec in rx_text + rx_rostr:
        so_buf[sec.out_vma : sec.out_vma + sec.size] = sec.data

    def vma_to_foff1(vma: int) -> int:
        return load1_foff + (vma - load1_vma)

    for _o, sec in rw_init_arr + rw_relro + rw_data:
        fo = vma_to_foff1(sec.out_vma)
        so_buf[fo : fo + sec.size] = sec.data

    dyn_foff = vma_to_foff1(dynamic_vma)
    so_buf[dyn_foff : dyn_foff + len(dyn_buf)] = dyn_buf
    got_foff = vma_to_foff1(got_vma)
    so_buf[got_foff : got_foff + len(got_buf)] = got_buf

    # Add local `.symtab` with exact `$a` / `$t` / `$d` mapping symbols so `llvm-objdump -d`
    # disassembles `.plt` as ARM, `.text` as Thumb-2, and inline literal pools as `.word`!
    symstr = StrTabBuilder()
    lsyms = [b"\x00" * 16]
    if plt_size > 0:
        lsyms.append(struct.pack("<IIIBBH", symstr.add("$a"), plt_vma + 0, 0, 0, 0, 6))
        lsyms.append(struct.pack("<IIIBBH", symstr.add("$d"), plt_vma + 16, 0, 0, 0, 6))
        for k_i in range(num_rel_plt):
            s_vma = plt_vma + 20 + k_i * 16
            lsyms.append(struct.pack("<IIIBBH", symstr.add("$t"), s_vma, 0, 0, 0, 6))
            lsyms.append(struct.pack("<IIIBBH", symstr.add("$a"), s_vma + 4, 0, 0, 0, 6))
    has_so_map = False
    for o in objs:
        for sym in o.symbols:
            if sym.st_bind == STB_LOCAL and sym.st_shndx < len(o.sections):
                sec = o.sections[sym.st_shndx]
                if not (sec.kept and (sec.sh_flags & SHF_EXECINSTR)):
                    continue
                if sym.name.startswith(("$t", "$d", "$a")):
                    lsyms.append(
                        struct.pack("<IIIBBH", symstr.add(sym.name[:2]), sec.out_vma + sym.st_value, 0, 0, 0, 7)
                    )
                    has_so_map = True
                elif sym.st_type == STT_FUNC and sym.name:
                    lsyms.append(
                        struct.pack("<IIIBBH", symstr.add(sym.name), sec.out_vma + sym.st_value, sym.st_size, STT_FUNC, 0, 7)
                    )
    if not has_so_map:
        lsyms.append(struct.pack("<IIIBBH", symstr.add("$t"), text_vma, 0, 0, 0, 7))
    first_glob_lsym = len(lsyms)
    for ex in exported_names:
        svma, ssz, stype = def_globals[ex]
        sh_i = vma_to_so_shndx(svma)
        lsyms.append(struct.pack("<IIIBBH", symstr.add(ex), svma, ssz, (STB_GLOBAL << 4) | stype, 0, sh_i))
    lsym_blob = b"".join(lsyms)

    lsym_off = align_up(len(so_buf), 4)
    so_buf.extend(b"\x00" * (lsym_off - len(so_buf)))
    so_buf.extend(lsym_blob)
    lstr_off = len(so_buf)
    so_buf.extend(symstr.buf)

    shstr = StrTabBuilder()
    sh_specs = [
        (".hash", SHT_HASH, SHF_ALLOC, hash_vma, hash_vma, hash_size, 2, 0, 4, 4),
        (".dynsym", SHT_DYNSYM, SHF_ALLOC, dynsym_vma, dynsym_vma, dynsym_size, 3, 1, 4, 16),
        (".dynstr", SHT_STRTAB, SHF_ALLOC, dynstr_vma, dynstr_vma, dynstr_size, 0, 0, 1, 0),
        (".rel.dyn", SHT_REL, SHF_ALLOC, reldyn_vma, reldyn_vma, reldyn_size, 2, 0, 4, 8),
        (".rel.plt", SHT_REL, SHF_ALLOC, relplt_vma, relplt_vma, relplt_size, 2, 12, 4, 8),
        (".plt", SHT_PROGBITS, SHF_ALLOC | SHF_EXECINSTR, plt_vma, plt_vma, plt_size, 0, 0, 4, 4),
        (".text", SHT_PROGBITS, SHF_ALLOC | SHF_EXECINSTR, text_vma, text_vma, text_end - text_vma, 0, 0, 16, 0),
        (".rodata", SHT_PROGBITS, SHF_ALLOC, rostr_vma, rostr_vma, load0_filesz - rostr_vma, 0, 0, 4, 0),
        (".init_array", SHT_INIT_ARRAY, SHF_ALLOC | SHF_WRITE, init_arr_vma, vma_to_foff1(init_arr_vma), init_arr_size, 0, 0, 4, 4),
        (".data.rel.ro", SHT_PROGBITS, SHF_ALLOC | SHF_WRITE, relro_vma, vma_to_foff1(relro_vma), relro_end - relro_vma, 0, 0, 8, 0),
        (".dynamic", SHT_DYNAMIC, SHF_ALLOC | SHF_WRITE, dynamic_vma, dyn_foff, len(dyn_buf), 3, 0, 4, 8),
        (".got", SHT_PROGBITS, SHF_ALLOC | SHF_WRITE, got_vma, got_foff, len(got_buf), 0, 0, 4, 4),
        (".data", SHT_PROGBITS, SHF_ALLOC | SHF_WRITE, data_vma, vma_to_foff1(data_vma), (load1_vma + load1_filesz) - data_vma, 0, 0, 16, 0),
        (".bss", SHT_NOBITS, SHF_ALLOC | SHF_WRITE, bss_vma, load1_foff + load1_filesz, (load1_vma + load1_memsz) - bss_vma, 0, 0, 16, 0),
    ]
    sh_name_offs = [shstr.add(s[0]) for s in sh_specs]
    nm_symtab = shstr.add(".symtab")
    nm_strtab = shstr.add(".strtab")
    nm_shstr = shstr.add(".shstrtab")

    shstr_off = len(so_buf)
    so_buf.extend(shstr.buf)
    shoff = align_up(len(so_buf), 4)
    so_buf.extend(b"\x00" * (shoff - len(so_buf)))

    shdrs = [b"\x00" * 40]
    for i_s, sp in enumerate(sh_specs):
        shdrs.append(struct.pack("<10I", sh_name_offs[i_s], *sp[1:]))
    lstr_shndx = len(shdrs) + 1
    shdrs.append(struct.pack("<10I", nm_symtab, SHT_SYMTAB, 0, 0, lsym_off, len(lsym_blob), lstr_shndx, first_glob_lsym, 4, 16))
    shdrs.append(struct.pack("<10I", nm_strtab, SHT_STRTAB, 0, 0, lstr_off, len(symstr.buf), 0, 0, 1, 0))
    shstr_shndx = len(shdrs)
    shdrs.append(struct.pack("<10I", nm_shstr, SHT_STRTAB, 0, 0, shstr_off, len(shstr.buf), 0, 0, 1, 0))
    so_buf.extend(b"".join(shdrs))

    # Write ELF32 header + 4 Program Headers
    so_buf[0:16] = b"\x7fELF\x01\x01\x01\x00" + b"\x00" * 8
    struct.pack_into(
        "<HHIIIIIHHHHHH",
        so_buf,
        16,
        ET_DYN,
        EM_ARM,
        1,
        0,
        phdr_off,
        shoff,
        EF_ARM_EABI_VER5,
        52,
        32,
        num_phdrs,
        40,
        len(shdrs),
        shstr_shndx,
    )
    struct.pack_into("<8I", so_buf, phdr_off + 0, PT_LOAD, 0, 0, 0, load0_filesz, load0_filesz, PF_R | PF_X, 0x8000)
    struct.pack_into("<8I", so_buf, phdr_off + 32, PT_LOAD, load1_foff, load1_vma, load1_vma, load1_filesz, load1_memsz, PF_R | PF_W, 0x8000)
    struct.pack_into("<8I", so_buf, phdr_off + 64, PT_DYNAMIC, dyn_foff, dynamic_vma, dynamic_vma, len(dyn_buf), len(dyn_buf), PF_R | PF_W, 4)
    struct.pack_into("<8I", so_buf, phdr_off + 96, PT_GNU_STACK, 0, 0, 0, 0, 0, PF_R | PF_W, 4)

    out_so.write_bytes(so_buf)
    return {
        "so_bytes": len(so_buf),
        "exports": len(exported_names),
        "imports": len(imported_funcs),
    }


# ============================================================================
# 5. Full Build Driver & Self-Test
# ============================================================================

def check_zero_forbidden_insns(objdump: str, binary_paths: list[Path]) -> None:
    import re
    forbidden = (
        "vmov", "vldr", "vstr", "vpush", "vpop", "vld", "vst",
        "vadd", "vsub", "vmul", "vdiv", "vcmp", "vcvt", "vmrs", "vmsr", "vneg", "vabs",
        "udiv", "sdiv", "ldrex", "strex",
    )
    for bpath in binary_paths:
        dis = subprocess.check_output(
            [objdump, "-d", "--section=.text", "--mcpu=cortex-a9", str(bpath)],
            text=True,
        )
        fn_calls: dict[str, set[str]] = {}
        cur_fn: str | None = None
        for line in dis.splitlines():
            if "<unknown>" in line:
                raise AssertionError(f"Undecoded <unknown> instruction in .text of {bpath}: {line}")
            m_fn = re.match(r"^[0-9a-f]+\s+<([^>]+)>:", line)
            if m_fn:
                cur_fn = m_fn.group(1)
                fn_calls.setdefault(cur_fn, set())
                continue
            parts = line.split("\t")
            if len(parts) >= 3:
                mnem = parts[2].split()[0].lower()
                if any(mnem.startswith(f) for f in forbidden):
                    raise AssertionError(f"Forbidden instruction '{mnem}' in {bpath}: {line}")
                if bpath.suffix == ".so" and mnem.startswith(("ldrd", "strd")) and "[sp" not in parts[2].lower():
                    raise AssertionError(f"Forbidden non-stack LDRD/STRD in {bpath}: {line}")
                if cur_fn is not None:
                    m_bl = re.search(r"\b(?:bl|b\.w)\s+0x[0-9a-f]+\s+<([^+>]+)>", line)
                    if m_bl:
                        fn_calls[cur_fn].add(m_bl.group(1))
        # Prove the static call graph in `.text` is a 100% acyclic DAG (zero direct/mutual recursion)!
        visiting: set[str] = set()
        visited: set[str] = set()
        def dfs(fn: str) -> None:
            if fn in visited or fn not in fn_calls:
                return
            if fn in visiting:
                raise AssertionError(f"Static recursion / call-graph cycle detected at '{fn}' in {bpath}!")
            visiting.add(fn)
            for callee in fn_calls[fn]:
                dfs(callee)
            visiting.remove(fn)
            visited.add(fn)
        for fn in list(fn_calls):
            dfs(fn)


def build_full_artifacts(out_dir: Path = BUILD_DIR, quiet: bool = False) -> int:
    clang = find_llvm_tool("clang") or "clang"
    objdump = find_llvm_tool("llvm-objdump")
    if not objdump:
        raise RuntimeError("llvm-objdump not found")

    out_dir.mkdir(parents=True, exist_ok=True)

    # 1. Compile & link `LIRO` resident cave (`build/a7r3_liro_cave_v310.elf` + `.bin`)
    liro_flags = [
        clang, "--target=armv7-none-eabi", "-mcpu=cortex-a9", "-mthumb",
        "-mfloat-abi=soft", "-mfpu=none", "-mno-unaligned-access",
        "-fno-common", "-ffreestanding", "-fno-builtin", "-DA7R3_FREESTANDING_BUILD",
        "-std=c11", "-Os", "-Wall", "-Wextra", "-Werror", "-Wpedantic",
        "-Wframe-larger-than=256", f"-I{REPO_ROOT / 'include'}",
    ]
    rec_o = out_dir / "a7r3_craw_recorder_cave.o"
    plat_o = out_dir / "a7r3_platform_r3_v310_cave.o"
    subprocess.run(liro_flags + ["-c", str(REPO_ROOT / "src/a7r3_craw_recorder.c"), "-o", str(rec_o)], check=True)
    subprocess.run(liro_flags + ["-c", str(REPO_ROOT / "src/a7r3_platform_r3_v310.c"), "-o", str(plat_o)], check=True)

    cave_elf = out_dir / "a7r3_liro_cave_v310.elf"
    cave_bin = out_dir / "a7r3_liro_cave_v310.bin"
    cave_info = link_liro_cave([rec_o, plat_o], cave_elf, cave_bin)

    raw_bin = cave_bin.read_bytes()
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
    ) = struct.unpack_from("<8s10I", raw_bin, 0)
    assert magic == b"A7R3MOD2" and abi_ver == 2, f"Bad cave header magic/version: {magic!r}"
    assert cave_base == 0x647EC000 and ring_pa == 0x047EC040 and ring_vma == 0x647EC040
    assert def_slot_vma == 0x6467B0D8 and def_orig_vma == 0x63BFE933
    assert (
        (isr_vma & 1) == 1
        and (tick_vma & 1) == 1
        and (hook_vma & 1) == 1
        and (boot_def_vma & 1) == 1
    ), "Cave entry VMAs must have Thumb bit 0 set!"

    # 2. Compile & link `im.elf` Pure-RAM `.so` (`build/a7r3_craw_tab7_ram.so`)
    pic_flags = [
        clang, "--target=armv7-unknown-linux-gnueabi", "-mcpu=cortex-a5", "-mthumb",
        "-mfloat-abi=soft", "-mfpu=none", "-mno-unaligned-access", "-fPIC",
        "-fno-common", "-ffreestanding", "-fno-builtin", "-DA7R3_FREESTANDING_BUILD",
        "-std=c11", "-Os", "-Wall", "-Wextra", "-Werror", "-Wpedantic",
        "-Wframe-larger-than=256", f"-I{REPO_ROOT / 'include'}",
    ]
    pic_objs: list[Path] = []
    for src_name in ("a7r3_craw_recorder.c", "a7r3_platform_r3_v310.c", "a7r3_tab7_addon.c"):
        po = out_dir / src_name.replace(".c", "_pic.o")
        subprocess.run(pic_flags + ["-c", str(REPO_ROOT / "src" / src_name), "-o", str(po)], check=True)
        pic_objs.append(po)

    so_out = out_dir / "a7r3_craw_tab7_ram.so"
    so_info = link_im_ram_so(pic_objs, so_out)

    # 3. Verify ZERO `DT_RELCOUNT`, ZERO `TEXTREL`, and ZERO forbidden instructions in final linked outputs!
    has_relcnt, rval = inspect_elf32_dt_relcount(so_out.read_bytes())
    assert not has_relcnt, f"FATAL: {so_out} contains DT_RELCOUNT={rval}!"
    dyn_dump = subprocess.check_output([objdump, "-p", str(so_out)], text=True)
    assert "RELCOUNT" not in dyn_dump and "TEXTREL" not in dyn_dump, f"Bad dynamic tags in {so_out}:\n{dyn_dump}"
    check_zero_forbidden_insns(objdump, [cave_elf, so_out])

    if not quiet:
        print(
            f"  [OK] {cave_bin.name} ({cave_info['bin_bytes']:,} B file / {cave_info['memsz_bytes']:,} B RAM, "
            f"tick=0x{tick_vma:08X}, hook=0x{hook_vma:08X})\n"
            f"  [OK] {so_out.name} ({so_info['so_bytes']:,} B, {so_info['exports']} exports, "
            f"DT_REL+DT_RELSZ==DT_JMPREL, DT_RELCOUNT=0, zero NEON)"
        )
    return 0


def run_self_test() -> int:
    print("[Artifact Builder] Building & auditing final ARMv7 Pure-RAM `.bin` & `.so` artifacts...")
    # 1. Verify DT_RELCOUNT scrubber on synthetic poisoned ELF32
    buf = bytearray(256)
    buf[0:7] = b"\x7fELF\x01\x01\x01"
    struct.pack_into("<HHIIIIIHHHHHH", buf, 16, ET_DYN, EM_ARM, 1, 0, 52, 0, EF_ARM_EABI_VER5, 52, 32, 1, 0, 0, 0)
    struct.pack_into("<8I", buf, 52, PT_DYNAMIC, 128, 0x1000, 0x1000, 32, 32, 6, 4)
    struct.pack_into("<II", buf, 128, DT_RELCOUNT, 3)
    struct.pack_into("<II", buf, 136, DT_NULL, 0)
    bad, val = inspect_elf32_dt_relcount(bytes(buf))
    assert bad and val == 3
    assert scrub_elf32_dt_relcount(buf) == 1
    assert not inspect_elf32_dt_relcount(bytes(buf))[0]

    # 1b. Verify ARM IHI 0044F odd-addressed `.rodata.str1.1` (`STT_SECTION`/`STT_OBJECT`) relocations
    #     NEVER misinterpret bit 0 as a Thumb function bit (regression guard against off-by-1 string bugs!)
    sb_sec, t_sec = _arm_sym_addr_t(0x6979, STT_SECTION)
    assert (sb_sec, t_sec) == (0x6979, 0) and (((sb_sec + 63) | t_sec) & 0xFFFFFFFF) == 0x69B8
    sb_fn, t_fn = _arm_sym_addr_t(0x647F1001, STT_FUNC)
    assert (sb_fn, t_fn) == (0x647F1000, 1) and (((sb_fn + 0) | t_fn) & 0xFFFFFFFF) == 0x647F1001
    # Verify MOVT carry across 64KB boundary for odd data symbol `0x647EFFFF + 1 -> 0x647F0000`
    movt_insn = bytearray(struct.pack("<HH", 0xF2C0, 0x0001))  # movt r0, #1 (addend = +1)
    _patch_thumb2_movw_movt(movt_insn, 0, 0x647EFFFF, STT_OBJECT, is_movt=True)
    hw1, hw2 = struct.unpack_from("<HH", movt_insn, 0)
    imm16_out = ((hw1 & 0xF) << 12) | (((hw1 >> 10) & 1) << 11) | (((hw2 >> 12) & 0x7) << 8) | (hw2 & 0xFF)
    assert imm16_out == 0x647F, f"MOVT odd-data carry failed: got {hex(imm16_out)}"

    # 2. Build actual production camera artifacts into `build/` and verify with `llvm-objdump`!
    return build_full_artifacts(BUILD_DIR, quiet=False)


def main() -> None:
    ap = argparse.ArgumentParser(description="Build & audit ILCE-7RM3 v3.10 Pure-RAM camera artifacts")
    ap.add_argument("--self-test", action="store_true", help="Run DT_RELCOUNT unit test + full artifact build")
    ap.add_argument("--out-dir", type=Path, default=BUILD_DIR, help="Output directory (default: build/)")
    args = ap.parse_args()
    if args.self_test:
        sys.exit(run_self_test())
    sys.exit(build_full_artifacts(args.out_dir))


if __name__ == "__main__":
    main()
