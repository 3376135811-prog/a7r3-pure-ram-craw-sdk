#!/usr/bin/env python3
"""
Sony α7R III (ILCE-7RM3) Plan-A 2.6K 12-bit cRAW (encType=2) Stream Unpacker
============================================================================
Dedicated macOS / cross-platform post-processing tool for Plan A:
  - Sensor Readout : IMX251 driveMode 0x17 (23.976/29.97p) / 0x18 (25.00p),
                     SLVS-EC DataType 0x2c (True 12-bit ADC), Port 5 (RdcW0).
  - Hardware RDC   : encType = 2 (8 bit/px Sony ARW2 cRAW, 32-byte independent blocks).
  - Frame Geometry : 2656 x 1536 (4,079,616 B = 996 x 4096 B, 4K sector-aligned default)
                     or 2656 x 1542 (4,095,552 B uncropped native readout).
  - Container Spec : 4096-byte aligned `A7R3CRAW` v1 header at offset 0 (also auto-detects
                     headerless raw `.craw` streams).
  - Output         : `.cinemadng` bundle (16-bit Linear CinemaDNG sequence) ready to drag
                     directly into DaVinci Resolve with full Camera RAW controls.
"""

import argparse
import ctypes
import json
import math
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import time
from pathlib import Path

CRAW_MAGIC = b"A7R3CRAW"
CRAW_HEADER_SIZE = 4096
CRAW_HEADER_FMT = "<8sIIHHI4I4H4HI4hIHHI4H2I"  # 96 bytes packed inside 4096-byte page (v1..v1.3)

# Calibrated CIE XYZ -> Camera RGB matrices for Sony ILCE-7RM3 (IMX251)
# Illuminant A (17) and D65 (21), scaled x10000
ILCE_7RM3_COLOR_MATRIX_1 = [
    (6640, 10000), (-1847, 10000), (-503, 10000),
    (-5238, 10000), (13010, 10000), (2474, 10000),
    (-993, 10000), (1673, 10000), (6527, 10000),
]
ILCE_7RM3_COLOR_MATRIX_2 = [
    (5991, 10000), (-1456, 10000), (-455, 10000),
    (-4764, 10000), (12485, 10000), (2533, 10000),
    (-707, 10000), (1405, 10000), (6701, 10000),
]


def _mat3_mul(a, b):
    return [
        [sum(a[r][k] * b[k][c] for k in range(3)) for c in range(3)]
        for r in range(3)
    ]


def _mat3_inv(m):
    det = (
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    )
    inv_d = 1.0 / det
    return [
        [
            (m[1][1] * m[2][2] - m[1][2] * m[2][1]) * inv_d,
            (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * inv_d,
            (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * inv_d,
        ],
        [
            (m[1][2] * m[2][0] - m[1][0] * m[2][2]) * inv_d,
            (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * inv_d,
            (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * inv_d,
        ],
        [
            (m[1][0] * m[2][1] - m[1][1] * m[2][0]) * inv_d,
            (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * inv_d,
            (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * inv_d,
        ],
    ]


def _compute_dng_forward_matrix(cm_pairs, src_xyz):
    """Compute DNG 1.4 white-balanced Camera -> XYZ_D50 ForwardMatrix via Bradford CAT."""
    cm = [[cm_pairs[r * 3 + c][0] / cm_pairs[r * 3 + c][1] for c in range(3)] for r in range(3)]
    d50_xyz = (0.9642, 1.0000, 0.8249)
    m_brad = [
        [0.8951, 0.2664, -0.1614],
        [-0.7502, 1.7135, 0.0367],
        [0.0389, -0.0685, 1.0296],
    ]
    lms_s = [sum(m_brad[r][k] * src_xyz[k] for k in range(3)) for r in range(3)]
    lms_d = [sum(m_brad[r][k] * d50_xyz[k] for k in range(3)) for r in range(3)]
    scale_diag = [[(lms_d[r] / lms_s[r]) if r == c else 0.0 for c in range(3)] for r in range(3)]
    cat_to_d50 = _mat3_mul(_mat3_inv(m_brad), _mat3_mul(scale_diag, m_brad))
    cam_neutral = [sum(cm[r][k] * src_xyz[k] for k in range(3)) for r in range(3)]
    wb_to_cam = [[cam_neutral[r] if r == c else 0.0 for c in range(3)] for r in range(3)]
    fm = _mat3_mul(cat_to_d50, _mat3_mul(_mat3_inv(cm), wb_to_cam))
    # Normalize each row so FM * [1,1,1]^T == exact D50 white (9642, 10000, 8249)/10000
    d50_int = (9642, 10000, 8249)
    out = []
    for r in range(3):
        rsum = sum(fm[r])
        vals = [int(round((fm[r][c] / rsum) * d50_int[r])) for c in range(3)]
        vals[1] += d50_int[r] - sum(vals)
        for v in vals:
            out.append((v, 10000))
    return out


ILCE_7RM3_FORWARD_MATRIX_1 = _compute_dng_forward_matrix(ILCE_7RM3_COLOR_MATRIX_1, (1.09850, 1.00000, 0.35585))
ILCE_7RM3_FORWARD_MATRIX_2 = _compute_dng_forward_matrix(ILCE_7RM3_COLOR_MATRIX_2, (0.95047, 1.00000, 1.08883))

DEFAULT_Y_KNOTS = (8000, 10400, 12900, 14100)  # SubIFD tag 0x7010
DEFAULT_BLACK_LEVEL = (512, 512, 512, 512)    # SubIFD tag 0x7310
DEFAULT_WHITE_LEVEL = 16383                   # SubIFD tag 0xc61d
DEFAULT_WB_RGGB = (2500, 1024, 1024, 1660)    # SubIFD tag 0x7313 (~Daylight)

C_DECODER_SRC = r"""
#include <stdint.h>
#include <string.h>

void decode_sony_arw2_frame(
    const uint8_t *src,
    int src_stride,
    int crop_x,
    int crop_y,
    uint16_t *dst,
    int width,
    int height,
    const uint16_t *curve_lut2048,
    int fix_hot_pixels
) {
    const int blocks_per_row = width >> 5; /* width / 32 */
    for (int row = 0; row < height; ++row) {
        const uint8_t *row_src = src + (size_t)(crop_y + row) * (size_t)src_stride + (size_t)crop_x;
        uint16_t *row_dst = dst + (size_t)row * (size_t)width;
        for (int blk = 0; blk < blocks_per_row; ++blk) {
            const uint8_t *b32 = row_src + (blk << 5);
            uint16_t *out32 = row_dst + (blk << 5);
            for (int sub = 0; sub < 2; ++sub) {
                uint64_t lo = 0, hi = 0;
                memcpy(&lo, b32 + (sub << 4), 8);
                memcpy(&hi, b32 + (sub << 4) + 8, 8);

                int pmax = (int)(lo & 0x7ffULL);
                int pmin = (int)((lo >> 11) & 0x7ffULL);
                int imax = (int)((lo >> 22) & 0xfULL);
                int imin = (int)((lo >> 26) & 0xfULL);

                int shl = 0;
                int diff = pmax - pmin;
                while (shl < 4 && (0x80 << shl) <= diff) {
                    shl++;
                }

                int bitpos = 30;
                for (int i = 0; i < 16; ++i) {
                    int val11;
                    if (i == imax) {
                        val11 = pmax;
                    } else if (i == imin) {
                        val11 = pmin;
                    } else {
                        uint32_t d = 0U;
                        if (bitpos <= 57) {
                            d = (uint32_t)((lo >> bitpos) & 0x7fULL);
                        } else if (bitpos >= 64 && bitpos <= 121) {
                            d = (uint32_t)((hi >> (bitpos - 64)) & 0x7fULL);
                        } else if (bitpos > 57 && bitpos < 64) {
                            int low_bits = 64 - bitpos;
                            d = (uint32_t)((lo >> bitpos) | (hi << low_bits)) & 0x7fU;
                        }
                        bitpos += 7;
                        val11 = pmin + ((int)d << shl);
                        if (val11 < 0) val11 = 0;
                        if (val11 > 2047) val11 = 2047;
                    }
                    out32[(i << 1) + sub] = curve_lut2048[val11];
                }
            }
        }
    }

    /* Zero-blur same-CFA-channel isolated hot/dead/PDAF spike suppression */
    if (fix_hot_pixels && width >= 8 && height >= 8) {
        for (int row = 2; row < height - 2; ++row) {
            uint16_t *r_cur = dst + (size_t)row * (size_t)width;
            const uint16_t *r_m2 = r_cur - ((size_t)width << 1);
            const uint16_t *r_p2 = r_cur + ((size_t)width << 1);
            for (int col = 2; col < width - 2; ++col) {
                int p  = (int)r_cur[col];
                int n0 = (int)r_m2[col];
                int n1 = (int)r_p2[col];
                int n2 = (int)r_cur[col - 2];
                int n3 = (int)r_cur[col + 2];
                int mx0 = (n0 > n1) ? n0 : n1;
                int mx1 = (n2 > n3) ? n2 : n3;
                int nmax = (mx0 > mx1) ? mx0 : mx1;
                int mn0 = (n0 < n1) ? n0 : n1;
                int mn1 = (n2 < n3) ? n2 : n3;
                int nmin = (mn0 < mn1) ? mn0 : mn1;
                int thr  = ((nmax - nmin) >> 1) + 384;
                if (p > nmax + thr || p + thr < nmin) {
                    r_cur[col] = (uint16_t)((n0 + n1 + n2 + n3 - nmax - nmin) >> 1);
                }
            }
        }
    }
}
"""


def build_11_to_14bit_lut(y_knots=DEFAULT_Y_KNOTS):
    """
    Build the exact 2048-entry 11-bit -> 14-bit piecewise-linear inverse companding LUT
    matching dcraw / LibRaw `sony_curve` reconstruction from SubIFD tag 0x7010.
    At dark black (val11 = 256 -> idx = 512), LUT outputs exact BlackLevel = 512.
    """
    ks = tuple(int(k) for k in y_knots) if len(y_knots) == 4 else DEFAULT_Y_KNOTS
    if not (0 < ks[0] <= ks[1] <= ks[2] <= ks[3] < 16380):
        ks = DEFAULT_Y_KNOTS
    sony_curve = [0] + [(k >> 2) & 0xFFF for k in ks] + [4095]
    curve4096 = [0] * 4096
    for i in range(5):
        step = 1 << i
        for j in range(sony_curve[i] + 1, sony_curve[i + 1] + 1):
            curve4096[j] = curve4096[j - 1] + step
    return [min(16383, curve4096[v11 << 1]) for v11 in range(2048)]


def get_c_decoder():
    """Compile and load the native arm64/x86_64 C decoder right next to this script."""
    cc = shutil.which("clang") or shutil.which("cc") or shutil.which("gcc")
    if not cc:
        return None
    ext = ".dylib" if sys.platform == "darwin" else ".so"
    script_path = Path(__file__).resolve()
    so_path = script_path.parent / f"lib_a7r3_arw2_dec_v3{ext}"
    if not so_path.exists() or so_path.stat().st_mtime < script_path.stat().st_mtime:
        pid = os.getpid()
        c_path = so_path.with_name(f".{so_path.stem}.{pid}.c")
        tmp_so = so_path.with_name(f".{so_path.stem}.{pid}{ext}")
        try:
            c_path.write_text(C_DECODER_SRC, encoding="utf-8")
            subprocess.run(
                [cc, "-O3", "-shared", "-fPIC", str(c_path), "-o", str(tmp_so)],
                check=True,
                capture_output=True,
            )
            os.replace(tmp_so, so_path)
        except Exception:
            if tmp_so.exists():
                tmp_so.unlink()
            return None
        finally:
            if c_path.exists():
                c_path.unlink()
    try:
        lib = ctypes.CDLL(str(so_path))
        lib.decode_sony_arw2_frame.argtypes = [
            ctypes.c_void_p,
            ctypes.c_int,
            ctypes.c_int,
            ctypes.c_int,
            ctypes.POINTER(ctypes.c_uint16),
            ctypes.c_int,
            ctypes.c_int,
            ctypes.POINTER(ctypes.c_uint16),
            ctypes.c_int,
        ]
        lib.decode_sony_arw2_frame.restype = None
        return lib
    except Exception:
        return None


def decode_frame_python(raw_bytes: bytes, width: int, height: int, lut,
                        src_stride: int = 0, crop_x: int = 0, crop_y: int = 0,
                        fix_hot_pixels: bool = True):
    """Pure-Python fallback if no C compiler is installed."""
    stride = src_stride if src_stride > 0 else width
    pix = [0] * (width * height)
    mv = memoryview(raw_bytes)
    blocks_per_row = width >> 5
    for row in range(height):
        r_in = (crop_y + row) * stride + crop_x
        r_out = row * width
        for blk in range(blocks_per_row):
            b_off = r_in + (blk << 5)
            o_off = r_out + (blk << 5)
            for sub in range(2):
                bits = int.from_bytes(mv[b_off + (sub << 4) : b_off + ((sub + 1) << 4)], "little")
                pmax = bits & 0x7FF
                pmin = (bits >> 11) & 0x7FF
                imax = (bits >> 22) & 0xF
                imin = (bits >> 26) & 0xF
                shl = 0
                diff = pmax - pmin
                while shl < 4 and (0x80 << shl) <= diff:
                    shl += 1
                d_idx = 0
                for i in range(16):
                    if i == imax:
                        v11 = pmax
                    elif i == imin:
                        v11 = pmin
                    else:
                        d = ((bits >> (30 + 7 * d_idx)) & 0x7F) if d_idx < 14 else 0
                        d_idx += 1
                        v11 = max(0, min(2047, pmin + (d << shl)))
                    pix[o_off + (i << 1) + sub] = lut[v11]
    if fix_hot_pixels and width >= 8 and height >= 8:
        for row in range(2, height - 2):
            base = row * width
            for col in range(2, width - 2):
                p = pix[base + col]
                n0, n1 = pix[base - 2 * width + col], pix[base + 2 * width + col]
                n2, n3 = pix[base + col - 2], pix[base + col + 2]
                nmax = max(n0, n1, n2, n3)
                nmin = min(n0, n1, n2, n3)
                thr = ((nmax - nmin) >> 1) + 384
                if p > nmax + thr or p + thr < nmin:
                    pix[base + col] = (n0 + n1 + n2 + n3 - nmax - nmin) >> 1
    return struct.pack(f"<{len(pix)}H", *pix)


def pack_craw_header(
    width: int,
    height: int,
    fps_num: int = 24000,
    fps_den: int = 1001,
    iso: int = 400,
    shutter_den: int = 50,
    y_knots=DEFAULT_Y_KNOTS,
    black_level=DEFAULT_BLACK_LEVEL,
    white_level: int = DEFAULT_WHITE_LEVEL,
    wb_rggb=DEFAULT_WB_RGGB,
    audio_rate_hz: int = 48000,
    audio_channels: int = 2,
    audio_bits: int = 16,
    total_frames: int = 0,
    frame_bytes: int = None,
    pitch_bytes: int = 0,
    raw_lines: int = 0,
    crop_x_px: int = 0,
    crop_y_lines: int = 0,
    segment_index: int = 0,
    first_frame_idx: int = 0,
) -> bytes:
    """Build the 4096-byte sector-aligned `A7R3CRAW` v1..v1.3 stream header."""
    hdr = bytearray(CRAW_HEADER_SIZE)
    slot_sz = int(frame_bytes) if frame_bytes is not None else (width * height)
    struct.pack_into(
        CRAW_HEADER_FMT,
        hdr,
        0,
        CRAW_MAGIC,
        1,  # version = 1
        2,  # enc_type = 2 (8 bit/px Sony cRAW)
        width,
        height,
        slot_sz,
        fps_num,
        fps_den,
        iso,
        shutter_den,
        *y_knots,
        *black_level,
        white_level,
        *wb_rggb,
        audio_rate_hz,
        audio_channels,
        audio_bits,
        total_frames,
        pitch_bytes,
        raw_lines,
        crop_x_px,
        crop_y_lines,
        segment_index,
        first_frame_idx,
    )
    return bytes(hdr)


def unpack_craw_header(buf4096: bytes):
    """Parse 4096-byte `A7R3CRAW` header if present; return None for headerless streams."""
    if len(buf4096) < CRAW_HEADER_SIZE or buf4096[:8] != CRAW_MAGIC:
        return None
    vals = struct.unpack_from(CRAW_HEADER_FMT, buf4096, 0)
    return {
        "version": vals[1],
        "enc_type": vals[2],
        "width": vals[3],
        "height": vals[4],
        "frame_bytes": vals[5],
        "fps_num": vals[6],
        "fps_den": vals[7],
        "iso": vals[8],
        "shutter_den": vals[9],
        "y_knots_7010": list(vals[10:14]),
        "black_level": list(vals[14:18]),
        "white_level": vals[18],
        "wb_rggb": list(vals[19:23]),
        "audio_rate_hz": vals[23],
        "audio_channels": vals[24],
        "audio_bits": vals[25],
        "total_frames": vals[26],
        "pitch_bytes": vals[27],
        "raw_lines": vals[28],
        "crop_x_px": vals[29],
        "crop_y_lines": vals[30],
        "segment_index": vals[31],
        "first_frame_idx": vals[32],
    }


def write_test_sync_wav(
    wav_path: Path,
    frames: int,
    fps_num: int = 24000,
    fps_den: int = 1001,
    sample_rate: int = 48000,
):
    """Write a frame-exact 48 kHz 16-bit stereo PCM .WAV with a 1-frame 1kHz sync slate pip."""
    total_samples = int(round((frames * fps_den / fps_num) * sample_rate))
    pip_samples = min(total_samples, int(round((fps_den / fps_num) * sample_rate)))  # Frame 0 slate pip
    pcm = bytearray(total_samples * 4)  # 2ch * 2B (S16LE)
    for n in range(pip_samples):
        env = math.sin(math.pi * n / max(1, pip_samples - 1))
        sample = int(round(8192.0 * env * math.sin(2.0 * math.pi * 1000.0 * n / sample_rate)))
        struct.pack_into("<hh", pcm, n * 4, sample, sample)

    data_bytes = len(pcm)
    wav_hdr = struct.pack(
        "<4sI4s4sIHHIIHH4sI",
        b"RIFF",
        36 + data_bytes,
        b"WAVE",
        b"fmt ",
        16,
        1,  # PCM
        2,  # Stereo
        sample_rate,
        sample_rate * 4,
        4,
        16,
        b"data",
        data_bytes,
    )
    with open(wav_path, "wb") as wf:
        wf.write(wav_hdr)
        wf.write(pcm)
    return total_samples


def find_companion_wav(craw_path: Path, explicit_audio: str = None):
    """Locate explicit --audio WAV or auto-detect sibling MOVxxxxx.WAV / .wav."""
    if explicit_audio:
        p = Path(explicit_audio)
        if not p.exists():
            raise FileNotFoundError(f"Specified audio file not found: {p}")
        return p
    for ext in (".WAV", ".wav"):
        cand = craw_path.with_suffix(ext)
        if cand.exists():
            return cand
    return None


def parse_arw_metadata(arw_path: Path):
    """Extract SubIFD[0] strip geometry, SonyToneCurve, BlackLevel, WhiteLevel, and WB from an ILCE-7RM3 .ARW."""
    with open(arw_path, "rb") as f:
        hdr = f.read(1024 * 1024)
    if len(hdr) < 64 or hdr[:4] != b"II\x2a\x00":
        raise ValueError("Expected valid little-endian TIFF/ARW ('II*\\x00').")
    ifd0_off = struct.unpack_from("<I", hdr, 4)[0]

    def read_ifd(off):
        if off < 8 or off + 2 > len(hdr):
            raise ValueError(f"Corrupt IFD offset 0x{off:X} in {arw_path}")
        cnt = struct.unpack_from("<H", hdr, off)[0]
        if off + 2 + cnt * 12 > len(hdr):
            raise ValueError(f"Truncated IFD entries (count={cnt}) at 0x{off:X} in {arw_path}")
        tags = {}
        for i in range(cnt):
            eoff = off + 2 + i * 12
            tag, typ, count, vraw = struct.unpack_from("<HHII", hdr, eoff)
            tags[tag] = (typ, count, vraw, eoff)
        return tags

    def scalar_u32(entry):
        typ, _cnt, vraw, _eoff = entry
        return (vraw & 0xFFFF) if typ == 3 else vraw

    ifd0 = read_ifd(ifd0_off)
    if 0x014A not in ifd0:
        raise ValueError(f"Missing SubIFD tag 0x014A in {arw_path}")
    _styp, scnt, svraw, _ = ifd0[0x014A]
    if scnt == 1:
        sub_off = svraw
    else:
        if svraw + 4 > len(hdr):
            raise ValueError("Truncated SubIFD offset array")
        sub_off = struct.unpack_from("<I", hdr, svraw)[0]
    sub = read_ifd(sub_off)

    for req_tag in (0x0100, 0x0101, 0x0103, 0x0111, 0x0117):
        if req_tag not in sub:
            raise ValueError(f"Missing required SubIFD tag 0x{req_tag:04X} in {arw_path}")

    width = scalar_u32(sub[0x0100])
    height = scalar_u32(sub[0x0101])
    comp = scalar_u32(sub[0x0103])
    strip_off = scalar_u32(sub[0x0111])
    strip_len = scalar_u32(sub[0x0117])
    white = scalar_u32(sub[0xC61D]) if 0xC61D in sub else DEFAULT_WHITE_LEVEL

    y_knots = (
        struct.unpack_from("<4H", hdr, sub[0x7010][2])
        if (0x7010 in sub and sub[0x7010][1] >= 4 and 8 <= sub[0x7010][2] <= len(hdr) - 8)
        else DEFAULT_Y_KNOTS
    )
    black = (
        struct.unpack_from("<4H", hdr, sub[0x7310][2])
        if (0x7310 in sub and sub[0x7310][1] >= 4 and 8 <= sub[0x7310][2] <= len(hdr) - 8)
        else DEFAULT_BLACK_LEVEL
    )
    wb = (
        struct.unpack_from("<4h", hdr, sub[0x7313][2])
        if (0x7313 in sub and sub[0x7313][1] >= 4 and 8 <= sub[0x7313][2] <= len(hdr) - 8)
        else DEFAULT_WB_RGGB
    )

    return {
        "width": width,
        "height": height,
        "compression": comp,
        "strip_offset": strip_off,
        "strip_byte_count": strip_len,
        "y_knots": list(y_knots),
        "black_level": list(black),
        "white_level": int(white),
        "wb_rggb": list(wb),
        "sub_ifd_offset": sub_off,
        "exif_ifd_offset": ifd0[0x8769][2] if 0x8769 in ifd0 else None,
    }


def pack_smpte_timecode8(frame_number: int, fps_num: int = 24000, fps_den: int = 1001) -> bytes:
    """Pack an 8-byte DNG 1.4 SMPTE 12M BCD TimeCodes entry (tag 0xC763)."""
    frame_number = max(0, int(frame_number))
    nom_fps = max(1, min(120, int(round(fps_num / max(1, fps_den)))))
    ff = frame_number % nom_fps
    tot_s = frame_number // nom_fps
    ss = tot_s % 60
    mm = (tot_s // 60) % 60
    hh = (tot_s // 3600) % 24
    # SMPTE 12M-2 super-30 frame pair mapping keeps BCD frame digits strictly in 0..29
    ff_disp = ff // max(1, (nom_fps + 29) // 30) if nom_fps > 30 else ff
    b0 = ((ff_disp // 10) << 4) | (ff_disp % 10)
    b1 = ((ss // 10) << 4) | (ss % 10)
    b2 = ((mm // 10) << 4) | (mm % 10)
    b3 = ((hh // 10) << 4) | (hh % 10)
    return bytes((b0, b1, b2, b3, 0, 0, 0, 0))


def build_cinemadng_header(
    width: int,
    height: int,
    wb_rggb=DEFAULT_WB_RGGB,
    black_level=DEFAULT_BLACK_LEVEL,
    white_level=DEFAULT_WHITE_LEVEL,
    fps_num: int = 24000,
    fps_den: int = 1001,
    iso: int = 800,
    shutter_den: int = 48,
    reel_name: str = "A7R3_00001",
    frame_number: int = 0,
    return_tc_offset: bool = False,
):
    """Construct a DNG 1.4 / CinemaDNG header (pixel payload aligned at offset 4096)."""
    PIXEL_OFFSET = 4096
    strip_bytes = width * height * 2

    r_gain, g_gain, _, b_gain = wb_rggb
    r_gain = max(1, int(r_gain))
    g_gain = max(1, int(g_gain))
    b_gain = max(1, int(b_gain))
    as_shot_neutral = [
        (g_gain, r_gain),
        (1024, 1024),
        (g_gain, b_gain),
    ]

    entries = []
    extra = bytearray()

    def add_u16(tag, val):
        entries.append((tag, 3, 1, struct.pack("<H", val)))

    def add_u32(tag, val):
        entries.append((tag, 4, 1, struct.pack("<I", val)))

    def add_u16_arr(tag, vals):
        entries.append((tag, 3, len(vals), struct.pack(f"<{len(vals)}H", *vals)))

    def add_u32_arr(tag, vals):
        entries.append((tag, 4, len(vals), struct.pack(f"<{len(vals)}I", *vals)))

    def add_bytes(tag, typ, bvals):
        entries.append((tag, typ, len(bvals), bytes(bvals)))

    def add_str(tag, s):
        b = s.encode("ascii", errors="replace") + b"\x00"
        entries.append((tag, 2, len(b), b))

    def add_urationals(tag, pairs):
        entries.append((tag, 5, len(pairs), b"".join(struct.pack("<II", n, d) for n, d in pairs)))

    def add_srationals(tag, pairs):
        entries.append((tag, 10, len(pairs), b"".join(struct.pack("<ii", n, d) for n, d in pairs)))

    crop_x = 16 if width > 64 else 0
    crop_y = 8 if height > 32 else 0
    crop_w = width - 2 * crop_x
    crop_h = height - 2 * crop_y
    black_level = [max(0, min(65535, int(b))) for b in black_level]
    white_level = max(1, min(0xFFFFFFFF, int(white_level)))
    fps_num = max(1, min(0x7FFFFFFF, int(fps_num)))
    fps_den = max(1, min(0x7FFFFFFF, int(fps_den)))

    add_u32(0x00FE, 0)
    add_u32(0x0100, width)
    add_u32(0x0101, height)
    add_u16(0x0102, 16)
    add_u16(0x0103, 1)
    add_u16(0x0106, 32803)
    add_str(0x010F, "SONY")
    add_str(0x0110, "ILCE-7RM3")
    add_u32(0x0111, PIXEL_OFFSET)
    add_u16(0x0112, 1)
    add_u16(0x0115, 1)
    add_u32(0x0116, height)
    add_u32(0x0117, strip_bytes)
    add_u16(0x011C, 1)
    add_str(0x0131, "A7R3-PlanA-2.6K-cRAW")
    add_u16_arr(0x828D, [2, 2])
    add_bytes(0x828E, 1, [0, 1, 1, 2])
    if shutter_den and shutter_den > 0:
        add_urationals(0x829A, [(1, min(0xFFFFFFFF, int(shutter_den)))])
    if iso and iso > 0:
        add_u16(0x8827, min(65535, int(iso)))
    add_bytes(0xC612, 1, [1, 4, 0, 0])
    add_bytes(0xC613, 1, [1, 1, 0, 0])
    add_str(0xC614, "Sony ILCE-7RM3")
    add_bytes(0xC616, 1, [0, 1, 1, 2])
    add_u16(0xC617, 1)
    add_u16_arr(0xC619, [2, 2])
    add_u16_arr(0xC61A, list(black_level))
    add_u32(0xC61D, white_level)
    add_u32_arr(0xC61F, [crop_x, crop_y])
    add_u32_arr(0xC620, [crop_w, crop_h])
    add_srationals(0xC621, ILCE_7RM3_COLOR_MATRIX_1)
    add_srationals(0xC622, ILCE_7RM3_COLOR_MATRIX_2)
    add_urationals(0xC628, as_shot_neutral)
    add_srationals(0xC62A, [(0, 100)])
    add_u16(0xC65A, 17)
    add_u16(0xC65B, 21)
    add_srationals(0xC714, ILCE_7RM3_FORWARD_MATRIX_1)
    add_srationals(0xC715, ILCE_7RM3_FORWARD_MATRIX_2)
    add_bytes(0xC763, 1, pack_smpte_timecode8(frame_number, fps_num, fps_den))
    add_srationals(0xC764, [(fps_num, fps_den)])
    if reel_name:
        add_str(0xC789, str(reel_name)[:64])

    entries.sort(key=lambda x: x[0])

    ifd_off = 8
    extra_base = ifd_off + 2 + len(entries) * 12 + 4
    ifd_buf = bytearray(struct.pack("<H", len(entries)))
    tc_val_off = 0
    for tag, typ, count, payload in entries:
        if len(payload) <= 4:
            ifd_buf += struct.pack("<HHI4s", tag, typ, count, payload.ljust(4, b"\x00"))
        else:
            if len(extra) & 1:
                extra += b"\x00"
            val_off = extra_base + len(extra)
            if tag == 0xC763:
                tc_val_off = val_off
            extra += payload
            ifd_buf += struct.pack("<HHII", tag, typ, count, val_off)
    ifd_buf += struct.pack("<I", 0)

    header = bytearray(b"II\x2a\x00" + struct.pack("<I", ifd_off)) + ifd_buf + extra
    if len(header) > PIXEL_OFFSET:
        raise ValueError(f"CinemaDNG header ({len(header)} B) exceeds {PIXEL_OFFSET} B pixel offset")
    header += b"\x00" * (PIXEL_OFFSET - len(header))
    if return_tc_offset:
        return header, tc_val_off
    return bytes(header)


def cmd_simulate(args):
    arw_path = Path(args.donor_arw)
    meta = parse_arw_metadata(arw_path)
    if meta["compression"] != 32767:
        raise ValueError(f"Donor ARW is not Sony cRAW (Compression={meta['compression']}, expected 32767).")

    src_w, src_h = meta["width"], meta["height"]
    out_w, out_h = args.width, args.height
    if args.frames <= 0:
        raise ValueError("Frame count (--frames) must be >= 1.")
    if out_w <= 0 or out_h <= 0 or out_w % 32 != 0 or out_h % 2 != 0:
        raise ValueError("Width must be a positive multiple of 32 (RDC block) and height must be positive even.")
    if out_w > src_w or out_h > src_h:
        raise ValueError(f"Requested crop {out_w}x{out_h} exceeds donor ARW dimensions {src_w}x{src_h}.")
    if meta["strip_offset"] < 8 or meta["strip_byte_count"] <= 0 or meta["strip_byte_count"] > (256 * 1024 * 1024):
        raise ValueError(
            f"Invalid donor ARW strip range (offset={meta['strip_offset']}, len={meta['strip_byte_count']})."
        )

    with open(arw_path, "rb") as f:
        f.seek(meta["strip_offset"])
        full_strip = memoryview(f.read(meta["strip_byte_count"]))
    if len(full_strip) < src_w * src_h:
        raise ValueError(f"Donor ARW strip truncated ({len(full_strip)} B < {src_w * src_h} B).")

    out_craw = Path(args.output)
    out_craw.parent.mkdir(parents=True, exist_ok=True)

    craw_hdr = pack_craw_header(
        width=out_w,
        height=out_h,
        y_knots=meta["y_knots"],
        black_level=meta["black_level"],
        white_level=meta["white_level"],
        wb_rggb=meta["wb_rggb"],
        audio_rate_hz=0 if args.no_audio else 48000,
        total_frames=args.frames,
    )

    base_y = ((src_h - out_h) // 2) & ~1
    max_x_blocks = (src_w - out_w) // 32
    start_blk = max(0, (max_x_blocks // 2) - (args.frames // 2))

    t0 = time.perf_counter()
    with open(out_craw, "wb") as out_f:
        out_f.write(craw_hdr)
        for fn in range(args.frames):
            x_off = min(max_x_blocks, start_blk + fn) * 32
            for row in range(out_h):
                s_off = (base_y + row) * src_w + x_off
                out_f.write(full_strip[s_off : s_off + out_w])

    wav_msg = "disabled (--no-audio)"
    if not args.no_audio:
        out_wav = out_craw.with_suffix(".WAV")
        nsamp = write_test_sync_wav(out_wav, args.frames)
        wav_msg = f"{out_wav.name} (48kHz 16-bit 2ch, {nsamp:,} samples)"
    dt = time.perf_counter() - t0

    frame_bytes = out_w * out_h
    aligned_4k = "YES (exact 4096B page aligned)" if (frame_bytes % 4096 == 0) else f"NO (rem {frame_bytes % 4096}B)"
    rate_24p = (frame_bytes * 23.976) / (1000 * 1000)
    print(f"[simulate:PlanA] Wrote {args.frames} frames ({out_w}x{out_h}) + 4KB A7R3CRAW header -> {out_craw}")
    print(f"                 Sync Audio : {wav_msg}")
    print(f"                 Frame size : {frame_bytes:,} B | 4K-aligned: {aligned_4k}")
    print(f"                 23.976p BW : {rate_24p:.2f} MB/s (+0.19 MB/s WAV) | Elapsed: {dt*1000:.1f} ms")


def bundle_or_salvage_sync_wav(wav_src: Path, dst_wav: Path) -> tuple[bool, bool]:
    """Copy companion 48kHz .WAV and automatically repair unpatched 0-length RIFF/data headers
    from abrupt power-loss / battery-pull clips! Returns (bundled_ok, salvaged_header)."""
    raw_sz = wav_src.stat().st_size
    if raw_sz < 44:
        return False, False
    with open(wav_src, "rb") as wf_chk:
        hdr44 = bytearray(wf_chk.read(44))
    if hdr44[:4] != b"RIFF" or hdr44[8:12] != b"WAVE" or hdr44[36:40] != b"data":
        return False, False

    riff_decl = struct.unpack_from("<I", hdr44, 4)[0]
    decl_data = struct.unpack_from("<I", hdr44, 40)[0]
    actual_pcm = min(0xFFFF0000, (raw_sz - 44) & ~3)  # Exact 4-byte stereo S16LE sample frame multiple
    if actual_pcm < 4:
        return False, False
    # If `0 < decl_data <= actual_pcm`, honor the patched clip length (trimming any stale trailing
    # bytes from an un-truncated older clip); otherwise salvage all `actual_pcm` bytes on disk.
    target_pcm = (decl_data & ~3) if (0 < decl_data <= actual_pcm) else actual_pcm
    if target_pcm < 4:
        return False, False
    same_file = wav_src.resolve() == dst_wav.resolve()
    expected_riff = min(0xFFFFFFFF, 36 + target_pcm)
    if decl_data != target_pcm or riff_decl != expected_riff or raw_sz != 44 + target_pcm:
        struct.pack_into("<I", hdr44, 4, expected_riff)
        struct.pack_into("<I", hdr44, 40, target_pcm)
        tmp_wav = dst_wav.with_name(f".{dst_wav.name}.{os.getpid()}.tmp")
        try:
            with open(wav_src, "rb") as rf, open(tmp_wav, "wb") as wf:
                wf.write(hdr44)
                rf.seek(44)
                rem = target_pcm
                while rem > 0:
                    chunk = rf.read(min(1024 * 1024, rem))
                    if not chunk:
                        break
                    wf.write(chunk)
                    rem -= len(chunk)
            os.replace(tmp_wav, dst_wav)
        except Exception:
            if tmp_wav.exists():
                tmp_wav.unlink()
            raise
        return True, True

    if not same_file:
        shutil.copy2(wav_src, dst_wav)
    return True, False


def find_spanned_segments(craw_path: Path) -> list[Path]:
    """Auto-discover seamless multi-segment `.CRW -> .C01..C99` spanned files."""
    segs = [craw_path]
    if craw_path.suffix.upper() == ".CRW":
        for idx in range(1, 100):
            cand_up = craw_path.with_suffix(f".C{idx:02d}")
            cand_lo = craw_path.with_suffix(f".c{idx:02d}")
            if cand_up.is_file():
                segs.append(cand_up)
            elif cand_lo.is_file():
                segs.append(cand_lo)
            else:
                break
    return segs


def _is_matching_spanned_segment(
    seg_hdr: dict,
    seg_ord: int,
    exp_first: int,
    width: int,
    height: int,
    slot_bytes: int,
    src_stride: int,
    crop_x: int,
    crop_y: int,
    iso: int,
    shutter_den: int,
) -> bool:
    """Validate that a continuation `.C01..C99` segment belongs to the exact same take."""
    seg_stride = int(seg_hdr.get("pitch_bytes", 0)) or int(seg_hdr.get("width", 0))
    return (
        int(seg_hdr.get("enc_type", 2)) == 2
        and int(seg_hdr.get("segment_index", -1)) == seg_ord
        and int(seg_hdr.get("first_frame_idx", -1)) == exp_first
        and int(seg_hdr.get("width", 0)) == width
        and int(seg_hdr.get("height", 0)) == height
        and int(seg_hdr.get("frame_bytes", 0)) == slot_bytes
        and seg_stride == src_stride
        and int(seg_hdr.get("crop_x_px", 0)) == crop_x
        and int(seg_hdr.get("crop_y_lines", 0)) == crop_y
        and int(seg_hdr.get("iso", 0)) == iso
        and int(seg_hdr.get("shutter_den", 0)) == shutter_den
    )


def discover_craw_clips(input_path: Path, recursive: bool = False) -> list[Path]:
    """Discover primary `.CRW`/`.CRAW` clips in a file or directory (ignoring macOS dotfiles & `.C01..C99`)."""
    p = Path(input_path)
    if p.is_file():
        return [p] if (not p.name.startswith(".") and p.suffix.upper() in (".CRW", ".CRAW")) else []
    if not p.is_dir():
        return []
    candidates = p.rglob("*") if recursive else p.iterdir()
    seen: set[Path] = set()
    clips: list[Path] = []
    for item in candidates:
        if not item.is_file() or item.suffix.upper() not in (".CRW", ".CRAW"):
            continue
        rel_parts = item.relative_to(p).parts
        if any(part.startswith(".") for part in rel_parts):
            continue
        res = item.resolve()
        if res not in seen:
            seen.add(res)
            clips.append(item)
    clips.sort(key=lambda c: (str(c.parent), c.name.upper()))
    return clips


def inspect_craw_clip(craw_path: Path) -> dict:
    """Inspect an `.CRW`/`.CRAW` clip (and spanned `.C01..C99` + companion `.WAV`) without decoding pixels."""
    craw_path = Path(craw_path)
    seg0_sz = craw_path.stat().st_size
    with open(craw_path, "rb") as f:
        probe = f.read(CRAW_HEADER_SIZE)
    hdr_meta = unpack_craw_header(probe)

    wav_src = find_companion_wav(craw_path)
    has_wav = False
    wav_needs_salvage = False
    if wav_src is not None:
        wsz = wav_src.stat().st_size
        if wsz >= 48:
            with open(wav_src, "rb") as wf:
                wh = wf.read(44)
            if len(wh) == 44 and wh[:4] == b"RIFF" and wh[8:12] == b"WAVE" and wh[36:40] == b"data":
                riff_decl = struct.unpack_from("<I", wh, 4)[0]
                decl_data = struct.unpack_from("<I", wh, 40)[0]
                actual_pcm = min(0xFFFF0000, (wsz - 44) & ~3)
                if actual_pcm >= 4:
                    has_wav = True
                    target_pcm = (decl_data & ~3) if (0 < decl_data <= actual_pcm) else actual_pcm
                    expected_riff = min(0xFFFFFFFF, 36 + target_pcm)
                    wav_needs_salvage = (
                        decl_data != target_pcm
                        or riff_decl != expected_riff
                        or wsz != 44 + target_pcm
                    )

    if hdr_meta is None:
        return {
            "path": str(craw_path),
            "name": craw_path.name,
            "valid_header": False,
            "file_bytes": seg0_sz,
            "total_bytes": seg0_sz,
            "segments": 1,
            "total_frames": 0,
            "duration_s": 0.0,
            "has_wav": has_wav,
            "wav_path": str(wav_src) if wav_src else None,
            "wav_needs_salvage": wav_needs_salvage,
            "power_loss_unpatched": False,
        }

    width = int(hdr_meta.get("width", 0))
    height = int(hdr_meta.get("height", 0))
    fps_num = int(hdr_meta.get("fps_num", 24000)) or 24000
    fps_den = int(hdr_meta.get("fps_den", 1001)) or 1001
    src_stride = int(hdr_meta.get("pitch_bytes", 0)) or width
    crop_x = int(hdr_meta.get("crop_x_px", 0))
    crop_y = int(hdr_meta.get("crop_y_lines", 0))
    slot_bytes = int(hdr_meta.get("frame_bytes", 0)) or (
        src_stride * max(height + crop_y, int(hdr_meta.get("raw_lines", 0)))
    )
    iso = int(hdr_meta.get("iso", 0))
    shutter_den = int(hdr_meta.get("shutter_den", 0))
    start_tc = int(hdr_meta.get("first_frame_idx", 0))

    segments = find_spanned_segments(craw_path)
    total_frames = 0
    valid_segments = 0
    total_bytes = 0
    power_loss_unpatched = False

    if slot_bytes > 0 and width > 0 and height > 0:
        for seg_ord, seg_path in enumerate(segments):
            s_sz = seg_path.stat().st_size
            with open(seg_path, "rb") as sf:
                s_hdr = unpack_craw_header(sf.read(CRAW_HEADER_SIZE))
            if s_hdr is None:
                break
            if seg_ord > 0 and not _is_matching_spanned_segment(
                s_hdr, seg_ord, start_tc + total_frames, width, height,
                slot_bytes, src_stride, crop_x, crop_y, iso, shutter_den
            ):
                break
            s_decl = int(s_hdr.get("total_frames", 0))
            s_avail = max(0, s_sz - CRAW_HEADER_SIZE) // slot_bytes
            if seg_ord == 0 and s_decl == 0 and s_avail > 0:
                power_loss_unpatched = True
            s_frames = min(s_avail, s_decl) if s_decl > 0 else s_avail
            total_frames += s_frames
            valid_segments += 1
            total_bytes += s_sz

    fps = fps_num / max(1, fps_den)
    duration_s = total_frames / fps if fps > 0.0 else 0.0
    return {
        "path": str(craw_path),
        "name": craw_path.name,
        "valid_header": True,
        "width": width,
        "height": height,
        "fps_num": fps_num,
        "fps_den": fps_den,
        "fps": round(fps, 3),
        "iso": iso,
        "shutter_den": shutter_den,
        "frame_bytes": slot_bytes,
        "segments": valid_segments or 1,
        "total_frames": total_frames,
        "duration_s": round(duration_s, 2),
        "total_bytes": total_bytes or seg0_sz,
        "has_wav": has_wav,
        "wav_path": str(wav_src) if wav_src else None,
        "wav_needs_salvage": wav_needs_salvage,
        "power_loss_unpatched": power_loss_unpatched,
    }


def cmd_unpack(args):
    craw_path = Path(args.input)
    segments = find_spanned_segments(craw_path)
    with open(segments[0], "rb") as f:
        probe = f.read(CRAW_HEADER_SIZE)

    hdr_meta = unpack_craw_header(probe)
    if hdr_meta and int(hdr_meta.get("enc_type", 2)) != 2:
        raise ValueError(f"Unsupported A7R3CRAW enc_type={hdr_meta.get('enc_type')} (expected 2).")
    data_offset = CRAW_HEADER_SIZE if hdr_meta else 0
    meta = hdr_meta or {}

    sidecar_path = craw_path.with_suffix(craw_path.suffix + ".json")
    if not meta and sidecar_path.exists():
        loaded_sidecar = json.loads(sidecar_path.read_text(encoding="utf-8"))
        if isinstance(loaded_sidecar, dict):
            meta = loaded_sidecar

    if args.donor_arw:
        donor_meta = parse_arw_metadata(Path(args.donor_arw))
        meta.setdefault("y_knots_7010", donor_meta["y_knots"])
        meta.setdefault("black_level", donor_meta["black_level"])
        meta.setdefault("white_level", donor_meta["white_level"])
        meta.setdefault("wb_rggb", donor_meta["wb_rggb"])

    width = int(args.width or meta.get("width", 2656))
    height = int(args.height or meta.get("height", 1536))
    if width <= 0 or width > 8192 or (width % 32) != 0 or height <= 0 or height > 6000 or (height % 2) != 0:
        raise ValueError(f"Invalid ARW2 output dimensions {width}x{height} (require <=8192x6000, width%32==0, height%2==0).")

    fps_num = int(meta.get("fps_num", 24000))
    fps_den = int(meta.get("fps_den", 1001))
    if fps_num <= 0 or fps_den <= 0:
        fps_num, fps_den = 24000, 1001
    src_stride = int(meta.get("pitch_bytes", 0)) or width
    crop_x = int(meta.get("crop_x_px", 0))
    crop_y = int(meta.get("crop_y_lines", 0))
    if crop_x < 0 or crop_y < 0 or (crop_x % 32) != 0 or (crop_y % 2) != 0:
        raise ValueError(f"Invalid ARW2 crop offset ({crop_x}, {crop_y}): require crop_x>=0, crop_y>=0, crop_x%32==0, crop_y%2==0.")
    if src_stride < crop_x + width:
        raise ValueError(f"Invalid row pitch_bytes ({src_stride}) < crop_x ({crop_x}) + width ({width}).")

    slot_bytes = int(meta.get("frame_bytes", 0)) or (src_stride * max(height + crop_y, int(meta.get("raw_lines", 0))))
    if slot_bytes <= 0 or slot_bytes > (64 * 1024 * 1024):
        raise ValueError(f"Invalid frame slot size ({slot_bytes} B): expected 1..67,108,864 B.")
    min_needed = (crop_y + height - 1) * src_stride + crop_x + width
    if slot_bytes < min_needed:
        raise ValueError(f"Frame slot size ({slot_bytes} B) smaller than active crop window ({min_needed} B).")

    iso = int(meta.get("iso", 800))
    shutter_den = int(meta.get("shutter_den", 48))
    start_tc_frame = int(meta.get("first_frame_idx", 0))
    if start_tc_frame < 0:
        raise ValueError(f"Invalid negative first_frame_idx ({start_tc_frame}).")
    y_knots = meta.get("y_knots_7010", DEFAULT_Y_KNOTS)
    raw_bl = meta.get("black_level", DEFAULT_BLACK_LEVEL)
    black_level = [int(x) for x in raw_bl] if len(raw_bl) == 4 else list(DEFAULT_BLACK_LEVEL)
    if any(b < 0 or b >= 16000 for b in black_level):
        black_level = list(DEFAULT_BLACK_LEVEL)
    white_level = int(meta.get("white_level", DEFAULT_WHITE_LEVEL))
    if white_level <= max(black_level) or white_level > 65535:
        white_level = DEFAULT_WHITE_LEVEL
    wb_rggb = tuple(int(x) for x in meta.get("wb_rggb", DEFAULT_WB_RGGB))
    if len(wb_rggb) != 4 or any(x <= 0 for x in wb_rggb):
        wb_rggb = DEFAULT_WB_RGGB
    fix_hot = 0 if getattr(args, "no_hotpixel_fix", False) else 1

    if args.max_frames is not None and args.max_frames <= 0:
        raise ValueError("Max frames (--max-frames) must be >= 1.")

    seg0_sz = segments[0].stat().st_size
    if max(0, seg0_sz - data_offset) < slot_bytes:
        raise ValueError(
            f"Input cRAW stream '{craw_path.name}' contains 0 complete frames "
            f"({seg0_sz} B < {data_offset + slot_bytes} B)."
        )

    out_dir = Path(args.output_dir)
    if out_dir.suffix.lower() != ".cinemadng":
        out_dir = out_dir.with_name(out_dir.name + ".cinemadng")
    out_dir.mkdir(parents=True, exist_ok=True)
    stem_prefix = out_dir.stem

    lut = build_11_to_14bit_lut(y_knots)
    dng_hdr_mut, tc_off = build_cinemadng_header(
        width,
        height,
        wb_rggb,
        black_level,
        white_level,
        fps_num,
        fps_den,
        iso=iso,
        shutter_den=shutter_den,
        reel_name=f"A7R3_{stem_prefix}",
        frame_number=start_tc_frame,
        return_tc_offset=True,
    )
    c_lib = get_c_decoder()
    lut_arr = (ctypes.c_uint16 * 2048)(*lut) if c_lib else None
    out_buf = (ctypes.c_uint16 * (width * height))() if c_lib else None

    t0 = time.perf_counter()
    unpacked_count = 0
    used_segments = 0
    max_total = args.max_frames

    for seg_ord, seg_path in enumerate(segments):
        if max_total is not None and unpacked_count >= max_total:
            break
        seg_sz = seg_path.stat().st_size
        with open(seg_path, "rb") as f:
            if data_offset > 0:
                seg_probe = f.read(CRAW_HEADER_SIZE)
                seg_hdr = unpack_craw_header(seg_probe)
                if seg_hdr is None:
                    break
                if seg_ord > 0:
                    # Reject stale leftover `.C01..C99` files from an earlier Pure-RAM battery session!
                    if not _is_matching_spanned_segment(
                        seg_hdr, seg_ord, start_tc_frame + unpacked_count,
                        width, height, slot_bytes, src_stride, crop_x, crop_y, iso, shutter_den
                    ):
                        break
                seg_decl = int(seg_hdr.get("total_frames", 0))
            else:
                seg_decl = 0
            seg_avail = max(0, seg_sz - data_offset) // slot_bytes
            seg_frames = min(seg_avail, seg_decl) if seg_decl > 0 else seg_avail
            if max_total is not None:
                seg_frames = min(seg_frames, max_total - unpacked_count)

            f.seek(data_offset)
            seg_did_unpack = False
            for _ in range(seg_frames):
                raw_frame = f.read(slot_bytes)
                if len(raw_frame) < slot_bytes:
                    break
                if c_lib:
                    c_lib.decode_sony_arw2_frame(
                        raw_frame, src_stride, crop_x, crop_y, out_buf, width, height, lut_arr, fix_hot
                    )
                    u16_bytes = memoryview(out_buf)
                else:
                    u16_bytes = decode_frame_python(
                        raw_frame,
                        width,
                        height,
                        lut,
                        src_stride=src_stride,
                        crop_x=crop_x,
                        crop_y=crop_y,
                        fix_hot_pixels=bool(fix_hot),
                    )

                if tc_off > 0:
                    dng_hdr_mut[tc_off : tc_off + 8] = pack_smpte_timecode8(
                        start_tc_frame + unpacked_count, fps_num, fps_den
                    )
                out_file = out_dir / f"{stem_prefix}_{unpacked_count:06d}.dng"
                with open(out_file, "wb") as wf:
                    wf.write(dng_hdr_mut)
                    wf.write(u16_bytes)
                unpacked_count += 1
                seg_did_unpack = True
            if seg_did_unpack:
                used_segments += 1
    total_frames = unpacked_count

    bundled_wav = None
    salvaged_wav = False
    if not args.no_audio:
        wav_src = find_companion_wav(craw_path, args.audio)
        if wav_src is not None:
            cand_dst = out_dir / f"{stem_prefix}.wav"
            ok_w, salv = bundle_or_salvage_sync_wav(wav_src, cand_dst)
            if ok_w:
                bundled_wav = cand_dst
                salvaged_wav = salv

    dt = time.perf_counter() - t0
    accel = "Apple clang -O3 native C" if c_lib else "pure Python fallback"
    seg_note = f" across {used_segments} spanned segments" if used_segments > 1 else ""
    print(f"[unpack:PlanA] {total_frames} frames ({width}x{height}){seg_note} -> {out_dir}")
    if bundled_wav:
        salv_note = " [auto-repaired power-loss RIFF/data header!]" if salvaged_wav else ""
        print(f"               Audio: Bundled sync {bundled_wav.name}{salv_note} (DaVinci Resolve auto-marries WAV)")
    print(f"               Engine: {accel} | Time: {dt*1000:.1f} ms ({total_frames/max(dt,1e-6):.1f} fps)")
    return {
        "frames": total_frames,
        "segments": used_segments,
        "output_dir": str(out_dir),
        "bundled_wav": str(bundled_wav) if bundled_wav else None,
        "salvaged_wav": salvaged_wav,
    }


def _fmt_size_bytes(nbytes: int) -> str:
    if nbytes >= (1024 * 1024 * 1024):
        return f"{nbytes / (1024 ** 3):.2f} GiB"
    return f"{nbytes / (1024 ** 2):.1f} MiB"


def cmd_inspect(args) -> list[dict]:
    root = Path(args.input)
    clips = discover_craw_clips(root, recursive=bool(getattr(args, "recursive", False)))
    reports = [inspect_craw_clip(c) for c in clips]
    if getattr(args, "json", False):
        print(json.dumps(reports, ensure_ascii=False, indent=2))
        return reports

    if not reports:
        print(f"[inspect] No .CRW / .CRAW clips found in {root}")
        return reports

    print(f"[inspect] Found {len(reports)} cRAW clip(s) under {root}:")
    total_frames_all = 0
    total_bytes_all = 0
    for idx, rep in enumerate(reports, start=1):
        sz_str = _fmt_size_bytes(int(rep.get("total_bytes", 0)))
        if not rep.get("valid_header"):
            print(f"  {idx:>2}. {rep['name']:<14} | NO HEADER / RAW ({sz_str})")
            total_bytes_all += int(rep.get("total_bytes", 0))
            continue
        f_cnt = int(rep["total_frames"])
        dur = float(rep["duration_s"])
        mins = int(dur // 60)
        secs = dur - mins * 60
        seg_txt = f"{rep['segments']}seg"
        wav_txt = "WAV+repair" if rep["wav_needs_salvage"] else ("WAV" if rep["has_wav"] else "noWAV")
        hdr_note = " [salvage]" if rep["power_loss_unpatched"] else ""
        print(
            f"  {idx:>2}. {rep['name']:<14} | {rep['width']}x{rep['height']} @ {rep['fps']:.3f}p | "
            f"{f_cnt:>5}f ({mins:02d}:{secs:04.1f}) | ISO {rep['iso']:<5} 1/{rep['shutter_den']}s | "
            f"{seg_txt} | {wav_txt:<10} | {sz_str}{hdr_note}"
        )
        total_frames_all += f_cnt
        total_bytes_all += int(rep["total_bytes"])
    print(f"[inspect] Total: {len(reports)} clip(s), {total_frames_all} frames, {_fmt_size_bytes(total_bytes_all)}")
    return reports


def _bundle_name_for_clip(clip: Path, root: Path, used_names: set[str]) -> str:
    base = clip.stem
    if base not in used_names:
        used_names.add(base)
        return base
    rel_parent = clip.parent.relative_to(root) if root.is_dir() else Path()
    parts = [p for p in rel_parent.parts if p not in (".", "")]
    prefix = "_".join(parts)
    cand = f"{prefix}_{base}" if prefix else f"{base}_{len(used_names)}"
    while cand in used_names:
        cand = f"{cand}_dup"
    used_names.add(cand)
    return cand


def cmd_batch(args) -> dict:
    in_root = Path(args.input_dir)
    out_root = Path(args.output_dir)
    recursive = bool(getattr(args, "recursive", False))
    overwrite = bool(getattr(args, "overwrite", False))
    no_audio = bool(getattr(args, "no_audio", False))
    max_frames = getattr(args, "max_frames", None)
    no_hotpixel_fix = bool(getattr(args, "no_hotpixel_fix", False))

    if max_frames is not None and max_frames <= 0:
        raise ValueError("Max frames (--max-frames) must be >= 1.")

    clips = discover_craw_clips(in_root, recursive=recursive)
    if not clips:
        print(f"[batch] No .CRW / .CRAW clips found in {in_root}")
        return {"converted": 0, "skipped": 0, "failed": [("scan", f"No clips in {in_root}")], "total_frames": 0}

    out_root.mkdir(parents=True, exist_ok=True)
    t0 = time.perf_counter()
    used_names: set[str] = set()
    converted = 0
    skipped = 0
    failed: list[tuple[str, str]] = []
    total_frames = 0

    for idx, clip in enumerate(clips, start=1):
        bname = _bundle_name_for_clip(clip, in_root, used_names)
        clip_out_dir = out_root / f"{bname}.cinemadng"
        info = inspect_craw_clip(clip)
        exp_frames = int(info.get("total_frames", 0))
        if max_frames is not None and exp_frames > 0:
            exp_frames = min(exp_frames, max_frames)
        want_wav = (not no_audio) and bool(info.get("has_wav", False))

        if not overwrite and clip_out_dir.is_dir() and exp_frames > 0:
            existing_dngs = len(list(clip_out_dir.glob("*.dng")))
            wav_ok = (not want_wav) or (clip_out_dir / f"{clip_out_dir.stem}.wav").is_file()
            if existing_dngs == exp_frames and wav_ok:
                skipped += 1
                print(f"[batch] [{idx}/{len(clips)}] SKIP {clip.name} -> {clip_out_dir.name} ({existing_dngs}f already complete)")
                continue

        if clip_out_dir.is_dir():
            for stale_dng in clip_out_dir.glob("*.dng"):
                stale_dng.unlink()
            stale_wav = clip_out_dir / f"{clip_out_dir.stem}.wav"
            if stale_wav.exists():
                stale_wav.unlink()

        print(f"[batch] [{idx}/{len(clips)}] UNPACK {clip.name} -> {clip_out_dir.name}")
        clip_args = argparse.Namespace(
            input=str(clip),
            output_dir=str(clip_out_dir),
            audio=None,
            no_audio=no_audio,
            donor_arw=getattr(args, "donor_arw", None),
            width=getattr(args, "width", None),
            height=getattr(args, "height", None),
            max_frames=max_frames,
            no_hotpixel_fix=no_hotpixel_fix,
        )
        try:
            res = cmd_unpack(clip_args)
            converted += 1
            total_frames += int(res.get("frames", 0))
        except Exception as exc:
            failed.append((clip.name, str(exc)))
            print(f"[batch] [{idx}/{len(clips)}] FAIL {clip.name}: {exc}", file=sys.stderr)

    dt = time.perf_counter() - t0
    print(
        f"[batch] Summary: {converted} converted ({total_frames} frames), "
        f"{skipped} skipped, {len(failed)} failed | Elapsed: {dt:.2f}s"
    )
    return {
        "converted": converted,
        "skipped": skipped,
        "failed": failed,
        "total_frames": total_frames,
    }


def main():
    ap = argparse.ArgumentParser(description="Sony ILCE-7RM3 Plan-A 2.6K 12-bit cRAW (encType=2) Stream Tool")
    sub = ap.add_subparsers(dest="cmd", required=True)

    sp_sim = sub.add_parser("simulate", help="Generate a Plan-A .CRW/.craw stream (+48kHz .WAV) from a donor .ARW")
    sp_sim.add_argument("--donor-arw", required=True, help="Path to ILCE-7RM3 compressed .ARW file")
    sp_sim.add_argument("--output", required=True, help="Output .CRW (8.3 camera) or .craw file path")
    sp_sim.add_argument("--width", type=int, default=2656, help="Width (default: 2656)")
    sp_sim.add_argument("--height", type=int, default=1536, help="Height (default: 1536 for exact 4KB SD sector alignment; 1542 for full OB)")
    sp_sim.add_argument("--frames", type=int, default=24, help="Frame count (default: 24)")
    sp_sim.add_argument("--no-audio", action="store_true", help="Do not generate companion 48kHz .WAV file")
    sp_sim.set_defaults(func=cmd_simulate)

    sp_unp = sub.add_parser("unpack", help="Unpack a Plan-A .CRW/.CRAW (+companion .WAV) into a DaVinci Resolve .cinemadng bundle")
    sp_unp.add_argument("--input", required=True, help="Input .CRW or .CRAW file path")
    sp_unp.add_argument("--output-dir", required=True, help="Output .cinemadng bundle path")
    sp_unp.add_argument("--audio", help="Optional explicit .WAV audio path (default: auto-detect sibling .WAV)")
    sp_unp.add_argument("--no-audio", action="store_true", help="Skip bundling companion .WAV audio")
    sp_unp.add_argument("--donor-arw", help="Optional donor .ARW override (only needed for headerless streams)")
    sp_unp.add_argument("--width", type=int, help="Width override for headerless streams")
    sp_unp.add_argument("--height", type=int, help="Height override for headerless streams")
    sp_unp.add_argument("--max-frames", type=int, help="Max frames to unpack")
    sp_unp.add_argument("--no-hotpixel-fix", action="store_true", help="Disable same-CFA isolated hot/PDAF spike filter")
    sp_unp.set_defaults(func=cmd_unpack)

    sp_ins = sub.add_parser("inspect", help="Inspect one clip or an entire SD card folder without decoding pixels")
    sp_ins.add_argument("--input", required=True, help="Input .CRW/.CRAW file or SD card root directory")
    sp_ins.add_argument("--recursive", action="store_true", help="Scan subdirectories recursively")
    sp_ins.add_argument("--json", action="store_true", help="Output machine-readable JSON")
    sp_ins.set_defaults(func=cmd_inspect)

    sp_bat = sub.add_parser("batch", help="Batch-unpack all .CRW/.CRAW clips (+spanned .C01..C99 & .WAV) in a folder")
    sp_bat.add_argument("--input-dir", required=True, help="SD card folder containing MOV*.CRW / .WAV clips")
    sp_bat.add_argument("--output-dir", required=True, help="Destination directory for MOVxxxxx.cinemadng bundles")
    sp_bat.add_argument("--recursive", action="store_true", help="Scan subdirectories recursively")
    sp_bat.add_argument("--overwrite", action="store_true", help="Re-unpack clips even if output bundle is already complete")
    sp_bat.add_argument("--no-audio", action="store_true", help="Skip bundling companion .WAV audio")
    sp_bat.add_argument("--donor-arw", help="Optional donor .ARW override (only needed for headerless streams)")
    sp_bat.add_argument("--width", type=int, help="Width override for headerless streams")
    sp_bat.add_argument("--height", type=int, help="Height override for headerless streams")
    sp_bat.add_argument("--max-frames", type=int, help="Max frames to unpack per clip")
    sp_bat.add_argument("--no-hotpixel-fix", action="store_true", help="Disable same-CFA isolated hot/PDAF spike filter")
    sp_bat.set_defaults(func=cmd_batch)

    args = ap.parse_args()
    res = args.func(args)
    if args.cmd == "batch" and isinstance(res, dict) and res.get("failed"):
        sys.exit(1)


if __name__ == "__main__":
    main()
