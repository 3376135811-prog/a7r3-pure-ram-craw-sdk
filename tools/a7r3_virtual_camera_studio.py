#!/usr/bin/env python3
"""
Sony α7R III (ILCE-7RM3) 2.6K 12-bit cRAW Virtual Camera Studio
===============================================================
Zero-dependency interactive desktop/web testbench powered directly by the
freestanding C11 in-camera recorder engine (`src/a7r3_craw_recorder.c`) and
calibrated ARW2 Bayer demosaic bridge (`src/a7r3_studio_bridge.c`).

Features:
  - 1:1 interactive Sony α7R III rear body, MOVIE button, control wheel & Tab 7 Menu
  - Real-time panning LiveView EVF from any Sony compressed `.ARW` photo (or built-in ARW2 chart)
  - Live X-ray visualization of all 64 DDR1 (`0x80000000`) 3D DMA ring-buffer slots
  - Interactive Virtual SD Card Speed Throttle (V90 250 MB/s / V60 150 MB/s / Slow 45 MB/s stall test)
  - Real `.CRAW` + `48kHz .WAV` recording to disk + 1-click DaVinci Resolve `.cinemadng` export
"""

import argparse
import ctypes
import json
import math
import os
import re
import shutil
import subprocess
import sys
import threading
import time
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
UI_HTML_PATH = Path(__file__).resolve().parent / "studio_ui.html"
UNPACKER_SCRIPT = Path(__file__).resolve().parent / "a7r3_26k_craw_unpacker.py"


class A7R3StudioTelemetry(ctypes.Structure):
    _fields_ = [
        ("state", ctypes.c_uint32),
        ("preset_id", ctypes.c_uint32),
        ("drive_mode", ctypes.c_uint32),
        ("out_w", ctypes.c_uint32),
        ("out_h", ctypes.c_uint32),
        ("fps_num", ctypes.c_uint32),
        ("fps_den", ctypes.c_uint32),
        ("ring_frames", ctypes.c_uint32),
        ("write_seq", ctypes.c_uint32),
        ("read_seq", ctypes.c_uint32),
        ("ring_occupancy", ctypes.c_uint32),
        ("written_frames", ctypes.c_uint32),
        ("dropped_frames", ctypes.c_uint32),
        ("wav_samples", ctypes.c_uint32),
        ("clip_index", ctypes.c_uint32),
        ("adma2_calls", ctypes.c_uint32),
        ("align_errors", ctypes.c_uint32),
        ("stream_rate_mb_s", ctypes.c_double),
        ("sd_speed_mb_s", ctypes.c_double),
        ("audio_peak_l_db", ctypes.c_double),
        ("audio_peak_r_db", ctypes.c_double),
        ("pan_norm_x", ctypes.c_double),
        ("pan_norm_y", ctypes.c_double),
        ("crop_norm_w", ctypes.c_double),
        ("crop_norm_h", ctypes.c_double),
        ("reg_enc_mode", ctypes.c_uint32),
        ("reg_in_size", ctypes.c_uint32),
        ("reg_hcrop", ctypes.c_uint32),
        ("reg_out_size", ctypes.c_uint32),
        ("reg_stride", ctypes.c_uint32),
        ("slot_states", ctypes.c_uint8 * 64),
        ("osd_line", ctypes.c_char * 96),
        ("last_craw_path", ctypes.c_char * 256),
        ("last_wav_path", ctypes.c_char * 256),
        ("scene_name", ctypes.c_char * 128),
    ]


def compile_studio_bridge() -> ctypes.CDLL:
    cc = shutil.which("clang") or shutil.which("cc") or shutil.which("gcc")
    if not cc:
        raise RuntimeError("No C compiler (clang/cc/gcc) found on PATH.")

    build_dir = REPO_ROOT / "build"
    build_dir.mkdir(parents=True, exist_ok=True)
    ext = ".dylib" if sys.platform == "darwin" else ".so"
    lib_path = build_dir / f"lib_a7r3_studio_bridge{ext}"

    src_rec = REPO_ROOT / "src" / "a7r3_craw_recorder.c"
    src_brg = REPO_ROOT / "src" / "a7r3_studio_bridge.c"
    hdr_pro = REPO_ROOT / "include" / "a7r3_craw_protocol.h"
    hdr_rec = REPO_ROOT / "include" / "a7r3_craw_recorder.h"

    newest_src = max(p.stat().st_mtime for p in (src_rec, src_brg, hdr_pro, hdr_rec))
    if not lib_path.exists() or lib_path.stat().st_mtime < newest_src:
        cmd = [
            cc, "-std=c11", "-O3", "-shared", "-fPIC",
            "-Wall", "-Wextra", "-Werror",
            f"-I{REPO_ROOT / 'include'}",
            str(src_rec), str(src_brg),
            "-o", str(lib_path), "-lm",
        ]
        subprocess.run(cmd, check=True)

    lib = ctypes.CDLL(str(lib_path))
    lib.a7r3_studio_init.argtypes = [ctypes.c_char_p]
    lib.a7r3_studio_init.restype = ctypes.c_int

    lib.a7r3_studio_load_arw.argtypes = [ctypes.c_char_p]
    lib.a7r3_studio_load_arw.restype = ctypes.c_int

    lib.a7r3_studio_get_preview_bmp.argtypes = [ctypes.POINTER(ctypes.c_size_t)]
    lib.a7r3_studio_get_preview_bmp.restype = ctypes.c_void_p

    lib.a7r3_studio_configure.argtypes = [
        ctypes.c_int, ctypes.c_int, ctypes.c_uint32, ctypes.c_int, ctypes.c_double
    ]
    lib.a7r3_studio_configure.restype = ctypes.c_int

    lib.a7r3_studio_rec_toggle.argtypes = []
    lib.a7r3_studio_rec_toggle.restype = ctypes.c_int

    lib.a7r3_studio_step_frame.argtypes = []
    lib.a7r3_studio_step_frame.restype = ctypes.c_int

    lib.a7r3_studio_get_telemetry.argtypes = [ctypes.POINTER(A7R3StudioTelemetry)]
    lib.a7r3_studio_get_telemetry.restype = None
    return lib


class CameraStudioEngine:
    def __init__(self, out_dir: Path, donor_arw: Path = None):
        self.out_dir = out_dir.resolve()
        self.out_dir.mkdir(parents=True, exist_ok=True)
        self.lib = compile_studio_bridge()
        self.lock = threading.Lock()
        self.unpack_lock = threading.Lock()
        self.running = False
        self.scene_version = 1
        self.wav_sync = 1
        self.last_cinemadng_path = ""
        self.last_unpack_summary = ""

        with self.lock:
            rc = self.lib.a7r3_studio_init(str(self.out_dir).encode("utf-8"))
            if rc != 0:
                raise RuntimeError(f"a7r3_studio_init failed ({rc}) for {self.out_dir}")
            if donor_arw and donor_arw.exists():
                lrc = self.lib.a7r3_studio_load_arw(str(donor_arw.resolve()).encode("utf-8"))
                if lrc == 0:
                    self.scene_version += 1

    def get_telemetry_dict(self) -> dict:
        t = A7R3StudioTelemetry()
        with self.lock:
            self.lib.a7r3_studio_get_telemetry(ctypes.byref(t))
        return {
            "state": t.state,
            "preset_id": t.preset_id,
            "drive_mode": f"0x{t.drive_mode:02X}",
            "out_w": t.out_w,
            "out_h": t.out_h,
            "fps": round(t.fps_num / max(1, t.fps_den), 3),
            "ring_frames": t.ring_frames,
            "write_seq": t.write_seq,
            "read_seq": t.read_seq,
            "ring_occupancy": t.ring_occupancy,
            "written_frames": t.written_frames,
            "dropped_frames": t.dropped_frames,
            "wav_samples": t.wav_samples,
            "clip_index": t.clip_index,
            "adma2_calls": t.adma2_calls,
            "align_errors": t.align_errors,
            "stream_rate_mb_s": round(t.stream_rate_mb_s, 2),
            "sd_speed_mb_s": round(t.sd_speed_mb_s, 1),
            "audio_peak_l_db": round(t.audio_peak_l_db, 1),
            "audio_peak_r_db": round(t.audio_peak_r_db, 1),
            "pan_norm_x": round(t.pan_norm_x, 4),
            "pan_norm_y": round(t.pan_norm_y, 4),
            "crop_norm_w": round(t.crop_norm_w, 4),
            "crop_norm_h": round(t.crop_norm_h, 4),
            "regs": {
                "enc_mode": f"0x{t.reg_enc_mode:08X}",
                "in_size": f"0x{t.reg_in_size:08X}",
                "hcrop": f"0x{t.reg_hcrop:08X}",
                "out_size": f"0x{t.reg_out_size:08X}",
                "stride": f"0x{t.reg_stride:08X}",
            },
            "slot_states": list(t.slot_states),
            "osd_line": t.osd_line.decode("utf-8", errors="replace"),
            "last_craw_path": t.last_craw_path.decode("utf-8", errors="replace"),
            "last_wav_path": t.last_wav_path.decode("utf-8", errors="replace"),
            "scene_name": t.scene_name.decode("utf-8", errors="replace"),
            "scene_version": self.scene_version,
            "wav_sync": self.wav_sync,
            "out_dir": str(self.out_dir),
            "last_cinemadng_path": self.last_cinemadng_path,
            "last_unpack_summary": self.last_unpack_summary,
        }

    def get_preview_bmp_bytes(self) -> bytes:
        sz = ctypes.c_size_t(0)
        with self.lock:
            ptr = self.lib.a7r3_studio_get_preview_bmp(ctypes.byref(sz))
            if not ptr or sz.value == 0:
                return b""
            return ctypes.string_at(ptr, sz.value)

    def configure(self, cfg: dict):
        with self.lock:
            t = A7R3StudioTelemetry()
            self.lib.a7r3_studio_get_telemetry(ctypes.byref(t))
            enabled = int(cfg.get("enabled", 1 if t.state != 0 else 0))
            preset_id = int(cfg.get("preset_id", t.preset_id))
            ring_frames = int(cfg.get("ring_frames", t.ring_frames))
            wav_sync = int(cfg.get("wav_sync", self.wav_sync))
            self.wav_sync = 1 if wav_sync else 0
            sd_speed = float(cfg.get("sd_speed_mb_s", t.sd_speed_mb_s))
            self.lib.a7r3_studio_configure(enabled, preset_id, ring_frames, self.wav_sync, sd_speed)

    def rec_toggle(self) -> int:
        with self.lock:
            return self.lib.a7r3_studio_rec_toggle()

    def step_once(self):
        with self.lock:
            t = A7R3StudioTelemetry()
            self.lib.a7r3_studio_get_telemetry(ctypes.byref(t))
            fps = max(10.0, t.fps_num / max(1, t.fps_den))
            self.lib.a7r3_studio_step_frame()
        return 1.0 / fps

    def load_uploaded_arw(self, filename: str, raw_bytes: bytes) -> bool:
        if not raw_bytes:
            return False
        decoded_name = urllib.parse.unquote(filename or "donor_scene.ARW")
        safe_name = Path(decoded_name).name or "donor_scene.ARW"
        safe_name = re.sub(r"[^A-Za-z0-9._\-\u4e00-\u9fff ]", "_", safe_name)
        if not safe_name.lower().endswith(".arw"):
            safe_name += ".ARW"
        dst = self.out_dir / safe_name
        tmp = dst.with_name(f".{safe_name}.{os.getpid()}.tmp")
        try:
            tmp.write_bytes(raw_bytes)
            with self.lock:
                rc = self.lib.a7r3_studio_load_arw(str(tmp).encode("utf-8"))
                if rc == 0:
                    os.replace(tmp, dst)
                    self.scene_version += 1
                    return True
        finally:
            if tmp.exists():
                tmp.unlink()
        return False

    def unpack_latest_clip(self) -> dict:
        if not self.unpack_lock.acquire(blocking=False):
            return {"ok": False, "error": "正在解包中，请稍候..."}
        try:
            tel = self.get_telemetry_dict()
            craw_path = tel["last_craw_path"]
            if not craw_path or not Path(craw_path).exists():
                return {"ok": False, "error": "尚未录制生成 .CRW 文件，请先按红色 MOVIE 键录制一段视频！"}
            if tel["state"] in (2, 3, 4):
                return {"ok": False, "error": "正在录制或停录排空中，请等待完成后再解包！"}

            dng_dir = Path(craw_path).with_suffix(".cinemadng")
            t0 = time.perf_counter()
            proc = subprocess.run(
                [sys.executable, str(UNPACKER_SCRIPT), "unpack",
                 "--input", craw_path, "--output-dir", str(dng_dir)],
                capture_output=True, text=True, check=False
            )
            dt = time.perf_counter() - t0
            if proc.returncode != 0:
                return {"ok": False, "error": proc.stderr.strip() or proc.stdout.strip()}

            dng_count = len(list(dng_dir.glob("*.dng")))
            has_wav = any(dng_dir.glob("*.wav"))
            summary = f"已生成 {dng_count} 帧 CinemaDNG" + (" + 48kHz 同步 WAV 音轨" if has_wav else "") + f"（耗时 {dt*1000:.0f} ms）"
            self.last_cinemadng_path = str(dng_dir)
            self.last_unpack_summary = summary
            return {"ok": True, "cinemadng_path": str(dng_dir), "summary": summary}
        finally:
            self.unpack_lock.release()

    def start_background_ticker(self):
        self.running = True
        th = threading.Thread(target=self._ticker_loop, daemon=True)
        th.start()

    def _ticker_loop(self):
        next_t = time.perf_counter()
        while self.running:
            interval = self.step_once()
            next_t += interval
            sleep_s = next_t - time.perf_counter()
            if sleep_s > 0:
                time.sleep(sleep_s)
            else:
                next_t = time.perf_counter()


def make_handler(engine: CameraStudioEngine):
    class StudioHandler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass  # Keep console output crisp and quiet

        def _send_json(self, payload: dict, code: int = 200):
            body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/" or self.path.startswith("/index.html"):
                html = UI_HTML_PATH.read_bytes()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(html)))
                self.end_headers()
                self.wfile.write(html)
            elif self.path.startswith("/api/telemetry"):
                self._send_json(engine.get_telemetry_dict())
            elif self.path.startswith("/api/scene.bmp"):
                bmp = engine.get_preview_bmp_bytes()
                self.send_response(200)
                self.send_header("Content-Type", "image/bmp")
                self.send_header("Content-Length", str(len(bmp)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(bmp)
            else:
                self.send_error(404)

        def do_POST(self):
            max_post_bytes = 256 * 1024 * 1024
            try:
                raw_len = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                self._send_json({"ok": False, "error": "Invalid Content-Length header"}, 400)
                return
            if raw_len < 0:
                self._send_json({"ok": False, "error": "Negative Content-Length header"}, 400)
                return
            if raw_len > max_post_bytes:
                self._send_json({"ok": False, "error": "Upload exceeds 256 MiB limit"}, 413)
                return
            raw = self.rfile.read(raw_len) if raw_len > 0 else b"{}"

            if self.path == "/api/rec_toggle":
                rc = engine.rec_toggle()
                self._send_json({"ok": rc == 0, "rc": rc, "telemetry": engine.get_telemetry_dict()})
            elif self.path == "/api/configure":
                try:
                    cfg = json.loads(raw.decode("utf-8")) if raw else {}
                    if not isinstance(cfg, dict):
                        raise ValueError("Configuration payload must be a JSON object")
                    if "sd_speed_mb_s" in cfg and not math.isfinite(float(cfg["sd_speed_mb_s"])):
                        raise ValueError("sd_speed_mb_s must be finite")
                    engine.configure(cfg)
                except (ValueError, TypeError) as exc:
                    self._send_json({"ok": False, "error": f"Invalid configuration payload: {exc}"}, 400)
                    return
                self._send_json({"ok": True, "telemetry": engine.get_telemetry_dict()})
            elif self.path == "/api/unpack":
                res = engine.unpack_latest_clip()
                self._send_json(res)
            elif self.path.startswith("/api/upload_arw"):
                fname = self.headers.get("X-Filename", "uploaded_scene.ARW")
                ok = engine.load_uploaded_arw(fname, raw)
                if ok:
                    self._send_json({"ok": True, "telemetry": engine.get_telemetry_dict()})
                else:
                    self._send_json({"ok": False, "error": "请拖入索尼 A7R3 已压缩格式 (.ARW, Compression=32767) 照片！"}, 400)
            else:
                self.send_error(404)

    return StudioHandler


def run_self_test(donor_arw: Path = None) -> int:
    import tempfile
    print("[Studio Self-Test] Verifying C11 bridge, BMP demosaic, SD throttle & CinemaDNG export...")
    with tempfile.TemporaryDirectory() as tmp:
        eng = CameraStudioEngine(Path(tmp), donor_arw=donor_arw)
        bmp = eng.get_preview_bmp_bytes()
        assert len(bmp) > 10000 and bmp[:2] == b"BM", "Invalid preview BMP"
        tel0 = eng.get_telemetry_dict()
        assert tel0["osd_line"].startswith("cRAW "), f"Unexpected OSD: {tel0['osd_line']}"
        assert tel0["wav_sync"] == 1, f"Expected initial wav_sync=1: {tel0}"

        # Record 16 frames on V90 speed (zero drops) + verify mid-recording ARW hot-swap is rejected & leaves no litter!
        assert not eng.load_uploaded_arw("bad_empty.ARW", b""), "Empty ARW upload must be rejected!"
        assert not (Path(tmp) / "bad_empty.ARW").exists(), "Rejected upload must not litter out_dir!"
        assert eng.rec_toggle() == 0
        assert not eng.load_uploaded_arw("mid_rec_reject.ARW", b"II*\x00" + b"\x00" * 128), (
            "Expected mid-recording ARW load to be rejected safely!"
        )
        for _ in range(16):
            eng.step_once()
        assert eng.rec_toggle() == 0
        tel1 = eng.get_telemetry_dict()
        assert tel1["written_frames"] == 16 and tel1["dropped_frames"] == 0, f"Bad clip1: {tel1}"
        res = eng.unpack_latest_clip()
        assert res["ok"], f"Unpack failed: {res}"
        print(f"  [PASS] Scene: {tel1['scene_name']} -> {res['summary']}")

        # Test wav_sync=0 persists across partial configure updates (e.g. changing SD speed only!)
        eng.configure({"wav_sync": 0})
        eng.configure({"sd_speed_mb_s": 150.0})
        assert eng.wav_sync == 0, "Partial configure() must preserve wav_sync=0!"
        assert eng.rec_toggle() == 0
        for _ in range(8):
            eng.step_once()
        assert eng.rec_toggle() == 0
        tel_nowav = eng.get_telemetry_dict()
        assert tel_nowav["wav_sync"] == 0, f"Expected telemetry wav_sync=0: {tel_nowav}"
        assert tel_nowav["last_wav_path"] == "" and tel_nowav["wav_samples"] == 0, (
            f"Expected wav_sync=0 to suppress WAV creation: {tel_nowav}"
        )

        # Test slow SD card (35 MB/s) overflow protection on 32-frame ring
        eng.configure({"enabled": 1, "preset_id": 0, "ring_frames": 32, "wav_sync": 1, "sd_speed_mb_s": 35.0})
        assert eng.rec_toggle() == 0
        for _ in range(55):
            eng.step_once()
        assert eng.rec_toggle() == 0
        tel2 = eng.get_telemetry_dict()
        assert tel2["dropped_frames"] > 0 and tel2["align_errors"] == 0, f"Expected clean drops: {tel2}"
        print(f"  [PASS] Slow-SD stall guard verified: written={tel2['written_frames']}f, dropped={tel2['dropped_frames']}f, align_errors=0")

        # Verify unpacker safety guards: corrupt `imax==imin` ARW2 block (no hi>>64 UB),
        # in-place WAV salvage without self-truncation, and 200-char reel_name header fit!
        import importlib.util
        import struct as _st
        spec_u = importlib.util.spec_from_file_location("a7r3_unpacker", UNPACKER_SCRIPT)
        unpacker_mod = importlib.util.module_from_spec(spec_u)
        spec_u.loader.exec_module(unpacker_mod)

        corrupt_blk = bytearray(32)
        _st.pack_into("<I", corrupt_blk, 0, 100 | (500 << 11) | (0 << 22) | (0 << 26))  # imax==imin==0, pmax<pmin
        lut_u = unpacker_mod.build_11_to_14bit_lut()
        py_dec = unpacker_mod.decode_frame_python(bytes(corrupt_blk), 32, 1, lut_u, fix_hot_pixels=False)
        assert len(py_dec) == 64
        c_dec = unpacker_mod.get_c_decoder()
        if c_dec is not None:
            lut_c = (ctypes.c_uint16 * 2048)(*lut_u)
            out_c = (ctypes.c_uint16 * 32)()
            c_dec.decode_sony_arw2_frame(bytes(corrupt_blk), 32, 0, 0, out_c, 32, 1, lut_c, 0)

        wav_inplace = Path(tmp) / "inplace.wav"
        wav_hdr_bad = _st.pack("<4sI4s4sIHHIIHH4sI", b"RIFF", 36, b"WAVE", b"fmt ", 16, 1, 2, 48000, 192000, 4, 16, b"data", 0)
        wav_inplace.write_bytes(wav_hdr_bad + b"\x11\x22\x33\x44" * 16)
        ok_w, salv_w = unpacker_mod.bundle_or_salvage_sync_wav(wav_inplace, wav_inplace)
        assert ok_w and salv_w and wav_inplace.stat().st_size == 44 + 64, "In-place WAV salvage truncated file!"

        hdr_long_reel = unpacker_mod.build_cinemadng_header(
            2656, 1536, black_level=(-5, 70000, 512, 512), shutter_den=10**12, reel_name="R" * 200
        )
        assert len(hdr_long_reel) == 4096, f"Expected 4096B DNG header, got {len(hdr_long_reel)}"

        assert eng.unpack_lock.acquire(blocking=False)
        try:
            busy_res = eng.unpack_latest_clip()
            assert not busy_res["ok"], f"Expected unpack_lock contention rejection: {busy_res}"
        finally:
            eng.unpack_lock.release()

        # Verify card-level `discover_craw_clips`, `inspect`, and `batch` (spanned .C01, WAV salvage, AppleDouble ignore, resume & overwrite)
        sd_dir = Path(tmp) / "sd_card"
        dng_out_root = Path(tmp) / "batch_out"
        sd_dir.mkdir(parents=True, exist_ok=True)
        clip1_h0 = unpacker_mod.pack_craw_header(32, 2, total_frames=2, segment_index=0, first_frame_idx=0)
        clip1_h1 = unpacker_mod.pack_craw_header(32, 2, total_frames=2, segment_index=1, first_frame_idx=2)
        clip2_h0 = unpacker_mod.pack_craw_header(32, 2, total_frames=3, audio_rate_hz=0, audio_channels=0, audio_bits=0)
        frame_64b = (bytes(corrupt_blk) + bytes(corrupt_blk)) * 2
        (sd_dir / "MOV00001.CRW").write_bytes(clip1_h0 + frame_64b[:64] * 2)
        (sd_dir / "MOV00001.C01").write_bytes(clip1_h1 + frame_64b[:64] * 2)
        (sd_dir / "MOV00001.WAV").write_bytes(wav_hdr_bad + b"\x11\x22\x33\x44" * 16)
        (sd_dir / "MOV00002.CRW").write_bytes(clip2_h0 + frame_64b[:64] * 3)
        (sd_dir / "._MOV00001.CRW").write_bytes(b"\x00\x05\x16\x07" + b"\x00" * 64)  # macOS AppleDouble noise
        (sd_dir / "MOV00003.CRW").write_bytes(unpacker_mod.pack_craw_header(32, 2, total_frames=0))  # 0-frame stub

        found_clips = unpacker_mod.discover_craw_clips(sd_dir)
        assert [c.name for c in found_clips] == ["MOV00001.CRW", "MOV00002.CRW", "MOV00003.CRW"], (
            f"Unexpected clip discovery: {found_clips}"
        )
        insp1 = unpacker_mod.inspect_craw_clip(sd_dir / "MOV00001.CRW")
        assert insp1["valid_header"] and insp1["segments"] == 2 and insp1["total_frames"] == 4
        assert insp1["has_wav"] and insp1["wav_needs_salvage"], f"Bad inspect telemetry: {insp1}"
        insp_all = unpacker_mod.cmd_inspect(argparse.Namespace(input=str(sd_dir), recursive=False, json=True))
        assert len(insp_all) == 3

        b_res1 = unpacker_mod.cmd_batch(argparse.Namespace(
            input_dir=str(sd_dir), output_dir=str(dng_out_root),
            recursive=False, overwrite=False, no_audio=False, max_frames=None, no_hotpixel_fix=True,
        ))
        assert b_res1["converted"] == 2 and b_res1["skipped"] == 0 and len(b_res1["failed"]) == 1, f"Bad batch pass1: {b_res1}"
        assert len(list((dng_out_root / "MOV00001.cinemadng").glob("*.dng"))) == 4
        assert (dng_out_root / "MOV00001.cinemadng" / "MOV00001.wav").stat().st_size == 44 + 64
        assert len(list((dng_out_root / "MOV00002.cinemadng").glob("*.dng"))) == 3

        b_res2 = unpacker_mod.cmd_batch(argparse.Namespace(
            input_dir=str(sd_dir), output_dir=str(dng_out_root),
            recursive=False, overwrite=False, no_audio=False, max_frames=None, no_hotpixel_fix=True,
        ))
        assert b_res2["converted"] == 0 and b_res2["skipped"] == 2 and len(b_res2["failed"]) == 1, f"Bad batch resume: {b_res2}"

        b_res3 = unpacker_mod.cmd_batch(argparse.Namespace(
            input_dir=str(sd_dir), output_dir=str(dng_out_root),
            recursive=False, overwrite=True, no_audio=False, max_frames=None, no_hotpixel_fix=True,
        ))
        assert b_res3["converted"] == 2 and b_res3["skipped"] == 0 and len(b_res3["failed"]) == 1, f"Bad batch overwrite: {b_res3}"
    print("[Studio Self-Test] ALL CHECKS PASSED!")
    return 0


def main():
    ap = argparse.ArgumentParser(description="Sony α7R III 2.6K 12-bit cRAW Virtual Camera Studio")
    ap.add_argument("--host", default="127.0.0.1", help="Bind host (default: 127.0.0.1)")
    ap.add_argument("--port", type=int, default=8773, help="Bind port (default: 8773)")
    ap.add_argument("--donor-arw", type=Path, help="Optional Sony ILCE-7RM3 compressed .ARW photo for LiveView")
    ap.add_argument("--out-dir", type=Path, default=REPO_ROOT / "build" / "studio_clips",
                    help="Directory where recorded .CRAW, .WAV, and .cinemadng clips are saved")
    ap.add_argument("--self-test", action="store_true", help="Run headless verification and exit")
    args = ap.parse_args()

    if args.self_test:
        sys.exit(run_self_test(args.donor_arw))

    engine = CameraStudioEngine(args.out_dir, donor_arw=args.donor_arw)
    engine.start_background_ticker()

    srv = ThreadingHTTPServer((args.host, args.port), make_handler(engine))
    url = f"http://{args.host}:{args.port}"
    print("=" * 72, flush=True)
    print(f"  Sony α7R III Virtual Camera Studio Live at: {url}", flush=True)
    print(f"  Active Sensor Scene : {engine.get_telemetry_dict()['scene_name']}", flush=True)
    print(f"  Output Media Folder : {args.out_dir.resolve()}", flush=True)
    print("=" * 72, flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down Virtual Camera Studio...")
        engine.running = False
        srv.server_close()


if __name__ == "__main__":
    main()
