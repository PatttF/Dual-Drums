#!/usr/bin/env python3
"""Legal client-side patcher & Web-MIDI uploader generator for Circuit Tracks mods.

Creates a self-contained HTML uploader (`ct_uploader.html`) that embeds zero Novation
copyrighted code (not even the relocated 32,538-byte Core 0 DSP56300 ROM). Users
provide their own official unmodified Novation `circuittracks-firmware-4486.syx`
(1.2.1 build 4486), and the browser applies `[COPY, ADD, FILL]` operations locally in
memory, re-encodes the SysEx stream with CRC-32/MPEG-2 + 7-bit packed blocks, verifies
SHA-256 checksums, and flashes the device over Web MIDI.

Usage:
    python3 tools/make_patch_uploader.py
    python3 tools/make_patch_uploader.py --audit ct_uploader.html \\
        --expect-bin build/dual_drum/circuittracks-4486-dual-drum.bin \\
        --expect-syx build/dual_drum/circuittracks-4486-dual-drum.syx
    python3 tools/make_patch_uploader.py --apply-html ct_uploader.html \\
        stock/circuittracks-firmware-4486.syx -o build/dual_drum/patched.syx
"""
from __future__ import annotations

import argparse
import base64
import gzip
import hashlib
import json
import re
import sys
from pathlib import Path
from typing import Any

TOOLS_DIR = Path(__file__).resolve().parent
RC_ROOT = TOOLS_DIR.parent
PROJECT_ROOT = RC_ROOT

sys.path.insert(0, str(TOOLS_DIR))
import ct_fw  # noqa: E402

APP_BASE = ct_fw.APP_BASE          # 0x08010000
DSP_TABLE_OFF = 0x08029700 - APP_BASE
DSP0_ADDR = 0x080101F0
DSP0_STOCK_OFF = DSP0_ADDR - APP_BASE
DSP0_WORDS = 0x2A5E                # 10,846 24-bit words = 32,538 bytes
MARK_OFF = 0x1E8

DEFAULT_STOCK = PROJECT_ROOT / "stock/circuittracks-firmware-4486-STOCK.bin"
STOCK_SYX = PROJECT_ROOT / "stock/circuittracks-firmware-4486.syx"
DEFAULT_BIN = PROJECT_ROOT / "build/dual_drum/circuittracks-4486-dual-drum.bin"
DEFAULT_STOCK_S1_BIN = PROJECT_ROOT / "build/dual_drum/circuittracks-4486-stock-s1-lxr.bin"
ALT_BIN = DEFAULT_BIN
DEFAULT_MANIFEST = PROJECT_ROOT / "build/dual_drum/manifest.json"
ALT_MANIFEST = DEFAULT_MANIFEST

SYNC_OUT_PATHS = [
    PROJECT_ROOT / "ct_uploader.html",
]

PATCHES_MARKER_RE = re.compile(
    r"/\*__PATCHES_START__\*/(.*?)/\*__PATCHES_END__\*/",
    re.DOTALL,
)


def load_stock_image(path: Path) -> bytes:
    """Loads official stock 1.2.1 (build 4486) .bin or .syx and validates SHA-256 + CRC."""
    if not path.exists() and path == DEFAULT_STOCK and STOCK_SYX.exists():
        path = STOCK_SYX
    raw = path.read_bytes()
    if raw[:1] == b"\xF0":
        info = ct_fw.decode(raw)
        img = info["image"]
    else:
        img = raw
    got_sha = ct_fw.sha256(img)
    want_sha = ct_fw.STOCK_4486["image_sha256"]
    if got_sha != want_sha or len(img) != ct_fw.STOCK_4486["size"]:
        raise ValueError(
            f"{path}: not official Circuit Tracks 1.2.1 build 4486 "
            f"(got image sha256={got_sha}, size={len(img)})"
        )
    if ct_fw.crc32_mpeg2(img) != ct_fw.STOCK_4486["crc"]:
        raise ValueError(f"{path}: stock CRC-32/MPEG-2 mismatch")
    return img


def make_clean_patch(src: bytes, dst: bytes, min_match: int = 8) -> list[list[Any]]:
    """Builds [COPY=0, ADD=1, FILL=2] ops containing zero copyrighted src slices."""
    n_src, n_dst = len(src), len(dst)
    idx: dict[bytes, list[int]] = {}
    for i in range(n_src - min_match + 1):
        idx.setdefault(src[i:i + min_match], []).append(i)

    raw_ops: list[list[Any]] = []
    lit = bytearray()
    i, last = 0, -1

    def flush() -> None:
        if lit:
            raw_ops.append([1, bytes(lit)])
            lit.clear()

    while i < n_dst:
        b0 = dst[i]
        rlen = 0
        if i + 16 <= n_dst and dst[i:i + 16] == bytes([b0]) * 16:
            rlen = 16
            while i + rlen < n_dst and dst[i + rlen] == b0:
                rlen += 1

        best_len, best_off = 0, -1
        cands: list[int] = []
        if last >= 0:
            cands.append(last)
        if i < n_src:
            cands.append(i)
        if i + min_match <= n_dst:
            cands.extend(idx.get(dst[i:i + min_match], [])[:64])

        for o in cands:
            if o < 0 or o + min_match > n_src or src[o:o + min_match] != dst[i:i + min_match]:
                continue
            n = min_match
            while i + n < n_dst and o + n < n_src and src[o + n] == dst[i + n]:
                n += 1
            if n > best_len:
                best_len, best_off = n, o

        # Strict '>' gives COPY priority on ties so zero stock runs leak into FILL/ADD.
        if rlen >= 16 and rlen > best_len:
            flush()
            raw_ops.append([2, b0, rlen])
            i += rlen
            last = -1
        elif best_len >= min_match:
            flush()
            raw_ops.append([0, best_off, best_len])
            i += best_len
            last = best_off + best_len
        else:
            lit.append(b0)
            i += 1
            last = -1
    flush()

    # Track destination offset of every raw op for exact single-byte stride refinement.
    new_dsp_ptr = int.from_bytes(dst[DSP_TABLE_OFF:DSP_TABLE_OFF + 4], "little") if len(dst) > DSP_TABLE_OFF + 4 else DSP0_ADDR
    new_dsp_off = new_dsp_ptr - APP_BASE
    reloc_dsp_active = (
        new_dsp_ptr != DSP0_ADDR
        and new_dsp_off >= 0
        and new_dsp_off + 6 + 3 * DSP0_WORDS <= n_dst
    )

    pos: list[int] = []
    p = 0
    for op in raw_ops:
        pos.append(p)
        p += op[2] if op[0] in (0, 2) else len(op[1])

    refined: list[list[Any]] = []
    for k, op in enumerate(raw_ops):
        if op[0] != 1:
            refined.append(op)
            continue

        base_dst = pos[k]
        raw = op[1]
        reloc_start = new_dsp_off + 6
        reloc_end = reloc_start + 3 * DSP0_WORDS
        delta: int | None = None
        reloc_only = False
        if reloc_dsp_active and base_dst < reloc_end and (base_dst + len(raw)) > reloc_start:
            delta = DSP0_STOCK_OFF - new_dsp_off
            reloc_only = True
        elif 0 < k < len(raw_ops) - 1 and raw_ops[k - 1][0] == 0 and raw_ops[k + 1][0] == 0:
            d_prev = raw_ops[k - 1][1] - pos[k - 1]
            d_next = raw_ops[k + 1][1] - pos[k + 1]
            if d_prev == d_next:
                delta = d_prev
        if delta is None and base_dst < n_src and (
            k == 0
            or (raw_ops[k - 1][0] == 0 and raw_ops[k - 1][1] == pos[k - 1])
            or (k + 1 < len(raw_ops) and raw_ops[k + 1][0] == 0 and raw_ops[k + 1][1] == pos[k + 1])
        ):
            delta = 0

        if delta is None:
            refined.append(op)
            continue

        def _is_copy_byte(off_in_raw: int) -> tuple[bool, int]:
            dp_ = base_dst + off_in_raw
            so_ = dp_ + delta  # type: ignore[operator]
            if reloc_only:
                ok_ = (
                    reloc_start <= dp_ < reloc_end
                    and (DSP0_STOCK_OFF + 6) <= so_ < (DSP0_STOCK_OFF + 6 + 3 * DSP0_WORDS)
                    and src[so_] == raw[off_in_raw]
                )
            else:
                ok_ = (
                    0 <= so_ < n_src
                    and src[so_] == raw[off_in_raw]
                    and not (reloc_dsp_active and DSP0_STOCK_OFF <= dp_ < (DSP0_STOCK_OFF + 6 + 3 * DSP0_WORDS))
                )
                if ok_ and reloc_dsp_active and reloc_start <= dp_ < reloc_end:
                    ok_ = (DSP0_STOCK_OFF + 6) <= so_ < (DSP0_STOCK_OFF + 6 + 3 * DSP0_WORDS)
            return ok_, so_

        j = 0
        while j < len(raw):
            in_src, so = _is_copy_byte(j)
            if in_src:
                j2 = j + 1
                while j2 < len(raw) and _is_copy_byte(j2)[0]:
                    j2 += 1
                refined.append([0, so, j2 - j])
                j = j2
            else:
                j2 = j + 1
                while j2 < len(raw) and not _is_copy_byte(j2)[0]:
                    j2 += 1
                refined.append([1, raw[j:j2]])
                j = j2

    # Coalesce adjacent contiguous COPY or identical-byte FILL operations.
    merged: list[list[Any]] = []
    for op in refined:
        if (
            op[0] == 0
            and merged
            and merged[-1][0] == 0
            and merged[-1][1] + merged[-1][2] == op[1]
        ):
            merged[-1][2] += op[2]
        elif op[0] == 2 and merged and merged[-1][0] == 2 and merged[-1][1] == op[1]:
            merged[-1][2] += op[2]
        else:
            merged.append(op)

    return [
        [0, op[1], op[2]]
        if op[0] == 0
        else ([2, op[1], op[2]] if op[0] == 2 else [1, base64.b64encode(op[1]).decode("ascii")])
        for op in merged
    ]


def apply_patch(src: bytes, ops: list[list[Any]]) -> tuple[bytes, dict[str, int]]:
    """Applies [COPY=0, ADD=1, FILL=2] ops to src and returns (image_bytes, stats)."""
    out = bytearray()
    stats = {
        "ops": len(ops),
        "copy_bytes": 0,
        "fill_bytes": 0,
        "add_bytes": 0,
        "copy_ops": 0,
        "fill_ops": 0,
        "add_ops": 0,
    }
    n_src = len(src)
    for op in ops:
        kind = op[0]
        if kind == 0:
            off, ln = int(op[1]), int(op[2])
            if off < 0 or ln < 0 or off + ln > n_src:
                raise ValueError(f"COPY out of range: off={off}, len={ln}, src={n_src}")
            out.extend(src[off:off + ln])
            stats["copy_bytes"] += ln
            stats["copy_ops"] += 1
        elif kind == 1:
            chunk = base64.b64decode(op[1], validate=True)
            out.extend(chunk)
            stats["add_bytes"] += len(chunk)
            stats["add_ops"] += 1
        elif kind == 2:
            val, ln = int(op[1]), int(op[2])
            if not (0 <= val <= 255) or ln < 0:
                raise ValueError(f"FILL out of range: byte={val}, len={ln}")
            out.extend(bytes([val]) * ln)
            stats["fill_bytes"] += ln
            stats["fill_ops"] += 1
        else:
            raise ValueError(f"Unknown patch op: {kind!r}")
    return bytes(out), stats


def audit_patch(
    src: bytes,
    entry: dict[str, Any],
    expect_bin: bytes | None = None,
    expect_syx: bytes | None = None,
    min_match: int = 8,
) -> dict[str, Any]:
    """Audits one patch entry for zero stock-byte leakage and exact binary/SysEx fidelity."""
    ops = entry["ops"]
    out, stats = apply_patch(src, ops)
    n_src = len(src)

    sub8 = {src[i:i + min_match] for i in range(n_src - min_match + 1)}

    new_dsp_ptr = int.from_bytes(out[DSP_TABLE_OFF:DSP_TABLE_OFF + 4], "little")
    new_dsp_off = new_dsp_ptr - APP_BASE
    reloc_dsp_active = (
        new_dsp_ptr != DSP0_ADDR
        and new_dsp_off >= 0
        and new_dsp_off + 6 + 3 * DSP0_WORDS <= len(out)
    )

    leaks8 = 0
    unchanged_in_stock = 0
    unchanged_in_reloc_dsp = 0
    p = 0
    for op in ops:
        kind = op[0]
        if kind == 0:
            p += int(op[2])
        elif kind == 2:
            p += int(op[2])
        else:
            chunk = base64.b64decode(op[1], validate=True)
            for k in range(len(chunk) - min_match + 1):
                if chunk[k:k + min_match] in sub8:
                    leaks8 += 1
            for k, bval in enumerate(chunk):
                dp = p + k
                in_dead_dsp_hole = (
                    reloc_dsp_active
                    and DSP0_STOCK_OFF <= dp < (DSP0_STOCK_OFF + 6 + 3 * DSP0_WORDS)
                )
                if dp < n_src and not in_dead_dsp_hole and bval == src[dp]:
                    unchanged_in_stock += 1
                if reloc_dsp_active and (new_dsp_off + 6) <= dp < (new_dsp_off + 6 + 3 * DSP0_WORDS):
                    rel = dp - (new_dsp_off + 6)
                    if bval == src[DSP0_STOCK_OFF + 6 + rel]:
                        unchanged_in_reloc_dsp += 1
            p += len(chunk)

    assert leaks8 == 0, f"{entry.get('key')}: found {leaks8} contiguous {min_match}-byte stock matches in ADD ops!"
    assert unchanged_in_stock == 0, f"{entry.get('key')}: {unchanged_in_stock} unchanged stock bytes inside ADD ops!"
    assert unchanged_in_reloc_dsp == 0, f"{entry.get('key')}: {unchanged_in_reloc_dsp} unchanged relocated DSP bytes inside ADD ops!"

    img_sha = ct_fw.sha256(out)
    crc = ct_fw.crc32_mpeg2(out)
    syx = ct_fw.encode(out)
    syx_sha = ct_fw.sha256(syx)

    assert len(out) == entry["size"], f"{entry.get('key')}: size {len(out)} != {entry['size']}"
    assert crc == entry["crc32"], f"{entry.get('key')}: crc {crc:#x} != {entry['crc32']:#x}"
    assert img_sha == entry["image_sha256"], f"{entry.get('key')}: image sha mismatch"
    assert len(syx) == entry["syx_size"], f"{entry.get('key')}: syx size {len(syx)} != {entry['syx_size']}"
    assert syx_sha == entry["syx_sha256"], f"{entry.get('key')}: syx sha mismatch"

    if expect_bin is not None:
        assert out == expect_bin, f"{entry.get('key')}: patched binary != expected .bin"
    if expect_syx is not None:
        assert syx == expect_syx, f"{entry.get('key')}: encoded .syx != expected .syx"

    return {
        **stats,
        "leaks8": leaks8,
        "unchanged_in_stock": unchanged_in_stock,
        "unchanged_in_reloc_dsp": unchanged_in_reloc_dsp,
        "image_sha256": img_sha,
        "syx_sha256": syx_sha,
        "crc32": crc,
        "size": len(out),
        "syx_size": len(syx),
    }


def extract_patches_from_html(html: str) -> dict[str, dict[str, Any]]:
    """Extracts and parses the PATCHES JSON object embedded inside ct_uploader.html."""
    m = PATCHES_MARKER_RE.search(html)
    if not m:
        raise ValueError("PATCHES markers not found in HTML")
    raw_json = m.group(1).replace("<\\/", "</")
    data = json.loads(raw_json)
    if not isinstance(data, dict) or not data:
        raise ValueError("PATCHES payload is empty or invalid")
    return data


def _read_marker(img: bytes, fallback: str) -> str:
    raw = img[MARK_OFF:MARK_OFF + 5]
    try:
        s = raw.decode("ascii")
        if s.isalnum():
            return s
    except UnicodeDecodeError:
        pass
    return fallback


def _extract_version_prefix(manifest: dict[str, Any] | None) -> str:
    if manifest:
        name = str(manifest.get("name", ""))
        m = re.search(r"\bv(\d+\.\d+(?:\.\d+)?)\b", name)
        if m:
            return f"v{m.group(1)}"
    return "v5.2.187"


def build_patch_entry(
    stock_img: bytes,
    target_bin: bytes,
    *,
    key: str,
    label: str,
    description: str,
    filename: str,
) -> tuple[dict[str, Any], dict[str, Any]]:
    ops = make_clean_patch(stock_img, target_bin)
    syx = ct_fw.encode(target_bin)
    entry: dict[str, Any] = {
        "key": key,
        "label": label,
        "desc": description,
        "filename": filename,
        "size": len(target_bin),
        "syx_size": len(syx),
        "crc32": ct_fw.crc32_mpeg2(target_bin),
        "image_sha256": ct_fw.sha256(target_bin),
        "syx_sha256": ct_fw.sha256(syx),
        "ops": ops,
    }
    audit = audit_patch(stock_img, entry, expect_bin=target_bin, expect_syx=syx)
    return entry, audit


def collect_patches(
    stock_img: bytes,
    primary_bin_data: bytes | None = None,
    manifest: dict[str, Any] | None = None,
    include_legacy: bool = False,
    stock_s1_bin_data: bytes | None = None,
) -> tuple[dict[str, dict[str, Any]], dict[str, dict[str, Any]]]:
    """Builds and audits all patch entries to embed into ct_uploader.html."""
    if primary_bin_data is None:
        bin_path = DEFAULT_BIN if DEFAULT_BIN.exists() else ALT_BIN
        if not bin_path.exists():
            raise FileNotFoundError(f"Primary target binary not found: {DEFAULT_BIN} or {ALT_BIN}")
        primary_bin_data = bin_path.read_bytes()

    if stock_s1_bin_data is None and DEFAULT_STOCK_S1_BIN.exists():
        stock_s1_bin_data = DEFAULT_STOCK_S1_BIN.read_bytes()

    if manifest is None:
        man_path = DEFAULT_MANIFEST if DEFAULT_MANIFEST.exists() else (ALT_MANIFEST if ALT_MANIFEST.exists() else None)
        if man_path is not None:
            manifest = json.loads(man_path.read_text(encoding="utf-8"))

    marker = _read_marker(primary_bin_data, str((manifest or {}).get("report", {}).get("marker", "W8952")))
    ver = _extract_version_prefix(manifest)

    specs: list[tuple[str, bytes, str, str, str]] = [
        (
            marker,
            primary_bin_data,
            f"{ver} [{marker}] — Warps Parasites + 16-Pad LXR-02 + Perf FX (Recommended)",
            "Synth 1: Warps Parasites + 6 Plaits/Braids Engines + ZDF Filter (14 engines · 96 factory + 64 user pack slots, Mixer Mute) · Synth 2: 16-Pad LXR-02 Drum Machine (85 factory + 11 native pack slots, 1:1 grid, ratchets) · Stock Drums 1–4: Per-Pad 7-knob controls (4×64) + On-Device Master Audio Resampling (long-press Rec) · FX Page: 7 One-Pad Master Performance FX (Pads 25–31) · 48 kHz Stereo USB Audio Out (MSD off by default) · WL51 project save · 4-Mode MIDI Thru · USB live telemetry (ct_live.html)",
            "circuittracks-4486-WARPS-LXR-NATIVE.syx",
        )
    ]

    if stock_s1_bin_data is not None:
        s1_marker = _read_marker(stock_s1_bin_data, "S0000")
        specs.append(
            (
                s1_marker,
                stock_s1_bin_data,
                f"{ver} [{s1_marker}] — Stock Synth 1 + 16-Pad LXR-02 + Perf FX",
                "Synth 1: 100% Stock Novation Nova Poly (stock knobs, note view, factory/user packs, presets, MIDI CC & mixer) · Synth 2: 16-Pad LXR-02 Drum Machine (85 factory + 11 native pack slots, 1:1 grid, ratchets) · Stock Drums 1–4: Per-Pad 7-knob controls (4×64) + On-Device Master Audio Resampling (long-press Rec) · FX Page: 7 One-Pad Master Performance FX (Pads 25–31) · 48 kHz Stereo USB Audio Out (MSD off by default) · WL51 project save · 4-Mode MIDI Thru · Ch16 CC27 fix · USB live telemetry",
                "circuittracks-4486-STOCK-S1-LXR.syx",
            )
        )

    if include_legacy:
        legacy_defs = [
            (
                RC_ROOT / "out/circuittracks-4486-M2K-LXR-NATIVE.bin",
                "DF2EB",
                "v4.4 [DF2EB] — MONO2K + 16-Pad LXR-02 (Legacy)",
                "Synth 1: MONO2K monosynth (64 factory patches + 1 ms LFOs) · Synth 2: 16-Pad LXR-02 Drum Machine (85 kits, 1:1 grid, ratchets) · 4-Mode MIDI Thru",
                "circuittracks-4486-M2K-LXR-NATIVE.syx",
            ),
            (
                RC_ROOT / "out/circuittracks-4486-OBV-LXR-NATIVE.bin",
                "D5B5B",
                "v3.6 [D5B5B] — OberVave 8-Voice + LXR-02 (Legacy)",
                "Synth 1: 8-voice OberVave analog synth · Synth 2: Erica Synths LXR-02 6-voice drum engine · 4-Mode MIDI Thru",
                "circuittracks-4486-OBV-LXR-NATIVE.syx",
            ),
        ]
        for lpath, fallback_mark, lbl, desc, fname in legacy_defs:
            if not lpath.exists():
                raise FileNotFoundError(f"Legacy binary requested but missing: {lpath}")
            ldata = lpath.read_bytes()
            lmark = _read_marker(ldata, fallback_mark)
            specs.append((lmark, ldata, lbl, desc, fname))

    patches: dict[str, dict[str, Any]] = {}
    audits: dict[str, dict[str, Any]] = {}
    for k, bdata, lbl, desc, fname in specs:
        entry, audit = build_patch_entry(
            stock_img,
            bdata,
            key=k,
            label=lbl,
            description=desc,
            filename=fname,
        )
        patches[k] = entry
        audits[k] = audit
    return patches, audits


def render_uploader_html(patches: dict[str, dict[str, Any]]) -> str:
    patches_json = json.dumps(patches, separators=(",", ":"), ensure_ascii=True).replace("</", "<\\/")
    return (
        TEMPLATE
        .replace("__STOCK_SYX__", ct_fw.STOCK_4486["syx_sha256"])
        .replace("__STOCK_IMG__", ct_fw.STOCK_4486["image_sha256"])
        .replace("__STOCK_SIZE__", str(ct_fw.STOCK_4486["size"]))
        .replace("__STOCK_CRC__", f"{ct_fw.STOCK_4486['crc']:#010x}")
        .replace("__STOCK_CRC_INT__", str(ct_fw.STOCK_4486["crc"]))
        .replace("__PATCHES__", patches_json)
    )


def generate_uploader(
    stock_img: bytes,
    primary_bin_data: bytes | None = None,
    manifest: dict[str, Any] | None = None,
    include_legacy: bool = False,
    out_paths: list[Path] | None = None,
    stock_s1_bin_data: bytes | None = None,
) -> tuple[str, dict[str, dict[str, Any]]]:
    """Generates, audits, and writes the client-side patcher HTML to target paths."""
    patches, audits = collect_patches(
        stock_img,
        primary_bin_data=primary_bin_data,
        manifest=manifest,
        include_legacy=include_legacy,
        stock_s1_bin_data=stock_s1_bin_data,
    )
    html = render_uploader_html(patches)
    targets = out_paths if out_paths is not None else [p for p in SYNC_OUT_PATHS if p.parent.exists()]
    for p in targets:
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_bytes(html.encode("utf-8"))
    return html, audits


TEMPLATE = r"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Circuit Tracks Native Dual Engine — Patcher &amp; Uploader</title>
<style>
  :root {
    --bg: #111214;
    --card: #181a1e;
    --well: #121316;
    --line: #262930;
    --line-hi: #343942;
    --ink: #f4f4f5;
    --muted: #a1a7b3;
    --dim: #7c828f;
    --acc: #ff5500;
    --acc-hi: #ff6a1f;
    --ok: #34d399;
    --warn: #fbbf24;
    --bad: #f87171;
    --sans: "Inter", -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Helvetica, Arial, sans-serif;
    --mono: ui-monospace, "SF Mono", "JetBrains Mono", Menlo, Consolas, monospace;
  }

  * { box-sizing: border-box; }
  html { color-scheme: dark; }

  body {
    margin: 0;
    padding: 40px 20px 64px;
    background: var(--bg);
    color: var(--ink);
    font: 15px/1.55 var(--sans);
    -webkit-font-smoothing: antialiased;
  }

  main { max-width: 700px; margin: 0 auto; }

  a { color: var(--ink); text-decoration: underline; text-decoration-color: #464c59; text-underline-offset: 3px; }
  a:hover { color: #fff; text-decoration-color: var(--acc); }

  code {
    font-family: var(--mono);
    font-size: 0.86em;
    color: var(--ink);
    background: rgba(255, 255, 255, 0.06);
    padding: 1px 5px;
    border-radius: 4px;
  }

  /* Quiet Page Header */
  header.top {
    margin-bottom: 28px;
    display: flex;
    align-items: flex-start;
    justify-content: space-between;
    gap: 16px;
    flex-wrap: wrap;
  }
  .title-row { display: flex; align-items: center; gap: 10px; }
  .dot {
    width: 10px;
    height: 10px;
    border-radius: 50%;
    background: var(--acc);
    flex: none;
  }
  h1 {
    margin: 0;
    font-size: 1.45rem;
    font-weight: 700;
    letter-spacing: -0.02em;
    line-height: 1.25;
  }
  .sub {
    margin: 6px 0 0;
    color: var(--muted);
    font-size: 0.94rem;
    line-height: 1.5;
  }
  nav.nav {
    display: flex;
    gap: 16px;
    padding-top: 4px;
    font-size: 0.88rem;
  }
  nav.nav a { color: var(--muted); text-decoration: none; }
  nav.nav a:hover { color: var(--ink); }

  /* Step Cards */
  section.step {
    background: var(--card);
    border: 1px solid var(--line);
    border-radius: 6px;
    padding: 22px 24px;
    margin-bottom: 16px;
    transition: border-color 0.15s;
  }
  section.step.drop { border-color: var(--acc); }

  h2 {
    margin: 0 0 14px;
    display: flex;
    align-items: center;
    gap: 10px;
    font-size: 1rem;
    font-weight: 600;
    letter-spacing: -0.01em;
    color: var(--ink);
  }
  .num {
    display: inline-flex;
    align-items: center;
    justify-content: center;
    width: 22px;
    height: 22px;
    border-radius: 4px;
    background: var(--acc);
    color: #0e0f11;
    font-size: 0.78rem;
    font-weight: 700;
    flex: none;
  }

  .help {
    margin: 10px 0 0;
    color: var(--muted);
    font-size: 0.88rem;
    line-height: 1.5;
  }
  .tip {
    margin: 0 0 14px;
    color: var(--muted);
    font-size: 0.9rem;
    line-height: 1.5;
  }
  .desc {
    margin: 10px 0 0;
    color: var(--muted);
    font-size: 0.9rem;
    line-height: 1.55;
  }

  /* Dropzone */
  .drop-box {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 14px;
    flex-wrap: wrap;
    padding: 18px 20px;
    background: var(--well);
    border: 1px dashed var(--line-hi);
    border-radius: 6px;
    cursor: pointer;
    transition: border-color 0.15s;
  }
  .drop-box:hover { border-color: var(--acc); }
  section.step.drop .drop-box { border-color: var(--acc); }
  section.step.locked .drop-box { opacity: 0.5; pointer-events: none; }
  .drop-input {
    position: absolute;
    width: 1px;
    height: 1px;
    overflow: hidden;
    clip: rect(0 0 0 0);
    white-space: nowrap;
  }
  .drop-text strong { display: block; font-size: 0.95rem; font-weight: 600; color: var(--ink); }
  .drop-text span { display: block; margin-top: 2px; font-size: 0.84rem; color: var(--dim); }
  .browse {
    font-size: 0.85rem;
    font-weight: 600;
    color: var(--ink);
    background: #23262d;
    border: 1px solid var(--line-hi);
    border-radius: 5px;
    padding: 7px 13px;
    white-space: nowrap;
  }

  /* Readout Wells */
  .well {
    margin-top: 14px;
    padding: 11px 14px;
    background: var(--well);
    border: 1px solid var(--line);
    border-radius: 5px;
    font-family: var(--mono);
    font-size: 0.78rem;
    line-height: 1.6;
    color: var(--muted);
    word-break: break-all;
  }
  .well code { background: none; padding: 0; color: var(--ink); font-size: 1em; }
  #log {
    height: 160px;
    overflow: auto;
    margin-top: 0;
    white-space: pre-wrap;
    color: #9ca3af;
  }
  #log div { padding: 1px 0; }

  /* Buttons */
  button {
    font: 600 0.9rem/1 var(--sans);
    padding: 10px 18px;
    border-radius: 5px;
    border: 1px solid transparent;
    background: var(--acc);
    color: #0e0f11;
    cursor: pointer;
    transition: background 0.12s;
  }
  button:hover:not(:disabled) { background: var(--acc-hi); }
  button.sec {
    background: transparent;
    color: var(--ink);
    border-color: var(--line-hi);
  }
  button.sec:hover:not(:disabled) { background: #23262d; }
  button:disabled {
    background: #23262d;
    color: #636976;
    border-color: transparent;
    cursor: not-allowed;
  }
  button.sec:disabled { background: transparent; border-color: var(--line); color: #565c68; }

  /* Selects */
  label.fld {
    display: block;
    margin-bottom: 6px;
    font-size: 0.82rem;
    font-weight: 500;
    color: var(--muted);
  }
  select {
    appearance: none;
    -webkit-appearance: none;
    width: 100%;
    font: 500 0.9rem/1.35 var(--sans);
    color: var(--ink);
    background-color: var(--well);
    background-image: url("data:image/svg+xml,%3Csvg xmlns='http://www.w3.org/2000/svg' width='12' height='8' viewBox='0 0 12 8'%3E%3Cpath d='M1.5 1.75L6 6.25L10.5 1.75' stroke='%239ca3af' stroke-width='1.5' fill='none' stroke-linecap='round' stroke-linejoin='round'/%3E%3C/svg%3E");
    background-repeat: no-repeat;
    background-position: right 12px center;
    border: 1px solid var(--line-hi);
    border-radius: 5px;
    padding: 10px 36px 10px 12px;
    cursor: pointer;
  }
  select:focus { outline: none; border-color: var(--acc); }
  select:disabled { opacity: 0.55; cursor: not-allowed; }
  #outSel, #inSel { font-family: var(--mono); font-size: 0.82rem; }

  .row { display: flex; gap: 12px; align-items: center; flex-wrap: wrap; }
  .ports { display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 14px; margin-top: 16px; }

  /* Status text */
  .status { font-size: 0.86rem; font-weight: 500; }
  .status:empty { display: none; }
  .ok { color: var(--ok); }
  .warn { color: var(--warn); }
  .bad { color: var(--bad); }
  .dim { color: var(--dim); font-size: 0.84rem; }

  #modeNote { margin: 0 0 14px; font-size: 0.92rem; font-weight: 500; }
  #phase { margin: 12px 0 0; font-size: 0.88rem; font-weight: 500; }
  #phase:empty { display: none; }

  /* Progress */
  .prog-wrap { display: flex; align-items: center; gap: 12px; margin-top: 16px; }
  progress {
    flex: 1;
    appearance: none;
    -webkit-appearance: none;
    height: 6px;
    border: 0;
    border-radius: 3px;
    overflow: hidden;
    background: #23262d;
  }
  progress::-webkit-progress-bar { background: #23262d; }
  progress::-webkit-progress-value { background: var(--acc); transition: width 0.08s linear; }
  progress::-moz-progress-bar { background: var(--acc); }
  #progText {
    font-family: var(--mono);
    font-size: 0.78rem;
    color: var(--muted);
    min-width: 96px;
    text-align: right;
  }

  .chk {
    display: inline-flex;
    align-items: center;
    gap: 8px;
    margin-top: 14px;
    font-size: 0.84rem;
    color: var(--dim);
    cursor: pointer;
  }
  .chk input { accent-color: var(--acc); width: 15px; height: 15px; margin: 0; }

  /* Details */
  details { margin-top: 16px; padding-top: 12px; border-top: 1px solid var(--line); }
  details.card {
    background: var(--card);
    border: 1px solid var(--line);
    border-radius: 6px;
    padding: 14px 20px;
    margin-top: 0;
    margin-bottom: 12px;
  }
  summary {
    cursor: pointer;
    font-size: 0.88rem;
    font-weight: 500;
    color: var(--muted);
    list-style-position: inside;
  }
  summary:hover { color: var(--ink); }
  details.card .well { margin-top: 12px; }
  ol { margin: 12px 0 0; padding-left: 20px; color: var(--muted); font-size: 0.88rem; }
  ol li { margin-bottom: 6px; }

  /* Quiet bottom links */
  .links-row {
    margin: 22px 0 0;
    padding-top: 16px;
    border-top: 1px solid var(--line);
    font-size: 0.84rem;
    color: var(--dim);
    line-height: 1.9;
  }
  .links-row a { color: var(--muted); }
  .links-row a:hover { color: var(--ink); }
  .links-row .sep { margin: 0 7px; color: #3c424d; }

  .foot {
    margin: 14px 0 0;
    font-size: 0.78rem;
    line-height: 1.55;
    color: var(--dim);
  }

  @media (max-width: 600px) {
    body { padding: 24px 14px 48px; }
    section.step { padding: 18px 16px; }
    .ports { grid-template-columns: 1fr; }
    #progText { min-width: 72px; }
  }
</style>
</head>
<body>
<main>
  <header class="top">
    <div>
      <div class="title-row">
        <span class="dot" aria-hidden="true"></span>
        <h1>Circuit Tracks Firmware Patcher</h1>
      </div>
      <p class="sub">Patches official <code>1.2.1 (4486)</code> firmware locally in your browser — no Novation code distributed.</p>
    </div>
    <nav class="nav" aria-label="Pages">
      <a href="index.html">Home</a>
      <a href="manual.html">Manual</a>
      <a href="ct_live.html">Live Control</a>
    </nav>
  </header>

  <section class="step" id="dropZone">
    <h2><span class="num">1</span>Official Stock Firmware</h2>
    <label class="drop-box" for="file">
      <input class="drop-input" type="file" id="file" accept=".syx,.bin">
      <span class="drop-text">
        <strong>Drop <code>circuittracks-firmware-4486.syx</code> or click to browse</strong>
        <span>Verified locally via SHA-256 — your file never leaves this browser</span>
      </span>
      <span class="browse">Choose file</span>
    </label>
    <p class="help">Need the file? <a href="https://components.novationmusic.com/api/v2/firmwares/168/file" target="_blank" rel="noopener noreferrer">Download official 4486 .syx</a> · <a href="https://components.novationmusic.com/" target="_blank" rel="noopener noreferrer">Novation Components</a></p>
    <div id="fileInfo" class="well">Waiting for unmodified <code>circuittracks-firmware-4486.syx</code> (expected SHA-256 <code>__STOCK_SYX__</code>).</div>
  </section>

  <section class="step">
    <h2><span class="num">2</span>Choose Firmware</h2>
    <label class="fld" for="ver">Target build</label>
    <select id="ver"></select>
    <p id="verDesc" class="desc"></p>
    <div id="verInfo" class="well"></div>
    <div class="row" style="margin-top:14px">
      <button type="button" id="btnDownload" class="sec" disabled>Save Patched .syx</button>
      <span class="dim">Personal backup only — do not redistribute modified firmware.</span>
    </div>
    <details>
      <summary>Patch &amp; audit details</summary>
      <div id="auditInfo" class="well"></div>
    </details>
  </section>

  <section class="step">
    <h2><span class="num">3</span>Connect Circuit Tracks</h2>
    <p class="tip">Turn on the unit while holding <b>Scales + Preset + Note</b> for bootloader mode.</p>
    <div class="row">
      <button id="btnMidi">Allow MIDI Access</button>
      <span id="midiState" class="status warn">no access</span>
      <span id="idState" class="status dim"></span>
    </div>
    <div class="ports">
      <div>
        <label class="fld" for="outSel">Output to Circuit Tracks</label>
        <select id="outSel"></select>
      </div>
      <div>
        <label class="fld" for="inSel">Input from Circuit Tracks</label>
        <select id="inSel"></select>
      </div>
    </div>
  </section>

  <section class="step">
    <h2><span class="num">4</span>Flash Firmware</h2>
    <p id="modeNote" class="warn">Click "Allow MIDI Access": firmware is only sent when the device is in bootloader mode.</p>
    <div class="row">
      <button id="btnSend" disabled>Send Firmware</button>
      <button id="btnAbort" class="sec" disabled>Cancel</button>
    </div>
    <div class="prog-wrap">
      <progress id="prog" value="0" max="100"></progress>
      <span id="progText">0%</span>
    </div>
    <p id="phase" class="warn"></p>
    <label class="chk"><input type="checkbox" id="anyMode"> Send even if the device is running normal firmware (not recommended)</label>
    <p class="help">Press <b>Play</b> on the unit when prompted. After reboot, open <a href="ct_live.html">ct_live.html</a> for live control or <a href="manual.html">manual.html</a> for reference.</p>
  </section>

  <details class="card" open>
    <summary>Transfer Log</summary>
    <div id="log" class="well"></div>
  </details>

  <details class="card">
    <summary>Setup &amp; Recovery Guide</summary>
    <ol>
      <li>Download the official unmodified <b>Circuit Tracks 1.2.1 (build 4486)</b> firmware from Novation: <a href="https://components.novationmusic.com/api/v2/firmwares/168/file" target="_blank" rel="noopener noreferrer">circuittracks-firmware-4486.syx</a> (direct Novation Components link, <code>432,961 bytes</code>) or via <a href="https://components.novationmusic.com/" target="_blank" rel="noopener noreferrer">Novation Components</a>.</li>
      <li>Close Novation Components and any DAW or MIDI application (on Windows, a MIDI port can only be opened by one app at a time).</li>
      <li>Connect the Circuit Tracks directly via USB and <b>power it on in bootloader mode: hold Scales + Preset + Note while turning it on</b>. Do not unplug power or USB during transfer.</li>
      <li>Use Chrome or Edge (Web MIDI with SysEx support).</li>
      <li><b>Recovery / Revert to Stock:</b> If needed, unplug USB, hold Power for 15–30 s, hold <b>Scales + Preset + Note</b> while turning it on, then choose <b>Official Stock 1.2.1</b> in Step 2 above (or use Novation Components).</li>
    </ol>
  </details>

  <div class="links-row">
    <a href="https://components.novationmusic.com/api/v2/firmwares/168/file" target="_blank" rel="noopener noreferrer">Download Official 4486 .syx</a><span class="sep">·</span>
    <a href="https://components.novationmusic.com/" target="_blank" rel="noopener noreferrer">Novation Components</a><span class="sep">·</span>
    <a href="https://pichenettes.github.io/mutable-instruments-documentation/modules/warps/manual/" target="_blank" rel="noopener noreferrer">Warps Official Manual</a><span class="sep">·</span>
    <a href="https://mqtthiqs.github.io/parasites/warps.html" target="_blank" rel="noopener noreferrer">Warps Parasites Manual</a><span class="sep">·</span>
    <a href="https://www.ericasynths.lv/media/LXR_manual.pdf" target="_blank" rel="noopener noreferrer">LXR-02 Manual (PDF)</a><span class="sep">·</span>
    <a href="https://www.ericasynths.lv/shop/standalone-instruments-1/drum-synthesizer-lxr-02/" target="_blank" rel="noopener noreferrer">LXR-02 Product Page</a><span class="sep">·</span>
    <a href="manual.html">Mod User Manual</a><span class="sep">·</span>
    <a href="ct_live.html">Live Knob Monitor</a>
  </div>

  <p class="foot">Not affiliated with Novation. Circuit Tracks, Components, and Novation are trademarks of Focusrite Audio Engineering Ltd. Synth 1 incorporates Mutable Instruments Warps (Parasites / MIT). MIDI Thru routing, Ch16 CC27 fix, Web-MIDI pull protocol, and client-side patcher design follow Circuit Hacks.</p>
</main>
<script>
"use strict";
const STOCK_SYX = "__STOCK_SYX__";
const STOCK_IMG = "__STOCK_IMG__";
const STOCK_SIZE = __STOCK_SIZE__;
const STOCK_CRC = __STOCK_CRC_INT__;
const PATCHES = /*__PATCHES_START__*/__PATCHES__/*__PATCHES_END__*/;
const NOV = [0xF0, 0x00, 0x20, 0x29, 0x00];
const $ = id => document.getElementById(id);

const esc = s => String(s).replace(/[&<>"']/g, c => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" })[c]);
const hex = a => Array.from(a, b => b.toString(16).padStart(2, "0")).join(" ");

function log(m, cls) {
  const d = document.createElement("div");
  if (cls) d.className = cls;
  d.textContent = new Date().toLocaleTimeString() + "  " + m;
  $("log").appendChild(d);
  $("log").scrollTop = 1e9;
}

// ---------- CRC-32/MPEG-2 & Novation 7-bit SysEx Codec
const CRC_T = (() => {
  const t = new Uint32Array(256);
  for (let i = 0; i < 256; i++) {
    let c = i << 24;
    for (let k = 0; k < 8; k++) c = (c & 0x80000000) ? ((c << 1) ^ 0x04C11DB7) : (c << 1);
    t[i] = c >>> 0;
  }
  return t;
})();

function crc32mpeg(u8) {
  let c = 0xFFFFFFFF;
  for (let i = 0; i < u8.length; i++) c = ((c << 8) ^ CRC_T[((c >>> 24) ^ u8[i]) & 0xFF]) >>> 0;
  return c >>> 0;
}

function nib(arr) {
  let v = 0;
  for (let i = 0; i < arr.length; i++) {
    if (arr[i] > 15) throw Error("nibble out of range");
    v = v * 16 + arr[i];
  }
  return v;
}

function nibbles(v, n) {
  const o = new Array(n);
  let x = v >>> 0;
  for (let i = n - 1; i >= 0; i--) {
    o[i] = x & 0xF;
    x = Math.floor(x / 16);
  }
  return o;
}

function unpackBlock(p) {
  if (p.length !== 37) throw Error("bad block length " + p.length);
  let bits = 0n;
  for (let i = 0; i < p.length; i++) {
    if (p[i] & 0x80) throw Error("non-MIDI byte in block");
    bits = (bits << 7n) | BigInt(p[i]);
  }
  bits >>= 3n;
  const out = new Uint8Array(32);
  for (let i = 31; i >= 0; i--) {
    out[i] = Number(bits & 0xFFn);
    bits >>= 8n;
  }
  return out;
}

function packBlock(b) {
  if (b.length !== 32) throw Error("bad raw block length " + b.length);
  let bits = 0n;
  for (let i = 0; i < 32; i++) bits = (bits << 8n) | BigInt(b[i]);
  bits <<= 3n;
  const o = new Array(37);
  for (let i = 36; i >= 0; i--) {
    o[i] = Number(bits & 0x7Fn);
    bits >>= 7n;
  }
  return o;
}

function splitSyx(u) {
  const msgs = [];
  for (let i = 0; i < u.length;) {
    const s = u.indexOf(0xF0, i);
    if (s < 0) break;
    const e = u.indexOf(0xF7, s);
    if (e < 0) throw Error("unterminated SysEx");
    const m = u.slice(s, e + 1);
    if (m.length < 7) throw Error("short SysEx message");
    for (let k = 0; k < 5; k++) if (m[k] !== NOV[k]) throw Error("non-Novation header");
    msgs.push(m);
    i = e + 1;
  }
  return msgs;
}

function decodeSyx(buf) {
  const u = buf instanceof Uint8Array ? buf : new Uint8Array(buf);
  const msgs = splitSyx(u);
  if (msgs.length < 3) throw Error("incomplete firmware SysEx");
  const cmd = msgs.map(m => m[5]);
  if (cmd[0] !== 0x71 || cmd[1] !== 0x7C || cmd[cmd.length - 1] !== 0x73 || cmd.slice(2, -1).some(c => c !== 0x72)) {
    throw Error("unexpected SysEx message order");
  }
  const init = msgs[0].slice(6, -1);
  if (init.length < 8 || init[0] !== 0x01 || init[1] !== 0x64) throw Error("not a Circuit Tracks firmware");
  const hdr = msgs[1].slice(6, -1);
  if (hdr.length < 23) throw Error("truncated firmware header");
  const size = nib(hdr.slice(7, 15));
  const crc = nib(hdr.slice(15, 23)) >>> 0;
  const blocks = [unpackBlock(msgs[msgs.length - 1].slice(6, -1))];
  for (let i = 2; i < msgs.length - 1; i++) blocks.push(unpackBlock(msgs[i].slice(6, -1)));
  const full = new Uint8Array(blocks.length * 32);
  for (let i = 0; i < blocks.length; i++) full.set(blocks[i], i * 32);
  if (size <= 0 || size > full.length || size > 0x70000) throw Error("invalid firmware image size");
  const img = full.slice(0, size);
  const gotCrc = crc32mpeg(img);
  if (gotCrc !== crc) throw Error("CRC-32/MPEG-2 mismatch");
  return { msgs, img, size, crc: gotCrc };
}

function encodeSyx(img) {
  if (img.length > 0x70000) throw Error("image exceeds 448 KB flash limit");
  const padLen = Math.ceil(img.length / 32) * 32;
  const pad = new Uint8Array(padLen).fill(0xFF);
  pad.set(img);
  const msgs = [];
  const H = NOV;
  msgs.push(Uint8Array.from([...H, 0x71, 0x01, 0x64, 0x00, 0x00, ...nibbles(0x572, 4), 0xF7]));
  msgs.push(Uint8Array.from([...H, 0x7C, 0x00, ...nibbles(0x572, 6), ...nibbles(img.length, 8), ...nibbles(crc32mpeg(img), 8), 0xF7]));
  for (let i = 32; i < pad.length; i += 32) {
    msgs.push(Uint8Array.from([...H, 0x72, ...packBlock(pad.subarray(i, i + 32)), 0xF7]));
  }
  msgs.push(Uint8Array.from([...H, 0x73, ...packBlock(pad.subarray(0, 32)), 0xF7]));
  return msgs;
}

function concat(msgs) {
  let n = 0;
  for (let i = 0; i < msgs.length; i++) n += msgs[i].length;
  const u = new Uint8Array(n);
  let p = 0;
  for (let i = 0; i < msgs.length; i++) { u.set(msgs[i], p); p += msgs[i].length; }
  return u;
}

function applyPatch(src, ops) {
  const chunks = [];
  let total = 0, copyBytes = 0, fillBytes = 0, addBytes = 0;
  for (let i = 0; i < ops.length; i++) {
    const o = ops[i];
    if (o[0] === 0) {
      const off = o[1], len = o[2];
      if (off < 0 || len < 0 || off + len > src.length) throw Error("patch copy out of range");
      const sl = src.subarray(off, off + len);
      chunks.push(sl); total += len; copyBytes += len;
    } else if (o[0] === 1) {
      const s = atob(o[1]);
      const b = new Uint8Array(s.length);
      for (let j = 0; j < s.length; j++) b[j] = s.charCodeAt(j);
      chunks.push(b); total += b.length; addBytes += b.length;
    } else if (o[0] === 2) {
      const val = o[1], len = o[2];
      if (len < 0) throw Error("patch fill out of range");
      const b = new Uint8Array(len).fill(val);
      chunks.push(b); total += len; fillBytes += len;
    } else {
      throw Error("unknown patch opcode " + o[0]);
    }
  }
  const out = new Uint8Array(total);
  let p = 0;
  for (let i = 0; i < chunks.length; i++) { out.set(chunks[i], p); p += chunks[i].length; }
  return { img: out, stats: { ops: ops.length, copyBytes, fillBytes, addBytes } };
}

// Pure-JS FIPS 180-4 SHA-256 fallback (for non-HTTPS LAN origins where crypto.subtle is unavailable)
const SHA256_K = new Uint32Array([
  0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,
  0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,
  0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,
  0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,
  0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,
  0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
  0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,
  0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2
]);
function sha256Pure(u8) {
  const l = u8.length, padLen = ((l + 9 + 63) & ~63);
  const m = new Uint8Array(padLen);
  m.set(u8); m[l] = 0x80;
  const bitLen = BigInt(l) * 8n;
  const dv = new DataView(m.buffer);
  dv.setUint32(padLen - 8, Number(bitLen >> 32n), false);
  dv.setUint32(padLen - 4, Number(bitLen & 0xFFFFFFFFn), false);
  const H = new Uint32Array([0x6a09e667,0xbb67ae85,0x3c6ef372,0xa54ff53a,0x510e527f,0x9b05688c,0x1f83d9ab,0x5be0cd19]);
  const W = new Uint32Array(64);
  const rotr = (x, n) => (x >>> n) | (x << (32 - n));
  for (let off = 0; off < padLen; off += 64) {
    for (let i = 0; i < 16; i++) W[i] = dv.getUint32(off + i * 4, false);
    for (let i = 16; i < 64; i++) {
      const s0 = rotr(W[i - 15], 7) ^ rotr(W[i - 15], 18) ^ (W[i - 15] >>> 3);
      const s1 = rotr(W[i - 2], 17) ^ rotr(W[i - 2], 19) ^ (W[i - 2] >>> 10);
      W[i] = (W[i - 16] + s0 + W[i - 7] + s1) >>> 0;
    }
    let a=H[0], b=H[1], c=H[2], d=H[3], e=H[4], f=H[5], g=H[6], h=H[7];
    for (let i = 0; i < 64; i++) {
      const S1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
      const ch = (e & f) ^ ((~e) & g);
      const t1 = (h + S1 + ch + SHA256_K[i] + W[i]) >>> 0;
      const S0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
      const maj = (a & b) ^ (a & c) ^ (b & c);
      const t2 = (S0 + maj) >>> 0;
      h = g; g = f; f = e; e = (d + t1) >>> 0;
      d = c; c = b; b = a; a = (t1 + t2) >>> 0;
    }
    H[0]=(H[0]+a)>>>0; H[1]=(H[1]+b)>>>0; H[2]=(H[2]+c)>>>0; H[3]=(H[3]+d)>>>0;
    H[4]=(H[4]+e)>>>0; H[5]=(H[5]+f)>>>0; H[6]=(H[6]+g)>>>0; H[7]=(H[7]+h)>>>0;
  }
  let out = "";
  for (let i = 0; i < 8; i++) out += H[i].toString(16).padStart(8, "0");
  return out;
}

async function sha256(buf) {
  const u = buf instanceof Uint8Array ? buf : new Uint8Array(buf);
  if (globalThis.crypto && crypto.subtle) {
    const h = await crypto.subtle.digest("SHA-256", u);
    return hex(new Uint8Array(h)).replace(/ /g, "");
  }
  return sha256Pure(u);
}

// ---------- State & Version Menu
let midi = null, devMode = null, idPending = null, xfer = null;
let stockImg = null, stockSyx = null, packets = null, preparedSyx = null, preparedName = null;
let prepSeq = 0;

for (const k of Object.keys(PATCHES)) {
  const o = document.createElement("option");
  o.value = k;
  o.textContent = PATCHES[k].label;
  $("ver").appendChild(o);
}
{
  const o = document.createElement("option");
  o.value = "STOCK";
  o.textContent = "Official Stock 1.2.1 (build 4486) — Unmodified Novation Firmware (Restore)";
  $("ver").appendChild(o);
}

function statsForPatch(P) {
  let copyBytes = 0, fillBytes = 0, addBytes = 0;
  for (const op of P.ops) {
    if (op[0] === 0) copyBytes += op[2];
    else if (op[0] === 2) fillBytes += op[2];
    else addBytes += atob(op[1]).length;
  }
  return { ops: P.ops.length, copyBytes, fillBytes, addBytes };
}

function refreshAuditDetails() {
  const lines = [];
  for (const k of Object.keys(PATCHES)) {
    const P = PATCHES[k];
    const st = statsForPatch(P);
    lines.push(`${k}: ops=${st.ops} · copy_from_stock=${st.copyBytes} B · fill=${st.fillBytes} B · original_mod=${st.addBytes} B · total=${P.size} B`);
  }
  lines.push("Opcodes: [0, src_off, len] copy from stock | [1, b64] original mod bytes | [2, byte, len] uniform fill");
  lines.push("Verify locally: python3 tools/make_patch_uploader.py --audit ct_uploader.html");
  $("auditInfo").textContent = lines.join("\n");
}
refreshAuditDetails();

function updateDownloadBtn() {
  $("btnDownload").disabled = !(preparedSyx && preparedName && !xfer && $("ver").value !== "STOCK");
}

function modeOk() { return devMode === "bootloader" || $("anyMode").checked; }
function showMode() {
  const n = $("modeNote");
  if (devMode === "bootloader") { n.textContent = "Device in bootloader mode: ready to send."; n.className = "ok"; }
  else if (devMode) { n.textContent = `Device is in ${devMode} mode: power it off and turn it back on while holding Scales + Preset + Note, then click "Allow MIDI Access".`; n.className = "warn"; }
  else { n.textContent = "Click \"Allow MIDI Access\": firmware is only sent when the device is in bootloader mode."; n.className = "warn"; }
  updateSend();
}

function updateSend() {
  updateDownloadBtn();
  $("btnSend").disabled = !(packets && outPort() && inPort() && !xfer && !idPending && modeOk());
}

function renderTargetPreview() {
  const v = $("ver").value;
  if (v === "STOCK") {
    $("verDesc").textContent = "Restores unmodified official Novation 1.2.1 (build 4486) firmware.";
    if (!stockImg) {
      $("verInfo").innerHTML = `Load official <code>circuittracks-firmware-4486.syx</code> in Step 1.<br>Expected SHA-256 ${STOCK_SYX}`;
    }
  } else {
    const P = PATCHES[v];
    const st = statsForPatch(P);
    $("verDesc").textContent = P.desc;
    if (!stockImg) {
      $("verInfo").innerHTML = `Load official <code>circuittracks-firmware-4486.syx</code> in Step 1 to patch locally.<br>Patch ops: ${st.ops} (${st.copyBytes} B copied from your stock file + ${st.fillBytes} B fill + ${st.addBytes} B original mod code)<br>Target output .bin: ${P.size} bytes · CRC32 0x${(P.crc32 >>> 0).toString(16).padStart(8, "0")} · .syx SHA-256 ${P.syx_sha256}`;
    }
  }
}

async function prepare() {
  const seq = ++prepSeq;
  packets = null; preparedSyx = null; preparedName = null;
  renderTargetPreview();
  updateSend();
  if (!stockImg) return;

  const v = $("ver").value;
  if (v === "STOCK") {
    packets = stockSyx;
    $("verInfo").innerHTML = `<span class="ok">✔ Official Stock 1.2.1 (build 4486) ready</span><br>image ${stockImg.length} bytes · CRC 0x${crc32mpeg(stockImg).toString(16).padStart(8, "0")} · ${packets.length} MIDI SysEx messages`;
    updateSend();
    return;
  }

  const P = PATCHES[v];
  try {
    $("verInfo").innerHTML = `<span class="warn">Patching locally in browser…</span>`;
    const res = applyPatch(stockImg, P.ops);
    const img = res.img;
    if (img.length !== P.size) throw Error(`image length ${img.length} != ${P.size}`);
    const gotCrc = crc32mpeg(img);
    if (gotCrc !== (P.crc32 >>> 0)) throw Error(`CRC mismatch 0x${gotCrc.toString(16)}`);
    const hi = await sha256(img);
    if (seq !== prepSeq) return;
    if (hi !== P.image_sha256) throw Error(`patched image SHA-256 mismatch (${hi.slice(0, 16)}…)`);

    const msgs = encodeSyx(img);
    const flatSyx = concat(msgs);
    if (flatSyx.length !== P.syx_size) throw Error(`SysEx length ${flatSyx.length} != ${P.syx_size}`);
    const hs = await sha256(flatSyx);
    if (seq !== prepSeq) return;
    if (hs !== P.syx_sha256) throw Error(`encoded SysEx SHA-256 mismatch (${hs.slice(0, 16)}…)`);

    packets = msgs;
    preparedSyx = flatSyx;
    preparedName = P.filename;
    $("verInfo").innerHTML =
      `<span class="ok">✔ ${esc(v)} locally patched &amp; SHA-256 verified</span><br>` +
      `Patched image: ${img.length} bytes · CRC 0x${gotCrc.toString(16).padStart(8, "0")} · SHA-256 ${hi}<br>` +
      `Encoded SysEx: ${flatSyx.length} bytes · ${msgs.length} messages · SHA-256 ${hs}<br>` +
      `Provenance: ${res.stats.copyBytes} B copied from your stock file + ${res.stats.fillBytes} B fill + ${res.stats.addBytes} B original mod code (${res.stats.ops} ops, 0 stock code embedded)`;
    log(`${v} locally patched and verified (${hs.slice(0, 16)}…)`, "ok");
  } catch (e) {
    if (seq !== prepSeq) return;
    $("verInfo").innerHTML = `<span class="bad">Patch failed: ${esc(e.message)}</span>`;
    log(`Patch failed (${v}): ${e.message}`, "bad");
  }
  updateSend();
}

async function handleStockFile(f) {
  stockImg = null; stockSyx = null; packets = null; preparedSyx = null; preparedName = null;
  updateSend();
  if (!f) return;
  const buf = await f.arrayBuffer();
  const u8 = new Uint8Array(buf);
  const h = await sha256(u8);
  let html = `${esc(f.name)} · ${buf.byteLength} bytes<br>Input SHA-256 ${h}<br>`;
  try {
    let img = null, msgs = null;
    if (u8[0] === 0xF0) {
      const dec = decodeSyx(u8);
      if (dec.size !== STOCK_SIZE || dec.crc !== (STOCK_CRC >>> 0)) throw Error("not Circuit Tracks 1.2.1 build 4486");
      const ih = await sha256(dec.img);
      if (ih !== STOCK_IMG) throw Error("decoded image SHA-256 mismatch");
      img = dec.img;
      msgs = h === STOCK_SYX ? dec.msgs : encodeSyx(dec.img);
    } else if (h === STOCK_IMG && u8.length === STOCK_SIZE && crc32mpeg(u8) === (STOCK_CRC >>> 0)) {
      img = u8;
      msgs = encodeSyx(img);
    }
    if (!img || !msgs) {
      $("fileInfo").innerHTML = html + `<span class="bad">Not the official unmodified Circuit Tracks 1.2.1 (build 4486) firmware. Download it via the Novation link above.</span>`;
      await prepare();
      return;
    }
    stockImg = img;
    stockSyx = msgs;
    $("fileInfo").innerHTML = html + `<span class="ok">✔ Verified official Circuit Tracks 1.2.1 (build 4486)</span> · image ${img.length} bytes · ${msgs.length} SysEx messages`;
    log(`Verified official stock 4486 (${f.name}, ${img.length} B)`, "ok");
    await prepare();
  } catch (e) {
    $("fileInfo").innerHTML = html + `<span class="bad">Invalid official file: ${esc(e.message)}</span>`;
    await prepare();
  }
}

$("file").onchange = () => { void handleStockFile($("file").files[0]); };
{
  const dz = $("dropZone");
  dz.addEventListener("dragover", e => { e.preventDefault(); if (!$("file").disabled) dz.classList.add("drop"); });
  dz.addEventListener("dragleave", () => dz.classList.remove("drop"));
  dz.addEventListener("drop", e => {
    e.preventDefault(); dz.classList.remove("drop");
    if ($("file").disabled) return;
    const f = e.dataTransfer && e.dataTransfer.files && e.dataTransfer.files[0];
    if (f) void handleStockFile(f);
  });
}

$("ver").onchange = () => {
  void prepare();
};
$("anyMode").onchange = updateSend;

$("btnDownload").onclick = () => {
  if (!preparedSyx || !preparedName) return;
  const blob = new Blob([preparedSyx], { type: "application/octet-stream" });
  const url = URL.createObjectURL(blob);
  const a = document.createElement("a");
  a.href = url;
  a.download = preparedName;
  document.body.appendChild(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 10000);
  log(`Saved local personal backup: ${preparedName} (${preparedSyx.length} bytes)`, "ok");
};

// ---------- Safe Web-MIDI lifecycle
function closePort(p) {
  if (!p) return;
  try { if (p.type === "input") p.onmidimessage = null; } catch (e) {}
  if (p.state === "disconnected") return;
  try { if (p.type === "output" && p.clear) p.clear(); } catch (e) {}
  try { if (p.connection !== "closed") Promise.resolve(p.close()).catch(() => {}); } catch (e) {}
}

function openPorts(inp, out, ms = 6000) {
  return Promise.race([
    Promise.all([inp.open(), out.open()]),
    new Promise((_, rej) => setTimeout(() => rej(new Error("port not responding (is the device rebooting?)")), ms)),
  ]);
}

function dropMidi(msg) {
  releaseAll();
  midi = null;
  devMode = null;
  for (const id of ["outSel", "inSel"]) $(id).innerHTML = "";
  $("idState").textContent = "";
  $("idState").className = "status dim";
  $("midiState").textContent = msg;
  $("midiState").className = "status warn";
  $("btnMidi").disabled = false;
  showMode();
}

function releaseAll() {
  if (idPending) { clearTimeout(idPending.t); idPending.inp.removeEventListener("midimessage", idPending.h); idPending = null; }
  if (xfer) { clearTimeout(xfer.timer); xfer.inp.removeEventListener("midimessage", onMsg); xfer = null; }
  if (!midi) return;
  midi.onstatechange = null;
  for (const p of midi.inputs.values()) closePort(p);
  for (const p of midi.outputs.values()) closePort(p);
}

window.addEventListener("pagehide", () => { try { releaseAll(); } catch (e) {} midi = null; });
window.addEventListener("beforeunload", e => {
  if (xfer) { e.preventDefault(); e.returnValue = ""; return; }
  releaseAll();
});

$("btnMidi").onclick = async () => {
  if (midi) releaseAll();
  devMode = null;
  $("idState").textContent = "";
  try { midi = await navigator.requestMIDIAccess({ sysex: true }); }
  catch (e) { $("midiState").textContent = "access denied: " + e.message; $("midiState").className = "status bad"; showMode(); return; }
  $("midiState").textContent = "access granted"; $("midiState").className = "status ok";
  log(`MIDI: access granted, ${midi.inputs.size} inputs and ${midi.outputs.size} outputs: ` + [...midi.inputs.values(), ...midi.outputs.values()].map(p => `"${p.name}"`).join(", "));
  midi.onstatechange = onState;
  fillPorts();
  showMode();
  if (outPort() && inPort()) {
    identifyDevice();
  } else {
    $("idState").textContent = "no MIDI ports found";
    $("idState").className = "status warn";
  }
};

let portsTimer = null;
function onState(ev) {
  const p = ev.port;
  log(`MIDI: ${p.type} "${p.name}" ${p.state} / ${p.connection}`);
  if (p.state === "disconnected") {
    if (xfer && (p === xfer.out || p === xfer.inp)) {
      finish("Circuit Tracks port disappeared (did it reboot or disconnect?)", "warn");
      dropMidi("device is rebooting: wait for it to start and click \"Allow MIDI Access\"");
      return;
    }
    if (idPending && (p === idPending.out || p === idPending.inp)) idDone("device disconnected", "bad");
    closePort(p);
    if (/circuit\s*(tracks|trk)/i.test(p.name || "")) {
      dropMidi("Circuit Tracks disconnected or rebooted: when ready, click \"Allow MIDI Access\"");
      return;
    }
  }
  clearTimeout(portsTimer);
  portsTimer = setTimeout(() => { if (midi) fillPorts(); }, 400);
}

function score(name) {
  if (!/circuit\s*(tracks|trk)/i.test(name)) return -1;
  if (/midi ?[23]|midiin2|midiout2|midiin3|midiout3|din|daw/i.test(name)) return 0;
  return 2;
}

function fillPorts() {
  if (!midi) return;
  for (const [sel, map] of [[$("outSel"), midi.outputs], [$("inSel"), midi.inputs]]) {
    const prev = sel.value; sel.innerHTML = "";
    const ports = [...map.values()].sort((a, b) => score(b.name) - score(a.name));
    for (const p of ports) {
      const o = document.createElement("option");
      o.value = p.id;
      o.textContent = p.name + (score(p.name) === 2 ? "  ← recommended" : "");
      sel.appendChild(o);
    }
    if ([...sel.options].some(o => o.value === prev)) sel.value = prev;
  }
  updateSend();
}

const outPort = () => midi && midi.outputs.get($("outSel").value);
const inPort = () => midi && midi.inputs.get($("inSel").value);

function idDone(msg, cls) {
  if (!idPending) return;
  const { t, inp, out, h } = idPending;
  idPending = null;
  clearTimeout(t);
  inp.removeEventListener("midimessage", h);
  closePort(inp);
  closePort(out);
  if (msg) { $("idState").textContent = msg; $("idState").className = cls ? "status " + cls : "status dim"; }
  updateSend();
}

function identifyDevice() {
  const out = outPort(), inp = inPort();
  if (!out || !inp || idPending || xfer) return;
  $("idState").textContent = "identifying…";
  $("idState").className = "status warn";
  function h(ev) {
    const d = ev.data;
    if (d.length === 17 && d[0] === 0xF0 && d[1] === 0x7E && d[3] === 0x06 && d[4] === 0x02) {
      const isTracks = d[5] === 0x00 && d[6] === 0x20 && d[7] === 0x29 && d[9] === 0x64;
      const mode = !isTracks ? "not Circuit Tracks" : d[8] === 1 ? "firmware" : d[8] === 17 ? "bootloader" : "mode " + d[8];
      const build = (isTracks && d[8] === 1 && d[14] === 0x23 && d[15] === 0x78) ? "4486 (A36 USB Audio)" : (d[14] * 128 + d[15]);
      log("Identity: " + hex(d));
      devMode = mode;
      showMode();
      idDone(`${isTracks ? "Novation" : "Unknown"} · pid ${hex(d.slice(8, 10))} · ${mode} · build ${build}`, isTracks && mode === "bootloader" ? "ok" : "warn");
    }
  }
  idPending = { inp, out, h, t: setTimeout(() => idDone("no response", "bad"), 2000) };
  inp.addEventListener("midimessage", h);
  openPorts(inp, out)
    .then(() => { if (idPending && idPending.h === h) out.send([0xF0, 0x7E, 0x7F, 0x06, 0x01, 0xF7]); })
    .catch(e => idDone("could not open port: " + e.message, "bad"));
}

// ---------- Pull-protocol Web-MIDI Firmware Transfer (Novation Components protocol)
const STATUS = {
  0: "update started",
  1: "waiting for confirmation: PRESS PLAY on Circuit Tracks",
  16: "cancelled on device",
  17: "confirmation timed out",
  124: "FAILED (invalid layout)",
  125: "received (invalid layout)",
  126: "FAILED (CRC mismatch)",
  127: "SUCCESS",
};

$("btnSend").onclick = () => {
  const portName = $("outSel").selectedOptions[0].textContent;
  const v = $("ver").value;
  const targetLabel = v === "STOCK" ? "Official Stock 1.2.1 (build 4486)" : PATCHES[v].label;
  const targetSha = v === "STOCK" ? STOCK_SYX : PATCHES[v].syx_sha256;
  if (!confirm(`Will send:\n${targetLabel}\nSHA-256: ${targetSha.slice(0, 16)}…\n\nto port: ${portName}\n\nDo not disconnect Circuit Tracks until finished. Continue?`)) return;
  start();
};
$("btnAbort").onclick = () => finish("cancelled by user (device will discard incomplete update)", "warn");

function setUiLocked(locked) {
  $("btnAbort").disabled = !locked;
  $("file").disabled = locked;
  const dz = $("dropZone");
  if (dz && dz.classList) dz.classList.toggle("locked", locked);
  $("ver").disabled = locked;
  $("btnMidi").disabled = locked;
  $("anyMode").disabled = locked;
}

function start() {
  const out = outPort(), inp = inPort();
  if (!out || !inp || !packets || xfer) return;
  if (idPending) idDone("", "");
  xfer = { out, inp, next: 0, last: -1, timer: null };
  $("btnSend").disabled = true;
  setUiLocked(true);
  updateDownloadBtn();
  $("prog").value = 0;
  $("progText").textContent = `0 / ${packets.length} (0%)`;
  inp.addEventListener("midimessage", onMsg);
  const me = xfer;
  openPorts(inp, out).then(() => {
    if (xfer !== me) return;
    log(`Start: ${packets.length} messages → ${out.name}`);
    sendNext(); // INIT (0x71)
    if (packets[xfer.next] && packets[xfer.next][5] === 0x7C) sendNext(); // HEADER (0x7C)
    arm(25000);
  }).catch(e => finish("could not open port: " + e.message, "bad"));
}

function arm(ms) {
  clearTimeout(xfer.timer);
  xfer.timer = setTimeout(() => finish("timed out; transfer stopped", "bad"), ms);
}

function sendNext() {
  const p = packets[xfer.next++];
  xfer.out.send(p);
  const pct = Math.round(100 * xfer.next / packets.length);
  $("prog").value = pct;
  $("progText").textContent = `${xfer.next} / ${packets.length} (${pct}%)`;
  if (xfer.next <= 2 || xfer.next === packets.length) log(`→ ${hex(p.slice(0, 8))}… (${p.length} bytes)`);
  if (xfer.next === packets.length) {
    $("phase").textContent = "Transferred; waiting for device status report…";
    arm(30000);
  }
}

function onMsg(ev) {
  const d = ev.data;
  if (!xfer || d[0] !== 0xF0) return;
  for (let k = 0; k < 5; k++) if (d[k] !== NOV[k]) return;
  if (d[5] === 0x72) {
    let n = null;
    if (d.length === 10) n = d[6] + (d[7] << 7) + (d[8] << 14);
    else if (d.length === 15) { const s = d.slice(6, 14); if (s.every(x => x < 16)) n = nib(s); }
    if (n === null) return;
    if ((n > xfer.last || n === 0) && xfer.next < packets.length) {
      xfer.last = n;
      $("phase").textContent = "Transferring…";
      sendNext();
      if (xfer.next < packets.length) arm(10000);
    }
  } else if (d[5] === 0x73 && d.length === 10) {
    const c = d[6];
    log(`← status ${c}: ${STATUS[c] || "?"}`, c === 127 ? "ok" : (c >= 124 || c === 16 || c === 17) ? "bad" : "");
    if (c === 1) { $("phase").textContent = "PRESS PLAY on the Circuit Tracks to confirm"; arm(25000); }
    else if (c === 0) arm(25000);
    else if (c === 127) {
      finish("Update received successfully. Circuit Tracks will now reboot and install the firmware: please wait for it to finish starting up.", "ok");
      dropMidi("device is rebooting: once it starts up, click \"Allow MIDI Access\"");
    } else if (c === 125) arm(30000);
    else if (c === 16 || c === 17 || c === 124 || c === 126) finish("Device rejected the update; current firmware was not modified.", "bad");
  }
}

function finish(msg, cls) {
  if (!xfer) return;
  const { inp, out } = xfer;
  clearTimeout(xfer.timer);
  inp.removeEventListener("midimessage", onMsg);
  xfer = null;
  closePort(inp);
  closePort(out);
  $("phase").textContent = msg;
  $("phase").className = cls;
  log(msg, cls);
  setUiLocked(false);
  devMode = null;
  showMode();
}

$("outSel").onchange = $("inSel").onchange = () => {
  if (idPending) idDone("", "");
  devMode = null;
  $("idState").textContent = "";
  showMode();
  if (outPort() && inPort() && !xfer) identifyDevice();
};
if (!navigator.requestMIDIAccess) {
  $("midiState").textContent = "this browser does not support Web MIDI: please use Chrome or Edge";
  $("midiState").className = "status bad";
}
renderTargetPreview();
updateSend();
</script>
</body>
</html>
"""


def main() -> int:
    ap = argparse.ArgumentParser(description="Build & audit legal client-side patcher ct_uploader.html")
    ap.add_argument("--stock", type=Path, default=DEFAULT_STOCK, help="Official stock 4486 .bin or .syx")
    ap.add_argument("--bin", type=Path, default=None, help="Primary target mod .bin")
    ap.add_argument("--manifest", type=Path, default=None, help="Manifest JSON for metadata")
    ap.add_argument("--include-legacy", action="store_true", help="Include MONO2K & OberVave legacy patches")
    ap.add_argument("-o", "--out", type=Path, default=None, help="Write single HTML output path instead of syncing mirrors")
    ap.add_argument("--audit", type=Path, default=None, help="Audit an existing ct_uploader.html")
    ap.add_argument("--expect-bin", type=Path, default=None, help="Expected .bin to assert exact match during --audit")
    ap.add_argument("--expect-syx", type=Path, default=None, help="Expected .syx to assert exact match during --audit")
    ap.add_argument("--apply-html", nargs=2, metavar=("HTML", "OFFICIAL"), help="Apply embedded patch from HTML to OFFICIAL stock file")
    ap.add_argument("--version", default=None, help="Patch key inside HTML for --apply-html (defaults to first entry)")
    args = ap.parse_args()

    stock_img = load_stock_image(args.stock)

    if args.audit is not None:
        html = args.audit.read_text(encoding="utf-8")
        assert ct_fw.STOCK_4486["image_sha256"] in html, "STOCK_IMG missing"
        assert ct_fw.STOCK_4486["syx_sha256"] in html, "STOCK_SYX missing"
        patches = extract_patches_from_html(html)
        expect_bin = args.expect_bin.read_bytes() if args.expect_bin else None
        expect_syx = args.expect_syx.read_bytes() if args.expect_syx else None
        for idx_k, (key, entry) in enumerate(patches.items()):
            res = audit_patch(
                stock_img,
                entry,
                expect_bin=expect_bin if idx_k == 0 else None,
                expect_syx=expect_syx if idx_k == 0 else None,
            )
            print(
                f"  [{key}] ops={res['ops']} copy={res['copy_bytes']} fill={res['fill_bytes']} "
                f"add={res['add_bytes']} leaks8={res['leaks8']} unchanged_stock={res['unchanged_in_stock']} "
                f"unchanged_dsp={res['unchanged_in_reloc_dsp']} syx_sha256={res['syx_sha256']}"
            )
        print(f"AUDIT PASSED ({args.audit}: {len(patches)} patch(es))")
        return 0

    if args.apply_html is not None:
        html_path, official_path = Path(args.apply_html[0]), Path(args.apply_html[1])
        if not args.out:
            ap.error("--apply-html requires -o/--out OUTPUT.syx")
        stock_user = load_stock_image(official_path)
        patches = extract_patches_from_html(html_path.read_text(encoding="utf-8"))
        key = args.version or next(iter(patches))
        if key not in patches:
            raise KeyError(f"Unknown patch key {key!r}; available: {list(patches)}")
        entry = patches[key]
        res = audit_patch(stock_user, entry)
        patched_img, _ = apply_patch(stock_user, entry["ops"])
        syx_bytes = ct_fw.encode(patched_img)
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_bytes(syx_bytes)
        print(
            f"Applied [{key}] to {official_path} -> {args.out} "
            f"({len(syx_bytes)} B, syx_sha256={res['syx_sha256']})"
        )
        return 0

    bin_data = args.bin.read_bytes() if args.bin else None
    manifest = json.loads(args.manifest.read_text(encoding="utf-8")) if args.manifest else None
    out_paths = [args.out] if args.out else None

    html, audits = generate_uploader(
        stock_img,
        primary_bin_data=bin_data,
        manifest=manifest,
        include_legacy=args.include_legacy,
        out_paths=out_paths,
    )
    html_bytes = html.encode("utf-8")
    gz_len = len(gzip.compress(html_bytes, 9))
    dests = out_paths if out_paths else [p for p in SYNC_OUT_PATHS if p.parent.exists()]
    print(f"[+] Generated client-side patcher HTML ({len(html_bytes)} B raw, {gz_len} B gzip)")
    for key, res in audits.items():
        print(
            f"    [{key}] ops={res['ops']} copy={res['copy_bytes']} B, fill={res['fill_bytes']} B, "
            f"add={res['add_bytes']} B | leaks8={res['leaks8']} unchanged_stock={res['unchanged_in_stock']} "
            f"unchanged_dsp={res['unchanged_in_reloc_dsp']} | syx_sha256={res['syx_sha256']}"
        )
    for p in dests:
        print(f"    -> {p}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
