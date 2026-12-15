#!/usr/bin/env python3
"""Circuit Tracks 4486 — Custom Firmware Builder v5.0: Warps Parasites + 16-Pad LXR-02 Mod.

Synth 1: Native DSP56300 Mutable Instruments Warps (Parasites Firmware) + Post-Shaper ZDF Filter
         (8 selectable algorithms, 4-voice + Mono/Legato/Unison4, 64 presets, 10-source Audio Input Matrix).
Synth 2: Native DSP56300 Erica Synths LXR-02 (16 independent drum pads -> 6 pooled DSP voices, 85 kits,
         1:1 Note View <-> Sequencer mapping across all scales/roots + 6-microstep Ratchet View).
Master FX (Reverb, Delay, Sidechain, Filter), PCM Drums 1-4, and MIDI 1-2 untouched.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import ct_fw
import dual_drum
import icache
from thumb import b, b_w, bl, h

BASE = ct_fw.APP_BASE
INFO_OFF, INFO_LEN, MARK_OFF = 0x1C8, 0x26, 0x1E8
STOCK = ROOT / "stock/circuittracks-firmware-4486-STOCK.bin"
STOCK_SYX = ROOT / "stock/circuittracks-firmware-4486.syx"
ENGINE_BIN = ROOT / "port/build/dual_engine.bin"
BASE_CODE_ADDR = dual_drum.BASE_CODE_ADDR
ENGINE_BASE = dual_drum.ENGINE_BASE
MAX_FLASH_ADDR = 0x0807FE00

MANIFEST_PATH = ROOT / "build/dual_drum/manifest.json"
VERSION_TXT_PATH = ROOT / "tools/_version.txt"
VERSION_FILES = [
    (ROOT / "tools/dual_drum.py", r"Custom Firmware Mod v\d+\.\d+\.\d+", "Custom Firmware Mod v{ver}"),
    (ROOT / "tools/make_patch_uploader.py", r'return "v\d+\.\d+\.\d+"', 'return "v{ver}"'),
]

import re


def read_version() -> str:
    """Read current version from _version.txt (authoritative) or manifest.json (fallback)."""
    if VERSION_TXT_PATH.exists():
        try:
            return VERSION_TXT_PATH.read_text().strip()
        except OSError:
            pass
    if MANIFEST_PATH.exists():
        try:
            m = json.loads(MANIFEST_PATH.read_text())
            name = str(m.get("name", ""))
            mm = re.search(r"v(\d+)\.(\d+)\.(\d+)", name)
            if mm:
                return f"{mm.group(1)}.{mm.group(2)}.{mm.group(3)}"
        except (json.JSONDecodeError, OSError):
            pass
    return "5.2.8"


def bump_version() -> str:
    """Read current version, bump patch, write to _version.txt and other source files."""
    cur = read_version()
    major, minor, patch = (int(x) for x in cur.split("."))
    new = f"{major}.{minor}.{patch + 1}"
    ver_s = new  # templates already prefix with "v"
    print(f"[version] v{cur} -> v{ver_s}")
    VERSION_TXT_PATH.write_text(new + "\n")
    for path, pat, tmpl in VERSION_FILES:
        text = path.read_text()
        repl = tmpl.format(ver=ver_s)
        new_text, n = re.subn(pat, repl, text, count=1)
        if n != 1:
            raise RuntimeError(f"{path}: version pattern not matched ({n} replacements)")
        path.write_text(new_text)
    return ver_s


def load_stock(path: Path) -> bytes:
    """Load official stock 4486 .bin or .syx (with stock/*.syx fallback) and verify SHA-256."""
    target = path
    if not target.exists() and path == STOCK and STOCK_SYX.exists():
        target = STOCK_SYX
    raw = target.read_bytes()
    img = ct_fw.decode(raw)["image"] if raw[:1] == b"\xF0" else raw
    if ct_fw.sha256(img) != ct_fw.STOCK_4486["image_sha256"]:
        raise ValueError(f"{target}: unexpected stock firmware SHA-256 (expected official 1.2.1 build 4486)")
    return img


def build(stock: bytes, engine_blob: bytes):
    img = bytearray(stock)

    # 1. Version block marker: unique per code + engine + DSP + ext build so bootloader never skips install
    blk = bytes(img[INFO_OFF:INFO_OFF + INFO_LEN])
    assert blk[:6] == bytes.fromhex("010186110164") and blk[6:21] == b"GB1.1.5143.4486"
    code, labels = dual_drum.arm_code(BASE_CODE_ADDR)
    extra_dsp, _ = dual_drum.build_native_dsp_extra(dual_drum.DSP0_WORDS)

    # 2. ARM: Assemble hooks at 0x0805D000 and embed bare-metal C mailbox engine at 0x0805E000
    assert BASE_CODE_ADDR + len(code) <= ENGINE_BASE, (
        f"ARM hook code ({len(code)} B) overlaps ENGINE_BASE ({ENGINE_BASE:#x})"
    )
    assert ENGINE_BASE + len(engine_blob) <= MAX_FLASH_ADDR, (
        f"Engine binary ({len(engine_blob)} B) exceeds flash limit ({MAX_FLASH_ADDR:#x})"
    )

    end_offset = ENGINE_BASE - BASE + len(engine_blob)
    if len(img) < end_offset:
        img.extend(b"\xFF" * (end_offset - len(img)))

    code_off = BASE_CODE_ADDR - BASE
    eng_off = ENGINE_BASE - BASE
    img[code_off:code_off + len(code)] = code
    img[eng_off:eng_off + len(engine_blob)] = engine_blob

    while len(img) % 4 != 0:
        img.append(0xFF)

    # 3. DSP Core 0: Relocate Core 0 P-RAM with native Warps + LXR-02 + drum tap after dual_engine.bin
    dsp_info = dual_drum.patch_dsp_core0(img)
    while len(img) % 4 != 0:
        img.append(0xFF)
    icache_base = BASE + len(img)
    icache_labels, icache_code = dual_drum.install_reset_icache(img, icache_base)
    while len(img) % 4 != 0:
        img.append(0xFF)
    ext_base = BASE + len(img)
    ext_code, ext_labels = dual_drum.arm_code_ext(ext_base, labels)
    img.extend(ext_code)
    while len(img) % 4 != 0:
        img.append(0xFF)
    assert BASE + len(img) <= MAX_FLASH_ADDR, (
        f"Relocated DSP + Engine + I-Cache + Ext exceeds flash limit: {BASE + len(img):#x} > {MAX_FLASH_ADDR:#x}"
    )

    uniq_tag = ct_fw.sha256(code + engine_blob + bytes(w & 0xFF for w in extra_dsp) + ext_code + b"V527")[:4].upper().encode("ascii")
    marker = b"W" + uniq_tag
    img[MARK_OFF:MARK_OFF + len(marker)] = marker

    # 4. Patch ARM hook call sites + 6 Synth 2 1:1 scale/root bypass + v5.1 SD/Project/Telemetry hooks
    pad_guard_patches = [
        (dual_drum.MIX_PAD,         bytes.fromhex("70b50c46"),                   b_w(dual_drum.MIX_PAD, ext_labels["c_mix_pad"])),
        (dual_drum.SEQ_MUTE_CALL,   bytes.fromhex("eaf706ff"),                   bl(dual_drum.SEQ_MUTE_CALL, ext_labels["c_seq_mute_chk"])),
        (dual_drum.PAD_ENTRY,       bytes.fromhex("70b50646"),                   b_w(dual_drum.PAD_ENTRY, labels["c_pad"])),
        (dual_drum.PADUP_ENTRY,     bytes.fromhex("38b50446"),                   b_w(dual_drum.PADUP_ENTRY, labels["c_padup"])),
        (dual_drum.BTN_PRESS_ENTRY, bytes.fromhex("38b50446"),                   b_w(dual_drum.BTN_PRESS_ENTRY, ext_labels["c_btn_save"])),
        (dual_drum.STORAGE_SW_SITE, bytes.fromhex("28780a28"),                   b_w(dual_drum.STORAGE_SW_SITE, ext_labels["c_storage_ext"])),
        (dual_drum.PACK_START_DEL,  bl(dual_drum.PACK_START_DEL, dual_drum.PACK_DEL_FN), bl(dual_drum.PACK_START_DEL, ext_labels["c_pack_write_start"])),
        (dual_drum.PACK_ITEM_DEL,   bl(dual_drum.PACK_ITEM_DEL, dual_drum.PACK_DEL_FN),  bl(dual_drum.PACK_ITEM_DEL, ext_labels["c_pack_item_del"])),
        (dual_drum.PACK_END_CALL,   bl(dual_drum.PACK_END_CALL, dual_drum.PACK_END_FN),  bl(dual_drum.PACK_END_CALL, ext_labels["c_pack_write_end"])),
        (dual_drum.PROJ_SAVE_CALL,  bytes.fromhex("fff7edfb"),                   bl(dual_drum.PROJ_SAVE_CALL, ext_labels["c_proj_save"])),
        (dual_drum.PROJ_LOAD_END,   bytes.fromhex("bde8f18f"),                   b_w(dual_drum.PROJ_LOAD_END, ext_labels["c_proj_load"])),
        (dual_drum.PROJ_NEW_END,    bytes.fromhex("faf701ba"),                   b_w(dual_drum.PROJ_NEW_END, ext_labels["c_proj_new"])),
        (dual_drum.SYSEX_RX_ENTRY,  bytes.fromhex("2de9f041"),                   b_w(dual_drum.SYSEX_RX_ENTRY, ext_labels["c_sysex_rx"])),
        (dual_drum.MIDI_CC_ENTRY,   bytes.fromhex("207d8107"),                   b_w(dual_drum.MIDI_CC_ENTRY, labels["c_midi_cc"])),
        (dual_drum.POST_CALL,       bl(dual_drum.POST_CALL, dual_drum.POST),     bl(dual_drum.POST_CALL, labels["c_thin"])),
        (dual_drum.PORT_VT + 8,     (dual_drum.PORT_SEND | 1).to_bytes(4, "little"), (labels["c_thtx"] | 1).to_bytes(4, "little")),
        (dual_drum.THRU_BTN_TOGGLE, bytes.fromhex("e0680221"),                   h(0x4620) + bl(dual_drum.THRU_BTN_TOGGLE + 2, labels["c_thbtn"]) + b(dual_drum.THRU_BTN_TOGGLE + 6, dual_drum.THRU_BTN_COMMIT)),
        (dual_drum.THRU_LED_CODE,   bytes.fromhex("c1f30040"),                   bl(dual_drum.THRU_LED_CODE, labels["c_thled"]) + h(0xBF00) * 8),
        (dual_drum.SAVE_M1,         bytes.fromhex("c2f31201"),                   bl(dual_drum.SAVE_M1, labels["c_m1"])),
        (dual_drum.SAVE_M2,         bytes.fromhex("c2f31202"),                   bl(dual_drum.SAVE_M2, labels["c_m2"])),
        (dual_drum.CC27_SITE,       dual_drum.CC27_OLD,                          dual_drum.CC27_NEW),
        (dual_drum.SEQ_MICRO_HOOK,  bytes.fromhex("a7799f4208bf1143"),           b_w(dual_drum.SEQ_MICRO_HOOK, labels["c_s2_micro_chk"]) + h(0xBF00) * 2),
        # Synth 2 (LXR-02) 1:1 Sequencer Scale & Root Bypass Patches
        (dual_drum.S2_QUANT_ON,     bytes.fromhex("0ef067f9"),                   bl(dual_drum.S2_QUANT_ON,    labels["c_s2_quant_on"])),
        (dual_drum.S2_QUANT_OFF,    bytes.fromhex("0ef00bf9"),                   bl(dual_drum.S2_QUANT_OFF,   labels["c_s2_quant_off"])),
        (dual_drum.S2_NOROOT_ON,    bytes.fromhex("f0680178"),                   bl(dual_drum.S2_NOROOT_ON,   labels["c_s2_noroot_on"])),
        (dual_drum.S2_NOROOT_OFF,   bytes.fromhex("e8680178"),                   bl(dual_drum.S2_NOROOT_OFF,  labels["c_s2_noroot_off"])),
        (dual_drum.S2_NOROOT_MON,   bytes.fromhex("f1680878"),                   bl(dual_drum.S2_NOROOT_MON,  labels["c_s2_noroot_mon"])),
        (dual_drum.S2_NOROOT_MOFF,  bytes.fromhex("e9680878"),                   bl(dual_drum.S2_NOROOT_MOFF, labels["c_s2_noroot_moff"])),
        # v5.2.123: octave-ladder brightness hook for converter loop 1's palette load
        (dual_drum.LED_LOOP1_HOOK,  bytes.fromhex("52f82080"),                   b_w(dual_drum.LED_LOOP1_HOOK, ext_labels["c_led_loop1"])),
        # FX Page One-Pad Master Performance FX (pads 25..31)
        (dual_drum.FX_VT_PAD,       bytes.fromhex("c1560408"),                   (ext_labels["c_fx_pad_press"] | 1).to_bytes(4, "little")),
        (dual_drum.FX_VT_PAD_REL,   bytes.fromhex("9b750408"),                   (ext_labels["c_fx_pad_rel"] | 1).to_bytes(4, "little")),
        (dual_drum.FX_VT_LEDS,      bytes.fromhex("23570408"),                   (ext_labels["c_fx_leds"] | 1).to_bytes(4, "little")),
    ]
    for site, expected, repl in pad_guard_patches:
        off = site - BASE
        actual = bytes(img[off:off + len(expected)])
        assert actual == expected, f"Unexpected stock bytes at {site:#x}: {actual.hex()} != {expected.hex()}"
        img[off:off + len(repl)] = repl

    patches = [
        (dual_drum.DSP_NOTE_ENTRY,    b_w(dual_drum.DSP_NOTE_ENTRY,    labels["c_dsp_note"])),
        (dual_drum.DSP_NOTEOFF_ENTRY, b_w(dual_drum.DSP_NOTEOFF_ENTRY, labels["c_dsp_note_off"])),
        (dual_drum.DSP_PRESET_ENTRY,  b_w(dual_drum.DSP_PRESET_ENTRY,  labels["c_preset_load"])),
        (dual_drum.BTN_DOWN,          b_w(dual_drum.BTN_DOWN,          labels["c_octdn"])),
        (dual_drum.BTN_UP,            b_w(dual_drum.BTN_UP,            labels["c_octup"])),
        (dual_drum.BTN_RELEASE,       b_w(dual_drum.BTN_RELEASE,       labels["c_btn_rel"])),
        (dual_drum.KNOB_ENTRY,        b_w(dual_drum.KNOB_ENTRY,        labels["c_knob"])),
        (dual_drum.BULK_ENTER,        b_w(dual_drum.BULK_ENTER,        labels["c_bulk_enter"])),
        (dual_drum.BULK_LEAVE,        b_w(dual_drum.BULK_LEAVE,        labels["c_bulk_leave"])),
        (dual_drum.DSP_BOOT1_CALL,    bl(dual_drum.DSP_BOOT1_CALL,     labels["c_dsp_boot1"])),
        (dual_drum.DSP_BOOT0_CALL,    bl(dual_drum.DSP_BOOT0_CALL,     labels["c_dsp_boot0"])),
        (dual_drum.SVC_HOOK,          b_w(dual_drum.SVC_HOOK,          labels["c_audio_svc"])),
        (dual_drum.LED_CONV_HOOK,     b_w(dual_drum.LED_CONV_HOOK,     labels["c_led_conv"])),
        (dual_drum.PRESET_PAD_ENTRY,  bl(dual_drum.PRESET_PAD_ENTRY,   ext_labels["c_preset_pad"])),
    ]
    for site, enc in patches:
        img[site - BASE:site - BASE + 4] = enc

    for call_site in dual_drum.LED_CALLS:
        img[call_site - BASE:call_site - BASE + 4] = bl(call_site, ext_labels["c_led_wrap"])

    for gsite in dual_drum.MIX_GETTER_SITES:
        goff = gsite - BASE
        actual_g = bytes(img[goff:goff + 4])
        exp_g = bl(gsite, dual_drum.GETTER)
        assert actual_g == exp_g, f"Unexpected GETTER call at {gsite:#x}: {actual_g.hex()} != {exp_g.hex()}"
        img[goff:goff + 4] = bl(gsite, ext_labels["c_mix_getter"])

    # 5. Synth Preset View & Paginator patches (96-slot grids with native pack storage)
    preset_view_patches = [
        (dual_drum.SP_VT_LEDS,    bytes.fromhex("93750408"), (ext_labels["c_preset_leds"] | 1).to_bytes(4, "little")),
        (dual_drum.SP_PRESS_BIT1, b"\x3e\xd5",               b"\x00\xbf"),
        (dual_drum.SP_PRESS_SAME, b"\x0f\xd0",               b"\x00\xbf"),
        (dual_drum.SP_PG_LED_B1,  b"\x33\xd5",               b"\x00\xbf"),
        (dual_drum.SP_PG_DN_TBB,  bytes.fromhex("08080502"), bytes.fromhex("08050202")),
        (dual_drum.SP_PG_MAX,     b"\x03\x29",               b"\x04\x29"),  # v5.2.43: pages 0-4 (was 0-2)
        (dual_drum.SP_PG_DN_B1,   b"\x04\xd5",               b"\x00\xbf"),
        (dual_drum.SP_PG_UP_B1,   b"\x04\xd5",               b"\x00\xbf"),
    ]
    for site, expected, repl in preset_view_patches:
        off = site - BASE
        actual = bytes(img[off:off + len(expected)])
        assert actual == expected, f"Unexpected stock bytes at {site:#x}: {actual.hex()} != {expected.hex()}"
        img[off:off + len(repl)] = repl

    report = {
        "marker": marker.decode(),
        "synth1_engine": "Native DSP56300 Mutable Instruments Warps (Parasites Firmware: 8 algos + post-shaper ZDF LP/BP/HP/Ladder24, 64 presets, 10-source Audio Input Matrix, 4-voice + Mono/Legato/Unison4, full CC)",
        "synth2_engine": "Native DSP56300 Erica Synths LXR-02 (16 independent pads -> 6 pooled DSP voices, 85 sanitized kits, 1:1 grid across all scales/roots + 6-microstep ratchets + full CC/NRPN)",
        "midi_routing": "Circuit Hacks 4-Mode MIDI Thru (Thru/Out2/Merge/Filter) + Ch16 CC27 crash fix",
        "dsp_patches": {
            "DSP_TABLE_0": hex(dsp_info["dsp0_flash_addr"]),
            "P:01FE": f"jsr >${dsp_info['dual_pre_entry']:04X} (pre-drums unity scalar + m1/m2 setup)",
            "P:20A4": f"jsr >${dsp_info['warps_drum_tap']:04X} (single dry Drum 1..4 tap -> X:$3680)",
            "P:020C": f"jsr >${dsp_info['dual_dsp_entry']:04X} ; jmp >$022C (lxr_entry -> Y:$0880, warps_entry -> Y:$0840)",
            "P:0276": f"jsr >${dsp_info['perf_fx_entry']:04X} (Master Performance FX -> P:$21C4 limiter)",
            "warps_words": dsp_info["warps_words"],
            "lxr_words": dsp_info["lxr_words"],
            "perf_fx_words": dsp_info["perf_fx_words"],
            "total_dsp0_words": dsp_info["total_words"],
        },
        "arm_patches": {
            **{k: hex(v) for k, v in labels.items()},
            **{k: hex(v) for k, v in icache_labels.items()},
            **{k: hex(v) for k, v in ext_labels.items()},
        },
        "icache_site": hex(icache.SITE),
        "icache_stub_addr": hex(icache_labels["c_icon"]),
        "icache_stub_size": len(icache_code),
        "ext_hook_base_addr": hex(ext_base),
        "ext_hook_code_size": len(ext_code),
        "base_code_addr": hex(BASE_CODE_ADDR),
        "hook_code_size": len(code),
        "engine_base_addr": hex(ENGINE_BASE),
        "engine_code_size": len(engine_blob),
        "flash_end_addr": hex(BASE + len(img)),
    }

    return bytes(img), report


def main():
    ap = argparse.ArgumentParser(description="Build Circuit Tracks Warps Parasites + 16-Pad LXR-02 Firmware Mod v5.2.9")
    ap.add_argument("--stock", type=Path, default=STOCK, help="Path to stock firmware binary")
    ap.add_argument("--engine", type=Path, default=ENGINE_BIN, help="Path to compiled dual_engine.bin")
    ap.add_argument("-o", "--outdir", type=Path, default=ROOT / "build/dual_drum", help="Output directory")
    ap.add_argument("--skip-uploader", action="store_true", help="Skip regenerating client-side patcher ct_uploader.html")
    args = ap.parse_args()

    bump_version()

    stock_data = load_stock(args.stock)
    engine_data = args.engine.read_bytes()
    print(f"[*] Loaded stock firmware ({len(stock_data)} bytes, sha256: {ct_fw.sha256(stock_data)})")
    print(f"[*] Loaded dual_engine.bin ({len(engine_data)} bytes, sha256: {ct_fw.sha256(engine_data)})")

    img, report = build(stock_data, engine_data)
    syx = ct_fw.encode(img)
    info = ct_fw.decode(syx)
    assert info["image"] == img, "Roundtrip verification failed!"

    args.outdir.mkdir(parents=True, exist_ok=True)
    bin_file = args.outdir / "circuittracks-4486-dual-drum.bin"
    syx_file = args.outdir / "circuittracks-4486-dual-drum.syx"
    manifest_file = args.outdir / "manifest.json"

    bin_file.write_bytes(img)
    syx_file.write_bytes(syx)

    ver_name = f"v{(ROOT / 'tools/_version.txt').read_text().strip()}"
    manifest = {
        "name": f"Circuit Tracks Native DSP56300 Mod {ver_name} (LED Color Diagnostic)",
        "base_version": "1.2.1 build 4486",
        "image_sha256": ct_fw.sha256(img),
        "syx_sha256": ct_fw.sha256(syx),
        "crc32": hex(info["crc"]),
        "image_size": hex(len(img)),
        "report": report,
    }
    manifest_file.write_text(json.dumps(manifest, indent=2))

    print(f"[+] Successfully built custom firmware mod:")
    print(f"    Binary: {bin_file} ({len(img)} bytes, end={report['flash_end_addr']})")
    print(f"    SysEx:  {syx_file} ({len(syx)} bytes, SHA-256: {manifest['syx_sha256']})")
    print(f"    CRC32:  {manifest['crc32']}")
    print(f"    ARM Hooks: {report['hook_code_size']} bytes at {report['base_code_addr']}")
    print(f"    C Engine:  {report['engine_code_size']} bytes at {report['engine_base_addr']}")

    if not args.skip_uploader and (ROOT / "tools/make_patch_uploader.py").exists():
        import make_patch_uploader
        _, up_audits = make_patch_uploader.generate_uploader(
            stock_data,
            primary_bin_data=img,
            manifest=manifest,
        )
        for uk, ures in up_audits.items():
            print(
                f"    Uploader [{uk}]: copy={ures['copy_bytes']} B, fill={ures['fill_bytes']} B, "
                f"add={ures['add_bytes']} B, leaks8={ures['leaks8']}"
            )


if __name__ == "__main__":
    main()
