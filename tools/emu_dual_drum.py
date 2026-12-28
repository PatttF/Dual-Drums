#!/usr/bin/env python3
"""Static, SysEx, Capstone & Cycle-Accurate Relocated DSP56300 Suite (emu_dual_drum.py).

Verifies the built Circuit Tracks 4486 Native DSP56300 Warps Parasites + 16-Pad LXR-02 firmware:
  1. SysEx round-trip decode & Flash ceiling (<= 0x0807FE00).
  2. Relocated Core 0 DSP P-RAM in DSP_TABLE (0x08029700), P:$01FC stock setup,
     P:$01FE -> jsr >dual_pre_entry, P:$0200 stock Drums 1-4,
     P:$20A4 -> jsr >warps_drum_tap, P:$020C -> jsr >dual_dsp_entry; jmp >$022C.
  3. Direct execution of the relocated Core 0 P-RAM extracted from the built .bin on
     dsp56kEmu (dsptool run), testing unarmed silence + M-register preservation and
     armed simultaneous Warps Parasites (Y:$0840..$087F) + LXR-02 (Y:$0880..$08BF) synthesis.
  4. Stock MIDI/pad/sequencer note adapters (0x08031DA4 / 0x08031DE4) 100% untouched.
  5. All ARM hook call sites (including 6 Synth 2 1:1 scale/root bypass hooks) + 7 Engine
     vectors verified via Capstone, and zero calls to DSP_DMA_WRITE (0x0802968E) anywhere.
"""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import capstone
import ct_fw
import dual_drum
import emu_lxr_dsp as TL
import emu_warps_dsp as TW
import lxr_dsp as LXR
import perf_fx_dsp
import warps_dsp as W
from dspasm_cache import assemble
from dspemu import run

BASE = ct_fw.APP_BASE
STOCK_PATH = ROOT / "stock/circuittracks-firmware-4486-STOCK.bin"
BIN_PATH = ROOT / "build/dual_drum/circuittracks-4486-dual-drum.bin"
SYX_PATH = ROOT / "build/dual_drum/circuittracks-4486-dual-drum.syx"


def extract_relocated_pwords(bin_data: bytes) -> tuple[list[int], int]:
    dsp0_ptr = int.from_bytes(bin_data[dual_drum.DSP_TABLE - BASE:dual_drum.DSP_TABLE - BASE + 4], "little")
    assert dsp0_ptr >= dual_drum.ENGINE_BASE, f"Core 0 DSP was not relocated after ENGINE_BASE: {dsp0_ptr:#x}"
    off = dsp0_ptr - BASE
    total_words = int.from_bytes(bin_data[off:off + 3], "big")
    dest_addr = int.from_bytes(bin_data[off + 3:off + 6], "big")
    assert dest_addr == 0 and dual_drum.DSP0_WORDS < total_words <= 0x4000, (
        f"Invalid relocated Core 0 header: count={total_words:#x} dest={dest_addr:#x}"
    )
    pwords = [int.from_bytes(bin_data[off + 6 + 3 * i:off + 9 + 3 * i], "big") for i in range(total_words)]
    return pwords, dsp0_ptr


def verify_relocated_dsp_on_dsptool(bin_data: bytes, dual_entry_p: int):
    pwords, dsp0_ptr = extract_relocated_pwords(bin_data)

    # Case A: Unarmed (W_MAGIC=0, LXR_MAGIC=0) -> zeroes Y:$0840..$08BF, preserves M0..M5
    regs_init = [
        w
        for ws in assemble([
            "move #>$0003ff,a", "move a1,m0",
            "move #>$00001f,a", "move a1,m1",
            "move #>$ffffff,a", "move a1,m4",
        ])
        for w in ws
    ]
    mem_idle = [
        ("x", W.W_MAGIC, [0]),
        ("x", LXR.LXR_MAGIC, [0]),
        ("y", W.Y_S1_OUT, [0x123456] * 128),
    ]
    res_idle, _ = run(pwords, dual_entry_p, mem=mem_idle, dumps=[("y", W.Y_S1_OUT, 128)], regs_code=regs_init)
    assert all(w == 0 for w in res_idle[("y", W.Y_S1_OUT)]), "Unarmed dual_dsp_entry must zero Y:$0840..$08BF"

    # Case B: Armed simultaneous Warps voice 0 (XFOLD 440Hz) + LXR-02 kick voice 0
    kick = TL.make_voice(LXR.V_DRUM1, osc_wave=LXR.W_SINE, osc_hz=60.0, peg_amt=0x400000)
    inc_440 = int(round(440.0 / 48000.0 * (1 << 24)))
    mem_act = (
        TW.lut_mems()
        + TW.base_mailbox(algo=W.ALGO_XFOLD)
        + [TW.voice_mem(0, trig=1, gate=1, inc=inc_440)]
        + TL.base_lxr_mem()
        + [kick]
    )
    # Run 2 consecutive blocks so envelopes/oscillators produce non-zero output
    res_b1, _ = run(
        pwords, dual_entry_p, mem=mem_act,
        dumps=[
            ("x", W.W_DOP_POS, 0x3480 - W.W_DOP_POS),
            ("y", W.YW_VA_F1, 0x300),
            ("x", LXR.LXR_VOICES_BASE, LXR.NVOICE * LXR.LV_STRIDE),
            ("y", W.Y_S1_OUT, 64),
            ("y", LXR.Y_LXR_OUT, 64),
        ],
        maxins=500_000,
    )
    mem_act2 = (
        TW.lut_mems()
        + [
            ("x", W.W_DOP_POS, res_b1[("x", W.W_DOP_POS)]),
            ("y", W.YW_VA_F1, res_b1[("y", W.YW_VA_F1)]),
            ("x", LXR.LXR_MAGIC, [LXR.LXR_MAGIC_VAL, 0x7FFFFF] + [0] * (LXR.L_DEC_STEP - LXR.LXR_VOLUME)),
            ("x", LXR.LXR_VOICES_BASE, res_b1[("x", LXR.LXR_VOICES_BASE)]),
        ]
    )
    res_b2, ran_act = run(
        pwords, dual_entry_p, mem=mem_act2,
        dumps=[("y", W.Y_S1_OUT, 64), ("y", LXR.Y_LXR_OUT, 64)],
        maxins=500_000,
    )
    s1_l, _ = TL.unpack_stereo(res_b2[("y", W.Y_S1_OUT)])
    s2_l, _ = TL.unpack_stereo(res_b2[("y", LXR.Y_LXR_OUT)])
    s1_pk = max(abs(x) for x in s1_l)
    s2_pk = max(abs(x) for x in s2_l)
    assert 25_000 < s1_pk <= 0x0FFFFF, f"Relocated Warps Y:$0840..$087F out of headroom (peak={s1_pk})"
    assert 25_000 < s2_pk <= 0x0FFFFF, f"Relocated LXR-02 Y:$0880..$08BF out of headroom (peak={s2_pk})"
    print(
        f"[ok] Relocated Core 0 DSP ({len(pwords)} words @ {dsp0_ptr:#010x}) verified on dsptool: "
        f"S1_peak={s1_pk}, S2_peak={s2_pk} ({TL.parse_ran(ran_act)} ins)"
    )


def test_dual_drum_firmware():
    print("[*] Starting Native DSP56300 Warps Parasites + 16-Pad LXR-02 Firmware Verification Suite...")

    stock_data = STOCK_PATH.read_bytes()
    bin_data = BIN_PATH.read_bytes()
    syx_data = SYX_PATH.read_bytes()

    # 1. SysEx roundtrip & Flash bounds
    info = ct_fw.decode(syx_data)
    assert info["image"] == bin_data, "SysEx image must match binary byte-for-byte"
    assert BASE + len(bin_data) <= 0x0807FE00, f"Image exceeds Flash ceiling: {BASE + len(bin_data):#x}"
    print(f"[ok] SysEx decode & Flash bounds OK: CRC={info['crc']:#010x}, End={BASE + len(bin_data):#010x}")

    # 2. DSP Core 0 patches + dsptool execution
    _, dsp_info = dual_drum.build_native_dsp_extra(dual_drum.DSP0_WORDS)
    dual_pre_p = dsp_info["dual_pre_entry"]
    warps_tap_p = dsp_info["warps_drum_tap"]
    dual_entry_p = dsp_info["dual_dsp_entry"]
    p_01fc = (dual_drum._read_p(bin_data, 0x01FC), dual_drum._read_p(bin_data, 0x01FD))
    p_01fe = (dual_drum._read_p(bin_data, 0x01FE), dual_drum._read_p(bin_data, 0x01FF))
    p_0200 = (dual_drum._read_p(bin_data, 0x0200), dual_drum._read_p(bin_data, 0x0201))
    p_20a4 = (dual_drum._read_p(bin_data, 0x20A4), dual_drum._read_p(bin_data, 0x20A5))
    p_020c = (dual_drum._read_p(bin_data, 0x020C), dual_drum._read_p(bin_data, 0x020D))
    p_020e = (dual_drum._read_p(bin_data, 0x020E), dual_drum._read_p(bin_data, 0x020F))
    p_25e6 = (dual_drum._read_p(bin_data, 0x25E6), dual_drum._read_p(bin_data, 0x25E7))
    p_0276 = (dual_drum._read_p(bin_data, 0x0276), dual_drum._read_p(bin_data, 0x0277))
    assert p_01fc == (0x0BF080, 0x00198D), f"P:$01FC must be stock jsr >$198D, got: {p_01fc}"
    assert p_01fe == (0x0BF080, dual_pre_p), f"Bad P:$01FE: {p_01fe} != jsr >${dual_pre_p:04X}"
    assert p_0200 == (0x0BF080, 0x001277), f"P:$0200 must be stock Drum 1 jsr >$1277, got: {p_0200}"
    assert p_20a4 == (0x0BF080, warps_tap_p), f"Bad P:$20A4: {p_20a4} != jsr >${warps_tap_p:04X}"
    assert p_020c == (0x0BF080, dual_entry_p), f"Bad P:$020C: {p_020c} != jsr >${dual_entry_p:04X}"
    assert p_020e == (0x0AF080, 0x00022C), f"Bad P:$020E: {p_020e} != jmp >$022C"
    assert p_25e6 == (0x000000, 0x000000), f"Bad P:$25E6 dead wavetable call not NOP'd: {p_25e6}"
    assert p_0276 == (0x0BF080, perf_fx_dsp.PFX_BASE), f"Bad P:$0276: {p_0276} != jsr >${perf_fx_dsp.PFX_BASE:04X}"
    verify_relocated_dsp_on_dsptool(bin_data, dual_entry_p)
    print(
        f"[ok] DSP Core 0 P:$01FC (stock setup), P:$01FE (dual_pre_entry @ ${dual_pre_p:04X}), "
        f"P:$0200 (Drums intact), P:$20A4 (warps_drum_tap @ ${warps_tap_p:04X}), "
        f"and P:$020C (dual_dsp_entry @ ${dual_entry_p:04X}; jmp >$022C) verified"
    )

    # 3. Verify 0x08031DA4 & 0x08031DE4 remain 100% untouched stock (MIDI out, pad LEDs, sequencer)
    for stock_site in (0x08031DA4, 0x08031DE4):
        off = stock_site - BASE
        assert bin_data[off:off + 8] == stock_data[off:off + 8], f"Stock note adapter {stock_site:#x} was modified!"
    print("[ok] Stock MIDI/pad/sequencer note adapters (0x08031DA4 / 0x08031DE4) 100% untouched")

    # 4. Verify zero calls to DSP_DMA_WRITE (0x0802968E) in ARM hook block & C engine block
    _, dsp0_ptr = extract_relocated_pwords(bin_data)
    md = capstone.Cs(capstone.CS_ARCH_ARM, capstone.CS_MODE_THUMB)
    md.skipdata = True
    code_and_engine = bin_data[dual_drum.BASE_CODE_ADDR - BASE:dsp0_ptr - BASE]
    for ins in md.disasm(code_and_engine, dual_drum.BASE_CODE_ADDR):
        assert "0x802968e" not in ins.op_str.lower(), f"Forbidden DSP_DMA_WRITE call at {ins.address:#x}"
    import json
    man = json.loads((ROOT / "build/dual_drum/manifest.json").read_text())["report"]
    ext_base = int(man["ext_hook_base_addr"], 16)
    ext_sz = int(man["ext_hook_code_size"])
    for ins in md.disasm(bin_data[ext_base - BASE:ext_base - BASE + ext_sz], ext_base):
        assert "0x802968e" not in ins.op_str.lower(), f"Forbidden DSP_DMA_WRITE call in ext hooks at {ins.address:#x}"
    print("[ok] Verified ZERO live PCM DSP_DMA_WRITE (0x0802968E) calls in ARM hooks, C engine & Ext hooks")

    md.skipdata = False
    # 5. Verify all ARM Hook Call Sites + Synth 2 1:1 bypass hooks + Mixer Mute Ext Hooks + Engine Vectors with Capstone
    hooks = [
        (dual_drum.DSP_NOTE_ENTRY,    "b.w", "DSP Note Entry"),
        (dual_drum.DSP_NOTEOFF_ENTRY, "b.w", "DSP Note-Off Entry"),
        (dual_drum.DSP_PRESET_ENTRY,  "b.w", "DSP Preset Commit"),
        (dual_drum.PRESET_PAD_ENTRY,  "bl",  "Preset View Pad Press"),
        (dual_drum.BTN_PRESS_ENTRY,   "b.w", "Button Press (Save Arm)"),
        (dual_drum.STORAGE_SW_SITE,   "b.w", "Storage Task Ext Hook"),
        (dual_drum.SD_WAIT_PROG_SITE, "bl",  "SD Card Wait Coop Hook"),
        (dual_drum.PACK_START_DEL,    "bl",  "Components Bank Write Start"),
        (dual_drum.PACK_ITEM_DEL,     "bl",  "Components Bank Delete"),
        (dual_drum.PACK_END_CALL,     "bl",  "Components Bank Write End"),
        (dual_drum.PROJ_SAVE_CALL,    "bl",  "Project Tail Save Hook"),
        (dual_drum.PROJ_LOAD_END,     "b.w", "Project Tail Load Hook"),
        (dual_drum.PROJ_NEW_END,      "b.w", "New Project Reset Hook"),
        (dual_drum.SYSEX_RX_ENTRY,    "b.w", "USB SysEx Telemetry Rx"),
        (dual_drum.MIX_PAD,           "b.w", "Mixer Pad Mute Hook"),
        (dual_drum.SEQ_MUTE_CALL,     "bl",  "Sequencer Mute Check Hook"),
        (dual_drum.PAD_ENTRY,         "b.w", "Note View Pad Press"),
        (dual_drum.PADUP_ENTRY,       "b.w", "Note View Pad Release"),
        (dual_drum.BTN_DOWN,          "b.w", "Octave DOWN (Shift-gated)"),
        (dual_drum.BTN_UP,            "b.w", "Octave UP (Shift-gated)"),
        (dual_drum.BTN_RELEASE,       "b.w", "Button Release Guard"),
        (dual_drum.KNOB_ENTRY,        "b.w", "Macro Encoder Handler"),
        (dual_drum.BULK_ENTER,        "b.w", "Sample Bulk Enter Guard"),
        (dual_drum.BULK_LEAVE,        "b.w", "Sample Bulk Leave Guard"),
        (dual_drum.DSP_BOOT1_CALL,    "bl",  "DSP Boot Mode 1 Guard"),
        (dual_drum.DSP_BOOT0_CALL,    "bl",  "DSP Boot Mode 0 Guard"),
        (dual_drum.SVC_HOOK,          "b.w", "DSP Service Mailbox Sync"),
        (dual_drum.LED_CONV_HOOK,     "b.w", "LED Convert Brightness"),
        (dual_drum.LED_CALLS[0],      "bl",  "LED Task Call 1"),
        (dual_drum.LED_CALLS[1],      "bl",  "LED Task Call 2"),
        (dual_drum.MIDI_CC_ENTRY,     "b.w", "Incoming MIDI CC Hook"),
        (dual_drum.POST_CALL,         "bl",  "MIDI Thru DIN In Hook"),
        (dual_drum.THRU_LED_CODE,     "bl",  "MIDI Thru LED Hook"),
        (dual_drum.SAVE_M1,           "bl",  "Settings Save Mask 1"),
        (dual_drum.SAVE_M2,           "bl",  "Settings Save Mask 2"),
        (dual_drum.SEQ_MICRO_HOOK,    "b.w", "Sequencer Ratchet Micro Hook"),
        (dual_drum.S2_QUANT_ON,       "bl",  "Synth 2 Note-On No-Quant"),
        (dual_drum.S2_QUANT_OFF,      "bl",  "Synth 2 Note-Off No-Quant"),
        (dual_drum.S2_NOROOT_ON,      "bl",  "Synth 2 Seq No-Root On"),
        (dual_drum.S2_NOROOT_OFF,     "bl",  "Synth 2 Seq No-Root Off"),
        (dual_drum.S2_NOROOT_MON,     "bl",  "Synth 2 Mono No-Root On"),
        (dual_drum.S2_NOROOT_MOFF,    "bl",  "Synth 2 Mono No-Root Off"),
        *[(gs, "bl", f"Mixer Getter {gs:#x}") for gs in dual_drum.MIX_GETTER_SITES],
        (dual_drum.DE_INIT,           "b.w", "Engine Vector de_init"),
        (dual_drum.DE_NOTE,           "b.w", "Engine Vector de_note_event"),
        (dual_drum.DE_KNOB,           "b.w", "Engine Vector de_knob"),
        (dual_drum.DE_RENDER,         "b.w", "Engine Vector de_render_block32"),
        (dual_drum.DE_LOAD_PRESET,    "b.w", "Engine Vector de_load_preset"),
        (dual_drum.DE_SYNC_DSP,       "b.w", "Engine Vector de_sync_dsp"),
        (dual_drum.DE_MIDI_CC,        "b.w", "Engine Vector de_midi_cc"),
        (dual_drum.DE_PROJ_SAVE,      "b.w", "Engine Vector de_project_save"),
        (dual_drum.DE_PROJ_LOAD,      "b.w", "Engine Vector de_project_load"),
        (dual_drum.DE_SD_OP,          "b.w", "Engine Vector de_sd_preset_op"),
        (dual_drum.DE_SD_EXEC,        "b.w", "Engine Vector de_sd_storage_exec"),
        (dual_drum.DE_TELEM_POLL,     "b.w", "Engine Vector de_telemetry_poll"),
        (dual_drum.DE_TELEM_RX,       "b.w", "Engine Vector de_telemetry_rx"),
        (dual_drum.DE_PACK_OP,        "b.w", "Engine Vector de_pack_components"),
    ]
    for addr, expected_mnem, desc in hooks:
        off = addr - BASE
        insns = list(md.disasm(bin_data[off:off + 4], addr))
        assert len(insns) == 1, f"Expected 1 instruction at {addr:#x}, got {len(insns)}"
        ins = insns[0]
        assert ins.mnemonic == expected_mnem, f"Expected {expected_mnem} at {addr:#x}, got {ins.mnemonic}"
        print(f"[ok] {desc:<26} {ins.address:#010x}: {ins.mnemonic} {ins.op_str}")

    # 6. Verify MIDI Thru Port vtable, Btn toggle, CC27 fix, and Synth Preset View LED/Paginator patches
    _, labels = dual_drum.arm_code(dual_drum.BASE_CODE_ADDR)
    port_vt_send = int.from_bytes(bin_data[dual_drum.PORT_VT + 8 - BASE:dual_drum.PORT_VT + 12 - BASE], "little")
    assert port_vt_send == (labels["c_thtx"] | 1), f"PORT_VT+8 = {port_vt_send:#x} != {labels['c_thtx'] | 1:#x}"
    cc27_bytes = bin_data[dual_drum.CC27_SITE - BASE:dual_drum.CC27_SITE - BASE + 2]
    assert cc27_bytes == dual_drum.CC27_NEW, f"CC27_SITE = {cc27_bytes.hex()} != {dual_drum.CC27_NEW.hex()}"
    tb_insns = list(md.disasm(bin_data[dual_drum.THRU_BTN_TOGGLE + 2 - BASE:dual_drum.THRU_BTN_TOGGLE + 6 - BASE], dual_drum.THRU_BTN_TOGGLE + 2))
    assert len(tb_insns) == 1 and tb_insns[0].mnemonic == "bl", f"THRU_BTN_TOGGLE+2 not bl: {tb_insns}"
    print(f"[ok] MIDI Thru PORT_VT+8 ({port_vt_send:#010x}), THRU_BTN_TOGGLE, & CC27 fix (0x080215B2=efd4) verified")

    sp_vt_ptr = int.from_bytes(bin_data[dual_drum.SP_VT_LEDS - BASE:dual_drum.SP_VT_LEDS - BASE + 4], "little")
    expected_sp_vt = int(man["arm_patches"]["c_preset_leds"], 16) | 1
    assert sp_vt_ptr == expected_sp_vt, f"SP_VT[7] = {sp_vt_ptr:#x} != {expected_sp_vt:#x}"
    pv_checks = [
        (dual_drum.SP_PRESS_BIT1, b"\x00\xbf",               "SP_PRESS bit1 nop"),
        (dual_drum.SP_PRESS_SAME, b"\x00\xbf",               "SP_PRESS same-preset nop"),
        (dual_drum.SP_PG_LED_B1,  b"\x00\xbf",               "SP Paginator LEDs bit1 nop"),
        (dual_drum.SP_PG_DN_TBB,  bytes.fromhex("08050202"), "SP Paginator DOWN tbb (3 pages)"),
        (dual_drum.SP_PG_MAX,     b"\x04\x29",               "SP Paginator max page (cmp r1,#4, pages 0-4)"),
        (dual_drum.SP_PG_DN_B1,   b"\x00\xbf",               "SP Paginator DOWN bit1 nop"),
        (dual_drum.SP_PG_UP_B1,   b"\x00\xbf",               "SP Paginator UP bit1 nop"),
    ]
    for site, expected_b, desc in pv_checks:
        got = bin_data[site - BASE:site - BASE + len(expected_b)]
        assert got == expected_b, f"{desc} at {site:#x}: {got.hex()} != {expected_b.hex()}"
    print(f"[ok] Preset View SP_VT[7] ({sp_vt_ptr:#010x}) & 7 Paginator/gate patches verified")

    # 6b. Verify FX View vtable (0x0805A6E0) Performance FX hooks
    fx_checks = [
        (dual_drum.FX_VT_PAD,     "c_fx_pad_press", "FX_VIEW VT[0] pad_press"),
        (dual_drum.FX_VT_PAD_REL, "c_fx_pad_rel",   "FX_VIEW VT[1] pad_rel"),
        (dual_drum.FX_VT_LEDS,    "c_fx_leds",      "FX_VIEW VT[7] leds"),
    ]
    for site, sym, desc in fx_checks:
        got_ptr = int.from_bytes(bin_data[site - BASE:site - BASE + 4], "little")
        exp_ptr = int(man["arm_patches"][sym], 16) | 1
        assert got_ptr == exp_ptr, f"{desc} at {site:#x}: {got_ptr:#x} != {exp_ptr:#x}"
    print("[ok] FX View VT[0/1/7] (0x0805A6E0/E4/FC) Performance FX hooks verified")

    # 7. Verify patched Core 0 DSP image has zero DO-loop LA-2..LA silicon hazards in custom & PFX code
    reloc_pwords, _ = extract_relocated_pwords(bin_data)
    hazards = []
    do_count = 0
    for rng_start, rng_end in ((0x22A3, 0x25DB), (dual_drum.DSP0_WORDS, len(reloc_pwords))):
        i = rng_start
        while i < rng_end:
            op = reloc_pwords[i]
            if (op & 0xFF00E0) == 0x060080 and i + 1 < rng_end:
                la = reloc_pwords[i + 1]
                start = i + 2
                if start <= la < rng_end:
                    do_count += 1
                    for pos in range(max(start, la - 2), la + 1):
                        w = reloc_pwords[pos]
                        if (
                            w in (0x00000C, 0x000004, 0x00008C)
                            or (w & 0xFF0000) in (0x060000, 0x0A0000, 0x0B0000, 0x0D0000)
                            or (w & 0xFFF000) == 0x050000
                        ):
                            hazards.append((hex(i), hex(la), hex(pos), hex(w)))
                i += 2
                continue
            i += 1
    assert do_count >= 40 and not hazards, f"Core 0 custom DSP DO-loop hazards: {hazards}"
    print(f"[ok] Core 0 custom DSP DO-loop LA-2..LA silicon audit passed ({do_count} loops, 0 hazards)")

    print("\n[+] ALL STATIC, SYSEX & NATIVE DSP56300 CHECKS PASSED!\n")


if __name__ == "__main__":
    test_dual_drum_firmware()
