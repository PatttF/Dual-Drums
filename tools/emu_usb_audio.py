#!/usr/bin/env python3
"""End-to-end verification for CIRCUIT-AUDIO-HACKS A36 USB Audio on both W* and S* builds."""
from __future__ import annotations

import json
import struct
import sys
from pathlib import Path

from unicorn import UC_ARCH_ARM, UC_HOOK_CODE, UC_MODE_THUMB, Uc
from unicorn.arm_const import (
    UC_ARM_REG_LR,
    UC_ARM_REG_PC,
    UC_ARM_REG_R0,
    UC_ARM_REG_R1,
    UC_ARM_REG_R2,
    UC_ARM_REG_R3,
    UC_ARM_REG_R4,
    UC_ARM_REG_SP,
)

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "usb_audio/a16"))
sys.path.insert(0, str(ROOT / "usb_audio/a17"))

import ct_fw  # noqa: E402
import dual_drum  # noqa: E402
import packed as usb_packed  # noqa: E402
import perf_fx_dsp  # noqa: E402
from dspemu import run as dsp_run  # noqa: E402
from emu_dual_drum import extract_relocated_pwords  # noqa: E402

APP_BASE = ct_fw.APP_BASE
SENTINEL = 0x0807FE00
MIX_BUF = 0x2E10
REGION_BASE = 0x2004E700
REGION_END = 0x2004FD48
BOOT_LATCH = 0x20006A54
USB_SYSEX_TX = 0x08020C90
DSP_TRANSFER = 0x08029200
DSP_BOOT_MODE = 0x08029260
STOCK_IDENTITY = 0x0801EC54


def decode_packed43(words43: list[int]) -> list[int]:
    """Exact mirror of usb_audio/a16/feed.c unpacking (43 x 24-bit -> 64 x int16)."""
    assert len(words43) == 43
    out: list[int] = []
    for k in range(0, 42, 2):
        a, b = words43[k], words43[k + 1]
        assert (a | b) <= 0xFFFFFF
        for raw in ((a >> 8) & 0xFFFF, (((a & 0xFF) << 8) | (b >> 16)) & 0xFFFF, b & 0xFFFF):
            out.append(raw - 0x10000 if raw & 0x8000 else raw)
    v = words43[42]
    assert v <= 0xFFFFFF and (v & 0xFF) == 0, f"Bad trailing pad word: {v:#08x}"
    raw = (v >> 8) & 0xFFFF
    out.append(raw - 0x10000 if raw & 0x8000 else raw)
    return out


def verify_binary_hooks(name: str, bin_data: bytes, manifest: dict):
    rep = manifest["report"]
    ua = rep["usb_audio"]
    syms = {k: int(v, 16) for k, v in ua["symbols"].items()}
    arm_base = int(ua["arm_base"], 16)
    diag_base = int(ua["diag_base"], 16)
    dsp_slot = int(rep["dsp_patches"]["DSP_TABLE_0"], 16)

    def _check_branch(off: int, target: int, call: bool, label: str):
        delta = (target & ~1) - (APP_BASE + off + 4)
        exp = struct.pack("<HH", 0xF000 | ((delta >> 12) & 0x7FF), (0xF800 if call else 0xB800) | ((delta >> 1) & 0x7FF))
        got = bin_data[off:off + 4]
        assert got == exp, f"{name} {label} @ {APP_BASE+off:#x}: {got.hex()} != {exp.hex()}"

    # USB class table
    for idx, sym in ((0, "class_init4486"), (2, "class_setup4486"), (5, "class_in4486"), (7, "class_frame4486"), (11, "full_speed_get")):
        got = struct.unpack_from("<I", bin_data, 0x4A4BC + 4 * idx)[0]
        assert got == syms[sym], f"{name} class_table[{idx}] mismatch"

    # USB event redirects
    for off, call, sym in (
        (0x26476, False, "usb_start4486"),
        (0x14530, False, "setup_dispatch4486"),
        (0x1457E, False, "bus_reset4486"),
        (0x1458A, True,  "suspend4486"),
        (0x145A2, False, "resume4486"),
        (0x145C2, False, "session_end4486"),
    ):
        _check_branch(off, syms[sym], call, sym)

    # DSP transfer / worker / checkpoints / startup / MSP / observe2
    _check_branch(0x19294, syms["transfer4486"], True, "transfer4486")
    _check_branch(0x0D5D8, syms["worker4486"], True, "worker4486")
    _check_branch(0x0D5B4, syms["checkpoint_task_a4486"], True, "cp_a")
    _check_branch(0x0D5B8, syms["checkpoint_task_b4486"], True, "cp_b")
    _check_branch(0x0D5BC, syms["checkpoint_task_c4486"], True, "cp_c")
    _check_branch(0x4B968, syms["boot4486"], True, "boot4486")
    _check_branch(0x4C00C, syms["reset_msp4486"], False, "reset_msp4486")
    _check_branch(0x0D9D2, syms["scheduler_msp4486"], False, "scheduler_msp4486")
    _check_branch(0x0EB94, diag_base, True, "observe2")

    # Dual Engine boot chaining into loader4486
    db1 = int(rep["arm_patches"]["db1_tail"], 16) - APP_BASE
    db0 = int(rep["arm_patches"]["db0_call_bl"], 16) - APP_BASE
    _check_branch(db1, syms["loader4486"], False, "db1_tail->loader4486")
    _check_branch(db0, syms["loader4486"], True, "db0_call_bl->loader4486")

    # BSS latch extension, USB name, identity byte, state_binding, flash bounds
    assert struct.unpack_from("<III", bin_data, 0x4B7B8) == (0x2D54, 0x20003D04, 0)
    assert bin_data[0x15A54:0x15A63] == b"Circuit Trk\x00\x00\x00\x00"
    assert bin_data[0x0EE2F] == 0x78
    assert struct.unpack_from("<I", bin_data, syms["state_binding"] - APP_BASE)[0] == REGION_BASE
    assert APP_BASE + len(bin_data) <= 0x0807FE00
    assert struct.unpack_from("<I", bin_data, dual_drum.DSP_TABLE - APP_BASE)[0] == dsp_slot
    assert arm_base == 0x080101F0, f"{name}: expected USB Audio at DSP0 hole 0x080101F0, got {arm_base:#x}"
    assert diag_base + ua["diag_size"] <= 0x08018110, f"{name}: USB Audio overflows DSP0 hole 0x08018110"

    # MSD / Easy Start default-OFF flag relocated from SetupStore word 2 bit 17 -> bit 19
    for off, exp_hex, label in (
        (0x19E1A, "c1f3c041", "msd_on_change_cur"),
        (0x19E1E, "c0f3c040", "msd_on_change_prev"),
        (0x19E3C, "c1f3c040", "msd_apply_usb_mode"),
        (0x37086, "c00c",     "msd_note_press_lsrs"),
        (0x37090, "21f40021", "msd_note_press_bic"),
        (0x37094, "41eac041", "msd_note_press_orr"),
        (0x3731A, "c0f3c040", "msd_render_note_led"),
    ):
        exp = bytes.fromhex(exp_hex)
        got = bin_data[off:off + len(exp)]
        assert got == exp, f"{name} {label} @ {APP_BASE+off:#x}: {got.hex()} != {exp.hex()}"
    print(f"[ok] {name}: all hooks, chaining, BSS latch, name 'Circuit Trk', id=0x78, end={APP_BASE+len(bin_data):#x} verified (arm={arm_base:#x}, {ua['arm_size']} B)")


def verify_dsp_packer_all_28_slots(name: str, bin_data: bytes, manifest: dict):
    pwords, _ = extract_relocated_pwords(bin_data)
    rep = manifest["report"]
    usb_entry = int(rep["dsp_patches"]["usb_cap_entry"], 16)
    usb_latch = usb_entry - 1
    assert pwords[usb_latch] == 0, f"{name}: LATCH word P:${usb_latch:04x} must start 0"

    # Replace tail jmp $21C4 with rts ($00000C) in our scratch copy so dsptool stops right after usb_cap
    # (we also verify the real binary's usb_cap_tail words == [jsr usb_entry, jmp $21C4]).
    packer_words = usb_packed.generate(usb_packed.SLOTS, base=usb_entry)
    assert len(packer_words) == 349, f"{name}: expected compact 349-word packer, got {len(packer_words)}"
    tail = usb_entry + len(packer_words)
    assert pwords[tail:tail + 4] == [0x0BF080, usb_entry, 0x0AF080, perf_fx_dsp.PFX_LIM_ENTRY], (
        f"{name}: bad usb_cap_tail {[hex(w) for w in pwords[tail:tail+4]]}"
    )

    # 1. Unarmed (RUN=0): zero writes to scratch or either ring window, LATCH stays 0
    mem = [
        ("x", usb_packed.RUN, [0]),
        ("x", usb_packed.IDLE, [0]),
        ("x", 0x3740, [0] * 16),
        ("x", MIX_BUF, [0x123400 + i for i in range(64)]),
        ("x", 0x3750, [0] * (23 * 44)),
        ("x", 0x3C10, [0] * (5 * 44)),
    ]
    res, _ = dsp_run(pwords, usb_entry, mem=mem, dumps=[
        ("x", 0x3740, 16),
        ("x", 0x3750, 23 * 44),
        ("x", 0x3C10, 5 * 44),
        ("x", usb_packed.IDLE, 1),
    ], maxins=50_000)
    assert all(v == 0 for v in res[("x", 0x3740)])
    assert all(v == 0 for v in res[("x", 0x3750)]) and all(v == 0 for v in res[("x", 0x3C10)])
    assert res[("x", usb_packed.IDLE)] == [0]

    # 2. Idle handshake (RUN=0x5A6C): sets IDLE=1, clears ready flags/NEXT/OVERRUN, writes SAVE_SR
    pwords_latched = list(pwords)
    pwords_latched[usb_latch] = 1
    mem_idle = [
        ("x", usb_packed.RUN, [usb_packed.TOKEN]),
        ("x", usb_packed.IDLE, [0]),
        ("x", usb_packed.NEXT, [7]),
        ("x", usb_packed.OVERRUN, [1]),
        ("x", usb_packed.SAVE_SR, [0]),
        ("x", 0x3750, [0] * (23 * 44)),
        ("x", 0x3C10, [0] * (5 * 44)),
    ]
    res_i, _ = dsp_run(pwords_latched, usb_entry, mem=mem_idle, dumps=[
        ("x", usb_packed.IDLE, 1),
        ("x", usb_packed.NEXT, 1),
        ("x", usb_packed.OVERRUN, 1),
    ], maxins=50_000)
    assert res_i[("x", usb_packed.IDLE)] == [1]
    assert res_i[("x", usb_packed.NEXT)] == [0]
    assert res_i[("x", usb_packed.OVERRUN)] == [0]

    # 3. Streaming (RUN=0x5A6D): pack 28 consecutive blocks into all 28 slots (both windows!)
    # Use a tiny loop in scratch P:$3FC0? Wait: on W* P:$3FC0 is inside usb_cap! Put a 6-word driver
    # right inside unused Core 0 P-RAM by executing each slot directly via NEXT=slot.
    canary_w, canary_l, canary_pfx, canary_dse = 0x13579B, 0x2468AC, 0x369CF1, 0x55AA11
    for slot_idx, slot_addr in enumerate(usb_packed.SLOTS):
        pcm_in = [(((slot_idx * 997 + i * 733) & 0xFFFF) - 0x8000) for i in range(64)]
        mix_q23 = [((s & 0xFFFF) << 8) for s in pcm_in]
        mem_s = [
            ("x", usb_packed.RUN, [usb_packed.TOKEN | 1]),
            ("x", usb_packed.IDLE, [1]),
            ("x", usb_packed.NEXT, [slot_idx]),
            ("x", usb_packed.OVERRUN, [0]),
            ("x", MIX_BUF, mix_q23),
            ("x", 0x3750, [0] * (23 * 44)),
            ("x", 0x3C10, [0] * (5 * 44)),
            ("x", 0x3360, [canary_w]),
            ("x", 0x3500, [canary_l]),
            ("x", 0x3700, [canary_pfx]),
            ("x", 0x3730, [canary_dse]),
        ]
        res_s, _ = dsp_run(pwords_latched, usb_entry, mem=mem_s, dumps=[
            ("x", slot_addr, 44),
            ("x", usb_packed.NEXT, 1),
            ("x", usb_packed.OVERRUN, 1),
            ("x", usb_packed.IDLE, 1),
            ("x", 0x3360, 1),
            ("x", 0x3500, 1),
            ("x", 0x3700, 1),
            ("x", 0x3730, 1),
        ], maxins=100_000)
        blk = res_s[("x", slot_addr)]
        assert blk[43] == 1, f"{name} slot {slot_idx} ready flag != 1 ({blk[43]})"
        got_pcm = decode_packed43(blk[:43])
        assert got_pcm == pcm_in, f"{name} slot {slot_idx} PCM mismatch!"
        assert res_s[("x", usb_packed.NEXT)] == [(slot_idx + 1) % 28]
        assert res_s[("x", usb_packed.OVERRUN)] == [0]
        assert res_s[("x", usb_packed.IDLE)] == [0]
        assert res_s[("x", 0x3360)] == [canary_w]
        assert res_s[("x", 0x3500)] == [canary_l]
        assert res_s[("x", 0x3700)] == [canary_pfx]
        assert res_s[("x", 0x3730)] == [canary_dse]
    # 4. Overrun (ready[5]==1) and OOB NEXT==28 both set OVERRUN=1 and leave NEXT unchanged
    for desc, nxt, rdy in (("ready=1", 5, 1), ("next=28", 28, 0)):
        mem_ov = [
            ("x", usb_packed.RUN, [usb_packed.TOKEN | 1]),
            ("x", usb_packed.IDLE, [0]),
            ("x", usb_packed.NEXT, [nxt]),
            ("x", usb_packed.OVERRUN, [0]),
        ]
        if rdy:
            mem_ov.append(("x", usb_packed.SLOTS[nxt] + 43, [1]))
        res_ov, _ = dsp_run(pwords_latched, usb_entry, mem=mem_ov, dumps=[
            ("x", usb_packed.NEXT, 1),
            ("x", usb_packed.OVERRUN, 1),
        ], maxins=50_000)
        assert res_ov[("x", usb_packed.NEXT)] == [nxt], f"{name} overrun ({desc}) changed NEXT"
        assert res_ov[("x", usb_packed.OVERRUN)] == [1], f"{name} overrun ({desc}) did not set OVERRUN"

    # 5. Standalone GAIN=1 (+12 dB = 4x Q23 with 56-bit hardware saturation) + Y1 preservation
    gain_pattern = [0x000000, 0x054321, 0xFABCDF, 0x1FFFFF, 0x200000, 0x350000, 0xE00000, 0xC50000]
    mix_gain = [gain_pattern[i % len(gain_pattern)] for i in range(64)]
    exp_gain_pcm = []
    for v in mix_gain:
        sv = v - 0x1000000 if v & 0x800000 else v
        sat = max(-0x800000, min(0x7FFFFF, sv << 2))
        raw16 = (sat >> 8) & 0xFFFF
        exp_gain_pcm.append(raw16 - 0x10000 if raw16 & 0x8000 else raw16)
    y1_sentinel = 0x123456
    mem_g = [
        ("x", usb_packed.RUN, [usb_packed.TOKEN | 1]),
        ("x", usb_packed.GAIN, [1]),
        ("x", usb_packed.IDLE, [1]),
        ("x", usb_packed.NEXT, [0]),
        ("x", usb_packed.OVERRUN, [0]),
        ("x", usb_packed.SAVE_Y1, [0]),
        ("x", MIX_BUF, mix_gain),
        ("x", 0x3750, [0] * 44),
    ]
    res_g, _ = dsp_run(
        pwords_latched,
        usb_entry,
        mem=mem_g,
        dumps=[
            ("x", 0x3750, 44),
            ("x", usb_packed.SAVE_Y1, 1),
            ("x", 0x3740, 16),
        ],
        regs_code=[0x47F400, y1_sentinel],  # move #>$123456,y1
        maxins=100_000,
    )
    blk_g = res_g[("x", 0x3750)]
    assert blk_g[43] == 1, f"{name} GAIN=1 ready flag != 1"
    got_gain_pcm = decode_packed43(blk_g[:43])
    assert got_gain_pcm == exp_gain_pcm, f"{name} GAIN=1 PCM mismatch: {got_gain_pcm[:8]} != {exp_gain_pcm[:8]}"
    assert res_g[("x", usb_packed.SAVE_Y1)] == [y1_sentinel], f"{name} GAIN=1 did not save caller y1"
    # Idle handshake must clear SAVE_Y1 back to 0
    mem_gi = [
        ("x", usb_packed.RUN, [usb_packed.TOKEN]),
        ("x", usb_packed.IDLE, [0]),
        ("x", usb_packed.SAVE_Y1, [y1_sentinel]),
    ]
    res_gi, _ = dsp_run(pwords_latched, usb_entry, mem=mem_gi, dumps=[
        ("x", usb_packed.IDLE, 1),
        ("x", usb_packed.SAVE_Y1, 1),
    ], maxins=50_000)
    assert res_gi[("x", usb_packed.IDLE)] == [1]
    assert res_gi[("x", usb_packed.SAVE_Y1)] == [0], f"{name} idle handshake did not clear SAVE_Y1"
    print(f"[ok] {name}: dsptool verified 349w packer, unarmed=0, handshake IDLE=1, ALL 28/28 slots bit-exact PCM16, GAIN=1 +12 dB sat & y1 save, overrun/OOB, 0 X-RAM clobber")


def verify_arm_coexistence(name: str, bin_data: bytes, manifest: dict):
    rep = manifest["report"]
    ua = rep["usb_audio"]
    syms = {k: int(v, 16) for k, v in ua["symbols"].items()}
    dsp_slot = int(rep["dsp_patches"]["DSP_TABLE_0"], 16)
    c_dsp_boot1 = int(rep["arm_patches"]["c_dsp_boot1"], 16)
    diag_base = int(ua["diag_base"], 16)

    mu = Uc(UC_ARCH_ARM, UC_MODE_THUMB)
    mu.mem_map(0x08000000, 0x80000)
    mu.mem_map(0x20000000, 0x60000)
    mu.mem_write(APP_BASE, bin_data)
    mu.mem_write(BOOT_LATCH, REGION_BASE.to_bytes(4, "little"))
    mu.mem_write(REGION_BASE, bytes(REGION_END - REGION_BASE))
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_MAGIC, dual_drum.MAGIC.to_bytes(4, "little"))

    tx_pkts: list[bytes] = []
    stock_id_hits = 0
    xfer_calls: list[tuple[int, int]] = []
    boot_calls: list[int] = []

    def _on_tx(uc: Uc, addr: int, size: int, ud):
        msg_ptr = uc.reg_read(UC_ARM_REG_R2)
        p = int.from_bytes(uc.mem_read(msg_ptr, 4), "little")
        n = int.from_bytes(uc.mem_read(msg_ptr + 4, 4), "little")
        tx_pkts.append(bytes(uc.mem_read(p, n)))
        uc.reg_write(UC_ARM_REG_R0, 0)
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))

    def _on_id(uc: Uc, addr: int, size: int, ud):
        nonlocal stock_id_hits
        stock_id_hits += 1
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))

    def _on_xfer(uc: Uc, addr: int, size: int, ud):
        xfer_calls.append((uc.reg_read(UC_ARM_REG_R0), uc.reg_read(UC_ARM_REG_R1)))
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))

    def _on_boot(uc: Uc, addr: int, size: int, ud):
        boot_calls.append(uc.reg_read(UC_ARM_REG_R0))
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))

    mu.mem_write(USB_SYSEX_TX, bytes([0x70, 0x47]))
    mu.mem_write(STOCK_IDENTITY, bytes([0x70, 0x47]))
    mu.mem_write(DSP_TRANSFER, bytes([0x70, 0x47]))
    mu.mem_write(DSP_BOOT_MODE, bytes([0x70, 0x47]))
    mu.hook_add(UC_HOOK_CODE, _on_tx, begin=USB_SYSEX_TX, end=USB_SYSEX_TX)
    mu.hook_add(UC_HOOK_CODE, _on_id, begin=STOCK_IDENTITY, end=STOCK_IDENTITY)
    mu.hook_add(UC_HOOK_CODE, _on_xfer, begin=DSP_TRANSFER, end=DSP_TRANSFER)
    mu.hook_add(UC_HOOK_CODE, _on_boot, begin=DSP_BOOT_MODE, end=DSP_BOOT_MODE)

    # Plant minimal valid checked_region state (signatures & main_loaded)
    # Note: bind via initialize_capture4486 so route_signature matches exact C code!
    def run_fn(addr: int, r0=0, r1=0, r2=0, r3=0):
        mu.reg_write(UC_ARM_REG_SP, 0x2004E600)
        mu.reg_write(UC_ARM_REG_R0, r0)
        mu.reg_write(UC_ARM_REG_R1, r1)
        mu.reg_write(UC_ARM_REG_R2, r2)
        mu.reg_write(UC_ARM_REG_R3, r3)
        mu.reg_write(UC_ARM_REG_LR, SENTINEL | 1)
        mu.emu_start(addr | 1, SENTINEL, count=200_000)

    # 1. observe2 answers queries 83 (status) and 86 (health) and passes our WL SysEx straight through
    MSG_BUF, MSG_HDR = 0x20045000, 0x20045020
    for q in (83, 86):
        pkt = bytes([0xF0, 0x7D, 0x43, 0x41, q, 0xF7])
        mu.mem_write(MSG_BUF, pkt)
        mu.mem_write(MSG_HDR, struct.pack("<II", MSG_BUF, len(pkt)))
        tx_pkts.clear()
        run_fn(diag_base, 0, MSG_HDR)
        assert len(tx_pkts) == 1 and tx_pkts[0][:4] == b"\xF0\x7D\x43\x42" and tx_pkts[0][-1] == 0xF7, (
            f"{name}: bad observe2 reply for query {q}: {tx_pkts}"
        )
    wl_pkt = bytes([0xF0, 0x7D, 0x57, 0x4C, 0x01, 0xF7])
    mu.mem_write(MSG_BUF, wl_pkt)
    mu.mem_write(MSG_HDR, struct.pack("<II", MSG_BUF, len(wl_pkt)))
    stock_id_hits = 0
    run_fn(diag_base, 0, MSG_HDR)
    assert stock_id_hits == 1, f"{name}: observe2 did not pass non-CA SysEx through"

    # 2. transfer4486 sets main_loaded for our DSP_TABLE[0] slot (and calls stock transfer with same slot)
    # Use a zero-state region check: initialize_capture4486 sets up Engine/Worker signatures
    run_fn(syms["initialize_capture4486"], REGION_BASE, 0x200000D0, 0x20004D44, STOCK_IDENTITY | 1)
    assert mu.reg_read(UC_ARM_REG_R0) == 1, f"{name}: initialize_capture4486 failed"
    # Set heap metadata so checked_region(REGION_BASE, 0x20002B40) passes
    mu.mem_write(0x20002B40, struct.pack("<III", 0x20006A58, 0x20044E58, 0x20006A58))
    xfer_calls.clear()
    run_fn(syms["transfer4486"], dsp_slot, 0)
    assert xfer_calls == [(dsp_slot, 0)], f"{name}: transfer4486 changed slot: {xfer_calls}"

    # 3. c_dsp_boot1 sets O_IN_MODE1=1, O_IN_BULK=1, O_RING_INIT=0 and chains into loader4486 -> DSP_BOOT_MODE(1)
    boot_calls.clear()
    run_fn(c_dsp_boot1, 1)
    assert boot_calls == [1], f"{name}: c_dsp_boot1 did not chain to DSP_BOOT_MODE(1): {boot_calls}"
    assert mu.mem_read(dual_drum.RAM_STATE + dual_drum.O_IN_MODE1, 1)[0] == 1
    assert mu.mem_read(dual_drum.RAM_STATE + dual_drum.O_IN_BULK, 1)[0] == 1
    assert mu.mem_read(dual_drum.RAM_STATE + dual_drum.O_RING_INIT, 1)[0] == 0

    # 4. route_worker yields cleanly while O_IN_BULK == 1 (returns 0 without calling SPI2)
    run_fn(syms["route_worker"], REGION_BASE, STOCK_IDENTITY | 1)
    assert mu.reg_read(UC_ARM_REG_R0) == 0, f"{name}: route_worker did not yield during O_IN_BULK=1"

    print(f"[ok] {name}: Unicorn ARM verified observe2 (83/86 + WL passthrough), transfer4486, c_dsp_boot1->loader4486, bulk yield")


def verify_msd_default_off(name: str, bin_data: bytes):
    """Verify MSD flag moved from SetupStore word 2 bit 17 -> unused bit 19."""
    mu = Uc(UC_ARCH_ARM, UC_MODE_THUMB)
    mu.mem_map(APP_BASE, 0x00080000)
    mu.mem_map(0x20000000, 0x00050000)
    mu.mem_write(APP_BASE, bin_data)
    mu.mem_write(SENTINEL, bytes([0x00, 0xBF]))  # nop

    SETUP_GET = 0x0803542C
    SETUP_GET_PREV = 0x08035440
    SETUP_GET_MUT = 0x080354FA
    SETUP_COMMIT = 0x080353C0
    USB_CONFIGURE = 0x08038C54

    # Fake objects in RAM
    STORE_CUR = 0x20010000
    STORE_PREV = 0x20010020
    SETUP_USB = 0x20010040
    ADV_VIEW = 0x20010060
    LED_PTR_HOLDER = 0x20010080
    LED_BUF = 0x20010100

    mu.mem_write(SETUP_USB + 4, struct.pack("<I", STORE_CUR))
    mu.mem_write(ADV_VIEW + 4, struct.pack("<I", LED_PTR_HOLDER))
    mu.mem_write(ADV_VIEW + 0xC, struct.pack("<I", STORE_CUR))
    mu.mem_write(LED_PTR_HOLDER, struct.pack("<I", LED_BUF))

    cfg_calls: list[int] = []
    commits: list[int] = []

    def _ret_addr(uc: Uc, base: int):
        idx = uc.reg_read(UC_ARM_REG_R1)
        uc.reg_write(UC_ARM_REG_R0, base + idx * 4)
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))

    def _on_get(uc: Uc, addr: int, size: int, ud):
        _ret_addr(uc, STORE_CUR)

    def _on_get_prev(uc: Uc, addr: int, size: int, ud):
        _ret_addr(uc, STORE_PREV)

    def _on_get_mut(uc: Uc, addr: int, size: int, ud):
        _ret_addr(uc, STORE_CUR)

    def _on_commit(uc: Uc, addr: int, size: int, ud):
        commits.append(uc.reg_read(UC_ARM_REG_R0))
        uc.reg_write(UC_ARM_REG_PC, SENTINEL | 1)

    def _on_usb_cfg(uc: Uc, addr: int, size: int, ud):
        cfg_calls.append(uc.reg_read(UC_ARM_REG_R0))
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))

    for stub in (SETUP_GET, SETUP_GET_PREV, SETUP_GET_MUT, SETUP_COMMIT, USB_CONFIGURE):
        mu.mem_write(stub, bytes([0x70, 0x47]))
    mu.hook_add(UC_HOOK_CODE, _on_get, begin=SETUP_GET, end=SETUP_GET)
    mu.hook_add(UC_HOOK_CODE, _on_get_prev, begin=SETUP_GET_PREV, end=SETUP_GET_PREV)
    mu.hook_add(UC_HOOK_CODE, _on_get_mut, begin=SETUP_GET_MUT, end=SETUP_GET_MUT)
    mu.hook_add(UC_HOOK_CODE, _on_commit, begin=SETUP_COMMIT, end=SETUP_COMMIT)
    mu.hook_add(UC_HOOK_CODE, _on_usb_cfg, begin=USB_CONFIGURE, end=USB_CONFIGURE)

    def set_words(cur2: int, prev2: int = 0):
        mu.mem_write(STORE_CUR + 8, struct.pack("<I", cur2))
        mu.mem_write(STORE_PREV + 8, struct.pack("<I", prev2))

    def run_fn(addr: int, r0=0, r4=0, push_parent_frame=False):
        sp = 0x2004E600
        if push_parent_frame:
            sp -= 16
            mu.mem_write(sp, struct.pack("<IIII", 0, 0, 0, SENTINEL | 1))
        mu.reg_write(UC_ARM_REG_SP, sp)
        mu.reg_write(UC_ARM_REG_R0, r0)
        mu.reg_write(UC_ARM_REG_R4, r4)
        mu.reg_write(UC_ARM_REG_LR, SENTINEL | 1)
        mu.emu_start(addr | 1, SENTINEL, count=20_000)

    # Read actual stock palette entries used by AdvSetup::render_note_led (0x080472ec -> literal @ 0x080474b8)
    pal_base = struct.unpack_from("<I", bin_data, (0x080472EC + 4 + 0x1C8) - APP_BASE)[0]
    pal_green = struct.unpack_from("<H", bin_data, pal_base + 0x378 - APP_BASE)[0]
    pal_red = struct.unpack_from("<H", bin_data, pal_base + 0x37A - APP_BASE)[0]
    assert pal_green != pal_red, f"{name}: palette entries unexpectedly identical"

    # 1. Stock MSD bit 17 = 1, bit 19 = 0 -> boots with MSD OFF (r0=0x1) & Note LED dim red
    set_words(0x00020000)
    cfg_calls.clear()
    run_fn(0x08029E30, r0=SETUP_USB)
    assert cfg_calls == [0x00000001], f"{name}: expected midi=1,msd=0 for bit17=1/bit19=0, got {cfg_calls}"

    mu.mem_write(LED_BUF, b"\x00" * 0x100)
    run_fn(0x080472E4, r0=ADV_VIEW)
    led = struct.unpack("<H", mu.mem_read(LED_BUF + 0x52, 2))[0]
    assert led == pal_red, f"{name}: expected dim-red LED ({pal_red:#x}) for bit19=0, got {led:#x}"

    # 2. AdvSetup::on_note_press flips bit 19: 0x00020000 -> 0x000A0000 (bit 17 preserved)
    commits.clear()
    run_fn(0x08047070, r4=ADV_VIEW, push_parent_frame=True)
    word2 = struct.unpack("<I", mu.mem_read(STORE_CUR + 8, 4))[0]
    assert word2 == 0x000A0000, f"{name}: expected bit19 toggle 0x00020000->0x000a0000, got {word2:#010x}"
    assert commits == [STORE_CUR], f"{name}: expected SetupStore commit, got {commits}"

    # 3. With bit 19 = 1 -> MSD ON (r0=0x101) & Note LED bright green
    cfg_calls.clear()
    run_fn(0x08029E30, r0=SETUP_USB)
    assert cfg_calls == [0x00000101], f"{name}: expected midi=1,msd=1 for bit19=1, got {cfg_calls}"

    mu.mem_write(LED_BUF, b"\x00" * 0x100)
    run_fn(0x080472E4, r0=ADV_VIEW)
    led = struct.unpack("<H", mu.mem_read(LED_BUF + 0x52, 2))[0]
    assert led == pal_green, f"{name}: expected bright-green LED ({pal_green:#x}) for bit19=1, got {led:#x}"

    # 4. SetupUsb::on_change ignores bit 17 alone, fires on bit 19 change
    set_words(0x00020000, 0x00000000)
    cfg_calls.clear()
    run_fn(0x08029E00, r0=SETUP_USB)
    assert cfg_calls == [], f"{name}: on_change should ignore bit 17 change, got {cfg_calls}"

    set_words(0x000A0000, 0x00020000)
    cfg_calls.clear()
    run_fn(0x08029E00, r0=SETUP_USB)
    assert cfg_calls == [0x00000101], f"{name}: on_change should fire on bit 19 change, got {cfg_calls}"

    print(f"[ok] {name}: Unicorn ARM verified MSD default-OFF (bit 17 ignored, bit 19 toggle/LED/on_change OK)")


def main():
    variants = [
        ("WAFFF (Warps+LXR+PFX+USB)", ROOT / "build/dual_drum/circuittracks-4486-dual-drum.bin", ROOT / "build/dual_drum/manifest.json"),
        ("S4B4C (StockS1+LXR+PFX+USB)", ROOT / "build/dual_drum/circuittracks-4486-stock-s1-lxr.bin", ROOT / "build/dual_drum/manifest-stock-s1-lxr.json"),
    ]
    for name, bin_path, man_path in variants:
        bin_data = bin_path.read_bytes()
        manifest = json.loads(man_path.read_text())
        verify_binary_hooks(name, bin_data, manifest)
        verify_msd_default_off(name, bin_data)
        verify_dsp_packer_all_28_slots(name, bin_data, manifest)
        verify_arm_coexistence(name, bin_data, manifest)
    print("\n[+] ALL A36 USB AUDIO END-TO-END TESTS PASSED (BOTH VARIANTS)")


if __name__ == "__main__":
    main()
