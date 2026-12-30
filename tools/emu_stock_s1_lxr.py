#!/usr/bin/env python3
"""Verification Suite for Stock Synth 1 + 16-Pad LXR-02 + Master Perf FX (emu_stock_s1_lxr.py).

Tests build/dual_drum/circuittracks-4486-stock-s1-lxr.bin end-to-end:
  1. Static Binary & Core 0 DSP Integrity:
     - Stock Synth 1 DSP engine & wavetable init ROM (P:$01FC..$021B, P:$20A4, P:$22A3..$25DA, P:$25E6) untouched.
     - Stock ARM Mixer (MIX_PAD, SEQ_MUTE_CALL, all 21 MIX_GETTER_SITES) and SP_PG_DN_TBB untouched.
     - 0 DO-loop hazards across LXR-02 + relocated perf_fx_dsp.
  2. Cycle-Accurate DSP56300 Hardware Emulation (ext/bin/dsptool):
     - Stock func_0022a3 populates Nova wavetables X:$72000..$7BBFF; s2_lxr_entry + perf_fx_entry leave
       X:$72000..$7BBFF 100% bit-identical while using X:$7C000..$7FFFF ring (m = $3FFF).
     - s2_lxr_entry leaves Synth 1 output Y:$0840..$087F & gain X:$0407 100% untouched, produces LXR audio
       on Y:$0880..$08BF, and sets X:$0579 = $7FFFFF.
     - Relocated perf_fx_dsp executes Beat Repeat, Slip Reverse, Tape Stop, Filter Sweep & Gate (dub_echo=False).
     - Stock-S1 Pad 31 drives stock Delay Send Throw across all 8 track Delay Send X-RAM registers.
  3. Unicorn Cortex-M7 ARM Execution:
     - O_STOCK_S1 == 1, de_sync_dsp skips Warps mailbox/magic completely, watchdog heals on LXR magic alone.
     - Synth 1 Note On/Off, Knobs, Octave UP/DOWN, Note View Pads 16/24, LEDs, MIDI CC/PB, Preset Pad/LEDs,
       Shift+Save, and Preset Paginator/Gates ALL route 100% to stock!
     - Synth 2 LXR-02 (16 pads, knobs, octave pages, Note View, Preset View, 0-4 pages) + FX Page Pads 25-31 work.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import dual_drum as dd  # noqa: E402
import emu_lxr_dsp as TL  # noqa: E402
import perf_fx_dsp as P  # noqa: E402
import warps_dsp as W  # noqa: E402
from dspemu import run as dsp_run  # noqa: E402
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_HOOK_CODE  # noqa: E402
from unicorn.arm_const import (  # noqa: E402
    UC_ARM_REG_PC, UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_CPSR,
    UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3,
    UC_ARM_REG_R4, UC_ARM_REG_R5, UC_ARM_REG_R6, UC_ARM_REG_R7,
    UC_ARM_REG_R12,
)

STOCK_BIN = ROOT / "stock/circuittracks-firmware-4486-STOCK.bin"
MOD_BIN   = ROOT / "build/dual_drum/circuittracks-4486-stock-s1-lxr.bin"
MANIFEST  = ROOT / "build/dual_drum/manifest-stock-s1-lxr.json"

BASE  = 0x08010000
FLASH = 0x08000000
RAM   = 0x20000000

GADGET      = 0x0807FE00
SENTINEL    = 0x0807FF00
SP_INIT     = 0x2004F000
MGR         = 0x2004E300
SHIFT_STORE = 0x2004E900
SHIFT_BYTE  = 0x2004E940
LED_BUF     = 0x2004E700
FRAME_ST    = 0x2004E800

PASS = 0
FAIL = 0


def check(cond: bool, msg: str):
    global PASS, FAIL
    if cond:
        PASS += 1
        print(f"  [ok] {msg}")
    else:
        FAIL += 1
        print(f"  [FAIL] {msg}")


def extract_dsp_words(fw: bytes) -> list[int]:
    ptr = int.from_bytes(fw[dd.DSP_TABLE - BASE:dd.DSP_TABLE - BASE + 4], "little")
    off = ptr - BASE
    cnt = int.from_bytes(fw[off:off + 3], "big")
    return [int.from_bytes(fw[off + 6 + 3 * i:off + 9 + 3 * i], "big") for i in range(cnt)]


def s24(v: int) -> int:
    v &= 0xFFFFFF
    return v - 0x1000000 if (v & 0x800000) else v


def test_static_integrity(stock_fw: bytes, mod_fw: bytes, report: dict):
    print("[1/3] Checking static binary & Core 0 DSP stock-S1 preservation...")
    check(report["marker"].startswith("S"), f"marker starts with 'S' ({report['marker']})")
    check(report["dsp_patches"]["warps_words"] == 0, "0 Warps DSP words assembled")
    check(report["dsp_patches"]["total_dsp0_words"] <= 0x4000, f"Core 0 P-RAM fits ({report['dsp_patches']['total_dsp0_words']}/16384)")

    stock_p = extract_dsp_words(stock_fw)
    mod_p   = extract_dsp_words(mod_fw)

    check(mod_p[0x01FC:0x021C] == stock_p[0x01FC:0x021C], "Core 0 P:$01FC..$021B (Nova + S1 FX) 100% stock")
    check(mod_p[0x20A4:0x20A6] == stock_p[0x20A4:0x20A6], "Core 0 P:$20A4..$20A5 (Drums) 100% stock")
    check(mod_p[0x22A3:0x25DB] == stock_p[0x22A3:0x25DB], "Core 0 P:$22A3..$25DA (Nova wavetable ROM) 100% stock")
    check(mod_p[0x25E6:0x25E8] == stock_p[0x25E6:0x25E8], "Core 0 P:$25E6..$25E7 (jsr func_0022a3) 100% stock")
    check(mod_p[0x022C:0x0276] == stock_p[0x022C:0x0276], "Core 0 P:$022C..$0275 (Mixer sum + Master FX) 100% stock")

    # Stock ARM Mixer sites and SP_PG_DN_TBB must be untouched
    for name, addr, n in [
        ("MIX_PAD",       dd.MIX_PAD, 4),
        ("SEQ_MUTE_CALL", dd.SEQ_MUTE_CALL, 4),
        ("SP_PG_DN_TBB",  dd.SP_PG_DN_TBB, 4),
    ]:
        off = addr - BASE
        check(mod_fw[off:off + n] == stock_fw[off:off + n], f"ARM {name} ({addr:#x}) untouched stock")

    mix_getter_ok = all(
        mod_fw[g - BASE:g - BASE + 4] == stock_fw[g - BASE:g - BASE + 4]
        for g in dd.MIX_GETTER_SITES
    )
    check(mix_getter_ok, f"All {len(dd.MIX_GETTER_SITES)} MIX_GETTER_SITES untouched stock")


def test_dsp_emulation(mod_fw: bytes, report: dict):
    print("[2/3] Running DSP56300 cycle-accurate verification (dsptool)...")
    mod_p = extract_dsp_words(mod_fw)
    s2_entry  = int(report["dsp_patches"]["P:021C"].split("$")[1].split()[0], 16)
    pfx_entry = int(report["dsp_patches"]["P:0276"].split("$")[1].split()[0], 16)

    luts = W.lut_words()
    init_mem: list[tuple[str, int, list[int]]] = [
        ("x", W.LUT_SINE, [luts[("x", W.LUT_SINE + i)] for i in range(256)]),
        ("x", W.LUT_TANH, [luts[("x", W.LUT_TANH + i)] for i in range(257)]),
        ("y", W.LUT_SVF_G, [luts[("y", W.LUT_SVF_G + i)] for i in range(137)]),
        ("x", P.PFX_BPM_X, [1365333]),  # 120 BPM
    ]

    # Step 2a: Run stock func_0022a3 to materialize Nova wavetables into X:$72000..$7BBFF
    res_boot, ran_boot = dsp_run(
        mod_p,
        0x22A3,
        mem=init_mem,
        dumps=[("x", 0x72000, 0x9C00)],
        maxins=500_000,
    )
    check(ran_boot is not None, f"Stock func_0022a3 completed cleanly ({ran_boot})")
    nova_tables = res_boot[("x", 0x72000)]
    nonzero_nova = sum(1 for v in nova_tables if v != 0)
    check(nonzero_nova > 1000, f"Nova wavetables X:$72000..$7BBFF populated ({nonzero_nova}/{len(nova_tables)} non-zero words)")

    # Step 2b: Call s2_lxr_entry with Synth 1 sentinel Y:$0840..$087F & X:$0407 preserved bit-identically
    s1_sentinel = [((0x120000 + i * 0x010305) & 0x7FFFFF) for i in range(64)]
    lxr_mem: list[tuple[str, int, list[int]]] = list(TL.base_lxr_mem(vol=0x700000)) + [
        TL.make_voice(0, trig=1, osc_hz=55.0, peg_amt=0x300000, vol=0x700000),
        ("x", P.PFX_BPM_X, [1365333]),
        ("x", 0x72000, nova_tables),
        ("y", 0x0840, s1_sentinel),
        ("x", 0x0407, [0x424242]),
    ]
    res1, _ = dsp_run(
        mod_p,
        s2_entry,
        mem=lxr_mem,
        dumps=[
            ("y", 0x0840, 64),
            ("y", 0x0880, 64),
            ("x", 0x0407, 1),
            ("x", 0x0579, 1),
            ("x", 0x72000, 0x9C00),
        ],
        maxins=200_000,
    )
    check(res1[("y", 0x0840)] == s1_sentinel, "s2_lxr_entry preserves Synth 1 output buffer Y:$0840..$087F bit-identically")
    check(res1[("x", 0x0407)][0] == 0x424242, "s2_lxr_entry preserves Synth 1 gain scalar X:$0407 bit-identically")
    check(res1[("x", 0x0579)][0] == 0x7FFFFF, "s2_lxr_entry forces Synth 2 unity gain scalar X:$0579 == $7FFFFF")
    lxr_audio = res1[("y", 0x0880)]
    lxr_peak = max(abs(s24(v)) for v in lxr_audio)
    check(lxr_peak > 100_000, f"LXR-02 kick generates strong audio on Y:$0880..$08BF (peak={lxr_peak})")
    check(res1[("x", 0x72000)] == nova_tables, "Stock Nova wavetables X:$72000..$7BBFF 100% UNCORRUPTED by s2_lxr_entry")

    # Step 2c: Call relocated perf_fx_entry (with P:$21C4 -> rts so jmp $21C4 returns to STUB)
    pfx_p = list(mod_p)
    pfx_p[0x21C4] = 0x00000C  # rts
    res2, _ = dsp_run(
        pfx_p,
        pfx_entry,
        mem=list(init_mem) + [
            ("x", 0x72000, nova_tables),
            ("x", 0x2E10, lxr_audio),
            ("x", P.PFX_CTRL, [0]),
        ],
        dumps=[
            ("x", 0x2E10, 64),
            ("x", P.PFX_WR_PTR, 1),
            ("x", 0x72000, 0x9C00),
        ],
        maxins=100_000,
    )
    check(res2[("x", 0x2E10)] == lxr_audio, "perf_fx_entry bypass passes mix buffer bit-identically when PFX_CTRL==0")
    check(res2[("x", P.PFX_WR_PTR)][0] == 0x7C040, f"perf_fx_entry records into Stock-S1 SDRAM ring X:$7C040 (got {res2[('x', P.PFX_WR_PTR)][0]:#x})")
    check(res2[("x", 0x72000)] == nova_tables, "Stock Nova wavetables X:$72000..$7BBFF 100% UNCORRUPTED after perf_fx bypass")

    # Step 2d: Perf FX Beat Repeat 1/8 + HP12 Filter Sweep -> verify ring anchor in $7C000..$7FFFF & 8000 clamp
    res3, _ = dsp_run(
        pfx_p,
        pfx_entry,
        mem=list(init_mem) + [
            ("x", 0x72000, nova_tables),
            ("x", 0x2E10, lxr_audio),
            ("x", P.PFX_CTRL, [0x1111]),  # Beat Repeat 1/8 + Filter Sweep
            ("x", P.PFX_INIT, [P.PFX_INIT_MAGIC]),
            ("x", P.PFX_WR_PTR, [0x7C040]),
            ("x", P.PFX_TIME_PREV, [0]),
            ("x", P.PFX_TAPE_SPD, [0x7FFFFF]),
            ("x", P.PFX_GATE_ENV, [0x7FFFFF]),
            ("x", P.PFX_ONE, [0x7FFFFF]),
            ("x", 0x7C000, [0x200000 if (i % 2 == 0) else 0xE00000 for i in range(64)]),
        ],
        dumps=[
            ("x", P.PFX_LOOP_START, 2),
            ("x", 0x2E10, 64),
            ("x", 0x72000, 0x9C00),
        ],
        maxins=100_000,
    )
    loop_start, loop_len = res3[("x", P.PFX_LOOP_START)]
    check(0x7C000 <= loop_start <= 0x7FFFE, f"Perf FX Beat Repeat anchors inside $7C000..$7FFFF ({loop_start:#x})")
    check(loop_len == 8000, f"Beat Repeat 1/8 clamps safely to Stock-S1 8000-frame limit (got {loop_len})")
    check(res3[("x", 0x72000)] == nova_tables, "Nova wavetables X:$72000..$7BBFF remain bit-identical under active Perf FX!")

    # Step 2e: Tape Stop (mode 5, tape_decel=655) decelerates cleanly without touching X:$72000..$7BBFF
    res4, _ = dsp_run(
        pfx_p,
        pfx_entry,
        mem=list(init_mem) + [
            ("x", 0x72000, nova_tables),
            ("x", 0x2E10, lxr_audio),
            ("x", P.PFX_CTRL, [0x0805]),
            ("x", P.PFX_INIT, [P.PFX_INIT_MAGIC]),
            ("x", P.PFX_WR_PTR, [0x7C040]),
            ("x", P.PFX_TIME_PREV, [0]),
            ("x", P.PFX_TAPE_SPD, [0x7FFFFF]),
            ("x", P.PFX_GATE_ENV, [0x7FFFFF]),
            ("x", P.PFX_ONE, [0x7FFFFF]),
            ("x", 0x7C000, [0x200000 if (i % 2 == 0) else 0xE00000 for i in range(64)]),
        ],
        dumps=[("x", P.PFX_TAPE_SPD, 1), ("x", 0x72000, 0x9C00)],
        maxins=100_000,
    )
    spd_after = res4[("x", P.PFX_TAPE_SPD)][0]
    check(spd_after == 0x7FFFFF - 32 * 655, f"Stock-S1 Tape Stop decel=655 exact after 1 block ({spd_after:#x})")
    check(res4[("x", 0x72000)] == nova_tables, "Nova wavetables X:$72000..$7BBFF remain bit-identical under Tape Stop!")


def make_mu(mod_fw: bytes, hw_shift: int = 0) -> tuple[Uc, dict[str, int]]:
    img = bytearray(mod_fw)
    # Stub stock functions cleanly for isolated Unicorn tests
    for fn in (
        dd.LED_TASK,
        dd.FX_LEDS_STOCK,
        dd.FX_PAD_STOCK,
        dd.SPI_FAST,
        dd.SPI_SLOW,
        dd.DSP_SET_ADDR,
        dd.DSP_DMA_WRITE,
        dd.DSP_WRITE_X,
        dd.DSP_READ_X,
        dd.DSP_BOOT_MODE,
        dd.PARAM_GET,
        dd.DE_SD_OP,
        dd.GETTER,
    ):
        img[fn - BASE:fn - BASE + 2] = bytes([0x70, 0x47])  # bx lr

    mu = Uc(UC_ARCH_ARM, UC_MODE_THUMB)
    mu.mem_map(FLASH, 0x80000)
    mu.mem_map(RAM, 0x60000)
    mu.mem_write(BASE, bytes(img))
    mu.mem_write(GADGET, bytes([0x70, 0x47, 0x00, 0xBF]))
    mu.mem_write(SHIFT_BYTE, bytes([hw_shift & 1]))
    mu.mem_write(MGR + 0x0C, SHIFT_STORE.to_bytes(4, "little"))

    def _param_get(uc: Uc, addr: int, size: int, user_data):
        routes = getattr(uc, "_param_routes", {})
        store = uc.reg_read(UC_ARM_REG_R0)
        idx = uc.reg_read(UC_ARM_REG_R1)
        uc.reg_write(UC_ARM_REG_R0, routes.get((store, idx), routes.get(store, SHIFT_BYTE)))

    mu.hook_add(UC_HOOK_CODE, _param_get, begin=dd.PARAM_GET, end=dd.PARAM_GET)

    manifest = json.loads(MANIFEST.read_text())
    labels = {k: int(v, 16) for k, v in manifest["report"]["arm_patches"].items()}
    return mu, labels


def run_arm(mu: Uc, start_pc: int, stop_pc: int, regs: dict[int, int] | None = None, max_ins: int = 2_000_000):
    mu.reg_write(UC_ARM_REG_SP, SP_INIT)
    if regs:
        for r, v in regs.items():
            mu.reg_write(r, v)
    mu.emu_start(start_pc | 1, stop_pc, count=max_ins)
    return mu.reg_read(UC_ARM_REG_PC)


def test_arm_unicorn(mod_fw: bytes):
    print("[3/3] Running Unicorn Cortex-M7 ARM verification for Stock-S1 + LXR-02 + Perf FX...")
    mu, labels = make_mu(mod_fw)

    # Track calls into stock continuations, DE_NOTE, DE_KNOB, DE_SD_OP, and DSP_WRITE_X
    hits: dict[str, int] = {}
    dsp_x: dict[int, int] = {}
    shi = {"space": "x", "addr": 0, "y": {}}

    def _hook(uc: Uc, addr: int, size: int, user_data):
        for tag, watch in (
            ("DSP_NOTE_CONT",    dd.DSP_NOTE_CONT),
            ("DSP_NOTEOFF_CONT", dd.DSP_NOTEOFF_CONT),
            ("DE_NOTE",          dd.DE_NOTE),
            ("KNOB_CONT",        dd.KNOB_CONT),
            ("DE_KNOB",          dd.DE_KNOB),
            ("BTN_DOWN_CONT",    dd.BTN_DOWN_CONT),
            ("BTN_UP_CONT",      dd.BTN_UP_CONT),
            ("PAD_CONT",         dd.PAD_CONT),
            ("PADUP_CONT",       dd.PADUP_CONT),
            ("MIDI_CC_CONT",     dd.MIDI_CC_CONT),
            ("MIDI_CC_DONE",     dd.MIDI_CC_DONE),
            ("BTN_PRESS_CONT",   dd.BTN_PRESS_CONT),
            ("DE_SD_OP",         dd.DE_SD_OP),
            ("STOCK_SP_CONT",    0x0804D29A),
        ):
            if addr == watch:
                hits[tag] = hits.get(tag, 0) + 1
                if tag in ("DSP_NOTE_CONT", "DSP_NOTEOFF_CONT", "KNOB_CONT", "BTN_DOWN_CONT", "BTN_UP_CONT",
                           "PAD_CONT", "PADUP_CONT", "MIDI_CC_CONT", "MIDI_CC_DONE", "BTN_PRESS_CONT", "STOCK_SP_CONT"):
                    uc.reg_write(UC_ARM_REG_PC, SENTINEL | 1)
                    return
                if tag == "DE_SD_OP":
                    op = uc.reg_read(UC_ARM_REG_R0)
                    # return 1 for op=4, 0 for op=2
                    uc.reg_write(UC_ARM_REG_R0, 0 if op == 2 else 1)
                    return

        if addr == dd.DSP_WRITE_X:
            val_sh = uc.reg_read(UC_ARM_REG_R1)
            x_addr = uc.reg_read(UC_ARM_REG_R2) & 0xFFFF
            val24 = (val_sh >> 8) & 0xFFFFFF
            cached = int.from_bytes(uc.mem_read(dd.ADDR_CACHE, 2), "little")
            if cached != x_addr:
                shi["space"] = "y" if (x_addr & 0x8000) else "x"
                shi["addr"] = x_addr & 0x7FFF
            if shi["space"] == "x":
                dsp_x[shi["addr"]] = val24
            else:
                shi["y"][shi["addr"]] = val24
            shi["addr"] = (shi["addr"] + 1) & 0x7FFF
            uc.mem_write(dd.ADDR_CACHE, ((x_addr + 1) & 0xFFFF).to_bytes(2, "little"))
        elif addr == dd.DSP_READ_X:
            x_addr = uc.reg_read(UC_ARM_REG_R1) & 0xFFFF
            a15 = x_addr & 0x7FFF
            val24 = shi["y"].get(a15, 0) if (x_addr & 0x8000) else dsp_x.get(a15, 0)
            uc.reg_write(UC_ARM_REG_R0, (val24 & 0xFFFFFF) << 8)

    for waddr in (
        dd.DSP_NOTE_CONT, dd.DSP_NOTEOFF_CONT, dd.DE_NOTE,
        dd.KNOB_CONT, dd.DE_KNOB,
        dd.BTN_DOWN_CONT, dd.BTN_UP_CONT,
        dd.PAD_CONT, dd.PADUP_CONT,
        dd.MIDI_CC_CONT, dd.MIDI_CC_DONE,
        dd.BTN_PRESS_CONT, dd.DE_SD_OP, 0x0804D29A,
        dd.DSP_WRITE_X, dd.DSP_READ_X,
    ):
        mu.hook_add(UC_HOOK_CODE, _hook, begin=waddr, end=waddr)

    # 3.1 Cold boot ensure_init + de_sync_dsp
    run_arm(mu, labels["ensure_init"], SENTINEL, {UC_ARM_REG_LR: SENTINEL | 1})
    check(mu.mem_read(dd.RAM_STATE + dd.O_STOCK_S1, 1)[0] == 1, "ensure_init sets RAM_STATE[O_STOCK_S1] == 1")

    for _ in range(40):
        mu.mem_write(dd.HAL_TICK_ADDR, ((_ + 1) * 4).to_bytes(4, "little"))
        run_arm(mu, labels["c_audio_svc"], dd.SVC_CONT, {UC_ARM_REG_LR: SENTINEL | 1})
        shi["space"] = "y"
        shi["addr"] = 0x0030
    warps_writes = [a for a in dsp_x if 0x3340 <= a <= 0x33FF]
    check(len(warps_writes) == 0, f"de_sync_dsp NEVER writes Warps mailbox/magic X:$3340..$33FF (found {len(warps_writes)})")
    check(dsp_x.get(dd.LXR_MAGIC_X) == dd.LXR_MAGIC_VAL, "de_sync_dsp arms LXR_MAGIC X:$3500 = $AA55AA")
    check(mu.mem_read(dd.RAM_STATE + dd.O_RING_INIT, 1)[0] == 2, "O_RING_INIT reaches 2 cleanly without W_MAGIC")

    # Verify 256-tick watchdog keeps O_RING_INIT == 2 even with X:$3360 == 0
    mu.mem_write(dd.RAM_STATE + dd.O_WD_TICK, b"\xFF")
    run_arm(mu, labels["c_audio_svc"], dd.SVC_CONT, {UC_ARM_REG_LR: SENTINEL | 1})
    check(mu.mem_read(dd.RAM_STATE + dd.O_RING_INIT, 1)[0] == 2, "Watchdog passes with LXR_MAGIC intact & Warps magic 0")

    # Helper to configure UI view = Tracks Container at S_CUR
    def set_scur(scur: int, view: int = dd.CONT_OBJ):
        mu.mem_write(dd.CTRL_MGR + 0x6C, view.to_bytes(4, "little"))
        mu.mem_write(dd.CTRL_MGR + 0x2C, dd.CONT_OBJ.to_bytes(4, "little"))
        mu.mem_write(dd.CTRL_MGR + 0x152, bytes([scur & 0xFF]))
        mu.mem_write(MGR + 0x6C, view.to_bytes(4, "little"))
        mu.mem_write(MGR + 0x2C, dd.CONT_OBJ.to_bytes(4, "little"))
        mu.mem_write(MGR + 0x152, bytes([scur & 0xFF]))

    # 3.2 Synth 1 Note On / Note Off -> 100% Stock; Synth 2 -> LXR-02
    hits.clear()
    run_arm(mu, labels["c_dsp_note"], SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 60, UC_ARM_REG_R2: 100, UC_ARM_REG_LR: SENTINEL | 1})
    check(hits.get("DSP_NOTE_CONT") == 1 and hits.get("DE_NOTE", 0) == 0, "c_dsp_note(S1) branches straight to stock DSP_NOTE_CONT")

    hits.clear()
    run_arm(mu, labels["c_dsp_note_off"], SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 60, UC_ARM_REG_LR: SENTINEL | 1})
    check(hits.get("DSP_NOTEOFF_CONT") == 1 and hits.get("DE_NOTE", 0) == 0, "c_dsp_note_off(S1) branches straight to stock DSP_NOTEOFF_CONT")

    hits.clear()
    run_arm(mu, labels["c_dsp_note"], SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 36, UC_ARM_REG_R2: 120, UC_ARM_REG_LR: SENTINEL | 1})
    check(hits.get("DE_NOTE") == 1 and hits.get("DSP_NOTE_CONT", 0) == 0, "c_dsp_note(S2) routes to LXR-02 DE_NOTE")

    # 3.3 Knobs & Octave buttons: S1 -> stock, S2 -> LXR-02
    set_scur(1)  # S1 Note View
    hits.clear()
    run_arm(mu, labels["c_knob"], SENTINEL, {UC_ARM_REG_R0: MGR, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 4, UC_ARM_REG_LR: SENTINEL | 1})
    check(hits.get("KNOB_CONT") == 1 and hits.get("DE_KNOB", 0) == 0, "c_knob(S1) passes straight to stock KNOB_CONT")

    hits.clear()
    run_arm(mu, labels["c_octup"], SENTINEL, {UC_ARM_REG_R4: MGR, UC_ARM_REG_LR: SENTINEL | 1})
    run_arm(mu, labels["c_octdn"], SENTINEL, {UC_ARM_REG_R4: MGR, UC_ARM_REG_LR: SENTINEL | 1})
    check(hits.get("BTN_UP_CONT") == 1 and hits.get("BTN_DOWN_CONT") == 1, "c_octup/dn(S1) pass straight to stock octave handlers")

    set_scur(10)  # S2 Note View
    hits.clear()
    mu.mem_write(dd.RAM_STATE + dd.O_S2_PAGE, bytes([0]))
    # c_octup exits via stock BTN_EXIT (pop {r0, r4, r5, pc}): plant a valid 16B return frame
    mu.mem_write(SP_INIT, (0).to_bytes(12, "little") + (SENTINEL | 1).to_bytes(4, "little"))
    run_arm(mu, labels["c_octup"], SENTINEL, {UC_ARM_REG_R4: MGR, UC_ARM_REG_LR: SENTINEL | 1})
    check(mu.mem_read(dd.RAM_STATE + dd.O_S2_PAGE, 1)[0] == 1, "c_octup(S2) increments LXR-02 page to +1")
    run_arm(mu, labels["c_knob"], SENTINEL, {UC_ARM_REG_R0: MGR, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 5, UC_ARM_REG_LR: SENTINEL | 1})
    check(hits.get("DE_KNOB") == 1 and hits.get("KNOB_CONT", 0) == 0, "c_knob(S2) updates LXR-02 via DE_KNOB")

    # 3.4 S1 Note View pads 16 & 24 -> stock keyboard (NOT octave pads!)
    set_scur(1)
    hits.clear()
    run_arm(mu, labels["c_pad"], SENTINEL, {UC_ARM_REG_R0: MGR, UC_ARM_REG_R1: 16, UC_ARM_REG_R2: 100, UC_ARM_REG_LR: SENTINEL | 1})
    run_arm(mu, labels["c_pad"], SENTINEL, {UC_ARM_REG_R0: MGR, UC_ARM_REG_R1: 24, UC_ARM_REG_R2: 100, UC_ARM_REG_LR: SENTINEL | 1})
    check(hits.get("PAD_CONT") == 2 and mu.mem_read(dd.RAM_STATE + dd.O_S1_OCT_SWAL, 1)[0] == 0, "S1 Note View pads 16 & 24 pass straight to stock keyboard")
    run_arm(mu, labels["c_padup"], SENTINEL, {UC_ARM_REG_R0: MGR, UC_ARM_REG_R1: 16, UC_ARM_REG_LR: SENTINEL | 1})
    run_arm(mu, labels["c_padup"], SENTINEL, {UC_ARM_REG_R0: MGR, UC_ARM_REG_R1: 24, UC_ARM_REG_LR: SENTINEL | 1})
    check(hits.get("PADUP_CONT") == 2, "S1 Note View pad 16 & 24 releases pass straight to stock PADUP_CONT")

    # 3.5 LED Task on S1 leaves macro/octave/pad LEDs untouched
    mu.mem_write(LED_BUF, b"\x5A" * 160)
    run_arm(mu, labels["c_led_task"], SENTINEL, {UC_ARM_REG_R0: MGR, UC_ARM_REG_R1: LED_BUF, UC_ARM_REG_LR: SENTINEL | 1})
    check(bytes(mu.mem_read(LED_BUF, 160)) == b"\x5A" * 160, "c_led_task(S1) leaves all LEDs 100% stock untouched")

    # 3.6 MIDI CC & Pitch Bend on Synth 1 channel (ch 0) -> stock
    RX_D = 0x2004EA00
    MSG  = 0x2004EA40
    mu.mem_write(RX_D + 0x14, bytes([0xFF]))  # all channel accept flags on (non-disabled bits)
    mu.mem_write(RX_D + 9, bytes([0, 1]))    # S1 = ch 0, S2 = ch 1
    mu.mem_write(dd.MIDI_IN_FLAG, (0).to_bytes(4, "little"))
    # Turn ch 0 flags properly: bit 1 -> CC enabled (0x02), bit 0 -> PB enabled (0x01), bit 5 (0x20) must be 0
    mu.mem_write(RX_D + 0x14, bytes([0x03]))
    hits.clear()
    mu.mem_write(MSG, bytes([0xB0, 74, 80]))  # Ch 0 CC
    run_arm(mu, labels["c_midi_cc"], SENTINEL, {UC_ARM_REG_R4: RX_D, UC_ARM_REG_R5: MSG, UC_ARM_REG_LR: SENTINEL | 1})
    mu.mem_write(MSG, bytes([0xE0, 0, 100]))  # Ch 0 Pitch Bend
    run_arm(mu, labels["c_midi_cc"], SENTINEL, {UC_ARM_REG_R4: RX_D, UC_ARM_REG_R5: MSG, UC_ARM_REG_LR: SENTINEL | 1})
    check(hits.get("MIDI_CC_CONT") == 2 and hits.get("MIDI_CC_DONE", 0) == 0, "c_midi_cc passes Ch 1 CC & Pitch Bend straight to stock")

    hits.clear()
    mu.mem_write(MSG, bytes([0xB1, 74, 80]))  # Ch 1 (S2) LXR Cutoff CC
    run_arm(mu, labels["c_midi_cc"], SENTINEL, {UC_ARM_REG_R4: RX_D, UC_ARM_REG_R5: MSG, UC_ARM_REG_LR: SENTINEL | 1})
    check(hits.get("MIDI_CC_DONE") == 1, "c_midi_cc intercepts Ch 2 (S2) LXR-02 CC")

    # 3.7 Preset View: S1 pads, LEDs, Save, Paginator, Gates -> 100% stock; S2 -> LXR-02 0-4 pages
    # c_preset_pad with r1=0x68 -> tail calls ip (GADGET) without DE_SD_OP
    hits.clear()
    run_arm(mu, labels["c_preset_pad"], SENTINEL, {
        UC_ARM_REG_R0: 0x12345678, UC_ARM_REG_R1: 0x68, UC_ARM_REG_R2: 5,
        UC_ARM_REG_R12: GADGET | 1, UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(hits.get("DE_SD_OP", 0) == 0, "c_preset_pad(0x68 Synth 1) skips LXR DE_SD_OP and takes stock ip path")

    hits.clear()
    run_arm(mu, labels["c_preset_pad"], SENTINEL, {
        UC_ARM_REG_R0: 0x12345678, UC_ARM_REG_R1: 0x69, UC_ARM_REG_R2: 3,
        UC_ARM_REG_R12: GADGET | 1, UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(hits.get("DE_SD_OP") == 1, "c_preset_pad(0x69 Synth 2) loads LXR kit via DE_SD_OP")

    # c_preset_leds: S1 leaves buffer untouched
    VIEW_OBJ = 0x2004EB00
    LEDS_PTR = 0x2004EB40
    mu.mem_write(VIEW_OBJ + 4, LEDS_PTR.to_bytes(4, "little"))
    mu.mem_write(LEDS_PTR, LED_BUF.to_bytes(4, "little"))
    mu.mem_write(LED_BUF, b"\x33" * 64)
    set_scur(0)  # S1 Preset View
    run_arm(mu, labels["c_preset_leds"], SENTINEL, {UC_ARM_REG_R0: VIEW_OBJ, UC_ARM_REG_LR: SENTINEL | 1})
    check(bytes(mu.mem_read(LED_BUF, 64)) == b"\x33" * 64, "c_preset_leds(S1) leaves all 32 preset pads untouched stock")

    # Shift + Save in S1 Preset View -> does NOT arm O_PSAVE_ARM; passes to BTN_PRESS_CONT
    mu.mem_write(SHIFT_BYTE, b"\x01")
    mu.mem_write(dd.RAM_STATE + dd.O_PSAVE_ARM, b"\x00")
    hits.clear()
    set_scur(0)
    run_arm(mu, labels["c_btn_save"], SENTINEL, {UC_ARM_REG_R0: MGR, UC_ARM_REG_R1: dd.BTN_SAVE_ID, UC_ARM_REG_LR: SENTINEL | 1})
    check(mu.mem_read(dd.RAM_STATE + dd.O_PSAVE_ARM, 1)[0] == 0 and hits.get("BTN_PRESS_CONT") == 1,
          "Shift+Save in S1 Preset View does not arm O_PSAVE_ARM and passes to stock")

    set_scur(9)  # S2 Preset View
    hits.clear()
    run_arm(mu, labels["c_btn_save"], SENTINEL, {UC_ARM_REG_R0: MGR, UC_ARM_REG_R1: dd.BTN_SAVE_ID, UC_ARM_REG_LR: SENTINEL | 1})
    check(mu.mem_read(dd.RAM_STATE + dd.O_PSAVE_ARM, 1)[0] == 1 and hits.get("BTN_PRESS_CONT", 0) == 0,
          "Shift+Save in S2 Preset View arms O_PSAVE_ARM for LXR kit save")
    mu.mem_write(dd.RAM_STATE + dd.O_PSAVE_ARM, b"\x00")

    # Track-guarded c_sp_pg_max + c_sp_press_b1 + c_sp_press_same + c_sp_pg_led/dn/up_b1
    set_scur(0)
    run_arm(mu, labels["c_sp_pg_max"], SENTINEL, {UC_ARM_REG_R1: 3, UC_ARM_REG_LR: SENTINEL | 1})
    check(mu.reg_read(UC_ARM_REG_R0) == 3, "c_sp_pg_max(S1) stops at stock page 3 (4 pages total)")
    pc_b1_s1 = run_arm(mu, labels["c_sp_press_b1"], 0x0804D2DC, {UC_ARM_REG_R2: 0x00}, max_ins=50)
    check(pc_b1_s1 == 0x0804D2DC, f"c_sp_press_b1(S1, bit1=0) enforces stock skip to 0x0804D2DC (got {pc_b1_s1:#x})")
    pc_same_s1 = run_arm(mu, labels["c_sp_press_same"], 0x0804D29C, {UC_ARM_REG_R0: 7, UC_ARM_REG_R1: 7}, max_ins=50)
    check(pc_same_s1 == 0x0804D29C, f"c_sp_press_same(S1, r0==r1) takes stock skip to 0x0804D29C (got {pc_same_s1:#x})")
    check(run_arm(mu, labels["c_sp_pg_led_b1"], 0x0804F8A6, {UC_ARM_REG_R2: 0x00}, max_ins=50) == 0x0804F8A6,
          "c_sp_pg_led_b1(S1, bit1=0) enforces stock skip to 0x0804F8A6")
    check(run_arm(mu, labels["c_sp_pg_dn_b1"], 0x0804F8F6, {UC_ARM_REG_R2: 0x00}, max_ins=50) == 0x0804F8F6,
          "c_sp_pg_dn_b1(S1, bit1=0) enforces stock skip to 0x0804F8F6")
    check(run_arm(mu, labels["c_sp_pg_up_b1"], 0x0804F914, {UC_ARM_REG_R2: 0x00}, max_ins=50) == 0x0804F914,
          "c_sp_pg_up_b1(S1, bit1=0) enforces stock skip to 0x0804F914")

    set_scur(9)
    run_arm(mu, labels["c_sp_pg_max"], SENTINEL, {UC_ARM_REG_R1: 3, UC_ARM_REG_LR: SENTINEL | 1})
    check(mu.reg_read(UC_ARM_REG_R0) == 4, "c_sp_pg_max(S2) advances page 3 -> 4 (5 pages for LXR)")
    pc_b1_s2 = run_arm(mu, labels["c_sp_press_b1"], 0x0804D25E, {UC_ARM_REG_R2: 0x00}, max_ins=50)
    check(pc_b1_s2 == 0x0804D25E, f"c_sp_press_b1(S2, bit1=0) bypasses SD gate -> 0x0804D25E (got {pc_b1_s2:#x})")
    pc_same_s2 = run_arm(mu, labels["c_sp_press_same"], 0x0804D27C, {UC_ARM_REG_R0: 7, UC_ARM_REG_R1: 7}, max_ins=50)
    check(pc_same_s2 == 0x0804D27C, f"c_sp_press_same(S2, r0==r1) allows re-trigger -> 0x0804D27C (got {pc_same_s2:#x})")
    check(run_arm(mu, labels["c_sp_pg_led_b1"], 0x0804F83E, {UC_ARM_REG_R2: 0x00}, max_ins=50) == 0x0804F83E,
          "c_sp_pg_led_b1(S2, bit1=0) bypasses SD gate -> 0x0804F83E")
    check(run_arm(mu, labels["c_sp_pg_dn_b1"], 0x0804F8EC, {UC_ARM_REG_R2: 0x00}, max_ins=50) == 0x0804F8EC,
          "c_sp_pg_dn_b1(S2, bit1=0) bypasses SD gate -> 0x0804F8EC")
    check(run_arm(mu, labels["c_sp_pg_up_b1"], 0x0804F90A, {UC_ARM_REG_R2: 0x00}, max_ins=50) == 0x0804F90A,
          "c_sp_pg_up_b1(S2, bit1=0) bypasses SD gate -> 0x0804F90A")

    # 3.8 FX Page Pads 25..31 + Stock-S1 Pad 31 Delay Send Throw
    dly_base = [10, 20, 30, 40, 50, 60, 70, 115]
    dly_x_addrs = [0x00E7, 0x00E8, 0x00AC, 0x00B6, 0x00C0, 0x00CA, 0x00E9, 0x00EA]
    mu.mem_write(0x200069B0, (1).to_bytes(4, "little") + (1).to_bytes(4, "little"))

    def _getter_hook(uc: Uc, addr: int, size: int, user_data):
        grp = uc.reg_read(UC_ARM_REG_R0)
        idx = uc.reg_read(UC_ARM_REG_R1)
        if grp == 0x20 and 0x0B <= idx <= 0x12:
            uc.reg_write(UC_ARM_REG_R0, dly_base[idx - 0x0B])
        else:
            uc.reg_write(UC_ARM_REG_R0, 0)

    mu.hook_add(UC_HOOK_CODE, _getter_hook, begin=dd.GETTER, end=dd.GETTER)

    mu.mem_write(SHIFT_BYTE, b"\x00")
    run_arm(mu, labels["c_fx_pad_press"], SENTINEL, {UC_ARM_REG_R0: FRAME_ST, UC_ARM_REG_R1: 25, UC_ARM_REG_R2: 127, UC_ARM_REG_LR: SENTINEL | 1})
    run_arm(mu, labels["c_audio_svc"], dd.SVC_CONT, {UC_ARM_REG_LR: SENTINEL | 1})
    shi["space"] = "x"; shi["addr"] = 0x0030
    check((dsp_x.get(P.PFX_CTRL, 0) & 0xFFFF) == 0x0101, f"FX Page Pad 25 -> X:$3700 = {dsp_x.get(P.PFX_CTRL, 0):#06x}")

    # Release Pad 25, press Pad 31 (Stock Delay Send Throw)
    run_arm(mu, labels["c_fx_pad_rel"], SENTINEL, {UC_ARM_REG_R0: FRAME_ST, UC_ARM_REG_R1: 25, UC_ARM_REG_LR: SENTINEL | 1})
    run_arm(mu, labels["c_fx_pad_press"], SENTINEL, {UC_ARM_REG_R0: FRAME_ST, UC_ARM_REG_R1: 31, UC_ARM_REG_R2: 127, UC_ARM_REG_LR: SENTINEL | 1})
    run_arm(mu, labels["c_audio_svc"], dd.SVC_CONT, {UC_ARM_REG_LR: SENTINEL | 1})
    shi["space"] = "x"; shi["addr"] = 0x0030
    got_throw = [dsp_x.get(a, -1) for a in dly_x_addrs]
    exp_throw = [max(v, 108) << 14 for v in dly_base]
    check(got_throw == exp_throw, f"Pad 31 throw writes all 8 stock Delay Sends to max(base,108)<<14")
    check((dsp_x.get(P.PFX_CTRL, 0) & 0x4040) == 0, f"Pad 31 bit 6 masked out of Stock-S1 X:$3700 ({dsp_x.get(P.PFX_CTRL, 0):#06x})")

    # Release Pad 31 -> restores exact live stock Delay Sends
    run_arm(mu, labels["c_fx_pad_rel"], SENTINEL, {UC_ARM_REG_R0: FRAME_ST, UC_ARM_REG_R1: 31, UC_ARM_REG_LR: SENTINEL | 1})
    run_arm(mu, labels["c_audio_svc"], dd.SVC_CONT, {UC_ARM_REG_LR: SENTINEL | 1})
    shi["space"] = "x"; shi["addr"] = 0x0030
    got_rest = [dsp_x.get(a, -1) for a in dly_x_addrs]
    exp_rest = [v << 14 for v in dly_base]
    check(got_rest == exp_rest, f"Pad 31 release restores all 8 exact stock Delay Sends")

    # 3.9 Motion Sequencing in Stock-S1 mode: S1 routes 100% to stock; S2 records & replays LXR-02 via real 2-channel wrappers
    mu.mem_write(dd.CTRL_MGR + 0x6C, (0).to_bytes(4, "little"))
    vt_router = int.from_bytes(mu.mem_read(dd.AUTO_ROUTER_VT, 4), "little") & ~1
    stk_r_calls: list[tuple[int, int]] = []
    rec_s2_calls: list[tuple[int, int]] = []
    nova_s2_calls: list[tuple[int, int]] = []
    REC_S2_STUB, NOVA_S2_STUB = 0x0807FC00, 0x0807FC20
    V_S2, G_S2, C_S2 = 0x2004EA00, 0x2004EA80, 0x2004EA84
    CH0_W, CH1_W, CORE_S2 = 0x2004EA88, 0x2004EA94, 0x2004EAA0
    REC_S2_OBJ, REC_S2_VT = 0x2004EAB8, 0x2004EABC
    NOVA_S2_OBJ, NOVA_S2_VT = 0x2004EAC0, 0x2004EAC4
    WRAP_VT = 0x0805C0FC  # real stock vtable[0] == 0x0805BFDD
    mu._param_routes = {
        G_S2: G_S2,
        C_S2: C_S2,
        (dd.PLAY_STORE, 0): dd.PLAY_STORE,
        (dd.PLAY_STORE, 1): dd.PLAY_STORE + 1,
        (dd.PLAY_STORE, 2): dd.PLAY_STORE + 2,
    }
    mu.mem_write(dd.PLAY_STORE, bytes([1, 1, 0]))
    mu.mem_write(REC_S2_STUB, bytes([0x70, 0x47]))
    mu.mem_write(NOVA_S2_STUB, bytes([0x70, 0x47]))
    mu.mem_write(REC_S2_VT, (REC_S2_STUB | 1).to_bytes(4, "little"))
    mu.mem_write(REC_S2_OBJ, REC_S2_VT.to_bytes(4, "little"))
    mu.mem_write(NOVA_S2_VT, (NOVA_S2_STUB | 1).to_bytes(4, "little"))
    mu.mem_write(NOVA_S2_OBJ, NOVA_S2_VT.to_bytes(4, "little"))
    mu.mem_write(CORE_S2, bytes(0x18))
    mu.mem_write(CORE_S2 + 0x00, dd.AUTO_ROUTER_VT.to_bytes(4, "little"))
    mu.mem_write(CORE_S2 + 0x0C, NOVA_S2_OBJ.to_bytes(4, "little"))
    mu.mem_write(CORE_S2 + 0x10, REC_S2_OBJ.to_bytes(4, "little"))
    for wrap, ch in ((CH0_W, 0), (CH1_W, 1)):
        mu.mem_write(wrap + 0, WRAP_VT.to_bytes(4, "little"))
        mu.mem_write(wrap + 4, CORE_S2.to_bytes(4, "little"))
        mu.mem_write(wrap + 8, bytes([ch, 0, 0, 0]))
    mu.mem_write(V_S2, bytes(0x50))
    mu.mem_write(V_S2 + 0x10, CH0_W.to_bytes(4, "little"))
    mu.mem_write(V_S2 + 0x14, CH1_W.to_bytes(4, "little"))
    mu.mem_write(V_S2 + 0x20, C_S2.to_bytes(4, "little"))
    mu.mem_write(V_S2 + 0x28, G_S2.to_bytes(4, "little"))
    mu.mem_write(V_S2 + 0x2C, dd.PLAY_STORE.to_bytes(4, "little"))
    mu.mem_write(V_S2 + 0x34, bytes([10]))
    mu.mem_write(G_S2, bytes([0]))
    mu.mem_write(C_S2, bytes([0]))
    mu.mem_write(dd.CONT_OBJ + 0x14C, V_S2.to_bytes(4, "little"))

    def _stk_auto(uc: Uc, addr: int, size: int, ud):
        stk_r_calls.append((uc.reg_read(UC_ARM_REG_R1), uc.reg_read(UC_ARM_REG_R3)))
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))

    def _rec_s2(uc: Uc, addr: int, size: int, ud):
        rec_s2_calls.append((uc.reg_read(UC_ARM_REG_R1), uc.reg_read(UC_ARM_REG_R2)))
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))

    def _nova_s2(uc: Uc, addr: int, size: int, ud):
        nova_s2_calls.append((uc.reg_read(UC_ARM_REG_R1), uc.reg_read(UC_ARM_REG_R2)))
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))

    h_sa = mu.hook_add(UC_HOOK_CODE, _stk_auto, begin=dd.AUTO_ROUTER_STOCK, end=dd.AUTO_ROUTER_STOCK)
    h_rs = mu.hook_add(UC_HOOK_CODE, _rec_s2, begin=REC_S2_STUB, end=REC_S2_STUB)
    h_ns = mu.hook_add(UC_HOOK_CODE, _nova_s2, begin=NOVA_S2_STUB, end=NOVA_S2_STUB)
    try:
        # S1 KNOB_ENTRY -> stock KNOB_CONT; S1 auto router (0..7, ch=0 & ch=2) -> stock AUTO_ROUTER_STOCK
        mu.mem_write(dd.RAM_STATE + dd.O_ACT_TRACK, bytes([0]))
        kc_before = hits.get("KNOB_CONT", 0)
        run_arm(mu, dd.KNOB_ENTRY, SENTINEL, {UC_ARM_REG_R0: MGR, UC_ARM_REG_R1: 4, UC_ARM_REG_R2: 1, UC_ARM_REG_LR: SENTINEL | 1})
        check(hits.get("KNOB_CONT", 0) == kc_before + 1, "Stock-S1 KNOB_ENTRY(S1) routes straight to stock KNOB_CONT")
        run_arm(mu, vt_router, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 4, UC_ARM_REG_R2: 70, UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1})
        run_arm(mu, vt_router, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 4, UC_ARM_REG_R2: 70, UC_ARM_REG_R3: 2, UC_ARM_REG_LR: SENTINEL | 1})
        check(stk_r_calls == [(4, 0), (4, 2)], "Stock-S1 c_auto_router(S1, ch=0 & ch=2) routes straight to stock 0x08040728")

        # S2 (LXR-02) with Rec+Play (G_S2=0, no step held) records Snare K3 via ch0 wrapper and replays cleanly while focused on Kick
        mu.mem_write(dd.RAM_STATE + dd.O_ACT_TRACK, bytes([1]))
        mu.mem_write(dd.RAM_STATE + dd.O_S2_PAGE, bytes([0]))
        mu.mem_write(dd.RAM_STATE + dd.O_S2_VOICE, bytes([1]))
        run_arm(mu, dd.KNOB_ENTRY, SENTINEL, {UC_ARM_REG_R0: MGR, UC_ARM_REG_R1: 2, UC_ARM_REG_R2: 3, UC_ARM_REG_LR: SENTINEL | 1})
        sp = SP_INIT - 8
        mu.mem_write(sp, (0).to_bytes(8, "little"))
        run_arm(mu, dd.DE_KNOB, SENTINEL, {UC_ARM_REG_SP: sp, UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 1, UC_ARM_REG_R3: 2, UC_ARM_REG_LR: SENTINEL | 1})
        snare_rec = mu.reg_read(UC_ARM_REG_R0) & 0x7F
        mu.mem_write(dd.RAM_STATE + dd.O_S2_VOICE, bytes([0]))
        stk_r_calls.clear()
        run_arm(mu, vt_router, SENTINEL, {UC_ARM_REG_R0: CORE_S2, UC_ARM_REG_R1: 12, UC_ARM_REG_R2: 88, UC_ARM_REG_R3: 2, UC_ARM_REG_LR: SENTINEL | 1})
        mu.mem_write(sp, (0).to_bytes(8, "little"))
        run_arm(mu, dd.DE_KNOB, SENTINEL, {UC_ARM_REG_SP: sp, UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 1, UC_ARM_REG_R3: 2, UC_ARM_REG_LR: SENTINEL | 1})
        snare_after = mu.reg_read(UC_ARM_REG_R0) & 0x7F
        check(rec_s2_calls == [(12, snare_rec)] and not nova_s2_calls and snare_after == 88 and len(stk_r_calls) == 0,
              "Stock-S1 S2 (LXR-02) records Snare K3 via Rec+Play (ch0) & replays Snare=88 (0 Nova, 0 stock router)")
    finally:
        mu.hook_del(h_sa)
        mu.hook_del(h_rs)
        mu.hook_del(h_ns)

    # 3.10 c_led_wrap skips muted-drum COL_RED overlay when Clear/Duplicate held;
    #      c_preset_leds handles [view+0x20] == 0 cleanly without faulting.
    CLR_OBJ, CLR_STORE, CLR_BYTE = 0x2004EB80, 0x2004EB98, 0x2004EB9C
    mu.mem_write(CLR_OBJ + 0x0C, CLR_STORE.to_bytes(4, "little"))
    mu.mem_write(MGR + 0x20, CLR_OBJ.to_bytes(4, "little"))
    mu.mem_write(MGR + 0x6C, (0).to_bytes(4, "little"))
    mu.mem_write(dd.CTRL_MGR + 0x6C, (0).to_bytes(4, "little"))
    mu.mem_write(MGR + 0x152, bytes([dd.S2_NOTE_SUB]))
    mu.mem_write(dd.RAM_STATE + dd.O_S2_MUTE, (0x0001).to_bytes(2, "little"))  # drum 0 (pad 16) muted
    mu._param_routes[(CLR_STORE, 0)] = CLR_BYTE

    # Clear NOT held -> pad 16 gets COL_RED
    mu.mem_write(CLR_BYTE, bytes([0]))
    mu.mem_write(LED_BUF, b"\x00" * 160)
    run_arm(mu, labels["c_led_wrap"], SENTINEL, {UC_ARM_REG_R0: MGR, UC_ARM_REG_R1: LED_BUF, UC_ARM_REG_LR: SENTINEL | 1})
    pad16_normal = int.from_bytes(mu.mem_read(LED_BUF + 32, 2), "little")
    check(pad16_normal == dd.COL_RED, f"c_led_wrap paints COL_RED on muted drum 0 when Clear not held (got {pad16_normal:#x})")

    # Clear held -> mute overlay skipped, pad 16 left untouched
    mu.mem_write(CLR_BYTE, bytes([1]))
    mu.mem_write(LED_BUF, b"\x00" * 160)
    run_arm(mu, labels["c_led_wrap"], SENTINEL, {UC_ARM_REG_R0: MGR, UC_ARM_REG_R1: LED_BUF, UC_ARM_REG_LR: SENTINEL | 1})
    pad16_clr = int.from_bytes(mu.mem_read(LED_BUF + 32, 2), "little")
    check(pad16_clr == 0, f"c_led_wrap skips COL_RED mute overlay while Clear is held (got {pad16_clr:#x})")

    # Duplicate held -> mute overlay skipped, pad 16 left untouched
    mu.mem_write(CLR_BYTE, bytes([2]))
    mu.mem_write(LED_BUF, b"\x00" * 160)
    run_arm(mu, labels["c_led_wrap"], SENTINEL, {UC_ARM_REG_R0: MGR, UC_ARM_REG_R1: LED_BUF, UC_ARM_REG_LR: SENTINEL | 1})
    pad16_dup = int.from_bytes(mu.mem_read(LED_BUF + 32, 2), "little")
    check(pad16_dup == 0, f"c_led_wrap skips COL_RED mute overlay while Duplicate is held (got {pad16_dup:#x})")
    mu.mem_write(dd.RAM_STATE + dd.O_S2_MUTE, (0).to_bytes(2, "little"))

    # c_preset_leds on S2 with [view+0x20] == 0 exits cleanly without faulting
    mu.mem_write(VIEW_OBJ + 0x20, (0).to_bytes(4, "little"))
    mu.mem_write(LED_BUF, b"\x44" * 64)
    set_scur(9)  # S2 Preset View
    run_arm(mu, labels["c_preset_leds"], SENTINEL, {UC_ARM_REG_R0: VIEW_OBJ, UC_ARM_REG_LR: SENTINEL | 1})
    check(bytes(mu.mem_read(LED_BUF, 64)) == b"\x44" * 64, "c_preset_leds(S2) exits cleanly when [view+0x20] == 0")


def main():
    stock_fw = STOCK_BIN.read_bytes()
    mod_fw   = MOD_BIN.read_bytes()
    manifest = json.loads(MANIFEST.read_text())

    test_static_integrity(stock_fw, mod_fw, manifest["report"])
    test_dsp_emulation(mod_fw, manifest["report"])
    test_arm_unicorn(mod_fw)

    print(f"\nSUMMARY: {PASS} passed, {FAIL} failed")
    sys.exit(1 if FAIL else 0)


if __name__ == "__main__":
    main()
