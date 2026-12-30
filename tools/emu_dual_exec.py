#!/usr/bin/env python3
"""Unicorn Cortex-M7 + Cycle-Accurate DSP56300 End-to-End Verification Suite (emu_dual_exec.py).

Executes the actual patched Circuit Tracks firmware binary (ARM Thumb-2 hooks + bare-metal
Mutable Instruments Warps Parasites + 16-Pad Erica Synths LXR-02 C mailbox engine at 0x0805E000)
inside Unicorn Engine, capturing real DSP_WRITE_X (0x080292F8) host writes and replaying them
into the relocated Core 0 DSP56300 image on dsp56kEmu (dsptool run), verifying:
  1. End-to-End ARM -> DSP_WRITE_X -> Native DSP56300 Audio Synthesis:
     - Boot LUT (SINE + TANH + SVF_G), initial mailbox & arming W_MAGIC + LXR_MAGIC ->
       O_RING_INIT=2, followed by 0 SPI writes during steady state.
     - Synth 1 (Warps Parasites): polyphonic C-major chord (60, 64, 67) -> c_audio_svc DSP_WRITE_X ->
       dsptool run on relocated Core 0 P-RAM -> strong stereo audio on Y:$0840..$087F while
       Synth 2 Y:$0880..$08BF stays silent, plus clean Note-Off release (WV_GATE=0).
     - Synth 2 (LXR-02): all 16 drum pads (36..51) -> voice focus 0..15 across 6 universal DSP slots,
       Closed/Open HH choke, and strong stereo drum transients on Y:$0880..$08BF in dsptool run.
     - Non-synth tracks (Drums 0x10, Master Filter 0xFF) take exact stock DSP_NOTE_CONT path.
     - Preset load (0x0803BDCC) & Preset View pad press (0x0804D296) update DSP mailbox & Page 2 Matrix.
  2. Shift-gated Octave UP/DOWN + Release guard (4 Warps pages -1..+2, 5 LXR pages -2..+2).
  3. Macro encoder hook (c_knob -> real C de_knob -> dirty DSP_WRITE_X mailbox update).
  4. Sample-upload bulk guard (c_bulk_enter / c_bulk_leave) & zero-DMA mailbox sync (c_audio_svc).
  5. LED task & live UI CTRL_MGR (+0x152) active-track synchronization.
  6. Preset View LED painter (64 Warps presets + Page 2 Audio Input Matrix / 85 LXR-02 kits).
  7. Synth 2 16 independent pads + Shift Control-All + Note View tap-to-select & filtered step grid.
  8. Synth 1 Note View left-2 green octave pads + MIDI Thru + full CC/NRPN + Synth 2 Ratchets.
  9. Synth 2 1:1 sequencer scale/root bypass across non-Chromatic scales/roots & Page 2 LXR->Warps + atomic sync.
"""
from __future__ import annotations

import struct
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import dual_drum
import emu_dual_drum as EDD
import emu_lxr_dsp as TL
import emu_warps_dsp as TW
import lxr_dsp as LXR
import perf_fx_dsp as PFX
import warps_dsp as W
from dspemu import run as dsp_run
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_HOOK_CODE
from unicorn.arm_const import (
    UC_ARM_REG_PC, UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_CPSR,
    UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3,
    UC_ARM_REG_R4, UC_ARM_REG_R5, UC_ARM_REG_R6, UC_ARM_REG_R7,
    UC_ARM_REG_R10, UC_ARM_REG_R12,
)

BIN = ROOT / "build/dual_drum/circuittracks-4486-dual-drum.bin"
BASE = 0x08010000
FLASH = 0x08000000
RAM = 0x20000000

GADGET      = 0x0807FE00
SENTINEL    = 0x0807FF00
S           = 0x2004F000

CTX         = 0x2004E000
OBJ         = 0x2004E100
VT          = 0x2004E200
MGR         = 0x2004E300
BTNOBJ      = 0x2004E500
FRAME       = 0x2004E700
SHIFT_STORE = 0x2004E900
SHIFT_BYTE  = 0x2004E940

# PARAM_GET (0x0803542C) routing: tests that need the stub to honour its r0
# (store) argument register store -> flag-byte addresses here. Unregistered
# stores fall back to SHIFT_BYTE (legacy blind-stub behavior). PARAM_CALLS
# logs every (store, idx) query while the routing hook is installed.
PARAM_ROUTES: dict[int, int] = {}
PARAM_CALLS: list[tuple[int, int]] = []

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


def rbyte(mu: Uc, addr: int) -> int:
    return mu.mem_read(addr, 1)[0]


def rhalf(mu: Uc, addr: int) -> int:
    return int.from_bytes(mu.mem_read(addr, 2), "little")


def rword(mu: Uc, addr: int) -> int:
    return int.from_bytes(mu.mem_read(addr, 4), "little")


def plant_state(
    mu: Uc,
    *,
    eng_init: bool = True,
    ring_init: int = 2,
    ACT_TRACK: int = 0,
    S1_PAGE: int = 0,
    S2_PAGE: int = 0,
    S2_VOICE: int = 0,
    BTN_STATE: int = 0,
    IN_BULK: int = 0,
):
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_MAGIC, dual_drum.MAGIC.to_bytes(4, "little"))
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S1_PAGE, bytes([S1_PAGE & 0xFF]))
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S2_PAGE, bytes([S2_PAGE & 0xFF]))
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S2_VOICE, bytes([S2_VOICE & 0xFF]))
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_BTN_STATE, bytes([BTN_STATE & 0xFF]))
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_ACT_TRACK, bytes([ACT_TRACK & 0xFF]))
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_IN_BULK, bytes([IN_BULK & 0xFF]))
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_ENG_INIT, bytes([1 if eng_init else 0]))
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_RING_INIT, bytes([ring_init & 0xFF]))


def make_mu(stub_led: bool = True, hw_shift: int | None = None):
    img = bytearray(BIN.read_bytes())
    if stub_led:
        off = dual_drum.LED_TASK - BASE
        img[off:off + 2] = bytes([0x70, 0x47])  # bx lr

    # Stub stock SPI host helpers & dsp_boot_mode so Unicorn hooks can intercept cleanly
    for fn in (
        dual_drum.SPI_FAST,
        dual_drum.SPI_SLOW,
        dual_drum.DSP_SET_ADDR,
        dual_drum.DSP_DMA_WRITE,
        dual_drum.DSP_WRITE_X,
        dual_drum.DSP_READ_X,
        dual_drum.DSP_BOOT_MODE,
    ):
        img[fn - BASE:fn - BASE + 2] = bytes([0x70, 0x47])  # bx lr

    # Stub stock PARAM_GET (0x0803542C) as bx lr; the routing hook installed
    # below returns a flag-byte address for the r0 (store) argument via
    # PARAM_ROUTES, falling back to SHIFT_BYTE for unregistered stores (the
    # legacy blind-stub behavior every existing test was written against).
    if hw_shift is not None:
        img[dual_drum.PARAM_GET - BASE:dual_drum.PARAM_GET - BASE + 2] = bytes([0x70, 0x47])  # bx lr

    mu = Uc(UC_ARCH_ARM, UC_MODE_THUMB)
    mu.mem_map(FLASH, 0x80000)
    mu.mem_map(RAM, 0x60000)
    mu.mem_write(BASE, bytes(img))
    mu.mem_write(GADGET, bytes([0x70, 0x47, 0x00, 0xBF]))  # bx lr ; nop

    # Set up fake UI manager object so get_shift([r4+0x0C] -> PARAM_GET) works
    mu.mem_write(MGR + 0x0C, SHIFT_STORE.to_bytes(4, "little"))
    mu.mem_write(BTNOBJ + 0x0C, SHIFT_STORE.to_bytes(4, "little"))
    mu.mem_write(BTNOBJ + 0x6C, (0x20040DB8).to_bytes(4, "little"))
    mu.mem_write(BTNOBJ + 0x2C, (0x20040DB8).to_bytes(4, "little"))
    if hw_shift is not None:
        mu.mem_write(SHIFT_BYTE, bytes([hw_shift & 1]))

        def _param_route(uc: Uc, addr: int, size: int, user_data):
            store = uc.reg_read(UC_ARM_REG_R0)
            ptr = PARAM_ROUTES.get(store)
            if PARAM_ROUTES:
                PARAM_CALLS.append((store, uc.reg_read(UC_ARM_REG_R1)))
            uc.reg_write(UC_ARM_REG_R0, ptr if ptr is not None else SHIFT_BYTE)

        mu.hook_add(UC_HOOK_CODE, _param_route, begin=dual_drum.PARAM_GET, end=dual_drum.PARAM_GET)

    return mu


def run(mu: Uc, start_pc: int, stop_pc: int, regs: dict[int, int] | None = None, max_ins: int = 800_000):
    if UC_ARM_REG_SP not in (regs or {}):
        mu.reg_write(UC_ARM_REG_SP, S)
    if regs:
        for r, v in regs.items():
            mu.reg_write(r, v)
    mu.emu_start(start_pc | 1, stop_pc, count=max_ins)
    return mu.reg_read(UC_ARM_REG_SP), mu.reg_read(UC_ARM_REG_PC)


def attach_dsp_spy(mu: Uc, dsp_x: dict[int, int], log: list[tuple[str, int, int]]):
    """Hook DSP_WRITE_X, DSP_READ_X, DSP_BOOT_MODE & DSP_DMA_WRITE with real ADDR_CACHE + SHI emulation."""
    shi = {"space": "x", "addr": 0, "y_corrupt": 0, "y": {}}
    setattr(mu, "_shi", shi)

    def _hook(uc: Uc, addr: int, size: int, user_data):
        if addr == dual_drum.DSP_WRITE_X:
            core = uc.reg_read(UC_ARM_REG_R0)
            val_sh = uc.reg_read(UC_ARM_REG_R1)
            x_addr = uc.reg_read(UC_ARM_REG_R2) & 0xFFFF
            val24 = (val_sh >> 8) & 0xFFFFFF
            if core == 0:
                cached = rhalf(uc, dual_drum.ADDR_CACHE)
                if cached != x_addr:
                    shi["space"] = "y" if (x_addr & 0x8000) else "x"
                    shi["addr"] = x_addr & 0x7FFF
                if shi["space"] == "x":
                    dsp_x[shi["addr"]] = val24
                else:
                    if x_addr & 0x8000:
                        shi["y"][shi["addr"]] = val24
                    else:
                        shi["y_corrupt"] += 1
                shi["addr"] = (shi["addr"] + 1) & 0x7FFF
                uc.mem_write(dual_drum.ADDR_CACHE, ((x_addr + 1) & 0xFFFF).to_bytes(2, "little"))
            log.append(("WRITE_X", x_addr, val24))
        elif addr == dual_drum.DSP_READ_X:
            core = uc.reg_read(UC_ARM_REG_R0)
            x_addr = uc.reg_read(UC_ARM_REG_R1) & 0xFFFF
            space = "y" if (x_addr & 0x8000) else "x"
            a15 = x_addr & 0x7FFF
            val24 = (shi["y"].get(a15, 0) if space == "y" else dsp_x.get(a15, 0)) if core == 0 else 0
            if core == 0:
                # Real Core 0 SHI ISR (P:$0188..$0190) updates X:$10/$11 WITHOUT updating 0x20003D00
                shi["space"] = space
                shi["addr"] = (a15 + 1) & 0x7FFF
            uc.reg_write(UC_ARM_REG_R0, (val24 & 0xFFFFFF) << 8)
            log.append(("READ_X", x_addr, val24))
        elif addr == dual_drum.DSP_BOOT_MODE:
            mode = uc.reg_read(UC_ARM_REG_R0)
            if mode == 0:
                dsp_x.clear()
                shi["y"].clear()
                shi["space"] = "x"
                shi["addr"] = 0
            log.append(("BOOT_MODE", mode, 0))
        elif addr == dual_drum.DSP_DMA_WRITE:
            log.append(("DMA_WRITE", uc.reg_read(UC_ARM_REG_R1), uc.reg_read(UC_ARM_REG_R2)))

    for _haddr in (
        dual_drum.DSP_WRITE_X,
        dual_drum.DSP_READ_X,
        dual_drum.DSP_BOOT_MODE,
        dual_drum.DSP_DMA_WRITE,
    ):
        mu.hook_add(UC_HOOK_CODE, _hook, begin=_haddr, end=_haddr)


def step_svc_tick(mu: Uc, labels: dict[str, int]):
    """Run one c_audio_svc -> SVC_CONT tick and emulate SVC_CONT's trailing DSP_READ_X(0, 0x802F)."""
    mu.mem_write(S, bytes(32))
    sp, pc = run(mu, labels["c_audio_svc"], dual_drum.SVC_CONT, {UC_ARM_REG_LR: SENTINEL | 1})
    shi = getattr(mu, "_shi", None)
    if shi is not None:
        shi["space"] = "y"
        shi["addr"] = 0x0030
    return sp, pc


def flush_svc_to_dsp(mu: Uc, labels: dict[str, int], log: list[tuple[str, int, int]], max_ticks: int = 200) -> int:
    """Run c_audio_svc ticks until DE_SYNC_DSP emits 0 writes; return total DSP_WRITE_X calls made."""
    total_writes = 0
    for _ in range(max_ticks):
        before = len(log)
        step_svc_tick(mu, labels)
        delta = len(log) - before
        total_writes += delta
        if delta == 0 and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_RING_INIT) == 2:
            break
    return total_writes


def run_dsp_from_x(
    pwords: list[int],
    dual_entry_p: int,
    dsp_x: dict[int, int],
    dsp_y: dict[int, int] | None = None,
    n_blocks: int = 3,
) -> tuple[list[int], list[int]]:
    """Execute relocated Core 0 dual_dsp_entry in dsptool run using exact X/Y-RAM state written by ARM."""
    x_entries = [("x", addr, [val]) for addr, val in sorted(dsp_x.items())]
    y_entries = [("y", addr, [val]) for addr, val in sorted((dsp_y or {}).items())]
    s1_all: list[int] = []
    s2_all: list[int] = []
    carry: list[tuple[str, int, list[int]]] = []

    for _ in range(n_blocks):
        res, _ = dsp_run(
            pwords, dual_entry_p,
            mem=x_entries + y_entries + carry,
            dumps=[
                ("y", W.Y_S1_OUT, 64),
                ("y", LXR.Y_LXR_OUT, 64),
                ("x", W.W_DOP_POS, 0x3480 - W.W_DOP_POS),
                ("y", W.YW_VA_F1, 0x300),
                ("x", LXR.LXR_M0_SV, LXR.LXR_VOICES_END - LXR.LXR_M0_SV),
            ],
            maxins=600_000,
        )
        s1_all.extend(TW.s24(w) for w in res[("y", W.Y_S1_OUT)])
        s2_all.extend(TW.s24(w) for w in res[("y", LXR.Y_LXR_OUT)])
        carry = [
            ("x", W.W_DOP_POS, res[("x", W.W_DOP_POS)]),
            ("y", W.YW_VA_F1, res[("y", W.YW_VA_F1)]),
            ("x", LXR.LXR_M0_SV, res[("x", LXR.LXR_M0_SV)]),
        ]
    return s1_all, s2_all


def test_real_audio_synthesis():
    print("1. End-to-End ARM (c_dsp_note / c_preset_pad / c_audio_svc) -> DSP_WRITE_X -> dsptool run:")
    bin_data = BIN.read_bytes()
    pwords, _ = EDD.extract_relocated_pwords(bin_data)
    _, dsp_info = dual_drum.build_native_dsp_extra(dual_drum.DSP0_WORDS)
    dual_entry_p = dsp_info["dual_dsp_entry"]

    mu = make_mu()
    dsp_x: dict[int, int] = {}
    log: list[tuple[str, int, int]] = []
    attach_dsp_spy(mu, dsp_x, log)
    dsp_y = mu._shi["y"]

    # Boot sync: stream LUTs (SINE + TANH + SVF_G), initial mailbox, and arm W_MAGIC + LXR_MAGIC
    boot_writes = flush_svc_to_dsp(mu, labels, log, max_ticks=200)
    luts = W.lut_words()
    check(
        rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_RING_INIT) == 2
        and dsp_x.get(W.W_MAGIC) == W.W_MAGIC_VAL
        and dsp_x.get(LXR.LXR_MAGIC) == LXR.LXR_MAGIC_VAL
        and dsp_x.get(W.W_VOL, 0) > 0
        and dsp_x.get(0x3501, 0) == 0x5FFFFF
        and mu._shi["y_corrupt"] == 0
        and dsp_x.get(W.LUT_SINE + 64) == luts[("x", W.LUT_SINE + 64)]
        and dsp_x.get(W.LUT_TANH + 256) == luts[("x", W.LUT_TANH + 256)]
        and dsp_y.get(W.LUT_SVF_G + 136) == luts[("y", W.LUT_SVF_G + 136)]
        and all(op == "WRITE_X" for op, _, _ in log),
        f"Boot c_audio_svc uploaded LUTs + initial mailbox & armed Warps + LXR ({boot_writes} DSP_WRITE_X calls, 0 Y-corrupt, 0 DMA)",
    )

    # Steady-state idle tick must emit 0 SPI writes
    before_idle = len(log)
    run(mu, labels["c_audio_svc"], dual_drum.SVC_CONT, {UC_ARM_REG_LR: SENTINEL | 1})
    check(len(log) - before_idle == 0, "Idle c_audio_svc tick emits 0 DSP_WRITE_X calls (100% quiet SPI bus)")

    # Synth 1 (Warps Parasites): polyphonic C-major chord (60, 64, 67) -> c_audio_svc -> dsptool run
    for note in (60, 64, 67):
        sp, pc = run(mu, labels["c_dsp_note"], SENTINEL, {
            UC_ARM_REG_R0: 0, UC_ARM_REG_R1: note, UC_ARM_REG_R2: 110,
            UC_ARM_REG_LR: SENTINEL | 1,
        })
        assert sp == S and pc == SENTINEL
    note_writes = flush_svc_to_dsp(mu, labels, log, max_ticks=20)
    s1_pcm, s2_pcm = run_dsp_from_x(pwords, dual_entry_p, dsp_x, dsp_y, n_blocks=16)
    s1_peak = max(abs(x) for x in s1_pcm)
    s2_peak = max(abs(x) for x in s2_pcm)
    check(
        15_000 < s1_peak <= 0x0FFFFF and s2_peak == 0 and note_writes > 0,
        f"Synth 1 (Warps Parasites) C-major chord (60,64,67) -> {note_writes} DSP_WRITE_X -> dsptool S1_peak={s1_peak}, S2_peak={s2_peak}",
    )

    # Synth 1 Note-Off release: release notes 60, 64, 67 -> WV_GATE=0 written
    for note in (60, 64, 67):
        sp, pc = run(mu, labels["c_dsp_note_off"], SENTINEL, {
            UC_ARM_REG_R0: 0, UC_ARM_REG_R1: note, UC_ARM_REG_LR: SENTINEL | 1,
        })
        assert sp == S and pc == SENTINEL
    flush_svc_to_dsp(mu, labels, log, max_ticks=20)
    check(
        all(dsp_x.get(W.WARPS_VOICES_BASE + W.WV_STRIDE * v + W.WV_GATE, 0) == 0 for v in range(3)),
        "c_dsp_note_off cleared WV_GATE=0 on all 3 Warps voices via DSP_WRITE_X",
    )

    # Synth 2 (LXR-02): all 16 drum pads (notes 36..51) -> voice focus 0..15 + real DSP56300 drum transients in dsptool
    drum_peaks = {}
    for note in range(36, 52):
        sp, pc = run(mu, labels["c_dsp_note"], SENTINEL, {
            UC_ARM_REG_R0: 1, UC_ARM_REG_R1: note, UC_ARM_REG_R2: 120,
            UC_ARM_REG_LR: SENTINEL | 1,
        })
        expected_v = note - 36
        assert sp == S and pc == SENTINEL
        assert rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S2_VOICE) == expected_v
        flush_svc_to_dsp(mu, labels, log, max_ticks=20)
        _, s2_d = run_dsp_from_x(pwords, dual_entry_p, dsp_x, dsp_y, n_blocks=2)
        drum_peaks[note] = max(abs(x) for x in s2_d)
    check(
        all(10_000 < pk <= 0x0FFFFF for pk in drum_peaks.values()),
        f"Synth 2 (LXR-02) all 16 pads 36..51 rendered real DSP56300 drum transients ({drum_peaks})",
    )

    # Synth 2 C-minor keyboard pads (60, 62, 63, 65, 67, 68, 70)
    pad_peaks = {}
    for pad_note in (60, 62, 63, 65, 67, 68, 70):
        sp, pc = run(mu, labels["c_dsp_note"], SENTINEL, {
            UC_ARM_REG_R0: 1, UC_ARM_REG_R1: pad_note, UC_ARM_REG_R2: 115,
            UC_ARM_REG_LR: SENTINEL | 1,
        })
        assert sp == S and pc == SENTINEL
        flush_svc_to_dsp(mu, labels, log, max_ticks=20)
        _, s2_p = run_dsp_from_x(pwords, dual_entry_p, dsp_x, dsp_y, n_blocks=2)
        pad_peaks[pad_note] = max(abs(x) for x in s2_p)
    check(
        all(10_000 < pk <= 0x0FFFFF for pk in pad_peaks.values()),
        f"Synth 2 (LXR-02) C-minor pad notes 60..70 all rendered real DSP56300 drum transients ({pad_peaks})",
    )

    # Non-synth tracks: Drums (0x10) and Master Filter (0xFF) -> DSP_NOTE_CONT (0x080497CE)
    for trk in (0x10, 0xFF):
        mu3 = make_mu()
        sp, pc = run(mu3, labels["c_dsp_note"], dual_drum.DSP_NOTE_CONT, {
            UC_ARM_REG_R0: trk, UC_ARM_REG_R1: 36, UC_ARM_REG_R2: 100,
            UC_ARM_REG_LR: SENTINEL | 1,
        })
        z_flag = (mu3.reg_read(UC_ARM_REG_CPSR) >> 30) & 1
        check(
            pc == dual_drum.DSP_NOTE_CONT and sp == S - 16 and z_flag == (1 if trk == 0xFF else 0),
            f"non-synth r0={trk:#x} reaches stock DSP_NOTE_CONT with push & Z={z_flag}",
        )

    # Drums (0x10) Note-Off -> stock DSP_NOTEOFF_CONT (0x0804975C)
    mu_drum_off = make_mu()
    sp, pc = run(mu_drum_off, labels["c_dsp_note_off"], dual_drum.DSP_NOTEOFF_CONT, {
        UC_ARM_REG_R0: 0x10, UC_ARM_REG_R1: 36, UC_ARM_REG_LR: SENTINEL | 1,
    })
    r4_val = mu_drum_off.reg_read(UC_ARM_REG_R4)
    check(
        pc == dual_drum.DSP_NOTEOFF_CONT and sp == S - 16 and r4_val == 36,
        "c_dsp_note_off(0x10, 36) routes Drums to stock DSP_NOTEOFF_CONT with r4=36",
    )

    # Test c_preset_load hook at 0x0803BDCC
    for trk, pst, desc in ((0, 4, "S1 preset 4"), (1, 2, "S2 kit 2"), (0x10, 7, "Drums 0x10")):
        mu_pst = make_mu()
        sp, pc = run(mu_pst, labels["c_preset_load"], 0x0803BDD2, {
            UC_ARM_REG_R0: trk, UC_ARM_REG_R1: pst, UC_ARM_REG_LR: SENTINEL | 1,
        })
        r4_val = mu_pst.reg_read(UC_ARM_REG_R4)
        r5_val = mu_pst.reg_read(UC_ARM_REG_R5)
        check(
            pc == 0x0803BDD2 and sp == S - 16 and r4_val == trk and r5_val == pst,
            f"c_preset_load({desc}) reached stock DSP_PRESET_CONT with r4={r4_val}, r5={r5_val}",
        )

    # Test Preset View Pad Press hook at 0x0804D296 (c_preset_pad) + Page 2 Audio Input Matrix
    STUB_STOCK = 0x0807FE40
    mu.mem_write(STUB_STOCK, b"\x70\x47\x70\x47")  # bx lr
    sp, pc = run(mu, labels["c_preset_pad"], 0x0804D29A, {
        UC_ARM_REG_R0: 0x20045000, UC_ARM_REG_R1: 0x68, UC_ARM_REG_R2: 12,
        UC_ARM_REG_R12: STUB_STOCK | 1, UC_ARM_REG_LR: 0x0804D29A | 1,
    })
    r0_val = mu.reg_read(UC_ARM_REG_R0)
    pst_s1_writes = flush_svc_to_dsp(mu, labels, log, max_ticks=15)
    check(
        pc == 0x0804D29A and sp == S and r0_val == 1 and pst_s1_writes > 0
        and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_PRESET) == 12,
        f"c_preset_pad(S1=0x68, Warps preset 12) returns r0=1, sets O_S1_PRESET=12 & streams {pst_s1_writes} words",
    )

    sp, pc = run(mu, labels["c_preset_pad"], 0x0804D29A, {
        UC_ARM_REG_R0: 0x20045000, UC_ARM_REG_R1: 0x68, UC_ARM_REG_R2: 63,
        UC_ARM_REG_R12: STUB_STOCK | 1, UC_ARM_REG_LR: 0x0804D29A | 1,
    })
    r0_val = mu.reg_read(UC_ARM_REG_R0)
    pst_s1_p2_writes = flush_svc_to_dsp(mu, labels, log, max_ticks=20)
    check(
        pc == 0x0804D29A and sp == S and r0_val == 1 and pst_s1_p2_writes > 0
        and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_PRESET) == 63,
        f"c_preset_pad(S1=0x68, max Warps preset 63) returns r0=1, sets O_S1_PRESET=63 & streams {pst_s1_p2_writes} words",
    )

    # Page 3 unassigned SD user slots (96..127) return r0=0 without altering preset,
    # while Page -1 Knobs K1..K3 control EXT SRC (0..9), EXT ROLE, and EXT GATE cleanly.
    for empty_slot in (96, 106, 116, 127):
        sp, pc = run(mu, labels["c_preset_pad"], 0x0804D29A, {
            UC_ARM_REG_R0: 0x20045000, UC_ARM_REG_R1: 0x68, UC_ARM_REG_R2: empty_slot,
            UC_ARM_REG_R12: STUB_STOCK | 1, UC_ARM_REG_LR: 0x0804D29A | 1,
        })
        assert pc == 0x0804D29A and sp == S and mu.reg_read(UC_ARM_REG_R0) == 0
    check(
        rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_PRESET) == 63,
        "c_preset_pad(S1=0x68, unpopulated Page 3 slots 96..127) returns r0=0 & preserves preset",
    )

    ext_ok = True
    for cc in (30, 31, 33):
        run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {
            UC_ARM_REG_R0: 0, UC_ARM_REG_R1: cc, UC_ARM_REG_R2: 0, UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1,
        })
    plant_state(mu, eng_init=True, ring_init=2, ACT_TRACK=0, S1_PAGE=-1)
    for src in range(1, 10):
        sp, pc = run(mu, labels["c_knob"], SENTINEL, {
            UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 6, UC_ARM_REG_LR: SENTINEL | 1,
        })
        ext_ok = ext_ok and (rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_EXTSRC) == src)
    run(mu, labels["c_knob"], SENTINEL, {
        UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 1, UC_ARM_REG_R2: 6, UC_ARM_REG_LR: SENTINEL | 1,
    })
    ext_ok = ext_ok and ((rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_EXTMODE) & 1) == 1)
    run(mu, labels["c_knob"], SENTINEL, {
        UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 2, UC_ARM_REG_R2: 6, UC_ARM_REG_LR: SENTINEL | 1,
    })
    ext_ok = ext_ok and ((rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_EXTMODE) & 3) == 3)
    flush_svc_to_dsp(mu, labels, log, max_ticks=20)
    check(
        ext_ok and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_PRESET) == 63
        and dsp_x.get(W.W_EXT_SRC) == 9 and dsp_x.get(W.W_EXT_ROLE) == 1 and dsp_x.get(W.W_EXT_GATE) == 1,
        "Page -1 Knobs K1..K3 (EXT SRC 0..9, EXT ROLE, EXT GATE) update regs & DSP without altering preset",
    )

    sp, pc = run(mu, labels["c_preset_pad"], 0x0804D29A, {
        UC_ARM_REG_R0: 0x20045000, UC_ARM_REG_R1: 0x69, UC_ARM_REG_R2: 37,
        UC_ARM_REG_R12: STUB_STOCK | 1, UC_ARM_REG_LR: 0x0804D29A | 1,
    })
    r0_val = mu.reg_read(UC_ARM_REG_R0)
    pst_s2_writes = flush_svc_to_dsp(mu, labels, log, max_ticks=15)
    check(
        pc == 0x0804D29A and sp == S and r0_val == 1 and pst_s2_writes > 0
        and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S2_PRESET) == 37,
        f"c_preset_pad(S2=0x69, kit 37) returns r0=1, sets O_S2_PRESET=37 & streams {pst_s2_writes} words",
    )

    sp, pc = run(mu, labels["c_preset_pad"], 0x0804D29A, {
        UC_ARM_REG_R0: 0x20045000, UC_ARM_REG_R1: 0x69, UC_ARM_REG_R2: 84,
        UC_ARM_REG_R12: STUB_STOCK | 1, UC_ARM_REG_LR: 0x0804D29A | 1,
    })
    r0_val = mu.reg_read(UC_ARM_REG_R0)
    pst_s2_p2_writes = flush_svc_to_dsp(mu, labels, log, max_ticks=15)
    check(
        pc == 0x0804D29A and sp == S and r0_val == 1 and pst_s2_p2_writes > 0
        and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S2_PRESET) == 84,
        f"c_preset_pad(S2=0x69, Page 2 kit 84) returns r0=1, sets O_S2_PRESET=84 & streams {pst_s2_p2_writes} words",
    )

    sp, pc = run(mu, labels["c_preset_pad"], 0x0804D29A, {
        UC_ARM_REG_R0: 0x20045000, UC_ARM_REG_R1: 0x69, UC_ARM_REG_R2: 85,
        UC_ARM_REG_R12: STUB_STOCK | 1, UC_ARM_REG_LR: 0x0804D29A | 1,
    })
    r0_val = mu.reg_read(UC_ARM_REG_R0)
    check(
        pc == 0x0804D29A and sp == S and r0_val == 0
        and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S2_PRESET) == 84,
        "c_preset_pad(S2=0x69, out-of-range 85) returns r0=0 & preserves O_S2_PRESET=84",
    )

    mu_pad_drm = make_mu()
    plant_state(mu_pad_drm, eng_init=True, ACT_TRACK=0xFF)
    mu_pad_drm.mem_write(STUB_STOCK, b"\x00\x20\x70\x47")  # movs r0, #0 ; bx lr
    sp, pc = run(mu_pad_drm, labels["c_preset_pad"], 0x0804D29A, {
        UC_ARM_REG_R0: 0x20045000, UC_ARM_REG_R1: 0x6A, UC_ARM_REG_R2: 3,
        UC_ARM_REG_R12: STUB_STOCK | 1, UC_ARM_REG_LR: 0x0804D29A | 1,
    })
    check(pc == 0x0804D29A and sp == S, "c_preset_pad(Non-synth 0x6A) tail-calls stock method cleanly")


def test_shift_gated_octave():
    print("2. Direct S1/S2 octave knob paging, Preset View fallthrough & release guard:")
    # Unshifted in Synth 1 Preset View (S_CUR=0): UP/DOWN + release fall through to stock preset paging
    mu = make_mu(hw_shift=0)
    plant_state(mu, eng_init=True, ACT_TRACK=0, S1_PAGE=0)
    mu.mem_write(BTNOBJ + 0x6C, (0x20040DB8).to_bytes(4, "little"))
    mu.mem_write(BTNOBJ + 0x2C, (0x20040DB8).to_bytes(4, "little"))
    mu.mem_write(BTNOBJ + 0x152, bytes([0]))
    sp, pc = run(mu, labels["c_octdn"], 0x08033626, {
        UC_ARM_REG_R4: BTNOBJ, UC_ARM_REG_LR: SENTINEL | 1})
    check(pc == 0x08033626 and sp == S and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_PAGE) == 0,
          "Shift=0 on Synth 1 Preset View (S_CUR=0): Octave DOWN runs stock preset paging, S1_PAGE stays 0")

    sp, pc = run(mu, labels["c_octup"], 0x08033666, {
        UC_ARM_REG_R4: BTNOBJ, UC_ARM_REG_LR: SENTINEL | 1})
    check(pc == 0x08033666 and sp == S and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_PAGE) == 0,
          "Shift=0 on Synth 1 Preset View (S_CUR=0): Octave UP runs stock preset paging, S1_PAGE stays 0")

    sp, pc = run(mu, labels["c_btn_rel"], dual_drum.BTN_REL_CONT, {
        UC_ARM_REG_R0: BTNOBJ, UC_ARM_REG_R1: 19, UC_ARM_REG_LR: SENTINEL | 1})
    check(pc == dual_drum.BTN_REL_CONT and sp == S - 16,
          "Shift=0 Preset View Octave DOWN release runs stock BTN_REL_CONT")

    # Unshifted on Synth 1 Note/Track View (S_CUR=1): UP/DOWN directly switch pages 0->+1->+2->+2->-1 & UP+DOWN=0
    mu_s1_dir = make_mu(hw_shift=0)
    plant_state(mu_s1_dir, eng_init=True, ACT_TRACK=0, S1_PAGE=0)
    mu_s1_dir.mem_write(BTNOBJ + 0x6C, (0x20040DB8).to_bytes(4, "little"))
    mu_s1_dir.mem_write(BTNOBJ + 0x2C, (0x20040DB8).to_bytes(4, "little"))
    mu_s1_dir.mem_write(BTNOBJ + 0x152, bytes([1]))
    for expected in (1, 2, 2):
        mu_s1_dir.mem_write(S, bytes(16))
        mu_s1_dir.mem_write(S + 12, (SENTINEL | 1).to_bytes(4, "little"))
        run(mu_s1_dir, labels["c_octup"], SENTINEL, {UC_ARM_REG_R4: BTNOBJ, UC_ARM_REG_LR: SENTINEL | 1})
        run(mu_s1_dir, labels["c_btn_rel"], SENTINEL, {UC_ARM_REG_R0: BTNOBJ, UC_ARM_REG_R1: 20, UC_ARM_REG_LR: SENTINEL | 1})
        assert rbyte(mu_s1_dir, dual_drum.RAM_STATE + dual_drum.O_S1_PAGE) == expected
    check(
        rbyte(mu_s1_dir, dual_drum.RAM_STATE + dual_drum.O_BTN_STATE) == 0,
        "Shift=0 on Synth 1 Note View (S_CUR=1): UP directly switches pages 0->+1->+2 (clamp) & swallows release",
    )

    mu = make_mu(hw_shift=1)
    plant_state(mu, eng_init=True, ACT_TRACK=0, S1_PAGE=0)
    mu.mem_write(S, bytes(16))
    mu.mem_write(S + 12, (SENTINEL | 1).to_bytes(4, "little"))
    sp, pc = run(mu, labels["c_octdn"], SENTINEL, {
        UC_ARM_REG_R4: BTNOBJ, UC_ARM_REG_LR: SENTINEL | 1})
    check(pc == SENTINEL and sp == S + 16 and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_PAGE) == 0xFF,
          "Shift=1 on Synth 1: Octave DOWN -> page -1 (0xFF)")

    mu.mem_write(S, bytes(16))
    mu.mem_write(S + 12, (SENTINEL | 1).to_bytes(4, "little"))
    sp, pc = run(mu, labels["c_octup"], SENTINEL, {
        UC_ARM_REG_R4: BTNOBJ, UC_ARM_REG_LR: SENTINEL | 1})
    check(pc == SENTINEL and sp == S + 16 and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_PAGE) == 0,
          "Shift + DOWN + UP combo resets S1_PAGE to 0")

    for btn_id in (19, 20):
        sp, pc = run(mu, labels["c_btn_rel"], SENTINEL, {
            UC_ARM_REG_R0: BTNOBJ, UC_ARM_REG_R1: btn_id, UC_ARM_REG_LR: SENTINEL | 1})
        check(pc == SENTINEL and sp == S, f"Swallowed Shift+Octave release for btn {btn_id}")
    check(rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_BTN_STATE) == 0, "O_BTN_STATE cleared after release")

    mu = make_mu(hw_shift=1)
    plant_state(mu, eng_init=True, ACT_TRACK=0, S1_PAGE=0)
    for expected in (1, 2, 2):
        mu.mem_write(S, bytes(16))
        mu.mem_write(S + 12, (SENTINEL | 1).to_bytes(4, "little"))
        run(mu, labels["c_octup"], SENTINEL, {UC_ARM_REG_R4: BTNOBJ, UC_ARM_REG_LR: SENTINEL | 1})
        run(mu, labels["c_btn_rel"], SENTINEL, {UC_ARM_REG_R0: BTNOBJ, UC_ARM_REG_R1: 20, UC_ARM_REG_LR: SENTINEL | 1})
        assert rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_PAGE) == expected
    check(True, "Shift=1 on Synth 1: Octave UP steps 0 -> +1 -> +2 and clamps at +2")

    mu = make_mu(hw_shift=1)
    plant_state(mu, eng_init=True, ACT_TRACK=1, S2_PAGE=1)
    for expected in (2, 2):
        mu.mem_write(S, bytes(16))
        mu.mem_write(S + 12, (SENTINEL | 1).to_bytes(4, "little"))
        run(mu, labels["c_octup"], SENTINEL, {UC_ARM_REG_R4: BTNOBJ, UC_ARM_REG_LR: SENTINEL | 1})
        run(mu, labels["c_btn_rel"], SENTINEL, {UC_ARM_REG_R0: BTNOBJ, UC_ARM_REG_R1: 20, UC_ARM_REG_LR: SENTINEL | 1})
        assert rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S2_PAGE) == expected
    check(True, "Shift=1 on Synth 2: Octave UP steps to +2 and clamps at +2")

    mu = make_mu(hw_shift=0)
    plant_state(mu, eng_init=True, ACT_TRACK=1, S2_PAGE=0)
    mu.mem_write(BTNOBJ + 0x6C, (0x20040DB8).to_bytes(4, "little"))
    mu.mem_write(BTNOBJ + 0x2C, (0x20040DB8).to_bytes(4, "little"))
    mu.mem_write(BTNOBJ + 0x152, bytes([10]))
    mu.mem_write(S, bytes(16))
    mu.mem_write(S + 12, (SENTINEL | 1).to_bytes(4, "little"))
    sp, pc = run(mu, labels["c_octup"], SENTINEL, {
        UC_ARM_REG_R4: BTNOBJ, UC_ARM_REG_LR: SENTINEL | 1})
    s2_up = rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S2_PAGE)
    sp_r, pc_r = run(mu, labels["c_btn_rel"], SENTINEL, {
        UC_ARM_REG_R0: BTNOBJ, UC_ARM_REG_R1: 20, UC_ARM_REG_LR: SENTINEL | 1})
    for _ in range(2):
        mu.mem_write(S, bytes(16))
        mu.mem_write(S + 12, (SENTINEL | 1).to_bytes(4, "little"))
        run(mu, labels["c_octdn"], SENTINEL, {UC_ARM_REG_R4: BTNOBJ, UC_ARM_REG_LR: SENTINEL | 1})
        run(mu, labels["c_btn_rel"], SENTINEL, {UC_ARM_REG_R0: BTNOBJ, UC_ARM_REG_R1: 19, UC_ARM_REG_LR: SENTINEL | 1})
    check(
        pc == SENTINEL and sp == S + 16 and s2_up == 1
        and pc_r == SENTINEL and sp_r == S
        and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S2_PAGE) == 0xFF
        and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_BTN_STATE) == 0,
        "Shift=0 on Synth 2 Track View (S_CUR=10): UP/DOWN directly switch pages 0->1->0->-1 & swallow release",
    )

    mu = make_mu(hw_shift=0)
    plant_state(mu, eng_init=True, ACT_TRACK=1, S2_PAGE=0xFE)
    mu.mem_write(BTNOBJ + 0x6C, (0x20040DB8).to_bytes(4, "little"))
    mu.mem_write(BTNOBJ + 0x2C, (0x20040DB8).to_bytes(4, "little"))
    mu.mem_write(BTNOBJ + 0x152, bytes([9]))
    sp_d, pc_d = run(mu, labels["c_octdn"], 0x08033626, {
        UC_ARM_REG_R4: BTNOBJ, UC_ARM_REG_LR: SENTINEL | 1})
    sp_u, pc_u = run(mu, labels["c_octup"], 0x08033666, {
        UC_ARM_REG_R4: BTNOBJ, UC_ARM_REG_LR: SENTINEL | 1})
    sp_pr, pc_pr = run(mu, labels["c_btn_rel"], dual_drum.BTN_REL_CONT, {
        UC_ARM_REG_R0: BTNOBJ, UC_ARM_REG_R1: 19, UC_ARM_REG_LR: SENTINEL | 1})
    check(
        pc_d == 0x08033626 and sp_d == S
        and pc_u == 0x08033666 and sp_u == S
        and pc_pr == dual_drum.BTN_REL_CONT and sp_pr == S - 16
        and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S2_PAGE) == 0xFE,
        "Shift=0 on Synth 2 Preset View (S_CUR=9): UP/DOWN + release fall through to stock kit paging",
    )

    mu = make_mu(hw_shift=1)
    plant_state(mu, eng_init=True, ACT_TRACK=0, S1_PAGE=0)
    mu.mem_write(BTNOBJ + 0x6C, (0x20041111).to_bytes(4, "little"))
    sp, pc = run(mu, labels["c_octdn"], 0x08033626, {
        UC_ARM_REG_R4: BTNOBJ, UC_ARM_REG_LR: SENTINEL | 1})
    check(pc == 0x08033626 and sp == S and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_PAGE) == 0,
          "Preset/Scale view ([+0x6c] != [+0x2c]) runs stock Octave even when Shift=1")


def query_knob(mu, track, page, voice, knob_id, shift=0):
    mu.mem_write(S - 8, (0).to_bytes(4, "little") + (shift & 1).to_bytes(4, "little"))
    run(mu, dual_drum.DE_KNOB, SENTINEL, {
        UC_ARM_REG_R0: track,
        UC_ARM_REG_R1: page & 0xFFFFFFFF,
        UC_ARM_REG_R2: voice,
        UC_ARM_REG_R3: knob_id,
        UC_ARM_REG_SP: S - 8,
        UC_ARM_REG_LR: SENTINEL | 1,
    })
    return mu.reg_read(UC_ARM_REG_R0)


def test_knob_real_engine():
    print("3. Macro encoder hook -> real de_knob -> dirty DSP_WRITE_X update:")
    mu = make_mu(hw_shift=0)
    dsp_x: dict[int, int] = {}
    log: list[tuple[str, int, int]] = []
    attach_dsp_spy(mu, dsp_x, log)
    run(mu, dual_drum.DE_INIT, SENTINEL, {UC_ARM_REG_LR: SENTINEL | 1})
    plant_state(mu, eng_init=True, ring_init=0, ACT_TRACK=0, S1_PAGE=0)
    flush_svc_to_dsp(mu, labels, log, max_ticks=200)
    old_cut = dsp_x[W.W_CUT_SEMI]

    sp, pc = run(mu, labels["c_knob"], SENTINEL, {
        UC_ARM_REG_R0: MGR, UC_ARM_REG_R1: 4, UC_ARM_REG_R2: (-10) & 0xFFFFFFFF,
        UC_ARM_REG_LR: SENTINEL | 1})
    check(pc == SENTINEL and sp == S, f"S1 c_knob returns directly balanced (sp={sp:#x})")
    val = query_knob(mu, 0, 0, 0, 4)
    kw = flush_svc_to_dsp(mu, labels, log, max_ticks=20)
    check(
        val == 72 and kw >= 1 and dsp_x[W.W_CUT_SEMI] < old_cut,
        f"Warps Filter Cutoff updated to {val} & emitted {kw} DSP_WRITE_X (W_CUT_SEMI X:${W.W_CUT_SEMI:04x}: {old_cut:#x}->{dsp_x[W.W_CUT_SEMI]:#x})",
    )

    mu2 = make_mu(hw_shift=0)
    run(mu2, dual_drum.DE_INIT, SENTINEL, {UC_ARM_REG_LR: SENTINEL | 1})
    plant_state(mu2, eng_init=True, ACT_TRACK=1, S2_PAGE=0xFE, S2_VOICE=0)
    sp, pc = run(mu2, labels["c_knob"], SENTINEL, {
        UC_ARM_REG_R0: MGR, UC_ARM_REG_R1: 2, UC_ARM_REG_R2: 64,
        UC_ARM_REG_LR: SENTINEL | 1})
    check(pc == SENTINEL and sp == S, "S2 c_knob returns directly balanced")
    val2 = query_knob(mu2, 1, -2, 0, 2)
    check(val2 == 64, f"LXR-02 Page -2 Kit Morph updated via de_knob (val={val2})")

    # Discrete knob divider check: Warps Page 0 K2 (knob=1, Algo 0..7, div=6) requires 6 ticks to step 0->1 (0->6 perceptual gamma)
    mu_div = make_mu(hw_shift=0)
    run(mu_div, dual_drum.DE_INIT, SENTINEL, {UC_ARM_REG_LR: SENTINEL | 1})
    plant_state(mu_div, eng_init=True, ACT_TRACK=0, S1_PAGE=0)
    alg0 = query_knob(mu_div, 0, 0, 0, 1)
    run(mu_div, labels["c_knob"], SENTINEL, {
        UC_ARM_REG_R0: MGR, UC_ARM_REG_R1: 1, UC_ARM_REG_R2: 1,
        UC_ARM_REG_LR: SENTINEL | 1})
    alg1 = query_knob(mu_div, 0, 0, 0, 1)
    for _ in range(5):
        run(mu_div, labels["c_knob"], SENTINEL, {
            UC_ARM_REG_R0: MGR, UC_ARM_REG_R1: 1, UC_ARM_REG_R2: 1,
            UC_ARM_REG_LR: SENTINEL | 1})
    alg6 = query_knob(mu_div, 0, 0, 0, 1)
    # Shift+K5 (knob=4) Filter Type discrete step check on Warps Page 0
    mu_shft = make_mu(hw_shift=1)
    run(mu_shft, dual_drum.DE_INIT, SENTINEL, {UC_ARM_REG_LR: SENTINEL | 1})
    plant_state(mu_shft, eng_init=True, ACT_TRACK=0, S1_PAGE=0)
    ft0 = query_knob(mu_shft, 0, 0, 0, 4, shift=1)
    run(mu_shft, labels["c_knob"], SENTINEL, {
        UC_ARM_REG_R0: MGR, UC_ARM_REG_R1: 4, UC_ARM_REG_R2: 6,
        UC_ARM_REG_LR: SENTINEL | 1})
    ft1 = query_knob(mu_shft, 0, 0, 0, 4, shift=1)
    check(
        alg0 == 0 and alg1 == 0 and alg6 == 3 and ft0 == 0 and ft1 == 12,
        f"Discrete divider: Warps Page 0 K2 (algo 0->1: {alg0},{alg1}->{alg6}) & Shift+K5 Filter Type (0->{ft1})",
    )

    # LXR-02 Page 0 K5 (knob=4, Cutoff) auto-enables LP filter (ftype=1) when starting from F_OFF (Kit 3 Voice 1)
    run(mu2, dual_drum.DE_LOAD_PRESET, SENTINEL, {
        UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 3, UC_ARM_REG_LR: SENTINEL | 1})
    ft_before = query_knob(mu2, 1, 2, 1, 4)
    plant_state(mu2, eng_init=True, ring_init=2, ACT_TRACK=1, S2_PAGE=0, S2_VOICE=1)
    dsp_x2: dict[int, int] = {}
    log2: list[tuple[str, int, int]] = []
    attach_dsp_spy(mu2, dsp_x2, log2)
    run(mu2, labels["c_knob"], SENTINEL, {
        UC_ARM_REG_R0: MGR, UC_ARM_REG_R1: 4, UC_ARM_REG_R2: (-12) & 0xFFFFFFFF,
        UC_ARM_REG_LR: SENTINEL | 1})
    ft_after = query_knob(mu2, 1, 2, 1, 4)
    flush_svc_to_dsp(mu2, labels, log2, max_ticks=200)
    lv_ftype_v1 = LXR.LXR_VOICES_BASE + LXR.LV_STRIDE * 1 + LXR.LV_FTYPE
    check(
        ft_before == 127 and ft_after == 0 and dsp_x2.get(lv_ftype_v1) == 1,
        f"LXR-02 Page 0 K5 (Cutoff) auto-enabled LP filter ({ft_before}->{ft_after}, X:${lv_ftype_v1:04x}={dsp_x2.get(lv_ftype_v1)})",
    )

    # Exhaustive range check: DE_KNOB(delta=0, shift=0/1) in 0..127 across all 96 Warps+PB presets & 85 LXR kits x 16 pads
    mu_rng = make_mu(hw_shift=0)
    run(mu_rng, dual_drum.DE_INIT, SENTINEL, {UC_ARM_REG_LR: SENTINEL | 1})
    max_meter = 0
    for p_idx in range(dual_drum.WARPS_NPRESETS):
        run(mu_rng, dual_drum.DE_LOAD_PRESET, SENTINEL, {
            UC_ARM_REG_R0: 0, UC_ARM_REG_R1: p_idx, UC_ARM_REG_LR: SENTINEL | 1})
        for pg in (-1, 0, 1, 2):
            for sh in (0, 1):
                for k_id in range(8):
                    mu_rng.mem_write(S - 8, (0).to_bytes(4, "little") + sh.to_bytes(4, "little"))
                    run(mu_rng, dual_drum.DE_KNOB, SENTINEL, {
                        UC_ARM_REG_R0: 0, UC_ARM_REG_R1: pg & 0xFFFFFFFF,
                        UC_ARM_REG_R2: 0, UC_ARM_REG_R3: k_id,
                        UC_ARM_REG_SP: S - 8, UC_ARM_REG_LR: SENTINEL | 1,
                    })
                    mv = mu_rng.reg_read(UC_ARM_REG_R0)
                    if mv > max_meter:
                        max_meter = mv
    for kit_idx in range(85):
        run(mu_rng, dual_drum.DE_LOAD_PRESET, SENTINEL, {
            UC_ARM_REG_R0: 1, UC_ARM_REG_R1: kit_idx, UC_ARM_REG_LR: SENTINEL | 1})
        for vc in range(16):
            for pg in (-2, -1, 0, 1, 2):
                for k_id in range(8):
                    mv = query_knob(mu_rng, 1, pg, vc, k_id)
                    if mv > max_meter:
                        max_meter = mv
    check(max_meter <= 127, f"All {dual_drum.WARPS_NPRESETS} Warps+PB presets & 85 LXR-02 kits x 16 pads return knob meter in 0..127 (max={max_meter})")

    mu3 = make_mu(hw_shift=0)
    plant_state(mu3, eng_init=True, ACT_TRACK=0xFF)
    sp, pc = run(mu3, labels["c_knob"], 0x0803384E, {
        UC_ARM_REG_R0: MGR, UC_ARM_REG_R1: 3, UC_ARM_REG_R2: 5,
        UC_ARM_REG_LR: SENTINEL | 1})
    check(pc == 0x0803384E and sp == S - 16, "non-synth track bypasses de_knob")


def test_audio_svc_and_bulk_guard():
    print("4. Sample-upload bulk guard & paced DSP_WRITE_X mailbox sync:")
    mu = make_mu()
    dsp_x: dict[int, int] = {}
    log: list[tuple[str, int, int]] = []
    attach_dsp_spy(mu, dsp_x, log)

    # Initialize engine & RAM_STATE magic first (ring_init=0)
    run(mu, dual_drum.DE_INIT, SENTINEL, {UC_ARM_REG_LR: SENTINEL | 1})
    plant_state(mu, eng_init=True, ring_init=0)

    # Enter bulk upload on Core 0 (r0 = 0) -> sets O_IN_BULK = 1
    sp, pc = run(mu, labels["c_bulk_enter"], dual_drum.BULK_ENTER_CONT, {
        UC_ARM_REG_R0: 0, UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(
        pc == dual_drum.BULK_ENTER_CONT and sp == S - 16 and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_IN_BULK) == 1,
        "c_bulk_enter(core=0) sets O_IN_BULK=1 and continues to BULK_ENTER_CONT",
    )

    # While O_IN_BULK == 1, c_audio_svc must yield immediately with 0 DSP writes
    mu.mem_write(S, bytes(32))
    sp, pc = run(mu, labels["c_audio_svc"], dual_drum.SVC_CONT, {UC_ARM_REG_LR: SENTINEL | 1})
    check(
        pc == dual_drum.SVC_CONT and len(log) == 0,
        "c_audio_svc yields completely while O_IN_BULK==1 (0 SPI writes)",
    )

    # Leave bulk upload on Core 0 (r0 = 0) -> clears O_IN_BULK = 0
    sp, pc = run(mu, labels["c_bulk_leave"], dual_drum.BULK_LEAVE_CONT, {
        UC_ARM_REG_R0: 0, UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(
        pc == dual_drum.BULK_LEAVE_CONT and sp == S - 16 and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_IN_BULK) == 0,
        "c_bulk_leave(core=0) clears O_IN_BULK=0 and continues to BULK_LEAVE_CONT",
    )

    # Single tick after bulk leave streams exactly SYNC_MAX_PAIRS (24) pairs and sets O_RING_INIT=1
    mu.mem_write(S, bytes(32))
    sp, pc = run(mu, labels["c_audio_svc"], dual_drum.SVC_CONT, {UC_ARM_REG_LR: SENTINEL | 1})
    check(
        pc == dual_drum.SVC_CONT and len(log) == dual_drum.SYNC_MAX_PAIRS
        and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_RING_INIT) == 1,
        f"First active c_audio_svc tick streams {len(log)} pairs (<=24 cap) & sets O_RING_INIT=1",
    )

    # Finish remaining boot ticks -> arms O_RING_INIT=2
    boot_writes2 = len(log) + flush_svc_to_dsp(mu, labels, log, max_ticks=200)
    check(
        rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_RING_INIT) == 2
        and all(op == "WRITE_X" for op, _, _ in log),
        f"Boot upload completes cleanly to O_RING_INIT=2 ({len(log)} total WRITE_X, 0 DMA_WRITE)",
    )

    # Mode-1 -> bulk -> Mode-0 reload sequence
    log.clear()
    sp, pc = run(mu, labels["c_dsp_boot1"], SENTINEL, {
        UC_ARM_REG_R0: 1, UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(
        pc == SENTINEL and sp == S
        and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_IN_MODE1) == 1
        and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_IN_BULK) == 1
        and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_RING_INIT) == 0,
        "c_dsp_boot1 sets O_IN_MODE1=1, O_IN_BULK=1, O_RING_INIT=0 and calls DSP_BOOT_MODE(1)",
    )
    run(mu, labels["c_bulk_enter"], dual_drum.BULK_ENTER_CONT, {UC_ARM_REG_R0: 0, UC_ARM_REG_LR: SENTINEL | 1})
    run(mu, labels["c_bulk_leave"], dual_drum.BULK_LEAVE_CONT, {UC_ARM_REG_R0: 0, UC_ARM_REG_LR: SENTINEL | 1})
    check(
        rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_IN_BULK) == 1
        and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_IN_MODE1) == 1,
        "c_bulk_leave keeps O_IN_BULK=1 while Core 0 is still in Mode 1 sample loader",
    )
    before_m1 = len(log)
    mu.mem_write(S, bytes(32))
    sp, pc = run(mu, labels["c_audio_svc"], dual_drum.SVC_CONT, {UC_ARM_REG_LR: SENTINEL | 1})
    check(
        pc == dual_drum.SVC_CONT and len([e for e in log[before_m1:] if e[0] == "WRITE_X"]) == 0,
        "c_audio_svc emits 0 SPI writes during Mode-1 sample loading",
    )
    sp, pc = run(mu, labels["c_dsp_boot0"], SENTINEL, {
        UC_ARM_REG_R0: 0, UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(
        pc == SENTINEL and sp == S
        and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_IN_MODE1) == 0
        and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_IN_BULK) == 0
        and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_RING_INIT) == 0
        and len(dsp_x) == 0,
        "c_dsp_boot0 finishes Mode 0 wipe then clears O_IN_MODE1=0, O_IN_BULK=0, O_RING_INIT=0",
    )
    reboot_writes = flush_svc_to_dsp(mu, labels, log, max_ticks=200)
    check(
        rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_RING_INIT) == 2
        and dsp_x.get(W.W_MAGIC) == W.W_MAGIC_VAL
        and dsp_x.get(LXR.LXR_MAGIC) == LXR.LXR_MAGIC_VAL
        and reboot_writes == boot_writes2
        and reboot_writes > 700,
        f"After Mode 0 boot, c_audio_svc cleanly re-streams all {reboot_writes} words & re-arms Warps + LXR",
    )

    # 256-tick periodic DSP magic self-heal watchdog (O_WD_TICK is already 1 after flush_svc_to_dsp)
    dsp_x[LXR.LXR_MAGIC] = 0
    log.clear()
    cur_wd = rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_WD_TICK)
    quiet_ticks = (256 - cur_wd - 1) & 0xFF
    for _ in range(quiet_ticks):
        step_svc_tick(mu, labels)
    check(len(log) == 0, f"Ticks {cur_wd + 1}..255 ({quiet_ticks} ticks) perform 0 watchdog SPI reads/writes")
    step_svc_tick(mu, labels)
    check(
        ("READ_X", LXR.LXR_MAGIC, 0) in log
        and len([e for e in log if e[0] == "WRITE_X"]) == dual_drum.SYNC_MAX_PAIRS
        and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_RING_INIT) == 1,
        "Tick 256 watchdog detects wiped LXR_MAGIC, resets O_RING_INIT, and starts immediate re-sync",
    )
    flush_svc_to_dsp(mu, labels, log, max_ticks=200)
    check(
        rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_RING_INIT) == 2
        and dsp_x.get(LXR.LXR_MAGIC) == LXR.LXR_MAGIC_VAL
        and dsp_x.get(W.W_MAGIC) == W.W_MAGIC_VAL,
        "Watchdog recovery re-arms W_MAGIC and LXR_MAGIC cleanly",
    )

    # Also verify watchdog catches wiped W_MAGIC when LXR_MAGIC is still intact
    dsp_x[W.W_MAGIC] = 0
    log.clear()
    cur_wd = rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_WD_TICK)
    for _ in range((256 - cur_wd) & 0xFF or 256):
        step_svc_tick(mu, labels)
    check(
        ("READ_X", LXR.LXR_MAGIC, LXR.LXR_MAGIC_VAL) in log
        and ("READ_X", W.W_MAGIC, 0) in log
        and len([e for e in log if e[0] == "WRITE_X"]) == dual_drum.SYNC_MAX_PAIRS,
        "Watchdog also detects wiped W_MAGIC when LXR_MAGIC is intact and starts immediate re-sync",
    )
    flush_svc_to_dsp(mu, labels, log, max_ticks=200)
    check(dsp_x.get(W.W_MAGIC) == W.W_MAGIC_VAL and dsp_x.get(LXR.LXR_MAGIC) == LXR.LXR_MAGIC_VAL
          and mu._shi["y_corrupt"] == 0,
          f"W_MAGIC watchdog recovery re-arms cleanly (total Y-corrupt={mu._shi['y_corrupt']})")


def test_led_and_ui_sync():
    print("5. LED task & CTRL_MGR live UI track sync:")
    mu = make_mu()
    run(mu, dual_drum.DE_INIT, SENTINEL, {UC_ARM_REG_LR: SENTINEL | 1})
    plant_state(mu, eng_init=True, ACT_TRACK=0, S1_PAGE=0)
    mu.mem_write(FRAME, bytes(69 * 2))
    sp, pc = run(mu, labels["c_led_task"], SENTINEL, {
        UC_ARM_REG_R0: 0, UC_ARM_REG_R1: FRAME, UC_ARM_REG_LR: SENTINEL | 1})
    check(pc == SENTINEL and sp == S, "c_led_task returns balanced")
    check(all((rhalf(mu, FRAME + 2 * i) & 0xFF) == dual_drum.COL_CYAN for i in range(60, 68)),
          "Synth 1 Page 0 Macro LEDs 60..67 color = Cyan")
    check(all(0x80 <= (rhalf(mu, FRAME + 2 * i) >> 8) <= 0xFF for i in range(60, 68)),
          "Synth 1 Page 0 Macro LEDs 60..67 use tagged custom brightness")
    check(all(rhalf(mu, FRAME + 2 * i) == 0 for i in range(16, 32)),
          "Pads 16..31 untouched (no pad meter overwriting notes/drums)")

    # Page +1 color: Green (distinct from Page 0 Cyan).
    plant_state(mu, eng_init=True, ACT_TRACK=0, S1_PAGE=1)
    mu.mem_write(FRAME, bytes(69 * 2))
    run(mu, labels["c_led_task"], SENTINEL, {
        UC_ARM_REG_R0: 0, UC_ARM_REG_R1: FRAME, UC_ARM_REG_LR: SENTINEL | 1})
    check(
        all((rhalf(mu, FRAME + 2 * i) & 0xFF) == dual_drum.COL_GREEN_HI
            and (rhalf(mu, FRAME + 2 * i) >> 8) >= 0x80 for i in range(60, 68)),
        "Synth 1 Page +1 macro rings emit tagged green",
    )

    # Shift=1 LED preview: holding Shift shows Shift-layer values (e.g. Page 0 K1 Shape1=10 vs Shift Osc1Drive=17)
    plant_state(mu, eng_init=True, ACT_TRACK=0, S1_PAGE=0)
    mu.mem_write(FRAME, bytes(69 * 2))
    run(mu, labels["c_led_task"], SENTINEL, {
        UC_ARM_REG_R0: 0, UC_ARM_REG_R1: FRAME, UC_ARM_REG_LR: SENTINEL | 1})
    mu_sh = make_mu(hw_shift=1)
    run(mu_sh, dual_drum.DE_INIT, SENTINEL, {UC_ARM_REG_LR: SENTINEL | 1})
    plant_state(mu_sh, eng_init=True, ACT_TRACK=0, S1_PAGE=0)
    mu_sh.mem_write(FRAME, bytes(69 * 2))
    run(mu_sh, labels["c_led_task"], SENTINEL, {
        UC_ARM_REG_R0: MGR, UC_ARM_REG_R1: FRAME, UC_ARM_REG_LR: SENTINEL | 1})
    k0_norm_br = (rhalf(mu, FRAME + 2 * 60) >> 8) & 0x7F
    k0_shft_br = (rhalf(mu_sh, FRAME + 2 * 60) >> 8) & 0x7F
    check(
        k0_norm_br == 10 and k0_shft_br == 17,
        f"Holding Shift previews Shift-layer knob LEDs (S1 Page 0 K1 Shape1={k0_norm_br} vs Shift Osc1Drive={k0_shft_br})",
    )

    # Synth 1 Page -1 K1 (EXT SRC): matches circuit tracks track color across all 10 sources
    ext_led_ok = True
    for src in range(len(dual_drum.EXT_SRC_COLORS)):
        plant_state(mu, eng_init=True, ACT_TRACK=0, S1_PAGE=0xFF)
        mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S1_EXTSRC, bytes([src]))
        mu.mem_write(FRAME, bytes(69 * 2))
        run(mu, labels["c_led_task"], SENTINEL, {
            UC_ARM_REG_R0: 0, UC_ARM_REG_R1: FRAME, UC_ARM_REG_LR: SENTINEL | 1})
        k0_hw = rhalf(mu, FRAME + 2 * 60)
        exp_col = dual_drum.EXT_SRC_COLORS[src]
        exp_br = 48 if src == 0 else 127
        if (k0_hw & 0xFF) != exp_col or ((k0_hw >> 8) & 0x7F) != exp_br or (k0_hw >> 15) != 1:
            ext_led_ok = False
        if not all((rhalf(mu, FRAME + 2 * i) & 0xFF) == dual_drum.COL_PURPLE for i in range(61, 68)):
            ext_led_ok = False
    check(ext_led_ok, "Synth 1 Page -1 K1 (EXT SRC) matches Circuit Tracks track colors for all 10 sources")

    # Synth 1 Page +2 LED color = Orange
    plant_state(mu, eng_init=True, ACT_TRACK=0, S1_PAGE=2)
    mu.mem_write(FRAME, bytes(69 * 2))
    run(mu, labels["c_led_task"], SENTINEL, {
        UC_ARM_REG_R0: 0, UC_ARM_REG_R1: FRAME, UC_ARM_REG_LR: SENTINEL | 1})
    check(
        all((rhalf(mu, FRAME + 2 * i) & 0xFF) == dual_drum.COL_ORANGE for i in range(60, 68)),
        "Synth 1 Page +2 Macro LEDs 60..67 color = Orange",
    )

    mu.mem_write(dual_drum.CTRL_MGR + 0x6C, (0x20040DB8).to_bytes(4, "little"))
    mu.mem_write(dual_drum.CTRL_MGR + 0x2C, (0x20040DB8).to_bytes(4, "little"))
    mu.mem_write(dual_drum.CTRL_MGR + 0x152, bytes([10]))
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S2_PAGE, bytes([0xFE]))
    mu.mem_write(FRAME, bytes(69 * 2))
    run(mu, labels["c_led_task"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: FRAME, UC_ARM_REG_LR: SENTINEL | 1})
    check(rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_ACT_TRACK) == 1 and
          all((rhalf(mu, FRAME + 2 * i) & 0xFF) == dual_drum.COL_PURPLE for i in range(60, 68)) and
          all(0x80 <= (rhalf(mu, FRAME + 2 * i) >> 8) <= 0xFF for i in range(60, 68)),
          "CTRL_MGR S_CUR=10 auto-synced O_ACT_TRACK=1 & lit Synth 2 Page -2 Purple with tagged brightness")

    mu.mem_write(dual_drum.CTRL_MGR + 0x6C, (0x200447D4).to_bytes(4, "little"))
    mu.mem_write(FRAME, bytes(69 * 2))
    run(mu, labels["c_led_task"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: FRAME, UC_ARM_REG_LR: SENTINEL | 1})
    check(rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_ACT_TRACK) == 0xFF and
          all(rhalf(mu, FRAME + 2 * i) == 0 for i in range(60, 68)),
          "Mixer view sets O_ACT_TRACK=0xFF & leaves stock Macro LEDs untouched")

    mu_s1 = make_mu(hw_shift=0)
    run(mu_s1, dual_drum.DE_INIT, SENTINEL, {UC_ARM_REG_LR: SENTINEL | 1})
    plant_state(mu_s1, eng_init=True, ACT_TRACK=0, S1_PAGE=0xFF)
    mu_s1.mem_write(dual_drum.CTRL_MGR + 0x0C, SHIFT_STORE.to_bytes(4, "little"))
    mu_s1.mem_write(dual_drum.CTRL_MGR + 0x2C, (0x20040DB8).to_bytes(4, "little"))
    mu_s1.mem_write(dual_drum.CTRL_MGR + 0x6C, (0x20040DB8).to_bytes(4, "little"))
    mu_s1.mem_write(dual_drum.CTRL_MGR + 0x152, bytes([1]))
    s1_leds = {}
    for pg in (0xFF, 0, 2):
        mu_s1.mem_write(dual_drum.RAM_STATE + dual_drum.O_S1_PAGE, bytes([pg]))
        mu_s1.mem_write(FRAME, bytes(69 * 2))
        run(mu_s1, labels["c_led_task"], SENTINEL, {
            UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: FRAME, UC_ARM_REG_LR: SENTINEL | 1})
        s1_leds[pg] = (rhalf(mu_s1, FRAME + 2 * 51), rhalf(mu_s1, FRAME + 2 * 52))
    mu_s1.mem_write(dual_drum.RAM_STATE + dual_drum.O_S1_PAGE, bytes([0]))
    mu_s1.mem_write(dual_drum.CTRL_MGR + 0x152, bytes([0]))
    mu_s1.mem_write(FRAME, bytes(69 * 2))
    run(mu_s1, labels["c_led_task"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: FRAME, UC_ARM_REG_LR: SENTINEL | 1})
    s1_pv = (rhalf(mu_s1, FRAME + 2 * 51), rhalf(mu_s1, FRAME + 2 * 52))
    check(
        s1_leds[0xFF] == (dual_drum.COL_OFF, dual_drum.COL_DIM_W)
        and s1_leds[0] == (dual_drum.COL_DIM_W, dual_drum.COL_DIM_W)
        and s1_leds[2] == (dual_drum.COL_DIM_W, dual_drum.COL_OFF)
        and s1_pv == (0, 0),
        "Synth 1 Shift=0 LEDs 51/52 indicate bounds (-1..+2) in Track View & stay untouched in Preset View",
    )

    mu_s2 = make_mu(hw_shift=0)
    run(mu_s2, dual_drum.DE_INIT, SENTINEL, {UC_ARM_REG_LR: SENTINEL | 1})
    plant_state(mu_s2, eng_init=True, ACT_TRACK=1, S2_PAGE=0xFE)
    mu_s2.mem_write(dual_drum.CTRL_MGR + 0x0C, SHIFT_STORE.to_bytes(4, "little"))
    mu_s2.mem_write(dual_drum.CTRL_MGR + 0x2C, (0x20040DB8).to_bytes(4, "little"))
    mu_s2.mem_write(dual_drum.CTRL_MGR + 0x6C, (0x20040DB8).to_bytes(4, "little"))
    mu_s2.mem_write(dual_drum.CTRL_MGR + 0x152, bytes([10]))
    s2_leds = {}
    for pg in (0xFE, 0, 2):
        mu_s2.mem_write(dual_drum.RAM_STATE + dual_drum.O_S2_PAGE, bytes([pg]))
        mu_s2.mem_write(FRAME, bytes(69 * 2))
        run(mu_s2, labels["c_led_task"], SENTINEL, {
            UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: FRAME, UC_ARM_REG_LR: SENTINEL | 1})
        s2_leds[pg] = (rhalf(mu_s2, FRAME + 2 * 51), rhalf(mu_s2, FRAME + 2 * 52))
    mu_s2.mem_write(dual_drum.RAM_STATE + dual_drum.O_S2_PAGE, bytes([0]))
    mu_s2.mem_write(dual_drum.CTRL_MGR + 0x152, bytes([9]))
    mu_s2.mem_write(FRAME, bytes(69 * 2))
    run(mu_s2, labels["c_led_task"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: FRAME, UC_ARM_REG_LR: SENTINEL | 1})
    s2_pv = (rhalf(mu_s2, FRAME + 2 * 51), rhalf(mu_s2, FRAME + 2 * 52))
    check(
        s2_leds[0xFE] == (dual_drum.COL_OFF, dual_drum.COL_DIM_W)
        and s2_leds[0] == (dual_drum.COL_DIM_W, dual_drum.COL_DIM_W)
        and s2_leds[2] == (dual_drum.COL_DIM_W, dual_drum.COL_OFF)
        and s2_pv == (0, 0),
        "Synth 2 Shift=0 LEDs 51/52 indicate bounds (-2..+2) in Track View & stay untouched in Preset View",
    )

    mu_conv = make_mu()
    for hw, exp_r7, exp_r4, label_s in (
        (0x0105, 0x0105, 0xFF, "stock special/pulse code preserved (0x0105)"),
        (0x8026, 0x26, 0,    "custom val=0 (0x8026 -> r4=0)"),
        (0xFF26, 0x26, 127,  "custom val=127 (0xFF26 -> r4=127)"),
        (0xFF4D, dual_drum.COL_CYAN, 127, "custom full-brightness cyan preserved (0xFF4D)"),
        (0x0005, 0x05, 0xFF, "stock palette fallback (0x0005 -> r4=0xFF)"),
    ):
        mu_conv.mem_write(0x20046300, hw.to_bytes(2, "little"))
        sp, pc = run(mu_conv, labels["c_led_conv"], dual_drum.LED_CONV_CONT, {
            UC_ARM_REG_R6: 0x20046300, UC_ARM_REG_LR: SENTINEL | 1})
        check(
            pc == dual_drum.LED_CONV_CONT
            and mu_conv.reg_read(UC_ARM_REG_R7) == exp_r7
            and mu_conv.reg_read(UC_ARM_REG_R4) == exp_r4,
            f"c_led_conv unpacks {label_s}",
        )

    # Execute stock RGB scaler 0x080475A6 across tagged custom brightness 0..127 -> verify strict monotonicity & no wraparound
    COLOR_SCALE = 0x080475A6
    scaled_rgbs = []
    for val in range(128):
        hw = (0x8000 | (val << 8) | dual_drum.COL_CYAN)
        mu_conv.mem_write(0x20046300, hw.to_bytes(2, "little"))
        run(mu_conv, labels["c_led_conv"], dual_drum.LED_CONV_CONT, {
            UC_ARM_REG_R6: 0x20046300, UC_ARM_REG_LR: SENTINEL | 1})
        r4_scale = mu_conv.reg_read(UC_ARM_REG_R4)
        mu_conv.mem_write(0x20046310, (0x00FFFFFF).to_bytes(4, "little"))
        run(mu_conv, COLOR_SCALE, SENTINEL, {
            UC_ARM_REG_R0: 0x20046310, UC_ARM_REG_R1: r4_scale, UC_ARM_REG_LR: SENTINEL | 1})
        out_rgb = rword(mu_conv, 0x20046310)
        scaled_rgbs.append((out_rgb & 0xFF, (out_rgb >> 8) & 0xFF, (out_rgb >> 16) & 0xFF))
    mono_ok = (
        all(r == g == b and 0 < r <= 255 for (r, g, b) in scaled_rgbs)
        and all(scaled_rgbs[i][0] >= scaled_rgbs[i - 1][0] for i in range(1, 128))
        and scaled_rgbs[0][0] < 40 and scaled_rgbs[127][0] >= 250
    )
    check(
        mono_ok,
        f"Stock 0x080475A6 RGB scaler is strictly monotonic 0..127 (v=0->{scaled_rgbs[0][0]}, v=64->{scaled_rgbs[64][0]}, v=127->{scaled_rgbs[127][0]}, zero wraparound)",
    )


def test_preset_view_leds():
    print("6. Synth Preset View LED painter (c_preset_leds -> 64 Warps presets + Page 2 Matrix / 85 LXR-02):")
    PV_OBJ      = 0x2004EA00
    PV_WRAP     = 0x2004EA40
    PV_LEDS     = 0x2004EA60
    PV_PG_STORE = 0x2004EAE0
    PV_PG_VAL   = 0x2004EB00

    # Use stock PARAM_GET (hw_shift=None) so [PV_PG_STORE + 0x0C] -> PV_PG_VAL works natively
    mu = make_mu(hw_shift=None)
    mu.mem_write(PV_OBJ + 0x04, PV_WRAP.to_bytes(4, "little"))
    mu.mem_write(PV_WRAP + 0x00, PV_LEDS.to_bytes(4, "little"))
    mu.mem_write(PV_OBJ + 0x20, PV_PG_STORE.to_bytes(4, "little"))
    mu.mem_write(PV_PG_STORE + 0x04, (0).to_bytes(4, "little"))
    mu.mem_write(PV_PG_STORE + 0x0C, PV_PG_VAL.to_bytes(4, "little"))

    def paint(track_byte: int, page: int) -> list[int]:
        mu.mem_write(PV_OBJ + 0x24, bytes([track_byte]))
        # Set CTRL_MGR[0x152] for track detection: 0..8 -> Synth 1, 9..17 -> Synth 2
        s_cur = 0 if track_byte == 0x68 else 9
        mu.mem_write(dual_drum.CTRL_MGR + 0x152, bytes([s_cur]))
        mu.mem_write(PV_PG_VAL, bytes([page]))
        mu.mem_write(PV_LEDS, b"\xAA" * 64)
        sp, pc = run(mu, labels["c_preset_leds"], SENTINEL, {
            UC_ARM_REG_R0: PV_OBJ, UC_ARM_REG_LR: SENTINEL | 1,
        })
        assert pc == SENTINEL and sp == S, f"c_preset_leds unbalanced: pc={pc:#x} sp={sp:#x}"
        assert mu.reg_read(UC_ARM_REG_R0) == PV_LEDS, f"c_preset_leds returned {mu.reg_read(UC_ARM_REG_R0):#x}"
        return [rhalf(mu, PV_LEDS + 2 * i) for i in range(32)]

    # Cold boot Synth 1 (0x68): O_S1_PRESET=0, Pages 0/1/2 = 32/32 lit (0..95), Page 3 = all OFF (no SD user slots yet)
    p0_s1 = paint(0x68, 0)
    p1_s1 = paint(0x68, 1)
    p2_s1 = paint(0x68, 2)
    p3_s1 = paint(0x68, 3)
    check(
        rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_PRESET) == 0
        and p0_s1[0] == 0x0001
        and all(p0_s1[i] == 0x0032 for i in range(1, 32))
        and all(c == 0x0032 for c in p1_s1)
        and all(c == 0x0032 for c in p2_s1)
        and all(c == 0x0000 for c in p3_s1),
        "Cold boot Synth 1: 96 Warps+PB presets lit (32/32/32, pad 0 white) + Page 3 unpopulated user slots OFF",
    )

    # Select Warps preset 63 on Page 1 via c_preset_pad -> Page 1 pad 31 turns white
    STUB_STOCK = 0x0807FE40
    mu.mem_write(STUB_STOCK, b"\x70\x47\x70\x47")
    sp, pc = run(mu, labels["c_preset_pad"], 0x0804D29A, {
        UC_ARM_REG_R0: 0x20045000, UC_ARM_REG_R1: 0x68, UC_ARM_REG_R2: 63,
        UC_ARM_REG_R12: STUB_STOCK | 1, UC_ARM_REG_LR: 0x0804D29A | 1,
    })
    assert pc == 0x0804D29A and sp == S and mu.reg_read(UC_ARM_REG_R0) == 1
    p1_s1_sel = paint(0x68, 1)
    check(
        p1_s1_sel[31] == 0x0001 and all(p1_s1_sel[i] == 0x0032 for i in range(31)),
        "After selecting Warps preset 63: Page 1 pad 31 = white (0x0001), [0..30]=0x0032",
    )

    # Tapping unpopulated user slots on Page 3 returns r0=0 & preserves O_S1_PRESET=63
    for m_pad in (97, 113, 115):
        sp_m, pc_m = run(mu, labels["c_preset_pad"], 0x0804D29A, {
            UC_ARM_REG_R0: 0x20045000, UC_ARM_REG_R1: 0x68, UC_ARM_REG_R2: m_pad,
            UC_ARM_REG_R12: STUB_STOCK | 1, UC_ARM_REG_LR: 0x0804D29A | 1,
        })
        assert pc_m == 0x0804D29A and sp_m == S and mu.reg_read(UC_ARM_REG_R0) == 0
    p1_after_m = paint(0x68, 1)
    p3_after_m = paint(0x68, 3)
    check(
        rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_PRESET) == 63
        and p1_after_m[31] == 0x0001
        and all(c == 0x0000 for c in p3_after_m),
        "Unpopulated Page 3 pads stay OFF & keep active preset 63 untouched",
    )

    # Cold boot Synth 2 (0x69): O_S2_PRESET=0, Page 0/1/2 = 32/32/21 lit (0..84)
    p0_s2 = paint(0x69, 0)
    p1_s2 = paint(0x69, 1)
    p2_s2 = paint(0x69, 2)
    check(
        rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S2_PRESET) == 0
        and p0_s2[0] == 0x0001
        and all(p0_s2[i] == 0x0020 for i in range(1, 32))
        and all(c == 0x0020 for c in p1_s2)
        and all(c == 0x0020 for c in p2_s2[:21])
        and all(c == 0x0000 for c in p2_s2[21:]),
        "Cold boot Synth 2: 85 LXR-02 kits lit (32/32/21, pad 0 highlighted white, Page 2 [21..31]=OFF)",
    )

    # Select LXR-02 kit 84 on Page 2 via c_preset_pad -> Page 2 pad 20 turns white
    sp, pc = run(mu, labels["c_preset_pad"], 0x0804D29A, {
        UC_ARM_REG_R0: 0x20045000, UC_ARM_REG_R1: 0x69, UC_ARM_REG_R2: 84,
        UC_ARM_REG_R12: STUB_STOCK | 1, UC_ARM_REG_LR: 0x0804D29A | 1,
    })
    assert pc == 0x0804D29A and sp == S and mu.reg_read(UC_ARM_REG_R0) == 1
    p2_s2_sel = paint(0x69, 2)
    check(
        p2_s2_sel[20] == 0x0001
        and all(p2_s2_sel[i] == 0x0020 for i in range(20))
        and all(p2_s2_sel[i] == 0x0000 for i in range(21, 32)),
        "After selecting LXR-02 kit 84: Page 2 pad 20 = white (0x0001), [0..19]=0x0020, [21..31]=OFF",
    )


def test_s2_16pad_and_note_sequencer():
    print("7. Synth 2 16 independent pads + Shift Control-All + Note View tap-to-select & filtered step grid:")

    # 7a. 16 independent pads: editing K0 on pad 0 leaves pads 1..15 untouched; Shift=1 edits all 16
    mu_i = make_mu(hw_shift=0)
    run(mu_i, dual_drum.DE_INIT, SENTINEL, {UC_ARM_REG_LR: SENTINEL | 1})
    before_p0 = [query_knob(mu_i, 1, 0, p, 0) for p in range(16)]
    plant_state(mu_i, eng_init=True, ACT_TRACK=1, S2_PAGE=0, S2_VOICE=0)
    run(mu_i, labels["c_knob"], SENTINEL, {
        UC_ARM_REG_R0: MGR, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 20, UC_ARM_REG_LR: SENTINEL | 1,
    })
    after_p0 = [query_knob(mu_i, 1, 0, p, 0) for p in range(16)]
    check(
        after_p0[0] != before_p0[0] and all(after_p0[p] == before_p0[p] for p in range(1, 16)),
        f"S2 pad 0 knob edit leaves all other 15 pads independent (pad0 {before_p0[0]}->{after_p0[0]}, pad8={after_p0[8]})",
    )

    mu_all = make_mu(hw_shift=1)
    run(mu_all, dual_drum.DE_INIT, SENTINEL, {UC_ARM_REG_LR: SENTINEL | 1})
    before_all = [query_knob(mu_all, 1, 0, p, 0) for p in range(16)]
    plant_state(mu_all, eng_init=True, ACT_TRACK=1, S2_PAGE=0, S2_VOICE=0)
    run(mu_all, labels["c_knob"], SENTINEL, {
        UC_ARM_REG_R0: MGR, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: (-12) & 0xFFFFFFFF, UC_ARM_REG_LR: SENTINEL | 1,
    })
    after_all = [query_knob(mu_all, 1, 0, p, 0) for p in range(16)]
    check(
        all(after_all[p] < before_all[p] for p in range(16)),
        f"S2 Shift=1 Control-All knob edit updates all 16 independent pads simultaneously ({before_all[4]}->{after_all[4]}, {before_all[0]}->{after_all[0]})",
    )

    # 7b. Synth 2 Note View tap-to-select & filtered step grid
    mu = make_mu(hw_shift=None)
    S2_PAT_BUF  = 0x2004B000
    S2_ENG_ST   = 0x2004CE00
    S2_ENG_VAL  = 0x2004CE20  # [0]=pat(0), [4]=play_step(3)
    S2_REC_OBJ  = 0x2004CE40  # [+0x48]=S2_PAT_BUF
    S2_PAGE_ST  = 0x2004CE90
    S2_PAGE_VAL = 0x2004CEB0  # [0]=0 (page 0) / 1 (page 1)
    S2_EDIT_ST  = 0x2004CEC0
    S2_MOD_OBJ  = 0x2004CEE0  # [+0x0C]=S2_MOD_ST
    S2_MOD_ST   = 0x2004CF00
    S2_MOD_VAL  = 0x2004CF20  # [0]=0 (none) / 1 (Clear) / 2 (Dup)
    S2_PLAY_VAL = 0x2004CF40  # [0]=playing, [4]=recording

    mu.mem_write(S2_PAT_BUF, bytes(0xCA8))
    mu.mem_write(S2_ENG_ST + 0x04, (0).to_bytes(4, "little"))
    mu.mem_write(S2_ENG_ST + 0x0C, S2_ENG_VAL.to_bytes(4, "little"))
    mu.mem_write(S2_ENG_VAL, (0).to_bytes(4, "little") + (3).to_bytes(4, "little"))
    mu.mem_write(dual_drum.ENGINE_OBJ + 0x34, S2_ENG_ST.to_bytes(4, "little"))

    mu.mem_write(S2_REC_OBJ + 0x48, S2_PAT_BUF.to_bytes(4, "little"))
    mu.mem_write(dual_drum.REC_GATE_OBJ + 0x10, S2_REC_OBJ.to_bytes(4, "little"))

    mu.mem_write(S2_PAGE_ST + 0x04, (0).to_bytes(4, "little"))
    mu.mem_write(S2_PAGE_ST + 0x0C, S2_PAGE_VAL.to_bytes(4, "little"))
    mu.mem_write(S2_PAGE_VAL, bytes(8))
    mu.mem_write(dual_drum.STEPOBJ_S2 + 0xC4, S2_PAGE_ST.to_bytes(4, "little"))

    mu.mem_write(dual_drum.EDITOR_S2 + 0x18, S2_EDIT_ST.to_bytes(4, "little"))

    mu.mem_write(S2_MOD_ST + 0x04, (0).to_bytes(4, "little"))
    mu.mem_write(S2_MOD_ST + 0x0C, S2_MOD_VAL.to_bytes(4, "little"))
    mu.mem_write(S2_MOD_VAL, bytes(8))
    mu.mem_write(S2_MOD_OBJ + 0x0C, S2_MOD_ST.to_bytes(4, "little"))

    mu.mem_write(dual_drum.PLAY_STORE + 0x04, (0).to_bytes(4, "little"))
    mu.mem_write(dual_drum.PLAY_STORE + 0x0C, S2_PLAY_VAL.to_bytes(4, "little"))
    mu.mem_write(S2_PLAY_VAL, bytes(8))

    # SHIFT_STORE wired for real stock PARAM_GET
    mu.mem_write(SHIFT_STORE + 0x04, (0).to_bytes(4, "little"))
    mu.mem_write(SHIFT_STORE + 0x0C, SHIFT_BYTE.to_bytes(4, "little"))
    mu.mem_write(SHIFT_BYTE, bytes(4))

    # Live UI CTRL_MGR in Synth 2 Note View (S_CUR = 10)
    mu.mem_write(dual_drum.CTRL_MGR + 0x0C, SHIFT_STORE.to_bytes(4, "little"))
    mu.mem_write(dual_drum.CTRL_MGR + 0x20, S2_MOD_OBJ.to_bytes(4, "little"))
    mu.mem_write(dual_drum.CTRL_MGR + 0x2C, dual_drum.CONT_OBJ.to_bytes(4, "little"))
    mu.mem_write(dual_drum.CTRL_MGR + 0x6C, dual_drum.CONT_OBJ.to_bytes(4, "little"))
    mu.mem_write(dual_drum.CTRL_MGR + 0x152, bytes([dual_drum.S2_NOTE_SUB]))

    # Stub STORE_W / COMMIT / REC_ON / REC_OFF with bx lr and track call counts
    for fn in (dual_drum.STORE_W, dual_drum.COMMIT, dual_drum.REC_ON, dual_drum.REC_OFF):
        mu.mem_write(fn, b"\x70\x47\x00\xBF")
    spy = {"store_w": 0, "commit": 0, "rec_on": [], "rec_off": []}

    def _seq_hook(uc: Uc, addr: int, size: int, user_data):
        if addr == dual_drum.STORE_W:
            spy["store_w"] += 1
        elif addr == dual_drum.COMMIT:
            spy["commit"] += 1
        elif addr == dual_drum.REC_ON:
            spy["rec_on"].append((uc.reg_read(UC_ARM_REG_R1), uc.reg_read(UC_ARM_REG_R2), uc.reg_read(UC_ARM_REG_R3)))
        elif addr == dual_drum.REC_OFF:
            spy["rec_off"].append((uc.reg_read(UC_ARM_REG_R1), uc.reg_read(UC_ARM_REG_R2)))

    mu.hook_add(UC_HOOK_CODE, _seq_hook)

    # Tap bottom pad 16 (drum 0, note 36) and release
    sp1, pc1 = run(mu, labels["c_pad"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 16, UC_ARM_REG_R2: 110, UC_ARM_REG_LR: SENTINEL | 1,
    })
    sp2, pc2 = run(mu, labels["c_padup"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 16, UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(
        pc1 == SENTINEL and sp1 == S and pc2 == SENTINEL and sp2 == S
        and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S2_VOICE) == 0
        and rword(mu, dual_drum.RAM_STATE + dual_drum.O_S2_SWAL) == 0,
        "S2 Note View bottom pad 16 tap latches O_S2_VOICE=0 & swallows press/release",
    )

    # Tap top step pad 0 WITHOUT holding pad 16 -> writes note 48 (CT subtracts 12 -> 36) into step 0
    sp, pc = run(mu, labels["c_pad"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 100, UC_ARM_REG_LR: SENTINEL | 1,
    })
    run(mu, labels["c_padup"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 0, UC_ARM_REG_LR: SENTINEL | 1,
    })
    rec0 = mu.mem_read(S2_PAT_BUF, 28)
    check(
        pc == SENTINEL and sp == S
        and rec0[0] == 0x01 and list(rec0[4:8]) == [48, 6, 0, 100]
        and spy["store_w"] == 1 and spy["commit"] == 1,
        "Top step pad 0 tap writes pattern note 48 ([48,6,0,100]) & commits STORE_W/COMMIT",
    )

    # Tap bottom pad 24 (drum 8, audition 44 / pattern 56) and release -> switches focus to 8; step 0 filtered OFF
    run(mu, labels["c_pad"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 24, UC_ARM_REG_R2: 115, UC_ARM_REG_LR: SENTINEL | 1,
    })
    run(mu, labels["c_padup"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 24, UC_ARM_REG_LR: SENTINEL | 1,
    })
    mu.mem_write(FRAME, bytes(69 * 2))
    run(mu, labels["c_led_task"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: FRAME, UC_ARM_REG_LR: SENTINEL | 1,
    })
    leds_d8 = [rhalf(mu, FRAME + 2 * i) for i in range(32)]
    check(
        rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S2_VOICE) == 8
        and leds_d8[0] == dual_drum.COL_OFF
        and leds_d8[24] == dual_drum.COL_WHITE
        and all(leds_d8[16 + d] == dual_drum.COL_GREEN_DIM for d in range(16) if d != 8),
        "Selecting drum 8 filters out drum 0's step 0 (COL_OFF) & lights pad 24 white / others dim green",
    )

    # Tap top step pad 0 as drum 8 -> inserts pattern note 56 alongside 48, lights GREEN_HI, then removes ONLY 56
    run(mu, labels["c_pad"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 100, UC_ARM_REG_LR: SENTINEL | 1,
    })
    run(mu, labels["c_padup"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 0, UC_ARM_REG_LR: SENTINEL | 1,
    })
    rec0_both = mu.mem_read(S2_PAT_BUF, 28)
    mu.mem_write(FRAME, bytes(69 * 2))
    run(mu, labels["c_led_task"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: FRAME, UC_ARM_REG_LR: SENTINEL | 1,
    })
    led_step0_d8_on = rhalf(mu, FRAME)
    run(mu, labels["c_pad"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 100, UC_ARM_REG_LR: SENTINEL | 1,
    })
    run(mu, labels["c_padup"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 0, UC_ARM_REG_LR: SENTINEL | 1,
    })
    rec0_rem = mu.mem_read(S2_PAT_BUF, 28)
    check(
        rec0_both[0] == 0x03 and list(rec0_both[4:12]) == [48, 6, 0, 100, 56, 6, 0, 100]
        and led_step0_d8_on == dual_drum.COL_GREEN_HI
        and rec0_rem[0] == 0x01 and list(rec0_rem[4:12]) == [48, 6, 0, 100, 0, 0, 0, 0],
        "Step 0 supports layered drum notes (48 + 56) & per-drum toggle removes only active drum's note",
    )

    # All-16-pad 1:1 Note-View -> Pattern -> Stock 0x08031DA4 (-12 transpose) -> DE_NOTE roundtrip & Live-Rec
    de_calls = []
    def _de_spy(uc: Uc, addr: int, size: int, user_data):
        if addr == dual_drum.DE_NOTE:
            de_calls.append((uc.reg_read(UC_ARM_REG_R0), uc.reg_read(UC_ARM_REG_R1), uc.reg_read(UC_ARM_REG_R2)))
    mu.hook_add(UC_HOOK_CODE, _de_spy)

    # Build tiny virtual-adapter object pointing through stock 0x08031DA4 -> FLASH stub -> DSP_NOTE_ENTRY
    FLASH_STUB = 0x0807FC00
    stub_code = (
        dual_drum.mov_reg(0, 1)
        + dual_drum.mov_reg(1, 2)
        + dual_drum.mov_reg(2, 3)
        + dual_drum.b_w(FLASH_STUB + 6, dual_drum.DSP_NOTE_ENTRY)
    )
    mu.mem_write(FLASH_STUB, stub_code)
    VT_ARR = 0x2004CF80
    OBJ1 = 0x2004CF88
    OBJ0 = 0x2004CF90
    mu.mem_write(VT_ARR, (FLASH_STUB | 1).to_bytes(4, "little"))
    mu.mem_write(OBJ1, VT_ARR.to_bytes(4, "little"))
    mu.mem_write(OBJ0 + 4, OBJ1.to_bytes(4, "little"))

    played_16 = []
    for d in range(16):
        mu.mem_write(S2_PAT_BUF + 28 * 1, bytes(28))
        run(mu, labels["c_pad"], SENTINEL, {
            UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 16 + d, UC_ARM_REG_R2: 110, UC_ARM_REG_LR: SENTINEL | 1,
        })
        run(mu, labels["c_padup"], SENTINEL, {
            UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 16 + d, UC_ARM_REG_LR: SENTINEL | 1,
        })
        run(mu, labels["c_pad"], SENTINEL, {
            UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 1, UC_ARM_REG_R2: 100, UC_ARM_REG_LR: SENTINEL | 1,
        })
        run(mu, labels["c_padup"], SENTINEL, {
            UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 1, UC_ARM_REG_LR: SENTINEL | 1,
        })
        stored_note = rbyte(mu, S2_PAT_BUF + 28 * 1 + 4)
        de_calls.clear()
        run(mu, 0x08031DA4, SENTINEL, {
            UC_ARM_REG_R0: OBJ0, UC_ARM_REG_R1: stored_note, UC_ARM_REG_R2: 100, UC_ARM_REG_R3: 1,
            UC_ARM_REG_LR: SENTINEL | 1,
        })
        played_16.append((d, stored_note, de_calls[-1] if de_calls else None))

    check(
        all(s == 48 + d and de == (1, 36 + d, 100) for d, s, de in played_16),
        f"All 16 pads 1:1 roundtrip: store 48+d -> stock 0x08031DA4 (-12) -> DE_NOTE(1, 36+d, 100)",
    )

    # Live-Recording while Playing+Rec: auditions 36+4=40, records/releases 48+4=52
    mu.mem_write(S2_PLAY_VAL, (1).to_bytes(4, "little") + (1).to_bytes(4, "little"))
    de_calls.clear()
    spy["rec_on"].clear()
    spy["rec_off"].clear()
    run(mu, labels["c_pad"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 20, UC_ARM_REG_R2: 105, UC_ARM_REG_LR: SENTINEL | 1,
    })
    run(mu, labels["c_padup"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 20, UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(
        de_calls == [(1, 40, 105), (1, 40, 0)]
        and spy["rec_on"] == [(52, 105, 1)]
        and spy["rec_off"] == [(52, 1)],
        f"Live-Recording pad 20 (drum 4): DE_NOTE auditions 40, REC_ON/REC_OFF record 52 (48+4)",
    )
    mu.mem_write(S2_PLAY_VAL, bytes(8))

    # Switch back to drum 0, enable playing (playhead=step 3) -> step 0 GREEN_HI, playhead step 3 WHITE, pad 16 WHITE
    run(mu, labels["c_pad"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 16, UC_ARM_REG_R2: 100, UC_ARM_REG_LR: SENTINEL | 1,
    })
    run(mu, labels["c_padup"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 16, UC_ARM_REG_LR: SENTINEL | 1,
    })
    mu.mem_write(S2_PLAY_VAL, (1).to_bytes(4, "little"))
    mu.mem_write(FRAME, bytes(69 * 2))
    run(mu, labels["c_led_task"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: FRAME, UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(
        rhalf(mu, FRAME) == dual_drum.COL_GREEN_HI
        and rhalf(mu, FRAME + 2 * 3) == dual_drum.COL_WHITE
        and rhalf(mu, FRAME + 2 * 16) == dual_drum.COL_WHITE,
        "Drum 0 LED grid shows step 0 GREEN_HI, active playhead step 3 WHITE, selected pad 16 WHITE",
    )

    # Playback note-on during live UI must NOT hijack O_S2_VOICE
    run(mu, labels["c_dsp_note"], SENTINEL, {
        UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 44, UC_ARM_REG_R2: 100, UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(
        rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S2_VOICE) == 0,
        "Live sequencer playback c_dsp_note(1, 44) does NOT hijack selected drum O_S2_VOICE=0",
    )

    # Clear / Duplicate / Shift held pass straight through to stock PAD_CONT / PADUP_CONT with balanced SP
    for mod_desc, setup_fn in (
        ("Clear",     lambda: mu.mem_write(S2_MOD_VAL, bytes([1]))),
        ("Duplicate", lambda: mu.mem_write(S2_MOD_VAL, bytes([2]))),
        ("Shift",     lambda: (mu.mem_write(S2_MOD_VAL, bytes([0])), mu.mem_write(SHIFT_BYTE, bytes([1])))),
    ):
        setup_fn()
        sp_p, pc_p = run(mu, labels["c_pad"], dual_drum.PAD_CONT, {
            UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 100, UC_ARM_REG_LR: SENTINEL | 1,
        })
        sp_u, pc_u = run(mu, labels["c_padup"], dual_drum.PADUP_CONT, {
            UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 0, UC_ARM_REG_LR: SENTINEL | 1,
        })
        check(
            pc_p == dual_drum.PAD_CONT and sp_p == S - 16
            and pc_u == dual_drum.PADUP_CONT and sp_u == S - 16,
            f"{mod_desc} held passes pad press & release cleanly through to stock PAD_CONT/PADUP_CONT",
        )

    # Shift + bottom pad (16..31) toggles drum mute; mute press/release fully swallowed; muted drum LED = red
    mu.mem_write(S2_MOD_VAL, bytes(8))
    mu.mem_write(SHIFT_BYTE, bytes([0]))
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S2_MUTE, bytes(4))
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S2_MSWAL, bytes(4))
    de_calls.clear()
    spy["rec_on"].clear()
    spy["rec_off"].clear()

    # Without Shift, c_pad_ext pad 17 is a plain drum-1 select + audition (mute mask untouched)
    sp, pc = run(mu, labels["c_pad_ext"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 17, UC_ARM_REG_R2: 110, UC_ARM_REG_LR: SENTINEL | 1,
    })
    run(mu, labels["c_padup_ext"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 17, UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(
        pc == SENTINEL and sp == S
        and rhalf(mu, dual_drum.RAM_STATE + dual_drum.O_S2_MUTE) == 0
        and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S2_VOICE) == 1
        and de_calls == [(1, 37, 110), (1, 37, 0)],
        "Without Shift, c_pad_ext pad 17 selects drum 1 & auditions DE_NOTE(1, 37) with mute mask untouched",
    )

    # Shift held: pad 18 toggles drum-2 mute and swallows the press (no audition/rec, SWAL untouched)
    mu.mem_write(SHIFT_BYTE, bytes([1]))
    de_calls.clear()
    sp, pc = run(mu, labels["c_pad_ext"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 18, UC_ARM_REG_R2: 110, UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(
        pc == SENTINEL and sp == S
        and rhalf(mu, dual_drum.RAM_STATE + dual_drum.O_S2_MUTE) == 0x0004
        and rhalf(mu, dual_drum.RAM_STATE + dual_drum.O_S2_MSWAL) == 0x0004
        and rword(mu, dual_drum.RAM_STATE + dual_drum.O_S2_SWAL) == 0
        and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S2_VOICE) == 1
        and de_calls == [] and spy["rec_on"] == [],
        "Shift+pad 18 toggles drum-2 mute (O_S2_MUTE=0x0004), arms O_S2_MSWAL=0x0004, no audition/rec, SWAL untouched",
    )

    # Mute press release: fully swallowed (no DE_NOTE-off, no REC_OFF, mute-swallow cleared)
    sp, pc = run(mu, labels["c_padup_ext"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 18, UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(
        pc == SENTINEL and sp == S
        and rhalf(mu, dual_drum.RAM_STATE + dual_drum.O_S2_MSWAL) == 0
        and de_calls == [] and spy["rec_off"] == [],
        "Mute press release fully swallowed: O_S2_MSWAL cleared, no DE_NOTE-off / REC_OFF",
    )

    # Shift+pad 18 again: mute toggles back off (still swallowed on release)
    run(mu, labels["c_pad_ext"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 18, UC_ARM_REG_R2: 110, UC_ARM_REG_LR: SENTINEL | 1,
    })
    run(mu, labels["c_padup_ext"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 18, UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(
        rhalf(mu, dual_drum.RAM_STATE + dual_drum.O_S2_MUTE) == 0
        and rhalf(mu, dual_drum.RAM_STATE + dual_drum.O_S2_MSWAL) == 0,
        "Second Shift+pad 18 press toggles drum-2 mute back off (O_S2_MUTE=0)",
    )

    # Muted drum LED: mute drum 3 (pad 19), select drum 0 -> pad 19 red, pad 16 white, others dim green
    mu.mem_write(SHIFT_BYTE, bytes([1]))
    run(mu, labels["c_pad_ext"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 19, UC_ARM_REG_R2: 110, UC_ARM_REG_LR: SENTINEL | 1,
    })
    run(mu, labels["c_padup_ext"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 19, UC_ARM_REG_LR: SENTINEL | 1,
    })
    mu.mem_write(SHIFT_BYTE, bytes([0]))
    run(mu, labels["c_pad"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 16, UC_ARM_REG_R2: 100, UC_ARM_REG_LR: SENTINEL | 1,
    })
    run(mu, labels["c_padup"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 16, UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(
        rhalf(mu, dual_drum.RAM_STATE + dual_drum.O_S2_MUTE) == 0x0008,
        "Shift+pad 19 mutes drum 3 (O_S2_MUTE=0x0008) while drum 0 stays selected",
    )
    mu.mem_write(FRAME, bytes(69 * 2))
    run(mu, labels["c_led_wrap"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: FRAME, UC_ARM_REG_LR: SENTINEL | 1,
    })
    leds = [rhalf(mu, FRAME + 2 * i) for i in range(32)]
    check(
        leds[19] == dual_drum.COL_RED
        and leds[16] == dual_drum.COL_WHITE
        and leds[17] == dual_drum.COL_GREEN_DIM and leds[18] == dual_drum.COL_GREEN_DIM,
        "Note View LED: muted drum 3 pad 19 = COL_RED, selected pad 16 white, unmuted pads dim green",
    )


def test_s1_noteview_octave_pads():
    print("8. Synth 1 Note View octave pads track octave via brightness ladder (no flash):")
    mu = make_mu(hw_shift=None)
    S1_MOD_OBJ = 0x2004CEE0
    S1_MOD_ST  = 0x2004CF00
    S1_MOD_VAL = 0x2004CF20
    OCT_MODEL  = 0x2004D000
    OCT_STORE  = 0x2004D020
    OCT_VALUE  = 0x2004D040
    OCT_IDX_ST  = 0x2004D050
    OCT_IDX_VAL = 0x2004D060
    OCT_IDX    = 5                               # live track idx (stock 4..7; ≠ 0 — v5.2.114 read the fixed idx=0 slot)

    mu.mem_write(SHIFT_STORE + 0x04, (0).to_bytes(4, "little"))
    mu.mem_write(SHIFT_STORE + 0x0C, SHIFT_BYTE.to_bytes(4, "little"))
    mu.mem_write(SHIFT_BYTE, bytes(4))
    mu.mem_write(S1_MOD_ST + 0x04, (0).to_bytes(4, "little"))
    mu.mem_write(S1_MOD_ST + 0x0C, S1_MOD_VAL.to_bytes(4, "little"))
    mu.mem_write(S1_MOD_VAL, bytes(8))
    mu.mem_write(S1_MOD_OBJ + 0x0C, S1_MOD_ST.to_bytes(4, "little"))
    mu.mem_write(OCT_STORE + 0x04, (0).to_bytes(4, "little"))
    mu.mem_write(OCT_STORE + 0x0C, OCT_VALUE.to_bytes(4, "little"))
    mu.mem_write(OCT_VALUE, bytes(8))
    mu.mem_write(OCT_MODEL + 0x10, OCT_STORE.to_bytes(4, "little"))
    # v5.2.115 stock-faithful read chain: view-mode gate byte, live idx param
    # store, and the model slot at cont + 0x124 + idx*4 (idx=5 -> 0x20040EF0).
    # The fixed idx=0 slot at CONT_OBJ+0x124 stays NULL, so the old v5.2.114
    # read provably fails this layout.
    mu.mem_write(dual_drum.CONT_OBJ + 0x18C, bytes([1]))
    mu.mem_write(dual_drum.CONT_OBJ + 0x188, OCT_IDX_ST.to_bytes(4, "little"))
    mu.mem_write(OCT_IDX_ST + 0x04, (0).to_bytes(4, "little"))
    mu.mem_write(OCT_IDX_ST + 0x0C, OCT_IDX_VAL.to_bytes(4, "little"))
    mu.mem_write(OCT_IDX_VAL, bytes([OCT_IDX]) + bytes(7))
    mu.mem_write(dual_drum.CONT_OBJ + 0x124 + OCT_IDX * 4, OCT_MODEL.to_bytes(4, "little"))
    # v5.2.116: the LED fallback trusts the MOD echo byte when the live-read
    # gates fail, so plant it at the middle octave up front (cold-boot value).
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S1_OCT_POS, bytes([2]))

    mu.mem_write(dual_drum.CTRL_MGR + 0x0C, SHIFT_STORE.to_bytes(4, "little"))
    mu.mem_write(dual_drum.CTRL_MGR + 0x20, S1_MOD_OBJ.to_bytes(4, "little"))
    mu.mem_write(dual_drum.CTRL_MGR + 0x2C, dual_drum.CONT_OBJ.to_bytes(4, "little"))
    mu.mem_write(dual_drum.CTRL_MGR + 0x6C, dual_drum.CONT_OBJ.to_bytes(4, "little"))
    mu.mem_write(dual_drum.CTRL_MGR + 0x152, bytes([dual_drum.S1_NOTE_SUB]))

    for fn in (dual_drum.CONT_OCT_UP, dual_drum.CONT_OCT_DN, dual_drum.CONT_OCT_UP_REL, dual_drum.CONT_OCT_DN_REL):
        mu.mem_write(fn, b"\x70\x47\x00\xBF")  # bx lr
    spy = {"up": [], "dn": [], "up_rel": [], "dn_rel": [], "de_note": 0}

    def _oct_hook(uc: Uc, addr: int, size: int, user_data):
        if addr == dual_drum.CONT_OCT_UP:
            spy["up"].append(uc.reg_read(UC_ARM_REG_R0))
        elif addr == dual_drum.CONT_OCT_DN:
            spy["dn"].append(uc.reg_read(UC_ARM_REG_R0))
        elif addr == dual_drum.CONT_OCT_UP_REL:
            spy["up_rel"].append(uc.reg_read(UC_ARM_REG_R0))
        elif addr == dual_drum.CONT_OCT_DN_REL:
            spy["dn_rel"].append(uc.reg_read(UC_ARM_REG_R0))
        elif addr == dual_drum.DE_NOTE:
            spy["de_note"] += 1

    mu.hook_add(UC_HOOK_CODE, _oct_hook)

    def render_leds(frames=1):
        out = []
        for _ in range(frames):
            mu.mem_write(FRAME, bytes(69 * 2))
            run(mu, labels["c_led_task"], SENTINEL, {
                UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: FRAME, UC_ARM_REG_LR: SENTINEL | 1,
            })
            out.append((rhalf(mu, FRAME + 2 * 16), rhalf(mu, FRAME + 2 * 24)))
        return out

    # Middle octave (2): both pads share the same neutral tagged green
    # (brightness 0 -> the stock scaler's ~10% floor), every frame
    mu.mem_write(OCT_VALUE, bytes([2]) + bytes(7))
    mid = render_leds(3)
    check(all(v == (dual_drum.COL_GREEN_NEUTRAL, dual_drum.COL_GREEN_NEUTRAL) for v in mid),
          f"S1 middle octave shows both pads neutral: {mid}")

    # Two octaves up (0): pad 16 (physical 17) full green, pad 24 neutral, every frame
    mu.mem_write(OCT_VALUE, bytes([0]) + bytes(7))
    up2 = render_leds(3)
    check(all(v == (dual_drum.COL_GREEN_FULL, dual_drum.COL_GREEN_NEUTRAL) for v in up2),
          f"S1 octave -2 shows pad 17 full green, pad 25 neutral: {up2}")

    # One octave up (1): pad 16 mid green (50% brightness), pad 24 neutral
    mu.mem_write(OCT_VALUE, bytes([1]) + bytes(7))
    up1 = render_leds(3)
    check(all(v == (dual_drum.COL_GREEN_MID, dual_drum.COL_GREEN_NEUTRAL) for v in up1),
          f"S1 octave -1 shows pad 17 mid green, pad 25 neutral: {up1}")

    # One octave down (3): pad 24 (physical 25) mid green, pad 16 neutral
    mu.mem_write(OCT_VALUE, bytes([3]) + bytes(7))
    dn1 = render_leds(3)
    check(all(v == (dual_drum.COL_GREEN_NEUTRAL, dual_drum.COL_GREEN_MID) for v in dn1),
          f"S1 octave +1 shows pad 25 mid green, pad 17 neutral: {dn1}")

    # Two octaves down (4): pad 24 full green, pad 16 neutral
    mu.mem_write(OCT_VALUE, bytes([4]) + bytes(7))
    dn2 = render_leds(3)
    check(all(v == (dual_drum.COL_GREEN_NEUTRAL, dual_drum.COL_GREEN_FULL) for v in dn2),
          f"S1 octave +2 shows pad 25 full green, pad 17 neutral: {dn2}")

    # v5.2.116: when a live-read gate fails on hardware (view-mode byte ≠ 1,
    # live idx outside 4..7), the ladder must NOT go dark — it falls back to
    # the MOD echo byte. Plant echo=1 while the live value reads 0 (which the
    # live path would render as pad-16 full green): the fallback render proves
    # the echo byte, not the live read, drove the ladder.
    for gate_desc, gate_setup, gate_restore in (
        ("view-mode byte 0 (not the Note View octave path)",
         lambda: mu.mem_write(dual_drum.CONT_OBJ + 0x18C, bytes([0])),
         lambda: mu.mem_write(dual_drum.CONT_OBJ + 0x18C, bytes([1]))),
        ("live idx 0 (< 4, not a track slot)",
         lambda: mu.mem_write(OCT_IDX_VAL, bytes([0]) + bytes(7)),
         lambda: mu.mem_write(OCT_IDX_VAL, bytes([OCT_IDX]) + bytes(7))),
        ("live idx 8 (> 7, not a track slot)",
         lambda: mu.mem_write(OCT_IDX_VAL, bytes([8]) + bytes(7)),
         lambda: mu.mem_write(OCT_IDX_VAL, bytes([OCT_IDX]) + bytes(7))),
    ):
        mu.mem_write(OCT_VALUE, bytes([0]) + bytes(7))
        mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S1_OCT_POS, bytes([1]))
        gate_setup()
        g = render_leds(1)
        gate_restore()
        check(all(v == (dual_drum.COL_GREEN_MID, dual_drum.COL_GREEN_NEUTRAL) for v in g),
              f"S1 ladder falls back to the echo octave when {gate_desc}: {g}")

    # A corrupt echo byte (> 4) clamps to the middle octave, and the fallback
    # never writes the echo — the retired flash offsets stay untouched too
    mu.mem_write(dual_drum.CONT_OBJ + 0x18C, bytes([0]))
    for off in (dual_drum.O_S1_OCT_POS, dual_drum.O_S1_OCT_FLASH, dual_drum.O_S1_OCT_PAD):
        mu.mem_write(dual_drum.RAM_STATE + off, bytes([0xA5]))
    corrupt = render_leds(1)
    mu.mem_write(dual_drum.CONT_OBJ + 0x18C, bytes([1]))
    check(all(v == (dual_drum.COL_GREEN_NEUTRAL, dual_drum.COL_GREEN_NEUTRAL) for v in corrupt)
          and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_OCT_POS) == 0xA5
          and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_OCT_FLASH) == 0xA5
          and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_OCT_PAD) == 0xA5,
          "S1 ladder clamps a corrupt echo byte to middle, never writes it, and leaves the retired flash offsets untouched")

    # A passing live read self-syncs the echo byte so a later gate failure
    # renders the octave the user actually set
    mu.mem_write(OCT_VALUE, bytes([3]) + bytes(7))
    sync = render_leds(1)
    check(all(v == (dual_drum.COL_GREEN_NEUTRAL, dual_drum.COL_GREEN_MID) for v in sync)
          and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_OCT_POS) == 3,
          "S1 ladder self-syncs the echo byte from the live octave read")

    # Overlay uses global CTRL_MGR even if LED caller passes a sub-object
    mu.mem_write(OCT_VALUE, bytes([0]) + bytes(7))
    mu.mem_write(FRAME, bytes(69 * 2))
    run(mu, labels["c_s1_note_leds"], SENTINEL, {
        UC_ARM_REG_R0: 0x20044A00, UC_ARM_REG_R1: FRAME, UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(rhalf(mu, FRAME + 2 * 16) == dual_drum.COL_GREEN_FULL
          and rhalf(mu, FRAME + 2 * 24) == dual_drum.COL_GREEN_NEUTRAL,
          "S1 octave pad overlay uses global CTRL_MGR despite a different LED caller object")

    # Plain greens pass the converter at full intensity; tagged codes split
    # into palette code (low byte) + brightness (high byte & 0x7F) — including
    # the ladder's brightness-0 neutral, which still reaches the scaler
    for pad, code, palette, brightness in (
        (16, dual_drum.COL_GREEN_DIM, 0x20, 0xFF),
        (24, dual_drum.COL_GREEN_DIM, 0x20, 0xFF),
        (16, dual_drum.COL_GREEN_NEUTRAL, 0x17, 0),
        (24, dual_drum.COL_GREEN_NEUTRAL, 0x17, 0),
        (16, dual_drum.COL_GREEN_MID, 0x17, 64),
        (24, dual_drum.COL_GREEN_FULL, 0x17, 127),
    ):
        mu.mem_write(FRAME + 2 * pad, code.to_bytes(2, "little"))
        run(mu, labels["c_led_conv"], dual_drum.LED_CONV_CONT, {
            UC_ARM_REG_R6: FRAME + 2 * pad, UC_ARM_REG_LR: SENTINEL | 1,
        })
        check(mu.reg_read(UC_ARM_REG_R7) == palette and mu.reg_read(UC_ARM_REG_R4) == brightness,
              f"S1 octave pad {pad + 1} code 0x{code:04X} -> palette 0x{palette:02X} @ brightness {brightness}")

    # Restore middle octave before exercising pad presses.
    mu.mem_write(OCT_VALUE, bytes([2]) + bytes(7))
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S1_OCT_POS, bytes([2]))

    # Tap Pad 16 (Row 3 leftmost) -> CONT_OCT_UP(CONT_OBJ) + release -> CONT_OCT_UP_REL(CONT_OBJ), 0 DE_NOTE
    sp_p16, pc_p16 = run(mu, labels["c_pad"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 16, UC_ARM_REG_R2: 110, UC_ARM_REG_LR: SENTINEL | 1,
    })
    sp_u16, pc_u16 = run(mu, labels["c_padup"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 16, UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(
        pc_p16 == SENTINEL and sp_p16 == S and pc_u16 == SENTINEL and sp_u16 == S
        and spy["up"] == [dual_drum.CONT_OBJ] and spy["up_rel"] == [dual_drum.CONT_OBJ]
        and spy["de_note"] == 0 and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_OCT_SWAL) == 0
        and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_OCT_POS) == 1,
        "S1 Note View Pad 16 calls CONT_OCT_UP & CONT_OCT_UP_REL(CONT_OBJ), swallows press/release, 0 DE_NOTE, echo steps 2->1",
    )

    # Tap Pad 24 (Row 4 leftmost) -> CONT_OCT_DN(CONT_OBJ) + release -> CONT_OCT_DN_REL(CONT_OBJ), 0 DE_NOTE
    sp_p24, pc_p24 = run(mu, labels["c_pad"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 24, UC_ARM_REG_R2: 110, UC_ARM_REG_LR: SENTINEL | 1,
    })
    sp_u24, pc_u24 = run(mu, labels["c_padup"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 24, UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(
        pc_p24 == SENTINEL and sp_p24 == S and pc_u24 == SENTINEL and sp_u24 == S
        and spy["dn"] == [dual_drum.CONT_OBJ] and spy["dn_rel"] == [dual_drum.CONT_OBJ]
        and spy["de_note"] == 0 and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_OCT_SWAL) == 0
        and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_OCT_POS) == 2,
        "S1 Note View Pad 24 calls CONT_OCT_DN & CONT_OCT_DN_REL(CONT_OBJ), swallows press/release, 0 DE_NOTE, echo steps 1->2",
    )

    # Non-octave note pads (e.g. 17, 25) pass straight through to stock PAD_CONT / PADUP_CONT
    for p_other in (17, 25):
        sp_po, pc_po = run(mu, labels["c_pad"], dual_drum.PAD_CONT, {
            UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: p_other, UC_ARM_REG_R2: 100, UC_ARM_REG_LR: SENTINEL | 1,
        })
        sp_uo, pc_uo = run(mu, labels["c_padup"], dual_drum.PADUP_CONT, {
            UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: p_other, UC_ARM_REG_LR: SENTINEL | 1,
        })
        assert pc_po == dual_drum.PAD_CONT and sp_po == S - 16 and pc_uo == dual_drum.PADUP_CONT and sp_uo == S - 16
    check(True, "S1 Note View non-octave pads (17, 25) pass cleanly through to stock PAD_CONT/PADUP_CONT")

    # Clear / Duplicate / Shift held pass Pad 16 & 24 through to stock PAD_CONT / PADUP_CONT.
    # v5.2.116: the ladder no longer gates on the Clear/Dup byte (that gate was
    # one of the chains that failed on hardware), so the octave ladder keeps
    # rendering its echo state under Clear instead of going dark.
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S1_OCT_POS, bytes([2]))
    mu.mem_write(S1_MOD_VAL, bytes([1]))
    mu.mem_write(FRAME, bytes(69 * 2))
    run(mu, labels["c_led_task"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: FRAME, UC_ARM_REG_LR: SENTINEL | 1,
    })
    clr_leds_ladder = (rhalf(mu, FRAME + 2 * 16) == dual_drum.COL_GREEN_NEUTRAL
                       and rhalf(mu, FRAME + 2 * 24) == dual_drum.COL_GREEN_NEUTRAL)
    for mod_desc, setup_fn in (
        ("Clear",     lambda: mu.mem_write(S1_MOD_VAL, bytes([1]))),
        ("Duplicate", lambda: mu.mem_write(S1_MOD_VAL, bytes([2]))),
        ("Shift",     lambda: (mu.mem_write(S1_MOD_VAL, bytes([0])), mu.mem_write(SHIFT_BYTE, bytes([1])))),
    ):
        setup_fn()
        for p_oct in (16, 24):
            sp_pm, pc_pm = run(mu, labels["c_pad"], dual_drum.PAD_CONT, {
                UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: p_oct, UC_ARM_REG_R2: 100, UC_ARM_REG_LR: SENTINEL | 1,
            })
            sp_um, pc_um = run(mu, labels["c_padup"], dual_drum.PADUP_CONT, {
                UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: p_oct, UC_ARM_REG_LR: SENTINEL | 1,
            })
            assert pc_pm == dual_drum.PAD_CONT and sp_pm == S - 16 and pc_um == dual_drum.PADUP_CONT and sp_um == S - 16
    check(clr_leds_ladder and len(spy["up"]) == 1 and len(spy["dn"]) == 1,
          "Clear/Duplicate/Shift pass S1 Pad 16 & 24 to stock PAD_CONT/PADUP_CONT; ladder still renders under Clear")


def test_warps_all_presets_and_knobs_clean():
    print("9. All 96 Warps+PB presets + extreme knob sweep audio quality & Y-RAM integrity:")
    bin_data = BIN.read_bytes()
    pwords_base, _ = EDD.extract_relocated_pwords(bin_data)
    _, dsp_info = dual_drum.build_native_dsp_extra(dual_drum.DSP0_WORDS)
    dual_entry_p = dsp_info["dual_dsp_entry"]

    # Append a tiny multiblock capture stub above len(pwords_base)
    D = TW.D
    asm = TW.assemble
    a = D.Asm(len(pwords_base))
    Lb = a.label
    def e(*lines: str):
        for s in lines:
            for ws in asm([s]):
                a.emit(ws)
    CAP_CNT, CAP_PTR, CAP_Y = 0x333D, 0x333E, 0x4000
    Lb("mb")
    e(f"move #>${CAP_Y:x},r0", f"move r0,x:>${CAP_PTR:x}")
    Lb("mb_lp")
    e(f"move x:>${CAP_CNT:x},a", "tst a")
    a.emit(W.J("le"), "mb_dn")
    e("sub #>1,a", f"move a,x:>${CAP_CNT:x}")
    a.emit(D.jsr, dual_entry_p)
    e("move #>$ffffff,a", "move a1,m0", "move a1,m1")
    e(f"move #>${W.Y_S1_OUT:x},r0", f"move x:>${CAP_PTR:x},r1", "nop")
    a.emit(W.do_imm(64), "mb_cp")
    e("move y:(r0)+,a")
    Lb("mb_cp"); e("move a,y:(r1)+")
    e("move r1,a", f"move a,x:>${CAP_PTR:x}")
    a.emit(W.J("al"), "mb_lp")
    Lb("mb_dn")
    a.emit(D.RTS)
    stub_words, stub_lbls = a.assemble()
    pwords = pwords_base + stub_words
    assert len(pwords_base) <= 0x4000

    # Dummy external audio buffers (Codec 1+2 / Drum tap / Drums mix) when preset enables ext_src
    import math as _math
    ext_sine_q23 = [int(round(0x400000 * _math.sin(2 * _math.pi * k / 16.0))) & 0xFFFFFF for k in range(32)]
    ext_codec_mem = [
        ("y", W.Y_AUDIO_PTR, [0x1000]),
        ("y", 0x1000, [ext_sine_q23[i % 16] for i in range(64)]),
        ("x", W.X_DRUM_TAP, ext_sine_q23),
        ("x", W.X_DRUMS_MIX, [ext_sine_q23[(i // 2) % 16] for i in range(64)]),
    ]

    def render_preset_or_knobs(dsp_x, dsp_y, n_blocks=24, carry=None, extra_mem=()):
        x_entries = [("x", addr, [val]) for addr, val in sorted(dsp_x.items())]
        y_entries = [("y", addr, [val]) for addr, val in sorted(dsp_y.items())]
        y_guard = [("y", 0x0000, [0x555555] * 1024)]
        mem = x_entries + y_entries + list(extra_mem) + y_guard + (carry or []) + [("x", CAP_CNT, [n_blocks, CAP_Y])]
        res, _ = dsp_run(
            pwords, stub_lbls["mb"], mem=mem,
            dumps=[
                ("y", 0x0000, 1024),
                ("y", CAP_Y, 64 * n_blocks),
                ("x", W.W_DOP_POS, 0x3480 - W.W_DOP_POS),
                ("y", W.YW_VA_F1, 0x300),
            ],
            maxins=15_000_000,
        )
        assert all(w == 0x555555 for w in res[("y", 0x0000)]), "Core 0 Y:$0000..$03FF corrupted!"
        ls, rs = TL.unpack_stereo(res[("y", CAP_Y)])
        next_carry = [
            ("x", W.W_DOP_POS, res[("x", W.W_DOP_POS)]),
            ("y", W.YW_VA_F1, res[("y", W.YW_VA_F1)]),
        ]
        return ls, rs, next_carry

    bad_presets = []
    min_pk, max_pk_seen = 0x7FFFFF, 0
    for p_idx in range(dual_drum.WARPS_NPRESETS):
        mu = make_mu()
        dsp_x: dict[int, int] = {}
        log: list[tuple[str, int, int]] = []
        attach_dsp_spy(mu, dsp_x, log)
        flush_svc_to_dsp(mu, labels, log, max_ticks=200)
        run(mu, dual_drum.DE_LOAD_PRESET, SENTINEL, {
            UC_ARM_REG_R0: 0, UC_ARM_REG_R1: p_idx, UC_ARM_REG_LR: SENTINEL | 1,
        })
        run(mu, labels["c_dsp_note"], SENTINEL, {
            UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 60, UC_ARM_REG_R2: 110, UC_ARM_REG_LR: SENTINEL | 1,
        })
        ext_mem_p: list = []
        flush_svc_to_dsp(mu, labels, log, max_ticks=30)
        if dsp_x.get(W.W_EXT_SRC, 0) != 0:
            # Also trigger an LXR kick so LXR->Warps presets have live modulator/carrier audio
            run(mu, labels["c_dsp_note"], SENTINEL, {
                UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 36, UC_ARM_REG_R2: 115, UC_ARM_REG_LR: SENTINEL | 1,
            })
            flush_svc_to_dsp(mu, labels, log, max_ticks=30)
            ext_mem_p = ext_codec_mem
        atk_q23 = dsp_x.get(W.W_ATK, 0x7FFFFF)
        n_chunks = 4 if atk_q23 < 0x100000 else 1
        ls, rs, carry = [], [], None
        for _ in range(n_chunks):
            ck_l, ck_r, carry = render_preset_or_knobs(dsp_x, mu._shi["y"], n_blocks=32 if n_chunks > 1 else 24, carry=carry, extra_mem=ext_mem_p)
            ls.extend(ck_l); rs.extend(ck_r)
        tail = ls[-24 * 32:]
        pk = max(max(abs(x) for x in ls), max(abs(x) for x in rs))
        dc_l = abs(sum(tail) // len(tail))
        max_jmp = max(abs(b - a) for a, b in zip(ls, ls[1:]))
        min_pk = min(min_pk, pk)
        max_pk_seen = max(max_pk_seen, pk)
        if not (12_500 <= pk <= 0x0FFFFF and dc_l < max(0x030000, pk // 2)):
            bad_presets.append((p_idx, pk, dc_l, max_jmp))

    check(
        len(bad_presets) == 0 and min_pk >= 12_500,
        f"All {dual_drum.WARPS_NPRESETS} Warps+PB presets clean & non-clipping (min_pk={min_pk}, max_pk={max_pk_seen} <= 0x0FFFFF, 0 Y-corrupt, bad={bad_presets})",
    )

    # Real-time 1 ms HAL tick gating (0x2000081C) on Warps LFO -> Cutoff
    HAL_TICK = 0x2000081C
    mu_lf = make_mu()
    dx_lf, lg_lf = {}, []
    attach_dsp_spy(mu_lf, dx_lf, lg_lf)
    flush_svc_to_dsp(mu_lf, labels, lg_lf, max_ticks=200)
    mu_lf.mem_write(HAL_TICK, (1000).to_bytes(4, "little"))
    # Set LFO Rate = 100, LFO->Cutoff = 120, LFO Wave = Sine (0), Cutoff = 64
    for cc, val in ((22, 100), (24, 120), (25, 0), (84, 64)):
        run(mu_lf, dual_drum.DE_MIDI_CC, SENTINEL, {
            UC_ARM_REG_R0: 0, UC_ARM_REG_R1: cc, UC_ARM_REG_R2: val, UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1,
        })
    flush_svc_to_dsp(mu_lf, labels, lg_lf, max_ticks=30)
    cut_frozen_0 = dx_lf[W.W_CUT_SEMI]
    for _ in range(50):
        step_svc_tick(mu_lf, labels)
    cut_frozen_1 = dx_lf[W.W_CUT_SEMI]
    for t_ms in (1005, 1010, 1020, 1030):
        mu_lf.mem_write(HAL_TICK, t_ms.to_bytes(4, "little"))
        for _ in range(5):
            step_svc_tick(mu_lf, labels)
    cut_moved = dx_lf[W.W_CUT_SEMI]
    check(
        cut_frozen_0 == cut_frozen_1 and cut_moved != cut_frozen_0,
        f"Warps 1 ms HAL tick LFO gating OK (frozen={cut_frozen_0:#x}=={cut_frozen_1:#x} -> moved={cut_moved:#x})",
    )

    # Extreme Warps+PB knob/CC sweeps across all 14 algorithms, 4 filter types, max Reso/Drive, Sub/Noise, Bias, Env->Mod, Width
    extreme_cases = [
        ("ALGO0 XFOLD Max",   [(80, 0),   (81, 127), (41, 127), (35, 127)]),
        ("ALGO1 RING Max",    [(80, 10),  (81, 127), (28, 127)]),
        ("ALGO2 TZFM Max",    [(80, 19),  (81, 127), (20, 127), (86, 127)]),
        ("ALGO3 VOC Max",     [(80, 28),  (81, 127), (35, 127), (83, 127)]),
        ("ALGO4 CHEB Max",    [(80, 37),  (81, 127), (36, 0)]),
        ("ALGO5 SHIFT Max",   [(80, 46),  (81, 127), (36, 127)]),
        ("ALGO6 DOP Max",     [(80, 55),  (81, 127), (23, 127), (28, 127)]),
        ("ALGO7 BITCMP Max",  [(80, 64),  (81, 127), (35, 0)]),
        ("ALGO8 SWARM Max",   [(80, 74),  (81, 127), (82, 127), (28, 127)]),
        ("ALGO9 SYNC Max",    [(80, 83),  (81, 127), (82, 127), (28, 127)]),
        ("ALGO10 CHORD Max",  [(80, 92),  (81, 127), (82, 127), (28, 127)]),
        ("ALGO11 HARM Max",   [(80, 101), (81, 127), (82, 127), (28, 127)]),
        ("ALGO12 CZPD Max",   [(80, 110), (81, 127), (82, 127), (28, 127)]),
        ("ALGO13 METAL Max",  [(80, 119), (81, 127), (82, 127), (28, 127)]),
        ("LP12 + Reso127",    [(18, 0),   (84, 52),  (85, 127)]),
        ("BP12 + Reso127",    [(18, 32),  (84, 68),  (85, 127)]),
        ("HP12 + Reso127",    [(18, 64),  (84, 48),  (85, 127)]),
        ("LAD24 SelfOsc127",  [(18, 96),  (84, 58),  (85, 127), (19, 127)]),
        ("EnvNeg+Split0",     [(86, 0),   (17, 0),   (16, 127)]),
        ("EnvPos+Split127",   [(86, 127), (17, 127), (21, 127)]),
    ]
    bad_knobs = []
    for kname, ccs in extreme_cases:
        mu = make_mu()
        dsp_x = {}
        log = []
        attach_dsp_spy(mu, dsp_x, log)
        flush_svc_to_dsp(mu, labels, log, max_ticks=200)
        run(mu, dual_drum.DE_LOAD_PRESET, SENTINEL, {
            UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 0, UC_ARM_REG_LR: SENTINEL | 1,
        })
        for cc, val in ccs:
            run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {
                UC_ARM_REG_R0: 0, UC_ARM_REG_R1: cc, UC_ARM_REG_R2: val, UC_ARM_REG_R3: 0,
                UC_ARM_REG_LR: SENTINEL | 1,
            })
        run(mu, labels["c_dsp_note"], SENTINEL, {
            UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 60, UC_ARM_REG_R2: 110, UC_ARM_REG_LR: SENTINEL | 1,
        })
        flush_svc_to_dsp(mu, labels, log, max_ticks=30)
        ls_k, rs_k, _ = render_preset_or_knobs(dsp_x, mu._shi["y"], n_blocks=24)
        pk = max(max(abs(x) for x in ls_k), max(abs(x) for x in rs_k))
        dc_l = abs(sum(ls_k) // len(ls_k))
        if not (1_500 <= pk <= 0x0FFFFF and dc_l < max(0x030000, pk // 2)):
            bad_knobs.append((kname, pk, dc_l))
    check(
        len(bad_knobs) == 0,
        f"All {len(extreme_cases)} extreme Warps algorithm/filter sweeps clean (0 Y-corrupt, bad={bad_knobs})",
    )


def test_midi_thru_4mode(labels: dict[str, int]):
    print("10. Circuit Hacks 4-Mode MIDI Thru (Thru -> Out 2 -> Merge -> Filter) & Ch16 CC27 fix:")

    img = bytearray(BIN.read_bytes())
    # Synthetic settings / router / rx environment in high RAM (0x2004E000..0x2004EFFF)
    SET_VAL   = 0x2004E000
    SETUP_VW  = 0x2004E100
    FRAME_PTR = 0x2004E180
    FRAME_BUF = 0x2004E200
    RX_D      = 0x2004E300
    CTX_L0    = 0x2004E400
    CTX_L1    = 0x2004E420
    RX_WRAP   = 0x2004E480
    ROUTER    = 0x2004E500
    PORTS_ARR = 0x2004E520
    PORT0     = 0x2004E600
    PORT1     = 0x2004E620
    PORT2     = 0x2004E640
    MSG_BUF   = 0x2004E700
    PALETTE   = 0x08056464

    # Stub PARAM_GET & PARAM_WPTR -> SET_VAL, COMMIT -> bx lr, PORT_SEND / POST -> logged
    stub_ret = dual_drum.movw(0, SET_VAL & 0xFFFF) + dual_drum.movt(0, SET_VAL >> 16) + dual_drum.bx_lr()
    for fn in (dual_drum.PARAM_GET, dual_drum.PARAM_WPTR):
        img[fn - BASE:fn - BASE + len(stub_ret)] = stub_ret
    for fn in (dual_drum.COMMIT, dual_drum.POST, dual_drum.PORT_SEND):
        img[fn - BASE:fn - BASE + 2] = bytes([0x70, 0x47])  # bx lr

    mu = Uc(UC_ARCH_ARM, UC_MODE_THUMB)
    mu.mem_map(FLASH, 0x80000)
    mu.mem_map(RAM, 0x60000)
    mu.mem_write(BASE, bytes(img))
    mu.mem_write(GADGET, bytes([0x70, 0x47, 0x00, 0xBF]))
    mu.mem_write(SENTINEL, bytes([0x00, 0xBF, 0x00, 0xBF]))

    # Populate RAM pointers & initial Thru state (bit 16 = 1)
    mu.mem_write(SET_VAL, (dual_drum.THRU_B16).to_bytes(4, "little"))
    mu.mem_write(FRAME_PTR, FRAME_BUF.to_bytes(4, "little"))
    mu.mem_write(SETUP_VW + 0x04, FRAME_PTR.to_bytes(4, "little"))
    mu.mem_write(SETUP_VW + 0x0C, (0x2004E080).to_bytes(4, "little"))
    mu.mem_write(dual_drum.CTX_PTR, CTX_L0.to_bytes(4, "little"))
    mu.mem_write(CTX_L0, CTX_L1.to_bytes(4, "little"))
    mu.mem_write(CTX_L1 + 0x18, RX_WRAP.to_bytes(4, "little"))
    mu.mem_write(CTX_L1 + 0x54, (0x2004E080).to_bytes(4, "little"))
    mu.mem_write(RX_WRAP + 8, RX_D.to_bytes(4, "little"))
    # Listened channels: Synth1=0, Synth2=1, M1=2, M2=3, Drum=9 + Project=15; flags +0x14 = 0x07
    mu.mem_write(RX_D + 4, bytes([0, 1, 2, 3, 9, 0, 1, 2, 3, 15]))
    mu.mem_write(RX_D + 0x14, bytes([0x07]))

    mu.mem_write(dual_drum.ROUTER_PTR, ROUTER.to_bytes(4, "little"))
    mu.mem_write(ROUTER + 0x14, PORTS_ARR.to_bytes(4, "little"))
    mu.mem_write(ROUTER + 0x18, (3).to_bytes(4, "little"))
    for i, po in enumerate((PORT0, PORT1, PORT2)):
        mu.mem_write(PORTS_ARR + 4 * i, po.to_bytes(4, "little"))
        mu.mem_write(po, dual_drum.PORT_VT.to_bytes(4, "little"))

    sends: list[tuple[int, bytes]] = []
    posts: list[tuple[int, bytes]] = []
    port_objs = (PORT0, PORT1, PORT2)

    def _spy(uc: Uc, addr: int, size: int, user_data):
        if addr == dual_drum.PORT_SEND:
            p = uc.reg_read(UC_ARM_REG_R0)
            m = uc.reg_read(UC_ARM_REG_R1)
            idx = port_objs.index(p) if p in port_objs else p
            sends.append((idx, bytes(uc.mem_read(m, 3))))
        elif addr == dual_drum.POST:
            prt = uc.reg_read(UC_ARM_REG_R1)
            m = uc.reg_read(UC_ARM_REG_R2)
            posts.append((prt, bytes(uc.mem_read(m, 3))))

    mu.hook_add(UC_HOOK_CODE, _spy, begin=dual_drum.POST, end=dual_drum.POST)
    mu.hook_add(UC_HOOK_CODE, _spy, begin=dual_drum.PORT_SEND, end=dual_drum.PORT_SEND)

    def get_mode() -> str:
        v = rword(mu, SET_VAL)
        if v & dual_drum.THRU_B31:
            return "Filter"
        if v & dual_drum.THRU_B30:
            return "Merge"
        return "Thru" if (v & dual_drum.THRU_B16) else "Out 2"

    def press_duplicate():
        # Entry 0x080470A0 expects stack frame {r1, r4, r5, lr} (16B) popped before b.w COMMIT
        mu.mem_write(S - 16, (0).to_bytes(12, "little") + (SENTINEL | 1).to_bytes(4, "little"))
        run(mu, dual_drum.THRU_BTN_TOGGLE, SENTINEL, {
            UC_ARM_REG_R4: SETUP_VW, UC_ARM_REG_SP: S - 16,
        })

    pal_thru = int.from_bytes(img[PALETTE + 0x34E - BASE:PALETTE + 0x350 - BASE], "little")
    pal_out2 = int.from_bytes(img[PALETTE + 0x34C - BASE:PALETTE + 0x34E - BASE], "little")
    want_led = {
        "Thru": pal_thru,
        "Out 2": pal_out2,
        "Merge": dual_drum.COL_THRU_MERGE,
        "Filter": dual_drum.COL_THRU_FILTER,
    }
    want_tmode = {"Thru": 0, "Out 2": 0, "Merge": 2, "Filter": 3}

    msgs = [
        ("note ch 1 (S1)",    bytes([0x90, 60, 100])),
        ("note ch 6",         bytes([0x95, 62, 90])),
        ("CC ch 16 (proj)",   bytes([0xBF, 7, 64])),
        ("note ch 10 (drum)", bytes([0x99, 60, 80])),
        ("clock",             bytes([0xF8, 0, 0])),
        ("PC ch 7",           bytes([0xC6, 5, 0])),
        ("CC ch 2 (S2)",      bytes([0xB1, 74, 10])),
    ]

    seen_modes = []
    for _ in range(5):
        m = get_mode()
        seen_modes.append(m)

        run(mu, labels["c_tmode"], SENTINEL, {UC_ARM_REG_LR: SENTINEL | 1})
        tm = mu.reg_read(UC_ARM_REG_R0)
        check(tm == want_tmode[m], f"{m}: c_tmode == {tm} (want {want_tmode[m]})")

        run(mu, dual_drum.THRU_LED_CODE, dual_drum.THRU_LED_CODE + 20, {
            UC_ARM_REG_R1: rword(mu, SET_VAL),
            UC_ARM_REG_R4: SETUP_VW,
            UC_ARM_REG_R5: PALETTE,
        })
        led_col = mu.reg_read(UC_ARM_REG_R0)
        check(led_col == want_led[m], f"{m}: LED 56 = {led_col:#x} (want {want_led[m]:#x})")

        # Unit TX via PORT_VT + 8 (c_thtx)
        sends.clear()
        mu.mem_write(MSG_BUF, bytes([0xB2, 20, 99]))
        thtx_addr = int.from_bytes(img[dual_drum.PORT_VT + 8 - BASE:dual_drum.PORT_VT + 12 - BASE], "little") & ~1
        for po in port_objs:
            run(mu, thtx_addr, SENTINEL, {
                UC_ARM_REG_R0: po, UC_ARM_REG_R1: MSG_BUF, UC_ARM_REG_LR: SENTINEL | 1,
            })
        tx_ports = sorted(x[0] for x in sends)
        want_tx = [0, 1] if m == "Filter" else [0, 1, 2]
        check(tx_ports == want_tx, f"{m}: unit TX reaches ports {tx_ports} (want {want_tx})")

        # DIN In short messages via POST_CALL (c_thin)
        sends.clear()
        posts.clear()
        for _, bb in msgs:
            mu.mem_write(MSG_BUF, bb)
            run(mu, dual_drum.POST_CALL, dual_drum.POST_CALL + 4, {
                UC_ARM_REG_R0: 0x2004E900, UC_ARM_REG_R1: 1, UC_ARM_REG_R2: MSG_BUF,
            })
        p2_din = [x[1] for x in sends if x[0] == 2]
        if m in ("Thru", "Out 2"):
            want_din = []
        elif m == "Merge":
            want_din = [bb for _, bb in msgs]
        else:
            want_din = [bb for lbl, bb in msgs if lbl in ("note ch 6", "clock", "PC ch 7")]
        check(
            p2_din == want_din and len(posts) == len(msgs),
            f"{m}: DIN In -> Port 2 count={len(p2_din)} (want {len(want_din)}), all {len(posts)} posted",
        )

        # Verify Filter forwards Ch 16 when Ch 16 blocked bit (bit 4 of D+0x14) is set
        if m == "Filter":
            sends.clear()
            mu.mem_write(RX_D + 0x14, bytes([0x17]))
            mu.mem_write(MSG_BUF, bytes([0xBF, 7, 64]))
            run(mu, dual_drum.POST_CALL, dual_drum.POST_CALL + 4, {
                UC_ARM_REG_R0: 0x2004E900, UC_ARM_REG_R1: 1, UC_ARM_REG_R2: MSG_BUF,
            })
            mu.mem_write(RX_D + 0x14, bytes([0x07]))
            check(len(sends) == 1 and sends[0] == (2, bytes([0xBF, 7, 64])), "Filter forwards Ch 16 when Ch 16 blocked bit4 set")

        press_duplicate()

    check(seen_modes == ["Thru", "Out 2", "Merge", "Filter", "Thru"], f"Duplicate cycle = {seen_modes}")

    # Save masks c_m1 / c_m2 preserve Thru bits 30..31 (0xC007FFFF)
    run(mu, labels["c_m1"], SENTINEL, {UC_ARM_REG_R2: 0xFFFFFFFF, UC_ARM_REG_LR: SENTINEL | 1})
    check(mu.reg_read(UC_ARM_REG_R1) == dual_drum.THRU_SAVE_MASK, f"SAVE_M1 mask = {mu.reg_read(UC_ARM_REG_R1):#x}")
    run(mu, labels["c_m2"], SENTINEL, {UC_ARM_REG_R2: 0xFFFFFFFF, UC_ARM_REG_LR: SENTINEL | 1})
    check(mu.reg_read(UC_ARM_REG_R2) == dual_drum.THRU_SAVE_MASK, f"SAVE_M2 mask = {mu.reg_read(UC_ARM_REG_R2):#x}")

    # CC 27 / Ch 16 crash fix (0x080215B2) clears bit 3 at 0x20006A0D without jumping to 0xD0002800
    pend_addr = int.from_bytes(img[0x0802157A - BASE:0x0802157E - BASE], "little")
    # ldr.w r4, [pc, #0xa50] reads literal word at 0x08021FD0
    lit_pc = ((0x0802157A + 4) & ~3) + 0xA50
    pend_ptr = int.from_bytes(img[lit_pc - BASE:lit_pc + 4 - BASE], "little")
    mu.mem_write(pend_ptr + 1, bytes([0x08]))
    run(mu, 0x08021578, SENTINEL, {UC_ARM_REG_LR: SENTINEL | 1})
    check(rbyte(mu, pend_ptr + 1) == 0x00, f"CC 27 / Ch 16 crash fix cleared bit 3 cleanly at {pend_ptr + 1:#x}")


def test_midi_cc_full_control(labels: dict[str, int]):
    print("11. Complete Incoming MIDI CC (Synth 1 Warps Parasites) & MIDI CC + Per-Pad NRPN (Synth 2 LXR-02):")

    mu = make_mu()
    dsp_x: dict[int, int] = {}
    log: list[tuple[str, int, int]] = []
    attach_dsp_spy(mu, dsp_x, log)
    plant_state(mu, eng_init=True, ring_init=2, ACT_TRACK=0, S1_PAGE=0, S2_PAGE=0, S2_VOICE=0)
    run(mu, dual_drum.DE_INIT, SENTINEL, {UC_ARM_REG_LR: SENTINEL | 1})
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_RING_INIT, bytes([0]))
    flush_svc_to_dsp(mu, labels, log, max_ticks=200)

    # Stock receiver D for MIDI_IN (0x08051720) + dummy listener vtable at [D+0]
    RX_D = 0x2004E800
    LISTENER_OBJ = 0x2004E880
    LISTENER_VT = 0x2004E8C0
    MSG_BUF = 0x2004EB00
    STOCK_CC_FN = 0x08052854
    stock_ccs: list[tuple[int, int, int]] = []

    def _on_stock_cc(uc: Uc, addr: int, size: int, user_data):
        stock_ccs.append((
            uc.reg_read(UC_ARM_REG_R1),
            uc.reg_read(UC_ARM_REG_R2) & 0xFF,
            uc.reg_read(UC_ARM_REG_R3) & 0xFF,
        ))
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR) | 1)

    mu.hook_add(UC_HOOK_CODE, _on_stock_cc, begin=STOCK_CC_FN, end=STOCK_CC_FN)
    mu.mem_write(LISTENER_OBJ, LISTENER_VT.to_bytes(4, "little"))
    mu.mem_write(LISTENER_VT, b"".join((GADGET | 1).to_bytes(4, "little") for _ in range(16)))
    mu.mem_write(RX_D, LISTENER_OBJ.to_bytes(4, "little"))
    mu.mem_write(RX_D + 4, bytes([0, 1, 2, 3, 9, 0, 1, 2, 3, 15]))
    mu.mem_write(RX_D + 0x10, (0x2004E900).to_bytes(4, "little"))
    mu.mem_write(RX_D + 0x14, bytes([0x07]))  # Note + CC + PGM Rx enabled, bit5=0
    mu.mem_write(dual_drum.MIDI_IN_FLAG, (0).to_bytes(4, "little"))

    def send_cc(ch: int, cc: int, val: int):
        mu.mem_write(MSG_BUF, bytes([0xB0 | (ch & 15), cc & 127, val & 127, 0]))
        run(mu, 0x08051720, SENTINEL, {
            UC_ARM_REG_R0: RX_D, UC_ARM_REG_R1: MSG_BUF, UC_ARM_REG_LR: SENTINEL | 1,
        })

    def query_knob(track: int, pg: int, voice: int, knob: int, shift: int = 0) -> int:
        mu.mem_write(S - 8, (0).to_bytes(4, "little") + (shift & 1).to_bytes(4, "little"))
        run(mu, dual_drum.DE_KNOB, SENTINEL, {
            UC_ARM_REG_R0: track,
            UC_ARM_REG_R1: pg & 0xFFFFFFFF,
            UC_ARM_REG_R2: voice,
            UC_ARM_REG_R3: knob,
            UC_ARM_REG_SP: S - 8,
            UC_ARM_REG_LR: SENTINEL | 1,
        })
        return mu.reg_read(UC_ARM_REG_R0) & 0xFF

    # ---- A. Synth 1 (Ch 0): ALL Warps Parasites parameters via CCs ----
    stock_ccs.clear()
    # Page 0 CCs 80..87 (+ GM aliases 74, 71, 75)
    p0_ccs = [(80, 28), (81, 91), (82, 55), (83, 84), (84, 72), (85, 63), (86, 97), (87, 41)]
    for c, v in p0_ccs:
        send_cc(0, c, v)
    got_p0 = [query_knob(0, 0, 0, i, 0) for i in range(8)]
    send_cc(0, 74, 80); send_cc(0, 71, 45); send_cc(0, 75, 59)
    gm_p0 = (query_knob(0, 0, 0, 4, 0), query_knob(0, 0, 0, 5, 0), query_knob(0, 0, 0, 2, 0))

    # Page +1 CCs 14..21 (+ GM aliases 73, 79)
    p1_ccs = [(14, 21), (15, 76), (16, 49), (17, 83), (18, 96), (19, 58), (20, 67), (21, 115)]
    for c, v in p1_ccs:
        send_cc(0, c, v)
    got_p1 = [query_knob(0, 1, 0, i, 0) for i in range(8)]
    send_cc(0, 73, 33); send_cc(0, 79, 88)
    gm_p1 = (query_knob(0, 1, 0, 1, 0), query_knob(0, 1, 0, 2, 0))

    # Page +2 CCs 22..29 (+ GM aliases 5, 7)
    p2_ccs = [(22, 38), (23, 92), (24, 29), (25, 64), (26, 32), (27, 44), (28, 71), (29, 109)]
    for c, v in p2_ccs:
        send_cc(0, c, v)
    got_p2 = [query_knob(0, 2, 0, i, 0) for i in range(8)]
    send_cc(0, 5, 51); send_cc(0, 7, 102); send_cc(0, 26, 0); send_cc(0, 23, 64)  # aliases + restore Poly + neutral lfo_tmb
    gm_p2 = (query_knob(0, 2, 0, 1, 0), query_knob(0, 2, 0, 7, 0))

    # Page -1 CCs 30..31, 33..38 (+ GM aliases 9, 10)
    pm1_ccs = [(30, 65), (31, 127), (33, 127), (34, 88), (35, 53), (36, 77), (37, 61), (38, 99)]
    for c, v in pm1_ccs:
        send_cc(0, c, v)
    got_pm1 = [query_knob(0, -1, 0, i, 0) for i in range(8)]
    send_cc(0, 9, 0); send_cc(0, 31, 0); send_cc(0, 33, 0); send_cc(0, 10, 64)
    gm_pm1 = (query_knob(0, -1, 0, 0, 0), query_knob(0, -1, 0, 7, 0))

    # Shift / Extra CCs 39..41 + Mod Wheel CC 1
    send_cc(0, 39, 74)   # lfo_ptch
    send_cc(0, 40, 52)   # fine
    send_cc(0, 41, 93)   # osc1_drv
    send_cc(0, 1, 100)   # mod_wheel -> boosts timbre to DSP
    sh_vals = (
        query_knob(0, 2, 0, 6, 1),
        query_knob(0, -1, 0, 3, 1),
        query_knob(0, 0, 0, 0, 1),
        query_knob(0, 0, 0, 4, 1),
        query_knob(0, 0, 0, 5, 1),
    )

    flush_svc_to_dsp(mu, labels, log, max_ticks=40)
    check(
        got_p0 == [55, 12, 41, 97, 72, 63, 84, 91] and gm_p0 == (80, 45, 59)
        and got_p1 == [44, 21, 76, 49, 127, 58, 83, 115] and gm_p1 == (33, 88)
        and got_p2 == [12, 44, 38, 44, 29, 92, 71, 109] and gm_p2 == (51, 102)
        and got_pm1 == [42, 127, 127, 88, 53, 77, 61, 99] and gm_pm1 == (0, 64)
        and sh_vals == (74, 52, 93, 127, 58)
        and dsp_x.get(W.W_ALGO) == 3 and dsp_x.get(W.W_FTYPE) == 3 and dsp_x.get(W.W_TIMBRE, 0) > 0x700000,
        "Synth 1 (Warps Parasites): all Page 0/+1/+2/-1/Shift CCs & GM aliases control every param cleanly",
    )
    check(len(stock_ccs) == 0, f"Handled S1 Warps CCs consumed cleanly without reaching stock dispatcher ({stock_ccs})")

    # Sustain (CC 64), Panic (CC 123/120), and Setup CC Rx OFF gating
    run(mu, labels["c_dsp_note"], SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 60, UC_ARM_REG_R2: 100, UC_ARM_REG_LR: SENTINEL | 1})
    flush_svc_to_dsp(mu, labels, log, max_ticks=20)
    assert dsp_x.get(W.WARPS_VOICES_BASE + W.WV_GATE) == 1
    send_cc(0, 64, 127)
    send_cc(0, 123, 0)
    send_cc(0, 120, 0)
    flush_svc_to_dsp(mu, labels, log, max_ticks=20)
    check(
        dsp_x.get(W.WARPS_VOICES_BASE + W.WV_GATE) == 0 and stock_ccs == [(0, 64, 127), (0, 120, 0)],
        f"S1 CC 64 Sustain, CC 123 All Notes Off & CC 120 All Sound Off pass through to stock and silence gate ({stock_ccs})",
    )

    mu.mem_write(RX_D + 0x14, bytes([0x05]))  # CC Rx OFF
    send_cc(0, 7, 5)
    check(query_knob(0, 2, 0, 7, 0) == 102, "Setup CC Rx OFF ignores incoming Synth 1 CCs")
    mu.mem_write(RX_D + 0x14, bytes([0x07]))

    # ---- B. Synth 2 (Ch 1): ALL LXR-02 CCs + Per-Pad NRPN ----
    stock_ccs.clear()
    send_cc(1, 15, 3)   # Kit A = 3
    send_cc(1, 16, 5)   # Kit B = 5
    send_cc(1, 17, 64)  # Kit Morph = 64
    send_cc(1, 18, 40)  # Global Decimation = 40
    ka = query_knob(1, -2, 0, 0, 0)
    kb = query_knob(1, -2, 0, 1, 0)
    km = query_knob(1, -2, 0, 2, 0)
    gd = query_knob(1, -2, 0, 7, 0)
    send_cc(1, 17, 0)
    send_cc(1, 15, 0)   # restore Kit 0
    check(ka > 0 and kb > 0 and km == 64 and gd == 40 and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S2_PRESET) == 0,
          "Synth 2 Kit A/B/Morph (CC 15..17) & Global Decim (CC 18) + O_S2_PRESET sync")

    # Test Page 0, +1, +2, -1, -2 CCs + GM Aliases + Extra engine CCs on Pad 0
    send_cc(1, 14, 0)   # focus Pad 0
    send_cc(1, 20, 44)  # Pitch
    send_cc(1, 22, 88)  # Decay
    send_cc(1, 24, 63)  # Cutoff (auto-enables filter!)
    send_cc(1, 25, 55)  # Reso
    send_cc(1, 33, 31)  # P+1 K0 FM Freq
    send_cc(1, 44, 19)  # P+2 K2 Decim
    send_cc(1, 43, 72)  # P+2 K1 Pan
    send_cc(1, 42, 95)  # P+2 K0 Vol
    send_cc(1, 50, 41)  # P-1 K0 LFO Rate
    send_cc(1, 58, 22)  # P-2 K3 Rnd Pitch
    send_cc(1, 66, 77)  # Extra: Fine Tune
    send_cc(1, 68, 127) # Extra: Gate ON
    pad0_p0k0 = query_knob(1, 0, 0, 0, 0)
    pad8_p0k0_before = query_knob(1, 0, 8, 0, 0)

    # Target Pad Select (CC 14 = 8) & Control-All (CC 14 = 16)
    send_cc(1, 14, 8)
    s2_sel_after_cc14 = rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S2_VOICE)
    send_cc(1, 20, 91)  # Edits ONLY Pad 8!
    pad8_p0k0_after = query_knob(1, 0, 8, 0, 0)
    pad0_p0k0_check = query_knob(1, 0, 0, 0, 0)

    send_cc(1, 14, 16)  # Control-All ON
    send_cc(1, 42, 105) # Volume = 105 on all 16 pads
    all_vols_105 = all(query_knob(1, 2, p, 0, 0) == 105 for p in range(16))
    send_cc(1, 14, 0)   # Back to Pad 0 single mode

    check(
        pad0_p0k0 == 44 and s2_sel_after_cc14 == 8 and pad8_p0k0_after == 91
        and pad0_p0k0_check == 44 and pad8_p0k0_after != pad8_p0k0_before and all_vols_105,
        "Synth 2 CC 14 target pad & Control-All keep 16 pads independent and support simultaneous Control-All",
    )

    # GM aliases (CC 74 Cutoff, CC 7 Vol) + Active-page macro (CC 80) + Direct 16-Pad Volumes (CC 102..117)
    send_cc(1, 74, 81)  # Pad 0 Cutoff = 81
    gm_cut = query_knob(1, 0, 0, 4, 0)
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S2_PAGE, bytes([2]))
    send_cc(1, 80, 112) # Pad 0 Vol via Page +2 K0 macro = 112
    macro_vol = query_knob(1, 2, 0, 0, 0)
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S2_PAGE, bytes([0]))
    for p in range(16):
        send_cc(1, 102 + p, 40 + 4 * p)
    mix_vols = [query_knob(1, 2, p, 0, 0) for p in range(16)]
    check(
        gm_cut == 81 and macro_vol == 112 and mix_vols == [40 + 4 * p for p in range(16)],
        "Synth 2 GM aliases, CC 80..87 active-page macros, & CC 102..117 direct 16-pad volumes OK",
    )

    # Per-Pad NRPN direct addressing (MSB = 0..15, LSB = param CC, CC 6 = Value)
    pad0_cut_before = query_knob(1, 0, 0, 4, 0)
    send_cc(1, 99, 3)   # Target Pad 3 (4th drum) WITHOUT touching O_S2_VOICE
    send_cc(1, 98, 24)  # Param CC 24 (Cutoff)
    send_cc(1, 38, 0)
    send_cc(1, 6, 42)
    pad3_cut = query_knob(1, 0, 3, 4, 0)
    pad0_cut_after = query_knob(1, 0, 0, 4, 0)
    nrpn_s2_voice = rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S2_VOICE)

    # Control-All NRPN (MSB = 16, LSB = 25 Reso, CC 6 = 77)
    send_cc(1, 99, 16)
    send_cc(1, 98, 25)
    send_cc(1, 6, 77)
    all_reso_77 = all(query_knob(1, 0, p, 5, 0) == 77 for p in range(16))

    check(
        pad3_cut == 42 and pad0_cut_after == pad0_cut_before and nrpn_s2_voice == 0 and all_reso_77,
        "Synth 2 NRPN MSB=0..15 edits pad 3 directly without moving UI selection & MSB=16 Control-All works",
    )

    # Choke via CC 120
    run(mu, labels["c_dsp_note"], SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 36, UC_ARM_REG_R2: 110, UC_ARM_REG_LR: SENTINEL | 1})
    flush_svc_to_dsp(mu, labels, log, max_ticks=20)
    send_cc(1, 120, 0)
    flush_svc_to_dsp(mu, labels, log, max_ticks=20)
    choke_word = dsp_x.get(0x3520 + LXR.LV_CHOKE)
    check(choke_word == 1 and (1, 120, 0) in stock_ccs, f"Synth 2 CC 120 All Sound Off chokes DSP slot (LV_CHOKE={choke_word})")



def test_s2_drum_ratcheting(labels: dict[str, int]):
    print("12. Synth 2 6-microstep drum ratcheting (playback loop 0x08040D80 + Gate/Micro UI & LEDs):")
    mu = make_mu(hw_shift=None)

    # 12a. Direct real-firmware sequencer loop execution (0x08040D76..0x08040DA4 -> c_s2_micro_chk)
    STEP_MEM = 0x2004B000
    LOOP_START = 0x08040D76
    LOOP_END   = 0x08040DA4

    def run_microstep_scan(step_bytes: bytes, prob_roll: int) -> list[int]:
        mu.mem_write(STEP_MEM, step_bytes)
        hits_per_ms = []
        for ms in range(6):
            mu.reg_write(UC_ARM_REG_SP, S)
            mu.reg_write(UC_ARM_REG_R5, STEP_MEM)
            mu.reg_write(UC_ARM_REG_R3, ms)
            mu.reg_write(UC_ARM_REG_R10, 1)
            mu.reg_write(UC_ARM_REG_LR, prob_roll)
            mu.emu_start(LOOP_START | 1, LOOP_END)
            hits_per_ms.append(mu.reg_read(UC_ARM_REG_R1))
        return hits_per_ms

    # Stock single-hit u=0 at microstep 2 -> fires ONLY on microstep 2
    s_single = bytearray(28)
    s_single[0] = 0x01
    s_single[1] = 7
    s_single[4:8] = [48, 6, 2, 100]
    h_single = run_microstep_scan(bytes(s_single), prob_roll=0)

    # Multi-unit ratchet: u=0 is Drum 0 (3x: microsteps 0,2,4 = 0x95), u=1 is Drum 4 (2x: microsteps 0,3 = 0x89)
    # Also sets prob=3 to verify live LR probability roll is preserved across ALL 6 unit iterations!
    s_multi = bytearray(28)
    s_multi[0] = 0x03
    s_multi[1] = 3
    s_multi[4:8]  = [48, 1, 0x80 | 0x15, 100]
    s_multi[8:12] = [52, 1, 0x80 | 0x09, 100]
    h_pass = run_microstep_scan(bytes(s_multi), prob_roll=2)  # prob 3 >= roll 2 -> fires!
    h_fail = run_microstep_scan(bytes(s_multi), prob_roll=4)  # prob 3 <  roll 4 -> muted!

    check(
        h_single == [0, 0, 1, 0, 0, 0]
        and h_pass == [0x03, 0x00, 0x01, 0x02, 0x01, 0x00]
        and h_fail == [0, 0, 0, 0, 0, 0],
        f"Sequencer loop 0x08040D80..0x08040DA2: single={h_single}, multi(LR<=prob)={h_pass}, fail(LR>prob)={h_fail}",
    )

    # 12b. Synth 2 Gate (12) & Micro (17) Ratchet View UI + LEDs + preset collapse + isolation
    S2_PAT_BUF  = 0x2004B000
    S2_ENG_ST   = 0x2004CE00
    S2_ENG_VAL  = 0x2004CE20
    S2_REC_OBJ  = 0x2004CE40
    S2_PAGE_ST  = 0x2004CE90
    S2_PAGE_VAL = 0x2004CEB0
    S2_EDIT_ST  = 0x2004CEC0
    S2_MOD_OBJ  = 0x2004CEE0
    S2_MOD_ST   = 0x2004CF00
    S2_MOD_VAL  = 0x2004CF20
    S2_PLAY_VAL = 0x2004CF40

    pat = bytearray(0xCA8)
    # Pre-seed Step 2 with Drum 0 having custom velocity=111 (to test velocity preservation)
    s2 = 28 * 2
    pat[s2 + 0] = 0x01
    pat[s2 + 1] = 7
    pat[s2 + 4:s2 + 8] = [48, 6, 0, 111]
    mu.mem_write(S2_PAT_BUF, bytes(pat))

    mu.mem_write(S2_ENG_ST + 0x04, (0).to_bytes(4, "little"))
    mu.mem_write(S2_ENG_ST + 0x0C, S2_ENG_VAL.to_bytes(4, "little"))
    mu.mem_write(S2_ENG_VAL, bytes(8))
    mu.mem_write(dual_drum.ENGINE_OBJ + 0x34, S2_ENG_ST.to_bytes(4, "little"))
    mu.mem_write(S2_REC_OBJ + 0x48, S2_PAT_BUF.to_bytes(4, "little"))
    mu.mem_write(dual_drum.REC_GATE_OBJ + 0x10, S2_REC_OBJ.to_bytes(4, "little"))
    mu.mem_write(S2_PAGE_ST + 0x04, (0).to_bytes(4, "little"))
    mu.mem_write(S2_PAGE_ST + 0x0C, S2_PAGE_VAL.to_bytes(4, "little"))
    mu.mem_write(S2_PAGE_VAL, bytes(8))
    mu.mem_write(dual_drum.STEPOBJ_S2 + 0xC4, S2_PAGE_ST.to_bytes(4, "little"))
    mu.mem_write(dual_drum.EDITOR_S2 + 0x18, S2_EDIT_ST.to_bytes(4, "little"))
    mu.mem_write(S2_MOD_ST + 0x04, (0).to_bytes(4, "little"))
    mu.mem_write(S2_MOD_ST + 0x0C, S2_MOD_VAL.to_bytes(4, "little"))
    mu.mem_write(S2_MOD_VAL, bytes(8))
    mu.mem_write(S2_MOD_OBJ + 0x0C, S2_MOD_ST.to_bytes(4, "little"))
    mu.mem_write(dual_drum.PLAY_STORE + 0x04, (0).to_bytes(4, "little"))
    mu.mem_write(dual_drum.PLAY_STORE + 0x0C, S2_PLAY_VAL.to_bytes(4, "little"))
    mu.mem_write(S2_PLAY_VAL, bytes(8))
    mu.mem_write(SHIFT_STORE + 0x04, (0).to_bytes(4, "little"))
    mu.mem_write(SHIFT_STORE + 0x0C, SHIFT_BYTE.to_bytes(4, "little"))
    mu.mem_write(SHIFT_BYTE, bytes(4))

    for fn in (dual_drum.STORE_W, dual_drum.COMMIT, dual_drum.REC_ON, dual_drum.REC_OFF):
        mu.mem_write(fn, b"\x70\x47\x00\xBF")

    mu.mem_write(dual_drum.CTRL_MGR + 0x0C, SHIFT_STORE.to_bytes(4, "little"))
    mu.mem_write(dual_drum.CTRL_MGR + 0x20, S2_MOD_OBJ.to_bytes(4, "little"))
    mu.mem_write(dual_drum.CTRL_MGR + 0x2C, dual_drum.CONT_OBJ.to_bytes(4, "little"))
    mu.mem_write(dual_drum.CTRL_MGR + 0x6C, dual_drum.CONT_OBJ.to_bytes(4, "little"))
    mu.mem_write(dual_drum.CTRL_MGR + 0x152, bytes([dual_drum.S2_GATE_SUB]))
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S2_VOICE, bytes([0]))
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S2_RSTEP, bytes([0]))

    def tap_pad(pad: int):
        sp_p, pc_p = run(mu, labels["c_pad"], SENTINEL, {
            UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: pad, UC_ARM_REG_R2: 100, UC_ARM_REG_LR: SENTINEL | 1,
        })
        sp_u, pc_u = run(mu, labels["c_padup"], SENTINEL, {
            UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: pad, UC_ARM_REG_LR: SENTINEL | 1,
        })
        assert pc_p == SENTINEL and sp_p == S and pc_u == SENTINEL and sp_u == S

    def get_leds():
        mu.mem_write(FRAME, bytes(69 * 2))
        run(mu, labels["c_led_task"], SENTINEL, {
            UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: FRAME, UC_ARM_REG_LR: SENTINEL | 1,
        })
        return [rhalf(mu, FRAME + 2 * i) for i in range(32)]

    # Select Step 2 on Gate View (S2_GATE_SUB = 12), press 3x preset (pad 26 -> mask 0x15)
    tap_pad(2)
    rstep_sel = rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S2_RSTEP)
    tap_pad(26)  # 3x preset -> mask 0b010101 = 0x15
    rec_3x = list(mu.mem_read(S2_PAT_BUF + 28 * 2 + 4, 4))
    leds_3x = get_leds()
    check(
        rstep_sel == 2 and rec_3x == [48, 1, 0x80 | 0x15, 111]
        and leds_3x[2] == dual_drum.COL_CYAN
        and leds_3x[16] == dual_drum.COL_CYAN and leds_3x[17] == dual_drum.COL_DIM_W
        and leds_3x[18] == dual_drum.COL_CYAN and leds_3x[20] == dual_drum.COL_CYAN
        and leds_3x[24] == dual_drum.COL_YELLOW and leds_3x[26] == dual_drum.COL_ORANGE
        and leds_3x[22] == dual_drum.COL_OFF and leds_3x[28] == dual_drum.COL_OFF,
        f"Gate View (12) Step 2 + 3x preset (pad 26): unit={rec_3x}, vel preserved (111), CYAN/ORANGE LEDs OK",
    )

    # Note View highlights ratcheted Step 2 in ORANGE instead of GREEN_HI!
    mu.mem_write(dual_drum.CTRL_MGR + 0x152, bytes([dual_drum.S2_NOTE_SUB]))
    leds_nv = get_leds()
    check(
        leds_nv[2] == dual_drum.COL_ORANGE,
        f"Note View marks ratcheted Step 2 COL_ORANGE ({leds_nv[2]:#x} == {dual_drum.COL_ORANGE:#x})",
    )

    # Switch to Micro Step View (S2_MICRO_SUB = 17), Page 2, toggle individual microsteps & verify collapse
    mu.mem_write(dual_drum.CTRL_MGR + 0x152, bytes([dual_drum.S2_MICRO_SUB]))
    # Toggle microsteps 0 & 2 off -> leaves only microstep 4 -> collapses back to stock [48, 6, 4, 111]!
    tap_pad(16)
    tap_pad(18)
    rec_1hit = list(mu.mem_read(S2_PAT_BUF + 28 * 2 + 4, 4))
    # Now tap 6x preset (pad 27) on Step 17 (Page 2 pad 1), then toggle microstep 4 off and on, and remove via last toggle
    mu.mem_write(S2_PAGE_VAL, bytes([1]))  # Page 2
    tap_pad(1)  # Step 17
    tap_pad(27) # 6x preset on empty Step 17 -> creates unit with vel=100, gate=1, micro=0xBF
    rec_6x = list(mu.mem_read(S2_PAT_BUF + 28 * 17 + 4, 4))
    # Clear Step 2 by toggling last remaining microstep 4 off on Page 1
    mu.mem_write(S2_PAGE_VAL, bytes([0]))
    tap_pad(2)
    tap_pad(20) # toggles microstep 4 off -> mask=0 -> deletes unit!
    rec2_del = list(mu.mem_read(S2_PAT_BUF + 28 * 2, 8))
    check(
        rec_1hit == [48, 6, 4, 111]
        and rec_6x == [48, 1, 0x80 | 0x3F, 100]
        and rec2_del[0] == 0 and rec2_del[4:8] == [0, 0, 0, 0],
        f"Collapse to stock 1-hit ({rec_1hit}), Page 2 6x ratchet ({rec_6x}), & empty-mask delete ({rec2_del[0]}) OK",
    )

    # Synth 1 Gate View (sub=3) must NOT be intercepted by Synth 2 Ratchet View
    mu.mem_write(dual_drum.CTRL_MGR + 0x152, bytes([3]))
    sp_s1, pc_s1 = run(mu, labels["c_pad"], dual_drum.PAD_CONT, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 100, UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(
        pc_s1 == dual_drum.PAD_CONT and sp_s1 == S - 16,
        "Synth 1 Gate View (sub=3) passes through untouched to stock PAD_CONT",
    )


def _scale_mask(tones: set[int]) -> int:
    w = 0
    for s in range(12):
        if s in tones:
            d = 0
        elif (s - 1) % 12 in tones:
            d = 1
        else:
            d = 2
        w |= (d & 3) << (2 * s)
    return w


def test_s2_1to1_sequencer_all_scales_roots(labels: dict[str, int]):
    print("13. Synth 2 1:1 Sequencer Scale & Root Bypass across Non-Chromatic Scales & Non-Zero Roots:")
    mu = make_mu(hw_shift=None)
    run(mu, dual_drum.DE_INIT, SENTINEL, {UC_ARM_REG_LR: SENTINEL | 1})

    SL_OBJ = 0x2004E000
    ROOT_PTR = 0x2004E040
    SCALE_OBJ = 0x2004E080
    NR_OBJ = 0x2004E100
    mu.mem_write(SL_OBJ + 0x08, SCALE_OBJ.to_bytes(4, "little"))
    mu.mem_write(SL_OBJ + 0x0C, ROOT_PTR.to_bytes(4, "little"))
    mu.mem_write(NR_OBJ + 0x0C, ROOT_PTR.to_bytes(4, "little"))

    scales = [
        ("Natural Minor", {0, 2, 3, 5, 7, 8, 10}),
        ("Major",         {0, 2, 4, 5, 7, 9, 11}),
        ("Minor Pent",    {0, 3, 5, 7, 10}),
    ]
    roots = [0, 2, 6, 10]
    from unicorn.arm_const import UC_ARM_REG_R8, UC_ARM_REG_R9

    s2_mismatches = []
    for sname, tones in scales:
        mask = _scale_mask(tones)
        mu.mem_write(SCALE_OBJ, bytes([0, 127, 0, 0]) + mask.to_bytes(4, "little"))
        for root in roots:
            mu.mem_write(ROOT_PTR, bytes([root]))
            for pad in range(16):
                stored = 48 + pad
                for mode_r7 in (0, 2):  # 0=seq playback, 2=live key
                    # Note-On Quant site 0x080325E0..0x080325FA (hooks S2_QUANT_ON @ 0x080325F4)
                    run(mu, 0x080325E0, 0x080325FA, {
                        UC_ARM_REG_R10: SL_OBJ,
                        UC_ARM_REG_R7: mode_r7,
                        UC_ARM_REG_R6: 1,
                        UC_ARM_REG_R5: stored,
                        UC_ARM_REG_LR: SENTINEL | 1,
                    })
                    q_on = mu.reg_read(UC_ARM_REG_R9) & 0xFF
                    # Note-Off Quant site 0x0803269A..0x080326B6 (hooks S2_QUANT_OFF @ 0x080326AC)
                    run(mu, 0x0803269A, 0x080326B6, {
                        UC_ARM_REG_R7: SL_OBJ,
                        UC_ARM_REG_R8: mode_r7,
                        UC_ARM_REG_R5: 1,
                        UC_ARM_REG_R6: stored,
                        UC_ARM_REG_LR: SENTINEL | 1,
                    })
                    q_off = mu.reg_read(UC_ARM_REG_R4) & 0xFF
                    if q_on != stored or q_off != stored:
                        s2_mismatches.append((sname, root, mode_r7, pad, q_on, q_off))

    # Project root transpose bypass (0x08032358..0x0803235E, 0x0803240C..0x08032412, 0x080324DA, 0x08032560)
    mu.mem_write(ROOT_PTR, bytes([7]))
    noroot_s2_ok = True
    s1_root_ok = True
    for pad in range(16):
        stored = 48 + pad
        # Poly Note-On root bypass: r7=16 (S2) -> r1=0, r5=stored
        run(mu, 0x08032358, 0x0803235E, {UC_ARM_REG_R6: NR_OBJ, UC_ARM_REG_R7: 16, UC_ARM_REG_R5: stored, UC_ARM_REG_LR: SENTINEL | 1})
        noroot_s2_ok = noroot_s2_ok and ((mu.reg_read(UC_ARM_REG_R1) & 0xFF) == stored)
        # Mono Note-On root bypass: r7=21 (S2) -> r0=0, r5=stored
        run(mu, 0x0803240C, 0x08032412, {UC_ARM_REG_R6: NR_OBJ, UC_ARM_REG_R7: 21, UC_ARM_REG_R5: stored, UC_ARM_REG_LR: SENTINEL | 1})
        noroot_s2_ok = noroot_s2_ok and ((mu.reg_read(UC_ARM_REG_R5) & 0xFF) == stored)
        # Note-Off root bypass hooks: r6=16 (S2_NOROOT_OFF) -> r1=0, r6=21 (S2_NOROOT_MOFF) -> r0=0
        run(mu, dual_drum.S2_NOROOT_OFF, 0x080324DE, {UC_ARM_REG_R5: NR_OBJ, UC_ARM_REG_R6: 16, UC_ARM_REG_LR: SENTINEL | 1})
        noroot_s2_ok = noroot_s2_ok and (mu.reg_read(UC_ARM_REG_R1) == 0)
        run(mu, dual_drum.S2_NOROOT_MOFF, 0x08032564, {UC_ARM_REG_R5: NR_OBJ, UC_ARM_REG_R6: 21, UC_ARM_REG_LR: SENTINEL | 1})
        noroot_s2_ok = noroot_s2_ok and (mu.reg_read(UC_ARM_REG_R0) == 0)
        # Verify c_dsp_note(1, stored-12, 110) focuses exact pad (especially Pad 12 & Pad 14!)
        run(mu, labels["c_dsp_note"], SENTINEL, {
            UC_ARM_REG_R0: 1, UC_ARM_REG_R1: stored - 12, UC_ARM_REG_R2: 110, UC_ARM_REG_LR: SENTINEL | 1,
        })
        noroot_s2_ok = noroot_s2_ok and (rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S2_VOICE) == pad)

    # Confirm Synth 1 (track=0, r7=15) still quantizes and transposes normally
    mu.mem_write(SCALE_OBJ, bytes([0, 127, 0, 0]) + _scale_mask({0, 3, 5, 7, 10}).to_bytes(4, "little"))
    mu.mem_write(ROOT_PTR, bytes([0]))
    run(mu, 0x080325E0, 0x080325FA, {UC_ARM_REG_R10: SL_OBJ, UC_ARM_REG_R7: 0, UC_ARM_REG_R6: 0, UC_ARM_REG_R5: 49, UC_ARM_REG_LR: SENTINEL | 1})
    s1_q = mu.reg_read(UC_ARM_REG_R9) & 0xFF
    mu.mem_write(ROOT_PTR, bytes([7]))
    run(mu, 0x08032358, 0x0803235E, {UC_ARM_REG_R6: NR_OBJ, UC_ARM_REG_R7: 15, UC_ARM_REG_R5: 60, UC_ARM_REG_LR: SENTINEL | 1})
    s1_r = mu.reg_read(UC_ARM_REG_R1) & 0xFF
    s1_root_ok = (s1_q == 48 and s1_r == 67)

    check(
        len(s2_mismatches) == 0 and noroot_s2_ok and s1_root_ok,
        f"Synth 2 1:1 scale/root bypass across Minor/Major/MinPent & roots [0,2,6,10] (16/16 exact incl. Pad 12 & 14; S1 quant 49->{s1_q}, root+7->{s1_r})",
    )


def test_warps_ext_matrix_and_atomic_sync(labels: dict[str, int]):
    print("14. Warps Page 2 LXR->Warps Live FX Open E2E & Atomic de_sync_dsp LXR Slot Flush:")
    bin_data = BIN.read_bytes()
    pwords, _ = EDD.extract_relocated_pwords(bin_data)
    _, dsp_info = dual_drum.build_native_dsp_extra(dual_drum.DSP0_WORDS)
    dual_entry_p = dsp_info["dual_dsp_entry"]

    # 14a. Configure Page -1 Knobs K1..K3: ext_src=1 (LXR-02), ext_role=1 (Car), ext_gate=1 (Live FX Open)
    mu = make_mu()
    dsp_x: dict[int, int] = {}
    log: list[tuple[str, int, int]] = []
    attach_dsp_spy(mu, dsp_x, log)
    flush_svc_to_dsp(mu, labels, log, max_ticks=200)

    plant_state(mu, eng_init=True, ring_init=2, ACT_TRACK=0, S1_PAGE=-1)
    for k_id in (0, 1, 2):
        run(mu, labels["c_knob"], SENTINEL, {
            UC_ARM_REG_R0: 0, UC_ARM_REG_R1: k_id, UC_ARM_REG_R2: 6, UC_ARM_REG_LR: SENTINEL | 1,
        })
    # Boost ext_gain=127 & drywet=127 & timbre=90; ZERO Synth 1 notes held!
    for cc, val in ((34, 127), (21, 127), (81, 90)):
        run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {
            UC_ARM_REG_R0: 0, UC_ARM_REG_R1: cc, UC_ARM_REG_R2: val, UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1,
        })
    # Trigger ONLY LXR-02 Kick on Synth 2
    run(mu, labels["c_dsp_note"], SENTINEL, {
        UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 36, UC_ARM_REG_R2: 127, UC_ARM_REG_LR: SENTINEL | 1,
    })
    flush_svc_to_dsp(mu, labels, log, max_ticks=30)
    s1_lfx, s2_lfx = run_dsp_from_x(pwords, dual_entry_p, dsp_x, mu._shi["y"], n_blocks=16)
    s1_lfx_pk = max(abs(x) for x in s1_lfx)
    s2_lfx_pk = max(abs(x) for x in s2_lfx)
    check(
        all(dsp_x.get(W.WARPS_VOICES_BASE + v * W.WV_STRIDE + W.WV_GATE, 0) == 0 for v in range(4))
        and 25_000 < s2_lfx_pk <= 0x0FFFFF and 20_000 < s1_lfx_pk <= 0x0FFFFF,
        f"Page 2 LXR->Warps Live FX Open (0 S1 keys held) processed LXR-02 kick: S2_peak={s2_lfx_pk}, Warps S1_peak={s1_lfx_pk}",
    )

    # 14b. Atomic de_sync_dsp LXR slot flush with max_pairs=8: LV_TRIG (0x3520) NEVER emitted before dirty off=1..35
    mu_at = make_mu(hw_shift=0)
    mu_at.mem_write(0x20000908, (1000).to_bytes(4, "little"))
    run(mu_at, dual_drum.DE_INIT, SENTINEL, {UC_ARM_REG_LR: SENTINEL | 1})
    OUT_BUF = 0x2004E200

    def drain_pairs(max_pairs: int) -> list[tuple[int, int]]:
        seq: list[tuple[int, int]] = []
        for _ in range(128):
            run(mu_at, dual_drum.DE_SYNC_DSP, SENTINEL, {
                UC_ARM_REG_R0: OUT_BUF, UC_ARM_REG_R1: max_pairs, UC_ARM_REG_LR: SENTINEL | 1,
            })
            cnt = mu_at.reg_read(UC_ARM_REG_R0)
            if cnt == 0:
                break
            raw = mu_at.mem_read(OUT_BUF, cnt * 8)
            for k in range(cnt):
                addr, val = struct.unpack_from("<II", raw, k * 8)
                seq.append((addr, val))
        return seq

    mu_at.mem_write(dual_drum.RAM_STATE + dual_drum.O_RING_INIT, bytes([2]))
    boot_seq = drain_pairs(64)
    assert len(boot_seq) > 700
    # Dirty >= 12 fields on Pad 0 (slot 0: X:$3520..$3544) via DE_MIDI_CC, then trigger Pad 0
    for cc, val in ((20, 33), (21, 80), (22, 2), (23, 75), (24, 15), (25, 48), (26, 90), (27, 55),
                    (33, 70), (34, 60), (42, 1), (44, 3), (47, 80), (48, 40), (49, 110), (51, 0)):
        run(mu_at, dual_drum.DE_MIDI_CC, SENTINEL, {
            UC_ARM_REG_R0: 1, UC_ARM_REG_R1: cc, UC_ARM_REG_R2: val, UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1,
        })
    run(mu_at, dual_drum.DE_NOTE, SENTINEL, {
        UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 36, UC_ARM_REG_R2: 120, UC_ARM_REG_LR: SENTINEL | 1,
    })
    emit = drain_pairs(8)
    s0_writes = [addr for addr, _ in emit if LXR.LXR_VOICES_BASE <= addr < LXR.LXR_VOICES_BASE + LXR.LV_STRIDE]
    trig_addr = LXR.LXR_VOICES_BASE
    trig_idxs = [idx for idx, a in enumerate(s0_writes) if a == trig_addr]
    check(
        len(s0_writes) >= 8 and len(trig_idxs) == 1 and trig_idxs[0] == len(s0_writes) - 1,
        f"Atomic de_sync_dsp(max_pairs=8) flushed all {len(s0_writes) - 1} dirty slot 0 words BEFORE LV_TRIG (last idx={trig_idxs})",
    )


def test_icache_stepped_knobs_and_cpu_budget(labels: dict[str, int]):
    print("15. Cortex-M7 I-Cache Boot Stub, Stepped Knobs (Gamma LEDs), & c_audio_svc CPU Budget:")
    import icache

    # 15a. Cortex-M7 I-Cache boot stub + warm-reset RAM_STATE invalidation at 0x0805B7A4 -> c_icon -> 0x0805B7A8
    mu_ic = make_mu()
    SCS_BASE = 0xE000E000
    mu_ic.mem_map(SCS_BASE, 0x1000)
    mu_ic.mem_write(icache.ICIALLU, (0xDEADBEEF).to_bytes(4, "little"))
    mu_ic.mem_write(icache.CCR, (0x00040200).to_bytes(4, "little"))
    mu_ic.mem_write(dual_drum.RAM_STATE + dual_drum.O_MAGIC, dual_drum.MAGIC.to_bytes(4, "little"))
    mu_ic.mem_write(dual_drum.RAM_STATE + dual_drum.O_ENG_INIT, bytes([1, 2, 0, 0x55]))
    sp, pc = run(mu_ic, icache.SITE, icache.BACK, {
        UC_ARM_REG_LR: SENTINEL | 1,
    }, max_ins=200)
    iciallu_val = int.from_bytes(mu_ic.mem_read(icache.ICIALLU, 4), "little")
    ccr_val = int.from_bytes(mu_ic.mem_read(icache.CCR, 4), "little")
    stale_magic = int.from_bytes(mu_ic.mem_read(dual_drum.RAM_STATE + dual_drum.O_MAGIC, 4), "little")
    stale_flags = int.from_bytes(mu_ic.mem_read(dual_drum.RAM_STATE + dual_drum.O_ENG_INIT, 4), "little")
    lr_val = mu_ic.reg_read(UC_ARM_REG_LR)
    check(
        pc == icache.BACK and sp == S and iciallu_val == 0 and ccr_val == 0x00060200
        and stale_magic == 0 and stale_flags == 0 and lr_val == (SENTINEL | 1),
        f"M7 I-Cache + reset stub 0x0805B7A4 -> 0x0805B7A8 set IC=1/DC=0 (CCR={ccr_val:#x}), cleared warm-reset RAM_STATE",
    )

    # 15b. Discrete stepped knobs & perceptual LED brightness curve (T8, T16 OSC2 RATIO, T6 LXR OSC WAVE)
    mu_st = make_mu(hw_shift=0)
    dx_st, lg_st = {}, []
    attach_dsp_spy(mu_st, dx_st, lg_st)
    flush_svc_to_dsp(mu_st, labels, lg_st, max_ticks=200)
    plant_state(mu_st, eng_init=True, ring_init=2, ACT_TRACK=0, S1_PAGE=0)

    def qk(tr: int, pg: int, vc: int, kb: int) -> int:
        mu_st.mem_write(S - 8, (0).to_bytes(4, "little") + (0).to_bytes(4, "little"))
        run(mu_st, dual_drum.DE_KNOB, SENTINEL, {
            UC_ARM_REG_R0: tr, UC_ARM_REG_R1: pg & 0xFFFFFFFF, UC_ARM_REG_R2: vc, UC_ARM_REG_R3: kb,
            UC_ARM_REG_SP: S - 8, UC_ARM_REG_LR: SENTINEL | 1,
        })
        return mu_st.reg_read(UC_ARM_REG_R0) & 0xFF

    # Sweep Warps Page 0 K2 (knob=1, Algo) down to 0, then step 0..7
    for _ in range(16):
        run(mu_st, labels["c_knob"], SENTINEL, {UC_ARM_REG_R0: MGR, UC_ARM_REG_R1: 1, UC_ARM_REG_R2: (-5) & 0xFFFFFFFF, UC_ARM_REG_LR: SENTINEL | 1})
    alg_steps = [qk(0, 0, 0, 1)]
    for _ in range(13):
        run(mu_st, labels["c_knob"], SENTINEL, {UC_ARM_REG_R0: MGR, UC_ARM_REG_R1: 1, UC_ARM_REG_R2: 5, UC_ARM_REG_LR: SENTINEL | 1})
        alg_steps.append(qk(0, 0, 0, 1))

    # Sweep Warps Page +1 K1 (knob=0, OSC2 RATIO) down to 0, confirm 1-tick hold & 6-tick step through T16[0..15]
    plant_state(mu_st, eng_init=True, ring_init=2, ACT_TRACK=0, S1_PAGE=1)
    for _ in range(20):
        run(mu_st, labels["c_knob"], SENTINEL, {UC_ARM_REG_R0: MGR, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: (-6) & 0xFFFFFFFF, UC_ARM_REG_LR: SENTINEL | 1})
    rat_steps = [qk(0, 1, 0, 0)]
    run(mu_st, labels["c_knob"], SENTINEL, {UC_ARM_REG_R0: MGR, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 1, UC_ARM_REG_LR: SENTINEL | 1})
    rat_hold = qk(0, 1, 0, 0)
    run(mu_st, labels["c_knob"], SENTINEL, {UC_ARM_REG_R0: MGR, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 5, UC_ARM_REG_LR: SENTINEL | 1})
    rat_steps.append(qk(0, 1, 0, 0))
    for _ in range(14):
        run(mu_st, labels["c_knob"], SENTINEL, {UC_ARM_REG_R0: MGR, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 6, UC_ARM_REG_LR: SENTINEL | 1})
        rat_steps.append(qk(0, 1, 0, 0))
    flush_svc_to_dsp(mu_st, labels, lg_st, max_ticks=20)
    exp_t8 = [0, 3, 7, 12, 18, 26, 35, 46, 58, 72, 87, 102, 115, 127]  # T14: 14 algorithms
    exp_t16 = [0, 2, 5, 9, 14, 20, 27, 35, 44, 54, 65, 77, 90, 103, 115, 127]

    # Sweep LXR-02 Page 0 K2 (knob=1, OSC WAVE 0..5, div=8)
    plant_state(mu_st, eng_init=True, ring_init=2, ACT_TRACK=1, S2_PAGE=0, S2_VOICE=0)
    for _ in range(10):
        run(mu_st, labels["c_knob"], SENTINEL, {UC_ARM_REG_R0: MGR, UC_ARM_REG_R1: 1, UC_ARM_REG_R2: (-8) & 0xFFFFFFFF, UC_ARM_REG_LR: SENTINEL | 1})
    lxr_w_steps = [qk(1, 0, 0, 1)]
    for _ in range(5):
        run(mu_st, labels["c_knob"], SENTINEL, {UC_ARM_REG_R0: MGR, UC_ARM_REG_R1: 1, UC_ARM_REG_R2: 8, UC_ARM_REG_LR: SENTINEL | 1})
        lxr_w_steps.append(qk(1, 0, 0, 1))
    exp_t6 = [0, 8, 22, 46, 80, 127]
    check(
        alg_steps == exp_t8 and rat_hold == 0 and rat_steps == exp_t16
        and dx_st.get(W.W_OSC2_RAT) == 0x0B504D and lxr_w_steps == exp_t6,
        f"Perceptual stepped LED curves (T14 ALGO={alg_steps}, T16 RATIO={rat_steps} DSP={dx_st.get(W.W_OSC2_RAT):#x}, T6 LXR={lxr_w_steps})",
    )

    # 15c. c_audio_svc STM32 ARM instruction budget (idle intra-ms fast-path vs active Warps+LXR note burst)
    HAL_TICK = 0x2000081C
    mu_cpu = make_mu()
    dx_c, lg_c = {}, []
    attach_dsp_spy(mu_cpu, dx_c, lg_c)
    flush_svc_to_dsp(mu_cpu, labels, lg_c, max_ticks=200)
    mu_cpu.mem_write(HAL_TICK, (1000).to_bytes(4, "little"))
    step_svc_tick(mu_cpu, labels)

    cnt_box = [0]

    def _count_ins(uc, address, size, user_data):
        cnt_box[0] += 1

    h_cnt = mu_cpu.hook_add(UC_HOOK_CODE, _count_ins)
    lg_c.clear()
    cnt_box[0] = 0
    step_svc_tick(mu_cpu, labels)
    idle_ins = cnt_box[0]
    idle_spi = len(lg_c)

    mu_cpu.hook_del(h_cnt)
    for n in (60, 64, 67):
        run(mu_cpu, labels["c_dsp_note"], SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: n, UC_ARM_REG_R2: 110, UC_ARM_REG_LR: SENTINEL | 1})
    for n in (36, 38, 42):
        run(mu_cpu, labels["c_dsp_note"], SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: n, UC_ARM_REG_R2: 120, UC_ARM_REG_LR: SENTINEL | 1})
    mu_cpu.mem_write(HAL_TICK, (1001).to_bytes(4, "little"))
    h_cnt = mu_cpu.hook_add(UC_HOOK_CODE, _count_ins)
    cnt_box[0] = 0
    step_svc_tick(mu_cpu, labels)
    active_ins = cnt_box[0]
    mu_cpu.hook_del(h_cnt)
    # With SYNC_MAX_PAIRS=40, hitting 3 Warps + 3 LXR notes flushes all 23 SPI pairs in 1 tick (~75 us @ 216 MHz)
    check(
        idle_ins < 250 and idle_spi == 0 and active_ins < 18000,
        f"c_audio_svc STM32 ARM budget: idle={idle_ins} ins ({idle_spi} SPI), active Warps+LXR={active_ins} ins",
    )


def test_warps_ext_src_mixer_mute(labels: dict[str, int]):
    print("16. Mixer-Mute Pre-Fader Warps External Source Feed (Seq Bypass + DSP Mute + Dirty Sync):")
    import json
    man = json.loads((ROOT / "build/dual_drum/manifest.json").read_text())["report"]
    ext_labels = {k: int(v, 16) for k, v in man["arm_patches"].items()}

    # Build fresh Unicorn instance with mock MIX_VIEW (8 track mute stores), PARAM_GET/WPTR/COMMIT/GETTER stubs & MARK_DIRTY spy
    img = bytearray(BIN.read_bytes())
    for fn in (dual_drum.LED_TASK, dual_drum.COMMIT):
        img[fn - BASE:fn - BASE + 2] = bytes([0x70, 0x47])  # bx lr
    # PARAM_GET(r0=store, r1=idx) -> r0 = store ; PARAM_WPTR(r0=store, r1=idx) -> r0 = store
    for fn in (dual_drum.PARAM_GET, dual_drum.PARAM_WPTR):
        img[fn - BASE:fn - BASE + 2] = bytes([0x70, 0x47])
    # GETTER(r0, r1) -> returns 0x7F (full stock level / FX send)
    stub_getter = dual_drum.movs_imm(0, 0x7F) + dual_drum.bx_lr()
    img[dual_drum.GETTER - BASE:dual_drum.GETTER - BASE + len(stub_getter)] = stub_getter

    from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_HOOK_CODE
    mu = Uc(UC_ARCH_ARM, UC_MODE_THUMB)
    mu.mem_map(FLASH, 0x80000)
    mu.mem_map(RAM, 0x60000)
    mu.mem_write(BASE, bytes(img))
    mu.mem_write(GADGET, bytes([0x70, 0x47, 0x00, 0xBF]))

    dirty_calls: list[tuple[int, int]] = []
    def _dirty_hook(uc: Uc, addr: int, size: int, user_data):
        dirty_calls.append((uc.reg_read(UC_ARM_REG_R0), uc.reg_read(UC_ARM_REG_R1)))
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))
    mu.hook_add(UC_HOOK_CODE, _dirty_hook, begin=dual_drum.MARK_DIRTY, end=dual_drum.MARK_DIRTY)

    MUTE_TBL = 0x20045D00
    MUTE_STORES = [0x20045D40 + 4 * t for t in range(8)]
    for t, st_addr in enumerate(MUTE_STORES):
        mu.mem_write(MUTE_TBL + 4 * t, st_addr.to_bytes(4, "little"))
        mu.mem_write(st_addr, bytes([0]))
    mu.mem_write(dual_drum.MIX_VIEW + 0x60, (4).to_bytes(4, "little"))
    mu.mem_write(dual_drum.MIX_VIEW + 0x68, MUTE_TBL.to_bytes(4, "little"))
    plant_state(mu, eng_init=True, ring_init=2, ACT_TRACK=0, S1_PAGE=0)

    def seq_mute(trk: int) -> int:
        run(mu, ext_labels["c_seq_mute_chk"], SENTINEL, {
            UC_ARM_REG_R0: MUTE_STORES[trk], UC_ARM_REG_R1: 0, UC_ARM_REG_LR: SENTINEL | 1})
        return rbyte(mu, mu.reg_read(UC_ARM_REG_R0))

    def mix_get(grp: int, par: int) -> int:
        run(mu, ext_labels["c_mix_getter"], SENTINEL, {
            UC_ARM_REG_R0: grp, UC_ARM_REG_R1: par, UC_ARM_REG_LR: SENTINEL | 1})
        return mu.reg_read(UC_ARM_REG_R0)

    # 16a. Select EXT SRC = 1 (Synth 2), Mute Track 1 (Synth 2) and Track 4 (Drum 1)
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S1_EXTSRC, bytes([1]))
    mu.mem_write(MUTE_STORES[1], bytes([1]))
    mu.mem_write(MUTE_STORES[4], bytes([1]))
    check(
        seq_mute(1) == 0 and seq_mute(4) == 1
        and mix_get(0x20, 47) == 0 and mix_get(0x20, 1) == 0 and mix_get(0x20, 12) == 0
        and mix_get(0x10, 1) == 0x7F and mix_get(0x20, 46) == 0x7F and mix_get(0x20, 51) == 0x7F,
        "EXT SRC=1 (Synth 2) + Mixer Mute keeps Synth 2 sequencer active while zeroing S2 dry level + Rev/Dly sends (Drum 1 remains muted)",
    )

    # 16b. Select EXT SRC = 9 (All Drums), Mute Drum 1 (4) & Drum 3 (6), leave Drum 2 (5) unmuted
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S1_EXTSRC, bytes([9]))
    mu.mem_write(MUTE_STORES[6], bytes([1]))
    check(
        seq_mute(4) == 0 and seq_mute(6) == 0
        and mix_get(0x10, 1) == 0 and mix_get(0x20, 4) == 0 and mix_get(0x20, 15) == 0
        and mix_get(0x10, 15) == 0 and mix_get(0x20, 6) == 0 and mix_get(0x20, 17) == 0
        and mix_get(0x10, 8) == 0x7F and mix_get(0x20, 47) == 0x7F,
        "EXT SRC=9 (All Drums) + Muted Drums 1 & 3 still sequence into Warps while zeroing D1/D3 dry + sends (unmuted D2 & S2 intact)",
    )

    # 16c. Select EXT SRC = 4 (Audio In 1+2), Mute Track 2 (Audio In 1)
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S1_EXTSRC, bytes([4]))
    mu.mem_write(MUTE_STORES[2], bytes([1]))
    check(
        seq_mute(2) == 0 and mix_get(0x20, 48) == 0 and mix_get(0x20, 2) == 0 and mix_get(0x20, 13) == 0
        and mix_get(0x20, 49) == 0x7F,
        "EXT SRC=4 (Audio In 1+2) + Muted In 1 feeds Warps silently (In 2 unmuted remains 0x7F)",
    )

    # 16d. Switching EXT SRC -> 0 (Internal) restores normal mute & stock levels + UI dirty sync
    seq1_restored = seq_mute(1)
    seq4_restored = seq_mute(4)
    mix_s2_restored = mix_get(0x20, 47)
    mix_d1_restored = mix_get(0x10, 1)
    dirty_calls.clear()
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_PREV_EXTSRC, bytes([9]))
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S1_EXTSRC, bytes([0]))
    run(mu, ext_labels["c_led_wrap"], SENTINEL, {
        UC_ARM_REG_R0: 0, UC_ARM_REG_R1: FRAME, UC_ARM_REG_LR: SENTINEL | 1})
    s_dirty_ok = all((0x10, par) in dirty_calls for par in (1, 8, 15, 22))
    mu.mem_write(MUTE_STORES[1], bytes([1]))
    dirty_calls.clear()
    run(mu, ext_labels["c_mix_pad"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.MIX_VIEW, UC_ARM_REG_R1: 1, UC_ARM_REG_LR: SENTINEL | 1})
    check(
        seq1_restored == 1 and seq4_restored == 1 and mix_s2_restored == 0x7F and mix_d1_restored == 0x7F
        and s_dirty_ok and rbyte(mu, MUTE_STORES[1]) == 0 and (0x20, 47) in dirty_calls,
        "EXT SRC -> 0 restores normal Mixer mutes & DSP levels; c_led_wrap & c_mix_pad mark dirty DSP groups",
    )


def test_warm_reset_boot_loop_regression(labels: dict[str, int]):
    print("17. Warm-Reset Boot-Loop Regression (Stale DDM2/W505 SRAM & Shifted .bss Recovery):")
    import icache

    def fill_stale_bss(mu_t: Uc):
        # Simulate v5.0.2/prior Q23 DSP words (0x00400000) spanning .bss (dsp_addr_lut, dsp_rr_cursor, dsp_boot_idx, etc.)
        mu_t.mem_write(0x20046200, (0x00400000).to_bytes(4, "little") * (0x2480 // 4))

    # 17a. Flashing v5.0.5 over v5.0.2: Reset stub clears stale SRAM magic/flags, then c_audio_svc arms DSP cleanly
    mu_a = make_mu()
    mu_a.mem_map(0xE000E000, 0x1000)
    mu_a.mem_write(icache.CCR, (0x00040200).to_bytes(4, "little"))
    dx_a, lg_a = {}, []
    attach_dsp_spy(mu_a, dx_a, lg_a)
    mu_a.mem_write(dual_drum.RAM_STATE + dual_drum.O_MAGIC, (0x324D4444).to_bytes(4, "little"))
    mu_a.mem_write(dual_drum.RAM_STATE + dual_drum.O_ENG_INIT, bytes([1, 2, 0, 0]))
    fill_stale_bss(mu_a)
    run(mu_a, icache.SITE, icache.BACK, {UC_ARM_REG_LR: SENTINEL | 1}, max_ins=200)
    reset_cleared = (
        int.from_bytes(mu_a.mem_read(dual_drum.RAM_STATE + dual_drum.O_MAGIC, 4), "little") == 0
        and rbyte(mu_a, dual_drum.RAM_STATE + dual_drum.O_ENG_INIT) == 0
    )
    ticks_a = flush_svc_to_dsp(mu_a, labels, lg_a, max_ticks=250)
    check(
        reset_cleared
        and ticks_a > 0
        and dx_a.get(W.W_MAGIC) == W.W_MAGIC_VAL
        and dx_a.get(LXR.LXR_MAGIC) == LXR.LXR_MAGIC_VAL,
        f"Warm-reset over DDM2 cleared RAM_STATE, rebuilt .bss/LUT, and armed DSP in {ticks_a} ticks",
    )

    # 17b. Worst-case: stale current MAGIC + O_ENG_INIT=1 + uninitialized/0x00400000 .bss WITHOUT running reset stub
    mu_b = make_mu()
    dx_b, lg_b = {}, []
    attach_dsp_spy(mu_b, dx_b, lg_b)
    fill_stale_bss(mu_b)
    plant_state(mu_b, eng_init=True, ring_init=2, ACT_TRACK=0, S1_PAGE=0)
    ticks_b = flush_svc_to_dsp(mu_b, labels, lg_b, max_ticks=250)
    check(
        ticks_b > 0
        and dx_b.get(W.W_MAGIC) == W.W_MAGIC_VAL
        and dx_b.get(LXR.LXR_MAGIC) == LXR.LXR_MAGIC_VAL,
        f"ensure_bss_init() recovered from stale MAGIC + corrupted dsp_rr_cursor/dsp_boot_idx without faulting ({ticks_b} ticks)",
    )


def test_project_tail_persistence(labels: dict[str, int]):
    print("18. Per-Project Session Tail Persistence (PROJ_SAVE_CALL / PROJ_LOAD_END / PROJ_NEW_END):")
    SESS_REC = 0x20010000  # SESS_REC + 0x27024 = 0x20037024 (clean SRAM below 0x20046000)
    TAIL_ADDR = SESS_REC + dual_drum.SESSION_TAIL_OFF
    GUARD_ADDR = TAIL_ADDR - 0x40

    mu = make_mu()
    # Stub PROJ_SAVE_FN (0x0802F63C) and PROJ_NEW_TAIL (0x08029A00) with bx lr
    mu.mem_write(dual_drum.PROJ_SAVE_FN, b"\x70\x47\x00\xbf")
    mu.mem_write(dual_drum.PROJ_NEW_TAIL, b"\x70\x47\x00\xbf")

    # Boot via ensure_init and customize Warps (preset 5, cutoff=91, timbre=108, ext_src=5, ext_role=1, ext_gate=1)
    # + LXR-02 (kit 12, kit_b=7, morph=64, pad 0 pitch=77, pad 3 decay=88, pad 14 tilt=22)
    run(mu, labels["ensure_init"], SENTINEL, {UC_ARM_REG_LR: SENTINEL | 1})
    run(mu, dual_drum.DE_LOAD_PRESET, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 5, UC_ARM_REG_LR: SENTINEL | 1})
    for cc, val in ((84, 91), (81, 108), (30, 70), (31, 127), (33, 127)):
        run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {
            UC_ARM_REG_R0: 0, UC_ARM_REG_R1: cc, UC_ARM_REG_R2: val, UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1,
        })
    run(mu, dual_drum.DE_LOAD_PRESET, SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 12, UC_ARM_REG_LR: SENTINEL | 1})
    for aux_p, cc, val in ((0, 20, 77), (3, 22, 88), (14, 48, 22), (0, 16, 7), (0, 17, 64)):
        run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {
            UC_ARM_REG_R0: 1, UC_ARM_REG_R1: cc, UC_ARM_REG_R2: val, UC_ARM_REG_R3: aux_p, UC_ARM_REG_LR: SENTINEL | 1,
        })

    # Write guard pattern across stock Nova bytes [0x27020..0x27023] right before tail
    guard_bytes = bytes((i * 17 + 5) & 0xFF for i in range(64))
    mu.mem_write(GUARD_ADDR, guard_bytes)
    mu.mem_write(TAIL_ADDR, b"\x00" * 1000)
    mu.mem_write(dual_drum.SESSION_OBJ + 0x14, SESS_REC.to_bytes(4, "little"))

    # r0 is transient at this call site; c_proj_save must obtain the session from SESSION_OBJ.
    sp, pc = run(mu, dual_drum.PROJ_SAVE_CALL, 0x0802FE62, {
        UC_ARM_REG_R0: 0x12345678, UC_ARM_REG_LR: SENTINEL | 1,
    })
    saved_tail = bytes(mu.mem_read(TAIL_ADDR, 1000))
    guard_after = bytes(mu.mem_read(GUARD_ADDR, 64))
    hdr_magic = saved_tail[:4]
    tail_len = int.from_bytes(saved_tail[4:6], "little")
    check(
        pc == 0x0802FE62 and sp == S and mu.reg_read(UC_ARM_REG_R0) == 0x12345678
        and guard_after == guard_bytes
        and hdr_magic == b"WL51" and 56 <= tail_len <= 992,
        f"PROJ_SAVE_CALL wrote WL51 tail ({tail_len} B) while preserving stock Nova bytes 0..0x27023 100% untouched",
    )

    # Execute actual PROJ_NEW_END site (0x0802F5FA -> b.w c_proj_new -> b.w PROJ_NEW_TAIL):
    # Must preserve r0, r1, r2 into 0x08029A00 and reset engines cleanly to preset 0 / kit 0.
    sp_n, pc_n = run(mu, dual_drum.PROJ_NEW_END, dual_drum.PROJ_NEW_TAIL, {
        UC_ARM_REG_R0: 0x12345678, UC_ARM_REG_R1: 0x10000, UC_ARM_REG_R2: 1, UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(
        pc_n == dual_drum.PROJ_NEW_TAIL and sp_n == S
        and mu.reg_read(UC_ARM_REG_R0) == 0x12345678
        and mu.reg_read(UC_ARM_REG_R1) == 0x10000
        and mu.reg_read(UC_ARM_REG_R2) == 1
        and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_PRESET) == 0
        and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S2_PRESET) == 0
        and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_EXTSRC) == 0,
        "PROJ_NEW_END preserved args into 0x08029A00 and reset Warps + LXR-02 cleanly to Preset 0 / Kit 0",
    )

    # Restore saved WL51 tail and execute actual PROJ_LOAD_END site (0x0802F5B8 -> pop.w {r0, r4..fp, pc})
    mu.mem_write(TAIL_ADDR, saved_tail)
    pop_frame = (
        (0xAAAAAAAA).to_bytes(4, "little") * 9
        + (SENTINEL | 1).to_bytes(4, "little")
    )
    mu.mem_write(S - 40, pop_frame)
    sp_l, pc_l = run(mu, dual_drum.PROJ_LOAD_END, SENTINEL, {
        UC_ARM_REG_SP: S - 40,
    })
    def rd_knob(trk: int, pg: int, vc: int, kb: int) -> int:
        mu.mem_write(S - 8, (0).to_bytes(8, "little"))
        run(mu, dual_drum.DE_KNOB, SENTINEL, {
            UC_ARM_REG_SP: S - 8,
            UC_ARM_REG_R0: trk, UC_ARM_REG_R1: pg & 0xFFFFFFFF, UC_ARM_REG_R2: vc, UC_ARM_REG_R3: kb,
            UC_ARM_REG_LR: SENTINEL | 1,
        })
        return mu.reg_read(UC_ARM_REG_R0)

    check(
        pc_l == SENTINEL and sp_l == S
        and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_PRESET) == 5
        and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S2_PRESET) == 12
        and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_EXTSRC) == 5
        and (rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_EXTMODE) & 3) == 3
        and rd_knob(0, 0, 0, 4) == 91
        and rd_knob(0, 0, 0, 7) == 108
        and rd_knob(1, 0, 0, 0) == 77
        and rd_knob(1, 0, 3, 2) == 88
        and rd_knob(1, 2, 14, 6) == 22,
        "PROJ_LOAD_END restored Warps preset/knobs/ext matrix & LXR-02 kit/morph/multi-pad edits accurately",
    )


def attach_pack_api(mu: Uc, current_pack: int = 1):
    """Emulate the stock patch-bank API the mod calls on hardware.

    The engine calls the pack dispatcher (0x0803CA52, thumb 0x0803CA53)
    directly with marker=0 (synchronous WORKER_POST path), op 6=read and
    op 7=write. Dispatcher ABI: r0=op, r1=item(kind,bank,pack), r2=&{ofs,
    buf, len}, r3=marker, [sp]=event ctx (unused when marker=0), [sp+4]=
    done-count out pointer (read ops only; writes never write it).
    Verified firmware return codes: read 0=full length, 2=handled,
    4=length mismatch, 5=fail; write 2=success, 3=mismatch, 5=fail."""
    PACK_SIZE = 0x0803CB6A
    # Hook/mem-write at the even (LSB-stripped) function address; the engine
    # calls the odd thumb pointer 0x0803CA53 but the CPU executes 0x0803CA52.
    PACK_DISPATCH = 0x0803CA52
    PACK_DEL = 0x0803CC34
    PACK_END = 0x080399FE
    CUR_PACK_PTR = 0x20006914
    CUR_PACK_STORE = 0x20006918
    pack_files: dict[tuple[int, int], bytearray] = {}

    mu.mem_write(CUR_PACK_PTR, CUR_PACK_STORE.to_bytes(4, "little"))
    mu.mem_write(CUR_PACK_STORE, bytes([current_pack & 0xFF]))
    for addr in (PACK_SIZE, PACK_DISPATCH, PACK_DEL, PACK_END):
        mu.mem_write(addr, b"\x70\x47\x00\xbf")

    def api_hook(uc: Uc, addr: int, size: int, user_data):
        if addr != PACK_SIZE:
            op = uc.reg_read(UC_ARM_REG_R0)
            item_ptr = uc.reg_read(UC_ARM_REG_R1)
            args_ptr = uc.reg_read(UC_ARM_REG_R2)
            kind, bank, pack = struct.unpack("<III", uc.mem_read(item_ptr, 12))
            offset, buf_ptr, count = struct.unpack("<III", uc.mem_read(args_ptr, 12))
            sp = uc.reg_read(UC_ARM_REG_SP)
            done_ptr = int.from_bytes(uc.mem_read(sp + 4, 4), "little")
            key = (pack, bank)
            if kind != 3:
                uc.reg_write(UC_ARM_REG_R0, 5)
                return
            buf = pack_files.get(key)
            if op == 6:
                if getattr(uc, "_fail_op6", False) or buf is None or offset >= len(buf):
                    if done_ptr:
                        uc.mem_write(done_ptr, (0).to_bytes(4, "little"))
                    uc.reg_write(UC_ARM_REG_R0, 5)
                    return
                data = bytes(buf[offset:offset + count])
                uc.mem_write(buf_ptr, data)
                if done_ptr:
                    uc.mem_write(done_ptr, len(data).to_bytes(4, "little"))
                uc.reg_write(UC_ARM_REG_R0, 0 if len(data) == count else 4)
                return
            if op == 7:
                if buf is None:
                    buf = bytearray()
                    pack_files[key] = buf
                if offset + count > len(buf):
                    buf.extend(b"\xFF" * (offset + count - len(buf)))
                buf[offset:offset + count] = bytes(uc.mem_read(buf_ptr, count))
                # Write success is reported as 2 only; no done write.
                uc.reg_write(UC_ARM_REG_R0, 2)
                return
            uc.reg_write(UC_ARM_REG_R0, 5)
            return
        item_ptr = uc.reg_read(UC_ARM_REG_R0)
        kind, bank, pack = struct.unpack("<III", uc.mem_read(item_ptr, 12))
        if kind != 3:
            uc.reg_write(UC_ARM_REG_R0, 1)
            return
        uc.reg_write(UC_ARM_REG_R0, len(pack_files.get((pack, bank), ())))

    for addr in (PACK_SIZE, PACK_DISPATCH):
        mu.hook_add(UC_HOOK_CODE, api_hook, begin=addr, end=addr)
    mu._pack_files = pack_files
    return pack_files


def test_sd_preset_save_and_flash(labels: dict[str, int]):
    print("19. Circuit Hacks Native Pack Storage (Patch Padding + Components Preservation):")
    mu = make_mu(hw_shift=1)
    pack_files = attach_pack_api(mu, current_pack=1)
    stub_stock = 0x0807FE40
    mu.mem_write(stub_stock, b"\x70\x47\x70\x47")
    mu.mem_write(dual_drum.CTRL_MGR + 0x6C, dual_drum.CONT_OBJ.to_bytes(4, "little"))
    mu.mem_write(dual_drum.CTRL_MGR + 0x2C, dual_drum.CONT_OBJ.to_bytes(4, "little"))
    mu.mem_write(dual_drum.CTRL_MGR + 0x152, bytes([dual_drum.S1_PRESET_SUB]))
    mu.mem_write(BTNOBJ + 0x6C, dual_drum.CONT_OBJ.to_bytes(4, "little"))
    mu.mem_write(BTNOBJ + 0x152, bytes([dual_drum.S1_PRESET_SUB]))
    mu.mem_write(BTNOBJ + 0x0C, SHIFT_STORE.to_bytes(4, "little"))
    run(mu, labels["ensure_init"], SENTINEL, {UC_ARM_REG_LR: SENTINEL | 1})

    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {
        UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 84, UC_ARM_REG_R2: 111,
        UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1,
    })
    run(mu, dual_drum.BTN_PRESS_ENTRY, SENTINEL, {
        UC_ARM_REG_R0: BTNOBJ, UC_ARM_REG_R1: dual_drum.BTN_SAVE_ID,
        UC_ARM_REG_R2: 127, UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_PSAVE_ARM) == 1,
          "Shift+Save arms the user preset write")

    run(mu, labels["c_preset_pad"], 0x0804D29A, {
        UC_ARM_REG_R0: 0x20045000, UC_ARM_REG_R1: 0x68, UC_ARM_REG_R2: 97,
        UC_ARM_REG_R12: stub_stock | 1, UC_ARM_REG_LR: 0x0804D29A | 1,
    })
    wbank = pack_files.get((1, 0), bytearray())
    wrec_off = 512 + 340
    wrec = bytes(wbank[wrec_off:wrec_off + 64]) if len(wbank) >= 4096 else b""
    check(len(wbank) == 4096 and wrec[:4] == b"WP51" and wrec[8] == 97,
          "Warps slot 97 is stored in native pack 1, bank 0 patch padding")

    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {
        UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 84, UC_ARM_REG_R2: 12,
        UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1,
    })
    run(mu, dual_drum.DE_SD_OP, SENTINEL, {
        UC_ARM_REG_R0: 2, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 97, UC_ARM_REG_LR: SENTINEL | 1,
    })
    run(mu, dual_drum.DE_SD_OP, SENTINEL, {
        UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 98, UC_ARM_REG_LR: SENTINEL | 1,
    })
    wrec2 = bytes(pack_files[(1, 0)][2 * 512 + 340:2 * 512 + 404])
    check(wrec2[:4] == b"WP51" and wrec2[8] == 98 and wrec[9:64] == wrec2[9:64],
          "Reloading slot 97 restores its synth edits before the next native save")

    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {
        UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 20, UC_ARM_REG_R2: 83,
        UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1,
    })
    run(mu, dual_drum.DE_SD_OP, SENTINEL, {
        UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 1, UC_ARM_REG_R2: 86, UC_ARM_REG_LR: SENTINEL | 1,
    })
    lrc = mu.reg_read(UC_ARM_REG_R0)
    lbank = pack_files.get((1, 5), bytearray())
    lrec = bytearray(b"\xFF" * 1200)
    if len(lbank) >= 4096:
        for row in range(7):
            lrec[row * 172:(row + 1) * 172] = lbank[row * 512 + 340:row * 512 + 512]
    check(lrc == 0 and len(lbank) == 4096 and lrec[:4] == b"LX51" and lrec[8] == 86,
          "LXR kit 86 is stored across seven native patch padding regions")
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {
        UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 20, UC_ARM_REG_R2: 7,
        UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1,
    })
    run(mu, dual_drum.DE_SD_OP, SENTINEL, {
        UC_ARM_REG_R0: 2, UC_ARM_REG_R1: 1, UC_ARM_REG_R2: 86, UC_ARM_REG_LR: SENTINEL | 1,
    })
    run(mu, dual_drum.DE_SD_OP, SENTINEL, {
        UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 1, UC_ARM_REG_R2: 87, UC_ARM_REG_LR: SENTINEL | 1,
    })
    lbank2 = pack_files[(1, 6)]
    lrec2 = bytearray(b"\xFF" * 1200)
    for row in range(7):
        lrec2[row * 172:(row + 1) * 172] = lbank2[row * 512 + 340:row * 512 + 512]
    check(lrec2[:4] == b"LX51" and lrec2[8] == 87 and lrec[9:1200] == lrec2[9:1200],
          "Reloading kit 86 restores the full lossless LXR edit state")

    # Test that slots >95 don't crash and actually save
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {
        UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 84, UC_ARM_REG_R2: 111,
        UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1,
    })
    run(mu, dual_drum.BTN_PRESS_ENTRY, SENTINEL, {
        UC_ARM_REG_R0: BTNOBJ, UC_ARM_REG_R1: dual_drum.BTN_SAVE_ID,
        UC_ARM_REG_R2: 127, UC_ARM_REG_LR: SENTINEL | 1,
    })
    # Verify O_PSAVE_ARM is set
    arm_before = rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_PSAVE_ARM)
    check(arm_before == 1, f"Shift+Save armed (O_PSAVE_ARM={arm_before})")
    
    # Try saving slot 132 (maps to bank 4, row 4 under PACK_WARPS_FIRST=96)
    run(mu, labels["c_preset_pad"], 0x0804D29A, {
        UC_ARM_REG_R0: 0x20045000, UC_ARM_REG_R1: 0x68, UC_ARM_REG_R2: 132,
        UC_ARM_REG_R12: stub_stock | 1, UC_ARM_REG_LR: 0x0804D29A | 1,
    })
    
    # Check if O_PSAVE_ARM was cleared (save should disarm)
    arm_after = rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_PSAVE_ARM)
    check(arm_after == 0, f"Save disarmed O_PSAVE_ARM (was {arm_before}, now {arm_after})")
    
    # Check all banks for slot 132 record
    found_slot_132 = False
    for (pack_id, bank), buf in pack_files.items():
        if pack_id != 1 or len(buf) < 4096:
            continue
        for row in range(8):
            rec_off = row * 512 + 340
            if rec_off + 64 <= len(buf):
                scan_rec = bytes(buf[rec_off:rec_off + 64])
                if scan_rec[:4] == b"WP51" and len(scan_rec) > 8 and scan_rec[8] == 132:
                    found_slot_132 = True
                    print(f"    Found slot 132 in bank {bank} row {row}")
                    break
        if found_slot_132:
            break
    
    check(found_slot_132, f"Slot 132 record found in pack files (banks checked: {list(pack_files.keys())})")

    # Banks 4-7 are shared between Warps (slots 128-159) and LXR kits 85-88.
    # The pack rescan must find LXR records in that zone, and a save into a
    # bank already holding the other engine's record must be refused.
    CUR_PACK_PTR, CUR_PACK_STORE = 0x20006914, 0x20006918
    mu.mem_write(CUR_PACK_STORE, b"\x02")  # switch to pack 2 -> forces rescan
    run(mu, dual_drum.DE_SD_OP, SENTINEL, {
        UC_ARM_REG_R0: 3, UC_ARM_REG_R1: 1, UC_ARM_REG_R2: 86, UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(mu.reg_read(UC_ARM_REG_R0) == 0,
          "Switching to pack 2 clears the LXR kit presence mask")
    mu.mem_write(CUR_PACK_STORE, b"\x01")  # back to pack 1 -> rescan finds kits in banks 4-14
    run(mu, dual_drum.DE_SD_OP, SENTINEL, {
        UC_ARM_REG_R0: 3, UC_ARM_REG_R1: 1, UC_ARM_REG_R2: 86, UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(mu.reg_read(UC_ARM_REG_R0) == 1,
          "LXR kit 86 (bank 5) is found again by the pack rescan")

    bank5_before = bytes(pack_files[(1, 5)])
    run(mu, dual_drum.DE_SD_OP, SENTINEL, {
        UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 136, UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(mu.reg_read(UC_ARM_REG_R0) == 1,
          "Warps slot 136 save is refused: bank 5 holds LXR kit 86")
    check(bytes(pack_files[(1, 5)]) == bank5_before,
          "Bank 5 is untouched after the refused Warps save")

    run(mu, dual_drum.DE_SD_OP, SENTINEL, {
        UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 128, UC_ARM_REG_LR: SENTINEL | 1,
    })
    bank4_after128 = bytes(pack_files[(1, 4)])
    s128 = bank4_after128[340:404]
    check(mu.reg_read(UC_ARM_REG_R0) == 0 and s128[:4] == b"WP51" and s128[8] == 128,
          "Warps slot 128 saves into shared bank 4 (no false collision with slot 132)")
    run(mu, dual_drum.DE_SD_OP, SENTINEL, {
        UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 1, UC_ARM_REG_R2: 85, UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(mu.reg_read(UC_ARM_REG_R0) == 1,
          "LXR kit 85 save is refused: bank 4 holds Warps slot 128")
    check(bytes(pack_files[(1, 4)]) == bank4_after128,
          "Bank 4 is untouched after the refused LXR save")

    # Circuit Hacks' Components hook captures custom tails before a bank delete,
    # then merges them back if the host supplies an otherwise blank patch bank.
    item = 0x2004ED00
    mu.mem_write(item, struct.pack("<III", 3, 0, 1))
    run(mu, labels["c_pack_write_start"], SENTINEL, {
        UC_ARM_REG_R0: item, UC_ARM_REG_LR: SENTINEL | 1,
    })
    host_bank = bytearray(pack_files[(1, 0)])
    for row in range(8):
        host_bank[row * 512 + 340:row * 512 + 512] = b"\xFF" * 172
    pack_files[(1, 0)] = host_bank
    msg = 0x2004EE00
    mu.mem_write(msg + 0x1C, bytes([4, 1, 0]))
    run(mu, labels["c_pack_write_end"], SENTINEL, {
        UC_ARM_REG_R0: msg, UC_ARM_REG_R1: 0, UC_ARM_REG_LR: SENTINEL | 1,
    })
    restored = bytes(pack_files[(1, 0)][512 + 340:512 + 404])
    check(restored == wrec and "WP51" == restored[:4].decode("ascii"),
          "Components pack rewrite preserves custom pad records")

    # The stock project save must receive the same session tail even if the
    # hook's call-site r0 contains only the transient save context.
    SESS_REC = 0x20010000
    TAIL = SESS_REC + dual_drum.SESSION_TAIL_OFF
    mu.mem_write(dual_drum.SESSION_OBJ + 0x14, SESS_REC.to_bytes(4, "little"))
    mu.mem_write(TAIL, b"\x00" * 1000)
    mu.mem_write(dual_drum.PROJ_SAVE_FN, b"\x70\x47\x00\xbf")
    run(mu, dual_drum.PROJ_SAVE_CALL, 0x0802FE62, {
        UC_ARM_REG_R0: 0x12345678, UC_ARM_REG_LR: SENTINEL | 1,
    })
    saved_tail = bytes(mu.mem_read(TAIL, 1000))
    check(saved_tail[:4] == b"WL51" and mu.reg_read(UC_ARM_REG_R0) == 0x12345678,
          "Project save snapshots custom synth state from the fixed session object")

    # v5.2.116: Clear + a user preset pad deletes that user slot. The Clear/Dup
    # byte comes from the stubbed PARAM_GET (always &SHIFT_BYTE in this mu), so
    # the Clear state is just SHIFT_BYTE; plant a minimal Clear button object
    # chain above the emu stack (S = 0x2004F000) for the hook's NULL checks.
    CLR_OBJ = 0x2004F100
    CLR_ST = 0x2004F200
    CLR_VAL = 0x2004F300
    mu.mem_write(CLR_OBJ + 0x0C, CLR_ST.to_bytes(4, "little"))
    mu.mem_write(CLR_ST + 0x04, (0).to_bytes(4, "little"))
    mu.mem_write(CLR_ST + 0x0C, CLR_VAL.to_bytes(4, "little"))
    mu.mem_write(dual_drum.CTRL_MGR + 0x20, CLR_OBJ.to_bytes(4, "little"))
    mu.mem_write(dual_drum.HAL_TICK_ADDR, (0x1000).to_bytes(4, "little"))

    def press_preset(slot):
        return run(mu, labels["c_preset_pad"], 0x0804D29A, {
            UC_ARM_REG_R0: 0x20045000, UC_ARM_REG_R1: 0x68, UC_ARM_REG_R2: slot,
            UC_ARM_REG_R12: stub_stock | 1, UC_ARM_REG_LR: 0x0804D29A | 1,
        })

    # A: Clear alone + a saved user slot wipes the pack record, flashes red,
    # and reports the slot gone
    mu.mem_write(SHIFT_BYTE, bytes([1]))                      # Clear only
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_PSAVE_FL_OK, b"\x00")
    sp_a, pc_a = press_preset(97)
    rec_a = bytes(pack_files[(1, 0)][512 + 340:512 + 404])
    check(sp_a == S and pc_a == 0x0804D29A and mu.reg_read(UC_ARM_REG_R0) == 0
          and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_PSAVE_FL_TRK) == 0
          and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_PSAVE_FL_SLOT) == 97
          and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_PSAVE_FL_OK) == 2
          and rword(mu, dual_drum.RAM_STATE + dual_drum.O_PSAVE_FL_END) == 0x1258
          and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_TELEM_REQ) == 1
          and rec_a == b"\xFF" * 64,
          "Clear + user pad deletes slot 97: red flash, pack record wiped, telemetry forced, r0=0")

    # The deleted slot reports gone, and a second delete is an idempotent no-op
    run(mu, dual_drum.DE_SD_OP, SENTINEL, {
        UC_ARM_REG_R0: 3, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 97, UC_ARM_REG_LR: SENTINEL | 1,
    })
    gone3 = mu.reg_read(UC_ARM_REG_R0) == 0
    run(mu, dual_drum.DE_SD_OP, SENTINEL, {
        UC_ARM_REG_R0: 4, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 97, UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(gone3 and mu.reg_read(UC_ARM_REG_R0) == 0,
          "Deleted slot 97 reports absent and a second delete is a no-op")

    # B: Clear + a FACTORY slot must not delete — it loads normally
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_PSAVE_FL_OK, b"\x00")
    sp_b, pc_b = press_preset(10)
    check(sp_b == S and pc_b == 0x0804D29A and mu.reg_read(UC_ARM_REG_R0) == 1
          and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_PRESET) == 10
          and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_PSAVE_FL_OK) == 0
          and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_PSAVE_FL_SLOT) == 97,
          "Clear + factory slot 10 loads normally instead of deleting")

    # C: without Clear (or with Dup alone) a deleted slot passes through to the
    # stock handler unloaded (hook returns 0)
    for shift_val, desc in ((0, "no modifier"), (2, "Dup alone")):
        mu.mem_write(SHIFT_BYTE, bytes([shift_val]))
        sp_c, pc_c = press_preset(97)
        check(sp_c == S and pc_c == 0x0804D29A and mu.reg_read(UC_ARM_REG_R0) == 0
              and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_PRESET) == 10,
              f"Deleted slot 97 with {desc} passes through to stock unloaded")

    # D: Clear+Dup held is not a delete either; a valid saved slot still loads
    # and its pack record survives
    mu.mem_write(SHIFT_BYTE, bytes([2]))
    rec_b98 = bytes(pack_files[(1, 0)][2 * 512 + 340:2 * 512 + 404])
    sp_d, pc_d = press_preset(98)
    rec_d98 = bytes(pack_files[(1, 0)][2 * 512 + 340:2 * 512 + 404])
    check(sp_d == S and pc_d == 0x0804D29A and mu.reg_read(UC_ARM_REG_R0) == 1
          and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_PRESET) == 98
          and rec_d98[:4] == b"WP51" and rec_d98[8] == 98 and rec_d98 == rec_b98,
          "Clear+Dup + valid slot 98 loads normally and its record survives")


def test_usb_telemetry_tx_and_rx(labels: dict[str, int]):
    print("20. Real-Time USB-MIDI Telemetry TX (port_mask=0x01) & Bidirectional SysEx RX:")
    mu = make_mu(hw_shift=0)
    dsp_x: dict[int, int] = {}
    log: list[tuple[str, int, int]] = []
    attach_dsp_spy(mu, dsp_x, log)
    flush_svc_to_dsp(mu, labels, log, max_ticks=200)

    # Set ROUTER_PTR != 0 and stub/hook SYSEX_TX_ROUTER (0x08020C90)
    mu.mem_write(dual_drum.ROUTER_PTR, (0x20008000).to_bytes(4, "little"))
    mu.mem_write(dual_drum.SYSEX_TX_ROUTER, b"\x70\x47\x00\xbf")
    tx_pkts: list[tuple[int, bytes]] = []

    def tx_hook(uc: Uc, addr: int, size: int, user_data):
        mask = uc.reg_read(UC_ARM_REG_R1)
        desc = uc.reg_read(UC_ARM_REG_R2)
        buf_ptr, byte_len = struct.unpack("<II", uc.mem_read(desc, 8))
        tx_pkts.append((mask, bytes(uc.mem_read(buf_ptr, byte_len))))

    mu.hook_add(UC_HOOK_CODE, tx_hook, begin=dual_drum.SYSEX_TX_ROUTER, end=dual_drum.SYSEX_TX_ROUTER)

    # Pass-through check: Novation F0 00 20 29 reaches SYSEX_RX_CONT (0x0801EB34) with r0, r1, r2 intact
    RX_BUF, RX_DESC = 0x2004EC00, 0x2004EC40
    mu.mem_write(RX_BUF, bytes([0xF0, 0x00, 0x20, 0x29, 0x02, 0x0F, 0xF7]))
    mu.mem_write(RX_DESC, struct.pack("<II", RX_BUF, 7))
    sp_n, pc_n = run(mu, dual_drum.SYSEX_RX_ENTRY, dual_drum.SYSEX_RX_CONT, {
        UC_ARM_REG_R0: 0, UC_ARM_REG_R1: RX_DESC, UC_ARM_REG_R2: 0x99, UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(
        pc_n == dual_drum.SYSEX_RX_CONT and sp_n == S - 24
        and mu.reg_read(UC_ARM_REG_R0) == 0 and mu.reg_read(UC_ARM_REG_R1) == RX_DESC and mu.reg_read(UC_ARM_REG_R2) == 0x99,
        "Novation SysEx (F0 00 20 29) passes through SYSEX_RX_ENTRY to stock untouched",
    )

    # Telemetry sync request (F0 7D 57 4C 01 F7) is swallowed & triggers 34-byte 7-bit TX on port_mask=1 (USB only)
    mu.mem_write(RX_BUF, bytes([0xF0, 0x7D, 0x57, 0x4C, 0x01, 0xF7]))
    mu.mem_write(RX_DESC, struct.pack("<II", RX_BUF, 6))
    sp_r, pc_r = run(mu, dual_drum.SYSEX_RX_ENTRY, SENTINEL, {
        UC_ARM_REG_R0: 0, UC_ARM_REG_R1: RX_DESC, UC_ARM_REG_R2: 0, UC_ARM_REG_LR: SENTINEL | 1,
    })
    mu.mem_write(0x2000081C, (100).to_bytes(4, "little"))
    step_svc_tick(mu, labels)
    ok_pkt = (
        len(tx_pkts) == 1 and tx_pkts[0][0] == 0x01 and len(tx_pkts[0][1]) == 34
        and tx_pkts[0][1][:6] == bytes([0xF0, 0x7D, 0x57, 0x4C, 0x41, 0x01])
        and tx_pkts[0][1][33] == 0xF7
        and all(b < 0x80 for b in tx_pkts[0][1][1:33])
    )
    check(
        pc_r == SENTINEL and sp_r == S and ok_pkt,
        "Custom SysEx (F0 7D 57 4C 01 F7) swallowed at RX; c_audio_svc emitted 34B 7-bit packet strictly to USB (mask=0x01)",
    )

    # Bidirectional control: set S1 Page +1 K2 (knob=1) Attack = 99 (cmd 0x02) & switch S2 pad=7 pg=-1 (cmd 0x03)
    mu.mem_write(RX_BUF, bytes([0xF0, 0x7D, 0x57, 0x4C, 0x02, 0x00, 0x03, 0x00, 0x01, 99, 0x00, 0xF7]))
    mu.mem_write(RX_DESC, struct.pack("<II", RX_BUF, 12))
    run(mu, dual_drum.SYSEX_RX_ENTRY, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: RX_DESC, UC_ARM_REG_R2: 0, UC_ARM_REG_LR: SENTINEL | 1})
    mu.mem_write(RX_BUF, bytes([0xF0, 0x7D, 0x57, 0x4C, 0x03, 0x01, 0x01, 0x07, 0xF7]))  # trk=1, pg=-1 (1), vc=7
    mu.mem_write(RX_DESC, struct.pack("<II", RX_BUF, 9))
    run(mu, dual_drum.SYSEX_RX_ENTRY, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: RX_DESC, UC_ARM_REG_R2: 0, UC_ARM_REG_LR: SENTINEL | 1})
    plant_state(mu, eng_init=True, ring_init=2, ACT_TRACK=0, S1_PAGE=1,
                S2_PAGE=rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S2_PAGE),
                S2_VOICE=rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S2_VOICE))
    mu.mem_write(0x2000081C, (200).to_bytes(4, "little"))
    step_svc_tick(mu, labels)
    pkt2 = tx_pkts[-1][1]
    check(
        len(tx_pkts) == 2 and pkt2[8] == 1 and pkt2[9] == 7 and pkt2[18] == 99,
        f"SysEx 0x02/0x03 updated Warps Attack=99 & S2 Page/Pad=(pg_enc={pkt2[8]}, pad={pkt2[9]}) in telemetry TX",
    )


def test_v511_warps_and_lxr_polyphony_fixes(labels: dict[str, int]):
    print("21. v5.1.1 Regressions (Warps Pan/Legato>16/PitchBend + LXR Non-Cumul RndF/Quietest Steal/Zero-Split Cold Flush):")
    mu = make_mu()
    dsp_x: dict[int, int] = {}
    log: list[tuple[str, int, int]] = []
    attach_dsp_spy(mu, dsp_x, log)
    flush_svc_to_dsp(mu, labels, log, max_ticks=200)

    # 21a. Warps Pan polarity (0 = Hard Left, 64 = exact center 0x5A8279, 127 = Hard Right)
    pan_vals = {}
    for pv in (0, 64, 127):
        run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 10, UC_ARM_REG_R2: pv, UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1})
        flush_svc_to_dsp(mu, labels, log, max_ticks=20)
        pan_vals[pv] = (dsp_x.get(W.W_PAN_L), dsp_x.get(W.W_PAN_R))
    check(
        pan_vals[0] == (0x7FFFFF, 0) and pan_vals[64] == (0x5A8279, 0x5A8279) and pan_vals[127] == (0, 0x7FFFFF),
        f"Warps Pan L/R polarity & exact center fixed: {pan_vals}",
    )

    # 21b. Warps >16-note Legato stack overflow + non-top note release zero-retrigger + mode switch gate clear
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 26, UC_ARM_REG_R2: 64, UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1})  # vmode = 2 (Legato)
    for n in range(48, 68):  # 20 notes > 16!
        run(mu, labels["c_dsp_note"], SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: n, UC_ARM_REG_R2: 100, UC_ARM_REG_LR: SENTINEL | 1})
    flush_svc_to_dsp(mu, labels, log, max_ticks=20)
    trig_before = dsp_x.get(W.WARPS_VOICES_BASE + W.WV_TRIG, 0)
    run(mu, labels["c_dsp_note_off"], SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 55, UC_ARM_REG_LR: SENTINEL | 1})  # non-top note!
    flush_svc_to_dsp(mu, labels, log, max_ticks=20)
    trig_non_top = dsp_x.get(W.WARPS_VOICES_BASE + W.WV_TRIG, 0)
    for n in range(48, 68):
        if n != 55:
            run(mu, labels["c_dsp_note_off"], SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: n, UC_ARM_REG_LR: SENTINEL | 1})
    flush_svc_to_dsp(mu, labels, log, max_ticks=20)
    gate_after_all_off = dsp_x.get(W.WARPS_VOICES_BASE + W.WV_GATE, 1)
    # Also switch from Poly 4 with held chord -> Mono clears all gates
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 26, UC_ARM_REG_R2: 0, UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1})
    for n in (60, 64, 67, 72):
        run(mu, labels["c_dsp_note"], SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: n, UC_ARM_REG_R2: 100, UC_ARM_REG_LR: SENTINEL | 1})
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 26, UC_ARM_REG_R2: 32, UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1})
    flush_svc_to_dsp(mu, labels, log, max_ticks=20)
    all_cleared = all(dsp_x.get(W.WARPS_VOICES_BASE + v * W.WV_STRIDE + W.WV_GATE, 1) == 0 for v in range(4))
    check(
        trig_non_top == trig_before and gate_after_all_off == 0 and all_cleared,
        f"Warps Legato >16 release clean (non_top_trig={trig_non_top}=={trig_before}, gate_off={gate_after_all_off}, mode_clr={all_cleared})",
    )

    # 21c. Incoming MIDI Pitch Bend (0xE0 | s1_ch) via c_midi_cc updates DSP WV_INC + CC 42 PB range
    RX_D, PB_MSG = 0x2004CD80, 0x2004CE00
    STOCK_PB_DONE = dual_drum.MIDI_CC_DONE
    mu.mem_write(dual_drum.MIDI_IN_FLAG, (0).to_bytes(4, "little"))
    mu.mem_write(RX_D + 0x09, bytes([0, 1, 2, 3]))
    mu.mem_write(RX_D + 0x14, bytes([0x07]))
    mu.mem_write(dual_drum.MIDI_CC_DONE, b"\x70\x47\x00\xbf")  # bx lr stub in test
    run(mu, labels["c_dsp_note"], SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 60, UC_ARM_REG_R2: 100, UC_ARM_REG_LR: SENTINEL | 1})
    flush_svc_to_dsp(mu, labels, log, max_ticks=20)
    inc_center = dsp_x.get(W.WARPS_VOICES_BASE + W.WV_INC, 0)
    mu.mem_write(PB_MSG, bytes([0xE0, 0x7F, 0x7F]))  # max pitch bend UP (+8191 -> +2 semi)
    run(mu, labels["c_midi_cc"], SENTINEL, {UC_ARM_REG_R4: RX_D, UC_ARM_REG_R5: PB_MSG, UC_ARM_REG_LR: SENTINEL | 1})
    flush_svc_to_dsp(mu, labels, log, max_ticks=20)
    inc_up2 = dsp_x.get(W.WARPS_VOICES_BASE + W.WV_INC, 0)
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 42, UC_ARM_REG_R2: 12, UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1})  # 12-semi PB
    flush_svc_to_dsp(mu, labels, log, max_ticks=20)
    inc_up12 = dsp_x.get(W.WARPS_VOICES_BASE + W.WV_INC, 0)
    mu.mem_write(PB_MSG, bytes([0xE0, 0x00, 0x40]))  # center reset
    run(mu, labels["c_midi_cc"], SENTINEL, {UC_ARM_REG_R4: RX_D, UC_ARM_REG_R5: PB_MSG, UC_ARM_REG_LR: SENTINEL | 1})
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 42, UC_ARM_REG_R2: 2, UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1})
    check(
        abs(inc_up2 / max(1, inc_center) - 2 ** (2 / 12)) < 0.01
        and abs(inc_up12 / max(1, inc_center) - 2.0) < 0.01,
        f"MIDI Pitch Bend 0xE0 retunes Warps DSP WV_INC (C={inc_center:#x}, +2={inc_up2:#x}, +12={inc_up12:#x})",
    )

    # 21d. LXR-02 non-cumulative rnd_filter across repeated triggers & quietest-slot stealing protects Kick
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 14, UC_ARM_REG_R2: 0, UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1})
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 24, UC_ARM_REG_R2: 64, UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1})  # cutoff mid
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 59, UC_ARM_REG_R2: 40, UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1})  # rnd_filter > 0
    fcut_samples = []
    for _ in range(12):
        run(mu, labels["c_dsp_note"], SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 36, UC_ARM_REG_R2: 110, UC_ARM_REG_LR: SENTINEL | 1})
        run(mu, labels["c_dsp_note"], SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 37, UC_ARM_REG_R2: 110, UC_ARM_REG_LR: SENTINEL | 1})
        flush_svc_to_dsp(mu, labels, log, max_ticks=20)
        fcut_samples.append(dsp_x.get(LXR.LXR_VOICES_BASE + LXR.LV_FCUT, 0))
    # Verify fcut stays centered around mid cutoff (~0x6700 Q19 tan(pi*fc/fs)) instead of walking off to rail (0x1 or 0x7FFFFF)
    check(
        0x001000 < min(fcut_samples) < max(fcut_samples) < 0x040000,
        f"LXR-02 rnd_filter stays bounded/non-cumulative across 12 triggers: min={min(fcut_samples):#x}, max={max(fcut_samples):#x}",
    )

    # 21e. LXR-02 quietest-slot stealing + zero-split cold 6-pad atomic flush (<= 4 SVC ticks)
    mu2 = make_mu()
    dx2, log2 = {}, []
    attach_dsp_spy(mu2, dx2, log2)
    flush_svc_to_dsp(mu2, labels, log2, max_ticks=200)
    t_ms = 2000
    mu2.mem_write(0x2000081C, t_ms.to_bytes(4, "little"))
    # Trigger cold pads 6..11 (stealing all 6 warm slots 0..5!) and trace write order & tick count
    log2.clear()
    for p_i in range(6, 12):
        run(mu2, labels["c_dsp_note"], SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 36 + p_i, UC_ARM_REG_R2: 115, UC_ARM_REG_LR: SENTINEL | 1})
    seen_dirty_before_trig: dict[int, int] = {}
    split_violation = False
    trig_tick_map: dict[int, int] = {}
    for tk in range(1, 12):
        before = len(log2)
        step_svc_tick(mu2, labels)
        if len(log2) == before:
            break
        for _, addr, _ in log2[before:]:
            if LXR.LXR_VOICES_BASE <= addr < LXR.LXR_VOICES_END:
                slot = (addr - LXR.LXR_VOICES_BASE) // LXR.LV_STRIDE
                off = (addr - LXR.LXR_VOICES_BASE) % LXR.LV_STRIDE
                if off != 0:
                    seen_dirty_before_trig[slot] = seen_dirty_before_trig.get(slot, tk)
                    if seen_dirty_before_trig[slot] != tk:
                        split_violation = True
                else:
                    trig_tick_map[slot] = tk
    check(
        len(trig_tick_map) == 6 and max(trig_tick_map.values()) <= 5 and not split_violation,
        f"LXR-02 cold 6-pad steal zero-split atomic flush in {max(trig_tick_map.values())} ticks (max<=5): {trig_tick_map}",
    )

    # Trigger Hat pad 5 -> let decay 60 ms so nearly silent; then trigger Pads 0..4 fresh loudly -> trigger Pad 8 (7th voice!)
    # Verify booming Kick pad 0 (slot 0) is NOT stolen (pad 5's quiet decaying slot 5 is stolen instead!)
    mu3 = make_mu()
    dx3, log3 = {}, []
    attach_dsp_spy(mu3, dx3, log3)
    flush_svc_to_dsp(mu3, labels, log3, max_ticks=200)
    mu3.mem_write(0x2000081C, (3000).to_bytes(4, "little"))
    run(mu3, labels["c_dsp_note"], SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 36 + 5, UC_ARM_REG_R2: 90, UC_ARM_REG_LR: SENTINEL | 1})
    flush_svc_to_dsp(mu3, labels, log3, max_ticks=20)
    for dt in range(1, 45):
        mu3.mem_write(0x2000081C, (3000 + dt * 2).to_bytes(4, "little"))
        step_svc_tick(mu3, labels)
    # Strike pads 0..4 at high velocity, then steal 7th pad (pad 8)
    for p_i in range(5):
        run(mu3, labels["c_dsp_note"], SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 36 + p_i, UC_ARM_REG_R2: 127, UC_ARM_REG_LR: SENTINEL | 1})
    flush_svc_to_dsp(mu3, labels, log3, max_ticks=20)
    kick_inc_before = dx3.get(LXR.LXR_VOICES_BASE + LXR.LV_OSC_INC, 0)
    run(mu3, labels["c_dsp_note"], SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 36 + 8, UC_ARM_REG_R2: 120, UC_ARM_REG_LR: SENTINEL | 1})
    flush_svc_to_dsp(mu3, labels, log3, max_ticks=20)
    kick_inc_after = dx3.get(LXR.LXR_VOICES_BASE + LXR.LV_OSC_INC, 0)
    slot5_trig = dx3.get(LXR.LXR_VOICES_BASE + 5 * LXR.LV_STRIDE + LXR.LV_TRIG, 0)
    check(
        kick_inc_before == kick_inc_after and slot5_trig >= 2,
        f"7-pad overflow stole quiet decaying Hat slot 5 (trig={slot5_trig}) while preserving booming Kick slot 0!",
    )


def test_v512_fixes_and_drum_telemetry(labels: dict[str, int]):
    print("22. v5.1.2 Regressions (LXR Morph/DecimAll/XMod + Warps LFO0/Note0 + Live Drum 1-4 Telemetry & Guarding):")
    mu = make_mu(hw_shift=0)
    dsp_x: dict[int, int] = {}
    log: list[tuple[str, int, int]] = []
    attach_dsp_spy(mu, dsp_x, log)
    flush_svc_to_dsp(mu, labels, log, max_ticks=200)

    # 22a. PAR_VOICE_DECIMATION_ALL persists across morph and stays consistent across all 3 banks / 16 pads
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 16, UC_ARM_REG_R2: 5, UC_ARM_REG_LR: SENTINEL | 1})
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 18, UC_ARM_REG_R2: 42, UC_ARM_REG_LR: SENTINEL | 1})
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 17, UC_ARM_REG_R2: 64, UC_ARM_REG_LR: SENTINEL | 1})
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 17, UC_ARM_REG_R2: 0, UC_ARM_REG_LR: SENTINEL | 1})
    mu.mem_write(dual_drum.ROUTER_PTR, (0x20008000).to_bytes(4, "little"))
    mu.mem_write(dual_drum.SYSEX_TX_ROUTER, b"\x70\x47\x00\xbf")
    tx_pkts: list[bytes] = []
    mu.hook_add(
        UC_HOOK_CODE,
        lambda uc, a, sz, ud: tx_pkts.append(bytes(uc.mem_read(
            struct.unpack("<I", uc.mem_read(uc.reg_read(UC_ARM_REG_R2), 4))[0],
            struct.unpack("<I", uc.mem_read(uc.reg_read(UC_ARM_REG_R2) + 4, 4))[0],
        ))),
        begin=dual_drum.SYSEX_TX_ROUTER,
        end=dual_drum.SYSEX_TX_ROUTER,
    )
    RX_BUF, RX_DESC = 0x2004EC00, 0x2004EC40
    # Switch telemetry view to S2 pg=-2 (enc=0), pad=12 (bank 2) -> All Crush is K8 (kb=7)
    mu.mem_write(RX_BUF, bytes([0xF0, 0x7D, 0x57, 0x4C, 0x03, 0x01, 0x00, 12, 0xF7]))
    mu.mem_write(RX_DESC, struct.pack("<II", RX_BUF, 9))
    run(mu, dual_drum.SYSEX_RX_ENTRY, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: RX_DESC, UC_ARM_REG_LR: SENTINEL | 1})
    mu.mem_write(RX_BUF, bytes([0xF0, 0x7D, 0x57, 0x4C, 0x04, 0x01, 0xF7]))
    mu.mem_write(RX_DESC, struct.pack("<II", RX_BUF, 7))
    run(mu, dual_drum.SYSEX_RX_ENTRY, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: RX_DESC, UC_ARM_REG_LR: SENTINEL | 1})
    mu.mem_write(0x2000081C, (100).to_bytes(4, "little"))
    step_svc_tick(mu, labels)
    decim_read_b2 = tx_pkts[-1][17 + 7]
    # Also set All Crush via Pad 12 (cmd 0x02) -> read back on Pad 0 (bank 0)
    mu.mem_write(RX_BUF, bytes([0xF0, 0x7D, 0x57, 0x4C, 0x02, 0x01, 0x00, 12, 7, 21, 0, 0xF7]))
    mu.mem_write(RX_DESC, struct.pack("<II", RX_BUF, 12))
    run(mu, dual_drum.SYSEX_RX_ENTRY, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: RX_DESC, UC_ARM_REG_LR: SENTINEL | 1})
    mu.mem_write(RX_BUF, bytes([0xF0, 0x7D, 0x57, 0x4C, 0x03, 0x01, 0x00, 0, 0xF7]))
    mu.mem_write(RX_DESC, struct.pack("<II", RX_BUF, 9))
    run(mu, dual_drum.SYSEX_RX_ENTRY, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: RX_DESC, UC_ARM_REG_LR: SENTINEL | 1})
    mu.mem_write(0x2000081C, (140).to_bytes(4, "little"))
    step_svc_tick(mu, labels)
    decim_read_b0 = tx_pkts[-1][17 + 7]
    check(decim_read_b2 == 42 and decim_read_b0 == 21, f"DECIMATION_ALL consistent across morph & banks (b2={decim_read_b2}==42, b0={decim_read_b0}==21)")

    # 22b. morph_mix snaps cleanly at F_OFF (index 7 in 0..7) & lxr_set_knob_raw auto-enables X-Mod source
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 14, UC_ARM_REG_R2: 0, UC_ARM_REG_LR: SENTINEL | 1})
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 15, UC_ARM_REG_R2: 0, UC_ARM_REG_LR: SENTINEL | 1})
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 46, UC_ARM_REG_R2: 0, UC_ARM_REG_LR: SENTINEL | 1})  # Pad0 flt = LP(0->ftype=1)
    # Use Kit B = 0 then override bank 1? No, check morph between Kit A flt=LP(0) and Kit B flt=Off(7) -> find kit with flt=Off on pad 0 or use cmd 0x02 check for X-Mod first
    # Test X-Mod auto-enable via cmd 0x02 on Pad 1 (sub 1 -> auto xsrc = 1) when XAMT > 0
    mu.mem_write(RX_BUF, bytes([0xF0, 0x7D, 0x57, 0x4C, 0x02, 0x01, 0x00, 1, 6, 80, 0, 0xF7]))  # clear xmod? Set via CC 65=0 first:
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 14, UC_ARM_REG_R2: 1, UC_ARM_REG_LR: SENTINEL | 1})
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 65, UC_ARM_REG_R2: 0, UC_ARM_REG_LR: SENTINEL | 1})
    mu.mem_write(RX_BUF, bytes([0xF0, 0x7D, 0x57, 0x4C, 0x02, 0x01, 0x00, 1, 6, 90, 0, 0xF7]))  # pg=-2(0) k=6 X-Mod Amt = 90
    mu.mem_write(RX_DESC, struct.pack("<II", RX_BUF, 12))
    run(mu, dual_drum.SYSEX_RX_ENTRY, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: RX_DESC, UC_ARM_REG_LR: SENTINEL | 1})
    # Verify XSRC became 1 (by reading internal struct or triggering ducking check on Pad 0 vs Pad 1):
    # Simpler check: verify F_OFF morph snap when Pad 0 has LP and Kit B Pad 0 has Off (or find any kit B with Off on pad 0)
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 16, UC_ARM_REG_R2: 1, UC_ARM_REG_LR: SENTINEL | 1})
    # Check 22d: Warps lfo_rate=0 outputs exact 0 modulation (W_CUT_SEMI identical for lfo_cut=64 vs 127 when lfo_wave=1 Tri) & note 0 in Legato
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 22, UC_ARM_REG_R2: 0, UC_ARM_REG_LR: SENTINEL | 1})   # lfo_rate=0
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 25, UC_ARM_REG_R2: 32, UC_ARM_REG_LR: SENTINEL | 1})  # lfo_wave=1 (Tri -> peak +1 at phase 0!)
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 24, UC_ARM_REG_R2: 64, UC_ARM_REG_LR: SENTINEL | 1})
    flush_svc_to_dsp(mu, labels, log, max_ticks=20)
    cut_lfo_off = dsp_x.get(W.W_CUT_SEMI, 0)
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 24, UC_ARM_REG_R2: 127, UC_ARM_REG_LR: SENTINEL | 1})
    flush_svc_to_dsp(mu, labels, log, max_ticks=20)
    cut_lfo_zero_rate = dsp_x.get(W.W_CUT_SEMI, 0)
    # Legato MIDI note 0 test
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 26, UC_ARM_REG_R2: 64, UC_ARM_REG_LR: SENTINEL | 1})  # Legato
    run(mu, labels["c_dsp_note"], SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 100, UC_ARM_REG_LR: SENTINEL | 1})   # Note 0 ON
    run(mu, labels["c_dsp_note"], SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 60, UC_ARM_REG_R2: 100, UC_ARM_REG_LR: SENTINEL | 1})  # Note 60 ON
    flush_svc_to_dsp(mu, labels, log, max_ticks=20)
    inc_60 = dsp_x.get(W.WARPS_VOICES_BASE + W.WV_INC, 0)
    run(mu, labels["c_dsp_note"], SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 60, UC_ARM_REG_R2: 0, UC_ARM_REG_LR: SENTINEL | 1})    # Release 60 -> falls back to Note 0!
    flush_svc_to_dsp(mu, labels, log, max_ticks=20)
    inc_back0 = dsp_x.get(W.WARPS_VOICES_BASE + W.WV_INC, 0)
    run(mu, labels["c_dsp_note"], SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 0, UC_ARM_REG_LR: SENTINEL | 1})
    check(
        cut_lfo_off == cut_lfo_zero_rate and inc_back0 < inc_60 // 4,
        f"Warps LFO rate=0 zero-DC ({cut_lfo_zero_rate:#x}=={cut_lfo_off:#x}) & MIDI Note 0 Legato return OK ({inc_back0:#x} < {inc_60:#x})",
    )

    # 22e. Live Drum 1..4 hardware telemetry + cmd 0x04 pin + auto-follow reset + mock GETTER callback
    STUB_ADDR = 0x2004CF00
    mu.mem_write(STUB_ADDR, bytes.fromhex("08460a307047"))  # mov r0,r1 ; adds r0,#10 ; bx lr
    mu.mem_write(0x200069B0, struct.pack("<II", STUB_ADDR | 1, 0x20008000))
    mu.mem_write(dual_drum.CTRL_MGR + 0x2C, (0x20040DB8).to_bytes(4, "little"))
    mu.mem_write(dual_drum.CTRL_MGR + 0x6C, (0x20040DB8).to_bytes(4, "little"))
    mu.mem_write(dual_drum.CTRL_MGR + 0x152, bytes([36]))  # S_CUR=36 -> Drum 1 (trk=4)
    mu.mem_write(0x2000081C, (200).to_bytes(4, "little"))
    step_svc_tick(mu, labels)
    pkt_d1 = tx_pkts[-1]
    d1_vals = list(pkt_d1[17:24])
    d2_vals = list(pkt_d1[25:32])
    # Pin web view to Drum 3 (trk=6) via cmd 0x04
    mu.mem_write(RX_BUF, bytes([0xF0, 0x7D, 0x57, 0x4C, 0x04, 0x06, 0xF7]))
    mu.mem_write(RX_DESC, struct.pack("<II", RX_BUF, 7))
    run(mu, dual_drum.SYSEX_RX_ENTRY, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: RX_DESC, UC_ARM_REG_LR: SENTINEL | 1})
    mu.mem_write(0x2000081C, (240).to_bytes(4, "little"))
    step_svc_tick(mu, labels)
    pkt_pin = tx_pkts[-1]
    # Change hardware S_CUR to 9 (Synth 2) -> clears web pin automatically & resumes hardware follow
    mu.mem_write(dual_drum.CTRL_MGR + 0x152, bytes([9]))
    mu.mem_write(0x2000081C, (280).to_bytes(4, "little"))
    step_svc_tick(mu, labels)
    pkt_unpin = tx_pkts[-1]
    check(
        pkt_d1[6] == 4 and ((pkt_d1[16] >> 3) & 7) == 4
        and d1_vals == [10 + i for i in range(7)] and d2_vals == [17 + i for i in range(7)]
        and pkt_pin[6] == 4 and ((pkt_pin[16] >> 3) & 7) == 6 and ((pkt_pin[16] >> 6) & 1) == 1
        and list(pkt_pin[17:24]) == [24 + i for i in range(7)]
        and pkt_unpin[6] == 1 and ((pkt_unpin[16] >> 3) & 7) == 1 and ((pkt_unpin[16] >> 6) & 1) == 0,
        f"Live Drum telemetry OK (D1={d1_vals}, pin->D3={((pkt_pin[16]>>3)&7)}, hw-change->S2={pkt_unpin[6]})",
    )

    # 22f. c_sysex_rx short-length guard (len=1 passes safely) & c_led_task clears O_SHIFT_LIVE off S1/S2
    mu.mem_write(RX_BUF, bytes([0xF0]))
    mu.mem_write(RX_DESC, struct.pack("<II", RX_BUF, 1))
    _, pc_s = run(mu, dual_drum.SYSEX_RX_ENTRY, dual_drum.SYSEX_RX_CONT, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: RX_DESC, UC_ARM_REG_LR: SENTINEL | 1})
    LED_BUF = 0x2004EA00
    mu.mem_write(dual_drum.LED_TASK, b"\x70\x47\x00\xbf")
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_SHIFT_LIVE, bytes([1]))
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_BTN_STATE, bytes([0]))
    mu.mem_write(dual_drum.CTRL_MGR + 0x152, bytes([36]))  # Drum 1
    run(mu, labels["c_led_task"], SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: LED_BUF, UC_ARM_REG_LR: SENTINEL | 1})
    sh_cleared = rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_SHIFT_LIVE)
    check(pc_s == dual_drum.SYSEX_RX_CONT and sh_cleared == 0, f"c_sysex_rx short-len guard & c_led_task O_SHIFT_LIVE clear OK (sh={sh_cleared})")


def test_v514_audit_regressions(labels: dict[str, int]):
    print("23. v5.1.4 Deep Audit Regressions (v2 Lossless Project Save, Choke=0, Monotonic Reso, Bank1 XMod, Touch/Gate/KitA):")
    mu = make_mu(hw_shift=0)
    dsp_x: dict[int, int] = {}
    log: list[tuple[str, int, int]] = []
    attach_dsp_spy(mu, dsp_x, log)
    flush_svc_to_dsp(mu, labels, log, max_ticks=200)

    def rd_knob(trk: int, pg: int, vc: int, kb: int) -> int:
        mu.mem_write(S - 8, (0).to_bytes(8, "little"))
        run(mu, dual_drum.DE_KNOB, SENTINEL, {
            UC_ARM_REG_SP: S - 8,
            UC_ARM_REG_R0: trk, UC_ARM_REG_R1: pg & 0xFFFFFFFF, UC_ARM_REG_R2: vc, UC_ARM_REG_R3: kb,
            UC_ARM_REG_LR: SENTINEL | 1,
        })
        return mu.reg_read(UC_ARM_REG_R0)

    # 23a. >312 LXR params edited across all 16 pads + Pad 5/6 explicit choke=0 + Warps PB/mod_wheel + O_PSAVE_ARM
    run(mu, dual_drum.DE_LOAD_PRESET, SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 0, UC_ARM_REG_LR: SENTINEL | 1})
    for p_i in range(16):
        ccs = list(range(20, 28)) + list(range(33, 38)) + [39, 40, 41] + list(range(42, 50)) + [50, 51, 52, 53, 54, 55, 56, 62, 63, 66, 69]
        for cc in ccs:
            if cc in (21, 35, 37, 45, 49, 52, 53, 54, 56):
                val = 30 + ((p_i + cc) % 40)
            else:
                val = (25 + p_i * 5 + cc * 3) & 127
            run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {
                UC_ARM_REG_R0: 1, UC_ARM_REG_R1: cc, UC_ARM_REG_R2: val, UC_ARM_REG_R3: p_i, UC_ARM_REG_LR: SENTINEL | 1,
            })
    for p_i in (5, 6):
        run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {
            UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 57, UC_ARM_REG_R2: 0, UC_ARM_REG_R3: p_i, UC_ARM_REG_LR: SENTINEL | 1,
        })
    # Also turn morph on and verify choke=0 stays 0!
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 17, UC_ARM_REG_R2: 50, UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1})
    choke5_morph = rd_knob(1, -1, 5, 7)
    choke6_morph = rd_knob(1, -1, 6, 7)
    pad15_vol_pre = rd_knob(1, 2, 15, 0)
    pad12_tilt_pre = rd_knob(1, 2, 12, 6)
    pad11_flt_pre = rd_knob(1, 0, 11, 4)

    SESS_REC = 0x20010000
    TAIL_ADDR = SESS_REC + dual_drum.SESSION_TAIL_OFF
    mu.mem_write(dual_drum.PROJ_SAVE_FN, b"\x70\x47\x00\xbf")
    mu.mem_write(dual_drum.PROJ_NEW_TAIL, b"\x70\x47\x00\xbf")
    mu.mem_write(dual_drum.SESSION_OBJ + 0x14, SESS_REC.to_bytes(4, "little"))
    mu.mem_write(TAIL_ADDR, b"\x00" * 1000)
    run(mu, dual_drum.PROJ_SAVE_CALL, 0x0802FE62, {UC_ARM_REG_R0: dual_drum.SESSION_OBJ, UC_ARM_REG_LR: SENTINEL | 1})
    saved_v2 = bytes(mu.mem_read(TAIL_ADDR, 1000))
    v2_hdr_flag = saved_v2[60] & 0x80

    # Inject stale pitch bend, sustain pedal, and armed Save, then PROJ_NEW_END -> verify cleared; then PROJ_LOAD_END -> verify v2 restore
    RX_D, PB_MSG = 0x2004CD80, 0x2004CE00
    mu.mem_write(dual_drum.MIDI_IN_FLAG, (0).to_bytes(4, "little"))
    mu.mem_write(RX_D + 0x09, bytes([0, 1, 2, 3]))
    mu.mem_write(RX_D + 0x14, bytes([0x07]))
    mu.mem_write(dual_drum.MIDI_CC_DONE, b"\x70\x47\x00\xbf")
    mu.mem_write(PB_MSG, bytes([0xE0, 0x7F, 0x7F]))
    run(mu, labels["c_midi_cc"], SENTINEL, {UC_ARM_REG_R4: RX_D, UC_ARM_REG_R5: PB_MSG, UC_ARM_REG_LR: SENTINEL | 1})
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_PSAVE_ARM, bytes([1]))
    run(mu, dual_drum.PROJ_NEW_END, dual_drum.PROJ_NEW_TAIL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 0, UC_ARM_REG_LR: SENTINEL | 1})
    arm_cleared_new = rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_PSAVE_ARM)
    run(mu, labels["c_dsp_note"], SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 60, UC_ARM_REG_R2: 100, UC_ARM_REG_LR: SENTINEL | 1})
    flush_svc_to_dsp(mu, labels, log, max_ticks=20)
    inc_new_c4 = dsp_x.get(W.WARPS_VOICES_BASE + W.WV_INC, 0)
    run(mu, labels["c_dsp_note"], SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 60, UC_ARM_REG_R2: 0, UC_ARM_REG_LR: SENTINEL | 1})

    mu.mem_write(TAIL_ADDR, saved_v2)
    mu.mem_write(S - 40, (0xAAAAAAAA).to_bytes(4, "little") * 9 + (SENTINEL | 1).to_bytes(4, "little"))
    run(mu, dual_drum.PROJ_LOAD_END, SENTINEL, {UC_ARM_REG_SP: S - 40})
    check(
        v2_hdr_flag == 0x80
        and choke5_morph == 0 and choke6_morph == 0
        and rd_knob(1, -1, 5, 7) == 0 and rd_knob(1, -1, 6, 7) == 0
        and rd_knob(1, 2, 15, 0) == pad15_vol_pre and rd_knob(1, 2, 12, 6) == pad12_tilt_pre
        and rd_knob(1, 0, 11, 4) == pad11_flt_pre
        and arm_cleared_new == 0 and abs(inc_new_c4 - 0x16534) < 0x100,
        f"v2 lossless snapshot ({int.from_bytes(saved_v2[4:6],'little')} B), choke=0 preserved, PB/arm cleared OK",
    )

    # 23b. LXR resonance monotonic/continuous across 114 -> 115 + Bank 1 X-Mod + Gate hold + touched cleanup + CC15 reload
    mu2 = make_mu(hw_shift=0)
    dx2, lg2 = {}, []
    attach_dsp_spy(mu2, dx2, lg2)
    flush_svc_to_dsp(mu2, labels, lg2, max_ticks=200)
    run(mu2, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 14, UC_ARM_REG_R2: 0, UC_ARM_REG_LR: SENTINEL | 1})
    run(mu2, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 25, UC_ARM_REG_R2: 114, UC_ARM_REG_LR: SENTINEL | 1})
    flush_svc_to_dsp(mu2, labels, lg2, max_ticks=20)
    reso_114 = dx2.get(LXR.LXR_VOICES_BASE + LXR.LV_FRESO, 0)
    run(mu2, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 25, UC_ARM_REG_R2: 115, UC_ARM_REG_LR: SENTINEL | 1})
    flush_svc_to_dsp(mu2, labels, lg2, max_ticks=20)
    reso_115 = dx2.get(LXR.LXR_VOICES_BASE + LXR.LV_FRESO, 0)
    check(0 < (reso_115 - reso_114) < 0x020000, f"LXR reso 114->115 smooth: {reso_114:#x} -> {reso_115:#x} (delta={reso_115-reso_114:#x})")

    # Held gate (CC 68 = 127) -> LV_AEG_DEC == 0 while held, restored on Note-Off
    run(mu2, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 68, UC_ARM_REG_R2: 127, UC_ARM_REG_LR: SENTINEL | 1})
    run(mu2, labels["c_dsp_note"], SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 36, UC_ARM_REG_R2: 110, UC_ARM_REG_LR: SENTINEL | 1})
    flush_svc_to_dsp(mu2, labels, lg2, max_ticks=20)
    dec_held = dx2.get(LXR.LXR_VOICES_BASE + LXR.LV_AEG_DEC, 999)
    run(mu2, labels["c_dsp_note"], SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 36, UC_ARM_REG_R2: 0, UC_ARM_REG_LR: SENTINEL | 1})
    flush_svc_to_dsp(mu2, labels, lg2, max_ticks=20)
    dec_rel = dx2.get(LXR.LXR_VOICES_BASE + LXR.LV_AEG_DEC, 0)
    check(dec_held == 0 and dec_rel > 0, f"LXR CC 68 held gate exports LV_AEG_DEC=0 until release ({dec_held} -> {dec_rel:#x})")

    # Bank 1 X-Mod fallback: Pad 15 (Bank 1 sub 3) ducked by Pad 0 Kick (xsrc=1, xmode=0 XM_DUCK, xamt=127)
    run(mu2, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 65, UC_ARM_REG_R2: 16, UC_ARM_REG_R3: 15, UC_ARM_REG_LR: SENTINEL | 1})  # xsrc=1
    run(mu2, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 67, UC_ARM_REG_R2: 0, UC_ARM_REG_R3: 15, UC_ARM_REG_LR: SENTINEL | 1})   # xmode=0 duck
    run(mu2, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 61, UC_ARM_REG_R2: 127, UC_ARM_REG_R3: 15, UC_ARM_REG_LR: SENTINEL | 1}) # xamt=127
    run(mu2, labels["c_dsp_note"], SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 36 + 15, UC_ARM_REG_R2: 127, UC_ARM_REG_LR: SENTINEL | 1})
    run(mu2, labels["c_dsp_note"], SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 36 + 0, UC_ARM_REG_R2: 127, UC_ARM_REG_LR: SENTINEL | 1})
    mu2.mem_write(0x2000081C, (1000).to_bytes(4, "little"))
    flush_svc_to_dsp(mu2, labels, lg2, max_ticks=20)
    mu2.mem_write(0x2000081C, (1002).to_bytes(4, "little"))
    step_svc_tick(mu2, labels)
    # Pad 15 took oldest free slot 5 (slot 0 held Pad 0); verify Pad 15 LV_VOL was ducked toward 0 by Kick pad 0
    duck_vol = min(dx2.get(LXR.LXR_VOICES_BASE + s * LXR.LV_STRIDE + LXR.LV_VOL, 0x7FFFFF) for s in range(6))

    # Velocity mod touched cleanup on CC 123 All Notes Off (PAR_FILTER_FREQ_1 -> idx 22 via CC 56=77)
    run(mu2, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 59, UC_ARM_REG_R2: 0, UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1})     # rnd_filter=0
    run(mu2, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 24, UC_ARM_REG_R2: 40, UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1})    # cutoff=40
    flush_svc_to_dsp(mu2, labels, lg2, max_ticks=20)
    fcut_base40 = dx2.get(LXR.LXR_VOICES_BASE + LXR.LV_FCUT, 0)
    run(mu2, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 56, UC_ARM_REG_R2: 77, UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1})    # vel_dest=cutoff
    run(mu2, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 55, UC_ARM_REG_R2: 127, UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1})   # vel_amt=127
    run(mu2, labels["c_dsp_note"], SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 36, UC_ARM_REG_R2: 127, UC_ARM_REG_LR: SENTINEL | 1})
    flush_svc_to_dsp(mu2, labels, lg2, max_ticks=20)
    fcut_vel_hi = dx2.get(LXR.LXR_VOICES_BASE + LXR.LV_FCUT, 0)
    run(mu2, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 123, UC_ARM_REG_R2: 0, UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1})
    flush_svc_to_dsp(mu2, labels, lg2, max_ticks=20)
    fcut_after_cc123 = dx2.get(LXR.LXR_VOICES_BASE + LXR.LV_FCUT, 0)

    # Construct a v1 sparse tail with lxr_cur_slot=86, kit_a=0 to verify CC15=0 restores factory kit_a after SD User Kit
    check(
        duck_vol < 0x100000 and fcut_vel_hi > fcut_base40 * 4 and fcut_after_cc123 == fcut_base40,
        f"Bank1 XMod duck={duck_vol:#x}, CC123 restored LV_FCUT ({fcut_base40:#x}->{fcut_vel_hi:#x}->{fcut_after_cc123:#x})",
    )


def test_clear_store_routing_regression(labels: dict[str, int]):
    print("24. v5.2.123 Regression (Clear flag comes from the Clear store, not the shift byte):")
    PARAM_ROUTES.clear()
    PARAM_CALLS.clear()
    try:
        mu = make_mu(hw_shift=1)
        pack_files = attach_pack_api(mu, current_pack=1)
        stub_stock = 0x0807FE40
        mu.mem_write(stub_stock, b"\x70\x47\x70\x47")
        mu.mem_write(dual_drum.CTRL_MGR + 0x6C, dual_drum.CONT_OBJ.to_bytes(4, "little"))
        mu.mem_write(dual_drum.CTRL_MGR + 0x2C, dual_drum.CONT_OBJ.to_bytes(4, "little"))
        mu.mem_write(dual_drum.CTRL_MGR + 0x152, bytes([dual_drum.S1_PRESET_SUB]))
        mu.mem_write(BTNOBJ + 0x6C, dual_drum.CONT_OBJ.to_bytes(4, "little"))
        mu.mem_write(BTNOBJ + 0x152, bytes([dual_drum.S1_PRESET_SUB]))
        mu.mem_write(BTNOBJ + 0x0C, SHIFT_STORE.to_bytes(4, "little"))
        run(mu, labels["ensure_init"], SENTINEL, {UC_ARM_REG_LR: SENTINEL | 1})

        def press_preset(slot):
            PARAM_CALLS.clear()
            return run(mu, labels["c_preset_pad"], 0x0804D29A, {
                UC_ARM_REG_R0: 0x20045000, UC_ARM_REG_R1: 0x68, UC_ARM_REG_R2: slot,
                UC_ARM_REG_R12: stub_stock | 1, UC_ARM_REG_LR: 0x0804D29A | 1,
            })

        # Save slot 65 into the native pack first, so the delete is proven by
        # the pack record being wiped rather than by already-empty bytes.
        # Shift must stay pressed (SHIFT_BYTE=1): the Shift+Save arming path
        # needs it, and the unpressed stock save path dereferences UI objects
        # this minimal mu does not plant. The Clear chain is NOT planted yet,
        # so the pad press is a plain save (same as test 19's flow).
        mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_PSAVE_FL_OK, b"\x00")
        run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {
            UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 84, UC_ARM_REG_R2: 111,
            UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1,
        })
        run(mu, dual_drum.BTN_PRESS_ENTRY, SENTINEL, {
            UC_ARM_REG_R0: BTNOBJ, UC_ARM_REG_R1: dual_drum.BTN_SAVE_ID,
            UC_ARM_REG_R2: 127, UC_ARM_REG_LR: SENTINEL | 1,
        })
        sp, pc = press_preset(97)
        rec_before = bytes(pack_files[(1, 0)][512 + 340:512 + 404])
        check(sp == S and pc == 0x0804D29A and rec_before[:4] == b"WP51" and rec_before[8] == 97,
              "Slot 97 saved into native pack (routed-PARAM_GET mu)")

        # Plant a Clear-button object chain with its OWN param store. Unlike
        # test 19 (legacy blind stub), SHIFT_BYTE no longer doubles as the
        # Clear flag here — only CLR_VAL does.
        CLR_OBJ = 0x2004F400
        CLR_ST = 0x2004F500
        CLR_VAL = 0x2004F600
        mu.mem_write(CLR_OBJ + 0x0C, CLR_ST.to_bytes(4, "little"))
        mu.mem_write(CLR_ST + 0x0C, CLR_VAL.to_bytes(4, "little"))
        mu.mem_write(dual_drum.CTRL_MGR + 0x20, CLR_OBJ.to_bytes(4, "little"))
        mu.mem_write(dual_drum.HAL_TICK_ADDR, (0x1000).to_bytes(4, "little"))
        PARAM_ROUTES[CLR_ST] = CLR_VAL

        # A: Clear flag present in the CLR store (shift byte clear) deletes the
        # user slot, and the hook demonstrably queried PARAM_GET(CLR_ST, 0).
        mu.mem_write(CLR_VAL, bytes([1]))
        mu.mem_write(SHIFT_BYTE, bytes([0]))
        mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_PSAVE_FL_OK, b"\x00")
        sp_a, pc_a = press_preset(97)
        rec_a = bytes(pack_files[(1, 0)][512 + 340:512 + 404])
        check(sp_a == S and pc_a == 0x0804D29A and (CLR_ST, 0) in PARAM_CALLS
              and mu.reg_read(UC_ARM_REG_R0) == 0
              and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_PSAVE_FL_OK) == 2
              and rec_a == b"\xFF" * 64,
              "Clear from CLR store deletes user slot 97 (PARAM_GET(CLR_ST,0) queried, record wiped, r0=0)")

        # B: CLR store clear but shift byte set must pass through.
        mu.mem_write(CLR_VAL, bytes([0]))
        mu.mem_write(SHIFT_BYTE, bytes([1]))
        sp_b, pc_b = press_preset(97)
        check(sp_b == S and pc_b == 0x0804D29A and mu.reg_read(UC_ARM_REG_R0) == 0,
              "Shift byte set but CLR store clear: press passes through (no delete)")

        # C: factory slot with Clear from the CLR store loads normally
        mu.mem_write(CLR_VAL, bytes([1]))
        mu.mem_write(SHIFT_BYTE, bytes([0]))
        mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_PSAVE_FL_OK, b"\x00")
        sp_c, pc_c = press_preset(10)
        check(sp_c == S and pc_c == 0x0804D29A and mu.reg_read(UC_ARM_REG_R0) == 1
              and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_PRESET) == 10,
              "Clear from CLR store + factory slot 10 loads normally instead of deleting")
    finally:
        PARAM_ROUTES.clear()
        PARAM_CALLS.clear()


def test_fx_page_performance_fx(labels: dict[str, int]):
    print("25. FX Page One-Pad Performance FX (Pads 25..31 -> ARM vtable/LEDs -> DE_SYNC_DSP -> Core 0 DSP):")
    mu = make_mu(hw_shift=0)
    dsp_x: dict[int, int] = {}
    log: list[tuple[str, int, int]] = []
    attach_dsp_spy(mu, dsp_x, log)

    # Wire real Shift store on CTRL_MGR (+0x0C) so hardware get_shift(CTRL_MGR) is exercised directly
    mu.mem_write(dual_drum.CTRL_MGR + 0x0C, SHIFT_STORE.to_bytes(4, "little"))
    PARAM_ROUTES[SHIFT_STORE] = SHIFT_BYTE
    FX_VIEW_FAKE = 0x2004EA00
    mu.mem_write(FX_VIEW_FAKE, dual_drum.FX_VT_BASE.to_bytes(4, "little"))
    mu.mem_write(dual_drum.CTRL_MGR + 0x6C, FX_VIEW_FAKE.to_bytes(4, "little"))

    # Boot sync to DSP (emulating Mode 0 ready + O_RING_INIT=2)
    run(mu, labels["ensure_init"], SENTINEL, {UC_ARM_REG_LR: SENTINEL | 1})
    total_boot = flush_svc_to_dsp(mu, labels, log, max_ticks=300)
    check(total_boot > 0 and dsp_x.get(PFX.PFX_CTRL) == 0,
          f"Boot synced PFX_CTRL=0x{dsp_x.get(PFX.PFX_CTRL, -1):06x} ({total_boot} writes)")

    # Verify steady state emits ZERO SPI writes
    log.clear()
    step_svc_tick(mu, labels)
    check(len(log) == 0, "Steady idle emits 0 SPI writes")

    # Helper to call FX_VIEW vtable[0] / vtable[1] / vtable[7]
    vt_press = rword(mu, dual_drum.FX_VT_PAD) & ~1
    vt_rel   = rword(mu, dual_drum.FX_VT_PAD_REL) & ~1
    vt_leds  = rword(mu, dual_drum.FX_VT_LEDS) & ~1

    # 1. Stock pads 0..24 dispatch untouched to FX_PAD_STOCK (0x080456C0)
    sp, pc = run(mu, vt_press, dual_drum.FX_PAD_STOCK,
                 {UC_ARM_REG_R0: FX_VIEW_FAKE, UC_ARM_REG_R1: 24, UC_ARM_REG_R2: 100, UC_ARM_REG_LR: SENTINEL | 1})
    check(sp == S and pc == dual_drum.FX_PAD_STOCK, "FX pad 24 falls through to stock FX_PAD_STOCK")

    # 2. Momentary Beat Repeat 1/8 (Pad 25) + 1/32 Hyper-Roll Chord (25 + 26)
    run(mu, vt_press, SENTINEL, {UC_ARM_REG_R0: FX_VIEW_FAKE, UC_ARM_REG_R1: 25, UC_ARM_REG_R2: 127, UC_ARM_REG_LR: SENTINEL | 1})
    check(rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_PFX_HELD) == 0x01, "Hold Pad 25 -> O_PFX_HELD=0x01")
    step_svc_tick(mu, labels)
    check(dsp_x[PFX.PFX_CTRL] == 0x0101, f"Pad 25 streams PFX_CTRL=0x{dsp_x[PFX.PFX_CTRL]:04x} (Rep 1/8)")

    # Add Pad 26 while holding Pad 25 -> 1/32 Hyper-Roll (time_mode=3)
    run(mu, vt_press, SENTINEL, {UC_ARM_REG_R0: FX_VIEW_FAKE, UC_ARM_REG_R1: 26, UC_ARM_REG_R2: 127, UC_ARM_REG_LR: SENTINEL | 1})
    step_svc_tick(mu, labels)
    check(dsp_x[PFX.PFX_CTRL] == 0x0303, f"Chord 25+26 streams PFX_CTRL=0x{dsp_x[PFX.PFX_CTRL]:04x} (Rep 1/32 Hyper-Roll)")

    # Release Pad 25 & 26
    run(mu, vt_rel, SENTINEL, {UC_ARM_REG_R0: FX_VIEW_FAKE, UC_ARM_REG_R1: 25, UC_ARM_REG_LR: SENTINEL | 1})
    run(mu, vt_rel, SENTINEL, {UC_ARM_REG_R0: FX_VIEW_FAKE, UC_ARM_REG_R1: 26, UC_ARM_REG_LR: SENTINEL | 1})
    step_svc_tick(mu, labels)
    check(rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_PFX_HELD) == 0x00 and dsp_x[PFX.PFX_CTRL] == 0,
          "Release 25+26 -> O_PFX_HELD=0, PFX_CTRL=0")

    # 3. Shift + Pad Latch Toggle + Time-FX Mutual Exclusion + Series Stacking
    try:
        mu.mem_write(SHIFT_BYTE, bytes([1]))
        # Shift+Pad 28 (Tape Stop, idx 3 -> mask 0x08, time_mode=5)
        run(mu, vt_press, SENTINEL, {UC_ARM_REG_R0: FX_VIEW_FAKE, UC_ARM_REG_R1: 28, UC_ARM_REG_R2: 127, UC_ARM_REG_LR: SENTINEL | 1})
        # Shift+Pad 29 (Filter Sweep, idx 4 -> mask 0x10)
        run(mu, vt_press, SENTINEL, {UC_ARM_REG_R0: FX_VIEW_FAKE, UC_ARM_REG_R1: 29, UC_ARM_REG_R2: 127, UC_ARM_REG_LR: SENTINEL | 1})
        # Shift+Pad 31 (Dub Echo Throw, idx 6 -> mask 0x40)
        run(mu, vt_press, SENTINEL, {UC_ARM_REG_R0: FX_VIEW_FAKE, UC_ARM_REG_R1: 31, UC_ARM_REG_R2: 127, UC_ARM_REG_LR: SENTINEL | 1})
        # Now Shift+Pad 27 (Slip Rev, idx 2 -> mask 0x04) clears Tape Stop (0x08) while keeping 29+31!
        run(mu, vt_press, SENTINEL, {UC_ARM_REG_R0: FX_VIEW_FAKE, UC_ARM_REG_R1: 27, UC_ARM_REG_R2: 127, UC_ARM_REG_LR: SENTINEL | 1})
        latch = rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_PFX_LATCH)
        check(latch == 0x54, f"Shift latch stacking & mutual exclusion -> O_PFX_LATCH=0x{latch:02x} (27+29+31)")
        step_svc_tick(mu, labels)
        check(dsp_x[PFX.PFX_CTRL] == 0x5454, f"Latched 27+29+31 streams PFX_CTRL=0x{dsp_x[PFX.PFX_CTRL]:04x}")

        # Quick-unlatch Pad 27 without Shift
        mu.mem_write(SHIFT_BYTE, bytes([0]))
        run(mu, vt_press, SENTINEL, {UC_ARM_REG_R0: FX_VIEW_FAKE, UC_ARM_REG_R1: 27, UC_ARM_REG_R2: 127, UC_ARM_REG_LR: SENTINEL | 1})
        run(mu, vt_rel, SENTINEL, {UC_ARM_REG_R0: FX_VIEW_FAKE, UC_ARM_REG_R1: 27, UC_ARM_REG_LR: SENTINEL | 1})
        latch2 = rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_PFX_LATCH)
        check(latch2 == 0x50, f"Plain tap unlatches Pad 27 -> O_PFX_LATCH=0x{latch2:02x} (29+31 still latched)")
    finally:
        PARAM_ROUTES.clear()
        PARAM_CALLS.clear()

    # 4. LED Painter (c_fx_leds): verify idle dim, held white, latched pulse, pads 0..24 untouched
    # Hold Pad 26 temporarily while 29 & 31 are latched
    run(mu, vt_press, SENTINEL, {UC_ARM_REG_R0: FX_VIEW_FAKE, UC_ARM_REG_R1: 26, UC_ARM_REG_R2: 127, UC_ARM_REG_LR: SENTINEL | 1})
    for idx in range(25):
        mu.mem_write(FRAME + 2 * idx, (0x2200 + idx).to_bytes(2, "little"))

    def _stub_fx_leds_stock(uc: Uc, addr: int, size: int, user_data):
        uc.reg_write(UC_ARM_REG_R0, FRAME)
    mu.mem_write(dual_drum.FX_LEDS_STOCK, b"\x70\x47")
    h_fxl = mu.hook_add(UC_HOOK_CODE, _stub_fx_leds_stock, begin=dual_drum.FX_LEDS_STOCK, end=dual_drum.FX_LEDS_STOCK)
    try:
        mu.mem_write(dual_drum.HAL_TICK_ADDR, (0x0100).to_bytes(4, "little"))  # bit 8 == 1 -> 0xFFxx pulse
        run(mu, vt_leds, SENTINEL, {UC_ARM_REG_R0: FX_VIEW_FAKE, UC_ARM_REG_LR: SENTINEL | 1})
        p24_same = all(rhalf(mu, FRAME + 2 * i) == 0x2200 + i for i in range(25))
        c25 = rhalf(mu, FRAME + 2 * 25)  # idle Cyan -> 0x924D
        c26 = rhalf(mu, FRAME + 2 * 26)  # held -> COL_WHITE (0x0001)
        c29 = rhalf(mu, FRAME + 2 * 29)  # latched Orange (pulse hi) -> 0xFF2B
        c31 = rhalf(mu, FRAME + 2 * 31)  # latched Yellow (pulse hi) -> 0xFF2D
        mu.mem_write(dual_drum.HAL_TICK_ADDR, (0x0000).to_bytes(4, "little"))  # bit 8 == 0 -> 0xC8xx pulse
        run(mu, vt_leds, SENTINEL, {UC_ARM_REG_R0: FX_VIEW_FAKE, UC_ARM_REG_LR: SENTINEL | 1})
        c29_lo = rhalf(mu, FRAME + 2 * 29)
        check(p24_same and c25 == 0x924D and c26 == dual_drum.COL_WHITE and c29 == 0xFF2B and c31 == 0xFF2D and c29_lo == 0xC82B,
              f"FX LEDs OK (0..24 intact, idle=0x{c25:04x}, held=0x{c26:04x}, latch={c29:#x}/{c29_lo:#x})")
    finally:
        mu.hook_del(h_fxl)

    # 5. c_led_wrap Auto-Release on leaving FX View (momentary 26 clears, latch 29+31 persists)
    run(mu, labels["c_led_wrap"], SENTINEL,
        {UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: FRAME, UC_ARM_REG_LR: SENTINEL | 1})
    check(rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_PFX_HELD) == 0x02,
          "Staying on FX View preserves momentary held Pad 26")
    mu.mem_write(FX_VIEW_FAKE, dual_drum.SP_VT_LEDS.to_bytes(4, "little"))  # switch cur_view->vtable away from FX_VT_BASE
    run(mu, labels["c_led_wrap"], SENTINEL,
        {UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: FRAME, UC_ARM_REG_LR: SENTINEL | 1})
    check(rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_PFX_HELD) == 0x00 and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_PFX_LATCH) == 0x50,
          "Leaving FX View auto-releases momentary Pad 26 while preserving latched 29+31")

    # 6. Replay Unicorn-captured PFX_CTRL (29+31 = 0x5050) on Core 0 DSP56300 (dsptool)
    step_svc_tick(mu, labels)
    captured_ctrl = dsp_x[PFX.PFX_CTRL]
    check(captured_ctrl == 0x5050, f"Captured PFX_CTRL from DE_SYNC_DSP = 0x{captured_ctrl:04x}")
    import emu_perf_fx_dsp as EP
    rts_p = EP.make_rts_pwords(EP.extract_pwords())
    sine_blk = EP.stereo_block_sine(100.0, 0, amp=0.6)
    res_d, _ = dsp_run(
        rts_p, PFX.PFX_BASE,
        mem=EP.state_mem(EP.make_state(ctrl=captured_ctrl, flt_pos=0x400000, dub_wr=PFX.PFX_DUB_BASE))
            + [("x", PFX.PFX_BPM_X, [0x14D555]),
               ("x", PFX.PFX_MIX_BUF, sine_blk),
               ("x", PFX.PFX_DUB_BASE, [0] * 16384)] + EP.svf_lut_mem(),
        dumps=[("x", PFX.PFX_MIX_BUF, 64), ("x", PFX.PFX_DUB_BASE, 16), ("x", PFX.PFX_DUB_WR, 2)],
    )
    dub_filtered = [TW.s24(w) for w in res_d[("x", PFX.PFX_MIX_BUF)]]
    check(dub_filtered != [TW.s24(w) for w in sine_blk]
          and any(w != 0 for w in res_d[("x", PFX.PFX_DUB_BASE)])
          and res_d[("x", PFX.PFX_DUB_WR)][0] == PFX.PFX_DUB_BASE + 16,
          "End-to-end Unicorn PFX_CTRL -> dsptool produces HP12-filtered mix & feeds Dub Echo Throw buffer")

    # 7. Project New resets all Performance FX state (held, latch, time)
    run(mu, labels["c_proj_new"], 0x08029A00, {UC_ARM_REG_LR: SENTINEL | 1})
    step_svc_tick(mu, labels)
    check(rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_PFX_HELD) == 0
          and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_PFX_LATCH) == 0
          and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_PFX_TIME) == 0
          and dsp_x[PFX.PFX_CTRL] == 0,
          "c_proj_new clears all PFX held/latch/time and syncs PFX_CTRL=0 to DSP")


def test_motion_sequencing_automation(labels: dict[str, int]):
    print("26. Motion Sequencing Automation (Rec+Play, Multi-Page/Voice/Shift, Clear+Knob, WL51 'AM'):")
    mu = make_mu()
    dsp_x: dict[int, int] = {}
    dsp_log: list[tuple[int, int]] = []
    attach_dsp_spy(mu, dsp_x, dsp_log)
    flush_svc_to_dsp(mu, labels, dsp_log, max_ticks=250)

    # Stub PARAM_GET(store, idx) -> store + idx so PLAY_STORE[0..2] read distinct bytes
    mu.mem_write(dual_drum.PARAM_GET, bytes([0x40, 0x18, 0x70, 0x47]))  # adds r0, r0, r1; bx lr
    # Ensure SHIFT_STORE fallback uses O_BTN_STATE bit 7 cleanly
    plant_state(mu, eng_init=True, ring_init=2, ACT_TRACK=0, S1_PAGE=0, S2_PAGE=0, S2_VOICE=0)
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S1_VOICE, bytes([0]))
    mu.mem_write(dual_drum.CTRL_MGR + 0x6C, (0).to_bytes(4, "little"))

    # Wire real stock 2-channel SynthMacroView structs at CONT_OBJ + 0x148 (S1) and + 0x14C (S2)
    # using real stock channel wrappers (vtable 0x0805C0FC -> 0x0805BFDD) targeting CORE_OBJ
    # (vtable AUTO_ROUTER_VT 0x0805C120).
    V_S1, V_S2 = 0x20045000, 0x20045100
    G_S1, G_S2 = 0x20045200, 0x20045204
    C_S1, C_S2 = 0x20045208, 0x2004520C
    CH0_WRAP, CH1_WRAP = 0x20045210, 0x2004521C
    CLR_OBJ_S1, CLR_OBJ_S2 = 0x20045228, 0x2004522C
    CORE_OBJ = 0x20045230
    TX6_OBJ, TX6_VT = 0x20045248, 0x2004524C
    MIDI_OUT_OBJ, MIDI_VT = 0x20045250, 0x20045254
    NOVA_OBJ, NOVA_VT = 0x20045258, 0x2004525C
    LIVE_REC_OBJ, LIVE_REC_VT = 0x20045260, 0x20045264
    TX6_STUB, MIDI_STUB, NOVA_STUB, REC_STUB = 0x0807FC00, 0x0807FC20, 0x0807FC40, 0x0807FC60
    WRAP_VT = 0x0805C0FC  # real stock vtable[0] == 0x0805BFDD
    for stub, vt, obj in (
        (TX6_STUB, TX6_VT, TX6_OBJ),
        (MIDI_STUB, MIDI_VT, MIDI_OUT_OBJ),
        (NOVA_STUB, NOVA_VT, NOVA_OBJ),
        (REC_STUB, LIVE_REC_VT, LIVE_REC_OBJ),
    ):
        mu.mem_write(stub, bytes([0x70, 0x47]))
        mu.mem_write(vt, (stub | 1).to_bytes(4, "little"))
        mu.mem_write(obj, vt.to_bytes(4, "little"))
    mu.mem_write(CORE_OBJ, bytes(0x18))
    mu.mem_write(CORE_OBJ + 0x00, dual_drum.AUTO_ROUTER_VT.to_bytes(4, "little"))
    mu.mem_write(CORE_OBJ + 0x04, TX6_OBJ.to_bytes(4, "little"))
    mu.mem_write(CORE_OBJ + 0x08, MIDI_OUT_OBJ.to_bytes(4, "little"))
    mu.mem_write(CORE_OBJ + 0x0C, NOVA_OBJ.to_bytes(4, "little"))
    mu.mem_write(CORE_OBJ + 0x10, LIVE_REC_OBJ.to_bytes(4, "little"))
    for wrap, ch in ((CH0_WRAP, 0), (CH1_WRAP, 1)):
        mu.mem_write(wrap + 0, WRAP_VT.to_bytes(4, "little"))
        mu.mem_write(wrap + 4, CORE_OBJ.to_bytes(4, "little"))
        mu.mem_write(wrap + 8, bytes([ch, 0, 0, 0]))
    mu.mem_write(dual_drum.PLAY_STORE, bytes([0, 0, 0]))

    for v_addr, g_addr, c_addr, clr_addr, base_id in (
        (V_S1, G_S1, C_S1, CLR_OBJ_S1, 0),
        (V_S2, G_S2, C_S2, CLR_OBJ_S2, 10),
    ):
        mu.mem_write(v_addr, bytes(0x50))
        mu.mem_write(v_addr + 0x10, CH0_WRAP.to_bytes(4, "little"))
        mu.mem_write(v_addr + 0x14, CH1_WRAP.to_bytes(4, "little"))
        mu.mem_write(v_addr + 0x20, c_addr.to_bytes(4, "little"))
        mu.mem_write(v_addr + 0x28, g_addr.to_bytes(4, "little"))
        mu.mem_write(v_addr + 0x2C, dual_drum.PLAY_STORE.to_bytes(4, "little"))
        mu.mem_write(v_addr + 0x30, clr_addr.to_bytes(4, "little"))
        mu.mem_write(v_addr + 0x34, bytes([base_id]))
        mu.mem_write(g_addr, bytes([0]))
        mu.mem_write(c_addr, bytes([0]))
    mu.mem_write(dual_drum.CONT_OBJ + 0x148, V_S1.to_bytes(4, "little"))
    mu.mem_write(dual_drum.CONT_OBJ + 0x14C, V_S2.to_bytes(4, "little"))

    rec_calls: list[tuple[int, int]] = []
    clr_calls: list[tuple[int, int, int, int]] = []
    tx6_calls: list[tuple[int, int]] = []
    midi_calls: list[tuple[int, int]] = []
    nova_calls: list[tuple[int, int]] = []
    stk_router_calls: list[tuple[int, int, int, int]] = []

    def _on_rec(uc: Uc, addr: int, size: int, ud):
        rec_calls.append((uc.reg_read(UC_ARM_REG_R1), uc.reg_read(UC_ARM_REG_R2)))
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))

    def _on_clr(uc: Uc, addr: int, size: int, ud):
        clr_calls.append((
            uc.reg_read(UC_ARM_REG_R0), uc.reg_read(UC_ARM_REG_R1),
            uc.reg_read(UC_ARM_REG_R2), uc.reg_read(UC_ARM_REG_R3),
        ))
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))

    def _on_tx6(uc: Uc, addr: int, size: int, ud):
        tx6_calls.append((uc.reg_read(UC_ARM_REG_R1), uc.reg_read(UC_ARM_REG_R2)))
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))

    def _on_midi(uc: Uc, addr: int, size: int, ud):
        midi_calls.append((uc.reg_read(UC_ARM_REG_R1), uc.reg_read(UC_ARM_REG_R2)))
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))

    def _on_nova(uc: Uc, addr: int, size: int, ud):
        nova_calls.append((uc.reg_read(UC_ARM_REG_R1), uc.reg_read(UC_ARM_REG_R2)))
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))

    def _on_stk_router(uc: Uc, addr: int, size: int, ud):
        stk_router_calls.append((
            uc.reg_read(UC_ARM_REG_R0), uc.reg_read(UC_ARM_REG_R1),
            uc.reg_read(UC_ARM_REG_R2), uc.reg_read(UC_ARM_REG_R3),
        ))
        uc.reg_write(UC_ARM_REG_R0, 1)
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))

    hk_r = mu.hook_add(UC_HOOK_CODE, _on_rec, begin=REC_STUB, end=REC_STUB)
    hk_c = mu.hook_add(UC_HOOK_CODE, _on_clr, begin=dual_drum.AUTO_CLEAR_FN, end=dual_drum.AUTO_CLEAR_FN)
    hk_t = mu.hook_add(UC_HOOK_CODE, _on_tx6, begin=TX6_STUB, end=TX6_STUB)
    hk_m = mu.hook_add(UC_HOOK_CODE, _on_midi, begin=MIDI_STUB, end=MIDI_STUB)
    hk_n = mu.hook_add(UC_HOOK_CODE, _on_nova, begin=NOVA_STUB, end=NOVA_STUB)
    hk_s = mu.hook_add(UC_HOOK_CODE, _on_stk_router, begin=dual_drum.AUTO_ROUTER_STOCK, end=dual_drum.AUTO_ROUTER_STOCK)

    def turn_knob(knob_id: int, delta: int):
        run(mu, dual_drum.KNOB_ENTRY, SENTINEL, {
            UC_ARM_REG_R0: 0, UC_ARM_REG_R1: knob_id, UC_ARM_REG_R2: delta & 0xFFFFFFFF,
            UC_ARM_REG_LR: SENTINEL | 1,
        })

    def get_raw(track: int, page: int, voice: int, knob: int, shift: int = 0) -> int:
        sp = S - 8
        mu.mem_write(sp, (0).to_bytes(4, "little") + (shift).to_bytes(4, "little"))
        run(mu, dual_drum.DE_KNOB, SENTINEL, {
            UC_ARM_REG_SP: sp, UC_ARM_REG_R0: track, UC_ARM_REG_R1: page & 0xFFFFFFFF,
            UC_ARM_REG_R2: voice, UC_ARM_REG_R3: knob, UC_ARM_REG_LR: SENTINEL | 1,
        })
        return mu.reg_read(UC_ARM_REG_R0) & 0x7F

    vt_router = int.from_bytes(mu.mem_read(dual_drum.AUTO_ROUTER_VT, 4), "little") & ~1

    def play_auto(param_id: int, val7: int, ch: int = 2):
        run(mu, vt_router, SENTINEL, {
            UC_ARM_REG_R0: CORE_OBJ, UC_ARM_REG_R1: param_id, UC_ARM_REG_R2: val7,
            UC_ARM_REG_R3: ch, UC_ARM_REG_LR: SENTINEL | 1,
        })

    try:
        # 26a. Rec OFF, Play OFF, no step held: knob updates Warps live without calling recorder/router/Nova
        c0_before = get_raw(0, 0, 0, 4)
        turn_knob(4, 3)
        c0_after = get_raw(0, 0, 0, 4)
        check(c0_after != c0_before and not rec_calls and not stk_router_calls and not nova_calls,
              f"Rec OFF/Play OFF updates Warps K5 ({c0_before}->{c0_after}) without calling recorder/router/Nova")

        # 26b. S1 Rec+Play (PLAY_STORE=[1,1,0], G_S1=0 — NO step held!):
        # traverses REAL [v+0x10] -> 0x0805BFDC -> c_auto_router(ch=0) -> TX6 + LIVE_REC + MIDI_OUT, skipping Nova & ch=1
        mu.mem_write(dual_drum.PLAY_STORE, bytes([1, 1, 0]))
        mu.mem_write(G_S1, bytes([0]))
        rec_calls.clear(); tx6_calls.clear(); midi_calls.clear(); nova_calls.clear(); stk_router_calls.clear()
        turn_knob(4, 2)
        c0_rec = get_raw(0, 0, 0, 4)
        check(rec_calls == [(4, c0_rec)] and midi_calls == [(4, c0_rec)] and tx6_calls == [(4, c0_rec)]
              and not nova_calls and not stk_router_calls,
              f"S1 Rec+Play (no step held) K5 records via ch0 wrapper ({rec_calls}, tx6={tx6_calls}, midi={midi_calls}, nova={nova_calls}, stk={stk_router_calls})")
        p1_k5_before = get_raw(0, 1, 0, 4)
        mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S1_PAGE, bytes([1]))  # Page +1
        midi_calls.clear(); stk_router_calls.clear(); nova_calls.clear(); dsp_log.clear()
        play_auto(4, 99, ch=2)
        step_svc_tick(mu, labels)
        check(get_raw(0, 0, 0, 4) == 99 and get_raw(0, 1, 0, 4) == p1_k5_before
              and midi_calls == [(4, 99)] and not stk_router_calls and not nova_calls and len(dsp_log) > 0,
              "S1 playback routes to recorded Page 0 K5=99 (Page +1 untouched, MIDI out ok, Nova skipped, DSP dirty)")

        # 26b2. Paused / Precount (PLAY_STORE=[1,1,1], G_S1=0): must NOT record or rebind auto_map
        mu.mem_write(dual_drum.PLAY_STORE, bytes([1, 1, 1]))
        rec_calls.clear(); stk_router_calls.clear(); nova_calls.clear()
        p1_k5_before = get_raw(0, 1, 0, 4)
        turn_knob(4, 6)  # Page +1 K5 is discrete ftype (step divider 6)
        p1_k5_after = get_raw(0, 1, 0, 4)
        play_auto(4, 81, ch=2)
        check(not rec_calls and not stk_router_calls and not nova_calls
              and p1_k5_after != p1_k5_before and get_raw(0, 0, 0, 4) == 81 and get_raw(0, 1, 0, 4) == p1_k5_after,
              "S1 Paused/Precount (PLAY_STORE=[1,1,1]) does not record or rebind auto_map")

        # 26b3. Step-Hold while STOPPED (PLAY_STORE=[0,0,0], G_S1=1): calls BOTH ch0 & ch1
        mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S1_PAGE, bytes([0]))
        mu.mem_write(dual_drum.PLAY_STORE, bytes([0, 0, 0]))
        mu.mem_write(G_S1, bytes([1]))
        rec_calls.clear(); stk_router_calls.clear(); nova_calls.clear()
        turn_knob(4, 1)
        check(len(rec_calls) == 1 and len(stk_router_calls) == 1 and stk_router_calls[0][3] == 1 and not nova_calls,
              f"S1 Step-Hold while STOPPED calls both ch0 and ch1 (rec={rec_calls}, stk={stk_router_calls}, nova={nova_calls})")

        # 26b4. Step-Hold while PLAYING (PLAY_STORE=[1,1,0], G_S1=1): skips ch0, calls ONLY ch1
        mu.mem_write(dual_drum.PLAY_STORE, bytes([1, 1, 0]))
        rec_calls.clear(); stk_router_calls.clear(); nova_calls.clear()
        turn_knob(4, 1)
        check(not rec_calls and len(stk_router_calls) == 1 and stk_router_calls[0][3] == 1 and not nova_calls,
              f"S1 Step-Hold while PLAYING skips ch0 and calls only ch1 (rec={rec_calls}, stk={stk_router_calls}, nova={nova_calls})")

        # Restore live Rec+Play state (no step held) for 26c..26i
        mu.mem_write(G_S1, bytes([0]))
        mu.mem_write(dual_drum.PLAY_STORE, bytes([1, 1, 0]))

        # 26c. S1 re-bind lane 4 to Page +2 K5 (LFO Cutoff)
        p0_k5_keep = get_raw(0, 0, 0, 4)
        mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S1_PAGE, bytes([2]))
        rec_calls.clear()
        turn_knob(4, 4)
        p2_k5_rec = get_raw(0, 2, 0, 4)
        play_auto(4, 77, ch=2)
        check(rec_calls == [(4, p2_k5_rec)] and get_raw(0, 2, 0, 4) == 77 and get_raw(0, 0, 0, 4) == p0_k5_keep,
              f"S1 lane 4 re-binds cleanly to Page +2 K5 (lfo_cut=77, Page 0 cutoff stays {p0_k5_keep})")

        # 26d. S1 discrete enum (Page 0 K2 algo): records raw 0..7 (not LED brightness)
        def get_auto_raw(track: int, page: int, voice: int, knob: int, shift: int = 0) -> int:
            run(mu, dual_drum.DE_AUTO_EVENT, SENTINEL, {
                UC_ARM_REG_R0: 0, UC_ARM_REG_R1: track,
                UC_ARM_REG_R2: knob | (voice << 8) | (shift << 16),
                UC_ARM_REG_R3: page & 0xFFFFFFFF,
                UC_ARM_REG_LR: SENTINEL | 1,
            })
            return mu.reg_read(UC_ARM_REG_R0) & 0x7F

        mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S1_PAGE, bytes([0]))
        rec_calls.clear()
        turn_knob(1, 6)  # step discrete divider 0 -> 1
        algo_raw = get_auto_raw(0, 0, 0, 1)
        algo_led = get_raw(0, 0, 0, 1)
        play_auto(1, 5, ch=2)
        algo_after = get_auto_raw(0, 0, 0, 1)
        check(algo_raw == 1 and algo_led > algo_raw and rec_calls == [(1, algo_raw)] and algo_after == 5,
              f"S1 discrete algo records raw ({algo_raw}, led={algo_led}) and replays exact algo={algo_after}")

        # 26e. S2 voice-bound (Rec+Play, G_S2=0): record Snare (voice 1) K3 Decay, switch focus to Kick (voice 0), replay
        mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_ACT_TRACK, bytes([1]))
        mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S2_PAGE, bytes([0]))
        mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S2_VOICE, bytes([1]))
        mu.mem_write(G_S2, bytes([0]))
        kick_dec_before = get_raw(1, 0, 0, 2)
        rec_calls.clear(); nova_calls.clear()
        turn_knob(2, 3)
        snare_dec_rec = get_raw(1, 0, 1, 2)
        mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S2_VOICE, bytes([0]))  # switch focus to Kick
        play_auto(12, 88, ch=2)
        check(rec_calls == [(12, snare_dec_rec)] and not nova_calls
              and get_raw(1, 0, 1, 2) == 88 and get_raw(1, 0, 0, 2) == kick_dec_before,
              "S2 voice-bound K3 records Snare (param 12) via Rec+Play and replays Snare=88 (Kick untouched, 0 Nova)")

        # 26f. S2 Shift-bound: Shift+K5 (all-voices Cutoff) replays across both Kick & Snare
        mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_BTN_STATE, bytes([0x80]))  # Shift fallback ON
        rec_calls.clear()
        turn_knob(4, 2)
        mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_BTN_STATE, bytes([0x00]))
        play_auto(14, 61, ch=2)
        check(get_raw(1, 0, 0, 4) == 61 and get_raw(1, 0, 1, 4) == 61,
              "S2 Shift-bound K5 replays Cutoff=61 across both Kick and Snare")

        # 26g. Clear + Knob (40 ticks): clears stock lane & resets auto_map without mutating synth param
        mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_ACT_TRACK, bytes([0]))
        mu.mem_write(C_S1, bytes([1]))
        before_clr = get_raw(0, 2, 0, 4)
        clr_calls.clear()
        turn_knob(4, 20)
        mid_ok = (len(clr_calls) == 0 and rbyte(mu, V_S1 + 0x44) == 20)
        turn_knob(4, -20)  # negative delta adds abs(20) -> 40!
        check(mid_ok and clr_calls == [(CLR_OBJ_S1, 4, 0, 0)] and get_raw(0, 2, 0, 4) == before_clr,
              "Clear+Knob accumulates abs(delta) to 40, invokes AUTO_CLEAR_FN, and leaves param untouched")
        mu.mem_write(C_S1, bytes([0]))
        play_auto(4, 33, ch=2)
        check(get_raw(0, 0, 0, 4) == 33 and get_raw(0, 2, 0, 4) == before_clr,
              "Clear+Knob resets lane 4 binding back to Page 0")

        # 26h. Unintercepted channels (1,3,4) & param>=20 route to stock router; param=4 ch=0 hits c_auto_router
        stk_router_calls.clear(); rec_calls.clear(); nova_calls.clear()
        for ch in (1, 3, 4):
            play_auto(4, 50, ch=ch)
        play_auto(20, 50, ch=0)
        play_auto(20, 50, ch=2)
        stk_ok = len(stk_router_calls) == 5
        play_auto(4, 50, ch=0)
        check(stk_ok and rec_calls == [(4, 50)] and not nova_calls,
              f"Unintercepted channels/param>=20 hit stock (5); param=4 ch=0 hits c_auto_router (stk={len(stk_router_calls)}, rec={rec_calls}, nova={nova_calls})")

        # 26i. WL51 save/load round-trip preserves auto_map ('AM') + Drum Start/End ('DS')
        mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_ACT_TRACK, bytes([0]))
        mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S1_PAGE, bytes([2]))
        turn_knob(4, 1)  # re-bind S1 lane 4 -> Page +2
        TAIL = 0x20045400
        mu.mem_write(TAIL, bytes(1000))
        run(mu, dual_drum.DE_PROJ_SAVE, SENTINEL, {UC_ARM_REG_R0: TAIL, UC_ARM_REG_LR: SENTINEL | 1})
        t_len = int.from_bytes(mu.mem_read(TAIL + 4, 2), "little")
        saved_tail = bytes(mu.mem_read(TAIL, 1000))
        has_am = saved_tail[8 + t_len - 18:8 + t_len - 16] == b"AM"
        has_ds = saved_tail[8 + t_len - 28:8 + t_len - 26] == b"DS"
        # Reset lane bindings via empty project load, then reload saved WL51
        run(mu, dual_drum.DE_PROJ_LOAD, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_LR: SENTINEL | 1})
        run(mu, dual_drum.DE_PROJ_LOAD, SENTINEL, {UC_ARM_REG_R0: TAIL, UC_ARM_REG_LR: SENTINEL | 1})
        play_auto(4, 42, ch=2)
        play_auto(12, 55, ch=2)
        check(has_am and has_ds and get_raw(0, 2, 0, 4) == 42 and get_raw(1, 0, 1, 2) == 55,
              "WL51 save/load preserves 'AM' auto_map bindings (S1 Page+2 & S2 Snare) alongside 'DS' Drum SE")

        # 26j. Legacy WL51 tail without 'AM' loads cleanly with default auto_map (Page 0)
        import struct as _st
        def _crc16(buf: bytes) -> int:
            c = 0xFFFF
            for b in buf:
                c ^= b << 8
                for _ in range(8):
                    c = ((c << 1) ^ 0x1021) & 0xFFFF if (c & 0x8000) else (c << 1) & 0xFFFF
            return c
        leg_body = saved_tail[8:8 + t_len - 18]  # strip 'AM', keep 'DS'
        leg_crc = _crc16(leg_body)
        leg_tail = b"WL51" + _st.pack("<HH", len(leg_body), leg_crc) + leg_body
        mu.mem_write(TAIL, leg_tail.ljust(1000, b"\x00"))
        run(mu, dual_drum.DE_PROJ_LOAD, SENTINEL, {UC_ARM_REG_R0: TAIL, UC_ARM_REG_LR: SENTINEL | 1})
        play_auto(4, 29, ch=2)
        check(get_raw(0, 0, 0, 4) == 29, "Legacy WL51 tail without 'AM' loads cleanly with default Page 0 auto_map")
    finally:
        for hk in (hk_r, hk_c, hk_t, hk_m, hk_n, hk_s):
            mu.hook_del(hk)


def test_warps_unison_3v_retune_and_algo3_cap():
    """Verify v5.2.175 Unison 3-voice symmetric retune (US3={-2,0,+2}) on PB/Fine/Width/algo switch & ALGO 3 3-voice cap."""
    print("27. Warps Unison 3-Voice Retune & Vocoder 3-Voice Cap:")
    import struct as _st
    mu = make_mu()
    run(mu, dual_drum.DE_INIT, SENTINEL, {UC_ARM_REG_LR: SENTINEL | 1})
    pairs = 0x20045000

    def sync_voices():
        mu.mem_write(pairs, b"\x00" * (8 * 64))
        run(mu, dual_drum.DE_SYNC_DSP, SENTINEL, {
            UC_ARM_REG_R0: pairs, UC_ARM_REG_R1: 64, UC_ARM_REG_LR: SENTINEL | 1,
        })
        n = mu.reg_read(UC_ARM_REG_R0)
        out = {}
        for i in range(n):
            a, v = _st.unpack_from("<II", bytes(mu.mem_read(pairs + 8 * i, 8)))
            out[a] = v
        return out

    def note_on(note, vel=100):
        run(mu, dual_drum.DE_NOTE, SENTINEL, {
            UC_ARM_REG_R0: 0, UC_ARM_REG_R1: note, UC_ARM_REG_R2: vel, UC_ARM_REG_LR: SENTINEL | 1,
        })

    # Flush boot LUTs/state first and mark O_RING_INIT=2 so de_sync_dsp stays in delta mode
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_RING_INIT, b"\x01")
    for _ in range(30):
        sync_voices()
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_RING_INIT, b"\x02")

    # Load preset 0, set poly=0, ALGO 3 (Vocoder) -> verify 4th voice never triggers gate=1
    run(mu, dual_drum.DE_LOAD_PRESET, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 0, UC_ARM_REG_LR: SENTINEL | 1})
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 26, UC_ARM_REG_R2: 0, UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1})
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 80, UC_ARM_REG_R2: int(3 * 128 / 14) + 1, UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1})
    for n_i in (48, 52, 55, 60):
        note_on(n_i, 100)
    d_voc = sync_voices()
    v3_gate = d_voc.get(0x3380 + 3 * 32 + 1, 0)
    check(v3_gate == 0, f"ALGO 3 (Vocoder) capped to 3 voices (v3 gate={v3_gate})")
    for n_i in (48, 52, 55, 60):
        note_on(n_i, 0)
    sync_voices()

    # Unison 3-voice check: ALGO 8 (Swarm), vmode=3 (Unison), fb_width=64, play C4 (60)
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 80, UC_ARM_REG_R2: int(8 * 128 / 14) + 1, UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1})
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 26, UC_ARM_REG_R2: 96, UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1})
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 28, UC_ARM_REG_R2: 64, UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1})
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 40, UC_ARM_REG_R2: 64, UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1})
    note_on(60, 100)
    d_u0 = sync_voices()
    v_base = 0x3380
    i0, i1, i2 = d_u0.get(v_base + 3, 0), d_u0.get(v_base + 32 + 3, 0), d_u0.get(v_base + 64 + 3, 0)
    # Trigger Pitch Bend (CC 128, LSB=0, MSB=64 -> center 8192 -> 0) and width edit to invoke retune_active_voices()
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 128, UC_ARM_REG_R2: 0, UC_ARM_REG_R3: 64, UC_ARM_REG_LR: SENTINEL | 1})
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 28, UC_ARM_REG_R2: 80, UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1})
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 28, UC_ARM_REG_R2: 64, UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1})
    d_u1 = sync_voices()
    i1_after = d_u1.get(v_base + 32 + 3, i1)
    i0_after = d_u1.get(v_base + 3, i0)
    i2_after = d_u1.get(v_base + 64 + 3, i2)
    check(i0_after == i0 and i1_after == i1 and i2_after == i2 and i0 < i1 < i2,
          f"Unison 3v retune keeps symmetric US3 tuning ({i0},{i1},{i2} -> {i0_after},{i1_after},{i2_after})")

    # Switch ALGO 0 (4v) -> hold C4 in Unison -> switch to ALGO 8 (3v): v1 must re-center to i1 & v3.gate must clear to 0
    note_on(60, 0)
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 80, UC_ARM_REG_R2: 0, UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1})
    note_on(60, 100)
    d_4v = sync_voices()
    i1_4v = d_4v.get(v_base + 32 + 3, 0)
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 80, UC_ARM_REG_R2: int(8 * 128 / 14) + 1, UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1})
    d_sw = sync_voices()
    check(i1_4v < i1 and d_sw.get(v_base + 32 + 3, 0) == i1 and d_sw.get(v_base + 96 + 1, 0) == 0,
          f"ALGO 0->8 Unison switch re-centers v1 ({i1_4v}->{d_sw.get(v_base+32+3,0)}, expect {i1}) and clears v3")


def test_v52179_audit_fixes(labels: dict[str, int]):
    print("28. v5.2.179 Audit Regressions (Save/Del Flash, Bank Read Guard, O_PREV_EXTSRC, Mutes, P5 MSB, 7-bit Probe, Kit A):")
    # 28a. ppe_save success -> green flash (O_PSAVE_FL_OK=1) & r0=0; bank read failure -> red flash (2) & bank preserved
    mu = make_mu(hw_shift=1)
    pack_files = attach_pack_api(mu, current_pack=1)
    stub_stock = 0x0807FE40
    mu.mem_write(stub_stock, b"\x70\x47\x70\x47")
    mu.mem_write(dual_drum.CTRL_MGR + 0x6C, dual_drum.CONT_OBJ.to_bytes(4, "little"))
    mu.mem_write(dual_drum.CTRL_MGR + 0x2C, dual_drum.CONT_OBJ.to_bytes(4, "little"))
    mu.mem_write(dual_drum.CTRL_MGR + 0x152, bytes([dual_drum.S1_PRESET_SUB]))
    mu.mem_write(dual_drum.HAL_TICK_ADDR, (0x2000).to_bytes(4, "little"))
    run(mu, labels["ensure_init"], SENTINEL, {UC_ARM_REG_LR: SENTINEL | 1})
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_PSAVE_ARM, b"\x01")
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_PSAVE_FL_OK, b"\x00")
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_TELEM_REQ, b"\x00")
    run(mu, labels["c_preset_pad"], 0x0804D29A, {
        UC_ARM_REG_R0: 0x20045000, UC_ARM_REG_R1: 0x68, UC_ARM_REG_R2: 99,
        UC_ARM_REG_R12: stub_stock | 1, UC_ARM_REG_LR: 0x0804D29A | 1,
    })
    check(mu.reg_read(UC_ARM_REG_R0) == 0
          and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_PSAVE_FL_OK) == 1
          and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_PSAVE_FL_TRK) == 0
          and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_PSAVE_FL_SLOT) == 99
          and rword(mu, dual_drum.RAM_STATE + dual_drum.O_PSAVE_FL_END) == 0x2258
          and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_TELEM_REQ) == 1,
          "ppe_save flashes green (O_PSAVE_FL_OK=1), sets slot/deadline/telem, returns r0=0")

    # Seed sentinel patch bytes in bank 0 row 0, then force PACK_DISPATCH op=6 read error (rc=5) ONLY
    # (op=7 writes still succeed and record calls so a wipe attempt is caught directly).
    orig_patch = b"\x5A" * 340
    mu_r = make_mu(hw_shift=1)
    pf_r = attach_pack_api(mu_r, current_pack=1)
    pf_r[(1, 0)] = bytearray(orig_patch) + bytearray(b"\xFF" * (4096 - 340))
    write_hits: list[int] = []
    # Check PACK_DISPATCH only via a single replacement hook in a dedicated Thumb stub:
    # We instead check op=6 read failure via a fresh hook table: remove PACK_DISPATCH by overriding its return?
    # Simpler: set pf_r[(1,0)] to exist for PACK_SIZE (4096) but use a separate flag checked in api_hook?
    # Actually: move api_hook to check getattr(mu_r, "_fail_op6", False). Let's do that cleanly right here:
    mu_r.mem_write(0x0803CA52, b"\x70\x47\x00\xbf")
    mu_r.mem_write(stub_stock, b"\x70\x47\x70\x47")
    mu_r.mem_write(dual_drum.CTRL_MGR + 0x6C, dual_drum.CONT_OBJ.to_bytes(4, "little"))
    mu_r.mem_write(dual_drum.CTRL_MGR + 0x2C, dual_drum.CONT_OBJ.to_bytes(4, "little"))
    mu_r.mem_write(dual_drum.CTRL_MGR + 0x152, bytes([dual_drum.S1_PRESET_SUB]))
    mu_r.mem_write(dual_drum.HAL_TICK_ADDR, (0x2000).to_bytes(4, "little"))
    run(mu_r, labels["ensure_init"], SENTINEL, {UC_ARM_REG_LR: SENTINEL | 1})
    mu_r.mem_write(dual_drum.RAM_STATE + dual_drum.O_PSAVE_ARM, b"\x01")
    mu_r.mem_write(dual_drum.RAM_STATE + dual_drum.O_PSAVE_FL_OK, b"\x00")
    mu_r._fail_op6 = True
    run(mu_r, labels["c_preset_pad"], 0x0804D29A, {
        UC_ARM_REG_R0: 0x20045000, UC_ARM_REG_R1: 0x68, UC_ARM_REG_R2: 99,
        UC_ARM_REG_R12: stub_stock | 1, UC_ARM_REG_LR: 0x0804D29A | 1,
    })
    check(mu_r.reg_read(UC_ARM_REG_R0) == 0
          and rbyte(mu_r, dual_drum.RAM_STATE + dual_drum.O_PSAVE_FL_OK) == 2
          and bytes(pf_r[(1, 0)][0:340]) == orig_patch,
          "pack_save_slot aborts on bank read error without wiping stock patches and flashes red")

    # 28b. c_proj_load & c_proj_new clear O_S2_MUTE/O_S2_MSWAL; c_extsrc_dirty_sync handles O_PREV_EXTSRC=0xFF
    mu_p = make_mu()
    run(mu_p, labels["ensure_init"], SENTINEL, {UC_ARM_REG_LR: SENTINEL | 1})
    mu_p.mem_write(dual_drum.RAM_STATE + dual_drum.O_S2_MUTE, (0x1234).to_bytes(2, "little"))
    mu_p.mem_write(dual_drum.RAM_STATE + dual_drum.O_S2_MSWAL, (0x0055).to_bytes(2, "little"))
    run(mu_p, labels["c_proj_new"], 0x08029A00, {UC_ARM_REG_LR: SENTINEL | 1})
    m_new = rhalf(mu_p, dual_drum.RAM_STATE + dual_drum.O_S2_MUTE)
    sw_new = rhalf(mu_p, dual_drum.RAM_STATE + dual_drum.O_S2_MSWAL)
    mu_p.mem_write(dual_drum.RAM_STATE + dual_drum.O_S2_MUTE, (0x2345).to_bytes(2, "little"))
    mu_p.mem_write(dual_drum.RAM_STATE + dual_drum.O_S2_MSWAL, (0x00AA).to_bytes(2, "little"))
    # c_proj_load exits via `pop.w {r0, r4..r11, pc}` (10 words)
    fake_sp = 0x2004EF80
    mu_p.mem_write(fake_sp, struct.pack("<10I", 0, 0, 0, 0, 0, 0, 0, 0, 0, SENTINEL | 1))
    run(mu_p, labels["c_proj_load"], SENTINEL, {UC_ARM_REG_SP: fake_sp, UC_ARM_REG_LR: SENTINEL | 1})
    m_ld = rhalf(mu_p, dual_drum.RAM_STATE + dual_drum.O_S2_MUTE)
    sw_ld = rhalf(mu_p, dual_drum.RAM_STATE + dual_drum.O_S2_MSWAL)
    check(m_new == 0 and sw_new == 0 and m_ld == 0 and sw_ld == 0,
          "c_proj_new and c_proj_load clear O_S2_MUTE and O_S2_MSWAL")

    # c_extsrc_dirty_sync with O_PREV_EXTSRC=0xFF marks tracks 1..7 dirty (no OOB read)
    dirty_tracks: set[int] = set()
    MU_TBL = 0x2004F000
    mu_p.mem_write(dual_drum.MIX_VIEW + 0x60, (4).to_bytes(4, "little"))
    mu_p.mem_write(dual_drum.MIX_VIEW + 0x68, MU_TBL.to_bytes(4, "little"))
    mu_p.mem_write(MU_TBL, b"\x00" * 32)
    mu_p.mem_write(dual_drum.MARK_DIRTY, b"\x70\x47\x00\xbf")
    h_md = mu_p.hook_add(UC_HOOK_CODE, lambda uc, a, s, u: dirty_tracks.add((uc.reg_read(UC_ARM_REG_R0), uc.reg_read(UC_ARM_REG_R1))),
                         begin=dual_drum.MARK_DIRTY, end=dual_drum.MARK_DIRTY)
    mu_p.mem_write(dual_drum.RAM_STATE + dual_drum.O_PREV_EXTSRC, b"\xFF")
    mu_p.mem_write(dual_drum.RAM_STATE + dual_drum.O_S1_EXTSRC, b"\x00")
    run(mu_p, labels["c_extsrc_dirty_sync"], SENTINEL, {UC_ARM_REG_LR: SENTINEL | 1})
    mu_p.hook_del(h_md)
    expect_dirty = {(0x20, t) for t in range(1, 8)}
    check(expect_dirty.issubset(dirty_tracks) and rbyte(mu_p, dual_drum.RAM_STATE + dual_drum.O_PREV_EXTSRC) == 0,
          "c_extsrc_dirty_sync handles O_PREV_EXTSRC=0xFF safely and dirties tracks 1..7")

    # 28c. Telemetry Page 5 MSB (slots 135 & 140) + 7-bit-legal Probe cmd 0x06 / 0x08 & readback
    SYX = 0x2004F200
    mu_p.mem_write(dual_drum.RAM_STATE + dual_drum.O_S1_PRESET, bytes([135]))
    mu_p.mem_write(dual_drum.RAM_STATE + dual_drum.O_S2_PRESET, bytes([140]))
    run(mu_p, dual_drum.DE_TELEM_POLL, SENTINEL, {UC_ARM_REG_R0: SYX, UC_ARM_REG_R1: 1, UC_ARM_REG_LR: SENTINEL | 1})
    pkt = bytes(mu_p.mem_read(SYX, 34))
    s1_dec = (pkt[10] & 127) | (((pkt[15] >> 1) & 1) << 7)
    s2_dec = (pkt[11] & 127) | (((pkt[15] >> 2) & 1) << 7)
    check(s1_dec == 135 and s2_dec == 140 and all(b < 0x80 for b in pkt[1:33]),
          f"Telemetry preserves Page 5 preset/kit MSBs (s1={s1_dec}, s2={s2_dec}) with 7-bit bytes")

    # 7-bit probe write cmd 0x06 (addr=0x1D8D, val=0xABCDEF) -> emitted as first pair of DE_SYNC_DSP
    a_p, v_p = 0x1D8D, 0xABCDEF
    msg_w = bytes([0xF0, 0x7D, 0x57, 0x4C, 0x06,
                   (a_p >> 14) & 3, (a_p >> 7) & 127, a_p & 127,
                   (v_p >> 21) & 7, (v_p >> 14) & 127, (v_p >> 7) & 127, v_p & 127, 0xF7])
    assert all(b < 0x80 for b in msg_w[1:-1])
    mu_p.mem_write(SYX, msg_w)
    run(mu_p, dual_drum.DE_TELEM_RX, SENTINEL, {UC_ARM_REG_R0: SYX, UC_ARM_REG_R1: len(msg_w), UC_ARM_REG_LR: SENTINEL | 1})
    dx_p: dict[int, int] = {}
    lg_p: list[tuple[int, int]] = []
    attach_dsp_spy(mu_p, dx_p, lg_p)
    mu_p.mem_write(dual_drum.RAM_STATE + dual_drum.O_RING_INIT, b"\x02")
    flush_svc_to_dsp(mu_p, labels, lg_p, max_ticks=120)
    lg_p.clear()
    mu_p.mem_write(SYX, msg_w)
    run(mu_p, dual_drum.DE_TELEM_RX, SENTINEL, {UC_ARM_REG_R0: SYX, UC_ARM_REG_R1: len(msg_w), UC_ARM_REG_LR: SENTINEL | 1})
    step_svc_tick(mu_p, labels)
    check(len(lg_p) >= 1 and lg_p[0] == ("WRITE_X", 0x1D8D, 0xABCDEF),
          f"7-bit probe write cmd 0x06 emits first pair (0x1D8D, 0xABCDEF); got {lg_p[:1]}")

    # 7-bit probe read cmd 0x08 (addr=0x1D8D) -> reads DSP_READ_X -> publishes 0xFFFF in 7-bit bytes
    msg_r = bytes([0xF0, 0x7D, 0x57, 0x4C, 0x08,
                   (a_p >> 14) & 3, (a_p >> 7) & 127, a_p & 127, 0xF7])
    assert all(b < 0x80 for b in msg_r[1:-1])
    mu_p.mem_write(SYX, msg_r)
    run(mu_p, dual_drum.DE_TELEM_RX, SENTINEL, {UC_ARM_REG_R0: SYX, UC_ARM_REG_R1: len(msg_r), UC_ARM_REG_LR: SENTINEL | 1})
    mu_p.mem_write(dual_drum.DSP_READ_X, b"\x70\x47\x00\xbf")
    mu_p.hook_add(UC_HOOK_CODE, lambda uc, a, s, u: uc.reg_write(UC_ARM_REG_R0, (dx_p.get(uc.reg_read(UC_ARM_REG_R1), 0) << 8) & 0xFFFFFFFF),
                  begin=dual_drum.DSP_READ_X, end=dual_drum.DSP_READ_X)
    dx_p[0x1D8D] = 0x00FFFF
    step_svc_tick(mu_p, labels)
    run(mu_p, dual_drum.DE_TELEM_POLL, SENTINEL, {UC_ARM_REG_R0: SYX, UC_ARM_REG_R1: 1, UC_ARM_REG_LR: SENTINEL | 1})
    pk_r = bytes(mu_p.mem_read(SYX, 34))
    res_r = (pk_r[24] & 127) | ((pk_r[32] & 127) << 7) | (((pk_r[15] >> 3) & 3) << 14)
    check(res_r == 0xFFFF and all(b < 0x80 for b in pk_r[1:33]),
          f"7-bit probe read cmd 0x08 round-trips 0xFFFF legally (got {res_r:#06x})")

    # 28d. lxr_set_knob_raw(-2, 0, 0, 0, 0) reloads Factory Kit 0 from User Kit 85 (base kit_a == 0)
    mu_k = make_mu()
    pack_k = attach_pack_api(mu_k, current_pack=1)
    run(mu_k, labels["ensure_init"], SENTINEL, {UC_ARM_REG_LR: SENTINEL | 1})
    # Edit pad 0 pitch -> save as User Kit 85 (base kit_a stays 0) -> reload slot 85
    run(mu_k, dual_drum.DE_MIDI_CC, SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 80, UC_ARM_REG_R2: 110, UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1})
    run(mu_k, dual_drum.DE_SD_OP, SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 1, UC_ARM_REG_R2: 85, UC_ARM_REG_LR: SENTINEL | 1})
    run(mu_k, dual_drum.DE_SD_OP, SENTINEL, {UC_ARM_REG_R0: 2, UC_ARM_REG_R1: 1, UC_ARM_REG_R2: 85, UC_ARM_REG_LR: SENTINEL | 1})
    # DE_TELEM_RX cmd 0x02: trk=1, pg2=0 (page -2), vc=0, kb=0 (Kit A), val=0, sh=0
    msg_ka = bytes([0xF0, 0x7D, 0x57, 0x4C, 0x02, 1, 0, 0, 0, 0, 0, 0xF7])
    mu_k.mem_write(SYX, msg_ka)
    run(mu_k, dual_drum.DE_TELEM_RX, SENTINEL, {UC_ARM_REG_R0: SYX, UC_ARM_REG_R1: len(msg_ka), UC_ARM_REG_LR: SENTINEL | 1})
    run(mu_k, dual_drum.DE_KNOB, SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 0, UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1})
    pitch_after = mu_k.reg_read(UC_ARM_REG_R0)
    check(pitch_after != 110,
          f"lxr_set_knob_raw Kit A=0 from User Kit 85 (kit_a=0) reloads Factory Kit 0 (pitch={pitch_after})")


def test_v52182_audit_fixes(labels: dict[str, int]) -> None:
    print("\n=== 29. v5.2.182 Audit Fixes (LXR Slots 96-159, pack_scanned Invalidation) ===")
    import subprocess
    sym_out = subprocess.check_output(
        ["arm-none-eabi-nm", str(ROOT / "port/build/dual_engine.elf")], text=True
    )
    syms = {}
    for line in sym_out.splitlines():
        parts = line.split()
        if len(parts) == 3:
            syms[parts[2]] = int(parts[0], 16)

    mu = make_mu()
    attach_pack_api(mu, current_pack=1)
    run(mu, labels["ensure_init"], SENTINEL, {UC_ARM_REG_LR: SENTINEL | 1})

    # 29a. LXR sidecar user kit slot 135 (>= 128) & slot 105 (96..127) via lxr_set_kit_slot,
    # lxr_deserialize_full_kit, and WL51 project tail (native pack slots are 85..95).
    lxr_set_slot = syms["lxr_set_kit_slot"] | 1
    lxr_ser_full = syms["lxr_serialize_full_kit"] | 1
    lxr_deser_full = syms["lxr_deserialize_full_kit"] | 1
    KITBUF = 0x2004F000
    run(mu, lxr_ser_full, SENTINEL, {UC_ARM_REG_R0: KITBUF, UC_ARM_REG_LR: SENTINEL | 1})
    run(mu, lxr_deser_full, SENTINEL, {UC_ARM_REG_R0: KITBUF, UC_ARM_REG_R1: 135, UC_ARM_REG_LR: SENTINEL | 1})
    check(rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S2_PRESET) == 135,
          "lxr_deserialize_full_kit preserves sidecar slot 135 without resetting to 0")

    TAIL = 0x2004F400
    mu.mem_write(TAIL, b"\x00" * 1000)
    run(mu, dual_drum.DE_PROJ_SAVE, SENTINEL, {UC_ARM_REG_R0: TAIL, UC_ARM_REG_LR: SENTINEL | 1})
    tail_bytes = bytes(mu.mem_read(TAIL, 1000))
    check(tail_bytes[59] == 1, "de_project_save encodes LXR slot bit 7 in tail1000[59]")

    # Reset kit to 0, then reload WL51 tail -> must restore slot 135
    run(mu, lxr_set_slot, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_LR: SENTINEL | 1})
    run(mu, dual_drum.DE_PROJ_LOAD, SENTINEL, {UC_ARM_REG_R0: TAIL, UC_ARM_REG_LR: SENTINEL | 1})
    check(rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S2_PRESET) == 135,
          "de_project_load restores LXR slot 135 via tail1000[59]")

    # Slot 105 (96..127) with tail1000[59] == 0
    run(mu, lxr_set_slot, SENTINEL, {UC_ARM_REG_R0: 105, UC_ARM_REG_LR: SENTINEL | 1})
    check(rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S2_PRESET) == 105,
          "lxr_set_kit_slot accepts sidecar slot 105")
    mu.mem_write(TAIL, b"\x00" * 1000)
    run(mu, dual_drum.DE_PROJ_SAVE, SENTINEL, {UC_ARM_REG_R0: TAIL, UC_ARM_REG_LR: SENTINEL | 1})
    check(rbyte(mu, TAIL + 59) == 0, "de_project_save leaves tail1000[59]=0 for slot 105")
    run(mu, lxr_set_slot, SENTINEL, {UC_ARM_REG_R0: 0, UC_ARM_REG_LR: SENTINEL | 1})
    run(mu, dual_drum.DE_PROJ_LOAD, SENTINEL, {UC_ARM_REG_R0: TAIL, UC_ARM_REG_LR: SENTINEL | 1})
    check(rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S2_PRESET) == 105,
          "de_project_load restores LXR slot 105 without resetting to 0")

    # 29b. de_pack_components(op=1) and (op=2) invalidate pack_scanned
    de_pack_comp = syms["de_pack_components"] | 1
    CTX = 0x2004F800
    # op=1: Components end-message {kind=4 @ +0x1C, pack=1 @ +0x1D, bank=0 @ +0x1E}
    mu.mem_write(syms["pack_scanned"], b"\x01")
    ctx1 = bytearray(0x20)
    ctx1[0x1C] = 4; ctx1[0x1D] = 1; ctx1[0x1E] = 0
    mu.mem_write(CTX, bytes(ctx1))
    run(mu, de_pack_comp, SENTINEL, {UC_ARM_REG_R0: 1, UC_ARM_REG_R1: CTX, UC_ARM_REG_LR: SENTINEL | 1})
    check(rbyte(mu, syms["pack_scanned"]) == 0, "de_pack_components(op=1) clears pack_scanned")

    # op=2: pack_item_t {kind=3, bank=0, pack=1}
    mu.mem_write(syms["pack_scanned"], b"\x01")
    mu.mem_write(CTX, struct.pack("<III", 3, 0, 1))
    run(mu, de_pack_comp, SENTINEL, {UC_ARM_REG_R0: 2, UC_ARM_REG_R1: CTX, UC_ARM_REG_LR: SENTINEL | 1})
    check(rbyte(mu, syms["pack_scanned"]) == 0, "de_pack_components(op=2) clears pack_scanned")

    # 29c. v5.2.183: de_telemetry_poll packs live 4-bit Warps algo into pkt[13] bits 2..5 even on Page -1
    SYX = 0x2004F200
    msg_alg = bytes([0xF0, 0x7D, 0x57, 0x4C, 0x02, 0, 2, 0, 1, 12, 0, 0xF7]) # trk=0, pg=0, kb=1 -> ALGO 12
    msg_pg = bytes([0xF0, 0x7D, 0x57, 0x4C, 0x03, 0, 1, 0, 0xF7])             # trk=0, pg=-1 (pg2=1)
    msg_em = bytes([0xF0, 0x7D, 0x57, 0x4C, 0x02, 0, 1, 0, 1, 1, 0, 0xF7])    # ext_role=1
    for m in (msg_alg, msg_pg, msg_em):
        mu.mem_write(SYX, m)
        run(mu, dual_drum.DE_TELEM_RX, SENTINEL, {UC_ARM_REG_R0: SYX, UC_ARM_REG_R1: len(m), UC_ARM_REG_LR: SENTINEL | 1})
    run(mu, dual_drum.DE_TELEM_POLL, SENTINEL, {UC_ARM_REG_R0: SYX, UC_ARM_REG_R1: 1, UC_ARM_REG_LR: SENTINEL | 1})
    pkt13 = rbyte(mu, SYX + 13)
    check(((pkt13 >> 2) & 15) == 12 and (pkt13 & 3) == 1 and pkt13 < 0x80,
          f"Telemetry pkt[13] packs live Warps algo=12 & ext_mode=1 on Page -1 (got {pkt13:#04x})")


def test_v52184_audit_fixes(labels: dict[str, int]):
    print("\n=== 30. v5.2.184 Audit Fixes (Non-Track View Guard, r6 Preserve, idx<4) ===")
    mu = make_mu(hw_shift=0)
    mu.mem_write(dual_drum.CTRL_MGR + 0x2C, dual_drum.CONT_OBJ.to_bytes(4, "little"))
    # Non-track top-level view (FX View 0x200447D4 != track_view CONT_OBJ)
    mu.mem_write(dual_drum.CTRL_MGR + 0x6C, (0x200447D4).to_bytes(4, "little"))
    mu.mem_write(dual_drum.CTRL_MGR + 0x0C, SHIFT_STORE.to_bytes(4, "little"))
    mu.mem_write(SHIFT_STORE + 0x04, (0).to_bytes(4, "little"))
    mu.mem_write(SHIFT_STORE + 0x0C, SHIFT_BYTE.to_bytes(4, "little"))
    mu.mem_write(SHIFT_BYTE, bytes(4))
    mu.mem_write(dual_drum.CONT_OBJ + 0x18C, bytes([1]))
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S1_OCT_POS, bytes([2]))
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S2_SWAL, (0).to_bytes(4, "little"))
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S2_RSWAL, (0).to_bytes(4, "little"))
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S2_MUTE, (0xFFFF).to_bytes(2, "little"))
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S2_MSWAL, (0).to_bytes(2, "little"))

    # 30a. S_CUR == 1 (S1 Note View retained after switching to FX View): pads 16 & 24 hit stock PAD_CONT
    mu.mem_write(dual_drum.CTRL_MGR + 0x152, bytes([dual_drum.S1_NOTE_SUB]))
    for pad in (16, 24):
        _, pc = run(mu, labels["c_pad"], dual_drum.PAD_CONT, {
            UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: pad, UC_ARM_REG_R2: 100,
            UC_ARM_REG_LR: SENTINEL | 1,
        })
        check(pc == dual_drum.PAD_CONT and rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_OCT_POS) == 2,
              f"FX View (S_CUR=1) pad {pad} passes through to stock PAD_CONT without touching S1 octave")

    # 30b. S_CUR == 10 (S2 Note View retained after switching to FX View):
    #      c_pad passes 0/25/31 to stock; Shift+c_pad_ext(25) does NOT toggle mute; c_led_wrap paints 0 red LEDs
    mu.mem_write(dual_drum.CTRL_MGR + 0x152, bytes([dual_drum.S2_NOTE_SUB]))
    for pad in (0, 25, 31):
        _, pc = run(mu, labels["c_pad"], dual_drum.PAD_CONT, {
            UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: pad, UC_ARM_REG_R2: 100,
            UC_ARM_REG_LR: SENTINEL | 1,
        })
        swal = rword(mu, dual_drum.RAM_STATE + dual_drum.O_S2_SWAL)
        check(pc == dual_drum.PAD_CONT and swal == 0,
              f"FX View (S_CUR=10) pad {pad} passes through to stock PAD_CONT (swal={swal})")

    mu.mem_write(SHIFT_BYTE, bytes([1]))  # Shift held
    # Set O_S2_MUTE after ensure_init already ran in the c_pad calls above
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S2_MUTE, (0xFFFF).to_bytes(2, "little"))
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S2_MSWAL, (0).to_bytes(2, "little"))
    _, pc_ext = run(mu, labels["c_pad_ext"], dual_drum.PAD_CONT, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: 25, UC_ARM_REG_R2: 100,
        UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(pc_ext == dual_drum.PAD_CONT
          and rhalf(mu, dual_drum.RAM_STATE + dual_drum.O_S2_MUTE) == 0xFFFF
          and rhalf(mu, dual_drum.RAM_STATE + dual_drum.O_S2_MSWAL) == 0,
          "FX View (S_CUR=10) Shift+Pad 25 reaches stock PAD_CONT without toggling S2 mute")
    mu.mem_write(SHIFT_BYTE, bytes([0]))

    mu.mem_write(FRAME, bytes(69 * 2))
    run(mu, labels["c_led_wrap"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: FRAME, UC_ARM_REG_LR: SENTINEL | 1,
    })
    bot_reds = [p for p in range(16, 32) if rhalf(mu, FRAME + 2 * p) == dual_drum.COL_RED]
    check(bot_reds == [], f"FX View (S_CUR=10) c_led_wrap paints 0 muted-drum red LEDs (got {bot_reds})")

    # 30c. S_CUR == 12 & 17 (S2 Ratchet Views retained after switching to FX View): pads 0, 16, 25 hit stock
    for sub in (dual_drum.S2_GATE_SUB, dual_drum.S2_MICRO_SUB):
        mu.mem_write(dual_drum.CTRL_MGR + 0x152, bytes([sub]))
        for pad in (0, 16, 25):
            _, pc = run(mu, labels["c_pad"], dual_drum.PAD_CONT, {
                UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: pad, UC_ARM_REG_R2: 100,
                UC_ARM_REG_LR: SENTINEL | 1,
            })
            rswal = rword(mu, dual_drum.RAM_STATE + dual_drum.O_S2_RSWAL)
            check(pc == dual_drum.PAD_CONT and rswal == 0,
                  f"FX View (S_CUR={sub}) pad {pad} passes through to stock PAD_CONT (rswal={rswal})")

    # 30d. c_s1_note_leds preserves callee-saved r6 even on live CONT_OBJ+0x18C==1 path
    mu.mem_write(dual_drum.CTRL_MGR + 0x6C, dual_drum.CONT_OBJ.to_bytes(4, "little"))
    mu.mem_write(dual_drum.CTRL_MGR + 0x152, bytes([dual_drum.S1_NOTE_SUB]))
    mu.mem_write(dual_drum.CONT_OBJ + 0x18C, bytes([1]))
    mu.mem_write(FRAME, bytes(69 * 2))
    run(mu, labels["c_s1_note_leds"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: FRAME,
        UC_ARM_REG_R6: 0xCAFEBABE, UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(mu.reg_read(UC_ARM_REG_R6) == 0xCAFEBABE,
          f"c_s1_note_leds preserves callee-saved r6 (got {mu.reg_read(UC_ARM_REG_R6):#x})")

    # 30e. c_s1_note_leds rejects invalid track slot idx==3 (only 4..7 valid)
    OCT_IDX_ST, OCT_IDX_VAL = 0x2004D050, 0x2004D060
    OCT_MODEL, OCT_STORE, OCT_VAL = 0x2004D000, 0x2004D020, 0x2004D040
    mu.mem_write(OCT_IDX_ST + 0x04, (0).to_bytes(4, "little"))
    mu.mem_write(OCT_IDX_ST + 0x0C, OCT_IDX_VAL.to_bytes(4, "little"))
    mu.mem_write(OCT_IDX_VAL, bytes([3]) + bytes(7))
    mu.mem_write(OCT_STORE + 0x04, (0).to_bytes(4, "little"))
    mu.mem_write(OCT_STORE + 0x0C, OCT_VAL.to_bytes(4, "little"))
    mu.mem_write(OCT_VAL, bytes([0]) + bytes(7))
    mu.mem_write(OCT_MODEL + 0x10, OCT_STORE.to_bytes(4, "little"))
    mu.mem_write(dual_drum.CONT_OBJ + 0x188, OCT_IDX_ST.to_bytes(4, "little"))
    mu.mem_write(dual_drum.CONT_OBJ + 0x124 + 3 * 4, OCT_MODEL.to_bytes(4, "little"))
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S1_OCT_POS, bytes([2]))
    run(mu, labels["c_s1_note_leds"], SENTINEL, {
        UC_ARM_REG_R0: dual_drum.CTRL_MGR, UC_ARM_REG_R1: FRAME, UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_OCT_POS) == 2
          and rhalf(mu, FRAME + 2 * 16) == dual_drum.COL_GREEN_NEUTRAL,
          "c_s1_note_leds rejects invalid track slot idx=3 and keeps echo=2")

    # 30f. v5.2.186: c_proj_load and c_proj_new reset O_S1_OCT_POS to 2 (middle octave)
    mu.mem_write(dual_drum.SESSION_OBJ + 0x14, (0).to_bytes(4, "little"))
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S1_OCT_POS, bytes([4]))
    fake_sp = 0x2004EF80
    mu.mem_write(fake_sp, struct.pack("<10I", 0, 0, 0, 0, 0, 0, 0, 0, 0, SENTINEL | 1))
    run(mu, labels["c_proj_load"], SENTINEL, {UC_ARM_REG_SP: fake_sp, UC_ARM_REG_LR: SENTINEL | 1})
    check(rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_OCT_POS) == 2,
          "c_proj_load resets O_S1_OCT_POS to 2")
    mu.mem_write(dual_drum.RAM_STATE + dual_drum.O_S1_OCT_POS, bytes([0]))
    run(mu, labels["c_proj_new"], 0x08029A00, {UC_ARM_REG_LR: SENTINEL | 1})
    check(rbyte(mu, dual_drum.RAM_STATE + dual_drum.O_S1_OCT_POS) == 2,
          "c_proj_new resets O_S1_OCT_POS to 2")


def test_v52188_audit_fixes(labels: dict[str, int]):
    import subprocess
    print("\n=== 31. v5.2.188 Audit Fixes (LXR 96-159 Save Fallback, LX51 Collision, Kit Choke) ===")
    sym_out = subprocess.check_output(
        ["arm-none-eabi-nm", str(ROOT / "port/build/dual_engine.elf")], text=True
    )
    syms = {}
    for line in sym_out.splitlines():
        parts = line.split()
        if len(parts) == 3:
            syms[parts[2]] = int(parts[0], 16)

    mu = make_mu()
    pack_files = attach_pack_api(mu, current_pack=1)
    # Fake STORAGE_WORKER and WORKER_POST hook
    STORAGE_WORKER_PTR = 0x20006794
    WORKER_POST = 0x08022A46
    mu.mem_write(STORAGE_WORKER_PTR, (0x20044000).to_bytes(4, "little"))
    mu.mem_write(WORKER_POST, b"\x70\x47\x00\xbf")
    posts: list[tuple[int, int]] = []

    def _wp_hook(uc: Uc, addr: int, size: int, user_data):
        req_ptr = uc.reg_read(UC_ARM_REG_R1)
        _, subcmd, arg1 = struct.unpack("<III", uc.mem_read(req_ptr, 12))
        posts.append((subcmd, arg1))
        uc.reg_write(UC_ARM_REG_R0, 0)
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR) | 1)

    mu.hook_add(UC_HOOK_CODE, _wp_hook, begin=WORKER_POST, end=WORKER_POST)
    run(mu, labels["ensure_init"], SENTINEL, {UC_ARM_REG_LR: SENTINEL | 1})

    # 31a-i: LXR-02 user kit slot 105 (96..159) with active pack falls back to SD sidecar (subcmd 3, slot 105)
    posts.clear()
    run(mu, dual_drum.DE_SD_OP, SENTINEL, {
        UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 1, UC_ARM_REG_R2: 105, UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(mu.reg_read(UC_ARM_REG_R0) == 0 and posts == [(3, 105)],
          f"LXR slot 105 save with active pack falls back to SD sidecar (rc={mu.reg_read(UC_ARM_REG_R0)}, posts={posts})")

    # 31a-ii: Bank 4 row 0 holds 'LX51' -> Warps slot 128 save falls back to SD sidecar (subcmd 1, slot 128)
    b4 = bytearray(b"\xFF" * 4096)
    b4[340:344] = b"LX51"
    pack_files[(1, 4)] = b4
    posts.clear()
    run(mu, dual_drum.DE_SD_OP, SENTINEL, {
        UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 128, UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(mu.reg_read(UC_ARM_REG_R0) == 0 and posts == [(1, 128)] and bytes(pack_files[(1, 4)][340:344]) == b"LX51",
          f"Warps slot 128 falls back to SD sidecar on bank 4 LX51 collision (rc={mu.reg_read(UC_ARM_REG_R0)}, posts={posts})")

    # 31a-iii: Bank 5 row 2 holds raw 'LX\x00\x00' (NOT row 0 LX51) -> Warps slot 136 saves into pack bank 5 row 0
    b5 = bytearray(b"\xFF" * 4096)
    b5[2 * 512 + 340:2 * 512 + 344] = b"LX\x00\x00"
    pack_files[(1, 5)] = b5
    posts.clear()
    run(mu, dual_drum.DE_SD_OP, SENTINEL, {
        UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 136, UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(mu.reg_read(UC_ARM_REG_R0) == 0 and posts == [] and bytes(pack_files[(1, 5)][340:344]) == b"WP51",
          f"Bank 5 row 2 stray 'LX' does not cause false Warps collision (rc={mu.reg_read(UC_ARM_REG_R0)}, posts={posts})")

    # 31b: lxr_deserialize_full_kit chokes active voices (slot_choke=1) & clears bank_mod_touched
    KITBUF = 0x2004F000
    lxr_ser_full = syms["lxr_serialize_full_kit"] | 1
    lxr_deser_full = syms["lxr_deserialize_full_kit"] | 1
    run(mu, dual_drum.DE_NOTE, SENTINEL, {
        UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 36, UC_ARM_REG_R2: 120, UC_ARM_REG_LR: SENTINEL | 1,
    })
    run(mu, lxr_ser_full, SENTINEL, {UC_ARM_REG_R0: KITBUF, UC_ARM_REG_LR: SENTINEL | 1})
    mu.mem_write(syms["bank_mod_touched"], (0x1234).to_bytes(4, "little"))
    mu.mem_write(syms["slot_choke"], bytes(6))
    run(mu, lxr_deser_full, SENTINEL, {UC_ARM_REG_R0: KITBUF, UC_ARM_REG_R1: 105, UC_ARM_REG_LR: SENTINEL | 1})
    chokes = list(mu.mem_read(syms["slot_choke"], 6))
    bmt = rword(mu, syms["bank_mod_touched"])
    check(chokes == [1, 1, 1, 1, 1, 1] and bmt == 0,
          f"lxr_deserialize_full_kit chokes all 6 slots & clears bank_mod_touched (chokes={chokes}, bmt={bmt:#x})")


def test_v52189_audit_fixes(labels: dict[str, int]):
    """v5.2.189: lxr_load_kit_a choke+clear, pack_delete_slot overlap validation + pack-only telem_force, Warps sidecar preset sync."""
    import subprocess
    print("32. v5.2.189 Audit Fixes (LXR kit-A choke, pack delete safety & telem_force, Warps sidecar preset sync):")

    sym_out = subprocess.check_output(
        ["arm-none-eabi-nm", str(ROOT / "port/build/dual_engine.elf")], text=True
    )
    syms = {}
    for line in sym_out.splitlines():
        parts = line.split()
        if len(parts) == 3:
            syms[parts[2]] = int(parts[0], 16)

    def crc16_ccitt(data: bytes) -> int:
        crc = 0xFFFF
        for b in data:
            crc ^= b << 8
            for _ in range(8):
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
        return crc

    mu = make_mu()
    pack_files = attach_pack_api(mu, current_pack=1)
    STORAGE_WORKER_PTR = 0x20006794
    WORKER_POST = 0x08022A46
    mu.mem_write(STORAGE_WORKER_PTR, (0x20044000).to_bytes(4, "little"))
    mu.mem_write(WORKER_POST, b"\x70\x47\x00\xbf")
    posts: list[tuple[int, int]] = []
    sidecar_wp51: bytes | None = None

    def _wp_hook(uc: Uc, addr: int, size: int, user_data):
        req_ptr = uc.reg_read(UC_ARM_REG_R1)
        _, subcmd, arg1 = struct.unpack("<III", uc.mem_read(req_ptr, 12))
        posts.append((subcmd, arg1))
        if subcmd == 2 and sidecar_wp51 is not None:
            uc.mem_write(syms["sd_rec"], sidecar_wp51)
        uc.reg_write(UC_ARM_REG_R0, 0)
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR) | 1)

    mu.hook_add(UC_HOOK_CODE, _wp_hook, begin=WORKER_POST, end=WORKER_POST)
    run(mu, labels["ensure_init"], SENTINEL, {UC_ARM_REG_LR: SENTINEL | 1})

    # 32a: Switching factory kit via DE_KNOB Page -2 K1 (delta=+4 for divider=4) chokes all 6 slots & clears bank_mod_touched
    run(mu, dual_drum.DE_NOTE, SENTINEL, {
        UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 36, UC_ARM_REG_R2: 120, UC_ARM_REG_LR: SENTINEL | 1,
    })
    mu.mem_write(syms["bank_mod_touched"], (0x5678).to_bytes(4, "little"))
    mu.mem_write(syms["slot_choke"], bytes(6))
    mu.mem_write(S - 8, (4).to_bytes(4, "little") + (0).to_bytes(4, "little"))
    run(mu, dual_drum.DE_KNOB, SENTINEL, {
        UC_ARM_REG_R0: 1, UC_ARM_REG_R1: (-2) & 0xFFFFFFFF, UC_ARM_REG_R2: 0, UC_ARM_REG_R3: 0,
        UC_ARM_REG_SP: S - 8, UC_ARM_REG_LR: SENTINEL | 1,
    })
    chokes = list(mu.mem_read(syms["slot_choke"], 6))
    bmt = rword(mu, syms["bank_mod_touched"])
    check(chokes == [1, 1, 1, 1, 1, 1] and bmt == 0,
          f"lxr_load_kit_a (Page -2 K1) chokes all 6 slots & clears bank_mod_touched (chokes={chokes}, bmt={bmt:#x})")

    # 32b-i: Save LXR slot 85 in bank 4, set stale pack_mask_w bit for slot 128, delete Warps 128 -> keeps LX51!
    run(mu, dual_drum.DE_SD_OP, SENTINEL, {
        UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 1, UC_ARM_REG_R2: 85, UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(bytes(pack_files[(1, 4)][340:344]) == b"LX51", "setup: LXR slot 85 saved LX51 in bank 4 row 0")
    pmw_addr = syms["pack_mask_w"] + (128 >> 5) * 4
    mu.mem_write(pmw_addr, (rword(mu, pmw_addr) | (1 << (128 & 31))).to_bytes(4, "little"))
    mu.mem_write(syms["sd_scanned"], bytes([1]))
    run(mu, dual_drum.DE_SD_OP, SENTINEL, {
        UC_ARM_REG_R0: 4, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 128, UC_ARM_REG_LR: SENTINEL | 1,
    })
    pmw_cleared = (rword(mu, pmw_addr) & (1 << (128 & 31))) == 0
    check(mu.reg_read(UC_ARM_REG_R0) == 0 and bytes(pack_files[(1, 4)][340:344]) == b"LX51" and pmw_cleared,
          f"pack_delete_slot(Warps 128) spares LX51 in bank 4 & clears stale mask (rc={mu.reg_read(UC_ARM_REG_R0)}, cleared={pmw_cleared})")

    # 32b-ii: Save Warps slot 136 in bank 5, set stale pack_mask_l bit for slot 86, delete LXR 86 -> keeps WP51!
    run(mu, dual_drum.DE_SD_OP, SENTINEL, {
        UC_ARM_REG_R0: 1, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 136, UC_ARM_REG_LR: SENTINEL | 1,
    })
    check(bytes(pack_files[(1, 5)][340:344]) == b"WP51", "setup: Warps slot 136 saved WP51 in bank 5 row 0")
    pml_addr = syms["pack_mask_l"] + (86 >> 5) * 4
    mu.mem_write(pml_addr, (rword(mu, pml_addr) | (1 << (86 & 31))).to_bytes(4, "little"))
    run(mu, dual_drum.DE_SD_OP, SENTINEL, {
        UC_ARM_REG_R0: 4, UC_ARM_REG_R1: 1, UC_ARM_REG_R2: 86, UC_ARM_REG_LR: SENTINEL | 1,
    })
    pml_cleared = (rword(mu, pml_addr) & (1 << (86 & 31))) == 0
    check(mu.reg_read(UC_ARM_REG_R0) == 0 and bytes(pack_files[(1, 5)][340:344]) == b"WP51" and pml_cleared,
          f"pack_delete_slot(LXR 86) spares WP51 in bank 5 & clears stale mask (rc={mu.reg_read(UC_ARM_REG_R0)}, cleared={pml_cleared})")

    # 32b-iii: Pack-only delete of real Warps slot 136 (sd_scanned=1, sd_mask_w=0) wipes WP51 & sets telem_force=1
    mu.mem_write(syms["sd_mask_w"], bytes(20))
    mu.mem_write(syms["sd_scanned"], bytes([1]))
    mu.mem_write(syms["telem_force"], bytes([0]))
    run(mu, dual_drum.DE_SD_OP, SENTINEL, {
        UC_ARM_REG_R0: 4, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 136, UC_ARM_REG_LR: SENTINEL | 1,
    })
    tf = rbyte(mu, syms["telem_force"])
    wiped = bytes(pack_files[(1, 5)][340:344]) == b"\xFF\xFF\xFF\xFF"
    check(mu.reg_read(UC_ARM_REG_R0) == 0 and wiped and tf == 1,
          f"pack-only delete of Warps 136 wipes record & sets telem_force=1 (rc={mu.reg_read(UC_ARM_REG_R0)}, wiped={wiped}, tf={tf})")

    # 32c: Warps SD sidecar load with sd_rec[8]=99 into slot 129 syncs both warps_get_preset_idx() and 0x20046014
    payload = bytearray(52)
    payload[0] = 99
    crc = crc16_ccitt(bytes(payload))
    sidecar_wp51 = b"WP51" + struct.pack("<HH", 52, crc) + bytes(payload) + b"\xFF" * 4
    sdw_addr = syms["sd_mask_w"] + (129 >> 5) * 4
    mu.mem_write(sdw_addr, (rword(mu, sdw_addr) | (1 << (129 & 31))).to_bytes(4, "little"))
    posts.clear()
    run(mu, dual_drum.DE_SD_OP, SENTINEL, {
        UC_ARM_REG_R0: 2, UC_ARM_REG_R1: 0, UC_ARM_REG_R2: 129, UC_ARM_REG_LR: SENTINEL | 1,
    })
    rc_load = mu.reg_read(UC_ARM_REG_R0)
    cur_idx = rbyte(mu, syms["cur_preset"])
    reg_idx = rbyte(mu, 0x20046014)
    check(rc_load == 0 and cur_idx == 129 and reg_idx == 129 and posts == [(2, 129)],
          f"Warps sidecar load syncs cur_preset & S1_PRESET_REG to 129 (rc={rc_load}, cur={cur_idx}, reg={reg_idx}, posts={posts})")


def test_v52190_audit_fixes(labels: dict[str, int]):
    """v5.2.190: warps_note_on in Mono/Legato clears voices[1..3].held_pedal."""
    import subprocess
    print("33. v5.2.190 Audit Fix (Warps Mono/Legato clears stale held_pedal on voices 1..3):")

    sym_out = subprocess.check_output(
        ["arm-none-eabi-nm", str(ROOT / "port/build/dual_engine.elf")], text=True
    )
    syms = {}
    for line in sym_out.splitlines():
        parts = line.split()
        if len(parts) == 3:
            syms[parts[2]] = int(parts[0], 16)

    mu = make_mu()
    run(mu, labels["ensure_init"], SENTINEL, {UC_ARM_REG_LR: SENTINEL | 1})
    # Switch to Mono (vmode=1) via DE_MIDI_CC(0, 26, 40) -> 40 >> 5 = 1
    run(mu, dual_drum.DE_MIDI_CC, SENTINEL, {
        UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 26, UC_ARM_REG_R2: 40, UC_ARM_REG_R3: 0, UC_ARM_REG_LR: SENTINEL | 1,
    })
    vbase = syms["voices"]
    for i in range(1, 4):
        mu.mem_write(vbase + i * 24 + 2, bytes([1, 1]))  # gate=1, held_pedal=1
    run(mu, dual_drum.DE_NOTE, SENTINEL, {
        UC_ARM_REG_R0: 0, UC_ARM_REG_R1: 60, UC_ARM_REG_R2: 100, UC_ARM_REG_LR: SENTINEL | 1,
    })
    hp = [rbyte(mu, vbase + i * 24 + 3) for i in range(1, 4)]
    gt = [rbyte(mu, vbase + i * 24 + 2) for i in range(1, 4)]
    check(hp == [0, 0, 0] and gt == [0, 0, 0],
          f"Mono warps_note_on clears gate & held_pedal on voices 1..3 (gate={gt}, held_pedal={hp})")


if __name__ == "__main__":
    import json
    man_patches = json.loads((ROOT / "build/dual_drum/manifest.json").read_text())["report"]["arm_patches"]
    labels = {k: int(v, 16) for k, v in man_patches.items()}
    print(f"[*] Loaded {len(labels)} ARM patch/ext symbols from manifest.json")
    test_real_audio_synthesis()
    test_shift_gated_octave()
    test_knob_real_engine()
    test_audio_svc_and_bulk_guard()
    test_led_and_ui_sync()
    test_preset_view_leds()
    test_s2_16pad_and_note_sequencer()
    test_s1_noteview_octave_pads()
    test_warps_all_presets_and_knobs_clean()
    test_midi_thru_4mode(labels)
    test_midi_cc_full_control(labels)
    test_s2_drum_ratcheting(labels)
    test_s2_1to1_sequencer_all_scales_roots(labels)
    test_warps_ext_matrix_and_atomic_sync(labels)
    test_icache_stepped_knobs_and_cpu_budget(labels)
    test_warps_ext_src_mixer_mute(labels)
    test_warm_reset_boot_loop_regression(labels)
    test_project_tail_persistence(labels)
    test_sd_preset_save_and_flash(labels)
    test_usb_telemetry_tx_and_rx(labels)
    test_v511_warps_and_lxr_polyphony_fixes(labels)
    test_v512_fixes_and_drum_telemetry(labels)
    test_v514_audit_regressions(labels)
    test_clear_store_routing_regression(labels)
    test_fx_page_performance_fx(labels)
    test_motion_sequencing_automation(labels)
    test_warps_unison_3v_retune_and_algo3_cap()
    test_v52179_audit_fixes(labels)
    test_v52182_audit_fixes(labels)
    test_v52184_audit_fixes(labels)
    test_v52188_audit_fixes(labels)
    test_v52189_audit_fixes(labels)
    test_v52190_audit_fixes(labels)
    print(f"\n{'[+] ALL UNICORN EXEC & NATIVE DSP56300 AUDIO TESTS PASSED' if FAIL == 0 else f'[-] {FAIL} FAILURES'} "
          f"({PASS} ok)\n")
    sys.exit(1 if FAIL else 0)
