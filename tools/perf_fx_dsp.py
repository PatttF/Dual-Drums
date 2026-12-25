"""Native DSP56300 Master Performance FX Engine (Core 0, P:$22A3..$25DA).

Runs post-mixer across the full stereo Master Mix buffer (`X:$2E10..$2E4F`, 32
frames interleaved `[L, R]` Q23) right before stock Master Limiter / Volume /
DAC output (`func_0021c4`), leaving Metronome (`func_002277`) untouched.

Reclaims 824 contiguous words of dead stock Nova wavetable init ROM at
`P:$22A3..$25DA` (whose single caller `P:$25E6: jsr func_0022a3` is NOP'd),
so Core 0 Flash image growth for Performance FX DSP code is ZERO bytes.

Core 0 Memory Map:
  - P:$22A3..$25DA : Performance FX code (<= 824 words)
  - X:$3700..$372F : Mailbox (`PFX_CTRL`) + FX state & saved m0..m6/r4
  - X:$78000..$7FFFF: 32,768-word (16,384 stereo frames = 341.33 ms @ 48 kHz)
                     SDRAM hardware-circular ring buffer (`m = $7FFF`, reclaimed
                     dead stock Nova wavetables)
  - Y:$3930..$39B8 : Shared `LUT_SVF_G` (Q19)
  - X:$0016        : Live stock Core 0 BPM period register (`floor(163840000 / BPM)`)

FX Mapping (FX Page Row 4, Pads 25..31):
  - Pad 25 (mode 1): Beat Repeat 1/8  (chord 25+26 -> mode 3 = Beat Repeat 1/32)
  - Pad 26 (mode 2): Beat Repeat 1/16 (chord 25+26 -> mode 3 = Beat Repeat 1/32)
  - Pad 27 (mode 4): Slip Reverse 1/16
  - Pad 28 (mode 5): Tape Stop (400 ms vinyl brake)
  - Pad 29 (bit  4): Resonant HP12 Filter Sweep
  - Pad 30 (bit  5): Chopper Gate 1/16
  - Pad 31 (bit  6): Dub Echo Throw (dotted-1/8 24 kHz tape echo @ X:$74000..$77FFF)
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import dsp56 as D  # noqa: E402
from dspasm_cache import assemble  # noqa: E402

PFX_BASE      = 0x22A3
PFX_END_LIMIT = 0x25DB
PFX_MAX_WORDS = PFX_END_LIMIT - PFX_BASE  # 824 words

PFX_MIX_BUF   = 0x2E10  # 32 stereo [L, R] frames (64 words, Q23)
PFX_LIM_ENTRY = 0x21C4  # Stock Master Limiter + Volume + DAC
PFX_BPM_X     = 0x0016  # floor(163,840,000 / BPM)
LUT_SVF_G     = 0x3930  # Shared Y:$3930..$39B8 Q19
PFX_BLK       = 32

PFX_RING_BASE = 0x78000
PFX_RING_MOD  = 0x7FFF
PFX_DUB_BASE  = 0x74000  # 16,384 words @ 24 kHz = 682.67 ms (Warps build only)
PFX_DUB_MOD   = 0x3FFF

# Time-domain modes (PFX_CTRL bits 0..2)
TM_NONE   = 0
TM_REP_8  = 1
TM_REP_16 = 2
TM_REP_32 = 3
TM_REV_16 = 4
TM_TAPE   = 5

# Serial FX bitflags in PFX_CTRL
PFX_BIT_FLT  = 0x10
PFX_BIT_GATE = 0x20
PFX_BIT_DUB  = 0x40

PFX_INIT_MAGIC = 0x504658  # "PFX"

# Internal X-RAM Mailbox & State (X:$3700..$372F, r4 = $3700 base -> 1-word x:(r4+d))
PFX_STATE_BASE = 0x3700
PFX_CTRL       = 0x3700  # ARM-written control word
PFX_INIT       = 0x3701  # $504658 once self-initialized
PFX_WR_PTR     = 0x3702  # $78000..$7FFFE ring write cursor (even)
PFX_TIME_PREV  = 0x3703  # previous time_mode 0..5
PFX_LOOP_START = 0x3704  # loop/reverse anchor in $78000..$7FFFE (even)
PFX_LOOP_LEN   = 0x3705  # loop/reverse slice length in frames
PFX_LOOP_POS   = 0x3706  # current frame index 0..LEN-1
PFX_TIME_MIX   = 0x3707  # Q23 0..$7FFFFF crossfade wet/dry
PFX_TAPE_INT   = 0x3708  # Tape Stop read ptr in $78000..$7FFFE (even)
PFX_TAPE_FRAC  = 0x3709  # Tape Stop fractional phase Q23 0..$7FFFFF
PFX_TAPE_SPD   = 0x370A  # Tape Stop playback speed Q23 0..$7FFFFF
PFX_HOLD_L     = 0x370B  # last time-FX L sample for smooth release
PFX_HOLD_R     = 0x370C  # last time-FX R sample for smooth release
PFX_FLT_POS    = 0x370D  # HP12 sweep ramp Q23 0..$7FFFFF
PFX_FLT_F1L    = 0x370E  # SVF L bandpass state Q20
PFX_FLT_F2L    = 0x370F  # SVF L lowpass state Q20
PFX_FLT_F1R    = 0x3710  # SVF R bandpass state Q20
PFX_FLT_F2R    = 0x3711  # SVF R lowpass state Q20
PFX_FLT_A1     = 0x3712  # SVF a1 Q23
PFX_FLT_A2     = 0x3713  # SVF a2 Q23
PFX_FLT_A3     = 0x3714  # SVF a3 Q23
PFX_FLT_MIX    = 0x3715  # SVF wet/dry Q23
PFX_GATE_PREV  = 0x3716  # 0 or $20 previous gate enable
PFX_GATE_POS   = 0x3717  # gate phase in frames
PFX_GATE_HALF  = 0x3718  # gate half-period in frames
PFX_GATE_ENV   = 0x3719  # gate gain Q23 0..$7FFFFF
PFX_DUB_WR     = 0x371A  # write ptr in $74000..$77FFF
PFX_DUB_LP     = 0x371B  # 1-pole LP tape damping state Q23
PFX_DUB_DC     = 0x371C  # 1-pole HP/DC blocker state Q23
PFX_DUB_PREV   = 0x371D  # previous 24 kHz wet sample for linear interp
PFX_DUB_TAIL   = 0x371E  # active tail block countdown (0..6000)
PFX_DUB_SEND   = 0x371F  # smooth Q23 throw send gate (0..$7FFFFF)

PFX_TMP0 = 0x3720  # W_old / scratch
PFX_TMP1 = 0x3721  # time_mode / scratch
PFX_TMP2 = 0x3722  # frame countdown / scratch
PFX_TMP3 = 0x3723  # x_q20 / scratch
PFX_TMP4 = 0x3724  # v1 / scratch
PFX_TMP5 = 0x3725  # dry / scratch
PFX_TMP6 = 0x3726  # fade gain / scratch
PFX_ONE  = 0x3727  # cached $7FFFFF constant (cold-boot init)

PFX_M0_SV = 0x3728
PFX_M1_SV = 0x3729
PFX_M2_SV = 0x372A
PFX_M3_SV = 0x372B
PFX_M4_SV = 0x372C
PFX_M5_SV = 0x372D
PFX_M6_SV = 0x372E
PFX_R4_SV = 0x372F

_CC_OPC = {
    "al": 0x0AF080, "cc": 0x0AF0A0, "ge": 0x0AF0A1, "ne": 0x0AF0A2,
    "pl": 0x0AF0A3, "gt": 0x0AF0A7, "cs": 0x0AF0A8, "lt": 0x0AF0A9,
    "eq": 0x0AF0AA, "mi": 0x0AF0AB, "le": 0x0AF0AF,
}


def J(cc: str):
    opc = _CC_OPC[cc]
    return lambda target: [opc, target]


def do_imm(n: int):
    assert 1 <= n <= 4095
    opc = 0x060080 | ((n & 0xFF) << 8) | ((n >> 8) & 0xF)
    return lambda target: [opc, target]


class _ShortAsm(D.Asm):
    """Local 2-pass DSP56300 assembler with r4+d, MSB imm, and short relative branches at PFX_BASE."""

    def _shorten_ins(self, text: str, ws: list[int]) -> list[int]:
        if len(ws) == 2:
            if D._LX.match(text):
                s_ = D.short_of(ws[0], ws[1])
                if s_ is not None:
                    return [s_]
            if D._LI.match(text):
                s_ = D.msb_of(ws[0], ws[1])
                if s_ is not None:
                    return [s_]
        return ws

    def emit_line(self, text: str):
        ws = self._shorten_ins(text, assemble([text])[0])
        self.emit(ws)

    def assemble(self):
        labels, addr = {}, self.base
        sizes = []
        for it in self.items:
            if it[0] == "L":
                labels[it[1]] = addr
            else:
                args = [0 if isinstance(x, str) and x not in D.KEEP else x for x in it[2]]
                n = len(it[1](*args) if callable(it[1]) else it[1])
                sizes.append(n)
                addr += n
        short = set()
        addr, k = self.base, 0
        for it in self.items:
            if it[0] == "L":
                continue
            if callable(it[1]):
                ws = it[1](*[labels[x] if isinstance(x, str) and x in labels else x for x in it[2]])
                if len(ws) == 2 and D.br_short(ws[0], addr, ws[1]) is not None:
                    short.add(k)
            addr += sizes[k]
            k += 1
        labels, addr, k = {}, self.base, 0
        for it in self.items:
            if it[0] == "L":
                labels[it[1]] = addr
            else:
                addr += 1 if k in short else sizes[k]
                k += 1
        out, addr, k = [], self.base, 0
        for it in self.items:
            if it[0] == "L":
                continue
            fn, args = it[1], [labels[x] if isinstance(x, str) and x in labels else x for x in it[2]]
            ws = fn(*args) if callable(fn) else fn
            if k in short:
                s_ = D.br_short(ws[0], addr, ws[1])
                assert s_ is not None, (hex(addr), [hex(w) for w in ws])
                ws = [s_]
            out += ws
            addr += len(ws)
            k += 1
        return out, labels


def _build(
    a: _ShortAsm,
    *,
    ring_base: int = PFX_RING_BASE,
    ring_mod: int = PFX_RING_MOD,
    rep_max: int = 16000,
    rev_max: int = 7936,
    tape_decel: int = 437,
    dub_echo: bool = True,
    lim_target: int = PFX_LIM_ENTRY,
):
    def e(*lines: str):
        for s in lines:
            a.emit_line(s)

    def L(name: str):
        a.label(name)

    def ld(addr: int, reg: str):
        off = addr - PFX_STATE_BASE
        assert 0 <= off <= 63, hex(addr)
        if off == 0:
            e(f"move x:(r4),{reg}")
        elif reg in ("x0", "x1", "y0", "y1", "a", "b", "a1", "b1", "a0", "b0"):
            e(f"move x:(r4+{off}),{reg}")
        else:
            e(f"move x:>${addr:x},{reg}")

    def st(reg: str, addr: int):
        off = addr - PFX_STATE_BASE
        assert 0 <= off <= 63, hex(addr)
        if off == 0:
            e(f"move {reg},x:(r4)")
        elif reg in ("x0", "x1", "y0", "y1", "a", "b", "a1", "b1", "a0", "b0"):
            e(f"move {reg},x:(r4+{off})")
        else:
            e(f"move {reg},x:>${addr:x}")

    def j_to(cc: str, lbl: str):
        a.emit(J(cc), lbl)

    def jsr_to(lbl: str):
        a.emit(D.jsr, lbl)

    # ------------------------------------------------------------------
    # Entry Point: called at P:$0276 replacing `jsr func_0021c4`
    # Preserves r7, n7, m7, r4, and m0..m6; exits via `jmp >$21c4` with r0=r1=$2E10
    # ------------------------------------------------------------------
    L("perf_fx_entry")

    # Save m0..m6 and r4 before initializing r4 = $3700 state pointer
    e(f"move r4,x:>${PFX_R4_SV:x}")
    e("move m4,a", f"move a1,x:>${PFX_M4_SV:x}")
    e("move #>$ffffff,x0", "move x0,m4", f"move #>${PFX_STATE_BASE:x},r4", "nop")
    for idx in range(7):
        if idx == 4:
            continue
        e(f"move m{idx},a")
        st("a1", PFX_M0_SV + idx)
        e(f"move x0,m{idx}")
    e("nop")

    # Cold boot self-initialization
    ld(PFX_INIT, "a")
    e(f"cmp #>${PFX_INIT_MAGIC:x},a")
    j_to("eq", "pfx_inited")
    e("clr a", f"move #>${PFX_TIME_PREV:x},r0", "nop")
    e("rep #29", "move a1,x:(r0)+")
    e(f"move #>${ring_base:x},x0")
    st("x0", PFX_WR_PTR)
    if dub_echo:
        e(f"move #>${PFX_DUB_BASE:x},x0")
        st("x0", PFX_DUB_WR)
        e("move x0,r0", "move #>16384,b", "nop")
        L("pfx_dub_clr")
        e("move a1,x:(r0)+", "sub #1,b")
        j_to("gt", "pfx_dub_clr")
    e("move #>$7fffff,x0")
    st("x0", PFX_ONE)
    st("x0", PFX_TAPE_SPD)
    st("x0", PFX_GATE_ENV)
    e(f"move #>${PFX_INIT_MAGIC:x},x0")
    st("x0", PFX_INIT)

    L("pfx_inited")
    ld(PFX_WR_PTR, "a")
    st("a1", PFX_TMP0)  # save W_old for Tape Stop rising edge

    ld(PFX_CTRL, "a")
    e("and #>$07,a")
    st("a1", PFX_TMP1)  # PFX_TMP1 = time_mode (0..5)

    # Record block unless staying inside Beat Repeat (1<=time_mode<=3 && 1<=prev<=3)
    e("tst a")
    j_to("eq", "pfx_do_rec")
    e("cmp #4,a")
    j_to("ge", "pfx_do_rec")
    ld(PFX_TIME_PREV, "b")
    e("tst b")
    j_to("eq", "pfx_do_rec")
    e("cmp #4,b")
    j_to("lt", "pfx_skip_rec")

    L("pfx_do_rec")
    e(f"move #>${ring_mod:x},m0")
    ld(PFX_WR_PTR, "r0")
    e(f"move #>${PFX_MIX_BUF:x},r1", "nop")
    a.emit(do_imm(64), "pfx_rec_end")
    e("move x:(r1)+,x0")
    L("pfx_rec_end")
    e("move x0,x:(r0)+")
    e("move r0,x0")
    st("x0", PFX_WR_PTR)
    e("move #>$ffffff,x0", "move x0,m0", "nop")

    L("pfx_skip_rec")
    # Fast-bypass exit when PFX_CTRL==0 and all ramps/envelopes are settled
    ld(PFX_CTRL, "a")
    e("tst a")
    j_to("ne", "pfx_active")
    ld(PFX_TIME_PREV, "b")
    ld(PFX_TIME_MIX, "x0")
    e("or x0,b")
    ld(PFX_FLT_POS, "x0")
    e("or x0,b")
    if dub_echo:
        ld(PFX_DUB_TAIL, "x0")
        e("or x0,b")
    j_to("ne", "pfx_active")
    ld(PFX_GATE_ENV, "a")
    e("cmp #>$7fffff,a")
    j_to("ne", "pfx_active")
    e("clr a")
    st("a1", PFX_GATE_PREV)
    j_to("al", "pfx_exit")

    # ==================================================================
    # STAGE 1: Time-Domain FX (Beat Repeat 1/8/16/32, Slip Reverse, Tape Stop)
    # ==================================================================
    L("pfx_active")
    ld(PFX_TMP1, "a")
    ld(PFX_TIME_PREV, "b")
    e("cmp b,a")
    j_to("eq", "pfx_s1_run")

    st("a1", PFX_TIME_PREV)
    e("tst a")
    j_to("eq", "pfx_s1_run")

    e("cmp #4,a")
    j_to("ge", "pfx_tr_not_rep")

    # Beat Repeat (1, 2, 3)
    st("b1", PFX_TMP3)
    jsr_to("pfx_rep_len")
    st("a1", PFX_LOOP_LEN)
    ld(PFX_TMP3, "b")
    e("tst b")
    j_to("eq", "pfx_tr_rep_new")
    e("cmp #4,b")
    j_to("lt", "pfx_tr_rep_sw")

    L("pfx_tr_rep_new")
    ld(PFX_LOOP_LEN, "b")
    e("asl b")
    ld(PFX_WR_PTR, "a")
    e("sub b,a")
    jsr_to("pfx_wrap_ring")
    st("a1", PFX_LOOP_START)
    e("clr a")
    st("a1", PFX_LOOP_POS)
    st("a1", PFX_TIME_MIX)
    j_to("al", "pfx_s1_run")

    L("pfx_tr_rep_sw")
    ld(PFX_LOOP_LEN, "b")
    ld(PFX_LOOP_POS, "a")
    e("cmp b,a")
    j_to("lt", "pfx_s1_run")
    e("clr a")
    st("a1", PFX_LOOP_POS)
    j_to("al", "pfx_s1_run")

    L("pfx_tr_not_rep")
    e("cmp #4,a")
    j_to("ne", "pfx_tr_tape")

    # Slip Reverse 1/16 (4)
    e("move #>$009000,y0", "move #>256,x1", f"move #>{rev_max},y1")
    jsr_to("pfx_tempo_len")
    st("a1", PFX_LOOP_LEN)
    ld(PFX_WR_PTR, "a")
    st("a1", PFX_LOOP_START)
    e("clr a")
    st("a1", PFX_LOOP_POS)
    st("a1", PFX_TIME_MIX)
    j_to("al", "pfx_s1_run")

    L("pfx_tr_tape")
    # Tape Stop (5)
    ld(PFX_TMP0, "a")
    st("a1", PFX_TAPE_INT)
    e("clr a")
    st("a1", PFX_TAPE_FRAC)
    ld(PFX_ONE, "x0")
    st("x0", PFX_TAPE_SPD)
    st("x0", PFX_TIME_MIX)

    # --- Per-sample execution of Stage 1 over 32 frames ---
    L("pfx_s1_run")
    ld(PFX_TMP1, "a")
    e("tst a")
    j_to("ne", "pfx_s1_init_lp")
    ld(PFX_TIME_MIX, "b")
    e("tst b")
    j_to("eq", "pfx_stage2")

    L("pfx_s1_init_lp")
    e(f"move #>${PFX_MIX_BUF:x},r1")
    e(f"move #>{PFX_BLK:d},x0")
    st("x0", PFX_TMP2)

    L("pfx_s1_lp")
    ld(PFX_TMP1, "a")
    e("tst a")
    j_to("ne", "pfx_s1_not0")

    # mode 0: release crossfade PFX_HOLD_L/R -> dry over 64 samples
    ld(PFX_TIME_MIX, "a")
    e("sub #>$020000,a", "clr b", "cmp b,a", "tlt b,a")
    st("a1", PFX_TIME_MIX)
    ld(PFX_HOLD_L, "y1")
    e("move x:(r1),x1")
    jsr_to("pfx_xfade_s")
    e("move a1,x:(r1)+")
    ld(PFX_TIME_MIX, "a")
    ld(PFX_HOLD_R, "y1")
    e("move x:(r1),x1")
    jsr_to("pfx_xfade_s")
    e("move a1,x:(r1)+")
    j_to("al", "pfx_s1_nx")

    L("pfx_s1_not0")
    e("cmp #4,a")
    j_to("ge", "pfx_s1_not_rep")

    # modes 1..3: Beat Repeat A + pre-roll splice B when (L - pos) < 64
    ld(PFX_LOOP_POS, "b")
    e("asl b")
    ld(PFX_LOOP_START, "a")
    e("add b,a")
    jsr_to("pfx_wrap_ring")
    e("move a1,r2", "nop")
    e("move x:(r2)+,x0")
    st("x0", PFX_TMP3)
    e("move x:(r2),x0")
    st("x0", PFX_TMP4)

    ld(PFX_LOOP_LEN, "a")
    ld(PFX_LOOP_POS, "b")
    e("sub b,a")
    e("cmp #63,a")
    j_to("gt", "pfx_rep_nosplice")

    e("move a1,b", "asl #17,a,a")
    st("a1", PFX_TMP5)
    e("asl b")
    ld(PFX_LOOP_START, "a")
    e("sub b,a")
    jsr_to("pfx_wrap_ring")
    e("move a1,r2", "nop")
    ld(PFX_TMP3, "y1")
    e("move x:(r2)+,x1")
    ld(PFX_TMP5, "a")
    jsr_to("pfx_xfade_s")
    st("a1", PFX_TMP3)
    ld(PFX_TMP4, "y1")
    e("move x:(r2),x1")
    ld(PFX_TMP5, "a")
    jsr_to("pfx_xfade_s")
    st("a1", PFX_TMP4)

    L("pfx_rep_nosplice")
    ld(PFX_LOOP_POS, "a")
    e("add #1,a")
    ld(PFX_LOOP_LEN, "b")
    e("cmp b,a")
    j_to("lt", "pfx_rep_pos_ok")
    e("clr a")
    L("pfx_rep_pos_ok")
    st("a1", PFX_LOOP_POS)
    j_to("al", "pfx_s1_xfade_out")

    L("pfx_s1_not_rep")
    e("cmp #4,a")
    j_to("ne", "pfx_s1_tape")

    # mode 4: Slip Reverse (backwards from LOOP_START)
    ld(PFX_LOOP_POS, "a")
    e("add #1,a", "asl a")
    ld(PFX_LOOP_START, "b")
    e("sub a,b", "tfr b,a")
    jsr_to("pfx_wrap_ring")
    e("move a1,r2", "nop")
    e("move x:(r2)+,x0")
    st("x0", PFX_TMP3)
    e("move x:(r2),x0")
    st("x0", PFX_TMP4)

    ld(PFX_LOOP_POS, "a")
    ld(PFX_LOOP_LEN, "b")
    e("sub a,b", "cmp b,a", "tgt b,a")
    e("cmp #63,a")
    j_to("lt", "pfx_rev_win")
    ld(PFX_ONE, "a")
    j_to("al", "pfx_rev_wapply")
    L("pfx_rev_win")
    e("asl #17,a,a")
    L("pfx_rev_wapply")
    e("move a1,y0")
    ld(PFX_TMP3, "x0")
    e("mpy y0,x0,a")
    st("a1", PFX_TMP3)
    ld(PFX_TMP4, "x0")
    e("mpy y0,x0,a")
    st("a1", PFX_TMP4)

    ld(PFX_LOOP_POS, "a")
    e("add #1,a")
    ld(PFX_LOOP_LEN, "b")
    e("cmp b,a")
    j_to("lt", "pfx_rev_pos_ok")
    ld(PFX_WR_PTR, "b")
    st("b1", PFX_LOOP_START)
    e("clr a")
    L("pfx_rev_pos_ok")
    st("a1", PFX_LOOP_POS)

    L("pfx_s1_xfade_out")
    ld(PFX_TIME_MIX, "a")
    ld(PFX_ONE, "x0")
    e("add #>$020000,a", "cmp x0,a", "tgt x0,a")
    st("a1", PFX_TIME_MIX)
    ld(PFX_TMP3, "y1")
    st("y1", PFX_HOLD_L)
    e("move x:(r1),x1")
    jsr_to("pfx_xfade_s")
    e("move a1,x:(r1)+")
    ld(PFX_TIME_MIX, "a")
    ld(PFX_TMP4, "y1")
    st("y1", PFX_HOLD_R)
    e("move x:(r1),x1")
    jsr_to("pfx_xfade_s")
    e("move a1,x:(r1)+")
    j_to("al", "pfx_s1_nx")

    L("pfx_s1_tape")
    # mode 5: Tape Stop
    ld(PFX_TAPE_SPD, "a")
    e("tst a")
    j_to("ne", "pfx_tape_run")
    st("a1", PFX_HOLD_L)
    st("a1", PFX_HOLD_R)
    e("move a1,x:(r1)+", "move a1,x:(r1)+")
    j_to("al", "pfx_s1_nx")

    L("pfx_tape_run")
    ld(PFX_TAPE_INT, "a")
    e("move a1,r2")
    e("add #2,a")
    jsr_to("pfx_wrap_ring")
    e("move a1,r3", "nop")

    ld(PFX_TAPE_SPD, "a")
    e("move #>$1fffff,x0", "cmp x0,a")
    j_to("lt", "pfx_tp_sc")
    ld(PFX_ONE, "a")
    j_to("al", "pfx_tp_gok")
    L("pfx_tp_sc")
    e("asl #2,a,a")
    L("pfx_tp_gok")
    st("a1", PFX_TMP6)

    ld(PFX_TAPE_FRAC, "a")
    e("move x:(r2)+,x1", "move x:(r3)+,y1")
    jsr_to("pfx_xfade_s")
    e("move a1,x0")
    ld(PFX_TMP6, "y0")
    e("mpy y0,x0,a")
    st("a1", PFX_HOLD_L)
    e("move a1,x:(r1)+")

    ld(PFX_TAPE_FRAC, "a")
    e("move x:(r2),x1", "move x:(r3),y1")
    jsr_to("pfx_xfade_s")
    e("move a1,x0")
    ld(PFX_TMP6, "y0")
    e("mpy y0,x0,a")
    st("a1", PFX_HOLD_R)
    e("move a1,x:(r1)+")

    ld(PFX_TAPE_FRAC, "a")
    ld(PFX_TAPE_SPD, "x0")
    e("add x0,a", "sub #>$400000,a", "sub #>$400000,a")
    j_to("lt", "pfx_tp_nowrap")
    st("a1", PFX_TAPE_FRAC)
    ld(PFX_TAPE_INT, "a")
    e("add #2,a")
    jsr_to("pfx_wrap_ring")
    st("a1", PFX_TAPE_INT)
    j_to("al", "pfx_tp_dec")
    L("pfx_tp_nowrap")
    e("add #>$400000,a", "add #>$400000,a")
    st("a1", PFX_TAPE_FRAC)

    L("pfx_tp_dec")
    ld(PFX_TAPE_SPD, "a")
    e(f"sub #>{tape_decel},a", "clr b", "cmp b,a", "tlt b,a")
    st("a1", PFX_TAPE_SPD)

    L("pfx_s1_nx")
    ld(PFX_TMP2, "a")
    e("sub #1,a")
    st("a1", PFX_TMP2)
    e("tst a")
    j_to("gt", "pfx_s1_lp")

    # ==================================================================
    # STAGE 2: Resonant Cytomic ZDF HP12 Filter Sweep (PFX_CTRL bit 4)
    # ==================================================================
    L("pfx_stage2")
    ld(PFX_CTRL, "a")
    e("and #>$10,a", "tst a")
    j_to("eq", "pfx_flt_dn")

    ld(PFX_FLT_POS, "a")
    ld(PFX_ONE, "x0")
    e("add #>7000,a", "cmp x0,a", "tgt x0,a")
    j_to("al", "pfx_flt_pos_st")

    L("pfx_flt_dn")
    ld(PFX_FLT_POS, "a")
    e("sub #>46600,a", "clr b", "cmp b,a", "tlt b,a")

    L("pfx_flt_pos_st")
    st("a1", PFX_FLT_POS)
    e("tst a")
    j_to("ne", "pfx_flt_calc")
    e(f"move #>${PFX_FLT_F1L:x},r0", "nop")
    e("rep #4", "move a1,x:(r0)+")
    j_to("al", "pfx_stage3")

    L("pfx_flt_calc")
    e("move a1,x0", "move #>$248000,y0", "mpy y0,x0,a", "add #>$0e0000,a")
    e("asr #15,a,b", "move b1,n6")
    e("and #>$007fff,a", "asl #8,a,a", "move a1,y1")
    e(f"move #>${LUT_SVF_G:x},r6", "nop", "lua (r6+n6),r6", "nop")
    e("move y:(r6)+,x1", "move y:(r6),a", "sub x1,a", "move a,x0", "move x1,a", "mac x0,y1,a")
    e("move #>1,x0", "cmp x0,a", "tlt x0,a")
    e("move #>$046666,b", "add a,b", "move b,x0", "move a,y1")
    e("mpy x0,y1,b", "asl #2,b,b", "add #>$020000,b")
    e("clr a", "move #>$020000,a1", "move b1,y0", "cmp y0,a")
    j_to("lt", "pfx_flt_div")
    ld(PFX_ONE, "x0")
    j_to("al", "pfx_flt_a_st")
    L("pfx_flt_div")
    e("andi #$fe,ccr", "rep #24", "div y0,a", "move a0,x0")
    L("pfx_flt_a_st")
    st("x0", PFX_FLT_A1)
    e("mpy x0,y1,a", "asl #4,a,a", "move a,x0")
    st("x0", PFX_FLT_A2)
    e("mpy x0,y1,a", "asl #4,a,a")
    st("a", PFX_FLT_A3)

    ld(PFX_FLT_POS, "a")
    e("move #>$100000,x0", "cmp x0,a")
    j_to("lt", "pfx_flt_mx3")
    ld(PFX_ONE, "a")
    j_to("al", "pfx_flt_mx_st")
    L("pfx_flt_mx3")
    e("asl #3,a,a")
    L("pfx_flt_mx_st")
    st("a1", PFX_FLT_MIX)

    e(f"move #>${PFX_MIX_BUF:x},r1")
    e(f"move #>{PFX_BLK:d},x0")
    st("x0", PFX_TMP2)

    L("pfx_flt_lp")
    e("move x:(r1),x0", f"move #>${PFX_FLT_F1L:x},r3", "nop")
    jsr_to("pfx_svf_step")
    e("move a1,x:(r1)+")
    e("move x:(r1),x0", f"move #>${PFX_FLT_F1R:x},r3", "nop")
    jsr_to("pfx_svf_step")
    e("move a1,x:(r1)+")
    ld(PFX_TMP2, "a")
    e("sub #1,a")
    st("a1", PFX_TMP2)
    e("tst a")
    j_to("gt", "pfx_flt_lp")

    # ==================================================================
    # STAGE 3: Chopper Gate 1/16 (PFX_CTRL bit 5)
    # ==================================================================
    L("pfx_stage3")
    ld(PFX_CTRL, "a")
    e("and #>$20,a")
    ld(PFX_GATE_PREV, "b")
    st("a1", PFX_GATE_PREV)
    e("tst a")
    j_to("eq", "pfx_gt_off")
    e("tst b")
    j_to("ne", "pfx_gt_run")
    e("clr b")
    st("b1", PFX_GATE_POS)
    j_to("al", "pfx_gt_run")

    L("pfx_gt_off")
    ld(PFX_GATE_ENV, "a")
    e("cmp #>$7fffff,a")
    j_to("eq", "pfx_stage4")

    L("pfx_gt_run")
    e("move #>$004800,y0", "move #>128,x1", "move #>12000,y1")
    jsr_to("pfx_tempo_len")
    st("a1", PFX_GATE_HALF)

    e(f"move #>${PFX_MIX_BUF:x},r1", "nop")
    a.emit(do_imm(PFX_BLK), "pfx_gt_end")
    ld(PFX_GATE_PREV, "a")
    e("tst a")
    j_to("eq", "pfx_gt_open")
    ld(PFX_GATE_POS, "a")
    ld(PFX_GATE_HALF, "b")
    e("cmp b,a")
    j_to("lt", "pfx_gt_open")

    ld(PFX_GATE_ENV, "a")
    e("sub #>$010000,a", "clr b", "cmp b,a", "tlt b,a")
    j_to("al", "pfx_gt_envok")

    L("pfx_gt_open")
    ld(PFX_GATE_ENV, "a")
    ld(PFX_ONE, "x0")
    e("add #>$010000,a", "cmp x0,a", "tgt x0,a")

    L("pfx_gt_envok")
    st("a1", PFX_GATE_ENV)
    ld(PFX_GATE_PREV, "a")
    e("tst a")
    j_to("eq", "pfx_gt_mul")
    ld(PFX_GATE_POS, "a")
    e("add #1,a")
    ld(PFX_GATE_HALF, "b")
    e("asl b", "cmp b,a")
    j_to("lt", "pfx_gt_posok")
    e("clr a")
    L("pfx_gt_posok")
    st("a1", PFX_GATE_POS)

    L("pfx_gt_mul")
    ld(PFX_GATE_ENV, "y0")
    e("move x:(r1),x0", "mpy y0,x0,a", "move a1,x:(r1)+")
    e("move x:(r1),x0", "mpy y0,x0,a")
    L("pfx_gt_end")
    e("move a1,x:(r1)+")

    # ==================================================================
    # STAGE 4: Dotted-1/8 Tape Dub Echo Throw (PFX_CTRL bit 6, Warps build)
    # ==================================================================
    L("pfx_stage4")
    if dub_echo:
        ld(PFX_CTRL, "a")
        e("and #>$40,a", "tst a")
        j_to("eq", "pfx_dub_rel")
        e("move #>6000,x0")
        st("x0", PFX_DUB_TAIL)
        e("move #>$080000,x0")
        st("x0", PFX_TMP3)          # send ramp step = +$080000 (~0.67 ms attack)
        j_to("al", "pfx_dub_go")

        L("pfx_dub_rel")
        ld(PFX_DUB_TAIL, "a")
        e("tst a")
        j_to("le", "pfx_exit")
        e("sub #1,a")
        st("a", PFX_DUB_TAIL)
        e("move #>$f80000,x0")
        st("x0", PFX_TMP3)          # send ramp step = -$080000 (~0.67 ms release)

        L("pfx_dub_go")
        e("move #>$00d800,y0", "move #>512,x1", "move #>16300,y1")
        jsr_to("pfx_tempo_len")     # a1 = D (9000 samples @ 120 BPM @ 24 kHz)
        e(f"move #>${PFX_DUB_MOD:x},x0", "move x0,m0", "move x0,m2")
        ld(PFX_DUB_WR, "r0")
        e("move r0,r2", "neg a", "move a1,n2", "nop", "lua (r2)+n2,r2")
        # Drain entire 16,384-sample line to 0 during the final 1,024 tail blocks
        e("move #>$520000,x0", "clr b", "move #>1024,x1")
        ld(PFX_DUB_TAIL, "a")
        e("cmp x1,a", "tgt x0,b")
        st("b", PFX_TMP4)           # PFX_TMP4 = fb gain ($520000 or 0)

        e(f"move #>${PFX_MIX_BUF:x},r1", "move r1,r3", "nop")
        a.emit(do_imm(16), "pfx_dub_end")
        # Read 24 kHz delayed sample & warm tape LP/HP feedback filter
        e("move x:(r2)+,a")
        st("a", PFX_TMP5)           # wet_cur
        ld(PFX_DUB_LP, "b")
        e("sub b,a", "move a,x0", "move #>$360000,y0", "mac x0,y0,b")
        st("b", PFX_DUB_LP)
        ld(PFX_DUB_DC, "x1")
        e("tfr b,a", "sub x1,a", "move a,x0", "move #>$040000,y0", "move x1,a", "mac x0,y0,a")
        st("a", PFX_DUB_DC)
        e("sub a,b")
        st("b", PFX_TMP6)           # fb_sig = lp - dc

        # Branchless throw send gate ramp (step +/-$080000, clamped [0, $7FFFFF])
        ld(PFX_DUB_SEND, "a")
        ld(PFX_TMP3, "x0")
        e("add x0,a", "clr b", "cmp b,a", "tlt b,a")
        ld(PFX_ONE, "x0")
        e("cmp x0,a", "tgt x0,a")
        st("a", PFX_DUB_SEND)

        # 2x stereo frame mono sum: 0.25 * (L0 + R0 + L1 + R1), exact 1-word parallel-move opcodes
        e("move #>$200000,y0", "move x:(r3)+,x0")
        a.emit([0x44DBD0])          # mpy y0,x0,a  x:(r3)+,x0   (L0, load R0)
        a.emit([0x44DBD2])          # mac y0,x0,a  x:(r3)+,x0   (R0, load L1)
        a.emit([0x44DBD2])          # mac y0,x0,a  x:(r3)+,x0   (L1, load R1)
        e("mac x0,y0,a")            #                           (R1, r3 += 4 total)
        e("move a,x0")
        ld(PFX_DUB_SEND, "y0")
        e("mpy y0,x0,a")
        ld(PFX_TMP6, "x1")
        ld(PFX_TMP4, "y1")
        e("mac x1,y1,a", "move a,x:(r0)+")

        # Linear-interpolated 24 -> 48 kHz wet mix (0.72 gain, hardware saturated)
        ld(PFX_DUB_PREV, "a")
        ld(PFX_TMP5, "b")
        st("b", PFX_DUB_PREV)
        e("add b,a", "asr a", "move #>$5c0000,y0")
        e("move a,x0", "mpy y0,x0,a", "move a,x0")
        e("move b,x1", "mpy x1,y0,b", "move b,x1")
        e("move x:(r1),a", "add x0,a", "move a,x:(r1)+")
        e("move x:(r1),a", "add x0,a", "move a,x:(r1)+")
        e("move x:(r1),a", "add x1,a", "move a,x:(r1)+")
        e("move x:(r1),a", "add x1,a")
        L("pfx_dub_end")
        e("move a,x:(r1)+")
        st("r0", PFX_DUB_WR)

    # ------------------------------------------------------------------
    # Exit: restore m0..m6 & r4, reload r0=r1=$2E10, jump to stock Master Limiter
    # ------------------------------------------------------------------
    L("pfx_exit")
    for idx in range(7):
        if idx == 4:
            continue
        ld(PFX_M0_SV + idx, "a")
        e(f"move a1,m{idx}")
    e(f"move x:>${PFX_M4_SV:x},a", "move a1,m4")
    e(f"move x:>${PFX_R4_SV:x},r4")
    e(f"move #>${PFX_MIX_BUF:x},r0")
    e(f"move #>${PFX_MIX_BUF:x},r1", "nop")
    a.emit(D.jmp, lim_target)

    # ==================================================================
    # Subroutines
    # ==================================================================

    # ---- pfx_rep_len(a = mode 1..3) -> a1 = clamped frame length ----
    L("pfx_rep_len")
    e("move #>$012000,y0", "move #>512,x1", "cmp #1,a")
    j_to("eq", "pfx_rl_go")
    e("move #>$009000,y0", "move #>256,x1", "cmp #2,a")
    j_to("eq", "pfx_rl_go")
    e("move #>$004800,y0", "move #>128,x1")
    L("pfx_rl_go")
    e(f"move #>{rep_max},y1")
    # falls through directly into pfx_tempo_len

    # ---- pfx_tempo_len(y0=ratio_q23, x1=min, y1=max) -> a1 = clamped frames ----
    L("pfx_tempo_len")
    e("clr b", f"move x:>${PFX_BPM_X:x},b1", "tst b")
    j_to("ne", "pfx_tl_ok")
    e("move #>$14d555,b")
    L("pfx_tl_ok")
    e("move b1,x0", "mpy y0,x0,a", "rnd a")
    e("cmp x1,a", "tlt x1,a", "cmp y1,a", "tgt y1,a")
    a.emit(D.RTS)

    # ---- pfx_wrap_ring(a = addr) -> a = (addr & ring_mod) | ring_base ----
    L("pfx_wrap_ring")
    e(f"and #>${ring_mod:06x},a", f"or #>${ring_base:06x},a")
    a.emit(D.RTS)

    # ---- pfx_xfade_s(a = mix Q23, x1 = dry, y1 = wet) -> a1 = dry*(1-mix) + wet*mix ----
    L("pfx_xfade_s")
    ld(PFX_ONE, "b")
    e("move a1,y0", "sub y0,b", "move b1,x0")
    e("mpy x1,x0,a", "mac y1,y0,a")
    a.emit(D.RTS)

    # ---- pfx_svf_step(x0 = dry_q23, r3 = &F1) -> a1 = filtered/mixed Q23 ----
    L("pfx_svf_step")
    st("x0", PFX_TMP5)
    e("tfr x0,a", "asr #3,a,a")
    st("a1", PFX_TMP3)
    e("move x:(r3)+,y1", "move x:(r3)-,b")
    e("sub b,a", "move a,x1")
    ld(PFX_FLT_A1, "x0"); e("mpy x0,y1,a")
    ld(PFX_FLT_A2, "x0"); e("mac x1,x0,a")
    st("a1", PFX_TMP4)
    e("asl a", "sub y1,a", "move #>$400000,x0", "cmp x0,a", "tgt x0,a")
    e("move #>$c00000,x0", "cmp x0,a", "tlt x0,a", "move a1,x:(r3)+")
    e("move x:(r3),b")
    ld(PFX_FLT_A2, "x0"); e("mac x0,y1,b")
    ld(PFX_FLT_A3, "x0"); e("mac x1,x0,b")
    e("move b,a", "asl a", "move x:(r3),x0", "sub x0,a", "move a1,x:(r3)")
    ld(PFX_TMP4, "x0")
    e("move #>$233333,y0", "mpy y0,x0,a", "asl a")
    e("neg a", "sub b,a")
    ld(PFX_TMP3, "x0")
    e("add x0,a")
    e("move #>$0fffff,x0", "cmp x0,a", "tgt x0,a")
    e("move #>$f00000,x0", "cmp x0,a", "tlt x0,a")
    e("asl #3,a,a")
    e("move a1,y1")
    ld(PFX_TMP5, "x1")
    ld(PFX_FLT_MIX, "a")
    a.emit(J("al"), "pfx_xfade_s")


def code(
    base: int = PFX_BASE,
    *,
    ring_base: int = PFX_RING_BASE,
    ring_mod: int = PFX_RING_MOD,
    rep_max: int = 16000,
    rev_max: int = 7936,
    tape_decel: int = 437,
    dub_echo: bool = True,
    lim_target: int = PFX_LIM_ENTRY,
) -> tuple[list[int], dict[str, int]]:
    """Assemble Performance FX native DSP56300 engine starting at P:`base`."""
    a = _ShortAsm(base)
    _build(
        a,
        ring_base=ring_base,
        ring_mod=ring_mod,
        rep_max=rep_max,
        rev_max=rev_max,
        tape_decel=tape_decel,
        dub_echo=dub_echo,
        lim_target=lim_target,
    )
    return a.assemble()


def check_do_hazards(words: list[int], base: int = PFX_BASE) -> list[tuple[int, str]]:
    """Return any DO-loop LA-2..LA illegal instructions inside `words`."""
    from dspasm_cache import dis_listing
    lines = dis_listing(words, base)
    do_ends: list[int] = []
    addr_op: list[tuple[int, str]] = []
    for ln in lines:
        parts = ln.split(":", 1)
        if len(parts) < 2:
            continue
        try:
            pc = int(parts[0].strip(), 16)
        except ValueError:
            continue
        addr_op.append((pc, parts[1].strip()))
        if " do " in parts[1]:
            tail = parts[1].split(",")[-1].strip().lstrip(">$")
            try:
                do_ends.append(int(tail, 16))
            except ValueError:
                pass
    bad: list[tuple[int, str]] = []
    bad_mnem = ("jsr", "jmp", "bra", "bsr", "rts", "rti", "do ", "rep ", "j", "b")
    for la in do_ends:
        for pc, txt in addr_op:
            if la - 2 <= pc <= la:
                op = txt.split()[1] if len(txt.split()) >= 2 else ""
                if (op.startswith(bad_mnem) and op not in ("bclr", "bset", "bchg", "btst", "bit")) or (
                    op.startswith("t") and op not in ("tst", "tfr")
                ):
                    bad.append((pc, txt))
    return bad


if __name__ == "__main__":
    ws, lbls = code(PFX_BASE)
    hazards = check_do_hazards(ws, PFX_BASE)
    print(f"perf_fx_dsp: {len(ws)} / {PFX_MAX_WORDS} words @ P:${PFX_BASE:04x}..P:${PFX_BASE + len(ws) - 1:04x} (free: {PFX_MAX_WORDS - len(ws)})")
    print(f"DO-loop hazards: {len(hazards)}")
    assert len(ws) <= PFX_MAX_WORDS, f"Overflow: {len(ws)} > {PFX_MAX_WORDS}"
    assert not hazards, hazards
