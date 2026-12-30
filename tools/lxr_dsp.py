"""Native DSP56300 Erica Synths LXR-02 / Elixir 6-voice drum synth (Core 0, Synth 2).

Exact fixed-point DSP56300 port of dmajka/elixir (port/lxr_port.c):
- 6 drum voices: DRUM1 (0), DRUM2 (1), DRUM3 (2), SNARE (3), CYM (4), HAT (5)
- Dual oscillators (SINE, TRI, SAW, REC, CLOCKED NOISE, PWM) + mod2 for CYM/HAT
- Choke groups, linear/exponential shaped AEG, squared PEG & pitch-snap + transient burst
- Cytomic ZDF SVF (F_LP=1, F_HP=2, F_BP=3, F_UBP=4, F_NOTCH=5, F_PEAK=6, F_OFF=8/0)
  sharing LUT_SVF_G (X:$3D00) with obv_dsp.py
- 7 waveshapers (SH_LXR..SH_TAPE), sample-rate decimator, bitcrusher, tilt EQ, stereo pan
- Master softclip sharing LUT_TANH (X:$3E00) -> writes 32 stereo frames to Y:$0880..$08BF
  without touching Synth 1 output Y:$0840..$087F.
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import dsp56 as D  # noqa: E402
from dspasm_cache import assemble  # noqa: E402

LUT_SINE = 0x3D00
LUT_TANH = 0x3E00
Y_S2_OUT = 0x0880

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

# ---------------------------------------------------------------------------
# Enums matching port/lxr_port.c verbatim
# ---------------------------------------------------------------------------
V_DRUM1, V_DRUM2, V_DRUM3, V_SNARE, V_CYM, V_HAT = 0, 1, 2, 3, 4, 5
TOPO_DRUM, TOPO_SNARE, TOPO_CYM, TOPO_HAT = 0, 1, 2, 3
NVOICE = 6
BLK = 32

W_SINE, W_TRI, W_SAW, W_REC, W_NOISE, W_PWM = 0, 1, 2, 3, 4, 5
F_LP, F_HP, F_BP, F_UBP, F_NOTCH, F_PEAK, F_LP2, F_OFF = 1, 2, 3, 4, 5, 6, 7, 8
SH_LXR, SH_FOLD, SH_CLIP, SH_ASYM, SH_RECT, SH_FUZZ, SH_TAPE, SH_SFOLD, SH_BITE = 0, 1, 2, 3, 4, 5, 6, 7, 8
EG_STOPPED, EG_A, EG_D, EG_REPEAT = 0, 1, 2, 3

LXR_MAGIC_VAL = 0xAA55AA

# ---------------------------------------------------------------------------
# Core 0 X-RAM and Y-RAM map (completely disjoint from obv_dsp X:$3340..$34FF)
# ---------------------------------------------------------------------------
LXR_MAGIC = 0x3500
LXR_VOLUME = 0x3501     # Q23 [0..0x7FFFFF]
LXR_M0_SV = 0x3670
LXR_M1_SV = 0x3671
LXR_M2_SV = 0x3672
LXR_M3_SV = 0x3673
LXR_M4_SV = 0x3674
LXR_M5_SV = 0x3675
LXR_M6_SV = 0x3676
LXR_R6_SV = 0x3677
L_SH_C = 0x3678
LXR_BITE_Z = 0x3679     # 6 words: per-voice SH_BITE 1-sample pre-emphasis state ($3679..$367E)
L_VPTR = 0x3507
L_VIDX = 0x3508
L_A1 = 0x3509
L_A2 = 0x350A
L_A3 = 0x350B
L_K_HALF = 0x350C
L_GAIN_CUR = 0x350D
L_GAIN_STEP = 0x350E
L_OSC_WAVE = 0x350F
L_OSC_INC = 0x3510
L_OSC_PW = 0x3511
L_OSC_GAIN = 0x3512
L_OSC_FMQ = 0x3513
L_OSC_FM_PTR = 0x3514   # Y-RAM pointer of FM buffer (0 = no FM)
L_OSC_PH_PTR = 0x3515   # X-RAM pointer of [ph, noise_state]
L_INC0_EFF = 0x3516
L_FM2_EFF = 0x3517
L_TMP0 = 0x3518
L_TMP1 = 0x3519
L_TMP2 = 0x351A
L_TMP3 = 0x351B
L_SIGN = 0x351C
L_SHAPE_DRV = 0x351D
L_PE_Q23 = 0x351E
L_DEC_STEP = 0x351F

LXR_VOICES_BASE = 0x3520
LV_STRIDE = 56
LXR_VOICES_END = LXR_VOICES_BASE + NVOICE * LV_STRIDE  # 0x3670 (well below 0x3C00)
LXR_LP24_STATE = 0x36E0  # 12 words: 6 voices * [F3, F4] Q20 for 24 dB/oct F_LP2

# Per-voice mailbox fields (+0..+36, skipping +1 LV_SEEN) and DSP internal state (+37..+55)
LV_TRIG = 0
LV_SEEN = 1
LV_CHOKE = 2
LV_OSC_WAVE = 3
LV_OSC_INC = 4
LV_MOD_WAVE = 5
LV_MOD_INC = 6
LV_MOD2_WAVE = 7
LV_MOD2_INC = 8
LV_FM1 = 9              # Q23 depth (or mod mix when LV_MIX & 1 for DRUM1..3)
LV_FM2 = 10             # Q23 mod2 level for CYM/HAT
LV_MIX = 11             # SNARE mod/osc mix (Q23); for DRUM1..3 bit 0 != 0 means osc+mod sum
LV_PWM = 12             # unsigned 24-bit offset
LV_PEG_DEC = 13         # Q23 per-block decrement
LV_PEG_AMT = 14         # Q18 pitch ratio sweep [0..32.0 = 0..0x7FFFFF]
LV_SNAP_AMT = 15        # Q18 click/snap pitch sweep [0..24.0 = 0..0x600000]
LV_SNAP_DEC = 16        # Q23 per-block decrement
LV_TR_VOL = 17          # Q23 transient click burst level
LV_TR_DEC = 18          # Q23 transient per-block decay
LV_AEG_ATK = 19         # Q23 per-block attack step (>=0x7F0000 = instant)
LV_AEG_DEC = 20         # Q23 per-block decay step
LV_AEG_SLOPE = 21       # Q23 signed rational slope parameter s [-0x7FFFFF..+0x7FFFFF]
LV_FTYPE = 22           # 1..6, 0/8=off
LV_FCUT = 23            # Q19 direct Cytomic g coefficient (FILT_G << 3)
LV_FRESO = 24           # Q23 [0..0x7FFFFF]
LV_DRIVE = 25           # Q23 post-VCA waveshaper drive [0..0x7FFFFF]
LV_SHAPE = 26           # 0..8
LV_DECIM = 27           # Q23 sample-rate step (0x7FFFFF = off/48kHz)
LV_BITS = 28            # 24-bit mask (0xFFFFFF = off)
LV_TILT = 29            # Q23 signed [-0x600000..+0x600000]
LV_VOL = 30             # Q23 voice level * velocity
LV_PAN_L = 31           # Q23
LV_PAN_R = 32           # Q23
LV_PEG_SLOPE = 33       # Q23 signed rational slope parameter s for PEG
LV_AEG_REPEAT = 34      # clap repeat count (0 = normal)
LV_FDRIVE = 35          # Q20 SVF input drive (0.4..6.4)
LV_PH0_INIT = 36        # initial 24-bit osc0 phase on trigger (TR_OFFSET)
LV_PH0 = 37             # osc phase
LV_PH1 = 38             # mod phase
LV_PH2 = 39             # mod2 phase
LV_NOISE0 = 40          # osc clocked noise LCG
LV_NOISE1 = 41          # mod clocked noise LCG
LV_NOISE2 = 42          # mod2 clocked noise LCG
LV_AEG_STG = 43         # 0=STOPPED, 1=A, 2=D, 3=REPEAT
LV_AEG_VAL = 44         # Q23 [0..0x7FFFFF]
LV_GAIN_PREV = 45       # Q23
LV_PEG_VAL = 46         # Q23
LV_SNAP_VAL = 47        # Q23
LV_TR_VAL = 48          # Q23
LV_F1 = 49              # Q20 SVF ic1eq
LV_F2 = 50              # Q20 SVF ic2eq
LV_DEC_CNT = 51         # Q23 decimator phase
LV_DEC_HOLD = 52        # Q20 decimator held sample
LV_TILT_LP = 53         # Q20 tilt EQ 1-pole state
LV_SH_Z = 54            # Q20 shaper LP / DC state
LV_AEG_RCNT = 55        # remaining repeat count

# Y-RAM buffers (disjoint from Y:$3340..$37FF used by obv_dsp)
Y_LXR_OUT = Y_S2_OUT  # 0x0880..0x08BF (64 words interleaved L, R)
Y_MIX_BUF = 0x3800      # 64 words (32 Q20 stereo frames)
Y_BUF_A = 0x3840        # 32 mono Q20 samples
Y_BUF_B = 0x3860        # 32 mono Q20 samples
Y_BUF_C = 0x3880        # 32 mono Q20 samples

LCG_K = 0x2545F5
LCG_C = 0x1B56C9


def _build(a: D.Asm):
    D.use_shortx()
    D.use_shortbr()
    D.use_shortmsb()
    D.use_shortalu()

    _SHORTX_REGS = frozenset(("x0", "x1", "y0", "y1", "a0", "b0", "a1", "b1", "a", "b"))
    r6_live = [False]

    def e(*lines: str):
        for s in lines:
            for ws in assemble([s]):
                op = s.split()[0] if s else ""
                if op in ("mpy", "mac"):
                    rest = s.split(None, 1)[1].strip()
                    if " " in rest:
                        assert len(ws) == 1 and (ws[0] & 0xFF0000) != 0x010000, (
                            f"Unsafe DSP56300 parallel mpy/mac assembled to {hex(ws[0])}: {s!r}"
                        )
                    else:
                        assert len(ws) == 1 and (ws[0] & 0xFF0000) == 0x200000, (
                            f"Unsafe DSP56300 mpy/mac register pair assembled to {hex(ws[0])}: {s!r}"
                        )
                a.emit(D.mark([(s, ws)]))

    L = a.label

    def ld(addr: int, reg: str = "a"):
        if r6_live[0] and LXR_MAGIC <= addr <= LXR_MAGIC + 63 and reg in _SHORTX_REGS:
            e(f"move x:(r6+{addr - LXR_MAGIC}),{reg}")
        else:
            e(f"move x:>${addr:x},{reg}")

    def st(reg: str, addr: int):
        if r6_live[0] and LXR_MAGIC <= addr <= LXR_MAGIC + 63 and reg in _SHORTX_REGS:
            e(f"move {reg},x:(r6+{addr - LXR_MAGIC})")
        else:
            e(f"move {reg},x:>${addr:x}")

    def jsr_to(lbl: str):
        a.emit(D.jsr, lbl)

    def emit_softsat_body_q20():
        # Inline C^1 cubic softclip body (expects |a| <= 1.5 [$180000] Q20).
        # Clobbers: a, x0, x1, y0 (preserves y1).
        e("asl #2,a,a", "move a,x0", "move #>$555555,y0", "mpy y0,x0,a", "asl a", "move a,x0")
        e("mpy x0,x0,a", "move a,x1")
        e("mpy x1,x0,a", "move a,x1")
        e("move #>$600000,y0", "mpy y0,x0,a", "move #>$e00000,y0", "mac x1,y0,a", "asr #2,a,a")

    def emit_softsat_q20():
        # Inline C^1 cubic softclip: y = x - (4/27)*x^3 on |x|<=1.5, clamped +-1.0 ($100000 Q20).
        # Input: a (Q20). Output: a (Q20). Clobbers: a, x0, x1, y0.
        e("move #>$180000,x0", "move #>$e80000,x1", "cmp x0,a", "tgt x0,a", "cmp x1,a", "tlt x1,a")
        emit_softsat_body_q20()

    def emit_knee4_q20(tag: str, thresh: int = 0x080000):
        # Fast 4:1 soft-knee compression above `thresh` (Q20), clamped at +-1.0 ($100000).
        # Non-destructive linear path (leaves `a` untouched when |a| <= thresh).
        # Clobbers: b, x0 (and a only when compressed). DO-loop safe if followed by >=2 words before LA.
        e("tfr a,b", "abs b", f"move #>${thresh:x},x0", "cmp x0,b"); a.emit(J("le"), f"{tag}_ok")
        e("sub x0,b", "asr #2,b,b", "add x0,b", "move #>$100000,x0", "cmp x0,b", "tgt x0,b")
        e("tst a"); a.emit(J("ge"), f"{tag}_pos")
        e("neg b")
        L(f"{tag}_pos"); e("tfr b,a")
        L(f"{tag}_ok")

    # -----------------------------------------------------------------------
    # Entry point: lxr_entry (Synth 2 Core 0 slot -> Y:$0880..$08BF)
    # -----------------------------------------------------------------------
    L("lxr_entry")
    e("move m0,a"); st("a", LXR_M0_SV)
    e("move #>$ffffff,a", "move a1,m0", f"move #>${LXR_M1_SV:x},r0", "nop")
    e("move m1,x:(r0)+", "move m2,x:(r0)+", "move m3,x:(r0)+", "move m4,x:(r0)+",
      "move m5,x:(r0)+", "move m6,x:(r0)+", "move r6,x:(r0)+")
    e("move a1,m1", "move a1,m2", "move a1,m3", "move a1,m4", "move a1,m5", "move a1,m6")
    e(f"move #>${LXR_MAGIC:x},r6")
    r6_live[0] = True

    ld(LXR_MAGIC, "a")
    e(f"move #>${LXR_MAGIC_VAL:x},x0", "cmp x0,a")
    a.emit(J("ne"), "lxr_exit_zero")

    # Zero 32-frame Q20 stereo accumulator Y:$3800..$383F (64 words)
    e(f"move #>${Y_MIX_BUF:x},r0", "clr a")
    a.emit(do_imm(64), "lxr_z1")
    L("lxr_z1"); e("move a,y:(r0)+")

    # Loop over 6 drum voices: v = 0..5 (L_DEC_STEP tracks any active voice)
    e("clr a"); st("a", L_VIDX); st("a", L_DEC_STEP)
    e(f"move #>${LXR_VOICES_BASE:x},a"); st("a", L_VPTR)

    L("lxr_vloop")
    ld(L_VPTR, "r3")
    e("nop")

    # Check LV_TRIG != LV_SEEN -> reset voice envelopes, phases, filter & decimator (all topologies)
    e(f"move x:(r3+{LV_TRIG}),a", f"move x:(r3+{LV_SEEN}),x0", "cmp x0,a")
    a.emit(J("eq"), "lxr_no_trig")
    e(f"move a,x:(r3+{LV_SEEN})")
    e(f"move x:(r3+{LV_AEG_STG}),x1"); st("x1", L_TMP3)
    e(f"move x:(r3+{LV_PH0_INIT}),b", f"move b,x:(r3+{LV_PH0})")
    e("clr a")
    e(f"move a,x:(r3+{LV_CHOKE})", f"move a,x:(r3+{LV_PH1})", f"move a,x:(r3+{LV_PH2})")
    e(f"move a,x:(r3+{LV_SH_Z})", f"move a,x:(r3+{LV_TILT_LP})")
    e(f"move a,x:(r3+{LV_F1})", f"move a,x:(r3+{LV_F2})")
    ld(L_VIDX, "b"); e("asl b", f"add #>${LXR_LP24_STATE:x},b", "move b1,r4", "nop", "move a,x:(r4)+", "move a,x:(r4)")
    ld(L_VIDX, "b"); e(f"add #>${LXR_BITE_Z:x},b", "move b1,r4", "nop", "move a,x:(r4)")
    e(f"move a,x:(r3+{LV_DEC_CNT})", f"move a,x:(r3+{LV_DEC_HOLD})")
    e("move #>$7fffff,b")
    e(f"move b,x:(r3+{LV_PEG_VAL})", f"move b,x:(r3+{LV_SNAP_VAL})", f"move b,x:(r3+{LV_TR_VAL})")
    e(f"move x:(r3+{LV_AEG_REPEAT}),a", "tst a")
    a.emit(J("eq"), "lxr_trig_norm")
    e(f"move a,x:(r3+{LV_AEG_RCNT})", f"move #>{EG_REPEAT},b", f"move b,x:(r3+{LV_AEG_STG})")
    a.emit(J("al"), "lxr_atk_inst")
    L("lxr_trig_norm")
    e("move #>1,b", f"move b,x:(r3+{LV_AEG_STG})")
    e(f"move x:(r3+{LV_AEG_ATK}),a", "move #>$7f0000,x0", "cmp x0,a")
    a.emit(J("ge"), "lxr_atk_inst")
    e("clr a", f"move a,x:(r3+{LV_AEG_VAL})", f"move a,x:(r3+{LV_GAIN_PREV})")
    a.emit(J("al"), "lxr_trig_seeds")
    L("lxr_atk_inst")
    e("move #>$7fffff,a", f"move a,x:(r3+{LV_AEG_VAL})")
    ld(L_TMP3, "b"); e("tst b"); a.emit(J("eq"), "lxr_atk_cold")
    e("clr b", f"move b,x:(r3+{LV_GAIN_PREV})"); a.emit(J("al"), "lxr_trig_seeds")
    L("lxr_atk_cold")
    e(f"move x:(r3+{LV_VOL}),b", f"move b,x:(r3+{LV_GAIN_PREV})")
    L("lxr_trig_seeds")
    for n_off, seed in ((LV_NOISE0, 0x13579B), (LV_NOISE1, 0x2468AD), (LV_NOISE2, 0x765431)):
        e(f"move x:(r3+{n_off}),a", "tst a"); a.emit(J("ne"), f"lxr_ns_{n_off}")
        e(f"move #>${seed:x},a", "move r3,x0", "add x0,a", f"move a,x:(r3+{n_off})")
        L(f"lxr_ns_{n_off}")
    L("lxr_no_trig")

    # Skip voice if AE_STG == EG_STOPPED
    e(f"move x:(r3+{LV_AEG_STG}),a", "tst a")
    a.emit(J("ne"), "lxr_vactive")
    e("clr a", f"move a,x:(r3+{LV_GAIN_PREV})")
    a.emit(J("al"), "lxr_vnext")

    L("lxr_vactive")
    e("move #>1,a"); st("a", L_DEC_STEP)
    # Check choke flag -> rapid click-free ~4 ms choke decay
    e(f"move x:(r3+{LV_CHOKE}),a", "tst a"); a.emit(J("eq"), "lxr_aeg_norm")
    e(f"move x:(r3+{LV_AEG_VAL}),y0", "move #>$300000,x0", "mpy y0,x0,a")
    e("move #>$008000,x0", "cmp x0,a"); a.emit(J("gt"), "lxr_chk_ok")
    e("clr a", f"move a,x:(r3+{LV_AEG_VAL})", f"move a,x:(r3+{LV_AEG_STG})", f"move a,x:(r3+{LV_CHOKE})")
    a.emit(J("al"), "lxr_aeg_shaped")
    L("lxr_chk_ok")
    e(f"move a,x:(r3+{LV_AEG_VAL})")
    a.emit(J("al"), "lxr_aeg_shaped")

    L("lxr_aeg_norm")
    # Update slope EG (EG_REPEAT=3, EG_A=1, EG_D=2)
    e(f"move x:(r3+{LV_AEG_STG}),b", f"move x:(r3+{LV_AEG_VAL}),a")
    e(f"cmp #>{EG_REPEAT},b"); a.emit(J("ne"), "lxr_aeg_chk_a")
    e("tst a"); a.emit(J("le"), "lxr_rep_retrig")
    e(f"move x:(r3+{LV_AEG_ATK}),x0", "sub x0,a"); a.emit(J("al"), "lxr_aeg_st")
    L("lxr_rep_retrig")
    e(f"move x:(r3+{LV_AEG_RCNT}),b", "sub #>1,b", f"move b,x:(r3+{LV_AEG_RCNT})")
    e("tst b"); a.emit(J("gt"), "lxr_rep_top")
    e(f"move #>{EG_D},b", f"move b,x:(r3+{LV_AEG_STG})")
    L("lxr_rep_top")
    e("move #>$7fffff,a"); a.emit(J("al"), "lxr_aeg_st")

    L("lxr_aeg_chk_a")
    e("cmp #>1,b"); a.emit(J("ne"), "lxr_aeg_dec")
    e(f"move x:(r3+{LV_AEG_ATK}),x0", "add x0,a", "move #>$7fffff,x0", "cmp x0,a")
    a.emit(J("lt"), "lxr_aeg_st")
    e("move x0,a", "move #>2,b", f"move b,x:(r3+{LV_AEG_STG})")
    a.emit(J("al"), "lxr_aeg_st")
    L("lxr_aeg_dec")
    e(f"move x:(r3+{LV_AEG_DEC}),x0", "sub x0,a", "cmp #>0,a")
    a.emit(J("gt"), "lxr_aeg_st")
    e("clr a", f"move a,x:(r3+{LV_AEG_STG})")
    L("lxr_aeg_st")
    e(f"move a,x:(r3+{LV_AEG_VAL})")

    # Exact rational curve shape: lxr_eg_shape(a=v, b=s) -> shaped_aeg in Q23
    L("lxr_aeg_shaped")
    e(f"move x:(r3+{LV_AEG_SLOPE}),b"); jsr_to("lxr_eg_shape")
    e(f"move x:(r3+{LV_VOL}),x0", "move a,y0", "mpy y0,x0,a")   # a = target_gain = shaped * vol
    e(f"move x:(r3+{LV_GAIN_PREV}),b")
    st("b", L_GAIN_CUR)
    e(f"move a,x:(r3+{LV_GAIN_PREV})")
    e("sub b,a", "asr #5,a,a")                                  # 32-sample block ramp step
    st("a", L_GAIN_STEP)

    # PEG (shaped with LV_PEG_SLOPE) + SNAP (squared) pitch sweep -> Q18 amounts (0..32x)
    e(f"move x:(r3+{LV_PEG_VAL}),a", f"move x:(r3+{LV_PEG_DEC}),x0", "sub x0,a")
    e("clr b", "cmp b,a", "tlt b,a", f"move a,x:(r3+{LV_PEG_VAL})")
    e(f"move x:(r3+{LV_PEG_SLOPE}),b"); jsr_to("lxr_eg_shape")
    st("a", L_PE_Q23)

    e(f"move x:(r3+{LV_SNAP_VAL}),a", f"move x:(r3+{LV_SNAP_DEC}),x0", "sub x0,a")
    e("clr b", "cmp b,a", "tlt b,a", f"move a,x:(r3+{LV_SNAP_VAL})")
    e("move a,y0", "mpy y0,y0,a", "move a,y1")                  # y1 = snap^2 (Q23)

    # Pitch mult in Q18: 1.0 + peg_amt*pe + snap_amt*snap^2 -> asl #5 -> Q24
    ld(L_PE_Q23, "y0"); e(f"move x:(r3+{LV_PEG_AMT}),x0", "mpy y0,x0,b")
    e(f"move x:(r3+{LV_SNAP_AMT}),x0", "mac x0,y1,b")           # b = mod factor in Q18
    e("move b,x0", f"move x:(r3+{LV_OSC_INC}),y1")
    e("mpy x0,y1,a", "asl #5,a,a", "add y1,a")                  # effective inc0
    e("move #>$700000,x0", "cmp x0,a", "tgt x0,a", "move #>1,x0", "cmp x0,a", "tlt x0,a")
    st("a", L_INC0_EFF)

    # Transient envelope step (LV_TR_VAL -= LV_TR_DEC)
    e(f"move x:(r3+{LV_TR_VAL}),a", f"move x:(r3+{LV_TR_DEC}),x0", "sub x0,a")
    e("clr b", "cmp b,a", "tlt b,a", f"move a,x:(r3+{LV_TR_VAL})")

    # -----------------------------------------------------------------------
    # Voice Topology Dispatch (TOPO_DRUM=0, TOPO_SNARE=1, TOPO_CYM=2, TOPO_HAT=3)
    # -----------------------------------------------------------------------
    e(f"move x:(r3+{LV_OSC_WAVE}),a", "asr #8,a,a", "move a1,x0", "move x0,a", "and #>3,a", "cmp #>1,a")
    a.emit(J("eq"), "lxr_topo_snare")
    e("cmp #>2,a")
    a.emit(J("ge"), "lxr_topo_metal")

    # ---- Topology 0: DRUM ----
    e(f"move x:(r3+{LV_MIX}),a", "and #>1,a")
    a.emit(J("eq"), "lxr_drum_fm")
    # Mix oscs: Y_BUF_A = osc*(1-fm1) + mod*fm1
    e("move #>$7fffff,b", f"move x:(r3+{LV_FM1}),x0", "sub x0,b")
    st("b", L_OSC_GAIN)
    ld(L_INC0_EFF, "a"); st("a", L_OSC_INC)
    e(f"move x:(r3+{LV_OSC_WAVE}),a", "and #>$ff,a"); st("a", L_OSC_WAVE)
    e(f"move x:(r3+{LV_PWM}),a"); st("a", L_OSC_PW)
    e("clr a"); st("a", L_OSC_FM_PTR)
    e(f"lua (r3+{LV_PH0}),r1", "move r1,a"); st("a", L_OSC_PH_PTR)
    e(f"move #>${Y_BUF_A:x},r0")
    jsr_to("lxr_osc_blk")
    e(f"move x:(r3+{LV_FM1}),a", "tst a"); a.emit(J("eq"), "lxr_drum_post_osc")
    st("a", L_OSC_GAIN)
    e(f"move x:(r3+{LV_MOD_INC}),a"); st("a", L_OSC_INC)
    e(f"move x:(r3+{LV_MOD_WAVE}),a"); st("a", L_OSC_WAVE)
    e(f"lua (r3+{LV_PH1}),r1", "move r1,a"); st("a", L_OSC_PH_PTR)
    e(f"move #>${Y_BUF_B:x},r0")
    jsr_to("lxr_osc_blk")
    jsr_to("lxr_add_ab")
    a.emit(J("al"), "lxr_drum_post_osc")

    L("lxr_drum_fm")
    e(f"move x:(r3+{LV_FM1}),a", "tst a"); a.emit(J("eq"), "lxr_drum_plain")
    st("a", L_OSC_GAIN)
    e(f"move x:(r3+{LV_MOD_INC}),a"); st("a", L_OSC_INC)
    e(f"move x:(r3+{LV_MOD_WAVE}),a"); st("a", L_OSC_WAVE)
    e(f"move x:(r3+{LV_PWM}),a"); st("a", L_OSC_PW)
    e("clr a"); st("a", L_OSC_FM_PTR)
    e(f"lua (r3+{LV_PH1}),r1", "move r1,a"); st("a", L_OSC_PH_PTR)
    e(f"move #>${Y_BUF_B:x},r0")
    jsr_to("lxr_osc_blk")
    # osc modulated by Y_BUF_B * (LV_FM1 * pe)
    e(f"move x:(r3+{LV_FM1}),x0"); ld(L_PE_Q23, "y0"); e("mpy y0,x0,a"); st("a", L_OSC_FMQ)
    e(f"move #>${Y_BUF_B:x},a"); st("a", L_OSC_FM_PTR)
    a.emit(J("al"), "lxr_drum_osc_go")

    L("lxr_drum_plain")
    e("clr a"); st("a", L_OSC_FM_PTR)
    L("lxr_drum_osc_go")
    e("move #>$7fffff,a"); st("a", L_OSC_GAIN)
    ld(L_INC0_EFF, "a"); st("a", L_OSC_INC)
    e(f"move x:(r3+{LV_OSC_WAVE}),a", "and #>$ff,a"); st("a", L_OSC_WAVE)
    e(f"move x:(r3+{LV_PWM}),a"); st("a", L_OSC_PW)
    e(f"lua (r3+{LV_PH0}),r1", "move r1,a"); st("a", L_OSC_PH_PTR)
    e(f"move #>${Y_BUF_A:x},r0")
    jsr_to("lxr_osc_blk")

    L("lxr_drum_post_osc")
    jsr_to("lxr_add_trans")
    e(f"move #>${Y_BUF_A:x},r0")
    jsr_to("lxr_svf_blk")
    a.emit(J("al"), "lxr_vca_post")

    # ---- Topology 3: SNARE ----
    L("lxr_topo_snare")
    e("move #>$733333,a"); st("a", L_OSC_GAIN)                  # noise * 0.9 (exact voices.c)
    e(f"move x:(r3+{LV_MOD_INC}),a"); st("a", L_OSC_INC)
    e(f"move x:(r3+{LV_MOD_WAVE}),a"); st("a", L_OSC_WAVE)
    e(f"move x:(r3+{LV_PWM}),a"); st("a", L_OSC_PW)
    e("clr a"); st("a", L_OSC_FM_PTR)
    e(f"lua (r3+{LV_PH1}),r1", "move r1,a"); st("a", L_OSC_PH_PTR)
    e(f"move #>${Y_BUF_A:x},r0")
    jsr_to("lxr_osc_blk")
    e(f"move #>${Y_BUF_A:x},r0")
    jsr_to("lxr_svf_blk")
    # Body osc in Y_BUF_B at gain (1 - LV_MIX)
    e("move #>$7fffff,a", f"move x:(r3+{LV_MIX}),x0", "sub x0,a"); st("a", L_OSC_GAIN)
    ld(L_INC0_EFF, "a"); st("a", L_OSC_INC)
    e(f"move x:(r3+{LV_OSC_WAVE}),a", "and #>$ff,a"); st("a", L_OSC_WAVE)
    e(f"lua (r3+{LV_PH0}),r1", "move r1,a"); st("a", L_OSC_PH_PTR)
    e(f"move #>${Y_BUF_B:x},r0")
    jsr_to("lxr_osc_blk")
    # Blend Y_BUF_A = Y_BUF_A * LV_MIX + Y_BUF_B
    e(f"move x:(r3+{LV_MIX}),y1", f"move #>${Y_BUF_A:x},r0", f"move #>${Y_BUF_B:x},r1", "nop")
    a.emit(do_imm(BLK), "lxr_snr_end")
    e("move y:(r0),x0", "mpy x0,y1,a", "move y:(r1)+,b", "add b,a")
    L("lxr_snr_end"); e("move a,y:(r0)+")
    jsr_to("lxr_add_trans")
    a.emit(J("al"), "lxr_vca_post")

    # ---- Topology 4..5: CYM / HAT ----
    L("lxr_topo_metal")
    e(f"move x:(r3+{LV_FM1}),a"); st("a", L_OSC_GAIN)
    e(f"move x:(r3+{LV_MOD_INC}),a"); st("a", L_OSC_INC)
    e(f"move x:(r3+{LV_MOD_WAVE}),a"); st("a", L_OSC_WAVE)
    e(f"move x:(r3+{LV_PWM}),a"); st("a", L_OSC_PW)
    e("clr a"); st("a", L_OSC_FM_PTR)
    e(f"lua (r3+{LV_PH1}),r1", "move r1,a"); st("a", L_OSC_PH_PTR)
    e(f"move #>${Y_BUF_B:x},r0")
    jsr_to("lxr_osc_blk")
    e(f"move x:(r3+{LV_FM2}),a", "tst a"); a.emit(J("eq"), "lxr_met_no2")
    st("a", L_OSC_GAIN)
    e(f"move x:(r3+{LV_MOD2_INC}),a"); st("a", L_OSC_INC)
    e(f"move x:(r3+{LV_MOD2_WAVE}),a"); st("a", L_OSC_WAVE)
    e(f"lua (r3+{LV_PH2}),r1", "move r1,a"); st("a", L_OSC_PH_PTR)
    e(f"move #>${Y_BUF_C:x},r0")
    jsr_to("lxr_osc_blk")
    e(f"move #>${Y_BUF_B:x},r0", f"move #>${Y_BUF_C:x},r1", "nop")
    a.emit(do_imm(BLK), "lxr_bc_end")
    e("move y:(r0),a", "move y:(r1)+,x0", "add x0,a")
    L("lxr_bc_end"); e("move a,y:(r0)+")
    L("lxr_met_no2")
    e("move #>$7fffff,a"); st("a", L_OSC_FMQ)
    e(f"move x:(r3+{LV_OSC_WAVE}),b", "asr #8,b,b", "move b1,x0", "move x0,b", "and #>3,b", f"cmp #>{TOPO_HAT},b"); a.emit(J("ne"), "lxr_met_cym")
    e("move #>$640000,a")                                       # HAT carrier = 0.78x
    L("lxr_met_cym"); st("a", L_OSC_GAIN)
    e(f"move x:(r3+{LV_FM1}),a", f"move x:(r3+{LV_FM2}),x0", "or x0,a")
    a.emit(J("eq"), "lxr_met_nofm")
    e(f"move #>${Y_BUF_B:x},a")
    L("lxr_met_nofm")
    st("a", L_OSC_FM_PTR)
    ld(L_INC0_EFF, "a"); st("a", L_OSC_INC)
    e(f"move x:(r3+{LV_OSC_WAVE}),a", "and #>$ff,a"); st("a", L_OSC_WAVE)
    e(f"lua (r3+{LV_PH0}),r1", "move r1,a"); st("a", L_OSC_PH_PTR)
    e(f"move #>${Y_BUF_A:x},r0")
    jsr_to("lxr_osc_blk")
    e(f"move #>${Y_BUF_A:x},r0")
    jsr_to("lxr_svf_blk")
    jsr_to("lxr_add_trans")

    # -----------------------------------------------------------------------
    # VCA Ramp + Waveshaper + Decimator + Bitcrush + Tilt + Stereo Pan
    # -----------------------------------------------------------------------
    L("lxr_vca_post")
    e(f"move #>${Y_BUF_A:x},r0")
    ld(L_GAIN_CUR, "b"); ld(L_GAIN_STEP, "x1")
    a.emit(do_imm(BLK), "lxr_vca_end")
    e("move b,y0", "move y:(r0),x0", "mpy y0,x0,a", "add x1,b")
    L("lxr_vca_end"); e("move a,y:(r0)+")

    jsr_to("lxr_shape_blk")
    jsr_to("lxr_post_blk")

    # Accumulate Y_BUF_A into stereo Y_MIX_BUF with LV_PAN_L, LV_PAN_R
    e(f"move #>${Y_BUF_A:x},r0", f"move #>${Y_MIX_BUF:x},r1")
    e(f"move x:(r3+{LV_PAN_L}),y0", f"move x:(r3+{LV_PAN_R}),y1")
    a.emit(do_imm(BLK), "lxr_pan_end")
    e("move y:(r0)+,x1")
    e("move y:(r1),a", "mac x1,y0,a", "move a,y:(r1)+")
    e("move y:(r1),a", "mac y1,x1,a")
    L("lxr_pan_end"); e("move a,y:(r1)+")

    L("lxr_vnext")
    ld(L_VIDX, "a"); e("add #>1,a"); st("a", L_VIDX)
    ld(L_VPTR, "a"); e(f"add #>{LV_STRIDE},a"); st("a", L_VPTR)
    e(f"move #>${LXR_VOICES_END:x},x0", "cmp x0,a")
    a.emit(J("lt"), "lxr_vloop")

    # -----------------------------------------------------------------------
    # Master smooth 8:1 polyphonic soft-knee + volume -> Y:$0880..$08BF
    # -----------------------------------------------------------------------
    ld(L_DEC_STEP, "a"); e("tst a"); a.emit(J("eq"), "lxr_exit_zero")
    e(f"move #>${Y_MIX_BUF:x},r0", f"move #>${Y_LXR_OUT:x},r1"); ld(LXR_VOLUME, "y1")
    a.emit(do_imm(64), "lxr_out_end")
    e("move y:(r0)+,x0", "mpy x0,y1,a")
    e("tfr a,b", "abs b", "move #>$100000,x0", "cmp x0,b"); a.emit(J("le"), "lxr_out_lin")
    e("sub x0,b", "asr #3,b,b", "add x0,b", "tst a"); a.emit(J("ge"), "lxr_out_sgn")
    e("neg b")
    L("lxr_out_sgn"); e("tfr b,a")
    e("move #>$180000,x0", "move #>$e80000,x1", "cmp x0,a", "tgt x0,a", "cmp x1,a", "tlt x1,a")
    L("lxr_out_lin")
    emit_softsat_body_q20()
    e("move #>$0fffff,x0", "move #>$f00001,x1")
    e("cmp x0,a", "tgt x0,a", "cmp x1,a", "tlt x1,a")
    L("lxr_out_end"); e("move a,y:(r1)+")
    a.emit(J("al"), "lxr_exit")

    # Zero ONLY Synth 2 Y:$0880..$08BF on idle/unarmed exits (active path overwrites all 64 words)
    L("lxr_exit_zero")
    e(f"move #>${Y_S2_OUT:x},r0", "clr a")
    a.emit(do_imm(64), "lxr_z0")
    L("lxr_z0"); e("move a,y:(r0)+")

    L("lxr_exit")
    r6_live[0] = False
    e(f"move #>${LXR_M1_SV:x},r0", "nop")
    e("move x:(r0)+,m1", "move x:(r0)+,m2", "move x:(r0)+,m3", "move x:(r0)+,m4",
      "move x:(r0)+,m5", "move x:(r0)+,m6", "move x:(r0)+,r6")
    ld(LXR_M0_SV, "a"); e("move a1,m0")
    a.emit(D.RTS)
    r6_live[0] = True

    # =======================================================================
    # Subroutines
    # =======================================================================

    # ---- lxr_osc_blk(r0=out Y buf, L_OSC_WAVE, L_OSC_INC, L_OSC_PW, L_OSC_GAIN, L_OSC_FMQ, L_OSC_FM_PTR, L_OSC_PH_PTR) ----
    L("lxr_osc_blk")
    ld(L_OSC_PH_PTR, "r4"); e("nop")
    e("move x:(r4),b1")                                         # b1 = phase (unsigned 24-bit)
    st("b1", L_TMP0)
    ld(L_OSC_FM_PTR, "a"); e("tst a"); a.emit(J("eq"), "lxr_ob_nofmptr")
    e("move a1,r5")
    L("lxr_ob_nofmptr")

    # If gain == 0 and no FM, fast-advance phase & zero buffer
    ld(L_OSC_GAIN, "b"); e("tst b"); a.emit(J("ne"), "lxr_ob_run")
    ld(L_OSC_FM_PTR, "a"); e("tst a"); a.emit(J("ne"), "lxr_ob_run")
    ld(L_OSC_INC, "a"); e("asl #5,a,a", "move a1,x0"); ld(L_TMP0, "a"); e("add x0,a", "move a1,x:(r4)")
    e("clr a"); a.emit(do_imm(BLK), "lxr_ob_z"); L("lxr_ob_z"); e("move a,y:(r0)+")
    a.emit(D.RTS)

    L("lxr_ob_run")
    ld(L_OSC_WAVE, "b")
    e("cmp #>4,b"); a.emit(J("eq"), "lxr_of_n3_go")              # W_NOISE ignores FM -> always use fast loop
    ld(L_OSC_FM_PTR, "a"); e("tst a"); a.emit(J("ne"), "lxr_ob_fm_run")

    # Fast no-FM path: hoist waveform dispatch once outside DO #32
    e("tst b"); a.emit(J("ne"), "lxr_of_n0")
    # 0 SINE (inlined parabolic sine + phase kept in x1 across block)
    e("move x:(r4),x1")
    a.emit(do_imm(BLK), "lxr_ofs_end")
    e("move x1,x0", "move x0,a", "abs a", "move #>$7fffff,b", "sub a,b", "move b,y0")
    e("mpy y0,x0,a", "asl #2,a,a", "move a,x0", "abs a", "move a,y1")
    e("mpy x0,y1,a", "move a,y1", "move #>$1ccccd,y0", "mpy y1,y0,a")
    e("move #>$633333,y0", "mac y0,x0,a", "asr #3,a,a")
    e("move a,x0"); ld(L_OSC_GAIN, "y0"); e("mpy y0,x0,a", "move a,y:(r0)+")
    e("move x1,a"); ld(L_OSC_INC, "x0"); e("add x0,a")
    L("lxr_ofs_end"); e("move a1,x1")
    e("move x1,x:(r4)")
    a.emit(D.RTS)

    L("lxr_of_n0")
    e("cmp #>1,b"); a.emit(J("ne"), "lxr_of_n1")
    # 1 TRI
    e("clr b", "move x:(r4),b1"); ld(L_OSC_INC, "x1"); ld(L_OSC_GAIN, "y0"); e("move #>$400000,y1")
    a.emit(do_imm(BLK), "lxr_oft_end")
    e("move b1,a", "add y1,a", "move a1,x0", "bchg #23,x0", "move x0,a", "abs a", "sub y1,a", "asl a", "asr #3,a,a")
    e("move a,x0", "mpy y0,x0,a", "move a,y:(r0)+")
    L("lxr_oft_end"); e("add x1,b")
    e("move b1,x:(r4)")
    a.emit(D.RTS)

    L("lxr_of_n1")
    e("cmp #>2,b"); a.emit(J("ne"), "lxr_of_n2")
    # 2 SAW
    e("clr b", "move x:(r4),b1"); ld(L_OSC_INC, "x1"); ld(L_OSC_GAIN, "y0")
    a.emit(do_imm(BLK), "lxr_ofw_end")
    e("move b1,x0", "bchg #23,x0", "move x0,a", "asr #3,a,a", "move a,x0", "mpy y0,x0,a", "move a,y:(r0)+")
    L("lxr_ofw_end"); e("add x1,b")
    e("move b1,x:(r4)")
    a.emit(D.RTS)

    L("lxr_of_n2")
    e("cmp #>3,b"); a.emit(J("ne"), "lxr_of_n3")
    # 3 REC (phase kept in y1 across block)
    e("move #>$f00000,x1", "move x:(r4),y1"); ld(L_OSC_GAIN, "y0")
    a.emit(do_imm(BLK), "lxr_ofr_end")
    e("move y1,x0", "bchg #23,x0", "move x0,a", "tst a", "move #>$100000,b", "tlt x1,b")
    e("move b,x0", "mpy y0,x0,a", "move a,y:(r0)+")
    e("move y1,a"); ld(L_OSC_INC, "x0"); e("add x0,a")
    L("lxr_ofr_end"); e("move a1,y1")
    e("move y1,x:(r4)")
    a.emit(D.RTS)

    L("lxr_of_n3")
    e("cmp #>4,b"); a.emit(J("ne"), "lxr_of_pwm")
    L("lxr_of_n3_go")
    # 4 CLOCKED NOISE (no-FM): single phase step + cached scaled sample in y1 across hold samples
    e("move x:(r4+3),a", "asr #3,a,a", "move a,x0"); ld(L_OSC_GAIN, "y0"); e("mpy y0,x0,a", "move a,y1")
    a.emit(do_imm(BLK), "lxr_ofn_end")
    e("clr a"); ld(L_TMP0, "a1"); e("clr b"); ld(L_OSC_INC, "b1"); e("add b,a"); st("a1", L_TMP0)
    e("move a2,b", "tst b"); a.emit(J("eq"), "lxr_ofnz_emit")
    e(f"move x:(r4+3),x0", f"move #>${LCG_K:x},y0", f"move #>${LCG_C:x},x1")
    e("mpy y0,x0,a", "asr a", "move a0,b", "add x1,b", "move b1,x:(r4+3)")
    e("move b1,a", "asr #3,a,a", "move a,x0"); ld(L_OSC_GAIN, "y0"); e("mpy y0,x0,a", "move a,y1")
    L("lxr_ofnz_emit")
    L("lxr_ofn_end"); e("move y1,y:(r0)+")
    ld(L_TMP0, "a1"); e("move a1,x:(r4)")
    a.emit(D.RTS)

    L("lxr_of_pwm")
    # 5 PWM (no-FM)
    ld(L_OSC_GAIN, "y0"); ld(L_OSC_PW, "y1")
    a.emit(do_imm(BLK), "lxr_ofp_end")
    e("move x:(r4),a1", "move a1,x1", "move a1,x0", "bchg #23,x0", "move x0,b", "asr #3,b,b")
    e("move x1,a", "add y1,a", "move a1,x0", "bchg #23,x0", "move x0,a", "asr #3,a,a")
    e("sub a,b", "tfr b,a", "move #>$100000,x0", "move #>$f00000,x1", "cmp x0,a", "tgt x0,a", "cmp x1,a", "tlt x1,a")
    e("move a,x0", "mpy y0,x0,a", "move a,y:(r0)+")
    e("move x:(r4),a1"); ld(L_OSC_INC, "x0"); e("add x0,a")
    L("lxr_ofp_end"); e("move a1,x:(r4)")
    a.emit(D.RTS)

    # Full unipolar-FM path (L_OSC_FM_PTR != 0): specialize W_SINE & W_TRI, fallback for SAW/REC/PWM
    L("lxr_ob_fm_run")
    e("tst b"); a.emit(J("ne"), "lxr_fm_n0")
    # FM + 0 SINE (branchless unipolar clamp)
    a.emit(do_imm(BLK), "lxr_fms_end")
    e("move y:(r5)+,x0"); ld(L_OSC_FMQ, "y0"); e("mpy y0,x0,b", "clr a", "cmp a,b", "tlt a,b")
    e("asl #4,b,b"); ld(L_TMP0, "a1"); e("add b,a")
    e("move a1,x0", "move x0,a", "abs a", "move #>$7fffff,b", "sub a,b", "move b,y0")
    e("mpy y0,x0,a", "asl #2,a,a", "move a,x0", "abs a", "move a,y1")
    e("mpy x0,y1,a", "move a,y1", "move #>$1ccccd,y0", "mpy y1,y0,a")
    e("move #>$633333,y0", "mac y0,x0,a", "asr #3,a,a")
    e("move a,x0"); ld(L_OSC_GAIN, "y0"); e("mpy y0,x0,a", "move a,y:(r0)+")
    ld(L_TMP0, "a1"); ld(L_OSC_INC, "x0"); e("add x0,a")
    L("lxr_fms_end"); st("a1", L_TMP0)
    ld(L_TMP0, "a1"); e("move a1,x:(r4)")
    a.emit(D.RTS)

    L("lxr_fm_n0")
    e("cmp #>1,b"); a.emit(J("ne"), "lxr_fm_gen")
    # FM + 1 TRI (branchless unipolar clamp)
    a.emit(do_imm(BLK), "lxr_fmt_end")
    e("move y:(r5)+,x0"); ld(L_OSC_FMQ, "y0"); e("mpy y0,x0,b", "clr a", "cmp a,b", "tlt a,b")
    e("asl #6,b,b"); ld(L_TMP0, "a1"); e("add b,a")
    e("add #>$400000,a", "move a1,x0", "bchg #23,x0", "move x0,a", "abs a", "sub #>$400000,a", "asl a", "asr #3,a,a")
    e("move a,x0"); ld(L_OSC_GAIN, "y0"); e("mpy y0,x0,a", "move a,y:(r0)+")
    ld(L_TMP0, "a1"); ld(L_OSC_INC, "x0"); e("add x0,a")
    L("lxr_fmt_end"); st("a1", L_TMP0)
    ld(L_TMP0, "a1"); e("move a1,x:(r4)")
    a.emit(D.RTS)

    L("lxr_fm_gen")
    a.emit(do_imm(BLK), "lxr_ob_end")
    e("move y:(r5)+,x0"); ld(L_OSC_FMQ, "y0"); e("mpy y0,x0,b", "clr a", "cmp a,b", "tlt a,b")
    e("asl #6,b,b"); ld(L_TMP0, "a1"); e("add b,a")
    # Effective phase in a1; dispatch remaining waves (SAW=2, REC=3, PWM=5)
    ld(L_OSC_WAVE, "b")
    e("cmp #>2,b"); a.emit(J("ne"), "lxr_ow_n2")
    # 2 SAW
    e("move a1,x0", "bchg #23,x0", "move x0,a", "asr #3,a,a")
    a.emit(J("al"), "lxr_ow_gain")

    L("lxr_ow_n2")
    e("cmp #>3,b"); a.emit(J("ne"), "lxr_ow_pwm")
    # 3 REC (50% square)
    e("move #>$100000,b", "move #>$f00000,x1", "move a1,x0", "bchg #23,x0", "move x0,a", "tst a", "tlt x1,b", "tfr b,a")
    a.emit(J("al"), "lxr_ow_gain")

    # 5 PWM: zero-mean saw(ph) - saw(ph + pw) clamped to +/-1.0 Q20 (exact dsp.c)
    L("lxr_ow_pwm")
    e("move a1,x1", "move a1,x0", "bchg #23,x0", "move x0,b", "asr #3,b,b")
    ld(L_OSC_PW, "x0"); e("move x1,a", "add x0,a")
    e("move a1,x0", "bchg #23,x0", "move x0,a", "asr #3,a,a")
    e("sub a,b", "tfr b,a")
    e("move #>$100000,x0", "move #>$f00000,x1", "cmp x0,a", "tgt x0,a", "cmp x1,a", "tlt x1,a")

    L("lxr_ow_gain")
    e("move a,x0"); ld(L_OSC_GAIN, "y0"); e("mpy y0,x0,a")
    e("move a,y:(r0)+")
    # Step phase (L_TMP0 += L_OSC_INC)
    ld(L_TMP0, "a1"); ld(L_OSC_INC, "x0"); e("add x0,a")
    L("lxr_ob_end"); st("a1", L_TMP0)

    ld(L_TMP0, "a1"); e("move a1,x:(r4)")
    a.emit(D.RTS)

    # ---- lxr_add_ab: Y_BUF_A += Y_BUF_B (32 samples) ----
    L("lxr_add_ab")
    e(f"move #>${Y_BUF_A:x},r0", f"move #>${Y_BUF_B:x},r1", "nop")
    a.emit(do_imm(BLK), "lxr_aab_end")
    e("move y:(r0),a", "move y:(r1)+,x0", "add x0,a")
    L("lxr_aab_end"); e("move a,y:(r0)+")
    a.emit(D.RTS)

    # ---- lxr_add_trans: add transient white click/burst scaled by LV_TR_VOL * LV_TR_VAL into Y_BUF_A ----
    L("lxr_add_trans")
    e(f"move x:(r3+{LV_TR_VOL}),x0", f"move x:(r3+{LV_TR_VAL}),y0", "mpy y0,x0,a")
    e("tst a"); a.emit(J("eq"), "lxr_tr_ret")
    e("asr #3,a,a", "move a,y1")                                # y1 = burst gain
    e(f"move #>${Y_BUF_A:x},r0", f"move x:(r3+{LV_NOISE0}),b1", f"move #>${LCG_K:x},y0", f"move #>${LCG_C:x},x1")
    a.emit(do_imm(BLK), "lxr_tr_end")
    e("move b1,x0", "mpy y0,x0,a", "asr a", "move a0,b", "add x1,b")
    e("move b1,x0", "move y:(r0),a", "mac x0,y1,a")
    L("lxr_tr_end"); e("move a,y:(r0)+")
    e(f"move b1,x:(r3+{LV_NOISE0})")
    L("lxr_tr_ret")
    a.emit(D.RTS)

    # ---- lxr_svf_blk(r0=Y_BUF_A) : Cytomic SVF using direct FILT_G LV_FCUT & separate LV_FDRIVE ----
    L("lxr_svf_blk")
    e(f"move x:(r3+{LV_FTYPE}),b", "tst b"); a.emit(J("eq"), "lxr_svf_ret")
    e("cmp #>8,b"); a.emit(J("ge"), "lxr_svf_ret")

    # LV_FDRIVE in Q20 (0.4..6.4); default to 1.0 (0x100000) if zero
    e(f"move x:(r3+{LV_FDRIVE}),a", "tst a", "move #>$100000,x0", "teq x0,a"); st("a", L_SH_C)

    # Read direct Cytomic g_q19 from LV_FCUT (precomputed via lut1024(FILT_G, fval) << 3)
    e(f"move x:(r3+{LV_FCUT}),a", "move #>1,x0", "cmp x0,a", "tlt x0,a", "move #>$7fffff,x0", "cmp x0,a", "tgt x0,a")

    e(f"move x:(r3+{LV_FRESO}),y0", "move #>$7fffff,b", "sub y0,b")
    e("move #>$01999a,x0", "cmp x0,b", "tlt x0,b")
    st("b", L_K_HALF)
    e("asr #3,b,b", "add a,b", "move b,x0", "move a,y1")
    e("mpy x0,y1,b", "asl #2,b,b", "add #>$020000,b")
    e("clr a", "move #>$020000,a1", "move b1,y0", "cmp y0,a")
    a.emit(J("lt"), "lxr_svf_div")
    e("move #>$7fffff,x0"); a.emit(J("al"), "lxr_svf_a1")
    L("lxr_svf_div")
    e("andi #$fe,ccr", "rep #24", "div y0,a", "move a0,x0")
    L("lxr_svf_a1")
    st("x0", L_A1)
    e("mpy x0,y1,a", "asl #4,a,a", "move a,x0"); st("x0", L_A2)
    e("mpy x0,y1,a", "asl #4,a,a"); st("a", L_A3)

    e(f"move #>${Y_BUF_A:x},r0", f"move #>${L_A1:x},r2")
    e(f"move x:(r3+{LV_FTYPE}),b", "cmp #>1,b"); a.emit(J("eq"), "lxr_lp_go")
    e("cmp #>7,b"); a.emit(J("ne"), "lxr_svf_other")

    # Fast dedicated F_LP (1) / cascaded 24 dB F_LP2 (7) loop: r2->L_A1..L_A3, r4->[F1,F2] or [F3,F4]
    L("lxr_lp_go")
    e("move r3,a", f"add #>{LV_F1},a", "move a1,r4", "nop")
    L("lxr_lp_pass")
    a.emit(do_imm(BLK), "lxr_svflp_end")
    e("move y:(r0),x0"); ld(L_SH_C, "y0"); e("mpy y0,x0,a", "asl #3,a,a")
    emit_knee4_q20("lxr_lpi", 0x080000)
    e("asl a")
    e("move x:(r4)+,y1")                                        # y1 = F1, r4 -> F2
    e("move x:(r4),x0", "sub x0,a", "move a,x1")                # x1 = v3 = in - F2
    e("move x:(r2)+,x0", "mpy x0,y1,a")                         # a = A1*F1, r2=A2
    e("move x:(r2)+,x0", "mac x1,x0,a")                         # a = v1, r2=A3
    e("move x:(r2)-,x0", "move x:(r4),b", "mac x1,x0,b")        # x0=A3, r2=A2, b=F2+A3*v3
    e("move x:(r2)-,x0", "mac x0,y1,b"); st("b", L_TMP2)        # x0=A2, r2=A1, b=v2
    e("asl a", "sub y1,a")
    e("tfr a,b", "abs b", "move #>$100000,x0", "cmp x0,b"); a.emit(J("le"), "lxr_lp_ksok")
    jsr_to("lxr_sat_knee"); e(f"move #>${L_A1:x},r2")
    L("lxr_lp_ksok")
    e("move x:(r4)-,x0", "move a,x:(r4)+")                      # x0 = old F2, store new F1, r4 -> F2
    ld(L_TMP2, "a"); e("tfr a,b", "asl a", "sub x0,a", "move a,x:(r4)-", "tfr b,a")  # store new F2, r4 -> F1
    emit_knee4_q20("lxr_lpo", 0x0C0000)
    L("lxr_svflp_end"); e("move a,y:(r0)+")
    e(f"move x:(r3+{LV_FTYPE}),b", "cmp #>7,b"); a.emit(J("ne"), "lxr_svf_ret")
    e("move r4,a", f"move #>${LXR_LP24_STATE:x},x0", "cmp x0,a"); a.emit(J("ge"), "lxr_svf_ret")
    ld(L_VIDX, "a"); e("asl a", "add x0,a", "move a1,r4")
    e("move #>$080000,x0"); st("x0", L_SH_C)
    e(f"move #>${Y_BUF_A:x},r0")
    a.emit(J("al"), "lxr_lp_pass")

    # General SVF loop for F_HP(2), F_BP(3), F_UBP(4), F_NOTCH(5), F_PEAK(6)
    L("lxr_svf_other")
    a.emit(do_imm(BLK), "lxr_svf_end")
    e("move y:(r0),x0"); ld(L_SH_C, "y0"); e("mpy y0,x0,a", "asl #3,a,a")
    emit_knee4_q20("lxr_svfi", 0x080000)
    e("asl a")
    st("a", L_TMP0)                                             # L_TMP0 = in (Q20)
    e(f"move x:(r3+{LV_F2}),x0", "sub x0,a", "move a,x1")       # x1 = v3
    e(f"move x:(r3+{LV_F1}),y1")                                # y1 = ic1eq
    e("move x:(r2)+,x0", "mpy x0,y1,a")
    e("move x:(r2)+,x0", "mac x1,x0,a"); st("a", L_TMP1)        # L_TMP1 = v1
    e("move x:(r2)-,x0", f"move x:(r3+{LV_F2}),b", "mac x1,x0,b")
    e("move x:(r2)-,x0", "mac x0,y1,b"); st("b", L_TMP2)        # L_TMP2 = v2
    e("asl a", "sub y1,a")
    e("tfr a,b", "abs b", "move #>$100000,x0", "cmp x0,b"); a.emit(J("le"), "lxr_svf_satok")
    jsr_to("lxr_sat_knee"); e(f"move #>${L_A1:x},r2")
    L("lxr_svf_satok")
    e(f"move a,x:(r3+{LV_F1})")
    ld(L_TMP2, "a"); e("asl a", f"move x:(r3+{LV_F2}),x0", "sub x0,a", f"move a,x:(r3+{LV_F2})")

    # Select filter output by LV_FTYPE (2=HP, 3=BP, 4=UBP, 5=NOTCH, 6=PEAK)
    e(f"move x:(r3+{LV_FTYPE}),b")
    e("cmp #>3,b"); a.emit(J("ne"), "lxr_ft_n3")
    ld(L_TMP1, "a"); a.emit(J("al"), "lxr_ft_w")
    L("lxr_ft_n3")
    # ugb = k*v1 = 2*(k/2)*v1 -> used by HP(2), UBP(4), NOTCH(5), PEAK(6)
    ld(L_TMP1, "x0"); ld(L_K_HALF, "y0"); e("mpy y0,x0,a", "asl a")
    e("cmp #>4,b"); a.emit(J("eq"), "lxr_ft_w")                 # UBP = k*v1
    ld(L_TMP0, "x0"); e("sub x0,a", "neg a")                    # a = notch = in - k*v1
    e("cmp #>5,b"); a.emit(J("eq"), "lxr_ft_w")
    ld(L_TMP2, "x0"); e("sub x0,a")                             # a = hp = notch - v2
    e("cmp #>2,b"); a.emit(J("eq"), "lxr_ft_w")
    e("sub x0,a", "neg a")                                      # PEAK = v2 - hp
    L("lxr_ft_w")
    emit_knee4_q20("lxr_svfo", 0x0C0000)
    L("lxr_svf_end"); e("move a,y:(r0)+")
    L("lxr_svf_ret")
    a.emit(D.RTS)

    # ---- lxr_shape_blk: drive + waveshapers SH_LXR..SH_BITE on Y_BUF_A ----
    L("lxr_shape_blk")
    e(f"move x:(r3+{LV_DRIVE}),a", f"move x:(r3+{LV_SHAPE}),x0")
    e("or x0,a"); a.emit(J("eq"), "lxr_shp_ret")                 # bypass if LXR & drive == 0
    # SH_LXR (shape==0): zero-divide, zero-jsr inline C^1 cubic softclip with 1.0..5.5x pre-drive (Q19)
    e(f"move x:(r3+{LV_SHAPE}),b", "tst b"); a.emit(J("ne"), "lxr_sh_prep_other")
    e(f"move x:(r3+{LV_DRIVE}),x0", "move #>$480000,y0", "mpy y0,x0,a", "asr #1,a,a", "add #>$080000,a")
    st("a", L_SHAPE_DRV)
    e(f"move #>${Y_BUF_A:x},r0", "nop")
    a.emit(do_imm(BLK), "lxr_sh0_end")
    e("move y:(r0),x0"); ld(L_SHAPE_DRV, "y0"); e("mpy y0,x0,a", "asl #4,a,a")
    emit_softsat_q20()
    L("lxr_sh0_end"); e("move a,y:(r0)+")
    a.emit(J("al"), "lxr_shp_ret")

    L("lxr_sh_prep_other")
    # g_q19 = 0x080000 (1.0) + 7 * drive * 0.5 (Q19): 1.0..8.0 in Q19 -> asl #4 after mpy = Q20!
    e(f"move x:(r3+{LV_DRIVE}),a", "asr a", "move a,x0", "move #>$700000,y0", "mpy y0,x0,a")
    e("asr #3,a,a", "add #>$080000,a"); st("a", L_SHAPE_DRV)
    e(f"move #>${Y_BUF_A:x},r0", f"move x:(r3+{LV_SHAPE}),b")

    # Hoist LV_SHAPE dispatch OUTSIDE DO #32 (zero per-sample shape branching!)
    e("cmp #>1,b"); a.emit(J("ne"), "lxr_sh_d2")
    # 1 SH_FOLD: triangle wavefold into +/-1.0 (+/-0x100000 Q20)
    ld(L_SHAPE_DRV, "y0")
    a.emit(do_imm(BLK), "lxr_sh1_end")
    e("move y:(r0),x0", "mpy y0,x0,a", "asl #6,a,a", "add #>$400000,a", "move a1,x0", "bchg #23,x0", "move x0,a", "abs a", "sub #>$400000,a", "asl a", "asr #3,a,a")
    L("lxr_sh1_end"); e("move a,y:(r0)+")
    a.emit(D.RTS)

    L("lxr_sh_d2")
    e("cmp #>2,b"); a.emit(J("ne"), "lxr_sh_d3")
    # 2 SH_CLIP: hard clip at +/-1.0 (+/-0x100000)
    ld(L_SHAPE_DRV, "y0"); e("move #>$100000,x1", "move #>$f00000,y1")
    a.emit(do_imm(BLK), "lxr_sh2_end")
    e("move y:(r0),x0", "mpy y0,x0,a", "asl #4,a,a", "cmp x1,a", "tgt x1,a", "cmp y1,a", "tlt y1,a")
    L("lxr_sh2_end"); e("move a,y:(r0)+")
    a.emit(D.RTS)

    L("lxr_sh_d3")
    e("cmp #>3,b"); a.emit(J("ne"), "lxr_sh_d4")
    # 3 SH_ASYM: soft clip positive, hard clip negative at -0.5 + DC block (LV_SH_Z)
    a.emit(do_imm(BLK), "lxr_sh3_end")
    e("move y:(r0),x0"); ld(L_SHAPE_DRV, "y0"); e("mpy y0,x0,a", "asl #4,a,a")
    e("tst a"); a.emit(J("lt"), "lxr_sh3_neg")
    jsr_to("lxr_tanh_lut"); e("asr #3,a,a"); a.emit(J("al"), "lxr_sh3_w")
    L("lxr_sh3_neg")
    e("move #>$f80000,x0", "cmp x0,a", "tlt x0,a")
    L("lxr_sh3_w")
    e(f"move x:(r3+{LV_SH_Z}),b", "sub b,a", "tfr a,b", "asr #7,b,b",
      f"move x:(r3+{LV_SH_Z}),x0", "add x0,b", f"move b,x:(r3+{LV_SH_Z})")
    L("lxr_sh3_end"); e("move a,y:(r0)+")
    a.emit(D.RTS)

    L("lxr_sh_d4")
    e("cmp #>4,b"); a.emit(J("ne"), "lxr_sh_d5")
    # 4 SH_RECT: full wave rectify + DC block (LV_SH_Z)
    ld(L_SHAPE_DRV, "y0"); e("move #>$100000,y1")
    a.emit(do_imm(BLK), "lxr_sh4_end")
    e("move y:(r0),x0", "mpy y0,x0,a", "asl #4,a,a", "abs a", "move #>$200000,x0", "cmp x0,a", "tgt x0,a")
    e(f"move x:(r3+{LV_SH_Z}),b", "sub b,a", "tfr a,b", "asr #7,b,b", f"move x:(r3+{LV_SH_Z}),x0", "add x0,b", f"move b,x:(r3+{LV_SH_Z})")
    e("move #>$f00000,x1", "cmp y1,a", "tgt y1,a", "cmp x1,a", "tlt x1,a")
    L("lxr_sh4_end"); e("move a,y:(r0)+")
    a.emit(D.RTS)

    L("lxr_sh_d5")
    e("cmp #>5,b"); a.emit(J("ne"), "lxr_sh_d6")
    # 5 SH_FUZZ: high-gain x4 into tanh
    a.emit(do_imm(BLK), "lxr_sh5_end")
    e("move y:(r0),x0"); ld(L_SHAPE_DRV, "y0"); e("mpy y0,x0,a", "asl #6,a,a")
    jsr_to("lxr_tanh_lut"); e("asr #3,a,a", "move a,y:(r0)+", "nop", "nop")
    L("lxr_sh5_end"); e("nop")
    a.emit(D.RTS)

    L("lxr_sh_d6")
    e("cmp #>6,b"); a.emit(J("ne"), "lxr_sh_d7")
    # 6 SH_TAPE: soft tanh + 1-pole warmth LP (LV_SH_Z)
    a.emit(do_imm(BLK), "lxr_sh6_end")
    e("move y:(r0),x0"); ld(L_SHAPE_DRV, "y0"); e("mpy y0,x0,a", "asl #4,a,a")
    jsr_to("lxr_tanh_lut"); e("asr #3,a,a")
    e(f"move x:(r3+{LV_SH_Z}),b", "sub b,a", "asr #1,a,a", "add b,a", f"move a,x:(r3+{LV_SH_Z})")
    L("lxr_sh6_end"); e("move a,y:(r0)+")
    a.emit(D.RTS)

    L("lxr_sh_d7")
    e("cmp #>7,b"); a.emit(J("ne"), "lxr_sh_d8")
    # 7 SH_SFOLD: sin(a * pi/2) West-Coast sine wavefold
    a.emit(do_imm(BLK), "lxr_sh7_end")
    e("move y:(r0),x0"); ld(L_SHAPE_DRV, "y0"); e("mpy y0,x0,a", "asl #6,a,a")
    jsr_to("lxr_sine_a1"); e("move a,y:(r0)+", "nop", "nop")
    L("lxr_sh7_end"); e("nop")
    a.emit(D.RTS)

    L("lxr_sh_d8")
    # 8 SH_BITE: pre-emphasis + bias + tanh + DC block (exact voices.c)
    ld(L_VIDX, "a"); e(f"add #>${LXR_BITE_Z:x},a", "move a1,r4", "nop", "move x:(r4),a"); st("a", L_TMP3)
    a.emit(do_imm(BLK), "lxr_sh8_end")
    e("move y:(r0),x0"); ld(L_SHAPE_DRV, "y0"); e("mpy y0,x0,a", "asl #4,a,a")
    ld(L_TMP3, "x0"); st("a", L_TMP3)
    e("tfr a,b", "sub x0,a", "asr a", "add b,a", "add #>$020000,a")
    jsr_to("lxr_tanh_lut"); e("asr #3,a,a")
    e(f"move x:(r3+{LV_SH_Z}),b", "sub b,a", "tfr a,b", "asr #7,b,b", f"move x:(r3+{LV_SH_Z}),x0", "add x0,b", f"move b,x:(r3+{LV_SH_Z})")
    e("move #>$100000,x0", "move #>$f00000,x1", "cmp x0,a", "tgt x0,a", "cmp x1,a", "tlt x1,a")
    L("lxr_sh8_end"); e("move a,y:(r0)+")
    ld(L_TMP3, "a"); e("move a,x:(r4)")
    L("lxr_shp_ret")
    a.emit(D.RTS)

    # ---- lxr_post_blk: decimator + bitcrush + tilt EQ on Y_BUF_A ----
    L("lxr_post_blk")
    # (1) Decimator
    e(f"move x:(r3+{LV_DECIM}),a", "move #>$7f0000,x0", "cmp x0,a")
    a.emit(J("ge"), "lxr_post_bits")
    e(f"move x:(r3+{LV_DECIM}),x1", f"move x:(r3+{LV_DEC_CNT}),b", f"move x:(r3+{LV_DEC_HOLD}),y0")
    e(f"move #>${Y_BUF_A:x},r0", "move #>$7fffff,y1")
    a.emit(do_imm(BLK), "lxr_dec_end")
    e("add x1,b", "cmp y1,b"); a.emit(J("le"), "lxr_dec_h")
    e("sub y1,b", "move y:(r0),y0")
    L("lxr_dec_h")
    L("lxr_dec_end"); e("move y0,y:(r0)+")
    e(f"move b,x:(r3+{LV_DEC_CNT})", f"move y0,x:(r3+{LV_DEC_HOLD})")

    # (2) Bitcrush mask with symmetric half-LSB rounding (+ (~mask >> 1))
    L("lxr_post_bits")
    e(f"move x:(r3+{LV_BITS}),a", "tst a"); a.emit(J("eq"), "lxr_post_tilt")
    e("move #>$ffffff,x0", "cmp x0,a"); a.emit(J("eq"), "lxr_post_tilt")
    e("move a1,x0", "clr b", "move #>$ffffff,b1", "eor x0,b", "lsr b", "move b1,x1")
    e(f"move #>${Y_BUF_A:x},r0", "nop")
    a.emit(do_imm(BLK), "lxr_bit_end")
    e("move y:(r0),a", "add x1,a", "and x0,a")
    L("lxr_bit_end"); e("move a,y:(r0)+")

    # (3) Tilt EQ: lp += 0.1*(x - lp); hp = x - lp; out = x + tilt*(hp - lp)
    L("lxr_post_tilt")
    e(f"move x:(r3+{LV_TILT}),a", "tst a"); a.emit(J("eq"), "lxr_post_ret")
    e("move a,y0", f"move #>${Y_BUF_A:x},r0", f"move x:(r3+{LV_TILT_LP}),b")
    a.emit(do_imm(BLK), "lxr_tlt_end")
    e("move y:(r0),x1", "tfr x1,a", "sub b,a", "asr #3,a,a", "add b,a", "tfr a,b")   # b = new lp (~0.125 pole)
    e("tfr x1,a", "sub b,a", "sub b,a", "move a,x0")                                # x0 = hp - lp = x - 2*lp
    e("tfr x1,a", "mac y0,x0,a")
    L("lxr_tlt_end"); e("move a,y:(r0)+")
    e(f"move b,x:(r3+{LV_TILT_LP})")
    L("lxr_post_ret")
    a.emit(D.RTS)

    # ---- Shared LUT tanh / sat_knee (reads X:$3E00 LUT_TANH via linear r2) ----
    L("lxr_tanh_lut")
    st("a", L_SIGN); e("abs a", "move #>$200000,x0", "cmp x0,a")
    a.emit(J("lt"), "lxr_tanh_ip")
    e(f"move x:>${LUT_TANH + 256:x},a"); a.emit(J("al"), "lxr_tanh_sgn")
    L("lxr_tanh_ip")
    e("tfr a,b", "asr #13,b,b", "move b1,x0")
    e("and #>$001fff,a", "asl #10,a,a", "move a1,y1")
    e(f"move #>${LUT_TANH:x},a", "add x0,a", "move a1,r2", "nop")
    e("move x:(r2)+,x1", "move x:(r2),a", "sub x1,a", "move a,x0", "tfr x1,a", "mac x0,y1,a")
    L("lxr_tanh_sgn")
    ld(L_SIGN, "b"); e("tst b"); a.emit(J("ge"), "lxr_tanh_ret")
    e("neg a")
    L("lxr_tanh_ret")
    a.emit(D.RTS)

    L("lxr_sat_knee")
    e("tfr a,b", "abs a", "move #>$100000,x0", "cmp x0,a")
    a.emit(J("gt"), "lxr_sk_clip")
    e("tfr b,a"); a.emit(D.RTS)
    L("lxr_sk_clip")
    e("sub x0,a"); st("b", L_TMP3)
    jsr_to("lxr_tanh_lut")
    e("asr #3,a,a", "add #>$100000,a")
    ld(L_TMP3, "b"); e("tst b"); a.emit(J("ge"), "lxr_sk_ret")
    e("neg a")
    L("lxr_sk_ret")
    a.emit(D.RTS)

    # ---- lxr_sine_a1(a1 = unsigned 24-bit phase) -> a = Q20 sine [-0x100000..+0x100000] ----
    L("lxr_sine_a1")
    e("move a1,x0", "move x0,a", "abs a", "move #>$7fffff,b", "sub a,b", "move b,y0")
    e("mpy y0,x0,a", "asl #2,a,a", "move a,x0", "abs a", "move a,y1")
    e("mpy x0,y1,a", "move a,y1", "move #>$1ccccd,y0", "mpy y1,y0,a")
    e("move #>$633333,y0", "mac y0,x0,a", "asr #3,a,a")
    a.emit(D.RTS)

    # ---- lxr_eg_shape(a = v_q23 [0..0x7FFFFF], b = s_q23 [-0x7FFFFF..+0x7FFFFF]) -> a Q23 ----
    # Exact rational curve matching elixir/dsp.c eg_shape: (1+k)v / (1+k*v)
    # Preserves r0..r5 and L_SIGN; uses L_TMP2 when s < 0.
    L("lxr_eg_shape")
    e("tst a"); a.emit(J("gt"), "lxr_es_nz")
    e("clr a"); a.emit(D.RTS)
    L("lxr_es_nz")
    e("move #>$7fffff,x0", "cmp x0,a"); a.emit(J("lt"), "lxr_es_s")
    e("move x0,a"); a.emit(D.RTS)
    L("lxr_es_s")
    e("tst b"); a.emit(J("ne"), "lxr_es_snz")
    a.emit(D.RTS)
    L("lxr_es_snz")
    a.emit(J("lt"), "lxr_es_neg")
    e("move b,y0", "move #>$7fffff,b", "sub a,b", "move b,x0")
    e("mpy y0,x0,b", "move b,x0", "move #>$7fffff,b", "sub x0,b")
    e("move #>1,x0", "cmp x0,b", "tlt x0,b")
    a.emit(J("al"), "lxr_es_div")
    L("lxr_es_neg")
    st("b", L_TMP2)
    e("move a,y0", "add #>$7fffff,b", "move b,x0")
    e("mpy y0,x0,a")
    ld(L_TMP2, "x0"); e("mpy y0,x0,b", "add #>$7fffff,b")
    e("move #>1,x0", "cmp x0,b", "tlt x0,b")
    L("lxr_es_div")
    e("move a1,x1", "move b1,y0", "clr a", "move x1,a1", "cmp y0,a")
    a.emit(J("lt"), "lxr_es_dodiv")
    e("move #>$7fffff,a"); a.emit(D.RTS)
    L("lxr_es_dodiv")
    e("andi #$fe,ccr", "rep #24", "div y0,a", "move a0,x0", "move x0,a")
    a.emit(D.RTS)


def code(base: int) -> tuple[list[int], dict[str, int]]:
    """Assemble LXR-02 native DSP56300 engine starting at P:`base`."""
    a = D.Asm(base)
    _build(a)
    return a.assemble()


if __name__ == "__main__":
    words, labels = code(0x2A5E)
    print(f"lxr_dsp: {len(words)} words @ P:$2a5e..P:${0x2a5e + len(words) - 1:04x}")
