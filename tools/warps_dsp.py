"""Native DSP56300 Mutable Instruments Warps (Parasites Firmware) + Post-Shaper Filter (Core 0, Synth 1).

Clean-room DSP56300 port of Mutable Instruments Warps Parasites (8 selectable algorithms)
plus a post-shaper resonant ZDF filter (LP12 / BP12 / HP12 / Ladder24 self-oscillating) and
selectable external audio input routing:
  - 4-voice polyphonic (+ Mono / Legato glide & Unison 4) carrier/modulator oscillator bank
  - External Audio Sources (0..9) fed directly into Warps Modulator or Carrier input:
      0 = Internal Osc 2        1 = Synth 2 (LXR-02)      2 = Audio In 1
      3 = Audio In 2            4 = Audio In 1+2 Stereo   5 = Drum 1 (tapped)
      6 = Drum 2 (tapped)       7 = Drum 3 (tapped)       8 = Drum 4 (tapped)
      9 = All Drums Pre-Fader (tapped sum in X:$3680..$369F)
  - 8 Warps Parasites Algorithms (Knob 1 = Algorithm 0..7):
      0: Cross-Fold (wavefolder + symmetry bias)
      1: Ring Mod (Warps analog diode ring modulator + drive)
      2: TZ-FM (through-zero linear phase modulation + feedback)
      3: Vocoder (8-band ZDF formant-warped analysis/synthesis vocoder)
      4: Chebyshev (Chebyshev polynomial T_1..T_6 harmonic waveshaper)
      5: Freq Shifter (Olli Niemitalo 4+4 allpass Hilbert SSB Up/Down stereo shifter)
      6: Binaural Doppler (512-sample hardware circular ITD/doppler binaural panner)
      7: Bit-Mangler / Comparator (bitwise XOR/comparator waveshaper)
  - Post-shaper stereo resonant ZDF SVF (LP12/BP12/HP12) & 4-pole ZDF Ladder24 with
    tanh feedback saturation (clean self-oscillation at Resonance=127), dry/wet mix,
    track volume + pan, soft limiter -> Y:$0840..$087F.

Core 0 Memory Map (100% disjoint from LXR-02 X:$3500..$3671, Y:$3800..$389F, Y:$0880..$08BF):
  - X:$3340..$337F : Warps globals + scratch (W_MAGIC = X:$3360 = $55AA55)
  - X:$3380..$33FF : 4 voices x 32 words (128 words)
  - X:$3400..$34DF : Warps FX state (Hilbert, Doppler, Vocoder, Filter)
  - X:$3341        : W_DRUM_TAP_R1 ($9F..$A2 for Drum 1..4 tap, else 0)
  - X:$3680..$369F : Single Drum 1..4 mono tap buffer (32 words, Q23)
  - X:$36A0..$36DF : Scratch buffer during Chebyshev / Vocoder (64 words)
  - X:$3D00..$3DFF : Shared LUT_SINE (256 words Q23)
  - X:$3E00..$3F00 : Shared LUT_TANH (257 words Q23)
  - Y:$0840..$087F : Synth 1 stereo output [L, R] -> Master Mixer
  - Y:$0880..$08BF : Synth 2 LXR-02 stereo output [L, R] Q21
  - Y:$3340..$33FF : Warps Y working buffers (CAR L/R, MOD L/R, SHP L/R)
  - Y:$3900..$3927 : Warps Vocoder filter states (VA_F1/F2, VS_F1/F2, V_ENV)
  - Y:$3930..$39B8 : Shared LUT_SVF_G (137 words Q19)
  - Y:$3A00..$3BFF : 512-word Doppler circular delay line (m = $1FF)
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import dsp56 as D  # noqa: E402
from dspasm_cache import assemble  # noqa: E402

W_MAGIC_VAL = 0x55AA55
NV = 4
BLK = 32
WV_STRIDE = 32

# Envelope stages
AE_IDLE, AE_A, AE_D, AE_S, AE_R = 0, 1, 2, 3, 4

# Warps Algorithms
ALGO_XFOLD  = 0
ALGO_RING   = 1
ALGO_TZFM   = 2
ALGO_VOC    = 3
ALGO_CHEB   = 4
ALGO_SHIFT  = 5
ALGO_DOP      = 6
ALGO_BITCMP   = 7
ALGO_SWARM    = 8   # Plaits Swarm (7-osc stereo SuperSaw)
ALGO_SYNC     = 9   # Braids Hard Sync VA (master/slave stereo)
ALGO_CHORD    = 10  # Plaits Chord (4-note polyphonic chord osc, 11 voicings)
ALGO_HARMONIC = 11  # Plaits Harmonic (6-harmonic additive organ / spectral tilt)
ALGO_CZPD     = 12  # Braids CZ / Phase Distortion
ALGO_METALLIC = 13  # Plaits Metallic / Particle cluster

# 11-chord x 3-interval Q19 ratio table (0.5x = $040000, 1.0x = $080000, 2.0x = $100000)
CHORD_RATIOS_Q19 = (
    0x080000, 0x100000, 0x040000,  # 0: Oct (1, 2, 0.5)
    0x0C0000, 0x100000, 0x180000,  # 1: 5th (1.5, 2, 3)
    0x0AAD55, 0x0C0000, 0x100000,  # 2: sus4 (1.335, 1.5, 2)
    0x09837F, 0x0BFBA1, 0x100000,  # 3: min (1.189, 1.498, 2)
    0x09837F, 0x0BFBA1, 0x0E411F,  # 4: m7 (1.189, 1.498, 1.782)
    0x09837F, 0x0BFBA1, 0x11F59A,  # 5: m9 (1.189, 1.498, 2.245)
    0x0A1451, 0x0BFBA1, 0x100000,  # 6: Maj (1.260, 1.498, 2)
    0x0A1451, 0x0BFBA1, 0x0F1A1C,  # 7: M7 (1.260, 1.498, 1.888)
    0x0A1451, 0x0BFBA1, 0x11F59A,  # 8: M9 (1.260, 1.498, 2.245)
    0x09837F, 0x0B504F, 0x0D744F,  # 9: dim (1.189, 1.414, 1.682)
    0x0A1451, 0x0CB2FF, 0x100000,  # 10: aug (1.260, 1.587, 2)
)

# Filter Modes
FLT_LP12  = 0
FLT_BP12  = 1
FLT_HP12  = 2
FLT_LAD24 = 3

# ---------------------------------------------------------------------------
# X-RAM Mailbox & Scratch ($3340..$34DF)
# ---------------------------------------------------------------------------
W_MAGIC = 0x3360

# Mailbox block A: X:$3361..$337F (31 ARM-written words)
W_ALGO      = 0x3361  # 0..7
W_TIMBRE    = 0x3362  # Q23 [0..$7FFFFF]
W_SHAPE1    = 0x3363  # Q23 Osc1 shape morph [0..$7FFFFF]
W_OSC1_DRV  = 0x3364  # Q20 pre-drive gain (1.0..4.0 = $100000..$400000)
W_OSC2_MIX  = 0x3365  # Q23 Osc2 / Ext In mix level
W_OSC2_RAT  = 0x3366  # Q19 Osc2 freq multiplier (0.25x..7.0x; $080000 = 1.0x)
W_CUT_SEMI  = 0x3367  # Q15 filter cutoff semitone pos [0..135<<15]
W_RESO      = 0x3368  # Q23 resonance [0..$7FFFFF]
W_ENV_TMB   = 0x3369  # Q23 signed [-$7FFFFF..+$7FFFFF] env->timbre
W_ENV_CUT   = 0x336A  # Q15 signed [-80<<15..+80<<15] env->cutoff
W_ATK       = 0x336B  # Q23 attack inc/block
W_DEC       = 0x336C  # Q23 decay coef/block
W_SUS       = 0x336D  # Q23 sustain level
W_REL       = 0x336E  # Q23 release coef/block
W_MDEC      = 0x336F  # Q23 mod env decay coef/block
W_FTYPE     = 0x3370  # 0=LP12, 1=BP12, 2=HP12, 3=LAD24
W_KEYTRK    = 0x3371  # Q23 keytrack factor [0..$7FFFFF]
W_DRYWET    = 0x3372  # Q23 [0..$7FFFFF]
W_FB_WIDTH  = 0x3373  # Q23 feedback / stereo width [0..$7FFFFF]
W_SUB_NOISE = 0x3374  # Q23 signed (<0 = sub-osc level, >0 = white noise level)
W_BIAS      = 0x3375  # Q23 signed algo bias / symmetry / vocoder rel
W_GLIDE     = 0x3376  # Q23 glide rate ($7FFFFF = instant)
W_VOL       = 0x3377  # Q23 master volume
W_PAN_L     = 0x3378  # Q23 L pan gain
W_PAN_R     = 0x3379  # Q23 R pan gain
W_EXT_SRC   = 0x337A  # 0..9 external source ID
W_EXT_ROLE  = 0x337B  # 0 = Ext->Mod, 1 = Ext->Car
W_EXT_GATE  = 0x337C  # 0 = Keyed ADSR, 1 = Always-Open Live FX
W_EXT_GAIN  = 0x337D  # Q20 ext input preamp (0.25..4.0 = $040000..$400000)
W_PTCH_MOD  = 0x337E  # Q19 LFO vibrato ratio ($080000 = 1.0)
W_MUTE      = 0x337F  # 0=audible, 1=Synth 1 mixer-muted

# Mailbox block B: X:$3340..$3343
W_DOP_POS     = 0x3340  # reserved r6 short-offset base slot (Doppler orbit uses W_TIMB_EFF / lfo_tmb)
W_DRUM_TAP_R1 = 0x3341  # 0 or $9F..$A2 (drum tap target)
W_RSVD0       = 0x3342
W_DRY_MOD_FLG = 0x3343  # internal per-block flag: 1 when Live FX Open + Ext->Mod + idle

# DSP Scratch X:$3344..$335F (28 words)
W_M0_SV     = 0x3344
W_M1_SV     = 0x3345
W_M2_SV     = 0x3346
W_M3_SV     = 0x3347
W_M4_SV     = 0x3348
W_M5_SV     = 0x3349
W_M6_SV     = 0x334A
W_R6_SV     = 0x334B
W_N1_SV     = 0x334C
W_N2_SV     = 0x334D
W_N6_SV     = 0x334E
W_VIDX      = 0x334F
W_VPTR      = 0x3350
W_MAX_MENV  = 0x3351
W_MAX_AENV  = 0x3352
W_TOP_NOTE  = 0x3353
W_GAIN_CUR  = 0x3354
W_GAIN_STEP = 0x3355
W_INC0      = 0x3356
W_INC1      = 0x3357
W_TIMB_EFF  = 0x3358
W_FLT_A1    = 0x3359
W_FLT_A2    = 0x335A
W_FLT_A3    = 0x335B
W_FLT_KH    = 0x335C
W_TMP0      = 0x335D
W_TMP1      = 0x335E
W_TMP2      = 0x335F

# 4 Polyphonic Voices: X:$3380..$33FF (4 * 32 = 128 words)
WARPS_VOICES_BASE = 0x3380
WARPS_VOICES_END  = WARPS_VOICES_BASE + NV * WV_STRIDE  # 0x3400

# ARM-written fields (+0..+5, skipping +2 WV_SEEN)
WV_TRIG     = 0
WV_GATE     = 1
WV_SEEN     = 2
WV_INC      = 3
WV_VEL      = 4
WV_KEY_SEMI = 5  # Q15 note semitone pos
# DSP internal voice state (+6..+31)
WV_INC_CUR  = 6
WV_PH0      = 7
WV_PH1      = 8
WV_PH_SUB   = 9
WV_NOISE    = 10
WV_AE_STG   = 11
WV_AE_VAL   = 12
WV_ME_VAL   = 13
WV_GAIN_PRV = 14
WV_PREV_FB  = 15
# Plaits / Braids per-voice oscillator phases & filter states (+16..+23 inside WV_STRIDE=32)
WV_PH2      = 16
WV_PH3      = 17
WV_PH4      = 18
WV_PH5      = 19
WV_PH6      = 20
WV_PH7      = 21
WV_PB_ST0   = 22
WV_PB_ST1   = 23

# FX Persistent States X:$3400..$34DF
WX_FLT_F1L  = 0x3400
WX_FLT_F2L  = 0x3401
WX_FLT_F1R  = 0x3402
WX_FLT_F2R  = 0x3403
WX_LAD_L1   = 0x3404
WX_LAD_L2   = 0x3405
WX_LAD_L3   = 0x3406
WX_LAD_L4   = 0x3407
WX_LAD_R1   = 0x3408
WX_LAD_R2   = 0x3409
WX_LAD_R3   = 0x340A
WX_LAD_R4   = 0x340B

WX_SH_PH    = 0x340C
WX_SH_FBL   = 0x340D
WX_SH_FBR   = 0x340E
WX_SH_Z1L   = 0x340F
WX_SH_Z1R   = 0x3410
# 8 Hilbert sections x 4 words = 32 words (X:$3420..$343F)
WX_HILB_L   = 0x3420

# Binaural Doppler state X:$3460..$3473 (NOTE: X:$346C..$3470 reserved for dual_entry save/restore)
WX_DOP_WR   = 0x3460  # integer [0..511] circular cursor inside Y:$3A00..$3BFF
WX_DOP_DL   = 0x3461  # integer delay samples L (unused legacy)
WX_DOP_DR   = 0x3462  # integer delay samples R (unused legacy)
WX_DOP_GL   = 0x3463  # Q23 gain L
WX_DOP_GR   = 0x3464  # Q23 gain R
WX_BIAS_SIN = 0x3465  # Q20 sin(W_BIAS) precomputed per block for zero-DC XFOLD/TZFM
WX_DOP_CL   = 0x3466  # Q15 smoothed Doppler delay L (samples << 15)
WX_TMP3     = 0x3467
WX_TMP4     = 0x3468
WX_TMP5     = 0x3469
WX_RNG      = 0x346A
WX_DRONE_PH = 0x346B  # Live FX Open continuous carrier phase
WX_DOP_CR   = 0x3471  # Q15 smoothed Doppler delay R (samples << 15)
WX_DOP_TL   = 0x3472  # Q15 target Doppler delay L (samples << 15)
WX_DOP_TR   = 0x3473  # Q15 target Doppler delay R (samples << 15)
WX_DC_XL    = 0x3474  # DC blocker prev input L (used when W_BIAS != 0)
WX_DC_YL    = 0x3475  # DC blocker prev output L
WX_DC_XR    = 0x3476  # DC blocker prev input R
WX_DC_YR    = 0x3477  # DC blocker prev output R
WX_POLY_N   = 0x3478  # active voice count this block (polyphony gain staging)
WX_POLY_NRM = 0x3479  # per-voice pre-shaper norm Q20: $100000/sqrt(N) when ext=0 else $100000
WX_SH_SEG   = 0x347A  # Osc 1 precomputed shape segment (0=Sin..Tri, 1=Tri..Saw, 2=Saw..PWM)
WX_SH_FRAC  = 0x347B  # Osc 1 precomputed morph fraction Q23
WX_PW_THR   = 0x347C  # Seg 2 precomputed PWM threshold (0.75 * frac)
WX_PW_DC    = 0x347D  # Seg 2 precomputed PWM zero-DC offset ((0.75 * thr) >> 3)

# Dead-register r6+ short-offset aliases during Section 2 (w_vloop / w_pb_*)
W_MOD_MODE_S = W_DRY_MOD_FLG  # $3343: 0=sum/ext, 1=RING, 2=TZFM (cleared after w_vloop)
W_VTMB_S     = W_TIMB_EFF     # $3358: per-voice modulated timbre
W_POLY_NRM_S = W_FLT_A1       # $3359: polyphony norm Q20
W_SH_SEG_S   = W_FLT_A2       # $335A: Osc 1 shape segment
W_SH_FRAC_S  = W_FLT_A3       # $335B: Osc 1 morph frac Q23
W_VCAR_S     = W_FLT_KH       # $335C: per-sample carrier/dry scratch

# Drum tap buffer & shared Warps X scratch
X_DRUM_TAP  = 0x3680  # 32 words Q23 pre-fader Drum 1..4 / All-Drums tap buffer
X_VOC_SCR   = 0x36A0  # scratch inside Chebyshev (T_1..T_6)

# Core 0 Shared LUTs
LUT_SINE    = 0x3D00  # X:$3D00..$3DFF (256 words Q23)
LUT_TANH    = 0x3E00  # X:$3E00..$3F00 (257 words Q23)
LUT_SVF_G   = 0x3930  # Y:$3930..$39B8 (137 words Q19)

# Y-RAM Audio & FX Buffers
Y_S1_OUT    = 0x0840  # 64 words interleaved [L, R] -> Synth 1 Core 0 strip
Y_S2_OUT    = 0x0880  # 64 words interleaved [L, R] -> Synth 2 LXR-02 (Q21)
Y_AUDIO_PTR = 0x0FFD  # stock Codec Audio In 1+2 pointer into Y:$1000..$13FF (modulo $3FF)
X_DRUMS_MIX = 0x2E70  # stock Drums 1..4 interleaved [L, R] Q23 (64 words)
X_DRUM_DRY  = 0x2C02  # stock single dry drum mono Q23 (32 words during func_00208a)

Y_CAR_L     = 0x3340  # 32 words Q20
Y_CAR_R     = 0x3360  # 32 words Q20
Y_MOD_L     = 0x3380  # 32 words Q20
Y_MOD_R     = 0x33A0  # 32 words Q20
Y_SHP_L     = 0x33C0  # 32 words Q20
Y_SHP_R     = 0x33E0  # 32 words Q20

# Vocoder Y-RAM state: 8 bands ($3900..$397F)
YW_VA_F1    = 0x3900  # 8 analysis ic1
YW_VA_F2    = 0x3908  # 8 analysis ic2
YW_VS_F1    = 0x3910  # 8 synth ic1
YW_VS_F2    = 0x3918  # 8 synth ic2
YW_V_ENV    = 0x3920  # 8 envelope followers (Q20)

# Binaural Doppler Circular Delay Buffer (512 words, aligned $3A00, modulo m = $01FF)
Y_DOP_BUF   = 0x3A00

LCG_K = 0x2545F5
LCG_C = 0x1B56C9

# Olli Niemitalo Hilbert 4+4 Q23 coefficients (exact voices.c HILB[8] >> 7)
HILB_Q23 = (
    0x3D5BF4, 0x7026D8, 0x7D00AD, 0x7FADBB,
    0x14B4AD, 0x5DD527, 0x79017C, 0x7ECA59,
)

# 8-Band Vocoder base semitone centers (~139 Hz .. ~2489 Hz in Q15)
VOC_SEMI_Q15 = (
    49 << 15,   # ~139 Hz
    57 << 15,   # ~220 Hz
    64 << 15,   # ~330 Hz
    71 << 15,   # ~494 Hz
    78 << 15,   # ~740 Hz
    85 << 15,   # ~1109 Hz
    92 << 15,   # ~1661 Hz
    99 << 15,   # ~2489 Hz
)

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


def lut_words() -> dict[tuple[str, int], int]:
    """Return {(space, addr): word24} for unit tests: SINE, TANH, SVF_G(Y)."""
    words: dict[tuple[str, int], int] = {}
    for i in range(256):
        s = int(round(math.sin(2.0 * math.pi * i / 256.0) * 0x7FFFFF))
        words[("x", LUT_SINE + i)] = s & 0xFFFFFF
    for i in range(257):
        t = min(0x7FFFFF, int(round(math.tanh(i / 128.0) * 0x7FFFFF)))
        words[("x", LUT_TANH + i)] = t
    for i in range(137):
        hz = min(19500.0, 8.1757989156 * (2.0 ** (i / 12.0)))
        words[("y", LUT_SVF_G + i)] = min(0x7FFFFF, max(1, int(round(math.tan(math.pi * hz / 48000.0) * (1 << 19)))))
    return words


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
                        assert len(ws) == 1 and (ws[0] & 0xFF0000) != 0x010000, f"Unsafe parallel mpy/mac: {s!r}"
                    else:
                        assert len(ws) == 1 and (ws[0] & 0xFF0000) == 0x200000, f"Unsafe mpy/mac pair: {s!r}"
                a.emit(D.mark([(s, ws)]))

    L = a.label

    def ld(addr: int, reg: str = "a"):
        if r6_live[0] and W_DOP_POS <= addr <= W_DOP_POS + 63 and reg in _SHORTX_REGS:
            e(f"move x:(r6+{addr - W_DOP_POS}),{reg}")
        else:
            e(f"move x:>${addr:x},{reg}")

    def st(reg: str, addr: int):
        if r6_live[0] and W_DOP_POS <= addr <= W_DOP_POS + 63 and reg in _SHORTX_REGS:
            e(f"move {reg},x:(r6+{addr - W_DOP_POS})")
        else:
            e(f"move {reg},x:>${addr:x}")

    jsr_to = lambda lbl: a.emit(D.jsr, lbl)

    # =======================================================================
    # 0. Drum Tap Hook inside func_00208a (replaces P:$20A4 jsr $20b3)
    #    Supports single drum (W_DRUM_TAP_R1 == $9F..$A2) and All Drums ($FF).
    #    Zeroes X:$2C02..$2C21 before jsr $20B3 when active (safe on idle),
    #    then copies or accumulates dry Q23 samples into X:$3680..$369F.
    # =======================================================================
    L("warps_drum_tap")
    ld(W_DRUM_TAP_R1, "a"); e("tst a"); a.emit(J("eq"), "wdt_tail")
    e("cmp #>$ff,a"); a.emit(J("eq"), "wdt_zgo")
    e("move x:>$1ed6,x0", "cmp x0,a"); a.emit(J("ne"), "wdt_tail")
    L("wdt_zgo")
    e("move m0,a"); st("a", W_M0_SV)
    e("move #>$ffffff,x0", "move x0,m0", f"move #>${X_DRUM_DRY:x},r0", "clr a")
    a.emit(do_imm(BLK), "wdt_z")
    L("wdt_z"); e("move a,x:(r0)+")
    ld(W_M0_SV, "a"); e("move a1,m0")
    a.emit(D.jsr, 0x20B3)
    ld(W_DRUM_TAP_R1, "a"); e("tst a"); a.emit(J("eq"), "wdt_done")
    e("cmp #>$ff,a"); a.emit(J("eq"), "wdt_ok")
    e("move x:>$1ed6,x0", "cmp x0,a"); a.emit(J("ne"), "wdt_done")
    L("wdt_ok")
    e(f"move #>${X_DRUM_DRY:x},r0", f"move #>${X_DRUM_TAP:x},r1")
    e("move m0,a"); st("a", W_M0_SV)
    e("move m1,a"); st("a", W_M1_SV)
    e("move #>$ffffff,x0", "move x0,m0", "move x0,m1")
    ld(W_DRUM_TAP_R1, "a"); e("cmp #>$ff,a"); a.emit(J("eq"), "wdt_acc")
    a.emit(do_imm(BLK), "wdt_cp")
    e("move x:(r0)+,y0")
    L("wdt_cp"); e("move y0,x:(r1)+")
    a.emit(J("al"), "wdt_rst")
    L("wdt_acc")
    a.emit(do_imm(BLK), "wdt_acc_end")
    e("move x:(r0)+,a", "asr a", "move x:(r1),x0", "add x0,a")
    L("wdt_acc_end"); e("move a,x:(r1)+")
    L("wdt_rst")
    ld(W_M0_SV, "a"); e("move a1,m0")
    ld(W_M1_SV, "a"); e("move a1,m1", "nop")
    L("wdt_done")
    a.emit(D.RTS)
    L("wdt_tail")
    a.emit(D.jmp, 0x20B3)

    # =======================================================================
    # 1. Warps Main Block Entry -> Y:$0840..$087F (32 stereo frames Q21)
    # =======================================================================
    L("warps_entry")
    e("move m0,a"); st("a", W_M0_SV)
    e("move #>$ffffff,a", "move a1,m0", f"move #>${W_M1_SV:x},r0", "nop")
    e("move m1,x:(r0)+", "move m2,x:(r0)+", "move m3,x:(r0)+", "move m4,x:(r0)+",
      "move m5,x:(r0)+", "move m6,x:(r0)+", "move r6,x:(r0)+",
      "move n1,x:(r0)+", "move n2,x:(r0)+", "move n6,x:(r0)+")
    e("move a1,m1", "move a1,m2", "move a1,m3", "move a1,m4", "move a1,m5", "move a1,m6")
    e(f"move #>${W_DOP_POS:x},r6", "nop")
    r6_live[0] = True

    ld(W_MAGIC, "a")
    e(f"move #>${W_MAGIC_VAL:x},x0", "cmp x0,a")
    a.emit(J("ne"), "w_exit_j")

    # Seed global RNG once
    ld(WX_RNG, "a"); e("tst a"); a.emit(J("ne"), "w_rng_ok")
    e("move #>$13579B,a"); st("a", WX_RNG)
    L("w_rng_ok")

    # Zero Y_CAR_L/R, Y_MOD_L/R, Y_SHP_L/R (6 * 32 = 192 words starting at Y:$3340)
    e(f"move #>${Y_CAR_L:x},r0", "clr a")
    a.emit(do_imm(192), "w_zmix")
    L("w_zmix"); e("move a,y:(r0)+")
    e("clr a"); st("a", W_MAX_MENV); st("a", W_MAX_AENV); st("a", W_TOP_NOTE); st("a", W_DRY_MOD_FLG)

    # Polyphony gain staging: count voices with live envelopes (AE_STG != 0) or pending trigger.
    # WX_POLY_NRM = 1/sqrt(N) Q20 -> per-voice pre-shaper drive so N-voice chords
    # don't slam the shared tanh/Chebyshev shapers harder than single notes.
    # Disabled when W_EXT_SRC != 0 (Live FX path stays unity). N<=1 -> norm = $100000 (no change).
    ld(W_EXT_SRC, "b"); e("tst b"); a.emit(J("ne"), "w_poly_ext")
    e(f"move #>${WARPS_VOICES_BASE:x},r3", f"move #>{WV_STRIDE},n3", "clr b")
    a.emit(do_imm(NV), "w_poly_end")
    e(f"move x:(r3+{WV_AE_STG}),a", "tst a"); a.emit(J("ne"), "w_poly_inc")
    e(f"move x:(r3+{WV_TRIG}),a", f"move x:(r3+{WV_SEEN}),x0", "cmp x0,a"); a.emit(J("eq"), "w_poly_nxt")
    L("w_poly_inc")
    e("add #>1,b")
    L("w_poly_nxt")
    e("move (r3)+n3", "nop", "nop")
    L("w_poly_end"); e("nop")
    st("b", WX_POLY_N)
    # Lookup table (2.5x Q20 = +8 dB to match LXR-02): N<=1->$280000, N=2->$1C48C6, N=3->$171812, N>=4->$140000
    e("cmp #>2,b"); a.emit(J("ge"), "w_poly_2p")
    e("move #>$280000,x0"); a.emit(J("al"), "w_poly_store")
    L("w_poly_2p")
    e("cmp #>2,b"); a.emit(J("ne"), "w_poly_3p")
    e("move #>$1C48C6,x0"); a.emit(J("al"), "w_poly_store")
    L("w_poly_3p")
    e("cmp #>3,b"); a.emit(J("ne"), "w_poly_n4")
    e("move #>$171812,x0"); a.emit(J("al"), "w_poly_store")
    L("w_poly_n4")
    e("move #>$140000,x0")
    L("w_poly_store")
    st("x0", W_POLY_NRM_S)
    a.emit(J("al"), "w_poly_done")
    L("w_poly_ext")
    e("clr a"); st("a", WX_POLY_N)
    e("move #>$280000,a"); st("a", W_POLY_NRM_S)
    L("w_poly_done")

    # Precompute W_MOD_MODE_S (0=sum/ext, 1=internal RING, 2=internal TZFM) once per block
    e("clr a")
    ld(W_EXT_SRC, "b"); e("tst b"); a.emit(J("ne"), "w_mm_st")
    ld(W_ALGO, "b"); e(f"cmp #>{ALGO_RING},b"); a.emit(J("ne"), "w_mm_tz")
    e("move #>1,a"); a.emit(J("al"), "w_mm_st")
    L("w_mm_tz")
    e(f"cmp #>{ALGO_TZFM},b"); a.emit(J("ne"), "w_mm_st")
    e("move #>2,a")
    L("w_mm_st")
    st("a", W_MOD_MODE_S)

    # Precompute sin(W_BIAS) Q20 once per block so XFOLD/TZFM have 0 DC offset and 0 release pop
    ld(W_BIAS, "a"); jsr_to("warps_sine_q20"); st("a", WX_BIAS_SIN)

    # Precompute Osc 1 shape segment, morph frac, and Seg 2 PWM threshold/DC once per block
    ld(W_SHAPE1, "b"); e("move #>$2AAAAB,x0", "cmp x0,b"); a.emit(J("ge"), "w_shp_m1")
    e("clr a"); st("a", W_SH_SEG_S)
    e("move b,y0", "move #>$600000,x0", "mpy y0,x0,b", "asl #2,b,b"); st("b", W_SH_FRAC_S)
    a.emit(J("al"), "w_shp_done")
    L("w_shp_m1")
    e("move #>$555555,x0", "cmp x0,b"); a.emit(J("ge"), "w_shp_m2")
    e("move #>1,a"); st("a", W_SH_SEG_S)
    e("move #>$2AAAAB,x0", "sub x0,b", "move b,y0", "move #>$600000,x0", "mpy y0,x0,b", "asl #2,b,b"); st("b", W_SH_FRAC_S)
    a.emit(J("al"), "w_shp_done")
    L("w_shp_m2")
    e("move #>2,a"); st("a", W_SH_SEG_S)
    e("move #>$555555,x0", "sub x0,b", "move b,y0", "move #>$600000,x0", "mpy y0,x0,b", "asl #2,b,b"); st("b", W_SH_FRAC_S)
    e("move b,y0", "move #>$600000,x1", "mpy x1,y0,b"); st("b", WX_PW_THR)
    e("move b,y0", "mpy x1,y0,b", "asr #3,b,b"); st("b", WX_PW_DC)
    L("w_shp_done")

    # -----------------------------------------------------------------------
    # 2. Render 4-Voice Polyphonic Carrier (+Sub/Noise) + Modulator Osc Bank
    # -----------------------------------------------------------------------
    e("clr a"); st("a", W_VIDX)
    e(f"move #>${WARPS_VOICES_BASE:x},a"); st("a", W_VPTR)

    L("w_vloop")
    ld(W_VPTR, "r3")
    e("nop")

    # Check WV_TRIG != WV_SEEN -> start/retrigger voice cleanly
    e(f"move x:(r3+{WV_TRIG}),a", f"move x:(r3+{WV_SEEN}),x0", "cmp x0,a")
    a.emit(J("eq"), "w_no_trig")
    e(f"move a,x:(r3+{WV_SEEN})")
    e(f"move #>{AE_A},b", f"move b,x:(r3+{WV_AE_STG})")
    e("move #>$7fffff,b", f"move b,x:(r3+{WV_ME_VAL})")
    e(f"move x:(r3+{WV_AE_VAL}),a", "tst a"); a.emit(J("ne"), "w_trig_atk")
    ld(W_VIDX, "y0")
    e("move #>$290000,x0", "mpy y0,x0,a", f"move a0,x:(r3+{WV_PH0})")
    e("move #>$3b0000,x0", "mpy y0,x0,a", f"move a0,x:(r3+{WV_PH1})")
    e("move #>$1d0000,x0", "mpy y0,x0,a", "move a0,x1")
    e("move #>$230000,a", "add x1,a", f"move a1,x:(r3+{WV_PH2})")
    e("add #>$1d0000,a", f"move a1,x:(r3+{WV_PH3})")
    e("add #>$1d0000,a", f"move a1,x:(r3+{WV_PH4})")
    e("add #>$1d0000,a", f"move a1,x:(r3+{WV_PH5})")
    e("add #>$1d0000,a", f"move a1,x:(r3+{WV_PH6})")
    e("add #>$1d0000,a", f"move a1,x:(r3+{WV_PH7})")
    e("clr a", f"move a,x:(r3+{WV_PH_SUB})", f"move a,x:(r3+{WV_GAIN_PRV})", f"move a,x:(r3+{WV_PREV_FB})",
      f"move a,x:(r3+{WV_PB_ST0})", f"move a,x:(r3+{WV_PB_ST1})")
    L("w_trig_atk")
    e(f"move x:(r3+{WV_INC_CUR}),a", "tst a"); a.emit(J("ne"), "w_no_trig")
    e(f"move x:(r3+{WV_INC}),a", f"move a,x:(r3+{WV_INC_CUR})")
    L("w_no_trig")

    # Release gate check
    e(f"move x:(r3+{WV_AE_STG}),b", "tst b"); a.emit(J("eq"), "w_v_idle_j")
    e(f"move x:(r3+{WV_GATE}),a", "tst a"); a.emit(J("ne"), "w_eg_run")
    e(f"cmp #>{AE_R},b"); a.emit(J("eq"), "w_eg_run")
    e(f"move #>{AE_R},b", f"move b,x:(r3+{WV_AE_STG})")
    a.emit(J("al"), "w_eg_run")
    L("w_v_idle_j")
    a.emit(J("al"), "w_v_skip")
    L("w_exit_j")
    a.emit(J("al"), "w_zout_exit")

    L("w_eg_run")
    # Modulator Envelope (exponential decay via W_MDEC), max in W_MAX_MENV + per-voice timbre in W_VTMB_S
    e(f"move x:(r3+{WV_ME_VAL}),y0"); ld(W_MDEC, "x0"); e("mpy y0,x0,a", f"move a,x:(r3+{WV_ME_VAL})")
    ld(W_MAX_MENV, "b"); e("cmp b,a", "tlt b,a"); st("a", W_MAX_MENV)
    e(f"move x:(r3+{WV_ME_VAL}),y0"); ld(W_ENV_TMB, "x0"); e("mpy y0,x0,b")
    ld(W_TIMBRE, "a"); e("add b,a", "clr b", "cmp b,a", "tlt b,a", "move #>$7fffff,x0", "cmp x0,a", "tgt x0,a")
    st("a", W_VTMB_S)

    # Amp Envelope ADSR -> a (WV_AE_VAL), also tracks dominant voice for W_MAX_AENV & W_TOP_NOTE
    e(f"move x:(r3+{WV_AE_STG}),b", f"move x:(r3+{WV_AE_VAL}),a")
    e(f"cmp #>{AE_A},b"); a.emit(J("ne"), "w_eg_d")
    ld(W_ATK, "x0"); e("add x0,a", "move #>$7fffff,x0", "cmp x0,a"); a.emit(J("lt"), "w_eg_st")
    e("move x0,a", f"move #>{AE_D},b", f"move b,x:(r3+{WV_AE_STG})"); a.emit(J("al"), "w_eg_st")

    L("w_eg_d")
    e(f"cmp #>{AE_D},b"); a.emit(J("ne"), "w_eg_s")
    ld(W_SUS, "x0"); ld(W_DEC, "y0")
    e("sub x0,a", "clr b", "cmp b,a", "tlt b,a", "move a,x1", "mpy x1,y0,a", "add x0,a")
    e("tfr a,b", "sub x0,b", "move #>$000800,x1", "cmp x1,b")
    a.emit(J("gt"), "w_eg_st")
    e(f"move #>{AE_S},b", f"move b,x:(r3+{WV_AE_STG})", "move x0,a"); a.emit(J("al"), "w_eg_st")

    L("w_eg_s")
    e(f"cmp #>{AE_S},b"); a.emit(J("ne"), "w_eg_r")
    ld(W_SUS, "a"); a.emit(J("al"), "w_eg_st")

    L("w_eg_r")
    e("move a,y0"); ld(W_REL, "x0"); e("mpy y0,x0,a")
    e("move #>$000400,x0", "cmp x0,a"); a.emit(J("gt"), "w_eg_st")
    e("clr a", f"move a,x:(r3+{WV_AE_STG})")

    L("w_eg_st")
    e(f"move a,x:(r3+{WV_AE_VAL})")
    ld(W_MAX_AENV, "b"); e("cmp a,b"); a.emit(J("gt"), "w_not_dom")
    st("a", W_MAX_AENV)
    e(f"move x:(r3+{WV_KEY_SEMI}),b"); st("b", W_TOP_NOTE)
    L("w_not_dom")

    # target_gain = a * WV_VEL (a is still WV_AE_VAL Q23!)
    e("move a,y0", f"move x:(r3+{WV_VEL}),x0", "mpy y0,x0,a")
    e(f"move x:(r3+{WV_GAIN_PRV}),b"); st("b", W_GAIN_CUR)
    e(f"move a,x:(r3+{WV_GAIN_PRV})", "sub b,a", "asr #5,a,a"); st("a", W_GAIN_STEP)

    # Portamento glide toward WV_INC * W_PTCH_MOD (Q19)
    e(f"move x:(r3+{WV_INC}),y0"); ld(W_PTCH_MOD, "x0")
    e("mpy y0,x0,a", "asl #4,a,a", "move #>$700000,x0", "cmp x0,a", "tgt x0,a", "move #>1,x0", "cmp x0,a", "tlt x0,a")
    e(f"move x:(r3+{WV_INC_CUR}),b", "sub b,a", "move a,x0"); ld(W_GLIDE, "y0"); e("mac y0,x0,b")
    e("move #>1,x0", "cmp x0,b", "tlt x0,b", f"move b,x:(r3+{WV_INC_CUR})")
    st("b", W_INC0)
    # Modulator inc1 = inc0 * W_OSC2_RAT (Q19)
    e("move b,y0"); ld(W_OSC2_RAT, "x0"); e("mpy y0,x0,a", "asl #4,a,a")
    e("move #>$700000,x0", "cmp x0,a", "tgt x0,a", "move #>1,x0", "cmp x0,a", "tlt x0,a")
    st("a", W_INC1)

    # Plaits / Braids Synth Engines (ALGO 8..13): bypass Warps osc bank cleanly
    ld(W_ALGO, "b"); e("cmp #>8,b"); a.emit(J("ge"), "w_pb_voice")

    # Compute Osc 1 morph wave + Sub/Noise + Osc 2 over BLK=32 samples (L only; dup L->R after vloop)
    # y1 MUST be preserved across warps_sine_q20 (= voice gain Q23)
    e(f"move #>${Y_CAR_L:x},r0", f"move #>${Y_MOD_L:x},r4")
    a.emit(do_imm(BLK), "w_osc_end")

    # Ramp gain: W_GAIN_CUR += W_GAIN_STEP -> a, then scale by polyphony norm -> y1
    ld(W_GAIN_CUR, "a"); ld(W_GAIN_STEP, "x0"); e("add x0,a"); st("a", W_GAIN_CUR)
    e("move a,x0"); ld(W_POLY_NRM_S, "y0"); e("mpy y0,x0,a", "move a,y1")

    # Step Osc 1 phase PH0 += W_INC0
    e(f"move x:(r3+{WV_PH0}),a"); ld(W_INC0, "x0"); e("add x0,a", f"move a1,x:(r3+{WV_PH0})")
    # Continuous shape morph (precomputed seg/frac): skips unused Sine/Tri on Seg 1/2!
    st("a1", W_TMP0)
    ld(W_SH_SEG_S, "b"); e("tst b"); a.emit(J("ne"), "w_sh1_m1")
    # Seg 0: sine..tri
    jsr_to("warps_sine_q20")
    st("a", W_TMP1)
    ld(W_TMP0, "a"); e("sub #>$400000,a", "move a1,x0", "bchg #23,x0", "move x0,a", "abs a", "sub #>$400000,a", "asl a", "asr #3,a,a")
    ld(W_TMP1, "b"); ld(W_SH_FRAC_S, "x0"); e("sub b,a", "move a,y0", "tfr b,a", "mac y0,x0,a")
    a.emit(J("al"), "w_sh1_sub")

    L("w_sh1_m1")
    e("cmp #>1,b"); a.emit(J("ne"), "w_sh1_m2")
    # Seg 1: tri..saw (skips warps_sine_q20!)
    e("sub #>$400000,a", "move a1,x0", "bchg #23,x0", "move x0,a", "abs a", "sub #>$400000,a", "asl a", "asr #3,a,a")
    st("a", W_TMP2)
    ld(W_TMP0, "a"); e("move a1,x1", "bchg #23,x1", "move x1,a", "asr #3,a,a")
    ld(W_TMP2, "b"); ld(W_SH_FRAC_S, "x0"); e("sub b,a", "move a,y0", "tfr b,a", "mac y0,x0,a")
    a.emit(J("al"), "w_sh1_sub")

    L("w_sh1_m2")
    # Seg 2: saw..zero-DC PWM pulse (skips both Sine and Tri!)
    e("move a1,x1", "bchg #23,x1", "move x1,a", "asr #3,a,a"); st("a", W_TMP1)
    e("move x1,a"); ld(WX_PW_THR, "b"); e("cmp b,a"); a.emit(J("ge"), "w_pw_hi")
    e("move #>$f40000,a"); a.emit(J("al"), "w_pw_dn")
    L("w_pw_hi"); e("move #>$0c0000,a")
    L("w_pw_dn")
    ld(WX_PW_DC, "b"); e("add b,a")
    ld(W_TMP1, "b"); ld(W_SH_FRAC_S, "x0"); e("sub b,a", "move a,y0", "tfr b,a", "mac y0,x0,a")

    L("w_sh1_sub")
    ld(W_SUB_NOISE, "b"); e("tst b"); a.emit(J("eq"), "w_car_drv_a")
    st("a", W_TMP1)
    a.emit(J("lt"), "w_add_sub")
    # White noise (>0)
    e(f"move x:(r3+{WV_NOISE}),a", "tst a"); a.emit(J("ne"), "w_nz_g")
    e("move #>$2468AD,a", "move r3,x0", "add x0,a")
    L("w_nz_g")
    e("move a,x0", f"move #>${LCG_K:x},y0", f"move #>${LCG_C:x},x1")
    e("mpy y0,x0,a", "asr a", "move a0,b", "add x1,b", f"move b1,x:(r3+{WV_NOISE})")
    e("move b1,a", "asr #3,a,a", "move a,x0"); ld(W_SUB_NOISE, "y0")
    ld(W_TMP1, "a"); e("mac y0,x0,a"); st("a", W_TMP1)
    a.emit(J("al"), "w_car_drv")

    L("w_add_sub")
    # Sub-oscillator -1 oct sine (<0)
    e("neg b"); st("b", W_TMP2)
    ld(W_INC0, "a"); e("asr a", "move a,x0", f"move x:(r3+{WV_PH_SUB}),a", "add x0,a", f"move a1,x:(r3+{WV_PH_SUB})")
    jsr_to("warps_sine_q20")
    e("move a,x0"); ld(W_TMP2, "y0"); ld(W_TMP1, "a"); e("mac y0,x0,a"); st("a", W_TMP1)

    L("w_car_drv")
    ld(W_TMP1, "a")
    L("w_car_drv_a")
    # Pre-drive * voice_gain -> accumulate clean dry carrier into Y_CAR_L (Q20; dup->R after vloop)
    e("move a,x0"); ld(W_OSC1_DRV, "y0"); e("mpy y0,x0,a", "asl #3,a,a")
    st("a", W_VCAR_S)
    e("move a,x0", "mpy x0,y1,b")
    e("move y:(r0),a", "add b,a", "move a,y:(r0)+")

    # Modulator Osc 2: step PH1 += W_INC1 -> Sine * W_OSC2_MIX -> x0 (Q20 osc2_s)
    e(f"move x:(r3+{WV_PH1}),a"); ld(W_INC1, "x0"); e("add x0,a", f"move a1,x:(r3+{WV_PH1})")
    jsr_to("warps_sine_q20")
    e("move a,x0"); ld(W_OSC2_MIX, "y0"); e("mpy y0,x0,a", "move a,x0")

    # Internal polyphonic per-voice Ring Mod & linear TZ-FM into Y_MOD_L (precomputed W_MOD_MODE_S)
    ld(W_MOD_MODE_S, "b"); e("tst b"); a.emit(J("eq"), "w_mod_sum")
    e("cmp #>1,b"); a.emit(J("eq"), "w_v_ring")
    a.emit(J("al"), "w_v_tzfm")

    L("w_mod_sum")
    e("mpy x0,y1,b")
    a.emit(J("al"), "w_mod_acc")

    L("w_v_ring")
    ld(W_BIAS, "b"); e("asr #3,b,b", "add b,a", "move a,y0")
    ld(W_VCAR_S, "x0"); e("mpy y0,x0,a", "asl #3,a,a", "move a,x0", "mpy x0,y1,b")
    a.emit(J("al"), "w_mod_acc")

    L("w_v_tzfm")
    ld(W_VTMB_S, "y0"); e("mpy y0,x0,a", "asl #4,a,a", "move a1,b")
    e(f"move x:(r3+{WV_PREV_FB}),x0"); ld(W_SHAPE1, "y0")
    e("mpy y0,x0,a", "asl #2,a,a", "move a1,x0", "add x0,b")
    e(f"move x:(r3+{WV_PH0}),x0", "add x0,b"); ld(W_BIAS, "x0"); e("add x0,b", "move b1,a1")
    jsr_to("warps_sine_q20")
    e(f"move a,x:(r3+{WV_PREV_FB})")
    e("move a,x0", "mpy x0,y1,b")

    L("w_mod_acc")
    e("move y:(r4),a", "add b,a", "move a,y:(r4)+")
    L("w_osc_end"); e("nop")

    L("w_v_skip")
    ld(W_VIDX, "a"); e("add #>1,a"); st("a", W_VIDX)
    ld(W_VPTR, "a"); e(f"add #>{WV_STRIDE},a"); st("a", W_VPTR)
    e(f"move #>${WARPS_VOICES_END:x},x0", "cmp x0,a")
    a.emit(J("lt"), "w_vloop")

    # Restore W_DRY_MOD_FLG = 0 (was aliased as W_MOD_MODE_S) and duplicate L->R for ALGO 0..7
    e("clr a"); st("a", W_DRY_MOD_FLG)
    ld(W_ALGO, "b"); e("cmp #>8,b"); a.emit(J("ge"), "w_lr_done")
    ld(W_MAX_AENV, "a"); e("tst a"); a.emit(J("eq"), "w_lr_done")
    e(f"move #>${Y_CAR_L:x},r0", f"move #>${Y_CAR_R:x},r1", f"move #>${Y_MOD_L:x},r4", f"move #>${Y_MOD_R:x},r5")
    a.emit(do_imm(BLK), "w_lr_end")
    e("move y:(r0)+,a", "move a,y:(r1)+", "move y:(r4)+,b")
    L("w_lr_end"); e("move b,y:(r5)+")
    L("w_lr_done")

    # -----------------------------------------------------------------------
    # 3. External Audio Input Router (W_EXT_SRC = 0..9, W_EXT_ROLE, W_EXT_GATE)
    # -----------------------------------------------------------------------
    ld(W_EXT_SRC, "b"); e("tst b"); a.emit(J("eq"), "w_ext_done_j")
    ld(W_EXT_ROLE, "a"); e("tst a"); a.emit(J("eq"), "w_ext_to_mod")
    e(f"move #>${Y_CAR_L:x},r4", f"move #>${Y_CAR_R:x},r5"); a.emit(J("al"), "w_ext_chk_src")
    L("w_ext_done_j")
    a.emit(J("al"), "w_ext_done")
    L("w_ext_to_mod")
    e(f"move #>${Y_MOD_L:x},r4", f"move #>${Y_MOD_R:x},r5")

    L("w_ext_chk_src")
    # Compute ext gain (Q20): W_EXT_GAIN * (W_OSC2_MIX unless Role=0+Open+0v) * (W_MAX_AENV if Gate=0)
    ld(W_EXT_GAIN, "a")
    ld(W_EXT_ROLE, "b"); e("tst b"); a.emit(J("ne"), "w_ext_g_gate")
    ld(W_EXT_GATE, "b"); e("tst b"); a.emit(J("eq"), "w_ext_g_o2")
    ld(W_MAX_AENV, "b"); e("tst b"); a.emit(J("eq"), "w_ext_lvl_ok")
    L("w_ext_g_o2")
    e("move a,x0"); ld(W_OSC2_MIX, "y0"); e("mpy y0,x0,a")
    L("w_ext_g_gate")
    ld(W_EXT_GATE, "b"); e("tst b"); a.emit(J("ne"), "w_ext_lvl_ok")
    e("move a,x0"); ld(W_MAX_AENV, "y0"); e("mpy y0,x0,a")
    L("w_ext_lvl_ok")
    e("move a,y0")

    ld(W_EXT_SRC, "b")
    # 1: Synth 2 (LXR-02 Y:$0880 interleaved L/R Q20 -> Q20*Q20>>23 = Q17 -> asl #3 = Q20)
    e("cmp #>1,b"); a.emit(J("ne"), "w_es_2")
    e(f"move #>${Y_S2_OUT:x},r0", "nop")
    a.emit(do_imm(BLK), "w_es1_end")
    e("move y:(r0)+,x0", "mpy y0,x0,a", "asl #3,a,a", "move a,y:(r4)+")
    e("move y:(r0)+,x0", "mpy y0,x0,a", "asl #3,a,a")
    L("w_es1_end"); e("move a,y:(r5)+")
    a.emit(J("al"), "w_ext_gate_chk")

    # 2, 3, 4: Codec Audio In Y:$1000..$13FF @ y:$FFD (Q23 -> Q23*Q20>>23 = Q20)
    L("w_es_2")
    e("cmp #>4,b"); a.emit(J("gt"), "w_es_5")
    e("move y:>$0ffd,r0", "move #>$03ff,a", "move a1,m0")
    e("cmp #>2,b"); a.emit(J("ne"), "w_es_3")
    a.emit(do_imm(BLK), "w_es2_end")
    e("move y:(r0)+,x0", "mpy y0,x0,a", "move y:(r0)+,x1", "move a,y:(r4)+")
    L("w_es2_end"); e("move a,y:(r5)+")
    e("move #>$ffffff,a", "move a1,m0"); a.emit(J("al"), "w_ext_gate_chk")

    L("w_es_3")
    e("cmp #>3,b"); a.emit(J("ne"), "w_es_4")
    a.emit(do_imm(BLK), "w_es3_end")
    e("move y:(r0)+,x1", "move y:(r0)+,x0", "mpy y0,x0,a", "move a,y:(r4)+")
    L("w_es3_end"); e("move a,y:(r5)+")
    e("move #>$ffffff,a", "move a1,m0"); a.emit(J("al"), "w_ext_gate_chk")

    L("w_es_4")
    a.emit(do_imm(BLK), "w_es4_end")
    e("move y:(r0)+,x0", "mpy y0,x0,a", "move a,y:(r4)+")
    e("move y:(r0)+,x0", "mpy y0,x0,a")
    L("w_es4_end"); e("move a,y:(r5)+")
    e("move #>$ffffff,a", "move a1,m0"); a.emit(J("al"), "w_ext_gate_chk")

    # 5..9: Pre-Fader Drum 1..4 / All-Drums Tap X:$3680..$369F (Q23 -> Q20)
    L("w_es_5")
    e(f"move #>${X_DRUM_TAP:x},r0", "nop")
    a.emit(do_imm(BLK), "w_es5_end")
    e("move x:(r0)+,x0", "mpy y0,x0,a", "move a,y:(r4)+")
    L("w_es5_end"); e("move a,y:(r5)+")

    L("w_ext_gate_chk")
    ld(W_EXT_GATE, "a"); e("tst a"); a.emit(J("eq"), "w_ext_done")
    # Set W_DRY_MOD_FLG = 1 only when Role=0 + Open + 0 keys (preserves clean ext dry path on all 14 algos)
    e("clr b")
    ld(W_MAX_AENV, "a"); e("tst a"); a.emit(J("ne"), "w_ext_dm_st")
    ld(W_EXT_ROLE, "a"); e("tst a"); a.emit(J("ne"), "w_ext_dm_st")
    e("move #>1,b")
    L("w_ext_dm_st")
    st("b", W_DRY_MOD_FLG)
    # Smooth drone crossfade: drone_amt = $7FFFFF - W_MAX_AENV (in W_INC1)
    e("move #>$7fffff,a"); ld(W_MAX_AENV, "x0"); e("sub x0,a")
    e("tst a"); a.emit(J("le"), "w_live_open_aenv")
    st("a", W_INC1)
    # For cross-mod algos requiring a Carrier/Modulator (RING, TZFM, VOC, BITCMP), mix crossfaded drone
    ld(W_ALGO, "b")
    e(f"cmp #>{ALGO_RING},b");   a.emit(J("eq"), "w_drone_go")
    e(f"cmp #>{ALGO_TZFM},b");   a.emit(J("eq"), "w_drone_go")
    e(f"cmp #>{ALGO_VOC},b");    a.emit(J("eq"), "w_drone_go")
    e(f"cmp #>{ALGO_BITCMP},b"); a.emit(J("ne"), "w_live_open_aenv")
    L("w_drone_go")
    ld(WARPS_VOICES_BASE + WV_INC, "a"); e("tst a"); a.emit(J("ne"), "w_drone_inc_ok")
    e("move #>$00b299,a")                                                                  # ~130.8 Hz C3 fallback
    L("w_drone_inc_ok")
    ld(W_EXT_ROLE, "b"); e("tst b"); a.emit(J("ne"), "w_drn_role1")
    st("a", W_TMP0)
    e("move #>1,b"); st("b", W_TMP2)
    e(f"move #>${Y_CAR_L:x},r0", f"move #>${Y_CAR_R:x},r1")
    a.emit(J("al"), "w_drn_wave")
    L("w_drn_role1")
    e("move a,y0"); ld(W_OSC2_RAT, "x0"); e("mpy y0,x0,a", "asl #4,a,a")
    e("move #>$700000,x0", "cmp x0,a", "tgt x0,a", "move #>1,x0", "cmp x0,a", "tlt x0,a")
    st("a", W_TMP0)
    e("clr b"); st("b", W_TMP2)
    e(f"move #>${Y_MOD_L:x},r0", f"move #>${Y_MOD_R:x},r1")
    L("w_drn_wave")
    e("clr a"); ld(W_ALGO, "b"); e(f"cmp #>{ALGO_VOC},b"); a.emit(J("ne"), "w_drn_w_st")
    e("move #>1,a")
    L("w_drn_w_st"); st("a", W_TMP1)
    # Shared 32-sample crossfaded drone loop (Sine or Vocoder Saw; scaled by W_INC1, summed into Y_CAR/Y_MOD)
    a.emit(do_imm(BLK), "w_drn_end")
    ld(WX_DRONE_PH, "a"); ld(W_TMP0, "x0"); e("add x0,a"); st("a1", WX_DRONE_PH)
    ld(W_TMP1, "b"); e("tst b"); a.emit(J("eq"), "w_drn_sin")
    e("move a1,x1", "bchg #23,x1", "move x1,a", "asr #3,a,a")
    a.emit(J("al"), "w_drn_amp")
    L("w_drn_sin")
    jsr_to("warps_sine_q20")
    L("w_drn_amp")
    e("move a,x0")
    ld(W_TMP2, "b"); e("tst b"); a.emit(J("eq"), "w_drn_mix")
    ld(W_OSC1_DRV, "y0"); e("mpy y0,x0,a", "asl #3,a,a")
    a.emit(J("al"), "w_drn_st")
    L("w_drn_mix")
    ld(W_OSC2_MIX, "y0"); e("mpy y0,x0,a")
    L("w_drn_st")
    e("move a,x0"); ld(W_INC1, "y0"); e("mpy y0,x0,a")
    e("move y:(r0),b", "add a,b", "move b,y:(r0)+")
    e("move y:(r1),b", "add a,b")
    L("w_drn_end"); e("move b,y:(r1)+")
    L("w_live_open_aenv")
    e("move #>$7fffff,a"); st("a", W_MAX_AENV)

    L("w_ext_done")
    # Idle fast-path: skip algos & filters when no env active, reso < self-osc, and filter tanks < $20 (flush denormals)
    ld(W_MAX_AENV, "a"); e("tst a"); a.emit(J("ne"), "w_active")
    ld(W_RESO, "a"); e("move #>$680000,x0", "cmp x0,a"); a.emit(J("ge"), "w_active")
    ld(W_ALGO, "b"); e(f"cmp #>{ALGO_SHIFT},b"); a.emit(J("ne"), "w_idle_flt")
    ld(WX_SH_FBL, "a"); e("abs a", "move #>$000020,x0", "cmp x0,a"); a.emit(J("ge"), "w_active")
    L("w_idle_flt")
    e(f"move #>${WX_FLT_F1L:x},r0", "clr b", "nop")
    a.emit(do_imm(12), "w_idle_chk")
    e("move x:(r0)+,a", "abs a", "cmp b,a", "tgt a,b")
    L("w_idle_chk"); e("nop")
    e("move #>$000020,x0", "cmp x0,b"); a.emit(J("ge"), "w_active")
    e(f"move #>${WX_FLT_F1L:x},r0", "clr a", "nop")
    a.emit(do_imm(12), "w_idle_zf")
    L("w_idle_zf"); e("move a,x:(r0)+")
    st("a", WX_DC_XL); st("a", WX_DC_YL); st("a", WX_DC_XR); st("a", WX_DC_YR)
    e(f"move #>${WX_SH_FBL:x},r0", "nop")
    a.emit(do_imm(4), "w_idle_zsh")
    L("w_idle_zsh"); e("move a,x:(r0)+")
    e(f"move #>${WX_HILB_L:x},r0", "nop")
    a.emit(do_imm(32), "w_idle_zhb")
    L("w_idle_zhb"); e("move a,x:(r0)+")
    e(f"move #>${YW_VA_F1:x},r0", "nop")
    a.emit(do_imm(40), "w_idle_zvc")
    L("w_idle_zvc"); e("move a,y:(r0)+")
    e(f"move #>${Y_DOP_BUF:x},r0", "nop")
    a.emit(do_imm(512), "w_idle_zdop")
    L("w_idle_zdop"); e("move a,y:(r0)+")
    a.emit(D.jmp, "w_zout_exit")
    L("w_active")

    # -----------------------------------------------------------------------
    # 4. Effective Modulated Timbre W_TIMB_EFF = clamp(W_TIMBRE + W_ENV_TMB * W_MAX_MENV, 0, $7FFFFF)
    # -----------------------------------------------------------------------
    ld(W_MAX_MENV, "y0"); ld(W_ENV_TMB, "x0"); e("mpy y0,x0,b")
    ld(W_TIMBRE, "a"); e("add b,a", "clr b", "cmp b,a", "tlt b,a", "move #>$7fffff,x0", "cmp x0,a", "tgt x0,a")
    st("a", W_TIMB_EFF)

    # -----------------------------------------------------------------------
    # 5. Warps Parasites 8-Algorithm Block: Y_CAR_L/R + Y_MOD_L/R -> Y_SHP_L/R
    # -----------------------------------------------------------------------
    ld(W_ALGO, "b")
    e(f"cmp #>{ALGO_XFOLD},b"); a.emit(J("eq"), "w_algo_xfold")
    e(f"cmp #>{ALGO_RING},b");  a.emit(J("eq"), "w_algo_ring")
    e(f"cmp #>{ALGO_TZFM},b");  a.emit(J("eq"), "w_algo_tzfm")
    e(f"cmp #>{ALGO_VOC},b");   a.emit(J("eq"), "w_algo_voc_j")
    e(f"cmp #>{ALGO_CHEB},b");  a.emit(J("eq"), "w_algo_cheb_j")
    e(f"cmp #>{ALGO_SHIFT},b"); a.emit(J("eq"), "w_algo_shift_j")
    e(f"cmp #>{ALGO_DOP},b");   a.emit(J("eq"), "w_algo_dop_j")
    e(f"cmp #>{ALGO_BITCMP},b"); a.emit(J("eq"), "w_algo_bitcmp_j")
    a.emit(J("al"), "w_algo_pb_out")

    L("w_algo_voc_j");    a.emit(J("al"), "w_algo_voc")
    L("w_algo_cheb_j");   a.emit(J("al"), "w_algo_cheb")
    L("w_algo_shift_j");  a.emit(J("al"), "w_algo_shift")
    L("w_algo_dop_j");    a.emit(J("al"), "w_algo_dop")
    L("w_algo_bitcmp_j"); a.emit(J("al"), "w_algo_bitcmp")

    # ---- ALGO 0: CROSS-FOLD (Zero-DC bias subtraction -> zero release pop) ----
    L("w_algo_xfold")
    ld(W_TIMB_EFF, "y0"); e("move #>$480000,x0", "mpy y0,x0,a", "asr #2,a,a", "add #>$038000,a"); st("a", W_TMP0)
    ld(W_BIAS, "a"); e("asr #3,a,a"); st("a", W_TMP1)
    e(f"move #>${Y_CAR_L:x},r0", f"move #>${Y_MOD_L:x},r1", f"move #>${Y_SHP_L:x},r4")
    e(f"move #>${Y_CAR_R:x},r2", f"move #>${Y_MOD_R:x},r3", f"move #>${Y_SHP_R:x},r5")
    a.emit(do_imm(BLK), "w_xf_end")
    ld(W_TMP0, "y0"); e("move y:(r0)+,x0", "mpy y0,x0,a", "move y:(r1)+,x0", "mac y0,x0,a", "asl #3,a,a")
    ld(W_TMP1, "x0"); e("add x0,a")
    jsr_to("warps_sine_a_norm_q20")
    ld(WX_BIAS_SIN, "x0"); e("sub x0,a", "move a,y:(r4)+")
    ld(W_TMP0, "y0"); e("move y:(r2)+,x0", "mpy y0,x0,a", "move y:(r3)+,x0", "mac y0,x0,a", "asl #3,a,a")
    ld(W_TMP1, "x0"); e("add x0,a")
    jsr_to("warps_sine_a_norm_q20")
    ld(WX_BIAS_SIN, "x0"); e("sub x0,a", "move a,y:(r5)+", "nop")
    L("w_xf_end"); e("nop")
    a.emit(J("al"), "w_post_filter")

    # ---- ALGO 1: ANALOG DIODE RING MODULATOR ----
    L("w_algo_ring")
    ld(W_TIMB_EFF, "y0"); e("move #>$700000,x0", "mpy y0,x0,a", "asr #2,a,a", "add #>$120000,a"); st("a", W_TMP0)
    ld(W_BIAS, "a"); e("asr #3,a,a"); st("a", W_TMP1)
    e(f"move #>${Y_CAR_L:x},r0", f"move #>${Y_MOD_L:x},r1", f"move #>${Y_SHP_L:x},r4")
    e(f"move #>${Y_CAR_R:x},r2", f"move #>${Y_MOD_R:x},r3", f"move #>${Y_SHP_R:x},r5")
    ld(W_EXT_SRC, "b"); e("tst b"); a.emit(J("ne"), "w_rm_ext")
    ld(W_TMP0, "y0")
    a.emit(do_imm(BLK), "w_rmi_end")
    e("move y:(r1)+,x0", "mpy y0,x0,a", "asl #3,a,a")
    jsr_to("warps_tanh_q20"); e("move a,y:(r4)+")
    e("move y:(r3)+,x0", "mpy y0,x0,a", "asl #3,a,a")
    jsr_to("warps_tanh_q20"); e("move a,y:(r5)+", "nop")
    L("w_rmi_end"); e("nop")
    a.emit(J("al"), "w_post_filter")

    L("w_rm_ext")
    a.emit(do_imm(BLK), "w_rme_end")
    ld(W_TMP1, "b"); e("move y:(r1)+,x0", "add x0,b", "move b,y0", "move y:(r0)+,x0", "mpy y0,x0,a", "asl #3,a,a", "move a,x0")
    ld(W_TMP0, "y0"); e("mpy y0,x0,a", "asl #3,a,a")
    jsr_to("warps_tanh_q20"); e("move a,y:(r4)+")
    ld(W_TMP1, "b"); e("move y:(r3)+,x0", "add x0,b", "move b,y0", "move y:(r2)+,x0", "mpy y0,x0,a", "asl #3,a,a", "move a,x0")
    ld(W_TMP0, "y0"); e("mpy y0,x0,a", "asl #3,a,a")
    jsr_to("warps_tanh_q20"); e("move a,y:(r5)+", "nop")
    L("w_rme_end"); e("nop")
    a.emit(J("al"), "w_post_filter")

    # ---- ALGO 2: THROUGH-ZERO LINEAR PM/FM ----
    L("w_algo_tzfm")
    e(f"move #>${Y_CAR_L:x},r0", f"move #>${Y_MOD_L:x},r1", f"move #>${Y_SHP_L:x},r4")
    e(f"move #>${Y_CAR_R:x},r2", f"move #>${Y_MOD_R:x},r3", f"move #>${Y_SHP_R:x},r5")
    ld(W_EXT_SRC, "b"); e("tst b"); a.emit(J("ne"), "w_fm_ext")
    # Internal polyphonic TZ-FM already rendered per-voice into Y_MOD_L/R -> drive * tanh
    ld(W_OSC1_DRV, "y0")
    a.emit(do_imm(BLK), "w_fmi_end")
    e("move y:(r1)+,x0", "mpy y0,x0,a", "asl #3,a,a")
    jsr_to("warps_tanh_q20"); e("move a,y:(r4)+")
    e("move y:(r3)+,x0", "mpy y0,x0,a", "asl #3,a,a")
    jsr_to("warps_tanh_q20"); e("move a,y:(r5)+", "nop")
    L("w_fmi_end"); e("nop")
    a.emit(J("al"), "w_post_filter")

    L("w_fm_ext")
    ld(W_TIMB_EFF, "a"); st("a", W_TMP0)
    ld(W_BIAS, "a"); e("asr #3,a,a"); st("a", W_TMP1)
    a.emit(do_imm(BLK), "w_fme_end")
    e("move y:(r1)+,x0"); ld(W_TMP0, "y0"); e("mpy y0,x0,a", "asl a", "move y:(r0)+,b", "asr b", "add b,a")
    ld(W_TMP1, "x0"); e("add x0,a")
    jsr_to("warps_sine_a_norm_q20")
    ld(WX_BIAS_SIN, "x0"); e("sub x0,a", "move a,y:(r4)+")
    e("move y:(r3)+,x0"); ld(W_TMP0, "y0"); e("mpy y0,x0,a", "asl a", "move y:(r2)+,b", "asr b", "add b,a")
    ld(W_TMP1, "x0"); e("add x0,a")
    jsr_to("warps_sine_a_norm_q20")
    ld(WX_BIAS_SIN, "x0"); e("sub x0,a", "move a,y:(r5)+", "nop")
    L("w_fme_end"); e("nop")
    a.emit(J("al"), "w_post_filter")

    # ---- ALGO 3: 8-BAND FORMANT VOCODER (Stereo-summed Car & Mod -> X_VOC_SCR) ----
    L("w_algo_voc")
    e(f"move #>${Y_CAR_L:x},r0", f"move #>${Y_CAR_R:x},r1", f"move #>${X_VOC_SCR:x},r4", "nop")
    a.emit(do_imm(BLK), "w_voc_cm")
    e("move y:(r0)+,a", "move y:(r1)+,x0", "add x0,a", "asr a")
    L("w_voc_cm"); e("move a,x:(r4)+")
    e(f"move #>${Y_MOD_L:x},r0", f"move #>${Y_MOD_R:x},r1", f"move #>${X_VOC_SCR + 32:x},r4", "nop")
    a.emit(do_imm(BLK), "w_voc_mm")
    e("move y:(r0)+,a", "move y:(r1)+,x0", "add x0,a", "asr a")
    L("w_voc_mm"); e("move a,x:(r4)+")
    e(f"move #>${Y_SHP_L:x},r0", "clr a")
    a.emit(do_imm(BLK), "w_voc_z")
    L("w_voc_z"); e("move a,y:(r0)+")
    ld(W_TIMB_EFF, "a"); e("sub #>$400000,a", "asr #3,a,a"); st("a", W_TMP0)
    # Quadratic release curve: inv = (0x7FFFFF - W_BIAS) >> 1 in [0..1]; W_TMP1 = $7FF800 - (inv^2 >> 5)
    e("move #>$7fffff,a"); ld(W_BIAS, "x0"); e("sub x0,a", "asr a", "move a,x0")
    e("mpy x0,x0,a", "asr #5,a,a", "move #>$7ff800,b", "sub a,b"); st("b", W_TMP1)
    e("clr a"); st("a", W_TMP2)

    L("w_voc_band")
    ld(W_TMP2, "b"); e("tst b"); a.emit(J("ne"), "w_vb_nz")
    e("move #>$188000,a"); a.emit(J("al"), "w_vb_done")
    L("w_vb_nz")
    e("tfr b,a", "asl #3,a,a", "sub b,a", "asl #15,a,a", "add #>$190000,a")
    L("w_vb_done")
    st("a", W_GAIN_CUR)
    e("move #>$100000,b"); st("b", W_FLT_KH)
    jsr_to("warps_svf_calc_semi")

    # Analysis SVF over 32 samples of X_VOC_SCR+32 (stereo-summed modulator)
    ld(W_TMP2, "b"); e("move b1,n4")
    e(f"move #>${YW_VA_F1:x},r4", "nop", "lua (r4+n4),r2")
    e(f"move #>${YW_VA_F2:x},r4", "nop", "lua (r4+n4),r3")
    e(f"move #>${YW_V_ENV:x},r4", "nop", "lua (r4+n4),r5")
    e("move y:(r2),y1", "move y:(r5),a"); st("a", W_INC0)
    ld(W_TMP1, "y0")
    e(f"move #>${X_VOC_SCR + 32:x},r0", "nop")
    a.emit(do_imm(BLK), "w_va_end")
    e("move y:(r3),b", "move x:(r0)+,a", "sub b,a", "move a,x1")
    ld(W_FLT_A1, "x0"); e("mpy x0,y1,a")
    ld(W_FLT_A2, "x0"); e("mac x1,x0,a"); st("a", W_INC1)
    e("mac x0,y1,b")
    ld(W_FLT_A3, "x0"); e("mac x1,x0,b")
    e("asl a", "sub y1,a", "move a,y1")
    e("asl b", "move y:(r3),x0", "sub x0,b", "move b,y:(r3)")
    ld(W_INC1, "a"); e("abs a", "asl #4,a,a")
    ld(W_INC0, "x0"); e("cmp x0,a"); a.emit(J("gt"), "w_va_atk")
    e("mpy y0,x0,a"); a.emit(J("al"), "w_va_envst")
    L("w_va_atk")
    e("sub x0,a", "asr #3,a,a", "add x0,a")
    L("w_va_envst")
    st("a", W_INC0)
    L("w_va_end"); e("nop")
    e("move y1,y:(r2)")
    ld(W_INC0, "a"); e("move #>$400000,x0", "cmp x0,a", "tgt x0,a")
    st("a", W_INC0); e("move a,y:(r5)")

    # Synthesis SVF over 32 samples of X_VOC_SCR (stereo-summed carrier; L only, dup->R after 8 bands)
    ld(W_GAIN_CUR, "a"); ld(W_TMP0, "x0"); e("add x0,a")
    e("move #>$100000,b"); st("b", W_FLT_KH)
    jsr_to("warps_svf_calc_semi")
    ld(W_TMP2, "b"); e("move b1,n4")
    e(f"move #>${YW_VS_F1:x},r4", "nop", "lua (r4+n4),r2")
    e(f"move #>${YW_VS_F2:x},r4", "nop", "lua (r4+n4),r3")
    e("move y:(r2),y1")
    ld(W_INC0, "y0")
    e(f"move #>${X_VOC_SCR:x},r0", f"move #>${Y_SHP_L:x},r4")
    a.emit(do_imm(BLK), "w_vs_end")
    e("move y:(r3),b", "move x:(r0)+,a", "sub b,a", "move a,x1")
    ld(W_FLT_A1, "x0"); e("mpy x0,y1,a")
    ld(W_FLT_A2, "x0"); e("mac x1,x0,a"); st("a", W_INC1)
    e("mac x0,y1,b")
    ld(W_FLT_A3, "x0"); e("mac x1,x0,b")
    e("asl a", "sub y1,a", "move a,y1")
    e("asl b", "move y:(r3),x0", "sub x0,b", "move b,y:(r3)")
    ld(W_INC1, "x0"); e("mpy y0,x0,a", "asl #2,a,a", "move a,x0")
    e("move y:(r4),a", "add x0,a")
    L("w_vs_end"); e("move a,y:(r4)+")
    e("move y1,y:(r2)")

    ld(W_TMP2, "a"); e("add #>1,a"); st("a", W_TMP2); e("cmp #>8,a")
    a.emit(J("lt"), "w_voc_band")
    # Copy mono vocoder sum Y_SHP_L -> Y_SHP_R once
    e(f"move #>${Y_SHP_L:x},r0", f"move #>${Y_SHP_R:x},r1", "nop")
    a.emit(do_imm(BLK), "w_voc_lr")
    e("move y:(r0)+,a")
    L("w_voc_lr"); e("move a,y:(r1)+")
    a.emit(J("al"), "w_post_filter")

    # ---- ALGO 4: CHEBYSHEV WAVESHAPER (Continuous T_1..T_6 order morph) ----
    L("w_algo_cheb")
    ld(W_TIMB_EFF, "y0"); e("move #>$500000,x0", "mpy y0,x0,a"); st("a", W_TMP0)
    e("asr #20,a,a", "move #>4,x0", "cmp x0,a", "tgt x0,a", "clr b", "cmp b,a", "tlt b,a")
    st("a1", W_INC0)
    ld(W_TMP0, "a"); e("and #>$0fffff,a", "asl #3,a,a"); st("a1", W_INC1)
    ld(W_BIAS, "a"); e("asr #3,a,a", "add #>$0e6000,a"); st("a", W_TMP1)
    e(f"move #>${Y_CAR_L:x},r0", f"move #>${Y_MOD_L:x},r1", f"move #>${Y_SHP_L:x},r4")
    e(f"move #>${Y_CAR_R:x},r2", f"move #>${Y_MOD_R:x},r3", f"move #>${Y_SHP_R:x},r5")
    a.emit(do_imm(BLK), "w_ch_end")
    e("move y:(r0)+,a", "move y:(r1)+,x0", "add x0,a", "move a,x0"); ld(W_TMP1, "y0"); e("mpy y0,x0,a", "asl #3,a,a")
    jsr_to("warps_cheb_q20")
    e("move a,y:(r4)+")
    e("move y:(r2)+,a", "move y:(r3)+,x0", "add x0,a", "move a,x0"); ld(W_TMP1, "y0"); e("mpy y0,x0,a", "asl #3,a,a")
    jsr_to("warps_cheb_q20")
    e("move a,y:(r5)+", "nop")
    L("w_ch_end"); e("nop")
    a.emit(J("al"), "w_post_filter")

    # ---- ALGO 5: HILBERT FREQUENCY SHIFTER (Stereo-summed input -> Up / Down SSB) ----
    L("w_algo_shift")
    jsr_to("warps_mono_mix_xscr")
    # Deadbanded signed quadratic rate law (0 Hz at timbre=63..64, smooth ~0.2..1465 Hz barberpole/SSB)
    ld(W_TIMB_EFF, "a"); e("sub #>$400000,a", "tfr a,b", "abs a", "sub #>$00c000,a")
    a.emit(J("le"), "w_fs_zero")
    e("asl a", "move a,x0", "mpy x0,x0,a", "asr #4,a,a")
    e("tst b"); a.emit(J("ge"), "w_fs_st")
    e("neg a"); a.emit(J("al"), "w_fs_st")
    L("w_fs_zero"); e("clr a")
    L("w_fs_st"); st("a", W_TMP0)
    ld(W_FB_WIDTH, "a"); e("asr #1,a,a"); st("a", W_TMP1)
    e(f"move #>${X_VOC_SCR:x},r0", f"move #>${Y_SHP_L:x},r4", f"move #>${Y_SHP_R:x},r5", "move #4,n2")
    a.emit(do_imm(BLK), "w_fs_end")
    e("move x:(r0)+,a")
    ld(WX_SH_FBL, "x0"); ld(W_TMP1, "y0"); e("mac y0,x0,a")
    jsr_to("warps_tanh_q20")
    st("a", W_INC1)
    e(f"move #>${WX_HILB_L:x},r2")
    a.emit(lambda t: D.move_imm_r(1, t), "w_hilb_tbl")
    jsr_to("warps_hilb4")
    ld(WX_SH_Z1L, "x1"); st("a", WX_SH_Z1L); st("x1", W_GAIN_CUR)
    ld(W_INC1, "a")
    jsr_to("warps_hilb4")
    st("a", W_INC0)
    ld(WX_SH_PH, "a"); ld(W_TMP0, "x0"); e("add x0,a"); st("a1", WX_SH_PH)
    e("move a1,x0"); st("x0", W_INC1)
    jsr_to("warps_sine_q20"); e("move a,y1")
    ld(W_INC1, "a"); e("add #>$400000,a"); jsr_to("warps_sine_q20")
    e("move a,x1")
    # L = up = I*cos - Q*sin, R = dn = I*cos + Q*sin
    ld(W_GAIN_CUR, "x0"); e("mpy x1,x0,a", "asl #3,a,a")
    ld(W_INC0, "x0"); e("mpy x0,y1,b", "asl #3,b,b")
    e("move a,y0", "sub b,a", "move a,y:(r4)+"); st("a", WX_SH_FBL)
    e("move y0,a", "add b,a")
    L("w_fs_end"); e("move a,y:(r5)+")
    a.emit(J("al"), "w_post_filter")

    # ---- ALGO 6: BINAURAL DOPPLER PANNER (Stereo-summed + Fractional Linear Interp + Zero Zipper) ----
    L("w_algo_dop")
    jsr_to("warps_mono_mix_xscr")
    ld(W_TIMB_EFF, "a"); e("sub #>$400000,a", "asl a")
    jsr_to("warps_sine_q20")
    e("move a,x0", "tfr a,b", "asl a", "add x0,a")
    e("move #>$480000,b", "sub a,b"); st("b", WX_DOP_GL)
    e("move #>$480000,b", "add a,b"); st("b", WX_DOP_GR)
    # Connect W_FB_WIDTH (Page +2 K7 "Doppler room") to ITD excursion (+-16..+-120 samples in 512-word Y_DOP_BUF)
    ld(W_FB_WIDTH, "y0"); e("move #>$340000,x1", "mpy x1,y0,a", "add #>$080000,a", "move a,y0")
    e("mpy y0,x0,a", "asl #3,a,a", "move #>$400000,b", "add a,b"); st("b", WX_DOP_TL)
    e("move #>$400000,b", "sub a,b"); st("b", WX_DOP_TR)
    ld(WX_DOP_CL, "a"); e("tst a"); a.emit(J("ne"), "w_dop_init_ok")
    ld(WX_DOP_TL, "a"); st("a", WX_DOP_CL)
    ld(WX_DOP_TR, "a"); st("a", WX_DOP_CR)
    L("w_dop_init_ok")

    e(f"move #>${Y_DOP_BUF:x},r2", "move #>$01ff,a", "move a1,m2", "move a1,m3")
    ld(WX_DOP_WR, "n2"); e("nop", "lua (r2+n2),r2")
    e(f"move #>${X_VOC_SCR:x},r0", f"move #>${Y_SHP_L:x},r4", f"move #>${Y_SHP_R:x},r5", "nop")
    a.emit(do_imm(BLK), "w_dop_end")
    e("move x:(r0)+,a", "move a,y:(r2)+")
    # Smooth fractional delay L -> linear interp -> * WX_DOP_GL
    ld(WX_DOP_TL, "a"); ld(WX_DOP_CL, "b"); jsr_to("warps_dop_interp")
    e("move a,x0"); ld(W_TMP0, "b"); st("b", WX_DOP_CL)
    ld(WX_DOP_GL, "y0"); e("mpy y0,x0,a", "move a,y:(r4)+")
    # Smooth fractional delay R
    ld(WX_DOP_TR, "a"); ld(WX_DOP_CR, "b"); jsr_to("warps_dop_interp")
    e("move a,x0"); ld(W_TMP0, "b"); st("b", WX_DOP_CR)
    ld(WX_DOP_GR, "y0"); e("mpy y0,x0,a")
    L("w_dop_end"); e("move a,y:(r5)+")
    e("move r2,a", f"sub #>${Y_DOP_BUF:x},a"); st("a1", WX_DOP_WR)
    e("move #>$ffffff,a", "move a1,m2", "move a1,m3")
    a.emit(J("al"), "w_post_filter")

    # ---- ALGO 7: BIT-MANGLER / COMPARATOR (Zero-Tail Crackle + Timbre Morph + Bias Threshold) ----
    L("w_algo_bitcmp")
    ld(W_BIAS, "a"); e("asr #3,a,a"); st("a", W_TMP2)
    e(f"move #>${Y_CAR_L:x},r0", f"move #>${Y_MOD_L:x},r1", f"move #>${Y_SHP_L:x},r4")
    e(f"move #>${Y_CAR_R:x},r2", f"move #>${Y_MOD_R:x},r3", f"move #>${Y_SHP_R:x},r5")
    a.emit(do_imm(BLK), "w_bc_end")
    e("move y:(r0)+,a", "move y:(r1)+,b"); jsr_to("warps_bitcmp_sample"); e("move a,y:(r4)+")
    e("move y:(r2)+,a", "move y:(r3)+,b"); jsr_to("warps_bitcmp_sample"); e("move a,y:(r5)+", "nop")
    L("w_bc_end"); e("nop")
    a.emit(J("al"), "w_post_filter")

    # ---- ALGO 8..13: PLAITS / BRAIDS SOFT-SATURATED STEREO OUTPUT ----
    L("w_algo_pb_out")
    ld(W_EXT_SRC, "a"); e("tst a"); a.emit(J("ne"), "w_algo_pb_ext")
    L("w_pbo_start")
    e(f"move #>${Y_MOD_L:x},r1", f"move #>${Y_SHP_L:x},r4", f"move #>${Y_MOD_R:x},r3", f"move #>${Y_SHP_R:x},r5")
    ld(W_ALGO, "b"); e(f"cmp #>{ALGO_SYNC},b"); a.emit(J("eq"), "w_pbo_raw")
    e(f"cmp #>{ALGO_CZPD},b"); a.emit(J("eq"), "w_pbo_raw")
    # True Mid/Side stereo width for ALGO 8, 10, 11, 13 (w=0 mono, w=1 full stereo, no L/R swap)
    a.emit(do_imm(BLK), "w_pbow_end")
    e("move y:(r1)+,a", "move y:(r3)+,x1", "tfr a,b", "add x1,b", "asr b")
    e("sub x1,a", "asr a", "move a,x0")
    ld(W_FB_WIDTH, "y0"); e("mpy y0,x0,a", "move a,x0")
    e("tfr b,a", "sub x0,b"); st("b", W_TMP0)
    e("add x0,a", "move a,x0")
    ld(W_OSC1_DRV, "y0"); e("mpy y0,x0,a", "asl #4,a,a")
    jsr_to("warps_tanh_q20"); e("move a,y:(r4)+")
    ld(W_TMP0, "x0"); e("mpy y0,x0,a", "asl #4,a,a")
    jsr_to("warps_tanh_q20"); e("move a,y:(r5)+", "nop", "nop")
    L("w_pbow_end"); e("nop")
    a.emit(J("al"), "w_post_filter")

    L("w_pbo_raw")
    ld(W_OSC1_DRV, "y0")
    a.emit(do_imm(BLK), "w_pbo_end")
    e("move y:(r1)+,x0", "mpy y0,x0,a", "asl #4,a,a")
    jsr_to("warps_tanh_q20"); e("move a,y:(r4)+")
    e("move y:(r3)+,x0", "mpy y0,x0,a", "asl #4,a,a")
    jsr_to("warps_tanh_q20"); e("move a,y:(r5)+", "nop")
    L("w_pbo_end"); e("nop")
    a.emit(J("al"), "w_post_filter")

    L("w_algo_pb_ext")
    e(f"move #>${Y_CAR_L:x},r0", f"move #>${Y_MOD_L:x},r1", f"move #>${Y_CAR_R:x},r2", f"move #>${Y_MOD_R:x},r3", "nop")
    a.emit(do_imm(BLK), "w_pbo_ext_end")
    e("move y:(r0)+,x0", "move y:(r1),y0", "mpy y0,x0,a", "asl #3,a,a", "move a,x1", "tfr x0,b", "add y0,b")
    ld(W_BIAS, "y0"); e("mac x1,y0,b", "move b,y:(r1)+")
    e("move y:(r2)+,x0", "move y:(r3),y0", "mpy y0,x0,a", "asl #3,a,a", "move a,x1", "tfr x0,b", "add y0,b")
    ld(W_BIAS, "y0"); e("mac x1,y0,b", "move b,y:(r3)+")
    L("w_pbo_ext_end"); e("nop")
    a.emit(J("al"), "w_pbo_start")

    # -----------------------------------------------------------------------
    # 6. Unconditional Post-Shaper DC Blocker + Stereo Resonant Filter
    # -----------------------------------------------------------------------
    L("w_post_filter")
    e(f"move #>${Y_SHP_L:x},r0", f"move #>${WX_DC_XL:x},r2"); jsr_to("warps_dc_ch")
    e(f"move #>${Y_SHP_R:x},r0", f"move #>${WX_DC_XR:x},r2"); jsr_to("warps_dc_ch")
    ld(W_MAX_MENV, "y0"); ld(W_ENV_CUT, "x0"); e("mpy y0,x0,b")
    ld(W_CUT_SEMI, "a"); e("add b,a")
    ld(W_TOP_NOTE, "b"); e("tst b"); a.emit(J("eq"), "w_pf_nokt")
    e("move #>$1e0000,x0", "sub x0,b", "move b,x0"); ld(W_KEYTRK, "y0"); e("mac y0,x0,a")
    L("w_pf_nokt")
    e("clr b", "cmp b,a", "tlt b,a", "move #>$43ffff,x0", "cmp x0,a", "tgt x0,a")
    ld(W_RESO, "b"); jsr_to("warps_res_filter_calc")

    ld(W_FTYPE, "b"); e(f"cmp #>{FLT_LAD24},b"); a.emit(J("eq"), "w_flt_ladder")
    jsr_to("warps_svf_stereo")
    a.emit(J("al"), "w_dry_wet")
    L("w_flt_ladder")
    jsr_to("warps_ladder_stereo")

    # -----------------------------------------------------------------------
    # 7. Dry/Wet Mix + Master Vol/Pan + Soft Limiter -> Y:$0840..$087F
    # -----------------------------------------------------------------------
    L("w_dry_wet")
    ld(W_MUTE, "a"); e("tst a"); a.emit(J("ne"), "w_zout_exit")
    ld(W_VOL, "x0"); ld(W_PAN_L, "y0"); e("mpy y0,x0,a"); st("a", W_TMP0)
    ld(W_PAN_R, "y0"); e("mpy y0,x0,a"); st("a", W_TMP1)
    ld(W_DRY_MOD_FLG, "a"); e("tst a"); a.emit(J("eq"), "w_dw_car")
    e(f"move #>${Y_MOD_L:x},r0", f"move #>${Y_MOD_R:x},r1"); a.emit(J("al"), "w_dw_go")
    L("w_dw_car")
    e(f"move #>${Y_CAR_L:x},r0", f"move #>${Y_CAR_R:x},r1")
    L("w_dw_go")
    e(f"move #>${Y_SHP_L:x},r2", f"move #>${Y_SHP_R:x},r3", f"move #>${Y_S1_OUT:x},r4", "nop")
    a.emit(do_imm(BLK), "w_out_end")
    # L (reload W_DRYWET because warps_tanh_q20 clobbers y1)
    ld(W_DRYWET, "y0"); e("move y:(r2)+,a", "move y:(r0)+,b", "sub b,a", "move a,x0", "tfr b,a", "mac y0,x0,a")
    e("move a,x0"); ld(W_TMP0, "y0"); e("mpy y0,x0,a", "asl a")
    jsr_to("warps_tanh_q20"); e("move a,y:(r4)+")
    # R
    ld(W_DRYWET, "y0"); e("move y:(r3)+,a", "move y:(r1)+,b", "sub b,a", "move a,x0", "tfr b,a", "mac y0,x0,a")
    e("move a,x0"); ld(W_TMP1, "y0"); e("mpy y0,x0,a", "asl a")
    jsr_to("warps_tanh_q20"); e("move a,y:(r4)+", "nop")
    L("w_out_end"); e("nop")
    a.emit(J("al"), "w_exit")

    L("w_zout_exit")
    e(f"move #>${Y_S1_OUT:x},r0", "clr a")
    a.emit(do_imm(64), "w_zout")
    L("w_zout"); e("move a,y:(r0)+")

    L("w_exit")
    r6_live[0] = False
    e(f"move #>${W_M1_SV:x},r0", "nop")
    e("move x:(r0)+,m1", "move x:(r0)+,m2", "move x:(r0)+,m3", "move x:(r0)+,m4",
      "move x:(r0)+,m5", "move x:(r0)+,m6", "move x:(r0)+,r6",
      "move x:(r0)+,n1", "move x:(r0)+,n2", "move x:(r0)+,n6")
    ld(W_M0_SV, "a"); e("move a1,m0")
    a.emit(D.RTS)
    r6_live[0] = True

    # =======================================================================
    # Subroutines
    # =======================================================================

    # ---- warps_sine_a_norm_q20(a = Q20 phase) -> Q20 sine (falls through) ----
    L("warps_sine_a_norm_q20")
    e("asl #3,a,a")

    # ---- warps_sine_q20(a1 = unsigned 24-bit phase) -> a = Q20 sine; preserves y1, x1, r6 ----
    L("warps_sine_q20")
    e("clr b", "move a1,b1", "asr #16,b,b")
    e(f"add #>${LUT_SINE:x},b", "move b1,r6")
    e("move b0,a1", "lsr a", "move a1,y0")
    e("move x:(r6)+,b", "move x:(r6),a", "sub b,a", "move a,x0", "tfr b,a", "mac y0,x0,a", "asr #3,a,a")
    e(f"move #>${W_DOP_POS:x},r6")
    a.emit(D.RTS)

    # ---- warps_tanh_q20(a = Q20) -> a = Q20 tanh; preserves y0, restores r6 ----
    L("warps_tanh_q20")
    e("tfr a,b", "abs a", "move #>$200000,x0", "cmp x0,a"); a.emit(J("lt"), "wt_ip")
    e(f"move x:>${LUT_TANH + 256:x},a"); a.emit(J("al"), "wt_sgn")
    L("wt_ip")
    e("move a,x0", "asr #13,a,a", f"add #>${LUT_TANH:x},a", "move a1,r6")
    e("move x0,a", "and #>$001fff,a", "asl #10,a,a", "move a1,y1")
    e("move x:(r6)+,x1", "move x:(r6),a", "sub x1,a", "move a,x0", "move x1,a", "mac x0,y1,a")
    e(f"move #>${W_DOP_POS:x},r6")
    L("wt_sgn")
    e("tst b"); a.emit(J("ge"), "wt_ret")
    e("neg a")
    L("wt_ret")
    e("asr #3,a,a")
    a.emit(D.RTS)

    # ---- warps_cheb_q20(a = Q20 x, W_INC0 = order 0..4, W_INC1 = frac Q23) -> Q20 T_n morph ----
    L("warps_cheb_q20")
    jsr_to("warps_tanh_q20"); e("move a,x1", "move a,y0", "move #>$100000,y1")
    r6_live[0] = False
    e(f"move #>${X_VOC_SCR:x},r6", "nop", "move a,x:(r6)+")
    a.emit(do_imm(5), "wc_lp")
    e("mpy x1,y0,a", "asl #4,a,a", "sub y1,a")
    e("move #>$100000,x0", "cmp x0,a", "tgt x0,a", "move #>$f00000,x0", "cmp x0,a", "tlt x0,a")
    e("move y0,y1", "move a,y0")
    L("wc_lp"); e("move a,x:(r6)+")
    # Zero-at-zero normalization for even Chebyshev orders T_2, T_4, T_6 -> 0 DC step on release
    # x0 holds $f00000 (-$100000) from the clamp above
    e(f"move x:>${X_VOC_SCR + 1:x},a", "sub x0,a", f"move a,x:>${X_VOC_SCR + 1:x}")
    e(f"move x:>${X_VOC_SCR + 3:x},a", "add x0,a", f"move a,x:>${X_VOC_SCR + 3:x}")
    e(f"move x:>${X_VOC_SCR + 5:x},a", "sub x0,a", f"move a,x:>${X_VOC_SCR + 5:x}")
    e(f"move x:>${W_INC0:x},n6", f"move x:>${W_INC1:x},y0")
    e(f"move #>${X_VOC_SCR:x},r6", "nop", "lua (r6+n6),r6", "nop")
    e("move x:(r6)+,b", "move x:(r6),a", "sub b,a", "move a,x0", "tfr b,a", "mac y0,x0,a")
    e(f"move #>${W_DOP_POS:x},r6")
    a.emit(D.RTS)
    r6_live[0] = True

    # ---- warps_svf_calc_semi(a = Q15 semi, W_FLT_KH) -> computes W_FLT_A1/A2/A3; preserves y1=g_q19 ----
    L("warps_svf_calc_semi")
    e("clr b", "cmp b,a", "tlt b,a", "move #>$43ffff,x0", "cmp x0,a", "tgt x0,a")
    e("asr #15,a,b", "move b1,n6")
    e("and #>$007fff,a", "asl #8,a,a", "move a1,y1")
    e(f"move #>${LUT_SVF_G:x},r6", "nop", "lua (r6+n6),r6", "nop")
    e("move y:(r6)+,x1", "move y:(r6),a", "sub x1,a", "move a,x0", "move x1,a", "mac x0,y1,a")
    e(f"move #>${W_DOP_POS:x},r6")
    e("move #>1,x0", "cmp x0,a", "tlt x0,a")
    ld(W_FLT_KH, "b"); e("asr #3,b,b", "add a,b", "move b,x0", "move a,y1")
    e("mpy x0,y1,b", "asl #2,b,b", "add #>$020000,b")
    e("clr a", "move #>$020000,a1", "move b1,y0", "cmp y0,a"); a.emit(J("lt"), "wsc_div")
    e("move #>$7fffff,x0"); a.emit(J("al"), "wsc_st")
    L("wsc_div")
    e("andi #$fe,ccr", "rep #24", "div y0,a", "move a0,x0")
    L("wsc_st")
    st("x0", W_FLT_A1)
    e("mpy x0,y1,a", "asl #4,a,a", "move a,x0"); st("x0", W_FLT_A2)
    e("mpy x0,y1,a", "asl #4,a,a"); st("a", W_FLT_A3)
    a.emit(D.RTS)

    # ---- warps_res_filter_calc(a = Q15 semi, b = W_RESO Q23) ----
    L("warps_res_filter_calc")
    st("a", WX_TMP3)
    e("move #>$7fffff,a", "sub b,a", "move #>$002000,x0", "cmp x0,a", "tlt x0,a")
    st("a", W_FLT_KH)
    ld(WX_TMP3, "a")
    jsr_to("warps_svf_calc_semi")
    ld(W_RESO, "y0"); e("move #>$440000,x0", "mpy y0,x0,a")                               # k_lad Q20 0..4.25
    ld(W_FTYPE, "b"); e(f"cmp #>{FLT_LAD24},b"); a.emit(J("ne"), "wrc_done")
    st("a", W_FLT_A2)
    e("move y1,b", "add #>$080000,b", "move b1,y0", "clr a", "move y1,a1")
    e("cmp y0,a"); a.emit(J("lt"), "wrc_ldiv")
    e("move #>$780000,x0"); a.emit(J("al"), "wrc_lst")
    L("wrc_ldiv")
    e("andi #$fe,ccr", "rep #24", "div y0,a", "move a0,x0")
    L("wrc_lst")
    e("move #>$780000,x1", "tfr x0,a", "cmp x1,a", "tgt x1,a", "move a,x0")
    st("x0", W_FLT_A1)
    e("move #>$7fffff,a", "sub x0,a"); st("a", W_FLT_KH)                                  # (1 - G) Q23
    e("mpy x0,x0,a", "move a,x0", "mpy x0,x0,a", "move a,x0")                              # G4 = G^4 Q23
    ld(W_FLT_A2, "y0"); e("mpy y0,x0,b", "add #>$100000,b")                                # den = 1 + k*G^4 Q20
    e("clr a", "move #>$100000,a1", "move b1,y0", "cmp y0,a"); a.emit(J("lt"), "wrc_ddiv")
    e("move #>$7fffff,x0"); a.emit(J("al"), "wrc_dst")
    L("wrc_ddiv")
    e("andi #$fe,ccr", "rep #24", "div y0,a", "move a0,x0")
    L("wrc_dst")
    st("x0", W_FLT_A3)                                                                     # inv_den = 1/(1 + k*G^4) Q23
    L("wrc_done")
    a.emit(D.RTS)

    # ---- warps_svf_stereo(): 2-pole Cytomic ZDF SVF on Y_SHP_L / Y_SHP_R ----
    L("warps_svf_stereo")
    e(f"move #>${Y_SHP_L:x},r0", f"move #>${WX_FLT_F1L:x},r2"); jsr_to("warps_svf_ch")
    e(f"move #>${Y_SHP_R:x},r0", f"move #>${WX_FLT_F1R:x},r2", "nop")
    L("warps_svf_ch")
    a.emit(do_imm(BLK), "ws_ch_end")
    e("move y:(r0),a", "asr a"); jsr_to("warps_tanh_q20")
    st("a", W_TMP0)
    e("move x:(r2+1),x0", "sub x0,a", "move a,x1")
    e("move x:(r2+0),y1")
    ld(W_FLT_A1, "x0"); e("mpy x0,y1,a"); ld(W_FLT_A2, "x0"); e("mac x1,x0,a"); st("a", W_TMP1)
    e("move x:(r2+1),b"); e("mac x0,y1,b"); ld(W_FLT_A3, "x0"); e("mac x1,x0,b"); st("b", W_TMP2)
    e("asl a", "sub y1,a"); jsr_to("warps_tanh_q20"); e("move a,x:(r2+0)")
    ld(W_TMP2, "a"); e("asl a", "move x:(r2+1),x0", "sub x0,a", "move a,x:(r2+1)")
    ld(W_FTYPE, "b"); e("tst b"); a.emit(J("eq"), "ws_ch_lp")
    e(f"cmp #>{FLT_BP12},b"); a.emit(J("eq"), "ws_ch_bp")
    ld(W_TMP1, "x0"); ld(W_FLT_KH, "y0"); e("mpy y0,x0,a", "asl a")
    ld(W_TMP0, "x0"); e("sub x0,a", "neg a"); ld(W_TMP2, "x0"); e("sub x0,a"); a.emit(J("al"), "ws_ch_w")
    L("ws_ch_bp")
    ld(W_TMP1, "a"); a.emit(J("al"), "ws_ch_w")
    L("ws_ch_lp")
    ld(W_TMP2, "a")
    L("ws_ch_w")
    e("asl a")
    L("ws_ch_end"); e("move a,y:(r0)+")
    a.emit(D.RTS)

    # ---- warps_mono_mix_xscr(): sums ((CAR_L+CAR_R)>>1) + ((MOD_L+MOD_R)>>1) -> X_VOC_SCR[0..31] ----
    L("warps_mono_mix_xscr")
    e(f"move #>${Y_CAR_L:x},r0", f"move #>${Y_CAR_R:x},r1", f"move #>${Y_MOD_L:x},r2", f"move #>${Y_MOD_R:x},r3")
    e(f"move #>${X_VOC_SCR:x},r4", "nop")
    a.emit(do_imm(BLK), "wmm_end")
    e("move y:(r0)+,a", "move y:(r1)+,x0", "add x0,a", "asr a")
    e("move y:(r2)+,b", "move y:(r3)+,x0", "add x0,b", "asr b")
    e("add b,a")
    L("wmm_end"); e("move a,x:(r4)+")
    a.emit(D.RTS)

    # ---- warps_bitcmp_sample(a = car Q20, b = mod Q20) -> a = Q20 ----
    L("warps_bitcmp_sample")
    st("a", W_TMP0)
    e("abs a", "abs b", "move b,x0", "move a,x1")
    e("eor x0,a")
    ld(W_TMP0, "b"); e("tst b"); a.emit(J("ge"), "wbc_xok")
    e("neg a")
    L("wbc_xok")
    st("a", W_TMP1)
    e("move x1,a"); ld(W_TMP2, "y0"); e("sub y0,a", "cmp x0,a"); a.emit(J("ge"), "wbc_cpos")
    e("neg b")
    L("wbc_cpos")
    ld(W_TMP1, "a"); e("sub b,a", "move a,x0"); ld(W_TIMB_EFF, "y0"); e("tfr b,a", "mac y0,x0,a")
    e("move a,x0", "move #>$600000,y0", "mpy y0,x0,a", "asl a")
    jsr_to("warps_tanh_q20")
    a.emit(D.RTS)

    # ---- warps_ladder_stereo(): True zero-delay 4-pole nonlinear TPT ZDF Ladder 24dB/oct ----
    L("warps_ladder_stereo")
    e(f"move #>${Y_SHP_L:x},r0", f"move #>${WX_LAD_L1:x},r2"); jsr_to("warps_lad_ch")
    e(f"move #>${Y_SHP_R:x},r0", f"move #>${WX_LAD_R1:x},r2", "nop")
    L("warps_lad_ch")
    a.emit(do_imm(BLK), "wl_ch_end")
    # ZDF state estimate S = (1 - G) * (((s1 * G + s2) * G + s3) * G + s4) Q20
    ld(W_FLT_A1, "y0")
    e("move x:(r2+0),x0", "move x:(r2+1),a", "mac y0,x0,a", "move a,x0")
    e("move x:(r2+2),a", "mac y0,x0,a", "move a,x0")
    e("move x:(r2+3),a", "mac y0,x0,a", "move a,x0")
    ld(W_FLT_KH, "y0"); e("mpy y0,x0,a")
    jsr_to("warps_tanh_q20")
    e("move a,x0"); ld(W_FLT_A2, "y0"); e("mpy y0,x0,a", "asl #3,a,a")
    # Passband bass compensation: (1 + 0.5*k) * in - k * S (y0 still holds W_FLT_A2)
    e("move y:(r0),x0", "mpy y0,x0,b", "asl #2,b,b", "add x0,b")
    e("sub a,b", "move b,x0"); ld(W_FLT_A3, "y0"); e("mpy y0,x0,a")
    jsr_to("warps_tanh_q20")
    ld(W_FLT_A1, "y0")
    for k in range(4):
        e(f"move x:(r2+{k}),b", "sub b,a", "move a,x0", "mpy y0,x0,a", "add b,a")
        e("move a,x1", "asl a", "sub b,a", f"move a,x:(r2+{k})", "move x1,a")
    L("wl_ch_end"); e("move a,y:(r0)+")
    a.emit(D.RTS)

    # ---- warps_hilb4(a = x, r1 = P:coeff[4], r2 = X:state[4*4], n2 = 4) -> a = y ----
    L("warps_hilb4")
    a.emit(do_imm(4), "wh4_end")
    e("move x:(r2+3),x0", "move a,y1", "add x0,a", "move a,x1", "move p:(r1)+,y0")
    e("move x:(r2+1),b", "mpy x1,y0,a", "sub b,a")
    e("move x:(r2+0),x0", "move x0,x:(r2+1)", "move y1,x:(r2+0)")
    e("move x:(r2+2),x0", "move x0,x:(r2+3)", "move a,x:(r2+2)")
    L("wh4_end"); e("move (r2)+n2")
    a.emit(D.RTS)

    # ---- warps_dop_interp(a = target, b = cur, r2 = wr, m3 = $1FF) -> a = interp, W_TMP0 = smoothed ----
    L("warps_dop_interp")
    e("sub b,a", "asr #7,a,a", "add b,a"); st("a", W_TMP0)
    e("tfr a,b", "and #>$007fff,b", "asl #8,b,b", "move b1,y1")
    e("asr #15,a,a", "add #>1,a", "neg a", "move a1,n3", "move r2,r3", "nop", "lua (r3+n3),r3", "nop")
    e("move y:(r3)-,x1", "nop", "move y:(r3),a", "sub x1,a", "move a,x0", "tfr x1,a", "mac x0,y1,a")
    a.emit(D.RTS)

    # ---- warps_dc_ch(r0 = Y_SHP_L/R, r2 = &WX_DC_XL/R) ----
    L("warps_dc_ch")
    e("move x:(r2+0),y1", "move x:(r2+1),x1", "move #>$7f6000,y0")
    a.emit(do_imm(BLK), "wdc_ch_end")
    e("move y:(r0),x0", "tfr x0,a", "sub y1,a", "move x0,y1", "mac x1,y0,a", "move a,x1")
    L("wdc_ch_end"); e("move a,y:(r0)+")
    e("move y1,x:(r2+0)", "move x1,x:(r2+1)")
    a.emit(D.RTS)

    # Olli Niemitalo 4+4 allpass coefficients in P-RAM (read via move p:(r1)+,y0)
    L("w_hilb_tbl")
    a.emit(list(HILB_Q23))

    # =======================================================================
    # Plaits / Braids Native Engines (ALGO 8..13) — Compact DO-looped Edition
    # Called per active voice from w_vloop with:
    #   r3 = voice ptr, W_INC0 = root inc (Q19), W_INC1 = ratio inc (Q19),
    #   WX_TMP4 = env-modulated timbre (Q23), W_GAIN_CUR/STEP = amp ramp
    # Writes: dry root -> Y_CAR_L/R, wet stereo -> Y_MOD_L/R (Q20 * gain)
    # =======================================================================
    L("w_pb_voice")
    ld(W_ALGO, "b")
    e(f"cmp #>{ALGO_SWARM},b");    a.emit(J("eq"), "w_pb_swarm")
    e(f"cmp #>{ALGO_SYNC},b");     a.emit(J("eq"), "w_pb_sync_j")
    e(f"cmp #>{ALGO_CHORD},b");    a.emit(J("eq"), "w_pb_chord_j")
    e(f"cmp #>{ALGO_HARMONIC},b"); a.emit(J("eq"), "w_pb_harm_j")
    e(f"cmp #>{ALGO_CZPD},b");     a.emit(J("eq"), "w_pb_czpd_j")
    a.emit(J("al"), "w_pb_metal_j")
    L("w_pb_sync_j");  a.emit(J("al"), "w_pb_sync")
    L("w_pb_chord_j"); a.emit(J("al"), "w_pb_chord")
    L("w_pb_harm_j");  a.emit(J("al"), "w_pb_harm")
    L("w_pb_czpd_j");  a.emit(J("al"), "w_pb_czpd")
    L("w_pb_metal_j"); a.emit(J("al"), "w_pb_metal")

    # Shared helper: w_pb_io_init() -> sets r0=Y_CAR_L, r1=Y_CAR_R, r4=Y_MOD_L, r5=Y_MOD_R
    # Swaps buffers when External Audio targets Modulator (Ext->Mod) so Section 3 does not wipe synth audio.
    L("w_pb_io_init")
    ld(W_EXT_SRC, "a"); e("tst a"); a.emit(J("eq"), "wpbio_norm")
    ld(W_EXT_ROLE, "a"); e("tst a"); a.emit(J("ne"), "wpbio_norm")
    e(f"move #>${Y_MOD_L:x},r0", f"move #>${Y_MOD_R:x},r1", f"move #>${Y_CAR_L:x},r4", f"move #>${Y_CAR_R:x},r5")
    a.emit(D.RTS)
    L("wpbio_norm")
    e(f"move #>${Y_CAR_L:x},r0", f"move #>${Y_CAR_R:x},r1", f"move #>${Y_MOD_L:x},r4", f"move #>${Y_MOD_R:x},r5")
    a.emit(D.RTS)

    # Shared helper: w_pb_lcg() -> advances voice LCG, returns b1 = random 24-bit
    L("w_pb_lcg")
    e(f"move x:(r3+{WV_NOISE}),a", "tst a"); a.emit(J("ne"), "wpbl_ok")
    e("move #>$2468AD,a", "move r3,x0", "add x0,a")
    L("wpbl_ok")
    e("move a,x0", f"move #>${LCG_K:x},y0", f"move #>${LCG_C:x},x1")
    e("mpy y0,x0,a", "asr a", "move a0,b", "add x1,b", f"move b1,x:(r3+{WV_NOISE})")
    a.emit(D.RTS)

    # Shared helper: w_pb_sum_acc(X_VOC_SCR+4=sumA, X_VOC_SCR+5=sumB, X_VOC_SCR+6=dry) -> falls into w_pb_acc_st
    L("w_pb_sum_acc")
    e(f"move x:>${X_VOC_SCR+6:x},x1", f"move x:>${X_VOC_SCR+4:x},a", "add x1,a")
    e(f"move x:>${X_VOC_SCR+5:x},b", "add x1,b")
    # fall straight through into w_pb_acc_st!

    # Shared helper: w_pb_acc_st(a=L_Q20, b=R_Q20, x1=dry_Q20) -> steps gain ramp, adds to CAR/MOD + sub/noise
    L("w_pb_acc_st")
    st("a", W_TMP1); st("b", W_TMP2); st("x1", W_VCAR_S)
    ld(W_GAIN_CUR, "a"); ld(W_GAIN_STEP, "x0"); e("add x0,a"); st("a", W_GAIN_CUR)
    e("move a,x0"); ld(W_POLY_NRM_S, "y0"); e("mpy y0,x0,a", "move a,y1")
    ld(W_SUB_NOISE, "b"); e("tst b"); a.emit(J("eq"), "wpba_go")
    a.emit(J("lt"), "wpba_sub")
    jsr_to("w_pb_lcg")
    e("move b1,a", "asr #3,a,a", "move a,x0"); ld(W_SUB_NOISE, "y0")
    e("mpy y0,x0,a", "move a,x0"); a.emit(J("al"), "wpba_addsn")
    L("wpba_sub")
    e("neg b"); st("b", W_TMP0)
    ld(W_INC0, "a"); e("asr a", "move a,x0", f"move x:(r3+{WV_PH_SUB}),a", "add x0,a", f"move a1,x:(r3+{WV_PH_SUB})")
    jsr_to("warps_sine_q20")
    e("move a,x0"); ld(W_TMP0, "y0"); e("mpy y0,x0,a", "move a,x0")
    L("wpba_addsn")
    ld(W_TMP1, "a"); e("add x0,a"); st("a", W_TMP1)
    ld(W_TMP2, "a"); e("add x0,a"); st("a", W_TMP2)
    L("wpba_go")
    ld(W_VCAR_S, "x0"); e("mpy x0,y1,b")
    e("move y:(r0),a", "add b,a", "move a,y:(r0)+")
    e("move y:(r1),a", "add b,a", "move a,y:(r1)+")
    ld(W_TMP1, "x0"); e("mpy x0,y1,b", "move y:(r4),a", "add b,a", "move a,y:(r4)+")
    ld(W_TMP2, "x0"); e("mpy x0,y1,b", "move y:(r5),a", "add b,a", "move a,y:(r5)+")
    a.emit(D.RTS)

    # Shared helper: w_pb_saw_tri(a1=phase, W_SHAPE1=blend) -> a = Q20 saw..tri morph
    L("w_pb_saw_tri")
    e("move a1,x1", "bchg #23,x1", "move x1,a", "asr #3,a,a", "move a,x0")
    e("move x1,a", "abs a", "sub #>$400000,a", "asl a", "asr #3,a,a")
    ld(W_SHAPE1, "y0"); e("sub x0,a", "move a,x1", "tfr x0,a", "mac x1,y0,a")
    a.emit(D.RTS)

    # ---- ALGO 8: P: SWARM (7-osc stereo detuned SuperSaw, algebraically factored) ----
    L("w_pb_swarm")
    ld(W_VTMB_S, "y0"); e("move y0,x0", "mpy y0,x0,a", "move a,x0", "move #>$070000,y0", "mpy y0,x0,a", "add #>$004000,a")
    e("move a,y0"); ld(W_INC0, "x0"); e("mpy y0,x0,a")                          # d (Q19)
    e("move a,x0", "tfr a,b", "asr #2,a,a", "move a,y1")
    e("add x0,b", "add y1,b", "move b,x1")                                      # 2.25*d
    e("tfr x0,b", "asl #2,b,b", "sub y1,b", "move b,y0")                        # 3.75*d
    e(f"move #>${X_VOC_SCR:x},r2", "nop")
    ld(W_INC0, "a"); e("add x0,a", "move a,x:(r2)+", "sub x0,a", "sub x0,a", "move a,x:(r2)+")
    ld(W_INC0, "a"); e("add x1,a", "move a,x:(r2)+", "sub x1,a", "sub x1,a", "move a,x:(r2)+")
    ld(W_INC0, "a"); e("add y0,a", "move a,x:(r2)+", "sub y0,a", "sub y0,a", "move a,x:(r2)+")
    # Precompute mix_saw = OSC2_MIX*(1-SHAPE1)>>2 (SCR+12) and mix_tri = OSC2_MIX*SHAPE1>>2 (SCR+13)
    ld(W_OSC2_MIX, "y0"); ld(W_SHAPE1, "x0")
    e("mpy y0,x0,a", "asr #2,a,a"); st("a", X_VOC_SCR + 13)
    e("move #>$7fffff,a", "sub x0,a", "move a,x0", "mpy y0,x0,a", "asr #2,a,a"); st("a", X_VOC_SCR + 12)
    jsr_to("w_pb_io_init")
    r6_live[0] = False
    a.emit(do_imm(BLK), "w_sw_end")
    e(f"move x:(r3+{WV_PH0}),a"); ld(W_INC0, "x0"); e("add x0,a", f"move a1,x:(r3+{WV_PH0})")
    jsr_to("w_pb_saw_tri")
    e("move a,x0", "move #>$480000,y0", "mpy y0,x0,a")
    st("a", X_VOC_SCR + 6)                                                      # dry center
    e(f"move #>${X_VOC_SCR+8:x},r6", "clr a", f"move #>${X_VOC_SCR:x},r2")
    e("move a,x:(r6+0)", "move a,x:(r6+1)", "move a,x:(r6+2)", "move a,x:(r6+3)")
    e(f"move #>{WV_PH2},n3", "nop", "lua (r3+n3),r3")
    a.emit(do_imm(3), "w_swi_end")
    # Osc A -> sumSawA (r6+0), sumTriA (r6+1)
    e("move x:(r3),a", "move x:(r2)+,x0", "add x0,a", "move a1,x:(r3)+")
    e("move a1,x1", "bchg #23,x1", "move x1,a", "asr #3,a,a")
    e("move x:(r6+0),b", "add a,b", "move b,x:(r6+0)")
    e("abs a", "sub #>$080000,a", "asl a")
    e("move x:(r6+1),b", "add a,b", "move b,x:(r6+1)")
    # Osc B -> sumSawB (r6+2), sumTriB (r6+3)
    e("move x:(r3),a", "move x:(r2)+,x0", "add x0,a", "move a1,x:(r3)+")
    e("move a1,x1", "bchg #23,x1", "move x1,a", "asr #3,a,a")
    e("move x:(r6+2),b", "add a,b", "move b,x:(r6+2)")
    e("abs a", "sub #>$080000,a", "asl a")
    L("w_swi_end"); e("move x:(r6+3),b", "add a,b", "move b,x:(r6+3)")
    e(f"move #>${(-(WV_PH2 + 6)) & 0xFFFFFF:x},n3", "nop", "lua (r3+n3),r3")
    # Factorized channel combine: sumA = sawA*mix_saw + triA*mix_tri
    e("move x:(r6+4),y0", "move x:(r6+5),y1")
    e("move x:(r6+0),x0", "mpy y0,x0,a", "move x:(r6+1),x0", "mac x0,y1,a"); st("a", X_VOC_SCR + 4)
    e("move x:(r6+2),x0", "mpy y0,x0,a", "move x:(r6+3),x0", "mac x0,y1,a"); st("a", X_VOC_SCR + 5)
    e(f"move #>${W_DOP_POS:x},r6")
    jsr_to("w_pb_sum_acc")
    e("nop", "nop")
    L("w_sw_end"); e("nop")
    r6_live[0] = True
    a.emit(J("al"), "w_v_skip")

    # ---- ALGO 9: B: HARD SYNC (Master/Slave stereo synced VA) ----
    L("w_pb_sync")
    ld(W_VTMB_S, "y0"); e("move #>$700000,x0", "mpy y0,x0,a", "add #>$100000,a")
    e("move a,y0"); ld(W_INC0, "x0"); e("mpy y0,x0,a", "asl #3,a,a")
    e("move #>$780000,x0", "cmp x0,a", "tgt x0,a"); st("a", X_VOC_SCR + 0)
    ld(W_FB_WIDTH, "y0"); e("move #>$030000,x0", "mpy y0,x0,b", "move b,y0")
    e("move a,x0", "mpy y0,x0,b", "add a,b"); st("b", X_VOC_SCR + 1)
    jsr_to("w_pb_io_init")
    e(f"move #>${X_VOC_SCR:x},r2")
    a.emit(do_imm(BLK), "w_sy_end")
    e(f"move x:(r3+{WV_PH0}),a"); e("clr b", "move a1,b1")
    ld(W_INC0, "x0"); e("add x0,a", f"move a1,x:(r3+{WV_PH0})")
    e("move a1,x1", "bchg #23,x1", "move x1,a", "asr #3,a,a", "move a,x:(r2+2)")
    e("clr a", f"move x:(r3+{WV_PH0}),a1", "cmp b,a")
    a.emit(J("ge"), "w_sy_nw")
    e("clr a", f"move a,x:(r3+{WV_PH1})", f"move a,x:(r3+{WV_PH2})"); a.emit(J("al"), "w_sy_st")
    L("w_sy_nw")
    e(f"move x:(r3+{WV_PH1}),a", "move x:(r2+0),x0", "add x0,a", f"move a1,x:(r3+{WV_PH1})")
    e(f"move x:(r3+{WV_PH2}),a", "move x:(r2+1),x0", "add x0,a", f"move a1,x:(r3+{WV_PH2})")
    L("w_sy_st")
    e(f"move x:(r3+{WV_PH1}),a"); jsr_to("w_pb_saw_tri"); e("move a,x:(r2+3)")
    e(f"move x:(r3+{WV_PH2}),a"); jsr_to("w_pb_saw_tri"); e("move a,x:(r2+4)")
    e("move x:(r2+2),x0"); ld(W_OSC2_MIX, "y0"); e("mpy y0,x0,b")
    e("move x:(r2+3),a", "asr a", "add b,a", "move a,x:(r2+3)")
    e("move x:(r2+4),a", "asr a", "add b,a", "move a,b")
    e("move x:(r2+3),a", "move x:(r2+2),x1")
    jsr_to("w_pb_acc_st")
    e("nop", "nop")
    L("w_sy_end"); e("nop")
    a.emit(J("al"), "w_v_skip")

    # ---- ALGO 10: P: CHORD (4-note chord osc, 11 voicings, algebraically factored) ----
    L("w_pb_chord")
    ld(W_SHAPE1, "y0"); e("move #>11,x0", "mpy y0,x0,a", "move #>10,x0", "cmp x0,a", "tgt x0,a")
    e("move a1,b", "asl b", "add b,a", "move a1,n6")
    r6_live[0] = False
    a.emit(lambda t: D.move_imm_r(6, t), "w_chord_tbl")
    e(f"move #>${X_VOC_SCR:x},r2", "nop", "lua (r6+n6),r6", "nop")
    ld(W_INC0, "y0")
    a.emit(do_imm(3), "w_chi_end")
    e("move p:(r6)+,x0", "mpy y0,x0,a", "asl #4,a,a", "move #>$700000,x0", "cmp x0,a", "tgt x0,a", "move a,x:(r2)+")
    L("w_chi_end"); e("nop")
    e(f"move #>${W_DOP_POS:x},r6")
    r6_live[0] = True
    # Precompute factored sin/saw weights for root & chord notes once per block
    ld(W_VTMB_S, "x0"); st("x0", X_VOC_SCR + 9)
    e("move #>$7fffff,a", "sub x0,a", "move a,x1"); st("x1", X_VOC_SCR + 8)
    ld(W_OSC2_MIX, "y0")
    e("mpy x1,y0,a"); st("a", X_VOC_SCR + 10)                                  # w_sin_ch
    e("mpy y0,x0,a"); st("a", X_VOC_SCR + 11)                                  # w_saw_ch
    jsr_to("w_pb_io_init")
    e(f"move #>${X_VOC_SCR:x},r2")
    a.emit(do_imm(BLK), "w_pb_ch_end")
    # Root PH0 -> dry = sin*w_sin_root + saw*w_saw_root
    e(f"move x:(r3+{WV_PH0}),a"); ld(W_INC0, "x0"); e("add x0,a", f"move a1,x:(r3+{WV_PH0})")
    e("move a1,y1"); jsr_to("warps_sine_q20")
    e("move a,x0", "move x:(r2+8),y0", "mpy y0,x0,b")
    e("bchg #23,y1", "move y1,a", "asr #3,a,a", "move a,x0", "move x:(r2+9),y0", "mac y0,x0,b")
    e("move b,x:(r2+6)")
    # Note 0 (PH2) -> A
    e(f"move x:(r3+{WV_PH2}),a", "move x:(r2+0),x0", "add x0,a", f"move a1,x:(r3+{WV_PH2})")
    e("move a1,y1"); jsr_to("warps_sine_q20"); e("move a,x:(r2+4)")
    e("bchg #23,y1", "move y1,a", "asr #3,a,a", "move a,x:(r2+12)")
    # Note 1 (PH3) -> B
    e(f"move x:(r3+{WV_PH3}),a", "move x:(r2+1),x0", "add x0,a", f"move a1,x:(r3+{WV_PH3})")
    e("move a1,y1"); jsr_to("warps_sine_q20"); e("move a,x:(r2+5)")
    e("bchg #23,y1", "move y1,a", "asr #3,a,a", "move a,x:(r2+13)")
    # Note 2 (PH4) -> split 50/50 into A & B for symmetric L/R chord balance
    e(f"move x:(r3+{WV_PH4}),a", "move x:(r2+2),x0", "add x0,a", f"move a1,x:(r3+{WV_PH4})")
    e("move a1,y1"); jsr_to("warps_sine_q20")
    e("asr a", "move x:(r2+4),b", "add a,b", "move b,x:(r2+4)", "move x:(r2+5),b", "add a,b", "move b,x:(r2+5)")
    e("bchg #23,y1", "move y1,a", "asr #4,a,a")
    e("move x:(r2+13),b", "add a,b", "move b,x:(r2+13)", "move x:(r2+12),b", "add a,b")
    # Factorized combine: sumA = sinA*w_sin_ch + sawA*w_saw_ch, sumB = sinB*w_sin_ch + sawB*w_saw_ch
    e("move x:(r2+10),y0", "move x:(r2+11),y1")
    e("move b,x0", "mpy x0,y1,a", "move x:(r2+4),x0", "mac y0,x0,a", "move a,x:(r2+4)")
    e("move x:(r2+5),x0", "mpy y0,x0,a", "move x:(r2+13),x0", "mac x0,y1,a", "move a,x:(r2+5)")
    jsr_to("w_pb_sum_acc")
    e("nop", "nop")
    L("w_pb_ch_end"); e("nop")
    a.emit(J("al"), "w_v_skip")

    # ---- ALGO 11: P: HARMONIC (6-harmonic additive organ, Chebyshev trig recurrence) ----
    L("w_pb_harm")
    ld(W_VTMB_S, "y0"); e("move #>$500000,x0", "mpy y0,x0,a", "move a,y0")
    e(f"move #>${X_VOC_SCR+8:x},r2", "clr a")                                   # r2 = weights[0..5]
    a.emit(do_imm(6), "w_hmw_end")
    st("a", W_TMP0)                                                             # k << 20
    e("sub y0,a", "abs a", "asl a", "move #>$7fffff,b", "sub a,b", "sub a,b", "clr a", "cmp a,b", "tlt a,b")
    e("move r2,a", "btst #0,a1"); a.emit(J("cs"), "whmw_e")
    e("move b,x0", "move #>$7fffff,a"); ld(W_SHAPE1, "y1"); e("sub y1,a", "asr a", "add #>$400000,a", "move a,y1", "mpy x0,y1,b")
    a.emit(J("al"), "whmw_s")
    L("whmw_e")
    e("move b,x0"); ld(W_SHAPE1, "y1"); e("mpy x0,y1,b")
    L("whmw_s")
    e("move b,x0"); ld(W_OSC2_MIX, "y1"); e("mpy x0,y1,a", "asr a", "move a,x:(r2)+")
    ld(W_TMP0, "a"); e("add #>$100000,a")
    L("w_hmw_end"); e("nop")
    # Ensure fundamental weight[0] always has a clean base floor ($280000) even at osc2_mix=0 or high timbre
    e(f"move x:>${X_VOC_SCR+8:x},a", "move #>$280000,x0", "cmp x0,a", "tlt x0,a", f"move a,x:>${X_VOC_SCR+8:x}")

    jsr_to("w_pb_io_init")
    r6_live[0] = False
    a.emit(do_imm(BLK), "w_hm_end")
    e(f"move x:(r3+{WV_PH0}),a"); ld(W_INC0, "x0"); e("add x0,a", f"move a1,x:(r3+{WV_PH0})")
    e("move a1,y1"); jsr_to("warps_sine_q20"); st("a", X_VOC_SCR + 1)            # s1 = sin(ph) Q20
    e("move y1,a", "add #>$400000,a"); jsr_to("warps_sine_q20")
    e("asl #3,a,a", "move a,y1")                                                # y1 = cos(ph) Q23
    e(f"move #>${X_VOC_SCR:x},r6", f"move #>${X_VOC_SCR+8:x},r2", "clr a")
    e("move a,x:(r6+0)", "move a,x:(r6+5)")
    # Precompute dry root = s1 * w0 (X_VOC_SCR+6); seed sumA = -dry to cancel k=0 double-add in loop
    e("move x:(r6+1),x0", "move x:(r2),y0", "mpy y0,x0,a", "move a,x:(r6+6)", "neg a", "move a,x:(r6+4)")
    a.emit(do_imm(3), "w_hmi_end")
    # Odd harmonic s_odd = x:(r6+1) -> sumA (r6+4)
    e("move x:(r6+1),x0", "move x:(r2)+,y0", "mpy y0,x0,a", "move x:(r6+4),b", "add a,b", "move b,x:(r6+4)")
    # s_even = 2 * cos(ph) * s_odd - s_prev
    e("move x:(r6+0),b", "mpy x0,y1,a", "asl a", "sub b,a", "move a,x:(r6+0)")
    # Even harmonic s_even -> sumB (r6+5)
    e("move a,x0", "move x:(r2)+,y0", "mpy y0,x0,a", "move x:(r6+5),b", "add a,b", "move b,x:(r6+5)")
    # s_next = 2 * cos(ph) * s_even - s_odd
    e("move x:(r6+1),b", "mpy x0,y1,a", "asl a", "sub b,a")
    L("w_hmi_end"); e("move a,x:(r6+1)")
    e(f"move #>${W_DOP_POS:x},r6")
    jsr_to("w_pb_sum_acc")
    e("nop", "nop")
    L("w_hm_end"); e("nop")
    r6_live[0] = True
    a.emit(J("al"), "w_v_skip")

    # ---- ALGO 12: B: CZ / PHASE DISTORTION (dual CZ osc + resonant window) ----
    L("w_pb_czpd")
    ld(W_VTMB_S, "y0"); e("move #>$399999,x0", "mpy y0,x0,a", "move #>$400000,b", "sub a,b")
    e("move #>$066666,x0", "cmp x0,b", "tlt x0,b"); st("b", X_VOC_SCR + 0)
    e("move b1,y0", "clr a", "move #>$040000,a1")
    e("andi #$fe,ccr", "rep #24", "div y0,a", "move a0,b", "move #>$7e0000,x0", "cmp x0,b", "tgt x0,b")
    st("b", X_VOC_SCR + 1)
    e("move #>$7fffff,a"); ld(X_VOC_SCR + 0, "x0"); e("sub x0,a", "move a1,y0", "clr a", "move #>$040000,a1")
    e("andi #$fe,ccr", "rep #24", "div y0,a", "move a0,b"); st("b", X_VOC_SCR + 2)
    jsr_to("w_pb_io_init")
    e(f"move #>${X_VOC_SCR:x},r2")
    ld(W_FB_WIDTH, "y0"); ld(W_OSC2_MIX, "x0"); e("mpy y0,x0,a", "asr a", "move a,x:(r2+4)")
    a.emit(do_imm(BLK), "w_cz_end")
    e(f"move x:(r3+{WV_PH0}),a"); ld(W_INC0, "x0"); e("add x0,a", f"move a1,x:(r3+{WV_PH0})")
    e("lsr a"); jsr_to("w_pb_cz_eval"); e("move a,x:(r2+3)")
    e(f"move x:(r3+{WV_PH1}),a"); ld(W_INC1, "x0"); e("add x0,a", f"move a1,x:(r3+{WV_PH1})")
    e("lsr a"); jsr_to("w_pb_cz_eval"); e("move a,x0")
    ld(W_OSC2_MIX, "y0"); e("mpy y0,x0,a", "asr a", "move a,x0")
    e("move x:(r2+3),x1", "tfr x1,a", "asr a", "tfr a,b", "add x0,b")
    e("sub x0,a", "move a,x0", "move x:(r2+4),y0", "mpy y0,x0,a", "move a,x0")
    e("tfr b,a", "add x0,a", "sub x0,b")
    jsr_to("w_pb_acc_st")
    e("nop", "nop")
    L("w_cz_end"); e("nop")
    a.emit(J("al"), "w_v_skip")

    L("w_pb_cz_eval")
    e("move a1,x1", "clr a", "move x1,a1")
    e("move x:(r2+0),b", "cmp b,a"); a.emit(J("ge"), "wcz_hi")
    e("move a,x0", "move x:(r2+1),y0", "mpy y0,x0,a", "asl #5,a,a"); a.emit(J("al"), "wcz_wf")
    L("wcz_hi")
    e("sub b,a", "move a,x0", "move x:(r2+2),y0", "mpy y0,x0,a", "asl #5,a,a", "bchg #23,a1")
    L("wcz_wf")
    st("a1", W_TMP0); st("x1", W_TMP1); e("sub #>$400000,a"); jsr_to("warps_sine_q20"); e("move a,y1")
    ld(W_TMP0, "a"); e("asl a"); jsr_to("warps_sine_q20")
    ld(W_TMP1, "x1"); e("move #>$7fffff,b", "sub x1,b", "move b,y0", "move a,x0", "mpy y0,x0,a")
    e("tfr y1,b"); ld(W_SHAPE1, "y0"); e("sub b,a", "move a,x0", "tfr b,a", "mac y0,x0,a")
    a.emit(D.RTS)

    # ---- ALGO 13: P: METALLIC (4 inharmonic partials + filtered grains, unrolled) ----
    L("w_pb_metal")
    ld(W_VTMB_S, "a"); e("asr #4,a,a", "add #>$100000,a", "move a,y0")
    ld(W_INC0, "y1")
    r6_live[0] = False
    a.emit(lambda t: D.move_imm_r(6, t), "w_metal_tbl")
    e(f"move #>${X_VOC_SCR:x},r2", "nop")
    a.emit(do_imm(3), "w_mti_end")
    e("move p:(r6)+,x0", "mpy y0,x0,a", "asl #3,a,a", "move a,x0", "mpy x0,y1,a", "asl #4,a,a")
    e("move #>$700000,x1", "cmp x1,a", "tgt x1,a", "move a,x:(r2)+")
    L("w_mti_end"); e("nop")
    e(f"move #>${W_DOP_POS:x},r6")
    r6_live[0] = True
    jsr_to("w_pb_io_init")
    e(f"move #>${X_VOC_SCR:x},r2")
    a.emit(do_imm(BLK), "w_mt_end")
    # Root PH0 -> dry only (w_pb_sum_acc adds dry once to both L & R)
    e(f"move x:(r3+{WV_PH0}),a"); ld(W_INC0, "x0"); e("add x0,a", f"move a1,x:(r3+{WV_PH0})")
    jsr_to("warps_sine_q20"); e("asr #2,a,a", "move a,x:(r2+6)")
    # Partial 1 (PH2) -> split 50/50 into sumA & sumB (symmetric 1.5 partials/ch before cross-ring)
    e(f"move x:(r3+{WV_PH2}),a", "move x:(r2+0),x0", "add x0,a", f"move a1,x:(r3+{WV_PH2})")
    jsr_to("warps_sine_q20"); e("asr #3,a,a", "move a,x:(r2+4)", "move a,x:(r2+5)")
    # Partial 2 (PH3) -> sumA
    e(f"move x:(r3+{WV_PH3}),a", "move x:(r2+1),x0", "add x0,a", f"move a1,x:(r3+{WV_PH3})")
    jsr_to("warps_sine_q20"); e("asr #2,a,a", "move x:(r2+4),b", "add a,b", "move b,x:(r2+4)")
    # Partial 3 (PH4) -> sumB
    e(f"move x:(r3+{WV_PH4}),a", "move x:(r2+2),x0", "add x0,a", f"move a1,x:(r3+{WV_PH4})")
    jsr_to("warps_sine_q20"); e("asr #2,a,a", "move x:(r2+5),b", "add a,b", "move b,x:(r2+5)")
    # Cross-ring modulation between sumA & sumB
    e("move x:(r2+4),x0", "move x:(r2+5),y0", "mpy y0,x0,a", "asl #3,a,a", "move a,x0")
    ld(W_OSC2_MIX, "y0"); e("mpy y0,x0,a", "move a,x0")
    e("move x:(r2+4),b", "add x0,b", "move b,x:(r2+4)")
    e("move x:(r2+5),b", "sub x0,b", "move b,x:(r2+5)")
    # Inline LCG step for filtered sparse grain bursts
    e(f"move x:(r3+{WV_NOISE}),a", "tst a"); a.emit(J("ne"), "wmt_lcg_ok")
    e("move #>$2468AD,a", "move r3,x0", "add x0,a")
    L("wmt_lcg_ok")
    e("move a,x0", f"move #>${LCG_K:x},y0", f"move #>${LCG_C:x},x1")
    e("mpy y0,x0,a", "asr a", "move a0,b", "add x1,b", f"move b1,x:(r3+{WV_NOISE})")
    e("move b1,a", "and #>$070000,a", "tst a"); a.emit(J("eq"), "wmt_hit")
    e("clr a"); a.emit(J("al"), "wmt_lpf")
    L("wmt_hit"); e("move b1,a", "asr #3,a,a")
    L("wmt_lpf")
    e(f"move x:(r3+{WV_PB_ST0}),b", "sub b,a", "move a,x0", "move #>$280000,y0", "mac y0,x0,b",
      f"move b,x:(r3+{WV_PB_ST0})")
    e("move b,x0"); ld(W_SHAPE1, "y0"); e("mpy y0,x0,a", "move a,x0")
    e("move x:(r2+4),b", "add x0,b", "move b,x:(r2+4)")
    e("move x:(r2+5),b", "add x0,b", "move b,x:(r2+5)")
    jsr_to("w_pb_sum_acc")
    e("nop", "nop")
    L("w_mt_end"); e("nop")
    a.emit(J("al"), "w_v_skip")

    # 11-chord x 3-interval Q19 ratio table + 3 metallic ratios in P-RAM
    L("w_chord_tbl")
    a.emit(list(CHORD_RATIOS_Q19))
    L("w_metal_tbl")
    a.emit([0x0BC28F, 0x10B851, 0x147AE1])


def code(base: int) -> tuple[list[int], dict[str, int]]:
    """Assemble Warps Parasites native DSP56300 engine starting at P:`base`."""
    a = D.Asm(base)
    _build(a)
    return a.assemble()


if __name__ == "__main__":
    w, l = code(0x2A5E)
    print(f"warps_dsp: {len(w)} words @ P:$2a5e..P:${0x2a5e + len(w) - 1:04x}")
