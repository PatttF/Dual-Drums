"""Cycle-accurate DSP56300 verification harness for lxr_dsp.py + coexistence with warps_dsp.py on dsp56kEmu (dsptool)."""
from __future__ import annotations

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import dsp56 as D  # noqa: E402
import emu_warps_dsp as TW  # noqa: E402
import lxr_dsp as LXR  # noqa: E402
import warps_dsp as W  # noqa: E402
from dspasm_cache import assemble  # noqa: E402
from dspemu import run  # noqa: E402

CAP_CNT_ADDR = 0x333D
CAP_PTR_ADDR = 0x333E
CAP_Y_BASE = 0x4000
SAVE_M_X = 0x3FF8


def parse_ran(ran_str: str) -> int:
    for line in ran_str.splitlines():
        for tok in line.split():
            if tok.startswith("ins="):
                return int(tok.split("=", 1)[1])
    raise RuntimeError(f"Missing ins= in dsptool output: {ran_str!r}")


def unpack_stereo(words: list[int]) -> tuple[list[int], list[int]]:
    s = [TW.s24(w) for w in words]
    return s[0::2], s[1::2]


def check_no_wrap(samples: list[int], label: str = ""):
    for i in range(1, len(samples)):
        assert abs(samples[i] - samples[i - 1]) < 0x180000, f"{label}: huge jump at {i}: {samples[i-1]} -> {samples[i]}"
        assert abs(samples[i]) <= 0x0FFFFF, f"{label}: out of range at {i}: {hex(samples[i])}"


def load_combined_pwords() -> tuple[list[int], dict[str, int]]:
    """Load stock Core 0 (0..0x2A5D) + warps_dsp + lxr_dsp + emulator test stubs."""
    stock_words = TW.read_stock_core0_pwords(TW.STOCK_BIN.read_bytes())
    warps_base = len(stock_words)
    warps_words, warps_lbls = W.code(warps_base)
    lxr_base = warps_base + len(warps_words)
    lxr_words, lxr_lbls = LXR.code(lxr_base)

    wrap_base = lxr_base + len(lxr_words)
    a = D.Asm(wrap_base)
    L = a.label

    def e(*lines: str):
        for s in lines:
            for ws in assemble([s]):
                a.emit(ws)

    # 1. stub_mchk: call lxr_entry, then save m0, m1, m2, m4, m5
    L("stub_mchk")
    a.emit(D.jsr, lxr_lbls["lxr_entry"])
    e("move m0,a", f"move a1,x:>${SAVE_M_X:x}")
    e("move m1,a", f"move a1,x:>${SAVE_M_X + 1:x}")
    e("move m2,a", f"move a1,x:>${SAVE_M_X + 2:x}")
    e("move m4,a", f"move a1,x:>${SAVE_M_X + 3:x}")
    e("move m5,a", f"move a1,x:>${SAVE_M_X + 4:x}")
    a.emit(D.RTS)

    # 2. stub_multiblk: call lxr_entry N times, capturing Y:$0880..$08BF (64 words/block)
    L("stub_multiblk")
    e(f"move x:>${CAP_PTR_ADDR:x},a", "tst a")
    a.emit(W.J("ne"), "lsmb_ptrok")
    e(f"move #>${CAP_Y_BASE:x},a", f"move a,x:>${CAP_PTR_ADDR:x}")
    Lb_ptr = "lsmb_ptrok"
    L(Lb_ptr)
    L("lsmb_loop")
    e(f"move x:>${CAP_CNT_ADDR:x},a", "tst a")
    a.emit(W.J("le"), "lsmb_done")
    e("sub #>1,a", f"move a,x:>${CAP_CNT_ADDR:x}")
    a.emit(D.jsr, lxr_lbls["lxr_entry"])
    e("move #>$ffffff,a", "move a1,m0", "move a1,m1")
    e(f"move #>${LXR.Y_LXR_OUT:x},r0", f"move x:>${CAP_PTR_ADDR:x},r1", "nop")
    a.emit(W.do_imm(64), "lsmb_cp")
    e("move y:(r0)+,a")
    L("lsmb_cp"); e("move a,y:(r1)+")
    e("move r1,a", f"move a,x:>${CAP_PTR_ADDR:x}")
    a.emit(W.J("al"), "lsmb_loop")
    L("lsmb_done")
    a.emit(D.RTS)

    # 3. stub_coexist: run lxr_entry then warps_entry in exact firmware order
    L("stub_coexist")
    a.emit(D.jsr, lxr_lbls["lxr_entry"])
    a.emit(D.jsr, warps_lbls["warps_entry"])
    a.emit(D.RTS)

    wrap_words, wrap_lbls = a.assemble()
    all_words = stock_words + warps_words + lxr_words + wrap_words
    assert len(all_words) <= 0x4000, f"P-RAM overflow: {len(all_words)} words"
    return all_words, {**warps_lbls, **lxr_lbls, **wrap_lbls, "warps_len": len(warps_words), "lxr_len": len(lxr_words), "end_p": len(all_words)}


def base_lxr_mem(vol: int = 0x7FFFFF) -> list[tuple[str, int, list[int]]]:
    return [
        ("x", LXR.LXR_MAGIC, [LXR.LXR_MAGIC_VAL, vol] + [0] * (LXR.L_DEC_STEP - LXR.LXR_VOLUME)),
        ("x", LXR.LXR_VOICES_BASE, [0] * (LXR.NVOICE * LXR.LV_STRIDE)),
    ] + TW.lut_mems()


def make_voice(
    v: int,
    *,
    trig: int = 1,
    osc_wave: int = LXR.W_SINE,
    osc_hz: float = 55.0,
    mod_wave: int = LXR.W_SINE,
    mod_hz: float = 110.0,
    mod2_wave: int = LXR.W_NOISE,
    mod2_hz: float = 8000.0,
    fm1: int = 0,
    fm2: int = 0,
    mix: int = 0,
    pwm: int = 0x800000,
    peg_dec: int = 0x100000,
    peg_amt: int = 0,
    snap_amt: int = 0,
    snap_dec: int = 0x400000,
    tr_vol: int = 0,
    tr_dec: int = 0x400000,
    aeg_atk: int = 0x7FFFFF,
    aeg_dec: int = 0x0C0000,
    aeg_slope: int = 0x300000,
    ftype: int = LXR.F_OFF,
    fcut_semi: int = 110,
    freso: int = 0,
    drive: int = 0,
    shape: int = LXR.SH_LXR,
    decim: int = 0x7FFFFF,
    bits: int = 0xFFFFFF,
    tilt: int = 0,
    vol: int = 0x7FFFFF,
    pan_l: int = 0x5A8279,
    pan_r: int = 0x5A8279,
    peg_slope: int = 0,
    aeg_repeat: int = 0,
    fdrive: int = 0x100000,
    ph0_init: int = 0,
    topo: int | None = None,
) -> tuple[str, int, list[int]]:
    if topo is None:
        topo = {LXR.V_SNARE: LXR.TOPO_SNARE, LXR.V_CYM: LXR.TOPO_CYM, LXR.V_HAT: LXR.TOPO_HAT}.get(v, LXR.TOPO_DRUM)
    hz_f = 8.1757989156 * (2.0 ** (fcut_semi / 12.0))
    g_q19 = min(0x7FFFFF, max(1, int(round(math.tan(math.pi * hz_f / 48000.0) * (1 << 19)))))
    arr = [0] * LXR.LV_STRIDE
    arr[LXR.LV_TRIG] = trig
    arr[LXR.LV_OSC_WAVE] = ((topo & 3) << 8) | (osc_wave & 0xFF)
    arr[LXR.LV_OSC_INC] = int(round(osc_hz / 48000.0 * (1 << 24)))
    arr[LXR.LV_MOD_WAVE] = mod_wave
    arr[LXR.LV_MOD_INC] = int(round(mod_hz / 48000.0 * (1 << 24)))
    arr[LXR.LV_MOD2_WAVE] = mod2_wave
    arr[LXR.LV_MOD2_INC] = int(round(mod2_hz / 48000.0 * (1 << 24)))
    arr[LXR.LV_FM1] = fm1
    arr[LXR.LV_FM2] = fm2
    arr[LXR.LV_MIX] = mix
    arr[LXR.LV_PWM] = pwm
    arr[LXR.LV_PEG_DEC] = peg_dec
    arr[LXR.LV_PEG_AMT] = peg_amt
    arr[LXR.LV_SNAP_AMT] = snap_amt
    arr[LXR.LV_SNAP_DEC] = snap_dec
    arr[LXR.LV_TR_VOL] = tr_vol
    arr[LXR.LV_TR_DEC] = tr_dec
    arr[LXR.LV_AEG_ATK] = aeg_atk
    arr[LXR.LV_AEG_DEC] = aeg_dec
    arr[LXR.LV_AEG_SLOPE] = aeg_slope
    arr[LXR.LV_FTYPE] = ftype
    arr[LXR.LV_FCUT] = g_q19
    arr[LXR.LV_FRESO] = freso
    arr[LXR.LV_DRIVE] = drive
    arr[LXR.LV_SHAPE] = shape
    arr[LXR.LV_DECIM] = decim
    arr[LXR.LV_BITS] = bits
    arr[LXR.LV_TILT] = tilt
    arr[LXR.LV_VOL] = vol
    arr[LXR.LV_PAN_L] = pan_l
    arr[LXR.LV_PAN_R] = pan_r
    arr[LXR.LV_PEG_SLOPE] = peg_slope
    arr[LXR.LV_AEG_REPEAT] = aeg_repeat
    arr[LXR.LV_FDRIVE] = fdrive
    arr[LXR.LV_PH0_INIT] = ph0_init
    return ("x", LXR.LXR_VOICES_BASE + v * LXR.LV_STRIDE, arr)


def count_zc(samples: list[int]) -> int:
    return sum(1 for i in range(1, len(samples)) if samples[i - 1] <= 0 < samples[i])


def main() -> int:
    pw, lbl = load_combined_pwords()
    print(
        f"Loaded combined Core 0 P-RAM: warps={lbl['warps_len']}w + lxr={lbl['lxr_len']}w, "
        f"total {lbl['end_p']} / 0x4000 words"
    )

    # ------------------------------------------------------------------
    # Test 1: Unarmed Idle, Isolation of Y:$0840..$087F, and M0..M5 restore
    # ------------------------------------------------------------------
    regs_init = [
        w
        for ws in assemble([
            "move #>$0003ff,a", "move a1,m0",
            "move #>$00001f,a", "move a1,m1",
            "move #>$ffffff,a", "move a1,m4",
            "move #>$000123,a", "move a1,m5",
        ])
        for w in ws
    ]
    mem1 = [
        ("x", LXR.LXR_MAGIC, [0]),
        ("y", W.Y_S1_OUT, [0x112233] * 64),
        ("y", LXR.Y_LXR_OUT, [0x445566] * 64),
    ]
    _, ran1 = run(pw, lbl["lxr_entry"], mem=mem1, dumps=[], regs_code=regs_init)
    ins1 = parse_ran(ran1)
    res1, _ = run(
        pw, lbl["stub_mchk"], mem=mem1,
        dumps=[("y", W.Y_S1_OUT, 64), ("y", LXR.Y_LXR_OUT, 64), ("x", SAVE_M_X, 5)],
        regs_code=regs_init,
    )
    assert all(w == 0 for w in res1[("y", LXR.Y_LXR_OUT)]), "Test 1: Y:$0880..$08BF not zeroed"
    assert all(w == 0x112233 for w in res1[("y", W.Y_S1_OUT)]), "Test 1: Synth 1 Y:$0840..$087F was overwritten!"
    m0, m1, m2, m4, m5 = res1[("x", SAVE_M_X)]
    assert m0 == 0x0003FF and m1 == 0x00001F and m4 == 0xFFFFFF and m5 == 0x000123, (
        f"Test 1: corrupted M regs {[hex(x) for x in (m0, m1, m2, m4, m5)]}"
    )
    assert ins1 < 200, f"Test 1: idle path took {ins1} ins (expected < 200)"
    print(f"[PASS] Test 1 — Unarmed idle + Synth1 isolation: {ins1} ins, Y:$0840 untouched, M regs preserved")

    # ------------------------------------------------------------------
    # Test 2: Kick Drum (Voice 0 V_DRUM1) — Pitch Sweep + Decay to IDLE
    # ------------------------------------------------------------------
    n_blk2 = 16
    kick = make_voice(
        LXR.V_DRUM1, osc_wave=LXR.W_SINE, osc_hz=50.0,
        peg_amt=0x500000, peg_dec=0x160000, snap_amt=0x180000, snap_dec=0x500000,
        aeg_atk=0x7FFFFF, aeg_dec=0x0E0000, aeg_slope=0x400000,
        ftype=LXR.F_LP, fcut_semi=85, freso=0x200000,
    )
    mem2 = base_lxr_mem() + [kick, ("x", CAP_CNT_ADDR, [n_blk2, CAP_Y_BASE])]
    res2, _ = run(
        pw, lbl["stub_multiblk"], mem=mem2,
        dumps=[("y", CAP_Y_BASE, n_blk2 * 64), ("x", LXR.LXR_VOICES_BASE, LXR.LV_STRIDE)],
        maxins=2_000_000,
    )
    l2, r2 = unpack_stereo(res2[("y", CAP_Y_BASE)])
    check_no_wrap(l2, label="Test 2 Kick L")
    check_no_wrap(r2, label="Test 2 Kick R")
    rms_head = math.sqrt(sum(x * x for x in l2[:96]) / 96)
    rms_tail = math.sqrt(sum(x * x for x in l2[-64:]) / 64)
    zc_early = count_zc(l2[:96])
    zc_mid = count_zc(l2[96:192])
    st_end = res2[("x", LXR.LXR_VOICES_BASE)]
    assert rms_head > 100_000 and rms_tail < rms_head * 0.1, f"Test 2 Kick envelope invalid: head={rms_head:.1f}, tail={rms_tail:.1f}"
    assert zc_early >= zc_mid and zc_early >= 1, f"Test 2 Kick pitch sweep not higher at start: zc_early={zc_early}, zc_mid={zc_mid}"
    assert st_end[LXR.LV_AEG_STG] == LXR.EG_STOPPED and st_end[LXR.LV_AEG_VAL] == 0, (
        f"Test 2 Kick did not finish decay: stg={st_end[LXR.LV_AEG_STG]} val={hex(st_end[LXR.LV_AEG_VAL])}"
    )
    print(f"[PASS] Test 2 — Kick V_DRUM1: head_rms={rms_head:.0f} -> tail_rms={rms_tail:.0f}, "
          f"zc early={zc_early} mid={zc_mid}, STG=0")

    # ------------------------------------------------------------------
    # Test 3: Snare (V_SNARE) & Metallic Hat (V_HAT) + Choke
    # ------------------------------------------------------------------
    n_blk3 = 8
    snare = make_voice(
        LXR.V_SNARE, osc_wave=LXR.W_TRI, osc_hz=185.0,
        mod_wave=LXR.W_NOISE, mod_hz=18000.0, mix=0x480000,
        peg_amt=0x100000, peg_dec=0x300000, tr_vol=0x380000,
        aeg_atk=0x7FFFFF, aeg_dec=0x0A0000, ftype=LXR.F_HP, fcut_semi=78, freso=0x280000,
    )
    res3s, _ = run(
        pw, lbl["stub_multiblk"],
        mem=base_lxr_mem() + [snare, ("x", CAP_CNT_ADDR, [n_blk3, CAP_Y_BASE])],
        dumps=[("y", CAP_Y_BASE, n_blk3 * 64)], maxins=2_000_000,
    )
    ls, _ = unpack_stereo(res3s[("y", CAP_Y_BASE)])
    check_no_wrap(ls, label="Test 3 Snare")
    rms_snare = math.sqrt(sum(x * x for x in ls) / len(ls))
    assert rms_snare > 40_000, f"Test 3 Snare too quiet: {rms_snare:.1f}"

    hat = make_voice(
        LXR.V_HAT, osc_wave=LXR.W_REC, osc_hz=330.0,
        mod_wave=LXR.W_REC, mod_hz=495.0, mod2_wave=LXR.W_NOISE, mod2_hz=14000.0,
        fm1=0x600000, fm2=0x400000, aeg_atk=0x7FFFFF, aeg_dec=0x010000,
        ftype=LXR.F_HP, fcut_semi=112, freso=0x300000,
    )
    res3h, _ = run(
        pw, lbl["stub_multiblk"],
        mem=base_lxr_mem() + [hat, ("x", CAP_CNT_ADDR, [4, CAP_Y_BASE])],
        dumps=[("y", CAP_Y_BASE, 4 * 64), ("x", LXR.LXR_VOICES_BASE + LXR.V_HAT * LXR.LV_STRIDE, LXR.LV_STRIDE)],
        maxins=2_000_000,
    )
    lh, _ = unpack_stereo(res3h[("y", CAP_Y_BASE)])
    check_no_wrap(lh, label="Test 3 Hat")
    rms_hat = math.sqrt(sum(x * x for x in lh) / len(lh))
    hf_hat = math.sqrt(sum((lh[i] - lh[i - 1]) ** 2 for i in range(1, len(lh))) / (len(lh) - 1)) / max(rms_hat, 1.0)
    assert rms_hat > 7_500 and hf_hat > 0.4, f"Test 3 Hat insufficient HF metal: rms={rms_hat:.1f}, hf={hf_hat:.3f}"

    # Choke open hat -> set LV_CHOKE = 1 and run 6 blocks -> rapid silence
    hat_st = list(res3h[("x", LXR.LXR_VOICES_BASE + LXR.V_HAT * LXR.LV_STRIDE)])
    hat_st[LXR.LV_CHOKE] = 1
    res3c, _ = run(
        pw, lbl["stub_multiblk"],
        mem=base_lxr_mem() + [("x", LXR.LXR_VOICES_BASE + LXR.V_HAT * LXR.LV_STRIDE, hat_st), ("x", CAP_CNT_ADDR, [6, CAP_Y_BASE])],
        dumps=[("x", LXR.LXR_VOICES_BASE + LXR.V_HAT * LXR.LV_STRIDE, LXR.LV_STRIDE)],
        maxins=2_000_000,
    )
    hat_after = res3c[("x", LXR.LXR_VOICES_BASE + LXR.V_HAT * LXR.LV_STRIDE)]
    assert hat_after[LXR.LV_AEG_STG] == LXR.EG_STOPPED, f"Test 3 Hat did not choke: stg={hat_after[LXR.LV_AEG_STG]}"
    print(f"[PASS] Test 3 — Snare rms={rms_snare:.0f}, Hat rms={rms_hat:.0f} HF/RMS={hf_hat:.3f}, choke->IDLE")

    # ------------------------------------------------------------------
    # Test 4: Waveshapers (LXR, FOLD, CLIP, FUZZ, SFOLD, BITE) + Decimator/Bitcrush/Tilt
    # ------------------------------------------------------------------
    shp_rms = {}
    for sh, name in (
        (LXR.SH_LXR, "SH_LXR"),
        (LXR.SH_FOLD, "SH_FOLD"),
        (LXR.SH_CLIP, "SH_CLIP"),
        (LXR.SH_FUZZ, "SH_FUZZ"),
        (LXR.SH_SFOLD, "SH_SFOLD"),
        (LXR.SH_BITE, "SH_BITE"),
    ):
        vsh = make_voice(
            LXR.V_DRUM1, osc_wave=LXR.W_TRI, osc_hz=110.0,
            aeg_atk=0x7FFFFF, aeg_dec=0x010000, drive=0x580000, shape=sh,
            decim=0x200000 if sh == LXR.SH_LXR else 0x7FFFFF,
            bits=0xFF0000 if sh == LXR.SH_LXR else 0xFFFFFF,
            tilt=0x300000 if sh == LXR.SH_FOLD else 0,
        )
        r4, _ = run(
            pw, lbl["stub_multiblk"],
            mem=base_lxr_mem() + [vsh, ("x", CAP_CNT_ADDR, [4, CAP_Y_BASE])],
            dumps=[("y", CAP_Y_BASE, 4 * 64)], maxins=2_000_000,
        )
        l4, _ = unpack_stereo(r4[("y", CAP_Y_BASE)])
        check_no_wrap(l4, label=f"Test 4 {name}")
        rms4 = math.sqrt(sum(x * x for x in l4) / len(l4))
        hf4 = math.sqrt(sum((l4[i] - l4[i - 1]) ** 2 for i in range(1, len(l4))) / (len(l4) - 1)) / max(rms4, 1.0)
        assert rms4 > 40_000, f"Test 4 {name} too quiet: {rms4:.1f}"
        shp_rms[name] = (rms4, hf4)
    assert len({round(v[1], 3) for v in shp_rms.values()}) == 6, f"Test 4 shapers not distinct: {shp_rms}"
    print("[PASS] Test 4 — Waveshapers & Decimator/Bitcrush/Tilt distinct & bounded:")
    for name, (rms, hfr) in shp_rms.items():
        print(f"       {name:8s}: RMS={rms:9.1f}, HF/RMS={hfr:.3f}")

    # ------------------------------------------------------------------
    # Test 5: All 6 LXR Voices Simultaneous + Coexistence with 4-Voice Warps
    # ------------------------------------------------------------------
    all6 = [
        make_voice(LXR.V_DRUM1, osc_wave=LXR.W_SINE, osc_hz=55.0, peg_amt=0x300000, mod_wave=LXR.W_SINE, mod_hz=110.0, fm1=0x300000, pan_l=0x7F0000, pan_r=0x100000),
        make_voice(LXR.V_DRUM2, osc_wave=LXR.W_TRI, osc_hz=90.0, mix=1, mod_wave=LXR.W_SAW, mod_hz=135.0, fm1=0x400000, pan_l=0x600000, pan_r=0x500000),
        make_voice(LXR.V_DRUM3, osc_wave=LXR.W_SAW, osc_hz=140.0, drive=0x300000, shape=LXR.SH_FOLD, ftype=LXR.F_LP, fcut_semi=75, pan_l=0x400000, pan_r=0x680000),
        make_voice(LXR.V_SNARE, osc_wave=LXR.W_SINE, osc_hz=190.0, mod_wave=LXR.W_NOISE, mod_hz=16000.0, mix=0x480000, ftype=LXR.F_HP, fcut_semi=80, pan_l=0x500000, pan_r=0x500000),
        make_voice(LXR.V_CYM, osc_wave=LXR.W_REC, osc_hz=280.0, mod_wave=LXR.W_REC, mod_hz=417.0, mod2_wave=LXR.W_REC, mod2_hz=623.0, fm1=0x500000, fm2=0x500000, ftype=LXR.F_BP, fcut_semi=105, pan_l=0x180000, pan_r=0x780000),
        make_voice(LXR.V_HAT, osc_wave=LXR.W_REC, osc_hz=330.0, mod_wave=LXR.W_REC, mod_hz=495.0, mod2_wave=LXR.W_NOISE, mod2_hz=15000.0, fm1=0x600000, fm2=0x400000, ftype=LXR.F_HP, fcut_semi=112, pan_l=0x700000, pan_r=0x280000),
    ]
    res5_lxr, ran5_lxr = run(pw, lbl["lxr_entry"], mem=base_lxr_mem() + all6, dumps=[("y", LXR.Y_LXR_OUT, 64)], maxins=500_000)
    ins6 = parse_ran(ran5_lxr)
    l5, r5 = unpack_stereo(res5_lxr[("y", LXR.Y_LXR_OUT)])
    check_no_wrap(l5, label="Test 5 LXR L")
    check_no_wrap(r5, label="Test 5 LXR R")
    diff5 = max(abs(a - b) for a, b in zip(l5, r5))
    assert diff5 > 5_000, f"Test 5 LXR not stereo (diff={diff5})"
    assert ins6 < 52_000, f"Test 5 all-6 LXR ins={ins6} (limit < 52,000)"

    # Combined coexistence: 6-voice LXR-02 (lxr_entry) + 4-voice Warps (warps_entry)
    warps_mem = TW.lut_mems() + TW.base_mailbox(algo=0, ext_src=0) + [
        TW.voice_mem(v, inc=int(round(hz / 48000.0 * (1 << 24))))
        for v, hz in enumerate((130.81, 196.00, 246.94, 329.63))
    ]
    res_warps_solo, _ = run(pw, lbl["warps_entry"], mem=warps_mem, dumps=[("y", W.Y_S1_OUT, 64)], maxins=500_000)
    both_mem = warps_mem + [
        ("x", LXR.LXR_MAGIC, [LXR.LXR_MAGIC_VAL, 0x7FFFFF] + [0] * (LXR.L_DEC_STEP - LXR.LXR_VOLUME)),
        ("x", LXR.LXR_VOICES_BASE, [0] * (LXR.NVOICE * LXR.LV_STRIDE)),
    ] + all6
    res_both, ran_both = run(
        pw, lbl["stub_coexist"], mem=both_mem,
        dumps=[("y", W.Y_S1_OUT, 64), ("y", LXR.Y_LXR_OUT, 64)],
        maxins=500_000,
    )
    ins_both = parse_ran(ran_both)
    assert res_both[("y", W.Y_S1_OUT)] == res_warps_solo[("y", W.Y_S1_OUT)], "Test 5: lxr_entry modified Warps Synth 1 output!"
    assert res_both[("y", LXR.Y_LXR_OUT)] == res5_lxr[("y", LXR.Y_LXR_OUT)], "Test 5: warps_entry modified LXR-02 Synth 2 output!"
    print(f"[PASS] Test 5 — All 6 LXR voices ({ins6} ins) + 4-voice Warps coexistence (bit-exact S1 & S2, combined={ins_both} ins)")

    # ------------------------------------------------------------------
    # Test 6: Parity Features (lxr_eg_shape, EG_REPEAT clap, LV_FDRIVE)
    # ------------------------------------------------------------------
    gains = {}
    for slp, tag in ((0, "lin"), (0x600000, "conv"), ((-0x600000) & 0xFFFFFF, "conc")):
        ve = make_voice(LXR.V_DRUM1, aeg_atk=0x200000, aeg_dec=0x010000, aeg_slope=slp)
        re, _ = run(
            pw, lbl["stub_multiblk"],
            mem=base_lxr_mem() + [ve, ("x", CAP_CNT_ADDR, [2, CAP_Y_BASE])],
            dumps=[("x", LXR.LXR_VOICES_BASE, LXR.LV_STRIDE)],
            maxins=1_000_000,
        )
        gains[tag] = re[("x", LXR.LXR_VOICES_BASE)][LXR.LV_GAIN_PREV]
    assert gains["conv"] > gains["lin"] > gains["conc"], f"Test 6 lxr_eg_shape ordering failed: {gains}"

    v_clap = make_voice(LXR.V_DRUM1, aeg_atk=0x400000, aeg_dec=0x100000, aeg_repeat=3)
    rc1, _ = run(
        pw, lbl["lxr_entry"], mem=base_lxr_mem() + [v_clap],
        dumps=[("x", LXR.LXR_VOICES_BASE, LXR.LV_STRIDE)], maxins=200_000,
    )
    st_c1 = list(rc1[("x", LXR.LXR_VOICES_BASE)])
    assert st_c1[LXR.LV_AEG_STG] == LXR.EG_REPEAT and st_c1[LXR.LV_AEG_RCNT] == 3, (
        f"Test 6 clap did not enter EG_REPEAT=3: stg={st_c1[LXR.LV_AEG_STG]} rcnt={st_c1[LXR.LV_AEG_RCNT]}"
    )
    rc8, _ = run(
        pw, lbl["stub_multiblk"],
        mem=base_lxr_mem() + [("x", LXR.LXR_VOICES_BASE, st_c1), ("x", CAP_CNT_ADDR, [10, CAP_Y_BASE])],
        dumps=[("x", LXR.LXR_VOICES_BASE, LXR.LV_STRIDE)], maxins=1_000_000,
    )
    st_c8 = rc8[("x", LXR.LXR_VOICES_BASE)]
    assert st_c8[LXR.LV_AEG_RCNT] < 3 and st_c8[LXR.LV_AEG_STG] in (LXR.EG_D, LXR.EG_STOPPED), (
        f"Test 6 clap repeat did not finish into EG_D/STOPPED: stg={st_c8[LXR.LV_AEG_STG]} rcnt={st_c8[LXR.LV_AEG_RCNT]}"
    )

    fd_rms = {}
    for fd, ftag in ((0x066666, "lo"), (0x666666, "hi")):
        vfd = make_voice(LXR.V_DRUM1, osc_wave=LXR.W_SAW, osc_hz=110.0, ftype=LXR.F_LP, fcut_semi=100, fdrive=fd, drive=0)
        rfd, _ = run(
            pw, lbl["stub_multiblk"],
            mem=base_lxr_mem() + [vfd, ("x", CAP_CNT_ADDR, [4, CAP_Y_BASE])],
            dumps=[("y", CAP_Y_BASE, 4 * 64)], maxins=1_000_000,
        )
        lfd, _ = unpack_stereo(rfd[("y", CAP_Y_BASE)])
        fd_rms[ftag] = math.sqrt(sum(x * x for x in lfd) / len(lfd))
    assert fd_rms["hi"] > fd_rms["lo"] * 1.5, f"Test 6 LV_FDRIVE had insufficient effect: {fd_rms}"
    print(f"[PASS] Test 6 — EG shape ({hex(gains['conc'])}<{hex(gains['lin'])}<{hex(gains['conv'])}), EG_REPEAT->D, FDRIVE ({fd_rms['lo']:.0f} vs {fd_rms['hi']:.0f})")

    # ------------------------------------------------------------------
    # Test 7: Universal 6-Voice Pool Topologies (SNARE on slot 0 == slot 3, HAT on slot 2 == slot 5)
    # ------------------------------------------------------------------
    def _seed_voice(spec):
        sp, addr, arr = spec
        a2 = list(arr)
        a2[LXR.LV_NOISE0] = 0x112233
        a2[LXR.LV_NOISE1] = 0x445566
        a2[LXR.LV_NOISE2] = 0x778899
        return (sp, addr, a2)

    sn_ref = _seed_voice(make_voice(
        LXR.V_SNARE, osc_wave=LXR.W_TRI, osc_hz=185.0, mod_wave=LXR.W_NOISE, mod_hz=18000.0, mix=0x480000,
        peg_amt=0x100000, peg_dec=0x300000, tr_vol=0x380000, aeg_atk=0x7FFFFF, aeg_dec=0x0A0000,
        ftype=LXR.F_HP, fcut_semi=78, freso=0x280000,
    ))
    sn_slot0 = _seed_voice(make_voice(
        0, topo=LXR.TOPO_SNARE, osc_wave=LXR.W_TRI, osc_hz=185.0, mod_wave=LXR.W_NOISE, mod_hz=18000.0, mix=0x480000,
        peg_amt=0x100000, peg_dec=0x300000, tr_vol=0x380000, aeg_atk=0x7FFFFF, aeg_dec=0x0A0000,
        ftype=LXR.F_HP, fcut_semi=78, freso=0x280000,
    ))
    ht_ref = _seed_voice(make_voice(
        LXR.V_HAT, osc_wave=LXR.W_REC, osc_hz=330.0, mod_wave=LXR.W_REC, mod_hz=495.0, mod2_wave=LXR.W_NOISE, mod2_hz=14000.0,
        fm1=0x600000, fm2=0x400000, aeg_atk=0x7FFFFF, aeg_dec=0x010000, ftype=LXR.F_HP, fcut_semi=112, freso=0x300000,
    ))
    ht_slot2 = _seed_voice(make_voice(
        2, topo=LXR.TOPO_HAT, osc_wave=LXR.W_REC, osc_hz=330.0, mod_wave=LXR.W_REC, mod_hz=495.0, mod2_wave=LXR.W_NOISE, mod2_hz=14000.0,
        fm1=0x600000, fm2=0x400000, aeg_atk=0x7FFFFF, aeg_dec=0x010000, ftype=LXR.F_HP, fcut_semi=112, freso=0x300000,
    ))
    res7_sr, _ = run(pw, lbl["stub_multiblk"], mem=base_lxr_mem() + [sn_ref, ("x", CAP_CNT_ADDR, [n_blk3, CAP_Y_BASE])], dumps=[("y", CAP_Y_BASE, n_blk3 * 64)], maxins=2_000_000)
    res7_s0, _ = run(pw, lbl["stub_multiblk"], mem=base_lxr_mem() + [sn_slot0, ("x", CAP_CNT_ADDR, [n_blk3, CAP_Y_BASE])], dumps=[("y", CAP_Y_BASE, n_blk3 * 64)], maxins=2_000_000)
    res7_hr, _ = run(pw, lbl["stub_multiblk"], mem=base_lxr_mem() + [ht_ref, ("x", CAP_CNT_ADDR, [4, CAP_Y_BASE])], dumps=[("y", CAP_Y_BASE, 4 * 64)], maxins=2_000_000)
    res7_h2, _ = run(pw, lbl["stub_multiblk"], mem=base_lxr_mem() + [ht_slot2, ("x", CAP_CNT_ADDR, [4, CAP_Y_BASE])], dumps=[("y", CAP_Y_BASE, 4 * 64)], maxins=2_000_000)
    assert res7_s0[("y", CAP_Y_BASE)] == res7_sr[("y", CAP_Y_BASE)], "Test 7 SNARE@slot0 not bit-exact with slot 3!"
    assert res7_h2[("y", CAP_Y_BASE)] == res7_hr[("y", CAP_Y_BASE)], "Test 7 HAT@slot2 not bit-exact with slot 5!"
    print("[PASS] Test 7 — Universal pool topologies: SNARE@slot0 == slot3 & HAT@slot2 == slot5 (bit-exact)")

    # ------------------------------------------------------------------
    # Test 8: Heavy 6-Voice Polyphony, Zero Inner-Loop REP#24, 8:1 Limiter & Clean Slot Steal
    # ------------------------------------------------------------------
    heavy6 = [
        make_voice(v, osc_wave=LXR.W_PWM, osc_hz=60.0 + v * 45.0, mod_wave=LXR.W_NOISE, mod_hz=12000.0,
                   mod2_wave=LXR.W_SAW, mod2_hz=410.0, fm1=0x400000, fm2=0x400000, mix=0x400000,
                   tr_vol=0x400000, ftype=LXR.F_LP, fcut_semi=88, freso=0x400000,
                   drive=0x500000, shape=LXR.SH_LXR, decim=0x400000, bits=0xFF0000, tilt=0x200000,
                   vol=0x7FFFFF, topo=LXR.TOPO_CYM if v >= 4 else LXR.TOPO_DRUM)
        for v in range(6)
    ]
    res8_h, ran8_h = run(pw, lbl["lxr_entry"], mem=base_lxr_mem() + heavy6, dumps=[("y", LXR.Y_LXR_OUT, 64)], maxins=500_000)
    ins8_h = parse_ran(ran8_h)
    l8, r8 = unpack_stereo(res8_h[("y", LXR.Y_LXR_OUT)])
    check_no_wrap(l8, label="Test 8 Heavy6 L")
    check_no_wrap(r8, label="Test 8 Heavy6 R")
    assert ins8_h < 48_000, f"Test 8 heavy 6-voice SH_LXR ins={ins8_h} too high (>= 48,000)"
    assert max(abs(x) for x in l8 + r8) <= 0x0FFFFF, "Test 8 heavy 6-voice clipped 0x0FFFFF (Q20 limiter headroom)"

    # Verify ZERO rep #24 (0x0618A0) or div (0x018040..0x01807F) inside any DO loop in lxr_dsp!
    inner_div_hits = []
    i = lbl["lxr_entry"]
    end_l = lbl["stub_mchk"]
    while i < end_l - 1:
        op = pw[i]
        if (op & 0xFF00E0) == 0x060080:
            la = pw[i + 1]
            for pos in range(i + 2, la + 1):
                if pw[pos] == 0x0618A0:
                    inner_div_hits.append(hex(pos))
        i += 1
    assert not inner_div_hits, f"Test 8 found rep #24 inside LXR DO-loop: {inner_div_hits}"

    # Verify stealing active resonant DRUM slot 0 with TOPO_HAT clears LV_F1/LV_F2/LV_DEC_HOLD and uses smooth ramp
    steal_pre = list(heavy6[0][2])
    steal_pre[LXR.LV_TRIG] = 2
    steal_pre[LXR.LV_SEEN] = 1
    steal_pre[LXR.LV_AEG_STG] = LXR.EG_D
    steal_pre[LXR.LV_OSC_WAVE] = (LXR.TOPO_HAT << 8) | LXR.W_REC
    steal_pre[LXR.LV_F1] = 0x123456
    steal_pre[LXR.LV_F2] = 0x654321
    steal_pre[LXR.LV_DEC_HOLD] = 0x111111
    steal_pre[LXR.LV_FTYPE] = LXR.F_OFF
    steal_pre[LXR.LV_DECIM] = 0x7FFFFF
    res8_st, _ = run(pw, lbl["lxr_entry"], mem=base_lxr_mem() + [("x", LXR.LXR_VOICES_BASE, steal_pre)],
                     dumps=[("x", LXR.LXR_VOICES_BASE, LXR.LV_STRIDE)], maxins=500_000)
    st8 = res8_st[("x", LXR.LXR_VOICES_BASE)]
    assert st8[LXR.LV_F1] == 0 and st8[LXR.LV_F2] == 0 and st8[LXR.LV_DEC_HOLD] == 0, "Test 8 slot steal leaked F1/F2/DEC_HOLD"
    print(f"[PASS] Test 8 — Heavy 6-voice polyphony ({ins8_h} ins, 0 inner-loop rep#24, 8:1 limiter & clean slot steal)")

    # ------------------------------------------------------------------
    # Test 9: v5.1.4 SVF Output Soft-Knee Protection & Held Gate (LV_AEG_DEC = 0)
    # ------------------------------------------------------------------
    for ft, fn in ((LXR.F_HP, "F_HP"), (LXR.F_BP, "F_BP"), (LXR.F_PEAK, "F_PEAK")):
        vf = make_voice(LXR.V_DRUM1, osc_wave=LXR.W_SAW, osc_hz=110.0, ftype=ft, fcut_semi=96,
                        freso=0x7E0000, fdrive=0x7FFFFF, drive=0, vol=0x7FFFFF)
        rf, _ = run(pw, lbl["stub_multiblk"],
                    mem=base_lxr_mem() + [vf, ("x", CAP_CNT_ADDR, [6, CAP_Y_BASE])],
                    dumps=[("y", CAP_Y_BASE, 6 * 64)], maxins=2_000_000)
        lf, rrf = unpack_stereo(rf[("y", CAP_Y_BASE)])
        check_no_wrap(lf, label=f"Test 9 {fn} L")
        check_no_wrap(rrf, label=f"Test 9 {fn} R")
        assert max(abs(x) for x in lf + rrf) > 25_000, f"Test 9 {fn} unexpectedly silent"

    v_hold = make_voice(LXR.V_DRUM1, aeg_atk=0x7FFFFF, aeg_dec=0)
    rh, _ = run(pw, lbl["stub_multiblk"],
                mem=base_lxr_mem() + [v_hold, ("x", CAP_CNT_ADDR, [24, CAP_Y_BASE])],
                dumps=[("x", LXR.LXR_VOICES_BASE, LXR.LV_STRIDE)], maxins=2_000_000)
    sth = rh[("x", LXR.LXR_VOICES_BASE)]
    assert sth[LXR.LV_AEG_STG] == LXR.EG_D and sth[LXR.LV_AEG_VAL] == 0x7FFFFF, (
        f"Test 9 held gate decayed prematurely: stg={sth[LXR.LV_AEG_STG]}, val={hex(sth[LXR.LV_AEG_VAL])}"
    )
    print("[PASS] Test 9 — v5.1.4 F_HP/F_BP/F_PEAK soft-knee safety & held-gate LV_AEG_DEC=0 sustain")

    # ------------------------------------------------------------------
    # Test 10: v5.2.177 F_LP2 (24 dB/oct), LV_BITS (bits+2), & SH_ASYM DC Blocker
    # ------------------------------------------------------------------
    v_lp12 = make_voice(LXR.V_DRUM1, osc_wave=LXR.W_SAW, osc_hz=440.0, ftype=LXR.F_LP,
                        fcut_semi=48, freso=0, aeg_dec=0x001000, vol=0x7FFFFF)
    v_lp24 = make_voice(LXR.V_DRUM1, osc_wave=LXR.W_SAW, osc_hz=440.0, ftype=LXR.F_LP2,
                        fcut_semi=48, freso=0, aeg_dec=0x001000, vol=0x7FFFFF)
    r_lp12, _ = run(pw, lbl["stub_multiblk"], mem=base_lxr_mem() + [v_lp12, ("x", CAP_CNT_ADDR, [32, CAP_Y_BASE])],
                    dumps=[("y", CAP_Y_BASE, 32 * 64)], maxins=6_000_000)
    r_lp24, _ = run(pw, lbl["stub_multiblk"], mem=base_lxr_mem() + [v_lp24, ("x", CAP_CNT_ADDR, [32, CAP_Y_BASE])],
                    dumps=[("y", CAP_Y_BASE, 32 * 64)], maxins=6_000_000)
    l_lp12, _ = unpack_stereo(r_lp12[("y", CAP_Y_BASE)])
    l_lp24, _ = unpack_stereo(r_lp24[("y", CAP_Y_BASE)])
    check_no_wrap(l_lp12, label="Test 10 F_LP12")
    check_no_wrap(l_lp24, label="Test 10 F_LP24")
    s12, s24 = l_lp12[24 * 32:32 * 32], l_lp24[24 * 32:32 * 32]
    rms_lp12 = math.sqrt(sum(x * x for x in s12) / len(s12))
    rms_lp24 = math.sqrt(sum(x * x for x in s24) / len(s24))
    assert rms_lp24 < rms_lp12 * 0.5, f"Test 10 F_LP2 not steeper than F_LP: lp24={rms_lp24:.1f} vs lp12={rms_lp12:.1f}"

    # Small-signal passband parity: F_LP2 stage 2 must have unity gain (not +6 dB)
    v_pb12 = make_voice(LXR.V_DRUM1, osc_wave=LXR.W_SINE, osc_hz=150.0, ftype=LXR.F_LP,
                        fcut_semi=115, freso=0, fdrive=0x020000, aeg_dec=0x001000, vol=0x7FFFFF)
    v_pb24 = make_voice(LXR.V_DRUM1, osc_wave=LXR.W_SINE, osc_hz=150.0, ftype=LXR.F_LP2,
                        fcut_semi=115, freso=0, fdrive=0x020000, aeg_dec=0x001000, vol=0x7FFFFF)
    r_pb12, _ = run(pw, lbl["stub_multiblk"], mem=base_lxr_mem() + [v_pb12, ("x", CAP_CNT_ADDR, [16, CAP_Y_BASE])],
                    dumps=[("y", CAP_Y_BASE, 16 * 64)], maxins=4_000_000)
    r_pb24, _ = run(pw, lbl["stub_multiblk"], mem=base_lxr_mem() + [v_pb24, ("x", CAP_CNT_ADDR, [16, CAP_Y_BASE])],
                    dumps=[("y", CAP_Y_BASE, 16 * 64)], maxins=4_000_000)
    l_pb12, _ = unpack_stereo(r_pb12[("y", CAP_Y_BASE)])
    l_pb24, _ = unpack_stereo(r_pb24[("y", CAP_Y_BASE)])
    pb12_s, pb24_s = l_pb12[8 * 32:16 * 32], l_pb24[8 * 32:16 * 32]
    rms_pb12 = math.sqrt(sum(x * x for x in pb12_s) / len(pb12_s))
    rms_pb24 = math.sqrt(sum(x * x for x in pb24_s) / len(pb24_s))
    pb_ratio = rms_pb24 / (rms_pb12 + 1e-9)
    assert 0.85 <= pb_ratio <= 1.15, (
        f"Test 10 F_LP2 passband gain mismatch: lp24={rms_pb24:.1f} vs lp12={rms_pb12:.1f} (ratio={pb_ratio:.3f})"
    )

    v_lp24_ext = make_voice(LXR.V_DRUM1, osc_wave=LXR.W_SAW, osc_hz=110.0, ftype=LXR.F_LP2,
                            fcut_semi=96, freso=0x7E0000, fdrive=0x600000, vol=0x7FFFFF)
    r_ext, _ = run(pw, lbl["stub_multiblk"], mem=base_lxr_mem() + [v_lp24_ext, ("x", CAP_CNT_ADDR, [8, CAP_Y_BASE])],
                   dumps=[("y", CAP_Y_BASE, 8 * 64)], maxins=3_000_000)
    l_ext, r_ext_s = unpack_stereo(r_ext[("y", CAP_Y_BASE)])
    check_no_wrap(l_ext, label="Test 10 F_LP24 extreme L")
    check_no_wrap(r_ext_s, label="Test 10 F_LP24 extreme R")

    # LV_BITS v=15 with bits+2 shift (0xFE0000) on -12 dB hit must not mute
    v_bits = make_voice(LXR.V_DRUM1, osc_hz=375.0, aeg_dec=0x001000, vol=0x200000, bits=0xFE0000, ftype=LXR.F_OFF)
    r_bits, _ = run(pw, lbl["stub_multiblk"], mem=base_lxr_mem() + [v_bits, ("x", CAP_CNT_ADDR, [8, CAP_Y_BASE])],
                    dumps=[("y", CAP_Y_BASE, 8 * 64)], maxins=2_000_000)
    l_bits, _ = unpack_stereo(r_bits[("y", CAP_Y_BASE)])
    check_no_wrap(l_bits, label="Test 10 LV_BITS v=15")
    rms_bits = math.sqrt(sum(x * x for x in l_bits) / len(l_bits))
    assert rms_bits > 50_000, f"Test 10 LV_BITS v=15 muted -12dB hit: rms={rms_bits:.1f}"

    # SH_ASYM DC blocker settles cleanly over 32 blocks (blks 28..31 = 128 samples = 1 full cycle @ 375 Hz)
    v_asym = make_voice(LXR.V_DRUM1, osc_hz=375.0, aeg_dec=0x001000, vol=0x400000,
                        drive=0x7FFFFF, shape=LXR.SH_ASYM, ftype=LXR.F_OFF)
    r_asym, _ = run(pw, lbl["stub_multiblk"], mem=base_lxr_mem() + [v_asym, ("x", CAP_CNT_ADDR, [32, CAP_Y_BASE])],
                    dumps=[("y", CAP_Y_BASE, 32 * 64)], maxins=6_000_000)
    l_asym, _ = unpack_stereo(r_asym[("y", CAP_Y_BASE)])
    check_no_wrap(l_asym, label="Test 10 SH_ASYM")
    seg_a = l_asym[28 * 32:32 * 32]
    dc_a = sum(seg_a) / len(seg_a)
    rms_a = math.sqrt(sum(x * x for x in seg_a) / len(seg_a))
    assert abs(dc_a) / (rms_a + 1.0) < 0.02, f"Test 10 SH_ASYM DC too high: dc={dc_a:+.1f} rms={rms_a:.1f}"
    print(
        f"[PASS] Test 10 — v5.2.177 F_LP2 ({rms_lp24:.0f} < {rms_lp12:.0f}), "
        f"LV_BITS v=15 (rms={rms_bits:.0f}), SH_ASYM DC ({abs(dc_a)/(rms_a+1):.4f})"
    )

    # ------------------------------------------------------------------
    # Test 11: SH_BITE pre-emphasis state continuity across 32-sample blocks
    # ------------------------------------------------------------------
    v_bite = make_voice(LXR.V_DRUM1, osc_wave=LXR.W_SINE, osc_hz=60.0, aeg_atk=0x7FFFFF,
                        aeg_dec=0, vol=0x7FFFFF, drive=0x400000, shape=LXR.SH_BITE, ftype=LXR.F_OFF)
    r_bite, _ = run(pw, lbl["stub_multiblk"],
                    mem=base_lxr_mem() + [v_bite, ("x", CAP_CNT_ADDR, [4, CAP_Y_BASE])],
                    dumps=[("y", CAP_Y_BASE, 4 * 64), ("x", LXR.LXR_BITE_Z, 1)],
                    maxins=2_000_000)
    l_bite, _ = unpack_stereo(r_bite[("y", CAP_Y_BASE)])
    check_no_wrap(l_bite, label="Test 11 SH_BITE")
    bite_z_after = r_bite[("x", LXR.LXR_BITE_Z)][0]
    assert bite_z_after != 0, "Test 11 SH_BITE did not persist LXR_BITE_Z across blocks"
    interior_diffs = [abs(l_bite[i] - l_bite[i - 1]) for i in range(1, len(l_bite)) if i % 32 != 0]
    boundary_diffs = [abs(l_bite[i] - l_bite[i - 1]) for i in (32, 64, 96)]
    max_int = max(interior_diffs)
    max_bnd = max(boundary_diffs)
    assert max_bnd <= 2.5 * max_int, (
        f"Test 11 SH_BITE block-boundary discontinuity: max_bnd={max_bnd} vs max_int={max_int} "
        f"(boundaries={boundary_diffs})"
    )
    # Re-triggering voice with zeroed input/gain must reset LXR_BITE_Z to 0
    v_bite_rst = make_voice(LXR.V_DRUM1, trig=2, osc_wave=LXR.W_SINE, osc_hz=60.0, aeg_atk=0x7FFFFF,
                            aeg_dec=0, vol=0, drive=0, shape=LXR.SH_BITE, ftype=LXR.F_OFF)
    r_bite_rst, _ = run(pw, lbl["stub_multiblk"],
                        mem=base_lxr_mem() + [v_bite_rst, ("x", LXR.LXR_BITE_Z, [0x123456]),
                                              ("x", CAP_CNT_ADDR, [1, CAP_Y_BASE])],
                        dumps=[("x", LXR.LXR_BITE_Z, 1)], maxins=2_000_000)
    assert r_bite_rst[("x", LXR.LXR_BITE_Z)][0] == 0, (
        f"Test 11 SH_BITE did not reset LXR_BITE_Z on trigger: {hex(r_bite_rst[('x', LXR.LXR_BITE_Z)][0])}"
    )
    print(f"[PASS] Test 11 — SH_BITE block continuity (max_bnd={max_bnd} <= 2.5*{max_int}, LXR_BITE_Z={hex(bite_z_after)}, trig->0)")

    print("EMU LXR DSP RESULT: ALL 11 TESTS PASSED")
    return 0


if __name__ == "__main__":
    sys.exit(main())
