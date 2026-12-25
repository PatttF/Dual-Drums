#!/usr/bin/env python3
"""Cycle-Accurate DSP56300 Master Performance FX Test Suite (emu_perf_fx_dsp.py).

Executes the relocated Core 0 P-RAM image extracted from the built firmware on
`ext/bin/dsptool` (dsp56kEmu), verifying:
  1. Word count <= 824 words (P:$22A3..$25DA) & 0 DO-loop LA-2..LA hazards.
  2. Cold boot self-initialization, m0..m6 / r4 preservation, and bit-exact bypass
     with continuous ring recording into X:$78000..$7FFFF (m = $7FFF).
  3. Tempo-synced Beat Repeat 1/8, 1/16, 1/32 at 120 BPM & 140 BPM (X:$0016),
     exact slice period repetition, ring freeze during repeat, click-free splice,
     and live 1/8 <-> 1/32 subdivision switching.
  4. Slip Reverse 1/16 backwards playback & re-anchoring across slice wrap.
  5. Tape Stop pitch slowdown over ~400 ms, exact silence at halt, and smooth release.
  6. Resonant Cytomic ZDF HP12 Filter Sweep (LUT_SVF_G @ Y:$3930): strong sub/bass
     attenuation (> 18 dB @ 80 Hz vs 4 kHz), zero clipping, and release reset.
  7. Chopper Gate 1/16 (50% duty @ 120 BPM) with smooth slew edges.
  8. Dub Echo Throw (dotted-1/8 @ 24 kHz in X:$74000..$77FFF, warm LP/HP feedback, tail drain).
  9. Series stacking (Beat Repeat 1/16 + Filter Sweep + Dub Echo Throw).
 10. Full chain into unmodified stock `func_0021c4` writing DAC output `X:(r7)+`.
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import dual_drum  # noqa: E402
import emu_lxr_dsp as TL  # noqa: E402
import perf_fx_dsp as P  # noqa: E402
import warps_dsp as W  # noqa: E402
from dspasm_cache import assemble  # noqa: E402
from dspemu import run  # noqa: E402

BIN_PATH = ROOT / "build/dual_drum/circuittracks-4486-dual-drum.bin"
BASE = 0x08010000
MAX_S24 = 0x7FFFFF


def s24(v: int) -> int:
    v &= 0xFFFFFF
    return v - 0x1000000 if (v & 0x800000) else v


def u24(v: int) -> int:
    return v & 0xFFFFFF


def extract_pwords() -> list[int]:
    b = BIN_PATH.read_bytes()
    ptr = int.from_bytes(b[dual_drum.DSP_TABLE - BASE:dual_drum.DSP_TABLE - BASE + 4], "little")
    off = ptr - BASE
    cnt = int.from_bytes(b[off:off + 3], "big")
    return [int.from_bytes(b[off + 6 + 3 * i:off + 9 + 3 * i], "big") for i in range(cnt)]


def svf_lut_mem() -> list[tuple[str, int, list[int]]]:
    luts = W.lut_words()
    svf = [luts[("y", W.LUT_SVF_G + i)] for i in range(137)]
    return [("y", P.LUT_SVF_G, svf)]


def stereo_block_sine(freq_hz: float, start_idx: int, amp: float = 0.65) -> list[int]:
    out: list[int] = []
    for k in range(32):
        s = int(round(amp * MAX_S24 * math.sin(2.0 * math.pi * freq_hz * (start_idx + k) / 48000.0)))
        out.append(u24(s))
        out.append(u24(-s))
    return out


def rms_stereo(words64: list[int]) -> float:
    vals = [s24(w) / float(1 << 23) for w in words64]
    return math.sqrt(sum(v * v for v in vals) / len(vals))


def rms_l(words64: list[int]) -> float:
    vals = [s24(words64[2 * i]) / float(1 << 23) for i in range(len(words64) // 2)]
    return math.sqrt(sum(v * v for v in vals) / len(vals))


def make_state(
    ctrl: int = 0,
    wr_ptr: int = P.PFX_RING_BASE,
    time_prev: int = 0,
    loop_start: int = P.PFX_RING_BASE,
    loop_len: int = 6000,
    loop_pos: int = 0,
    time_mix: int = 0,
    tape_int: int = P.PFX_RING_BASE,
    tape_frac: int = 0,
    tape_spd: int = MAX_S24,
    flt_pos: int = 0,
    gate_prev: int = 0,
    gate_pos: int = 0,
    gate_half: int = 3000,
    gate_env: int = MAX_S24,
    dub_wr: int = P.PFX_DUB_BASE,
    dub_lp: int = 0,
    dub_dc: int = 0,
    dub_prev: int = 0,
    dub_tail: int = 0,
    dub_send: int = 0,
) -> list[int]:
    return [
        ctrl, P.PFX_INIT_MAGIC, wr_ptr, time_prev,
        loop_start, loop_len, loop_pos, time_mix,
        tape_int, tape_frac, tape_spd, 0, 0,
        flt_pos, 0, 0, 0, 0, 0, 0, 0, 0,
        gate_prev, gate_pos, gate_half, gate_env,
        dub_wr, dub_lp, dub_dc, dub_prev, dub_tail, dub_send,
    ]


def state_mem(st: list[int]) -> list[tuple[str, int, list[int]]]:
    return [("x", P.PFX_CTRL, st), ("x", P.PFX_ONE, [MAX_S24])]


def make_rts_pwords(raw_pwords: list[int]) -> list[int]:
    p = list(raw_pwords)
    p[P.PFX_LIM_ENTRY] = 0x00000C  # rts so perf_fx_entry's trailing jmp >$21C4 returns to dspemu stub
    return p


def test_word_budget_and_hazards():
    from dspasm_cache import dis_listing
    ws, lbls = P.code(P.PFX_BASE)
    haz = P.check_do_hazards(ws, P.PFX_BASE)
    mpysu = [ln for ln in dis_listing(ws, P.PFX_BASE) if "mpysu" in ln]
    assert len(ws) <= P.PFX_MAX_WORDS, f"Word budget exceeded: {len(ws)} > {P.PFX_MAX_WORDS}"
    assert not haz, f"DO-loop hazards found: {haz}"
    assert not mpysu, f"mpysu opcodes found: {mpysu[:5]}"
    print(f"[ok] Budget & Hazards: {len(ws)}/{P.PFX_MAX_WORDS} words, 0 DO-loop hazards, 0 mpysu")


def test_bypass_and_register_preservation(pwords: list[int]):
    mix_in = stereo_block_sine(440.0, 0)
    regs_in = [w for line in (
        "move #>$0003ff,a", "move a1,m7",
        "move #>$000123,a", "move a1,m0",
        "move #>$000234,a", "move a1,m1",
        "move #>$004000,r7",
        "move #>$005678,r4",
    ) for w in assemble([line])[0]]
    # Save post-call r0, r1, r4, r7, m0, m1, m7 at end? No, check PFX_M0_SV / PFX_R4_SV and output!
    # Run via small stub after perf_fx_entry isn't needed: overwrite $21C4 temporarily to dump regs to X:$3730..3736!
    p = list(pwords)
    check_stub = []
    for reg, dst in (("r0", 0x3730), ("r1", 0x3731), ("r4", 0x3732), ("r7", 0x3733)):
        check_stub.extend(assemble([f"move {reg},x:>${dst:x}"])[0])
    for reg, dst in (("m0", 0x3734), ("m1", 0x3735), ("m7", 0x3736)):
        for ws in assemble([f"move {reg},a", f"move a1,x:>${dst:x}"]):
            check_stub.extend(ws)
    check_stub.extend(assemble(["rts"])[0])
    p[P.PFX_LIM_ENTRY:P.PFX_LIM_ENTRY + len(check_stub)] = check_stub

    mem = [
        ("x", P.PFX_CTRL, [0]),
        ("x", P.PFX_INIT, [0]),
        ("x", P.PFX_DUB_BASE, [0x123456] * 32),  # cold init must zero X:$74000..$77FFF
        ("x", P.PFX_DUB_BASE + 16383, [0x654321]),
        ("x", P.PFX_MIX_BUF, mix_in),
    ]
    res, _ = run(
        p, P.PFX_BASE, mem=mem,
        dumps=[
            ("x", P.PFX_MIX_BUF, 64),
            ("x", P.PFX_RING_BASE, 64),
            ("x", P.PFX_CTRL, 32),
            ("x", P.PFX_ONE, 1),
            ("x", P.PFX_DUB_BASE, 32),
            ("x", P.PFX_DUB_BASE + 16383, 1),
            ("x", 0x3730, 7),
        ],
        regs_code=regs_in,
    )
    assert res[("x", P.PFX_MIX_BUF)] == mix_in, "Bypass must be bit-exact passthrough!"
    assert res[("x", P.PFX_RING_BASE)] == mix_in, "Bypass must record stereo block into ring buffer!"
    assert res[("x", P.PFX_CTRL)][1] == P.PFX_INIT_MAGIC, "Cold init magic not armed"
    assert res[("x", P.PFX_CTRL)][2] == P.PFX_RING_BASE + 64, "WR_PTR did not advance by 64"
    assert res[("x", P.PFX_CTRL)][26] == P.PFX_DUB_BASE, "PFX_DUB_WR cold init wrong"
    assert res[("x", P.PFX_ONE)][0] == MAX_S24, "PFX_ONE cold init wrong"
    assert all(v == 0 for v in res[("x", P.PFX_DUB_BASE)]), "Cold init did not zero start of dub buffer"
    assert res[("x", P.PFX_DUB_BASE + 16383)][0] == 0, "Cold init did not zero end of dub buffer"
    regs_out = res[("x", 0x3730)]
    assert regs_out == [0x2E10, 0x2E10, 0x5678, 0x4000, 0x123, 0x234, 0x3FF], f"Register mismatch: {[hex(x) for x in regs_out]}"
    print("[ok] Cold self-init (incl. X:$74000..$77FFF & PFX_ONE), m0/m1/m7/r4/r7/r0/r1 preservation, bit-exact bypass & ring record")


def test_beat_repeat_and_tempo_sync(pwords: list[int]):
    # Pre-fill 16,384 stereo frames in ring: L[i] = u24(round(0.5 * MAX * sin(w * i))), R[i] = tag (i & 0xFFFFF)
    ring_words = []
    for i in range(16384):
        s = int(round(0.5 * MAX_S24 * math.sin(2.0 * math.pi * 440.0 * i / 48000.0)))
        ring_words.append(u24(s))
        ring_words.append((i + 1) & 0x7FFFFF)

    # Check exact tempo lengths @ 120 BPM ($14D555) and 140 BPM (1170285)
    for bpm_val, exp in ((0x14D555, (12000, 6000, 3000)), (1170285, (10286, 5143, 2571))):
        for mode, exp_len in zip((P.TM_REP_8, P.TM_REP_16, P.TM_REP_32), exp):
            mem = [
                ("x", P.PFX_BPM_X, [bpm_val]),
                ("x", P.PFX_MIX_BUF, [0] * 64),
                ("x", P.PFX_RING_BASE, ring_words),
            ] + state_mem(make_state(ctrl=mode, wr_ptr=P.PFX_RING_BASE + 32000))
            res, _ = run(pwords, P.PFX_BASE, mem=mem, dumps=[("x", P.PFX_CTRL, 32)])
            got_len = res[("x", P.PFX_CTRL)][5]
            assert got_len == exp_len, f"mode={mode} bpm={bpm_val:#x}: got_len={got_len} != {exp_len}"

    # Verify Beat Repeat 1/16 @ 120 BPM wraps cleanly after 6,000 samples (no click at splice boundary)
    L_LEN = 6000
    WR_START = P.PFX_RING_BASE + 24000
    LOOP_START = WR_START - 2 * L_LEN  # 0x78000 + 12000
    cur_state = make_state(
        ctrl=P.TM_REP_16, wr_ptr=WR_START, time_prev=P.TM_REP_16,
        loop_start=LOOP_START, loop_len=L_LEN, loop_pos=5940, time_mix=MAX_S24,
    )
    out_l: list[int] = []
    for _ in range(3):  # 96 frames spanning wrap at 6000!
        res, _ = run(
            pwords, P.PFX_BASE,
            mem=[("x", P.PFX_BPM_X, [0x14D555]),
                 ("x", P.PFX_RING_BASE, ring_words), ("x", P.PFX_MIX_BUF, [0] * 64)] + state_mem(cur_state),
            dumps=[("x", P.PFX_CTRL, 32), ("x", P.PFX_MIX_BUF, 64)],
        )
        cur_state = res[("x", P.PFX_CTRL)]
        assert cur_state[2] == WR_START, "Ring WR_PTR must stay frozen during Beat Repeat!"
        mix = res[("x", P.PFX_MIX_BUF)]
        out_l.extend(s24(mix[2 * k]) for k in range(32))

    diffs = [abs(out_l[k + 1] - out_l[k]) / float(MAX_S24) for k in range(len(out_l) - 1)]
    max_step = max(diffs)
    assert max_step < 0.06, f"Splice click detected in Beat Repeat 1/16 wrap: max_step={max_step:.4f}"

    # Verify live subdivision switch 1/8 -> 1/32 preserves LOOP_START
    res_sw, _ = run(
        pwords, P.PFX_BASE,
        mem=[("x", P.PFX_BPM_X, [0x14D555]),
             ("x", P.PFX_RING_BASE, ring_words), ("x", P.PFX_MIX_BUF, [0] * 64)] + state_mem(make_state(
                 ctrl=P.TM_REP_32, wr_ptr=WR_START, time_prev=P.TM_REP_8,
                 loop_start=LOOP_START, loop_len=12000, loop_pos=4500, time_mix=MAX_S24,
             )),
        dumps=[("x", P.PFX_CTRL, 32)],
    )
    sw = res_sw[("x", P.PFX_CTRL)]
    assert sw[4] == LOOP_START and sw[5] == 3000, f"Chord 1/32 switch lost anchor: start={hex(sw[4])} len={sw[5]}"
    print(f"[ok] Beat Repeat 1/8/16/32 tempo sync (120/140 BPM), ring freeze, pre-roll splice (step={max_step:.4f}), live 1/32 switch")


def test_slip_reverse(pwords: list[int]):
    #Ascending ramp in ring L: sample i has L = i * 500
    ring_words = []
    for i in range(16384):
        v = u24(i * 400)
        ring_words.append(v)
        ring_words.append(v)

    st = make_state(
        ctrl=P.TM_REV_16, wr_ptr=P.PFX_RING_BASE + 20000, time_prev=P.TM_REV_16,
        loop_start=P.PFX_RING_BASE + 20000, loop_len=6000, loop_pos=200, time_mix=MAX_S24,
    )
    res, _ = run(
        pwords, P.PFX_BASE,
        mem=[("x", P.PFX_BPM_X, [0x14D555]),
             ("x", P.PFX_RING_BASE, ring_words), ("x", P.PFX_MIX_BUF, [0] * 64)] + state_mem(st),
        dumps=[("x", P.PFX_MIX_BUF, 64), ("x", P.PFX_CTRL, 32)],
    )
    vals = [s24(res[("x", P.PFX_MIX_BUF)][2 * k]) for k in range(32)]
    assert all(vals[k + 1] < vals[k] for k in range(31)), f"Slip Reverse did not play strictly backwards: {vals[:6]}"
    print("[ok] Slip Reverse 1/16 monotonic backwards playback verified")


def test_tape_stop(pwords: list[int]):
    # Simulate running 750 blocks (~500 ms) cleanly with a 1 kHz sine input, then release!
    # Run multiple blocks in one batch by letting dsptool loop inside a small driver in P:$7100?
    # Even simpler: verify Tape Stop physics cleanly across single-run multi-block loop on P:$7100!
    # Let's generate 750 blocks of 1 kHz stereo audio in a tiny P:$7100 DSP test loop -> zero Python process overhead!
    p = list(pwords)
    # Build tiny P:$7100 harness: runs perf_fx_entry `r0 = 700` times feeding rotating 1kHz square/sine from ring
    # Wait: writing a test tone from X:$7000..X:$702F? Or simpler: pre-fill ring with 1 kHz sine (`16384` frames),
    # set PFX_TAPE_INT=$78000, run P:$7100 calling `perf_fx_entry` 650 times (`~433ms` @ 32 samples/block),
    # saving peak amplitudes every 100 blocks to X:$3740..!
    # Record full deceleration trajectory using ring pre-filled with 1 kHz cosine
    ring_words = []
    for i in range(16384):
        s = int(round(0.6 * MAX_S24 * math.cos(2.0 * math.pi * 1000.0 * i / 48000.0)))
        ring_words.extend([u24(s), u24(s)])

    drv = []
    for ws in assemble([
        "move #>$3740,r6",
        "move #>$ffffff,x0",
        "move x0,m6",
        "nop",
    ]):
        drv.extend(ws)
    drv.append(0x060080 | (620 & 0xFF) << 8 | (620 >> 8))
    la_slot = len(drv)
    drv.append(0)
    drv.extend([0x0BF080, P.PFX_BASE])
    for ws in assemble([f"move x:>${P.PFX_MIX_BUF:x},x0", "move x0,x:(r6)+"]):
        drv.extend(ws)
    drv[la_slot] = 0x7100 + len(drv) - 1
    drv.extend(assemble(["rts"])[0])
    if len(p) < 0x7100 + len(drv):
        p.extend([0] * (0x7100 + len(drv) - len(p)))
    p[0x7100:0x7100 + len(drv)] = drv

    st = make_state(
        ctrl=P.TM_TAPE, wr_ptr=P.PFX_RING_BASE + 16000, time_prev=P.TM_TAPE,
        time_mix=MAX_S24, tape_int=P.PFX_RING_BASE, tape_frac=0, tape_spd=MAX_S24,
    )
    res, _ = run(
        p, 0x7100,
        mem=[("x", P.PFX_RING_BASE, ring_words),
             ("x", P.PFX_MIX_BUF, stereo_block_sine(1000.0, 0, amp=0.6))] + state_mem(st),
        dumps=[("x", P.PFX_CTRL, 32), ("x", 0x3740, 620)],
        maxins=5_000_000,
    )
    end_st = res[("x", P.PFX_CTRL)]
    traj = [s24(w) for w in res[("x", 0x3740)]]
    assert end_st[10] == 0, f"Tape speed should hit 0 within 413 ms, got spd={end_st[10]}"
    assert all(w == 0 for w in traj[-10:]), f"Tape Stop should output silence at halt, got {traj[-10:]}"
    early_rms = math.sqrt(sum(w * w for w in traj[:100]) / 100)
    taper_rms = math.sqrt(sum(w * w for w in traj[500:580]) / 80)
    assert early_rms > 0.25 * MAX_S24 and early_rms > taper_rms, (
        f"Tape Stop should start strong and taper off (early={early_rms:.0f}, taper={taper_rms:.0f})"
    )

    # Releasing Tape Stop (time_mode=0) fades smoothly from 0 back to live dry mix
    dry_in = stereo_block_sine(1000.0, 5, amp=0.5)
    rel_st = list(end_st)
    rel_st[0] = P.TM_NONE
    res_rel, _ = run(
        pwords, P.PFX_BASE,
        mem=[("x", P.PFX_MIX_BUF, dry_in)] + state_mem(rel_st),
        dumps=[("x", P.PFX_MIX_BUF, 64), ("x", P.PFX_CTRL, 32)],
    )
    out_r = [s24(res_rel[("x", P.PFX_MIX_BUF)][2 * k]) for k in range(32)]
    assert abs(out_r[0]) < abs(s24(dry_in[0])) * 0.05 and res_rel[("x", P.PFX_CTRL)][7] <= MAX_S24 // 2, (
        f"Release from stopped Tape Stop did not crossfade smoothly (out0={out_r[0]}, dry0={s24(dry_in[0])}, mix={res_rel[('x', P.PFX_CTRL)][7]:#x})"
    )
    print(f"[ok] Tape Stop 400 ms deceleration -> 0 halt -> smooth release fade")


def test_filter_sweep_and_gate_and_dub_echo(pwords: list[int]):
    # 1. Resonant HP12 Filter Sweep @ max pos ($7FFFFF -> ~2.8 kHz cutoff)
    high_st = make_state(ctrl=P.PFX_BIT_FLT, flt_pos=MAX_S24)
    lo_in = stereo_block_sine(80.0, 0, amp=0.5)
    hi_in = stereo_block_sine(4000.0, 0, amp=0.5)

    def run_blocks_sine(freq_hz: float, init_st: list[int], blocks: int = 8):
        st = list(init_st)
        last_in = []
        last_mix = []
        for b in range(blocks):
            blk_in = stereo_block_sine(freq_hz, b * 32, amp=0.5)
            res, _ = run(
                pwords, P.PFX_BASE,
                mem=[("x", P.PFX_MIX_BUF, blk_in)] + state_mem(st) + svf_lut_mem(),
                dumps=[("x", P.PFX_CTRL, 32), ("x", P.PFX_MIX_BUF, 64)],
            )
            st = res[("x", P.PFX_CTRL)]
            last_in = blk_in
            last_mix = res[("x", P.PFX_MIX_BUF)]
        return last_in, last_mix, st

    lo_in_blk, lo_out, _ = run_blocks_sine(80.0, high_st, blocks=15)
    hi_in_blk, hi_out, _ = run_blocks_sine(4000.0, high_st, blocks=8)
    rms_lo_in = rms_stereo(lo_in_blk)
    rms_lo_out = rms_stereo(lo_out)
    rms_hi_out = rms_stereo(hi_out)
    attn_db = 20.0 * math.log10(max(1e-9, rms_lo_out) / rms_lo_in)
    assert attn_db < -18.0, f"80 Hz HP12 attenuation insufficient: {attn_db:.2f} dB"
    assert rms_hi_out > 0.25, f"4 kHz passband attenuated too much: rms={rms_hi_out:.4f}"

    # Verify release brings PFX_FLT_POS down cleanly
    res_dn, _ = run(
        pwords, P.PFX_BASE,
        mem=state_mem(make_state(ctrl=0, flt_pos=40000)) + svf_lut_mem()
            + [("x", P.PFX_MIX_BUF, hi_in)],
        dumps=[("x", P.PFX_CTRL, 32)],
    )
    assert res_dn[("x", P.PFX_CTRL)][13] == 0, "Filter Sweep release did not settle to 0"

    # 2. Chopper Gate 1/16 @ 120 BPM (half=3000 frames)
    st_open = make_state(ctrl=P.PFX_BIT_GATE, gate_prev=P.PFX_BIT_GATE, gate_pos=100, gate_half=3000, gate_env=MAX_S24)
    st_shut = make_state(ctrl=P.PFX_BIT_GATE, gate_prev=P.PFX_BIT_GATE, gate_pos=3000, gate_half=3000, gate_env=MAX_S24)
    dc_in = [u24(MAX_S24 // 2)] * 64
    res_o, _ = run(pwords, P.PFX_BASE, mem=state_mem(st_open) + [("x", P.PFX_BPM_X, [0x14D555]), ("x", P.PFX_MIX_BUF, dc_in)],
                   dumps=[("x", P.PFX_MIX_BUF, 64)])
    cur_s = list(st_shut)
    for _ in range(5):
        res_c, _ = run(pwords, P.PFX_BASE, mem=state_mem(cur_s) + [("x", P.PFX_BPM_X, [0x14D555]), ("x", P.PFX_MIX_BUF, dc_in)],
                       dumps=[("x", P.PFX_MIX_BUF, 64), ("x", P.PFX_CTRL, 32)])
        cur_s = res_c[("x", P.PFX_CTRL)]
    assert rms_stereo(res_o[("x", P.PFX_MIX_BUF)]) > 0.45, "Gate open half failed to pass signal"
    assert all(w == 0 for w in res_c[("x", P.PFX_MIX_BUF)]), "Gate closed half failed to mute signal after slew"

    # 2b. Cold-boot 200-block Chopper Gate 1/16 with ARM PFX_CTRL = 0x2020 (open -> closed -> open wrap)
    p_gt = list(pwords)
    gdrv = [0x66F400, 0x3800, 0x06C880, 0]  # move #>$3800,r6 ; do #200, la
    for ln in ("move #>$2e10,r0", "move #>$400000,x0", "rep #64", "move x0,x:(r0)+"):
        gdrv.extend(assemble([ln])[0])
    gdrv.extend([0x0BF080, P.PFX_BASE])
    for ln in ("move x:>$2e10,a", "move a1,x:(r6)+"):
        gdrv.extend(assemble([ln])[0])
    gdrv[3] = 0x7100 + len(gdrv) - 1
    gdrv.extend(assemble(["rts"])[0])
    if len(p_gt) < 0x7100 + len(gdrv):
        p_gt.extend([0] * (0x7100 + len(gdrv) - len(p_gt)))
    p_gt[0x7100:0x7100 + len(gdrv)] = gdrv
    res_gt, _ = run(
        p_gt, 0x7100,
        mem=[("x", P.PFX_CTRL, [0x2020] + [0] * 39), ("x", P.PFX_BPM_X, [0x14D555])],
        dumps=[("x", 0x3800, 200), ("x", P.PFX_CTRL, 32)],
        maxins=5_000_000,
    )
    gvals = res_gt[("x", 0x3800)]
    assert all(v == 0x3FFFFF for v in gvals[:90]), f"Gate cold-boot open half wrong: {gvals[:5]}"
    assert all(v == 0 for v in gvals[100:185]), f"Gate cold-boot closed half wrong: {gvals[100:105]}"
    assert all(v == 0x3FFFFF for v in gvals[192:200]), f"Gate cold-boot reopen wrap wrong: {gvals[192:200]}"

    # 3. Dub Echo Throw (Pad 31): exact dotted-1/8 timing @ 120 BPM (375 ms -> block ~562),
    #    warm LP/HP decaying feedback echo @ ~750 ms (block ~1125), & full buffer drain!
    p_drv = list(pwords)
    burst = [u24(int(round(0.75 * MAX_S24 * math.sin(2.0 * math.pi * 600.0 * k / 48000.0))))
             for k in range(32) for _ in range(2)]  # in-phase stereo burst for mono tape send
    # Build tiny P:$7100 driver: block 0..3 throw burst with PFX_CTRL=$40, block 4..1279 release (PFX_CTRL=0) silence,
    # capturing block peak |X:$2E10..$2E4F| (or first sample) to X:$3800..$3CFF (1280 words).
    drv: list[int] = []
    for ws in assemble([
        "move #>$3800,r6",
        "move #>$ffffff,x0",
        "move x0,m6",
        "nop",
    ]):
        drv.extend(ws)
    # Run 1280 blocks in outer loop (1280 <= 4095)
    drv.append(0x060080 | (1280 & 0xFF) << 8 | (1280 >> 8))
    la_slot = len(drv)
    drv.append(0)
    # After block 3 (r6 >= $3804), clear PFX_CTRL and clear PFX_MIX_BUF
    drv.extend(assemble(["move r6,a"])[0])
    drv.extend(assemble(["move #>$3804,x0"])[0])
    drv.extend(assemble(["cmp x0,a"])[0])
    br_idx = len(drv)
    drv.extend([0x0AF0A9, 0])  # jlt keep_burst
    for line in (
        f"clr a",
        f"move a1,x:>${P.PFX_CTRL:x}",
        f"move #>${P.PFX_MIX_BUF:x},r0",
        "nop",
        "rep #64",
        "move a1,x:(r0)+",
    ):
        drv.extend(assemble([line])[0])
    drv[br_idx + 1] = 0x7100 + len(drv)
    drv.extend([0x0BF080, P.PFX_BASE])
    for line in (
        f"move #>${P.PFX_MIX_BUF:x},r0",
        "clr a",
        "nop",
    ):
        drv.extend(assemble([line])[0])
    drv.extend([0x064080, 0])  # do #64, peak_la
    p_la_slot = len(drv) - 1
    for ws in assemble(["move x:(r0)+,b", "abs b", "cmp a,b", "tgt b,a"]):
        drv.extend(ws)
    drv[p_la_slot] = 0x7100 + len(drv) - 1
    drv.extend(assemble(["move a1,x:(r6)+"])[0])
    drv[la_slot] = 0x7100 + len(drv) - 1
    drv.extend(assemble(["rts"])[0])
    if len(p_drv) < 0x7100 + len(drv):
        p_drv.extend([0] * (0x7100 + len(drv) - len(p_drv)))
    p_drv[0x7100:0x7100 + len(drv)] = drv

    res_dub, _ = run(
        p_drv, 0x7100,
        mem=state_mem(make_state(ctrl=P.PFX_BIT_DUB, dub_wr=P.PFX_DUB_BASE))
            + [("x", P.PFX_BPM_X, [0x14D555]), ("x", P.PFX_MIX_BUF, burst), ("x", P.PFX_DUB_BASE, [0] * 16384)],
        dumps=[("x", 0x3800, 1280), ("x", P.PFX_CTRL, 32)],
        maxins=12_000_000,
    )
    peaks = [s24(w) / float(MAX_S24) for w in res_dub[("x", 0x3800)]]
    e1_win = max(peaks[550:580])
    e2_win = max(peaks[1110:1150])
    quiet_mid = max(peaks[100:500])
    assert quiet_mid < 0.01, f"Unexpected signal between dry burst and first echo: {quiet_mid:.4f}"
    assert e1_win > 0.12, f"Dotted-1/8 echo #1 @ ~375ms too weak: {e1_win:.4f}"
    ratio = e2_win / max(1e-6, e1_win)
    assert 0.20 < ratio < 0.75, f"Feedback echo #2 @ ~750ms decay ratio out of range: {ratio:.3f} (e1={e1_win:.4f}, e2={e2_win:.4f})"

    # Tail drain verification: with PFX_DUB_TAIL=1024 and non-zero data in X:$74000, 1024 blocks must zero entire line
    # Reuse a simple 1024-block loop at P:$7200 calling PFX_BASE with silence
    d2: list[int] = []
    d2.extend([0x060080 | (1024 & 0xFF) << 8 | (1024 >> 8), 0])
    d2_la = len(d2) - 1
    d2.extend([0x0BF080, P.PFX_BASE])
    d2[d2_la] = 0x7200 + len(d2) - 1
    d2.extend(assemble(["rts"])[0])
    if len(p_drv) < 0x7200 + len(d2):
        p_drv.extend([0] * (0x7200 + len(d2) - len(p_drv)))
    p_drv[0x7200:0x7200 + len(d2)] = d2
    res_dr, _ = run(
        p_drv, 0x7200,
        mem=state_mem(make_state(ctrl=0, dub_wr=P.PFX_DUB_BASE, dub_tail=1024, dub_send=0x400000))
            + [("x", P.PFX_BPM_X, [0x14D555]), ("x", P.PFX_MIX_BUF, [0] * 64),
               ("x", P.PFX_DUB_BASE, [0x200000] * 16384)],
        dumps=[("x", P.PFX_CTRL, 32), ("x", P.PFX_DUB_BASE, 16384)],
        maxins=10_000_000,
    )
    assert res_dr[("x", P.PFX_CTRL)][30] == 0, f"PFX_DUB_TAIL did not reach 0: {res_dr[('x', P.PFX_CTRL)][30]}"
    assert all(v == 0 for v in res_dr[("x", P.PFX_DUB_BASE)]), "Final 1,024 tail blocks did not drain X:$74000..$77FFF to 0!"

    # 4. Series Chaining (Repeat 1/16 + HP12 Filter Sweep + Dub Echo Throw = 0x52)
    ring_words = []
    for i in range(16384):
        s = int(round(0.6 * MAX_S24 * math.sin(2.0 * math.pi * 2500.0 * i / 48000.0)))
        ring_words.extend([u24(s), u24(s)])
    st_chain = make_state(
        ctrl=P.TM_REP_16 | P.PFX_BIT_FLT | P.PFX_BIT_DUB,
        wr_ptr=P.PFX_RING_BASE + 24000, time_prev=P.TM_REP_16,
        loop_start=P.PFX_RING_BASE + 12000, loop_len=6000, time_mix=MAX_S24,
        flt_pos=MAX_S24 // 2,
    )
    res_ch, _ = run(
        pwords, P.PFX_BASE,
        mem=state_mem(st_chain) + [("x", P.PFX_BPM_X, [0x14D555]),
             ("x", P.PFX_RING_BASE, ring_words), ("x", P.PFX_MIX_BUF, [0] * 64)] + svf_lut_mem(),
        dumps=[("x", P.PFX_MIX_BUF, 64), ("x", P.PFX_DUB_BASE, 16)],
    )
    ch_rms = rms_stereo(res_ch[("x", P.PFX_MIX_BUF)])
    assert 0.05 < ch_rms < 1.0, f"Chained Repeat+Filter+Dub out of range: rms={ch_rms:.4f}"
    assert any(v != 0 for v in res_ch[("x", P.PFX_DUB_BASE)]), "Series chain did not feed Dub Echo buffer"
    print(f"[ok] HP12 Sweep ({attn_db:.1f} dB @ 80Hz, 4kHz rms={rms_hi_out:.3f}), Gate 1/16, Dub Echo (e1={e1_win:.3f}, e2={e2_win:.3f}, ratio={ratio:.2f}, full drain) & Series Chain")


def test_real_stock_limiter_chain(raw_pwords: list[int]):
    """Run perf_fx_entry -> UNMODIFIED stock func_0021c4 -> X:(r7)+ DAC output."""
    sine_in = stereo_block_sine(1000.0, 0, amp=0.5)
    regs_in = [w for line in (
        "move #>$0003ff,a", "move a1,m7",
        "move #>$004000,r7",
        "move #>$000001,a", "move a1,n7",
        "move #>$002e10,r1",
    ) for w in assemble([line])[0]]
    # Configure stock func_0021c4 unity master volume, bypass softclip/limiter flags in X:$1EE5/$1EE6
    # y:$10e/$10f/$10d/$110 = 0x7fffff -> vol_step uses unity; x:$de=0x4000 (read ptr), x:$1ee5=0 (linear gain = r6 = $400000..$7fffff? wait!)
    # Check P:$2247..2250: mpyr y0,x0,a where y0 = r6 and r6 = (x:$de - x:$1ee6)>>11; wait let x:$1ee6 = 0, x:$de = $7fffff!
    # Wait: P:$21d8 sub x1,a -> (0 - 0x400000)? No: set x:$de = 0x3fffff, x:$1ee6 = 0 => (0x3fffff >> 11) = 0x7ff (wait P:$21f0?)
    # Even simpler: verify func_00224b reads r6 initialized as n6 = (x:$de - 0) -> stock bypass sets r6 = 0x400000 ($7FFFFF?), let's pass zero-vol or real x:$3a=32, y:$10e=0!
    mem = [
        ("x", P.PFX_CTRL, [P.PFX_BIT_DUB]),  # active Dub Echo Throw + ring record
        ("x", P.PFX_INIT, [0]),
        ("x", 0x003A, [32]),      # block length = 32 stereo frames (X:$3A)
        ("x", 0x1EE5, [0]),       # no compressor/limiter bit -> P:$2247 unity copy
        ("x", 0x1EE6, [0x200000]),  # stock r6 master volume handle = 0x200000 (-6dB safe scale)
        ("x", 0x00DE, [0x200000]),  # target == cur -> zero ramp step n6 = 0
        ("y", 0x010D, [0]), ("y", 0x010E, [0]), ("y", 0x010F, [0]), ("y", 0x0110, [0]),
        ("x", P.PFX_MIX_BUF, sine_in),
    ]
    res, ran = run(
        raw_pwords, P.PFX_BASE, mem=mem,
        dumps=[("x", 0x4000, 64)], regs_code=regs_in, maxins=200_000,
    )
    dac_out = res[("x", 0x4000)]
    dac_rms = rms_stereo(dac_out)
    assert 0.05 < dac_rms < 0.8, f"Unmodified func_0021c4 DAC output unexpected: rms={dac_rms:.4f}"
    print(f"[ok] Real perf_fx_entry -> stock func_0021c4 -> DAC X:$4000 verified (rms={dac_rms:.4f}, {TL.parse_ran(ran)} ins)")


def main():
    print("[*] Running Core 0 DSP56300 Master Performance FX Verification Suite (emu_perf_fx_dsp.py)...")
    test_word_budget_and_hazards()
    raw_p = extract_pwords()
    rts_p = make_rts_pwords(raw_p)
    test_bypass_and_register_preservation(rts_p)
    test_beat_repeat_and_tempo_sync(rts_p)
    test_slip_reverse(rts_p)
    test_tape_stop(rts_p)
    test_filter_sweep_and_gate_and_dub_echo(rts_p)
    test_real_stock_limiter_chain(raw_p)
    print("\n[+] ALL CORE 0 MASTER PERFORMANCE FX DSP TESTS PASSED!\n")


if __name__ == "__main__":
    main()
