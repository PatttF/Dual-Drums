"""TZFM audit v3: dump Y_MOD_L AND the per-voice state (WV_PREV_FB, WV_PH0)
each block to see exactly what the feedback term does. Also compare against a
Python model of the same math with wrap vs saturate semantics.
"""
import sys, os
sys.path.insert(0, os.path.dirname(__file__))
import dsp56 as D
from dspasm_cache import assemble
from dspemu import run
import emu_warps_dsp as E
import warps_dsp as W

pwords, labels = E.load_pwords()
CAP_Y_BASE = 0x4000
CAP_X_BASE = 0x3F10   # spare X space for state dumps

def inc(n):
    return int(round(440.0 * 2**((n-69)/12) / 48000.0 * (1 << 24)))

NBLK = 12
# voice 0 at WARPS_VOICES_BASE + 0
vbase = W.WARPS_VOICES_BASE

tz_base = len(pwords)
a2 = D.Asm(tz_base)
def e2(*lines):
    for s in lines:
        for ws in assemble([s]):
            a2.emit(ws)
Lb2 = a2.label
Lb2("tzcap")
e2(f"move #>${CAP_Y_BASE:x},a", f"move a,x:>${E.CAP_PTR_ADDR:x}")
Lb2("tz_loop")
e2(f"move x:>${E.CAP_CNT_ADDR:x},a", "tst a")
a2.emit(W.J("le"), "tz_done")
e2("sub #>1,a", f"move a,x:>${E.CAP_CNT_ADDR:x}")
a2.emit(D.jsr, labels["warps_entry"])
# dump voice0 state: WV_PREV_FB (offset 15), WV_PH0 (offset ?)
e2(f"move x:>{vbase + W.WV_PREV_FB},x0", f"move x0,x:>${CAP_X_BASE:x}")
e2(f"move #>${W.Y_MOD_L:x},r0", f"move x:>${E.CAP_PTR_ADDR:x},r1", "nop")
a2.emit(W.do_imm(32), "tz_cp")
e2("move y:(r0)+,a")
Lb2("tz_cp"); e2("move a,y:(r1)+")
e2("move r1,a", f"add #>32,a", f"move a,x:>${E.CAP_PTR_ADDR:x}")
a2.emit(W.J("al"), "tz_loop")
Lb2("tz_done")
a2.emit(D.RTS)
words2, _ = a2.assemble()
flat2 = []
for w in words2:
    if isinstance(w, (list, tuple)): flat2.extend(w)
    else: flat2.append(w)
pwords2 = list(pwords) + flat2

vs = [E.voice_mem(0, trig=1, gate=1, inc=inc(60), vel=0x680000, key_semi=60 << 15)]
mem = E.lut_mems() + E.base_mailbox(algo=2, timbre=0x580000, fb_width=0x380000) + vs \
    + [("x", E.CAP_CNT_ADDR, [NBLK]), ("x", E.CAP_PTR_ADDR, [CAP_Y_BASE])]
res, _ = run(pwords2, call=tz_base, mem=mem, maxins=5_000_000,
             dumps=[("y", CAP_Y_BASE, NBLK * 32), ("x", CAP_X_BASE, 4)])

def s24(v):
    v &= 0xFFFFFF
    return v - (1 << 24) if v & 0x800000 else v

raw = res[("y", CAP_Y_BASE)]
mods = [s24(raw[i * 32 + j]) for i in range(NBLK) for j in range(32)]
ss = mods[32:]
d = max(abs(ss[i+1] - ss[i]) for i in range(len(ss) - 1))
print(f"Y_MOD_L steady: peak={max(abs(x) for x in ss)}, maxdiff={d}")
print("samples 32..72:", ss[32:72])
prev = res.get(("x", CAP_X_BASE), [])
print("WV_PREV_FB dumps:", [hex(v & 0xFFFFFF) for v in prev])

# Python reference: same math, wrap semantics (acc wraps at 36 bits? use mod 2^36)
# inc=60 -> phase increment per sample. WV_PH0 accumulates b each block? No — per sample.
# Too complex to model exactly; instead check: is Y_MOD_L a clean sine at ~261Hz?
import math
sr = 48000
n = len(ss)
# find dominant freq via zero crossings
zc = [i for i in range(n-1) if (ss[i] < 0) != (ss[i+1] < 0)]
print("zero crossings:", len(zc), "implied freq ~", round(len(zc)/2/(n/sr), 1), "Hz")