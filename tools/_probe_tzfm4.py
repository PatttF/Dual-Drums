"""TZFM audit v4: dump Y_MOD_L, Y_CAR_L and the per-voice phase (WV_PH0) each
block to characterize the FM modulator signal precisely.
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
NBLK = 12

def inc(n):
    return int(round(440.0 * 2**((n-69)/12) / 48000.0 * (1 << 24)))

# find WV_PH0 offset
import re
src = open(os.path.join(os.path.dirname(__file__), "warps_dsp.py")).read()
m = re.search(r"WV_PH0\s*=\s*(\d+)", src)
ph0_off = int(m.group(1)) if m else None
print("WV_PH0 offset:", ph0_off, " WV_PREV_FB:", W.WV_PREV_FB)

tz_base = len(pwords)
a2 = D.Asm(tz_base)
def e2(*lines):
    for s in lines:
        for ws in assemble([s]):
            a2.emit(ws)
Lb2 = a2.label
vbase = W.WARPS_VOICES_BASE
CAP_X = 0x3F10

Lb2("tzcap")
e2(f"move #>${CAP_Y_BASE:x},a", f"move a,x:>${E.CAP_PTR_ADDR:x}")
Lb2("tz_loop")
e2(f"move x:>${E.CAP_CNT_ADDR:x},a", "tst a")
a2.emit(W.J("le"), "tz_done")
e2("sub #>1,a", f"move a,x:>${E.CAP_CNT_ADDR:x}")
a2.emit(D.jsr, labels["warps_entry"])
# dump voice0 WV_PH0 and WV_PREV_FB into X:$3F10/$3F11
e2(f"move x:>{vbase + ph0_off},x0", f"move x0,x:>${CAP_X:x}")
e2(f"move x:>{vbase + W.WV_PREV_FB},x0", f"move x0,x:>${CAP_X+1:x}")
# copy Y_MOD_L then Y_CAR_L (32 each) into capture
e2(f"move #>${W.Y_MOD_L:x},r0", f"move x:>${E.CAP_PTR_ADDR:x},r1", "nop")
a2.emit(W.do_imm(32), "tz_cp")
e2("move y:(r0)+,a")
Lb2("tz_cp"); e2("move a,y:(r1)+")
e2(f"move #>${W.Y_CAR_L:x},r0", f"move x:>${E.CAP_PTR_ADDR:x},r1", "nop")
a2.emit(W.do_imm(32), "tz_cp2")
e2("move y:(r0)+,a")
Lb2("tz_cp2"); e2("move a,y:(r1)+")
e2("move r1,a", f"add #>64,a", f"move a,x:>${E.CAP_PTR_ADDR:x}")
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
             dumps=[("y", CAP_Y_BASE, NBLK * 64), ("x", CAP_X, 2)])

def s24(v):
    v &= 0xFFFFFF
    return v - (1 << 24) if v & 0x800000 else v

raw = res[("y", CAP_Y_BASE)]
mods = [s24(raw[i * 64 + j]) for i in range(NBLK) for j in range(32)]
cars = [s24(raw[i * 64 + 32 + j]) for i in range(NBLK) for j in range(32)]

sr = 48000
def zc_freq(xs):
    n = len(xs)
    zc = sum(1 for i in range(n-1) if (xs[i] < 0) != (xs[i+1] < 0))
    return round(zc / 2 * sr / n, 1)

print("MOD: peak=%d maxdiff=%d freq~%sHz" % (
    max(abs(x) for x in mods), max(abs(mods[i+1]-mods[i]) for i in range(len(mods)-1)), zc_freq(mods)))
print("CAR: peak=%d maxdiff=%d freq~%sHz" % (
    max(abs(x) for x in cars), max(abs(cars[i+1]-cars[i]) for i in range(len(cars)-1)), zc_freq(cars)))
print("MOD samples:", mods[64:96])
print("CAR samples:", cars[64:96])