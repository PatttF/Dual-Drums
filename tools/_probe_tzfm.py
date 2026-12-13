"""Probe DSP56300 (dsptool) semantics for the TZFM audit:

Q1: mpy Q23*Q20 (43-bit product) then asl #4 -> what lands in a? (acc saturation?)
Q2: move a,x0 with |a| > 2^23 -> wrap or saturate?
Q3: The exact TZFM sequence from warps_dsp.py lines 627-633 with preset-like values.

Results stored at X:$3F00.. and Y:$3F00..; dumped after run.
"""
import sys, os
sys.path.insert(0, os.path.dirname(__file__))
import dsp56 as D
from dspasm_cache import assemble
from dspemu import run

BASE = 0x100
a = D.Asm(BASE)

def e(*lines):
    for s in lines:
        a.emit(assemble([s]))

L = a.label
ld = lambda addr, reg="a": e(f"move x:>${addr:x},{reg}")
st = lambda reg, addr: e(f"move {reg},x:>${addr:x}")

# ---- Q1/Q2: mpy big * big, asl #4, move a,x0 ----
L("q1")
e("move #>$7FFFFF,y0")      # Q23 max = 8388607
e("move #>$100000,x0")      # 1.0 Q20 = 1048576
e("clr a")
e("mpy y0,x0,a")            # product = 0x7FFFFF00000 (43 bits)
e("asl #4,a,a")             # <<4 -> 47 bits needed; acc 36-bit
e("move a,x0")              # x0 = ?
e("move a,y0")              # y0 = same low word
e("move a1,y1")             # y1 = high part of acc
st("x0", 0x3F00)
st("y0", 0x3F01)
st("y1", 0x3F02)

# ---- Q2b: negative side ----
L("q2")
e("move #>$800000,y0")      # -8388608 (Q23 min)
e("move #>$100000,x0")      # 1.0 Q20
e("clr a")
e("mpy y0,x0,a")            # product = -0x80000000000 (43 bits neg)
e("asl #4,a,a")
e("move a,x0")
st("x0", 0x3F03)

# ---- Q3: exact TZFM sequence, preset-like values ----
# WX_TMP4 = timbre-ish mod env Q23, say $200000 (0.25)
# osc2_s = x0 Q20 sine, say $100000 (1.0)
# W_SHAPE1 = 36/127*0x7FFFFF = $244890
# WV_PREV_FB = previous sine output Q20, say $080000 (0.5)
L("q3")
e("move #>$200000,y0")          # WX_TMP4 stand-in = 0.25 Q23
e("move y0,x0")                 # keep for reference
e("move #>$100000,x0")          # osc2_s = 1.0 Q20
e("clr a")
e("mpy y0,x0,a")                # mod index product
e("asl #4,a,a")
e("move a1,b")                  # b = high part of shifted acc
e("move #>$080000,y0")          # WV_PREV_FB stand-in = 0.5 Q20
e("move y0,x0")
e("move #>$244890,y0")          # W_SHAPE1 = 36/127 Q23
e("clr a")
e("mpy y0,x0,a")                # fb product
e("asl #2,a,a")
e("move a1,x0")                 # x0 = high part (what feeds phase add)
st("x0", 0x3F04)
st("b", 0x3F05)

# ---- Q4: what does asl do to an already-saturated acc? and move a1,b ----
L("q4")
e("move #>$7FFFFF,y0")
e("move #>$FFFFFF,x0")          # x0 = -1 (24-bit signed)
e("clr a")
e("mpy y0,x0,a")                # product = -0x7FFFFF ~ -8.4M (24 bits, fits)
e("asl #4,a,a")                 # <<4 -> 28 bits, fits in 36-bit acc
e("move a1,b")                  # b = high part
st("b", 0x3F06)

# end: return to stub
a.emit(D.RTS)

words, lbls = a.assemble()
# flatten nested lists from emit(assemble([s]))
flat = []
for w in words:
    if isinstance(w, (list, tuple)):
        flat.extend(w)
    else:
        flat.append(w)
# pad so code lands at BASE within the P image (LOADP starts at 0)
words = [0] * BASE + flat

# Memory image: stub at P:$7000 that jsr's to q1 then stops.
# We'll run from PC=BASE directly with a STOP after the code.
STOP = BASE + len(words) + 4
mem = [
    ("x", 0x3F00, [0] * 8),
]
res, ran = run(words, call=BASE, mem=mem, maxins=2000,
               dumps=[("x", 0x3F00, 8), ("y", 0x3F00, 8), ("p", BASE, len(flat))])

print("ran:", ran)
print("P words at BASE:", [hex(w & 0xFFFFFF) for w in res.get(("p", BASE), [])][:40])
X = res.get(("x", 0x3F00), [])
Y = res.get(("y", 0x3F00), [])
print("X:$3F00.. :", [hex(v & 0xFFFFFF) for v in X])
print("Y:$3F00.. :", [hex(v & 0xFFFFFF) for v in Y])

# Interpretation helpers
def s24(v):
    v &= 0xFFFFFF
    return v - (1 << 24) if v & 0x800000 else v

print()
print("Q1 mpy(Q23max=$7FFFFF, Q20 $100000)<<4 :")
print("  x0 low word :", hex(X[0]), "=", s24(X[0]))
print("  y1 high part:", hex(Y[2] if len(Y)>2 else res[('y',0x3F02)][0] if ('y',0x3F02) in res else '?'))
# a1 stored to Y:$3F02 via st("y1",0x3F02) -> but st writes to X space! check: st = move reg,x:>addr
print("  (a1 went to X:$3F02):", hex(X[2]))
print("Q2 negative mpy<<4:")
print("  x0 :", hex(X[3]), "=", s24(X[3]))
print("Q3 TZFM fb: x0(high of fb<<2) =", hex(X[4]), " b(mod index high) =", hex(X[5]))
print("Q4 small neg mpy<<4: b =", hex(X[6]))