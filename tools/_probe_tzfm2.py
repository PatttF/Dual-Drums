"""Decisive probe: DSP56300 accumulator overflow semantics via dsptool.

Tests exactly what happens to `a` after mpy of large values + asl, and what
`move a,x0` / `move a1,b` extract. This determines whether the TZFM phase
modulation term wraps (audible glitch) or saturates (graceful).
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
st = lambda reg, addr: e(f"move {reg},x:>${addr:x}")

# T1: product that needs 43 bits, NO shift. What is in a / a1?
L("t1")
e("move #>$7FFFFF,y0")   # 8388607
e("move #>$100000,x0")   # 1048576
e("clr a")
e("mpy y0,x0,a")         # a = 0x7FFFFF00000 = 8,796,091,973,632 (needs 43 bits)
st("a", 0x3F00)          # low 24 bits of acc
e("move a1,b")
st("b", 0x3F01)          # high part

# T2: same but asl #4 (the TZFM mod-index path)
L("t2")
e("move #>$7FFFFF,y0")
e("move #>$100000,x0")
e("clr a")
e("mpy y0,x0,a")
e("asl #4,a,a")
st("a", 0x3F02)
e("move a1,b")
st("b", 0x3F03)

# T3: moderate values that SHOULD fit (sanity): Q23 * Q20 where result < 2^24
L("t3")
e("move #>$001000,y0")   # 4096 (0.00195 in Q23... small)
e("move #>$100000,x0")   # 1.0 Q20
e("clr a")
e("mpy y0,x0,a")         # = 4096*1048576 = 0x40000000 (31 bits) -> still big
st("a", 0x3F04)
e("move a1,b")
st("b", 0x3F05)

# T4: tiny values, result fits in 24 bits
L("t4")
e("move #>$000010,y0")   # 16
e("move #>$100000,x0")   # 1.0 Q20
e("clr a")
e("mpy y0,x0,a")         # = 16*1048576 = 0x1000000 (25 bits) -> just over
st("a", 0x3F06)
e("move a1,b")
st("b", 0x3F07)

# T5: result exactly fits 24 bits: 8 * 1048576 = 0x800000 (24 bits)
L("t5")
e("move #>$000008,y0")   # 8
e("move #>$100000,x0")
e("clr a")
e("mpy y0,x0,a")         # = 8388608 = 0x800000 (fits as -8388608 signed? no, +8388608 overflows 24-bit signed max 8388607)
st("a", 0x3F08)
e("move a1,b")
st("b", 0x3F09)

# T6: 7 * 1048576 = 0x700000 fits comfortably
L("t6")
e("move #>$000007,y0")
e("move #>$100000,x0")
e("clr a")
e("mpy y0,x0,a")         # = 7340024 = 0x700000
st("a", 0x3F0A)
e("move a1,b")
st("b", 0x3F0B)

a.emit(D.RTS)
words, _ = a.assemble()
flat = []
for w in words:
    if isinstance(w, (list, tuple)): flat.extend(w)
    else: flat.append(w)
words = [0] * BASE + flat

res, ran = run(words, call=BASE, mem=[("x", 0x3F00, [0]*12)], maxins=5000,
               dumps=[("x", 0x3F00, 12)])
X = res.get(("x", 0x3F00), [])

def s24(v):
    v &= 0xFFFFFF
    return v - (1 << 24) if v & 0x800000 else v

print("ran:", ran)
rows = [
    ("T1 mpy(7FFFFF,100000) no shift", 0, 1),
    ("T2 ...<<4", 2, 3),
    ("T3 mpy(1000,100000)", 4, 5),
    ("T4 mpy(16,100000)", 6, 7),
    ("T5 mpy(8,100000)", 8, 9),
    ("T6 mpy(7,100000)", 10, 11),
]
for name, lo, hi in rows:
    print(f"{name:34s} a(low)={hex(X[lo]) if lo<len(X) else '?':>9s} ({s24(X[lo]) if lo<len(X) else 0:>10d})  a1(high)={hex(X[hi]) if hi<len(X) else '?':>9s}")

# Reference values
print()
print("Reference: 7FFFFF*100000 =", hex(0x7FFFFF*0x100000), "=", 0x7FFFFF*0x100000)
print("  <<4 =", hex(0x7FFFFF*0x100000<<4))
print("  low24 of product =", hex((0x7FFFFF*0x100000)&0xFFFFFF))
print("  high part (>>24) =", hex((0x7FFFFF*0x100000)>>24))