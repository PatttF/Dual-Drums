"""Step-probe: run the mode-7 arithmetic sequence one WHOLE instruction at a
time, dumping a/a1 after each step via direct stores to X:$3000/$3001.

Fixes: dump key is ('x', addr) lowercase; dump range starts at the store addr.
Also tests whether x0/x1 immediate moves actually work in dsptool."""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from dspemu import run

STEPS = [
    ("move #>1,x0",        [0x44F400, 0x000001]),
    ("move #>4,x1",        [0x45F400, 0x000004]),
    ("mpy x1,x0,a",        [0x2000A0]),
    ("move a,x:>$3000",    [0x567000, 0x003000]),
    ("move a1,x:>$3001",   [0x547000, 0x003001]),
    ("asl #>17,a,a",       [0x0C1D2E]),
    ("move a,x:>$3002",    [0x567000, 0x003002]),
    ("move a1,x:>$3003",   [0x547000, 0x003003]),
    ("add #>1d8d,a",       [0x0140C0, 0x001D8D]),
    ("move a,x:>$3004",    [0x567000, 0x003004]),
    ("move a1,x:>$3005",   [0x547000, 0x003005]),
]

fmt = lambda ws: " ".join(w if isinstance(w, str) else "%06x" % w for w in ws)
prog = []
for name, ws in STEPS:
    prog.extend(ws)
    # dump the 6 store slots after each step
    res, ran = run(prog, 0, dumps=[("X", 0x3000, 6)], maxins=10000)
    vals = res.get(("x", 0x3000), ["???"] * 6)
    # vals = [X:3000..3005]; only slots written so far are meaningful
    written = min(len(prog) // 2, 6)  # rough
    print("after %-20s  mem=%s" % (name, fmt(vals)))

# Also: verify x0/x1 immediate moves land correctly (use assembler, not guesses)
from dspasm_cache import assemble
def asm(lines):
    return [w for ws in assemble(lines) for w in ws]

print("\n== x0/x1 verify ==")
res, ran = run(asm(["move #>$3,x0", "move #>$5,x1",
                    "move x0,x:>$3010", "move x1,x:>$3011"]),
               0, dumps=[("X", 0x3010, 2)], maxins=1000)
print("x0/x1 stored:", fmt(res.get(("x", 0x3010), ["???"])))

# Verify mpy result directly: set x0=3, x1=5, mpy, store a
print("\n== mpy verify x0=3 x1=5 ==")
res, ran = run(asm(["move #>$3,x0", "move #>$5,x1", "mpy x1,x0,a",
                    "move a,x:>$3020", "move a1,x:>$3021"]),
               0, dumps=[("X", 0x3020, 2)], maxins=1000)
print("mpy 3*5 -> a/a1:", fmt(res.get(("x", 0x3020), ["???"])))

# And mpy with raw firmware words (same operands, bypass assembler for the mpy)
print("\n== mpy verify raw 2000a0 ==")
res, ran = run(asm(["move #>$3,x0", "move #>$5,x1"]) + [0x2000A0] +
               asm(["move a,x:>$3030", "move a1,x:>$3031"]),
               0, dumps=[("X", 0x3030, 2)], maxins=1000)
print("raw mpy 3*5 -> a/a1:", fmt(res.get(("x", 0x3030), ["???"])))