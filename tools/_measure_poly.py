import math, sys
sys.path.insert(0, 'tools')
import emu_warps_dsp as E
import warps_dsp as W

def inc(n):
    return int(round(440.0 * 2**((n-69)/12) / 48000.0 * (1 << 24)))

pwords, labels = E.load_pwords()

def meas(algo, notes, nblk=48, **kw):
    vs = [E.voice_mem(i, trig=1, gate=1, inc=inc(n), vel=0x680000, key_semi=n << 15)
          for i, n in enumerate(notes)]
    m = E.base_mailbox(algo=algo, timbre=0x580000, fb_width=0x380000, **kw) + vs
    L, R = E.run_blocks(pwords, labels, m, nblk=nblk)
    # ignore first 8 blocks (attack/settle)
    L, R = L[256:], R[256:]
    return E.rms(L), E.peak(L), E.rms(R), E.peak(R)

for algo in range(8):
    s = meas(algo, [60])
    c = meas(algo, [60, 64, 67])
    print(f"algo {algo}: single rms={s[0]:.3f} pk={s[1]:.3f} | chord rms={c[0]:.3f} pk={c[1]:.3f} | chord/single={c[0]/max(s[0],1e-9):.2f}")
