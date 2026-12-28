"""Pack a stereo PCM16 block into 43 DSP words in 24-bit arithmetic mode."""
from __future__ import annotations

BASE = 0x3A60
MIX = 0x2E10
# Relocated cleanly above Perf FX ($3700..$372F) and Drum SE ($3730..$3739).
SAVE = 0x3740
NEXT = 0x3741
OVERRUN = 0x3742
SAVE_R0 = 0x3743
SAVE_M0 = 0x3744
SAVE_N1 = 0x3745
SAVE_A2 = 0x3746
TEMP = 0x3747
SAVE_A1 = 0x3748
RUN = 0x3749
IDLE = 0x374A
SAVE_SR = 0x374B
SAVE_M1 = 0x374C
SAVE_A0 = 0x374D
GAIN = 0x374E
SAVE_Y1 = 0x374F
TOKEN = 0x5A6C
LATCH = BASE - 1
PAYLOAD_WORDS = 43
STRIDE = PAYLOAD_WORDS + 1  # 44 words per slot (43 payload + 1 ready flag)
SLOTS = tuple(0x3750 + i * STRIDE for i in range(23)) + tuple(0x3C10 + i * STRIDE for i in range(5))
READY = tuple(s + PAYLOAD_WORDS for s in SLOTS)
SLOT = SLOTS


def generate(indexed_slots=SLOTS, base: int = BASE):
    """Compact 349-word loopified DSP56300 stereo PCM16 packer for all 28 slots.

    Preserves the exact upstream zero-X-write, zero-SR-touch latch & 24-bit token
    guard, saves/restores A2:A1:A0, R0, M0, M1, N1, X0, and SR losslessly, never
    touches R7/N7/M7, and keeps a trailing NOP at every DO-loop LA.
    """
    slots = SLOT if indexed_slots is None else tuple(indexed_slots)
    if slots != SLOTS:
        raise ValueError("compact packer requires the standard 28-slot ring layout")
    latch = base - 1
    code = []
    labels = {}
    refs = []  # (pos, label, delta)

    def emit(*args):
        for x in args:
            if isinstance(x, tuple):
                refs.append((len(code), x[0], x[1]))
                code.append(0)
            elif isinstance(x, str):
                refs.append((len(code), x, 0))
                code.append(0)
            else:
                code.append(x)

    def mark(key):
        labels[key] = base + len(code)

    # 1. Exact upstream zero-X-write, zero-SR-touch latch & token guard
    emit(0x07F091, latch, 0, 0, 0x0AD120, "armed")
    emit(0x61F000, RUN, 0, 0)
    for bit in range(24):
        emit(0x0AD120 + bit, "resume")
    emit(0x61F400, 1, 0, 0, 0x077091, latch, 0, 0, 0x0AF080, "resume")

    mark("armed")
    emit(0x61F000, RUN, 0, 0)
    for bit in range(1, 24):
        emit((0x0AD100 if TOKEN & (1 << bit) else 0x0AD120) + bit, "resume")

    emit(0x447000, SAVE)                         # move x0,x:SAVE
    emit(0x44F000, RUN, 0, 0x0AC420, "enabled")  # move x:RUN,x0; nop; jset #0,x0,enabled

    # 2. Idle handshake: publish SAVE_SR, clear all 28 ready flags, NEXT, OVERRUN, set IDLE=1
    emit(0x057039, SAVE_SR)                      # movec sr,x:SAVE_SR
    emit(0x057021, SAVE_M1)                      # move m1,x:SAVE_M1
    emit(0x717000, SAVE_N1)                      # move n1,x:SAVE_N1
    emit(0x05F421, 0xFFFFFF)                     # move #>$ffffff,m1
    emit(0x392C00)                               # move #44,n1
    emit(0x44F400, 0)                            # move #>0,x0
    emit(0x61F400, 0x3750 + PAYLOAD_WORDS, 0)    # move #>$3750+43,r1; nop
    emit(0x061780, ("clr_w0", -1))               # do #23,clr_w0
    emit(0x444900, 0)                            # move x0,x:(r1)+n1; nop
    mark("clr_w0")
    emit(0x61F400, 0x3C10 + PAYLOAD_WORDS, 0)    # move #>$3c10+43,r1; nop
    emit(0x060580, ("clr_w1", -1))               # do #5,clr_w1
    emit(0x444900, 0)                            # move x0,x:(r1)+n1; nop
    mark("clr_w1")
    emit(0x447000, NEXT)                         # move x0,x:NEXT
    emit(0x447000, OVERRUN)                      # move x0,x:OVERRUN
    emit(0x447000, SAVE_Y1)                      # move x0,x:SAVE_Y1
    emit(0x71F000, SAVE_N1)                      # move x:SAVE_N1,n1
    emit(0x05F021, SAVE_M1)                      # move x:SAVE_M1,m1
    emit(0x05F039, SAVE_SR, 0, 0)                # movec x:SAVE_SR,sr; nop; nop
    emit(0x44F400, 1, 0x447000, IDLE)            # move #>1,x0; move x0,x:IDLE
    emit(0x0AF080, "exit")                       # jmp exit

    # 3. Streaming: IDLE=0, save full caller state, compute slot ptr, check ready, pack via DO #21
    mark("enabled")
    emit(0x44F400, 0, 0x447000, IDLE)            # move #>0,x0; move x0,x:IDLE
    emit(0x057039, SAVE_SR)                      # movec sr,x:SAVE_SR
    emit(0x527000, SAVE_A2)                      # move a2,x:SAVE_A2
    emit(0x547000, SAVE_A1)                      # move a1,x:SAVE_A1
    emit(0x507000, SAVE_A0)                      # move a0,x:SAVE_A0
    emit(0x607000, SAVE_R0)                      # move r0,x:SAVE_R0
    emit(0x057020, SAVE_M0)                      # move m0,x:SAVE_M0
    emit(0x057021, SAVE_M1)                      # move m1,x:SAVE_M1
    emit(0x717000, SAVE_N1)                      # move n1,x:SAVE_N1
    emit(0x477000, SAVE_Y1)                      # move y1,x:SAVE_Y1
    emit(0x05F420, 0xFFFFFF)                     # move #>$ffffff,m0
    emit(0x05F421, 0xFFFFFF)                     # move #>$ffffff,m1
    emit(0x392C00)                               # move #44,n1

    # Slot base r1 from NEXT (0..22 -> $3750 + next*44; 23..27 -> $3C10 + (next-23)*44)
    emit(0x56F000, NEXT)                                     # move x:NEXT,a (sign-ext a2, zero a0)
    emit(0x44F400, 28, 0x200045, 0x0AF0A1, "slot_busy")      # cmp #>28,a; jge slot_busy
    emit(0x200003, 0x0AF0A9, "slot_busy")                    # tst a; jlt slot_busy
    emit(0x44F400, 23, 0x200045, 0x0AF0A1, "win1_slot")      # cmp #>23,a; jge win1_slot
    emit(0x61F400, 0x3750)                                   # move #>$3750,r1
    emit(0x200003, 0x0AF0AA, "slot_ready")                   # tst a; jeq slot_ready
    emit(0x06CC00, ("step_w0", -1))                          # do a1,step_w0
    emit(0x204900, 0)                                        # move (r1)+n1; nop
    mark("step_w0")
    emit(0x0AF080, "slot_ready")

    mark("win1_slot")
    emit(0x200044)                                           # sub x0,a
    emit(0x61F400, 0x3C10)                                   # move #>$3c10,r1
    emit(0x200003, 0x0AF0AA, "slot_ready")                   # tst a; jeq slot_ready
    emit(0x06CC00, ("step_w1", -1))                          # do a1,step_w1
    emit(0x204900, 0)                                        # move (r1)+n1; nop
    mark("step_w1")

    mark("slot_ready")
    emit(0x392B00, 0)                                        # move #43,n1; nop
    emit(0x44E900, 0, 0x0AC420, "slot_busy")                 # move x:(r1+n1),x0; nop; jset #0,x0,slot_busy

    # Advance NEXT = (NEXT + 1) % 28
    emit(0x56F000, NEXT)                                     # move x:NEXT,a
    emit(0x44F400, 1, 0x200040)                              # move #>1,x0; add x0,a
    emit(0x44F400, 28, 0x200045, 0x0AF0A9, "next_ok")        # move #>28,x0; cmp x0,a; jlt next_ok
    emit(0x200013)                                           # clr a
    mark("next_ok")
    emit(0x547000, NEXT)                                     # move a1,x:NEXT

    # Optional +12 dB (4x) Q23 pre-pack gain with 56-bit hardware saturation (standalone resampler only).
    emit(0x47F400, 0)                                        # move #>0,y1
    emit(0x44F000, GAIN, 0, 0x0AC400, "gain_ok")             # move x:GAIN,x0; nop; jclr #0,x0,gain_ok
    emit(0x47F400, 2)                                        # move #>2,y1 (+12 dB in 56-bit Q23)
    mark("gain_ok")

    # Pack 64 Q23 samples from X:MIX into 43 words at X:(r1)+, then write ready=1 at X:(r1)
    emit(0x200013)                                           # clr a (zero a2/a0 cleanly)
    emit(0x60F400, MIX, 0)                                   # move #>MIX,r0; nop
    emit(0x061580, ("pack_end", -1))                         # do #21,pack_end
    emit(0x0A70CE, 1, 0x0C1E4E, 0x21C400, 0x208C00)          # move x:(r0+1),a; asl y1,a,a; move a,x0; move x0,a1
    emit(0x0C1EE0)                                           # lsr #16,a
    emit(0x547000, TEMP)                                     # move a1,x:TEMP
    emit(0x56D800, 0x0C1E4E, 0x21C400, 0x208C00)             # move x:(r0)+,a; asl y1,a,a; move a,x0; move x0,a1
    emit(0x0C1ED0, 0x0C1E90)                                 # lsr #8,a; lsl #8,a
    emit(0x44F000, TEMP, 0, 0x200042)                        # move x:TEMP,x0; nop; or x0,a
    emit(0x545900)                                           # move a1,x:(r1)+
    emit(0x0A70CE, 1, 0x0C1E4E, 0x21C400, 0x208C00)          # move x:(r0+1),a; asl y1,a,a; move a,x0; move x0,a1
    emit(0x0C1ED0)                                           # lsr #8,a
    emit(0x547000, TEMP)                                     # move a1,x:TEMP
    emit(0x56D800, 0x0C1E4E, 0x21C400, 0x208C00)             # move x:(r0)+,a; asl y1,a,a; move a,x0; move x0,a1
    emit(0x0C1ED0, 0x0C1EA0)                                 # lsr #8,a; lsl #16,a
    emit(0x44F000, TEMP, 0, 0x200042)                        # move x:TEMP,x0; nop; or x0,a
    emit(0x545900)                                           # move a1,x:(r1)+
    emit(0x205800, 0)                                        # move (r0)+; nop
    mark("pack_end")
    emit(0x56E000, 0x0C1E4E, 0x21C400, 0x208C00)             # move x:(r0),a (sample 63); asl y1,a,a; move a,x0; move x0,a1
    emit(0x0C1ED0, 0x0C1E90)                                 # lsr #8,a; lsl #8,a
    emit(0x545900)                                           # move a1,x:(r1)+
    emit(0x44F400, 1, 0, 0x446100)                           # move #>1,x0; nop; move x0,x:(r1)
    emit(0x0AF080, "restore_done")

    mark("slot_busy")
    emit(0x44F400, 1, 0x447000, OVERRUN)                     # move #>1,x0; move x0,x:OVERRUN

    mark("restore_done")
    emit(0x47F000, SAVE_Y1)                                  # move x:SAVE_Y1,y1
    emit(0x71F000, SAVE_N1)                                  # move x:SAVE_N1,n1
    emit(0x05F021, SAVE_M1)                                  # move x:SAVE_M1,m1
    emit(0x05F020, SAVE_M0)                                  # move x:SAVE_M0,m0
    emit(0x60F000, SAVE_R0)                                  # move x:SAVE_R0,r0
    emit(0x52F000, SAVE_A2)                                  # move x:SAVE_A2,a2
    emit(0x54F000, SAVE_A1)                                  # move x:SAVE_A1,a1
    emit(0x50F000, SAVE_A0)                                  # move x:SAVE_A0,a0
    emit(0x05F039, SAVE_SR, 0, 0)                            # movec x:SAVE_SR,sr; nop; nop

    mark("exit")
    emit(0x44F000, SAVE)                                     # move x:SAVE,x0
    mark("resume")
    emit(0x61F400, MIX, 0x00000C)                            # move #>MIX,r1; rts

    for pos, label, delta in refs:
        code[pos] = labels[label] + delta
    assert len(code) == 349, f"Unexpected compact packer size: {len(code)}"
    assert base + len(code) <= 0x4000
    return code
