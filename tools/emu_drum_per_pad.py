#!/usr/bin/env python3
"""End-to-end Unicorn Cortex-M7 verification for Per-Pad, Per-Track Drum 1-4 Parameters.

Tests BOTH Warps (W*) and Stock-S1 (S*) variants:
  1. Independent 7 params (Vol, Pitch, Decay, Dist, EQ, Start, End) per pad on Drum 1
  2. Independent tracks on the same sample pad (Drum 2 Pad 0 != Drum 1 Pad 0)
  3. Sample Flip / pre-trigger sync (c_dsp_note_ext) writes X:$3730..$3731 synchronously before DSP_NOTE_CONT
  4. Sequencer automation (ch == 2) on Pitch routes to stock without clobbering stored base Pitch
  5. WL51 sparse 'DP' chunk saves/reloads all edited pads alongside 'DS' and 'AM'
  6. Hardware bottom-row de_knob(K1/K3/K5) reads/writes active pad's own values
"""
from __future__ import annotations

import struct
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import ct_fw
import dual_drum
from unicorn import UC_ARCH_ARM, UC_HOOK_CODE, UC_MODE_THUMB, Uc
from unicorn.arm_const import (
    UC_ARM_REG_LR,
    UC_ARM_REG_PC,
    UC_ARM_REG_R0,
    UC_ARM_REG_R1,
    UC_ARM_REG_R2,
    UC_ARM_REG_R3,
    UC_ARM_REG_SP,
)

BASE = ct_fw.APP_BASE
FLASH_SIZE = 0x70000
RAM_ADDR = 0x20000000
RAM_SIZE = 0x52000
STOP_ADDR = 0x0800F000

RAM_STATE = 0x20046000
PARAM_CB = 0x200069B0
ADDR_CACHE = 0x20003D00

AUTO_ROUTER_VT = 0x0805C120
AUTO_ROUTER_STOCK = 0x08040728
STOCK_GETTER = 0x08036192
STOCK_SETTER = 0x08029A1C
DSP_NOTE_ENTRY = 0x080497CA
DSP_NOTE_CONT = 0x080497CE
DSP_WRITE_X = 0x080292F8

DE_INIT = dual_drum.ENGINE_BASE + 0x00
DE_KNOB = dual_drum.ENGINE_BASE + 0x08
DE_SAVE = dual_drum.ENGINE_BASE + 0x1C
DE_LOAD = dual_drum.ENGINE_BASE + 0x20
DE_TELEM_RX = dual_drum.ENGINE_BASE + 0x30
DE_AUTO_EVENT = dual_drum.ENGINE_BASE + 0x38


class DrumPerPadHarness:
    def __init__(self, bin_path: Path):
        self.img = bytearray(bin_path.read_bytes())
        self.auto_router_addr = struct.unpack_from("<I", self.img, AUTO_ROUTER_VT - BASE)[0] & ~1
        self.mu = Uc(UC_ARCH_ARM, UC_MODE_THUMB)
        self.mu.mem_map(BASE, FLASH_SIZE)
        self.mu.mem_map(RAM_ADDR, RAM_SIZE)
        self.mu.mem_map(0x0800E000, 0x2000)

        for stub_addr in (AUTO_ROUTER_STOCK, STOCK_GETTER, STOCK_SETTER, DSP_NOTE_CONT, DSP_WRITE_X):
            off = stub_addr - BASE
            self.img[off:off + 2] = bytes([0x70, 0x47])  # bx lr
        self.mu.mem_write(BASE, bytes(self.img))

        # Stock group 0x10 params: 4 drums x 7 fields (0=sample, 1=vol, 2=pitch, 3=decay, 4=dist, 5=eq, 6=pan)
        self.stock_g10 = [0] * 28
        for d in range(4):
            self.stock_g10[7 * d + 0] = 0      # sample slot 0
            self.stock_g10[7 * d + 1] = 100    # vol
            self.stock_g10[7 * d + 2] = 64     # pitch
            self.stock_g10[7 * d + 3] = 64     # decay
            self.stock_g10[7 * d + 4] = 0      # dist
            self.stock_g10[7 * d + 5] = 64     # eq
            self.stock_g10[7 * d + 6] = 64     # pan

        self.dsp_writes: list[tuple[int, int]] = []
        self.note_cont_hits: list[tuple[int, int, int]] = []
        self.router_stock_hits: list[tuple[int, int, int]] = []
        self.in_note_sync_order: list[str] = []

        self.mu.mem_write(PARAM_CB, struct.pack("<II", 1, 0x20044100))
        self.mu.mem_write(RAM_STATE, struct.pack("<I", dual_drum.MAGIC))
        self.mu.mem_write(RAM_STATE + 0x10, bytes([1]))
        self.mu.mem_write(RAM_STATE + 0x0E, bytes([0]))
        self.mu.mem_write(RAM_STATE + 0x12, bytes([0]))
        self.mu.mem_write(ADDR_CACHE, struct.pack("<H", 0))

        self.mu.hook_add(UC_HOOK_CODE, self._dispatch)
        self.call(DE_INIT)

    def _dispatch(self, uc, address, size, user_data):
        if address == STOP_ADDR:
            uc.emu_stop()
        elif address == STOCK_GETTER:
            grp = uc.reg_read(UC_ARM_REG_R0)
            idx = uc.reg_read(UC_ARM_REG_R1)
            val = self.stock_g10[idx] if (grp == 0x10 and idx < 28) else 0
            uc.reg_write(UC_ARM_REG_R0, val)
        elif address == STOCK_SETTER:
            grp = uc.reg_read(UC_ARM_REG_R1)
            idx = uc.reg_read(UC_ARM_REG_R2)
            val = uc.reg_read(UC_ARM_REG_R3) & 127
            if grp == 0x10 and idx < 28:
                self.stock_g10[idx] = val
            uc.reg_write(UC_ARM_REG_R0, 1)
        elif address == AUTO_ROUTER_STOCK:
            pid = uc.reg_read(UC_ARM_REG_R1)
            val = uc.reg_read(UC_ARM_REG_R2) & 127
            ch = uc.reg_read(UC_ARM_REG_R3)
            self.router_stock_hits.append((pid, val, ch))
            # Mirror stock commit for Drum sample select & knobs into stock_g10
            if pid in (0x2C, 0x31, 0x36, 0x3B):
                d = (pid - 0x2C) // 5
                self.stock_g10[7 * d] = val & 63
            elif 0x51 <= pid <= 0x54:
                d = pid - 0x51
                self.stock_g10[7 * d + 1] = val
            elif 0x28 <= pid <= 0x3A:
                u = pid - 0x28
                d, rem = u // 5, u % 5
                self.stock_g10[7 * d + 2 + rem] = val
            uc.reg_write(UC_ARM_REG_R0, 1)
        elif address == DSP_WRITE_X:
            val = (uc.reg_read(UC_ARM_REG_R1) >> 8) & 0xFFFFFF
            addr = uc.reg_read(UC_ARM_REG_R2)
            self.dsp_writes.append((addr, val))
            if addr in (0x3730, 0x3731):
                self.in_note_sync_order.append(f"WX_{addr:x}={val:x}")
        elif address == DSP_NOTE_CONT:
            # c_dsp_note pushed {r4,r5,r6,lr} (16B) before jumping to DSP_NOTE_CONT
            r0 = uc.reg_read(UC_ARM_REG_R0)
            r1 = uc.reg_read(UC_ARM_REG_R1)
            r2 = uc.reg_read(UC_ARM_REG_R2)
            self.note_cont_hits.append((r0, r1, r2))
            self.in_note_sync_order.append("NOTE_CONT")
            sp = uc.reg_read(UC_ARM_REG_SP)
            lr = struct.unpack("<I", uc.mem_read(sp + 12, 4))[0]
            uc.reg_write(UC_ARM_REG_SP, sp + 16)
            uc.reg_write(UC_ARM_REG_LR, lr)

    def call(self, addr: int, r0=0, r1=0, r2=0, r3=0, s0=None, s1=None) -> int:
        sp = 0x2004E600
        if s0 is not None or s1 is not None:
            sp -= 8
            self.mu.mem_write(sp, struct.pack("<ii", s0 or 0, s1 or 0))
        self.mu.reg_write(UC_ARM_REG_SP, sp)
        self.mu.reg_write(UC_ARM_REG_LR, STOP_ADDR | 1)
        self.mu.reg_write(UC_ARM_REG_R0, r0)
        self.mu.reg_write(UC_ARM_REG_R1, r1)
        self.mu.reg_write(UC_ARM_REG_R2, r2)
        self.mu.reg_write(UC_ARM_REG_R3, r3)
        self.mu.emu_start(addr | 1, STOP_ADDR, count=1_000_000)
        return self.mu.reg_read(UC_ARM_REG_R0)

    def send_se(self, drum: int, slot_se: int, val: int):
        pkt = bytes([0xF0, 0x7D, ord("W"), ord("L"), 0x05, drum & 3, slot_se & 1, val & 127, 0xF7])
        buf = 0x20043800
        self.mu.mem_write(buf, pkt)
        self.call(DE_TELEM_RX, buf, len(pkt))

    def router(self, pid: int, val: int, ch: int = 0):
        self.call(self.auto_router_addr, 0x20043900, pid, val, ch)

    def get_drum7(self, d: int) -> tuple[int, ...]:
        v = self.stock_g10[7 * d + 1 : 7 * d + 6]
        s = self.call(DE_KNOB, 4 + d, 0, 0, 2, 0, 0)
        e = self.call(DE_KNOB, 4 + d, 0, 0, 4, 0, 0)
        return (*v, s, e)


def verify_variant(label: str, bin_path: Path):
    h = DrumPerPadHarness(bin_path)

    # 1. Edit ALL 7 params on Drum 1 Pad 0: Vol=115, Pitch=40, Decay=90, Dist=30, EQ=80, Start=10, End=100
    h.router(0x51, 115, 0)   # Vol
    h.router(0x28, 40, 0)    # Pitch
    h.router(0x29, 90, 0)    # Decay
    h.router(0x2A, 30, 0)    # Dist
    h.router(0x2B, 80, 0)    # EQ
    h.send_se(0, 0, 10)      # Start
    h.send_se(0, 1, 100)     # End
    p0 = h.get_drum7(0)
    assert p0 == (115, 40, 90, 30, 80, 10, 100), f"{label} D1P0 mismatch: {p0}"

    # 2. Switch Drum 1 to Pad 5 -> must load neutral defaults, NOT Pad 0!
    h.router(0x2C, 5, 0)
    p5_def = h.get_drum7(0)
    assert p5_def == (100, 64, 64, 0, 64, 0, 127), f"{label} D1P5 did not reset to defaults: {p5_def}"

    # 3. Edit Drum 1 Pad 5: Vol=70, Pitch=95, Start=50, End=90
    h.router(0x51, 70, 0)
    h.router(0x28, 95, 0)
    h.send_se(0, 0, 50)
    h.send_se(0, 1, 90)
    assert h.get_drum7(0) == (70, 95, 64, 0, 64, 50, 90)

    # 4. Verify de_knob K1/K3/K5 read/edit active pad (Pad 5)
    v_k1 = h.call(DE_KNOB, 4, 0, 0, 0, 1, 1)  # Shift+K1 +1 -> 71
    assert v_k1 == 71 and h.get_drum7(0)[0] == 71

    # 5. Switch back to Drum 1 Pad 0 -> MUST restore Pad 0 bit-exact!
    h.router(0x2C, 0, 0)
    assert h.get_drum7(0) == (115, 40, 90, 30, 80, 10, 100), f"{label} D1P0 restore failed: {h.get_drum7(0)}"

    # 6. Verify Drum 2 Pad 0 is completely independent of Drum 1 Pad 0!
    d2p0 = h.get_drum7(1)
    assert d2p0 == (100, 64, 64, 0, 64, 0, 127), f"{label} D2P0 leaked from D1P0: {d2p0}"
    h.router(0x52, 88, 0)
    h.send_se(1, 0, 22)
    assert h.get_drum7(0) == (115, 40, 90, 30, 80, 10, 100)
    assert h.get_drum7(1)[0] == 88 and h.get_drum7(1)[5] == 22

    # 7. Sequencer automation (ch == 2) on Drum 1 Pitch must NOT overwrite Pad 0's stored base Pitch (40)!
    h.router(0x28, 120, 2)
    h.router(0x2C, 5, 2)    # Sample Flip to Pad 5!
    assert h.get_drum7(0) == (71, 95, 64, 0, 64, 50, 90), f"{label} Sample Flip to P5 failed: {h.get_drum7(0)}"
    h.router(0x2C, 0, 2)    # Flip back to Pad 0!
    assert h.get_drum7(0)[1] == 40, f"{label} ch==2 automation clobbered base Pitch: {h.get_drum7(0)}"

    # 8. Pre-trigger zero-latency sync: switch to Pad 5 & trigger Drum 1 note 0x3C
    h.router(0x2C, 5, 2)
    h.in_note_sync_order.clear()
    h.dsp_writes.clear()
    h.call(DSP_NOTE_ENTRY, 0x10, 0x3C, 127)
    exp_s = 50 << 16
    exp_e = (90 + 1) << 16
    assert h.in_note_sync_order == [f"WX_3730={exp_s:x}", f"WX_3731={exp_e:x}", "NOTE_CONT"], (
        f"{label} bad pre-trigger sync order: {h.in_note_sync_order}"
    )

    # 9. WL51 Project Save / Reload sparse 'DP' chunk preserves ALL edited pads across tracks
    tail_addr = 0x20043A00
    h.mu.mem_write(tail_addr, bytes(1000))
    h.call(DE_SAVE, tail_addr)
    tail = bytes(h.mu.mem_read(tail_addr, 1000))
    assert tail[:4] == b"WL51"
    h.call(DE_INIT)
    h.stock_g10[7 * 0] = 0
    h.stock_g10[7 * 1] = 0
    h.mu.mem_write(tail_addr, tail)
    h.call(DE_LOAD, tail_addr)

    # Verify Drum 1 Pad 0, Drum 1 Pad 5, and Drum 2 Pad 0 all survive intact!
    # Immediately after DE_LOAD, active Pad 0 on D1 & D2 must already be pushed to stock & DSP!
    got_d1p0 = h.get_drum7(0)
    assert got_d1p0 == (115, 40, 90, 30, 80, 10, 100), f"{label} reload D1P0 failed: {got_d1p0}"
    h.router(0x2C, 5, 0)
    got_d1p5 = h.get_drum7(0)
    assert got_d1p5 == (71, 95, 64, 0, 64, 50, 90), f"{label} reload D1P5 failed: {got_d1p5}"
    got_d2p0 = h.get_drum7(1)
    assert got_d2p0[0] == 88 and got_d2p0[5] == 22, f"{label} reload D2P0 failed: {got_d2p0}"

    # 10. v5.2.190: External MIDI CC / ct_live.html (ch == 3) Drum 1..4 edits persist across pad switches!
    h.router(0x2C, 0, 0)
    h.router(0x51, 61, 3)    # Drum 1 Volume = 61 via ch == 3
    h.router(0x28, 77, 3)    # Drum 1 Pitch = 77 via ch == 3
    assert h.get_drum7(0)[0] == 61 and h.get_drum7(0)[1] == 77
    h.router(0x2C, 5, 0)     # Switch to Pad 5
    assert h.get_drum7(0)[0] == 71 and h.get_drum7(0)[1] == 95
    h.router(0x2C, 0, 0)     # Switch back to Pad 0 -> ch == 3 edits MUST persist!
    assert h.get_drum7(0)[0] == 61 and h.get_drum7(0)[1] == 77, (
        f"{label} ch==3 MIDI CC Drum edits lost on pad switch: {h.get_drum7(0)}"
    )

    print(f"[ok] {label}: ALL 10 per-pad per-track Drum checks PASSED!")


def main():
    verify_variant(
        "W* (Warps+LXR+PFX+USB)",
        ROOT / "build/dual_drum/circuittracks-4486-dual-drum.bin",
    )
    verify_variant(
        "S* (StockS1+LXR+PFX+USB)",
        ROOT / "build/dual_drum/circuittracks-4486-stock-s1-lxr.bin",
    )
    print("\n[+] ALL PER-PAD PER-TRACK DRUM TESTS PASSED (BOTH VARIANTS)!")


if __name__ == "__main__":
    main()
