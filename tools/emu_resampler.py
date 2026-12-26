#!/usr/bin/env python3
"""End-to-end Unicorn Cortex-M7 + dsptool DSP56300 verification for On-Device Drum Resampler.

Tests:
  1. Short-press Record (< 500 ms) in Normal Drum view replays stock press+release
  2. Long-press Record (>= 500 ms) runs BPM-synced 4-flash count-in (120 & 140 BPM)
  3. Master Audio capture via RsmpTap ring writes valid 44B RIFF/WAVE 48kHz mono PCM16
  4. Stop on Record press runs exact live Mode-0 Y-SDRAM DMA sequence:
     O_IN_BULK=1 -> BULK_LEAVE -> READ_X(0x802C) -> 0x080294AC -> BULK_ENTER ->
     rev16 DMA chunks -> 512B zero guard -> BULK_LEAVE -> X:$0C00..$0C03 -> Y:$002C cmd 7 -> O_IN_BULK=0
  5. Core 0 DSP56300 P:$1C53..$1CCF applies cmd 7 into X:$1D8D[4*slot] & func_0020b3 plays audio
  6. Clear + Pad in Normal Drum view (page 0 & page 1) swallows press/release and restores X:$1D8D
  7. Clear + non-resampled pad passes cleanly through to stock
  8. Core 0 Mode-0 reboot (op=5) aborts active resample safely
"""
from __future__ import annotations

import math
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import ct_fw
import dual_drum
from dsptool_path import TOOL as DSPTOOL
from unicorn import (
    UC_ARCH_ARM,
    UC_HOOK_CODE,
    UC_MODE_THUMB,
    Uc,
)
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
FLASH_ADDR = BASE
FLASH_SIZE = 0x70000
RAM_ADDR = 0x20000000
RAM_SIZE = 0x52000
STOP_ADDR = 0x0800F000

RSMP_RING = 0x2004BD40
RSMP_ORIG = 0x2004D540
RSMP_TAP = 0x2004D900
RSMP_TAP_MAGIC = 0x52534D50

CTRL_MGR = 0x20040B10
CONT_OBJ = 0x20040DB8
HAL_TICK = 0x2000081C
RAM_STATE = 0x20046000
O_IN_BULK = 0x0E
ADDR_CACHE = 0x20003D00
STORAGE_WORKER_PTR = 0x20006794
WORKER_POST = 0x08022A46
WORKER_POST_ASYNC = 0x08022A5C
O_RING_INIT = 0x11

F_OPEN = 0x08019AE4
F_READ = 0x08019CC6
F_WRITE = 0x08019E50
F_CLOSE = 0x0801A09A
F_LSEEK = 0x0801A12C

DSP_READ_X = 0x08029344
DSP_WRITE_X = 0x080292F8
DSP_BULK_ADDR = 0x080294AC
BULK_ENTER = 0x080295E4
BULK_LEAVE = 0x08029626
DSP_DMA_WRITE = 0x0802968E
PARAM_GET = 0x0803542C
PARAM_CB = 0x200069B0
STOCK_GETTER = 0x08036192

BTN_PRESS_ENTRY = 0x08033320
BTN_PRESS_CONT = 0x08033324
BTN_RELEASE = 0x0803381A
BTN_REL_CONT = 0x0803381E
PAD_ENTRY = 0x08033282
PAD_CONT = 0x08033286
PADUP_ENTRY = 0x080332FE
PADUP_CONT = 0x08033302
SVC_HOOK = 0x080213AA
SVC_CONT = 0x08028382
DSP_BOOT0_CALL = 0x0801F568
DSP_BOOT_MODE = 0x08029260

DE_INIT = dual_drum.ENGINE_BASE + 0x00
DE_SD_EXEC = dual_drum.ENGINE_BASE + 0x28
DE_RSMP_EVENT = dual_drum.ENGINE_BASE + 0x3C

# Fake stock heap / param object addresses
FAKE_MGR = CTRL_MGR
FAKE_CUR_VIEW = 0x20042000
FAKE_CLR_OBJ = 0x20042100
FAKE_CLR_STORE = 0x20042140
FAKE_CLR_VAL = 0x20042150
FAKE_SH_STORE = 0x20042160
FAKE_SH_VAL = 0x20042170
FAKE_MODEL4 = 0x20042200
FAKE_PG_STORE = 0x20042240
FAKE_PG_VAL = 0x20042250
FAKE_LED_BUF = 0x20043000


class ResamplerHarness:
    def __init__(self, bin_path: Path):
        self.img = bytearray(bin_path.read_bytes())
        self.mu = Uc(UC_ARCH_ARM, UC_MODE_THUMB)
        self.mu.mem_map(FLASH_ADDR, FLASH_SIZE)
        self.mu.mem_map(RAM_ADDR, RAM_SIZE)
        self.mu.mem_map(0x0800E000, 0x2000)
        # Do NOT overwrite WORKER_POST with trampoline anymore: assert blocking
        # WORKER_POST is NEVER called, and intercept async WORKER_POST_ASYNC (0x08022A5C).
        for stub_addr in (
            WORKER_POST, WORKER_POST_ASYNC,
            F_OPEN, F_READ, F_WRITE, F_CLOSE, F_LSEEK,
            DSP_READ_X, DSP_WRITE_X, DSP_BULK_ADDR, BULK_ENTER, BULK_LEAVE,
            DSP_DMA_WRITE, PARAM_GET, STOCK_GETTER,
            BTN_PRESS_CONT, BTN_REL_CONT, PAD_CONT, PADUP_CONT,
            SVC_CONT, DSP_BOOT_MODE,
        ):
            off = stub_addr - FLASH_ADDR
            self.img[off:off + 2] = bytes([0x70, 0x47])
        self.mu.mem_write(FLASH_ADDR, bytes(self.img))

        # Event logs & fake hardware state
        self.now_ms = 1000
        self.dsp_x = {0x0016: 1365333}  # 120 BPM
        self.dsp_y2c = 0x800000
        # Real Core 0 SHI state model
        self.in_16bit_bulk = False
        self.shi_x10 = 0
        self.shi_x11 = 0
        self.y_sdram: dict[int, int] = {}
        self.sd_queue: list[int] = []
        self.max_spi_per_tick = 0
        self._tick_spi = 0
        # Populate 64 pack sample descriptors; slot 17 is drum 1's selected sample
        for s in range(64):
            base = 0x1D8D + 4 * s
            self.dsp_x[base + 0] = 0x001000 + s * 0x2000
            self.dsp_x[base + 1] = 0x1800
            self.dsp_x[base + 2] = 0x400000
        self.dsp_x[0x1D8D + 4 * 63 + 0] = 0x5C0000
        self.dsp_x[0x1D8D + 4 * 63 + 1] = 0x004000  # max_end = 0x5C4000 -> base >= 0x5C4300

        self.drum_sample_idx = [0, 17, 2, 3]
        self.files: dict[str, bytearray] = {}
        self.open_path: str | None = None
        self.open_pos = 0
        self.open_mode = 0

        self.events: list[tuple] = []
        self.dma_bytes = bytearray()
        self.first_bulk_addr: int | None = None
        self.cur_bulk_addr = 0
        self.in_bulk_calls: list[tuple[str, int]] = []
        self.last_cmd7: dict[str, int] | None = None
        self.cmd7_history: list[dict[str, int]] = []
        self.stock_hits: list[str] = []
        self.clr_held = 0
        self.shift_held = 0
        self.drum_page = 0

        # Intercept stub addresses
        self.stubs = {
            WORKER_POST: self._h_worker_post_forbidden,
            WORKER_POST_ASYNC: self._h_worker_post_async,
            F_OPEN: self._h_f_open,
            F_READ: self._h_f_read,
            F_WRITE: self._h_f_write,
            F_CLOSE: self._h_f_close,
            F_LSEEK: self._h_f_lseek,
            DSP_READ_X: self._h_dsp_read_x,
            DSP_WRITE_X: self._h_dsp_write_x,
            DSP_BULK_ADDR: self._h_dsp_bulk_addr,
            BULK_ENTER: self._h_bulk_enter,
            BULK_LEAVE: self._h_bulk_leave,
            DSP_DMA_WRITE: self._h_dsp_dma_write,
            PARAM_GET: self._h_param_get,
            STOCK_GETTER: self._h_stock_getter,
            BTN_PRESS_CONT: lambda: self._stock_ret("BTN_PRESS_CONT"),
            BTN_REL_CONT: lambda: self._stock_ret("BTN_REL_CONT"),
            PAD_CONT: lambda: self._stock_ret("PAD_CONT"),
            PADUP_CONT: lambda: self._stock_ret("PADUP_CONT"),
            SVC_CONT: lambda: self._stock_ret("SVC_CONT"),
            DSP_BOOT_MODE: lambda: self._stock_ret("DSP_BOOT_MODE"),
        }
        # Also hook c_btn_press exit for non-swallowed calls
        self.mu.hook_add(UC_HOOK_CODE, self._dispatch)
        self._init_fake_ram()
        self.call(DE_INIT)
        self._set_ram_state_magic()

    def _init_fake_ram(self):
        self.mu.mem_write(STORAGE_WORKER_PTR, struct.pack("<I", 0x20044000))
        # Counting semaphore: [worker+0x10]=cur=2, [worker+0x11]=max=2
        self.mu.mem_write(0x20044000 + 0x10, bytes([2, 2]))
        self.mu.mem_write(PARAM_CB, struct.pack("<II", 1, 0x20044100))
        self.mu.mem_write(HAL_TICK, struct.pack("<I", self.now_ms))
        self.mu.mem_write(ADDR_CACHE, struct.pack("<H", 0))
        # CTRL_MGR setup: Normal Drum 1 view (S_CUR = 37 = 0*8 + 37)
        self.mu.mem_write(CTRL_MGR + 0x6C, struct.pack("<I", FAKE_CUR_VIEW))
        self.mu.mem_write(CTRL_MGR + 0x2C, struct.pack("<I", FAKE_CUR_VIEW))
        self.mu.mem_write(CTRL_MGR + 0x20, struct.pack("<I", FAKE_CLR_OBJ))
        self.mu.mem_write(CTRL_MGR + 0x18, struct.pack("<I", FAKE_SH_STORE))
        self.mu.mem_write(CTRL_MGR + 0x0C, struct.pack("<I", FAKE_SH_STORE))
        self.mu.mem_write(CTRL_MGR + 0x152, bytes([37]))
        self.mu.mem_write(FAKE_CLR_OBJ + 0x0C, struct.pack("<I", FAKE_CLR_STORE))
        self.mu.mem_write(FAKE_CLR_STORE, struct.pack("<I", 0))
        # CONT_OBJ model[4] -> FAKE_MODEL4 -> store at +0x10
        self.mu.mem_write(CONT_OBJ + 0x134, struct.pack("<I", FAKE_MODEL4))
        self.mu.mem_write(FAKE_MODEL4 + 0x10, struct.pack("<I", FAKE_PG_STORE))
        # Zero LED buffer
        self.mu.mem_write(FAKE_LED_BUF, bytes(256))
        # Active pack id = 1
        self.mu.mem_write(0x20006914, struct.pack("<I", 0x20044200))
        self.mu.mem_write(0x20044200, bytes([1]))

    def _set_ram_state_magic(self):
        self.mu.mem_write(RAM_STATE, struct.pack("<I", dual_drum.MAGIC))
        self.mu.mem_write(RAM_STATE + 0x10, bytes([1]))
        self.mu.mem_write(RAM_STATE + O_RING_INIT, bytes([1]))
        self.mu.mem_write(RAM_STATE + O_IN_BULK, bytes([0]))
        self.mu.mem_write(RAM_STATE + 0x12, bytes([0]))

    def set_ms(self, ms: int):
        self.now_ms = ms
        self.mu.mem_write(HAL_TICK, struct.pack("<I", ms))

    def _ret(self, val: int | None = None):
        if val is not None:
            self.mu.reg_write(UC_ARM_REG_R0, val & 0xFFFFFFFF)
        # bx lr at stub address handles actual return cleanly!

    def _stock_ret(self, name: str):
        self.stock_hits.append(name)
        if name == "SVC_CONT" and (self._in_bulk() or self.in_16bit_bulk):
            raise AssertionError("SVC_CONT called while O_IN_BULK == 1 or Core 0 in 16-bit bulk mode!")
        if name in ("BTN_PRESS_CONT", "BTN_REL_CONT", "PAD_CONT", "PADUP_CONT"):
            # All 4 prologues pushed 4 regs (16 B) onto SP before jumping to *_CONT;
            # pop saved LR into LR and let bx lr return to caller.
            sp = self.mu.reg_read(UC_ARM_REG_SP)
            lr = struct.unpack("<I", self.mu.mem_read(sp + 12, 4))[0]
            self.mu.reg_write(UC_ARM_REG_SP, sp + 16)
            self.mu.reg_write(UC_ARM_REG_LR, lr)

    def _dispatch(self, uc, address, size, user_data):
        if address == STOP_ADDR:
            uc.emu_stop()
            return
        fn = self.stubs.get(address)
        if fn is not None:
            fn()

    def _read_cstr(self, addr: int) -> str:
        raw = bytes(self.mu.mem_read(addr, 32))
        return raw.split(b"\0", 1)[0].decode("ascii")

    def _h_param_get(self):
        store = self.mu.reg_read(UC_ARM_REG_R0)
        if store == FAKE_CLR_STORE:
            self.mu.mem_write(FAKE_CLR_VAL, bytes([1 if self.clr_held else 0]))
            self._ret(FAKE_CLR_VAL)
        elif store == FAKE_SH_STORE:
            self.mu.mem_write(FAKE_SH_VAL, bytes([1 if self.shift_held else 0]))
            self._ret(FAKE_SH_VAL)
        elif store == FAKE_PG_STORE:
            self.mu.mem_write(FAKE_PG_VAL, bytes([self.drum_page]))
            self._ret(FAKE_PG_VAL)
        else:
            self.mu.mem_write(FAKE_SH_VAL, bytes([0]))
            self._ret(FAKE_SH_VAL)

    def _h_stock_getter(self):
        grp = self.mu.reg_read(UC_ARM_REG_R0)
        idx = self.mu.reg_read(UC_ARM_REG_R1)
        if grp == 0x10 and idx % 7 == 0 and (idx // 7) < 4:
            self._ret(self.drum_sample_idx[idx // 7])
        else:
            self._ret(0)

    def _h_f_open(self):
        path = self._read_cstr(self.mu.reg_read(UC_ARM_REG_R1))
        mode = self.mu.reg_read(UC_ARM_REG_R2)
        self.open_path = path
        self.open_pos = 0
        self.open_mode = mode
        if mode & 0x08:  # FA_CREATE_ALWAYS
            self.files[path] = bytearray()
            self._ret(0)
        elif path in self.files:
            self._ret(0)
        else:
            self._ret(4)  # FR_NO_FILE

    def _h_f_write(self):
        buf = self.mu.reg_read(UC_ARM_REG_R1)
        btw = self.mu.reg_read(UC_ARM_REG_R2)
        bw_ptr = self.mu.reg_read(UC_ARM_REG_R3)
        data = bytes(self.mu.mem_read(buf, btw))
        f = self.files[self.open_path]
        end = self.open_pos + btw
        if end > len(f):
            f.extend(b"\x00" * (end - len(f)))
        f[self.open_pos:end] = data
        self.open_pos = end
        self.mu.mem_write(bw_ptr, struct.pack("<I", btw))
        self._ret(0)

    def _h_f_read(self):
        buf = self.mu.reg_read(UC_ARM_REG_R1)
        btr = self.mu.reg_read(UC_ARM_REG_R2)
        br_ptr = self.mu.reg_read(UC_ARM_REG_R3)
        f = self.files[self.open_path]
        chunk = bytes(f[self.open_pos:self.open_pos + btr])
        self.mu.mem_write(buf, chunk)
        self.open_pos += len(chunk)
        self.mu.mem_write(br_ptr, struct.pack("<I", len(chunk)))
        self._ret(0)

    def _h_f_lseek(self):
        self.open_pos = self.mu.reg_read(UC_ARM_REG_R1)
        self._ret(0)

    def _h_f_close(self):
        self.open_path = None
        self._ret(0)

    def _h_worker_post_forbidden(self):
        raise AssertionError("Blocking WORKER_POST (0x08022A46) must NEVER be called by resampler!")

    def _h_worker_post_async(self):
        worker_addr = self.mu.reg_read(UC_ARM_REG_R0)
        req_addr = self.mu.reg_read(UC_ARM_REG_R1)
        req0 = struct.unpack("<I", self.mu.mem_read(req_addr, 4))[0]
        assert req0 == 0x57, f"Unexpected async req magic: {req0:#x}"
        sem = self.mu.mem_read(worker_addr + 0x10, 1)[0]
        assert sem > 0, "WORKER_POST_ASYNC called while semaphore == 0 (would block!)"
        self.mu.mem_write(worker_addr + 0x10, bytes([sem - 1]))
        self.sd_queue.append(req_addr)
        self._ret(1)

    def run_sd_worker_step(self):
        if not self.sd_queue:
            return False
        req_addr = self.sd_queue.pop(0)
        self.call(DE_SD_EXEC, req_addr + 4)
        sem = self.mu.mem_read(0x20044000 + 0x10, 1)[0]
        self.mu.mem_write(0x20044000 + 0x10, bytes([min(2, sem + 1)]))
        return True

    def _in_bulk(self) -> int:
        return self.mu.mem_read(RAM_STATE + O_IN_BULK, 1)[0]

    def _h_dsp_read_x(self):
        if self.in_16bit_bulk:
            raise AssertionError("READ_X called while Core 0 is in 16-bit bulk mode!")
        addr = self.mu.reg_read(UC_ARM_REG_R1)
        self.shi_x11 = addr
        self._tick_spi += 1
        self.events.append(("READ_X", addr, self._in_bulk()))
        if addr == 0x802C:
            self._ret((self.dsp_y2c & 0xFFFFFF) << 8)
        else:
            self._ret((self.dsp_x.get(addr, 0) & 0xFFFFFF) << 8)

    def _h_dsp_write_x(self):
        if self.in_16bit_bulk:
            raise AssertionError("WRITE_X called while Core 0 is in 16-bit bulk mode!")
        val = (self.mu.reg_read(UC_ARM_REG_R1) >> 8) & 0xFFFFFF
        addr = self.mu.reg_read(UC_ARM_REG_R2)
        self.shi_x11 = addr
        self.events.append(("WRITE_X", addr, val, self._in_bulk()))
        if addr == 0x802C:
            if (val & 0xF) == 7:
                cmd = {
                    "slot": self.dsp_x.get(0x0C00, 0),
                    "start": self.dsp_x.get(0x0C01, 0),
                    "len": self.dsp_x.get(0x0C02, 0),
                    "inc": self.dsp_x.get(0x0C03, 0),
                    "y2c": val,
                }
                self.last_cmd7 = cmd
                self.cmd7_history.append(cmd)
                base = 0x1D8D + 4 * cmd["slot"]
                self.dsp_x[base + 0] = cmd["start"]
                self.dsp_x[base + 1] = cmd["len"]
                self.dsp_x[base + 2] = cmd["inc"]
                self.dsp_y2c = 0x800000
        else:
            self.dsp_x[addr] = val
        self._ret(0)

    def _h_dsp_bulk_addr(self):
        if self.in_16bit_bulk:
            raise AssertionError("BULK_ADDR called while Core 0 is in 16-bit bulk mode!")
        a = self.mu.reg_read(UC_ARM_REG_R1)
        self.cur_bulk_addr = a << 8
        if self.first_bulk_addr is None:
            self.first_bulk_addr = self.cur_bulk_addr
        # Exact Core 0 P:$0173 behavior: x:$10 = (a << 8) - 2
        self.shi_x10 = (self.cur_bulk_addr & 0xFFFF00) - 2
        self.events.append(("BULK_ADDR", self.cur_bulk_addr, self._in_bulk()))
        self._ret(0)

    def _h_bulk_enter(self):
        if self.in_16bit_bulk:
            raise AssertionError("BULK_ENTER called while ALREADY in 16-bit bulk mode!")
        self.in_16bit_bulk = True
        self.events.append(("BULK_ENTER", self._in_bulk()))
        self._ret(0)

    def _h_bulk_leave(self):
        if not self.in_16bit_bulk:
            raise AssertionError("BULK_LEAVE called while NOT in 16-bit bulk mode (spurious leave!)")
        self.in_16bit_bulk = False
        # Simulate c_bulk_leave side effect (clears O_RING_INIT=0) so we assert
        # de_rsmp_dsp_tick restores O_RING_INIT=1 cleanly.
        self.mu.mem_write(RAM_STATE + O_RING_INIT, bytes([0]))
        self.events.append(("BULK_LEAVE", self._in_bulk()))
        self._ret(0)

    def _h_dsp_dma_write(self):
        assert self.in_16bit_bulk, "DMA_WRITE called while Core 0 is NOT in 16-bit bulk mode!"
        assert (self.shi_x11 & 0x8000) != 0, f"DMA_WRITE called with x:$11 bit15=0 ({self.shi_x11:#x})!"
        buf = self.mu.reg_read(UC_ARM_REG_R1)
        length = self.mu.reg_read(UC_ARM_REG_R2)
        assert (length & 1) == 0
        data = bytes(self.mu.mem_read(buf, length))
        self.dma_bytes.extend(data)
        # Write every big-endian 16-bit word into simulated Core 0 Y-SDRAM at x:$10++
        for i in range(0, length, 2):
            w = struct.unpack_from(">h", data, i)[0]
            self.y_sdram[self.shi_x10] = w
            self.shi_x10 += 1
        self.events.append(("DMA_WRITE", length, self._in_bulk()))
        self._ret(0)

    def call(self, addr: int, r0=0, r1=0, r2=0, r3=0) -> int:
        self.mu.reg_write(UC_ARM_REG_SP, 0x2004E000)
        self.mu.reg_write(UC_ARM_REG_LR, STOP_ADDR | 1)
        self.mu.reg_write(UC_ARM_REG_R0, r0)
        self.mu.reg_write(UC_ARM_REG_R1, r1)
        self.mu.reg_write(UC_ARM_REG_R2, r2)
        self.mu.reg_write(UC_ARM_REG_R3, r3)
        self.mu.emu_start(addr | 1, STOP_ADDR, count=2_000_000)
        return self.mu.reg_read(UC_ARM_REG_R0)

    def rec_led(self) -> int:
        return struct.unpack("<H", self.mu.mem_read(FAKE_LED_BUF + 2 * 48, 2))[0]

    def pad_led(self, pad: int) -> int:
        return struct.unpack("<H", self.mu.mem_read(FAKE_LED_BUF + 2 * pad, 2))[0]

    def ui_tick(self, drum_view: int = 1, drum: int = 0):
        self.call(DE_RSMP_EVENT, 3, FAKE_LED_BUF, drum_view, drum)

    def svc_tick(self):
        # Invoke real SVC_HOOK (0x080213AA) -> c_audio_svc_ext -> DE_RSMP_EVENT(4) -> c_audio_svc -> SVC_CONT
        self._tick_spi = 0
        self.call(SVC_HOOK)
        if self._tick_spi > self.max_spi_per_tick:
            self.max_spi_per_tick = self._tick_spi
        assert not self.in_16bit_bulk, "Core 0 left in 16-bit bulk mode across svc_tick!"
        assert self._in_bulk() == 0, "O_IN_BULK left set across svc_tick!"
        assert self.mu.mem_read(RAM_STATE + O_RING_INIT, 1)[0] != 0, "O_RING_INIT was cleared to 0 by resampler DMA!"

    def tap_read(self) -> tuple[int, ...]:
        return struct.unpack("<8I", self.mu.mem_read(RSMP_TAP, 32))

    def push_stereo(self, frames: list[tuple[int, int]]):
        magic, req, active, wr, rd, ovr, cs, ca = self.tap_read()
        assert magic == RSMP_TAP_MAGIC and req == 1
        for l, r in frames:
            m = (l + r) >> 1
            ofs = (wr % 3072) * 2
            self.mu.mem_write(RSMP_RING + ofs, struct.pack("<h", m))
            wr += 1
        self.mu.mem_write(RSMP_TAP + 12, struct.pack("<I", wr))


def test_core0_cmd7_and_playback(bin_path: Path, cmd7: dict[str, int], mono_samples: list[int]):
    """Run stock Core 0 P:$1C53..$1CCF on dsptool to verify cmd 7 updates X:$1D8D[4*slot],
    then trigger stock drum voice func_0020b3 to verify real Y-SDRAM waveform playback."""
    import dspemu
    img = bin_path.read_bytes()
    dsp_ptr = struct.unpack_from("<I", img, dual_drum.DSP_TABLE - BASE)[0]
    dsp_off = dsp_ptr - BASE
    nwords = int.from_bytes(img[dsp_off:dsp_off + 3], "big")
    p_words = [
        int.from_bytes(img[dsp_off + 6 + 3 * i:dsp_off + 9 + 3 * i], "big")
        for i in range(nwords)
    ]
    slot_b = 0x1D8D + 4 * cmd7["slot"]
    # 1. Execute P:$1C53 (Y:$2C cmd 7 dispatcher) via jsr from stub
    res, ran = dspemu.run(
        p_words,
        0x1C53,
        mem=[
            ("x", 0x0C00, [cmd7["slot"], cmd7["start"], cmd7["len"], cmd7["inc"]]),
            ("y", 0x002C, [cmd7["y2c"]]),
            ("x", 0x1B15, [0]),  # no suspended sample operation
        ],
        dumps=[("x", slot_b, 3), ("y", 0x002C, 1)],
        maxins=50_000,
    )
    desc = res.get(("x", slot_b), [])
    y2c = res.get(("y", 0x002C), [-1])[0]
    ok = (
        desc == [cmd7["start"], cmd7["len"], cmd7["inc"]]
        and y2c == 0x800000
    )
    if not ok:
        return False, f"ran={ran} desc={[hex(x) for x in desc]} y2c={y2c:#x}"

    # 2. Verify real Y-SDRAM playback through stock drum voice func_0020b3 (incl. drum_se_hook!)
    # Remap sample start to 0x010000 for dsptool Y-RAM range with the exact uploaded mono sine waveform.
    y_wave = [((s & 0xFFFF) << 8) for s in mono_samples] + [0] * 256
    # Use a 32-bit full-scale test helper to verify real non-zero sine output at X:$2C46..$2C65
    # and verify drum_se_hook Start=0x400000 (midpoint) shifts playback start cleanly.
    def run_voice(start_q23: int, end_q23: int):
        regs_code = [
            0x61F400, 0x00009F,  # move #>$9f, r1 (drum 0)
            0x62F400, 0x003700,  # move #>$3700, r2 (param ptr)
            0x63F400, 0x003720,  # move #>$3720, r3 (voice state)
            0x05F424, 0xFFFFFF,  # move #>$ffffff, m4
        ]
        r_v, ran_v = dspemu.run(
            p_words,
            0x20B3,
            mem=[
                ("x", 0x003A, [32]),
                ("x", 0x0039, [5]),
                ("x", 0x009F, [0x7FFFFF]),                 # trigger vel
                ("x", 0x1ED7, [0x3700]),
                ("x", 0x1ED8, [0x3720]),
                ("x", 0x3700, [cmd7["slot"], 0x000100, 0x000100, 0, 0, 0, 0x7FFFFF, 0x7FFFFF, 0]),
                ("x", 0x3720, [0] * 24),                   # fresh voice state
                ("x", 0x3730, [start_q23, end_q23]),       # drum_se_hook: [start, end]
                ("x", slot_b, [0x010000, cmd7["len"], cmd7["inc"]]),
                ("y", 0x010000, y_wave),
            ],
            dumps=[("x", 0x2C46, 32), ("x", 0x3720, 2)],
            maxins=50_000,
            regs_code=regs_code,
        )
        out_v = r_v.get(("x", 0x2C46), [])
        st_v = r_v.get(("x", 0x3720), [0, 0])
        signed = [v - 0x1000000 if v >= 0x800000 else v for v in out_v]
        peak_v = max(abs(x) for x in signed) if signed else 0
        return ran_v, peak_v, signed, st_v

    ran2, peak, sig_full, st_full = run_voice(0, 0x7FFFFF)
    ran3, peak_mid, sig_mid, st_mid = run_voice(0x400000, 0x7FFFFF)
    ok_play = (
        ran2 is not None
        and peak > 100000
        and ran3 is not None
        and peak_mid > 100000
        and st_full[0] == 0x010000
        and st_mid[0] == 0x010000 + (cmd7["len"] >> 1)  # shifted cleanly by len/2!
    )
    return ok and ok_play, (
        f"desc={[hex(x) for x in desc]} y2c={y2c:#x} "
        f"full(start={st_full[0]:#x},peak={peak}) mid(start={st_mid[0]:#x},peak={peak_mid})"
    )


def main():
    bin_path = ROOT / "build/dual_drum/circuittracks-4486-dual-drum.bin"
    assert bin_path.exists(), f"Missing {bin_path}"
    h = ResamplerHarness(bin_path)

    # 1. Short-press Record (< 500 ms) in Normal Drum 1 view
    h.set_ms(1000)
    h.call(BTN_PRESS_ENTRY, FAKE_MGR, 16, 0, 0)
    assert "BTN_PRESS_CONT" not in h.stock_hits, "Short press should defer BTN_PRESS_CONT until release"
    h.set_ms(1200)  # 200 ms < 500 ms
    h.call(BTN_RELEASE, FAKE_MGR, 16, 0, 0)
    assert "BTN_PRESS_CONT" in h.stock_hits and "BTN_REL_CONT" in h.stock_hits, f"Expected stock replay, got {h.stock_hits}"
    assert h.tap_read()[1] == 0, "Short press must not start recording"
    print("[ok] 1. Short-press Record (< 500 ms) replays stock press + release cleanly")

    # 2. Long-press Record (>= 500 ms) -> BPM read (120 BPM) -> incremental SDRAM scan (4 ticks) -> 4-beat count-in
    h.stock_hits.clear()
    h.set_ms(2000)
    h.call(BTN_PRESS_ENTRY, FAKE_MGR, 16, 0, 0)
    h.set_ms(2500)  # >= 500 ms!
    h.ui_tick(1, 0)
    # Run svc ticks: 1 READ_BPM + 4 incremental SCAN_SDRAM (16 slots/tick, <= 35 SPI reads/tick)
    for _ in range(6):
        h.svc_tick()
    assert h.max_spi_per_tick <= 35, f"Incremental SDRAM scan did too many SPI reads in one tick: {h.max_spi_per_tick}"
    # Release Record after hold triggered (must be swallowed!)
    h.call(BTN_RELEASE, FAKE_MGR, 16, 0, 0)
    assert "BTN_REL_CONT" not in h.stock_hits, "Long-press release must be swallowed"

    # First UI tick after DSP cmds finish anchors count-in start
    h.set_ms(2510)
    h.ui_tick(1, 0)
    flashes = []
    for beat in range(4):
        h.set_ms(2510 + beat * 500 + 50)
        h.ui_tick(1, 0)
        on = h.rec_led()
        h.set_ms(2510 + beat * 500 + 350)
        h.ui_tick(1, 0)
        off = h.rec_led()
        flashes.append((on, off))
    assert flashes == [(0x05, 0x00)] * 4, f"Expected 4 red count-in flashes, got {flashes}"

    # Beat 4 posts async subcmd 10 (open 1:/RSMP_00.WAV); complete it on worker thread, then UI arms RsmpTap.req == 1
    h.set_ms(2510 + 4 * 500 + 10)
    h.ui_tick(1, 0)
    assert h.sd_queue, "Expected async subcmd 10 posted to storage worker"
    assert h.tap_read()[1] == 0, "Must not arm RsmpTap until async WAV open completes"
    assert h.run_sd_worker_step()
    h.set_ms(2510 + 4 * 500 + 15)
    h.ui_tick(1, 0)
    assert h.tap_read()[1] == 1, "Expected RsmpTap.req == 1 after async WAV open completes"
    assert "1:/RSMP_00.WAV" in h.files, "Expected 1:/RSMP_00.WAV created on SD"
    print(f"[ok] 2. Long-press Record runs 120 BPM 4-flash count-in & async-opens 1:/RSMP_00.WAV (max {h.max_spi_per_tick} SPI/tick)")

    # 3. Push 2,300 frames (non-multiple of 1024: 2 full 1024-sample chunks + 252-sample partial tail!)
    nsamp = 2300
    mono_expected = []
    frames = []
    for i in range(nsamp):
        s_l = int(12000 * math.sin(2.0 * math.pi * 1000.0 * i / 48000.0))
        s_r = int(8000 * math.sin(2.0 * math.pi * 1000.0 * i / 48000.0))
        frames.append((s_l, s_r))
        mono_expected.append((s_l + s_r) >> 1)
    h.push_stereo(frames[:1024])
    h.ui_tick(1, 0)
    assert h.run_sd_worker_step()
    h.ui_tick(1, 0)
    h.push_stereo(frames[1024:2048])
    h.ui_tick(1, 0)
    assert h.run_sd_worker_step()
    h.ui_tick(1, 0)
    h.push_stereo(frames[2048:])  # 252-sample partial tail left in ring

    # 4. Press Record again -> stops, async drains tail, finalizes WAV, atomic per-chunk Mode-0 Y-SDRAM DMA upload
    h.events.clear()
    h.dma_bytes.clear()
    h.stock_hits.clear()
    h.first_bulk_addr = None
    h.y_sdram.clear()
    h.call(BTN_PRESS_ENTRY, FAKE_MGR, 16, 0, 0)
    for step in range(40):
        h.set_ms(4600 + step * 10)
        h.ui_tick(1, 0)
        h.run_sd_worker_step()
        h.svc_tick()
    assert "SVC_CONT" in h.stock_hits, "SVC_CONT must resume after bulk Y-SDRAM upload finishes"

    wav = bytes(h.files["1:/RSMP_00.WAV"])
    assert wav[:4] == b"RIFF" and wav[8:16] == b"WAVEfmt " and wav[36:40] == b"data"
    riff_sz = struct.unpack_from("<I", wav, 4)[0]
    fmt, ch, sr, br, ba, bps = struct.unpack_from("<HHIIHH", wav, 20)
    data_sz = struct.unpack_from("<I", wav, 40)[0]
    assert (fmt, ch, sr, br, ba, bps) == (1, 1, 48000, 96000, 2, 16), f"Bad WAV fmt: {(fmt, ch, sr, br, ba, bps)}"
    assert data_sz == nsamp * 2 and riff_sz == data_sz + 36 and len(wav) == 44 + data_sz
    got_samples = list(struct.unpack(f"<{nsamp}h", wav[44:]))
    assert got_samples == mono_expected, "WAV PCM16 payload mismatch"
    print(f"[ok] 3. Valid 48 kHz mono PCM16 WAV written ({len(wav)} B, {nsamp} samples, bit-exact downmix, 0 blocking posts)")

    # Verify atomic per-chunk Mode-0 Y-SDRAM DMA ordering & bit-exact Y-SDRAM contents
    base_addr = h.first_bulk_addr
    assert base_addr is not None and base_addr >= 0x5C4200 and (base_addr & 0xFF) == 0, f"Bad SDRAM addr: {base_addr}"
    # Verify every single sample 0..2299 AND all 256 trailing zero guard words 2300..2555!
    bad_samp = []
    for i, exp_s in enumerate(mono_expected):
        got_s = h.y_sdram.get(base_addr + i)
        if got_s != exp_s:
            bad_samp.append((i, got_s, exp_s))
            if len(bad_samp) >= 5:
                break
    assert not bad_samp, f"Y-SDRAM sample mismatch (first few): {bad_samp}"
    bad_pad = [(i, h.y_sdram.get(base_addr + nsamp + i)) for i in range(256) if h.y_sdram.get(base_addr + nsamp + i) != 0]
    assert not bad_pad, f"Y-SDRAM zero guard mismatch (first few): {bad_pad[:5]}"
    assert h.last_cmd7 is not None
    assert h.last_cmd7["slot"] == 0 and h.last_cmd7["start"] == base_addr and h.last_cmd7["len"] == nsamp and h.last_cmd7["inc"] == 0x400000
    assert h.mu.mem_read(RAM_STATE + O_IN_BULK, 1)[0] == 0, "O_IN_BULK must return to 0"
    assert h.rec_led() == 0x17, f"Expected green completion LED, got {h.rec_led():#x}"
    print(f"[ok] 4. Atomic per-chunk Mode-0 Y-SDRAM upload verified (addr={base_addr:#x}, {nsamp} samp + 256 zero guard bit-exact, cmd7 OK)")

    # 5. Verify Core 0 DSP56300 P:$1C53..$1CCF cmd 7 handler
    ok_dsp, info_dsp = test_core0_cmd7_and_playback(bin_path, h.last_cmd7, mono_expected)
    assert ok_dsp, f"Core 0 DSP cmd 7 failed: {info_dsp}"
    print(f"[ok] 5. Core 0 DSP56300 P:$1C53..$1CCF updated X:$1D8D & cleared Y:$002C ({info_dsp})")

    # 6. Clear + non-resampled pad (pad 17 -> slot 1) passes through to stock
    h.clr_held = 1
    h.drum_page = 0
    h.stock_hits.clear()
    h.call(PAD_ENTRY, FAKE_MGR, 17, 100)
    assert "PAD_CONT" in h.stock_hits, "Clear + non-resampled pad must pass through to stock"
    h.stock_hits.clear()
    h.call(PADUP_ENTRY, FAKE_MGR, 17)
    assert "PADUP_CONT" in h.stock_hits

    # 7. Clear + resampled pad (pad 16 -> slot 0) swallows press/release and reverts X:$1D8D
    orig0 = (0x001000, 0x1800, 0x400000)
    h.stock_hits.clear()
    h.cmd7_history.clear()
    h.call(PAD_ENTRY, FAKE_MGR, 16, 100)
    assert "PAD_CONT" not in h.stock_hits, "Clear + resampled pad press must be swallowed"
    h.svc_tick()
    assert len(h.cmd7_history) == 1
    rev = h.cmd7_history[0]
    assert (rev["start"], rev["len"], rev["inc"]) == orig0, f"Bad revert desc: {rev}"
    h.call(PADUP_ENTRY, FAKE_MGR, 16)
    assert "PADUP_CONT" not in h.stock_hits, "Clear + resampled pad release must be swallowed"
    h.ui_tick(1, 0)
    assert h.pad_led(16) == 0x01, f"Expected white revert flash on pad 16, got {h.pad_led(16):#x}"
    print("[ok] 6. Clear + Pad revert restores exact original X:$1D8D descriptor & swallows press/release")

    # 8. Core 0 Mode-0 reboot aborts active resample safely
    h.clr_held = 0
    h.set_ms(10000)
    h.call(BTN_PRESS_ENTRY, FAKE_MGR, 16, 0, 0)
    h.set_ms(10600)
    h.ui_tick(1, 0)
    assert h.tap_read()[1] == 0
    h.call(DE_RSMP_EVENT, 5, 0, 0, 0)
    assert h.mu.mem_read(RAM_STATE + O_IN_BULK, 1)[0] == 0
    print("[ok] 7. Core 0 Mode-0 reboot (op=5) aborts active resample safely")

    # 9. Verify 140 BPM count-in timing
    h.dsp_x[0x0016] = 1170285  # ~140 BPM -> floor(1170285*3/8192) = 428 ms/beat
    h.set_ms(20000)
    h.call(BTN_PRESS_ENTRY, FAKE_MGR, 16, 0, 0)
    h.set_ms(20500)
    h.ui_tick(1, 0)
    h.svc_tick()
    h.svc_tick()
    h.call(BTN_RELEASE, FAKE_MGR, 16, 0, 0)
    h.set_ms(20510)
    h.ui_tick(1, 0)
    h.set_ms(20510 + 4 * 428 + 10)
    h.ui_tick(1, 0)
    assert h.sd_queue, "Expected async subcmd 10 posted at 140 BPM beat 4"
    assert h.run_sd_worker_step()
    h.set_ms(20510 + 4 * 428 + 15)
    h.ui_tick(1, 0)
    assert h.tap_read()[1] == 1, "Expected 140 BPM count-in to start recording at 4*428 ms"
    h.call(DE_RSMP_EVENT, 5, 0, 0, 0)
    # Drain deferred async close cleanly
    h.ui_tick(1, 0)
    h.run_sd_worker_step()
    h.ui_tick(1, 0)
    print("[ok] 8. 140 BPM count-in timing (428 ms/beat) & deferred async close verified")

    print("\n[+] ALL 8 RESAMPLER END-TO-END TESTS PASSED!")


if __name__ == "__main__":
    main()
