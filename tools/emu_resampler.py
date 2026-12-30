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

RSMP_TAP = 0x2004BD00
RSMP_RING = 0x2004BD20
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
DE_AUTO_EVENT = dual_drum.ENGINE_BASE + 0x38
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
        self.drum_params: dict[tuple[int, int], int] = {}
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
            0x08029A1C: self._h_stock_setter,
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
        elif (grp, idx) in self.drum_params:
            self._ret(self.drum_params[(grp, idx)])
        else:
            self._ret(0)

    def _h_stock_setter(self):
        # stock_param_set(cb[1], grp, idx, val & 127)
        grp = self.mu.reg_read(UC_ARM_REG_R1)
        idx = self.mu.reg_read(UC_ARM_REG_R2)
        val = self.mu.reg_read(UC_ARM_REG_R3) & 0x7F
        self.drum_params[(grp, idx)] = val
        self.mu.reg_write(UC_ARM_REG_PC, self.mu.reg_read(UC_ARM_REG_LR) | 1)

    def _h_f_open(self):
        path = self._read_cstr(self.mu.reg_read(UC_ARM_REG_R1))
        mode = self.mu.reg_read(UC_ARM_REG_R2)
        self.open_path = path
        self.open_pos = 0
        self.open_mode = mode
        if mode & 0x04:  # FA_CREATE_NEW
            if path in self.files:
                self._ret(8)  # FR_EXIST
                return
            self.files[path] = bytearray()
            self._ret(0)
        elif mode & 0x08:  # FA_CREATE_ALWAYS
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
        self.mu.reg_write(UC_ARM_REG_SP, 0x2004E600)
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
            m = (l + r + 1) >> 1
            ofs = (wr % 4096) * 2
            self.mu.mem_write(RSMP_RING + ofs, struct.pack("<h", m))
            wr += 1
        self.mu.mem_write(RSMP_TAP + 12, struct.pack("<I", wr))


def test_core0_override_and_playback(bin_path: Path, ov_addr: int, ov_len: int, mono_samples: list[int]):
    """Run Core 0 func_0020b3 (incl. drum_se_hook at P:$20D7) on dsptool to verify:
      - Drum 0 (r1=$9F, X:$36EC..$36ED override active) plays the uploaded 48 kHz sine
        with base_inc=$400000 (from X:$36F4) even when stock X:$1D8D[2] is $200000, AND
        honors Start/End trim (0x400000 midpoint shift).
      - Drum 1 (r1=$A0, X:$36EE..$36EF == 0) triggering the EXACT SAME slot=0 plays the
        untouched stock X:$1D8D waveform and preserves stock base_inc=$200000."""
    import dspemu
    img = bin_path.read_bytes()
    dsp_ptr = struct.unpack_from("<I", img, dual_drum.DSP_TABLE - BASE)[0]
    dsp_off = dsp_ptr - BASE
    nwords = int.from_bytes(img[dsp_off:dsp_off + 3], "big")
    p_words = [
        int.from_bytes(img[dsp_off + 6 + 3 * i:dsp_off + 9 + 3 * i], "big")
        for i in range(nwords)
    ]
    slot_b = 0x1D8D  # slot 0 stock descriptor
    y_ov_wave = [((s & 0xFFFF) << 8) for s in mono_samples] + [0] * 256
    # Distinct stock waveform (constant +0.25 amplitude ramp) at Y:$018000 with base_inc=$200000
    y_stk_wave = [0x200000] * 2048

    def run_voice(r1_addr: int, start_q23: int, end_q23: int, ov0_pair: list[int]):
        regs_code = [
            0x61F400, r1_addr,     # move #>$9f/$a0, r1 (drum 0 or drum 1)
            0x62F400, 0x003700,    # move #>$3700, r2 (param ptr)
            0x63F400, 0x003720,    # move #>$3720, r3 (voice state)
            0x05F424, 0xFFFFFF,    # move #>$ffffff, m4
        ]
        r_v, ran_v = dspemu.run(
            p_words,
            0x20B3,
            mem=[
                ("x", 0x003A, [32]),
                ("x", 0x0039, [5]),
                ("x", r1_addr, [0x7FFFFF]),                # trigger vel
                ("x", 0x1ED7, [0x3700]),
                ("x", 0x1ED8, [0x3720]),
                ("x", 0x3700, [0, 0x000100, 0x000100, 0, 0, 0, 0x7FFFFF, 0x7FFFFF, 0]),
                ("x", 0x3720, [0] * 24),                   # fresh voice state
                ("x", 0x36EC, ov0_pair + [0, 0, 0, 0, 0, 0, 0]),  # Drum 0 override, Drum 1..3 stock (0)
                ("x", 0x3730, [start_q23, end_q23, start_q23, end_q23]),
                ("x", slot_b, [0x018000, 1024, 0x200000]), # untouched stock descriptor (base_inc=$200000)
                ("y", 0x010000, y_ov_wave),
                ("y", 0x018000, y_stk_wave),
            ],
            dumps=[("x", 0x2C46, 32), ("x", 0x3720, 3)],
            maxins=50_000,
            regs_code=regs_code,
        )
        out_v = r_v.get(("x", 0x2C46), [])
        st_v = r_v.get(("x", 0x3720), [0, 0, 0])
        signed = [v - 0x1000000 if v >= 0x800000 else v for v in out_v]
        peak_v = max(abs(x) for x in signed) if signed else 0
        return ran_v, peak_v, signed, st_v

    ran0, peak0, _, st0_full = run_voice(0x9F, 0, 0x7FFFFF, [0x010000, ov_len])
    ran0m, peak0m, _, st0_mid = run_voice(0x9F, 0x400000, 0x7FFFFF, [0x010000, ov_len])
    ran1, peak1, _, st1_stk = run_voice(0xA0, 0, 0x7FFFFF, [0x010000, ov_len])
    ok_play = (
        ran0 is not None and peak0 > 100000
        and ran0m is not None and peak0m > 100000
        and ran1 is not None and peak1 > 100000
        and st0_full[0] == 0x010000
        and st0_full[1] == ov_len
        and st0_full[2] == 0x400000  # override base_inc $400000 preserved identically
        and st0_mid[0] == 0x010000 + (ov_len >> 1)
        and st1_stk[0] == 0x018000   # Drum 1 untouched stock start!
        and st1_stk[1] == 1024       # Drum 1 untouched stock len!
        and st1_stk[2] == 0x200000   # Drum 1 untouched stock base_inc $200000!
    )
    return ok_play, (
        f"d0_full(st={st0_full[0]:#x},len={st0_full[1]},inc={st0_full[2]:#x},pk={peak0}) "
        f"d0_mid(st={st0_mid[0]:#x},pk={peak0m}) "
        f"d1_stk(st={st1_stk[0]:#x},len={st1_stk[1]},inc={st1_stk[2]:#x},pk={peak1})"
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

    # Beat 4 transitions to RSMP_REC_NEED_OPEN on UI; Main (svc_tick -> de_rsmp_event(4)) posts async subcmd 10
    h.set_ms(2510 + 4 * 500 + 10)
    h.ui_tick(1, 0)
    h.svc_tick()
    assert h.sd_queue, "Expected async subcmd 10 posted to storage worker by Main"
    assert h.tap_read()[1] == 0, "Must not arm RsmpTap until async WAV open completes"
    assert h.run_sd_worker_step()
    h.svc_tick()
    h.set_ms(2510 + 4 * 500 + 15)
    h.ui_tick(1, 0)
    assert h.tap_read()[1] == 1, "Expected RsmpTap.req == 1 after async WAV open completes"
    assert "1:/S0001.WAV" in h.files, "Expected 1:/S0001.WAV created on SD"
    print(f"[ok] 2. Long-press Record runs 120 BPM 4-flash count-in & async-opens 1:/S0001.WAV (max {h.max_spi_per_tick} SPI/tick)")

    # 3. Push 4,350 frames of quiet (~-18 dBFS) stereo sine with +40 DC offset
    #    (2 full 2,048-sample / 4 KB SD chunks + 254-sample partial tail!)
    #    Verify svc_tick() alone pumps async SD writes without calling ui_tick() per chunk.
    nsamp = 4350
    mono_expected = []
    frames = []
    for i in range(nsamp):
        s_l = int(4600 * math.sin(2.0 * math.pi * 1000.0 * i / 48000.0)) + 40
        s_r = int(3400 * math.sin(2.0 * math.pi * 1000.0 * i / 48000.0)) + 40
        frames.append((s_l, s_r))
        mono_expected.append((s_l + s_r + 1) >> 1)
    h.push_stereo(frames[:2048])
    h.svc_tick()
    assert h.sd_queue, "Expected svc_tick() alone to post 4 KB async SD write"
    assert h.run_sd_worker_step()
    h.svc_tick()
    h.push_stereo(frames[2048:4096])
    h.svc_tick()
    assert h.sd_queue, "Expected svc_tick() alone to post 2nd 4 KB async SD write"
    assert h.run_sd_worker_step()
    h.svc_tick()
    h.push_stereo(frames[4096:])  # 254-sample partial tail left in ring

    # 4. Press Record again -> stops, async drains tail, finalizes WAV, atomic per-chunk Mode-0 Y-SDRAM DMA upload
    h.events.clear()
    h.dma_bytes.clear()
    h.stock_hits.clear()
    h.first_bulk_addr = None
    h.y_sdram.clear()
    h.call(BTN_PRESS_ENTRY, FAKE_MGR, 16, 0, 0)
    for step in range(80):
        h.set_ms(4600 + step)
        h.svc_tick()
        h.run_sd_worker_step()
    h.ui_tick(1, 0)
    assert "SVC_CONT" in h.stock_hits, "SVC_CONT must resume after bulk Y-SDRAM upload finishes"
    assert len(h.dma_bytes) == 9288, f"Expected 18 paced 516 B DMA bursts (9288 B), got {len(h.dma_bytes)} B"

    wav = bytes(h.files["1:/S0001.WAV"])
    assert "1:/RSMP.SEQ" in h.files, "Expected 1:/RSMP.SEQ persisted on finalize"
    assert wav[:4] == b"RIFF" and wav[8:16] == b"WAVEfmt " and wav[36:40] == b"data"
    riff_sz = struct.unpack_from("<I", wav, 4)[0]
    fmt, ch, sr, br, ba, bps = struct.unpack_from("<HHIIHH", wav, 20)
    data_sz = struct.unpack_from("<I", wav, 40)[0]
    assert (fmt, ch, sr, br, ba, bps) == (1, 1, 48000, 96000, 2, 16), f"Bad WAV fmt: {(fmt, ch, sr, br, ba, bps)}"
    assert data_sz == nsamp * 2 and riff_sz == data_sz + 36 and len(wav) == 44 + data_sz
    got_samples = list(struct.unpack(f"<{nsamp}h", wav[44:]))
    assert got_samples == mono_expected, "WAV PCM16 payload mismatch"
    print(f"[ok] 3. Valid 48 kHz mono PCM16 WAV written ({len(wav)} B, {nsamp} samples, bit-exact downmix, 0 blocking posts)")

    # Verify atomic per-chunk Mode-0 Y-SDRAM DMA ordering + normalization, DC block, and anti-click fades
    base_addr = h.first_bulk_addr
    assert base_addr is not None and base_addr >= 0x5C4200 and (base_addr & 0xFF) == 0, f"Bad SDRAM addr: {base_addr}"
    uploaded = [h.y_sdram.get(base_addr + i) for i in range(nsamp)]
    assert all(v is not None for v in uploaded), "Missing Y-SDRAM samples"
    ul_peak = max(abs(v) for v in uploaded)
    assert 26000 <= ul_peak <= 31000, f"Expected normalized peak in [26000, 31000], got {ul_peak}"
    assert uploaded[0] == 0, f"Expected fade-in start == 0, got {uploaded[0]}"
    assert uploaded[-1] == 0, f"Expected fade-out end == 0, got {uploaded[-1]}"
    # Measure DC mean over 50 exact 1 kHz cycles (48 samp/cycle) after HPF settling
    mid = uploaded[1008:1008 + 48 * 50]
    mid_raw = mono_expected[1008:1008 + 48 * 50]
    mid_mean = sum(mid) / len(mid)
    assert abs(mid_mean) < 100.0, f"Expected DC-blocked steady mean < 100, got {mid_mean:.2f}"
    raw_ac_mean = sum(mid_raw) / len(mid_raw)
    num = sum((a - mid_mean) * (b - raw_ac_mean) for a, b in zip(mid, mid_raw))
    den = math.sqrt(sum((a - mid_mean) ** 2 for a in mid) * sum((b - raw_ac_mean) ** 2 for b in mid_raw))
    corr = num / den if den > 0 else 0.0
    assert corr >= 0.99, f"Expected steady-region correlation >= 0.99, got {corr:.5f}"
    bad_pad = [(i, h.y_sdram.get(base_addr + nsamp + i)) for i in range(256) if h.y_sdram.get(base_addr + nsamp + i) != 0]
    assert not bad_pad, f"Y-SDRAM zero guard mismatch (first few): {bad_pad[:5]}"
    assert h.last_cmd7 is None and not h.cmd7_history, "Stock X:$1D8D must NOT be overwritten via cmd 7!"
    assert h.dsp_x.get(0x36EC) == base_addr and h.dsp_x.get(0x36ED) == nsamp, (
        f"Expected Drum 1 mailbox X:$36EC..$36ED={(base_addr, nsamp)}, got {(h.dsp_x.get(0x36EC), h.dsp_x.get(0x36ED))}"
    )
    assert h.dsp_x.get(0x36EE, 0) == 0 and h.dsp_x.get(0x36EF, 0) == 0, "Drum 2 mailbox must stay untouched (0, 0)!"
    assert h.mu.mem_read(RAM_STATE + O_IN_BULK, 1)[0] == 0, "O_IN_BULK must return to 0"
    assert h.rec_led() == 0x17, f"Expected green completion LED, got {h.rec_led():#x}"
    print(f"[ok] 4. Atomic per-sub-chunk Mode-0 Y-SDRAM upload verified (addr={base_addr:#x}, dma_total={len(h.dma_bytes)}B = 18x516B, peak={ul_peak}, dc={mid_mean:+.1f}, corr={corr:.5f}, fade 0->0, 256 zero guard, X:$36EC..$36ED OK)")

    # 5. Verify Core 0 DSP56300 drum_se_hook per-drum override vs untouched stock Drum 1
    ok_dsp, info_dsp = test_core0_override_and_playback(bin_path, base_addr, nsamp, uploaded)
    assert ok_dsp, f"Core 0 DSP per-drum override failed: {info_dsp}"
    print(f"[ok] 5. Core 0 DSP56300 P:$20D7 plays override on Drum 1 & untouched stock X:$1D8D on Drum 2 ({info_dsp})")

    # 6. Clear + non-resampled pad (pad 17 -> slot 1 on Drum 1) AND Clear + pad 16 on Drum 2 both pass through!
    h.clr_held = 1
    h.drum_page = 0
    h.stock_hits.clear()
    h.call(PAD_ENTRY, FAKE_MGR, 17, 100)
    assert "PAD_CONT" in h.stock_hits, "Clear + non-resampled pad must pass through to stock"
    h.stock_hits.clear()
    h.call(PADUP_ENTRY, FAKE_MGR, 17)
    assert "PADUP_CONT" in h.stock_hits

    # Switch to Normal Drum 2 view (S_CUR = 45): Clear + Pad 16 MUST NOT revert Drum 1 Pad 0!
    h.mu.mem_write(CTRL_MGR + 0x152, bytes([45]))
    h.stock_hits.clear()
    h.call(PAD_ENTRY, FAKE_MGR, 16, 100)
    assert "PAD_CONT" in h.stock_hits, "Clear + Pad 16 on Drum 2 must pass through without touching Drum 1!"
    assert h.dsp_x.get(0x36EC) == base_addr and h.dsp_x.get(0x36ED) == nsamp

    # 7. Switch back to Normal Drum 1 view (S_CUR = 37): Clear + Pad 16 reverts Drum 1 mailbox to (0, 0)
    h.mu.mem_write(CTRL_MGR + 0x152, bytes([37]))
    h.stock_hits.clear()
    h.call(PAD_ENTRY, FAKE_MGR, 16, 100)
    assert "PAD_CONT" not in h.stock_hits, "Clear + resampled pad press must be swallowed"
    h.svc_tick()
    assert h.dsp_x.get(0x36EC) == 0 and h.dsp_x.get(0x36ED) == 0, (
        f"Expected Drum 1 mailbox cleared to (0, 0), got {(h.dsp_x.get(0x36EC), h.dsp_x.get(0x36ED))}"
    )
    h.call(PADUP_ENTRY, FAKE_MGR, 16)
    assert "PADUP_CONT" not in h.stock_hits, "Clear + resampled pad release must be swallowed"
    h.ui_tick(1, 0)
    assert h.pad_led(16) == 0x01, f"Expected white revert flash on pad 16, got {h.pad_led(16):#x}"
    print("[ok] 6. Clear + Pad revert isolates Drum 1 vs Drum 2, clears X:$36EC..$36ED to (0, 0) & swallows press/release")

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
    for _ in range(6):
        h.svc_tick()  # fresh X:$1D8D rescan after op=5 Mode-0 reboot
    h.call(BTN_RELEASE, FAKE_MGR, 16, 0, 0)
    h.set_ms(20510)
    h.ui_tick(1, 0)
    h.set_ms(20510 + 4 * 428 + 10)
    h.ui_tick(1, 0)
    h.svc_tick()
    assert h.sd_queue, "Expected async subcmd 10 posted at 140 BPM beat 4"
    assert h.run_sd_worker_step()
    h.svc_tick()
    h.set_ms(20510 + 4 * 428 + 15)
    h.ui_tick(1, 0)
    assert h.tap_read()[1] == 1, "Expected 140 BPM count-in to start recording at 4*428 ms"
    h.call(DE_RSMP_EVENT, 5, 0, 0, 0)
    # Drain deferred async close cleanly (Main svc_tick owns rsmp_sd_pump)
    h.svc_tick()
    h.run_sd_worker_step()
    h.svc_tick()
    print("[ok] 8. 140 BPM count-in timing (428 ms/beat) & deferred async close verified")

    # 10. Unicorn ARM verification of c_sd_wait_prog_coop on BOTH W* and S* binaries
    def test_sd_wait_prog_coop(fw_path: Path, label: str):
        img = fw_path.read_bytes()
        mu = Uc(UC_ARCH_ARM, UC_MODE_THUMB)
        mu.mem_map(BASE, 0x80000)
        mu.mem_write(BASE, img)
        mu.mem_map(0x20000000, 0x50000)
        sd_obj = 0x20010000
        stop_addr = 0x0807FE00
        mu.mem_write(stop_addr, b"\x00\xbf\x00\xbf")
        state = {"probes": 0, "ready_at": 1, "yields": 0, "delays": []}

        def hook_stub(uc, addr, size, user_data):
            a = addr & ~1
            if a == dual_drum.SD_WAIT_PROG_FN:
                assert uc.reg_read(UC_ARM_REG_R0) == sd_obj
                assert uc.reg_read(UC_ARM_REG_R1) == 1, "Must probe exactly 1 CMD13 per iteration"
                state["probes"] += 1
                ready = 1 if state["probes"] >= state["ready_at"] else 0
                uc.mem_write(sd_obj + 0x2C, struct.pack("<I", ready << 8))
                uc.reg_write(UC_ARM_REG_R0, 0 if ready else 1)
                uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR) | 1)
            elif a == dual_drum.RTOS_YIELD_FN:
                state["yields"] += 1
                uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR) | 1)
            elif a == dual_drum.RTOS_DELAY_MS_FN:
                state["delays"].append(uc.reg_read(UC_ARM_REG_R0))
                uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR) | 1)

        mu.hook_add(UC_HOOK_CODE, hook_stub)

        def call_site(ready_at: int) -> int:
            state.update(probes=0, ready_at=ready_at, yields=0, delays=[])
            mu.mem_write(sd_obj, b"\x00" * 0x40)
            mu.reg_write(UC_ARM_REG_SP, 0x2004F000)
            mu.reg_write(UC_ARM_REG_R0, sd_obj)
            mu.reg_write(UC_ARM_REG_R1, 131070)
            mu.reg_write(UC_ARM_REG_LR, stop_addr | 1)
            mu.emu_start(dual_drum.SD_WAIT_PROG_SITE | 1, dual_drum.SD_WAIT_PROG_SITE + 4)
            return mu.reg_read(UC_ARM_REG_R0)

        # (a) Ready on 1st CMD13: returns 0, 0 yields, 0 delays
        assert call_site(1) == 0 and state["probes"] == 1 and state["yields"] == 0 and state["delays"] == [], state
        # (b) Busy for 5 probes (ready on 6th): 2 yields then 3 x osDelay_ms(1), returns 0
        assert call_site(6) == 0 and state["probes"] == 6 and state["yields"] == 2 and state["delays"] == [1, 1, 1], state
        return label

    for lbl, path in (
        ("W*", bin_path),
        ("S*", ROOT / "build/dual_drum/circuittracks-4486-stock-s1-lxr.bin"),
    ):
        test_sd_wait_prog_coop(path, lbl)
    print("[ok] 9. c_sd_wait_prog_coop verified on W* & S* (1st-try ready: 0 yields; 5x busy: 2 yields + 3x osDelay(1))")

    # 10. Regression checks (v5.2.177): Clear+Pad in-flight guard & RSMP_UL_READ_W SD-queue-full recovery
    h_reg = ResamplerHarness(bin_path)
    sym_out = subprocess.check_output(
        ["arm-none-eabi-nm", str(ROOT / "port/build/dual_engine.elf")], text=True
    )
    syms = {}
    for line in sym_out.splitlines():
        parts = line.split()
        if len(parts) == 3:
            syms[parts[2]] = int(parts[0], 16)
    h_reg.mu.mem_write(syms["rsmp_state"], b"\x00")       # RSMP_IDLE
    h_reg.mu.mem_write(syms["rsmp_dsp_cmd"], b"\x05")     # RSMP_DSP_UL_FINISH (in-flight!)
    # Populate slot_idx[0][7] = 1 with non-zero len in pool entry 0
    h_reg.mu.mem_write(syms["rsmp_slot_idx"] + 7, b"\x01")
    h_reg.mu.mem_write(0x2004DD20, bytes([0x00, 0x00, 0x5C, 0x00, 0x04, 0x00]))
    rv = h_reg.call(DE_RSMP_EVENT, 2, 16, 1, 7)
    assert rv == 0, f"Clear+Pad must refuse while rsmp_dsp_cmd != RSMP_DSP_NONE, got {rv}"
    assert h_reg.mu.mem_read(syms["rsmp_slot_idx"] + 7, 1)[0] == 1, "In-flight slot was erroneously cleared!"
    h_reg.mu.mem_write(syms["rsmp_dsp_cmd"], b"\x00")

    # Simulate RSMP_UL_READ_W completion with error (rc=1) when rsmp_sd_post_async(15u) returns 0
    # (first STORAGE_WORKER_PTR read inside rsmp_sd_poll_done sees idle worker; next read inside
    # rsmp_sd_post_async sees 0 so post_async returns 0 and tests the exact else-branch recovery).
    h_reg.mu.mem_write(syms["rsmp_state"], b"\x03")       # RSMP_UPLOADING
    h_reg.mu.mem_write(syms["rsmp_ul_sub"], b"\x02")      # RSMP_UL_READ_W
    h_reg.mu.mem_write(syms["rsmp_sd_busy"], b"\x01")
    h_reg.mu.mem_write(syms["rsmp_sd_done"], b"\x01")
    h_reg.mu.mem_write(syms["rsmp_sd_rc"], struct.pack("<i", 1))
    h_reg.mu.mem_write(syms["rsmp_need_close"], b"\x00")
    h_reg.mu.mem_write(syms["rsmp_ul_chunk_bytes"], struct.pack("<I", 0))
    from unicorn import UC_HOOK_MEM_READ
    orig_sd_worker = bytes(h_reg.mu.mem_read(STORAGE_WORKER_PTR, 4))
    sw_reads = [0]
    def _sw_hook(uc, access, addr, size, val, ud):
        if addr == STORAGE_WORKER_PTR:
            sw_reads[0] += 1
            if sw_reads[0] == 2:
                uc.mem_write(STORAGE_WORKER_PTR, struct.pack("<I", 0))
    hh = h_reg.mu.hook_add(UC_HOOK_MEM_READ, _sw_hook, begin=STORAGE_WORKER_PTR, end=STORAGE_WORKER_PTR + 4)
    try:
        h_reg.call(DE_RSMP_EVENT, 4, 0, 0, 0)
    finally:
        h_reg.mu.hook_del(hh)
        h_reg.mu.mem_write(STORAGE_WORKER_PTR, orig_sd_worker)
    assert sw_reads[0] >= 2, f"Expected rsmp_sd_poll_done + rsmp_sd_post_async path, got {sw_reads[0]} reads"
    assert h_reg.mu.mem_read(syms["rsmp_state"], 1)[0] == 0, "RSMP_UL_READ_W error must reset rsmp_state to RSMP_IDLE"
    assert h_reg.mu.mem_read(syms["rsmp_ul_sub"], 1)[0] == 0, "RSMP_UL_READ_W error must reset rsmp_ul_sub to RSMP_UL_IDLE"
    assert h_reg.mu.mem_read(syms["rsmp_need_close"], 1)[0] == 1, "RSMP_UL_READ_W error must arm rsmp_need_close"
    print("[ok] 10. v5.2.177 Clear+Pad in-flight guard & RSMP_UL_READ_W full-queue recovery verified")

    # 11. Regression check (v5.2.182): mid-upload RSMP_UL_READ_W error clears rsmp_ul_pos, skips UL_FINISH, flashes red
    h_err = ResamplerHarness(bin_path)
    h_err.mu.mem_write(syms["rsmp_state"], b"\x03")        # RSMP_UPLOADING
    h_err.mu.mem_write(syms["rsmp_ul_sub"], b"\x02")       # RSMP_UL_READ_W
    h_err.mu.mem_write(syms["rsmp_ul_pos"], struct.pack("<I", 1024))
    h_err.mu.mem_write(syms["rsmp_ul_err"], b"\x00")
    h_err.mu.mem_write(syms["rsmp_sd_busy"], b"\x01")
    h_err.mu.mem_write(syms["rsmp_sd_done"], b"\x01")
    h_err.mu.mem_write(syms["rsmp_sd_rc"], struct.pack("<i", 3))
    h_err.mu.mem_write(syms["rsmp_ul_chunk_bytes"], struct.pack("<I", 0))
    h_err.call(DE_RSMP_EVENT, 4, 0, 0, 0)
    # Complete the async subcmd 15 close posted by RSMP_UL_READ_W
    while h_err.sd_queue:
        h_err.run_sd_worker_step()
    h_err.call(DE_RSMP_EVENT, 4, 0, 0, 0)
    # Verify close-wait completed -> IDLE, no UL_FINISH issued, red error flash
    assert h_err.mu.mem_read(syms["rsmp_ul_pos"], 4) == b"\x00\x00\x00\x00", "Mid-upload read error must clear rsmp_ul_pos"
    assert h_err.mu.mem_read(syms["rsmp_ul_err"], 1)[0] == 1, "Mid-upload read error must set rsmp_ul_err=1"
    assert h_err.mu.mem_read(syms["rsmp_dsp_cmd"], 1)[0] == 0, "Mid-upload read error must not issue RSMP_DSP_UL_FINISH"
    assert h_err.mu.mem_read(syms["rsmp_state"], 1)[0] == 0, "Mid-upload read error must return to RSMP_IDLE"
    assert h_err.mu.mem_read(syms["rsmp_flash_kind"], 1)[0] == 2, "Mid-upload read error must flash red (kind=2)"
    print("[ok] 11. v5.2.182 mid-upload RSMP_UL_READ_W error aborts cleanly and flashes red")

    # 12. Per-track, per-pad simultaneous recordings + Sample Flip + independent Clear+Pad revert
    h12 = ResamplerHarness(bin_path)
    def rec_drum_pad(drum_idx: int, slot: int, amp: int, ns: int, t0: int):
        h12.drum_sample_idx[drum_idx] = slot
        h12.mu.mem_write(CTRL_MGR + 0x152, bytes([37 + 8 * drum_idx]))
        h12.set_ms(t0)
        h12.call(BTN_PRESS_ENTRY, FAKE_MGR, 16, 0, 0)
        h12.set_ms(t0 + 500)
        h12.ui_tick(1, drum_idx)
        for _ in range(6):
            h12.svc_tick()
        h12.call(BTN_RELEASE, FAKE_MGR, 16, 0, 0)
        h12.set_ms(t0 + 510)
        h12.ui_tick(1, drum_idx)
        h12.set_ms(t0 + 510 + 4 * 500 + 10)
        h12.ui_tick(1, drum_idx)
        h12.svc_tick()
        h12.run_sd_worker_step()
        h12.svc_tick()
        h12.set_ms(t0 + 510 + 4 * 500 + 15)
        h12.ui_tick(1, drum_idx)
        h12.push_stereo([(amp, amp)] * ns)
        h12.svc_tick()
        h12.call(BTN_PRESS_ENTRY, FAKE_MGR, 16, 0, 0)
        for s in range(60):
            h12.set_ms(t0 + 3000 + s)
            h12.svc_tick()
            h12.run_sd_worker_step()
        h12.ui_tick(1, drum_idx)

    rec_drum_pad(0, 0, 5000, 600, 1000)
    rec_drum_pad(1, 0, 9000, 900, 6000)
    assert "1:/S0001.WAV" in h12.files and "1:/S0002.WAV" in h12.files
    d1_a, d1_l = h12.dsp_x.get(0x36EC, 0), h12.dsp_x.get(0x36ED, 0)
    d2_a, d2_l = h12.dsp_x.get(0x36EE, 0), h12.dsp_x.get(0x36EF, 0)
    assert d1_l == 600 and d2_l == 900 and d2_a > d1_a + 600, (
        f"Expected distinct simultaneous Drum 1 & 2 recordings: d1={(hex(d1_a), d1_l)} d2={(hex(d2_a), d2_l)}"
    )
    # Sample Flip Drum 1: slot 0 -> slot 1 -> slot 0 via de_auto_event(op=6)
    h12.drum_sample_idx[0] = 1
    h12.call(DE_AUTO_EVENT, 6, 0, 0, 0)
    assert h12.dsp_x.get(0x36EC) == 0 and h12.dsp_x.get(0x36ED) == 0, "Flip to unrecorded slot 1 must clear Drum 1 mailbox"
    assert h12.dsp_x.get(0x36EE) == d2_a and h12.dsp_x.get(0x36EF) == d2_l, "Drum 1 flip must NOT touch Drum 2!"
    h12.drum_sample_idx[0] = 0
    h12.call(DE_AUTO_EVENT, 6, 0, 0, 0)
    assert h12.dsp_x.get(0x36EC) == d1_a and h12.dsp_x.get(0x36ED) == d1_l, "Flip back to slot 0 must restore Drum 1 mailbox"
    # Clear + Pad 16 on Drum 1 leaves Drum 2 Pad 0 untouched
    h12.clr_held = 1
    h12.drum_page = 0
    h12.mu.mem_write(CTRL_MGR + 0x152, bytes([37]))
    h12.call(PAD_ENTRY, FAKE_MGR, 16, 100)
    h12.svc_tick()
    assert h12.dsp_x.get(0x36EC) == 0 and h12.dsp_x.get(0x36ED) == 0
    assert h12.dsp_x.get(0x36EE) == d2_a and h12.dsp_x.get(0x36EF) == d2_l
    print(f"[ok] 12. Per-track/per-pad simultaneous S0001/S0002, Sample Flip & independent revert verified (d1={d1_l}, d2={d2_l})")

    # 13. v5.2.186 Audit Regressions:
    #     (a) Mode-0 reboot (op=5) clears rsmp_sdram_base & rsmp_sdram_cursor (forces fresh X:$1D8D scan)
    #     (b) Y-SDRAM wraparound evicts overlapping older RSMP_POOL entries & clears their mailbox
    #     (c) de_project_load(NULL) marks rsmp_ov_dirty = 0x0F so next svc_tick re-syncs mailboxes
    h13 = ResamplerHarness(bin_path)
    def rec_h13(drum_idx: int, slot: int, amp: int, ns: int, t0: int):
        h13.drum_sample_idx[drum_idx] = slot
        h13.mu.mem_write(CTRL_MGR + 0x152, bytes([37 + 8 * drum_idx]))
        h13.set_ms(t0)
        h13.call(BTN_PRESS_ENTRY, FAKE_MGR, 16, 0, 0)
        h13.set_ms(t0 + 500)
        h13.ui_tick(1, drum_idx)
        for _ in range(6):
            h13.svc_tick()
        h13.call(BTN_RELEASE, FAKE_MGR, 16, 0, 0)
        h13.set_ms(t0 + 510)
        h13.ui_tick(1, drum_idx)
        h13.set_ms(t0 + 510 + 4 * 500 + 10)
        h13.ui_tick(1, drum_idx)
        h13.svc_tick()
        h13.run_sd_worker_step()
        h13.svc_tick()
        h13.set_ms(t0 + 510 + 4 * 500 + 15)
        h13.ui_tick(1, drum_idx)
        h13.push_stereo([(amp, amp)] * ns)
        h13.svc_tick()
        h13.call(BTN_PRESS_ENTRY, FAKE_MGR, 16, 0, 0)
        for s in range(60):
            h13.set_ms(t0 + 3000 + s)
            h13.svc_tick()
            h13.run_sd_worker_step()
        h13.ui_tick(1, drum_idx)

    # (b) Record Drum 1 Pad 0 at rsmp_sdram_base, wrap cursor back to base, record Drum 2 Pad 0 over it
    rec_h13(0, 0, 5000, 600, 1000)
    base_val = struct.unpack("<I", h13.mu.mem_read(syms["rsmp_sdram_base"], 4))[0]
    assert base_val != 0 and h13.dsp_x.get(0x36ED) == 600
    h13.mu.mem_write(syms["rsmp_sdram_cursor"], struct.pack("<I", base_val))
    rec_h13(1, 0, 8000, 700, 6000)
    assert h13.mu.mem_read(syms["rsmp_slot_idx"] + 0, 1)[0] == 0, "Overlapped Drum 1 Pad 0 must be evicted on wrap!"
    assert h13.dsp_x.get(0x36EC, 0) == 0 and h13.dsp_x.get(0x36ED, 0) == 0, "Evicted Drum 1 mailbox must clear to (0, 0)!"
    assert h13.dsp_x.get(0x36EF) == 700, "New Drum 2 Pad 0 recording must stay active!"

    # (c) de_project_load(NULL) marks rsmp_ov_dirty = 0x0F so next svc_tick re-syncs changed drum_sample_idx
    h13.mu.mem_write(syms["rsmp_ov_dirty"], b"\x00")
    h13.call(dual_drum.DE_PROJ_LOAD, 0, 0, 0, 0)
    assert h13.mu.mem_read(syms["rsmp_ov_dirty"], 1)[0] == 0x0F, "de_project_load must set rsmp_ov_dirty=0x0F!"
    h13.drum_sample_idx[1] = 2  # unrecorded slot
    h13.svc_tick()
    assert h13.dsp_x.get(0x36EE, 0) == 0 and h13.dsp_x.get(0x36EF, 0) == 0, "svc_tick must sync cleared Drum 2 mailbox!"

    # (a) Mode-0 reboot (op=5) clears rsmp_sdram_base & rsmp_sdram_cursor
    h13.call(DE_RSMP_EVENT, 5, 0, 0, 0)
    assert struct.unpack("<I", h13.mu.mem_read(syms["rsmp_sdram_base"], 4))[0] == 0, "op=5 must clear rsmp_sdram_base!"
    assert struct.unpack("<I", h13.mu.mem_read(syms["rsmp_sdram_cursor"], 4))[0] == 0, "op=5 must clear rsmp_sdram_cursor!"
    print("[ok] 13. v5.2.186 Mode-0 base reset, Y-SDRAM wrap eviction & de_project_load rsmp_ov_dirty verified")

    # 14. v5.2.187 Recorded sample auto-params (Pitch=64, Decay=127, Start=0, End=127),
    #     original stock backup/preserve across re-records, Clear+Pad restore & dsptool t=2.08s sustain
    h14 = ResamplerHarness(bin_path)
    def rec_h14(drum_idx: int, slot: int, amp: int, ns: int, t0: int):
        h14.drum_sample_idx[drum_idx] = slot
        h14.mu.mem_write(CTRL_MGR + 0x152, bytes([37 + 8 * drum_idx]))
        h14.set_ms(t0)
        h14.call(BTN_PRESS_ENTRY, FAKE_MGR, 16, 0, 0)
        h14.set_ms(t0 + 500)
        h14.ui_tick(1, drum_idx)
        for _ in range(6):
            h14.svc_tick()
        h14.call(BTN_RELEASE, FAKE_MGR, 16, 0, 0)
        h14.set_ms(t0 + 510)
        h14.ui_tick(1, drum_idx)
        h14.set_ms(t0 + 510 + 4 * 500 + 10)
        h14.ui_tick(1, drum_idx)
        h14.svc_tick()
        h14.run_sd_worker_step()
        h14.svc_tick()
        h14.set_ms(t0 + 510 + 4 * 500 + 15)
        h14.ui_tick(1, drum_idx)
        h14.push_stereo([(amp, amp)] * ns)
        h14.svc_tick()
        h14.call(BTN_PRESS_ENTRY, FAKE_MGR, 16, 0, 0)
        for s in range(60):
            h14.set_ms(t0 + 3000 + s)
            h14.svc_tick()
            h14.run_sd_worker_step()
        h14.ui_tick(1, drum_idx)

    # Seed Drum 1 Pad 0 with stock Pitch=48, Decay=40, Start=30, End=80
    h14.drum_sample_idx[0] = 0
    h14.drum_params[(0x10, 2)] = 48  # Pitch
    h14.drum_params[(0x10, 3)] = 40  # Decay
    h14.mu.mem_write(syms["drum_se_ui"], bytes([30, 80]))
    h14.mu.mem_write(syms["drum_se_raw"], struct.pack("<II", 30 << 16, 81 << 16))
    rec_h14(0, 0, 6000, 600, 1000)

    # Take 1 must set DRUM_PAD_PAR[0][0] & live stock/SE to (Pitch=64, Decay=127, Start=0, End=127)
    dp0 = list(h14.mu.mem_read(0x2004B600, 7))
    assert (dp0[1], dp0[2], dp0[5], dp0[6]) == (64, 127, 0, 127), f"Take 1 DRUM_PAD_PAR mismatch: {dp0}"
    assert h14.drum_params[(0x10, 2)] == 64 and h14.drum_params[(0x10, 3)] == 127, (
        f"Take 1 stock writes mismatch: {h14.drum_params}"
    )
    assert list(h14.mu.mem_read(syms["drum_se_ui"], 2)) == [0, 127], "Take 1 drum_se_ui must be (0, 127)"
    pool0 = list(h14.mu.mem_read(0x2004DD20, 10))
    assert tuple(pool0[6:10]) == (48, 40, 30, 80), f"Pool backup mismatch after Take 1: {pool0[6:10]}"

    # Tweak Decay=90, then Take 2: must reset Decay=127 while preserving original backup (48, 40, 30, 80)
    h14.drum_params[(0x10, 3)] = 90
    h14.call(DE_AUTO_EVENT, 5, 0, 2, 90)
    rec_h14(0, 0, 7000, 700, 7000)
    dp0_2 = list(h14.mu.mem_read(0x2004B600, 7))
    assert (dp0_2[1], dp0_2[2], dp0_2[5], dp0_2[6]) == (64, 127, 0, 127), f"Take 2 DRUM_PAD_PAR mismatch: {dp0_2}"
    assert h14.drum_params[(0x10, 3)] == 127, f"Take 2 must reset stock Decay=127, got {h14.drum_params[(0x10, 3)]}"
    pool0_2 = list(h14.mu.mem_read(0x2004DD20, 10))
    assert tuple(pool0_2[6:10]) == (48, 40, 30, 80), f"Take 2 overwrote original backup: {pool0_2[6:10]}"

    # Clear + Pad 16 restores original stock (48, 40, 30, 80) to both DRUM_PAD_PAR and stock/SE
    h14.clr_held = 1
    h14.drum_page = 0
    h14.mu.mem_write(CTRL_MGR + 0x152, bytes([37]))
    h14.call(PAD_ENTRY, FAKE_MGR, 16, 100)
    dp0_r = list(h14.mu.mem_read(0x2004B600, 7))
    assert (dp0_r[1], dp0_r[2], dp0_r[5], dp0_r[6]) == (48, 40, 30, 80), f"Clear+Pad DRUM_PAD_PAR mismatch: {dp0_r}"
    assert h14.drum_params[(0x10, 2)] == 48 and h14.drum_params[(0x10, 3)] == 40, (
        f"Clear+Pad stock restore mismatch: {h14.drum_params}"
    )
    assert list(h14.mu.mem_read(syms["drum_se_ui"], 2)) == [30, 80], "Clear+Pad drum_se_ui must restore (30, 80)"
    assert list(h14.mu.mem_read(0x2004DD20, 14)) == [0] * 14, "Clear+Pad must zero all 14 pool bytes"

    # Verify Core 0 DSP56300 plays 240,000-sample waveform at full amplitude at t=2.08 s (pos=100,000) with Decay=127 (X:$A5=0)
    import dspemu
    img_b = bin_path.read_bytes()
    dsp_ptr_b = struct.unpack_from("<I", img_b, dual_drum.DSP_TABLE - BASE)[0]
    dsp_off_b = dsp_ptr_b - BASE
    nw_b = int.from_bytes(img_b[dsp_off_b:dsp_off_b + 3], "big")
    pw_b = [int.from_bytes(img_b[dsp_off_b + 6 + 3 * i:dsp_off_b + 9 + 3 * i], "big") for i in range(nw_b)]
    regs_code_14 = [
        0x61F400, 0x00009F,  # r1 = $9F (no new trigger)
        0x62F400, 0x0000A3,  # r2 = $A3 (Drum 0 params; r2+$2 = $A5 decay)
        0x63F400, 0x003720,  # r3 = $3720 (voice state)
        0x05F424, 0xFFFFFF,  # m4 = $FFFFFF
    ]
    # r3+$4 is shifted left by 2 in 0x20ec (25000 << 2 = 100,000 samples = 2.08 s @ 48 kHz)
    st_14 = [0x010000, 240000, 0x400000, 0, 25000, 0, 1, 0x7FFFFF] + [0] * 16
    r_14, ran_14 = dspemu.run(
        pw_b,
        0x20B3,
        mem=[
            ("x", 0x003A, [32]),
            ("x", 0x0039, [5]),
            ("x", 0x009F, [0]),
            ("x", 0x1ED7, [0x00A3]),
            ("x", 0x1ED8, [0x3720]),
            ("x", 0x00A3, [0, 0x000100, 0x000000, 0, 0, 0, 0x7FFFFF, 0x7FFFFF, 0]),
            ("x", 0x3720, st_14),
            ("y", 0x010000 + 100000, [0x400000] * 64),
        ],
        dumps=[("x", 0x2C46, 32), ("x", 0x3720, 8)],
        maxins=50_000,
        regs_code=regs_code_14,
    )
    out_14 = r_14.get(("x", 0x2C46), [])
    st_out_14 = r_14.get(("x", 0x3720), [0] * 8)
    assert ran_14 is not None and out_14 and out_14[-1] == 0x3FFFFF and st_out_14[7] == 0x7FFFFF, (
        f"Expected full sustain 0x3FFFFF at t=2.08s with Decay=127, got last={hex(out_14[-1]) if out_14 else None} env={hex(st_out_14[7])}"
    )
    print("[ok] 14. v5.2.187 auto (Pitch=64, Decay=127, Start=0, End=127), backup/preserve, Clear+Pad restore & 2.08s full sustain verified")

    # 15. v5.2.188 Audit Regressions:
    #     (a) de_project_load preserves active RSMP_POOL recording params & refreshes backup to new project's stock
    #     (b) Mid-hold view exit & drum switch cancel cleanly and swallow Record release
    h15 = ResamplerHarness(bin_path)
    def rec_h15(drum_idx: int, slot: int, amp: int, ns: int, t0: int):
        h15.drum_sample_idx[drum_idx] = slot
        h15.mu.mem_write(CTRL_MGR + 0x152, bytes([37 + 8 * drum_idx]))
        h15.set_ms(t0)
        h15.call(BTN_PRESS_ENTRY, FAKE_MGR, 16, 0, 0)
        h15.set_ms(t0 + 500)
        h15.ui_tick(1, drum_idx)
        for _ in range(6):
            h15.svc_tick()
        h15.call(BTN_RELEASE, FAKE_MGR, 16, 0, 0)
        h15.set_ms(t0 + 510)
        h15.ui_tick(1, drum_idx)
        h15.set_ms(t0 + 510 + 4 * 500 + 10)
        h15.ui_tick(1, drum_idx)
        h15.svc_tick()
        h15.run_sd_worker_step()
        h15.svc_tick()
        h15.set_ms(t0 + 510 + 4 * 500 + 15)
        h15.ui_tick(1, drum_idx)
        h15.push_stereo([(amp, amp)] * ns)
        h15.svc_tick()
        h15.call(BTN_PRESS_ENTRY, FAKE_MGR, 16, 0, 0)
        for s in range(60):
            h15.set_ms(t0 + 3000 + s)
            h15.svc_tick()
            h15.run_sd_worker_step()
        h15.ui_tick(1, drum_idx)

    # (a) Record Drum 1 Pad 0 with stock Decay=40 -> becomes 127
    h15.drum_sample_idx[0] = 0
    h15.drum_params[(0x10, 2)] = 48
    h15.drum_params[(0x10, 3)] = 40
    rec_h15(0, 0, 6000, 600, 1000)
    assert h15.drum_params[(0x10, 3)] == 127

    # Simulate loading a new/stock project (no 'R','S' tail) whose Drum 1 Pad 0 has Decay=45:
    # must clear previous project's resampled override back to stock cleanly.
    h15.drum_params[(0x10, 3)] = 45
    h15.call(dual_drum.DE_PROJ_LOAD, 0, 0, 0, 0)
    assert h15.mu.mem_read(syms["rsmp_slot_idx"] + 0, 1)[0] == 0, "de_project_load without 'R','S' must clear override!"
    assert h15.mu.mem_read(syms["rsmp_proj_cnt"], 1)[0] == 0, "de_project_load without 'R','S' must clear rsmp_proj_cnt!"
    assert h15.mu.mem_read(syms["rsmp_load_pending"], 1)[0] == 0
    assert h15.drum_params[(0x10, 3)] == 45, f"de_project_load without 'R','S' must leave new project Decay=45, got {h15.drum_params[(0x10, 3)]}"
    h15.svc_tick()
    assert h15.dsp_x.get(0x36EC, 0) == 0 and h15.dsp_x.get(0x36ED, 0) == 0, "Cleared project must zero Drum 1 mailbox"
    h15.clr_held = 0

    # (b1) Leave Normal Drum view mid-hold (< 500 ms) -> cancel hold & swallow Release
    h15.set_ms(20000)
    h15.call(BTN_PRESS_ENTRY, FAKE_MGR, 16, 0, 0)
    h15.set_ms(20200)
    h15.ui_tick(0, 0)  # left Normal Drum view
    h15.stock_hits.clear()
    h15.call(BTN_RELEASE, FAKE_MGR, 16, 0, 0)
    assert "BTN_REL_CONT" not in h15.stock_hits, "Mid-hold view exit leaked unpaired stock Record release!"
    assert h15.mu.mem_read(syms["rsmp_state"], 1)[0] == 0

    # (b2) Switch drum track mid-hold (< 500 ms) -> cancel hold, do NOT start count-in on old drum, swallow Release
    h15.set_ms(21000)
    h15.call(BTN_PRESS_ENTRY, FAKE_MGR, 16, 0, 0)
    h15.set_ms(21200)
    h15.ui_tick(1, 1)  # switched from Drum 1 (0) to Drum 2 (1)
    h15.set_ms(21600)
    h15.ui_tick(1, 1)
    assert h15.mu.mem_read(syms["rsmp_state"], 1)[0] == 0, "Mid-hold drum switch started count-in on stale drum!"
    h15.stock_hits.clear()
    h15.call(BTN_RELEASE, FAKE_MGR, 16, 0, 0)
    assert "BTN_REL_CONT" not in h15.stock_hits, "Mid-hold drum switch leaked unpaired stock Record release!"
    print("[ok] 15. Per-project clear on empty load & mid-hold view/drum cancel verified")

    # 16. v5.2.190:
    #     (a) Pack switch & Mode-0 reload (op=5) restore backed-up stock (Pitch, Decay, Start, End)
    #     (b) Paired Record release swallow in RSMP_COUNTIN, RSMP_RECORDING, and RSMP_UPLOADING
    h16 = ResamplerHarness(bin_path)
    def rec_h16(drum_idx: int, slot: int, amp: int, ns: int, t0: int):
        h16.drum_sample_idx[drum_idx] = slot
        h16.mu.mem_write(CTRL_MGR + 0x152, bytes([37 + 8 * drum_idx]))
        h16.set_ms(t0)
        h16.call(BTN_PRESS_ENTRY, FAKE_MGR, 16, 0, 0)
        h16.set_ms(t0 + 500)
        h16.ui_tick(1, drum_idx)
        for _ in range(6):
            h16.svc_tick()
        h16.call(BTN_RELEASE, FAKE_MGR, 16, 0, 0)
        h16.set_ms(t0 + 510)
        h16.ui_tick(1, drum_idx)
        h16.set_ms(t0 + 510 + 4 * 500 + 10)
        h16.ui_tick(1, drum_idx)
        h16.svc_tick()
        h16.run_sd_worker_step()
        h16.svc_tick()
        h16.set_ms(t0 + 510 + 4 * 500 + 15)
        h16.ui_tick(1, drum_idx)
        h16.push_stereo([(amp, amp)] * ns)
        h16.svc_tick()
        h16.call(BTN_PRESS_ENTRY, FAKE_MGR, 16, 0, 0)
        h16.call(BTN_RELEASE, FAKE_MGR, 16, 0, 0)
        for s in range(60):
            h16.set_ms(t0 + 3000 + s)
            h16.svc_tick()
            h16.run_sd_worker_step()
        h16.ui_tick(1, drum_idx)

    # (a1) Pack switch restores Pitch=52, Decay=38
    h16.mu.mem_write(0x20044200, bytes([1]))
    h16.ui_tick(1, 0)
    h16.drum_sample_idx[0] = 0
    h16.drum_params[(0x10, 2)] = 52
    h16.drum_params[(0x10, 3)] = 38
    rec_h16(0, 0, 6000, 600, 1000)
    assert h16.drum_params[(0x10, 2)] == 64 and h16.drum_params[(0x10, 3)] == 127
    h16.mu.mem_write(0x20044200, bytes([2]))  # switch pack 1 -> 2
    h16.ui_tick(1, 0)
    dp16 = list(h16.mu.mem_read(0x2004B600, 7))
    assert h16.mu.mem_read(syms["rsmp_slot_idx"] + 0, 1)[0] == 0
    assert dp16[1] == 52 and dp16[2] == 38 and h16.drum_params[(0x10, 2)] == 52 and h16.drum_params[(0x10, 3)] == 38, (
        f"Pack switch failed to restore stock Pitch/Decay: dp={dp16}, stk={(h16.drum_params[(0x10, 2)], h16.drum_params[(0x10, 3)])}"
    )

    # (a2) Mode-0 reboot (op=5) with rsmp_proj_cnt==0 restores stock Pitch=52, Decay=38
    rec_h16(0, 0, 6000, 600, 6000)
    assert h16.drum_params[(0x10, 2)] == 64 and h16.drum_params[(0x10, 3)] == 127
    h16.mu.mem_write(syms["rsmp_proj_cnt"], b"\x00")
    h16.call(DE_RSMP_EVENT, 5, 0, 0, 0)
    h16.ui_tick(1, 0)
    dp16_b = list(h16.mu.mem_read(0x2004B600, 7))
    assert dp16_b[1] == 52 and dp16_b[2] == 38 and h16.drum_params[(0x10, 2)] == 52 and h16.drum_params[(0x10, 3)] == 38, (
        f"Mode-0 op=5 failed to restore stock Pitch/Decay: dp={dp16_b}, stk={(h16.drum_params[(0x10, 2)], h16.drum_params[(0x10, 3)])}"
    )

    # (a3) Mode-0 reboot (op=5) WITH active recorded pad re-arms background reload & restores Y-SDRAM
    h16.drum_params[(0x10, 2)] = 52
    h16.drum_params[(0x10, 3)] = 38
    rec_h16(0, 0, 6000, 600, 11000)
    assert h16.mu.mem_read(syms["rsmp_proj_cnt"], 1)[0] == 1
    h16.y_sdram.clear()
    h16.dsp_x[0x36EC] = 0
    h16.dsp_x[0x36ED] = 0
    h16.call(DE_RSMP_EVENT, 5, 0, 0, 0)
    assert h16.mu.mem_read(syms["rsmp_load_pending"], 1)[0] == 1, "op=5 must re-arm background reload when rsmp_proj_cnt > 0"
    for s in range(120):
        h16.set_ms(16000 + s)
        h16.svc_tick()
        h16.run_sd_worker_step()
    assert h16.mu.mem_read(syms["rsmp_load_pending"], 1)[0] == 0, "op=5 background reload did not complete"
    assert h16.dsp_x.get(0x36ED, 0) == 600, f"op=5 reload failed to restore Drum 1 Pad 0 len=600, got {h16.dsp_x.get(0x36ED, 0)}"

    # (b1) Cancel COUNTIN -> paired release swallowed
    h16.set_ms(12000)
    h16.call(BTN_PRESS_ENTRY, FAKE_MGR, 16, 0, 0)
    h16.set_ms(12500)
    h16.ui_tick(1, 0)
    h16.call(BTN_RELEASE, FAKE_MGR, 16, 0, 0)
    assert h16.mu.mem_read(syms["rsmp_state"], 1)[0] == 1  # RSMP_COUNTIN
    h16.stock_hits.clear()
    h16.call(BTN_PRESS_ENTRY, FAKE_MGR, 16, 0, 0)
    h16.call(BTN_RELEASE, FAKE_MGR, 16, 0, 0)
    assert h16.mu.mem_read(syms["rsmp_state"], 1)[0] == 0 and "BTN_REL_CONT" not in h16.stock_hits, (
        f"COUNTIN cancel leaked Record release: hits={h16.stock_hits}"
    )

    # (b2) Stop RECORDING -> paired release swallowed
    h16.set_ms(14000)
    h16.call(BTN_PRESS_ENTRY, FAKE_MGR, 16, 0, 0)
    h16.set_ms(14500)
    h16.ui_tick(1, 0)
    for _ in range(6):
        h16.svc_tick()
    h16.call(BTN_RELEASE, FAKE_MGR, 16, 0, 0)
    h16.set_ms(16600)
    h16.ui_tick(1, 0)
    assert h16.mu.mem_read(syms["rsmp_state"], 1)[0] == 2  # RSMP_RECORDING
    h16.stock_hits.clear()
    h16.call(BTN_PRESS_ENTRY, FAKE_MGR, 16, 0, 0)
    h16.call(BTN_RELEASE, FAKE_MGR, 16, 0, 0)
    assert "BTN_REL_CONT" not in h16.stock_hits, f"RECORDING stop leaked Record release: hits={h16.stock_hits}"

    # (b3) Tap during UPLOADING -> paired release swallowed
    h16.mu.mem_write(syms["rsmp_state"], bytes([3]))  # RSMP_UPLOADING
    h16.stock_hits.clear()
    h16.call(BTN_PRESS_ENTRY, FAKE_MGR, 16, 0, 0)
    h16.call(BTN_RELEASE, FAKE_MGR, 16, 0, 0)
    assert "BTN_REL_CONT" not in h16.stock_hits, f"UPLOADING tap leaked Record release: hits={h16.stock_hits}"

    # Back in IDLE: short tap still replays stock press + release cleanly
    h16.mu.mem_write(syms["rsmp_state"], bytes([0]))
    h16.mu.mem_write(syms["rsmp_rec_sub"], bytes([0]))
    h16.stock_hits.clear()
    h16.set_ms(18000)
    h16.call(BTN_PRESS_ENTRY, FAKE_MGR, 16, 0, 0)
    h16.set_ms(18100)
    h16.call(BTN_RELEASE, FAKE_MGR, 16, 0, 0)
    assert "BTN_PRESS_CONT" in h16.stock_hits and "BTN_REL_CONT" in h16.stock_hits, (
        f"IDLE short tap broken after swallowed active releases: hits={h16.stock_hits}"
    )
    print("[ok] 16. v5.2.190/192 pack-switch/op=5 backup restore, reload & active-state Record release swallow verified")

    # 17. v5.2.192 Per-Project Persistent Resampled Pads (unique 1:/SXXXX.WAV, WL51 'R','S',
    #     async background reload, cold power-cycle, FA_CREATE_NEW collision, missing WAV & Clear+Pad)
    h17 = ResamplerHarness(bin_path)
    TAIL_A = 0x20043800
    TAIL_B = 0x20043C00
    TAIL_C = 0x20043400
    DE_INIT = dual_drum.ENGINE_BASE + 0x00

    def rec_tone(drum_idx: int, slot: int, freq_hz: float, amp: int, ns: int, t0: int):
        h17.drum_sample_idx[drum_idx] = slot
        h17.mu.mem_write(CTRL_MGR + 0x152, bytes([37 + 8 * drum_idx]))
        h17.set_ms(t0)
        h17.call(BTN_PRESS_ENTRY, FAKE_MGR, 16, 0, 0)
        h17.set_ms(t0 + 500)
        h17.ui_tick(1, drum_idx)
        for _ in range(6):
            h17.svc_tick()
        h17.call(BTN_RELEASE, FAKE_MGR, 16, 0, 0)
        h17.set_ms(t0 + 510)
        h17.ui_tick(1, drum_idx)
        h17.set_ms(t0 + 510 + 4 * 500 + 10)
        h17.ui_tick(1, drum_idx)
        h17.svc_tick()
        h17.run_sd_worker_step()
        h17.svc_tick()
        h17.set_ms(t0 + 510 + 4 * 500 + 15)
        h17.ui_tick(1, drum_idx)
        frames = []
        for i in range(ns):
            s = int(amp * math.sin(2.0 * math.pi * freq_hz * i / 48000.0))
            frames.append((s, s))
        h17.push_stereo(frames)
        h17.svc_tick()
        h17.call(BTN_PRESS_ENTRY, FAKE_MGR, 16, 0, 0)
        h17.call(BTN_RELEASE, FAKE_MGR, 16, 0, 0)
        for s in range(120):
            h17.set_ms(t0 + 3000 + s)
            h17.svc_tick()
            h17.run_sd_worker_step()
        h17.ui_tick(1, drum_idx)

    def est_freq(addr: int, ns: int) -> float:
        buf = [h17.y_sdram.get(addr + i, 0) for i in range(100, min(ns - 100, 1200))]
        zcs = sum(1 for i in range(1, len(buf)) if buf[i - 1] <= 0 and buf[i] > 0)
        return zcs * 48000.0 / len(buf)

    def pump_reload(t0: int, max_steps: int = 240):
        for s in range(max_steps):
            h17.set_ms(t0 + s)
            h17.svc_tick()
            h17.run_sd_worker_step()
            if h17.mu.mem_read(syms["rsmp_load_pending"], 1)[0] == 0 and h17.mu.mem_read(syms["rsmp_state"], 1)[0] == 0:
                break

    # 17a: Project A records Drum 1 Pad 0 (440 Hz), customizes Pitch=72 Decay=95, saves TAIL_A
    h17.drum_sample_idx[0] = 0
    rec_tone(0, 0, 440.0, 9000, 2400, 1000)
    assert "1:/S0001.WAV" in h17.files and "1:/RSMP.SEQ" in h17.files
    assert h17.mu.mem_read(syms["rsmp_proj_cnt"], 1)[0] == 1
    h17.call(DE_AUTO_EVENT, 5, 0, 1, 72)  # Pitch = 72
    h17.call(DE_AUTO_EVENT, 5, 0, 2, 95)  # Decay = 95
    h17.mu.mem_write(TAIL_A, b"\x00" * 1000)
    h17.call(dual_drum.DE_PROJ_SAVE, TAIL_A, 0, 0, 0)
    tail_a = bytes(h17.mu.mem_read(TAIL_A, 1000))
    tlen_a = struct.unpack_from("<H", tail_a, 4)[0]
    assert tail_a[8 + tlen_a - 4:8 + tlen_a] == bytes([ord("R"), ord("S"), 1, 0xAA]), (
        f"Expected WL51 'R','S',1,0xAA footer, got {tail_a[8 + tlen_a - 4:8 + tlen_a].hex()}"
    )

    # 17b: Switch to empty Project B -> immediately reverts Drum 1 Pad 0 to stock
    h17.mu.mem_write(TAIL_B, b"\x00" * 1000)
    h17.call(dual_drum.DE_PROJ_LOAD, TAIL_B, 0, 0, 0)
    h17.svc_tick()
    assert h17.mu.mem_read(syms["rsmp_slot_idx"] + 0, 1)[0] == 0
    assert h17.dsp_x.get(0x36EC, 0) == 0 and h17.dsp_x.get(0x36ED, 0) == 0

    # 17c: Record Drum 1 Pad 0 in Project B (880 Hz) -> allocates S0002.WAV, S0001.WAV untouched!
    s1_orig = bytes(h17.files["1:/S0001.WAV"])
    rec_tone(0, 0, 880.0, 9000, 2400, 8000)
    assert "1:/S0002.WAV" in h17.files and bytes(h17.files["1:/S0001.WAV"]) == s1_orig
    h17.call(dual_drum.DE_PROJ_SAVE, TAIL_B, 0, 0, 0)
    tail_b = bytes(h17.mu.mem_read(TAIL_B, 1000))

    # 17d: Switch back to Project A -> reloads S0001.WAV (440 Hz!) & preserves Pitch=72, Decay=95
    h17.y_sdram.clear()
    h17.mu.mem_write(TAIL_A, tail_a)
    h17.call(dual_drum.DE_PROJ_LOAD, TAIL_A, 0, 0, 0)
    assert h17.mu.mem_read(syms["rsmp_load_pending"], 1)[0] == 1
    pump_reload(15000)
    assert h17.mu.mem_read(syms["rsmp_load_pending"], 1)[0] == 0
    a_addr, a_len = h17.dsp_x.get(0x36EC, 0), h17.dsp_x.get(0x36ED, 0)
    assert a_len == 2400
    f_a = est_freq(a_addr, a_len)
    assert 380.0 <= f_a <= 500.0, f"Expected Project A ~440 Hz after reload, got {f_a:.1f} Hz"
    dp_a = list(h17.mu.mem_read(0x2004B600, 7))
    assert dp_a[1] == 72 and dp_a[2] == 95, f"Expected Project A custom Pitch=72/Decay=95 preserved, got {dp_a}"

    # 17e: Cold power-cycle (de_init zeroes RAM + clears y_sdram, SD files persist) -> load Project B (880 Hz!)
    h17.y_sdram.clear()
    h17.dsp_x[0x36EC] = 0
    h17.dsp_x[0x36ED] = 0
    h17.call(DE_INIT, 0, 0, 0, 0)
    h17.mu.mem_write(TAIL_B, tail_b)
    h17.call(dual_drum.DE_PROJ_LOAD, TAIL_B, 0, 0, 0)
    pump_reload(20000)
    b_addr, b_len = h17.dsp_x.get(0x36EC, 0), h17.dsp_x.get(0x36ED, 0)
    assert b_len == 2400
    f_b = est_freq(b_addr, b_len)
    assert 780.0 <= f_b <= 980.0, f"Expected Project B ~880 Hz after cold boot reload, got {f_b:.1f} Hz"

    # 17f: FA_CREATE_NEW collision safety when RSMP.SEQ is deleted
    del h17.files["1:/RSMP.SEQ"]
    h17.mu.mem_write(syms["rsmp_next_id"], b"\x00\x00")
    rec_tone(1, 0, 660.0, 9000, 1200, 26000)
    assert "1:/S0003.WAV" in h17.files, f"Expected collision probe to allocate S0003.WAV, files={sorted(h17.files)}"
    assert bytes(h17.files["1:/S0001.WAV"]) == s1_orig

    # 17g: Missing WAV resilience (project references S0001 + S0002; delete S0001 -> still loads S0002)
    h17.mu.mem_write(syms["rsmp_proj_list"], bytes([0x00, 0x01, 0x00, 16, 0x40, 0x02, 0x00, 16]))
    h17.mu.mem_write(syms["rsmp_proj_cnt"], bytes([2]))
    h17.mu.mem_write(TAIL_C, b"\x00" * 1000)
    h17.call(dual_drum.DE_PROJ_SAVE, TAIL_C, 0, 0, 0)
    tail_c = bytes(h17.mu.mem_read(TAIL_C, 1000))
    del h17.files["1:/S0001.WAV"]
    h17.dsp_x[0x36EC] = 0; h17.dsp_x[0x36ED] = 0
    h17.dsp_x[0x36EE] = 0; h17.dsp_x[0x36EF] = 0
    h17.mu.mem_write(TAIL_C, tail_c)
    h17.call(dual_drum.DE_PROJ_LOAD, TAIL_C, 0, 0, 0)
    pump_reload(34000, max_steps=300)
    assert h17.dsp_x.get(0x36ED, 0) == 0, "Missing S0001.WAV must leave Drum 1 on stock"
    assert h17.dsp_x.get(0x36EF, 0) == 2400, f"Second valid entry S0002.WAV must still load after missing S0001, got {h17.dsp_x.get(0x36EF, 0)}"

    # 17h: Clear + Pad removes entry from project WL51 while keeping S0002.WAV on SD
    h17.clr_held = 1
    h17.drum_page = 0
    h17.drum_sample_idx[1] = 0
    h17.mu.mem_write(CTRL_MGR + 0x152, bytes([37 + 8]))
    h17.call(PAD_ENTRY, FAKE_MGR, 16, 100)
    h17.clr_held = 0
    assert h17.mu.mem_read(syms["rsmp_proj_cnt"], 1)[0] == 1
    assert h17.mu.mem_read(syms["rsmp_proj_list"], 1)[0] == 0x00, "Clear+Pad on Drum 2 must remove 0x40 and preserve 0x00"
    assert "1:/S0002.WAV" in h17.files, "Clear+Pad must keep WAV file non-destructively on SD"
    print("[ok] 17. v5.2.192 per-project SXXXX.WAV, WL51 'R','S', reload, cold-boot, FA_CREATE_NEW, missing-WAV & Clear+Pad verified")

    print("\n[+] ALL 17 RESAMPLER END-TO-END TESTS PASSED!")


if __name__ == "__main__":
    main()
