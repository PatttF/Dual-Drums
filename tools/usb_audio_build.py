"""Compile & install neonfire42/CIRCUIT-AUDIO-HACKS A36 USB Audio (48 kHz stereo PCM16 capture).

MIT-licensed upstream sources live in usb_audio/ (see usb_audio/LICENSE).
All Core 0 X-RAM addresses are relocated to X:$3740..$3B43 and X:$3C10..$3CEB so
Warps Parasites, LXR-02, Master Performance FX, and Drum SE stay completely intact.
"""
from __future__ import annotations

import struct
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[1]
USB_ROOT = ROOT / "usb_audio"
sys.path.insert(0, str(USB_ROOT / "a16"))
sys.path.insert(0, str(USB_ROOT / "a17"))

import arm_layout  # noqa: E402
import checkpoints  # noqa: E402
import ct_fw  # noqa: E402

APP_BASE = ct_fw.APP_BASE  # 0x08010000
DSP0_HOLE_OFF = 0x01F0     # 0x080101F0: dead stock DSP0 ROM once DSP_TABLE[0] is relocated
DSP0_HOLE_END = 0x8110     # 0x08018110: start of stock DSP_TABLE[2] (32,544 B total hole)
REGION_BASE = 0x2004E700
REGION_END = 0x2004FD48
A36_FLAGS = (
    "-DA18_LOW_OVERHEAD",
    "-DA19_SPI_DIAGNOSTIC",
    "-DA20_FENCE_RECHECK",
    "-DA21_PROGRESS_TIMEOUT",
    "-DAUDIO_BURST_PROBE",
    "-DAUDIO_STREAM_BURST",
    "-DAUDIO_LEAN",
    "-DAUDIO_YIELD",
    "-DAUDIO_SHORT_REPLY",
    "-DAUDIO_GUARDED29",
    "-mno-movt",
    "-DAUDIO_PACE30",
    "-DAUDIO_YIELD32",
    "-DAUDIO_PRIORITY33",
    "-DAUDIO_CATCHUP",
    "-DAUDIO_DIRECT36",
)
USB_PRODUCT_NAME = b"Circuit Trk".ljust(15, b"\x00")
USB_ID_BYTE = 0x78  # A36 identity marker byte at offset 0xEE2F


def _branch(off: int, dest: int, call: bool) -> bytes:
    delta = (dest & ~1) - (APP_BASE + off + 4)
    if not (-0x400000 <= delta < 0x400000 and delta % 2 == 0):
        raise ValueError(f"Branch out of range: {APP_BASE + off:#x} -> {dest:#x}")
    return struct.pack(
        "<HH",
        0xF000 | ((delta >> 12) & 0x7FF),
        (0xF800 if call else 0xB800) | ((delta >> 1) & 0x7FF),
    )


def _assemble_diagnostic(status_fn: int) -> bytes:
    """Assemble observe2.s diagnostic handler for queries 83, 84, 85, 86 -> status4486."""
    src = (USB_ROOT / "observe/observe2.s").read_text()
    if src.count("\npass:") != 1:
        raise ValueError("Unexpected observe2.s template")
    snippet = f"""
 cmp r5,#83
 beq query_audio
 cmp r5,#84
 beq query_audio
 cmp r5,#85
 beq query_audio
 cmp r5,#86
 bne pass
query_audio:
 mov r1,r5
 sub sp,#80
 add r4,sp,#8
 mov r0,r4
 ldr r3,={status_fn:#x}
 blx r3
 mov r7,r0
 b send
pass:"""
    src = src.replace("\npass:", snippet)
    with TemporaryDirectory() as tmp:
        obj = Path(tmp) / "observe.o"
        subprocess.run(
            ["clang", "-target", "arm-none-eabi", "-c", "-x", "assembler", "-", "-o", str(obj)],
            input=src.encode(),
            check=True,
        )
        raw = obj.read_bytes()
    shoff = struct.unpack_from("<I", raw, 32)[0]
    shnum = struct.unpack_from("<H", raw, 48)[0]
    sections = [struct.unpack_from("<10I", raw, shoff + 40 * i) for i in range(shnum)]
    if any(s[1] in (4, 9) and s[5] for s in sections):
        raise ValueError("Unexpected relocations in observe2 diagnostic")
    [sec] = [s for s in sections if s[2] & 4]
    code = raw[sec[4]:sec[4] + sec[5]]
    if struct.pack("<I", status_fn) not in code:
        raise ValueError("observe2 missing status4486 literal")
    return code


def install_usb_audio(
    img: bytearray,
    stock: bytes,
    dsp_slot: int,
    dual_labels: dict[str, int],
) -> dict:
    """Compile A36 capture.o + observe2 diagnostic, place in dead stock DSP0 hole, and install all hooks."""
    checkpoints.verify(stock)
    assert dsp_slot != APP_BASE + DSP0_HOLE_OFF, "Core 0 DSP must be relocated out of 0x080101F0 first"
    orig_len = len(img)
    arm_base = APP_BASE + DSP0_HOLE_OFF

    # 1. Compile & relocate usb_audio/a17/target.c for our relocated DSP0 slot
    with TemporaryDirectory() as tmp:
        obj = Path(tmp) / "capture.o"
        subprocess.run(
            [
                "clang",
                "-target", "arm-none-eabi",
                "-mcpu=cortex-m7",
                "-mthumb",
                "-Os",
                "-ffreestanding",
                "-fno-builtin",
                "-fno-asynchronous-unwind-tables",
                "-fno-unwind-tables",
                "-fno-jump-tables",
                "-fomit-frame-pointer",
                f"-DREGION_ADDR={REGION_BASE:#x}u",
                f"-DREGION_END={REGION_END:#x}u",
                f'-DREGION_MSP_LITERAL="{REGION_BASE:#x}"',
                f"-DCAPTURE_SLOT={dsp_slot:#x}u",
                *A36_FLAGS,
                "-c", str(USB_ROOT / "a17/target.c"),
                "-o", str(obj),
            ],
            check=True,
        )
        code, symbols, relocs = arm_layout.link(obj.read_bytes(), arm_base)

    # Sanity checks matching upstream verify_target.py
    assert symbols["state_binding"] % 4 == 0
    assert arm_layout.word(code, symbols["state_binding"] - arm_base) == 0

    # Place capture.o + aligned observe2 diagnostic directly in dead stock DSP0 hole [0x01F0, 0x8110)
    code_end_off = DSP0_HOLE_OFF + len(code)
    diag_off = (code_end_off + 3) & ~3
    diag_base = APP_BASE + diag_off
    diag_code = _assemble_diagnostic(symbols["status4486"])
    diag_end_off = diag_off + len(diag_code)
    assert diag_end_off <= DSP0_HOLE_END, (
        f"USB Audio A36 + diag overflow DSP0 hole: {diag_end_off:#x} > {DSP0_HOLE_END:#x}"
    )
    img[DSP0_HOLE_OFF:code_end_off] = code
    if diag_off > code_end_off:
        img[code_end_off:diag_off] = b"\xFF" * (diag_off - code_end_off)
    img[diag_off:diag_end_off] = diag_code
    if diag_end_off < DSP0_HOLE_END:
        img[diag_end_off:DSP0_HOLE_END] = b"\xFF" * (DSP0_HOLE_END - diag_end_off)
    assert len(img) == orig_len, "USB Audio placement must not grow image length"

    # Helper to patch 4-byte stock word safely
    def edit_stock(off: int, old: bytes, new: bytes, name: str):
        assert len(old) == len(new) == 4
        actual_s = stock[off:off + 4]
        actual_i = bytes(img[off:off + 4])
        assert actual_s == old, f"{name}: stock mismatch at {off:#x}: {actual_s.hex()} != {old.hex()}"
        assert actual_i == old, f"{name}: img already modified at {off:#x}: {actual_i.hex()} != {old.hex()}"
        img[off:off + 4] = new

    def target(name: str) -> int:
        v = symbols[name]
        assert (v & 1) and arm_base <= v < arm_base + len(code), f"Bad symbol {name}: {v:#x}"
        return v

    # 3. USB class table entries (0x4A4BC)
    for idx, orig, name in (
        (0, 0x080228A9, "class_init4486"),
        (2, 0x080228C1, "class_setup4486"),
        (5, 0x080228D7, "class_in4486"),
        (7, 0x080228EF, "class_frame4486"),
        (11, 0x080228F9, "full_speed_get"),
    ):
        edit_stock(0x4A4BC + 4 * idx, struct.pack("<I", orig), struct.pack("<I", target(name)), name)

    # 4. USB event redirects
    for off, orig, call, name in (
        (0x26476, 0x08037F26, False, "usb_start4486"),
        (0x14530, 0x08037F54, False, "setup_dispatch4486"),
        (0x1457E, 0x080380F8, False, "bus_reset4486"),
        (0x1458A, 0x0803814A, True,  "suspend4486"),
        (0x145A2, 0x0803815A, False, "resume4486"),
        (0x145C2, 0x0803818A, False, "session_end4486"),
    ):
        edit_stock(off, _branch(off, orig, call), _branch(off, target(name), call), name)

    # 5. DSP loader transfer, worker, and main-loop A33/A36 checkpoints
    for off, orig, name in (
        (0x19294, 0x08029200, "transfer4486"),
        (0x0D5D8, 0x08021392, "worker4486"),
    ):
        edit_stock(off, _branch(off, orig, True), _branch(off, target(name), True), name)

    for (site, orig), name in zip(checkpoints.CALLS.items(), ("checkpoint_task_a4486", "checkpoint_task_b4486", "checkpoint_task_c4486")):
        off = site - APP_BASE
        edit_stock(off, _branch(off, orig, True), _branch(off, target(name), True), name)

    # 6. Chain our c_dsp_boot1 / c_dsp_boot0 calls into loader4486 (preserving O_IN_MODE1 / O_IN_BULK guards!)
    loader_addr = target("loader4486")
    db1_off = dual_labels["db1_tail"] - APP_BASE
    db0_off = dual_labels["db0_call_bl"] - APP_BASE
    assert bytes(img[db1_off:db1_off + 4]) == _branch(db1_off, 0x08029260, False), "db1_tail mismatch"
    assert bytes(img[db0_off:db0_off + 4]) == _branch(db0_off, 0x08029260, True),  "db0_call_bl mismatch"
    img[db1_off:db1_off + 4] = _branch(db1_off, loader_addr, False)
    img[db0_off:db0_off + 4] = _branch(db0_off, loader_addr, True)

    # 7. Startup constructor hook & MSP lowering hooks
    edit_stock(0x4B968, _branch(0x4B968, 0x0805B978, True), _branch(0x4B968, target("boot4486"), True), "boot4486")
    assert stock[0x4C00C:0x4C01C] == bytes.fromhex("014880470148004779bc01089dc10508")
    assert stock[0x0D9CC:0x0D9EC] == bytes.fromhex("0c480068006880f308884ff0000080f3148862b661b6bff34f8fbff36f8f00df")
    edit_stock(0x4C00C, stock[0x4C00C:0x4C010], _branch(0x4C00C, target("reset_msp4486"), False), "reset_msp4486")
    edit_stock(0x0D9D2, stock[0x0D9D2:0x0D9D6], _branch(0x0D9D2, target("scheduler_msp4486"), False), "scheduler_msp4486")

    # 8. Extend stock zero-fill BSS length by 4 bytes for BOOT_LATCH @ 0x20006A54
    assert struct.unpack_from("<III", img, 0x4B7B8) == (0x2D50, 0x20003D04, 0)
    struct.pack_into("<I", img, 0x4B7B8, 0x2D54)

    # 9. Diagnostic SysEx hook at 0xEB94 (separate from our SYSEX_RX_ENTRY @ 0xEB30)
    edit_stock(0x0EB94, _branch(0x0EB94, 0x0801EC54, True), _branch(0x0EB94, diag_base, True), "observe2")

    # 10. USB product name ("Circuit Trk") & identity byte (0x78 for A36)
    assert bytes(img[0x15A54:0x15A63]) == b"Circuit Tracks\x00"
    img[0x15A54:0x15A63] = USB_PRODUCT_NAME
    assert bytes(img[0x0EE20:0x0EE31]).hex() == "f07e0006020020290164000001012306f7"
    img[0x0EE2F] = USB_ID_BYTE

    # 10b. Default MSD / Easy Start OFF by moving SetupStore word 2 flag from bit 17 to unused bit 19.
    # Bit 19 is 0 on every stock Circuit Tracks, so MIDI + USB Audio are active out of the box while
    # Shift+Power -> Note still toggles MSD ON (green) / OFF (dim red) and leaves stock bit 17 untouched.
    for off, old_hex, new_hex, name in (
        (0x19E1A, "c1f34041", "c1f3c041", "msd_on_change_cur"),
        (0x19E1E, "c0f34040", "c0f3c040", "msd_on_change_prev"),
        (0x19E3C, "c1f34040", "c1f3c040", "msd_apply_usb_mode"),
        (0x37086, "400c",     "c00c",     "msd_note_press_lsrs"),
        (0x37090, "21f40031", "21f40021", "msd_note_press_bic"),
        (0x37094, "41ea4041", "41eac041", "msd_note_press_orr"),
        (0x3731A, "c0f34040", "c0f3c040", "msd_render_note_led"),
    ):
        old_b = bytes.fromhex(old_hex)
        new_b = bytes.fromhex(new_hex)
        assert stock[off:off + len(old_b)] == old_b, f"{name}: stock mismatch at {off:#x}"
        assert bytes(img[off:off + len(old_b)]) == old_b, f"{name}: img already modified at {off:#x}"
        img[off:off + len(new_b)] = new_b

    # 11. Bind state_binding -> 0x2004E700
    struct.pack_into("<I", img, symbols["state_binding"] - APP_BASE, REGION_BASE)

    return {
        "arm_base": arm_base,
        "arm_size": len(code),
        "diag_base": diag_base,
        "diag_size": len(diag_code),
        "relocs": relocs,
        "code_bytes": bytes(code) + diag_code,
        "region_base": REGION_BASE,
        "region_end": REGION_END,
        "hole_free_bytes": DSP0_HOLE_END - diag_end_off,
        "symbols": {k: hex(v) for k, v in symbols.items()},
    }
