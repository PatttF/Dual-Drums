"""Circuit Tracks 4486 — Warps Parasites + 16-Pad LXR-02 Custom Firmware Mod v5.2.192 (dual_drum.py).

Synth 1 Engine: Native DSP56300 Mutable Instruments Warps (Parasites Firmware) + ZDF Filter
                (14 engines (8 Warps + 6 Plaits/Braids), 4-voice + Mono/Legato/Unison4, 96 factory presets, 10-source Audio Input Matrix).
Synth 2 Engine: Native DSP56300 Erica Synths LXR-02 (16 independent drum pads -> 6 universal
                pooled DSP voices, 85 sanitized kits, 1:1 Note View <-> Sequencer mapping,
                Shift Control-All, full CC/NRPN control, & 6-microstep Ratchet View).
MIDI Routing:   Circuit Hacks 4-Mode MIDI Thru (Thru -> Out 2 -> Merge -> Filter) + CC 27 / Ch 16 fix.
Untouched Stock: Drum 1-4 PCM sample tracks, MIDI 1-2, Sequencer, Arpeggiator, SD card, USB-MIDI,
                and all Master FX / Mixer strips (Reverb, Delay, Sidechain, Master Filter, Levels/Pans).
"""
from __future__ import annotations

import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ct_fw
import dsp56 as D
import lxr_dsp
import perf_fx_dsp
import warps_dsp
from thumb import (Asm, add_sp_imm, adds_imm8, adds_reg, ands_reg, b, b_cond, b_w, bics_reg, bl,
                   bx_lr, cmp_imm, cmp_reg, eors_reg, h, it, ldr_imm, ldr_sp, ldrb_imm, ldrb_reg, ldrb_w,
                   ldrh_imm, lsls_imm, lsls_reg, lsrs_imm, lsrs_reg, mov_reg, movs_imm, movt, movw,
                   muls, orrs_reg, pop_list, push_list, raw, str_imm, str_sp, strb_imm, strb_reg,
                   strb_w, strh_imm, strh_reg, sub_sp_imm, subs_imm8, subs_reg, tst_reg)

BASE = ct_fw.APP_BASE
DSP0 = 0x080101F0
DSP0_WORDS = 0x2A5E
DSP_TABLE = 0x08029700

# Bare-metal C dual-engine binary placement & fixed Thumb-2 jump vectors
BASE_CODE_ADDR = 0x0805D000
ENGINE_BASE    = 0x0805E000
DE_INIT        = ENGINE_BASE + 0x00   # void     de_init(void)
DE_NOTE        = ENGINE_BASE + 0x04   # void     de_note_event(uint32_t track, uint32_t note, uint32_t vel)
DE_KNOB        = ENGINE_BASE + 0x08   # uint8_t  de_knob(track, page, voice, knob, delta, shift)
DE_RENDER      = ENGINE_BASE + 0x0C   # uint32_t de_render_block32(uint8_t *out_be24) [legacy stub]
DE_LOAD_PRESET = ENGINE_BASE + 0x10   # void     de_load_preset(uint32_t track, uint32_t preset_idx)
DE_SYNC_DSP    = ENGINE_BASE + 0x14   # uint32_t de_sync_dsp(uint32_t *out_pairs, uint32_t max_pairs)
DE_MIDI_CC     = ENGINE_BASE + 0x18   # uint32_t de_midi_cc(uint32_t track, uint32_t cc, uint32_t val, uint32_t aux)
DE_PROJ_SAVE   = ENGINE_BASE + 0x1C   # void     de_project_save(uint8_t *tail1000)
DE_PROJ_LOAD   = ENGINE_BASE + 0x20   # void     de_project_load(const uint8_t *tail1000)
DE_SD_OP       = ENGINE_BASE + 0x24   # uint32_t de_sd_preset_op(uint32_t op, uint32_t track, uint32_t slot)
DE_SD_EXEC     = ENGINE_BASE + 0x28   # uint32_t de_sd_storage_exec(uint32_t *req_payload)
DE_TELEM_POLL  = ENGINE_BASE + 0x2C   # uint32_t de_telemetry_poll(uint8_t *out_syx, uint32_t force)
DE_TELEM_RX    = ENGINE_BASE + 0x30   # uint32_t de_telemetry_rx(const uint8_t *buf, uint32_t len)
DE_PACK_OP     = ENGINE_BASE + 0x34   # uint32_t de_pack_components(uint32_t op, const void *ctx)
DE_AUTO_EVENT  = ENGINE_BASE + 0x38   # uint32_t de_auto_event(op, track, arg2, arg3)
DE_RSMP_EVENT  = ENGINE_BASE + 0x3C   # uint32_t de_rsmp_event(op, a1, a2, a3)
BTN_REC_ID     = 16

# Circuit Tracks content protocol hooks used by Circuit Hacks to retain custom
# records in the 172-byte unused tail of each 512-byte synth patch record.
PACK_START_DEL = 0x08039828
PACK_ITEM_DEL  = 0x08039B94
PACK_END_CALL  = 0x080396E0
PACK_DEL_FN    = 0x0803CC34
PACK_END_FN    = 0x080399FE

# Native DSP56300 Core 0 mailbox addresses
WARPS_MAGIC_X  = warps_dsp.W_MAGIC    # X:$3360 ($55AA55 when Warps armed)
WARPS_MAGIC_VAL = warps_dsp.W_MAGIC_VAL
LXR_MAGIC_X    = lxr_dsp.LXR_MAGIC    # X:$3500 ($AA55AA when LXR-02 armed)
LXR_MAGIC_VAL  = lxr_dsp.LXR_MAGIC_VAL
SYNC_MAX_PAIRS = 40                   # max (addr, val24) pairs per SVC tick (40 * 8 = 320B <= 384B DMA_BUF)

# Incoming MIDI CC dispatch & Circuit Hacks 4-Mode MIDI Thru + CC27 crash fix addresses
MIDI_CC_ENTRY  = 0x08051834           # ldrb r0, [r4, #0x14] ; lsls r1, r0, #0x1e (207d8107)
MIDI_CC_CONT   = 0x08051838           # bpl 0x80518a8 (stock CC continue)
MIDI_CC_DONE   = 0x080518A8           # ldrb r0, [r4, #0x14] (post-CC section -> Program Change)
MIDI_IN_FLAG   = 0x20000A6C           # bit 2 set -> MIDI input disabled
CTX_PTR        = 0x200069E4           # [[CTX_PTR]] = L: +0x18 rx obj, +0x54 settings store
ROUTER_PTR     = 0x200069F4           # [ROUTER_PTR] = MIDI out router: +0x14 ports, +0x18 count
PORT_VT        = 0x0805B60C           # MIDI out port class vtable (slot 2 = PORT_VT + 8 = send)
PORT_SEND      = 0x0803599A           # stock port queue-send method
POST           = 0x0801C894           # post(queue, port, bytes) of short input message
POST_CALL      = 0x08021024           # bl 0x0801C894 inside USART1/DIN parser 0x08020FF2
THRU_BTN_TOGGLE = 0x080470A0          # Duplicate in Advanced Setup view (e0680221)
THRU_BTN_COMMIT = 0x080470EA          # commit settings & return
THRU_LED_CODE  = 0x080472F4           # Duplicate LED color selector (c1f30040, 20 bytes)
PARAM_WPTR     = 0x080354FA           # (store, idx) -> uint32_t *
THRU_B16       = 1 << 16              # Hardware Thru bit
THRU_B30       = 1 << 30              # Software Merge bit
THRU_B31       = 1 << 31              # Software Filter bit
COL_THRU_MERGE = 0x2D                 # Yellow
COL_THRU_FILTER = 0x09                # Blue
SAVE_M1        = 0x0802D348           # ubfx r1, r2, #0, #0x13 (c2f31201)
SAVE_M2        = 0x0802D352           # ubfx r2, r2, #0, #0x13 (c2f31202)
THRU_SAVE_MASK = 0xC007FFFF           # stock bits 0..18 + MIDI Thru bits 30..31
CC27_SITE      = 0x080215B2           # bmi #0x0802158A -> bmi #0x08021594 (skip missing Ch16 CC27 handler)
CC27_OLD       = bytes.fromhex("ead4")
CC27_NEW       = bytes.fromhex("efd4")

# Stock ARM hook & helper addresses in firmware 4486
DSP_NOTE_ENTRY    = 0x080497CA          # cmp r0, #0xff ; push {r4, r5, r6, lr}
DSP_NOTE_CONT     = 0x080497CE          # mov r4, r1
DSP_NOTEOFF_ENTRY = 0x08049758          # push {r4, r5, r7, lr} ; mov r4, r1
DSP_NOTEOFF_CONT  = 0x0804975C          # subs.w r1, r0, #0x10
DSP_PRESET_ENTRY  = 0x0803BDCC          # push {r3, r4, r5, lr} ; mov r5, r1
DSP_PRESET_CONT   = 0x0803BDD0          # mov r4, r0
PRESET_PAD_ENTRY  = 0x0804D296          # uxtb r2, r2 ; blx ip (Preset View pad press)
SP_VT_LEDS        = 0x0805ACB8          # Synth Preset View vtable[7] (stock 0x08047593)
SP_PRESS_BIT1     = 0x0804D25C          # bpl.n 0x804d2dc (SD pack bit-1 gate on pad press)
SP_PRESS_SAME     = 0x0804D27A          # beq.n 0x804d29c (skip same cached preset check)
SP_PG_LED_B1      = 0x0804F83C          # bpl.n 0x804f8a6 (SD pack bit-1 gate on paginator LEDs)
SP_PG_DN_TBB      = 0x0804F850          # tbb table for Preset View DOWN LED (pages 0..3)
SP_PG_MAX         = 0x0804F8C0          # cmp r1, #3 (max preset page)
SP_PG_DN_B1       = 0x0804F8EA          # bpl.n 0x804f8f6 (SD pack bit-1 gate on page DOWN)
SP_PG_UP_B1       = 0x0804F908          # bpl.n 0x804f914 (SD pack bit-1 gate on page UP)
WARPS_NPRESETS    = 96                  # Warps + Plaits/Braids factory preset count (0..95 on Pages 0..2)
WARPS_BOOT_PRESET = 0                   # Default Warps boot preset (XFOLDINIT)
LXR_NKITS         = 85                  # LXR-02 factory kit count (0..84)

# Synth 2 (LXR-02) 1:1 Sequencer Scale & Root Bypass Hook Sites (Pillar 1)
STOCK_QUANT       = 0x080408C6          # stock scale quantizer (skip when r6/r5 == 1)
S2_QUANT_ON       = 0x080325F4          # bl #0x80408c6 -> c_s2_quant_on
S2_QUANT_OFF      = 0x080326AC          # bl #0x80408c6 -> c_s2_quant_off
S2_NOROOT_ON      = 0x08032358          # ldr r0,[r6,#0xc]; ldrb r1,[r0] -> c_s2_noroot_on
S2_NOROOT_OFF     = 0x080324DA          # ldr r0,[r5,#0xc]; ldrb r1,[r0] -> c_s2_noroot_off
S2_NOROOT_MON     = 0x0803240C          # ldr r1,[r6,#0xc]; ldrb r0,[r1] -> c_s2_noroot_mon
S2_NOROOT_MOFF    = 0x08032560          # ldr r1,[r5,#0xc]; ldrb r0,[r1] -> c_s2_noroot_moff

# Synth 2 Note View Tap-to-Select & Per-Drum Step Sequencer stock addresses
PAD_ENTRY         = 0x08033282          # push {r4, r5, r6, lr} ; mov r6, r0 (mgr, pad 0..31, vel)
PAD_CONT          = 0x08033286          # mov r5, r1
PADUP_ENTRY       = 0x080332FE          # push {r3, r4, r5, lr} ; mov r4, r0 (mgr, pad 0..31)
PADUP_CONT        = 0x08033302          # mov r5, r1
CONT_OBJ          = 0x20040DB8          # Tracks container view object ([CTRL_MGR + 0x6C])
CONT_OCT_DN       = 0x0804364E          # void cont_oct_dn(void *cont) — stock Synth/Drum octave -1
CONT_OCT_UP       = 0x080436EC          # void cont_oct_up(void *cont) — stock Synth/Drum octave +1
CONT_OCT_DN_REL   = 0x0804378A          # void cont_oct_dn_rel(void *cont) — stock octave -1 release
CONT_OCT_UP_REL   = 0x080437B6          # void cont_oct_up_rel(void *cont) — stock octave +1 release
S1_PRESET_SUB     = 0                   # [CTRL_MGR + 0x152] == 0 -> Synth 1 Preset View
S1_NOTE_SUB       = 1                   # [CTRL_MGR + 0x152] == 1 -> Synth 1 Note View
S2_NOTE_SUB       = 10                  # [CTRL_MGR + 0x152] == 9 * 1 + 1 = Synth 2 Note View
S2_GATE_SUB       = 12                  # [CTRL_MGR + 0x152] == 9 * 1 + 3 = Synth 2 Gate View
S2_MICRO_SUB      = 17                  # [CTRL_MGR + 0x152] == 9 * 1 + 8 = Synth 2 Micro Step View
S2_MIDI_BASE      = 36                  # Direct DSP LXR-02 MIDI note base (36..51 = Pad 0..15)
S2_PAT_BASE       = 48                  # Pattern stored note base (CT subtracts 12 on playback -> 36..51)
SEQ_MICRO_HOOK    = 0x08040D90          # ldrb r7,[r4,#6]; cmp r7,r3; it eq; orreq r1,r2 (LR live!)
SEQ_MICRO_CONT    = 0x08040D98          # add.w r8, r8, #1 (next microstep unit)
ENGINE_OBJ        = 0x20038EC0          # [+0x30 + 4*1 = +0x34] Synth 2 playing store (p0=pat, p1=step)
REC_GATE_OBJ      = 0x2003C168          # [+0x0C + 4*1 = +0x10] Synth 2 recorder ([+0x48] = pat0)
REC_ON            = 0x0802E56A          # (REC_GATE_OBJ, note, vel, track=1)
REC_OFF           = 0x0802E5CC          # (REC_GATE_OBJ, note, track=1)
PLAY_STORE        = 0x20011034          # p0 = playing, p1 = recording
STEPOBJ_S2        = 0x20042020          # 0x20041EB0 + 0x170*1 ([+0xC4] = page store 0/1)
EDITOR_S2         = 0x2003A1F0          # 0x20039E50 + 0x3A0*1 ([+0x18] = pattern store)
STORE_W           = 0x08035456          # mark pattern store dirty
COMMIT            = 0x080353C0          # commit pattern store to sequencer/views
BTN_DOWN          = 0x08033620          # ldr r0, [r4, #0x6c] ; ldr r1, [r4, #0x2c]
BTN_DOWN_CONT   = 0x08033624          # cmp r0, r1
BTN_UP          = 0x08033660          # ldr r0, [r4, #0x6c] ; ldr r1, [r4, #0x2c]
BTN_UP_CONT     = 0x08033664          # cmp r0, r1
BTN_EXIT        = 0x08033706          # pop {r0, r4, r5, pc}
BTN_RELEASE     = 0x0803381A          # push {r3, r4, r5, lr} ; mov r4, r0
BTN_REL_CONT    = 0x0803381E          # mov r5, r1
PARAM_GET       = 0x0803542C          # (store, idx) -> const uint8_t *
KNOB_ENTRY      = 0x08033848          # push {r4, r5, r6, lr} ; mov r4, r0
KNOB_CONT       = 0x0803384C          # mov r5, r1
LED_TASK        = 0x08034196
LED_CALLS       = (0x08033B46, 0x0803415A)
BULK_ENTER      = 0x080295E4          # push {r3, r4, r5, lr} ; mov r4, r0
BULK_ENTER_CONT = 0x080295E8
BULK_LEAVE      = 0x08029626          # push {r3, r4, r5, lr} ; mov r4, r0
BULK_LEAVE_CONT = 0x0802962A
DSP_BOOT_MODE   = 0x08029260          # void dsp_boot_mode(uint32_t mode) (0=main, 1=sample loader)
DSP_BOOT1_CALL  = 0x0801F544          # stock: bl 0x08029260 (r0=1, Mode 1 sample loader)
DSP_BOOT0_CALL  = 0x0801F568          # stock: bl 0x08029260 (r0=0, Mode 0 main DSP)
SVC_HOOK        = 0x080213AA          # stock: b.w 0x08028382
SVC_CONT        = 0x08028382
LED_CONV_HOOK   = 0x080342B0          # inside FUN_0803423c: ldrh r7, [r6] ; movs r4, #0xff
LED_CONV_CONT   = 0x080342B4
LED_LOOP1_HOOK  = 0x08034266          # FUN_0803423c loop 1 (codes 0-59): ldr r8,[r2,r0,lsl#2]
LED_LOOP1_TAIL  = 0x0803429A          # loop 1 tail: adds r4,#1 ; str r8,[fp],#4 ; blt
LED_LOOP1_STK   = 0x0803426A          # after the stock ldr: ldr r0,[sb,#0x78]
LED_SCALER      = 0x080475A6          # (r0=word ptr, r1=intensity 0..127): scales 4 bytes in place

# Stock SPI / DSP host driver routines & globals
SPI_FAST        = 0x0803BAD6          # void spi_fast(void)
SPI_SLOW        = 0x0803BADA          # void spi_slow(void)
DSP_SET_ADDR    = 0x080292DC          # void dsp_set_addr(core, addr16) — bit 15 = Y space
DSP_DMA_WRITE   = 0x0802968E          # void dsp_dma_write(core, buf, byte_len)
DSP_WRITE_X     = 0x080292F8          # void dsp_write_x(core, val << 8, x_addr)
DSP_READ_X      = 0x08029344          # uint32_t dsp_read_x(core, addr) -> word24 << 8
ADDR_CACHE      = 0x20003D00          # cached DSP host address halfword
CTRL_MGR        = 0x20040B10          # UI controller manager ([+0x6c]=cur_view, [+0x2c]=trk_cont, [+0x152]=9*t+sub)

# State & DMA RAM in safe region below dual_engine .bss (0x20046200)
RAM_STATE       = 0x20046000          # 64 bytes (0x20046000..0x2004603F)
DMA_BUF         = 0x20046040          # 384 bytes (0x20046040..0x200461BF)
TELEM_BUF       = 0x200461C0          # 64 bytes (0x200461C0..0x200461FF)
MAGIC           = 0x35313557          # "W515"
HAL_TICK_ADDR   = 0x2000081C

# LED Colors (Novation palette codes)
COL_WHITE     = 0x01
COL_RED       = 0x05
COL_GREEN_HI  = 0x17
COL_GREEN_DIM = 0x20
# Tagged-brightness greens (0x8000 | brightness<<8 | palette): S1 octave-pad
# ladder. Brightness 0..127 is scaled by the stock RGB scaler at 0x080475A6
# (same mechanism as the knob-ring macro LEDs).
COL_GREEN_MID  = 0xC017  # COL_GREEN_HI @ 50%  (0x8000 | 64<<8 | 0x17)
COL_GREEN_FULL = 0xFF17  # COL_GREEN_HI @ 100% (0x8000 | 127<<8 | 0x17)
# Scaler-floor green (brightness 0 -> ~10% of the palette entry). All three
# ladder levels stay on the tagged scaler path; the untagged raw-RAM table
# (renderer content unverified) is not used for the octave pads.
COL_GREEN_NEUTRAL = 0x8017  # COL_GREEN_HI @ ~10% (0x8000 | 0<<8 | 0x17)
COL_ORANGE    = 0x2B
COL_YELLOW    = 0x2D
COL_BLUE      = 0x25
COL_PURPLE    = 0x31
COL_CYAN      = 0x4D
COL_DIM_W     = 0x02
COL_OFF       = 0x00
EXT_SRC_COLORS = (0x32, 0x20, 0x09, 0x3B, 0x25, 0x45, 0x2D, 0x49, 0x4D, 0x05)

# Offsets in RAM_STATE
O_MAGIC      = 0x00
O_S1_PAGE    = 0x04  # int8: -1..+2 (MONO2K 4 pages)
O_S1_VOICE   = 0x05  # 0..7 (last note mod 8)
O_S1_MORPH   = 0x06  # reserved
O_S2_PAGE    = 0x07  # int8: -2..+2
O_S2_VOICE   = 0x08  # 0..15 (active LXR-02 drum pad focus)
O_S2_MORPH   = 0x09  # reserved
O_METER_VAL  = 0x0A  # 0..127
O_METER_TMR  = 0x0B  # frames remaining to display 16-pad meter
O_BTN_STATE  = 0x0C  # bit 0=OctDN page-hold, bit 1=OctUP page-hold, bit 7=unit-test Shift override
O_ACT_TRACK  = 0x0D  # 0=Synth 1, 1=Synth 2, 0xFF=other
O_IN_BULK    = 0x0E  # 1 while Core 0 is in sample bulk transfer
O_WR_BLK     = 0x0F  # 0..15 ARM ring write block index
O_ENG_INIT   = 0x10  # 1 once DE_INIT completed
O_RING_INIT  = 0x11  # 0=uninit, 1=prefilling, 2=DSP magic armed
O_IN_MODE1   = 0x12  # 1 while Core 0 is in Mode 1 sample loader or mid-reboot
O_WD_TICK    = 0x13  # 0..255 counter for periodic 256-tick DSP magic self-heal check
O_S1_OCT_POS = 0x16   # uint8: MOD-tracked S1 octave echo 0..4, init 2 (v5.2.116 ladder fallback)
O_S1_OCT_FLASH = 0x17 # reserved (was: S1 octave flash frame counter)
O_S1_PRESET  = 0x14  # uint8: active Warps preset 0..95 (boot init 0)
O_S2_PRESET  = 0x15  # uint8: active LXR-02 kit 0..95 (boot init 0)
O_S2_SWAL     = 0x18  # uint32: bitmask of Synth 2 Note View swallowed pads 0..31
O_S1_OCT_SWAL = 0x1C # uint8: bit 0=pad 16 OctUP swallowed, bit 1=pad 24 OctDN swallowed
O_S2_RSTEP    = 0x1D # uint8: Synth 2 Ratchet View selected step 0..31
O_S1_OCT_PAD  = 0x1F # reserved (was: S1 octave flash target pad)
O_S2_RSWAL    = 0x20 # uint32: bitmask of Synth 2 Ratchet View swallowed pads 0..31
O_S1_EXTSRC   = 0x24 # uint8: Warps active External Audio Source 0..9
O_S1_EXTMODE  = 0x25 # uint8: bit 0 = ext_role (0=Mod, 1=Car), bit 1 = ext_gate (0=Key, 1=Open)
O_PREV_EXTSRC = 0x26 # uint8: previous O_S1_EXTSRC seen on UI thread for dirty sync
O_PREV_MUTE   = 0x27 # uint8: previous Mixer mute mask (tracks 0..7) seen on UI thread
O_PSAVE_ARM     = 0x28 # uint8: 1 when Save armed in S1/S2 Preset View
O_PSAVE_FL_TRK  = 0x29 # uint8: flash track (0 or 1)
O_PSAVE_FL_SLOT = 0x2A # uint8: flash slot (0..95)
O_PSAVE_FL_OK   = 0x2B # uint8: 1 = saved flash, 2 = SD error red flash
O_PSAVE_FL_END  = 0x2C # uint32: HAL_TICK deadline for save flash
O_SHIFT_LIVE    = 0x30 # uint8: live Shift state sampled in c_led_task
O_TELEM_REQ     = 0x31 # uint8: force telemetry packet emit
O_PFX_HELD      = 0x32 # uint8: bitmask (bits 0..6) of held FX Page pads 25..31
O_PFX_LATCH     = 0x33 # uint8: bitmask (bits 0..6) of Shift-latched FX Page pads 25..31
O_PFX_TIME      = 0x34 # uint8: most-recently-pressed time-domain FX pad (1..4 for pads 25..28)
O_STOCK_S1      = 0x35 # uint8: 1 = Stock Synth 1 (Nova Poly) mode, 0 = Warps Parasites mode
O_S2_MUTE       = 0x36 # uint16: Shift+pad drum mute bitmask (drums 0..15 == pads 16..31); engine mirror 0x20046036
O_S2_MSWAL      = 0x38 # uint16: bitmask of Shift+pad mute presses (pads 16..31 -> bits 0..15) whose release must be fully swallowed

# FX View (0x0805A6E0) Performance FX Hook Sites (bottom-right pads 25..31)
FX_VT_BASE      = 0x0805A6E0
FX_VT_PAD       = 0x0805A6E0 # stock 0x080456C1
FX_VT_PAD_REL   = 0x0805A6E4 # stock 0x0804759B (no-op bx lr)
FX_VT_LEDS      = 0x0805A6FC # stock 0x08045723
FX_PAD_STOCK    = 0x080456C0
FX_LEDS_STOCK   = 0x08045722
PFX_PAL_COLS    = (0x4D, 0x25, 0x31, 0x05, 0x2B, 0x17, 0x2D) # Cyan, Blue, Purple, Red, Orange, Green, Yellow

# Stock Motion Sequencing / Automation Router & Clear Sites (1.2.1 build 4486)
AUTO_ROUTER_VT    = 0x0805C120        # vtable[0] word holding 0x08040729 (sole caller of 0x08040728)
AUTO_ROUTER_STOCK = 0x08040728        # void router(core, param_id, val7, channel)
AUTO_CLEAR_FN     = 0x0803C68C        # void clear_auto(clear_target, knob_id, 0, 0)

# v5.1 SD Preset Save, Project Tail Persistence & USB-MIDI Telemetry Hook Sites
BTN_PRESS_ENTRY  = 0x08033320
BTN_PRESS_CONT   = 0x08033324
BTN_SAVE_ID      = 25
LED_SAVE_IDX     = 57
STORAGE_SW_SITE   = 0x08022B1C
STORAGE_SW_TBH    = 0x08022B24
STORAGE_SW_DONE   = 0x08022DB0
STORAGE_SW_SKIP   = 0x08022DB2
SD_WAIT_PROG_SITE = 0x0801B4BC   # stock: bl #0x0801B4C8 (00f004f8), sole call site
SD_WAIT_PROG_FN   = 0x0801B4C8   # stock SD_WaitCardProgramming(sd_obj, max_retries)
RTOS_YIELD_FN     = 0x0801BE60   # stock taskYIELD()
RTOS_DELAY_MS_FN  = 0x0801BE78   # stock osDelay_ms(ms) (cooperative yield loop)
SESSION_OBJ      = 0x2003D71C
SESSION_TAIL_OFF = 0x27024
PROJ_SAVE_CALL   = 0x0802FE5E
PROJ_SAVE_FN     = 0x0802F63C
PROJ_LOAD_END    = 0x0802F5B8
PROJ_NEW_END     = 0x0802F5FA
PROJ_NEW_TAIL    = 0x08029A00
SYSEX_RX_ENTRY   = 0x0801EB30
SYSEX_RX_CONT    = 0x0801EB34
SYSEX_TX_ROUTER  = 0x08020C90

# Stock Mixer Mute & DSP Level/Send Hook Sites (Pre-Fader Warps External Feed on Muted Tracks)
MIX_VIEW         = 0x200447D4        # Mixer view object ([+0x60]=stride, [+0x68]=track mute ptrs[0..7])
MIX_PAD          = 0x08046626        # Mixer pad press: push {r4,r5,r6,lr}; mov r4,r1 (70b5 0c46)
MIX_PAD_CONT     = 0x0804662A        # cmp r4, #8 (after stock prologue)
SEQ_MUTE_CALL    = 0x0804A61C        # bl 0x0803542C inside sequencer player tick (eaf7 06ff)
GETTER           = 0x08036192        # DSP group project parameter getter (r0=type, r1=idx)
MARK_DIRTY       = 0x0803BDCC        # UI-task only: mark DSP group parameter dirty
EXT_SRC_TRK_MASK = (0x00, 0x02, 0x04, 0x08, 0x0C, 0x10, 0x20, 0x40, 0x80, 0xF0)
MIX_GETTER_SITES = (
    # Levels (Synth 2, MIDI/In 1, MIDI/In 2, Drum 1..4)
    0x08028DA8, 0x08028EAA, 0x08028ED2,
    0x0802884E, 0x080288EA, 0x0802897E, 0x08028A12,
    # Reverb sends (tracks 1..7)
    0x08028B98, 0x08028BAA, 0x08028BBC, 0x08028BCE, 0x08028BE0, 0x08028BF2, 0x08028C04,
    # Delay sends (tracks 1..7)
    0x08028C26, 0x08028C38, 0x08028C4A, 0x08028C5C, 0x08028C6E, 0x08028C80, 0x08028C92,
)


def asrs_imm(rd, rm, imm):
    assert 0 <= rd <= 7 and 0 <= rm <= 7 and 1 <= imm <= 32
    return h(0x1000 | (imm & 31) << 6 | rm << 3 | rd)


def pushw(regs, lr=False):
    return h(0xE92D) + h(sum(1 << r for r in regs) | (1 << 14 if lr else 0))


def popw(regs, lr=False, pc=False):
    return h(0xE8BD) + h(sum(1 << r for r in regs) | (1 << 14 if lr else 0) | (1 << 15 if pc else 0))


def core0_base_off(img: bytes | bytearray | None = None) -> int:
    if img is None:
        return DSP0 - BASE
    ptr = int.from_bytes(img[DSP_TABLE - BASE:DSP_TABLE - BASE + 4], "little")
    return ptr - BASE


def p_off(p: int, img: bytes | bytearray | None = None) -> int:
    return core0_base_off(img) + 6 + 3 * p


def _read_p(img: bytes | bytearray, p: int) -> int:
    off = p_off(p, img)
    return int.from_bytes(img[off:off + 3], "big")


def _write_p(img: bytearray, p: int, words: list[int]):
    off = p_off(p, img)
    for i, w in enumerate(words):
        img[off + 3 * i:off + 3 * i + 3] = (w & 0xFFFFFF).to_bytes(3, "big")


DRUM_OV_X_BASE   = 0x36EC  # 4x2 [ov_start, ov_len] per-drum override mailbox ($36EC..$36F3)
DRUM_OV_INC_X   = 0x36F4  # constant $400000 (48 kHz mono base_inc) returned via r0 for P:$20DB
DRUM_SE_X_BASE  = 0x3730  # 4x2 Q23 [start, end] mailbox ($3730..$3737), $3738 m4 save, $3739 orig_start
DRUM_SE_M4_SV   = 0x3738
DRUM_SE_STRT_SV = 0x3739


def build_drum_se_dsp(base_p: int) -> tuple[list[int], dict[str, int]]:
    """Assemble Core 0 DSP56300 Drum 1-4 Per-Track Override + Sample Start/End hook (P:$20D7..$20DA).

    Live regs at P:$20D7 inside stock func_0020b3:
      r0 = &X:$1D8D[4*sample_idx]  (must point to base_inc on exit for P:$20DB read)
      r1 = $9F + drum ($9F..$A2)   (must be preserved)
      r2 = param ptr               (must be preserved)
      r3 = voice state ptr         (must be preserved; writes x:(r3+$0)=start, x:(r3+$1)=len)
      r4 = dead (overwritten at P:$2101); m4 saved/restored in X:$3738.
    """
    from dspasm_cache import assemble as _asm
    a = perf_fx_dsp._ShortAsm(base_p)

    def e(*lines: str):
        for s in lines:
            a.emit_line(s)

    def L(name: str):
        a.label(name)

    def j_to(cc: str, lbl: str):
        a.emit(perf_fx_dsp.J(cc), lbl)

    L("drum_se_hook")
    e("move m4,a", f"move a1,x:>${DRUM_SE_M4_SV:x}")
    e("move #>$ffffff,a", "move a1,m4")
    e("move r1,a", "sub #>$9f,a", "asl a", "tfr a,b")   # a = b = 2 * drum (0,2,4,6)
    e(f"add #>${DRUM_OV_X_BASE:x},a", "move a1,r4", "nop")
    e("move x:(r4)+,x0", "move x:(r4),x1")              # x0 = ov_start, x1 = ov_len
    e("tfr x1,a", "tst a")
    j_to("eq", "dse_stock_desc")
    # Per-drum override active: supply 48 kHz base_inc ($400000) via X:$36F4 -> r0
    e("move #>$400000,a", f"move a1,x:>${DRUM_OV_INC_X:x}")
    e(f"move #>${DRUM_OV_INC_X:x},r0")
    j_to("al", "dse_have_desc")

    L("dse_stock_desc")
    e("move x:(r0)+,x0")                     # x0 = orig_start (r0 += 1)
    e("move x:(r0)+,x1")                     # x1 = orig_len   (r0 += 2 total -> stock base_inc!)

    L("dse_have_desc")
    e(f"move x0,x:>${DRUM_SE_STRT_SV:x}")
    e(f"add #>${DRUM_SE_X_BASE:x},b", "move b1,r4", "nop")
    e("move x:(r4)+,y0", "move x:(r4),y1")   # y0 = start_q23, y1 = end_q23

    # Fast bypass: if start_q23 == 0 and (end_q23 == 0 or end_q23 == $7FFFFF)
    e("tfr y0,a", "tst a")
    j_to("ne", "dse_calc")
    e("tfr y1,a", "tst a")
    j_to("eq", "dse_bypass")
    e("cmp #>$7fffff,a")
    j_to("eq", "dse_bypass")

    L("dse_calc")
    # Tiny samples (orig_len <= 64): leave untouched
    e("tfr x1,a", "cmp #>64,a")
    j_to("le", "dse_bypass")

    # start_off = round(orig_len * start_q23 / 2^23) using TRUE signed mpy x1,y0,a (0x2000e0)
    e("mpy x1,y0,a", "rnd a")
    # Clamp start_off to [0, orig_len - 64]
    e("clr b", "cmp b,a", "tlt b,a")
    e("tfr x1,b", "sub #>64,b", "cmp b,a", "tgt b,a")

    # end_off: 0 or $7FFFFF -> full orig_len, else round(orig_len * end_q23 / 2^23) via mpy y1,x1,b (0x2000f8)
    e("tfr y1,b", "tst b")
    j_to("eq", "dse_end_full")
    e("cmp #>$7fffff,b")
    j_to("eq", "dse_end_full")
    e("mpy y1,x1,b", "rnd b")
    j_to("al", "dse_end_clamp")
    L("dse_end_full")
    e("tfr x1,b")

    L("dse_end_clamp")
    # Clamp end_off to [start_off + 64, orig_len]
    e("cmp x1,b", "tgt x1,b")
    e("move a1,y0", "move #>64,x0", "add x0,a")
    e("cmp a,b", "tlt a,b")
    e("tfr y0,a")                            # a = clamped start_off
    e("sub a,b")                             # b = new_len = end_off - start_off
    e(f"move x:>${DRUM_SE_STRT_SV:x},x0")
    e("add x0,a")                            # a = new_start = orig_start + start_off
    e("move a1,x:(r3+$0)")
    e("move b1,x:(r3+$1)")
    j_to("al", "dse_exit")

    L("dse_bypass")
    e("move x0,x:(r3+$0)")
    e("move x1,x:(r3+$1)")

    L("dse_exit")
    e(f"move x:>${DRUM_SE_M4_SV:x},a", "move a1,m4", "nop")
    a.emit(D.RTS)
    ws, lbls = a.assemble()
    return ws, lbls


def build_native_dsp_extra(
    base_p: int = DSP0_WORDS,
    *,
    stock_s1: bool = False,
) -> tuple[list[int], dict[str, int]]:
    """Assemble native DSP56300 engine extension (Warps+LXR or Stock-S1+LXR+PerfFX) + Drum SE hook."""
    if stock_s1:
        lxr_words, lxr_lbls = lxr_dsp.code(base_p)
        s2_entry_p = base_p + len(lxr_words)
        # Synth 2 replacement entry (replaces P:$021E..$022D while leaving Synth 1 100% stock):
        # preserves r2, r4, r5, n3, n4 in unused X:$346C..$3470, forces ONLY Synth 2 unity gain X:$0579,
        # calls lxr_entry -> Y:$0880..$08BF, restores r2/r4/r5/n3/n4 and m1=m2=$FFFFFF.
        s2_entry_words = [
            0x627000, 0x00346C,            # move r2,x:>$346c
            0x647000, 0x00346D,            # move r4,x:>$346d
            0x657000, 0x00346E,            # move r5,x:>$346e
            0x737000, 0x00346F,            # move n3,x:>$346f
            0x747000, 0x003470,            # move n4,x:>$3470
            0x44F400, 0x7FFFFF,            # move #>$7fffff,x0
            0x447000, 0x000579,            # move x0,x:>$0579 (Synth 2 unity scalar only)
            0x0BF080, lxr_lbls["lxr_entry"],
            0x62F000, 0x00346C,            # move x:>$346c,r2
            0x64F000, 0x00346D,            # move x:>$346d,r4
            0x65F000, 0x00346E,            # move x:>$346e,r5
            0x73F000, 0x00346F,            # move x:>$346f,n3
            0x74F000, 0x003470,            # move x:>$3470,n4
            0x44F400, 0xFFFFFF,            # move #>$ffffff,x0
            0x04C4A1,                      # move x0,m1
            0x04C4A2,                      # move x0,m2
            0x00000C,                      # rts
        ]
        pfx_base = s2_entry_p + len(s2_entry_words)
        # Stock Nova uses SDRAM X:$72000..$7BBFF; place Perf FX ring cleanly in free X:$7C000..$7FFFF (16k words = 8k frames)
        pfx_words, pfx_lbls = perf_fx_dsp.code(
            pfx_base,
            ring_base=0x7C000,
            ring_mod=0x3FFF,
            rep_max=8000,
            rev_max=3968,
            tape_decel=655,
            dub_echo=False,
        )
        assert not perf_fx_dsp.check_do_hazards(pfx_words, pfx_base), "perf_fx_dsp DO-loop hazard in stock_s1!"
        dse_base = pfx_base + len(pfx_words)
        dse_words, dse_lbls = build_drum_se_dsp(dse_base)
        usb_latch = dse_base + len(dse_words)
        usb_base = usb_latch + 1
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "usb_audio/a16"))
        import packed as usb_packed
        usb_words = usb_packed.generate(usb_packed.SLOTS, base=usb_base)
        usb_tail = usb_base + len(usb_words)
        usb_tail_words = [0x0BF080, usb_base, 0x0AF080, perf_fx_dsp.PFX_LIM_ENTRY]
        # Re-emit perf_fx_dsp with jmp -> usb_tail (same length, post-FX USB capture tap)
        pfx_words_usb, pfx_lbls_usb = perf_fx_dsp.code(
            pfx_base,
            ring_base=0x7C000,
            ring_mod=0x3FFF,
            rep_max=8000,
            rev_max=3968,
            tape_decel=655,
            dub_echo=False,
            lim_target=usb_tail,
        )
        assert len(pfx_words_usb) == len(pfx_words)
        pfx_words, pfx_lbls = pfx_words_usb, pfx_lbls_usb
        extra = lxr_words + s2_entry_words + pfx_words + dse_words + [0] + usb_words + usb_tail_words
        assert base_p + len(extra) <= 0x4000, f"Core 0 P-RAM overflow (stock_s1): {hex(base_p + len(extra))}"
        info = {
            **lxr_lbls,
            "s2_lxr_entry": s2_entry_p,
            "perf_fx_entry": pfx_lbls["perf_fx_entry"],
            "drum_se_hook": dse_lbls["drum_se_hook"],
            "drum_se_words": len(dse_words),
            "usb_cap_latch": usb_latch,
            "usb_cap_entry": usb_base,
            "usb_cap_tail": usb_tail,
            "usb_cap_words": 1 + len(usb_words) + len(usb_tail_words),
            "warps_words": 0,
            "lxr_words": len(lxr_words),
            "perf_fx_words": len(pfx_words),
            "total_words": base_p + len(extra),
        }
        return extra, info

    warps_words, warps_lbls = warps_dsp.code(base_p)
    lxr_base = base_p + len(warps_words)
    lxr_words, lxr_lbls = lxr_dsp.code(lxr_base)
    dual_pre_p = lxr_base + len(lxr_words)
    # Pre-entry before Drums 1..4 & Audio In (P:$01FE): clear Nova flag, pre-clear X:$3680..$369F
    # pre-fader drum tap buffer (preserving r0 & m0), force unity scalars, restore m1/m2
    dual_pre_words = [
        0x607000, 0x00346C,            # move r0,x:>$346c
        0x044EA0,                      # move m0,a
        0x547000, 0x00346D,            # move a1,x:>$346d
        0x200013,                      # clr a
        0x547000, 0x00001B,            # move a1,x:>$1b
        0x44F400, 0xFFFFFF,            # move #>$ffffff,x0
        0x04C4A0,                      # move x0,m0
        0x60F400, 0x003680,            # move #>$3680,r0
        0x000000,                      # nop
        0x0620A0,                      # rep #32
        0x565800,                      # move a,x:(r0)+
        0x56F000, 0x00346D,            # move x:>$346d,a
        0x04CCA0,                      # move a1,m0
        0x60F000, 0x00346C,            # move x:>$346c,r0
        0x44F400, 0x7FFFFF,            # move #>$7fffff,x0
        0x447000, 0x000407,            # move x0,x:>$407
        0x447000, 0x000579,            # move x0,x:>$579
        0x44F400, 0xFFFFFF,            # move #>$ffffff,x0
        0x04C4A1,                      # move x0,m1
        0x04C4A2,                      # move x0,m2
        0x00000C,                      # rts
    ]
    dual_entry_p = dual_pre_p + len(dual_pre_words)
    # Post-Drums entry (P:$020C): preserve r2, r4, r5, n3, n4 (stock P:$022C reads r4/r5 -> X:$323B/$323C)
    # in unused Warps X-RAM scratch X:$346C..$3470; run lxr_entry FIRST -> Y:$0880, then warps_entry SECOND -> Y:$0840.
    dual_entry_words = [
        0x627000, 0x00346C,            # move r2,x:>$346c
        0x647000, 0x00346D,            # move r4,x:>$346d
        0x657000, 0x00346E,            # move r5,x:>$346e
        0x737000, 0x00346F,            # move n3,x:>$346f
        0x747000, 0x003470,            # move n4,x:>$3470
        0x0BF080, lxr_lbls["lxr_entry"],
        0x0BF080, warps_lbls["warps_entry"],
        0x62F000, 0x00346C,            # move x:>$346c,r2
        0x64F000, 0x00346D,            # move x:>$346d,r4
        0x65F000, 0x00346E,            # move x:>$346e,r5
        0x73F000, 0x00346F,            # move x:>$346f,n3
        0x74F000, 0x003470,            # move x:>$3470,n4
        0x44F400, 0xFFFFFF,            # move #>$ffffff,x0
        0x04C4A1,                      # move x0,m1
        0x04C4A2,                      # move x0,m2
        0x00000C,                      # rts
    ]
    dse_base = dual_entry_p + len(dual_entry_words)
    dse_words, dse_lbls = build_drum_se_dsp(dse_base)
    usb_latch = dse_base + len(dse_words)
    usb_base = usb_latch + 1
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "usb_audio/a16"))
    import packed as usb_packed
    usb_words = usb_packed.generate(usb_packed.SLOTS, base=usb_base)
    usb_tail = usb_base + len(usb_words)
    usb_tail_words = [0x0BF080, usb_base, 0x0AF080, perf_fx_dsp.PFX_LIM_ENTRY]
    extra = warps_words + lxr_words + dual_pre_words + dual_entry_words + dse_words + [0] + usb_words + usb_tail_words
    assert base_p + len(extra) <= 0x4000, f"Core 0 P-RAM overflow: {hex(base_p + len(extra))}"
    info = {
        **warps_lbls,
        **lxr_lbls,
        "dual_pre_entry": dual_pre_p,
        "dual_dsp_entry": dual_entry_p,
        "drum_se_hook": dse_lbls["drum_se_hook"],
        "drum_se_words": len(dse_words),
        "usb_cap_latch": usb_latch,
        "usb_cap_entry": usb_base,
        "usb_cap_tail": usb_tail,
        "usb_cap_words": 1 + len(usb_words) + len(usb_tail_words),
        "warps_words": len(warps_words),
        "lxr_words": len(lxr_words),
        "total_words": base_p + len(extra),
    }
    return extra, info


def patch_dsp_core0(img: bytearray, *, stock_s1: bool = False) -> dict[str, int]:
    """Relocates Core 0 P-RAM with native engine(s) + Performance FX and hooks DSP entries."""
    while len(img) % 4 != 0:
        img.append(0xFF)

    stock_off = DSP0 - BASE
    hdr_count = int.from_bytes(img[stock_off:stock_off + 3], "big")
    hdr_dest = int.from_bytes(img[stock_off + 3:stock_off + 6], "big")
    assert (hdr_count, hdr_dest) == (DSP0_WORDS, 0), f"Unexpected Core 0 header: {hdr_count:#x} {hdr_dest:#x}"
    stock_body = bytes(img[stock_off + 6:stock_off + 6 + 3 * DSP0_WORDS])

    extra_words, info = build_native_dsp_extra(DSP0_WORDS, stock_s1=stock_s1)
    total_words = DSP0_WORDS + len(extra_words)

    new_off = len(img)
    new_ptr = BASE + new_off
    img.extend(total_words.to_bytes(3, "big") + (0).to_bytes(3, "big"))
    img.extend(stock_body)
    img.extend(D.to_bytes(extra_words))
    while len(img) % 4 != 0:
        img.append(0xFF)

    img[DSP_TABLE - BASE:DSP_TABLE - BASE + 4] = new_ptr.to_bytes(4, "little")
    info["dsp0_flash_addr"] = new_ptr

    # P:$01FC..$01FD: KEEP 100% STOCK (jsr >$198D executes DSP block setup)
    w0, w1 = _read_p(img, 0x01FC), _read_p(img, 0x01FD)
    assert (w0, w1) == (0x0BF080, 0x00198D), f"Unexpected P:$01FC: {w0:#08x} {w1:#08x}"

    w2, w3 = _read_p(img, 0x01FE), _read_p(img, 0x01FF)
    assert (w2, w3) == (0x0BF080, 0x0019BF), f"Unexpected P:$01FE: {w2:#08x} {w3:#08x}"
    wt0, wt1 = _read_p(img, 0x20A4), _read_p(img, 0x20A5)
    assert (wt0, wt1) == (0x0BF080, 0x0020B3), f"Unexpected P:$20A4: {wt0:#08x} {wt1:#08x}"
    d0, d1 = _read_p(img, 0x25E6), _read_p(img, 0x25E7)
    assert (d0, d1) == (0x0BF080, 0x0022A3), f"Unexpected P:$25E6: {d0:#08x} {d1:#08x}"

    if stock_s1:
        # Stock Synth 1: keep P:$01FE (func_0019bf), P:$20A4 (drums), P:$020C..$021B (S1 FX),
        # and P:$22A3..$25DA / P:$25E6 (Nova wavetables) 100% untouched stock!
        # Replace ONLY Synth 2 FX block at P:$021C..$022B -> jsr >s2_lxr_entry ; jmp >$022C
        ws2 = [_read_p(img, 0x021C + k) for k in range(4)]
        assert ws2 == [0x61F400, 0x002E50, 0x223700, 0x0BF080], f"Unexpected P:$021C..021F: {[hex(x) for x in ws2]}"
        _write_p(img, 0x021C, [0x0BF080, info["s2_lxr_entry"], 0x0AF080, 0x00022C])
    else:
        # Dual Engine: hook pre-drums P:$01FE, drum tap P:$20A4, and dual S1+S2 P:$020C
        _write_p(img, 0x01FE, [0x0BF080, info["dual_pre_entry"]])
        _write_p(img, 0x20A4, [0x0BF080, info["warps_drum_tap"]])

        w4 = [_read_p(img, 0x020C + k) for k in range(4)]
        assert w4 == [0x61F400, 0x002DF0, 0x223700, 0x0BF080], f"Unexpected P:$020C..020F: {[hex(x) for x in w4]}"
        _write_p(img, 0x020C, [0x0BF080, info["dual_dsp_entry"], 0x0AF080, 0x00022C])

        # Reclaim dead stock Nova wavetable init ROM P:$22A3..$25DA for Master Performance FX
        _write_p(img, 0x25E6, [0x000000, 0x000000])
        pfx_words, pfx_lbls = perf_fx_dsp.code(perf_fx_dsp.PFX_BASE, lim_target=info["usb_cap_tail"])
        assert len(pfx_words) <= perf_fx_dsp.PFX_MAX_WORDS, (
            f"perf_fx_dsp overflow: {len(pfx_words)} > {perf_fx_dsp.PFX_MAX_WORDS}"
        )
        assert pfx_lbls["perf_fx_entry"] == perf_fx_dsp.PFX_BASE
        _write_p(img, perf_fx_dsp.PFX_BASE, pfx_words)
        info["perf_fx_entry"] = pfx_lbls["perf_fx_entry"]
        info["perf_fx_words"] = len(pfx_words)

    # Hook Drum 1..4 sample start/length load inside func_0020b3 (both Warps & Stock-S1 builds)
    ds_orig = [_read_p(img, 0x20D7 + k) for k in range(4)]
    assert ds_orig == [0x44D800, 0x020384, 0x44D800, 0x0203C4], f"Unexpected P:$20D7..20DA: {[hex(x) for x in ds_orig]}"
    _write_p(img, 0x20D7, [0x0BF080, info["drum_se_hook"], 0x000000, 0x000000])

    l0, l1 = _read_p(img, 0x0276), _read_p(img, 0x0277)
    assert (l0, l1) == (0x0BF080, 0x0021C4), f"Unexpected P:$0276: {l0:#08x} {l1:#08x}"
    _write_p(img, 0x0276, [0x0BF080, info["perf_fx_entry"]])
    return info


def arm_code(base_addr: int = BASE_CODE_ADDR, *, stock_s1: bool = False):
    """Assembles ARM Thumb-2 hooks & SPI DMA streamer for Warps+LXR-02 (or Stock-S1+LXR-02)."""
    a = Asm(base_addr)
    E = a.emit

    def imm32(reg: int, val: int):
        E(movw, reg, val & 0xFFFF)
        E(movt, reg, (val >> 16) & 0xFFFF)

    # ------------------------------------------------------------------
    # Helper: ensure_init() -> r0 = RAM_STATE (clobbers r1, r2, r3)
    # Initializes RAM_STATE on cold/warm boot and calls DE_INIT once.
    # ------------------------------------------------------------------
    a.label("ensure_init")
    imm32(0, RAM_STATE)
    E(ldr_imm, 1, 0, O_MAGIC)
    imm32(2, MAGIC)
    E(cmp_reg, 1, 2)
    E(b_cond, "ei_cold", "ne")
    E(ldrb_imm, 1, 0, O_ENG_INIT)
    E(cmp_imm, 1, 0)
    E(b_cond, "ei_run_eng", "eq")
    E(bx_lr)

    a.label("ei_cold")
    E(push_list, [4, 5], lr=True)            # 3 regs = 12B + 4B sub = 16B (8-byte aligned)
    E(sub_sp_imm, 4)
    E(mov_reg, 4, 0)
    E(mov_reg, 5, 2)                         # r5 = MAGIC
    E(movs_imm, 1, 0)
    for off in range(4, 64, 4):
        E(str_imm, 1, 4, off)
    E(movs_imm, 1, WARPS_BOOT_PRESET)
    E(strb_imm, 1, 4, O_S1_PRESET)           # warps_init() starts on preset 0 (XFOLDINIT)
    E(movs_imm, 1, 2)
    E(strb_imm, 1, 4, O_S1_OCT_POS)          # v5.2.116: octave ladder starts centered
    if stock_s1:
        E(movs_imm, 1, 1)
        E(strb_w, 1, 4, O_STOCK_S1)
    E(bl, DE_INIT)
    E(movs_imm, 1, 1)
    E(strb_imm, 1, 4, O_ENG_INIT)
    E(str_imm, 5, 4, O_MAGIC)                # Publish MAGIC only AFTER DE_INIT completes
    E(mov_reg, 0, 4)
    E(add_sp_imm, 4)
    E(pop_list, [4, 5], pc=True)

    a.label("ei_run_eng")
    E(push_list, [4], lr=True)               # 8-byte aligned
    E(mov_reg, 4, 0)
    E(bl, DE_INIT)
    E(movs_imm, 1, 1)
    E(strb_imm, 1, 4, O_ENG_INIT)
    E(mov_reg, 0, 4)
    E(pop_list, [4], pc=True)

    # ------------------------------------------------------------------
    # Helper: sync_act_track() -> r0 = act_track (0, 1, or 0xFF), r1 = RAM_STATE
    # Reads live UI CTRL_MGR (0x20040B10) if initialized; preserves planted
    # O_ACT_TRACK when [CTRL_MGR + 0x6C] == 0 (Unicorn unit tests).
    # ------------------------------------------------------------------
    a.label("sync_act_track")
    E(push_list, [4], lr=True)               # 8-byte aligned
    E(bl, "ensure_init")
    E(mov_reg, 4, 0)
    imm32(2, CTRL_MGR)
    E(ldr_imm, 0, 2, 0x6C)                   # active top-level view
    E(cmp_imm, 0, 0)
    E(b_cond, "sat_keep", "eq")              # unit-test mode: keep planted O_ACT_TRACK
    E(ldr_imm, 3, 2, 0x2C)                   # track container view
    E(cmp_reg, 0, 3)
    E(b_cond, "sat_other", "ne")             # Mixer / FX / Reverb / Delay / Sidechain -> 0xFF
    E(ldrb_w, 0, 2, 0x152)                   # S_CUR = 9 * track + subview
    E(cmp_imm, 0, 8)
    E(b_cond, "sat_s1", "ls")                # 0..8 -> Synth 1 (0)
    E(cmp_imm, 0, 17)
    E(b_cond, "sat_s2", "ls")                # 9..17 -> Synth 2 (1)
    a.label("sat_other")
    E(movs_imm, 0, 0xFF)
    E(b, "sat_store")
    a.label("sat_s1")
    E(movs_imm, 0, 0)
    E(b, "sat_store")
    a.label("sat_s2")
    E(movs_imm, 0, 1)
    a.label("sat_store")
    E(strb_imm, 0, 4, O_ACT_TRACK)
    E(mov_reg, 1, 4)
    E(pop_list, [4], pc=True)
    a.label("sat_keep")
    E(ldrb_imm, 0, 4, O_ACT_TRACK)
    E(mov_reg, 1, 4)
    E(pop_list, [4], pc=True)

    # ------------------------------------------------------------------
    # Helper: get_shift(r0 = ctrl_obj) -> r0 = 0 or 1 (clobbers r1, r2, r3)
    # Reads Shift store [ctrl_obj + 0x0C] via PARAM_GET; falls back to
    # bit 7 of O_BTN_STATE in unit tests when ctrl_obj or [ctrl+0x0C] is 0.
    # ------------------------------------------------------------------
    a.label("get_shift")
    E(push_list, [4], lr=True)               # 8-byte aligned
    E(cmp_imm, 0, 0)
    E(b_cond, "gs_fallback", "eq")
    E(ldr_imm, 0, 0, 0x0C)
    E(cmp_imm, 0, 0)
    E(b_cond, "gs_fallback", "eq")
    E(movs_imm, 1, 0)
    E(bl, PARAM_GET)
    E(ldrb_imm, 0, 0, 0)
    E(cmp_imm, 0, 0)
    E(b_cond, "gs_ret", "eq")
    E(movs_imm, 0, 1)
    a.label("gs_ret")
    E(pop_list, [4], pc=True)
    a.label("gs_fallback")
    imm32(1, RAM_STATE)
    E(ldrb_imm, 0, 1, O_BTN_STATE)
    E(lsrs_imm, 0, 0, 7)                     # bit 7 = unit-test Shift flag
    E(pop_list, [4], pc=True)

    # ------------------------------------------------------------------
    # 1. DSP Synth Note Entry Hook (replaces 0x080497CA)
    # Entry: r0 = track (0=S1, 1=S2, 0x10=Drums, 0xFF=Master Filter),
    #        r1 = note (0..127), r2 = vel (0 = Note-Off, 1..127 = Note-On)
    # ------------------------------------------------------------------
    a.label("c_dsp_note")
    E(cmp_imm, 0, 1)
    E(b_cond, "dsp_note_stock", "ne" if stock_s1 else "hi")  # stock_s1 passes track 0 too

    E(push_list, [4, 5, 6, 7], lr=True)      # 5 words + 1 word sub = 24B (8-byte aligned)
    E(sub_sp_imm, 4)
    E(mov_reg, 4, 0)                         # r4 = track (0 or 1)
    E(mov_reg, 5, 1)                         # r5 = note
    E(mov_reg, 6, 2)                         # r6 = vel
    E(bl, "ensure_init")
    E(mov_reg, 7, 0)                         # r7 = RAM_STATE

    E(cmp_imm, 6, 0)
    E(b_cond, "dn_call", "eq")               # Note-Off: straight to DE_NOTE

    # If UI CTRL_MGR is uninitialized (unit test), update O_ACT_TRACK & Synth 2 pad focus
    imm32(0, CTRL_MGR)
    E(ldr_imm, 0, 0, 0x6C)
    E(cmp_imm, 0, 0)
    E(b_cond, "dn_focus_ut", "eq")
    # Live UI active: never hijack Synth 2's selected drum pad on sequencer/MIDI note-on
    E(cmp_imm, 4, 0)
    E(b_cond, "dn_s1_focus", "eq")
    E(b, "dn_call")

    a.label("dn_focus_ut")
    E(strb_imm, 4, 7, O_ACT_TRACK)
    E(cmp_imm, 4, 0)
    E(b_cond, "dn_s1_focus", "eq")
    # Synth 2 (unit test): Notes 36..51 update active drum pad focus 0..15
    E(cmp_imm, 5, 36)
    E(b_cond, "dn_call", "lo")
    E(cmp_imm, 5, 51)
    E(b_cond, "dn_call", "hi")
    E(mov_reg, 0, 5)
    E(subs_imm8, 0, 36)
    E(strb_imm, 0, 7, O_S2_VOICE)
    E(b, "dn_call")

    a.label("dn_s1_focus")
    E(movs_imm, 0, 7)
    E(ands_reg, 0, 5)
    E(strb_imm, 0, 7, O_S1_VOICE)

    a.label("dn_call")
    E(mov_reg, 0, 4)
    E(mov_reg, 1, 5)
    E(mov_reg, 2, 6)
    E(bl, DE_NOTE)
    E(add_sp_imm, 4)
    E(pop_list, [4, 5, 6, 7], pc=True)

    a.label("dsp_note_stock")
    E(cmp_imm, 0, 0xFF)
    E(push_list, [4, 5, 6], lr=True)
    E(b_w, DSP_NOTE_CONT)

    # ------------------------------------------------------------------
    # 1b. DSP Synth Note-Off Entry Hook (replaces 0x08049758)
    # Entry: r0 = track (0=S1, 1=S2, 0x10=Drums), r1 = note (0..127)
    # Stock at 0x08049758: push {r4, r5, r7, lr} ; mov r4, r1
    # ------------------------------------------------------------------
    a.label("c_dsp_note_off")
    E(cmp_imm, 0, 1)
    E(b_cond, "dsp_noteoff_stock", "ne" if stock_s1 else "hi")  # stock_s1 passes track 0 too
    E(push_list, [4, 5], lr=True)             # 3 regs (12B) + 4B sub = 16B (8-byte aligned)
    E(sub_sp_imm, 4)
    E(mov_reg, 4, 0)                          # r4 = track
    E(mov_reg, 5, 1)                          # r5 = note
    E(bl, "ensure_init")
    E(mov_reg, 0, 4)                          # r0 = track
    E(mov_reg, 1, 5)                          # r1 = note
    E(movs_imm, 2, 0)                         # r2 = vel = 0 (Note-Off)
    E(bl, DE_NOTE)
    E(add_sp_imm, 4)
    E(pop_list, [4, 5], pc=True)

    a.label("dsp_noteoff_stock")
    E(push_list, [4, 5, 7], lr=True)          # stock 0x08049758: push {r4, r5, r7, lr}
    E(mov_reg, 4, 1)                          # stock 0x0804975A: mov r4, r1
    E(b_w, DSP_NOTEOFF_CONT)                  # continue at 0x0804975C

    # ------------------------------------------------------------------
    # 2. Octave Button Hooks (0x08033620, 0x08033660, 0x0803381A)
    # - Synth 1 (MONO2K) & Synth 2 (LXR-02): Direct Octave UP/DOWN changes knob page
    #   (S1: -1..+2, S2: -2..+2, UP+DOWN=0) WITHOUT Shift, except in Preset View
    #   (S1: S_CUR == 0, S2: S_CUR == 9) without Shift where UP/DOWN still pages presets.
    #   (In Synth 1 Note View, left 2 pads 16 & 24 handle musical Octave UP/DOWN.)
    # - Drums / MIDI / Mixer / Scale: 100% stock Octave UP/DOWN.
    # ------------------------------------------------------------------
    a.label("c_octdn")
    E(ldr_imm, 0, 4, 0x6C)
    E(cmp_imm, 0, 0)
    E(b_cond, "octdn_chk", "eq")             # unit test ([r4+0x6c]==0)
    E(ldr_imm, 1, 4, 0x2C)
    E(cmp_reg, 0, 1)
    E(b_cond, "octdn_stock", "ne")           # Scale / Mixer / FX view -> 100% stock

    a.label("octdn_chk")
    E(bl, "sync_act_track")                  # r0 = act_track, r1 = RAM_STATE
    E(cmp_imm, 0, 1)
    E(b_cond, "octdn_stock", "ne" if stock_s1 else "hi")  # stock_s1 passes S1 too
    E(ldr_imm, 2, 4, 0x6C)
    E(cmp_imm, 2, 0)
    E(b_cond, "octdn_do", "eq")              # unit test ([r4+0x6c]==0)
    E(movs_imm, 3, S1_PRESET_SUB)
    E(cmp_imm, 0, 0)
    E(it, "ne")
    E(movs_imm, 3, 9)
    E(ldrb_w, 2, 4, 0x152)
    E(cmp_reg, 2, 3)
    E(b_cond, "octdn_do", "ne")              # outside Preset View -> direct knob page!
    E(push_list, [0, 1])                     # preserve r0=track, r1=RAM_STATE (8B aligned)
    E(mov_reg, 0, 4)
    E(bl, "get_shift")
    E(mov_reg, 2, 0)
    E(pop_list, [0, 1])
    E(cmp_imm, 2, 0)
    E(b_cond, "octdn_stock", "eq")           # unshifted in Preset View -> stock preset paging
    a.label("octdn_do")

    # Mark bit 0 (OctDN swallowed) in O_BTN_STATE; if bit 1 (OctUP) also held -> reset page to 0
    E(ldrb_imm, 2, 1, O_BTN_STATE)
    E(movs_imm, 3, 1)
    E(orrs_reg, 3, 2)
    E(strb_imm, 3, 1, O_BTN_STATE)
    E(lsls_imm, 3, 2, 30)                    # bit 1 -> bit 31 (N flag)
    E(b_cond, "oct_reset", "mi")

    E(cmp_imm, 0, 0)
    E(b_cond, "s2_pgdn", "ne")
    # Synth 1 page down (min -1 = 0xFF)
    E(ldrb_imm, 2, 1, O_S1_PAGE)
    E(cmp_imm, 2, 0xFF)
    E(b_cond, "oct_exit", "eq")
    E(subs_imm8, 2, 1)
    E(strb_imm, 2, 1, O_S1_PAGE)
    E(b, "oct_exit")

    a.label("s2_pgdn")
    E(ldrb_imm, 2, 1, O_S2_PAGE)
    E(cmp_imm, 2, 0xFE)                      # min -2 = 0xFE
    E(b_cond, "oct_exit", "eq")
    E(subs_imm8, 2, 1)
    E(strb_imm, 2, 1, O_S2_PAGE)
    E(b, "oct_exit")

    a.label("octdn_stock")
    E(ldr_imm, 0, 4, 0x6C)
    E(ldr_imm, 1, 4, 0x2C)
    E(b_w, BTN_DOWN_CONT)

    a.label("c_octup")
    E(ldr_imm, 0, 4, 0x6C)
    E(cmp_imm, 0, 0)
    E(b_cond, "octup_chk", "eq")
    E(ldr_imm, 1, 4, 0x2C)
    E(cmp_reg, 0, 1)
    E(b_cond, "octup_stock", "ne")

    a.label("octup_chk")
    E(bl, "sync_act_track")                  # r0 = act_track, r1 = RAM_STATE
    E(cmp_imm, 0, 1)
    E(b_cond, "octup_stock", "ne" if stock_s1 else "hi")  # stock_s1 passes S1 too
    E(ldr_imm, 2, 4, 0x6C)
    E(cmp_imm, 2, 0)
    E(b_cond, "octup_do", "eq")              # unit test ([r4+0x6c]==0)
    E(movs_imm, 3, S1_PRESET_SUB)
    E(cmp_imm, 0, 0)
    E(it, "ne")
    E(movs_imm, 3, 9)
    E(ldrb_w, 2, 4, 0x152)
    E(cmp_reg, 2, 3)
    E(b_cond, "octup_do", "ne")              # outside Preset View -> direct knob page!
    E(push_list, [0, 1])                     # preserve r0=track, r1=RAM_STATE (8B aligned)
    E(mov_reg, 0, 4)
    E(bl, "get_shift")
    E(mov_reg, 2, 0)
    E(pop_list, [0, 1])
    E(cmp_imm, 2, 0)
    E(b_cond, "octup_stock", "eq")           # unshifted in Preset View -> stock preset paging
    a.label("octup_do")

    # Mark bit 1 (OctUP swallowed) in O_BTN_STATE; if bit 0 (OctDN) also held -> reset page to 0
    E(ldrb_imm, 2, 1, O_BTN_STATE)
    E(movs_imm, 3, 2)
    E(orrs_reg, 3, 2)
    E(strb_imm, 3, 1, O_BTN_STATE)
    E(lsls_imm, 3, 2, 31)                    # bit 0 -> bit 31 (N flag)
    E(b_cond, "oct_reset", "mi")

    E(cmp_imm, 0, 0)
    E(b_cond, "s2_pgup", "ne")
    # Synth 1 page up (max +2 for MONO2K)
    E(ldrb_imm, 2, 1, O_S1_PAGE)
    E(cmp_imm, 2, 2)
    E(b_cond, "oct_exit", "eq")
    E(adds_imm8, 2, 1)
    E(strb_imm, 2, 1, O_S1_PAGE)
    E(b, "oct_exit")

    a.label("s2_pgup")
    E(ldrb_imm, 2, 1, O_S2_PAGE)
    E(cmp_imm, 2, 2)                         # max +2
    E(b_cond, "oct_exit", "eq")
    E(adds_imm8, 2, 1)
    E(strb_imm, 2, 1, O_S2_PAGE)
    E(b, "oct_exit")

    a.label("oct_reset")
    E(movs_imm, 2, 0)
    E(cmp_imm, 0, 0)
    E(b_cond, "oct_res_s2", "ne")
    E(strb_imm, 2, 1, O_S1_PAGE)
    E(b, "oct_exit")
    a.label("oct_res_s2")
    E(strb_imm, 2, 1, O_S2_PAGE)

    a.label("oct_exit")
    E(b_w, BTN_EXIT)

    a.label("octup_stock")
    E(ldr_imm, 0, 4, 0x6C)
    E(ldr_imm, 1, 4, 0x2C)
    E(b_w, BTN_UP_CONT)

    # Button Release Hook (replaces 0x0803381A: push {r3, r4, r5, lr} ; mov r4, r0)
    # Swallows the matching release of a Shift+Octave page press so stock never transposes patterns.
    a.label("c_btn_rel")
    E(cmp_imm, 1, 19)                        # Case 19 = Octave DOWN
    E(b_cond, "rel_dn", "eq")
    E(cmp_imm, 1, 20)                        # Case 20 = Octave UP
    E(b_cond, "rel_up", "eq")
    a.label("rel_stock")
    E(push_list, [3, 4, 5], lr=True)
    E(mov_reg, 4, 0)
    E(b_w, BTN_REL_CONT)

    a.label("rel_dn")
    E(movs_imm, 2, 1)
    E(b, "rel_chk")
    a.label("rel_up")
    E(movs_imm, 2, 2)
    a.label("rel_chk")
    E(push_list, [0, 1])
    imm32(0, RAM_STATE)
    E(ldr_imm, 1, 0, O_MAGIC)
    imm32(3, MAGIC)
    E(cmp_reg, 1, 3)
    E(b_cond, "rel_pass", "ne")
    E(ldrb_imm, 1, 0, O_BTN_STATE)
    E(mov_reg, 3, 1)
    E(ands_reg, 3, 2)
    E(b_cond, "rel_pass", "eq")              # Was a normal stock press -> run stock release
    E(bics_reg, 1, 2)                        # Clear held bit & swallow release
    E(strb_imm, 1, 0, O_BTN_STATE)
    E(pop_list, [0, 1])
    E(bx_lr)
    a.label("rel_pass")
    E(pop_list, [0, 1])
    E(b, "rel_stock")

    # ------------------------------------------------------------------
    # 3. Macro Encoder Hook (replaces 0x08033848)
    # Entry: r0 = mgr, r1 = knob_id (0..7), r2 = delta (int32)
    # Preserves r0, r1, r2, r4 into KNOB_CONT (0x0803384C: mov r5, r1).
    # ------------------------------------------------------------------
    a.label("c_knob")
    E(push_list, [4, 5, 6], lr=True)         # +16B (stock prologue)
    E(mov_reg, 4, 0)                         # r4 = mgr (stock prologue)
    E(push_list, [0, 1, 2, 3])               # +16B -> 32B total (8-byte aligned)

    E(cmp_imm, 1, 7)
    E(b_cond, "knob_done", "hi")             # Ignore non-macro encoders (knob_id >= 8)

    E(bl, "sync_act_track")                  # r0 = act_track, r1 = RAM_STATE
    E(cmp_imm, 0, 1)
    E(b_cond, "knob_done", "ne" if stock_s1 else "hi")  # stock_s1 passes S1 straight to stock KNOB_CONT

    E(mov_reg, 5, 0)                         # r5 = track (0 or 1)
    E(mov_reg, 6, 1)                         # r6 = RAM_STATE
    E(mov_reg, 0, 4)
    E(bl, "get_shift")                       # r0 = shift (0 or 1)

    E(sub_sp_imm, 8)                         # +8B -> 40B total (8-byte aligned for AAPCS)
    E(str_sp, 0, 4)                          # arg6 [sp, #4] = shift
    E(ldr_sp, 2, 16)                         # orig r2 (delta) at [sp, #8 + 8]
    E(str_sp, 2, 0)                          # arg5 [sp, #0] = delta
    E(ldr_sp, 3, 12)                         # arg4 r3 = knob_id at [sp, #8 + 4]

    E(cmp_imm, 5, 0)
    E(b_cond, "knob_s2", "ne")
    E(ldrb_imm, 1, 6, O_S1_PAGE)
    E(ldrb_imm, 2, 6, O_S1_VOICE)
    E(b, "knob_call")
    a.label("knob_s2")
    E(ldrb_imm, 1, 6, O_S2_PAGE)
    E(ldrb_imm, 2, 6, O_S2_VOICE)

    a.label("knob_call")
    E(lsls_imm, 1, 1, 24)
    E(raw, asrs_imm(1, 1, 24))               # sign-extend page int8 -> int32
    E(mov_reg, 0, 5)                         # arg1 r0 = track
    E(bl, DE_KNOB)
    E(add_sp_imm, 8)

    # For Synth 1 & Synth 2: parameter updated in C engine. Return directly!
    # Bypassing stock KNOB_CONT stops stock firmware from displaying the 16-pad meter
    # on pads 16..31 and prevents stock from sending unwanted Nova parameter SPI messages.
    # Knob values are displayed via LED ring brightness (c_led_conv).
    E(pop_list, [0, 1, 2, 3])
    E(pop_list, [4, 5, 6], pc=True)

    a.label("knob_done")
    # For non-synth tracks (or non-macro knobs): pass through to stock KNOB_CONT
    E(pop_list, [0, 1, 2, 3])
    E(b_w, KNOB_CONT)

    # ------------------------------------------------------------------
    # 4. Sample Upload Bulk-Transfer Guard Hooks (0x080295E4 & 0x08029626)
    # ------------------------------------------------------------------
    a.label("c_bulk_enter")
    E(cmp_imm, 0, 0)
    E(b_cond, "be_cont", "ne")
    imm32(1, RAM_STATE)
    E(ldr_imm, 2, 1, O_MAGIC)
    imm32(3, MAGIC)
    E(cmp_reg, 2, 3)
    E(b_cond, "be_cont", "ne")
    E(movs_imm, 2, 1)
    E(strb_imm, 2, 1, O_IN_BULK)
    a.label("be_cont")
    E(push_list, [3, 4, 5], lr=True)
    E(mov_reg, 4, 0)
    E(b_w, BULK_ENTER_CONT)

    a.label("c_bulk_leave")
    E(cmp_imm, 0, 0)
    E(b_cond, "bl_cont", "ne")
    imm32(1, RAM_STATE)
    E(ldr_imm, 2, 1, O_MAGIC)
    imm32(3, MAGIC)
    E(cmp_reg, 2, 3)
    E(b_cond, "bl_cont", "ne")
    E(movs_imm, 2, 0)
    E(strb_imm, 2, 1, O_RING_INIT)           # Always reset O_RING_INIT=0 after Core 0 sample bulk/mode switch
    E(ldrb_imm, 3, 1, O_IN_MODE1)
    E(cmp_imm, 3, 0)
    E(b_cond, "bl_cont", "ne")               # Stay in SPI hold until c_dsp_boot0 finishes Mode 0 boot
    E(strb_imm, 2, 1, O_IN_BULK)
    a.label("bl_cont")
    E(push_list, [3, 4, 5], lr=True)
    E(mov_reg, 4, 0)
    E(b_w, BULK_LEAVE_CONT)

    # ------------------------------------------------------------------
    # 4b. DSP Mode-1 <-> Mode-0 Boot Guard Hooks (0x0801F544 & 0x0801F568)
    # Prevents c_audio_svc from streaming LUTs/mailbox into Mode 1 before
    # Mode 0 boots and zeroes Core 0 X:$0000..$5FFF / Y:$0000..$5FFF.
    # ------------------------------------------------------------------
    a.label("c_dsp_boot1")
    imm32(1, RAM_STATE)
    E(ldr_imm, 2, 1, O_MAGIC)
    imm32(3, MAGIC)
    E(cmp_reg, 2, 3)
    E(b_cond, "db1_cont", "ne")
    E(movs_imm, 2, 1)
    E(strb_imm, 2, 1, O_IN_MODE1)
    E(strb_imm, 2, 1, O_IN_BULK)
    E(movs_imm, 2, 0)
    E(strb_imm, 2, 1, O_RING_INIT)
    a.label("db1_cont")
    a.label("db1_tail")
    E(b_w, DSP_BOOT_MODE)

    a.label("c_dsp_boot0")
    E(push_list, [4], lr=True)               # 2 regs = 8 bytes (8-byte aligned)
    imm32(4, RAM_STATE)
    E(ldr_imm, 1, 4, O_MAGIC)
    imm32(2, MAGIC)
    E(cmp_reg, 1, 2)
    E(b_cond, "db0_call", "ne")
    E(movs_imm, 1, 1)
    E(strb_imm, 1, 4, O_IN_MODE1)
    E(strb_imm, 1, 4, O_IN_BULK)
    E(movs_imm, 1, 0)
    E(strb_imm, 1, 4, O_RING_INIT)
    a.label("db0_call")
    E(movs_imm, 0, 0)                        # Mode 0 (main DSP)
    a.label("db0_call_bl")
    E(bl, DSP_BOOT_MODE)
    E(ldr_imm, 1, 4, O_MAGIC)
    imm32(2, MAGIC)
    E(cmp_reg, 1, 2)
    E(b_cond, "db0_ret", "ne")
    E(movs_imm, 1, 0)
    E(strb_imm, 1, 4, O_IN_MODE1)
    E(strb_imm, 1, 4, O_IN_BULK)
    E(strb_imm, 1, 4, O_RING_INIT)
    E(strb_imm, 1, 4, O_WD_TICK)
    a.label("db0_ret")
    E(pop_list, [4], pc=True)

    # ------------------------------------------------------------------
    # 5. DSP Service Tick Audio Streamer (replaces 0x080213AA: b.w 0x08028382)
    # Streams dirty mailbox parameters via safe polled DSP_WRITE_X, guarded
    # around Mode-1 sample loading and backed by a 256-tick magic watchdog.
    # ------------------------------------------------------------------
    a.label("c_audio_svc")
    E(push_list, [4, 5, 6, 7], lr=True)      # 5 words + 3 words sub = 32B (8-byte aligned)
    E(sub_sp_imm, 12)
    E(bl, "ensure_init")
    E(mov_reg, 4, 0)                         # r4 = RAM_STATE

    E(ldrb_imm, 0, 4, O_IN_BULK)
    E(ldrb_imm, 1, 4, O_IN_MODE1)
    E(orrs_reg, 0, 1)
    E(cmp_imm, 0, 0)
    E(b_cond, "svc_not_bulk", "eq")
    E(b, "svc_exit")                         # Yield SPI during sample-pack bulk upload or Mode 1
    a.label("svc_not_bulk")

    # Every 256 idle/armed ticks (~256 ms), verify LXR_MAGIC & M2K_MAGIC are still intact on Core 0
    E(ldrb_imm, 0, 4, O_RING_INIT)
    E(cmp_imm, 0, 2)
    E(b_cond, "svc_sync", "ne")
    E(ldrb_imm, 0, 4, O_WD_TICK)
    E(adds_imm8, 0, 1)
    E(raw, h(0xB2C0))                        # uxtb r0, r0
    E(strb_imm, 0, 4, O_WD_TICK)
    E(cmp_imm, 0, 0)
    E(b_cond, "svc_sync", "ne")

    E(movs_imm, 0, 0)
    E(movw, 1, LXR_MAGIC_X)
    E(bl, DSP_READ_X)
    E(lsrs_imm, 0, 0, 8)
    imm32(1, LXR_MAGIC_VAL)
    E(cmp_reg, 0, 1)
    if stock_s1:
        E(b_cond, "svc_wd_inval", "eq")
    else:
        E(b_cond, "svc_wd_fail", "ne")

        E(movs_imm, 0, 0)
        E(movw, 1, WARPS_MAGIC_X)
        E(bl, DSP_READ_X)
        E(lsrs_imm, 0, 0, 8)
        imm32(1, WARPS_MAGIC_VAL)
        E(cmp_reg, 0, 1)
        E(b_cond, "svc_wd_inval", "eq")

    a.label("svc_wd_fail")
    E(movs_imm, 0, 0)
    E(strb_imm, 0, 4, O_RING_INIT)           # Trigger full LUT + mailbox + magic re-sync

    a.label("svc_wd_inval")
    imm32(0, ADDR_CACHE)
    E(movw, 1, 0xFFFF)
    E(strh_imm, 1, 0, 0)                     # Invalidate ADDR_CACHE after watchdog DSP_READ_X

    a.label("svc_sync")

    # Sync dirty DSP56300 mailbox words via DE_SYNC_DSP(DMA_BUF, SYNC_MAX_PAIRS) -> DSP_WRITE_X
    # ZERO live audio DMA streaming (DSP_DMA_WRITE is never called!).
    imm32(0, DMA_BUF)
    E(movs_imm, 1, SYNC_MAX_PAIRS)
    E(bl, DE_SYNC_DSP)
    E(cmp_imm, 0, 0)
    E(b_cond, "svc_telem", "eq")

    E(mov_reg, 6, 0)                         # r6 = pair count (1..SYNC_MAX_PAIRS)
    imm32(5, DMA_BUF)                        # r5 = pair cursor [x_addr, val24]
    E(ldrb_imm, 0, 4, O_RING_INIT)
    E(cmp_imm, 0, 0)
    E(b_cond, "svc_inval_cache", "ne")
    E(movs_imm, 0, 1)
    E(strb_imm, 0, 4, O_RING_INIT)           # 1 = boot LUT/mailbox upload in progress

    a.label("svc_inval_cache")
    # Invalidate stock ADDR_CACHE (0x20003D00) = 0xFFFF before every write burst:
    # SVC_CONT's DSP_READ_X(0, 0x802F) moves Core 0's SHI pointer to Y:$0030
    # without updating 0x20003D00, which would otherwise cause contiguous DSP_WRITE_X
    # calls on the next tick to skip DSP_SET_ADDR and write to Y:$0030 instead of X-RAM.
    imm32(0, ADDR_CACHE)
    E(movw, 1, 0xFFFF)
    E(strh_imm, 1, 0, 0)

    a.label("svc_pair_loop")
    E(ldr_imm, 2, 5, 0)                      # r2 = x_addr
    E(ldr_imm, 1, 5, 4)                      # r1 = val24
    E(lsls_imm, 1, 1, 8)                     # r1 = val24 << 8 (for DSP_WRITE_X)
    E(movs_imm, 0, 0)                        # r0 = core 0
    E(bl, DSP_WRITE_X)

    # Mark O_RING_INIT = 2 once LXR_MAGIC_X (0x3500) is armed at end of boot upload
    E(ldr_imm, 2, 5, 0)
    E(movw, 0, LXR_MAGIC_X)
    E(cmp_reg, 2, 0)
    E(b_cond, "svc_next_pair", "ne")
    E(movs_imm, 0, 2)
    E(strb_imm, 0, 4, O_RING_INIT)

    a.label("svc_next_pair")
    E(adds_imm8, 5, 8)
    E(subs_imm8, 6, 1)
    E(b_cond, "svc_pair_loop", "ne")

    a.label("svc_telem")
    imm32(2, ROUTER_PTR)
    E(ldr_imm, 0, 2, 0)
    E(cmp_imm, 0, 0)
    E(b_cond, "svc_exit", "eq")              # Skip when router uninitialized (early boot / unit tests)
    E(mov_reg, 5, 0)                         # r5 = router
    imm32(0, TELEM_BUF)
    E(movs_imm, 1, 0)
    E(bl, DE_TELEM_POLL)                     # r0 = 0 or 34
    E(cmp_imm, 0, 0)
    E(b_cond, "svc_exit", "eq")
    imm32(1, TELEM_BUF)
    E(str_sp, 1, 0)                          # desc2[0] = TELEM_BUF
    E(str_sp, 0, 4)                          # desc2[1] = byte_len (34)
    E(mov_reg, 0, 5)                         # r0 = router
    E(movs_imm, 1, 1)                        # r1 = port_mask 0x01 (USB-MIDI ONLY)
    E(mov_reg, 2, 13)                        # r2 = sp (&desc2)
    E(bl, SYSEX_TX_ROUTER)

    a.label("svc_exit")
    E(add_sp_imm, 12)
    E(raw, popw([4, 5, 6, 7], lr=True))
    E(b_w, SVC_CONT)

    # ------------------------------------------------------------------
    # 7. Stock LED Converter Hook (replaces 0x080342B0: ldrh r7, [r6] ; movs r4, #0xff)
    # Decodes tagged custom brightness for the stock RGB scaler while passing
    # untagged stock color and animation codes through with their original 16-bit value.
    # ------------------------------------------------------------------
    a.label("c_led_conv")
    E(ldrh_imm, 7, 6, 0)                     # r7 = full stock/custom LED code
    E(lsrs_imm, 4, 7, 8)                     # r4 = high byte
    E(cmp_imm, 4, 0x80)
    E(b_cond, "lc_stock", "lo")             # preserve stock color and pulse codes (< 0x8000)
    E(movs_imm, 0, 0x7F)
    E(ands_reg, 4, 0)                        # r4 = tagged custom brightness 0..127
    E(raw, h(0xB2FF))                        # uxtb r7, r7 (custom palette color)
    E(b_w, LED_CONV_CONT)
    a.label("lc_stock")
    E(movs_imm, 4, 0xFF)                     # stock intensity and full 16-bit LED code
    E(b_w, LED_CONV_CONT)

    # ------------------------------------------------------------------
    # 8. Dirty Parameter Hook (replaces 0x0803BDCC)
    # Note: 0x0803BDCC(r0=kind, r1=param_idx) is MARK_DIRTY, NOT preset load!
    # Forward straight to stock 0x0803BDD0 without calling DE_LOAD_PRESET
    # (real preset selection is handled by Hook #9 c_preset_pad at 0x0804D296).
    # ------------------------------------------------------------------
    a.label("c_preset_load")
    a.label("preset_load_stock")
    E(push_list, [3, 4, 5], lr=True)         # stock 0x0803BDCC: push {r3, r4, r5, lr}
    E(mov_reg, 5, 1)                         # stock 0x0803BDCE: mov r5, r1
    E(b_w, DSP_PRESET_CONT)                  # continue at 0x0803BDD0

    # ------------------------------------------------------------------
    # 11. Note View Customizations (Synth 1 Green Octave Pads & Synth 2 Filtered Drum Grid)
    #     Hooks PAD_ENTRY (0x08033282) & PADUP_ENTRY (0x080332FE)
    # ------------------------------------------------------------------
    a.label("c_s1_is_noteview")               # r0 = mgr -> r0 = 1 iff Synth 1 Note View active
    E(cmp_imm, 0, 0)
    E(b_cond, "snv_no", "eq")
    E(ldr_imm, 1, 0, 0x6C)                    # active top-level view
    E(cmp_imm, 1, 0)
    E(b_cond, "s1nv_sub", "eq")               # unit tests without [mgr+0x6C] set
    E(ldr_imm, 2, 0, 0x2C)                    # track container view
    E(cmp_reg, 1, 2)
    E(b_cond, "snv_no", "ne")                 # non-track view (FX/Mixer/Projects/Scales/etc.) -> 0
    a.label("s1nv_sub")
    E(ldrb_w, 1, 0, 0x152)                    # subview = 9*t + sub; S1 Note View == 1
    E(cmp_imm, 1, S1_NOTE_SUB)
    E(b_cond, "snv_no", "ne")
    E(movs_imm, 0, 1)
    E(bx_lr)

    a.label("snv_no")                       # shared return-0 label for note-view checks
    E(movs_imm, 0, 0)
    E(bx_lr)

    a.label("c_s2_is_noteview")               # r0 = mgr -> r0 = 1 iff Synth 2 Note View active
    E(cmp_imm, 0, 0)
    E(b_cond, "snv_no", "eq")
    E(ldr_imm, 1, 0, 0x6C)                    # active top-level view
    E(cmp_imm, 1, 0)
    E(b_cond, "s2nv_sub", "eq")               # unit tests without [mgr+0x6C] set
    E(ldr_imm, 2, 0, 0x2C)                    # track container view
    E(cmp_reg, 1, 2)
    E(b_cond, "snv_no", "ne")                 # non-track view (FX/Mixer/Projects/Scales/etc.) -> 0
    a.label("s2nv_sub")
    E(ldrb_w, 1, 0, 0x152)                    # subview = 9*t + sub; S2 Note View == 10
    E(cmp_imm, 1, S2_NOTE_SUB)
    E(b_cond, "snv_no", "ne")
    E(movs_imm, 0, 1)
    E(bx_lr)

    a.label("c_s2_is_ratchetview")            # r0 = mgr -> r0 = 1 iff Synth 2 Gate(12) or Micro(17) view active
    E(cmp_imm, 0, 0)
    E(b_cond, "snv_no", "eq")
    E(ldr_imm, 1, 0, 0x6C)                    # active top-level view
    E(cmp_imm, 1, 0)
    E(b_cond, "s2rv_sub", "eq")               # unit tests without [mgr+0x6C] set
    E(ldr_imm, 2, 0, 0x2C)                    # track container view
    E(cmp_reg, 1, 2)
    E(b_cond, "snv_no", "ne")                 # non-track view (FX/Mixer/Projects/Scales/etc.) -> 0
    a.label("s2rv_sub")
    E(ldrb_w, 1, 0, 0x152)                    # subview = 9*t + sub; Gate==12, Micro==17
    E(cmp_imm, 1, S2_GATE_SUB)
    E(b_cond, "srv_yes", "eq")
    E(cmp_imm, 1, S2_MICRO_SUB)
    E(b_cond, "snv_no", "ne")
    a.label("srv_yes")
    E(movs_imm, 0, 1)
    E(bx_lr)

    a.label("c_s2_is_clr_dup")                # r0 = mgr -> r0 = 1 iff Clear or Duplicate held
    E(push_list, [4], lr=True)                # 8B aligned
    E(cmp_imm, 0, 0)
    E(b_cond, "scd_no", "eq")
    E(ldr_imm, 0, 0, 0x20)
    E(cmp_imm, 0, 0)
    E(b_cond, "scd_no", "eq")
    E(ldr_imm, 0, 0, 0x0C)
    E(cmp_imm, 0, 0)
    E(b_cond, "scd_no", "eq")
    E(movs_imm, 1, 0)
    E(bl, PARAM_GET)
    E(cmp_imm, 0, 0)
    E(b_cond, "scd_no", "eq")
    E(ldrb_imm, 0, 0, 0)
    E(movs_imm, 1, 3)
    E(ands_reg, 0, 1)
    E(cmp_imm, 0, 0)
    E(b_cond, "scd_no", "eq")
    E(movs_imm, 0, 1)
    E(pop_list, [4], pc=True)
    a.label("scd_no")
    E(movs_imm, 0, 0)
    E(pop_list, [4], pc=True)

    a.label("c_s2_is_mod")                    # r0 = mgr -> r0 = 1 iff Shift, Clear, or Duplicate held
    E(push_list, [4], lr=True)                # 8B aligned
    E(mov_reg, 4, 0)
    E(bl, "get_shift")
    E(cmp_imm, 0, 0)
    E(b_cond, "smd_yes", "ne")
    E(mov_reg, 0, 4)
    E(bl, "c_s2_is_clr_dup")
    E(pop_list, [4], pc=True)
    a.label("smd_yes")
    E(movs_imm, 0, 1)
    E(pop_list, [4], pc=True)

    a.label("c_s2_pat")                       # -> r0 = active Synth 2 pattern base (or 0); clobbers r1-r3
    E(push_list, [4], lr=True)                # 8B aligned
    imm32(0, ENGINE_OBJ + 0x34)
    E(ldr_imm, 0, 0, 0)
    E(cmp_imm, 0, 0)
    E(b_cond, "spt_no", "eq")
    E(movs_imm, 1, 0)
    E(bl, PARAM_GET)
    E(cmp_imm, 0, 0)
    E(b_cond, "spt_no", "eq")
    E(ldrb_imm, 4, 0, 0)
    E(movs_imm, 1, 7)
    E(ands_reg, 4, 1)                         # r4 = active Synth 2 pattern 0..7
    imm32(0, REC_GATE_OBJ + 0x10)
    E(ldr_imm, 0, 0, 0)
    E(cmp_imm, 0, 0)
    E(b_cond, "spt_no", "eq")
    E(ldr_imm, 0, 0, 0x48)
    E(cmp_imm, 0, 0)
    E(b_cond, "spt_no", "eq")
    E(movw, 1, 0xCA8)
    E(muls, 1, 4)
    E(adds_reg, 0, 0, 1)
    E(pop_list, [4], pc=True)
    a.label("spt_no")
    E(movs_imm, 0, 0)
    E(pop_list, [4], pc=True)

    a.label("c_s2_page")                      # -> r0 = 0 (steps 1-16) or 16 (steps 17-32)
    E(push_list, [4], lr=True)                # 8B aligned
    imm32(0, STEPOBJ_S2 + 0xC4)
    E(ldr_imm, 0, 0, 0)
    E(cmp_imm, 0, 0)
    E(b_cond, "spg_0", "eq")
    E(movs_imm, 1, 0)
    E(bl, PARAM_GET)
    E(cmp_imm, 0, 0)
    E(b_cond, "spg_0", "eq")
    E(ldrb_imm, 0, 0, 0)
    E(cmp_imm, 0, 0)
    E(b_cond, "spg_0", "eq")
    E(movs_imm, 0, 16)
    E(pop_list, [4], pc=True)
    a.label("spg_0")
    E(movs_imm, 0, 0)
    E(pop_list, [4], pc=True)

    a.label("c_s2_is_rec")                    # -> r0 = 1 iff Playing AND Recording
    E(push_list, [4], lr=True)                # 8B aligned
    imm32(0, PLAY_STORE)
    E(movs_imm, 1, 0)
    E(bl, PARAM_GET)
    E(cmp_imm, 0, 0)
    E(b_cond, "src_0", "eq")
    E(ldrb_imm, 0, 0, 0)
    E(movs_imm, 1, 1)
    E(tst_reg, 0, 1)
    E(b_cond, "src_0", "eq")
    imm32(0, PLAY_STORE)
    E(movs_imm, 1, 1)
    E(bl, PARAM_GET)
    E(cmp_imm, 0, 0)
    E(b_cond, "src_0", "eq")
    E(ldrb_imm, 0, 0, 0)
    E(movs_imm, 1, 1)
    E(ands_reg, 0, 1)
    E(pop_list, [4], pc=True)
    a.label("src_0")
    E(movs_imm, 0, 0)
    E(pop_list, [4], pc=True)

    a.label("c_s2_step_has")                  # r0 = step_rec, r1 = note -> r0 = unit 0..5 or 0xFF
    E(push_list, [4, 5], lr=False)
    E(ldrb_imm, 2, 0, 0)                      # r2 = 6-unit bitmask
    E(movs_imm, 3, 0)                         # r3 = unit idx 0..5
    a.label("ssh_loop")
    E(movs_imm, 4, 1)
    E(lsls_reg, 4, 3)
    E(tst_reg, 2, 4)
    E(b_cond, "ssh_next", "eq")
    E(lsls_imm, 4, 3, 2)
    E(adds_imm8, 4, 4)
    E(ldrb_reg, 5, 0, 4)
    E(cmp_reg, 5, 1)
    E(b_cond, "ssh_hit", "eq")
    a.label("ssh_next")
    E(adds_imm8, 3, 1)
    E(cmp_imm, 3, 6)
    E(b_cond, "ssh_loop", "lo")
    E(movs_imm, 0, 0xFF)
    E(pop_list, [4, 5], pc=False)
    E(bx_lr)
    a.label("ssh_hit")
    E(mov_reg, 0, 3)
    E(pop_list, [4, 5], pc=False)
    E(bx_lr)

    a.label("c_s2_step_mask")                 # r0 = step_rec, r1 = note -> r0 = mask6 (0..63), r1 = unit (0..5|0xFF)
    E(push_list, [4], lr=True)                # 8B aligned
    E(mov_reg, 4, 0)
    E(bl, "c_s2_step_has")
    E(mov_reg, 1, 0)
    E(cmp_imm, 0, 0xFF)
    E(b_cond, "ssm_none", "eq")
    E(lsls_imm, 2, 0, 2)
    E(adds_imm8, 2, 6)                        # offset = 4 + 4*u + 2 = 6 + 4*u (unit.micro)
    E(ldrb_reg, 2, 4, 2)
    E(movs_imm, 3, 0x80)
    E(tst_reg, 2, 3)
    E(b_cond, "ssm_rat", "ne")
    E(cmp_imm, 2, 6)
    E(b_cond, "ssm_none", "hs")
    E(movs_imm, 0, 1)
    E(lsls_reg, 0, 2)
    E(pop_list, [4], pc=True)
    a.label("ssm_rat")
    E(movs_imm, 3, 0x3F)
    E(ands_reg, 2, 3)
    E(mov_reg, 0, 2)
    E(pop_list, [4], pc=True)
    a.label("ssm_none")
    E(movs_imm, 0, 0)
    E(pop_list, [4], pc=True)

    a.label("c_s2_set_mask")                  # r0 = step_rec, r1 = note, r2 = mask6 -> r0 = 1 if modified else 0
    E(push_list, [3, 4, 5, 6, 7], lr=True)    # 24B (8B aligned)
    E(mov_reg, 4, 0)
    E(mov_reg, 5, 1)
    E(movs_imm, 3, 0x3F)
    E(ands_reg, 2, 3)
    E(mov_reg, 6, 2)                          # r6 = mask6 & 0x3F
    E(bl, "c_s2_step_has")                    # r0 = unit 0..5 or 0xFF
    E(cmp_imm, 6, 0)
    E(b_cond, "csm_write", "ne")
    E(cmp_imm, 0, 0xFF)
    E(b_cond, "csm_noop", "eq")
    E(ldrb_imm, 2, 4, 0)
    E(movs_imm, 3, 1)
    E(lsls_reg, 3, 0)
    E(bics_reg, 2, 3)
    E(strb_imm, 2, 4, 0)
    E(lsls_imm, 0, 0, 2)
    E(adds_imm8, 0, 4)
    E(adds_reg, 2, 4, 0)
    E(movs_imm, 3, 0)
    E(strb_imm, 3, 2, 0)
    E(strb_imm, 3, 2, 1)
    E(strb_imm, 3, 2, 2)
    E(strb_imm, 3, 2, 3)
    a.label("csm_mod")
    E(movs_imm, 0, 1)
    E(pop_list, [3, 4, 5, 6, 7], pc=True)
    a.label("csm_noop")
    E(movs_imm, 0, 0)
    E(pop_list, [3, 4, 5, 6, 7], pc=True)

    a.label("csm_write")
    E(movs_imm, 7, 0)                         # is_new = 0
    E(cmp_imm, 0, 0xFF)
    E(b_cond, "csm_have_u", "ne")
    E(ldrb_imm, 2, 4, 0)
    E(movs_imm, 0, 0)
    a.label("csm_find_u")
    E(movs_imm, 3, 1)
    E(lsls_reg, 3, 0)
    E(tst_reg, 2, 3)
    E(b_cond, "csm_alloc_u", "eq")
    E(adds_imm8, 0, 1)
    E(cmp_imm, 0, 6)
    E(b_cond, "csm_find_u", "lo")
    E(b, "csm_noop")
    a.label("csm_alloc_u")
    E(orrs_reg, 2, 3)
    E(strb_imm, 2, 4, 0)
    E(movs_imm, 7, 1)                         # is_new = 1
    a.label("csm_have_u")
    E(lsls_imm, 0, 0, 2)
    E(adds_imm8, 0, 4)
    E(adds_reg, 2, 4, 0)                      # r2 = &unit
    E(strb_imm, 5, 2, 0)                      # unit.note
    E(cmp_imm, 7, 0)
    E(b_cond, "csm_vel_ok", "eq")
    E(movs_imm, 3, 100)
    E(strb_imm, 3, 2, 3)                      # default velocity = 100 on newly created step
    a.label("csm_vel_ok")
    E(mov_reg, 0, 6)
    E(subs_imm8, 0, 1)
    E(tst_reg, 6, 0)                          # (mask6 & (mask6 - 1)) == 0 -> single hit
    E(b_cond, "csm_multi", "ne")
    E(movs_imm, 0, 0)
    a.label("csm_bit")
    E(movs_imm, 3, 1)
    E(lsls_reg, 3, 0)
    E(tst_reg, 6, 3)
    E(b_cond, "csm_bit_ok", "ne")
    E(adds_imm8, 0, 1)
    E(cmp_imm, 0, 6)
    E(b_cond, "csm_bit", "lo")
    a.label("csm_bit_ok")
    E(strb_imm, 0, 2, 2)                      # single-hit stock micro (0..5)
    E(movs_imm, 3, 6)
    E(strb_imm, 3, 2, 1)                      # gate = 6
    E(b, "csm_mod")
    a.label("csm_multi")
    E(movs_imm, 3, 1)
    E(strb_imm, 3, 2, 1)                      # ratchet gate = 1
    E(movs_imm, 3, 0x80)
    E(orrs_reg, 3, 6)
    E(strb_imm, 3, 2, 2)                      # micro = 0x80 | mask6
    E(b, "csm_mod")

    a.label("c_s2_rstep_ptr")                 # r0 = RAM_STATE -> r0 = step_rec (or 0), r1 = sel_note (48 + O_S2_VOICE)
    E(push_list, [4], lr=True)                # 8B aligned
    E(mov_reg, 4, 0)
    E(bl, "c_s2_pat")
    E(cmp_imm, 0, 0)
    E(b_cond, "rs_zero", "eq")
    E(ldrb_imm, 1, 4, O_S2_RSTEP)
    E(movs_imm, 2, 28)
    E(muls, 1, 2)
    E(adds_reg, 0, 0, 1)
    E(ldrb_imm, 1, 4, O_S2_VOICE)
    E(adds_imm8, 1, S2_PAT_BASE)
    a.label("rs_zero")
    E(pop_list, [4], pc=True)

    # Synth sequencer microstep hook (replaces 0x08040D90): preserves LR (live probability roll!)
    a.label("c_s2_micro_chk")
    E(ldrb_imm, 7, 4, 6)                      # r7 = [r4, #6] (unit.micro)
    E(movs_imm, 0, 0x80)
    E(tst_reg, 7, 0)
    E(b_cond, "smc_rat", "ne")
    E(cmp_reg, 7, 3)                          # stock single-hit: micro == r3
    E(b_cond, "smc_hit", "eq")
    E(b_w, SEQ_MICRO_CONT)
    a.label("smc_rat")
    E(movs_imm, 0, 1)
    E(lsls_reg, 0, 3)                         # r0 = 1 << r3 (microstep 0..5)
    E(tst_reg, 7, 0)
    E(b_cond, "smc_hit", "ne")
    E(b_w, SEQ_MICRO_CONT)
    a.label("smc_hit")
    E(orrs_reg, 1, 2)
    E(b_w, SEQ_MICRO_CONT)

    # Pad Press Hook (replaces PAD_ENTRY 0x08033282: push {r4,r5,r6,lr}; mov r6, r0)
    # Entry: r0 = mgr, r1 = pad (0..31), r2 = velocity
    a.label("c_pad")
    E(cmp_imm, 1, 31)
    E(b_cond, "pad_chk", "ls")
    a.label("pad_stock")
    E(push_list, [4, 5, 6], lr=True)
    E(mov_reg, 6, 0)
    E(b_w, PAD_CONT)

    a.label("pad_chk")
    E(raw, pushw([0, 1, 2, 3, 4, 5, 6, 7], lr=True)) # Preserve caller r3 across view checks
    E(sub_sp_imm, 4)                         # 40B total, keep AAPCS alignment for helper calls
    E(mov_reg, 4, 0)                          # r4 = mgr
    E(mov_reg, 5, 1)                          # r5 = pad (0..31)
    E(mov_reg, 6, 2)                          # r6 = velocity
    E(bl, "ensure_init")
    E(mov_reg, 7, 0)                          # r7 = RAM_STATE
    E(mov_reg, 0, 4)
    E(bl, "c_s2_is_noteview")
    E(cmp_imm, 0, 0)
    E(b_cond, "pad_chk_rat", "eq")
    E(mov_reg, 0, 4)
    E(bl, "c_s2_is_mod")
    E(cmp_imm, 0, 0)
    E(b_cond, "pad_nv_sw", "eq")
    E(b, "pad_pass")

    a.label("pad_nv_sw")
    E(movs_imm, 0, 1)
    E(lsls_reg, 0, 5)
    E(ldr_imm, 1, 7, O_S2_SWAL)
    E(orrs_reg, 1, 0)
    E(str_imm, 1, 7, O_S2_SWAL)

    E(cmp_imm, 5, 16)
    E(b_cond, "pad_top_go", "lo")

    # Bottom pads 16..31: select drum 0..15, audition DE_NOTE(36+d), live-rec REC_ON(48+d)
    E(mov_reg, 0, 5)
    E(subs_imm8, 0, 16)
    E(strb_imm, 0, 7, O_S2_VOICE)
    E(adds_imm8, 0, S2_MIDI_BASE)
    E(mov_reg, 5, 0)                          # r5 = 36 + drum
    E(cmp_imm, 6, 0)
    E(it, "eq")
    E(movs_imm, 6, 100)
    E(movs_imm, 0, 1)
    E(mov_reg, 1, 5)
    E(mov_reg, 2, 6)
    E(bl, DE_NOTE)
    E(bl, "c_s2_is_rec")
    E(cmp_imm, 0, 0)
    E(b_cond, "pad_ret_tramp0", "eq")
    imm32(0, REC_GATE_OBJ)
    E(mov_reg, 1, 5)
    E(adds_imm8, 1, S2_PAT_BASE - S2_MIDI_BASE)  # r1 = 48 + drum
    E(mov_reg, 2, 6)
    E(movs_imm, 3, 1)
    E(bl, REC_ON)
    a.label("pad_ret_tramp0")
    E(b, "pad_ret")
    a.label("pad_top_go")
    E(b, "pad_top")

    # Synth 2 Ratchet View (Gate 12 / Micro 17): steps 0..15, microsteps 16..21, presets 24..27
    a.label("pad_chk_rat")
    E(mov_reg, 0, 4)
    E(bl, "c_s2_is_ratchetview")
    E(cmp_imm, 0, 0)
    E(b_cond, "pad_pass" if stock_s1 else "pad_chk_s1", "eq")
    E(mov_reg, 0, 4)
    E(bl, "c_s2_is_mod")
    E(cmp_imm, 0, 0)
    E(b_cond, "pad_rat_sw", "eq")
    E(b, "pad_pass")

    a.label("pad_rat_sw")
    E(movs_imm, 0, 1)
    E(lsls_reg, 0, 5)
    E(ldr_imm, 1, 7, O_S2_RSWAL)
    E(orrs_reg, 1, 0)
    E(str_imm, 1, 7, O_S2_RSWAL)

    E(cmp_imm, 5, 16)
    E(b_cond, "pad_rat_step", "lo")
    E(cmp_imm, 5, 22)
    E(b_cond, "pad_rat_micro", "lo")
    E(cmp_imm, 5, 24)
    E(b_cond, "pad_ret_tramp1", "lo")
    E(cmp_imm, 5, 28)
    E(b_cond, "pad_rat_pre", "lo")
    a.label("pad_ret_tramp1")
    E(b, "pad_ret")

    a.label("pad_rat_step")
    E(bl, "c_s2_page")
    E(adds_reg, 0, 0, 5)
    E(strb_imm, 0, 7, O_S2_RSTEP)
    E(b, "pad_ret")

    a.label("pad_rat_micro")
    E(subs_imm8, 5, 16)
    E(mov_reg, 0, 7)
    E(bl, "c_s2_rstep_ptr")
    E(cmp_imm, 0, 0)
    E(b_cond, "pad_ret_tramp1", "eq")
    E(mov_reg, 4, 0)
    E(mov_reg, 6, 1)
    E(bl, "c_s2_step_mask")
    E(movs_imm, 2, 1)
    E(lsls_reg, 2, 5)
    E(eors_reg, 0, 2)
    E(mov_reg, 2, 0)
    E(mov_reg, 0, 4)
    E(mov_reg, 1, 6)
    E(bl, "c_s2_set_mask")
    E(cmp_imm, 0, 0)
    E(b_cond, "pad_ret_tramp2", "eq")
    E(b, "pad_top_commit")

    a.label("pad_rat_pre")
    E(subs_imm8, 5, 24)
    E(mov_reg, 0, 7)
    E(bl, "c_s2_rstep_ptr")
    E(cmp_imm, 0, 0)
    E(b_cond, "pad_ret_tramp2", "eq")
    E(movw, 2, 0x0901)
    E(movt, 2, 0x3F15)
    E(lsls_imm, 3, 5, 3)
    E(lsrs_reg, 2, 3)
    E(movs_imm, 3, 0x3F)
    E(ands_reg, 2, 3)
    E(bl, "c_s2_set_mask")
    E(cmp_imm, 0, 0)
    E(b_cond, "pad_ret_tramp2", "eq")
    E(b, "pad_top_commit")
    a.label("pad_ret_tramp2")
    E(b, "pad_ret")

    # Synth 1 Note View left-2 pads: Pad 16 = Octave UP, Pad 24 = Octave DOWN
    # Stock does not handle these as musical octave in S1 Note View, so
    # intercept and call stock cont_oct_up/dn directly. Pass if Shift/Clear/Dup.
    a.label("pad_chk_s1")
    E(mov_reg, 0, 4)
    E(bl, "c_s1_is_noteview")
    E(cmp_imm, 0, 0)
    E(b_cond, "pad_pass", "eq")
    E(cmp_imm, 5, 16)
    E(b_cond, "pad_s1_mod", "eq")
    E(cmp_imm, 5, 24)
    E(b_cond, "pad_pass", "ne")
    a.label("pad_s1_mod")
    E(mov_reg, 0, 4)
    E(bl, "c_s2_is_mod")
    E(cmp_imm, 0, 0)
    E(b_cond, "pad_pass", "ne")
    E(movs_imm, 0, 1)
    E(cmp_imm, 5, 24)
    E(it, "eq")
    E(movs_imm, 0, 2)
    E(ldrb_imm, 1, 7, O_S1_OCT_SWAL)
    E(orrs_reg, 1, 0)
    E(strb_imm, 1, 7, O_S1_OCT_SWAL)
    imm32(0, CONT_OBJ)
    E(cmp_imm, 5, 24)
    E(b_cond, "pad_s1_dn", "eq")
    E(bl, CONT_OCT_UP)
    E(movs_imm, 1, 0)                         # v5.2.116 echo delta: UP moves toward 0
    E(b, "pad_s1_oct")
    a.label("pad_s1_dn")
    E(bl, CONT_OCT_DN)
    E(movs_imm, 1, 1)                         # DOWN moves toward 4
    # r7 = RAM_STATE here (set at pad_chk entry; every bl on this path -
    # c_s1_is_noteview, c_s2_is_mod, the stock CONT_OCT_* - preserves it),
    # so no imm32 reload is needed. Keeps the 4 KB hook window under budget.
    a.label("pad_s1_oct")
    E(ldrb_imm, 2, 7, O_S1_OCT_POS)           # r2 = current octave echo (0..4)
    E(cmp_imm, 1, 0)
    E(b_cond, "pad_s1_up_ok", "eq")           # UP: delta 0 -> echo -= 1
    E(adds_imm8, 2, 1)                        # DOWN: echo += 1
    E(cmp_imm, 2, 4)
    E(b_cond, "pad_s1_oct_st", "lo")          # <= 4 is fine
    E(movs_imm, 2, 4)                         # clamp at 4
    E(b, "pad_s1_oct_st")
    a.label("pad_s1_up_ok")
    E(subs_imm8, 2, 1)                        # UP: echo -= 1
    E(b_cond, "pad_s1_oct_st", "pl")          # >= 0 is fine
    E(movs_imm, 2, 0)                         # clamp at 0
    a.label("pad_s1_oct_st")
    E(strb_imm, 2, 7, O_S1_OCT_POS)           # keep the LED fallback byte in sync
    E(b, "pad_ret")

    a.label("pad_pass")
    E(add_sp_imm, 4)
    E(raw, popw([0, 1, 2, 3, 4, 5, 6, 7], lr=True))
    E(b, "pad_stock")

    # Top step pads 0..15: toggle selected drum note (S2_PAT_BASE + O_S2_VOICE) in page + pad
    a.label("pad_top")
    E(bl, "c_s2_pat")
    E(cmp_imm, 0, 0)
    E(b_cond, "pad_ret", "eq")
    E(mov_reg, 6, 0)
    E(bl, "c_s2_page")
    E(adds_reg, 0, 0, 5)
    E(movs_imm, 1, 28)
    E(muls, 0, 1)
    E(adds_reg, 4, 6, 0)                      # r4 = step_rec
    E(ldrb_imm, 6, 7, O_S2_VOICE)
    E(adds_imm8, 6, S2_PAT_BASE)              # r6 = 48 + drum
    E(mov_reg, 0, 4)
    E(mov_reg, 1, 6)
    E(bl, "c_s2_step_has")
    E(movs_imm, 2, 0)
    E(cmp_imm, 0, 0xFF)
    E(it, "eq")
    E(movs_imm, 2, 1)
    E(mov_reg, 0, 4)
    E(mov_reg, 1, 6)
    E(bl, "c_s2_set_mask")
    E(cmp_imm, 0, 0)
    E(b_cond, "pad_ret", "eq")

    a.label("pad_top_commit")
    imm32(0, EDITOR_S2 + 0x18)
    E(ldr_imm, 4, 0, 0)
    E(cmp_imm, 4, 0)
    E(b_cond, "pad_ret", "eq")
    E(mov_reg, 0, 4)
    E(bl, STORE_W)
    E(mov_reg, 0, 4)
    E(bl, COMMIT)

    a.label("pad_ret")
    E(add_sp_imm, 4)
    E(raw, popw([0, 1, 2, 3, 4, 5, 6, 7], pc=True))

    # Pad Release Hook (replaces PADUP_ENTRY 0x080332FE: push {r3,r4,r5,lr}; mov r4, r0)
    a.label("c_padup")
    E(cmp_imm, 1, 31)
    E(b_cond, "padup_chk", "ls")
    a.label("padup_stock")
    E(push_list, [3, 4, 5], lr=True)
    E(mov_reg, 4, 0)
    E(b_w, PADUP_CONT)

    a.label("padup_chk")
    E(raw, pushw([0, 1, 2, 3, 4, 5, 6, 7], lr=True)) # Preserve caller r3 across view checks
    E(sub_sp_imm, 4)                         # 40B total, keep AAPCS alignment for helper calls
    E(mov_reg, 5, 1)                          # r5 = pad
    imm32(7, RAM_STATE)
    E(ldr_imm, 0, 7, O_MAGIC)
    imm32(1, MAGIC)
    E(cmp_reg, 0, 1)
    E(b_cond, "padup_pass", "ne")

    if not stock_s1:
        # Synth 1 Note View left-2 octave pads release: clear [CONT_OBJ+0x18D]/note_view bit & swallow without DE_NOTE
        E(cmp_imm, 5, 16)
        E(b_cond, "padup_s1_16", "eq")
        E(cmp_imm, 5, 24)
        E(b_cond, "padup_s2_chk", "ne")
        E(ldrb_imm, 1, 7, O_S1_OCT_SWAL)
        E(movs_imm, 0, 2)
        E(tst_reg, 1, 0)
        E(b_cond, "padup_s2_chk", "eq")
        E(bics_reg, 1, 0)
        E(strb_imm, 1, 7, O_S1_OCT_SWAL)
        imm32(0, CONT_OBJ)
        E(bl, CONT_OCT_DN_REL)
        E(b, "padup_ret")

        a.label("padup_s1_16")
        E(ldrb_imm, 1, 7, O_S1_OCT_SWAL)
        E(movs_imm, 0, 1)
        E(tst_reg, 1, 0)
        E(b_cond, "padup_s2_chk", "eq")
        E(bics_reg, 1, 0)
        E(strb_imm, 1, 7, O_S1_OCT_SWAL)
        imm32(0, CONT_OBJ)
        E(bl, CONT_OCT_UP_REL)
        E(b, "padup_ret")

    a.label("padup_s2_chk")
    E(movs_imm, 0, 1)
    E(lsls_reg, 0, 5)
    E(ldr_imm, 1, 7, O_S2_RSWAL)
    E(tst_reg, 1, 0)
    E(b_cond, "padup_s2_note", "eq")
    E(bics_reg, 1, 0)
    E(str_imm, 1, 7, O_S2_RSWAL)
    E(b, "padup_ret")

    a.label("padup_s2_note")
    E(ldr_imm, 1, 7, O_S2_SWAL)
    E(tst_reg, 1, 0)
    E(b_cond, "padup_pass", "eq")
    E(bics_reg, 1, 0)
    E(str_imm, 1, 7, O_S2_SWAL)
    E(cmp_imm, 5, 16)
    E(b_cond, "padup_ret", "lo")
    E(adds_imm8, 5, S2_MIDI_BASE - 16)       # r5 = 36 + (pad - 16)
    E(movs_imm, 0, 1)
    E(mov_reg, 1, 5)
    E(movs_imm, 2, 0)
    E(bl, DE_NOTE)
    E(bl, "c_s2_is_rec")
    E(cmp_imm, 0, 0)
    E(b_cond, "padup_ret", "eq")
    imm32(0, REC_GATE_OBJ)
    E(mov_reg, 1, 5)
    E(adds_imm8, 1, S2_PAT_BASE - S2_MIDI_BASE)  # r1 = 48 + (pad - 16)
    E(movs_imm, 2, 1)
    E(bl, REC_OFF)
    a.label("padup_ret")
    E(add_sp_imm, 4)
    E(raw, popw([0, 1, 2, 3, 4, 5, 6, 7], pc=True))
    a.label("padup_pass")
    E(add_sp_imm, 4)
    E(raw, popw([0, 1, 2, 3, 4, 5, 6, 7], lr=True))
    E(b, "padup_stock")

    # ------------------------------------------------------------------
    # Incoming MIDI CC hook at 0x08051834 (r4 = receiver D, r5 = msg[3])
    # Displaces: ldrb r0, [r4, #0x14] ; lsls r1, r0, #0x1e (207d 8107)
    # ------------------------------------------------------------------
    a.label("c_midi_cc")
    E(ldrb_imm, 0, 4, 0x14)
    E(lsls_imm, 1, 0, 26)
    E(b_cond, "mcc_stock", "mi")
    imm32(1, MIDI_IN_FLAG)
    E(ldr_imm, 1, 1, 0)
    E(lsls_imm, 1, 1, 29)
    E(b_cond, "mcc_stock", "mi")
    E(ldrb_imm, 1, 5, 0)
    E(lsrs_imm, 2, 1, 4)
    if not stock_s1:
        E(cmp_imm, 2, 0x0E)
        E(b_cond, "mcc_chk_pb", "eq")
    E(cmp_imm, 2, 0x0B)
    E(b_cond, "mcc_stock", "ne")
    E(lsls_imm, 2, 0, 30)
    E(b_cond, "mcc_stock", "pl")
    E(movs_imm, 2, 0x0F)
    E(ands_reg, 1, 2)
    if not stock_s1:
        E(ldrb_imm, 2, 4, 9)
        E(cmp_reg, 1, 2)
        E(b_cond, "mcc_go", "eq")
    E(ldrb_imm, 2, 4, 10)
    E(cmp_reg, 1, 2)
    E(b_cond, "mcc_stock", "ne")
    E(b, "mcc_go")

    a.label("mcc_chk_pb")
    E(lsls_imm, 2, 0, 31)
    E(b_cond, "mcc_stock", "pl")
    E(movs_imm, 2, 0x0F)
    E(ands_reg, 1, 2)
    E(ldrb_imm, 2, 4, 9)
    E(cmp_reg, 1, 2)
    E(b_cond, "mcc_stock", "ne")
    E(raw, pushw([3, 4, 5, 6, 7], lr=True))
    E(bl, "ensure_init")
    E(movs_imm, 1, 128)
    E(ldrb_imm, 2, 5, 1)
    E(movs_imm, 3, 0x7F)
    E(ands_reg, 2, 3)
    E(ldrb_imm, 0, 5, 2)
    E(ands_reg, 3, 0)
    E(movs_imm, 0, 0)
    E(bl, DE_MIDI_CC)
    E(raw, popw([3, 4, 5, 6, 7], lr=True))
    E(b_w, MIDI_CC_DONE)

    a.label("mcc_go")
    E(raw, pushw([3, 4, 5, 6, 7], lr=True))
    E(bl, "ensure_init")
    E(mov_reg, 6, 0)
    E(movs_imm, 7, 0)

    if not stock_s1:
        E(ldrb_imm, 0, 5, 0)
        E(movs_imm, 1, 0x0F)
        E(ands_reg, 0, 1)
        E(ldrb_imm, 1, 4, 9)
        E(cmp_reg, 0, 1)
        E(b_cond, "mcc_s2", "ne")
        E(movs_imm, 0, 0)
        E(ldrb_imm, 1, 5, 1)
        E(movs_imm, 2, 0x7F)
        E(ands_reg, 1, 2)
        E(ldrb_imm, 3, 5, 2)
        E(ands_reg, 2, 3)
        E(ldrb_imm, 3, 6, O_S1_PAGE)
        E(bl, DE_MIDI_CC)
        E(orrs_reg, 7, 0)

    a.label("mcc_s2")
    E(ldrb_imm, 0, 5, 0)
    E(movs_imm, 1, 0x0F)
    E(ands_reg, 0, 1)
    E(ldrb_imm, 1, 4, 10)
    E(cmp_reg, 0, 1)
    E(b_cond, "mcc_chk", "ne")
    E(ldrb_imm, 3, 6, O_S2_PAGE)
    E(lsls_imm, 3, 3, 8)
    E(ldrb_imm, 0, 6, O_S2_VOICE)
    E(movs_imm, 1, 0x0F)
    E(ands_reg, 0, 1)
    E(orrs_reg, 3, 0)
    E(ldrb_imm, 1, 5, 1)
    E(movs_imm, 2, 0x7F)
    E(ands_reg, 1, 2)
    E(ldrb_imm, 0, 5, 2)
    E(ands_reg, 2, 0)
    E(movs_imm, 0, 1)
    E(bl, DE_MIDI_CC)
    E(orrs_reg, 7, 0)

    a.label("mcc_chk")
    E(mov_reg, 0, 7)
    E(raw, popw([3, 4, 5, 6, 7], lr=True))
    E(cmp_imm, 0, 1)
    E(b_cond, "mcc_stock", "ne")
    E(b_w, MIDI_CC_DONE)

    a.label("mcc_stock")
    E(ldrb_imm, 0, 4, 0x14)
    E(lsls_imm, 1, 0, 0x1E)
    E(b_w, MIDI_CC_CONT)

    # ------------------------------------------------------------------
    # Circuit Hacks 4-Mode MIDI Thru (Thru -> Out 2 -> Merge -> Filter)
    # ------------------------------------------------------------------
    def settings(rd):
        imm32(rd, CTX_PTR)
        E(ldr_imm, rd, rd, 0)
        E(ldr_imm, rd, rd, 0)
        E(ldr_imm, rd, rd, 0x54)

    def port2(rd):
        imm32(rd, ROUTER_PTR)
        E(ldr_imm, rd, rd, 0)
        E(ldr_imm, rd, rd, 0x14)
        E(ldr_imm, rd, rd, 8)

    a.label("c_tmode")
    E(push_list, [3], lr=True)
    settings(0)
    E(movs_imm, 1, 2)
    E(bl, PARAM_GET)
    E(ldr_imm, 0, 0, 0)
    E(lsls_imm, 1, 0, 15)
    E(b_cond, "tm_0", "mi")
    E(cmp_imm, 0, 0)
    E(b_cond, "tm_f", "lt")
    E(lsls_imm, 1, 0, 1)
    E(b_cond, "tm_0", "pl")
    E(movs_imm, 0, 2)
    E(pop_list, [3], pc=True)
    a.label("tm_f")
    E(movs_imm, 0, 3)
    E(pop_list, [3], pc=True)
    a.label("tm_0")
    E(movs_imm, 0, 0)
    E(pop_list, [3], pc=True)

    a.label("c_thin")
    E(push_list, [0, 1, 2, 4, 5], lr=True)
    E(cmp_imm, 1, 1)                         # DIN_IN = port 1
    E(b_cond, "ti_go", "ne")
    E(mov_reg, 4, 2)
    E(bl, "c_tmode")
    E(cmp_imm, 0, 2)
    E(b_cond, "ti_go", "lo")
    E(cmp_imm, 0, 3)
    E(b_cond, "ti_fw", "ne")
    E(ldrb_imm, 0, 4, 0)
    E(cmp_imm, 0, 0x80)
    E(b_cond, "ti_fw", "lo")
    E(cmp_imm, 0, 0xF0)
    E(b_cond, "ti_fw", "hs")
    E(movs_imm, 1, 0x0F)
    E(ands_reg, 0, 1)
    imm32(5, CTX_PTR)
    E(ldr_imm, 5, 5, 0)
    E(ldr_imm, 5, 5, 0)
    E(ldr_imm, 5, 5, 0x18)
    E(ldr_imm, 5, 5, 8)
    E(cmp_imm, 0, 15)
    E(b_cond, "ti_l", "ne")
    E(ldrb_imm, 1, 5, 0x14)
    E(lsls_imm, 1, 1, 27)
    E(b_cond, "ti_fw", "mi")
    a.label("ti_l")
    E(movs_imm, 2, 4)
    a.label("ti_lp")
    E(ldrb_reg, 1, 5, 2)
    E(cmp_reg, 1, 0)
    E(b_cond, "ti_go", "eq")
    E(adds_imm8, 2, 1)
    E(cmp_imm, 2, 14)
    E(b_cond, "ti_lp", "lo")
    a.label("ti_fw")
    port2(0)
    E(mov_reg, 1, 4)
    E(bl, PORT_SEND)
    a.label("ti_go")
    E(raw, popw([0, 1, 2, 4, 5], lr=True))
    E(b_w, POST)

    a.label("c_thtx")
    E(push_list, [0, 1, 4], lr=True)
    port2(4)
    E(cmp_reg, 0, 4)
    E(b_cond, "tx_go", "ne")
    E(bl, "c_tmode")
    E(cmp_imm, 0, 3)
    E(b_cond, "tx_go", "ne")
    E(raw, popw([0, 1, 4], lr=True))
    E(movs_imm, 0, 1)
    E(bx_lr)
    a.label("tx_go")
    E(raw, popw([0, 1, 4], lr=True))
    E(b_w, PORT_SEND)

    a.label("c_thbtn")
    E(push_list, [4, 5, 6], lr=True)
    E(mov_reg, 4, 0)
    E(ldr_imm, 0, 4, 0x0C)
    E(movs_imm, 1, 2)
    E(bl, PARAM_GET)
    E(ldr_imm, 6, 0, 0)
    E(ldr_imm, 0, 4, 0x0C)
    E(movs_imm, 1, 2)
    E(bl, PARAM_WPTR)
    E(mov_reg, 5, 0)
    E(ldr_imm, 1, 5, 0)
    E(movw, 2, THRU_B16 & 0xFFFF)
    E(movt, 2, (THRU_B16 | THRU_B30 | THRU_B31) >> 16)
    E(bics_reg, 1, 2)
    E(lsls_imm, 0, 6, 15)
    E(b_cond, "tb_w", "mi")
    E(movw, 2, 0)
    E(movt, 2, THRU_B16 >> 16)
    E(cmp_imm, 6, 0)
    E(b_cond, "tb_o", "lt")
    E(movt, 2, THRU_B31 >> 16)
    E(lsls_imm, 0, 6, 1)
    E(b_cond, "tb_o", "mi")
    E(movt, 2, THRU_B30 >> 16)
    a.label("tb_o")
    E(orrs_reg, 1, 2)
    a.label("tb_w")
    E(str_imm, 1, 5, 0)
    E(pop_list, [4, 5, 6], pc=True)

    a.label("c_thled")
    E(movs_imm, 0, COL_THRU_FILTER)
    E(cmp_imm, 1, 0)
    E(b_cond, "tl_x", "lt")
    E(movs_imm, 0, COL_THRU_MERGE)
    E(lsls_imm, 2, 1, 1)
    E(b_cond, "tl_x", "mi")
    E(movw, 0, 0x34C)
    E(lsls_imm, 2, 1, 15)
    E(b_cond, "tl_p", "pl")
    E(movw, 0, 0x34E)
    a.label("tl_p")
    E(adds_reg, 0, 0, 5)
    E(ldrh_imm, 0, 0, 0)
    a.label("tl_x")
    E(ldr_imm, 1, 4, 4)
    E(bx_lr)

    a.label("c_m1")
    imm32(1, THRU_SAVE_MASK)
    E(ands_reg, 1, 2)
    E(bx_lr)

    a.label("c_m2")
    imm32(3, THRU_SAVE_MASK)
    E(ands_reg, 2, 3)
    E(bx_lr)

    # ------------------------------------------------------------------
    # 14. Synth 2 (LXR-02) 1:1 Sequencer Scale & Root Bypass Hooks
    #     Eliminates stock Note-On/Off QUANT (0x080408C6) & project root
    #     transpose on Synth 2 so all 16 drum pads play 1:1 in every scale/root.
    # ------------------------------------------------------------------
    a.label("c_s2_quant_on")                # 0x080325F4: if r6 == 1 -> bypass QUANT
    E(cmp_imm, 6, 1)
    E(b_cond, "sqo_byp", "eq")
    E(b_w, STOCK_QUANT)
    a.label("sqo_byp")
    E(mov_reg, 0, 5)
    E(bx_lr)

    a.label("c_s2_quant_off")               # 0x080326AC: if r5 == 1 -> bypass QUANT
    E(cmp_imm, 5, 1)
    E(b_cond, "sqf_byp", "eq")
    E(b_w, STOCK_QUANT)
    a.label("sqf_byp")
    E(mov_reg, 0, 6)
    E(bx_lr)

    a.label("c_s2_noroot_on")               # 0x08032358: if r7 == 16 -> r1 = 0
    E(cmp_imm, 7, 16)
    E(b_cond, "srn_zero", "eq")
    E(ldr_imm, 0, 6, 0x0C)
    E(ldrb_imm, 1, 0, 0)
    E(bx_lr)
    a.label("srn_zero")
    E(movs_imm, 1, 0)
    E(bx_lr)

    a.label("c_s2_noroot_off")              # 0x080324DA: if r6 == 16 -> r1 = 0
    E(cmp_imm, 6, 16)
    E(b_cond, "srf_zero", "eq")
    E(ldr_imm, 0, 5, 0x0C)
    E(ldrb_imm, 1, 0, 0)
    E(bx_lr)
    a.label("srf_zero")
    E(movs_imm, 1, 0)
    E(bx_lr)

    a.label("c_s2_noroot_mon")              # 0x0803240C: if r7 == 21 -> r0 = 0
    E(cmp_imm, 7, 21)
    E(b_cond, "srm_zero", "eq")
    E(ldr_imm, 1, 6, 0x0C)
    E(ldrb_imm, 0, 1, 0)
    E(bx_lr)
    a.label("srm_zero")
    E(movs_imm, 0, 0)
    E(bx_lr)

    a.label("c_s2_noroot_moff")             # 0x08032560: if r6 == 21 -> r0 = 0
    E(cmp_imm, 6, 21)
    E(b_cond, "smf_zero", "eq")
    E(ldr_imm, 1, 5, 0x0C)
    E(ldrb_imm, 0, 1, 0)
    E(bx_lr)
    a.label("smf_zero")
    E(movs_imm, 0, 0)
    E(bx_lr)

    # r2 = ext_src (0..9) -> r1 = EXT_SRC_COLORS[r2], clobbers r2 only
    a.label("get_ext_col")
    E(cmp_imm, 2, 10)
    E(it, "hs")
    E(movs_imm, 2, 0)
    E(raw, h(0x4679))                        # mov r1, pc -> +6 + 4 = +10
    E(adds_imm8, 1, 4)                       # r1 -> ext_src_col_tbl (+14)
    E(ldrb_reg, 1, 1, 2)
    E(bx_lr)
    a.label("ext_src_col_tbl")
    E(raw, bytes(EXT_SRC_COLORS))

    return a.assemble()


def arm_code_ext(base_addr: int, labels: dict[str, int], *, stock_s1: bool = False):
    """Assemble auxiliary hooks (Mixer-Mute/Preset/FX/Storage/Pack) after icache."""
    assert base_addr % 4 == 0
    a = Asm(base_addr)
    E = a.emit

    def imm32(reg: int, val: int):
        E(movw, reg, val & 0xFFFF)
        E(movt, reg, (val >> 16) & 0xFFFF)

    # Fixed 20-byte constant header at base_addr (4-byte aligned)
    t_ext_mask = base_addr
    t_zero_byte = base_addr + 10
    t_pfx_cols = base_addr + 12
    a.label("t_ext_mask")
    E(raw, bytes(EXT_SRC_TRK_MASK) + b"\x00\x00" + bytes(PFX_PAL_COLS) + b"\x00")

    # ------------------------------------------------------------------
    # c_pad_ext (PAD_ENTRY target): Shift+bottom-pad drum mute toggle.
    # Entry with the stock prologue skipped: r0 = mgr, r1 = pad, r2 = vel.
    # Pads 16..31 in Synth 2 Note View with live Shift held toggle drum
    # mute bit (pad-16) in RAM_STATE O_S2_MUTE and arm O_S2_MSWAL so the
    # release hook swallows that press's release (no stock, no DE_NOTE-off,
    # no REC_OFF — the mute press emitted no events). Everything else
    # restores the entry registers and falls through to base c_pad.
    # ------------------------------------------------------------------
    a.label("c_pad_ext")
    E(cmp_imm, 1, 31)
    E(b_cond, "cpx_p16", "ls")
    E(b_w, labels["pad_stock"])             # pad > 31: stock entry (base)
    a.label("cpx_p16")
    E(cmp_imm, 1, 16)
    E(b_cond, "cpx_bot", "hs")
    E(b_w, labels["c_pad"])                 # pads 0..15: base handler untouched
    a.label("cpx_bot")
    E(raw, pushw([0, 1, 2, 3], lr=True))    # 20B: [sp+4]=r0 .. [sp+16]=r3, [sp+20]=lr
    E(sub_sp_imm, 4)                        # 24B total, 8-byte aligned for helper calls
    E(bl, labels["ensure_init"])
    E(ldr_sp, 0, 4)                         # r0 = mgr
    E(bl, labels["c_s2_is_noteview"])
    E(cmp_imm, 0, 0)
    E(b_cond, "cpx_chk_drum", "eq")
    E(ldr_sp, 0, 4)                         # r0 = mgr
    E(bl, labels["get_shift"])
    E(cmp_imm, 0, 0)
    E(b_cond, "cpx_pass", "eq")
    # Shift held + bottom pad: toggle mute bit (pad-16), arm mute-swallow
    imm32(0, RAM_STATE)
    E(ldr_sp, 1, 8)                         # r1 = pad
    E(subs_imm8, 1, 16)                     # r1 = drum 0..15
    E(movs_imm, 2, 1)
    E(lsls_reg, 2, 1)                       # r2 = 1 << drum
    E(ldrh_imm, 3, 0, O_S2_MUTE)
    E(eors_reg, 3, 2)
    E(strh_imm, 3, 0, O_S2_MUTE)
    E(movs_imm, 2, 1)
    E(ldr_sp, 1, 8)                         # r1 = pad
    E(subs_imm8, 1, 16)                     # r1 = drum 0..16 (strh mask is uint16: 1<<pad overflows)
    E(lsls_reg, 2, 1)                       # r2 = 1 << drum (bit = pad-16, matches c_padup_ext)
    E(ldrh_imm, 3, 0, O_S2_MSWAL)
    E(orrs_reg, 3, 2)
    E(strh_imm, 3, 0, O_S2_MSWAL)
    E(add_sp_imm, 4)
    E(raw, popw([0, 1, 2, 3], pc=True))     # swallow: return with entry registers

    # Normal Drum 1..4 track view (S_CUR in {37,45,53,61}) + Clear held + bottom pad (16..31):
    # revert resampled sample slot back to original pack descriptor.
    a.label("cpx_chk_drum")
    imm32(0, CTRL_MGR)
    E(ldr_imm, 1, 0, 0x6C)
    E(cmp_imm, 1, 0)
    E(b_cond, "cpx_pass", "eq")
    E(ldr_imm, 2, 0, 0x2C)
    E(cmp_reg, 1, 2)
    E(b_cond, "cpx_pass", "ne")
    E(ldrb_w, 1, 0, 0x152)
    E(subs_imm8, 1, 37)
    E(cmp_imm, 1, 24)
    E(b_cond, "cpx_pass", "hi")
    E(movs_imm, 2, 7)
    E(tst_reg, 1, 2)
    E(b_cond, "cpx_pass", "ne")
    E(lsrs_imm, 1, 1, 3)                    # r1 = drum 0..3
    E(str_sp, 1, 0)                         # stash drum across PARAM_GET
    E(ldr_imm, 0, 0, 0x20)                  # Clear/Dup obj
    E(cmp_imm, 0, 0)
    E(b_cond, "cpx_pass", "eq")
    E(ldr_imm, 0, 0, 0x0C)
    E(cmp_imm, 0, 0)
    E(b_cond, "cpx_pass", "eq")
    E(movs_imm, 1, 0)
    E(bl, PARAM_GET)
    E(cmp_imm, 0, 0)
    E(b_cond, "cpx_pass", "eq")
    E(ldrb_imm, 0, 0, 0)
    E(lsls_imm, 1, 0, 31)                   # bit 0 = Clear
    E(b_cond, "cpx_pass", "pl")
    # Read drum sample page (0..3), NULL-guarded
    E(ldr_sp, 1, 0)                         # r1 = drum 0..3
    E(lsls_imm, 1, 1, 2)                    # r1 = 4 * drum
    imm32(0, CONT_OBJ + 0x134)              # &model[4 + 0]
    E(adds_reg, 0, 0, 1)
    E(ldr_imm, 0, 0, 0)
    E(movs_imm, 3, 0)                       # fallback page 0
    E(cmp_imm, 0, 0)
    E(b_cond, "cpx_dpg_ok", "eq")
    E(ldr_imm, 0, 0, 0x10)
    E(cmp_imm, 0, 0)
    E(b_cond, "cpx_dpg_ok", "eq")
    E(movs_imm, 1, 0)
    E(bl, PARAM_GET)
    E(cmp_imm, 0, 0)
    E(it, "ne")
    E(ldrb_imm, 3, 0, 0)
    E(movs_imm, 2, 3)
    E(ands_reg, 3, 2)                       # r3 = page 0..3
    a.label("cpx_dpg_ok")
    E(ldr_sp, 1, 8)                         # r1 = pad (16..31)
    E(mov_reg, 2, 1)
    E(subs_imm8, 2, 16)                     # r2 = pad - 16
    E(lsls_imm, 3, 3, 4)                    # r3 = page << 4
    E(orrs_reg, 3, 2)                       # r3 = slot (0..63)
    E(ldr_sp, 2, 0)                         # r2 = drum (0..3)
    E(lsls_imm, 2, 2, 6)                    # r2 = drum << 6
    E(orrs_reg, 3, 2)                       # r3 = (drum << 6) | slot
    E(movs_imm, 0, 2)                       # op = 2 (Clear+Pad revert)
    E(movs_imm, 2, 1)                       # clear_held = 1
    E(bl, DE_RSMP_EVENT)
    E(cmp_imm, 0, 0)
    E(b_cond, "cpx_pass", "eq")
    E(add_sp_imm, 4)
    E(raw, popw([0, 1, 2, 3], pc=True))     # swallowed!

    a.label("cpx_pass")
    E(add_sp_imm, 4)
    E(raw, popw([0, 1, 2, 3], lr=True))     # restore r0-r3 + caller LR (no return)
    E(b_w, labels["c_pad"])                 # base handler sees pristine entry state

    # ------------------------------------------------------------------
    # c_padup_ext (PADUP_ENTRY target): swallow releases of Shift+pad mute
    # presses (O_S2_MSWAL armed at press). Any other release falls through
    # to base c_padup with entry registers restored.
    # ------------------------------------------------------------------
    a.label("c_padup_ext")
    E(cmp_imm, 1, 31)
    E(b_cond, "cpux_p16", "ls")
    E(b_w, labels["padup_stock"])           # pad > 31: stock entry (base)
    a.label("cpux_p16")
    E(cmp_imm, 1, 16)
    E(b_cond, "cpux_chk", "hs")
    E(b_w, labels["c_padup"])               # pads 0..15: base handler untouched
    a.label("cpux_chk")
    E(raw, pushw([0, 1, 2, 3], lr=True))    # 20B
    E(sub_sp_imm, 4)                        # 24B, 8-byte aligned
    imm32(0, RAM_STATE)
    E(ldr_imm, 1, 0, O_MAGIC)
    imm32(2, MAGIC)
    E(cmp_reg, 1, 2)
    E(b_cond, "cpux_pass", "ne")            # cold RAM: base c_padup passes to stock
    E(ldr_sp, 1, 8)                         # r1 = pad
    E(subs_imm8, 1, 16)                     # r1 = drum 0..15
    E(movs_imm, 2, 1)
    E(lsls_reg, 2, 1)                       # r2 = 1 << drum
    E(ldrh_imm, 3, 0, O_S2_MSWAL)
    E(tst_reg, 3, 2)
    E(b_cond, "cpux_rsmp", "eq")            # not a mute press: check resampler swallow
    E(bics_reg, 3, 2)
    E(strh_imm, 3, 0, O_S2_MSWAL)           # clear mute-swallow
    E(add_sp_imm, 4)
    E(raw, popw([0, 1, 2, 3], pc=True))     # full swallow: no DE_NOTE-off / REC_OFF / stock
    a.label("cpux_rsmp")
    E(movs_imm, 0, 6)                       # op = 6 (PADUP Clear+Pad swallow check)
    E(ldr_sp, 1, 8)                         # a1 = pad
    E(movs_imm, 2, 0)
    E(movs_imm, 3, 0)
    E(bl, DE_RSMP_EVENT)
    E(cmp_imm, 0, 0)
    E(b_cond, "cpux_pass", "eq")
    E(add_sp_imm, 4)
    E(raw, popw([0, 1, 2, 3], pc=True))     # swallow Clear+Pad release
    a.label("cpux_pass")
    E(add_sp_imm, 4)
    E(raw, popw([0, 1, 2, 3], lr=True))
    E(b_w, labels["c_padup"])

    # ------------------------------------------------------------------
    # c_wsrc_muted(r0 = track 1..7) -> r0 = 1 if active Warps EXT SRC AND Mixer-muted
    # ------------------------------------------------------------------
    a.label("c_wsrc_muted")
    E(push_list, [4], lr=True)               # 8B aligned
    E(mov_reg, 4, 0)                         # r4 = track (1..7)
    imm32(0, RAM_STATE)
    E(ldr_imm, 1, 0, O_MAGIC)
    imm32(2, MAGIC)
    E(cmp_reg, 1, 2)
    E(b_cond, "wm_0", "ne")
    E(ldrb_w, 1, 0, O_S1_EXTSRC)
    E(cmp_imm, 1, 0)
    E(b_cond, "wm_0", "eq")
    E(cmp_imm, 1, 10)
    E(b_cond, "wm_0", "hs")
    imm32(2, t_ext_mask)
    E(ldrb_reg, 2, 2, 1)                     # mask[ext_src]
    E(movs_imm, 3, 1)
    E(lsls_reg, 3, 4)                        # 1 << track
    E(tst_reg, 2, 3)
    E(b_cond, "wm_0", "eq")
    imm32(1, MIX_VIEW)
    E(ldr_imm, 2, 1, 0x68)                   # table ptr
    E(cmp_imm, 2, 0)
    E(b_cond, "wm_0", "eq")
    E(ldr_imm, 3, 1, 0x60)                   # stride
    E(muls, 3, 4)                            # r3 = track * stride
    E(adds_reg, 0, 2, 3)
    E(ldr_imm, 0, 0, 0)                      # store ptr
    E(cmp_imm, 0, 0)
    E(b_cond, "wm_0", "eq")
    E(movs_imm, 1, 0)
    E(bl, PARAM_GET)
    E(cmp_imm, 0, 0)
    E(b_cond, "wm_0", "eq")
    E(ldrb_imm, 0, 0, 0)
    E(cmp_imm, 0, 0)
    E(it, "ne")
    E(movs_imm, 0, 1)
    E(pop_list, [4], pc=True)
    a.label("wm_0")
    E(movs_imm, 0, 0)
    E(pop_list, [4], pc=True)

    # ------------------------------------------------------------------
    # c_seq_mute_chk(r0 = store, r1 = 0) -> r0 = const uint8_t * (hook 0x0804A61C)
    # ------------------------------------------------------------------
    a.label("c_seq_mute_chk")
    E(push_list, [4, 5, 6], lr=True)         # 16B = 8B aligned
    E(mov_reg, 4, 0)                         # r4 = track mute store ptr
    E(bl, PARAM_GET)
    E(mov_reg, 5, 0)                         # r5 = ptr to stock mute value
    E(cmp_imm, 5, 0)
    E(b_cond, "smc_ret", "eq")
    E(ldrb_imm, 0, 5, 0)
    E(cmp_imm, 0, 0)
    E(b_cond, "smc_ret", "eq")               # unmuted fast path
    imm32(0, RAM_STATE)
    E(ldr_imm, 1, 0, O_MAGIC)
    imm32(2, MAGIC)
    E(cmp_reg, 1, 2)
    E(b_cond, "smc_ret", "ne")
    E(ldrb_w, 1, 0, O_S1_EXTSRC)
    E(cmp_imm, 1, 0)
    E(b_cond, "smc_ret", "eq")
    E(cmp_imm, 1, 10)
    E(b_cond, "smc_ret", "hs")
    imm32(2, t_ext_mask)
    E(ldrb_reg, 6, 2, 1)                     # r6 = mask[ext_src]
    imm32(1, MIX_VIEW)
    E(ldr_imm, 2, 1, 0x68)
    E(cmp_imm, 2, 0)
    E(b_cond, "smc_ret", "eq")
    E(ldr_imm, 3, 1, 0x60)                   # r3 = stride
    E(movs_imm, 0, 1)                        # t = 1..7
    a.label("smc_lp")
    E(movs_imm, 1, 1)
    E(lsls_reg, 1, 0)
    E(tst_reg, 6, 1)
    E(b_cond, "smc_nx", "eq")
    E(mov_reg, 1, 0)
    E(muls, 1, 3)
    E(adds_reg, 1, 1, 2)
    E(ldr_imm, 1, 1, 0)
    E(cmp_reg, 1, 4)
    E(b_cond, "smc_unmute", "eq")
    a.label("smc_nx")
    E(adds_imm8, 0, 1)
    E(cmp_imm, 0, 7)
    E(b_cond, "smc_lp", "ls")
    a.label("smc_ret")
    E(mov_reg, 0, 5)
    E(pop_list, [4, 5, 6], pc=True)
    a.label("smc_unmute")
    imm32(0, t_zero_byte)
    E(pop_list, [4, 5, 6], pc=True)

    # ------------------------------------------------------------------
    # c_mix_getter(r0 = type, r1 = idx) -> r0 = val (hooks 21 GETTER calls)
    # Silences dry level + Reverb/Delay sends when track is feeding Warps while muted.
    # ------------------------------------------------------------------
    a.label("c_mix_getter")
    E(cmp_imm, 0, 0x20)
    E(b_cond, "mg_t20", "eq")
    E(cmp_imm, 0, 0x10)
    E(b_cond, "mg_stock", "ne")
    E(cmp_imm, 1, 1)
    E(b_cond, "mg_d1", "eq")
    E(cmp_imm, 1, 8)
    E(b_cond, "mg_d2", "eq")
    E(cmp_imm, 1, 15)
    E(b_cond, "mg_d3", "eq")
    E(cmp_imm, 1, 22)
    E(b_cond, "mg_d4", "eq")
    E(b, "mg_stock")
    a.label("mg_d1"); E(movs_imm, 2, 4); E(b, "mg_chk")
    a.label("mg_d2"); E(movs_imm, 2, 5); E(b, "mg_chk")
    a.label("mg_d3"); E(movs_imm, 2, 6); E(b, "mg_chk")
    a.label("mg_d4"); E(movs_imm, 2, 7); E(b, "mg_chk")

    a.label("mg_t20")
    E(cmp_imm, 1, 1)
    E(b_cond, "mg_stock", "lo")
    E(cmp_imm, 1, 7)
    E(b_cond, "mg_t20_dly", "hi")
    E(mov_reg, 2, 1)
    E(b, "mg_chk")
    a.label("mg_t20_dly")
    E(cmp_imm, 1, 12)
    E(b_cond, "mg_stock", "lo")
    E(cmp_imm, 1, 18)
    E(b_cond, "mg_t20_lvl", "hi")
    E(mov_reg, 2, 1)
    E(subs_imm8, 2, 11)
    E(b, "mg_chk")
    a.label("mg_t20_lvl")
    E(cmp_imm, 1, 47)
    E(b_cond, "mg_stock", "lo")
    E(cmp_imm, 1, 49)
    E(b_cond, "mg_stock", "hi")
    E(mov_reg, 2, 1)
    E(subs_imm8, 2, 46)

    a.label("mg_chk")
    E(push_list, [4, 5], lr=True)            # 12B
    E(sub_sp_imm, 4)                         # 16B = 8B aligned
    E(mov_reg, 4, 0)
    E(mov_reg, 5, 1)
    E(mov_reg, 0, 2)
    E(bl, "c_wsrc_muted")
    E(cmp_imm, 0, 0)
    E(b_cond, "mg_zero", "ne")
    E(mov_reg, 0, 4)
    E(mov_reg, 1, 5)
    E(add_sp_imm, 4)
    E(raw, popw([4, 5], lr=True))
    a.label("mg_stock")
    E(b_w, GETTER)
    a.label("mg_zero")
    E(movs_imm, 0, 0)
    E(add_sp_imm, 4)
    E(pop_list, [4, 5], pc=True)

    # ------------------------------------------------------------------
    # c_mark_trk_dirty(r0 = track 0..7) — UI task only
    # ------------------------------------------------------------------
    a.label("c_mark_trk_dirty")
    E(push_list, [4], lr=True)               # 8B aligned
    E(mov_reg, 4, 0)
    imm32(1, MIX_VIEW)
    E(ldr_imm, 1, 1, 0x68)
    E(cmp_imm, 1, 0)
    E(b_cond, "mtd_done", "eq")
    E(movs_imm, 0, 0x20)
    E(mov_reg, 1, 4)
    E(bl, MARK_DIRTY)
    E(movs_imm, 0, 0x20)
    E(mov_reg, 1, 4)
    E(adds_imm8, 1, 11)
    E(bl, MARK_DIRTY)
    E(cmp_imm, 4, 4)
    E(b_cond, "mtd_drm", "hs")
    E(movs_imm, 0, 0x20)
    E(mov_reg, 1, 4)
    E(adds_imm8, 1, 46)
    E(b, "mtd_lv")
    a.label("mtd_drm")
    E(movs_imm, 0, 0x10)
    E(subs_imm8, 4, 4)
    E(lsls_imm, 1, 4, 3)
    E(subs_reg, 1, 1, 4)
    E(adds_imm8, 1, 1)
    a.label("mtd_lv")
    E(bl, MARK_DIRTY)
    a.label("mtd_done")
    E(pop_list, [4], pc=True)

    # ------------------------------------------------------------------
    # c_mark_mask_dirty(r0 = bitmask bits 1..7)
    # ------------------------------------------------------------------
    a.label("c_mark_mask_dirty")
    E(push_list, [4, 5], lr=True)            # 12B
    E(sub_sp_imm, 4)                         # 16B = 8B aligned
    E(mov_reg, 4, 0)
    E(movs_imm, 5, 1)
    a.label("mmd_lp")
    E(movs_imm, 0, 1)
    E(lsls_reg, 0, 5)
    E(tst_reg, 4, 0)
    E(b_cond, "mmd_nx", "eq")
    E(mov_reg, 0, 5)
    E(bl, "c_mark_trk_dirty")
    a.label("mmd_nx")
    E(adds_imm8, 5, 1)
    E(cmp_imm, 5, 7)
    E(b_cond, "mmd_lp", "ls")
    E(add_sp_imm, 4)
    E(pop_list, [4, 5], pc=True)

    # ------------------------------------------------------------------
    # c_mix_pad(r0 = mix_view, r1 = pad) — hooks 0x08046626
    # Runs stock mute toggle + commit, plus marks track DSP groups dirty.
    # ------------------------------------------------------------------
    a.label("c_mix_pad")
    E(push_list, [4, 5, 6], lr=True)         # 16B = 8B aligned
    E(mov_reg, 4, 1)                         # r4 = pad
    E(cmp_imm, 4, 7)
    E(b_cond, "mp_stock", "hi")
    E(mov_reg, 5, 0)                         # r5 = mix_view
    E(ldr_imm, 3, 5, 0x60)
    E(ldr_imm, 2, 5, 0x68)
    E(movs_imm, 1, 0)
    E(muls, 3, 4)
    E(adds_reg, 0, 2, 3)
    E(ldr_imm, 0, 0, 0)
    E(bl, PARAM_WPTR)
    E(mov_reg, 6, 0)                         # r6 = write ptr
    E(ldr_imm, 0, 5, 0x60)
    E(ldr_imm, 2, 5, 0x68)
    E(movs_imm, 1, 0)
    E(muls, 0, 4)
    E(adds_reg, 0, 2, 0)
    E(ldr_imm, 0, 0, 0)
    E(bl, PARAM_GET)
    E(ldrb_imm, 1, 0, 0)
    E(cmp_imm, 1, 0)
    E(it, "eq", "e")
    E(movs_imm, 0, 1)
    E(movs_imm, 0, 0)
    E(strb_imm, 0, 6, 0)
    E(ldr_imm, 0, 5, 0x60)
    E(ldr_imm, 2, 5, 0x68)
    E(muls, 0, 4)
    E(adds_reg, 0, 2, 0)
    E(ldr_imm, 0, 0, 0)
    E(bl, COMMIT)
    E(mov_reg, 0, 4)
    E(bl, "c_mark_trk_dirty")
    E(pop_list, [4, 5, 6], pc=True)
    a.label("mp_stock")
    E(b_w, MIX_PAD_CONT)

    # ------------------------------------------------------------------
    # c_extsrc_dirty_sync() + c_led_wrap(ctrl, out_buf)
    # Automatically notifies stock DSP parameter groups whenever O_S1_EXTSRC
    # changes on any controller/CC or a selected external source track mutes.
    # ------------------------------------------------------------------
    a.label("c_extsrc_dirty_sync")
    E(push_list, [4, 5, 6, 7], lr=True)      # 20B
    E(sub_sp_imm, 4)                         # 24B = 8B aligned
    imm32(4, RAM_STATE)
    E(ldr_imm, 0, 4, O_MAGIC)
    imm32(1, MAGIC)
    E(cmp_reg, 0, 1)
    E(b_cond, "esd_done", "ne")
    imm32(1, MIX_VIEW)
    E(ldr_imm, 1, 1, 0x68)
    E(cmp_imm, 1, 0)
    E(b_cond, "esd_done", "eq")
    E(ldrb_w, 5, 4, O_S1_EXTSRC)
    E(cmp_imm, 5, 10)
    E(it, "hs")
    E(movs_imm, 5, 0)
    E(ldrb_w, 6, 4, O_PREV_EXTSRC)
    E(mov_reg, 0, 5)
    E(orrs_reg, 0, 6)
    E(cmp_imm, 0, 0)
    E(b_cond, "esd_done", "eq")              # fast path: Internal -> Internal
    E(movs_imm, 7, 0)                        # r7 = dirty_mask
    E(cmp_reg, 5, 6)
    E(b_cond, "esd_chk_m", "eq")
    imm32(2, t_ext_mask)
    E(cmp_imm, 6, 10)
    E(b_cond, "esd_prev_oob", "hs")
    E(ldrb_reg, 0, 2, 6)
    E(b, "esd_prev_ok")
    a.label("esd_prev_oob")
    E(movs_imm, 0, 0xFE)
    a.label("esd_prev_ok")
    E(ldrb_reg, 1, 2, 5)
    E(orrs_reg, 0, 1)
    E(orrs_reg, 7, 0)
    E(strb_w, 5, 4, O_PREV_EXTSRC)
    a.label("esd_chk_m")
    imm32(2, t_ext_mask)
    E(ldrb_reg, 5, 2, 5)                     # r5 = mask[cur_src]
    E(str_sp, 4, 0)                          # save RAM_STATE
    E(movs_imm, 6, 0)                        # cur_mute = 0
    E(movs_imm, 4, 1)                        # t = 1..7
    a.label("esd_lp")
    imm32(1, MIX_VIEW)
    E(ldr_imm, 2, 1, 0x68)
    E(ldr_imm, 3, 1, 0x60)
    E(mov_reg, 0, 4)
    E(muls, 0, 3)
    E(adds_reg, 0, 0, 2)
    E(ldr_imm, 0, 0, 0)
    E(cmp_imm, 0, 0)
    E(b_cond, "esd_nx", "eq")
    E(movs_imm, 1, 0)
    E(bl, PARAM_GET)
    E(cmp_imm, 0, 0)
    E(b_cond, "esd_nx", "eq")
    E(ldrb_imm, 0, 0, 0)
    E(cmp_imm, 0, 0)
    E(b_cond, "esd_nx", "eq")
    E(movs_imm, 0, 1)
    E(lsls_reg, 0, 4)
    E(orrs_reg, 6, 0)
    a.label("esd_nx")
    E(adds_imm8, 4, 1)
    E(cmp_imm, 4, 7)
    E(b_cond, "esd_lp", "ls")
    E(ldr_sp, 4, 0)                          # restore RAM_STATE
    E(ldrb_w, 0, 4, O_PREV_MUTE)
    E(strb_w, 6, 4, O_PREV_MUTE)
    E(eors_reg, 0, 6)
    E(ands_reg, 0, 5)
    E(orrs_reg, 7, 0)
    E(cmp_imm, 7, 0)
    E(b_cond, "esd_done", "eq")
    E(mov_reg, 0, 7)
    E(bl, "c_mark_mask_dirty")
    a.label("esd_done")
    E(add_sp_imm, 4)
    E(pop_list, [4, 5, 6, 7], pc=True)

    # ------------------------------------------------------------------
    # 6. LED Task Hook (called at 0x08033B46 and 0x0803415A)
    # Entry: r0 = ctrl, r1 = out_buf
    # Macro LEDs 60..67 reflect page color with tagged, value-scaled brightness
    # ------------------------------------------------------------------
    a.label("c_led_task")
    E(push_list, [4, 5, 6, 7], lr=True)      # 5 words = 20B
    E(sub_sp_imm, 28)                        # 20 + 28 = 48B (8-byte aligned)
    E(mov_reg, 4, 0)                         # r4 = ctrl
    E(mov_reg, 5, 1)                         # r5 = out_buf
    E(bl, LED_TASK)                          # Run stock LED task first

    E(bl, labels["sync_act_track"])                  # r0 = act_track, r1 = RAM_STATE
    E(mov_reg, 6, 1)                         # r6 = RAM_STATE
    if not stock_s1:
        E(cmp_imm, 0, 0)
        E(b_cond, "led_s1", "eq")
    E(cmp_imm, 0, 1)
    E(b_cond, "led_s2", "eq")
    E(mov_reg, 0, 4)
    E(bl, labels["get_shift"])
    E(strb_w, 0, 6, O_SHIFT_LIVE)
    E(b, "led_exit")

    # Synth 1 Macro LED Colors (-1=Purple, 0=Cyan, +1=Green diagnostic, +2=Orange)
    a.label("led_s1")
    E(movs_imm, 0, 0)
    E(str_sp, 0, 8)                          # [sp, #8] = track 0
    E(ldrb_imm, 1, 6, O_S1_PAGE)
    E(lsls_imm, 0, 1, 24)
    E(raw, asrs_imm(0, 0, 24))               # r0 = sign-extended page
    E(str_sp, 0, 12)                         # [sp, #12] = page
    E(movs_imm, 0, 0)
    E(str_sp, 0, 16)                         # [sp, #16] = voice 0

    E(cmp_imm, 1, 1)
    E(b_cond, "s1_plus1", "eq")
    E(cmp_imm, 1, 2)
    E(b_cond, "s1_org", "eq")
    E(cmp_imm, 1, 0xFF)
    E(b_cond, "s1_purp", "eq")
    E(movw, 3, COL_CYAN)
    E(b, "led_knob_setup")
    a.label("s1_plus1")
    E(movw, 3, COL_GREEN_HI)                     # page +1 = Green (distinct from page 0 Cyan)
    E(b, "led_knob_setup")
    a.label("s1_org")
    E(movw, 3, COL_ORANGE)
    E(b, "led_knob_setup")
    a.label("s1_purp")
    E(movw, 3, COL_PURPLE)
    E(b, "led_knob_setup")

    # Synth 2 Macro LED Colors (-2=Purple, -1=Blue, 0=Yellow, +1=Cyan diagnostic, +2=Orange)
    a.label("led_s2")
    E(movs_imm, 0, 1)
    E(str_sp, 0, 8)                          # [sp, #8] = track 1
    E(ldrb_imm, 1, 6, O_S2_PAGE)
    E(lsls_imm, 0, 1, 24)
    E(raw, asrs_imm(0, 0, 24))               # r0 = sign-extended page
    E(str_sp, 0, 12)                         # [sp, #12] = page
    E(ldrb_imm, 0, 6, O_S2_VOICE)
    E(str_sp, 0, 16)                         # [sp, #16] = voice

    E(cmp_imm, 1, 1)
    E(b_cond, "s2_plus1", "eq")
    E(cmp_imm, 1, 2)
    E(b_cond, "s2_org", "eq")
    E(cmp_imm, 1, 0xFF)
    E(b_cond, "s2_blue", "eq")
    E(cmp_imm, 1, 0xFE)
    E(b_cond, "s2_purp", "eq")
    E(movw, 3, COL_YELLOW)                      # page 0 Yellow (distinct from S1 Cyan)
    E(b, "led_knob_setup")
    a.label("s2_plus1")
    E(movw, 3, COL_CYAN)                     # Same temporary hardware probe on Synth 2
    E(b, "led_knob_setup")
    a.label("s2_org")
    E(movw, 3, COL_ORANGE)
    E(b, "led_knob_setup")
    a.label("s2_blue")
    E(movw, 3, COL_BLUE)
    E(b, "led_knob_setup")
    a.label("s2_purp")
    E(movw, 3, COL_PURPLE)

    # Loop 8 knobs: call DE_KNOB(track, page, voice, knob_id, delta=0, shift=live_shift)
    # Tag custom brightness with bit 15; stock LED special/pulse codes stay untagged.
    # c_led_conv strips the tag and sends val 0..127 to the stock RGB scaler.
    a.label("led_knob_setup")
    E(str_sp, 3, 20)                         # [sp, #20] = base_color
    E(movs_imm, 0, 0)
    E(cmp_imm, 4, 0)
    E(b_cond, "led_sh_st", "eq")
    E(mov_reg, 0, 4)
    E(bl, labels["get_shift"])
    a.label("led_sh_st")
    E(str_sp, 0, 24)                         # [sp, #24] = live_shift (0 or 1)
    E(strb_w, 0, 6, O_SHIFT_LIVE)            # cache live Shift for telemetry
    E(movs_imm, 7, 0)                        # r7 = knob_id (0..7)

    a.label("led_knob_loop")
    E(movs_imm, 0, 0)
    E(str_sp, 0, 0)                          # arg5 [sp, #0] delta = 0
    E(ldr_sp, 0, 24)
    E(str_sp, 0, 4)                          # arg6 [sp, #4] shift = live_shift
    E(ldr_sp, 0, 8)                          # arg1 r0 = track
    E(ldr_sp, 1, 12)                         # arg2 r1 = page
    E(ldr_sp, 2, 16)                         # arg3 r2 = voice
    E(mov_reg, 3, 7)                         # arg4 r3 = knob_id
    E(bl, DE_KNOB)                           # r0 = val (0..127)

    # Synth 1 Page -1 K1 (EXT SRC): color-code macro LED to match selected track source
    E(cmp_imm, 7, 0)
    E(b_cond, "led_ext_skip", "ne")
    E(ldr_sp, 1, 8)
    E(ldr_sp, 2, 12)
    E(adds_imm8, 2, 1)
    E(orrs_reg, 1, 2)
    E(b_cond, "led_ext_skip", "ne")
    E(ldrb_w, 2, 6, O_S1_EXTSRC)
    E(bl, labels["get_ext_col"])                     # r1 = EXT_SRC_COLORS[r2], clamps r2 >= 10 -> 0
    E(movs_imm, 0, 48)
    E(cmp_imm, 2, 0)
    E(it, "ne")
    E(movs_imm, 0, 127)
    E(b, "led_knob_pack")

    a.label("led_ext_skip")
    E(cmp_imm, 0, 127)
    E(it, "hi")
    E(movs_imm, 0, 127)                      # clamp 0..127
    E(ldr_sp, 1, 20)                         # r1 = base_color

    a.label("led_knob_pack")
    E(movs_imm, 2, 0x80)
    E(orrs_reg, 0, 2)                        # high-byte bit 7 marks custom ring brightness
    E(lsls_imm, 0, 0, 8)
    E(orrs_reg, 0, 1)                        # r0 = 0x8000 | (val << 8) | color

    E(movw, 1, 2 * 60)
    E(lsls_imm, 2, 7, 1)
    E(adds_reg, 1, 1, 2)
    E(strh_reg, 0, 5, 1)                     # out_buf[60 + knob_id] = 0x8000 | (val << 8) | base_color

    E(adds_imm8, 7, 1)
    E(cmp_imm, 7, 8)
    E(b_cond, "led_knob_loop", "lo")

    # Octave LEDs (51=DOWN, 52=UP):
    # - Synth 1 & Synth 2: direct page bounds even without Shift,
    #   preserving stock LEDs when in Preset View (S1: S_CUR == 0, S2: S_CUR == 9) without Shift.
    E(ldr_sp, 0, 8)                          # r0 = track (0 or 1)
    E(cmp_imm, 0, 1)
    E(b_cond, "led_oct_s2_chk", "eq")

    E(cmp_imm, 4, 0)
    E(b_cond, "led_set_oct_s1", "eq")
    E(ldr_sp, 0, 24)                         # live_shift
    E(cmp_imm, 0, 0)
    E(b_cond, "led_set_oct_s1", "ne")
    imm32(0, CTRL_MGR)
    E(ldr_imm, 1, 0, 0x6C)
    E(cmp_imm, 1, 0)
    E(b_cond, "led_set_oct_s1", "eq")
    E(ldrb_w, 1, 0, 0x152)
    E(cmp_imm, 1, S1_PRESET_SUB)
    E(b_cond, "led_s1_pads", "eq")           # unshifted S1 Preset View -> keep stock page LEDs

    a.label("led_set_oct_s1")
    imm32(0, RAM_STATE)
    E(ldrb_imm, 1, 0, O_S1_PAGE)
    E(movw, 3, COL_DIM_W)
    E(cmp_imm, 1, 0xFF)                      # -1 -> DOWN off
    E(it, "eq")
    E(movs_imm, 3, COL_OFF)
    E(movw, 2, 2 * 51)
    E(strh_reg, 3, 5, 2)
    E(movw, 3, COL_DIM_W)
    E(cmp_imm, 1, 2)                         # +2 -> UP off
    E(it, "eq")
    E(movs_imm, 3, COL_OFF)
    E(movw, 2, 2 * 52)
    E(strh_reg, 3, 5, 2)

    a.label("led_s1_pads")
    E(mov_reg, 0, 4)
    E(mov_reg, 1, 5)
    E(bl, "c_s1_note_leds")
    E(b, "led_exit")

    a.label("led_oct_s2_chk")
    E(cmp_imm, 4, 0)
    E(b_cond, "led_set_oct_s2", "eq")
    E(ldr_sp, 0, 24)                         # live_shift
    E(cmp_imm, 0, 0)
    E(b_cond, "led_set_oct_s2", "ne")
    imm32(0, CTRL_MGR)
    E(ldr_imm, 1, 0, 0x6C)
    E(cmp_imm, 1, 0)
    E(b_cond, "led_set_oct_s2", "eq")
    E(ldrb_w, 1, 0, 0x152)
    E(cmp_imm, 1, 9)
    E(b_cond, "led_exit", "eq")              # unshifted S2 Preset View -> keep stock page LEDs

    a.label("led_set_oct_s2")
    imm32(0, RAM_STATE)
    E(ldrb_imm, 1, 0, O_S2_PAGE)
    E(movw, 3, COL_DIM_W)
    E(cmp_imm, 1, 0xFE)                      # -2 -> DOWN off
    E(it, "eq")
    E(movs_imm, 3, COL_OFF)
    E(movw, 2, 2 * 51)
    E(strh_reg, 3, 5, 2)
    E(movw, 3, COL_DIM_W)
    E(cmp_imm, 1, 2)                         # +2 -> UP off
    E(it, "eq")
    E(movs_imm, 3, COL_OFF)
    E(movw, 2, 2 * 52)
    E(strh_reg, 3, 5, 2)

    # Synth 2 Note View LED overlay (filtered per-drum step grid & 16-pad focus/held glow)
    E(cmp_imm, 4, 0)
    E(b_cond, "led_exit", "eq")
    E(mov_reg, 0, 4)
    E(mov_reg, 1, 5)
    E(mov_reg, 2, 6)
    E(bl, "c_s2_note_leds")

    a.label("led_exit")
    E(add_sp_imm, 28)
    E(pop_list, [4, 5, 6, 7], pc=True)

    a.label("c_s1_note_leds")                 # r0 ignored: always uses global CTRL_MGR
    E(push_list, [3, 4, 5], lr=True)          # 16B (8B aligned)
    E(mov_reg, 5, 1)                          # r5 = out_buf
    imm32(0, CTRL_MGR)
    E(mov_reg, 4, 0)                          # r4 = global manager
    E(bl, labels["c_s1_is_noteview"])
    E(cmp_imm, 0, 0)
    E(b_cond, "s1nl_exit", "eq")

    # v5.2.116 octave source with hardware fallback. v5.2.115 read the octave
    # stock-faithfully (cont[0x18C]==1, idx=PARAM_GET([cont+0x188],0) in 4..7,
    # model=[cont+idx*4+0x124], store=[model+0x10]) and STILL showed stock
    # colors on hardware — one gate in that chain silently kills the overlay.
    # Keep the live read as the preferred source (it self-syncs the echo byte),
    # but on ANY gate failure fall back to the MOD-managed O_S1_OCT_POS byte
    # maintained by the pad-press hook, so the ladder can never go dark. The
    # clr_dup gate is gone: holding Clear/Duplicate in Note View no longer
    # hides the ladder (the pads themselves still pass through to stock).
    imm32(4, CONT_OBJ)                        # r4 = cont object
    E(ldrb_w, 0, 4, 0x18C)                    # r0 = cont[0x18C] view-mode byte (do not clobber callee-saved r6)
    E(cmp_imm, 0, 1)                          # stock octave path only runs when == 1
    E(b_cond, "s1nl_fallback", "ne")
    imm32(2, CONT_OBJ + 0x188)
    E(ldr_imm, 0, 2, 0)                       # r0 = idx param store
    E(cmp_imm, 0, 0)
    E(b_cond, "s1nl_fallback", "eq")          # NULL guard (stock skips this; avoid a fault)
    E(movs_imm, 1, 0)
    E(bl, PARAM_GET)                          # r0 = &idx byte (clobbers r0/r2/r3 only)
    E(cmp_imm, 0, 0)
    E(b_cond, "s1nl_fallback", "eq")
    E(ldrb_imm, 3, 0, 0)                      # r3 = live track idx (stock range 4..7)
    E(cmp_imm, 3, 4)
    E(b_cond, "s1nl_fallback", "lo")          # idx < 4 -> not a track slot
    E(cmp_imm, 3, 7)
    E(b_cond, "s1nl_fallback", "hi")          # idx > 7 -> not a track slot
    E(lsls_imm, 3, 3, 2)                      # r3 = idx*4
    imm32(2, CONT_OBJ + 0x124)                # r2 = &model[idx]
    E(adds_reg, 2, 2, 3)                      # r2 += idx*4  (arithmetic, NOT ldrh_reg — that loads memory)
    E(ldr_imm, 2, 2, 0)                       # r2 = model slot
    E(cmp_imm, 2, 0)
    E(b_cond, "s1nl_fallback", "eq")
    E(ldr_imm, 0, 2, 0x10)                    # r0 = [model+0x10] octave param store
    E(cmp_imm, 0, 0)
    E(b_cond, "s1nl_fallback", "eq")
    E(movs_imm, 1, 0)
    E(bl, PARAM_GET)
    E(cmp_imm, 0, 0)
    E(b_cond, "s1nl_fallback", "eq")
    E(ldrb_imm, 4, 0, 0)                      # r4 = live octave 0..4
    imm32(0, RAM_STATE)
    E(strb_imm, 4, 0, O_S1_OCT_POS)           # self-sync the echo byte from the live read

    a.label("s1nl_fallback")                  # gate-independent: trust the MOD echo byte
    imm32(0, RAM_STATE)
    E(ldrb_imm, 4, 0, O_S1_OCT_POS)           # r4 = echo (init 2, kept fresh by pad hook)
    E(cmp_imm, 4, 4)
    E(it, "hi")                               # corrupt/foreign byte -> middle
    E(movs_imm, 4, 2)
    a.label("s1nl_ok")

    # Brightness ladder (no flash): both octave pads share the same
    # neutral green at the middle octave (tagged, brightness 0 -> the stock
    # scaler's ~10% floor); stepping up/down brightens that direction's pad one
    # level (neutral -> mid -> full) so direction and distance from middle are
    # readable at a glance. All three levels go through the proven tagged
    # scaler path — never the untagged raw-RAM table. Pads mirror the live
    # octave every frame.
    E(cmp_imm, 4, 2)
    E(b_cond, "s1nl_lat_up", "lo")            # octave 0..1: pad 16 brightens
    E(b_cond, "s1nl_lat_dn", "hi")            # octave 3..4: pad 24 brightens
    imm32(0, COL_GREEN_NEUTRAL)                 # middle: both neutral
    E(strh_imm, 0, 5, 2 * 16)
    E(strh_imm, 0, 5, 2 * 24)
    E(b, "s1nl_exit")

    a.label("s1nl_lat_up")
    E(cmp_imm, 4, 0)
    E(b_cond, "s1nl_up_full", "eq")
    imm32(0, COL_GREEN_MID)
    E(strh_imm, 0, 5, 2 * 16)                 # one up: pad 16 mid green
    imm32(0, COL_GREEN_NEUTRAL)
    E(strh_imm, 0, 5, 2 * 24)
    E(b, "s1nl_exit")
    a.label("s1nl_up_full")
    imm32(0, COL_GREEN_FULL)
    E(strh_imm, 0, 5, 2 * 16)                 # two up: pad 16 full green
    imm32(0, COL_GREEN_NEUTRAL)
    E(strh_imm, 0, 5, 2 * 24)
    E(b, "s1nl_exit")

    a.label("s1nl_lat_dn")
    E(cmp_imm, 4, 4)
    E(b_cond, "s1nl_dn_full", "eq")
    imm32(0, COL_GREEN_MID)
    E(strh_imm, 0, 5, 2 * 24)                 # one down: pad 24 mid green
    imm32(0, COL_GREEN_NEUTRAL)
    E(strh_imm, 0, 5, 2 * 16)
    E(b, "s1nl_exit")
    a.label("s1nl_dn_full")
    imm32(0, COL_GREEN_FULL)
    E(strh_imm, 0, 5, 2 * 24)                 # two down: pad 24 full green
    imm32(0, COL_GREEN_NEUTRAL)
    E(strh_imm, 0, 5, 2 * 16)
    a.label("s1nl_exit")
    E(pop_list, [3, 4, 5], pc=True)

    # Synth 2 Note View + Ratchet View LED overlay: r0 = ctrl, r1 = out_buf, r2 = RAM_STATE
    a.label("c_s2_note_leds")
    E(push_list, [3, 4, 5, 6, 7], lr=True)    # 24B
    E(sub_sp_imm, 24)                         # 48B (8B aligned); [0]=play, [4]=pat, [8]=page, [12]=sel_note, [16]=mode
    E(mov_reg, 4, 0)                          # r4 = ctrl
    E(mov_reg, 5, 1)                          # r5 = out_buf
    E(mov_reg, 6, 2)                          # r6 = RAM_STATE
    E(bl, labels["c_s2_is_noteview"])
    E(cmp_imm, 0, 0)
    E(b_cond, "snl_is_nv", "ne")
    E(mov_reg, 0, 4)
    E(bl, labels["c_s2_is_ratchetview"])
    E(cmp_imm, 0, 0)
    E(b_cond, "snl_is_rv", "ne")
    E(b, "snl_exit")
    a.label("snl_is_nv")
    E(movs_imm, 0, 0)
    E(b, "snl_chk_clr")
    a.label("snl_is_rv")
    E(movs_imm, 0, 1)
    a.label("snl_chk_clr")
    E(str_sp, 0, 16)
    E(mov_reg, 0, 4)
    E(bl, labels["c_s2_is_clr_dup"])
    E(cmp_imm, 0, 0)
    E(b_cond, "snl_ok", "eq")
    E(b, "snl_exit")

    a.label("snl_ok")
    imm32(0, PLAY_STORE)
    E(movs_imm, 1, 0)
    E(bl, PARAM_GET)
    E(cmp_imm, 0, 0)
    E(b_cond, "snl_noplay", "eq")
    E(ldrb_imm, 0, 0, 0)
    E(movs_imm, 1, 1)
    E(tst_reg, 0, 1)
    E(b_cond, "snl_noplay", "eq")
    imm32(0, ENGINE_OBJ + 0x34)
    E(ldr_imm, 0, 0, 0)
    E(cmp_imm, 0, 0)
    E(b_cond, "snl_noplay", "eq")
    E(movs_imm, 1, 1)
    E(bl, PARAM_GET)
    E(cmp_imm, 0, 0)
    E(b_cond, "snl_noplay", "eq")
    E(ldrb_imm, 0, 0, 0)
    E(movs_imm, 1, 31)
    E(ands_reg, 0, 1)
    E(b, "snl_st_play")
    a.label("snl_noplay")
    E(movs_imm, 0, 0xFF)
    a.label("snl_st_play")
    E(str_sp, 0, 0)

    E(bl, labels["c_s2_pat"])
    E(str_sp, 0, 4)
    E(bl, labels["c_s2_page"])
    E(str_sp, 0, 8)
    E(ldrb_imm, 0, 6, O_S2_VOICE)
    E(adds_imm8, 0, S2_PAT_BASE)
    E(str_sp, 0, 12)

    # Top row (pads 0..15): playhead WHITE, selected ratchet step CYAN, multi-hit ORANGE, single-hit GREEN_HI; empty keeps stock LED
    E(movs_imm, 7, 0)
    a.label("snl_top_loop")
    E(ldr_sp, 0, 8)
    E(adds_reg, 1, 0, 7)
    E(ldr_sp, 2, 0)
    E(cmp_reg, 1, 2)
    E(b_cond, "snl_top_white", "eq")
    E(ldr_sp, 0, 16)
    E(cmp_imm, 0, 0)
    E(b_cond, "snl_top_mask", "eq")
    E(ldrb_imm, 2, 6, O_S2_RSTEP)
    E(cmp_reg, 1, 2)
    E(b_cond, "snl_top_cyan", "eq")
    a.label("snl_top_mask")
    E(ldr_sp, 0, 4)
    E(cmp_imm, 0, 0)
    E(b_cond, "snl_top_off", "eq")
    E(movs_imm, 2, 28)
    E(muls, 1, 2)
    E(adds_reg, 0, 0, 1)
    E(ldr_sp, 1, 12)
    E(bl, labels["c_s2_step_mask"])
    E(cmp_imm, 0, 0)
    E(b_cond, "snl_top_off", "eq")
    E(mov_reg, 1, 0)
    E(subs_imm8, 1, 1)
    E(tst_reg, 0, 1)
    E(b_cond, "snl_top_orange", "ne")
    E(movs_imm, 3, COL_GREEN_HI)
    E(b, "snl_top_wr")
    a.label("snl_top_orange")
    E(movs_imm, 3, COL_ORANGE)
    E(b, "snl_top_wr")
    a.label("snl_top_cyan")
    E(movs_imm, 3, COL_CYAN)
    E(b, "snl_top_wr")
    a.label("snl_top_white")
    E(movs_imm, 3, COL_WHITE)
    E(b, "snl_top_wr")
    a.label("snl_top_off")
    E(b, "snl_top_next")                       # Leave the stock empty-step color intact
    a.label("snl_top_wr")
    E(lsls_imm, 0, 7, 1)
    E(strh_reg, 3, 5, 0)
    a.label("snl_top_next")
    E(adds_imm8, 7, 1)
    E(cmp_imm, 7, 16)
    E(b_cond, "snl_top_loop", "lo")

    E(ldr_sp, 0, 16)
    E(cmp_imm, 0, 0)
    E(b_cond, "snl_rat_bot", "ne")

    # Note View bottom rows (pads 16..31): selected drum WHITE, held GREEN_HI, idle GREEN_DIM
    E(ldr_imm, 3, 6, O_S2_SWAL)
    E(lsrs_imm, 3, 3, 16)
    E(str_sp, 3, 0)
    E(movs_imm, 7, 0)
    a.label("snl_bot_loop")
    E(ldrb_imm, 2, 6, O_S2_VOICE)
    E(cmp_reg, 7, 2)
    E(b_cond, "snl_bot_white", "eq")
    E(ldr_sp, 0, 0)
    E(lsrs_reg, 0, 7)
    E(movs_imm, 1, 1)
    E(tst_reg, 0, 1)
    E(b_cond, "snl_bot_hi", "ne")
    E(movs_imm, 3, COL_GREEN_DIM)
    E(b, "snl_bot_wr")
    a.label("snl_bot_hi")
    E(movs_imm, 3, COL_GREEN_HI)
    E(b, "snl_bot_wr")
    a.label("snl_bot_white")
    E(movs_imm, 3, COL_WHITE)
    a.label("snl_bot_wr")
    E(mov_reg, 0, 7)
    E(adds_imm8, 0, 16)
    E(lsls_imm, 0, 0, 1)
    E(strh_reg, 3, 5, 0)
    E(adds_imm8, 7, 1)
    E(cmp_imm, 7, 16)
    E(b_cond, "snl_bot_loop", "lo")
    E(b, "snl_exit")

    # Ratchet View bottom rows: 16..21 microsteps 0..5, 22..23 off, 24..27 presets 1x/2x/3x/6x, 28..31 off
    a.label("snl_rat_bot")
    E(movs_imm, 7, 0)
    E(mov_reg, 0, 6)
    E(bl, labels["c_s2_rstep_ptr"])
    E(cmp_imm, 0, 0)
    E(b_cond, "srb_got_m", "eq")
    E(bl, labels["c_s2_step_mask"])
    E(mov_reg, 7, 0)
    a.label("srb_got_m")
    E(movs_imm, 4, 0)
    a.label("srb_loop")
    E(cmp_imm, 4, 6)
    E(b_cond, "srb_chk_pre", "hs")
    E(movs_imm, 0, 1)
    E(lsls_reg, 0, 4)
    E(movs_imm, 3, COL_DIM_W)
    E(tst_reg, 7, 0)
    E(it, "ne")
    E(movs_imm, 3, COL_CYAN)
    E(b, "srb_wr")
    a.label("srb_chk_pre")
    E(cmp_imm, 4, 8)
    E(b_cond, "srb_off", "lo")
    E(cmp_imm, 4, 12)
    E(b_cond, "srb_off", "hs")
    E(mov_reg, 1, 4)
    E(subs_imm8, 1, 8)
    E(movw, 2, 0x0901)
    E(movt, 2, 0x3F15)
    E(lsls_imm, 1, 1, 3)
    E(lsrs_reg, 2, 1)
    E(movs_imm, 0, 0x3F)
    E(ands_reg, 2, 0)
    E(movs_imm, 3, COL_YELLOW)
    E(cmp_reg, 7, 2)
    E(it, "eq")
    E(movs_imm, 3, COL_ORANGE)
    E(b, "srb_wr")
    a.label("srb_off")
    E(movs_imm, 3, COL_OFF)
    a.label("srb_wr")
    E(mov_reg, 0, 4)
    E(adds_imm8, 0, 16)
    E(lsls_imm, 0, 0, 1)
    E(strh_reg, 3, 5, 0)
    E(adds_imm8, 4, 1)
    E(cmp_imm, 4, 16)
    E(b_cond, "srb_loop", "lo")

    a.label("snl_exit")
    E(add_sp_imm, 24)
    E(pop_list, [3, 4, 5, 6, 7], pc=True)

    # ------------------------------------------------------------------
    # c_led_wrap(r0 = ctrl, r1 = out_buf): Save-arm / SD-error LED + ext_src dirty sync
    # ------------------------------------------------------------------
    a.label("c_led_wrap")
    E(push_list, [4, 5], lr=True)            # 12B
    E(sub_sp_imm, 4)                         # 16B = 8B aligned
    E(mov_reg, 4, 0)                         # r4 = ctrl
    E(mov_reg, 5, 1)                         # r5 = out_buf
    E(bl, "c_led_task")
    imm32(0, RAM_STATE)
    E(ldr_imm, 1, 0, O_MAGIC)
    imm32(2, MAGIC)
    E(cmp_reg, 1, 2)
    E(b_cond, "lw_exsync", "ne")
    E(mov_reg, 0, 5)                         # r0 = out_buf
    E(bl, "c_drum_leds")                     # Drum 1..4 bottom-row K1/K3/K5 LED rings
    imm32(0, RAM_STATE)                      # restore r0 = RAM_STATE

    # Shift+pad drum mute LED: muted drum pads (16..31) show COL_RED on top
    # of the Note View bottom-row overlay (after c_led_task painted it).
    E(mov_reg, 0, 4)
    E(bl, labels["c_s2_is_noteview"])
    E(cmp_imm, 0, 0)
    E(b_cond, "lw_mute_sk", "eq")
    E(mov_reg, 0, 4)
    E(bl, labels["c_s2_is_clr_dup"])
    E(cmp_imm, 0, 0)
    E(b_cond, "lw_mute_sk", "ne")
    imm32(0, RAM_STATE)
    E(ldrh_imm, 1, 0, O_S2_MUTE)
    E(cmp_imm, 1, 0)
    E(b_cond, "lw_mute_sk", "eq")
    E(movs_imm, 2, 0)                         # r2 = drum 0..15
    a.label("lw_mute_lp")
    E(movs_imm, 3, 1)
    E(lsls_reg, 3, 2)                         # r3 = 1 << drum
    E(tst_reg, 1, 3)
    E(b_cond, "lw_mute_nx", "eq")
    E(lsls_imm, 0, 2, 1)                      # r0 = drum * 2
    E(adds_imm8, 0, 32)                       # byte offset of pad 16+drum
    E(movs_imm, 3, COL_RED)
    E(strh_reg, 3, 5, 0)
    a.label("lw_mute_nx")
    E(adds_imm8, 2, 1)
    E(cmp_imm, 2, 16)
    E(b_cond, "lw_mute_lp", "lo")
    a.label("lw_mute_sk")
    imm32(0, RAM_STATE)                      # restore r0 (PSAVE tail expects RAM_STATE)

    # Auto-clear O_PSAVE_ARM when UI leaves Synth 1 / Synth 2 Preset View,
    # and auto-release momentary O_PFX_HELD when leaving FX View.
    imm32(1, CTRL_MGR)
    E(ldr_imm, 2, 1, 0x6C)
    E(cmp_imm, 2, 0)
    E(b_cond, "lw_chk_led", "eq")            # unit tests without CTRL_MGR
    E(ldr_imm, 3, 2, 0)                      # cur_view->vtable
    imm32(1, FX_VT_BASE)
    E(cmp_reg, 3, 1)
    E(b_cond, "lw_pfx_ok", "eq")
    E(movs_imm, 1, 0)
    E(strb_w, 1, 0, O_PFX_HELD)              # Release held FX pads when leaving FX View (latch persists)
    a.label("lw_pfx_ok")
    imm32(1, CTRL_MGR)
    imm32(3, CONT_OBJ)
    E(cmp_reg, 2, 3)
    E(b_cond, "lw_clr_arm", "ne")
    E(ldrb_w, 2, 1, 0x152)
    if not stock_s1:
        E(cmp_imm, 2, S1_PRESET_SUB)
        E(b_cond, "lw_chk_led", "eq")
    E(cmp_imm, 2, 9)
    E(b_cond, "lw_chk_led", "eq")
    a.label("lw_clr_arm")
    E(movs_imm, 1, 0)
    E(strb_w, 1, 0, O_PSAVE_ARM)

    a.label("lw_chk_led")
    imm32(1, HAL_TICK_ADDR)
    E(ldr_imm, 1, 1, 0)                      # r1 = cur_ms
    E(ldrb_w, 2, 0, O_PSAVE_ARM)
    E(cmp_imm, 2, 0)
    E(b_cond, "lw_chk_err", "eq")
    E(lsrs_imm, 1, 1, 7)
    E(movs_imm, 2, 1)
    E(ands_reg, 1, 2)
    E(movs_imm, 3, COL_WHITE)
    E(cmp_imm, 1, 0)
    E(it, "ne")
    E(movs_imm, 3, COL_DIM_W)
    E(movs_imm, 2, 2 * LED_SAVE_IDX)
    E(strh_reg, 3, 5, 2)                     # Save button LED (idx 57) blinks white
    E(b, "lw_exsync")

    a.label("lw_chk_err")
    E(ldrb_w, 2, 0, O_PSAVE_FL_OK)
    E(cmp_imm, 2, 2)
    E(b_cond, "lw_exsync", "ne")
    E(ldr_imm, 2, 0, O_PSAVE_FL_END)
    E(subs_reg, 2, 2, 1)
    E(b_cond, "lw_exsync", "eq")
    E(lsrs_imm, 2, 2, 31)
    E(cmp_imm, 2, 0)
    E(b_cond, "lw_exsync", "ne")
    E(lsrs_imm, 1, 1, 6)
    E(movs_imm, 2, 1)
    E(ands_reg, 1, 2)
    E(movs_imm, 3, COL_RED)
    E(cmp_imm, 1, 0)
    E(it, "ne")
    E(movs_imm, 3, COL_OFF)
    E(movs_imm, 2, 2 * LED_SAVE_IDX)
    E(strh_reg, 3, 5, 2)                     # Save button LED blinks red on SD error

    a.label("lw_exsync")
    # On-Device Drum Resampler UI / LED tick (runs on ALL views including Stock-S1)
    E(movs_imm, 2, 0)                        # in_drum_normal = 0
    E(movs_imm, 3, 0)                        # cur_drum = 0
    imm32(0, CTRL_MGR)
    E(ldr_imm, 1, 0, 0x6C)
    E(cmp_imm, 1, 0)
    E(b_cond, "lw_rsmp_go", "eq")
    E(ldr_imm, 0, 0, 0x2C)
    E(cmp_reg, 1, 0)
    E(b_cond, "lw_rsmp_go", "ne")
    imm32(0, CTRL_MGR)
    E(ldrb_w, 1, 0, 0x152)
    E(subs_imm8, 1, 37)
    E(cmp_imm, 1, 24)
    E(b_cond, "lw_rsmp_go", "hi")
    E(movs_imm, 0, 7)
    E(tst_reg, 1, 0)
    E(b_cond, "lw_rsmp_go", "ne")
    E(movs_imm, 2, 1)                        # in_drum_normal = 1
    E(lsrs_imm, 3, 1, 3)                     # cur_drum = 0..3
    a.label("lw_rsmp_go")
    E(movs_imm, 0, 3)                        # op = 3 (rsmp_ui_tick)
    E(mov_reg, 1, 5)                         # a1 = out_buf
    E(bl, DE_RSMP_EVENT)
    if not stock_s1:
        E(bl, "c_extsrc_dirty_sync")
    E(add_sp_imm, 4)
    E(pop_list, [4, 5], pc=True)

    # ------------------------------------------------------------------
    # c_preset_pad (hooks PRESET_PAD_ENTRY 0x0804D296): 160-slot load, Save->Tap SD write,
    # and v5.2.116 Clear+user-slot delete
    # ------------------------------------------------------------------
    a.label("c_preset_pad")
    E(push_list, [4, 5, 6, 7], lr=True)      # 20B
    E(sub_sp_imm, 4)                         # 24B = 8B aligned
    E(str_sp, 1, 0)                          # [sp, #0] = saved_r1 (0x68/0x69)
    E(mov_reg, 4, 0)                         # r4 = ctx
    E(raw, h(0xB2D2))                        # uxtb r2, r2
    E(mov_reg, 5, 2)                         # r5 = slot
    E(raw, h(0x4667))                        # mov r7, ip
    if stock_s1:
        E(cmp_imm, 1, 0x69)
        E(b_cond, "ppe_stock", "ne")
        E(movs_imm, 6, 1)
    else:
        E(mov_reg, 6, 1)
        E(subs_imm8, 6, 0x68)
        E(cmp_imm, 6, 1)
        E(b_cond, "ppe_stock", "hi")
    # Synth pads fall through to the MOD path; the skip must sit
    # BEFORE the stock tail, which lives directly after the entry test because
    # b_cond reach is only +254 B (the old tail copy was 258 B away).
    E(b, "ppe_main")

    # ppe_stock: non-synth pads replay the patched stock instructions
    # (uxtb r2,r2 was folded into the r5 save; blx ip -> bx ip tail call) and
    # return to stock 0x804D29A with the original r0/r1/r2/ip/lr.
    a.label("ppe_stock")
    E(ldr_sp, 1, 0)                           # restore saved preset id
    E(mov_reg, 0, 4)                          # r0 = ctx for the stock call
    E(mov_reg, 2, 5)                          # r2 = slot
    E(raw, h(0x46BC))                         # mov ip, r7
    E(ldr_sp, 6, 20)                          # saved lr
    E(mov_reg, 14, 6)
    E(add_sp_imm, 4)
    E(pop_list, [4, 5, 6, 7])
    E(add_sp_imm, 4)
    E(raw, h(0x4760))                         # bx ip (tail call into stock store method)

    a.label("ppe_main")
    E(cmp_imm, 5, 160)                        # v5.2.43: expanded from 96 to 160 (pages 0-4)
    E(b_cond, "ppe_oob", "hs")

    E(bl, labels["ensure_init"])             # r0 = RAM_STATE
    E(ldrb_w, 1, 0, O_PSAVE_ARM)
    E(cmp_imm, 1, 0)
    E(b_cond, "ppe_save", "ne")              # Save armed -> write path below

    # v5.2.116: Clear + user preset pad deletes that user slot. Clear is read
    # from the global button object (CTRL_MGR[0x20] -> [+0xC] -> param byte;
    # byte & 3 == 1 means Clear held and Duplicate not). Factory slots and any
    # failed delete fall through to the normal load path.
    imm32(0, CTRL_MGR)
    E(ldr_imm, 1, 0, 0x20)                   # Clear/Dup button object
    E(cmp_imm, 1, 0)
    E(b_cond, "ppe_load", "eq")              # no button object -> normal load
    E(ldr_imm, 0, 1, 0x0C)                   # its param store (v5.2.123: r0,
                                             # not r1 - PARAM_GET takes the
                                             # store in r0; r0 still held
                                             # CTRL_MGR so the stock hook read
                                             # the wrong object and every
                                             # user-slot tap read a stale byte)
    E(cmp_imm, 0, 0)
    E(b_cond, "ppe_load", "eq")              # no param store -> normal load
    E(movs_imm, 1, 0)
    E(bl, PARAM_GET)                         # r0 = store; clobbers r0/r2/r3
    E(cmp_imm, 0, 0)
    E(b_cond, "ppe_load", "eq")
    E(ldrb_imm, 1, 0, 0)
    E(movs_imm, 2, 3)
    E(ands_reg, 1, 2)
    E(cmp_imm, 1, 1)
    E(b_cond, "ppe_load", "ne")              # Clear alone (not Dup, not both)
    E(movs_imm, 1, 85)                       # S2 user slots start at 85
    E(cmp_imm, 6, 0)                         # track (0=S1, 1=S2)
    E(it, "eq")
    E(movs_imm, 1, WARPS_NPRESETS)           # S1 user slots start at 96
    E(cmp_reg, 5, 1)
    E(b_cond, "ppe_load", "lo")              # factory slot -> stock load path
    E(mov_reg, 1, 6)                         # r1 = track (v5.2.122: the range
                                             # check above leaves the 64/85
                                             # threshold in r1; the engine
                                             # rejects track>1 outright)
    E(movs_imm, 0, 4)                        # op = 4 (DELETE)
    E(mov_reg, 2, 5)                         # r2 = slot
    E(bl, DE_SD_OP)                          # r0 = 0 OK, !=0 failed
    E(cmp_imm, 0, 0)
    E(b_cond, "ppe_load", "ne")              # delete failed -> stock load path
    E(movs_imm, 1, 2)                        # deleted -> red "deleted" flash
    E(b, "ppe_flash")

    a.label("ppe_save")
    # Save Armed: disarm, write slot into current native pack, then flash
    # green (600 ms) on success or red (600 ms) if the SD write failed.
    E(movs_imm, 1, 0)
    E(strb_w, 1, 0, O_PSAVE_ARM)
    E(movs_imm, 0, 1)                        # op = 1 (SAVE)
    E(mov_reg, 1, 6)                         # track (0 or 1)
    E(mov_reg, 2, 5)                         # slot
    E(bl, DE_SD_OP)                          # r0 = 0 OK, !=0 error (clobbers r0-r3)
    E(movs_imm, 3, 1)                        # green on success (set after the call)
    E(cmp_imm, 0, 0)
    E(it, "ne")
    E(movs_imm, 3, 2)                        # SD error -> red
    E(mov_reg, 1, 3)                         # r1 = flash color
    # fall through into ppe_flash (save green/red flash -> ppe_oob r0=0)

    a.label("ppe_flash")
    # v5.2.116 shared result flash: r1 = color code (2 red, 1 green),
    # r4 = ctx, r5 = slot, r6 = track. Force telemetry so the slot LED
    # task picks up the flash state.
    imm32(2, RAM_STATE)
    E(strb_w, 1, 2, O_PSAVE_FL_OK)
    E(strb_w, 6, 2, O_PSAVE_FL_TRK)
    E(strb_w, 5, 2, O_PSAVE_FL_SLOT)
    imm32(3, HAL_TICK_ADDR)
    E(ldr_imm, 3, 3, 0)
    E(movs_imm, 1, 150)                      # 150 * 4 = 600 ms
    E(lsls_imm, 1, 1, 2)
    E(adds_reg, 3, 3, 1)
    E(str_imm, 3, 2, O_PSAVE_FL_END)
    E(movs_imm, 1, 1)
    E(strb_w, 1, 2, O_TELEM_REQ)
    E(b, "ppe_oob")                          # swallow cleanly (r0=0 at stock cbz)

    a.label("ppe_load")
    E(movs_imm, 0, 2)                        # op = 2 (load pack/legacy user record or factory ROM)
    E(mov_reg, 1, 6)
    E(mov_reg, 2, 5)
    E(bl, DE_SD_OP)
    E(cmp_imm, 0, 0)
    E(b_cond, "ppe_oob", "ne")               # empty user slot -> ignore cleanly
    imm32(1, RAM_STATE)
    E(adds_reg, 1, 1, 6)
    E(strb_imm, 5, 1, O_S1_PRESET)
    E(ldr_sp, 1, 0)
    E(mov_reg, 0, 4)
    E(mov_reg, 2, 5)
    E(cmp_imm, 2, 64)
    E(it, "hs")
    E(movs_imm, 2, 0)                        # clamp stock bank index to 0..63 on user slots
    E(raw, h(0x46BC))                        # mov ip, r7
    E(raw, h(0x47E0))                        # blx ip
    E(movs_imm, 0, 1)
    E(add_sp_imm, 4)
    E(pop_list, [4, 5, 6, 7], pc=True)

    a.label("ppe_oob")
    E(movs_imm, 0, 0)
    E(add_sp_imm, 4)
    E(pop_list, [4, 5, 6, 7], pc=True)

    # ------------------------------------------------------------------
    # c_preset_leds (SP_VT[7] 0x0805ACB8): Pure 96-slot preset/kit grid w/ Cyan/Yellow user slots
    # ------------------------------------------------------------------
    a.label("c_preset_leds")
    E(push_list, [4, 5, 6, 7], lr=True)      # 20B
    E(sub_sp_imm, 12)                        # 32B = 8B aligned
    E(mov_reg, 4, 0)                         # r4 = view
    E(ldr_imm, 5, 4, 4)
    E(ldr_imm, 5, 5, 0)                      # r5 = leds32
    # Correct track detection: read CTRL_MGR[0x152] = 9*track + subview
    imm32(6, CTRL_MGR)
    E(ldrb_w, 6, 6, 0x152)                   # r6 = S_CUR
    E(cmp_imm, 6, 8)
    E(b_cond, "plx_exit" if stock_s1 else "plx_s1", "ls")  # 0..8 -> Synth 1 (stock passes through)
    E(cmp_imm, 6, 17)
    E(b_cond, "plx_s2", "ls")                # 9..17 -> Synth 2 (track 1)
    E(b, "plx_exit")                        # Not a synth track
    a.label("plx_s1")
    E(movs_imm, 6, 0)
    E(b, "plx_track_ok")
    a.label("plx_s2")
    E(movs_imm, 6, 1)
    a.label("plx_track_ok")

    E(ldr_imm, 0, 4, 0x20)
    E(cmp_imm, 0, 0)
    E(b_cond, "plx_exit", "eq")
    E(movs_imm, 1, 0)
    E(bl, PARAM_GET)
    E(cmp_imm, 0, 0)
    E(b_cond, "plx_exit", "eq")
    E(ldrb_imm, 7, 0, 0)
    E(lsls_imm, 7, 7, 5)                     # r7 = page * 32

    E(bl, labels["ensure_init"])             # r0 = RAM_STATE
    E(adds_reg, 1, 0, 6)
    E(ldrb_imm, 0, 1, O_S1_PRESET)
    E(str_sp, 0, 0)                          # [sp, #0] = active_slot

    E(movs_imm, 0, 0)
    E(movs_imm, 1, 0)
    E(movs_imm, 2, 0)
    E(bl, DE_SD_OP)                          # lazy SD scan once per boot

    E(movs_imm, 4, 0)                        # r4 = pad (0..31)
    a.label("plx_loop")
    E(adds_reg, 0, 7, 4)
    E(str_sp, 0, 8)                          # [sp, #8] = idx
    E(cmp_imm, 0, 160)                       # v5.2.43: expanded from 96 to 160 (pages 0-4)
    E(b_cond, "plx_off", "hs")

    E(mov_reg, 2, 0)
    E(mov_reg, 1, 6)
    E(movs_imm, 0, 3)                        # op = 3 (is_user_saved)
    E(bl, DE_SD_OP)
    E(cmp_imm, 0, 0)
    E(b_cond, "plx_rom", "eq")
    E(movs_imm, 3, COL_CYAN)                 # Saved S1 preset -> Cyan
    E(cmp_imm, 6, 0)
    E(it, "ne")
    E(movs_imm, 3, COL_YELLOW)               # Saved S2 kit -> Yellow
    E(b, "plx_act")

    a.label("plx_rom")
    E(movs_imm, 2, WARPS_NPRESETS)
    E(cmp_imm, 6, 0)
    E(it, "ne")
    E(movs_imm, 2, LXR_NKITS)
    E(ldr_sp, 0, 8)
    E(cmp_reg, 0, 2)
    E(b_cond, "plx_empty", "hs")
    E(movs_imm, 3, 0x32)
    E(cmp_imm, 6, 0)
    E(it, "ne")
    E(movs_imm, 3, 0x20)

    a.label("plx_act")
    E(ldr_sp, 0, 8)
    E(ldr_sp, 1, 0)
    E(cmp_reg, 0, 1)
    E(it, "eq")
    E(movs_imm, 3, COL_WHITE)
    E(b, "plx_chk_flash")

    a.label("plx_empty")
    E(movs_imm, 3, COL_OFF)

    a.label("plx_chk_flash")
    # Check active save/error flash animation on this pad
    imm32(1, RAM_STATE)
    E(ldrb_w, 2, 1, O_PSAVE_FL_OK)
    E(cmp_imm, 2, 0)
    E(b_cond, "plx_put", "eq")
    E(ldrb_w, 0, 1, O_PSAVE_FL_TRK)
    E(cmp_reg, 0, 6)
    E(b_cond, "plx_put", "ne")
    E(ldrb_w, 0, 1, O_PSAVE_FL_SLOT)
    E(ldr_sp, 2, 8)
    E(cmp_reg, 0, 2)
    E(b_cond, "plx_put", "ne")
    imm32(0, HAL_TICK_ADDR)
    E(ldr_imm, 0, 0, 0)
    E(ldr_imm, 2, 1, O_PSAVE_FL_END)
    E(subs_reg, 2, 2, 0)
    E(b_cond, "plx_fl_end", "eq")
    E(lsrs_imm, 2, 2, 31)
    E(cmp_imm, 2, 0)
    E(b_cond, "plx_fl_end", "ne")
    E(lsrs_imm, 0, 0, 6)
    E(movs_imm, 2, 1)
    E(ands_reg, 0, 2)
    E(ldrb_w, 2, 1, O_PSAVE_FL_OK)
    E(cmp_imm, 2, 2)
    E(b_cond, "plx_fl_err", "eq")
    E(movs_imm, 3, COL_WHITE)
    E(cmp_imm, 0, 0)
    E(b_cond, "plx_put", "eq")
    E(movs_imm, 3, COL_CYAN)
    E(cmp_imm, 6, 0)
    E(it, "ne")
    E(movs_imm, 3, COL_YELLOW)
    E(b, "plx_put")

    a.label("plx_fl_err")
    E(movs_imm, 3, COL_RED)
    E(cmp_imm, 0, 0)
    E(it, "ne")
    E(movs_imm, 3, COL_OFF)
    E(b, "plx_put")

    a.label("plx_fl_end")
    E(movs_imm, 0, 0)
    E(strb_w, 0, 1, O_PSAVE_FL_OK)
    E(b, "plx_put")

    a.label("plx_off")
    E(movs_imm, 3, COL_OFF)

    a.label("plx_put")
    E(lsls_imm, 1, 4, 1)
    E(strh_reg, 3, 5, 1)
    E(adds_imm8, 4, 1)
    E(cmp_imm, 4, 32)
    E(b_cond, "plx_loop", "lo")

    a.label("plx_exit")
    E(mov_reg, 0, 5)
    E(add_sp_imm, 12)
    E(pop_list, [4, 5, 6, 7], pc=True)

    # ------------------------------------------------------------------
    # c_btn_save (hooks BTN_PRESS_ENTRY 0x08033320): Shift+Save arms preset-to-pack save in Preset View
    # ------------------------------------------------------------------
    a.label("c_btn_save")
    E(cmp_imm, 0, 0)
    E(b_cond, "bs_stock", "eq")
    E(push_list, [0, 1, 2], lr=True)         # 16B = 8B aligned
    E(sub_sp_imm, 8)                         # Keep alignment and preserve caller r3 across view checks/helpers
    E(str_sp, 3, 4)                          # [sp, #4] = original caller r3
    E(cmp_imm, 1, BTN_REC_ID)
    E(b_cond, "bs_not_rec", "ne")
    # Record button (btn 16): long-press in Normal Drum view starts 4-beat count-in resample;
    # pressing again stops/cancels. Short press replays through stock on release.
    E(bl, labels["ensure_init"])
    E(ldr_sp, 0, 8)                          # r0 = orig mgr
    E(bl, labels["get_shift"])               # r0 = shift (0/1)
    E(str_sp, 0, 0)                          # [sp, #0] = shift
    E(ldr_sp, 0, 8)                          # r0 = mgr
    E(movs_imm, 3, 0)                        # drum_view_info = 0
    E(ldr_imm, 1, 0, 0x6C)
    E(cmp_imm, 1, 0)
    E(b_cond, "bs_rec_call", "eq")
    E(ldr_imm, 2, 0, 0x2C)
    E(cmp_reg, 1, 2)
    E(b_cond, "bs_rec_call", "ne")
    E(ldrb_w, 1, 0, 0x152)
    E(subs_imm8, 1, 37)
    E(cmp_imm, 1, 24)
    E(b_cond, "bs_rec_call", "hi")
    E(movs_imm, 2, 7)
    E(tst_reg, 1, 2)
    E(b_cond, "bs_rec_call", "ne")
    E(lsrs_imm, 3, 1, 3)
    E(movs_imm, 2, 0x80)
    E(orrs_reg, 3, 2)                        # r3 = 0x80 | drum
    a.label("bs_rec_call")
    E(ldr_sp, 1, 8)                          # a1 = mgr
    E(ldr_sp, 2, 0)                          # a2 = shift
    E(movs_imm, 0, 0)                        # op = 0 (BTN_PRESS Record)
    E(bl, DE_RSMP_EVENT)
    E(cmp_imm, 0, 0)
    E(b_cond, "bs_rec_swal", "ne")
    E(ldr_sp, 3, 4)
    E(add_sp_imm, 8)
    E(raw, popw([0, 1, 2], lr=True))
    E(b, "bs_stock")
    a.label("bs_rec_swal")
    E(ldr_sp, 3, 4)
    E(add_sp_imm, 8)
    E(pop_list, [0, 1, 2], pc=True)

    a.label("bs_not_rec")
    E(ldr_imm, 2, 0, 0x6C)
    imm32(3, CONT_OBJ)
    E(cmp_reg, 2, 3)
    E(b_cond, "bs_pass", "ne")
    E(ldrb_w, 2, 0, 0x152)
    if not stock_s1:
        E(cmp_imm, 2, S1_PRESET_SUB)
        E(b_cond, "bs_in_pv", "eq")
    E(cmp_imm, 2, 9)
    E(b_cond, "bs_pass", "ne")

    a.label("bs_in_pv")
    E(cmp_imm, 1, BTN_SAVE_ID)
    E(b_cond, "bs_other_btn", "ne")
    E(bl, labels["get_shift"])
    E(cmp_imm, 0, 0)
    E(b_cond, "bs_clr_pass", "eq")           # Plain Save passes through to stock Project Save
    E(bl, labels["ensure_init"])             # r0 = RAM_STATE
    E(ldrb_w, 1, 0, O_PSAVE_ARM)
    E(movs_imm, 2, 1)
    E(eors_reg, 1, 2)
    E(strb_w, 1, 0, O_PSAVE_ARM)
    E(strb_w, 2, 0, O_TELEM_REQ)
    E(ldr_sp, 3, 4)
    E(add_sp_imm, 8)
    E(pop_list, [0, 1, 2], pc=True)          # Swallow Save press in Preset View

    a.label("bs_other_btn")
    E(cmp_imm, 1, 19)                        # Keep armed across Octave DN/UP
    E(b_cond, "bs_pass", "eq")
    E(cmp_imm, 1, 20)
    E(b_cond, "bs_pass", "eq")
    a.label("bs_clr_pass")
    imm32(0, RAM_STATE)
    E(ldr_imm, 1, 0, O_MAGIC)
    imm32(2, MAGIC)
    E(cmp_reg, 1, 2)
    E(b_cond, "bs_pass", "ne")
    E(ldrb_w, 1, 0, O_PSAVE_ARM)
    E(cmp_imm, 1, 0)
    E(b_cond, "bs_pass", "eq")
    E(movs_imm, 1, 0)
    E(strb_w, 1, 0, O_PSAVE_ARM)
    E(movs_imm, 1, 1)
    E(strb_w, 1, 0, O_TELEM_REQ)

    a.label("bs_pass")
    E(ldr_sp, 3, 4)                          # Restore stock button-handler argument
    E(add_sp_imm, 8)
    E(raw, popw([0, 1, 2], lr=True))
    a.label("bs_stock")
    E(push_list, [3, 4, 5], lr=True)
    E(mov_reg, 4, 0)
    E(b_w, BTN_PRESS_CONT)

    # ------------------------------------------------------------------
    # c_storage_ext (hooks STORAGE_SW_SITE 0x08022B1C): Storage Task FatFs bridge
    # ------------------------------------------------------------------
    a.label("c_storage_ext")
    E(ldrb_imm, 0, 5, 0)
    E(cmp_imm, 0, 0x57)
    E(b_cond, "stx_stock", "ne")
    E(mov_reg, 0, 5)
    E(adds_imm8, 0, 4)
    E(bl, DE_SD_EXEC)
    E(mov_reg, 6, 0)
    E(b_w, STORAGE_SW_DONE)
    a.label("stx_stock")
    E(cmp_imm, 0, 0x0A)
    E(b_cond, "stx_skip", "hi")
    E(b_w, STORAGE_SW_TBH)
    a.label("stx_skip")
    E(b_w, STORAGE_SW_SKIP)

    # Components rewrites synth banks in the stock pack file protocol. Keep
    # our records in each patch's unused 172-byte tail around those writes.
    a.label("c_pack_write_start")
    E(raw, pushw([0, 1, 2, 3, 4], lr=True))
    E(mov_reg, 1, 0)
    E(movs_imm, 0, 0)                        # capture existing patch tails
    E(bl, DE_PACK_OP)
    E(raw, popw([0, 1, 2, 3, 4], lr=True))
    E(b_w, PACK_DEL_FN)                      # stock delete at start of write

    a.label("c_pack_item_del")
    E(raw, pushw([4, 5, 6, 7], lr=True))
    E(sub_sp_imm, 4)                         # 24B total, keep the stack aligned
    E(mov_reg, 4, 0)                         # keep the item descriptor
    E(mov_reg, 1, 0)
    E(movs_imm, 0, 0)
    E(bl, DE_PACK_OP)
    E(mov_reg, 0, 4)
    E(movs_imm, 1, 0)
    E(movs_imm, 2, 0)
    E(bl, PACK_DEL_FN)
    E(mov_reg, 5, 0)                         # stock delete result
    E(cmp_imm, 5, 0)
    E(b_cond, "pdi_done", "ne")
    E(movs_imm, 0, 2)                        # restore retained patch tails
    E(mov_reg, 1, 4)
    E(bl, DE_PACK_OP)
    a.label("pdi_done")
    E(mov_reg, 0, 5)
    E(add_sp_imm, 4)
    E(raw, popw([4, 5, 6, 7], pc=True))

    a.label("c_pack_write_end")
    E(push_list, [4, 5, 6], lr=True)         # 16B and aligned
    E(mov_reg, 4, 0)                         # preserve protocol object
    E(bl, PACK_END_FN)                       # finish stock Components write
    E(mov_reg, 5, 0)
    E(movs_imm, 0, 1)                        # restore any tails omitted by host
    E(mov_reg, 1, 4)
    E(bl, DE_PACK_OP)
    E(mov_reg, 0, 5)
    E(pop_list, [4, 5, 6], pc=True)

    # ------------------------------------------------------------------
    # c_proj_save (hooks PROJ_SAVE_CALL 0x0802FE5E): Append WL51 tail to session record
    # ------------------------------------------------------------------
    a.label("c_proj_save")
    E(push_list, [0, 1, 2, 3, 4], lr=True)   # Preserve all stock call arguments; 24B aligned
    # PROJ_SAVE_CALL's r0 is a transient save-context argument, not the global
    # session object. Circuit Hacks reads the session through SESSION_OBJ.
    imm32(4, SESSION_OBJ)
    E(ldr_imm, 4, 4, 0x14)
    E(cmp_imm, 4, 0)
    E(b_cond, "psv_skip", "eq")
    E(bl, labels["ensure_init"])
    imm32(0, SESSION_TAIL_OFF)
    E(adds_reg, 0, 4, 0)
    E(bl, DE_PROJ_SAVE)
    a.label("psv_skip")
    E(raw, popw([0, 1, 2, 3, 4], lr=True))
    E(b_w, PROJ_SAVE_FN)

    # ------------------------------------------------------------------
    # c_proj_load (hooks PROJ_LOAD_END 0x0802F5B8): Restore WL51 tail on project load
    # ------------------------------------------------------------------
    a.label("c_proj_load")
    E(bl, labels["ensure_init"])
    E(movs_imm, 1, 0)
    E(strb_w, 1, 0, O_PSAVE_ARM)
    E(strb_w, 1, 0, O_PSAVE_FL_OK)
    E(strb_w, 1, 0, O_PFX_HELD)
    E(strb_w, 1, 0, O_PFX_LATCH)
    E(strb_w, 1, 0, O_PFX_TIME)
    E(strh_imm, 1, 0, O_S2_MUTE)
    E(strh_imm, 1, 0, O_S2_MSWAL)
    E(movs_imm, 1, 0xFF)
    E(strb_w, 1, 0, O_PREV_EXTSRC)
    E(movs_imm, 1, 2)
    E(strb_imm, 1, 0, O_S1_OCT_POS)          # reset S1 octave ladder echo to centered middle
    imm32(1, SESSION_OBJ)
    E(ldr_imm, 0, 1, 0x14)
    E(cmp_imm, 0, 0)
    E(b_cond, "pld_call", "eq")
    imm32(1, SESSION_TAIL_OFF)
    E(adds_reg, 0, 0, 1)
    a.label("pld_call")
    E(bl, DE_PROJ_LOAD)
    E(raw, bytes.fromhex("bde8f18f"))        # stock pop.w {r0, r4..r11, pc}

    # ------------------------------------------------------------------
    # c_proj_new (hooks PROJ_NEW_END 0x0802F5FA): Reset WL51 state on New Project
    # ------------------------------------------------------------------
    a.label("c_proj_new")
    E(push_list, [0, 1, 2, 3, 4], lr=True)   # 24B = 8B aligned
    E(bl, labels["ensure_init"])
    E(movs_imm, 1, 0)
    E(strb_w, 1, 0, O_PSAVE_ARM)
    E(strb_w, 1, 0, O_PSAVE_FL_OK)
    E(strb_w, 1, 0, O_PFX_HELD)
    E(strb_w, 1, 0, O_PFX_LATCH)
    E(strb_w, 1, 0, O_PFX_TIME)
    E(strh_imm, 1, 0, O_S2_MUTE)
    E(strh_imm, 1, 0, O_S2_MSWAL)
    E(movs_imm, 1, 0xFF)
    E(strb_w, 1, 0, O_PREV_EXTSRC)
    E(movs_imm, 1, 2)
    E(strb_imm, 1, 0, O_S1_OCT_POS)          # reset S1 octave ladder echo to centered middle
    imm32(1, SESSION_OBJ)
    E(ldr_imm, 4, 1, 0x14)
    E(cmp_imm, 4, 0)
    E(b_cond, "pnew_rst", "eq")
    imm32(1, SESSION_TAIL_OFF)
    E(adds_reg, 4, 4, 1)
    E(movs_imm, 0, 0)
    E(str_imm, 0, 4, 0)                      # Clear WL51 header in session tail
    a.label("pnew_rst")
    E(movs_imm, 0, 0)
    E(bl, DE_PROJ_LOAD)
    E(raw, popw([0, 1, 2, 3, 4], lr=True))
    E(b_w, PROJ_NEW_TAIL)

    # ------------------------------------------------------------------
    # c_sysex_rx (hooks SYSEX_RX_ENTRY 0x0801EB30): USB-MIDI telemetry & bidirectional control
    # ------------------------------------------------------------------
    a.label("c_sysex_rx")
    E(cmp_imm, 0, 0)
    E(b_cond, "srx_stock", "ne")
    E(cmp_imm, 1, 0)
    E(b_cond, "srx_stock", "eq")
    E(push_list, [0, 1, 2, 3, 4], lr=True)   # 24B = 8B aligned
    E(ldr_imm, 4, 1, 0)                      # buf
    E(cmp_imm, 4, 0)
    E(b_cond, "srx_pass", "eq")
    E(ldr_imm, 3, 1, 4)                      # len
    E(cmp_imm, 3, 6)
    E(b_cond, "srx_pass", "lo")
    E(ldrb_imm, 2, 4, 0)
    E(cmp_imm, 2, 0xF0)
    E(b_cond, "srx_pass", "ne")
    E(ldrb_imm, 2, 4, 1)
    E(cmp_imm, 2, 0x7D)
    E(b_cond, "srx_pass", "ne")
    E(mov_reg, 0, 4)
    E(ldr_imm, 1, 1, 4)                      # len
    E(bl, DE_TELEM_RX)
    E(cmp_imm, 0, 0)
    E(b_cond, "srx_pass", "eq")
    E(pop_list, [0, 1, 2, 3, 4], pc=True)
    a.label("srx_pass")
    E(raw, popw([0, 1, 2, 3, 4], lr=True))
    a.label("srx_stock")
    E(raw, bytes.fromhex("2de9f041"))        # stock push.w {r4, r5, r6, r7, r8, lr}
    E(b_w, SYSEX_RX_CONT)

    # ------------------------------------------------------------------
    # c_led_loop1 (hooks LED_LOOP1_HOOK 0x08034266): brightness ladder for
    # tagged codes in converter loop 1 (code-buffer indices 0..59)
    # ------------------------------------------------------------------
    # The S1 octave ladder (c_s1_note_leds) writes tagged codes
    # 0x8000|bright<<8|palette into indices 16/24. Stock loop 1 indexed the
    # palette table with the whole 16-bit code -> OOB reads -> white/garbage.
    # Hook intercepts the table load (r0=code, r2=table base live at entry;
    # r4=idx, r5=0x8d00, r6=buf, r9=sb, r11=fp live; r3/r7/r12 free):
    #   untagged (high byte < 0x80) -> stock ldr + stock path, restoring the
    #       r1=2 PARAM_GET idx arg the stock set at 0x8034264
    #   tagged -> r8 = stock-scaled table[palette] at ladder brightness
    # The scaler rewrites [r0] in place (never scale the RAM table) and
    # clobbers r0/r1/r2/r3 but preserves r4..r11 (push/pop {r4,r5,r6}), so
    # the word copy rides on a 4-byte stack scratch and r8 carries it back.
    a.label("c_led_loop1")
    E(lsrs_imm, 1, 0, 8)                   # r1 = code >> 8
    E(cmp_imm, 1, 0x80)
    E(b_cond, "cl1_stock", "lo")           # untagged -> stock path
    E(movs_imm, 7, 0xFF)
    E(ands_reg, 7, 0)                      # r7 = palette
    E(movs_imm, 3, 0x7F)
    E(ands_reg, 1, 3)                      # r1 = brightness 0..127
    E(raw, bytes.fromhex("52f82730"))      # ldr.w r3, [r2, r7, lsl #2] — table word
    E(sub_sp_imm, 8)
    E(str_sp, 3, 0)                        # scratch copy (scaler rewrites [r0])
    E(mov_reg, 0, 13)                      # r0 = sp
    E(bl, LED_SCALER)                      # scale in place; preserves r4..r11
    E(ldr_sp, 3, 0)
    E(add_sp_imm, 8)
    E(mov_reg, 8, 3)                       # r8 = scaled word; loop tail stores r8
    E(b_w, LED_LOOP1_TAIL)
    a.label("cl1_stock")
    E(movs_imm, 1, 2)                      # r1 = 2 — stock PARAM_GET idx arg
    E(raw, bytes.fromhex("52f82080"))      # stock ldr r8, [r2, r0, lsl #2]
    E(b_w, LED_LOOP1_STK)

    # ------------------------------------------------------------------
    # FX Page One-Pad Master Performance FX (FX_VIEW vtable 0x0805A6E0, pads 25..31)
    # ------------------------------------------------------------------
    a.label("c_fx_pad_press")
    E(cmp_imm, 1, 25)
    E(b_cond, "fxp_stock", "lo")
    E(cmp_imm, 1, 31)
    E(b_cond, "fxp_stock", "hi")
    E(b, "fxp_perf")
    a.label("fxp_stock")
    E(b_w, FX_PAD_STOCK)

    a.label("fxp_perf")
    E(push_list, [4, 5, 6], lr=True)         # 16B = 8B aligned
    E(mov_reg, 4, 1)
    E(subs_imm8, 4, 25)                      # r4 = fx_idx (0..6)
    E(movs_imm, 5, 1)
    E(lsls_reg, 5, 4)                        # r5 = 1 << fx_idx
    E(bl, labels["ensure_init"])
    E(mov_reg, 6, 0)                         # r6 = RAM_STATE
    imm32(0, CTRL_MGR)
    E(bl, labels["get_shift"])               # r0 = 0 or 1
    E(ldrb_w, 1, 6, O_PFX_LATCH)
    E(cmp_imm, 0, 0)
    E(b_cond, "fxp_moment", "eq")

    # Shift + Pad: toggle latch (time-domain mutual exclusion, stacks cleanly with Filter/Gate/Crush)
    E(tst_reg, 1, 5)
    E(b_cond, "fxp_latch_off", "ne")
    E(cmp_imm, 4, 3)
    E(b_cond, "fxp_set_l", "hi")
    E(cmp_imm, 4, 2)
    E(b_cond, "fxp_l_rep", "lo")
    E(movs_imm, 2, 0x0F)
    E(bics_reg, 1, 2)
    E(b, "fxp_l_time")
    a.label("fxp_l_rep")
    E(movs_imm, 2, 0x0C)
    E(bics_reg, 1, 2)
    a.label("fxp_l_time")
    E(mov_reg, 2, 4)
    E(adds_imm8, 2, 1)
    E(strb_w, 2, 6, O_PFX_TIME)
    a.label("fxp_set_l")
    E(orrs_reg, 1, 5)
    E(strb_w, 1, 6, O_PFX_LATCH)
    E(pop_list, [4, 5, 6], pc=True)

    a.label("fxp_latch_off")
    E(bics_reg, 1, 5)
    E(strb_w, 1, 6, O_PFX_LATCH)
    E(ldrb_w, 2, 6, O_PFX_HELD)
    E(bics_reg, 2, 5)
    E(strb_w, 2, 6, O_PFX_HELD)
    E(pop_list, [4, 5, 6], pc=True)

    a.label("fxp_moment")
    # Plain Pad: quick-unlatch if currently latched; otherwise engage momentary hold
    E(tst_reg, 1, 5)
    E(b_cond, "fxp_latch_off", "ne")
    E(ldrb_w, 2, 6, O_PFX_HELD)
    E(orrs_reg, 2, 5)
    E(strb_w, 2, 6, O_PFX_HELD)
    E(cmp_imm, 4, 3)
    E(b_cond, "fxp_done", "hi")
    E(mov_reg, 2, 4)
    E(adds_imm8, 2, 1)
    E(strb_w, 2, 6, O_PFX_TIME)
    a.label("fxp_done")
    E(pop_list, [4, 5, 6], pc=True)

    a.label("c_fx_pad_rel")
    E(cmp_imm, 1, 25)
    E(b_cond, "fxr_ret", "lo")
    E(cmp_imm, 1, 31)
    E(b_cond, "fxr_ret", "hi")
    imm32(0, RAM_STATE)
    E(ldr_imm, 2, 0, O_MAGIC)
    imm32(3, MAGIC)
    E(cmp_reg, 2, 3)
    E(b_cond, "fxr_ret", "ne")
    E(subs_imm8, 1, 25)
    E(movs_imm, 2, 1)
    E(lsls_reg, 2, 1)
    E(ldrb_w, 3, 0, O_PFX_HELD)
    E(bics_reg, 3, 2)
    E(strb_w, 3, 0, O_PFX_HELD)
    a.label("fxr_ret")
    E(bx_lr)

    a.label("c_fx_leds")
    E(push_list, [4, 5, 6, 7], lr=True)      # 20B
    E(sub_sp_imm, 4)                         # 24B = 8B aligned
    E(bl, FX_LEDS_STOCK)                     # r0 = out_buf
    E(mov_reg, 4, 0)                         # r4 = out_buf
    imm32(0, RAM_STATE)
    E(ldr_imm, 1, 0, O_MAGIC)
    imm32(2, MAGIC)
    E(cmp_reg, 1, 2)
    E(b_cond, "fxl_ret", "ne")
    E(ldrb_w, 5, 0, O_PFX_HELD)
    E(ldrb_w, 6, 0, O_PFX_LATCH)
    imm32(1, HAL_TICK_ADDR)
    E(ldr_imm, 1, 1, 0)
    E(lsrs_imm, 1, 1, 8)
    E(movs_imm, 2, 1)
    E(ands_reg, 1, 2)
    E(movs_imm, 7, 0xFF)
    E(cmp_imm, 1, 0)
    E(it, "eq")
    E(movs_imm, 7, 0xC8)
    E(lsls_imm, 7, 7, 8)                     # r7 = 0xFF00 or 0xC800 latch pulse
    imm32(2, t_pfx_cols)
    E(movs_imm, 0, 0)                        # idx = 0..6
    a.label("fxl_lp")
    E(ldrb_reg, 3, 2, 0)                     # r3 = palette byte
    E(movs_imm, 1, 1)
    E(lsls_reg, 1, 0)                        # r1 = 1 << idx
    E(tst_reg, 5, 1)
    E(b_cond, "fxl_held", "ne")
    E(tst_reg, 6, 1)
    E(b_cond, "fxl_latch", "ne")
    E(movw, 1, 0x9200)                       # dim colored idle
    E(orrs_reg, 3, 1)
    E(b, "fxl_wr")
    a.label("fxl_held")
    E(movs_imm, 3, COL_WHITE)
    E(b, "fxl_wr")
    a.label("fxl_latch")
    E(orrs_reg, 3, 7)
    a.label("fxl_wr")
    E(mov_reg, 1, 0)
    E(adds_imm8, 1, 25)
    E(lsls_imm, 1, 1, 1)
    E(strh_reg, 3, 4, 1)
    E(adds_imm8, 0, 1)
    E(cmp_imm, 0, 7)
    E(b_cond, "fxl_lp", "lo")
    a.label("fxl_ret")
    E(mov_reg, 0, 4)
    E(add_sp_imm, 4)
    E(pop_list, [4, 5, 6, 7], pc=True)

    if stock_s1:
        # Track-guarded Synth Preset View gates: Synth 1 (S_CUR 0..8) keeps 100% stock
        # pack/SD bit-1 checks & 4-page ceiling, while Synth 2 LXR-02 gets 5 pages (0..4)
        # and works with or without an SD card.
        def _sp_b1_guard(name: str, skip_target: int, cont_target: int):
            a.label(name)
            imm32(0, CTRL_MGR)
            E(ldrb_w, 0, 0, 0x152)
            E(subs_imm8, 0, 9)
            E(cmp_imm, 0, 8)
            E(b_cond, f"{name}_cont", "ls")
            E(lsls_imm, 1, 2, 0x1E)
            E(b_cond, f"{name}_cont", "mi")
            E(b_w, skip_target)
            a.label(f"{name}_cont")
            E(b_w, cont_target)

        _sp_b1_guard("c_sp_press_b1",  0x0804D2DC, 0x0804D25E)
        _sp_b1_guard("c_sp_pg_led_b1", 0x0804F8A6, 0x0804F83E)
        _sp_b1_guard("c_sp_pg_dn_b1",  0x0804F8F6, 0x0804F8EC)
        _sp_b1_guard("c_sp_pg_up_b1",  0x0804F914, 0x0804F90A)

        a.label("c_sp_press_same")           # preserves r0, r1 for cmp r1, r0
        imm32(3, CTRL_MGR)
        E(ldrb_w, 3, 3, 0x152)
        E(subs_imm8, 3, 9)
        E(cmp_imm, 3, 8)
        E(b_cond, "sps_cont", "ls")
        E(cmp_reg, 1, 0)
        E(b_cond, "sps_cont", "ne")
        E(b_w, 0x0804D29C)
        a.label("sps_cont")
        E(b_w, 0x0804D27C)

        a.label("c_sp_pg_max")               # r1 = cur_page -> r0 = next_page (3 for S1, 4 for S2)
        imm32(3, CTRL_MGR)
        E(ldrb_w, 3, 3, 0x152)
        E(subs_imm8, 3, 9)
        E(cmp_imm, 3, 8)
        E(b_cond, "spm_s2", "ls")
        E(movs_imm, 2, 3)
        E(b, "spm_cmp")
        a.label("spm_s2")
        E(movs_imm, 2, 4)
        a.label("spm_cmp")
        E(cmp_reg, 1, 2)
        E(mov_reg, 0, 1)
        E(b_cond, "spm_done", "eq")
        E(adds_imm8, 0, 1)
        E(raw, h(0xB2C0))                    # uxtb r0, r0
        a.label("spm_done")
        E(bx_lr)

    # ------------------------------------------------------------------
    # Drum 1..4 Bottom-Row Controls (K1 Vol, K3 Start, K5 End) +
    # Synth 1/2 Macro Knob Motion Sequencing (Rec+Play, Step Locks, Clear+Knob)
    # ------------------------------------------------------------------
    a.label("c_knob_drum")
    E(cmp_imm, 1, 7)
    E(b_cond, "kd_enter", "ls")
    E(b_w, labels["c_knob"])                # knob_id >= 8 -> base c_knob -> KNOB_CONT
    a.label("kd_enter")
    E(push_list, [4, 5, 6, 7], lr=True)      # 20B
    E(sub_sp_imm, 12)                        # 32B total (8-byte aligned)
    E(mov_reg, 4, 0)                         # r4 = mgr
    E(mov_reg, 5, 1)                         # r5 = knob_id (0..7)
    E(mov_reg, 6, 2)                         # r6 = delta

    # 1. Drum 1..4 bottom-row path (K1=0, K3=2, K5=4)
    E(cmp_imm, 5, 0)
    E(b_cond, "kd_chk_dview", "eq")
    E(cmp_imm, 5, 2)
    E(b_cond, "kd_chk_dview", "eq")
    E(cmp_imm, 5, 4)
    E(b_cond, "kd_chk_synth", "ne")
    a.label("kd_chk_dview")
    imm32(0, CTRL_MGR)
    E(ldr_imm, 1, 0, 0x6C)                   # cur_view
    E(cmp_imm, 1, 0)
    E(b_cond, "kd_chk_synth", "eq")
    E(ldr_imm, 2, 0, 0x2C)                   # track_view
    E(cmp_reg, 1, 2)
    E(b_cond, "kd_chk_synth", "ne")
    E(ldrb_w, 1, 0, 0x152)                   # subview
    E(subs_imm8, 1, 36)                      # Drum 1..4 == 36..67 -> 0..31
    E(cmp_imm, 1, 31)
    E(b_cond, "kd_chk_synth", "hi")
    E(lsrs_imm, 1, 1, 3)                     # 0..3
    E(adds_imm8, 1, 4)                       # drum_trk = 4..7
    E(str_sp, 1, 0)                          # stash drum_trk across ensure_init + get_shift
    E(bl, labels["ensure_init"])
    E(mov_reg, 0, 4)
    E(bl, labels["get_shift"])               # r0 = shift (0/1)
    E(str_sp, 0, 4)                          # arg6 [sp+4] = shift
    E(ldr_sp, 0, 0)                          # arg1 r0 = drum_trk (4..7)
    E(str_sp, 6, 0)                          # arg5 [sp+0] = delta
    E(movs_imm, 1, 0)                        # arg2 r1 = page 0
    E(movs_imm, 2, 0)                        # arg3 r2 = voice 0
    E(mov_reg, 3, 5)                         # arg4 r3 = knob_id (0, 2, 4)
    E(bl, DE_KNOB)
    E(add_sp_imm, 12)
    E(pop_list, [4, 5, 6, 7], pc=True)

    # 2. Synth 1 / Synth 2 path with stock motion sequencing
    a.label("kd_chk_synth")
    E(bl, labels["sync_act_track"])          # r0 = act_track (0, 1, 0xFF), r1 = RAM_STATE
    E(cmp_imm, 0, 1)
    E(b_cond, "kd_synth_ok", "eq" if stock_s1 else "ls")
    E(mov_reg, 0, 4)
    E(mov_reg, 1, 5)
    E(mov_reg, 2, 6)
    E(add_sp_imm, 12)
    E(raw, popw([4, 5, 6, 7], lr=True))
    E(b_w, labels["c_knob"])
    a.label("kd_synth_ok")
    E(mov_reg, 7, 0)                         # r7 = track (0 or 1)

    # Load stock SynthMacroView pointer: CONT_OBJ + 0x148 (S1) or +0x14C (S2)
    imm32(0, CONT_OBJ + 0x148)
    E(cmp_imm, 7, 0)
    E(it, "ne")
    E(adds_imm8, 0, 4)
    E(ldr_imm, 0, 0, 0)                      # v = SynthMacroView* (may be 0 in unit tests)
    E(str_sp, 0, 8)                          # [sp+8] = v

    # Clear + Knob check: if Clear held ([v+0x20] bit 0 == 1), accumulate abs(delta) to 40
    # and clear the automation lane + reset auto_map[track][knob] without changing param.
    E(cmp_imm, 0, 0)
    E(b_cond, "kd_s_normal", "eq")
    E(ldr_imm, 0, 0, 0x20)
    E(cmp_imm, 0, 0)
    E(b_cond, "kd_s_normal", "eq")
    E(movs_imm, 1, 0)
    E(bl, PARAM_GET)
    E(cmp_imm, 0, 0)
    E(b_cond, "kd_s_normal", "eq")
    E(ldrb_imm, 0, 0, 0)
    E(lsls_imm, 1, 0, 31)
    E(b_cond, "kd_s_normal", "pl")           # Clear not held

    E(ldr_sp, 0, 8)                          # r0 = v
    E(adds_reg, 2, 0, 5)                     # r2 = v + knob_id
    E(ldrb_w, 1, 2, 0x40)                    # cnt = v->clear_acc[knob_id]
    E(cmp_imm, 1, 40)
    E(b_cond, "kd_clr_done", "eq")
    E(cmp_imm, 6, 0)
    E(mov_reg, 3, 6)
    E(it, "lt")
    E(raw, h(0x425B))                        # rsbs r3, r3, #0 (abs(delta))
    E(adds_reg, 1, 1, 3)
    E(cmp_imm, 1, 40)
    E(it, "hi")
    E(movs_imm, 1, 40)
    E(strb_w, 1, 2, 0x40)
    E(cmp_imm, 1, 40)
    E(b_cond, "kd_clr_done", "ne")
    E(ldr_imm, 0, 0, 0x30)                   # clr_obj = v->clear_target
    E(cmp_imm, 0, 0)
    E(b_cond, "kd_clr_map", "eq")
    E(mov_reg, 1, 5)                         # knob_id
    E(movs_imm, 2, 0)
    E(movs_imm, 3, 0)
    E(bl, AUTO_CLEAR_FN)
    a.label("kd_clr_map")
    E(movs_imm, 0, 1)                        # op = 1 (clear binding)
    E(mov_reg, 1, 7)                         # track
    E(mov_reg, 2, 5)                         # knob_id
    E(movs_imm, 3, 0)
    E(bl, DE_AUTO_EVENT)
    a.label("kd_clr_done")
    E(b, "kd_ret")

    # Normal / Recording Synth knob turn
    a.label("kd_s_normal")
    E(mov_reg, 0, 4)
    E(bl, labels["get_shift"])               # r0 = shift (0/1)
    E(str_sp, 0, 4)                          # arg6 [sp+4] = shift
    E(str_sp, 6, 0)                          # arg5 [sp+0] = delta
    imm32(0, RAM_STATE)
    E(cmp_imm, 7, 0)
    E(b_cond, "kd_s2_pv", "ne")
    E(ldrb_imm, 1, 0, O_S1_PAGE)
    E(ldrb_imm, 2, 0, O_S1_VOICE)
    E(b, "kd_s_call")
    a.label("kd_s2_pv")
    E(ldrb_imm, 1, 0, O_S2_PAGE)
    E(ldrb_imm, 2, 0, O_S2_VOICE)
    a.label("kd_s_call")
    E(lsls_imm, 1, 1, 24)
    E(raw, asrs_imm(1, 1, 24))               # sign-extend page int8 -> int32
    E(mov_reg, 0, 7)                         # arg1 = track
    E(mov_reg, 3, 5)                         # arg4 = knob_id
    E(bl, DE_KNOB)

    # Automation Record Gate check matching stock SynthMacroView::on_knob (0x0804C062):
    #   r6 flags: bit 0 = step_held ([v+0x28]), bit 1 = live_rec (PLAY_STORE[0,1,2] == 1,1,0),
    #             bit 2 = playing ([v+0x2C])
    E(ldr_sp, 0, 8)                          # r0 = v
    E(cmp_imm, 0, 0)
    E(b_cond, "kd_ret_tramp", "eq")
    E(movs_imm, 6, 0)                        # r6 = flags = 0

    # step_held = PARAM_GET([v + 0x28], 0) != 0
    E(ldr_imm, 0, 0, 0x28)
    E(cmp_imm, 0, 0)
    E(b_cond, "kd_chk_play", "eq")
    E(movs_imm, 1, 0)
    E(bl, PARAM_GET)
    E(cmp_imm, 0, 0)
    E(b_cond, "kd_chk_play", "eq")
    E(ldrb_imm, 0, 0, 0)
    E(cmp_imm, 0, 0)
    E(it, "ne")
    E(movs_imm, 6, 1)

    # playing = PARAM_GET([v + 0x2C], 0) != 0
    a.label("kd_chk_play")
    E(ldr_sp, 0, 8)
    E(ldr_imm, 0, 0, 0x2C)
    E(cmp_imm, 0, 0)
    E(b_cond, "kd_chk_live", "eq")
    E(movs_imm, 1, 0)
    E(bl, PARAM_GET)
    E(cmp_imm, 0, 0)
    E(b_cond, "kd_chk_live", "eq")
    E(ldrb_imm, 0, 0, 0)
    E(cmp_imm, 0, 0)
    E(b_cond, "kd_chk_live", "eq")
    E(movs_imm, 0, 4)
    E(orrs_reg, 6, 0)

    # live_rec = PLAY_STORE[0] != 0 && PLAY_STORE[1] != 0 && PLAY_STORE[2] == 0
    # (exact match to stock RecGateObj_on_auto at 0x0802E632..0x0802E656)
    a.label("kd_chk_live")
    imm32(0, PLAY_STORE)
    E(movs_imm, 1, 0)
    E(bl, PARAM_GET)
    E(cmp_imm, 0, 0)
    E(b_cond, "kd_chk_gate", "eq")
    E(ldrb_imm, 0, 0, 0)
    E(cmp_imm, 0, 0)
    E(b_cond, "kd_chk_gate", "eq")
    imm32(0, PLAY_STORE)
    E(movs_imm, 1, 1)
    E(bl, PARAM_GET)
    E(cmp_imm, 0, 0)
    E(b_cond, "kd_chk_gate", "eq")
    E(ldrb_imm, 0, 0, 0)
    E(cmp_imm, 0, 0)
    E(b_cond, "kd_chk_gate", "eq")
    imm32(0, PLAY_STORE)
    E(movs_imm, 1, 2)
    E(bl, PARAM_GET)
    E(cmp_imm, 0, 0)
    E(b_cond, "kd_set_live", "eq")
    E(ldrb_imm, 0, 0, 0)
    E(cmp_imm, 0, 0)
    E(b_cond, "kd_chk_gate", "ne")
    a.label("kd_set_live")
    E(movs_imm, 0, 2)
    E(orrs_reg, 6, 0)

    a.label("kd_chk_gate")
    E(movs_imm, 0, 3)
    E(tst_reg, 0, 6)                         # (step_held | live_rec) == 0 -> skip
    E(b_cond, "kd_do_rec", "ne")
    E(b, "kd_ret")
    a.label("kd_do_rec")

    # Bind lane to active (page, voice, shift) and fetch raw 7-bit engine value
    imm32(1, RAM_STATE)
    E(cmp_imm, 7, 0)
    E(b_cond, "kd_rec_s2", "ne")
    E(ldrb_imm, 3, 1, O_S1_PAGE)
    E(ldrb_imm, 2, 1, O_S1_VOICE)
    E(b, "kd_rec_pack")
    a.label("kd_rec_s2")
    E(ldrb_imm, 3, 1, O_S2_PAGE)
    E(ldrb_imm, 2, 1, O_S2_VOICE)
    a.label("kd_rec_pack")
    E(lsls_imm, 3, 3, 24)
    E(raw, asrs_imm(3, 3, 24))               # arg3 = sign-extended page
    E(lsls_imm, 2, 2, 8)
    E(orrs_reg, 2, 5)                        # knob | (voice << 8)
    E(ldr_sp, 1, 4)                          # shift
    E(lsls_imm, 1, 1, 16)
    E(orrs_reg, 2, 1)                        # arg2 = knob | (voice << 8) | (shift << 16)
    E(movs_imm, 0, 0)                        # op = 0 (record/bind)
    E(mov_reg, 1, 7)                         # track
    E(bl, DE_AUTO_EVENT)                     # r0 = raw_val (0..127)
    E(mov_reg, 4, 0)                         # r4 = raw_val

    # Channel 0 ([v+0x10], Live Rec+Play / Stopped Step-Hold):
    # skip ONLY when playing && step_held ((r6 & 5) == 5), matching stock 0x0804C122..0x0804C14A
    E(movs_imm, 0, 5)
    E(ands_reg, 0, 6)
    E(cmp_imm, 0, 5)
    E(b_cond, "kd_ch1", "eq")
    E(ldr_sp, 3, 8)                          # r3 = v
    E(ldr_imm, 0, 3, 0x10)                   # ch0 wrapper
    E(cmp_imm, 0, 0)
    E(b_cond, "kd_ch1", "eq")
    E(ldrb_w, 1, 3, 0x34)                    # base_param_id (0=S1, 10=S2)
    E(adds_reg, 1, 1, 5)
    E(raw, h(0xB2C9))                        # uxtb r1, r1
    E(mov_reg, 2, 4)                         # r2 = raw_val
    E(ldr_imm, 3, 0, 0)
    E(ldr_imm, 3, 3, 0)
    E(raw, h(0x4798))                        # blx r3

    # Channel 1 ([v+0x14], Step-Hold Parameter Lock):
    # call when step_held (r6 & 1), matching stock 0x0804C14C..0x0804C166
    a.label("kd_ch1")
    E(movs_imm, 0, 1)
    E(tst_reg, 0, 6)
    E(b_cond, "kd_ret", "eq")
    E(ldr_sp, 3, 8)                          # r3 = v
    E(ldr_imm, 0, 3, 0x14)                   # ch1 wrapper
    E(cmp_imm, 0, 0)
    E(b_cond, "kd_ret", "eq")
    E(ldrb_w, 1, 3, 0x34)                    # base_param_id (0=S1, 10=S2)
    E(adds_reg, 1, 1, 5)
    E(raw, h(0xB2C9))                        # uxtb r1, r1
    E(mov_reg, 2, 4)                         # r2 = raw_val
    E(ldr_imm, 3, 0, 0)
    E(ldr_imm, 3, 3, 0)
    E(raw, h(0x4798))                        # blx r3
    E(b, "kd_ret")

    a.label("kd_ret_tramp")
    E(b, "kd_ret")
    a.label("kd_ret")
    E(add_sp_imm, 12)
    E(pop_list, [4, 5, 6, 7], pc=True)

    # ------------------------------------------------------------------
    # Stock Sequencer Automation Router Hook (vtable 0x0805C120)
    # Entry: r0 = core, r1 = param_id, r2 = val7, r3 = channel
    # Intercepts channel 0 (live Rec+Play) and channel 2 (playback) for
    # S1 (0..7, !stock_s1) and S2 (10..17), skipping Nova DSP ([core+0x0C]).
    # ------------------------------------------------------------------
    a.label("c_auto_router")
    # Drum 1..4 Sample Select / Sample Flip (0x2C, 0x31, 0x36, 0x3B) on ANY channel:
    # let stock commit new sample slot first, then swap all 7 per-pad params.
    E(cmp_imm, 1, 0x2C)
    E(b_cond, "car_dsel_0", "eq")
    E(cmp_imm, 1, 0x31)
    E(b_cond, "car_dsel_1", "eq")
    E(cmp_imm, 1, 0x36)
    E(b_cond, "car_dsel_2", "eq")
    E(cmp_imm, 1, 0x3B)
    E(b_cond, "car_dsel_3", "eq")
    E(b, "car_chk_ch")

    a.label("car_dsel_0")
    E(movs_imm, 1, 0)
    E(b, "car_dsel_go")
    a.label("car_dsel_1")
    E(movs_imm, 1, 1)
    E(b, "car_dsel_go")
    a.label("car_dsel_2")
    E(movs_imm, 1, 2)
    E(b, "car_dsel_go")
    a.label("car_dsel_3")
    E(movs_imm, 1, 3)
    a.label("car_dsel_go")
    E(raw, pushw([4, 5, 6, 7], lr=True))      # 20B
    E(sub_sp_imm, 4)                         # 24B (8-byte aligned)
    E(mov_reg, 4, 1)                         # r4 = drum 0..3
    E(movs_imm, 1, 0x3F)
    E(ands_reg, 1, 2)                        # r1 = val7 & 63
    E(mov_reg, 5, 1)                         # r5 = new_slot
    E(mov_reg, 7, 3)                         # r7 = ch
    # Restore r1 = param_id from drum index (0x2C + 5*d)
    E(lsls_imm, 1, 4, 2)
    E(adds_reg, 1, 1, 4)
    E(adds_imm8, 1, 0x2C)
    E(bl, AUTO_ROUTER_STOCK)
    E(mov_reg, 6, 0)                         # save stock return value
    E(movs_imm, 0, 4)                        # op = 4 (drum_pad_switch)
    E(mov_reg, 1, 4)                         # drum 0..3
    E(mov_reg, 2, 5)                         # new_slot 0..63
    E(mov_reg, 3, 7)                         # ch
    E(bl, DE_AUTO_EVENT)
    E(mov_reg, 0, 6)                         # return stock rc
    E(add_sp_imm, 4)
    E(raw, popw([4, 5, 6, 7], pc=True))

    a.label("car_chk_ch")
    E(cmp_imm, 3, 0)
    E(b_cond, "car_chk_pid", "eq")
    E(cmp_imm, 3, 2)
    E(b_cond, "car_chk_pid", "eq")
    E(cmp_imm, 3, 3)                         # ch == 3: external MIDI CC / ct_live.html Drum edits
    E(b_cond, "car_chk_drum_ed", "eq")
    E(b, "car_stock")
    a.label("car_chk_pid")
    if not stock_s1:
        E(cmp_imm, 1, 7)
        E(b_cond, "car_s1", "ls")
    E(cmp_imm, 1, 10)
    E(b_cond, "car_chk_drum_ed", "lo")
    E(cmp_imm, 1, 17)
    E(b_cond, "car_chk_drum_ed", "hi")
    E(b, "car_s2_go")
    a.label("car_chk_drum_ed")
    E(cmp_imm, 3, 2)                         # Allow live (ch == 0) & MIDI CC (ch == 3); skip seq auto (ch == 2)!
    E(b_cond, "car_stock", "eq")
    # Volume (0x51..0x54) -> field 0
    E(cmp_imm, 1, 0x51)
    E(b_cond, "car_ded_top", "lo")
    E(cmp_imm, 1, 0x54)
    E(b_cond, "car_ded_top", "hi")
    E(raw, pushw([0, 1, 2, 3, 4], lr=True))  # 24B (8-byte aligned)
    E(subs_imm8, 1, 0x51)                    # r1 = drum 0..3
    E(mov_reg, 3, 2)                         # r3 = val7
    E(movs_imm, 2, 0x7F)
    E(ands_reg, 3, 2)
    E(movs_imm, 2, 0)                        # field = 0 (Volume)
    E(movs_imm, 0, 5)                        # op = 5 (drum_pad_record_edit)
    E(bl, DE_AUTO_EVENT)
    E(raw, popw([0, 1, 2, 3, 4], lr=True))
    E(b_w, AUTO_ROUTER_STOCK)
    # Pitch/Decay/Dist/EQ (0x28..0x3A, excluding 0x2C/0x31/0x36 already handled above) -> field 1..4
    a.label("car_ded_top")
    E(cmp_imm, 1, 0x28)
    E(b_cond, "car_stock", "lo")
    E(cmp_imm, 1, 0x3A)
    E(b_cond, "car_stock", "hi")
    E(raw, pushw([0, 1, 2, 3, 4], lr=True))  # 24B (8-byte aligned)
    E(subs_imm8, 1, 0x28)                    # u = 0..18
    E(movs_imm, 4, 0)                        # drum = 0
    a.label("car_ded_div")
    E(cmp_imm, 1, 5)
    E(b_cond, "car_ded_div_done", "lo")
    E(subs_imm8, 1, 5)
    E(adds_imm8, 4, 1)
    E(b, "car_ded_div")
    a.label("car_ded_div_done")
    E(adds_imm8, 1, 1)                       # field = rem + 1 (1..4)
    E(mov_reg, 3, 2)                         # r3 = val7
    E(movs_imm, 2, 0x7F)
    E(ands_reg, 3, 2)
    E(mov_reg, 2, 1)                         # arg2 = field (1..4)
    E(mov_reg, 1, 4)                         # arg1 = drum (0..3)
    E(movs_imm, 0, 5)                        # op = 5 (drum_pad_record_edit)
    E(bl, DE_AUTO_EVENT)
    E(raw, popw([0, 1, 2, 3, 4], lr=True))
    E(b_w, AUTO_ROUTER_STOCK)
    a.label("car_s2_go")
    E(push_list, [4, 5, 6, 7], lr=True)      # 20B
    E(sub_sp_imm, 4)                         # 24B (8-byte aligned)
    E(movs_imm, 7, 1)                        # track = 1 (Synth 2)
    E(b, "car_run")
    if not stock_s1:
        a.label("car_s1")
        E(push_list, [4, 5, 6, 7], lr=True)  # 20B
        E(sub_sp_imm, 4)                     # 24B (8-byte aligned)
        E(movs_imm, 7, 0)                    # track = 0 (Synth 1)
    a.label("car_run")
    E(mov_reg, 4, 0)                         # r4 = core
    E(mov_reg, 5, 1)                         # r5 = param_id
    E(mov_reg, 6, 2)                         # r6 = val7
    E(cmp_imm, 3, 0)
    E(b_cond, "car_ch0", "eq")

    # Channel 2 (Sequencer Playback): route to de_auto_event + MIDI Out CC TX
    E(bl, labels["ensure_init"])
    E(mov_reg, 2, 5)
    E(cmp_imm, 7, 0)
    E(it, "ne")
    E(subs_imm8, 2, 10)                      # lane 0..7
    E(movs_imm, 0, 2)                        # op = 2 (playback)
    E(mov_reg, 1, 7)                         # track
    E(mov_reg, 3, 6)                         # val7
    E(bl, DE_AUTO_EVENT)
    E(b, "car_midi_out")

    # Channel 0 (Live / Rec+Play): call [core+0x04] (MIDI TX), [core+0x10]
    # (RecGateObj_on_auto), and [core+0x08] (MIDI Out CC TX), skipping [core+0x0C] (Nova DSP)
    a.label("car_ch0")
    E(ldr_imm, 0, 4, 4)
    E(cmp_imm, 0, 0)
    E(b_cond, "car_ch0_rec", "eq")
    E(mov_reg, 1, 5)
    E(mov_reg, 2, 6)
    E(ldr_imm, 3, 0, 0)
    E(ldr_imm, 3, 3, 0)
    E(raw, h(0x4798))                        # blx r3
    a.label("car_ch0_rec")
    E(ldr_imm, 0, 4, 0x10)
    E(cmp_imm, 0, 0)
    E(b_cond, "car_midi_out", "eq")
    E(mov_reg, 1, 5)
    E(mov_reg, 2, 6)
    E(ldr_imm, 3, 0, 0)
    E(ldr_imm, 3, 3, 0)
    E(raw, h(0x4798))                        # blx r3

    # Forward MIDI Out CC TX ([core + 0x08]), skipping Nova DSP ([core + 0x0C])
    a.label("car_midi_out")
    E(ldr_imm, 0, 4, 8)
    E(cmp_imm, 0, 0)
    E(b_cond, "car_ret", "eq")
    E(mov_reg, 1, 5)
    E(mov_reg, 2, 6)
    E(ldr_imm, 3, 0, 0)
    E(ldr_imm, 3, 3, 0)
    E(raw, h(0x4798))                        # blx r3
    a.label("car_ret")
    E(movs_imm, 0, 1)
    E(add_sp_imm, 4)
    E(pop_list, [4, 5, 6, 7], pc=True)
    a.label("car_stock")
    E(b_w, AUTO_ROUTER_STOCK)

    a.label("c_drum_leds")                   # r0 = out_buf
    E(push_list, [4, 5, 6, 7], lr=True)      # 20B
    E(sub_sp_imm, 12)                        # 32B = 8B aligned
    E(mov_reg, 5, 0)                         # r5 = out_buf
    imm32(0, CTRL_MGR)
    E(ldr_imm, 1, 0, 0x6C)
    E(cmp_imm, 1, 0)
    E(b_cond, "dl_ret", "eq")
    E(ldr_imm, 2, 0, 0x2C)
    E(cmp_reg, 1, 2)
    E(b_cond, "dl_ret", "ne")
    E(ldrb_w, 1, 0, 0x152)
    E(subs_imm8, 1, 36)
    E(cmp_imm, 1, 31)
    E(b_cond, "dl_ret", "hi")
    E(lsrs_imm, 4, 1, 3)
    E(adds_imm8, 4, 4)                       # r4 = drum_trk (4..7)
    E(movs_imm, 0, 7)                        # op = 7 (sync Drum pad focus before reading LEDs)
    E(mov_reg, 1, 4)
    E(subs_imm8, 1, 4)                       # d = 0..3
    E(movs_imm, 2, 0)
    E(movs_imm, 3, 0)
    E(bl, DE_AUTO_EVENT)
    E(movs_imm, 0, 0)
    E(str_sp, 0, 0)                          # arg5 delta = 0
    E(str_sp, 0, 4)                          # arg6 shift = 0
    # K1 (knob 0) Pad Volume = Orange (0x2B), K3 (knob 2) Start = Cyan (0x4D), K5 (knob 4) End = Purple (0x31)
    for kb, col in ((0, 0x2B), (2, 0x4D), (4, 0x31)):
        E(mov_reg, 0, 4)
        E(movs_imm, 1, 0)
        E(movs_imm, 2, 0)
        E(movs_imm, 3, kb)
        E(bl, DE_KNOB)
        E(cmp_imm, 0, 127)
        E(it, "hi")
        E(movs_imm, 0, 127)
        E(movs_imm, 1, 0x80)
        E(orrs_reg, 0, 1)
        E(lsls_imm, 0, 0, 8)
        E(movs_imm, 1, col)
        E(orrs_reg, 0, 1)
        E(movs_imm, 2, 2 * (60 + kb))
        E(strh_reg, 0, 5, 2)
    a.label("dl_ret")
    E(add_sp_imm, 12)
    E(pop_list, [4, 5, 6, 7], pc=True)

    # Resampler extension wrappers (placed in ext so base hooks stay <= 4096 B)
    a.label("c_btn_rel_ext")
    E(cmp_imm, 1, BTN_REC_ID)                # Case 16 = Record
    E(b_cond, "bre_rec", "eq")
    E(b_w, labels["c_btn_rel"])
    a.label("bre_rec")
    E(raw, pushw([0, 1, 2, 3], lr=True))     # 20B
    E(sub_sp_imm, 4)                         # 24B (8-byte aligned)
    imm32(2, RAM_STATE)
    E(ldr_imm, 3, 2, O_MAGIC)
    imm32(2, MAGIC)
    E(cmp_reg, 3, 2)
    E(b_cond, "bre_pass", "ne")
    E(mov_reg, 1, 0)                         # a1 = mgr
    E(movs_imm, 0, 1)                        # op = 1 (BTN_RELEASE Record)
    E(movs_imm, 2, 0)
    E(movs_imm, 3, 0)
    E(bl, DE_RSMP_EVENT)
    E(cmp_imm, 0, 1)
    E(b_cond, "bre_swal", "eq")
    E(cmp_imm, 0, 2)
    E(b_cond, "bre_pass", "ne")
    E(ldr_sp, 0, 4)                          # short-tap replay: BTN_PRESS_ENTRY(mgr, 16)
    E(ldr_sp, 1, 8)
    E(ldr_sp, 2, 12)
    E(ldr_sp, 3, 16)
    E(bl, BTN_PRESS_ENTRY)
    a.label("bre_pass")
    E(add_sp_imm, 4)
    E(raw, popw([0, 1, 2, 3], lr=True))
    E(b_w, labels["c_btn_rel"])
    a.label("bre_swal")
    E(add_sp_imm, 4)
    E(raw, popw([0, 1, 2, 3], pc=True))

    a.label("c_dsp_boot0_ext")
    E(push_list, [4], lr=True)               # 8B aligned
    imm32(4, RAM_STATE)
    E(ldr_imm, 1, 4, O_MAGIC)
    imm32(2, MAGIC)
    E(cmp_reg, 1, 2)
    E(b_cond, "db0e_go", "ne")
    E(movs_imm, 0, 5)                        # op = 5 (abort active resample on Core 0 reboot)
    E(movs_imm, 1, 0)
    E(movs_imm, 2, 0)
    E(movs_imm, 3, 0)
    E(bl, DE_RSMP_EVENT)
    a.label("db0e_go")
    E(raw, popw([4], lr=True))
    E(b_w, labels["c_dsp_boot0"])

    a.label("c_audio_svc_ext")
    E(raw, pushw([0, 1, 2, 3, 4], lr=True))  # 24B (8-byte aligned)
    imm32(4, RAM_STATE)
    E(ldr_imm, 1, 4, O_MAGIC)
    imm32(2, MAGIC)
    E(cmp_reg, 1, 2)
    E(b_cond, "svce_go", "ne")
    E(ldrb_imm, 1, 4, O_IN_MODE1)
    E(cmp_imm, 1, 0)
    E(b_cond, "svce_go", "ne")
    E(movs_imm, 0, 4)                        # op = 4 (de_rsmp_dsp_tick — runs even when O_IN_BULK==1)
    E(movs_imm, 1, 0)
    E(movs_imm, 2, 0)
    E(movs_imm, 3, 0)
    E(bl, DE_RSMP_EVENT)
    E(cmp_imm, 0, 0)
    E(b_cond, "svce_go", "eq")
    E(raw, popw([0, 1, 2, 3, 4], pc=True))    # 16-bit bulk DMA active: skip c_audio_svc & SVC_CONT
    a.label("svce_go")
    E(raw, popw([0, 1, 2, 3, 4], lr=True))
    E(b_w, labels["c_audio_svc"])

    # Pre-trigger zero-latency Drum 1..4 per-pad sync hook (patched at DSP_NOTE_ENTRY 0x080497CA)
    a.label("c_dsp_note_ext")
    E(cmp_imm, 0, 0x10)
    E(b_cond, "dne_drum", "eq")
    E(b_w, labels["c_dsp_note"])
    a.label("dne_drum")
    E(cmp_imm, 2, 0)
    E(b_cond, "dne_note_on", "ne")
    E(b_w, labels["c_dsp_note"])
    a.label("dne_note_on")
    E(cmp_imm, 1, 0x3C)
    E(b_cond, "dne_d0", "eq")
    E(cmp_imm, 1, 0x3E)
    E(b_cond, "dne_d1", "eq")
    E(cmp_imm, 1, 0x40)
    E(b_cond, "dne_d2", "eq")
    E(cmp_imm, 1, 0x41)
    E(b_cond, "dne_d3", "eq")
    E(b_w, labels["c_dsp_note"])
    a.label("dne_d0")
    E(movs_imm, 3, 0)
    E(b, "dne_sync")
    a.label("dne_d1")
    E(movs_imm, 3, 1)
    E(b, "dne_sync")
    a.label("dne_d2")
    E(movs_imm, 3, 2)
    E(b, "dne_sync")
    a.label("dne_d3")
    E(movs_imm, 3, 3)
    a.label("dne_sync")
    E(raw, pushw([0, 1, 2, 3, 4], lr=True))  # 24B (8-byte aligned)
    imm32(4, RAM_STATE)
    E(ldr_imm, 0, 4, O_MAGIC)
    imm32(2, MAGIC)
    E(cmp_reg, 0, 2)
    E(b_cond, "dne_skip", "ne")
    E(mov_reg, 1, 3)                         # arg1 = drum 0..3
    E(movs_imm, 0, 6)                        # op = 6 (pre-trigger pad swap + X:$3730 sync)
    E(movs_imm, 2, 0)
    E(movs_imm, 3, 0)
    E(bl, DE_AUTO_EVENT)
    a.label("dne_skip")
    E(raw, popw([0, 1, 2, 3, 4], lr=True))
    E(b_w, labels["c_dsp_note"])

    # Cooperative SD card programming wait (replaces sole BL 0x0801B4C8 at 0x0801B4BC).
    # Probes CMD13 once per iteration and yields cooperatively so Main/UI never starve
    # behind a 131,070-retry SDIO IRQ storm during SD flash programming (5-80 ms).
    a.label("c_sd_wait_prog_coop")
    E(push_list, [4, 5, 6], lr=True)         # 16B (8-byte aligned)
    E(mov_reg, 4, 0)                         # r4 = sd_obj
    E(movs_imm, 5, 0)                        # r5 = attempt count
    E(movw, 6, 2000)                         # r6 = max attempts (~2 s)
    a.label("sdwp_loop")
    E(mov_reg, 0, 4)
    E(movs_imm, 1, 1)                        # exactly 1 CMD13 probe per iteration
    E(bl, SD_WAIT_PROG_FN)
    E(ldrb_w, 0, 4, 0x2D)                    # R1 card status byte 1 (bit 0 = READY_FOR_DATA)
    E(lsls_imm, 0, 0, 31)
    E(b_cond, "sdwp_ok", "mi")
    E(adds_imm8, 5, 1)
    E(cmp_reg, 5, 6)
    E(b_cond, "sdwp_timeout", "hs")
    E(cmp_imm, 5, 2)
    E(b_cond, "sdwp_sleep", "hi")
    E(bl, RTOS_YIELD_FN)                     # first 2 retries: 0 ms yield for fast cache writes
    E(b, "sdwp_loop")
    a.label("sdwp_sleep")
    E(movs_imm, 0, 1)
    E(bl, RTOS_DELAY_MS_FN)                  # yield cooperatively for 1 ms (no IRQ storm)
    E(b, "sdwp_loop")
    a.label("sdwp_ok")
    E(movs_imm, 0, 0)
    E(pop_list, [4, 5, 6], pc=True)
    a.label("sdwp_timeout")
    E(movs_imm, 0, 1)
    E(pop_list, [4, 5, 6], pc=True)

    return a.assemble()


def install_reset_icache(img: bytearray, base_addr: int):
    """Install Cortex-M7 I-Cache enable + warm-reset RAM_STATE invalidation stub at 0x0805B7A4.
    Uses only r0/r1 (leaf-routine register footprint matching icache.py)."""
    import icache
    assert bytes(img[icache.SITE - BASE:icache.SITE - BASE + 4]) == icache.ISB, "0x0805B7A4 is not stock isb"
    a = Asm(base_addr)
    E = a.emit
    a.label("c_icon")
    E(raw, icache.ISB); E(raw, icache.DSB); E(raw, icache.ISB)
    E(movw, 1, icache.ICIALLU & 0xFFFF); E(movt, 1, icache.ICIALLU >> 16)
    E(movs_imm, 0, 0); E(str_imm, 0, 1, 0)
    E(raw, icache.DSB); E(raw, icache.ISB)
    E(movw, 1, icache.CCR & 0xFFFF); E(movt, 1, icache.CCR >> 16)
    E(ldr_imm, 0, 1, 0)
    E(raw, bytes.fromhex("40f40030"))            # orr r0, r0, #0x20000 (IC)
    E(str_imm, 0, 1, 0)
    E(raw, icache.DSB); E(raw, icache.ISB)
    # Invalidate warm-reset stale RAM_STATE MAGIC (+0) and init flags (+0x10) so ensure_init() always runs de_init()
    E(movw, 1, RAM_STATE & 0xFFFF); E(movt, 1, (RAM_STATE >> 16) & 0xFFFF)
    E(movs_imm, 0, 0)
    E(str_imm, 0, 1, O_MAGIC)
    E(str_imm, 0, 1, O_ENG_INIT)
    E(raw, icache.DSB); E(raw, icache.ISB)
    E(b_w, icache.BACK)
    code, labels = a.assemble()
    img += code
    img[icache.SITE - BASE:icache.SITE - BASE + 4] = b_w(icache.SITE, labels["c_icon"])
    return labels, code
