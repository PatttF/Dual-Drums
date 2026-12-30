# Novation Circuit Tracks — Native DSP56300 Dual Engine Mod (`v5.2.192` / `WFF28` + `S31AF`)

Custom firmware modification for **Novation Circuit Tracks** (`1.2.1 build 4486`) that ships **two selectable builds** in [`ct_uploader.html`](ct_uploader.html) while keeping stock **PCM Drums 1–4**, **MIDI Tracks 1–2**, **sequences**, **Master FX**, and sample data intact. User synth records live in unused patch-bank padding inside the current native pack:

- **Synth 1 → Mutable Instruments Warps (Parasites Firmware) + 6 Plaits/Braids Engines** *(`WB*`, recommended)*: 4-voice poly/mono/legato/unison synthesizer & live audio processor with **14 engines** (8 Warps + 6 Plaits/Braids: `Swarm`, `Hard Sync`, `Chord`, `Harmonic`, `CZ / PD`, `Metallic`), post-shaper Cytomic ZDF filters (`LP12 / BP12 / HP12 / Ladder 24 dB`), 1 ms HAL-clocked LFO, 10-source Audio Input Matrix, **96 factory presets** (Pages 1–3), and **64 native-pack user slots** (Pages 4–5). Or pick the **Stock Synth 1** build to keep Synth 1 **100% stock Novation Nova Poly** (unchanged DSP, wavetables, knobs, octave buttons, Note View, factory/user packs, presets, MIDI CC & mixer).
- **Synth 2 → Erica Synths LXR-02 (16-Pad Drum Machine)** *(both builds)*: 16 independent drum pads pooled across 6 universal DSP56300 voices with atomic zero-split slot flushing, per-pad editing + Shift Control-All, 1:1 sequencer scale/root bypass, 6-microstep ratchets, 85 factory kits, and 11 native-pack user slots.

> **Legal Notice — Zero Novation Firmware Distributed**
>
> This repository contains **no Novation firmware binaries or copyrighted Novation bytes** (`.syx` / `.bin` files are excluded via [`.gitignore`](.gitignore)). [`ct_uploader.html`](ct_uploader.html) ships only `[COPY, ADD, FILL]` patch instructions (`leaks8 = 0`, `unchanged_stock = 0`, `unchanged_dsp = 0`) and patches your own unmodified copy of official Novation firmware `1.2.1 (build 4486)` locally in your browser before flashing.

---

## Companion Pages & Documentation

| File / Link | Purpose |
| :--- | :--- |
| **[`ct_uploader.html`](ct_uploader.html)** | Legal client-side firmware patcher & Web-MIDI flasher (Chrome / Edge, works offline via `file://`) |
| **[`ct_live.html`](ct_live.html)** | Real-time USB-MIDI Live Knob Monitor (`Staggered Panel` + Synth 1/2 + Stock Drum 1–4 telemetry & CC control) |
| **[`manual.html`](manual.html)** | Complete interactive manual, pad LED legends, knob pages, and full MIDI CC / NRPN maps |
| [Novation `4486` `.syx`](https://components.novationmusic.com/api/v2/firmwares/168/file) | Official unmodified Novation Circuit Tracks `1.2.1 (build 4486)` firmware (`Novation Components`) |
| [Warps Manual](https://pichenettes.github.io/mutable-instruments-documentation/modules/warps/manual/) · [Parasites](https://mqtthiqs.github.io/parasites/warps.html) | Upstream Mutable Instruments Warps & Parasites documentation |
| [LXR-02 Manual (PDF)](https://www.ericasynths.lv/media/LXR_manual.pdf) · [Product Page](https://www.ericasynths.lv/shop/standalone-instruments-1/drum-synthesizer-lxr-02/) | Erica Synths LXR-02 sound engine & parameter documentation |

---

## Quick Start (Patch & Flash in Browser)

1. **Download stock firmware**: Grab [`circuittracks-firmware-4486.syx`](https://components.novationmusic.com/api/v2/firmwares/168/file) (`432,961 bytes`, SHA-256 `bd2d294bafa88fdec7ae1f5fcaaa13158323969c5a40f83405a72e4ad329a0bd`) from Novation Components.
2. **Patch locally**: Open [`ct_uploader.html`](ct_uploader.html) in Google Chrome or Microsoft Edge (Web MIDI enabled), select `circuittracks-firmware-4486.syx`, choose either **v5.2.192 [`WFF28`] Warps Parasites + 16-Pad LXR-02 + USB Audio** *(recommended)* or **v5.2.192 [`S31AF`] Stock Synth 1 + 16-Pad LXR-02 + USB Audio** (or **`STOCK`** to restore official `1.2.1`), and optionally save a personal patched `.syx` backup.
3. **Enter bootloader & flash**: Power on Circuit Tracks while holding **Scales + Preset + Note**, connect USB, and click **Flash** in `ct_uploader.html`.
4. **Live companion (optional)**: Open [`ct_live.html`](ct_live.html) over USB-MIDI (SysEx enabled) to inspect active presets, pages, selected LXR-02 pad, Warps external routing, and all 8 staggered encoders live.

---

## Key Features

### Synth 1 — Warps Parasites + 6 Plaits/Braids Engines (4-Voice + Live Audio FX)
- **14 Native DSP56300 Engines**: 8 Warps algorithms (`Cross-Fold`, `Ring Mod`, `TZ-FM`, `Vocoder` ±16 semi formant shift, `Chebyshev` with unconditional 37 Hz post-shaper DC blocker, `Freq Shifter` deadbanded quadratic rate + Hilbert SSB, `Binaural Doppler` with `FB/WIDTH` ITD control, `Bit / Cmp`) + **6 Plaits/Braids synth engines** (`P: Swarm` 7-osc stereo SuperSaw, `B: Hard Sync` master/slave VA, `P: Chord` 4-note chord osc with 11 voicings, `P: Harmonic` 6-harmonic additive organ, `B: CZ / PD` Casio CZ phase distortion, `P: Metallic` 4 inharmonic partials + sparse grains).
- **Post-Shaper ZDF Filter**: Cytomic SVF `LP12 / BP12 / HP12` and bass-compensated self-oscillating `Ladder 24 dB` filter, keytracking, ADSR + split mod envelope, glide, stereo pan, pitch bend (`0xE0` + `CC 42`), and 1 ms HAL-clocked LFO.
- **10-Source Audio Input Matrix (Page `-1`)**: Feed Internal, `LXR-02` (`EXT SRC = 1`), Codec `Audio In 1 / 2 / 1+2`, pre-fader `Drum 1–4`, or `All Drums` into Warps as Carrier or Modulator, with Mixer-Mute Wet-Only Pre-Fader routing and Live FX Open vs Keyed Gate.
- **160 Preset Slots**: 96 factory presets (Pages 1–3: `0..63` Warps + `64..95` Plaits/Braids) + 64 native-pack user slots (Pages 4–5).

### Synth 2 — Erica Synths LXR-02 (16-Pad Pooled Drum Engine)
- **16 Independent Pads, 6 Pooled DSP Voices**: Bottom grid pads 17–32 (MIDI notes 36–51) dynamically allocate 6 universal DSP56300 slots with quietest-slot anchor protection, smooth `0.66 ms` anti-click ramps, inline C¹ soft-saturation (`0` inner-loop `rep #24` IRQ blackouts), and 8:1 master polyphonic limiting.
- **Sculpt Per-Pad or Control-All**: Tap any pad to edit it independently, or hold **Shift** while turning an encoder for Control-All across the kit.
- **Shift + Pad Drum Mute (Note View)**: In Synth 2 Note View, hold **Shift** and tap a bottom-grid drum pad (`17–32`, MIDI `36–51`) to toggle that drum's mute. Muted drums never allocate a voice at note-on (sequencer and live input alike), their ring layers are silenced at the per-voice volume stage, and the pad lights **red**. The mute press/release pair is fully swallowed — no audition tone, no step recording, no stock handler — and the engine polls the session RAM mirror (`0x20046036`) on every sync tick.
- **1:1 Sequencer Scale/Root Bypass & Ratchets**: Bypasses Novation scale quantization and project root transposition on Synth 2 so every sequencer pad plays 1:1 across all scales/roots, plus 6-microstep drum ratcheting.
- **96 Kit Slots**: 85 sanitized factory kits (Pages 1–3) + 11 native-pack user slots (Page 3), Kit Morph, and full MIDI CC + per-pad NRPN control.

### Master Performance FX (FX Page Row 4, Pads 25–31)
- **7 Classic Drum-Machine Master FX on the Unused FX Page Pads**: Native DSP56300 processing across the full stereo master mix (`X:$2E10..$2E4F` directly before the stock Master Limiter, leaving the Metronome untouched), sample-exact synced to Circuit Tracks's live internal or external MIDI Clock BPM (`X:$0016`) using a `341.3 ms` stereo SDRAM ring buffer (`X:$78000..$7FFFF`):
  - **Pad 25 (Cyan)** — **Beat Repeat 1/8** *(hold **25 + 26** together for **1/32 Hyper-Roll**)*
  - **Pad 26 (Blue)** — **Beat Repeat 1/16** *(hold **25 + 26** together for **1/32 Hyper-Roll**)*
  - **Pad 27 (Purple)** — **Slip Reverse 1/16** (tempo-synced backwards groove slicer)
  - **Pad 28 (Red)** — **Tape Stop** (`400 ms` vinyl brake to silence; release slams back to beat-locked live mix)
  - **Pad 29 (Orange)** — **Resonant Filter Sweep** (stereo Cytomic ZDF HP12 riser `41 Hz → 2.8 kHz`)
  - **Pad 30 (Green)** — **Chopper Gate 1/16** (tempo-synced `1/16` 50% duty slicer with click-free edges; hardware `LA-1` `Tcc` hazard, `mpysu`, and 6-bit `and` opcodes fixed in `v5.2.137`)
  - **Pad 31 (Yellow)** — **Dub Echo Throw**: on **Warps (`WFF28`)**, a built-in tempo-synced **dotted-1/8 tape dub echo** (24 kHz mono SDRAM line `X:$74000..$77FFF`, 682.67 ms, warm LP+HP damped feedback, click-free send ramp; hold to throw hits in, release to trail off naturally). On **Stock Synth 1 (`S31AF`)**, a **Stock Delay Send Throw** that pushes all 8 tracks' Delay sends into Circuit Tracks' own stock Delay while held/latched and restores each track's live send on release.
- **Momentary, Shift-Latch & Stacking**: Press and hold for momentary drop-in (`Bright White`), or hold **Shift + Pad** to latch (pulsing bright color — persists when switching views; tap without Shift to unlatch). Time FX (`25..28`) chain directly in series into Filter Sweep (`29`) → Gate (`30`) → Dub Echo Throw (`31`); leaving FX View auto-releases held momentary pads cleanly while keeping latched pads active.

### Stock Drums 1–4 — Per-Pad Controls (`4×64`) & On-Device Master Audio Resampling
- **Per-Pad, Per-Track Parameters (`v5.2.168`, both builds)**: All 7 controls — added bottom-row **Volume (`K1`)**, **Sample Start (`K3`)**, **Sample End (`K5`)** and stock top-row **Pitch (`K2`)**, **Decay (`K4`)**, **Distortion (`K6`)**, **EQ (`K8`)** — are stored and recalled independently for every sample pad (`0..63`) on each of Drums 1–4 (`4 × 64 = 256` slots). Works across live pad selection, Preset view, synchronous Sequencer Sample Flip, `ct_live.html` SysEx/CC, preserves `ch == 2` pattern automation without clobbering stored base pad values, and persists sparsely inside `WL51` project tails (`DP` chunk).
- **On-Device Master Audio Resampling (`v5.2.165`, both builds)**:
  - **Short-press `Record` (< 500 ms)**: unchanged stock Record toggle.
  - **Long-press `Record` (≥ 500 ms)** in Normal Drum 1–4 Track View: reads live BPM from Core 0 `X:$0016`, runs a **4-flash red count-in**, and records **48 kHz mono 16-bit PCM Master Audio** to unique immutable SD takes (`1:/S0001.WAV`..`1:/SFFFF.WAV`, sequence counter in `1:/RSMP.SEQ`, 30 s max each, up to 32 saved bindings per project in `WL51` `'R','S'`). Different projects using the same pad never overwrite each other; loading a project or rebooting auto-reloads its saved WAVs into Y-SDRAM in the background. Leaves stock `X:$1D8D` untouched via the Core 0 per-drum override mailbox (`X:$36EC..$36F4`). Works both while USB Audio is streaming and standalone/battery.
  - **Press `Record` again**: cancels count-in or stops recording, finalizes the WAV header on SD, and hot-loads live into Core 0 Y-SDRAM with **zero DSP reboot**.
  - **`Clear + Pad`**: on a resampled bottom sample pad in Normal Drum 1–4 view, reverts it to the original pack sample (white pad flash).

### Hardware Integration, Saving & Telemetry
- **Per-Project Persistent Drum Resampling (`v5.2.192`, both builds)**: Records immutable unique SD takes (`1:/S0001.WAV`..`1:/SFFFF.WAV` via `FA_CREATE_NEW` collision probing + `1:/RSMP.SEQ` counter) so different projects recording to the same pad never overwrite each other; saves up to 32 recorded pad bindings (`[tag, sid, norm_q4]`) in a `WL51` `'R','S'` session-tail footer (preserving custom `'D','P'` Pitch/Decay/Start/End on reload); clears previous project overrides on project switch; asynchronously stream-reloads saved WAVs into Y-SDRAM in the background on project load or Mode-0/power-cycle reboot (skipping missing WAVs cleanly, keeping `Clear + Pad` non-destructive on SD); and updates `RSMP_POOL[52][14]` in `.rsmpbuf` (`0x2004B580..0x2004DFF8`).
- **LXR `SH_BITE` Continuity, Clear/Dup Mute LED Fix & `PARAM_GET` NULL Guards (`v5.2.191`, both builds)**: Persists per-voice `SH_BITE` 1-sample pre-emphasis state in `LXR_BITE_Z` (`X:$3679..$367E`, zeroed on trigger) to eliminate 1.5 kHz block-boundary clicks; skips the Synth 2 muted-drum red LED overlay in `c_led_wrap` while `Clear` or `Duplicate` is held; and adds missing `PARAM_GET` NULL-return guards (plus `[view+0x20]` check in `c_preset_leds`) across `c_wsrc_muted`, `c_seq_mute_chk`, `c_extsrc_dirty_sync`, `c_s1_note_leds`, `c_preset_pad`, and `c_preset_leds`.
- **Drum MIDI CC Persistence, Resampler Backup Restore & Record Release Swallow (`v5.2.190`, both builds)**: Routes incoming external MIDI CC / `ct_live.html` Drum 1–4 edits (`ch == 3`) into `drum_pad_record_edit()` in `c_auto_router` (keeping `ch == 2` automation excluded); restores backed-up stock `(Pitch, Decay, Start, End)` from `RSMP_POOL` on pack switch and Mode-0 reload (`op == 5`, calling `rsmp_reset_all()` before `rsmp_ov_clear_all(0, 1)`); swallows paired `Record` releases when tapping `Record` during count-in, recording, or upload; and clears `voices[1..3].held_pedal` on Warps Mono/Legato note-on.
- **LXR Kit-Load Choke, Pack Delete Guard & Live Ext-Row Sync (`v5.2.189`, both builds)**: Extracts shared `lxr_reset_voices_for_kit()` so `lxr_load_kit_a()` chokes active slots, stops/resets all 16 pad envelopes/LFOs, clears `bank_mod_touched`, and marks `lxr_slot_dirty = 0x3F`; validates target engine magic + slot ID before wiping overlap-bank records in `pack_delete_slot()`; forces telemetry refresh on pack-only deletes; syncs `warps_set_preset_idx()` on Warps pack & SD sidecar loads; guards `warps_port.c` direct RAM writes with `#ifndef HOST_TEST` (removing redundant `retune_active_voices()` calls); and adds local drag state + 180 ms TX holdoff for Synth 1 Page `-1` Ext Source / Role / Gate in `ct_live.html`.
- **Pack Save Fallback, Resampler Project-Load & Kit-Load Fixes (`v5.2.188`, both builds)**: Routes LXR-02 user kit slots `96–159` (and bank `4–7` Warps/LXR collisions) to the SD sidecar when an active Pack is loaded, narrows Warps collision detection to row 0 `'LX51'`, preserves `(Pitch=64, Decay=127, Start=0, End=127)` and refreshes stock backups across `de_project_load()` for active `RSMP_POOL` recordings, swallows Record release cleanly on mid-hold view exit or drum switch, and chokes voices + clears `bank_mod_touched` (eliminating double refresh) in `lxr_deserialize_full_kit()`.
- **Recorded Sample Full-Length Playback & Auto-Param Backup/Restore (`v5.2.187`, both builds)**: Fixes recorded drum samples cutting off early due to inherited stock `Decay` (`K4`, fixed time constant — only `127` gives infinite sustain `X:$A5 = 0`), `Start`, `End`, and `Pitch`. Recording a pad snapshots its original stock `(Pitch, Decay, Start, End)` in the 72-entry `RSMP_POOL[72][10]` (same `720 B` footprint in `.rsmpbuf`), auto-sets `(64, 127, 0, 127)` on commit (preserving original stock backup across re-recordings), and restores the original values on `Clear + Pad` and Y-SDRAM wraparound eviction.
- **Resampler Safety & Octave Sync Fixes (`v5.2.186`, both builds)**: Resets `rsmp_sdram_base`/`rsmp_sdram_cursor` on Mode-0 DSP reboot (`op == 5`) so same-slot pack uploads always rescan `X:$1D8D`, evicts overlapping older `RSMP_POOL` entries on Y-SDRAM wraparound (clearing their mailboxes cleanly), marks `rsmp_ov_dirty = 0x0F` in `de_project_load`, and resets `O_S1_OCT_POS = 2` on `c_proj_load` / `c_proj_new`.
- **Per-Pad, Per-Track Sample Recording (`v5.2.185`, both builds)**: Replaces shared `cmd7` / `X:$1D8D` descriptor overwrites with a Core 0 per-drum override mailbox (`X:$36EC..$36F4`, 16 w inside `drum_se_hook` at `P:$20D7`) backed by a `4×64` index table and `RSMP_POOL` (now 72 entries in `v5.2.187`) in `.rsmpbuf`. Recordings save per track + pad (`1:/R1_00.WAV`..`1:/R4_63.WAV`), isolate Drum 1–4 cleanly on the same pad number (including Sample Flip via `de_auto_event(op=6)`), keep all 7 per-pad knobs working, and make `Clear + Pad` revert instant and track-local.
- **Non-Track View Isolation, AAPCS & Headroom Relief (`v5.2.184`)**: Guards `c_s1_is_noteview`, `c_s2_is_noteview`, and `c_s2_is_ratchetview` with `cur_view == track_view` so FX / Mixer / Projects / Scales / Tempo / Swing pads and LEDs are never hijacked after leaving Synth 1/2 Note or Ratchet views, fixes callee-saved `r6` clobber and `idx < 4` check in `c_s1_note_leds`, fixes 8-byte `SP` alignment in `c_led_loop1` across `LED_SCALER`, moves `c_led_task`/`c_s1_note_leds`/`c_s2_note_leds` into `arm_code_ext` (`1,010 B` free in `arm_code`, up from `2 B`), and relocates `DRUM_PAD_META` + packed 24-bit `RSMP_ORIG_RAW` into `.rsmpbuf` (`1,276 B` free in `.bss`, up from `444 B`).
- **Live Monitor & Telemetry Fixes (`v5.2.183`)**: Packs the live 4-bit Warps algorithm into `pkt[13]` bits `2..5` so `ct_live.html` stays accurate on Pages `-1`, `+1`, and `+2`, consumes DSP Probe readback across all views without corrupting Knob 8, refreshes Plaits/Braids labels live while dragging K2, and updates port connection status/sync on manual `inSel`/`outSel` changes.
- **Audit Hardening (`v5.2.182`)**: Fixes LXR-02 `LP 24` (`F_LP2`) stage-2 `+6 dB` passband boost (`L_SH_C = $080000` unity gain), extends LXR sidecar user kit slots `96–159` through `lxr_set_kit_slot`, `lxr_deserialize_full_kit`, and `WL51` project save/load (`tail1000[59]` bit 7), invalidates `pack_scanned` after Components pack writes/deletes, aborts resampler uploads cleanly with red error flash on mid-upload SD read error or `cmd7` timeout, fixes the 15-byte bootloader pull-request decoder (`nib(s)`), and fixes the `#elif defined(AUDIO_PACE30)` typo in `usb_audio/a17/target.c`.
- **Audit Hardening (`v5.2.181`)**: Fixes Preset Save/Delete flash & clean swallow (`ppe_save` -> `ppe_flash` -> `ppe_oob`), aborts `pack_save_slot` on bank read failure instead of writing `0xFF`, bounds-checks `O_PREV_EXTSRC` in `c_extsrc_dirty_sync`, clears LXR drum mutes on Project Load/New, stops USB Audio streaming cleanly before standalone resampler arming, adds MSB bits for Page 5 (`128..159`) presets/kits in telemetry, fixes `lxr_set_knob_raw` Factory Kit A reload from User Kits, makes DSP Probe SysEx strictly 7-bit MIDI-legal, fixes the missing Thumb bit on `DSP_READ_X_ADDR` (`0x08029345u`), and fixes legacy sidecar delete gap-fill offset.
- **Plaits/Braids Live FX Overhaul (`v5.2.178`, `WFFB2`)**: Rewrites `w_algo_pb_ext` into true stereo FX writing directly to `Y_SHP_L/R` (preserving external `Dry/Wet = 0%` passthrough across both roles and Open/Keyed), adds a Voice-3 Open-FX drone with smooth `25% -> 0%` release crossfade (zero bleed on silent ext or held chords), makes Role 0 a **Ring/AM Modulator** (+6 dB makeup) and Role 1 a **Modulated Wavefolder**, raises `w_poly_ext` `+6 dB`, skips `W_OSC2_MIX` external scaling on `ALGO 8..13`, applies Mid/Side width to processed output, and compacts 64-word stereo loops in `warps_dsp.py` (freeing `51 w` in Core 0 P-RAM).
- **LXR-02 & Resampler Audit Fixes (`v5.2.177`, both builds)**: Implements true cascaded 24 dB/oct `LP 24` (`F_LP2`, `X:$36E0..$36EB`) in place of the 12 dB alias, rescales LXR-02 `Bit Depth` (`v=1..15` → shifts `3..17`, `0xFFFFF8..0xFE0000`) so `v=15` crunches `-12 dB` hits instead of muting them, adds a 1-pole DC blocker (`LV_SH_Z`, `asr #7`) to `SH_ASYM`, fixes the resampler `RSMP_UL_READ_W` error-path deadlock when the SD queue is full, and guards `Clear + Pad` revert against overwriting an in-flight `rsmp_dsp_cmd`.
- **Warps / Plaits / Braids Deep Audit Passes (`v5.2.175`–`v5.2.176`, `WC64F`)**: Adds true Mid/Side stereo width on `ALGO 8, 10, 11, 13` + `w_algo_pb_ext` (+6 dB), fixes Doppler `ALGO 6` ITD sign + 512-word `Y_DOP_BUF` idle clear, removes DC and balances L/R panning on `ALGO 12` CZ/PD, routes `ALGO 8` Swarm center osc through `w_pb_saw_tri`, removes flat floor from `ALGO 11` Harmonic partials `k=1..5`, fixes Vocoder `ALGO 3` release curve & 3-voice cap, fixes `ALGO 7` BitCmp zero-DC threshold, fixes Unison 3-voice detune, fixes Presets `#86–#90` ratios and `#92` cutoff, and aligns `ct_live.html` formatters & `#saveBanner`.
- **Synth 1 Loudness Match & Live FX Fixes (`v5.2.161`, `WC64F`)**: Raises Synth 1 output to match Synth 2 (LXR-02) cleanly and fixes 3 Live FX routing edge cases when using Warps/Plaits/Braids engines as external audio processors.
- **Warps & LXR-02 Core 0 Optimizations + A36 USB Audio Hardening (`v5.2.158`–`v5.2.160`)**: Reduces Core 0 DSP56300 cycle load on both LXR-02 and Warps/Plaits/Braids with zero sound change and full 6-voice polyphony preserved, and hardens A36 USB Audio capture buffering against occasional crackles.
- **6 Plaits/Braids Engines in Warps (`v5.2.153`–`v5.2.156`)**: Adds `P: Swarm`, `B: Hard Sync`, `P: Chord`, `P: Harmonic`, `B: CZ / PD`, and `P: Metallic` (`ALGO 8..13`), 32 new factory presets (96 total, Pages 1–3; 64 user pack slots on Pages 4–5), and fixes Ext Role Carrier and Live FX Open routing for the new engines.
- **DSP & Flash Space Optimization (`v5.2.152`, both builds)**: Loopified the Core 0 USB Audio stereo packer (`1,374 w` → `319 w`, saving **`1,055` DSP56300 P-RAM words** and **`3,165 B` Flash**, bit-exact across all 28 slots) and relocated USB Audio A36 (`17,773 B` + `288 B` diag) into the dead stock DSP0 ROM hole (`0x080101F0..0x08018110`), freeing **`21,232 B`** at the flash tail plus **`14,480 B`** remaining in the hole.
- **USB Audio Out — 48 kHz 16-bit Stereo (`v5.2.148`–`v5.2.149`, both builds)**: Integrates MIT-licensed `CIRCUIT-AUDIO-HACKS` A36 UAC1 stereo audio capture alongside USB-MIDI (`Circuit Trk`, 48 kHz stereo input in DAWs). MSD / Easy Start defaults to **OFF** (moved to `SetupStore` word 2 bit 19 in `v5.2.149`) so USB Audio works out of the box without touching Advanced Setup, while `Shift + Power → Note` still toggles MSD ON/OFF normally.
- **Motion Recording Fix (`v5.2.147`)**: Fixed Synth 1 & Synth 2 `Rec + Play` knob automation recording and Step-Hold Parameter Locks to match stock `SynthMacroView` / `AutomationManager` routing cleanly.
- **Motion Sequencing & Step-Hold Parameter Locks (`v5.2.138`)**: Native **Rec + Play** knob automation recording, **Step-Hold** parameter locks, and **Clear + Knob** (40-tick) lane erasing work on **Synth 1 (Warps, `W44EF`)** and **Synth 2 (LXR-02, both builds; Stock Synth 1 remains 100% stock in `SF767`)**. Each of the 8 stock automation lanes remembers its recorded `(page, voice, shift)` target, stores raw 7-bit values, replays cleanly after switching knob pages or drum pads, and saves/loads inside `WL51` projects.
- **Stock Drum 1–4 Bottom-Row Hardware Controls (`v5.2.137`)**: On Drum 1–4 Track View (both builds), the previously unused bottom-row encoders now control **K1 = Pad Volume** (Orange LED, updates stock Drum Level), **K3 = Sample Start** (Cyan LED, `0–100%`), and **K5 = Sample End** (Purple LED, `0–100%`) via a non-destructive Core 0 DSP hook at `P:$20D7` (`X:$3730..$3737`, leaving stock `X:$00A3` and `X:$1D8D` sample tables untouched across all 64 samples and Sample Flip). Hold **Shift** for fine 1-step adjustment; settings persist in `WL51` projects and sync live with [`ct_live.html`](ct_live.html). Top-row `K2/K4/K6/K8` and Mixer/FX views remain untouched stock.
- **Silkscreen-Aligned Encoders**: Default Pages `0 / +1 / +2` (and `LXR -2`) align with the Circuit Tracks faceplate column-by-column (`1 Oscillator`, `2 Osc Mod`, `3 Amp Env`, `4 Filter Env`, `5 Filter Freq`, `6 Reso`, `7 Mod`, `8 FX`), while keeping standard Novation MIDI CCs intact.
- **Q20 Headroom Calibration (`v5.1.5`)**: Both Warps and LXR-02 Core 0 outputs are calibrated to **Q20 (`±0x0FFFFF`, −6.02 dB)** to match stock track mix levels cleanly with unity `LXR-02 → Warps` live chaining.
- **Project Save button fix (`v5.1.6`)**: Plain Save always reaches the stock Project Save flow, including from Synth Preset View. Shift+Save arms the custom user preset save.
- **Synth 1 Mixer Mute (`v5.1.7`)**: Tracks the stock Mixer mute state into the Warps DSP output stage, so muting Synth 1 silences its native engine output as well as its sequenced notes.
- **Project Save & Live FX Mute fix (`v5.1.8`)**: Preserves every stock save-call argument while appending WL51 state, and reads Synth 1's Mixer mute through Novation's parameter accessor so the Live FX Open DSP gate follows the pad state.
- **Save handler fix (`v5.1.9`)**: Preserves the original button-handler `r3` value across the view check and custom Save logic before handing the event to Novation's stock save workflow.
- **Project slot dispatch fix (`v5.2.0`)**: Preserves the original `r3` argument in the custom project-pad press and release view checks before passing those events to Novation's project handlers.
- **Synth 2 step LED idle state (`v5.2.2`)**: Empty steps keep the same stock LED color as empty steps on the other tracks; active hits, ratchets, and playhead remain overlaid.
- **Synth 1 octave position LEDs (`v5.2.4`)**: The two Note View octave pads now share one green and change brightness with the live four-step octave value, brightening one level per Octave Up and dimming per Octave Down.
- **Encoder and octave LED brightness markers (`v5.2.6`)**: Custom ring and Synth 1 octave-pad brightness share the tagged encoding; Novation’s stock animation codes pass through unchanged.
- **LED color diagnostic (`v5.2.7`)**: Synth 1 and Synth 2 Page +1 encoder rings temporarily use Cyan to isolate the red-only color failure; the Synth 1 Note View octave overlay reads the global UI manager.
- **Preset View track detection fix (`v5.2.39`)**: Preset View pads now show open user slots correctly on both synths — track detection reads the stock sub-view register instead of a guessed view offset, so the custom slot LED grid renders instead of falling back to stock factory-only LEDs.
- **LXR-02 loudness match (`v5.2.42`)**: LXR-02 master output reduced 25% (×0.75, ≈ −2.5 dB) to match Warps / Synth 1 loudness; per-voice balance and filtering unchanged.
- **Synth 1 slot expansion (`v5.2.43`)**: User preset slots expanded from 32 to 96 (160 total slots, UI Pages 1–5); saves that would collide with a host pack’s 16-bank limit are refused instead of corrupting the pack.
- **Native pack save fix (`v5.2.109`–`v5.2.113`)**: Shift+Save now writes correctly into added (non-stock) user packs — the pack dispatcher return codes are handled and LXR-02 creates missing banks, fixing “slot pads flash white, nothing saved” on packs added through Components.
- **Synth 1 octave pad brightness ladder (`v5.2.114`)**: Replaced the `v5.2.19` octave-pad flash sequence with a stateless three-level brightness ladder — both pads share neutral green at the middle octave, one step out brightens that direction’s pad (neutral → mid → full green), the opposite pad stays neutral, and the correct color shows immediately on first entry (no flash).
- **Octave ladder hardware read fix (`v5.2.115`)**: The `v5.2.114` ladder read a fixed model slot that is NULL on hardware, so stock colors leaked through (top pad light green, bottom white). The hook now follows stock’s Note View octave path exactly — view-mode gate byte plus the live track index (4–7) selecting the model slot — and all three brightness levels run through the proven tagged scaler path (neutral = ~10% floor), so the ladder renders on every track.
- **Octave ladder branch fix (`v5.2.121`)**: The `v5.2.114/115` ladder still failed on hardware (pads stuck at stock colors) — a duplicated hook label sent the UP direction down the wrong branch and the UP-clamp fell through to stock. Both fixed; the ladder now renders identically on hardware and emulator.
- **Octave ladder converter hook fix (`v5.2.123`)**: `v5.2.122` still rendered wrong on hardware (pads white, bottom pad dimming at the lowest octaves) — the ladder's brightness words entered stock's LED-converter loop, which only understands Novation's 60-entry tag table, so the palette words hit default cases and the out-of-range clamp values leaked through the converter tail. The hook now intercepts the converter loop and scales tagged palette words directly through the proven brightness scaler (neutral → mid → full green), so the ladder renders exactly as designed on hardware.
- **Delete user preset with Clear + pad (`v5.2.116`, fixes `v5.2.122`–`v5.2.123`)**: In Preset View, hold **Clear** and tap a user slot to permanently delete its pack record (S1 `64..159`, S2 `85..95`), confirmed by a red LED flash; factory slots and failed deletes fall through to a normal preset load. The delete path was passing the user-range threshold (64/85) to the engine as the track argument, so every delete was rejected — fixed by passing the live track register (`v5.2.122`). `v5.2.123` fixes the opposite symptom (pads deleting presets even with no modifier held): the Clear-flag read loaded the Clear object's parameter store into the wrong register, so the accessor queried a garbage store; it now loads the store into the register the accessor expects, and the delete only fires when the Clear object's own store reports Clear active.
- **Encoder ring LED pulse preservation (`v5.2.5`)**: Custom ring brightness uses a tagged value; Novation’s stock animation codes pass through unchanged, preserving Mixer and other stock-view LED behavior.
- **Shift + drum mute (`v5.2.129`)**: Shift+pad mute toggle on the Synth 2 Note View bottom rows (`pads 16..31` = drums `0..15`) writes a `uint16` mask at `O_S2_MUTE` and arms `O_S2_MSWAL` so the release hook swallows the whole press/release pair (no stock flow, no `DE_NOTE`, no `REC_OFF`). The LED wrap recolors muted drum pads `COL_RED` in Note View, and the engine gates note-on voice allocation plus the per-voice ring `g_vol` off the mirrored mask (`0x20046036`) polled in `de_sync_dsp`.
- **Native Pack Preset Storage (`v5.2.3`, `Shift + Save → Tap Pad`)**: With a user pack selected, stores Warps and LXR user records in the unused 172-byte padding of stock synth patch records. Circuit Hacks-style Components hooks retain those records when a pack bank is rewritten. Existing sidecar files from older builds remain loadable.
- **Stock Project Persistence (`WL51`, `v5.2.3`)**: Captures Synth 1 + Synth 2 edits in the project session tail through the fixed stock session object, then calls Novation's stock project saver so sequences and the custom synth state are saved together. Load and New continue through the stock project flow.
- **4-Mode MIDI Thru + Ch 16 CC 27 Fix + Cortex-M7 I-Cache**: Selectable Thru modes (`Thru / Out 2 / Merge / Filter`), Ch 16 crash fix, zero live SPI PCM DMA (`0` static cracks), and Cortex-M7 I-Cache enabled at reset.

---

## Controls Summary

See [`manual.html`](manual.html) for complete per-page knob tables, shifted functions, LED colors, Audio Input Matrix wiring, and full MIDI CC / NRPN references.

| Track | Page Switch | Knob Pages | User Save |
| :--- | :--- | :--- | :--- |
| **Synth 1 (Warps)** | `Octave ▼ / ▲` in Note/Track View (`Shift + ▼/▲` in Preset View; both reset to `0`) | **Page `0`**: Core & Filter · **Page `+1`**: Env/Mod/Unison · **Page `+2`**: LFO/Pan/Delay/Rev · **Page `-1`**: Ext Audio Matrix | Select a user pack, then Preset View → **Shift + Save** → Tap Pad (`96..159`) · **Clear + Tap Pad** deletes a user slot (red flash) |
| **Synth 2 (LXR-02)** | `Octave ▼ / ▲` in Track/Note View (`Shift + ▼/▲` in Preset View) | **Page `0`**: Voice/Filter · **Page `+1`**: Osc/FM/Click · **Page `+2`**: AEGs & Mod · **Page `-1`**: LFO/X-Mod/Drive · **Page `-2`**: Mix/Morph | Select a user pack, then Preset View → **Shift + Save** → Tap Pad (`85..95`) · **Clear + Tap Pad** deletes a user kit (red flash) |
| **Drums 1–4 (Stock PCM)** | Track View (per-pad across `4×64` slots) | **K1**: Volume · **K3**: Sample Start · **K5**: Sample End · **K2/4/6/8**: Stock Pitch/Decay/Dist/EQ | Long-press **Record** (≥ 500 ms) → 4-beat count-in → unique `1:/S0001.WAV..1:/SFFFF.WAV` + per-project `WL51` `'R','S'` save & background reload · **Clear + Pad** reverts that track+pad (non-destructive on SD) |

---

## Verified Build Metadata (`v5.2.192`, Markers `WFF28` / `S31AF`)

| Metric | Warps Dual Engine (`WFF28`, Recommended) | Stock Synth 1 + LXR-02 (`S31AF`) |
| :--- | :--- | :--- |
| **Base Firmware** | Official Novation Circuit Tracks `1.2.1 (build 4486)` | Official Novation Circuit Tracks `1.2.1 (build 4486)` |
| **Patched `.bin` (Local)** | `449,248 B` (`0x6dae0`, end `0x0807DAE0`) · CRC32 `0xbe184233` | `441,404 B` (`0x6bc3c`, end `0x0807BC3C`) · CRC32 `0x7ecefc05` |
| **Patched `.bin` SHA-256** | `78e5ebc98681f53a0415f086a71efbc14db58912f6c32608828bd1bfc3f6a9e4` | `dff7d2acc604b65f6539a8bd81be0e5614ee01ecd8f072475d74308219234897` |
| **Patched `.syx` (Local)** | `617,761 B` (`circuittracks-4486-WARPS-LXR-NATIVE.syx`) | `606,981 B` (`circuittracks-4486-STOCK-S1-LXR.syx`) |
| **Patched `.syx` SHA-256** | `f1010c602bf702062f47fefa60769c2c9a18e0698f43a19e3dc0be40729b7794` | `2b0b7c83d30d35dc65dee41589301e229138c9d2e78fa4b53d3ed13096dba612` |
| **Core 0 DSP56300 Footprint** | Warps + 6 Plaits/Braids `3,322 w` + LXR `1,687 w` + Perf FX `815 w` + Drum SE/Ov `92 w` + USB Audio `354 w` = `16,362 / 16,384 w` (`22 w` free; `P:$22A3..$25D1`, Dub Echo `X:$74000..$77FFF`, `LXR_BITE_Z` `X:$3679..$367E`, LP24 `X:$36E0..$36EB`, Drum Ov `X:$36EC..$36F4`, USB capture `X:$3740..$3B43` & `X:$3C10..$3CEB`) | Stock S1 (`0 w`) + LXR `1,687 w` + Perf FX `684 w` + Drum SE/Ov `92 w` + USB Audio `354 w` = `13,694 / 16,384 w` (`2,690 w` free; Nova wavetables `X:$72000..$7BBFF` untouched) |
| **STM32 Flash Layout** | USB Audio A36 `19,677 B` (`0x080101F0`) · ARM Hooks `3,086 B` (`0x0805D000`, `1,010 B` free) · C Engine `75,292 B` (`0x0805E000`, `.data = 0 B`, `852 B` free in `.bss`) · end `0x0807DAE0` (`8,992 B` free before `0x0807FE00`) | USB Audio A36 `19,677 B` (`0x080101F0`) · ARM Hooks `2,966 B` (`0x0805D000`, `1,130 B` free) · C Engine `75,292 B` (`0x0805E000`, `.data = 0 B`, `852 B` free in `.bss`) · end `0x0807BC3C` (`16,836 B` free before `0x0807FE00`) |
| **Legal Patcher (`ct_uploader.html`)** | `copy=313,943 B`, `fill=14,156 B`, `add=121,149 B`, `leaks8=0`, `unchanged_stock=0`, `unchanged_dsp=0` | `copy=315,889 B`, `fill=14,276 B`, `add=111,239 B`, `leaks8=0`, `unchanged_stock=0`, `unchanged_dsp=0` |

---

## Building & Auditing From Source

### Prerequisites
- `arm-none-eabi-gcc` (`make`, `objcopy`, `objdump`, `nm`)
- `python3` (`3.9+` standard library for firmware build & `ct_uploader.html` generation/audit)
- An unmodified local copy of official `circuittracks-firmware-4486.syx` saved to `stock/circuittracks-firmware-4486.syx` (gitignored)
- *Optional (for emulators & regenerating DSP asm cache)*: `pip install -r tools/requirements.txt` (`capstone`, `unicorn`) and `dsptool` at `ext/bin/dsptool` (already cached in [`tools/dsp_asm_cache.json`](tools/dsp_asm_cache.json) so normal builds do **not** require `dsptool`)

### Build Commands

```bash
# 1. Compile the STM32 Cortex-M4/M7 C dual engine (port/build/dual_engine.bin)
make -C port clean all

# 2. Assemble DSP56300 + ARM hooks, patch stock 4486, and regenerate ct_uploader.html
#    Outputs gitignored .bin/.syx/manifest.json into build/dual_drum/
python3 tools/build_dual_drum.py --stock stock/circuittracks-firmware-4486.syx

# 3. Audit ct_uploader.html (verifies zero leaked stock slices and byte-exact output)
python3 tools/make_patch_uploader.py --audit ct_uploader.html \
  --expect-bin build/dual_drum/circuittracks-4486-dual-drum.bin \
  --expect-syx build/dual_drum/circuittracks-4486-dual-drum.syx
```

### Verification Suite (Requires `capstone`, `unicorn`, `ext/bin/dsptool`)

```bash
python3 tools/emu_perf_fx_dsp.py
python3 tools/emu_warps_dsp.py
python3 tools/emu_lxr_dsp.py
python3 tools/emu_dual_drum.py
python3 tools/emu_dual_exec.py
python3 tools/emu_resampler.py
python3 tools/emu_drum_per_pad.py
```

---

## Repository Structure

```text
.
├── README.md                 # Project overview, build guide, checksums
├── LICENSE                   # MIT license + legal scope & third-party notices
├── .gitignore                # Excludes all .syx/.bin/ELF outputs, stock/, ext/, build/
├── ct_uploader.html          # Legal zero-stock-bytes client-side patcher & Web-MIDI flasher
├── ct_live.html              # Live USB-MIDI staggered knob monitor & Drum 1-4 companion
├── manual.html               # Complete interactive user manual & CC/NRPN reference
├── port/                     # STM32 Cortex-M4/M7 C engine (Warps + LXR-02 + SD/WL51/Telem)
│   ├── Makefile
│   ├── dual_engine.ld
│   ├── dual_engine_entry.c
│   ├── warps_port.c / warps_data.h
│   ├── lxr_port.c
│   └── include/              # Packed ROM tables & kit parameter definitions
└── tools/                    # DSP56300 assemblers, ARM patch builder, uploader & test suites
    ├── build_dual_drum.py
    ├── make_patch_uploader.py
│   ├── dual_drum.py / warps_dsp.py / lxr_dsp.py / perf_fx_dsp.py / icache.py
│   ├── ct_fw.py / dsp56.py / dspasm_cache.py / dsp_asm_cache.json / thumb.py
│   ├── dspemu.py / dsptool_path.py / requirements.txt
│   └── emu_perf_fx_dsp.py / emu_warps_dsp.py / emu_lxr_dsp.py / emu_dual_drum.py / emu_dual_exec.py
```

---

## Credits & License

- **Project Code & Tools**: Released under the **MIT License** — see [`LICENSE`](LICENSE).
- **Mutable Instruments Warps & Parasites**: Algorithms inspired by Émilie Gillet (MIT) and Matthias Puech (MIT).
- **Erica Synths / Sonic Potions LXR-02**: Drum synthesis topology modeled after LXR-02 (factory kit definitions used by permission).
- **Circuit Hacks Infrastructure**: Firmware framing and DSP56300 tooling derived from Circuit Hacks (MIT).
- **Disclaimer**: This project is an independent community modification and is not affiliated with or endorsed by Focusrite / Novation.
