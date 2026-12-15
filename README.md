# Novation Circuit Tracks — Native DSP56300 Dual Engine Mod (`v5.2.115` / `W92C1`)

Custom firmware modification for **Novation Circuit Tracks** (`1.2.1 build 4486`) that runs two native Freescale DSP56300 engines side-by-side inside Core 0 P-RAM while keeping stock **PCM Drums 1–4**, **MIDI Tracks 1–2**, **sequences**, **Master FX**, and sample data intact. User synth records live in unused patch-bank padding inside the current native pack:

- **Synth 1 → Mutable Instruments Warps (Parasites Firmware)**: 4-voice poly/mono/legato/unison synthesizer & live audio processor with 8 algorithms, post-shaper Cytomic ZDF filters (`LP12 / BP12 / HP12 / Ladder 24 dB`), 1 ms HAL-clocked LFO, 10-source Audio Input Matrix, 64 factory presets, and 96 native-pack user slots.
- **Synth 2 → Erica Synths LXR-02 (16-Pad Drum Machine)**: 16 independent drum pads pooled across 6 universal DSP56300 voices with atomic zero-split slot flushing, per-pad editing + Shift Control-All, 1:1 sequencer scale/root bypass, 6-microstep ratchets, 85 factory kits, and 11 native-pack user slots.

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
2. **Patch locally**: Open [`ct_uploader.html`](ct_uploader.html) in Google Chrome or Microsoft Edge (Web MIDI enabled), select `circuittracks-firmware-4486.syx`, choose the **v5.2.115** build shown in the uploader (or **`STOCK`** to restore official `1.2.1`), and optionally save a personal patched `.syx` backup.
3. **Enter bootloader & flash**: Power on Circuit Tracks while holding **Scales + Preset + Note**, connect USB, and click **Flash** in `ct_uploader.html`.
4. **Live companion (optional)**: Open [`ct_live.html`](ct_live.html) over USB-MIDI (SysEx enabled) to inspect active presets, pages, selected LXR-02 pad, Warps external routing, and all 8 staggered encoders live.

---

## Key Features

### Synth 1 — Warps Parasites (4-Voice + Live Audio FX)
- **8 Native DSP56300 Algorithms**: `Cross-Fold`, `Ring Mod`, `TZ-FM`, `Vocoder` (±16 semi formant shift), `Chebyshev` (with unconditional 37 Hz post-shaper DC blocker), `Freq Shifter` (deadbanded quadratic rate + Hilbert SSB), `Binaural Doppler` (`FB/WIDTH` ITD control), and `Bit / Cmp`.
- **Post-Shaper ZDF Filter**: Cytomic SVF `LP12 / BP12 / HP12` and bass-compensated self-oscillating `Ladder 24 dB` filter, keytracking, ADSR + split mod envelope, glide, stereo pan, pitch bend (`0xE0` + `CC 42`), and 1 ms HAL-clocked LFO.
- **10-Source Audio Input Matrix (Page `-1`)**: Feed Internal, `LXR-02` (`EXT SRC = 1`), Codec `Audio In 1 / 2 / 1+2`, pre-fader `Drum 1–4`, or `All Drums` into Warps as Carrier or Modulator, with Mixer-Mute Wet-Only Pre-Fader routing and Live FX Open vs Keyed Gate.
- **160 Preset Slots**: 64 factory presets (Pages 1–2) + 96 native-pack user slots (Pages 3–5).

### Synth 2 — Erica Synths LXR-02 (16-Pad Pooled Drum Engine)
- **16 Independent Pads, 6 Pooled DSP Voices**: Bottom grid pads 17–32 (MIDI notes 36–51) dynamically allocate 6 universal DSP56300 slots with quietest-slot anchor protection, smooth `0.66 ms` anti-click ramps, inline C¹ soft-saturation (`0` inner-loop `rep #24` IRQ blackouts), and 8:1 master polyphonic limiting.
- **Sculpt Per-Pad or Control-All**: Tap any pad to edit it independently, or hold **Shift** while turning an encoder for Control-All across the kit.
- **1:1 Sequencer Scale/Root Bypass & Ratchets**: Bypasses Novation scale quantization and project root transposition on Synth 2 so every sequencer pad plays 1:1 across all scales/roots, plus 6-microstep drum ratcheting.
- **96 Kit Slots**: 85 sanitized factory kits (Pages 1–3) + 11 native-pack user slots (Page 3), Kit Morph, and full MIDI CC + per-pad NRPN control.

### Hardware Integration, Saving & Telemetry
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
- **Native Pack Preset Storage (`v5.2.3`, `Shift + Save → Tap Pad`)**: With a user pack selected, stores Warps and LXR user records in the unused 172-byte padding of stock synth patch records. Circuit Hacks-style Components hooks retain those records when a pack bank is rewritten. Existing sidecar files from older builds remain loadable.
- **Stock Project Persistence (`WL51`, `v5.2.3`)**: Captures Synth 1 + Synth 2 edits in the project session tail through the fixed stock session object, then calls Novation's stock project saver so sequences and the custom synth state are saved together. Load and New continue through the stock project flow.
- **4-Mode MIDI Thru + Ch 16 CC 27 Fix + Cortex-M7 I-Cache**: Selectable Thru modes (`Thru / Out 2 / Merge / Filter`), Ch 16 crash fix, zero live SPI PCM DMA (`0` static cracks), and Cortex-M7 I-Cache enabled at reset.

---

## Controls Summary

See [`manual.html`](manual.html) for complete per-page knob tables, shifted functions, LED colors, Audio Input Matrix wiring, and full MIDI CC / NRPN references.

| Track | Page Switch | Knob Pages | User Save |
| :--- | :--- | :--- | :--- |
| **Synth 1 (Warps)** | `Octave ▼ / ▲` in Note/Track View (`Shift + ▼/▲` in Preset View; both reset to `0`) | **Page `0`**: Core & Filter · **Page `+1`**: Env/Mod/Unison · **Page `+2`**: LFO/Pan/Delay/Rev · **Page `-1`**: Ext Audio Matrix | Select a user pack, then Preset View → **Shift + Save** → Tap Pad (`64..159`) · **Clear + Tap Pad** deletes a user slot (red flash) |
| **Synth 2 (LXR-02)** | `Octave ▼ / ▲` in Track/Note View (`Shift + ▼/▲` in Preset View) | **Page `0`**: Voice/Filter · **Page `+1`**: Osc/FM/Click · **Page `+2`**: AEGs & Mod · **Page `-1`**: LFO/X-Mod/Drive · **Page `-2`**: Mix/Morph | Select a user pack, then Preset View → **Shift + Save** → Tap Pad (`85..95`) · **Clear + Tap Pad** deletes a user kit (red flash) |

---

## Verified Build Metadata (`v5.2.123`, Marker `WDBBC`)

| Metric | Value |
| :--- | :--- |
| **Base Firmware** | Official Novation Circuit Tracks `1.2.1 (build 4486)` |
| **Patched `.bin` (Local)** | `439,708 bytes` (`0x6b59c`, Flash end `0x0807B59C`) · CRC32 `0x64668bad` |
| **Patched `.bin` SHA-256** | `9b018ae149f639d370820200462b00ecfe59985639c4cb0df8a338a330589787` |
| **Patched `.syx` (Local)** | `604,649 bytes` |
| **Patched `.syx` SHA-256** | `f08dc8e53ce99cb533f130bb715a4751b4d405952ecd6ed6d492520be187b1b7` |
| **Core 0 DSP56300 Footprint** | Warps `3,103 w` + LXR-02 `2,077 w` (+ stock) = `16,087 / 16,384 words` P-RAM |
| **STM32 Flash Layout** | ARM Hooks `4,090 B` (`0x0805D000`) · C Engine `69,948 B` (`0x0805E000`) · M7 Reset/ICache `82 B` (`0x0807ADC8`) · Ext Hooks `1,920 B` (`0x0807AE1C..0x0807B59C`) |
| **Legal Patcher (`ct_uploader.html`)** | `copy=348,399 B`, `fill=570 B`, `add=90,739 B`, `leaks8=0`, `unchanged_stock=0`, `unchanged_dsp=0` |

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
python3 tools/emu_warps_dsp.py
python3 tools/emu_lxr_dsp.py
python3 tools/emu_dual_drum.py
python3 tools/emu_dual_exec.py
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
    ├── dual_drum.py / warps_dsp.py / lxr_dsp.py / icache.py
    ├── ct_fw.py / dsp56.py / dspasm_cache.py / dsp_asm_cache.json / thumb.py
    ├── dspemu.py / dsptool_path.py / requirements.txt
    └── emu_warps_dsp.py / emu_lxr_dsp.py / emu_dual_drum.py / emu_dual_exec.py
```

---

## Credits & License

- **Project Code & Tools**: Released under the **MIT License** — see [`LICENSE`](LICENSE).
- **Mutable Instruments Warps & Parasites**: Algorithms inspired by Émilie Gillet (MIT) and Matthias Puech (MIT).
- **Erica Synths / Sonic Potions LXR-02**: Drum synthesis topology modeled after LXR-02 (factory kit definitions used by permission).
- **Circuit Hacks Infrastructure**: Firmware framing and DSP56300 tooling derived from Circuit Hacks (MIT).
- **Disclaimer**: This project is an independent community modification and is not affiliated with or endorsed by Focusrite / Novation.
