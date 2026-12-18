# AETHER-FM1

**Tactile 2D Acoustic Physics & Frippertronics Ambient Synthesizer Firmware for the M-VAVE FM-1**

> **[▶ Play Live in Browser](https://flierelier.github.io/aether-fm1/play.html)** · **[Read the English Web Manual](https://flierelier.github.io/aether-fm1/)** · **[Flash Directly in Chrome (HTTPS Web MIDI)](https://flierelier.github.io/aether-fm1/flash.html)** · **[Download English PDF Manual](https://flierelier.github.io/aether-fm1/AETHER-FM1-Manual-EN.pdf)** · **[GitHub Releases](https://github.com/Flierelier/aether-fm1/releases)**

![AETHER-FM1](card.png)

AETHER-FM1 transforms the M-VAVE FM-1 pocket hardware synth into a dedicated, overload-proof standalone ambient instrument inspired by **Brian Eno** (*Music for Airports*, *Discreet Music*, *Apollo*, *The Plateaux of Mirror*, *Ambient 4: On Land*, *Thursday Afternoon*) and **Robert Fripp** (*Frippertronics*, *Evening Star*).

Instead of a linear step sequencer, sound emerges from a living **2D gravity & acoustic physics space** on the 240×240 color TFT display, paired with dual asynchronous Frippertronics tape loops, quadrature stereo chorus, 16-bit warm ping-pong delay, and a 4-line shimmer reverb.

---

## Key Features

- **2D Tactile Acoustic Physics Ecosystem (30 Hz control task):**
  - **Drone Planets (P1–P3):** Warm dual-oscillator + sub-oscillator gravity wells with breathing filter tides. **Manually playable** (hold any key ≥ 0.25 s or press `SEL`) with a configurable time limit (`4–24 s`) and a velvety ~7.5 s exponential fade-out to silence.
  - **Particles (up to 6):** Silent drifting light fireflies that glide along gravitational orbits, softly exciting resonators and granular clouds while preserving genuine pockets of silence.
  - **Granular Nebulas (N1–N2):** Movable, scalable cloud fields playing linearly interpolated overlapping ambient pad grains.
  - **Resonator Lines (R1–R4):** Movable & tiltable virtual strings/bars that visibly vibrate and trigger soft-attack FM harp/celesta/bell tones.
- **8 Built-in Brian Eno Ambient Presets (`PRESETS` encoder):**
  1. `1/8 EVENING STAR` — C Lydian · Eno Felt · warm dual planets & Frippertronics
  2. `2/8 AIRPORTS` — C Lydian · Eno Felt · 0.5× (9.3 s) asynchronous tape loops & dual choir nebulas
  3. `3/8 DISCREET` — D Dorian · Warm Choir · self-generating ecosystem-to-tape loop system
  4. `4/8 APOLLO` — C Lydian · Fripp Sustain · lush Lanois/Eno octave shimmer
  5. `5/8 PLATEAUX` — D Dorian · Eno Felt · silver glass nebula & three sparkling strings
  6. `6/8 ON LAND` — A Minor Pentatonic · Warm Choir · nocturnal reverse/half-speed shadows
  7. `7/8 HIRAJOSHI` — F# Hirajoshi · Glass Harp · meditative shrine chime cage
  8. `8/8 THURSDAY` — Just Intonation · Fripp Sustain · pure harmonic ratios & reverse tape
- **Zen Meditative Randomizer (hold `ARP` 0.5 s or `HOME + ARP`):** Generates an infinite variety of guaranteed calm, consonant, non-harsh ambient worlds with slow-swelling pads and clean tape transitions (saved permanently via `HOME + SAVE`).
- **True Silence & Distant Reverb Memory (`PLAY` → `STILLNESS`):** Pause physics and fade drones smoothly into pure stillness while only the distant, warmly damped Shimmer Reverb memory lingers — keyboard remains playable at all times.
- **Studio Effects Chain (100% Pure 32-Bit Fixed-Point DSP in SRAM):**
  - **Dual Asynchronous Frippertronics Tape** (1 : 1.56 ratio — L: 2.97 s / 5.94 s @ 0.5×, R: 4.64 s / 9.28 s @ 0.5×, Overdub/Hold, Reverse, Tape Wipe)
  - **Quadrature Stereo Chorus** (liquid 0.28 / 0.34 Hz Dimension-D/Juno stereo width)
  - **16-bit Warm Ping-Pong Delay** (118–716 ms per side, click-free time slew, analog BBD damping)
  - **4-Line Hadamard FDN Shimmer Reverb** with infinite **Freeze (`SEQ`)**
- **100% Overload-Safe Engineering:** Zero `malloc`, zero float/division/64-bit math in the 44.118 kHz SRAM audio IRQ, ~150 KiB free runtime heap (>3× SDK minimum), ~22 FPS band-DMA LCD rendering, full USB-MIDI, BLE-MIDI & USB-Audio support.

---

## Hardware Control Map (M-VAVE FM-1)

- **Left Encoders (always active):** `MASTER` Volume · `PRESETS` 8 Eno Presets · `SELECT` Object (`P1–P3`, `N1–N2`, `R1–R4`) · `ALGORITHM` 6 Scales (`LYD / DOR / PEN / HIR / JST / MIC`) · `OCT − / ＋` Octave
- **Pages (`KNOB 1–4` with live bottom LCD labels):**
  - `HOME`: Gravity · Time · Chord (`I–VI`) · Friction
  - `FX` (1st press → `FX1`): Shimmer Mix · Shimmer Decay · Tape Mix · Tape Decay
  - `FX` (2nd press → `FX2`): Stereo Chorus Mix · Ping-Pong Mix · Ping-Pong Time (ms) · Ping-Pong Feedback
  - `LFO`: Tape Loop Length · `0.5×` Speed · Reverse · Freeze
  - `ENV`: Play Voice (`FELT / FRIP / HARP / CHOR`) · Drone Level · Drone Max Time (`4–24 s`) · Drone Cutoff
  - `EDIT` *(live 2D canvas!)*: Pos X · Pos Y · Mass/Size/Tilt · Cutoff/Density/Harmonicity (`EDIT + SEL` = Mute)
  - `GLO`: Live CPU / SRAM / Overruns / Battery + Scale · Preset · Shimmer Octave · Eco Send
- **Performance Buttons:** `PLAY` Run / `STILLNESS` · `REC` Tape Overdub / Hold · `SEL` Manual Timed Drone Swell · `ARP` Short = Kinetic Pulse / Hold 0.5 s = **Zen Random** · `SEQ` Shimmer Freeze · `SAVE` Short = Tape Wipe / `HOME + SAVE` = Save to Flash

---

## Try in Browser, Installation & Flashing

- **▶ Play Live in Browser (No Hardware Needed):** Launch the real compiled AETHER-FM1 WebAssembly firmware at [https://flierelier.github.io/aether-fm1/play.html](https://flierelier.github.io/aether-fm1/play.html) — playable with mouse/touch, computer keyboard, or USB/BLE MIDI keyboard, complete with the live 240×240 2D gravity display and 44.1 kHz stereo DSP!
- **One-Click Browser Flasher (Mac / Windows / Linux):** Open the live HTTPS Web MIDI flasher at [https://flierelier.github.io/aether-fm1/flash.html](https://flierelier.github.io/aether-fm1/flash.html) in Google Chrome or Edge, connect your M-VAVE FM-1 via USB-C, open **Device Update**, and click **Start Update**. Official stock M-VAVE V15 recovery firmware is included in the same tool.
- **Standalone Firmware File:** Download `FM1_OFFICIAL_OPEN.fwsc` from [GitHub Releases](https://github.com/Flierelier/aether-fm1/releases) (for M-UPGRADE or offline Web MIDI flashing).
- **Manuals:**
  - **English Web Manual (Live Website):** [https://flierelier.github.io/aether-fm1/](https://flierelier.github.io/aether-fm1/)
  - **English Illustrated PDF Manual:** [AETHER-FM1-Manual-EN.pdf](https://flierelier.github.io/aether-fm1/AETHER-FM1-Manual-EN.pdf) (also attached to Releases)
  - **Dutch Illustrated PDF Manual:** `AETHER-FM1-Handleiding.pdf` (attached to Releases)

---

## Building from Source

Built automatically via GitHub Actions (`.github/workflows/build-aether-fm1.yml`) using the official M-VAVE `fm1_open` SDK and JieLi Windows toolchain 2.5.3:

```powershell
.\sdk\Build.ps1 -Package -Toolchain C:\JL\pi32 -SourceUrl https://github.com/Flierelier/aether-fm1
```

---

## License & Attribution

- **Application Code (`app/`):** [GPL-3.0-only with the FM1 SDK linking exception](LICENSE.md).
- **Device Engine & SDK (`sdk/`):** Built on the official open-source [M-VAVE `fm1_open`](https://github.com/m-vave/fm1_open) SDK. Retain all applicable [SDK terms, third-party licenses, and notices](THIRD_PARTY.md) when redistributing.
