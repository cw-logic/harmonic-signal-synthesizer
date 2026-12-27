# Harmonic Signal Synthesizer (谐波信号合成器)

![MCU](https://img.shields.io/badge/MCU-MSP430FR2355-red?style=flat-square&logo=texasinstruments&logoColor=white)
![Language](https://img.shields.io/badge/Language-Embedded%20C-lightgrey?style=flat-square&logo=c&logoColor=white)
![DAC](https://img.shields.io/badge/DAC-12--bit%20SAC0%20%40%2048%20kHz-blue?style=flat-square)
![HMI](https://img.shields.io/badge/HMI-TJC%20Touch%20Screen-9cf?style=flat-square)
![Contest](https://img.shields.io/badge/Contest-EDC%20Training%20Task%2013-orange?style=flat-square)

A complete, single-MCU **harmonic waveform synthesizer**: up to **9 harmonics** of a **1 Hz – 1 kHz** fundamental, with independent **10 mV-step amplitude** and **1°-step phase** control, a **precomputed 4096-point dual-buffered wave table** stored in FRAM, a 12-bit SAC0 DAC running at **48 kHz**, a **7th-order Bessel low-pass filter**, a relay-switched **20 dB π-attenuator** (50 Ω matched) for clean 10 mV-level outputs, and an **offline-measured phase predistortion lookup table**.

Built and verified as the 2026 spring Electronic Design Contest training task, sophomore year.

---

## Live Demo

**Touch HMI — edit harmonic amplitude with the on-screen keypad, waveform and bar chart update in real time:**

![HMI demo](docs/images/demo-hmi.gif)

**Benchtop — oscilloscope + HMI while parameters are tuned (synthesized multi-harmonic waveform on the scope):**

![Benchtop demo](docs/images/demo-tuning.gif)

| Complete Hardware Setup | HMI Screen (Waveform + Harmonic Bars + Parameter Table) |
|---|---|
| ![Setup](docs/images/hardware-setup.jpg) | ![HMI](docs/images/screen-hmi.jpg) |

---

## Task Requirements vs. Implementation

The training task sheet (150-point rubric; the internal task document itself is not redistributed) defines five basic and six advanced goals. Realized status:

| # | Requirement | Status & Notes |
|---|---|---|
| (1) | Harmonic synthesis, f0 1–100 Hz step 1 Hz, ≥5 harmonics, amp 0–1 V step 10 mV, phase 0–360° step 10° | ✅ **f0 1–1000 Hz step 1 Hz, 9 harmonics**, amp 0–1 V (100 steps × 10 mV), phase 0–360° step 1° |
| (2) | Sine output without visible distortion, frequency accuracy < 1e-5, amplitude error < 4% or 10 mV; relay-switched 50 Ω π-attenuator | ✅ 32-bit DDS phase accumulator (LSB ≈ 0.0112 Hz ⇒ FTW quantization error < 6e-6 even at 1 Hz); relay P3.5 switches the π-network into the signal path |
| (3) | LPF removes DAC quantization noise, SFDR > 40 dB for single-harmonic output | ✅ 7th-order Bessel LPF + "full-scale + precision attenuation" architecture; measured FFT screenshots: 1 V output (`sfdr-1v.png`) and 10 mV output (`sfdr-10mv.png`, **SFDR better than 35 dB** per design report) |
| (4) | Local display of all settings, spectrum components, per-harmonic waveform and the composed waveform | ✅ TJC touch HMI: composed waveform plot, 9-bar amplitude chart (Order 1–9), full parameter table (Order / Amp / Phase / Switch), tap-to-edit numeric keypad, live fundamental frequency |
| (5) | Power-on default random parameter mode, refreshed every 20 s | ✅ Boots into random mode (sine / square / triangle, 10–1000 Hz, amp 10–100) refreshed **every ~5.6 s** (faster than the 20 s requirement); exits when the user touches the screen |
| (6) | Extend f0 to 1 kHz, SFDR > 35 dB | ✅ Full 1–1000 Hz range implemented |
| (7) | Extend to 9 harmonics, SFDR > 35 dB | ✅ 9 harmonics (fundamental + 2nd…9th) |
| (8) | Phase step down to 1° | ✅ 1° step via rotary encoder / keypad (`pcw = angle × 2³²/360`) |
| (9) | Design both Butterworth and Bessel filters, phase error within ±3° | ✅ Both simulated in Multisim and compared; **7th-order Bessel** selected and built (swept 10 Hz–9 kHz). Uncompensated phase error reaches ≈ −8° at 1 kHz (see `scope-phase-before.jpg`) |
| (10) | Phase calibration method, phase error within ±1° | ✅ Offline digital predistortion LUT (91 entries, 100 Hz grid) from the measured linear fit **y = −0.0074x + 0.2621 (R² = 0.9998)**. Residual error reduced to **±2°** (see `scope-phase-after.jpg`); ±1° not reached — reported honestly, attributed to sweep-reading error in the fit |
| (11) | Optional: phone APP / mini-program control | ⛔ Not implemented — local TJC touch HMI used instead |
| (12)–(14) | Manual / notes, full acceptance video, summary report | ✅ 25-page design report (`docs/design-report.pdf`), 240 s acceptance video (Release), project exhibition board (`docs/exhibition-board.pdf`) |

---

## System Architecture

### Signal Chain

```
MSP430FR2355 @ 24.576 MHz (XT1 32.768 kHz × FLL 750)
   │
   ├─ SAC0 12-bit DAC  (P1.1, VREF = 2.5 V, TB2.1-triggered, Fs = 48 kHz)
   │      └─ 4096-pt dual-buffered wave table (ping/pong in FRAM, 16 KB)
   │
   ├─ AD823ARZ subtractor + REF3312 (1.25 V)  → removes 1.25 V DC bias, bipolar output
   │
   ├─ HFD2/005-S relay (P3.5 → S9014 driver)  → inserts 20 dB π-attenuator for small signals
   │      └─ 20 dB, 50 Ω in/out  (everythingRF: R1 = 61.11 Ω, R2 = 247.5 Ω)
   │
   ├─ 7th-order Bessel LPF  → removes DAC quantization noise & images, flat group delay
   │
   └─ BNC output, 50 Ω
```

| System Block Diagram | Full Schematic (JLCEDA) |
|---|---|
| ![Block](docs/images/fig_system-block.png) | ![Schematic](docs/images/fig_schematic.png) |

| Hardware — Front | Hardware — Back |
|---|---|
| ![front](docs/images/fig_hardware-front.png) | ![back](docs/images/fig_hardware-back.png) |

### Pin Map (firmware-authoritative)

| Function | Pin | Notes |
|---|---|---|
| SAC0 DAC output | P1.1 | `SAC0DAC = DACLSEL_2 | DACSREF_1`, TB2.1 trigger |
| TJC HMI UART TX/RX | P1.6 / P1.7 | UCA0, 38400 8N1 (BR = 24576000 / (38400×16) = 40) |
| Relay control (π-attenuator) | P3.5 | High = attenuator in path (small-signal mode) |
| Rotary encoder A / B / SW | P2.0 (INT) / P6.4 / P3.7 | A-phase rising-edge interrupt, direction from B phase |
| Key: frequency mode | P2.1 | Falling-edge interrupt |
| Key: select harmonic (1→9 cycle) | P2.2 | Falling-edge interrupt |
| Key: phase mode | P2.4 | Falling-edge interrupt |
| Key: amplitude mode | P2.5 | Falling-edge interrupt |
| External crystal | P2.6 / P2.7 | XT1 32.768 kHz → FLL ×750 → SMCLK 24.576 MHz |

> Note: comments in `external_control.h` list an older key mapping — the `PORT2_ISR` in `main.c` is authoritative (as tabulated above).

---

## Key Design Details (straight from the firmware)

### 1. Precomputed dual-buffer wave table — from "real-time" to "precomputed"
The first naive design summed 9 DDS phase accumulators inside the 48 kHz DAC ISR. As soon as parameter updates were added, the output frequency dropped (even halved) because the ISR could no longer finish within one sample period. The fix: **precompute the whole 4096-point composite waveform**, so the DAC ISR only does *one* phase accumulation + one table lookup:

```c
wave_phase_accumulator += wave_ftw;
uint16_t index = (uint16_t)(wave_phase_accumulator >> (32 - 12));
int32_t output_sample = active_wave_table[index];
SAC0DAT = (uint16_t)(output_sample + DC_BIAS);   // +2048 → unipolar 0..4095
```

The main loop rebuilds the table into the **backup buffer** (`harmonic_synth_wave_table_pong`); the **pointer swap happens at the entry of the next DAC ISR**, so encoder/screen edits switch the waveform with **zero glitch, no discontinuity**:

```c
if (waveTable_swap_request && !waveTable_updating) {
    int16_t *temp = active_wave_table;
    active_wave_table = backup_wave_table;
    backup_wave_table = temp;
    waveTable_swap_request = 0;
}
```

Both buffers (4096 × `int16_t` × 2 = **16 KB**) are placed in **FRAM** via `#pragma DATA_SECTION(..., "my_data")`, because the MSP430FR2355 only has 4 KB SRAM.

### 2. Composite table math (`Update_WaveTable_To_Buffer`)
For each of the 4096 points `i` and each harmonic `k` (0 = fundamental, up to k = 8 = 9th):

```c
harmonic_index = (k == 0) ? i : (i * (k + 1)) % 4096;
phase_offset   = (harPara[k].pcw - Phase_Comp((k + 1) * f_out)) >> 20;
harmonic_index = (harmonic_index + phase_offset) % 4096;
sum += ((int32_t)SINE_LUT[harmonic_index] * harPara[k].amp_factor_k) >> 12;  // Q12 amplitude
```

- `SINE_LUT[4096]` — 12-bit quarter-free full sine table (`wave_table.h`)
- `AMP_LUT[251]` — amplitude 0…100 → Q12 gain; `AMP_LUT[100] = 1638` ⇒ ±1.0 V peak at full scale, `AMP_LUT[1] = 16` ⇒ ≈10 mV step
- `PHASE_LUT[36]` / `DDS_SetPhase()` — 10° coarse table and 1° fine word (`angle × 11930465 = angle × 2³²/360`)
- Hard clamp to **±2047** so 9 stacked harmonics can never clip the 12-bit DAC

### 3. Phase predistortion (offline LUT calibration)
A 7th-order Bessel filter keeps *group delay* flat, but the absolute phase lag still grows with frequency (measured: −0.181° @ 10 Hz → −66.38° @ 9 kHz, table in `docs/bessel-filter-measurement.xlsx`). Since the synthesized waveform shape depends on the **relative phase between harmonics**, the measured phase curve was linearly fitted:

> **y = −0.0074x + 0.2621**, R² = 0.9998

and quantized into `PHASE_COMP_TABLE[91]` (0–9 kHz, one 32-bit phase word every 100 Hz). Each harmonic's table phase offset is corrected by `pcw − Phase_Comp((k+1)·f_out)` — so the filter's lag is pre-cancelled in the digital domain.

| Before Compensation (1 kHz) | After Compensation (1 kHz) |
|---|---|
| ![Before](docs/images/scope-phase-before.jpg) | ![After](docs/images/scope-phase-after.jpg) |

Worst phase error went from ≈ −8° to **±2°** (see the report's discussion on the remaining ±2° gap).

### 4. Large-signal generation + precision π-attenuator (small-signal SFDR)
A 12-bit DAC directly producing 10 mV only uses ~16 LSB (≈ 4 effective bits) — SFDR collapses. Instead:

- if the fundamental amplitude is ≤ 20/100 (≤ 200 mV), the firmware multiplies **all harmonic gains ×10** (`AMP_LUT[amp*10]`) and asserts **P3.5** to switch the relay, inserting the **20 dB π-attenuator** (50 Ω in/out);
- otherwise it drives the attenuator-free path with normal gains.

| π-Attenuator Design (everythingRF, 20 dB / 50 Ω) | Multisim Simulation |
|---|---|
| ![Calc](docs/images/fig_pi-calc.png) | ![Sim](docs/images/fig_pi-sim.png) |

Measured FFT on the scope:

| 1 V Output | 10 mV Output |
|---|---|
| ![SFDR 1V](docs/images/sfdr-1v.png) | ![SFDR 10mV](docs/images/sfdr-10mv.png) |

### 5. DC-bias removal — AD823ARZ subtractor
The SAC0 DAC is unipolar (0–2.5 V, centered at 1.25 V). An **AD823ARZ** difference amplifier with a **REF3312** 1.25 V reference subtracts the bias to produce a true bipolar output:

![Offset circuit](docs/images/fig_offset-circuit.png)

### 6. Filter selection — Butterworth vs. Bessel
Both 7th-order filter topologies were designed and simulated in Multisim; Bessel was chosen for its **maximally flat group delay** (waveform-shape fidelity matters more than stop-band steepness here). Only the Bessel board was soldered and swept.

| Butterworth (simulated) | Bessel (simulated) |
|---|---|
| ![Butterworth](docs/images/fig_butterworth-sim.png) | ![Bessel](docs/images/fig_bessel-sim.png) |
| **Bessel Board — Front** | **Bessel Board — Back** |
| ![Bessel front](docs/images/fig_bessel-board-front.png) | ![Bessel back](docs/images/fig_bessel-board-back.png) |

Sweep measurement (5 Vpp input sine, 10 Hz–9 kHz, 32 points; full sheet in `docs/bessel-filter-measurement.xlsx`):

| f (Hz) | Measured φ (°) | Measured amp (V) |
|---|---|---|
| 10 | −0.181 | 4.958 |
| 100 | −0.66 | 4.945 |
| 1 000 | −6.98 | 4.889 |
| 5 000 | −36.014 | 4.782 |
| 9 000 | −66.38 | 4.586 |

### 7. More firmware details
- **Frequency changes are phase-continuous**: `DDS_UpdateAllHarmonic()` converts the current phase accumulator into an angle and rescales it with the new FTW — no jump when the encoder turns.
- **Random mode timer lives in the DAC ISR**: 48 kHz / 90 / 3000 ≈ **5.6 s** per new random waveform (sine / square / triangle, 10–1000 Hz, amp 10–100); any HMI touch clears `random_generator_flag`.
- **Waveform presets**: `Set_Square_Wave()` (1, 1/3, 1/5, 1/7, 1/9) and `Set_Triangle_Wave()` (odd harmonics 1/n² with alternating 180° phase: 3rd, 7th inverted) — direct Fourier-series synthesis.
- **HMI protocol (TJC UART, 38400 8N1)**:
  - RX: `0x01` + freq ASCII + `0xEA` + amp ASCII + `0xEB` + phase ASCII + `0xFF` (harmonic 1, also sets f0); `0x02`…`0x09` select harmonic 2…9 (amp/phase only; `0xEA` → amp, `0xEB` → phase, `0xFF` → commit)
  - TX: `addt a.id,0,200` + `0xFF×3` + 200 waveform bytes (0–255 scaled from DAC code); `ap{i}.val=`, `ph{i}.val=` (parameter table), `j{i}.val=` (bar chart i = 0…8), `fq.val=` (fundamental frequency); each frame terminated by `0xFF×3`

HMI layout (TJC designer):

![HMI designer](docs/images/fig_hmi-ui.png)

---

## Repository Structure

```
firmware/                      # TI CCS project for MSP430FR2355 (import & build directly)
  main.c                       # DAC ISR, UART ISR, encoder/keys ISR, table builder, random mode
  dds_engine.c/.h              # 32-bit phase accumulator, FTW/PCW helpers
  sac_dac.c/.h                 # SAC0 DAC + TB2 48 kHz timer + MPY32 init
  external_control.c/.h        # encoder + 4 keys pin init
  screen_driver.c/.h           # UCA0 38400 8N1 + float/int-to-string helpers
  wave_table.h                 # SINE_LUT[4096], AMP_LUT[251], PHASE_LUT[36], PHASE_COMP_TABLE[91]
  basic_function.c/.h          # XT1 32.768 kHz → FLL 24.576 MHz clock switch, GPIO init
  lnk_msp430fr2355.cmd         # linker script (my_data → FRAM)
hardware/
  simulation/                  # Multisim designs: offset circuit, Bessel LPF, π-attenuator, synthesis
  pcb/schematic-jlceda.pdf     # JLCEDA schematic (relay driver, π-network, REF3312, connector)
docs/
  design-report.pdf / .docx    # 25-page design report
  exhibition-board.pdf         # project exhibition board
  bessel-filter-measurement.xlsx  # 32-point Bessel sweep data & fit
  images/                      # HMI/bench GIFs, scope shots, block diagram, schematic, photos
```

**Releases** ([v1.0.0](https://github.com/cw-logic/harmonic-signal-synthesizer/releases/tag/v1.0.0)):
- `demo-harmonic-synthesizer-720p.mp4` — full 240 s acceptance demo
- `Harmonic_Signal_Synthesizer_TJC_HMI_project.zip` — TJC HMI designer project source

---

## Build & Flash

1. Open **TI Code Composer Studio (CCS)** → *File → Import → CCS Projects* → select `firmware/` (imports as `3.Harmonic_SignalGenerator`).
2. Build for **MSP430FR2355** (TI compiler; no external libraries beyond `math.h`).
3. Flash the LaunchPad, connect the TJC HMI on UCA0 (P1.6/P1.7, 38400 8N1).
4. Power up: the device plays a 1 kHz sine, then enters random mode (~5.6 s per new waveform). Touch the HMI to take manual control: use the 4 keys to select parameter / harmonic and the rotary encoder to adjust.

---

## Honest Notes & Known Limitations

- Phase compensation residual is **±2°**, not the ±1° advanced target (limited by sweep-reading / fit accuracy, discussed in the report).
- Only the Bessel filter was fabricated; Butterworth exists as Multisim simulation only.
- The small-signal attenuator mode is triggered by the **fundamental amplitude** (≤ 20 → ≤ 200 mV), assuming all harmonics are small when the whole output is small.
- Random-mode refresh is ≈ 5.6 s (more frequent than the required 20 s).
- Phone APP / mini-program control (optional item 11) was not implemented.

---

## Credits

Designed, built, debugged and documented **individually by Caiwei Zhao (赵才威)** in spring 2026 (sophomore, second semester), as the Electronic Design Contest training task #13. Thanks to the supervising teacher 唐晓庆 (Tang Xiaoqing) for guidance.

- Three lessons learned during this project (from the report): ① DAC ISR real-time 9-harmonic math → switch to precomputed dual-buffer tables; ② LF347 op-amp 3 MHz GBW constraint broke the first filter board; ③ JLCEDA relay symbol pins (COM/NO) did not match the physical part.

## License

Code and documentation are released under the [MIT License](LICENSE).
