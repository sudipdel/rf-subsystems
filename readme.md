# RF Subsystems for a SAR Survey Drone (`version-2`)

A fully coupled, end-to-end **MATLAB/Simulink** RF-to-SAR engineering suite modeling a survey drone that carries both an **L-band (`1.25–1.45 GHz`) Synthetic Aperture Radar (SAR)** and a **`2.48 GHz` telemetry downlink**.

Unlike disconnected toy scripts, every stage reads verified metrics from the previous stage through a single source of truth (**`data/rf_system_summary.json`**) and standardized CSV contracts—verified automatically by **`matlab/verify_all.m` (`16 / 16 PASS`)**.

> **Quick summary**: `30 dBm (1 W)` Class-AB PA with ILA DPD (`+2.65 dB` Tx / `1.36×` range) → `1.2M`-bit 16-QAM impairment ablation → `100 kHz` PLL chirp + real `500 Hz` slow-time phase jitter → Phase 2-coupled 2nd-harmonic coexistence & pulse gating → `±1.5 dB` hysteresis adaptive flight link → 3-way Blind PGA autofocus (`-4.4 → -40.3 dB` PSLR) → stripmap `NESZ`, SWaP, battery endurance, and analytical P/L/X-band trade-offs.

---

## Automated Verification (`matlab/verify_all.m`)

All **16 regression and data-contract checks** pass across Phases 1–4 and all core plots:

| Phase | Check | Verified Result | Status |
| :--- | :--- | :--- | :---: |
| P1 | DPD Tx > OBO Tx (`> 2 dB`) | `23.89 > 21.24 dBm (+2.65 dB)` | PASS |
| P1 | DPD ACPR cleaner than OBO | `-50.6 vs -42.6 dBc` | PASS |
| P1 | QPSK sim vs. hand sens (`≤ 1.5 dB`) | `diff = 0.028 dB` | PASS |
| P1 | 16-QAM sim vs. hand sens (`≤ 1.5 dB`) | `diff = 0.728 dB` | PASS |
| P2 | `data/chirp_phase_error.csv` (`2001 × 6`) | `2001 rows × 6 cols` | PASS |
| P2 | `data/pulse_phase_jitter.csv` (`128 × 4`) | `128 rows × 4 cols` | PASS |
| P2 | `100 kHz` usable QPE (`< 0.1°`) | `0.00243°` | PASS |
| P2 | `100 kHz` paired-echo floor (`< -40 dBc`) | `-48.72 dBc` | PASS |
| P3 | IF filter recovers BER (`< 2×` clean) | `1.88e-04 vs 1.93e-04` | PASS |
| P3 | Gate `25%` recovers BER (`< 2×` clean) | `1.92e-04 (9.0 Mbps)` | PASS |
| P3 | Hysteresis reduces mode switches | `4 → 2 switches` | PASS |
| P4 | Range Hamming PSLR (`< -30 dB`) | `-41.6 dB (res 1.25 m)` | PASS |
| P4 | Blind PGA improves PSLR (`> 20 dB`) | `-4.4 → -40.3 dB` | PASS |
| P4 | PGA phase residual (`< 0.3 rad`) | `0.102 rad` | PASS |
| P4 | NESZ DPD gain matches PA gain | `+2.65 vs +2.65 dB` | PASS |
| IO | Core V2 figures saved in `results/` | `9 / 9 found` | PASS |

---

## Phase 1 — `30 dBm` Class-AB PA, ILA DPD & Link Impairments

**Scripts**: `matlab/rf_tx_backoff.m`, `matlab/link_budget.m`, `matlab/rf_impairments.m`

- **Class-AB PA** (`P_sat = 30.0 dBm / 1.00 W`, `G = 20 dB`, `IP1dB = 7.435 dBm`, `OP1dB = 26.435 dBm`, peak PAE **`36.6%`** with `40%` drain efficiency).
- **ILA Memory-Polynomial DPD** (`K = [1, 3, 5, 7], M = 1`) compared against `5 dB` OBO baseline:

| Operating Mode | `P_tx` (dBm) | EVM (%) | ACPR (dBc) | PAE (%) | `P_dc` (W) | Heat `P_diss` (W) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| No DPD (`5 dB` OBO) | `21.24` | `1.09` | `-42.6` | `10.1` | `1.309` | `1.177 (89.9%)` |
| **With DPD (`2 dB` OBO)** | **`23.89`** | **`0.71`** | **`-50.6`** | **`15.6`** | `1.553` | `1.311 (84.4%)` |

- **DPD gain**: **`+2.65 dB` Tx power** (`1.36×` free-space range boost). *(Note: `0.71%` EVM reflects the noiseless behavioral model's 10-symbol RRC truncation floor.)*
- **Link Budget & Impaired Range** (`NF = 4.105 dB`, `G_tx = 3 dBi`, `G_rx = 8 dBi`, `2 dB` margin, `12.0 Mbps` link / `9.6 Mbps` raw):
  - **QPSK** (`8.10 MHz`): Hand `-87.515 dBm` / Sim `-87.488 dBm` (`Diff = 0.028 dB`) → **`9.64 km` (OBO) / `13.09 km` (DPD)**.
  - **16-QAM** (`4.05 MHz`): Hand `-83.669 dBm` / Sim `-82.941 dBm` (`Diff = 0.728 dB`) → **`5.71 km` (OBO) / `7.75 km` (DPD)**.
- **16-QAM Impairment Ablation** (`1.2M` bits, `BER = 1e-4`, CRN): Ideal `0.00 dB` → `+PA (5 dB OBO)` **`+0.09 dB`** → `+LO Phase Noise` **`+0.14 dB`** (`0.23` cum) → **`+I/Q Imbalance (0.3 dB / 1.5°)` `+0.32 dB`** (`0.55` cum, dominant) → `+12-bit ADC` **`~0.00 dB`**.

<img src="results/step3_pa_compression.png" alt="PA Compression and PAE" width="100%">
<img src="results/step3_dpd_spectrum.png" alt="DPD Spectrum Comparison" width="100%">
<img src="results/step5_16qam_ablation.png" alt="16-QAM Impairment Ablation" width="100%">

---

## Phase 2 — L-Band PLL Chirp, ΣΔ Spur & Slow-Time Jitter

**Scripts**: `matlab/step7_pll_ramp.m`, `matlab/step8_phase_noise.m`

| Loop BW (kHz) | Full Err (kHz) | Usable Err (kHz) | Int. Noise (°) | Paired-Echo Floor (dBc) | Usable QPE (°) | `80 kHz` Spur (dBc)* |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `25` | `118.25` | `10.105` | `0.332` | `-50.75` | **`413.41`** (fails) | `-71.93` |
| **`100` (Baseline)** | `16.487` | `0.000108` | **`0.420`** | **`-48.72`** | **`0.00243`** | `-60.00` |
| `500` | `1.501` | `2.58e-7` | `2.962` | **`-31.75`** (noisy) | `1.26e-6` | `-60.26` |

*\*Illustrative discrete fractional-N ΣΔ boundary spur anchored at `-60 dBc @ 80 kHz` on the `100 kHz` loop, scaled via each loop's `|T_ref(80 kHz)|`.*

- **Slow-time pulse jitter (`data/pulse_phase_jitter.csv`)**: `128` pulses synthesized at `PRF = 500 Hz` (`3.9–250.0 Hz` band) → **`RMS = 0.0097°`** vs. **`0.0096°`** PSD theory (~`1%` match).
- **Chirp error contract (`data/chirp_phase_error.csv`)**: `2001` rows × `6` columns (`time_s`, `ideal_freq_Hz`, `actual_freq_Hz`, `freq_err_Hz`, `phase_err_rad`, `usable_flag`). Full RMS: `222.439°`; refit usable (`t ≥ 50 µs`): `0.0013°`.

<img src="results/step8_phase_noise_tradeoff.png" alt="Step 8 V2 Phase Noise and Slow-Time Jitter" width="100%">

---

## Phase 3 — Coexistence & Adaptive Mission Link

**Scripts**: `matlab/harmonic_filter_check.m`, `matlab/uav_vehicle_link_3d.m`

- **Phase 2-coupled 2nd-harmonic coexistence** (`Eb/N0 = 8 dB`, `10` repeats, `PRF = 500 Hz`, swept `+20 → +40 MHz` driven by `actual_freq_Hz`):
  - AWGN theory: `1.91e-04` | Clean: `1.93e-04` (`12.0 Mbps`)
  - Unmitigated `+15 dB` pulsed (`50%` duty): **`4.48e-02`** (`12.0 Mbps`)
  - **64-tap IF Filter (before `±2 V` clip)**: **`1.88e-04`** (**`12.0 Mbps`**, `110.5 dB` freqz / `113.5 dB` Blackman-Harris PSD rejection)
  - **Pulse-Synced Gating (`50%` duty)**: `2.24e-04` (**`6.0 Mbps`**)
  - **Pulse-Synced Gating (`25%` duty)**: **`1.92e-04`** (**`9.0 Mbps`**)
  - At `40 dB` Tx→Rx isolation (illustrative `-35 dBc` PA 2nd harmonic): OBO **`-53.76 dBm`** vs. DPD **`-51.11 dBm`** (`+2.65 dB` trade-off).
- **3D adaptive flight link (`range_scale = 26`, `±1.5 dB` hysteresis)**:
  - Realistic banking turns (`26.6°` max, **`2.36 dB`** pointing loss) dip right into the `16-QAM` threshold.
  - Mode switches drop from **`4` (no hysteresis) → `2` (with `±1.5 dB` hysteresis)**, spending **`53.7%`** of the pass in `16-QAM`.

<img src="results/upgrade2_harmonic_filter.png" alt="Coexistence and Pulse Gating" width="100%">
<img src="results/upgrade1_3d_drone_truck.png" alt="Adaptive 3D Drone Mission Link" width="100%">

---

## Phase 4 — SAR Imaging, Blind PGA Autofocus & Systems Budget

**Scripts**: `matlab/sar_imaging_phase_error.m`, `matlab/sar_imaging_live.m`, `matlab/sar_systems_budget.m`, `matlab/demo_showcase.m`, `matlab/verify_all.m`

- **IEEE SAR KPIs** (center target `[500.25 m, 0.31 m]`, real `pulse_phase_jitter.csv`, `'pchip'` magnitude interpolation):
  - **Range**: Unwin `1.063 m` / `PSLR -23.8 dB` / `ISLR -21.5 dB` | Hamming **`1.251 m` / `PSLR -41.6 dB` / `ISLR -35.0 dB`**
  - **Azimuth**: Unwin `1.329 m` / **`PSLR -15.6 dB`** / `ISLR -14.9 dB` | Hamming **`1.173 m` / `PSLR -50.6 dB` / `ISLR -45.8 dB`**
- **3-Way Wind-Gust Autofocus (Hamming)**:
  - Uncorrected: **`-4.4 dB`** PSLR (`1.251 m`) → IMU-only MoComp (`75%` compensated): **`-16.1 dB`** (`1.173 m`) → **Blind PGA (4 iterations)**: **`-40.3 dB`** (`1.173 m`, **`0.102 rad` / `5.9°` RMS residual**).
- **Systems Budget (`sar_systems_budget.m`)**:
  - **Stripmap `NESZ` (`10%` duty)**: `@ 1 km` `-41.5 dB` (OBO) / **`-44.2 dB` (DPD)**; `@ 5 km` `-20.5 dB` / **`-23.2 dB`** (**`+2.65 dB` DPD gain**).
  - **Timing & blind-range catch**: `R_unamb = 300 km` (`PRF = 500 Hz`). A *pulsed* `1 ms` chirp creates a **`150 km` blind range**—real short-range drone SAR uses short pulses (`10 µs` → `1.5 km`) or FMCW/dechirp.
  - **SWaP & battery endurance** (`118.4 Wh` usable): No RF `39.47 min` | OBO `36.65 min` | **DPD `36.61 min`** (only `2.4 s` difference for `+2.65 dB` RF power!).
  - **Analytical Multi-Band Trade-Off** *(no duplicate RF chains)*:

| Band | `f_c` (GHz) | `λ` (m) | `15°`-Beam Antenna (m) | Phase Err / `1 mm` Vib (°) | FSPL @ `5 km` (dB) | Verdict |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| P-band | `0.435` | `0.690` | `2.63` | `1.04` | `99.2` | Too large for small drone |
| **L-band (Design)** | **`1.350`** | **`0.222`** | **`0.85`** | **`3.24`** | **`109.0`** | **Best SWaP / motion balance** |
| X-band | `9.650` | `0.031` | `0.12` | `23.16` | `126.1` | Needs gimbal / tight IMU |

<img src="results/upgrade4_sar_imaging.png" alt="SAR Imaging and Blind PGA Autofocus" width="100%">
<img src="results/sar_systems_budget.png" alt="SAR Systems Budget and Multi-Band Trade-Off" width="100%">
<img src="results/sar_imaging_live_final.png" alt="Live Coupled SAR Dashboard V2 Pro" width="100%">

---

## Live Interactive Demos
- **`matlab/sar_imaging_live.m` (V2 Pro)**: `2×3` progressive aperture scan + live `T2` cut, phase-error tracker, resolution curve, and 4-iteration Blind PGA snap-back (`PSLR -8.3 → -33.0 dB`, `1.45 m`, `0.102 rad`).
- **`matlab/demo_showcase.m` (V2 Pro)**: Dark radar-console live mission map with zero-flicker handle updates, pulsing RF wavefronts, color-coded adaptive link beams, ideal reference constellation, sweeping 2nd-harmonic spectrum, and signal gauges. *(Displays conservative `9.0 Mbps` gated rate; IF-filter protected mode runs at full `12.0 Mbps`.)*

---

## How to Run (Full V2 Pipeline)

```matlab
cd matlab
rf_tx_backoff           % Phase 1: PA/DPD + creates rf_system_summary.json
link_budget             % Phase 1: Link budget (reads JSON)
rf_impairments          % Phase 1: Impairments + 16-QAM ablation
step8_phase_noise       % Phase 2: PLL PSD, spur, CSVs (chirp + pulse jitter)
harmonic_filter_check   % Phase 3: Coupled H2 coexistence & pulse gating
uav_vehicle_link_3d     % Phase 3: 3D adaptive link + hysteresis
sar_imaging_phase_error % Phase 4: Real jitter, IEEE KPIs, Blind PGA vs. IMU
sar_systems_budget      % Phase 4: NESZ, SWaP, battery & P/L/X table
verify_all              % Automated 16/16 PASS regression gate
```
*(Optional live demos: `sar_imaging_live`, `demo_showcase`.)*

## Retained from `v1.0.0`
- `matlab/patch_antenna_24ghz.m` — 2-element RO4350B patch array (`9.09 dBi`, `S11 = -20.70 dB @ 2.440 GHz`, `20.0 MHz` BW).
- `matlab/build_rf_link.m` (`rf_link.slx`) — Simulink baseband verification (`BER = 8.090e-04` vs. `7.727e-04` theory).
- `matlab/step7_pll_ramp.m` — Simulink fractional-N PLL linear chirp ramp verification.

## Modeling Transparency & Scope Limits
- **Noiseless behavioral DPD**: `0.71%` EVM reflects RRC filter truncation, not hardware noise floor or ADC feedback quantization.
- **Drain efficiency vs. PAE**: Class-AB PA uses `40%` max drain efficiency; peak PAE is `36.6%` because `PAE = (P_out - P_in) / P_dc`.
- **Illustrative stress parameters**: `-60 dBc @ 80 kHz` ΣΔ spur and `-35 dBc` PA 2nd-harmonic level are labeled illustrative test values.
- **Analytical multi-band table**: P-band and X-band are analytical comparisons only (no duplicate RF chains).
