# RF Subsystems for a SAR Survey Drone: Data Link, Chirp Source & L-Band Imaging

End-to-end RF, mixed-signal, and Simulink simulation suite for an L-band Synthetic Aperture Radar (SAR) survey drone. This project models both the **2.4 GHz air-to-ground telemetry downlink** (from baseband QPSK/16-QAM through PA nonlinearity, 4-stage receiver noise figure, ADC quantization, antenna pattern, and harmonic filtering) and the **1.25–1.45 GHz Fractional-N PLL radar chirp generator**—closing the loop with **2D L-band SAR point-target imaging** driven by the simulated chirp phase error.

---

## System Architecture

1. **Part A — 2.4 GHz SAR Data Downlink (`9.60 Mbit/s` payload / `12.00 Mbit/s` link rate)**
   - **Link Budget & Baseband:** QPSK (`8.1 MHz` BW) & 16-QAM (`4.05 MHz` BW) with RRC pulse shaping ($\alpha = 0.35$) verified against theoretical AWGN BER.
   - **RF Front-End Impairments:** Rapp SSPA (`20 dB` gain, `25 dBm` $P_{\text{sat}}$, AM-AM/AM-PM) back-off sweep, 4-stage receiver cascade (LNA, mixer, IF filter, IF amp) Friis vs. time-domain Noise Figure, 8/10/12-bit ADC SQNR, LO phase noise, and I/Q imbalance.
   - **Simulink Verification:** Full baseband-to-RF physical-layer model (`rf_link.slx`).
2. **Part B — 1.25–1.45 GHz L-Band Chirp Source (`pll_chirp.slx`)**
   - Behavioural phase-domain Fractional-N PLL locking to `1.25 GHz`, executing a `1 ms` linear `200 MHz` chirp (`1.25 → 1.45 GHz`), and sweeping loop bandwidth (`25 / 100 / 500 kHz`) to trade off ramp tracking error against integrated phase noise.
   - Exports `data/chirp_phase_error.csv` for downstream SAR image formation.
3. **Coexistence, Antenna & Live SAR Upgrades**
   - **2nd-Harmonic Coexistence:** Models `2.50–2.90 GHz` radar harmonic interference into the `2.48 GHz` receiver and suppresses it with a 64-tap linear-phase FIR filter.
   - **2.4 GHz Microstrip Patch Antenna:** Full-wave 3D gain pattern via Antenna Toolbox.
   - **3D Adaptive Link & Live RF Simulator:** Real-time `16-QAM ↔ QPSK` handoff comparing a `100 m` Drone against a `2 m` Army Truck (`demo_showcase.m`, `uav_vehicle_link_3d.m`).
   - **2D L-Band SAR Point-Target Imaging:** Progressive `80 m` synthetic aperture focusing and phase-noise sidelobe degradation using `data/chirp_phase_error.csv` (`sar_imaging_phase_error.m`, `sar_imaging_live.m`).

---

## Requirements

- **MATLAB R2026b** (tested in MATLAB Online)
- **Toolboxes:**
  - Simulink
  - Communications Toolbox
  - DSP System Toolbox
  - Signal Processing Toolbox
  - Control System Toolbox
  - RF Blockset & Mixed-Signal Blockset
  - Antenna Toolbox
  - UAV Toolbox

---

## Key Verified Results

| Subsystem / Metric | Result | Target / Theory |
|---|---|---|
| **Baseband QPSK (`10 dB` $E_b/N_0$)** | `4.19e-06` BER (`101` errors / `24.1M` bits) | `3.87e-06` (`0.064 dB` max offset) |
| **2.4 GHz Rapp SSPA** | `IP1dB = 2.43 dBm`, `OP1dB = 21.43 dBm` | EVM `3.54%` (`-2 dB` OBO) → `0.77%` (`10 dB` OBO) |
| **4-Stage Rx Cascade NF** | `4.101 dB` (Time-Domain Sim) | `4.105 dB` (Friis Theory), `27.0 dB` Gain |
| **ADC Full-Scale SNR** | `49.12 dB` (8-b), `61.56 dB` (10-b), `73.65 dB` (12-b) | Within `0.80 dB` of ideal quantization |
| **Full Impaired QPSK Link** | Sensitivity `-87.42 dBm`, Range `8.29 km` | `-87.62 dBm` / `8.49 km` ideal |
| **Full Impaired 16-QAM Link** | Sensitivity `-82.77 dBm`, Range `4.85 km` | `-83.77 dBm` / `5.45 km` ideal |
| **Simulink `rf_link.slx`** | `0` errors across `241,980` bits (`10 dB` $E_b/N_0$) | Verified |
| **PLL Lock (`100 kHz` BW)** | `40.66 µs` lock time to `1.250000 GHz` | `60°` phase margin, `0.00 Hz` steady-state error |
| **1 ms Chirp (`1.25 → 1.45 GHz`)** | `16.49 kHz` RMS ramp error (`0.0082%` of `200 MHz`) | Slope `2.0001e+11 Hz/s` |
| **PLL Loop BW Trade-off** | `25 kHz`: `118.3 kHz` err / `0.33°` \| `500 kHz`: `1.50 kHz` err / `2.96°` | `100 kHz` optimal: `16.49 kHz` / `0.42°` |
| **2nd-Harmonic 64-Tap FIR** | Restores BER from `7.16e-02` → `5.00e-06` | Matches clean `5.00e-06` baseline |
| **2.4 GHz Patch Antenna** | `10.08 dBi` broadside gain | Full 3D pattern (`patchMicrostrip`) |
| **3D Adaptive Handoff** | Drone `4.32 km` (`16-QAM`) / `7.37 km` (`QPSK`) | Truck `1.93 km` / `3.27 km` (`+8 dB` ground loss) |

---

## Visual Highlights

| Full Link Sensitivity & Impairments | 2.4 GHz Patch Antenna (10.08 dBi) |
|---|---|
| [results/step5_sensitivity_comparison.png] | [results/upgrade3_patch_antenna.png] |

| PLL Phase Noise vs. Ramp Error | 2D L-Band SAR Imaging (Ideal vs. Phase Noise) |
|---|---|
| [results/step8_phase_noise_tradeoff.png] | [results/upgrade4_sar_imaging.png] |

---

## Repository Structure

```text
rf-subsystems/
├── matlab/
│   ├── link_budget.m              # Step 1: QPSK & 16-QAM link budget
│   ├── baseband_link.m            # Step 2: RRC baseband QPSK BER vs. theory
│   ├── rf_tx_backoff.m            # Step 3: Rapp SSPA P1dB & EVM/BER back-off
│   ├── rf_rx_adc.m                # Step 4: 4-stage Rx NF & 8/10/12-bit ADC
│   ├── rf_impairments.m           # Step 5: Full impaired sensitivity & 16-QAM
│   ├── build_rf_link.m            # Step 5: Builds Simulink rf_link.slx
│   ├── rf_link.slx                # Simulink 2.4 GHz baseband-to-RF model
│   ├── step6_pll_lock.m           # Step 6: Fractional-N PLL lock (pll_chirp.slx)
│   ├── step7_pll_ramp.m           # Step 7: 1 ms linear chirp ramp & RMS error
│   ├── step8_phase_noise.m        # Step 8: Loop BW sweep & CSV export
│   ├── pll_chirp.slx              # Simulink behavioural phase-domain PLL
│   ├── uav_vehicle_link_3d.m      # Upgrade 1: 3D Drone vs. Truck adaptive link
│   ├── harmonic_filter_check.m    # Upgrade 2: 2nd-harmonic 64-tap FIR filter
│   ├── patch_antenna_24ghz.m      # Upgrade 3: 2.4 GHz microstrip patch antenna
│   ├── sar_imaging_phase_error.m  # Upgrade 4: 2D SAR imaging vs. CSV phase error
│   ├── sar_imaging_live.m         # Upgrade 5: Live moving SAR scan animation
│   └── demo_showcase.m            # Live 5-panel RF & DSP simulator dashboard
├── data/
│   ├── chirp_phase_error.csv      # Exported PLL chirp error for SAR imaging
│   └── step2..step8 .mat          # Saved numerical results & tables
├── results/                       # Generated PNG plots & Simulink diagrams
└── report/                        # Technical summary report