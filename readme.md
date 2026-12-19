# RF Subsystems for a SAR Survey Drone (`v1.0` — `main`)

End-to-end MATLAB & Simulink (R2026b) modeling of the RF front-end, telemetry/command link, fractional-N L-band chirp synthesizer, antenna array, and L-band SAR focusing stress tests for a small survey drone.

This `main` branch (`v1.0.0`) is the **clean, physically honest baseline**. See [`CHANGELOG.md`](CHANGELOG.md) for every fix and rationale.

## Verified Key Results (`v1.0`)

## Key Plots (`v1.0`)

### 1. Impaired Link Sensitivity & BER (`rf_impairments.m`)
![Impaired link sensitivity, QPSK against 16-QAM](results/step5_sensitivity_comparison.png)

### 2. 2-Element Rogers RO4350B Array: 9.09 dBi Realised Gain (`patch_antenna_24ghz.m`)
![Array radiation pattern, 9.09 dBi realised gain](results/upgrade3_patch_antenna.png)

### 3. Array Return Loss & Isolation: S11 = -20.70 dB @ 2.440 GHz (`patch_antenna_24ghz.m`)
![Array return loss and isolation](results/upgrade3_patch_s11.png)

### 4. 3D Drone & Army Truck Link Dashboard (`uav_vehicle_link_3d.m`)
![3D drone and truck link dashboard](results/upgrade1_3d_drone_truck.png)

### 5. 2.4 GHz Coexistence Filter: Blackman-Harris PSD (`harmonic_filter_check.m`)
![Harmonic filter PSD and BER recovery](results/upgrade2_harmonic_filter.png)

### 6. L-Band 1 ms Chirp Ramp: 1.25 → 1.45 GHz (`step7_pll_ramp.m`)
![1 ms PLL chirp ramp and residual error](results/step7_pll_ramp.png)

### 7. PLL Loop-Bandwidth Trade-Off: 25 / 100 / 500 kHz (`step8_phase_noise.m`)
![PLL phase noise vs ramp tracking error](results/step8_phase_noise_tradeoff.png)

### 8. L-Band SAR Point-Target Cuts: Illustrative Stress Test (`sar_imaging_phase_error.m`)
![SAR imaging stress test cuts](results/upgrade4_sar_imaging.png)
### 1. Part A — 2.4 GHz Telemetry / Data Link (`12.00 Mbit/s` link, `9.60 Mbit/s` raw)
- **Baseline Chain**: Rapp PA (`G = 20 dB`, `P_sat = 25 dBm`, `OP1dB = 21.43 dBm`, `5 dB OBO` → **`P_tx = 16.43 dBm`**), 4-stage Rx Friis **`NF = 4.105 dB`** (sim `4.101 dB`), 12-bit ADC (`73.65 dB` SNR), `G_tx = 3 dBi`, conservative `G_rx = 8 dBi`, `2 dB` margin.
- **Link Budget (`link_budget.m`) vs. Impaired Sim (`rf_impairments.m`)**:

| Modulation | BW (MHz) | Ideal Sens (dBm) | Impaired Sens (dBm) | Diff (dB) | Ideal Range (km) | Impaired Range (km) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **QPSK** | 8.10 | -87.515 | -87.417 | 0.099 | 5.56 | **5.50** |
| **16-QAM** | 4.05 | -83.669 | -82.767 | 0.901 | 3.57 | **3.22** |

- **End-to-End Simulink (`rf_link.slx` via `build_rf_link.m`)**: At `Eb/N0 = 7.0 dB` (`SNR = 3.99 dB`, `0.05 s`), **`8.090e-04`** (`487 / 601,960` bits) vs. `berawgn` **`7.727e-04`** (within ~`1σ`, reflecting small LO phase-noise penalty).
- **2.4 GHz Coexistence Filter (`harmonic_filter_check.m`)**: Blackman-Harris `pwelch` at `Eb/N0 = 8 dB` (`10` repeats). Ideal `freqz` rejection (`≥ 15 MHz`): **`110.5 dB`**; observed PSD attenuation (`+20..+40 MHz`): **`113.5 dB`** (equiripple stopband at `-116 to -120 dB`). BER drops from `8.52e-02` (`+15 dB` clipped spur) back to **`1.88e-04`** (theory `1.91e-04`).
- **2.4 GHz Rx Antenna Array (`patch_antenna_24ghz.m`)**: 2-element 60-mil (`1.524 mm`) Rogers RO4350B (`εr = 3.48`, `tanδ = 0.0037`, 1 oz Cu) array, `L = 31.15 mm`, `W = 41.07 mm`, `d = 0.70 λ₀` (`86.07 mm`):
  - Directivity **`10.37 dBi`** | Realised Gain **`9.09 dBi`** (`+1.09 dB` margin above Step 1's `8.0 dBi` assumption)
  - Total loss **`1.28 dB`** (`~74.5%` eff) | **`S11 = -20.70 dB @ 2.440 GHz`** (`20.0 MHz` `-10 dB` BW) | **`S21 = -26.47 dB`**

### 2. Part B — L-Band Fractional-N PLL Chirp (`1.25 → 1.45 GHz`, `1 ms`)
- **Simulink `pll_chirp.slx` (`step7_pll_ramp.m`)**: Start/end error **`0.00 kHz`**, slope **`2.0001e+11 Hz/s`** (ideal `2.0000e+11`), full `0–1 ms` RMS error **`16.49 kHz`** (`0.0082%` of `200 MHz`), blanked usable (`t ≥ 50 µs`, refit) **`0.00 kHz`**.
- **Loop-Bandwidth Trade-Off (`step8_phase_noise.m`)**:

| Loop BW (kHz) | Full Ramp Err (kHz) | Usable Err (`t ≥ 50 µs`, kHz) | PN @ 1 / 10 / 100 kHz (dBc/Hz) | Integrated Noise (deg) |
| :---: | :---: | :---: | :---: | :---: |
| 25 | 118.25 | 10.105 | -101.95 / -94.64 / -106.28 | 0.332 |
| **100** | **16.487** | **0.000108** | **-102.40 / -101.96 / -100.41** | **0.420** |
| 500 | 1.5013 | 2.58e-7 | -102.40 / -102.38 / -100.33 | 2.962 |

- Exported `data/chirp_phase_error.csv`: full RMS phase **`222.439 deg`** | usable (`t ≥ 50 µs`, refit) **`0.001 deg`**.

### 3. SAR Focusing Stress Tests & Live Demos
- **`sar_imaging_phase_error.m` & `sar_imaging_live.m`**: `N_az = 128` (`dx = 0.63 m`), zero-padded linear matched filter, peak-bin ideal cuts **`Range = 0.00 dB, Azimuth = 0.00 dB`** (`r = 500.75 m`, `az = 0.31 m`), smooth progressive focusing `Ap = 4 m → 80 m`. *Note: mapping the `1 ms` PLL error record onto `0.85 µs` simulated pulses is an illustrative stress test, not a physical prediction.*
- **`demo_showcase.m` & `uav_vehicle_link_3d.m`**: Live 3D drone/truck link visualizations synced to `27.43 dBm` (`16.43 + 3 + 8`) and `9.09 dBi` realised array gain.

## Repository Structure
```text
rf-subsystems/
├── matlab/
│   ├── link_budget.m              # Step 1 hand-calc link budget -> data/step1_link_budget.mat
│   ├── rf_impairments.m           # Step 5 Rapp PA + Friis NF + ADC impaired BER
│   ├── build_rf_link.m            # Builds & verifies rf_link.slx (Interpreted execution)
│   ├── harmonic_filter_check.m    # 2.4 GHz coexistence filter (Blackman-Harris PSD)
│   ├── patch_antenna_24ghz.m      # 2-element 60-mil RO4350B array (EM solver)
│   ├── step7_pll_ramp.m           # Builds & runs pll_chirp.slx (1.25 -> 1.45 GHz)
│   ├── step8_phase_noise.m        # Loop-BW sweep + CSV export
│   ├── sar_imaging_phase_error.m  # Zero-padded SAR point-target cuts
│   ├── sar_imaging_live.m         # Progressive aperture focusing animation
│   ├── demo_showcase.m            # Data-driven live RF simulator
│   └── uav_vehicle_link_3d.m      # 3D drone & truck link dashboard
├── data/                          # Generated .mat / .csv handoff files
├── results/                       # Saved figures
├── CHANGELOG.md
└── readme.md
```

## How to Run (Order)
1. `cd matlab`
2. Run `link_budget` → `rf_impairments` → `build_rf_link`
3. Run `harmonic_filter_check` → `patch_antenna_24ghz`
4. Run `step7_pll_ramp` → `step8_phase_noise`
5. Run `sar_imaging_phase_error` → `sar_imaging_live`
6. Optional live demos: `demo_showcase`, `uav_vehicle_link_3d`

## Next Branch (`version-2`)
Planned on a separate `version-2` branch off this clean `main`: `30 dBm (1 W)` PA scaling, expanded CSV/JSON contracts, coupled swept L-band 2nd harmonic coexistence, standard SAR KPIs (`PSLR`, `ISLR`, `-3 dB` res, `QPE`), `sar_systems_budget.m` (`NESZ`, SWaP/DC, T/R isolation, analytical P/L/X-band table), `verify_all.m`, and 5 physics-based novelty modules (DPD, blind PGA vs. IMU MoComp, pulse-synced gating, hysteresis + bank-angle AMC, canopy penetration check).
