# Changelog

All notable changes to the **RF Subsystems for a SAR Survey Drone** baseline (`main`, v1.0) are documented here.

## [1.0.0] (`main` — Verified & Synced Baseline)

This release locks a consistent, physically honest baseline across all MATLAB scripts, Simulink models, and live demos before branching `version-2` for scaling and novelty modules.

### Summary of Fixes & Rationale

| Module | Issue Found | Fix Applied | Verified Result |
| :--- | :--- | :--- | :--- |
| `link_budget.m` & `rf_impairments.m` | Mismatched transmit power and receiver NF assumptions between hand calc and impairment sim | Synced both to `P_tx = 16.43 dBm` (`OP1dB = 21.43 dBm - 5 dB OBO`) and `NF = 4.105 dB` Friis cascade via `data/step1_link_budget.mat` | QPSK: `5.56 km` ideal / `5.50 km` impaired (`Diff = 0.099 dB`); 16-QAM: `3.57 km` ideal / `3.22 km` impaired (`Diff = 0.901 dB`) |
| `harmonic_filter_check.m` | Spectral leakage masked true stopband equiripple in PSD plots | Switched `pwelch` to Blackman-Harris window; separated ideal `freqz` rejection from measured PSD attenuation | Ideal `freqz = 110.5 dB` (`>= 15 MHz`); PSD attenuation `113.5 dB` (`+20..+40 MHz`, equiripple `-116 to -120 dB`); BER recovers from `8.52e-02` → `1.88e-04` (theory `1.91e-04`) |
| `patch_antenna_24ghz.m` | Initial FR-4 `design()` shrank substrate `h` (`1.60 → 0.60 mm`), detuning to `2.500 GHz` (`-6.24 dBi` gain); untrimmed 2-element array detuned to `2.340 GHz`; `0.70 λ₀` spacing hit substrate bounds error | Switched to locked 60-mil (`1.524 mm`) Rogers RO4350B (`εr = 3.48`, `tanδ = 0.0037`, 1 oz Cu), trimmed `L = 31.15 mm`, `W = 41.07 mm`, `d = 0.70 λ₀` (`86.07 mm`), `GroundPlaneLength = d_elem` | Directivity `10.37 dBi`, realised gain **`9.09 dBi`** (`1.28 dB` loss, `~74.5%` eff), `S11 = -20.70 dB @ 2.440 GHz` (`20.0 MHz` BW), `S21 = -26.47 dB` |
| `step7_pll_ramp.m`, `step8_phase_noise.m` & `pll_chirp.slx` | Initial transient dominated raw RMS metric; `routeLines` call failed in R2026b | Used `Simulink.BlockDiagram.arrangeSystem('pll_chirp')`; added blanked steady-state refit metric (`t >= 50 µs`) alongside full-ramp RMS | At `100 kHz` BW: full ramp `16.49 kHz` (`222.439 deg`), usable `t >= 50 µs` refit **`0.000108 kHz` (`0.001 deg`)** |
| `sar_imaging_phase_error.m` | Circular FFT wraparound and off-peak cut slicing hid true ideal `0.00 dB` peaks | Increased azimuth sampling to `N_az = 128` (`dx = 0.63 m`), switched to zero-padded linear matched filters, added peak-bin search | Ideal cut peaks: `Range = 0.00 dB`, `Azimuth = 0.00 dB` (`r = 500.75 m`, `az = 0.31 m`); zero wraparound |
| `sar_imaging_live.m` | Unsynced aperture size and circular FFT wraparound during live pass | Synced to `N_az = 128` with zero-padded matched filter | Smooth progressive focusing `Ap = 4 m → 80 m` (`8/128 → 128/128` pulses) |
| `build_rf_link.m` & `rf_link.slx` | `BER_Calc/1` port missing (`PMode` defaulted to `'Workspace'`); stale `slprj/` CGXE cache broke `mex` build in MATLAB Online | Set `'PMode', 'Port'` and `'SimulateUsing', 'Interpreted execution'`; increased run to `0.05 s` at `Eb/N0 = 7.0 dB` (`SNR = 3.99 dB`) | Simulink BER **`8.090e-04`** (`487 / 601,960` bits) vs. `berawgn` **`7.727e-04`** (~`1σ`, small phase-noise penalty) |
| `demo_showcase.m` & `uav_vehicle_link_3d.m` | Stale hardcoded link constant (`31 dBm`) and antenna gain (`10.08 dBi`) overstated link margin by `+3.57 dB` | Synced link constant to **`27.43 dBm`** (`16.43 + 3 + 8`) and array gain display to **`9.09 dBi`**; documented `15×` visual range scale | Consistent with Step 1 / Step 5 / Upgrade 3 numbers |

### Known Notes on v1.0
- `rf_link.slx` shadowing warning only occurs if an older copy is on the MATLAB path and is harmless when building inside `matlab/`.
- Mapping the `1 ms` PLL chirp error CSV onto the `0.85 µs` simulated SAR pulse in `sar_imaging_phase_error.m` and `sar_imaging_live.m` is an **illustrative stress test**, not a physical prediction of PLL impact.
- Future scaling (`30 dBm / 1 W` PA), coupled swept coexistence, standard SAR KPIs (`PSLR`, `ISLR`, `−3 dB` res, `QPE`), `NESZ`/SWaP/P-L-X analytical trade-off, and 5 physics-based novelty modules are planned on the **`version-2`** branch.