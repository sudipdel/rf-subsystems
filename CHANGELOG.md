# Changelog

All notable changes to **RF Subsystems for a SAR Survey Drone** (`sudipdel/rf-subsystems`) are documented in this file.

## [2.0.0] —(`version-2` branch)

End-to-end scaling, cross-phase coupling via a single JSON source of truth (`data/rf_system_summary.json`), upgraded CSV data contracts, five novelty modules, and an automated 16-check verification suite (`matlab/verify_all.m`).

### Added
- **Single Source of Truth (`data/rf_system_summary.json`)**: Stores verified live metrics across all four phases (`pa`, `link_budget`, `impairments`, `ablation_16qam`, `pll`, `coexistence`, `adaptive_link`, `sar_imaging`, `systems_budget`).
- **Novelty 1 — ILA Memory-Polynomial DPD (`rf_tx_backoff.m`)**: Scales the Class-AB PA to `P_sat = 30.0 dBm (1.00 W)` with `IP1dB = 7.435 dBm`, `OP1dB = 26.435 dBm`, and peak PAE `36.6%` (`40%` drain efficiency). Compares `5 dB` OBO (no DPD) against `2 dB` OBO with ILA DPD (`K = [1, 3, 5, 7], M = 1`): recovers **`+2.65 dB` Tx power** (`21.24 → 23.89 dBm`, **`1.36×` free-space range**), improves ACPR from **`-42.6` to `-50.6 dBc`**, raises PAE from **`10.1%` to `15.6%`**, and reports DC power / heat dissipation (`1.309 W / 1.177 W` vs. `1.553 W / 1.311 W`).
- **16-QAM Impairment Ablation (`rf_impairments.m`)**: High-error-count cumulative ablation (`1.2M` bits, `BER = 1e-4`, CRN) isolating hardware penalties step by step: Ideal `0.00 dB` → `+PA (5 dB OBO)` `+0.09 dB` → `+LO Phase Noise` `+0.14 dB` (`0.23` cum) → **`+I/Q Imbalance (0.3 dB / 1.5°)` `+0.32 dB` (`0.55` cum, dominant)** → `+12-bit ADC` `~0.00 dB`.
- **Real Slow-Time Phase Jitter (`data/pulse_phase_jitter.csv`)**: Synthesizes `128` pulses at `PRF = 500 Hz` (`3.9–250.0 Hz` azimuth Nyquist band) directly from Step 8's `100 kHz` closed-loop phase-noise PSD (`0.0097°` RMS vs. `0.0096°` PSD theory), permanently replacing V1's `~1,170×` chirp-to-pulse compression.
- **Fractional-N ΣΔ Spur & SAR KPI Preview (`step8_phase_noise.m`)**: Overlays an illustrative `-60 dBc @ 80 kHz` boundary spur scaled across `25 / 100 / 500 kHz` via `|T_ref(80 kHz)|`, and computes paired-echo floor (`-48.72 dBc` @ `100 kHz`) and usable-window QPE (`0.00243°` @ `100 kHz` vs. `413.41°` @ `25 kHz`).
- **Novelty 3 — Pulse-Synced Coexistence Gating (`harmonic_filter_check.m`)**: Couples the `+20 → +40 MHz` swept 2nd-harmonic spur to Phase 2's actual chirp shape at `PRF = 500 Hz`, compares IF filtering (`110.5 dB` freqz / `113.5 dB` PSD, `1.88e-04` BER, `12.0 Mbps`) against `50%` (`2.24e-04` BER, `6.0 Mbps`) and `25%` (`1.92e-04` BER, `9.0 Mbps`) pulse gating, and sweeps Tx→Rx isolation (`30–50 dB`) for OBO vs. DPD (`-53.76` vs. `-51.11 dBm` @ `40 dB` iso, assuming illustrative `-35 dBc` H2).
- **Novelty 4 — Hysteresis Adaptive Link & Bank-Angle Loss (`uav_vehicle_link_3d.m`)**: Live 3D mission pass crossing the `16-QAM ↔ QPSK` threshold with realistic banking turns (`26.6°` max, `2.36 dB` pointing loss). `±1.5 dB` hysteresis cuts mode switches in half (`4 → 2`, `53.7%` in `16-QAM`).
- **Novelty 2 — Blind PGA vs. IMU MoComp (`sar_imaging_phase_error.m`)**: Loads real `pulse_phase_jitter.csv`, measures IEEE SAR KPIs with monotonic `'pchip'` magnitude interpolation (Range Hamming `PSLR = -41.6 dB`, `1.25 m`; Azimuth Unwin `PSLR = -15.6 dB`, Hamm `-50.6 dB`), and compares 3-way wind-gust autofocus: Uncorrected (`-4.4 dB`) → IMU-only MoComp (`-16.1 dB`) → **Blind PGA (`-40.3 dB`, `0.102 rad` / `5.9°` RMS residual)**.
- **Novelty 5 — SAR Systems Budget (`sar_systems_budget.m`)**: L-band stripmap `NESZ` (OBO vs. DPD: `-41.5` vs. `-44.2 dB` @ `1 km`, `-20.5` vs. `-23.2 dB` @ `5 km`, `+2.65 dB` DPD gain), blind-range sanity check (`150 km` for `1 ms` pulsed vs. `1.5 km` for `10 µs` pulsed), battery endurance (`39.47` no RF / `36.65` OBO / `36.61 min` DPD), and analytical P-band vs. L-band vs. X-band trade table (`2.63 / 0.85 / 0.12 m` aperture; `1.04 / 3.24 / 23.16°` per `1 mm` vibration).
- **Automated Regression Suite (`matlab/verify_all.m`)**: Headless verification of 16 checks spanning Phases 1–4, CSV schemas, and saved figures (`16 / 16 PASS`).

### Changed
- **Expanded `data/chirp_phase_error.csv`**: Upgraded from 3 columns to 6 columns (`time_s`, `ideal_freq_Hz`, `actual_freq_Hz`, `freq_err_Hz`, `phase_err_rad`, `usable_flag`), preserving the `2001`-sample (`2 MS/s`, `0–1 ms`) uniform grid.
- **Upgraded `link_budget.m` & `rf_impairments.m`**: Removed hardcoded Tx powers; both read directly from `data/rf_system_summary.json`.
- **Upgraded `sar_imaging_live.m` (V2 Pro)**: Expanded to a `2×3` live dashboard reading named CSV columns and `pulse_phase_jitter.csv`, animating progressive aperture growth + 4 live Blind PGA iterations (`PSLR -8.3 → -33.0 dB`, `1.45 m` res, `0.102 rad` err).
- **Upgraded `demo_showcase.m` (V2 Pro)**: Rebuilt as a dark radar-console live dashboard using persistent graphics handles (zero flicker, smooth `121`-frame pacing) synced to `rf_system_summary.json` and V2 named CSV columns.
- **Publication-grade visualizations**: Polished `step8_phase_noise_tradeoff.png` (3-panel + refit Hz inset + shaded `±1σ` jitter band), `upgrade2_harmonic_filter.png` (3-panel), `upgrade4_sar_imaging.png` (2×3 with `T1/T2/T3` markers and `PSLR` badges), and `sar_systems_budget.png` (2×2).

### Fixed
- **Range IRF complex-FFT ringing**: Switched `measure_irf` inside `sar_imaging_phase_error.m` to `'pchip'` magnitude interpolation, fixing spurious `-0.3 dB` Range `PSLR` / `0.38 m` readings (now `-41.6 dB` / `1.25 m` Hamming).
- **Usable-window chirp phase slope leak**: Re-integrated detrended `freq_err_Hz` on `usable_flag == 1` (`0.0013°` RMS) instead of slicing `phase_err_rad` integrated from `t = 0` (`193.7°` linear tilt).
- **6-column CSV column-index compatibility**: Updated `sar_imaging_phase_error.m`, `sar_imaging_live.m`, and `demo_showcase.m` to read columns by name.
- **Panel 2 `bar` baseline on log-BER plot (`harmonic_filter_check.m`)**: Set `'BaseValue', -4.5` so bars rise from the floor instead of hanging from `10^0`.
- **Anonymous-function closure bug (`verify_all.m`)**: Converted `add_chk` to a local function so all 16 checks accumulate cleanly.

---

## [1.0.0] — (`main` branch)
- Initial verified baseline with `P_tx = 16.43 dBm`, `NF = 4.105 dB`, 2-element RO4350B patch array (`9.09 dBi`, `S11 = -20.70 dB`), Simulink `rf_link.slx` (`BER = 8.090e-04`), `100 kHz` PLL chirp ramp, 2nd-harmonic filter check, and 3-target L-band SAR stress test.