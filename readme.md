# RF Subsystems for a SAR Survey Drone: Data Link, Chirp Source and L-Band Imaging

A MATLAB and Simulink simulation of two RF subsystems that a SAR (synthetic aperture radar) survey drone needs besides its radar itself:

- a **2.4 GHz air-to-ground data downlink**, from baseband QPSK/16-QAM through power-amplifier distortion, a four-stage receiver, ADC quantization and harmonic interference, and
- a **1.25 to 1.45 GHz fractional-N PLL chirp source** for the radar, with measured ramp error and phase noise,

plus an illustrative 2D L-band SAR imaging demo that uses the PLL's exported error data.

**Status:** complete as a standalone simulation. Connecting the exported chirp error to a Python dechirp model in a companion `sar-toolkit` project is planned (see [Next steps](#next-steps)).

> **Everything in this repository is simulation.** The power amplifier, LNA, mixer and PLL are behavioural models, not specific chips. Ranges are free-space estimates. See [Limitations](#limitations-and-honest-notes).

---

## What it covers

**Part A: 2.4 GHz data downlink** (`9.60 Mbit/s` payload, `12.00 Mbit/s` link rate)
- Link budget and modulation trade-off: QPSK (`8.1 MHz` bandwidth) against 16-QAM (`4.05 MHz`), with root-raised-cosine pulse shaping (roll-off 0.35), checked against theoretical AWGN bit error rate.
- Rapp solid-state power amplifier: compression curve, P1dB and EVM against output back-off.
- Four-stage receiver (LNA, mixer, IF filter, IF amplifier): Friis noise figure against a time-domain simulation, and 8/10/12-bit ADC quantization.
- Combined impairments (LO phase noise, I/Q imbalance, 12-bit ADC): sensitivity and range for QPSK and 16-QAM.
- Simulink model of the full baseband-to-RF chain (`rf_link.slx`).

**Part B: 1.25 to 1.45 GHz chirp source** (`pll_chirp.slx`)
- Behavioural phase-domain fractional-N PLL locking to `1.25 GHz`, then a `1 ms`, `200 MHz` linear ramp to `1.45 GHz`.
- Loop-bandwidth sweep (`25 / 100 / 500 kHz`) trading ramp tracking error against integrated phase noise.
- Exports `data/chirp_phase_error.csv` (2,001 samples: time, frequency error, phase error).

**Extras**
- Second-harmonic coexistence test: a radar harmonic interfering with the downlink, and an IF-type filter placed ahead of the front-end clip.
- 2.4 GHz microstrip patch antenna (Antenna Toolbox).
- Drone against ground-truck adaptive link (16-QAM to QPSK handoff) and a live multi-panel simulator.
- 2D L-band SAR point-target imaging driven by the exported PLL error, as an **illustrative stress test**.

---

## Requirements

- MATLAB R2026b (tested in MATLAB Online)
- Toolboxes: Simulink, Communications Toolbox, DSP System Toolbox, Signal Processing Toolbox, Control System Toolbox, RF Blockset, Mixed-Signal Blockset, Antenna Toolbox, UAV Toolbox

---

## How to run

1. Clone or download the repository.
2. In MATLAB, set the current folder to `matlab/`. The scripts find the `data/` and `results/` folders from there.
3. Run the scripts in this order. Each one prints its numbers and saves its figure to `results/`.

| Order | Script | What it does |
|---|---|---|
| 1 | `link_budget.m` | Data rate, QPSK and 16-QAM link budget |
| 2 | `baseband_link.m` | QPSK + RRC bit error rate against theory |
| 3 | `rf_tx_backoff.m` | Rapp amplifier P1dB and EVM against back-off |
| 4 | `rf_rx_adc.m` | Receiver cascade noise figure and ADC SNR |
| 5 | `rf_impairments.m`, `build_rf_link.m` | Impaired sensitivity; builds `rf_link.slx` |
| 6 | `step6_pll_lock.m` | PLL lock (`pll_chirp.slx`) |
| 7 | `step7_pll_ramp.m` | 1 ms linear ramp and its error |
| 8 | `step8_phase_noise.m` | Loop-bandwidth sweep; exports `data/chirp_phase_error.csv` |
| 9 | `uav_vehicle_link_3d.m` | Drone against truck adaptive link |
| 10 | `harmonic_filter_check.m` | Second-harmonic interference test |
| 11 | `patch_antenna_24ghz.m` | Patch antenna pattern |
| 12 | `sar_imaging_phase_error.m`, `sar_imaging_live.m` | SAR imaging demo (needs the CSV) |
| 13 | `demo_showcase.m` | Live five-panel simulator |

The CSV is already included in `data/`, so the SAR scripts run without repeating steps 6 to 8.

---

## Key results

| Subsystem | Result | Reference and notes |
|---|---|---|
| Baseband QPSK at `10 dB` Eb/N0 | BER `4.19e-06` (`101` errors in `24.1M` bits) | Theory `3.87e-06`; maximum offset `0.064 dB` across 0 to 10 dB |
| Link budget, QPSK | Sensitivity `-87.62 dBm`, range `8.49 km` | `12 Mbit/s`, `20 dBm` transmit power, `3 / 8 dBi` antennas, `4.0 dB` noise figure, `2 dB` margin, free space |
| Link budget, 16-QAM | Sensitivity `-83.77 dBm`, range `5.45 km` | Half the bandwidth, `3.85 dB` less sensitivity |
| Rapp power amplifier | IP1dB `2.43 dBm`, OP1dB `21.43 dBm` | EVM `3.54%` (`-2 dB` back-off) to `0.77%` (`10 dB`); `5 dB` back-off chosen |
| Four-stage receiver | Noise figure `4.101 dB` (simulated), gain `27.0 dB` | Friis theory `4.105 dB`. The Step 1 budget assumes `4.0 dB`. |
| ADC full-scale SNR | `49.12 / 61.56 / 73.65 dB` (8 / 10 / 12 bit) | Ideal `49.92 / 61.96 / 73.96 dB`; within `0.80 dB` |
| Impaired QPSK link | Sensitivity `-87.42 dBm`, range `8.29 km` | `0.20 dB` worse than ideal |
| Impaired 16-QAM link | Sensitivity `-82.77 dBm`, range `4.85 km` | `1.00 dB` worse than ideal |
| Simulink `rf_link.slx` | No errors observed in `241,980` bits at `10 dB` Eb/N0 | Consistent with theory, but too few bits to resolve a BER below about `1e-5` |
| PLL lock (`100 kHz` loop) | Locks to `1.250000 GHz` in `40.66 µs` | Behavioural model, `60°` phase margin |
| 1 ms chirp, `1.25 to 1.45 GHz` | RMS ramp error `16.49 kHz` (`0.0082%` of `200 MHz`), slope `2.0001e11 Hz/s` | From the exported CSV, the error is mostly a start-up transient: about `72 kHz` RMS in the first `50 µs` and about `2.5 kHz` from `200 µs` onward |
| Second-harmonic test (`8 dB` Eb/N0, `2.0M` bits) | Clean `1.93e-04`; with `+15 dB` spur `8.52e-02`; with filter `1.88e-04` | AWGN theory `1.91e-04`. Filter stopband rejection `110.5 dB` (idealised FIR, see below) |
| 2.4 GHz patch antenna | `10.08 dBi` directivity, `10.07 dBi` realised gain | `patchMicrostrip`, Antenna Toolbox |
| Adaptive link, drone (`100 m`) | `16-QAM` to `QPSK` at `4.32 km`; `QPSK` to `7.37 km` | `1 dB` bank loss |
| Adaptive link, truck (`2 m`) | `QPSK` at `1.93 km`; link lost past `3.27 km` | `+8 dB` ground loss |

### PLL loop-bandwidth trade-off

| Loop bandwidth | RMS ramp error | Phase noise at 1 / 10 / 100 kHz (dBc/Hz) | Integrated phase error |
|---|---|---|---|
| `25 kHz` | `118.25 kHz` | `-101.95 / -94.64 / -106.28` | `0.332°` |
| `100 kHz` | `16.49 kHz` | `-102.40 / -101.96 / -100.41` | `0.420°` |
| `500 kHz` | `1.50 kHz` | `-102.40 / -102.38 / -100.33` | `2.962°` |

A wider loop tracks the ramp better but lets more phase noise through. `100 kHz` was chosen as a compromise: it has neither the lowest ramp error nor the lowest integrated phase error.

---

## Visual highlights

| Full link sensitivity and impairments | 2.4 GHz patch antenna |
|---|---|
| ![Full link sensitivity comparison](results/step5_sensitivity_comparison.png) | ![2.4 GHz patch antenna pattern](results/upgrade3_patch_antenna.png) |

| PLL phase noise against ramp error | SAR imaging stress test (illustrative) |
|---|---|
| ![PLL loop bandwidth trade-off](results/step8_phase_noise_tradeoff.png) | ![SAR imaging stress test](results/upgrade4_sar_imaging.png) |

---

## Limitations and honest notes

- **Simulation only.** The amplifier, LNA, mixer and PLL are behavioural models. The link is judged against theory curves and the hand-calculated budget, not against hardware. Ranges are free-space estimates without fading or obstacles.
- **Harmonic test.** The spur sweeps `+20 to +40 MHz` above `2.48 GHz`, which is only the low end of the `2.50 to 2.90 GHz` second-harmonic band, at `+15 dB` relative to the signal. The `64-tap` FIR (pass `5 MHz`, stop `15 MHz`, sampled at `96 MS/s`) is applied **before** the `±2 V` clip, so it models an IF filter ahead of the saturation point and not a digital filter after the ADC. The `110.5 dB` rejection is a property of the idealised filter model. A real design would also need an RF filter ahead of the LNA to prevent front-end saturation.
- **SAR imaging is an illustrative stress test.** The simulated radar pulse is `0.853 µs` long (`256` samples at `300 MS/s`, `200 MHz` chirp), but the PLL error record covers `1 ms`. The script maps the whole record onto the short pulse, a time compression of about `1,170`, and also reuses it as pulse-to-pulse phase. This greatly exaggerates the error, so the images show what a large phase error does and not what this PLL does. The `222.443°` RMS figure is the integrated CSV error, not a phase error measured in the image. The `5x` panel multiplies the same error by five.
- **SAR geometry.** `64` pulses over an `80 m` aperture give about `1.27 m` between pulses, far wider than a quarter wavelength, so the faint spots near the image edges are probably azimuth ambiguities. The scene is kept small so that the targets stay inside the unambiguous region.
- **Link budget assumptions.** The budget assumes a `4.0 dB` noise figure, a `3 dBi` drone antenna and an `8 dBi` ground antenna. The simulated patch antenna has `10.08 dBi` directivity but is not used in the budget.
- **Bit counts.** Low-BER results depend on the number of bits simulated. The harmonic test is run at `8 dB` Eb/N0 over `2.0M` bits so that hundreds of errors are counted.

---

## Repository structure

```text
rf-subsystems/
├── matlab/
│   ├── link_budget.m              # Step 1: QPSK and 16-QAM link budget
│   ├── baseband_link.m            # Step 2: RRC baseband QPSK BER against theory
│   ├── rf_tx_backoff.m            # Step 3: Rapp SSPA P1dB and EVM/BER against back-off
│   ├── rf_rx_adc.m                # Step 4: four-stage receiver NF and 8/10/12-bit ADC
│   ├── rf_impairments.m           # Step 5: impaired sensitivity and 16-QAM
│   ├── build_rf_link.m            # Step 5: builds Simulink rf_link.slx
│   ├── rf_link.slx                # Simulink 2.4 GHz baseband-to-RF model
│   ├── step6_pll_lock.m           # Step 6: fractional-N PLL lock (pll_chirp.slx)
│   ├── step7_pll_ramp.m           # Step 7: 1 ms linear chirp and RMS error
│   ├── step8_phase_noise.m        # Step 8: loop-bandwidth sweep and CSV export
│   ├── pll_chirp.slx              # Simulink behavioural phase-domain PLL
│   ├── uav_vehicle_link_3d.m      # Drone against truck adaptive link
│   ├── harmonic_filter_check.m    # Second-harmonic interference and filter
│   ├── patch_antenna_24ghz.m      # 2.4 GHz microstrip patch antenna
│   ├── sar_imaging_phase_error.m  # 2D SAR imaging stress test with the CSV
│   ├── sar_imaging_live.m         # Live moving SAR scan animation
│   └── demo_showcase.m            # Live five-panel RF and DSP simulator
├── data/
│   ├── chirp_phase_error.csv      # Exported PLL error: time_s, freq_err_Hz, phase_err_rad
│   └── step2..step8 .mat          # Saved numerical results
└── results/                       # Generated PNG plots and Simulink diagrams
```

---

## Next steps

- **Proper phase-error test:** apply the PLL error to a `1 ms` dechirp model in the companion Python `sar-toolkit`, using the extra phase `e(t) - e(t - tau)` when the receiver mixes with a copy of the transmitted chirp, and `-e(t - tau)` when it mixes with an ideal chirp. Report peak level, `-3 dB` width and sidelobe level over many random seeds, and add per-pulse random phase noise for azimuth.
- **Settling:** compare results with and without the first `50 to 100 µs` of the ramp, which is where the start-up transient lies.
- **Receiver specifications:** use the Step 4 cascade (`LNA 15 dB / 2.5 dB NF`, `mixer -6 dB / 7 dB NF`, `IF filter -2 dB / 2 dB NF`, `IF amplifier 20 dB / 6 dB NF`) as targets for a transistor-level LTspice front end.
- **Logging:** record link margins, EVM and SAR image metrics in a SQLite database for regression tracking.

---

Author: Sudip Bhattacharya
