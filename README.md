# RF Subsystems for a SAR Survey Drone — Version 2

A MATLAB/Simulink engineering prototype for a telemetry RF chain and an L-band synthetic-aperture-radar (SAR) processing chain. Version 2 uses a shared operating profile, structured CSV/JSON hand-off data, RF/SAR coexistence experiments, SAR image simulations, and an automated numerical/data-contract verification script.

> **Validation status:** The supplied MATLAB Online run reported **33/33 automated checks passed** on 27 December 2026. This verifies the checks implemented in `matlab/verify_all.m`; it is **not** hardware, flight, antenna-range, or field validation. Several RF/SAR parameters are explicit design assumptions and are labelled as such below.

## 1. V2 operating profile

| Subsystem parameter | Configured value |
|---|---:|
| Telemetry carrier | 2.440 GHz |
| Telemetry band edges used in reporting | 2.400–2.4835 GHz |
| Telemetry ADC | 2 MS/s, 12 bit |
| Payload activity fraction | 40% |
| Framing overhead factor | 25% |
| Raw payload-derived rate | 9.6 Mbit/s |
| Link data rate used by the model | 12.0 Mbit/s |
| Telemetry receiver noise figure | 4.105 dB (Step 4 Friis result) |
| SAR chirp | 1.25–1.45 GHz, 200 MHz bandwidth |
| SAR centre frequency | 1.350 GHz |
| SAR chirp duration / PRF / duty | 1 ms / 500 Hz / 50% |
| Platform speed / aperture | 20 m/s / 80 m |
| Slow-time pulses / spacing | 2,000 / 0.04 m |
| SAR image beat-signal sample rate | 200 ksample/s complex |

**Sampling-model distinction:** The SAR image scripts use a range-centred, complex dechirped-beat representation at 200 ksample/s. This is not the raw 200 MHz RF/IF chirp and is not the 2 MS/s telemetry ADC stream. The distinction is recorded in `data/rf_operating_profile.json` and `data/rf_to_sar_profile.json`; an external SAR receiver must explicitly adapt/resample the data model as appropriate.

Telemetry payload activity (40%) and SAR chirp duty (50%) are separate scheduled quantities and must not be treated as interchangeable.

## 2. Main results from the supplied run

### 2.1 Telemetry PA, receiver and link budget

The behavioural telemetry PA model uses a 30 dBm saturation target. The OBO and DPD operating points were:

| Metric | 5 dB OBO, no DPD | 2 dB OBO, with DPD |
|---|---:|---:|
| PA output | 21.239 dBm | 23.892 dBm |
| EVM | 1.091% | 0.714% |
| ACPR | -42.61 dBc | -50.58 dBc |
| PAE | 10.06% | 15.60% |
| DC input | 1.309 W | 1.553 W |
| Dissipated power | 1.177 W | 1.311 W |

The model reports a **2.652 dB** output-power increase with DPD. These are behavioural-model results, not measured PA hardware results.

The receiver cascade check reported:

- Friis noise figure: **4.1054 dB**
- Simulated noise figure: **4.1008 dB**
- Absolute difference: **0.0046 dB**
- ADC SNR comparisons: 8-, 10-, and 12-bit cases were within the script's 1 dB tolerance.

The configured link budget uses 2.440 GHz, 4.1054 dB receiver NF, 3 dBi transmit gain, 8 dBi receive gain, and 2 dB link margin.

| Modulation | Hand-calculated sensitivity | Simulated sensitivity | OBO range | DPD range |
|---|---:|---:|---:|---:|
| QPSK | -87.515 dBm | -87.488 dBm | 9.513 km | 12.911 km |
| 16-QAM | -83.668 dBm | -82.941 dBm | 6.109 km | 8.291 km |

Sensitivity differences were 0.027 dB for QPSK and 0.728 dB for 16-QAM, both within the 1.5 dB comparison tolerance used by the impairment script.

The 16-QAM impairment ablation reported cumulative sensitivity losses of 0.000, 0.086, 0.224, 0.547, and 0.543 dB across ideal AWGN, PA, LO phase noise, I/Q imbalance, and 12-bit ADC stages. The final approximately -0.004 dB incremental change is a small numerical/estimation variation, not evidence that quantization improves sensitivity.

### 2.2 PLL, chirp and slow-time phase data

The configured baseline PLL loop bandwidth is 100 kHz. The supplied Step 6 screenshot showed a lock time of approximately **40.7 μs** for the 1.25 GHz lock target. The chirp profile sweeps from 1.25 to 1.45 GHz over 1 ms.

- `chirp_phase_error.csv`: 2,001 rows, with named commanded-ramp reference columns.
- `pulse_phase_jitter.csv`: 2,000 pulses at 500 Hz.
- Pulse spacing: 0.04 m at 20 m/s.
- Slow-time PLL phase-jitter RMS: 0.0097°.
- Baseline usable-window QPE in the summary: 0.002428°.
- Integrated phase noise in the summary: 0.4201°.
- Paired-echo floor in the summary: -48.72 dBc.

The phase-error CSV uses the actual-minus-commanded frequency reference. The image model applies the delayed phase difference `epsilon(t - tau_rel) - epsilon(t)`.

### 2.3 Coexistence and pulse blanking

The BER coexistence test uses a **synthetic sampled-baseband +20 to +40 MHz blocker** at +15 dB relative amplitude. Its configured complex-baseband sample rate is 96 MS/s. This test is a stress surrogate; it is **not** a direct sampled simulation of the physical 2.50–2.90 GHz SAR second harmonic.

| Scenario | BER | Effective throughput |
|---|---:|---:|
| Clean AWGN | 1.925 × 10⁻⁴ | 12.000 Mbit/s |
| Synthetic blocker, unmitigated | 8.044 × 10⁻² | 12.000 Mbit/s |
| IF filter before clipping | 1.905 × 10⁻⁴ | 12.000 Mbit/s |
| 50% blanking | 2.007 × 10⁻⁴ | 5.741 Mbit/s |
| 25% blanking | 6.929 × 10⁻² | 8.740 Mbit/s |

The 50% blanking mask excluded retained bits overlapping the active 1 ms chirp interval; the 25% blanking case retained 34.207% of compared bits overlapping the active interval. Guard intervals reduce the effective throughput below the simple 6/9 Mbit/s duty-only estimates.

The simulated IF filter reported 110.49 dB ideal `freqz` stopband rejection and 113.55 dB measured stress-band PSD attenuation. These are results of the specified digital filter and simulated test, not measured RF filter performance.

The physical second-harmonic estimate is kept separate:

- SAR fundamental: 1.25–1.45 GHz.
- Physical H2 estimate: 2.50–2.90 GHz.
- Offset from 2.440 GHz telemetry carrier: +60 to +460 MHz.
- Offset from the 2.4835 GHz telemetry-band upper edge: +16.5 to +416.5 MHz.
- At an assumed 40 dB total Tx-to-Rx isolation, estimated H2 at the telemetry receiver input: -45 dBm.
- Assumed LNA compression reference: -10 dBm; calculated margin: 35 dB.

The 30 dBm SAR transmit peak, 35 dBc H2 suppression, total isolation, and LNA compression reference are design assumptions—not measured values. The isolation figure is a lumped path-loss assumption including coupling, geometry and preselection.

### 2.4 Adaptive mission link

The adaptive-link run reported a maximum bank angle of 26.6° and a 2.36 dB pointing loss. With ±1.5 dB hysteresis, mode changes fell from 4 to 2, and the link spent 53.7% of the simulated pass in 16-QAM. The reported 8.74 Mbit/s is the 25%-blanking stress-case throughput, not a universal mission throughput guarantee.

### 2.5 2.44 GHz patch array

The two-element RO4350B patch-array model reported:

- Element dimensions: 31.15 mm × 41.07 mm; substrate thickness: 1.524 mm.
- Element spacing: 86.07 mm (0.70 λ₀ at 2.440 GHz).
- Broadside directivity: 10.37 dBi.
- Broadside realised gain: 9.09 dBi.
- Estimated total efficiency: 74.5%.
- Minimum S11: -20.70 dB at 2.440 GHz.
- S21 at 2.440 GHz: -26.47 dB.
- -10 dB impedance bandwidth: 20 MHz (2.430–2.450 GHz).

The 20 MHz matched bandwidth is centred on the selected 2.440 GHz carrier; it does **not** cover the entire 2.400–2.4835 GHz band at the -10 dB criterion. These are antenna-toolbox simulation outputs, not chamber measurements.

### 2.6 SAR systems budget

The SAR transmitter and receiver are modelled separately from the telemetry PA and receiver.

| Parameter | Model result |
|---|---:|
| Assumed SAR peak RF power | 30 dBm (1 W) |
| Chirp-duty average RF power | 0.5 W (26.99 dBm) |
| Assumed SAR receiver cascade NF | 2.16 dB |
| Assumed SAR antenna gain | 12 dBi |
| Assumed system losses | 5 dB |
| NESZ at 1 km | -59.21 dB (assumed-input model) |
| NESZ at 5 km | -38.23 dB (assumed-input model) |
| PRF-derived unambiguous range | 299.8 km |
| Conventional pulsed T/R blind-range indicator | 149.9 km |

The 149.9 km blind-range indicator applies to a conventional pulsed radar with a 1 ms transmit interval; the script explicitly notes that it does not apply to simultaneous FMCW/dechirp operation. The very large PRF-derived unambiguous range is a timing calculation, not a validated operational drone range.

The 36.65 min OBO and 36.61 min DPD endurance values are **telemetry-PA-only illustrative estimates**. Full SAR-system endurance is not calculated because the L-band SAR PA DC input is unspecified.

The analytical 15° beam aperture estimates are 2.63 m (P-band), 0.85 m (L-band), and 0.12 m (X-band). The corresponding 1 mm path-vibration phase errors are approximately 1.04°, 3.24°, and 23.18°. These are analytical trade-off estimates, not designed antennas for all three bands.

### 2.7 SAR imaging, canopy and obstacle scenes

The SAR imaging scene uses 2,000 pulses, 500 Hz PRF, 1 ms chirps, a 200 MHz sweep, and a 200 ksample/s complex dechirped-beat representation.

| SAR metric | Unwindowed | Hamming |
|---|---:|---:|
| Range resolution | 0.693 m | 0.986 m |
| Range PSLR | -5.83 dB | -41.93 dB |
| Range ISLR | -4.87 dB | -37.07 dB |
| Azimuth resolution | 1.242 m | 1.889 m |
| Azimuth PSLR | -26.60 dB | -13.88 dB |
| Azimuth ISLR | -27.60 dB | -17.70 dB |

**Metric qualification:** The Hamming azimuth IRF did not yield first-null boundaries on both sides. Its reported PSLR/ISLR use the documented `2.5× half-3 dB-width` estimated-boundary fallback. They are local-window estimates, not exact first-null IEEE metrics. The method is saved in `data/rf_system_summary.json` under the `irf_boundary_method_*` fields.

The synthetic autofocus comparison reported azimuth PSLR of -3.60 dB uncorrected, -19.11 dB with IMU motion compensation, and -27.08 dB with blind PGA. The estimated PGA phase residual was 1.958 rad (112.2° RMS), with 0.884 correlation to the injected motion-plus-PLL phase. The image metric improves, but the phase residual remains substantial; precise motion-phase recovery is not established.

The Weissberger/ITU-R P.833 foliage model is labelled as assumed. For a 15 m canopy, the reported two-way losses at near/far path positions were P-band 14.6/20.3 dB, L-band 20.1/28.0 dB, and X-band 35.2/49.0 dB. The 20 dB attenuation path estimates were 46.4 m, 26.9 m and 11.7 m respectively.

The canopy detection calculation reports far-edge SNRs of 61.2 dB (P), 53.5 dB (L), and 32.5 dB (X), with all cases exceeding the configured 10 dB rule. **Clutter is not modelled in this band-comparison check**, and the same L-band NESZ is used as a common reference; it is not a fully optimized P/L/X receiver comparison.

The obstacle scene reported a 20.12 dB assumed two-way canopy loss on T3 and an imposed 40 dB shadow attenuation on T4. The image-derived reductions were 18.54 dB for T3 and 32.78 dB for T4; the wall extent measured 10.72 m against a 10 m assumed span. These differences arise in the synthetic scene/image measurement and should not be presented as exact reproduction of the imposed attenuations. The wall-shadow model is imposed amplitude attenuation, not an electromagnetic shadow solver.

## 3. Automated verification

The supplied MATLAB Online console output reported **33 / 33 checks passed**:

| Group | Number of checks | Scope |
|---|---:|---|
| P1 | 4 | Telemetry carrier, data rate, DPD gain, receiver NF |
| P2 | 7 | Chirp CSV schema/integration, pulse count/timebase, sampling, timing |
| P3 | 9 | BER arithmetic, blanking masks/throughput, filter result, physical H2 arithmetic |
| P4 | 7 | Separate SAR TX/RX, average power, NF, NESZ, imaging timing and finite KPIs |
| P5 | 3 | Canopy data schema, model assumptions, obstacle timing |
| IO | 3 | Integration JSON presence/schema and 16 required figures |
| **Total** | **33** | **All passed in the supplied run** |

The final line in the supplied run states: `All automated regression/data-contract checks passed. This is not hardware validation.` The 33 checks are software consistency/regression checks; they do not demonstrate field performance, RF compliance, real foliage penetration, antenna performance in a chamber, or flight readiness.

## 4. Manual execution order

Open MATLAB Online, set the Current Folder to `rf-subsystems/matlab`, and run the scripts individually in this order. Keep the repository's `data/` and `results/` folders beside `matlab/`.

```matlab
run('rf_tx_backoff.m')
run('baseband_link.m')
run('rf_rx_adc.m')
run('link_budget.m')
run('rf_impairments.m')
run('step6_pll_lock.m')
run('step7_pll_ramp.m')
run('step8_phase_noise.m')
run('harmonic_filter_check.m')
run('uav_vehicle_link_3d.m')
run('patch_antenna_24ghz.m')
run('canopy_penetration_check.m')
run('sar_systems_budget.m')
run('sar_imaging_phase_error.m')
run('canopy_detection_check.m')
run('sar_canopy_obstacle_imaging.m')
run('export_rf_to_sar_profile.m')
run('verify_all.m')
```

Alternatively, from the repository root:

```matlab
addpath('matlab')
run_v2_pipeline
```

Optional interactive/live dashboards (run after the standard pipeline):

```matlab
run('sar_imaging_live.m')
run('demo_showcase.m')
```

The reviewed project now includes two MP4 screen recordings in `demos/`: `rf_subsystems_live_console.mp4` (36.3 s) and `live_coupled_sar_dashboard.mp4` (42.3 s). Both are 1920-class H.264 recordings at 30 fps with AAC audio. They are demonstration recordings of the MATLAB Online dashboards, not independent numerical validation artifacts. A saved MATLAB command-window diary was not included.

## 7. Figure gallery

The following representative figures are embedded from the repository's `results/` directory. Open the PNG files in that directory for the full-resolution versions; the remaining generated result figures are also retained there.

### Telemetry PA compression and DPD

![Telemetry PA compression and DPD](results/step3_pa_compression.png)

### Receiver ADC spectra

![Receiver ADC spectra](results/step4_rx_adc.png)

### PLL lock response

![PLL lock response](results/step6_pll_lock.png)

### PLL chirp phase-noise trade-off

![PLL chirp phase-noise trade-off](results/step8_phase_noise_tradeoff.png)

### RF/SAR coexistence and harmonic analysis

![RF/SAR coexistence and harmonic analysis](results/upgrade2_harmonic_filter.png)

### Two-element patch-array radiation pattern

![Two-element patch-array radiation pattern](results/upgrade3_patch_antenna.png)

### SAR systems budget

![SAR systems budget](results/sar_systems_budget.png)

### SAR imaging and autofocus comparison

![SAR imaging and autofocus comparison](results/upgrade4_sar_imaging.png)

### Canopy and obstacle SAR imaging

![Canopy and obstacle SAR imaging](results/sar_canopy_obstacle.png)

The two screen-recorded demonstrations are stored separately in `demos/`: `rf_subsystems_live_console.mp4` and `live_coupled_sar_dashboard.mp4`.

## 8. Repository layout

```text
rf-subsystems/
├── README.md
├── CHANGELOG.md
├── CODE_FIX_NOTES.md
├── data/
│   ├── rf_operating_profile.json
│   ├── rf_system_summary.json
│   ├── rf_to_sar_profile.json
│   ├── chirp_phase_error*.csv
│   ├── pulse_phase_jitter*.csv
│   ├── canopy_loss.csv
│   ├── canopy_obstacle_detection.csv
│   └── step*.mat
├── matlab/
│   ├── *.m
│   └── *.slx
└── results/
    └── *.png
```

## 9. Scope and limitations

- Values identified as assumed in the operating profile or summary are modelling inputs, not measured hardware specifications.
- The telemetry PA, telemetry receiver, L-band SAR transmitter, and L-band SAR receiver are distinct model blocks; telemetry PA numbers must not be reused as SAR PA validation.
- Synthetic in-band coexistence BER is not a measured BER response to the physical H2 frequency range.
- The image-formation scripts use a compact dechirped-beat scene model, not a raw 200 MHz RF/IF capture chain.
- Hamming azimuth sidelobe metrics use an estimated boundary fallback in the supplied run; see the summary method fields.
- PGA image improvement does not by itself establish accurate phase recovery; the supplied phase residual is 1.958 rad.
- The P/L/X canopy detection comparison excludes clutter and uses a shared L-band NESZ reference.
- The obstacle shadow is an imposed amplitude model, not an EM propagation solution.
- The SAR transmitter DC power is unspecified, so full SAR battery endurance is not reported.
- Automated checks passing does not replace RF bench testing, antenna measurements, flight tests, safety review, or regulatory compliance.

## Recorded demonstrations

Two MATLAB Online screen recordings are included in `demos/`:

- `rf_subsystems_live_console.mp4` — RF mission/link console demonstration (36.3 seconds).
- `live_coupled_sar_dashboard.mp4` — live coupled SAR dashboard demonstration (42.3 seconds).

Both recordings are H.264 video at 30 fps with AAC audio. They illustrate software dashboards and are not independent hardware-validation evidence. A saved MATLAB command-window diary was not supplied.