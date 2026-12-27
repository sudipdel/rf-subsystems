# Changelog

All notable changes to **RF Subsystems for a SAR Survey Drone** are documented here.

## [2.0.0] — V2 integration and validation update

This release consolidates the telemetry RF chain, L-band SAR timing and imaging models, coexistence experiments, canopy/obstacle scenes, and RF-to-SAR data hand-off around `data/rf_operating_profile.json`, `data/rf_system_summary.json`, and `data/rf_to_sar_profile.json`.

### Added

- A shared operating profile defining the 2.440 GHz telemetry carrier, 1.25–1.45 GHz SAR chirp, 1 ms chirp duration, 500 Hz PRF, 20 m/s platform speed, 80 m aperture, separate telemetry/baseband sampling modes, and explicit design assumptions.
- Receiver-cascade NF simulation and persistence of Friis and simulated NF results in `rf_system_summary.json`.
- Profile-driven PLL lock, chirp ramp and phase-noise scripts, with named chirp-error CSV columns and 2,000-pulse slow-time jitter output.
- Synthetic sampled-baseband coexistence experiment comparing clean, unmitigated blocker, IF-filtered, 50% blanking and 25% blanking conditions.
- A separate physical SAR second-harmonic frequency/power estimate, explicitly separated from the synthetic in-band BER experiment.
- Hysteresis-based adaptive UAV link simulation and two-element 2.44 GHz RO4350B patch-array model.
- Separate assumed L-band SAR transmitter and receiver budgets, including NESZ estimates and an explicit no-SAR-endurance result while SAR PA DC power is unspecified.
- Range-centred dechirped-beat SAR imaging with commanded-ramp phase-error coupling, slow-time jitter, Hamming/unwindowed IRF metrics, IMU compensation and blind PGA comparison.
- Assumed Weissberger foliage-loss data, canopy detection comparison, and synthetic canopy/obstacle/clutter image scene.
- Versioned `rf_to_sar_profile.json` integration export and a MATLAB pipeline runner.
- Two MATLAB Online live-demo screen recordings: RF mission/link console (36.3 s) and coupled SAR dashboard (42.3 s), stored in `demos/`.
- Expanded automated numerical and data-contract verification in `matlab/verify_all.m`.

### Changed

- Telemetry carrier and link-budget calculations use 2.440 GHz rather than the old 2.48 GHz reference.
- Slow-time phase-jitter data now contain 2,000 pulses at 500 Hz, rather than the earlier 128-pulse dataset.
- The chirp phase-error CSV now uses 2,001 named samples with the commanded-ramp reference and 7-column schema.
- SAR imaging and obstacle scenes use a shared 1 ms chirp / 500 Hz PRF profile and a 200 ksample/s complex dechirped-beat representation. This is explicitly distinguished from the telemetry ADC and raw RF/IF waveform.
- Telemetry payload activity (40%) and SAR RF chirp duty (50%) are represented as separate quantities.
- The README's verification table and performance descriptions now reflect the supplied 33-check run and its actual generated data.

### Fixed

- Receiver cascade noise simulation stage-added noise accounting; the supplied run measured 4.1008 dB simulated NF against 4.1054 dB Friis NF (0.0046 dB difference).
- Profile-driven PLL/ramp and telemetry values replaced duplicated hard-coded carrier/timing settings in key dependent scripts.
- QPSK bits are associated with a common QPSK symbol-centre time when applying pulse-synchronous blanking masks.
- The blanking experiment applies gating to the waveform and computes BER only on retained bits.
- Physical H2 reporting now includes offsets from both the telemetry carrier and the telemetry band upper edge.
- SAR image target masks use matched 2-D range/azimuth coordinate grids to avoid incompatible-array-size errors.
- IRF measurements use interpolated magnitude responses and record the boundary method. When a first minimum cannot be identified, the Hamming azimuth result uses a documented estimated-boundary fallback instead of silently presenting it as an exact first-null metric.
- The canopy script filename spelling was standardized to `canopy_penetration_check.m`.
- MATLAB structure fields in the RF-to-SAR exporter use valid identifier names (`blanking_50pct`, `blanking_25pct`).
- Verification reporting formats the 0.5 chirp-duty fraction as 50.0%, not 0.5%.

### Supplied run results (27 December 2026)

- Automated verification: **33/33 PASS**.
- Telemetry PA output: 21.239 dBm OBO and 23.892 dBm DPD; DPD increase: 2.652 dB.
- Receiver noise figure: 4.1054 dB Friis; 4.1008 dB simulated; 0.0046 dB difference.
- Telemetry link data rate: 12.0 Mbit/s; raw payload-derived rate: 9.6 Mbit/s.
- Coexistence BER: clean 1.925e-4; unmitigated synthetic blocker 8.044e-2; IF filtered 1.905e-4; 50% blanked 2.007e-4; 25% blanked 6.929e-2.
- SAR profile: 1.350 GHz centre, 200 MHz bandwidth, 1 ms chirp, 500 Hz PRF, 2,000 pulses, 0.04 m pulse spacing.
- SAR NESZ estimates: -59.21 dB at 1 km and -38.23 dB at 5 km using assumed L-band SAR inputs.
- SAR Hamming resolution metrics: 0.986 m range and 1.889 m azimuth. Hamming azimuth PSLR/ISLR use an estimated boundary fallback.
- Autofocus PSLR: -3.60 dB uncorrected, -19.11 dB IMU, -27.08 dB PGA; PGA phase residual 1.958 rad and correlation 0.884.
- Canopy/obstacle scene: assumed 20.12 dB T3 foliage loss and 40 dB T4 shadow; measured image reductions 18.54 dB and 32.78 dB respectively.

### Validation boundary and known limitations

The 33/33 result is a software regression/data-contract result reported by the supplied MATLAB Online run. It is not hardware or flight validation. The SAR transmitter, H2 suppression, isolation and receiver compression limits remain assumptions. The synthetic in-band BER blocker is not the physical 2.50–2.90 GHz H2. The P/L/X detection check excludes clutter and shares an L-band NESZ reference. The obstacle shadow is imposed attenuation. The Hamming azimuth sidelobe metric uses an estimated boundary fallback, and the PGA phase residual remains substantial.

The reviewed release package includes 23 static result PNGs, the live-demo MATLAB scripts, and two MP4 dashboard recordings in `demos/`. A saved MATLAB command-window log was not supplied.

## [1.0.0] — Initial baseline

- Initial RF subsystem baseline with the original telemetry PA/link model, Simulink RF link model, PLL/chirp experiments and preliminary SAR imaging scripts.