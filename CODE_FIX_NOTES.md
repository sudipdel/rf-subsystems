# RF Subsystems V2 — Code Fix and Validation Notes

## Current delivered state

The supplied review archive is the manually executed V2 working copy. It contains the MATLAB/Simulink source, operating profile, generated data contracts, 23 result PNGs, and the latest summary/export JSON files.

The MATLAB Online output supplied on 27 December 2026 reported **33 / 33 checks passed** in `matlab/verify_all.m`. This is automated software/data-contract validation only; it is not hardware, antenna-chamber, flight, foliage-field, or regulatory validation.

## Key V2 operating assumptions

- Telemetry carrier: 2.440 GHz; band edges used for reporting: 2.400–2.4835 GHz.
- Telemetry raw payload-derived rate: 9.6 Mbit/s; model link data rate including configured 25% overhead factor: 12.0 Mbit/s.
- Telemetry payload activity fraction: 40%; SAR chirp duty: 50%. These are separate schedule quantities.
- SAR chirp: 1.25–1.45 GHz, 200 MHz bandwidth, 1 ms duration, 500 Hz PRF, 20 m/s platform speed, 80 m aperture, 2,000 slow-time pulses.
- SAR image processing uses a range-centred complex dechirped-beat representation at 200 ksample/s. It is not the raw 200 MHz chirp RF/IF signal or the 2 MS/s telemetry ADC.
- SAR peak TX power (30 dBm), H2 suppression (35 dBc), receiver stages, antenna gain, system loss, total Tx/Rx isolation and LNA compression reference are assumed values.
- SAR PA DC power is unspecified; full SAR-system endurance is not reported.

## Main corrected areas

- `matlab/rf_rx_adc.m`: receiver noise propagation was corrected. Supplied measured output: 4.1054 dB Friis NF, 4.1008 dB simulated NF, 0.0046 dB difference. ADC checks for 8/10/12 bits were within 1 dB.
- `matlab/link_budget.m`: uses the configured 2.440 GHz telemetry carrier, profile-derived data rate, and receiver NF from the receiver cascade.
- `matlab/step6_pll_lock.m`, `step7_pll_ramp.m`, `step8_phase_noise.m`: use shared PLL and SAR profile parameters and export named chirp/slow-time data contracts.
- `matlab/harmonic_filter_check.m`: QPSK bit pairs share their symbol-centre time for pulse gating; gating is applied to the waveform; BER is counted on retained bits. Synthetic +20–40 MHz baseband interference is separated from the physical 2.50–2.90 GHz SAR H2 estimate.
- `matlab/sar_systems_budget.m`: separates telemetry PA from assumed L-band SAR transmitter/receiver, computes average SAR RF power from 50% chirp duty and does not invent SAR PA DC/endurance.
- `matlab/sar_imaging_phase_error.m`: uses shared profile timing, matched 2-D coordinate masks and records the IRF boundary-measurement method. Clean Hamming azimuth first-null boundaries were not found in the supplied run; an estimated boundary fallback is recorded. PGA phase residual remains 1.958 rad.
- `matlab/sar_canopy_obstacle_imaging.m`: uses matched 2-D range/azimuth grids, target-specific delayed phase error, assumed foliage attenuation, clutter and imposed obstacle shadow.
- `matlab/export_rf_to_sar_profile.m`: exports a versioned JSON contract with PLL, chirp, slow-time, telemetry, SAR receiver/transmitter assumptions, coexistence results, physical H2 estimate and SAR imaging metrics.
- `matlab/verify_all.m`: checks profile and output consistency, BER arithmetic, timing, transmitter/receiver separation, SAR image metrics, canopy and obstacle outputs, integration contract presence/schema, and required figure presence.

## Supplied numerical outcomes

- PA OBO/DPD output: 21.239 / 23.892 dBm (2.652 dB increase).
- Link: 2.440 GHz, 12.0 Mbit/s; QPSK / 16-QAM model ranges: 9.513 / 6.109 km OBO and 12.911 / 8.291 km DPD.
- Coexistence BER: clean 1.925e-4; unmitigated 8.044e-2; IF filtered 1.905e-4; 50% blanking 2.007e-4; 25% blanking 6.929e-2.
- SAR NESZ estimates: -59.21 dB at 1 km and -38.23 dB at 5 km.
- Hamming SAR resolution: 0.986 m range and 1.889 m azimuth.
- PGA: -27.08 dB azimuth PSLR; phase residual 1.958 rad; phase correlation 0.884.
- Canopy two-way loss at 27 m: approximately 20.12 dB L-band; obstacle image reductions: T3 18.54 dB, T4 32.78 dB.

## Files and run order

Run manually from `rf-subsystems/matlab` in this order:

1. `rf_tx_backoff.m`
2. `baseband_link.m`
3. `rf_rx_adc.m`
4. `link_budget.m`
5. `rf_impairments.m`
6. `step6_pll_lock.m`
7. `step7_pll_ramp.m`
8. `step8_phase_noise.m`
9. `harmonic_filter_check.m`
10. `uav_vehicle_link_3d.m`
11. `patch_antenna_24ghz.m`
12. `canopy_penetration_check.m`
13. `sar_systems_budget.m`
14. `sar_imaging_phase_error.m`
15. `canopy_detection_check.m`
16. `sar_canopy_obstacle_imaging.m`
17. `export_rf_to_sar_profile.m`
18. `verify_all.m`

Optional interactive demos: `sar_imaging_live.m` and `demo_showcase.m`.

## Archive completeness note

## Archive completeness

The reviewed V2 project includes 23 static result figures,
two MP4 live-demo recordings, MATLAB/Simulink source files,
generated CSV and JSON data contracts, and updated documentation.

The live-demo recordings are illustrative demonstrations
and do not replace numerical or hardware validation.


## Live-demo recordings

The reviewed package includes `demos/rf_subsystems_live_console.mp4` (36.3 s) and `demos/live_coupled_sar_dashboard.mp4` (42.3 s). These are screen recordings of MATLAB Online demonstrations; they are illustrative UI evidence and do not replace numerical or hardware validation.
