%% Upgrade 2 (V2): Coupled 2nd-Harmonic Coexistence & Pulse-Synced Gating
%   1. Reads Phase 1 PA power/link rate (rf_system_summary.json) and Phase 2
%      chirp trajectory + PRF (chirp_phase_error.csv).
%   2. Keeps N_rep = 10 at Eb/N0 = 8 dB, IF filter BEFORE +/-2 V clip, and
%      exact FIR group-delay alignment (no best-lag search).
%   3. Adds Novelty 3: pulse-synced coexistence gating (BER vs. throughput).
%
% Model notes:
%   - Swept +20 -> +40 MHz offset uses the normalized shape of Phase 2's
%     actual_freq_Hz (preserving its 0-50 us PLL startup wobble) repeated
%     at the real radar PRF = 500 Hz (PRI = 2 ms).
%   - PA 2nd harmonic (-35 dBc) is an illustrative worst-case stress value.
clear; clc; close all;

[~, cur_dir] = fileparts(pwd);
base_dir = pwd;
if strcmp(cur_dir, 'matlab'), base_dir = fileparts(pwd); end
data_dir = fullfile(base_dir, 'data');
res_dir  = fullfile(base_dir, 'results');
if ~exist(res_dir, 'dir'), mkdir(res_dir); end

%% 1. Load Phase 1 & Phase 2 Single-Source-of-Truth Data
json_path = fullfile(data_dir, 'rf_system_summary.json');
summary = jsondecode(fileread(json_path));

P_tx_obo_dBm  = summary.pa.P_tx_obo_dBm;
P_tx_dpd_dBm  = summary.pa.P_tx_dpd_dBm;
link_rate_Mbps = 12.0;
if isfield(summary, 'link_budget') && isfield(summary.link_budget, 'link_rate_Mbps')
    link_rate_Mbps = summary.link_budget.link_rate_Mbps;
end
prf_Hz = 500;
if isfield(summary, 'pll') && isfield(summary.pll, 'prf_Hz')
    prf_Hz = summary.pll.prf_Hz;
end
PRI_s = 1 / prf_Hz; % 2.0 ms

% Load Phase 2 chirp trajectory (normalized 0 -> 1 shape with PLL transient)
chirp_csv = fullfile(data_dir, 'chirp_phase_error.csv');
T_chirp = readtable(chirp_csv);
t_ch    = T_chirp.time_s;
f_ch    = T_chirp.actual_freq_Hz;
f_ch_norm = (f_ch - f_ch(1)) / (f_ch(end) - f_ch(1)); % ~0..1 with startup wobble
T_chirp_s = t_ch(end); % 1.0 ms

%% 2. Settings
M = 4; k = 2; sps = 16; span = 10; rolloff = 0.35;
fs = 6e6 * sps;              % 96 MS/s
ebno = 8;                    % dB (theory BER ~1.9e-4)
N_bits = 200000;             % bits per repeat (16.67 ms = ~8.3 PRIs)
N_rep = 10;
spur_dB = 15;                % illustrative +15 dB stress test
clip_level = 2.0;            % front-end saturation (+/- V)

% Coexistence gating duty cycles (radar active window inside each PRI)
duty_50 = T_chirp_s / PRI_s; % 50% (full 1.0 ms chirp @ 500 Hz PRF)
duty_25 = 0.25;              % 25% (0.5 ms short-burst / blanking window)
T_gate_25 = duty_25 * PRI_s;

txFilter = comm.RaisedCosineTransmitFilter('RolloffFactor', rolloff, ...
    'FilterSpanInSymbols', span, 'OutputSamplesPerSymbol', sps);
rxFilter = comm.RaisedCosineReceiveFilter('RolloffFactor', rolloff, ...
    'FilterSpanInSymbols', span, 'InputSamplesPerSymbol', sps, 'DecimationFactor', sps);

snr_samp   = ebno + 10*log10(k) - 10*log10(sps);
clip_adc   = @(x) complex(min(max(real(x), -clip_level), clip_level), ...
                          min(max(imag(x), -clip_level), clip_level));
delay_bits = span * k;       % Tx + Rx pulse-shaping delay

%% 3. IF Interference-Rejection Filter (pass 5 MHz, stop 15 MHz)
lpFilt = designfilt('lowpassfir', 'FilterOrder', 64, ...
    'PassbandFrequency', 5e6, 'StopbandFrequency', 15e6, 'SampleRate', fs);
[H, fH] = freqz(lpFilt, 4096, fs);
stop_att_dB = -max(20*log10(abs(H(fH >= 15e6))));
pass_dev_dB = max(abs(20*log10(abs(H(fH <= 5e6)))));
gd_samples  = (numel(lpFilt.Coefficients) - 1) / 2; % 32 samples
lag_bits    = round(gd_samples / sps) * k;         % 4 bits

%% 4. Repeated Runs: Clean / Spur / IF Filter / Pulse-Synced Gating
errs  = zeros(1, 5);
nbits = zeros(1, 5);

for rep = 1:N_rep
    rng(rep);
    reset(txFilter);

    b    = randi([0 1], N_bits, 1);
    s    = pskmod(b, M, pi/4, 'InputType', 'bit');
    x_tx = txFilter(s); x_tx = x_tx / rms(x_tx);
    x_awgn = awgn(x_tx, snr_samp, 'measured');

    % Phase 2-coupled swept 2nd harmonic (+20 to +40 MHz) repeating at PRF = 500 Hz
    t = (0:length(x_awgn)-1)' / fs;
    t_mod = mod(t, PRI_s);
    active_50 = t_mod < T_chirp_s;
    active_25 = t_mod < T_gate_25;

    f_spur = zeros(size(t));
    f_norm_rep = interp1(t_ch, f_ch_norm, t_mod(active_50), 'linear', 'extrap');
    f_spur(active_50) = 20e6 + 20e6 * f_norm_rep; % tracks real PLL transient shape

    spur = zeros(size(t));
    spur(active_50) = 10^(spur_dB/20) * exp(1j * 2*pi * cumtrapz(t(active_50), f_spur(active_50)));

    % Unmitigated (pulsed +15 dB spur) vs. IF filter before +/-2 V clip
    x_int  = x_awgn + spur;
    x_filt = filter(lpFilt, x_int);

    % Bit-time grid for pulse-synced gating (skip bits falling inside radar gate)
    t_bit = ((0:N_bits-1)' / k) * (sps / fs);
    gate_keep_50 = mod(t_bit, PRI_s) >= T_chirp_s;
    gate_keep_25 = mod(t_bit, PRI_s) >= T_gate_25;

    [e1, n1] = count_errors(b, x_awgn, rxFilter, clip_adc, M, delay_bits, true(N_bits,1));
    [e2, n2] = count_errors(b, x_int,  rxFilter, clip_adc, M, delay_bits, true(N_bits,1));
    [e3, n3] = count_errors(b, x_filt, rxFilter, clip_adc, M, delay_bits + lag_bits, true(N_bits,1));
    [e4, n4] = count_errors(b, x_int,  rxFilter, clip_adc, M, delay_bits, gate_keep_50);
    [e5, n5] = count_errors(b, x_awgn, rxFilter, clip_adc, M, delay_bits, gate_keep_25);

    errs  = errs  + [e1 e2 e3 e4 e5];
    nbits = nbits + [n1 n2 n3 n4 n5];
end

ber        = errs ./ nbits;
ber_theory = berawgn(ebno, 'psk', M, 'nondiff');

%% 5. Spectrum (Blackman-Harris, last repeat)
win = blackmanharris(2048);
[p1, f1] = pwelch(x_int,  win, 1024, 2048, fs, 'centered', 'power');
[p2, f2] = pwelch(x_filt, win, 1024, 2048, fs, 'centered', 'power');

spur_mask  = (f1 >= 20e6) & (f1 <= 40e6);
psd_rej_dB = 10*log10(mean(p1(spur_mask)) / mean(p2(spur_mask)));

%% 6. Phase 1 Coupled Isolation Sweep (30 to 50 dB Tx->Rx Isolation)
iso_dB     = linspace(30, 50, 21);
h2_rej_dBc = 35; % Illustrative PA 2nd-harmonic level (-35 dBc)
rx_noise_dBm = -174 + 10*log10(6e6 * (1 + rolloff)) + summary.link_budget.NF_dB; % -100.81 dBm (8.1 MHz BW)
p_h2_obo_dBm = (P_tx_obo_dBm - h2_rej_dBc) - iso_dB;
p_h2_dpd_dBm = (P_tx_dpd_dBm - h2_rej_dBc) - iso_dB;
p_sat_warn_dBm = -50; % Illustrative front-end compression concern level

%% 7. Print Summary Table
tput_Mbps = link_rate_Mbps * [1, 1, 1, 1-duty_50, 1-duty_25];
labels = {'Clean (no spur)', ...
          sprintf('Unmitigated (+%d dB, 50%% duty)', spur_dB), ...
          'IF Filter before clip', ...
          'Pulse Gating (50% duty)', ...
          'Pulse Gating (25% duty)'};

fprintf('--- Upgrade 2 (V2): Coexistence & Pulse Gating (Eb/N0 = %g dB, PRF = %d Hz) ---\n', ebno, prf_Hz);
fprintf('Theory AWGN BER                      : %.2e\n', ber_theory);
for i = 1:5
    fprintf('%-32s : BER = %.2e (%6d / %7d) | Eff. Tput = %5.2f Mbps\n', ...
        labels{i}, ber(i), errs(i), nbits(i), tput_Mbps(i));
end
fprintf('Filter ideal freqz rejection (>=15M) : %.1f dB (passband dev %.2f dB)\n', stop_att_dB, pass_dev_dB);
fprintf('Observed PSD attenuation (+20..+40M) : %.1f dB (Blackman-Harris pwelch)\n', psd_rej_dB);
fprintf('Alignment lag used                   : %d bits (group delay %d samples)\n', lag_bits, gd_samples);
fprintf('OBO vs DPD H2 spur @ 40 dB isolation : %.2f vs %.2f dBm (delta = +%.2f dB)\n', ...
    p_h2_obo_dBm(iso_dB==40), p_h2_dpd_dBm(iso_dB==40), P_tx_dpd_dBm - P_tx_obo_dBm);

%% 8. Publication-Grade 3-Panel Figure
c_red  = [0.80, 0.22, 0.18];
c_blue = [0.16, 0.44, 0.72];
c_teal = [0.08, 0.56, 0.47];
c_org  = [0.85, 0.37, 0.01];

fig = figure('Color', 'w', 'Position', [60 80 1420 470]);
tl  = tiledlayout(1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');

% Panel 1: Blackman-Harris PSD
ax1 = nexttile(tl, 1); hold(ax1, 'on');
plot(ax1, f1/1e6, 10*log10(p1+1e-12), 'Color', c_red,  'LineWidth', 1.3);
plot(ax1, f2/1e6, 10*log10(p2+1e-12), 'Color', c_blue, 'LineWidth', 1.6);
set(ax1, 'Box', 'off', 'GridLineStyle', ':', 'GridAlpha', 0.35, 'TickDir', 'out', 'FontSize', 9.2);
grid(ax1, 'on');
xlabel(ax1, 'Offset from 2.48 GHz (MHz)', 'FontWeight', 'bold');
ylabel(ax1, 'Power (dB)', 'FontWeight', 'bold');
title(ax1, sprintf('1. Swept H2 PSD (freqz: %.1f dB | PSD: %.1f dB)', stop_att_dB, psd_rej_dB), 'FontSize', 10.2);
legend(ax1, {'Before IF filter (Phase 2 chirp)', 'After IF filter (before clip)'}, ...
    'Location', 'northwest', 'Box', 'off', 'FontSize', 8.0);

% Panel 2: BER vs. Effective Throughput (Novelty 3)
ax2 = nexttile(tl, 2); hold(ax2, 'on');
cats = categorical({'Unmitigated', 'IF Filter', 'Gate (50%)', 'Gate (25%)'});
cats = reordercats(cats, {'Unmitigated', 'IF Filter', 'Gate (50%)', 'Gate (25%)'});
bar_ber  = [ber(2), ber(3), ber(4), ber(5)];
bar_tput = [tput_Mbps(2), tput_Mbps(3), tput_Mbps(4), tput_Mbps(5)];
yyaxis(ax2, 'left');
b_h = bar(ax2, cats, log10(max(bar_ber, 1e-6)), 0.55, ...
    'BaseValue', -4.5, 'FaceColor', c_blue, 'EdgeColor', 'none');
text(ax2, 1:4, log10(max(bar_ber, 1e-6)) + 0.14, ...
    arrayfun(@(x) sprintf('%.1e', x), bar_ber, 'UniformOutput', false), ...
    'HorizontalAlignment', 'center', 'FontSize', 7.3, 'Color', c_blue, 'FontWeight', 'bold');
ylim(ax2, [-4.5, 0]);
yticks(ax2, [-4 -3 -2 -1 0]);
yticklabels(ax2, {'10^{-4}', '10^{-3}', '10^{-2}', '10^{-1}', '10^{0}'});
ylabel(ax2, 'Bit Error Rate (log scale)', 'FontWeight', 'bold');
yline(ax2, log10(ber_theory), ':k', 'AWGN Theory', 'LabelHorizontalAlignment', 'left', 'FontSize', 7.5);
yyaxis(ax2, 'right');
plot(ax2, cats, bar_tput, '-o', 'Color', c_org, 'LineWidth', 2.0, ...
    'MarkerFaceColor', c_org, 'MarkerSize', 7);
ylim(ax2, [0, 14]);
ylabel(ax2, 'Effective Throughput (Mbps)', 'FontWeight', 'bold');
set(ax2, 'Box', 'off', 'GridLineStyle', ':', 'GridAlpha', 0.3, 'FontSize', 9.0);
grid(ax2, 'on');
title(ax2, '2. BER vs. Throughput (Coexistence Trade-Off)', 'FontSize', 10.2);

% Panel 3: Phase 1 OBO vs. DPD Isolation Sweep
ax3 = nexttile(tl, 3); hold(ax3, 'on');
plot(ax3, iso_dB, p_h2_obo_dBm, 'Color', c_teal, 'LineWidth', 1.9);
plot(ax3, iso_dB, p_h2_dpd_dBm, '--', 'Color', c_org, 'LineWidth', 2.0);
yline(ax3, p_sat_warn_dBm, ':r', 'Illustrative Rx warning (-50 dBm)', ...
    'LabelHorizontalAlignment', 'right', 'FontSize', 7.5, 'HandleVisibility', 'off');
set(ax3, 'Box', 'off', 'GridLineStyle', ':', 'GridAlpha', 0.35, 'TickDir', 'out', 'FontSize', 9.2);
grid(ax3, 'on');
xlabel(ax3, 'Tx\rightarrowRx Antenna Isolation (dB)', 'FontWeight', 'bold');
ylabel(ax3, 'Rx 2nd-Harmonic Power (dBm)', 'FontWeight', 'bold');
title(ax3, '3. H2 Spur vs. Isolation (OBO vs. DPD)', 'FontSize', 10.2);
legend(ax3, {sprintf('OBO (%.2f dBm)', P_tx_obo_dBm), sprintf('DPD (%.2f dBm)', P_tx_dpd_dBm)}, ...
    'Location', 'northeast', 'Box', 'off', 'FontSize', 8.2);

title(tl, 'Upgrade 2 (V2): Phase 2-Coupled 2nd-Harmonic Coexistence & Pulse Gating', ...
    'FontSize', 13, 'FontWeight', 'bold');
exportgraphics(fig, fullfile(res_dir, 'upgrade2_harmonic_filter.png'), 'Resolution', 180);

%% 9. Update Single Source of Truth JSON
summary.coexistence = struct( ...
    'prf_Hz',                   prf_Hz, ...
    'spur_stress_dB',           spur_dB, ...
    'ideal_freqz_rej_dB',       round(stop_att_dB, 2), ...
    'observed_psd_rej_dB',      round(psd_rej_dB, 2), ...
    'ber_theory',               ber_theory, ...
    'ber_clean',                ber(1), ...
    'ber_unmitigated_50pct',    ber(2), ...
    'ber_if_filter',            ber(3), ...
    'ber_gated_50pct',          ber(4), ...
    'ber_gated_25pct',          ber(5), ...
    'tput_raw_Mbps',            link_rate_Mbps, ...
    'tput_gated_50pct_Mbps',    round(tput_Mbps(4), 2), ...
    'tput_gated_25pct_Mbps',    round(tput_Mbps(5), 2), ...
    'h2_assumed_dBc',           -h2_rej_dBc, ...
    'rx_noise_dBm_ref',         rx_noise_dBm);

fid = fopen(json_path, 'w');
fwrite(fid, jsonencode(summary, 'PrettyPrint', true));
fclose(fid);
fprintf('Updated data/rf_system_summary.json (summary.coexistence)\n');

%% Local function
function [n_err, n_cmp] = count_errors(b, x, rxFilter, clip_adc, M, total_delay_bits, keep_mask)
    reset(rxFilter);
    y = pskdemod(rxFilter(clip_adc(x)), M, pi/4, 'OutputType', 'bit');
    n_cmp_full = min(numel(b), numel(y)) - total_delay_bits;
    b_ref = b(1:n_cmp_full);
    y_ref = y(total_delay_bits+1 : total_delay_bits+n_cmp_full);
    m_use = keep_mask(1:n_cmp_full);
    n_cmp = sum(m_use);
    [n_err, ~] = biterr(b_ref(m_use), y_ref(m_use));
end