%% Upgrade 2: Radar 2nd-Harmonic Interference into the 2.48 GHz Downlink
%   1. Runs N_rep repeats at Eb/N0 = 8 dB so bit errors are statistically countable
%      (at 10 dB, 200,000 bits gave only ~1 error, which is a resolution limit).
%   2. Separates ideal filter freqz rejection from observed Blackman-Harris PSD attenuation.
%   3. Aligns the filtered path using the filter's known group delay
%      (no "best of N lags" search after seeing the BER).
%
% Model notes (keep in README):
%   - The spur sweeps 20 -> 40 MHz above 2.48 GHz (low edge of the 2.50-2.90 GHz
%     L-band 2nd-harmonic band; illustrative coexistence stress test).
%   - The FIR is applied BEFORE the +/-2 V clip, modeling an IF filter ahead of
%     the saturation point, not a digital filter after the ADC.
clear; clc; close all;

[~, cur_dir] = fileparts(pwd);
base_dir = pwd;
if strcmp(cur_dir, 'matlab'), base_dir = fileparts(pwd); end

%% 1. Settings
M = 4; k = 2; sps = 16; span = 10; rolloff = 0.35;
fs = 6e6 * sps;              % 96 MS/s
ebno = 8;                    % dB (theory BER ~1.9e-4, so errors are countable)
N_bits = 200000;             % bits per repeat
N_rep = 10;                  % repeats, each with a different seed
spur_dB = 15;                % spur power relative to the signal (dB)
clip_level = 2.0;            % front-end saturation (+/- V)

txFilter = comm.RaisedCosineTransmitFilter('RolloffFactor', rolloff, ...
    'FilterSpanInSymbols', span, 'OutputSamplesPerSymbol', sps);
rxFilter = comm.RaisedCosineReceiveFilter('RolloffFactor', rolloff, ...
    'FilterSpanInSymbols', span, 'InputSamplesPerSymbol', sps, 'DecimationFactor', sps);

snr_samp = ebno + 10*log10(k) - 10*log10(sps);
clip_adc = @(x) complex(min(max(real(x), -clip_level), clip_level), ...
                        min(max(imag(x), -clip_level), clip_level));
delay_bits = span * k;       % Tx + Rx pulse-shaping delay

%% 2. Interference-rejection filter (pass 5 MHz, stop 15 MHz) and its freqz response
lpFilt = designfilt('lowpassfir', 'FilterOrder', 64, ...
    'PassbandFrequency', 5e6, 'StopbandFrequency', 15e6, 'SampleRate', fs);
[H, fH] = freqz(lpFilt, 4096, fs);
stop_att_dB = -max(20*log10(abs(H(fH >= 15e6))));        % ideal freqz rejection >= 15 MHz
pass_dev_dB = max(abs(20*log10(abs(H(fH <= 5e6)))));     % passband deviation <= 5 MHz
gd_samples  = (numel(lpFilt.Coefficients) - 1) / 2;      % linear-phase FIR group delay (32)
lag_bits    = round(gd_samples / sps) * k;               % 32 samples = 2 symbols = 4 bits

%% 3. Repeated runs: clean / with spur (saturated) / with filter before the clip
errs  = zeros(1, 3);
nbits = zeros(1, 3);
for rep = 1:N_rep
    rng(rep);
    reset(txFilter);

    b = randi([0 1], N_bits, 1);
    s = pskmod(b, M, pi/4, 'InputType', 'bit');
    x_tx = txFilter(s); x_tx = x_tx / rms(x_tx);         % unit RMS signal
    x_awgn = awgn(x_tx, snr_samp, 'measured');

    % Radar 2nd-harmonic spur, sweeping +20 to +40 MHz above 2.48 GHz
    t = (0:length(x_awgn)-1)' / fs;
    f_spur = 20e6 + (20e6 / t(end)) * t;
    spur = 10^(spur_dB/20) * exp(1j * 2*pi * cumtrapz(t, f_spur));
    x_int  = x_awgn + spur;
    x_filt = filter(lpFilt, x_int);                       % filter BEFORE the clip

    [e1, n1] = count_errors(b, x_awgn, rxFilter, clip_adc, M, delay_bits);
    [e2, n2] = count_errors(b, x_int,  rxFilter, clip_adc, M, delay_bits);
    [e3, n3] = count_errors(b, x_filt, rxFilter, clip_adc, M, delay_bits + lag_bits);

    errs  = errs  + [e1 e2 e3];
    nbits = nbits + [n1 n2 n3];
end

ber = errs ./ nbits;
ber_theory = berawgn(ebno, 'psk', M, 'nondiff');

%% 4. Spectrum before vs. after the filter (Blackman-Harris window, last repeat)
win = blackmanharris(2048);
[p1, f1] = pwelch(x_int,  win, 1024, 2048, fs, 'centered', 'power');
[p2, f2] = pwelch(x_filt, win, 1024, 2048, fs, 'centered', 'power');

spur_mask = (f1 >= 20e6) & (f1 <= 40e6);
psd_rej_dB = 10*log10(mean(p1(spur_mask)) / mean(p2(spur_mask)));

fprintf('--- 2nd-Harmonic Coexistence Check (Eb/N0 = %g dB, %d repeats) ---\n', ebno, N_rep);
fprintf('Theory BER (AWGN)                    : %.2e\n', ber_theory);
fprintf('Clean BER                            : %.2e  (%d errors / %d bits)\n', ber(1), errs(1), nbits(1));
fprintf('With +%d dB spur (clipped)           : %.2e  (%d errors / %d bits)\n', spur_dB, ber(2), errs(2), nbits(2));
fprintf('Filter before the clip               : %.2e  (%d errors / %d bits)\n', ber(3), errs(3), nbits(3));
fprintf('Filter ideal freqz rejection (>=15M) : %.1f dB (passband dev %.2f dB)\n', stop_att_dB, pass_dev_dB);
fprintf('Observed PSD attenuation (+20..+40M) : %.1f dB (Blackman-Harris pwelch)\n', psd_rej_dB);
fprintf('Alignment lag used                   : %d bits (from group delay %d samples)\n', lag_bits, gd_samples);
if ber(3) > 10 * ber(1)
    fprintf('WARNING: filtered BER is far above clean BER - check the alignment lag.\n');
end

fig = figure('Color', 'w');
plot(f1/1e6, 10*log10(p1+1e-12), 'r-', 'LineWidth', 1.2); hold on;
plot(f2/1e6, 10*log10(p2+1e-12), 'b-', 'LineWidth', 1.5);
grid on; xlabel('Offset from 2.48 GHz (MHz)'); ylabel('Power (dB)');
title(sprintf('Upgrade 2: 2nd-Harmonic Filter (freqz: %.1f dB | PSD: %.1f dB)', stop_att_dB, psd_rej_dB));
legend('Before filter (2nd-harmonic spur)', 'After filter (IF filter before the clip)', 'Location', 'northwest');
saveas(fig, fullfile(base_dir, 'results', 'upgrade2_harmonic_filter.png'));

%% Local function
function [n_err, n_cmp] = count_errors(b, x, rxFilter, clip_adc, M, total_delay_bits)
    reset(rxFilter);
    y = pskdemod(rxFilter(clip_adc(x)), M, pi/4, 'OutputType', 'bit');
    n_cmp = min(numel(b), numel(y)) - total_delay_bits;
    [n_err, ~] = biterr(b(1:n_cmp), y(total_delay_bits+1 : total_delay_bits+n_cmp));
end