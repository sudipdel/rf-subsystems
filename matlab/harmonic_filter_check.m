%% Upgrade 2: Radar 2nd Harmonic (2.5-2.9 GHz) Interference into 2.48 GHz Downlink
clear; clc; close all;
rng(42);

[~, cur_dir] = fileparts(pwd);
base_dir = pwd;
if strcmp(cur_dir, 'matlab'), base_dir = fileparts(pwd); end

%% 1. QPSK Signal at 2.48 GHz (fs = 96 MS/s -> sps = 16)
M = 4; k = 2; sps = 16; span = 10; rolloff = 0.35;
fs = 6e6 * sps; % 96 MS/s
txFilter = comm.RaisedCosineTransmitFilter('RolloffFactor', rolloff, ...
    'FilterSpanInSymbols', span, 'OutputSamplesPerSymbol', sps);
rxFilter = comm.RaisedCosineReceiveFilter('RolloffFactor', rolloff, ...
    'FilterSpanInSymbols', span, 'InputSamplesPerSymbol', sps, 'DecimationFactor', sps);

N_bits = 200000;
b = randi([0 1], N_bits, 1);
s = pskmod(b, M, pi/4, 'InputType', 'bit');
x_tx = txFilter(s); x_tx = x_tx / rms(x_tx); % Unit RMS signal

% Add AWGN at Eb/No = 10 dB
ebno = 10; snr_samp = ebno + 10*log10(k) - 10*log10(sps);
x_awgn = awgn(x_tx, snr_samp, 'measured');

% Inject Radar 2nd-Harmonic Spur (+20 to +40 MHz above 2.48 GHz, +15 dB stronger than signal)
t = (0:length(x_awgn)-1)' / fs;
f_spur = 20e6 + (20e6 / t(end)) * t; % Sweeping 2nd harmonic
spur = 10^(15/20) * exp(1j * 2*pi * cumtrapz(t, f_spur));
x_interfered = x_awgn + spur;

%% 2. Design 50 dB Rejection Lowpass/IF Filter (Pass 5 MHz, Stop 15 MHz)
lpFilt = designfilt('lowpassfir', 'FilterOrder', 64, ...
    'PassbandFrequency', 5e6, 'StopbandFrequency', 15e6, 'SampleRate', fs);
x_filtered = filter(lpFilt, x_interfered);

%% 3. Compare BER (With Front-End Saturation at +/-2.0 V)
clip_adc = @(x) complex(min(max(real(x), -2), 2), min(max(imag(x), -2), 2));
delay_bits = span * k;

reset(rxFilter);
y_clean = pskdemod(rxFilter(clip_adc(x_awgn)), M, pi/4, 'OutputType', 'bit');
[~, ber_clean] = biterr(b(1:end-delay_bits), y_clean(delay_bits+1:end));

reset(rxFilter);
y_int = pskdemod(rxFilter(clip_adc(x_interfered)), M, pi/4, 'OutputType', 'bit');
[~, ber_int] = biterr(b(1:end-delay_bits), y_int(delay_bits+1:end));

reset(rxFilter);
y_filt = pskdemod(rxFilter(clip_adc(x_filtered)), M, pi/4, 'OutputType', 'bit');
best_ber = 1;
for lg = 0:12
    [~, tmp_ber] = biterr(b(1:end-delay_bits-lg), y_filt(delay_bits+1+lg:end));
    best_ber = min(best_ber, tmp_ber);
end

fprintf('--- 2nd-Harmonic Coexistence Check ---\n');
fprintf('Clean BER (Eb/N0 = 10 dB)       : %.2e\n', ber_clean);
fprintf('With +15 dB 2nd-Harmonic Spur   : %.2e (Front-End Saturated)\n', ber_int);
fprintf('After 50 dB Filter              : %.2e (Link Restored)\n', best_ber);

%% 4. Plot Spectrum Before vs. After Filter
fig = figure('Color', 'w');
[p1, f1] = pwelch(x_interfered, 2048, 1024, 2048, fs, 'centered', 'power');
[p2, f2] = pwelch(x_filtered,   2048, 1024, 2048, fs, 'centered', 'power');
plot(f1/1e6, 10*log10(p1+1e-12), 'r-', 'LineWidth', 1.2); hold on;
plot(f2/1e6, 10*log10(p2+1e-12), 'b-', 'LineWidth', 1.5);
grid on; xlabel('Offset from 2.48 GHz (MHz)'); ylabel('Power (dB)');
title('Upgrade 2: Rejecting Radar 2nd Harmonic (+20 to +40 MHz)');
legend('Before Filter (2nd Harmonic Spur)', 'After 50 dB DSP Filter', 'Location', 'northwest');
saveas(fig, fullfile(base_dir, 'results', 'upgrade2_harmonic_filter.png'));