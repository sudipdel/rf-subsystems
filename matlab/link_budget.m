%% Step 1: SAR Drone Downlink Data Rate & Link Budget
% Reproduces the worked example and computes QPSK vs 16-QAM range.
clear; clc;
rng(42); % Fixed seed per Step 0 rules

%% 1. Radar Data Rate Parameters (Worked Example Defaults)
fs_radar_MSps = 2.0;      % Radar ADC sampling rate (MS/s)
bits_per_sample = 12;     % ADC resolution (bits)
duty_cycle = 0.40;        % Fraction of time chirp is active
is_IQ = false;            % Set true if keeping both I and Q channels
overhead_frac = 0.25;     % Framing / FEC / packet overhead (25%)

iq_mult = 1 + double(is_IQ);
raw_rate_Mbps = fs_radar_MSps * bits_per_sample * duty_cycle * iq_mult;
link_rate_Mbps = raw_rate_Mbps * (1 + overhead_frac);

fprintf('--- Data Rate ---\n');
fprintf('Raw data rate : %.2f Mbit/s\n', raw_rate_Mbps);
fprintf('Link data rate: %.2f Mbit/s (with %.0f%% overhead)\n\n', ...
    link_rate_Mbps, overhead_frac * 100);

%% 2. RF & Channel Parameters
params.f_MHz       = 2400;   % Carrier frequency (MHz)
params.P_tx_dBm    = 16.43;  % Match Step 3 PA: OP1dB (21.43) - OBO (5.0)
params.G_tx_dBi    = 3;      % Drone antenna gain (dBi)
params.G_rx_dBi    = 8;      % Ground antenna gain (dBi)
params.NF_dB       = 4.105;  % Match Step 4 Friis cascade NF (dB)
params.margin_dB   = 2;      % Implementation margin (dB)
params.rolloff     = 0.35;   % RRC roll-off factor
params.target_BER  = 1e-5;   % Target bit error rate

%% 3. Evaluate QPSK (M=4) and 16-QAM (M=16)
res_qpsk  = compute_budget(link_rate_Mbps, 'psk', 4,  params);
res_16qam = compute_budget(link_rate_Mbps, 'qam', 16, params);

T = table([res_qpsk.sym_rate_Msym; res_16qam.sym_rate_Msym], ...
    [res_qpsk.bw_MHz; res_16qam.bw_MHz], ...
    [res_qpsk.noise_floor_dBm; res_16qam.noise_floor_dBm], ...
    [res_qpsk.req_EbN0_dB; res_16qam.req_EbN0_dB], ...
    [res_qpsk.req_SNR_dB; res_16qam.req_SNR_dB], ...
    [res_qpsk.sens_with_margin_dBm; res_16qam.sens_with_margin_dBm], ...
    [res_qpsk.max_range_km; res_16qam.max_range_km], ...
    'RowNames', {'QPSK', '16-QAM'}, ...
    'VariableNames', {'SymRate_Msym', 'BW_MHz', 'RxNoise_dBm', ...
    'Req_EbN0_dB', 'Req_SNR_dB', 'Sensitivity_dBm', 'MaxRange_km'});
disp(T);
[~, cur_dir] = fileparts(pwd);
base_dir = pwd;
if strcmp(cur_dir, 'matlab'), base_dir = fileparts(pwd); end
save(fullfile(base_dir, 'data', 'step1_link_budget.mat'), 'T', 'params');
%% Helper Function
function out = compute_budget(Rb_Mbps, mod_type, M, p)
k = log2(M);
out.sym_rate_Msym = Rb_Mbps / k;
out.bw_MHz = out.sym_rate_Msym * (1 + p.rolloff);
B_Hz = out.bw_MHz * 1e6;

% Thermal noise + Noise Figure
N0_dBm = -174 + 10 * log10(B_Hz);
out.noise_floor_dBm = N0_dBm + p.NF_dB;

% Exact theoretical Eb/N0 for target BER
ebno_grid = 0:0.05:20;
if strcmp(mod_type, 'psk')
    ber_curve = berawgn(ebno_grid, 'psk', M, 'nondiff');
else
    ber_curve = berawgn(ebno_grid, 'qam', M);
end
out.req_EbN0_dB = interp1(log10(ber_curve), ebno_grid, log10(p.target_BER));

% SNR = Eb/N0 + 10*log10(Rb / B)
out.req_SNR_dB = out.req_EbN0_dB + 10 * log10(Rb_Mbps / out.bw_MHz);

% Sensitivity (with implementation margin) and Max Free-Space Range
out.sens_no_margin_dBm   = out.noise_floor_dBm + out.req_SNR_dB;
out.sens_with_margin_dBm = out.sens_no_margin_dBm + p.margin_dB;
allowed_loss_dB = p.P_tx_dBm + p.G_tx_dBi + p.G_rx_dBi - out.sens_with_margin_dBm;
out.max_range_km = 10^((allowed_loss_dB - 20*log10(p.f_MHz) - 32.44) / 20);
end