%% Step 4: Receiver Chain Cascade Noise Figure (Friis vs Sim) & ADC SNR Test
clear; clc; close all;
rng(42);

% Safe output path regardless of whether pwd is rf-subsystems or rf-subsystems/matlab
[~, cur_dir] = fileparts(pwd);
base_dir = pwd;
if strcmp(cur_dir, 'matlab'), base_dir = fileparts(pwd); end

%% 1. Receiver Chain Parameters (LNA -> Mixer -> IF Filter -> IF Amp)
stages = {'LNA', 'Mixer', 'IF Filter', 'IF Amp'};
Gain_dB = [15.0,  -6.0,   -2.0,   20.0];   % Stage gains (dB)
NF_dB   = [ 2.5,   7.0,    2.0,    6.0];   % Stage noise figures (dB)

g_lin = 10.^(Gain_dB / 10);   % Power gains
F_lin = 10.^(NF_dB / 10);     % Noise factors

% Hand Friis Calculation
F_friis = F_lin(1) + ...
          (F_lin(2) - 1) / g_lin(1) + ...
          (F_lin(3) - 1) / (g_lin(1)*g_lin(2)) + ...
          (F_lin(4) - 1) / (g_lin(1)*g_lin(2)*g_lin(3));
NF_friis_dB = 10 * log10(F_friis);
Total_Gain_dB = sum(Gain_dB);


%% 2. Time-Domain Cascade Noise Simulation
N_samp = 1e6;
P_in_sig = 1.0;
SNR_in_dB = 20.0;
N_in = P_in_sig / 10^(SNR_in_dB / 10);

sig = sqrt(P_in_sig) * ...
    exp(1j * 2*pi * 0.123 * (0:N_samp-1)');

noise_in = sqrt(N_in / 2) * ...
    (randn(N_samp, 1) + 1j * randn(N_samp, 1));

y_sig = sig;
y_tot = sig + noise_in;

for s = 1:length(stages)

    v_gain = sqrt(g_lin(s));

    % Stage-added noise power referred to the
    % original input noise reference.
    P_added_out = g_lin(s) * ...
        (F_lin(s) - 1) * N_in;

    stage_noise = sqrt(P_added_out / 2) * ...
        (randn(N_samp, 1) + 1j * randn(N_samp, 1));

    y_sig = v_gain * y_sig;
    y_tot = v_gain * y_tot + stage_noise;

end

y_noise_only = y_tot - y_sig;

SNR_out_dB = 10 * log10( ...
    mean(abs(y_sig).^2) / mean(abs(y_noise_only).^2));

NF_sim_dB = SNR_in_dB - SNR_out_dB;

NF_err_dB = abs(NF_sim_dB - NF_friis_dB);

%% 3. Standalone ADC Test (8, 10, 12 bits) with Full-Scale Coherent Sine
N_fft = 4096;
fs_adc = 24e6;                   % 24 MS/s
fin = (127 / N_fft) * fs_adc;    % Coherent frequency (no spectral leakage)
t = (0:N_fft-1)' / fs_adc;
x_in = sin(2*pi * fin * t);      % Full-scale +-1 V sine wave

bits_list = [8, 10, 12];
snr_meas  = zeros(size(bits_list));
snr_ideal = 6.02 * bits_list + 1.76;

fig = figure('Color', 'w', 'Position', [100 100 1000 420]);
for idx = 1:length(bits_list)
    B = bits_list(idx);
    lsb = 2 / (2^B);
    x_q = min(max(round(x_in / lsb) * lsb, -1), 1 - lsb);

    err_q = x_q - x_in;
    snr_meas(idx) = 10 * log10(mean(x_in.^2) / mean(err_q.^2));

    % Plot FFT Spectrum
    X_mag = abs(fft(x_q)) / (N_fft / 2);
    X_dBFS = 20 * log10(X_mag(1:N_fft/2) + 1e-12);
    f_MHz = (0:N_fft/2-1) * (fs_adc / N_fft) / 1e6;

    subplot(1, 3, idx);
    plot(f_MHz, X_dBFS, 'b-'); grid on;
    ylim([-110 5]); xlim([0 fs_adc/2e6]);
    xlabel('Frequency (MHz)'); ylabel('Magnitude (dBFS)');
    title(sprintf('%d-bit ADC\nSNR = %.2f dB (Ideal %.2f)', B, snr_meas(idx), snr_ideal(idx)));
end
saveas(fig, fullfile(base_dir, 'results', 'step4_rx_adc.png'));

T_adc = table(bits_list(:), snr_meas(:), snr_ideal(:), abs(snr_meas(:) - snr_ideal(:)), ...
    'VariableNames', {'Bits', 'Measured_SNR_dB', 'Ideal_SNR_dB', 'Diff_dB'});
disp(T_adc);

if all(T_adc.Diff_dB <= 1.0)
    fprintf('PASS (ADC): All ADC sizes are within 1.0 dB of 6.02*N + 1.76 dB.\n');
end

save(fullfile(base_dir, 'data', 'step4_rx_adc.mat'), 'NF_friis_dB', 'NF_sim_dB', 'T_adc', ...
    'Gain_dB', 'NF_dB', 'Total_Gain_dB');

% Persist the telemetry receiver cascade so link_budget.m consumes the measured
% Step 4 Friis value rather than silently falling back to a manually copied NF.
data_dir = fullfile(base_dir, 'data');
json_path = fullfile(data_dir, 'rf_system_summary.json');
assert(isfile(json_path), 'Run rf_tx_backoff.m before rf_rx_adc.m.');
summary = jsondecode(fileread(json_path));
summary.rx = struct( ...
    'NF_friis_dB', NF_friis_dB, ...
    'NF_sim_dB', NF_sim_dB, ...
    'NF_difference_dB', NF_err_dB, ...
    'total_gain_dB', Total_Gain_dB, ...
    'stage_names', {stages}, ...
    'stage_gain_dB', Gain_dB, ...
    'stage_nf_dB', NF_dB, ...
    'adc_snr_table', table2struct(T_adc));
fid = fopen(json_path, 'w');
assert(fid > 0, 'Cannot update rf_system_summary.json with receiver results.');
fwrite(fid, jsonencode(summary, 'PrettyPrint', true));
fclose(fid);
fprintf('Updated data/rf_system_summary.json (summary.rx).\n');