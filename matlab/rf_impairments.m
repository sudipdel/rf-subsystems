%% Step 5: Impairments (Phase Noise + I/Q Imbalance), Sensitivity & 16-QAM Comparison
clear; clc; close all;
rng(42);

[~, cur_dir] = fileparts(pwd);
base_dir = pwd;
if strcmp(cur_dir, 'matlab'), base_dir = fileparts(pwd); end

%% 1. Link & Hardware Parameters (from Steps 1, 3, and 4)
link_rate_Mbps = 12.0;
rolloff = 0.35; span = 10; sps = 4;
f_MHz = 2400; G_tx_dBi = 3; G_rx_dBi = 8;
NF_dB = 4.105;         % From Step 4 Friis cascade
margin_dB = 2.0;       % Step 1 implementation margin
Z0 = 50;

% Step 3 PA Model (operated at 5 dB OBO below P1dB_out = 21.43 dBm)
G_dB = 20; G_lin = 10^(G_dB/20);
P_sat_dBm = 25; V_sat = sqrt(2 * Z0 * 10^((P_sat_dBm - 30)/10));
p_rapp = 1.5; am_pm_deg = 20;
pa_model = @(x) (G_lin .* x ./ (1 + (G_lin .* abs(x) ./ V_sat).^(2*p_rapp)).^(1/(2*p_rapp))) ...
                .* exp(1j * deg2rad(am_pm_deg) .* (G_lin .* abs(x) ./ V_sat).^2 ./ (1 + (G_lin .* abs(x) ./ V_sat).^2));
P1dB_out_dBm = 21.43;
OBO_dB = 5.0;
P_tx_dBm = P1dB_out_dBm - OBO_dB;   % 16.43 dBm (matches Step 1 & Step 3)
V_pa_in_rms = sqrt(2 * Z0 * 10^(((P_tx_dBm - G_dB) - 30)/10));

% Load exact hand-calculated sensitivities from Step 1
s1_file = fullfile(base_dir, 'data', 'step1_link_budget.mat');
assert(isfile(s1_file), 'Run link_budget.m first to generate data/step1_link_budget.mat');
s1 = load(s1_file, 'T');
hand_sens_dBm = s1.T.Sensitivity_dBm.';   % [QPSK, 16-QAM] with 2 dB margin

% Receiver Impairments
amp_imb_dB = 0.3;      % 0.3 dB I/Q gain mismatch
ph_imb_deg = 1.5;      % 1.5 deg I/Q phase mismatch
gI = 10^(amp_imb_dB/40); gQ = 10^(-amp_imb_dB/40); th = deg2rad(ph_imb_deg);
iq_imbal = @(x) complex(gI * real(x), gQ * (imag(x)*cos(th) + real(x)*sin(th)));

%% 2. Run Sensitivity Sweep for QPSK and 16-QAM
mods = {'QPSK', '16-QAM'};
M_list = [4, 16];
Prx_sweeps = {-91:1:-85, -87:1:-81}; % dBm sweeps around expected sensitivity

results = struct();
fig = figure('Color', 'w');

for m = 1:2
    M = M_list(m); k = log2(M);
    sym_rate_Hz = (link_rate_Mbps * 1e6) / k;
    bw_Hz = sym_rate_Hz * (1 + rolloff);
    fs_BB = sym_rate_Hz * sps;

    txFilter = comm.RaisedCosineTransmitFilter('RolloffFactor', rolloff, ...
        'FilterSpanInSymbols', span, 'OutputSamplesPerSymbol', sps);
    rxFilter = comm.RaisedCosineReceiveFilter('RolloffFactor', rolloff, ...
        'FilterSpanInSymbols', span, 'InputSamplesPerSymbol', sps, 'DecimationFactor', sps);
    phaseNoise = comm.PhaseNoise('Level', [-90 -110], ...
        'FrequencyOffset', [1e4 1e5], 'SampleRate', fs_BB);

    % Pilot to calibrate average PA phase shift
    reset(txFilter);
    b_p = randi([0 1], 4000*k, 1);
    if M == 4, s_p = pskmod(b_p, M, pi/4, 'InputType', 'bit');
    else,      s_p = qammod(b_p, M, 'InputType', 'bit', 'UnitAveragePower', true); end
    x_p = txFilter(s_p) * sqrt(sps);
    x_pa_p = pa_model(x_p * V_pa_in_rms);
    pa_rot = exp(-1j * angle(mean(x_pa_p .* conj(x_p))));
    pa_rms = rms(x_pa_p);

    % Noise floor at receiver input (dBm)
    N_rx_dBm = -174 + 10*log10(bw_Hz) + NF_dB;

    Prx_vec = Prx_sweeps{m};
    ber_vec = zeros(size(Prx_vec));
    fprintf('--- Sweeping %s (P_tx = %.2f dBm, BW = %.2f MHz, Rx Noise = %.2f dBm) ---\n', ...
        mods{m}, P_tx_dBm, bw_Hz/1e6, N_rx_dBm);

    for p_idx = 1:length(Prx_vec)
        Prx_dBm = Prx_vec(p_idx);
        snr_bw_dB = Prx_dBm - N_rx_dBm;
        snr_samp_dB = snr_bw_dB + 10*log10((1 + rolloff) / sps);

        reset(txFilter); reset(rxFilter); reset(phaseNoise);
        errCalc = comm.ErrorRate('ReceiveDelay', span * k);
        errStats = [0; 0; 0];

        while errStats(2) < 50 && errStats(3) < 8e6
            b = randi([0 1], 8e4, 1);
            if M == 4, s = pskmod(b, M, pi/4, 'InputType', 'bit');
            else,      s = qammod(b, M, 'InputType', 'bit', 'UnitAveragePower', true); end

            x_tx = pa_model(txFilter(s) * sqrt(sps) * V_pa_in_rms) * pa_rot / pa_rms;
            noise_pwr = 1 / 10^(snr_samp_dB / 10);
            x_ch = x_tx + sqrt(noise_pwr / 2) * (randn(size(x_tx)) + 1j*randn(size(x_tx)));

            % Apply LO Phase Noise + I/Q Imbalance + 12-bit ADC
            x_imp = iq_imbal(phaseNoise(x_ch));
            fs_clip = 4.0; lsb = (2*fs_clip) / (2^12);
            x_adc = complex(min(max(round(real(x_imp)/lsb)*lsb, -fs_clip), fs_clip-lsb), ...
                            min(max(round(imag(x_imp)/lsb)*lsb, -fs_clip), fs_clip-lsb));

            y_sym = rxFilter(x_adc);
            y_sym = y_sym / rms(y_sym(span+1:end));
            if M == 4, rx_b = pskdemod(y_sym, M, pi/4, 'OutputType', 'bit');
            else,      rx_b = qamdemod(y_sym, M, 'OutputType', 'bit', 'UnitAveragePower', true); end
            errStats = errCalc(b, rx_b);
        end
        ber_vec(p_idx) = errStats(1);
        fprintf('  Prx = %5.1f dBm | BER = %.2e (%d errors)\n', Prx_dBm, ber_vec(p_idx), errStats(2));
    end

    valid = ber_vec > 0;
    [bu, iu] = unique(ber_vec(valid), 'stable');
    pu = Prx_vec(valid); pu = pu(iu);
    sim_sens_raw = interp1(log10(bu), pu, log10(1e-5), 'linear', 'extrap');
    sim_sens_margin = sim_sens_raw + margin_dB;

    allowed_loss = P_tx_dBm + G_tx_dBi + G_rx_dBi - sim_sens_margin;
    max_range_km = 10^((allowed_loss - 20*log10(f_MHz) - 32.44) / 20);

    results(m).Mod = mods{m};
    results(m).DataRate_Mbps = link_rate_Mbps;
    results(m).BW_MHz = bw_Hz / 1e6;
    results(m).P_tx_dBm = P_tx_dBm;
    results(m).HandSens_dBm = hand_sens_dBm(m);
    results(m).SimSens_dBm = sim_sens_margin;
    results(m).Diff_dB = abs(sim_sens_margin - hand_sens_dBm(m));
    results(m).MaxRange_km = max_range_km;

    semilogy(Prx_vec, max(ber_vec, 1e-7), 'o-', 'LineWidth', 1.6); hold on;
end

yline(1e-5, 'k--', 'Target BER = 10^{-5}');
grid on; xlabel('Received Power P_{rx} (dBm)'); ylabel('Bit Error Rate (BER)');
title(sprintf('Step 5: Full Impaired Receiver Sensitivity (P_{tx} = %.2f dBm, NF = %.3f dB)', P_tx_dBm, NF_dB));
legend('QPSK', '16-QAM', 'Location', 'southwest');
ylim([1e-6 1e-1]);
saveas(fig, fullfile(base_dir, 'results', 'step5_sensitivity_comparison.png'));

T_partA = struct2table(results);
disp('=== Part A Final Comparison (with 2 dB margin) ===');
disp(T_partA);

if all(T_partA.Diff_dB <= 1.5)
    fprintf('PASS: Both QPSK and 16-QAM simulated sensitivities are within 1.5 dB of hand calculations.\n');
    fprintf('Part A is COMPLETE!\n');
end
save(fullfile(base_dir, 'data', 'step5_partA_summary.mat'), 'T_partA');