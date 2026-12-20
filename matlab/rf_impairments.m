%% Step 5 (V2): Full Impaired Sensitivity & Range (Synced to rf_system_summary.json)
clear; clc; close all;
rng(42);

[~, cur_dir] = fileparts(pwd);
base_dir = pwd;
if strcmp(cur_dir, 'matlab'), base_dir = fileparts(pwd); end
data_dir  = fullfile(base_dir, 'data');
res_dir   = fullfile(base_dir, 'results');
json_path = fullfile(data_dir, 'rf_system_summary.json');

%% 1. Load Single Source of Truth (Steps 1, 3 & 4)
assert(isfile(json_path), 'Run rf_tx_backoff.m and link_budget.m first.');
summary = jsondecode(fileread(json_path));

P_sat_dBm    = summary.pa.P_sat_dBm;       % 30 dBm (1 W)
G_dB         = summary.pa.G_dB;            % 20 dB
P_tx_dBm     = summary.pa.P_tx_obo_dBm;    % 21.24 dBm (5 dB OBO, No DPD)
P_tx_dpd_dBm = summary.pa.P_tx_dpd_dBm;    % 23.89 dBm (2 dB OBO, With ILA DPD)

f_MHz     = summary.link_budget.f_MHz;
G_tx_dBi  = summary.link_budget.G_tx_dBi;
G_rx_dBi  = summary.link_budget.G_rx_dBi;
NF_dB     = summary.link_budget.NF_dB;     % 4.105 dB Friis cascade
margin_dB = summary.link_budget.margin_dB; % 2.0 dB
link_rate_Mbps = summary.link_budget.link_rate_Mbps;

rolloff = 0.35; span = 10; sps = 4; Z0 = 50;

% Step 3 (V2) 1 W Rapp PA Model
G_lin = 10^(G_dB / 20);
V_sat = sqrt(2 * Z0 * 10^((P_sat_dBm - 30) / 10));
p_rapp = 1.5; am_pm_deg = 20;
pa_model = @(x) (G_lin .* x ./ (1 + (G_lin .* abs(x) ./ V_sat).^(2*p_rapp)).^(1/(2*p_rapp))) ...
                .* exp(1j * deg2rad(am_pm_deg) .* (G_lin .* abs(x) ./ V_sat).^2 ...
                ./ (1 + (G_lin .* abs(x) ./ V_sat).^2));
V_pa_in_rms = sqrt(2 * Z0 * 10^(((P_tx_dBm - G_dB) - 30) / 10));

% Load exact hand-calculated sensitivities from Step 1
s1_file = fullfile(data_dir, 'step1_link_budget.mat');
assert(isfile(s1_file), 'Run link_budget.m first to generate data/step1_link_budget.mat');
s1 = load(s1_file, 'T');
hand_sens_dBm = s1.T.Sensitivity_dBm.';   % [QPSK, 16-QAM] with 2 dB margin

% Receiver Impairments
amp_imb_dB = 0.3;      % 0.3 dB I/Q gain mismatch
ph_imb_deg = 1.5;      % 1.5 deg I/Q phase mismatch
gI = 10^(amp_imb_dB / 40); gQ = 10^(-amp_imb_dB / 40); th = deg2rad(ph_imb_deg);
iq_imbal = @(x) complex(gI * real(x), gQ * (imag(x)*cos(th) + real(x)*sin(th)));

%% 2. Run Sensitivity Sweep for QPSK and 16-QAM
mods = {'QPSK', '16-QAM'};
M_list = [4, 16];
Prx_sweeps = {-91:1:-85, -87:1:-81};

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
    sim_sens_raw    = interp1(log10(bu), pu, log10(1e-5), 'linear', 'extrap');
    sim_sens_margin = sim_sens_raw + margin_dB;

    loss_obo = P_tx_dBm     + G_tx_dBi + G_rx_dBi - sim_sens_margin;
    loss_dpd = P_tx_dpd_dBm + G_tx_dBi + G_rx_dBi - sim_sens_margin;
    range_obo_km = 10^((loss_obo - 20*log10(f_MHz) - 32.44) / 20);
    range_dpd_km = 10^((loss_dpd - 20*log10(f_MHz) - 32.44) / 20);

    results(m).Mod            = mods{m};
    results(m).BW_MHz         = bw_Hz / 1e6;
    results(m).P_tx_OBO_dBm   = P_tx_dBm;
    results(m).HandSens_dBm   = hand_sens_dBm(m);
    results(m).SimSens_dBm    = sim_sens_margin;
    results(m).Diff_dB        = abs(sim_sens_margin - hand_sens_dBm(m));
    results(m).MaxRange_OBO_km = range_obo_km;
    results(m).MaxRange_DPD_km = range_dpd_km;

    semilogy(Prx_vec, max(ber_vec, 1e-7), 'o-', 'LineWidth', 1.6); hold on;
end

yline(1e-5, 'k--', 'Target BER = 10^{-5}');
grid on; xlabel('Received Power P_{rx} (dBm)'); ylabel('Bit Error Rate (BER)');
title(sprintf('Step 5 (V2): Impaired Sensitivity (P_{tx} = %.2f dBm OBO, NF = %.3f dB)', P_tx_dBm, NF_dB));
legend('QPSK', '16-QAM', 'Location', 'southwest');
ylim([1e-6 1e-1]);
saveas(fig, fullfile(res_dir, 'step5_sensitivity_comparison.png'));

T_partA = struct2table(results);
disp('=== Part A (V2) Final Comparison (with 2 dB margin) ===');
disp(T_partA);

if all(T_partA.Diff_dB <= 1.5)
    fprintf('PASS: Both QPSK and 16-QAM simulated sensitivities are within 1.5 dB of hand calculations.\n');
    fprintf('Phase 1 is COMPLETE!\n');
end

save(fullfile(data_dir, 'step5_partA_summary.mat'), 'T_partA');

%% 3. Update Single-Source-of-Truth JSON
summary.impairments = struct( ...
    'qpsk_sim_sens_dBm',    round(results(1).SimSens_dBm, 3), ...
    'qpsk_diff_dB',         round(results(1).Diff_dB, 3), ...
    'qpsk_range_obo_km',    round(results(1).MaxRange_OBO_km, 3), ...
    'qpsk_range_dpd_km',    round(results(1).MaxRange_DPD_km, 3), ...
    'qam16_sim_sens_dBm',   round(results(2).SimSens_dBm, 3), ...
    'qam16_diff_dB',        round(results(2).Diff_dB, 3), ...
    'qam16_range_obo_km',   round(results(2).MaxRange_OBO_km, 3), ...
    'qam16_range_dpd_km',   round(results(2).MaxRange_DPD_km, 3));

fid = fopen(json_path, 'w');
fwrite(fid, jsonencode(summary, 'PrettyPrint', true));
fclose(fid);
fprintf('Updated data/rf_system_summary.json\n');

%% 4. 16-QAM Impairment Ablation Breakdown (Common Random Numbers, Clean Single-Bar Chart)
fprintf('\n--- 16-QAM Impairment Ablation (Target BER = 1e-4, High Error Count) ---\n');
M = 16; k = log2(M);
sym_rate_Hz = (link_rate_Mbps * 1e6) / k;
bw_Hz = sym_rate_Hz * (1 + rolloff);
fs_BB = sym_rate_Hz * sps;
N_rx_dBm = -174 + 10*log10(bw_Hz) + NF_dB;

txF = comm.RaisedCosineTransmitFilter('RolloffFactor', rolloff, ...
    'FilterSpanInSymbols', span, 'OutputSamplesPerSymbol', sps);
rxF = comm.RaisedCosineReceiveFilter('RolloffFactor', rolloff, ...
    'FilterSpanInSymbols', span, 'InputSamplesPerSymbol', sps, 'DecimationFactor', sps);
pn  = comm.PhaseNoise('Level', [-90 -110], ...
    'FrequencyOffset', [1e4 1e5], 'SampleRate', fs_BB);

reset(txF);
bp = randi([0 1], 4000*k, 1);
sp = qammod(bp, M, 'InputType', 'bit', 'UnitAveragePower', true);
xp = txF(sp) * sqrt(sps);
xpa = pa_model(xp * V_pa_in_rms);
pa_rot16 = exp(-1j * angle(mean(xpa .* conj(xp))));
pa_rms16 = rms(xpa);

stages = {'Ideal AWGN', '+ PA (5 dB OBO)', '+ LO Phase Noise', '+ I/Q Imbal', '+ 12-bit ADC'};
use_pa  = [false, true,  true,  true,  true];
use_pn  = [false, false, true,  true,  true];
use_iq  = [false, false, false, true,  true];
use_adc = [false, false, false, false, true];

Prx_abl  = -88.0:0.5:-85.5;
sens_raw = zeros(length(stages), 1);

% Fixed large frame (1.2M bits -> ~120+ errors at 1e-4, zero Monte Carlo flip)
rng(123);
b_fix = randi([0 1], 1.2e6, 1);
s_fix = qammod(b_fix, M, 'InputType', 'bit', 'UnitAveragePower', true);
reset(txF);
x_lin   = txF(s_fix) * sqrt(sps);
x_lin_u = x_lin / rms(x_lin);
x_pa_u  = pa_model(x_lin * V_pa_in_rms) * pa_rot16 / pa_rms16;
n_unit  = (randn(size(x_lin)) + 1j*randn(size(x_lin))) / sqrt(2);

for s_i = 1:length(stages)
    ber_s = zeros(size(Prx_abl));
    tx_base = x_lin_u;
    if use_pa(s_i), tx_base = x_pa_u; end

    for p_i = 1:length(Prx_abl)
        snr_bw = Prx_abl(p_i) - N_rx_dBm;
        snr_samp = snr_bw + 10*log10((1 + rolloff) / sps);
        x_ch = tx_base + n_unit * 10^(-snr_samp / 20);

        if use_pn(s_i), rng(999); reset(pn); x_ch = pn(x_ch); end
        if use_iq(s_i), x_ch = iq_imbal(x_ch); end
        if use_adc(s_i)
            fs_clip = 4.0; lsb = (2*fs_clip) / (2^12);
            x_ch = complex(min(max(round(real(x_ch)/lsb)*lsb, -fs_clip), fs_clip-lsb), ...
                           min(max(round(imag(x_ch)/lsb)*lsb, -fs_clip), fs_clip-lsb));
        end

        reset(rxF);
        y = rxF(x_ch);
        y = y / rms(y(span+1:end));
        rb = qamdemod(y, M, 'OutputType', 'bit', 'UnitAveragePower', true);
        errCalc = comm.ErrorRate('ReceiveDelay', span * k);
        es = errCalc(b_fix, rb);
        ber_s(p_i) = es(1);
    end

    valid = ber_s > 0;
    [bu, iu] = unique(ber_s(valid), 'stable');
    pu = Prx_abl(valid); pu = pu(iu);
    sens_raw(s_i) = interp1(log10(bu), pu, log10(1e-4), 'linear', 'extrap');
end

cum_loss_dB = sens_raw - sens_raw(1);
inc_loss_dB = [0; diff(sens_raw)];

T_abl = table(stages(:), sens_raw, cum_loss_dB, inc_loss_dB, ...
    'VariableNames', {'Stage', 'RawSens_1e4_dBm', 'CumLoss_dB', 'DeltaLoss_dB'});
disp(T_abl);

% Clean single-series bar chart (zero overlapping labels)
fig_abl = figure('Color', 'w', 'Position', [140 140 760 400]);
b_h = bar(1:length(stages), cum_loss_dB, 0.58, 'FaceColor', [0.00 0.45 0.74]);
set(gca, 'XTick', 1:length(stages), 'XTickLabel', stages, 'FontSize', 10);
ylabel('Cumulative Sensitivity Loss (dB)');
ylim([min(0, min(cum_loss_dB) - 0.05), max(cum_loss_dB) + 0.14]);
title('Step 5 (V2): 16-QAM Impairment Ablation (BER = 10^{-4}, 1.2M bits)');
grid on;
for i = 2:length(stages)
    text(i, cum_loss_dB(i) + 0.015, sprintf('%.2f dB\n(+%.2f)', cum_loss_dB(i), inc_loss_dB(i)), ...
        'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontSize', 9, 'FontWeight', 'bold');
end
saveas(fig_abl, fullfile(res_dir, 'step5_16qam_ablation.png'));

summary.impairments.ablation_16qam = struct( ...
    'target_BER', 1e-4, ...
    'stages',      {stages}, ...
    'cum_loss_dB', round(cum_loss_dB.', 3), ...
    'inc_loss_dB', round(inc_loss_dB.', 3));
fid = fopen(json_path, 'w');
fwrite(fid, jsonencode(summary, 'PrettyPrint', true));
fclose(fid);
fprintf('Saved results/step5_16qam_ablation.png and updated rf_system_summary.json\n');