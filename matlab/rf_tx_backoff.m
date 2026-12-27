%% Step 3 (V2): 1 W-class telemetry PA behavioural model, PAE/DC/Heat, ACPR and ILA DPD
clear; clc; close all;
rng(42);

[~, cur_dir] = fileparts(pwd);
base_dir = pwd;
if strcmp(cur_dir, 'matlab'), base_dir = fileparts(pwd); end
data_dir = fullfile(base_dir, 'data');
res_dir  = fullfile(base_dir, 'results');
profile = jsondecode(fileread(fullfile(data_dir, 'rf_operating_profile.json')));
telemetry_fc_GHz = profile.telemetry.carrier_Hz / 1e9;
Rb_Mbps = (profile.telemetry.adc_sample_rate_Sps/1e6) * profile.telemetry.adc_bits * ...
    profile.telemetry.payload_activity_fraction * (1 + profile.telemetry.framing_overhead_fraction);
if ~isfolder(data_dir), mkdir(data_dir); end
if ~isfolder(res_dir),  mkdir(res_dir);  end

%% 1. Profiled telemetry PA parameters (frequency-independent behavioural envelope model)
Z0        = 50;
G_dB      = 20;                     % Small-signal gain (dB)
G_lin     = 10^(G_dB / 20);         % Linear voltage gain (10 V/V)
P_sat_dBm = 30;                     % Saturated output power (1 W)
P_sat_W   = 10^((P_sat_dBm - 30) / 10);
V_sat     = sqrt(2 * Z0 * P_sat_W); % Peak saturation voltage (10.0 V)
p_rapp    = 1.5;                    % Rapp smoothness factor
am_pm_deg = 20;                     % AM-PM shift near saturation (deg)
PAE_max   = 0.40;                   % Textbook Class-AB peak PAE (40%)

% Behavioral Rapp AM-AM + AM-PM model
pa_model = @(x) (G_lin .* x ./ (1 + (G_lin .* abs(x) ./ V_sat).^(2*p_rapp)).^(1/(2*p_rapp))) ...
                .* exp(1j * deg2rad(am_pm_deg) .* (G_lin .* abs(x) ./ V_sat).^2 ...
                ./ (1 + (G_lin .* abs(x) ./ V_sat).^2));

% Analytical Class-AB DC power model (quiescent floor = 25% of peak DC)
pdc_model = @(p_out_W) (P_sat_W / PAE_max) .* (0.25 + 0.75 * sqrt(min(max(p_out_W / P_sat_W, 0), 1.0)));

%% 2. CW Input Power Sweep -> P1dB & PAE Curve
Pin_dBm = -15:0.25:20;
Pin_W   = 10.^((Pin_dBm - 30) / 10);
Vin_pk  = sqrt(2 * Z0 * Pin_W);

Vout_pk      = abs(pa_model(Vin_pk));
Pout_W       = (Vout_pk.^2) / (2 * Z0);
Pout_dBm     = 10 * log10(Pout_W) + 30;
Pout_lin_dBm = Pin_dBm + G_dB;
gain_comp_dB = Pout_lin_dBm - Pout_dBm;

Pdc_W   = pdc_model(Pout_W);
PAE_pct = 100 * max((Pout_W - Pin_W) ./ Pdc_W, 0);

idx_p1db     = find(gain_comp_dB >= 1.0, 1, 'first');
P1dB_in_dBm  = interp1(gain_comp_dB(idx_p1db-1:idx_p1db), Pin_dBm(idx_p1db-1:idx_p1db), 1.0);
P1dB_out_dBm = P1dB_in_dBm + G_dB - 1.0;

fprintf('--- V2 Telemetry PA Characterization (nominal %.3f GHz, 1 W saturation class) ---\n', telemetry_fc_GHz);
fprintf('Small-signal Gain : %.1f dB | Psat = %.1f dBm (%.2f W)\n', G_dB, P_sat_dBm, P_sat_W);
fprintf('Input P1dB        : %.2f dBm\n', P1dB_in_dBm);
fprintf('Output P1dB       : %.2f dBm (Peak PAE ~ %.1f%%)\n\n', P1dB_out_dBm, max(PAE_pct));

%% 3. Profile-derived modulated telemetry QPSK signal
M = 4; k = log2(M);
rolloff = profile.telemetry.rrc_rolloff;
span = profile.telemetry.rrc_span_symbols;
sps = profile.telemetry.baseband_samples_per_symbol;
Rs = (Rb_Mbps*1e6)/k; Fs = Rs*sps;
fprintf('Telemetry data profile: %.3f Mbps, %.3f Msym/s, %d samples/symbol (%.1f MS/s).\n', ...
    Rb_Mbps,Rs/1e6,sps,Fs/1e6);
txFilter = comm.RaisedCosineTransmitFilter('RolloffFactor', rolloff, ...
    'FilterSpanInSymbols', span, 'OutputSamplesPerSymbol', sps);
rxFilter = comm.RaisedCosineReceiveFilter('RolloffFactor', rolloff, ...
    'FilterSpanInSymbols', span, 'InputSamplesPerSymbol', sps, 'DecimationFactor', sps);

num_syms = 40000;
% Training frame for ILA DPD
txBits_tr = randi([0 1], num_syms * k, 1);
txSym_tr  = pskmod(txBits_tr, M, pi/4, 'InputType', 'bit');
txBB_tr   = txFilter(txSym_tr);
txBB_tr_u = txBB_tr / rms(txBB_tr);

% Independent test frame (zero train/test leakage)
reset(txFilter);
txBits_te = randi([0 1], num_syms * k, 1);
txSym_te  = pskmod(txBits_te, M, pi/4, 'InputType', 'bit');
txBB_te   = txFilter(txSym_te);
txBB_te_u = txBB_te / rms(txBB_te);

%% 4. Sweep OBO (relative to OP1dB): No DPD vs. ILA Memory-Polynomial DPD
obo_vec        = -1:1:10;
n_obo          = length(obo_vec);
evm_nodpd      = zeros(n_obo, 1);
evm_dpd        = zeros(n_obo, 1);
acpr_nodpd     = zeros(n_obo, 1);
acpr_dpd       = zeros(n_obo, 1);
pout_nodpd     = zeros(n_obo, 1);
pout_dpd       = zeros(n_obo, 1);
pae_nodpd      = zeros(n_obo, 1);
pae_dpd        = zeros(n_obo, 1);
pdc_nodpd_W    = zeros(n_obo, 1);
pdc_dpd_W      = zeros(n_obo, 1);
pdiss_nodpd_W  = zeros(n_obo, 1);
pdiss_dpd_W    = zeros(n_obo, 1);
heat_nodpd_pct = zeros(n_obo, 1);
heat_dpd_pct   = zeros(n_obo, 1);

evmCalc = comm.EVM('ReferenceSignalSource', 'Estimated from reference constellation', ...
                   'ReferenceConstellation', pskmod(0:3, M, pi/4));

% Odd-order memory polynomial orders K = [1, 3, 5, 7], memory depth M_mem = 1
K_ord = [1, 3, 5, 7];
M_mem = 1;
lambda_reg = 1e-4;

obo_dpd_ref = 2;
obo_nom_ref = 5;
spec_in = []; spec_nodpd = []; spec_dpd = []; f_spec = [];

for i = 1:n_obo
    obo = obo_vec(i);
    target_Pin_dBm = (P1dB_out_dBm - obo) - G_dB;
    V_env_rms = sqrt(2 * Z0 * 10^((target_Pin_dBm - 30) / 10));

    % --- A) No DPD (Independent Test Frame) ---
    x_te = txBB_te_u * V_env_rms;
    y_no = pa_model(x_te);

    pin_w_no          = mean(abs(x_te).^2) / (2 * Z0);
    pout_w_no         = mean(abs(y_no).^2) / (2 * Z0);
    pout_nodpd(i)     = 10*log10(pout_w_no) + 30;
    pdc_nodpd_W(i)    = pdc_model(pout_w_no);
    pdiss_nodpd_W(i)  = pdc_nodpd_W(i) - (pout_w_no - pin_w_no);
    pae_nodpd(i)      = 100 * max((pout_w_no - pin_w_no) / pdc_nodpd_W(i), 0);
    heat_nodpd_pct(i) = 100 * pdiss_nodpd_W(i) / pdc_nodpd_W(i);

    reset(rxFilter);
    rx_no = rxFilter(y_no);
    rx_v  = rx_no(span+1:end);
    tx_r  = txSym_te(1:length(rx_v));
    evm_nodpd(i)  = evmCalc(rx_v * ((rx_v' * tx_r) / (rx_v' * rx_v)));
    acpr_nodpd(i) = measure_acpr(y_no, Fs, 8.1e6, 9.5e6);

    % --- B) Train ILA DPD on Training Frame ---
    x_tr = txBB_tr_u * V_env_rms;
    y_tr = pa_model(x_tr);
    y_tr_norm = y_tr / rms(y_tr);
    A_tr = build_mp_matrix(y_tr_norm, K_ord, M_mem);
    w_dpd = (A_tr' * A_tr + lambda_reg * eye(size(A_tr, 2))) \ (A_tr' * (x_tr / V_env_rms));

    % --- C) Apply DPD on Independent Test Frame ---
    A_te = build_mp_matrix(txBB_te_u, K_ord, M_mem);
    u_dpd = A_te * w_dpd;
    u_dpd = u_dpd * (rms(txBB_te_u) / rms(u_dpd)) * V_env_rms;
    y_dpd = pa_model(u_dpd);

    pin_w_dp        = mean(abs(u_dpd).^2) / (2 * Z0);
    pout_w_dp       = mean(abs(y_dpd).^2) / (2 * Z0);
    pout_dpd(i)     = 10*log10(pout_w_dp) + 30;
    pdc_dpd_W(i)    = pdc_model(pout_w_dp);
    pdiss_dpd_W(i)  = pdc_dpd_W(i) - (pout_w_dp - pin_w_dp);
    pae_dpd(i)      = 100 * max((pout_w_dp - pin_w_dp) / pdc_dpd_W(i), 0);
    heat_dpd_pct(i) = 100 * pdiss_dpd_W(i) / pdc_dpd_W(i);

    reset(rxFilter);
    rx_dp = rxFilter(y_dpd);
    rx_vd = rx_dp(span+1:end);
    tx_rd = txSym_te(1:length(rx_vd));
    evm_dpd(i)  = evmCalc(rx_vd * ((rx_vd' * tx_rd) / (rx_vd' * rx_vd)));
    acpr_dpd(i) = measure_acpr(y_dpd, Fs, 8.1e6, 9.5e6);

    if obo == obo_dpd_ref
        [spec_in, f_spec] = pwelch(G_lin * x_te, blackmanharris(1024), 512, 2048, Fs, 'centered', 'power');
        spec_nodpd        = pwelch(y_no, blackmanharris(1024), 512, 2048, Fs, 'centered', 'power');
        spec_dpd          = pwelch(y_dpd, blackmanharris(1024), 512, 2048, Fs, 'centered', 'power');
    end
end

T_evm = table(obo_vec(:), pout_nodpd, evm_nodpd, evm_dpd, acpr_nodpd, acpr_dpd, ...
    pae_nodpd, pdc_nodpd_W, pdiss_nodpd_W, heat_nodpd_pct, ...
    'VariableNames', {'OBO_dB', 'Actual_Pout_dBm', 'EVM_NoDPD_pct', 'EVM_DPD_pct', ...
                      'ACPR_NoDPD_dBc', 'ACPR_DPD_dBc', 'PAE_pct', 'Pdc_W', ...
                      'Pdiss_W', 'Heat_pct'});
disp(T_evm);

idx_nom = find(obo_vec == obo_nom_ref, 1);
idx_dpd = find(obo_vec == obo_dpd_ref, 1);
P_tx_obo_dBm = pout_nodpd(idx_nom);
P_tx_dpd_dBm = pout_dpd(idx_dpd);
dpd_gain_dB  = P_tx_dpd_dBm - P_tx_obo_dBm;
range_mult   = 10^(dpd_gain_dB / 20);

fprintf('--- Novelty 1: Pure %d dB OBO vs. DPD at %d dB OBO ---\n', obo_nom_ref, obo_dpd_ref);
fprintf('No DPD (%d dB OBO) : P_tx = %.2f dBm | EVM = %.2f%% | ACPR = %.1f dBc | PAE = %.1f%% | Pdc = %.2f W\n', ...
    obo_nom_ref, P_tx_obo_dBm, evm_nodpd(idx_nom), acpr_nodpd(idx_nom), pae_nodpd(idx_nom), pdc_nodpd_W(idx_nom));
fprintf('With DPD (%d dB OBO): P_tx = %.2f dBm | EVM = %.2f%% | ACPR = %.1f dBc | PAE = %.1f%% | Pdc = %.2f W\n', ...
    obo_dpd_ref, P_tx_dpd_dBm, evm_dpd(idx_dpd), acpr_dpd(idx_dpd), pae_dpd(idx_dpd), pdc_dpd_W(idx_dpd));
fprintf('DPD Gain vs 5 dB OBO: +%.2f dB Tx power (%.2fx free-space range)\n\n', dpd_gain_dB, range_mult);

fprintf('--- Drone Thermal / Battery Cost (Class-AB, PAE_max = %.0f%%) ---\n', 100*PAE_max);
fprintf('No DPD (%d dB OBO) : Pdc = %.3f W | Heat = %.3f W (%.1f%% to heat)\n', ...
    obo_nom_ref, pdc_nodpd_W(idx_nom), pdiss_nodpd_W(idx_nom), heat_nodpd_pct(idx_nom));
fprintf('With DPD (%d dB OBO): Pdc = %.3f W | Heat = %.3f W (%.1f%% to heat)\n\n', ...
    obo_dpd_ref, pdc_dpd_W(idx_dpd), pdiss_dpd_W(idx_dpd), heat_dpd_pct(idx_dpd));

%% 5. BER Penalty at BER = 1e-5 (No DPD)
obo_ber_list    = [0, 2, 4, 5, 8];
ebno_sweep      = 7.5:0.5:11.0;
ber_penalty_dB  = zeros(size(obo_ber_list));
theory_ebno_1e5 = 9.5878;

fprintf('Measuring BER penalty at 1e-5 across back-off levels...\n');
for j = 1:length(obo_ber_list)
    obo = obo_ber_list(j);
    target_Pin_dBm = (P1dB_out_dBm - obo) - G_dB;
    V_env_rms = sqrt(2 * Z0 * 10^((target_Pin_dBm - 30) / 10));

    reset(txFilter);
    x_pilot    = txFilter(txSym_te(1:4000));
    x_pilot_pa = pa_model(x_pilot * sqrt(sps) * V_env_rms);
    pa_phase   = angle(mean(x_pilot_pa .* conj(x_pilot)));
    p_sig      = mean(abs(x_pilot_pa).^2);

    ber_pts = zeros(size(ebno_sweep));
    for e = 1:length(ebno_sweep)
        ebno = ebno_sweep(e);
        snr_sample_dB = ebno + 10*log10(k) - 10*log10(sps);
        reset(txFilter); reset(rxFilter);
        errCalc  = comm.ErrorRate('ReceiveDelay', span * k);
        awgnChan = comm.AWGNChannel('NoiseMethod', 'Signal to noise ratio (SNR)', ...
            'SNR', snr_sample_dB, 'SignalPower', p_sig);

        errStats = [0; 0; 0];
        while errStats(2) < 60 && errStats(3) < 1.2e7
            b  = randi([0 1], 1e5, 1);
            s  = pskmod(b, M, pi/4, 'InputType', 'bit');
            x  = txFilter(s);
            xp = pa_model(x * sqrt(sps) * V_env_rms) * exp(-1j * pa_phase);
            y  = rxFilter(awgnChan(xp));
            rx_b = pskdemod(y, M, pi/4, 'OutputType', 'bit');
            errStats = errCalc(b, rx_b);
        end
        ber_pts(e) = errStats(1);
    end

    valid = ber_pts > 0;
    [ber_u, idx_u] = unique(ber_pts(valid), 'stable');
    ebno_u = ebno_sweep(valid); ebno_u = ebno_u(idx_u);
    req_ebno = interp1(log10(ber_u), ebno_u, log10(1e-5), 'linear', 'extrap');
    ber_penalty_dB(j) = req_ebno - theory_ebno_1e5;
    fprintf('  OBO = %2d dB -> Req Eb/N0 = %.2f dB (Penalty = %.2f dB)\n', ...
        obo, req_ebno, ber_penalty_dB(j));
end

%% 6. Plots
fig1 = figure('Color', 'w');
yyaxis left;
plot(Pin_dBm, Pout_lin_dBm, 'k--', 'LineWidth', 1.2); hold on;
plot(Pin_dBm, Pout_dBm, 'b-', 'LineWidth', 2.0);
plot(P1dB_in_dBm, P1dB_out_dBm, 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r');
ylabel('Output Power P_{out} (dBm)');
yyaxis right;
plot(Pin_dBm, PAE_pct, 'm-.', 'LineWidth', 1.6);
ylabel('PAE (%)'); ylim([0 50]);
grid on; xlabel('Input Power P_{in} (dBm)');
title(sprintf('Step 3 (V2): 1 W (%.0f dBm) PA Compression & Class-AB PAE', P_sat_dBm));
legend('Ideal 20 dB Gain', 'Rapp PA Output', sprintf('OP1dB = %.2f dBm', P1dB_out_dBm), ...
    sprintf('Class-AB PAE (40%% \\eta_D, %.1f%% peak)', max(PAE_pct)), 'Location', 'northwest');
saveas(fig1, fullfile(res_dir, 'step3_pa_compression.png'));

fig2 = figure('Color', 'w', 'Position', [100 100 1040 420]);
subplot(1, 2, 1);
plot(obo_vec, evm_nodpd, 'bo-', 'LineWidth', 1.6, 'MarkerFaceColor', 'b'); hold on;
plot(obo_vec, evm_dpd,   'gs-', 'LineWidth', 1.6, 'MarkerFaceColor', 'g');
yyaxis right;
plot(obo_ber_list, ber_penalty_dB, 'r^--', 'LineWidth', 1.5, 'MarkerFaceColor', 'r');
ylabel('BER Penalty @ 10^{-5} (dB)');
yyaxis left; ylabel('EVM (%)'); grid on;
xlabel('Output Back-Off below OP1dB (dB)');
title('EVM (No DPD vs. DPD) & BER Penalty');
legend('EVM No DPD', 'EVM With ILA DPD', 'BER Penalty (No DPD)', 'Location', 'northeast');

subplot(1, 2, 2);
plot(obo_vec, acpr_nodpd, 'ro-', 'LineWidth', 1.6, 'MarkerFaceColor', 'r'); hold on;
plot(obo_vec, acpr_dpd,   'bs-', 'LineWidth', 1.6, 'MarkerFaceColor', 'b');
grid on; xlabel('Output Back-Off below OP1dB (dB)'); ylabel('ACPR (dBc)');
title('Adjacent Channel Power Ratio (Blackman-Harris)');
legend('No DPD', 'With ILA DPD', 'Location', 'northeast');
saveas(fig2, fullfile(res_dir, 'step3_evm_backoff.png'));

fig3 = figure('Color', 'w');
f_mhz = f_spec / 1e6;
norm_pk = max(spec_in);
plot(f_mhz, 10*log10(spec_in / norm_pk + 1e-12),    'k--', 'LineWidth', 1.2); hold on;
plot(f_mhz, 10*log10(spec_nodpd / norm_pk + 1e-12), 'r-',  'LineWidth', 1.6);
plot(f_mhz, 10*log10(spec_dpd / norm_pk + 1e-12),   'b-',  'LineWidth', 1.6);
grid on; xlim([-12 12]); ylim([-70 5]);
xlabel('Baseband Frequency Offset (MHz)'); ylabel('Normalized PSD (dB)');
title(sprintf('Step 3 (V2): Spectral Regrowth at OBO = %d dB (No DPD vs. ILA DPD)', obo_dpd_ref));
legend('Linear Reference', 'No DPD', 'With ILA DPD', 'Location', 'south');
saveas(fig3, fullfile(res_dir, 'step3_dpd_spectrum.png'));

fig4 = figure('Color', 'w', 'Position', [120 120 820 420]);
yyaxis left;
h1 = plot(obo_vec, pdc_nodpd_W, 'ks-', 'LineWidth', 1.6, 'MarkerFaceColor', 'k'); hold on;
h2 = plot(obo_vec, pdiss_nodpd_W, 'r^-', 'LineWidth', 1.6, 'MarkerFaceColor', 'r');
h3 = plot(obo_vec, 10.^((pout_nodpd - 30)/10), 'bo-', 'LineWidth', 1.6, 'MarkerFaceColor', 'b');
ylabel('Power (W)'); ylim([0 2.0]);
xline(obo_nom_ref, 'k:', sprintf('No DPD (%d dB OBO)', obo_nom_ref), ...
    'LabelVerticalAlignment', 'bottom', 'HandleVisibility', 'off');
xline(obo_dpd_ref, 'b:', sprintf('DPD (%d dB OBO)', obo_dpd_ref), ...
    'LabelVerticalAlignment', 'top', 'HandleVisibility', 'off');
yyaxis right;
h4 = plot(obo_vec, heat_nodpd_pct, 'm--d', 'LineWidth', 1.5, 'MarkerFaceColor', 'm');
ylabel('Battery Power to Heat (%)'); ylim([65 100]);
grid on; xlabel('Output Back-Off below OP1dB (dB)');
title('Step 3 (V2): 1 W Class-AB PA Thermal & Battery Cost vs. OBO');
legend([h1 h2 h3 h4], {'DC Draw (P_{dc})', 'Heat (P_{diss})', 'RF Out (P_{out})', '% to Heat'}, ...
    'Location', 'southwest');
saveas(fig4, fullfile(res_dir, 'step3_pa_thermal.png'));

%% 7. Save .mat & Single-Source-of-Truth JSON
save(fullfile(data_dir, 'step3_backoff.mat'), ...
    'T_evm', 'obo_ber_list', 'ber_penalty_dB', 'P_sat_dBm', 'P1dB_in_dBm', ...
    'P1dB_out_dBm', 'P_tx_obo_dBm', 'P_tx_dpd_dBm', 'dpd_gain_dB');

json_path = fullfile(data_dir, 'rf_system_summary.json');
if isfile(json_path)
    summary = jsondecode(fileread(json_path));
else
    summary = struct();
end
summary.version = '2.0';
summary.pa = struct( ...
    'G_dB', G_dB, 'P_sat_dBm', P_sat_dBm, ...
    'IP1dB_dBm', round(P1dB_in_dBm, 3), ...
    'OP1dB_dBm', round(P1dB_out_dBm, 3), ...
    'OBO_baseline_dB', obo_nom_ref, ...
    'P_tx_obo_dBm', round(P_tx_obo_dBm, 3), ...
    'EVM_obo_pct', round(evm_nodpd(idx_nom), 3), ...
    'ACPR_obo_dBc', round(acpr_nodpd(idx_nom), 2), ...
    'PAE_obo_pct', round(pae_nodpd(idx_nom), 2), ...
    'Pdc_obo_W', round(pdc_nodpd_W(idx_nom), 3), ...
    'Pdiss_obo_W', round(pdiss_nodpd_W(idx_nom), 3), ...
    'Heat_obo_pct', round(heat_nodpd_pct(idx_nom), 2), ...
    'OBO_dpd_dB', obo_dpd_ref, ...
    'P_tx_dpd_dBm', round(P_tx_dpd_dBm, 3), ...
    'EVM_dpd_pct', round(evm_dpd(idx_dpd), 3), ...
    'ACPR_dpd_dBc', round(acpr_dpd(idx_dpd), 2), ...
    'PAE_dpd_pct', round(pae_dpd(idx_dpd), 2), ...
    'Pdc_dpd_W', round(pdc_dpd_W(idx_dpd), 3), ...
    'Pdiss_dpd_W', round(pdiss_dpd_W(idx_dpd), 3), ...
    'Heat_dpd_pct', round(heat_dpd_pct(idx_dpd), 2), ...
    'dpd_gain_dB', round(dpd_gain_dB, 3));

fid = fopen(json_path, 'w');
fwrite(fid, jsonencode(summary, 'PrettyPrint', true));
fclose(fid);
fprintf('Saved data/step3_backoff.mat and data/rf_system_summary.json\n');

%% Local Helpers
function A = build_mp_matrix(x, K_ord, M_mem)
    N = length(x);
    cols = length(K_ord) * (M_mem + 1);
    A = zeros(N, cols);
    c = 1;
    for m = 0:M_mem
        xm = [zeros(m, 1); x(1:N-m)];
        for k = K_ord
            A(:, c) = xm .* (abs(xm).^(k - 1));
            c = c + 1;
        end
    end
end

function acpr_dBc = measure_acpr(sig, Fs, ch_bw, adj_off)
    [psd, f] = pwelch(sig, blackmanharris(1024), 512, 2048, Fs, 'centered', 'power');
    p_main = sum(psd(abs(f) <= ch_bw / 2));
    p_low  = sum(psd(f >= -adj_off - ch_bw/2 & f <= -adj_off + ch_bw/2));
    p_high = sum(psd(f >=  adj_off - ch_bw/2 & f <=  adj_off + ch_bw/2));
    acpr_dBc = 10 * log10(max(p_low, p_high) / p_main);
end