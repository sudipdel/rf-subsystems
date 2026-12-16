%% Step 3: 2.4 GHz Transmitter, PA Compression (P1dB), EVM & BER Penalty vs Back-Off
clear; clc; close all;
rng(42);

%% 1. PA Parameters (Realistic 2.4 GHz Drone SSPA, 50-ohm system)
Z0 = 50;
G_dB = 20;                      % Small-signal gain (dB)
G_lin = 10^(G_dB/20);           % Linear voltage gain (10 V/V)
P_sat_dBm = 25;                 % Saturated output power (dBm)
P_sat_W = 10^((P_sat_dBm - 30)/10);
V_sat = sqrt(2 * Z0 * P_sat_W); % Peak saturation voltage (V)
p_rapp = 1.5;                   % Rapp smoothness (typical GaAs SSPA)
am_pm_deg = 20;                 % AM-PM phase shift near saturation (deg)

pa_model = @(x) (G_lin .* x ./ (1 + (G_lin .* abs(x) ./ V_sat).^(2*p_rapp)).^(1/(2*p_rapp))) ...
                .* exp(1j * deg2rad(am_pm_deg) .* (G_lin .* abs(x) ./ V_sat).^2 ./ (1 + (G_lin .* abs(x) ./ V_sat).^2));

%% 2. CW Input Power Sweep -> Find 1 dB Compression Point (P1dB)
Pin_dBm = -20:0.25:15;
Pin_W = 10.^((Pin_dBm - 30)/10);
Vin_peak = sqrt(2 * Z0 * Pin_W);

Vout_peak = abs(pa_model(Vin_peak));
Pout_dBm = 10*log10((Vout_peak.^2 / (2 * Z0))) + 30;
Pout_lin_dBm = Pin_dBm + G_dB;
gain_comp_dB = Pout_lin_dBm - Pout_dBm;

idx_p1db = find(gain_comp_dB >= 1.0, 1, 'first');
P1dB_in_dBm  = interp1(gain_comp_dB(idx_p1db-1:idx_p1db), Pin_dBm(idx_p1db-1:idx_p1db), 1.0);
P1dB_out_dBm = P1dB_in_dBm + G_dB - 1.0;

fprintf('--- PA Characterization (2.4 GHz) ---\n');
fprintf('Small-signal Gain : %.1f dB\n', G_dB);
fprintf('Input P1dB        : %.2f dBm\n', P1dB_in_dBm);
fprintf('Output P1dB       : %.2f dBm\n\n', P1dB_out_dBm);

%% 3. Modulated QPSK Signal (12 Mbit/s, 6 Msym/s, RRC alpha = 0.35)
M = 4; k = 2; rolloff = 0.35; span = 10; sps = 4;
txFilter = comm.RaisedCosineTransmitFilter('RolloffFactor', rolloff, ...
    'FilterSpanInSymbols', span, 'OutputSamplesPerSymbol', sps);
rxFilter = comm.RaisedCosineReceiveFilter('RolloffFactor', rolloff, ...
    'FilterSpanInSymbols', span, 'InputSamplesPerSymbol', sps, 'DecimationFactor', sps);

num_syms = 40000;
txBits = randi([0 1], num_syms * k, 1);
txSym  = pskmod(txBits, M, pi/4, 'InputType', 'bit');
txBB   = txFilter(txSym);
txBB_unit = txBB / rms(txBB); % Unit RMS complex envelope

%% 4. Sweep Output Back-Off (OBO relative to Output P1dB) -> Measure EVM
obo_vec = -2:1:10; % dB below P1dB_out (negative = overdrive)
evm_pct = zeros(size(obo_vec));
evmCalc = comm.EVM('ReferenceSignalSource', 'Estimated from reference constellation', ...
                   'ReferenceConstellation', pskmod(0:3, M, pi/4));

for i = 1:length(obo_vec)
    obo = obo_vec(i);
    target_Pin_dBm = (P1dB_out_dBm - obo) - G_dB;
    V_env_rms = sqrt(2 * Z0 * 10^((target_Pin_dBm - 30)/10));

    tx_pa_out = pa_model(txBB_unit * V_env_rms);
    reset(rxFilter);
    rx_sym = rxFilter(tx_pa_out);

    rx_valid = rx_sym(span+1:end);
    tx_ref   = txSym(1:length(rx_valid));
    scale_c  = (rx_valid' * tx_ref) / (rx_valid' * rx_valid);
    evm_pct(i) = evmCalc(rx_valid * scale_c);
end

T_evm = table(obo_vec(:), (P1dB_out_dBm - obo_vec(:)), evm_pct(:), ...
    'VariableNames', {'OBO_dB', 'Target_Pout_dBm', 'EVM_pct'});
disp(T_evm);

%% 5. Measure BER Penalty at BER = 1e-5 for Selected Back-Offs
obo_ber_list = [-1, 0, 2, 4, 6, 8];
ebno_sweep   = 7.5:0.5:11.5;
ber_penalty_dB = zeros(size(obo_ber_list));
theory_ebno_1e5 = 9.588; % From Step 1

fprintf('Measuring BER penalty at 1e-5 across back-off levels...\n');
for j = 1:length(obo_ber_list)
    obo = obo_ber_list(j);
    target_Pin_dBm = (P1dB_out_dBm - obo) - G_dB;
    V_env_rms = sqrt(2 * Z0 * 10^((target_Pin_dBm - 30)/10));

    % Estimate average PA phase shift once using a clean pilot block
    reset(txFilter);
    x_pilot = txFilter(txSym(1:4000));
    x_pilot_pa = pa_model(x_pilot * sqrt(sps) * V_env_rms);
    pa_phase_rad = angle(mean(x_pilot_pa .* conj(x_pilot)));

    ber_pts = zeros(size(ebno_sweep));
    for e = 1:length(ebno_sweep)
        ebno = ebno_sweep(e);
        snr_sample_dB = ebno + 10*log10(k) - 10*log10(sps);
        reset(txFilter); reset(rxFilter);
        errCalc = comm.ErrorRate('ReceiveDelay', span * k);

        errStats = [0; 0; 0];
        while errStats(2) < 60 && errStats(3) < 1.5e7
            b = randi([0 1], 1e5, 1);
            s = pskmod(b, M, pi/4, 'InputType', 'bit');
            x = txFilter(s);
            x_pa = pa_model(x * sqrt(sps) * V_env_rms) * exp(-1j * pa_phase_rad);
            p_sig = mean(abs(x_pa).^2);
            awgnChan = comm.AWGNChannel('NoiseMethod', 'Signal to noise ratio (SNR)', ...
                'SNR', snr_sample_dB, 'SignalPower', p_sig);
            y = rxFilter(awgnChan(x_pa));
            rx_b = pskdemod(y, M, pi/4, 'OutputType', 'bit');
            errStats = errCalc(b, rx_b);
        end
        ber_pts(e) = errStats(1);
    end

    % Keep only non-zero, strictly decreasing BER points for safe interpolation
    valid = ber_pts > 0;
    [ber_u, idx_u] = unique(ber_pts(valid), 'stable');
    ebno_u = ebno_sweep(valid); ebno_u = ebno_u(idx_u);

    req_ebno = interp1(log10(ber_u), ebno_u, log10(1e-5), 'linear', 'extrap');
    ber_penalty_dB(j) = req_ebno - theory_ebno_1e5;
    fprintf('  OBO = %2d dB -> Req Eb/N0 = %.2f dB (Penalty = %.2f dB)\n', ...
        obo, req_ebno, ber_penalty_dB(j));
end

%% 6. Plots & Save Evidence
fig1 = figure('Color', 'w');
plot(Pin_dBm, Pout_lin_dBm, 'k--', 'LineWidth', 1.2); hold on;
plot(Pin_dBm, Pout_dBm, 'b-', 'LineWidth', 2.0);
plot(P1dB_in_dBm, P1dB_out_dBm, 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r');
xline(P1dB_in_dBm, 'r:', sprintf('Input P1dB = %.1f dBm', P1dB_in_dBm), 'LabelVerticalAlignment', 'bottom');
grid on; xlabel('Input Power P_{in} (dBm)'); ylabel('Output Power P_{out} (dBm)');
title('Step 3: 2.4 GHz PA Compression Curve & P1dB');
legend('Ideal Linear Gain (20 dB)', 'PA Output (Rapp Model)', '1 dB Compression Point', 'Location', 'southeast');
saveas(fig1, fullfile('..', 'results', 'step3_pa_compression.png'));

fig2 = figure('Color', 'w');
yyaxis left;
plot(obo_vec, evm_pct, 'bo-', 'LineWidth', 1.6, 'MarkerFaceColor', 'b');
ylabel('EVM (%)');
yyaxis right;
plot(obo_ber_list, ber_penalty_dB, 'rs--', 'LineWidth', 1.6, 'MarkerFaceColor', 'r');
yline(1.0, 'r:', '1 dB Penalty Limit');
ylabel('BER Penalty at 10^{-5} (dB)');
grid on; xlabel('Output Back-Off below P1dB (dB)');
title('Step 3: EVM & BER Penalty vs. PA Back-Off');
saveas(fig2, fullfile('..', 'results', 'step3_evm_backoff.png'));

save(fullfile('..', 'data', 'step3_backoff.mat'), 'T_evm', 'obo_ber_list', 'ber_penalty_dB', 'P1dB_out_dBm');