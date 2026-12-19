%% Step 8: Phase Noise & Loop-Bandwidth Trade-Off (25 kHz, 100 kHz, 500 kHz)
clear; clc; close all;
rng(42);

[~, cur_dir] = fileparts(pwd);
base_dir = pwd;
if strcmp(cur_dir, 'matlab'), base_dir = fileparts(pwd); end
mdl_path = fullfile(base_dir, 'matlab', 'pll_chirp');

if ~bdIsLoaded('pll_chirp'), load_system(mdl_path); end

%% 1. Common PLL & Noise Model Parameters
K_vco = 100e6; I_cp = 1e-3; N_mid = 13.5; PM_deg = 60;
bw_list = [25e3, 100e3, 500e3]; % 20x span (>= 10x required)

% Frequency grid for phase noise PSD integration (100 Hz to 10 MHz)
f_off = logspace(2, 7, 2000);
s_jw = 1j * 2 * pi * f_off;

% Input-referred Reference/CP/Sigma-Delta noise (rad^2/Hz) & VCO noise (rad^2/Hz)
S_ref = 10^(-12.2) * (1 + (f_off / 180e3).^2);         % CP floor + rising Sigma-Delta noise
S_vco = 10^(-10.5) * (100e3 ./ f_off).^2;              % -105 dBc/Hz @ 100 kHz (1/f^2)

offsets_check = [1e3, 10e3, 100e3];
res = struct();

fig = figure('Color', 'w', 'Position', [100 100 1000 420]);

for k = 1:length(bw_list)
    f_BW = bw_list(k);
    wc = 2 * pi * f_BW;
    b = (1 + sind(PM_deg)) / (1 - sind(PM_deg));
    tau_z = sqrt(b) / wc;
    tau_p = 1 / (wc * sqrt(b));
    C_tot = (I_cp * K_vco / (N_mid * wc^2)) * sqrt(b);

    lf_num = [tau_z, 1];
    lf_den = [C_tot * tau_p, C_tot, 0];

    % Update Simulink Loop_Filter and run 1 ms chirp
    set_param('pll_chirp/Loop_Filter', 'Numerator', mat2str(lf_num), 'Denominator', mat2str(lf_den));
    simOut = sim('pll_chirp');
    t = simOut.tout;
    f_vco = simOut.yout{1}.Values.Data;

    idx_c = t >= 100e-6;
    t_c = t(idx_c) - 100e-6;
    f_c = f_vco(idx_c);
    f_fit = polyval(polyfit(t_c, f_c, 1), t_c);
    f_res_Hz = f_c - f_fit;
    rms_ramp_kHz = rms(f_res_Hz) / 1e3;

    % Usable blanked window (t_c >= 50 us, own straight-line fit)
    idx_ss = t_c >= 50e-6;
    f_res_ss = f_c(idx_ss) - polyval(polyfit(t_c(idx_ss), f_c(idx_ss), 1), t_c(idx_ss));
    rms_ss_kHz = rms(f_res_ss) / 1e3;

    % Closed-loop phase noise transfer functions
    Z_jw = (tau_z * s_jw + 1) ./ (C_tot * s_jw .* (tau_p * s_jw + 1));
    G_jw = (I_cp * K_vco / N_mid) .* (Z_jw ./ s_jw);
    T_ref = N_mid * (G_jw ./ (1 + G_jw));
    T_vco = 1 ./ (1 + G_jw);

    S_out = abs(T_ref).^2 .* S_ref + abs(T_vco).^2 .* S_vco;
    L_dBc = 10 * log10(S_out / 2); % Single-sideband phase noise (dBc/Hz)

    % Integrated RMS phase error (rad & deg)
    rms_phi_rad = sqrt(trapz(f_off, S_out));
    rms_phi_deg = rad2deg(rms_phi_rad);

    pn_pts = interp1(log10(f_off), L_dBc, log10(offsets_check));

    res(k).LoopBW_kHz    = f_BW / 1e3;
    res(k).RampErr_kHz   = rms_ramp_kHz;
    res(k).UsableErr_kHz = rms_ss_kHz;
    res(k).PN_1kHz_dBc   = pn_pts(1);
    res(k).PN_10kHz_dBc  = pn_pts(2);
    res(k).PN_100kHz_dBc = pn_pts(3);
    res(k).IntPhase_deg  = rms_phi_deg;

    % Plot Phase Noise PSD & Ramp Residual
    subplot(1, 2, 1);
    semilogx(f_off/1e3, L_dBc, 'LineWidth', 1.6); hold on;
    subplot(1, 2, 2);
    plot(t_c * 1e3, f_res_Hz / 1e3, 'LineWidth', 1.3); hold on;

    % Save 100 kHz baseline chirp residual for Step 9 Python export
    if f_BW == 100e3
        t_export = linspace(0, 1e-3, 2001)'; % 2 MS/s uniform grid (1 ms)
        f_res_export = interp1(t_c, f_res_Hz, t_export, 'linear', 'extrap');
        phi_ramp_rad = 2 * pi * cumtrapz(t_export, f_res_export);
    end
end

subplot(1, 2, 1);
grid on; xlabel('Offset Frequency (kHz)'); ylabel('Phase Noise (dBc/Hz)');
title('Closed-Loop PLL Phase Noise');
legend('25 kHz BW', '100 kHz BW', '500 kHz BW', 'Location', 'southwest');

subplot(1, 2, 2);
grid on; xlabel('Chirp Time (ms)'); ylabel('Ramp Error (kHz)');
title('Ramp Tracking Error vs. Loop BW');
legend('25 kHz BW', '100 kHz BW', '500 kHz BW', 'Location', 'southeast');

saveas(fig, fullfile(base_dir, 'results', 'step8_phase_noise_tradeoff.png'));

T_step8 = struct2table(res);
disp('=== Step 8: Loop-Bandwidth Trade-Off ===');
disp(T_step8);

%% 2. Export Chirp Phase Error (CSV + MAT) for Step 9 Python SAR Toolkit
% Restore 100 kHz loop filter in saved model
wc = 2*pi*100e3; b = (1+sind(60))/(1-sind(60));
C_tot = (I_cp*K_vco/(N_mid*wc^2))*sqrt(b);
set_param('pll_chirp/Loop_Filter', 'Numerator', mat2str([sqrt(b)/wc, 1]), ...
    'Denominator', mat2str([C_tot/(wc*sqrt(b)), C_tot, 0]));
save_system('pll_chirp');

T_export = table(t_export, f_res_export, phi_ramp_rad, ...
    'VariableNames', {'time_s', 'freq_err_Hz', 'phase_err_rad'});
writetable(T_export, fullfile(base_dir, 'data', 'chirp_phase_error.csv'));

ss_exp = t_export >= 50e-6;
f_ss_exp = f_res_export(ss_exp) - polyval(polyfit(t_export(ss_exp), f_res_export(ss_exp), 1), t_export(ss_exp));
phi_ss_deg = rad2deg(rms(2 * pi * cumtrapz(t_export(ss_exp), f_ss_exp)));
fprintf('Exported chirp_phase_error.csv | Full RMS phase = %.3f deg | Usable (t>=50us, refit) = %.3f deg\n', ...
    rad2deg(rms(phi_ramp_rad)), phi_ss_deg);

save(fullfile(base_dir, 'data', 'step8_phase_noise.mat'), 'T_step8', 't_export', 'f_res_export', 'phi_ramp_rad');
fprintf('Exported chirp_phase_error.csv for Step 9 Python SAR integration.\n');