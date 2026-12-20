%% Step 8 (V2): Phase Noise, ΣΔ Spur, Slow-Time Jitter & Loop-BW Trade-Off
clear; clc; close all;
rng(42);

[~, cur_dir] = fileparts(pwd);
base_dir = pwd;
if strcmp(cur_dir, 'matlab'), base_dir = fileparts(pwd); end
mdl_path = fullfile(base_dir, 'matlab', 'pll_chirp');
data_dir = fullfile(base_dir, 'data');
res_dir  = fullfile(base_dir, 'results');
if ~exist(data_dir, 'dir'), mkdir(data_dir); end
if ~exist(res_dir, 'dir'),  mkdir(res_dir);  end

if ~bdIsLoaded('pll_chirp'), load_system(mdl_path); end

%% 1. Common PLL, Noise & Illustrative Spur Parameters
K_vco  = 100e6;
I_cp   = 1e-3;
N_mid  = 13.5;
PM_deg = 60;
bw_list = [25e3, 100e3, 500e3]; % 20x span (>= 10x required)

% Frequency grid for phase noise PSD integration (100 Hz to 10 MHz)
f_off = logspace(2, 7, 2000);
s_jw  = 1j * 2 * pi * f_off;

% Input-referred Ref/CP/Sigma-Delta noise & VCO noise (DSB rad^2/Hz)
S_ref = 10^(-12.2) * (1 + (f_off / 180e3).^2); % CP floor + rising Sigma-Delta noise
S_vco = 10^(-10.5) * (100e3 ./ f_off).^2;      % -105 dBc/Hz @ 100 kHz (1/f^2)

% Illustrative discrete fractional-N Sigma-Delta boundary spur
f_spur_Hz     = 80e3;   % Near the 100 kHz loop-filter corner
spur_100k_dBc = -60.0;  % Baseline spur level at 100 kHz BW (illustrative)
offsets_check = [1e3, 10e3, 100e3];

% Anchor T_ref magnitude at f_spur for the 100 kHz baseline
wc_ref   = 2 * pi * 100e3;
b_ref    = (1 + sind(PM_deg)) / (1 - sind(PM_deg));
tz_ref   = sqrt(b_ref) / wc_ref;
tp_ref   = 1 / (wc_ref * sqrt(b_ref));
C_ref    = (I_cp * K_vco / (N_mid * wc_ref^2)) * sqrt(b_ref);
s_sp     = 1j * 2 * pi * f_spur_Hz;
Z_sp_ref = (tz_ref * s_sp + 1) / (C_ref * s_sp * (tp_ref * s_sp + 1));
G_sp_ref = (I_cp * K_vco / N_mid) * (Z_sp_ref / s_sp);
Tref_100k_spur = abs(N_mid * (G_sp_ref / (1 + G_sp_ref)));

res      = struct();
L_all    = cell(1, 3);
tc_all   = cell(1, 3);
fres_all = cell(1, 3);

for k = 1:length(bw_list)
    f_BW  = bw_list(k);
    wc    = 2 * pi * f_BW;
    b     = (1 + sind(PM_deg)) / (1 - sind(PM_deg));
    tau_z = sqrt(b) / wc;
    tau_p = 1 / (wc * sqrt(b));
    C_tot = (I_cp * K_vco / (N_mid * wc^2)) * sqrt(b);

    lf_num = [tau_z, 1];
    lf_den = [C_tot * tau_p, C_tot, 0];

    set_param('pll_chirp/Loop_Filter', ...
        'Numerator', mat2str(lf_num), 'Denominator', mat2str(lf_den));
    simOut = sim('pll_chirp');
    t      = simOut.tout;
    f_vco  = simOut.yout{1}.Values.Data;

    idx_c    = t >= 100e-6;
    t_c      = t(idx_c) - 100e-6;
    f_c      = f_vco(idx_c);
    f_fit    = polyval(polyfit(t_c, f_c, 1), t_c);
    f_res_Hz = f_c - f_fit;
    rms_ramp_kHz = rms(f_res_Hz) / 1e3;

    % Usable blanked window (t_c >= 50 us, own straight-line fit)
    idx_ss     = t_c >= 50e-6;
    t_ss       = t_c(idx_ss);
    f_res_ss   = f_c(idx_ss) - polyval(polyfit(t_ss, f_c(idx_ss), 1), t_ss);
    rms_ss_kHz = rms(f_res_ss) / 1e3;

    % Usable-window Quadratic Phase Error (QPE, center-to-edge deg)
    phi_ss_rad = 2 * pi * cumtrapz(t_ss, f_res_ss);
    t_norm     = (t_ss - mean(t_ss)) / (0.5 * (t_ss(end) - t_ss(1)));
    p_quad     = polyfit(t_norm, phi_ss_rad, 2);
    qpe_deg    = rad2deg(abs(p_quad(1)));

    % Closed-loop phase noise transfer functions
    Z_jw  = (tau_z * s_jw + 1) ./ (C_tot * s_jw .* (tau_p * s_jw + 1));
    G_jw  = (I_cp * K_vco / N_mid) .* (Z_jw ./ s_jw);
    T_ref = N_mid * (G_jw ./ (1 + G_jw));
    T_vco = 1 ./ (1 + G_jw);

    S_out = abs(T_ref).^2 .* S_ref + abs(T_vco).^2 .* S_vco;
    L_dBc = 10 * log10(S_out / 2);

    rms_phi_rad     = sqrt(trapz(f_off, S_out));
    rms_phi_deg     = rad2deg(rms_phi_rad);
    paired_echo_dBc = 20 * log10(rms_phi_rad / 2);

    % Spur magnitude shaped relative to 100 kHz baseline at f_spur_Hz
    Z_sp      = (tau_z * s_sp + 1) / (C_tot * s_sp * (tau_p * s_sp + 1));
    G_sp      = (I_cp * K_vco / N_mid) * (Z_sp / s_sp);
    Tref_spur = abs(N_mid * (G_sp / (1 + G_sp)));
    spur_dBc  = spur_100k_dBc + 20 * log10(Tref_spur / Tref_100k_spur);

    pn_pts = interp1(log10(f_off), L_dBc, log10(offsets_check));

    res(k).LoopBW_kHz     = f_BW / 1e3;
    res(k).FullErr_kHz    = rms_ramp_kHz;
    res(k).UsableErr_kHz  = rms_ss_kHz;
    res(k).PN_1kHz_dBc    = pn_pts(1);
    res(k).PN_10kHz_dBc   = pn_pts(2);
    res(k).PN_100kHz_dBc  = pn_pts(3);
    res(k).IntPhi_deg     = rms_phi_deg;
    res(k).PairedEcho_dBc = paired_echo_dBc;
    res(k).UsableQPE_deg  = qpe_deg;
    res(k).Spur80k_dBc    = spur_dBc;

    L_all{k}    = L_dBc;
    tc_all{k}   = t_c;
    fres_all{k} = f_res_Hz;

    if f_BW == 100e3
        t_export      = linspace(0, 1e-3, 2001)';
        f_fit_export  = interp1(t_c, f_fit,    t_export, 'linear', 'extrap');
        f_res_export  = interp1(t_c, f_res_Hz, t_export, 'linear', 'extrap');
        f_act_export  = f_fit_export + f_res_export;
        phi_ramp_rad  = 2 * pi * cumtrapz(t_export, f_res_export);
        usable_flag   = double(t_export >= 50e-6);

        S_out_100k    = S_out;
        spur_100k_out = spur_dBc;
        res_100k      = res(k);
    end
end

%% 2. Synthesize Real Slow-Time Pulse Phase Jitter (100 kHz PSD @ PRF = 500 Hz)
N_az    = 128;
PRF_Hz  = 500;
t_slow  = (0:N_az-1)' / PRF_Hz;

df_s    = PRF_Hz / N_az;
f_bins  = (df_s : df_s : PRF_Hz/2)';
S_bins  = interp1(log10(f_off), S_out_100k, log10(f_bins), 'linear', 'extrap');
rand_ph = 2 * pi * rand(length(f_bins), 1);

amp_rad = sqrt(2 * S_bins * df_s);
phi_pulse_rad = zeros(N_az, 1);
for m = 1:length(f_bins)
    phi_pulse_rad = phi_pulse_rad + amp_rad(m) * cos(2 * pi * f_bins(m) * t_slow + rand_ph(m));
end
phi_pulse_deg  = rad2deg(phi_pulse_rad);
pulse_rms_deg  = rms(phi_pulse_deg);
pulse_rms_rad  = rms(phi_pulse_rad);
nyq_theory_deg = rad2deg(sqrt(trapz(f_bins, S_bins)));

%% 3. Publication-Grade 3-Panel Figure
c_25  = [0.16, 0.44, 0.72]; % Slate blue
c_100 = [0.85, 0.37, 0.01]; % Burnt orange (hero baseline)
c_500 = [0.47, 0.24, 0.56]; % Deep plum
cols  = {c_25, c_100, c_500};
lws   = [1.6, 2.3, 1.6];

fig = figure('Color', 'w', 'Position', [60 80 1400 470]);
tl  = tiledlayout(1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');

% --- Panel 1: Closed-Loop Phase Noise + ΣΔ Spur ---
ax1 = nexttile(tl, 1);
hold(ax1, 'on');
for k = 1:3
    semilogx(ax1, f_off/1e3, L_all{k}, 'Color', cols{k}, 'LineWidth', lws(k));
end
set(ax1, 'XScale', 'log', 'Box', 'off', 'GridLineStyle', ':', 'GridAlpha', 0.35, ...
    'TickDir', 'out', 'FontSize', 9.5);
grid(ax1, 'on');
xlim(ax1, [0.1, 10000]);
ylim(ax1, [-135, -50]);

% Illustrative ΣΔ boundary spur stem + direct label
plot(ax1, [f_spur_Hz/1e3, f_spur_Hz/1e3], [-135, spur_100k_out], ...
    'Color', [0.15 0.15 0.15], 'LineWidth', 1.4, 'HandleVisibility', 'off');
plot(ax1, f_spur_Hz/1e3, spur_100k_out, '^', 'MarkerSize', 7.5, ...
    'MarkerFaceColor', c_100, 'MarkerEdgeColor', [0.1 0.1 0.1], 'HandleVisibility', 'off');
text(ax1, 130, -61, sprintf('\\Sigma\\Delta Spur\n%.0f dBc @ 80 kHz\n(illustrative)', spur_100k_out), ...
    'FontSize', 8, 'Color', [0.2 0.2 0.2], 'VerticalAlignment', 'middle');

% Subtle physics annotations
text(ax1, 8, -89.5, 'VCO bump', 'FontSize', 7.8, 'Color', c_25, ...
    'HorizontalAlignment', 'center', 'FontWeight', 'bold');
text(ax1, 1100, -87.5, 'Rising \Sigma\Delta noise', 'FontSize', 7.8, 'Color', c_500, ...
    'HorizontalAlignment', 'center', 'FontWeight', 'bold');

xlabel(ax1, 'Offset Frequency (kHz)', 'FontWeight', 'bold');
ylabel(ax1, 'Phase Noise / Spur (dBc/Hz  |  dBc)', 'FontWeight', 'bold');
title(ax1, '1. Closed-Loop Phase Noise & \Sigma\Delta Spur', 'FontSize', 10.5);
legend(ax1, {'25 kHz BW', '100 kHz BW (Baseline)', '500 kHz BW'}, ...
    'Location', 'southwest', 'Box', 'off', 'FontSize', 8.3);

% --- Panel 2: Ramp Tracking Error + Refit Usable-Window Inset ---
ax2 = nexttile(tl, 2);
hold(ax2, 'on');
patch(ax2, [0 0.05 0.05 0], [-120 -120 120 120], [0.90 0.90 0.92], ...
    'EdgeColor', 'none', 'FaceAlpha', 0.85, 'HandleVisibility', 'off');
for k = 1:3
    plot(ax2, tc_all{k}*1e3, fres_all{k}/1e3, 'Color', cols{k}, 'LineWidth', lws(k));
end
yline(ax2, 0, ':k', 'Alpha', 0.45, 'HandleVisibility', 'off');
xlim(ax2, [0, 1.0]);
ylim(ax2, [-120, 120]);
set(ax2, 'Box', 'off', 'GridLineStyle', ':', 'GridAlpha', 0.35, ...
    'TickDir', 'out', 'FontSize', 9.5);
grid(ax2, 'on');

min_25_kHz = min(fres_all{1}) / 1e3;
text(ax2, 0.07, -104, sprintf('\\leftarrow 25 kHz dip: %.0f kHz (blanked)', min_25_kHz), ...
    'FontSize', 7.4, 'Color', c_25, 'FontWeight', 'bold');
text(ax2, 0.025, 102, '0-50\newline\mus', 'FontSize', 6.8, ...
    'Color', [0.35 0.35 0.35], 'HorizontalAlignment', 'center');

xlabel(ax2, 'Chirp Time (ms)', 'FontWeight', 'bold');
ylabel(ax2, 'Frequency Error (kHz)', 'FontWeight', 'bold');
title(ax2, '2. Ramp Error (Usable Window Zoomed)', 'FontSize', 10.5);
legend(ax2, {'25 kHz BW', '100 kHz BW', '500 kHz BW'}, ...
    'Location', 'southeast', 'Box', 'off', 'FontSize', 8.2);

% Clean zoomed inset in open upper-right space (refit for t >= 50 us, in Hz)
p2 = ax2.Position;
ax_in = axes('Position', [p2(1)+0.46*p2(3), p2(2)+0.48*p2(4), 0.49*p2(3), 0.36*p2(4)]);
hold(ax_in, 'on');
idx_in2  = tc_all{2} >= 50e-6;
idx_in3  = tc_all{3} >= 50e-6;
t_in2    = tc_all{2}(idx_in2);
t_in3    = tc_all{3}(idx_in3);
f_in2_Hz = fres_all{2}(idx_in2) - polyval(polyfit(t_in2, fres_all{2}(idx_in2), 1), t_in2);
f_in3_Hz = fres_all{3}(idx_in3) - polyval(polyfit(t_in3, fres_all{3}(idx_in3), 1), t_in3);
plot(ax_in, t_in2*1e3, f_in2_Hz, 'Color', c_100, 'LineWidth', 1.4);
plot(ax_in, t_in3*1e3, f_in3_Hz, 'Color', c_500, 'LineWidth', 1.1);
yline(ax_in, 0, ':k', 'Alpha', 0.4);
ymax_in = max([abs(f_in2_Hz); abs(f_in3_Hz); 0.1]) * 1.25;
ylim(ax_in, [-ymax_in, ymax_in]);
xlim(ax_in, [0.05, 1.0]);
set(ax_in, 'FontSize', 7.2, 'Box', 'on', 'Color', [0.99 0.99 1.0], ...
    'XColor', [0.35 0.35 0.35], 'YColor', [0.35 0.35 0.35], 'GridAlpha', 0.25);
grid(ax_in, 'on');
title(ax_in, 'Refit Active Chirp: 100k vs 500k (Hz)', 'FontSize', 7.4, 'FontWeight', 'normal');

% --- Panel 3: Slow-Time Pulse Phase Jitter ---
ax3 = nexttile(tl, 3);
hold(ax3, 'on');
% Shaded +/- 1 sigma RMS band
patch(ax3, [1 N_az N_az 1], [-pulse_rms_deg -pulse_rms_deg pulse_rms_deg pulse_rms_deg], ...
    c_100, 'FaceAlpha', 0.13, 'EdgeColor', 'none', 'DisplayName', '\pm1\sigma RMS Band');
yline(ax3, pulse_rms_deg,  '--', 'Color', c_100, 'LineWidth', 1.0, 'Alpha', 0.7, 'HandleVisibility', 'off');
yline(ax3, -pulse_rms_deg, '--', 'Color', c_100, 'LineWidth', 1.0, 'Alpha', 0.7, 'HandleVisibility', 'off');
yline(ax3, 0, ':k', 'Alpha', 0.45, 'HandleVisibility', 'off');
plot(ax3, 1:N_az, phi_pulse_deg, 'Color', c_100, 'LineWidth', 1.45, 'DisplayName', 'Pulse Phase Error');

% Mark peak excursion
[~, pk_idx] = max(abs(phi_pulse_deg));
pk_val = phi_pulse_deg(pk_idx);
plot(ax3, pk_idx, pk_val, 'o', 'MarkerSize', 6, ...
    'MarkerFaceColor', [0.15 0.15 0.15], 'MarkerEdgeColor', 'w', 'HandleVisibility', 'off');
text(ax3, pk_idx, pk_val - sign(pk_val)*0.0038, sprintf('Peak: %.3f^\\circ', pk_val), ...
    'FontSize', 7.8, 'HorizontalAlignment', 'center', 'Color', [0.15 0.15 0.15], 'FontWeight', 'bold');

xlim(ax3, [1, N_az]);
ymax3 = max(abs(phi_pulse_deg)) * 1.32;
ylim(ax3, [-ymax3, ymax3]);
set(ax3, 'Box', 'off', 'GridLineStyle', ':', 'GridAlpha', 0.35, ...
    'TickDir', 'out', 'FontSize', 9.5);
grid(ax3, 'on');

text(ax3, 0.03, 0.94, sprintf('RMS: %.4f^\\circ  |  PSD Theory: %.4f^\\circ', pulse_rms_deg, nyq_theory_deg), ...
    'Units', 'normalized', 'FontSize', 8.0, 'VerticalAlignment', 'top', ...
    'BackgroundColor', [1 1 1 0.85], 'EdgeColor', [0.8 0.8 0.8], 'Margin', 3);

xlabel(ax3, 'Pulse Index (PRF = 500 Hz)', 'FontWeight', 'bold');
ylabel(ax3, 'Phase Jitter (deg)', 'FontWeight', 'bold');
title(ax3, '3. Slow-Time Jitter (100 kHz Baseline)', 'FontSize', 10.5);

title(tl, 'Step 8 (V2): PLL Loop-Bandwidth Trade-Off & Slow-Time Phase Jitter', ...
    'FontSize', 13, 'FontWeight', 'bold');

exportgraphics(fig, fullfile(res_dir, 'step8_phase_noise_tradeoff.png'), 'Resolution', 180);

%% 4. Display Summary Table
T_step8 = struct2table(res);
disp('=== Step 8 (V2): Loop-Bandwidth Trade-Off & SAR KPI Preview ===');
disp(T_step8);
fprintf('Slow-time jitter (N=%d, PRF=%d Hz, BW=%.1f-%.1f Hz): RMS = %.4f deg (%.4e rad) | PSD theory = %.4f deg\n', ...
    N_az, PRF_Hz, f_bins(1), f_bins(end), pulse_rms_deg, pulse_rms_rad, nyq_theory_deg);

%% 5. Restore 100 kHz Loop Filter & Export CSVs / MAT / JSON
wc = 2 * pi * 100e3; b = (1 + sind(PM_deg)) / (1 - sind(PM_deg));
C_tot = (I_cp * K_vco / (N_mid * wc^2)) * sqrt(b);
set_param('pll_chirp/Loop_Filter', 'Numerator', mat2str([sqrt(b)/wc, 1]), ...
    'Denominator', mat2str([C_tot/(wc*sqrt(b)), C_tot, 0]));
save_system('pll_chirp');

T_export = table(t_export, f_fit_export, f_act_export, f_res_export, phi_ramp_rad, usable_flag, ...
    'VariableNames', {'time_s', 'ideal_freq_Hz', 'actual_freq_Hz', ...
                      'freq_err_Hz', 'phase_err_rad', 'usable_flag'});
writetable(T_export, fullfile(data_dir, 'chirp_phase_error.csv'));

T_pulse = table((1:N_az)', t_slow, phi_pulse_rad, phi_pulse_deg, ...
    'VariableNames', {'pulse_idx', 'slow_time_s', 'phase_err_rad', 'phase_err_deg'});
writetable(T_pulse, fullfile(data_dir, 'pulse_phase_jitter.csv'));

ss_exp     = usable_flag == 1;
f_ss_exp   = f_res_export(ss_exp) - polyval(polyfit(t_export(ss_exp), f_res_export(ss_exp), 1), t_export(ss_exp));
phi_ss_deg = rad2deg(rms(2 * pi * cumtrapz(t_export(ss_exp), f_ss_exp)));
fprintf('Exported chirp_phase_error.csv (%d rows, 6 cols) | Full RMS = %.3f deg | Usable (t>=50us, refit) = %.4f deg\n', ...
    height(T_export), rad2deg(rms(phi_ramp_rad)), phi_ss_deg);
fprintf('Exported pulse_phase_jitter.csv (%d pulses @ %d Hz PRF)\n', N_az, PRF_Hz);

save(fullfile(data_dir, 'step8_phase_noise.mat'), ...
    'T_step8', 't_export', 'f_fit_export', 'f_act_export', 'f_res_export', ...
    'phi_ramp_rad', 'usable_flag', 't_slow', 'phi_pulse_rad', 'phi_pulse_deg', 'PRF_Hz');

json_path = fullfile(data_dir, 'rf_system_summary.json');
if isfile(json_path)
    summary = jsondecode(fileread(json_path));
else
    summary = struct('version', '2.0');
end

summary.pll = struct( ...
    'baseline_bw_kHz',       100, ...
    'full_ramp_err_kHz',     round(res_100k.FullErr_kHz, 4), ...
    'usable_ramp_err_kHz',   round(res_100k.UsableErr_kHz, 6), ...
    'pn_1kHz_dBc_Hz',        round(res_100k.PN_1kHz_dBc, 2), ...
    'pn_10kHz_dBc_Hz',       round(res_100k.PN_10kHz_dBc, 2), ...
    'pn_100kHz_dBc_Hz',      round(res_100k.PN_100kHz_dBc, 2), ...
    'int_phase_deg',         round(res_100k.IntPhi_deg, 4), ...
    'paired_echo_floor_dBc', round(res_100k.PairedEcho_dBc, 2), ...
    'usable_qpe_deg',        round(res_100k.UsableQPE_deg, 6), ...
    'sd_spur_freq_kHz',      f_spur_Hz / 1e3, ...
    'sd_spur_100k_dBc',      round(spur_100k_out, 2), ...
    'prf_Hz',                PRF_Hz, ...
    'n_pulses_jitter',       N_az, ...
    'slow_time_rms_deg',     round(pulse_rms_deg, 4), ...
    'chirp_csv_rows',        height(T_export), ...
    'chirp_csv_usable_pct',  round(100 * mean(usable_flag), 2));

fid = fopen(json_path, 'w');
fwrite(fid, jsonencode(summary, 'PrettyPrint', true));
fclose(fid);
fprintf('Updated data/rf_system_summary.json (summary.pll)\n');