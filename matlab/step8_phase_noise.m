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
profile_path = fullfile(data_dir, 'rf_operating_profile.json');
assert(isfile(profile_path), 'Missing data/rf_operating_profile.json.');
profile = jsondecode(fileread(profile_path));
T_chirp_s = profile.sar.chirp_duration_s;
t_ramp_start_s = profile.sar.ramp_start_delay_s;
t_usable_after_s = profile.sar.usable_after_s;
phase_export_fs_Hz = profile.sar.phase_error_export_sample_rate_Sps;
f_start_Hz = profile.sar.start_frequency_Hz;
f_stop_Hz = profile.sar.stop_frequency_Hz;

if ~bdIsLoaded('pll_chirp'), load_system(mdl_path); end

%% 1. Common PLL, Noise & Illustrative Spur Parameters
K_vco  = profile.pll.vco_gain_Hz_per_V;
I_cp   = profile.pll.charge_pump_current_A;
N_mid  = profile.pll.fractional_divider_midpoint;
PM_deg = profile.pll.phase_margin_deg;
bw_list = profile.pll.loop_bandwidth_sweep_Hz(:).';
baseline_bw_Hz = profile.pll.loop_bandwidth_Hz;
baseline_idx = find(abs(bw_list-baseline_bw_Hz)<1e-9,1);
assert(numel(bw_list)==3 && ~isempty(baseline_idx) && baseline_idx==2, ...
    'The current phase-noise figure expects three bandwidths with the configured baseline in position 2.');

% Frequency grid for phase noise PSD integration (100 Hz to 10 MHz)
f_off = logspace(2, 7, 2000);
s_jw  = 1j * 2 * pi * f_off;

% Input-referred Ref/CP/Sigma-Delta noise & VCO noise (DSB rad^2/Hz)
S_ref = 10^(-12.2) * (1 + (f_off / 180e3).^2); % CP floor + rising Sigma-Delta noise
S_vco = 10^(-10.5) * (100e3 ./ f_off).^2;      % -105 dBc/Hz @ 100 kHz (1/f^2)

% Illustrative discrete fractional-N Sigma-Delta boundary spur
f_spur_Hz     = 80e3;   % Near the 100 kHz loop-filter corner
spur_baseline_dBc = -60.0;  % Baseline spur level at 100 kHz BW (illustrative)
offsets_check = [1e3, 10e3, 100e3];

% Anchor T_ref magnitude at f_spur for the 100 kHz baseline
wc_ref   = 2 * pi * baseline_bw_Hz;
b_ref    = (1 + sind(PM_deg)) / (1 - sind(PM_deg));
tz_ref   = sqrt(b_ref) / wc_ref;
tp_ref   = 1 / (wc_ref * sqrt(b_ref));
C_ref    = (I_cp * K_vco / (N_mid * wc_ref^2)) * sqrt(b_ref);
s_sp     = 1j * 2 * pi * f_spur_Hz;
Z_sp_ref = (tz_ref * s_sp + 1) / (C_ref * s_sp * (tp_ref * s_sp + 1));
G_sp_ref = (I_cp * K_vco / N_mid) * (Z_sp_ref / s_sp);
Tref_baseline_spur = abs(N_mid * (G_sp_ref / (1 + G_sp_ref)));

res      = struct();
L_all    = cell(1, 3);
tc_all   = cell(1, 3);
fres_all = cell(1, 3);
S_out_all = cell(1, 3);
ffit_all  = cell(1, 3);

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

    idx_c    = t >= t_ramp_start_s;
    t_c      = t(idx_c) - t_ramp_start_s;
    f_c      = f_vco(idx_c);
    f_fit    = polyval(polyfit(t_c, f_c, 1), t_c);
    f_res_Hz = f_c - f_fit;
    rms_ramp_kHz = rms(f_res_Hz) / 1e3;

    % Usable blanked window (profile-defined usable_after_s, own straight-line fit)
    idx_ss     = t_c >= t_usable_after_s;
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

    % Spur magnitude shaped relative to the configured baseline loop bandwidth at f_spur_Hz
    Z_sp      = (tau_z * s_sp + 1) / (C_tot * s_sp * (tau_p * s_sp + 1));
    G_sp      = (I_cp * K_vco / N_mid) * (Z_sp / s_sp);
    Tref_spur = abs(N_mid * (G_sp / (1 + G_sp)));
    spur_dBc  = spur_baseline_dBc + 20 * log10(Tref_spur / Tref_baseline_spur);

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
    S_out_all{k} = S_out;
    ffit_all{k}  = f_fit;

    if abs(f_BW-baseline_bw_Hz)<1e-9
        t_export      = linspace(0, T_chirp_s, round(T_chirp_s*phase_export_fs_Hz)+1)';
        f_fit_export  = interp1(t_c, f_fit,    t_export, 'linear', 'extrap');
        f_res_export  = interp1(t_c, f_res_Hz, t_export, 'linear', 'extrap');
        f_act_export  = f_fit_export + f_res_export;
        f_cmd_export  = f_start_Hz + (f_stop_Hz - f_start_Hz) .* (t_export / T_chirp_s);
        f_err_command = f_act_export - f_cmd_export;
        phi_command_rad = 2*pi*cumtrapz(t_export, f_err_command);
        phi_ramp_rad = phi_command_rad;
        usable_flag  = double(t_export >= t_usable_after_s);

        S_out_baseline    = S_out;
        spur_baseline_out = spur_dBc;
        res_baseline      = res(k);
    end
end

%% 2. Synthesize Slow-Time Pulse Phase Jitter from the shared operating profile
PRF_Hz  = profile.sar.prf_Hz;
v_plat  = profile.sar.platform_speed_mps;
L_ap_m  = profile.sar.aperture_length_m;
N_az    = round(PRF_Hz * L_ap_m / v_plat);   % 2000 pulses = 4 s of flight, 4 cm between pulses
t_slow  = (0:N_az-1)' / PRF_Hz;              % physically consistent timeline (was 128 pulses = 312 m/s)
dx_pulse_m = v_plat / PRF_Hz;                % 0.04 m  (<= lambda/4 = 5.6 cm at L-band)

df_s    = PRF_Hz / N_az;
f_bins  = (df_s : df_s : PRF_Hz/2)';
S_bins  = interp1(log10(f_off), S_out_baseline, log10(f_bins), 'linear', 'extrap');
S_bins(f_bins < f_off(1)) = S_out_baseline(1);   % PSD grid starts at 100 Hz: hold flat below it (in-band PLL noise)
S_bins  = max(S_bins, 0);                    % never let extrapolation go negative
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
plot(ax1, [f_spur_Hz/1e3, f_spur_Hz/1e3], [-135, spur_baseline_out], ...
    'Color', [0.15 0.15 0.15], 'LineWidth', 1.4, 'HandleVisibility', 'off');
plot(ax1, f_spur_Hz/1e3, spur_baseline_out, '^', 'MarkerSize', 7.5, ...
    'MarkerFaceColor', c_100, 'MarkerEdgeColor', [0.1 0.1 0.1], 'HandleVisibility', 'off');
text(ax1, 130, -61, sprintf('\\Sigma\\Delta Spur\n%.0f dBc @ 80 kHz\n(illustrative)', spur_baseline_out), ...
    'FontSize', 8, 'Color', [0.2 0.2 0.2], 'VerticalAlignment', 'middle');

% Subtle physics annotations
text(ax1, 8, -89.5, 'VCO bump', 'FontSize', 7.8, 'Color', c_25, ...
    'HorizontalAlignment', 'center', 'FontWeight', 'bold');
text(ax1, 1100, -87.5, 'Rising \Sigma\Delta noise', 'FontSize', 7.8, 'Color', c_500, ...
    'HorizontalAlignment', 'center', 'FontWeight', 'bold');

xlabel(ax1, 'Offset Frequency (kHz)', 'FontWeight', 'bold');
ylabel(ax1, 'Phase Noise / Spur (dBc/Hz  |  dBc)', 'FontWeight', 'bold');
title(ax1, '1. Closed-Loop Phase Noise & \Sigma\Delta Spur', 'FontSize', 10.5);
legend(ax1, {sprintf('%.0f kHz BW',bw_list(1)/1e3), ...
    sprintf('%.0f kHz BW (Baseline)',baseline_bw_Hz/1e3), ...
    sprintf('%.0f kHz BW',bw_list(3)/1e3)}, ...
    'Location', 'southwest', 'Box', 'off', 'FontSize', 8.3);

% --- Panel 2: Ramp Tracking Error + Refit Usable-Window Inset ---
ax2 = nexttile(tl, 2);
hold(ax2, 'on');
patch(ax2, [0 t_usable_after_s*1e3 t_usable_after_s*1e3 0], [-120 -120 120 120], [0.90 0.90 0.92], ...
    'EdgeColor', 'none', 'FaceAlpha', 0.85, 'HandleVisibility', 'off');
for k = 1:3
    plot(ax2, tc_all{k}*1e3, fres_all{k}/1e3, 'Color', cols{k}, 'LineWidth', lws(k));
end
yline(ax2, 0, ':k', 'Alpha', 0.45, 'HandleVisibility', 'off');
xlim(ax2, [0, T_chirp_s*1e3]);
ylim(ax2, [-120, 120]);
set(ax2, 'Box', 'off', 'GridLineStyle', ':', 'GridAlpha', 0.35, ...
    'TickDir', 'out', 'FontSize', 9.5);
grid(ax2, 'on');

min_25_kHz = min(fres_all{1}) / 1e3;
text(ax2, 0.07, -104, sprintf('\\leftarrow 25 kHz dip: %.0f kHz (blanked)', min_25_kHz), ...
    'FontSize', 7.4, 'Color', c_25, 'FontWeight', 'bold');
text(ax2, t_usable_after_s*1e3/2, 102, sprintf('0-%.0f\\newline\\mus', t_usable_after_s*1e6), 'FontSize', 6.8, ...
    'Color', [0.35 0.35 0.35], 'HorizontalAlignment', 'center');

xlabel(ax2, 'Chirp Time (ms)', 'FontWeight', 'bold');
ylabel(ax2, 'Frequency Error (kHz)', 'FontWeight', 'bold');
title(ax2, '2. Ramp Error (Usable Window Zoomed)', 'FontSize', 10.5);
legend(ax2, {sprintf('%.0f kHz BW',bw_list(1)/1e3), ...
    sprintf('%.0f kHz BW',bw_list(2)/1e3), ...
    sprintf('%.0f kHz BW',bw_list(3)/1e3)}, ...
    'Location', 'southeast', 'Box', 'off', 'FontSize', 8.2);

% Clean zoomed inset in open upper-right space (refit after usable_after_s, in Hz)
p2 = ax2.Position;
ax_in = axes('Position', [p2(1)+0.46*p2(3), p2(2)+0.48*p2(4), 0.49*p2(3), 0.36*p2(4)]);
hold(ax_in, 'on');
idx_in2  = tc_all{2} >= t_usable_after_s;
idx_in3  = tc_all{3} >= t_usable_after_s;
t_in2    = tc_all{2}(idx_in2);
t_in3    = tc_all{3}(idx_in3);
f_in2_Hz = fres_all{2}(idx_in2) - polyval(polyfit(t_in2, fres_all{2}(idx_in2), 1), t_in2);
f_in3_Hz = fres_all{3}(idx_in3) - polyval(polyfit(t_in3, fres_all{3}(idx_in3), 1), t_in3);
plot(ax_in, t_in2*1e3, f_in2_Hz, 'Color', c_100, 'LineWidth', 1.4);
plot(ax_in, t_in3*1e3, f_in3_Hz, 'Color', c_500, 'LineWidth', 1.1);
yline(ax_in, 0, ':k', 'Alpha', 0.4);
ymax_in = max([abs(f_in2_Hz); abs(f_in3_Hz); 0.1]) * 1.25;
ylim(ax_in, [-ymax_in, ymax_in]);
xlim(ax_in, [t_usable_after_s*1e3, T_chirp_s*1e3]);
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

xlabel(ax3, sprintf('Pulse Index (PRF = %.0f Hz)', PRF_Hz), 'FontWeight', 'bold');
ylabel(ax3, 'Phase Jitter (deg)', 'FontWeight', 'bold');
title(ax3, sprintf('3. Slow-Time Jitter (%.0f kHz Baseline)',baseline_bw_Hz/1e3), 'FontSize', 10.5);

title(tl, 'Step 8 (V2): PLL Loop-Bandwidth Trade-Off & Slow-Time Phase Jitter', ...
    'FontSize', 13, 'FontWeight', 'bold');

exportgraphics(fig, fullfile(res_dir, 'step8_phase_noise_tradeoff.png'), 'Resolution', 180);

%% 4. Display Summary Table
T_step8 = struct2table(res);
disp('=== Step 8 (V2): Loop-Bandwidth Trade-Off & SAR KPI Preview ===');
disp(T_step8);
fprintf('Slow-time jitter (N=%d, PRF=%d Hz, BW=%.1f-%.1f Hz): RMS = %.4f deg (%.4e rad) | PSD theory = %.4f deg\n', ...
    N_az, PRF_Hz, f_bins(1), f_bins(end), pulse_rms_deg, pulse_rms_rad, nyq_theory_deg);

%% 5. Restore configured baseline Loop Filter & Export CSVs / MAT / JSON
wc = 2 * pi * baseline_bw_Hz; b = (1 + sind(PM_deg)) / (1 - sind(PM_deg));
C_tot = (I_cp * K_vco / (N_mid * wc^2)) * sqrt(b);
set_param('pll_chirp/Loop_Filter', 'Numerator', mat2str([sqrt(b)/wc, 1]), ...
    'Denominator', mat2str([C_tot/(wc*sqrt(b)), C_tot, 0]));
save_system('pll_chirp');

T_export = table(t_export, f_cmd_export, f_act_export, f_err_command, ...
    phi_command_rad, f_res_export, usable_flag, ...
    'VariableNames', {'time_s', 'ideal_freq_Hz', 'actual_freq_Hz', ...
                      'freq_err_Hz', 'phase_err_rad', 'fit_residual_Hz', 'usable_flag'});
writetable(T_export, fullfile(data_dir, 'chirp_phase_error.csv'));

T_pulse = table((1:N_az)', t_slow, phi_pulse_rad, phi_pulse_deg, ...
    'VariableNames', {'pulse_idx', 'slow_time_s', 'phase_err_rad', 'phase_err_deg'});
writetable(T_pulse, fullfile(data_dir, 'pulse_phase_jitter.csv'));

ss_exp     = usable_flag == 1;
phi_ss_deg = rad2deg(rms(phi_command_rad(ss_exp) - mean(phi_command_rad(ss_exp))));
fprintf('Exported commanded-ramp phase error (%d rows, %d cols) | Full RMS = %.3f deg | Usable-window phase RMS = %.4f deg\n', ...
    height(T_export), width(T_export), rad2deg(rms(phi_command_rad)), phi_ss_deg);
fprintf('Exported pulse_phase_jitter.csv (%d pulses @ %d Hz PRF, %.0f m/s -> %.0f m aperture)\n', ...
    N_az, PRF_Hz, v_plat, dx_pulse_m * N_az);

% Same-schema exports for the non-baseline loop settings (needed by PLL replay).
% Same random phases are used so the bandwidth cases are directly comparable.
nonbaseline_idx = setdiff(1:numel(bw_list),baseline_idx,'stable');
for jj = 1:numel(nonbaseline_idx)
    kk = nonbaseline_idx(jj);
    tag = sprintf('%gk',bw_list(kk)/1e3);
    S_k  = interp1(log10(f_off), S_out_all{kk}, log10(f_bins), 'linear', 'extrap');
    S_k(f_bins < f_off(1)) = S_out_all{kk}(1);  S_k = max(S_k, 0);
    a_k  = sqrt(2 * S_k * df_s);
    ph_k = zeros(N_az, 1);
    for m = 1:length(f_bins)
        ph_k = ph_k + a_k(m) * cos(2 * pi * f_bins(m) * t_slow + rand_ph(m));
    end
    writetable(table((1:N_az)', t_slow, ph_k, rad2deg(ph_k), 'VariableNames', ...
        {'pulse_idx', 'slow_time_s', 'phase_err_rad', 'phase_err_deg'}), ...
        fullfile(data_dir, ['pulse_phase_jitter_' tag '.csv']));
    f_res_k = interp1(tc_all{kk}, fres_all{kk}, t_export, 'linear', 'extrap');
    f_fit_k = interp1(tc_all{kk}, ffit_all{kk}, t_export, 'linear', 'extrap');
    f_act_k = f_fit_k + f_res_k;
    f_cmd_k = f_start_Hz + (f_stop_Hz - f_start_Hz) .* (t_export / T_chirp_s);
    f_err_k = f_act_k - f_cmd_k;
    phi_cmd_k = 2*pi*cumtrapz(t_export, f_err_k);
    writetable(table(t_export, f_cmd_k, f_act_k, f_err_k, phi_cmd_k, f_res_k, usable_flag, ...
        'VariableNames', {'time_s', 'ideal_freq_Hz', 'actual_freq_Hz', 'freq_err_Hz', ...
                          'phase_err_rad', 'fit_residual_Hz', 'usable_flag'}), ...
        fullfile(data_dir, ['chirp_phase_error_' tag '.csv']));
    fprintf('Exported chirp_phase_error_%s.csv and pulse_phase_jitter_%s.csv\n', tag, tag);
end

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
    'baseline_bw_kHz',       baseline_bw_Hz/1e3, ...
    'full_ramp_err_kHz',     round(res_baseline.FullErr_kHz, 4), ...
    'usable_ramp_err_kHz',   round(res_baseline.UsableErr_kHz, 6), ...
    'pn_1kHz_dBc_Hz',        round(res_baseline.PN_1kHz_dBc, 2), ...
    'pn_10kHz_dBc_Hz',       round(res_baseline.PN_10kHz_dBc, 2), ...
    'pn_100kHz_dBc_Hz',      round(res_baseline.PN_100kHz_dBc, 2), ...
    'int_phase_deg',         round(res_baseline.IntPhi_deg, 4), ...
    'paired_echo_floor_dBc', round(res_baseline.PairedEcho_dBc, 2), ...
    'usable_qpe_deg',        round(res_baseline.UsableQPE_deg, 6), ...
    'sd_spur_freq_kHz',      f_spur_Hz / 1e3, ...
    'sd_spur_baseline_dBc',      round(spur_baseline_out, 2), ...
    'start_frequency_Hz',    f_start_Hz, ...
    'stop_frequency_Hz',     f_stop_Hz, ...
    'center_frequency_Hz',   (f_start_Hz + f_stop_Hz)/2, ...
    'bandwidth_Hz',          f_stop_Hz - f_start_Hz, ...
    'chirp_duration_s',      T_chirp_s, ...
    'chirp_duty_fraction',   T_chirp_s * PRF_Hz, ...
    'prf_Hz',                PRF_Hz, ...
    'n_pulses_jitter',       N_az, ...
    'platform_speed_mps',    v_plat, ...
    'aperture_m',            L_ap_m, ...
    'pulse_spacing_m',       dx_pulse_m, ...
    'slow_time_rms_deg',     round(pulse_rms_deg, 4), ...
    'chirp_csv_rows',        height(T_export), ...
    'chirp_phase_reference', 'commanded_linear_ramp', ...
    'chirp_csv_usable_pct',  round(100 * mean(usable_flag), 2), ...
    'usable_after_s',       t_usable_after_s, ...
    'reference_frequency_Hz', profile.sar.reference_frequency_Hz, ...
    'ramp_start_delay_s',   t_ramp_start_s, ...
    'phase_error_export_sample_rate_Sps', phase_export_fs_Hz);

fid = fopen(json_path, 'w');
fwrite(fid, jsonencode(summary, 'PrettyPrint', true));
fclose(fid);
fprintf('Updated data/rf_system_summary.json (summary.pll)\n');