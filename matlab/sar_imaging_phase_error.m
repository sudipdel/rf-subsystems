%% Upgrade 4 (V2): L-Band SAR Imaging, IEEE KPIs & Blind PGA vs. IMU MoComp
%   1. Reads V2 6-col data/chirp_phase_error.csv by column name (fixes col 3->5 shift)
%      and real slow-time data/pulse_phase_jitter.csv (ends ~1,170x compression).
%   2. Computes standard SAR KPIs (-3 dB resolution, PSLR, ISLR) unwindowed vs. Hamming
%      using pchip magnitude interpolation (immune to carrier-phase ringing).
%   3. Novelty 2: 3-way autofocus comparison (Uncorrected vs. IMU-only MoComp vs. Blind PGA)
%      on a 3-target scene with a light thermal noise floor.
clear; clc; close all;
rng(7);

[~, cur_dir] = fileparts(pwd);
base_dir = pwd;
if strcmp(cur_dir, 'matlab'), base_dir = fileparts(pwd); end
data_dir = fullfile(base_dir, 'data');
res_dir  = fullfile(base_dir, 'results');
if ~exist(res_dir, 'dir'), mkdir(res_dir); end

%% 1. Load Phase 2 Data Contracts (by column name)
chirp_tbl = readtable(fullfile(data_dir, 'chirp_phase_error.csv'));
t_csv     = chirp_tbl.time_s;
phi_full  = chirp_tbl.phase_err_rad - mean(chirp_tbl.phase_err_rad);
ss_mask   = (chirp_tbl.usable_flag == 1);
t_ss      = t_csv(ss_mask);
f_err_ss  = chirp_tbl.freq_err_Hz(ss_mask);
f_err_ss  = f_err_ss - polyval(polyfit(t_ss, f_err_ss, 1), t_ss);
phi_ss    = 2 * pi * cumtrapz(t_ss, f_err_ss);
phi_ss    = phi_ss - mean(phi_ss);

pulse_tbl    = readtable(fullfile(data_dir, 'pulse_phase_jitter.csv'));
phi_slow_pll = pulse_tbl.phase_err_rad - mean(pulse_tbl.phase_err_rad); % 128 pulses @ 500 Hz

fprintf('Loaded chirp_phase_error.csv (%d rows, 6 cols) | Full=%.3f deg | Usable=%.4f deg\n', ...
    height(chirp_tbl), rad2deg(rms(phi_full)), rad2deg(rms(phi_ss)));
fprintf('Loaded pulse_phase_jitter.csv (%d pulses @ 500 Hz) | Slow-time RMS=%.4f deg\n', ...
    height(pulse_tbl), rad2deg(rms(phi_slow_pll)));

%% 2. L-Band SAR Geometry & 3-Target Scene (1.25 - 1.45 GHz)
c      = 3e8;
fc     = 1.35e9;            % lambda = 0.222 m
B      = 200e6;             % Theoretical range res ~ 0.75 m
fs     = 300e6;
N_rg   = 256;
N_az   = height(pulse_tbl); % 128 pulses
T_p    = N_rg / fs;
Kr     = B / T_p;

t_fast  = linspace(-0.5, 0.5, N_rg) * T_p;
R_ref   = 500;
r_axis  = R_ref + (t_fast * c / 2);
x_plat  = linspace(-40, 40, N_az); % 80 m aperture (dx = 0.63 m)
az_norm = linspace(-1, 1, N_az)';

% 3 Point Targets: [Range_m, Azimuth_m, Amplitude]
targets = [485, -12, 0.65;
           500,   0, 1.00;
           515,  12, 0.75];

% Fast-time residual (refit usable chirp) + REAL slow-time PLL jitter
phi_fast_nom = interp1(linspace(t_fast(1), t_fast(end), length(phi_ss)), phi_ss, t_fast, 'linear', 0);

% Realistic drone wind-gust motion phase error (slow-time, radians)
phi_motion_true = 2.6 * (az_norm.^2 - mean(az_norm.^2)) ...
                + 0.85 * sin(2.5 * pi * az_norm) ...
                + 0.35 * sin(5.0 * pi * az_norm + 0.4);
phi_motion_true = phi_motion_true - mean(phi_motion_true);

% IMU-only MoComp removes ~75% of motion error (leaves realistic bias/drift residual)
phi_imu_resid = 0.25 * phi_motion_true + 0.18 * (az_norm.^2 - mean(az_norm.^2));
phi_imu_resid = phi_imu_resid - mean(phi_imu_resid);

%% 3. Synthesize Raw SAR Echoes (+ light thermal noise floor)
raw_pll    = zeros(N_az, N_rg);
raw_uncorr = zeros(N_az, N_rg);
raw_imu    = zeros(N_az, N_rg);

for m = 1:N_az
    for k = 1:size(targets, 1)
        R_k  = sqrt(targets(k, 1)^2 + (x_plat(m) - targets(k, 2))^2);
        tau  = 2 * (R_k - R_ref) / c;
        t_sh = t_fast - tau;
        win  = abs(t_sh) <= T_p * 0.45;
        echo = targets(k, 3) * win .* exp(1j * pi * Kr * t_sh.^2) .* exp(-1j * 4 * pi * fc * R_k / c);

        raw_pll(m, :)    = raw_pll(m, :)    + echo .* exp(1j * (phi_fast_nom + phi_slow_pll(m)));
        raw_uncorr(m, :) = raw_uncorr(m, :) + echo .* exp(1j * (phi_fast_nom + phi_slow_pll(m) + phi_motion_true(m)));
        raw_imu(m, :)    = raw_imu(m, :)    + echo .* exp(1j * (phi_fast_nom + phi_slow_pll(m) + phi_imu_resid(m)));
    end
end

noise_sig = 0.018;
noise = (noise_sig / sqrt(2)) * (randn(N_az, N_rg) + 1j * randn(N_az, N_rg));
raw_pll    = raw_pll + noise;
raw_uncorr = raw_uncorr + noise;
raw_imu    = raw_imu + noise;

%% 4. Range Compression (Unwindowed & Hamming)
ref_chirp = exp(1j * pi * Kr * t_fast.^2);
rc_pll_u  = range_compress(raw_pll,    ref_chirp, false);
rc_pll_h  = range_compress(raw_pll,    ref_chirp, true);
rc_uncorr = range_compress(raw_uncorr, ref_chirp, true);
rc_imu    = range_compress(raw_imu,    ref_chirp, true);

%% 5. Novelty 2: Blind Phase Gradient Autofocus (PGA)
[rc_pga, phi_pga_est] = run_blind_pga(rc_uncorr, r_axis, x_plat, fc, c, 4);

phi_true_detrend = detrend(phi_motion_true);
phi_est_detrend  = detrend(phi_pga_est);
pga_resid_rad    = rms(phi_true_detrend - phi_est_detrend);

%% 6. Azimuth Compression (Unwindowed vs. Hamming)
img_pll_u  = az_compress(rc_pll_u,  r_axis, x_plat, fc, c, false);
img_pll_h  = az_compress(rc_pll_h,  r_axis, x_plat, fc, c, true);
img_uncorr = az_compress(rc_uncorr, r_axis, x_plat, fc, c, true);
img_imu    = az_compress(rc_imu,    r_axis, x_plat, fc, c, true);
img_pga    = az_compress(rc_pga,    r_axis, x_plat, fc, c, true);

ctr_mask = (abs(x_plat') <= 5) & (abs(r_axis - 500) <= 5);
[pk_ref, lin_idx] = max(abs(img_pll_h) .* ctr_mask, [], 'all', 'linear');
[pk_az, pk_rg] = ind2sub(size(img_pll_h), lin_idx);

%% 7. Standard IEEE SAR KPIs (8x pchip Magnitude Interpolation)
[res_rg_u, pslr_rg_u, islr_rg_u] = measure_irf(img_pll_u(pk_az, :), r_axis, 8);
[res_rg_h, pslr_rg_h, islr_rg_h] = measure_irf(img_pll_h(pk_az, :), r_axis, 8);
[res_az_u, pslr_az_u, islr_az_u] = measure_irf(img_pll_u(:, pk_rg), x_plat, 8);
[res_az_h, pslr_az_h, islr_az_h] = measure_irf(img_pll_h(:, pk_rg), x_plat, 8);

[res_az_unc, pslr_unc, islr_unc] = measure_irf(img_uncorr(:, pk_rg), x_plat, 8);
[res_az_imu, pslr_imu, islr_imu] = measure_irf(img_imu(:, pk_rg),    x_plat, 8);
[res_az_pga, pslr_pga, islr_pga] = measure_irf(img_pga(:, pk_rg),    x_plat, 8);

fprintf('\n=== Phase 4 (V2): IEEE SAR KPIs (Center Target [%.2f m, %.2f m]) ===\n', ...
    r_axis(pk_rg), x_plat(pk_az));
fprintf('Range   | Unwin: res=%.3f m, PSLR=%.1f dB, ISLR=%.1f dB | Hamm: res=%.3f m, PSLR=%.1f dB, ISLR=%.1f dB\n', ...
    res_rg_u, pslr_rg_u, islr_rg_u, res_rg_h, pslr_rg_h, islr_rg_h);
fprintf('Azimuth | Unwin: res=%.3f m, PSLR=%.1f dB, ISLR=%.1f dB | Hamm: res=%.3f m, PSLR=%.1f dB, ISLR=%.1f dB\n', ...
    res_az_u, pslr_az_u, islr_az_u, res_az_h, pslr_az_h, islr_az_h);
fprintf('3-Way Azimuth (Hamming) | Uncorr: res=%.3f m, PSLR=%.1f dB | IMU: res=%.3f m, PSLR=%.1f dB | PGA: res=%.3f m, PSLR=%.1f dB\n', ...
    res_az_unc, pslr_unc, res_az_imu, pslr_imu, res_az_pga, pslr_pga);
fprintf('Blind PGA phase-error residual vs. ground truth: %.3f rad (%.1f deg RMS)\n', ...
    pga_resid_rad, rad2deg(pga_resid_rad));

%% 8. Publication-Grade 2x3 Figure
db_pll_h  = 20 * log10(abs(img_pll_h)  / pk_ref + 1e-6);
db_pll_u  = 20 * log10(abs(img_pll_u)  / max(abs(img_pll_u(pk_az, pk_rg)), 1e-6) + 1e-6);
db_uncorr = 20 * log10(abs(img_uncorr) / pk_ref + 1e-6);
db_imu    = 20 * log10(abs(img_imu)    / pk_ref + 1e-6);
db_pga    = 20 * log10(abs(img_pga)    / pk_ref + 1e-6);

c_blue = [0.16, 0.44, 0.72];
c_org  = [0.85, 0.37, 0.01];
c_red  = [0.80, 0.22, 0.18];
c_teal = [0.08, 0.56, 0.47];

fig = figure('Color', 'w', 'Position', [40 40 1440 760]);
tl  = tiledlayout(fig, 2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');

% Shared helper settings for crisp, readable 2D SAR panels
clim_2d = [-32 0];
xl_2d   = [478 522];
yl_2d   = [-18 18];
titles_2d = {'1. Clean + Real PLL Jitter', ...
    '2. Wind-Gust Motion Error (Smeared)', ...
    '3. Blind PGA Restored (4 Iterations)'};
badges_2d = {sprintf('Clean  |  Az PSLR: %.1f dB', pslr_az_h), ...
    sprintf('Uncorr  |  Az PSLR: %.1f dB', pslr_unc), ...
    sprintf('PGA  |  Az PSLR: %.1f dB', pslr_pga)};
imgs_2d   = {db_pll_h, db_uncorr, db_pga};

for p = 1:3
    ax_p = nexttile(tl, p);
    imagesc(ax_p, r_axis, x_plat, imgs_2d{p}, clim_2d);
    axis(ax_p, 'xy'); colormap(ax_p, 'turbo');
    hold(ax_p, 'on');
    plot(ax_p, targets(:,1), targets(:,2), 'wo', 'MarkerSize', 14, 'LineWidth', 1.1);
    for kt = 1:size(targets, 1)
        text(ax_p, targets(kt,1)+1.8, targets(kt,2), sprintf('T%d', kt), ...
            'Color', 'w', 'FontSize', 7.5, 'FontWeight', 'bold');
    end
    text(ax_p, 0.03, 0.94, badges_2d{p}, 'Units', 'normalized', ...
        'Color', 'w', 'FontSize', 8.0, 'FontWeight', 'bold', ...
        'VerticalAlignment', 'top', 'BackgroundColor', [0 0 0 0.55], 'Margin', 2.5);
    xlim(ax_p, xl_2d); ylim(ax_p, yl_2d);
    xlabel(ax_p, 'Slant Range (m)', 'FontWeight', 'bold');
    if p == 1, ylabel(ax_p, 'Azimuth (m)', 'FontWeight', 'bold'); end
    title(ax_p, titles_2d{p}, 'FontSize', 10.2);
    if p == 3
        cb = colorbar(ax_p); cb.Label.String = 'Amplitude (dB)';
    end
end

ax4 = nexttile(tl, 4); hold(ax4, 'on');
plot(ax4, r_axis, db_pll_u(pk_az, :), '--', 'Color', c_blue, 'LineWidth', 1.4);
plot(ax4, r_axis, db_pll_h(pk_az, :), '-',  'Color', c_org,  'LineWidth', 1.8);
yline(ax4, -3, ':k', 'Alpha', 0.45, 'HandleVisibility', 'off');
xlim(ax4, [492 508]); ylim(ax4, [-45 2]); grid(ax4, 'on');
xlabel(ax4, 'Slant Range (m)', 'FontWeight', 'bold'); ylabel(ax4, 'Amplitude (dB)', 'FontWeight', 'bold');
title(ax4, sprintf('4. Range Cut (PSLR: %.1f vs %.1f dB)', pslr_rg_u, pslr_rg_h));
legend(ax4, {sprintf('Unwin (%.2f m)', res_rg_u), sprintf('Hamming (%.2f m)', res_rg_h)}, ...
    'Location', 'northeast', 'Box', 'off', 'FontSize', 8.0);

ax5 = nexttile(tl, 5); hold(ax5, 'on');
plot(ax5, x_plat, db_pll_h(:, pk_rg),  'k:',  'LineWidth', 1.6);
plot(ax5, x_plat, db_uncorr(:, pk_rg), '-',   'Color', c_red,  'LineWidth', 1.3);
plot(ax5, x_plat, db_imu(:, pk_rg),    '--',  'Color', c_blue, 'LineWidth', 1.4);
plot(ax5, x_plat, db_pga(:, pk_rg),    '-',   'Color', c_teal, 'LineWidth', 1.9);
xlim(ax5, [-20 20]); ylim(ax5, [-45 2]); grid(ax5, 'on');
xlabel(ax5, 'Azimuth Cross-Range (m)', 'FontWeight', 'bold'); ylabel(ax5, 'Amplitude (dB)', 'FontWeight', 'bold');
title(ax5, '5. 3-Way Autofocus Comparison (Hamming)');
legend(ax5, {'Clean Ref', 'Uncorrected', 'IMU MoComp', 'Blind PGA'}, ...
    'Location', 'northeast', 'Box', 'off', 'FontSize', 7.8);

ax6 = nexttile(tl, 6); hold(ax6, 'on');
plot(ax6, 1:N_az, phi_true_detrend, 'Color', c_red,  'LineWidth', 1.8);
plot(ax6, 1:N_az, phi_est_detrend,  '--', 'Color', c_teal, 'LineWidth', 1.8);
xlim(ax6, [1 N_az]); grid(ax6, 'on');
xlabel(ax6, 'Pulse Index (PRF = 500 Hz)', 'FontWeight', 'bold');
ylabel(ax6, 'Detrended Phase Error (rad)', 'FontWeight', 'bold');
title(ax6, sprintf('6. PGA Tracking (RMS Err = %.2f rad)', pga_resid_rad));
legend(ax6, {'Injected Wind Gust', 'Blind PGA Estimate'}, ...
    'Location', 'best', 'Box', 'off', 'FontSize', 8.0);

title(tl, 'Upgrade 4 (V2): Real PLL Jitter, IEEE SAR KPIs & Blind PGA vs. IMU MoComp', ...
    'FontSize', 13, 'FontWeight', 'bold');
exportgraphics(fig, fullfile(res_dir, 'upgrade4_sar_imaging.png'), 'Resolution', 180);

%% 9. Update Single Source of Truth JSON
json_path = fullfile(data_dir, 'rf_system_summary.json');
summary   = jsondecode(fileread(json_path));
summary.sar_imaging = struct( ...
    'n_az_pulses',           N_az, ...
    'pll_slow_time_rms_deg', round(rad2deg(rms(phi_slow_pll)), 4), ...
    'res_rg_unwin_m',        round(res_rg_u, 3), ...
    'res_rg_hamm_m',         round(res_rg_h, 3), ...
    'pslr_rg_unwin_dB',      round(pslr_rg_u, 2), ...
    'pslr_rg_hamm_dB',       round(pslr_rg_h, 2), ...
    'islr_rg_unwin_dB',      round(islr_rg_u, 2), ...
    'islr_rg_hamm_dB',       round(islr_rg_h, 2), ...
    'res_az_unwin_m',        round(res_az_u, 3), ...
    'res_az_hamm_m',         round(res_az_h, 3), ...
    'pslr_az_unwin_dB',      round(pslr_az_u, 2), ...
    'pslr_az_hamm_dB',       round(pslr_az_h, 2), ...
    'pslr_uncorr_dB',        round(pslr_unc, 2), ...
    'pslr_imu_dB',           round(pslr_imu, 2), ...
    'pslr_pga_dB',           round(pslr_pga, 2), ...
    'res_az_uncorr_m',       round(res_az_unc, 3), ...
    'res_az_pga_m',          round(res_az_pga, 3), ...
    'pga_resid_rms_rad',     round(pga_resid_rad, 3));

fid = fopen(json_path, 'w');
fwrite(fid, jsonencode(summary, 'PrettyPrint', true));
fclose(fid);
fprintf('Updated data/rf_system_summary.json (summary.sar_imaging)\n');

%% Local Functions
function rc = range_compress(raw, ref_chirp, use_hamming)
    [N_az, N_rg] = size(raw);
    Nfft_rg = 2^nextpow2(2 * N_rg - 1);
    w = ones(1, N_rg);
    if use_hamming, w = hamming(N_rg).'; end
    H_rg = conj(fft(ref_chirp .* w, Nfft_rg));
    rc = zeros(N_az, N_rg);
    half_rg = floor(N_rg / 2);
    for m = 1:N_az
        cc_rg = ifft(fft(raw(m, :), Nfft_rg) .* H_rg);
        rc(m, :) = [cc_rg(end - half_rg + 1 : end), cc_rg(1 : N_rg - half_rg)];
    end
end

function img = az_compress(rc, r_axis, x_plat, fc, c, use_hamming)
    [N_az, N_rg] = size(rc);
    Nfft_az = 2^nextpow2(2 * N_az - 1);
    w = ones(N_az, 1);
    if use_hamming, w = hamming(N_az); end
    img = zeros(N_az, N_rg);
    half_az = floor(N_az / 2);
    for r = 1:N_rg
        az_ref = exp(-1j * 4 * pi * fc * sqrt(r_axis(r)^2 + x_plat.^2).' / c) .* w;
        cc_az  = ifft(fft(rc(:, r), Nfft_az) .* conj(fft(az_ref, Nfft_az)));
        img(:, r) = [cc_az(end - half_az + 1 : end); cc_az(1 : N_az - half_az)];
    end
end

function [rc_out, phi_total] = run_blind_pga(rc_in, r_axis, x_plat, fc, c, n_iter)
    [N_az, ~] = size(rc_in);
    rc_out = rc_in;
    phi_total = zeros(N_az, 1);
    win_widths = [32, 22, 14, 10];

    rg_energy = sum(abs(rc_in).^2, 1);
    [~, r_idx] = max(rg_energy);
    az_ref_c = exp(-1j * 4 * pi * fc * sqrt(r_axis(r_idx)^2 + x_plat.^2).' / c);

    for it = 1:n_iter
        g = fftshift(fft(rc_out(:, r_idx) .* conj(az_ref_c), N_az));
        [~, pk_i] = max(abs(g));
        g_ctr = circshift(g, round(N_az/2) + 1 - pk_i);

        W = min(win_widths(min(it, numel(win_widths))), N_az);
        w_mask = zeros(N_az, 1);
        ctr = round(N_az/2) + 1;
        i1 = max(1, ctr - floor(W/2));
        i2 = min(N_az, ctr + floor(W/2));
        w_mask(i1:i2) = hamming(i2 - i1 + 1);
        g_win = g_ctr .* w_mask;

        G = ifft(ifftshift(g_win));
        dphi = angle(conj(G(1:end-1)) .* G(2:end));
        phi_est = [0; cumsum(dphi)];
        phi_est = detrend(phi_est);

        rc_out = rc_out .* exp(-1j * phi_est);
        phi_total = phi_total + phi_est;
    end
end

function [res_3dB_m, pslr_dB, islr_dB] = measure_irf(sig_1d, axis_m, os)
    axis_m  = axis_m(:);
    N_os    = length(axis_m) * os;
    axis_os = linspace(axis_m(1), axis_m(end), N_os)';
    y       = interp1(axis_m, abs(sig_1d(:)), axis_os, 'pchip'); % magnitude only, no phase ringing

    [pk, ipk] = max(y);
    ydB = 20 * log10(y / pk + 1e-12);

    % -3 dB mainlobe width
    l_idx = find(ydB(1:ipk) <= -3, 1, 'last');
    r_idx = ipk - 1 + find(ydB(ipk:end) <= -3, 1, 'first');
    if isempty(l_idx) || isempty(r_idx)
        res_3dB_m = NaN;
    else
        res_3dB_m = axis_os(r_idx) - axis_os(l_idx);
    end

    % First-null mainlobe mask: walk outward from peak to first local minimum below -6 dB
    nl = 1;
    for i = ipk-1:-1:2
        if ydB(i) < -6 && y(i) <= y(i-1) && y(i) <= y(i+1)
            nl = i; break;
        end
    end
    nr = N_os;
    for i = ipk+1:N_os-1
        if ydB(i) < -6 && y(i) <= y(i-1) && y(i) <= y(i+1)
            nr = i; break;
        end
    end
    main_mask = false(N_os, 1);
    main_mask(nl:nr) = true;

    % Limit sidelobe window to +/-12 m around target to avoid adjacent targets
    local_mask = abs(axis_os - axis_os(ipk)) <= 12;
    sl_mask = local_mask & ~main_mask;
    if any(sl_mask)
        pslr_dB = max(ydB(sl_mask));
        islr_dB = 10 * log10(sum(y(sl_mask).^2) / sum(y(main_mask).^2) + 1e-12);
    else
        pslr_dB = NaN;
        islr_dB = NaN;
    end
end