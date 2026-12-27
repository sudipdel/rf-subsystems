%% Upgrade 4 (V2): L-band SAR imaging, IRF metrics, and autofocus comparison
% This is a simulated point-target SAR scene using profile-defined assumptions.
% Fast-time samples are range-centred complex dechirped beats, NOT raw 200 MHz RF/IF
% samples and NOT the telemetry ADC stream. PLL phase error is coupled as
% epsilon(t-tau_rel)-epsilon(t); slow-time PLL jitter is sampled at the configured PRF.
% PSLR/ISLR use a first-local-minimum mainlobe boundary when available. If a clear
% first minimum is absent, the function uses a documented 2.5x half-3dB-width
% fallback and records that method in rf_system_summary.json. Such fallback values
% must be described as threshold/width-based estimates, not exact first-null metrics.
% Wind-gust motion and IMU residual are synthetic motion inputs, not measured flight data.
clear; clc; close all;
rng(7);

[~, cur_dir] = fileparts(pwd);
base_dir = pwd;
if strcmp(cur_dir, 'matlab'), base_dir = fileparts(pwd); end
data_dir = fullfile(base_dir, 'data');
res_dir  = fullfile(base_dir, 'results');
if ~exist(res_dir, 'dir'), mkdir(res_dir); end

%% 1. Load the commanded-ramp phase-error and slow-time jitter contracts
profile = jsondecode(fileread(fullfile(data_dir,'rf_operating_profile.json')));
summary = jsondecode(fileread(fullfile(data_dir,'rf_system_summary.json')));
chirp_tbl = readtable(fullfile(data_dir,'chirp_phase_error.csv'));
need_chirp = {'time_s','ideal_freq_Hz','actual_freq_Hz','freq_err_Hz','phase_err_rad','usable_flag'};
assert(all(ismember(need_chirp,chirp_tbl.Properties.VariableNames)), ...
    'chirp_phase_error.csv missing required named columns.');
t_err = chirp_tbl.time_s(:);
phi_err_command = chirp_tbl.phase_err_rad(:);
assert(all(isfinite(phi_err_command)) && all(diff(t_err)>0), ...
    'Chirp phase-error CSV contains invalid or unordered samples.');

pulse_tbl = readtable(fullfile(data_dir,'pulse_phase_jitter.csv'));
PRF_Hz = profile.sar.prf_Hz;
v_plat = profile.sar.platform_speed_mps;
L_ap_m = profile.sar.aperture_length_m;
N_expected = round(PRF_Hz*L_ap_m/v_plat);
assert(height(pulse_tbl)==N_expected, ...
    'pulse_phase_jitter.csv length does not match PRF*aperture/platform-speed profile.');
assert(all(ismember({'pulse_idx','slow_time_s','phase_err_rad'},pulse_tbl.Properties.VariableNames)), ...
    'pulse_phase_jitter.csv missing required columns.');
phi_slow_pll = pulse_tbl.phase_err_rad(:);
phi_slow_pll = phi_slow_pll - mean(phi_slow_pll); % constant phase is not observable in image focus
assert(abs(median(diff(pulse_tbl.slow_time_s))-1/PRF_Hz) < 1e-8, ...
    'Pulse-jitter CSV timing does not match the operating-profile PRF.');

fprintf('Loaded commanded-ramp phase error: %d rows, reference=actual-commanded.\n',height(chirp_tbl));
fprintf('Loaded slow-time PLL jitter: %d pulses @ %.1f Hz, RMS %.4f deg.\n', ...
    height(pulse_tbl),PRF_Hz,rad2deg(rms(phi_slow_pll-mean(phi_slow_pll))));

%% 2. Range-centred dechirped SAR model on the 1 ms PLL chirp time axis
c = 299792458;
fc = profile.sar.center_frequency_Hz;
B = profile.sar.bandwidth_Hz;
T_p = profile.sar.chirp_duration_s;
Kr = B/T_p;
fs_beat = profile.sar.beat_sample_rate_Hz;
N_rg = round(fs_beat*T_p);
assert(N_rg >= 32 && fs_beat > 0, 'Invalid range-beat sampling configuration.');
N_az = height(pulse_tbl);
R_ref = profile.sar.range_reference_m;
t_fast = (0:N_rg-1)/fs_beat;

% This is a range-centred, complex dechirped beat representation. The 200 kHz
% sampling rate is sufficient for the +/-~25 kHz range-gated beat band in this scene;
% it is NOT the raw 200 MHz RF/IF waveform or the 2 MS/s telemetry ADC stream.
Nfft_rg = 2^nextpow2(2*N_rg);
f_axis = (-Nfft_rg/2:Nfft_rg/2-1)*(fs_beat/Nfft_rg);
r_axis = R_ref + f_axis*c/(2*Kr);
x_plat = ((0:N_az-1)' - (N_az-1)/2) * (v_plat/PRF_Hz);
if abs((x_plat(end)-x_plat(1))-L_ap_m) > 2*v_plat/PRF_Hz
    warning('Generated aperture differs slightly from configured aperture because pulse samples include both endpoints.');
end
az_norm = x_plat/max(abs(x_plat));

% Point targets: [slant range at aperture centre (m), azimuth (m), amplitude]
targets = [485, -12, 0.65;
           500,   0, 1.00;
           515,  12, 0.75];

%% 2b. Optional two-way canopy attenuation on target T3
canopy_on = true; canopy_band = 'L'; canopy_path_m = 27; canopy_tgt = 3;
canopy_loss_dB = 0; canopy_amp = 1.0;
if canopy_on
    canopy_csv = fullfile(data_dir,'canopy_loss.csv');
    assert(isfile(canopy_csv),'canopy_on=true but data/canopy_loss.csv is missing.');
    T_can = readtable(canopy_csv,'TextType','string');
    sel = T_can.band == canopy_band;
    canopy_loss_dB = interp1(T_can.path_m(sel),T_can.two_way_dB(sel),canopy_path_m,'linear','extrap');
    canopy_amp = 10^(-canopy_loss_dB/20);  % two-way power loss converted to voltage amplitude
    targets(canopy_tgt,3) = targets(canopy_tgt,3)*canopy_amp;
    fprintf('Canopy T%d: %.1f dB assumed two-way loss; echo voltage factor %.4f.\n', ...
        canopy_tgt,canopy_loss_dB,canopy_amp);
end

%% 3. Construct dechirped beat echoes with delayed PLL phase-error coupling
% For a reference range R_ref, tau_rel = 2*(R-R_ref)/c. The residual PLL phase
% in the dechirped signal is epsilon(t-tau_rel)-epsilon(t), not one common phase
% record applied identically to all targets.
raw_pll = complex(zeros(N_az,N_rg));
raw_uncorr = complex(zeros(N_az,N_rg));
raw_imu = complex(zeros(N_az,N_rg));
phi_motion_true = 2.6*(az_norm.^2-mean(az_norm.^2)) ...
                +0.85*sin(2.5*pi*az_norm) ...
                +0.35*sin(5.0*pi*az_norm+0.4);
phi_motion_true = phi_motion_true-mean(phi_motion_true);
phi_imu_resid = 0.25*phi_motion_true + 0.18*(az_norm.^2-mean(az_norm.^2));
phi_imu_resid = phi_imu_resid-mean(phi_imu_resid);

tau_ref = 2*R_ref/c;
phi_reference = interp1(t_err,phi_err_command,t_fast,'linear','extrap');
for m = 1:N_az
    for kt = 1:size(targets,1)
        R_k = sqrt(targets(kt,1)^2+(x_plat(m)-targets(kt,2))^2);
        tau_k = 2*R_k/c;
        tau_rel = tau_k-tau_ref;
        f_beat = Kr*tau_rel;
        phi_echo = interp1(t_err,phi_err_command,t_fast-tau_rel,'linear','extrap');
        delta_phi_pll = phi_echo-phi_reference;
        % Conjugate dechirp convention: positive beat frequency for positive range offset.
        phi_chirp_const = pi*Kr*(tau_k^2-tau_ref^2);
        phi_carrier = -4*pi*fc*R_k/c;
        beat = exp(1j*(2*pi*f_beat*t_fast + phi_chirp_const + phi_carrier + delta_phi_pll));
        raw_pll(m,:) = raw_pll(m,:) + targets(kt,3)*beat*exp(1j*phi_slow_pll(m));
        raw_uncorr(m,:) = raw_uncorr(m,:) + targets(kt,3)*beat* ...
            exp(1j*(phi_slow_pll(m)+phi_motion_true(m)));
        raw_imu(m,:) = raw_imu(m,:) + targets(kt,3)*beat* ...
            exp(1j*(phi_slow_pll(m)+phi_imu_resid(m)));
    end
end

noise_sig = 0.018;
noise = (noise_sig/sqrt(2))*(randn(N_az,N_rg)+1j*randn(N_az,N_rg));
raw_pll = raw_pll+noise;
raw_uncorr = raw_uncorr+noise;
raw_imu = raw_imu+noise;

%% 4. Range FFT of the dechirped beat data (range compression)
rc_pll_u = range_compress(raw_pll,fs_beat,Nfft_rg,false);
rc_pll_h = range_compress(raw_pll,fs_beat,Nfft_rg,true);
rc_uncorr = range_compress(raw_uncorr,fs_beat,Nfft_rg,true);
rc_imu = range_compress(raw_imu,fs_beat,Nfft_rg,true);

%% 5. Novelty 2: Blind Phase Gradient Autofocus (PGA)
[rc_pga, phi_pga_est] = run_blind_pga(rc_uncorr, r_axis, x_plat, fc, c, Kr, R_ref, 4);

phi_true_total = phi_motion_true + phi_slow_pll;
phi_true_detrend = detrend(phi_true_total);
phi_est_detrend  = detrend(phi_pga_est);
pga_resid_rad    = sqrt(mean((phi_true_detrend - phi_est_detrend).^2));
if std(phi_true_detrend) > eps && std(phi_est_detrend) > eps
    pga_corr_matrix = corrcoef(phi_true_detrend, phi_est_detrend);
    pga_corr = pga_corr_matrix(1,2);
else
    pga_corr = NaN;
end

%% 6. Azimuth Compression (Unwindowed vs. Hamming)
img_pll_u  = az_compress(rc_pll_u,  r_axis, x_plat, fc, c, Kr, R_ref, false);
img_pll_h  = az_compress(rc_pll_h,  r_axis, x_plat, fc, c, Kr, R_ref, true);
img_uncorr = az_compress(rc_uncorr, r_axis, x_plat, fc, c, Kr, R_ref, true);
img_imu    = az_compress(rc_imu,    r_axis, x_plat, fc, c, Kr, R_ref, true);
img_pga    = az_compress(rc_pga,    r_axis, x_plat, fc, c, Kr, R_ref, true);


% Generate compatible 2-D range and azimuth coordinate grids
[RR_ctr, XX_ctr] = meshgrid(r_axis, x_plat);

% Select the central target region (500 m range, +/- 5 m azimuth)
ctr_mask = (abs(XX_ctr) <= 5) & ...
    (abs(RR_ctr - R_ref) <= 5);

assert(any(ctr_mask(:)), 'Central target mask is empty; check range/azimuth grids.');
[pk_ref, lin_idx] = max(abs(img_pll_h) .* ctr_mask, [], 'all', 'linear');
assert(isfinite(pk_ref) && pk_ref > eps, 'Could not identify a valid central reference-target peak.');
[pk_az, pk_rg] = ind2sub(size(img_pll_h), lin_idx);

%% 6b. Canopy check: does the focused image show the expected fade of T3?
if canopy_on

    % Select the canopy-affected target region using 2-D coordinate grids
    m3 = (abs(XX_ctr - targets(canopy_tgt, 2)) <= 3) & ...
        (abs(RR_ctr - targets(canopy_tgt, 1)) <= 3);
    assert(any(m3(:)), 'Canopy target mask is empty; check the target coordinates.');
    pk3 = max(abs(img_pll_h) .* m3, [], 'all');
    assert(isfinite(pk3) && pk3 > eps, 'Canopy target peak is not measurable.');
    meas_dB = 20*log10(pk3 / pk_ref);
    exp_dB  = 20*log10(targets(canopy_tgt, 3) / 1.00);
    fprintf('Canopy T%d image level vs. center target: measured %.1f dB, expected %.1f dB (diff %.1f dB)\n', ...
        canopy_tgt, meas_dB, exp_dB, meas_dB - exp_dB);
end

%% 7. SAR IRF metrics (8x pchip magnitude interpolation; local sidelobe window)
[res_rg_u, pslr_rg_u, islr_rg_u, method_rg_u] = measure_irf(img_pll_u(pk_az, :), r_axis, 8, 6);
[res_rg_h, pslr_rg_h, islr_rg_h, method_rg_h] = measure_irf(img_pll_h(pk_az, :), r_axis, 8, 6);
[res_az_u, pslr_az_u, islr_az_u, method_az_u] = measure_irf(img_pll_u(:, pk_rg), x_plat, 8, 6);
[res_az_h, pslr_az_h, islr_az_h, method_az_h] = measure_irf(img_pll_h(:, pk_rg), x_plat, 8, 6);

[res_az_unc, pslr_unc, islr_unc, method_az_unc] = measure_irf(img_uncorr(:, pk_rg), x_plat, 8, 6);
[res_az_imu, pslr_imu, islr_imu, method_az_imu] = measure_irf(img_imu(:, pk_rg), x_plat, 8, 6);
[res_az_pga, pslr_pga, islr_pga, method_az_pga] = measure_irf(img_pga(:, pk_rg), x_plat, 8, 6);

fprintf('\n=== Phase 4 (V2): IEEE SAR KPIs (Center Target [%.2f m, %.2f m]) ===\n', ...
    r_axis(pk_rg), x_plat(pk_az));
fprintf('Range   | Unwin: res=%.3f m, PSLR=%.1f dB, ISLR=%.1f dB | Hamm: res=%.3f m, PSLR=%.1f dB, ISLR=%.1f dB\n', ...
    res_rg_u, pslr_rg_u, islr_rg_u, res_rg_h, pslr_rg_h, islr_rg_h);
fprintf('Azimuth | Unwin: res=%.3f m, PSLR=%.1f dB, ISLR=%.1f dB | Hamm: res=%.3f m, PSLR=%.1f dB, ISLR=%.1f dB\n', ...
    res_az_u, pslr_az_u, islr_az_u, res_az_h, pslr_az_h, islr_az_h);
fprintf('3-Way Azimuth (Hamming) | Uncorr: res=%.3f m, PSLR=%.1f dB | IMU: res=%.3f m, PSLR=%.1f dB | PGA: res=%.3f m, PSLR=%.1f dB\n', ...
    res_az_unc, pslr_unc, res_az_imu, pslr_imu, res_az_pga, pslr_pga);
fprintf('Blind PGA phase residual vs. injected motion + PLL phase: %.3f rad (%.1f deg RMS), correlation %.3f\n', ...
    pga_resid_rad, rad2deg(pga_resid_rad), pga_corr);
fprintf('Azimuth Hamming IRF boundary method: %s\n', method_az_h);
fprintf('Range Hamming IRF boundary method: %s\n', method_rg_h);

%% 8. Publication-Grade 2x3 Figure
db_pll_h  = 20 * log10(abs(img_pll_h)  / pk_ref + 1e-6);
db_pll_u  = 20 * log10(abs(img_pll_u)  / pk_ref + 1e-6);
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
xlabel(ax6, sprintf('Pulse Index (PRF = %.0f Hz)', PRF_Hz), 'FontWeight', 'bold');
ylabel(ax6, 'Detrended Phase Error (rad)', 'FontWeight', 'bold');
title(ax6, sprintf('6. PGA Tracking (RMS Err = %.2f rad, corr = %.2f)', pga_resid_rad, pga_corr));
legend(ax6, {'Injected motion + PLL phase', 'Blind PGA estimate'}, ...
    'Location', 'best', 'Box', 'off', 'FontSize', 8.0);

title(tl, 'Upgrade 4 (V2): Simulated PLL Jitter, SAR IRF Metrics & Blind PGA vs. IMU MoComp', ...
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
    'pga_resid_rms_rad',     round(pga_resid_rad, 3), ...
    'pga_phase_correlation', pga_corr, ...
    'irf_boundary_method_range_unwindowed', method_rg_u, ...
    'irf_boundary_method_range_hamming', method_rg_h, ...
    'irf_boundary_method_azimuth_unwindowed', method_az_u, ...
    'irf_boundary_method_azimuth_hamming', method_az_h, ...
    'irf_boundary_method_azimuth_uncorrected', method_az_unc, ...
    'irf_boundary_method_azimuth_imu', method_az_imu, ...
    'irf_boundary_method_azimuth_pga', method_az_pga, ...
    'center_frequency_Hz', fc, ...
    'bandwidth_Hz', B, ...
    'chirp_duration_s', T_p, ...
    'chirp_slope_Hz_per_s', Kr, ...
    'prf_Hz', PRF_Hz, ...
    'beat_sample_rate_Hz', fs_beat, ...
    'range_reference_m', R_ref, ...
    'fast_time_phase_model', 'epsilon(t - tau_rel) - epsilon(t), commanded-ramp reference', ...
    'metric_definition_note', 'PSLR and local-window ISLR use first local minima when present; if a first minimum is absent, a recorded 2.5x half-3dB-width estimated boundary is used. Check boundary-method fields; fallback values are not exact first-null IEEE metrics.', ...
    'scene_model_note', 'Synthetic point-target scene with assumed canopy attenuation, synthetic wind-gust phase, and assumed thermal noise; not measured flight or hardware data.');

fid = fopen(json_path, 'w');
fwrite(fid, jsonencode(summary, 'PrettyPrint', true));
fclose(fid);
fprintf('Updated data/rf_system_summary.json (summary.sar_imaging)\n');

%% Local Functions
function rc = range_compress(raw,fs,Nfft,use_hamming)
    [N_az,N_rg] = size(raw);
    w = ones(1,N_rg);
    if use_hamming, w = hamming(N_rg).'; end
    rc = fftshift(fft(raw.*w,Nfft,2),2);
    if size(rc,1) ~= N_az
        error('Unexpected range-FFT output dimensions.');
    end
    %#ok<NASGU> fs is retained in the signature to make the sampling rate explicit.
end

function img = az_compress(rc,r_axis,x_plat,fc,c,Kr,R_ref,use_hamming)
    [N_az,N_rg] = size(rc);
    Nfft_az = 2^nextpow2(2*N_az-1);
    w = ones(N_az,1);
    if use_hamming, w = hamming(N_az); end
    img = complex(zeros(N_az,N_rg));
    tau_ref = 2*R_ref/c;
    for ir = 1:N_rg
        R = sqrt(r_axis(ir)^2+x_plat.^2);
        tau = 2*R/c;
        phi_ref = -4*pi*fc*R/c + pi*Kr*(tau.^2-tau_ref^2);
        az_ref = exp(1j*phi_ref).*w;
        cc = ifft(fft(rc(:,ir),Nfft_az).*conj(fft(az_ref,Nfft_az)));
        half_az = floor(N_az/2);
        img(:,ir) = [cc(end-half_az+1:end);cc(1:N_az-half_az)];
    end
end

function [rc_out,phi_total] = run_blind_pga(rc_in,r_axis,x_plat,fc,c,Kr,R_ref,n_iter)
    [N_az,~] = size(rc_in);
    rc_out = rc_in;
    phi_total = zeros(N_az,1);
    win_widths = [32,22,14,10];
    rg_energy = sum(abs(rc_in).^2,1);
    [~,r_idx] = max(rg_energy);
    R = sqrt(r_axis(r_idx)^2+x_plat.^2);
    tau = 2*R/c;
    tau_ref = 2*R_ref/c;
    az_ref_c = exp(1j*(-4*pi*fc*R/c+pi*Kr*(tau.^2-tau_ref^2)));

    for it=1:n_iter
        g = fftshift(fft(rc_out(:,r_idx).*conj(az_ref_c),N_az));
        [~,pk_i] = max(abs(g));
        g_ctr = circshift(g,round(N_az/2)+1-pk_i);
        W = min(win_widths(min(it,numel(win_widths))),N_az);
        w_mask = zeros(N_az,1);
        ctr = round(N_az/2)+1;
        i1 = max(1,ctr-floor(W/2));
        i2 = min(N_az,ctr+floor(W/2));
        w_mask(i1:i2) = hamming(i2-i1+1);
        G = ifft(ifftshift(g_ctr.*w_mask));
        dphi = angle(conj(G(1:end-1)).*G(2:end));
        phi_est = detrend([0;cumsum(dphi)]);
        rc_out = rc_out.*exp(-1j*phi_est);
        phi_total = phi_total+phi_est;
    end
end

function [res_3dB_m, pslr_dB, islr_dB, boundary_method] = measure_irf(sig_1d, axis_m, os, local_window_m)
%MEASURE_IRF Measure -3 dB width, local-window PSLR and local-window ISLR.
% Mainlobe boundary priority:
%   1) first local minimum on each side, when both are reliably identifiable;
%   2) if a first minimum is absent, use a documented 2.5 x half--3 dB-width
%      boundary estimate on that side. This fallback is explicitly recorded.
% PSLR/local-ISLR values are restricted to +/-local_window_m around the target.
% Fallback values are estimates, not exact first-null IEEE metrics.

    if nargin < 4 || isempty(local_window_m)
        local_window_m = 6;
    end

    axis_m = axis_m(:);
    sig_1d = abs(sig_1d(:));

    assert(numel(axis_m) == numel(sig_1d), ...
        'IRF signal and coordinate axis must have equal lengths.');
    assert(numel(axis_m) >= 8, 'IRF input is too short for sidelobe analysis.');
    assert(all(isfinite(axis_m)) && all(isfinite(sig_1d)), ...
        'IRF input contains NaN or Inf.');
    assert(all(diff(axis_m) > 0), ...
        'IRF coordinate axis must be strictly increasing.');
    assert(isscalar(os) && os >= 1 && os == round(os), ...
        'Oversampling factor must be a positive integer.');
    assert(isscalar(local_window_m) && local_window_m > 0, ...
        'Local sidelobe window must be positive.');

    % Preserve the exact original sample locations in the oversampled grid.
    N_os = (numel(axis_m)-1)*os + 1;
    axis_os = linspace(axis_m(1), axis_m(end), N_os).';
    y = interp1(axis_m, sig_1d, axis_os, 'pchip');

    [pk, ipk] = max(y);
    if ~isfinite(pk) || pk <= eps
        res_3dB_m = NaN;
        pslr_dB = NaN;
        islr_dB = NaN;
        boundary_method = 'invalid/zero peak';
        return;
    end

    y_norm = y / pk;
    ydB = 20*log10(max(y_norm, eps));

    %% -3 dB width with linear interpolation between oversampled points
    left_cross_idx = find(ydB(1:ipk) <= -3, 1, 'last');
    right_rel = find(ydB(ipk:end) <= -3, 1, 'first');

    left_cross = NaN;
    right_cross = NaN;

    if ~isempty(left_cross_idx) && left_cross_idx < ipk
        left_cross = interpolate_level_crossing( ...
            axis_os(left_cross_idx), axis_os(left_cross_idx+1), ...
            ydB(left_cross_idx), ydB(left_cross_idx+1), -3);
    end

    if ~isempty(right_rel)
        right_cross_idx = ipk + right_rel - 1;
        if right_cross_idx > ipk
            right_cross = interpolate_level_crossing( ...
                axis_os(right_cross_idx-1), axis_os(right_cross_idx), ...
                ydB(right_cross_idx-1), ydB(right_cross_idx), -3);
        end
    end

    if isfinite(left_cross) && isfinite(right_cross) && right_cross > left_cross
        res_3dB_m = right_cross - left_cross;
    else
        res_3dB_m = NaN;
    end

    %% Restrict sidelobe calculation to the isolated-target window
    centre_m = axis_os(ipk);
    local_mask = abs(axis_os-centre_m) <= local_window_m;
    local_idx = find(local_mask);

    if numel(local_idx) < 8 || ipk <= local_idx(1)+1 || ipk >= local_idx(end)-1
        pslr_dB = NaN;
        islr_dB = NaN;
        boundary_method = 'insufficient samples in local analysis window';
        return;
    end

    % Light moving-average smoothing is used ONLY to locate stable local minima.
    % The original pchip-interpolated response is retained for PSLR/ISLR values.
    smooth_width = max(3, 2*os+1);
    if mod(smooth_width,2) == 0
        smooth_width = smooth_width+1;
    end
    y_detect = movmean(y, smooth_width);
    y_detect_dB = 20*log10(max(y_detect/max(y_detect), eps));

    %% Find the nearest first local minimum on each side of the peak
    nl = NaN;
    for ii = ipk-1:-1:(local_idx(1)+1)
        is_minimum = y_detect(ii) <= y_detect(ii-1) && ...
                     y_detect(ii) <= y_detect(ii+1);
        sufficiently_below_peak = y_detect_dB(ii) <= -6;
        if is_minimum && sufficiently_below_peak
            nl = ii;
            break;
        end
    end

    nr = NaN;
    for ii = ipk+1:(local_idx(end)-1)
        is_minimum = y_detect(ii) <= y_detect(ii-1) && ...
                     y_detect(ii) <= y_detect(ii+1);
        sufficiently_below_peak = y_detect_dB(ii) <= -6;
        if is_minimum && sufficiently_below_peak
            nr = ii;
            break;
        end
    end

    used_fallback = false;

    %% Fallback: estimate missing first-null boundary from measured -3 dB width
    if (~isfinite(nl) || ~isfinite(nr)) && isfinite(res_3dB_m)
        half_width_3dB = res_3dB_m/2;
        % For a smoothly tapered mainlobe, the first-null half-width is typically
        % several times the half-power half-width. 2.5 is an explicit estimate,
        % not a claim that a null was observed in the sampled IRF.
        estimated_half_mainlobe = 2.5*half_width_3dB;

        if ~isfinite(nl)
            target_left = centre_m-estimated_half_mainlobe;
            [~,nl_candidate] = min(abs(axis_os(local_idx)-target_left));
            nl = local_idx(nl_candidate);
            used_fallback = true;
        end
        if ~isfinite(nr)
            target_right = centre_m+estimated_half_mainlobe;
            [~,nr_candidate] = min(abs(axis_os(local_idx)-target_right));
            nr = local_idx(nr_candidate);
            used_fallback = true;
        end
    end

    %% Final guard checks
    if ~isfinite(nl) || ~isfinite(nr) || nl >= ipk || nr <= ipk || nl >= nr
        pslr_dB = NaN;
        islr_dB = NaN;
        boundary_method = 'first-null unavailable; fallback boundary invalid';
        return;
    end

    main_mask = false(N_os,1);
    main_mask(nl:nr) = true;
    side_mask = local_mask & ~main_mask;

    if nnz(side_mask) < 3 || ~any(main_mask)
        pslr_dB = NaN;
        islr_dB = NaN;
        boundary_method = 'insufficient mainlobe/sidelobe samples';
        return;
    end

    pslr_dB = max(ydB(side_mask));
    main_power = sum(y(main_mask).^2);
    side_power = sum(y(side_mask).^2);

    if main_power <= eps || side_power <= 0
        islr_dB = NaN;
    else
        islr_dB = 10*log10(side_power/main_power);
    end

    if used_fallback
        boundary_method = 'first minimum + 2.5x half-3dB-width fallback (estimated)';
    else
        boundary_method = 'first local minima on both sides; local +/-window metric';
    end
end

function x_cross = interpolate_level_crossing(x1, x2, y1, y2, level)
%INTERPOLATE_LEVEL_CROSSING Linear interpolation of a threshold crossing.
    if abs(y2-y1) <= eps
        x_cross = (x1+x2)/2;
    else
        x_cross = x1 + (level-y1)*(x2-x1)/(y2-y1);
    end
end
