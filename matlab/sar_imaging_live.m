%% Upgrade 5 (V2 Pro): 2x3 Live Coupled SAR Dashboard + Blind PGA Snap-Back
%   Row 1: 3D Drone Pass | Range-Compressed Echoes | Focused SAR Image
%   Row 2: Live T2 Azimuth Cut | Live Phase Error / PGA Lock | Resolution vs Aperture
clear; clc; close all;
rng(7);

[~, cur_dir] = fileparts(pwd);
base_dir = pwd;
if strcmp(cur_dir, 'matlab'), base_dir = fileparts(pwd); end
data_dir = fullfile(base_dir, 'data');
res_dir  = fullfile(base_dir, 'results');
if ~exist(res_dir, 'dir'), mkdir(res_dir); end

%% 1. Load the shared RF-to-SAR timing and waveform contracts
profile = jsondecode(fileread(fullfile(data_dir,'rf_operating_profile.json')));
summary = jsondecode(fileread(fullfile(data_dir,'rf_system_summary.json')));
P_tx_dpd = summary.pa.P_tx_dpd_dBm;             % telemetry PA value; not SAR TX power
prf_Hz = profile.sar.prf_Hz;
gated_tput = summary.coexistence.tput_gated_25pct_Mbps;

chirp_tbl = readtable(fullfile(data_dir,'chirp_phase_error.csv'));
pulse_tbl = readtable(fullfile(data_dir,'pulse_phase_jitter.csv'));
need_chirp = {'time_s','phase_err_rad','freq_err_Hz'};
assert(all(ismember(need_chirp,chirp_tbl.Properties.VariableNames)), ...
    'chirp_phase_error.csv is not the commanded-ramp contract.');
assert(height(pulse_tbl)==round(prf_Hz*profile.sar.aperture_length_m/profile.sar.platform_speed_mps), ...
    'Pulse-jitter count does not match configured SAR profile.');
t_err = chirp_tbl.time_s(:);
phi_err = chirp_tbl.phase_err_rad(:);
phi_slow_pll = pulse_tbl.phase_err_rad(:)-mean(pulse_tbl.phase_err_rad);

%% 2. Match the primary SAR script: 1 ms chirp, range-centred dechirped beat samples
c = 299792458;
fc = profile.sar.center_frequency_Hz;
B = profile.sar.bandwidth_Hz;
T_p = profile.sar.chirp_duration_s;
Kr = B/T_p;
fs_beat = profile.sar.beat_sample_rate_Hz;
N_rg = round(fs_beat*T_p);
N_az = height(pulse_tbl);
R_ref = profile.sar.range_reference_m;
tau_ref = 2*R_ref/c;
t_fast = (0:N_rg-1)/fs_beat;
Nfft_rg = 2^nextpow2(2*N_rg);
f_axis = (-Nfft_rg/2:Nfft_rg/2-1)*(fs_beat/Nfft_rg);
r_axis = R_ref+f_axis*c/(2*Kr);
v_plat = profile.sar.platform_speed_mps;
x_plat = ((0:N_az-1)'-(N_az-1)/2)*(v_plat/prf_Hz);
az_norm = x_plat/max(abs(x_plat));
phi_ref = interp1(t_err,phi_err,t_fast,'linear','extrap');

targets = [485,-12,0.65; 500,0,1.00; 515,12,0.75];
phi_motion = 2.6*(az_norm.^2-mean(az_norm.^2)) ...
           +0.85*sin(2.5*pi*az_norm) ...
           +0.35*sin(5.0*pi*az_norm+0.4);
phi_motion = phi_motion-mean(phi_motion);
phi_true_detrend = detrend(phi_motion+phi_slow_pll);

Nfft_az = 2^nextpow2(2*N_az-1);
w_rg = hamming(N_rg).';
w_az = hamming(N_az);
half_az = floor(N_az/2);
rc_all = complex(zeros(N_az,Nfft_rg));
for m=1:N_az
    beat_row = complex(zeros(1,N_rg));
    for kt=1:size(targets,1)
        Rk = sqrt(targets(kt,1)^2+(x_plat(m)-targets(kt,2))^2);
        tau_k = 2*Rk/c;
        tau_rel = tau_k-tau_ref;
        fbeat = Kr*tau_rel;
        phi_echo = interp1(t_err,phi_err,t_fast-tau_rel,'linear','extrap');
        delta_phi = phi_echo-phi_ref;
        phi_const = pi*Kr*(tau_k^2-tau_ref^2)-4*pi*fc*Rk/c;
        beat_row = beat_row+targets(kt,3)*exp(1j*(2*pi*fbeat*t_fast+phi_const+delta_phi ...
            +phi_slow_pll(m)+phi_motion(m)));
    end
    beat_row = beat_row+(0.018/sqrt(2))*(randn(1,N_rg)+1j*randn(1,N_rg));
    rc_all(m,:) = fftshift(fft(beat_row.*w_rg,Nfft_rg));
end
[~,r_idx_ctr] = min(abs(r_axis-R_ref));

%% 4. Build 2x3 Live Dashboard Window
c_red  = [0.80, 0.22, 0.18];
c_teal = [0.08, 0.56, 0.47];
c_blue = [0.16, 0.44, 0.72];

fig = figure('Color', 'w', 'Name', 'Live Coupled SAR Dashboard (V2 Pro)', ...
    'Position', [20 30 1440 760]);
tl  = tiledlayout(fig, 2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');

% Panel 1: 3D Drone Pass
ax1 = nexttile(tl, 1); ax1.Toolbar.Visible = 'off';
hold(ax1, 'on'); grid(ax1, 'on'); view(ax1, -35, 24);
plot3(ax1, targets(:,1), targets(:,2), zeros(3,1), 'r^', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
for kt = 1:3
    text(ax1, targets(kt,1)+3, targets(kt,2), 4, sprintf('T%d', kt), 'FontWeight', 'bold', 'FontSize', 8.5);
end
plot3(ax1, zeros(N_az,1)+460, x_plat', zeros(N_az,1)+100, 'b:', 'LineWidth', 1.2);
h_drn = plot3(ax1, 460, x_plat(1), 100, 'bo', 'MarkerSize', 11, 'MarkerFaceColor', c_blue);
h_bm1 = plot3(ax1, [460 485], [x_plat(1) -12], [100 0], 'r--', 'LineWidth', 1.1);
h_bm2 = plot3(ax1, [460 515], [x_plat(1)  12], [100 0], 'r--', 'LineWidth', 1.1);
xlim(ax1, [450 530]); ylim(ax1, [-45 45]); zlim(ax1, [0 115]);
xlabel(ax1, 'Range (m)'); ylabel(ax1, 'Azimuth (m)'); zlabel(ax1, 'Alt (m)');

% Panel 2 & 3 placeholders
ax2 = nexttile(tl, 2); ax2.Toolbar.Visible = 'off';
ax3 = nexttile(tl, 3); ax3.Toolbar.Visible = 'off';

% Panel 4: Live Azimuth IRF Cut @ T2
ax4 = nexttile(tl, 4); hold(ax4, 'on'); grid(ax4, 'on');
h_cut = plot(ax4, x_plat, -45*ones(N_az,1), 'Color', c_red, 'LineWidth', 1.8);
yline(ax4, -3, ':k', 'Alpha', 0.45, 'HandleVisibility', 'off');
xlim(ax4, [-20 20]); ylim(ax4, [-45 2]);
xlabel(ax4, 'Azimuth Cross-Range (m)', 'FontWeight', 'bold');
ylabel(ax4, 'T2 Amplitude (dB)', 'FontWeight', 'bold');
title(ax4, '4. Live T2 Azimuth Cut');

% Panel 5: Live Phase Error & Blind PGA Tracking
ax5 = nexttile(tl, 5); hold(ax5, 'on'); grid(ax5, 'on');
h_ph_true = animatedline(ax5, 'Color', c_red, 'LineWidth', 1.7, 'DisplayName', 'True Wind + PLL');
h_ph_est  = plot(ax5, NaN, NaN, '--', 'Color', c_teal, 'LineWidth', 1.9, 'DisplayName', 'Blind PGA Est.');
xlim(ax5, [1 N_az]); ylim(ax5, [-2.8 3.2]);
xlabel(ax5, sprintf('Pulse Index (PRF = %.0f Hz)',prf_Hz), 'FontWeight', 'bold');
ylabel(ax5, 'Phase Error (rad)', 'FontWeight', 'bold');
title(ax5, '5. Slow-Time Phase Error & PGA Lock');
legend(ax5, 'Location', 'northwest', 'Box', 'off', 'FontSize', 7.8);

% Panel 6: Live -3 dB Azimuth Resolution vs Aperture
ax6 = nexttile(tl, 6); hold(ax6, 'on'); grid(ax6, 'on');
h_res = animatedline(ax6, 'Color', c_blue, 'LineWidth', 2.0, 'Marker', 'o', 'MarkerSize', 3.5);
xlim(ax6, [0 85]); ylim(ax6, [0 10]);
xlabel(ax6, 'Synthetic Aperture Length (m)', 'FontWeight', 'bold');
ylabel(ax6, '-3 dB Azimuth Res (m)', 'FontWeight', 'bold');
title(ax6, '6. Live Azimuth Resolution');

sgtitle(sprintf('Live Coupled SAR Dashboard (V2 Pro) | DPD Tx: %.2f dBm | PRF: %d Hz | Gated Tput: %.1f Mbps', ...
    P_tx_dpd, prf_Hz, gated_tput), 'FontSize', 12.5, 'FontWeight', 'bold');

%% 5. Phase A: Animate Synthetic Aperture Growth (m = 10 -> N_az)
m_prev = 0;
anim_step = max(6, round(N_az / 22));   % ~22 frames whatever the pulse count
for m = unique([10:anim_step:N_az, N_az])
    ap_m = x_plat(m) - x_plat(1);
    set(h_drn, 'YData', x_plat(m));
    set(h_bm1, 'YData', [x_plat(m) -12]);
    set(h_bm2, 'YData', [x_plat(m)  12]);
    title(ax1, sprintf('1. Drone Pass | Az = %.1f m (%d/%d)', x_plat(m), m, N_az));

    rc_view = complex(zeros(N_az,Nfft_rg));
    rc_view(1:m, :) = rc_all(1:m, :);
    rc_db = 20*log10(abs(rc_view) / max(abs(rc_all(:))) + 1e-6);
    imagesc(ax2, r_axis, x_plat, rc_db, [-35 0]); axis(ax2, 'xy'); colormap(ax2, 'turbo');
    xlim(ax2, [475 525]); ylim(ax2, [-40 40]);
    xlabel(ax2, 'Slant Range (m)'); ylabel(ax2, 'Drone Pos (m)');
    title(ax2, '2. Range-Compressed Echoes (Hamming)');

    img_m  = az_compress_fast(rc_view, r_axis, x_plat, fc, c, Kr, tau_ref, w_az, Nfft_az, half_az);
    img_db = 20*log10(abs(img_m) / max(abs(img_m(:))) + 1e-6);
    imagesc(ax3, r_axis, x_plat, img_db, [-32 0]); axis(ax3, 'xy'); colormap(ax3, 'turbo');
    hold(ax3, 'on');
    plot(ax3, targets(:,1), targets(:,2), 'wo', 'MarkerSize', 11, 'LineWidth', 1.0);
    hold(ax3, 'off');
    xlim(ax3, [478 522]); ylim(ax3, [-18 18]);
    xlabel(ax3, 'Slant Range (m)'); ylabel(ax3, 'Azimuth (m)');
    title(ax3, sprintf('3. Uncorrected (Ap = %.0f m)', ap_m));
    if m == 10, cb = colorbar(ax3); cb.Label.String = 'dB'; end

    % Panel 4: Live T2 Cut
    az_cut = img_m(:, r_idx_ctr);
    [res_m, pslr_m] = quick_irf_metrics(az_cut, x_plat);
    az_db = 20*log10(abs(az_cut) / max(abs(az_cut)) + 1e-6);
    set(h_cut, 'YData', az_db, 'Color', c_red);
    title(ax4, sprintf('4. T2 Cut | Res=%.2f m | PSLR=%.1f dB', res_m, pslr_m));

    % Panel 5: Grow true phase error curve
    addpoints(h_ph_true, (m_prev+1):m, phi_true_detrend((m_prev+1):m));
    m_prev = m;

    % Panel 6: Live -3 dB resolution vs aperture
    if ~isnan(res_m)
        addpoints(h_res, ap_m, min(res_m, 9.8));
    end
    title(ax6, sprintf('6. Az Res = %.2f m (Ap = %.0f m)', res_m, ap_m));

    drawnow; pause(0.06);
end
if m_prev < N_az
    addpoints(h_ph_true, (m_prev+1):N_az, phi_true_detrend((m_prev+1):N_az));
end
pause(0.35);

%% 6. Phase B: Live Blind PGA Autofocus Snap-Back (4 Iterations)
rc_pga = rc_all;
phi_total = zeros(N_az, 1);
win_widths = [32, 22, 14, 10];
[~, r_idx] = max(sum(abs(rc_all).^2, 1));
R_ref_pga = sqrt(r_axis(r_idx)^2 + x_plat.^2);
tau_pga = 2*R_ref_pga/c;
phi_pga_ref = -4*pi*fc*R_ref_pga/c + pi*Kr*(tau_pga.^2-tau_ref^2);
az_ref_c = exp(1j*phi_pga_ref);

for it = 1:4
    g = fftshift(fft(rc_pga(:, r_idx) .* conj(az_ref_c), N_az));
    [~, pk_i] = max(abs(g));
    g_ctr = circshift(g, round(N_az/2) + 1 - pk_i);
    W = min(win_widths(it), N_az);
    w_mask = zeros(N_az, 1); ctr = round(N_az/2) + 1;
    i1 = max(1, ctr - floor(W/2)); i2 = min(N_az, ctr + floor(W/2));
    w_mask(i1:i2) = hamming(i2 - i1 + 1);
    G = ifft(ifftshift(g_ctr .* w_mask));
    dphi = angle(conj(G(1:end-1)) .* G(2:end));
    phi_est = detrend([0; cumsum(dphi)]);
    rc_pga = rc_pga .* exp(-1j * phi_est);
    phi_total = phi_total + phi_est;

    img_pga = az_compress_fast(rc_pga, r_axis, x_plat, fc, c, Kr, tau_ref, w_az, Nfft_az, half_az);
    img_db  = 20*log10(abs(img_pga) / max(abs(img_pga(:))) + 1e-6);

    az_cut_pga = img_pga(:, r_idx_ctr);
    [res_p, pslr_p] = quick_irf_metrics(az_cut_pga, x_plat);
    az_db_p = 20*log10(abs(az_cut_pga) / max(abs(az_cut_pga)) + 1e-6);
    rms_err = rms(phi_true_detrend - detrend(phi_total));

    imagesc(ax3, r_axis, x_plat, img_db, [-32 0]); axis(ax3, 'xy'); colormap(ax3, 'turbo');
    hold(ax3, 'on');
    plot(ax3, targets(:,1), targets(:,2), 'wo', 'MarkerSize', 11, 'LineWidth', 1.0);
    text(ax3, 0.04, 0.94, sprintf('PGA Iter %d/4 | PSLR: %.1f dB', it, pslr_p), ...
        'Units', 'normalized', 'Color', 'w', 'FontSize', 8.0, 'FontWeight', 'bold', ...
        'VerticalAlignment', 'top', 'BackgroundColor', [0 0 0 0.6], 'Margin', 2.5);
    hold(ax3, 'off');
    xlim(ax3, [478 522]); ylim(ax3, [-18 18]);
    xlabel(ax3, 'Slant Range (m)'); ylabel(ax3, 'Azimuth (m)');
    title(ax3, sprintf('3. Blind PGA Restored (Iter %d/4)', it));
    if it == 1, cb = colorbar(ax3); cb.Label.String = 'dB'; end

    set(h_cut, 'YData', az_db_p, 'Color', c_teal);
    title(ax4, sprintf('4. T2 Cut (PGA %d/4) | Res=%.2f m | PSLR=%.1f dB', it, res_p, pslr_p));

    set(h_ph_est, 'XData', 1:N_az, 'YData', detrend(phi_total));
    title(ax5, sprintf('5. PGA Lock | RMS Err = %.3f rad', rms_err));

    title(ax6, sprintf('6. Final Az Res = %.2f m | PGA PSLR = %.1f dB', res_p, pslr_p));

    drawnow; pause(0.5);
end

exportgraphics(fig, fullfile(res_dir, 'sar_imaging_live_final.png'), 'Resolution', 180);
fprintf('Live 2x3 SAR dashboard complete! Final PGA PSLR=%.1f dB | Res=%.2f m | Err=%.3f rad\n', ...
    pslr_p, res_p, rms_err);

%% Local Helpers
function img = az_compress_fast(rc, r_axis, x_plat, fc, c, Kr, tau_ref, w_az, Nfft_az, half_az)
    [N_az, N_rg] = size(rc);
    img = complex(zeros(N_az, N_rg));
    for r = 1:N_rg
        R = sqrt(r_axis(r)^2 + x_plat.^2);
        tau = 2*R/c;
        phi_ref = -4*pi*fc*R/c + pi*Kr*(tau.^2-tau_ref^2);
        az_ref = exp(1j*phi_ref) .* w_az;
        cc_az  = ifft(fft(rc(:, r), Nfft_az) .* conj(fft(az_ref, Nfft_az)));
        img(:, r) = [cc_az(end - half_az + 1 : end); cc_az(1 : N_az - half_az)];
    end
end

function [res_m, pslr_dB] = quick_irf_metrics(sig_1d, axis_m)
    ax_os = linspace(axis_m(1), axis_m(end), length(axis_m)*8)';
    y = interp1(axis_m(:), abs(sig_1d(:)), ax_os, 'pchip');
    [pk, ipk] = max(y);
    ydB = 20*log10(y/pk + 1e-12);
    li = find(ydB(1:ipk) <= -3, 1, 'last');
    ri = ipk - 1 + find(ydB(ipk:end) <= -3, 1, 'first');
    if isempty(li) || isempty(ri), res_m = NaN; else, res_m = ax_os(ri) - ax_os(li); end
    nl = 1;
    for i = ipk-1:-1:2
        if ydB(i) < -6 && y(i) <= y(i-1) && y(i) <= y(i+1), nl = i; break; end
    end
    nr = length(y);
    for i = ipk+1:length(y)-1
        if ydB(i) < -6 && y(i) <= y(i-1) && y(i) <= y(i+1), nr = i; break; end
    end
    main_m = false(size(y)); main_m(nl:nr) = true;
    sl_m = (abs(ax_os - ax_os(ipk)) <= 6) & ~main_m;
    if any(sl_m), pslr_dB = max(ydB(sl_m)); else, pslr_dB = NaN; end
end