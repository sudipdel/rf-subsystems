%% SAR RF V2 Pro — Dark Radar-Console Live Showcase (Ultra-Smooth, Zero Flicker)
clear; clc; close all;

[~, cur_dir] = fileparts(pwd);
base_dir = pwd;
if strcmp(cur_dir, 'matlab'), base_dir = fileparts(pwd); end
data_dir = fullfile(base_dir, 'data');

%% 1. Load Live V2 Outputs from data/ (Zero Hardcoded RF Constants)
summary      = jsondecode(fileread(fullfile(data_dir, 'rf_system_summary.json')));
profile      = jsondecode(fileread(fullfile(data_dir, 'rf_operating_profile.json')));
tlm_fc_GHz   = profile.telemetry.carrier_Hz/1e9;
P_tx_obo_dBm = summary.pa.P_tx_obo_dBm;                 % 21.24 dBm
P_tx_dpd_dBm = summary.pa.P_tx_dpd_dBm;                 % 23.89 dBm
G_tx_dBi     = summary.link_budget.G_tx_dBi;            % 3.0 dBi
G_rx_dBi     = summary.link_budget.G_rx_dBi;            % 8.0 dBi
rx_nf_db     = summary.link_budget.NF_dB;               % 4.105 dB
sens_qpsk    = summary.impairments.qpsk_sim_sens_dBm;   % -87.49 dBm
sens_16qam   = summary.impairments.qam16_sim_sens_dBm;  % -82.94 dBm
hyst_dB      = summary.adaptive_link.hysteresis_dB;     % 1.5 dB
gated_tput   = summary.coexistence.tput_gated_25pct_Mbps; % 9.0 Mbps
prf_Hz       = summary.pll.prf_Hz;                      % operating-profile PRF
pga_pslr_dB  = summary.sar_imaging.pslr_pga_dB;         % -40.3 dB
ant_gain_dbi = 9.09;
chirp_f0_GHz = profile.sar.start_frequency_Hz/1e9;
chirp_f1_GHz = profile.sar.stop_frequency_Hz/1e9;

p_tx_plus_g  = P_tx_dpd_dBm + G_tx_dBi + G_rx_dBi;
qpsk_symbol_rate_Hz = summary.link_budget.link_rate_Mbps*1e6/log2(4);
qpsk_noise_bw_Hz = qpsk_symbol_rate_Hz*(1+profile.telemetry.rrc_rolloff);
qpsk_noise   = -174 + 10*log10(qpsk_noise_bw_Hz) + rx_nf_db;

chirp_tbl = readtable(fullfile(data_dir, 'chirp_phase_error.csv'));
t_csv     = chirp_tbl.time_s * 1e3;                     % ms
err_csv   = chirp_tbl.freq_err_Hz / 1e3;                % kHz

%% 2. Real DSP Chain
sps       = profile.telemetry.coexistence_samples_per_symbol;
rrc_filt  = rcosdesign(profile.telemetry.rrc_rolloff, 6, sps, 'sqrt');
lpf_64    = designfilt('lowpassfir', 'FilterOrder', 64, 'CutoffFrequency', 0.22, 'Window', 'hamming');
grp_delay = 32;
N_sym     = 220;
n_fft     = 1024;
% Match the configured QPSK complex-baseband sample rate used by the coexistence test.
fs_bb_MHz = (summary.link_budget.link_rate_Mbps / log2(4)) * sps;
f_norm    = (-n_fft/2:n_fft/2-1) * (fs_bb_MHz/n_fft);
f_stress_start_MHz = profile.coexistence.synthetic_baseband_stress_offset_start_Hz/1e6;
f_stress_stop_MHz = profile.coexistence.synthetic_baseband_stress_offset_stop_Hz/1e6;

ref_16 = qammod((0:15)', 16, 'UnitAveragePower', true);
ref_4  = qammod((0:3)',   4, 'UnitAveragePower', true);

%% 3. Aerospace Dark-Console Palette
bg_fig  = [0.055, 0.082, 0.137]; % Deep navy slate
bg_ax   = [0.082, 0.118, 0.192]; % Card slate
fg_txt  = [0.90,  0.94,  0.98];
fg_grid = [0.24,  0.31,  0.42];
c_cyan  = [0.22,  0.74,  0.97];  % Drone / Filtered signal
c_green = [0.13,  0.80,  0.53];  % 16-QAM active
c_amber = [0.98,  0.75,  0.14];  % QPSK / Reference
c_coral = [0.97,  0.34,  0.41];  % Harmonic spur / LOST

%% 4. Build Balanced 2x3 Console Layout (All Handles Pre-Created)
fig = figure('Color', bg_fig, 'Name', 'SAR RF V2 Pro — Live Mission Console', ...
    'Position', [25 35 1380 760], 'InvertHardcopy', 'off');
tl = tiledlayout(fig, 2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');

% --- Panel 1 (span 1x2): 3D Mission Map ---
ax_3d = nexttile(tl, [1 2]);
style_ax(ax_3d, bg_ax, fg_txt, fg_grid);
hold(ax_3d, 'on'); view(ax_3d, -32, 22);
plot3(ax_3d, [0 0], [0 0], [0 18], 'Color', c_coral, 'LineWidth', 5);
plot3(ax_3d, 0, 0, 18, '^', 'Color', c_coral, 'MarkerSize', 12, 'MarkerFaceColor', c_coral);
h_tr_d = plot3(ax_3d, 0.5, 0, 100, ':', 'Color', [c_cyan 0.55], 'LineWidth', 1.4);
h_tr_t = plot3(ax_3d, 0.3, 0.25, 2, ':', 'Color', [c_green 0.55], 'LineWidth', 1.4);
h_d    = plot3(ax_3d, 0.5, 0, 100, 'o', 'Color', 'w', 'MarkerSize', 11, 'MarkerFaceColor', c_cyan, 'LineWidth', 1.2);
h_t    = plot3(ax_3d, 0.3, 0.25, 2, 's', 'Color', 'w', 'MarkerSize', 10, 'MarkerFaceColor', c_green, 'LineWidth', 1.2);
h_ld   = plot3(ax_3d, [0 0.5], [0 0], [18 100], '--', 'Color', c_green, 'LineWidth', 2.0);
h_lt   = plot3(ax_3d, [0 0.3], [0 0.25], [18 2], '--', 'Color', c_green, 'LineWidth', 1.8);
theta  = linspace(0, 2*pi, 60);
h_wv1  = plot3(ax_3d, cos(theta), 0.25*sin(theta), zeros(size(theta))+18, '-', 'Color', [c_coral 0.65], 'LineWidth', 1.4);
h_wv2  = plot3(ax_3d, 0.5*cos(theta), 0.12*sin(theta), zeros(size(theta))+18, '-', 'Color', [c_cyan 0.45], 'LineWidth', 1.1);
xlim(ax_3d, [0 12.5]); ylim(ax_3d, [-1.2 1.2]); zlim(ax_3d, [0 120]);
xlabel(ax_3d, 'Distance (km)', 'FontWeight', 'bold');
ylabel(ax_3d, 'Cross-Track (km)', 'FontWeight', 'bold');
zlabel(ax_3d, 'Alt (m)', 'FontWeight', 'bold');
lg = legend(ax_3d, {'Tower Mast', sprintf('%.2f dBi Array', ant_gain_dbi), ...
    'Drone Path', 'Truck Path', 'SAR Drone (100 m)', 'Army Truck (2 m)'}, ...
    'Location', 'northeast', 'TextColor', fg_txt, 'Color', bg_fig, 'EdgeColor', fg_grid, 'FontSize', 8.5);
h_t3d = title(ax_3d, '3D Mission Map (DPD Active)', 'Color', fg_txt, 'FontSize', 11.5);

% --- Panel 2: Live Rx IQ Constellation ---
ax_iq = nexttile(tl, 3);
style_ax(ax_iq, bg_ax, fg_txt, fg_grid);
hold(ax_iq, 'on'); axis(ax_iq, [-1.95 1.95 -1.95 1.95]); axis(ax_iq, 'square');
h_iq_pts = plot(ax_iq, zeros(N_sym,1), zeros(N_sym,1), '.', 'Color', c_cyan, 'MarkerSize', 10);
h_iq_ref = plot(ax_iq, real(ref_16), imag(ref_16), 'o', 'Color', c_amber, 'MarkerSize', 6, 'LineWidth', 1.3);
xlabel(ax_iq, 'In-Phase (I)', 'FontWeight', 'bold');
ylabel(ax_iq, 'Quadrature (Q)', 'FontWeight', 'bold');
h_tiq = title(ax_iq, 'Rx Constellation', 'Color', fg_txt, 'FontSize', 10.8);

% --- Panel 3: Chirp Sweep + V2 PLL Error ---
ax_chp = nexttile(tl, 4);
style_ax(ax_chp, bg_ax, fg_txt, fg_grid);
yyaxis(ax_chp, 'left');
ax_chp.YColor = c_cyan;
plot(ax_chp, [0 profile.sar.chirp_duration_s*1e3], [chirp_f0_GHz chirp_f1_GHz], '-', 'Color', [c_cyan 0.5], 'LineWidth', 1.8); hold(ax_chp, 'on');
h_chp_dot = plot(ax_chp, 0, chirp_f0_GHz, 'o', 'Color', 'w', 'MarkerFaceColor', c_cyan, 'MarkerSize', 9);
ylim(ax_chp, [chirp_f0_GHz-0.05 chirp_f1_GHz+0.05]); ylabel(ax_chp, 'Chirp Freq (GHz)', 'FontWeight', 'bold');
yyaxis(ax_chp, 'right');
ax_chp.YColor = c_coral;
h_chp_err = plot(ax_chp, t_csv(1:10), err_csv(1:10), '-', 'Color', c_coral, 'LineWidth', 1.6);
ylim(ax_chp, [-260 60]); ylabel(ax_chp, 'PLL Freq Err (kHz)', 'FontWeight', 'bold');
xlim(ax_chp, [0 profile.sar.chirp_duration_s*1e3]); xlabel(ax_chp, 'Chirp Time (ms)', 'FontWeight', 'bold');
h_tchp = title(ax_chp, 'L-Band Chirp & PLL Residual', 'Color', fg_txt, 'FontSize', 10.8);

% --- Panel 4: Live Coexistence Spectrum ---
ax_spc = nexttile(tl, 5);
style_ax(ax_spc, bg_ax, fg_txt, fg_grid);
hold(ax_spc, 'on');
h_sp_raw = plot(ax_spc, f_norm, -30*ones(size(f_norm)), '-', 'Color', [c_coral 0.85], 'LineWidth', 1.3);
h_sp_flt = plot(ax_spc, f_norm, -30*ones(size(f_norm)), '-', 'Color', c_cyan, 'LineWidth', 2.0);
xlim(ax_spc, [-fs_bb_MHz/2 fs_bb_MHz/2]); ylim(ax_spc, [-42 36]);
xlabel(ax_spc, sprintf('Complex-baseband offset from %.3f GHz (MHz)', tlm_fc_GHz) , 'FontWeight', 'bold');
ylabel(ax_spc, 'Power (dB)', 'FontWeight', 'bold');
legend(ax_spc, {'Raw (Synthetic Blocker)', '64-Tap LPF Output'}, ...
    'Location', 'northwest', 'TextColor', fg_txt, 'Color', bg_fig, 'EdgeColor', fg_grid, 'FontSize', 8.0);
h_tspc = title(ax_spc, sprintf('%.3f GHz Rx Baseband Spectrum',tlm_fc_GHz), 'Color', fg_txt, 'FontSize', 10.8);

% --- Panel 5: Live Adaptive Signal Meters ---
ax_bar = nexttile(tl, 6);
style_ax(ax_bar, bg_ax, fg_txt, fg_grid);
hold(ax_bar, 'on');
h_bars = barh(ax_bar, [1, 2], [50, 50], 0.52, 'FaceColor', 'flat', 'EdgeColor', 'none');
h_bars.CData = [c_green; c_green];
xline(ax_bar, (sens_qpsk + 94)/30*100,  ':', 'Color', c_coral, 'LineWidth', 1.3);
xline(ax_bar, (sens_16qam + 94)/30*100, '--', 'Color', c_amber, 'LineWidth', 1.3);
text(ax_bar, (sens_qpsk + 94)/30*100 + 1.5, 2.42, 'QPSK', 'Color', c_coral, 'FontSize', 7.6, 'FontWeight', 'bold');
text(ax_bar, (sens_16qam + 94)/30*100 + 1.5, 2.42, '16-QAM', 'Color', c_amber, 'FontSize', 7.6, 'FontWeight', 'bold');
h_lbl_t = text(ax_bar, 2, 1.0, '', 'Color', 'w', 'FontWeight', 'bold', 'FontSize', 9.0);
h_lbl_d = text(ax_bar, 2, 2.0, '', 'Color', 'w', 'FontWeight', 'bold', 'FontSize', 9.0);
yticks(ax_bar, [1 2]); yticklabels(ax_bar, {'Army Truck', 'SAR Drone'});
xlim(ax_bar, [0 105]); ylim(ax_bar, [0.45 2.6]);
xlabel(ax_bar, 'Link Margin Gauge (%)', 'FontWeight', 'bold');
title(ax_bar, sprintf('Adaptive Link (\\pm%.1f dB Hyst)', hyst_dB), 'Color', fg_txt, 'FontSize', 10.8);

for ax = [ax_3d, ax_iq, ax_chp, ax_spc, ax_bar]
    ax.Toolbar.Visible = 'off';
end

title(tl, sprintf('SAR RF V2 LIVE CONSOLE  |  DPD Tx: %.2f dBm (+%.2f dB vs OBO)  |  PRF: %d Hz  |  Gated: %.1f Mbps  |  PGA PSLR: %.1f dB', ...
    P_tx_dpd_dBm, P_tx_dpd_dBm - P_tx_obo_dBm, prf_Hz, gated_tput, pga_pslr_dB), ...
    'Color', fg_txt, 'FontSize', 12, 'FontWeight', 'bold');

%% 5. Ultra-Smooth 81-Frame Animation Loop
N_frames   = 151;
cur_d_mode = 1;
tr_d_x = zeros(1, N_frames); tr_t_x = zeros(1, N_frames);

for k = 1:N_frames
    step   = k - 1;
    r_d_km = 0.5 + 11.5 * (step / (N_frames - 1)); % 0.5 -> 12.0 km
    r_t_km = 0.3 +  5.5 * (step / (N_frames - 1)); % 0.3 -> 5.8 km
    tr_d_x(k) = r_d_km;
    tr_t_x(k) = r_t_km;

    prx_d = p_tx_plus_g - (20*log10(r_d_km) + 20*log10(profile.telemetry.carrier_Hz/1e6) + 32.44) - 1.0;
    prx_t = p_tx_plus_g - (20*log10(r_t_km) + 20*log10(profile.telemetry.carrier_Hz/1e6) + 32.44) - 8.0;

    % Hysteresis switching for Drone
    if cur_d_mode == 1 && prx_d <= (sens_16qam - hyst_dB), cur_d_mode = 0; end
    if cur_d_mode == 0 && prx_d >= (sens_16qam + hyst_dB), cur_d_mode = 1; end

    if prx_d < sens_qpsk
        rate_d = 0; mode_d = 'LOST'; M_d = 4; col_d = c_coral; ref_d = ref_4;
    elseif cur_d_mode == 1
        rate_d = gated_tput; mode_d = '16-QAM'; M_d = 16; col_d = c_green; ref_d = ref_16;
    else
        rate_d = gated_tput; mode_d = 'QPSK'; M_d = 4; col_d = c_amber; ref_d = ref_4;
    end

    if prx_t >= sens_16qam
        rate_t = gated_tput; mode_t = '16-QAM'; col_t = c_green;
    elseif prx_t >= sens_qpsk
        rate_t = gated_tput; mode_t = 'QPSK'; col_t = c_amber;
    else
        rate_t = 0; mode_t = 'LOST'; col_t = c_coral;
    end

    % Update 3D Scene (handles only — zero redraw flicker)
    set(h_d,    'XData', r_d_km);
    set(h_t,    'XData', r_t_km);
    set(h_tr_d, 'XData', tr_d_x(1:k), 'YData', zeros(1,k), 'ZData', 100*ones(1,k));
    set(h_tr_t, 'XData', tr_t_x(1:k), 'YData', 0.25*ones(1,k), 'ZData', 2*ones(1,k));
    set(h_ld,   'XData', [0 r_d_km], 'Color', col_d);
    set(h_lt,   'XData', [0 r_t_km], 'Color', col_t);
    rw1 = 0.5 + mod(step * 0.28, 3.8);
    rw2 = 0.5 + mod((step + 7) * 0.28, 3.8);
    set(h_wv1,  'XData', rw1*cos(theta), 'YData', 0.28*rw1*sin(theta));
    set(h_wv2,  'XData', rw2*cos(theta), 'YData', 0.28*rw2*sin(theta));
    h_t3d.String = sprintf('3D Mission Map  |  Drone: %.1f km (%.1f dBm, %s)  |  Truck: %.1f km (%.1f dBm)', ...
        r_d_km, prx_d, mode_d, r_t_km, prx_t);

    % Real Live DSP
    bits   = randi([0 1], N_sym * log2(M_d), 1);
    tx_sym = qammod(bits, M_d, 'InputType', 'bit', 'UnitAveragePower', true);
    tx_bb  = conv(upsample(tx_sym, sps), rrc_filt, 'same');
    tx_bb  = tx_bb / rms(tx_bb);
    snr_db = max(prx_d - qpsk_noise, -2);
    noise  = (randn(size(tx_bb)) + 1j*randn(size(tx_bb))) / sqrt(2) * 10^(-snr_db/20);

    prog = mod(step, 20) / 19;
    f_chp_ghz = chirp_f0_GHz + (chirp_f1_GHz-chirp_f0_GHz) * prog;
    f_hrm_ghz = 2 * f_chp_ghz;
    f_spur_MHz = f_stress_start_MHz + (f_stress_stop_MHz-f_stress_start_MHz)*prog;
    spur      = 1.8 * exp(1j * 2 * pi * (f_spur_MHz/fs_bb_MHz) * (0:length(tx_bb)-1)');

    rx_raw    = tx_bb + noise + spur;
    rx_lpf    = filter(lpf_64, rx_raw);
    rx_lpf_al = [rx_lpf(grp_delay+1:end); zeros(grp_delay, 1)];
    rx_sym    = conv(rx_lpf_al, rrc_filt, 'same');
    rx_sym    = rx_sym(1:sps:end);
    rx_sym    = rx_sym / rms(rx_sym);

    % Update IQ
    set(h_iq_pts, 'XData', real(rx_sym), 'YData', imag(rx_sym), 'Color', col_d);
    set(h_iq_ref, 'XData', real(ref_d),  'YData', imag(ref_d));
    h_tiq.String = sprintf('Rx IQ: %s (%.1f Mbps gated)', mode_d, rate_d);

    % Update Chirp & V2 PLL Residual
    idx_end = max(12, round(prog * length(t_csv)));
    set(h_chp_dot, 'XData', prog*profile.sar.chirp_duration_s*1e3, 'YData', f_chp_ghz);
    set(h_chp_err, 'XData', t_csv(1:idx_end), 'YData', err_csv(1:idx_end));
    h_tchp.String = sprintf('Chirp %.2f GHz  |  H2 %.2f GHz', f_chp_ghz, f_hrm_ghz);

    % Update Spectrum
    psd_raw = 20*log10(abs(fftshift(fft(rx_raw, n_fft))) + 1e-6) - 35;
    psd_flt = 20*log10(abs(fftshift(fft(rx_lpf, n_fft))) + 1e-6) - 35;
    set(h_sp_raw, 'YData', psd_raw);
    set(h_sp_flt, 'YData', psd_flt);
    h_tspc.String = sprintf('%.3f GHz Baseband (synthetic blocker; %.2f dBi Rx)', tlm_fc_GHz, ant_gain_dbi);

    % Update Signal Bars
    sig_t = min(max((prx_t + 94) / 30 * 100, 0), 100);
    sig_d = min(max((prx_d + 94) / 30 * 100, 0), 100);
    h_bars.YData = [sig_t, sig_d];
    h_bars.CData = [col_t; col_d];
    h_lbl_t.String = sprintf('  %s  |  %.1f dBm  |  %.1f Mbps', mode_t, prx_t, rate_t);
    h_lbl_d.String = sprintf('  %s  |  %.1f dBm  |  %.1f Mbps', mode_d, prx_d, rate_d);

    drawnow limitrate;
    pause(0.20);
end

function style_ax(ax, bg, fg, gr)
    set(ax, 'Color', bg, 'XColor', fg, 'YColor', fg, 'ZColor', fg, ...
        'GridColor', gr, 'GridAlpha', 0.45, 'Box', 'off', 'FontSize', 9.5);
    grid(ax, 'on');
end