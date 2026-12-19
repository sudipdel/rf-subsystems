%% Big, Clear, Data-Driven Live RF Simulator (No '...' Toolbars)
clear; clc; close all;

[~, cur_dir] = fileparts(pwd);
base_dir = pwd;
if strcmp(cur_dir, 'matlab'), base_dir = fileparts(pwd); end
data_dir = fullfile(base_dir, 'data');

%% 1. Load Real Saved Outputs from data/ (Synced to Main v1)
chirp_tbl = readtable(fullfile(data_dir, 'chirp_phase_error.csv'));
t_csv = chirp_tbl{:, 1};
err_csv = chirp_tbl{:, 2};

% Step 1 / Step 5 baseline: P_tx = 16.43 dBm, G_tx = 3 dBi, G_rx = 8 dBi
p_tx_plus_g = 16.43 + 3.0 + 8.0;  % 27.43 dBm
sens_16qam = -82.767; sens_qpsk = -87.417; rx_nf_db = 4.101;
ant_gain_dbi = 9.09;              % Upgrade 3 realised array gain

%% 2. Real DSP Chain (RRC + 64-Tap Hamming FIR Harmonic Filter)
sps = 8;
rrc_filt = rcosdesign(0.35, 6, sps, 'sqrt');
lpf_64 = designfilt('lowpassfir', 'FilterOrder', 64, 'CutoffFrequency', 0.22, 'Window', 'hamming');
grp_delay = 32;

%% 3. Maximized Compact Layout (Bigger Plots, Zero '...' Toolbars)
fig = figure('Color', 'w', 'Name', 'SAR RF Data-Driven Simulator', ...
    'Position', [30 40 1260 700]);
tl = tiledlayout(fig, 2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');

ax_3d  = nexttile(tl, [1 2]);
hold(ax_3d, 'on'); grid(ax_3d, 'on'); view(ax_3d, -35, 22);
plot3(ax_3d, [0 0], [0 0], [0 18], 'r-', 'LineWidth', 5);
plot3(ax_3d, 0, 0, 18, 'r^', 'MarkerSize', 12, 'MarkerFaceColor', 'r');
h_d  = plot3(ax_3d, 0.5, 0, 100, 'bo', 'MarkerSize', 12, 'MarkerFaceColor', [0 0.45 0.74]);
h_t  = plot3(ax_3d, 0.3, 0.2, 2, 'gs', 'MarkerSize', 12, 'MarkerFaceColor', [0.2 0.55 0.2]);
h_ld = plot3(ax_3d, [0 0.5], [0 0], [18 100], 'b--', 'LineWidth', 1.8);
h_lt = plot3(ax_3d, [0 0.3], [0 0.2], [18 2], 'g--', 'LineWidth', 1.8);
theta = linspace(0, 2*pi, 40);
h_wv = plot3(ax_3d, cos(theta), sin(theta), zeros(size(theta))+18, 'r:', 'LineWidth', 1.5);
xlim(ax_3d, [0 9]); ylim(ax_3d, [-1 1]); zlim(ax_3d, [0 120]);
xlabel(ax_3d, 'Distance (km)'); ylabel(ax_3d, 'Cross-Track (km)'); zlabel(ax_3d, 'Altitude (m)');
legend(ax_3d, {'Tower', '9.09 dBi Array', 'SAR Drone (100m)', 'Army Truck (2m)'}, 'Location', 'northeast');
set(ax_3d, 'FontSize', 11);

ax_iq  = nexttile(tl);
ax_chp = nexttile(tl);
ax_spc = nexttile(tl);
ax_bar = nexttile(tl);

for ax = [ax_3d, ax_iq, ax_chp, ax_spc, ax_bar]
    ax.Toolbar.Visible = 'off';
end

N_sym = 200; n_fft = 1024;
f_norm = linspace(-0.5, 0.5, n_fft) * 48;

%% 4. Live Loop (51 Frames, ~15-20s)
for step = 0:50
    r_d_km = 0.5 + 0.17 * step; % 0.5 km -> 9.0 km
    r_t_km = 0.3 + 0.09 * step; % 0.3 km -> 4.8 km

    prx_d = p_tx_plus_g - (20*log10(r_d_km) + 20*log10(2400) + 32.44) - 1.0;
    prx_t = p_tx_plus_g - (20*log10(r_t_km) + 20*log10(2400) + 32.44) - 8.0;
    [rate_d, mode_d, M_d] = link_state(prx_d, sens_16qam, sens_qpsk);
    [rate_t, mode_t, ~]   = link_state(prx_t, sens_16qam, sens_qpsk);

    set(h_d,  'XData', r_d_km);
    set(h_t,  'XData', r_t_km);
    set(h_ld, 'XData', [0 r_d_km]);
    set(h_lt, 'XData', [0 r_t_km]);
    rw = 0.4 + mod(step, 6) * 0.5;
    set(h_wv, 'XData', rw*cos(theta), 'YData', 0.25*rw*sin(theta));
    title(ax_3d, sprintf('3D RF Scenario | Drone: %.1f km (%.1f dBm) | Truck: %.1f km (%.1f dBm)', ...
        r_d_km, prx_d, r_t_km, prx_t), 'FontSize', 12);

    % Real Live DSP
    bits = randi([0 1], N_sym * log2(M_d), 1);
    tx_sym = qammod(bits, M_d, 'InputType', 'bit', 'UnitAveragePower', true);
    tx_bb = conv(upsample(tx_sym, sps), rrc_filt, 'same');
    tx_bb = tx_bb / rms(tx_bb);

    snr_db = max(prx_d - (-100.81 + (rx_nf_db - 4.105)), -2);
    noise = (randn(size(tx_bb)) + 1j*randn(size(tx_bb))) / sqrt(2) * 10^(-snr_db/20);

    prog = mod(step, 15) / 14;
    f_chp_ghz = 1.25 + 0.20 * prog;
    f_hrm_ghz = 2 * f_chp_ghz;
    f_spur_norm = 0.28 + 0.16 * prog;
    spur = 1.8 * exp(1j * 2 * pi * f_spur_norm * (0:length(tx_bb)-1)');

    rx_raw = tx_bb + noise + spur;
    rx_lpf = filter(lpf_64, rx_raw);
    rx_lpf_al = [rx_lpf(grp_delay+1:end); zeros(grp_delay, 1)];
    rx_sym = conv(rx_lpf_al, rrc_filt, 'same');
    rx_sym = rx_sym(1:sps:end);
    rx_sym = rx_sym / rms(rx_sym);

    % Panel 3: IQ Constellation
    plot(ax_iq, real(rx_sym), imag(rx_sym), '.', 'Color', [0 0.45 0.74], 'MarkerSize', 11);
    grid(ax_iq, 'on'); axis(ax_iq, [-2 2 -2 2]); axis(ax_iq, 'square');
    set(ax_iq, 'FontSize', 11);
    title(ax_iq, sprintf('Rx Constellation: %s (%.0f Mbps)', mode_d, rate_d), 'FontSize', 12);

    % Panel 4: Saved Simulink Chirp & Error CSV
    idx_end = max(10, round(prog * length(t_csv)));
    yyaxis(ax_chp, 'left');
    plot(ax_chp, linspace(0, 1, 50), linspace(1.25, 1.45, 50), 'b-', 'LineWidth', 1.8); hold(ax_chp, 'on');
    plot(ax_chp, prog, f_chp_ghz, 'bo', 'MarkerFaceColor', 'b', 'MarkerSize', 9); hold(ax_chp, 'off');
    ylim(ax_chp, [1.20 1.50]); ylabel(ax_chp, 'Chirp (GHz)');
    yyaxis(ax_chp, 'right');
    plot(ax_chp, linspace(0, prog, idx_end), err_csv(1:idx_end), 'r-', 'LineWidth', 1.6);
    ylabel(ax_chp, 'Chirp Err (CSV)'); grid(ax_chp, 'on'); set(ax_chp, 'FontSize', 11);
    title(ax_chp, sprintf('Chirp %.2f GHz | 2nd Harm %.2f GHz', f_chp_ghz, f_hrm_ghz), 'FontSize', 12);

    % Panel 5: Live FFT Spectrum
    psd_raw = 20*log10(abs(fftshift(fft(rx_raw, n_fft))) + 1e-6) - 35;
    psd_flt = 20*log10(abs(fftshift(fft(rx_lpf, n_fft))) + 1e-6) - 35;
    plot(ax_spc, f_norm, psd_raw, 'r-', 'LineWidth', 1.3); hold(ax_spc, 'on');
    plot(ax_spc, f_norm, psd_flt, 'b-', 'LineWidth', 2.0); hold(ax_spc, 'off');
    grid(ax_spc, 'on'); xlim(ax_spc, [-24 24]); ylim(ax_spc, [-40 35]);
    xlabel(ax_spc, 'Offset from 2.48 GHz (MHz)'); set(ax_spc, 'FontSize', 11);
    title(ax_spc, sprintf('Tower Rx (%.2f dBi): Red=Harm | Blue=64-tap LPF', ant_gain_dbi), 'FontSize', 12);

    % Panel 6: Signal & Data Rate Bars
    sig_d = min(max((prx_d + 90) / 25 * 100, 0), 100);
    sig_t = min(max((prx_t + 90) / 25 * 100, 0), 100);
    barh(ax_bar, [sig_t, sig_d], 0.55);
    set(ax_bar, 'YTickLabel', {sprintf('Truck: %.0f Mbps (%s)', rate_t, mode_t), ...
                               sprintf('Drone: %.0f Mbps (%s)', rate_d, mode_d)}, 'FontSize', 11);
    xlim(ax_bar, [0 105]); xlabel(ax_bar, 'Signal Strength (%)');
    title(ax_bar, 'Live Adaptive Link Status', 'FontSize', 12); grid(ax_bar, 'on');

    drawnow; pause(0.25);
end

function [rate, mode, M] = link_state(p, s16, sq)
    if p >= s16,     rate = 12; mode = '16-QAM';    M = 16;
    elseif p >= sq,  rate = 12; mode = 'QPSK Safe'; M = 4;
    else,            rate = 0;  mode = 'LOST';      M = 4;
    end
end