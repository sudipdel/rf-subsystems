%% Upgrade 5: Live Moving SAR Drone Scan & Progressive Aperture Focusing
% NOTE: the 1 ms PLL error record is mapped onto the 0.85 us simulated pulse and reused as
% pulse-to-pulse phase. This is an illustrative stress test, NOT a prediction of the PLL's effect.
clear; clc; close all;

[~, cur_dir] = fileparts(pwd);
base_dir = pwd;
if strcmp(cur_dir, 'matlab'), base_dir = fileparts(pwd); end
data_dir = fullfile(base_dir, 'data');

%% 1. Load Real Saved Chirp Error & Set L-Band SAR Parameters
chirp_tbl = readtable(fullfile(data_dir, 'chirp_phase_error.csv'));
t_csv = chirp_tbl{:, 1}; err_raw = chirp_tbl{:, 2};
if max(abs(err_raw)) > 100
    phi_csv = cumsum(2 * pi * err_raw * mean(diff(t_csv)));
    phi_csv = phi_csv - mean(phi_csv);
else
    phi_csv = err_raw - mean(err_raw);
end

c = 3e8; fc = 1.35e9; B = 200e6; fs = 300e6;
N_rg = 256; N_az = 64; T_p = N_rg / fs; Kr = B / T_p;
t_fast = linspace(-0.5, 0.5, N_rg) * T_p;
R_ref = 500; r_axis = R_ref + (t_fast * c / 2);
x_plat = linspace(-40, 40, N_az);
targets = [485, -12; 500, 0; 515, 12];

phi_fast = interp1(linspace(t_fast(1), t_fast(end), length(phi_csv)), phi_csv, t_fast, 'linear', 0);
phi_slow = interp1(linspace(1, N_az, length(phi_csv)), phi_csv, 1:N_az, 'linear', 0);

%% 2. Precompute Range-Compressed Pulses (CSV error mapped onto the pulse: illustrative)
ref_chirp = exp(1j * pi * Kr * t_fast.^2);
H_rg = conj(fft(ref_chirp));
rc_all = zeros(N_az, N_rg);

for m = 1:N_az
    raw_m = zeros(1, N_rg);
    for k = 1:size(targets, 1)
        R_k = sqrt(targets(k, 1)^2 + (x_plat(m) - targets(k, 2))^2);
        tau = 2 * (R_k - R_ref) / c;
        t_sh = t_fast - tau;
        win = abs(t_sh) <= T_p * 0.45;
        raw_m = raw_m + win .* exp(1j * pi * Kr * t_sh.^2) .* exp(-1j * 4 * pi * fc * R_k / c) ...
            .* exp(1j * (phi_fast + phi_slow(m)));
    end
    rc_all(m, :) = fftshift(ifft(fft(raw_m) .* H_rg));
end

%% 3. Build 3-Panel Live Animation Window
fig = figure('Color', 'w', 'Name', 'Live Moving SAR Imaging Simulator', 'Position', [30 50 1260 620]);
tl = tiledlayout(fig, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');

% Panel 1: 3D Flying Drone + Radar Beam
ax1 = nexttile(tl);
hold(ax1, 'on'); grid(ax1, 'on'); view(ax1, -35, 24);
plot3(ax1, targets(:,1), targets(:,2), zeros(3,1), 'r^', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
plot3(ax1, zeros(N_az,1)+460, x_plat', zeros(N_az,1)+100, 'b:', 'LineWidth', 1.2);
h_drn = plot3(ax1, 460, x_plat(1), 100, 'bo', 'MarkerSize', 11, 'MarkerFaceColor', [0 0.45 0.74]);
h_bm1 = plot3(ax1, [460 485], [x_plat(1) -12], [100 0], 'r--', 'LineWidth', 1.2);
h_bm2 = plot3(ax1, [460 515], [x_plat(1)  12], [100 0], 'r--', 'LineWidth', 1.2);
xlim(ax1, [450 530]); ylim(ax1, [-45 45]); zlim(ax1, [0 115]);
xlabel(ax1, 'Range (m)'); ylabel(ax1, 'Azimuth (m)'); zlabel(ax1, 'Alt (m)');

% Panel 2 & 3
ax2 = nexttile(tl);
ax3 = nexttile(tl);

%% 4. Animate Synthetic Aperture Growth (m = 4 -> 64)
for m = 4:2:N_az
    % Update Drone & Radar Beam
    set(h_drn, 'YData', x_plat(m));
    set(h_bm1, 'YData', [x_plat(m) -12]);
    set(h_bm2, 'YData', [x_plat(m)  12]);
    title(ax1, sprintf('SAR Drone Pass | Azimuth = %.1f m (%d/%d pulses)', x_plat(m), m, N_az));

    % Live Range-Compressed Waterfall (Pulses 1..m)
    rc_view = zeros(N_az, N_rg);
    rc_view(1:m, :) = rc_all(1:m, :);
    rc_db = 20*log10(abs(rc_view) / max(abs(rc_all(:))) + 1e-6);
    imagesc(ax2, r_axis, x_plat, rc_db, [-35 0]); colormap(ax2, 'turbo');
    xlim(ax2, [470 530]); ylim(ax2, [-40 40]);
    xlabel(ax2, 'Slant Range (m)'); ylabel(ax2, 'Drone Position (m)');
    title(ax2, 'Live Range-Compressed Echoes');

    % Progressive 2D Azimuth Focusing Using Pulses 1..m
    img_m = zeros(N_az, N_rg);
    for r = 1:N_rg
        az_ref = exp(-1j * 4 * pi * fc * sqrt(r_axis(r)^2 + x_plat.^2)' / c);
        img_m(:, r) = fftshift(ifft(fft(rc_view(:, r)) .* conj(fft(az_ref))));
    end
    img_db = 20*log10(abs(img_m) / max(abs(img_m(:))) + 1e-6);
    imagesc(ax3, r_axis, x_plat, img_db, [-30 0]); colormap(ax3, 'turbo');
    xlim(ax3, [470 530]); ylim(ax3, [-25 25]);
    xlabel(ax3, 'Slant Range (m)'); ylabel(ax3, 'Azimuth (m)');
    title(ax3, sprintf('Focused SAR Image (Aperture = %.0f m, illustrative CSV error)', x_plat(m) - x_plat(1)));

    drawnow; pause(0.2);
end
fprintf('Live SAR scan complete!\n');