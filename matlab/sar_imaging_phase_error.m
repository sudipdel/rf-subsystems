%% Upgrade 4: L-Band SAR 2D Point-Target Imaging Using data/chirp_phase_error.csv
% NOTE: the 1 ms PLL error record is mapped onto the 0.85 us simulated pulse and reused as
% pulse-to-pulse phase. This is an illustrative stress test, NOT a prediction of the PLL's effect.
clear; clc; close all;

[~, cur_dir] = fileparts(pwd);
base_dir = pwd;
if strcmp(cur_dir, 'matlab'), base_dir = fileparts(pwd); end
data_dir = fullfile(base_dir, 'data');
res_dir  = fullfile(base_dir, 'results');

%% 1. Load Real Saved Chirp Error from Step 8
chirp_tbl = readtable(fullfile(data_dir, 'chirp_phase_error.csv'));
t_csv   = chirp_tbl{:, 1};
err_raw = chirp_tbl{:, 2};

% Convert to phase error (rad) whether CSV stores rad or Hz
if max(abs(err_raw)) > 100
    dt_csv = mean(diff(t_csv));
    phi_csv = cumsum(2 * pi * err_raw * dt_csv);
    phi_csv = phi_csv - mean(phi_csv);
else
    phi_csv = err_raw - mean(err_raw);
end
fprintf('Loaded chirp_phase_error.csv: %d samples | RMS phase err = %.3f deg\n', ...
    length(phi_csv), rad2deg(rms(phi_csv)));

%% 2. L-Band SAR Geometry & Chirp Parameters (1.25 - 1.45 GHz)
c      = 3e8;
fc     = 1.35e9;          % Center frequency (Hz)
B      = 200e6;           % Chirp bandwidth (Hz) -> 0.75 m range resolution
fs     = 300e6;           % Fast-time sample rate (Hz)
N_rg   = 256;             % Range samples
N_az   = 64;              % Azimuth pulses
T_p    = N_rg / fs;       % Effective fast-time window
Kr     = B / T_p;         % Chirp slope

t_fast = linspace(-0.5, 0.5, N_rg) * T_p;
R_ref  = 500;             % Reference slant range (m)
r_axis = R_ref + (t_fast * c / 2);
x_plat = linspace(-40, 40, N_az); % 80 m synthetic aperture

% 3 Point Targets: [Range_m, Azimuth_m]
targets = [485, -12; 500, 0; 515, 12];

% Interpolate CSV phase error onto fast-time & slow-time
phi_fast_nom = interp1(linspace(t_fast(1), t_fast(end), length(phi_csv)), phi_csv, t_fast, 'linear', 0);
phi_slow_nom = interp1(linspace(1, N_az, length(phi_csv)), phi_csv, 1:N_az, 'linear', 0);

%% 3. Synthesize Raw SAR Echoes (Ideal vs. Nominal PLL vs. 5x Stressed PLL)
raw_ideal  = zeros(N_az, N_rg);
raw_nom    = zeros(N_az, N_rg);
raw_stress = zeros(N_az, N_rg);

for m = 1:N_az
    for k = 1:size(targets, 1)
        R_k = sqrt(targets(k, 1)^2 + (x_plat(m) - targets(k, 2))^2);
        tau = 2 * (R_k - R_ref) / c;
        t_sh = t_fast - tau;
        win = abs(t_sh) <= T_p * 0.45;
        echo_ideal = win .* exp(1j * pi * Kr * t_sh.^2) .* exp(-1j * 4 * pi * fc * R_k / c);

        raw_ideal(m, :)  = raw_ideal(m, :)  + echo_ideal;
        raw_nom(m, :)    = raw_nom(m, :)    + echo_ideal .* exp(1j * (phi_fast_nom + phi_slow_nom(m)));
        raw_stress(m, :) = raw_stress(m, :) + echo_ideal .* exp(1j * 5 * (phi_fast_nom + phi_slow_nom(m)));
    end
end

%% 4. 2D Matched-Filter Compression (Range FFT + Azimuth Focusing)
ref_chirp = exp(1j * pi * Kr * t_fast.^2);
H_rg = conj(fft(ref_chirp));

img_ideal  = sar_compress(raw_ideal,  H_rg, r_axis, x_plat, fc, c);
img_nom    = sar_compress(raw_nom,    H_rg, r_axis, x_plat, fc, c);
img_stress = sar_compress(raw_stress, H_rg, r_axis, x_plat, fc, c);

% Normalize to dB relative to ideal peak
pk = max(abs(img_ideal(:)));
db_ideal  = 20 * log10(abs(img_ideal)  / pk + 1e-6);
db_nom    = 20 * log10(abs(img_nom)    / pk + 1e-6);
db_stress = 20 * log10(abs(img_stress) / pk + 1e-6);

%% 5. Plot 2x2 SAR Imaging Comparison
fig = figure('Color', 'w', 'Position', [60 60 1150 680]);
tl = tiledlayout(fig, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

ax1 = nexttile(tl);
imagesc(ax1, r_axis, x_plat, db_ideal, [-35 0]); colormap(ax1, 'turbo'); colorbar(ax1);
xlim(ax1, [470 530]); ylim(ax1, [-25 25]);
xlabel(ax1, 'Slant Range (m)'); ylabel(ax1, 'Azimuth (m)');
title(ax1, 'Ideal L-Band Chirp (Focused 0.75 m)');

ax2 = nexttile(tl);
imagesc(ax2, r_axis, x_plat, db_stress, [-35 0]); colormap(ax2, 'turbo'); colorbar(ax2);
xlim(ax2, [470 530]); ylim(ax2, [-25 25]);
xlabel(ax2, 'Slant Range (m)'); ylabel(ax2, 'Azimuth (m)');
title(ax2, 'Stress Test: CSV Phase Error x5 (illustrative)');

ax3 = nexttile(tl);
mid_az = round(N_az / 2);
plot(ax3, r_axis, db_ideal(mid_az, :), 'b-', 'LineWidth', 1.6); hold(ax3, 'on');
plot(ax3, r_axis, db_nom(mid_az, :),   'g--', 'LineWidth', 1.4);
plot(ax3, r_axis, db_stress(mid_az, :),'r:', 'LineWidth', 1.6);
hold(ax3, 'off'); grid(ax3, 'on');
xlim(ax3, [490 510]); ylim(ax3, [-35 2]);
xlabel(ax3, 'Slant Range (m)'); ylabel(ax3, 'Amplitude (dB)');
legend(ax3, {'Ideal', 'CSV error (mapped to pulse)', '5x stressed (illustrative)'}, 'Location', 'northeast');
title(ax3, 'Range Impulse Response Cut (Center Target)');

ax4 = nexttile(tl);
mid_rg = round(N_rg / 2);
plot(ax4, x_plat, db_ideal(:, mid_rg), 'b-', 'LineWidth', 1.6); hold(ax4, 'on');
plot(ax4, x_plat, db_nom(:, mid_rg),   'g--', 'LineWidth', 1.4);
plot(ax4, x_plat, db_stress(:, mid_rg),'r:', 'LineWidth', 1.6);
hold(ax4, 'off'); grid(ax4, 'on');
xlim(ax4, [-20 20]); ylim(ax4, [-35 2]);
xlabel(ax4, 'Azimuth Cross-Range (m)'); ylabel(ax4, 'Amplitude (dB)');
legend(ax4, {'Ideal', 'CSV error (mapped to pulse)', '5x stressed (illustrative)'}, 'Location', 'northeast');
title(ax4, 'Azimuth Cross-Range Cut (Sidelobe Impact)');

exportgraphics(fig, fullfile(res_dir, 'upgrade4_sar_imaging.png'), 'Resolution', 150);
fprintf('Saved results/upgrade4_sar_imaging.png — PASS\n');

function img = sar_compress(raw, H_rg, r_axis, x_plat, fc, c)
    [N_az, N_rg] = size(raw);
    % 1. Range compression
    rc = zeros(N_az, N_rg);
    for m = 1:N_az
        rc(m, :) = fftshift(ifft(fft(raw(m, :)) .* H_rg));
    end
    % 2. Azimuth matched filter
    img = zeros(N_az, N_rg);
    for r = 1:N_rg
        az_ref = exp(-1j * 4 * pi * fc * sqrt(r_axis(r)^2 + x_plat.^2)' / c);
        img(:, r) = fftshift(ifft(fft(rc(:, r)) .* conj(fft(az_ref))));
    end
end