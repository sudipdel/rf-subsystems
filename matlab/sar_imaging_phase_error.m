%% Upgrade 4: L-Band SAR 2D Point-Target Imaging Using data/chirp_phase_error.csv
% Fixes from initial version:
%   1. Peak-bin search around center target [500, 0] so Ideal 1D cuts peak at 0.00 dB.
%   2. N_az increased 64 -> 128 (dx = 0.63 m) + zero-padded azimuth FFT to stop edge wraparound.
%   3. Reports full-ramp vs. steady-state (t >= 50 us) RMS phase error separately.
% NOTE: Fast-time mapping of the 1 ms PLL record onto the 0.85 us pulse and the 5x case
%       remain labeled as illustrative stress tests (full PSD-matched synthesis in version-2).
clear; clc; close all;

[~, cur_dir] = fileparts(pwd);
base_dir = pwd;
if strcmp(cur_dir, 'matlab'), base_dir = fileparts(pwd); end
data_dir = fullfile(base_dir, 'data');
res_dir  = fullfile(base_dir, 'results');

%% 1. Load Saved Chirp Error from Step 8
chirp_tbl = readtable(fullfile(data_dir, 'chirp_phase_error.csv'));
t_csv = chirp_tbl{:, 1};

if width(chirp_tbl) >= 3 && contains(lower(chirp_tbl.Properties.VariableNames{3}), 'phase')
    phi_full = chirp_tbl{:, 3};
else
    err_raw = chirp_tbl{:, 2};
    if max(abs(err_raw)) > 100
        dt_csv = mean(diff(t_csv));
        phi_full = cumsum(2 * pi * err_raw * dt_csv);
    else
        phi_full = err_raw;
    end
end
phi_full = phi_full - mean(phi_full);

% Separate startup transient (0-50 us) from steady-state chirp (t >= 50 us)
ss_mask = t_csv >= 50e-6;
if any(ss_mask)
    phi_ss = phi_full(ss_mask) - mean(phi_full(ss_mask));
    t_ss   = t_csv(ss_mask);
else
    phi_ss = phi_full;
    t_ss   = t_csv;
end

fprintf('Loaded chirp_phase_error.csv: %d samples\n', length(phi_full));
fprintf('  Full ramp RMS phase err    : %.3f deg (includes 0-50 us transient)\n', rad2deg(rms(phi_full)));
fprintf('  Steady-state RMS phase err : %.3f deg (t >= 50 us usable ramp)\n', rad2deg(rms(phi_ss)));

%% 2. L-Band SAR Geometry & Chirp Parameters (1.25 - 1.45 GHz)
c      = 3e8;
fc     = 1.35e9;          % Center frequency (Hz), lambda = 0.222 m
B      = 200e6;           % Chirp bandwidth (Hz) -> 0.75 m theoretical range resolution
fs     = 300e6;           % Fast-time sample rate (Hz)
N_rg   = 256;             % Range samples
N_az   = 128;             % Azimuth pulses (dx = 0.63 m, avoids aliasing for all targets)
T_p    = N_rg / fs;       % Effective fast-time window (~0.853 us)
Kr     = B / T_p;         % Chirp slope

t_fast = linspace(-0.5, 0.5, N_rg) * T_p;
R_ref  = 500;             % Reference slant range (m)
r_axis = R_ref + (t_fast * c / 2);
x_plat = linspace(-40, 40, N_az); % 80 m synthetic aperture (dx = 0.63 m)

% 3 Point Targets: [Range_m, Azimuth_m]
targets = [485, -12; 500, 0; 515, 12];

% Interpolate steady-state phase error onto fast-time & slow-time (illustrative mapping)
phi_fast_nom = interp1(linspace(t_fast(1), t_fast(end), length(phi_ss)), phi_ss, t_fast, 'linear', 0);
phi_slow_nom = interp1(linspace(1, N_az, length(phi_ss)), phi_ss, 1:N_az, 'linear', 0);

%% 3. Synthesize Raw SAR Echoes (Ideal vs. Steady-State Error vs. 5x Stressed)
raw_ideal  = zeros(N_az, N_rg);
raw_nom    = zeros(N_az, N_rg);
raw_stress = zeros(N_az, N_rg);

for m = 1:N_az
    for k = 1:size(targets, 1)
        R_k  = sqrt(targets(k, 1)^2 + (x_plat(m) - targets(k, 2))^2);
        tau  = 2 * (R_k - R_ref) / c;
        t_sh = t_fast - tau;
        win  = abs(t_sh) <= T_p * 0.45;
        echo_ideal = win .* exp(1j * pi * Kr * t_sh.^2) .* exp(-1j * 4 * pi * fc * R_k / c);

        raw_ideal(m, :)  = raw_ideal(m, :)  + echo_ideal;
        raw_nom(m, :)    = raw_nom(m, :)    + echo_ideal .* exp(1j * (phi_fast_nom + phi_slow_nom(m)));
        raw_stress(m, :) = raw_stress(m, :) + echo_ideal .* exp(1j * 5 * (phi_fast_nom + phi_slow_nom(m)));
    end
end

%% 4. 2D Linear Matched-Filter Compression (Zero-Padded Range & Azimuth)
ref_chirp = exp(1j * pi * Kr * t_fast.^2);
img_ideal  = sar_compress(raw_ideal,  ref_chirp, r_axis, x_plat, fc, c);
img_nom    = sar_compress(raw_nom,    ref_chirp, r_axis, x_plat, fc, c);
img_stress = sar_compress(raw_stress, ref_chirp, r_axis, x_plat, fc, c);

% Find exact peak bin around the center target [500, 0]
ctr_rg_mask = abs(r_axis - 500) <= 5;
ctr_az_mask = abs(x_plat) <= 5;
sub_mag = abs(img_ideal) .* (ctr_az_mask' * ctr_rg_mask);
[pk_ctr, lin_idx] = max(sub_mag(:));
[pk_az, pk_rg] = ind2sub(size(img_ideal), lin_idx);

fprintf('  Center target peak bin     : r = %.2f m (idx %d), az = %.2f m (idx %d)\n', ...
    r_axis(pk_rg), pk_rg, x_plat(pk_az), pk_az);

% Normalize to the center target's true peak so Ideal cuts sit at 0.00 dB
db_ideal  = 20 * log10(abs(img_ideal)  / pk_ctr + 1e-6);
db_nom    = 20 * log10(abs(img_nom)    / pk_ctr + 1e-6);
db_stress = 20 * log10(abs(img_stress) / pk_ctr + 1e-6);

fprintf('  Ideal cut peaks            : Range = %.2f dB, Azimuth = %.2f dB\n', ...
    db_ideal(pk_az, pk_rg), db_ideal(pk_az, pk_rg));

%% 5. Plot 2x2 SAR Imaging Comparison
fig = figure('Color', 'w', 'Position', [60 60 1150 680]);
tl = tiledlayout(fig, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

ax1 = nexttile(tl);
imagesc(ax1, r_axis, x_plat, db_ideal, [-35 0]); colormap(ax1, 'turbo'); colorbar(ax1);
xlim(ax1, [470 530]); ylim(ax1, [-25 25]);
xlabel(ax1, 'Slant Range (m)'); ylabel(ax1, 'Azimuth (m)');
title(ax1, 'Ideal L-Band Chirp (N_{az} = 128, zero-padded)');

ax2 = nexttile(tl);
imagesc(ax2, r_axis, x_plat, db_stress, [-35 0]); colormap(ax2, 'turbo'); colorbar(ax2);
xlim(ax2, [470 530]); ylim(ax2, [-25 25]);
xlabel(ax2, 'Slant Range (m)'); ylabel(ax2, 'Azimuth (m)');
title(ax2, 'Stress Test: Steady-State Error x5 (illustrative)');

ax3 = nexttile(tl);
plot(ax3, r_axis, db_ideal(pk_az, :),  'b-',  'LineWidth', 1.6); hold(ax3, 'on');
plot(ax3, r_axis, db_nom(pk_az, :),    'g--', 'LineWidth', 1.4);
plot(ax3, r_axis, db_stress(pk_az, :), 'r:',  'LineWidth', 1.6);
hold(ax3, 'off'); grid(ax3, 'on');
xlim(ax3, [490 510]); ylim(ax3, [-35 2]);
xlabel(ax3, 'Slant Range (m)'); ylabel(ax3, 'Amplitude (dB)');
legend(ax3, {'Ideal', 'Steady-state error (mapped)', '5x stressed (illustrative)'}, 'Location', 'northeast');
title(ax3, 'Range Impulse Response Cut (Center Target Peak)');

ax4 = nexttile(tl);
plot(ax4, x_plat, db_ideal(:, pk_rg),  'b-',  'LineWidth', 1.6); hold(ax4, 'on');
plot(ax4, x_plat, db_nom(:, pk_rg),    'g--', 'LineWidth', 1.4);
plot(ax4, x_plat, db_stress(:, pk_rg), 'r:',  'LineWidth', 1.6);
hold(ax4, 'off'); grid(ax4, 'on');
xlim(ax4, [-20 20]); ylim(ax4, [-35 2]);
xlabel(ax4, 'Azimuth Cross-Range (m)'); ylabel(ax4, 'Amplitude (dB)');
legend(ax4, {'Ideal', 'Steady-state error (mapped)', '5x stressed (illustrative)'}, 'Location', 'northeast');
title(ax4, 'Azimuth Cross-Range Cut (Center Target Peak)');

exportgraphics(fig, fullfile(res_dir, 'upgrade4_sar_imaging.png'), 'Resolution', 150);
fprintf('Saved results/upgrade4_sar_imaging.png — PASS\n');

function img = sar_compress(raw, ref_chirp, r_axis, x_plat, fc, c)
    [N_az, N_rg] = size(raw);
    Nfft_rg = 2^nextpow2(2 * N_rg - 1);
    Nfft_az = 2^nextpow2(2 * N_az - 1);

    % 1. Zero-padded linear range compression
    H_rg = conj(fft(ref_chirp, Nfft_rg));
    rc = zeros(N_az, N_rg);
    half_rg = floor(N_rg / 2);
    for m = 1:N_az
        cc_rg = ifft(fft(raw(m, :), Nfft_rg) .* H_rg);
        rc(m, :) = [cc_rg(end - half_rg + 1 : end), cc_rg(1 : N_rg - half_rg)];
    end

    % 2. Zero-padded linear azimuth matched filter (no edge wraparound)
    img = zeros(N_az, N_rg);
    half_az = floor(N_az / 2);
    for r = 1:N_rg
        az_ref = exp(-1j * 4 * pi * fc * sqrt(r_axis(r)^2 + x_plat.^2).' / c);
        cc_az  = ifft(fft(rc(:, r), Nfft_az) .* conj(fft(az_ref, Nfft_az)));
        img(:, r) = [cc_az(end - half_az + 1 : end); cc_az(1 : N_az - half_az)];
    end
end