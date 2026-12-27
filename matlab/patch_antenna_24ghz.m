%% Upgrade 3: 2.44 GHz 2-Element Microstrip Patch Array (60-mil Rogers RO4350B)
% Keeps the 60-mil RO4350B substrate frozen (er=3.48, tanD=0.0037, h=1.524 mm, 1 oz Cu)
% and uses a 2-element linear array (0.70*lambda0 spacing) to boost realised gain
% from ~5.4 dBi to ~8.0-8.5 dBi — directly matching Step 1's 8 dBi ground antenna.
% Also plots S11 (return loss) and S21 (inter-element mutual coupling).
clear; clc; close all;

[~, cur_dir] = fileparts(pwd);
base_dir = pwd;
if strcmp(cur_dir, 'matlab'), base_dir = fileparts(pwd); end
res_dir = fullfile(base_dir, 'results');
data_dir = fullfile(base_dir, 'data');
profile = jsondecode(fileread(fullfile(data_dir,'rf_operating_profile.json')));

%% 1. Locked 60-mil Rogers RO4350B Single Patch Element
c = 3e8;
f_center = profile.telemetry.carrier_Hz; % Must match the configured telemetry carrier
assert(abs(f_center-2.44e9)<1e6, ...
    'The trimmed patch dimensions are validated only near 2.44 GHz; retune before changing the telemetry carrier.');
lambda0  = c / f_center;  % ~122.95 mm
h_board  = 1.524e-3;      % Standard 60-mil RO4350B thickness
er       = 3.48;

sub  = dielectric('Name', 'RO4350B', 'EpsilonR', er, 'LossTangent', 0.0037, 'Thickness', h_board);
cond = metal('Name', 'Copper', 'Conductivity', 5.8e7, 'Thickness', 35e-6);

% Dimensions tuned to center resonance on 2.44 GHz (from prior trim)
W = (c / (2 * f_center)) * sqrt(2 / (er + 1));
eps_eff = (er + 1)/2 + ((er - 1)/2) * (1 + 12 * h_board / W)^(-0.5);
dL = 0.412 * h_board * ((eps_eff + 0.3) * (W/h_board + 0.264)) / ...
    ((eps_eff - 0.258) * (W/h_board + 0.8));
L_est = (c / (2 * f_center * sqrt(eps_eff))) - 2 * dL;

d_elem  = 0.70 * lambda0;   % ~86.07 mm center-to-center
L_tuned = 31.15e-3;         % Trimmed for 2.440 GHz on 60-mil RO4350B

elem = patchMicrostrip( ...
    'Length', L_tuned, ...
    'Width',  W, ...
    'Height', h_board, ...
    'Substrate', sub, ...
    'Conductor', cond, ...
    'GroundPlaneLength', d_elem, ...     % continuous PCB across both elements
    'GroundPlaneWidth',  W + 0.030, ...
    'FeedOffset', [L_tuned * 0.17, 0]);

arr = linearArray('Element', elem, 'NumElements', 2, 'ElementSpacing', d_elem);

%% 2. Build 2-Element Linear Array (0.70 * lambda0 spacing, uniform broadside)
d_elem = 0.70 * lambda0;  % ~86.06 mm (higher gain, lower S21 coupling)
arr = linearArray('Element', elem, 'NumElements', 2, 'ElementSpacing', d_elem);

fprintf('2-Element RO4350B Patch Array:\n');
fprintf('  Element: L = %.2f mm, W = %.2f mm, h = %.3f mm (60 mil)\n', ...
    elem.Length*1e3, elem.Width*1e3, elem.Height*1e3);
fprintf('  Spacing: %.2f mm (0.70 lambda0 at %.3f GHz)\n', d_elem*1e3, f_center/1e9);

%% 3. Broadside Directivity vs. Realised Gain (at 2.44 GHz)
D_arr = pattern(arr, f_center, 0, 90, 'Type', 'directivity');
G_arr = pattern(arr, f_center, 0, 90, 'Type', 'realizedgain');
loss_dB = D_arr - G_arr;
eff_pct = 100 * 10^(-loss_dB / 10);

fprintf('Array Broadside Directivity   : %.2f dBi\n', D_arr);
fprintf('Array Broadside Realised Gain : %.2f dBi \n', G_arr);
fprintf('Total Loss (dielec+Cu+mism.)  : %.2f dB   (Total eff ~ %.1f%%)\n', loss_dB, eff_pct);

fig1 = figure('Color', 'w');
pattern(arr, f_center, 'Type', 'realizedgain');
title(sprintf('Upgrade 3: 2-Element RO4350B Patch Array (%.2f dBi Realised Gain)', G_arr));
exportapp(fig1, fullfile(res_dir, 'upgrade3_patch_antenna.png'));

%% 4. S11 (Return Loss) & S21 (Mutual Coupling) Across 2.32-2.56 GHz
freqs = linspace(2.32e9, 2.56e9, 25);   % 10 MHz steps (fast on MATLAB Online)
S = sparameters(arr, freqs, 50);
s11_dB = 20 * log10(abs(squeeze(S.Parameters(1, 1, :))) + 1e-12);
s21_dB = 20 * log10(abs(squeeze(S.Parameters(2, 1, :))) + 1e-12);

[s11_min, min_idx] = min(s11_dB);
f_res_GHz = freqs(min_idx) / 1e9;
[~, mid_idx] = min(abs(freqs - f_center));
fprintf('S11 min = %.2f dB @ %.3f GHz | S21 @ %.3f GHz = %.2f dB (mutual coupling)\n', ...
    s11_min, f_res_GHz, f_center/1e9, s21_dB(mid_idx));

bw_mask = s11_dB <= -10;
if any(bw_mask)
    f_low  = freqs(find(bw_mask, 1, 'first')) / 1e6;
    f_high = freqs(find(bw_mask, 1, 'last')) / 1e6;
    fprintf('-10 dB Impedance BW = %.1f MHz (%.1f - %.1f MHz)\n', f_high - f_low, f_low, f_high);
end

fig2 = figure('Color', 'w', 'Position', [100 100 780 440]);
xregion(profile.telemetry.band_lower_Hz/1e9, profile.telemetry.band_upper_Hz/1e9, ...
    'FaceColor', [0.85 0.93 1.0], 'FaceAlpha', 0.5, ...
    'DisplayName', sprintf('%.4f–%.4f GHz ISM Band', ...
    profile.telemetry.band_lower_Hz/1e9, profile.telemetry.band_upper_Hz/1e9));
hold on;
plot(freqs/1e9, s11_dB, 'b-o', 'LineWidth', 1.6, 'MarkerSize', 4, 'DisplayName', 'S_{11} (Return Loss)');
plot(freqs/1e9, s21_dB, 'm-s', 'LineWidth', 1.5, 'MarkerSize', 4, 'DisplayName', 'S_{21} (Mutual Coupling)');
yline(-10, 'r--', 'LineWidth', 1.2, 'DisplayName', '-10 dB threshold');
grid on; xlabel('Frequency (GHz)'); ylabel('Magnitude (dB)');
title(sprintf('Upgrade 3: 2-Element Array S_{11} (min %.1f dB) & S_{21} (%.1f dB @ %.3f GHz)', ...
    s11_min, s21_dB(mid_idx), f_center/1e9));
legend('Location', 'southwest');
ylim([min(-30, min([s11_dB; s21_dB]) - 3), 0]);
exportgraphics(fig2, fullfile(res_dir, 'upgrade3_patch_s11.png'), 'Resolution', 150);
fprintf('Saved upgrade3_patch_antenna.png and upgrade3_patch_s11.png\n');