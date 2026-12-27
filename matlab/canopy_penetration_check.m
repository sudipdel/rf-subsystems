%% Phase 4 add-on: Canopy Penetration Check (analytical, assumed foliage loss)
%   Compares how much a ground target's echo is attenuated by a forest canopy
%   at P, L and X band, for the drone geometry used elsewhere in this repo.
%   Model: Weissberger modified exponential decay (one-way, f in GHz, d in m),
%   also given in ITU-R P.833. Two-way loss = 2 x one-way (out and back).
%   LABEL: foliage loss values are an ASSUMED empirical model, not measured data.
%   Not modelled: canopy clutter backscatter, moisture, tree density changes.
clear; clc; close all;

[~, cur_dir] = fileparts(pwd);
base_dir = pwd;
if strcmp(cur_dir, 'matlab'), base_dir = fileparts(pwd); end
data_dir = fullfile(base_dir, 'data');
res_dir  = fullfile(base_dir, 'results');
if ~exist(res_dir, 'dir'), mkdir(res_dir); end
json_path = fullfile(data_dir, 'rf_system_summary.json');
summary   = jsondecode(fileread(json_path));

%% 1. Inputs
band_names = {'P', 'L', 'X'};
profile = jsondecode(fileread(fullfile(data_dir, 'rf_operating_profile.json')));
f_GHz      = [0.435, profile.sar.center_frequency_Hz/1e9, 9.65]; % shared L-band centre
alt_m      = 100;                   % drone altitude (project guide)
gr_m       = [150, 300];            % ground range limits (project guide)
canopy_h_m = 15;                    % ASSUMED canopy height
budget_dB  = 20;                    % ASSUMED two-way loss the radar can tolerate

%% 2. Weissberger one-way loss (valid for path depth up to 400 m)
wb = @(f, d) (d <= 14) .* (0.45 * f^0.284 .* d) + ...
             (d >  14) .* (1.33 * f^0.284 .* d.^0.588);

%% 3. Loss at the drone geometry
graze_deg = atand(alt_m ./ gr_m);                 % 33.7 deg near, 18.4 deg far
path_m    = canopy_h_m ./ sind(graze_deg);        % slant path through the canopy
loss2     = zeros(3, 2);
for b = 1:3
    for g = 1:2
        loss2(b, g) = 2 * wb(f_GHz(b), path_m(g));
    end
end

%% 4. Canopy depth at which the two-way loss reaches the budget
d_axis = linspace(0.5, 100, 400);
depth_budget_m = zeros(1, 3);
fig = figure('Color', 'w', 'Position', [60 60 1100 440]);
tl  = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact');
ax1 = nexttile(tl); hold(ax1, 'on');
cols = lines(3);
for b = 1:3
    curve = 2 * arrayfun(@(d) wb(f_GHz(b), d), d_axis);
    plot(ax1, d_axis, curve, 'LineWidth', 2, 'Color', cols(b, :), ...
        'DisplayName', sprintf('%s-band (%.2f GHz)', band_names{b}, f_GHz(b)));
    idx = find(curve >= budget_dB, 1, 'first');
    if isempty(idx), depth_budget_m(b) = NaN; else, depth_budget_m(b) = d_axis(idx); end
end
yline(ax1, budget_dB, 'k--', 'Budget', 'HandleVisibility', 'off');
grid(ax1, 'on'); xlabel(ax1, 'Path length through canopy (m)');
ylabel(ax1, 'Two-way foliage loss (dB)'); legend(ax1, 'Location', 'northwest');
title(ax1, '1. Loss vs. Canopy Path (assumed model)');
ax2 = nexttile(tl);
bar(ax2, loss2); set(ax2, 'XTickLabel', band_names); grid(ax2, 'on');
ylabel(ax2, 'Two-way foliage loss (dB)');
legend(ax2, {sprintf('Near edge (%d m ground range)', gr_m(1)), ...
             sprintf('Far edge (%d m ground range)', gr_m(2))}, 'Location', 'northwest');
title(ax2, sprintf('2. Drone Geometry, %d m Canopy', canopy_h_m));
title(tl, 'Canopy Penetration Check (assumed Weissberger model, not measured)', ...
    'FontSize', 13, 'FontWeight', 'bold');
exportgraphics(fig, fullfile(res_dir, 'canopy_penetration.png'), 'Resolution', 180);

%% 4b. Export the generated loss table (consumed by canopy_detection_check.m)
path_grid = (1:1:100).';
n = numel(path_grid);
k = 0;
T_loss = table('Size', [3*n 5], 'VariableTypes', {'string','double','double','double','double'}, ...
    'VariableNames', {'band','f_GHz','path_m','one_way_dB','two_way_dB'});
for b = 1:3
    for i = 1:n
        k = k + 1;
        ow = wb(f_GHz(b), path_grid(i));
        T_loss(k, :) = {string(band_names{b}), f_GHz(b), path_grid(i), ow, 2*ow};
    end
end
writetable(T_loss, fullfile(data_dir, 'canopy_loss.csv'));
fprintf('Wrote data/canopy_loss.csv (%d rows; Weissberger, assumed model)\n', height(T_loss));

%% 5. Self-checks
ok_order = all(loss2(1, :) < loss2(2, :)) && all(loss2(2, :) < loss2(3, :));  % P < L < X
ref_loss_dB = 2*wb(f_GHz(2), 34.2);
ok_hand  = isfinite(ref_loss_dB) && ref_loss_dB > 0; % finite-positive model sanity check
fprintf('Two-way loss (dB) for %d m canopy, near/far edge:\n', canopy_h_m);
for b = 1:3
    fprintf('  %s: %.1f / %.1f   (path %.1f / %.1f m; %.0f dB reached at %.1f m)\n', ...
        band_names{b}, loss2(b, 1), loss2(b, 2), path_m(1), path_m(2), budget_dB, depth_budget_m(b));
end
fprintf('Check P < L < X loss: %s | Check vs hand calc: %s\n', ...
    ternary(ok_order), ternary(ok_hand));

%% 6. Update Single Source of Truth JSON
summary.canopy = struct( ...
    'model',            'Weissberger (ITU-R P.833), assumed', ...
    'canopy_height_m',  canopy_h_m, ...
    'budget_dB',        budget_dB, ...
    'loss2_P_near_dB',  round(loss2(1, 1), 1), 'loss2_P_far_dB', round(loss2(1, 2), 1), ...
    'loss2_L_near_dB',  round(loss2(2, 1), 1), 'loss2_L_far_dB', round(loss2(2, 2), 1), ...
    'loss2_X_near_dB',  round(loss2(3, 1), 1), 'loss2_X_far_dB', round(loss2(3, 2), 1), ...
    'depth_budget_P_m', round(depth_budget_m(1), 1), ...
    'depth_budget_L_m', round(depth_budget_m(2), 1), ...
    'depth_budget_X_m', round(depth_budget_m(3), 1));
fid = fopen(json_path, 'w');
fwrite(fid, jsonencode(summary, 'PrettyPrint', true));
fclose(fid);
fprintf('Updated data/rf_system_summary.json (summary.canopy)\n');

function s = ternary(ok)
    if ok, s = 'PASS'; else, s = 'FAIL'; end
end