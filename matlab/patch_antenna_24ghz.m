%% Upgrade 3: 2.4 GHz Microstrip Patch Antenna (Antenna Toolbox) (revised)
% pattern() returns DIRECTIVITY by default, so it is reported as directivity.
% Realised gain is also tried; use that number in a link budget if it is available.
clear; clc; close all;

[~, cur_dir] = fileparts(pwd);
base_dir = pwd;
if strcmp(cur_dir, 'matlab'), base_dir = fileparts(pwd); end

ant = design(patchMicrostrip, 2.4e9);
fig = figure('Color', 'w');
pattern(ant, 2.4e9);
title('Upgrade 3: 2.4 GHz Microstrip Patch Antenna 3D Directivity Pattern');
exportapp(fig, fullfile(base_dir, 'results', 'upgrade3_patch_antenna.png'));

% Peak broadside directivity (dBi)
D_max = pattern(ant, 2.4e9, 0, 90);
fprintf('2.4 GHz Patch Broadside Directivity: %.2f dBi\n', D_max);

% Realised gain (includes losses and mismatch) - may not be available in every release
try
    G_max = pattern(ant, 2.4e9, 0, 90, 'Type', 'realizedgain');
    fprintf('2.4 GHz Patch Broadside Realised Gain: %.2f dBi\n', G_max);
catch
    disp('Realised gain not available in this release; report directivity only.');
end