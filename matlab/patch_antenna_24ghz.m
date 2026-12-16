%% Upgrade 3: 2.4 GHz Microstrip Patch Antenna (Antenna Toolbox)
clear; clc; close all;

[~, cur_dir] = fileparts(pwd);
base_dir = pwd;
if strcmp(cur_dir, 'matlab'), base_dir = fileparts(pwd); end

ant = design(patchMicrostrip, 2.4e9);
fig = figure('Color', 'w');
pattern(ant, 2.4e9);
title('Upgrade 3: 2.4 GHz Microstrip Patch Antenna 3D Gain Pattern');
exportapp(fig, fullfile(base_dir, 'results', 'upgrade3_patch_antenna.png'));

% Print peak broadside gain (dBi)
[D_max] = pattern(ant, 2.4e9, 0, 90);
fprintf('2.4 GHz Patch Broadside Gain: %.2f dBi\n', D_max);