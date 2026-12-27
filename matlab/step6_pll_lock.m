%% Step 6: Build & Simulate Simulink Fractional-N PLL (profile-defined lock frequency)
clear; clc; close all;

[~, cur_dir] = fileparts(pwd);
base_dir = pwd;
if strcmp(cur_dir, 'matlab'), base_dir = fileparts(pwd); end
mdl_path = fullfile(base_dir, 'matlab', 'pll_chirp');
profile = jsondecode(fileread(fullfile(base_dir, 'data', 'rf_operating_profile.json')));

%% 1. PLL Parameters & Type-II Loop Filter Design
f_ref = profile.sar.reference_frequency_Hz;
f_free = profile.pll.free_running_frequency_Hz;
K_vco = profile.pll.vco_gain_Hz_per_V;
I_cp = profile.pll.charge_pump_current_A;
f_target = profile.sar.start_frequency_Hz;
N_target = f_target/f_ref;

f_BW = profile.pll.loop_bandwidth_Hz;
PM_deg = profile.pll.phase_margin_deg;
wc = 2 * pi * f_BW;
b = (1 + sind(PM_deg)) / (1 - sind(PM_deg));
tau_z = sqrt(b) / wc;
tau_p = 1 / (wc * sqrt(b));
C_tot = (I_cp * K_vco / (N_target * wc^2)) * sqrt(b);

% Loop filter Z(s) = (tau_z*s + 1) / (C_tot*tau_p*s^2 + C_tot*s)
lf_num = [tau_z, 1];
lf_den = [C_tot * tau_p, C_tot, 0];

% Verify open-loop bandwidth & phase margin
s = tf('s');
L_open = (I_cp * K_vco / N_target) * ((tau_z*s + 1) / (C_tot * s^2 * (tau_p*s + 1)));
[Gm, Pm, Wcg, Wcp] = margin(L_open);
fprintf('--- Loop Filter Design ---\n');
fprintf('Designed Loop BW : %.2f kHz (Phase Margin = %.1f deg)\n', Wcp/(2*pi*1e3), Pm);

%% 2. Programmatically Build Simulink Model (pll_chirp.slx)
if bdIsLoaded('pll_chirp'), close_system('pll_chirp', 0); end
new_system('pll_chirp');
open_system('pll_chirp');

% Reference frequency & Phase Integrator (theta_ref in rad)
add_block('simulink/Sources/Constant', 'pll_chirp/f_ref', 'Value', sprintf('%.12g', f_ref), 'Position', [40 80 90 110]);
add_block('simulink/Math Operations/Gain', 'pll_chirp/2pi_ref', 'Gain', '2*pi', 'Position', [130 80 170 110]);
add_block('simulink/Continuous/Integrator', 'pll_chirp/Ref_Phase', 'Position', [210 80 240 110]);

% Phase Detector + Charge Pump (K_pd = I_cp / (2*pi))
add_block('simulink/Math Operations/Sum', 'pll_chirp/Phase_Det', 'Inputs', '+-', 'Position', [290 85 320 115]);
add_block('simulink/Math Operations/Gain', 'pll_chirp/Charge_Pump', 'Gain', sprintf('%.6e', I_cp/(2*pi)), 'Position', [360 85 410 115]);

% Loop Filter
add_block('simulink/Continuous/Transfer Fcn', 'pll_chirp/Loop_Filter', ...
    'Numerator', mat2str(lf_num), 'Denominator', mat2str(lf_den), 'Position', [450 80 530 120]);

% VCO: f_vco = f_free + K_vco * V_ctrl
add_block('simulink/Math Operations/Gain', 'pll_chirp/K_vco', 'Gain', sprintf('%.12g', K_vco), 'Position', [570 85 610 115]);
add_block('simulink/Sources/Constant', 'pll_chirp/f_free', 'Value', sprintf('%.12g', f_free), 'Position', [570 140 620 170]);
add_block('simulink/Math Operations/Sum', 'pll_chirp/VCO_Freq', 'Inputs', '++', 'Position', [650 90 680 120]);

% VCO Phase Integrator (theta_vco in rad)
add_block('simulink/Math Operations/Gain', 'pll_chirp/2pi_vco', 'Gain', '2*pi', 'Position', [720 90 760 120]);
add_block('simulink/Continuous/Integrator', 'pll_chirp/VCO_Phase', 'Position', [800 90 830 120]);

% Feedback Fractional-N Divider (1/N)
add_block('simulink/Sources/Constant', 'pll_chirp/N_div', 'Value', sprintf('%.12g', N_target), 'Position', [570 210 620 240]);
add_block('simulink/Math Operations/Divide', 'pll_chirp/Divider', 'Position', [450 200 490 230]);

% Outputs
add_block('simulink/Sinks/Out1', 'pll_chirp/f_vco_Hz', 'Position', [730 30 760 50]);
add_block('simulink/Sinks/Out1', 'pll_chirp/phi_err_rad', 'Position', [360 30 390 50]);

% Wire Blocks
add_line('pll_chirp', 'f_ref/1', '2pi_ref/1');
add_line('pll_chirp', '2pi_ref/1', 'Ref_Phase/1');
add_line('pll_chirp', 'Ref_Phase/1', 'Phase_Det/1');
add_line('pll_chirp', 'Phase_Det/1', 'Charge_Pump/1');
add_line('pll_chirp', 'Phase_Det/1', 'phi_err_rad/1');
add_line('pll_chirp', 'Charge_Pump/1', 'Loop_Filter/1');
add_line('pll_chirp', 'Loop_Filter/1', 'K_vco/1');
add_line('pll_chirp', 'K_vco/1', 'VCO_Freq/1');
add_line('pll_chirp', 'f_free/1', 'VCO_Freq/2');
add_line('pll_chirp', 'VCO_Freq/1', 'f_vco_Hz/1');
add_line('pll_chirp', 'VCO_Freq/1', '2pi_vco/1');
add_line('pll_chirp', '2pi_vco/1', 'VCO_Phase/1');
add_line('pll_chirp', 'VCO_Phase/1', 'Divider/1');
add_line('pll_chirp', 'N_div/1', 'Divider/2');
add_line('pll_chirp', 'Divider/1', 'Phase_Det/2');

% Configure solver & save
set_param('pll_chirp', 'Solver', 'ode45', 'StopTime', sprintf('%.12g', profile.pll.lock_simulation_duration_s), 'MaxStep', '50e-9');
save_system('pll_chirp', mdl_path);

%% 3. Simulate & Measure Settled Frequency and Lock Time
simOut = sim('pll_chirp');
t = simOut.tout;
f_vco = simOut.yout{1}.Values.Data;

f_err_Hz = abs(f_vco - f_target);
settled_err_Hz = mean(f_err_Hz(end-50:end));

% Lock time: last time the error from the configured target exceeds 1 kHz
idx_unlock = find(f_err_Hz > 1e3, 1, 'last');
if isempty(idx_unlock)
    lock_time_us = 0;
else
    lock_time_us = t(idx_unlock) * 1e6;
end

fprintf('--- Step 6 Simulation Results ---\n');
fprintf('Settled Frequency   : %.6f GHz (Error = %.2f Hz)\n', f_vco(end)/1e9, settled_err_Hz);
fprintf('Lock Time (to 1 kHz): %.2f us\n', lock_time_us);
if settled_err_Hz <= 1e3
    fprintf('PASS: Settled frequency is within 1 kHz of configured start frequency.\n');
end

%% 4. Plot & Save Evidence
fig = figure('Color', 'w');
plot(t * 1e6, f_vco / 1e9, 'b-', 'LineWidth', 1.8); hold on;
yline(f_target/1e9, 'k--', sprintf('Target: %.3f GHz', f_target/1e9));
xline(lock_time_us, 'r:', sprintf('Lock Time = %.1f \\mus', lock_time_us), 'LabelVerticalAlignment', 'bottom');
grid on; xlabel('Time (\mus)'); ylabel('VCO Frequency (GHz)');
title(sprintf('Step 6: Simulink Fractional-N PLL Lock (BW = %.1f kHz, Lock = %.1f \\mus)', f_BW/1e3, lock_time_us));
saveas(fig, fullfile(base_dir, 'results', 'step6_pll_lock.png'));
save(fullfile(base_dir, 'data', 'step6_pll_lock.mat'), 't', 'f_vco', 'lock_time_us', 'settled_err_Hz');