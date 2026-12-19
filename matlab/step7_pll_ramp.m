%% Step 7: Simulink Fractional-N PLL 1 ms Chirp Ramp (1.25 -> 1.45 GHz)
clear; clc; close all;

[~, cur_dir] = fileparts(pwd);
base_dir = pwd;
if strcmp(cur_dir, 'matlab'), base_dir = fileparts(pwd); end
mdl_path = fullfile(base_dir, 'matlab', 'pll_chirp');

%% 1. Loop Filter Design (100 kHz BW, 60 deg PM at mid-band N = 13.5)
f_ref = 100e6; f_free = 1.20e9; K_vco = 100e6; I_cp = 1e-3;
N_mid = 13.5; f_BW = 100e3; PM_deg = 60;
wc = 2 * pi * f_BW;
b = (1 + sind(PM_deg)) / (1 - sind(PM_deg));
tau_z = sqrt(b) / wc;
tau_p = 1 / (wc * sqrt(b));
C_tot = (I_cp * K_vco / (N_mid * wc^2)) * sqrt(b);
lf_num = [tau_z, 1];
lf_den = [C_tot * tau_p, C_tot, 0];

%% 2. Rebuild pll_chirp.slx with Time-Varying Frequency Divider N(t)
if bdIsLoaded('pll_chirp'), close_system('pll_chirp', 0); end
new_system('pll_chirp');
open_system('pll_chirp');

% Reference phase
add_block('simulink/Sources/Constant', 'pll_chirp/f_ref', 'Value', '100e6', 'Position', [40 80 90 110]);
add_block('simulink/Math Operations/Gain', 'pll_chirp/2pi_ref', 'Gain', '2*pi', 'Position', [130 80 170 110]);
add_block('simulink/Continuous/Integrator', 'pll_chirp/Ref_Phase', 'Position', [210 80 240 110]);

% Phase Detector + Charge Pump + Loop Filter + VCO
add_block('simulink/Math Operations/Sum', 'pll_chirp/Phase_Det', 'Inputs', '+-', 'Position', [290 85 320 115]);
add_block('simulink/Math Operations/Gain', 'pll_chirp/Charge_Pump', 'Gain', sprintf('%.6e', I_cp/(2*pi)), 'Position', [360 85 410 115]);
add_block('simulink/Continuous/Transfer Fcn', 'pll_chirp/Loop_Filter', ...
    'Numerator', mat2str(lf_num), 'Denominator', mat2str(lf_den), 'Position', [450 80 530 120]);

add_block('simulink/Math Operations/Gain', 'pll_chirp/K_vco', 'Gain', '100e6', 'Position', [570 85 610 115]);
add_block('simulink/Sources/Constant', 'pll_chirp/f_free', 'Value', '1.20e9', 'Position', [570 140 620 170]);
add_block('simulink/Math Operations/Sum', 'pll_chirp/VCO_Freq', 'Inputs', '++', 'Position', [650 90 680 120]);

% Fractional-N Ramp: hold 12.5 for 100 us, then ramp 12.5 -> 14.5 over 1 ms
add_block('simulink/Sources/Ramp', 'pll_chirp/N_ramp', ...
    'Slope', '2.0/1e-3', 'Start', '100e-6', 'InitialOutput', '12.5', 'Position', [650 220 690 250]);

% Frequency Divider (f_vco / N(t)) BEFORE phase integration
add_block('simulink/Math Operations/Divide', 'pll_chirp/Divider', 'Position', [540 205 580 235]);
add_block('simulink/Math Operations/Gain', 'pll_chirp/2pi_fb', 'Gain', '2*pi', 'Position', [450 205 490 235]);
add_block('simulink/Continuous/Integrator', 'pll_chirp/FB_Phase', 'Position', [360 205 390 235]);

% Outputs
add_block('simulink/Sinks/Out1', 'pll_chirp/f_vco_Hz', 'Position', [740 35 770 55]);
add_block('simulink/Sinks/Out1', 'pll_chirp/phi_err_rad', 'Position', [360 35 390 55]);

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
add_line('pll_chirp', 'VCO_Freq/1', 'Divider/1');
add_line('pll_chirp', 'N_ramp/1', 'Divider/2');
add_line('pll_chirp', 'Divider/1', '2pi_fb/1');
add_line('pll_chirp', '2pi_fb/1', 'FB_Phase/1');
add_line('pll_chirp', 'FB_Phase/1', 'Phase_Det/2');
Simulink.BlockDiagram.arrangeSystem('pll_chirp');
save_system('pll_chirp');

set_param('pll_chirp', 'Solver', 'ode45', 'StopTime', '1.1e-3', 'MaxStep', '200e-9');
save_system('pll_chirp', mdl_path);

%% 3. Simulate & Measure Straight-Line Ramp Error
simOut = sim('pll_chirp');
t = simOut.tout;
f_vco = simOut.yout{1}.Values.Data;

% Slice the 1 ms chirp window (t >= 100 us)
idx_chirp = t >= 100e-6;
t_c = t(idx_chirp) - 100e-6;
f_c = f_vco(idx_chirp);

% Fit straight line and compute residual
p_fit = polyfit(t_c, f_c, 1);
f_fit = polyval(p_fit, t_c);
f_res_Hz = f_c - f_fit;

start_err_kHz = abs(f_c(1) - 1.25e9) / 1e3;
end_err_kHz   = abs(f_c(end) - 1.45e9) / 1e3;
rms_err_kHz   = rms(f_res_Hz) / 1e3;
rms_err_pct   = (rms_err_kHz * 1e3 / 200e6) * 100;
% Usable blanked chirp window (discard first 50 us ramp-kick transient)
idx_ss   = t_c >= 50e-6;
t_ss     = t_c(idx_ss);
f_ss     = f_c(idx_ss);
f_fit_ss = polyval(polyfit(t_ss, f_ss, 1), t_ss);
rms_ss_kHz = rms(f_ss - f_fit_ss) / 1e3;
fprintf('Usable Ramp Error (t >= 50 us): %.2f kHz (%.4f%% of 200 MHz BW)\n', ...
    rms_ss_kHz, (rms_ss_kHz * 1e3 / 200e6) * 100);

fprintf('--- Step 7 Chirp Ramp Results (BW = 100 kHz) ---\n');
fprintf('Start Freq Error (vs 1.25 GHz): %.2f kHz\n', start_err_kHz);
fprintf('End Freq Error   (vs 1.45 GHz): %.2f kHz\n', end_err_kHz);
fprintf('Fitted Slope                  : %.4e Hz/s (Ideal: 2.0000e+11)\n', p_fit(1));
fprintf('RMS Ramp Error                : %.2f kHz (%.4f%% of 200 MHz BW)\n', rms_err_kHz, rms_err_pct);

if start_err_kHz <= 1000 && end_err_kHz <= 1000
    fprintf('PASS: Ramp starts and ends within 1 MHz (0.5%%) of 1.25 and 1.45 GHz.\n');
end

%% 4. Plot & Save Evidence
fig = figure('Color', 'w', 'Position', [100 100 950 420]);
subplot(1, 2, 1);
plot(t_c * 1e3, f_c / 1e9, 'b-', 'LineWidth', 1.8); hold on;
plot(t_c * 1e3, f_fit / 1e9, 'r--', 'LineWidth', 1.2);
grid on; xlabel('Chirp Time (ms)'); ylabel('Frequency (GHz)');
title('1 ms Chirp Ramp (1.25 \rightarrow 1.45 GHz)');
legend('Simulated PLL', 'Straight-Line Fit', 'Location', 'northwest');

subplot(1, 2, 2);
plot(t_c * 1e3, f_res_Hz / 1e3, 'b-', 'LineWidth', 1.4);
grid on; xlabel('Chirp Time (ms)'); ylabel('Residual Error (kHz)');
title(sprintf('Ramp Error (Full RMS = %.1f kHz | t>=50us = %.1f kHz)', rms_err_kHz, rms_ss_kHz));

saveas(fig, fullfile(base_dir, 'results', 'step7_pll_ramp.png'));
save(fullfile(base_dir, 'data', 'step7_pll_ramp.mat'), 't_c', 'f_c', 'f_res_Hz', 'rms_err_kHz', 'rms_err_pct');