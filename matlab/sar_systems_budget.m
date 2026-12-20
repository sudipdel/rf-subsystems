%% Phase 4 (New): SAR Systems Budget, NESZ, SWaP & Multi-Band Comparison
%   1. Reads live Phase 1 (PA DC/heat/Tx), Phase 2 (PRF), and Phase 3 (gated tput)
%      directly from data/rf_system_summary.json.
%   2. Computes stripmap L-band NESZ (OBO vs. DPD), blind-range/blanking check,
%      and drone battery endurance impact.
%   3. Novelty 5: Analytical P-band vs. L-band vs. X-band trade table
%      (no duplicate RF chains).
clear; clc; close all;

[~, cur_dir] = fileparts(pwd);
base_dir = pwd;
if strcmp(cur_dir, 'matlab'), base_dir = fileparts(pwd); end
data_dir = fullfile(base_dir, 'data');
res_dir  = fullfile(base_dir, 'results');
if ~exist(res_dir, 'dir'), mkdir(res_dir); end

%% 1. Load Coupled Parameters from Single Source of Truth JSON
json_path = fullfile(data_dir, 'rf_system_summary.json');
summary   = jsondecode(fileread(json_path));

P_tx_obo_dBm = summary.pa.P_tx_obo_dBm;   % 21.24 dBm
P_tx_dpd_dBm = summary.pa.P_tx_dpd_dBm;   % 23.89 dBm
Pdc_obo_W    = summary.pa.Pdc_obo_W;      % 1.309 W
Pdc_dpd_W    = summary.pa.Pdc_dpd_W;      % 1.553 W
Pdiss_obo_W  = summary.pa.Pdiss_obo_W;    % 1.177 W
Pdiss_dpd_W  = summary.pa.Pdiss_dpd_W;    % 1.311 W
NF_dB        = summary.link_budget.NF_dB; % 4.105 dB
prf_Hz       = summary.pll.prf_Hz;        % 500 Hz
gated_tput   = summary.coexistence.tput_gated_25pct_Mbps; % 9.00 Mbps

%% 2. L-Band Stripmap SAR Radar Equation & NESZ (OBO vs. DPD)
c   = 3e8;
kB  = 1.380649e-23;
T0  = 290;
fc  = 1.35e9;
lam = c / fc;                 % 0.222 m
v_drone = 20;                 % m/s cruise speed
G_ant_dBi = 12.0;             % Illustrative compact L-band SAR array
G_ant_lin = 10^(G_ant_dBi/10);
L_sys_dB  = 5.0;              % RF + processing + atmospheric losses
L_sys_lin = 10^(L_sys_dB/10);
F_lin     = 10^(NF_dB/10);
duty_sar  = 0.10;             % 10% realistic pulsed duty factor

P_avg_obo_W = (10^((P_tx_obo_dBm - 30)/10)) * duty_sar;
P_avg_dpd_W = (10^((P_tx_dpd_dBm - 30)/10)) * duty_sar;

R_km = linspace(0.5, 10.0, 200);
R_m  = R_km * 1e3;

nesz_fn = @(Pavg) 10*log10( ...
    (2 * (4*pi)^3 .* (R_m.^3) * v_drone * kB * T0 * F_lin * L_sys_lin) ./ ...
    (Pavg * (G_ant_lin^2) * (lam^3)) );

nesz_obo_dB = nesz_fn(P_avg_obo_W);
nesz_dpd_dB = nesz_fn(P_avg_dpd_W);
nesz_gain_dB = mean(nesz_obo_dB - nesz_dpd_dB); % Exact +2.65 dB improvement

nesz_1km_obo = interp1(R_km, nesz_obo_dB, 1.0);
nesz_1km_dpd = interp1(R_km, nesz_dpd_dB, 1.0);
nesz_5km_obo = interp1(R_km, nesz_obo_dB, 5.0);
nesz_5km_dpd = interp1(R_km, nesz_dpd_dB, 5.0);

%% 3. Timing, Blind-Range & Tx/Rx Isolation Sanity Check
R_unamb_km    = (c / (2 * prf_Hz)) / 1e3;          % 300 km
R_blind_1ms   = (c * 1e-3 / 2) / 1e3;              % 150 km (flags pulsed-1ms limit!)
R_blind_10us  = (c * 10e-6 / 2) / 1e3;             % 1.5 km (realistic short pulse)
P_lna_max_dBm = -10.0;                             % Typical LNA compression/safety limit
iso_req_obo   = P_tx_obo_dBm - P_lna_max_dBm;      % 31.2 dB min isolation
iso_req_dpd   = P_tx_dpd_dBm - P_lna_max_dBm;      % 33.9 dB min isolation

%% 4. SWaP, Thermal & Battery Endurance Budget (Survey Quadrotor)
batt_Wh_nom   = 14.8 * 10.0;                       % 4S 10,000 mAh LiPo = 148 Wh
batt_Wh_use   = 0.80 * batt_Wh_nom;                % 80% usable = 118.4 Wh
P_prop_W      = 180.0;                             % Cruise propulsion + avionics
P_rf_base_W   = 12.5;                              % LO/PLL + LNA + ADC + FPGA (excl. PA)

P_tot_none = P_prop_W;
P_tot_obo  = P_prop_W + P_rf_base_W + Pdc_obo_W;
P_tot_dpd  = P_prop_W + P_rf_base_W + Pdc_dpd_W;

endur_none_min = 60 * batt_Wh_use / P_tot_none;
endur_obo_min  = 60 * batt_Wh_use / P_tot_obo;
endur_dpd_min  = 60 * batt_Wh_use / P_tot_dpd;

%% 5. Novelty 5: Analytical Multi-Band Table (P-band vs. L-band vs. X-band)
bands = {'P-band'; 'L-band (Design)'; 'X-band'};
fc_GHz = [0.435; 1.350; 9.650];
lam_m  = c ./ (fc_GHz * 1e9);
% Antenna length for 15 deg azimuth beamwidth (L_ant ~ lambda / theta_rad)
ant_len_m   = lam_m ./ deg2rad(15);
% Phase error caused by 1 mm uncompensated drone vibration: 4*pi*dr / lambda
vib_1mm_deg = rad2deg(4 * pi * 0.001 ./ lam_m);
% Free-space path loss at 5 km slant range
fspl_5km_dB = 20*log10(5.0) + 20*log10(fc_GHz*1e3) + 32.44;
foliage_pen = {'High'; 'Moderate-High'; 'Low (canopy scatter)'};
drone_fit   = {'Too big antenna'; 'Best SWaP/Motion balance'; 'Needs gimbal/tight IMU'};

T_bands = table(bands, fc_GHz, round(lam_m, 3), round(ant_len_m, 2), ...
    round(vib_1mm_deg, 2), round(fspl_5km_dB, 1), foliage_pen, drone_fit, ...
    'VariableNames', {'Band', 'fc_GHz', 'Lambda_m', 'Ant15deg_m', ...
                      'Vib1mm_deg', 'FSPL_5km_dB', 'FoliagePen', 'DroneVerdict'});

%% 6. Print System Budget Report
fprintf('=== Phase 4 (V2): SAR Systems Budget & Multi-Band Analysis ===\n');
fprintf('NESZ @ 1 km (10%% duty) : OBO = %.1f dB | DPD = %.1f dB (gain = +%.2f dB)\n', ...
    nesz_1km_obo, nesz_1km_dpd, nesz_gain_dB);
fprintf('NESZ @ 5 km (10%% duty) : OBO = %.1f dB | DPD = %.1f dB\n', ...
    nesz_5km_obo, nesz_5km_dpd);
fprintf('Unambiguous range (PRF=%d Hz) : %.0f km\n', prf_Hz, R_unamb_km);
fprintf('Blind range: 1 ms pulsed = %.0f km (needs FMCW) | 10 us pulsed = %.1f km\n', ...
    R_blind_1ms, R_blind_10us);
fprintf('Min Tx->Rx isolation (LNA < -10 dBm): OBO = %.1f dB | DPD = %.1f dB\n', ...
    iso_req_obo, iso_req_dpd);
fprintf('Battery endurance (118.4 Wh usable) : No RF=%.2f min | OBO=%.2f min | DPD=%.2f min\n', ...
    endur_none_min, endur_obo_min, endur_dpd_min);
fprintf('PA heat dissipation: OBO = %.3f W | DPD = %.3f W (+%.3f W for +2.65 dB RF)\n', ...
    Pdiss_obo_W, Pdiss_dpd_W, Pdiss_dpd_W - Pdiss_obo_W);
fprintf('Gated downlink throughput (25%% duty): %.2f Mbps (live quick-look; full raw ADC stored onboard)\n\n', ...
    gated_tput);
disp('--- Analytical Multi-Band Trade-Off (P-band vs L-band vs X-band) ---');
disp(T_bands);

%% 7. Clean 2x2 Summary Dashboard Figure
c_teal = [0.08, 0.56, 0.47];
c_org  = [0.85, 0.37, 0.01];
c_blue = [0.16, 0.44, 0.72];
c_plum = [0.47, 0.24, 0.56];

fig = figure('Color', 'w', 'Position', [50 50 1280 700]);
tl  = tiledlayout(fig, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

% Panel 1: NESZ vs. Slant Range (OBO vs. DPD)
ax1 = nexttile(tl, 1); hold(ax1, 'on');
plot(ax1, R_km, nesz_obo_dB, 'Color', c_teal, 'LineWidth', 2.0);
plot(ax1, R_km, nesz_dpd_dB, '--', 'Color', c_org, 'LineWidth', 2.0);
yline(ax1, -20, ':k', 'Typical -20 dB target', 'LabelHorizontalAlignment', 'left', 'FontSize', 7.8);
grid(ax1, 'on'); set(ax1, 'Box', 'off', 'GridAlpha', 0.35);
xlabel(ax1, 'Slant Range (km)', 'FontWeight', 'bold');
ylabel(ax1, 'NESZ (dB, lower is better)', 'FontWeight', 'bold');
title(ax1, sprintf('1. L-Band NESZ (10%% duty) | DPD Gain: %.2f dB', nesz_gain_dB));
legend(ax1, {sprintf('OBO (%.2f dBm)', P_tx_obo_dBm), sprintf('DPD (%.2f dBm)', P_tx_dpd_dBm)}, ...
    'Location', 'southeast', 'Box', 'off');

% Panel 2: RF Payload Power & Heat Breakdown (OBO vs. DPD)
ax2 = nexttile(tl, 2);
cats_p = categorical({'No DPD (5 dB OBO)', 'With DPD (2 dB OBO)'});
cats_p = reordercats(cats_p, {'No DPD (5 dB OBO)', 'With DPD (2 dB OBO)'});
P_rf_out = [10^((P_tx_obo_dBm-30)/10), 10^((P_tx_dpd_dBm-30)/10)];
bar_mat  = [P_rf_out(:), [Pdiss_obo_W; Pdiss_dpd_W], [P_rf_base_W; P_rf_base_W]];
bar(ax2, cats_p, bar_mat, 'stacked', 'EdgeColor', 'none');
ylim(ax2, [0, 18.5]);
colormap(ax2, [c_teal; c_org; c_blue]);
grid(ax2, 'on'); set(ax2, 'Box', 'off', 'GridAlpha', 0.35);
ylabel(ax2, 'Power (W)', 'FontWeight', 'bold');
title(ax2, sprintf('2. RF Payload Power (Endurance: %.1f vs %.1f min)', endur_obo_min, endur_dpd_min));
legend(ax2, {'PA RF Out', 'PA Heat (P_{diss})', 'LO/PLL/ADC/FPGA (12.5 W)'}, ...
    'Location', 'north', 'NumColumns', 3.0);

% Panel 3: Analytical Multi-Band Antenna Size (15 deg beam)
ax3 = nexttile(tl, 3);
cats_b = categorical({'P-band (0.44 GHz)', 'L-band (1.35 GHz)', 'X-band (9.65 GHz)'});
cats_b = reordercats(cats_b, {'P-band (0.44 GHz)', 'L-band (1.35 GHz)', 'X-band (9.65 GHz)'});
b3 = bar(ax3, cats_b, ant_len_m, 0.55, 'FaceColor', c_blue, 'EdgeColor', 'none');
text(ax3, 1:3, ant_len_m + 0.12, arrayfun(@(x) sprintf('%.2f m', x), ant_len_m, 'UniformOutput', false), ...
    'HorizontalAlignment', 'center', 'FontWeight', 'bold', 'FontSize', 8.8);
ylim(ax3, [0, 3.2]); grid(ax3, 'on'); set(ax3, 'Box', 'off', 'GridAlpha', 0.35);
ylabel(ax3, 'Aperture Width for 15^\circ Beam (m)', 'FontWeight', 'bold');
title(ax3, '3. Multi-Band Drone Antenna Size (Analytical)');

% Panel 4: Analytical 1 mm Vibration Phase Sensitivity
ax4 = nexttile(tl, 4);
b4 = bar(ax4, cats_b, vib_1mm_deg, 0.55, 'FaceColor', c_plum, 'EdgeColor', 'none');
text(ax4, 1:3, vib_1mm_deg + 0.65, arrayfun(@(x) sprintf('%.1f^\\circ', x), vib_1mm_deg, 'UniformOutput', false), ...
    'HorizontalAlignment', 'center', 'FontWeight', 'bold', 'FontSize', 8.8);
ylim(ax4, [0, 28]); grid(ax4, 'on'); set(ax4, 'Box', 'off', 'GridAlpha', 0.35);
ylabel(ax4, 'Phase Error per 1 mm Jitter (deg)', 'FontWeight', 'bold');
title(ax4, '4. Vibration Phase Sensitivity (Analytical)');

title(tl, 'Phase 4 (V2): SAR Systems Budget, SWaP & Multi-Band Trade-Off', ...
    'FontSize', 13, 'FontWeight', 'bold');
exportgraphics(fig, fullfile(res_dir, 'sar_systems_budget.png'), 'Resolution', 180);

%% 8. Update Single Source of Truth JSON
summary.systems_budget = struct( ...
    'nesz_1km_obo_dB',    round(nesz_1km_obo, 2), ...
    'nesz_1km_dpd_dB',    round(nesz_1km_dpd, 2), ...
    'nesz_dpd_gain_dB',   round(nesz_gain_dB, 2), ...
    'unamb_range_km',     round(R_unamb_km, 1), ...
    'blind_range_1ms_km', round(R_blind_1ms, 1), ...
    'blind_range_10us_km',round(R_blind_10us, 2), ...
    'iso_req_obo_dB',     round(iso_req_obo, 1), ...
    'iso_req_dpd_dB',     round(iso_req_dpd, 1), ...
    'endur_none_min',     round(endur_none_min, 2), ...
    'endur_obo_min',      round(endur_obo_min, 2), ...
    'endur_dpd_min',      round(endur_dpd_min, 2), ...
    'p_band_ant15_m',     round(ant_len_m(1), 2), ...
    'l_band_ant15_m',     round(ant_len_m(2), 2), ...
    'x_band_ant15_m',     round(ant_len_m(3), 2));

fid = fopen(json_path, 'w');
fwrite(fid, jsonencode(summary, 'PrettyPrint', true));
fclose(fid);
fprintf('Updated data/rf_system_summary.json (summary.systems_budget)\n');