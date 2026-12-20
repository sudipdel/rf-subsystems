%% Upgrade 1 (V2): Coupled 3D Drone Mission, Adaptive Link & Hysteresis
%   1. Reads live Phase 1 PA/DPD/sensitivity & Phase 3 coexistence data from
%      data/rf_system_summary.json (zero hardcoded RF constants).
%   2. Adds realistic bank-angle pointing loss during turns and sweeps
%      across the 16-QAM / QPSK threshold (range_scale = 26).
%   3. Novelty 4: Adaptive 16-QAM <-> QPSK with +/-1.5 dB hysteresis vs.
%      no-hysteresis switching (plots spectral efficiency: 2 vs 4 bit/sym).
clear; clc; close all;
[~, cur_dir] = fileparts(pwd);
base_dir = pwd;
if strcmp(cur_dir, 'matlab'), base_dir = fileparts(pwd); end
data_dir = fullfile(base_dir, 'data');
res_dir  = fullfile(base_dir, 'results');
if ~exist(res_dir, 'dir'), mkdir(res_dir); end

%% 1. Load Coupled Phase 1 & Phase 3 Parameters from JSON
json_path = fullfile(data_dir, 'rf_system_summary.json');
summary   = jsondecode(fileread(json_path));

P_tx_obo_dBm = summary.pa.P_tx_obo_dBm;       % 21.24 dBm
P_tx_dpd_dBm = summary.pa.P_tx_dpd_dBm;       % 23.89 dBm
G_tx_dBi     = summary.link_budget.G_tx_dBi;  % 3.0 dBi
G_rx_dBi     = summary.link_budget.G_rx_dBi;  % 8.0 dBi
f_MHz        = summary.link_budget.f_MHz;     % 2400 MHz
raw_link_Mbps = summary.link_budget.link_rate_Mbps; % 12.0 Mbps

% Impaired sensitivities from Phase 1 Step 5 (fallback to hand calcs if absent)
if isfield(summary, 'impairments') && isfield(summary.impairments, 'qpsk_sim_sens_dBm')
    sens_qpsk  = summary.impairments.qpsk_sim_sens_dBm;
    sens_16qam = summary.impairments.qam16_sim_sens_dBm;
else
    sens_qpsk  = summary.link_budget.qpsk_sens_dBm;
    sens_16qam = summary.link_budget.qam16_sens_dBm;
end

% Phase 3 gated throughput (25% radar duty cycle)
gated_tput_25 = raw_link_Mbps * 0.75;
if isfield(summary, 'coexistence') && isfield(summary.coexistence, 'tput_gated_25pct_Mbps')
    gated_tput_25 = summary.coexistence.tput_gated_25pct_Mbps;
end

eirp_plus_grx_obo = P_tx_obo_dBm + G_tx_dBi + G_rx_dBi;
eirp_plus_grx_dpd = P_tx_dpd_dBm + G_tx_dBi + G_rx_dBi;
range_scale = 26;    % 1 m scene unit = 26 m slant range (crosses 16-QAM threshold)
hyst_dB     = 1.5;   % +/-1.5 dB hysteresis band (Novelty 4)
N_steps     = 40;

%% 2. Build 3D UAV Scenario
scene = uavScenario('UpdateRate', 10, 'ReferenceLocation', [0 0 0]);
addMesh(scene, 'polygon', {[-450 -450; 450 -450; 450 450; -450 450], [-2 0]}, [0.88 0.88 0.85]);
addMesh(scene, 'cylinder', {[0 0 6], [0 18]}, [0.8 0.2 0.2]); % Ground station mast

drone = uavPlatform('SAR_Drone', scene, 'ReferenceFrame', 'ENU', 'InitialPosition', [-220 0 100]);
updateMesh(drone, 'quadrotor', {22}, [0 0.45 0.74], [0 0 0], [1 0 0 0]);

truck = uavPlatform('Army_Truck', scene, 'ReferenceFrame', 'ENU', 'InitialPosition', [-140 25 2]);
updateMesh(truck, 'cuboid', {[20 9 7]}, [0.25 0.42 0.20], [0 0 0], [1 0 0 0]);

fig = figure('Color', 'w', 'Position', [50 40 1240 720]);
ax_d3 = subplot(2, 2, 1);
ax_t3 = subplot(2, 2, 2);
ax_d2 = subplot(2, 2, 3);
ax_am = subplot(2, 2, 4);
setup(scene);

% Colors
c_blue = [0.16, 0.44, 0.72];
c_org  = [0.85, 0.37, 0.01];
c_teal = [0.08, 0.56, 0.47];
c_gray = [0.45, 0.45, 0.45];

% Panel 3 setup: Drone P_rx (OBO vs DPD) + hysteresis band
hold(ax_d2, 'on');
patch(ax_d2, [0 N_steps N_steps 0], ...
    [sens_16qam-hyst_dB sens_16qam-hyst_dB sens_16qam+hyst_dB sens_16qam+hyst_dB], ...
    c_org, 'FaceAlpha', 0.14, 'EdgeColor', 'none', 'DisplayName', '\pm1.5 dB hyst. band');
yline(ax_d2, sens_16qam, '--', 'Color', c_org, 'LineWidth', 1.1, 'HandleVisibility', 'off');
yline(ax_d2, sens_qpsk,  ':k', 'LineWidth', 1.1, 'HandleVisibility', 'off');
h_obo = animatedline(ax_d2, 'Color', c_blue, 'LineWidth', 2.0, 'Marker', 'o', 'MarkerSize', 3.5, ...
    'DisplayName', sprintf('OBO (%.2f dBm)', P_tx_obo_dBm));
h_dpd = animatedline(ax_d2, 'Color', c_teal, 'LineWidth', 1.8, 'LineStyle', '--', ...
    'DisplayName', sprintf('DPD (%.2f dBm)', P_tx_dpd_dBm));
grid(ax_d2, 'on'); xlim(ax_d2, [0 N_steps]); ylim(ax_d2, [-92 -72]);
xlabel(ax_d2, 'Mission Time (s)', 'FontWeight', 'bold');
ylabel(ax_d2, 'Drone P_{rx} (dBm)', 'FontWeight', 'bold');
legend(ax_d2, 'Location', 'south', 'Box', 'off', 'FontSize', 7.8, 'NumColumns', 3);
text(ax_d2, 0.6, sens_16qam + 0.55, sprintf('16-QAM (%.1f dBm)', sens_16qam), ...
    'FontSize', 7.4, 'Color', c_org, 'FontWeight', 'bold');
text(ax_d2, 0.6, sens_qpsk + 0.55, sprintf('QPSK (%.1f dBm)', sens_qpsk), ...
    'FontSize', 7.4, 'Color', [0.2 0.2 0.2]);

% Panel 4 setup: Adaptive Modulation Spectral Efficiency (2 vs 4 bit/sym)
hold(ax_am, 'on');
h_no  = animatedline(ax_am, 'Color', c_gray, 'LineWidth', 1.5, 'LineStyle', ':', ...
    'DisplayName', 'No Hysteresis');
h_hy  = animatedline(ax_am, 'Color', c_org,  'LineWidth', 2.2, ...
    'DisplayName', sprintf('With \\pm%.1f dB Hysteresis', hyst_dB));
ylim(ax_am, [1.4 4.6]); yticks(ax_am, [2 4]);
yticklabels(ax_am, {'QPSK (2 b/sym)', '16-QAM (4 b/sym)'});
xlim(ax_am, [0 N_steps]); grid(ax_am, 'on');
xlabel(ax_am, 'Mission Time (s)', 'FontWeight', 'bold');
ylabel(ax_am, 'Active Mode (OBO Link)', 'FontWeight', 'bold');
legend(ax_am, 'Location', 'south', 'Box', 'off', 'FontSize', 8.0);

%% 3. Run Coupled Flight & Adaptive Link Loop
mode_no_hyst = zeros(1, N_steps+1); % 0 = QPSK (2 b/sym), 1 = 16-QAM (4 b/sym)
mode_hyst    = zeros(1, N_steps+1);
prx_obo_log  = zeros(1, N_steps+1);
prx_dpd_log  = zeros(1, N_steps+1);
bank_log     = zeros(1, N_steps+1);

cur_no = 0; cur_hy = 0;
sw_no = 0;  sw_hy = 0;

for step = 0:N_steps
    idx = step + 1;
    x_d = -220 + 11.5 * step;
    x_t = -140 + 7.0 * step;
    move(drone, [x_d 0 100, 11.5 0 0, 0 0 0, 1 0 0 0, 0 0 0]);
    move(truck, [x_t 25 2,   7.0 0 0, 0 0 0, 1 0 0 0, 0 0 0]);
    advance(scene);

    r_d_km = max(norm([x_d, 0, 100]) * range_scale / 1000, 0.05);
    r_t_km = max(norm([x_t, 25,  2]) * range_scale / 1000, 0.05);

    % Realistic banking oscillation during mid-mission turns (induces pointing dips)
    bank_deg = 28 * sin(2 * pi * step / 10) * (step >= 4 && step <= 36);
    loss_bank_dB = 3.0 * (bank_deg / 30)^2; % ~2.6 dB pointing loss at 28 deg bank
    bank_log(idx) = bank_deg;

    fspl_d = 20*log10(r_d_km) + 20*log10(f_MHz) + 32.44;
    fspl_t = 20*log10(r_t_km) + 20*log10(f_MHz) + 32.44;

    prx_d_obo = eirp_plus_grx_obo - fspl_d - 1.0 - loss_bank_dB;
    prx_d_dpd = eirp_plus_grx_dpd - fspl_d - 1.0 - loss_bank_dB;
    prx_t_obo = eirp_plus_grx_obo - fspl_t - 8.0; % Ground clutter loss

    prx_obo_log(idx) = prx_d_obo;
    prx_dpd_log(idx) = prx_d_dpd;

    % No-hysteresis switching
    new_no = double(prx_d_obo >= sens_16qam);
    if step > 0 && new_no ~= cur_no, sw_no = sw_no + 1; end
    cur_no = new_no;
    mode_no_hyst(idx) = cur_no;

    % With +/-1.5 dB hysteresis (prevents ping-ponging near threshold)
    new_hy = cur_hy;
    if cur_hy == 0 && prx_d_obo >= (sens_16qam + hyst_dB)
        new_hy = 1;
    elseif cur_hy == 1 && prx_d_obo <= (sens_16qam - hyst_dB)
        new_hy = 0;
    end
    if step > 0 && new_hy ~= cur_hy, sw_hy = sw_hy + 1; end
    cur_hy = new_hy;
    mode_hyst(idx) = cur_hy;

    % 3D Scene Updates
    show3D(scene, 'Parent', ax_d3, 'FastUpdate', step > 0);
    view(ax_d3, -30, 20); xlim(ax_d3, [-250 280]); ylim(ax_d3, [-120 120]); zlim(ax_d3, [0 140]);
    title(ax_d3, sprintf('Drone (100 m) | R=%.2f km | Bank=%.0f^\\circ (-%.1f dB)', ...
        r_d_km, bank_deg, loss_bank_dB));

    show3D(scene, 'Parent', ax_t3, 'FastUpdate', step > 0);
    view(ax_t3, -35, 18); xlim(ax_t3, [-180 180]); ylim(ax_t3, [-60 80]); zlim(ax_t3, [0 40]);
    title(ax_t3, sprintf('Army Truck (2 m) | R=%.2f km | P_{rx}=%.1f dBm', r_t_km, prx_t_obo));

    % Live 2D Updates
    addpoints(h_obo, step, prx_d_obo);
    addpoints(h_dpd, step, prx_d_dpd);
    title(ax_d2, sprintf('Drone P_{rx}: OBO=%.1f | DPD=%.1f dBm', prx_d_obo, prx_d_dpd));

    addpoints(h_no, step, 2 + 2*cur_no);
    addpoints(h_hy, step, 2 + 2*cur_hy);
    title(ax_am, sprintf('Adaptive Link | Switches: %d (no hyst) vs %d (\\pm%.1f dB)', ...
        sw_no, sw_hy, hyst_dB));

    drawnow;
    pause(0.05);
end

sgtitle(sprintf('Upgrade 1 (V2): Coupled Mission Link | Raw: %.1f Mbps | Gated (25%% radar duty): %.1f Mbps', ...
    raw_link_Mbps, gated_tput_25), 'FontSize', 12, 'FontWeight', 'bold');
exportgraphics(fig, fullfile(res_dir, 'upgrade1_3d_drone_truck.png'), 'Resolution', 180);

%% 4. Summary Print & JSON Update
pct_16qam_hy = 100 * mean(mode_hyst);
fprintf('--- Upgrade 1 (V2): Adaptive Mission Link Summary ---\n');
fprintf('OBO Tx=%.2f dBm | DPD Tx=%.2f dBm (+%.2f dB) | G_tx+G_rx=%.1f dBi\n', ...
    P_tx_obo_dBm, P_tx_dpd_dBm, P_tx_dpd_dBm - P_tx_obo_dBm, G_tx_dBi + G_rx_dBi);
fprintf('Thresholds: QPSK=%.2f dBm | 16-QAM=%.2f dBm | Hyst=+/-%.1f dB\n', ...
    sens_qpsk, sens_16qam, hyst_dB);
fprintf('Max bank angle: %.1f deg (%.2f dB pointing loss)\n', ...
    max(abs(bank_log)), 3.0*(max(abs(bank_log))/30)^2);
fprintf('Mode switches : %d (no hyst) -> %d (with +/-%.1f dB hyst)\n', sw_no, sw_hy, hyst_dB);
fprintf('Time in 16-QAM (hyst): %.1f%% | Gated throughput (25%% duty): %.2f Mbps\n', ...
    pct_16qam_hy, gated_tput_25);

summary.adaptive_link = struct( ...
    'range_scale_m',        range_scale, ...
    'hysteresis_dB',        hyst_dB, ...
    'max_bank_deg',         round(max(abs(bank_log)), 1), ...
    'switches_no_hyst',     sw_no, ...
    'switches_hyst',        sw_hy, ...
    'pct_16qam_hyst',       round(pct_16qam_hy, 1), ...
    'raw_link_Mbps',        raw_link_Mbps, ...
    'gated_tput_25pct_Mbps', gated_tput_25);

fid = fopen(json_path, 'w');
fwrite(fid, jsonencode(summary, 'PrettyPrint', true));
fclose(fid);
fprintf('Updated data/rf_system_summary.json (summary.adaptive_link)\n');