%% Upgrade 1: 2x2 Live 3D Drone & Army Truck Dashboard (Synced to Main v1)
clear; clc; close all;
[~, cur_dir] = fileparts(pwd);
base_dir = pwd;
if strcmp(cur_dir, 'matlab'), base_dir = fileparts(pwd); end

scene = uavScenario('UpdateRate', 10, 'ReferenceLocation', [0 0 0]);
addMesh(scene, 'polygon', {[-400 -400; 400 -400; 400 400; -400 400], [-2 0]}, [0.88 0.88 0.85]);
addMesh(scene, 'cylinder', {[0 0 6], [0 18]}, [0.8 0.2 0.2]);

drone = uavPlatform('SAR_Drone', scene, 'ReferenceFrame', 'ENU', 'InitialPosition', [-200 0 100]);
updateMesh(drone, 'quadrotor', {22}, [0 0.45 0.74], [0 0 0], [1 0 0 0]);

truck = uavPlatform('Army_Truck', scene, 'ReferenceFrame', 'ENU', 'InitialPosition', [-120 25 2]);
updateMesh(truck, 'cuboid', {[20 9 7]}, [0.25 0.42 0.20], [0 0 0], [1 0 0 0]);

fig = figure('Color', 'w', 'Position', [60 60 1150 680]);
ax_d3 = subplot(2, 2, 1); ax_t3 = subplot(2, 2, 2);
ax_d2 = subplot(2, 2, 3); ax_t2 = subplot(2, 2, 4);
setup(scene);

% Step 1 / Step 5 baseline: P_tx = 16.43 dBm, G_tx = 3 dBi, G_rx = 8 dBi
p_tx_plus_g = 16.43 + 3.0 + 8.0;  % 27.43 dBm
sens_qpsk = -87.417; sens_16qam = -82.767;
range_scale = 15;                 % 1 m visual scene unit = 15 m real-world slant range

h_d = animatedline(ax_d2, 'Color', 'b', 'LineWidth', 2, 'Marker', 'o', 'MarkerSize', 4);
yline(ax_d2, sens_16qam, 'r--', '16-QAM'); yline(ax_d2, sens_qpsk, 'k--', 'QPSK');
grid(ax_d2, 'on'); xlim(ax_d2, [0 30]); ylim(ax_d2, [-95 -55]);
xlabel(ax_d2, 'Time (s)'); ylabel(ax_d2, 'Drone P_{rx} (dBm)');

h_t = animatedline(ax_t2, 'Color', [0.2 0.5 0.2], 'LineWidth', 2, 'Marker', 's', 'MarkerSize', 4);
yline(ax_t2, sens_16qam, 'r--', '16-QAM'); yline(ax_t2, sens_qpsk, 'k--', 'QPSK');
grid(ax_t2, 'on'); xlim(ax_t2, [0 30]); ylim(ax_t2, [-95 -55]);
xlabel(ax_t2, 'Time (s)'); ylabel(ax_t2, 'Truck P_{rx} (dBm)');

for step = 0:30
    x_d = -200 + 15 * step;
    x_t = -120 + 8 * step;
    move(drone, [x_d 0 100, 15 0 0, 0 0 0, 1 0 0 0, 0 0 0]);
    move(truck, [x_t 25 2,   8 0 0, 0 0 0, 1 0 0 0, 0 0 0]);
    advance(scene);

    r_d_km = max(norm([x_d, 0, 100]) * range_scale / 1000, 0.05);
    r_t_km = max(norm([x_t, 25,  2]) * range_scale / 1000, 0.05);
    prx_d = p_tx_plus_g - (20*log10(r_d_km) + 20*log10(2400) + 32.44) - 1.0;
    prx_t = p_tx_plus_g - (20*log10(r_t_km) + 20*log10(2400) + 32.44) - 8.0;

    show3D(scene, 'Parent', ax_d3, 'FastUpdate', step > 0);
    view(ax_d3, -30, 20); xlim(ax_d3, [-250 280]); ylim(ax_d3, [-120 120]); zlim(ax_d3, [0 140]);
    title(ax_d3, sprintf('Drone (100 m) | R=%.1f km', r_d_km));

    show3D(scene, 'Parent', ax_t3, 'FastUpdate', step > 0);
    view(ax_t3, -35, 18); xlim(ax_t3, [-160 160]); ylim(ax_t3, [-60 80]); zlim(ax_t3, [0 40]);
    title(ax_t3, sprintf('Army Truck (2 m) | R=%.1f km', r_t_km));

    addpoints(h_d, step, prx_d);
    addpoints(h_t, step, prx_t);
    title(ax_d2, sprintf('Live Drone P_{rx} = %.1f dBm', prx_d));
    title(ax_t2, sprintf('Live Truck P_{rx} = %.1f dBm', prx_t));
    drawnow;
    pause(0.08);
end
saveas(fig, fullfile(base_dir, 'results', 'upgrade1_3d_drone_truck.png'));