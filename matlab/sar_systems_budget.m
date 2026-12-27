%% Phase 4 (V2): SAR Systems Budget with Separate L-Band SAR TX/RX Assumptions
% Telemetry PA parameters are NOT reused for the L-band SAR transmitter.
% L-band TX power, antenna gain, losses, and receiver stages are explicit assumptions
% in data/rf_operating_profile.json until hardware-specific models are available.
clear; clc; close all;

[~,cur_dir] = fileparts(pwd);
base_dir = pwd;
if strcmp(cur_dir,'matlab'), base_dir = fileparts(pwd); end
data_dir = fullfile(base_dir,'data');
res_dir = fullfile(base_dir,'results');
if ~exist(res_dir,'dir'), mkdir(res_dir); end

profile = jsondecode(fileread(fullfile(data_dir,'rf_operating_profile.json')));
json_path = fullfile(data_dir,'rf_system_summary.json');
summary = jsondecode(fileread(json_path));

%% 1. SAR Operating Profile and Assumed Dedicated L-Band TX/RX
c = 299792458;
kB = 1.380649e-23;
T0 = 290;
fc = profile.sar.center_frequency_Hz;
B = profile.sar.bandwidth_Hz;
T_chirp = profile.sar.chirp_duration_s;
prf_Hz = profile.sar.prf_Hz;
PRI_s = 1/prf_Hz;
v_drone = profile.sar.platform_speed_mps;
chirp_duty = T_chirp*prf_Hz;
assert(chirp_duty > 0 && chirp_duty <= 1, 'Invalid SAR chirp duty from profile.');

% L-band SAR transmitter assumptions (separate from summary.pa telemetry PA).
P_sar_peak_dBm = profile.sar.transmitter.peak_power_dBm_assumed;
P_sar_peak_W = 10.^((P_sar_peak_dBm-30)/10);
P_sar_avg_W = P_sar_peak_W*chirp_duty;
P_sar_avg_dBm = 10*log10(P_sar_avg_W)+30;

% Explicit assumed L-band receiver cascade. Friis gives the cascade NF.
sar_stage_NF_dB = profile.sar.receiver_stages_nf_dB_assumed(:).';
sar_stage_G_dB = profile.sar.receiver_stages_gain_dB_assumed(:).';
NF_sar_dB = friis_nf_dB(sar_stage_NF_dB,sar_stage_G_dB);
G_ant_dBi = profile.sar.tx_antenna_gain_dBi_assumed;
G_ant_lin = 10^(G_ant_dBi/10);
L_sys_dB = profile.sar.system_losses_dB_assumed;
L_sys_lin = 10^(L_sys_dB/10);
F_lin = 10^(NF_sar_dB/10);
lam = c/fc;

%% 2. Stripmap SAR NESZ using the dedicated assumed L-band SAR transmitter
R_km = linspace(0.5,10,200);
R_m = R_km*1e3;
nesz_dB = 10*log10((2*(4*pi)^3.*R_m.^3*v_drone*kB*T0*F_lin*L_sys_lin) ./ ...
    (P_sar_avg_W*(G_ant_lin^2)*(lam^3)));
nesz_1km_dB = interp1(R_km,nesz_dB,1.0);
nesz_5km_dB = interp1(R_km,nesz_dB,5.0);

%% 3. Timing, unambiguous range, and Tx/Rx isolation
R_unamb_km = (c/(2*prf_Hz))/1e3;
R_blind_pulsed_km = (c*T_chirp/2)/1e3; % only applies to a conventional T/R-blanked pulsed radar
P_lna_max_dBm = profile.coexistence.receiver_lna_compression_limit_dBm_assumed;
iso_req_fundamental_dB = P_sar_peak_dBm-P_lna_max_dBm;
h2_suppression_dBc = profile.sar.transmitter.second_harmonic_suppression_dBc_assumed;
iso_req_h2_dB = P_sar_peak_dBm-h2_suppression_dBc-P_lna_max_dBm;

%% 4. Telemetry PA endurance illustration — explicitly NOT SAR PA endurance
% These DC figures belong to the 2.4 GHz telemetry PA. The L-band SAR PA DC input
% is null in the operating profile, so full SAR mission endurance is not claimed.
Pdc_tlm_obo_W = summary.pa.Pdc_obo_W;
Pdc_tlm_dpd_W = summary.pa.Pdc_dpd_W;
P_prop_W = 180;
P_rf_base_W = 12.5;
batt_Wh_nom = 14.8*10.0;
batt_Wh_use = 0.80*batt_Wh_nom;
endur_tlm_obo_min = 60*batt_Wh_use/(P_prop_W+P_rf_base_W+Pdc_tlm_obo_W);
endur_tlm_dpd_min = 60*batt_Wh_use/(P_prop_W+P_rf_base_W+Pdc_tlm_dpd_W);
sar_tx_dc_known = ~isempty(profile.sar.transmitter.dc_power_W) && ...
    isfinite(profile.sar.transmitter.dc_power_W);
if sar_tx_dc_known
    Pdc_sar_W = profile.sar.transmitter.dc_power_W;
    endur_sar_min = 60*batt_Wh_use/(P_prop_W+P_rf_base_W+Pdc_sar_W);
else
    Pdc_sar_W = NaN;
    endur_sar_min = NaN;
end

%% 5. Analytical P/L/X-band trade table
bands = {'P-band';'L-band (Design)';'X-band'};
fc_GHz = [0.435;profile.sar.center_frequency_Hz/1e9;9.650];
lam_m = c./(fc_GHz*1e9);
ant_len_m = lam_m./deg2rad(15);
vib_1mm_deg = rad2deg(4*pi*0.001./lam_m);
fspl_5km_dB = 20*log10(5.0)+20*log10(fc_GHz*1e3)+32.44;
foliage_pen = {'High';'Moderate-High';'Low (canopy scatter)'};
canopy_csv = fullfile(data_dir,'canopy_loss.csv');
if isfile(canopy_csv)
    T_can = readtable(canopy_csv,'TextType','string');
    can_names = {'P';'L';'X'};
    for kb=1:3
        sel = T_can.band == can_names{kb};
        if nnz(sel)>=2
            foliage_pen{kb} = sprintf('%.1f dB 2-way @27 m', ...
                interp1(T_can.path_m(sel),T_can.two_way_dB(sel),27,'linear','extrap'));
        end
    end
end
dr_fit = {'Large antenna';'Current design point';'Tight IMU/gimbal'};
T_bands = table(bands,fc_GHz,round(lam_m,3),round(ant_len_m,2), ...
    round(vib_1mm_deg,2),round(fspl_5km_dB,1),foliage_pen,dr_fit, ...
    'VariableNames',{'Band','fc_GHz','Lambda_m','Ant15deg_m','Vib1mm_deg', ...
    'FSPL_5km_dB','FoliagePen','DroneVerdict'});

%% 6. Console report
fprintf('=== SAR Systems Budget (separate L-band TX/RX assumptions) ===\n');
fprintf('SAR: fc %.3f GHz, B %.1f MHz, Tchirp %.2f ms, PRF %.1f Hz, duty %.1f%%\n', ...
    fc/1e9,B/1e6,T_chirp*1e3,prf_Hz,100*chirp_duty);
fprintf('Assumed SAR TX peak %.1f dBm (%.3f W), average %.3f W (%.2f dBm)\n', ...
    P_sar_peak_dBm,P_sar_peak_W,P_sar_avg_W,P_sar_avg_dBm);
fprintf('Assumed SAR RX cascade NF: %.2f dB\n',NF_sar_dB);
fprintf('NESZ: %.2f dB @1 km; %.2f dB @5 km\n',nesz_1km_dB,nesz_5km_dB);
fprintf('Unambiguous range: %.1f km\n',R_unamb_km);
fprintf('Conventional pulsed T/R blind-range indicator: %.1f km (not applicable to simultaneous FMCW/dechirp operation)\n',R_blind_pulsed_km);
fprintf('Tx/Rx isolation refs: %.1f dB for SAR fundamental; %.1f dB for assumed H2 level\n', ...
    iso_req_fundamental_dB,iso_req_h2_dB);
fprintf('Telemetry PA-only illustrative endurance: OBO %.2f min; DPD %.2f min\n', ...
    endur_tlm_obo_min,endur_tlm_dpd_min);
if ~sar_tx_dc_known
    fprintf('SAR PA DC power is not specified; full SAR-system battery endurance is NOT calculated.\n');
end
disp(T_bands);

%% 7. Summary dashboard
c_teal=[0.08 0.56 0.47]; c_org=[0.85 0.37 0.01]; c_blue=[0.16 0.44 0.72]; c_plum=[0.47 0.24 0.56];
fig=figure('Color','w','Position',[50 50 1280 700]);
tl=tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');

ax1=nexttile(tl,1); hold(ax1,'on');
plot(ax1,R_km,nesz_dB,'Color',c_teal,'LineWidth',2);
yline(ax1,-20,':k','-20 dB reference','LabelHorizontalAlignment','left');
grid(ax1,'on'); xlabel(ax1,'Slant range (km)'); ylabel(ax1,'NESZ (dB)');
title(ax1,sprintf('L-band SAR NESZ (assumed %.0f dBm peak, %.0f%% duty)',P_sar_peak_dBm,100*chirp_duty));
legend(ax1,{sprintf('SAR TX, %.2f dBm average',P_sar_avg_dBm)},'Location','best','Box','off');

ax2=nexttile(tl,2);
bar(ax2,categorical({'Peak RF','Average RF'}),[P_sar_peak_W P_sar_avg_W],0.55,'FaceColor',c_blue,'EdgeColor','none');
grid(ax2,'on'); ylabel(ax2,'RF power (W)');
ylim(ax2,[0 1.15*P_sar_peak_W]);
title(ax2,'SAR TX peak vs. duty-averaged RF power');
text(ax2,1,P_sar_peak_W,sprintf('%.2f W',P_sar_peak_W),'HorizontalAlignment','center','VerticalAlignment','bottom');
text(ax2,2,P_sar_avg_W,sprintf('%.2f W',P_sar_avg_W),'HorizontalAlignment','center','VerticalAlignment','bottom');

ax3=nexttile(tl,3);
bar(ax3,categorical({'P-band','L-band','X-band'}),ant_len_m,0.55,'FaceColor',c_blue,'EdgeColor','none');
grid(ax3,'on'); ylabel(ax3,'Aperture width for 15 deg beam (m)');
title(ax3,'Analytical multi-band antenna size');

ax4=nexttile(tl,4);
bar(ax4,categorical({'P-band','L-band','X-band'}),vib_1mm_deg,0.55,'FaceColor',c_plum,'EdgeColor','none');
grid(ax4,'on'); ylabel(ax4,'Phase error for 1 mm path vibration (deg)');
title(ax4,'Wavelength sensitivity (analytical)');

title(tl,'SAR Systems Budget — Assumed L-band Transmitter and Receiver','FontWeight','bold');
exportgraphics(fig,fullfile(res_dir,'sar_systems_budget.png'),'Resolution',180);

%% 8. Update JSON. Keep telemetry PA data separate from SAR transmitter data.
summary.sar_tx = struct( ...
    'peak_power_dBm_assumed',P_sar_peak_dBm, ...
    'peak_power_W_assumed',P_sar_peak_W, ...
    'average_power_W_assumed',P_sar_avg_W, ...
    'average_power_dBm_assumed',P_sar_avg_dBm, ...
    'duty_cycle_from_chirp_and_prf',chirp_duty, ...
    'h2_suppression_dBc_assumed',-h2_suppression_dBc, ...
    'dc_power_W',Pdc_sar_W, ...
    'power_source',profile.sar.transmitter.note);
summary.sar_rx = struct( ...
    'NF_dB_assumed_cascade',NF_sar_dB, ...
    'stage_nf_dB_assumed',sar_stage_NF_dB, ...
    'stage_gain_dB_assumed',sar_stage_G_dB, ...
    'antenna_gain_dBi_assumed',G_ant_dBi, ...
    'system_losses_dB_assumed',L_sys_dB);
summary.systems_budget = struct( ...
    'nesz_1km_dB_assumed',round(nesz_1km_dB,2), ...
    'nesz_5km_dB_assumed',round(nesz_5km_dB,2), ...
    'sar_tx_average_power_W_assumed',round(P_sar_avg_W,4), ...
    'sar_tx_duty_cycle',chirp_duty, ...
    'sar_rx_NF_dB_assumed',round(NF_sar_dB,3), ...
    'unamb_range_km',round(R_unamb_km,2), ...
    'conventional_pulsed_blind_range_km',round(R_blind_pulsed_km,2), ...
    'tx_rx_isolation_fundamental_dB_assumed',round(iso_req_fundamental_dB,1), ...
    'tx_rx_isolation_h2_dB_assumed',round(iso_req_h2_dB,1), ...
    'telemetry_pa_endur_obo_min_illustrative',round(endur_tlm_obo_min,2), ...
    'telemetry_pa_endur_dpd_min_illustrative',round(endur_tlm_dpd_min,2), ...
    'sar_pa_dc_power_known',logical(sar_tx_dc_known), ...
    'sar_system_endurance_min',endur_sar_min, ...
    'p_band_ant15_m',round(ant_len_m(1),2), ...
    'l_band_ant15_m',round(ant_len_m(2),2), ...
    'x_band_ant15_m',round(ant_len_m(3),2));

fid=fopen(json_path,'w'); assert(fid>0,'Cannot write rf_system_summary.json.');
fwrite(fid,jsonencode(summary,'PrettyPrint',true)); fclose(fid);
fprintf('Updated data/rf_system_summary.json (sar_tx, sar_rx, systems_budget).\n');

function nf_dB = friis_nf_dB(nf_stage_dB,g_stage_dB)
    F=10.^(nf_stage_dB(:).'/10); G=10.^(g_stage_dB(:).'/10);
    Ftot=F(1); Grun=G(1);
    for q=2:numel(F)
        Ftot=Ftot+(F(q)-1)/Grun;
        Grun=Grun*G(q);
    end
    nf_dB=10*log10(Ftot);
end
