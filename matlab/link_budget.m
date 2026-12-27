%% Step 1 (V2): SAR Drone Downlink Data Rate & Link Budget (Synced to JSON)
% Reads measured/behavioural telemetry PA output powers from rf_system_summary.json. The SAR L-band PA is modelled separately.
clear; clc;
rng(42);

[~, cur_dir] = fileparts(pwd);
base_dir = pwd;
if strcmp(cur_dir, 'matlab'), base_dir = fileparts(pwd); end
data_dir  = fullfile(base_dir, 'data');
json_path = fullfile(data_dir, 'rf_system_summary.json');
profile_path = fullfile(data_dir, 'rf_operating_profile.json');
assert(isfile(profile_path), 'Missing data/rf_operating_profile.json.');
profile = jsondecode(fileread(profile_path));

%% 1. Load Single Source of Truth (Step 3 PA & Step 4 NF if available)
if isfile(json_path)
    summary = jsondecode(fileread(json_path));
else
    summary = struct();
end

if isfield(summary, 'pa') && isfield(summary.pa, 'P_tx_obo_dBm')
    P_tx_obo_dBm = summary.pa.P_tx_obo_dBm;
    P_tx_dpd_dBm = summary.pa.P_tx_dpd_dBm;
    fprintf('Loaded Step 3 (V2) PA from rf_system_summary.json:\n');
    fprintf('  No DPD (5 dB OBO) : %.2f dBm | With DPD (2 dB OBO): %.2f dBm\n\n', ...
        P_tx_obo_dBm, P_tx_dpd_dBm);
else
    error('Missing PA metrics in data/rf_system_summary.json. Run rf_tx_backoff.m first.');
end

if isfield(summary, 'rx') && isfield(summary.rx, 'NF_friis_dB')
    NF_dB = summary.rx.NF_friis_dB;
else
    NF_dB = profile.telemetry.receiver_noise_figure_dB; % explicit telemetry RX profile fallback
end

%% 2. Radar Data Rate Parameters
fs_radar_MSps   = profile.telemetry.adc_sample_rate_Sps / 1e6;
bits_per_sample = profile.telemetry.adc_bits;
% This is the payload/acquisition activity fraction, NOT the SAR RF chirp duty.
payload_activity_fraction = profile.telemetry.payload_activity_fraction;
is_IQ           = false;  % Set true if keeping both I and Q channels
overhead_frac   = profile.telemetry.framing_overhead_fraction;
sar_chirp_duty  = profile.sar.chirp_duration_s * profile.sar.prf_Hz;

iq_mult        = 1 + double(is_IQ);
raw_rate_Mbps  = fs_radar_MSps * bits_per_sample * payload_activity_fraction * iq_mult;
link_rate_Mbps = raw_rate_Mbps * (1 + overhead_frac);

fprintf('--- Data Rate ---\n');
fprintf('Telemetry carrier: %.3f GHz\n', profile.telemetry.carrier_Hz/1e9);
fprintf('Payload activity fraction: %.1f%% (SAR chirp duty: %.1f%%)\n', ...
    100*payload_activity_fraction, 100*sar_chirp_duty);
fprintf('Raw data rate : %.2f Mbit/s\n', raw_rate_Mbps);
fprintf('Link data rate: %.2f Mbit/s (with %.0f%% overhead)\n\n', ...
    link_rate_Mbps, overhead_frac * 100);

%% 3. RF & Channel Parameters (Conservative G_rx = 8 dBi; Patch Array = 9.09 dBi)
params.f_MHz      = profile.telemetry.carrier_Hz / 1e6; % 2.44 GHz patch-array centre
params.P_tx_dBm   = P_tx_obo_dBm; % Baseline 5 dB OBO (No DPD)
params.P_tx_dpd_dBm = P_tx_dpd_dBm;
params.G_tx_dBi   = profile.telemetry.tx_antenna_gain_dBi;
params.G_rx_dBi   = profile.telemetry.rx_antenna_gain_dBi;
params.NF_dB      = NF_dB;        % Exact Step 4 Friis cascade NF (dB)
params.margin_dB  = 2;            % Implementation margin (dB)
params.rolloff    = profile.telemetry.rrc_rolloff;
params.target_BER = profile.telemetry.target_BER;

%% 4. Evaluate QPSK (M=4) & 16-QAM (M=16): No DPD vs. With ILA DPD
res_qpsk_obo  = compute_budget(link_rate_Mbps, 'psk', 4,  params, P_tx_obo_dBm);
res_16qam_obo = compute_budget(link_rate_Mbps, 'qam', 16, params, P_tx_obo_dBm);

res_qpsk_dpd  = compute_budget(link_rate_Mbps, 'psk', 4,  params, P_tx_dpd_dBm);
res_16qam_dpd = compute_budget(link_rate_Mbps, 'qam', 16, params, P_tx_dpd_dBm);

T = table([res_qpsk_obo.sym_rate_Msym; res_16qam_obo.sym_rate_Msym], ...
    [res_qpsk_obo.bw_MHz; res_16qam_obo.bw_MHz], ...
    [res_qpsk_obo.noise_floor_dBm; res_16qam_obo.noise_floor_dBm], ...
    [res_qpsk_obo.req_EbN0_dB; res_16qam_obo.req_EbN0_dB], ...
    [res_qpsk_obo.req_SNR_dB; res_16qam_obo.req_SNR_dB], ...
    [res_qpsk_obo.sens_with_margin_dBm; res_16qam_obo.sens_with_margin_dBm], ...
    [res_qpsk_obo.max_range_km; res_16qam_obo.max_range_km], ...
    [res_qpsk_dpd.max_range_km; res_16qam_dpd.max_range_km], ...
    'RowNames', {'QPSK', '16-QAM'}, ...
    'VariableNames', {'SymRate_Msym', 'BW_MHz', 'RxNoise_dBm', ...
    'Req_EbN0_dB', 'Req_SNR_dB', 'Sensitivity_dBm', 'MaxRange_OBO_km', 'MaxRange_DPD_km'});

fprintf('--- Step 1 (V2) Link Budget (P_tx OBO = %.2f dBm | DPD = %.2f dBm | NF = %.3f dB) ---\n', ...
    P_tx_obo_dBm, P_tx_dpd_dBm, NF_dB);
disp(T);
fprintf('Note: G_rx = %.1f dBi baseline (Upgrade 3 2-elem RO4350B array = 9.09 dBi, +1.09 dB margin).\n\n', ...
    params.G_rx_dBi);

%% 5. Save .mat & Update Single-Source-of-Truth JSON
save(fullfile(data_dir, 'step1_link_budget.mat'), 'T', 'params', 'P_tx_dpd_dBm');

summary.link_budget = struct( ...
    'f_MHz', params.f_MHz, ...
    'raw_rate_Mbps', raw_rate_Mbps, ...
    'link_rate_Mbps', link_rate_Mbps, ...
    'G_tx_dBi', params.G_tx_dBi, ...
    'G_rx_dBi', params.G_rx_dBi, ...
    'NF_dB', NF_dB, ...
    'payload_activity_fraction', payload_activity_fraction, ...
    'sar_chirp_duty_fraction', sar_chirp_duty, ...
    'sar_prf_Hz', profile.sar.prf_Hz, ...
    'sar_chirp_duration_s', profile.sar.chirp_duration_s, ...
    'margin_dB', params.margin_dB, ...
    'P_tx_obo_dBm', P_tx_obo_dBm, ...
    'P_tx_dpd_dBm', P_tx_dpd_dBm, ...
    'qpsk_sens_dBm', round(res_qpsk_obo.sens_with_margin_dBm, 3), ...
    'qam16_sens_dBm', round(res_16qam_obo.sens_with_margin_dBm, 3), ...
    'qpsk_range_obo_km', round(res_qpsk_obo.max_range_km, 3), ...
    'qam16_range_obo_km', round(res_16qam_obo.max_range_km, 3), ...
    'qpsk_range_dpd_km', round(res_qpsk_dpd.max_range_km, 3), ...
    'qam16_range_dpd_km', round(res_16qam_dpd.max_range_km, 3));

fid = fopen(json_path, 'w');
fwrite(fid, jsonencode(summary, 'PrettyPrint', true));
fclose(fid);
fprintf('Saved data/step1_link_budget.mat and updated data/rf_system_summary.json\n');

%% Helper Function
function out = compute_budget(Rb_Mbps, mod_type, M, p, P_tx_dBm)
    k = log2(M);
    out.sym_rate_Msym = Rb_Mbps / k;
    out.bw_MHz = out.sym_rate_Msym * (1 + p.rolloff);
    B_Hz = out.bw_MHz * 1e6;

    N0_dBm = -174 + 10 * log10(B_Hz);
    out.noise_floor_dBm = N0_dBm + p.NF_dB;

    ebno_grid = 0:0.05:20;
    if strcmp(mod_type, 'psk')
        ber_curve = berawgn(ebno_grid, 'psk', M, 'nondiff');
    else
        ber_curve = berawgn(ebno_grid, 'qam', M);
    end
    out.req_EbN0_dB = interp1(log10(ber_curve), ebno_grid, log10(p.target_BER));
    out.req_SNR_dB  = out.req_EbN0_dB + 10 * log10(Rb_Mbps / out.bw_MHz);

    out.sens_no_margin_dBm   = out.noise_floor_dBm + out.req_SNR_dB;
    out.sens_with_margin_dBm = out.sens_no_margin_dBm + p.margin_dB;
    allowed_loss_dB = P_tx_dBm + p.G_tx_dBi + p.G_rx_dBi - out.sens_with_margin_dBm;
    out.max_range_km = 10^((allowed_loss_dB - 20*log10(p.f_MHz) - 32.44) / 20);
end