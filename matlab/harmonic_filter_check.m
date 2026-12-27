%% Upgrade 2 (V2): Coexistence, Corrected Pulse Blanking, and Physical H2 Estimate
% Two deliberately separate experiments are reported:
%   A) A sampled-baseband +20 to +40 MHz blocker stress test for BER/filter/blanking.
%      This is a synthetic near-adjacent stress test, NOT the physical SAR second harmonic.
%   B) A physical frequency/power estimate for the L-band SAR second harmonic at the
%      telemetry receiver RF input. Its 60-460 MHz offset is assessed against the configured
%      complex-baseband Nyquist range; no BER claim is inferred if it lies outside that range.
clear; clc; close all;
rng(42);

[~, cur_dir] = fileparts(pwd);
base_dir = pwd;
if strcmp(cur_dir, 'matlab'), base_dir = fileparts(pwd); end
data_dir = fullfile(base_dir, 'data');
res_dir  = fullfile(base_dir, 'results');
if ~exist(res_dir, 'dir'), mkdir(res_dir); end

profile_path = fullfile(data_dir, 'rf_operating_profile.json');
json_path = fullfile(data_dir, 'rf_system_summary.json');
assert(isfile(profile_path) && isfile(json_path), 'Missing operating profile or rf_system_summary.json.');
profile = jsondecode(fileread(profile_path));
summary = jsondecode(fileread(json_path));

P_tx_tlm_obo_dBm = summary.pa.P_tx_obo_dBm;
P_tx_tlm_dpd_dBm = summary.pa.P_tx_dpd_dBm;
link_rate_Mbps = summary.link_budget.link_rate_Mbps;
prf_Hz = profile.sar.prf_Hz;
PRI_s = 1 / prf_Hz;
T_chirp_s = profile.sar.chirp_duration_s;
duty_sar = T_chirp_s * prf_Hz;
assert(duty_sar > 0 && duty_sar <= 1, 'SAR chirp duty must be in (0,1].');

% Load PLL frequency trajectory to preserve its sweep shape in the synthetic stress test.
chirp_csv = fullfile(data_dir, 'chirp_phase_error.csv');
assert(isfile(chirp_csv), 'Missing chirp_phase_error.csv. Run step8_phase_noise.m first.');
T_ch = readtable(chirp_csv);
required = {'time_s','actual_freq_Hz'};
assert(all(ismember(required, T_ch.Properties.VariableNames)), 'chirp_phase_error.csv schema is incomplete.');
t_ch = T_ch.time_s(:);
f_ch = T_ch.actual_freq_Hz(:);
f_ch_norm = (f_ch - f_ch(1)) / max(eps, (f_ch(end) - f_ch(1)));
f_ch_norm = min(max(f_ch_norm, 0), 1);

%% A. Synthetic sampled-baseband blocker stress test
M = 4; k = log2(M);
sps = profile.telemetry.coexistence_samples_per_symbol;
span = profile.telemetry.rrc_span_symbols;
rolloff = profile.telemetry.rrc_rolloff;
Rs_Msym = link_rate_Mbps / k;        % QPSK symbol rate from configured information bit rate
fs = Rs_Msym * 1e6 * sps;           % configured complex-baseband sample rate
Rb = Rs_Msym * 1e6 * k;
ebno = 8;
N_bits = 200000;
N_rep = 10;
spur_dB = profile.coexistence.synthetic_stress_amplitude_dB_over_wanted;
clip_level = 2.0;

f_stress_start = profile.coexistence.synthetic_baseband_stress_offset_start_Hz;
f_stress_stop = profile.coexistence.synthetic_baseband_stress_offset_stop_Hz;
assert(f_stress_stop < fs/2, 'Synthetic stress offsets must remain below complex-baseband Nyquist.');

txFilter = comm.RaisedCosineTransmitFilter('RolloffFactor', rolloff, ...
    'FilterSpanInSymbols', span, 'OutputSamplesPerSymbol', sps);
rxFilter = comm.RaisedCosineReceiveFilter('RolloffFactor', rolloff, ...
    'FilterSpanInSymbols', span, 'InputSamplesPerSymbol', sps, 'DecimationFactor', sps);
snr_samp = ebno + 10*log10(k) - 10*log10(sps);
clip_adc = @(x) complex(min(max(real(x), -clip_level), clip_level), ...
                         min(max(imag(x), -clip_level), clip_level));
delay_bits = span * k;               % Combined TX/RX RRC bit delay

% IF low-pass filter is applied before the modelled +/-2 V limiter.
lpFilt = designfilt('lowpassfir', 'FilterOrder', 64, ...
    'PassbandFrequency', 5e6, 'StopbandFrequency', 15e6, 'SampleRate', fs);
[H, fH] = freqz(lpFilt, 4096, fs);
stop_att_dB = -max(20*log10(abs(H(fH >= 15e6)) + eps));
pass_dev_dB = max(abs(20*log10(abs(H(fH <= 5e6)) + eps)));
gd_samples = (numel(lpFilt.Coefficients)-1)/2;
lag_bits = round(gd_samples/sps) * k;

% Blanking fractions are fractions of the PRI. Guard time removes RRC edge transients.
blank_fraction_50 = duty_sar;          % blank for full SAR chirp interval
blank_fraction_25 = 0.25;              % blank only first quarter of each PRI
symbol_rate = Rs_Msym * 1e6;
gate_guard_s = span / symbol_rate;     % one RRC span as a conservative edge guard

assert(mod(N_bits,k)==0,'N_bits must contain a whole number of QPSK symbols.');
N_symbols = N_bits/k;
tx_group_delay_symbols = span/2; % TX RRC group delay in symbols
t_symbol_center = ((0:N_symbols-1)' + tx_group_delay_symbols + 0.5) / symbol_rate;
% Both bits in one QPSK symbol share the same physical symbol time.
t_bit_center = repelem(t_symbol_center,k);
phase_bit = mod(t_bit_center, PRI_s);
keep_mask_50 = phase_bit >= blank_fraction_50*PRI_s + gate_guard_s & phase_bit < PRI_s - gate_guard_s;
keep_mask_25 = phase_bit >= blank_fraction_25*PRI_s + gate_guard_s & phase_bit < PRI_s - gate_guard_s;
retained_active_fraction_50 = mean(phase_bit(keep_mask_50) < T_chirp_s);
retained_active_fraction_25 = mean(phase_bit(keep_mask_25) < T_chirp_s);

errs = zeros(1,5); nbits = zeros(1,5);
last_x_int = []; last_x_filt = []; last_f_spur = []; last_t = [];
for rep = 1:N_rep
    rng(rep);
    reset(txFilter);
    b = randi([0 1], N_bits, 1);
    s = pskmod(b, M, pi/4, 'InputType', 'bit');
    x_tx = txFilter(s);
    x_tx = x_tx / max(rms(x_tx), eps);
    x_awgn = awgn(x_tx, snr_samp, 'measured');

    t = (0:length(x_awgn)-1)' / fs;
    t_mod = mod(t, PRI_s);
    h2_active = t_mod < T_chirp_s;

    % Synthetic 20-40 MHz offset is shaped by the measured PLL sweep but remains
    % explicitly an in-band stress surrogate. Integrate phase on the full continuous
    % time vector so phase does not jump across the inactive part of each PRI.
    f_stress = zeros(size(t));
    if any(h2_active)
        f_norm_rep = interp1(t_ch, f_ch_norm, t_mod(h2_active), 'linear', 'extrap');
        f_stress(h2_active) = f_stress_start + (f_stress_stop-f_stress_start).*f_norm_rep;
    end
    phase_stress = 2*pi*cumtrapz(t, f_stress);
    spur = (10^(spur_dB/20) * rms(x_awgn)) .* double(h2_active) .* exp(1j*phase_stress);
    x_int = x_awgn + spur;
    x_filt = filter(lpFilt, x_int);

    % Receiver mute/blanking is applied to the waveform, not merely to the BER mask.
    keep_sample_50 = mod(t, PRI_s) >= blank_fraction_50*PRI_s;
    keep_sample_25 = mod(t, PRI_s) >= blank_fraction_25*PRI_s;
    x_gate_50 = x_int .* keep_sample_50;
    x_gate_25 = x_int .* keep_sample_25;

    [e1,n1] = count_errors(b, x_awgn,   rxFilter, clip_adc, M, delay_bits, true(N_bits,1));
    [e2,n2] = count_errors(b, x_int,    rxFilter, clip_adc, M, delay_bits, true(N_bits,1));
    [e3,n3] = count_errors(b, x_filt,   rxFilter, clip_adc, M, delay_bits+lag_bits, true(N_bits,1));
    [e4,n4] = count_errors(b, x_gate_50,rxFilter, clip_adc, M, delay_bits, keep_mask_50);
    [e5,n5] = count_errors(b, x_gate_25,rxFilter, clip_adc, M, delay_bits, keep_mask_25);
    errs = errs + [e1 e2 e3 e4 e5];
    nbits = nbits + [n1 n2 n3 n4 n5];

    last_x_int = x_int; last_x_filt = x_filt; last_f_spur = f_stress; last_t = t;
end

ber = errs ./ max(nbits,1);
ber_theory = berawgn(ebno, 'psk', M, 'nondiff');
tput_Mbps = link_rate_Mbps .* (nbits ./ max(nbits(1),1));

% PSD attenuation measures only the explicitly synthetic +20..+40 MHz stress interval.
win = blackmanharris(2048);
[p1,f1] = pwelch(last_x_int, win, 1024, 2048, fs, 'centered', 'power');
[p2,f2] = pwelch(last_x_filt, win, 1024, 2048, fs, 'centered', 'power');
psd_mask = f1 >= f_stress_start & f1 <= f_stress_stop;
psd_rej_dB = 10*log10(mean(p1(psd_mask))/max(mean(p2(psd_mask)),eps));

%% B. Physical L-band SAR second-harmonic frequency and blocker-power estimate
sar_start_Hz = profile.sar.start_frequency_Hz;
sar_stop_Hz = profile.sar.stop_frequency_Hz;
tlm_carrier_Hz = profile.telemetry.carrier_Hz;
h2_start_Hz = 2*sar_start_Hz;
h2_stop_Hz = 2*sar_stop_Hz;
h2_offset_start_Hz = h2_start_Hz - tlm_carrier_Hz;
h2_offset_stop_Hz = h2_stop_Hz - tlm_carrier_Hz;
tlm_band_upper_Hz = profile.telemetry.band_upper_Hz;
h2_offset_from_band_upper_start_Hz = h2_start_Hz - tlm_band_upper_Hz;
h2_offset_from_band_upper_stop_Hz = h2_stop_Hz - tlm_band_upper_Hz;
P_sar_peak_dBm = profile.sar.transmitter.peak_power_dBm_assumed;
h2_suppression_dBc = profile.sar.transmitter.second_harmonic_suppression_dBc_assumed;
iso_bounds = profile.coexistence.tx_rx_isolation_sweep_dB;
iso_dB = linspace(iso_bounds(1), iso_bounds(2), 21);
p_h2_rx_dBm = P_sar_peak_dBm - h2_suppression_dBc - iso_dB;
lna_limit_dBm = profile.coexistence.receiver_lna_compression_limit_dBm_assumed;
p_h2_at_40dB_dBm = P_sar_peak_dBm - h2_suppression_dBc - 40;
physical_h2_sampled = (h2_offset_start_Hz >= -fs/2 && h2_offset_stop_Hz <= fs/2);

rx_noise_dBm = -174 + 10*log10(6e6*(1+rolloff)) + profile.telemetry.receiver_noise_figure_dB;

%% Print Results
labels = {'Clean AWGN'; 'Synthetic blocker'; 'IF filter before clip'; '50% blanking'; '25% blanking'};
fprintf('=== Upgrade 2: Coexistence and Pulse Blanking ===\n');
fprintf('Native SAR timing: PRF %.0f Hz, PRI %.3f ms, chirp %.3f ms (%.1f%% duty)\n', ...
    prf_Hz, PRI_s*1e3, T_chirp_s*1e3, 100*duty_sar);
fprintf('Retained bits overlapping active chirp: 50%% blank %.3f%%; 25%% blank %.3f%%\n', ...
    100*retained_active_fraction_50,100*retained_active_fraction_25);
fprintf('Synthetic sampled-baseband stress: +%.1f dB, %.1f..%.1f MHz offset\n', ...
    spur_dB, f_stress_start/1e6, f_stress_stop/1e6);
for i=1:5
    fprintf('%-24s BER %.3e (%d / %d) | effective throughput %.3f Mbps\n', ...
        labels{i}, ber(i), errs(i), nbits(i), tput_Mbps(i));
end
fprintf('IF filter rejection %.1f dB (ideal response); measured stress-band PSD attenuation %.1f dB\n', ...
    stop_att_dB, psd_rej_dB);
fprintf('\nPhysical SAR H2: %.3f..%.3f GHz; offset from telemetry carrier %.1f..%.1f MHz\n', ...
    h2_start_Hz/1e9, h2_stop_Hz/1e9, h2_offset_start_Hz/1e6, h2_offset_stop_Hz/1e6);
fprintf('Assumed SAR Tx peak %.1f dBm, H2 suppression %.1f dBc; at 40 dB isolation: %.1f dBm at Rx antenna input\n', ...
    P_sar_peak_dBm, h2_suppression_dBc, p_h2_at_40dB_dBm);
fprintf('LNA compression reference %.1f dBm; blocker margin at 40 dB isolation %.1f dB\n', ...
    lna_limit_dBm, lna_limit_dBm-p_h2_at_40dB_dBm);
fprintf('Physical H2 directly represented in %.1f MS/s baseband: %s (no BER inferred from physical H2 estimate)\n',fs/1e6, ...
    string(physical_h2_sampled));

%% Figure: synthetic BER experiment plus physical blocker estimate
c_red=[0.80 0.22 0.18]; c_blue=[0.16 0.44 0.72]; c_teal=[0.08 0.56 0.47]; c_org=[0.85 0.37 0.01];
fig=figure('Color','w','Position',[50 80 1450 470]);
tl=tiledlayout(fig,1,3,'TileSpacing','compact','Padding','compact');

ax1=nexttile(tl,1); hold(ax1,'on');
plot(ax1,f1/1e6,10*log10(p1+eps),'Color',c_red,'LineWidth',1.2);
plot(ax1,f2/1e6,10*log10(p2+eps),'Color',c_blue,'LineWidth',1.5);
xline(ax1,f_stress_start/1e6,':k'); xline(ax1,f_stress_stop/1e6,':k');
grid(ax1,'on'); xlabel(ax1,'Complex-baseband offset (MHz)'); ylabel(ax1,'PSD (dB/Hz)');
title(ax1,'Synthetic +20 to +40 MHz Stress Test');
legend(ax1,{'Before IF filter','After IF filter'},'Location','best','Box','off');


ax2 = nexttile(tl,2);

cats = categorical({'Unmitigated','IF filter', ...
    '50% blank','25% blank'});

cats = reordercats(cats, ...
    {'Unmitigated','IF filter','50% blank','25% blank'});

vals = [ber(2), ber(3), ber(4), ber(5)];

% Convert negative log10(BER) into a positive score.
% Higher bars now indicate better BER performance.
ber_score = -log10(max(vals,1e-12));

bar(ax2,cats,ber_score,0.58, ...
    'FaceColor',c_blue,'EdgeColor','none');

% AWGN theoretical reference
yline(ax2,-log10(ber_theory),':k','AWGN theory');

ylabel(ax2,'-log_{10}(BER) (higher is better)');
grid(ax2,'on');

title(ax2,'Measured BER on Retained Bits');

% Keep all bars above zero and leave room for labels.
ylim(ax2,[0 max([ber_score(:); -log10(ber_theory)])+0.9]);

for q = 1:numel(vals)
    text(ax2,q,ber_score(q)+0.12, ...
        sprintf('BER = %.2e\n%.2f Mbps', ...
        vals(q),tput_Mbps(q+1)), ...
        'HorizontalAlignment','center', ...
        'VerticalAlignment','bottom', ...
        'FontSize',8);
end

ax3=nexttile(tl,3); hold(ax3,'on');
plot(ax3,iso_dB,p_h2_rx_dBm,'Color',c_org,'LineWidth',2);
yline(ax3,lna_limit_dBm,'--r','Assumed LNA compression reference');
grid(ax3,'on'); xlabel(ax3,'Assumed Tx-to-Rx isolation (dB)'); ylabel(ax3,'H2 blocker at Rx antenna input (dBm)');
title(ax3,sprintf('Physical SAR H2: %.2f-%.2f GHz',h2_start_Hz/1e9,h2_stop_Hz/1e9));

sgtitle(tl,'Upgrade 2: Synthetic In-Band Stress Test and Separate Physical H2 Estimate','FontWeight','bold');
exportgraphics(fig,fullfile(res_dir,'upgrade2_harmonic_filter.png'),'Resolution',180);

%% Update summary JSON without conflating the two interference models
summary.coexistence = struct( ...
    'prf_Hz',prf_Hz, ...
    'chirp_duration_s',T_chirp_s, ...
    'sar_chirp_duty_fraction',duty_sar, ...
    'synthetic_stress_offset_start_Hz',f_stress_start, ...
    'synthetic_stress_offset_stop_Hz',f_stress_stop, ...
    'synthetic_stress_amplitude_dB',spur_dB, ...
    'ideal_freqz_rej_dB',round(stop_att_dB,2), ...
    'observed_psd_rej_dB',round(psd_rej_dB,2), ...
    'ber_theory',ber_theory, ...
    'ber_clean',ber(1), ...
    'errors_clean',errs(1), ...
    'bits_compared_unmitigated_50pct',nbits(2), ...
    'errors_unmitigated_50pct',errs(2), ...
    'bits_compared_if_filter',nbits(3), ...
    'errors_if_filter',errs(3), ...
    'ber_unmitigated_50pct',ber(2), ...
    'ber_if_filter',ber(3), ...
    'ber_gated_50pct',ber(4), ...
    'ber_gated_25pct',ber(5), ...
    'bits_compared_clean',nbits(1), ...
    'bits_compared_gated_50pct',nbits(4), ...
    'bits_compared_gated_25pct',nbits(5), ...
    'errors_gated_50pct',errs(4), ...
    'errors_gated_25pct',errs(5), ...
    'tput_raw_Mbps',link_rate_Mbps, ...
    'tput_gated_50pct_Mbps',round(tput_Mbps(4),3), ...
    'tput_gated_25pct_Mbps',round(tput_Mbps(5),3), ...
    'blanking_guard_s',gate_guard_s, ...
    'retained_active_interference_fraction_50pct',retained_active_fraction_50, ...
    'retained_active_interference_fraction_25pct',retained_active_fraction_25, ...
    'physical_h2_start_Hz',h2_start_Hz, ...
    'physical_h2_stop_Hz',h2_stop_Hz, ...
    'physical_h2_offset_start_Hz',h2_offset_start_Hz, ...
    'physical_h2_offset_stop_Hz',h2_offset_stop_Hz, ...
    'telemetry_band_upper_Hz',tlm_band_upper_Hz, ...
    'physical_h2_offset_from_band_upper_start_Hz',h2_offset_from_band_upper_start_Hz, ...
    'physical_h2_offset_from_band_upper_stop_Hz',h2_offset_from_band_upper_stop_Hz, ...
    'sar_tx_peak_power_dBm_assumed',P_sar_peak_dBm, ...
    'h2_suppression_dBc_assumed',-h2_suppression_dBc, ...
    'tx_rx_isolation_40dB_h2_at_rx_dBm',p_h2_at_40dB_dBm, ...
    'lna_compression_reference_dBm_assumed',lna_limit_dBm, ...
    'synthetic_bb_sample_rate_Hz',fs, ...
    'physical_h2_sampled_in_synthetic_baseband',logical(physical_h2_sampled), ...
    'rx_noise_dBm_ref',rx_noise_dBm, ...
    'model_note','20-40 MHz signal is synthetic baseband stress; physical SAR H2 is estimated separately as 2.50-2.90 GHz out-of-band blocker. QPSK paired bits use a common symbol-centre time for blanking masks.');

fid=fopen(json_path,'w'); assert(fid>0,'Cannot write rf_system_summary.json.');
fwrite(fid,jsonencode(summary,'PrettyPrint',true)); fclose(fid);
fprintf('Updated data/rf_system_summary.json (summary.coexistence).\n');

function [n_err,n_cmp] = count_errors(b,x,rxFilter,clip_adc,M,total_delay_bits,keep_mask)
    reset(rxFilter);
    y = pskdemod(rxFilter(clip_adc(x)),M,pi/4,'OutputType','bit');
    n_cmp_full = min(numel(b),numel(y))-total_delay_bits;
    if n_cmp_full <= 0
        error('Not enough decoded bits after filter delay.');
    end
    b_ref = b(1:n_cmp_full);
    y_ref = y(total_delay_bits+1:total_delay_bits+n_cmp_full);
    m_use = keep_mask(1:n_cmp_full);
    n_cmp = sum(m_use);
    if n_cmp == 0
        error('No valid bits remain after blanking and guard-time masking.');
    end
    [n_err,~] = biterr(b_ref(m_use),y_ref(m_use));
end
