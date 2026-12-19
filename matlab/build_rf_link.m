%% Build & Run Part A End-to-End Simulink Model (rf_link.slx)
clear; clc;

[~, cur_dir] = fileparts(pwd);
base_dir = pwd;
if strcmp(cur_dir, 'matlab'), base_dir = fileparts(pwd); end
mdl_path = fullfile(base_dir, 'matlab', 'rf_link');

if bdIsLoaded('rf_link'), close_system('rf_link', 0); end
new_system('rf_link');
open_system('rf_link');

%% 1. Parameters
EbNo_dB = 7.0;
k_bits  = 2;    % QPSK
sps     = 4;    % RRC oversampling
SNR_dB  = EbNo_dB + 10*log10(k_bits / sps); % ~3.99 dB

%% 2. Add Blocks (TX -> AWGN -> Phase Noise -> RX -> BER)
% 2000-bit frame source at 12 Mbit/s
add_block('simulink/Sources/Random Number', 'rf_link/Noise_Src', ...
    'Mean', 'zeros(2000,1)', 'Variance', 'ones(2000,1)', ...
    'SampleTime', '2000/12e6', 'Position', [30 100 60 130]);
add_block('simulink/Logic and Bit Operations/Compare To Zero', 'rf_link/Bit_Gen', ...
    'relop', '>', 'Position', [95 100 130 130]);
add_block('simulink/Signal Attributes/Data Type Conversion', 'rf_link/To_Double', ...
    'OutDataTypeStr', 'double', 'Position', [165 100 215 130]);

% Native Simulink QPSK Modulator
load_system('commdigbbndpm3');
add_block('commdigbbndpm3/QPSK Modulator Baseband', 'rf_link/QPSK_Mod', ...
    'InType', 'Bit', 'Position', [255 95 345 135]);

% RRC Tx Filter (default FilterSpanInSymbols = 10)
add_block('simulink/User-Defined Functions/MATLAB System', 'rf_link/RRC_Tx', ...
    'System', 'comm.RaisedCosineTransmitFilter', 'Position', [385 95 475 135]);
set_param('rf_link/RRC_Tx', ...
    'RolloffFactor', '0.35', 'OutputSamplesPerSymbol', num2str(sps), ...
    'SimulateUsing', 'Interpreted execution');

% AWGN Channel + LO Phase Noise
add_block('simulink/User-Defined Functions/MATLAB System', 'rf_link/AWGN_Channel', ...
    'System', 'comm.AWGNChannel', 'Position', [515 95 605 135]);
set_param('rf_link/AWGN_Channel', ...
    'NoiseMethod', 'Signal to noise ratio (SNR)', ...
    'SNR', sprintf('%.4f', SNR_dB), 'SignalPower', '0.25', ...
    'SimulateUsing', 'Interpreted execution');

add_block('simulink/User-Defined Functions/MATLAB System', 'rf_link/Phase_Noise', ...
    'System', 'comm.PhaseNoise', 'Position', [645 95 735 135]);
set_param('rf_link/Phase_Noise', ...
    'Level', '[-90 -110]', 'FrequencyOffset', '[1e4 1e5]', ...
    'SampleRate', '24e6', ...
    'SimulateUsing', 'Interpreted execution');

% RRC Rx Filter (default FilterSpanInSymbols = 10)
add_block('simulink/User-Defined Functions/MATLAB System', 'rf_link/RRC_Rx', ...
    'System', 'comm.RaisedCosineReceiveFilter', 'Position', [775 95 865 135]);
set_param('rf_link/RRC_Rx', ...
    'RolloffFactor', '0.35', 'InputSamplesPerSymbol', num2str(sps), ...
    'DecimationFactor', num2str(sps), ...
    'SimulateUsing', 'Interpreted execution');

% Native Simulink QPSK Demodulator
add_block('commdigbbndpm3/QPSK Demodulator Baseband', 'rf_link/QPSK_Demod', ...
    'OutType', 'Bit', 'Position', [905 95 995 135]);

% Error Rate Calculation (Tx+Rx RRC group delay = 10 symbols = 20 bits)
load_system('commsink2');
add_block('commsink2/Error Rate Calculation', 'rf_link/BER_Calc', ...
    'N', '20', 'st_delay', '20', 'PMode', 'Port', 'Position', [1040 85 1130 145]);

add_block('simulink/Sinks/To Workspace', 'rf_link/Err_Out', ...
    'VariableName', 'err_stats', 'SaveFormat', 'Array', 'Position', [1170 100 1235 130]);

%% 3. Wire Connections & Auto-Arrange
add_line('rf_link', 'Noise_Src/1',    'Bit_Gen/1',    'autorouting', 'on');
add_line('rf_link', 'Bit_Gen/1',      'To_Double/1',  'autorouting', 'on');
add_line('rf_link', 'To_Double/1',    'QPSK_Mod/1',   'autorouting', 'on');
add_line('rf_link', 'QPSK_Mod/1',     'RRC_Tx/1',     'autorouting', 'on');
add_line('rf_link', 'RRC_Tx/1',       'AWGN_Channel/1','autorouting','on');
add_line('rf_link', 'AWGN_Channel/1', 'Phase_Noise/1','autorouting', 'on');
add_line('rf_link', 'Phase_Noise/1',  'RRC_Rx/1',     'autorouting', 'on');
add_line('rf_link', 'RRC_Rx/1',       'QPSK_Demod/1', 'autorouting', 'on');
add_line('rf_link', 'To_Double/1',    'BER_Calc/1',   'autorouting', 'on');
add_line('rf_link', 'QPSK_Demod/1',   'BER_Calc/2',   'autorouting', 'on');
add_line('rf_link', 'BER_Calc/1',     'Err_Out/1',    'autorouting', 'on');

Simulink.BlockDiagram.arrangeSystem('rf_link');

%% 4. Configure, Save & Run
set_param('rf_link', 'SolverType', 'Fixed-step', 'FixedStep', 'auto', 'StopTime', '0.05');
save_system('rf_link', mdl_path);

simOut = sim('rf_link');
es = simOut.err_stats(end, :); % [BER, NumErrors, TotalBits]
ber_sim = es(1); n_err = es(2); n_bits = es(3);
ber_th  = berawgn(EbNo_dB, 'psk', 4, 'nondiff');

fprintf('\n--- rf_link.slx Verification (Eb/N0 = %.1f dB | SNR = %.2f dB) ---\n', EbNo_dB, SNR_dB);
fprintf('Simulink BER : %.3e (%d / %d bits)\n', ber_sim, n_err, n_bits);
fprintf('Theory AWGN  : %.3e (includes small Phase Noise penalty)\n', ber_th);