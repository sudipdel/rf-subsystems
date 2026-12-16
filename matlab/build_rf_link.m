%% Build & Run Part A End-to-End Simulink Model (rf_link.slx)
clear; clc;

[~, cur_dir] = fileparts(pwd);
base_dir = pwd;
if strcmp(cur_dir, 'matlab'), base_dir = fileparts(pwd); end
mdl_path = fullfile(base_dir, 'matlab', 'rf_link');

if bdIsLoaded('rf_link'), close_system('rf_link', 0); end
new_system('rf_link');
open_system('rf_link');

%% 1. Add Blocks (TX -> AWGN -> Phase Noise -> RX -> BER)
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

% RRC Tx Filter
add_block('simulink/User-Defined Functions/MATLAB System', 'rf_link/RRC_Tx', ...
    'System', 'comm.RaisedCosineTransmitFilter', 'Position', [385 95 475 135]);
set_param('rf_link/RRC_Tx', 'RolloffFactor', '0.35', 'OutputSamplesPerSymbol', '4');

% AWGN Channel (Eb/No = 10 dB -> sample SNR = 7.0 dB) + LO Phase Noise
add_block('simulink/User-Defined Functions/MATLAB System', 'rf_link/AWGN_Channel', ...
    'System', 'comm.AWGNChannel', 'Position', [515 95 605 135]);
set_param('rf_link/AWGN_Channel', 'NoiseMethod', 'Signal to noise ratio (SNR)', ...
    'SNR', '7.0', 'SignalPower', '0.25');

add_block('simulink/User-Defined Functions/MATLAB System', 'rf_link/Phase_Noise', ...
    'System', 'comm.PhaseNoise', 'Position', [645 95 735 135]);
set_param('rf_link/Phase_Noise', 'Level', '[-90 -110]', ...
    'FrequencyOffset', '[1e4 1e5]', 'SampleRate', '24e6');

% RRC Rx Filter
add_block('simulink/User-Defined Functions/MATLAB System', 'rf_link/RRC_Rx', ...
    'System', 'comm.RaisedCosineReceiveFilter', 'Position', [775 95 865 135]);
set_param('rf_link/RRC_Rx', 'RolloffFactor', '0.35', ...
    'InputSamplesPerSymbol', '4', 'DecimationFactor', '4');

% Native Simulink QPSK Demodulator
add_block('commdigbbndpm3/QPSK Demodulator Baseband', 'rf_link/QPSK_Demod', ...
    'OutType', 'Bit', 'Position', [905 95 995 135]);

% Error Rate & Display
load_system('commsink2');
add_block('commsink2/Error Rate Calculation', 'rf_link/Error_Rate', ...
    'N', '20', 'Position', [1035 85 1125 135]);

%% 2. Wire Blocks
add_line('rf_link', 'Noise_Src/1', 'Bit_Gen/1');
add_line('rf_link', 'Bit_Gen/1', 'To_Double/1');
add_line('rf_link', 'To_Double/1', 'QPSK_Mod/1');
add_line('rf_link', 'QPSK_Mod/1', 'RRC_Tx/1');
add_line('rf_link', 'RRC_Tx/1', 'AWGN_Channel/1');
add_line('rf_link', 'AWGN_Channel/1', 'Phase_Noise/1');
add_line('rf_link', 'Phase_Noise/1', 'RRC_Rx/1');
add_line('rf_link', 'RRC_Rx/1', 'QPSK_Demod/1');
add_line('rf_link', 'To_Double/1', 'Error_Rate/1');
add_line('rf_link', 'QPSK_Demod/1', 'Error_Rate/2');

%% 3. Configure & Save
set_param('rf_link', 'Solver', 'FixedStepDiscrete', 'StopTime', '0.02');
save_system('rf_link', mdl_path);
fprintf('Saved visual Simulink model to: %s.slx\n', mdl_path);