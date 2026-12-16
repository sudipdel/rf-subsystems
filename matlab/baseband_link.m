%% Step 2: Baseband QPSK Link with RRC Pulse Shaping vs. AWGN Theory
clear; clc; close all;
rng(42); % Fixed seed

%% Parameters
M = 4;                  % QPSK
k = log2(M);            % Bits per symbol (2)
rolloff = 0.35;         % RRC roll-off
span = 10;              % Filter span in symbols
sps = 4;                % Samples per symbol (Nyquist > 1.35, 4 is fast & clean)

ebno_vec = 0:1:10;      % Eb/N0 sweep (dB)
min_errors = 100;       % Step 2 passing criterion: >= 100 bit errors/point
max_bits = 5e7;         % Safety cap
chunk_bits = 1e5;       % Bits per iteration (must be multiple of k)

%% System Objects
txFilter = comm.RaisedCosineTransmitFilter( ...
    'RolloffFactor', rolloff, ...
    'FilterSpanInSymbols', span, ...
    'OutputSamplesPerSymbol', sps);

rxFilter = comm.RaisedCosineReceiveFilter( ...
    'RolloffFactor', rolloff, ...
    'FilterSpanInSymbols', span, ...
    'InputSamplesPerSymbol', sps, ...
    'DecimationFactor', sps);

%% Run Simulation
sim_ber = zeros(size(ebno_vec));
num_errors = zeros(size(ebno_vec));
num_bits = zeros(size(ebno_vec));

for idx = 1:length(ebno_vec)
    ebno_dB = ebno_vec(idx);
    snr_sample_dB = ebno_dB + 10*log10(k) - 10*log10(sps);

    % Reset filters and error counter for each Eb/N0 point
    reset(txFilter);
    reset(rxFilter);
    errCalc = comm.ErrorRate('ReceiveDelay', span * k);
    awgnChan = comm.AWGNChannel( ...
        'NoiseMethod', 'Signal to noise ratio (SNR)', ...
        'SNR', snr_sample_dB, ...
        'SignalPower', 1/sps);

    errStats = [0; 0; 0];
    while (errStats(2) < min_errors) && (errStats(3) < max_bits)
        txBits = randi([0 1], chunk_bits, 1);
        txSym  = pskmod(txBits, M, pi/4, 'InputType', 'bit');
        txSig  = txFilter(txSym);
        rxSig  = awgnChan(txSig);
        rxSym  = rxFilter(rxSig);
        rxBits = pskdemod(rxSym, M, pi/4, 'OutputType', 'bit');
        errStats = errCalc(txBits, rxBits);
    end

    sim_ber(idx)    = errStats(1);
    num_errors(idx) = errStats(2);
    num_bits(idx)   = errStats(3);
    fprintf('Eb/N0 = %2d dB | BER = %.3e | Errors = %4d | Bits = %d\n', ...
        ebno_dB, sim_ber(idx), num_errors(idx), num_bits(idx));
end

%% Theory Curve & 0.5 dB Passing Check
theory_ber = berawgn(ebno_vec, 'psk', M, 'nondiff');

ebno_fine = 0:0.01:12;
theory_fine = berawgn(ebno_fine, 'psk', M, 'nondiff');
implied_ebno = interp1(log10(theory_fine), ebno_fine, log10(sim_ber));
db_offset = abs(implied_ebno - ebno_vec);

T = table(ebno_vec(:), sim_ber(:), theory_ber(:), num_errors(:), db_offset(:), ...
    'VariableNames', {'EbN0_dB', 'Sim_BER', 'Theory_BER', 'Bit_Errors', 'Offset_dB'});
disp(T);

if all(num_errors >= min_errors) && all(db_offset <= 0.5)
    fprintf('PASS: All points have >= %d errors and are within 0.5 dB of theory (max offset: %.3f dB).\n', ...
        min_errors, max(db_offset));
else
    fprintf('CHECK: Max offset = %.3f dB, Min errors = %d.\n', max(db_offset), min(num_errors));
end

%% Plot & Save Evidence
fig = figure('Color', 'w');
semilogy(ebno_vec, theory_ber, 'k-', 'LineWidth', 1.8); hold on;
semilogy(ebno_vec, sim_ber, 'bo--', 'LineWidth', 1.4, 'MarkerFaceColor', 'b');
grid on;
xlabel('E_b/N_0 (dB)');
ylabel('Bit Error Rate (BER)');
title('Step 2: Baseband QPSK (RRC \alpha = 0.35) vs. AWGN Theory');
legend('QPSK Theory', 'Simulated (RRC + AWGN)', 'Location', 'southwest');
ylim([1e-6 1]);

saveas(fig, fullfile('..', 'results', 'step2_baseband_ber.png'));
save(fullfile('..', 'data', 'step2_ber_table.mat'), 'T');