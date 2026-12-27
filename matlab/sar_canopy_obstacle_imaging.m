
%% Phase 4 Add-on (V2): SAR Canopy and Obstacle Imaging
% Shared RF operating profile and dechirped SAR beat-signal model.
%
% Features:
% 1. Open-scene vs canopy/obstacle scene comparison.
% 2. Shared 1 ms L-band chirp and 500 Hz PRF.
% 3. Real PLL slow-time jitter and commanded-ramp phase-error input.
% 4. Target-specific delayed phase-error coupling.
% 5. Assumed foliage attenuation and obstacle shadow.
% 6. Distributed clutter simulation.
% 7. Target detection and image-margin measurements.
%
% IMPORTANT:
% Canopy loss, clutter, wall reflectivity and obstacle shadow are
% assumed simulation inputs, not measured EM propagation results.

clear;
clc;
close all;
rng(7);

%% 0. Locate Project Directories

[~,cur_dir] = fileparts(pwd);

base_dir = pwd;

if strcmp(cur_dir,'matlab')
    base_dir = fileparts(pwd);
end

data_dir = fullfile(base_dir,'data');
res_dir  = fullfile(base_dir,'results');

if ~exist(res_dir,'dir')
    mkdir(res_dir);
end

%% 1. Load Shared Operating Profile and Data Contracts

profile_path = fullfile(data_dir,'rf_operating_profile.json');
json_path = fullfile(data_dir,'rf_system_summary.json');

assert(isfile(profile_path), ...
    'Missing rf_operating_profile.json.');

assert(isfile(json_path), ...
    'Missing rf_system_summary.json.');

profile = jsondecode(fileread(profile_path));
summary = jsondecode(fileread(json_path));

need_files = { ...
    'pulse_phase_jitter.csv', ...
    'chirp_phase_error.csv', ...
    'canopy_loss.csv'};

for k = 1:numel(need_files)

    assert(isfile(fullfile(data_dir,need_files{k})), ...
        'Missing data/%s. Run required earlier scripts first.', ...
        need_files{k});

end

pulse_tbl = readtable(fullfile(data_dir,'pulse_phase_jitter.csv'));
chirp_tbl = readtable(fullfile(data_dir,'chirp_phase_error.csv'));

T_can = readtable( ...
    fullfile(data_dir,'canopy_loss.csv'), ...
    'TextType','string');

assert(all(ismember( ...
    {'phase_err_rad','slow_time_s'}, ...
    pulse_tbl.Properties.VariableNames)), ...
    'Pulse jitter CSV has an incomplete schema.');

assert(all(ismember( ...
    {'time_s','phase_err_rad','freq_err_Hz'}, ...
    chirp_tbl.Properties.VariableNames)), ...
    'Chirp phase-error CSV has an incomplete schema.');

assert(all(ismember( ...
    {'band','path_m','two_way_dB'}, ...
    T_can.Properties.VariableNames)), ...
    'Canopy CSV has an incomplete schema.');

%% 2. Validate Slow-Time and Chirp Timing

PRF_Hz = profile.sar.prf_Hz;
v_plat = profile.sar.platform_speed_mps;
L_ap_m = profile.sar.aperture_length_m;

N_az = height(pulse_tbl);

N_expected = round( ...
    PRF_Hz * L_ap_m / v_plat);

assert(N_az == N_expected, ...
    'Pulse count does not match configured aperture, PRF and velocity.');

slow_time = pulse_tbl.slow_time_s(:);

assert(all(diff(slow_time)>0), ...
    'Pulse timestamps must be strictly increasing.');

assert(abs(median(diff(slow_time))-1/PRF_Hz)<1e-8, ...
    'Pulse jitter timing does not match configured PRF.');

phi_slow = pulse_tbl.phase_err_rad(:);
phi_slow = phi_slow - mean(phi_slow);

t_err = chirp_tbl.time_s(:);
phi_err = chirp_tbl.phase_err_rad(:);

assert(all(isfinite(phi_err)) && all(diff(t_err)>0), ...
    'Invalid chirp phase-error data.');

fprintf('\n=== SAR Canopy and Obstacle Imaging ===\n');

fprintf('Loaded pulse jitter: %d pulses @ %.1f Hz\n', ...
    N_az,PRF_Hz);

fprintf('Slow-time phase jitter RMS: %.4f deg\n', ...
    rad2deg(rms(phi_slow)));

%% 3. Shared L-Band SAR Waveform

c = 299792458;

fc = profile.sar.center_frequency_Hz;
B = profile.sar.bandwidth_Hz;
T_p = profile.sar.chirp_duration_s;

Kr = B/T_p;

fs_beat = profile.sar.beat_sample_rate_Hz;

N_rg = round(fs_beat*T_p);

assert(N_rg >= 32, ...
    'Insufficient range samples.');

Nfft_rg = 2^nextpow2(2*N_rg);

R_ref = profile.sar.range_reference_m;

t_fast = (0:N_rg-1)/fs_beat;

f_axis = (-Nfft_rg/2:Nfft_rg/2-1) * ...
    (fs_beat/Nfft_rg);

r_axis = R_ref + f_axis*c/(2*Kr);

x_plat = ((0:N_az-1)'-(N_az-1)/2) * ...
    (v_plat/PRF_Hz);

tau_ref = 2*R_ref/c;

phi_ref = interp1( ...
    t_err,phi_err,t_fast,'linear','extrap');

fprintf('SAR centre frequency: %.3f GHz\n',fc/1e9);
fprintf('Bandwidth: %.1f MHz\n',B/1e6);
fprintf('Chirp duration: %.3f ms\n',T_p*1e3);
fprintf('Beat sampling rate: %.1f kHz\n',fs_beat/1e3);

%% 4. Define Targets

% Format:
% [Slant range (m), Azimuth (m), Voltage amplitude]

tg = [ ...
    485, -12, 0.65;
    500,   0, 1.00;
    515,  12, 0.75;
    475,   0, 0.80];

tg_names = {'T1','T2','T3','T4'};

N_targets = size(tg,1);

%% 5. Canopy, Clutter, Wall and Shadow Parameters

% Canopy region:
% [Range minimum, Range maximum, Azimuth minimum, Azimuth maximum]

canopy_box = [506 530 2 22];

canopy_band = "L";
canopy_path_m = 27;
canopy_tgt = 3;

n_clutter = 300;
clutter_amp = 0.03;

% Obstacle wall
wall_r = 470;
wall_az = [-5 5];
wall_amp = 1.2;

% Assumed shadow region
shadow_box = [470.5 478 wall_az(1) wall_az(2)];

shadow_dB = 40;

% Detection threshold
det_dB = 10;

%% 6. Calculate Canopy Attenuation

sel = T_can.band == canopy_band;

assert(nnz(sel)>=2, ...
    'Insufficient L-band canopy-loss samples.');

canopy_loss_dB = interp1( ...
    T_can.path_m(sel), ...
    T_can.two_way_dB(sel), ...
    canopy_path_m, ...
    'linear','extrap');

% Convert two-way power attenuation to voltage amplitude.

canopy_amp = 10^(-canopy_loss_dB/20);

fprintf('\nCanopy parameters:\n');

fprintf('Band: %s\n',canopy_band);
fprintf('Path length: %.1f m\n',canopy_path_m);
fprintf('Two-way attenuation: %.2f dB\n',canopy_loss_dB);
fprintf('Voltage attenuation factor: %.5f\n',canopy_amp);

%% 7. Construct Open Scene and Canopy/Obstacle Scene

% Open scene: all original targets without foliage or obstacles.

scA = [tg,zeros(N_targets,1)];

% Environment scene initially copies the open-scene targets.

scB = scA;

% Apply foliage attenuation to T3.

scB(canopy_tgt,3) = ...
    scB(canopy_tgt,3)*canopy_amp;

% Apply assumed obstacle shadow to T4.

shadow_amp = 10^(-shadow_dB/20);

scB(4,3) = scB(4,3)*shadow_amp;

% Distributed wall scatterers.

wall_x = linspace( ...
    wall_az(1),wall_az(2),11).';

wall = [ ...
    wall_r*ones(11,1), ...
    wall_x, ...
    wall_amp*ones(11,1), ...
    zeros(11,1)];

% Random canopy clutter.

cl_r = canopy_box(1) + ...
    diff(canopy_box(1:2))*rand(n_clutter,1);

cl_x = canopy_box(3) + ...
    diff(canopy_box(3:4))*rand(n_clutter,1);

clut = [ ...
    cl_r, ...
    cl_x, ...
    clutter_amp*abs(randn(n_clutter,1)), ...
    2*pi*rand(n_clutter,1)];

% Add wall and clutter only to the environment scene.

scB = [scB;wall;clut];

fprintf('\nScene construction:\n');
fprintf('Open-scene targets: %d\n',size(scA,1));
fprintf('Environment scatterers: %d\n',size(scB,1));
fprintf('Additional wall scatterers: %d\n',size(wall,1));
fprintf('Additional clutter scatterers: %d\n',n_clutter);

%% 8. Dechirped Echo Simulation

noise_sig = 0.018;

noise = (noise_sig/sqrt(2)) * ...
    (randn(N_az,N_rg)+1j*randn(N_az,N_rg));

rawA = sim_dechirped_echoes( ...
    scA,x_plat,t_fast,phi_ref,t_err,phi_err, ...
    phi_slow,Kr,fc,c,tau_ref,noise);

rawB = sim_dechirped_echoes( ...
    scB,x_plat,t_fast,phi_ref,t_err,phi_err, ...
    phi_slow,Kr,fc,c,tau_ref,noise);

assert(isequal(size(rawA),[N_az N_rg]), ...
    'Open-scene echo dimensions are incorrect.');

assert(isequal(size(rawB),[N_az N_rg]), ...
    'Environment echo dimensions are incorrect.');

%% 9. Range Compression

w_rg = hamming(N_rg).';

rcA = fftshift(fft( ...
    rawA.*w_rg,Nfft_rg,2),2);

rcB = fftshift(fft( ...
    rawB.*w_rg,Nfft_rg,2),2);

%% 10. Azimuth Compression

imgA = az_compress( ...
    rcA,r_axis,x_plat,fc,c,Kr,R_ref);

imgB = az_compress( ...
    rcB,r_axis,x_plat,fc,c,Kr,R_ref);

assert(isequal(size(imgA),[N_az Nfft_rg]));
assert(isequal(size(imgB),[N_az Nfft_rg]));

%% 11. Generate Two-Dimensional Coordinate Grids

% IMPORTANT:
% Range and azimuth vectors must be converted into matching 2-D grids
% before creating target-selection masks.

[RR,XX] = meshgrid(r_axis,x_plat);

assert(isequal(size(RR),size(imgA)));
assert(isequal(size(XX),size(imgA)));

%% 12. Central Reference Target Selection

ctr_mask = ...
    (abs(XX)<=5) & ...
    (abs(RR-R_ref)<=5);

assert(any(ctr_mask,'all'), ...
    'Central target mask is empty.');

% Open-scene reference peak.

open_magnitude = abs(imgA);

pk_ref = max(open_magnitude(ctr_mask));

assert(isfinite(pk_ref) && pk_ref>0, ...
    'Invalid open-scene reference peak.');

fprintf('\nReference target peak: %.5f\n',pk_ref);

%% 13. Object Detection and Background Measurements

objs = {'T1','T2','T3','T4','Wall'};

orr = [485,500,515,475,wall_r];
oaz = [-12,0,12,0,0];

ohr = [2,2,2,2,2];
oha = [2.5,2.5,2.5,2.5,7];

no = numel(objs);

peakA = nan(no,1);
bgA = nan(no,1);

peakB = nan(no,1);
bgB = nan(no,1);

for k = 1:no

    [peakA(k),bgA(k)] = obj_stats( ...
        imgA,RR,XX, ...
        orr(k),oaz(k), ...
        ohr(k),oha(k),pk_ref);

    [peakB(k),bgB(k)] = obj_stats( ...
        imgB,RR,XX, ...
        orr(k),oaz(k), ...
        ohr(k),oha(k),pk_ref);

end

%% 14. Detection Margins

marginA = peakA-bgA;
marginB = peakB-bgB;

drop = peakA-peakB;

statA = cell(no,1);
statB = cell(no,1);

for k = 1:no

    statA{k} = classify( ...
        marginA(k),0,det_dB);

    statB{k} = classify( ...
        marginB(k),drop(k),det_dB);

end

% Wall is not an open-scene target.

statA{5} = 'absent';
drop(5) = NaN;

%% 15. Obstacle Wall Extent

win_r = abs(r_axis-wall_r)<=2;

assert(any(win_r), ...
    'Obstacle wall range window contains no samples.');

prof_wall = max(abs(imgB(:,win_r)),[],2);

wall_peak = max(prof_wall);

if wall_peak>0

    above = find(prof_wall>=0.5*wall_peak);

else

    above = [];

end

if isempty(above)

    wall_extent_m = NaN;

else

    wall_extent_m = ...
        x_plat(above(end))-x_plat(above(1));

end

%% 16. Console Results

fprintf('\n');
fprintf('==============================================\n');
fprintf(' CANOPY + OBSTACLE SAR IMAGING RESULTS\n');
fprintf('==============================================\n');

fprintf('Centre frequency: %.3f GHz\n',fc/1e9);
fprintf('Bandwidth: %.1f MHz\n',B/1e6);
fprintf('Chirp duration: %.3f ms\n',T_p*1e3);
fprintf('PRF: %.1f Hz\n',PRF_Hz);
fprintf('Pulse count: %d\n',N_az);
fprintf('Beat sampling rate: %.1f kHz\n',fs_beat/1e3);

fprintf('\nAssumed environment parameters:\n');

fprintf('Canopy loss: %.2f dB\n',canopy_loss_dB);
fprintf('Obstacle shadow: %.1f dB\n',shadow_dB);
fprintf('Clutter scatterers: %d\n',n_clutter);

fprintf('\nTarget comparison:\n');

fprintf('%-8s | %-10s | %-10s | %-10s | %s\n', ...
    'Object','A Margin','B Margin','Drop','Status');

fprintf('----------------------------------------------------------\n');

for k = 1:no

    fprintf('%-8s | %8.2f dB | %8.2f dB | %8.2f dB | %s\n', ...
        objs{k}, ...
        marginA(k), ...
        marginB(k), ...
        drop(k), ...
        statB{k});

end

fprintf('\nObstacle wall extent (-6 dB amplitude): %.2f m\n', ...
    wall_extent_m);

fprintf('Assumed wall span: %.2f m\n',diff(wall_az));

%% 17. Generate Open Scene vs Environment SAR Images

fig = figure( ...
    'Color','w', ...
    'Position',[40 40 1350 560]);

tl = tiledlayout(fig,1,2, ...
    'TileSpacing','compact', ...
    'Padding','compact');

imgs = {imgA,imgB};

ttl = { ...
    'A. Open Scene (No Canopy or Obstacle)', ...
    'B. Canopy and Obstacle Environment (Assumed Models)'};

common_reference = max(abs(imgA(:)));

assert(common_reference>0, ...
    'Cannot normalize images against a zero reference.');

for p = 1:2

    ax = nexttile(tl);
    hold(ax,'on');

    img_dB = 20*log10( ...
        abs(imgs{p})/common_reference+1e-6);

    imagesc(ax,r_axis,x_plat,img_dB);

    set(ax, ...
        'YDir','normal', ...
        'CLim',[-60 0]);

    colormap(ax,'turbo');

    axis(ax,[455 535 -30 30]);

    grid(ax,'on');
    box(ax,'on');

    xlabel(ax,'Slant Range (m)');
    ylabel(ax,'Azimuth (m)');

    title(ax,ttl{p});

    % Target markers and labels.

    for k = 1:4

        plot(ax,orr(k),oaz(k),'wo', ...
            'MarkerSize',12, ...
            'LineWidth',1.2);

        if p==1

            lab = tg_names{k};

        else

            lab = sprintf('%s: %s', ...
                tg_names{k},statB{k});

        end

        text(ax,orr(k)+1.5,oaz(k)+2.5,lab, ...
            'Color','w', ...
            'FontWeight','bold', ...
            'FontSize',8);

    end

    % Show canopy, shadow and wall on environment image.

    if p==2

        rectangle(ax,'Position',[ ...
            canopy_box(1), ...
            canopy_box(3), ...
            diff(canopy_box(1:2)), ...
            diff(canopy_box(3:4))], ...
            'EdgeColor','w', ...
            'LineStyle','--', ...
            'LineWidth',1.4);

        text(ax,canopy_box(1),canopy_box(4)+1.5, ...
            'Canopy', ...
            'Color','w', ...
            'FontWeight','bold', ...
            'FontSize',8);

        rectangle(ax,'Position',[ ...
            shadow_box(1), ...
            shadow_box(3), ...
            diff(shadow_box(1:2)), ...
            diff(shadow_box(3:4))], ...
            'EdgeColor','m', ...
            'LineStyle','--', ...
            'LineWidth',1.4);

        plot(ax,[wall_r wall_r],wall_az,'w-', ...
            'LineWidth',2);

        text(ax,wall_r-2,wall_az(2)+3, ...
            'Obstacle + imposed shadow', ...
            'Color','w', ...
            'FontWeight','bold', ...
            'FontSize',8, ...
            'HorizontalAlignment','right');

    end

end

cb = colorbar;
cb.Layout.Tile = 'east';
cb.Label.String = ...
    'Amplitude relative to open-scene maximum (dB)';

title(tl, ...
    'L-band SAR: Open Scene vs Canopy + Obstacle (Simulated)', ...
    'FontWeight','bold');

%% 18. Save Figure

figure_path = fullfile(res_dir,'sar_canopy_obstacle.png');

exportgraphics(fig,figure_path,'Resolution',180);

fprintf('\nSaved figure: results/sar_canopy_obstacle.png\n');

%% 19. Export Detailed Detection Table

T_out = table( ...
    string(objs(:)), ...
    orr(:), ...
    oaz(:), ...
    peakA, ...
    marginA, ...
    string(statA), ...
    peakB, ...
    marginB, ...
    drop, ...
    string(statB), ...
    'VariableNames',{ ...
        'object', ...
        'range_m', ...
        'azimuth_m', ...
        'A_peak_dB', ...
        'A_margin_dB', ...
        'A_status', ...
        'B_peak_dB', ...
        'B_margin_dB', ...
        'drop_vs_A_dB', ...
        'B_status'});

csv_path = fullfile(data_dir,'canopy_obstacle_detection.csv');

writetable(T_out,csv_path);

fprintf('Saved detection table: data/canopy_obstacle_detection.csv\n');

%% 20. Update Summary JSON

summary = jsondecode(fileread(json_path));

summary.canopy_obstacle = struct( ...
    'canopy_loss_dB_assumed',round(canopy_loss_dB,2), ...
    'shadow_dB_assumed',shadow_dB, ...
    'T3_drop_dB',round(drop(3),2), ...
    'T3_margin_B_dB',round(marginB(3),2), ...
    'T4_drop_dB',round(drop(4),2), ...
    'wall_margin_B_dB',round(marginB(5),2), ...
    'wall_extent_m',round(wall_extent_m,2), ...
    'clutter_modelled',true, ...
    'chirp_duration_s',T_p, ...
    'prf_Hz',PRF_Hz, ...
    'pulse_count',N_az, ...
    'beat_sample_rate_Hz',fs_beat, ...
    'center_frequency_Hz',fc, ...
    'bandwidth_Hz',B, ...
    'phase_error_model','epsilon(t - tau_rel) - epsilon(t)', ...
    'wall_shadow_model', ...
    'Imposed amplitude attenuation in synthetic scene, not EM shadow prediction');

fid = fopen(json_path,'w');

assert(fid>0, ...
    'Cannot update rf_system_summary.json.');

fwrite(fid,jsonencode(summary,'PrettyPrint',true));

fclose(fid);

fprintf('Updated data/rf_system_summary.json (summary.canopy_obstacle).\n');

fprintf('\n=== SAR Canopy/Obstacle Simulation Completed ===\n');

%% =========================================================
% LOCAL FUNCTION 1: DECHIRPED ECHO GENERATION
% ==========================================================

function raw = sim_dechirped_echoes( ...
    sc,x_plat,t_fast,phi_ref,t_err,phi_err, ...
    phi_slow,Kr,fc,c,tau_ref,noise)

    N_az = numel(x_plat);
    N_fast = numel(t_fast);

    raw = complex(zeros(N_az,N_fast));

    t_row = t_fast(:).';

    for m = 1:N_az

        % Calculate target ranges for current pulse.

        R = sqrt( ...
            sc(:,1).^2 + ...
            (x_plat(m)-sc(:,2)).^2);

        tau = 2*R/c;

        tau_rel = tau-tau_ref;

        fbeat = Kr*tau_rel;

        % Target-specific delayed PLL phase.

        t_query = t_row-tau_rel;

        phi_echo = interp1( ...
            t_err,phi_err,t_query, ...
            'linear','extrap');

        dphi = phi_echo-phi_ref(:).';

        % Chirp and carrier phase.

        phi_const = ...
            pi*Kr*(tau.^2-tau_ref^2) ...
            -4*pi*fc*R/c ...
            +sc(:,4);

        % Construct all scatterer echoes for this pulse.

        phase = bsxfun(@plus, ...
            2*pi*(fbeat*t_row),phi_const);

        phase = phase+dphi+phi_slow(m);

        echo = bsxfun(@times, ...
            sc(:,3),exp(1j*phase));

        raw(m,:) = sum(echo,1);

    end

    raw = raw+noise;

end

%% =========================================================
% LOCAL FUNCTION 2: AZIMUTH COMPRESSION
% ==========================================================

function img = az_compress( ...
    rc,r_axis,x_plat,fc,c,Kr,R_ref)

    [N_az,N_rg] = size(rc);

    Nfft = 2^nextpow2(2*N_az-1);

    w = hamming(N_az);

    img = complex(zeros(N_az,N_rg));

    tau_ref = 2*R_ref/c;

    half = floor(N_az/2);

    for ir = 1:N_rg

        R = sqrt(r_axis(ir)^2+x_plat.^2);

        tau = 2*R/c;

        phi = ...
            -4*pi*fc*R/c ...
            +pi*Kr*(tau.^2-tau_ref^2);

        ref = exp(1j*phi).*w;

        cc = ifft( ...
            fft(rc(:,ir),Nfft).* ...
            conj(fft(ref,Nfft)));

        img(:,ir) = [ ...
            cc(end-half+1:end); ...
            cc(1:N_az-half)];

    end

end

%% =========================================================
% LOCAL FUNCTION 3: DETECTION CLASSIFICATION
% ==========================================================

function s = classify(margin_dB,drop_dB,det_dB)

    if ~isfinite(margin_dB)

        s = 'invalid';

    elseif margin_dB < det_dB

        s = 'below-threshold';

    elseif isfinite(drop_dB) && drop_dB>10

        s = 'weakened';

    else

        s = 'visible';

    end

end

%% =========================================================
% LOCAL FUNCTION 4: OBJECT AND BACKGROUND MEASUREMENTS
% ==========================================================

function [pk_dB,bg_dB] = obj_stats( ...
    img,RR,XX,r0,a0,hr,ha,ref)

    a = abs(img);

    assert(isequal(size(a),size(RR),size(XX)), ...
        'Image and coordinate grids have incompatible dimensions.');

    % Inner target region.

    inner = ...
        (abs(RR-r0)<=hr) & ...
        (abs(XX-a0)<=ha);

    % Local background ring.

    ring = ...
        (abs(RR-r0)<=12) & ...
        (abs(XX-a0)<=12) & ...
        ~((abs(RR-r0)<=5) & ...
          (abs(XX-a0)<=max(5,ha)));

    if ~any(inner,'all') || ~any(ring,'all')

        pk_dB = NaN;
        bg_dB = NaN;

        return;

    end

    target_peak = max(a(inner));

    background_median = median(a(ring));

    pk_dB = 20*log10( ...
        target_peak/max(ref,eps));

    bg_dB = 20*log10( ...
        background_median/max(ref,eps));

end
