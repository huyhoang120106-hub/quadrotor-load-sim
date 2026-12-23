function n10_sensor(shard, nsh, only)
%N10_SENSOR  Imperfect sensors: accelerometer bias of INDI-DE on the circle; latency and spikes of the wind sensor.
%
%   n10_sensor(3, 26)            % shard 3 of 26 of the 51 segments in s40.txt and s40hover.txt
%   n10_sensor(3, 26, 2)         % the first 2 cases of every segment only (test)
%   n10_sensor(99, 26)           % the 11 flights of the full run that did not finish, with the message of the solver
%
%  Circle on the segments of rerun/s40.txt, hover on those of rerun/s40hover.txt (one development segment per day).
%  Columns: PA = measured wind on the vehicle + payload prediction; PAW = PA with 1 + 0.5 on the wind feed-forward;
%  H3 = INDI-DE at 32 Hz with a horizontal accelerometer bias b of random direction per segment (p2_acc_bias_vec).
%  Wind sensor (PA, PAW): the nominal latency is 50 ms. 'lat 100', 'lat 200' constant; 'lat var' = 50, 100 or 150 ms, drawn
%  anew at every sample of the 20 Hz record; 'spike A' = single samples (50 ms) displaced by A m/s in a random horizontal
%  direction, each sample with probability 1/400 (one per 20 s on average), the same samples and directions for every A.
%  Writes results/n10/n10_<shard>.mat after every flight and resumes from it.
here = fullfile(repo_root(), 'rerun');
c40 = lines_of(fullfile(here, 's40.txt'));  h43 = lines_of(fullfile(here, 's40hover.txt'));
assert(numel(c40) == 40 && numel(h43) == 43, 'n10: segment lists.');
all_ = unique([c40; h43]);
mine = all_(shard:nsh:end);
S = {'nominal', 'lat 100', 'lat 200', 'lat var', 'spike 5', 'spike 10'};
J = cell(0, 4);                                          % file, condition, column, sensor case
for i = 1:numel(mine)
    K = cell(0, 4);
    if any(strcmp(c40, mine{i}))
        for s = S, K = [K; {mine{i}, 'Test 4', 'PA', s{1}; mine{i}, 'Test 4', 'PAW', s{1}}]; end %#ok<AGROW>
        for b = {'bias 0', 'bias 0.086', 'bias 0.17'}, K = [K; {mine{i}, 'Test 4', 'H3', b{1}}]; end %#ok<AGROW>
    end
    if any(strcmp(h43, mine{i}))
        for s = S, K = [K; {mine{i}, 'Hover', 'PA', s{1}; mine{i}, 'Hover', 'PAW', s{1}}]; end %#ok<AGROW>
    end
    if nargin > 2, K = K(1:min(only, size(K, 1)), :); end
    J = [J; K]; %#ok<AGROW>
end
if shard == 99
    a = 'wind_expl_t150_i0290.mat';  b = 'wind_real_t150_i0192.mat';
    J = {a, 'Test 4', 'PAW', 'nominal'; a, 'Test 4', 'PAW', 'lat 100'; a, 'Test 4', 'PAW', 'lat var'; a, 'Test 4', 'PAW', 'spike 5'
         a, 'Test 4', 'PAW', 'spike 10'; a, 'Test 4', 'PA', 'lat var'; a, 'Hover', 'PAW', 'lat var'; b, 'Test 4', 'PA', 'spike 10'
         b, 'Test 4', 'PAW', 'spike 10'; b, 'Hover', 'PA', 'spike 10'; b, 'Hover', 'PAW', 'spike 10'};
end
out = fullfile(repo_root(), 'results', 'n10');
if ~exist(out, 'dir'), mkdir(out); end
fn = fullfile(out, sprintf('n10_%02d.mat', shard));
n = size(J, 1);
V = nan(n, 1);  F = repmat({''}, n, 1);  T = nan(n, 1);  done = false(n, 1);
if exist(fn, 'file') == 2, Z = load(fn); V = Z.V; F = Z.F; T = Z.T; done = Z.done; end
for k = 1:n
    if done(k), continue; end
    tc = tic;
    [V(k), F{k}, T(k)] = fly(J{k, :});
    done(k) = true;
    save(fn, 'J', 'V', 'F', 'T', 'done', 'shard', 'nsh');
    fprintf('N10 | %s | %-6s | %-3s | %-10s | %.6f | clamp %.4f | %s (%.0f s)\n', J{k, 1}(6:end-4), J{k, 2}, J{k, 3}, ...
        J{k, 4}, V(k), T(k), F{k}, toc(tc));
end
end

function [v, flag, clamp] = fly(file, cond, col, sens)
q = strsplit(sens, ' ');
lat = 50;  f = file;  x = {};
switch q{1}
    case 'lat'
        if strcmp(q{2}, 'var'), f = dirty(file, 'var', 0); else, lat = str2double(q{2}); end
    case 'spike', f = dirty(file, 'spike', str2double(q{2}));
    case 'bias'
        x = {'P2Cmp', 1, 'P2H3Hz', 32};
        if str2double(q{2}) > 0, x = [x, {'P2AccBias', str2double(q{2}), 'P2AccBiasAxes', 'xy'}]; end
end
if strcmp(col, 'PAW'), x = {'P2PredScale', [1 1 1 1.5]}; end
if strcmp(cond, 'Hover')
    evalc('evalin(''base'', ''init_MOBADC_params'')');
    C = op_set('Hover');
    im = {'DoWAxis', im_oracle_axis(C.traj_type, C.traj_par, C.w_traj, 1.0)};  tau = 0;
else
    im = {'DoHarm', [0 1]};  tau = 0.29;
end
[~, M] = pa_configs(f, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', lat, 'PayloadModel', 1, 'PayloadWind', 0.5, ...
    'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'Only', {'g_psens'}, 'Cond', cond, 'L', 1.0, 'MP', 0.5, ...
    im{:}, 'TauPred', tau, 'TauPrev', 0, x{:});
try, Simulink.sdi.clear; catch, end
m = M.g_psens;  v = NaN;  flag = '';  clamp = NaN;
if isfield(m, 'crashed') && m.crashed
    fprintf('N10 stop | %s | %s | %s | %s | %s\n', file(6:end-4), cond, col, sens, m.crash_msg);
elseif isfield(m, 'p2') && m.p2.phys_div
    fprintf('N10 stop | %s | %s | %s | %s | physical limit: %s\n', file(6:end-4), cond, col, sens, jsonencode(m.p2));
end
if isfield(m, 'crashed') && m.crashed,          flag = 'crash';
elseif isfield(m, 'diverged') && m.diverged,    flag = 'diverged';
elseif isfield(m, 'p2') && m.p2.phys_div,       flag = 'phys_div';
elseif isfield(m, 'p2') && m.p2.num_flag,       flag = 'num_flag';
else, v = m.mean;
end
if isfield(m, 'p2') && isfield(m.p2, 'tilt_sat_frac_stat'), clamp = m.p2.tilt_sat_frac_stat; end
end

function f = dirty(file, kind, A)
%DIRTY  The segment with another measured wind (w_meas); the plant's wind and the file name are unchanged.
S = load(file);
if isfield(S, 'w_meas'), w = double(S.w_meas); else, w = double(S.w_true); end
n = size(w, 1);  i = (1:n)';
tok = regexp(file, 'i(\d+)', 'tokens', 'once');
sv = rng;  rng(9000000 + str2double(tok{1}), 'twister');
U = rand(n, 3);
rng(sv);
if strcmp(kind, 'var')
    w = w(max(1, i - floor(3 * U(:, 1))), :);            % 0, 1 or 2 samples older than nominal
else
    k = U(:, 2) < 1 / 400;
    w(k, 1:2) = w(k, 1:2) + A * [cos(2*pi*U(k, 3)), sin(2*pi*U(k, 3))];
end
S.w_meas = w;
[~, nm, e] = fileparts(file);
d = fullfile(tempdir, 'n10');
if ~exist(d, 'dir'), mkdir(d); end
f = fullfile(d, [nm e]);
save(f, '-struct', 'S');
end

function c = lines_of(f)
c = strsplit(strtrim(strrep(fileread(f), sprintf('\r'), '')), sprintf('\n'))';
end
