function n23_spikes(g, shard, nsh, only)
%N23_SPIKES  Why spikes of the measured wind end a flight, and a check of the sensor signal that also stops longer spikes.
%
%   n23_spikes(1, 1, 6)        % the flights lost in n10_sensor and n22_median (n23_lost.txt), without the limit of the moment command,
%                              % and without the upper limits of the motors instead
%   n23_spikes(2, 1, 2)        % hover, constant wind, no noise: one or two errors of 10 m/s in the measured wind, limit on and off
%   n23_spikes(3, 1, 20)       % spikes of 1 to 5 samples and 3 to 20 m/s with a varying link: no filter, median of three, outlier check;
%                              % outlier check with the nominal sensor, and with single spikes of 10 m/s and a varying link
%   n23_spikes(4, 1, 1)        % segments of n22_extra.txt with the outlier check
%   n23_spikes(5, 1, 1)        % controls: limit written into the block at its value (as n10_sensor), and removed, nominal sensor
%   n23_spikes(6, 1, 1)        % hover, constant wind, no noise: moment command multiplied by N <= 1
%   n23_spikes(7, 1, 8)        % 'var long' with the outlier check: threshold 2 and 4 m/s, window 11 and 31 samples (PAW only)
%   n23_spikes(8, 1, 2)        % group 6 again, wind feed-forward on from the start instead of from 30 s, finer steps of N
%   n23_spikes(9, 1, 20)       % payloads of 0.25 and 0.65 kg: nominal sensor and spikes of 1 to 5 samples with a varying link, without and with the check
%   n23_spikes(1, 1, 6, 2)     % the first 2 flights only (test)
%
%  The limit |tau| <= 0.5 N.m of the moment command is a constant of the block Motor_Allocation; it is changed in memory only.
%  Outlier check ('med' 3): a sample that lies more than 3 m/s from the median of the last 21 samples (1 s) is replaced by that median;
%  every other sample passes unchanged. At the sensor, before the link. 'med' 0, 1: as in n22_median. 4, 5: threshold 2, 4 m/s; 6, 7: window 11, 31.
%  Printed: mean error over 140 to 200 s [m], largest |roll| or |pitch| after 20 s [deg], first time it exceeds 45 deg.
%  Writes results/n23/n23_g<g>_<shard>.mat after every flight and resumes from it.
here = fullfile(repo_root(), 'rerun');
c40 = lines_of(fullfile(here, 's40.txt'));  h43 = lines_of(fullfile(here, 's40hover.txt'));
assert(numel(c40) == 40 && numel(h43) == 43, 'n23: segment lists.');
J = struct('file', {}, 'cond', {}, 'col', {}, 'sens', {}, 'med', {}, 'lim', {}, 'gain', {}, 'motors', {}, 'stop', {}, 'mp', {});  MP = 0.5;
    function add(file, cond, col, sens, med, lim, gain, motors, stop)
        J(end + 1) = struct('file', file, 'cond', cond, 'col', col, 'sens', sens, 'med', med, 'lim', lim, 'gain', gain, 'motors', motors, 'stop', stop, 'mp', MP);
    end
P = {'PA', 'PAW'};  BIG = 1000;
switch g
    case 1
        a = lines_of(fullfile(here, 'n23_lost.txt'));
        assert(numel(a) == 76, 'n23: list of lost flights.');
        for i = shard:nsh:76
            q = strsplit(a{i}, '|');
            add(q{:}, 0, BIG, 1, [], 200);
            add(q{:}, 0, 0.5, 1, 10 * 30.67, 200);
        end
    case 2
        s = [0.05 0.10 0.15 0.20 0.30 0.50];  p = [0.10:0.05:0.60, 0.70 0.80 0.90 1.10 1.35 1.80];
        T = [s(:), zeros(numel(s), 1); 0.05 * ones(numel(p), 1), p(:)];
        for i = shard:nsh:size(T, 1)
            for l = [0.5 BIG], add('constant 4', 'Hover', 'PAW', sprintf('error %.2f %.2f', T(i, :)), 0, l, 1, [], 75); end
        end
    case 3
        a = unique([c40; h43]);
        S = {'var long', 0; 'var long', 1; 'var long', 3; 'nominal', 3; 'var spike 10', 3};
        for i = shard:nsh:numel(a)
            for d = {'Test 4', 'Hover'}
                if strcmp(d{1}, 'Test 4') && ~any(strcmp(c40, a{i})) || strcmp(d{1}, 'Hover') && ~any(strcmp(h43, a{i})), continue; end
                for k = 1:size(S, 1), for p = P, add(a{i}, d{1}, p{1}, S{k, :}, 0.5, 1, [], 200); end, end
            end
        end
    case 7
        a = unique([c40; h43]);
        for i = shard:nsh:numel(a)
            for d = {'Test 4', 'Hover'}
                if strcmp(d{1}, 'Test 4') && ~any(strcmp(c40, a{i})) || strcmp(d{1}, 'Hover') && ~any(strcmp(h43, a{i})), continue; end
                for k = 4:7, add(a{i}, d{1}, 'PAW', 'var long', k, 0.5, 1, [], 200); end
            end
        end
    case 9
        a = unique([c40; h43]);
        S = {'nominal', 0; 'nominal', 3; 'var long', 0; 'var long', 3};
        for i = shard:nsh:numel(a)
            for d = {'Test 4', 'Hover'}
                if strcmp(d{1}, 'Test 4') && ~any(strcmp(c40, a{i})) || strcmp(d{1}, 'Hover') && ~any(strcmp(h43, a{i})), continue; end
                for w = [0.25 0.65], MP = w; for k = 1:4, add(a{i}, d{1}, 'PAW', S{k, :}, 0.5, 1, [], 200); end, end
            end
        end
    case 4
        a = lines_of(fullfile(here, 'n22_extra.txt'));
        for i = 1:numel(a), for d = {'Test 4', 'Hover'}, for p = P, add(a{i}, d{1}, p{1}, 'nominal', 3, 0.5, 1, [], 200); end, end, end
    case 5
        q = {'i0000', 'i0251', 'i0453', 'i0705', 'i0900'};
        a = c40(startsWith(c40, 'wind_real') & cellfun(@(f) any(cellfun(@(p) contains(f, p), q)), c40));
        assert(numel(a) == 5, 'n23: control segments.');
        for i = 1:5, for l = [0.5 BIG], for d = {'Test 4', 'Hover'}, add(a{i}, d{1}, 'PAW', 'nominal', 0, l, 1, [], 200); end, end, end
    case 6
        for p = P, for n = [1 0.9 0.85 0.75 0.7 0.6], add('constant 4', 'Hover', p{1}, 'none', 0, 0.5, n, [], 90); end, end
    case 8
        for p = P, for n = [1 0.9 0.87 0.85 0.84 0.83 0.82 0.81 0.8 0.78 0.75], add('constant 4', 'Hover', p{1}, 'from 0', 0, 0.5, n, [], 150); end, end
end
if any(g == [4:6 8]), J = J(shard:nsh:end); end
if nargin > 3, J = J(1:min(only, numel(J))); end
out = fullfile(repo_root(), 'results', 'n23');
if ~exist(out, 'dir'), mkdir(out); end
fn = fullfile(out, sprintf('n23_g%d_%02d.mat', g, shard));
n = numel(J);
V = nan(n, 1);  A = nan(n, 1);  T45 = nan(n, 1);  F = repmat({''}, n, 1);  C = cell(n, 1);  done = false(n, 1);
if exist(fn, 'file') == 2, Z = load(fn); V = Z.V; A = Z.A; T45 = Z.T45; F = Z.F; C = Z.C; done = Z.done; end
for k = 1:n
    if done(k), continue; end
    tc = tic;  c = J(k);
    [V(k), F{k}, A(k), T45(k), e, C{k}] = fly(c);
    if ~any(g == [2 6 8]), C{k} = []; end
    done(k) = true;
    save(fn, 'J', 'V', 'A', 'T45', 'F', 'C', 'done', 'g', 'shard', 'nsh');
    m = 'on';  if ~isempty(c.motors), m = 'off'; end
    if g == 9, fprintf('payload %.2f kg | ', c.mp); end
    fprintf('N23 | %d | %s | %-6s | %-3s | %s | med %d | limit %g | gain %.2f | motor limits %s | %.6f | tilt %.2f | t45 %.3f | end %.3f | %s | (%.0f s)\n', g, ...
        strrep(strrep(c.file, 'wind_', ''), '.mat', ''), c.cond, c.col, c.sens, c.med, c.lim, c.gain, m, V(k), A(k), T45(k), e, F{k}, toc(tc));
end
end

function [v, flag, tilt, t45, last, C] = fly(c)
set_alloc(c.lim, c.gain);
still = startsWith(c.file, 'constant');
if still, f = constant_wind(sscanf(c.file, 'constant %f'), c.sens, c.stop); else, f = sensor(c.file, c.sens, c.med); end
x = {};
if strcmp(c.col, 'PAW'), x = {'P2PredScale', [1 1 1 1.5]}; end
if ~isempty(c.motors), x = [x, {'P2ThrustMax', c.motors}]; end
if still, x = [x, {'P2SensorNoise', false, 'TStat', c.stop - 5}]; end
if strcmp(c.cond, 'Hover')
    evalc('evalin(''base'', ''init_MOBADC_params'')');
    C = op_set('Hover');
    im = {'DoWAxis', im_oracle_axis(C.traj_type, C.traj_par, C.w_traj, 1.0)};  tau = 0;
else
    im = {'DoHarm', [0 1]};  tau = 0.29;  if c.mp == 0.25, tau = 0.487; elseif c.mp == 0.65, tau = 0.24; end
end
[R, M] = pa_configs(f, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, 'PayloadWind', 0.5, ...
    'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'Only', {'g_psens'}, 'Cond', c.cond, 'L', 1.0, 'MP', c.mp, ...
    im{:}, 'TauPred', tau, 'TauPrev', 0, 'Stop', c.stop, 'KeepLog', {'eta_log'}, x{:});
try, Simulink.sdi.clear; catch, end
m = M.g_psens;  v = NaN;  flag = '';  tilt = NaN;  t45 = NaN;  last = NaN;  C = [];
if isfield(m, 'crashed') && m.crashed
    flag = ['crash ' m.crash_msg(1:min(end, 150))];
    q = regexp(m.crash_msg, 'time (\d+\.?\d*)', 'tokens', 'once');
    if ~isempty(q), last = str2double(q{1}); end
    return
elseif isfield(m, 'diverged') && m.diverged,    flag = 'diverged';
elseif isfield(m, 'p2') && m.p2.phys_div,       flag = 'phys_div';
elseif isfield(m, 'p2') && m.p2.num_flag,       flag = 'num_flag';
else, v = m.mean;
end
q = R.g_psens.log.eta_log;
assert(q.ok, 'n23: log missing (%s).', q.why);
a = max(abs(rad2deg(q.v(:, 1:2))), [], 2);
k = q.t(:) > 20;
tilt = max(a(k));  last = q.t(end);
t45 = min([q.t(k(:) & a(:) > 45); NaN]);
[tu, i] = unique(q.t, 'last');
C = single(interp1(tu, rad2deg(q.v(i, 1:2)), (0:0.01:c.stop - 0.01)', 'previous', 'extrap'));
end

function set_alloc(lim, gain)
%SET_ALLOC  The two constants of the moment command in the block Motor_Allocation, in memory only.
mdl = 'baseline1';
if ~bdIsLoaded(mdl), load_system(mdl); end
h = find(sfroot, '-isa', 'Stateflow.EMChart');
h = h(arrayfun(@(b) startsWith(b.Path, [mdl '/']) && contains(b.Script, 'TAU_MAX = '), h));
assert(~isempty(h), 'n23: block of the moment limit not found.');
for i = 1:numel(h)
    s = regexprep(h(i).Script, 'TAU_MAX = [0-9.]+;', sprintf('TAU_MAX = %g;', lim));
    s = regexprep(s, 'min\(max\((?:[0-9.]+\*)?tau_cmd', sprintf('min(max(%g*tau_cmd', gain));
    assert(contains(s, sprintf('TAU_MAX = %g;', lim)) && contains(s, sprintf('max(%g*tau_cmd', gain)), 'n23: constants not written.');
    if ~strcmp(s, h(i).Script), h(i).Script = s; end
end
end

function f = constant_wind(U, kind, stop)
%CONSTANT_WIND  Constant wind (U, 0, 0) m/s on the bodies; the measured wind with one error (length [s]) at 60 s or two (spacing [s]).
%  The feed-forward of the measured wind starts at 30 s (t_valid_from), with kind 'from 0' at 0.05 s.
S = struct();
S.fs = 20;  S.plant_fs = 20;  S.t = (0:0.05:stop + 1)';  S.t_plant = S.t;
w = zeros(numel(S.t), 3);  w(:, 1) = U;  m = w;
if startsWith(kind, 'error')
    q = sscanf(kind, 'error %f %f');
    n = round(q(1) / 0.05);  k = 1201 + (0:n - 1);
    m(k, 1) = m(k, 1) + 10;
    if q(2) > 0, k = k + round(q(2) / 0.05);  m(k, 1) = m(k, 1) + 10; end
end
S.w_true = w;  S.w_meas = m;  S.w_plant = w;
S.sensor_noise = 0;  S.sensor_bias = 0;  S.source = 'synthetic';  S.wind_type = 0;  S.index = 0;  S.seed = 0;
S.mean_dir_deg = 0;  S.rotated = 0;  S.duration_s = stop + 1;
S.tau_ms = 150;  S.window_s = 30;  S.t_valid_from = 30;  S.skill_check = 0;           % the wind prediction is not used
if strcmp(kind, 'from 0'), S.t_valid_from = 0.05; end
S.t_pred = S.t(S.t >= S.t_valid_from - 1e-9);  S.w_hat = zeros(numel(S.t_pred), 3);  S.w_hat(:, 1) = U;
f = fullfile(tempdir, 'n23wind_i0001.mat');
save(f, '-struct', 'S');
end

function f = sensor(file, kind, med)
%SENSOR  The segment with another measured wind (w_meas); link and spikes drawn as in n10_sensor. 'long': at the times and in the
%  directions of those spikes, 1 to 5 samples long and 3 to 20 m/s, uniform.
S = load(file);
if isfield(S, 'w_meas'), w = double(S.w_meas); else, w = double(S.w_true); end
n = size(w, 1);  i = (1:n)';
tok = regexp(file, 'i(\d+)', 'tokens', 'once');
sv = rng;
rng(9000000 + str2double(tok{1}), 'twister');  U = rand(n, 3);
rng(9100000 + str2double(tok{1}), 'twister');  Q = rand(n, 2);
rng(sv);
q = strsplit(kind, ' ');
k = U(:, 2) < 1 / 400;
d = [cos(2*pi*U(:, 3)), sin(2*pi*U(:, 3))];
if any(strcmp(q, 'spike')), w(k, 1:2) = w(k, 1:2) + str2double(q{end}) * d(k, :); end
if any(strcmp(q, 'long'))
    a = zeros(n, 2);
    for j = find(k)'
        e = min(n, j + floor(5 * Q(j, 1)));
        a(j:e, :) = repmat((3 + 17 * Q(j, 2)) * d(j, :), e - j + 1, 1);
    end
    w(:, 1:2) = w(:, 1:2) + a;
end
if med == 1, w = median3(w); elseif med >= 3, q3 = [21 3; 21 2; 21 4; 11 3; 31 3];  w = check(w, q3(med - 2, 1), q3(med - 2, 2)); end
if any(strcmp(q, 'var')), w = w(max(1, i - floor(3 * U(:, 1))), :); end      % the link
if strcmp(kind, 'nominal') && ~med, f = file; return; end
S.w_meas = w;
[~, nm, e] = fileparts(file);
d = fullfile(tempdir, 'n23');
if ~exist(d, 'dir'), mkdir(d); end
f = fullfile(d, [nm e]);
save(f, '-struct', 'S');
end

function w = median3(p)
i = (1:size(p, 1))';  w = p;
for c = 1:size(p, 2), w(:, c) = median([p(:, c), p(max(1, i - 1), c), p(max(1, i - 2), c)], 2); end
end

function w = check(p, n, h)
m = movmedian([repmat(p(1, :), n - 1, 1); p], [n - 1, 0], 1);
m = m(n:end, :);
b = sqrt(sum((p(:, 1:2) - m(:, 1:2)).^2, 2)) > h;
w = p;  w(b, :) = m(b, :);
end

function c = lines_of(f)
c = strsplit(strtrim(strrep(fileread(f), sprintf('\r'), '')), sprintf('\n'))';
end
