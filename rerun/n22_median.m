function n22_median(g, shard, nsh, only)
%N22_MEDIAN  A median of three samples on the wind sensor, and the course of the flights that N10 lost.
%
%   n22_median(1, 3, 12)       % filter: PA and PAW, circle (s40.txt) and hover (s40hover.txt), nominal sensor and spikes
%   n22_median(2, 1, 1)        % segments of n22_extra.txt, without and with the filter
%   n22_median(3, 1, 1)        % controls: circle, five segments, no filter, values known from n10_sensor
%   n22_median(4, 1, 2)        % the eleven flights of n10_sensor that did not finish, ended just before the stop, with logs
%   n22_median(5, 3, 16)       % a delay that varies and spikes of 10 m/s together: no filter, filter at the sensor, filter after the link
%   n22_median(1, 3, 12, 2)    % the first 2 flights only (test)
%
%  Calls and spikes as in n10_sensor. The filter is causal: sample k becomes the median of samples k-2, k-1, k, per component;
%  the sensor delay of 50 ms comes after it. The wind on the simulated bodies is unchanged. Column 'med': 0 no filter, 1 filter at
%  the sensor, before a varying delay, 2 filter after it, on the received signal.
%  Writes results/n22/n22_g<g>_<shard>.mat after every flight and resumes from it.
here = fullfile(repo_root(), 'rerun');
c40 = lines_of(fullfile(here, 's40.txt'));  h43 = lines_of(fullfile(here, 's40hover.txt'));
assert(numel(c40) == 40 && numel(h43) == 43, 'n22: segment lists.');
J = cell(0, 6);                                          % file, condition, column, sensor, filter, end [s]
P = {'PA', 'PAW'};
switch g
    case 1
        a = unique([c40; h43]);  a = a(shard:nsh:end);
        for i = 1:numel(a)
            for d = {'Test 4', 'Hover'}
                if strcmp(d{1}, 'Test 4') && ~any(strcmp(c40, a{i})) || strcmp(d{1}, 'Hover') && ~any(strcmp(h43, a{i})), continue; end
                for s = {'nominal', 'spike 5', 'spike 10'}
                    for p = P, J(end + 1, :) = {a{i}, d{1}, p{1}, s{1}, true, 200}; end %#ok<AGROW>
                end
            end
        end
    case 2
        a = lines_of(fullfile(here, 'n22_extra.txt'));
        for i = 1:numel(a)
            for d = {'Test 4', 'Hover'}
                for f = [false true]
                    for p = P, J(end + 1, :) = {a{i}, d{1}, p{1}, 'nominal', f, 200}; end %#ok<AGROW>
                end
            end
        end
        J = J(shard:nsh:end, :);
    case 3
        q = {'i0000', 'i0251', 'i0453', 'i0705', 'i0900'};
        a = c40(startsWith(c40, 'wind_real') & cellfun(@(f) any(cellfun(@(p) contains(f, p), q)), c40));
        assert(numel(a) == 5, 'n22: control segments.');
        for i = 1:5, for p = P, J(end + 1, :) = {a{i}, 'Test 4', p{1}, 'nominal', false, 200}; end, end %#ok<AGROW>
        J = J(shard:nsh:end, :);
    case 4
        a = 'wind_expl_t150_i0290.mat';  b = 'wind_real_t150_i0192.mat';
        J = {a, 'Test 4', 'PAW', 'nominal', false, 81.74;  a, 'Test 4', 'PAW', 'lat 100', false, 105.48
             a, 'Test 4', 'PAW', 'lat var', false, 71.61;  a, 'Test 4', 'PAW', 'spike 5', false, 129.56
             a, 'Test 4', 'PAW', 'spike 10', false, 119.71;  a, 'Test 4', 'PA', 'lat var', false, 75
             a, 'Hover', 'PAW', 'lat var', false, 79.70;  b, 'Test 4', 'PA', 'spike 10', false, 75.78
             b, 'Test 4', 'PAW', 'spike 10', false, 66.96;  b, 'Hover', 'PA', 'spike 10', false, 77.23
             b, 'Hover', 'PAW', 'spike 10', false, 82.63};
        J = J(shard:nsh:end, :);
    case 5
        a = unique([c40; h43]);
        if shard == 1, body_wind({'wind_expl_t150_i0290.mat', 'wind_expl_t150_i0326.mat'}); end
        a = a(shard:nsh:end);
        for i = 1:numel(a)
            for d = {'Test 4', 'Hover'}
                if strcmp(d{1}, 'Test 4') && ~any(strcmp(c40, a{i})) || strcmp(d{1}, 'Hover') && ~any(strcmp(h43, a{i})), continue; end
                for f = 0:2
                    for p = P, J(end + 1, :) = {a{i}, d{1}, p{1}, 'var spike 10', f, 200}; end %#ok<AGROW>
                end
            end
        end
end
if nargin > 3, J = J(1:min(only, size(J, 1)), :); end
out = fullfile(repo_root(), 'results', 'n22');
if ~exist(out, 'dir'), mkdir(out); end
fn = fullfile(out, sprintf('n22_g%d_%02d.mat', g, shard));
n = size(J, 1);
V = nan(n, 1);  F = repmat({''}, n, 1);  L = cell(n, 1);  done = false(n, 1);
if exist(fn, 'file') == 2, Z = load(fn); V = Z.V; F = Z.F; L = Z.L; done = Z.done; end
for k = 1:n
    if done(k), continue; end
    tc = tic;
    [V(k), F{k}, cl, L{k}] = fly(g == 4, J{k, :});
    done(k) = true;
    save(fn, 'J', 'V', 'F', 'L', 'done', 'g', 'shard', 'nsh');
    fprintf('N22 | %d | %s | %-6s | %-3s | %-8s | med %d | %.6f | clamp %.4f | %s | (%.0f s)\n', g, J{k, 1}(6:end-4), J{k, 2}, ...
        J{k, 3}, J{k, 4}, J{k, 5}, V(k), cl, F{k}, toc(tc));
end
end

function [v, flag, clamp, G] = fly(logs, file, cond, col, sens, med, stop)
[f, w] = sensor(file, sens, med);
lat = 50;  if strcmp(sens, 'lat 100'), lat = 100; end
x = {};
if strcmp(col, 'PAW'), x = {'P2PredScale', [1 1 1 1.5]}; end
if strcmp(cond, 'Hover')
    evalc('evalin(''base'', ''init_MOBADC_params'')');
    C = op_set('Hover');
    im = {'DoWAxis', im_oracle_axis(C.traj_type, C.traj_par, C.w_traj, 1.0)};  tau = 0;
else
    im = {'DoHarm', [0 1]};  tau = 0.29;
end
if logs, x = [x, {'TStat', 20, 'KeepLog', {'eta_log', 'eta_d_log', 'f_i_log', 'p2_f_log', 'dlfhat_log'}}]; end
[R, M] = pa_configs(f, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', lat, 'PayloadModel', 1, 'PayloadWind', 0.5, ...
    'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'Only', {'g_psens'}, 'Cond', cond, 'L', 1.0, 'MP', 0.5, ...
    im{:}, 'TauPred', tau, 'TauPrev', 0, 'Stop', stop, x{:});
try, Simulink.sdi.clear; catch, end
m = M.g_psens;  v = NaN;  flag = '';  clamp = NaN;  G = [];
if isfield(m, 'crashed') && m.crashed,          flag = ['crash ' m.crash_msg(1:min(end, 150))];
elseif isfield(m, 'diverged') && m.diverged,    flag = 'diverged';
elseif isfield(m, 'p2') && m.p2.phys_div,       flag = 'phys_div';
elseif isfield(m, 'p2') && m.p2.num_flag,       flag = 'num_flag';
else, v = m.mean;
end
if isfield(m, 'p2') && isfield(m.p2, 'tilt_sat_frac_stat'), clamp = m.p2.tilt_sat_frac_stat; end
if logs && ~(isfield(m, 'crashed') && m.crashed), G = course(R.g_psens, w, lat, stop, sprintf('%s %s %s %s', file(6:end-4), cond, col, sens)); end
end

function G = course(r, w, lat, stop, nm)
%COURSE  When the attitude is lost, the jump of the measured wind before it, and the motors in between.
t = (0:0.005:stop - 0.005)';
E = rad2deg(at(r.log.eta_log, t));  D = rad2deg(at(r.log.eta_d_log, t));
Q = at(r.log.f_i_log, t);  A = at(r.log.p2_f_log, t);  U = at(r.log.dlfhat_log, t);
fm = evalin('base', 'f_max');
a = max(abs(E(:, 1:2)), [], 2);  c = max(abs(D(:, 1:2)), [], 2);
lim = any(A <= 1e-6 | A >= fm - 1e-3, 2);
lic = any(Q <= 1e-6 | Q >= fm - 1e-6, 2);
first = @(d) min([t(t > 20 & a > d); Inf]);
t45 = first(45);
dw = sqrt(sum(diff(w.v(:, 1:2)).^2, 2));  k = find(dw > 4);
tj = w.t(k + 1) + lat / 1000;  dj = dw(k);               % time at which the jump reaches the controller
keep = tj > 20 & tj < stop;  tj = tj(keep);  dj = dj(keep);
i = find(tj <= t45, 1, 'last');
fprintf('N22 course | %s | t30 %.3f t45 %.3f t60 %.3f t90 %.3f | end %.2f | jumps after 20 s: %d', nm, first(30), t45, first(60), first(90), stop, numel(tj));
if ~isempty(i)
    s = t >= tj(i) & t <= t45;
    fprintf(' | last before t45: %.3f (%.1f m/s), %.3f s earlier, motor thrust at a limit %.3f, command at a limit %.3f', tj(i), dj(i), t45 - tj(i), mean(lim(s)), mean(lic(s)));
end
fprintf('\n');
for j = 1:numel(tj)                                      % every jump: the second after it
    s = t >= tj(j) & t < min(tj(j) + 1, stop);  b = t >= tj(j) - 1 & t < tj(j);
    fprintf('N22 jump | %s | %.3f | %.1f m/s | command max %.1f | attitude max %.1f (before %.1f) | motors at a limit %.3f (before %.3f) | %s\n', nm, tj(j), dj(j), ...
        max(c(s)), max(a(s)), max(a(b)), mean(lim(s)), mean(lim(b)), char(repmat('lost', 1, tj(j) <= t45 && t45 < tj(j) + 1)));
end
if isfinite(t45)
    for q = max(20, t45 - 2.5):0.05:min(t45 + 0.5, stop - 0.01)
        [~, h] = min(abs(t - q));
        fprintf('N22 line | %s | %.3f | wind %6.2f %6.2f | feed-forward %6.2f %6.2f | command %6.1f %6.1f | attitude %6.1f %6.1f | motors %5.2f %5.2f %5.2f %5.2f\n', nm, t(h), ...
            interp1(w.t + lat / 1000, w.v(:, 1:2), t(h), 'previous', 'extrap'), U(h, 1:2), D(h, 1:2), E(h, 1:2), A(h, :));
    end
end
G = struct('t', t, 'E', single(E), 'D', single(D), 'A', single(A), 'U', single(U), 't45', t45, 'tj', tj, 'dj', dj);
end

function v = at(q, t)
%AT  A log on the grid t (last recorded value).
assert(q.ok, 'n22: log missing (%s).', q.why);
[tu, i] = unique(q.t, 'last');
v = interp1(tu, q.v(i, :), t, 'previous', 'extrap');
end

function [f, W] = sensor(file, kind, med)
%SENSOR  The segment with another measured wind (w_meas); delay and spikes drawn as in n10_sensor.
S = load(file);
if isfield(S, 'w_meas'), w = double(S.w_meas); else, w = double(S.w_true); end
n = size(w, 1);  i = (1:n)';
tok = regexp(file, 'i(\d+)', 'tokens', 'once');
sv = rng;  rng(9000000 + str2double(tok{1}), 'twister');
U = rand(n, 3);
rng(sv);
q = strsplit(kind, ' ');
if any(strcmp(q, 'spike'))                               % at the sensor
    k = U(:, 2) < 1 / 400;
    w(k, 1:2) = w(k, 1:2) + str2double(q{end}) * [cos(2*pi*U(k, 3)), sin(2*pi*U(k, 3))];
end
if med == 1, w = median3(w); end
if any(strcmp(q, 'var')), w = w(max(1, i - floor(3 * U(:, 1))), :); end      % the link
if med == 2, w = median3(w); end
W = struct('t', double(S.t(:)), 'v', w);
if strcmp(kind, 'nominal') && ~med, f = file; return; end
S.w_meas = w;
[~, nm, e] = fileparts(file);
d = fullfile(tempdir, 'n22');
if ~exist(d, 'dir'), mkdir(d); end
f = fullfile(d, [nm e]);
save(f, '-struct', 'S');
end

function w = median3(p)
i = (1:size(p, 1))';  w = p;
for c = 1:size(p, 2), w(:, c) = median([p(:, c), p(max(1, i - 1), c), p(max(1, i - 2), c)], 2); end
end

function body_wind(files)
%BODY_WIND  Whether the spikes of the record are also in the wind that acts on the bodies.
for j = 1:numel(files)
    S = load(files{j});
    if isfield(S, 'w_meas'), w = double(S.w_meas); else, w = double(S.w_true); end
    d = [0; sqrt(sum(diff(w(:, 1:2)).^2, 2))];
    tp = double(S.t_plant(:));  B = double(S.w_plant);
    for k = find(d > 4)'
        [~, h] = min(abs(tp - double(S.t(k))));  [~, h0] = min(abs(tp - double(S.t(max(1, k - 1)))));
        fprintf('N22 body | %s | %.2f s | sensor jump %.1f m/s | jump of the wind on the bodies %.1f m/s\n', files{j}(6:end-4), S.t(k), d(k), norm(B(h, 1:2) - B(h0, 1:2)));
    end
end
end

function c = lines_of(f)
c = strsplit(strtrim(strrep(fileread(f), sprintf('\r'), '')), sprintf('\n'))';
end
