function n27_stability(grp, shard, nsh, only)
%N27_STABILITY  Decay rate on the circle at the middle horizon of ten conditions, and one larger gust.
%
%   n27_stability(1, 3, 10)        % group 1, shard 3 of 10
%   n27_stability(1, 3, 10, 1)     % the first case only (test)
%
%  Group 1: method of n8_stability (flight with and without a pulse of 1 m/s for 1 s, no noise, constant wind). Circle, ten
%  conditions, wind 0 and 5 m/s: W without prediction, PA and PAW at the middle of rule and exact balance, PAW at the balance.
%  Group 2: nominal payload, constant wind 0 or 5 m/s plus one 1-cos gust along x at 60 s (1 or 4 s, peak 2 to 20 m/s) on the
%  vehicle, the payload and the sensor; hover (horizon 0) and circle (290 ms). Difference from the flight without the gust.
%  Group 3: as group 1 at the horizon of horizon_ms.m, also at the six new conditions of n37_grid.
%  Controllers: MOB = MOBADC (g_base), W, PA, PAW as in n8_stability. Writes results/n27/ after every case and resumes from it.
J = struct('cond', {}, 'mp', {}, 'L', {}, 'U', {}, 'ctrl', {}, 'tau', {}, 'stop', {}, 'win', {}, 'A', {}, 'D', {});
    function add(varargin), J(end+1) = cell2struct(varargin(:), fieldnames(J), 1); end
if grp == 1
    C = {'Test 4', 0.25, 1.0, 487, 527, 8;  'Test 4', 0.30, 1.0, 435, 484, 8;  'Test 4', 0.35, 1.0, 387, 431, 8
         'Test 4', 0.40, 1.0, 346, 382, 8;  'Test 4', 0.50, 1.0, 290, 316, 8;  'Test 4', 0.65, 1.0, 240, 258, 8
         'Test 4', 0.50, 0.5, 328, 360, 8;  'Test 4', 0.50, 1.5, 253, 273, 8
         'Circle 1.0', 0.50, 1.0, 455, 493, 4 * pi;  'Circle 2.0', 0.50, 1.0, 228, 249, 2 * pi};
    for i = 1:size(C, 1), for U = [0 5]
        c = C(i, :);  st = 300;  if i == 9, st = 400; end
        add(c{1:3}, U, 'W', 0, st, c{6}, 1, 1);         add(c{1:3}, U, 'PA', c{4}, st, c{6}, 1, 1);
        add(c{1:3}, U, 'PAW', c{4}, st, c{6}, 1, 1);    add(c{1:3}, U, 'PAW', c{5}, st, c{6}, 1, 1);
    end, end
elseif grp == 3                                            % as group 1, at the horizon of horizon_ms.m (N37)
    C = {'Test 4', 0.25, 1.0, 511;  'Test 4', 0.30, 1.0, 442;  'Test 4', 0.35, 1.0, 391;  'Test 4', 0.40, 1.0, 351
         'Test 4', 0.50, 1.0, 294;  'Test 4', 0.65, 1.0, 242;  'Test 4', 0.50, 0.5, 332;  'Test 4', 0.50, 1.5, 256
         'Circle 1.0', 0.50, 1.0, 474;  'Circle 2.0', 0.50, 1.0, 225;  'Test 4', 0.20, 1.0, 601;  'Test 4', 0.80, 1.0, 210
         'Test 4', 0.30, 0.5, 498;  'Test 4', 0.65, 1.5, 213;  'Circle 1.0', 0.30, 1.0, 748;  'Circle 2.0', 0.65, 1.0, 190};
    for i = 1:size(C, 1), for U = [0 5]
        c = C(i, :);  st = 300;  w = 8;  if strcmp(c{1}, 'Circle 1.0'), st = 400; w = 4 * pi; elseif strcmp(c{1}, 'Circle 2.0'), w = 2 * pi; end
        for q = {'W', 'PA', 'PAW'}, add(c{1:3}, U, q{1}, c{4} * ~strcmp(q{1}, 'W'), st, w, 1, 1); end
    end, end
elseif grp == 2
    for U = [0 5], for D = [1 4], for A = 2:2:20
        for c = {'MOB', 'W', 'PAW'}, add('Hover', 0.5, 1.0, U, c{1}, 0, 140, 0, A, D); end
        for c = {'MOB', 'W', 'PA', 'PAW'}, add('Test 4', 0.5, 1.0, U, c{1}, 290 * strncmp(c{1}, 'PA', 2), 140, 0, A, D); end
    end, end, end
    % one shard = one motion, controller and wind, so that the flight without the gust is flown once
    k = arrayfun(@(x) sprintf('%s %s %g', x.cond, x.ctrl, x.U), J, 'UniformOutput', false);  u = unique(k, 'stable');
    assert(numel(u) == nsh, 'n27: 14 shards.');
    J = J(strcmp(k, u{shard}));
end
if grp ~= 2, J = J(shard:nsh:end); end
if nargin > 3, J = J(1:min(only, end)); end
out = fullfile(repo_root(), 'results', 'n27');
if ~exist(out, 'dir'), mkdir(out); end
fn = fullfile(out, sprintf('n27_%d_%02d.mat', grp, shard));
res = cell(numel(J), 1);  ref = [];
if exist(fn, 'file') == 2, Z = load(fn); res = Z.res; ref = Z.ref; end
for k = 1:numel(J)
    if ~isempty(res{k}), continue; end
    tc = tic;  c = J(k);
    if grp ~= 2
        r = struct('lambda', NaN, 'half', [NaN NaN], 'tw', [], 'rms', [], 'pre', NaN, 'err', NaN, 'flag', '');
        b = fly(c, 1);  a = fly(c, 0);
        r.flag = [b.flag, repmat([' ref:' a.flag], 1, ~isempty(a.flag))];  r.err = a.err;
        if ~isempty(a.t) && ~isempty(b.t)
            d = sqrt(sum((b.g - a.g).^2, 2));  r.pre = max(d(b.t < 4.9));
            [r.lambda, r.half, r.tw, r.rms] = decay(b.t, d, c.win);
        end
        q = r.rms;  if isempty(q), q = NaN; end
        fprintf(['N27 1 | %-10s | %.2f kg %.1f m | U %g | %-3s | tau %3.0f | lambda %+.5f (%+.5f %+.5f) | pre %.1e | ' ...
            'rms %.1e end %.1e | err %.5f | %s (%.0f s)\n'], c.cond, c.mp, c.L, c.U, c.ctrl, c.tau, r.lambda, r.half, r.pre, ...
            q(1), q(end), r.err, r.flag, toc(tc));
    else
        if isempty(ref), ref = fly(c, 0);  assert(~isempty(ref.t), 'n27: the flight without the gust stopped.'); end
        b = fly(c, 2);  r = struct('peak', NaN, 'last', NaN, 'clamp', NaN, 'slack', NaN, 'flag', b.flag);
        if ~isempty(b.t)
            d = sqrt(sum((b.g - ref.g).^2, 2));  s = b.t >= 130 & b.t < 140;
            r.peak = max(d);  r.last = sqrt(mean(d(s).^2));  r.clamp = b.clamp;  r.slack = b.slack;
        end
        fprintf('N27 2 | %-6s | U %g | %-3s | gust %d s %2d m/s | peak %.4f | last %.5f | clamp %.2f | slack %.2f | %s (%.0f s)\n', ...
            c.cond, c.U, c.ctrl, c.D, c.A, r.peak, r.last, r.clamp, r.slack, r.flag, toc(tc));
    end
    res{k} = r;
    save(fn, 'J', 'res', 'ref', 'grp', 'shard', 'nsh');
end
end

function o = fly(c, kind)
%FLY  One flight. kind 0: constant wind; 1: pulse of n8_stability; 2: 1-cos gust. o.t is empty when the solver stopped.
o = struct('t', [], 'g', [], 'err', NaN, 'clamp', NaN, 'slack', NaN, 'flag', '');
f = wind_file(c, kind);
if strcmp(c.cond, 'Hover')
    evalc('evalin(''base'', ''init_MOBADC_params'')');
    C = op_set(c.cond);
    im = {'DoWAxis', im_oracle_axis(C.traj_type, C.traj_par, C.w_traj, c.L)};
else
    im = {'DoHarm', [0 1]};
end
col = 'g_psens';  ps = {};
if strcmp(c.ctrl, 'W'), col = 'g_sens'; end
if strcmp(c.ctrl, 'MOB'), col = 'g_base'; end
if strcmp(c.ctrl, 'PAW'), ps = {'P2PredScale', [1 1 1 1.5]}; end
[R, M] = pa_configs(f, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, 'PayloadWind', 0.5, ...
    'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'P2SensorNoise', false, 'Only', {col}, 'Cond', c.cond, ...
    'L', c.L, 'MP', c.mp, im{:}, 'TauPred', c.tau / 1000, 'TauPrev', 0, 'Stop', c.stop, 'TStat', c.stop / 2, ps{:}, ...
    'KeepLog', {'eta_d_log'});
try, Simulink.sdi.clear; catch, end
assert(abs(evalin('base', 'tau_pred') - c.tau / 1000) < 1e-12, 'n27:horizon', 'the horizon was not set');
m = M.(col);
if isfield(m, 'crashed') && m.crashed, o.flag = ['crash ' strrep(m.crash_msg(1:min(end, 120)), newline, ' ')];  return; end
if m.diverged, o.flag = 'diverged';
elseif isfield(m, 'p2') && m.p2.phys_div, o.flag = 'phys_div';
elseif isfield(m, 'p2') && m.p2.num_flag, o.flag = 'num_flag';
end
o.t = R.(col).t;  o.g = R.(col).g;  o.err = m.mean;
if isfield(m, 'p2'), o.slack = m.p2.n_slack; end
e = R.(col).log.eta_d_log;                               % time with the tilt command at its limit [s]
if e.ok
    [tu, i] = unique(e.t, 'last');  tt = (0:0.01:c.stop)';  v = interp1(tu, e.v(i, 1:2), tt, 'previous', 'extrap');
    o.clamp = 0.01 * sum(max(abs(v), [], 2) >= pi/6 - 1e-6);
end
end

function [lam, half, tw, q] = decay(t, d, win)
%DECAY  RMS of d over windows of win seconds after the pulse; slopes of its logarithm (as in n8_stability).
w = floor((t - 6) / win) + 1;
nw = floor((t(end) - 6) / win);
ok = w >= 1 & w <= nw;
q = sqrt(accumarray(w(ok), d(ok).^2, [nw 1]) ./ accumarray(w(ok), 1, [nw 1]));
tw = 6 + ((1:nw)' - 0.5) * win;
bad = find(~(q > 1e-9 & q < 0.03), 1);
if isempty(bad), bad = nw + 1; end
i = (max(1, ceil(bad / 2)):bad - 1)';
lam = NaN;  half = [NaN NaN];
if numel(i) < 4, return; end
lam = -slope(tw(i), log(q(i)));
h = floor(numel(i) / 2);
half = -[slope(tw(i(1:h)), log(q(i(1:h)))), slope(tw(i(end-h+1:end)), log(q(i(end-h+1:end))))];
end

function s = slope(x, y)
p = [x - mean(x), ones(numel(x), 1)] \ y;
s = p(1);
end

function f = wind_file(c, kind)
%WIND_FILE  Constant wind (U, 0, 0) [m/s], with the pulse (1) or the gust (2), in the format of the exported segments.
S = struct();
S.fs = 20;  S.plant_fs = 20;  S.t = (0:0.05:c.stop + 1)';  S.t_plant = S.t;
w = zeros(numel(S.t), 3);  w(:, 1) = c.U;
if kind == 1, k = S.t > 4.99 & S.t < 5.99;  w(k, 1:2) = w(k, 1:2) + 1; end
if kind == 2, u = S.t - 60;  k = u > 0 & u < c.D;  w(k, 1) = w(k, 1) + c.A / 2 * (1 - cos(2 * pi * u(k) / c.D)); end
S.w_true = w;  S.w_meas = w;  S.w_plant = w;
S.sensor_noise = 0;  S.sensor_bias = 0;  S.source = 'synthetic';  S.wind_type = 0;  S.index = 0;  S.seed = 0;
S.mean_dir_deg = 0;  S.rotated = 0;  S.duration_s = c.stop + 1;
S.tau_ms = 150;  S.window_s = 30;  S.t_valid_from = 30;  S.skill_check = 0;           % the wind prediction is not used
S.t_pred = S.t(S.t >= 30 - 1e-9);  S.w_hat = zeros(numel(S.t_pred), 3);  S.w_hat(:, 1) = c.U;
f = fullfile(tempdir, sprintf('n27wind_i%04d.mat', 1 + kind));
save(f, '-struct', 'S');
end
