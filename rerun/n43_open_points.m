function n43_open_points(part, shard, nsh, only)
%N43_OPEN_POINTS  Four checks: known future wind, INDI-DE with a preview, faster observers in MOBADC, lighter damping of the cable.
%
%   n43_open_points('oracle', 1, 16)      % shard 1 of 16 of the 83 segments: PAW and PA with the sensor and with the true wind at t + tau_w
%   n43_open_points('indi', 1, 20)        % shard 1 of 20 of 200 (segment, payload configuration): INDI-DE, reference advanced by 0 to 240 ms
%   n43_open_points('mob', 1, 16)         % shard 1 of 16 of the 83 segments: MOBADC, gains of both observers
%   n43_open_points('mob56', 1, 8)        % shard 1 of 8 of the 83 segments: MOBADC, third gain 3906 per unit acceleration
%   n43_open_points('zeta', 1, 10)        % shard 1 of 10 of the 83 segments: damping ratio of the cable, recorded wind
%   n43_open_points('decay', 1, 16)       % shard 1 of 16 of the 96 cases without noise (decay rate, method of n8_stability)
%   n43_open_points('row', 1, 10)         % shard 1 of 10 of the 40 circle segments: PA and PAW on three trajectories
%   n43_open_points('oracle', 1, 16, 1)   % the first segment or case only (test)
%
%  Development segments only (rerun/s40.txt, rerun/s40hover.txt). Payload 0.50 kg, cable 1 m, drag ratio 0.5, 200 s unless printed otherwise.
%  Printed for recorded wind: mean error for t >= 140 s in mm, share of time at the tilt limit, flag of a flight that did not finish.
test = nargin > 3;
if strcmp(part, 'decay'), decay_cases(shard, nsh, test); return; end
S = struct('f', {}, 'h', {});
for h = 0:1
    n = {'s40', 's40hover'};
    s = strsplit(strtrim(strrep(fileread(fullfile(repo_root(), 'rerun', [n{1 + h} '.txt'])), sprintf('\r'), '')), sprintf('\n'));
    assert(numel(s) == 40 + 3 * h, 'n43: segment list.');
    for i = 1:numel(s), S(end+1) = struct('f', s{i}, 'h', h); end %#ok<AGROW>
end
switch part
    case 'oracle'
        for s = pick(S, shard, nsh, test)
            for k = {'PAW', 'PA'}
                W = [-1 0 20 60 100 140 200];  if strcmp(k{1}, 'PA'), W = [-1 20 100]; end
                for w = W
                    x = {};  col = 'g_psens';
                    if w >= 0, col = 'g_orac';  x = {'OracleTauMs', w}; end
                    c = setup(s.h);  c.col = col;  c.paw = strcmp(k{1}, 'PAW');  c.x = x;
                    show('O', s, sprintf('%s | tau_w %d', k{1}, w), c);
                end
            end
        end
    case 'indi'
        C = [0.25 1.0; 0.50 1.0; 0.65 1.0; 0.50 0.5; 0.50 1.5];
        Q = struct('f', {}, 'h', {}, 'c', {});
        for i = 1:40, for j = 1:5, Q(end+1) = struct('f', S(i).f, 'h', 0, 'c', j); end, end %#ok<AGROW>
        for s = pick(Q, shard, nsh, test)
            J = [0 80 110 140 170 200 240; zeros(1, 7)]';
            if s.c == 2, J = [J; 140 0.086; 170 0.086; 140 0.17; 170 0.17]; end %#ok<AGROW>
            for j = J'
                c = setup(0);  c.mp = C(s.c, 1);  c.L = C(s.c, 2);  c.prev = j(1);  c.x = {'P2Cmp', 1, 'P2H3Hz', 32};
                if j(2) > 0, c.x = [c.x, {'P2AccBias', j(2), 'P2AccBiasAxes', 'xy'}]; end
                show('I', s, sprintf('%.2f | %.1f | prev %d | bias %.3f', c.mp, c.L, j), c);
            end
        end
    case 'mob'
        for s = pick(S, shard, nsh, test)
            for g = [1 3 10 30 100], for l = [1 3 10]
                c = setup(s.h);  c.col = 'g_base';  c.x = {'EsoK3', 78 * g, 'LAxis', l * [0.10 0.08 0.10]};  c.im = {'DoHarm', 1};
                if s.h, w = sqrt(9.81);  c.im = {'DoWAxis', {w, w, w}}; end
                if g == 1 && l == 1 && test                 % the option with the published value changes no digit
                    d = c;  d.x = {};  a = fly(s.f, c);  b = fly(s.f, d);
                    assert(isequaln(a.err, b.err) && strcmp(a.flag, b.flag), 'n43: option EsoK3.');  disp('N43 M | option check passed');
                end
                show('M', s, sprintf('eso %g | do %g', g, l), c);
            end, end
        end
    case 'mob56'                                                % third gain of the position observer as in the attitude observer of the same authors
        for s = pick(S, shard, nsh, test)
            for l = [1 3 10]
                c = setup(s.h);  c.col = 'g_base';  c.x = {'EsoK3', 3906 * 1.121, 'LAxis', l * [0.10 0.08 0.10]};  c.im = {'DoHarm', 1};
                if s.h, w = sqrt(9.81);  c.im = {'DoWAxis', {w, w, w}}; end
                show('M', s, sprintf('eso 56 | do %g', l), c);
            end
        end
    case 'zeta'
        for s = pick(S, shard, nsh, test)
            if s.h, J = {'Hover', 0.01, 0, 0; 'Hover', 0.01, 0, 1};
            else
                J = {'Square', 0.01, 0, 0; 'Square', 0.01, 120, 1; 'Square', 0.01, 82, 1
                     'Test 4', 0.01, 0, 0; 'Test 4', 0.01, 294, 0; 'Test 4', 0.01, 294, 1};
                for z = [0.05 0.02 0.01], J = [J; {'Multisine', z, 0, 0; 'Multisine', z, 170, 1; 'Multisine', z, 82, 1}]; end %#ok<AGROW>
            end
            for j = J'
                c = setup(s.h);  c.cond = j{1};  c.tau = j{3};  c.paw = j{4};  c.x = {'P2ZetaS', j{2}};  c.im = {};
                show('Z', s, sprintf('%s | zeta %g | pred %d | drag %d', j{:}), c);
            end
        end
    case 'row'
        for s = pick(S(1:40), shard, nsh, test)
            for j = {'Test 4', 'Fig8 off-res', 'Square'; 290, 340, 120}
                for k = [0 1]
                    c = setup(0);  c.cond = j{1};  c.tau = j{2};  c.paw = k;  c.im = {};
                    show('R', s, sprintf('%s | pred %d | drag %d', j{:}, k), c);
                end
            end
        end
    otherwise, error('n43: part.');
end
end

function q = pick(q, shard, nsh, test)
q = q(shard:nsh:end);
if test, q = q(1); end
end

function c = setup(hov)
c = struct('cond', 'Test 4', 'tau', 290, 'prev', 0, 'mp', 0.5, 'L', 1.0, 'paw', 0, 'col', 'g_psens', 'x', {{}}, 'im', {{}}, 'stop', 200, 'noise', true);
if hov, c.cond = 'Hover';  c.tau = 0; end
end

function show(tag, s, txt, c)
tc = tic;  q = fly(s.f, c);
n = {'circle', 'hover'};  if strcmp(tag, 'Z'), n = {'path', 'hover'}; end
fprintf('N43 %s | %s | %s | %s | %.4f | %.5f | %s | (%.0f s)\n', tag, n{1 + s.h}, s.f(6:end-4), txt, 1e3 * q.err, q.sat, q.flag, toc(tc));
end

function q = fly(file, c)
%FLY  One flight. q.t is empty when the solver stopped.
q = struct('flag', '', 'err', NaN, 'sat', NaN, 't', [], 'g', []);
im = c.im;
if isempty(im)
    if strcmp(c.cond, 'Test 4'), im = {'DoHarm', [0 1]};
    else
        evalc('evalin(''base'', ''init_MOBADC_params'')');  o = op_set(c.cond);
        im = {'DoWAxis', im_oracle_axis(o.traj_type, o.traj_par, o.w_traj, c.L)};
    end
end
x = c.x;  if c.paw, x = [x, {'P2PredScale', [1 1 1 1.5]}]; end
[R, M] = pa_configs(file, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, 'PayloadWind', 0.5, ...
    'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'P2SensorNoise', c.noise, 'Only', {c.col}, 'Cond', c.cond, 'L', c.L, ...
    'MP', c.mp, im{:}, 'TauPred', c.tau / 1000, 'TauPrev', c.prev / 1000, 'Stop', c.stop, 'TStat', min(140, c.stop * 0.7), x{:});
try, Simulink.sdi.clear; catch, end
b = @(v) evalin('base', v);
assert(abs(b('tau_pred') - c.tau / 1000) < 1e-12 && abs(b('tau_prev') - c.prev / 1000) < 1e-12, 'n43: horizon.');
p = b('p2_prm');  w = b('p2_prm_w');
assert(abs(w(1) / p(7) - 1 - 0.5 * c.paw) < 1e-12 && abs(p(6) - 0.5) < 1e-12, 'n43: drag of the plant or factor of the feed-forward.');
k = find(strcmp(c.x, 'P2ZetaS'));  z = 0.05;  if ~isempty(k), z = c.x{k + 1}; end
assert(abs(M.cond.p2.params.zeta_s - z) < 1e-12, 'n43: damping ratio.');
m = M.(c.col);
if isfield(m, 'crashed') && m.crashed,       q.flag = 'crash';  return;
elseif isfield(m, 'diverged') && m.diverged, q.flag = 'diverged';
elseif isfield(m, 'p2') && m.p2.phys_div,    q.flag = 'phys_div';
elseif isfield(m, 'p2') && m.p2.num_flag,    q.flag = 'num_flag';
end
q.t = R.(c.col).t;  q.g = R.(c.col).g;
if ~isempty(q.flag), return; end
q.err = m.mean;  q.sat = m.p2.tilt_sat_frac_stat;
end

function decay_cases(shard, nsh, test)
T = {'Multisine', 170, 1, 24; 'Multisine', 82, 1, 24; 'Square', 120, 1, 24; 'Square', 82, 1, 24; 'Fig8 off-res', 340, 1, 24
     'Test 4', 294, 1, 8; 'Hover', 0, 1, 20; 'Multisine', 0, 0, 24; 'Square', 0, 0, 24; 'Fig8 off-res', 0, 0, 24; 'Test 4', 0, 0, 8; 'Hover', 0, 0, 20};
J = struct('cond', {}, 'tau', {}, 'paw', {}, 'win', {}, 'z', {}, 'U', {});
for U = [0 5], for z = [0.03 0.02 0.01 0.005], for i = 1:size(T, 1)
    J(end+1) = struct('cond', T{i, 1}, 'tau', T{i, 2}, 'paw', T{i, 3}, 'win', T{i, 4}, 'z', z, 'U', U); %#ok<AGROW>
end, end, end
for c = pick(J, shard, nsh, test)
    tc = tic;  s = setup(0);  s.cond = c.cond;  s.tau = c.tau;  s.paw = c.paw;  s.x = {'P2ZetaS', c.z};  s.noise = false;  s.stop = 700;
    if strcmp(c.cond, 'Test 4'), s.stop = 300; end
    b = fly(wind_file(c.U, 1, s.stop), s);  a = fly(wind_file(c.U, 0, s.stop), s);
    lam = NaN;  half = [NaN NaN];  r = NaN;  pre = NaN;
    if ~isempty(a.t) && ~isempty(b.t)
        d = sqrt(sum((b.g - a.g).^2, 2));  pre = max(d(b.t < 4.9));  [lam, half, ~, r] = decay(b.t, d, c.win);
    end
    fprintf('N43 D | %s | zeta %g | U %g | pred %d | drag %d | lambda %+.5f (%+.5f %+.5f) | pre %.1e | rms %.1e max %.1e end %.1e | %s ref:%s | (%.0f s)\n', ...
        c.cond, c.z, c.U, c.tau, c.paw, lam, half, pre, r(1), max(r), r(end), b.flag, a.flag, toc(tc));
end
end

function [lam, half, tw, q] = decay(t, d, win)
%DECAY  RMS of d over windows of win seconds after the pulse; slopes of its logarithm.
w = floor((t - 6) / win) + 1;
nw = floor((t(end) - 6) / win);
ok = w >= 1 & w <= nw;
q = sqrt(accumarray(w(ok), d(ok).^2, [nw 1]) ./ accumarray(w(ok), 1, [nw 1]));
tw = 6 + ((1:nw)' - 0.5) * win;
bad = find(~(q > 1e-9 & q < 0.03), 1);                   % first window outside the range ends the fit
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

function f = wind_file(U, pulse, stop)
%WIND_FILE  Constant wind (U, 0, 0) [m/s], with or without the pulse, in the format of the exported segments.
S = struct();
S.fs = 20;  S.plant_fs = 20;  S.t = (0:0.05:stop + 1)';  S.t_plant = S.t;
w = zeros(numel(S.t), 3);  w(:, 1) = U;
if pulse, k = S.t > 4.99 & S.t < 5.99;  w(k, 1:2) = w(k, 1:2) + 1; end
S.w_true = w;  S.w_meas = w;  S.w_plant = w;
S.sensor_noise = 0;  S.sensor_bias = 0;  S.source = 'synthetic';  S.wind_type = 0;  S.index = 0;  S.seed = 0;
S.mean_dir_deg = 0;  S.rotated = 0;  S.duration_s = stop + 1;
S.tau_ms = 150;  S.window_s = 30;  S.t_valid_from = 30;  S.skill_check = 0;           % the wind prediction is not used
S.t_pred = S.t(S.t >= 30 - 1e-9);  S.w_hat = zeros(numel(S.t_pred), 3);  S.w_hat(:, 1) = U;
f = fullfile(tempdir, sprintf('n43wind_i%04d.mat', 1 + pulse));
save(f, '-struct', 'S');
end

