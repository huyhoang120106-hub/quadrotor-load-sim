function n31_tuning(set, g, shard, nsh, only)
%N31_TUNING  As n30_tuning, with the time at the tilt limit of flights 1 and 2. Development segments only.
%
%   n31_tuning('s40', 1, 3, 4)       % condition 1..10, shard 3 of 4 of the segments of s40.txt: flights 1 and 2 only
%   n31_tuning('s42', 1, 1, 4, 1)    % segments of s42.txt, all six flights; the first segment only (test)
%
%  PAW (wind feed-forward times 1.5), sensor noise, circle. Flights per segment:
%   1  no prediction. Step 1: gain and lag of the force path of each axis at sigma (commanded thrust times measured tilt over the
%      commanded force, laps 1 to 5). Step 2: rule and exact balance from them, and their middle.
%   2  at this middle.  Step 3: horizon from flights 1 (laps 1 to 5) and 2 (laps 6 to 10), limited to the interval between rule and
%      balance. At 1.0 rad/s, where 60 s hold nine laps, four laps are used instead of five.
%   3  at the horizon of step 3.
%   4-6  for comparison: the middle of the model - 30 ms, the middle of the model and + 30 ms.
C = {'Test 4',     1.575, 0.25, 1.0, 487
     'Test 4',     1.575, 0.30, 1.0, 435
     'Test 4',     1.575, 0.35, 1.0, 387
     'Test 4',     1.575, 0.40, 1.0, 346
     'Test 4',     1.575, 0.50, 1.0, 290
     'Test 4',     1.575, 0.65, 1.0, 240
     'Test 4',     1.575, 0.50, 0.5, 328
     'Test 4',     1.575, 0.50, 1.5, 253
     'Circle 1.0', 1.0,   0.50, 1.0, 455
     'Circle 2.0', 2.0,   0.50, 1.0, 228};             % condition, rad/s, payload [kg], cable [m], middle of the model [ms]
c = struct('cond', C{g, 1}, 'sg', C{g, 2}, 'mp', C{g, 3}, 'L', C{g, 4}, 'mid', C{g, 5});
c.n = min(14, floor(60 / (2 * pi / c.sg)));  c.k = min(5, floor(c.n / 2));                   % laps evaluated, laps used per flight
H = [1.00564 1.00068] .* exp(-1i * 1.575 * [0.06694 0.09697]);  [r, b] = start(H, setfield(setfield(setfield(c, 'sg', 1.575), 'mp', 0.5), 'L', 1.0)); %#ok<SFLD>
assert(abs(r - 264) < 1 && abs(b - 316) < 2, 'n31: rule and balance.');                      % values of the nominal circle
s = strsplit(strtrim(strrep(fileread(fullfile(repo_root(), 'rerun', [set '.txt'])), sprintf('\r'), '')), sprintf('\n'))';
assert(numel(s) == str2double(set(2:3)), 'n31: segment list.');  nf = 6;  if strcmp(set, 's40'), nf = 2; end
s = s(shard:nsh:end);
if nargin > 4, s = s(1:min(only, numel(s))); end
out = fullfile(repo_root(), 'results', 'n31');
if ~exist(out, 'dir'), mkdir(out); end
fn = fullfile(out, sprintf('n31_%s_g%02d_%02d.mat', set, g, shard));
D = cell(numel(s), 6);
if exist(fn, 'file') == 2, Z = load(fn); D = Z.D; end
id = sprintf('%.2f | %.1f | %.3f', c.mp, c.L, c.sg);
for i = 1:numel(s)
    nm = s{i}(6:end-4);  tau = [0 NaN NaN c.mid-30 c.mid c.mid+30];
    for k = 1:nf
        if k == 2 && isempty(D{i, 1}.flag)
            [r, b] = start(D{i, 1}.H(1:2) .* exp(-1i * c.sg * D{i, 1}.H(3:4) / 1000), c);  tau(2) = round((r + b) / 2);
        elseif k == 3 && isempty(D{i, 1}.flag) && isempty(D{i, 2}.flag)
            t = two(D{i, 1}, D{i, 2}, tau(2), c);  tau(3) = round(min(max(t, r), b));
            fprintf('N31 L | %s | %s | path %s | rule %.1f balance %.0f start %d | step 3 %d used %d\n', id, nm, ...
                sprintf('%.5f ', D{i, 1}.H), r, b, tau(2), t, tau(3));
        end
        if ~isempty(D{i, k}), continue; end
        tc = tic;
        if isnan(tau(k)), q = struct('flag', 'no horizon', 'err', NaN, 'P', nan(1, c.n), 'e', nan(1, c.n), 'H', [], 'T', nan(1, c.n + 2));
        else, q = circle(s{i}, c, tau(k) / 1000, k); end
        q.tau = tau(k);  D{i, k} = q;
        save(fn, 'D', 's', 'c');
        fprintf('N31 C | %s | %s | %d | pred %3.0f | %.6f | P %s | e %s | %s | T %s | (%.0f s)\n', id, nm, k, tau(k), q.err, ...
            sprintf('%.5f%+.5fi ', [real(q.P); imag(q.P)]), sprintf('%.2f ', 1e3 * q.e), q.flag, sprintf('%.2f ', q.T), toc(tc));
    end
end
end

function [r, b] = start(H, c)
%START  Rule and exact balance [ms] from the force path H (pitch axis x, roll axis y), payload and cable.
m = 1.121;  Kg = 12;  Kv = 8;  dp = 0.008;  Ts = 0.008;  g = 9.81;  sg = c.sg;  s = 1i * sg;
tf = -mean(angle(H)) / sg;
r = 1e3 * (tf + m / c.mp * (1 - sg^2 * c.L / g) * (tf + Kg / sg^2 * dp - (dp + Ts / 2)));
kd = c.mp * sg^2 / (1 - sg^2 * c.L / g);  Hp = exp(-s * dp);  Hv = Hp * (1 - exp(-s * Ts)) / Ts;
T = (0:799)';  e = 0;
for h = H(:).'
    p = m * h * (Kg + Kv * s + s^2) ./ (m * s^2 - kd + h * (m * (Kg * Hp + Kv * Hv) + (m * s * Hv - m * s^2 + kd) * exp(s * T / 1e3)));
    e = e + abs(1 - p);
end
[~, j] = min(e);  b = T(j);
end

function t = two(A, B, tb, c)
%TWO  Horizon [ms] from the flight without prediction and the one at tb, k laps of each, one after the other.
ya = 1 / mean(A.P(1:c.k));  yb = 1 / mean(B.P(c.k + (1:c.k)));
E = @(ms) exp(1i * c.sg * ms / 1000);
b = (yb - ya) / (E(tb) - 1);  a = ya - b;
T = 0:700;  [~, j] = min(abs(1 - 1 ./ (a + b * E(T))));
t = T(j);
end

function q = circle(file, c, tau, no)
% T: seconds at the tilt limit of 30 deg before t = 30 s, from 30 to 140 s, and in every lap
q = struct('flag', '', 'err', NaN, 'P', nan(1, c.n), 'e', nan(1, c.n), 'H', [], 'T', nan(1, c.n + 2));
x = {};  if no == 1, x = {'KeepLog', {'eta_log', 'f_i_log', 'p2_Fcmd_log', 'eta_d_log'}}; elseif no == 2, x = {'KeepLog', {'eta_d_log'}}; end
[R, M] = pa_configs(file, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, 'PayloadWind', 0.5, ...
    'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'Only', {'g_psens'}, 'Cond', c.cond, 'L', c.L, 'MP', c.mp, ...
    'DoHarm', [0 1], 'TauPred', tau, 'TauPrev', 0, 'Stop', 200, 'P2PredScale', [1 1 1 1.5], x{:});
try, Simulink.sdi.clear; catch, end
v = @(n) evalin('base', n);
assert(v('tau_prev') == 0 && abs(v('tau_pred') - tau) < 1e-12 && abs(v('w_traj') - c.sg) < 1e-12 && abs(max(v('do_w')) - c.sg) < 1e-12, 'n31: horizon or speed.');
m = M.g_psens;                                              % validity as in n20_speed
if isfield(m, 'crashed') && m.crashed,       q.flag = 'crash';
elseif isfield(m, 'diverged') && m.diverged, q.flag = 'diverged';
elseif isfield(m, 'p2') && m.p2.phys_div,    q.flag = 'phys_div';
elseif isfield(m, 'p2') && m.p2.num_flag,    q.flag = 'num_flag';
else, q.err = m.mean;
end
if ~isempty(q.flag), return; end
n = 400;  t = (140 + (0:c.n * n - 1) * 2 * pi / c.sg / n)';
r = R.g_psens;  p = interp1(r.t, r.g, t);  d = interp1(r.t, r.gd, t);
w = exp(-1i * c.sg * t);  lap = @(v) reshape(v, n, c.n);
o = mean(lap((d(:, 1) + 1i * d(:, 2)) .* w));
assert(min(abs(o)) > 0.1, 'n31: direction of the circle.');
q.P = mean(lap((p(:, 1) + 1i * p(:, 2)) .* w)) ./ o;
q.e = mean(lap(sqrt(sum((p - d).^2, 2))));
if no > 2, return; end
tt = (0:0.01:200)';  v = at(r.log.eta_d_log, tt, 'previous');  b = max(abs(v(:, 1:2)), [], 2) >= pi / 6 - 1e-6;
E = [0 30 140 + (0:c.n) * 2 * pi / c.sg];
for i = 1:c.n + 2, q.T(i) = 0.01 * sum(b(tt >= E(i) & tt < E(i + 1))); end
if no > 1, return; end
eta = at(r.log.eta_log, t, 'linear');  f = sum(at(r.log.f_i_log, t, 'previous'), 2);  F = at(r.log.p2_Fcmd_log, t, 'previous');
S = [f .* (cos(eta(:, 1)) .* sin(eta(:, 2)) .* cos(eta(:, 3)) + sin(eta(:, 1)) .* sin(eta(:, 3))), ...
     f .* (cos(eta(:, 1)) .* sin(eta(:, 2)) .* sin(eta(:, 3)) - sin(eta(:, 1)) .* cos(eta(:, 3)))];
k = 1:c.k * n;  h = sum(S(k, :) .* w(k), 1) ./ sum(F(k, 1:2) .* w(k), 1);
q.H = [abs(h), -1e3 * angle(h) / c.sg];                     % gain x y, lag x y [ms]
end

function v = at(w, t, how)
assert(w.ok, 'n31: log missing (%s).', w.why);
[u, i] = unique(w.t, 'last');
v = interp1(u, w.v(i, :), t, how, 'extrap');
end
