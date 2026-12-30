function n32_one_flight(set, g, shard, nsh, only)
%N32_ONE_FLIGHT  The horizon set during one flight, switched on gradually, with the measurement errors of a vehicle.
%
%   n32_one_flight('s36', 1, 1, 8)       % condition 1..5, shard 1 of 8 of the 600 s records of s36.txt (in seg600/)
%   n32_one_flight('s40', 3, 1, 8, 1)    % first segment only (test)
%
%  Circle, wind feed-forward times 1 + Kh. Errors, fixed by the number of the segment in its list: attitude 1 deg (direction turned by
%  the golden angle), payload mass +-10 % and cable +-5 % in the calculation, Kh = 0.45 or 0.55 instead of 0.5; sensor noise.
%  Every simulation starts at t = 0 and is identical to the one before up to the change of the horizon, so run 3 is one flight:
%   A  no prediction from the start; from 110 s the first five laps in a row without the tilt limit give the gain and the lag of the
%      force path and p(0).  Rule, exact balance and their middle tau1.
%   B  horizon raised from 0 to tau1 in 10 s; from 90 s after the start of the change again five laps without the tilt limit: p(tau1).
%      tau2 from the two, limited to the interval between rule and balance.
%   C  horizon changed to tau2 in 10 s; from 90 s after that 14 laps are evaluated.
%  Runs: 1 never a prediction, 2 up to B and tau1 kept, 3 up to C, 4 the middle of the model from the start (no error of mass and cable),
%   5 raised to 2 tau1 by mistake and set back to 0 at the end of B.
C = {'Test 4',     1.575, 0.25, 1.0, 487
     'Test 4',     1.575, 0.30, 1.0, 435
     'Test 4',     1.575, 0.50, 1.0, 290
     'Test 4',     1.575, 0.65, 1.0, 240
     'Circle 2.0', 2.0,   0.50, 1.0, 228};
c = struct('cond', C{g, 1}, 'sg', C{g, 2}, 'mp', C{g, 3}, 'L', C{g, 4}, 'mid', C{g, 5});
c.T = 2 * pi / c.sg;  c.k = 5;  c.n = 14;  c.stop = 600;
s = strsplit(strtrim(strrep(fileread(fullfile(repo_root(), 'rerun', [set '.txt'])), sprintf('\r'), '')), sprintf('\n'))';
assert(numel(s) == str2double(set(2:3)), 'n32: segment list.');
I = shard:nsh:numel(s);
if nargin > 4, I = I(1:min(only, numel(I))); end
out = fullfile(repo_root(), 'results', 'n32');
if ~exist(out, 'dir'), mkdir(out); end
D = cell(numel(I), 5);  id = sprintf('%.2f | %.1f | %.3f', c.mp, c.L, c.sg);
insert_tau();
for i = 1:numel(I)
    q = I(i);  nm = s{q}(6:end-4);  f = fullfile('seg600', s{q});
    if exist(f, 'file') ~= 2, fprintf('N32 L | %s | %s | no 600 s record\n', id, nm);  continue; end
    e = 1 - 2 * bitget(q - 1, 1:3);  a = 2 * pi * mod(0.6180339887 * q, 1);
    c.b = pi / 180 * [cos(a); sin(a); 0];  c.mc = c.mp * (1 + 0.1 * e(1));  c.Lc = c.L * (1 + 0.05 * e(2));  c.Kh = 0.5 * (1 + 0.1 * e(3));
    if nargin > 4 && i == 1, control(f, c); end
    r = NaN;  b = NaN;  t1 = NaN;  t2 = NaN;  tr = NaN;  tA = NaN;  tB = NaN;  why = '';
    A = fly(f, c, [0 0], true);  D{i, 1} = A;
    if ~isempty(A.flag), why = ['A ' A.flag]; else, tA = clear5(A, 110, c); end
    if isempty(why) && isnan(tA), why = 'A no five laps without the limit'; end
    if isempty(why)
        H = path(A, tA, c);  [r, b] = start(H, c);  t1 = round((r + b) / 2);  x = tA + c.k * c.T;
        S = [0 0; x 0; x + 10 t1];
        B = fly(f, c, S, true);  D{i, 2} = B;
        if ~isempty(B.flag), why = ['B ' B.flag]; else, tB = clear5(B, x + 90, c); end
        if isempty(why) && isnan(tB), why = 'B no five laps without the limit'; end
    end
    if isempty(why)
        tr = two(comp(A, tA, c), comp(B, tB, c), t1, c);  t2 = round(min(max(tr, r), b));  y = tB + c.k * c.T;  z = y + 90;
        if z + c.n * c.T > c.stop, why = 'end of the record'; end
    end
    if isempty(why)
        D{i, 3} = fly(f, c, [S; y t1; y + 10 t2], false);
        D{i, 4} = fly(f, c, [0 c.mid], false);
        D{i, 5} = fly(f, c, [0 0; x 0; x + 10 2 * t1; y 2 * t1; y + 10 0], false);
        fprintf('N32 L | %s | %s | path %s | rule %.1f balance %.0f start %d | step 3 %d used %d | A %.1f B %.1f end %.1f | mass %.3f cable %.3f K %.2f |\n', ...
            id, nm, sprintf('%.5f ', [abs(H), -1e3 * angle(H) / c.sg]), r, b, t1, tr, t2, tA, tB, z + c.n * c.T, c.mc, c.Lc, c.Kh);
        for k = 1:5
            v = D{i, k};
            if ~isempty(v.flag), fprintf('N32 C | %s | %s | %d | %s |\n', id, nm, k, v.flag);  continue; end
            W = [x y; y z; z z + c.n * c.T];  o = zeros(3, 4);          % change to tau1 and laps B, change to tau2, evaluation
            for j = 1:3
                m = v.t >= W(j, 1) & v.t < W(j, 2);  h = v.tt >= W(j, 1) & v.tt < W(j, 2);
                o(j, :) = [1e3 * mean(v.e(m)), 1e3 * max(v.e(m)), max(v.th(h)), 0.01 * sum(v.lim(h))];
            end
            fprintf('N32 C | %s | %s | %d |  | %s|\n', id, nm, k, sprintf('%.3f %.2f %.2f %.2f | ', o'));    % mean and largest error [mm], largest cable angle [deg], s at the limit
        end
    else
        fprintf('N32 L | %s | %s | not completed: %s | A %.1f B %.1f |\n', id, nm, why, tA, tB);
        for k = 1:5, if ~isempty(D{i, k}) && ~isempty(D{i, k}.flag), fprintf('N32 C | %s | %s | %d | %s |\n', id, nm, k, D{i, k}.flag); end, end
        if isempty(D{i, 4}), v = fly(f, c, [0 c.mid], false);  fprintf('N32 C | %s | %s | 4 | %s | not completed, whole flight |\n', id, nm, v.flag); end
    end
    D(i, :) = {[]};                                                  % memory
end
end

function control(f, c)
%CONTROL  With the block and a constant schedule the flight must be the one without the block.
bias([0; 0; 0]);  assignin('base', 'n32_tau', [0 0.29; 700 0.29]);
x = {'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, 'PayloadWind', 0.5, 'OnDiverge', 'flag', 'Quiet', true, ...
    'PredDelay', true, 'Only', {'g_psens'}, 'Cond', c.cond, 'L', c.L, 'MP', c.mp, 'DoHarm', [0 1], 'TauPrev', 0, 'Stop', 200, 'P2PredScale', [1 1 1 1.5]};
[~, M1] = pa_configs(f, x{:}, 'TauPred', 0);
assignin('base', 'n32_tau', [0 0; 700 0]);
[~, M2] = pa_configs(f, x{:}, 'TauPred', 0.29);
fprintf('N32 control | schedule %.9f | constant %.9f\n', M1.g_psens.mean, M2.g_psens.mean);
assert(abs(M1.g_psens.mean - M2.g_psens.mean) < 1e-12, 'n32: the inserted schedule changes the flight.');
end

function q = fly(f, c, S, meas)
%FLY  600 s with the horizon of the schedule S [s, ms], linear in between, new value at every position sample.
t = (0:round(c.stop / 0.008))' * 0.008;
v = S(1, 2) * ones(size(t));
if size(S, 1) > 1, v = interp1([S(:, 1); c.stop + 1], [S(:, 2); S(end, 2)], t); end
assignin('base', 'n32_tau', [t, v / 1000]);
bias(c.b);
lg = {'eta_d_log', 'p2_mon_log'};  if meas, lg = [lg, {'eta_log', 'f_i_log', 'p2_Fcmd_log'}]; end
[R, M] = pa_configs(f, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, 'PayloadWind', 0.5, 'OnDiverge', 'flag', ...
    'Quiet', true, 'PredDelay', true, 'Only', {'g_psens'}, 'Cond', c.cond, 'L', c.L, 'MP', c.mp, 'DoHarm', [0 1], 'TauPred', 0, ...
    'TauPrev', 0, 'Stop', c.stop, 'P2PredScale', [1 1 1 1 + c.Kh], 'KeepLog', lg);
bias([0; 0; 0]);
try, Simulink.sdi.clear; catch, end
b = @(n) evalin('base', n);
assert(b('tau_prev') == 0 && b('tau_pred') == 0 && abs(b('w_traj') - c.sg) < 1e-12 && abs(max(b('do_w')) - c.sg) < 1e-12, 'n32: horizon or speed.');
q = struct('flag', '', 't', [], 'e', [], 'g', [], 'gd', [], 'tt', (0:0.01:c.stop)', 'th', [], 'lim', [], 'log', []);
m = M.g_psens;
if isfield(m, 'crashed') && m.crashed,       q.flag = 'crash';
elseif isfield(m, 'diverged') && m.diverged, q.flag = 'diverged';
elseif isfield(m, 'p2') && m.p2.phys_div,    q.flag = 'phys_div';
elseif isfield(m, 'p2') && m.p2.num_flag,    q.flag = 'num_flag';
end
if ~isempty(q.flag), return; end
r = R.g_psens;  q.t = r.t;  q.e = sqrt(sum((r.g - r.gd).^2, 2));  q.g = r.g;  q.gd = r.gd;
v = at(r.log.eta_d_log, q.tt, 'previous');  q.lim = max(abs(v(:, 1:2)), [], 2) >= pi / 6 - 1e-6;
v = at(r.log.p2_mon_log, q.tt, 'previous');  q.th = v(:, end) * 180 / pi;                 % cable angle [deg]
if meas, q.log = r.log; end
end

function t0 = clear5(q, from, c)
%CLEAR5  Start of the first c.k laps in a row without the tilt limit, moved on lap by lap.
t0 = from;
while t0 + c.k * c.T <= c.stop
    if ~any(q.lim(q.tt >= t0 & q.tt < t0 + c.k * c.T)), return; end
    t0 = t0 + c.T;
end
t0 = NaN;
end

function [y, t, w] = comp(q, t0, c)
%COMP  R/p over c.k laps from t0.
n = 400;  t = t0 + (0:c.k * n - 1)' * c.T / n;  w = exp(-1i * c.sg * t);
p = interp1(q.t, q.g, t);  d = interp1(q.t, q.gd, t);
y = mean((d(:, 1) + 1i * d(:, 2)) .* w) / mean((p(:, 1) + 1i * p(:, 2)) .* w);
end

function H = path(q, t0, c)
%PATH  Commanded thrust times the tilt of the measured attitude, over the commanded force, per axis.
[~, t, w] = comp(q, t0, c);
eta = at(q.log.eta_log, t, 'linear') + c.b';  f = sum(at(q.log.f_i_log, t, 'previous'), 2);  F = at(q.log.p2_Fcmd_log, t, 'previous');
S = [f .* (cos(eta(:, 1)) .* sin(eta(:, 2)) .* cos(eta(:, 3)) + sin(eta(:, 1)) .* sin(eta(:, 3))), ...
     f .* (cos(eta(:, 1)) .* sin(eta(:, 2)) .* sin(eta(:, 3)) - sin(eta(:, 1)) .* cos(eta(:, 3)))];
H = sum(S .* w, 1) ./ sum(F(:, 1:2) .* w, 1);
end

function [r, b] = start(H, c)
%START  Rule and exact balance [ms] from the force path H, with the payload and cable as measured (as n31_tuning).
m = 1.121;  Kg = 12;  Kv = 8;  dp = 0.008;  Ts = 0.008;  g = 9.81;  sg = c.sg;  s = 1i * sg;
tf = -mean(angle(H)) / sg;
r = 1e3 * (tf + m / c.mc * (1 - sg^2 * c.Lc / g) * (tf + Kg / sg^2 * dp - (dp + Ts / 2)));
kd = c.mc * sg^2 / (1 - sg^2 * c.Lc / g);  Hp = exp(-s * dp);  Hv = Hp * (1 - exp(-s * Ts)) / Ts;
T = (0:799)';  e = 0;
for h = H(:).'
    p = m * h * (Kg + Kv * s + s^2) ./ (m * s^2 - kd + h * (m * (Kg * Hp + Kv * Hv) + (m * s * Hv - m * s^2 + kd) * exp(s * T / 1e3)));
    e = e + abs(1 - p);
end
[~, j] = min(e);  b = T(j);
end

function t = two(ya, yb, tb, c)
E = @(ms) exp(1i * c.sg * ms / 1000);
b = (yb - ya) / (E(tb) - 1);  a = ya - b;
T = 0:700;  [~, j] = min(abs(1 - 1 ./ (a + b * E(T))));
t = T(j);
end

function v = at(w, t, how)
assert(w.ok, 'n32: log missing (%s).', w.why);
[u, i] = unique(w.t, 'last');
v = interp1(u, w.v(i, :), t, how, 'extrap');
end

function insert_tau()
%INSERT_TAU  In memory only: the horizon of the predictor becomes tau_pred + n32_tau(t).
mdl = 'baseline1';
if ~bdIsLoaded(mdl), load_system(mdl); end
b = find_system(mdl, 'LookUnderMasks', 'all', 'MatchFilter', @Simulink.match.allVariants, 'Name', 'PP_tau');
assert(numel(b) == 1, 'n32: PP_tau found %d times.', numel(b));
p = get_param(b{1}, 'Parent');
delete_line(p, 'PP_tau/1', 'pred_fcn/7');
add_block('simulink/Sources/From Workspace', [p '/N32_tau'], 'VariableName', 'n32_tau', 'SampleTime', '8e-3', ...
    'Interpolate', 'off', 'OutputAfterFinalValue', 'Holding final value', 'Position', [40 440 140 470]);
add_block('simulink/Math Operations/Sum', [p '/N32_sum'], 'Inputs', '++', 'Position', [180 395 200 425]);
add_line(p, 'PP_tau/1', 'N32_sum/1');  add_line(p, 'N32_tau/1', 'N32_sum/2');  add_line(p, 'N32_sum/1', 'pred_fcn/7');
end

function bias(b)
%BIAS  In memory only, as in n29_onboard: a constant error [rad] of roll and pitch, in the attitude that the controller receives and in
%      the thrust vector that the position observer receives.
c = cos(b);  s = sin(b);
assignin('base', 'n29_att_bias', b);
assignin('base', 'n29_att_R', [c(2) 0 s(2); 0 1 0; -s(2) 0 c(2)] * [1 0 0; 0 c(1) -s(1); 0 s(1) c(1)]);
mdl = 'baseline1';
o = find_system(mdl, 'LookUnderMasks', 'all', 'Variants', 'AllVariants', 'Name', 'V_eta_d');
assert(numel(o) == 1, 'n32: attitude signal.');
ch = get_param(o{1}, 'Parent');
if getSimulinkBlockHandle([ch '/N29_b']) > 0, return; end
delete_line(ch, 'V_eta_d/1', 'o_eta_c/1');
add_block('simulink/Math Operations/Bias', [ch '/N29_b'], 'Bias', 'n29_att_bias');
add_line(ch, 'V_eta_d/1', 'N29_b/1');  add_line(ch, 'N29_b/1', 'o_eta_c/1');
po = [mdl '/Position_Observers'];
delete_line(po, 'F_F_act/1', 'DO_12/4');
add_block('simulink/Math Operations/Gain', [po '/N29_R'], 'Gain', 'n29_att_R', 'Multiplication', 'Matrix(K*u)');
add_line(po, 'F_F_act/1', 'N29_R/1');  add_line(po, 'N29_R/1', 'DO_12/4');
end
