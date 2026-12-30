function n34_one_payload(shard, nsh, only)
%N34_ONE_PAYLOAD  Both parameters set on the vehicle, one after the other, and then used in another wind. One payload: 0.50 kg, 1.0 m.
%
%   n34_one_payload(1, 16)       % shard 1 of 16 of the 600 s records of s36.txt that exist in seg600/
%   n34_one_payload(1, 16, 1)    % first record only (test)
%
%  Errors as in n32_one_flight, fixed by the number of the record in s36.txt: attitude 1 deg, fixed to the body, payload mass +-10 % and
%  cable +-5 % in the calculation; sensor noise.  Nothing is taken over from the model but the airframe and its drag coefficient.
%   H  hover, Kh = 0: observer settles until 80 s, mean over 80-140 s; the vehicle turns by 180 deg in 20 s; settles for 80 s; mean over
%      240-300 s. Kh from the average of the two means.
%   A, B  circle in the same record with this Kh: steps 1 to 3 of n32_one_flight; gives the horizon t2.
%   V  circle, 200 s of the record of another day, everything on from the start: 1 neither parameter (Kh = 0, no prediction),
%      2 the stored Kh and t2, 3 the values of the model (0.5, 290 ms). The attitude error is present in all.
c = struct('sg', 1.575, 'mp', 0.50, 'L', 1.0, 'mid', 290);
c.T = 2 * pi / c.sg;  c.k = 5;
s = strsplit(strtrim(strrep(fileread(fullfile(repo_root(), 'rerun', 's36.txt')), sprintf('\r'), '')), sprintf('\n'))';
assert(numel(s) == 36, 'n34: segment list.');
Q = find(cellfun(@(x) exist(fullfile('seg600', x), 'file') == 2, s))';  n = numel(Q);
assert(n == 31, 'n34: %d records.', n);
I = shard:nsh:n;
if nargin > 2, I = I(1:min(only, numel(I))); end
insert_tau();  insert_yaw();
for k = I
    q = Q(k);  nm = s{q}(6:end-4);  f = fullfile('seg600', s{q});  u = s{Q(mod(k + 14, n) + 1)};
    e = 1 - 2 * bitget(q - 1, 1:3);  a = 2 * pi * mod(0.6180339887 * q, 1);
    c.b = pi / 180 * [cos(a); sin(a); 0];  c.mc = c.mp * (1 + 0.1 * e(1));  c.Lc = c.L * (1 + 0.05 * e(2));
    if nargin > 2 && k == I(1), control(f, c); end
    [Kh, why] = hover(f, nm, c);
    if ~isempty(why), fprintf('N34 L | %s | not completed: H %s |\n', nm, why);  continue; end
    r = NaN;  b = NaN;  t1 = NaN;  t2 = NaN;  tr = NaN;  tA = NaN;  tB = NaN;  H = [NaN NaN];
    A = fly(f, c, [0 0], Kh, 600, true);
    if ~isempty(A.flag), why = ['A ' A.flag]; else, tA = clear5(A, 110, setfield(c, 'stop', 600)); end %#ok<SFLD>
    if isempty(why) && isnan(tA), why = 'A no five laps without the limit'; end
    if isempty(why)
        H = path(A, tA, c);  [r, b] = start(H, c);  t1 = round((r + b) / 2);  x = tA + c.k * c.T;
        B = fly(f, c, [0 0; x 0; x + 10 t1], Kh, 600, true);
        if ~isempty(B.flag), why = ['B ' B.flag]; else, tB = clear5(B, x + 90, setfield(c, 'stop', 600)); end %#ok<SFLD>
        if isempty(why) && isnan(tB), why = 'B no five laps without the limit'; end
    end
    if ~isempty(why), fprintf('N34 L | %s | not completed: %s | Kh %.4f | A %.1f B %.1f |\n', nm, why, Kh, tA, tB);  continue; end
    tr = two(comp(A, tA, c), comp(B, tB, c), t1, c);  t2 = round(min(max(tr, r), b));
    mA = A.t >= 30 & A.t < x;  mB = B.t >= x & B.t < tB + c.k * c.T;
    fprintf('N34 L | %s | Kh %.4f | path %s | rule %.1f balance %.0f start %d | step 3 %d used %d | A %.1f B %.1f end %.1f | largest %.1f %.1f mm |\n', ...
        nm, Kh, sprintf('%.5f ', [abs(H), -1e3 * angle(H) / c.sg]), r, b, t1, tr, t2, tA, tB, tB + c.k * c.T, 1e3 * max(A.e(mA)), 1e3 * max(B.e(mB)));
    w = fullfile('seg600', u);
    V = {fly(w, c, [0 0], 0, 200, false), fly(w, c, [0 t2], Kh, 200, false), fly(w, c, [0 c.mid], 0.5, 200, false)};
    for j = 1:3
        v = V{j};
        if ~isempty(v.flag), fprintf('N34 V | %s | %s | %d | %s |\n', nm, u(6:end-4), j, v.flag);  continue; end
        m = v.t >= 140;  h = v.t >= 30;
        fprintf('N34 V | %s | %s | %d |  | %.4f %.2f | %.2f %.2f |\n', nm, u(6:end-4), j, 1e3 * mean(v.e(m)), 1e3 * max(v.e(h)), ...
            max(v.th(v.tt >= 30)), 0.01 * sum(v.lim(v.tt >= 30)));      % mean from 140 s, largest from 30 s [mm], cable angle [deg], s at the limit
    end
end
end

function control(f, c)
%CONTROL  With the inserted blocks, no turn and a constant schedule the flight must be the one without them.
turn(0, [0; 0; 0]);  assignin('base', 'n34_tau', [0 0.29; 700 0.29]);
x = {'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, 'PayloadWind', 0.5, 'OnDiverge', 'flag', 'Quiet', true, ...
    'PredDelay', true, 'Only', {'g_psens'}, 'Cond', 'Test 4', 'L', c.L, 'MP', c.mp, 'DoHarm', [0 1], 'TauPrev', 0, 'Stop', 200, 'P2PredScale', [1 1 1 1.5]};
[~, M1] = pa_configs(f, x{:}, 'TauPred', 0);
assignin('base', 'n34_tau', [0 0; 700 0]);
[~, M2] = pa_configs(f, x{:}, 'TauPred', 0.29);
close_system('baseline1', 0);
[~, M3] = pa_configs(f, x{:}, 'TauPred', 0.29);
fprintf('N34 control | schedule %.9f | constant %.9f | model as saved %.9f\n', M1.g_psens.mean, M2.g_psens.mean, M3.g_psens.mean);
assert(abs(M1.g_psens.mean - M3.g_psens.mean) < 1e-9 && abs(M2.g_psens.mean - M3.g_psens.mean) < 1e-9, 'n34: the inserted blocks change the flight.');
insert_tau();  insert_yaw();
end

function [Kh, why] = hover(f, nm, c)
%HOVER  One flight of 300 s with a turn of 180 deg; the drag ratio from the two means.
Kh = NaN;  assignin('base', 'n34_tau', [0 0; 700 0]);  turn(pi, c.b);
evalc('evalin(''base'', ''init_MOBADC_params'')');  o = op_set('Hover');
[R, M] = pa_configs(f, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, 'PayloadWind', 0.5, 'OnDiverge', 'flag', ...
    'Quiet', true, 'PredDelay', true, 'Only', {'g_psens'}, 'Cond', 'Hover', 'L', c.L, 'MP', c.mp, ...
    'DoWAxis', im_oracle_axis(o.traj_type, o.traj_par, o.w_traj, c.L), 'TauPred', 0, 'TauPrev', 0, 'Stop', 300, 'P2PredScale', [1 1 1 1], ...
    'KeepLog', {'eta_log', 'eta_d_log'});
turn(0, [0; 0; 0]);
try, Simulink.sdi.clear; catch, end
why = flag(M.g_psens);
if ~isempty(why), return; end
r = R.g_psens;  z = zeros(15, 4);
for k = 1:15, j = r.t >= 20 * k - 20 & r.t < 20 * k;  z(k, :) = [mean(r.dmh(j, 1:2)), mean(r.dh(j, 1:2))]; end    % estimate, feed-forward [N]
est = @(w) dot(mean(z(w, 1:2), 1), mean(z(w, 3:4), 1)) / sum(mean(z(w, 3:4), 1).^2);
Kh = est([5:7, 13:15]);
y = at(r.log.eta_log, [130; 150; 165; 230], 'linear');  tt = (0:0.01:300)';  v = at(r.log.eta_d_log, tt, 'previous');
e = sqrt(sum((r.g - r.gd).^2, 2));
fprintf('N34 H | %s | first %.4f second %.4f both %.4f | after 0 20 40 60 s %s | yaw %s | largest %.1f mm turn %.1f mm | limit %.2f s |\n', nm, ...
    est(5:7), est(13:15), Kh, sprintf('%.4f ', est([5:7 9:11]), est([5:7 10:12]), est([5:7 11:13]), est([5:7 12:14])), ...
    sprintf('%.2f ', y(:, 3) * 180 / pi), 1e3 * max(e(r.t >= 30)), 1e3 * max(e(r.t >= 140 & r.t < 180)), ...
    0.01 * sum(max(abs(v(tt >= 30, 1:2)), [], 2) >= pi / 6 - 1e-6));
fprintf('N34 W | %s |%s\n', nm, sprintf(' %.4f %.4f %.4f %.4f;', z'));
end

function q = fly(f, c, S, Kh, stop, meas)
%FLY  Circle with the horizon of the schedule S [s, ms], linear in between, new value at every position sample.
t = (0:round(stop / 0.008))' * 0.008;
v = S(1, 2) * ones(size(t));
if size(S, 1) > 1, v = interp1([S(:, 1); stop + 1], [S(:, 2); S(end, 2)], t); end
assignin('base', 'n34_tau', [t, v / 1000]);
turn(0, c.b);
lg = {'eta_d_log', 'p2_mon_log'};  if meas, lg = [lg, {'eta_log', 'f_i_log', 'p2_Fcmd_log'}]; end
[R, M] = pa_configs(f, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, 'PayloadWind', 0.5, 'OnDiverge', 'flag', ...
    'Quiet', true, 'PredDelay', true, 'Only', {'g_psens'}, 'Cond', 'Test 4', 'L', c.L, 'MP', c.mp, 'DoHarm', [0 1], 'TauPred', 0, ...
    'TauPrev', 0, 'Stop', stop, 'P2PredScale', [1 1 1 1 + Kh], 'KeepLog', lg);
turn(0, [0; 0; 0]);
try, Simulink.sdi.clear; catch, end
b = @(n) evalin('base', n);
assert(b('tau_prev') == 0 && b('tau_pred') == 0 && abs(b('w_traj') - c.sg) < 1e-12 && abs(max(b('do_w')) - c.sg) < 1e-12, 'n34: horizon or speed.');
q = struct('flag', flag(M.g_psens), 't', [], 'e', [], 'g', [], 'gd', [], 'tt', (0:0.01:stop)', 'th', [], 'lim', [], 'log', []);
if ~isempty(q.flag), return; end
r = R.g_psens;  q.t = r.t;  q.e = sqrt(sum((r.g - r.gd).^2, 2));  q.g = r.g;  q.gd = r.gd;
v = at(r.log.eta_d_log, q.tt, 'previous');  q.lim = max(abs(v(:, 1:2)), [], 2) >= pi / 6 - 1e-6;
v = at(r.log.p2_mon_log, q.tt, 'previous');  q.th = v(:, end) * 180 / pi;
if meas, q.log = r.log; end
end

function s = flag(m)
s = '';
if isfield(m, 'crashed') && m.crashed,       s = 'crash';
elseif isfield(m, 'diverged') && m.diverged, s = 'diverged';
elseif isfield(m, 'p2') && m.p2.phys_div,    s = 'phys_div';
elseif isfield(m, 'p2') && m.p2.num_flag,    s = 'num_flag';
end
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
assert(w.ok, 'n34: log missing (%s).', w.why);
[u, i] = unique(w.t, 'last');
v = interp1(u, w.v(i, :), t, how, 'extrap');
end

function insert_tau()
%INSERT_TAU  In memory only: the horizon of the predictor becomes tau_pred + n34_tau(t).
mdl = 'baseline1';
if ~bdIsLoaded(mdl), load_system(mdl); end
b = find_system(mdl, 'LookUnderMasks', 'all', 'MatchFilter', @Simulink.match.allVariants, 'Name', 'PP_tau');
assert(numel(b) == 1, 'n34: PP_tau found %d times.', numel(b));
p = get_param(b{1}, 'Parent');
delete_line(p, 'PP_tau/1', 'pred_fcn/7');
add_block('simulink/Sources/From Workspace', [p '/N34_tau'], 'VariableName', 'n34_tau', 'SampleTime', '8e-3', ...
    'Interpolate', 'off', 'OutputAfterFinalValue', 'Holding final value', 'Position', [40 440 140 470]);
add_block('simulink/Math Operations/Sum', [p '/N34_sum'], 'Inputs', '++', 'Position', [180 395 200 425]);
add_line(p, 'PP_tau/1', 'N34_sum/1');  add_line(p, 'N34_tau/1', 'N34_sum/2');  add_line(p, 'N34_sum/1', 'pred_fcn/7');
end

function turn(y, b)
%TURN  Heading 0 until 140 s, then to y [rad] within 20 s; the constant error b [rad] of roll and pitch stays fixed to the body. It enters
%      the attitude that the controller receives and the thrust vector that the position observer receives (as in n29_onboard).
assignin('base', 'n34_psi', [0 0; 140 0; 160 y; 700 y]);
assignin('base', 'n34_b', b);
c = cos(b);  s = sin(b);  B = [c(2) 0 s(2); 0 1 0; -s(2) 0 c(2)] * [1 0 0; 0 c(1) -s(1); 0 s(1) c(1)];
t = [0, 140:0.05:160, 700]';  a = interp1([0 140 160 700], [0 0 y y], t);  V = zeros(3, 3, numel(t));
for i = 1:numel(t), Z = [cos(a(i)) -sin(a(i)) 0; sin(a(i)) cos(a(i)) 0; 0 0 1];  V(:, :, i) = Z * B * Z'; end
assignin('base', 'n34_R', struct('time', t, 'signals', struct('values', V, 'dimensions', [3 3])));
end

function insert_yaw()
%INSERT_YAW  In memory only: heading reference from n34_psi, error of the measured attitude n34_b, thrust vector turned by n34_R.
mdl = 'baseline1';
if ~bdIsLoaded(mdl), load_system(mdl); end
F = {'LookUnderMasks', 'all', 'MatchFilter', @Simulink.match.allVariants};
turn(0, [0; 0; 0]);
o = find_system(mdl, F{:}, 'BlockType', 'Constant', 'Name', 'psi_d');  assert(numel(o) == 1, 'n34: heading.');
p = get_param(o{1}, 'Parent');  h = get_param(o{1}, 'PortHandles');  l = get_param(h.Outport, 'Line');  d = get_param(l, 'DstPortHandle');
delete_line(l);
add_block('simulink/Sources/From Workspace', [p '/N34_psi'], 'VariableName', 'n34_psi', 'SampleTime', '0', 'Interpolate', 'on', ...
    'OutputAfterFinalValue', 'Holding final value', 'ZeroCross', 'off');
g = get_param([p '/N34_psi'], 'PortHandles');
for i = 1:numel(d), add_line(p, g.Outport, d(i)); end
delete_block(o{1});
o = find_system(mdl, F{:}, 'Name', 'V_eta_d');  assert(numel(o) == 1, 'n34: attitude signal.');
ch = get_param(o{1}, 'Parent');
delete_line(ch, 'V_eta_d/1', 'o_eta_c/1');
add_block('simulink/Math Operations/Bias', [ch '/N34_b'], 'Bias', 'n34_b');
add_line(ch, 'V_eta_d/1', 'N34_b/1');  add_line(ch, 'N34_b/1', 'o_eta_c/1');
po = [mdl '/Position_Observers'];
delete_line(po, 'F_F_act/1', 'DO_12/4');
add_block('simulink/Sources/From Workspace', [po '/N34_R'], 'VariableName', 'n34_R', 'SampleTime', '8e-3', 'Interpolate', 'off', ...
    'OutputAfterFinalValue', 'Holding final value');
add_block('simulink/Math Operations/Product', [po '/N34_x'], 'Inputs', '**', 'Multiplication', 'Matrix(*)');
add_line(po, 'N34_R/1', 'N34_x/1');  add_line(po, 'F_F_act/1', 'N34_x/2');  add_line(po, 'N34_x/1', 'DO_12/4');
end
