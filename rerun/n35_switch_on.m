function n35_switch_on(shard, nsh, runs, only)
%N35_SWITCH_ON  How the stored values of N34 are switched on at the next flight: at once, or the horizon raised when the observer has settled.
%
%   n35_switch_on(1, 15, 1:4)       % shard 1 of 15 of rerun/n34_values.txt (number in s36.txt, record of the later flight, Kh, horizon [ms])
%   n35_switch_on(1, 15, [2 5 6])
%
%  Circle, 0.50 kg, 1.0 m, 300 s, the attitude error of the record as in N34. At 30 s the model changes in one step from the wind force
%  of its observer to the measured wind feed-forward.
%  Runs: 1 neither parameter; 2 Kh and horizon from the start; 3 Kh from the start, horizon raised from 0 between 110 and 120 s;
%  4 as 3, between 60 and 70 s; 5 as 1 and 6 as 2, but the change from the observer to the feed-forward faded over 30 to 40 s.
%  Printed: largest deviation [mm] over 30-50, 50-110, 110-200, 200-300 s, its time over 30-300 s, mean
%  error over 200-300 s [mm], largest cable angle [deg] and time at the tilt limit [s] from 30 s.
c = struct('sg', 1.575, 'mp', 0.50, 'L', 1.0);
z = textscan(fileread(fullfile(repo_root(), 'rerun', 'n34_values.txt')), '%f %s %f %f');
assert(numel(z{1}) == 30, 'n35: values.');
I = shard:nsh:30;
if nargin > 3, I = I(1:min(only, numel(I))); end
insert_tau();  insert_yaw();  insert_fade();
for k = I
    a = 2 * pi * mod(0.6180339887 * z{1}(k), 1);  c.b = pi / 180 * [cos(a); sin(a); 0];
    f = fullfile('seg600', ['wind_' z{2}{k} '.mat']);  Kh = z{3}(k);  h = z{4}(k);
    d = load(f);  w = d.w_true;  t = (0:size(w, 1) - 1)' * 0.05;  v = sqrt(sum(w(:, 1:2).^2, 2));
    fprintf('N35 W | %s | mean %.2f largest %.2f |\n', z{2}{k}, mean(v(t >= 200 & t < 300)), max(v(t >= 30 & t < 300)));
    S = {[0 0], [0 h], [0 0; 110 0; 120 h], [0 0; 60 0; 70 h], [0 0], [0 h]};  K = [0 Kh Kh Kh 0 Kh];
    for j = runs
        if j < 5, assignin('base', 'n35_a', [0 1; 700 1]); else, assignin('base', 'n35_a', [0 0; 30 0; 40 1; 700 1]); end
        q = fly(f, c, S{j}, K(j), 300, false);
        if ~isempty(q.flag), fprintf('N35 F | %s | %d | %s |\n', z{2}{k}, j, q.flag);  continue; end
        o = zeros(1, 4);  E = [30 50 110 200 300];
        for i = 1:4, o(i) = 1e3 * max(q.e(q.t >= E(i) & q.t < E(i + 1))); end
        m = q.e .* (q.t >= 30);  [~, n] = max(m);
        fprintf('N35 F | %s | %d |  | %.2f %.2f %.2f %.2f | %.2f | %.4f | %.2f %.2f |\n', z{2}{k}, j, o, q.t(n), 1e3 * mean(q.e(q.t >= 200)), ...
            max(q.th(q.tt >= 30)), 0.01 * sum(q.lim(q.tt >= 30)));
    end
end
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
assert(b('tau_prev') == 0 && b('tau_pred') == 0 && abs(b('w_traj') - c.sg) < 1e-12 && abs(max(b('do_w')) - c.sg) < 1e-12, 'n35: horizon or speed.');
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

function v = at(w, t, how)
assert(w.ok, 'n35: log missing (%s).', w.why);
[u, i] = unique(w.t, 'last');
v = interp1(u, w.v(i, :), t, how, 'extrap');
end

function insert_tau()
%INSERT_TAU  In memory only: the horizon of the predictor becomes tau_pred + n34_tau(t).
mdl = 'baseline1';
if ~bdIsLoaded(mdl), load_system(mdl); end
b = find_system(mdl, 'LookUnderMasks', 'all', 'MatchFilter', @Simulink.match.allVariants, 'Name', 'PP_tau');
assert(numel(b) == 1, 'n35: PP_tau found %d times.', numel(b));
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
o = find_system(mdl, F{:}, 'BlockType', 'Constant', 'Name', 'psi_d');  assert(numel(o) == 1, 'n35: heading.');
p = get_param(o{1}, 'Parent');  h = get_param(o{1}, 'PortHandles');  l = get_param(h.Outport, 'Line');  d = get_param(l, 'DstPortHandle');
delete_line(l);
add_block('simulink/Sources/From Workspace', [p '/N34_psi'], 'VariableName', 'n34_psi', 'SampleTime', '0', 'Interpolate', 'on', ...
    'OutputAfterFinalValue', 'Holding final value', 'ZeroCross', 'off');
g = get_param([p '/N34_psi'], 'PortHandles');
for i = 1:numel(d), add_line(p, g.Outport, d(i)); end
delete_block(o{1});
o = find_system(mdl, F{:}, 'Name', 'V_eta_d');  assert(numel(o) == 1, 'n35: attitude signal.');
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

function insert_fade()
%INSERT_FADE  In memory only: wind force = observer + n35_a (feed-forward - observer) after the switch of the model; n35_a = 1: unchanged.
assignin('base', 'n35_a', [0 1; 700 1]);
po = 'baseline1/Position_Observers';
delete_line(po, 'WD_Switch/1', 'P2_CMPW_Sel/1');
add_block('simulink/Sources/From Workspace', [po '/N35_a'], 'VariableName', 'n35_a', 'SampleTime', '0', 'Interpolate', 'on', ...
    'OutputAfterFinalValue', 'Holding final value', 'ZeroCross', 'off');
add_block('simulink/Math Operations/Sum', [po '/N35_d'], 'Inputs', '+-');
add_block('simulink/Math Operations/Product', [po '/N35_p'], 'Inputs', '2');
add_block('simulink/Math Operations/Sum', [po '/N35_o'], 'Inputs', '++');
add_line(po, 'WD_Switch/1', 'N35_d/1');  add_line(po, 'ESO_Out/1', 'N35_d/2');
add_line(po, 'N35_a/1', 'N35_p/1');      add_line(po, 'N35_d/1', 'N35_p/2');
add_line(po, 'ESO_Out/1', 'N35_o/1');    add_line(po, 'N35_p/1', 'N35_o/2');  add_line(po, 'N35_o/1', 'P2_CMPW_Sel/1');
end
