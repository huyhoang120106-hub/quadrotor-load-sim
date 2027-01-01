function n41_wrong_drag(shard, nsh, only)
%N41_WRONG_DRAG  Wind force of the controller 30 % too low or too high: is it repaired by the ratio identified in hover?
%
%   n41_wrong_drag(1, 31)       % shard 1 of 31 of the 600 s records of s36.txt that exist in seg600/
%   n41_wrong_drag(1, 31, 1)    % first record of the shard only
%
%  Payload 0.50 kg, cable 1 m, drag ratio 0.5. The controller multiplies its drag coefficient of the airframe by s = 0.7 or 1.3; the plant
%  keeps the true one. Records, attitude error of 1 deg (fixed to the body) and sensor noise as in n37_one_payload.m.
%   H  hover with Kh = 0, turn by 180 deg, two means of one minute: Kh. The right total needs (1 + Kh) s = 1.5.
%   V  200 s of the record of another day, hover (no prediction) and circle (294 ms); factor of the feed-forward:
%      1 exact, without payload drag (1)   2 exact, with it (1.5)   3 s   4 1.5 s (ratio taken as 0.5)   5 (1 + Kh) s
s = strsplit(strtrim(strrep(fileread(fullfile(repo_root(), 'rerun', 's36.txt')), sprintf('\r'), '')), sprintf('\n'))';
assert(numel(s) == 36, 'n41: segment list.');
Q = find(cellfun(@(x) exist(fullfile('seg600', x), 'file') == 2, s))';  n = numel(Q);
assert(n == 31, 'n41: %d records.', n);
I = shard:nsh:n;
if nargin > 2, I = I(1:min(only, numel(I))); end
insert_yaw();
cond = {'Hover', 'Test 4'};
for k = I
    q = Q(k);  nm = s{q}(6:end-4);  f = fullfile('seg600', s{q});  u = s{Q(mod(k + 14, n) + 1)};  w = fullfile('seg600', u);
    a = 2 * pi * mod(0.6180339887 * q, 1);  b = pi / 180 * [cos(a); sin(a); 0];
    S = load(w);  t = S.t(:);  v = double(S.w_true(:, 1:2));  U = norm(mean(v(t >= 140 & t <= 200, :)));  G = max(sqrt(sum(v(t >= 30 & t <= 200, :).^2, 2)));
    for j = 1:2, for x = [1 1.5], show(nm, u, cond{j}, 1, NaN, x, U, G, fly(w, cond{j}, b, x)); end, end
    for c = [0.7 1.3]
        [Kh, why] = hover(f, nm, b, c);
        for j = 1:2
            for x = [c, 1.5 * c, (1 + Kh) * c]
                if isnan(x), fprintf('N41 V | %s | %s | %s | %.1f | not identified: %s |\n', nm, u(6:end-4), cond{j}, c, why);  continue; end
                show(nm, u, cond{j}, c, Kh, x, U, G, fly(w, cond{j}, b, x));
            end
        end
    end
end
end

function show(nm, u, cond, c, Kh, x, U, G, q)
fprintf('N41 V | %s | %s | %s | %.1f | Kh %.4f | %.4f | U %.3f | gust %.3f | %.4f | %.2f | %.2f | %s |\n', ...
    nm, u(6:end-4), cond, c, Kh, x, U, G, 1e3 * q.err, q.dev, q.lim, q.flag);      % mean from 140 s, largest from 100 s [mm], s at the limit
end

function [Kh, why] = hover(f, nm, b, c)
%HOVER  One flight of 300 s with a turn of 180 deg; the drag ratio from the two means.
Kh = NaN;  turn(pi, b);
evalc('evalin(''base'', ''init_MOBADC_params'')');  o = op_set('Hover');
[R, M] = pa_configs(f, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, 'PayloadWind', 0.5, 'OnDiverge', 'flag', ...
    'Quiet', true, 'PredDelay', true, 'Only', {'g_psens'}, 'Cond', 'Hover', 'L', 1.0, 'MP', 0.5, ...
    'DoWAxis', im_oracle_axis(o.traj_type, o.traj_par, o.w_traj, 1.0), 'TauPred', 0, 'TauPrev', 0, 'Stop', 300, 'P2PredScale', [1 1 1 c]);
turn(0, [0; 0; 0]);
try, Simulink.sdi.clear; catch, end
why = flag(M.g_psens);
if ~isempty(why), fprintf('N41 H | %s | %.1f | %s |\n', nm, c, why);  return; end
r = R.g_psens;  z = zeros(15, 4);
for k = 1:15, j = r.t >= 20 * k - 20 & r.t < 20 * k;  z(k, :) = [mean(r.dmh(j, 1:2)), mean(r.dh(j, 1:2))]; end    % estimate, feed-forward [N]
est = @(w) dot(mean(z(w, 1:2), 1), mean(z(w, 3:4), 1)) / sum(mean(z(w, 3:4), 1).^2);
Kh = est([5:7, 13:15]);
fprintf('N41 H | %s | %.1f | first %.4f second %.4f both %.4f | total %.4f |\n', nm, c, est(5:7), est(13:15), Kh, (1 + Kh) * c);
end

function q = fly(file, cond, b, x)
q = struct('flag', '', 'err', NaN, 'dev', NaN, 'lim', NaN);
turn(0, b);
if strcmp(cond, 'Hover')
    evalc('evalin(''base'', ''init_MOBADC_params'')');  o = op_set('Hover');
    im = {'DoWAxis', im_oracle_axis(o.traj_type, o.traj_par, o.w_traj, 1.0)};  tau = 0;
else, im = {'DoHarm', [0 1]};  tau = 0.294;
end
[R, M] = pa_configs(file, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, 'PayloadWind', 0.5, ...
    'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'Only', {'g_psens'}, 'Cond', cond, 'L', 1.0, 'MP', 0.5, im{:}, ...
    'TauPred', tau, 'TauPrev', 0, 'Stop', 200, 'P2PredScale', [1 1 1 x], 'KeepLog', {'eta_d_log'});
turn(0, [0; 0; 0]);
try, Simulink.sdi.clear; catch, end
assert(abs(evalin('base', 'tau_pred') - tau) < 1e-12 && evalin('base', 'tau_prev') == 0, 'n41: horizon.');
p = evalin('base', 'p2_prm');  g = evalin('base', 'p2_prm_w');
assert(abs(g(1) / p(7) - x) < 1e-12 && p(6) == 0.5, 'n41: factor of the feed-forward.');
q.flag = flag(M.g_psens);
if ~isempty(q.flag), return; end
r = R.g_psens;  e = sqrt(sum((r.g - r.gd).^2, 2));
q.err = mean(e(r.t >= 140));  q.dev = 1e3 * max(e(r.t >= 100));
v = at(r.log.eta_d_log, (100:0.01:200)', 'previous');  q.lim = 0.01 * sum(max(abs(v(:, 1:2)), [], 2) >= pi / 6 - 1e-6);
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
assert(w.ok, 'n41: log missing (%s).', w.why);
[u, i] = unique(w.t, 'last');
v = interp1(u, w.v(i, :), t, how, 'extrap');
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
o = find_system(mdl, F{:}, 'BlockType', 'Constant', 'Name', 'psi_d');  assert(numel(o) == 1, 'n41: heading.');
p = get_param(o{1}, 'Parent');  h = get_param(o{1}, 'PortHandles');  l = get_param(h.Outport, 'Line');  d = get_param(l, 'DstPortHandle');
delete_line(l);
add_block('simulink/Sources/From Workspace', [p '/N34_psi'], 'VariableName', 'n34_psi', 'SampleTime', '0', 'Interpolate', 'on', ...
    'OutputAfterFinalValue', 'Holding final value', 'ZeroCross', 'off');
g = get_param([p '/N34_psi'], 'PortHandles');
for i = 1:numel(d), add_line(p, g.Outport, d(i)); end
delete_block(o{1});
o = find_system(mdl, F{:}, 'Name', 'V_eta_d');  assert(numel(o) == 1, 'n41: attitude signal.');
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
