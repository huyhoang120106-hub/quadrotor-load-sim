function n29_onboard(g, shard, nsh, only)
%N29_ONBOARD  Setting the horizon and the drag ratio from signals that a vehicle has on board. Development segments only.
%
%   n29_onboard(1, 3, 8)       % group 1..5 = payload configuration on the circle, shard 3 of 8 of the 40 segments of s40.txt
%   n29_onboard(6, 1, 4)       % group 6 = drag ratio in hover with a constant error of the attitude, 43 segments of s40hover.txt
%   n29_onboard(1, 1, 8, 1)    % the first segment only (test)
%
%  Circle (PAW: wind feed-forward times 1.5, sensor noise). For every segment five flights at the horizons 0, 150, middle - 30,
%  middle and middle + 30 ms, then more at the horizons that the first ones give by themselves:
%     two(0,150)  from the flights at 0 and 150 ms,   two(0,mid)  from the flights at 0 and at the middle,
%  and an eighth at  three  = the horizon from the flights at 0 and at two(0,150), which needs no computed horizon at all.
%  Rule: with P = component of the position along exp(i sigma t) divided by that of the reference (mean over whole laps),
%  1/P = a + b exp(i sigma tau) in the linear loop. Two flights give a and b, and the horizon is the one with the smallest
%  |1 - 1/(a + b exp(i sigma tau))| between 0 and 700 ms. Five laps of the first flight and the next five laps of the second one
%  are used, as if they had been flown one after the other. No payload mass, cable length or lag enters.
%  From the flight without prediction: ratio at sigma between the horizontal force that acts and the commanded one, per axis, over
%  the first five and over all 14 laps: 'att' commanded total thrust times measured tilt, 'true' thrust of the motors times
%  tilt, 'acc' vehicle mass times acceleration, which is 'true' plus the forces of payload and wind.
%  Hover: Khat = 0, plant with 0.5; the measured roll and pitch carry a constant error of 1 deg in a direction that changes
%  from segment to segment, flown with both signs, which is what a turn of the vehicle by 180 deg does to it. The controller
%  receives the wrong attitude and the position observer the thrust turned by the same error.
C = [ 0.25 1.0 487
      0.50 1.0 290
      0.65 1.0 240
      0.50 0.5 328
      0.50 1.5 253 ];                                      % payload [kg], cable [m], middle horizon [ms]
rd = @(f) strsplit(strtrim(strrep(fileread(fullfile(repo_root(), 'rerun', f)), sprintf('\r'), '')), sprintf('\n'))';
if g <= 5, s = rd('s40.txt'); assert(numel(s) == 40); else, s = rd('s40hover.txt'); assert(numel(s) == 43); end
i0 = (1:numel(s))';  s = s(shard:nsh:end);  i0 = i0(shard:nsh:end);
if nargin > 3, s = s(1:min(only, numel(s))); end
out = fullfile(repo_root(), 'results', 'n29');
if ~exist(out, 'dir'), mkdir(out); end
fn = fullfile(out, sprintf('n29_g%d_%02d.mat', g, shard));
D = cell(numel(s), 8);
if exist(fn, 'file') == 2, Z = load(fn); D = Z.D; end
for i = 1:numel(s)
    nm = s{i}(6:end-4);
    if g == 6
        a = 2.399963 * i0(i);  b = pi / 180 * [cos(a); sin(a); 0];     % golden angle
        for k = 1:2
            if isempty(D{i, k})
                tc = tic;  D{i, k} = hover(s{i}, b * (3 - 2 * k));  save(fn, 'D', 's', 'g');
                q = D{i, k};
                fprintf('N29 H | %s | sign %+d | dir %.3f | est %s | ff %s | clamp %.4f | err %.6f | %s | (%.0f s)\n', nm, 3 - 2 * k, a, ...
                    sprintf(' %.5f', q.a'), sprintf(' %.5f', q.b'), q.clamp, q.err, q.flag, toc(tc));
            end
        end
        continue
    end
    mid = C(g, 3);  tau = [0 150 mid-30 mid mid+30 NaN NaN NaN];
    for k = 1:8
        if k == 6, tau(k) = two(D{i, 1}, D{i, 2}, 0, 150); end
        if k == 7, tau(k) = two(D{i, 1}, D{i, 4}, 0, mid); end
        if k == 8, tau(k) = two(D{i, 1}, D{i, 6}, 0, D{i, 6}.tau); end
        if ~isempty(D{i, k}), continue; end
        tc = tic;
        if isnan(tau(k)), q = struct('flag', 'no horizon', 'err', NaN, 'P', nan(1, 14), 'e', nan(1, 14), 'H', []);
        else, q = circle(s{i}, C(g, 1), C(g, 2), tau(k) / 1000, k == 1); end
        q.tau = tau(k);  D{i, k} = q;
        save(fn, 'D', 's', 'g', 'C');
        fprintf('N29 C | %.2f | %.1f | %s | %d | pred %3.0f | %.6f | P %s | e %s | %s | (%.0f s)\n', C(g, 1), C(g, 2), nm, k, tau(k), q.err, ...
            sprintf('%.5f%+.5fi ', [real(q.P); imag(q.P)]), sprintf('%.2f ', 1e3 * q.e), q.flag, toc(tc));
        if ~isempty(q.H), fprintf('N29 L | %.2f | %.1f | %s |%s\n', C(g, 1), C(g, 2), nm, sprintf(' %.5f', q.H)); end
    end
end
end

function t = two(A, B, ta, tb)
%TWO  Horizon [ms] from two flights: laps 1 to 5 of the first and 6 to 10 of the second.
sg = 1.575;  t = NaN;
ya = 1 / mean(A.P(1:5));  yb = 1 / mean(B.P(6:10));
if ~isfinite(ya) || ~isfinite(yb) || tb == ta, return; end
E = @(ms) exp(1i * sg * ms / 1000);
b = (yb - ya) / (E(tb) - E(ta));  a = ya - b * E(ta);
T = 0:700;  [~, j] = min(abs(1 - 1 ./ (a + b * E(T))));
t = T(j);
end

function q = circle(file, mp, L, tau, meas)
q = struct('flag', '', 'err', NaN, 'P', nan(1, 14), 'e', nan(1, 14), 'H', []);
x = {};  if meas, x = {'KeepLog', {'eta_log', 'f_i_log', 'p2_f_log', 'p2_Fcmd_log', 'dmf_true_log', 'dlf_true_log'}}; end
bias([0; 0; 0]);
[R, M] = pa_configs(file, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, 'PayloadWind', 0.5, ...
    'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'Only', {'g_psens'}, 'Cond', 'Test 4', 'L', L, 'MP', mp, ...
    'DoHarm', [0 1], 'TauPred', tau, 'TauPrev', 0, 'Stop', 200, 'P2PredScale', [1 1 1 1.5], x{:});
[q.flag, q.err] = check(M.g_psens);
if strcmp(q.flag, 'crash'), return; end
sg = 1.575;  T = 2 * pi / sg;  n = 400;  t = (140 + (0:14 * n - 1) * T / n)';
r = R.g_psens;  p = interp1(r.t, r.g, t);  d = interp1(r.t, r.gd, t);
w = exp(-1i * sg * t);
lap = @(v) reshape(v, n, 14);
q.P = mean(lap((p(:, 1) + 1i * p(:, 2)) .* w)) ./ mean(lap((d(:, 1) + 1i * d(:, 2)) .* w));
q.e = mean(lap(sqrt(sum((p - d).^2, 2))));
if ~meas, return; end
at = @(f, how) interp(r.log.(f), t, how);
eta = at('eta_log', 'linear');  c = at('p2_Fcmd_log', 'previous');
z = @(f) [f .* (cos(eta(:, 1)) .* sin(eta(:, 2)) .* cos(eta(:, 3)) + sin(eta(:, 1)) .* sin(eta(:, 3))), ...
          f .* (cos(eta(:, 1)) .* sin(eta(:, 2)) .* sin(eta(:, 3)) - sin(eta(:, 1)) .* cos(eta(:, 3)))];
S = {z(sum(at('f_i_log', 'previous'), 2)), z(sum(at('p2_f_log', 'linear'), 2)), []};
D = at('dmf_true_log', 'linear') + at('dlf_true_log', 'linear');  S{3} = S{2} + D(:, 1:2);
for m = [5 14]                                            % laps
    k = 1:m * n;  h = @(v) sum(v(k, 1:2) .* w(k), 1);
    for j = 1:3, H = h(S{j}) ./ h(c);  q.H = [q.H, abs(H), -1e3 * angle(H) / sg]; end   % gain x y, lag x y [ms]
end
end

function q = hover(file, b)
q = struct('flag', '', 'err', NaN, 'a', nan(2, 3), 'b', nan(2, 3), 'clamp', NaN);
bias(b);
evalc('evalin(''base'', ''init_MOBADC_params'')');
o = op_set('Hover');
[R, M] = pa_configs(file, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, 'PayloadWind', 0.5, ...
    'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'Only', {'g_psens'}, 'Cond', 'Hover', 'L', 1.0, 'MP', 0.5, ...
    'DoWAxis', im_oracle_axis(o.traj_type, o.traj_par, o.w_traj, 1.0), 'TauPred', 0, 'TauPrev', 0);
bias([0; 0; 0]);
[q.flag, q.err] = check(M.g_psens);
if ~isempty(q.flag), return; end
r = R.g_psens;  E = [20 80 140 200];
for k = 1:3
    j = r.t >= E(k) & r.t < E(k + 1);
    q.a(:, k) = mean(r.dmh(j, 1:2))';  q.b(:, k) = mean(r.dh(j, 1:2))';     % estimate, feed-forward [N]
end
q.clamp = M.g_psens.p2.tilt_sat_frac_stat;
end

function [f, v] = check(m)
try, Simulink.sdi.clear; catch, end
f = '';  v = NaN;
if isfield(m, 'crashed') && m.crashed,       f = 'crash';
elseif isfield(m, 'diverged') && m.diverged, f = 'diverged';
elseif isfield(m, 'p2') && m.p2.phys_div,    f = 'phys_div';
elseif isfield(m, 'p2') && m.p2.num_flag,    f = 'num_flag';
else, v = m.mean;
end
end

function v = interp(w, t, how)
assert(w.ok, 'n29: log missing (%s).', w.why);
[u, i] = unique(w.t, 'last');
v = interp1(u, w.v(i, :), t, how, 'extrap');
end

function bias(b)
%BIAS  In memory only: a constant error [rad] of roll and pitch, in the attitude that the controller receives and in the thrust
%      vector that the position observer receives. Zero error: both signals are unchanged.
c = cos(b);  s = sin(b);
assignin('base', 'n29_att_bias', b);
assignin('base', 'n29_att_R', [c(2) 0 s(2); 0 1 0; -s(2) 0 c(2)] * [1 0 0; 0 c(1) -s(1); 0 s(1) c(1)]);
mdl = 'baseline1';
if ~bdIsLoaded(mdl), load_system(mdl); end
o = find_system(mdl, 'LookUnderMasks', 'all', 'Variants', 'AllVariants', 'Name', 'V_eta_d');
assert(numel(o) == 1, 'n29: attitude signal.');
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
