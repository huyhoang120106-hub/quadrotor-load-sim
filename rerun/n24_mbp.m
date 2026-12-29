function n24_mbp(grp, shard, nsh, only)
%N24_MBP  The open-loop pendulum model (MBP) on all development segments: hover, circle, and the decay of its error.
%
%   n24_mbp(1, 2, 6)             % group 1, shard 2 of 6
%   n24_mbp(1, 2, 6, 1)          % the first flight only (test)
%
%  Group 1: hover, 43 segments (s40hover.txt): MBP driven by the commanded acceleration ('cmd'), by the accelerometer
%           ('meas'), and by an accelerometer with a horizontal bias of 0.17 m/s^2 of random direction per segment ('bias').
%  Group 2: circle, 40 segments (s40.txt): cmd with the model force 0, 100, 200, 240, 260 ms ahead; meas 0, 200, 290 ms;
%           bias 290 ms.
%  Group 3: hover, constant wind of 0 or 6.7 m/s, no noise, one gust of 3 m/s (4 s) at 160 s: cmd, cmd with the horizontal
%           correction of the payload observer switched off ('cmd0'), meas. Decay time of the error of the model force.
%  Printed: mean position error over 140 to 200 s [m]; RMS of the horizontal difference model - plant and of the plant
%  force [N] over the same time; the difference, the position error and the share of the tilt clamp in windows of 10 s.
%  Writes results/n24/ after every flight and resumes from it.
J = cell(0, 4);                                          % wind, condition, controller, horizon of the model force [ms]
if grp == 1
    s = lines_of('s40hover.txt');  assert(numel(s) == 43, 'n24: segment list.');
    for f = s(shard:nsh:end)', for c = {'cmd', 'meas', 'bias'}, J = [J; {f{1}, 'Hover', c{1}, 0}]; end, end %#ok<AGROW>
elseif grp == 2
    s = lines_of('s40.txt');  assert(numel(s) == 40, 'n24: segment list.');
    K = {'cmd', 0; 'cmd', 100; 'cmd', 200; 'cmd', 240; 'cmd', 260; 'meas', 0; 'meas', 200; 'meas', 290; 'bias', 290};
    for f = s(shard:nsh:end)', for k = 1:size(K, 1), J = [J; {f{1}, 'Test 4', K{k, :}}]; end, end %#ok<AGROW>
elseif grp == 3
    for u = {'gust 0', 'gust 6.7'}, for c = {'cmd', 'cmd0', 'meas'}, J = [J; {u{1}, 'Hover', c{1}, 0}]; end, end %#ok<AGROW>
    J = J(shard:nsh:end, :);
else
    error('n24: group 1..3.');
end
if nargin > 3, J = J(1:min(only, size(J, 1)), :); end
out = fullfile(repo_root(), 'results', 'n24');
if ~exist(out, 'dir'), mkdir(out); end
fn = fullfile(out, sprintf('n24_%d_%02d.mat', grp, shard));
res = cell(size(J, 1), 1);
if exist(fn, 'file') == 2, Z = load(fn); res = Z.res; end
for k = 1:size(J, 1)
    if ~isempty(res{k}), continue; end
    tc = tic;
    r = fly(J{k, :});  res{k} = r;
    save(fn, 'J', 'res', 'grp', 'shard', 'nsh');
    nm = J{k, 1};  if strncmp(nm, 'wind_', 5), nm = nm(6:end-4); end
    fprintf('N24 | %d | %s | %-6s | %-4s | %3d | err %.6f | dF %.4f | F %.4f | end %.1f | tau %.2f %.5f %.5f | %s (%.0f s)\n', ...
        grp, nm, J{k, 2:4}, r.err, r.dF, r.F, r.tend, r.tau, r.flag, toc(tc));
    fprintf('N24w | %s | %-6s | %-4s | %3d | dF%s | e%s | cl%s\n', nm, J{k, 2:4}, sprintf(' %.4f', r.wd), ...
        sprintf(' %.2f', 1000 * r.we), sprintf(' %.3f', r.wc));
end
end

function r = fly(wind, cond, ctrl, tm)
r = struct('err', NaN, 'dF', NaN, 'F', NaN, 'tend', NaN, 'tau', nan(1, 3), 'wd', nan(1, 20), 'we', nan(1, 20), ...
    'wc', nan(1, 20), 'flag', '');
circle = strcmp(cond, 'Test 4');  q = strsplit(wind, ' ');  gust = strcmp(q{1}, 'gust');
f = wind;  x = {};
if gust, f = wind_file(str2double(q{2}));  x = {'P2SensorNoise', false}; end
if circle
    im = {'DoHarm', [0 1]};  tau = 0.29;
else
    evalc('evalin(''base'', ''init_MOBADC_params'')');
    C = op_set('Hover');
    im = {'DoWAxis', im_oracle_axis(C.traj_type, C.traj_par, C.w_traj, 1.0)};  tau = 0;
end
acc = 'meas';
switch ctrl
    case 'cmd',  acc = 'cmd';
    case 'cmd0', acc = 'cmd';  x = [x, {'LAxis', [1e-9 1e-9 0.10]}];
    case 'bias', x = [x, {'P2AccBias', 0.17, 'P2AccBiasAxes', 'xy'}];
end
[R, M] = pa_configs(f, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, 'PayloadWind', 0.5, ...
    'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'Only', {'g_psens'}, 'Cond', cond, 'L', 1.0, 'MP', 0.5, ...
    im{:}, 'TauPred', tau, 'TauPrev', 0, 'P2M3', true, 'P2M3TauMs', tm, 'P2M3Acc', acc, x{:}, ...
    'KeepLog', {'dmf_true_log', 'p2_m3_log', 'eta_d_log'});
try, Simulink.sdi.clear; catch, end
m = M.g_psens;
if isfield(m, 'crashed') && m.crashed, r.flag = ['crash ' strrep(m.crash_msg(1:min(end, 160)), newline, ' ')];  return; end
if m.diverged, r.flag = 'diverged';
elseif isfield(m, 'p2') && m.p2.phys_div, r.flag = 'phys_div';
elseif isfield(m, 'p2') && m.p2.num_flag, r.flag = 'num_flag';
else, r.err = m.mean;
end
g = R.g_psens.log;
r.tend = g.dmf_true_log.t(end);
t = (0:0.01:min(200, r.tend) - 0.01)';
D = at(g.dmf_true_log, t);  E = at(g.eta_d_log, t);  X = at(g.p2_m3_log, t);
cl = max(abs(E(:, 1:2)), [], 2) >= pi/6 - 1e-6;
Y = X(:, 3:4);  n = round(tm / 10);                      % the force is tm ms ahead: compare at the time it is meant for
if n > 0, Y = [Y(ones(n, 1), :); Y(1:end-n, :)]; end
d = Y - D(:, 1:2);  s = t >= 140;
if any(s) && isempty(r.flag), r.dF = rms2(d(s, :));  r.F = rms2(D(s, 1:2)); end
p = R.g_psens.g - R.g_psens.gd;  tp = R.g_psens.t;  p = sqrt(sum(p.^2, 2));
for i = 1:20
    k = t >= 10 * i - 10 & t < 10 * i;
    if any(k), r.wd(i) = rms2(d(k, :));  r.wc(i) = mean(cl(k)); end
    k = tp >= 10 * i - 10 & tp < 10 * i;
    if any(k), r.we(i) = mean(p(k)); end
end
if gust                                                  % half the span of the difference in windows of 2 s, 8 to 28 s after
    c = 168:187;  a = nan(size(c));                      % the start of the gust, and the exponential fitted to it
    for i = 1:numel(c), k = t >= c(i) - 1 & t < c(i) + 1;  a(i) = (max(d(k, 1)) - min(d(k, 1))) / 2; end
    b = polyfit(c - c(1), log(a), 1);  r.tau = [-1 / b(1), a(1), a(end)];
end
end

function y = rms2(d)
y = sqrt(mean(sum(d.^2, 2)));
end

function v = at(w, t)
assert(w.ok, 'n24: log missing (%s).', w.why);
[tu, i] = unique(w.t, 'last');
v = interp1(tu, w.v(i, :), t, 'previous', 'extrap');
end

function s = lines_of(f)
s = strsplit(strtrim(strrep(fileread(fullfile(repo_root(), 'rerun', f)), sprintf('\r'), '')), sprintf('\n'))';
end

function f = wind_file(U)
%WIND_FILE  Wind along x: U plus one 1-cos gust of 3 m/s and 4 s at 160 s.
S = struct();  stop = 200;
S.fs = 20;  S.plant_fs = 20;  S.t = (0:0.05:stop + 1)';  S.t_plant = S.t;
u = S.t - 160;  w = zeros(numel(S.t), 3);  w(:, 1) = U;
k = u > 0 & u < 4;  w(k, 1) = w(k, 1) + 1.5 * (1 - cos(2 * pi * u(k) / 4));
S.w_true = w;  S.w_meas = w;  S.w_plant = w;
S.sensor_noise = 0;  S.sensor_bias = 0;  S.source = 'synthetic';  S.wind_type = 0;  S.index = 0;  S.seed = 0;
S.mean_dir_deg = 0;  S.rotated = 0;  S.duration_s = stop + 1;
S.tau_ms = 150;  S.window_s = 30;  S.t_valid_from = 30;  S.skill_check = 0;           % the wind prediction is not used
S.t_pred = S.t(S.t >= 30 - 1e-9);  S.w_hat = zeros(numel(S.t_pred), 3);  S.w_hat(:, 1) = U;
f = fullfile(tempdir, 'n24wind_i0001.mat');
save(f, '-struct', 'S');
end
