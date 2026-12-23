function n9_model_force(job)
%N9_MODEL_FORCE  Payload force of the open-loop pendulum model (MBP) against the force of the plant.
%
%   n9_model_force(1)            % job 1..10, see job_table
%
%  Controllers: W = measured wind on the vehicle, no prediction (g_sens); PA = W + payload prediction (g_psens);
%  MBP = the pendulum model on the payload channel ('P2M3'), driven by the commanded acceleration ('cmd') or by the
%  accelerometer ('meas'), its force taken tm ms ahead.
%  Jobs 1-2: circle, constant wind, no noise. Job 3: hover, 6.7 m/s with gusts, no noise. Jobs 4-8: the five recorded
%  segments with sensor noise, hover and circle (jobs 4 to 8 = segments 1 to 5).
%  Job 9: the single gusts of job 3 again, 160 s after the start (at 40 s the flight had not settled). Job 10: segment 2 in
%  hover in windows of 10 s: force difference, position error and share of the clamp.
%  Printed: mean position error [m]; RMS of the horizontal difference model - plant [N] and of the plant force [N];
%  fraction of time at the tilt clamp; for hover the force difference in windows (gusts) or at / after / away from the clamp.
J = job_table(job);
out = fullfile(repo_root(), 'results', 'n9');
if ~exist(out, 'dir'), mkdir(out); end
fn = fullfile(out, sprintf('n9_j%02d.mat', job));
res = cell(numel(J), 1);
if exist(fn, 'file') == 2, Z = load(fn); res = Z.res; end
for k = 1:numel(J)
    if ~isempty(res{k}), continue; end
    tc = tic;
    res{k} = fly(J(k));
    save(fn, 'J', 'res', 'job');
    r = res{k};
    fprintf(['N9 %02d | %-6s | %-9s | %-8s | tm %3d | err %.5f | dF %.4f | F %.4f | clamp %.4f | ' ...
        'parts%s | z %.3f | %s (%.0f s)\n'], job, J(k).cond, J(k).wind, J(k).ctrl, J(k).tm, r.err, r.dF, r.F, r.clamp, ...
        sprintf(' %.4f', r.parts), r.Fz, r.flag, toc(tc));
end
end

function J = job_table(job)
J = struct('cond', {}, 'wind', {}, 'ctrl', {}, 'tm', {});
    function add(cond, wind, ctrl, tm), J(end+1) = struct('cond', cond, 'wind', wind, 'ctrl', ctrl, 'tm', tm); end
if job <= 2
    w = {'const 0', 'const 5'};
    add('Test 4', w{job}, 'W', 0);  add('Test 4', w{job}, 'PA', 0);
    for tm = [0 100 200 240], add('Test 4', w{job}, 'MBP cmd', tm); end
    add('Test 4', w{job}, 'MBP meas', 0);
elseif job == 3
    for w = {'one 3', 'one 7', 'train 5', 'train 6', 'train 7'}
        for c = {'PA', 'MBP cmd', 'MBP meas'}, add('Hover', w{1}, c{1}, 0); end
    end
elseif job <= 8
    w = sprintf('seg %d', job - 3);
    for c = {'PA', 'MBP cmd', 'MBP meas'}, add('Hover', w, c{1}, 0); end
    for c = {'W', 'PA', 'MBP cmd'}, add('Test 4', w, c{1}, 0); end
elseif job == 9
    for w = {'late 0', 'late 3', 'late 7'}
        for c = {'PA', 'MBP cmd', 'MBP meas'}, add('Hover', w{1}, c{1}, 0); end
    end
elseif job == 10
    for c = {'PA', 'PAW', 'MBP cmd', 'MBP meas'}, add('Hover', 'run 2', c{1}, 0); end
else
    error('n9: job 1..10.');
end
end

function r = fly(c)
r = struct('err', NaN, 'dF', NaN, 'F', NaN, 'clamp', NaN, 'parts', NaN, 'Fz', NaN, 'flag', '');
circle = strcmp(c.cond, 'Test 4');
q = strsplit(c.wind, ' ');  x = str2double(q{2});
noise = {'P2SensorNoise', false};  gust = false;  e = [35 40 44 50 60 80];
switch q{1}
    case 'const',          stop = 240;  t0 = 200;  f = wind_file(x, 0, false, stop, 40);
    case {'one', 'train'}, stop = 80;   t0 = 40;   f = wind_file(6.7, x, strcmp(q{1}, 'train'), stop, 40);  gust = true;
    case 'late',           stop = 280;  t0 = 160;  f = wind_file(6.7, x, false, stop, 160);  gust = true;
                           e = [140 160 164 170 180 200 220 240 280];
    case 'run',            stop = 200;  t0 = 140;  [files, ~] = p2_fixed5('Quiet', true);  f = files{x};  noise = {};
                           gust = true;  e = 0:10:200;
    case 'seg',            stop = 200;  t0 = 140;  [files, ~] = p2_fixed5('Quiet', true);  f = files{x};  noise = {};
end
if circle
    im = {'DoHarm', [0 1]};  tau = 0.29;
else
    evalc('evalin(''base'', ''init_MOBADC_params'')');
    C = op_set('Hover');
    im = {'DoWAxis', im_oracle_axis(C.traj_type, C.traj_par, C.w_traj, 1.0)};  tau = 0;
end
col = 'g_psens';  m3 = {};
if strcmp(c.ctrl, 'W'), col = 'g_sens'; end
if strcmp(c.ctrl, 'PAW'), m3 = {'P2PredScale', [1 1 1 1.5]}; end
if strncmp(c.ctrl, 'MBP', 3), m3 = {'P2M3', true, 'P2M3TauMs', c.tm, 'P2M3Acc', c.ctrl(5:end)}; end
[R, M] = pa_configs(f, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, 'PayloadWind', 0.5, ...
    'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, noise{:}, 'Only', {col}, 'Cond', c.cond, 'L', 1.0, 'MP', 0.5, ...
    im{:}, 'TauPred', tau, 'TauPrev', 0, 'Stop', stop, 'TStat', t0, m3{:}, ...
    'KeepLog', {'dmf_true_log', 'p2_m3_log', 'eta_d_log'});
try, Simulink.sdi.clear; catch, end
m = M.(col);
if isfield(m, 'crashed') && m.crashed, r.flag = ['crash ' m.crash_msg(1:min(end, 160))];  return; end
r.err = m.mean;
if m.diverged, r.flag = 'diverged';
elseif isfield(m, 'p2') && m.p2.phys_div, r.flag = 'phys_div';
elseif isfield(m, 'p2') && m.p2.num_flag, r.flag = 'num_flag';
end
g = R.(col).log;
t = (0:0.01:stop - 0.01)';
D = at(g.dmf_true_log, t);  E = at(g.eta_d_log, t);
s = t >= t0;
r.F = rms2(D(s, 1:2));  r.Fz = mean(D(s, 3));
cl = max(abs(E(:, 1:2)), [], 2) >= pi/6 - 1e-6;
r.clamp = mean(cl(s));
if any(strcmp(q{1}, {'late', 'run'}))                     % position error [mm] and clamp [%] in the same windows
    p = R.(col).g - R.(col).gd;  tp = R.(col).t;
    w = @(y, tt) arrayfun(@(i) mean(y(tt >= e(i) & tt < e(i+1))), 1:numel(e) - 1);
    fprintf('N9 %s %s | windows from%s\n   err [mm]%s\n   clamp [%%]%s\n', c.wind, c.ctrl, sprintf(' %g', e(1:end-1)), ...
        sprintf(' %.1f', 1000 * w(sqrt(sum(p.^2, 2)), tp)), sprintf(' %.1f', 100 * w(double(cl), t)));
end
if ~strncmp(c.ctrl, 'MBP', 3), return; end
X = at(g.p2_m3_log, t);                                   % [theta_x theta_y force(3) a_z], force tm ms ahead
Y = X(:, 3:4);
n = round(c.tm / 10);
if n > 0, Y = [Y(ones(n, 1), :); Y(1:end-n, :)]; end      % compare with the plant force at the time it is meant for
d = Y - D(:, 1:2);
r.dF = rms2(d(s, :));
if gust
    r.parts = arrayfun(@(i) rms2(d(t >= e(i) & t < e(i+1), :)), 1:numel(e) - 1);
elseif ~circle                                            % at the clamp, up to 19 s after it, elsewhere
    last = -inf(size(t));  a = -inf;
    for i = 1:numel(t), if cl(i), a = t(i); end, last(i) = a; end
    after = ~cl & t - last <= 19;
    r.parts = [rms2(d(s & cl, :)), rms2(d(s & after, :)), rms2(d(s & ~cl & ~after, :))];
end
end

function y = rms2(d)
y = sqrt(mean(sum(d.^2, 2)));
end

function v = at(w, t)
%AT  A log on the grid t (last recorded value).
assert(w.ok, 'n9: log missing (%s).', w.why);
[tu, i] = unique(w.t, 'last');
v = interp1(tu, w.v(i, :), t, 'previous', 'extrap');
end

function f = wind_file(U, peak, train, stop, tg)
%WIND_FILE  Wind along x: U, plus 1-cos gusts of 4 s and the given peak, at tg or every 12 s from tg.
S = struct();
S.fs = 20;  S.plant_fs = 20;  S.t = (0:0.05:stop + 1)';  S.t_plant = S.t;
u = S.t - tg;
if train, u(u > 0) = mod(u(u > 0), 12); end
w = zeros(numel(S.t), 3);  w(:, 1) = U;
k = u > 0 & u < 4;  w(k, 1) = w(k, 1) + 0.5 * peak * (1 - cos(2 * pi * u(k) / 4));
S.w_true = w;  S.w_meas = w;  S.w_plant = w;
S.sensor_noise = 0;  S.sensor_bias = 0;  S.source = 'synthetic';  S.wind_type = 0;  S.index = 0;  S.seed = 0;
S.mean_dir_deg = 0;  S.rotated = 0;  S.duration_s = stop + 1;
S.tau_ms = 150;  S.window_s = 30;  S.t_valid_from = 30;  S.skill_check = 0;           % the wind prediction is not used
S.t_pred = S.t(S.t >= 30 - 1e-9);  S.w_hat = zeros(numel(S.t_pred), 3);  S.w_hat(:, 1) = U;
f = fullfile(tempdir, 'n9wind_i0001.mat');
save(f, '-struct', 'S');
end
