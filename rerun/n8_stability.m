function n8_stability(job)
%N8_STABILITY  Decay rate of a small disturbance in the full Simulink model, no noise, constant wind.
%
%   n8_stability(5)               % job 1..37, see job_table
%
%  Every case is flown twice from the same initial state, without and with a wind pulse (1 m/s in x and y, 5 to 6 s, on
%  the vehicle, the payload and the sensor). d(t) = difference of the two positions; its RMS over windows of WIN seconds
%  follows exp(-lambda t) once the fast modes are gone. lambda is the least-squares slope of log RMS over the second half
%  of the windows with RMS between 1e-9 and 0.03 m: lambda > 0 stable, lambda < 0 unstable. The slopes of the two halves
%  of that range are printed as a check that one mode is left. In hover without wind the reference point is the state of
%  rest, so the flight without the pulse is not needed; its error before the pulse is printed instead.
%  Controllers: W = measured wind on the vehicle, no prediction (g_sens); PA = W + payload prediction (g_psens);
%  PAW = PA with the factor 1 + 0.5 on the wind feed-forward ('P2PredScale'). Delay [ms]: extra delay of the force command.
%  Writes results/n8/n8_j<job>.mat after every case and resumes from it.
J = job_table(job);
out = fullfile(repo_root(), 'results', 'n8');
if ~exist(out, 'dir'), mkdir(out); end
fn = fullfile(out, sprintf('n8_j%02d.mat', job));
n = numel(J);
res = repmat(struct('lambda', NaN, 'half', [NaN NaN], 'tw', [], 'rms', [], 'pre', NaN, 'err', NaN, 'flag', ''), n, 1);
done = false(n, 1);
if exist(fn, 'file') == 2, Z = load(fn); res = Z.res; done = Z.done; end
for k = 1:n
    if done(k), continue; end
    tc = tic;
    c = J(k);
    rest = strcmp(c.cond, 'Hover') && c.U == 0;
    [t, b, gd, f2, er] = fly(c, 1);
    r = struct('lambda', NaN, 'half', [NaN NaN], 'tw', [], 'rms', [], 'pre', NaN, 'err', er, 'flag', f2);
    if isempty(f2) || ~isempty(t)
        if rest
            a = gd;  f1 = '';
        else
            [ta, a, ~, f1, r.err] = fly(c, 0);
            if ~isempty(f1), r.flag = [r.flag ' ref:' f1]; end
            if isempty(ta), a = []; end
        end
        if ~isempty(a)
            d = sqrt(sum((b - a).^2, 2));
            r.pre = max(d(t < 4.9));
            [r.lambda, r.half, r.tw, r.rms] = decay(t, d, c.win);
        end
    end
    if isempty(t) && ~rest                               % stopped with the pulse: does it fly without?
        [ta, ~, ~, f1, r.err] = fly(c, 0);
        if isempty(ta), r.flag = [r.flag ' | without pulse: ' f1]; else, r.flag = [r.flag ' | without pulse: flies']; end
    end
    res(k) = r;  done(k) = true;
    save(fn, 'J', 'res', 'done', 'job');
    q = r.rms;  if isempty(q), q = NaN; end
    fprintf(['N8 %02d | %-12s | %.2f kg %.1f m | U %g | %-3s | tau %3.0f | delay %2d | lambda %+.5f (%+.5f %+.5f) | ' ...
        'pre %.1e | rms %.1e max %.1e end %.1e | err %.5f | %s (%.0f s)\n'], job, c.cond, c.mp, c.L, c.U, c.ctrl, ...
        1000 * c.tau, c.delay, r.lambda, r.half, r.pre, q(1), max(q), q(end), r.err, r.flag, toc(tc));
end
end

function J = job_table(job)
LV = [0.25 0.5; 0.25 1.0; 0.25 1.5; 0.5 0.5; 0.5 1.0; 0.5 1.5; 0.65 0.5; 0.65 1.0; 0.65 1.5];
MG = [44 50 52 34 45 49 29 42 47];                       % predicted largest extra delay in hover [ms]
J = struct('cond', {}, 'mp', {}, 'L', {}, 'U', {}, 'ctrl', {}, 'tau', {}, 'delay', {}, 'stop', {}, 'win', {});
    function add(cond, mp, L, U, ctrl, tau, delay, stop, win)
        J(end+1) = struct('cond', cond, 'mp', mp, 'L', L, 'U', U, 'ctrl', ctrl, 'tau', tau / 1000, 'delay', delay, ...
            'stop', stop, 'win', win);
    end
ABC = {'W', 'PA', 'PAW'};
if job <= 9                                              % hover, no wind: horizons, then the delay margin at horizon 0
    m = LV(job, 1);  L = LV(job, 2);
    for tau = [0 100 150 200 250 290 350 400], add('Hover', m, L, 0, 'PAW', tau, 0, 700, 20); end
    add('Hover', m, L, 0, 'PAW', 0, MG(job) - 4, 300, 10);
    add('Hover', m, L, 0, 'PAW', 0, MG(job) + 4, 100, 5);
elseif job == 10                                         % hover, 5 m/s
    add('Hover', 0.5, 1.0, 5, 'PAW', 0, 0, 500, 20);
    add('Hover', 0.5, 1.0, 5, 'PAW', 290, 0, 700, 20);
    add('Hover', 0.65, 0.5, 5, 'PAW', 290, 0, 700, 20);
    add('Hover', 0.65, 1.0, 5, 'PAW', 290, 0, 700, 20);
    add('Hover', 0.5, 0.5, 5, 'PAW', 290, 0, 700, 20);
elseif job == 11
    add('Hover', 0.5, 1.0, 0, 'W', 0, 0, 700, 20);
    add('Hover', 0.5, 1.0, 5, 'W', 0, 0, 500, 20);
    add('Hover', 0.5, 1.0, 8, 'W', 0, 0, 500, 20);
    add('Hover', 0.5, 1.0, 8, 'PAW', 0, 0, 500, 20);
    add('Hover', 0.5, 1.0, 8, 'PAW', 290, 0, 700, 20);
elseif job <= 14                                         % circle, nominal load
    U = [0 5 8];
    for i = 1:3, add('Test 4', 0.5, 1.0, U(job - 11), ABC{i}, 290 * (i > 1), 0, 300, 8); end
elseif job <= 22                                         % circle, the other levels, 5 m/s
    o = [1 2 3 4 6 7 8 9];  l = o(job - 14);  m = LV(l, 1);  L = LV(l, 2);
    for i = 1:3, add('Test 4', m, L, 5, ABC{i}, 290 * (i > 1), 0, 300, 8); end
    own = [0 480 0 330 0 260 0 240 0];                   % horizon of the sweep at this load
    if own(l) > 0, for i = 2:3, add('Test 4', m, L, 5, ABC{i}, own(l), 0, 300, 8); end, end
elseif job == 23                                         % circle, extra delay
    for i = 1:3, add('Test 4', 0.5, 1.0, 5, ABC{i}, 344 * (i > 1), 20, 300, 8); end
    for i = 1:3, add('Test 4', 0.5, 1.0, 5, ABC{i}, 290 * (i > 1), 56, 200, 8); end
    for i = 1:3, add('Test 4', 0.5, 1.0, 5, ABC{i}, 290 * (i > 1), 64, 120, 8); end
elseif job == 24
    for i = 1:3, add('Test 4', 0.5, 1.0, 0, ABC{i}, 290 * (i > 1), 40, 200, 8); end
    for i = 1:3, add('Test 4', 0.5, 1.0, 0, ABC{i}, 290 * (i > 1), 48, 120, 8); end
elseif job <= 27                                         % the other trajectories at their own horizons
    T = {'Fig8 off-res', 340; 'Square', 120; 'Multisine', 170};
    for U = [0 5]
        for i = 1:3, add(T{job - 24, 1}, 0.5, 1.0, U, ABC{i}, T{job - 24, 2} * (i > 1), 0, 500, 24); end
    end
elseif job <= 30                                         % circle: where the extra delay stops the flight, one controller each
    i = job - 27;
    for d = [48 56 64 72], add('Test 4', 0.5, 1.0, 0, ABC{i}, 290 * (i > 1), d, 200, 8); end
    add('Test 4', 0.5, 1.0, 5, ABC{i}, 290 * (i > 1), 64, 200, 8);
    for d = [48 56 64], add('Test 4', 0.5, 1.0, 8, ABC{i}, 290 * (i > 1), d, 200, 8); end
elseif job <= 34                                         % hover, no wind, horizon 0: extra delay in steps of 1 ms
    T = {0.5, 1.0, 42:48, 'PAW'; 0.65, 0.5, 26:32, 'PAW'; 0.5, 0.5, 31:37, 'PAW'; 0.5, 1.0, 42:48, 'W'};
    for d = T{job - 30, 3}, add('Hover', T{job - 30, 1}, T{job - 30, 2}, 0, T{job - 30, 4}, 0, d, 200, 10); end
elseif job <= 37                                         % internal model with the pendulum frequency, heavier loads
    T = [0.65 0.5; 0.5 0.5; 0.65 1.0];  m = T(job - 34, 1);  L = T(job - 34, 2);
    for U = [0 5]
        add('Multisine', m, L, U, 'W', 0, 0, 500, 24);    add('Multisine', m, L, U, 'PAW', 170, 0, 500, 24);
        add('Square', m, L, U, 'W', 0, 0, 500, 24);       add('Square', m, L, U, 'PAW', 120, 0, 500, 24);
    end
else
    error('n8: job 1..37.');
end
end

function [t, g, gd, flag, er] = fly(c, pulse)
%FLY  One flight. t is empty when the solver stopped.
f = wind_file(c.U, pulse, c.stop);
if strcmp(c.cond, 'Test 4')
    im = {'DoHarm', [0 1]};
else
    evalc('evalin(''base'', ''init_MOBADC_params'')');
    C = op_set(c.cond);
    im = {'DoWAxis', im_oracle_axis(C.traj_type, C.traj_par, C.w_traj, c.L)};
end
if c.delay > 0, insert_delay(); end
td = (0:round(1000 * (c.stop + 1)))';
assignin('base', 'n8_d', [td * 1e-3, min(c.delay, td)]);             % never more than the time elapsed
col = 'g_psens';  ps = {};
if strcmp(c.ctrl, 'W'), col = 'g_sens'; end
if strcmp(c.ctrl, 'PAW'), ps = {'P2PredScale', [1 1 1 1.5]}; end
[R, M] = pa_configs(f, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, 'PayloadWind', 0.5, ...
    'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'P2SensorNoise', false, 'Only', {col}, 'Cond', c.cond, ...
    'L', c.L, 'MP', c.mp, im{:}, 'TauPred', c.tau, 'TauPrev', 0, 'Stop', c.stop, 'TStat', c.stop / 2, ps{:});
try, Simulink.sdi.clear; catch, end
m = M.(col);  flag = '';  t = [];  g = [];  gd = [];  er = NaN;
if isfield(m, 'crashed') && m.crashed
    flag = ['crash ' m.crash_msg(1:min(end, 160))];
    return
end
er = m.mean;
if m.diverged, flag = 'diverged';
elseif isfield(m, 'p2') && m.p2.phys_div, flag = 'phys_div';
elseif isfield(m, 'p2') && m.p2.num_flag, flag = 'num_flag';
end
t = R.(col).t;  g = R.(col).g;  gd = R.(col).gd;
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
f = fullfile(tempdir, sprintf('n8wind_i%04d.mat', 1 + pulse));
save(f, '-struct', 'S');
end

function insert_delay()
%INSERT_DELAY  In memory only, once: V_Fcmd_d -> 1 ms hold -> delay n8_d -> o_Fcmd_c (the block of n7_varying_delay).
mdl = 'baseline1';
if ~bdIsLoaded(mdl), load_system(mdl); end
b = find_system(mdl, 'LookUnderMasks', 'all', 'MatchFilter', @Simulink.match.allVariants, 'Name', 'V_Fcmd_d');
assert(numel(b) == 1, 'n8: V_Fcmd_d found %d times.', numel(b));
ch = get_param(b{1}, 'Parent');
if getSimulinkBlockHandle([ch '/N8_delay']) > 0, return; end
delete_line(ch, 'V_Fcmd_d/1', 'o_Fcmd_c/1');
add_block('simulink/Discrete/Zero-Order Hold', [ch '/N8_hold'], 'SampleTime', '1e-3', 'Position', [1140 760 1170 790]);
add_block('simulink/Discrete/Delay', [ch '/N8_delay'], 'DelayLengthSource', 'Input port', 'DelayLengthUpperLimit', '100', ...
    'InitialCondition', '0', 'SampleTime', '1e-3', 'Position', [1200 755 1240 795]);
add_block('simulink/Sources/From Workspace', [ch '/N8_d'], 'VariableName', 'n8_d', 'SampleTime', '1e-3', ...
    'Interpolate', 'off', 'OutputAfterFinalValue', 'Holding final value', 'Position', [1140 720 1180 740]);
add_line(ch, 'V_Fcmd_d/1', 'N8_hold/1');  add_line(ch, 'N8_hold/1', 'N8_delay/1');
add_line(ch, 'N8_d/1', 'N8_delay/2');     add_line(ch, 'N8_delay/1', 'o_Fcmd_c/1');
end
