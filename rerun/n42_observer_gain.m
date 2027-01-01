function n42_observer_gain(part, shard, nsh, only)
%N42_OBSERVER_GAIN  The comparisons of the paper with the gain of the disturbance observer times 1, 3, 10 and 30.
%
%   n42_observer_gain('hover', 1, 10)        % shard 1 of 10 of the 43 hover segments (no prediction; without and with payload drag)
%   n42_observer_gain('circle', 1, 13)       % shard 1 of 13 of the 40 circle segments (W; PA and PAW at 290 ms)
%   n42_observer_gain('decay', 1, 8)         % shard 1 of 8 of the 44 cases without noise (decay rate, method of n8_stability)
%   n42_observer_gain('hover', 1, 10, 1)     % the first segment or case only (test)
%
%  Payload 0.50 kg, cable 1 m and drag ratio 0.5 unless printed otherwise. Nothing but the gain of the observer is changed.
%  Printed for recorded wind: gain factor, controller, mean error (t >= 140 s), largest deviation and time at the tilt limit from 100 s,
%  share of time at the limit as in the development tables.
GN = [1 3 10 30];
if strcmp(part, 'decay'), decay_cases(shard, nsh, nargin > 3, GN); return; end
hov = strcmp(part, 'hover');  list = 's40';  CT = {'W', 'PA', 'PAW'};
if hov, list = 's40hover';  CT = {'W', 'PAW'}; end
s = strsplit(strtrim(strrep(fileread(fullfile(repo_root(), 'rerun', [list '.txt'])), sprintf('\r'), '')), sprintf('\n'))';
assert(numel(s) == 40 + 3 * hov, 'n42: segment list.');  s = s(shard:nsh:end);
if nargin > 3, s = s(1:min(only, numel(s))); end
for i = 1:numel(s)
    for g = GN, for k = 1:numel(CT)
        tc = tic;  q = fly(s{i}, hov, g, CT{k});
        fprintf('N42 C | %s | %s | %g | %s | %.4f | %.2f | %.2f | %.5f | %s | (%.0f s)\n', list, s{i}(6:end-4), g, CT{k}, ...
            1e3 * q.err, q.dev, q.lim, q.sat, q.flag, toc(tc));
    end, end
end
end

function q = fly(file, hov, g, ct)
q = struct('flag', '', 'err', NaN, 'dev', NaN, 'lim', NaN, 'sat', NaN);
if hov, cond = 'Hover';  tau = 0;  else, cond = 'Test 4';  tau = 0.29 * ~strcmp(ct, 'W'); end
im = internal_model(cond, 1.0);  x = 1 + 0.5 * strcmp(ct, 'PAW');
[R, M] = pa_configs(file, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, 'PayloadWind', 0.5, ...
    'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'Only', {'g_psens'}, 'Cond', cond, 'L', 1.0, 'MP', 0.5, im{:}, ...
    'LAxis', g * [0.10 0.08 0.10], 'TauPred', tau, 'TauPrev', 0, 'P2PredScale', [1 1 1 x], 'KeepLog', {'eta_d_log'});
try, Simulink.sdi.clear; catch, end
assert(abs(evalin('base', 'tau_pred') - tau) < 1e-12 && evalin('base', 'tau_prev') == 0, 'n42: horizon.');
p = evalin('base', 'p2_prm');  w = evalin('base', 'p2_prm_w');
assert(abs(w(1) / p(7) - x) < 1e-12 && abs(p(6) - 0.5) < 1e-12, 'n42: drag of the plant or factor of the feed-forward.');
check_gain(im, g);
m = M.g_psens;
if isfield(m, 'crashed') && m.crashed,       q.flag = 'crash';
elseif isfield(m, 'diverged') && m.diverged, q.flag = 'diverged';
elseif isfield(m, 'p2') && m.p2.phys_div,    q.flag = 'phys_div';
elseif isfield(m, 'p2') && m.p2.num_flag,    q.flag = 'num_flag';
end
if ~isempty(q.flag), return; end
q.err = m.mean;  q.sat = m.p2.tilt_sat_frac_stat;
r = R.g_psens;  e = sqrt(sum((r.g - r.gd).^2, 2));  q.dev = 1e3 * max(e(r.t >= 100));
w = r.log.eta_d_log;  assert(w.ok, 'n42: log missing (%s).', w.why);
[u, i] = unique(w.t, 'last');  v = interp1(u, w.v(i, :), (100:0.01:200)', 'previous', 'extrap');
q.lim = 0.01 * sum(max(abs(v(:, 1:2)), [], 2) >= pi / 6 - 1e-6);
end

function im = internal_model(cond, L)
if strcmp(cond, 'Test 4'), im = {'DoHarm', [0 1]};  return; end
evalc('evalin(''base'', ''init_MOBADC_params'')');  o = op_set(cond);
im = {'DoWAxis', im_oracle_axis(o.traj_type, o.traj_par, o.w_traj, L)};
end

function check_gain(im, g)
%CHECK_GAIN  The gain matrix used by the model is g times the one built with the published gain.
if strcmp(im{1}, 'DoHarm'), [~, ~, l] = build_do_matrices(evalin('base', 'payload_sigma'), im{2}, [0.10 0.08 0.10]);
else, [~, ~, l] = build_do_matrices(im{2}, [0.10 0.08 0.10]); end
d = evalin('base', 'l_gain') - g * l;
assert(max(abs(d(:))) < 1e-12 && max(abs(l(:))) > 0.05, 'n42: gain of the observer.');
end

function decay_cases(shard, nsh, test, GN)
J = struct('cond', {}, 'mp', {}, 'L', {}, 'U', {}, 'ctrl', {}, 'delay', {}, 'stop', {}, 'win', {}, 'g', {});
for g = GN
    w = 20 - 12 * (g > 1);
    for c = [0.5 1.0; 0.65 0.5; 0.25 1.0]', J(end+1) = struct('cond', 'Hover', 'mp', c(1), 'L', c(2), 'U', 0, 'ctrl', 'PAW', 'delay', 0, 'stop', 700, 'win', w, 'g', g); end %#ok<AGROW>
    for d = [20 40], J(end+1) = struct('cond', 'Hover', 'mp', 0.5, 'L', 1.0, 'U', 0, 'ctrl', 'PAW', 'delay', d, 'stop', 300, 'win', 8, 'g', g); end %#ok<AGROW>
    for U = [0 5], for k = {'W', 'PA', 'PAW'}
        J(end+1) = struct('cond', 'Test 4', 'mp', 0.5, 'L', 1.0, 'U', U, 'ctrl', k{1}, 'delay', 0, 'stop', 300, 'win', 8, 'g', g); %#ok<AGROW>
    end, end
end
J = J(shard:nsh:end);
if test, J = J(1); end
for c = J
    tc = tic;  rest = strcmp(c.cond, 'Hover');
    [t, b, gd, flag, er] = steady(c, 1);  a = gd;
    if ~rest && ~isempty(t)
        [ta, a, ~, f1, er] = steady(c, 0);  if ~isempty(f1), flag = [flag ' ref:' f1]; end %#ok<AGROW>
        if isempty(ta), a = []; end
    end
    lam = NaN;  half = [NaN NaN];  q = NaN;  pre = NaN;
    if ~isempty(t) && ~isempty(a)
        d = sqrt(sum((b - a).^2, 2));  pre = max(d(t < 4.9));  [lam, half, ~, q] = decay(t, d, c.win);
    end
    fprintf(['N42 L | %s | %.2f kg %.1f m | U %g | %s | delay %2d | %g | lambda %+.5f (%+.5f %+.5f) | pre %.1e | rms %.1e max %.1e end %.1e | ' ...
        'err %.5f | %s | (%.0f s)\n'], c.cond, c.mp, c.L, c.U, c.ctrl, c.delay, c.g, lam, half, pre, q(1), max(q), q(end), er, flag, toc(tc));
end
end

function [t, y, yd, flag, er] = steady(c, pulse)
%STEADY  One flight in constant wind without noise. t is empty when the solver stopped.
f = wind_file(c.U, pulse, c.stop);  im = internal_model(c.cond, c.L);
if c.delay > 0, insert_delay(); end
td = (0:round(1000 * (c.stop + 1)))';
assignin('base', 'n8_d', [td * 1e-3, min(c.delay, td)]);             % never more than the time elapsed
tau = 0.29 * (strcmp(c.cond, 'Test 4') && ~strcmp(c.ctrl, 'W'));
[R, M] = pa_configs(f, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, 'PayloadWind', 0.5, ...
    'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'P2SensorNoise', false, 'Only', {'g_psens'}, 'Cond', c.cond, ...
    'L', c.L, 'MP', c.mp, im{:}, 'LAxis', c.g * [0.10 0.08 0.10], 'TauPred', tau, 'TauPrev', 0, 'Stop', c.stop, ...
    'TStat', c.stop / 2, 'P2PredScale', [1 1 1 1 + 0.5 * strcmp(c.ctrl, 'PAW')]);
try, Simulink.sdi.clear; catch, end
assert(abs(evalin('base', 'tau_pred') - tau) < 1e-12, 'n42: horizon.');  check_gain(im, c.g);
m = M.g_psens;  flag = '';  t = [];  y = [];  yd = [];  er = NaN;
if isfield(m, 'crashed') && m.crashed, flag = ['crash ' strrep(m.crash_msg(1:min(end, 120)), newline, ' ')];  return; end
er = m.mean;
if m.diverged, flag = 'diverged';
elseif isfield(m, 'p2') && m.p2.phys_div, flag = 'phys_div';
elseif isfield(m, 'p2') && m.p2.num_flag, flag = 'num_flag';
end
t = R.g_psens.t;  y = R.g_psens.g;  yd = R.g_psens.gd;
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
f = fullfile(tempdir, sprintf('n42wind_i%04d.mat', 1 + pulse));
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
