function n28_hover_mode(shard, nsh, only)
%N28_HOVER_MODE  Decay rate of the hover for payloads, cables, damping ratios and horizons that were not flown before.
%
%   n28_hover_mode(3, 24)          % shard 3 of 24
%   n28_hover_mode(3, 24, 1)       % the first case only (test)
%
%  Test of the condition on the observer's harmonic at the pendulum frequency. Method of n8_stability: two flights of 700 s
%  without noise and without wind, one with a pulse of 1 m/s for 1 s at 5 s; decay rate of their difference in windows of 20 s.
%  PAW, 12 configurations, 8 horizons. Writes results/n28/ after every case and resumes from it.
C = [0.80 1.00 0.05; 0.60 0.75 0.05; 0.35 0.35 0.05; 0.45 0.75 0.05; 0.30 0.50 0.05; 0.55 1.25 0.05
     0.80 1.50 0.05; 0.80 2.00 0.05; 0.50 1.00 0.02; 0.50 1.00 0.10; 0.25 0.50 0.02; 0.65 0.50 0.10];     % m_L, L, zeta_s
J = struct('mp', {}, 'L', {}, 'z', {}, 'tau', {});
for i = 1:size(C, 1), for tau = [0 80 140 200 260 320 400 500]
    J(end+1) = struct('mp', C(i, 1), 'L', C(i, 2), 'z', C(i, 3), 'tau', tau); %#ok<AGROW>
end, end
J = J(shard:nsh:end);
if nargin > 2, J = J(1:min(only, end)); end
out = fullfile(repo_root(), 'results', 'n28');
if ~exist(out, 'dir'), mkdir(out); end
fn = fullfile(out, sprintf('n28_%02d.mat', shard));
res = cell(numel(J), 1);
if exist(fn, 'file') == 2, Z = load(fn); res = Z.res; end
for k = 1:numel(J)
    if ~isempty(res{k}), continue; end
    tc = tic;  c = J(k);
    r = struct('lambda', NaN, 'half', [NaN NaN], 'tw', [], 'rms', [], 'pre', NaN, 'err', NaN, 'flag', '');
    b = fly(c, 1);  a = fly(c, 0);
    r.flag = [b.flag, repmat([' ref:' a.flag], 1, ~isempty(a.flag))];  r.err = a.err;
    if ~isempty(a.t) && ~isempty(b.t)
        d = sqrt(sum((b.g - a.g).^2, 2));  r.pre = max(d(b.t < 4.9));
        [r.lambda, r.half, r.tw, r.rms] = decay(b.t, d, 20);
    end
    q = r.rms;  if isempty(q), q = NaN; end
    fprintf(['N28 | %.2f kg %.2f m | zeta %.2f | tau %3.0f | lambda %+.5f (%+.5f %+.5f) | pre %.1e | rms %.1e end %.1e | ' ...
        'err %.5f | %s (%.0f s)\n'], c.mp, c.L, c.z, c.tau, r.lambda, r.half, r.pre, q(1), q(end), r.err, r.flag, toc(tc));
    res{k} = r;
    save(fn, 'J', 'res', 'shard', 'nsh');
end
end

function o = fly(c, kind)
%FLY  One hover flight; kind 1 with the pulse. o.t is empty when the solver stopped.
o = struct('t', [], 'g', [], 'err', NaN, 'flag', '');
f = wind_file(kind);
evalc('evalin(''base'', ''init_MOBADC_params'')');
C = op_set('Hover');
im = {'DoWAxis', im_oracle_axis(C.traj_type, C.traj_par, C.w_traj, c.L)};
[R, M] = pa_configs(f, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, 'PayloadWind', 0.5, ...
    'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'P2SensorNoise', false, 'Only', {'g_psens'}, 'Cond', 'Hover', ...
    'L', c.L, 'MP', c.mp, im{:}, 'TauPred', c.tau / 1000, 'TauPrev', 0, 'Stop', 700, 'TStat', 350, ...
    'P2PredScale', [1 1 1 1.5], 'P2ZetaS', c.z);
try, Simulink.sdi.clear; catch, end
assert(abs(evalin('base', 'tau_pred') - c.tau / 1000) < 1e-12, 'n28:horizon', 'the horizon was not set');
p = evalin('base', 'p2_prm');                            % [m_Q m_L L g zeta_s K K_w U_ref]
assert(max(abs(p([2 3 5]) - [c.mp; c.L; c.z])) < 1e-12, 'n28:plant', 'payload, cable or damping was not set');
m = M.g_psens;
if isfield(m, 'crashed') && m.crashed, o.flag = ['crash ' strrep(m.crash_msg(1:min(end, 120)), newline, ' ')];  return; end
if m.diverged, o.flag = 'diverged';
elseif isfield(m, 'p2') && m.p2.phys_div, o.flag = 'phys_div';
elseif isfield(m, 'p2') && m.p2.num_flag, o.flag = 'num_flag';
end
o.t = R.g_psens.t;  o.g = R.g_psens.g;  o.err = m.mean;
end

function [lam, half, tw, q] = decay(t, d, win)
%DECAY  RMS of d over windows of win seconds after the pulse; slopes of its logarithm (as in n8_stability).
w = floor((t - 6) / win) + 1;
nw = floor((t(end) - 6) / win);
ok = w >= 1 & w <= nw;
q = sqrt(accumarray(w(ok), d(ok).^2, [nw 1]) ./ accumarray(w(ok), 1, [nw 1]));
tw = 6 + ((1:nw)' - 0.5) * win;
bad = find(~(q > 1e-9 & q < 0.03), 1);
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

function f = wind_file(kind)
%WIND_FILE  No wind; kind 1 with the pulse. Format of the exported segments.
S = struct();
S.fs = 20;  S.plant_fs = 20;  S.t = (0:0.05:701)';  S.t_plant = S.t;
w = zeros(numel(S.t), 3);
if kind == 1, k = S.t > 4.99 & S.t < 5.99;  w(k, 1:2) = 1; end
S.w_true = w;  S.w_meas = w;  S.w_plant = w;
S.sensor_noise = 0;  S.sensor_bias = 0;  S.source = 'synthetic';  S.wind_type = 0;  S.index = 0;  S.seed = 0;
S.mean_dir_deg = 0;  S.rotated = 0;  S.duration_s = 701;
S.tau_ms = 150;  S.window_s = 30;  S.t_valid_from = 30;  S.skill_check = 0;           % the wind prediction is not used
S.t_pred = S.t(S.t >= 30 - 1e-9);  S.w_hat = zeros(numel(S.t_pred), 3);
f = fullfile(tempdir, sprintf('n28wind_i%04d.mat', 1 + kind));
save(f, '-struct', 'S');
end
