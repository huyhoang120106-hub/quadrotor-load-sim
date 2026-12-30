function n33_limit(g, shard, nsh, only)
%N33_LIMIT  Payload, speed and wind: is the wind up to which the vehicle holds its path given by the static balance of forces?
%
%   n33_limit(1, 1, 3)      % condition 1..12, shard 1 of 3 of the segments of swindy.txt
%   n33_limit(1, 1, 3, 1)   % the first segment only (test)
%
%  Limits for the wind speed w:  k_Q (1 + K) w^2 + (m_Q + m_L) a = (m_Q + m_L) g tan(theta),  a = 0.8 m sigma^2 (0 in hover).
%    theta = 24 deg (80 % of the tilt limit): largest mean wind, as in core/p2_umax.m;  theta = 30 deg: largest gust.
%  Conditions 1 to 9: circle, payloads 0.25, 0.50, 0.65 kg at 1.0, 1.575 and 2.0 rad/s; 10 to 12: hover with the same payloads. Cable 1 m.
%  Controller with the wind feed-forward times 1.5, sensor noise. Circle: flight 1 without prediction, 2 at the middle of rule and balance.
%  Hover: without prediction. Printed: mean wind (t >= 140 s), largest wind from 30 s, mean error (t >= 140 s), largest deviation
%  from the path from 100 s, largest cable angle and time at the tilt limit from 100 s.
Z = {'Circle 1.0', 1.0,   0.25, 826;  'Circle 1.0', 1.0,   0.50, 455;  'Circle 1.0', 1.0,   0.65, 366
     'Test 4',     1.575, 0.25, 487;  'Test 4',     1.575, 0.50, 290;  'Test 4',     1.575, 0.65, 240
     'Circle 2.0', 2.0,   0.25, 356;  'Circle 2.0', 2.0,   0.50, 228;  'Circle 2.0', 2.0,   0.65, 192
     'Hover',      0,     0.25, 0;    'Hover',      0,     0.50, 0;    'Hover',      0,     0.65, 0};
c = struct('cond', Z{g, 1}, 'sg', Z{g, 2}, 'mp', Z{g, 3}, 'mid', Z{g, 4});
a = 0.8 * c.sg^2;  M = 1.121 + c.mp;  lim = @(th) sqrt(M * (9.81 * tan(th * pi / 180) - a) / (0.04 * 1.5));
assert(abs(lim(24) - p2_umax(0.5, c.mp, a)) < 1e-6, 'n33: limit of the mean wind.');
s = strsplit(strtrim(strrep(fileread(fullfile(repo_root(), 'rerun', 'swindy.txt')), sprintf('\r'), '')), sprintf('\n'))';
assert(numel(s) == 46, 'n33: segment list.');  s = s(shard:nsh:end);
if nargin > 3, s = s(1:min(only, numel(s))); end
for i = 1:numel(s)
    S = load(s{i});  t = S.t(:);  w = double(S.w_true(:, 1:2));  v = sqrt(sum(w.^2, 2));
    U = norm(mean(w(t >= 140, :)));  G = max(v(t >= 30 & t <= 200));  tau = [0 c.mid];
    for k = 1:1 + (c.sg > 0)
        tc = tic;  q = fly(s{i}, c, tau(k) / 1000);
        fprintf('N33 C | %.2f | %.3f | %s | %d | pred %3d | U %.3f of %.3f | gust %.3f of %.3f | %.3f | %.2f | %.2f | %.2f | %s | (%.0f s)\n', ...
            c.mp, c.sg, s{i}(6:end-4), k, tau(k), U, lim(24), G, lim(30), 1e3 * q.err, q.dev, q.th, q.lim, q.flag, toc(tc));
    end
end
end

function q = fly(file, c, tau)
q = struct('flag', '', 'err', NaN, 'dev', NaN, 'th', NaN, 'lim', NaN);
if c.sg == 0
    evalc('evalin(''base'', ''init_MOBADC_params'')');  o = op_set('Hover');
    im = {'DoWAxis', im_oracle_axis(o.traj_type, o.traj_par, o.w_traj, 1.0)};
else, im = {'DoHarm', [0 1]};
end
[R, M] = pa_configs(file, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, 'PayloadWind', 0.5, ...
    'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'Only', {'g_psens'}, 'Cond', c.cond, 'L', 1.0, 'MP', c.mp, im{:}, ...
    'TauPred', tau, 'TauPrev', 0, 'Stop', 200, 'P2PredScale', [1 1 1 1.5], 'KeepLog', {'eta_d_log', 'p2_mon_log'});
try, Simulink.sdi.clear; catch, end
assert(abs(evalin('base', 'tau_pred') - tau) < 1e-12 && evalin('base', 'tau_prev') == 0, 'n33: horizon.');
if c.sg > 0, assert(abs(evalin('base', 'w_traj') - c.sg) < 1e-12, 'n33: speed.'); end
m = M.g_psens;                                              % validity as in n31_tuning
if isfield(m, 'crashed') && m.crashed,       q.flag = 'crash';
elseif isfield(m, 'diverged') && m.diverged, q.flag = 'diverged';
elseif isfield(m, 'p2') && m.p2.phys_div,    q.flag = 'phys_div';
elseif isfield(m, 'p2') && m.p2.num_flag,    q.flag = 'num_flag';
else, q.err = m.mean;
end
if ~isempty(q.flag), return; end
r = R.g_psens;  k = r.t >= 100;  q.dev = 1e3 * max(sqrt(sum((r.g(k, :) - r.gd(k, :)).^2, 2)));
t = (100:0.01:200)';  v = at(r.log.p2_mon_log, t);  q.th = max(v(:, end)) * 180 / pi;
v = at(r.log.eta_d_log, t);  q.lim = 0.01 * sum(max(abs(v(:, 1:2)), [], 2) >= pi / 6 - 1e-6);
end

function v = at(w, t)
assert(w.ok, 'n33: log missing (%s).', w.why);
[u, i] = unique(w.t, 'last');
v = interp1(u, w.v(i, :), t, 'previous', 'extrap');
end
