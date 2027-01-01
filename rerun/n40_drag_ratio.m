function n40_drag_ratio(list, shard, nsh, only)
%N40_DRAG_RATIO  Error reduction by the payload-drag term for payloads that catch less or more wind.
%
%   n40_drag_ratio('s40', 1, 10)          % shard 1 of 10 of the 40 circle segments (prediction 290 ms)
%   n40_drag_ratio('s40hover', 1, 11)     % shard 1 of 11 of the 43 hover segments (no prediction)
%   n40_drag_ratio('s40', 1, 10, 1)       % its first segment only (test)
%
%  Payload 0.50 kg, cable 1 m, 200 s, sensor noise. Plant with the drag ratio K = 0.1, 0.25, 0.5, 1.0. Factor of the feed-forward:
%  1 (no payload drag), 1 + K (right ratio), 1.5 (ratio taken as 0.5).
%  Printed: K, factor, mean wind (t >= 140 s), largest wind from 30 s, mean error (t >= 140 s), largest deviation and time at the tilt limit
%  from 100 s, share of time at the limit as in the development tables.
V = [0.1 1; 0.1 1.1; 0.1 1.5; 0.25 1; 0.25 1.25; 0.25 1.5; 0.5 1; 0.5 1.5; 1 1; 1 2; 1 1.5];
s = strsplit(strtrim(strrep(fileread(fullfile(repo_root(), 'rerun', [list '.txt'])), sprintf('\r'), '')), sprintf('\n'))';
assert(numel(s) == 40 + 3 * strcmp(list, 's40hover'), 'n40: segment list.');  s = s(shard:nsh:end);
if nargin > 3, s = s(1:min(only, numel(s))); end
for i = 1:numel(s)
    S = load(s{i});  t = S.t(:);  w = double(S.w_true(:, 1:2));  v = sqrt(sum(w.^2, 2));
    U = norm(mean(w(t >= 140, :)));  G = max(v(t >= 30 & t <= 200));
    for k = 1:size(V, 1)
        tc = tic;  q = fly(s{i}, strcmp(list, 's40hover'), V(k, 1), V(k, 2));
        fprintf('N40 C | %s | %s | %.2f | %.2f | U %.3f | gust %.3f | %.4f | %.2f | %.2f | %.5f | %s | (%.0f s)\n', ...
            list, s{i}(6:end-4), V(k, 1), V(k, 2), U, G, 1e3 * q.err, q.dev, q.lim, q.sat, q.flag, toc(tc));
    end
end
end

function q = fly(file, hov, K, x)
q = struct('flag', '', 'err', NaN, 'dev', NaN, 'lim', NaN, 'sat', NaN);
if hov
    evalc('evalin(''base'', ''init_MOBADC_params'')');  o = op_set('Hover');
    im = {'DoWAxis', im_oracle_axis(o.traj_type, o.traj_par, o.w_traj, 1.0)};  cond = 'Hover';  tau = 0;
else, im = {'DoHarm', [0 1]};  cond = 'Test 4';  tau = 0.29;
end
[R, M] = pa_configs(file, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, 'PayloadWind', K, ...
    'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'Only', {'g_psens'}, 'Cond', cond, 'L', 1.0, 'MP', 0.5, im{:}, ...
    'TauPred', tau, 'TauPrev', 0, 'P2PredScale', [1 1 1 x], 'KeepLog', {'eta_d_log'});
try, Simulink.sdi.clear; catch, end
assert(abs(evalin('base', 'tau_pred') - tau) < 1e-12 && evalin('base', 'tau_prev') == 0, 'n40: horizon.');
p = evalin('base', 'p2_prm');  g = evalin('base', 'p2_prm_w');
assert(abs(g(1) / p(7) - x) < 1e-12 && abs(p(6) - K) < 1e-12, 'n40: drag of the plant or factor of the feed-forward.');
m = M.g_psens;
if isfield(m, 'crashed') && m.crashed,       q.flag = 'crash';
elseif isfield(m, 'diverged') && m.diverged, q.flag = 'diverged';
elseif isfield(m, 'p2') && m.p2.phys_div,    q.flag = 'phys_div';
elseif isfield(m, 'p2') && m.p2.num_flag,    q.flag = 'num_flag';
end
if ~isempty(q.flag), return; end
q.err = m.mean;  q.sat = m.p2.tilt_sat_frac_stat;
r = R.g_psens;  e = sqrt(sum((r.g - r.gd).^2, 2));  q.dev = 1e3 * max(e(r.t >= 100));
w = r.log.eta_d_log;  assert(w.ok, 'n40: log missing (%s).', w.why);
[u, i] = unique(w.t, 'last');  v = interp1(u, w.v(i, :), (100:0.01:200)', 'previous', 'extrap');
q.lim = 0.01 * sum(max(abs(v(:, 1:2)), [], 2) >= pi / 6 - 1e-6);
end
