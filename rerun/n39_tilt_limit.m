function n39_tilt_limit(shard, nsh, only)
%N39_TILT_LIMIT  Do the comparisons depend on the limit of the commanded tilt (30 deg per axis)?
%
%   n39_tilt_limit(1, 23)       % shard 1 of 23 of the segments of swindy.txt
%   n39_tilt_limit(1, 23, 1)    % its first segment only (test)
%
%  Payload 0.50 kg, cable 1 m, circle at 1.575 rad/s and hover, 200 s, wind sensor and noise as in n33_limit.m.
%  The constant TILT_MAX of the block of the attitude reference is changed in memory, the model file is not touched.
%  Printed: limit, prediction [ms], factor of the feed-forward, mean wind (t >= 140 s), largest wind from 30 s, mean error (t >= 140 s),
%  largest deviation from 100 s, largest cable angle from 100 s, time at the limit from 100 s, largest commanded tilt in the whole run.
V = [0 25 290 1.5; 0 30 290 1.5; 0 35 290 1.5; 0 40 290 1.5; 0 45 290 1.5
     0 30 0 1;     0 30 290 1;   0 30 0 1.5;   0 45 0 1;     0 45 290 1;  0 45 0 1.5
     1 25 0 1.5;   1 30 0 1.5;   1 35 0 1.5;   1 40 0 1.5;   1 45 0 1.5;  1 30 0 1;  1 45 0 1];      % hover, limit, prediction, factor
s = strsplit(strtrim(strrep(fileread(fullfile(repo_root(), 'rerun', 'swindy.txt')), sprintf('\r'), '')), sprintf('\n'))';
assert(numel(s) == 46, 'n39: segment list.');  s = s(shard:nsh:end);
if nargin > 2, s = s(1:min(only, numel(s))); end
cond = {'Test 4', 'Hover'};
for i = 1:numel(s)
    S = load(s{i});  t = S.t(:);  w = double(S.w_true(:, 1:2));  v = sqrt(sum(w.^2, 2));
    U = norm(mean(w(t >= 140, :)));  G = max(v(t >= 30 & t <= 200));
    for k = 1:size(V, 1)
        tc = tic;  q = fly(s{i}, cond{V(k, 1) + 1}, V(k, 2), V(k, 3) / 1000, V(k, 4));
        fprintf('N39 C | %s | %s | %d | %d | %.1f | U %.3f | gust %.3f | %.4f | %.2f | %.2f | %.2f | %.3f | %s | (%.0f s)\n', ...
            cond{V(k, 1) + 1}, s{i}(6:end-4), V(k, 2), V(k, 3), V(k, 4), U, G, 1e3 * q.err, q.dev, q.th, q.lim, q.cmd, q.flag, toc(tc));
    end
end
end

function q = fly(file, cond, lim, tau, f)
q = struct('flag', '', 'err', NaN, 'dev', NaN, 'th', NaN, 'lim', NaN, 'cmd', NaN);
set_tilt(lim);
if strcmp(cond, 'Hover')
    evalc('evalin(''base'', ''init_MOBADC_params'')');  o = op_set('Hover');
    im = {'DoWAxis', im_oracle_axis(o.traj_type, o.traj_par, o.w_traj, 1.0)};
else, im = {'DoHarm', [0 1]};
end
[R, M] = pa_configs(file, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, 'PayloadWind', 0.5, ...
    'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'Only', {'g_psens'}, 'Cond', cond, 'L', 1.0, 'MP', 0.5, im{:}, ...
    'TauPred', tau, 'TauPrev', 0, 'Stop', 200, 'P2PredScale', [1 1 1 f], 'KeepLog', {'eta_d_log', 'p2_mon_log'});
try, Simulink.sdi.clear; catch, end
assert(abs(evalin('base', 'tau_pred') - tau) < 1e-12 && evalin('base', 'tau_prev') == 0, 'n39: horizon.');
m = M.g_psens;
if isfield(m, 'crashed') && m.crashed,       q.flag = 'crash';
elseif isfield(m, 'diverged') && m.diverged, q.flag = 'diverged';
elseif isfield(m, 'p2') && m.p2.phys_div,    q.flag = 'phys_div';
elseif isfield(m, 'p2') && m.p2.num_flag,    q.flag = 'num_flag';
else, q.err = m.mean;
end
if strcmp(q.flag, 'crash'), return; end
r = R.g_psens;  e = r.log.eta_d_log;
if e.ok
    q.cmd = max(max(abs(e.v(:, 1:2)))) * 180 / pi;
    assert(q.cmd <= lim + 1e-6, 'n39: commanded tilt %.3f above the limit %g.', q.cmd, lim);
end
if ~isempty(q.flag), return; end
k = r.t >= 100;  q.dev = 1e3 * max(sqrt(sum((r.g(k, :) - r.gd(k, :)).^2, 2)));
t = (100:0.01:200)';  v = at(r.log.p2_mon_log, t);  q.th = max(v(:, end)) * 180 / pi;
v = at(e, t);  q.lim = 0.01 * sum(max(abs(v(:, 1:2)), [], 2) >= lim * pi / 180 - 1e-6);
end

function set_tilt(lim)
%SET_TILT  The constant TILT_MAX [deg] in the block of the attitude reference, in memory only.
mdl = 'baseline1';
if ~bdIsLoaded(mdl), load_system(mdl); end
h = find(sfroot, '-isa', 'Stateflow.EMChart');
h = h(arrayfun(@(b) startsWith(b.Path, [mdl '/']) && ~isempty(regexp(b.Script, 'TILT_MAX\s*=', 'once')), h));
assert(~isempty(h), 'n39: block of the tilt limit not found.');
for i = 1:numel(h)
    s = regexprep(h(i).Script, 'TILT_MAX\s*=\s*[0-9.]+\*pi/180;', sprintf('TILT_MAX = %g*pi/180;', lim));
    assert(contains(s, sprintf('TILT_MAX = %g*pi/180;', lim)), 'n39: constant not written.');
    if ~strcmp(s, h(i).Script), h(i).Script = s; end
end
end

function v = at(w, t)
assert(w.ok, 'n39: log missing (%s).', w.why);
[u, i] = unique(w.t, 'last');
v = interp1(u, w.v(i, :), t, 'previous', 'extrap');
end
