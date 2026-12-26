function n20_speed(g, shard, nsh, only)
%N20_SPEED  The horizon of the payload prediction on the circle at two other speeds, 40 development segments of s40.txt.
%
%   n20_speed(1, 3, 6)         % speed 1 (1.0 rad/s) or 2 (2.0 rad/s), shard 3 of 6
%   n20_speed(1, 3, 6, 1)      % the first segment only (test)
%
%  Same call as part 2 of n14_pair (column g_psens, nominal P2, 0.5 kg, 1.0 m, DoHarm [0 1]). 'drag' adds 1 + 0.5 on the wind
%  feed-forward. Without it: none, 82 ms, rule and a sweep; with it: rule, rule + 30, middle of rule and balance, balance, top.
%  Writes results/n20/n20_g<g>_<shard>.mat after every flight and resumes from it.
W = {'Circle 1.0', 1.0, [0 82 416 340 500 580], [416 446 455 493 531]          % condition, rad/s, horizons [ms]
     'Circle 2.0', 2.0, [0 82 207 165 250 290], [207 237 228 249 270]};
w = W{g, 2};
J = [zeros(6, 1), W{g, 3}'; ones(5, 1), W{g, 4}'];                              % drag, horizon
s = strsplit(strtrim(strrep(fileread(fullfile(repo_root(), 'rerun', 's40.txt')), sprintf('\r'), '')), sprintf('\n'))';
assert(numel(s) == 40, 'n20: segment list.');
s = s(shard:nsh:end);
if nargin > 3, s = s(1:min(only, numel(s))); end
out = fullfile(repo_root(), 'results', 'n20');
if ~exist(out, 'dir'), mkdir(out); end
fn = fullfile(out, sprintf('n20_g%d_%02d.mat', g, shard));
V = nan(numel(s), size(J, 1));  F = repmat({''}, size(V));  done = false(size(V));
if exist(fn, 'file') == 2, Z = load(fn); V = Z.V; F = Z.F; done = Z.done; end
for i = 1:numel(s)
    for k = find(~done(i, :))
        tc = tic;
        x = {};
        if J(k, 1), x = {'P2PredScale', [1 1 1 1.5]}; end
        [~, M] = pa_configs(s{i}, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, ...
            'PayloadWind', 0.5, 'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'Only', {'g_psens'}, ...
            'Cond', W{g, 1}, 'L', 1.0, 'MP', 0.5, 'DoHarm', [0 1], 'TauPred', J(k, 2) / 1000, 'TauPrev', 0, x{:});
        try, Simulink.sdi.clear; catch, end
        b = @(v) evalin('base', v);
        assert(b('tau_prev') == 0 && abs(b('tau_pred') - J(k, 2) / 1000) < 1e-12, 'n20:horizon', 'the horizon was not set');
        assert(abs(b('w_traj') - w) < 1e-12 && abs(b('payload_sigma') - w) < 1e-12 && abs(max(b('do_w')) - w) < 1e-12, ...
            'n20:speed', 'the speed or the frequency of the observer was not set');
        m = M.g_psens;                                      % validity as in n6_horizon_choice
        if isfield(m, 'crashed') && m.crashed,          F{i, k} = 'crash';
        elseif isfield(m, 'diverged') && m.diverged,    F{i, k} = 'diverged';
        elseif isfield(m, 'p2') && m.p2.phys_div,       F{i, k} = 'phys_div';
        elseif isfield(m, 'p2') && m.p2.num_flag,       F{i, k} = 'num_flag';
        else, V(i, k) = m.mean;
        end
        done(i, k) = true;
        save(fn, 's', 'J', 'V', 'F', 'done', 'w', 'g', 'shard', 'nsh');
        fprintf('N20 | %.1f | %s | drag %d | pred %3d | %.6f | %s | (%.0f s)\n', w, s{i}(6:end-4), J(k, 1), J(k, 2), V(i, k), F{i, k}, toc(tc));
    end
end
end
