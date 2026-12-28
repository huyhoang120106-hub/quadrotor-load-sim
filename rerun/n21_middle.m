function n21_middle(g, shard, nsh, only)
%N21_MIDDLE  The horizon of the payload prediction at three further payloads, 40 development circle segments of s40.txt.
%
%   n21_middle(1, 3, 6)        % payload 1..3 of the table C, shard 3 of 6
%   n21_middle(4, 1, 1)        % controls: 0.25 and 0.50 kg at the middle horizon on five segments, values known from n18_forty
%   n21_middle(1, 3, 6, 1)     % the first segment only (test)
%
%  Same call as n18_forty (column g_psens, nominal P2, Test 4, cable 1.0 m, DoHarm [0 1]) with the 1 + 0.5 on the wind
%  feed-forward. Horizons in ms: rule + 30, middle of rule and balance, balance, and the same distance above the balance.
%  Writes results/n21/n21_g<g>_<shard>.mat after every flight and resumes from it.
C = [ 0.30 385 484                                         % payload [kg], rule, balance [ms]
      0.35 342 431
      0.40 309 382 ];
s = strsplit(strtrim(strrep(fileread(fullfile(repo_root(), 'rerun', 's40.txt')), sprintf('\r'), '')), sprintf('\n'))';
assert(numel(s) == 40, 'n21: segment list.');
if g == 4
    J = [0.25 487; 0.50 290];
    q = {'i0000', 'i0251', 'i0453', 'i0705', 'i0900'};
    s = s(startsWith(s, 'wind_real') & cellfun(@(f) any(cellfun(@(p) contains(f, p), q)), s));
    assert(numel(s) == 5, 'n21: control segments.');
else
    r = C(g, 2);  b0 = C(g, 3);  mid = ceil((r + b0) / 2);
    J = [repmat(C(g, 1), 4, 1), [r + 30; mid; b0; 2 * b0 - mid]];                   % payload [kg], horizon [ms]
end
s = s(shard:nsh:end);
if nargin > 3, s = s(1:min(only, numel(s))); end
out = fullfile(repo_root(), 'results', 'n21');
if ~exist(out, 'dir'), mkdir(out); end
fn = fullfile(out, sprintf('n21_g%d_%02d.mat', g, shard));
V = nan(numel(s), size(J, 1));  F = repmat({''}, size(V));  done = false(size(V));
if exist(fn, 'file') == 2, Z = load(fn); V = Z.V; F = Z.F; done = Z.done; end
for i = 1:numel(s)
    for k = find(~done(i, :))
        tc = tic;
        [~, M] = pa_configs(s{i}, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, ...
            'PayloadWind', 0.5, 'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'Only', {'g_psens'}, ...
            'Cond', 'Test 4', 'L', 1.0, 'MP', J(k, 1), 'DoHarm', [0 1], 'TauPred', J(k, 2) / 1000, 'TauPrev', 0, ...
            'Stop', 200, 'P2PredScale', [1 1 1 1.5]);
        try, Simulink.sdi.clear; catch, end
        b = @(v) evalin('base', v);
        assert(abs(b('tau_pred') - J(k, 2) / 1000) < 1e-12 && abs(b('tau_prev')) < 1e-12, 'n21:horizon', 'horizon not set');
        assert(abs(b('w_traj') - 1.575) < 1e-12 && abs(b('m') - 1.121) < 1e-12, 'n21:model', 'speed or mass');
        lag = @(q) 1e3 * b(sprintf('K_omega(%d,%d)', q, q)) / b(sprintf('K_eta(%d,%d)', q, q)) + 4;
        assert(abs(lag(2) - 66.5) < 0.05 && abs(lag(1) - 96.6) < 0.05, 'n21:lag', 'lag of the force path');
        m = M.g_psens;                                                    % validity as in n18_forty
        if isfield(m, 'crashed') && m.crashed,          F{i, k} = 'crash';
        elseif isfield(m, 'diverged') && m.diverged,    F{i, k} = 'diverged';
        elseif isfield(m, 'p2') && m.p2.phys_div,       F{i, k} = 'phys_div';
        elseif isfield(m, 'p2') && m.p2.num_flag,       F{i, k} = 'num_flag';
        else, V(i, k) = m.mean;
        end
        done(i, k) = true;
        save(fn, 's', 'J', 'V', 'F', 'done', 'g', 'shard', 'nsh');
        fprintf('N21 | %d | %.2f | 1.0 | %s | pred %3d | %.6f | %s | (%.0f s)\n', ...
            g, J(k, 1), s{i}(6:end-4), J(k, 2), V(i, k), F{i, k}, toc(tc));
    end
end
end
