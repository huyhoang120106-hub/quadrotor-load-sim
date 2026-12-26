function n17_sweep40(shard, nsh, only)
%N17_SWEEP40  Horizon of the complete controller (prediction and payload-drag term) on the 40 development circle segments.
%
%   n17_sweep40(3, 14)        % shard 3 of 14 of the segments of s40.txt
%   n17_sweep40(3, 14, 1)     % the first segment only (test)
%
%  Payload 0.5 kg, cable 1.0 m, circle; the rule gives 264 ms. Horizons 234 to 414 ms in steps of 30 ms, same call as part 2
%  of n15_horizon. Controls: on the fixed-5 segments the values at 264 ms must be those of N14, at 294 to 354 ms those of N15.
%  Also prints the wind of the evaluation window (140 s to the end): mean, and standard deviation along the mean direction.
%  Writes results/n17/n17_<shard>.mat after every flight and resumes from it.
H = 234:30:414;
s = strsplit(strtrim(strrep(fileread(fullfile(repo_root(), 'rerun', 's40.txt')), sprintf('\r'), '')), sprintf('\n'))';
assert(numel(s) == 40, 'n17: segment list.');
s = s(shard:nsh:end);
if nargin > 2, s = s(1:min(only, numel(s))); end
out = fullfile(repo_root(), 'results', 'n17');
if ~exist(out, 'dir'), mkdir(out); end
fn = fullfile(out, sprintf('n17_%02d.mat', shard));
V = nan(numel(s), numel(H));  F = repmat({''}, size(V));  done = false(size(V));  U = nan(numel(s), 4);
if exist(fn, 'file') == 2, Z = load(fn); V = Z.V; F = Z.F; done = Z.done; U = Z.U; end
for i = 1:numel(s)
    W = load(s{i}, 't', 'w_true');
    U(i, :) = [gusts(W, 140), gusts(W, 0)];
    fprintf('N17W | %s | window %.3f %.3f | flight %.3f %.3f\n', s{i}(6:end-4), U(i, :));
    for k = find(~done(i, :))
        tc = tic;
        [~, M] = pa_configs(s{i}, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, ...
            'PayloadWind', 0.5, 'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'Only', {'g_psens'}, ...
            'Cond', 'Test 4', 'L', 1.0, 'MP', 0.5, 'DoHarm', [0 1], 'TauPred', H(k) / 1000, 'TauPrev', 0, ...
            'P2PredScale', [1 1 1 1.5]);
        try, Simulink.sdi.clear; catch, end
        assert(abs(evalin('base', 'tau_pred') - H(k) / 1000) < 1e-12 && evalin('base', 'tau_prev') == 0, ...
            'n17:horizon', 'a horizon was not set');
        m = M.g_psens;                                                          % validity as in n15_horizon
        if isfield(m, 'crashed') && m.crashed,          F{i, k} = 'crash';
        elseif isfield(m, 'diverged') && m.diverged,    F{i, k} = 'diverged';
        elseif isfield(m, 'p2') && m.p2.phys_div,       F{i, k} = 'phys_div';
        elseif isfield(m, 'p2') && m.p2.num_flag,       F{i, k} = 'num_flag';
        else, V(i, k) = m.mean;
        end
        done(i, k) = true;
        save(fn, 's', 'H', 'V', 'F', 'done', 'U', 'shard', 'nsh');
        fprintf('N17 | %s | pred %3d | %.6f | %s | (%.0f s)\n', s{i}(6:end-4), H(k), V(i, k), F{i, k}, toc(tc));
    end
end
end

function r = gusts(W, t0)
%GUSTS  Horizontal wind from t0 on: magnitude of the mean vector, standard deviation along it [m/s].
w = W.w_true(W.t(:) >= t0, 1:2);
u = mean(w, 1);
r = [norm(u), std(w * u.' / norm(u), 1)];
end
