function n18_forty(grp, shard, nsh, only)
%N18_FORTY  Ways to remove the lag at five payload configurations, on the 40 development circle segments.
%
%   n18_forty(1, 3, 8)        % load 1..5 of the table C, shard 3 of 8 of the segments of s40.txt
%   n18_forty(6, 3, 10)       % 600 s flights at the nominal load (files in seg600/, same names), shard 3 of 10
%   n18_forty(11, 3, 10)      % 600 s flights at load 1..5 (group 11..15), shard 3 of 10; group 12 leaves out what 6 has flown
%   n18_forty(1, 3, 8, 1)     % the first segment only (test)
%
%  Same calls as n14_pair and n16_state_pred (column g_psens, nominal P2, circle, DoHarm [0 1]). 'drag' adds 1 + 0.5 on the
%  wind feed-forward. Horizons in ms: payload estimate / reference acceleration. 'state' = the block of n16_state_pred with the
%  lag per axis; the flights that need the block come last, for all segments, so that the others run on the unchanged model.
%  Payload horizons: rule, rule + 30, middle of rule and balance, balance, and the same distance above the balance.
%  Writes results/n18/n18_g<grp>_<shard>.mat after every flight and resumes from it.
C = [ 0.25 1.0 446 527 133 480        % payload [kg], cable [m], rule, balance, reference only, swept without drag [ms]
      0.50 1.0 264 316 158 290
      0.65 1.0 222 258 172 240
      0.50 0.5 295 360 151 330
      0.50 1.5 233 273 168 260 ];
long = grp >= 6;
g = grp;  if grp == 6, g = 2; elseif long, g = grp - 10; end
mp = C(g, 1);  L = C(g, 2);  r = C(g, 3);  b0 = C(g, 4);  p = C(g, 5);  mid = ceil((r + b0) / 2);
P = n16_poles();
if grp > 10                                               % name, drag, tau_pred, tau_prev, pole set (0 = no block)
    J = {'payload', 0, 82, 0, 0; 'payload', 0, r, 0, 0; 'payload', 1, r, 0, 0; 'payload', 1, r + 30, 0, 0
         'reference', 0, 0, p, 0; 'reference', 1, 0, p, 0; 'state', 0, 0, 0, 6; 'state', 1, 0, 0, 6};
    if g ~= 2
        J = [J; {'none', 0, 0, 0, 0; 'none', 1, 0, 0, 0; 'payload', 1, mid, 0, 0; 'both82', 0, 82, 82, 0; 'both82', 1, 82, 82, 0
                 'state', 0, 0, 0, 3; 'state', 1, 0, 0, 3}];
    end
elseif long
    J = {'none', 0, 0, 0, 0; 'none', 1, 0, 0, 0; 'payload', 0, 290, 0, 0; 'payload', 1, 290, 0, 0
         'both82', 0, 82, 82, 0; 'both82', 1, 82, 82, 0; 'state', 0, 0, 0, 3; 'state', 1, 0, 0, 3};
else
    J = {'none', 0, 0, 0, 0; 'none', 1, 0, 0, 0; 'payload', 0, r, 0, 0; 'payload', 0, 82, 0, 0; 'payload', 0, C(g, 6), 0, 0
         'payload', 1, r, 0, 0; 'payload', 1, r + 30, 0, 0; 'payload', 1, mid, 0, 0; 'payload', 1, b0, 0, 0
         'payload', 1, 2 * b0 - mid, 0, 0
         'both82', 0, 82, 82, 0; 'both82', 1, 82, 82, 0; 'reference', 0, 0, p, 0; 'reference', 1, 0, p, 0
         'state', 0, 0, 0, 3; 'state', 1, 0, 0, 3; 'state', 0, 0, 0, 6; 'state', 1, 0, 0, 6};
end
s = strsplit(strtrim(strrep(fileread(fullfile(repo_root(), 'rerun', 's40.txt')), sprintf('\r'), '')), sprintf('\n'))';
assert(numel(s) == 40, 'n18: segment list.');
s = s(shard:nsh:end);
if nargin > 3, s = s(1:min(only, numel(s))); end
T = 200;  if long, T = 600; end
out = fullfile(repo_root(), 'results', 'n18');
if ~exist(out, 'dir'), mkdir(out); end
fn = fullfile(out, sprintf('n18_g%d_%02d.mat', grp, shard));
V = nan(numel(s), size(J, 1), 4);  F = repmat({''}, numel(s), size(J, 1));  done = false(size(F));
if exist(fn, 'file') == 2, Z = load(fn); V = Z.V; F = Z.F; done = Z.done; end
inserted = false;
for blk = [false true]
    for i = 1:numel(s)
        f = s{i};
        if long
            f = fullfile('seg600', s{i});
            if exist(f, 'file') ~= 2, if ~blk, fprintf('N18L | %s | no 600 s record\n', s{i}(6:end-4)); end, continue; end
        end
        for k = find(~done(i, :) & ([J{:, 5}] > 0) == blk)
            tc = tic;
            x = {};
            if J{k, 2}, x = {'P2PredScale', [1 1 1 1.5]}; end
            if blk
                if ~inserted, n18_insert(); inserted = true; end
                assignin('base', 'n16_prm', n16_prm(66.5e-3, 96.6e-3, P(J{k, 5}, :), 1.575, 1.121, 0.008));
                assignin('base', 'n16_f0', [0; 0; (1.121 + mp) * 9.81]);
            end
            [R, M] = pa_configs(f, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, ...
                'PayloadWind', 0.5, 'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'Only', {'g_psens'}, ...
                'Cond', 'Test 4', 'L', L, 'MP', mp, 'DoHarm', [0 1], 'TauPred', J{k, 3} / 1000, 'TauPrev', J{k, 4} / 1000, ...
                'Stop', T, x{:});
            try, Simulink.sdi.clear; catch, end
            b = @(v) evalin('base', v);
            assert(abs(b('tau_pred') - J{k, 3} / 1000) < 1e-12 && abs(b('tau_prev') - J{k, 4} / 1000) < 1e-12, ...
                'n18:horizon', 'a horizon was not set');
            assert(abs(b('w_traj') - 1.575) < 1e-12 && abs(b('m') - 1.121) < 1e-12, 'n18:model', 'speed or mass');
            lag = @(q) 1e3 * b(sprintf('K_omega(%d,%d)', q, q)) / b(sprintf('K_eta(%d,%d)', q, q)) + 4;
            assert(abs(lag(2) - 66.5) < 0.05 && abs(lag(1) - 96.6) < 0.05, 'n18:lag', 'lag of the force path');
            m = M.g_psens;                                                    % validity as in n6_horizon_choice
            if isfield(m, 'crashed') && m.crashed,          F{i, k} = 'crash';
            elseif isfield(m, 'diverged') && m.diverged,    F{i, k} = 'diverged';
            elseif isfield(m, 'p2') && m.p2.phys_div,       F{i, k} = 'phys_div';
            elseif isfield(m, 'p2') && m.p2.num_flag,       F{i, k} = 'num_flag';
            else, V(i, k, 1) = m.mean;
            end
            if long && isempty(F{i, k})
                q = R.g_psens;  e = sqrt(sum((q.g - q.gd).^2, 2));
                assert(abs(mean(e(q.t >= 140)) - m.mean) < 1e-9, 'n18:window', 'error of the window');
                V(i, k, 2:4) = [mean(e(q.t >= 140 & q.t < 200)), mean(e(q.t >= 200 & q.t < 400)), mean(e(q.t >= 400))];
            end
            done(i, k) = true;
            save(fn, 's', 'J', 'V', 'F', 'done', 'mp', 'L', 'grp', 'shard', 'nsh');
            fprintf('N18 | %d | %.2f | %.1f | %d s | %s | drag %d | %s | pred %3d | ref %3d | poles %d | %.6f | %.6f %.6f %.6f | %s | (%.0f s)\n', ...
                grp, mp, L, T, s{i}(6:end-4), J{k, 2}, J{k, 1}, J{k, 3}, J{k, 4}, J{k, 5}, V(i, k, 1), V(i, k, 2:4), F{i, k}, toc(tc));
        end
    end
end
end
