function n14_pair(part, seg, grp)
%N14_PAIR  Ways to compensate the lag with the payload-drag term switched on (part 1); two other speeds (part 2).
%
%   n14_pair(1, 1, 1:2)        % loads 1..5 of the table C, segment 1..5 of the fixed-5
%   n14_pair(2, 1, 1)          % speed 1 (1.0 rad/s) or 2 (2.0 rad/s), 0.5 kg, 1.0 m
%
%  Same call as n6_horizon_choice (column g_psens, nominal P2, DoHarm [0 1]). 'drag' adds 1 + 0.5 on the wind
%  feed-forward (P2PredScale [1 1 1 1.5]). Horizons in ms: payload estimate / reference acceleration.
%  Part 1, all with the drag term: none 0/0, payload rule/0, both 82/82, reference 0/balance. Load 2 also at 290/0,
%  which must return the value of N12.
%  Part 2, without the drag term: payload sweep with 82 ms and the rule in it, both 82/82; with it: the four of part 1.
%  Writes results/n14/n14_p<part>_g<grp>_s<seg>.mat after every flight and resumes from it.
C = [ 0.25 1.0 446 133            % payload [kg], cable [m], rule [ms], reference only [ms]
      0.50 1.0 264 158
      0.65 1.0 222 172
      0.50 0.5 295 151
      0.50 1.5 233 168 ];
W = {'Circle 1.0', 1.0, 416, 207, [260 340 500 580 660]          % condition, rad/s, rule, reference only, sweep
     'Circle 2.0', 2.0, 207, 156, [120 165 250 290 330]};
[files, ~] = p2_fixed5('Quiet', true);
f = files{seg};
out = fullfile(repo_root(), 'results', 'n14');
if ~exist(out, 'dir'), mkdir(out); end
for g = grp(:).'
    if part == 1
        mp = C(g, 1);  L = C(g, 2);  cond = 'Test 4';  w = 1.575;  r = C(g, 3);  p = C(g, 4);
        J = {'none', 1, 0, 0; 'payload', 1, r, 0; 'both82', 1, 82, 82; 'reference', 1, 0, p};
        if g == 2, J = [{'control', 1, 290, 0}; J]; end %#ok<AGROW>
    else
        mp = 0.5;  L = 1.0;  cond = W{g, 1};  w = W{g, 2};  r = W{g, 3};  p = W{g, 4};
        J = {'none', 0, 0, 0; 'payload82', 0, 82, 0; 'payload', 0, r, 0; 'both82', 0, 82, 82; 'reference', 0, 0, p};
        for h = W{g, 5}, J = [J; {'sweep', 0, h, 0}]; end %#ok<AGROW>
        J = [J; {'none', 1, 0, 0; 'payload', 1, r, 0; 'both82', 1, 82, 82; 'reference', 1, 0, p}]; %#ok<AGROW>
    end
    n = size(J, 1);
    fn = fullfile(out, sprintf('n14_p%d_g%d_s%d.mat', part, g, seg));
    V = nan(n, 1);  F = repmat({''}, n, 1);  done = false(n, 1);
    if exist(fn, 'file') == 2, Z = load(fn); V = Z.V; F = Z.F; done = Z.done; end
    for k = find(~done(:).')
        tc = tic;
        x = {};
        if J{k, 2}, x = {'P2PredScale', [1 1 1 1.5]}; end
        [~, M] = pa_configs(f, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, ...
            'PayloadWind', 0.5, 'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'Only', {'g_psens'}, ...
            'Cond', cond, 'L', L, 'MP', mp, 'DoHarm', [0 1], 'TauPred', J{k, 3} / 1000, 'TauPrev', J{k, 4} / 1000, x{:});
        try, Simulink.sdi.clear; catch, end
        b = @(v) evalin('base', v);
        assert(abs(b('tau_prev') - J{k, 4} / 1000) < 1e-12 && abs(b('tau_pred') - J{k, 3} / 1000) < 1e-12, ...
            'n14:horizon', 'a horizon was not set');
        assert(abs(b('w_traj') - w) < 1e-12 && abs(b('payload_sigma') - w) < 1e-12 && abs(max(b('do_w')) - w) < 1e-12, ...
            'n14:speed', 'the speed or the frequency of the observer was not set');
        m = M.g_psens;                                      % validity as in n6_horizon_choice
        if isfield(m, 'crashed') && m.crashed,          F{k} = 'crash';
        elseif isfield(m, 'diverged') && m.diverged,    F{k} = 'diverged';
        elseif isfield(m, 'p2') && m.p2.phys_div,       F{k} = 'phys_div';
        elseif isfield(m, 'p2') && m.p2.num_flag,       F{k} = 'num_flag';
        else, V(k) = m.mean;
        end
        done(k) = true;
        if isfield(m, 'crash_msg') && ~isempty(m.crash_msg), fprintf('    crash: %s\n', m.crash_msg(1:min(end, 500))); end
        save(fn, 'J', 'V', 'F', 'done', 'mp', 'L', 'w', 'part', 'g', 'seg', 'f');
        fprintf('N14 | %d | %.2f | %.1f | %.3f | %s | drag %d | %s | pred %3d | ref %3d | %.6f | %s | (%.0f s)\n', part, mp, L, w, ...
            f(end-8:end-4), J{k, 2}, J{k, 1}, J{k, 3}, J{k, 4}, V(k), F{k}, toc(tc));
    end
end
end
