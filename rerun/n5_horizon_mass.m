function n5_horizon_mass(mp, seg)
%N5_HORIZON_MASS  Payload horizon on the circle for another payload mass (revision run N5, development set).
%
%   n5_horizon_mass(0.25, 1)      % payload mass [kg], segment 1..5 of the fixed-5
%
%  The call of run_p2_gd6 N0P (column g_psens = PA-MOBADC, nominal P2, DoHarm [0 1], no preview) with 'MP' added,
%  on the fixed horizon grid below. mp = 0.5 is the control: on this 20 ms grid it must return 280 or 300 ms (registered: 290 ms on a 10 ms grid).
%  Writes results/n5/n5_mp<100 mp>_s<seg>.mat after every horizon and resumes from it.
tau = [0, 0.160:0.020:0.600];
[files, ~] = p2_fixed5('Quiet', true);
f = files{seg};
out = fullfile(repo_root(), 'results', 'n5');
if ~exist(out, 'dir'), mkdir(out); end
fn = fullfile(out, sprintf('n5_mp%03d_s%d.mat', round(100 * mp), seg));
V = nan(size(tau));  F = repmat({''}, size(tau));  done = false(size(tau));
if exist(fn, 'file') == 2, Z = load(fn); V = Z.V; F = Z.F; done = Z.done; end
for k = find(~done)
    tc = tic;
    [~, M] = pa_configs(f, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, ...
        'PayloadWind', 0.5, 'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'Only', {'g_psens'}, ...
        'Cond', 'Test 4', 'L', 1.0, 'MP', mp, 'DoHarm', [0 1], 'TauPred', tau(k), 'TauPrev', 0);
    try, Simulink.sdi.clear; catch, end
    m = M.g_psens;                                          % validity as one_value of run_p2_gd6
    if isfield(m, 'crashed') && m.crashed,          F{k} = 'crash';
    elseif isfield(m, 'diverged') && m.diverged,    F{k} = 'diverged';
    elseif isfield(m, 'p2') && m.p2.phys_div,       F{k} = 'phys_div';
    elseif isfield(m, 'p2') && m.p2.num_flag,       F{k} = 'num_flag';
    else, V(k) = m.mean;
    end
    done(k) = true;
    if isfield(m, 'crash_msg') && ~isempty(m.crash_msg), fprintf('    crash: %s\n', m.crash_msg(1:min(end, 500))); end
    save(fn, 'tau', 'V', 'F', 'done', 'mp', 'seg', 'f');
    fprintf('N5 mp %.2f %s tau %3.0f ms  %.5f %s (%.0f s)\n', mp, f(end-8:end-4), 1000 * tau(k), V(k), F{k}, toc(tc));
    if mp == 0.5 && k == 1                                  % control: every segment flies without prediction
        assert(isfinite(V(k)), 'n5_horizon_mass: the control does not run (%s) - stopped.', F{k});
    end
end
end
