function n6_horizon_choice(cfg, seg)
%N6_HORIZON_CHOICE  Four payload horizons on the circle for one load: none, lag of the force path, rule, earlier sweep.
%
%   n6_horizon_choice(2, 1)       % load 1..5 of the table below, segment 1..5 of the fixed-5
%
%  Same call as n5_horizon_mass (column g_psens, nominal P2, DoHarm [0 1], no preview) with 'L' and 'MP' set.
%  Load 2 is the control: 0.0406 m at 0 and 0.0228 m at 290 ms, pooled over the five segments.
%  Writes results/n6/n6_c<cfg>_s<seg>.mat after every horizon and resumes from it.
C = [ 0.25 1.0 0.446 0.480        % payload [kg], cable [m], rule [s], earlier sweep [s]
      0.50 1.0 0.264 0.290
      0.65 1.0 0.222 0.240
      0.50 0.5 0.295 0.330
      0.50 1.5 0.233 0.260 ];
mp = C(cfg, 1);  L = C(cfg, 2);
tau = [0, 0.082, C(cfg, 3:4)];
[files, ~] = p2_fixed5('Quiet', true);
f = files{seg};
out = fullfile(repo_root(), 'results', 'n6');
if ~exist(out, 'dir'), mkdir(out); end
fn = fullfile(out, sprintf('n6_c%d_s%d.mat', cfg, seg));
V = nan(size(tau));  F = repmat({''}, size(tau));  done = false(size(tau));
if exist(fn, 'file') == 2, Z = load(fn); V = Z.V; F = Z.F; done = Z.done; end
for k = find(~done)
    tc = tic;
    [~, M] = pa_configs(f, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, ...
        'PayloadWind', 0.5, 'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'Only', {'g_psens'}, ...
        'Cond', 'Test 4', 'L', L, 'MP', mp, 'DoHarm', [0 1], 'TauPred', tau(k), 'TauPrev', 0);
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
    save(fn, 'tau', 'V', 'F', 'done', 'mp', 'L', 'cfg', 'seg', 'f');
    fprintf('N6 m_L %.2f L %.1f %s tau %3.0f ms  %.6f %s (%.0f s)\n', mp, L, f(end-8:end-4), 1000 * tau(k), V(k), F{k}, toc(tc));
    if cfg == 2 && k == 1                                   % control: every segment flies without prediction
        assert(isfinite(V(k)), 'n6_horizon_choice: the control does not run (%s) - stopped.', F{k});
    end
end
end
