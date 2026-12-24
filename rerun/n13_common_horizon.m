function n13_common_horizon(seg, cfgs)
%N13_COMMON_HORIZON  Payload prediction, reference preview, and one common horizon for both, on the circle.
%
%   n13_common_horizon(1, 1:2)       % segment 1..5 of the fixed-5, loads 1..5 of the table below
%
%  Same call as n6_horizon_choice (column g_psens, nominal P2, DoHarm [0 1]); 'TauPred' and 'TauPrev' are both set.
%  Variants: the reference only, at the horizon of the balance; both signals by the lag of the force path (82 ms);
%  both by the common horizon of the balance. Load 2 also repeats 290 ms / 0, which must return the value of N6.
%  Writes results/n13/n13_c<cfg>_s<seg>.mat after every flight and resumes from it.
C = [ 0.25 1.0 0.133 0.102        % payload [kg], cable [m], reference only [s], common horizon [s]
      0.50 1.0 0.158 0.099
      0.65 1.0 0.172 0.097
      0.50 0.5 0.151 0.100
      0.50 1.5 0.168 0.098 ];
[files, ~] = p2_fixed5('Quiet', true);
f = files{seg};
out = fullfile(repo_root(), 'results', 'n13');
if ~exist(out, 'dir'), mkdir(out); end
for cfg = cfgs(:).'
    mp = C(cfg, 1);  L = C(cfg, 2);
    T = [0 C(cfg, 3); 0.082 0.082; C(cfg, 4) C(cfg, 4)];     % [TauPred TauPrev]
    name = {'reference', 'both82', 'common'};
    if cfg == 2, T = [0.290 0; T]; name = [{'control'}, name]; end %#ok<AGROW>
    fn = fullfile(out, sprintf('n13_c%d_s%d.mat', cfg, seg));
    V = nan(size(T, 1), 1);  F = repmat({''}, size(V));  done = false(size(V));
    if exist(fn, 'file') == 2, Z = load(fn); V = Z.V; F = Z.F; done = Z.done; end
    for k = find(~done(:).')
        tc = tic;
        [~, M] = pa_configs(f, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, ...
            'PayloadWind', 0.5, 'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'Only', {'g_psens'}, ...
            'Cond', 'Test 4', 'L', L, 'MP', mp, 'DoHarm', [0 1], 'TauPred', T(k, 1), 'TauPrev', T(k, 2));
        try, Simulink.sdi.clear; catch, end
        assert(abs(evalin('base', 'tau_prev') - T(k, 2)) < 1e-12 && abs(evalin('base', 'tau_pred') - T(k, 1)) < 1e-12, ...
            'n13:horizon', 'a horizon was not set');
        m = M.g_psens;                                      % validity as in n6_horizon_choice
        if isfield(m, 'crashed') && m.crashed,          F{k} = 'crash';
        elseif isfield(m, 'diverged') && m.diverged,    F{k} = 'diverged';
        elseif isfield(m, 'p2') && m.p2.phys_div,       F{k} = 'phys_div';
        elseif isfield(m, 'p2') && m.p2.num_flag,       F{k} = 'num_flag';
        else, V(k) = m.mean;
        end
        done(k) = true;
        if isfield(m, 'crash_msg') && ~isempty(m.crash_msg), fprintf('    crash: %s\n', m.crash_msg(1:min(end, 500))); end
        save(fn, 'T', 'name', 'V', 'F', 'done', 'mp', 'L', 'cfg', 'seg', 'f');
        fprintf('N13 | %.2f | %.1f | %s | %s | pred %3.0f | ref %3.0f | %.6f | %s | (%.0f s)\n', mp, L, f(end-8:end-4), ...
            name{k}, 1000 * T(k, 1), 1000 * T(k, 2), V(k), F{k}, toc(tc));
    end
end
end
