function n15_horizon(part, seg, grp)
%N15_HORIZON  The horizon of the complete controller (prediction and payload-drag term): a delay that varies (part 1),
%             horizons around the rule for five loads (part 2), a reference without any period (part 3).
%
%   n15_horizon(2, 1, 1:2)     % part, segment 1..5 of the fixed-5, loads of table C (part 2 only)
%
%  Same call as n7_varying_delay and n14_pair (column g_psens, nominal P2). 'drag' adds 1 + 0.5 on the wind feed-forward.
%  Part 1: circle, as part 1 of n7 but with the drag term. The delay block is added IN MEMORY; the .slx is not changed.
%  Part 2: circle, with the drag term, payload horizon at rule - 60, - 30, + 30, + 60, + 90 ms.
%  Part 3: traj_type 5 of trajectory_ref.m, written into the block IN MEMORY (sync_eml_blocks); observer with the constant
%          and the pendulum frequency ('pendulum') or with the constant and 1.575 rad/s ('circle').
%  Controls: part 1 at 290 ms without and with the block at 0 ms = N12; part 3, circle at 290 ms without the drag term = N7.
%  Writes results/n15/n15_p<part>_g<grp>_s<seg>.mat after every flight and resumes from it.
C = [0.25 1.0 446; 0.50 1.0 264; 0.65 1.0 222; 0.50 0.5 295; 0.50 1.5 233];      % payload [kg], cable [m], rule [ms]
if nargin < 3, grp = 1; end
[files, ~] = p2_fixed5('Quiet', true);
f = files{seg};
out = fullfile(repo_root(), 'results', 'n15');
if ~exist(out, 'dir'), mkdir(out); end
for g = grp(:).'
    mp = 0.5;  L = 1.0;
    if part == 1                                                                 % name, drag, pred, prev [ms], extra
        J = {'no block', 1, 290, 0, ''; 'none', 1, 290, 0, ''};
        for p = {'constant', 'sine 20', 'sine 3', 'random'}
            for h = [0 290 344], J = [J; {p{1}, 1, h, 0, ''}]; end %#ok<AGROW>
            if ~strcmp(p{1}, 'constant'), J = [J; {p{1}, 1, 290, 0, 'follow'}]; end %#ok<AGROW>
        end
    elseif part == 2
        mp = C(g, 1);  L = C(g, 2);  J = {};
        for h = C(g, 3) + [-60 -30 30 60 90], J = [J; {'sweep', 1, h, 0, ''}]; end %#ok<AGROW>
    else
        J = {'control', 0, 290, 0, 'circle'};
        for d = [0 1]
            for h = [0 0; 82 0; 170 0; 290 0; 82 82; 0 180].', J = [J; {'pendulum', d, h(1), h(2), ''}]; end %#ok<AGROW>
        end
        for h = [0 0; 82 0; 290 0; 0 180].', J = [J; {'circle', 0, h(1), h(2), ''}]; end %#ok<AGROW>
        for h = [0 0; 82 0].', J = [J; {'circle', 1, h(1), h(2), ''}]; end %#ok<AGROW>
        assert(sync_eml_blocks('Apply', true), 'n15:sync', 'the reference was not written into the model');
    end
    n = size(J, 1);
    fn = fullfile(out, sprintf('n15_p%d_g%d_s%d.mat', part, g, seg));
    V = nan(n, 1);  F = repmat({''}, n, 1);  done = false(n, 1);
    if exist(fn, 'file') == 2, Z = load(fn); V = Z.V; F = Z.F; done = Z.done; end
    inserted = false;
    for k = find(~done(:).')
        tc = tic;
        cond = 'Test 4';  im = {'DoHarm', [0 1]};  x = {};
        if part == 3 && k > 1, cond = 'Point to point'; end
        if strcmp(J{k, 1}, 'pendulum'), im = {'DoWAxis', im_oracle_axis(0, zeros(4,1), 1.575, L)}; end
        if J{k, 2}, x = {'P2PredScale', [1 1 1 1.5]}; end
        if part == 1 && ~strcmp(J{k, 1}, 'no block')
            if ~inserted, insert_delay();  inserted = true; end
            d = delay_ms(J{k, 1});
            t = (0:numel(d)-1)' * 1e-3;
            assignin('base', 'n7_d', [t, min(d, (0:numel(d)-1)')]);              % never more than the time elapsed
            dt = zeros(size(d));
            if strcmp(J{k, 5}, 'follow'), dt = 2.7e-3 * d(8 * floor((0:numel(d)-1)' / 8) + 1); end
            assignin('base', 'n7_dtau', [t, dt]);
        end
        [~, M] = pa_configs(f, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, ...
            'PayloadWind', 0.5, 'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'Only', {'g_psens'}, ...
            'Cond', cond, 'L', L, 'MP', mp, im{:}, 'TauPred', J{k, 3} / 1000, 'TauPrev', J{k, 4} / 1000, x{:});
        try, Simulink.sdi.clear; catch, end
        b = @(v) evalin('base', v);
        assert(abs(b('tau_prev') - J{k, 4} / 1000) < 1e-12 && abs(b('tau_pred') - J{k, 3} / 1000) < 1e-12, ...
            'n15:horizon', 'a horizon was not set');
        w = 1.575;  if strcmp(J{k, 1}, 'pendulum'), w = sqrt(9.81 / L); end
        assert(abs(max(b('do_w')) - w) < 1e-9, 'n15:observer', 'the frequency of the observer was not set');
        assert(b('traj_type') == 1 + 4 * strcmp(cond, 'Point to point'), 'n15:reference', 'the reference was not set');
        m = M.g_psens;                                                          % validity as in n6_horizon_choice
        if isfield(m, 'crashed') && m.crashed,          F{k} = 'crash';
        elseif isfield(m, 'diverged') && m.diverged,    F{k} = 'diverged';
        elseif isfield(m, 'p2') && m.p2.phys_div,       F{k} = 'phys_div';
        elseif isfield(m, 'p2') && m.p2.num_flag,       F{k} = 'num_flag';
        else, V(k) = m.mean;
        end
        done(k) = true;
        if isfield(m, 'crash_msg') && ~isempty(m.crash_msg), fprintf('    crash: %s\n', m.crash_msg(1:min(end, 500))); end
        save(fn, 'J', 'V', 'F', 'done', 'mp', 'L', 'part', 'g', 'seg', 'f');
        fprintf('N15 | %d | %.2f | %.1f | %s | drag %d | %s | pred %3d | ref %3d | %s | %.6f | %s | (%.0f s)\n', part, mp, L, ...
            f(end-8:end-4), J{k, 2}, J{k, 1}, J{k, 3}, J{k, 4}, J{k, 5}, V(k), F{k}, toc(tc));
        if part == 1 && k == 1, assert(isfinite(V(1)), 'n15: the control does not run (%s) - stopped.', F{1}); end
        if part == 1 && k == 2, assert(V(2) == V(1), 'n15: the inserted block at 0 ms changes the result - stopped.'); end
    end
end
end

function d = delay_ms(nm)
%DELAY_MS  Added delay [ms, whole numbers] on the 1 ms grid of a 200 s flight, 0 to 40 with mean 20.
N = 200001;  t = (0:N-1)' * 1e-3;
switch nm
    case 'none',     d = zeros(N, 1);
    case 'constant', d = 20 * ones(N, 1);
    case 'sine 20',  d = round(20 + 20 * sin(2*pi*t/20));
    case 'sine 3',   d = round(20 + 20 * sin(2*pi*t/3));
    case 'random'                                            % Park-Miller, one value per position sample
        x = 20240601;  u = zeros(ceil(N/8), 1);
        for i = 1:numel(u), x = mod(x * 16807, 2147483647);  u(i) = x / 2147483647; end
        d = kron(floor(41 * u), ones(8, 1));  d = d(1:N);
    otherwise, error('n15: unknown pattern ''%s''.', nm);
end
end

function insert_delay()
%INSERT_DELAY  In memory only: V_Fcmd_d -> 1 ms hold -> variable delay n7_d -> o_Fcmd_c; tau_pred + n7_dtau.
mdl = 'baseline1';
if ~bdIsLoaded(mdl), load_system(mdl); end
b = find_system(mdl, 'LookUnderMasks', 'all', 'MatchFilter', @Simulink.match.allVariants, 'Name', 'V_Fcmd_d');
assert(numel(b) == 1, 'n15: V_Fcmd_d found %d times.', numel(b));
ch = get_param(b{1}, 'Parent');
delete_line(ch, 'V_Fcmd_d/1', 'o_Fcmd_c/1');
add_block('simulink/Discrete/Zero-Order Hold', [ch '/N7_hold'], 'SampleTime', '1e-3', 'Position', [1140 760 1170 790]);
add_block('simulink/Discrete/Delay', [ch '/N7_delay'], 'DelayLengthSource', 'Input port', 'DelayLengthUpperLimit', '100', ...
    'InitialCondition', '0', 'SampleTime', '1e-3', 'Position', [1200 755 1240 795]);
src(ch, 'N7_d', 'n7_d', [1140 720 1180 740]);
add_line(ch, 'V_Fcmd_d/1', 'N7_hold/1');  add_line(ch, 'N7_hold/1', 'N7_delay/1');
add_line(ch, 'N7_d/1', 'N7_delay/2');     add_line(ch, 'N7_delay/1', 'o_Fcmd_c/1');

b = find_system(mdl, 'LookUnderMasks', 'all', 'MatchFilter', @Simulink.match.allVariants, 'Name', 'PP_tau');
assert(numel(b) == 1, 'n15: PP_tau found %d times.', numel(b));
pr = get_param(b{1}, 'Parent');
delete_line(pr, 'PP_tau/1', 'pred_fcn/7');
src(pr, 'N7_dtau', 'n7_dtau', [40 440 140 470]);
add_block('simulink/Math Operations/Sum', [pr '/N7_sum'], 'Inputs', '++', 'Position', [180 395 200 425]);
add_line(pr, 'PP_tau/1', 'N7_sum/1');  add_line(pr, 'N7_dtau/1', 'N7_sum/2');  add_line(pr, 'N7_sum/1', 'pred_fcn/7');
end

function src(sys, nm, var, pos)
add_block('simulink/Sources/From Workspace', [sys '/' nm], 'VariableName', var, 'SampleTime', '1e-3', ...
    'Interpolate', 'off', 'OutputAfterFinalValue', 'Holding final value', 'Position', pos);
end
