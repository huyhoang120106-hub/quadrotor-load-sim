function n7_varying_delay(part, seg)
%N7_VARYING_DELAY  A force command that arrives later by a varying d(t) (part 1); a reference that does not repeat (part 2).
%
%   n7_varying_delay(1, 1)        % part 1 or 2, segment 1..5 of the fixed-5
%
%  Same call as n6_horizon_choice (column g_psens, nominal P2, 0.5 kg, 1.0 m).
%  Part 1: circle. A delay block of 1 ms resolution is added IN MEMORY behind the held force command of the plant,
%  and the horizon becomes tau_pred + n7_dtau(t); the .slx on disk is not changed. Patterns: see delay_ms below.
%  Part 2: multi-sine reference, observer with its exact frequencies (im_oracle_axis) or with the single 1.575 rad/s.
%  Controls: 0.0406 m at 0 and 0.0228 m at 290 ms (part 1), 0.0275 and 0.0198 m (part 2, exact, 0 and 170 ms).
%  Writes results/n7/n7_p<part>_s<seg>.mat after every flight and resumes from it.
if part == 1
    J = {'no block', 0, 0, ''; 'no block', 290, 0, ''; 'none', 290, 0, ''};      % pattern, horizon [ms], preview [ms], follow
    for p = {'constant', 'sine 20', 'sine 3', 'random'}
        J = [J; {p{1}, 0, 0, ''; p{1}, 290, 0, ''; p{1}, 344, 0, ''}]; %#ok<AGROW>
        if ~strcmp(p{1}, 'constant'), J = [J; {p{1}, 290, 0, 'follow'}]; end %#ok<AGROW>
    end
else
    J = {'exact', 0, 0, ''; 'exact', 170, 0, ''; 'exact', 0, 180, ''; ...
         'single', 0, 0, ''; 'single', 170, 0, ''; 'single', 290, 0, ''; 'single', 0, 180, ''};
end
[files, ~] = p2_fixed5('Quiet', true);
f = files{seg};
out = fullfile(repo_root(), 'results', 'n7');
if ~exist(out, 'dir'), mkdir(out); end
fn = fullfile(out, sprintf('n7_p%d_s%d.mat', part, seg));
n = size(J, 1);
V = nan(n, 1);  F = repmat({''}, n, 1);  done = false(n, 1);
if exist(fn, 'file') == 2, Z = load(fn); V = Z.V; F = Z.F; done = Z.done; end
if part == 2
    evalc('evalin(''base'', ''init_MOBADC_params'')');
    C = op_set('Multisine');
    exact = {'DoWAxis', im_oracle_axis(C.traj_type, C.traj_par, C.w_traj, 1.0)};
end
inserted = false;
for k = 1:n
    if done(k), continue; end
    tc = tic;
    if part == 1
        cond = 'Test 4';  im = {'DoHarm', [0 1]};
        if ~strcmp(J{k, 1}, 'no block')
            if ~inserted, insert_delay();  inserted = true; end
            d = delay_ms(J{k, 1});
            t = (0:numel(d)-1)' * 1e-3;
            assignin('base', 'n7_d', [t, min(d, (0:numel(d)-1)')]);          % never more than the time elapsed
            dt = zeros(size(d));
            if strcmp(J{k, 4}, 'follow'), dt = 2.7e-3 * d(8 * floor((0:numel(d)-1)' / 8) + 1); end
            assignin('base', 'n7_dtau', [t, dt]);
        end
    else
        cond = 'Multisine';
        if strcmp(J{k, 1}, 'exact'), im = exact; else, im = {'DoHarm', [0 1]}; end
    end
    [~, M] = pa_configs(f, 'Grid', true, 'PlantModel', 'p2', 'SensorDelayMs', 50, 'PayloadModel', 1, ...
        'PayloadWind', 0.5, 'OnDiverge', 'flag', 'Quiet', true, 'PredDelay', true, 'Only', {'g_psens'}, ...
        'Cond', cond, 'L', 1.0, 'MP', 0.5, im{:}, 'TauPred', J{k, 2} / 1000, 'TauPrev', J{k, 3} / 1000);
    try, Simulink.sdi.clear; catch, end
    m = M.g_psens;                                          % validity as one_value of run_p2_gd6
    if isfield(m, 'crashed') && m.crashed,          F{k} = 'crash';
    elseif isfield(m, 'diverged') && m.diverged,    F{k} = 'diverged';
    elseif isfield(m, 'p2') && m.p2.phys_div,       F{k} = 'phys_div';
    elseif isfield(m, 'p2') && m.p2.num_flag,       F{k} = 'num_flag';
    else, V(k) = m.mean;
    end
    done(k) = true;
    if isfield(m, 'crash_msg') && ~isempty(m.crash_msg), fprintf('    crash: %s\n', m.crash_msg(1:min(end, 900))); end
    save(fn, 'J', 'V', 'F', 'done', 'part', 'seg', 'f');
    fprintf('N7 part %d %s | %-8s | tau %3d | preview %3d | %-6s | %.6f %s (%.0f s)\n', part, f(end-8:end-4), ...
        J{k, 1}, J{k, 2}, J{k, 3}, J{k, 4}, V(k), F{k}, toc(tc));
    if part == 1 && k == 1, assert(isfinite(V(1)), 'n7: the control does not run (%s) - stopped.', F{1}); end
    if part == 1 && k == 3
        assert(V(3) == V(2), 'n7: the inserted block at 0 ms changes the result (%.9f against %.9f) - stopped.', V(3), V(2));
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
    otherwise, error('n7: unknown pattern ''%s''.', nm);
end
end

function insert_delay()
%INSERT_DELAY  In memory only: V_Fcmd_d -> 1 ms hold -> variable delay n7_d -> o_Fcmd_c; tau_pred + n7_dtau.
mdl = 'baseline1';
if ~bdIsLoaded(mdl), load_system(mdl); end
b = find_system(mdl, 'LookUnderMasks', 'all', 'MatchFilter', @Simulink.match.allVariants, 'Name', 'V_Fcmd_d');
assert(numel(b) == 1, 'n7: V_Fcmd_d found %d times.', numel(b));
ch = get_param(b{1}, 'Parent');
delete_line(ch, 'V_Fcmd_d/1', 'o_Fcmd_c/1');
add_block('simulink/Discrete/Zero-Order Hold', [ch '/N7_hold'], 'SampleTime', '1e-3', 'Position', [1140 760 1170 790]);
add_block('simulink/Discrete/Delay', [ch '/N7_delay'], 'DelayLengthSource', 'Input port', 'DelayLengthUpperLimit', '100', ...
    'InitialCondition', '0', 'SampleTime', '1e-3', 'Position', [1200 755 1240 795]);
src(ch, 'N7_d', 'n7_d', [1140 720 1180 740]);
add_line(ch, 'V_Fcmd_d/1', 'N7_hold/1');  add_line(ch, 'N7_hold/1', 'N7_delay/1');
add_line(ch, 'N7_d/1', 'N7_delay/2');     add_line(ch, 'N7_delay/1', 'o_Fcmd_c/1');

b = find_system(mdl, 'LookUnderMasks', 'all', 'MatchFilter', @Simulink.match.allVariants, 'Name', 'PP_tau');
assert(numel(b) == 1, 'n7: PP_tau found %d times.', numel(b));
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
